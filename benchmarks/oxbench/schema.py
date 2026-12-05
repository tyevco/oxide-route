"""A small JSON Schema validator (standard library only).

Supports the subset the harness's schemas use: ``type`` (also a list of types), ``enum``,
``const``, ``properties``, ``required``, ``additionalProperties`` (boolean or schema),
``patternProperties``, ``items``, ``minimum``, ``maximum``, ``minItems``, ``pattern``,
``anyOf``, ``oneOf`` and local ``$ref`` (``#/$defs/...``). Enough to keep ``baseline.json``
and ``report.json`` honest in tests without depending on ``jsonschema``.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

_TYPES = {
    "object": lambda v: isinstance(v, dict),
    "array": lambda v: isinstance(v, list),
    "string": lambda v: isinstance(v, str),
    "boolean": lambda v: isinstance(v, bool),
    "null": lambda v: v is None,
    "integer": lambda v: isinstance(v, int) and not isinstance(v, bool),
    "number": lambda v: isinstance(v, (int, float)) and not isinstance(v, bool),
}

_SUPPORTED = {
    "$schema",
    "$id",
    "$defs",
    "$ref",
    "title",
    "description",
    "type",
    "enum",
    "const",
    "properties",
    "required",
    "additionalProperties",
    "patternProperties",
    "items",
    "minimum",
    "maximum",
    "minItems",
    "pattern",
    "anyOf",
    "oneOf",
}


def _resolve(root: dict, ref: str) -> dict:
    if not ref.startswith("#/"):
        raise ValueError(f"only local $ref is supported, got {ref!r}")
    node = root
    for part in ref[2:].split("/"):
        node = node[part.replace("~1", "/").replace("~0", "~")]
    return node


def _check(value, schema: dict, root: dict, path: str, errors: list[str]) -> None:
    unsupported = set(schema) - _SUPPORTED
    if unsupported:
        raise ValueError(f"schema at {path or '$'} uses unsupported keywords {sorted(unsupported)}")
    if "$ref" in schema:
        _check(value, _resolve(root, schema["$ref"]), root, path, errors)
        return
    where = path or "$"
    if "type" in schema:
        types = schema["type"] if isinstance(schema["type"], list) else [schema["type"]]
        if not any(_TYPES[t](value) for t in types):
            errors.append(f"{where}: expected {' or '.join(types)}, got {type(value).__name__}")
            return
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{where}: {value!r} is not one of {schema['enum']}")
    if "const" in schema and value != schema["const"]:
        errors.append(f"{where}: expected {schema['const']!r}, got {value!r}")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{where}: {value} is below the minimum {schema['minimum']}")
        if "maximum" in schema and value > schema["maximum"]:
            errors.append(f"{where}: {value} is above the maximum {schema['maximum']}")
    if isinstance(value, str) and "pattern" in schema and not re.search(schema["pattern"], value):
        errors.append(f"{where}: {value!r} does not match {schema['pattern']!r}")
    if isinstance(value, dict):
        props = schema.get("properties", {})
        patterns = schema.get("patternProperties", {})
        for name in schema.get("required", []):
            if name not in value:
                errors.append(f"{where}: missing required property {name!r}")
        extra = schema.get("additionalProperties", True)
        for name, item in value.items():
            sub = f"{path}.{name}" if path else name
            if name in props:
                _check(item, props[name], root, sub, errors)
                continue
            matched = False
            for pat, pschema in patterns.items():
                if re.search(pat, name):
                    matched = True
                    _check(item, pschema, root, sub, errors)
            if matched:
                continue
            if extra is False:
                errors.append(f"{where}: unexpected property {name!r}")
            elif isinstance(extra, dict):
                _check(item, extra, root, sub, errors)
    if isinstance(value, list):
        if "minItems" in schema and len(value) < schema["minItems"]:
            errors.append(f"{where}: fewer than {schema['minItems']} items")
        if "items" in schema:
            for i, item in enumerate(value):
                _check(item, schema["items"], root, f"{path}[{i}]", errors)
    for key in ("anyOf", "oneOf"):
        if key in schema:
            matches = 0
            for option in schema[key]:
                sub: list[str] = []
                _check(value, option, root, path, sub)
                matches += not sub
            if matches == 0 or (key == "oneOf" and matches != 1):
                errors.append(f"{where}: matches {matches} of the {key} options")


def validate(value, schema: dict) -> list[str]:
    """Returns the list of violations (empty when ``value`` conforms)."""
    errors: list[str] = []
    _check(value, schema, schema, "", errors)
    return errors


def validate_file(value, schema_path: str | Path) -> list[str]:
    with open(schema_path, encoding="utf-8") as f:
        return validate(value, json.load(f))
