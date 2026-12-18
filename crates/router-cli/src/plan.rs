//! Pipeline stages built from command-line and sidecar settings (the one place that turns
//! `constraints.toml`'s BGA sections into fanout options).

use std::collections::BTreeMap;

use router_bga::{DetectOptions, FanoutOptions, FanoutStyle};
use router_core::ids::ComponentId;
use router_dsn::constraints::{BgaConfig, FanoutStyle as SidecarStyle};
use router_pipeline::Fanout;

/// The fanout stage for `cfg` (the sidecar's `[bga.*]` sections, keyed by reference
/// designator or `default`): detection limits and power nets from the sections, each
/// array's style and via from its own section (else `default`). `only` restricts
/// detection to some components; `style` overrides every section's; `surface_rings` is
/// the number of rings escaped on the surface.
pub fn fanout(
    cfg: &BTreeMap<String, BgaConfig>,
    only: Option<Vec<ComponentId>>,
    style: Option<FanoutStyle>,
    surface_rings: usize,
) -> Fanout {
    let default = cfg.get("default");
    let options = |c: Option<&BgaConfig>| FanoutOptions {
        surface_rings,
        style: style.unwrap_or(match c.map(|c| c.fanout_style) {
            Some(SidecarStyle::VippoMicrovia) => FanoutStyle::ViaInPad,
            Some(SidecarStyle::Dogbone) => FanoutStyle::DogBone,
            _ => FanoutStyle::Auto,
        }),
        via_padstack: c.and_then(|c| c.via_padstack),
        ..FanoutOptions::default()
    };
    Fanout {
        detect: DetectOptions {
            max_pitch: default.map_or(DetectOptions::default().max_pitch, |d| d.max_pitch),
            power_nets: cfg.values().flat_map(|c| c.power_nets.iter().copied()).collect(),
            components: only,
            ..DetectOptions::default()
        },
        options: options(default),
        per_component: cfg
            .iter()
            .filter(|(k, _)| *k != "default")
            .map(|(k, c)| (k.clone(), options(Some(c))))
            .collect(),
    }
}
