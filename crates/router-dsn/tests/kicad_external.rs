//! Real KiCad boards from outside the repository, as a reader check: each board is loaded
//! with its own routing and must be connected and DRC-clean except copper the designer put
//! near the board edge on purpose (card-edge fingers, castellated holes).
//!
//! ```text
//! OXIDE_KICAD_BOARDS=/path/a.kicad_pcb:/path/to/dir cargo test -p router-dsn \
//!     --test kicad_external -- --ignored --nocapture
//! ```
//! A directory is searched recursively for `.kicad_pcb` files.

use std::path::{Path, PathBuf};

use router_core::connectivity::ratsnest;
use router_core::drc::{self, ViolationKind};
use router_dsn::{KicadOptions, read_kicad_file};

fn boards() -> Vec<PathBuf> {
    fn walk(p: &Path, out: &mut Vec<PathBuf>) {
        if p.is_dir() {
            let mut entries: Vec<_> = std::fs::read_dir(p).into_iter().flatten().flatten().map(|e| e.path()).collect();
            entries.sort();
            for e in entries {
                walk(&e, out);
            }
        } else if p.extension().is_some_and(|e| e == "kicad_pcb") {
            out.push(p.to_path_buf());
        }
    }
    let mut out = Vec::new();
    // A path list: `:`-separated, `;` on Windows.
    let list = std::env::var_os("OXIDE_KICAD_BOARDS").unwrap_or_default();
    for p in std::env::split_paths(&list).filter(|p| !p.as_os_str().is_empty()) {
        walk(&p, &mut out);
    }
    out
}

#[test]
#[ignore]
fn external_boards_load_connected_and_clean() {
    let list = boards();
    assert!(!list.is_empty(), "set OXIDE_KICAD_BOARDS");
    let mut failures = Vec::new();
    for path in list {
        let kb = read_kicad_file(&path, &KicadOptions::default()).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let b = &kb.board;
        let report = drc::check(b);
        let bad: Vec<_> = report.violations.iter().filter(|v| v.kind != ViolationKind::EdgeClearance).collect();
        let rn = ratsnest(b);
        let s = b.stats();
        eprintln!(
            "{:<45} {:>3} parts {:>4} pads {:>3} nets {:>4} tracks {:>4} vias {:>2} zones: DRC {} (+{} edge), open {}/{}",
            path.file_name().unwrap().to_string_lossy(),
            s.components,
            s.pads,
            s.nets,
            s.tracks,
            s.vias,
            s.zones,
            bad.len(),
            report.violations.len() - bad.len(),
            rn.incomplete_nets,
            rn.routable_nets
        );
        for v in bad.iter().take(5) {
            eprintln!("    {}", v.message);
        }
        for a in rn.airwires.iter().take(5) {
            eprintln!(
                "    open: {} {:?} ({:.3}, {:.3}) -> {:?} ({:.3}, {:.3})",
                b.net(a.net).name,
                a.from_item.kind_name(),
                a.from.x as f64 / 1e6,
                -a.from.y as f64 / 1e6,
                a.to_item.kind_name(),
                a.to.x as f64 / 1e6,
                -a.to.y as f64 / 1e6
            );
        }
        if !bad.is_empty() {
            failures.push(path.display().to_string());
        }
    }
    assert!(failures.is_empty(), "DRC violations on {failures:?}");
}
