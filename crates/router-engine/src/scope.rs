//! Whose existing copper a clean-up may reshape.
//!
//! Copper a loaded design brings is the design's to keep: a run holds it ([`Held`]) and no
//! stage moves it. The opt-in clean-up of existing copper ([`crate::clean_held`]) may, but
//! only on power and plain signal nets, and never copper the design locks. Both limits are
//! kept here and nowhere else: [`keeps_shape`] says which nets are out of bounds and why,
//! [`reshape_plain`] unlocks just the rest while a pass runs, and compares everything out
//! of bounds afterwards, item by item: a pass that touched any of it is undone whole.

use std::collections::HashSet;

use router_core::Board;
use router_core::board::{FixedState, Track, Via};
use router_core::ids::{NetId, TrackId, ViaId};
use router_core::rules::NetClass;

use crate::Held;

/// Why `net`'s existing copper keeps its shape in every mode; `None` for power and plain
/// signal nets. Kept are:
///
/// - both nets of a differential pair, members and references of match groups, nets with a
///   length window or in a skew rule;
/// - nets of a class with an impedance target, a rise time or another high-speed rule
///   (stub, loss, skew, coupling, edge or reference margin, stitching), whatever its value;
/// - clocks, by the name of the net or its class ([`names_clock`]): nothing in a board file
///   says a net is one, so a control signal named after a clock (`CLKREQ`) is kept too.
///
/// A fast single-ended net none of these tells (a data bus without a class of its own) is
/// taken for a plain signal: give its class a rise time to keep it.
pub fn keeps_shape(board: &Board, net: NetId) -> Option<&'static str> {
    let class = board.rules.class(board.net(net).class);
    if board.diff_pair_of(net).is_some() {
        Some("differential pair")
    } else if board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net)) {
        Some("match group")
    } else if board.length_windows.iter().any(|w| w.nets.contains(&net)) {
        Some("length window")
    } else if board.skew_rules.iter().any(|r| r.nets.contains(&net)) {
        Some("skew rule")
    } else if board.return_sensitive(net) {
        Some("impedance target")
    } else if class.rise_time_ps.is_some() {
        Some("rise time")
    } else if high_speed_rule(class) {
        Some("high-speed class")
    } else if names_clock(&board.net(net).name) || names_clock(&class.name) {
        Some("clock")
    } else {
        None
    }
}

/// Whether `class` sets a rule only fast nets have.
fn high_speed_rule(class: &NetClass) -> bool {
    class.max_via_stub.is_some()
        || class.max_parallel_length.is_some()
        || class.max_weave_run.is_some()
        || class.edge_margin.is_some()
        || class.reference_margin.is_some()
        || class.loss_budget_db.is_some()
        || class.require_stitching_via_radius.is_some()
        || class.intra_pair_skew_tolerance_ps.is_some()
        || class.intra_pair_skew_nm.is_some()
}

/// `true` if `name` (of a net or class) names a clock or crystal: it holds `CLK`, `CLOCK`,
/// `XTAL` or `OSC`, or one of its words, numbers aside, is a short form of one (`CK`,
/// `SCK`, `SCL`, `XIN`, …) or ends in `SCK` or `SCL` (`SPISCK`). Rather one net too many:
/// such a net only keeps its copper.
fn names_clock(name: &str) -> bool {
    const WORDS: [&str; 17] = [
        "CK", "CKE", "SCK", "SCL", "MCK", "BCK", "LRCK", "TCK", "SWCK", "HCK", "PCK", "XI", "XO", "XIN", "XOUT", "XTI",
        "XTO",
    ];
    let name = name.to_ascii_uppercase();
    ["CLK", "CLOCK", "XTAL", "OSC"].iter().any(|k| name.contains(k))
        || name.split(|c: char| !c.is_ascii_alphanumeric()).any(|w| {
            let digit = |c: char| c.is_ascii_digit();
            let short = w.trim_matches(digit);
            WORDS.contains(&short)
                || short.ends_with("SCK")
                || short.ends_with("SCL")
                || w.split(digit).any(|p| p.len() > 1 && WORDS.contains(&p))
        })
}

/// Runs `f` on `board` with just the copper a clean-up may reshape unlocked: `held` copper
/// ([`crate::hold_other_nets`]) of the nets [`keeps_shape`] has nothing against, and what
/// the run itself laid on them. All unlocked copper of the other nets is locked meanwhile.
/// Afterwards every track and via out of bounds (those nets', and any net's that the design
/// locks) has to be there still, unchanged, and the nets out of bounds may have no copper
/// more; if not, the board is put back as it was and the result is `None`.
pub fn reshape_plain<T>(board: &mut Board, held: Option<&Held>, f: impl FnOnce(&mut Board) -> T) -> Option<T> {
    let kept: HashSet<NetId> = board.nets().map(|(n, _)| n).filter(|&n| keeps_shape(board, n).is_some()).collect();
    let before = board.clone();
    if let Some(h) = held {
        h.set_where(board, FixedState::Unfixed, |n| !kept.contains(&n));
    }
    let plain: Vec<NetId> = board.nets().map(|(n, _)| n).filter(|n| !kept.contains(n)).collect();
    let guard = crate::hold_other_nets(board, &plain);
    let out_of_bounds = Bounds::of(board, &kept);
    let out = f(board);
    if !out_of_bounds.kept_on(board) {
        tracing::error!(target: "clean_held", "a pass touched copper out of its bounds: undone");
        *board = before;
        return None;
    }
    guard.release(board);
    if let Some(h) = held {
        h.set_where(board, FixedState::UserFixed, |_| true);
    }
    Some(out)
}

/// The copper out of a clean-up's bounds, item by item.
struct Bounds {
    nets: HashSet<NetId>,
    tracks: Vec<(TrackId, Track)>,
    vias: Vec<(ViaId, Via)>,
}

impl Bounds {
    fn of(board: &Board, kept: &HashSet<NetId>) -> Bounds {
        let out =
            |n: NetId, f: FixedState| kept.contains(&n) || matches!(f, FixedState::UserFixed | FixedState::System);
        Bounds {
            nets: kept.clone(),
            tracks: board.tracks().filter(|(_, t)| out(t.net, t.fixed)).map(|(id, t)| (id, t.clone())).collect(),
            vias: board.vias().filter(|(_, v)| out(v.net, v.fixed)).map(|(id, v)| (id, v.clone())).collect(),
        }
    }

    fn kept_on(&self, board: &Board) -> bool {
        let of = |n: NetId| self.nets.contains(&n);
        self.tracks.iter().all(|(id, t)| board.get_track(*id) == Some(t))
            && self.vias.iter().all(|(id, v)| board.get_via(*id) == Some(v))
            && board.tracks().filter(|(_, t)| of(t.net)).count() == self.tracks.iter().filter(|x| of(x.1.net)).count()
            && board.vias().filter(|(_, v)| of(v.net)).count() == self.vias.iter().filter(|x| of(x.1.net)).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::{LayerId, Point};

    #[test]
    fn clocks_are_told_by_name() {
        for n in [
            "REFCLK", "/a/MCLK", "MEM_SCK", "BUS_SCL", "DDR_CK0", "CLKREQ_L", "XTAL_IN", "OSC32K", "XIN", "CK2A",
            "SpiSck1",
        ] {
            assert!(names_clock(n), "{n}");
        }
        for n in ["VDD", "GND", "LOCK_DET", "BACK_EN", "SDA", "JACK", "SW_NODE", "MAXIN", "EN_5V"] {
            assert!(!names_clock(n), "{n}");
        }
    }

    /// One board with a net of every kind that keeps its copper, each with a track.
    fn kinds() -> (Board, Vec<(NetId, Option<&'static str>)>) {
        use router_core::board::{LengthWindow, MatchGroup, SkewRule};
        use router_core::rules::{LayerRule, Rules};
        use router_core::{Polygon, Rect, Stackup};
        let class = |name: &str| NetClass::new(name, LayerRule::new(150_000, 150_000));
        let edge = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30_000_000, 30_000_000)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), Rules::new(class("default")), edge);
        let mut fast = |name: &str, set: fn(&mut NetClass)| {
            let mut c = class(name);
            set(&mut c);
            b.rules.add_class(c)
        };
        let z = fast("Z50", |c| c.impedance = Some(50.0));
        let rise = fast("RISE", |c| c.rise_time_ps = Some(100.0));
        let stub = fast("STUB", |c| c.max_via_stub = Some(500_000));
        let clocks = fast("CLOCKS", |_| ());
        let mut net = |name: &str, class| b.add_net(name, class).unwrap();
        let (dp, dn, dq, dqs) = (net("D_P", None), net("D_N", None), net("DQ", None), net("DQS", None));
        let (len, skew) = (net("LEN", None), net("LANE", None));
        let of = [net("RF", Some(z)), net("FAST", Some(rise)), net("SERIAL", Some(stub)), net("BEAT", Some(clocks))];
        let (clk, scl) = (net("MCLK", None), net("/a/I2C1_SCL", None));
        let (vcc, gnd, sig) = (net("VCC", None), net("GND", None), net("SDA", None));
        b.add_diff_pair("D", dp, dn, None).unwrap();
        b.match_groups.push(MatchGroup {
            name: "g".into(),
            reference: Some(dqs),
            nets: vec![dq],
            tolerance_ps: 5.0,
            by_length: false,
            meander_gap_multiplier: 3.0,
        });
        b.length_windows.push(LengthWindow { name: "w".into(), nets: vec![len], min: None, max: Some(1_000_000) });
        b.skew_rules.push(SkewRule { name: "s".into(), nets: vec![skew], max: 100_000, within_diff_pairs: false });
        let why = vec![
            (dp, Some("differential pair")),
            (dn, Some("differential pair")),
            (dq, Some("match group")),
            (dqs, Some("match group")),
            (len, Some("length window")),
            (skew, Some("skew rule")),
            (of[0], Some("impedance target")),
            (of[1], Some("rise time")),
            (of[2], Some("high-speed class")),
            (of[3], Some("clock")),
            (clk, Some("clock")),
            (scl, Some("clock")),
            (vcc, None),
            (gnd, None),
            (sig, None),
        ];
        for (k, (n, _)) in why.iter().enumerate() {
            let y = 1_000_000 * (k as i64 + 1);
            for (x, fixed) in [(1, FixedState::Unfixed), (5, FixedState::UserFixed)] {
                let (a, z) = (Point::new(x * 1_000_000, y), Point::new((x + 3) * 1_000_000, y));
                b.add_track(*n, LayerId(0), a, z, 150_000, fixed).unwrap();
            }
        }
        (b, why)
    }

    #[test]
    fn only_power_and_plain_signals_may_be_reshaped() {
        let (b, why) = kinds();
        for (n, w) in why {
            assert_eq!(keeps_shape(&b, n), w, "{}", b.net(n).name);
        }
    }

    /// A pass sees unlocked just what it may move, held by the run or not; a pass that moves
    /// anything else all the same is undone whole.
    #[test]
    fn a_pass_reaches_nothing_out_of_bounds() {
        for hold in [true, false] {
            let (mut b, why) = kinds();
            let held = hold.then(|| crate::hold_other_nets(&mut b, &[]));
            let before: Vec<(TrackId, Track)> = b.tracks().map(|(id, t)| (id, t.clone())).collect();
            let free = reshape_plain(&mut b, held.as_ref(), |b| {
                let free = b.tracks().filter(|(_, t)| t.fixed == FixedState::Unfixed);
                free.map(|(_, t)| t.net).collect::<HashSet<NetId>>()
            });
            let plain = why.iter().filter(|x| x.1.is_none()).map(|x| x.0).collect();
            assert_eq!(free, Some(plain));
            let after: Vec<(TrackId, Track)> = b.tracks().map(|(id, t)| (id, t.clone())).collect();
            assert_eq!(before, after, "locks as they were");

            let tracks: Vec<(TrackId, NetId, bool)> = before
                .iter()
                .map(|(id, t)| (*id, t.net, t.seg.a.x == 1_000_000 && keeps_shape(&b, t.net).is_none()))
                .collect();
            for (id, net, may) in tracks {
                let mut c = b.clone();
                let done = reshape_plain(&mut c, held.as_ref(), |b| {
                    b.remove_track(id);
                });
                assert_eq!(done.is_some(), may, "{}", b.net(net).name);
                assert_eq!(c.tracks().count(), before.len() - usize::from(may));
                // Nor may it lay any on a net that keeps its copper.
                let (a, z) = (Point::new(20_000_000, 20_000_000), Point::new(25_000_000, 20_000_000));
                let mut c = b.clone();
                let done = reshape_plain(&mut c, held.as_ref(), |b| {
                    b.add_track(net, LayerId(0), a, z, 150_000, FixedState::Unfixed).unwrap();
                });
                assert_eq!(done.is_some(), keeps_shape(&b, net).is_none(), "{}", b.net(net).name);
            }
        }
    }
}
