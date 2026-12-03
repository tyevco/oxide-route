//! Propagation delay of routed nets (Phase 4).
//!
//! `t_pd = Σ segment length · sqrt(Dk_eff(layer)) / c + Σ via barrel delays`, where a via
//! contributes only the barrel between the outermost layers the net actually uses at it
//! (tracks or pads touching the via). Raw length is reported too, but matching is always
//! done on delay so microstrip and stripline mileage are not confused.

use std::collections::HashMap;

use router_core::ids::NetId;
use router_core::units::MM;
use router_core::{Board, LayerId, Point};

/// Copper length and delay of one net.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NetDelay {
    /// Track length (mm).
    pub length_mm: f64,
    /// Delay of the tracks (ps).
    pub trace_ps: f64,
    /// Delay of the via barrels traversed (ps).
    pub via_ps: f64,
    /// Vias on the net.
    pub vias: usize,
}

impl NetDelay {
    /// Total delay (ps).
    pub fn total_ps(&self) -> f64 {
        self.trace_ps + self.via_ps
    }
}

/// Delays of the given nets (all tracks and vias of each net, any lock state).
pub fn net_delays(board: &Board, nets: &[NetId]) -> HashMap<NetId, NetDelay> {
    let st = board.stackup();
    let mut out: HashMap<NetId, NetDelay> = nets.iter().map(|&n| (n, NetDelay::default())).collect();
    // Layers touched at each point, per net.
    let mut touch: HashMap<(NetId, Point), Vec<LayerId>> = HashMap::new();
    for (_, t) in board.tracks() {
        let Some(d) = out.get_mut(&t.net) else { continue };
        let len = (t.seg.b - t.seg.a).length();
        d.length_mm += len / MM as f64;
        d.trace_ps += st.trace_delay_ps(t.layer, len);
        touch.entry((t.net, t.seg.a)).or_default().push(t.layer);
        touch.entry((t.net, t.seg.b)).or_default().push(t.layer);
    }
    for (_, v) in board.vias() {
        let Some(d) = out.get_mut(&v.net) else { continue };
        d.vias += 1;
        let mut layers: Vec<LayerId> = touch.get(&(v.net, v.position)).cloned().unwrap_or_default();
        for &p in &board.net(v.net).pads {
            let pad = board.pad(p);
            for l in pad.layers.iter() {
                if pad.shape_on(l).is_some_and(|s| s.contains_point(v.position)) {
                    layers.push(l);
                }
            }
        }
        if let (Some(lo), Some(hi)) = (layers.iter().min_by_key(|l| l.0), layers.iter().max_by_key(|l| l.0)) {
            d.via_ps += st.via_delay_ps(*lo, *hi);
        }
    }
    out
}

/// Delay of one net.
pub fn net_delay(board: &Board, net: NetId) -> NetDelay {
    net_delays(board, &[net]).remove(&net).unwrap_or_default()
}
