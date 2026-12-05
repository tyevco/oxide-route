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
    /// Length of the via barrels traversed (mm).
    pub via_mm: f64,
    /// Vias on the net.
    pub vias: usize,
}

impl NetDelay {
    /// Total delay (ps).
    pub fn total_ps(&self) -> f64 {
        self.trace_ps + self.via_ps
    }

    /// Copper length with the via barrels traversed (mm): what a length rule measures.
    pub fn routed_mm(&self) -> f64 {
        self.length_mm + self.via_mm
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
            d.via_mm += (st.layer_z(*hi) - st.layer_z(*lo)).abs() as f64 / MM as f64;
        }
    }
    out
}

/// Delay of one net.
pub fn net_delay(board: &Board, net: NetId) -> NetDelay {
    net_delays(board, &[net]).remove(&net).unwrap_or_default()
}

/// One net against its length window.
#[derive(Clone, Debug, PartialEq)]
pub struct WindowNet {
    /// Net name.
    pub net: String,
    /// Routed length, via barrels included (mm).
    pub length_mm: f64,
    /// How far outside the window it is (mm): negative when short, positive when long,
    /// zero inside.
    pub off_mm: f64,
}

/// A length window ([`router_core::board::LengthWindow`]) and its nets as routed.
#[derive(Clone, Debug, PartialEq)]
pub struct WindowReport {
    /// Rule name.
    pub name: String,
    /// Shortest allowed length (mm).
    pub min_mm: Option<f64>,
    /// Longest allowed length (mm).
    pub max_mm: Option<f64>,
    /// The nets, in rule order.
    pub nets: Vec<WindowNet>,
}

/// Every length window of the board against the copper on it.
pub fn length_windows(board: &Board) -> Vec<WindowReport> {
    board
        .length_windows
        .iter()
        .map(|w| {
            let d = net_delays(board, &w.nets);
            let (min_mm, max_mm) = (w.min.map(|v| v as f64 / MM as f64), w.max.map(|v| v as f64 / MM as f64));
            let nets = w
                .nets
                .iter()
                .map(|n| {
                    let length_mm = d[n].routed_mm();
                    let off_mm = match (min_mm, max_mm) {
                        (Some(lo), _) if length_mm < lo => length_mm - lo,
                        (_, Some(hi)) if length_mm > hi => length_mm - hi,
                        _ => 0.0,
                    };
                    WindowNet { net: board.net(*n).name.clone(), length_mm, off_mm }
                })
                .collect();
            WindowReport { name: w.name.clone(), min_mm, max_mm, nets }
        })
        .collect()
}
