//! What has to be connected: copper islands per net, their access points and the
//! minimum-spanning-tree connections between them.
//!
//! An island that contains a BGA escape (an `EscapeLocked` track with a free end) is only
//! accessible at that free end — the escape terminal — so routes start where the fanout
//! left off instead of cutting back into the BGA. Other islands are accessible at pad
//! centres, vias and free track ends.

use std::collections::HashMap;

use router_core::connectivity::islands;
use router_core::ids::{ItemRef, NetId};
use router_core::layer::LayerKind;
use router_core::{Board, FixedState, LayerId, LayerSet, Point};

/// A point a route may start or end at, on any of `layers`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Access {
    pub point: Point,
    pub layers: LayerSet,
    /// An escape terminal (end of fanout).
    pub escape: bool,
}

/// One connection between two islands of a net.
#[derive(Clone, Debug)]
pub(crate) struct Conn {
    pub net: NetId,
    pub src: Vec<Access>,
    pub dst: Vec<Access>,
    /// Straight-line distance between the closest access points.
    pub est: f64,
}

/// `true` if a plane layer carries the net (it is connected through the plane).
pub(crate) fn is_plane_net(board: &Board, net: NetId) -> bool {
    let name = &board.net(net).name;
    let st = board.stackup();
    st.ids().any(|l| st.layer(l).kind != LayerKind::Signal && st.layer(l).plane_net.as_deref() == Some(name.as_str()))
}

/// Access points of one island.
pub(crate) fn island_access(board: &Board, items: &[ItemRef]) -> Vec<Access> {
    let mut ends: HashMap<(Point, LayerId), usize> = HashMap::new();
    for &it in items {
        if let ItemRef::Track(t) = it {
            let t = board.track(t);
            *ends.entry((t.seg.a, t.layer)).or_default() += 1;
            *ends.entry((t.seg.b, t.layer)).or_default() += 1;
        }
    }
    let covered = |p: Point, l: LayerId| {
        items.iter().any(|&it| match it {
            ItemRef::Pad(id) => board.pad(id).shape_on(l).is_some_and(|s| s.contains_point(p)),
            ItemRef::Via(id) => board.via(id).position == p,
            _ => false,
        })
    };
    let mut escapes = Vec::new();
    let mut free = Vec::new();
    for &it in items {
        let ItemRef::Track(id) = it else { continue };
        let t = board.track(id);
        for p in [t.seg.a, t.seg.b] {
            if ends[&(p, t.layer)] == 1 && !covered(p, t.layer) {
                let a =
                    Access { point: p, layers: LayerSet::single(t.layer), escape: t.fixed == FixedState::EscapeLocked };
                if a.escape { escapes.push(a) } else { free.push(a) }
            }
        }
    }
    if !escapes.is_empty() {
        return escapes;
    }
    let mut out = Vec::new();
    for &it in items {
        match it {
            ItemRef::Pad(id) => {
                let p = board.pad(id);
                out.push(Access { point: p.position, layers: p.layers, escape: false });
            }
            ItemRef::Via(id) => {
                let v = board.via(id);
                out.push(Access { point: v.position, layers: v.layers, escape: false });
            }
            _ => {}
        }
    }
    out.extend(free);
    out
}

fn island_distance(a: &[Access], b: &[Access]) -> f64 {
    let mut best = f64::INFINITY;
    for x in a {
        for y in b {
            let d = (x.point - y.point).length();
            if d < best {
                best = d;
            }
        }
    }
    best
}

/// Connections needed to join the islands of `net` (Prim's minimum spanning tree).
pub(crate) fn net_connections(board: &Board, net: NetId, items: &[ItemRef]) -> Vec<Conn> {
    let groups = islands(board, items);
    if groups.len() < 2 {
        return Vec::new();
    }
    let access: Vec<Vec<Access>> = groups.iter().map(|g| island_access(board, g)).collect();
    let n = access.len();
    let mut in_tree = vec![false; n];
    let mut best = vec![(f64::INFINITY, 0usize); n];
    in_tree[0] = true;
    for j in 1..n {
        best[j] = (island_distance(&access[0], &access[j]), 0);
    }
    let mut out = Vec::new();
    for _ in 1..n {
        let Some(j) = (0..n).filter(|&j| !in_tree[j]).min_by(|&a, &b| best[a].0.total_cmp(&best[b].0).then(a.cmp(&b)))
        else {
            break;
        };
        in_tree[j] = true;
        let (est, from) = best[j];
        out.push(Conn { net, src: access[from].clone(), dst: access[j].clone(), est });
        for k in 0..n {
            if !in_tree[k] {
                let d = island_distance(&access[j], &access[k]);
                if d < best[k].0 {
                    best[k] = (d, j);
                }
            }
        }
    }
    out
}
