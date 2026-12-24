//! Existing copper of power and plain signal nets, cleaned up on request.
//!
//! A hand-drawn or imported board brings copper the layout rules object to: tracks at odd
//! angles, runs drawn twice or folded back, ends that stop short of what they should join,
//! branches between pads. [`clean_held`] reshapes it net by net, each net's faults
//! ([`net_faults`]) one at a time: the optimiser's passes over the whole net first, then for
//! each fault left the few changes that could take it away ([`candidates`]), the least first:
//! a run taken off, a run laid again between its ends by a simple route, an end led to the
//! pad, via or track it stops short of, a branch moved onto a pad or via. The first that the
//! judge keeps ([`Judged`]) stands: fewer faults on the net, and nothing else worse, the net's current
//! capacity (parallel strands included, `crate::capacity`) and other nets' pours among it.
//!
//! Which nets and what copper it may touch at all is `crate::scope`'s to say.

use router_core::board::{ProbeKind, Track};
use router_core::ids::PadId;
use router_core::{Rect, Segment};

use super::*;
use crate::capacity::carries_as_much;
use crate::optimize as opt;
use crate::overlaps::{chain_of, merge_overlaps, overlaps};

/// Rounds over all nets: copper one gives up is room for another.
const ROUNDS: usize = 3;
/// Changes judged for one fault, the best first.
const JUDGED_EACH: usize = 60;
/// Of those, whole-board DRC runs.
const RUNS_EACH: usize = 6;
/// How far (nm) from where a run ended what it may be led to instead lies.
const LEAD: Coord = 1_500_000;
/// Routes tried for one piece laid again: of those that join what it joined, and of others.
const ROUTES_EACH: usize = 8;
/// How far (nm) off a straight line the ends of a run may be that is laid straight.
const HAIR: Coord = 5_000;
/// Vertices either side of a fault the piece laid again may reach.
const REACH: usize = 3;
/// How far (nm) from a fault copper has to change for it to be tried again.
const NEAR: Coord = 3_000_000;
/// Copper (nm) a change may add besides half of what it lays again.
const ADDED: f64 = 1_000_000.0;

/// `net`'s layout faults by kind, over its copper only.
fn net_faults(b: &Board, net: NetId) -> BTreeMap<K, usize> {
    let mut out: BTreeMap<K, usize> = BTreeMap::new();
    let found = layout::net_review_rules(b, net)
        .into_iter()
        .filter(|v| v.kind != K::ViaBudget)
        .chain(layout::net_strict_tees(b, net))
        .chain(layout::net_angles(b, net))
        .chain(router_core::drc::acute_angles_of(b, Some(net)));
    for v in found {
        *out.entry(v.kind).or_insert(0) += 1;
    }
    let n = overlaps(b, net).len();
    if n > 0 {
        out.insert(K::SelfOverlap, n);
    }
    out
}

fn sum(f: &BTreeMap<K, usize>) -> usize {
    f.values().sum()
}

/// Where `net`'s faults are: kind, layer, place and the tracks named.
fn spots(b: &Board, net: NetId) -> Vec<(K, LayerId, Point, Vec<TrackId>)> {
    let tracks = |v: &router_core::drc::Violation| -> Vec<TrackId> {
        let named = [Some(v.a), v.b].into_iter().flatten();
        named.filter_map(|it| if let ItemRef::Track(t) = it { Some(t) } else { None }).collect()
    };
    let mut out = Vec::new();
    let found = layout::net_review_rules(b, net)
        .into_iter()
        .filter(|v| v.kind != K::ViaBudget)
        .chain(layout::net_strict_tees(b, net))
        .chain(layout::net_angles(b, net))
        .chain(router_core::drc::acute_angles_of(b, Some(net)))
        .chain(layout::net_chain_rules(b, net).into_iter().filter(|v| v.kind == K::ExtraBends));
    for v in found {
        let ts = tracks(&v);
        let mut layers: Vec<LayerId> =
            v.layer.into_iter().chain(ts.iter().filter_map(|&t| Some(b.get_track(t)?.layer))).collect();
        if layers.is_empty()
            && let ItemRef::Via(via) = v.a
        {
            layers = b.via(via).layers.iter().collect();
        }
        layers.sort();
        layers.dedup();
        // A fault at a pad or via is on the layers tracks reach it on.
        let reached = |l: LayerId| {
            b.query_rect(l, Rect::from_center(v.location, 2, 2)).any(|it| {
                matches!(it, ItemRef::Track(t) if b.track(t).net == net && b.track(t).shape().contains_point(v.location))
            })
        };
        for l in layers.into_iter().filter(|&l| ts.iter().any(|&t| b.track(t).layer == l) || reached(l)) {
            out.push((v.kind, l, v.location, ts.clone()));
        }
    }
    for (l, o) in overlaps(b, net) {
        out.push((K::SelfOverlap, l, b.track(o.a).seg.a, vec![o.a, o.b]));
    }
    out
}

/// A fault's net, kind, layer and place.
type Fault = (NetId, K, LayerId, Point);

/// What a change is judged by.
struct Judged {
    /// The board's DRC kinds as it stands, and as the pass began: none may end above that.
    cur: Kinds,
    start: Kinds,
    /// The board as the pass began: no net may carry less than it did on that.
    begin: Board,
    whole: pours::Whole,
    /// [`off_centre`] over all nets as the board stands, and the most of it there may be.
    off: usize,
    off_most: usize,
    /// Where copper changed, in order: what a fault near was tried in vain before may do now.
    changes: Vec<Rect>,
    tried: HashMap<Fault, usize>,
    /// Those of them where a change was refused for a track inside its own pour more.
    covered: Vec<Fault>,
    in_pour: bool,
    snap: Coord,
    runs: usize,
}

impl Judged {
    /// Whether a fault is worth trying: it was not, or copper near it has changed since.
    fn open(&self, net: NetId, kind: K, l: LayerId, p: Point) -> bool {
        self.tried.get(&(net, kind, l, p)).is_none_or(|&n| self.changes[n..].iter().any(|r| r.contains(p)))
    }

    /// `trial`'s DRC kinds if it is better for `net` than `board` and no worse otherwise.
    fn check(&mut self, board: &Board, trial: &Board, net: NetId) -> Result<Kinds, String> {
        let (was, now) = (net_faults(board, net), net_faults(trial, net));
        if sum(&now) >= sum(&was) {
            return Err("faults".into());
        }
        let (old, new) = (copper_len(board, net), copper_len(trial, net));
        let gone: f64 = board
            .tracks()
            .filter(|(id, t)| t.net == net && trial.get_track(*id).is_none())
            .map(|(_, t)| t.seg.length())
            .sum();
        let most = if switch_node(&board.net(net).name) { old + 1_000.0 } else { old + PIECE_FRAC * gone + ADDED };
        if new > most {
            return Err("copper".into());
        }
        // Tracks only: the net's vias are the design's.
        let vias = |b: &Board| b.vias().filter(|(_, v)| v.net == net).map(|x| x.0).collect::<BTreeSet<ViaId>>();
        if vias(trial) != vias(board) {
            return Err("vias".into());
        }
        if thinnest(trial, net) < thinnest(board, net) || !stars::carries(board, trial, net) {
            return Err(if thinnest(trial, net) < thinnest(board, net) { "thinnest" } else { "thinner way" }.into());
        }
        if islands_of(trial, net) > islands_of(board, net)
            || copper_islands_of(trial, net) > copper_islands_of(board, net)
        {
            return Err("islands".into());
        }
        if loose_ends(trial, net) > loose_ends(board, net) {
            return Err("loose ends".into());
        }
        if bared(trial, net) > bared(board, net) {
            return Err("bared end".into());
        }
        if off_centre(trial, net) + self.off > self.off_most + off_centre(board, net) {
            return Err("off centre".into());
        }
        if !led_pads(board, net).is_subset(&led_pads(trial, net)) {
            return Err("pad left".into());
        }
        if !carries_as_much(&self.begin, board, trial, net) {
            return Err("capacity".into());
        }
        if !pours_whole_as(|n| islands_of(board, n), trial, net) || !self.whole.kept(board, trial) {
            return Err("pours".into());
        }
        self.runs += 1;
        let next = kinds_of(&router_core::drc::check(trial));
        let total = |k: &Kinds| k.values().sum::<usize>();
        let up: Vec<String> = next
            .iter()
            .filter(|(k, n)| **n > self.start.get(k).copied().unwrap_or(0))
            .map(|(k, n)| format!("{:?} {n}", k.1))
            .collect();
        if !up.is_empty() {
            self.in_pour |= up.len() == 1 && up[0].starts_with("TrackInOwnPour");
            return Err(format!("kinds {}", up.join(", ")));
        }
        if total(&next) > total(&self.cur) {
            return Err("total".into());
        }
        Ok(next)
    }

    /// Takes `trial` for `board` if it is better.
    fn keeps(&mut self, board: &mut Board, mut trial: Board, net: NetId, what: &str) -> bool {
        merge_straight(&mut trial, net);
        match self.check(board, &trial, net) {
            Ok(next) => {
                tracing::debug!(target: "clean_held", net = %board.net(net).name, what, left = sum(&net_faults(&trial, net)), "kept");
                self.cur = next;
                self.off = self.off + off_centre(&trial, net) - off_centre(board, net);
                let gone = board.tracks().filter(|(id, t)| t.net == net && trial.get_track(*id).is_none());
                let new = trial.tracks().filter(|(id, t)| t.net == net && board.get_track(*id).is_none());
                self.changes.extend(gone.chain(new).map(|(_, t)| Rect::new(t.seg.a, t.seg.b).inflate(NEAR)));
                self.whole.moved(board, &trial);
                *board = trial;
                true
            }
            Err(why) => {
                tracing::trace!(target: "clean_held", net = %board.net(net).name, what, %why, "refused");
                false
            }
        }
    }
}

/// Length (nm) of `net`'s tracks taken off and laid between the two.
fn changed(board: &Board, trial: &Board, net: NetId) -> f64 {
    let only = |a: &Board, b: &Board| -> f64 {
        a.tracks().filter(|(id, t)| t.net == net && b.get_track(*id).is_none()).map(|(_, t)| t.seg.length()).sum()
    };
    only(board, trial) + only(trial, board)
}

/// Track ends of `net` on no pad, via or other track of it, nor in an area of its.
fn loose_ends(b: &Board, net: NetId) -> usize {
    layout::net_topology_rules(b, net).iter().filter(|v| v.kind == K::Dangling).count()
}

/// Puts `net`'s tracks of `board` that `trial` only has in pieces back whole, unless new copper
/// ends on the inside of one, or a track did by the fault at `p`: then the pieces are what
/// joins them.
fn heal(board: &Board, trial: &mut Board, net: NetId, p: Point) {
    let of = |b: &Board| -> Vec<(TrackId, Track)> {
        b.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect()
    };
    let was = of(board);
    let ends = was.iter().flat_map(|(_, t)| [(t.layer, t.seg.a), (t.layer, t.seg.b)]);
    let ends: HashSet<(LayerId, Point)> = ends.filter(|e| e.1.dist(p) < 100_000.0).collect();
    let new: Vec<(TrackId, Track)> = of(trial).into_iter().filter(|(id, _)| board.get_track(*id).is_none()).collect();
    let part = |p: &Track, t: &Track| {
        p.layer == t.layer && p.width == t.width && t.seg.contains_point(p.seg.a) && t.seg.contains_point(p.seg.b)
    };
    // New copper, not a piece of old, joins where it ends.
    let mut joins: HashSet<(LayerId, Point)> = HashSet::new();
    for (_, p) in new.iter().filter(|(_, p)| !was.iter().any(|(_, t)| part(p, t))) {
        joins.extend([(p.layer, p.seg.a), (p.layer, p.seg.b)]);
    }
    for (id, t) in &was {
        if trial.get_track(*id).is_some() {
            continue;
        }
        let mut pieces: Vec<(TrackId, Point, Point)> = new
            .iter()
            .filter(|(id, p)| trial.get_track(*id).is_some() && part(p, t))
            .map(|(id, p)| {
                let (a, b) = (p.seg.a, p.seg.b);
                if a.dist2(t.seg.a) <= b.dist2(t.seg.a) { (*id, a, b) } else { (*id, b, a) }
            })
            .collect();
        pieces.sort_by_key(|x| x.1.dist2(t.seg.a));
        let whole = pieces.first().is_some_and(|x| x.1 == t.seg.a)
            && pieces.last().is_some_and(|x| x.2 == t.seg.b)
            && pieces.windows(2).all(|w| w[0].2 == w[1].1);
        let joined = pieces.iter().skip(1).any(|x| ends.contains(&(t.layer, x.1)) || joins.contains(&(t.layer, x.1)));
        if whole && !joined {
            for x in pieces {
                trial.remove_track(x.0);
            }
            let _ = trial.add_track(net, t.layer, t.seg.a, t.seg.b, t.width, t.fixed);
        }
    }
}

/// How badly `net`'s track ends are held by its other copper than pours: none for one in a
/// pad, on a via's centre or on another track's centre line, one for one in the copper of a
/// via or track, two for one on nothing but a pour. An end that a pour alone holds is no
/// stub, yet leaves the run it was part of cut in two.
fn bared(b: &Board, net: NetId) -> usize {
    let mut out = 0;
    for (id, t) in b.tracks().filter(|(_, t)| t.net == net) {
        for p in [t.seg.a, t.seg.b] {
            let holds = b.query_rect(t.layer, Rect::from_center(p, 2, 2)).map(|it| match it {
                ItemRef::Pad(q) if b.pad(q).net == Some(net) => {
                    2 * usize::from(b.pad(q).shape_on(t.layer).is_some_and(|s| s.contains_point(p)))
                }
                ItemRef::Via(v) if b.via(v).net == net => {
                    let v = b.via(v);
                    if v.position == p {
                        2
                    } else {
                        usize::from(v.shape_on(t.layer).is_some_and(|s| s.contains_point(p)))
                    }
                }
                ItemRef::Track(o) if o != id && b.track(o).net == net => {
                    let o = b.track(o);
                    if o.seg.dist_to_point(p) <= 2.0 { 2 } else { usize::from(o.shape().contains_point(p)) }
                }
                _ => 0,
            });
            out += 2 - holds.max().unwrap_or(0);
        }
    }
    out
}

/// Tracks of `net` that end in a via of it off the centre, on a layer where none ends at the
/// centre: what the EDA tool's `track_not_centered_on_via` counts.
fn off_centre(b: &Board, net: NetId) -> usize {
    let mut out: HashSet<TrackId> = HashSet::new();
    for (_, v) in b.vias().filter(|(_, v)| v.net == net) {
        for l in v.layers.iter() {
            let Some(s) = v.shape_on(l) else { continue };
            let ends: Vec<(TrackId, Point)> = b
                .query_rect(l, s.bbox())
                .filter_map(|it| if let ItemRef::Track(t) = it { Some(t) } else { None })
                .filter(|&t| b.track(t).net == net)
                .flat_map(|t| [(t, b.track(t).seg.a), (t, b.track(t).seg.b)])
                .filter(|x| s.contains_point(x.1))
                .collect();
            if ends.iter().all(|x| x.1 != v.position) {
                out.extend(ends.into_iter().map(|x| x.0));
            }
        }
    }
    out.len()
}

/// The pads of `net` a track of it ends in, by layer: the EDA tool counts such a track as a
/// thermal spoke, not one that only passes over the pad.
fn led_pads(b: &Board, net: NetId) -> BTreeSet<(PadId, LayerId)> {
    let mut out = BTreeSet::new();
    for (_, t) in b.tracks().filter(|(_, t)| t.net == net) {
        for p in [t.seg.a, t.seg.b] {
            for it in b.query_rect(t.layer, Rect::from_center(p, 2, 2)) {
                if let ItemRef::Pad(pd) = it
                    && b.pad(pd).net == Some(net)
                    && b.pad(pd).shape_on(t.layer).is_some_and(|s| s.contains_point(p))
                {
                    out.insert((pd, t.layer));
                }
            }
        }
    }
    out
}

/// Reshapes the `Unfixed` copper of the nets of `board` that [`crate::keeps_shape`] has
/// nothing against (see the module). Returns the changes kept. Copper of the design's a run
/// holds is reached through [`crate::reshape_plain`]. With `own_pour`, tracks lying wholly
/// inside their own net's pour are taken off after each round
/// ([`crate::remove_own_pour_tracks`]): new ones, and old ones a run went on from.
pub fn clean_held(board: &mut Board, snap: Coord, own_pour: bool) -> usize {
    if !board.partitions.is_empty() {
        return 0;
    }
    let nets: Vec<NetId> = board
        .nets()
        .map(|(n, _)| n)
        .filter(|&n| crate::keeps_shape(board, n).is_none())
        .filter(|&n| board.tracks().any(|(_, t)| t.net == n && t.fixed == FixedState::Unfixed))
        .collect();
    router_core::memo::with_memo(|| reshape(board, &nets, snap.max(1), own_pour))
}

fn reshape(board: &mut Board, nets: &[NetId], snap: Coord, own_pour: bool) -> usize {
    // Tracks inside their own pour count too: no later stage takes new ones off.
    let start = kinds_of(&router_core::drc::check(board));
    let off_all = |b: &Board| b.nets().map(|(n, _)| off_centre(b, n)).sum();
    let off = off_all(board);
    let mut judge = Judged {
        cur: start.clone(),
        start,
        begin: board.clone(),
        whole: pours::Whole::of(board),
        off,
        off_most: off,
        changes: Vec::new(),
        tried: HashMap::new(),
        covered: Vec::new(),
        in_pour: false,
        snap,
        runs: 0,
    };
    let mut done = 0;
    for round in 0..ROUNDS {
        let mut flagged: Vec<(usize, NetId)> = nets.iter().map(|&n| (spots(board, n).len(), n)).collect();
        flagged.retain(|x| x.0 > 0);
        flagged.sort_by_key(|&(k, n)| (k, board.net(n).name.clone()));
        let before = done;
        for (_, net) in flagged {
            let t0 = std::time::Instant::now();
            let (was, runs) = (net_faults(board, net), judge.runs);
            let mut kept = 0;
            if round == 0 {
                kept += passes(board, net, &mut judge);
            }
            kept += mend(board, net, &mut judge);
            done += kept;
            tracing::debug!(
                target: "clean_held",
                net = %board.net(net).name,
                round,
                ?was,
                now = ?net_faults(board, net),
                kept,
                runs = judge.runs - runs,
                ms = t0.elapsed().as_secs_f64() * 1e3,
                "net"
            );
        }
        let changed = done > before;
        if own_pour {
            let was = board.clone();
            let removed = crate::remove_own_pour_tracks(board);
            if removed > 0 {
                done += removed;
                judge.cur = kinds_of(&router_core::drc::check(board));
                // Pours are judged against the start still.
                judge.whole.moved(&was, board);
                judge.off = off_all(board);
                for key in std::mem::take(&mut judge.covered) {
                    judge.tried.remove(&key);
                }
            }
        }
        if !changed {
            break;
        }
    }
    done
}

/// The optimiser's own passes over all of `net`, each kept or not as a whole.
fn passes(board: &mut Board, net: NetId, judge: &mut Judged) -> usize {
    type Pass = (&'static str, fn(&mut Board, NetId, Coord));
    let all: [Pass; 8] = [
        ("duplicates", |b, n, _| {
            opt::split_at_joins(b, n);
            opt::drop_duplicates(b, n);
        }),
        ("dangling", |b, n, _| {
            opt::remove_dangling(b, &[n]);
        }),
        ("tidy", |b, n, _| {
            opt::tidy(b, &[n]);
        }),
        ("overlaps", |b, n, s| {
            merge_overlaps(b, &[n], s);
        }),
        ("straighten", |b, n, s| {
            opt::straighten(b, &[n], s);
        }),
        ("acute", |b, n, s| {
            opt::fix_acute(b, &[n], s);
        }),
        ("mitre", |b, n, s| {
            opt::mitre(b, &[n], s);
        }),
        ("branches", |b, n, s| {
            opt::rejoin_branches(b, &[n], s);
        }),
    ];
    let mut kept = 0;
    for (name, pass) in all {
        let mut trial = board.clone();
        pass(&mut trial, net, judge.snap);
        kept += usize::from(judge.keeps(board, trial, net, name));
    }
    kept
}

/// Takes `net`'s faults away one at a time while a change is kept.
fn mend(board: &mut Board, net: NetId, judge: &mut Judged) -> usize {
    let mut kept = 0;
    loop {
        let spot = spots(board, net).into_iter().find(|s| judge.open(net, s.0, s.1, s.2));
        let Some((kind, l, p, named)) = spot else { return kept };
        let was = sum(&net_faults(board, net));
        let found = candidates(board, net, l, p, &named, judge.snap);
        let tried = found.len();
        let mut ranked: Vec<(usize, f64, &'static str, Board)> = found
            .into_par_iter()
            .map(|(what, mut b)| {
                heal(board, &mut b, net, p);
                (what, b)
            })
            .map(|(what, b)| (sum(&net_faults(&b, net)), changed(board, &b, net), what, b))
            .filter(|x| x.0 < was)
            .collect();
        ranked.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(b.2)));
        let better = ranked.len();
        let most = judge.runs + RUNS_EACH;
        judge.in_pour = false;
        let ok = ranked
            .into_iter()
            .take(JUDGED_EACH)
            .any(|(_, _, what, b)| judge.runs < most && judge.keeps(board, b, net, what));
        if ok {
            kept += 1;
        } else {
            tracing::debug!(target: "clean_held", net = %board.net(net).name, ?kind, layer = ?l, at = %board.at_mm(p), tried, better, "stays");
            judge.tried.insert((net, kind, l, p), judge.changes.len());
            if judge.in_pour {
                judge.covered.push((net, kind, l, p));
            }
        }
    }
}

/// Copies of `board`, each with one change that may take the fault of `net` at `p` on `l`
/// away: `named` are the tracks it names.
fn candidates(
    board: &Board,
    net: NetId,
    l: LayerId,
    p: Point,
    named: &[TrackId],
    snap: Coord,
) -> Vec<(&'static str, Board)> {
    let mut out: Vec<(&'static str, Board)> = Vec::new();
    // Where a track ends on another's inside, that one is two tracks.
    let mut base = board.clone();
    opt::split_at_joins(&mut base, net);
    let b = &base;
    let movable = |t: TrackId| {
        b.get_track(t).is_some_and(|t| t.fixed == FixedState::Unfixed && t.net == net && t.layer == l)
            && !b.arc_tracks.contains(&t)
            && !b.meander_tracks.contains(&t)
    };
    let mut near: Vec<TrackId> = named.iter().copied().filter(|&t| movable(t)).collect();
    let spots: Vec<Point> = std::iter::once(p)
        .chain(named.iter().filter_map(|&t| board.get_track(t)).flat_map(|t| [t.seg.a, t.seg.b]))
        .collect();
    for q in spots {
        for it in b.query_rect(l, Rect::from_center(q, 2, 2)) {
            if let ItemRef::Track(t) = it
                && movable(t)
                && b.track(t).shape().contains_point(q)
                && !near.contains(&t)
            {
                near.push(t);
            }
        }
    }
    near.sort();
    // Taken off: the run, or the track alone.
    for &t in &near {
        for run in [chain_of(b, net, t), vec![t]] {
            let mut c = b.clone();
            for id in run {
                c.remove_track(id);
            }
            let mut bare = c.clone();
            opt::strip_loose(&mut bare, net);
            out.push(("off", c));
            out.push(("off, with what hung on it", bare));
        }
    }
    // Laid again between two of its points.
    let chains = layout::net_chains(b, net);
    for ch in chains.iter().filter(|c| c.layer == l && c.tracks.iter().any(|t| near.contains(t))) {
        relaid(b, net, ch, &near, snap, &mut out);
    }
    // Branches moved onto a pad or via.
    let tees: Vec<Point> = layout::net_strict_tees(b, net)
        .into_iter()
        .filter(|v| v.layer == Some(l) && v.location.dist(p) < 10_000.0)
        .map(|v| v.location)
        .collect();
    for q in tees {
        out.extend(stars::trials(b, net, l, q).into_iter().map(|b| ("star", b)));
    }
    out
}

/// The run `ch` laid again by simple routes: pieces of it round the tracks of `near`, each
/// between its own ends or what is by them.
fn relaid(
    b: &Board,
    net: NetId,
    ch: &layout::PlainChain,
    near: &[TrackId],
    snap: Coord,
    out: &mut Vec<(&'static str, Board)>,
) {
    let n = ch.tracks.len();
    let free = |k: usize| b.track(ch.tracks[k]).fixed == FixedState::Unfixed && !b.arc_tracks.contains(&ch.tracks[k]);
    let mut tried: HashSet<(usize, usize)> = HashSet::new();
    for k in (0..n).filter(|&k| near.contains(&ch.tracks[k])) {
        for i in k.saturating_sub(REACH)..=k {
            for j in k + 1..=(k + 1 + REACH).min(n) {
                if (i..j).all(free) && tried.insert((i, j)) {
                    piece(b, net, ch, i, j, snap, out);
                }
            }
        }
    }
}

/// Points `i` to `j` of `ch` joined anew.
fn piece(
    b: &Board,
    net: NetId,
    ch: &layout::PlainChain,
    i: usize,
    j: usize,
    snap: Coord,
    out: &mut Vec<(&'static str, Board)>,
) {
    let own = &ch.tracks[i..j];
    let (from, to) = (ch.pts[i], ch.pts[j]);
    let widths: Vec<Coord> = own.iter().map(|&t| b.track(t).width).collect();
    let (wide, thin) = (*widths.iter().max().expect("a piece"), *widths.iter().min().expect("a piece"));
    let mut bare = b.clone();
    for &t in own {
        bare.remove_track(t);
    }
    // Inside the run its ends stay; at its ends what is there gives others.
    let starts = if i == 0 { ends_at_stop(&bare, net, ch.layer, from) } else { vec![Stop::At(from)] };
    let ends = if j == ch.tracks.len() { ends_at_stop(&bare, net, ch.layer, to) } else { vec![Stop::At(to)] };
    let mut pairs: Vec<(Point, Point)> = Vec::new();
    for s in &starts {
        for e in &ends {
            for x in s.towards(e.middle(), snap) {
                pairs.extend(e.towards(x, snap).into_iter().map(|y| (x, y)));
            }
            for y in e.towards(s.middle(), snap) {
                pairs.extend(s.towards(y, snap).into_iter().map(|x| (x, y)));
            }
        }
    }
    // In a via at its centre only, but for an end that stays.
    let centred = |p: Point| {
        !b.query_rect(ch.layer, Rect::from_center(p, 2, 2)).any(|it| {
            matches!(it, ItemRef::Via(v) if b.via(v).net == net && b.via(v).position != p
                && b.via(v).shape_on(ch.layer).is_some_and(|s| s.contains_point(p)))
        })
    };
    pairs.retain(|&(x, y)| (x == from || centred(x)) && (y == to || centred(y)));
    pairs.sort_by_key(|&(x, y)| (x.x, x.y, y.x, y.y));
    pairs.dedup();
    // Joining what the run joined, or something by it: some of each kind are tried.
    let home = |p: Point, at: Point| {
        let covers = |it: ItemRef| match it {
            ItemRef::Pad(_) | ItemRef::Via(_) => {
                bare.item_shape(it, ch.layer).is_some_and(|s| s.contains_point(p) && s.contains_point(at))
            }
            ItemRef::Track(t) => [p, at].iter().all(|&q| bare.track(t).seg.dist_to_point(q) <= 2.0),
            _ => false,
        };
        let box_ = Rect::from_center(at, 2, 2);
        p == at || bare.query_rect(ch.layer, box_).any(|it| bare.item_net(it) == Some(net) && covers(it))
    };
    let mut routes: Vec<(bool, usize, f64, Vec<Point>)> = Vec::new();
    for (x, y) in pairs.into_iter().filter(|(x, y)| x != y) {
        // Straight, though the ends are a hair off one line: no angle anyone can see.
        let d = y - x;
        let aside = d.x.abs().min(d.y.abs()).min((d.x.abs() - d.y.abs()).abs());
        let hair = (aside <= HAIR && x.dist(y) > 300.0 * aside as f64).then(|| vec![x, y]);
        for r in layout::simple_routes(x, y, snap, wide).into_iter().chain(hair) {
            let len: f64 = r.windows(2).map(|w| w[0].dist(w[1])).sum();
            routes.push((!(home(x, from) && home(y, to)), r.len(), len, r));
        }
    }
    routes.sort_by(|a, b| (a.0, a.1).cmp(&(b.0, b.1)).then(a.2.total_cmp(&b.2)).then_with(|| a.3.cmp(&b.3)));
    routes.dedup();
    for w in if wide == thin { vec![wide] } else { vec![wide, thin] } {
        let mut found = [0; 2];
        for (away, _, _, r) in &routes {
            if found[usize::from(*away)] < ROUTES_EACH && clear(&bare, net, ch.layer, w, r) {
                let mut c = bare.clone();
                if r.windows(2).all(|s| c.add_track(net, ch.layer, s[0], s[1], w, FixedState::Unfixed).is_ok()) {
                    found[usize::from(*away)] += 1;
                    opt::split_at_joins(&mut c, net);
                    out.push(("laid again", c));
                }
            }
        }
    }
}

/// Whether tracks along `route` keep off other nets, keepouts and the edge.
fn clear(b: &Board, net: NetId, l: LayerId, w: Coord, route: &[Point]) -> bool {
    let edge = b.edge_clearance(l) + w / 2;
    route.windows(2).all(|s| {
        b.segment_edge_ok(s[0], s[1], edge)
            && b.clearance_conflicts(&Shape::track(s[0], s[1], w), l, Some(net), ProbeKind::Track).is_empty()
    })
}

/// Where a run may end.
enum Stop {
    /// Here only.
    At(Point),
    /// Anywhere in this pad's copper on a line through its centre.
    Pad(Point, Shape),
    /// Anywhere on this track.
    Along(Segment),
}

impl Stop {
    fn middle(&self) -> Point {
        match self {
            Stop::At(p) | Stop::Pad(p, _) => *p,
            Stop::Along(s) => s.a.midpoint(s.b),
        }
    }

    /// The points to end a run from `p` at: the plain one, and those straight or at 45° from it.
    fn towards(&self, p: Point, snap: Coord) -> Vec<Point> {
        let on = |v: Coord| (v as f64 / snap as f64).round() as Coord * snap;
        match self {
            Stop::At(q) => vec![*q],
            Stop::Pad(c, s) => {
                let d = p - *c;
                let axes = [Point::new(1, 0), Point::new(0, 1), Point::new(1, 1), Point::new(1, -1)];
                let mut out = vec![*c];
                for u in axes {
                    // Off the centre across `u`, so the run comes in along it.
                    let across = Point::new(-u.y, u.x);
                    let k = (d.dot(across) / across.dot(across)) as Coord;
                    out.push(*c + across * k);
                    // Straight in on an axis instead, for a slanting run.
                    if u.x != 0 && u.y != 0 {
                        out.push(Point::new(c.x + d.x - d.y * u.x * u.y, c.y));
                        out.push(Point::new(c.x, c.y + d.y - d.x * u.x * u.y));
                    }
                }
                // Well inside, so the track's end is too.
                let (half, bb) = (|v: Coord| v / 4, s.bbox());
                out.retain(|q| (q.x - c.x).abs() <= half(bb.width()) && (q.y - c.y).abs() <= half(bb.height()));
                out.retain(|q| s.contains_point(*q));
                out.sort_by_key(|q| (q.dist2(*c), q.x, q.y));
                out.dedup();
                out
            }
            Stop::Along(s) => {
                let v = s.b - s.a;
                let n = v.x.abs().max(v.y.abs());
                let mut out = vec![s.a, s.b];
                if n == 0 || !(v.x == 0 || v.y == 0 || v.x.abs() == v.y.abs()) {
                    return out;
                }
                let t = Point::new(v.x.signum(), v.y.signum());
                for u in [Point::new(1, 0), Point::new(0, 1), Point::new(1, 1), Point::new(1, -1)] {
                    let det = t.cross(u);
                    if det != 0 {
                        // s.a + t·k on the line through p along u.
                        let k = (p - s.a).cross(u) / det;
                        let k = on(k as Coord);
                        if (0..=n).contains(&k) {
                            out.push(s.a + t * k);
                        }
                    }
                }
                out.sort_by_key(|q| (q.dist2(p), q.x, q.y));
                out.dedup();
                out
            }
        }
    }
}

/// What a run of `net` ending at `p` on `l` (taken off `b`) may end on: the point itself, the
/// pad or via there, or, near it, pads, vias and tracks.
fn ends_at_stop(b: &Board, net: NetId, l: LayerId, p: Point) -> Vec<Stop> {
    let mut out: Vec<(f64, Stop)> = vec![(-1.0, Stop::At(p))];
    for it in b.query_rect(l, Rect::from_center(p, LEAD, LEAD)).filter(|&it| b.item_net(it) == Some(net)) {
        match it {
            ItemRef::Pad(pd) => {
                let Some(s) = b.pad(pd).shape_on(l) else { continue };
                out.push((
                    if s.contains_point(p) { 0.0 } else { b.pad(pd).position.dist(p) },
                    Stop::Pad(b.pad(pd).position, s.clone()),
                ));
            }
            ItemRef::Via(v) => out.push((b.via(v).position.dist(p), Stop::At(b.via(v).position))),
            ItemRef::Track(t) => {
                let s = b.track(t).seg;
                out.push((s.dist_to_point(p), Stop::Along(s)));
            }
            _ => {}
        }
    }
    out.retain(|x| x.0 <= LEAD as f64);
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.truncate(5);
    out.into_iter().map(|x| x.1).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{Polygon, Stackup};

    const L: LayerId = LayerId(0);

    fn at(x: Coord, y: Coord) -> Point {
        Point::new(x * 10_000, y * 10_000)
    }

    /// `net` on a 40 × 20 mm board with 1 mm square pads at `pads` (in 10 µm).
    fn board(net: &str, pads: &[(Coord, Coord)]) -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(300_000, 150_000)));
        let mut b = Board::new(
            "t",
            Stackup::kicad_signal(2),
            rules,
            Polygon::from_rect(&Rect::new(Point::ORIGIN, at(4_000, 2_000))),
        );
        let n = b.add_net(net, None).unwrap();
        let ps = b.add_padstack(Padstack::smd("p", L, Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
        let pin = FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 };
        let fp = b.add_footprint(Footprint { name: "p".into(), pins: vec![pin], courtyard: None });
        for (k, &(x, y)) in pads.iter().enumerate() {
            let c = b.place_component(format!("U{k}"), fp, Placement::front(at(x, y), 0)).unwrap();
            b.connect_pad(b.component(c).pads[0], n).unwrap();
        }
        (b, n)
    }

    fn lay(b: &mut Board, n: NetId, pts: &[(Coord, Coord)], w: Coord) {
        for p in pts.windows(2) {
            b.add_track(n, L, at(p[0].0, p[0].1), at(p[1].0, p[1].1), w * 1_000, FixedState::Unfixed).unwrap();
        }
    }

    /// Cleans `b` up and checks what holds always: connected as before, no thinner, no DRC
    /// kind up. Returns the net's faults before and after.
    fn clean(b: &mut Board, n: NetId) -> (BTreeMap<K, usize>, BTreeMap<K, usize>) {
        let before = b.clone();
        clean_held(b, 1_000, false);
        assert!(copper_islands_of(b, n) <= copper_islands_of(&before, n));
        assert!(thinnest(b, n) >= thinnest(&before, n));
        assert!(carries_as_much(&before, &before, b, n));
        let was = kinds(&before);
        for (k, v) in kinds(b) {
            assert!(v <= was.get(&k).copied().unwrap_or(0), "{:?}", k.1);
        }
        (net_faults(&before, n), net_faults(b, n))
    }

    #[test]
    fn an_off_angle_run_goes_octilinear() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 850)]);
        lay(&mut b, n, &[(500, 500), (2_000, 850)], 400);
        let (was, now) = clean(&mut b, n);
        assert!(was.contains_key(&K::AngleGrid), "{was:?}");
        assert_eq!(now, BTreeMap::new());
        assert!(b.tracks().all(|(_, t)| t.width == 400_000));
    }

    #[test]
    fn copper_drawn_twice_or_folded_back_goes() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500)]);
        lay(&mut b, n, &[(500, 500), (2_000, 500)], 400);
        lay(&mut b, n, &[(900, 500), (1_500, 500)], 400);
        lay(&mut b, n, &[(2_000, 500), (1_700, 510)], 400);
        let (was, now) = clean(&mut b, n);
        assert!(was.contains_key(&K::SelfOverlap) && was.contains_key(&K::DuplicateSegment), "{was:?}");
        assert_eq!(now, BTreeMap::new());
        assert_eq!(b.tracks().count(), 1);
    }

    #[test]
    fn a_dangling_end_goes() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500)]);
        lay(&mut b, n, &[(500, 500), (2_000, 500), (2_000, 900)], 400);
        let (was, now) = clean(&mut b, n);
        assert_eq!((was.get(&K::Dangling), now.len()), (Some(&1), 0));
        assert_eq!(b.tracks().count(), 1);
    }

    /// A branch off the middle of a rail moves onto a pad.
    #[test]
    fn a_tee_moves_to_a_pad() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500), (1_000, 900)]);
        lay(&mut b, n, &[(500, 500), (2_000, 500)], 400);
        lay(&mut b, n, &[(1_000, 500), (1_000, 900)], 400);
        let (was, now) = clean(&mut b, n);
        assert!(was.contains_key(&K::MidTrackTee), "{was:?}");
        assert_eq!(now, BTreeMap::new());
        assert!(b.tracks().any(|(_, t)| t.seg == Segment::new(at(500, 500), at(2_000, 500))), "the rail stays");
    }

    /// Two strands of a rail are a loop, not a doubled run: both carry its current.
    #[test]
    fn a_parallel_strand_stays() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500)]);
        lay(&mut b, n, &[(500, 500), (2_000, 500)], 400);
        lay(&mut b, n, &[(500, 500), (600, 600), (1_890, 603), (2_000, 500)], 400);
        clean(&mut b, n);
        assert!(b.tracks().any(|(_, t)| t.seg.a.y.max(t.seg.b.y) > 5_500_000), "the strand is still there");
    }

    /// A switch node's copper may shrink, not grow, whatever fault that leaves.
    #[test]
    fn a_switch_node_does_not_grow() {
        for (net, off) in [("BUCK_SW", true), ("VCC", false)] {
            let (mut b, n) = board(net, &[(500, 500), (2_000, 850)]);
            lay(&mut b, n, &[(500, 500), (2_000, 850)], 400);
            let was = copper_len(&b, n);
            let (_, now) = clean(&mut b, n);
            assert_eq!(!now.is_empty(), off, "{net}: {now:?}");
            assert!(!off || copper_len(&b, n) <= was + 1_000.0);
        }
    }

    /// Vias stay, whatever hangs on them: only tracks may change.
    #[test]
    fn vias_stay() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500)]);
        let ps =
            b.add_padstack(Padstack::through("v", b.stackup().all(), Shape::circle(Point::ORIGIN, 225_000), 200_000));
        lay(&mut b, n, &[(500, 500), (2_000, 500), (2_000, 900)], 400);
        b.add_via(n, at(2_000, 900), ps, None, FixedState::Unfixed).unwrap();
        let was: Vec<_> = b.vias().map(|(id, v)| (id, v.clone())).collect();
        clean(&mut b, n);
        assert_eq!(b.vias().map(|(id, v)| (id, v.clone())).collect::<Vec<_>>(), was);
    }

    /// Copper the design locks is not touched on any net, though its faults stay.
    #[test]
    fn locked_copper_stays() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 850)]);
        b.add_track(n, L, at(500, 500), at(2_000, 850), 400_000, FixedState::UserFixed).unwrap();
        assert_eq!(clean_held(&mut b, 1_000, true), 0);
        assert_eq!(b.tracks().count(), 1);
    }

    /// A track only split on the way comes back in one piece, unless something joins it there.
    #[test]
    fn split_tracks_are_healed() {
        let (mut b, n) = board("VCC", &[(500, 500), (2_000, 500)]);
        lay(&mut b, n, &[(500, 500), (2_000, 500)], 400);
        for join in [false, true] {
            let mut c = b.clone();
            let ids: Vec<TrackId> = c.tracks().map(|x| x.0).collect();
            c.remove_track(ids[0]);
            lay(&mut c, n, &[(500, 500), (1_000, 500), (2_000, 500)], 400);
            if join {
                lay(&mut c, n, &[(1_000, 500), (1_000, 900)], 400);
            }
            heal(&b, &mut c, n, at(0, 0));
            assert_eq!(c.tracks().count(), if join { 3 } else { 1 });
        }
    }
}
