//! Tracks their own net's pour has made redundant, taken off the finished board.
//!
//! A supply or ground net is routed before its pours are judged (a zone on a routable
//! layer is cut by routing, so planning does not count on it), and where the pour is still
//! whole afterwards the net's tracks lie inside it: no copper, but tees and jogs.
//! [`remove_own_pour_tracks`] takes those off. The pour is filled over its own net's
//! tracks and around everything else, so it stays as it was, and with it the copper every
//! current of the net has: only tracks covered to their full width are taken
//! ([`router_core::drc::tracks_in_own_pour`] with no slack), so no path gets narrower.

use std::collections::{BTreeMap, HashMap, HashSet};

use router_core::board::FixedState;
use router_core::connectivity::{items_by_net, net_islands};
use router_core::drc::{ViolationKind, tracks_in_own_pour};
use router_core::geom::{Rect, Shape};
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::units::{Coord, UM};
use router_core::{Board, LayerId, Point};

/// Whole-board DRC runs the pass may spend; what is not judged by then stays.
const MAX_JUDGED: usize = 40;

/// How far from a new DRC item the tracks taken for its cause reach.
const BLAME: Coord = 500 * UM;

/// Removes the `Unfixed` tracks lying wholly inside their own net's pour (the pipeline's stage
/// unlocks the design's own for it too, unless told to keep them). A removal is kept
/// only if no net of theirs falls into more islands (pours refilled without the tracks) and
/// no DRC kind grows (`drc::judge`: starved thermals and dangling ends included). A run
/// goes whole, down to the pads, vias and tracks that hold what stays, or not at all: where
/// a piece of it is not covered, or may not go, the pieces that would leave that one's end
/// loose in the pour stay with it ([`without_bared_ends`]). All are tried at once, then
/// those not beside what got worse, then halves of the rest, down to single runs
/// ([`runs`]). Tracks of pairs, match groups and length windows, meanders and chords of
/// drawn arcs stay. Returns how many tracks went.
pub fn remove_own_pour_tracks(board: &mut Board) -> usize {
    let measured = |n: NetId| {
        board.diff_pair_of(n).is_some()
            || board.match_groups.iter().any(|g| g.nets.contains(&n) || g.reference == Some(n))
            || board.length_windows.iter().any(|w| w.nets.contains(&n))
    };
    let mut found: Vec<TrackId> = tracks_in_own_pour(board, 0)
        .into_iter()
        .filter(|id| {
            board.track(*id).fixed == FixedState::Unfixed
                && !board.arc_tracks.contains(id)
                && !board.meander_tracks.contains(id)
                && !measured(board.track(*id).net)
        })
        .collect();
    if found.is_empty() {
        return 0;
    }
    // Neighbours together, so the halves of a failed try stay local.
    found.sort_by_key(|&id| {
        let t = board.track(id);
        (t.net, t.layer, t.seg.a.x.min(t.seg.b.x), t.seg.a.y.min(t.seg.b.y), id)
    });
    let nets: HashSet<NetId> = found.iter().map(|&id| board.track(id).net).collect();
    let mut now = State::of(board, &nets);
    let mut judged = 1;
    let mut removed = 0;
    // What has gone changes which tracks hold each other: the runs left are made up again
    // until none is new.
    let mut refused: HashSet<Vec<TrackId>> = HashSet::new();
    let mut spent = false;
    while !spent {
        found.retain(|&id| board.get_track(id).is_some());
        let mut units = runs(board, &without_bared_ends(board, found.clone()));
        units.retain(|u| !refused.contains(u));
        let before = (removed, refused.len());
        let mut todo = vec![(units, true)];
        while let Some((units, blame)) = todo.pop() {
            // A run that would bare what an earlier try left waits for the next round.
            let units = whole(board, units);
            if units.is_empty() {
                continue;
            }
            if judged >= MAX_JUDGED {
                spent = true;
                break;
            }
            let ids = units.concat();
            let mut trial = board.clone();
            for &id in &ids {
                trial.remove_track(id);
            }
            let next = State::of(&trial, &nets);
            judged += 1;
            let worse = next.worse_than(&now);
            if worse.is_empty() {
                *board = trial;
                now = next;
                removed += ids.len();
                continue;
            }
            if let [run] = &units[..] {
                let t = board.track(run[0]);
                let (net, at) = (&board.net(t.net).name, board.at_mm(t.seg.a));
                tracing::debug!(target: "own_pour", %net, %at, tracks = run.len(), worse = %worse.join(", "), "run in its own pour stays");
                refused.insert(run.clone());
                continue;
            }
            // The runs beside what got worse apart from the others, which are tried first.
            let spots = next.new_since(&now);
            let near = |id: &TrackId| {
                let t = board.track(*id);
                let sh = t.shape();
                spots
                    .iter()
                    .any(|&(l, p)| l.is_none_or(|l| l == t.layer) && !sh.clearance_ok(&Shape::circle(p, 0), BLAME))
            };
            let (bad, good): (Vec<_>, Vec<_>) =
                if blame { units.iter().cloned().partition(|u| u.iter().any(near)) } else { (Vec::new(), Vec::new()) };
            if bad.is_empty() || good.is_empty() {
                let (a, b) = units.split_at(units.len() / 2);
                todo.push((b.to_vec(), false));
                todo.push((a.to_vec(), false));
            } else {
                todo.push((bad, false));
                todo.push((good, true));
            }
        }
        if (removed, refused.len()) == before {
            break;
        }
    }
    let left = found.iter().filter(|&&id| board.get_track(id).is_some()).count();
    tracing::debug!(target: "own_pour", removed, judged, spent, left, "tracks in their own pour");
    removed
}

/// How firmly the point `p` of a track of `net` on `layer` is held by the net's copper other
/// than `track` and the tracks of `gone`: 2 in a pad, on a via's centre or on another
/// track's centre line, 1 only in the copper of a via or track (KiCad's
/// `track_not_centered_on_via` where it is a via's), 0 loose.
fn held(board: &Board, track: TrackId, p: Point, gone: &HashSet<TrackId>) -> u8 {
    let (net, layer) = (board.track(track).net, board.track(track).layer);
    board
        .query_rect(layer, Rect::from_center(p, 0, 0))
        .filter(|&it| board.item_net(it) == Some(net))
        .map(|it| {
            let centred = match it {
                ItemRef::Track(o) if o == track || gone.contains(&o) => return 0,
                ItemRef::Track(o) => board.track(o).seg.contains_point(p),
                ItemRef::Via(v) => board.via(v).position == p,
                ItemRef::Pad(_) => true,
                _ => return 0,
            };
            let covers = board.item_shape(it, layer).is_some_and(|s| s.contains_point(p));
            u8::from(covers) * (1 + u8::from(centred))
        })
        .max()
        .unwrap_or(0)
}

/// The tracks of `id`'s net and layer, itself not, with an end in its copper that is held
/// less firmly ([`held`]) once the tracks of `gone` are: what removing `id` with them bares.
fn bared_by(board: &Board, id: TrackId, gone: &HashSet<TrackId>) -> Vec<TrackId> {
    let t = board.track(id);
    let shape = t.shape();
    let none = HashSet::new();
    board
        .query_rect(t.layer, shape.bbox())
        .filter_map(|it| match it {
            ItemRef::Track(o) if o != id && board.track(o).net == t.net => Some(o),
            _ => None,
        })
        .filter(|&o| {
            let s = board.track(o).seg;
            [s.a, s.b]
                .into_iter()
                .any(|p| shape.contains_point(p) && held(board, o, p, gone) < held(board, o, p, &none))
        })
        .collect()
}

/// `ids` less the tracks whose removal would leave an end of a track that stays on no pad,
/// via or track of its net, or off the centre of the via it is in, where it now is held:
/// taken with the others they would leave a stub in the pour. What stays for that reason
/// holds on to its own neighbours in turn, so a run stays from there to its next anchor.
fn without_bared_ends(board: &Board, mut ids: Vec<TrackId>) -> Vec<TrackId> {
    loop {
        let gone: HashSet<TrackId> = ids.iter().copied().collect();
        let count = ids.len();
        ids.retain(|&id| bared_by(board, id, &gone).iter().all(|o| gone.contains(o)));
        if ids.len() == count {
            return ids;
        }
    }
}

/// The runs of `units` that can go together, each whole, without baring an end.
fn whole(board: &Board, mut units: Vec<Vec<TrackId>>) -> Vec<Vec<TrackId>> {
    loop {
        let go: HashSet<TrackId> = without_bared_ends(board, units.concat()).into_iter().collect();
        let count = units.len();
        units.retain(|u| u.iter().all(|id| go.contains(id)));
        if units.len() == count {
            return units;
        }
    }
}

/// `ids` in runs: tracks one of which cannot go without baring an end of the other are of
/// one run, so a run ends at pads, vias and junctions. In the order of their first tracks.
fn runs(board: &Board, ids: &[TrackId]) -> Vec<Vec<TrackId>> {
    let index: HashMap<TrackId, usize> = ids.iter().enumerate().map(|(k, &id)| (id, k)).collect();
    let mut links = vec![Vec::new(); ids.len()];
    for (k, &id) in ids.iter().enumerate() {
        for o in bared_by(board, id, &HashSet::from([id])) {
            if let Some(&j) = index.get(&o) {
                links[k].push(j);
                links[j].push(k);
            }
        }
    }
    let mut seen = vec![false; ids.len()];
    let mut out = Vec::new();
    for k in 0..ids.len() {
        let mut run = Vec::new();
        let mut open = vec![k];
        while let Some(j) = open.pop() {
            if !std::mem::replace(&mut seen[j], true) {
                run.push(j);
                open.extend(&links[j]);
            }
        }
        if !run.is_empty() {
            run.sort_unstable();
            out.push(run.into_iter().map(|j| ids[j]).collect());
        }
    }
    out
}

/// What a removal is judged by: DRC items per kind (errors apart) and islands per net.
struct State {
    items: BTreeMap<(bool, ViolationKind), Vec<Spot>>,
    islands: BTreeMap<NetId, usize>,
}

/// Where a DRC item is.
type Spot = (Option<LayerId>, Point);

impl State {
    fn of(board: &Board, nets: &HashSet<NetId>) -> State {
        let r = router_core::drc::judge(board);
        let mut items: BTreeMap<_, Vec<Spot>> = BTreeMap::new();
        for (e, v) in r.violations.iter().map(|v| (true, v)).chain(r.warnings.iter().map(|v| (false, v))) {
            items.entry((e, v.kind)).or_default().push((v.layer, v.location));
        }
        let by_net = items_by_net(board);
        let islands = nets.iter().map(|&n| (n, net_islands(board, &by_net[n]).len())).collect();
        State { items, islands }
    }

    /// The kinds there are more items of than in `before`: with how many there were and are.
    fn grown<'a>(&'a self, before: &'a State) -> impl Iterator<Item = (ViolationKind, &'a [Spot], &'a [Spot])> {
        self.items.iter().filter_map(|(k, now)| {
            let was = before.items.get(k).map_or(&[][..], Vec::as_slice);
            (now.len() > was.len()).then_some((k.1, was, now.as_slice()))
        })
    }

    /// What there is more of than in `before`.
    fn worse_than(&self, before: &State) -> Vec<String> {
        let islands = self.islands.iter().filter(|&(n, &k)| k > before.islands[n]).map(|_| "islands".to_owned());
        self.grown(before).map(|(k, was, now)| format!("{k:?} {}->{}", was.len(), now.len())).chain(islands).collect()
    }

    /// Where the items of the kinds that grew are that `before` had not.
    fn new_since(&self, before: &State) -> Vec<Spot> {
        self.grown(before).flat_map(|(_, was, now)| now.iter().filter(|s| !was.contains(s)).copied()).collect()
    }
}
