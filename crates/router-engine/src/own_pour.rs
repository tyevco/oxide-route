//! Tracks their own net's pour has made redundant, taken off the finished board.
//!
//! A supply or ground net is routed before its pours are judged (a zone on a routable
//! layer is cut by routing, so planning does not count on it), and where the pour is still
//! whole afterwards the net's tracks lie inside it: no copper, but tees and jogs.
//! [`remove_own_pour_tracks`] takes those off. The pour is filled over its own net's
//! tracks and around everything else, so it stays as it was, and with it the copper every
//! current of the net has: only tracks covered to their full width are taken
//! ([`router_core::drc::tracks_in_own_pour`] with no slack), so no path gets narrower.

use std::collections::{BTreeMap, HashSet};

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

/// Removes the `Unfixed` tracks lying wholly inside their own net's pour. A removal is kept
/// only if no net of theirs falls into more islands (pours refilled without the tracks) and
/// no DRC kind grows (`drc::check`: starved thermals and dangling ends included), and a
/// route's last step into a via's centre stays with the route; all are
/// tried at once, then those not beside what got worse, then halves of the rest, down to
/// single tracks. Tracks of pairs, match
/// groups and length windows, meanders and chords of drawn arcs stay. Returns how many
/// tracks went.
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
    let mut todo = vec![(found, true)];
    while let Some((ids, blame)) = todo.pop() {
        let ids = without_bared_ends(board, ids);
        if ids.is_empty() {
            continue;
        }
        if judged >= MAX_JUDGED {
            todo.push((ids, false));
            break;
        }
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
        if let [id] = ids[..] {
            let t = board.track(id);
            let (net, at) = (&board.net(t.net).name, board.at_mm(t.seg.a));
            tracing::debug!(target: "own_pour", %net, %at, worse = %worse.join(", "), "track in its own pour stays");
            continue;
        }
        // The tracks beside what got worse apart from the others, which are tried first.
        let spots = next.new_since(&now);
        let near = |id: &TrackId| {
            let t = board.track(*id);
            let sh = t.shape();
            spots.iter().any(|&(l, p)| l.is_none_or(|l| l == t.layer) && !sh.clearance_ok(&Shape::circle(p, 0), BLAME))
        };
        let (bad, good): (Vec<TrackId>, Vec<TrackId>) =
            if blame { ids.iter().partition(|id| near(id)) } else { (Vec::new(), Vec::new()) };
        if bad.is_empty() || good.is_empty() {
            let (a, b) = ids.split_at(ids.len() / 2);
            todo.push((b.to_vec(), false));
            todo.push((a.to_vec(), false));
        } else {
            todo.push((bad, false));
            todo.push((good, true));
        }
    }
    let left = todo.iter().map(|(ids, _)| ids.len()).sum::<usize>();
    tracing::debug!(target: "own_pour", removed, judged, not_judged = left, "tracks in their own pour");
    removed
}

/// `ids` less the tracks whose removal would leave another track's end in a via's copper off
/// its centre with nothing joining the two (KiCad `track_not_centered_on_via`): the last
/// step of a route into its via stays while the route does.
fn without_bared_ends(board: &Board, mut ids: Vec<TrackId>) -> Vec<TrackId> {
    loop {
        let gone: HashSet<TrackId> = ids.iter().copied().collect();
        let bares = |id: &TrackId| {
            let t = board.track(*id);
            [t.seg.a, t.seg.b].into_iter().any(|p| {
                let here: Vec<ItemRef> = board
                    .query_rect(t.layer, Rect::from_center(p, 0, 0))
                    .filter(|&it| board.item_net(it) == Some(t.net))
                    .collect();
                let off_centre = here.iter().any(|&it| match it {
                    ItemRef::Via(v) => {
                        board.via(v).position != p
                            && board.item_shape(it, t.layer).is_some_and(|s| s.contains_point(p))
                    }
                    _ => false,
                });
                // The tracks that stay and end here.
                let left = here.iter().filter(|&&it| {
                    matches!(it, ItemRef::Track(o) if !gone.contains(&o) && [board.track(o).seg.a, board.track(o).seg.b].contains(&p))
                });
                off_centre && left.count() == 1
            })
        };
        let kept: Vec<TrackId> = ids.iter().copied().filter(|id| !bares(id)).collect();
        if kept.len() == ids.len() {
            return ids;
        }
        ids = kept;
    }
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
