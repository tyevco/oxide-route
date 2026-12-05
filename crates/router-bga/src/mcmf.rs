//! Min-cost max-flow (successive shortest augmenting paths with Johnson potentials).
//!
//! Small and deterministic: Bellman-Ford seeds the potentials so edges may carry negative
//! costs (used to express priorities), then each augmentation runs Dijkstra on reduced
//! costs. Ties are broken by node index, so identical inputs always give identical flows.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Handle of an edge added with [`MinCostFlow::add_edge`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct EdgeId(usize);

#[derive(Clone, Debug)]
struct Edge {
    to: usize,
    cap: i64,
    cost: i64,
}

/// A flow network. Edges are stored in pairs (forward at even index, residual at odd).
#[derive(Clone, Debug, Default)]
pub struct MinCostFlow {
    adj: Vec<Vec<usize>>,
    edges: Vec<Edge>,
    original_cap: Vec<i64>,
}

const INF: i64 = i64::MAX / 4;

impl MinCostFlow {
    /// A network with `n` nodes.
    pub fn new(n: usize) -> Self {
        MinCostFlow { adj: vec![Vec::new(); n], edges: Vec::new(), original_cap: Vec::new() }
    }

    /// Adds a node and returns its index.
    pub fn add_node(&mut self) -> usize {
        self.adj.push(Vec::new());
        self.adj.len() - 1
    }

    /// Number of nodes.
    pub fn node_count(&self) -> usize {
        self.adj.len()
    }

    /// Adds a directed edge `u → v` with capacity `cap ≥ 0` and per-unit `cost`.
    pub fn add_edge(&mut self, u: usize, v: usize, cap: i64, cost: i64) -> EdgeId {
        debug_assert!(cap >= 0);
        let id = self.edges.len();
        self.edges.push(Edge { to: v, cap, cost });
        self.edges.push(Edge { to: u, cap: 0, cost: -cost });
        self.original_cap.push(cap);
        self.adj[u].push(id);
        self.adj[v].push(id + 1);
        EdgeId(id)
    }

    /// Flow currently on an edge.
    pub fn flow(&self, e: EdgeId) -> i64 {
        self.original_cap[e.0 / 2] - self.edges[e.0].cap
    }

    /// Sends up to `limit` units from `s` to `t` at minimum total cost among maximum flows
    /// (up to `limit`). Returns `(flow, cost)`. The network must not contain a negative
    /// cycle reachable from `s`.
    pub fn solve(&mut self, s: usize, t: usize, limit: i64) -> (i64, i64) {
        let n = self.adj.len();
        // Bellman-Ford potentials (handles negative edge costs).
        let mut h = vec![INF; n];
        h[s] = 0;
        for _ in 0..n {
            let mut changed = false;
            for u in 0..n {
                if h[u] == INF {
                    continue;
                }
                for &e in &self.adj[u] {
                    let ed = &self.edges[e];
                    if ed.cap > 0 && h[u] + ed.cost < h[ed.to] {
                        h[ed.to] = h[u] + ed.cost;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        for v in &mut h {
            if *v == INF {
                *v = 0;
            }
        }

        let (mut flow, mut cost) = (0i64, 0i64);
        let mut dist = vec![INF; n];
        let mut prev: Vec<Option<usize>> = vec![None; n];
        while flow < limit {
            dist.fill(INF);
            prev.fill(None);
            dist[s] = 0;
            let mut heap = BinaryHeap::new();
            heap.push(Reverse((0i64, s)));
            while let Some(Reverse((d, u))) = heap.pop() {
                if d > dist[u] {
                    continue;
                }
                for &e in &self.adj[u] {
                    let ed = &self.edges[e];
                    if ed.cap <= 0 {
                        continue;
                    }
                    let nd = d + ed.cost + h[u] - h[ed.to];
                    if nd < dist[ed.to] {
                        dist[ed.to] = nd;
                        prev[ed.to] = Some(e);
                        heap.push(Reverse((nd, ed.to)));
                    }
                }
            }
            if dist[t] == INF {
                break;
            }
            for v in 0..n {
                if dist[v] < INF {
                    h[v] += dist[v];
                }
            }
            // Bottleneck along the path.
            let mut push = limit - flow;
            let mut v = t;
            while let Some(e) = prev[v] {
                push = push.min(self.edges[e].cap);
                v = self.edges[e ^ 1].to;
            }
            let mut v = t;
            while let Some(e) = prev[v] {
                self.edges[e].cap -= push;
                self.edges[e ^ 1].cap += push;
                cost += push * self.edges[e].cost;
                v = self.edges[e ^ 1].to;
            }
            flow += push;
        }
        (flow, cost)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn assignment_finds_the_optimum() {
        // 3 workers × 3 jobs; optimal assignment cost is 5 (w0→j1, w1→j0, w2→j2).
        let cost = [[4, 1, 3], [2, 0, 5], [3, 2, 2]];
        let mut g = MinCostFlow::new(8);
        let (s, t) = (6, 7);
        let mut e = Vec::new();
        for (w, row) in cost.iter().enumerate() {
            g.add_edge(s, w, 1, 0);
            g.add_edge(3 + w, t, 1, 0);
            for (j, &c) in row.iter().enumerate() {
                e.push(((w, j), g.add_edge(w, 3 + j, 1, c)));
            }
        }
        assert_eq!(g.solve(s, t, i64::MAX), (3, 5));
        let chosen: Vec<_> = e.iter().filter(|(_, id)| g.flow(*id) == 1).map(|(wj, _)| *wj).collect();
        assert_eq!(chosen, [(0, 1), (1, 0), (2, 2)]);
    }

    #[test]
    fn negative_costs_express_priority_and_capacity_limits_flow() {
        // Two sources compete for one slot; the one with the bigger bonus wins.
        let mut g = MinCostFlow::new(5);
        let (s, t, slot) = (0, 4, 3);
        let a = g.add_edge(s, 1, 1, -10);
        let b = g.add_edge(s, 2, 1, -50);
        g.add_edge(1, slot, 1, 0);
        g.add_edge(2, slot, 1, 0);
        g.add_edge(slot, t, 1, 0);
        assert_eq!(g.solve(s, t, i64::MAX), (1, -50));
        assert_eq!((g.flow(a), g.flow(b)), (0, 1));
    }

    #[test]
    fn rerouting_through_residual_edges() {
        // Greedy shortest path first takes s→a→b→t; the second unit must undo a→b.
        let mut g = MinCostFlow::new(4);
        let (s, a, b, t) = (0, 1, 2, 3);
        g.add_edge(s, a, 1, 1);
        g.add_edge(s, b, 1, 5);
        let ab = g.add_edge(a, b, 1, 1);
        g.add_edge(a, t, 1, 5);
        g.add_edge(b, t, 1, 1);
        assert_eq!(g.solve(s, t, i64::MAX), (2, 12));
        assert_eq!(g.flow(ab), 0);
        // A limit caps the flow.
        let mut g2 = MinCostFlow::new(2);
        g2.add_edge(0, 1, 10, 3);
        assert_eq!(g2.solve(0, 1, 4), (4, 12));
    }
}
