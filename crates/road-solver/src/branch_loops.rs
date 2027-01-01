// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Branches that come back to the route.
//!
//! A road can leave the route, fork, and come back to it through the other arm of the fork: the
//! old road beside the new one, the triangle of a junction. Such a branch is not a road that is
//! closed, and a fence on it stands across a way that is really open, right beside the route.

use std::collections::{BTreeSet, HashMap, HashSet};

use crate::graph::RoadGraph;

/// Longest way round (m), from the route out along the branch and back to it, that still makes
/// the branch a link of the junction.
pub(crate) const LOOP_MAX_M: f64 = 200.0;

/// The edges of the shortest way from `from` to a node of the route that uses neither the route
/// nor `walked`, when it is no longer than `budget_m`. A branch already at the route gives an
/// empty way.
pub(crate) fn way_back(
    graph: &RoadGraph,
    incident: &HashMap<u64, Vec<usize>>,
    main_nodes: &HashSet<u64>,
    main_edges: &HashSet<usize>,
    walked: &HashSet<usize>,
    from: u64,
    budget_m: f64,
) -> Option<Vec<usize>> {
    let length_mm = |edge: usize| {
        let points = &graph.edges[edge].points;
        let length: f64 = points.windows(2).map(|w| w[0].dist(w[1])).sum();
        (length * 1000.0).round() as u64
    };
    let budget_mm = (budget_m.max(0.0) * 1000.0) as u64;
    // Dijkstra on whole millimetres, so that equal ways are settled by the node's number.
    let mut open: BTreeSet<(u64, u64)> = BTreeSet::from([(0, from)]);
    let mut reached: HashMap<u64, (u64, Option<(u64, usize)>)> = HashMap::from([(from, (0, None))]);
    while let Some((run, node)) = open.pop_first() {
        if main_nodes.contains(&node) {
            let mut way = Vec::new();
            let mut at = node;
            while let Some(&(_, Some((before, edge)))) = reached.get(&at) {
                way.push(edge);
                at = before;
            }
            way.reverse();
            return Some(way);
        }
        for &edge in incident.get(&node).into_iter().flatten() {
            if walked.contains(&edge) || main_edges.contains(&edge) {
                continue;
            }
            let e = &graph.edges[edge];
            let next = if e.from_node == node { e.to_node } else { e.from_node };
            let total = run + length_mm(edge);
            if total > budget_mm || reached.get(&next).is_some_and(|&(best, _)| best <= total) {
                continue;
            }
            if let Some((best, _)) = reached.insert(next, (total, Some((node, edge)))) {
                open.remove(&(best, next));
            }
            open.insert((total, next));
        }
    }
    None
}
