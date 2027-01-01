// SPDX-License-Identifier: AGPL-3.0-or-later

//! The AI line of an open world: one closed loop of the roads the build draws at full quality that
//! never turns round.
//!
//! A stage's AI line is its route and a circuit's is its lap; an open world had neither, so the
//! line was whatever way the car happened to spawn on — a few hundred metres, with no way to
//! leave it — while the AI, the minimap and the timing all follow that line. What an open world
//! needs is a drive through the requested area that comes back to where it started, and that is
//! what this module plans, on the graph.
//!
//! The line has one hard rule, because of what the game can do with it: **it never turns round**.
//! An AI car follows the line forwards; where the line comes back over the same asphalt the other
//! way the car meets itself head on and either stops or crashes. A line that goes down a dead end
//! and back is exactly that, so dead ends are not on it:
//!
//! * only the ways of the full-quality band are eligible (see [`crate::reach`]), so the line never
//!   enters a ribbon, a closure fence or the road that is only drawn as decor;
//! * the eligible ways of the network the spawn belongs to are cut down to their cyclic part — the
//!   *2-core*: a way that ends in a junction of one way (a dead end, a lane that goes nowhere) is
//!   dropped, again and again, until every junction keeps at least two ways. Dead-end lanes stay
//!   drivable for the player; they are just not on the AI line;
//! * a closed drive has to pass every junction it uses an even number of times, so the junctions an
//!   odd number of ways enter are paired along the shortest paths between them and those paths are
//!   left out of the loop. What remains is driven once, every way exactly once and in one
//!   direction: an Euler circuit, so no way is driven twice in the same direction and no way is
//!   driven twice at all. The line therefore has no reversal in it, at any junction;
//! * a band with no cycle in it at all (the roads are a tree, which is what a small requested area
//!   in the countryside gives) has no such loop to give; the line then falls back to the postman
//!   tour of the network, which drives the dead ends out and back, and says so: [`AiLoopMode`]
//!   marks it, [`AiLoop::reversals`] counts the turns and the build journal and the audit report
//!   them;
//! * the total is capped at [`AI_LOOP_MAX_M`]; past the cap the least important ways are given up
//!   first (a track before a residential street, those before a secondary road).
//!
//! The postman tour of the fallback is the classic construction: the odd junctions are paired along
//! the shortest paths between them, each of those paths is a stretch that has to be driven twice,
//! and driving it twice is what turns the network into one that can be covered in a single closed
//! walk; what is left is oriented along an Euler trail of each remainder, so every vertex is
//! entered as often as it is left, and the walk of the resulting balanced digraph is the line.
//! Every choice is made in index order over ordered sets, so the same graph always gives the same
//! line, byte for byte.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::graph::RoadGraph;
use crate::types::HighwayKind;

/// Longest a generated AI loop may be driven (m).
///
/// A lap of an open world is not a lap, but the game, the timing and Content Manager still treat
/// the line as one: at a rough 90 km/h average this is twenty minutes of driving, which is as long
/// as a line stays usable (and as big as the file, the preview and the AI's memory reasonably go).
pub const AI_LOOP_MAX_M: f64 = 30_000.0;

/// How far to the right of the middle of the way the AI line of an open world runs (m).
///
/// A closed tour of a network with dead ends in it drives those ends out and back, so two passes of
/// the line cover the same asphalt in opposite directions. A metre or so apart they are two lanes
/// of the same road, as a car drives them, instead of one line over itself: the way out keeps the
/// middle where the grid is drawn, and the way back is on its own half. A car placed on a dummy of
/// the grid then has the pass it is meant to follow as the nearest one, and the AI keeps its side.
pub const AI_LOOP_LANE_M: f64 = 0.6;

/// How many times the budget of a network that does not fit the cap is halved.
///
/// Each probe is a whole tour of a subset of the graph, and halving the budget finds a line within
/// a per mille of the largest grown network that fits in ten of them. Nothing of this runs for a
/// network that already fits: the tour of a whole open world's full-quality band usually does.
const BUDGET_SEARCH_STEPS: usize = 10;

/// Shortest way that is worth driving (m): an edge shorter than this is a tag split, not a road.
const MIN_LOOP_EDGE_M: f64 = 0.5;

/// What a metre of the spawn way costs when the odd junctions are paired, as a multiple of its
/// own length.
///
/// The line leaves the spawn way at its very first metre, so a stretch of it that is driven twice
/// would put a second point of the line back at the spawn, facing the other way — the car would be
/// placed on the one that goes against it. The pairing therefore avoids driving the spawn way twice
/// whenever some other stretch of the network can take that second pass instead.
const SPAWN_WAY_REPEAT_COST: f64 = 6.0;

/// One way driven by the loop, in the direction the loop drives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct AiLoopStep {
    pub edge_idx: usize,
    /// `true` when the loop drives the way from its `from_node` to its `to_node`.
    pub forward: bool,
}

/// Where the line of an open world comes from, which decides whether it can be driven at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiLoopMode {
    /// The cyclic part of the network, driven once: the line comes back to where it started
    /// without turning round anywhere. What the AI needs.
    Core,
    /// The network has no way round through the spawn (its roads are a tree), so the line is the
    /// tour of it: it drives every dead end out and back and turns round at each one. Flagged,
    /// because the AI cannot follow that.
    Tour,
}

impl AiLoopMode {
    /// Whether the line has to be reported as undrivable by the AI (`ai/reversal`).
    pub fn turns_round(self) -> bool {
        matches!(self, AiLoopMode::Tour)
    }
}

/// A closed AI line for an open world.
#[derive(Debug, Clone, PartialEq)]
pub struct AiLoop {
    /// The ways of the loop in the order it drives them. The first one is the way the spawn stands
    /// on and the last one comes back to the node the first one left, so the line closes on
    /// itself; when the spawn road is not part of the cyclic network the line starts on the
    /// junction of the loop nearest to it, and the caller moves the grid there.
    pub steps: Vec<AiLoopStep>,
    /// Length of the line (m): every distinct way once, plus the ways that are driven out and back.
    pub length_m: f64,
    /// Length of the distinct ways the line drives (m).
    pub driven_m: f64,
    /// Length of the ways of the full-quality band, in metres: how much road the line covers.
    pub network_m: f64,
    /// How the line was planned ([`AiLoopMode`]).
    pub mode: AiLoopMode,
    /// Length of the cyclic part of the network the spawn belongs to (m): how much road the line
    /// could drive without turning round, whether it drives it or not.
    pub core_m: f64,
    /// How many times the line turns round on itself: `0` for [`AiLoopMode::Core`].
    pub reversals: usize,
}

impl AiLoop {
    /// Share of the full-quality band's road the line drives, `0.0..=1.0`.
    pub fn coverage(&self) -> f64 {
        if self.network_m <= 0.0 {
            return 0.0;
        }
        (self.driven_m / self.network_m).clamp(0.0, 1.0)
    }
}

/// Plans the closed AI line of an open world.
///
/// `allowed` is the set of ways the build draws at full quality (the ways of
/// [`crate::reach::Band::Full`]) and `start_edge` the way the spawn stands on: the line leaves it
/// in that way's own direction, so the car faces the line it has to follow the moment it is placed.
/// When the spawn way is not part of the cyclic network the line cannot start on it — a line that
/// reached it would have to come back over it — and it starts on the junction of the loop nearest
/// the spawn instead, which is where the caller puts the grid.
///
/// Returns `None` when there is nothing to plan: the spawn way is not drivable, has no length, or
/// is not one of the ways built at full quality (a spawn on a trimmed way or outside the band has
/// no network to tour, and the caller keeps the plain line it had).
pub fn plan_ai_loop(
    graph: &RoadGraph,
    allowed: &BTreeSet<usize>,
    start_edge: usize,
) -> Option<AiLoop> {
    if !is_loop_edge(graph, start_edge) || !allowed.contains(&start_edge) {
        return None;
    }
    let band: BTreeSet<usize> = allowed
        .iter()
        .copied()
        .filter(|&idx| is_loop_edge(graph, idx))
        .collect();
    if band.is_empty() {
        return None;
    }
    let network_m: f64 = band.iter().map(|&idx| graph.edges[idx].length_m).sum();
    let start = &graph.edges[start_edge];
    let adj = adjacency(graph, &band);
    let (_, network) = component_of(&adj, start.from_node);
    if !network.contains(&start_edge) {
        return None;
    }

    // 1. The cyclic part of the network: the only closed drive that never has to turn round. Dead
    // ends are dropped from it, so a lane that goes nowhere stays drivable but is not on the line.
    let core = two_core(&adj, &network);
    let core_m: f64 = core.iter().map(|&idx| graph.edges[idx].length_m).sum();
    if !core.is_empty() {
        if let Some(mut loop_) = core_loop(graph, &adj, &network, &core, start_edge) {
            loop_.network_m = network_m;
            loop_.core_m = core_m;
            return Some(loop_);
        }
    }

    // 2. The network has no way round: every closed drive of it has to come back over the same
    // asphalt, so the line is the tour of the whole network, which is what the drive of the area
    // can offer. It is marked, counted and reported.
    let mut tour = tour_of(graph, &band, start_edge);
    if tour
        .as_ref()
        .map_or(false, |tour| tour.length_m <= AI_LOOP_MAX_M)
    {
        let mut tour = tour.take().expect("a tour that fits the cap");
        tour.network_m = network_m;
        tour.core_m = core_m;
        tour.mode = AiLoopMode::Tour;
        tour.reversals = turn_arounds(&tour.steps);
        return Some(tour);
    }

    // Over the cap the line keeps the most important roads it can afford. The ways are grown from
    // the spawn way outwards, the class of each one first and the longest first among equals, and
    // the budget of that growth is searched: what the tour of a grown set measures is not linear in
    // its length (a way that is given up moves the pairing of the odd junctions with it), so the
    // budget is halved rather than computed.
    let mut shortest: Option<AiLoop> = None;
    let take = |tour: AiLoop, shortest: &mut Option<AiLoop>| {
        if shortest
            .as_ref()
            .map_or(true, |best| tour.length_m > best.length_m)
        {
            *shortest = Some(tour);
        }
    };
    let mut only = BTreeSet::new();
    only.insert(start_edge);
    if let Some(tour) = tour_of(graph, &only, start_edge) {
        take(tour, &mut shortest);
    }
    let mut fits = graph.edges[start_edge].length_m;
    let mut over = network_m;
    for _ in 0..BUDGET_SEARCH_STEPS {
        let budget = 0.5 * (fits + over);
        if budget <= fits || budget >= over {
            break;
        }
        let grown = grow_from(graph, &band, start_edge, budget);
        match tour_of(graph, &grown, start_edge) {
            Some(tour) if tour.length_m <= AI_LOOP_MAX_M => {
                fits = budget;
                take(tour, &mut shortest);
            }
            _ => over = budget,
        }
    }
    shortest.map(|mut tour| {
        tour.network_m = network_m;
        tour.core_m = core_m;
        tour.mode = AiLoopMode::Tour;
        tour.reversals = turn_arounds(&tour.steps);
        tour
    })
}

/// How often the line turns round on itself: the pairs of ways it drives one after the other and
/// in opposite directions are a U-turn at the junction between them.
fn turn_arounds(steps: &[AiLoopStep]) -> usize {
    let mut turns = 0;
    for pair in steps.windows(2) {
        if pair[0].edge_idx == pair[1].edge_idx && pair[0].forward != pair[1].forward {
            turns += 1;
        }
    }
    // The line is closed: the last way and the first one meet at the spawn.
    if steps.len() >= 2 {
        let (first, last) = (steps[0], steps[steps.len() - 1]);
        if first.edge_idx == last.edge_idx && first.forward != last.forward {
            turns += 1;
        }
    }
    turns
}

/// Whether a way can be part of the loop at all: drivable, drawn as a road of some length, and not
/// a ring on a single node.
fn is_loop_edge(graph: &RoadGraph, idx: usize) -> bool {
    graph.edges.get(idx).is_some_and(|edge| {
        edge.kind.is_drivable()
            && edge.points.len() >= 2
            && edge.from_node != edge.to_node
            && edge.length_m > MIN_LOOP_EDGE_M
    })
}

/// How important a class of way is to the drive of an open world: `0` is a motorway and `8` a
/// track, which is the order the ways are grown in when the loop has to fit a cap.
fn kind_rank(kind: HighwayKind) -> u8 {
    match kind {
        HighwayKind::Motorway => 0,
        HighwayKind::Primary => 1,
        HighwayKind::Secondary => 2,
        HighwayKind::Tertiary => 3,
        HighwayKind::Raceway => 4,
        HighwayKind::Unclassified => 5,
        HighwayKind::Residential => 6,
        HighwayKind::Track => 7,
        HighwayKind::Footway => 8,
    }
}

/// A way that can be added to a growing set of roads: the most important class first, the longest
/// first among equals, and the index last so two runs of the same graph agree.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Candidate {
    rank: u8,
    length_m: f64,
    edge: usize,
}

impl Eq for Candidate {}

impl Ord for Candidate {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .rank
            .cmp(&self.rank)
            .then_with(|| self.length_m.total_cmp(&other.length_m))
            .then_with(|| other.edge.cmp(&self.edge))
    }
}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// The connected network grown out of the spawn way: the most important ways first, until adding a
/// way would take the set past `budget` metres of road.
///
/// Only ways that touch the set are added, so what comes out is a network a car can drive from the
/// spawn; a way that does not fit the budget is skipped and the next one is tried, so a short
/// street that closes a loop is not lost to one long road past the budget.
fn grow_from(
    graph: &RoadGraph,
    band: &BTreeSet<usize>,
    start_edge: usize,
    budget: f64,
) -> BTreeSet<usize> {
    let mut by_node: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for &idx in band {
        let edge = &graph.edges[idx];
        by_node.entry(edge.from_node).or_default().push(idx);
        by_node.entry(edge.to_node).or_default().push(idx);
    }
    let start = &graph.edges[start_edge];
    let mut set: BTreeSet<usize> = BTreeSet::new();
    set.insert(start_edge);
    let mut nodes: BTreeSet<u64> = BTreeSet::new();
    nodes.insert(start.from_node);
    nodes.insert(start.to_node);
    let mut spent = start.length_m;
    let mut heap: BinaryHeap<Candidate> = BinaryHeap::new();
    for node in [start.from_node, start.to_node] {
        offer(graph, &by_node, &set, &mut heap, node);
    }
    while let Some(best) = heap.pop() {
        if set.contains(&best.edge) {
            continue;
        }
        let road = &graph.edges[best.edge];
        if spent + road.length_m > budget {
            continue;
        }
        set.insert(best.edge);
        spent += road.length_m;
        for node in [road.from_node, road.to_node] {
            if nodes.insert(node) {
                offer(graph, &by_node, &set, &mut heap, node);
            }
        }
    }
    set
}

/// Offers every way of `node` that the set does not hold yet to the growth.
fn offer(
    graph: &RoadGraph,
    by_node: &BTreeMap<u64, Vec<usize>>,
    set: &BTreeSet<usize>,
    heap: &mut BinaryHeap<Candidate>,
    node: u64,
) {
    for &idx in by_node.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
        if set.contains(&idx) {
            continue;
        }
        let road = &graph.edges[idx];
        heap.push(Candidate {
            rank: kind_rank(road.kind),
            length_m: road.length_m,
            edge: idx,
        });
    }
}

/// One arc of the digraph the walk is a circuit of.
struct Arc {
    edge: usize,
    forward: bool,
    from: u64,
    to: u64,
    used: bool,
}

/// A shortest-path step of the pairing of odd vertices: the smallest distance comes out first.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Step {
    dist: f64,
    node: u64,
}

impl Eq for Step {}

impl Ord for Step {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .dist
            .total_cmp(&self.dist)
            .then_with(|| other.node.cmp(&self.node))
    }
}

impl PartialOrd for Step {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// The ways of `allowed` and their two ends, in index order: a plain iteration over an unordered
/// map would decide the line from process to process.
fn adjacency(graph: &RoadGraph, allowed: &BTreeSet<usize>) -> BTreeMap<u64, Vec<(usize, u64)>> {
    let mut adj: BTreeMap<u64, Vec<(usize, u64)>> = BTreeMap::new();
    for &idx in allowed {
        if !is_loop_edge(graph, idx) {
            continue;
        }
        let edge = &graph.edges[idx];
        adj.entry(edge.from_node).or_default().push((idx, edge.to_node));
        adj.entry(edge.to_node).or_default().push((idx, edge.from_node));
    }
    for list in adj.values_mut() {
        list.sort_unstable();
    }
    adj
}

/// The nodes and ways reachable from `from` over the ways of `adj`.
fn component_of(
    adj: &BTreeMap<u64, Vec<(usize, u64)>>,
    from: u64,
) -> (BTreeSet<u64>, BTreeSet<usize>) {
    let mut nodes: BTreeSet<u64> = BTreeSet::new();
    let mut edges: BTreeSet<usize> = BTreeSet::new();
    if !adj.contains_key(&from) {
        return (nodes, edges);
    }
    nodes.insert(from);
    let mut stack = vec![from];
    while let Some(node) = stack.pop() {
        for &(idx, other) in adj.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
            if !edges.insert(idx) {
                continue;
            }
            if nodes.insert(other) {
                stack.push(other);
            }
        }
    }
    (nodes, edges)
}

/// The cyclic part of a set of ways: what is left after dropping the dead ends, one after another,
/// so every junction of what remains keeps at least two ways.
///
/// A way that runs into a junction nothing else reaches cannot be part of any way round, and
/// dropping it can leave the junction at its other end in the same state, so the drop carries on
/// from there until only the roads that come back on themselves are left. A band with no cycle in
/// it comes out empty.
fn two_core(adj: &BTreeMap<u64, Vec<(usize, u64)>>, edges: &BTreeSet<usize>) -> BTreeSet<usize> {
    let mut degree: BTreeMap<u64, usize> = BTreeMap::new();
    for (&node, list) in adj {
        let count = list.iter().filter(|(idx, _)| edges.contains(idx)).count();
        if count > 0 {
            degree.insert(node, count);
        }
    }
    let mut alive = edges.clone();
    let mut queue: Vec<u64> = degree
        .iter()
        .filter(|(_, &count)| count < 2)
        .map(|(&node, _)| node)
        .collect();
    while let Some(node) = queue.pop() {
        if degree.get(&node).copied().unwrap_or(0) >= 2 {
            continue;
        }
        for &(idx, other) in adj.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
            if !alive.remove(&idx) {
                continue;
            }
            for end in [node, other] {
                if let Some(count) = degree.get_mut(&end) {
                    *count = count.saturating_sub(1);
                }
            }
            if degree.get(&other).copied().unwrap_or(0) < 2 {
                queue.push(other);
            }
        }
    }
    alive
}

/// The ways and the junctions of the piece of `edges` that holds `from`.
fn piece_of(
    graph: &RoadGraph,
    adj: &BTreeMap<u64, Vec<(usize, u64)>>,
    edges: &BTreeSet<usize>,
    from: usize,
) -> (BTreeSet<usize>, BTreeSet<u64>) {
    let mut ways: BTreeSet<usize> = BTreeSet::new();
    let mut nodes: BTreeSet<u64> = BTreeSet::new();
    if !edges.contains(&from) {
        return (ways, nodes);
    }
    ways.insert(from);
    let mut stack = vec![from];
    while let Some(way) = stack.pop() {
        let Some(edge) = graph.edges.get(way) else {
            continue;
        };
        for node in [edge.from_node, edge.to_node] {
            if !nodes.insert(node) {
                continue;
            }
            for &(idx, _) in adj.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
                if edges.contains(&idx) && ways.insert(idx) {
                    stack.push(idx);
                }
            }
        }
    }
    (ways, nodes)
}

/// How far every junction is from the two ends of the spawn way, over the ways of `edges` (m).
///
/// The line of a network the spawn road is not part of starts at the junction of it the spawn
/// reaches first, and this is what answers which one that is.
fn distances_from_start(
    graph: &RoadGraph,
    adj: &BTreeMap<u64, Vec<(usize, u64)>>,
    edges: &BTreeSet<usize>,
    start_edge: usize,
) -> BTreeMap<u64, f64> {
    let mut best: BTreeMap<u64, f64> = BTreeMap::new();
    let mut settled: BTreeSet<u64> = BTreeSet::new();
    let mut heap: BinaryHeap<Step> = BinaryHeap::new();
    let start = &graph.edges[start_edge];
    for node in [start.from_node, start.to_node] {
        best.insert(node, 0.0);
        heap.push(Step { dist: 0.0, node });
    }
    while let Some(Step { dist, node }) = heap.pop() {
        if !settled.insert(node) {
            continue;
        }
        for &(idx, other) in adj.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
            if !edges.contains(&idx) {
                continue;
            }
            let Some(edge) = graph.edges.get(idx) else {
                continue;
            };
            let next = dist + edge.length_m;
            if !best.get(&other).is_some_and(|&known| known <= next) {
                best.insert(other, next);
                heap.push(Step {
                    dist: next,
                    node: other,
                });
            }
        }
    }
    best
}

/// How much farther from the car the line may start to do it on a through road (m).
const ALLEY_START_M: f64 = 800.0;

/// Share of the longest closed piece a nearer one needs to be the line of the open world.
const LOOP_PIECE_MIN_SHARE: f64 = 0.4;

/// The closed line of the cyclic part of a network: every way of it once, in one direction, so the
/// line never comes back over its own asphalt and never turns round.
///
/// A closed drive enters and leaves every junction it uses as often as it arrives, so a junction
/// that an odd number of the ways of `core` enter cannot be part of one that uses them all: the odd
/// junctions are paired along the shortest paths between them and those paths are the ways the loop
/// leaves out. Every junction of what is left is even, so an Euler circuit drives it whole.
fn core_loop(
    graph: &RoadGraph,
    adj: &BTreeMap<u64, Vec<(usize, u64)>>,
    edges: &BTreeSet<usize>,
    core: &BTreeSet<usize>,
    start_edge: usize,
) -> Option<AiLoop> {
    // 1. The junctions an odd number of the ways of the cyclic part enter.
    let mut odd: BTreeSet<u64> = BTreeSet::new();
    for (&node, list) in adj {
        let degree = list.iter().filter(|(idx, _)| core.contains(idx)).count();
        if degree % 2 == 1 {
            odd.insert(node);
        }
    }

    // 2. The ways that have to stay out of it: the shortest paths that pair the odd junctions up.
    let mut left_out: BTreeSet<usize> = BTreeSet::new();
    let mut pending = odd;
    while let Some(&from) = pending.iter().next() {
        pending.remove(&from);
        let (to, path) = nearest_odd(from, &pending, adj, core, graph, start_edge)?;
        pending.remove(&to);
        for idx in path {
            // The pairing is a symmetric difference: a path that runs back over a way another one
            // already left out keeps it, so a way is only given up where the parity needs it.
            if !left_out.insert(idx) {
                left_out.remove(&idx);
            }
        }
    }
    let even: BTreeSet<usize> = core.difference(&left_out).copied().collect();
    if even.is_empty() {
        return None;
    }

    // 3. The piece of it the spawn reaches first: leaving those paths out can cut the cyclic part
    // in two, and one closed loop is all the line is. A car that starts in a town has a block of
    // houses at its door, and that is not a drive: only the pieces of a size with the longest one
    // compete.
    let far = distances_from_start(graph, adj, edges, start_edge);
    let reach = |node: &u64| far.get(node).copied().unwrap_or(f64::INFINITY);
    let mut seen: BTreeSet<usize> = BTreeSet::new();
    let mut pieces: Vec<(f64, f64, usize, BTreeSet<usize>, BTreeSet<u64>)> = Vec::new();
    for &way in &even {
        if !seen.insert(way) {
            continue;
        }
        let (ways, nodes) = piece_of(graph, adj, &even, way);
        if ways.is_empty() {
            continue;
        }
        seen.extend(ways.iter().copied());
        let distance = nodes.iter().map(reach).fold(f64::INFINITY, f64::min);
        let first = ways.iter().copied().next().unwrap_or(way);
        let length: f64 = ways.iter().map(|&idx| graph.edges[idx].length_m).sum();
        pieces.push((length, distance, first, ways, nodes));
    }
    let longest = pieces.iter().map(|piece| piece.0).fold(0.0, f64::max);
    let (_, _, _, piece, nodes) = pieces
        .into_iter()
        .filter(|piece| piece.0 >= longest * LOOP_PIECE_MIN_SHARE)
        .min_by(|a, b| a.1.total_cmp(&b.1).then(a.2.cmp(&b.2)))?;

    // 4. Where the line leaves from: the spawn way's own end when the piece holds it, or, when the
    // spawn road is a dead end of its own, the junction of the piece it reaches first.
    let start_node = if piece.contains(&start_edge) {
        graph.edges[start_edge].from_node
    } else {
        nodes.iter().copied().min_by(|a, b| {
            reach(a)
                .total_cmp(&reach(b))
                .then_with(|| a.cmp(b))
        })?
    };

    // 5. One walk over every way of the piece: Hierholzer, with the ways of each junction taken in
    // index order so two runs of the same graph agree.
    let mut arcs: Vec<Arc> = Vec::new();
    let mut out: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for &idx in &piece {
        let edge = &graph.edges[idx];
        push_arc(
            &mut arcs,
            &mut out,
            idx,
            true,
            edge.from_node,
            edge.to_node,
        );
        push_arc(
            &mut arcs,
            &mut out,
            idx,
            false,
            edge.to_node,
            edge.from_node,
        );
    }
    let mut taken: BTreeSet<usize> = BTreeSet::new();
    let mut walk: Vec<usize> = Vec::new();
    let mut next: BTreeMap<u64, usize> = BTreeMap::new();
    let mut stack: Vec<(u64, Option<usize>)> = vec![(start_node, None)];
    while !stack.is_empty() {
        let node = stack.last().map(|(node, _)| *node)?;
        let slot = next.entry(node).or_insert(0);
        let list = out.get(&node).map(|list| list.as_slice()).unwrap_or(&[]);
        let mut advanced = false;
        while *slot < list.len() {
            let arc_idx = list[*slot];
            *slot += 1;
            let (way, to, used) = {
                let arc = arcs.get(arc_idx)?;
                (arc.edge, arc.to, arc.used)
            };
            if used || taken.contains(&way) {
                continue;
            }
            taken.insert(way);
            arcs[arc_idx].used = true;
            stack.push((to, Some(arc_idx)));
            advanced = true;
            break;
        }
        if advanced {
            continue;
        }
        if let Some((_, arc)) = stack.pop() {
            if let Some(arc_idx) = arc {
                walk.push(arc_idx);
            }
        }
    }
    walk.reverse();
    if walk.len() != piece.len() {
        return None;
    }

    let mut path: Vec<AiLoopStep> = walk
        .iter()
        .map(|&arc| AiLoopStep {
            edge_idx: arcs[arc].edge,
            forward: arcs[arc].forward,
        })
        .collect();
    if piece.contains(&start_edge) {
        // The line has to leave the spawn way the way the car faces it: a circuit driven the other
        // way round is the same closed drive, so the whole loop is turned round when it has to be.
        if path
            .iter()
            .any(|step| step.edge_idx == start_edge && !step.forward)
        {
            path.reverse();
            for step in &mut path {
                step.forward = !step.forward;
            }
        }
        let first = path.iter().position(|step| step.edge_idx == start_edge)?;
        path.rotate_left(first);
    } else {
        // The grid stands where the line starts, and the nearest junction of an old town is an
        // alley a car barely fits in: the line starts on the nearest through road instead.
        let cost = |step: &AiLoopStep| {
            let edge = &graph.edges[step.edge_idx];
            let from = if step.forward { edge.from_node } else { edge.to_node };
            let through = matches!(
                edge.kind,
                HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary
            ) && !edge.surface.is_unpaved();
            reach(&from) + if through { 0.0 } else { ALLEY_START_M }
        };
        let first = (0..path.len()).min_by(|&a, &b| {
            cost(&path[a]).total_cmp(&cost(&path[b])).then_with(|| a.cmp(&b))
        })?;
        path.rotate_left(first);
    }

    let length_m: f64 = path
        .iter()
        .map(|step| graph.edges[step.edge_idx].length_m)
        .sum();
    Some(AiLoop {
        steps: path,
        length_m,
        driven_m: length_m,
        network_m: length_m,
        mode: AiLoopMode::Core,
        core_m: 0.0,
        reversals: 0,
    })
}

/// The closed walk over the ways of `allowed` that contains `start_edge`, or `None` when the spawn
/// way is not part of them.
fn tour_of(graph: &RoadGraph, allowed: &BTreeSet<usize>, start_edge: usize) -> Option<AiLoop> {
    let start = graph.edges.get(start_edge)?;
    if !is_loop_edge(graph, start_edge) || !allowed.contains(&start_edge) {
        return None;
    }

    // 1. The ways of the subset and their two ends.
    let adj = adjacency(graph, allowed);

    // 2. The network the spawn way belongs to: the loop covers one connected set of roads, and a
    // way across the box that no road of the band reaches is not part of the drive.
    let (nodes, edges) = component_of(&adj, start.from_node);
    if !edges.contains(&start_edge) {
        return None;
    }

    // 3. The vertices an odd number of ways enter: the ones a closed walk needs to be given a
    // second pass somewhere to leave as often as it arrives.
    let mut odd: BTreeSet<u64> = BTreeSet::new();
    for (&node, list) in &adj {
        if !nodes.contains(&node) {
            continue;
        }
        let degree = list
            .iter()
            .filter(|(idx, _)| edges.contains(idx))
            .count();
        if degree % 2 == 1 {
            odd.insert(node);
        }
    }

    // 4. The ways that have to be driven twice: the shortest paths that pair the odd vertices up.
    let mut doubled: BTreeSet<usize> = BTreeSet::new();
    let mut pending = odd.clone();
    while let Some(&from) = pending.iter().next() {
        pending.remove(&from);
        let (to, path) = nearest_odd(from, &pending, &adj, &edges, graph, start_edge)?;
        pending.remove(&to);
        for idx in path {
            // The pairing is a symmetric difference: a path that runs back over a way another one
            // already doubled leaves it driven once, which is what a postman tour does.
            if !doubled.insert(idx) {
                doubled.remove(&idx);
            }
        }
    }

    // 5. What is left is oriented along a trail of every remainder, so every vertex is entered as
    // often as it is left and the whole thing is one balanced digraph.
    let single: BTreeSet<usize> = edges.difference(&doubled).copied().collect();
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut orient: BTreeMap<usize, (u64, u64)> = BTreeMap::new();
    for &node in &nodes {
        loop {
            let Some(&(idx, other)) = adj
                .get(&node)
                .and_then(|list| {
                    list.iter()
                        .find(|(idx, _)| single.contains(idx) && !used.contains(idx))
                })
            else {
                break;
            };
            used.insert(idx);
            orient.insert(idx, (node, other));
            let mut at = other;
            while at != node {
                let Some(&(next_idx, next)) = adj.get(&at).and_then(|list| {
                    list.iter()
                        .find(|(idx, _)| single.contains(idx) && !used.contains(idx))
                }) else {
                    break;
                };
                used.insert(next_idx);
                orient.insert(next_idx, (at, next));
                at = next;
            }
            if at != node {
                // An even-degree remainder cannot leave a trail open; anything else means the
                // pairing above did not balance the network, and a line that does not close is
                // worse than no line at all.
                return None;
            }
        }
    }

    // 6. The line has to leave the spawn way the way the car faces it: if the orientation of the
    // network took it the other way round, the whole orientation is turned round, which is the same
    // tour driven the other way.
    if let Some(&(from, _)) = orient.get(&start_edge) {
        if from != start.from_node {
            for ends in orient.values_mut() {
                let (a, b) = *ends;
                *ends = (b, a);
            }
        }
    }

    // 7. The digraph: one arc per oriented way, both arcs of the ways that are driven twice.
    let mut arcs: Vec<Arc> = Vec::new();
    let mut out: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for &idx in &edges {
        let edge = &graph.edges[idx];
        if doubled.contains(&idx) {
            push_arc(
                &mut arcs,
                &mut out,
                idx,
                true,
                edge.from_node,
                edge.to_node,
            );
            push_arc(
                &mut arcs,
                &mut out,
                idx,
                false,
                edge.to_node,
                edge.from_node,
            );
        } else if let Some(&(from, to)) = orient.get(&idx) {
            push_arc(&mut arcs, &mut out, idx, from == edge.from_node, from, to);
        }
    }

    // 8. One walk over every arc: Hierholzer, with the arcs of each vertex taken in index order.
    let mut walk: Vec<usize> = Vec::new();
    let mut next: BTreeMap<u64, usize> = BTreeMap::new();
    let mut stack: Vec<(u64, Option<usize>)> = vec![(start.from_node, None)];
    while !stack.is_empty() {
        let node = stack.last().map(|(node, _)| *node)?;
        let slot = next.entry(node).or_insert(0);
        let list = out.get(&node).map(|list| list.as_slice()).unwrap_or(&[]);
        let mut advanced = false;
        while *slot < list.len() {
            let arc_idx = list[*slot];
            *slot += 1;
            if arcs.get(arc_idx).is_none_or(|arc| arc.used) {
                continue;
            }
            let to = {
                let arc = &mut arcs[arc_idx];
                arc.used = true;
                arc.to
            };
            stack.push((to, Some(arc_idx)));
            advanced = true;
            break;
        }
        if advanced {
            continue;
        }
        if let Some((_, arc)) = stack.pop() {
            if let Some(arc_idx) = arc {
                walk.push(arc_idx);
            }
        }
    }
    walk.reverse();
    if walk.len() != arcs.len() {
        return None;
    }

    // 9. The walk starts with the spawn way, so the first point of the line is the one the car is
    // placed on and the last one comes back to it.
    let first = walk
        .iter()
        .position(|&arc| arcs[arc].edge == start_edge && arcs[arc].forward)?;
    walk.rotate_left(first);
    if arcs[walk[0]].from != start.from_node {
        return None;
    }

    let steps: Vec<AiLoopStep> = walk
        .iter()
        .map(|&arc| AiLoopStep {
            edge_idx: arcs[arc].edge,
            forward: arcs[arc].forward,
        })
        .collect();
    let length_m = steps
        .iter()
        .map(|step| graph.edges[step.edge_idx].length_m)
        .sum();
    let driven_m = edges.iter().map(|&idx| graph.edges[idx].length_m).sum();
    Some(AiLoop {
        steps,
        length_m,
        driven_m,
        network_m: driven_m,
        mode: AiLoopMode::Tour,
        core_m: 0.0,
        reversals: 0,
    })
}

fn push_arc(
    arcs: &mut Vec<Arc>,
    out: &mut BTreeMap<u64, Vec<usize>>,
    edge: usize,
    forward: bool,
    from: u64,
    to: u64,
) {
    out.entry(from).or_default().push(arcs.len());
    arcs.push(Arc {
        edge,
        forward,
        from,
        to,
        used: false,
    });
}

/// The nearest vertex of `pending` to `from`, and the ways of the shortest path to it.
///
/// A metre of the spawn way is worth [`SPAWN_WAY_REPEAT_COST`] metres of any other, which is what
/// keeps the second pass of the tour off the stretch the car is placed on. Ties go to the lower node
/// id, so the pairing of two runs of the same graph is the same.
fn nearest_odd(
    from: u64,
    pending: &BTreeSet<u64>,
    adj: &BTreeMap<u64, Vec<(usize, u64)>>,
    edges: &BTreeSet<usize>,
    graph: &RoadGraph,
    start_edge: usize,
) -> Option<(u64, Vec<usize>)> {
    if pending.is_empty() {
        return None;
    }
    let mut best: BTreeMap<u64, f64> = BTreeMap::new();
    let mut previous: BTreeMap<u64, (u64, usize)> = BTreeMap::new();
    let mut settled: BTreeSet<u64> = BTreeSet::new();
    let mut heap: BinaryHeap<Step> = BinaryHeap::new();
    best.insert(from, 0.0);
    heap.push(Step { dist: 0.0, node: from });
    while let Some(Step { dist, node }) = heap.pop() {
        if !settled.insert(node) {
            continue;
        }
        if node != from && pending.contains(&node) {
            let mut path = Vec::new();
            let mut at = node;
            while let Some(&(back, idx)) = previous.get(&at) {
                path.push(idx);
                at = back;
            }
            path.reverse();
            return Some((node, path));
        }
        for &(idx, other) in adj.get(&node).map(|list| list.as_slice()).unwrap_or(&[]) {
            if !edges.contains(&idx) {
                continue;
            }
            let Some(edge) = graph.edges.get(idx) else {
                continue;
            };
            let next = dist
                + if idx == start_edge {
                    edge.length_m * SPAWN_WAY_REPEAT_COST
                } else {
                    edge.length_m
                };
            let closer = !best.get(&other).is_some_and(|&known| known <= next);
            if closer {
                best.insert(other, next);
                previous.insert(other, (node, idx));
                heap.push(Step {
                    dist: next,
                    node: other,
                });
            }
        }
    }
    None
}
