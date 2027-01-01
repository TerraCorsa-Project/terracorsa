// SPDX-License-Identifier: AGPL-3.0-or-later

//! Grades the streets that join a stage so they leave it at the stage's own height.
//!
//! The network is solved as a whole and every street keeps the height the ground gives it. Where
//! the ground beside the stage climbs faster than a street may, all of the difference used to land
//! on the first metres of the street: a wall across its mouth, with the street going on metres
//! above. Here a street takes the drawn surface of the stage for as long as the two carriageways
//! overlap, and only then goes back to its own height, with a bounded grade and a bounded change
//! of grade. What the street has not recovered at its far node is carried on into the next ones.
//!
//! Only the ways connected to the stage through the graph change. A road that passes beside the
//! stage at another level keeps its height, and so does the stage.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::cross_section::{
    carriageway_offset, peralte_rad, smooth_peralte, MAX_PERALTE_GRAD_RAD_PER_M,
};
use crate::elevation_solver::ElevationSolution;
use crate::graph::{RoadEdge, RoadGraph, SolvedModeKind, SolvedTrack};
use crate::mesh_gen::{route_profile_pins, smooth_profile_by_distance, smooth_route_profile};
use crate::open_world_grade::{follow_ground, level_forks, Road};
use crate::square::Squared;
use crate::types::{Point2, Point3, TerrainSampler};

/// Grade (m/m) a street uses to recover a small difference with its own height.
const GRADE: f64 = 0.14;
/// What each metre of difference adds to that grade: a long way to climb is climbed harder.
const GRADE_PER_M: f64 = 0.04;
/// Steepest grade a street takes to recover its own height.
const MAX_GRADE: f64 = 0.25;
/// Change of grade per metre: the vertical curve (`Kv` 70) of a street that leaves a junction.
const CURVATURE: f64 = 1.0 / 70.0;
/// Distance (m) in which the last centimetres of a gap are closed.
const SETTLE_M: f64 = 6.0;
/// Spacing (m) of the points of a graded street.
const STEP_M: f64 = 1.5;
/// Grades between which a solved street is told to run at the cap of the solver.
const CAPPED_GRADE: (f64, f64) = (0.09, 0.115);
/// Difference (m) with the ground from which a street at the cap has left it.
const OFF_GROUND_M: (f64, f64) = (0.4, 1.2);
/// How far along the stage, either side of a node, the street that hangs from it may still run
/// over it.
const STAGE_WINDOW_M: f64 = 120.0;
/// Gap (m) between the two paved edges up to which a street beside the stage is a lane of it, and
/// the one from which it is a street of its own.
const LANE_GAP_M: (f64, f64) = (4.0, 9.0);
/// The same for the difference in height (m): a service lane behind a kerbed island stands level
/// with the stage, whatever the relief data makes of the decimetres between them, and a street
/// the data clearly puts on another level keeps its own.
const LANE_LEVEL_M: (f64, f64) = (1.0, 2.0);
/// Gap (m) with room for a kerbed island and for nothing else, no bank and no wall. Across it the
/// relief data, sampled every few metres, says little: it takes this many metres more to put the
/// street on another level.
const ISLAND_GAP_M: (f64, f64) = (3.0, 4.5);
const ISLAND_DOUBT_M: f64 = 2.5;
/// How far (m) from the drawn line of the stage one of its nodes may stand: the line cuts corners.
const NODE_REACH_M: f64 = 15.0;
/// How far (m) from the stage, along the streets, a difference is still carried.
const CARRY_M: f64 = 220.0;
/// Difference (m) with the solved height below which a street is back on it.
const SETTLED_M: f64 = 0.02;
/// How far (m) from the height of a node a street may arrive and still be the one that ends there.
const ARRIVES_M: f64 = 0.05;
/// Standard deviation (m) of the smoothing the solved height gets before a street goes back to it.
const PROFILE_SIGMA_M: f64 = 8.0;

/// The drawn surface of the stage: its smoothed profile and its banks.
struct Stage<'a> {
    solved: &'a SolvedTrack,
    heights: Vec<f64>,
    banks: Vec<f64>,
}

/// The stage under a point.
struct StageFoot {
    height: f64,
    /// Distance (m) from the point to the edge of the stage's carriageway; negative inside it.
    past_edge_m: f64,
}

impl<'a> Stage<'a> {
    fn new(graph: &RoadGraph, solved: &'a SolvedTrack, elevation: &ElevationSolution) -> Self {
        let line = &solved.centerline;
        let raw: Vec<f64> = line
            .iter()
            .map(|s| elevation.sample_edge_y_at_point(s.edge_idx, s.pos).unwrap_or(0.0))
            .collect();
        let stations: Vec<f64> = line.iter().map(|s| s.distance_m).collect();
        let pins = route_profile_pins(graph, line, elevation);
        let bent: Vec<f64> = line.iter().map(|s| peralte_rad(s.curvature, s.kind)).collect();
        Self {
            solved,
            heights: smooth_route_profile(&raw, &stations, &pins),
            banks: smooth_peralte(&bent, &stations, MAX_PERALTE_GRAD_RAD_PER_M),
        }
    }

    /// The segments of the line around the node `at`, one of the ends of the stage's ways `ways`.
    ///
    /// Only the segments of those ways can be the node's, and only the ones that follow them along
    /// the line belong to its window: the other leg of a hairpin passes a few metres away.
    fn window(&self, at: Point2, ways: &BTreeSet<usize>) -> Option<(usize, usize)> {
        let line = &self.solved.centerline;
        let mut best: Option<(f64, usize)> = None;
        for (i, w) in line.windows(2).enumerate() {
            if !ways.contains(&w[0].edge_idx) && !ways.contains(&w[1].edge_idx) {
                continue;
            }
            let out = segment_foot(at, w[0].pos, w[1].pos).1;
            if out <= NODE_REACH_M && best.is_none_or(|b| out < b.0) {
                best = Some((out, i));
            }
        }
        let (_, mid) = best?;
        let near = |i: usize| (line[i].distance_m - line[mid].distance_m).abs() <= STAGE_WINDOW_M;
        let (mut lo, mut hi) = (mid, mid);
        while lo > 0 && near(lo - 1) {
            lo -= 1;
        }
        while hi + 2 < line.len() && near(hi + 2) {
            hi += 1;
        }
        Some((lo, hi))
    }

    /// The surface of the stage at `p`, read on the segments of `window`.
    fn at(&self, p: Point2, window: (usize, usize)) -> Option<StageFoot> {
        let line = &self.solved.centerline;
        let mut best: Option<(f64, f64, usize)> = None;
        for i in window.0..=window.1 {
            let (t, out) = segment_foot(p, line[i].pos, line[i + 1].pos);
            if best.is_none_or(|b| out < b.1) {
                best = Some((t, out, i));
            }
        }
        let (t, out, i) = best?;
        let (a, b) = (&line[i], &line[i + 1]);
        let half = 0.5 * (f64::from(a.width_m) * (1.0 - t) + f64::from(b.width_m) * t);
        let dir = (b.pos - a.pos).normalized();
        let lat = ((p.z - a.pos.z) * dir.x - (p.x - a.pos.x) * dir.z).clamp(-half, half);
        let bank = self.banks[i] * (1.0 - t) + self.banks[i + 1] * t;
        let centre = self.heights[i] * (1.0 - t) + self.heights[i + 1] * t;
        Some(StageFoot {
            height: centre + carriageway_offset(bank, false, lat),
            past_edge_m: out - half,
        })
    }
}

/// How far along `a`-`b` the foot of `p` lies (0 to 1), and the distance to it.
fn segment_foot(p: Point2, a: Point2, b: Point2) -> (f64, f64) {
    let (dx, dz) = (b.x - a.x, b.z - a.z);
    let len2 = dx * dx + dz * dz;
    let t = if len2 > 1e-12 {
        (((p.x - a.x) * dx + (p.z - a.z) * dz) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (qx, qz) = (a.x + dx * t, a.z + dz * t);
    (t, ((p.x - qx).squared() + (p.z - qz).squared()).sqrt())
}

/// What a street starts with at one of its nodes.
#[derive(Clone, Copy)]
struct Start {
    height: f64,
    /// Grade the street arrives with, away from the node.
    grade: f64,
    /// The stretch of the stage at the junction the street hangs from.
    window: Option<(usize, usize)>,
    /// Whether the node is on the stage, and the street begins by running over it.
    on_stage: bool,
}

/// The polyline of a street seen from one of its ends.
struct Street {
    points: Vec<Point2>,
    stations: Vec<f64>,
    /// Its own height, smoothed.
    own: Vec<f64>,
    half_width_m: f64,
}

impl Street {
    fn new(points: &[Point3], half_width_m: f64, ground: &dyn TerrainSampler) -> Self {
        let mut flat: Vec<Point2> = Vec::new();
        let mut own: Vec<f64> = Vec::new();
        for w in points.windows(2) {
            let (a, b) = (w[0].xz(), w[1].xz());
            let pieces = (a.dist(b) / STEP_M).ceil().max(1.0) as usize;
            for k in 0..pieces {
                let t = k as f64 / pieces as f64;
                flat.push(a.lerp(b, t));
                own.push(w[0].y + (w[1].y - w[0].y) * t);
            }
        }
        if let Some(last) = points.last() {
            flat.push(last.xz());
            own.push(last.y);
        }
        let mut stations = vec![0.0; flat.len()];
        for i in 1..flat.len() {
            stations[i] = stations[i - 1] + flat[i].dist(flat[i - 1]);
        }
        follow_steep_ground(&mut own, &flat, &stations, ground);
        smooth_profile_by_distance(&mut own, &stations, PROFILE_SIGMA_M, &[]);
        Self {
            points: flat,
            stations,
            own,
            half_width_m,
        }
    }

    fn length_m(&self) -> f64 {
        self.stations.last().copied().unwrap_or(0.0)
    }

    fn reversed(&self) -> Self {
        let total = self.length_m();
        Self {
            points: self.points.iter().rev().copied().collect(),
            stations: self.stations.iter().rev().map(|s| total - s).collect(),
            own: self.own.iter().rev().copied().collect(),
            half_width_m: self.half_width_m,
        }
    }

    /// The height the street goes back to: its own, or the stage's where it runs beside it as one
    /// more lane, a kerbed island away and with no clear difference of level.
    fn target(&self, start: Start, stage: &Stage) -> Vec<f64> {
        let Some(window) = start.window else {
            return self.own.clone();
        };
        self.points
            .iter()
            .zip(&self.own)
            .map(|(&p, &own)| {
                let Some(foot) = stage.at(p, window) else {
                    return own;
                };
                let apart = foot.height - own;
                let gap = foot.past_edge_m - self.half_width_m;
                let doubted = ISLAND_DOUBT_M * below(gap, ISLAND_GAP_M);
                let lane = below(gap, LANE_GAP_M) * below(apart.abs() - doubted, LANE_LEVEL_M);
                own + apart * lane
            })
            .collect()
    }

    /// The profile of the street leaving its first point from `start`, and how far (m) it runs
    /// on the surface of the stage.
    fn leave(&self, start: Start, stage: &Stage) -> (Vec<f64>, f64) {
        let n = self.points.len();
        let mut out = vec![start.height; n];
        let target = self.target(start, stage);
        let mut held = 0;
        if let Some(window) = start.window.filter(|_| start.on_stage) {
            for i in 1..n {
                let Some(foot) = stage.at(self.points[i], window) else {
                    break;
                };
                if foot.past_edge_m >= self.half_width_m {
                    break;
                }
                out[i] = foot.height;
                held = i;
            }
        }
        // The grade the stage's surface leaves the street with, over the last metres it holds.
        let mut grade = if held > 0 {
            let mut from = held;
            while from > 0 && self.stations[held] - self.stations[from] < 4.0 {
                from -= 1;
            }
            (out[held] - out[from]) / (self.stations[held] - self.stations[from]).max(0.5)
        } else {
            start.grade
        };
        for i in held + 1..n {
            let step = (self.stations[i] - self.stations[i - 1]).max(1e-6);
            let gap = target[i - 1] - out[i - 1];
            let own_grade = (target[i] - target[i - 1]) / step;
            // The grade that closes the gap and can still be eased off by the time it is closed.
            // Over the last centimetres it is in proportion to the gap: the square root alone
            // steps over the target and back at every point.
            let closing = (CURVATURE * gap.abs()).sqrt().min(gap.abs() / SETTLE_M).copysign(gap);
            let limit = (own_grade.abs().max(GRADE) + GRADE_PER_M * gap.abs()).min(MAX_GRADE);
            let wanted = (own_grade + closing).clamp(-limit, limit);
            let turn = CURVATURE * step;
            grade += (wanted - grade).clamp(-turn, turn);
            out[i] = out[i - 1] + grade * step;
        }
        (out, self.stations[held])
    }

    /// The profile between two nodes: what the street does leaving each of them, one fading into
    /// the other between the two stretches that run on the stage. A street that leaves one of
    /// them and is simply at the height of the other when it gets there is that one profile.
    fn between(&self, from: Start, to: Start, stage: &Stage) -> Vec<f64> {
        let total = self.length_m();
        let (head, head_held) = self.leave(from, stage);
        let (mut tail, tail_held) = self.reversed().leave(to, stage);
        tail.reverse();
        let last = head.len() - 1;
        let arrives = |miss: f64, far: Start| miss.abs() < ARRIVES_M && !far.on_stage;
        let (head_miss, tail_miss) = (to.height - head[last], from.height - tail[0]);
        if arrives(head_miss, to) || arrives(tail_miss, from) {
            let along = |i: usize| self.stations[i] / total.max(1e-6);
            return (0..=last)
                .map(|i| {
                    if arrives(head_miss, to) {
                        head[i] + head_miss * along(i)
                    } else {
                        tail[i] + tail_miss * (1.0 - along(i))
                    }
                })
                .collect();
        }
        let (mut a, mut b) = (head_held, total - tail_held);
        if b - a < 1.0 {
            (a, b) = (0.0, total);
        }
        self.stations
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let t = ((s - a) / (b - a).max(1e-6)).clamp(0.0, 1.0);
                let w = t * t * (3.0 - 2.0 * t);
                head[i] * (1.0 - w) + tail[i] * w
            })
            .collect()
    }
}

/// Puts back on the ground the stretches of a street the solver could not keep there.
///
/// The solver caps the grade of a street below what the streets of a steep village climb, so on a
/// long climb the profile runs at the cap and parts from the ground: metres of fill under it, or
/// a trench. Such a stretch is known by its grade, and only there, and only where the two are
/// clearly apart, does the street take the relief: everywhere else the solver's profile knows
/// better (a culvert, the noise of the data).
fn follow_steep_ground(
    own: &mut [f64],
    points: &[Point2],
    stations: &[f64],
    ground: &dyn TerrainSampler,
) {
    let back = back_to_ground(own, points, stations, ground);
    let last = own.len().saturating_sub(1);
    for i in 1..last {
        own[i] += back[i].0 * back[i].1;
    }
}

/// Per point of a solved profile, how far (m) the relief is from it and how much of that the
/// street takes, 0 to 1: see [`follow_steep_ground`].
pub(crate) fn back_to_ground(
    solved: &[f64],
    points: &[Point2],
    stations: &[f64],
    ground: &dyn TerrainSampler,
) -> Vec<(f64, f64)> {
    let mut relief: Vec<f64> = points.iter().map(|p| ground.sample_height(p.x, p.z)).collect();
    smooth_profile_by_distance(&mut relief, stations, PROFILE_SIGMA_M, &[]);
    let last = solved.len().saturating_sub(1);
    (0..solved.len())
        .map(|i| {
            let (a, b) = (i.saturating_sub(3), (i + 3).min(last));
            let grade = (solved[b] - solved[a]).abs() / (stations[b] - stations[a]).max(0.5);
            let apart = relief[i] - solved[i];
            let capped = 1.0 - below(grade, CAPPED_GRADE);
            (apart, capped * (1.0 - below(apart.abs(), OFF_GROUND_M)))
        })
        .collect()
}

/// 1 up to `range.0`, 0 from `range.1`, and a smooth step between them.
fn below(value: f64, range: (f64, f64)) -> f64 {
    let t = ((value - range.0) / (range.1 - range.0)).clamp(0.0, 1.0);
    1.0 - t * t * (3.0 - 2.0 * t)
}

/// Whether the way takes part: a carriageway on the ground. A deck, a tunnel and a footpath keep
/// their own height.
fn is_street(edge: &RoadEdge) -> bool {
    edge.kind.is_drivable()
        && !edge.bridge
        && !edge.tunnel
        && edge.layer == 0
        && edge.points.len() >= 2
}

/// Regrades the streets connected to the stage and notes them in [`ElevationSolution::graded`].
///
/// The heights of the stage's own ways are left alone. An open area has no stage: there every
/// street takes the surface of the more important one it leaves ([`crate::open_world_grade`]).
/// `rings` are the ways tagged as a roundabout.
pub fn grade_joining_streets(
    graph: &RoadGraph,
    solved: &SolvedTrack,
    rings: &BTreeSet<u64>,
    ground: &dyn TerrainSampler,
    elevation: &mut ElevationSolution,
) {
    let mut graded = BTreeSet::new();
    if solved.mode == SolvedModeKind::FreeRoam {
        level_open_area(graph, solved, rings, ground, elevation);
        return;
    }
    if solved.centerline.len() < 3 {
        return;
    }
    let stage = Stage::new(graph, solved, elevation);
    let route: BTreeSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
    // The ways of a crossing on two levels keep the clearance they were solved with.
    let crossing: BTreeSet<usize> = elevation
        .crossings
        .iter()
        .flat_map(|c| [c.upper_edge_idx, c.lower_edge_idx])
        .collect();
    let mut route_at: BTreeMap<u64, BTreeSet<usize>> = BTreeMap::new();
    let mut streets_at: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    let mut fixed: BTreeSet<u64> = BTreeSet::new();
    let mut ring_edges: Vec<usize> = Vec::new();
    for edge in &graph.edges {
        let ring = rings.contains(&edge.way_id) && is_street(edge) && !crossing.contains(&edge.idx);
        if ring {
            ring_edges.push(edge.idx);
        }
        let ends = [edge.from_node, edge.to_node];
        if route.contains(&edge.idx) {
            for node in ends {
                route_at.entry(node).or_default().insert(edge.idx);
            }
        } else if ring {
            // The free arcs of a roundabout are laid all together, below.
        } else if is_street(edge) && !crossing.contains(&edge.idx) {
            for node in ends {
                streets_at.entry(node).or_default().push(edge.idx);
            }
        } else if edge.kind.is_drivable() {
            fixed.extend(ends);
        }
    }

    // The nodes of the stage first, then the ones the streets reach from them, nearest first.
    let mut starts: BTreeMap<u64, Start> = BTreeMap::new();
    let mut queue: BinaryHeap<Reverse<(u64, u64)>> = BinaryHeap::new();
    let mut offers: BTreeMap<u64, (u64, Start)> = BTreeMap::new();
    for (&node, ways) in &route_at {
        let own = elevation.node_elevations.get(&node).copied().unwrap_or(0.0);
        let window = graph.nodes.get(&node).and_then(|n| {
            let window = stage.window(n.pos, ways)?;
            Some((window, stage.at(n.pos, window)?.height))
        });
        starts.insert(
            node,
            Start {
                height: window.map_or(own, |w| w.1),
                grade: 0.0,
                window: window.map(|w| w.0),
                on_stage: window.is_some(),
            },
        );
        if window.is_some() {
            queue.push(Reverse((0, node)));
        }
    }
    // The free arcs of every roundabout the stage goes round, and the nodes streets enter it by.
    let mut arcs: Vec<(usize, Vec<Point3>)> = Vec::new();
    for ring in connected(graph, &ring_edges) {
        let Some(plane) = RingPlane::new(graph, &stage, elevation, &ring, &starts) else {
            // The stage does not go round it: its arcs are streets like any other.
            for &idx in ring.iter().filter(|idx| !route.contains(idx)) {
                for node in [graph.edges[idx].from_node, graph.edges[idx].to_node] {
                    streets_at.entry(node).or_default().push(idx);
                }
            }
            continue;
        };
        for &idx in ring.iter().filter(|idx| !route.contains(idx)) {
            let edge = &graph.edges[idx];
            for node in [edge.from_node, edge.to_node] {
                let (Some(at), false) = (graph.nodes.get(&node), starts.contains_key(&node)) else {
                    continue;
                };
                let height = plane.at(at.pos);
                let start = Start { height, grade: 0.0, window: None, on_stage: false };
                starts.insert(node, start);
                queue.push(Reverse((0, node)));
            }
            if let Some(pts) = elevation.edge_points.get(idx).filter(|p| p.len() >= 2) {
                let street = Street::new(pts, 0.5 * f64::from(edge.width_m), ground);
                let laid = |p: &Point2| Point3::new(p.x, plane.at(*p), p.z);
                arcs.push((idx, street.points.iter().map(laid).collect()));
            }
        }
    }
    let mut streets: BTreeMap<usize, Street> = BTreeMap::new();
    let mut done: BTreeSet<u64> = BTreeSet::new();
    while let Some(Reverse((dist_mm, node))) = queue.pop() {
        if !done.insert(node) {
            continue;
        }
        if let Some(&(_, offer)) = offers.get(&node) {
            starts.entry(node).or_insert(offer);
        }
        let start = starts[&node];
        for &idx in streets_at.get(&node).into_iter().flatten() {
            let edge = &graph.edges[idx];
            let Some(pts) = elevation.edge_points.get(idx).filter(|p| p.len() >= 2) else {
                continue;
            };
            let street = streets
                .entry(idx)
                .or_insert_with(|| Street::new(pts, 0.5 * f64::from(edge.width_m), ground));
            graded.insert(idx);
            if edge.from_node == edge.to_node {
                continue;
            }
            let forward = edge.from_node == node;
            let far = if forward { edge.to_node } else { edge.from_node };
            if starts.contains_key(&far) || fixed.contains(&far) {
                continue;
            }
            let reach_mm = dist_mm + (street.length_m() * 1000.0) as u64;
            if reach_mm as f64 > CARRY_M * 1000.0 {
                continue;
            }
            let backward;
            let seen = if forward {
                &*street
            } else {
                backward = street.reversed();
                &backward
            };
            let (profile, _) = seen.leave(start, &stage);
            let n = profile.len();
            let height = profile[n - 1];
            let own = elevation.node_elevations.get(&far).copied().unwrap_or(height);
            if (height - own).abs() < SETTLED_M {
                continue;
            }
            let back = n - 2;
            let grade = (height - profile[back])
                / (seen.stations[n - 1] - seen.stations[back]).max(1e-6);
            let better = offers.get(&far).is_none_or(|o| reach_mm < o.0);
            if better {
                let offer = Start {
                    height,
                    grade: grade * alignment(graph, far, idx, &streets_at),
                    window: start.window,
                    on_stage: false,
                };
                offers.insert(far, (reach_mm, offer));
                queue.push(Reverse((reach_mm, far)));
            }
        }
    }

    for &idx in &graded {
        let edge = &graph.edges[idx];
        let street = &streets[&idx];
        let end = |node: u64| {
            starts.get(&node).copied().unwrap_or(Start {
                height: elevation.node_elevations.get(&node).copied().unwrap_or(0.0),
                grade: 0.0,
                window: None,
                on_stage: false,
            })
        };
        let heights = street.between(end(edge.from_node), end(edge.to_node), &stage);
        elevation.edge_points[idx] = street
            .points
            .iter()
            .zip(heights)
            .map(|(p, y)| Point3::new(p.x, y, p.z))
            .collect();
    }
    for (idx, points) in arcs {
        elevation.edge_points[idx] = points;
        graded.insert(idx);
    }
    for (node, start) in &starts {
        if !route_at.contains_key(node) {
            elevation.node_elevations.insert(*node, start.height);
        }
    }
    elevation.graded = graded;
}

/// Levels the forks of an open area against the line the car starts on, as it is drawn.
fn level_open_area(
    graph: &RoadGraph,
    solved: &SolvedTrack,
    rings: &BTreeSet<u64>,
    ground: &dyn TerrainSampler,
    elevation: &mut ElevationSolution,
) {
    let spawn_ways: BTreeSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
    let crossing = elevation.crossings.iter().flat_map(|c| [c.upper_edge_idx, c.lower_edge_idx]);
    let keep: BTreeSet<usize> = crossing
        .chain(graph.edges.iter().filter(|e| !is_street(e)).map(|e| e.idx))
        .collect();
    follow_ground(graph, &spawn_ways, &keep, ground, elevation);
    let spawn = (solved.centerline.len() >= 3).then(|| {
        let stage = Stage::new(graph, solved, elevation);
        let line = &solved.centerline;
        Road::new(
            line.iter().map(|s| s.pos).collect(),
            stage.heights,
            stage.banks,
            line.iter().map(|s| 0.5 * f64::from(s.width_m)).collect(),
            line.iter().all(|s| graph.edges[s.edge_idx].oneway),
        )
    });
    level_forks(graph, spawn, &spawn_ways, &keep, rings, elevation);
}

/// The ways of `edges` in groups that touch each other: one per roundabout.
fn connected(graph: &RoadGraph, edges: &[usize]) -> Vec<Vec<usize>> {
    let mut left: BTreeSet<usize> = edges.iter().copied().collect();
    let mut groups = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut group = vec![first];
        let mut i = 0;
        while i < group.len() {
            let here = &graph.edges[group[i]];
            let ends = [here.from_node, here.to_node];
            let touching: Vec<usize> = left
                .iter()
                .copied()
                .filter(|&idx| {
                    let edge = &graph.edges[idx];
                    ends.contains(&edge.from_node) || ends.contains(&edge.to_node)
                })
                .collect();
            for idx in touching {
                left.remove(&idx);
                group.push(idx);
            }
            i += 1;
        }
        groups.push(group);
    }
    groups
}

/// The plane a roundabout lies on: the one the arc the stage drives lies on, or nearly.
///
/// The stage's arc keeps its profile, which is not exactly flat, so close to it the plane takes
/// up what is left between the two and the ring closes without a step.
struct RingPlane {
    centre: Point2,
    /// Height at the centre, and slope along x and z.
    plane: [f64; 3],
    /// What the stage's arc stands above the plane, at each of its points.
    left_over: Vec<(Point2, f64)>,
}

/// Distance (m) from the stage's arc at which the ring is back on its plane.
const RING_EASE_M: f64 = 6.0;
/// Weight of a point of the ring the stage does not drive, against one it does.
const RING_REST_WEIGHT: f64 = 0.2;

impl RingPlane {
    fn new(
        graph: &RoadGraph,
        stage: &Stage,
        elevation: &ElevationSolution,
        ring: &[usize],
        starts: &BTreeMap<u64, Start>,
    ) -> Option<Self> {
        let mut arc: Vec<(Point2, f64)> = stage
            .solved
            .centerline
            .iter()
            .zip(&stage.heights)
            .filter(|(s, _)| ring.contains(&s.edge_idx))
            .map(|(s, &y)| (s.pos, y))
            .collect();
        let nodes: BTreeSet<u64> = ring
            .iter()
            .flat_map(|&idx| [graph.edges[idx].from_node, graph.edges[idx].to_node])
            .collect();
        for node in &nodes {
            if let (Some(at), Some(start)) = (graph.nodes.get(node), starts.get(node)) {
                arc.push((at.pos, start.height));
            }
        }
        if arc.len() < 3 {
            return None;
        }
        // The stage's arc decides. The rest of the ring has a small say at the height it was
        // solved at, so an arc of a few metres does not tilt the far side of the ring by itself.
        let driven: BTreeSet<usize> = stage.solved.centerline.iter().map(|s| s.edge_idx).collect();
        let rest = ring
            .iter()
            .filter(|idx| !driven.contains(idx))
            .flat_map(|&idx| elevation.edge_points.get(idx).into_iter().flatten())
            .map(|p| (p.xz(), p.y, RING_REST_WEIGHT));
        let points: Vec<(Point2, f64, f64)> =
            arc.iter().map(|&(p, y)| (p, y, 1.0)).chain(rest).collect();
        let n: f64 = points.iter().map(|p| p.2).sum();
        let mean_of = |f: &dyn Fn(&(Point2, f64, f64)) -> f64| {
            points.iter().map(|p| f(p) * p.2).sum::<f64>() / n
        };
        let centre = Point2::new(mean_of(&|p| p.0.x), mean_of(&|p| p.0.z));
        let mean = mean_of(&|p| p.1);
        // Least squares around the mean; the metre added to the diagonal keeps it solvable when
        // the points stand in a line.
        let (mut xx, mut xz, mut zz, mut xy, mut zy) = (n, 0.0, n, 0.0, 0.0);
        for (p, y, w) in &points {
            let (dx, dz, dy) = (p.x - centre.x, p.z - centre.z, y - mean);
            xx += w * dx * dx;
            xz += w * dx * dz;
            zz += w * dz * dz;
            xy += w * dx * dy;
            zy += w * dz * dy;
        }
        let det = xx * zz - xz * xz;
        let plane = [mean, (xy * zz - zy * xz) / det, (zy * xx - xy * xz) / det];
        let mut out = Self { centre, plane, left_over: Vec::new() };
        out.left_over = arc.iter().map(|&(p, y)| (p, y - out.flat(p))).collect();
        Some(out)
    }

    fn flat(&self, p: Point2) -> f64 {
        self.plane[0]
            + self.plane[1] * (p.x - self.centre.x)
            + self.plane[2] * (p.z - self.centre.z)
    }

    fn at(&self, p: Point2) -> f64 {
        let (mut near, mut sum, mut weights) = (f64::INFINITY, 0.0, 0.0);
        for (q, left) in &self.left_over {
            let d = p.dist(*q);
            let w = 1.0 / (d * d + 1e-4);
            near = near.min(d);
            sum += w * left;
            weights += w;
        }
        self.flat(p) + sum / weights * below(near, (0.0, RING_EASE_M))
    }
}

/// How much of the grade of the street `from` goes on past `node`: all of it into a street that
/// carries straight on, none where every other street leaves across it.
fn alignment(
    graph: &RoadGraph,
    node: u64,
    from: usize,
    streets_at: &BTreeMap<u64, Vec<usize>>,
) -> f64 {
    let leaving = |idx: usize| -> Point2 {
        let edge = &graph.edges[idx];
        let pts = &edge.points;
        if edge.from_node == node {
            (pts[1] - pts[0]).normalized()
        } else {
            (pts[pts.len() - 2] - pts[pts.len() - 1]).normalized()
        }
    };
    let back = leaving(from);
    streets_at
        .get(&node)
        .into_iter()
        .flatten()
        .filter(|&&idx| idx != from)
        .map(|&idx| -back.dot(leaving(idx)))
        .fold(0.0, f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elevation_solver::{ElevationSolver, ElevationSolverConfig};
    use crate::graph::{RouteStrategy, StageWaypoint, TrackMode};
    use crate::types::{BridgeStructure, HighwayKind, RoadInput, RoadSurfaceType};

    /// Ground whose height only depends on the distance to the stage, which runs along `x = 0`.
    struct Ground(fn(f64) -> f64);

    impl TerrainSampler for Ground {
        fn sample_height(&self, x: f64, _z: f64) -> f64 {
            (self.0)(x)
        }
    }

    fn road(id: u64, kind: HighwayKind, nodes: &[(u64, f64, f64)]) -> RoadInput {
        RoadInput {
            id,
            name: None,
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: nodes.iter().map(|n| n.0).collect(),
            points: nodes.iter().map(|n| Point2::new(n.1, n.2)).collect(),
        }
    }

    /// A stage running north with one street hanging from it: the graph, the route, and the
    /// heights before and after the grading.
    fn scene(
        street: &[(u64, f64, f64)],
        ground: Ground,
    ) -> (RoadGraph, SolvedTrack, ElevationSolution, ElevationSolution) {
        let stage = [(1, 0.0, 0.0), (2, 0.0, 100.0), (3, 0.0, 200.0), (4, 0.0, 300.0)];
        let graph = RoadGraph::from_roads(&[
            road(1, HighwayKind::Secondary, &stage),
            road(2, HighwayKind::Residential, street),
        ])
        .expect("graph");
        let waypoints = stage
            .iter()
            .map(|n| StageWaypoint::Coord(Point2::new(n.1, n.2)))
            .collect();
        let solved = graph
            .solve_mode_with_strategy(
                &TrackMode::RallyStage { waypoints, split_count: 0 },
                RouteStrategy::FullRoad,
            )
            .expect("route");
        let before = ElevationSolver::new(ElevationSolverConfig::default())
            .solve(&graph, &ground)
            .expect("elevation");
        let mut after = before.clone();
        grade_joining_streets(&graph, &solved, &BTreeSet::new(), &ground, &mut after);
        (graph, solved, before, after)
    }

    /// The street of the scene, from the junction outwards.
    fn street_of(graph: &RoadGraph, elevation: &ElevationSolution) -> Vec<Point3> {
        let edge = graph.edges.iter().find(|e| e.way_id == 2).expect("street");
        let mut pts = elevation.edge_points[edge.idx].clone();
        if pts[0].x.abs() > pts[pts.len() - 1].x.abs() {
            pts.reverse();
        }
        pts
    }

    fn steepest(pts: &[Point3]) -> f64 {
        pts.windows(2)
            .map(|w| (w[1].y - w[0].y).abs() / w[0].xz().dist(w[1].xz()).max(0.1))
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_street_up_a_bank_leaves_the_stage_as_a_ramp_and_not_as_a_wall() {
        // A hillside that climbs at 35 % for sixteen metres: more than the solver lets a street
        // climb, which leaves the rest for the first metres of it.
        let (graph, solved, before, after) = scene(
            &[(2, 0.0, 100.0), (10, 30.0, 110.0), (11, 100.0, 130.0)],
            Ground(|x| 100.0 + ((x - 5.0).max(0.0) * 0.35).min(16.0)),
        );
        let (was, now) = (street_of(&graph, &before), street_of(&graph, &after));
        assert!(steepest(&was) > 0.3, "the scene has no wall: {}", steepest(&was));
        assert!(steepest(&now) <= MAX_GRADE + 0.01, "{}", steepest(&now));
        // Level with the stage while it runs over it, and back on the hill at the end.
        for p in now.iter().filter(|p| p.x < 5.0) {
            assert!((p.y - 100.0).abs() < 0.12, "{p:?}");
        }
        assert!((now[now.len() - 1].y - 116.0).abs() < 0.6, "{:?}", now[now.len() - 1]);
        for sample in &solved.centerline {
            let idx = sample.edge_idx;
            assert_eq!(before.edge_points[idx], after.edge_points[idx]);
        }
    }

    #[test]
    fn a_street_steeper_than_the_solver_allows_stays_on_its_hill() {
        let hill = |x: f64| 100.0 + (x - 5.0).max(0.0) * 0.2;
        let (graph, _, before, after) =
            scene(&[(2, 0.0, 100.0), (10, 60.0, 100.0), (11, 120.0, 100.0)], Ground(hill));
        let off = |pts: &[Point3]| -> f64 {
            pts.iter()
                .filter(|p| p.x > 75.0)
                .map(|p| (p.y - hill(p.x)).abs())
                .fold(0.0, f64::max)
        };
        let (was, now) = (off(&street_of(&graph, &before)), off(&street_of(&graph, &after)));
        assert!(was > 3.0, "the solver keeps it on the hill: {was}");
        assert!(now < 0.8, "{now}");
    }

    #[test]
    fn a_roundabout_lies_on_the_plane_of_the_arc_the_stage_drives() {
        // Rough ground under the ring: each entry would pull it to a height of its own.
        struct Rough;
        impl TerrainSampler for Rough {
            fn sample_height(&self, x: f64, z: f64) -> f64 {
                100.0 + 0.02 * z + if x < -5.0 { 1.5 } else { 0.0 }
            }
        }
        let at = |deg: f64| (12.0 * deg.to_radians().sin(), -12.0 * deg.to_radians().cos());
        let ring: Vec<(u64, f64, f64)> = (0..=12)
            .map(|i| {
                let (x, z) = at(30.0 * f64::from(i % 12));
                (100 + i as u64 % 12, x, z)
            })
            .collect();
        let mut circle = road(3, HighwayKind::Secondary, &ring);
        circle.oneway = true;
        let graph = RoadGraph::from_roads(&[
            road(1, HighwayKind::Secondary, &[(1, 0.0, -112.0), (100, 0.0, -12.0)]),
            road(2, HighwayKind::Secondary, &[(106, 0.0, 12.0), (2, 0.0, 112.0)]),
            circle,
            road(4, HighwayKind::Residential, &[(103, 12.0, 0.0), (9, 80.0, 0.0)]),
            road(5, HighwayKind::Residential, &[(109, -12.0, 0.0), (8, -80.0, 0.0)]),
        ])
        .expect("graph");
        let ends = [(0.0, -112.0), (0.0, 112.0)];
        let solved = graph
            .solve_mode_with_strategy(
                &TrackMode::RallyStage {
                    waypoints: ends
                        .iter()
                        .map(|&(x, z)| StageWaypoint::Coord(Point2::new(x, z)))
                        .collect(),
                    split_count: 0,
                },
                RouteStrategy::FullRoad,
            )
            .expect("route");
        let before = ElevationSolver::new(ElevationSolverConfig::default())
            .solve(&graph, &Rough)
            .expect("elevation");
        let mut after = before.clone();
        grade_joining_streets(&graph, &solved, &BTreeSet::from([3]), &Rough, &mut after);
        let route: BTreeSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
        let free = |elevation: &ElevationSolution| -> Vec<Vec<Point3>> {
            graph
                .edges
                .iter()
                .filter(|e| e.way_id == 3 && !route.contains(&e.idx))
                .map(|e| elevation.edge_points[e.idx].clone())
                .collect()
        };
        let steep = |arcs: &[Vec<Point3>]| arcs.iter().map(|a| steepest(a)).fold(0.0, f64::max);
        let (was, now) = (steep(&free(&before)), steep(&free(&after)));
        assert!(was > 0.0, "the stage drives the whole ring");
        assert!(now < 0.1 && now < was, "{was} -> {now}");
        // The entries start on the ring.
        for edge in graph.edges.iter().filter(|e| e.way_id == 4 || e.way_id == 5) {
            for (node, p) in [
                (edge.from_node, after.edge_points[edge.idx][0]),
                (edge.to_node, after.edge_points[edge.idx][after.edge_points[edge.idx].len() - 1]),
            ] {
                assert!((after.node_elevations[&node] - p.y).abs() < 0.3, "{node}: {p:?}");
            }
        }
    }

    #[test]
    fn a_street_at_a_sharp_angle_stays_on_the_stage_until_they_separate() {
        let (graph, _, _, after) = scene(
            &[(2, 0.0, 100.0), (10, 12.0, 160.0), (11, 30.0, 220.0), (12, 60.0, 280.0)],
            Ground(|x| 100.0 + (x - 2.0).clamp(0.0, 6.0)),
        );
        let now = street_of(&graph, &after);
        for p in now.iter().filter(|p| p.x < 6.5) {
            assert!((p.y - 100.0).abs() < 0.15, "a wall across the mouth: {p:?}");
        }
        assert!(steepest(&now) <= MAX_GRADE + 0.01, "{}", steepest(&now));
        assert!(now[now.len() - 1].y > 104.0, "{:?}", now[now.len() - 1]);
    }

    #[test]
    fn a_lane_beside_the_stage_is_level_and_a_street_on_another_level_is_not() {
        let lane = [(2, 0.0, 100.0), (10, 9.0, 112.0), (11, 9.0, 188.0), (3, 0.0, 200.0)];
        let middle = |ground: Ground| {
            let (graph, _, _, after) = scene(&lane, ground);
            let edge = graph.edges.iter().find(|e| e.way_id == 2).expect("lane");
            let beside = graph
                .edges
                .iter()
                .find(|e| e.way_id == 1 && e.points.iter().all(|p| p.z > 99.0 && p.z < 201.0))
                .expect("stage");
            let at = |idx: usize, x: f64| {
                after.sample_edge_y_at_point(idx, Point2::new(x, 150.0)).expect("height")
            };
            at(edge.idx, 9.0) - at(beside.idx, 0.0)
        };
        let close = middle(Ground(|x| 100.0 - (x - 5.5).clamp(0.0, 0.7)));
        assert!(close.abs() < 0.2, "{close}");
        let below = middle(Ground(|x| 100.0 - (3.0 * (x - 5.0)).clamp(0.0, 7.0)));
        assert!(below < -4.0, "{below}");
    }
}
