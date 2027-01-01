// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The arms of a junction a driver could take for the stage, and where the stage goes instead.
//!
//! A rally stage runs through junctions it does not follow. The driver arrives at the speed of the
//! stage and the arm that leaves the junction as wide as the road, or straighter than the road's own
//! turn, is the one he will take: nothing in the meshes says otherwise. This module answers, once
//! and in one voice, which arms of which junctions are a trap and where their mouth is, so the
//! generator can close them with a fence and the pipeline can post the arrow board that points the
//! other way.
//!
//! An arm counts as a trap when it is at least as wide as the route (within [`ARM_WIDTH_MARGIN_M`])
//! or when it leaves the junction straighter than the route does, by [`ARM_STRAIGHTER_DEG`]. A
//! narrow track is a track: its fence stands further in. A fence stands well inside its branch,
//! so the junction keeps its whole shape, and an arm that soon comes back to the route is a lane
//! of the junction and is left open.

use std::collections::HashSet;

use crate::graph::{CenterlineSample, RoadEdge, RoadGraph};
use crate::route_keepout::RouteKeepOut;
use crate::types::Point2;

/// How much narrower than the route an arm may be and still be read as a road (m).
pub const ARM_WIDTH_MARGIN_M: f32 = 1.0;

/// How much straighter than the route an arm has to go before it reads as the road ahead (deg).
pub const ARM_STRAIGHTER_DEG: f64 = 20.0;

/// How far into an arm its closing fence stands, when the arm is long enough (m).
pub const ARM_FENCE_M: f64 = 30.0;

/// How far into a narrow track its fence stands (m).
pub const TRACK_FENCE_M: f64 = 36.0;

/// The nearest a fence ever stands to its junction (m).
pub const ARM_FENCE_MIN_M: f64 = 6.0;

/// A fence keeps this much of a short branch behind it (m).
const FENCE_END_M: f64 = 3.0;

/// An arm that comes back to the route within [`FENCE_SLIDE_M`] by a drawing at least this short
/// (m) is a lane of the junction, not a way off the stage.
const LINK_MAX_M: f64 = 80.0;

/// Under this width an arm is a track, not a road (m).
pub const TRACK_WIDTH_M: f32 = 4.5;

/// How far before a guided junction the advance arrow board stands (m).
pub const GUIDANCE_ADVANCE_M: f64 = 70.0;

/// Two plates of the same face turned the same way are never posted closer than this (m).
pub const GUIDANCE_REPEAT_M: f64 = 55.0;

/// How much wider than its arm a closing fence is, before the end posts (m).
pub const ARM_FENCE_EXTRA_M: f32 = 1.0;

/// What a fence keeps between itself and the carriageway of the route (m): half a metre and the
/// thickness of its posts.
pub const FENCE_CLEARANCE_M: f64 = 0.6;

/// How far down an arm a fence that does not fit in its mouth may move (m).
const FENCE_SLIDE_M: f64 = 50.0;

/// How far from the edge of any other carriageway a fence rather stands (m): nearer than this it
/// is in the mouth of a junction.
const FENCE_APART_M: f64 = 8.0;

/// Where a fence stands: its middle and the way the arm runs there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FenceSpot {
    pub pos: Point2,
    pub direction: Point2,
}

/// One arm of a junction that could be taken by mistake.
#[derive(Debug, Clone, PartialEq)]
pub struct JunctionArm {
    /// Edge of the arm, as the graph indexes it.
    pub edge_idx: usize,
    /// Where the fence that closes the arm stands, or `None` when there is no room for one clear
    /// of the route (or an earlier pass of the route already closed this arm).
    pub fence: Option<FenceSpot>,
    /// Width of the arm at its mouth (m).
    pub width_m: f32,
    /// `true` for a track, whose fence stands further into the arm.
    pub track: bool,
    /// The arm's own drawing from the junction outwards, for as far as a fence may move.
    pub path: Vec<Point2>,
    /// The edges that drawing runs along, in order.
    pub path_edges: Vec<usize>,
    /// The other carriageways round the drawing, as segments with their half widths: a fence
    /// never stands across one.
    pub others: Vec<(Point2, Point2, f64)>,
}

impl JunctionArm {
    /// Half the length of the fence of this arm, end posts included.
    pub fn fence_half_span_m(&self) -> f64 {
        f64::from(self.width_m + ARM_FENCE_EXTRA_M) * 0.5 + 0.4
    }

    /// The spot for the fence: the deep one, or the nearest to it further out, else nearer to
    /// the junction; the whole fence clear of `route` and of every other carriageway.
    pub fn fit_fence(&self, route: &RouteKeepOut) -> Option<FenceSpot> {
        let deep = if self.track { TRACK_FENCE_M } else { ARM_FENCE_M };
        let length: f64 = self.path.windows(2).map(|w| w[0].dist(w[1])).sum();
        let start = deep.min(length - FENCE_END_M).max(ARM_FENCE_MIN_M);
        let half = self.fence_half_span_m();
        let fits = |d: f64, apart: f64| {
            let spot = point_along(&self.path, d)?;
            let right = spot.direction.perp().scale(half);
            let (a, b) = (spot.pos - right, spot.pos + right);
            let clear = route.segment_clearance(a, b) >= FENCE_CLEARANCE_M
                && self.others.iter().all(|&(p, q, other_half)| {
                    (0..=4).all(|k| {
                        let on = a.lerp(b, f64::from(k) / 4.0);
                        distance_to_segment(on, p, q) >= other_half + apart
                    })
                });
            clear.then_some(spot)
        };
        let outwards = std::iter::successors(Some(start), |d| Some(d + 1.0))
            .take_while(|&d| d <= FENCE_SLIDE_M);
        let inwards = std::iter::successors(Some(start - 1.0), |d| Some(d - 1.0))
            .take_while(|&d| d >= ARM_FENCE_MIN_M);
        // First well away from any other carriageway, out of the crossing; else just off it.
        let spots: Vec<f64> = outwards.chain(inwards).collect();
        [FENCE_APART_M, 0.2]
            .iter()
            .find_map(|&apart| spots.iter().find_map(|&d| fits(d, apart)))
    }
}

fn distance_to_segment(p: Point2, a: Point2, b: Point2) -> f64 {
    let ab = b - a;
    let len2 = ab.x * ab.x + ab.z * ab.z;
    let ap = p - a;
    let t = if len2 > 1e-12 {
        ((ap.x * ab.x + ap.z * ab.z) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    p.dist(a.lerp(b, t))
}

/// The segments of the drivable roads near `path` that it does not run along.
fn other_carriageways(
    graph: &RoadGraph,
    main_edges: &HashSet<usize>,
    path: &[Point2],
    own: &[usize],
) -> Vec<(Point2, Point2, f64)> {
    let mut out = Vec::new();
    for (i, edge) in graph.edges.iter().enumerate() {
        if own.contains(&i)
            || main_edges.contains(&i)
            || !edge.kind.is_drivable()
            || edge.bridge
            || edge.tunnel
            || edge.layer != 0
        {
            continue;
        }
        for w in edge.points.windows(2) {
            let reach = FENCE_SLIDE_M + w[0].dist(w[1]);
            if path.first().is_some_and(|&p| p.dist(w[0]) <= reach) {
                out.push((w[0], w[1], f64::from(edge.width_m) * 0.5));
            }
        }
    }
    out
}

/// The point `d` metres along a polyline and the direction there, `None` past its end.
fn point_along(path: &[Point2], d: f64) -> Option<FenceSpot> {
    let mut rest = d;
    for w in path.windows(2) {
        let len = w[0].dist(w[1]);
        if len > 1e-6 && rest <= len {
            return Some(FenceSpot {
                pos: w[0].lerp(w[1], rest / len),
                direction: (w[1] - w[0]).normalized(),
            });
        }
        rest -= len;
    }
    None
}

/// The drawing of an arm from `node` outwards, carried on through the nodes where the road only
/// changes edge, until it is long enough for a fence to slide along. Returns the drawing and the
/// edges it runs along.
fn arm_path(
    graph: &RoadGraph,
    main_edges: &HashSet<usize>,
    node: u64,
    first: usize,
) -> (Vec<Point2>, Vec<usize>) {
    let mut path: Vec<Point2> = Vec::new();
    let (mut node, mut edge_idx) = (node, first);
    let mut length = 0.0;
    let mut walked: Vec<usize> = Vec::new();
    while length < FENCE_SLIDE_M && !walked.contains(&edge_idx) {
        walked.push(edge_idx);
        let Some(edge) = graph.edges.get(edge_idx) else {
            break;
        };
        let mut points = edge.points.clone();
        let far = if edge.from_node == node {
            edge.to_node
        } else {
            points.reverse();
            edge.from_node
        };
        for p in points {
            if let Some(&last) = path.last() {
                if last.dist(p) < 1e-6 {
                    continue;
                }
                length += last.dist(p);
            }
            path.push(p);
        }
        let mut onward = graph
            .adjacency
            .get(&far)
            .into_iter()
            .flatten()
            .map(|er| er.edge_idx)
            .filter(|&e| e != edge_idx && !main_edges.contains(&e));
        match (onward.next(), onward.next()) {
            (Some(next), None) => (node, edge_idx) = (far, next),
            _ => break,
        }
    }
    (path, walked)
}

/// Whether the drawing of an arm ends on another node of the route, soon: a lane of the junction.
fn comes_back(
    graph: &RoadGraph,
    main_edges: &HashSet<usize>,
    node: u64,
    path_edges: &[usize],
) -> bool {
    let mut at = node;
    let mut length = 0.0;
    for edge in path_edges.iter().filter_map(|&e| graph.edges.get(e)) {
        at = if edge.from_node == at {
            edge.to_node
        } else {
            edge.from_node
        };
        length += edge.points.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
    }
    at != node
        && length <= LINK_MAX_M
        && graph.adjacency.get(&at).is_some_and(|adj| {
            adj.iter().any(|er| main_edges.contains(&er.edge_idx))
        })
}

/// A junction of the route where a wrong arm looks like the way on.
#[derive(Debug, Clone, PartialEq)]
pub struct GuidedJunction {
    pub node_id: u64,
    /// Distance along the route where the junction stands (m).
    pub along_m: f64,
    /// Position of the junction, in plan.
    pub node: Point2,
    /// Direction the route takes after the junction.
    pub route_out: Point2,
    /// Direction the driver arrives in, over the last stretch before the junction.
    pub approach: Point2,
    /// Where the route has gone a few lengths past the junction, seen from it: what an arrow
    /// board has to show.
    pub route_ahead: Point2,
    /// How far the route turns through the junction (deg), positive to the driver's right.
    pub turn_deg: f64,
    /// The arms that could be taken for the stage.
    pub arms: Vec<JunctionArm>,
}

impl GuidedJunction {
    /// The arm with the widest mouth, the one a driver reads first.
    pub fn widest_arm_m(&self) -> f32 {
        self.arms.iter().map(|arm| arm.width_m).fold(0.0, f32::max)
    }
}

/// The junctions of the route whose wrong arms look like the way on, in route order.
pub fn plan_route_guidance(
    graph: &RoadGraph,
    centerline: &[CenterlineSample],
    main_edges: &HashSet<usize>,
) -> Vec<GuidedJunction> {
    let mut out: Vec<GuidedJunction> = Vec::new();
    let route = RouteKeepOut::from_stations(centerline.iter().map(|s| (s.pos, s.width_m)));
    // A route that passes a junction twice gets a board each time, and each arm one fence.
    let mut passes: HashSet<(u64, usize, usize)> = HashSet::new();
    let mut closed: HashSet<(u64, usize)> = HashSet::new();
    for pair in centerline.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if a.edge_idx == b.edge_idx {
            continue;
        }
        let (Some(ea), Some(eb)) = (graph.edges.get(a.edge_idx), graph.edges.get(b.edge_idx)) else {
            continue;
        };
        // The node the two edges of the route share: that is the junction.
        let node_id = if ea.to_node == eb.from_node {
            ea.to_node
        } else if ea.from_node == eb.to_node {
            ea.from_node
        } else {
            continue;
        };
        if !passes.insert((node_id, a.edge_idx, b.edge_idx)) {
            continue;
        }
        let Some(node) = graph.nodes.get(&node_id) else {
            continue;
        };
        let Some(adj) = graph.adjacency.get(&node_id) else {
            continue;
        };
        // The route's own turn, read off the two edges' drawings: the centerline's tangents are
        // smoothed across the seam and never show the corner.
        let (Some(back), Some(route_out)) = (direction_away(ea, node_id), direction_away(eb, node_id))
        else {
            continue;
        };
        let route_in = back.scale(-1.0);
        let route_turn = turn_deg(route_in, route_out);
        let mut arms: Vec<JunctionArm> = Vec::new();
        for er in adj {
            if main_edges.contains(&er.edge_idx) {
                continue;
            }
            let Some(edge) = graph.edges.get(er.edge_idx) else {
                continue;
            };
            if !edge.kind.is_drivable()
                || edge.bridge
                || edge.tunnel
                || edge.layer != 0
                || edge.points.len() < 2
            {
                continue;
            }
            let Some(direction) = direction_away(edge, node_id) else {
                continue;
            };
            let arm_turn = turn_deg(route_in, direction);
            let as_wide = edge.width_m + ARM_WIDTH_MARGIN_M >= a.width_m;
            let straighter = arm_turn.abs() + ARM_STRAIGHTER_DEG < route_turn.abs();
            if !as_wide && !straighter {
                continue;
            }
            let (path, path_edges) = arm_path(graph, main_edges, node_id, er.edge_idx);
            let others = other_carriageways(graph, main_edges, &path, &path_edges);
            let link = comes_back(graph, main_edges, node_id, &path_edges);
            let mut arm = JunctionArm {
                edge_idx: er.edge_idx,
                fence: None,
                width_m: edge.width_m,
                track: edge.width_m < TRACK_WIDTH_M,
                path,
                path_edges,
                others,
            };
            if closed.insert((node_id, er.edge_idx)) && !link {
                arm.fence = arm.fit_fence(&route);
            }
            arms.push(arm);
        }
        if arms.is_empty() {
            continue;
        }
        let along_m = a.distance_m;
        let towards = |from_m: f64, to_m: f64, fallback: Point2| {
            let d = route_point(centerline, to_m) - route_point(centerline, from_m);
            if d.norm() > 1.0 {
                d.normalized()
            } else {
                fallback
            }
        };
        out.push(GuidedJunction {
            node_id,
            along_m,
            node: node.pos,
            route_out,
            approach: towards(along_m - APPROACH_M, along_m, route_in),
            route_ahead: towards(along_m, along_m + AHEAD_M, route_out),
            turn_deg: route_turn,
            arms,
        });
    }
    out
}

/// Stretch before a junction that gives the driver's heading (m).
const APPROACH_M: f64 = 12.0;

/// How far past a junction the route is looked at to draw its arrow (m).
const AHEAD_M: f64 = 25.0;

/// Position of the route at `distance_m`, clamped to its ends.
fn route_point(centerline: &[CenterlineSample], distance_m: f64) -> Point2 {
    let i = centerline.partition_point(|s| s.distance_m < distance_m);
    match (i.checked_sub(1).and_then(|k| centerline.get(k)), centerline.get(i)) {
        (Some(a), Some(b)) => {
            let span = (b.distance_m - a.distance_m).max(1e-9);
            a.pos.lerp(b.pos, ((distance_m - a.distance_m) / span).clamp(0.0, 1.0))
        }
        (Some(a), None) => a.pos,
        (None, Some(b)) => b.pos,
        (None, None) => Point2::new(0.0, 0.0),
    }
}

/// Direction an edge leaves `node` along its own drawing.
fn direction_away(edge: &RoadEdge, node: u64) -> Option<Point2> {
    let n = edge.points.len();
    if n < 2 {
        return None;
    }
    let direction = if edge.from_node == node {
        edge.points[1] - edge.points[0]
    } else if edge.to_node == node {
        edge.points[n - 2] - edge.points[n - 1]
    } else {
        return None;
    };
    (direction.norm() > 1e-6).then(|| direction.normalized())
}

/// Signed turn from `from` to `to` (deg), positive to the driver's right.
fn turn_deg(from: Point2, to: Point2) -> f64 {
    let cross = from.x * to.z - from.z * to.x;
    let dot = from.x * to.x + from.z * to.z;
    cross.atan2(dot).to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{BridgeStructure, HighwayKind, RoadInput, RoadSurfaceType};

    fn road(id: u64, nodes: Vec<u64>, points: &[(f64, f64)], width_m: f32) -> RoadInput {
        RoadInput {
            id,
            name: None,
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(width_m),
            oneway: false,
            bridge: false,
            bridge_structure: BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: nodes,
            points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        }
    }

    fn guidance(roads: &[RoadInput]) -> Vec<GuidedJunction> {
        guidance_via(roads, &[1, 2, 3]).0
    }

    /// The guidance of a stage through `waypoints`, and the carriageway of that stage.
    fn guidance_via(roads: &[RoadInput], waypoints: &[u64]) -> (Vec<GuidedJunction>, RouteKeepOut) {
        use crate::{StageWaypoint, TrackMode};
        let graph = RoadGraph::from_roads(roads).expect("graph");
        let solved = graph
            .solve_mode(&TrackMode::RallyStage {
                waypoints: waypoints.iter().map(|&n| StageWaypoint::NodeId(n)).collect(),
                split_count: 0,
            })
            .expect("stage");
        let main_edges: HashSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
        let route = RouteKeepOut::from_stations(solved.centerline.iter().map(|s| (s.pos, s.width_m)));
        (plan_route_guidance(&graph, &solved.centerline, &main_edges), route)
    }

    /// Every fence of every junction stands clear of the route, end posts and all.
    fn assert_fences_clear(guided: &[GuidedJunction], route: &RouteKeepOut) -> usize {
        let mut fences = 0;
        for arm in guided.iter().flat_map(|j| &j.arms) {
            let Some(spot) = arm.fence else {
                continue;
            };
            let right = spot.direction.perp().scale(arm.fence_half_span_m() + 0.06);
            let clear = route.segment_clearance(spot.pos - right, spot.pos + right);
            assert!(clear >= 0.5, "la valla de {arm:?} se mete en la ruta: {clear:.2} m");
            fences += 1;
        }
        fences
    }

    /// A fork at 15 degrees: in its mouth the fence would reach across the route, so it goes on
    /// down the arm until it fits.
    #[test]
    fn a_fork_at_a_narrow_angle_keeps_its_fence_off_the_route() {
        let (sin, cos) = 15.0_f64.to_radians().sin_cos();
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (400.0, 0.0)], 6.0),
            road(3, vec![2, 4], &[(200.0, 0.0), (200.0 + 200.0 * cos, 200.0 * sin)], 6.0),
        ];
        let (guided, route) = guidance_via(&roads, &[1, 2, 3]);
        assert_eq!(assert_fences_clear(&guided, &route), 1, "{guided:?}");
        let spot = guided[0].arms[0].fence.expect("fits further down");
        assert!(spot.pos.dist(Point2::new(200.0, 0.0)) > 20.0, "{spot:?}");
    }

    /// The route turns half right at a crossroads and the fence of the road straight on must not
    /// reach the way the route turns onto.
    #[test]
    fn a_route_turning_at_a_crossroads_is_not_fenced_across() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 8.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (340.0, 140.0)], 8.0),
            road(3, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 8.0),
            road(4, vec![2, 5], &[(200.0, 0.0), (200.0, -200.0)], 8.0),
        ];
        let (guided, route) = guidance_via(&roads, &[1, 2, 3]);
        assert!(assert_fences_clear(&guided, &route) >= 1, "{guided:?}");
    }

    /// The route comes back past the mouth of an arm: the fence has to clear that pass as well.
    #[test]
    fn a_fence_clears_the_second_pass_of_the_route_too() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (200.0, 200.0)], 6.0),
            road(3, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 6.0),
            road(4, vec![3, 5], &[(200.0, 200.0), (208.0, 200.0)], 6.0),
            road(5, vec![5, 6], &[(208.0, 200.0), (208.0, -200.0)], 6.0),
        ];
        let (guided, route) = guidance_via(&roads, &[1, 2, 3, 5, 6]);
        assert_eq!(assert_fences_clear(&guided, &route), 1, "{guided:?}");
    }

    /// The arrow shows where the route has gone, not the first metre of its drawing.
    #[test]
    fn the_arrow_follows_the_route_past_the_junction() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            // It leaves straight for a couple of metres and then swings north.
            road(2, vec![2, 7, 8, 3], &[(200.0, 0.0), (202.0, 0.0), (210.0, 30.0), (210.0, 200.0)], 6.0),
            road(3, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 6.0),
        ];
        let guided = guidance(&roads);
        let junction = &guided[0];
        assert!(junction.route_ahead.z > 0.7, "{junction:?}");
        assert!(junction.approach.x > 0.99, "{junction:?}");
    }

    /// A junction where the stage turns and an arm of the same width goes straight on: the arm is
    /// a trap, and its fence stands in its mouth.
    #[test]
    fn an_arm_as_wide_as_the_route_that_goes_straighter_is_guided() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            // The route turns north at node 2...
            road(2, vec![2, 3], &[(200.0, 0.0), (200.0, 200.0)], 6.0),
            // ...and a road as wide as it goes straight on, east.
            road(3, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 6.0),
        ];
        let guided = guidance(&roads);
        assert_eq!(guided.len(), 1, "un cruce guiado: {guided:?}");
        let junction = &guided[0];
        assert_eq!(junction.arms.len(), 1);
        let arm = &junction.arms[0];
        assert_eq!(arm.edge_idx, 2);
        assert!(!arm.track);
        let fence = arm.fence.expect("fence").pos;
        assert!(
            (fence.dist(Point2::new(200.0, 0.0)) - ARM_FENCE_M).abs() < 1e-6,
            "la valla va en la boca del ramal, no más adentro: {fence:?}"
        );
        assert!(
            junction.turn_deg.abs() > 60.0,
            "la ruta gira en el cruce: {}",
            junction.turn_deg
        );
    }

    /// A narrow track that goes straight on off a turning road still reads as the way on, but its
    /// fence stands further in: the mouth of a track is not the mouth of a road.
    #[test]
    fn a_narrow_track_keeps_its_fence_further_in() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (200.0, 200.0)], 6.0),
            road(3, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 3.0),
        ];
        let guided = guidance(&roads);
        assert_eq!(guided.len(), 1, "la pista recta es la trampa: {guided:?}");
        let arm = &guided[0].arms[0];
        assert!(arm.track);
        let fence = arm.fence.expect("fence").pos;
        assert!(
            (fence.dist(Point2::new(200.0, 0.0)) - TRACK_FENCE_M).abs() < 1e-6,
            "la pista cierra más adentro: {fence:?}"
        );
    }

    /// An arm that soon comes back to the route is a lane of the junction and stays open, and the
    /// fence of an arm that leads away stands well inside it.
    #[test]
    fn a_lane_that_comes_back_to_the_route_is_not_fenced() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (200.0, 40.0)], 6.0),
            road(3, vec![3, 6], &[(200.0, 40.0), (200.0, 200.0)], 6.0),
            road(4, vec![2, 7, 3], &[(200.0, 0.0), (230.0, 10.0), (200.0, 40.0)], 6.0),
            road(5, vec![2, 4], &[(200.0, 0.0), (500.0, 0.0)], 6.0),
        ];
        let (guided, _) = guidance_via(&roads, &[1, 2, 3, 6]);
        let arms: Vec<_> = guided.iter().flat_map(|j| &j.arms).collect();
        for arm in arms {
            match arm.fence {
                None => assert!(arm.path.len() > 2, "the way on is fenced: {arm:?}"),
                Some(spot) => assert!(spot.pos.x >= 200.0 + ARM_FENCE_M - 1e-6, "{spot:?}"),
            }
        }
    }

    /// A junction whose only other arm is narrow and turns away is left alone.
    #[test]
    fn an_arm_narrower_than_the_route_that_turns_away_is_left_alone() {
        let roads = [
            road(1, vec![1, 2], &[(0.0, 0.0), (200.0, 0.0)], 6.0),
            road(2, vec![2, 3], &[(200.0, 0.0), (200.0, 200.0)], 6.0),
            // It turns back past the route's own turn, so it never reads as the way on.
            road(3, vec![2, 4], &[(200.0, 0.0), (140.0, 90.0)], 3.0),
        ];
        assert!(guidance(&roads).is_empty());
    }
}
