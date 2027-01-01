// SPDX-License-Identifier: AGPL-3.0-or-later

//! Where the good roads of an open world end.
//!
//! Three things happen around the edge of the full-quality band ([`crate::reach`]):
//!
//! * the paving of the core is cut square where each way leaves the band ([`end_cuts`]), so no
//!   rounded cap stands on the cheap ribbon that continues it;
//! * the ribbon leaves that end at its exact height and cross slope and eases into its own
//!   ground along the way it follows ([`transition_run`]), with the ground under it kept below
//!   ([`seat_ground_under`]);
//! * where the drivable ribbon ends, a barrier closes the whole road and its verges
//!   ([`band_walls`], [`build_band_wall`]).

use crate::graph::{RoadEdge, RoadGraph};
use crate::landscape::StubBarrier;
use crate::reach::{FullClip, Reach, CAP_FENCE_MARGIN_M};
use crate::ribbon_joint::{point_along, polyline_length, JointWeld};
use crate::surface::plan::PlanWay;
use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{MeshMaterial, Point2, Point3, SurfaceKind};

/// Metres of way, from the end of the paving, over which the ribbon goes to its own ground.
pub const RUN_MIN_M: f64 = 30.0;
/// The longest such run.
pub const RUN_MAX_M: f64 = 50.0;
/// Grade (m/m) the run is sized for: the further apart the two levels, the longer it is.
pub const RUN_GRADE: f64 = 0.06;

/// Where a way of the plan is cut by the edge of the band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndCut {
    /// The point of the cut, on the centre line.
    pub at: Point2,
    /// Direction of travel leaving the paving.
    pub out: Point2,
    /// Half of the paved width (m).
    pub half_m: f64,
}

/// The ends the band cuts in the ways of the plan, before they are cut.
pub fn end_cuts(ways: &[PlanWay], reach: &Reach) -> Vec<EndCut> {
    let mut out = Vec::new();
    if !reach.is_bounded() {
        return out;
    }
    for way in ways {
        if way.footpath || way.bridge || way.points.len() < 2 {
            continue;
        }
        let mut flat: Vec<Point2> = way.points.iter().map(|p| Point2::new(p[0], p[1])).collect();
        let keep = match reach.clip_to_full(&flat) {
            FullClip::FromStart(keep) => keep,
            FullClip::FromEnd(keep) => {
                flat.reverse();
                keep
            }
            FullClip::Whole | FullClip::None => continue,
        };
        if keep <= 1.0 || keep >= polyline_length(&flat) - 0.05 {
            continue;
        }
        let at = point_along(&flat, keep);
        let dir = at - point_along(&flat, (keep - 2.0).max(0.0));
        if dir.dot(dir) < 1e-6 {
            continue;
        }
        let side = way.sidewalk_m[0].max(way.sidewalk_m[1]) + way.parking_m[0].max(way.parking_m[1]);
        out.push(EndCut {
            at,
            out: dir.normalized(),
            half_m: way.carriageway_m * 0.5 + way.shoulder_m + side,
        });
    }
    out
}

fn drivable(edge: &RoadEdge) -> bool {
    edge.kind.is_drivable() && !edge.bridge && !edge.tunnel && edge.layer == 0
}

/// The line the ribbon follows from the point `start_m` along `points`, `want_m` metres of it:
/// the piece itself and, past its end, the drivable ways that go on straightest from there.
pub fn transition_run(
    graph: &RoadGraph,
    points: &[Point2],
    start_m: f64,
    want_m: f64,
) -> Vec<Point2> {
    if points.len() < 2 {
        return Vec::new();
    }
    let mut run = vec![point_along(points, start_m)];
    let mut walked = 0.0;
    for w in points.windows(2) {
        walked += w[0].dist(w[1]);
        if walked > start_m + 0.05 {
            run.push(w[1]);
        }
    }
    let mut used: Vec<usize> = Vec::new();
    for _ in 0..8 {
        if polyline_length(&run) >= want_m {
            break;
        }
        let n = run.len();
        if n < 2 {
            break;
        }
        let end = run[n - 1];
        let heading = (end - run[n - 2]).normalized();
        let mut best: Option<(f64, usize, Vec<Point2>)> = None;
        for edge in graph.edges.iter().filter(|e| drivable(e)) {
            if used.contains(&edge.idx) || edge.points.len() < 2 {
                continue;
            }
            for reversed in [false, true] {
                let mut pts = edge.points.clone();
                if reversed {
                    pts.reverse();
                }
                if pts[0].dist(end) > 0.3 {
                    continue;
                }
                let turn = (point_along(&pts, 4.0) - pts[0]).normalized().dot(heading);
                if turn > 0.3 && best.as_ref().is_none_or(|b| turn > b.0) {
                    best = Some((turn, edge.idx, pts));
                }
            }
        }
        let Some((_, idx, pts)) = best else { break };
        used.push(idx);
        run.extend(pts.into_iter().skip(1));
    }
    run
}

/// Spacing (m) at which the cap is looked for along a way.
const CAP_STEP_M: f64 = 2.0;

/// The barriers of an open world: across every drivable ribbon where it reaches the cap, and
/// where it runs into a deck or a bore the cheap band does not draw.
pub fn band_walls(
    graph: &RoadGraph,
    heights: &[Vec<Point3>],
    reach: &Reach,
) -> Vec<StubBarrier> {
    let mut out: Vec<StubBarrier> = Vec::new();
    if !reach.is_bounded() {
        return out;
    }
    let limit = reach.cap_m() - CAP_FENCE_MARGIN_M;
    let mut push = |edge: &RoadEdge, flat: &[Point2], along: f64, from: f64, to: f64| {
        let pos = point_along(flat, along);
        let dir = point_along(flat, to) - point_along(flat, from);
        if dir.dot(dir) < 1e-9 || out.iter().any(|b| b.pos.xz().dist(pos) < 3.0) {
            return;
        }
        let y = heights
            .get(edge.idx)
            .and_then(|pts| {
                pts.iter()
                    .min_by(|a, b| a.xz().dist(pos).total_cmp(&b.xz().dist(pos)))
            })
            .map_or(0.0, |p| p.y);
        out.push(StubBarrier {
            pos: Point3::new(pos.x, y, pos.z),
            outward: dir.normalized(),
            width_m: edge.width_m,
        });
    };
    // Nodes where a deck or a bore stands past the full band.
    let mut blind: Vec<u64> = Vec::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || !(edge.bridge || edge.tunnel || edge.layer != 0) {
            continue;
        }
        if matches!(reach.clip_to_full(&edge.points), FullClip::None) {
            blind.push(edge.from_node);
            blind.push(edge.to_node);
        }
    }
    blind.sort_unstable();
    blind.dedup();
    for edge in graph.edges.iter().filter(|e| drivable(e)) {
        let flat = &edge.points;
        if flat.len() < 2 {
            continue;
        }
        let total = polyline_length(flat);
        let steps = (total / CAP_STEP_M).ceil().max(1.0) as usize;
        let inside = |s: f64| reach.distance_m(point_along(flat, s)) <= limit;
        let mut was = inside(0.0);
        for k in 1..=steps {
            let s = total * k as f64 / steps as f64;
            let is = inside(s);
            if was != is {
                let prev = total * (k - 1) as f64 / steps as f64;
                if was {
                    push(edge, flat, prev, prev, s);
                } else {
                    push(edge, flat, s, s, prev);
                }
            }
            was = is;
        }
        let past_full = |s: f64| reach.distance_m(point_along(flat, s)) > reach.full_m();
        let back = 3.0_f64.min(total);
        if blind.binary_search(&edge.to_node).is_ok() && past_full(total) && inside(total) {
            push(edge, flat, total - back.min(1.0), total - back, total);
        }
        if blind.binary_search(&edge.from_node).is_ok() && past_full(0.0) && inside(0.0) {
            push(edge, flat, back.min(1.0), back, 0.0);
        }
    }
    out
}

/// Verge (m) the barrier closes on each side of the carriageway.
const WALL_VERGE_M: f64 = 2.5;
/// Height (m) of the barrier: a car cannot clear it and it is seen from far.
pub const WALL_HEIGHT_M: f64 = 1.5;

/// The barrier that closes the end of a road: a block of concrete-barrier section, wide at the
/// foot, painted in red and white, across the carriageway and both verges. It collides.
pub fn build_band_wall(name: &str, barrier: &StubBarrier) -> MeshData {
    let mut mesh = MeshData::new(
        name,
        "barrier_boards",
        SurfaceKind::Wall,
        MeshMaterial::Kerb,
        true,
    );
    let forward = barrier.outward.normalized();
    let right = forward.perp();
    let half = f64::from(barrier.width_m) * 0.5 + WALL_VERGE_M;
    let c = barrier.pos;
    // Profile across the block, from the foot of one face to the foot of the other.
    let profile: [(f64, f64); 6] = [
        (-0.35, 0.0),
        (-0.35, 0.25),
        (-0.12, WALL_HEIGHT_M),
        (0.12, WALL_HEIGHT_M),
        (0.35, 0.25),
        (0.35, 0.0),
    ];
    let pieces = (2.0 * half).ceil().max(1.0) as usize;
    let at = |side: f64, p: (f64, f64)| -> [f32; 3] {
        [
            (c.x + right.x * side + forward.x * p.0) as f32,
            (c.y + p.1) as f32,
            (c.z + right.z * side + forward.z * p.0) as f32,
        ]
    };
    let mut quad = |corners: [[f32; 3]; 4], out: [f64; 3]| {
        let e = |a: [f32; 3], b: [f32; 3]| [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let (u, v) = (e(corners[0], corners[1]), e(corners[0], corners[3]));
        let cross = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let len = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2])
            .sqrt()
            .max(1e-9);
        let mut n = [cross[0] / len, cross[1] / len, cross[2] / len];
        let faces_out = f64::from(n[0]) * out[0] + f64::from(n[1]) * out[1] + f64::from(n[2]) * out[2];
        let mut order = [0usize, 1, 2, 0, 2, 3];
        if faces_out < 0.0 {
            n = [-n[0], -n[1], -n[2]];
            order = [0, 2, 1, 0, 3, 2];
        }
        let base = mesh.vertices.len() as u32;
        let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        for (pos, uv) in corners.into_iter().zip(uv) {
            mesh.vertices.push(Vertex { pos, normal: n, uv });
        }
        mesh.indices.extend(order.map(|i| base + i as u32));
    };
    for k in 0..pieces {
        let a = -half + 2.0 * half * k as f64 / pieces as f64;
        let b = -half + 2.0 * half * (k + 1) as f64 / pieces as f64;
        for w in profile.windows(2) {
            let mid_x = 0.5 * (w[0].0 + w[1].0);
            let top = (w[0].1 - w[1].1).abs() < 1e-9;
            let out = if top {
                [0.0, 1.0, 0.0]
            } else {
                [forward.x * mid_x.signum(), 0.0, forward.z * mid_x.signum()]
            };
            quad([at(a, w[0]), at(b, w[0]), at(b, w[1]), at(a, w[1])], out);
        }
    }
    for (side, sign) in [(-half, -1.0), (half, 1.0)] {
        let out = [right.x * sign, 0.0, right.z * sign];
        quad(
            [at(side, profile[0]), at(side, profile[5]), at(side, profile[4]), at(side, profile[1])],
            out,
        );
        quad(
            [at(side, profile[1]), at(side, profile[4]), at(side, profile[3]), at(side, profile[2])],
            out,
        );
    }
    mesh
}

/// How far (m) past the edge of the ribbon the ground is held down, and the climb it may take
/// there.
const SEAT_FLAT_M: f64 = 1.5;
const SEAT_REACH_M: f64 = 6.0;
const SEAT_CLIMB: f64 = 0.7;
/// Depth (m) under the ribbon at which the ground is left.
const SEAT_SINK_M: f64 = 0.06;

/// Lowers the ground of `mesh` that stands over the ribbon in the first metres after each joint,
/// where the ribbon is still on the level of the paving and not on its own ground. Returns the
/// vertices moved.
pub fn seat_ground_under(mesh: &mut MeshData, welds: &[JointWeld]) -> usize {
    if !mesh.name.contains("GRASS") || welds.is_empty() {
        return 0;
    }
    let mut moved = 0;
    for v in &mut mesh.vertices {
        let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
        for weld in welds {
            let Some((along, across)) = weld.run_local(x, z) else {
                continue;
            };
            let past = across.abs() - weld.half_m() - SEAT_FLAT_M;
            if along < 0.4 || along > weld.blend_m() || past > SEAT_REACH_M {
                continue;
            }
            let y = f64::from(v.pos[1]);
            let edge = across.clamp(-weld.half_m(), weld.half_m());
            // The ribbon lies on this ground blended with the paving's level: ground that
            // stands over the blend is brought under it.
            let ribbon = weld.blended(along, edge, y).min(y);
            let ceiling = ribbon - SEAT_SINK_M + SEAT_CLIMB * past.max(0.0);
            if y > ceiling {
                v.pos[1] = ceiling as f32;
                moved += 1;
            }
        }
    }
    moved
}


#[cfg(test)]
mod tests {
    use super::*;

    fn paving(x: f64, z: f64) -> Option<f64> {
        // A road climbing 4 % that ends at x = 0.
        (x <= 0.0 && z.abs() <= 3.5).then_some(10.0 + 0.04 * x)
    }

    #[test]
    fn the_ribbon_leaves_the_paving_level_with_it_and_eases_to_its_ground() {
        // Its own ground stands 2 m over the end of the paving.
        let ground = |_: f64, _: f64| Some(12.0);
        let weld = JointWeld::find(
            Point2::new(0.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &paving,
            &ground,
        )
        .unwrap()
        // The way bends away: the run follows it.
        .with_run(
            &[Point2::new(0.0, 0.0), Point2::new(20.0, 0.0), Point2::new(40.0, 20.0)],
            40.0,
        );
        assert!((weld.apply(0.0, 0.0, 12.0) - 10.0).abs() < 0.01);
        let mut last = weld.apply(0.0, 0.0, 12.0);
        for i in 1..=40 {
            let x = f64::from(i) * 0.5;
            let y = weld.apply(x, 0.0, 12.0);
            assert!((y - last).abs() < 0.06, "step at {x}: {last} {y}");
            last = y;
        }
        // Far along the bend it is on its own ground.
        assert!((weld.apply(40.0, 20.0, 12.0) - 12.0).abs() < 0.01);
    }

    #[test]
    fn the_wall_spans_the_road_and_its_verges() {
        let wall = build_band_wall(
            "1WALL_barrier_0",
            &StubBarrier {
                pos: Point3::new(0.0, 5.0, 0.0),
                outward: Point2::new(1.0, 0.0),
                width_m: 6.0,
            },
        );
        let zs: Vec<f32> = wall.vertices.iter().map(|v| v.pos[2]).collect();
        assert!(zs.iter().any(|&z| z <= -5.4) && zs.iter().any(|&z| z >= 5.4));
        assert!(wall.vertices.iter().any(|v| v.pos[1] >= 6.4));
        assert!(wall.is_physics);
    }
}
