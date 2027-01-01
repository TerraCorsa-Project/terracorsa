// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Rows of vertices along the edges of the route's carriageway where another road paves over them.
//!
//! The mesh is cut along the borders of the paving and along the centrelines. Where the paving of a
//! second road covers the edge of the route's carriageway (a slip road, a fork, a junction) there is
//! no border left there: the triangles run from the route's centreline straight to the far side of
//! the other road, and take its height across half of the route's lane. The car finds that as a bump
//! under the wheels of one side. A row of vertices along the edge keeps the route's cross-section.

use super::plan::{PlanWay, Shape, ShapeIndex};

/// Spacing of the samples along the edge (m).
const SAMPLE_M: f64 = 1.0;

/// How far past the edge the asphalt has to go on: with its border nearer than this, that border
/// is already an edge of the mesh, and a second line beside it would only cut slivers.
const INSIDE_M: f64 = 0.05;

/// How far from the band of another road the plan may still pave the ground between the two: the
/// corner of a mouth, a crumb of an island (m).
const FILL_M: f64 = 8.0;

/// Distance from `p` to the polyline of `way` (m).
fn distance_to(way: &PlanWay, p: [f64; 2]) -> f64 {
    let mut best = f64::INFINITY;
    for pair in way.points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let len2 = dx * dx + dz * dz;
        let t = if len2 > 1e-12 {
            (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (ex, ez) = (p[0] - a[0] - dx * t, p[1] - a[1] - dz * t);
        best = best.min((ex * ex + ez * ez).sqrt());
    }
    best
}

/// Bounding box `[x0, z0, x1, z1]` of what `way` can pave.
fn reach_of(way: &PlanWay) -> [f64; 4] {
    let half = way.paved_half(0).max(way.paved_half(1)) + FILL_M;
    way.points.iter().fold(
        [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY],
        |b, p| {
            [
                b[0].min(p[0] - half),
                b[1].min(p[1] - half),
                b[2].max(p[0] + half),
                b[3].max(p[1] + half),
            ]
        },
    )
}

/// The stretches of the edges of the route's carriageway that lie inside the asphalt of the plan
/// (`carriageway`), as polylines for the triangulation to cut the mesh along.
///
/// It is the outline of the plan that is asked and not the band of the other way: the corner of a
/// mouth and the crumb of an island are asphalt outside every band, and there the row was cut for
/// a few metres, just where the triangles had the farthest to run.
pub fn route_edge_rows(ways: &[PlanWay], carriageway: &[Shape]) -> Vec<Vec<[f64; 2]>> {
    let asphalt = ShapeIndex::new(carriageway);
    let boxes: Vec<[f64; 4]> = ways.iter().map(reach_of).collect();
    let mut rows = Vec::new();
    for (w, way) in ways.iter().enumerate() {
        if way.footpath || !way.on_route || way.points.len() < 2 {
            continue;
        }
        let own = boxes[w];
        let near: Vec<usize> = (0..ways.len())
            .filter(|&o| {
                let b = boxes[o];
                o != w
                    && !ways[o].footpath
                    && !ways[o].bridge
                    && ways[o].points.len() >= 2
                    && b[0] <= own[2]
                    && b[2] >= own[0]
                    && b[1] <= own[3]
                    && b[3] >= own[1]
            })
            .collect();
        if near.is_empty() {
            continue;
        }
        let n = way.points.len();
        // perp() of the direction of travel of each segment points to the right.
        let normals: Vec<[f64; 2]> = way
            .points
            .windows(2)
            .map(|s| {
                let (dx, dz) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
                let len = (dx * dx + dz * dz).sqrt().max(1e-9);
                [-dz / len, dx / len]
            })
            .collect();
        // The miter at each point, so the row turns the corner with the edge.
        let miters: Vec<[f64; 2]> = (0..n)
            .map(|i| {
                let a = normals[i.saturating_sub(1).min(n - 2)];
                let b = normals[i.min(n - 2)];
                let sum = [a[0] + b[0], a[1] + b[1]];
                let len = (sum[0] * sum[0] + sum[1] * sum[1]).sqrt();
                if len < 1e-6 {
                    return b;
                }
                let m = [sum[0] / len, sum[1] / len];
                let stretch = 1.0 / (m[0] * b[0] + m[1] * b[1]).max(0.5);
                [m[0] * stretch, m[1] * stretch]
            })
            .collect();
        for sign in [-1.0, 1.0] {
            let half = sign * way.carriageway_m * 0.5;
            let edge: Vec<[f64; 2]> = (0..n)
                .map(|i| {
                    [
                        way.points[i][0] + miters[i][0] * half,
                        way.points[i][1] + miters[i][1] * half,
                    ]
                })
                .collect();
            let mut run: Vec<[f64; 2]> = Vec::new();
            for (s, pair) in edge.windows(2).enumerate() {
                let (a, b) = (pair[0], pair[1]);
                let out = normals[s].map(|v| v * sign * INSIDE_M);
                let len = ((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])).sqrt();
                let pieces = (len / SAMPLE_M).ceil().max(1.0) as usize;
                let at = |f: f64| [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
                let covered = |p: [f64; 2]| {
                    near.iter().any(|&o| {
                        let way = &ways[o];
                        let reach = way.paved_half(0).max(way.paved_half(1)) + FILL_M;
                        distance_to(way, p) < reach
                    }) && asphalt.any_contains(carriageway, [p[0] + out[0], p[1] + out[1]])
                };
                // The last point still covered between a covered sample and one that is not: the
                // row runs up to the border, or the triangles jump the metre it leaves.
                let end = |mut inside: f64, mut outside: f64| {
                    for _ in 0..6 {
                        let middle = (inside + outside) * 0.5;
                        if covered(at(middle)) {
                            inside = middle;
                        } else {
                            outside = middle;
                        }
                    }
                    at(inside)
                };
                let mut before: Option<(f64, bool)> = None;
                for k in 0..=pieces {
                    let f = k as f64 / pieces as f64;
                    let p = at(f);
                    let here = covered(p);
                    match before {
                        Some((g, false)) if here => run.push(end(f, g)),
                        Some((g, true)) if !here => run.push(end(g, f)),
                        _ => {}
                    }
                    before = Some((f, here));
                    if here {
                        if run.last() != Some(&p) {
                            run.push(p);
                        }
                    } else {
                        run.dedup();
                        if run.len() >= 2 {
                            rows.push(std::mem::take(&mut run));
                        }
                        run.clear();
                    }
                }
            }
            if run.len() >= 2 {
                rows.push(run);
            }
        }
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::super::heights::HeightConfig;
    use super::super::mesh::MeshConfig;
    use super::super::output::core_tile_with_lines;
    use super::super::plan::{build_plan, PlanConfig, PlanPoint};
    use super::*;
    use crate::square::Squared;

    fn road(points: &[PlanPoint], heights: &[f64], on_route: bool) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: heights.to_vec(),
            footpath: false,
            kind: crate::types::HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route,
            carriageway_m: 5.5,
            shoulder_m: 0.75,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    #[test]
    fn a_road_of_its_own_needs_no_rows() {
        let ways = [
            road(&[[-50.0, 0.0], [50.0, 0.0]], &[10.0, 10.0], true),
            road(&[[-50.0, 30.0], [50.0, 30.0]], &[10.0, 10.0], false),
        ];
        assert!(build_plan(&ways, &PlanConfig::default()).seams.is_empty());
    }

    /// The mouth of a side street at a square corner: its rounded corners are asphalt beside the
    /// route outside the band of the street, and the row runs past them without a gap.
    #[test]
    fn the_row_runs_through_the_rounded_corners_of_a_mouth() {
        let ways = [
            road(&[[-50.0, 0.0], [0.0, 0.0], [50.0, 0.0]], &[10.0; 3], true),
            road(&[[0.0, 0.0], [0.0, 50.0]], &[10.0, 11.0], false),
        ];
        let rows = build_plan(&ways, &PlanConfig::default()).seams;
        assert_eq!(rows.len(), 1, "the row is cut: {rows:?}");
        let long = rows[0].iter().map(|p| p[0]).fold(0.0, f64::max);
        // Half the street is 2.75 m; the corner adds some metres more.
        assert!(long > 3.5 && long < 12.0, "the row ends at {long:.1}");
        assert!(rows[0].iter().all(|p| (p[1] - 2.75).abs() < 1e-6));
    }

    /// A slip road a metre higher whose carriageway covers the right edge of the route's: the lane
    /// of the route keeps its own crown right up to that edge.
    #[test]
    fn the_route_keeps_its_lane_beside_a_slip_road_that_covers_its_edge() {
        let ways = [
            road(&[[-60.0, 0.0], [60.0, 0.0]], &[10.0, 10.0], true),
            road(&[[-60.0, 5.3], [60.0, 5.3]], &[11.2, 11.2], false),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 10.0;
        let tile = core_tile_with_lines(
            &plan,
            &ways,
            &[],
            &ground,
            (0, 0),
            40.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
        );
        let height_at = |p: PlanPoint| -> f64 {
            for tri in &tile.mesh.triangles {
                let [a, b, c] = tri.map(|i| tile.mesh.vertices[i as usize]);
                let q = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]);
                if q.squared() < 1e-12 {
                    continue;
                }
                let u = ((b[1] - c[1]) * (p[0] - c[0]) + (c[0] - b[0]) * (p[1] - c[1])) / q;
                let v = ((c[1] - a[1]) * (p[0] - c[0]) + (a[0] - c[0]) * (p[1] - c[1])) / q;
                if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                    let [ha, hb, hc] = tri.map(|i| tile.heights[i as usize]);
                    return u * ha + v * hb + (1.0 - u - v) * hc;
                }
            }
            panic!("no triangle at {p:?}");
        };
        for k in 0..60 {
            let x = 5.0 + 0.5 * k as f64;
            let h = height_at([x, 2.0]);
            // The crown falls 2 % from the centreline.
            assert!((h - 9.96).abs() < 0.03, "lane at x={x}: {h:.3} m");
        }
    }
}
