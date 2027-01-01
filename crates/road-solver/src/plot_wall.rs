// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The low stone wall round a plot.
//!
//! A plot wall is about waist high everywhere along it. It is laid in short pieces whose footing
//! and coping both follow the ground, so on a slope it climbs as one line and not as a stair. Only
//! a wall that holds back earth is taller, and only as far as that earth. Where the ground along it
//! is a bank and not a slope there is no wall.
//!
//! Every piece is a box of [`PIECE_VERTICES`] vertices, which is what lets the same rule be applied
//! a second time when the ground under the scene is rebuilt ([`reseat_plot_wall`]).

use std::collections::BTreeMap;

use crate::mesh_gen::{subdivide_wall_run, MeshData, Vertex};
use crate::types::Point2;

/// Height a plot wall is built to over its own ground (m).
pub const PLOT_WALL_HEIGHT_M: f64 = 1.1;

/// Tallest a wall that holds nothing back ever stands over the ground on either side (m).
pub const PLOT_WALL_MAX_M: f64 = 1.6;

/// How far a wall that holds earth back stands over it (m).
const RETAINED_COPING_M: f64 = 0.15;

/// Depth of the footing under the ground (m).
pub const PLOT_WALL_SKIRT_M: f64 = 0.45;

/// Length of one flat piece (m).
const PIECE_M: f64 = 2.0;
/// Steepest ground (m/m) along the wall it is built on.
const STEEPEST: f64 = 0.5;

/// How far beyond each face the ground is looked at (m): what the wall holds back starts there.
const HELD_REACH_M: f64 = 0.4;

/// Vertices of one piece: two faces, the coping and both ends, four corners each.
pub const PIECE_VERTICES: usize = 20;

/// Level of the top of a wall standing among these grounds.
fn plot_wall_top(grounds: &[f64]) -> f64 {
    let lo = grounds.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = grounds.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mean = grounds.iter().sum::<f64>() / grounds.len().max(1) as f64;
    let held = hi + RETAINED_COPING_M;
    (mean + PLOT_WALL_HEIGHT_M).max(held).min((lo + PLOT_WALL_MAX_M).max(held))
}

/// One piece against its ground: the ground under its four corners (left a, left b, right b,
/// right a), the top at its two ends and whether the ground along it is too steep for a wall.
struct Seat {
    under: [f64; 4],
    top: [f64; 2],
    steep: bool,
}

/// Each end of a piece is read on its own corners and a step beyond each, so two pieces that
/// share an end agree on its height.
fn seat(corners: [Point2; 4], ground: &mut dyn FnMut(Point2) -> Option<f64>) -> Option<Seat> {
    let mut under = [0.0; 4];
    let mut around: [Vec<f64>; 2] = [Vec::with_capacity(4), Vec::with_capacity(4)];
    for (k, &p) in corners.iter().enumerate() {
        under[k] = ground(p)?;
        let end = usize::from(k == 1 || k == 2);
        around[end].push(under[k]);
        let out = (p - corners[3 - k]).normalized().scale(HELD_REACH_M);
        around[end].extend(ground(p + out));
    }
    let rise = 0.5 * ((under[1] + under[2]) - (under[0] + under[3]));
    let steep = rise.abs() > STEEPEST * corners[0].dist(corners[1]).max(0.25);
    let top = [plot_wall_top(&around[0]), plot_wall_top(&around[1])];
    Some(Seat { under, top, steep })
}

/// Appends the plot walls along `runs` to `mesh`.
pub fn emit_plot_wall_runs(
    mesh: &mut MeshData,
    runs: &[Vec<Point2>],
    half_thick: f64,
    tile_m: f32,
    ground_fn: &dyn Fn(f64, f64) -> f64,
) {
    let tile = f64::from(tile_m.max(0.5));
    let mut ground = |p: Point2| Some(ground_fn(p.x, p.z));
    for run in runs {
        if run.len() < 2 {
            continue;
        }
        let is_closed = run.len() >= 4 && run[0].dist(run[run.len() - 1]) < 1e-3;
        let raw = if is_closed { &run[..run.len() - 1] } else { run.as_slice() };
        if raw.len() < 2 {
            continue;
        }
        let pts = subdivide_wall_run(raw, is_closed, PIECE_M);
        let m = pts.len();
        let mut left = Vec::with_capacity(m);
        let mut right = Vec::with_capacity(m);
        for i in 0..m {
            let back = if is_closed || i > 0 {
                (pts[i] - pts[(i + m - 1) % m]).normalized()
            } else {
                (pts[1] - pts[0]).normalized()
            };
            let ahead = if is_closed || i + 1 < m {
                (pts[(i + 1) % m] - pts[i]).normalized()
            } else {
                back
            };
            let n_back = Point2::new(back.z, -back.x);
            let n_ahead = Point2::new(ahead.z, -ahead.x);
            let sum = n_back + n_ahead;
            let miter = if sum.norm() < 1e-4 { n_ahead } else { sum.normalized() };
            let reach = half_thick * (1.0 / miter.dot(n_ahead).max(0.5)).min(2.0);
            left.push(pts[i] + miter.scale(reach));
            right.push(pts[i] - miter.scale(reach));
        }

        let mut along = 0.0_f64;
        let mut datum = None;
        for i in 0..if is_closed { m } else { m - 1 } {
            let j = (i + 1) % m;
            let length = pts[i].dist(pts[j]);
            if length < 1e-4 {
                continue;
            }
            let corners = [left[i], left[j], right[j], right[i]];
            let Some(Seat { under, top: [top_a, top_b], steep }) = seat(corners, &mut ground) else {
                continue;
            };
            if steep {
                along += length;
                continue;
            }
            let foot = under.map(|g| g - PLOT_WALL_SKIRT_M);
            let base = *datum.get_or_insert(foot[0]);
            let v = |y: f64| ((y - base) / tile) as f32;
            let (u0, u1) = ((along / tile) as f32, ((along + length) / tile) as f32);
            let across = (half_thick * 2.0 / tile) as f32;
            along += length;

            let at = |p: Point2, y: f64, normal: [f32; 3], u: f32| Vertex {
                pos: [p.x as f32, y as f32, p.z as f32],
                normal,
                uv: [u, v(y)],
            };
            let dir = (pts[j] - pts[i]).normalized();
            let nl = [dir.z as f32, 0.0, -dir.x as f32];
            let nr = [-nl[0], 0.0, -nl[2]];
            let ahead = [dir.x as f32, 0.0, dir.z as f32];
            let behind = [-ahead[0], 0.0, -ahead[2]];
            let [lf_a, lf_b, rf_b, rf_a] = foot;
            let [la, lb, rb, ra] = corners;
            mesh.push_quad(
                at(la, lf_a, nl, u0),
                at(lb, lf_b, nl, u1),
                at(lb, top_b, nl, u1),
                at(la, top_a, nl, u0),
            );
            mesh.push_quad(
                at(rb, rf_b, nr, u0),
                at(ra, rf_a, nr, u1),
                at(ra, top_a, nr, u1),
                at(rb, top_b, nr, u0),
            );
            let up = [0.0, 1.0, 0.0];
            let coping = |p: Point2, top: f64, u: f32, w: f32| Vertex {
                pos: [p.x as f32, top as f32, p.z as f32],
                normal: up,
                uv: [u, w],
            };
            mesh.push_quad(
                coping(la, top_a, u0, 0.0),
                coping(lb, top_b, u1, 0.0),
                coping(rb, top_b, u1, across),
                coping(ra, top_a, u0, across),
            );
            mesh.push_quad(
                at(ra, rf_a, behind, 0.0),
                at(la, lf_a, behind, across),
                at(la, top_a, behind, across),
                at(ra, top_a, behind, 0.0),
            );
            mesh.push_quad(
                at(lb, lf_b, ahead, 0.0),
                at(rb, rf_b, ahead, across),
                at(rb, top_b, ahead, across),
                at(lb, top_b, ahead, 0.0),
            );
        }
    }
}

/// Stands a plot wall again on another ground, with the same rule that built it. Returns whether
/// any piece moved.
pub fn reseat_plot_wall(mesh: &mut MeshData, ground: &mut dyn FnMut(Point2) -> Option<f64>) -> bool {
    // Corners shared by two pieces are asked about once.
    let mut known: BTreeMap<(i64, i64), Option<f64>> = BTreeMap::new();
    let mut lookup = |p: Point2| {
        let key = ((p.x * 100.0).round() as i64, (p.z * 100.0).round() as i64);
        *known.entry(key).or_insert_with(|| ground(p))
    };
    let mut moved = false;
    for piece in mesh.vertices.as_chunks_mut::<PIECE_VERTICES>().0 {
        let at = |k: usize| Point2::new(f64::from(piece[k].pos[0]), f64::from(piece[k].pos[2]));
        // The coping is the third quad: left a, left b, right b, right a.
        let mut corners = [at(8), at(9), at(10), at(11)];
        // The quad may have been stored turned over, left a, right a, right b, left b: a piece
        // is longer than it is thick.
        if corners[0].dist(corners[1]) < corners[0].dist(corners[3]) {
            corners.swap(1, 3);
        }
        let Some(Seat { under, top, steep }) = seat(corners, &mut lookup) else {
            continue;
        };
        // Texture metres per metre of height, read off the first face.
        let rise = piece[3].pos[1] - piece[0].pos[1];
        let per_metre = if rise.abs() > 1e-3 {
            (piece[3].uv[1] - piece[0].uv[1]) / rise
        } else {
            0.0
        };
        let before = *piece;
        for (index, v) in piece.iter_mut().enumerate() {
            let p = Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]));
            let k = (0..4)
                .min_by(|&a, &b| corners[a].dist(p).total_cmp(&corners[b].dist(p)))
                .unwrap_or(0);
            // The coping (the third face) is all top; in the others a corner's top is the
            // higher of its two vertices. Over a bank the piece folds away under the ground.
            let upper = index / 4 == 2
                || before[index / 4 * 4..index / 4 * 4 + 4].iter().any(|o| {
                    o.pos[0] == v.pos[0] && o.pos[2] == v.pos[2] && o.pos[1] < v.pos[1]
                });
            let y = if !steep && upper {
                top[usize::from(k == 1 || k == 2)] as f32
            } else {
                (under[k] - PLOT_WALL_SKIRT_M) as f32
            };
            // The coping is mapped in plan, the upright faces in height.
            if v.normal[1] < 0.5 {
                v.uv[1] += (y - v.pos[1]) * per_metre;
            }
            v.pos[1] = y;
        }
        moved = true;
    }
    moved
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{MeshMaterial, SurfaceKind};

    fn wall(ground: &dyn Fn(f64, f64) -> f64) -> MeshData {
        let mut mesh = MeshData::new("1WALL_tapia_1", "stone", SurfaceKind::Wall, MeshMaterial::Stone, true);
        let run = vec![vec![Point2::new(0.0, 0.0), Point2::new(20.0, 0.0), Point2::new(40.0, 0.0)]];
        emit_plot_wall_runs(&mut mesh, &run, 0.175, 2.0, ground);
        mesh
    }

    /// Height of the coping over the ground, at both ends of every piece.
    fn heights(mesh: &MeshData, ground: &dyn Fn(f64, f64) -> f64) -> Vec<f64> {
        mesh.vertices
            .chunks(PIECE_VERTICES)
            .flat_map(|piece| {
                piece[8..12].iter().map(|v| {
                    f64::from(v.pos[1]) - ground(f64::from(v.pos[0]), f64::from(v.pos[2]))
                })
            })
            .collect()
    }

    /// Down a slope, up it and over a hollow, the wall stays waist high.
    #[test]
    fn a_wall_on_a_slope_stays_waist_high_all_along() {
        for slope in [-0.3, -0.1, 0.0, 0.15, 0.4] {
            let ground = move |x: f64, _: f64| 500.0 + slope * x - (x - 20.0).abs().min(5.0) * 0.2;
            for h in heights(&wall(&ground), &ground) {
                assert!((0.79..=1.41).contains(&h), "slope {slope}: {h:.3} m");
            }
        }
    }

    /// A bank across the wall's way: no stair of blocks up it.
    #[test]
    fn a_wall_is_not_stepped_up_a_bank() {
        let ground = |x: f64, _: f64| ((x - 20.0).clamp(0.0, 4.0)) * 1.5;
        let mesh = wall(&ground);
        assert!(
            mesh.vertices.chunks(PIECE_VERTICES).all(|piece| {
                let x = f64::from(piece[8].pos[0]);
                !(20.5..23.0).contains(&x)
            }),
            "pieces on the bank"
        );
        assert!(mesh.vertices.iter().any(|v| v.pos[0] > 30.0), "the wall goes on above");
    }

    /// Earth two metres higher on one side is held; the wall goes no higher than that.
    #[test]
    fn a_retaining_wall_is_only_as_tall_as_the_ground_it_holds() {
        let ground = |_: f64, z: f64| if z < -0.3 { 12.0 } else { 10.0 };
        let top = wall(&ground)
            .vertices
            .iter()
            .map(|v| f64::from(v.pos[1]))
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((12.0..=12.4).contains(&top), "{top}");
    }

    /// The same rule over a second ground leaves the same wall as building it there.
    #[test]
    fn reseating_is_building_on_the_new_ground() {
        let first = |_: f64, _: f64| 10.0;
        let second = |x: f64, _: f64| 8.0 + 0.2 * x;
        let mut moved = wall(&first);
        assert!(reseat_plot_wall(&mut moved, &mut |p| Some(second(p.x, p.z))));
        let built = wall(&second);
        for (a, b) in moved.vertices.iter().zip(&built.vertices) {
            assert!((a.pos[1] - b.pos[1]).abs() < 1e-3, "{:?} {:?}", a.pos, b.pos);
        }
    }
}
