// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The low stone wall between two pavings that run side by side at different heights.
//!
//! The strip of ground between a road and the service street or the car park below it is a bank.
//! From about knee height a bank is not all there is: the road has a low wall along its edge, or a
//! car that leaves it drops onto the other. The deep drops have their guardrail already and the
//! small ones are a kerb, so this is for what lies between the two.

use std::collections::BTreeMap;

use super::plan::{PlanPoint, PlanWay, ShapeIndex, SurfacePlan};
use super::street_levels::StreetLevels;
use crate::mesh_gen::{MeshData, Vertex};
use crate::paved_areas::PavedAreaPlan;
use crate::types::{MeshMaterial, SurfaceKind};

/// Drop (m) from which the wall stands, and the one from which it is the guardrail's.
const DROP_M: (f64, f64) = (0.35, 3.0);
/// How far below the road's edge the other paving may start (m).
const REACH_M: f64 = 6.0;
/// Between the edge of the paving and the wall (m).
const CLEAR_M: f64 = 0.35;
const THICK_M: f64 = 0.30;
/// Height over the road, and how far it goes into the ground (m).
const TOP_M: f64 = 0.50;
const BURY_M: f64 = 0.70;
/// Spacing of the samples along the edge (m), and the shortest wall worth building.
const STEP_M: f64 = 2.0;
const SHORTEST_M: f64 = 8.0;
/// Over this much at each end the wall comes down, to this share of its height over the road.
const END_M: f64 = 3.0;
const END_SHARE: f64 = 0.15;

/// A point of a wall: the middle of it, the way outwards and the height of the road beside it.
#[derive(Clone, Copy)]
struct Stand {
    p: PlanPoint,
    out: [f64; 2],
    y: f64,
}

/// The walls of the scene, one mesh per cell of `cell_size_m` they stand in.
pub fn walls_between_levels(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    paving: Option<&PavedAreaPlan>,
    cell_size_m: f64,
) -> Vec<((i32, i32), MeshData)> {
    let streets = StreetLevels::new(ways);
    let paved = [&plan.carriageway, &plan.shoulder, &plan.paving, &plan.deck]
        .map(|shapes| (ShapeIndex::new(shapes), shapes));
    let on_paving = |p: PlanPoint| paved.iter().any(|(index, s)| index.any_contains(s, p));
    let mut out: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
    // Whether the drop beyond `s` asks for a wall, and nothing is driven on where it would stand.
    let over_a_drop = |s: &Stand, below: f64| {
        let ahead = [-s.out[1], s.out[0]];
        (DROP_M.0..DROP_M.1).contains(&(s.y - below))
            && [-1.5, 0.0, 1.5]
                .iter()
                .all(|d| !on_paving([s.p[0] + ahead[0] * d, s.p[1] + ahead[1] * d]))
    };
    let mut raise = |stands: Vec<Stand>, wanted: &dyn Fn(&Stand) -> bool| {
        let mut run: Vec<Stand> = Vec::new();
        for stand in stands {
            if wanted(&stand) {
                run.push(stand);
            } else {
                build(&mut out, &std::mem::take(&mut run), cell_size_m);
            }
        }
        build(&mut out, &run, cell_size_m);
    };
    const MIDDLE_M: f64 = CLEAR_M + THICK_M * 0.5;
    for way in ways.iter().filter(|w| !w.footpath && !w.bridge && w.heights.len() == w.points.len())
    {
        for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
            let own_out = way.sidewalk_m[side] + MIDDLE_M;
            let stands =
                along(&way.points, &way.heights, sign, way.paved_half(side) + own_out);
            raise(stands, &|s| {
                let beside = streets.beside(s.p, REACH_M);
                // The street the edge belongs to is the nearest one here, or another road has the
                // ground and the edge is inside a junction.
                let own = beside
                    .first()
                    .is_some_and(|b| (b.out - own_out).abs() < 0.4 && (b.height - s.y).abs() < 0.4);
                let street = beside
                    .iter()
                    .skip(1)
                    .find(|b| (b.height - s.y).abs() > 0.4)
                    .map(|b| b.height);
                let slab = paving
                    .and_then(|slabs| slabs.surface_at(s.p[0], s.p[1], REACH_M * 0.5))
                    .map(|(y, _)| y);
                let below = street.into_iter().chain(slab).fold(f64::INFINITY, f64::min);
                own && over_a_drop(s, below)
            });
        }
    }
    // The same along the slabs that stand over a street.
    for (ring, heights) in paving.map(PavedAreaPlan::borders).unwrap_or_default() {
        raise(along(&ring, &heights, 1.0, MIDDLE_M), &|s| {
            let street = streets.beside(s.p, REACH_M).into_iter().next();
            street.is_some_and(|b| b.out > MIDDLE_M && over_a_drop(s, b.height))
        });
    }
    out.into_iter().collect()
}

/// The points `offset` metres to one side of a line (the right for a positive `sign`), every
/// [`STEP_M`] or less.
fn along(points: &[PlanPoint], heights: &[f64], sign: f64, offset: f64) -> Vec<Stand> {
    let mut stands: Vec<Stand> = Vec::new();
    for (i, s) in points.windows(2).enumerate() {
        let (dx, dz) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
        let len = dx.hypot(dz);
        if len < 1e-6 {
            continue;
        }
        let out = [-dz / len * sign, dx / len * sign];
        let n = (len / STEP_M).ceil() as usize;
        for k in 0..n {
            let t = (k as f64 + 0.5) / n as f64;
            stands.push(Stand {
                p: [s[0][0] + dx * t + out[0] * offset, s[0][1] + dz * t + out[1] * offset],
                out,
                y: heights[i] + (heights[i + 1] - heights[i]) * t,
            });
        }
    }
    stands
}

fn build(out: &mut BTreeMap<(i32, i32), MeshData>, run: &[Stand], cell_size_m: f64) {
    let length: f64 =
        run.windows(2).map(|w| (w[1].p[0] - w[0].p[0]).hypot(w[1].p[1] - w[0].p[1])).sum();
    if length < SHORTEST_M {
        return;
    }
    let cell = |v: f64| (v / cell_size_m).floor() as i32;
    let key = (cell(run[0].p[0]), cell(run[0].p[1]));
    let mesh = out.entry(key).or_insert_with(|| {
        MeshData::new(
            format!("1WALL_core_levels_{}_{}", key.0, key.1),
            "stone",
            SurfaceKind::Wall,
            MeshMaterial::Stone,
            true,
        )
    });
    let tile = f64::from(MeshMaterial::Stone.uv_tile_m()).max(0.5);
    // The four corners of the section: foot and top of the road's side, top and foot of the other.
    let section = |s: &Stand, at: f64| {
        let top = TOP_M * (at.min(length - at) / END_M).clamp(END_SHARE, 1.0);
        [(-0.5, -BURY_M), (-0.5, top), (0.5, top), (0.5, -BURY_M)].map(|(across, up)| {
            let d = across * THICK_M;
            [s.p[0] + s.out[0] * d, s.y + up, s.p[1] + s.out[1] * d]
        })
    };
    let mut face = |c: [[f64; 3]; 4], uv: [[f64; 2]; 4], away: [f64; 3]| {
        let base = mesh.vertices.len() as u32;
        mesh.vertices.extend((0..4).map(|k| Vertex {
            pos: c[k].map(|v| v as f32),
            normal: away.map(|v| v as f32),
            uv: uv[k].map(|v| (v / tile) as f32),
        }));
        let u: [f64; 3] = std::array::from_fn(|k| c[1][k] - c[0][k]);
        let w: [f64; 3] = std::array::from_fn(|k| c[2][k] - c[0][k]);
        let n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
        let turned = if n[0] * away[0] + n[1] * away[1] + n[2] * away[2] > 0.0 {
            [0, 1, 2, 0, 2, 3]
        } else {
            [0, 2, 1, 0, 3, 2]
        };
        mesh.indices.extend(turned.map(|i| base + i));
    };
    let mut s0 = 0.0;
    for pair in run.windows(2) {
        let step = (pair[1].p[0] - pair[0].p[0]).hypot(pair[1].p[1] - pair[0].p[1]);
        let (a, b) = (section(&pair[0], s0), section(&pair[1], s0 + step));
        let o = pair[0].out;
        let high = TOP_M + BURY_M;
        for (k, v, away) in [
            (0, [0.0, high], [-o[0], 0.0, -o[1]]),
            (1, [high, high + THICK_M], [0.0, 1.0, 0.0]),
            (2, [high, 0.0], [o[0], 0.0, o[1]]),
        ] {
            face(
                [a[k], a[k + 1], b[k + 1], b[k]],
                [[s0, v[0]], [s0, v[1]], [s0 + step, v[1]], [s0 + step, v[0]]],
                away,
            );
        }
        s0 += step;
    }
    // The two ends.
    for (s, back) in [(&run[0], 1.0), (&run[run.len() - 1], -1.0)] {
        let c = section(s, if back > 0.0 { 0.0 } else { length });
        let next = if back > 0.0 { &run[1] } else { &run[run.len() - 2] };
        let d = [s.p[0] - next.p[0], s.p[1] - next.p[1]];
        let l = d[0].hypot(d[1]).max(1e-9);
        let high = TOP_M + BURY_M;
        face(c, [[0.0, 0.0], [0.0, high], [THICK_M, high], [THICK_M, 0.0]], [d[0] / l, 0.0, d[1] / l]);
    }
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, PlanConfig};
    use super::*;
    use crate::types::HighwayKind;

    fn street(z: f64, y: f64) -> PlanWay {
        PlanWay {
            points: vec![[0.0, z], [80.0, z]],
            heights: vec![y; 2],
            footpath: false,
            kind: HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    fn walls(ways: &[PlanWay]) -> Vec<((i32, i32), MeshData)> {
        walls_between_levels(&build_plan(ways, &PlanConfig::default()), ways, None, 200.0)
    }

    /// A street a metre below another, three metres off: one wall, along the high one.
    #[test]
    fn the_high_street_has_a_low_wall_over_the_other() {
        let built = walls(&[street(0.0, 11.0), street(9.0, 10.0)]);
        assert_eq!(built.len(), 1);
        for v in &built[0].1.vertices {
            assert!(v.pos[2] > 3.3 && v.pos[2] < 3.8, "wall at z {}", v.pos[2]);
            assert!(v.pos[1] < 11.6, "wall up to {}", v.pos[1]);
        }
    }

    #[test]
    fn the_wall_comes_down_at_both_ends() {
        let built = walls(&[street(0.0, 11.0), street(9.0, 10.0)]);
        let top = |from: f32, to: f32| {
            built[0].1.vertices.iter().filter(|v| (from..to).contains(&v.pos[0]))
                .map(|v| v.pos[1])
                .fold(f32::MIN, f32::max)
        };
        assert!(top(-1.0, 1.5) < 11.2, "{}", top(-1.0, 1.5));
        assert!(top(78.5, 81.0) < 11.2, "{}", top(78.5, 81.0));
        assert!((top(30.0, 50.0) - 11.5).abs() < 1e-3);
    }

    #[test]
    fn level_streets_and_far_ones_have_none() {
        assert!(walls(&[street(0.0, 10.3), street(9.0, 10.0)]).is_empty());
        assert!(walls(&[street(0.0, 11.0), street(16.0, 10.0)]).is_empty());
    }
}
