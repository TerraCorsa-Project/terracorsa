// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The banks beside the mouth of a side track: they come down to the track.
//!
//! Each way holds the ground beside it at the cut slope from its own edge, and where a track
//! leaves the route the two cut planes meet in a point: the ground between and beside them stood
//! up in mounds and near vertical faces right where a driver looks into the mouth. Over the first
//! metres of a side track its banks are held low and ease back into the shape they had.

use crate::square::Squared;
use crate::surface::heights::paved_half_at;
use crate::surface::mesh::PlanMesh;
use crate::surface::plan::{PlanPoint, PlanWay, SurfaceClass};

/// Length of side track, from the edge of the route, whose banks are level with it (m).
pub const MOUTH_LEVEL_M: f64 = 5.0;
/// Length past which the banks are what they were (m).
pub const MOUTH_END_M: f64 = 8.0;
/// Level strip beside the paving of the track (m), and the gentle rise past it (m/m).
const SHELF_M: f64 = 1.0;
const RISE: f64 = 0.25;
/// Distance beside the track over which the hold is full, and past which there is none (m).
const SIDE_FULL_M: f64 = 6.0;
const SIDE_END_M: f64 = 10.0;

/// A stretch of side track near the route: its ends, their heights and their distance from the
/// edge of the route, and the half width of its paving.
struct Stretch {
    way: usize,
    a: PlanPoint,
    b: PlanPoint,
    y: [f64; 2],
    out: [f64; 2],
    half: f64,
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Distance from `p` to the segment `a`–`b` and how far along it the foot is (0..1).
fn foot(p: PlanPoint, a: PlanPoint, b: PlanPoint) -> (f64, f64) {
    let d = [b[0] - a[0], b[1] - a[1]];
    let len2 = d[0].squared() + d[1].squared();
    let t = if len2 > 1e-12 {
        (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    ((p[0] - a[0] - d[0] * t).hypot(p[1] - a[1] - d[1] * t), t)
}

/// How far `p` stands out from the paved edge of the route.
fn out_of_route(route: &[(PlanPoint, PlanPoint, f64)], p: PlanPoint) -> f64 {
    route
        .iter()
        .map(|&(a, b, half)| foot(p, a, b).0 - half)
        .fold(f64::INFINITY, f64::min)
}

/// The first metres of every side track that reaches the route.
fn stretches(ways: &[PlanWay]) -> Vec<Stretch> {
    let route: Vec<(PlanPoint, PlanPoint, f64)> = ways
        .iter()
        .filter(|w| w.on_route)
        .flat_map(|w| {
            let half = paved_half_at(w, 0.0).max(paved_half_at(w, -1.0));
            w.points.windows(2).map(move |s| (s[0], s[1], half))
        })
        .collect();
    let mut found = Vec::new();
    if route.is_empty() {
        return found;
    }
    for (index, way) in ways.iter().enumerate() {
        if way.on_route || way.footpath || way.bridge || way.heights.len() != way.points.len() {
            continue;
        }
        let half = paved_half_at(way, 0.0).max(paved_half_at(way, -1.0));
        let mut own = Vec::new();
        let mut reaches = false;
        for (i, s) in way.points.windows(2).enumerate() {
            let len = (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]);
            let pieces = ((len / 2.0).ceil() as usize).max(1);
            let at = |k: usize| {
                let t = k as f64 / pieces as f64;
                let p = [s[0][0] + (s[1][0] - s[0][0]) * t, s[0][1] + (s[1][1] - s[0][1]) * t];
                let y = way.heights[i] + (way.heights[i + 1] - way.heights[i]) * t;
                (p, y)
            };
            for k in 0..pieces {
                let ((a, ya), (b, yb)) = (at(k), at(k + 1));
                let out = [out_of_route(&route, a), out_of_route(&route, b)];
                reaches |= out[0].min(out[1]) <= 0.5;
                if out[0].min(out[1]) < MOUTH_END_M + SIDE_END_M {
                    own.push(Stretch { way: index, a, b, y: [ya, yb], out, half });
                }
            }
        }
        if reaches {
            found.append(&mut own);
        }
    }
    found
}

/// The height of a vertex of open ground or verge beside a mouth: `height`, brought down.
fn held(stretches: &[Stretch], p: PlanPoint, height: f64) -> f64 {
    let mut result = height;
    // Each track speaks through its nearest stretch alone: a stretch further back, reached by its
    // end, would carry the full hold past the length it is for.
    for track in stretches.chunk_by(|a, b| a.way == b.way) {
        let nearest = track
            .iter()
            .map(|s| (foot(p, s.a, s.b), s))
            .min_by(|a, b| (a.0).0.total_cmp(&(b.0).0));
        let Some(((distance, t), s)) = nearest else {
            continue;
        };
        let beside = distance - s.half;
        if beside >= SIDE_END_M {
            continue;
        }
        let along = s.out[0] + (s.out[1] - s.out[0]) * t;
        let weight = (1.0 - smoothstep((along - MOUTH_LEVEL_M) / (MOUTH_END_M - MOUTH_LEVEL_M)))
            * (1.0 - smoothstep((beside - SIDE_FULL_M) / (SIDE_END_M - SIDE_FULL_M)));
        let cap = s.y[0] + (s.y[1] - s.y[0]) * t + RISE * (beside - SHELF_M).max(0.0);
        if height > cap {
            result = result.min(height - (height - cap) * weight);
        }
    }
    result
}

/// Brings down the banks beside the mouths of the side tracks. Paved vertices are not touched.
pub fn lower_banks_at_mouths(mesh: &PlanMesh, ways: &[PlanWay], heights: &mut [f64]) {
    let stretches = stretches(ways);
    if stretches.is_empty() {
        return;
    }
    let mut free = vec![true; mesh.vertices.len()];
    for (tri, class) in mesh.triangles.iter().zip(&mesh.classes) {
        if !matches!(class, None | Some(SurfaceClass::Verge | SurfaceClass::Path)) {
            for &v in tri {
                free[v as usize] = false;
            }
        }
    }
    for (v, height) in heights.iter_mut().enumerate() {
        if free[v] {
            *height = held(&stretches, mesh.vertices[v], *height);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn way(points: Vec<PlanPoint>, on_route: bool) -> PlanWay {
        let n = points.len();
        PlanWay {
            points,
            heights: vec![100.0; n],
            footpath: false,
            kind: crate::types::HighwayKind::Track,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Dirt,
            on_route,
            carriageway_m: 4.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    #[test]
    fn the_bank_beside_a_mouth_comes_down_to_the_track_and_eases_back() {
        let ways = [
            way(vec![[-50.0, 0.0], [50.0, 0.0]], true),
            way(vec![[0.0, 0.0], [0.0, 40.0]], false),
        ];
        let s = stretches(&ways);
        // Half a metre beside the paving, three metres up the track: level with it.
        assert!((held(&s, [2.5, 5.0], 104.0) - 100.0).abs() < 1e-9);
        // Both sides.
        assert!((held(&s, [-2.5, 5.0], 104.0) - 100.0).abs() < 1e-9);
        // Halfway through the ease, half way back.
        let eased = held(&s, [2.5, 8.5], 104.0);
        assert!(eased > 101.0 && eased < 103.0, "{eased}");
        // Past the mouth, and far to the side, the bank is what it was.
        assert_eq!(held(&s, [2.5, 20.0], 104.0), 104.0);
        assert_eq!(held(&s, [20.0, 5.0], 104.0), 104.0);
        // Ground below the track is never raised.
        assert_eq!(held(&s, [2.5, 5.0], 97.0), 97.0);
    }

    #[test]
    fn a_track_that_does_not_reach_the_route_holds_nothing() {
        let ways = [
            way(vec![[-50.0, 0.0], [50.0, 0.0]], true),
            way(vec![[0.0, 6.0], [0.0, 40.0]], false),
        ];
        assert!(stretches(&ways).is_empty());
    }
}
