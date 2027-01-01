// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Rock where the real road has rock: which faces of a cutting are bare stone, how their skin is
//! displaced and how the texture is laid on them.
//!
//! A mountain road spends most of its length in a cutting: the uphill side is a near vertical face
//! of two to ten metres of limestone or sandstone, and the photo taken from above smears a few
//! pixels over metres of height when it is stretched down that face. This module answers the three
//! questions the mesh needs to answer to paint it as stone instead:
//!
//! - **is this face rock?** a cut deeper than [`ROCK_MIN_CUT_M`] with a talud steeper than
//!   [`ROCK_FACE_MAX_NY`] is a rock face; a shallower outcrop is rock only where the map says the
//!   ground is bare stone ([`RockZones`]), and never in a town and never on a fill;
//! - **how is it shaded?** the texture is laid with vertical UVs ([`rock_uv`]), so the strata of
//!   the tile run level along the face whatever way the road turns and nothing is stretched;
//! - **what relief does it have?** [`subdivided_skin`] splits a face triangle into pieces small
//!   enough to carry a ledge and pushes each corner out along the normal by 5 to 40 cm
//!   ([`relief_offset_m`]), so the smooth physical talud is read as a cut of horizontal beds. The
//!   skin is decoration: it is drawn without a collision surface and the car never touches it.

use crate::square::Squared;
use crate::types::Point2;

/// Shallowest cut that is a rock face (m). Below this the earth of the talud holds: a metre of
/// ground grows over in the same season, and the metre and a half of a bank is where a talud of
/// earth stops standing at 42° and slumps. The measured rise beside the paved edge of a mountain
/// road is 1.6 m at p95, so this is the bar that catches the cuttings the driver actually sees.
pub const ROCK_MIN_CUT_M: f64 = 1.0;

/// How far past the paved edge the face of a cutting is looked for (m).
///
/// The face of a cutting runs as far as the ground beside the road is held at the cut slope (see
/// [`crate::surface::heights::SIDE_CUT_REACH_M`]), so a deep cutting is stone over its whole
/// height. A shorter reach left the same 1:1 face grass over its upper half: a seam of material
/// across every deep cutting, a few metres above the road.
pub const ROCK_FACE_REACH_M: f64 = crate::surface::heights::SIDE_CUT_REACH_M;

/// Steepest a soil talud stands: the `|n.y|` of the normal of a face steeper than this (about 42°)
/// is stone. Gentler banks are earth.
pub const ROCK_FACE_MAX_NY: f32 = 0.74;

/// Shallowest outcrop on mapped bare rock (m).
pub const OUTCROP_MIN_CUT_M: f64 = 0.35;

/// Flattest slope of a mapped outcrop, as `|n.y|` of its normal (about 30°). Rock of the map
/// hangs on slopes that no talud of earth would hold, but the flat top of a quarry floor is
/// ground, not face.
pub const OUTCROP_MAX_NY: f32 = 0.86;

/// Steepest a hillside of earth stands before it is rock (m/m, 1.0 = 45°), on ground the map
/// calls bare stone.
pub const OUTCROP_MIN_SLOPE: f64 = 1.0;

/// Thinnest the visual skin stands off the physical face (m).
pub const RELIEF_MIN_M: f64 = 0.05;

/// Thickest ledge the skin shows off the physical face (m).
pub const RELIEF_MAX_M: f64 = 0.40;

/// How far under the face the skin goes where the stone ends.
pub const SKIN_SINK_M: f64 = 0.03;

/// Thickness of one sedimentary bed (m): the height a ledge repeats at.
const BED_M: f64 = 0.62;

/// Spacing of the vertical joints that cut the beds (m).
const JOINT_M: f64 = 1.7;

/// Polygons where the map says the ground is bare rock (`natural=bare_rock`, `natural=cliff`,
/// `natural=scree`, `landuse=quarry`).
///
/// Each ring is kept with its own bounding box so a query walks a few rings instead of the whole
/// map: a stage crosses a couple of dozen outcrops at most.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RockZones {
    rings: Vec<RockZone>,
}

#[derive(Debug, Clone, PartialEq)]
struct RockZone {
    bounds: [f64; 4],
    ring: Vec<Point2>,
}

impl RockZones {
    /// Builds the mask of the mapped outcrops, dropping the rings that cannot hold a point.
    pub fn new(rings: impl IntoIterator<Item = Vec<Point2>>) -> Self {
        let mut zones = Vec::new();
        for ring in rings {
            if ring.len() < 3 {
                continue;
            }
            let mut bounds = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
            for p in &ring {
                bounds[0] = bounds[0].min(p.x);
                bounds[1] = bounds[1].min(p.z);
                bounds[2] = bounds[2].max(p.x);
                bounds[3] = bounds[3].max(p.z);
            }
            if !bounds.iter().all(|v| v.is_finite()) {
                continue;
            }
            zones.push(RockZone { bounds, ring });
        }
        Self { rings: zones }
    }

    /// Number of mapped outcrops.
    pub fn len(&self) -> usize {
        self.rings.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rings.is_empty()
    }

    /// Whether `(x, z)` falls inside a mapped outcrop.
    pub fn contains(&self, x: f64, z: f64) -> bool {
        self.rings.iter().any(|zone| {
            let b = zone.bounds;
            x >= b[0] && x <= b[2] && z >= b[1] && z <= b[3] && ring_contains(&zone.ring, x, z)
        })
    }
}

/// Even-odd test of a point against a closed ring.
fn ring_contains(ring: &[Point2], x: f64, z: f64) -> bool {
    let mut inside = false;
    let n = ring.len();
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (ring[i], ring[j]);
        if (a.z > z) != (b.z > z) {
            let t = (z - a.z) / (b.z - a.z);
            if x < a.x + (b.x - a.x) * t {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Whether the ground at a face is rock.
///
/// `cut_m` is how far the ground of the face stands over the road beside it, which is the height
/// of the cutting (negative on an embankment), `up_ny` the vertical component of the face normal,
/// `natural_slope` how steep the terrain itself is there (m/m), `mapped` whether the map calls the
/// ground bare rock and `urban` whether the nearest road is a street. Embankments are earth, a
/// town has no such face beside its streets, and a talud of earth that stands at 35° is still
/// earth.
///
/// The height is measured against the road and not against the terrain behind the face: the
/// elevation grid is a coarse raster that knows nothing of the two metres the excavator took out
/// of the hillside, and a cutting of four metres would read as a bank of one.
pub fn is_rock_face(cut_m: f64, up_ny: f32, natural_slope: f64, mapped: bool, urban: bool) -> bool {
    if urban || !cut_m.is_finite() || !up_ny.is_finite() || !natural_slope.is_finite() {
        return false;
    }
    let face = cut_m >= ROCK_MIN_CUT_M && up_ny <= ROCK_FACE_MAX_NY;
    let outcrop = mapped
        && up_ny <= OUTCROP_MAX_NY
        && (cut_m >= OUTCROP_MIN_CUT_M || natural_slope >= OUTCROP_MIN_SLOPE);
    face || outcrop
}

/// Fraction in `[0, 1)` of a position and a seed, quantized to the millimetre so two runs of the
/// generation draw the same rock.
fn fraction(x: f64, y: f64, z: f64, seed: u64) -> f64 {
    let xq = (x * 1024.0).round() as i64 as u64;
    let yq = (y * 1024.0).round() as i64 as u64;
    let zq = (z * 1024.0).round() as i64 as u64;
    let mut h = xq
        ^ (yq << 21)
        ^ (yq >> 43)
        ^ (zq << 42)
        ^ seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    h ^= h >> 33;
    h = h.wrapping_mul(0xff51_afd7_ed55_8ccd);
    h ^= h >> 33;
    h = h.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
    h ^= h >> 33;
    (h & 0xFFFF_FFFF) as f64 / 4_294_967_296.0
}

/// Smooth value noise in `[0, 1)` over a three dimensional lattice of `step` metres.
pub(crate) fn noise(p: [f64; 3], step: f64, seed: u64) -> f64 {
    let g = [p[0] / step, p[1] / step, p[2] / step];
    let cell = [g[0].floor(), g[1].floor(), g[2].floor()];
    let f = [g[0] - cell[0], g[1] - cell[1], g[2] - cell[2]];
    let fade = |t: f64| t * t * (3.0 - 2.0 * t);
    let (fx, fy, fz) = (fade(f[0]), fade(f[1]), fade(f[2]));
    let at = |dx: f64, dy: f64, dz: f64| {
        fraction(
            (cell[0] + dx) * step,
            (cell[1] + dy) * step,
            (cell[2] + dz) * step,
            seed,
        )
    };
    let mut value = 0.0;
    for dz in 0..2 {
        for dy in 0..2 {
            for dx in 0..2 {
                let w = (if dx == 0 { 1.0 - fx } else { fx })
                    * (if dy == 0 { 1.0 - fy } else { fy })
                    * (if dz == 0 { 1.0 - fz } else { fz });
                value += w * at(dx as f64, dy as f64, dz as f64);
            }
        }
    }
    value
}

/// How far the visual skin of the rock face stands off the physical face at `p`, along the face
/// normal `n`, in metres.
///
/// The relief is the one of a cut through horizontal beds: every [`BED_M`] the rock steps out at
/// the foot of the bed and wears back towards its top, a joint every [`JOINT_M`] along the face
/// cuts into it, and coarse noise breaks the regularity of both. It is a function of the position
/// alone, so two triangles of the mesh that share a vertex push it to the same place and the skin
/// stays watertight.
pub fn relief_offset_m(p: [f64; 3], n: [f32; 3]) -> f64 {
    // Height within the bed: 0 at its foot, 1 at its top. The ledge protrudes at the foot.
    let bed = p[1] / BED_M;
    let t = bed - bed.floor();
    let foot = 1.0 - (t / 0.22).clamp(0.0, 1.0);
    let weathered = t * 0.35;
    // Joints, measured along the face: a groove of a few centimetres.
    let strike = strike_of(n);
    let along = p[0] * strike[0] + p[2] * strike[1];
    let joint = along / JOINT_M;
    let joint = joint - joint.floor();
    let groove = 1.0 - (joint.min(1.0 - joint) / 0.10).clamp(0.0, 1.0);
    let lumps = noise(p, 1.35, 0x5c17_2f43) - 0.5;
    let offset = RELIEF_MIN_M
        + (RELIEF_MAX_M - RELIEF_MIN_M) * (0.58 * foot - 0.22 * weathered - 0.20 * groove)
        + 0.16 * lumps;
    offset.clamp(RELIEF_MIN_M, RELIEF_MAX_M)
}

/// Direction, in plan, along which the strata of a face run: the horizontal axis of the face,
/// which is the perpendicular of the horizontal part of its normal.
fn strike_of(n: [f32; 3]) -> [f64; 2] {
    let h = [f64::from(n[0]), f64::from(n[2])];
    let len = (h[0] * h[0] + h[1] * h[1]).sqrt();
    if len < 1e-6 {
        return [1.0, 0.0];
    }
    [-h[1] / len, h[0] / len]
}

/// Whether a face with normal `n` is mapped along z (it looks mostly towards x) or along x.
pub fn mapped_along_z(n: [f32; 3]) -> bool {
    n[0].abs() > n[2].abs()
}

/// UVs of a point of a rock face, in tiles of the rock material.
///
/// The face is projected from the side, along one of the two world axes: one choice per triangle
/// ([`mapped_along_z`] of its own normal). `u` is the world coordinate and `v` runs down with the
/// height, so beds stay level, neighbouring faces continue one another and a face turned 45° is
/// squeezed by 1.4 at the very worst. A direction that turns from vertex to vertex must not be
/// used here: multiplied by coordinates of hundreds of metres it winds the picture into swirls.
pub fn rock_uv(p: [f64; 3], along_z: bool, tile_m: f64) -> [f32; 2] {
    let tile = tile_m.max(0.5);
    let along = if along_z { p[2] } else { p[0] };
    [(along / tile) as f32, (-p[1] / tile) as f32]
}

/// The pieces a rock face triangle is drawn with: the face split into `k` × `k` pieces, every
/// corner pushed out along the normal shared with its neighbours by [`relief_offset_m`].
///
/// `n` and `weight` are those of the three corners of the face. Where a corner weighs nothing the
/// stone ends, and the skin goes [`SKIN_SINK_M`] under the face there, so it joins the bank with
/// no lip; along an edge both faces that share it get the same values, so there is no crack.
///
/// `k` follows the longest side of the triangle, so a piece of the face is about [`PIECE_M`]
/// across: a ledge of 5 to 40 cm needs vertices closer than a metre or it is not there.
pub fn subdivided_skin(
    p: [[f64; 3]; 3],
    n: [[f64; 3]; 3],
    weight: [f64; 3],
) -> Vec<[[f64; 3]; 3]> {
    const PIECE_M: f64 = 0.55;
    const MAX_SPLIT: usize = 4;
    let longest = (0..3)
        .map(|i| distance(p[i], p[(i + 1) % 3]))
        .fold(0.0_f64, f64::max);
    let k = ((longest / PIECE_M).ceil() as usize).clamp(1, MAX_SPLIT);
    // Barycentric grid: row `i` runs from `p0`–`p1` towards `p0`–`p2`, and holds `k + 1 - i`
    // points. Growing along one edge and then along the other keeps the winding of the face the
    // pieces come from.
    let at = |i: usize, j: usize| -> [f64; 3] {
        let a = i as f64 / k as f64;
        let b = if k == i {
            0.0
        } else {
            j as f64 / (k - i) as f64
        };
        let w = [(1.0 - a) * (1.0 - b), a * (1.0 - b), b];
        let mix = |v: [f64; 3]| w[0] * v[0] + w[1] * v[1] + w[2] * v[2];
        let q = [0, 1, 2].map(|c| mix([p[0][c], p[1][c], p[2][c]]));
        let dir = [0, 1, 2].map(|c| mix([n[0][c], n[1][c], n[2][c]]));
        let len = (dir[0].squared() + dir[1].squared() + dir[2].squared()).sqrt().max(1e-9);
        let dir = dir.map(|c| c / len);
        // The middle of a face stands out even when its three corners are on the border.
        let proud = mix(weight).max((27.0 * w[0] * w[1] * w[2]).min(1.0));
        let relief = relief_offset_m(q, dir.map(|c| c as f32));
        let d = -SKIN_SINK_M + (relief + SKIN_SINK_M) * proud;
        [0, 1, 2].map(|c| q[c] + dir[c] * d)
    };
    let mut out = Vec::with_capacity(k * k);
    for i in 0..k {
        for j in 0..(k - i) {
            out.push([at(i, j), at(i + 1, j), at(i, j + 1)]);
            if j + 1 < k - i {
                out.push([at(i, j + 1), at(i + 1, j), at(i + 1, j + 1)]);
            }
        }
    }
    out
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((b[0] - a[0]).squared() + (b[1] - a[1]).squared() + (b[2] - a[2]).squared()).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_steep_deep_cut_is_rock_and_a_gentle_one_is_earth() {
        // A three metre cut with the talud of a wall: rock.
        assert!(is_rock_face(3.0, 0.60, 0.2, false, false));
        // A shallow cut of earth: no.
        assert!(!is_rock_face(0.8, 0.60, 0.2, false, false));
        // A gentle talud of three metres: earth that holds.
        assert!(!is_rock_face(3.0, 0.90, 0.2, false, false));
    }

    #[test]
    fn a_fill_is_never_rock() {
        assert!(!is_rock_face(-4.0, 0.50, 0.9, true, false));
        assert!(!is_rock_face(0.0, 0.50, 0.9, true, false));
    }

    #[test]
    fn a_town_keeps_its_earth() {
        assert!(!is_rock_face(4.0, 0.55, 1.2, true, true));
    }

    #[test]
    fn mapped_bare_rock_is_a_face_on_slopes_earth_would_hold() {
        // A mapped outcrop: half a metre at 40° is enough.
        assert!(is_rock_face(0.6, 0.78, 0.4, true, false));
        // The same outcrop over flat ground is not a face.
        assert!(!is_rock_face(0.6, 0.95, 0.4, true, false));
        // Nor without the map: that same half metre is earth.
        assert!(!is_rock_face(0.6, 0.78, 0.4, false, false));
        // A slope of bare rock with no cut at all: the terrain itself climbs past 45°.
        assert!(is_rock_face(0.0, 0.60, 1.4, true, false));
        assert!(!is_rock_face(0.0, 0.60, 0.4, true, false));
    }

    #[test]
    fn the_relief_of_the_skin_stays_between_five_and_forty_centimetres() {
        for i in 0..64 {
            let p = [i as f64 * 0.7, (i as f64 * 0.13).sin() * 6.0, i as f64 * 1.1];
            let d = relief_offset_m(p, [0.7, 0.7, 0.0]);
            assert!(
                (RELIEF_MIN_M..=RELIEF_MAX_M).contains(&d),
                "relieve de {d:.3} m en {p:?}"
            );
        }
    }

    #[test]
    fn the_relief_changes_with_height_so_the_face_shows_beds() {
        let at = |y: f64| relief_offset_m([12.0, y, -8.0], [0.8, 0.6, 0.0]);
        let samples: Vec<f64> = (0..40).map(|i| at(i as f64 * 0.08)).collect();
        let low = samples.iter().cloned().fold(f64::MAX, f64::min);
        let high = samples.iter().cloned().fold(0.0_f64, f64::max);
        assert!(
            high - low > 0.10,
            "las capas tienen que verse: de {low:.3} a {high:.3} m"
        );
    }

    #[test]
    fn the_skin_of_a_face_is_pushed_out_and_keeps_every_piece_inside_the_triangle() {
        let p = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 3.0, 0.0]];
        let n = [[0.0, 0.0, 1.0]; 3];
        let pieces = subdivided_skin(p, n, [1.0; 3]);
        assert!(pieces.len() >= 4, "medio metro de trozo: {}", pieces.len());
        for piece in &pieces {
            for q in piece {
                assert!(
                    (RELIEF_MIN_M..=RELIEF_MAX_M).contains(&q[2]),
                    "un vértice del pellejo queda a {:.3} m de la cara",
                    q[2]
                );
                assert!((0.0..=4.0).contains(&q[0]) && (0.0..=3.0).contains(&q[1]));
            }
        }
    }

    #[test]
    fn two_faces_sharing_an_edge_split_it_in_the_same_points() {
        // Two triangles sharing the edge (0,0,0)-(4,0,0): the points of that edge come out the
        // same in both, and the skin has no crack.
        let n = [[0.0, 0.0, 1.0]; 3];
        let w = [1.0, 0.0, 1.0];
        let a = subdivided_skin([[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 3.0, 0.0]], n, w);
        let b =
            subdivided_skin([[4.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, -3.0, 0.0]], n, [0.0, 1.0, 1.0]);
        let edge = |pieces: &[[[f64; 3]; 3]]| -> Vec<[i64; 3]> {
            let mut out: Vec<[i64; 3]> = pieces
                .iter()
                .flatten()
                .filter(|q| q[1].abs() < 1e-9)
                .map(|q| {
                    [
                        (q[0] * 1024.0).round() as i64,
                        (q[1] * 1024.0).round() as i64,
                        (q[2] * 1024.0).round() as i64,
                    ]
                })
                .collect();
            out.sort_unstable();
            out.dedup();
            out
        };
        assert_eq!(edge(&a), edge(&b));
    }

    #[test]
    fn the_skin_lies_down_where_the_stone_ends() {
        let p = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 3.0, 0.0]];
        let pieces = subdivided_skin(p, [[0.0, 0.0, 1.0]; 3], [0.0; 3]);
        for q in pieces.iter().flatten() {
            let on_border = q[0].abs() < 1e-9 || q[1].abs() < 1e-9 || (q[0] / 4.0 + q[1] / 3.0 - 1.0).abs() < 1e-9;
            if on_border {
                assert!((q[2] + SKIN_SINK_M).abs() < 1e-9, "a lip of {:.3} m on the border", q[2]);
            }
        }
        assert!(pieces.iter().flatten().any(|q| q[2] > 0.0), "the middle keeps its relief");
    }

    #[test]
    fn the_texture_runs_level_along_the_face_and_keeps_its_size() {
        let along_z = mapped_along_z([0.8, 0.6, 0.0]);
        assert!(along_z);
        let low = rock_uv([900.0, 42.0, 705.0], along_z, 5.0);
        let high = rock_uv([900.5, 44.0, 705.0], along_z, 5.0);
        assert!((low[0] - high[0]).abs() < 1e-4, "straight above, same U");
        assert!(
            (low[1] - high[1] - 0.4).abs() < 1e-4,
            "two metres, two fifths, and the picture the right way up"
        );
        let far = rock_uv([900.0, 42.0, 710.0], along_z, 5.0);
        assert!((far[0] - low[0] - 1.0).abs() < 1e-4, "cinco metros, un tile");
    }

    #[test]
    fn the_mask_of_the_map_only_holds_the_outcrops_it_was_given() {
        let zones = RockZones::new(vec![
            vec![
                Point2::new(0.0, 0.0),
                Point2::new(10.0, 0.0),
                Point2::new(10.0, 10.0),
                Point2::new(0.0, 10.0),
            ],
            vec![Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)],
        ]);
        assert_eq!(zones.len(), 1, "un anillo de dos puntos no es un recinto");
        assert!(zones.contains(5.0, 5.0));
        assert!(!zones.contains(15.0, 5.0));
        assert!(!zones.contains(-1.0, 5.0));
    }
}
