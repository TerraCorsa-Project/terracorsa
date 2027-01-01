// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Cuts a foliage card down to the part of its atlas cell that is painted.
//!
//! A clump of leaves sits in the middle of its cell, and a card that wears the whole cell spends
//! more than half of its area on empty sky: the game shades those pixels, throws them away at the
//! alpha cut and pays for them again in every layer of a wood. Shrinking the quad and its texture
//! rectangle by the same fractions leaves every leaf where it was on screen.

use terracorsa_ac_formats::Kn5Vertex;

/// The fractions of a card, along its two axes, that wear the `painted` bounds of a cell
/// (`[u0, v0, u1, v1]`, `v` from the top of the cell) with the given mirroring.
fn card_ranges(painted: [f32; 4], flip_u: bool, flip_v: bool) -> ([f32; 2], [f32; 2]) {
    let [u0, v0, u1, v1] = painted;
    let along = if flip_u { [1.0 - u1, 1.0 - u0] } else { [u0, u1] };
    // The first edge of a card wears the foot of the cell, unless the card is turned over.
    let up = if flip_v { [v0, v1] } else { [1.0 - v1, 1.0 - v0] };
    (along, up)
}

fn mix<const N: usize>(corners: &[[f32; N]; 4], s: f32, t: f32) -> [f32; N] {
    std::array::from_fn(|i| {
        let low = corners[0][i] + (corners[1][i] - corners[0][i]) * s;
        let high = corners[3][i] + (corners[2][i] - corners[3][i]) * s;
        low + (high - low) * t
    })
}

/// Shrinks the card just written in `vertices` (one or two faces of four corners each, in the
/// order foot-left, foot-right, top-right, top-left) to the painted part of its cell.
pub(super) fn crop_card(vertices: &mut [Kn5Vertex], painted: [f32; 4], flip_u: bool, flip_v: bool) {
    let (along, up) = card_ranges(painted, flip_u, flip_v);
    let at = [[along[0], up[0]], [along[1], up[0]], [along[1], up[1]], [along[0], up[1]]];
    for face in vertices.chunks_exact_mut(4) {
        let positions: [[f32; 3]; 4] = std::array::from_fn(|i| face[i].position);
        let normals: [[f32; 3]; 4] = std::array::from_fn(|i| face[i].normal);
        let uvs: [[f32; 2]; 4] = std::array::from_fn(|i| face[i].uv);
        for (vertex, [s, t]) in face.iter_mut().zip(at) {
            let normal = mix(&normals, s, t);
            let length = normal.iter().map(|n| n * n).sum::<f32>().sqrt().max(1e-4);
            vertex.position = mix(&positions, s, t);
            vertex.normal = normal.map(|n| n / length);
            vertex.uv = mix(&uvs, s, t);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A card of 2 x 2 m in the XY plane wearing the whole of a unit cell, `v` downwards.
    fn card(flip_u: bool, flip_v: bool) -> Vec<Kn5Vertex> {
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .into_iter()
            .map(|(x, y): (f32, f32)| {
                let u = (x + 1.0) * 0.5;
                let v = (1.0 - y) * 0.5;
                let uv = [
                    if flip_u { 1.0 - u } else { u },
                    if flip_v { 1.0 - v } else { v },
                ];
                Kn5Vertex::new([x, y, 0.0], [0.0, 0.0, 1.0], uv)
            })
            .collect()
    }

    /// The texture stays where it was on the card: a corner of the cut card wears the texel the
    /// whole card showed at that point, however the card is mirrored.
    #[test]
    fn a_cut_card_paints_the_same_picture_on_less_area() {
        let painted = [0.1, 0.2, 0.9, 0.7];
        for (flip_u, flip_v) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut cut = card(flip_u, flip_v);
            crop_card(&mut cut, painted, flip_u, flip_v);
            for vertex in &cut {
                let u = (vertex.position[0] + 1.0) * 0.5;
                let v = (1.0 - vertex.position[1]) * 0.5;
                let want = [
                    if flip_u { 1.0 - u } else { u },
                    if flip_v { 1.0 - v } else { v },
                ];
                assert!((vertex.uv[0] - want[0]).abs() < 1e-5 && (vertex.uv[1] - want[1]).abs() < 1e-5);
                assert!(vertex.uv[0] > 0.099 && vertex.uv[0] < 0.901);
                assert!(vertex.uv[1] > 0.199 && vertex.uv[1] < 0.701);
            }
            let width = cut[1].position[0] - cut[0].position[0];
            let height = cut[3].position[1] - cut[0].position[1];
            assert!((width - 1.6).abs() < 1e-5 && (height - 1.0).abs() < 1e-5);
        }
    }
}
