// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Geometry of the pines: upright cards cut to the painted silhouette of a whole tree, and the
//! boughs of the near crown.
//!
//! Every tier of a pine wears the same atlas picture on the same three planes, so a tree keeps its
//! outline when one tier hands over to the next. The near crown adds boughs that leave the trunk in
//! whorls: they give it depth when the car passes beside it. Every corner is written once and the
//! two faces share it, so both sides of a card are lit alike.

use std::f32::consts::{PI, TAU};

use std::sync::OnceLock;

use terracorsa_ac_formats::conifer::{conifer_outline, OutlinePoint, CONIFER_CELLS};
use terracorsa_ac_formats::{tree_atlas_uv, Kn5Vertex};
use terracorsa_road_solver::square::Squared;

use super::{TreePlacement, TreeSpecies, TREE_CARD_UV_INSET};

/// Upright planes of the cards of a pine, at every distance.
pub(super) const CONIFER_PLANES: usize = 3;
/// Horizontal slices of the polygon of one card: the near crown, the card tier and the far one.
const NEAR_BANDS: usize = 4;
const CARD_BANDS: usize = 3;
const FAR_BANDS: usize = 1;
/// Whorls of boughs of a near crown and boughs in each.
const BOUGH_WHORLS: usize = 4;
const BOUGHS_PER_WHORL: usize = 3;

/// Outlines of every conifer cell for the three tiers, measured once: cut at the foot of the
/// crown (0), and whole trees for the cards (1) and the far card (2).
fn outline(cell: u32, species: TreeSpecies, tier: usize) -> &'static [OutlinePoint] {
    static CACHE: OnceLock<Vec<[Vec<OutlinePoint>; 3]>> = OnceLock::new();
    let table = CACHE.get_or_init(|| {
        CONIFER_CELLS
            .iter()
            .map(|&cell| {
                // The cut of the near crown: a little under the foot of the crown, whose lowest
                // boughs hang below it. The umbrella pines carry theirs higher.
                let species = if cell == TreeSpecies::Pine.foliage_cell(0)
                    || cell == TreeSpecies::Pine.foliage_cell(1)
                {
                    TreeSpecies::Pine
                } else {
                    TreeSpecies::Laricio
                };
                let cut = 1.0 - species.crown_vertical_span().0 + 0.07;
                [(cut, NEAR_BANDS), (1.0, CARD_BANDS), (1.0, FAR_BANDS)]
                    .map(|(v_end, bands)| conifer_outline(cell, v_end, bands).unwrap_or_default())
            })
            .collect()
    });
    debug_assert!(matches!(species, TreeSpecies::Pine | TreeSpecies::Laricio));
    CONIFER_CELLS
        .iter()
        .position(|&c| c == cell)
        .map_or(&[], |at| table[at][tier].as_slice())
}

/// Frame of one pine: foot, height, half width and lean.
struct Frame {
    foot: [f32; 3],
    height: f32,
    half_width: f32,
    lean: [f32; 2],
}

impl Frame {
    fn of(tree: &TreePlacement) -> Self {
        let (sin, cos) = tree.lean_dir_rad.sin_cos();
        let lean = tree.lean_rad.sin();
        Self {
            foot: tree.position,
            height: tree.height_m,
            half_width: tree.height_m * tree.species.width_ratio() * 0.5 * tree.crown_scale,
            lean: [cos * lean, sin * lean],
        }
    }

    /// A vertex `(x, up, z)` metres from the foot, carried by the lean of the trunk, with the
    /// direction of its normal.
    fn vertex(&self, [x, up, z]: [f32; 3], uv: [f32; 2], normal: [f32; 3]) -> Kn5Vertex {
        let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
            .sqrt()
            .max(1e-4);
        Kn5Vertex::new(
            [
                self.foot[0] + x + self.lean[0] * up.max(0.0),
                self.foot[1] + up,
                self.foot[2] + z + self.lean[1] * up.max(0.0),
            ],
            normal.map(|n| n / length),
            uv,
        )
    }
}

/// The normal of the light of a round crown at `(x, z)` off the axis: up and away from it.
fn crown_normal(frame: &Frame, [x, _, z]: [f32; 3]) -> [f32; 3] {
    let normal = [x * 0.8, 0.85 * frame.half_width, z * 0.8];
    let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
        .sqrt()
        .max(1e-4);
    normal.map(|n| n / length)
}

/// A grid of quads over rows of corners, written once per face so that each face is wound the way
/// its own normals point. `front` is the face seen counter-clockwise from the side where
/// `(rows[0][i], rows[0][i + 1], rows[1][i + 1])` turn left.
fn two_faces<const N: usize>(
    frame: &Frame,
    vertices: &mut Vec<Kn5Vertex>,
    indices: &mut Vec<u32>,
    rows: &[[([f32; 3], [f32; 2]); N]],
    normal: impl Fn([f32; 3], bool) -> [f32; 3],
) {
    for front in [true, false] {
        let first = vertices.len() as u32;
        for row in rows {
            for &(at, uv) in row {
                vertices.push(frame.vertex(at, uv, normal(at, front)));
            }
        }
        let width = N as u32;
        for row in 0..rows.len().saturating_sub(1) as u32 {
            for i in 0..width - 1 {
                let a = first + row * width + i;
                let [b, c, d] = [a + 1, a + width + 1, a + width];
                if front {
                    indices.extend([a, b, c, a, c, d]);
                } else {
                    indices.extend([a, c, b, a, d, c]);
                }
            }
        }
    }
}

/// The uv rectangle of a cell, drawn in against bleeding.
fn cell_uv(cell: u32) -> [f32; 4] {
    let [u0, v0, u1, v1] = tree_atlas_uv(cell);
    let (iu, iv) = ((u1 - u0) * TREE_CARD_UV_INSET, (v1 - v0) * TREE_CARD_UV_INSET);
    [u0 + iu, v0 + iv, u1 - iu, v1 - iv]
}

/// `planes` upright cards of one pine around its trunk. `crown_only` cuts them at the foot of the
/// crown, for the near tier that carries a trunk of its own.
pub(super) fn append_conifer_cards(
    vertices: &mut Vec<Kn5Vertex>,
    indices: &mut Vec<u32>,
    tree: &TreePlacement,
    planes: usize,
    crown_only: bool,
) {
    let frame = Frame::of(tree);
    for plane in 0..planes {
        // Each plane wears one of the two trees of the species, mirrored or not, so a wood does
        // not repeat one outline.
        let cell = tree.species.foliage_cell(tree.variant ^ u8::from(plane == 1));
        let [u0, v0, u1, v1] = cell_uv(cell);
        let mirrored = (plane + usize::from(tree.variant >> 1)) % 2 == 1;
        let angle = tree.rotation_rad + PI * plane as f32 / planes as f32;
        let (sin, cos) = angle.sin_cos();
        let tier = match (crown_only, planes) {
            (true, _) => 0,
            (false, 1) => 2,
            (false, _) => 1,
        };
        // Bottom row first: the first face then turns towards `across_card`.
        let rows: Vec<[([f32; 3], [f32; 2]); 2]> = outline(cell, tree.species, tier)
            .iter()
            .rev()
            .map(|point| {
                [point.u0, point.u1].map(|u| {
                    let across = (2.0 * u - 1.0) * frame.half_width;
                    let across = if mirrored { -across } else { across };
                    (
                        [cos * across, frame.height * (1.0 - point.v), sin * across],
                        [u0 + (u1 - u0) * u, v0 + (v1 - v0) * point.v],
                    )
                })
            })
            .collect();
        // The card's own direction, towards the side its first face is wound for.
        let side = if mirrored { -1.0 } else { 1.0 };
        let across_card = [-sin * side, 0.0, cos * side];
        two_faces(&frame, vertices, indices, &rows, |at, front| {
            let lean = if front { 0.45 } else { -0.45 };
            let round = crown_normal(&frame, at);
            std::array::from_fn(|i| round[i] + lean * across_card[i])
        });
    }
}

/// The boughs of a near crown: whorls up the trunk, each bough a shallow roof of two quads wearing
/// one painted bough, so it is never seen as a flat line.
pub(super) fn append_conifer_boughs(
    vertices: &mut Vec<Kn5Vertex>,
    indices: &mut Vec<u32>,
    tree: &TreePlacement,
) {
    let frame = Frame::of(tree);
    let (crown_base, crown_top) = tree.species.crown_vertical_span();
    let umbrella = tree.species == TreeSpecies::Pine;
    let cell = tree.species.bough_cell(tree.variant);
    let [u0, v0, u1, v1] = cell_uv(cell);
    let middle = 0.5 * (v0 + v1);
    // The painted bough is narrower than its cell: each side of the roof stops where it does.
    let [_, painted_top, _, painted_foot] = terracorsa_ac_formats::tree_painted_bounds(cell);
    let edges = [2.0 * painted_top - 1.0, 2.0 * painted_foot - 1.0]
        .map(|side: f32| (side, middle + (v1 - middle) * side));
    for whorl in 0..BOUGH_WHORLS {
        let t = 0.04 + 0.72 * whorl as f32 / (BOUGH_WHORLS - 1) as f32;
        let reach = if umbrella {
            (1.0 - ((t - 0.45) / 0.62).squared()).max(0.0).sqrt()
        } else {
            0.95 * (1.0 - t).powf(0.72) + 0.07
        };
        let up = frame.height * (crown_base + t * (crown_top - crown_base));
        for k in 0..BOUGHS_PER_WHORL {
            let jitter = ((tree.position[0] * 7.3 + tree.position[2] * 3.1).abs()
                + (whorl * BOUGHS_PER_WHORL + k) as f32 * 0.618)
                .fract();
            // Boughs grow close to the planes of the cards, one side of each plane in a whorl
            // and the other in the next: they give an edge-on card its body, and they stand
            // over no ground that the card tiers leave undrawn.
            let angle = tree.rotation_rad
                + TAU * (2 * k + whorl % 2) as f32 / (2 * BOUGHS_PER_WHORL) as f32
                + 0.3 * (jitter - 0.5);
            let (sin, cos) = angle.sin_cos();
            let length = frame.half_width * reach * (0.66 + 0.26 * jitter);
            let half = 0.34 * length;
            // A black pine lets its boughs down and turns the tips up; an umbrella pine lifts
            // them into its dome.
            let tip_up = up + length * if umbrella { 0.16 } else { -0.12 };
            let [root, tip] = [(0.0, up, u0, half), (length, tip_up, u1, 0.3 * half)].map(|(run, height, u, half)| {
                [edges[0], (0.0, middle), edges[1]].map(|(side, v)| {
                    let drop = 0.30 * half * side.abs();
                    (
                        [
                            cos * run - sin * half * side,
                            height - drop,
                            sin * run + cos * half * side,
                        ],
                        [u, v],
                    )
                })
            });
            // Root row first, the face wound that way looks up.
            two_faces(&frame, vertices, indices, &[root, tip], |at, front| {
                if front {
                    crown_normal(&frame, at)
                } else {
                    // The underside: the sky light from around the crown, a little from below.
                    [at[0] * 0.6, -0.2 * frame.half_width, at[2] * 0.6]
                }
            });
        }
    }
}
