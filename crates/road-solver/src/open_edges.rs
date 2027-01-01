// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Side faces for the sheets that are laid over the ground.
//!
//! The decorated streets with their benches and the paving in front of the houses are sheets of
//! their own, not part of the mesh of the ground. Where the ground falls away from one of them its
//! edge hangs in the air, and from the seat of a car the eye goes in under it and out into the
//! valley: a sheet has no thickness and no underside. Every free edge that stands over the ground
//! gets a face here, from the edge down into the ground. The faces are only to be seen: a car
//! drives on the sheets and never against their edges.

use std::collections::BTreeMap;

use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{MeshMaterial, SurfaceKind};

/// An edge nearer the ground than this needs no face (m).
const FLUSH_M: f64 = 0.04;
/// How far the face goes into the ground (m), and how far down it goes where no ground is known: a
/// sheet that ends over the asphalt of another road has none under it, and what is too long there
/// is hidden by that road.
const BURY_M: f64 = 0.15;
const UNKNOWN_M: f64 = 2.5;
/// Longest face (m): a sheet further up than this is a bridge or an error, not an edge.
const DEEPEST_M: f64 = 6.0;
/// The sheet goes on past an edge when there is some this far beyond it, at about its height (m).
const BEYOND_M: f64 = 0.04;
const SAME_HEIGHT_M: f64 = 0.10;
/// Shortest edge worth a face (m).
const SHORTEST_M: f32 = 0.05;
/// Cell of the index of the sheets, and of the meshes the faces go to (m).
const INDEX_CELL_M: f32 = 4.0;
const MESH_CELL_M: f32 = 200.0;

type Triangle = [[f32; 3]; 3];

/// The sheets, to be asked what they have at a point.
struct Sheets {
    cells: BTreeMap<(i32, i32), Vec<Triangle>>,
}

impl Sheets {
    fn new<'a>(triangles: impl Iterator<Item = Triangle> + 'a) -> Self {
        let mut cells: BTreeMap<(i32, i32), Vec<Triangle>> = BTreeMap::new();
        for t in triangles {
            let range = |k: usize| {
                let lo = t.iter().map(|p| p[k]).fold(f32::INFINITY, f32::min);
                let hi = t.iter().map(|p| p[k]).fold(f32::NEG_INFINITY, f32::max);
                (lo / INDEX_CELL_M).floor() as i32..=(hi / INDEX_CELL_M).floor() as i32
            };
            for x in range(0) {
                for z in range(2) {
                    cells.entry((x, z)).or_default().push(t);
                }
            }
        }
        Self { cells }
    }

    /// Whether a sheet passes by `(x, z)` at about the height `y`.
    fn go_on_at(&self, x: f64, z: f64, y: f64) -> bool {
        let cell = |v: f64| (v / f64::from(INDEX_CELL_M)).floor() as i32;
        self.cells.get(&(cell(x), cell(z))).into_iter().flatten().any(|t| {
            let [a, b, c] = t.map(|p| p.map(f64::from));
            let q = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if q.abs() < 1e-9 {
                return false;
            }
            let u = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / q;
            let v = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / q;
            let w = 1.0 - u - v;
            u >= -1e-4
                && v >= -1e-4
                && w >= -1e-4
                && (u * a[1] + v * b[1] + w * c[1] - y).abs() < SAME_HEIGHT_M
        })
    }
}

/// The faces under the free edges of `sheets`, in meshes named after `name` and their cell.
///
/// `ground_at` is the height of the ground at a point, and `wanted` says where somebody can see
/// the edge from.
pub fn faces_under_open_edges<'a>(
    sheets: impl Iterator<Item = &'a MeshData> + Clone,
    name: &str,
    material: MeshMaterial,
    ground_at: &dyn Fn(f64, f64) -> Option<f64>,
    wanted: &dyn Fn(f64, f64) -> bool,
) -> Vec<MeshData> {
    let triangles = || {
        sheets.clone().flat_map(|mesh| {
            mesh.indices
                .chunks_exact(3)
                .map(move |t| [0, 1, 2].map(|k| mesh.vertices[t[k] as usize].pos))
        })
    };
    let index = Sheets::new(triangles());
    let depth = |p: [f32; 3]| {
        ground_at(f64::from(p[0]), f64::from(p[2])).map_or(UNKNOWN_M, |g| f64::from(p[1]) - g)
    };
    let tile = material.uv_tile_m().max(0.5);
    let mut out: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
    for t in triangles() {
        if !wanted(f64::from(t[0][0]), f64::from(t[0][2])) {
            continue;
        }
        for k in 0..3 {
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let (dx, dz) = (b[0] - a[0], b[2] - a[2]);
            let len = (dx * dx + dz * dz).sqrt();
            if len < SHORTEST_M {
                continue;
            }
            // Outwards: away from the third corner of the triangle, level.
            let mut away = [dz / len, 0.0, -dx / len];
            if away[0] * (c[0] - a[0]) + away[2] * (c[2] - a[2]) > 0.0 {
                away = [-away[0], 0.0, -away[2]];
            }
            let middle: [f64; 3] = std::array::from_fn(|k| {
                f64::from(a[k] + b[k]) * 0.5 + f64::from(away[k]) * BEYOND_M
            });
            if index.go_on_at(middle[0], middle[2], middle[1]) {
                continue;
            }
            let over = depth(a).max(depth(b));
            if !(FLUSH_M..=DEEPEST_M).contains(&over) {
                continue;
            }
            let drop = (over + BURY_M) as f32;
            let cell = (
                (a[0] / MESH_CELL_M).floor() as i32,
                (a[2] / MESH_CELL_M).floor() as i32,
            );
            let mesh = out.entry(cell).or_insert_with(|| {
                let name = format!("{name}_{}_{}", cell.0, cell.1);
                MeshData::new(name, "stone", SurfaceKind::Wall, material, false)
            });
            // The picture runs along the edge, the same for the next one of the same line.
            let along = |p: [f32; 3]| (p[0] * dx + p[2] * dz) / len / tile;
            let base = mesh.vertices.len() as u32;
            mesh.vertices.extend([(a, 0.0), (b, 0.0), (a, drop), (b, drop)].map(|(p, down)| {
                Vertex {
                    pos: [p[0], p[1] - down, p[2]],
                    normal: away,
                    uv: [along(p), (p[1] - down) / tile],
                }
            }));
            // The game culls back faces: turned outwards whichever way the triangle ran.
            let faces = if dz * away[0] - dx * away[2] > 0.0 {
                [0, 1, 2, 2, 1, 3]
            } else {
                [0, 2, 1, 1, 2, 3]
            };
            mesh.indices.extend(faces.map(|i| base + i));
        }
    }
    out.into_values().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sheet(x: f32, y: f32) -> MeshData {
        let mut mesh = MeshData::new(
            "1PAVEMENT_sheet",
            "pavement",
            SurfaceKind::Pavement,
            MeshMaterial::Pavement,
            true,
        );
        let v = |dx: f32, z: f32| Vertex {
            pos: [x + dx, y, z],
            normal: [0.0, 1.0, 0.0],
            uv: [dx / 2.0, z / 2.0],
        };
        mesh.vertices = vec![v(0.0, 0.0), v(4.0, 0.0), v(4.0, 4.0), v(0.0, 4.0)];
        mesh.indices = vec![0, 2, 1, 0, 3, 2];
        mesh
    }

    fn faces(sheets: &[MeshData]) -> Vec<MeshData> {
        faces_under_open_edges(
            sheets.iter(),
            "faces",
            MeshMaterial::Stone,
            &|_, _| Some(0.0),
            &|_, _| true,
        )
    }

    /// Two sheets side by side a metre over the ground: faces all round and none between them.
    #[test]
    fn a_sheet_over_the_ground_gets_a_face_on_every_free_edge() {
        let built = faces(&[sheet(0.0, 1.0), sheet(4.0, 1.0)]);
        assert_eq!(built.len(), 1);
        assert_eq!(built[0].indices.len(), 6 * 6);
        for t in built[0].indices.chunks_exact(3) {
            let p = [0, 1, 2].map(|k| built[0].vertices[t[k] as usize].pos);
            let u: [f32; 3] = std::array::from_fn(|k| p[1][k] - p[0][k]);
            let w: [f32; 3] = std::array::from_fn(|k| p[2][k] - p[0][k]);
            let n = [u[1] * w[2] - u[2] * w[1], u[0] * w[1] - u[1] * w[0]];
            assert!(n[0] * (p[0][0] - 4.0) + n[1] * (p[0][2] - 2.0) > 0.0, "a face looks inwards");
            assert!(p.iter().any(|q| q[1] < 0.0), "a face stops over the ground");
        }
    }

    #[test]
    fn a_sheet_on_the_ground_gets_none() {
        assert!(faces(&[sheet(0.0, 0.01)]).is_empty());
    }
}
