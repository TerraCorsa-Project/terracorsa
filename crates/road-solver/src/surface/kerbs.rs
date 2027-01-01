// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The kerb of the pavements.
//!
//! The ground mesh shares its vertices between the carriageway and the pavement beside it, so the
//! pavement came out as a ramp from the asphalt to its first inner vertex: a slab with no kerb. Here
//! those shared vertices are lifted to the pavement's own level, which leaves the pavement flat at
//! kerb height all along the street, and the step is drawn as what it is: a face towards the road
//! and a pale kerb stone along the edge.

use std::collections::{BTreeMap, BTreeSet};

use super::heights::kerb_of;
use super::mesh::PlanMesh;
use super::plan::{PlanPoint, PlanWay, SurfaceClass};
use crate::mesh_gen::{MeshData, Vertex};
use crate::square::Squared;
use crate::types::{MeshMaterial, SurfaceKind};

/// Width of the kerb stone seen from above (m).
pub const STONE_WIDTH_M: f64 = 0.15;
/// The stone lies this far above the paving it borders, so the two never fight for a pixel (m).
const STONE_LIFT_M: f64 = 0.004;

/// How much each vertex of the tile's pavement is lifted, and the kerb stones and faces.
pub(super) struct Kerbs {
    pub lift: Vec<f32>,
    pub mesh: Option<MeshData>,
}

/// Height of the kerb at `p`: that of the nearest street with a pavement.
fn kerb_near(streets: &[&PlanWay], p: PlanPoint) -> f64 {
    let mut best = (f64::MAX, 0.0);
    for way in streets {
        for s in way.points.windows(2) {
            let (dx, dz) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
            let t = (((p[0] - s[0][0]) * dx + (p[1] - s[0][1]) * dz)
                / (dx.squared() + dz.squared()).max(1e-12))
            .clamp(0.0, 1.0);
            let out = (p[0] - s[0][0] - dx * t).hypot(p[1] - s[0][1] - dz * t) - way.paved_half(0);
            if out < best.0 {
                best = (out, kerb_of(way));
            }
        }
    }
    best.1
}

/// The kerbs of one tile. `positions` are the vertices of `mesh` at their solved heights.
pub(super) fn kerbs(
    mesh: &PlanMesh,
    positions: &[[f32; 3]],
    ways: &[PlanWay],
    cell: (i32, i32),
) -> Kerbs {
    let mut lift = vec![0.0f32; positions.len()];
    let mut road = vec![false; positions.len()];
    let mut road_edges: BTreeSet<(u32, u32)> = BTreeSet::new();
    let mut walk_edges: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    let mut walk_uses: BTreeMap<(u32, u32), u8> = BTreeMap::new();
    let key = |a: u32, b: u32| (a.min(b), a.max(b));
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let class = mesh.classes[t];
        for k in 0..3 {
            let (a, b, other) = (tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]);
            match class {
                Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder) => {
                    road[a as usize] = true;
                    road_edges.insert(key(a, b));
                }
                Some(SurfaceClass::Sidewalk) => {
                    walk_edges.insert(key(a, b), other);
                    *walk_uses.entry(key(a, b)).or_insert(0) += 1;
                }
                _ => {}
            }
        }
    }
    let streets: Vec<&PlanWay> = ways
        .iter()
        .filter(|w| !w.footpath && w.sidewalk_m.iter().any(|s| *s > 0.0))
        .collect();
    if streets.is_empty() {
        return Kerbs { lift, mesh: None };
    }
    let mut walk_vertex = vec![false; positions.len()];
    for (t, tri) in mesh.triangles.iter().enumerate() {
        if mesh.classes[t] == Some(SurfaceClass::Sidewalk) {
            for &v in tri {
                walk_vertex[v as usize] = true;
            }
        }
    }
    for v in 0..positions.len() {
        if road[v] && walk_vertex[v] {
            lift[v] = kerb_near(&streets, mesh.vertices[v]) as f32;
        }
    }

    // The edges of the kerb, each with the unit normal that goes into its pavement.
    let edges: Vec<(u32, u32, [f64; 2])> = walk_edges
        .iter()
        .filter(|(edge, _)| road_edges.contains(edge))
        .filter(|(&(a, b), _)| lift[a as usize] > 0.0 || lift[b as usize] > 0.0)
        .filter_map(|(&(a, b), &other)| {
            let (p, q) = (mesh.vertices[a as usize], mesh.vertices[b as usize]);
            let o = mesh.vertices[other as usize];
            let (dx, dz) = (q[0] - p[0], q[1] - p[1]);
            let len = dx.hypot(dz);
            if len < 1e-4 {
                return None;
            }
            let mut n = [-dz / len, dx / len];
            if (o[0] - p[0]) * n[0] + (o[1] - p[1]) * n[1] < 0.0 {
                n = [-n[0], -n[1]];
            }
            Some((a, b, n))
        })
        .collect();
    if edges.is_empty() {
        return Kerbs { lift, mesh: None };
    }
    // Where two pieces of kerb meet, the stone turns with them: one mitred offset per vertex.
    let mut turn: BTreeMap<u32, [f64; 2]> = BTreeMap::new();
    for &(a, b, n) in &edges {
        for v in [a, b] {
            let sum = turn.entry(v).or_insert([0.0, 0.0]);
            sum[0] += n[0];
            sum[1] += n[1];
        }
    }
    let inner = |v: u32, n: [f64; 2]| -> [f64; 2] {
        let s = turn[&v];
        let len = s[0].hypot(s[1]);
        let m = if len > 1e-6 {
            [s[0] / len, s[1] / len]
        } else {
            n
        };
        let reach = STONE_WIDTH_M / (m[0] * n[0] + m[1] * n[1]).max(0.5);
        [m[0] * reach, m[1] * reach]
    };

    let mut out = MeshData::new(
        format!("KERBSTONE_core_{}_{}", cell.0, cell.1),
        "curb",
        SurfaceKind::Pavement,
        MeshMaterial::Curb,
        false,
    );
    let tile = f64::from(MeshMaterial::Curb.uv_tile_m());
    for &(a, b, n) in &edges {
        let (p, q) = (positions[a as usize], positions[b as usize]);
        let top = |v: u32, at: [f32; 3]| [at[0], at[1] + lift[v as usize], at[2]];
        let along = |at: [f32; 3]| {
            ((f64::from(at[0]) * -n[1] + f64::from(at[2]) * n[0]) / tile) as f32
        };
        let (pt, qt) = (top(a, p), top(b, q));
        // The face, towards the road.
        quad(
            &mut out,
            [p, q, qt, pt],
            [-n[0] as f32, 0.0, -n[1] as f32],
            [
                [0.0, along(p)],
                [0.0, along(q)],
                [0.15, along(q)],
                [0.15, along(p)],
            ],
        );
        // The stone, seen from above.
        let back = |v: u32, at: [f32; 3]| {
            let o = inner(v, n);
            [
                at[0] + o[0] as f32,
                at[1] + STONE_LIFT_M as f32,
                at[2] + o[1] as f32,
            ]
        };
        let front = |at: [f32; 3]| [at[0], at[1] + STONE_LIFT_M as f32, at[2]];
        quad(
            &mut out,
            [front(pt), front(qt), back(b, qt), back(a, pt)],
            [0.0, 1.0, 0.0],
            [
                [0.2, along(pt)],
                [0.2, along(qt)],
                [0.35, along(qt)],
                [0.35, along(pt)],
            ],
        );
    }
    // Where the pavement ends against something else, its lifted end is closed down too: the
    // ground there shares the vertex at road height.
    for (&(a, b), &other) in &walk_edges {
        if walk_uses[&(a, b)] != 1 || road_edges.contains(&(a, b)) {
            continue;
        }
        if lift[a as usize] <= 0.0 && lift[b as usize] <= 0.0 {
            continue;
        }
        let (p, q) = (positions[a as usize], positions[b as usize]);
        let o = positions[other as usize];
        let (dx, dz) = (q[0] - p[0], q[2] - p[2]);
        let len = dx.hypot(dz).max(1e-6);
        let mut n = [-dz / len, dx / len];
        if (o[0] - p[0]) * n[0] + (o[2] - p[2]) * n[1] > 0.0 {
            n = [-n[0], -n[1]];
        }
        let pt = [p[0], p[1] + lift[a as usize], p[2]];
        let qt = [q[0], q[1] + lift[b as usize], q[2]];
        quad(
            &mut out,
            [p, q, qt, pt],
            [n[0], 0.0, n[1]],
            [[0.0, 0.0], [0.0, len], [0.15, len], [0.15, 0.0]],
        );
    }
    Kerbs {
        lift,
        mesh: Some(out),
    }
}

/// Two triangles of a flat quad, wound so that they face `normal`.
fn quad(out: &mut MeshData, p: [[f32; 3]; 4], normal: [f32; 3], uv: [[f32; 2]; 4]) {
    let base = out.vertices.len() as u32;
    for k in 0..4 {
        out.vertices.push(Vertex {
            pos: p[k],
            normal,
            uv: uv[k],
        });
    }
    for tri in [[0u32, 1, 2], [0, 2, 3]] {
        let [a, b, c] = tri.map(|i| p[i as usize]);
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let w = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [
            u[1] * w[2] - u[2] * w[1],
            u[2] * w[0] - u[0] * w[2],
            u[0] * w[1] - u[1] * w[0],
        ];
        let facing = n[0] * normal[0] + n[1] * normal[1] + n[2] * normal[2];
        let tri = if facing >= 0.0 {
            tri
        } else {
            [tri[0], tri[2], tri[1]]
        };
        out.indices.extend(tri.map(|i| base + i));
    }
}

#[cfg(test)]
mod tests {
    use super::super::heights::KERB_M;
    use super::super::mesh::{triangulate, MeshConfig};
    use super::super::plan::{build_plan, PlanConfig};
    use super::*;

    /// A street heading east with a pavement on its left only.
    fn street() -> PlanWay {
        PlanWay {
            points: vec![[10.0, 30.0], [50.0, 30.0]],
            heights: Vec::new(),
            footpath: false,
            kind: crate::types::HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 2.0,
            verge_widths: Vec::new(),
            sidewalk_m: [2.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    #[test]
    fn a_pavement_is_lifted_along_the_road_and_gets_a_face_and_a_stone() {
        let ways = [street()];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [0.0, 0.0, 64.0, 64.0], &MeshConfig::default());
        let positions: Vec<[f32; 3]> = mesh
            .vertices
            .iter()
            .map(|p| [p[0] as f32, 0.0, p[1] as f32])
            .collect();
        let made = kerbs(&mesh, &positions, &ways, (0, 0));
        let stone = made.mesh.expect("a street with a pavement has a kerb");
        assert!(!stone.is_physics);
        let lifted: Vec<usize> = (0..positions.len())
            .filter(|&v| made.lift[v] > 0.0)
            .collect();
        assert!(lifted.len() > 2);
        for &v in &lifted {
            assert!((f64::from(made.lift[v]) - KERB_M).abs() < 1e-6);
        }
        // Every face looks at the road and every stone looks up, both at kerb height.
        let top = stone
            .vertices
            .iter()
            .map(|v| v.pos[1])
            .fold(f32::MIN, f32::max);
        assert!((f64::from(top) - KERB_M - STONE_LIFT_M).abs() < 1e-6);
        for t in stone.indices.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| &stone.vertices[i as usize]);
            let u = [0, 1, 2].map(|k| b.pos[k] - a.pos[k]);
            let w = [0, 1, 2].map(|k| c.pos[k] - a.pos[k]);
            let n = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let facing = n[0] * a.normal[0] + n[1] * a.normal[1] + n[2] * a.normal[2];
            assert!(facing >= 0.0);
        }
    }
}
