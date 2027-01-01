// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Triangle reduction with a bounded error.
//!
//! Vertices are taken out one at a time by folding them onto a neighbour. A fold is taken only when
//! every original vertex it has absorbed so far is still within its own tolerance of the new
//! surface, with its normal and texture coordinate still read the same there. Rims, seams and
//! vertices of zero tolerance never move, so a mesh keeps meeting its neighbours exactly.

use std::collections::{BTreeMap, BTreeSet};

use crate::kn5::Kn5Vertex;

/// Cosine of the largest turn a face may take in one fold.
const FACE_TURN_COS: f32 = 0.8;

/// Cosine of the largest difference between the shading normal a point had and the one it gets.
const SHADING_COS: f32 = 0.97;

/// Shape a new triangle must have (1 is equilateral), unless the one it replaces was thinner.
const MIN_SHAPE: f32 = 0.02;

/// Longest edge a fold may make (m).
const MAX_EDGE_M: f32 = 96.0;

/// Passes over the vertices at most.
const PASSES: usize = 16;

type V3 = [f32; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn length(a: V3) -> f32 {
    dot(a, a).sqrt()
}

/// Face normal scaled by twice the area.
fn face(p: [V3; 3]) -> V3 {
    cross(sub(p[1], p[0]), sub(p[2], p[0]))
}

fn shape(p: [V3; 3]) -> f32 {
    let squares: f32 = (0..3).map(|k| dot(sub(p[k], p[(k + 1) % 3]), sub(p[k], p[(k + 1) % 3]))).sum();
    if squares <= 0.0 {
        return 0.0;
    }
    2.0 * 3.0_f32.sqrt() * length(face(p)) / squares
}

/// Barycentric weights of the point of triangle `p` closest to `q`.
fn closest(p: [V3; 3], q: V3) -> [f32; 3] {
    let [a, b, c] = p;
    let (ab, ac, aq) = (sub(b, a), sub(c, a), sub(q, a));
    let (d1, d2) = (dot(ab, aq), dot(ac, aq));
    if d1 <= 0.0 && d2 <= 0.0 {
        return [1.0, 0.0, 0.0];
    }
    let bq = sub(q, b);
    let (d3, d4) = (dot(ab, bq), dot(ac, bq));
    if d3 >= 0.0 && d4 <= d3 {
        return [0.0, 1.0, 0.0];
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return [1.0 - v, v, 0.0];
    }
    let cq = sub(q, c);
    let (d5, d6) = (dot(ab, cq), dot(ac, cq));
    if d6 >= 0.0 && d5 <= d6 {
        return [0.0, 0.0, 1.0];
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return [1.0 - w, 0.0, w];
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return [0.0, 1.0 - w, w];
    }
    let total = va + vb + vc;
    if total <= 0.0 {
        return [1.0, 0.0, 0.0];
    }
    [va / total, vb / total, vc / total]
}

fn blend<const N: usize>(w: [f32; 3], values: [[f32; N]; 3]) -> [f32; N] {
    std::array::from_fn(|k| w[0] * values[0][k] + w[1] * values[1][k] + w[2] * values[2][k])
}

struct Surface {
    vertices: Vec<Kn5Vertex>,
    triangles: Vec<[u32; 3]>,
    alive: Vec<bool>,
    /// Triangles round each vertex.
    around: Vec<Vec<u32>>,
    /// Original vertices each triangle stands in for.
    absorbed: Vec<Vec<u32>>,
    tolerance: Vec<f32>,
}

impl Surface {
    fn corners(&self, triangle: [u32; 3]) -> [V3; 3] {
        triangle.map(|i| self.vertices[i as usize].position)
    }

    /// Whether `point` is still drawn where and as it was by one of the faces.
    fn keeps(&self, point: u32, faces: &[[u32; 3]]) -> Option<usize> {
        let original = &self.vertices[point as usize];
        let limit = self.tolerance[point as usize];
        let mut best: Option<(f32, usize, [f32; 3])> = None;
        for (at, &triangle) in faces.iter().enumerate() {
            let corners = self.corners(triangle);
            let weights = closest(corners, original.position);
            let off = sub(blend(weights, corners), original.position);
            let distance = dot(off, off);
            if best.is_none_or(|(d, ..)| distance < d) {
                best = Some((distance, at, weights));
            }
        }
        let (distance, at, weights) = best?;
        if distance > limit * limit {
            return None;
        }
        let triangle = faces[at];
        let normal = blend(weights, triangle.map(|i| self.vertices[i as usize].normal));
        let scale = length(normal) * length(original.normal);
        if scale > 0.0 && dot(normal, original.normal) < SHADING_COS * scale {
            return None;
        }
        // Texture coordinates are compared in metres, at the scale of the face.
        let uvs = triangle.map(|i| self.vertices[i as usize].uv);
        let uv = blend(weights, uvs);
        let drift = (uv[0] - original.uv[0]).hypot(uv[1] - original.uv[1]);
        if drift > 1e-4 {
            let corners = self.corners(triangle);
            let metres = length(sub(corners[1], corners[0])) + length(sub(corners[2], corners[0]));
            let span = (uvs[1][0] - uvs[0][0]).hypot(uvs[1][1] - uvs[0][1])
                + (uvs[2][0] - uvs[0][0]).hypot(uvs[2][1] - uvs[0][1]);
            if span <= 0.0 || drift * metres / span > 2.0 * limit {
                return None;
            }
        }
        Some(at)
    }

    /// Folds `from` onto `to` if the surface allows it.
    fn fold(&mut self, from: u32, to: u32) -> bool {
        let fan = &self.around[from as usize];
        let (gone, kept): (Vec<u32>, Vec<u32>) =
            fan.iter().partition(|&&t| self.triangles[t as usize].contains(&to));
        if gone.len() != 2 || kept.is_empty() {
            return false;
        }
        // The two ends may only share the two vertices opposite their edge.
        let ring = |v: u32| -> BTreeSet<u32> {
            self.around[v as usize]
                .iter()
                .flat_map(|&t| self.triangles[t as usize])
                .filter(|&i| i != v)
                .collect()
        };
        if ring(from).intersection(&ring(to)).count() != 2 {
            return false;
        }
        let mut faces = Vec::with_capacity(kept.len());
        for &t in &kept {
            let old = self.triangles[t as usize];
            let new = old.map(|i| if i == from { to } else { i });
            let (before, after) = (self.corners(old), self.corners(new));
            let (n0, n1) = (face(before), face(after));
            if dot(n0, n1) <= FACE_TURN_COS * length(n0) * length(n1) {
                return false;
            }
            if shape(after) < MIN_SHAPE.min(shape(before)) {
                return false;
            }
            if (0..3).any(|k| {
                let edge = length(sub(after[k], after[(k + 1) % 3]));
                edge > MAX_EDGE_M && edge > length(sub(before[k], before[(k + 1) % 3]))
            }) {
                return false;
            }
            faces.push(new);
        }
        let mut points: Vec<u32> = vec![from];
        for &t in fan {
            points.extend(&self.absorbed[t as usize]);
        }
        let mut placed = Vec::with_capacity(points.len());
        for &point in &points {
            let Some(at) = self.keeps(point, &faces) else {
                return false;
            };
            placed.push(at);
        }
        let all: Vec<u32> = fan.clone();
        for &t in &all {
            self.absorbed[t as usize].clear();
        }
        for &t in &gone {
            self.alive[t as usize] = false;
            for corner in self.triangles[t as usize] {
                if corner != from {
                    self.around[corner as usize].retain(|&o| o != t);
                }
            }
        }
        for (&t, &new) in kept.iter().zip(&faces) {
            self.triangles[t as usize] = new;
            self.around[to as usize].push(t);
        }
        self.around[from as usize].clear();
        for (point, at) in points.into_iter().zip(placed) {
            self.absorbed[kept[at] as usize].push(point);
        }
        true
    }
}

/// The mesh with the triangles it can do without taken out. `tolerance` says how far (m) the
/// surface may move at a position; zero keeps that vertex as it is.
pub fn simplify(
    vertices: &[Kn5Vertex],
    indices: &[u32],
    tolerance: &(dyn Fn([f32; 3]) -> f32 + Sync),
) -> (Vec<Kn5Vertex>, Vec<u32>) {
    // Vertices that are the same vertex, written once.
    let mut known: BTreeMap<[u32; 8], u32> = BTreeMap::new();
    let mut unique: Vec<Kn5Vertex> = Vec::new();
    let welded: Vec<u32> = indices
        .iter()
        .map(|&i| {
            let v = vertices[i as usize];
            let [x, y, z] = v.position.map(f32::to_bits);
            let [a, b, c] = v.normal.map(f32::to_bits);
            let [s, t] = v.uv.map(f32::to_bits);
            *known.entry([x, y, z, a, b, c, s, t]).or_insert_with(|| {
                unique.push(v);
                unique.len() as u32 - 1
            })
        })
        .collect();
    let count = unique.len();
    let triangles: Vec<[u32; 3]> = welded
        .as_chunks::<3>()
        .0
        .iter()
        .copied()
        .filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0])
        .collect();
    let mut around: Vec<Vec<u32>> = vec![Vec::new(); count];
    let mut edges: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    for (t, triangle) in triangles.iter().enumerate() {
        for k in 0..3 {
            around[triangle[k] as usize].push(t as u32);
            let (a, b) = (triangle[k], triangle[(k + 1) % 3]);
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let mut limits: Vec<f32> = unique.iter().map(|v| tolerance(v.position)).collect();
    // A rim of the mesh, a seam and a fork of three faces stay where they are.
    for (&(a, b), &uses) in &edges {
        if uses != 2 {
            limits[a as usize] = 0.0;
            limits[b as usize] = 0.0;
        }
    }
    let movable: Vec<bool> = limits.iter().map(|&l| l > 0.0).collect();
    // What stays put is still held to a hair when it is checked as an absorbed point.
    let mut surface = Surface {
        alive: vec![true; triangles.len()],
        absorbed: vec![Vec::new(); triangles.len()],
        triangles,
        around,
        vertices: unique,
        tolerance: limits,
    };
    for _ in 0..PASSES {
        let mut folded = 0usize;
        // A fold leaves its ring for the next pass, so the holes it makes stay small and even.
        let mut touched = vec![false; count];
        for from in 0..count as u32 {
            if !movable[from as usize] || touched[from as usize] || surface.around[from as usize].is_empty() {
                continue;
            }
            let here = surface.vertices[from as usize].position;
            let mut near: Vec<u32> = surface.around[from as usize]
                .iter()
                .flat_map(|&t| surface.triangles[t as usize])
                .filter(|&i| i != from)
                .collect();
            near.sort_unstable();
            near.dedup();
            near.sort_by(|&a, &b| {
                let d = |i: u32| {
                    let off = sub(surface.vertices[i as usize].position, here);
                    dot(off, off)
                };
                d(a).total_cmp(&d(b)).then(a.cmp(&b))
            });
            if near.iter().any(|&to| surface.fold(from, to)) {
                folded += 1;
                for &i in &near {
                    touched[i as usize] = true;
                }
            }
        }
        if folded == 0 {
            break;
        }
    }
    let mut remap = vec![u32::MAX; count];
    let mut out_vertices = Vec::new();
    let mut out_indices = Vec::new();
    for (t, triangle) in surface.triangles.iter().enumerate() {
        if !surface.alive[t] {
            continue;
        }
        for &i in triangle {
            if remap[i as usize] == u32::MAX {
                remap[i as usize] = out_vertices.len() as u32;
                out_vertices.push(surface.vertices[i as usize]);
            }
            out_indices.push(remap[i as usize]);
        }
    }
    (out_vertices, out_indices)
}
