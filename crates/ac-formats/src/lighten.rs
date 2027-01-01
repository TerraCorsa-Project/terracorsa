// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! What the game draws, made cheaper than what it drives on.
//!
//! The last pass over a finished scene. The physics meshes keep every triangle; where they are
//! also what is seen, they are written twice: once invisible, for the wheels, and once as a
//! lighter copy for the eye. The copy loses the triangles that no camera on a road can tell apart:
//! [`crate::simplify`] moves no surface near a drivable way, and further out by no more than a
//! couple of pixels at the distance it can be seen from.

use std::collections::BTreeMap;

use rayon::prelude::*;

use crate::exporter::Kn5ChunkInput;
use crate::kn5::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};
use crate::simplify::simplify;

/// Distance (m) to a drivable way under which nothing that is seen is moved.
const UNTOUCHED_M: f32 = 15.0;

/// Error allowed per metre of distance to the nearest drivable way: under three pixels of a
/// 1080p frame with 60 degrees across.
const TOLERANCE_PER_M: f32 = 0.0015;

/// Largest error allowed however far the way is (m).
const TOLERANCE_MAX_M: f32 = 1.2;

/// Cell (m) of the grid the distance to the drivable ways is kept on.
const FIELD_CELL_M: f32 = 4.0;

/// Margin (m) of the grid round the drivable ways. Past it the distance is at least this.
const FIELD_PAD_M: f32 = 1_200.0;

/// Cell (m) the paint and wear over the asphalt are cut in.
const OVERLAY_CELL_M: f32 = 200.0;

/// Distance (m) past which the painted lines are no longer drawn. A line is seen along its
/// length, so it still reads down a straight long after its width is under a pixel, and at rally
/// speed a nearer cut is watched as paint appearing ahead of the car. A few flat nodes of paint
/// cost next to nothing.
const MARKINGS_LOD_OUT_M: f32 = 900.0;

/// Distance (m) past which the wear and the decals of the asphalt are no longer drawn: a change of
/// tone of the whole lane, seen arriving when it is cut close.
const WEAR_LOD_OUT_M: f32 = 600.0;

/// Distance (m) past which a plot wall, about a metre tall, is no longer drawn.
const PLOT_WALL_LOD_OUT_M: f32 = 900.0;

/// Vertices of one piece of a plot wall: two faces, the coping and both ends.
const PIECE_VERTICES: usize = 20;

/// Surfaces the car is driven on, by the key of a physics mesh name.
const DRIVABLE_KEYS: [&str; 7] = ["ROAD", "KERB", "PAVEMENT", "ASPHALT", "DIRT", "GRAVEL", "CONCRETE"];

/// The surface key and the rest of a physics mesh name: `1GRASS_tile_0` is `GRASS`, `tile_0`.
fn physics_key(name: &str) -> Option<(&str, &str)> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    Some(rest.split_once('_').unwrap_or((rest, "")))
}

/// Distance from any point of the ground to the nearest drivable way.
pub struct DriveField {
    origin: [f32; 2],
    width: usize,
    height: usize,
    metres: Vec<f32>,
}

impl DriveField {
    /// The field of the drivable meshes of every chunk of a track.
    pub fn from_chunks(chunks: &[Kn5ChunkInput]) -> Self {
        let mut points: Vec<[f32; 2]> = Vec::new();
        for chunk in chunks {
            visit_meshes(&chunk.scene.root, &mut |mesh| {
                if physics_key(&mesh.name).is_some_and(|(key, _)| DRIVABLE_KEYS.contains(&key)) {
                    sample_triangles(mesh, &mut points);
                }
            });
        }
        Self::from_points(&points)
    }

    /// The field of the given points of the drivable ways, in the X-Z plane.
    pub fn from_points(points: &[[f32; 2]]) -> Self {
        let mut low = [f32::INFINITY; 2];
        let mut high = [f32::NEG_INFINITY; 2];
        for p in points {
            for k in 0..2 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
        }
        if points.is_empty() {
            return Self { origin: [0.0; 2], width: 0, height: 0, metres: Vec::new() };
        }
        let origin = [low[0] - FIELD_PAD_M, low[1] - FIELD_PAD_M];
        let width = ((high[0] - low[0] + 2.0 * FIELD_PAD_M) / FIELD_CELL_M) as usize + 1;
        let height = ((high[1] - low[1] + 2.0 * FIELD_PAD_M) / FIELD_CELL_M) as usize + 1;
        let mut metres = vec![f32::INFINITY; width * height];
        for p in points {
            let x = ((p[0] - origin[0]) / FIELD_CELL_M) as usize;
            let z = ((p[1] - origin[1]) / FIELD_CELL_M) as usize;
            metres[z * width + x] = 0.0;
        }
        // Two passes of a chamfer transform: every cell takes the best of its neighbours.
        let straight = FIELD_CELL_M;
        let diagonal = FIELD_CELL_M * std::f32::consts::SQRT_2;
        for z in 0..height {
            for x in 0..width {
                let at = z * width + x;
                let mut best = metres[at];
                if x > 0 {
                    best = best.min(metres[at - 1] + straight);
                }
                if z > 0 {
                    best = best.min(metres[at - width] + straight);
                    if x > 0 {
                        best = best.min(metres[at - width - 1] + diagonal);
                    }
                    if x + 1 < width {
                        best = best.min(metres[at - width + 1] + diagonal);
                    }
                }
                metres[at] = best;
            }
        }
        for z in (0..height).rev() {
            for x in (0..width).rev() {
                let at = z * width + x;
                let mut best = metres[at];
                if x + 1 < width {
                    best = best.min(metres[at + 1] + straight);
                }
                if z + 1 < height {
                    best = best.min(metres[at + width] + straight);
                    if x > 0 {
                        best = best.min(metres[at + width - 1] + diagonal);
                    }
                    if x + 1 < width {
                        best = best.min(metres[at + width + 1] + diagonal);
                    }
                }
                metres[at] = best;
            }
        }
        Self { origin, width, height, metres }
    }

    /// Distance (m) from `(x, z)` to the nearest drivable way, to the accuracy of the grid.
    pub fn distance(&self, x: f32, z: f32) -> f32 {
        let col = (x - self.origin[0]) / FIELD_CELL_M;
        let row = (z - self.origin[1]) / FIELD_CELL_M;
        if col < 0.0 || row < 0.0 || col as usize >= self.width || row as usize >= self.height {
            return FIELD_PAD_M;
        }
        self.metres[row as usize * self.width + col as usize]
    }

    /// Error (m) the visible surface may move by at a point; zero keeps the vertex where it is.
    fn tolerance(&self, position: [f32; 3]) -> f32 {
        // The grid is up to a cell and a half short of exact: that much is added to the radius
        // that nothing moves in.
        let distance = self.distance(position[0], position[2]);
        if distance <= UNTOUCHED_M + 1.5 * FIELD_CELL_M {
            return 0.0;
        }
        (distance * TOLERANCE_PER_M).min(TOLERANCE_MAX_M)
    }
}

/// Points of the triangles of a mesh, no further apart than the cell of the field.
fn sample_triangles(mesh: &Kn5Mesh, points: &mut Vec<[f32; 2]>) {
    for corners in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = corners.map(|i| {
            let p = mesh.vertices[i as usize].position;
            [p[0], p[2]]
        });
        let longest = [(a, b), (b, c), (c, a)]
            .iter()
            .map(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]))
            .fold(0.0_f32, f32::max);
        let steps = (longest / FIELD_CELL_M).ceil().clamp(1.0, 64.0) as usize;
        for i in 0..=steps {
            for j in 0..=steps - i {
                let (u, v) = (i as f32 / steps as f32, j as f32 / steps as f32);
                points.push([
                    a[0] + (b[0] - a[0]) * u + (c[0] - a[0]) * v,
                    a[1] + (b[1] - a[1]) * u + (c[1] - a[1]) * v,
                ]);
            }
        }
    }
}

fn visit_meshes(node: &Kn5Node, visit: &mut impl FnMut(&Kn5Mesh)) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                visit_meshes(child, visit);
            }
        }
        Kn5Node::Mesh(mesh) => {
            visit(mesh);
            for child in &mesh.children {
                visit_meshes(child, visit);
            }
        }
    }
}

/// What a mesh of a finished scene needs.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Keep,
    /// Ground the car can leave the road onto: physics and picture in one mesh.
    Ground,
    /// A plot wall the car hits, which is also what is seen of it.
    PlotWall,
    /// A rock skin or a bank of scenery, only ever seen.
    Scenery,
    /// Paint or wear lying on the asphalt, with the distance it is seen from.
    Overlay(u16),
}

fn kind_of(mesh: &Kn5Mesh) -> Kind {
    if !mesh.is_renderable || !mesh.is_visible || !mesh.children.is_empty() {
        return Kind::Keep;
    }
    let name = mesh.name.as_str();
    if let Some((key, rest)) = physics_key(name) {
        if key == "GRASS" {
            return Kind::Ground;
        }
        if key == "WALL" && rest.starts_with("tapia_") {
            return Kind::PlotWall;
        }
        return Kind::Keep;
    }
    if name.starts_with("ROCK_skin_") || name.starts_with("DECOR_bench_") {
        Kind::Scenery
    } else if name.starts_with("markings_") {
        Kind::Overlay(MARKINGS_LOD_OUT_M as u16)
    } else if name.starts_with("wear_") || name.starts_with("decals_") {
        Kind::Overlay(WEAR_LOD_OUT_M as u16)
    } else {
        Kind::Keep
    }
}

/// Lightens every mesh of a finished scene. Same scene and field, same result.
pub fn lighten_scene(scene: &mut Kn5Scene, field: &DriveField) {
    if field.metres.is_empty() {
        return;
    }
    lighten_node(&mut scene.root, field);
}

fn lighten_node(node: &mut Kn5Node, field: &DriveField) {
    let children = match node {
        Kn5Node::Dummy { children, .. } => children,
        Kn5Node::Mesh(mesh) => &mut mesh.children,
    };
    let old = std::mem::take(children);
    let mut kept: Vec<Kn5Node> = Vec::with_capacity(old.len());
    // Every mesh is treated alone: what a build writes in one file or in many is then the same
    // set of meshes, whatever the profile.
    let mut copies: Vec<Kn5Node> = Vec::new();
    for mut child in old {
        let kind = match &child {
            Kn5Node::Mesh(mesh) => kind_of(mesh),
            Kn5Node::Dummy { .. } => Kind::Keep,
        };
        let Kn5Node::Mesh(mesh) = &mut child else {
            lighten_node(&mut child, field);
            kept.push(child);
            continue;
        };
        match kind {
            Kind::Keep => {
                lighten_node(&mut child, field);
                if let Kn5Node::Mesh(mesh) = &mut child {
                    reach_from_nearest_house(mesh);
                }
                kept.push(child);
            }
            Kind::Ground | Kind::PlotWall => {
                let mut visual = mesh.clone();
                let collision = collision_copy(mesh);
                *mesh = collision;
                // A visible copy must never carry the physics prefix.
                visual.name = physics_key(&visual.name)
                    .map(|(key, rest)| format!("{key}_{rest}"))
                    .unwrap_or(visual.name);
                if kind == Kind::PlotWall {
                    plot_wall(&mut visual);
                    visual.lod_out = PLOT_WALL_LOD_OUT_M + visual.bounding_sphere().1;
                }
                kept.push(child);
                copies.push(Kn5Node::Mesh(visual));
            }
            Kind::Scenery => kept.push(child),
            Kind::Overlay(out) => {
                let out = f32::from(out);
                for mut part in cut_in_cells(mesh, OVERLAY_CELL_M) {
                    part.lod_out = out + part.bounding_sphere().1;
                    kept.push(Kn5Node::Mesh(part));
                }
            }
        }
    }
    kept.append(&mut copies);
    kept.par_iter_mut().for_each(|child| {
        let Kn5Node::Mesh(mesh) = child else {
            return;
        };
        // Plot walls are thinned by their own rule.
        if matches!(kind_of(mesh), Kind::Keep | Kind::Overlay(_)) && !mesh.name.starts_with("GRASS_") {
            return;
        }
        let (vertices, indices) =
            simplify(&mesh.vertices, &mesh.indices, &|p| field.tolerance(p));
        mesh.vertices = vertices;
        mesh.indices = indices;
        mesh.bounding_sphere = None;
    });
    kept.retain(|child| !matches!(child, Kn5Node::Mesh(mesh) if mesh.indices.is_empty() && mesh.children.is_empty()));
    *children = kept;
}

/// Houses are merged by material over a cell of the map, and their window is measured to the
/// centre of that node: without its radius a whole street leaves or enters the view while its
/// nearest house is hundreds of metres inside the range.
fn reach_from_nearest_house(mesh: &mut Kn5Mesh) {
    let house = ["bldg_", "roof_bldg_", "DECOR_bldg_"]
        .iter()
        .any(|prefix| mesh.name.starts_with(prefix));
    if house && mesh.lod_out > 0.0 {
        mesh.lod_out += mesh.bounding_sphere().1;
    }
}

/// The mesh the wheels and the body feel: every triangle, never drawn. Nothing reads its normals
/// or texture coordinates, so the vertices that share a place are one.
fn collision_copy(mesh: &Kn5Mesh) -> Kn5Mesh {
    let mut known: BTreeMap<[u32; 3], u32> = BTreeMap::new();
    let mut vertices = Vec::new();
    let indices = mesh
        .indices
        .iter()
        .map(|&i| {
            let position = mesh.vertices[i as usize].position;
            *known.entry(position.map(f32::to_bits)).or_insert_with(|| {
                vertices.push(Kn5Vertex::new(position, [0.0, 1.0, 0.0], [0.0, 0.0]));
                vertices.len() as u32 - 1
            })
        })
        .collect();
    let mut copy = Kn5Mesh::collision(mesh.name.clone(), vertices, indices, mesh.material_id);
    copy.layer = mesh.layer;
    copy
}

/// The triangles of a mesh by the cell their centre stands in.
fn cut_in_cells(mesh: &Kn5Mesh, cell_m: f32) -> Vec<Kn5Mesh> {
    let mut cells: BTreeMap<(i32, i32), Vec<[u32; 3]>> = BTreeMap::new();
    for corners in mesh.indices.as_chunks::<3>().0 {
        let mut centre = [0.0_f32; 2];
        for &i in corners {
            let p = mesh.vertices[i as usize].position;
            centre[0] += p[0] / 3.0;
            centre[1] += p[2] / 3.0;
        }
        cells
            .entry(((centre[0] / cell_m).floor() as i32, (centre[1] / cell_m).floor() as i32))
            .or_default()
            .push(*corners);
    }
    let count = cells.len();
    cells
        .into_iter()
        .map(|((x, z), triangles)| {
            let mut known: BTreeMap<u32, u32> = BTreeMap::new();
            let mut vertices = Vec::new();
            let indices = triangles
                .iter()
                .flatten()
                .map(|&i| {
                    *known.entry(i).or_insert_with(|| {
                        vertices.push(mesh.vertices[i as usize]);
                        vertices.len() as u32 - 1
                    })
                })
                .collect();
            let mut part = mesh.clone();
            if count > 1 {
                part.name = format!("{}_c{x}_{z}", mesh.name);
            }
            part.vertices = vertices;
            part.indices = indices;
            part.bounding_sphere = None;
            part
        })
        .collect()
}

/// The visible copy of a plot wall: the same stones with fewer faces.
///
/// The wall is laid in one metre boxes. Where two neighbours stand at the same height the two
/// ends between them are inside the wall, and a straight run of them is one box.
pub fn plot_wall(mesh: &mut Kn5Mesh) {
    let pieces = mesh.vertices.len() / PIECE_VERTICES;
    if mesh.vertices.len() % PIECE_VERTICES != 0 || mesh.indices.len() != pieces * 30 || pieces == 0
    {
        return;
    }
    let boxed = mesh
        .indices
        .iter()
        .enumerate()
        .all(|(k, &i)| i as usize / PIECE_VERTICES == k / 30);
    if !boxed {
        return;
    }
    // The winding of a quad follows its normal, so its corners may come in either order. They are
    // put back in the order they were laid before anything reads them.
    let outwards = faces_normal(&mesh.vertices[..4]);
    let mut laid = mesh.vertices.clone();
    for piece in laid.chunks_exact_mut(PIECE_VERTICES) {
        for quad in [0, 4, 12, 16] {
            let p = |k: usize| piece[quad + k].position;
            // The first edge of a face or an end runs along its foot, never straight up.
            if same_place(p(0), p(1)) {
                piece.swap(quad + 1, quad + 3);
            }
        }
        // The coping: left a, left b, right b, right a, found by where the faces stand.
        let corners = [piece[0].position, piece[1].position, piece[4].position, piece[5].position];
        let coping: Vec<Kn5Vertex> = corners
            .iter()
            .filter_map(|&at| piece[8..12].iter().find(|v| same_place(v.position, at)).copied())
            .collect();
        if coping.len() != 4 {
            return;
        }
        piece[8..12].copy_from_slice(&coping);
    }
    let vertices = &laid;
    let at = |piece: usize, k: usize| vertices[piece * PIECE_VERTICES + k].position;
    // Corners of a piece: left foot a, left foot b, right foot b, right foot a, and the top.
    let joined = |i: usize, j: usize| {
        same_place(at(i, 1), at(j, 0)) && same_place(at(i, 4), at(j, 5))
    };
    let top = |i: usize| at(i, 2)[1];
    let mut out: Vec<Kn5Vertex> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut quad = |mut corners: [Kn5Vertex; 4]| {
        if faces_normal(&corners) != outwards {
            corners.swap(1, 3);
        }
        let base = out.len() as u32;
        out.extend(corners);
        indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
    };
    let mut first = 0;
    while first < pieces {
        let mut last = first;
        while last + 1 < pieces
            && joined(last, last + 1)
            && (top(last + 1) - top(first)).abs() < 0.002
            && straight(&at, first, last + 1)
        {
            last += 1;
        }
        let v = |piece: usize, k: usize| vertices[piece * PIECE_VERTICES + k];
        // Left face, right face and coping of the whole run.
        quad([v(first, 0), v(last, 1), v(last, 2), v(first, 3)]);
        let (mut rb, mut ra, mut top_a, mut top_b) =
            (v(last, 4), v(first, 5), v(first, 6), v(last, 7));
        // The right face of a piece mirrors its stones; over a run they are laid as on the left,
        // so that one piece follows the next without a seam.
        rb.uv[0] = v(last, 1).uv[0];
        top_b.uv[0] = rb.uv[0];
        ra.uv[0] = v(first, 0).uv[0];
        top_a.uv[0] = ra.uv[0];
        quad([rb, ra, top_a, top_b]);
        quad([v(first, 8), v(last, 9), v(last, 10), v(first, 11)]);
        // The ends show only where the neighbour is lower, and only above it.
        for (piece, neighbour, quad_at) in [
            (first, first.checked_sub(1).filter(|&n| joined(n, first)), 12),
            (last, Some(last + 1).filter(|&n| n < pieces && joined(last, n)), 16),
        ] {
            let mut end = [0, 1, 2, 3].map(|k| v(piece, quad_at + k));
            if let Some(neighbour) = neighbour {
                let over = top(neighbour);
                if top(piece) - over < 0.002 {
                    continue;
                }
                // Raise the two feet of the end to the top of the neighbour.
                for (foot, head) in [(0, 3), (1, 2)] {
                    let span = end[head].position[1] - end[foot].position[1];
                    if span <= 0.0 {
                        continue;
                    }
                    let t = ((over - end[foot].position[1]) / span).clamp(0.0, 1.0);
                    end[foot].position[1] += span * t;
                    end[foot].uv[1] += (end[head].uv[1] - end[foot].uv[1]) * t;
                }
            }
            quad(end);
        }
        first = last + 1;
    }
    mesh.vertices = out;
    mesh.indices = indices;
    mesh.bounding_sphere = None;
}

/// Whether two corners of a wall stand on the same spot of the plan.
fn same_place(a: [f32; 3], b: [f32; 3]) -> bool {
    (a[0] - b[0]).abs() < 0.002 && (a[2] - b[2]).abs() < 0.002
}

/// Whether the first triangle of a quad is wound the way its normal points.
fn faces_normal(quad: &[Kn5Vertex]) -> bool {
    let [a, b, c] = [0, 1, 2].map(|k| quad[k].position);
    let (u, v) = ([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
    let cross = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    (0..3).map(|k| cross[k] * quad[0].normal[k]).sum::<f32>() >= 0.0
}

/// Whether the pieces `first..=last` of a wall can be one box: their faces on a straight line and
/// their footing still under the ground.
fn straight(at: &impl Fn(usize, usize) -> [f32; 3], first: usize, last: usize) -> bool {
    // Start and end corner of each long face of the run: left, then right.
    [(0, 1), (5, 4)].iter().all(|&(start, end)| {
        let from = at(first, start);
        let to = at(last, end);
        let along = [to[0] - from[0], to[2] - from[2]];
        let length = along[0].hypot(along[1]);
        if length < 1e-3 {
            return false;
        }
        (first..last).all(|piece| {
            let joint = at(piece, end);
            let offset = [joint[0] - from[0], joint[2] - from[2]];
            let across = (offset[0] * along[1] - offset[1] * along[0]).abs() / length;
            let t = (offset[0] * along[0] + offset[1] * along[1]) / (length * length);
            let footing = from[1] + (to[1] - from[1]) * t;
            // The footing is buried 45 cm: the straight one may run that much deeper or
            // shallower than the piece's own.
            across < 0.02 && footing - joint[1] < 0.35 && joint[1] - footing < 0.6
        })
    })
}

/// Physics meshes of a scene by name, with their triangle count: what a change of the picture
/// must not move.
pub fn collision_triangles(scene: &Kn5Scene) -> BTreeMap<String, usize> {
    let mut out = BTreeMap::new();
    visit_meshes(&scene.root, &mut |mesh| {
        if physics_key(&mesh.name).is_some() {
            *out.entry(mesh.name.clone()).or_insert(0) += mesh.indices.len() / 3;
        }
    });
    out
}

#[cfg(test)]
#[path = "lighten_tests.rs"]
mod tests;
