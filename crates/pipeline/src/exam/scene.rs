// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! What the examination looks at: the AI line resampled every metre and the triangles of the
//! track that lie near it, each tagged with what its mesh is.

use std::path::Path;

use terracorsa_ac_formats::kn5_walk::{
    transform_direction, transform_point, walk_kn5_file, Kn5MeshEntry, Kn5MeshVisit, Kn5Sink, Kn5TextureEntry,
};
use terracorsa_ac_formats::{multiply, Kn5MaterialEntry};

use crate::grid_hash::GridMap;
use crate::kn5tool::raster::MaterialShading;
use crate::kn5tool::Track;

/// Triangles further than this from the line, in plan, are not kept.
pub const REACH_M: f32 = 22.0;
/// Cell of the triangle grid.
const CELL_M: f32 = 2.0;
/// Distance between two stations of the line.
pub const STATION_M: f32 = 1.0;
/// Half-width assumed when the line does not say.
const DEFAULT_HALF_M: f32 = 3.5;

/// What a mesh is, read from its name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// Drivable physics surface: carriageway, shoulder, paving, kerb.
    Road,
    /// Physics ground that is not the road.
    Ground,
    /// Physics wall of masonry: stone wall, terrace step, parapet.
    Masonry,
    /// Any other physics wall: barrier, gantry leg, pole, tree trunk.
    Barrier,
    /// Visual rock skin over the ground.
    Skin,
    /// Loose boulders.
    Rock,
    /// Tree cards.
    Tree,
    /// Tufts, bushes and ground cover.
    Clutter,
    Building,
    /// Signs, posts, guardrail beams, bales, cones, parked cars.
    Furniture,
    Marking,
    /// Decals and wear painted over the road.
    Flat,
    Water,
}

impl Class {
    /// Surfaces something can stand on or the driver sees as ground.
    pub fn is_ground_like(self) -> bool {
        matches!(
            self,
            Class::Road | Class::Ground | Class::Skin | Class::Building | Class::Water
        )
    }

    /// Physics meshes: a car collides with them.
    pub fn is_solid(self) -> bool {
        matches!(
            self,
            Class::Road | Class::Ground | Class::Masonry | Class::Barrier
        )
    }
}

/// The class of the mesh called `name`, `None` for meshes the examination ignores.
pub fn classify(name: &str) -> Option<Class> {
    let digits = name.len() - name.trim_start_matches(|c: char| c.is_ascii_digit()).len();
    let rest = &name[digits..];
    let lower = rest.to_ascii_lowercase();
    if digits > 0 {
        if lower.starts_with("wall") {
            if lower.contains("tree") {
                return Some(Class::Barrier);
            }
            const MASONRY: [&str; 9] = [
                "tapia", "step", "parapet", "rubble", "stone", "field", "muralla", "retaining",
                "acequia",
            ];
            // A bridge carries a road: it is never a wall that holds nothing.
            if !lower.contains("bridge") && MASONRY.iter().any(|key| lower.contains(key)) {
                return Some(Class::Masonry);
            }
            return Some(Class::Barrier);
        }
        if ["road", "dirt", "gravel", "sand", "pavement", "kerb"]
            .iter()
            .any(|key| lower.starts_with(key))
        {
            return Some(Class::Road);
        }
        return Some(Class::Ground);
    }
    if lower.starts_with("land_") || lower.starts_with("ac_") {
        return None;
    }
    // The far levels of a tree are only drawn from a distance.
    if let Some((_, level)) = lower.rsplit_once("_lod") {
        if level.parse::<u32>().is_ok_and(|level| level > 0) {
            return None;
        }
    }
    // The ground as it is drawn, when the ground driven on is a mesh of its own.
    Some(if lower.starts_with("grass_") {
        Class::Ground
    } else if lower.starts_with("tree_") {
        Class::Tree
    } else if lower.starts_with("clutter") {
        Class::Clutter
    } else if lower.starts_with("rock_skin") {
        Class::Skin
    } else if lower.starts_with("rock") {
        Class::Rock
    } else if lower.starts_with("bldg") {
        Class::Building
    } else if lower.starts_with("markings") {
        Class::Marking
    } else if lower.starts_with("decals") || lower.starts_with("wear") {
        Class::Flat
    } else if lower.starts_with("water") {
        Class::Water
    } else {
        Class::Furniture
    })
}

/// One mesh that left triangles near the line.
#[derive(Debug, Clone)]
pub struct MeshInfo {
    pub name: String,
    pub class: Class,
    /// Whether the game draws it.
    pub visible: bool,
    /// Index into [`Scene::textures`] of its diffuse texture.
    pub texture: Option<usize>,
    /// Material name, which tells the painted boards apart.
    pub material: String,
    /// Whether the shader adds tiled detail over the diffuse texture.
    pub detail: bool,
    /// Mean light level of the surface under the sun of the check renders.
    pub light: f32,
}

/// One triangle near the line.
#[derive(Debug, Clone, Copy)]
pub struct Tri {
    pub p: [[f32; 3]; 3],
    pub uv: [[f32; 2]; 3],
    pub mesh: u32,
}

impl Tri {
    pub fn centre(&self) -> [f32; 3] {
        let [a, b, c] = self.p;
        std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.0)
    }

    /// Unit normal of the winding, and the area.
    pub fn normal_area(&self) -> ([f32; 3], f32) {
        let [a, b, c] = self.p;
        let u = sub(b, a);
        let v = sub(c, a);
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len < 1e-9 {
            ([0.0, 1.0, 0.0], 0.0)
        } else {
            (n.map(|c| c / len), len * 0.5)
        }
    }

    /// Height over `(x, z)`, `None` outside the plan of the triangle.
    pub fn height_at(&self, x: f32, z: f32) -> Option<f32> {
        let [a, b, c] = self.p;
        let det = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
        if det.abs() < 1e-7 {
            return None;
        }
        let l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / det;
        let l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / det;
        let l3 = 1.0 - l1 - l2;
        const EPS: f32 = -1e-3;
        (l1 >= EPS && l2 >= EPS && l3 >= EPS).then(|| l1 * a[1] + l2 * b[1] + l3 * c[1])
    }
}

pub fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// One station of the line.
#[derive(Debug, Clone, Copy)]
pub struct Station {
    pub p: [f32; 3],
    /// Unit heading in plan, `(x, z)`.
    pub dir: [f32; 2],
    /// Distance to the road edge on each side.
    pub left: f32,
    pub right: f32,
}

impl Station {
    /// Unit vector to the right of the heading, in plan.
    pub fn right_vec(&self) -> [f32; 2] {
        [-self.dir[1], self.dir[0]]
    }

    /// Point `offset` metres to the right (negative: left), at the height of the line.
    pub fn beside(&self, offset: f32) -> [f32; 3] {
        let r = self.right_vec();
        [
            self.p[0] + r[0] * offset,
            self.p[1],
            self.p[2] + r[1] * offset,
        ]
    }

    /// Half-width of the road on the side of `offset`.
    pub fn half(&self, offset: f32) -> f32 {
        if offset < 0.0 {
            self.left
        } else {
            self.right
        }
    }
}

/// Luminance thumbnail of a diffuse texture.
#[derive(Debug, Clone)]
pub struct Texture {
    /// Size of the texture in the file.
    pub size: (usize, usize),
    pub thumb: (usize, usize),
    pub lum: Vec<u8>,
    /// Which texels of the thumbnail are not cut out; empty when all of them count.
    pub solid: Vec<bool>,
}

impl Texture {
    pub fn at(&self, u: f32, v: f32) -> u8 {
        let (w, h) = self.thumb;
        if w == 0 || h == 0 {
            return 255;
        }
        self.lum[self.index(u, v)]
    }

    fn index(&self, u: f32, v: f32) -> usize {
        let (w, h) = self.thumb;
        let x = ((u.rem_euclid(1.0)) * w as f32) as usize % w;
        let y = ((v.rem_euclid(1.0)) * h as f32) as usize % h;
        y * w + x
    }

    /// The luminance at `(u, v)`, `None` where the texture is cut out.
    pub fn opaque_at(&self, u: f32, v: f32) -> Option<u8> {
        if self.lum.is_empty() {
            return None;
        }
        let i = self.index(u, v);
        self.solid.get(i).copied().unwrap_or(true).then(|| self.lum[i])
    }
}

/// The line and the triangles around it.
pub struct Scene {
    pub stations: Vec<Station>,
    pub meshes: Vec<MeshInfo>,
    pub tris: Vec<Tri>,
    pub textures: Vec<Texture>,
    grid: GridMap<(i32, i32), Vec<u32>>,
    near: GridMap<(i32, i32), Vec<u32>>,
}

/// Cell of the coarse index of stations.
const NEAR_CELL_M: f32 = 8.0;

fn cell(v: f32, size: f32) -> i32 {
    (v / size).floor() as i32
}

/// Stations every metre along `points`, with the side distances of the nearest point.
fn resample(points: &[[f32; 3]], sides: &[(f32, f32)]) -> Vec<Station> {
    let mut out: Vec<([f32; 3], usize)> = Vec::new();
    let mut walked = 0.0_f64;
    let mut next = 0.0_f64;
    for (i, pair) in points.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let len = f64::from((b[0] - a[0]).hypot(b[2] - a[2]));
        if !(len > 1e-6) {
            continue;
        }
        while next <= walked + len {
            let t = ((next - walked) / len) as f32;
            out.push((std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t), i));
            next += f64::from(STATION_M);
        }
        walked += len;
    }
    (0..out.len())
        .map(|i| {
            let a = out[i.saturating_sub(2)].0;
            let b = out[(i + 2).min(out.len() - 1)].0;
            let (dx, dz) = (b[0] - a[0], b[2] - a[2]);
            let len = dx.hypot(dz).max(1e-6);
            let (p, source) = out[i];
            let (left, right) = sides
                .get(source)
                .copied()
                .filter(|(l, r)| *l > 0.5 && *r > 0.5)
                .unwrap_or((DEFAULT_HALF_M, DEFAULT_HALF_M));
            Station {
                p,
                dir: [dx / len, dz / len],
                left: left.clamp(1.5, 8.0),
                right: right.clamp(1.5, 8.0),
            }
        })
        .collect()
}

impl Scene {
    /// An empty scene over a line; `sides` are the edge distances of each of `points`.
    pub fn new(points: &[[f32; 3]], sides: &[(f32, f32)]) -> Self {
        let stations = resample(points, sides);
        let mut near: GridMap<(i32, i32), Vec<u32>> = GridMap::default();
        for (i, s) in stations.iter().enumerate() {
            near.entry((cell(s.p[0], NEAR_CELL_M), cell(s.p[2], NEAR_CELL_M)))
                .or_default()
                .push(i as u32);
        }
        Self {
            stations,
            meshes: Vec::new(),
            tris: Vec::new(),
            textures: Vec::new(),
            grid: GridMap::default(),
            near,
        }
    }

    /// Whether any station may be within [`REACH_M`] of the box.
    fn close_to_line(&self, min: [f32; 2], max: [f32; 2]) -> bool {
        let reach = (REACH_M / NEAR_CELL_M).ceil() as i32;
        let (x0, x1) = (cell(min[0], NEAR_CELL_M), cell(max[0], NEAR_CELL_M));
        let (z0, z1) = (cell(min[1], NEAR_CELL_M), cell(max[1], NEAR_CELL_M));
        if (x1 - x0) > 60 || (z1 - z0) > 60 {
            return false;
        }
        (x0 - reach..=x1 + reach)
            .any(|x| (z0 - reach..=z1 + reach).any(|z| self.near.contains_key(&(x, z))))
    }

    /// Adds one mesh, keeping the triangles near the line.
    pub fn add_mesh(
        &mut self,
        info: MeshInfo,
        positions: &[[f32; 3]],
        uvs: &[[f32; 2]],
        indices: &[u32],
    ) {
        if positions.is_empty() {
            return;
        }
        let mut min = [f32::INFINITY; 2];
        let mut max = [f32::NEG_INFINITY; 2];
        for p in positions {
            min = [min[0].min(p[0]), min[1].min(p[2])];
            max = [max[0].max(p[0]), max[1].max(p[2])];
        }
        // A big mesh is judged triangle by triangle.
        if max[0] - min[0] < 400.0 && max[1] - min[1] < 400.0 && !self.close_to_line(min, max) {
            return;
        }
        let mesh = self.meshes.len() as u32;
        let before = self.tris.len();
        for face in indices.chunks_exact(3) {
            let p = [face[0], face[1], face[2]].map(|i| positions[i as usize]);
            if p.iter().flatten().any(|c| !c.is_finite()) {
                continue;
            }
            let lo = [
                p[0][0].min(p[1][0]).min(p[2][0]),
                p[0][2].min(p[1][2]).min(p[2][2]),
            ];
            let hi = [
                p[0][0].max(p[1][0]).max(p[2][0]),
                p[0][2].max(p[1][2]).max(p[2][2]),
            ];
            if !self.close_to_line(lo, hi) {
                continue;
            }
            let uv = [face[0], face[1], face[2]]
                .map(|i| uvs.get(i as usize).copied().unwrap_or([0.0, 0.0]));
            let index = self.tris.len() as u32;
            self.tris.push(Tri { p, uv, mesh });
            for x in cell(lo[0], CELL_M)..=cell(hi[0], CELL_M) {
                for z in cell(lo[1], CELL_M)..=cell(hi[1], CELL_M) {
                    self.grid.entry((x, z)).or_default().push(index);
                }
            }
        }
        if self.tris.len() > before {
            self.meshes.push(info);
        }
    }

    pub fn mesh_of(&self, tri: &Tri) -> &MeshInfo {
        &self.meshes[tri.mesh as usize]
    }

    pub fn class_of(&self, tri: u32) -> Class {
        self.meshes[self.tris[tri as usize].mesh as usize].class
    }

    /// Triangles listed in the cell of `(x, z)`.
    pub fn cell_tris(&self, x: f32, z: f32) -> &[u32] {
        self.grid
            .get(&(cell(x, CELL_M), cell(z, CELL_M)))
            .map_or(&[], Vec::as_slice)
    }

    /// Triangles of the cells the box touches, each once, in the order they were added.
    pub fn box_tris(&self, min: [f32; 2], max: [f32; 2], out: &mut Vec<u32>) {
        out.clear();
        for x in cell(min[0], CELL_M)..=cell(max[0], CELL_M) {
            for z in cell(min[1], CELL_M)..=cell(max[1], CELL_M) {
                if let Some(list) = self.grid.get(&(x, z)) {
                    out.extend_from_slice(list);
                }
            }
        }
        out.sort_unstable();
        out.dedup();
    }

    /// The highest surface at `(x, z)` not above `ceiling` among the classes `keep` accepts.
    pub fn top(
        &self,
        x: f32,
        z: f32,
        ceiling: f32,
        keep: impl Fn(Class) -> bool,
    ) -> Option<(f32, u32)> {
        let mut best: Option<(f32, u32)> = None;
        for &i in self.cell_tris(x, z) {
            let tri = &self.tris[i as usize];
            if !keep(self.meshes[tri.mesh as usize].class) {
                continue;
            }
            if let Some(y) = tri.height_at(x, z) {
                if y <= ceiling && best.is_none_or(|(b, _)| y > b) {
                    best = Some((y, i));
                }
            }
        }
        best
    }

    /// Whether the segment from `a` to `b` crosses a triangle `keep` accepts.
    pub fn blocked(&self, a: [f32; 3], b: [f32; 3], keep: impl Fn(&MeshInfo) -> bool) -> bool {
        let dir = sub(b, a);
        let len = dir[0].hypot(dir[2]);
        let steps = (len / CELL_M).ceil().max(1.0) as usize;
        let mut cells: Vec<(i32, i32)> = Vec::with_capacity(steps * 4);
        for k in 0..steps {
            let p = |t: f32| [a[0] + dir[0] * t, a[2] + dir[2] * t];
            let (s, e) = (p(k as f32 / steps as f32), p((k + 1) as f32 / steps as f32));
            for x in cell(s[0].min(e[0]), CELL_M)..=cell(s[0].max(e[0]), CELL_M) {
                for z in cell(s[1].min(e[1]), CELL_M)..=cell(s[1].max(e[1]), CELL_M) {
                    cells.push((x, z));
                }
            }
        }
        cells.sort_unstable();
        cells.dedup();
        cells.iter().any(|c| {
            self.grid.get(c).is_some_and(|list| {
                list.iter().any(|&i| {
                    let tri = &self.tris[i as usize];
                    keep(&self.meshes[tri.mesh as usize]) && segment_hits(a, dir, &tri.p)
                })
            })
        })
    }

    /// The station nearest `(x, z)` within [`REACH_M`], with the offset to its right.
    pub fn nearest(&self, x: f32, z: f32) -> Option<(usize, f32)> {
        let reach = (REACH_M / NEAR_CELL_M).ceil() as i32;
        let (cx, cz) = (cell(x, NEAR_CELL_M), cell(z, NEAR_CELL_M));
        let mut best: Option<(f32, usize)> = None;
        for gx in cx - reach..=cx + reach {
            for gz in cz - reach..=cz + reach {
                for &i in self.near.get(&(gx, gz)).map_or(&[][..], Vec::as_slice) {
                    let s = &self.stations[i as usize];
                    let d = (s.p[0] - x).hypot(s.p[2] - z);
                    if best.is_none_or(|(b, j)| d < b || (d == b && (i as usize) < j)) {
                        best = Some((d, i as usize));
                    }
                }
            }
        }
        best.map(|(_, i)| {
            let s = &self.stations[i];
            let r = s.right_vec();
            (i, (x - s.p[0]) * r[0] + (z - s.p[2]) * r[1])
        })
    }
}

/// Möller–Trumbore over the segment `origin + t * dir`, `t` in `0..=1`, both faces.
fn segment_hits(origin: [f32; 3], dir: [f32; 3], p: &[[f32; 3]; 3]) -> bool {
    let cross = |a: [f32; 3], b: [f32; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let e1 = sub(p[1], p[0]);
    let e2 = sub(p[2], p[0]);
    let h = cross(dir, e2);
    let det = dot(e1, h);
    if det.abs() < 1e-9 {
        return false;
    }
    let s = sub(origin, p[0]);
    let u = dot(s, h) / det;
    if !(-1e-4..=1.0001).contains(&u) {
        return false;
    }
    let q = cross(s, e1);
    let v = dot(dir, q) / det;
    if v < -1e-4 || u + v > 1.0001 {
        return false;
    }
    (0.0..=1.0).contains(&(dot(e2, q) / det))
}

/// What one walk over a file hands to the scene.
struct SceneSink<'a> {
    scene: &'a mut Scene,
    matrix: [f32; 16],
    /// Diffuse texture names in the order they were first met, for the second walk.
    wanted: &'a mut Vec<(usize, String)>,
    file: usize,
}

impl Kn5Sink for SceneSink<'_> {
    fn wants_geometry(&mut self, name: &str, entry: &Kn5MeshEntry) -> bool {
        entry.lod_in <= 0.0 && classify(name).is_some()
    }

    fn mesh(&mut self, visit: &Kn5MeshVisit<'_>) {
        let Some(class) = classify(visit.name) else {
            return;
        };
        let world = multiply(&self.matrix, &visit.world);
        let positions: Vec<[f32; 3]> = visit
            .positions
            .iter()
            .map(|&p| transform_point(&world, p))
            .collect();
        let texture_name = visit
            .material
            .and_then(Kn5MaterialEntry::diffuse_texture)
            .map(str::to_ascii_lowercase);
        let texture = match texture_name {
            Some(name) if matches!(class, Class::Ground | Class::Skin | Class::Tree | Class::Clutter) => Some(
                self.wanted
                    .iter()
                    .position(|(file, n)| *file == self.file && *n == name)
                    .unwrap_or_else(|| {
                        self.wanted.push((self.file, name));
                        self.wanted.len() - 1
                    }),
            ),
            _ => None,
        };
        let shading = MaterialShading::of(visit.material);
        let light = if class == Class::Tree && !visit.normals.is_empty() {
            let sum: f32 = visit
                .normals
                .iter()
                .map(|&n| shading.shade(transform_direction(&world, n)))
                .sum();
            sum / visit.normals.len() as f32
        } else {
            1.0
        };
        let detail = visit.material.is_some_and(|m| {
            m.shader.to_ascii_lowercase().contains("multilayer")
                || m.mappings.iter().any(|t| t.name.starts_with("txDetail"))
        });
        let info = MeshInfo {
            detail,
            light,
            name: visit.name.to_string(),
            class,
            visible: visit.entry.is_visible && visit.entry.is_renderable,
            texture,
            material: visit.material.map(|m| m.name.clone()).unwrap_or_default(),
        };
        self.scene
            .add_mesh(info, &positions, visit.uvs, visit.indices);
    }
}

/// The second walk: the textures the ground near the line binds.
struct TextureSink<'a> {
    wanted: &'a [(usize, String)],
    file: usize,
    textures: &'a mut [Texture],
}

impl TextureSink<'_> {
    fn slot(&self, name: &str) -> Option<usize> {
        self.wanted
            .iter()
            .position(|(file, n)| *file == self.file && n.eq_ignore_ascii_case(name))
    }
}

impl Kn5Sink for TextureSink<'_> {
    fn wants_texture_data(&mut self, _index: usize, texture: &Kn5TextureEntry) -> bool {
        self.slot(&texture.name).is_some()
    }

    fn texture_data(&mut self, _index: usize, texture: &Kn5TextureEntry, bytes: &[u8]) {
        let Some(slot) = self.slot(&texture.name) else {
            return;
        };
        let Ok((w, h, pixels)) = terracorsa_ac_formats::decode_image_rgba8(bytes) else {
            return;
        };
        let (w, h) = (w as usize, h as usize);
        let (tw, th) = (w.min(256), h.min(256));
        let mut lum = Vec::with_capacity(tw * th);
        let mut solid = Vec::with_capacity(tw * th);
        for y in 0..th {
            for x in 0..tw {
                let i = ((y * h / th) * w + x * w / tw) * 4;
                let v = 299 * u32::from(pixels[i])
                    + 587 * u32::from(pixels[i + 1])
                    + 114 * u32::from(pixels[i + 2]);
                lum.push((v / 1000) as u8);
                solid.push(pixels[i + 3] >= 128);
            }
        }
        self.textures[slot] = Texture {
            size: (w, h),
            thumb: (tw, th),
            lum,
            solid,
        };
    }
}

/// Reads the scene of a track folder.
pub fn load(track: &Track, sides: &[(f32, f32)]) -> Result<Scene, String> {
    if track.ai.len() < 2 {
        return Err(format!("{}: no ai/fast_lane.ai to walk", track.dir.display()));
    }
    let mut scene = Scene::new(&track.ai, sides);
    let mut wanted = Vec::new();
    let near_models: Vec<(usize, &crate::kn5tool::TrackModel)> = track
        .models
        .iter()
        .enumerate()
        .filter(|(_, m)| !m.file.to_ascii_lowercase().contains("_far"))
        .collect();
    let error = |path: &Path, e: &dyn std::fmt::Display| format!("cannot read {}: {e}", path.display());
    for &(file, model) in &near_models {
        let mut sink = SceneSink {
            scene: &mut scene,
            matrix: model.matrix,
            wanted: &mut wanted,
            file,
        };
        walk_kn5_file(&model.path, &mut sink).map_err(|e| error(&model.path, &e))?;
    }
    scene.textures = vec![
        Texture {
            size: (0, 0),
            thumb: (0, 0),
            lum: Vec::new(),
            solid: Vec::new(),
        };
        wanted.len()
    ];
    for &(file, model) in &near_models {
        if !wanted.iter().any(|(f, _)| *f == file) {
            continue;
        }
        let mut sink = TextureSink {
            wanted: &wanted,
            file,
            textures: &mut scene.textures,
        };
        walk_kn5_file(&model.path, &mut sink).map_err(|e| error(&model.path, &e))?;
    }
    Ok(scene)
}
