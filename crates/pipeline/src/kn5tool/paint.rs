// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! One geometry walk that paints a set of panels, and the LOD, frustum and shade decisions that go
//! with it.
//!
//! A track is painted by walking its `.kn5` files once: each mesh is culled against every panel
//! before its vertices are even decoded (that is what keeps a 1.5 GB track from being loaded), the
//! meshes any panel can see decide which textures are decoded, and each triangle of the visible
//! meshes is projected and painted into every panel that sees it.

use std::collections::{BTreeMap, HashMap, HashSet};

use terracorsa_ac_formats::kn5_walk::{
    walk_kn5_file, transform_direction, transform_point, Kn5MeshEntry, Kn5MeshVisit, Kn5Sink,
};
use terracorsa_ac_formats::{multiply, Kn5MaterialEntry, Kn5TextureEntry};

use super::budget::{self, Demand};
use super::raster::{
    paint_triangle, DetailLayers, MaterialShading, PaintMode, PaintTriangle, Panel, Sheet,
    TextureCache, TEXTURE_BUDGET_BYTES, TEXTURE_MAX_SIDE,
};
use super::scan::{ModelScan, SceneScan};
use super::Track;

/// The detail samplers of a multi-layer material and the multiplier of each.
const DETAIL_SLOTS: [(&str, &str); 4] = [
    ("txDetailR", "multR"),
    ("txDetailG", "multG"),
    ("txDetailB", "multB"),
    ("txDetailA", "multA"),
];

/// What a run of the painter did.
#[derive(Debug, Clone, Default)]
pub struct PaintReport {
    /// Triangles handed to the painter over every panel.
    pub painted_triangles: u64,
    /// Meshes the panels rejected before their geometry was read.
    pub culled_meshes: usize,
    /// Meshes whose geometry was read.
    pub read_meshes: usize,
    /// Textures the panels needed.
    pub textures: usize,
    /// Bytes of decoded pixels the cache held.
    pub texture_bytes: usize,
    /// Textures decoded smaller than usual so that all of them fit.
    pub reduced_textures: usize,
    /// Textures a visible mesh binds that could not be decoded: it shows as a flat colour.
    pub missing_textures: Vec<String>,
    /// Warnings from the walk.
    pub warnings: Vec<String>,
}

/// Paints every panel into its sheet, walking each `.kn5` of the track once.
///
/// The sheets are given already sized; each panel names the sheet it paints and the rectangle
/// inside it, which is what lays two tracks side by side in one image.
pub fn paint_track(
    track: &Track,
    scene: &SceneScan,
    sheets: &mut [Sheet],
    panels: &[Panel],
) -> Result<PaintReport, String> {
    let mut report = PaintReport::default();
    let demands = texture_demands(scene, panels);
    let plan = budget::plan(&demands, TEXTURE_MAX_SIDE, TEXTURE_BUDGET_BYTES);
    report.reduced_textures = plan.reduced;
    if plan.bytes > TEXTURE_BUDGET_BYTES {
        report.warnings.push(format!(
            "las texturas no caben ni al mínimo: {} MB",
            plan.bytes >> 20
        ));
    }
    let mut cache = TextureCache::new(plan.sides);
    for model in &scene.models {
        let Some(track_model) = track
            .models
            .iter()
            .find(|candidate| candidate.file == model.file)
        else {
            continue;
        };
        let visible = visible_names(model, panels);
        let needed = needed_textures(model, &visible);
        let stats = {
            let mut sink = PaintSink {
                matrix: track_model.matrix,
                panels,
                sheets,
                cache: &mut cache,
                visible: &visible,
                needed: &needed,
                report: &mut report,
            };
            walk_kn5_file(&model.path, &mut sink)
                .map_err(|error| format!("cannot read {}: {error}", model.path.display()))?
        };
        for warning in &stats.warnings {
            report.warnings.push(format!("{}: {warning}", model.file));
        }
        if let Some(stopped) = &stats.stopped {
            report.warnings.push(format!("{}: {stopped}", model.file));
        }
    }
    report.textures = cache.decoded_count();
    report.missing_textures = demands
        .keys()
        .filter(|name| cache.get(name).is_none())
        .cloned()
        .collect();
    if let Some(first) = report.missing_textures.first() {
        report.warnings.push(format!(
            "{} textura(s) sin pintar (salen de color liso), p. ej. {first}",
            report.missing_textures.len()
        ));
    }
    report.texture_bytes = cache.bytes();
    Ok(report)
}

/// Whether at least one panel could see a mesh node, keyed by mesh name so the answer is available
/// before the walk decodes the geometry.
fn visible_names(model: &ModelScan, panels: &[Panel]) -> HashMap<String, bool> {
    let mut visible: HashMap<String, bool> = HashMap::new();
    for mesh in &model.meshes {
        let entry = visible.entry(mesh.name.clone()).or_insert(false);
        if *entry || !mesh.is_drawn() {
            continue;
        }
        *entry = panels
            .iter()
            .any(|panel| panel_sees_sphere(panel, mesh.center, mesh.radius, mesh.lod_in, mesh.lod_out));
    }
    visible
}

/// Lower-case names of the textures the painter samples for a material: the diffuse one, the mask
/// and its detail layers.
fn sampled_textures(material: &Kn5MaterialEntry) -> Vec<String> {
    [material.diffuse_texture(), material.texture("txMask")]
        .into_iter()
        .chain(DETAIL_SLOTS.map(|(slot, _)| material.texture(slot)))
        .flatten()
        .map(str::to_ascii_lowercase)
        .collect()
}

/// Textures the painter samples for the visible meshes, keyed by lower-case name.
fn needed_textures(model: &ModelScan, visible: &HashMap<String, bool>) -> HashMap<String, bool> {
    let mut needed: HashMap<String, bool> = HashMap::new();
    for mesh in &model.meshes {
        if !mesh.is_drawn() || !visible.get(&mesh.name).copied().unwrap_or(false) {
            continue;
        }
        let Some(material) = model.material(mesh.material_id) else {
            continue;
        };
        for texture in sampled_textures(material) {
            needed.insert(texture, true);
        }
    }
    needed
}

/// Every texture the panels will sample, with its size and how close a camera gets to it.
fn texture_demands(scene: &SceneScan, panels: &[Panel]) -> BTreeMap<String, Demand> {
    let mut demands: BTreeMap<String, Demand> = BTreeMap::new();
    for model in &scene.models {
        let visible = visible_names(model, panels);
        for mesh in &model.meshes {
            if !mesh.is_drawn() || !visible.get(&mesh.name).copied().unwrap_or(false) {
                continue;
            }
            let Some(material) = model.material(mesh.material_id) else {
                continue;
            };
            let distance = panels
                .iter()
                .map(|panel| {
                    let d: [f32; 3] = std::array::from_fn(|i| mesh.center[i] - panel.eye[i]);
                    (dot(d, d).sqrt() - mesh.radius).max(0.0)
                })
                .fold(f32::INFINITY, f32::min);
            for name in sampled_textures(material) {
                let (width, height) = model
                    .textures
                    .iter()
                    .find(|texture| texture.name.eq_ignore_ascii_case(&name))
                    .and_then(|texture| texture.kind.size())
                    .map_or((TEXTURE_MAX_SIDE, TEXTURE_MAX_SIDE), |(w, h)| {
                        (w as usize, h as usize)
                    });
                let demand = demands.entry(name).or_insert(Demand {
                    width,
                    height,
                    distance,
                });
                demand.distance = demand.distance.min(distance);
            }
        }
    }
    demands
}

/// Whether a panel's frustum reaches a sphere, with the LOD window of the mesh taken into account.
pub fn panel_sees_sphere(
    panel: &Panel,
    center: [f32; 3],
    radius: f32,
    lod_in: f32,
    lod_out: f32,
) -> bool {
    let d = [
        center[0] - panel.eye[0],
        center[1] - panel.eye[1],
        center[2] - panel.eye[2],
    ];
    let depth = dot(d, panel.forward);
    if depth + radius < 0.15 {
        return false;
    }
    let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if !panel.is_map {
        if lod_out > 0.0 && distance - radius > lod_out {
            return false;
        }
        if lod_in > 0.0 && distance + radius < lod_in {
            return false;
        }
    }
    // Half extents of the frustum at the depth of the sphere, with a margin of one radius.
    let depth = depth.max(0.15);
    let half_height = depth * (panel.height as f32 * 0.5) / panel.focal;
    let half_width = half_height * (panel.width as f32 / panel.height.max(1) as f32);
    let x = dot(d, panel.right).abs();
    let y = dot(d, panel.up).abs();
    let margin = radius * 1.5 + 0.5;
    x <= half_width + margin && y <= half_height + margin
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

struct PaintSink<'a> {
    matrix: [f32; 16],
    panels: &'a [Panel],
    sheets: &'a mut [Sheet],
    cache: &'a mut TextureCache,
    visible: &'a HashMap<String, bool>,
    needed: &'a HashMap<String, bool>,
    report: &'a mut PaintReport,
}

impl Kn5Sink for PaintSink<'_> {
    fn wants_texture_data(&mut self, _index: usize, texture: &Kn5TextureEntry) -> bool {
        self.needed.contains_key(&texture.name.to_ascii_lowercase())
            && texture.kind.is_decodable()
            && self.cache.wants(&texture.name)
    }

    fn texture_data(&mut self, _index: usize, texture: &Kn5TextureEntry, bytes: &[u8]) {
        self.cache.insert(&texture.name, bytes);
    }

    fn wants_geometry(&mut self, name: &str, entry: &Kn5MeshEntry) -> bool {
        // The preview carries the vertex count only; the index count comes after the vertices.
        entry.vertices >= 3 && self.visible.get(name).copied().unwrap_or(false)
    }

    fn mesh(&mut self, mesh: &Kn5MeshVisit<'_>) {
        if mesh.indices.len() < 3 {
            return;
        }
        let world = multiply(&self.matrix, &mesh.world);
        let center = transform_point(&world, mesh.entry.sphere_center);
        let radius = mesh.entry.sphere_radius * matrix_scale(&world);
        let shading = MaterialShading::of(mesh.material);
        let texture = mesh
            .material
            .and_then(|material: &Kn5MaterialEntry| material.diffuse_texture())
            .and_then(|name| self.cache.get(name));
        let detail = mesh.material.and_then(|material| {
            let mask = self.cache.get(material.texture("txMask")?)?;
            let layers = DETAIL_SLOTS.map(|(slot, mult)| {
                let layer = self.cache.get(material.texture(slot)?)?;
                Some((layer, material.property(mult).unwrap_or(1.0).max(1.0)))
            });
            Some(DetailLayers { mask, layers })
        });
        self.report.read_meshes += 1;
        let mut any = false;
        for panel in self.panels {
            if !panel_sees_sphere(panel, center, radius, mesh.entry.lod_in, mesh.entry.lod_out) {
                continue;
            }
            any = true;
            paint_mesh(
                self.sheets,
                self.report,
                panel,
                mesh,
                &world,
                &shading,
                texture,
                detail.as_ref(),
            );
        }
        if !any {
            self.report.culled_meshes += 1;
        }
    }
}

/// Projects and paints one mesh into one panel.
fn paint_mesh(
    sheets: &mut [Sheet],
    report: &mut PaintReport,
    panel: &Panel,
    mesh: &Kn5MeshVisit<'_>,
    world: &[f32; 16],
    shading: &MaterialShading,
    texture: Option<&super::raster::Texture>,
    detail: Option<&DetailLayers<'_>>,
) {
    // World positions, normals and shades once; the panels only differ in the camera.
    let positions: Vec<[f32; 3]> = mesh
        .positions
        .iter()
        .map(|position| transform_point(world, *position))
        .collect();
    let shades: Vec<f32> = mesh
        .normals
        .iter()
        .map(|normal| shading.shade(transform_direction(world, *normal)))
        .collect();
    let cam: Vec<[f32; 3]> = positions
        .iter()
        .map(|position| panel.to_camera(*position))
        .collect();
    let texels = texture.map(|texture| texture.width as f32 * texture.height as f32);
    let base = shading.flat_colour();
    let sheet = &mut sheets[panel.sheet];
    let mut painted = 0_u64;
    for triangle in mesh.indices.chunks_exact(3) {
        let (i0, i1, i2) = (
            triangle[0] as usize,
            triangle[1] as usize,
            triangle[2] as usize,
        );
        let density = if panel.mode == PaintMode::TexelDensity {
            texel_density_of(mesh, world, i0, i1, i2, texels)
        } else {
            None
        };
        let triangle = PaintTriangle {
            cam: [cam[i0], cam[i1], cam[i2]],
            uv: [mesh.uvs[i0], mesh.uvs[i1], mesh.uvs[i2]],
            shade: [shades[i0], shades[i1], shades[i2]],
            emissive: shading.emissive,
            density,
            texture,
            base,
            alpha_cut: shading.alpha_cut,
            blend: shading.blend,
            detail,
            // The same ratio as the metres per texel, with a texture of one texel.
            uv_per_m: detail
                .and_then(|_| texel_density_of(mesh, world, i0, i1, i2, Some(1.0)))
                .map_or(0.0, |metres_per_uv| 1.0 / metres_per_uv),
        };
        if paint_triangle(sheet, panel, &triangle) {
            painted += 1;
        }
    }
    report.painted_triangles += painted;
}

/// Metres per texel of one triangle, from its world area and its UV area.
fn texel_density_of(
    mesh: &Kn5MeshVisit<'_>,
    world: &[f32; 16],
    i0: usize,
    i1: usize,
    i2: usize,
    texels: Option<f32>,
) -> Option<f32> {
    let texels = texels?;
    let a = transform_point(world, mesh.positions[i0]);
    let b = transform_point(world, mesh.positions[i1]);
    let c = transform_point(world, mesh.positions[i2]);
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let cross = [
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    ];
    let world_area =
        0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
    let uv = (mesh.uvs[i0], mesh.uvs[i1], mesh.uvs[i2]);
    let uv_area = 0.5
        * ((uv.1[0] - uv.0[0]) * (uv.2[1] - uv.0[1]) - (uv.1[1] - uv.0[1]) * (uv.2[0] - uv.0[0]))
            .abs();
    if uv_area <= 1e-12 || world_area <= 0.0 || texels <= 0.0 {
        return None;
    }
    Some((world_area / (uv_area * texels)).sqrt())
}

fn matrix_scale(m: &[f32; 16]) -> f32 {
    let axis = |x: f32, y: f32, z: f32| (x * x + y * y + z * z).sqrt();
    axis(m[0], m[1], m[2])
        .max(axis(m[4], m[5], m[6]))
        .max(axis(m[8], m[9], m[10]))
}

/// Textures the panels of a run will ask for, for the report of a dry run.
pub fn needed_texture_names(scene: &SceneScan, panels: &[Panel]) -> HashSet<String> {
    let mut names = HashSet::new();
    for model in &scene.models {
        let visible = visible_names(model, panels);
        for name in needed_textures(model, &visible).keys() {
            names.insert(name.clone());
        }
    }
    names
}
