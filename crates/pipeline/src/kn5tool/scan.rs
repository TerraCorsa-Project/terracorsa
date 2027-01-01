// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Structure of a track, read from its `.kn5` files without decoding any geometry.
//!
//! This is the cheap pass `kn5 info` is built on and the index the painter and the metrics use:
//! version, texture table, material table, and every node with its accumulated transform, mesh
//! counts, flags and bounding sphere. Vertices are skipped over, so a two-gigabyte track is
//! indexed in a couple of seconds.

use std::collections::BTreeMap;
use std::path::PathBuf;

use serde::Serialize;
use terracorsa_ac_formats::kn5_walk::{
    walk_kn5_file, Kn5MaterialEntry, Kn5MeshEntry, Kn5NodeEntry, Kn5Sink, Kn5TextureEntry,
    Kn5WalkStats,
};
use terracorsa_ac_formats::{multiply, transform_point};

use super::Track;

/// Axis-aligned box in the frame of the track.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Bounds {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl Bounds {
    pub fn empty() -> Self {
        Self {
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        }
    }

    pub fn is_empty(&self) -> bool {
        self.min[0] > self.max[0]
    }

    pub fn extend(&mut self, point: [f32; 3]) {
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(point[axis]);
            self.max[axis] = self.max[axis].max(point[axis]);
        }
    }

    pub fn union(&mut self, other: &Bounds) {
        if !other.is_empty() {
            self.extend(other.min);
            self.extend(other.max);
        }
    }

    pub fn size(&self) -> [f32; 3] {
        if self.is_empty() {
            [0.0; 3]
        } else {
            [
                self.max[0] - self.min[0],
                self.max[1] - self.min[1],
                self.max[2] - self.min[2],
            ]
        }
    }
}

/// One mesh node of the tree, with what the painter and the metrics need of it.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshNode {
    pub name: String,
    /// Transform from the mesh's own space to the file's, parents included.
    pub world: [f32; 16],
    /// Centre of the bounding sphere of the mesh, in the frame of the track.
    pub center: [f32; 3],
    /// Radius of that sphere in the frame of the track.
    pub radius: f32,
    pub material_id: i32,
    pub vertices: usize,
    pub triangles: usize,
    pub lod_in: f32,
    pub lod_out: f32,
    pub visible: bool,
    pub renderable: bool,
    pub transparent: bool,
    pub cast_shadows: bool,
    pub layer: i32,
}

impl MeshNode {
    /// Whether the game would draw this node at some distance.
    pub fn is_drawn(&self) -> bool {
        self.visible && self.renderable && self.triangles > 0
    }
}

/// One `.kn5` of a track as the structure pass saw it.
#[derive(Debug, Clone)]
pub struct ModelScan {
    pub file: String,
    pub path: PathBuf,
    /// Transform of the model in the frame of the track.
    pub matrix: [f32; 16],
    pub stats: Kn5WalkStats,
    pub textures: Vec<Kn5TextureEntry>,
    pub materials: Vec<Kn5MaterialEntry>,
    pub meshes: Vec<MeshNode>,
    /// Bounds of the bounding spheres, which is what the structure alone can say.
    pub sphere_bounds: Bounds,
}

impl ModelScan {
    pub fn material(&self, id: i32) -> Option<&Kn5MaterialEntry> {
        usize::try_from(id)
            .ok()
            .and_then(|index| self.materials.get(index))
    }

    /// The mesh node's transform taken to the frame of the track.
    pub fn world_matrix(&self, mesh: &MeshNode) -> [f32; 16] {
        multiply(&self.matrix, &mesh.world)
    }
}

/// Every `.kn5` of a track, indexed.
#[derive(Debug, Clone)]
pub struct SceneScan {
    pub models: Vec<ModelScan>,
    /// Warnings of every file, prefixed with the file name.
    pub warnings: Vec<String>,
}

impl SceneScan {
    /// Bounds of the whole scene, from the bounding spheres of the meshes.
    pub fn sphere_bounds(&self) -> Bounds {
        let mut bounds = Bounds::empty();
        for model in &self.models {
            bounds.union(&model.sphere_bounds);
        }
        bounds
    }

    /// Total triangles the scene stores, drawn or not.
    pub fn triangles(&self) -> u64 {
        self.models.iter().map(|model| model.stats.triangles).sum()
    }

    pub fn vertices(&self) -> u64 {
        self.models.iter().map(|model| model.stats.vertices).sum()
    }

    /// Mesh nodes the game would draw at some distance: the draw calls of a frame that sees them
    /// all.
    pub fn drawn_meshes(&self) -> usize {
        self.models
            .iter()
            .map(|model| model.meshes.iter().filter(|mesh| mesh.is_drawn()).count())
            .sum()
    }

    pub fn texture_bytes(&self) -> u64 {
        self.models
            .iter()
            .map(|model| model.stats.texture_bytes)
            .sum()
    }
}

/// Reads the structure of every `.kn5` of a track.
pub fn scan(track: &Track) -> Result<SceneScan, String> {
    let mut models = Vec::with_capacity(track.models.len());
    let mut warnings = Vec::new();
    for model in &track.models {
        let mut sink = StructureSink::default();
        let stats = walk_kn5_file(&model.path, &mut sink).map_err(|error| {
            format!("cannot read {}: {error}", model.path.display())
        })?;
        let mut sphere_bounds = Bounds::empty();
        let mut meshes = Vec::with_capacity(sink.meshes.len());
        for (name, world, entry, center) in sink.meshes {
            let matrix = multiply(&model.matrix, &world);
            let center = transform_point(&matrix, center);
            let scale = matrix_scale(&matrix);
            sphere_bounds.extend([
                center[0] - entry.sphere_radius * scale,
                center[1] - entry.sphere_radius * scale,
                center[2] - entry.sphere_radius * scale,
            ]);
            sphere_bounds.extend([
                center[0] + entry.sphere_radius * scale,
                center[1] + entry.sphere_radius * scale,
                center[2] + entry.sphere_radius * scale,
            ]);
            meshes.push(MeshNode {
                name,
                world,
                center,
                radius: entry.sphere_radius * scale,
                material_id: entry.material_id,
                vertices: entry.vertices,
                triangles: entry.triangles(),
                lod_in: entry.lod_in,
                lod_out: entry.lod_out,
                visible: entry.is_visible,
                renderable: entry.is_renderable,
                transparent: entry.is_transparent,
                cast_shadows: entry.cast_shadows,
                layer: entry.layer,
            });
        }
        for warning in &stats.warnings {
            warnings.push(format!("{}: {warning}", model.file));
        }
        if let Some(stopped) = &stats.stopped {
            warnings.push(format!("{}: {stopped}", model.file));
        }
        models.push(ModelScan {
            file: model.file.clone(),
            path: model.path.clone(),
            matrix: model.matrix,
            stats,
            textures: sink.textures,
            materials: sink.materials,
            meshes,
            sphere_bounds,
        });
    }
    Ok(SceneScan { models, warnings })
}

/// Largest of the three axis scales of a transform, for scaling a bounding radius.
fn matrix_scale(m: &[f32; 16]) -> f32 {
    let axis = |x: f32, y: f32, z: f32| (x * x + y * y + z * z).sqrt();
    axis(m[0], m[1], m[2])
        .max(axis(m[4], m[5], m[6]))
        .max(axis(m[8], m[9], m[10]))
}

#[derive(Default)]
struct StructureSink {
    textures: Vec<Kn5TextureEntry>,
    materials: Vec<Kn5MaterialEntry>,
    meshes: Vec<(String, [f32; 16], Kn5MeshEntry, [f32; 3])>,
}

impl Kn5Sink for StructureSink {
    fn texture(&mut self, _index: usize, texture: &Kn5TextureEntry) {
        self.textures.push(texture.clone());
    }

    fn material(&mut self, _index: usize, material: &Kn5MaterialEntry) {
        self.materials.push(material.clone());
    }

    fn node(&mut self, node: &Kn5NodeEntry, world: &[f32; 16], _depth: usize) {
        if let Some(mesh) = node.mesh {
            self.meshes
                .push((node.name.clone(), *world, mesh, mesh.sphere_center));
        }
    }
}

/// Per-file summary of the structure pass, ready to print or serialize.
#[derive(Debug, Clone, Serialize)]
pub struct ModelSummary {
    pub file: String,
    pub version: i32,
    pub bytes: u64,
    pub textures: usize,
    pub texture_bytes: u64,
    pub texture_formats: BTreeMap<String, usize>,
    pub texture_sizes: BTreeMap<String, usize>,
    pub materials: usize,
    pub shaders: BTreeMap<String, usize>,
    pub nodes: usize,
    pub mesh_nodes: usize,
    pub drawn_meshes: usize,
    pub vertices: u64,
    pub triangles: u64,
    pub name_families: BTreeMap<String, usize>,
    pub physics_surfaces: BTreeMap<String, u64>,
    pub lod_ranges: BTreeMap<String, usize>,
    /// LOD window of each mesh family: `[min lod_in, max lod_out]`.
    pub lod_window: BTreeMap<String, [f32; 2]>,
    pub bounds: Bounds,
    pub warnings: usize,
}

/// Whole-track summary of the structure pass.
#[derive(Debug, Clone, Serialize)]
pub struct InfoReport {
    pub track: String,
    pub directory: String,
    pub files: Vec<ModelSummary>,
    pub totals: Totals,
    pub trees: TreeSummary,
    pub ai: Option<AiSummary>,
    /// Anything the walk could not read or had to guess.
    pub warnings: Vec<String>,
}

/// Totals over every file of the track.
#[derive(Debug, Clone, Serialize)]
pub struct Totals {
    pub files: usize,
    /// Bytes of the `.kn5` files themselves.
    pub bytes: u64,
    pub textures: usize,
    pub texture_bytes: u64,
    pub materials: usize,
    pub shaders: usize,
    pub nodes: usize,
    pub mesh_nodes: usize,
    pub drawn_meshes: usize,
    pub vertices: u64,
    pub triangles: u64,
    pub bounds: Bounds,
    pub size_m: [f32; 3],
}

/// Trees found in the track.
#[derive(Debug, Clone, Serialize, Default)]
pub struct TreeSummary {
    /// Meshes whose material or name says they are vegetation.
    pub meshes: usize,
    /// Trees counted by clustering the foliage cards; see [`super::metrics`].
    pub trees: usize,
    pub trees_per_km: f32,
    pub height_median_m: f32,
    pub height_p90_m: f32,
    pub height_max_m: f32,
    pub triangles: u64,
    /// Height of the tallest tree counted; 0 when there is none.
    pub tallest_at: Option<[f32; 3]>,
}

/// What the AI line of the track says, when it has one.
#[derive(Debug, Clone, Serialize)]
pub struct AiSummary {
    pub points: usize,
    pub length_m: f32,
    /// Half-width declared on the left and on the right, as medians over the line.
    pub half_width_left_m: f32,
    pub half_width_right_m: f32,
}

/// Collapses every run of digits into one `#`, so the hundreds of tiles of a terrain group into
/// one family: `1ROAD_t12` and `1ROAD_t7` are both `#ROAD_t#`.
pub fn name_family(name: &str) -> String {
    let mut out = String::with_capacity(name.len());
    let mut in_digits = false;
    for character in name.chars() {
        if character.is_ascii_digit() {
            if !in_digits {
                out.push('#');
                in_digits = true;
            }
        } else {
            in_digits = false;
            out.push(character);
        }
    }
    out
}

/// The AC physics surface key of a mesh name: the token after the leading digits, up to the first
/// underscore.
pub fn surface_key(name: &str) -> Option<&str> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    Some(rest.split('_').next().unwrap_or(""))
}

/// Mesh and material names that look like vegetation: a tree, a bush, a tuft of grass or a trunk.
///
/// A track names its vegetation whatever the author liked — `veg_atlas_h0`, `TREE_c0_0_lod0`,
/// `1WALL_col_trunks_c-3_0`, `verge_tuft` — so the list mixes the English the tools use with the
/// Spanish of the source data, and looks for the stem anywhere in the name.
pub fn is_tree_family(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    [
        "tree", "arbol", "árbol", "pine", "pino", "bush", "shrub", "veget", "veg_", "foliage",
        "forest", "bosque", "plant", "leaf", "leaves", "tuft", "fern", "trunk", "tronco", "crown",
        "copa", "hedge", "seto", "matorral", "scrub", "bark", "corteza",
    ]
    .iter()
    .any(|needle| lower.contains(needle))
}

/// Whether a name says the surface is something other than vegetation.
///
/// An alpha-tested card is not a tree on its own: a fence, a sign or a banner is cut out of its
/// texture the same way, and counting their cards as trees invents a forest along the road. This is
/// only consulted when the material gives no other sign of being foliage.
pub fn is_not_vegetation(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    [
        "fence", "valla", "sign", "cartel", "señal", "senal", "banner", "bandera", "flag", "wire",
        "cable", "net", "chain", "cadena", "grate", "rejilla", "glass", "cristal", "window",
        "ventana", "poster", "brand", "logo", "text", "letra", "plate", "placa", "lamp", "farola",
        "light", "shadow", "sombra", "marking", "line",
    ]
    .iter()
    .any(|needle| lower.contains(needle))
}

fn histogram_key(width: u32, height: u32) -> String {
    format!("{width}x{height}")
}

fn model_summary(model: &ModelScan) -> ModelSummary {
    let mut texture_formats: BTreeMap<String, usize> = BTreeMap::new();
    let mut texture_sizes: BTreeMap<String, usize> = BTreeMap::new();
    for texture in &model.textures {
        *texture_formats
            .entry(texture.kind.label().to_string())
            .or_default() += 1;
        let key = match texture.kind.size() {
            Some((width, height)) => histogram_key(width, height),
            None => "unknown".to_string(),
        };
        *texture_sizes.entry(key).or_default() += 1;
    }
    let mut shaders: BTreeMap<String, usize> = BTreeMap::new();
    for material in &model.materials {
        *shaders.entry(material.shader.clone()).or_default() += 1;
    }
    let mut name_families: BTreeMap<String, usize> = BTreeMap::new();
    let mut physics_surfaces: BTreeMap<String, u64> = BTreeMap::new();
    let mut lod_ranges: BTreeMap<String, usize> = BTreeMap::new();
    let mut lod_window: BTreeMap<String, [f32; 2]> = BTreeMap::new();
    for mesh in &model.meshes {
        *name_families.entry(name_family(&mesh.name)).or_default() += 1;
        if let Some(key) = surface_key(&mesh.name) {
            *physics_surfaces.entry(key.to_string()).or_default() += mesh.triangles as u64;
        }
        let window = format!("{}-{}", mesh.lod_in.round() as i64, mesh.lod_out.round() as i64);
        *lod_ranges.entry(window).or_default() += 1;
        let entry = lod_window
            .entry(name_family(&mesh.name))
            .or_insert([f32::INFINITY, f32::NEG_INFINITY]);
        entry[0] = entry[0].min(mesh.lod_in);
        entry[1] = entry[1].max(mesh.lod_out);
    }
    ModelSummary {
        file: model.file.clone(),
        version: model.stats.version,
        bytes: model.stats.file_bytes,
        textures: model.textures.len(),
        texture_bytes: model.stats.texture_bytes,
        texture_formats,
        texture_sizes,
        materials: model.materials.len(),
        shaders,
        nodes: model.stats.nodes,
        mesh_nodes: model.stats.mesh_nodes,
        drawn_meshes: model.meshes.iter().filter(|mesh| mesh.is_drawn()).count(),
        vertices: model.stats.vertices,
        triangles: model.stats.triangles,
        name_families,
        physics_surfaces,
        lod_ranges,
        lod_window,
        bounds: model.sphere_bounds,
        warnings: model.stats.warnings.len(),
    }
}

/// Builds the whole-track report of the structure pass.
pub fn info_report(track: &Track, scene: &SceneScan, trees: TreeSummary) -> InfoReport {
    let files: Vec<ModelSummary> = scene.models.iter().map(model_summary).collect();
    let mut shaders: BTreeMap<String, usize> = BTreeMap::new();
    for file in &files {
        for (shader, count) in &file.shaders {
            *shaders.entry(shader.clone()).or_default() += count;
        }
    }
    let bounds = scene.sphere_bounds();
    let totals = Totals {
        files: files.len(),
        bytes: files.iter().map(|file| file.bytes).sum(),
        textures: files.iter().map(|file| file.textures).sum(),
        texture_bytes: files.iter().map(|file| file.texture_bytes).sum(),
        materials: files.iter().map(|file| file.materials).sum(),
        shaders: shaders.len(),
        nodes: files.iter().map(|file| file.nodes).sum(),
        mesh_nodes: files.iter().map(|file| file.mesh_nodes).sum(),
        drawn_meshes: scene.drawn_meshes(),
        vertices: files.iter().map(|file| file.vertices).sum(),
        triangles: files.iter().map(|file| file.triangles).sum(),
        bounds,
        size_m: bounds.size(),
    };
    let ai = if track.ai.len() > 1 {
        let median = |values: &mut Vec<f32>| {
            values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            values.get(values.len() / 2).copied().unwrap_or(0.0)
        };
        let mut left: Vec<f32> = track.ai_widths.iter().map(|pair| pair.0).collect();
        let mut right: Vec<f32> = track.ai_widths.iter().map(|pair| pair.1).collect();
        Some(AiSummary {
            points: track.ai.len(),
            length_m: track.ai_length_m(),
            half_width_left_m: median(&mut left),
            half_width_right_m: median(&mut right),
        })
    } else {
        None
    };
    InfoReport {
        track: track.name.clone(),
        directory: track.dir.display().to_string(),
        files,
        totals,
        trees,
        ai,
        warnings: scene.warnings.clone(),
    }
}

/// The text form of a report: the same numbers the JSON carries, meant to be read in a terminal.
pub fn info_text(report: &InfoReport) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let _ = writeln!(out, "Pista: {}", report.track);
    let _ = writeln!(out, "Carpeta: {}", report.directory);
    let _ = writeln!(
        out,
        "Total: {} archivo(s), {} MB, {} vértices, {} triángulos, {} mallas dibujables, {} materiales, {} MB de texturas",
        report.totals.files,
        report.totals.bytes / (1 << 20),
        report.totals.vertices,
        report.totals.triangles,
        report.totals.drawn_meshes,
        report.totals.materials,
        report.totals.texture_bytes / (1 << 20)
    );
    let _ = writeln!(
        out,
        "Caja envolvente: {:.0} × {:.0} × {:.0} m",
        report.totals.size_m[0], report.totals.size_m[1], report.totals.size_m[2]
    );
    for file in &report.files {
        let _ = writeln!(
            out,
            "\n{} (v{}) — {} MB, {} vértices, {} triángulos, {} mallas dibujables de {}",
            file.file,
            file.version,
            file.bytes / (1 << 20),
            file.vertices,
            file.triangles,
            file.drawn_meshes,
            file.mesh_nodes
        );
        let _ = writeln!(
            out,
            "  Texturas: {} ({:.1} MB) {}",
            file.textures,
            file.texture_bytes as f64 / (1024.0 * 1024.0),
            join_counts(&file.texture_formats)
        );
        let _ = writeln!(out, "  Tamaños: {}", join_counts(&file.texture_sizes));
        let _ = writeln!(out, "  Shaders: {}", join_counts(&file.shaders));
        let _ = writeln!(out, "  Superficies físicas: {}", join_counts(&file.physics_surfaces));
        let _ = writeln!(
            out,
            "  Familias de mallas ({}): {}",
            file.name_families.len(),
            join_top(&file.name_families, 16)
        );
        let _ = writeln!(out, "  Rangos LOD: {}", join_counts(&file.lod_ranges));
    }
    let _ = writeln!(
        out,
        "\nÁrboles: {} en {} malla(s) ({:.1} por km), altura mediana {:.1} m, p90 {:.1} m, máxima {:.1} m",
        report.trees.trees,
        report.trees.meshes,
        report.trees.trees_per_km,
        report.trees.height_median_m,
        report.trees.height_p90_m,
        report.trees.height_max_m
    );
    if let Some(ai) = &report.ai {
        let _ = writeln!(
            out,
            "Línea de IA: {} puntos, {:.0} m, medio ancho {:.2} m / {:.2} m",
            ai.points, ai.length_m, ai.half_width_left_m, ai.half_width_right_m
        );
    } else {
        let _ = writeln!(out, "Línea de IA: no hay ai/fast_lane.ai");
    }
    if !report.warnings.is_empty() {
        let _ = writeln!(out, "\nAvisos:");
        for warning in &report.warnings {
            let _ = writeln!(out, "  - {warning}");
        }
    }
    out
}

fn join_counts<T: std::fmt::Display>(values: &BTreeMap<String, T>) -> String {
    if values.is_empty() {
        return "-".to_string();
    }
    values
        .iter()
        .map(|(key, count)| format!("{key} {count}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// The `limit` most numerous families, by count, and how many were left out.
///
/// A stage carries hundreds of mesh families (one per building, one per tree cell), and printing
/// them all buries the numbers that matter under a screen of names. The JSON keeps every one.
fn join_top<T: std::fmt::Display + Copy + Ord>(values: &BTreeMap<String, T>, limit: usize) -> String {
    if values.is_empty() {
        return "-".to_string();
    }
    let mut entries: Vec<(&String, &T)> = values.iter().collect();
    entries.sort_by(|a, b| b.1.cmp(a.1).then_with(|| a.0.cmp(b.0)));
    let total = entries.len();
    let shown: Vec<String> = entries
        .iter()
        .take(limit)
        .map(|(key, count)| format!("{key} {count}"))
        .collect();
    if total > limit {
        format!("{}, … y {} más", shown.join(", "), total - limit)
    } else {
        shown.join(", ")
    }
}
