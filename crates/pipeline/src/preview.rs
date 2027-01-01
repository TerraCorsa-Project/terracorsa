// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La vista previa 3D como manifiesto pequeño más un búfer binario.
//!
//! El visor no reconstruye la escena: recibe los materiales y las mallas de las mismas
//! [`Kn5Scene`] que el exportador escribe en disco, y los vértices viajan en un búfer binario
//! (`/api/preview/scene.bin`) con las posiciones, normales, UV e índices de cada malla. Así una
//! pista de pueblo no manda decenas de megabytes de números en JSON, y lo que se dibuja es lo
//! que el juego carga.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use terracorsa_ac_formats::{
    downscale_to_png, image_side, shared_vertices, BlendMode, Kn5Material, Kn5Mesh, Kn5Node,
    Kn5Scene,
};

use crate::engine::landscape::{FAR_CHUNK_NAME, MID_CHUNK_NAME};

/// Longest side the viewer gets for a corridor photo: the export writes 1024–2048 px per tile and
/// the car never reads that detail, so 512 keeps the same look with a sixteenth of the pixels.
const CORRIDOR_PREVIEW_SIDE: u32 = 512;

/// Longest side for the landscape rings: they are seen from a distance, so half again is plenty.
const LANDSCAPE_PREVIEW_SIDE: u32 = 256;

/// Longest side the viewer gets for a vegetation atlas.
///
/// A crown card fills half the screen from two metres, so the 512 px budget of a photo tile turned
/// the boughs into an enlarged blur in the viewer and in the check renders: the whole vegetation
/// pass was judged through a quarter-resolution copy of its own texture. The atlas is mostly
/// transparent, so even at 2048 px the PNG the viewer downloads weighs a few hundred kilobytes.
const VEGETATION_PREVIEW_SIDE: u32 = 2048;

/// Longest side the viewer gets for the texture `name`.
fn preview_side(name: &str) -> u32 {
    if name == "tree_atlas.png" || name == "ground_cover.png" {
        VEGETATION_PREVIEW_SIDE
    } else {
        CORRIDOR_PREVIEW_SIDE
    }
}

/// Un material del `.kn5` con lo justo para montar su equivalente en three.js.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PreviewMaterial {
    /// Nombre del material (`mat_asphalt`, `mat_tree`, ...).
    pub name: String,
    /// Shader de AC (`ksPerPixel`, `ksPerPixelAT`, `ksPerPixelNM`).
    pub shader: String,
    /// `true` cuando el alfa recorta la silueta (copas de árbol, vallas).
    pub alpha_tested: bool,
    /// `opaque`, `alpha_blend` o `alpha_to_coverage`.
    pub blend: String,
    /// Textura de color (`txDiffuse`).
    pub diffuse_texture: Option<String>,
    /// Mapa de normales (`txNormal`, convención DirectX).
    pub normal_texture: Option<String>,
    pub ambient: f32,
    pub diffuse: f32,
    pub specular: f32,
    pub specular_exp: f32,
    pub emissive: [f32; 3],
    /// Escala de UV del shader; el `.kn5` no la lleva encima del vértice.
    pub uv_scale: f32,
    /// `txMask` de un terreno `ksMultilayer`: qué capa de detalle elige cada texel.
    #[serde(default)]
    pub mask_texture: Option<String>,
    /// `txDetailR`, `txDetailG`, `txDetailB` y `txDetailA`, en ese orden.
    #[serde(default)]
    pub detail_textures: Vec<String>,
    /// `multR`, `multG`, `multB` y `multA`: cuántas veces se repite cada detalle en la loseta.
    #[serde(default)]
    pub detail_mults: [f32; 4],
    /// `txDetailNM` de un material multicapa: el normal de las capas de detalle.
    #[serde(default)]
    pub detail_normal_texture: Option<String>,
    /// `detailNMMult`: cuántas veces se repite ese normal sobre la UV de la malla.
    #[serde(default)]
    pub detail_normal_mult: f32,
}

/// Una malla del `.kn5` y el trozo del búfer binario donde viven sus vértices.
///
/// Los desplazamientos son bytes desde el principio del búfer; las posiciones y normales son
/// `f32` empaquetados de tres en tres, las UV de dos en dos y los índices `u32`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PreviewMesh {
    pub name: String,
    /// `.kn5` en el que se escribe esta malla (`pueblo.kn5`, `terrain.kn5`, ...).
    pub chunk: String,
    /// Nombre del material que la dibuja.
    pub material: String,
    pub vertex_count: usize,
    pub index_count: usize,
    pub position_byte_offset: usize,
    pub normal_byte_offset: usize,
    pub uv_byte_offset: usize,
    pub index_byte_offset: usize,
    #[serde(default)]
    pub lod_in: f32,
    #[serde(default)]
    pub lod_out: f32,
}

/// Búferes crudos y texturas que acompañan al manifiesto; no viajan en el JSON.
#[derive(Debug, Clone, Default)]
pub struct PreviewScene {
    pub buffers: Vec<u8>,
    pub textures: Vec<(String, Vec<u8>)>,
}

impl PreviewScene {
    /// Bytes PNG/JPEG de una textura por su nombre de `.kn5`.
    pub fn texture(&self, name: &str) -> Option<&[u8]> {
        self.textures
            .iter()
            .find(|(tex_name, _)| tex_name == name)
            .map(|(_, bytes)| bytes.as_slice())
    }

    /// Tamaño total del transporte (búfer + texturas), en bytes.
    pub fn byte_len(&self) -> usize {
        self.buffers.len() + self.textures.iter().map(|(_, b)| b.len()).sum::<usize>()
    }
}

/// Resultado de serializar las escenas: el manifiesto y los búferes.
#[derive(Debug, Clone, Default)]
pub struct EncodedPreview {
    pub materials: Vec<PreviewMaterial>,
    pub meshes: Vec<PreviewMesh>,
    pub scene: PreviewScene,
}

/// Incremental encoder that serializes one prepared [`Kn5Scene`] at a time into [`EncodedPreview`]
/// so the caller can drop each scene immediately instead of keeping every chunk alive at once.
#[derive(Default)]
pub struct PreviewEncoder {
    encoded: EncodedPreview,
    /// The vertex bytes of each scene, joined into one exact-size buffer by [`Self::finish`].
    ///
    /// Growing a single buffer as the scenes arrive keeps up to twice what it holds (a `Vec` doubles
    /// when it grows) and trimming it afterwards copies the whole track one more time. One small
    /// buffer per scene costs a pointer each and the final join allocates the exact size once.
    pending: Vec<Vec<u8>>,
    /// Bytes already queued in `pending`, which is where the next scene's offsets start.
    pending_bytes: usize,
    material_index: HashMap<String, usize>,
    texture_index: HashMap<String, usize>,
    landscape_only_textures: HashMap<String, bool>,
}

impl PreviewEncoder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends every mesh, material and referenced texture from `scene`, shrinking landscape tile
    /// textures immediately when possible so full-resolution ortho PNGs never accumulate.
    pub fn push_scene(&mut self, chunk_name: &str, scene: &Kn5Scene) {
        // The ground of a long stage is cut into `terrain_mid_1.kn5`, `terrain_mid_2.kn5`...
        let is_landscape = [MID_CHUNK_NAME, FAR_CHUNK_NAME]
            .iter()
            .any(|name| chunk_name.starts_with(name.trim_end_matches(".kn5")));
        let extra_bytes: usize = scene_meshes(&scene.root)
            .filter(|mesh| mesh.is_renderable && mesh.is_visible)
            .map(|mesh| mesh.vertices.len() * 32 + mesh.indices.len() * 4)
            .sum();
        let mut buffers = Vec::with_capacity(extra_bytes);
        walk(
            &scene.root,
            chunk_name,
            scene,
            is_landscape,
            &mut buffers,
            self.pending_bytes,
            &mut self.encoded,
            &mut self.material_index,
            &mut self.texture_index,
            &mut self.landscape_only_textures,
        );
        self.pending_bytes += buffers.len();
        self.pending.push(buffers);
    }

    /// Applies any remaining per-texture budget (when a non-tile texture was seen only in
    /// landscape chunks) and trims spare capacity before returning the finished preview.
    pub fn finish(mut self) -> EncodedPreview {
        let to_shrink: Vec<(usize, u32)> = self
            .landscape_only_textures
            .iter()
            .filter_map(|(name, &is_landscape)| {
                let idx = *self.texture_index.get(name)?;
                let budget = if is_landscape {
                    LANDSCAPE_PREVIEW_SIDE
                } else {
                    preview_side(name)
                };
                if is_landscape && !name.starts_with("terrain_") {
                    Some((idx, budget))
                } else {
                    None
                }
            })
            .collect();
        if !to_shrink.is_empty() {
            let textures = &mut self.encoded.scene.textures;
            for (idx, budget) in to_shrink {
                if let Some((_, bytes)) = textures.get_mut(idx) {
                    if let Some(reduced) = shrink_texture(bytes, budget) {
                        *bytes = reduced;
                    }
                }
            }
        }
        let mut buffers = Vec::with_capacity(self.pending_bytes);
        for scene_buffers in self.pending.drain(..) {
            buffers.extend_from_slice(&scene_buffers);
        }
        self.encoded.scene.buffers = buffers;
        self.encoded.materials.shrink_to_fit();
        self.encoded.meshes.shrink_to_fit();
        self.encoded.scene.textures.shrink_to_fit();
        self.encoded
    }
}

/// Serializa las escenas preparadas al manifiesto y al búfer que consume el visor.
///
/// Las mallas se recorren en el orden del árbol y los materiales se deduplican por nombre: dos
/// trozos de `.kn5` comparten la misma tabla de texturas, así que el visor crea un material de
/// three por cada material del juego.
pub fn encode_preview_scenes<'a>(
    chunks: impl IntoIterator<Item = (&'a str, &'a Kn5Scene)>,
) -> EncodedPreview {
    let mut encoder = PreviewEncoder::new();
    for (chunk_name, scene) in chunks {
        encoder.push_scene(chunk_name, scene);
    }
    encoder.finish()
}

/// Every mesh of a node tree, in the order the encoder walks them.
fn scene_meshes(root: &Kn5Node) -> impl Iterator<Item = &Kn5Mesh> {
    fn visit<'a>(node: &'a Kn5Node, out: &mut Vec<&'a Kn5Mesh>) {
        match node {
            Kn5Node::Dummy { children, .. } => {
                for child in children {
                    visit(child, out);
                }
            }
            Kn5Node::Mesh(mesh) => {
                out.push(mesh);
                for child in &mesh.children {
                    visit(child, out);
                }
            }
        }
    }
    let mut meshes = Vec::new();
    visit(root, &mut meshes);
    meshes.into_iter()
}

/// A copy of `bytes` at most `budget` pixels on its longest side, if it needs one.
fn shrink_texture(bytes: &[u8], budget: u32) -> Option<Vec<u8>> {
    let too_big = image_side(bytes).is_some_and(|(width, height)| width.max(height) > budget);
    if too_big {
        downscale_to_png(bytes, budget)
    } else {
        None
    }
}

/// A photo the viewer asks for again («Reintentar») at the side the scene's copies already use,
/// so a refreshed tile weighs the same as the one it replaces.
pub fn shrink_photo_for_preview(bytes: &[u8]) -> Option<Vec<u8>> {
    shrink_texture(bytes, CORRIDOR_PREVIEW_SIDE)
}

/// Same downscale helper for landscape ring tiles (`256 px` longest side).
pub fn shrink_landscape_photo_for_preview(bytes: &[u8]) -> Option<Vec<u8>> {
    shrink_texture(bytes, LANDSCAPE_PREVIEW_SIDE)
}

#[allow(clippy::too_many_arguments)]
fn walk(
    node: &Kn5Node,
    chunk_name: &str,
    scene: &Kn5Scene,
    is_landscape: bool,
    buffers: &mut Vec<u8>,
    base_offset: usize,
    encoded: &mut EncodedPreview,
    material_index: &mut HashMap<String, usize>,
    texture_index: &mut HashMap<String, usize>,
    landscape_only_textures: &mut HashMap<String, bool>,
) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                walk(
                    child,
                    chunk_name,
                    scene,
                    is_landscape,
                    buffers,
                    base_offset,
                    encoded,
                    material_index,
                    texture_index,
                    landscape_only_textures,
                );
            }
        }
        Kn5Node::Mesh(mesh) => {
            // Invisible colliders (`1WALL_bldg_col_*`) are physics only: nothing to draw.
            if !mesh.is_renderable || !mesh.is_visible {
                return;
            }
            let material = scene.materials.get(mesh.material_id);
            let material_name = material
                .map(|m| m.name.clone())
                .unwrap_or_else(|| "mat_asphalt".to_string());
            if let Some(material) = material {
                if let std::collections::hash_map::Entry::Vacant(slot) =
                    material_index.entry(material_name.clone())
                {
                    let preview = preview_material(material);
                    for tex in material_textures(&preview) {
                        let entry = landscape_only_textures
                            .entry(tex.clone())
                            .or_insert(is_landscape);
                        *entry &= is_landscape;
                        if !texture_index.contains_key(tex) {
                            if let Some(bytes) =
                                scene.textures.iter().find(|t| &t.name == tex)
                            {
                                let data = if !is_landscape {
                                    shrink_texture(&bytes.data, preview_side(tex))
                                        .unwrap_or_else(|| bytes.data.clone())
                                } else if tex.starts_with("terrain_") {
                                    shrink_texture(&bytes.data, LANDSCAPE_PREVIEW_SIDE)
                                        .unwrap_or_else(|| bytes.data.clone())
                                } else {
                                    bytes.data.clone()
                                };
                                let idx = encoded.scene.textures.len();
                                encoded.scene.textures.push((tex.clone(), data));
                                texture_index.insert(tex.clone(), idx);
                            }
                        }
                    }
                    slot.insert(encoded.materials.len());
                    encoded.materials.push(preview);
                } else {
                    let preview = &encoded.materials[material_index[&material_name]];
                    for tex in material_textures(preview) {
                        if let Some(entry) = landscape_only_textures.get_mut(tex) {
                            *entry &= is_landscape;
                        }
                    }
                }
            }

            // La vista previa escribe los mismos vertices que el `.kn5`, asi que pasa por el mismo
            // filtro: una esquina repetida viaja una vez.
            let shared = shared_vertices(mesh);
            let (vertices, indices) = match &shared {
                Some((v, i)) => (v.as_slice(), i.as_slice()),
                None => (mesh.vertices.as_slice(), mesh.indices.as_slice()),
            };
            let vertex_count = vertices.len();
            let index_count = indices.len();
            let position_byte_offset = base_offset + buffers.len();
            for vertex in vertices {
                for value in vertex.position {
                    buffers.extend_from_slice(&value.to_le_bytes());
                }
            }
            let normal_byte_offset = base_offset + buffers.len();
            for vertex in vertices {
                for value in vertex.normal {
                    buffers.extend_from_slice(&value.to_le_bytes());
                }
            }
            let uv_byte_offset = base_offset + buffers.len();
            for vertex in vertices {
                for value in vertex.uv {
                    buffers.extend_from_slice(&value.to_le_bytes());
                }
            }
            let index_byte_offset = base_offset + buffers.len();
            for index in indices {
                buffers.extend_from_slice(&index.to_le_bytes());
            }

            encoded.meshes.push(PreviewMesh {
                name: mesh.name.clone(),
                chunk: chunk_name.to_string(),
                material: material_name,
                vertex_count,
                index_count,
                position_byte_offset,
                normal_byte_offset,
                uv_byte_offset,
                index_byte_offset,
                lod_in: mesh.lod_in,
                lod_out: mesh.lod_out,
            });
            for child in &mesh.children {
                walk(
                    child,
                    chunk_name,
                    scene,
                    is_landscape,
                    buffers,
                    base_offset,
                    encoded,
                    material_index,
                    texture_index,
                    landscape_only_textures,
                );
            }
        }
    }
}

/// Every texture a preview material reads: colour, normal, and the mask and detail layers of a
/// multilayer terrain.
///
/// The mask and the details travel with the scene like any other texture, otherwise the check
/// render (and the 3D viewer) could paint the photo but not the grain over it.
fn material_textures(material: &PreviewMaterial) -> impl Iterator<Item = &String> {
    material
        .diffuse_texture
        .iter()
        .chain(material.normal_texture.iter())
        .chain(material.mask_texture.iter())
        .chain(material.detail_textures.iter())
        .chain(material.detail_normal_texture.iter())
        .filter(|name| !name.is_empty())
}

fn preview_material(material: &Kn5Material) -> PreviewMaterial {
    let property = |name: &str| {
        material
            .properties
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    };
    let scalar = |name: &str| property(name).map(|p| p.value_a).unwrap_or(0.0);
    let mapping = |slot: &str| {
        material
            .texture_mappings
            .iter()
            .find(|m| m.name.eq_ignore_ascii_case(slot))
            .map(|m| m.texture_name.clone())
    };
    let uv_scale = scalar("uv_scale");
    PreviewMaterial {
        name: material.name.clone(),
        shader: material.shader.clone(),
        alpha_tested: material.alpha_tested
            || material.shader.eq_ignore_ascii_case("ksTree")
            || material.shader.eq_ignore_ascii_case("ksPerPixelAT"),
        blend: match material.blend_mode {
            BlendMode::Opaque => "opaque",
            BlendMode::AlphaBlend => "alpha_blend",
            BlendMode::AlphaToCoverage => "alpha_to_coverage",
        }
        .to_string(),
        diffuse_texture: mapping("txDiffuse"),
        normal_texture: mapping("txNormal"),
        ambient: scalar("ksAmbient"),
        diffuse: scalar("ksDiffuse"),
        specular: scalar("ksSpecular"),
        specular_exp: scalar("ksSpecularEXP"),
        emissive: property("ksEmissive")
            .map(|p| p.value_c)
            .unwrap_or([0.0; 3]),
        uv_scale: if uv_scale == 0.0 { 1.0 } else { uv_scale },
        mask_texture: mapping("txMask"),
        detail_textures: ["txDetailR", "txDetailG", "txDetailB", "txDetailA"]
            .iter()
            .map(|slot| mapping(slot).unwrap_or_default())
            .collect(),
        detail_mults: [
            scalar("multR"),
            scalar("multG"),
            scalar("multB"),
            scalar("multA"),
        ]
        .map(|value| if value <= 0.0 { 1.0 } else { value }),
        detail_normal_texture: mapping("txDetailNM"),
        // `detailNMMult` es un `vec2`; cuando falta, el normal se muestrea con la capa R.
        detail_normal_mult: property("detailNMMult")
            .map(|property| property.value_b[0])
            .filter(|value| *value > 0.0)
            .unwrap_or_else(|| {
                let mult = scalar("multR");
                if mult <= 0.0 {
                    1.0
                } else {
                    mult
                }
            }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_ac_formats::{Kn5Mesh, Kn5Vertex};

    #[test]
    fn collision_only_meshes_are_skipped_from_3d_preview() {
        let mut scene = Kn5Scene::with_default_assets().expect("default assets");
        let verts = vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0]),
            Kn5Vertex::new([1.0, 2.0, 0.0], [0.0, 0.0, -1.0], [1.0, 1.0]),
        ];
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(Kn5Mesh::visual(
                "bldg_1",
                verts.clone(),
                vec![0, 1, 2],
                4,
            )));
            children.push(Kn5Node::Mesh(Kn5Mesh::collision(
                "1WALL_bldg_col_0_0",
                verts,
                vec![0, 1, 2],
                3,
            )));
        }
        let encoded = encode_preview_scenes([("track.kn5", &scene)]);
        assert_eq!(encoded.meshes.len(), 1);
        assert_eq!(encoded.meshes[0].name, "bldg_1");
    }

    /// One flat quad, at a height that says which scene it came from.
    fn quad_scene(name: &str, y: f32) -> Kn5Scene {
        let mut scene = Kn5Scene::with_default_materials();
        let verts = vec![
            Kn5Vertex::new([0.0, y, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([1.0, y, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([1.0, y, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([0.0, y, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ];
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(Kn5Mesh::visual(
                name,
                verts,
                vec![0, 1, 2, 0, 2, 3],
                0,
            )));
        }
        scene
    }

    /// Each scene keeps its own bytes until the end, and joining them leaves the viewer with the
    /// same buffer and the same offsets it would have had with a single growing one.
    #[test]
    fn scenes_are_joined_into_the_buffer_the_viewer_reads() {
        let first = quad_scene("quad_first", 1.0);
        let second = quad_scene("quad_second", 2.0);

        let mut encoder = PreviewEncoder::new();
        encoder.push_scene("tile_0.kn5", &first);
        encoder.push_scene("tile_1.kn5", &second);
        let joined = encoder.finish();

        let alone_first = encode_preview_scenes([("tile_0.kn5", &first)]);
        let alone_second = encode_preview_scenes([("tile_1.kn5", &second)]);
        let mut expected = alone_first.scene.buffers.clone();
        expected.extend_from_slice(&alone_second.scene.buffers);
        assert_eq!(joined.scene.buffers, expected);
        assert_eq!(joined.scene.buffers.capacity(), expected.len());

        assert_eq!(joined.meshes[0].position_byte_offset, 0);
        assert_eq!(
            joined.meshes[1].position_byte_offset,
            alone_first.scene.buffers.len()
        );
        let second_offset = joined.meshes[1].position_byte_offset;
        let height = f32::from_le_bytes(
            joined.scene.buffers[second_offset + 4..second_offset + 8]
                .try_into()
                .expect("four bytes"),
        );
        assert_eq!(height, 2.0, "the second scene's vertices are its own");
    }
}
