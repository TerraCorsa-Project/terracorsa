// SPDX-License-Identifier: AGPL-3.0-or-later

//! La vista previa dibuja exactamente las mallas del `.kn5` de la misma petición.
//!
//! Estas pruebas leen los `.kn5` escritos en disco con un lector mínimo del formato v5 y los
//! comparan malla a malla (nombre, vértices, material) y vértice a vértice (posiciones, normales,
//! UV e índices) con el manifiesto y el búfer binario que consume el visor.

use std::fs;
use std::path::{Path, PathBuf};

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn take(&mut self, n: usize) -> &'a [u8] {
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        slice
    }

    fn skip(&mut self, n: usize) {
        self.pos += n;
    }

    fn u8(&mut self) -> u8 {
        self.take(1)[0]
    }

    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take(4).try_into().unwrap())
    }

    fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take(4).try_into().unwrap())
    }

    fn string(&mut self) -> String {
        let len = self.i32() as usize;
        String::from_utf8(self.take(len).to_vec()).unwrap()
    }
}

struct Kn5MeshView {
    name: String,
    positions: Vec<f32>,
    normals: Vec<f32>,
    uvs: Vec<f32>,
    indices: Vec<u32>,
    material: String,
}

struct Kn5View {
    meshes: Vec<Kn5MeshView>,
}

fn read_kn5(path: &Path) -> Kn5View {
    let bytes = fs::read(path).expect("kn5 file");
    let mut c = Cursor::new(&bytes);
    assert_eq!(c.take(6), b"sc6969");
    assert_eq!(c.i32(), 5);
    for _ in 0..c.i32() {
        c.i32();
        c.string();
        let len = c.i32() as usize;
        c.skip(len);
    }
    let material_count = c.i32() as usize;
    let mut materials = Vec::with_capacity(material_count);
    for _ in 0..material_count {
        materials.push(c.string());
        c.string(); // shader
        c.u8(); // blend
        c.u8(); // alpha_tested
        c.i32(); // depth mode
        for _ in 0..c.i32() {
            c.string();
            for _ in 0..10 {
                c.f32();
            }
        }
        for _ in 0..c.i32() {
            c.string();
            c.i32();
            c.string();
        }
    }

    let mut view = Kn5View { meshes: Vec::new() };
    read_node(&mut c, &materials, &mut view.meshes);
    assert_eq!(c.pos, bytes.len(), "the whole .kn5 must be consumed");
    view
}

fn read_node(c: &mut Cursor, materials: &[String], out: &mut Vec<Kn5MeshView>) {
    let class = c.i32();
    let name = c.string();
    let child_count = c.i32() as usize;
    c.u8(); // active
    if class == 1 {
        c.skip(64); // transform
        for _ in 0..child_count {
            read_node(c, materials, out);
        }
        return;
    }
    assert_eq!(class, 2, "unexpected node class");
    let _cast_shadows = c.u8();
    let is_visible = c.u8() != 0;
    let _transparent = c.u8();

    let vertex_count = c.i32() as usize;
    let mut positions = Vec::with_capacity(vertex_count * 3);
    let mut normals = Vec::with_capacity(vertex_count * 3);
    let mut uvs = Vec::with_capacity(vertex_count * 2);
    for _ in 0..vertex_count {
        for _ in 0..3 {
            positions.push(c.f32());
        }
        for _ in 0..3 {
            normals.push(c.f32());
        }
        for _ in 0..2 {
            uvs.push(c.f32());
        }
        c.skip(12); // tangent
    }
    let index_count = c.i32() as usize;
    let mut indices = Vec::with_capacity(index_count);
    for _ in 0..index_count {
        indices.push(u16::from_le_bytes(c.take(2).try_into().unwrap()) as u32);
    }
    let material_id = c.i32() as usize;
    c.i32(); // layer
    c.f32(); // lod in
    c.f32(); // lod out
    c.skip(16); // bounds center + radius
    let is_renderable = c.u8() != 0;

    if is_visible && is_renderable {
        out.push(Kn5MeshView {
            name,
            positions,
            normals,
            uvs,
            indices,
            material: materials
                .get(material_id)
                .cloned()
                .unwrap_or_else(|| "mat_asphalt".to_string()),
        });
    }
    for _ in 0..child_count {
        read_node(c, materials, out);
    }
}

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_preview_fidelity_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

fn demo_request(out: PathBuf) -> terracorsa_pipeline::BuildRequest {
    PipelineRunner::demo_request(
        out,
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    )
}

fn read_f32(buffer: &[u8], offset: usize, count: usize) -> Vec<f32> {
    (0..count)
        .map(|i| f32::from_le_bytes(buffer[offset + i * 4..offset + i * 4 + 4].try_into().unwrap()))
        .collect()
}

fn read_u32(buffer: &[u8], offset: usize, count: usize) -> Vec<u32> {
    (0..count)
        .map(|i| u32::from_le_bytes(buffer[offset + i * 4..offset + i * 4 + 4].try_into().unwrap()))
        .collect()
}

#[test]
fn preview_meshes_and_materials_are_the_meshes_of_the_written_kn5() {
    let out = temp_out("meshes");
    let req = demo_request(out.clone());
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");

    let mut from_disk = Vec::new();
    let mut materials_on_disk: Vec<String> = Vec::new();
    for kn5 in &summary.kn5_files {
        let view = read_kn5(&out.join(kn5));
        for mesh in &view.meshes {
            if !materials_on_disk.contains(&mesh.material) {
                materials_on_disk.push(mesh.material.clone());
            }
        }
        from_disk.extend(view.meshes);
    }

    assert_eq!(
        from_disk.len(),
        summary.preview.meshes.len(),
        "the preview must draw one entry per .kn5 mesh"
    );
    for (disk, preview) in from_disk.iter().zip(&summary.preview.meshes) {
        assert_eq!(disk.name, preview.name, "mesh names must match");
        assert_eq!(
            disk.positions.len() / 3,
            preview.vertex_count,
            "vertex count of {} must match",
            disk.name
        );
        assert_eq!(disk.indices.len(), preview.index_count);
        assert_eq!(disk.material, preview.material, "material of {}", disk.name);
    }

    let preview_materials: Vec<String> = summary
        .preview
        .materials
        .iter()
        .map(|m| m.name.clone())
        .collect();
    for material in &materials_on_disk {
        assert!(
            preview_materials.contains(material),
            "the .kn5 draws {material} but the preview does not know it"
        );
    }
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn preview_buffers_hold_exactly_the_geometry_of_the_kn5() {
    let out = temp_out("buffers");
    let req = demo_request(out.clone());
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    let buffers = summary
        .preview_scene
        .as_ref()
        .expect("preview carries its buffers")
        .buffers
        .clone();

    let mut from_disk = Vec::new();
    for kn5 in &summary.kn5_files {
        from_disk.extend(read_kn5(&out.join(kn5)).meshes);
    }
    assert_eq!(from_disk.len(), summary.preview.meshes.len());

    for (disk, mesh) in from_disk.iter().zip(&summary.preview.meshes) {
        assert_eq!(
            read_f32(&buffers, mesh.position_byte_offset, mesh.vertex_count * 3),
            disk.positions,
            "positions of {} must travel verbatim",
            disk.name
        );
        assert_eq!(
            read_f32(&buffers, mesh.normal_byte_offset, mesh.vertex_count * 3),
            disk.normals,
            "normals of {} must travel verbatim",
            disk.name
        );
        assert_eq!(
            read_f32(&buffers, mesh.uv_byte_offset, mesh.vertex_count * 2),
            disk.uvs,
            "UVs of {} must travel verbatim",
            disk.name
        );
        assert_eq!(
            read_u32(&buffers, mesh.index_byte_offset, mesh.index_count),
            disk.indices,
            "indices of {} must travel verbatim",
            disk.name
        );
    }
    assert_eq!(
        buffers.len(),
        summary
            .preview
            .meshes
            .iter()
            .map(|m| m.vertex_count * 32 + m.index_count * 4)
            .sum::<usize>(),
        "the buffer must hold nothing but the mesh attributes"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn preview_trees_are_the_trees_planted_in_the_kn5() {
    let out = temp_out("trees");
    let req = demo_request(out.clone());
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    let buffers = summary
        .preview_scene
        .as_ref()
        .expect("preview carries its buffers")
        .buffers
        .clone();

    let mut tree_vertices_on_disk = 0usize;
    let mut first_tree_on_disk: Option<Vec<f32>> = None;
    for kn5 in &summary.kn5_files {
        for mesh in read_kn5(&out.join(kn5)).meshes {
            if mesh.name.starts_with("TREE_") {
                tree_vertices_on_disk += mesh.positions.len() / 3;
                if first_tree_on_disk.is_none() {
                    first_tree_on_disk = Some(mesh.positions);
                }
            }
        }
    }
    let tree_vertices_in_preview: usize = summary
        .preview
        .meshes
        .iter()
        .filter(|m| m.name.starts_with("TREE_"))
        .map(|m| m.vertex_count)
        .sum();
    assert!(tree_vertices_on_disk > 0, "the demo track plants trees");
    assert_eq!(
        tree_vertices_on_disk, tree_vertices_in_preview,
        "the preview must draw exactly the trees the .kn5 has"
    );
    assert!(
        tree_vertices_on_disk >= summary.preview.tree_count * 24,
        "each tree emits at least its 24-vertex LOD1 billboard (plus 3D LOD0 near the route)"
    );

    let first_tree_in_preview = summary
        .preview
        .meshes
        .iter()
        .find(|m| m.name.starts_with("TREE_"))
        .expect("a tree mesh in the preview");
    assert_eq!(
        read_f32(
            &buffers,
            first_tree_in_preview.position_byte_offset,
            first_tree_in_preview.vertex_count * 3
        ),
        first_tree_on_disk.expect("a tree mesh in the .kn5"),
        "trees must stand where the .kn5 plants them"
    );
    let _ = fs::remove_dir_all(&out);
}
