// SPDX-License-Identifier: AGPL-3.0-or-later

//! The full walk of a `.kn5`: the tables of the header, the material bindings, the transform every
//! node accumulates and the geometry, all of it against the scene the writer was given.

use terracorsa_ac_formats::kn5_walk::{
    multiply, transform_direction, transform_point, walk_kn5_reader, Kn5MaterialEntry, Kn5MeshEntry,
    Kn5MeshVisit, Kn5NodeEntry, Kn5Sink, Kn5TextureEntry, Kn5WalkStats,
};
use terracorsa_ac_formats::{
    encode_dds_rgba8_mipmapped, generate_procedural_png, write_kn5_bytes, write_kn5_file,
    BlendMode, DepthMode, Kn5Material, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, Kn5Vertex,
    ProceduralTextureKind, ShaderProperty, TextureMapping, Transform4x4,
};

/// Everything a walk can hand over, collected for the assertions.
#[derive(Default)]
struct Collector {
    version: i32,
    textures: Vec<(String, usize, String, Option<(u32, u32)>)>,
    texture_bytes: Vec<(String, Vec<u8>)>,
    want_texture: bool,
    materials: Vec<Kn5MaterialEntry>,
    nodes: Vec<(String, i32, bool, usize, [f32; 16], Option<Kn5MeshEntry>)>,
    meshes: Vec<(String, Vec<[f32; 3]>, Vec<[f32; 3]>, Vec<[f32; 2]>, Vec<u32>, [f32; 16])>,
    want_geometry: bool,
}

impl Kn5Sink for Collector {
    fn header(&mut self, version: i32, _textures: usize, _materials: usize) {
        self.version = version;
    }

    fn texture(&mut self, _index: usize, texture: &Kn5TextureEntry) {
        self.textures.push((
            texture.name.clone(),
            texture.bytes,
            texture.kind.label().to_string(),
            texture.kind.size(),
        ));
    }

    fn wants_texture_data(&mut self, _index: usize, _texture: &Kn5TextureEntry) -> bool {
        self.want_texture
    }

    fn texture_data(&mut self, _index: usize, texture: &Kn5TextureEntry, bytes: &[u8]) {
        self.texture_bytes.push((texture.name.clone(), bytes.to_vec()));
    }

    fn material(&mut self, _index: usize, material: &Kn5MaterialEntry) {
        self.materials.push(material.clone());
    }

    fn node(&mut self, node: &Kn5NodeEntry, world: &[f32; 16], _depth: usize) {
        self.nodes.push((
            node.name.clone(),
            node.class,
            node.active,
            node.children,
            *world,
            node.mesh,
        ));
    }

    fn wants_geometry(&mut self, _name: &str, entry: &Kn5MeshEntry) -> bool {
        self.want_geometry && entry.vertices >= 3
    }

    fn mesh(&mut self, mesh: &Kn5MeshVisit<'_>) {
        self.meshes.push((
            mesh.name.to_string(),
            mesh.positions.to_vec(),
            mesh.normals.to_vec(),
            mesh.uvs.to_vec(),
            mesh.indices.to_vec(),
            mesh.world,
        ));
    }
}

fn collect(bytes: &[u8], want_texture: bool, want_geometry: bool) -> (Collector, Kn5WalkStats) {
    let mut collector = Collector {
        want_texture,
        want_geometry,
        ..Collector::default()
    };
    let stats = walk_kn5_reader(std::io::Cursor::new(bytes), &mut collector).expect("walk");
    (collector, stats)
}

/// A 4×4 opaque DDS, so the texture table carries a real surface.
fn tiny_dds() -> Vec<u8> {
    let rgba: Vec<u8> = (0..16)
        .flat_map(|index| [index as u8 * 16, 40, 90, 255])
        .collect();
    encode_dds_rgba8_mipmapped(4, 4, &rgba).expect("encode dds")
}

/// A scene with two dummies, a translated mesh, a road strip and two materials.
fn scene() -> Kn5Scene {
    let mut scene = Kn5Scene::with_default_materials();
    scene.materials.clear();
    let mut road = Kn5Material::standard_per_pixel("mat_road", "asphalt.png", 0.8, 0.6, 0.1, 12.0);
    road.blend_mode = BlendMode::Opaque;
    road.depth_mode = DepthMode::DepthNormal;
    road.properties.push(ShaderProperty::scalar("ksAlphaRef", 0.25));
    let mut tree = Kn5Material::tree("mat_tree", "atlas");
    tree.texture_mappings
        .push(TextureMapping::normal("atlas_nm"));
    scene.materials.push(road);
    scene.materials.push(tree);
    scene.textures.push(Kn5Texture::new("asphalt.png", {
        generate_procedural_png(ProceduralTextureKind::Asphalt, 8).expect("png")
    }));
    scene.textures.push(Kn5Texture::new("atlas", tiny_dds()));

    let strip = Kn5Mesh::visual(
        "1ROAD_strip",
        vec![
            Kn5Vertex::new([-3.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([3.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([3.0, 0.2, 40.0], [0.0, 1.0, 0.0], [1.0, 4.0]),
            Kn5Vertex::new([-3.0, 0.2, 40.0], [0.0, 1.0, 0.0], [0.0, 4.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        0,
    );
    let trees = Kn5Mesh::visual(
        "TREE_c0_0",
        vec![
            Kn5Vertex::new([10.0, 0.0, 5.0], [0.0, 0.0, 1.0], [0.0, 0.0]),
            Kn5Vertex::new([10.0, 6.0, 5.0], [0.0, 0.0, 1.0], [0.0, 1.0]),
            Kn5Vertex::new([14.0, 6.0, 5.0], [0.0, 0.0, 1.0], [1.0, 1.0]),
        ],
        vec![0, 1, 2],
        1,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::dummy(
            "Group",
            Transform4x4::from_translation(100.0, 5.0, -50.0),
            vec![
                Kn5Node::dummy(
                    "Inner",
                    Transform4x4::from_translation(0.0, 1.0, 2.0),
                    vec![Kn5Node::Mesh(strip.clone())],
                ),
                Kn5Node::Mesh(trees.clone()),
            ],
        ));
    }
    scene
}

#[test]
fn walks_the_header_tables_and_materials_of_a_written_file() {
    let (bytes, _) = write_kn5_bytes(&scene()).expect("write");
    let (collector, stats) = collect(&bytes, true, false);
    assert_eq!(collector.version, 5);
    assert_eq!(stats.version, 5);
    // Two textures: the PNG the writer compressed to DDS and the DDS it passed through.
    assert_eq!(collector.textures.len(), 2);
    assert_eq!(collector.textures[0].0, "asphalt.dds");
    assert_eq!(collector.textures[0].2, "BC1");
    assert_eq!(collector.textures[0].3, Some((8, 8)));
    assert_eq!(collector.textures[1].0, "atlas.dds");
    assert_eq!(collector.textures[1].3, Some((4, 4)));
    assert_eq!(collector.texture_bytes.len(), 2);
    assert!(collector.texture_bytes[1].1.starts_with(b"DDS "));
    assert_eq!(collector.texture_bytes[1].1.len(), collector.textures[1].1);

    assert_eq!(collector.materials.len(), 2);
    let road = &collector.materials[0];
    assert_eq!(road.name, "mat_road");
    assert_eq!(road.shader, "ksPerPixel");
    assert_eq!(road.blend_mode, 0);
    assert!(!road.is_blended());
    assert!(road.is_alpha_cut());
    assert!((road.property("ksAmbient").expect("ambient") - 0.8).abs() < 1e-6);
    assert_eq!(road.diffuse_texture(), Some("asphalt.dds"));
    let tree = &collector.materials[1];
    // The exporter writes foliage with the alpha-tested per-pixel shader, not `ksTree`.
    assert_eq!(tree.shader, "ksPerPixelAT");
    assert!(tree.is_alpha_cut());
    assert_eq!(tree.texture("txNormal"), Some("atlas_nm"));
}

#[test]
fn a_node_carries_the_transform_of_its_parents() {
    let (bytes, _) = write_kn5_bytes(&scene()).expect("write");
    let (collector, _) = collect(&bytes, false, true);
    let names: Vec<&str> = collector.nodes.iter().map(|node| node.0.as_str()).collect();
    assert_eq!(names, ["Root", "Group", "Inner", "1ROAD_strip", "TREE_c0_0"]);
    let group = collector
        .nodes
        .iter()
        .find(|node| node.0 == "Group")
        .expect("group");
    assert_eq!(group.1, 1);
    assert_eq!(
        &group.4[12..15],
        &[100.0, 5.0, -50.0],
        "a dummy keeps its own translation"
    );
    let inner = collector
        .nodes
        .iter()
        .find(|node| node.0 == "Inner")
        .expect("inner");
    assert_eq!(&inner.4[12..15], &[100.0, 6.0, -48.0]);
    // The mesh node inherits the transform of the dummies above it: its geometry is handed over
    // with that world matrix, so a vertex plus its matrix lands where the game draws it.
    let (_, positions, normals, uvs, indices, world) = collector
        .meshes
        .iter()
        .find(|mesh| mesh.0 == "1ROAD_strip")
        .expect("strip");
    assert_eq!(positions.len(), 4);
    assert_eq!(indices.len(), 6);
    assert_eq!(uvs[2], [1.0, 4.0]);
    assert_eq!(normals[0], [0.0, 1.0, 0.0]);
    let moved = transform_point(world, positions[0]);
    assert!((moved[0] - 97.0).abs() < 1e-4, "{moved:?}");
    assert!((moved[1] - 6.0).abs() < 1e-4, "{moved:?}");
    assert!((moved[2] + 48.0).abs() < 1e-4, "{moved:?}");
    // A direction ignores the translation.
    let direction = transform_direction(world, [0.0, 1.0, 0.0]);
    assert_eq!(direction, [0.0, 1.0, 0.0]);
}

#[test]
fn a_mesh_over_the_u16_limit_comes_back_in_parts() {
    let mut scene = Kn5Scene::with_default_materials();
    let vertices: Vec<Kn5Vertex> = (0..70_000)
        .map(|index| {
            let x = (index % 300) as f32;
            let z = (index / 300) as f32;
            Kn5Vertex::new([x, 0.0, z], [0.0, 1.0, 0.0], [x / 300.0, z / 300.0])
        })
        .collect();
    let indices: Vec<u32> = (0..69_990).collect();
    let mesh = Kn5Mesh::visual("big", vertices, indices, 0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(mesh));
    }
    let (bytes, write_stats) = write_kn5_bytes(&scene).expect("write");
    assert!(write_stats.split_meshes >= 1);
    let (collector, stats) = collect(&bytes, false, true);
    assert_eq!(collector.meshes.len(), 2, "the writer cut the mesh in two");
    assert_eq!(stats.mesh_nodes, 2);
    let total: usize = collector
        .meshes
        .iter()
        .map(|mesh| mesh.4.len())
        .sum();
    assert_eq!(total, 69_990);
}

#[test]
fn a_sink_that_wants_nothing_still_learns_the_counts() {
    let (bytes, write_stats) = write_kn5_bytes(&scene()).expect("write");
    let (collector, stats) = collect(&bytes, false, false);
    assert!(collector.meshes.is_empty());
    assert!(collector.texture_bytes.is_empty());
    assert_eq!(collector.nodes.len(), 5);
    assert_eq!(stats.mesh_nodes, 2);
    assert_eq!(stats.vertices as usize, write_stats.total_vertices);
    assert_eq!(stats.triangles as usize, write_stats.total_triangles);
    assert!(stats.stopped.is_none());
}

#[test]
fn a_truncated_file_ends_the_walk_with_an_error_and_no_panic() {
    let (bytes, _) = write_kn5_bytes(&scene()).expect("write");
    let cut = &bytes[..bytes.len() / 2];
    let mut collector = Collector {
        want_geometry: true,
        ..Collector::default()
    };
    let outcome = walk_kn5_reader(std::io::Cursor::new(cut), &mut collector);
    match outcome {
        Err(_) => {}
        Ok(stats) => {
            // A cut inside a payload the walker skips is invisible to it; anything it does read
            // ends with the reason written down instead of a panic.
            assert!(
                stats.stopped.is_some() || !stats.warnings.is_empty() || stats.mesh_nodes < 2,
                "a half file cannot look like a whole one: {stats:?}"
            );
        }
    }
}

#[test]
fn an_unknown_node_class_stops_the_walk_and_says_why() {
    // A file with a node of class 7 in the tree: the reader cannot know where the next node starts,
    // so it keeps what it read and stops.
    let mut bytes = Vec::new();
    bytes.extend_from_slice(b"sc6969");
    bytes.extend_from_slice(&5_i32.to_le_bytes());
    bytes.extend_from_slice(&0_i32.to_le_bytes()); // no textures
    bytes.extend_from_slice(&0_i32.to_le_bytes()); // no materials
    bytes.extend_from_slice(&7_i32.to_le_bytes()); // class 7
    bytes.extend_from_slice(&3_i32.to_le_bytes());
    bytes.extend_from_slice(b"odd");
    bytes.extend_from_slice(&0_i32.to_le_bytes()); // no children
    bytes.push(1);
    let mut collector = Collector::default();
    let stats = walk_kn5_reader(std::io::Cursor::new(&bytes), &mut collector).expect("no error");
    assert!(stats.stopped.is_some());
    assert_eq!(stats.nodes, 0);
    assert_eq!(stats.warnings.len(), 1);
    assert!(stats.warnings[0].contains("class 7"));
}

#[test]
fn a_file_from_a_writer_that_carries_the_version_word_round_trips() {
    let (bytes, _) = write_kn5_bytes(&scene()).expect("write");
    // A version 6 file has one more word after the version: the walker has to skip it.
    let mut bumped = Vec::with_capacity(bytes.len() + 4);
    bumped.extend_from_slice(&bytes[..6]);
    bumped.extend_from_slice(&6_i32.to_le_bytes());
    bumped.extend_from_slice(&0_i32.to_le_bytes());
    bumped.extend_from_slice(&bytes[10..]);
    let (collector, stats) = collect(&bumped, false, true);
    assert_eq!(collector.version, 6);
    assert_eq!(stats.mesh_nodes, 2);
    assert!(stats.stopped.is_none());
}

#[test]
fn matrices_follow_the_row_major_convention_of_the_format() {
    let translation = Transform4x4::from_translation(10.0, 20.0, 30.0);
    let inner = Transform4x4::from_translation(-1.0, -2.0, -3.0);
    let world = multiply(&translation.m, &inner.m);
    assert_eq!(&world[12..15], &[9.0, 18.0, 27.0]);
    // Applying an identity leaves a point alone.
    let identity = multiply(&translation.m, &[1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
    assert_eq!(&identity[12..15], &[10.0, 20.0, 30.0]);
    let point = transform_point(&world, [1.0, 1.0, 1.0]);
    assert_eq!(point, [10.0, 19.0, 28.0]);
}

#[test]
fn a_scene_on_disk_is_walked_the_same_way() {
    let dir = std::env::temp_dir().join(format!("kn5walk-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir");
    let path = dir.join("track.kn5");
    write_kn5_file(&scene(), &path).expect("write");
    let mut collector = Collector {
        want_geometry: true,
        want_texture: true,
        ..Collector::default()
    };
    let stats = terracorsa_ac_formats::kn5_walk::walk_kn5_file(&path, &mut collector).expect("walk");
    assert_eq!(stats.file_bytes, std::fs::metadata(&path).expect("meta").len());
    assert_eq!(stats.mesh_nodes, 2);
    assert_eq!(collector.texture_bytes.len(), 2);
    std::fs::remove_dir_all(&dir).ok();
}
