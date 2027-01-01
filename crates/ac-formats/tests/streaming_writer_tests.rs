// SPDX-License-Identifier: AGPL-3.0-or-later

//! The streaming writer must produce the same bytes as writing a pre-expanded tree, and every file
//! has to stand on its own.

use terracorsa_ac_formats::{
    prepare_kn5_scenes, write_kn5_bytes, AssettoCorsaExporter, Kn5ChunkInput, Kn5Mesh, Kn5Node,
    Kn5Scene, Kn5Vertex, SimExporter, TrackPackageInput, KN5_MAX_VERTICES_U16,
};

fn triangle_mesh(name: &str, triangles: usize, material_id: usize) -> Kn5Mesh {
    let mut vertices = Vec::with_capacity(triangles * 3);
    let mut indices = Vec::with_capacity(triangles * 3);
    for t in 0..triangles {
        let base = (t * 3) as u32;
        let x = t as f32 * 0.5;
        vertices.push(Kn5Vertex::new([x, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]));
        vertices.push(Kn5Vertex::new([x + 0.4, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]));
        vertices.push(Kn5Vertex::new([x, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]));
        indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
    Kn5Mesh::visual(name, vertices, indices, material_id)
}

/// An oversized mesh is cut into its parts where it stood, the shape the old pre-expanded tree
/// had, and the bytes are identical: the cut is only prepared one mesh at a time.
#[test]
fn an_oversized_mesh_is_written_exactly_as_the_expanded_tree_would_be() {
    let big = triangle_mesh("1ROAD_big", 24_000, 0);
    assert!(big.vertices.len() > KN5_MAX_VERTICES_U16);

    let mut streaming = Kn5Scene::with_default_assets().expect("defaults");
    if let Kn5Node::Dummy { children, .. } = &mut streaming.root {
        children.push(Kn5Node::Mesh(big.clone()));
    }

    // The reference: the parts put where the mesh stood, as the old writer's expanded tree left
    // them.
    let parts = terracorsa_ac_formats::split_mesh_16bit(&big, KN5_MAX_VERTICES_U16).expect("split");
    let mut reference = Kn5Scene::with_default_assets().expect("defaults");
    if let Kn5Node::Dummy { children, .. } = &mut reference.root {
        children.extend(parts.into_iter().map(Kn5Node::Mesh));
    }

    let (streamed, stats) = write_kn5_bytes(&streaming).expect("streamed bytes");
    let (expected, expected_stats) = write_kn5_bytes(&reference).expect("reference bytes");

    assert_eq!(stats.split_meshes, 1);
    assert_eq!(stats.total_vertices, expected_stats.total_vertices);
    assert_eq!(stats.total_triangles, expected_stats.total_triangles);
    assert_eq!(streamed, expected, "the streaming cut must not change a byte");
}

/// A mesh that stands on its own, not under a dummy, keeps the wrapping node the old writer gave
/// it around its parts.
#[test]
fn an_oversized_root_mesh_is_wrapped_in_a_dummy_named_after_it() {
    let big = triangle_mesh("1ROAD_root", 24_000, 0);
    let parts =
        terracorsa_ac_formats::split_mesh_16bit(&big, KN5_MAX_VERTICES_U16).expect("split");

    let mut scene = Kn5Scene::with_default_assets().expect("defaults");
    scene.root = Kn5Node::Mesh(big);

    let mut reference = Kn5Scene::with_default_assets().expect("defaults");
    reference.root = Kn5Node::dummy(
        "1ROAD_root",
        terracorsa_ac_formats::Transform4x4::identity(),
        parts.into_iter().map(Kn5Node::Mesh).collect(),
    );

    let (streamed, stats) = write_kn5_bytes(&scene).expect("streamed bytes");
    let (expected, _) = write_kn5_bytes(&reference).expect("reference bytes");
    assert_eq!(stats.split_meshes, 1);
    assert_eq!(streamed, expected);
}

/// A mesh under the limit is written with the material checks of the unsplit path.
#[test]
fn a_small_mesh_keeps_its_name_and_its_index_count() {
    let small = triangle_mesh("1ROAD_small", 8, 0);
    let mut scene = Kn5Scene::with_default_assets().expect("defaults");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(small));
    }
    let (bytes, stats) = write_kn5_bytes(&scene).expect("bytes");
    assert_eq!(stats.split_meshes, 0);
    assert_eq!(stats.total_triangles, 8);
    assert!(
        bytes.windows(11).any(|window| window == b"1ROAD_small"),
        "the mesh keeps its own name"
    );
}

/// Every `.kn5` carries the textures its own materials name: the game does not look for them in the
/// other files of the track, and a file that relies on a neighbour comes out magenta.
#[test]
fn every_file_carries_the_textures_its_materials_name() {
    use terracorsa_ac_formats::{walk_kn5_file, Kn5MaterialEntry, Kn5Sink, Kn5TextureEntry};
    #[derive(Default)]
    struct Names {
        carried: Vec<String>,
        bound: Vec<String>,
    }
    impl Kn5Sink for Names {
        fn texture(&mut self, _index: usize, entry: &Kn5TextureEntry) {
            self.carried.push(entry.name.clone());
        }
        fn material(&mut self, _index: usize, entry: &Kn5MaterialEntry) {
            self.bound
                .extend(entry.mappings.iter().map(|mapping| mapping.texture.clone()));
        }
    }
    let out = std::env::temp_dir().join(format!("terracorsa_own_textures_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let mut input = two_cells_with_their_own_photo();
    let report = AssettoCorsaExporter::new()
        .export_streaming(&mut input, &out, |_, _| {})
        .expect("export");
    assert_eq!(report.kn5_files.len(), 2);
    for file in &report.kn5_files {
        let mut names = Names::default();
        walk_kn5_file(&out.join(file), &mut names).expect("walk");
        assert!(!names.bound.is_empty(), "{file} binds textures");
        for texture in &names.bound {
            assert!(names.carried.contains(texture), "{file} names {texture} without carrying it");
        }
    }
    let _ = std::fs::remove_dir_all(&out);
}

/// `prepare_kn5_scenes` still returns one scene per chunk with its own textures attached.
#[test]
fn preparing_scenes_keeps_every_chunk_with_its_textures() {
    let mut input = TrackPackageInput::default();
    let mut scene = Kn5Scene::with_default_materials();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_tile_0_0",
            vec![
                Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([5.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                Kn5Vertex::new([0.0, 0.0, 5.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            ],
            vec![0, 1, 2],
            2,
        )));
    }
    input.kn5_chunks.push(Kn5ChunkInput::new("track.kn5", scene));
    let scenes = prepare_kn5_scenes(&input).expect("prepare");
    assert_eq!(scenes.len(), 1);
    assert!(
        !scenes[0].textures.is_empty(),
        "the prepared scene carries the default textures its material binds"
    );
}

/// Two chunks of a stage, each drawing the ground of its own cell with that cell's aerial photo.
fn two_cells_with_their_own_photo() -> TrackPackageInput {
    let tile = |x: i32| terracorsa_ac_formats::TerrainTileTexture {
        cell_x: x,
        cell_z: 0,
        slot: terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
        material: terracorsa_ac_formats::terrain_tile_material_name(
            x,
            0,
            terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
        ),
        texture_name: format!("terrain_r{x}c0.png"),
        bytes: terracorsa_ac_formats::generate_procedural_png(
            terracorsa_ac_formats::ProceduralTextureKind::Grass,
            64,
        )
        .expect("grass"),
        plain: true,
        synthetic: false,
        tile_size_m: 600.0,
    };
    let mut input = TrackPackageInput::default();
    input.slug = "moved_photos".to_string();
    input.name = "Moved Photos".to_string();
    input.track_kind = terracorsa_ac_formats::TrackKind::RallyStage;
    input.terrain_tiles = vec![tile(0), tile(1)];
    for x in 0..2 {
        let mut scene = Kn5Scene::with_default_materials();
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(Kn5Mesh::visual(
                format!("1GRASS_tile_{x}_0"),
                vec![
                    Kn5Vertex::new([x as f32 * 10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                    Kn5Vertex::new(
                        [x as f32 * 10.0 + 5.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [1.0, 0.0],
                    ),
                    Kn5Vertex::new([x as f32 * 10.0, 0.0, 5.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
                ],
                vec![0, 1, 2],
                2,
            )));
        }
        input
            .kn5_chunks
            .push(Kn5ChunkInput::new(format!("tile_r0_c{x}.kn5"), scene));
    }
    input
}

/// The aerial photo a file reads last is moved into its scene instead of copied, and the files come
/// out exactly as they do when every photo is copied: the build does not hold the photos twice.
#[test]
fn the_aerial_photo_of_the_last_file_is_moved_out_of_the_staged_table() {
    let base = std::env::temp_dir().join(format!("terracorsa_moved_photos_{}", std::process::id()));
    let copied_dir = base.join("copied");
    let streamed_dir = base.join("streamed");
    let _ = std::fs::remove_dir_all(&base);

    let copied_input = two_cells_with_their_own_photo();
    let mut streamed_input = copied_input.clone();
    let exporter = AssettoCorsaExporter::new();
    let copied = exporter
        .export(&copied_input, &copied_dir)
        .expect("copied export");
    let streamed = exporter
        .export_streaming(&mut streamed_input, &streamed_dir, |_, _| {})
        .expect("streaming export");

    assert_eq!(copied.kn5_files, streamed.kn5_files);
    for file in &copied.kn5_files {
        let copied_bytes = std::fs::read(copied_dir.join(file)).expect("copied kn5");
        let streamed_bytes = std::fs::read(streamed_dir.join(file)).expect("streamed kn5");
        assert_eq!(
            copied_bytes, streamed_bytes,
            "{file} must come out the same whether the photo is moved or copied"
        );
    }

    assert!(
        streamed_input
            .terrain_tiles
            .iter()
            .all(|tile| tile.bytes.is_empty()),
        "every photo was moved into the scene that read it last"
    );
    assert!(
        copied_input
            .terrain_tiles
            .iter()
            .all(|tile| !tile.bytes.is_empty()),
        "the copying path leaves the staged photos where they were"
    );

    let _ = std::fs::remove_dir_all(&base);
}

/// A photo two files read stays in the table until the second one: taking it for the first would
/// strip the ground of the file written after it.
#[test]
fn a_photo_two_files_read_is_only_taken_by_the_last_of_them() {
    let base = std::env::temp_dir().join(format!("terracorsa_shared_photo_{}", std::process::id()));
    let copied_dir = base.join("copied");
    let streamed_dir = base.join("streamed");
    let _ = std::fs::remove_dir_all(&base);

    let mut copied_input = two_cells_with_their_own_photo();
    // One photo, two files: the first binds it, so the second is the one that may take it.
    copied_input.terrain_tiles.truncate(1);
    for chunk in &mut copied_input.kn5_chunks {
        if let Kn5Node::Dummy { children, .. } = &mut chunk.scene.root {
            children.clear();
            children.push(Kn5Node::Mesh(Kn5Mesh::visual(
                "1GRASS_tile_0_0",
                vec![
                    Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                    Kn5Vertex::new([5.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                    Kn5Vertex::new([0.0, 0.0, 5.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
                ],
                vec![0, 1, 2],
                2,
            )));
        }
    }
    let mut streamed_input = copied_input.clone();

    let exporter = AssettoCorsaExporter::new();
    let copied = exporter
        .export(&copied_input, &copied_dir)
        .expect("copied export");
    let streamed = exporter
        .export_streaming(&mut streamed_input, &streamed_dir, |_, _| {})
        .expect("streaming export");

    assert_eq!(copied.kn5_files, streamed.kn5_files);
    for file in &copied.kn5_files {
        let expected = std::fs::read(copied_dir.join(file)).expect("copied kn5");
        let actual = std::fs::read(streamed_dir.join(file)).expect("streamed kn5");
        assert_eq!(
            expected, actual,
            "{file}: the shared photo has to reach every file that binds it"
        );
        assert!(
            actual
                .windows(b"terrain_r0c0.dds".len())
                .any(|w| w == b"terrain_r0c0.dds"),
            "{file} names the shared photo"
        );
    }

    let _ = std::fs::remove_dir_all(&base);
}

/// A heavy chunk followed by lighter ones: the streaming export writes the smallest file first and
/// the biggest last, so the big scene is prepared once the small ones have let go of theirs. The
/// `models.ini` and the file list keep the order the chunks came in.
#[test]
fn the_export_writes_the_smallest_chunks_first_and_keeps_the_lists_in_chunk_order() {
    let out = std::env::temp_dir().join(format!(
        "terracorsa_smallest_first_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&out);

    let heavy = triangle_mesh("1ROAD_heavy", 400, 0);
    let mut big_scene = Kn5Scene::with_default_materials();
    if let Kn5Node::Dummy { children, .. } = &mut big_scene.root {
        for _ in 0..4 {
            children.push(Kn5Node::Mesh(heavy.clone()));
        }
    }
    let light = |name: &str| {
        let mut scene = Kn5Scene::with_default_materials();
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(triangle_mesh(name, 4, 0)));
        }
        scene
    };
    let mut input = TrackPackageInput::default();
    input.slug = "smallest_first".to_string();
    input.name = "Smallest First".to_string();
    input.kn5_chunks = vec![
        Kn5ChunkInput::new("big.kn5", big_scene),
        Kn5ChunkInput::new("a.kn5", light("1ROAD_a")),
        Kn5ChunkInput::new("b.kn5", light("1ROAD_b")),
    ];

    let mut visited: Vec<String> = Vec::new();
    AssettoCorsaExporter::new()
        .export_streaming(&mut input, &out, |filename, _| {
            visited.push(filename.to_string());
        })
        .expect("streaming export");

    let last = visited.last().expect("scenes visited");
    assert_eq!(last, "big.kn5", "the heaviest chunk is written last: {visited:?}");
    assert_eq!(visited.len(), 3);

    let models = std::fs::read_to_string(out.join("models.ini")).expect("models.ini");
    let big_at = models.find("FILE=big.kn5").expect("big.kn5 in models.ini");
    let a_at = models.find("FILE=a.kn5").expect("a.kn5 in models.ini");
    let b_at = models.find("FILE=b.kn5").expect("b.kn5 in models.ini");
    assert!(
        big_at < a_at && a_at < b_at,
        "models.ini keeps the order the chunks came in: {models}"
    );

    let _ = std::fs::remove_dir_all(&out);
}
