// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

use std::fs;
use std::path::PathBuf;

use terracorsa_ac_formats::{
    generate_dds_rgba8, generate_ext_config_ini, generate_models_ini, generate_surfaces_ini,
    generate_ui_track_json, render_outline_png, render_preview_png, split_mesh_16bit,
    tree_atlas_uv, read_ai_bytes, write_ai_bytes, write_kn5_bytes, AcFormatsError, MapProjection,
    CARD_PREVIEW_HEIGHT, CARD_PREVIEW_WIDTH,
    ProceduralTextureKind, DEFAULT_MATERIAL_NAMES,
    AcRallyExporterStub,
    append_prop_assets, sign_atlas_png, sign_atlas_uv, town_plate_textures, AiSplinePoint,
    AssettoCorsaExporter,
    AttributionSource, Kn5ChunkInput, Kn5Mesh, Kn5Node,
    Kn5Scene, Kn5Vertex, ModelEntry, SimExporter, SimulatorTarget, SpawnTransform, StreetLightInput,
    TrackKind, TrackPackageInput, TrackSpawns, AI_FORMAT_VERSION, AI_POINT_BYTES,
    AI_POINT_EXTRA_BYTES, CspLiveConfig, KN5_MAGIC, KN5_MAX_VERTICES_U16, KN5_VERSION,
};

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn read_bytes(&mut self, n: usize) -> &'a [u8] {
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        slice
    }

    fn read_u8(&mut self) -> u8 {
        self.read_bytes(1)[0]
    }

    fn read_u16(&mut self) -> u16 {
        u16::from_le_bytes(self.read_bytes(2).try_into().unwrap())
    }

    fn read_i32(&mut self) -> i32 {
        i32::from_le_bytes(self.read_bytes(4).try_into().unwrap())
    }

    fn read_f32(&mut self) -> f32 {
        f32::from_le_bytes(self.read_bytes(4).try_into().unwrap())
    }

    fn read_kn5_string(&mut self) -> String {
        let len = self.read_i32() as usize;
        let bytes = self.read_bytes(len);
        String::from_utf8(bytes.to_vec()).unwrap()
    }
}

fn read_node_recursive(cur: &mut Cursor<'_>, seen_nodes: &mut Vec<(i32, String, bool)>) {
    let class = cur.read_i32();
    let name = cur.read_kn5_string();
    let children_count = cur.read_i32();

    let mut is_renderable = false;
    match class {
        1 => {
            let _active = cur.read_u8();
            // Dummy: 16 floats
            for _ in 0..16 {
                let _ = cur.read_f32();
            }
        }
        2 => {
            let _active = cur.read_u8();
            let _cast_shadows = cur.read_u8();
            let _is_visible = cur.read_u8();
            let _is_transparent = cur.read_u8();
            let vcount = cur.read_i32() as usize;
            cur.read_bytes(vcount * 44);
            let icount = cur.read_i32() as usize;
            for _ in 0..icount {
                let idx = cur.read_u16();
                assert!((idx as usize) < vcount);
            }
            let _material_id = cur.read_i32();
            let _layer = cur.read_i32();
            let _lod_in = cur.read_f32();
            let _lod_out = cur.read_f32();
            for _ in 0..4 {
                let _ = cur.read_f32();
            }
            is_renderable = cur.read_u8() != 0;
        }
        other => panic!("unexpected node class {other}"),
    }

    seen_nodes.push((class, name, is_renderable));
    for _ in 0..children_count {
        read_node_recursive(cur, seen_nodes);
    }
}

#[test]
fn kn5_binary_layout_and_procedural_textures() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let road_verts = vec![
        Kn5Vertex::new([-4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([4.0, 0.0, 20.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        Kn5Vertex::new([-4.0, 0.0, 20.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    let road_indices = vec![0, 1, 2, 0, 2, 3];

    let visual = Kn5Mesh::visual("1ROAD_visual", road_verts.clone(), road_indices.clone(), 0);
    let wall_col = Kn5Mesh::collision("1WALL_guardrail", road_verts, road_indices, 3);

    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(visual));
        children.push(Kn5Node::Mesh(wall_col));
        children.push(Kn5Node::dummy(
            "AC_START_0",
            terracorsa_ac_formats::Transform4x4::from_position_and_forward(
                [0.0, 0.0, 2.0],
                [0.0, 0.0, 1.0],
            ),
            Vec::new(),
        ));
    }

    let (bytes, stats) = write_kn5_bytes(&scene).expect("write kn5");
    assert_eq!(stats.total_vertices, 8);
    assert_eq!(stats.total_triangles, 4);
    assert_eq!(stats.split_meshes, 0);

    let mut cur = Cursor::new(&bytes);
    assert_eq!(cur.read_bytes(6), KN5_MAGIC);
    assert_eq!(cur.read_i32(), KN5_VERSION);

    let tex_count = cur.read_i32();
    assert_eq!(tex_count, ProceduralTextureKind::ALL.len() as i32);
    for _ in 0..tex_count {
        assert_eq!(cur.read_i32(), 1);
        let _name = cur.read_kn5_string();
        let data_len = cur.read_i32() as usize;
        let data = cur.read_bytes(data_len);
        assert_eq!(&data[..4], b"DDS ");
    }

    let mat_count = cur.read_i32();
    assert_eq!(mat_count, DEFAULT_MATERIAL_NAMES.len() as i32);
    for _ in 0..mat_count {
        let _name = cur.read_kn5_string();
        let _shader = cur.read_kn5_string();
        let _blend = cur.read_u8();
        let _alpha_tested = cur.read_u8();
        let _depth = cur.read_i32();
        let prop_count = cur.read_i32();
        for _ in 0..prop_count {
            let _pname = cur.read_kn5_string();
            cur.read_bytes(10 * 4);
        }
        let map_count = cur.read_i32();
        for _ in 0..map_count {
            let _mname = cur.read_kn5_string();
            let _slot = cur.read_i32();
            let _tname = cur.read_kn5_string();
        }
    }

    let mut nodes = Vec::new();
    read_node_recursive(&mut cur, &mut nodes);
    assert_eq!(cur.pos, bytes.len(), "entire KN5 stream must be consumed");
    assert!(nodes.iter().any(|(c, n, _)| *c == 1 && n == "Root"));
    assert!(nodes.iter().any(|(c, n, r)| *c == 2 && n == "1ROAD_visual" && *r));
    assert!(nodes.iter().any(|(c, n, r)| *c == 2 && n == "1WALL_guardrail" && !*r));
    assert!(nodes.iter().any(|(c, n, _)| *c == 1 && n == "AC_START_0"));

    // Also verify optional DDS helper header
    let dds = generate_dds_rgba8(2, 2, &[255u8; 16]).expect("dds");
    assert_eq!(&dds[..4], b"DDS ");
    assert_eq!(dds.len(), 128 + 16);
}

#[test]
fn opaque_meshes_are_written_opaque_and_cast_shadows() {
    // Los flags del nodo malla deciden en AC la pasada de dibujado y las sombras. Si van
    // descolocados, todas las mallas acaban en la pasada de transparencias (la profundidad entre
    // casas y terreno se rompe) y ninguna proyecta sombra.
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = terracorsa_ac_formats::default_material_index("mat_grass");
    let tree = terracorsa_ac_formats::default_material_index("mat_tree");
    let markings = terracorsa_ac_formats::default_material_index("mat_markings");
    let verts = vec![
        Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        Kn5Vertex::new([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    let idx = vec![0, 1, 2, 0, 2, 3];
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_tile_0",
            verts.clone(),
            idx.clone(),
            grass,
        )));
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1TREE_0",
            verts.clone(),
            idx.clone(),
            tree,
        )));
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1ROAD_mark_0",
            verts.clone(),
            idx.clone(),
            markings,
        )));
        children.push(Kn5Node::Mesh(Kn5Mesh::collision(
            "1WALL_0",
            verts,
            idx,
            grass,
        )));
    }

    let (bytes, _) = write_kn5_bytes(&scene).expect("write kn5");
    let flags = mesh_node_flags(&bytes);
    let flags_of = |name: &str| {
        flags
            .iter()
            .find(|(n, _)| n == name)
            .unwrap_or_else(|| panic!("mesh {name} not written: {flags:?}"))
            .1
    };

    // [activo, proyecta sombra, visible, transparente]
    assert_eq!(
        flags_of("1GRASS_tile_0"),
        [1, 1, 1, 0],
        "the opaque grass tile must be in the opaque pass with shadows"
    );
    assert_eq!(
        flags_of("1TREE_0"),
        [1, 1, 1, 0],
        "mat_tree is alpha-tested, not blended: a hard alpha cut writes depth like an opaque \
         surface and belongs in the opaque pass, as in the Kunos tracks whose tree nodes carry \
         transparent = 0. Flagging it transparent puts every canopy in AC's sorted transparent \
         pass, where a far tree draws over a near trunk and the whole forest costs sorting."
    );
    assert_eq!(
        flags_of("1ROAD_mark_0"),
        [1, 1, 1, 1],
        "mat_markings really blends (AlphaBlend + DepthNoWrite), so it must stay in AC's \
         transparent pass: that is the half of the rule the alpha-tested tree was wrongly sharing"
    );
    assert_eq!(
        flags_of("1WALL_0"),
        [1, 0, 0, 0],
        "the physics-only collision mesh is invisible and casts no shadow"
    );
}

#[test]
fn physics_mesh_name_checks_digit_and_known_surface_key() {
    use terracorsa_ac_formats::{is_physics_mesh_name, Kn5Mesh};

    assert!(is_physics_mesh_name("1WALL_bldg_col_0_0"));
    assert!(is_physics_mesh_name("1WALL_barrier_0"));
    assert!(is_physics_mesh_name("1ROAD_core_0"));
    assert!(is_physics_mesh_name("2GRASS_tile_1_2"));
    assert!(!is_physics_mesh_name("bldg_10"));
    assert!(!is_physics_mesh_name("roof_bldg_10"));
    assert!(!is_physics_mesh_name("DECOR_bldg_wall_facade_0_0"));
    assert!(!is_physics_mesh_name("1POST_delineator_0"));
    assert!(!is_physics_mesh_name("WALL_no_digit"));

    let col = Kn5Mesh::collision("1WALL_bldg_col_0_0", Vec::new(), Vec::new(), 3);
    assert!(col.is_physics_mesh());
    assert!(!col.is_renderable);
    assert!(!col.is_visible);
    assert!(!col.cast_shadows);
}

#[test]
fn the_tree_material_is_alpha_tested_without_blending() {
    // Blending the canopy without depth sorting let the trunks show through the leaves in AC.
    let tree = terracorsa_ac_formats::Kn5Material::tree("mat_tree", "tree_atlas.png");
    assert_eq!(tree.blend_mode, terracorsa_ac_formats::BlendMode::Opaque);
    assert!(tree.alpha_tested);
    // The 3D crowns carry a spherical normal per corner: the per-pixel alpha-tested shader is what
    // shades that as a volume. The billboard shader lights a card flat and would waste them.
    assert_eq!(tree.shader, "ksPerPixelAT");
    assert!(tree
        .properties
        .iter()
        .any(|p| p.name == "ksDiffuse" && format!("{p:?}").contains("0.55")));
    let alpha_ref = tree
        .properties
        .iter()
        .find(|p| p.name == "ksAlphaRef")
        .expect("ksAlphaRef");
    assert!(
        format!("{alpha_ref:?}").contains("0.5"),
        "ksAlphaRef cuts at half: {alpha_ref:?}"
    );
    // Nothing but the atlas: a vegetation material that asked for a normal map or a detail layer
    // would need the Custom Shaders Patch to look right.
    assert_eq!(tree.texture_mappings.len(), 1);
    assert_eq!(tree.texture_mappings[0].name, "txDiffuse");
}

#[test]
fn a_mesh_marked_without_shadows_stays_visible_but_casts_none() {
    // El terreno lejano y el horizonte solo gastarían la pasada de sombras.
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = terracorsa_ac_formats::default_material_index("mat_grass");
    let verts = vec![
        Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
    ];
    let mut far = Kn5Mesh::visual("LAND_far_0", verts.clone(), vec![0, 1, 2], grass);
    far.no_shadows = true;
    far.lod_out = 6000.0;
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(far));
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_near",
            verts,
            vec![0, 1, 2],
            grass,
        )));
    }
    let (bytes, _) = write_kn5_bytes(&scene).expect("write kn5");
    let flags = mesh_node_flags(&bytes);
    let flags_of = |name: &str| flags.iter().find(|(n, _)| n == name).expect("mesh").1;
    // [activo, proyecta sombra, visible, transparente]
    assert_eq!(flags_of("LAND_far_0"), [1, 0, 1, 0]);
    assert_eq!(flags_of("1GRASS_near"), [1, 1, 1, 0]);
}

/// Los cuatro bytes de cabecera de cada nodo malla (activo, sombra, visible, transparente).
fn mesh_node_flags(bytes: &[u8]) -> Vec<(String, [u8; 4])> {
    let mut cur = Cursor::new(bytes);
    assert_eq!(cur.read_bytes(6), KN5_MAGIC);
    assert_eq!(cur.read_i32(), KN5_VERSION);

    let tex_count = cur.read_i32();
    for _ in 0..tex_count {
        let _active = cur.read_i32();
        let _name = cur.read_kn5_string();
        let data_len = cur.read_i32() as usize;
        cur.read_bytes(data_len);
    }
    let mat_count = cur.read_i32();
    for _ in 0..mat_count {
        let _name = cur.read_kn5_string();
        let _shader = cur.read_kn5_string();
        cur.read_bytes(2);
        let _depth = cur.read_i32();
        let prop_count = cur.read_i32();
        for _ in 0..prop_count {
            let _pname = cur.read_kn5_string();
            cur.read_bytes(10 * 4);
        }
        let map_count = cur.read_i32();
        for _ in 0..map_count {
            let _mname = cur.read_kn5_string();
            let _slot = cur.read_i32();
            let _tname = cur.read_kn5_string();
        }
    }

    let mut out = Vec::new();
    walk_mesh_nodes(&mut cur, &mut out);
    assert_eq!(cur.pos, bytes.len(), "entire KN5 stream must be consumed");
    out
}

fn walk_mesh_nodes(cur: &mut Cursor<'_>, out: &mut Vec<(String, [u8; 4])>) {
    let class = cur.read_i32();
    let name = cur.read_kn5_string();
    let children_count = cur.read_i32();
    match class {
        1 => {
            let _active = cur.read_u8();
            for _ in 0..16 {
                let _ = cur.read_f32();
            }
        }
        2 => {
            let flags = [
                cur.read_u8(),
                cur.read_u8(),
                cur.read_u8(),
                cur.read_u8(),
            ];
            out.push((name, flags));
            let vcount = cur.read_i32() as usize;
            cur.read_bytes(vcount * 44);
            let icount = cur.read_i32() as usize;
            cur.read_bytes(icount * 2);
            let _material = cur.read_i32();
            let _layer = cur.read_i32();
            let _lod_in = cur.read_f32();
            let _lod_out = cur.read_f32();
            cur.read_bytes(4 * 4);
            let _visible = cur.read_u8();
        }
        other => panic!("unexpected node class {other}"),
    }
    for _ in 0..children_count {
        walk_mesh_nodes(cur, out);
    }
}

#[test]
fn kn5_automatic_65k_vertex_splitting() {
    // 70,000 vertices arranged as independent triangles exceeds KN5_MAX_VERTICES_U16 (65,535)
    let tri_count = 24_000usize; // 72,000 vertices
    let mut vertices = Vec::with_capacity(tri_count * 3);
    let mut indices = Vec::with_capacity(tri_count * 3);
    for t in 0..tri_count {
        let base = (t * 3) as u32;
        let x = t as f32 * 0.5;
        vertices.push(Kn5Vertex::new([x, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]));
        vertices.push(Kn5Vertex::new([x + 0.4, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]));
        vertices.push(Kn5Vertex::new([x, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]));
        indices.push(base);
        indices.push(base + 1);
        indices.push(base + 2);
    }

    let big_road = Kn5Mesh::visual("1ROAD", vertices, indices, 0);
    let split = split_mesh_16bit(&big_road, KN5_MAX_VERTICES_U16).expect("split");
    assert_eq!(split.len(), 2);
    assert_eq!(split[0].name, "1ROAD_sub0");
    assert_eq!(split[1].name, "1ROAD_sub1");
    assert!(split[0].vertices.len() <= KN5_MAX_VERTICES_U16);
    assert!(split[1].vertices.len() <= KN5_MAX_VERTICES_U16);
    assert_eq!(
        split[0].indices.len() + split[1].indices.len(),
        tri_count * 3
    );

    let mut scene = Kn5Scene::with_default_assets().unwrap();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(big_road));
    }

    let (bytes, stats) = write_kn5_bytes(&scene).expect("write split kn5");
    assert_eq!(stats.split_meshes, 1);
    assert_eq!(stats.total_triangles, tri_count);

    // Parse back and confirm 1ROAD_sub0 and 1ROAD_sub1 appear as valid u16 meshes
    let mut cur = Cursor::new(&bytes);
    cur.read_bytes(10);
    let tex_count = cur.read_i32();
    for _ in 0..tex_count {
        cur.read_i32();
        let _ = cur.read_kn5_string();
        let len = cur.read_i32() as usize;
        cur.read_bytes(len);
    }
    let mat_count = cur.read_i32();
    for _ in 0..mat_count {
        let _ = cur.read_kn5_string();
        let _ = cur.read_kn5_string();
        cur.read_bytes(2 + 4);
        let pc = cur.read_i32();
        for _ in 0..pc {
            let _ = cur.read_kn5_string();
            cur.read_bytes(40);
        }
        let mc = cur.read_i32();
        for _ in 0..mc {
            let _ = cur.read_kn5_string();
            cur.read_i32();
            let _ = cur.read_kn5_string();
        }
    }
    let mut nodes = Vec::new();
    read_node_recursive(&mut cur, &mut nodes);
    assert!(nodes.iter().any(|(_, n, _)| n == "1ROAD_sub0"));
    assert!(nodes.iter().any(|(_, n, _)| n == "1ROAD_sub1"));
}

#[test]
fn ai_binary_layout_verification() {
    let pts: Vec<AiSplinePoint> = (0..10)
        .map(|i| AiSplinePoint::new([0.0, 0.0, i as f32 * 10.0], 4.5))
        .collect();

    let bytes = write_ai_bytes(&pts, false, Some(12_345)).expect("write ai");
    let file = read_ai_bytes(&bytes).expect("read ai");
    let n = file.points.len();
    let expected_len = 16 + n * AI_POINT_BYTES + 4 + n * AI_POINT_EXTRA_BYTES + 4;
    assert_eq!(bytes.len(), expected_len);
    assert_eq!(file.header.header_version, AI_FORMAT_VERSION);
    assert_eq!(file.header.lap_time, 12_345);
    assert_eq!(file.header.sample_count, 0);
    assert_eq!(file.header.point_count as usize, n);
    assert!(!file.has_grid);

    // The 90 m source straight becomes one point per metre, ids 0..n-1 in a 32-bit field.
    assert_eq!(n, 91);
    for (i, point) in file.points.iter().enumerate() {
        assert_eq!(point.id, i as i32);
        assert!((point.z - i as f32).abs() < 1e-3);
        assert!(point.y.abs() < 1e-6);
        if i == 0 {
            assert_eq!(point.dist, 0.0);
        } else {
            assert!((point.dist - i as f32).abs() < 0.05);
        }
    }

    for extra in &file.extras {
        assert!((extra.normal[1] - 1.0).abs() < 1e-4);
        assert!(extra.forward[2] > 0.9);
        assert_eq!(extra.side_left, 4.5);
        assert_eq!(extra.side_right, 4.5);
    }
}

#[test]
fn models_ini_single_and_multichunk_and_surfaces() {
    let single = generate_models_ini(&[ModelEntry::new("track.kn5", 0.0, 0.0)]);
    assert!(single.contains("[MODEL_0]"));
    assert!(single.contains("FILE=track.kn5"));

    let multi = generate_models_ini(&[
        ModelEntry::new("tile_0_0.kn5", 0.0, 2500.0),
        ModelEntry::new("tile_0_1.kn5", 0.0, 2500.0),
    ]);
    assert!(multi.contains("[MODEL_0]"));
    assert!(multi.contains("FILE=tile_0_0.kn5"));
    assert!(multi.contains("LOD_IN=0"));
    assert!(multi.contains("LOD_OUT=2500"));
    assert!(multi.contains("[MODEL_1]"));
    assert!(multi.contains("FILE=tile_0_1.kn5"));

    let surfaces = generate_surfaces_ini(false);
    for key in [
        "ROAD", "PITLANE", "PAVEMENT", "KERB", "GRASS", "SAND", "DIRT", "GRAVEL", "WATER", "SNOW",
        "LOOSE",
    ] {
        assert!(
            surfaces.contains(&format!("KEY={key}")),
            "missing surface {key}"
        );
    }
    assert!(surfaces.contains("_EXT_SURFACE_TYPE=GRAVEL"));

    let ext = generate_ext_config_ini(
        37.1773,
        -3.5986,
        &[StreetLightInput {
            position: [10.0, 7.0, 25.0],
            ..Default::default()
        }],
    );
    assert!(ext.contains("[BASIC]"));
    assert!(ext.contains("LATITUDE=37.177300"));
    assert!(ext.contains("[RAIN_FX]"));
    assert!(ext.contains("[LIGHT_0]"));
}

#[test]
fn csp_live_lua_and_full_ac_exporter_end_to_end() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_ac_formats_test_track");
    let _ = fs::remove_dir_all(&tmp_dir);

    let mut scene_a = Kn5Scene::with_default_assets().unwrap();
    let mesh_a = Kn5Mesh::visual(
        "1ROAD_0",
        vec![
            Kn5Vertex::new([-4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([4.0, 0.0, 50.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([-4.0, 0.0, 50.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        0,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene_a.root {
        children.push(Kn5Node::Mesh(mesh_a));
    }

    let mut scene_b = Kn5Scene::with_default_assets().unwrap();
    let mesh_b = Kn5Mesh::visual(
        "1ROAD_1",
        vec![
            Kn5Vertex::new([-4.0, 0.5, 50.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([4.0, 0.5, 50.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([4.0, 1.0, 100.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([-4.0, 1.0, 100.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        0,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene_b.root {
        children.push(Kn5Node::Mesh(mesh_b));
    }

    let mut starts = Vec::new();
    for i in 0..12 {
        starts.push(SpawnTransform::new([0.0, 0.1, 4.0 + i as f32 * 3.0], [0.0, 0.0, 1.0]));
    }
    let mut pits = Vec::new();
    for i in 0..8 {
        pits.push(SpawnTransform::new([6.0, 0.1, 4.0 + i as f32 * 4.0], [0.0, 0.0, 1.0]));
    }

    let input = TrackPackageInput {
        slug: "sierra_test".to_string(),
        name: "Sierra Test Stage".to_string(),
        description: "Test rally stage".to_string(),
        country: "Spain".to_string(),
        city: "Granada".to_string(),
        author: "TerraCorsa".to_string(),
        tags: vec!["rally".to_string(), "spain".to_string()],
        track_kind: TrackKind::RallyStage,
        length_m: 100.0,
        width_m: 8.0,
        pitboxes: 8,
        grid_slots: None,
        origin_lat: 37.1,
        origin_lon: -3.5,
        data_sources: vec![AttributionSource::OpenStreetMap],
        provider_attributions: Vec::new(),
        kn5_chunks: vec![
            Kn5ChunkInput::new("tile_0_0.kn5", scene_a).with_lod(0.0, 2500.0),
            Kn5ChunkInput::new("tile_0_1.kn5", scene_b).with_lod(0.0, 2500.0),
        ],
        spawns: TrackSpawns {
            starts,
            pits,
            hotlap_start: Some(SpawnTransform::new([0.0, 0.1, 2.0], [0.0, 0.0, 1.0])),
            ab_start: Some((
                SpawnTransform::new([-4.0, 0.0, 5.0], [0.0, 0.0, 1.0]),
                SpawnTransform::new([4.0, 0.0, 5.0], [0.0, 0.0, 1.0]),
            )),
            ab_finish: Some((
                SpawnTransform::new([-4.0, 1.0, 95.0], [0.0, 0.0, 1.0]),
                SpawnTransform::new([4.0, 1.0, 95.0], [0.0, 0.0, 1.0]),
            )),
            timing_gates: vec![(
                SpawnTransform::new([-4.0, 0.5, 50.0], [0.0, 0.0, 1.0]),
                SpawnTransform::new([4.0, 0.5, 50.0], [0.0, 0.0, 1.0]),
            )],
        },
        fast_lane: vec![
            AiSplinePoint::new([0.0, 0.0, 0.0], 4.0),
            AiSplinePoint::new([0.0, 0.5, 50.0], 4.0),
            AiSplinePoint::new([0.0, 1.0, 100.0], 4.0),
        ],
        street_lights: vec![StreetLightInput::default()],
        cameras: Vec::new(),
        outline_points: Vec::new(),
        sun_pitch_deg: 35.0,
        sun_heading_deg: 45.0,
        enable_csp_live: true,
        csp_live_config: CspLiveConfig {
            daemon_token: "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"
                .to_string(),
            ..CspLiveConfig::default()
        },
        terrain_ortho_texture: None,
        terrain_tiles: Vec::new(),
        terrain_tile_size_m: 0.0,
        used_surfaces: Vec::new(),
        preview_photo: None,
        photo_textures: Vec::new(),
        tree_atlas_png: None,
        sign_atlas_png: None,
        flat_terrain_by_choice: false,
    };

    let exporter = AssettoCorsaExporter::new();
    assert_eq!(exporter.target(), SimulatorTarget::AssettoCorsa);
    assert!(exporter.is_supported());

    let report = exporter.export(&input, &tmp_dir).expect("export track");
    assert_eq!(report.kn5_files, vec!["tile_0_0.kn5", "tile_0_1.kn5"]);

    for rel in [
        "tile_0_0.kn5",
        "tile_0_1.kn5",
        "models.ini",
        "ai/fast_lane.ai",
        "ai/pit_lane.ai",
        "data/surfaces.ini",
        "data/cameras.ini",
        "data/lighting.ini",
        "data/map.ini",
        "map.png",
        "ui/outline.png",
        "ui/preview.png",
        "ui/ui_track.json",
        "README_TRACK.txt",
        "ATTRIBUTION.txt",
        "extension/ext_config.ini",
        "extension/lua/script.lua",
    ] {
        assert!(tmp_dir.join(rel).exists(), "missing expected output {rel}");
    }

    // The two card images are superposed by Content Manager, so they share one 16:9 canvas; the
    // in-game map keeps its own square-ish canvas and its `map.ini` must describe it.
    let (ow, oh, _) = decode_rgba_png(&fs::read(tmp_dir.join("ui/outline.png")).unwrap());
    let (pw, ph, _) = decode_rgba_png(&fs::read(tmp_dir.join("ui/preview.png")).unwrap());
    assert_eq!((ow, oh), (pw, ph), "the card images must have the same size");
    assert_eq!((ow, oh), (CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT));
    assert_eq!(ow * 9, oh * 16, "the card images have to be 16:9");

    let map_ini = fs::read_to_string(tmp_dir.join("data/map.ini")).unwrap();
    let ini_value = |key: &str| -> u32 {
        map_ini
            .lines()
            .find_map(|line| line.strip_prefix(&format!("{key}=")))
            .and_then(|value| value.trim().parse().ok())
            .unwrap_or_else(|| panic!("map.ini has no {key}: {map_ini}"))
    };
    let (mw, mh, _) = decode_rgba_png(&fs::read(tmp_dir.join("map.png")).unwrap());
    assert_eq!(
        (mw, mh),
        (ini_value("WIDTH"), ini_value("HEIGHT")),
        "map.png must be the canvas map.ini describes"
    );

    let kn5_0 = fs::read(tmp_dir.join("tile_0_0.kn5")).unwrap();
    assert_eq!(&kn5_0[..10], b"sc6969\x05\x00\x00\x00");

    let surfaces = fs::read_to_string(tmp_dir.join("data/surfaces.ini")).unwrap();
    assert!(surfaces.contains("[_SCRIPTING_PHYSICS]"));
    assert!(surfaces.contains("ALLOW_TRACK_SCRIPTS=1"));
    assert!(surfaces.contains("WAV_PITCH=extended-0"));

    let lua = fs::read_to_string(tmp_dir.join("extension/lua/script.lua")).unwrap();
    assert!(lua.contains("ac.getCar(0)"));
    assert!(lua.contains("car.velocity"));
    assert!(lua.contains("LOOKAHEAD_SECONDS = 12.0"));
    assert!(lua.contains("CELL_SIZE = 500.0"));
    assert!(lua.contains("UNLOAD_RADIUS = 1500.0"));
    assert!(lua.contains("CHECK_INTERVAL = 0.500"));
    assert!(lua.contains("http://127.0.0.1:41077"));
    assert!(lua.contains("/api/live/cell?slug="));
    assert!(
        lua.contains("&token=") && lua.contains("0123456789abcdef0123456789abcdef"),
        "the in-game script must carry the token the daemon will ask for: {lua}"
    );
    assert!(lua.contains("web.request"));
    assert!(lua.contains("loadKN5Async"));
    assert!(lua.contains("physics.addTrackSurface"));
    assert!(lua.contains("physics.RigidBody"));
    assert!(lua.contains(":dispose()"));
    assert!(lua.contains("tile_0_0.kn5"));
    assert!(lua.contains("tile_0_1.kn5"));

    let manifest_raw = fs::read_to_string(tmp_dir.join("extension/lua/cell_manifest.json")).unwrap();
    let manifest: serde_json::Value = serde_json::from_str(&manifest_raw).unwrap();
    assert_eq!(manifest["slug"], "sierra_test");
    assert_eq!(manifest["daemon_url"], "http://127.0.0.1:41077");
    assert_eq!(
        manifest["daemon_token"],
        "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"
    );
    assert_eq!(manifest["cell_size_m"], 500.0);
    assert_eq!(manifest["lookahead_s"], 12.0);

    let ui_json = fs::read_to_string(tmp_dir.join("ui/ui_track.json")).unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&ui_json).unwrap();
    assert_eq!(parsed["name"], "Sierra Test Stage");
    assert_eq!(parsed["run"], "point to point");

    let stub = AcRallyExporterStub::new();
    assert_eq!(stub.target(), SimulatorTarget::AssettoCorsaRally);
    assert!(!stub.is_supported());
    assert!(matches!(
        stub.export(&input, &tmp_dir),
        Err(AcFormatsError::UnsupportedSimulator(_))
    ));
    let manifest = stub.planned_manifest(&input).unwrap();
    assert!(manifest.contains("Assetto Corsa Rally"));

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn configurable_grid_slots_24_cars_and_defaults() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_ac_formats_grid_24_test");
    let _ = fs::remove_dir_all(&tmp_dir);

    let mut scene = Kn5Scene::with_default_assets().unwrap();
    let road = Kn5Mesh::visual(
        "1ROAD_0",
        vec![
            Kn5Vertex::new([-5.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([5.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([5.0, 0.0, 200.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([-5.0, 0.0, 200.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        0,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(road));
    }

    let input = TrackPackageInput {
        slug: "grid_24_test".to_string(),
        name: "Grid 24 Test".to_string(),
        track_kind: TrackKind::Circuit,
        length_m: 200.0,
        grid_slots: Some(24),
        kn5_chunks: vec![Kn5ChunkInput::new("track.kn5", scene)],
        fast_lane: vec![
            AiSplinePoint::new([0.0, 0.0, 0.0], 5.0),
            AiSplinePoint::new([0.0, 0.0, 100.0], 5.0),
            AiSplinePoint::new([0.0, 0.0, 200.0], 5.0),
        ],
        ..Default::default()
    };

    let exporter = AssettoCorsaExporter::new();
    exporter.export(&input, &tmp_dir).expect("export 24 grid");

    let ui_json = fs::read_to_string(tmp_dir.join("ui/ui_track.json")).unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&ui_json).unwrap();
    assert_eq!(parsed["pitboxes"], "24");

    let kn5_bytes = fs::read(tmp_dir.join("track.kn5")).unwrap();
    let mut cur = Cursor::new(&kn5_bytes);
    assert_eq!(cur.read_bytes(6), KN5_MAGIC);
    assert_eq!(cur.read_i32(), KN5_VERSION);
    let tex_count = cur.read_i32();
    for _ in 0..tex_count {
        cur.read_i32();
        let _ = cur.read_kn5_string();
        let len = cur.read_i32() as usize;
        cur.read_bytes(len);
    }
    let mat_count = cur.read_i32();
    for _ in 0..mat_count {
        let _ = cur.read_kn5_string();
        let _ = cur.read_kn5_string();
        cur.read_bytes(2 + 4);
        let pc = cur.read_i32();
        for _ in 0..pc {
            let _ = cur.read_kn5_string();
            cur.read_bytes(40);
        }
        let mc = cur.read_i32();
        for _ in 0..mc {
            let _ = cur.read_kn5_string();
            cur.read_i32();
            let _ = cur.read_kn5_string();
        }
    }
    let mut nodes = Vec::new();
    read_node_recursive(&mut cur, &mut nodes);
    for i in 0..24 {
        let start_name = format!("AC_START_{i}");
        let pit_name = format!("AC_PIT_{i}");
        assert!(
            nodes.iter().any(|(c, n, _)| *c == 1 && n == &start_name),
            "missing {start_name}"
        );
        assert!(
            nodes.iter().any(|(c, n, _)| *c == 1 && n == &pit_name),
            "missing {pit_name}"
        );
    }
    assert!(!nodes.iter().any(|(_, n, _)| n == "AC_START_24"));
    assert!(!nodes.iter().any(|(_, n, _)| n == "AC_PIT_24"));

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn kn5_texture_cache_and_preallocated_write_are_fast_and_exact() {
    let first = terracorsa_ac_formats::generate_default_textures().unwrap();
    let second = terracorsa_ac_formats::cached_default_textures().unwrap();
    assert_eq!(first.len(), ProceduralTextureKind::ALL.len());
    assert_eq!(first.len(), second.len());
    for (a, b) in first.iter().zip(second.iter()) {
        assert_eq!(a.name, b.name);
        assert_eq!(a.data, b.data);
    }

    // Build a 10,000-vertex mesh to verify exact Vec pre-allocation and speed.
    let mut scene = Kn5Scene::with_default_assets().unwrap();
    let vertices: Vec<Kn5Vertex> = (0..10_000)
        .map(|i| Kn5Vertex::new([i as f32 * 0.1, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]))
        .collect();
    let mut indices = Vec::with_capacity(9_999 * 3);
    for i in 0..9_998 {
        indices.push(i as u32);
        indices.push((i + 1) as u32);
        indices.push((i + 2) as u32);
    }
    let mesh = Kn5Mesh::visual("1ROAD_PERF", vertices, indices, 0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(mesh));
    }

    let estimated = terracorsa_ac_formats::estimate_kn5_byte_size(&scene);
    let started = std::time::Instant::now();
    let (bytes, stats) = write_kn5_bytes(&scene).unwrap();
    let first = started.elapsed();
    // The first write encodes every texture to BC3 with its mip chain, and the default asset set
    // carries the tree atlas: at 4096 px that is tens of megabytes of blocks and a few seconds of
    // CPU, paid once per process. What has to stay cheap is the write itself, measured with the
    // DDS cache warm as the median of a few writes: a single timing fails whenever the machine is
    // busy compiling.
    let mut timings = Vec::new();
    for _ in 0..5 {
        let started = std::time::Instant::now();
        let (again, _) = write_kn5_bytes(&scene).unwrap();
        timings.push(started.elapsed());
        assert_eq!(again, bytes, "the same scene must write the same bytes");
    }
    timings.sort();
    let elapsed = timings[timings.len() / 2];

    assert_eq!(stats.total_vertices, 10_000);
    assert_eq!(stats.split_meshes, 0);
    assert_eq!(&bytes[0..6], KN5_MAGIC);
    assert_eq!(bytes.len(), estimated);
    assert_eq!(bytes.capacity(), bytes.len());
    assert!(
        first.as_secs() < 120,
        "encoding the textures of the default set is not the write's business: {first:?}"
    );
    assert!(
        elapsed.as_millis() < 1_000,
        "unexpectedly slow kn5 encode with a warm texture cache: {elapsed:?}"
    );
}

#[test]
fn attribution_file_lists_only_the_sources_used_by_the_track() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_ac_formats_attribution_test");
    let _ = fs::remove_dir_all(&tmp_dir);

    let scene = Kn5Scene::with_default_assets().unwrap();
    let input = TrackPackageInput {
        slug: "attribution_test".to_string(),
        name: "Attribution Test".to_string(),
        kn5_chunks: vec![Kn5ChunkInput::new("track.kn5", scene)],
        fast_lane: vec![
            AiSplinePoint::new([0.0, 0.0, -20.0], 4.0),
            AiSplinePoint::new([0.0, 0.0, 20.0], 4.0),
        ],
        data_sources: vec![
            AttributionSource::OpenStreetMap,
            AttributionSource::IgnMdt,
            AttributionSource::Pnoa,
        ],
        ..Default::default()
    };

    AssettoCorsaExporter::new()
        .export(&input, &tmp_dir)
        .expect("export attributed track");

    let text =
        fs::read_to_string(tmp_dir.join("ATTRIBUTION.txt")).expect("ATTRIBUTION.txt missing");
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 4, "unexpected ATTRIBUTION.txt:\n{text}");
    assert_eq!(lines[0], "Generated with TerraCorsa (AGPL-3.0-or-later)");
    assert!(text.contains(
        "Map data © OpenStreetMap contributors, available under the Open Database License (ODbL) 1.0 — https://www.openstreetmap.org/copyright"
    ));
    assert!(text.contains(
        "Elevation: MDT © Instituto Geográfico Nacional de España (CC BY 4.0) — https://www.ign.es"
    ));
    assert!(text.contains(
        "Orthophoto: PNOA cedido por © Instituto Geográfico Nacional de España (CC BY 4.0) — https://pnoa.ign.es"
    ));
    assert!(!text.contains("Catastro"));
    assert!(!text.contains("Copernicus"));

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn geofabrik_extract_is_credited_on_the_openstreetmap_line() {
    let text = terracorsa_ac_formats::generate_attribution_txt(&[
        AttributionSource::OpenStreetMapGeofabrik,
    ]);
    assert_eq!(
        text.matches("OpenStreetMap contributors").count(),
        1,
        "the extract credit belongs on the single OSM line, not on a second one:\n{text}"
    );
    assert!(
        text.contains("extract by Geofabrik GmbH (download.geofabrik.de)"),
        "a Geofabrik extract must be credited:\n{text}"
    );
    assert!(
        text.contains("Open Database License (ODbL) 1.0"),
        "the ODbL notice must survive:\n{text}"
    );
}

#[test]
fn the_sign_typeface_is_credited_with_its_open_font_licence() {
    let text = terracorsa_ac_formats::generate_attribution_txt(&[AttributionSource::SignFont]);
    assert!(text.contains("Carretera Convencional (CCRIGE)"));
    assert!(text.contains("SIL Open Font License 1.1"));
    assert!(text.contains("https://github.com/swaree/CCRIGE"));
}

#[test]
fn readme_track_points_to_the_attribution_file() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_ac_formats_readme_attribution_test");
    let _ = fs::remove_dir_all(&tmp_dir);

    let scene = Kn5Scene::with_default_assets().unwrap();
    let input = TrackPackageInput {
        slug: "readme_attribution_test".to_string(),
        name: "Readme Attribution Test".to_string(),
        kn5_chunks: vec![Kn5ChunkInput::new("track.kn5", scene)],
        fast_lane: vec![
            AiSplinePoint::new([0.0, 0.0, -20.0], 4.0),
            AiSplinePoint::new([0.0, 0.0, 20.0], 4.0),
        ],
        data_sources: vec![
            AttributionSource::OpenStreetMap,
            AttributionSource::TerrainTiles,
        ],
        ..Default::default()
    };

    AssettoCorsaExporter::new()
        .export(&input, &tmp_dir)
        .expect("export readme attributed track");

    let readme = fs::read_to_string(tmp_dir.join("README_TRACK.txt"))
        .expect("README_TRACK.txt missing");
    assert!(
        readme.contains("Data sources and licences: see ATTRIBUTION.txt"),
        "README_TRACK.txt must defer to ATTRIBUTION.txt:\n{readme}"
    );
    assert!(
        !readme.contains("WorldCover") && !readme.contains("Canopy"),
        "README_TRACK.txt must not list data TerraCorsa never downloads:\n{readme}"
    );
    assert!(
        !readme.contains("OpenStreetMap contributors"),
        "README_TRACK.txt must not duplicate attribution notices:\n{readme}"
    );

    let attribution =
        fs::read_to_string(tmp_dir.join("ATTRIBUTION.txt")).expect("ATTRIBUTION.txt missing");
    assert!(attribution.contains("Terrain Tiles (Mapzen / AWS Open Data)"));

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn terrain_ortho_texture_and_rich_ext_config_embed_cleanly() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_ac_formats_ortho_test");
    let _ = fs::remove_dir_all(&tmp_dir);

    let mut scene = Kn5Scene::with_default_assets().unwrap();
    let tex_names: Vec<&str> = scene.textures.iter().map(|t| t.name.as_str()).collect();
    assert!(tex_names.contains(&"concrete.png"));
    assert!(tex_names.contains(&"roof.png"));
    assert!(scene.materials.iter().any(|m| m.name == "mat_concrete"));
    assert!(scene.materials.iter().any(|m| m.name == "mat_roof"));

    let terrain_mesh = Kn5Mesh::visual(
        "1GRASS_0",
        vec![
            Kn5Vertex::new([-50.0, 0.0, -50.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            Kn5Vertex::new([50.0, 0.0, -50.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([50.0, 0.0, 50.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([-50.0, 0.0, 50.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        1,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(terrain_mesh));
    }

    let fake_png = terracorsa_ac_formats::generate_procedural_png(ProceduralTextureKind::Grass, 8)
        .expect("orthophoto png");
    let input = TrackPackageInput {
        slug: "ortho_test".to_string(),
        name: "Ortho Test".to_string(),
        kn5_chunks: vec![Kn5ChunkInput::new("track.kn5", scene)],
        fast_lane: vec![
            AiSplinePoint::new([0.0, 0.0, -20.0], 4.0),
            AiSplinePoint::new([0.0, 0.0, 20.0], 4.0),
        ],
        terrain_ortho_texture: Some(("pnoa_ortho.png".to_string(), fake_png.clone())),
        ..Default::default()
    };

    AssettoCorsaExporter::new()
        .export(&input, &tmp_dir)
        .expect("export ortho track");

    let ext_cfg = fs::read_to_string(tmp_dir.join("extension/ext_config.ini")).unwrap();
    // The terrain photograph is the whole ground of the stage, so the colour mask cannot tell the
    // verge from the meadow beside it and no Grass FX surface is written (see the note in
    // `generate_ext_config_ini`).
    assert!(
        !ext_cfg.contains("[GRASS_FX]"),
        "the terrain carrying the aerial photo must not be a Grass FX surface:\n{ext_cfg}"
    );
    assert!(ext_cfg.contains("[RAIN_FX]"));
    assert!(ext_cfg.contains("[LIGHT_SERIES_0]"));
    assert!(ext_cfg.contains("[MATERIAL_ADJUSTMENT_0]"));

    let kn5_bytes = fs::read(tmp_dir.join("track.kn5")).unwrap();
    let mut cur = Cursor::new(&kn5_bytes);
    assert_eq!(cur.read_bytes(6), KN5_MAGIC);
    assert_eq!(cur.read_i32(), KN5_VERSION);

    let tex_count = cur.read_i32();
    assert_eq!(
        tex_count, 1,
        "an exported chunk carries only the textures its materials bind; the orthophoto is the \
         only one mat_grass still uses"
    );
    let mut found_ortho_tex = false;
    for _ in 0..tex_count {
        assert_eq!(cur.read_i32(), 1);
        let name = cur.read_kn5_string();
        let len = cur.read_i32() as usize;
        let data = cur.read_bytes(len);
        if name == "pnoa_ortho.dds" {
            assert_eq!(&data[..4], b"DDS ");
            found_ortho_tex = true;
        }
    }
    assert!(found_ortho_tex, "missing embedded pnoa_ortho.dds in .kn5");

    let mat_count = cur.read_i32();
    assert_eq!(mat_count, 1, "only mat_grass is drawn by the exported chunk");
    let mut verified_grass_mat = false;
    for _ in 0..mat_count {
        let mname = cur.read_kn5_string();
        let _shader = cur.read_kn5_string();
        cur.read_bytes(2 + 4);
        let pc = cur.read_i32();
        let mut uv_scale = None;
        for _ in 0..pc {
            let pname = cur.read_kn5_string();
            let val_a = cur.read_f32();
            cur.read_bytes(9 * 4);
            if pname == "uv_scale" {
                uv_scale = Some(val_a);
            }
        }
        let mc = cur.read_i32();
        let mut tx_diffuse = None;
        for _ in 0..mc {
            let map_name = cur.read_kn5_string();
            let _slot = cur.read_i32();
            let tex_ref = cur.read_kn5_string();
            if map_name == "txDiffuse" {
                tx_diffuse = Some(tex_ref);
            }
        }
        if mname == "mat_grass" {
            assert_eq!(tx_diffuse.as_deref(), Some("pnoa_ortho.dds"));
            assert_eq!(uv_scale, Some(1.0));
            verified_grass_mat = true;
        }
    }
    assert!(verified_grass_mat, "mat_grass not updated for orthophoto");

    let _ = fs::remove_dir_all(&tmp_dir);
}

fn decode_rgba_png(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("atlas png header");
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).expect("atlas png data");
    assert_eq!(info.color_type, png::ColorType::Rgba);
    buf.truncate(info.buffer_size());
    (info.width, info.height, buf)
}

#[test]
fn sign_atlas_uv_covers_an_8x4_grid_in_paint_order() {
    assert_eq!(sign_atlas_uv(0), [0.0, 0.0, 0.125, 0.25]);
    assert_eq!(sign_atlas_uv(3), [0.375, 0.0, 0.5, 0.25]);
    assert_eq!(sign_atlas_uv(8), [0.0, 0.25, 0.125, 0.5]);
    assert_eq!(sign_atlas_uv(15), [0.875, 0.25, 1.0, 0.5]);
}

#[test]
fn sign_atlas_paints_dgt_faces_with_gray_back() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let png = sign_atlas_png(512).expect("sign atlas");
    let (w, h, rgba) = decode_rgba_png(&png);
    assert_eq!((w, h), (512, 256));

    let cell = |index: u32| -> [f32; 4] { sign_atlas_uv(index) };
    let pixel = |index: u32, fx: f32, fy: f32| -> [u8; 4] {
        let [u0, v0, u1, v1] = cell(index);
        let x = ((u0 + (u1 - u0) * fx) * w as f32) as u32;
        let y = ((v0 + (v1 - v0) * fy) * h as f32) as u32;
        let i = ((y * w + x) * 4) as usize;
        [rgba[i], rgba[i + 1], rgba[i + 2], rgba[i + 3]]
    };
    let count = |index: u32, pred: &dyn Fn([u8; 4]) -> bool| -> usize {
        let [u0, v0, u1, v1] = cell(index);
        let mut n = 0;
        for y in (v0 * h as f32) as u32..(v1 * h as f32) as u32 {
            for x in (u0 * w as f32) as u32..(u1 * w as f32) as u32 {
                let i = ((y * w + x) * 4) as usize;
                if pred([rgba[i], rgba[i + 1], rgba[i + 2], rgba[i + 3]]) {
                    n += 1;
                }
            }
        }
        n
    };
    let cell_area = (w * h / 32) as usize;
    let is_red = |p: [u8; 4]| p[0] > 150 && p[1] < 90 && p[2] < 90;
    let is_white = |p: [u8; 4]| p[0] > 200 && p[1] > 200 && p[2] > 200;

    // STOP: red field with white letters
    assert!(count(0, &is_red) > cell_area / 2, "STOP cell must be mostly red");
    assert!(count(0, &is_white) > cell_area / 40, "STOP cell must carry white glyphs");

    // Yield: red rim, white interior (inverted triangle)
    assert!(count(1, &is_white) > cell_area / 4, "yield cell must be mostly white");
    assert!(count(1, &is_red) > cell_area / 20, "yield cell must keep its red rim");

    // Speed limit 50: white disc, red rim, dark digits
    assert!(is_white(pixel(5, 0.5, 0.35)) || is_white(pixel(5, 0.4, 0.5)));
    assert!(is_red(pixel(5, 0.5, 0.08)), "speed cell must keep the red ring");
    assert!(count(5, &is_red) > cell_area / 20);
    assert!(count(5, &is_white) > cell_area / 3);
    // The ring has the catalogue thickness: about 13% of the diameter, not a hairline. Measured
    // down the centre column so the digits do not interfere.
    let ring_run = (0..50)
        .filter(|i| is_red(pixel(5, 0.5, *i as f32 / 100.0)))
        .count();
    assert!(
        (8..=18).contains(&ring_run),
        "red ring width must look like the R-301, got {ring_run}% of the radius"
    );
    // Digits are filled, not a thin outline.
    let glyph_dark = count(5, &|p: [u8; 4]| p[0] < 60 && p[1] < 60 && p[2] < 60);
    assert!(
        glyph_dark > cell_area / 40,
        "speed digits must be filled, got only {glyph_dark} dark pixels"
    );

    // Chevrons: white arrows on the blue conventional-road panel, mirrored left/right.
    let blue = |p: [u8; 4]| p[2] as i16 > p[0] as i16 + 40;
    assert!(count(12, &blue) > cell_area / 2, "chevron panel must be blue");
    assert!(count(12, &is_white) > cell_area / 20);
    assert_ne!(
        pixel(12, 0.25, 0.5),
        pixel(13, 0.25, 0.5),
        "left/right chevrons must be mirrored"
    );

    // Blue generic plate
    let plate = pixel(14, 0.15, 0.5);
    assert!(blue(plate), "blue plate cell must be blue, got {plate:?}");

    // S-500 entry plate: white field with a black frame inside the central third.
    assert!(is_white(pixel(16, 0.5, 0.5)), "S-500 must be white");
    assert!(
        count(16, &is_red) < cell_area / 50,
        "S-500 has no red band"
    );

    // S-510 exit plate: the same white field plus the red diagonal stripe.
    assert!(
        count(17, &is_red) > cell_area / 40,
        "S-510 must carry its red diagonal stripe"
    );

    // Gray back plate: flat, opaque neutral gray metal, dark enough that AC's sun does not wash
    // it to white (the blank-looking plate on capture 53).
    let back = pixel(15, 0.5, 0.5);
    assert!(back[3] == 255, "plate back must be opaque");
    assert!(
        back[0].abs_diff(back[1]) < 8 && back[1].abs_diff(back[2]) < 12,
        "plate back must be neutral gray, got {back:?}"
    );
    assert!(
        (70..=125).contains(&back[0]),
        "plate back must read as galvanized metal, not bright white: {back:?}"
    );
    let brightest_back = (0..50)
        .map(|i| pixel(15, 0.5, i as f32 / 50.0)[0])
        .max()
        .unwrap_or(0);
    assert!(
        brightest_back < 150,
        "no pixel of the back may look like a white face: {brightest_back}"
    );

    // Warning triangles (18..=26): red border, white field, dark pictogram, mirrored pairs.
    let is_dark = |p: [u8; 4]| p[0] < 60 && p[1] < 60 && p[2] < 60;
    for cell_idx in 18..=26 {
        assert!(
            count(cell_idx, &is_red) > cell_area / 12,
            "warning cell {cell_idx} must have its red triangle border"
        );
        assert!(
            count(cell_idx, &is_white) > cell_area / 8,
            "warning cell {cell_idx} must have a white interior"
        );
        assert!(
            count(cell_idx, &is_dark) > cell_area / 45,
            "warning cell {cell_idx} must draw a black pictogram"
        );
    }
    assert_ne!(
        pixel(18, 0.62, 0.45),
        pixel(19, 0.62, 0.45),
        "P-13a and P-13b must be horizontally mirrored"
    );
    assert_ne!(
        pixel(20, 0.58, 0.60),
        pixel(21, 0.58, 0.60),
        "P-14a and P-14b must be horizontally mirrored"
    );
}

#[test]
fn svg_sample_rasterizes_into_its_atlas_cell_with_expected_center_color() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    // Synthetic SVGs generated in the test: bright green square for STOP and 3:1 town bands
    // so they cannot be confused with the procedural red/white/blue/black cells.
    let sample_svg = br##"<svg xmlns="http://www.w3.org/2000/svg" width="100" height="100" viewBox="0 0 100 100"><rect x="0" y="0" width="100" height="100" fill="#14a032"/></svg>"##.to_vec();
    let town_entry_svg = br##"<svg xmlns="http://www.w3.org/2000/svg" width="300" height="100" viewBox="0 0 300 100"><rect x="0" y="0" width="300" height="100" fill="#1860c8"/></svg>"##.to_vec();
    let town_exit_svg = br##"<svg xmlns="http://www.w3.org/2000/svg" width="300" height="100" viewBox="0 0 300 100"><rect x="0" y="0" width="300" height="100" fill="#c82020"/></svg>"##.to_vec();
    let (png, warnings) = terracorsa_ac_formats::sign_atlas_png_with_svgs(
        128,
        &[
            (terracorsa_ac_formats::SIGN_CELL_STOP, sample_svg),
            (terracorsa_ac_formats::SIGN_CELL_TOWN_ENTRY, town_entry_svg),
            (terracorsa_ac_formats::SIGN_CELL_TOWN_EXIT, town_exit_svg),
        ],
    )
    .expect("svg sign atlas");
    assert!(warnings.is_empty(), "unexpected SVG warnings: {warnings:?}");

    let (w, h, rgba) = decode_rgba_png(&png);
    assert_eq!((w, h), (1024, 512), "128 px/cell -> 1024x512 8x4 atlas");
    // Center of cell 0 (STOP): (64, 64)
    let center = ((64 * w + 64) * 4) as usize;
    let pixel = [rgba[center], rgba[center + 1], rgba[center + 2], rgba[center + 3]];
    assert!(
        pixel[1] > 140 && pixel[0] < 40 && pixel[2] < 70 && pixel[3] == 255,
        "center of rasterized SVG cell must match #14a032, got {pixel:?}"
    );

    // Center of cell 16 (S-500 town entry, row 2 col 0): x=64, y=2*128+64=320.
    let entry_center = ((320 * w + 64) * 4) as usize;
    assert!(
        rgba[entry_center + 2] > 160 && rgba[entry_center] < 50,
        "center of S-500 cell must match #1860c8"
    );
    // Top padding outside central 3:1 band of cell 16 (y=260) stays white [242, 242, 238].
    let entry_pad = ((260 * w + 64) * 4) as usize;
    assert!(
        rgba[entry_pad] > 230 && rgba[entry_pad + 1] > 230 && rgba[entry_pad + 2] > 230,
        "town band vertical margin must stay off-white, got {:?}",
        &rgba[entry_pad..entry_pad + 4]
    );
    // Center of cell 17 (S-510 town exit, row 2 col 1): x=128+64=192, y=320.
    let exit_center = ((320 * w + 192) * 4) as usize;
    assert!(
        rgba[exit_center] > 160 && rgba[exit_center + 2] < 50,
        "center of S-510 cell must match #c82020"
    );

    // DDS encoding produces a full mipmap chain for the SVG sign atlas.
    let dds = terracorsa_ac_formats::encode_image_to_dds(&png).expect("dds sign atlas");
    assert!(dds.starts_with(b"DDS "));
    let mipmap_count = u32::from_le_bytes(dds[28..32].try_into().unwrap());
    assert!(
        mipmap_count >= 10,
        "1024x512 DDS must carry a full mip chain, got {mipmap_count}"
    );
}

#[test]
fn wikimedia_commons_signs_are_credited_in_attribution_txt() {
    let text = terracorsa_ac_formats::generate_attribution_txt(&[
        AttributionSource::WikimediaCommonsSigns,
    ]);
    assert!(text.contains("Wikimedia Commons"));
    assert!(text.contains("Public domain"));

    // A custom sign atlas supplied via TrackPackageInput replaces sign_atlas.png in the chunk
    // carrying sign geometry, while chunks without signs remain untouched.
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let sample_svg = br##"<svg xmlns="http://www.w3.org/2000/svg" width="64" height="64" viewBox="0 0 64 64"><rect width="64" height="64" fill="#14a032"/></svg>"##.to_vec();
    let (custom_atlas, _) = terracorsa_ac_formats::sign_atlas_png_with_svgs(
        128,
        &[(terracorsa_ac_formats::SIGN_CELL_STOP, sample_svg)],
    )
    .expect("custom atlas");
    let quad = |name: &str, material: usize| {
        let verts = vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        ];
        Kn5Mesh::visual(name, verts, vec![0, 1, 2], material)
    };
    let mut with_signs = Kn5Scene::with_default_assets().expect("assets");
    let prop_ids = append_prop_assets(&mut with_signs, &[]).expect("prop assets");
    if let Kn5Node::Dummy { children, .. } = &mut with_signs.root {
        children.push(Kn5Node::Mesh(quad("PROP_SIGNS_c0", prop_ids.sign)));
    }
    let mut bare = Kn5Scene::with_default_assets().expect("assets");
    if let Kn5Node::Dummy { children, .. } = &mut bare.root {
        children.push(Kn5Node::Mesh(quad(
            "1GRASS_tile",
            terracorsa_ac_formats::default_material_index("mat_grass"),
        )));
    }
    let input = TrackPackageInput {
        slug: "sign_atlas".to_string(),
        data_sources: vec![AttributionSource::WikimediaCommonsSigns],
        kn5_chunks: vec![
            Kn5ChunkInput::new("props.kn5", with_signs),
            Kn5ChunkInput::new("terrain.kn5", bare),
        ],
        sign_atlas_png: Some(custom_atlas.clone()),
        ..Default::default()
    };
    let prepared = terracorsa_ac_formats::prepare_kn5_scenes(&input).expect("prepare scenes");
    let sign_atlas_of = |scene: &Kn5Scene| {
        scene
            .textures
            .iter()
            .find(|t| t.name == "sign_atlas.png")
            .map(|t| t.data.clone())
    };
    assert_eq!(sign_atlas_of(&prepared[0]), Some(custom_atlas));
    assert_eq!(sign_atlas_of(&prepared[1]), None);
}

#[test]
fn a_named_town_plate_paints_the_name_and_its_exit_band() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let names = vec!["Pueblo de Prueba".to_string()];
    let textures = town_plate_textures(&names).expect("town plates");
    assert_eq!(textures.len(), 2, "one entry and one exit texture per town");
    assert_eq!(textures[0].name, "sign_town_0.png");
    assert_eq!(textures[1].name, "sign_town_1.png");

    let (w, h, rgba) = decode_rgba_png(&textures[0].data);
    let dark = (0..(w * h))
        .filter(|i| {
            let i = (*i * 4) as usize;
            rgba[i] < 80 && rgba[i + 1] < 80 && rgba[i + 2] < 80
        })
        .count();
    assert!(
        dark > ((w * h) / 100) as usize,
        "the entry plate must carry the name in ink, got {dark} dark pixels"
    );
    let entry_red = (0..(w * h))
        .filter(|i| {
            let i = (*i * 4) as usize;
            rgba[i] > 150 && rgba[i + 1] < 80 && rgba[i + 2] < 80
        })
        .count();
    // The red border (orla) of the Spanish village plate; the left edge of the band is red.
    assert!(entry_red > ((w * h) / 100) as usize, "the S-500 has its red border, got {entry_red}");
    let edge = ((h / 2 * w + 2) * 4) as usize;
    assert!(rgba[edge] > 150 && rgba[edge + 1] < 80, "the plate border is red");

    let (_, _, exit_rgba) = decode_rgba_png(&textures[1].data);
    let red = (0..(w * h))
        .filter(|i| {
            let i = (*i * 4) as usize;
            exit_rgba[i] > 150 && exit_rgba[i + 1] < 80 && exit_rgba[i + 2] < 80
        })
        .count();
    assert!(
        red > entry_red + ((w * h) / 40) as usize,
        "the S-510 must strike the name with its red band, got {red} red pixels"
    );
}

#[test]
#[ignore = "writes the two village plates as PNGs for a visual check"]
fn write_town_plates_for_a_look() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let textures = town_plate_textures(&["Pueblo".to_string()]).expect("town plates");
    for texture in textures {
        std::fs::write(std::env::temp_dir().join(&texture.name), &texture.data).expect("write");
    }
}

#[test]
#[ignore = "manual check with the real CCRIGE font in the texture cache"]
fn sign_atlas_with_the_real_ccrige_font() {
    if std::env::var_os("TERRACORSA_REAL_FONT_TEST").is_none() {
        return;
    }
    let png = sign_atlas_png(2048).expect("real CCRIGE font from the texture cache");
    let (w, h, _) = decode_rgba_png(&png);
    assert_eq!((w, h), (2048, 1024));
    if let Some(path) = std::env::var_os("TERRACORSA_ATLAS_OUT") {
        std::fs::write(path, &png).expect("write atlas png");
    }
}

#[test]
fn append_prop_assets_adds_shared_sign_material_only_once() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let base_materials = scene.materials.len();
    let base_textures = scene.textures.len();

    let ids = append_prop_assets(&mut scene, &[]).expect("prop assets");
    assert_eq!(scene.materials.len(), base_materials + 7);
    assert_eq!(scene.textures.len(), base_textures + 7);
    assert_eq!(scene.materials[ids.sign].name, "mat_sign");
    assert_eq!(
        scene.materials[ids.sign].texture_mappings[0].texture_name,
        "sign_atlas.png"
    );
    assert_eq!(scene.materials[ids.post].name, "mat_post");
    assert_eq!(
        scene.materials[ids.post].texture_mappings[0].texture_name,
        "prop_post.png"
    );
    assert_eq!(scene.materials[ids.lamp].name, "mat_lamp");
    assert_eq!(scene.materials[ids.lamp_post].name, "mat_lamp_post");
    assert_eq!(
        scene.materials[ids.lamp_post].texture_mappings[0].texture_name,
        "prop_lamp_post.png"
    );
    assert_eq!(scene.materials[ids.signal_head].name, "mat_signal_head");
    assert_eq!(scene.materials[ids.signal_red].name, "mat_signal_red");
    assert_eq!(scene.materials[ids.signal_off].name, "mat_signal_off");

    let again = append_prop_assets(&mut scene, &[]).expect("prop assets again");
    assert_eq!(again.sign, ids.sign, "prop assets must be appended only once");
    assert_eq!(scene.materials.len(), base_materials + 7);
    assert_eq!(scene.textures.len(), base_textures + 7);
}

#[test]
fn named_towns_get_their_own_material_and_texture_pair() {
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let ids = append_prop_assets(&mut scene, &["Pueblo de Prueba".to_string()])
        .expect("prop assets with a town");
    assert_eq!(ids.town.len(), 2, "entry and exit material per town");
    assert_eq!(scene.materials[ids.town[0]].name, "mat_sign_town_0");
    assert_eq!(scene.materials[ids.town[1]].name, "mat_sign_town_1");
    assert_eq!(
        scene.materials[ids.town[0]].texture_mappings[0].texture_name,
        "sign_town_0.png"
    );
    assert!(
        scene.textures.iter().any(|t| t.name == "sign_town_1.png"),
        "the exit plate texture travels with the scene"
    );

    // Appending again must not duplicate the town assets.
    let before = (scene.materials.len(), scene.textures.len());
    let _ = append_prop_assets(&mut scene, &["Pueblo de Prueba".to_string()])
        .expect("prop assets again");
    assert_eq!(
        (scene.materials.len(), scene.textures.len()),
        before,
        "town assets are idempotent too"
    );
}

fn quad(offset: f32) -> (Vec<Kn5Vertex>, Vec<u32>) {
    let vertices = vec![
        Kn5Vertex::new([offset, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([offset + 1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([offset + 1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
    ];
    (vertices, vec![0, 1, 2])
}

#[test]
fn prune_unused_keeps_only_the_assets_the_scene_meshes_use() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass_id = terracorsa_ac_formats::default_material_index("mat_grass");
    let curb_id = terracorsa_ac_formats::default_material_index("mat_curb");
    let (grass_verts, grass_indices) = quad(0.0);
    let (curb_verts, curb_indices) = quad(2.0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_scene",
            grass_verts,
            grass_indices,
            grass_id,
        )));
        children.push(Kn5Node::dummy(
            "group",
            terracorsa_ac_formats::Transform4x4::identity(),
            vec![Kn5Node::Mesh(Kn5Mesh::visual(
                "1KERB_scene",
                curb_verts,
                curb_indices,
                curb_id,
            ))],
        ));
    }

    scene.prune_unused().expect("prune");

    let names: Vec<&str> = scene.materials.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["mat_grass", "mat_curb"]);
    let textures: Vec<&str> = scene.textures.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(textures, ["grass.png", "curb.png"]);

    let mut meshes = Vec::new();
    fn collect<'a>(node: &'a Kn5Node, out: &mut Vec<&'a Kn5Mesh>) {
        match node {
            Kn5Node::Mesh(mesh) => {
                out.push(mesh);
                for child in &mesh.children {
                    collect(child, out);
                }
            }
            Kn5Node::Dummy { children, .. } => {
                for child in children {
                    collect(child, out);
                }
            }
        }
    }
    collect(&scene.root, &mut meshes);
    assert_eq!(meshes.len(), 2);
    for mesh in meshes {
        let want = if mesh.name.contains("GRASS") {
            "mat_grass"
        } else {
            "mat_curb"
        };
        assert_eq!(
            scene.materials[mesh.material_id].name, want,
            "{} must point at {want} after pruning",
            mesh.name
        );
    }
}

#[test]
fn prune_unused_reports_a_material_index_out_of_range() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let (verts, indices) = quad(0.0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1ROAD_broken",
            verts,
            indices,
            99,
        )));
    }
    let error = scene.prune_unused().expect_err("a dangling material index must fail");
    assert!(
        matches!(error, AcFormatsError::InvalidKn5(_)),
        "expected InvalidKn5, got {error:?}"
    );
}

#[test]
fn tree_atlas_uv_maps_all_thirty_two_cells_without_overflow() {
    // 4 x 8 cells of square 512 px: the atlas is 2048 wide and twice as tall.
    assert_eq!(tree_atlas_uv(0), [0.0, 0.0, 0.25, 0.125]);
    assert_eq!(tree_atlas_uv(1), [0.25, 0.0, 0.5, 0.125]);
    assert_eq!(tree_atlas_uv(4), [0.0, 0.125, 0.25, 0.25]);
    assert_eq!(tree_atlas_uv(15), [0.75, 0.375, 1.0, 0.5]);
    assert_eq!(tree_atlas_uv(31), [0.75, 0.875, 1.0, 1.0]);
    // Every cell UV stays inside [0, 1] and inset UV stays strictly inside its cell.
    for cell in 0..terracorsa_ac_formats::TREE_ATLAS_CELLS {
        let [u0, v0, u1, v1] = tree_atlas_uv(cell);
        assert!(u0 >= 0.0 && u1 <= 1.0 && u0 < u1, "cell {cell} u out of range");
        assert!(v0 >= 0.0 && v1 <= 1.0 && v0 < v1, "cell {cell} v out of range");
        let [iu0, iv0, iu1, iv1] = terracorsa_ac_formats::tree_atlas_uv_inset(cell, 0.005);
        assert!(iu0 > u0 && iu1 < u1 && iv0 > v0 && iv1 < v1);
    }
}

#[test]
fn tree_atlas_paints_silhouettes_foliage_cards_and_opaque_bark() {
    let png = terracorsa_ac_formats::generate_procedural_png(
        ProceduralTextureKind::TreeAtlas,
        256,
    )
    .expect("tree atlas");
    let (w, h, rgba) = decode_rgba_png(&png);
    // The width is the one asked for; the height follows the 4 x 8 grid so the cells stay square.
    assert_eq!((w, h), (256, 512));

    for cell in 0..terracorsa_ac_formats::TREE_ATLAS_CELLS {
        let [u0, v0, u1, v1] = tree_atlas_uv(cell);
        let x0 = (u0 * w as f32) as u32;
        let x1 = (u1 * w as f32) as u32;
        let y0 = (v0 * h as f32) as u32;
        let y1 = (v1 * h as f32) as u32;
        let mut opaque = 0usize;
        let mut partial = 0usize;
        let mut transparent = 0usize;
        for y in y0..y1 {
            for x in x0..x1 {
                let a = rgba[((y * w + x) * 4 + 3) as usize];
                if a == 255 {
                    opaque += 1;
                } else if a == 0 {
                    transparent += 1;
                } else {
                    partial += 1;
                }
            }
        }
        if terracorsa_ac_formats::tree_atlas_is_bark_cell(cell) {
            assert_eq!(transparent, 0, "bark cell {cell} must be 100% opaque");
            assert_eq!(opaque, ((x1 - x0) * (y1 - y0)) as usize);
        } else {
            assert!(opaque > 40, "cell {cell} must paint visible foliage/wood");
            assert!(transparent > 40, "cell {cell} must have transparent sky/margin");
            assert!(
                partial > 0,
                "cell {cell} should carry a soft alpha edge for DXT5 mipmaps"
            );
        }
    }
}

/// Each pine has two whole trees that differ and a bough that leaves the trunk edge of its cell;
/// the texture that is compressed for the game keeps their coverage in the small mips.
#[test]
fn the_conifer_cells_are_two_trees_and_a_bough_of_each_pine() {
    let png = terracorsa_ac_formats::generate_procedural_png(
        ProceduralTextureKind::TreeAtlas,
        256,
    )
    .expect("tree atlas");
    let (w, _h, rgba) = decode_rgba_png(&png);
    let cols = terracorsa_ac_formats::TREE_ATLAS_COLUMNS;
    let cell = w / cols;
    let alpha_mask = |index: u32| -> Vec<bool> {
        let cx = (index % cols) * cell;
        let cy = (index / cols) * cell;
        (0..cell * cell)
            .map(|i| {
                let x = cx + i % cell;
                let y = cy + i / cell;
                rgba[((y * w + x) * 4 + 3) as usize] > 128
            })
            .collect()
    };
    let differing = |a: &[bool], b: &[bool]| a.iter().zip(b).filter(|(p, q)| p != q).count();
    for (first, second) in [
        (
            terracorsa_ac_formats::TREE_CELL_PINE_SILHOUETTE,
            terracorsa_ac_formats::TREE_CELL_PINE_SILHOUETTE_B,
        ),
        (
            terracorsa_ac_formats::TREE_CELL_LARICIO_SILHOUETTE,
            terracorsa_ac_formats::TREE_CELL_LARICIO_SILHOUETTE_B,
        ),
    ] {
        assert!(
            differing(&alpha_mask(first), &alpha_mask(second)) > (cell * cell / 40) as usize,
            "the two trees of a pine are one picture"
        );
    }
    for bough in [
        terracorsa_ac_formats::TREE_CELL_PINE_BOUGH,
        terracorsa_ac_formats::TREE_CELL_LARICIO_BOUGH,
    ] {
        let mask = alpha_mask(bough);
        let at_trunk = (0..cell).filter(|y| mask[(y * cell + 3) as usize]).count();
        assert!(at_trunk > 0, "bough {bough} does not start at the trunk edge");
    }

    // The compressed atlas: an eighth of the size, the black pine still covers what it covered.
    let dds = terracorsa_ac_formats::dds::encode_texture_to_dds("tree_atlas.png", &png)
        .expect("atlas dds");
    let (header, block) = (128_usize, 16_usize);
    let height = w * terracorsa_ac_formats::TREE_ATLAS_ROWS / cols;
    let level_bytes = |level: u32| -> usize {
        ((w >> level).max(1).div_ceil(4) * (height >> level).max(1).div_ceil(4)) as usize * block
    };
    let coverage = |level: u32| -> f32 {
        let start = header + (0..level).map(level_bytes).sum::<usize>();
        // A header for this level alone, so the decoder reads it as a picture of its own.
        let mut file = dds[..header].to_vec();
        file[12..16].copy_from_slice(&(height >> level).to_le_bytes());
        file[16..20].copy_from_slice(&(w >> level).to_le_bytes());
        file.extend_from_slice(&dds[start..start + level_bytes(level)]);
        let (lw, _, pixels) = terracorsa_ac_formats::decode_image_rgba8(&file).expect("mip");
        let side = lw / cols;
        let index = terracorsa_ac_formats::TREE_CELL_LARICIO_SILHOUETTE;
        let kept = (0..side * side)
            .filter(|i| {
                let x = (index % cols) * side + i % side;
                let y = (index / cols) * side + i / side;
                pixels[((y * lw + x) * 4 + 3) as usize] >= 128
            })
            .count();
        kept as f32 / (side * side) as f32
    };
    let (full, small) = (coverage(0), coverage(3));
    assert!(
        (small - full).abs() < 0.06,
        "the black pine covers {full:.3} of its cell near and {small:.3} three mips down"
    );
}

/// The 3D preview draws the scenes this function returns, so they have to be the very scenes
/// the exporter serializes: pruned tables, photographs and orthophoto already bound.
#[test]
fn prepared_scenes_are_exactly_the_kn5_the_exporter_writes() {
    let tmp_dir: PathBuf = std::env::temp_dir().join("terracorsa_prepared_scene_test");
    let _ = fs::remove_dir_all(&tmp_dir);

    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = terracorsa_ac_formats::default_material_index("mat_grass");
    let tree = terracorsa_ac_formats::default_material_index("mat_tree");
    let (grass_verts, grass_indices) = quad(0.0);
    let (tree_verts, tree_indices) = quad(3.0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_scene",
            grass_verts,
            grass_indices,
            grass,
        )));
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "TREE_terrain_0",
            tree_verts,
            tree_indices,
            tree,
        )));
    }

    let input = TrackPackageInput {
        slug: "prepared_scene".to_string(),
        name: "Prepared Scene".to_string(),
        description: String::new(),
        country: "Spain".to_string(),
        city: "TerraCorsa".to_string(),
        author: "TerraCorsa".to_string(),
        tags: Vec::new(),
        track_kind: TrackKind::FreeRoam,
        length_m: 100.0,
        width_m: 8.0,
        pitboxes: 1,
        grid_slots: None,
        origin_lat: 40.19,
        origin_lon: -5.54,
        data_sources: Vec::new(),
        provider_attributions: Vec::new(),
        kn5_chunks: vec![Kn5ChunkInput::new("pueblo.kn5", scene)],
        spawns: TrackSpawns::default(),
        fast_lane: Vec::new(),
        street_lights: Vec::new(),
        cameras: Vec::new(),
        outline_points: Vec::new(),
        sun_pitch_deg: 36.0,
        sun_heading_deg: 42.0,
        enable_csp_live: false,
        csp_live_config: Default::default(),
        terrain_ortho_texture: Some((
            "pnoa_ortho.png".to_string(),
            terracorsa_ac_formats::generate_procedural_png(ProceduralTextureKind::Grass, 8)
                .expect("orthophoto png"),
        )),
        terrain_tiles: Vec::new(),
        terrain_tile_size_m: 0.0,
        used_surfaces: Vec::new(),
        preview_photo: None,
        photo_textures: Vec::new(),
        tree_atlas_png: None,
        sign_atlas_png: None,
        flat_terrain_by_choice: false,
    };

    let prepared = terracorsa_ac_formats::prepare_kn5_scenes(&input).expect("prepare scenes");
    assert_eq!(prepared.len(), 1);
    let names: Vec<&str> = prepared[0]
        .materials
        .iter()
        .map(|m| m.name.as_str())
        .collect();
    assert_eq!(
        names,
        ["mat_grass", "mat_tree"],
        "the preview must see the pruned material table, not all seventeen defaults"
    );
    let grass_mat = prepared[0]
        .materials
        .iter()
        .find(|m| m.name == "mat_grass")
        .expect("grass material");
    assert_eq!(
        grass_mat.texture_mappings[0].texture_name, "pnoa_ortho.png",
        "the orthophoto must be bound in the scene the preview draws"
    );
    assert!(prepared[0]
        .textures
        .iter()
        .any(|t| t.name == "pnoa_ortho.png"));

    AssettoCorsaExporter::new()
        .export(&input, &tmp_dir)
        .expect("export track");
    let written = fs::read(tmp_dir.join("pueblo.kn5")).expect("written kn5");
    let (expected, _) = write_kn5_bytes(&prepared[0]).expect("serialize prepared scene");
    assert_eq!(
        written, expected,
        "the .kn5 must be byte for byte the scene the preview draws"
    );
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn declarative_provider_attributions_render_deduplicated_notices_with_flags() {
    use terracorsa_ac_formats::{
        generate_attribution_txt_with_providers, ProviderAttributionNotice,
    };

    let swisstopo_elev = ProviderAttributionNotice {
        id: "ch-swisstopo".to_string(),
        kind_label: "Elevation".to_string(),
        provider_name: "Swisstopo (swissALTI3D / SWISSIMAGE)".to_string(),
        attribution: "swissALTI3D © Federal Office of Topography swisstopo".to_string(),
        licence_id: "OGD-swisstopo".to_string(),
        licence_url: "https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices"
            .to_string(),
        source_url: "https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissalti3d"
            .to_string(),
        checked: "2026-11-19".to_string(),
        redistributable: true,
        commercial: true,
        share_alike: false,
    };
    let custom_sa = ProviderAttributionNotice {
        id: "xx-signs".to_string(),
        kind_label: "Signs".to_string(),
        provider_name: "Street Sign Detections".to_string(),
        attribution: "© Street Sign Project".to_string(),
        licence_id: "CC-BY-SA-4.0".to_string(),
        licence_url: "https://creativecommons.org/licenses/by-sa/4.0/".to_string(),
        source_url: "https://example.org/signs".to_string(),
        checked: "2026-11-19".to_string(),
        redistributable: false,
        commercial: false,
        share_alike: true,
    };

    let text = generate_attribution_txt_with_providers(
        &[AttributionSource::OpenStreetMap],
        &[swisstopo_elev.clone(), swisstopo_elev, custom_sa],
    );
    assert_eq!(text.matches("Elevation: Swisstopo").count(), 1);
    assert!(text.contains("OGD-swisstopo"));
    assert!(text.contains("checked 2026-11-19"));
    assert!(text.contains("Share-alike: derived layer must be shared under CC-BY-SA-4.0"));
    assert!(text.contains("Non-redistributable: local use only"));
}

#[test]
fn ui_track_json_respects_the_user_name_and_always_credits_terracorsa() {
    let input = TrackPackageInput {
        name: "Tramo Norte".to_string(),
        description: "Tramo de 21,9 km por carreteras reales".to_string(),
        city: "Pueblo A".to_string(),
        tags: vec![
            "street".to_string(),
            "real roads".to_string(),
            "stage".to_string(),
            "Spain".to_string(),
        ],
        track_kind: TrackKind::RallyStage,
        length_m: 21_900.0,
        ..Default::default()
    };

    let raw = generate_ui_track_json(&input).expect("ui_track.json");
    let parsed: serde_json::Value = serde_json::from_str(&raw).expect("valid json");

    assert_eq!(parsed["name"], "Tramo Norte");
    assert_eq!(
        parsed["description"],
        "Tramo de 21,9 km por carreteras reales · Generated with TerraCorsa"
    );
    assert_eq!(parsed["author"], "TerraCorsa");
    assert_eq!(parsed["city"], "Pueblo A");
    assert_eq!(parsed["country"], "Spain");
    assert_eq!(parsed["tags"][0], "street");
    assert_eq!(parsed["tags"][1], "real roads");
    assert_eq!(parsed["tags"][2], "stage");
    assert_eq!(parsed["tags"][3], "Spain");
    assert!(
        !raw.contains("RallyStage") && !raw.to_lowercase().contains("profile"),
        "the card must not leak internal jargon:\n{raw}"
    );
}

#[test]
fn ui_track_json_without_optional_metadata_keeps_the_terracorsa_credits() {
    let input = TrackPackageInput {
        name: "Tramo Norte".to_string(),
        description: String::new(),
        city: String::new(),
        author: String::new(),
        tags: Vec::new(),
        track_kind: TrackKind::RallyStage,
        length_m: 21_900.0,
        ..Default::default()
    };

    let raw = generate_ui_track_json(&input).expect("ui_track.json");
    let parsed: serde_json::Value = serde_json::from_str(&raw).expect("valid json");

    assert_eq!(parsed["name"], "Tramo Norte");
    assert_eq!(
        parsed["description"], "Generated with TerraCorsa",
        "the brand mention cannot be switched off"
    );
    assert_eq!(
        parsed["author"], "TerraCorsa",
        "the brand cannot be switched off"
    );
    assert_eq!(parsed["city"], "");
    assert_eq!(parsed["tags"].as_array().map(Vec::len), Some(0));
    assert_eq!(parsed["country"], "Spain");
}

#[test]
fn the_card_images_are_sixteen_by_nine_with_the_route_on_the_same_pixel() {
    // A long thin stage: with a canvas fitted to the route alone the two images came out 3.35:1
    // and Content Manager filled its 16:9 box with the preview, so the blue line left the white.
    let points: Vec<[f32; 2]> = (0..40)
        .map(|i| [i as f32 * 550.0, (i as f32 * 0.35).sin() * 400.0])
        .collect();
    let proj = MapProjection::for_card(&points);

    assert_eq!(
        proj.width * 9,
        proj.height * 16,
        "the card canvas has to be 16:9"
    );
    assert_eq!(
        (proj.width, proj.height),
        (CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT)
    );

    let (ow, oh, outline) = decode_rgba_png(&render_outline_png(&points, &proj).unwrap());
    let (pw, ph, preview) = decode_rgba_png(&render_preview_png(&points, &proj).unwrap());
    assert_eq!(
        (ow, oh),
        (pw, ph),
        "Content Manager superposes both images: they must have the same size"
    );
    assert_eq!(ow * 9, oh * 16, "both images are 16:9");

    let ink = |img: &[u8], cx: i32, cy: i32| -> bool {
        for dy in -2..=2 {
            for dx in -2..=2 {
                let x = cx + dx;
                let y = cy + dy;
                if x < 0 || y < 0 || x >= ow as i32 || y >= oh as i32 {
                    continue;
                }
                let idx = ((y as u32 * ow + x as u32) * 4) as usize;
                if img[idx + 3] > 0 {
                    return true;
                }
            }
        }
        false
    };
    let mut min_px = f32::INFINITY;
    let mut max_px = f32::NEG_INFINITY;
    let mut min_py = f32::INFINITY;
    let mut max_py = f32::NEG_INFINITY;
    for point in &points {
        let (px, py) = proj.world_to_pixel(point[0], point[1]);
        min_px = min_px.min(px);
        max_px = max_px.max(px);
        min_py = min_py.min(py);
        max_py = max_py.max(py);
        let (cx, cy) = (px.round() as i32, py.round() as i32);
        assert!(
            ink(&outline, cx, cy),
            "outline.png has no line at {point:?} ({cx}, {cy})"
        );
        assert!(
            ink(&preview, cx, cy),
            "preview.png draws the route somewhere else than outline.png at {point:?}"
        );
    }

    let margin = proj.margin as f32;
    assert!(
        min_px >= margin - 1.0 && min_py >= margin - 1.0,
        "the route has to keep the margin inside the card: {min_px}, {min_py}"
    );
    assert!(
        max_px <= ow as f32 - margin + 1.0 && max_py <= oh as f32 - margin + 1.0,
        "the route has to keep the margin inside the card: {max_px}, {max_py}"
    );
}

#[test]
fn the_tree_atlas_of_the_cache_reaches_the_chunk_that_draws_trees() {
    // El atlas fotográfico lo compone el pipeline desde la caché; un trozo que no dibuja ni un
    // árbol no debe cargarlo (ni siquiera lo lleva en su tabla de texturas).
    let photographic = terracorsa_ac_formats::generate_procedural_png(
        terracorsa_ac_formats::ProceduralTextureKind::TreeAtlas,
        256,
    )
    .expect("stand-in atlas");
    assert_ne!(
        photographic,
        terracorsa_ac_formats::generate_procedural_png(
            terracorsa_ac_formats::ProceduralTextureKind::TreeAtlas,
            terracorsa_ac_formats::TREE_ATLAS_SIZE,
        )
        .expect("procedural atlas")
    );

    let quad = |name: &str, material: usize| {
        let verts = vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        ];
        Kn5Mesh::visual(name, verts, vec![0, 1, 2], material)
    };

    let mut with_trees = Kn5Scene::with_default_assets().expect("assets");
    if let Kn5Node::Dummy { children, .. } = &mut with_trees.root {
        children.push(Kn5Node::Mesh(quad(
            "TREE_c0_0_0_lod1",
            terracorsa_ac_formats::default_material_index("mat_tree"),
        )));
    }
    let mut bare = Kn5Scene::with_default_assets().expect("assets");
    if let Kn5Node::Dummy { children, .. } = &mut bare.root {
        children.push(Kn5Node::Mesh(quad(
            "1GRASS_tile",
            terracorsa_ac_formats::default_material_index("mat_grass"),
        )));
    }

    let input = TrackPackageInput {
        slug: "atlas".to_string(),
        data_sources: vec![AttributionSource::PolyHaven, AttributionSource::AmbientCg],
        kn5_chunks: vec![
            Kn5ChunkInput::new("terrain.kn5", with_trees),
            Kn5ChunkInput::new("roads.kn5", bare),
        ],
        tree_atlas_png: Some(photographic.clone()),
        ..Default::default()
    };
    let prepared = terracorsa_ac_formats::prepare_kn5_scenes(&input).expect("prepare scenes");
    let atlas_of = |scene: &Kn5Scene| {
        scene
            .textures
            .iter()
            .find(|texture| texture.name == "tree_atlas.png")
            .map(|texture| texture.data.clone())
    };
    assert_eq!(
        atlas_of(&prepared[0]),
        Some(photographic.clone()),
        "the chunk that draws trees must carry the atlas composed from the CC0 photographs"
    );
    assert_ne!(
        atlas_of(&prepared[1]),
        Some(photographic.clone()),
        "a chunk without trees must not carry the photographic atlas"
    );
}
