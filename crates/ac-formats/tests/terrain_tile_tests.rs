// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Cada loseta de terreno lleva su propio material y su propia ortofoto, sin compartir la
//! textura con las vecinas.

use std::collections::HashMap;

use terracorsa_ac_formats::{
    apply_terrain_tiles_to_scene, default_material_index, generate_procedural_png,
    terrain_tile_material_name, write_kn5_bytes, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex,
    PhotoTextureInput, ProceduralTextureKind, TerrainTileSlot, TerrainTileTexture,
};

fn quad(name: &str, material_id: usize) -> Kn5Mesh {
    Kn5Mesh::visual(
        name,
        vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([10.0, 0.0, 10.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([0.0, 0.0, 10.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        material_id,
    )
}

fn tile(cx: i32, cz: i32) -> TerrainTileTexture {
    slot_tile(cx, cz, TerrainTileSlot::WHOLE_CELL)
}

fn slot_tile(cx: i32, cz: i32, slot: TerrainTileSlot) -> TerrainTileTexture {
    let material = terrain_tile_material_name(cx, cz, slot);
    TerrainTileTexture {
        cell_x: cx,
        cell_z: cz,
        slot,
        material: material.clone(),
        texture_name: format!("{material}.png"),
        tile_size_m: 400.0,
        bytes: generate_procedural_png(ProceduralTextureKind::Grass, 8).expect("png"),
        plain: false,
        synthetic: false,
    }
}

fn material_ids(scene: &Kn5Scene) -> HashMap<String, usize> {
    let mut meshes = HashMap::new();
    if let Kn5Node::Dummy { children, .. } = &scene.root {
        for child in children {
            if let Kn5Node::Mesh(mesh) = child {
                meshes.insert(mesh.name.clone(), mesh.material_id);
            }
        }
    }
    meshes
}

#[test]
fn each_terrain_mesh_gets_the_material_and_texture_of_its_own_tile() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    let asphalt = default_material_index("mat_asphalt");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(quad("1GRASS_tile_3_4", grass)));
        children.push(Kn5Node::Mesh(quad(
            "1GRASS_verge_l_street__tile_3_4",
            grass,
        )));
        children.push(Kn5Node::Mesh(quad(
            "1GRASS_verge_r_street__tile_-2_5",
            grass,
        )));
        children.push(Kn5Node::Mesh(quad("1ROAD_main", asphalt)));
    }

    let tiles = vec![tile(3, 4), tile(-2, 5)];
    let report = apply_terrain_tiles_to_scene(&mut scene, &tiles, &[]);
    assert_eq!(report.tiles_bound, 2);

    let ids = material_ids(&scene);
    let mat_3_4 = scene
        .materials
        .iter()
        .position(|material| material.name == "terrain_r3c4")
        .expect("material de la loseta 3,4");
    let mat_m2_5 = scene
        .materials
        .iter()
        .position(|material| material.name == "terrain_rm2c5")
        .expect("material de la loseta -2,5");
    assert_eq!(ids["1GRASS_tile_3_4"], mat_3_4);
    assert_eq!(ids["1GRASS_verge_l_street__tile_3_4"], mat_3_4);
    assert_eq!(ids["1GRASS_verge_r_street__tile_-2_5"], mat_m2_5);
    assert_eq!(ids["1ROAD_main"], asphalt);

    for (texture_name, material_name) in [
        ("terrain_r3c4.png", "terrain_r3c4"),
        ("terrain_rm2c5.png", "terrain_rm2c5"),
    ] {
        let material = scene
            .materials
            .iter()
            .find(|material| material.name == material_name)
            .expect("terrain material");
        assert_eq!(material.texture_mappings[0].texture_name, texture_name);
        assert_eq!(material.shader, "ksPerPixel");
        assert!(scene
            .textures
            .iter()
            .any(|t| t.name == texture_name && t.active));
    }
}

#[test]
fn the_writer_embeds_one_dds_per_tile_and_no_shared_grass_texture() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        for (cx, cz) in [(0, 0), (1, 0), (0, 1)] {
            children.push(Kn5Node::Mesh(quad(
                &format!("1GRASS_tile_{cx}_{cz}"),
                grass,
            )));
        }
    }
    let tiles = vec![tile(0, 0), tile(1, 0), tile(0, 1)];
    apply_terrain_tiles_to_scene(&mut scene, &tiles, &[]);
    scene.prune_unused().expect("prune");

    let (bytes, _) = write_kn5_bytes(&scene).expect("write kn5");
    for name in ["terrain_r0c0.dds", "terrain_r1c0.dds", "terrain_r0c1.dds"] {
        assert!(
            bytes.windows(name.len()).any(|window| window == name.as_bytes()),
            "falta la textura {name} en el .kn5"
        );
    }
    assert!(
        !bytes
            .windows(b"grass.png".len())
            .any(|window| window == b"grass.png"),
        "el terreno no puede seguir compartiendo la textura procedural"
    );
}

#[test]
fn the_terrain_uses_the_multilayer_shader_when_the_detail_photos_are_there() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(quad("1GRASS_tile_0_0", grass)));
    }
    let detail = |surface: &str| PhotoTextureInput {
        texture_name: format!("{surface}.png"),
        color: generate_procedural_png(ProceduralTextureKind::Grass, 8).expect("png"),
        normal: None,
        detail: None,
    };
    let details = vec![
        detail("grass"),
        detail("dirt"),
        detail("gravel"),
        detail("concrete"),
    ];
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0)], &details);

    let material = scene
        .materials
        .iter()
        .find(|material| material.name == "terrain_r0c0")
        .expect("material multicapa");
    assert_eq!(material.shader, "ksMultilayer_fresnel_nm");
    let slots: Vec<&str> = material
        .texture_mappings
        .iter()
        .map(|mapping| mapping.name.as_str())
        .collect();
    for expected in [
        "txDiffuse", "txMask", "txDetailR", "txDetailG", "txDetailB", "txDetailA",
    ] {
        assert!(slots.contains(&expected), "falta {expected}: {slots:?}");
    }
    for mult in ["multR", "multG", "multB", "multA"] {
        let property = material
            .properties
            .iter()
            .find(|property| property.name == mult)
            .unwrap_or_else(|| panic!("falta {mult}"));
        assert!(property.value_a > 0.0, "{mult} tiene que repetir la textura");
    }
    // Sin `magicMult` el shader multiplica los detalles por 0 y el terreno sale negro en AC.
    let magic = material
        .properties
        .iter()
        .find(|property| property.name == "magicMult")
        .expect("falta magicMult");
    assert!(magic.value_a > 0.0, "magicMult a 0 deja el terreno negro");
    assert!(
        !slots.contains(&"txNormal"),
        "el normal de detalle va en txDetailNM, no en txNormal: {slots:?}"
    );
    assert!(scene
        .textures
        .iter()
        .any(|texture| texture.name == "terrain_r0c0_mask.png"));
}

#[test]
fn a_plain_tile_keeps_the_photo_alone_even_with_the_detail_photos_present() {
    // El terreno lejano no paga la máscara ni las cuatro capas de detalle.
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(quad("1GRASS_tile_0_0", grass)));
        children.push(Kn5Node::Mesh(quad("LAND_far__tile_1000001_0", grass)));
    }
    let detail = |surface: &str| PhotoTextureInput {
        texture_name: format!("{surface}.png"),
        color: generate_procedural_png(ProceduralTextureKind::Grass, 8).expect("png"),
        normal: None,
        detail: None,
    };
    let details = vec![detail("grass"), detail("dirt"), detail("gravel"), detail("concrete")];
    let mut far = tile(1_000_001, 0);
    far.plain = true;
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0), far], &details);

    let by_name = |name: &str| {
        scene
            .materials
            .iter()
            .find(|material| material.name == name)
            .unwrap_or_else(|| panic!("falta {name}"))
    };
    assert_eq!(by_name("terrain_r0c0").shader, "ksMultilayer_fresnel_nm");
    let far_material = by_name("terrain_r1000001c0");
    assert_eq!(far_material.shader, "ksPerPixel");
    assert!(far_material
        .texture_mappings
        .iter()
        .all(|mapping| mapping.name == "txDiffuse"));
    assert!(!scene
        .textures
        .iter()
        .any(|texture| texture.name == "terrain_r1000001c0_mask.png"));
    // La malla del horizonte (sufijo `__tile_`) se ata a su material.
    let ids = material_ids(&scene);
    let far_index = scene
        .materials
        .iter()
        .position(|material| material.name == "terrain_r1000001c0")
        .expect("indice");
    assert_eq!(ids["LAND_far__tile_1000001_0"], far_index);
}

#[test]
fn a_mesh_without_a_tile_suffix_keeps_its_original_material() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(quad("1GRASS_shoulder", grass)));
    }
    let report = apply_terrain_tiles_to_scene(&mut scene, &[tile(7, 8)], &[]);
    assert_eq!(report.tiles_bound, 0);
    let ids = material_ids(&scene);
    assert_eq!(ids["1GRASS_shoulder"], grass);
}

/// A slot the photo plan does not know (the surface core cut a cell the road grid did not) still
/// gets its cell's photo instead of being left as plain grass.
#[test]
fn a_slot_without_a_photo_of_its_own_takes_the_one_of_its_cell() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(quad("1GRASS_tile_3_4_s1_0", grass)));
    }
    apply_terrain_tiles_to_scene(&mut scene, &[tile(3, 4)], &[]);
    let ids = material_ids(&scene);
    let whole = scene
        .materials
        .iter()
        .position(|material| material.name == "terrain_r3c4")
        .expect("the cell's material");
    assert_eq!(ids["1GRASS_tile_3_4_s1_0"], whole);
}
