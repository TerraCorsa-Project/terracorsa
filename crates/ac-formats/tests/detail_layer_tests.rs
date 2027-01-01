// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The detail layers of the ground and of the carriageway: the half of the close-up sharpness that
//! a macro photo cannot give, and the numbers a `.kn5` has to carry for the game to draw it.

use std::io::Cursor;

use terracorsa_ac_formats::{
    apply_terrain_tiles_to_scene, decode_image_rgba8, default_material_index, generate_procedural_png,
    terrain_tile_material_name, walk_kn5_reader, write_kn5_bytes, Kn5MaterialEntry, Kn5Mesh, Kn5Node,
    Kn5Scene, Kn5Sink, Kn5Vertex, PhotoTextureInput, ProceduralTextureKind, TerrainTileSlot,
    TerrainTileTexture, DETAIL_TEXTURE_SIZE,
};

/// A square of ground `side_m` metres across whose photo UV runs 0..1, which is what both the
/// mesh generator and the surface core write for a terrain tile.
fn ground_quad(name: &str, side_m: f32, material_id: usize) -> Kn5Mesh {
    Kn5Mesh::visual(
        name,
        vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([side_m, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([side_m, 0.0, side_m], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([0.0, 0.0, side_m], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        material_id,
    )
}

fn tile(cx: i32, cz: i32, tile_size_m: f32) -> TerrainTileTexture {
    let material = terrain_tile_material_name(cx, cz, TerrainTileSlot::WHOLE_CELL);
    TerrainTileTexture {
        cell_x: cx,
        cell_z: cz,
        slot: TerrainTileSlot::WHOLE_CELL,
        material: material.clone(),
        texture_name: format!("{material}.png"),
        tile_size_m,
        bytes: generate_procedural_png(ProceduralTextureKind::Grass, 16).expect("png"),
        plain: false,
        synthetic: false,
    }
}

fn detail(surface: &str) -> PhotoTextureInput {
    PhotoTextureInput {
        texture_name: format!("{surface}.png"),
        color: generate_procedural_png(ProceduralTextureKind::Grass, 32).expect("png"),
        normal: Some(
            generate_procedural_png(ProceduralTextureKind::AsphaltNormal, 32).expect("png"),
        ),
        detail: None,
    }
}

/// A detail source at the resolution the photo cache ships, so the exporter has a megapixel to
/// work with instead of a thumbnail it cannot enlarge.
fn full_size_detail(surface: &str) -> PhotoTextureInput {
    PhotoTextureInput {
        texture_name: format!("{surface}.png"),
        color: generate_procedural_png(ProceduralTextureKind::Grass, DETAIL_TEXTURE_SIZE)
            .expect("png"),
        normal: Some(
            generate_procedural_png(ProceduralTextureKind::AsphaltNormal, DETAIL_TEXTURE_SIZE)
                .expect("png"),
        ),
        detail: None,
    }
}

fn all_details() -> Vec<PhotoTextureInput> {
    ["grass", "dirt", "gravel", "concrete"]
        .into_iter()
        .map(detail)
        .collect()
}

fn property(material: &terracorsa_ac_formats::Kn5Material, name: &str) -> [f32; 10] {
    let property = material
        .properties
        .iter()
        .find(|property| property.name.eq_ignore_ascii_case(name))
        .unwrap_or_else(|| panic!("falta {name}"));
    [
        property.value_a,
        property.value_b[0],
        property.value_b[1],
        property.value_c[0],
        property.value_c[1],
        property.value_c[2],
        property.value_d[0],
        property.value_d[1],
        property.value_d[2],
        property.value_d[3],
    ]
}

fn mapping_slot(material: &terracorsa_ac_formats::Kn5Material, name: &str) -> i32 {
    material
        .texture_mappings
        .iter()
        .find(|mapping| mapping.name == name)
        .unwrap_or_else(|| panic!("falta {name}"))
        .slot
}

#[test]
fn the_terrain_detail_layer_is_two_millimetres_per_texel() {
    // A 300 m mesh whose photo UV runs 0..1 over it registers ~300 m per UV unit, while the tile
    // the plan hands over says 600 m: the period has to come from the mesh, or the detail repeats
    // at half the size it was meant to.
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
    }
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0, 600.0)], &all_details());

    let material = scene
        .materials
        .iter()
        .find(|material| material.name == "terrain_r0c0")
        .expect("material multicapa");
    assert_eq!(material.shader, "ksMultilayer_fresnel_nm");
    let mult_r = property(material, "multR")[0];
    // 300 m of tile over the 2 m the grass layer repeats: the multiplier is a bit over or under
    // 150, never the 300 that `tile_size_m` alone would give.
    assert!(
        (130.0..=170.0).contains(&mult_r),
        "multR {mult_r} no sale de los metros por UV de la malla (300 m / 2 m = 150)"
    );
    // Two millimetres per texel, which is what the close-up needs and the reference has.
    for (name, layer_mm) in [("multR", 2.0), ("multG", 2.1), ("multB", 2.0), ("multA", 1.1)] {
        let mult = property(material, name)[0];
        let texel_m = 300.0 / mult / DETAIL_TEXTURE_SIZE as f32;
        let wanted = layer_mm / 1000.0;
        assert!(
            (texel_m - wanted).abs() <= wanted * 0.15,
            "{name} deja {:.2} mm por texel, se esperaban {layer_mm:.1} mm",
            texel_m * 1000.0
        );
    }
}

#[test]
fn the_detail_normal_is_a_vec2_in_value_b_and_sits_in_slot_21() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
    }
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0, 300.0)], &all_details());
    let material = scene
        .materials
        .iter()
        .find(|material| material.name == "terrain_r0c0")
        .expect("material multicapa");

    assert_eq!(mapping_slot(material, "txDetailNM"), 21);
    let normal_mult = property(material, "detailNMMult");
    let mult_r = property(material, "multR")[0];
    assert_eq!(normal_mult[0], 0.0, "detailNMMult no es un escalar en value_a");
    assert_eq!(normal_mult[1], mult_r);
    assert_eq!(normal_mult[2], mult_r);
    assert!(
        !material
            .texture_mappings
            .iter()
            .any(|mapping| mapping.name == "txNormal"),
        "el normal de detalle no puede ir en txNormal"
    );
}

#[test]
fn every_detail_layer_is_1024_px_and_has_its_own_texture() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
    }
    let full: Vec<PhotoTextureInput> = ["grass", "dirt", "gravel", "concrete"]
        .into_iter()
        .map(full_size_detail)
        .collect();
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0, 300.0)], &full);

    let mut names = Vec::new();
    for texture_name in [
        "terrain_detail_grass.png",
        "terrain_detail_dry.png",
        "terrain_detail_earth.png",
        "terrain_detail_rock.png",
        "terrain_detail_normal.png",
    ] {
        let texture = scene
            .textures
            .iter()
            .find(|texture| texture.name == texture_name)
            .unwrap_or_else(|| panic!("falta {texture_name}"));
        let (width, height, rgba) = decode_image_rgba8(&texture.data).expect("png");
        assert_eq!(width, DETAIL_TEXTURE_SIZE, "{texture_name} tiene {width} px");
        assert_eq!(height, DETAIL_TEXTURE_SIZE);
        if texture_name != "terrain_detail_normal.png" {
            // A detail layer modulates the aerial photo: it is neutral and its mean is the
            // brightness the ground keeps, or the whole stage would take a colour of its own.
            let rgb: Vec<u8> = rgba
                .as_chunks::<4>()
                .0
                .iter()
                .flat_map(|px| [px[0], px[1], px[2]])
                .collect();
            let mean = |channel: usize| -> f32 {
                rgb.chunks_exact(3).map(|px| f32::from(px[channel])).sum::<f32>()
                    / (rgb.len() / 3) as f32
            };
            let luminance =
                (0.2126 * mean(0) + 0.7152 * mean(1) + 0.0722 * mean(2)).round();
            assert!(
                (165.0..=195.0).contains(&luminance),
                "{texture_name} tiene una media de {luminance}, fuera de 165-195"
            );
            // A quarter of the photo's chroma survives, which is what tells a grass layer from a
            // gravel one; the rest of the colour comes from the photo below.
            assert!(
                (mean(0) - mean(2)).abs() <= 30.0,
                "{texture_name} lleva color propio: R-B de {:.0}",
                mean(0) - mean(2)
            );
            // The repeat must not show as a seam: the two opposite columns of the layer have to
            // meet as two neighbours of the middle would.
            let column = |x: u32| -> f32 {
                let mut sum = 0.0_f64;
                for y in 0..height {
                    let idx = ((y * width + x) * 4) as usize;
                    sum += 0.2126 * f64::from(rgba[idx])
                        + 0.7152 * f64::from(rgba[idx + 1])
                        + 0.0722 * f64::from(rgba[idx + 2]);
                }
                (sum / f64::from(height)) as f32
            };
            let seam = (column(0) - column(width - 1)).abs();
            let neighbour = (column(width / 2) - column(width / 2 + 1)).abs();
            assert!(
                seam <= neighbour * 3.0 + 2.0,
                "{texture_name} no cierra en el borde: {seam:.1} contra {neighbour:.1} dentro"
            );
        }
        names.push(texture_name);
    }
    // A layer of its own and not the colour photo of the verge: `grass.png` is the material of a
    // whole surface, repeated every two metres as a detail it would be a blur.
    let material = scene
        .materials
        .iter()
        .find(|material| material.name == "terrain_r0c0")
        .expect("material multicapa");
    for slot in ["txDetailR", "txDetailG", "txDetailB", "txDetailA"] {
        let texture = material
            .texture_mappings
            .iter()
            .find(|mapping| mapping.name == slot)
            .expect(slot)
            .texture_name
            .clone();
        assert!(names.contains(&texture.as_str()), "{slot} ata {texture}");
    }
}

#[test]
fn neighbouring_tiles_do_not_repeat_the_detail_at_the_same_period() {
    // The same four layers at the same period on every tile line up into a grid the eye picks up
    // from the car; the period is nudged per tile so no two neighbours match.
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        for (cx, cz) in [(0, 0), (1, 0), (0, 1)] {
            children.push(Kn5Node::Mesh(ground_quad(
                &format!("1GRASS_tile_{cx}_{cz}"),
                300.0,
                grass,
            )));
        }
    }
    let tiles = [tile(0, 0, 300.0), tile(1, 0, 300.0), tile(0, 1, 300.0)];
    apply_terrain_tiles_to_scene(&mut scene, &tiles, &all_details());

    let mults: Vec<f32> = ["terrain_r0c0", "terrain_r1c0", "terrain_r0c1"]
        .iter()
        .map(|name| {
            let material = scene
                .materials
                .iter()
                .find(|material| material.name == *name)
                .unwrap_or_else(|| panic!("falta {name}"));
            property(material, "multR")[0]
        })
        .collect();
    let mut unique = mults.clone();
    unique.sort_by(|a, b| a.partial_cmp(b).expect("orden"));
    unique.dedup();
    assert_eq!(
        unique.len(),
        mults.len(),
        "los periodos de las losetas vecinas coinciden: {mults:?}"
    );
}

/// Collects the material table of a `.kn5` written by the exporter, as the streaming reader of the
/// game files sees it.
#[derive(Default)]
struct MaterialSink {
    materials: Vec<Kn5MaterialEntry>,
}

impl Kn5Sink for MaterialSink {
    fn material(&mut self, _index: usize, material: &Kn5MaterialEntry) {
        self.materials.push(material.clone());
    }
}

#[test]
fn the_written_kn5_carries_the_detail_layers_the_reader_returns() {
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
    }
    apply_terrain_tiles_to_scene(&mut scene, &[tile(0, 0, 300.0)], &all_details());
    scene.prune_unused().expect("prune");

    let (bytes, _) = write_kn5_bytes(&scene).expect("write kn5");
    let mut sink = MaterialSink::default();
    walk_kn5_reader(Cursor::new(bytes), &mut sink).expect("read back");
    let material = sink
        .materials
        .iter()
        .find(|material| material.name == "terrain_r0c0")
        .expect("material en el .kn5");
    assert_eq!(material.shader, "ksMultilayer_fresnel_nm");
    let normal = material
        .mappings
        .iter()
        .find(|mapping| mapping.name == "txDetailNM")
        .expect("txDetailNM");
    assert_eq!(normal.slot, 21);
    assert_eq!(normal.texture, "terrain_detail_normal.dds");
    let detail_normal = material
        .properties
        .iter()
        .find(|property| property.name == "detailNMMult")
        .expect("detailNMMult");
    let mult_r = material.property("multR").expect("multR");
    assert_eq!(detail_normal.values[0], 0.0);
    assert_eq!(detail_normal.values[1], mult_r);
    assert_eq!(detail_normal.values[2], mult_r);
}

/// The material of a tile is shared by the tile itself and by the verge of the same cell, which
/// carries the UV of the whole cell. The multiplier has to be the one of the ground the tile is
/// mostly made of, so a strip of verge does not move the period of the ground beside it.
#[test]
fn the_verge_of_a_cell_does_not_change_the_period_of_the_tile() {
    let mut alone = Kn5Scene::with_default_assets().expect("default assets");
    let grass = default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut alone.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
    }
    apply_terrain_tiles_to_scene(&mut alone, &[tile(0, 0, 600.0)], &all_details());
    let mult_alone = property(
        alone
            .materials
            .iter()
            .find(|material| material.name == "terrain_r0c0")
            .expect("material multicapa"),
        "multR",
    )[0];

    // The same tile plus a verge of 120 m by 3 m, whose UV runs over the 600 m cell.
    let mut with_verge = Kn5Scene::with_default_assets().expect("default assets");
    if let Kn5Node::Dummy { children, .. } = &mut with_verge.root {
        children.push(Kn5Node::Mesh(ground_quad("1GRASS_tile_0_0", 300.0, grass)));
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "1GRASS_verge_l_street__tile_0_0",
            vec![
                Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([120.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.2, 0.0]),
                Kn5Vertex::new([120.0, 0.0, 3.0], [0.0, 1.0, 0.0], [0.2, 0.005]),
                Kn5Vertex::new([0.0, 0.0, 3.0], [0.0, 1.0, 0.0], [0.0, 0.005]),
            ],
            vec![0, 1, 2, 0, 2, 3],
            grass,
        )));
    }
    apply_terrain_tiles_to_scene(&mut with_verge, &[tile(0, 0, 600.0)], &all_details());
    let mult_with_verge = property(
        with_verge
            .materials
            .iter()
            .find(|material| material.name == "terrain_r0c0")
            .expect("material multicapa"),
        "multR",
    )[0];

    assert_eq!(
        mult_alone, mult_with_verge,
        "la franja de arcén movió el periodo del suelo de la loseta"
    );
}
