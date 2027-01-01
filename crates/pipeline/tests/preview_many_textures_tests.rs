// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La vista previa de una pista por losetas lleva una textura por baldosa al visor, sin perder
//! ninguna y sin duplicarlas.

use std::collections::HashSet;

use terracorsa_ac_formats::{
    apply_terrain_tiles_to_scene, generate_procedural_png, terrain_tile_material_name, Kn5Mesh,
    Kn5Node, Kn5Scene, Kn5Vertex, ProceduralTextureKind, TerrainTileSlot, TerrainTileTexture,
};
use terracorsa_pipeline::encode_preview_scenes;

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

#[test]
fn the_preview_manifest_carries_one_texture_per_terrain_tile() {
    const TILES: i32 = 134;
    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    let grass = terracorsa_ac_formats::default_material_index("mat_grass");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        for index in 0..TILES {
            children.push(Kn5Node::Mesh(quad(
                &format!("1GRASS_tile_{index}_0"),
                grass,
            )));
        }
    }
    let png = generate_procedural_png(ProceduralTextureKind::Grass, 8).expect("png");
    let tiles: Vec<TerrainTileTexture> = (0..TILES)
        .map(|index| {
            let material = terrain_tile_material_name(index, 0, TerrainTileSlot::WHOLE_CELL);
            TerrainTileTexture {
                cell_x: index,
                cell_z: 0,
                slot: TerrainTileSlot::WHOLE_CELL,
                material: material.clone(),
                texture_name: format!("{material}.png"),
                tile_size_m: 400.0,
                bytes: png.clone(),
                plain: false,
                synthetic: false,
            }
        })
        .collect();
    apply_terrain_tiles_to_scene(&mut scene, &tiles, &[]);
    scene.prune_unused().expect("prune");

    let started = std::time::Instant::now();
    let encoded = encode_preview_scenes([("terrain.kn5", &scene)]);
    let elapsed = started.elapsed();

    let names: HashSet<&str> = encoded
        .scene
        .textures
        .iter()
        .map(|(name, _)| name.as_str())
        .collect();
    for tile in &tiles {
        assert!(
            names.contains(tile.texture_name.as_str()),
            "falta la textura {} en la vista previa",
            tile.texture_name
        );
    }
    assert_eq!(
        names.len(),
        encoded.scene.textures.len(),
        "no puede haber texturas repetidas en el manifiesto"
    );
    assert!(
        encoded.scene.byte_len() >= 134 * 8 * 8 * 3,
        "el transporte se quedó corto: {} bytes",
        encoded.scene.byte_len()
    );
    assert!(
        elapsed.as_secs() < 5,
        "codificar 134 losetas tardó {elapsed:?}"
    );
}
