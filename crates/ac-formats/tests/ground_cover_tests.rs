// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La maleza del borde de la carretera: un atlas procedural de tarjetas recortadas y su material.
//!
//! Las tarjetas de hierba y matorral tienen que venir con alfa (se recortan con `ksAlphaRef`) y
//! los cantos y la roca, que se dibujan como piezas pequeñas, tienen que ser opacos: si el alfa de
//! esas celdas fuese 0 el recorte se los comería en el juego.

use std::collections::HashSet;

use terracorsa_ac_formats::{
    decode_image_rgba8, default_material_index, generate_default_materials, generate_procedural_png,
    ground_cover_uv_inset, ProceduralTextureKind, GROUND_CELL_BROOM, GROUND_CELL_EARTH,
    GROUND_CELL_LITTER, GROUND_CELL_PEBBLE, GROUND_CELL_ROCK, GROUND_CELL_SCRUB,
    GROUND_CELL_TUFT_DRY, GROUND_CELL_TUFT_GREEN, GROUND_COVER_CELLS, GROUND_COVER_COLUMNS,
    GROUND_COVER_HEIGHT, GROUND_COVER_SIZE,
};

/// Fraction of the texels of one atlas cell that are opaque, in `0..=1`.
fn opaque_share(cell: u32) -> f32 {
    let png = generate_procedural_png(ProceduralTextureKind::GroundCover, GROUND_COVER_SIZE)
        .expect("atlas png");
    let (width, height, rgba) = decode_image_rgba8(&png).expect("decode");
    assert_eq!((width, height), (GROUND_COVER_SIZE, GROUND_COVER_HEIGHT));
    let cell_px = width / GROUND_COVER_COLUMNS;
    let col = cell % GROUND_COVER_COLUMNS;
    let row = cell / GROUND_COVER_COLUMNS;
    let mut opaque = 0_usize;
    for y in (row * cell_px)..((row + 1) * cell_px) {
        for x in (col * cell_px)..((col + 1) * cell_px) {
            let at = ((y * width + x) * 4) as usize;
            if rgba[at + 3] >= 128 {
                opaque += 1;
            }
        }
    }
    opaque as f32 / (cell_px * cell_px) as f32
}

#[test]
fn the_atlas_cuts_the_plants_out_and_leaves_the_stone_opaque() {
    for tuft in [
        GROUND_CELL_TUFT_DRY,
        GROUND_CELL_TUFT_GREEN,
        GROUND_CELL_SCRUB,
        GROUND_CELL_BROOM,
    ] {
        let share = opaque_share(tuft);
        assert!(
            (0.05..0.85).contains(&share),
            "cell {tuft} is {share:.2} opaque: a card has to keep most of its cell empty to read \
             as a plant"
        );
    }
    for solid in [GROUND_CELL_PEBBLE, GROUND_CELL_ROCK, GROUND_CELL_EARTH, GROUND_CELL_LITTER] {
        let share = opaque_share(solid);
        assert!(
            share > 0.99,
            "cell {solid} is {share:.2} opaque: a pebble drawn from it would be cut to pieces"
        );
    }
}

#[test]
fn every_cell_has_its_own_rectangle_of_the_atlas() {
    let mut seen: HashSet<[u32; 4]> = HashSet::new();
    for cell in 0..GROUND_COVER_CELLS {
        let [u0, v0, u1, v1] = ground_cover_uv_inset(cell, 0.02);
        assert!(u0 >= 0.0 && v0 >= 0.0 && u1 <= 1.0 && v1 <= 1.0, "cell {cell} leaves the atlas");
        assert!(u1 > u0 && v1 > v0, "cell {cell} is empty");
        // A grid, not a collage: no two cells read the same texels.
        let key: [u32; 4] = [
            (u0 * 1_000.0).round() as u32,
            (v0 * 1_000.0).round() as u32,
            (u1 * 1_000.0).round() as u32,
            (v1 * 1_000.0).round() as u32,
        ];
        assert!(seen.insert(key), "cell {cell} repeats a rectangle");
    }
}

#[test]
fn the_default_material_set_carries_the_ground_cover_material() {
    let index = default_material_index("mat_ground_cover");
    let materials = generate_default_materials();
    let material = materials.get(index).expect("material de la maleza");
    assert_eq!(material.name, "mat_ground_cover");
    assert!(
        material.alpha_tested,
        "la tarjeta de hierba se recorta con ksAlphaRef"
    );
    assert_eq!(material.blend_mode, terracorsa_ac_formats::BlendMode::Opaque);
    let diffuse = material
        .texture_mappings
        .iter()
        .find(|mapping| mapping.name == "txDiffuse")
        .expect("txDiffuse");
    assert_eq!(diffuse.texture_name, "ground_cover.png");
    // Un solo material para las cuatro clases de borde: una celda de cuneta, una llamada de dibujo.
    assert_eq!(
        materials
            .iter()
            .filter(|material| material.name == "mat_ground_cover")
            .count(),
        1
    );
}
