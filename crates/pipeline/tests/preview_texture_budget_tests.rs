// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La vista previa sirve las texturas del terreno reducidas: una loseta del pasillo a 512 px y una
//! del paisaje a 256, mientras el `.kn5` de la exportación conserva su resolución completa.

use terracorsa_ac_formats::{
    image_side, Kn5Material, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, Kn5Vertex, TextureMapping,
    Transform4x4,
};
use terracorsa_pipeline::encode_preview_scenes;

const BIG_SIDE: u32 = 1024;

/// A photo-like PNG of `side` pixels, opaque.
fn big_png(side: u32) -> Vec<u8> {
    let mut pixels = Vec::with_capacity((side * side * 3) as usize);
    for y in 0..side {
        for x in 0..side {
            pixels.push((x % 256) as u8);
            pixels.push((y % 256) as u8);
            pixels.push(((x * y) % 256) as u8);
        }
    }
    let mut bytes = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut bytes, side, side);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        writer.write_image_data(&pixels).expect("png data");
    }
    bytes
}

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

/// One scene whose only material draws `texture` on `mesh_name`.
fn scene_with_texture(mesh_name: &str, texture: &str, bytes: Vec<u8>) -> Kn5Scene {
    let material_name = texture.trim_end_matches(".png");
    let mut material =
        Kn5Material::standard_per_pixel(material_name, texture, 0.35, 0.5, 0.02, 4.0);
    material
        .texture_mappings
        .push(TextureMapping::diffuse(texture.to_string()));
    Kn5Scene {
        textures: vec![Kn5Texture::new(texture, bytes)],
        materials: vec![material],
        root: Kn5Node::dummy(
            "Root",
            Transform4x4::identity(),
            vec![Kn5Node::Mesh(quad(mesh_name, 0))],
        ),
    }
}

fn preview_texture<'a>(
    encoded: &'a terracorsa_pipeline::EncodedPreview,
    name: &str,
) -> &'a [u8] {
    encoded
        .scene
        .textures
        .iter()
        .find(|(texture, _)| texture == name)
        .map(|(_, bytes)| bytes.as_slice())
        .unwrap_or_else(|| panic!("falta {name} en la vista previa"))
}

#[test]
fn the_corridor_photo_reaches_the_viewer_at_512_and_the_landscape_at_256() {
    let corridor = scene_with_texture(
        "1GRASS_tile_0_0",
        "terrain_r0c0.png",
        big_png(BIG_SIDE),
    );
    let landscape = scene_with_texture(
        "LAND_far__tile_0_0",
        "terrain_far.png",
        big_png(BIG_SIDE),
    );
    let encoded = encode_preview_scenes([
        ("terrain.kn5", &corridor),
        ("terrain_far.kn5", &landscape),
    ]);

    let corridor_side = image_side(preview_texture(&encoded, "terrain_r0c0.png"))
        .expect("la foto del pasillo es PNG");
    assert_eq!(corridor_side, (512, 512));

    let landscape_side = image_side(preview_texture(&encoded, "terrain_far.png"))
        .expect("la foto del paisaje es PNG");
    assert_eq!(landscape_side, (256, 256));
}

#[test]
fn the_export_textures_keep_their_full_resolution() {
    let scene = scene_with_texture("1GRASS_tile_0_0", "terrain_r0c0.png", big_png(BIG_SIDE));
    let before = scene.textures[0].data.len();
    let _ = encode_preview_scenes([("terrain.kn5", &scene)]);

    assert_eq!(
        scene.textures[0].data.len(),
        before,
        "codificar la vista previa no toca las texturas que va a escribir el .kn5"
    );
    assert_eq!(
        image_side(&scene.textures[0].data),
        Some((BIG_SIDE, BIG_SIDE))
    );
}

#[test]
fn a_texture_that_already_fits_travels_untouched() {
    let small = big_png(64);
    let scene = scene_with_texture("1GRASS_tile_0_0", "detail.png", small.clone());
    let encoded = encode_preview_scenes([("terrain.kn5", &scene)]);

    assert_eq!(preview_texture(&encoded, "detail.png"), small.as_slice());
}

#[test]
fn a_photo_asked_again_from_the_viewer_keeps_the_weight_of_its_neighbours() {
    let photo = big_png(BIG_SIDE);
    let reduced = terracorsa_pipeline::preview::shrink_photo_for_preview(&photo)
        .expect("la foto se reduce");
    assert_eq!(image_side(&reduced), Some((512, 512)));

    let small = big_png(256);
    assert!(
        terracorsa_pipeline::preview::shrink_photo_for_preview(&small).is_none(),
        "una foto que ya cabe no se vuelve a codificar"
    );
}
