// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The textures a detail layer is made of: they have to be neutral (they modulate the macro photo,
//! they do not paint a colour), seamless (they repeat every couple of metres under the wheels) and
//! the same on every build.

use terracorsa_ac_formats::detail_textures::{make_tileable_rgb, neutralise_detail};
use terracorsa_ac_formats::{
    asphalt_grain_normal_png, asphalt_grain_png, constant_detail_mask_png, decode_image_rgba8,
    DETAIL_TEXTURE_SIZE,
};

/// Mean luminance of the line `x` of an RGB image.
fn column_luminance(rgb: &[u8], width: u32, height: u32, x: u32) -> f32 {
    let mut sum = 0.0_f64;
    for y in 0..height {
        let idx = ((y * width + x) * 3) as usize;
        sum += 0.2126 * f64::from(rgb[idx])
            + 0.7152 * f64::from(rgb[idx + 1])
            + 0.0722 * f64::from(rgb[idx + 2]);
    }
    (sum / f64::from(height)) as f32
}

fn channel_mean(rgb: &[u8], channel: usize) -> f32 {
    let sum: f64 = rgb.chunks_exact(3).map(|px| f64::from(px[channel])).sum();
    (sum / (rgb.len() / 3) as f64) as f32
}

fn luminance_std(rgb: &[u8]) -> f32 {
    let values: Vec<f32> = rgb
        .chunks_exact(3)
        .map(|px| 0.2126 * f32::from(px[0]) + 0.7152 * f32::from(px[1]) + 0.0722 * f32::from(px[2]))
        .collect();
    let mean = values.iter().sum::<f32>() / values.len() as f32;
    (values.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / values.len() as f32).sqrt()
}

/// How far the first column is from the last, against the distance two neighbouring columns of the
/// middle of the texture have: a seamless repeat leaves the two numbers on the same order.
fn seam_ratio(rgb: &[u8], width: u32, height: u32) -> f32 {
    let edge = (column_luminance(rgb, width, height, 0)
        - column_luminance(rgb, width, height, width - 1))
    .abs();
    let middle = (column_luminance(rgb, width, height, width / 2)
        - column_luminance(rgb, width, height, width / 2 + 1))
    .abs();
    edge / middle.max(0.5)
}

#[test]
fn the_asphalt_grain_is_neutral_and_tiles() {
    let png = asphalt_grain_png(DETAIL_TEXTURE_SIZE).expect("png");
    let (width, height, rgba) = decode_image_rgba8(&png).expect("png");
    assert_eq!((width, height), (DETAIL_TEXTURE_SIZE, DETAIL_TEXTURE_SIZE));
    let rgb: Vec<u8> = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|px| [px[0], px[1], px[2]])
        .collect();

    // A detail layer is a modulation of the tone below it: it cannot be a colour of its own, and it
    // cannot be black, which would make the carriageway a smear of tar.
    let mean = channel_mean(&rgb, 0);
    assert!(
        (100.0..=140.0).contains(&mean),
        "grano de asfalto con media {mean:.0}, fuera de 100-140"
    );
    for channel in 1..3 {
        let difference = (channel_mean(&rgb, channel) - mean).abs();
        assert!(
            difference <= 6.0,
            "el grano tiene color propio: canal {channel} a {difference:.1} de la media"
        );
    }
    let spread = luminance_std(&rgb);
    assert!(
        (4.0..=30.0).contains(&spread),
        "desviación {spread:.1} fuera de 4-30: el grano tiene que leerse, no dominar"
    );
    assert!(
        seam_ratio(&rgb, width, height) <= 2.0,
        "el borde del grano no cierra: {:.1}× el salto entre columnas vecinas",
        seam_ratio(&rgb, width, height)
    );
}

#[test]
fn the_asphalt_grain_normal_breaks_the_light_softly_and_tiles() {
    let png = asphalt_grain_normal_png(DETAIL_TEXTURE_SIZE).expect("png");
    let (width, height, rgba) = decode_image_rgba8(&png).expect("png");
    let rgb: Vec<u8> = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|px| [px[0], px[1], px[2]])
        .collect();
    // A flat normal is (128, 128, 255); the aggregate tilts it a few levels and no more.
    let blue = channel_mean(&rgb, 2);
    assert!(
        (200.0..=245.0).contains(&blue),
        "normal de grano con Z media {blue:.0}, fuera de 200-245"
    );
    for channel in 0..2 {
        let mean = channel_mean(&rgb, channel);
        assert!(
            (110.0..=145.0).contains(&mean),
            "normal de grano descentrado en el canal {channel}: {mean:.0}"
        );
    }
    assert!(
        seam_ratio(&rgb, width, height) <= 2.0,
        "el normal de grano no cierra en el borde"
    );
}

#[test]
fn the_single_layer_mask_selects_the_first_detail_everywhere() {
    let png = constant_detail_mask_png().expect("png");
    let (width, height, rgba) = decode_image_rgba8(&png).expect("png");
    assert_eq!((width, height), (16, 16));
    for px in rgba.as_chunks::<4>().0 {
        assert_eq!(px, &[255, 0, 0, 0]);
    }
}

#[test]
fn a_neutralised_photo_keeps_its_structure_and_loses_its_colour() {
    let size = 32_u32;
    let mut rgb = Vec::with_capacity((size * size * 3) as usize);
    for y in 0..size {
        for x in 0..size {
            // A green field with a bright speckle pattern, at a mean well below the 180 a detail
            // layer wants.
            let speckle = if (x + y) % 3 == 0 { 30 } else { 0 };
            rgb.push((60 + speckle) as u8);
            rgb.push((95 + speckle) as u8);
            rgb.push((45 + speckle) as u8);
        }
    }
    let before = luminance_std(&rgb);
    neutralise_detail(&mut rgb, 180.0, 0.25);

    let mean = channel_mean(&rgb, 0);
    assert!(
        (175.0..=185.0).contains(&mean),
        "la capa neutra no cae en 180: {mean:.0}"
    );
    let spread = channel_mean(&rgb, 0) - channel_mean(&rgb, 2);
    assert!(
        spread.abs() <= 12.0,
        "la capa sigue teniendo el color de la foto: R-B de {spread:.0}"
    );
    // The grain survives: a layer of flat grey would show no structure over the photo.
    assert!(
        luminance_std(&rgb) >= before * 0.25,
        "la capa perdió su estructura al neutralizarla"
    );
}

#[test]
fn a_photo_with_a_hard_seam_is_made_to_tile() {
    let (width, height) = (64_u32, 64_u32);
    // A photograph of a field that gets brighter to the right and does not wrap: the left edge is
    // dark and the right edge bright, and the middle is as smooth as any photograph.
    let mut rgb = Vec::with_capacity((width * height * 3) as usize);
    for y in 0..height {
        for x in 0..width {
            let wave = (std::f32::consts::TAU * 3.0 * x as f32 / width as f32).sin() * 8.0;
            let value = 70.0 + 2.4 * x as f32 + wave + (y % 5) as f32;
            let value = value.clamp(0.0, 255.0) as u8;
            rgb.extend_from_slice(&[value, value, value]);
        }
    }
    let before = seam_ratio(&rgb, width, height);
    assert!(before > 20.0, "el recorte de prueba tiene que tener costura");

    make_tileable_rgb(&mut rgb, width, height);
    let after = seam_ratio(&rgb, width, height);
    assert!(
        after <= 2.0,
        "la costura sigue abierta: {after:.1}× el salto entre columnas vecinas (antes {before:.1})"
    );
}
