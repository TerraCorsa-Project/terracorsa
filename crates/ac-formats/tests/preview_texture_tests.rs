// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La vista previa sirve copias reducidas de las texturas de la exportación: el `.kn5` no cambia,
//! pero el visor no necesita la foto a 0,5 m/px en todas las losetas.

use terracorsa_ac_formats::downscale_to_png;

/// One opaque photo with a soft gradient, as PNG.
fn gradient_png(side: u32) -> Vec<u8> {
    let mut pixels = Vec::with_capacity((side * side * 3) as usize);
    for y in 0..side {
        for x in 0..side {
            pixels.push((x * 255 / side.max(1)) as u8);
            pixels.push((y * 255 / side.max(1)) as u8);
            pixels.push(128);
        }
    }
    encode_png(side, side, png::ColorType::Rgb, &pixels)
}

fn encode_png(side: u32, rows: u32, color: png::ColorType, data: &[u8]) -> Vec<u8> {
    let mut bytes = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut bytes, side, rows);
        encoder.set_color(color);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        writer.write_image_data(data).expect("png data");
    }
    bytes
}

fn decode_rgba(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("png decoder");
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buffer).expect("png frame");
    let data = &buffer[..info.buffer_size()];
    let rgba = match info.color_type {
        png::ColorType::Rgba => data.to_vec(),
        png::ColorType::Rgb => data
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[1], px[2], 255])
            .collect(),
        other => panic!("color inesperado {other:?}"),
    };
    (info.width, info.height, rgba)
}

#[test]
fn a_big_photo_comes_out_at_the_preview_side() {
    let source = gradient_png(1024);
    let reduced = downscale_to_png(&source, 512).expect("la foto se reduce");

    let (width, height, _) = decode_rgba(&reduced);
    assert_eq!((width, height), (512, 512));
    assert!(
        reduced.len() * 2 < source.len(),
        "a quarter of the pixels must weigh much less: {} vs {}",
        reduced.len(),
        source.len()
    );
}

#[test]
fn the_reduction_keeps_the_colours_of_the_source() {
    let source = gradient_png(512);
    let reduced = downscale_to_png(&source, 128).expect("la foto se reduce");
    let (_, _, source_px) = decode_rgba(&source);
    let (_, _, reduced_px) = decode_rgba(&reduced);
    let mean = |pixels: &[u8]| -> [f64; 3] {
        let mut sum = [0.0; 3];
        for pixel in pixels.as_chunks::<4>().0 {
            for channel in 0..3 {
                sum[channel] += f64::from(pixel[channel]);
            }
        }
        let count = (pixels.len() / 4) as f64;
        [sum[0] / count, sum[1] / count, sum[2] / count]
    };
    let before = mean(&source_px);
    let after = mean(&reduced_px);
    for channel in 0..3 {
        assert!(
            (before[channel] - after[channel]).abs() < 2.0,
            "canal {channel}: {before:?} vs {after:?}"
        );
    }
}

#[test]
fn a_texture_that_already_fits_is_left_untouched() {
    let source = gradient_png(128);
    assert!(downscale_to_png(&source, 512).is_none());
}

#[test]
fn a_jpeg_photo_comes_out_as_png() {
    let jpeg = include_bytes!("fixtures/gradient.jpg");
    let reduced = downscale_to_png(jpeg, 16).expect("el JPEG se reduce");
    assert!(reduced.starts_with(b"\x89PNG"), "la vista previa sirve PNG");
    let (width, height, _) = decode_rgba(&reduced);
    assert_eq!((width, height), (16, 16));
}

#[test]
fn a_texture_with_holes_keeps_its_alpha() {
    let side = 256;
    let mut pixels = Vec::with_capacity((side * side * 4) as usize);
    for _ in 0..side {
        for x in 0..side {
            let opaque = x >= side / 2;
            pixels.extend_from_slice(&[10, 200, 40, if opaque { 255 } else { 0 }]);
        }
    }
    let source = encode_png(side, side, png::ColorType::Rgba, &pixels);
    let reduced = downscale_to_png(&source, 64).expect("la textura se reduce");
    let (width, _, out) = decode_rgba(&reduced);
    assert_eq!(width, 64);
    let alpha_of = |x: u32| out[(x * 4 + 3) as usize];
    assert_eq!(alpha_of(2), 0, "el hueco sigue hueco");
    assert_eq!(alpha_of(61), 255, "lo opaco sigue opaco");
}
