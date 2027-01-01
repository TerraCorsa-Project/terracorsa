// SPDX-License-Identifier: AGPL-3.0-or-later

//! Con una textura fotográfica en la caché, la vista previa sirve esa fotografía.

use std::fs;
use std::path::PathBuf;

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

/// PNG diminuto de un solo color, que la caché de fotos acepta como mapa de color o normal.
fn solid_png(path: &PathBuf, rgba: [u8; 4]) {
    fs::create_dir_all(path.parent().expect("parent")).expect("cache dir");
    let file = fs::File::create(path).expect("png file");
    let mut encoder = png::Encoder::new(file, 4, 4);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().expect("png header");
    let mut pixels = Vec::with_capacity(4 * 4 * 4);
    for _ in 0..16 {
        pixels.extend_from_slice(&rgba);
    }
    writer.write_image_data(&pixels).expect("png pixels");
}

/// Color central del PNG servido por la vista previa, en RGB.
fn centre_pixel(bytes: &[u8]) -> [u8; 3] {
    let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = decoder.read_info().expect("png info");
    let mut buffer = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut buffer).expect("png frame");
    let stride = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        other => panic!("unexpected PNG colour type {other:?}"),
    };
    let centre = ((info.height / 2) * info.width + info.width / 2) as usize;
    let start = centre * stride;
    buffer[start..start + 3].try_into().expect("rgb pixel")
}

#[test]
fn cached_photo_textures_are_the_ones_the_preview_serves() {
    let cache = std::env::temp_dir().join(format!(
        "terracorsa_preview_photo_cache_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&cache);
    let asset = cache
        .join("textures")
        .join("ambientcg")
        .join("Road012A");
    let red = [203u8, 24, 32, 255];

    solid_png(&asset.join("Road012A_1K-JPG_Color.jpg"), red);
    solid_png(&asset.join("Road012A_1K-JPG_NormalDX.jpg"), [128, 128, 255, 255]);
    std::env::set_var("TERRACORSA_CACHE_DIR", &cache);

    let out = std::env::temp_dir().join(format!(
        "terracorsa_preview_photo_out_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&out);
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("preview");
    std::env::remove_var("TERRACORSA_CACHE_DIR");

    assert!(
        summary.preview.textures.iter().any(|t| t == "asphalt.png"),
        "the asphalt photograph must be served, got {:?}",
        summary.preview.textures
    );
    let scene = summary.preview_scene.as_ref().expect("preview buffers");
    let asphalt = scene.texture("asphalt.png").expect("asphalt bytes");
    assert_eq!(
        &asphalt[..8],
        b"\x89PNG\r\n\x1a\n",
        "the served texture must be a PNG the browser can decode"
    );
    let pixel = centre_pixel(asphalt);
    // The cached photograph is red, so the served texel has to keep that hue. Its brightness is
    // not the photograph's any more: asphalt is normalized onto the carriageway's albedo band
    // before it ships, which is the whole point of that step, so a red tile arrives as a dark red.
    assert!(
        pixel[0] > 120 && pixel[0] as u32 > 2 * pixel[1] as u32 && pixel[0] as u32 > 2 * pixel[2] as u32,
        "the preview must serve the cached photograph, got {pixel:?}"
    );

    let asphalt_material = summary
        .preview
        .materials
        .iter()
        .find(|m| m.name == "mat_asphalt")
        .expect("mat_asphalt");
    // The carriageway became a multi-layer material: its relief is the aggregate detail normal,
    // which is what the preview has to show over the macro photo.
    assert_eq!(
        asphalt_material.detail_normal_texture.as_deref(),
        Some("asphalt_grain_normal.png"),
        "the detail normal the .kn5 binds must reach the preview"
    );
    assert_eq!(asphalt_material.shader, "ksMultilayer_fresnel_nm");
    assert!(scene.texture("asphalt_grain_normal.png").is_some());
    assert!(scene.texture("asphalt_grain.png").is_some());
    assert!(scene.texture("asphalt_mask.png").is_some());

    let _ = fs::remove_dir_all(&cache);
    let _ = fs::remove_dir_all(&out);
}
