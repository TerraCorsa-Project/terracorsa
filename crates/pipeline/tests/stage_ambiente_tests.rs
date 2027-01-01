// SPDX-License-Identifier: AGPL-3.0-or-later

//! The stage atmosphere reaches the exported track: the two arches with their painted banners, the
//! dressing of the lines, and the Content Manager card drawn over the aerial photo.

use std::fs;
use std::path::PathBuf;

use terracorsa_ac_formats::{AssettoCorsaExporter, TerrainTileTexture, TrackPackageInput};
use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_stage_ambiente_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

#[test]
fn the_package_carries_the_two_arches_and_the_dressing_of_the_stage() {
    let out = temp_out("arches");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    let preview_names: Vec<&str> = summary
        .preview
        .meshes
        .iter()
        .map(|mesh| mesh.name.as_str())
        .collect();

    for key in ["start", "finish"] {
        assert!(
            preview_names.contains(&format!("gantry_legs_{key}").as_str()),
            "the {key} arch needs its latticed legs: {preview_names:?}"
        );
        assert!(
            preview_names.contains(&format!("gantry_banner_{key}").as_str()),
            "the {key} arch needs its painted banner"
        );
        assert!(
            preview_names.contains(&format!("1WALL_gantry_{key}").as_str()),
            "the {key} legs have to collide"
        );
    }
    let mut banners: Vec<&str> = summary
        .preview
        .materials
        .iter()
        .map(|material| material.name.as_str())
        .filter(|name| name.starts_with("mat_gantry_"))
        .collect();
    banners.sort_unstable();
    assert_eq!(
        banners,
        vec!["mat_gantry_finish", "mat_gantry_start"],
        "one painted banner per end"
    );
    for material in summary
        .preview
        .materials
        .iter()
        .filter(|material| material.name.starts_with("mat_gantry_"))
    {
        assert!(
            material.diffuse_texture.is_some(),
            "{} must bind its painted texture",
            material.name
        );
    }
    for part in ["stage_cones", "stage_kilometre_posts", "stage_clock", "stage_tent"] {
        // A part laid in several cells carries the tag of its cell after the name.
        assert!(
            preview_names.iter().any(|name| {
                name.strip_prefix(part).is_some_and(|tag| tag.is_empty() || tag.starts_with('_'))
            }),
            "the stage dressing needs {part}: {preview_names:?}"
        );
    }

    let _ = fs::remove_dir_all(&out);
}

#[test]
fn a_package_with_the_arches_reaches_the_written_scene() {
    let out = temp_out("scenes");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    let mut input = TrackPackageInput::default();
    input.outline_points = summary
        .preview
        .road_points
        .iter()
        .map(|point| [point[0], point[2]])
        .collect();
    // The real chunk scenes of the build, moved in without cloning them out of the summary.
    let mut chunks = Vec::new();
    for file in &summary.kn5_files {
        chunks.push(terracorsa_ac_formats::Kn5ChunkInput::new(
            file.clone(),
            terracorsa_ac_formats::Kn5Scene::with_default_assets().expect("assets"),
        ));
    }
    input.kn5_chunks = chunks;

    let exporter = AssettoCorsaExporter::new();
    let exported = terracorsa_ac_formats::SimExporter::export(&exporter, &input, &out)
        .expect("export");
    assert!(exported
        .files_written
        .iter()
        .any(|path| path.ends_with("ui/preview.png")));
    let (width, height, _) = decode_png(&fs::read(out.join("ui/preview.png")).expect("card"));
    assert_eq!(
        (width, height),
        (
            terracorsa_ac_formats::configs::CARD_PREVIEW_WIDTH,
            terracorsa_ac_formats::configs::CARD_PREVIEW_HEIGHT
        ),
        "the card keeps the canvas Content Manager superposes the outline on"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn the_card_is_drawn_over_the_aerial_photo_when_the_build_has_one() {
    let out = temp_out("photo");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    let mut input = TrackPackageInput::default();
    input.outline_points = summary
        .preview
        .road_points
        .iter()
        .map(|point| [point[0], point[2]])
        .collect();
    input.kn5_chunks = summary
        .kn5_files
        .iter()
        .map(|file| {
            terracorsa_ac_formats::Kn5ChunkInput::new(
                file.clone(),
                terracorsa_ac_formats::Kn5Scene::with_default_materials(),
            )
        })
        .collect();

    // One ochre tile of the corridor, covering the whole route: the same image that would reach
    // the terrain is what the card is drawn on.
    let tile_side = 2_000.0_f32;
    let photo = solid_png(64, 64, [168, 128, 72]);
    input.terrain_tile_size_m = tile_side;
    input.terrain_tiles = vec![TerrainTileTexture {
        cell_x: 0,
        cell_z: 0,
        slot: terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
        material: terracorsa_ac_formats::terrain_tile_material_name(
            0,
            0,
            terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
        ),
        texture_name: "terrain_r0c0.png".to_string(),
        tile_size_m: tile_side,
        bytes: photo.clone(),
        plain: true,
        synthetic: false,
    }];
    input.preview_photo = terracorsa_ac_formats::corridor_photo_mosaic(
        &input.terrain_tiles,
        tile_side,
    );
    assert!(
        input.preview_photo.is_some(),
        "the tile has to compose into a photo of the stage"
    );

    let exporter = AssettoCorsaExporter::new();
    let exported = terracorsa_ac_formats::SimExporter::export(&exporter, &input, &out)
        .expect("export");
    assert!(exported
        .files_written
        .iter()
        .any(|path| path.ends_with("ui/preview.png")));
    let (width, height, rgba) = decode_png(&fs::read(out.join("ui/preview.png")).expect("card"));
    assert_eq!(
        (width, height),
        (
            terracorsa_ac_formats::configs::CARD_PREVIEW_WIDTH,
            terracorsa_ac_formats::configs::CARD_PREVIEW_HEIGHT
        )
    );
    let ochre = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .any(|pixel| pixel[0] > 100 && pixel[0] > pixel[2].saturating_add(20) && pixel[3] == 255);
    assert!(ochre, "the aerial photo must show behind the route");
    let white = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .any(|pixel| pixel[0] == 246 && pixel[1] == 246 && pixel[2] == 242);
    assert!(white, "the route has to be drawn over the photo");
    let _ = fs::remove_dir_all(&out);
}

fn solid_png(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
    let mut rgba = Vec::with_capacity((width * height * 4) as usize);
    for _ in 0..width * height {
        rgba.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
    }
    let mut buffer = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut buffer, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        writer.write_image_data(&rgba).expect("png pixels");
    }
    buffer
}

fn decode_png(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("png header");
    let mut buffer = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut buffer).expect("png data");
    buffer.truncate(info.buffer_size());
    (info.width, info.height, buffer)
}
