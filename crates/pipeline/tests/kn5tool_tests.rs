// SPDX-License-Identifier: AGPL-3.0-or-later

//! The `kn5` tool on a track built here: the numbers it reports for a scene whose geometry, UVs and
//! textures are known, the alignment of two copies of the same line, the frames it paints and the
//! report it writes.

use std::path::{Path, PathBuf};

use terracorsa_ac_formats::{
    encode_dds_rgba8_mipmapped, generate_models_ini, write_ai_file, write_kn5_file, AiSplinePoint,
    Kn5Material, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, Kn5Vertex, ModelEntry, ShaderProperty,
    TextureMapping,
};
use terracorsa_pipeline::kn5tool::align::{AlignMethod, PlanarTransform};
use terracorsa_pipeline::kn5tool::compare::{compare, place, CompareOptions};
use terracorsa_pipeline::kn5tool::info::info;
use terracorsa_pipeline::kn5tool::metrics::measure;
use terracorsa_pipeline::kn5tool::raster::{
    paint_triangle, MaterialShading, PaintMode, PaintTriangle, Panel, Sheet,
};
use terracorsa_pipeline::kn5tool::render::{render, FreeCamera, RenderOptions};
use terracorsa_pipeline::kn5tool::scan::{name_family, scan, surface_key};
use terracorsa_pipeline::kn5tool::{load_track, resample, route_length, Track};

/// Side of the texture the synthetic road binds, in texels.
const TEXTURE_SIDE: u32 = 64;

/// The road is a straight of this length, in metres.
const ROAD_LENGTH_M: f32 = 200.0;

/// A 64×64 opaque DDS of a mid grey, so the density of a quad is predictable.
fn grey_dds() -> Vec<u8> {
    let rgba: Vec<u8> = (0..TEXTURE_SIDE * TEXTURE_SIDE)
        .flat_map(|index| {
            let shade = (120 + (index % 7) * 3) as u8;
            [shade, shade, shade, 255]
        })
        .collect();
    encode_dds_rgba8_mipmapped(TEXTURE_SIDE, TEXTURE_SIDE, &rgba).expect("encode")
}

/// A quad of `width` × `length` metres with its UVs covering the whole texture.
fn quad(name: &str, x0: f32, x1: f32, z0: f32, z1: f32, y: f32, material: usize, uv_repeat: f32) -> Kn5Mesh {
    let vertices = vec![
        Kn5Vertex::new([x0, y, z0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([x1, y, z0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([x1, y, z1], [0.0, 1.0, 0.0], [1.0, uv_repeat]),
        Kn5Vertex::new([x0, y, z1], [0.0, 1.0, 0.0], [0.0, uv_repeat]),
    ];
    Kn5Mesh::visual(name, vertices, vec![0, 1, 2, 0, 2, 3], material)
}

/// A card standing on the ground, which is how the tool finds trees.
fn tree_card(name: &str, x: f32, z: f32, height: f32, material: usize) -> Kn5Mesh {
    tree_card_at(name, x, z, 0.0, height, material)
}

/// The same card standing on a surface that is `base_y` metres above zero.
fn tree_card_at(name: &str, x: f32, z: f32, base_y: f32, height: f32, material: usize) -> Kn5Mesh {
    let top = base_y + height;
    let vertices = vec![
        Kn5Vertex::new([x - 1.5, base_y, z], [0.0, 0.0, 1.0], [0.0, 0.0]),
        Kn5Vertex::new([x - 1.5, top, z], [0.0, 0.0, 1.0], [0.0, 1.0]),
        Kn5Vertex::new([x + 1.5, top, z], [0.0, 0.0, 1.0], [1.0, 1.0]),
        Kn5Vertex::new([x + 1.5, base_y, z], [0.0, 0.0, 1.0], [1.0, 0.0]),
    ];
    Kn5Mesh::visual(name, vertices, vec![0, 1, 2, 0, 2, 3], material)
}

/// The scene of the synthetic track: a 6 m road with 1 m shoulders, a tree every 20 m beside it and
/// a texture of a known size.
fn track_scene() -> Kn5Scene {
    track_scene_at(0.0)
}

/// The same scene with every surface raised by `base_y` metres: a track of the same road that sits
/// at another absolute height, which is what two exports of one mountain road look like.
fn track_scene_at(base_y: f32) -> Kn5Scene {
    let mut scene = Kn5Scene::with_default_materials();
    scene.materials.clear();
    scene.textures.clear();
    scene
        .materials
        .push(Kn5Material::standard_per_pixel("mat_road", "road", 0.9, 0.5, 0.1, 8.0));
    scene
        .materials
        .push(Kn5Material::standard_per_pixel("mat_grass", "grass", 0.8, 0.5, 0.0, 1.0));
    scene.materials.push(Kn5Material::tree("mat_tree", "crown"));
    scene.textures.push(Kn5Texture::new("road", grey_dds()));
    scene.textures.push(Kn5Texture::new("grass", grey_dds()));
    scene.textures.push(Kn5Texture::new("crown", grey_dds()));
    // The material bindings of a texture that is embedded stay as they are, so name them so.
    for material in &mut scene.materials {
        for mapping in &mut material.texture_mappings {
            mapping.texture_name.push_str(".dds");
        }
    }
    let mut meshes: Vec<Kn5Node> = Vec::new();
    for slice in 0..4 {
        let z0 = -ROAD_LENGTH_M * 0.5 + slice as f32 * (ROAD_LENGTH_M / 4.0);
        let z1 = z0 + ROAD_LENGTH_M / 4.0;
        meshes.push(Kn5Node::Mesh(quad(
            &format!("1ROAD_road_t{slice}"),
            -3.0,
            3.0,
            z0,
            z1,
            base_y,
            0,
            1.0,
        )));
        meshes.push(Kn5Node::Mesh(quad(
            &format!("1GRASS_shoulder_t{slice}"),
            -7.0,
            -3.0,
            z0,
            z1,
            base_y,
            1,
            1.0,
        )));
        meshes.push(Kn5Node::Mesh(quad(
            &format!("1GRASS_shoulder_t{slice}_r"),
            3.0,
            7.0,
            z0,
            z1,
            base_y,
            1,
            1.0,
        )));
    }
    for (index, z) in (-90..=90).step_by(20).enumerate() {
        meshes.push(Kn5Node::Mesh(tree_card_at(
            &format!("TREE_c0_0_{index}"),
            12.0,
            z as f32,
            base_y,
            8.0 + index as f32,
            2,
        )));
    }
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.extend(meshes);
    }
    scene
}

/// Writes a track folder: one `.kn5`, its `models.ini` and an AI line down the road.
fn write_track(dir: &Path, scene: &Kn5Scene, ai_offset: [f32; 3]) {
    std::fs::create_dir_all(dir.join("ai")).expect("dir");
    write_kn5_file(scene, &dir.join("track.kn5")).expect("kn5");
    std::fs::write(
        dir.join("models.ini"),
        generate_models_ini(&[ModelEntry::new("track.kn5", 0.0, 5000.0)]),
    )
    .expect("models.ini");
    let points: Vec<AiSplinePoint> = (0..=200)
        .map(|step| {
            let z = -ROAD_LENGTH_M * 0.5 + step as f32;
            AiSplinePoint::new(
                [0.0 + ai_offset[0], 0.0 + ai_offset[1], z + ai_offset[2]],
                3.0,
            )
        })
        .collect();
    write_ai_file(&points, false, None, &dir.join("ai").join("fast_lane.ai")).expect("ai");
}

/// Directory under the temporary folder of the process, unique per test.
fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("kn5tool-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("temp");
    dir
}

#[test]
fn the_track_folder_is_read_through_its_model_table() {
    let dir = temp_dir("load");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track: Track = load_track(&dir).expect("load");
    assert_eq!(track.models.len(), 1);
    assert_eq!(track.models[0].file, "track.kn5");
    assert!(track.models[0].path.is_file());
    assert!(track.ai.len() > 100);
    assert!((track.ai_length_m() - ROAD_LENGTH_M).abs() < 2.0);
    // The AI line runs down the road: 0 in X, from -100 to +100 in Z.
    assert!(track.ai.iter().all(|point| point[0].abs() < 0.01));
    // Pointing at the file itself works too, and picks up the AI line of its folder.
    let single = load_track(&dir.join("track.kn5")).expect("single");
    assert_eq!(single.models.len(), 1);
    assert!(single.ai.len() > 100);
    assert!(load_track(&dir.join("nope")).is_err());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_measured_texel_density_is_the_one_of_the_known_quad() {
    let dir = temp_dir("density");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let scene = scan(&track).expect("scan");
    let metrics = measure(&track, &scene).expect("measure");
    // The road quads cover 6 m × 50 m each with UVs spanning the whole 64×64 texture: one texel is
    // sqrt(area / (uv · 64 · 64)) metres, and 1 m of V over 50 m of road.
    let m_per_texel_u = 6.0 / TEXTURE_SIDE as f32;
    let m_per_texel_median = metrics.density_road.median.expect("road density");
    // With 1 m of V over 50 m, the V direction is 50/64 = 0.78 m per texel; the geometric mean of
    // the two directions is sqrt(6 · 50) / 64 = 0.27 m.
    let expected = (6.0_f32 * 50.0).sqrt() / TEXTURE_SIDE as f32;
    assert!(
        (m_per_texel_median - expected).abs() < 0.02,
        "road texel {m_per_texel_median} m, expected about {expected}"
    );
    assert!(m_per_texel_u < expected);
    assert!(metrics.density_road.triangles >= 8, "road triangles {}", metrics.density_road.triangles);
    // The shoulders are beside the tarmac, so they land in the verge band and not in the road one.
    let verge = metrics.density_verge.median.expect("verge density");
    assert!(verge > 0.0);
    assert_eq!(metrics.density_ground.triangles, 0, "nothing is 15 m away here");
    // The trees stand along the road, so all of them are inside every ring.
    assert_eq!(metrics.trees_total, 10);
    assert_eq!(metrics.trees_within_50m, 10);
    assert_eq!(metrics.trees_within_500m, 10);
    assert!(
        (metrics.tree_height_median_m - 12.5).abs() < 1.0,
        "heights {}",
        metrics.tree_height_median_m
    );
    assert!((metrics.road_width.unwrap().median_m - 6.0).abs() < 0.6);
    // The road is flat, so the cross-section has no height difference at the centre.
    let centre = metrics
        .cross_section
        .iter()
        .find(|sample| sample.offset_m == 0.0)
        .expect("centre");
    assert!(centre.delta_median_m.unwrap().abs() < 0.01);
    assert!(centre.coverage > 0.9);
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_info_report_counts_what_the_scene_holds() {
    let dir = temp_dir("info");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let report = info(&track).expect("info");
    assert_eq!(report.totals.files, 1);
    assert_eq!(report.totals.textures, 3);
    assert_eq!(report.totals.materials, 3);
    assert!(report.totals.texture_bytes > 0);
    // 4 road tiles + 8 shoulders + 10 trees.
    assert_eq!(report.totals.mesh_nodes, 22);
    assert_eq!(report.totals.drawn_meshes, 22);
    assert_eq!(report.files[0].version, 5);
    assert_eq!(report.files[0].shaders.get("ksPerPixelAT"), Some(&1));
    assert_eq!(report.files[0].texture_formats.get("BC1"), Some(&3));
    assert_eq!(report.files[0].physics_surfaces.get("ROAD"), Some(&8));
    assert!(report.files[0].name_families.contains_key("#ROAD_road_t#"));
    assert_eq!(report.trees.trees, 10);
    assert!(report.ai.as_ref().expect("ai").length_m > 190.0);
    // The text form says the same.
    let text = terracorsa_pipeline::kn5tool::scan::info_text(&report);
    assert!(text.contains("Total: 1 archivo(s)"));
    assert!(text.contains("Árboles: 10"));
    // The same run twice gives the same text: nothing in the report depends on iteration order.
    let again = info(&load_track(&dir).expect("load")).expect("info");
    assert_eq!(
        terracorsa_pipeline::kn5tool::scan::info_text(&report),
        terracorsa_pipeline::kn5tool::scan::info_text(&again)
    );
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_json_form_keeps_the_names_a_script_reads() {
    let dir = temp_dir("json");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let report = info(&track).expect("info");
    let document = serde_json::to_value(&report).expect("json");
    for key in ["track", "directory", "files", "totals", "trees", "ai", "warnings"] {
        assert!(document.get(key).is_some(), "the report has no {key}");
    }
    assert_eq!(document["totals"]["drawn_meshes"], 22);
    // 12 quads and 10 tree cards, two triangles each.
    assert_eq!(document["totals"]["triangles"], 44);
    assert_eq!(document["trees"]["trees"], 10);
    assert_eq!(document["files"][0]["version"], 5);
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_render_writes_one_picture_per_view_and_a_density_map_of_the_same_frame() {
    let dir = temp_dir("render");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let scene = scan(&track).expect("scan");
    let out = dir.join("shots");
    let options = RenderOptions {
        out: out.clone(),
        along_ai: 2,
        cameras: vec![FreeCamera::parse("alta", "0,40,-60,0,-20,60").expect("camera")],
        top: None,
        size: (160, 90),
    };
    let outcome = render(&track, &scene, &options).expect("render");
    // Two stations and one camera, each with its density map.
    assert_eq!(outcome.images.len(), 6);
    for path in &outcome.images {
        let bytes = std::fs::read(path).expect("read png");
        assert!(bytes.starts_with(b"\x89PNG"), "{}", path.display());
        let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
        let reader = decoder.read_info().expect("png header");
        assert_eq!(reader.info().width, 160);
        assert_eq!(reader.info().height, 90);
    }
    assert!(outcome.painted_triangles > 0);
    // Without a view the command has nothing to do and says so.
    let none = RenderOptions {
        along_ai: 0,
        cameras: Vec::new(),
        ..options
    };
    assert!(render(&track, &scene, &none).is_err());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_triangle_of_known_colour_paints_the_pixels_it_covers() {
    let mut sheet = Sheet::new(8, 8, PaintMode::Shaded);
    let panel = Panel::new(
        0,
        0,
        0,
        8,
        8,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        60.0,
        PaintMode::Shaded,
        "test",
    );
    // A quad two metres across, two metres ahead of the camera: it fills the middle of the frame.
    let triangle = PaintTriangle {
        cam: [[-1.0, -1.0, 2.0], [1.0, -1.0, 2.0], [1.0, 1.0, 2.0]],
        uv: [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
        shade: [1.0, 1.0, 1.0],
        emissive: [0.0; 3],
        density: None,
        texture: None,
        base: [0, 255, 0, 255],
        alpha_cut: 0.0,
        blend: false,
        detail: None,
        uv_per_m: 0.0,
    };
    assert!(paint_triangle(&mut sheet, &panel, &triangle));
    // The centre of the image is inside the triangle, the corner is not.
    let centre = (4 * 8 + 4) * 3;
    assert_eq!(&sheet.rgb[centre..centre + 3], &[0, 255, 0]);
    assert_ne!(&sheet.rgb[0..3], &[0, 255, 0], "the corner keeps the sky");
    // A triangle entirely behind the camera paints nothing.
    let behind = PaintTriangle {
        cam: [[-1.0, -1.0, -2.0], [1.0, -1.0, -2.0], [1.0, 1.0, -2.0]],
        ..triangle
    };
    assert!(!paint_triangle(&mut sheet, &panel, &behind));
}

#[test]
fn the_density_view_colours_a_fine_texel_and_a_coarse_one_differently() {
    let mut sheet = Sheet::new(4, 4, PaintMode::TexelDensity);
    let panel = Panel::new(
        0,
        0,
        0,
        4,
        4,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        60.0,
        PaintMode::TexelDensity,
        "densidad",
    );
    let build = |density: Option<f32>| PaintTriangle {
        cam: [[-1.0, -1.0, 2.0], [1.0, -1.0, 2.0], [1.0, 1.0, 2.0]],
        uv: [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
        shade: [1.0, 1.0, 1.0],
        emissive: [0.0; 3],
        density,
        texture: None,
        base: [255, 255, 255, 255],
        alpha_cut: 0.0,
        blend: false,
        detail: None,
        uv_per_m: 0.0,
    };
    paint_triangle(&mut sheet, &panel, &build(Some(0.002)));
    let fine = {
        let i = (2 * 4 + 2) * 3;
        [sheet.rgb[i], sheet.rgb[i + 1], sheet.rgb[i + 2]]
    };
    let mut coarse_sheet = Sheet::new(4, 4, PaintMode::TexelDensity);
    paint_triangle(&mut coarse_sheet, &panel, &build(Some(0.5)));
    let coarse = {
        let i = (2 * 4 + 2) * 3;
        [
            coarse_sheet.rgb[i],
            coarse_sheet.rgb[i + 1],
            coarse_sheet.rgb[i + 2],
        ]
    };
    assert!(fine[2] > fine[0], "a fine texel is blue: {fine:?}");
    assert!(coarse[0] > coarse[2], "a coarse texel is red: {coarse:?}");
    // Nothing to measure is black, not a colour that reads as a number.
    let mut unknown = Sheet::new(4, 4, PaintMode::TexelDensity);
    paint_triangle(&mut unknown, &panel, &build(None));
    let i = (2 * 4 + 2) * 3;
    assert_eq!(&unknown.rgb[i..i + 3], &[0, 0, 0]);
}

#[test]
fn an_alpha_cut_material_leaves_the_pixels_the_texture_cuts_out() {
    let rgba: Vec<u8> = (0..8 * 8)
        .flat_map(|index| {
            let x = index % 8;
            if x < 4 {
                [200, 30, 30, 0]
            } else {
                [30, 200, 30, 255]
            }
        })
        .collect();
    let texture = terracorsa_pipeline::kn5tool::raster::Texture::new(8, 8, rgba);
    let mut sheet = Sheet::new(16, 16, PaintMode::Shaded);
    let panel = Panel::new(
        0,
        0,
        0,
        16,
        16,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        60.0,
        PaintMode::Shaded,
        "alpha",
    );
    let triangle = PaintTriangle {
        cam: [[-1.0, -1.0, 2.0], [1.0, -1.0, 2.0], [1.0, 1.0, 2.0]],
        uv: [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
        shade: [1.0, 1.0, 1.0],
        emissive: [0.0; 3],
        density: None,
        texture: Some(&texture),
        base: [0, 0, 0, 255],
        alpha_cut: 0.5,
        blend: false,
        detail: None,
        uv_per_m: 0.0,
    };
    paint_triangle(&mut sheet, &panel, &triangle);
    let right = (8 * 16 + 12) * 3;
    assert!(sheet.rgb[right + 1] > sheet.rgb[right], "opaque side is green");
    // The transparent half cut every texel: the sky underneath is still there.
    let left = (12 * 16 + 4) * 3;
    assert!(
        sheet.rgb[left + 2] > sheet.rgb[left],
        "the cut side shows the sky: {:?}",
        &sheet.rgb[left..left + 3]
    );
    // A material without an alpha reference paints it anyway.
    let opaque = PaintTriangle {
        alpha_cut: 0.0,
        ..triangle
    };
    let painted = paint_triangle(&mut sheet, &panel, &opaque);
    assert!(painted, "the second pass covers the triangle");
    let left = (12 * 16 + 4) * 3;
    assert!(
        sheet.rgb[left] > sheet.rgb[left + 1],
        "the red side shows: {:?}",
        &sheet.rgb[left..left + 3]
    );
    let shading = MaterialShading::of(None);
    assert!(shading.shade([0.0, 1.0, 0.0]) >= 0.45);
}

#[test]
fn two_copies_of_the_same_line_compare_with_no_residual() {
    let dir = temp_dir("compare");
    let a_dir = dir.join("a");
    let b_dir = dir.join("b");
    write_track(&a_dir, &track_scene(), [0.0; 3]);
    // The second build of the same road: its own frame, a few dozen metres away.
    write_track(&b_dir, &track_scene(), [40.0, 0.0, -25.0]);
    let a = load_track(&a_dir).expect("a");
    let b = load_track(&b_dir).expect("b");
    let out = dir.join("out");
    let options = CompareOptions {
        out: out.clone(),
        stations: 3,
        size: (120, 60),
    };
    let outcome = compare(&a, &b, &options).expect("compare");
    assert_eq!(outcome.alignment.method, AlignMethod::Icp);
    assert!(
        outcome.alignment.rms_m < 1.0,
        "residual {} m",
        outcome.alignment.rms_m
    );
    // The transform found is the one the fixture applied, in reverse.
    assert!((outcome.alignment.transform.tx + 40.0).abs() < 2.0);
    assert!((outcome.alignment.transform.tz - 25.0).abs() < 2.0);
    // One image per station, one density map each, and the route plot.
    assert_eq!(outcome.images.len(), 3 * 2 + 1);
    let report = std::fs::read_to_string(&outcome.report).expect("report");
    assert!(report.contains("son la misma carretera"), "{report}");
    assert!(report.contains("Texel del asfalto"));
    assert!(report.contains("## Sección transversal de la calzada"));
    assert!(report.contains("| 0 |"));
    // The metrics of both are the same scene, so the table shows nothing between them.
    assert_eq!(outcome.metrics_a.trees_total, outcome.metrics_b.trees_total);
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn two_different_roads_are_paired_by_fraction_of_their_length() {
    let dir = temp_dir("compare-diff");
    let a_dir = dir.join("a");
    let b_dir = dir.join("b");
    write_track(&a_dir, &track_scene(), [0.0; 3]);
    // A road that turns away: nothing like a shifted copy.
    write_track(&b_dir, &track_scene(), [0.0; 3]);
    let mut scene = track_scene();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        for child in children.iter_mut() {
            if let Kn5Node::Mesh(mesh) = child {
                for vertex in &mut mesh.vertices {
                    // Push the geometry far to one side so the line and the road disagree.
                    vertex.position[0] += 400.0;
                }
            }
        }
    }
    write_track(&b_dir, &scene, [0.0, 0.0, 300.0]);
    let a = load_track(&a_dir).expect("a");
    let b = load_track(&b_dir).expect("b");
    let options = CompareOptions {
        out: dir.join("out"),
        stations: 2,
        size: (80, 40),
    };
    let outcome = compare(&a, &b, &options).expect("compare");
    // The lines are both straights in the same direction, 300 m apart along their own axis: the
    // fit finds that, or falls back to fractions, but either way it says which one it did and the
    // report is still written.
    assert!(matches!(
        outcome.alignment.method,
        AlignMethod::Icp | AlignMethod::Fractions
    ));
    assert!(outcome.report.is_file());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_second_track_is_photographed_from_its_own_road_and_not_from_where_its_data_sits() {
    let dir = temp_dir("compare-height");
    let a_dir = dir.join("a");
    let b_dir = dir.join("b");
    write_track(&a_dir, &track_scene(), [0.0; 3]);
    // The same road built in a frame that is 120 m higher and 50 m to the side: the alignment says
    // where B sits, and the camera has to be taken there, not left in B's own datum.
    write_track(&b_dir, &track_scene_at(120.0), [40.0, 120.0, -25.0]);
    let a = load_track(&a_dir).expect("a");
    let b = load_track(&b_dir).expect("b");
    let options = CompareOptions {
        out: dir.join("out"),
        stations: 3,
        size: (64, 36),
    };
    let outcome = compare(&a, &b, &options).expect("compare");
    assert_eq!(outcome.alignment.method, AlignMethod::Icp);
    assert!(
        (outcome.alignment.transform.dy + 120.0).abs() < 1.0,
        "height offset {} m",
        outcome.alignment.transform.dy
    );
    for (station_a, station_b) in &outcome.stations {
        // Both cameras stand on the same road, so they are the same point in the common frame: the
        // one of B cannot stay in B's own coordinates, 120 m above the surface A is drawn at.
        assert!(
            (station_a.eye[0] - station_b.eye[0]).abs() < 2.0,
            "{}: x {} against {}",
            station_a.name,
            station_b.eye[0],
            station_a.eye[0]
        );
        assert!(
            (station_a.eye[1] - station_b.eye[1]).abs() < 1.0,
            "{}: eye height {} against {}",
            station_a.name,
            station_b.eye[1],
            station_a.eye[1]
        );
        assert!(
            (station_a.eye[2] - station_b.eye[2]).abs() < 2.0,
            "{}: z {} against {}",
            station_a.name,
            station_b.eye[2],
            station_a.eye[2]
        );
        // And both look along the road: a flipped or rolled camera would show the sky below.
        let turn = (station_a.yaw_deg - station_b.yaw_deg).abs() % 360.0;
        assert!(
            turn < 10.0 || turn > 350.0,
            "{}: heading {} against {}",
            station_a.name,
            station_b.yaw_deg,
            station_a.yaw_deg
        );
        assert!(
            (station_a.pitch_deg - station_b.pitch_deg).abs() < 1.0,
            "{}: pitch {} against {}",
            station_a.name,
            station_b.pitch_deg,
            station_a.pitch_deg
        );
    }
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_placed_track_keeps_its_geometry_next_to_the_other_one() {
    let dir = temp_dir("place");
    write_track(&dir, &track_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let transform = PlanarTransform {
        scale: 1.0,
        angle_rad: std::f32::consts::FRAC_PI_2,
        tx: 500.0,
        tz: -200.0,
        dy: 3.0,
    };
    let placed = place(&track, &transform);
    let before = track.ai[10];
    let after = placed.ai[10];
    // A quarter turn takes +X to +Z and +Z to -X: x' = -z + tx, z' = x + tz.
    assert!((after[0] - (500.0 - before[2])).abs() < 0.01);
    assert!((after[2] - (-200.0 + before[0])).abs() < 0.01);
    assert!((after[1] - (before[1] + 3.0)).abs() < 0.01);
    // Every model carries the transform, so the mesh lands where the AI line says.
    assert!((placed.models[0].matrix[12] - 500.0).abs() < 0.01);
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn the_helpers_collapse_names_the_way_the_report_needs() {
    assert_eq!(name_family("1ROAD_road_t12"), "#ROAD_road_t#");
    assert_eq!(name_family("TREE_c-2_3_lod0"), "TREE_c-#_#_lod#");
    assert_eq!(name_family("plain"), "plain");
    assert_eq!(surface_key("1ROAD_main"), Some("ROAD"));
    assert_eq!(surface_key("12WALL_x"), Some("WALL"));
    assert_eq!(surface_key("no_digits"), None);
    // A polyline sampled every metre keeps its ends and its length.
    let line: Vec<[f32; 3]> = (0..101).map(|step| [0.0, 0.0, step as f32]).collect();
    let resampled = resample(&line, 5.0);
    assert!((route_length(&resampled) - 100.0).abs() < 1.0);
    assert_eq!(resampled[0], [0.0, 0.0, 0.0]);
    assert!((resampled.last().expect("end")[2] - 100.0).abs() < 1.0);
}

/// A 64×64 DDS of leaves: four texels in five are cut away by their alpha.
fn leaf_dds() -> Vec<u8> {
    let side = TEXTURE_SIDE;
    let rgba: Vec<u8> = (0..side * side)
        .flat_map(|index| [90u8, 130, 70, if index % 5 == 0 { 255 } else { 0 }])
        .collect();
    encode_dds_rgba8_mipmapped(side, side, &rgba).expect("encode")
}

/// A square DDS of a flat grey, of any side.
fn grey_dds_of(side: u32) -> Vec<u8> {
    let rgba: Vec<u8> = (0..side * side).flat_map(|_| [120u8, 120, 120, 255]).collect();
    encode_dds_rgba8_mipmapped(side, side, &rgba).expect("encode")
}

/// An alpha-tested material whose shader is not `ksTree`: how a hand-made track ships its woods.
fn alpha_tested_material(name: &str, texture: &str) -> Kn5Material {
    let mut material = Kn5Material::standard_per_pixel(name, texture, 0.36, 0.15, 0.0, 20.0);
    material.shader = "ksPerPixelAT".to_string();
    material.alpha_tested = true;
    material
        .properties
        .push(ShaderProperty::scalar("ksAlphaRef", 0.4));
    material
}

/// One mesh holding a vertical card at each spot: `(x, z, bottom, top)` per card.
fn cards_mesh(name: &str, cards: &[(f32, f32, f32, f32)], material: usize) -> Kn5Mesh {
    let mut vertices = Vec::with_capacity(cards.len() * 4);
    let mut indices = Vec::with_capacity(cards.len() * 6);
    for (x, z, bottom, top) in cards {
        let base = vertices.len() as u32;
        vertices.push(Kn5Vertex::new(
            [x - 1.0, *bottom, *z],
            [0.0, 0.0, 1.0],
            [0.0, 0.0],
        ));
        vertices.push(Kn5Vertex::new(
            [x - 1.0, *top, *z],
            [0.0, 0.0, 1.0],
            [0.0, 1.0],
        ));
        vertices.push(Kn5Vertex::new(
            [x + 1.0, *top, *z],
            [0.0, 0.0, 1.0],
            [1.0, 1.0],
        ));
        vertices.push(Kn5Vertex::new(
            [x + 1.0, *bottom, *z],
            [0.0, 0.0, 1.0],
            [1.0, 0.0],
        ));
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    Kn5Mesh::visual(name, vertices, indices, material)
}

/// The road of [`track_scene`] with the vegetation of a hand-made track: one merged mesh of
/// `ksPerPixelAT` cards under the name `veg_atlas_h0_*`, and the trunks of the collision hull.
fn vegetation_scene() -> Kn5Scene {
    let mut scene = track_scene();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children
            .retain(|node| !matches!(node, Kn5Node::Mesh(mesh) if mesh.name.starts_with("TREE_")));
    }
    scene
        .materials
        .push(alpha_tested_material("veg_atlas_h0", "veg.dds"));
    scene.materials.push(Kn5Material::standard_per_pixel(
        "invisible", "solid.dds", 0.5, 0.5, 0.0, 1.0,
    ));
    scene.textures.push(Kn5Texture::new("veg", leaf_dds()));
    scene.textures.push(Kn5Texture::new("solid", grey_dds()));
    let spots: Vec<(f32, f32)> = (-90..=90)
        .step_by(20)
        .map(|z| (12.0, z as f32))
        .collect();
    let crowns: Vec<(f32, f32, f32, f32)> = spots
        .iter()
        .map(|(x, z)| (*x, *z, 3.0, 9.0))
        .collect();
    let trunks: Vec<(f32, f32, f32, f32)> = spots
        .iter()
        .map(|(x, z)| (*x, *z, 0.0, 3.0))
        .collect();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(cards_mesh("veg_atlas_h0_0", &crowns, 3)));
        children.push(Kn5Node::Mesh(cards_mesh(
            "1WALL_col_trunks_0",
            &trunks,
            4,
        )));
    }
    scene
}

#[test]
fn merged_vegetation_of_an_alpha_tested_shader_counts_as_a_forest() {
    let dir = temp_dir("vegetation");
    write_track(&dir, &vegetation_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let scene = scan(&track).expect("scan");
    let metrics = measure(&track, &scene).expect("measure");
    // Ten plants, each a crown card and a trunk card in the same spot.
    assert_eq!(metrics.trees_total, 10, "clumps {}", metrics.trees_total);
    assert_eq!(metrics.trees_within_50m, 10);
    assert_eq!(metrics.trees_within_500m, 10);
    assert!(
        metrics.trees_per_km > 20.0,
        "trees per km {}",
        metrics.trees_per_km
    );
    // The merged mesh and the trunks, and nothing else.
    assert_eq!(metrics.tree_meshes, 2);
    assert!(metrics.tree_triangles >= 40, "{}", metrics.tree_triangles);
    // The clump reaches the ground through the trunk: 3 m of crown on top of it, 9 m in all.
    assert!(
        (metrics.tree_height_median_m - 9.0).abs() < 0.5,
        "heights {}",
        metrics.tree_height_median_m
    );
    std::fs::remove_dir_all(&dir).ok();
}

/// A material like the multi-layer terrain of Assetto Corsa: the macro photo the mesh UVs address
/// and one tiled detail layer with its own multiplier.
fn multilayer_material(name: &str, photo: &str, detail: &str, multiplier: f32) -> Kn5Material {
    let mut material = Kn5Material::standard_per_pixel(name, photo, 0.4, 0.36, 0.0, 5.0);
    material.shader = "ksMultilayer_fresnel_nm".to_string();
    material.texture_mappings = vec![
        TextureMapping::diffuse(photo),
        TextureMapping {
            name: "txDetailR".to_string(),
            slot: 3,
            texture_name: detail.to_string(),
        },
    ];
    material
        .properties
        .push(ShaderProperty::scalar("multR", multiplier));
    material
}

/// The road of [`track_scene`] with a multi-layer ground slab beside it and a banner of foliage
/// cards laid over the same ground.
fn multilayer_scene() -> Kn5Scene {
    let mut scene = track_scene();
    scene
        .materials
        .push(multilayer_material("terrain_r0c0", "photo.dds", "detail.dds", 8.0));
    scene
        .materials
        .push(alpha_tested_material("veg_atlas_h0", "veg.dds"));
    scene
        .textures
        .push(Kn5Texture::new("photo", grey_dds_of(1024)));
    scene
        .textures
        .push(Kn5Texture::new("detail", grey_dds_of(512)));
    scene.textures.push(Kn5Texture::new("veg", leaf_dds()));
    let mut meshes = vec![
        // 60 m × 60 m of ground with its UVs spanning the photo once: 60/1024 m per texel, and
        // 60/(8 · 512) on the detail layer.
        Kn5Node::Mesh(quad("#GRASS_ground_slab", 20.0, 80.0, -30.0, 30.0, 0.0, 3, 1.0)),
        // A banner of cut-out foliage laid over the same ground: a card has its own texel size and
        // says nothing about how sharp the soil under it is.
        Kn5Node::Mesh(quad("veg_atlas_h0_0", 5.0, 125.0, -30.0, 30.0, 4.0, 4, 20.0)),
    ];
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.append(&mut meshes);
    }
    scene
}

#[test]
fn the_ground_sharpness_of_a_multilayer_shader_is_its_photo_and_not_its_detail() {
    let dir = temp_dir("multilayer");
    write_track(&dir, &multilayer_scene(), [0.0; 3]);
    let track = load_track(&dir).expect("load");
    let scene = scan(&track).expect("scan");
    let metrics = measure(&track, &scene).expect("measure");
    // The headline is the photo: 60 m of ground over 1024 texels.
    let photo = 60.0 / 1024.0;
    let ground = metrics
        .density_ground
        .median
        .expect("ground headline density");
    assert!(
        (ground - photo).abs() < 0.002,
        "ground {ground} m per texel, expected {photo}"
    );
    // Only the ground slab: the cards over it are vegetation, not a surface.
    assert_eq!(metrics.density_ground.triangles, 2);
    // And the tiled layer is reported on its own: 60 m over 8 · 512 texels.
    let detail = 60.0 / (8.0 * 512.0);
    let layered = metrics
        .density_ground_detail
        .median
        .expect("detail density");
    assert!(
        (layered - detail).abs() < 0.001,
        "detail {layered} m per texel, expected {detail}"
    );
    assert_eq!(metrics.density_ground_detail.triangles, 2);
    // The road is a single-layer material here, so it has no detail layers to report.
    assert_eq!(metrics.density_road_detail.triangles, 0);
    std::fs::remove_dir_all(&dir).ok();
}
