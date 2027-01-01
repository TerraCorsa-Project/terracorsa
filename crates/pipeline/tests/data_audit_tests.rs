// SPDX-License-Identifier: AGPL-3.0-or-later

//! The data audit on a synthetic stage written file by file: the track it accepts without a word,
//! and one broken thing per rule, each of which it has to name.
//!
//! The stage is a straight 300 m strip of carriageway along `+X`, 6 m wide, with a grass apron
//! beneath it, an AI line down the middle, two cameras that tile the route, a map, a card, the
//! timing gates of a point-to-point stage and a Custom Shaders Patch config. Nothing here is
//! exported through the pipeline: the files are the fixture, so a rule can be broken in one line.

use std::path::{Path, PathBuf};

use terracorsa_ac_formats::ai::{write_ai_file, AiSplinePoint};
use terracorsa_ac_formats::exporter::SpawnTransform;
use terracorsa_ac_formats::pit_lane_spline;
use terracorsa_ac_formats::configs::{
    auto_cameras_from_points, generate_cameras_ini, generate_ext_config_ini, generate_lighting_ini,
    generate_map_ini, generate_models_ini, generate_surfaces_ini_for,
    generate_ui_track_json_with_pitboxes, render_map_png, MapProjection, ModelEntry,
    StreetLightInput, TrackCamera,
};
use terracorsa_ac_formats::kn5::{
    write_kn5_file, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4,
};
use terracorsa_ac_formats::exporter::{TrackKind, TrackPackageInput};
use terracorsa_pipeline::data_audit::{
    audit_track_data_with_cache, DataAuditReport,
};

const ROAD_LENGTH_M: f32 = 300.0;
const ROAD_HALF_M: f32 = 3.0;
const GRASS_HALF_M: f32 = 40.0;
/// Depth of the grass apron under the carriageway, in metres.
const GRASS_DROP_M: f32 = 0.4;
/// Where the carriageway of the split fixture changes file, in metres along `+X`.
const ROAD_SPLIT_X: f32 = 150.0;

/// A quad strip along `+X` at height `y`, `half` metres either side of `z`, from `x_from` to
/// `x_to`.
fn strip_mesh_span(
    name: &str,
    x_from: f32,
    x_to: f32,
    y: f32,
    half: f32,
    material_id: usize,
) -> Kn5Node {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let steps = (((x_to - x_from) / 10.0) as u32).max(1);
    for step in 0..=steps {
        let x = x_from + (x_to - x_from) * step as f32 / steps as f32;
        vertices.push(Kn5Vertex::new([x, y, -half], [0.0, 1.0, 0.0], [0.0, 0.0]));
        vertices.push(Kn5Vertex::new([x, y, half], [0.0, 1.0, 0.0], [1.0, 0.0]));
    }
    for step in 0..steps {
        let base = step * 2;
        indices.extend([base, base + 1, base + 3, base, base + 3, base + 2]);
    }
    Kn5Node::Mesh(Kn5Mesh::collision(name, vertices, indices, material_id))
}

/// A quad strip along `+X` at height `y`, `half` metres either side of `z`.
fn strip_mesh(name: &str, y: f32, half: f32, material_id: usize) -> Kn5Node {
    strip_mesh_span(name, 0.0, ROAD_LENGTH_M, y, half, material_id)
}

/// The `AC_*` dummy at `position` whose `+Z` points along `forward`.
fn dummy(name: &str, position: [f32; 3], forward: [f32; 3]) -> Kn5Node {
    Kn5Node::dummy(
        name,
        Transform4x4::from_position_and_forward(position, forward),
        Vec::new(),
    )
}

/// Every dummy of a point-to-point stage, placed on the strip.
fn stage_dummies() -> Vec<Kn5Node> {
    let along_x = [1.0, 0.0, 0.0];
    vec![
        dummy("AC_START_0", [5.0, 0.0, 0.0], along_x),
        dummy("AC_HOTLAP_START_0", [5.0, 0.0, 0.0], along_x),
        dummy("AC_PIT_0", [5.0, 0.0, 2.0], along_x),
        dummy("AC_PIT_1", [11.0, 0.0, 2.0], along_x),
        dummy("AC_AB_START_L", [20.0, 0.0, -ROAD_HALF_M], along_x),
        dummy("AC_AB_START_R", [20.0, 0.0, ROAD_HALF_M], along_x),
        dummy("AC_AB_FINISH_L", [280.0, 0.0, -ROAD_HALF_M], along_x),
        dummy("AC_AB_FINISH_R", [280.0, 0.0, ROAD_HALF_M], along_x),
    ]
}

/// The line the AI follows: one point per metre down the middle of the carriageway.
fn write_ai(dir: &Path, line_offset_z: f32, side_left: f32, side_right: f32) {
    let points: Vec<AiSplinePoint> = (0..=ROAD_LENGTH_M as i32)
        .map(|i| {
            let mut point = AiSplinePoint::new([i as f32, 0.0, line_offset_z], ROAD_HALF_M);
            point.side_left = side_left;
            point.side_right = side_right;
            point.width_left = side_left;
            point.width_right = side_right;
            point.speed = 20.0;
            point
        })
        .collect();
    write_ai_file(&points, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    // The pit lane leaves the boxes the stage writes as `AC_PIT_0` and `AC_PIT_1` and joins the
    // line ahead: the line the audit reads was the one a car can drive out of.
    let pits = vec![
        SpawnTransform::new([5.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
        SpawnTransform::new([11.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
    ];
    let pit_lane = pit_lane_spline(&pits, &points);
    write_ai_file(&pit_lane, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();
}

/// Two cameras tiling the route, 5 m over the road and 10 m beside it.
fn stage_cameras() -> Vec<TrackCamera> {
    let mut cameras = auto_cameras_from_points(&[[0.0, 0.0, 0.0], [ROAD_LENGTH_M, 0.0, 0.0]], 2);
    for (index, camera) in cameras.iter_mut().enumerate() {
        let target_x = 75.0 + index as f32 * 150.0;
        camera.position = [target_x - 40.0, 5.0, 12.0];
        let dx = target_x - camera.position[0];
        let dy = 0.8 - camera.position[1];
        let dz = 0.0 - camera.position[2];
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        camera.forward = [dx / len, dy / len, dz / len];
        camera.up = terracorsa_ac_formats::camera_up(camera.forward);
        camera.in_point = index as f32 / 2.0;
        camera.out_point = (index + 1) as f32 / 2.0;
    }
    cameras
}

/// Writes a whole stage into `dir`, returning the folder.
fn build_stage(dir: &Path) -> PathBuf {
    std::fs::create_dir_all(dir.join("ai")).unwrap();
    std::fs::create_dir_all(dir.join("data")).unwrap();
    std::fs::create_dir_all(dir.join("ui")).unwrap();
    std::fs::create_dir_all(dir.join("extension")).unwrap();

    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(2);
    let mut children = vec![
        strip_mesh("1ROAD_main_0", 0.0, ROAD_HALF_M, 0),
        strip_mesh("1GRASS_tile_0_0", -GRASS_DROP_M, GRASS_HALF_M, 1),
    ];
    children.extend(stage_dummies());
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    };
    write_kn5_file(&scene, &dir.join("track.kn5")).unwrap();
    std::fs::write(
        dir.join("models.ini"),
        generate_models_ini(&[ModelEntry::new("track.kn5", 0.0, 5000.0)]),
    )
    .unwrap();

    write_ai(dir, 0.0, ROAD_HALF_M, ROAD_HALF_M);
    std::fs::write(
        dir.join("data").join("surfaces.ini"),
        generate_surfaces_ini_for(false, &["ROAD".to_string(), "GRASS".to_string()]),
    )
    .unwrap();
    std::fs::write(
        dir.join("data").join("cameras.ini"),
        generate_cameras_ini(&stage_cameras(), "TV1"),
    )
    .unwrap();
    std::fs::write(
        dir.join("data").join("lighting.ini"),
        generate_lighting_ini(36.0, 42.0),
    )
    .unwrap();

    let outline: Vec<[f32; 2]> = vec![[0.0, 0.0], [ROAD_LENGTH_M, 0.0]];
    let projection = MapProjection::from_points(&outline, 512, 32);
    std::fs::write(
        dir.join("data").join("map.ini"),
        generate_map_ini(&projection),
    )
    .unwrap();
    std::fs::write(
        dir.join("map.png"),
        render_map_png(&outline, &projection).unwrap(),
    )
    .unwrap();

    let input = TrackPackageInput {
        name: "Stage".to_string(),
        description: String::new(),
        country: "Spain".to_string(),
        city: "Pueblo".to_string(),
        track_kind: TrackKind::RallyStage,
        length_m: ROAD_LENGTH_M,
        width_m: ROAD_HALF_M * 2.0,
        pitboxes: 2,
        ..TrackPackageInput::default()
    };
    std::fs::write(
        dir.join("ui").join("ui_track.json"),
        generate_ui_track_json_with_pitboxes(&input, 2).unwrap(),
    )
    .unwrap();
    std::fs::write(
        dir.join("extension").join("ext_config.ini"),
        generate_ext_config_ini(40.0, -1.0, &[StreetLightInput::default()]),
    )
    .unwrap();
    dir.to_path_buf()
}

/// A `.kn5` scene holding `children`, drawn with the two materials the fixture uses.
fn slab_scene(children: Vec<Kn5Node>) -> Kn5Scene {
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(2);
    Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    }
}

/// Adds `extra` meshes to the `.kn5` of the stage in `dir`, beside the carriageway and the grass
/// apron it already carries.
fn add_meshes(dir: &Path, extra: Vec<Kn5Node>) {
    let mut children = vec![
        strip_mesh("1ROAD_main_0", 0.0, ROAD_HALF_M, 0),
        strip_mesh("1GRASS_tile_0_0", -GRASS_DROP_M, GRASS_HALF_M, 1),
    ];
    children.extend(extra);
    children.extend(stage_dummies());
    write_kn5_file(&slab_scene(children), &dir.join("track.kn5")).unwrap();
}

/// Splits the carriageway of the stage in `dir` into two files, the way a build that writes one
/// `.kn5` per cell exports it: the road up to [`ROAD_SPLIT_X`] stays in `track.kn5`, the rest goes
/// to `cell_b.kn5`, which `models.ini` loads after it.
fn split_carriageway(dir: &Path) {
    let mut first = vec![
        strip_mesh_span("1ROAD_cell_0", 0.0, ROAD_SPLIT_X, 0.0, ROAD_HALF_M, 0),
        strip_mesh("1GRASS_tile_0_0", -GRASS_DROP_M, GRASS_HALF_M, 1),
    ];
    first.extend(stage_dummies());
    write_kn5_file(&slab_scene(first), &dir.join("track.kn5")).unwrap();
    let second = vec![strip_mesh_span(
        "1ROAD_cell_1",
        ROAD_SPLIT_X,
        ROAD_LENGTH_M,
        0.0,
        ROAD_HALF_M,
        0,
    )];
    write_kn5_file(&slab_scene(second), &dir.join("cell_b.kn5")).unwrap();
    std::fs::write(
        dir.join("models.ini"),
        generate_models_ini(&[
            ModelEntry::new("track.kn5", 0.0, 5000.0),
            ModelEntry::new("cell_b.kn5", 0.0, 5000.0),
        ]),
    )
    .unwrap();
}

/// Runs the audit over a fresh copy of the synthetic stage.
///
/// The cache it reads is the track's own empty `cache` folder, so the checks that need the map see
/// no region at all and the result is the same on every machine.
fn audit_fresh(name: &str) -> (DataAuditReport, PathBuf) {
    let dir = std::env::temp_dir().join(format!("tc_data_audit_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let dir = build_stage(&dir);
    let cache = dir.join("cache");
    let report =
        audit_track_data_with_cache(&dir, Some(&cache)).expect("the synthetic stage is readable");
    (report, dir)
}

/// Runs the audit over the stage in `dir` with the empty cache the fixture carries.
fn audit_fixture(dir: &Path) -> Result<DataAuditReport, String> {
    audit_track_data_with_cache(dir, Some(&dir.join("cache")))
}

fn rules(report: &DataAuditReport) -> Vec<&'static str> {
    report.findings.iter().map(|finding| finding.rule).collect()
}

#[test]
fn the_synthetic_stage_passes_the_whole_check() {
    let (report, dir) = audit_fresh("clean");
    let errors: Vec<String> = report
        .findings
        .iter()
        .filter(|finding| finding.severity == terracorsa_pipeline::data_audit::Severity::Error)
        .map(|finding| format!("{} {}: {}", finding.rule, finding.area, finding.message))
        .collect();
    assert!(
        errors.is_empty(),
        "a stage written from the generator's own helpers has to pass: {errors:#?}"
    );
    assert_eq!(report.summary.kn5_files, 1);
    assert_eq!(report.summary.dummies, 8);
    assert_eq!(report.summary.cameras, 2);
    assert_eq!(report.summary.surfaces_defined, 2);
    assert_eq!(report.summary.ai_points, ROAD_LENGTH_M as usize + 1);
    assert!(report.summary.checks > 50, "{} checks", report.summary.checks);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_surface_named_by_a_mesh_but_not_defined_is_reported() {
    let (_, dir) = audit_fresh("surface_missing");
    // Drop GRASS from the table the meshes name.
    std::fs::write(
        dir.join("data").join("surfaces.ini"),
        generate_surfaces_ini_for(false, &["ROAD".to_string()]),
    )
    .unwrap();
    let report = audit_fixture(&dir).unwrap();
    assert!(
        report.of_rule("surfaces/used-but-undefined").any(|finding| finding
            .message
            .contains("GRASS")),
        "{:#?}",
        rules(&report)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_wall_surface_and_a_bad_csp_family_are_errors() {
    let (_, dir) = audit_fresh("surface_bad");
    let path = dir.join("data").join("surfaces.ini");
    let text = std::fs::read_to_string(&path).unwrap();
    let text = text
        .replace("KEY=GRASS", "KEY=GRASS\n_EXT_SURFACE_TYPE=WATER")
        .replace("IS_VALID_TRACK=0", "IS_VALID_TRACK=1");
    std::fs::write(&path, format!("{text}\n[SURFACE_9]\nKEY=WALL\nFRICTION=0.5\n")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"surfaces/ext-type"), "{rules:?}");
    assert!(rules.contains(&"surfaces/wall-declared"), "{rules:?}");
    assert!(rules.contains(&"surfaces/grass-valid"), "{rules:?}");
    assert!(rules.contains(&"surfaces/missing-key"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn swapped_side_distances_are_told_apart_from_a_line_down_the_middle() {
    let (_, dir) = audit_fresh("side_swap");
    // The line runs 2 m to the right of the centre, so the road reaches 5 m to its left and 1 m to
    // its right; the file claims the opposite hands.
    write_ai(&dir, 2.0, 1.0, 5.0);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/side-swapped").count(),
        1,
        "{:#?}",
        rules(&report)
    );
    // The same file with the hands the right way round is accepted.
    write_ai(&dir, 2.0, 5.0, 1.0);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(report.of_rule("ai/side-swapped").count(), 0, "{:#?}", rules(&report));
    let _ = std::fs::remove_dir_all(&dir);
}

/// A stretch of the line with no road under it is a hole the car falls through, not a detail of the
/// meshing: the audit names it as an error, with where it starts.
#[test]
fn a_stretch_of_the_line_with_no_road_under_it_is_an_error() {
    let (_, dir) = audit_fresh("no_road");
    // The carriageway stops at 200 m and the line runs on to 300: the last hundred metres have the
    // grass apron under them and nothing a wheel may roll on.
    let mut children = vec![
        strip_mesh_span("1ROAD_main_0", 0.0, 200.0, 0.0, ROAD_HALF_M, 0),
        strip_mesh("1GRASS_tile_0_0", -GRASS_DROP_M, GRASS_HALF_M, 1),
    ];
    children.extend(stage_dummies());
    write_kn5_file(&slab_scene(children), &dir.join("track.kn5")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let findings: Vec<&terracorsa_pipeline::data_audit::Finding> =
        report.of_rule("ai/no-road").collect();
    assert_eq!(findings.len(), 1, "{:#?}", rules(&report));
    assert_eq!(
        findings[0].severity,
        terracorsa_pipeline::data_audit::Severity::Error
    );
    let message = &findings[0].message;
    assert!(
        message.contains("200") || message.contains("201"),
        "the finding has to say where the road stops: {message}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// And the stage whose carriageway runs the whole way has nothing to report: the hole is the only
/// thing this rule names, not a seam between two files of the same road.
#[test]
fn a_road_split_in_two_files_is_not_a_hole() {
    let (_, dir) = audit_fresh("split_road");
    split_carriageway(&dir);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/no-road").count(),
        0,
        "{:#?}",
        rules(&report)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// The paving beside the carriageway — a sidewalk, the apron of a building, a town square — is not
/// road the AI may take: the line runs down the middle of the carriageway whatever is paved beside
/// it.
#[test]
fn a_sidewalk_beside_the_line_is_not_road_the_ai_may_use() {
    let (_, dir) = audit_fresh("sidewalk");
    std::fs::write(
        dir.join("data").join("surfaces.ini"),
        generate_surfaces_ini_for(
            false,
            &[
                "ROAD".to_string(),
                "GRASS".to_string(),
                "PAVEMENT".to_string(),
            ],
        ),
    )
    .unwrap();
    // A sidewalk two metres wide along the whole carriageway, on the side the line's right
    // distance points at.
    add_meshes(
        &dir,
        vec![strip_mesh(
            "1PAVEMENT_core_sidewalk_0_0",
            0.0,
            ROAD_HALF_M + 2.0,
            1,
        )],
    );
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/side-under").count(),
        0,
        "a sidewalk is not carriageway the line under-declares: {:#?}",
        rules(&report)
    );
    assert_eq!(report.of_rule("ai/side-vs-road").count(), 0, "{:#?}", rules(&report));
    let _ = std::fs::remove_dir_all(&dir);
}

/// The other way round: the paved carriageway reaches further than the line says, and the AI that
/// keeps to what it declares drives the middle of a road it could use.
#[test]
fn side_distances_that_do_not_reach_the_carriageway_are_reported() {
    let (_, dir) = audit_fresh("side_under");
    // Three metres of asphalt and two more of paved shoulder on each side of it: six metres either
    // side of the middle, which is what the line has to describe.
    add_meshes(
        &dir,
        vec![strip_mesh(
            "1ROAD_core_shoulder_0_0",
            0.0,
            ROAD_HALF_M + 3.0,
            0,
        )],
    );
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/side-under").count(),
        1,
        "the line says three metres over five metres of tarmac: {:#?}",
        rules(&report)
    );
    // The same carriageway described to its edge is accepted.
    write_ai(&dir, 0.0, ROAD_HALF_M + 3.0, ROAD_HALF_M + 3.0);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/side-under").count(),
        0,
        "the sides describe the asphalt: {:#?}",
        rules(&report)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_start_dummy_off_the_road_or_missing_is_reported() {
    let (_, dir) = audit_fresh("dummies");
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(2);
    let children = vec![
        strip_mesh("1ROAD_main_0", 0.0, ROAD_HALF_M, 0),
        dummy("AC_START_0", [5.0, 40.0, 60.0], [1.0, 0.0, 0.0]),
        dummy("AC_PIT_0", [5.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
    ];
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    };
    write_kn5_file(&scene, &dir.join("track.kn5")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"dummies/missing"), "{rules:?}");
    assert!(
        report
            .of_rule("dummies/off-road")
            .any(|finding| finding.area == "AC_START_0"),
        "{rules:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_dummy_that_points_across_the_road_is_reported() {
    let (_, dir) = audit_fresh("facing");
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(2);
    // The start gate turned 90°: the car would be dropped across the carriageway.
    let children = vec![
        strip_mesh("1ROAD_main_0", 0.0, ROAD_HALF_M, 0),
        dummy("AC_START_0", [5.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
        dummy("AC_PIT_0", [5.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
        dummy("AC_HOTLAP_START_0", [5.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
        dummy("AC_AB_START_L", [20.0, 0.0, -ROAD_HALF_M], [0.0, 0.0, 1.0]),
        dummy("AC_AB_START_R", [20.0, 0.0, ROAD_HALF_M], [0.0, 0.0, 1.0]),
        dummy("AC_AB_FINISH_L", [280.0, 0.0, -ROAD_HALF_M], [1.0, 0.0, 0.0]),
        dummy("AC_AB_FINISH_R", [280.0, 0.0, ROAD_HALF_M], [1.0, 0.0, 0.0]),
    ];
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    };
    write_kn5_file(&scene, &dir.join("track.kn5")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let facing: Vec<&str> = report
        .of_rule("dummies/facing")
        .map(|finding| finding.message.as_str())
        .collect();
    assert_eq!(facing.len(), 1, "{:#?}", rules(&report));
    assert!(
        facing[0].contains("AC_AB_START_L") && facing[0].contains("AC_AB_START_R"),
        "{}",
        facing[0]
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_camera_inside_the_terrain_and_a_skewed_basis_are_reported() {
    let (_, dir) = audit_fresh("cameras");
    let mut cameras = stage_cameras();
    // Below the grass apron, and looking along a forward its own world up is not square to.
    cameras[0].position[1] = -GRASS_DROP_M - 1.0;
    cameras[1].up = [0.0, 1.0, 0.0];
    std::fs::write(
        dir.join("data").join("cameras.ini"),
        generate_cameras_ini(&cameras, "TV1"),
    )
    .unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"cameras/inside-ground"), "{rules:?}");
    assert!(rules.contains(&"cameras/up"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_camera_set_with_a_hole_in_it_is_reported() {
    let (_, dir) = audit_fresh("camera_gap");
    let mut cameras = stage_cameras();
    cameras[1].in_point = 0.7;
    std::fs::write(
        dir.join("data").join("cameras.ini"),
        generate_cameras_ini(&cameras, "TV1"),
    )
    .unwrap();
    let report = audit_fixture(&dir).unwrap();
    let gaps = report.of_rule("cameras/gap").count();
    assert_eq!(gaps, 1, "{:#?}", rules(&report));
    let _ = std::fs::remove_dir_all(&dir);
}

/// A TV camera waits beside the road and looks along it, at the car coming: a camera turned away
/// from the strip has nothing of the road in its line of sight and is reported.
#[test]
fn a_camera_that_looks_away_from_the_road_is_reported() {
    let (_, dir) = audit_fresh("camera_aim");
    let mut cameras = stage_cameras();
    let [fx, fy, fz] = cameras[1].forward;
    cameras[1].forward = [-fx, fy, -fz];
    cameras[1].up = terracorsa_ac_formats::camera_up(cameras[1].forward);
    std::fs::write(
        dir.join("data").join("cameras.ini"),
        generate_cameras_ini(&cameras, "TV1"),
    )
    .unwrap();
    let report = audit_fixture(&dir).unwrap();
    let aim: Vec<&str> = report
        .of_rule("cameras/aim")
        .map(|finding| finding.message.as_str())
        .collect();
    assert_eq!(aim.len(), 1, "{:#?}", rules(&report));
    assert!(aim[0].contains("CAM_1"), "{}", aim[0]);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A stage exported one `.kn5` per cell keeps a slice of the carriageway in each file: the checks
/// measure the road of all of them, so a camera aimed at another cell still looks at the road.
#[test]
fn the_carriageway_of_a_stage_split_into_files_is_measured_whole() {
    let dir = std::env::temp_dir().join(format!("tc_data_audit_split_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let dir = build_stage(&dir);
    split_carriageway(&dir);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(report.summary.kn5_files, 2);
    let errors: Vec<String> = report
        .findings
        .iter()
        .filter(|finding| finding.severity == terracorsa_pipeline::data_audit::Severity::Error)
        .map(|finding| format!("{} {}: {}", finding.rule, finding.area, finding.message))
        .collect();
    assert!(
        errors.is_empty(),
        "the road of the two files covers the whole route: {errors:#?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_map_that_does_not_match_its_picture_is_reported() {
    let (_, dir) = audit_fresh("map");
    // A picture of another size, and framed around a square metre of ground instead of the route.
    let wrong = MapProjection::fit_canvas(&[[0.0, 0.0], [1.0, 1.0]], 128, 128, 4);
    std::fs::write(
        dir.join("map.png"),
        render_map_png(&[[0.0, 0.0], [ROAD_LENGTH_M, 0.0]], &wrong).unwrap(),
    )
    .unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"map/size-mismatch"), "{rules:?}");
    assert!(rules.contains(&"map/route-outside"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_card_without_fields_and_a_csp_light_without_place_are_reported() {
    let (_, dir) = audit_fresh("ui_csp");
    std::fs::write(
        dir.join("ui").join("ui_track.json"),
        r#"{"name": "", "description": "x", "tags": [], "country": "Spain"}"#,
    )
    .unwrap();
    let csp = format!(
        "[BASIC]\nLATITUDE=400\nLONGITUDE=-1\n[LIGHT_0]\nACTIVE=1\nCOLOR=1, 2\nDIRECTION=0, -2, 0\n"
    );
    std::fs::write(dir.join("extension").join("ext_config.ini"), csp).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    for rule in [
        "ui/field",
        "csp/coordinate",
        "csp/light-place",
        "csp/light-color",
        "csp/light-direction",
    ] {
        assert!(rules.contains(&rule), "{rule} missing from {rules:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Writes a region of the cache with one settlement `name` at `(lat, lon)`, so the audit has a
/// place to name without a network call.
fn write_region_cache(cache: &Path, id: &str, lat: f64, lon: f64, name: &str) {
    use flate2::write::GzEncoder;
    use flate2::Compression;
    use std::io::Write;

    let region_dir = cache.join("regions").join(id);
    let cells = region_dir.join("cells");
    std::fs::create_dir_all(&cells).unwrap();
    let ring = [
        [lon - 0.2, lat - 0.2],
        [lon + 0.2, lat - 0.2],
        [lon + 0.2, lat + 0.2],
        [lon - 0.2, lat + 0.2],
        [lon - 0.2, lat - 0.2],
    ];
    std::fs::write(
        region_dir.join("region.json"),
        serde_json::json!({
            "id": id,
            "name": "Fixture",
            "pbf_url": "fixture.pbf",
            "geometry": { "polygons": [{ "rings": [ring] }] },
        })
        .to_string(),
    )
    .unwrap();
    std::fs::write(
        region_dir.join("state.json"),
        format!(r#"{{"id": "{id}", "status": "ready"}}"#),
    )
    .unwrap();
    std::fs::write(
        cells.join("manifest.json"),
        r#"{"cell_size_deg": 0.05, "cell_count": 1}"#,
    )
    .unwrap();
    let cell_x = (lon / 0.05).floor() as i32;
    let cell_y = (lat / 0.05).floor() as i32;
    let payload = serde_json::json!({
        "elements": [{
            "type": "node",
            "id": 1,
            "lat": lat,
            "lon": lon,
            "tags": { "place": "village", "name": name },
        }],
    })
    .to_string();
    let mut encoder = GzEncoder::new(Vec::new(), Compression::fast());
    encoder.write_all(payload.as_bytes()).unwrap();
    let bytes = encoder.finish().unwrap();
    std::fs::write(cells.join(format!("{cell_x}_{cell_y}.json.gz")), bytes).unwrap();
}

/// The card names the settlement the regions know; when it leaves the city empty the audit says
/// so instead of whispering about a gap.
#[test]
fn a_card_that_leaves_the_city_empty_beside_a_village_is_reported() {
    let (_, dir) = audit_fresh("city_place");
    // The geotag of the fixture, which is where the card is about.
    let cache = dir.join("cache");
    write_region_cache(&cache, "fixture", 37.1773, -3.5986, "Villa Ejemplo");

    let report = audit_track_data_with_cache(&dir, Some(&cache)).unwrap();
    assert_eq!(
        report.of_rule("ui/city-place").count(),
        0,
        "the fixture names its city: {:#?}",
        rules(&report)
    );
    assert!(
        !report
            .of_rule("ui/optional-field")
            .any(|finding| finding.message.starts_with("city")),
        "a filled city has no warning: {:#?}",
        rules(&report)
    );

    // The same card with the city left empty, on a track with a village next door.
    let input = TrackPackageInput {
        name: "Stage".to_string(),
        description: String::new(),
        country: "Spain".to_string(),
        city: String::new(),
        track_kind: TrackKind::RallyStage,
        length_m: ROAD_LENGTH_M,
        width_m: ROAD_HALF_M * 2.0,
        pitboxes: 2,
        ..TrackPackageInput::default()
    };
    std::fs::write(
        dir.join("ui").join("ui_track.json"),
        generate_ui_track_json_with_pitboxes(&input, 2).unwrap(),
    )
    .unwrap();
    let report = audit_track_data_with_cache(&dir, Some(&cache)).unwrap();
    let place = report
        .of_rule("ui/city-place")
        .next()
        .unwrap_or_else(|| panic!("{:#?}", rules(&report)));
    assert!(
        place.message.contains("Villa Ejemplo"),
        "the finding has to name the place: {}",
        place.message
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// The country is free text the menus group tracks by: empty leaves the track out of every group,
/// and a bare code puts it in a group of its own that no other track shares.
#[test]
fn a_card_without_a_country_or_with_a_code_is_reported() {
    let (_, dir) = audit_fresh("ui_country");
    let cache = dir.join("cache");
    let mut input = TrackPackageInput {
        name: "Stage".to_string(),
        description: String::new(),
        country: "Exampleland".to_string(),
        city: "Pueblo".to_string(),
        track_kind: TrackKind::RallyStage,
        length_m: ROAD_LENGTH_M,
        width_m: ROAD_HALF_M * 2.0,
        pitboxes: 2,
        ..TrackPackageInput::default()
    };
    let write_card = |input: &TrackPackageInput| {
        std::fs::write(
            dir.join("ui").join("ui_track.json"),
            generate_ui_track_json_with_pitboxes(input, 2).unwrap(),
        )
        .unwrap();
    };

    write_card(&input);
    let report = audit_track_data_with_cache(&dir, Some(&cache)).unwrap();
    assert_eq!(
        report.of_rule("ui/country-empty").count(),
        0,
        "a named country has nothing to warn about: {:#?}",
        rules(&report)
    );
    assert_eq!(report.of_rule("ui/country-code").count(), 0);

    input.country = String::new();
    write_card(&input);
    let report = audit_track_data_with_cache(&dir, Some(&cache)).unwrap();
    assert_eq!(
        report.of_rule("ui/country-empty").count(),
        1,
        "an empty country is reported once: {:#?}",
        rules(&report)
    );
    assert_eq!(report.of_rule("ui/country-code").count(), 0);

    input.country = "EX".to_string();
    write_card(&input);
    let report = audit_track_data_with_cache(&dir, Some(&cache)).unwrap();
    assert_eq!(
        report.of_rule("ui/country-code").count(),
        1,
        "a code is reported once: {:#?}",
        rules(&report)
    );
    assert_eq!(report.of_rule("ui/country-empty").count(), 0);

    let _ = std::fs::remove_dir_all(&dir);
}

/// Writes `line` as the fast lane of the stage in `dir`, with the forward vector each point carries.
fn write_line(dir: &Path, line: &[AiSplinePoint]) {
    write_ai_file(line, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
}

/// A circle of radius `radius` metres turned through `sweep` radians and sampled `points` times, with
/// the forward vector of each point along the circle.
fn arc(radius: f32, sweep: f32, points: usize) -> Vec<AiSplinePoint> {
    (0..=points)
        .map(|i| {
            let angle = i as f32 / points as f32 * sweep;
            let mut point = AiSplinePoint::new(
                [radius * angle.sin(), 0.0, radius * (1.0 - angle.cos())],
                ROAD_HALF_M,
            );
            point.forward = Some([angle.cos(), 0.0, angle.sin()]);
            point.side_left = ROAD_HALF_M;
            point.side_right = ROAD_HALF_M;
            point
        })
        .collect()
}

#[test]
fn a_forward_vector_along_the_line_is_accepted_on_a_hairpin() {
    let (_, dir) = audit_fresh("ai_chord_bend");
    // A three metre hairpin: the tangent of a line sampled every metre and the chord of the points
    // either side of it differ by a third of a radian with nothing wrong, and the vector describes
    // the line.
    write_line(&dir, &arc(3.0, std::f32::consts::PI, 40));
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/direction-chord").count(),
        0,
        "{:#?}",
        rules(&report)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_forward_vector_that_points_the_other_way_is_reported() {
    let (_, dir) = audit_fresh("ai_chord_backwards");
    // One point of a straight line turned round: the AI is steered back down the road it came by.
    let mut line: Vec<AiSplinePoint> = (0..=ROAD_LENGTH_M as i32)
        .map(|i| {
            let mut point = AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M);
            point.forward = Some([1.0, 0.0, 0.0]);
            point.side_left = ROAD_HALF_M;
            point.side_right = ROAD_HALF_M;
            point
        })
        .collect();
    line[150].forward = Some([-1.0, 0.0, 0.0]);
    write_line(&dir, &line);
    let report = audit_fixture(&dir).unwrap();
    assert_eq!(
        report.of_rule("ai/direction-chord").count(),
        1,
        "{:#?}",
        rules(&report)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// The AI drives the line forwards and the game gives it no way to turn a car round on a lane, so a
/// stretch the line comes back over the other way is one it stops on.
#[test]
fn a_line_that_turns_round_on_itself_is_reported() {
    let (_, dir) = audit_fresh("ai_reversal");
    // A dead end driven out and back, a metre and a bit to the side, which is how the line of an
    // open world used to drive every lane that goes nowhere.
    let mut points: Vec<AiSplinePoint> = (0..=150)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    points.extend(
        (1..=150)
            .rev()
            .map(|i| AiSplinePoint::new([i as f32, 0.0, 1.2], ROAD_HALF_M)),
    );
    write_ai_file(&points, true, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    let pits = vec![
        SpawnTransform::new([5.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
        SpawnTransform::new([11.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
    ];
    let pit = pit_lane_spline(&pits, &points);
    write_ai_file(&pit, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();

    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"ai/reversal"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The line of the cyclic part of a network comes back to where it started without ever turning
/// round, and that is what the audit must not complain about.
#[test]
fn a_closed_loop_that_never_turns_round_is_not_reported() {
    let (_, dir) = audit_fresh("ai_no_reversal");
    // A square of 200 m driven once, the way the cyclic part of an open world is: every corner is a
    // right angle and no metre of it comes back on another.
    let mut points: Vec<AiSplinePoint> = Vec::new();
    for i in 0..200 {
        points.push(AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M));
    }
    for i in 0..200 {
        points.push(AiSplinePoint::new([200.0, 0.0, i as f32], ROAD_HALF_M));
    }
    for i in (1..=200).rev() {
        points.push(AiSplinePoint::new([i as f32, 0.0, 200.0], ROAD_HALF_M));
    }
    for i in (1..200).rev() {
        points.push(AiSplinePoint::new([0.0, 0.0, i as f32], ROAD_HALF_M));
    }
    write_ai_file(&points, true, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    let pits = vec![
        SpawnTransform::new([5.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
        SpawnTransform::new([11.0, 0.0, 2.0], [1.0, 0.0, 0.0]),
    ];
    let pit = pit_lane_spline(&pits, &points);
    write_ai_file(&pit, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();

    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(!rules.contains(&"ai/reversal"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pit lane has two ends of its own: it starts in a box and ends on the racing line.
#[test]
fn a_pit_lane_that_starts_beside_the_boxes_is_reported() {    let (_, dir) = audit_fresh("pit_start");
    let line: Vec<AiSplinePoint> = (0..=40)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    // Twenty metres from either box, and on the carriageway: the one thing wrong is where it
    // begins.
    let pit: Vec<AiSplinePoint> = (20..=40)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    write_ai_file(&line, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    write_ai_file(&pit, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"ai/pit-start"), "{rules:?}");
    assert!(!rules.contains(&"ai/pit-no-join"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A pit lane that stops beside the racing line leaves the car nowhere to go.
#[test]
fn a_pit_lane_that_never_reaches_the_racing_line_is_reported() {
    let (_, dir) = audit_fresh("pit_join");
    let line: Vec<AiSplinePoint> = (0..=120)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    // It starts at the boxes and ends two metres to the side of the line.
    let pit = vec![
        AiSplinePoint::new([5.0, 0.0, 2.5], ROAD_HALF_M),
        AiSplinePoint::new([40.0, 0.0, 2.5], ROAD_HALF_M),
    ];
    write_ai_file(&line, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    write_ai_file(&pit, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"ai/pit-no-join"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The pit lane is driven, so every point of it has to be on the carriageway.
#[test]
fn a_pit_lane_across_the_verge_is_reported() {
    let (_, dir) = audit_fresh("pit_off_road");
    let line: Vec<AiSplinePoint> = (0..=120)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    // The boxes, then a limb that leaves the asphalt for the grass: it still ends on the line.
    let pit = vec![
        AiSplinePoint::new([5.0, 0.0, 2.0], ROAD_HALF_M),
        AiSplinePoint::new([15.0, 0.0, 20.0], ROAD_HALF_M),
        AiSplinePoint::new([20.0, 0.0, 0.0], ROAD_HALF_M),
    ];
    write_ai_file(&line, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    write_ai_file(&pit, false, Some(0), &dir.join("ai").join("pit_lane.ai")).unwrap();
    let report = audit_fixture(&dir).unwrap();
    let rules = rules(&report);
    assert!(rules.contains(&"ai/pit-off-road"), "{rules:?}");
    assert!(!rules.contains(&"ai/pit-no-join"), "{rules:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
