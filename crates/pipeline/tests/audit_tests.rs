// SPDX-License-Identifier: AGPL-3.0-or-later

//! The audit has to find the crests a synthetic road really has, at the distance along the line
//! where they are, and to say plainly when the road is missing under the AI line.

use terracorsa_ac_formats::kn5::{write_kn5_file, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4};
use terracorsa_pipeline::audit::{
    analyze, is_drivable_mesh_name, is_road_mesh_name, is_wheel_surface_name, sample_ai_line,
    write_plan_png, AuditConfig, RoadSurface, Sample,
};

/// A strip along +X, `half_width` metres to each side of `z = 0`, whose height at `x` comes from
/// `profile`, triangulated with two triangles per metre.
fn strip(profile: impl Fn(f32) -> f32, length_m: f32, half_width: f32) -> RoadSurface {
    let mut triangles = Vec::new();
    let steps = length_m.round() as i32;
    for step in 0..steps {
        let x0 = step as f32;
        let x1 = x0 + 1.0;
        let (y00, y01) = (profile(x0), profile(x0));
        let (y10, y11) = (profile(x1), profile(x1));
        let a = [x0, y00, -half_width];
        let b = [x0, y01, half_width];
        let c = [x1, y10, half_width];
        let d = [x1, y11, -half_width];
        triangles.push([a, b, c]);
        triangles.push([a, c, d]);
    }
    RoadSurface::from_triangles(triangles)
}

/// A straight AI line along +X, one point per metre, at the height `profile` gives.
fn line(length_m: f32, profile: impl Fn(f32) -> f32) -> Vec<[f32; 3]> {
    (0..=length_m.round() as i32)
        .map(|i| [i as f32, profile(i as f32), 0.0])
        .collect()
}

/// A 200 m long strip along +X at height `y`, `half` metres either side of `z = 0`, named `name`.
fn slab(name: &str, y: f32, half: f32) -> Kn5Node {
    let vertices = vec![
        Kn5Vertex::new([0.0, y, -half], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([200.0, y, -half], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([200.0, y, half], [0.0, 1.0, 0.0], [1.0, 1.0]),
        Kn5Vertex::new([0.0, y, half], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    Kn5Node::Mesh(Kn5Mesh::collision(name, vertices, vec![0, 1, 2, 0, 2, 3], 0))
}

/// The drivable surface of a `.kn5` holding `children` and nothing else.
fn read_kn5(dir: &tempfile::TempDir, children: Vec<Kn5Node>) -> RoadSurface {
    let path = dir.path().join("surface.kn5");
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(1);
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    };
    write_kn5_file(&scene, &path).expect("kn5");
    RoadSurface::from_kn5(&path).expect("read the surface back")
}

/// A flat road is a flat profile: nothing to unload, nothing to step over.
#[test]
fn a_flat_strip_has_no_crests_and_no_steps() {
    let road = strip(|_| 100.0, 300.0, 4.0);
    let samples = sample_ai_line(&line(299.0, |_| 100.0), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert_eq!(report.samples, 300);
    assert_eq!(report.missing, 0);
    assert_eq!(report.length_m, 299.0);
    for speed in &report.speeds {
        assert_eq!(speed.road_samples, 0, "{} km/h", speed.speed_kmh);
    }
    assert!(report.crests.is_empty());
    assert!(report.sags.is_empty());
    assert_eq!(report.step_count, 0);
    assert!(report.high_pass.max.abs() < 1e-4);
    assert!(report.delta_to_ai.max.abs() < 1e-4);
}

/// A plateau joined to the flat ground by 2 m ramps is exactly the kind of crest that unloads a
/// car, and it sits where the geometry puts it.
#[test]
fn a_plateau_finds_its_crests_at_the_right_distance() {
    // 0..80 flat, 80..82 ramp up to +2 m, 82..120 plateau, 120..122 ramp down, then flat.
    let profile = |x: f32| {
        if x < 80.0 {
            0.0
        } else if x < 82.0 {
            (x - 80.0)
        } else if x < 120.0 {
            2.0
        } else if x < 122.0 {
            2.0 - (x - 120.0)
        } else {
            0.0
        }
    };
    let road = strip(profile, 200.0, 4.0);
    let samples = sample_ai_line(&line(199.0, |_| 0.0), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert_eq!(report.missing, 0);
    // Both ramp tops are crests, and the ramp feet are sags.
    assert!(!report.crests.is_empty(), "no crest found");
    assert!(!report.sags.is_empty(), "no sag found");

    // The two worst crests straddle 80 m and 122 m: the ramp tops, within the 5 m half-window.
    let crest_distances: Vec<f32> = report.crests.iter().map(|crest| crest.s).collect();
    let near_top = crest_distances
        .iter()
        .filter(|s| (**s - 82.0).abs() <= 6.0 || (**s - 120.0).abs() <= 6.0)
        .count();
    assert!(near_top >= 2, "crests at {crest_distances:?}");

    // -2 m over 5 m on each side is the sharpest the stencil can see here.
    let worst = report.crests[0].curvature;
    assert!(worst < 0.0, "crest curvature must be negative, got {worst}");
    assert!(worst < 0.03, "a 2 m plateau edge is a real crest, got {worst}");
    let sharpest = report
        .speeds
        .iter()
        .find(|speed| speed.speed_kmh == 150.0)
        .expect("150 km/h row");
    assert!(sharpest.road_samples > 0);
    // The AI line is flat, so the crest is the mesh's and the AI line has none of it.
    assert_eq!(sharpest.ai_line_samples, 0);

    // A 2 m ramp at 45° is steeper than anything a road does, and over a ±5 m window nothing tells
    // it apart from a lip: it is reported as a step (both ends of the plateau, twice each). A
    // long, gentle climb is not: `a_steady_climb_has_no_steps` pins that side.
    assert!(report.step_count >= 4, "steps {}", report.step_count);
    assert!(report.grade.max > 0.5, "the ramp is steep: {:?}", report.grade);
}

/// A sawtooth: `bump_count` bumps of `height` every `period` metres. The audit has to count them
/// and keep their distances, not smooth them away.
#[test]
fn a_sawtooth_finds_every_bump() {
    let period = 20.0_f32;
    let height = 0.6_f32;
    let profile = |x: f32| {
        let phase = x % period;
        if phase < period / 2.0 {
            height * (phase / (period / 2.0))
        } else {
            height * (1.0 - (phase - period / 2.0) / (period / 2.0))
        }
    };
    let length = 400.0;
    let road = strip(profile, length, 4.0);
    let samples = sample_ai_line(&line(length - 1.0, |_| 0.0), &road, 1.0);
    let config = AuditConfig::default();
    let report = analyze(&samples, &config);

    assert_eq!(report.missing, 0);
    // One crest per sawtooth: 400 / 20 = 20, and the report keeps the sharpest ten.
    let crests_at_150 = report
        .speeds
        .iter()
        .find(|speed| speed.speed_kmh == 150.0)
        .expect("150 km/h")
        .road_samples;
    assert!(crests_at_150 >= 15, "crests at 150 km/h: {crests_at_150}");

    for crest in &report.crests {
        let phase = crest.s % period;
        let distance_to_a_peak = (phase - period / 2.0).abs().min(phase);
        assert!(
            distance_to_a_peak <= CURVATURE_EDGE_TOLERANCE,
            "crest at {:.1} m is {distance_to_a_peak:.1} m from a peak",
            crest.s
        );
        assert!(crest.curvature < 0.0);
    }
    // The bumps are shorter than the smoothing window, so the high-pass sees them.
    assert!(report.high_pass.max > 0.1, "{:?}", report.high_pass);
}

/// How far from the true peak a crest of this stencil may be reported: the half-window.
const CURVATURE_EDGE_TOLERANCE: f32 = 5.0;

/// Where the road mesh stops, the audit must say so instead of inventing a height.
#[test]
fn a_hole_in_the_road_is_reported() {
    let length = 200.0_f32;
    let hole = 120.0..=140.0;
    let mut triangles = Vec::new();
    for step in 0..length as i32 {
        let x0 = step as f32;
        if hole.contains(&x0) || hole.contains(&(x0 + 1.0)) {
            continue;
        }
        let x1 = x0 + 1.0;
        let a = [x0, 50.0, -4.0];
        let b = [x0, 50.0, 4.0];
        let c = [x1, 50.0, 4.0];
        let d = [x1, 50.0, -4.0];
        triangles.push([a, b, c]);
        triangles.push([a, c, d]);
    }
    let road = RoadSurface::from_triangles(triangles);
    let samples = sample_ai_line(&line(length - 1.0, |_| 50.0), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert!(report.missing >= 20, "missing {}", report.missing);
    assert_eq!(report.missing_spans.len(), 1, "{:?}", report.missing_spans);
    let [from, to] = report.missing_spans[0];
    assert!((from - 120.0).abs() <= 1.0, "hole starts at {from}");
    assert!((to - 140.0).abs() <= 1.0, "hole ends at {to}");
    // No hole means no step to report: the gap is not a jump from a height to another.
    assert_eq!(report.step_count, 0);
    // The flat road either side is flat.
    assert!(report.crests.is_empty());
}

/// Two surfaces stacked over each other (a bridge over a road) resolve to the one the AI line is
/// on, not to whichever the grid happens to find first.
#[test]
fn a_stacked_surface_resolves_to_the_one_under_the_line() {
    let low = strip(|_| 10.0, 100.0, 10.0);
    let mut triangles = low.triangles_near(50.0, 0.0, 100.0);
    for triangle in strip(|_| 20.0, 100.0, 4.0).triangles_near(50.0, 0.0, 100.0) {
        triangles.push(triangle);
    }
    let stacked = RoadSurface::from_triangles(triangles);

    let on_upper = sample_ai_line(&line(99.0, |_| 20.0), &stacked, 1.0);
    let on_lower = sample_ai_line(&line(99.0, |_| 10.0), &stacked, 1.0);
    assert!(on_upper.iter().all(|sample| sample.y_road == Some(20.0)));
    assert!(on_lower.iter().all(|sample| sample.y_road == Some(10.0)));
}

/// Only physics road names count: a visual mesh called `road_marking` or a wall is not drivable,
/// and the surface key is the token up to the underscore.
#[test]
fn only_physics_road_meshes_are_road() {
    for name in ["1ROAD_main_t0", "12ROAD_junction", "1ROAD", "3ROAD_branch_2"] {
        assert!(is_road_mesh_name(name), "{name} must be a road");
    }
    // `1ROAD_main_visual` is a road too: AC reads the key, not the intent, which is why a
    // visual-only mesh must never be given that prefix.
    assert!(is_road_mesh_name("1ROAD_main_visual"));
    for name in [
        "1WALL_guardrail",
        "1GRASS_shoulder",
        "road_marking_white",
        "1ROADX",
        "1ROADX_main",
        "ROAD_main",
    ] {
        assert!(!is_road_mesh_name(name), "{name} must not be a road");
    }
}

/// A gravel stage has no tarmac under its wheels: the dirt and gravel carriageway is the road the
/// audit has to measure, and the ground past it is not.
#[test]
fn an_unpaved_lane_is_drivable_and_its_ground_is_not() {
    for name in [
        "1DIRT_core_dirt_-1_2",
        "1DIRT_main",
        "1GRAVEL_main_2",
        "1GRAVEL_core_gravel_3_-4",
        "1SAND_core_sand_0_0",
        "1ROAD_core_asphalt_t1_-4_3",
    ] {
        assert!(is_drivable_mesh_name(name), "{name} is driven on");
    }
    for name in [
        // The ground past the road carries the same key and the wheels spin on it, but it is not
        // the lane the profile of the stage is measured along.
        "1DIRT_tile_-1_-1",
        "1GRAVEL_tile_0_1",
        "1GRAVEL_core_shoulder_-4_1",
        "1DIRT_terrain_r0c0",
        "1DIRT_shoulder_c-1_-5",
        "1GRAVEL_drain_2_3",
        "1DIRT_slope",
        // Keys that are not driven on at all, and names without the digit prefix.
        "1GRASS_tile_0_0",
        "1PAVEMENT_core_sidewalk_0_0",
        "1KERB_core_0_0",
        "markings_main",
        "DIRT_main",
    ] {
        assert!(!is_drivable_mesh_name(name), "{name} is not the lane");
    }
}

/// The paving of a town square is under the wheels without being a lane: the audit reads it as a
/// surface, so the stretch of line that crosses a square is not a hole in the road. The bands of
/// the ground keep the same key and stay out, as they do on a loose surface.
#[test]
fn a_paved_square_is_a_surface_under_the_line_and_not_a_hole() {
    for name in [
        "1PAVEMENT_core_sidewalk_0_0",
        "1PAVEMENT_bldg_42_apron",
        "1PAVEMENT_decor_paving_3_-2",
        "1ROAD_core_asphalt_t1_0_0",
        "1GRAVEL_core_gravel_0_0",
    ] {
        assert!(is_wheel_surface_name(name), "{name} carries the wheels");
    }
    for name in [
        "1PAVEMENT_tile_0_0",
        "1PAVEMENT_shoulder_l_0_0",
        "1PAVEMENT_verge_0_0",
        "1GRASS_tile_0_0",
        "1KERB_core_0_0",
        "PAVEMENT_core_0_0",
    ] {
        assert!(!is_wheel_surface_name(name), "{name} is not under the wheels");
    }

    // The same answer read off a real `.kn5`: a 200 m strip of paving under the AI line has a
    // height at every sample, and the same strip drawn with one of the ground keys does not.
    let dir = tempfile::tempdir().unwrap();
    let paved = read_kn5(&dir, vec![slab("1PAVEMENT_core_sidewalk_0_0", 20.0, 6.0)]);
    let samples = sample_ai_line(&line(199.0, |_| 20.0), &paved, 1.0);
    let report = analyze(&samples, &AuditConfig::default());
    assert_eq!(report.samples, 200);
    assert_eq!(report.missing, 0, "a square is not a hole");
    assert!(report.delta_to_ai.max.abs() < 1e-3, "{:?}", report.delta_to_ai);

    let ground = read_kn5(&dir, vec![slab("1PAVEMENT_verge_0_0", 20.0, 6.0)]);
    let samples = sample_ai_line(&line(199.0, |_| 20.0), &ground, 1.0);
    let report = analyze(&samples, &AuditConfig::default());
    assert_eq!(report.missing, 200, "the verge of the ground is not the lane");
}

/// Missing heights never become a crest: a hole must not be read as a wall.
#[test]
fn gaps_do_not_make_curvature() {
    let samples: Vec<Sample> = (0..40)
        .map(|i| Sample {
            s: i as f32,
            x: i as f32,
            z: 0.0,
            y_ai: 0.0,
            y_road: if (10..30).contains(&i) { None } else { Some(0.0) },
        })
        .collect();
    let report = analyze(&samples, &AuditConfig::default());
    assert!(report.crests.is_empty());
    assert!(report.sags.is_empty());
    assert_eq!(report.missing, 20);
    assert_eq!(report.missing_spans, vec![[10.0, 29.0]]);
}

/// A road strip offset from the AI line is reported as a height difference, a steady grade shows
/// up in the high-pass only as the ramp-in of its ends, and the per-kilometre table keeps each
/// kilometre's own numbers.
#[test]
fn the_difference_to_the_ai_line_and_the_per_km_table_are_reported() {
    // The road climbs a steady 2 m per kilometre; the AI line stays at the road's own height, so
    // the difference is zero and what is left in the high-pass is only the two ends of the climb.
    let road = strip(|x| 10.0 + (x / 1000.0) * 2.0, 2100.0, 4.0);
    let samples = sample_ai_line(&line(2099.0, |x| 10.0 + (x / 1000.0) * 2.0), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert_eq!(report.missing, 0);
    assert!(report.delta_to_ai.max < 0.02, "{:?}", report.delta_to_ai);
    // The middle of the climb has no bump at all; only the first and last window of it do.
    assert!(report.high_pass.p50 < 0.01, "{:?}", report.high_pass);
    assert_eq!(report.per_km.len(), 3);
    assert_eq!(report.per_km[0].km, 0);
    assert_eq!(report.per_km[2].km, 2);
    assert!(report.road_y_min >= 9.9 && report.road_y_max <= 14.3);
    for row in &report.per_km {
        assert_eq!(row.crests_at_150, 0, "a steady grade is not a crest");
    }
}

/// The plan image is a real PNG of the requested size, with the road painted and the line drawn
/// over it: the picture is what tells a crest of the mesh from a curve of the plan.
#[test]
fn the_plan_png_is_a_png_with_the_road_and_the_line_in_it() {
    let road = strip(|x| 10.0 + (x / 200.0), 200.0, 4.0);
    let samples = sample_ai_line(&line(199.0, |_| 10.0), &road, 1.0);
    let path = std::env::temp_dir().join(format!("tc-audit-plan-{}.png", std::process::id()));
    write_plan_png(&path, &road, &samples, 100.0, 0.0, 50.0, 256).expect("write png");

    let bytes = std::fs::read(&path).expect("read png");
    std::fs::remove_file(&path).ok();
    assert!(bytes.starts_with(b"\x89PNG\r\n\x1a\n"), "not a PNG");

    let decoder = png::Decoder::new(std::io::Cursor::new(&bytes[..]));
    let mut reader = decoder.read_info().expect("png header");
    let mut pixels = vec![0; reader.output_buffer_size().expect("png size")];
    let info = reader.next_frame(&mut pixels).expect("png data");
    assert_eq!(info.width, 256);
    assert_eq!(info.height, 256);
    // The AI line runs across the middle of the picture: green pixels are there.
    let green = pixels
        .chunks_exact(3)
        .filter(|pixel| pixel[1] > 200 && pixel[0] < 120 && pixel[2] < 120)
        .count();
    assert!(green > 50, "the AI line is not drawn: {green} green pixels");
    // And the road under it is painted, not left white.
    let painted = pixels
        .chunks_exact(3)
        .filter(|pixel| pixel != &[255, 255, 255])
        .count();
    assert!(painted > 1000, "the road is not drawn: {painted} painted pixels");
}



/// A crack in the mesh is a step: the height jumps between two metres while the grade around it is
/// flat or gentle, which is what the report has to separate from a climb.
#[test]
fn a_crack_in_the_mesh_is_a_step() {
    // Flat, with one 12 cm lip at 150 m.
    let profile = |x: f32| if x < 150.0 { 0.0 } else { 0.12 };
    let road = strip(profile, 300.0, 4.0);
    let samples = sample_ai_line(&line(299.0, |_| 0.0), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert_eq!(report.step_count, 1, "steps {:?}", report.steps);
    let step = report.steps[0];
    assert!((step.s - 150.0).abs() <= 1.0, "step at {} m", step.s);
    assert!((step.dy - 0.12).abs() < 1e-3, "dy {}", step.dy);
    assert!((step.residual - 0.12).abs() < 1e-3, "residual {}", step.residual);
    // A lip is also a crest at speed, but it is not a grade.
    assert!(report.grade.max >= 0.12);
}

/// A road that climbs steadily has no step in it: the grade explains every metre of it.
#[test]
fn a_steady_climb_has_no_steps() {
    let road = strip(|x| x * 0.08, 400.0, 4.0);
    let samples = sample_ai_line(&line(399.0, |x| x * 0.08), &road, 1.0);
    let report = analyze(&samples, &AuditConfig::default());

    assert_eq!(report.step_count, 0, "steps {:?}", report.steps);
    assert!(report.grade.p95 > 0.07, "{:?}", report.grade);
    assert!(report.crests.is_empty(), "a steady grade is not a crest");
}

/// The line is sampled at whole metres of distance along, and stays on them over a long line: a
/// running sum in `f32` drifts by whole metres over tens of kilometres.
#[test]
fn the_sample_distance_does_not_drift_over_a_long_line() {
    let length = 40_000.0;
    let road = strip(|_| 10.0, length, 4.0);
    let points: Vec<[f32; 3]> = (0..=40_000).map(|i| [i as f32 * 1.000_3, 10.0, 0.0]).collect();
    let samples = sample_ai_line(&points, &road, 1.0);

    assert!(samples.len() >= 40_000, "samples {}", samples.len());
    for (i, sample) in samples.iter().enumerate() {
        assert!(
            (sample.s - i as f32).abs() < 1e-2,
            "sample {i} reports s = {}",
            sample.s
        );
    }
}

/// Writes a flat strip of `name` from `x0` to `x1` at height `y`, four metres either side of
/// `z = 0`, to the `.kn5` at `path`.
fn write_slab_file(path: &std::path::Path, name: &str, x0: f32, x1: f32, y: f32) {
    let vertices = vec![
        Kn5Vertex::new([x0, y, -4.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([x1, y, -4.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([x1, y, 4.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        Kn5Vertex::new([x0, y, 4.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(1);
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy(
            "Root",
            Transform4x4::identity(),
            vec![Kn5Node::Mesh(Kn5Mesh::collision(
                name,
                vertices,
                vec![0, 1, 2, 0, 2, 3],
                0,
            ))],
        ),
    };
    write_kn5_file(&scene, path).expect("kn5");
}

/// The road of a track can be cut into several files — one per cell, or a decor carriageway in
/// another file of the model — so the surface the audit measures is the road of all of them. Read
/// on its own, one file keeps answering exactly what it answered before.
#[test]
fn the_road_of_a_track_split_into_files_is_read_whole() {
    let dir = tempfile::tempdir().unwrap();
    let first = dir.path().join("first.kn5");
    let second = dir.path().join("second.kn5");
    write_slab_file(&first, "1ROAD_core_asphalt_t1_0_0", 0.0, 100.0, 30.0);
    write_slab_file(&second, "1ROAD_core_asphalt_t2_0_0", 100.0, 200.0, 30.0);

    let whole = RoadSurface::from_kn5_files(&[first.as_path(), second.as_path()])
        .expect("read both files");
    assert_eq!(whole.triangle_count(), 4, "two triangles per file");
    let samples = sample_ai_line(&line(199.0, |_| 30.0), &whole, 1.0);
    let report = analyze(&samples, &AuditConfig::default());
    assert_eq!(report.missing, 0, "the road of the two files covers the line");
    assert!(report.delta_to_ai.max.abs() < 1e-3, "{:?}", report.delta_to_ai);

    // The first file alone holds half of it: the rest is the hole a single-file audit sees.
    let alone = RoadSurface::from_kn5(&first).expect("read one file");
    let samples = sample_ai_line(&line(199.0, |_| 30.0), &alone, 1.0);
    let report = analyze(&samples, &AuditConfig::default());
    assert!(
        report.missing > 90,
        "half of the line has no road: {} missing",
        report.missing
    );

    // The one-file entry point and a list of one file are the same surface.
    let listed = RoadSurface::from_kn5_files(&[first.as_path()]).expect("list of one");
    assert_eq!(listed.triangle_count(), alone.triangle_count());
    assert_eq!(listed.height(50.0, 0.0, 30.0), alone.height(50.0, 0.0, 30.0));
}

/// A sample that lands on the shared edge of two neighbouring quads is on the road, however
/// far from the origin the stage sits: a vertex stored as `f32` two kilometres out carries
/// a fraction of a millimetre of rounding, and a point on the seam between the two halves of
/// a quad falls that far outside both triangles. The tolerance is in metres, so it covers
/// the rounding of the storage and nothing a wheel could fall through.
#[test]
fn a_sample_on_the_seam_between_two_quads_far_from_the_origin_is_on_the_road() {
    // One triangle of a corridor ribbon two kilometres out. The point sits on its long edge,
    // pushed a tenth of a millimetre outside it: the rounding such a seam carries when the
    // line and the mesh are computed along separate paths.
    let tri = [
        [2104.5127f32, 53.68004, 1873.2441],
        [2100.5831, 53.60004, 1873.9937],
        [2101.2649, 53.737495, 1881.6273],
    ];
    let road = RoadSurface::from_triangles(vec![tri]);
    // Midpoint of the long edge (B-C), shifted outwards (away from A) by 0.1 mm in plan.
    let (ax, az) = (f64::from(tri[0][0]), f64::from(tri[0][2]));
    let (bx, bz) = (f64::from(tri[1][0]), f64::from(tri[1][2]));
    let (cx, cz) = (f64::from(tri[2][0]), f64::from(tri[2][2]));
    let (mx, mz) = ((bx + cx) * 0.5, (bz + cz) * 0.5);
    let (ox, oz) = (mx - ax, mz - az);
    let olen = (ox * ox + oz * oz).sqrt();
    let point = [
        (mx + ox / olen * 0.0001) as f32,
        53.66,
        (mz + oz / olen * 0.0001) as f32,
    ];
    assert!(
        road.height(point[0], point[2], point[1]).is_some(),
        "a point a tenth of a millimetre outside the long edge is on the road"
    );
    // And a point a hand's breadth outside is still a hole: the tolerance stops there.
    let far = [
        (mx + ox / olen * 0.05) as f32,
        53.66,
        (mz + oz / olen * 0.05) as f32,
    ];
    assert!(
        road.height(far[0], far[2], far[1]).is_none(),
        "five centimetres outside the edge is no road"
    );
}
