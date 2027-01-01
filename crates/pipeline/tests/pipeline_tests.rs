// SPDX-License-Identifier: AGPL-3.0-or-later

use std::fs;
use std::path::PathBuf;
use terracorsa_pipeline::{
    BuildRequest, OsmSource, PipelineRunner, ResourceEstimator, ResourceProfile, RouteStyle,
    SimTarget, SnapRouteRequest, TrackModeSpec,
};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_pipeline_test_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

#[test]
fn low_resources_rally_produces_layered_kn5_and_live_csp() {
    let out = temp_out("low_rally");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::LowResources,
        true,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary =
        PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("low rally build failed");
    assert_eq!(
        summary.kn5_files,
        vec!["terrain.kn5", "roads.kn5", "buildings.kn5"]
    );
    for f in &summary.kn5_files {
        let bytes = fs::read(out.join(f)).unwrap();
        assert!(bytes.starts_with(b"sc6969\x05\x00\x00\x00"));
    }
    let models_ini = fs::read_to_string(out.join("models.ini")).unwrap();
    assert!(models_ini.contains("[MODEL_1]"));
    assert!(out.join("extension/lua/script.lua").exists());
    assert!(out.join("ai/fast_lane.ai").exists());
    assert!(out.join("data/surfaces.ini").exists());
    assert!(out.join("ui/ui_track.json").exists());

    let _ = fs::remove_dir_all(&out);
}

#[test]
fn medium_profile_produces_layered_kn5_files() {
    let out = temp_out("med_circuit");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "circuit",
        ResourceProfile::Medium,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo)
        .expect("medium circuit build failed");
    assert_eq!(
        summary.kn5_files,
        vec!["terrain.kn5", "roads.kn5", "buildings.kn5"]
    );
    for f in &summary.kn5_files {
        assert!(out.join(f).exists());
    }
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn offline_synthetic_build_writes_attribution_with_only_generator_line() {
    let out = temp_out("attribution_offline");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("offline build failed");
    let text = fs::read_to_string(out.join("ATTRIBUTION.txt")).expect("ATTRIBUTION.txt missing");
    assert!(
        text.starts_with("Generated with TerraCorsa (AGPL-3.0-or-later)\n"),
        "ATTRIBUTION.txt must open with the generator line:\n{text}"
    );
    for external in ["OpenStreetMap", "IGN", "PNOA", "Copernicus", "Geofabrik"] {
        assert!(
            !text.contains(external),
            "a synthetic scene must not claim the external data source {external}:\n{text}"
        );
    }
    let readme =
        fs::read_to_string(out.join("README_TRACK.txt")).expect("README_TRACK.txt missing");
    assert!(
        readme.contains("Data sources and licences: see ATTRIBUTION.txt"),
        "README_TRACK.txt must defer to ATTRIBUTION.txt:\n{readme}"
    );
    assert!(
        !readme.contains("WorldCover") && !readme.contains("Canopy"),
        "README_TRACK.txt must not list data TerraCorsa never downloads:\n{readme}"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn fast_profile_and_ac_rally_stub_work() {
    let out_fast = temp_out("fast_rally");
    let req_fast = PipelineRunner::demo_request(
        out_fast.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let sum_fast = PipelineRunner::build_with_source(&req_fast, OsmSource::Demo)
        .expect("fast rally build failed");
    assert_eq!(sum_fast.kn5_files.len(), 1);
    assert!(out_fast.join(&sum_fast.kn5_files[0]).exists());
    let _ = fs::remove_dir_all(&out_fast);

    let out_acr = temp_out("ac_rally_stub");
    let req_acr = BuildRequest {
        slug: "acr_test".into(),
        display_name: "AC Rally Test".into(),
        mode: TrackModeSpec::RallyStage {
            waypoints: Vec::new(),
        },
        profile: ResourceProfile::Fast,
        sim: SimTarget::AssettoCorsaRally,
        bbox: PipelineRunner::default_bbox_for_mode("rally"),
        out_dir: out_acr.clone(),
        live_csp: false,
        online: false,
        official_roads: false,
        grid_slots: None,
        live_daemon_url: None,
        live_daemon_token: None,
        custom_spawn: None,
        route_style: Default::default(),
        allow_flat_terrain: false,
        fill_catastro_buildings: true,
        surface_core: true,
        photo_resolution: Default::default(),
        tree_density: Default::default(),
        horizon_km: terracorsa_pipeline::DEFAULT_HORIZON_KM,
        cache_ortho: true,
        cache_elevation: true,
        cache_dir: None,
        include_metadata: true,
        card_language: Default::default(),
    };
    let sum_acr =
        PipelineRunner::build_with_source(&req_acr, OsmSource::Demo).expect("ac rally stub failed");
    assert!(out_acr.join("stage_manifest.json").exists());
    assert!(!sum_acr.warnings.is_empty());
    let _ = fs::remove_dir_all(&out_acr);
}

#[test]
fn preview_returns_full_3d_meshes_ai_spline_lights_and_trees() {
    let out = temp_out("preview_only");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("preview failed");
    assert!(
        !out.exists(),
        "preview() should not write track output to disk"
    );
    assert!(!summary.preview.meshes.is_empty());
    assert!(summary.preview.ai_spline.len() >= 10);
    assert!(!summary.preview.street_lights.is_empty());
    assert!(summary.preview.tree_count > 0);
    let material_names: Vec<&str> = summary
        .preview
        .materials
        .iter()
        .map(|m| m.name.as_str())
        .collect();
    assert!(
        summary
            .preview
            .meshes
            .iter()
            .all(|m| material_names.contains(&m.material.as_str())),
        "every preview mesh must name a material of the .kn5 table"
    );
    let scene = summary
        .preview_scene
        .expect("preview must carry its buffers");
    assert_eq!(
        scene.buffers.len(),
        summary
            .preview
            .meshes
            .iter()
            .map(|m| m.vertex_count * 32 + m.index_count * 4)
            .sum::<usize>()
    );
}

#[test]
fn custom_grid_slots_generates_exact_starts_pits_and_pitboxes() {
    let out = temp_out("grid_24");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "circuit",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.grid_slots = Some(24);
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo)
        .expect("24-car circuit build failed");
    assert_eq!(summary.kn5_files.len(), 1);
    let kn5_bytes = fs::read(out.join(&summary.kn5_files[0])).unwrap();
    assert!(
        kn5_bytes.windows(11).any(|w| w == b"AC_START_23"),
        "expected AC_START_23 in KN5"
    );
    assert!(
        kn5_bytes.windows(9).any(|w| w == b"AC_PIT_23"),
        "expected AC_PIT_23 in KN5"
    );
    assert!(
        !kn5_bytes.windows(11).any(|w| w == b"AC_START_24"),
        "did not expect AC_START_24 in 24-car KN5"
    );
    let ui_json = fs::read_to_string(out.join("ui/ui_track.json")).unwrap();
    assert!(
        ui_json.contains("\"pitboxes\": \"24\""),
        "expected pitboxes=24 in ui_track.json: {ui_json}"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn build_live_cell_kn5_writes_valid_sc6969_and_custom_daemon_url() {
    let out = temp_out("live_cell_test");
    let cell_path = out.join("chunks/cell_1_-2.kn5");
    let verts = PipelineRunner::build_live_cell_kn5(
        40.783,
        -4.007,
        1,
        -2,
        500.0,
        &cell_path,
        false,
        ResourceProfile::Medium,
    )
    .expect("live cell KN5 failed");
    assert!(verts >= 17 * 17);
    let bytes = fs::read(&cell_path).expect("cell kn5 missing");
    assert!(bytes.starts_with(b"sc6969"), "invalid KN5 magic header");
    assert!(
        bytes.windows(16).any(|w| w == b"1GRASS_LIVE_1_-2"),
        "expected cell mesh name in KN5"
    );

    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        true,
        false,
        SimTarget::AssettoCorsa,
    );
    req.live_daemon_url = Some("http://127.0.0.1:41999".to_string());
    req.live_daemon_token = Some("0123456789abcdef0123456789abcdef".to_string());
    let summary =
        PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("live csp build failed");
    assert!(summary.live_csp_enabled);
    let manifest = fs::read_to_string(out.join("extension/lua/cell_manifest.json"))
        .expect("cell_manifest.json missing");
    assert!(
        manifest.contains("http://127.0.0.1:41999"),
        "expected custom daemon_url in cell_manifest.json: {manifest}"
    );
    assert!(
        manifest.contains("0123456789abcdef0123456789abcdef"),
        "the built track must carry the daemon token: {manifest}"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn build_and_preview_report_stage_timings() {
    let out = temp_out("timings_test");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let preview =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("preview timings failed");
    assert_eq!(preview.timings.kn5_write_ms, 0);
    assert!(preview.timings.total_ms >= preview.timings.mesh_gen_ms);

    let summary =
        PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("build timings failed");
    assert!(summary.timings.total_ms >= summary.timings.kn5_write_ms);
    let json = serde_json::to_string(&summary.timings).unwrap();
    let parsed: terracorsa_pipeline::StageTimings = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed, summary.timings);
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn the_journal_times_packaging_scenes_and_the_preview_manifest() {
    let out = temp_out("preview_phases_test");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let preview =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("preview phases");
    let stages: Vec<&str> = preview
        .log
        .iter()
        .map(|entry| entry.stage.as_str())
        .collect();
    for stage in ["Empaquetado", "Escenas .kn5", "Vista previa", "Fin"] {
        let entry = preview
            .log
            .iter()
            .find(|entry| entry.stage == stage)
            .unwrap_or_else(|| panic!("falta la fase {stage} en el registro: {stages:?}"));
        assert!(
            entry.duration_ms.is_some(),
            "la fase {stage} tiene que ir con su tiempo"
        );
        assert_eq!(
            entry.time.len(),
            8,
            "la fase {stage} tiene que ir con su hora"
        );
    }
    let preview_phase = preview
        .log
        .iter()
        .find(|entry| entry.stage == "Vista previa")
        .expect("fase de vista previa");
    assert!(
        preview_phase.message.contains("MB de búfer"),
        "la fase de la vista previa dice cuánto ocupa: {}",
        preview_phase.message
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn offline_rally_synthetic_spanish_town_is_rich_and_high_density() {
    let out = temp_out("rich_synthetic_town");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.bbox = [40.1830, -5.5560, 40.2030, -5.5150];
    let preview = PipelineRunner::preview_with_source(&req, OsmSource::Demo)
        .expect("rich offline preview failed");
    assert!(
        preview.building_count >= 140,
        "expected >= 140 buildings in synthetic Spanish town, got {}",
        preview.building_count
    );
    assert!(
        preview.preview.tree_count >= 800,
        "expected >= 800 trees in synthetic Spanish town, got {}",
        preview.preview.tree_count
    );
    // The photographic textures (surfaces and the tree atlas) and the official sign drawings
    // live in the user cache, so whether they warn is not a property of the routing: only the
    // routing warnings are asserted here.
    let routing_warnings: Vec<&String> = preview
        .warnings
        .iter()
        .filter(|warning| {
            !warning.starts_with("Texturas fotográficas")
                && !warning.starts_with("Atlas de árboles")
                && !warning.starts_with("Atlas de señales")
        })
        .collect();
    assert!(
        routing_warnings.is_empty(),
        "unexpected routing warnings: {routing_warnings:?}"
    );
    let buffers = preview
        .preview_scene
        .as_ref()
        .expect("preview carries its buffers")
        .buffers
        .as_slice();
    let grass_meshes: Vec<_> = preview
        .preview
        .meshes
        .iter()
        .filter(|m| m.material == "mat_grass")
        .collect();
    assert!(!grass_meshes.is_empty(), "missing grass preview meshes");
    let grass_quads: usize = grass_meshes.iter().map(|m| m.index_count / 6).sum();
    assert!(
        grass_quads >= 96 * 96,
        "expected >= 96x96 grass quads, got {grass_quads}"
    );
    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    for grass in &grass_meshes {
        for uv in buffers[grass.uv_byte_offset..grass.uv_byte_offset + grass.vertex_count * 8]
            .as_chunks::<8>()
            .0
        {
            let u = f32::from_le_bytes(uv[0..4].try_into().unwrap());
            let v = f32::from_le_bytes(uv[4..8].try_into().unwrap());
            assert!(
                (0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v),
                "grass UV out of [0..1] range: ({u}, {v})"
            );
            min_u = min_u.min(u);
            max_u = max_u.max(u);
            min_v = min_v.min(v);
            max_v = max_v.max(v);
        }
    }
    assert!(
        (max_u - min_u) > 0.85 && (max_v - min_v) > 0.85,
        "grass UVs should span >= 0.85 across bbox (got u=[{min_u}..{max_u}], v=[{min_v}..{max_v}])"
    );
    assert!(
        preview
            .preview
            .materials
            .iter()
            .any(|m| m.name == "mat_water"),
        "the town has a river, so the preview must paint mat_water"
    );
    let water_meshes: Vec<&terracorsa_pipeline::preview::PreviewMesh> = preview
        .preview
        .meshes
        .iter()
        .filter(|m| m.material == "mat_water")
        .collect();
    assert!(
        !water_meshes.is_empty(),
        "the river must reach the .kn5 as water meshes"
    );
    for mesh in water_meshes {
        let first = mesh.name.chars().next().expect("a mesh needs a name");
        assert!(
            first.is_alphabetic(),
            "water mesh {} starts with a digit, AC would read it as a surface",
            mesh.name
        );
    }
    assert!(
        !preview.preview.driveable_roads.is_empty(),
        "expected driveable_roads for street drop & auto-drive chaining"
    );
    assert!(
        !preview.preview.poi_signs.is_empty(),
        "expected poi_signs in synthetic Spanish town"
    );
    assert!(
        preview
            .preview
            .poi_signs
            .iter()
            .any(|s| s.category == "start"),
        "expected start beacon in poi_signs"
    );
}

#[test]
fn preview_journal_records_each_step_with_time_and_source() {
    let out = temp_out("journal_steps");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.bbox = [40.1830, -5.5560, 40.2030, -5.5150];
    let summary =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("synthetic preview");

    let journal = &summary.log;
    assert!(journal.len() >= 4, "too few journal entries: {journal:?}");
    assert_eq!(
        journal.first().map(|entry| entry.stage.as_str()),
        Some("Inicio")
    );
    assert_eq!(
        journal.last().map(|entry| entry.stage.as_str()),
        Some("Resumen"),
        "the run closes with the three slowest phases"
    );
    for entry in journal {
        assert_eq!(entry.time.len(), 8, "time must be HH:MM:SS: {entry:?}");
        assert_eq!(&entry.time[2..3], ":", "time must be HH:MM:SS: {entry:?}");
        assert!(
            !entry.stage.is_empty(),
            "every step needs a name: {entry:?}"
        );
        assert!(
            !entry.source.is_empty(),
            "every step needs a source: {entry:?}"
        );
        assert!(
            !entry.message.is_empty(),
            "every step needs a result: {entry:?}"
        );
    }
    for stage in ["Solver", "Mallas", "Terreno", "Props", "Texturas", "Fin", "Resumen"] {
        assert!(
            journal.iter().any(|entry| entry.stage == stage),
            "the journal must record {stage}: {journal:?}"
        );
    }
    // Every phase is timed, except the header, the closing line, the summary and the guardrails:
    // the guardrails are a sum over the worker threads of a time already inside `Mallas`, so they
    // say it in their message and carry no duration that could be counted as a phase of its own.
    assert!(
        journal
            .iter()
            .filter(|entry| !matches!(
                entry.stage.as_str(),
                "Inicio" | "Fin" | "Resumen" | "Biondas"
            ))
            .all(|entry| entry.duration_ms.is_some()),
        "every step but the header, closing line, summary and guardrails reports its duration: {journal:?}"
    );
    let guardrails = journal
        .iter()
        .find(|entry| entry.stage == "Biondas")
        .expect("the journal must say how much guardrail went in");
    assert!(
        guardrails.duration_ms.is_none() && guardrails.message.contains("dentro de Mallas"),
        "the guardrails are not a phase of their own: {guardrails:?}"
    );

    // The same journal is what `/api/progress` exposes while the build runs.
    let live = terracorsa_pipeline::current_progress();
    assert!(
        !live.log.is_empty(),
        "the live snapshot must carry the journal"
    );
    assert!(live.log.iter().all(|entry| !entry.time.is_empty()));
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn the_journal_phases_add_up_to_the_run_instead_of_counting_each_other() {
    let out = temp_out("journal_sum");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.bbox = [40.1830, -5.5560, 40.2030, -5.5150];
    let summary =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("synthetic preview");

    let journal = &summary.log;
    let total = journal
        .iter()
        .find(|entry| entry.stage == "Fin")
        .and_then(|entry| entry.duration_ms)
        .expect("the run closes with its own total");
    // Every phase is exclusive: what got a line of its own inside another phase is left out of it,
    // so the phases cannot add up to more than the run.
    let timed: u64 = journal
        .iter()
        .filter(|entry| !matches!(entry.stage.as_str(), "Inicio" | "Fin" | "Resumen"))
        .filter_map(|entry| entry.duration_ms)
        .sum();
    assert!(timed > 0, "the run must time its steps: {journal:?}");
    assert!(
        timed <= total + total / 50 + 10,
        "the phases ({timed} ms) cannot add up to more than the run ({total} ms): \
         one of them is counting the phases recorded inside it"
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn offline_snap_route_auto_trace_strategies_work() {
    let bbox = [40.1710, -5.6290, 40.2060, -5.5240];
    for style in [
        RouteStyle::FullRoad,
        RouteStyle::UrbanCircuit,
        RouteStyle::MixedGravel,
    ] {
        let resp = PipelineRunner::snap_route(&SnapRouteRequest {
            bbox,
            waypoints: Vec::new(),
            online: false,
            route_style: style,
            auto_route: true,
            is_circuit: matches!(style, RouteStyle::UrbanCircuit),
            cache_dir: None,
        })
        .expect("auto_route snap_route should succeed offline");
        assert!(
            resp.snapped_waypoints.len() >= 2,
            "expected >= 2 auto waypoints for {style:?}, got {}",
            resp.snapped_waypoints.len()
        );
        assert!(
            resp.route_latlon.len() >= 2 && resp.total_length_m > 100.0,
            "expected non-trivial auto route for {style:?}, len={}",
            resp.total_length_m
        );
        assert_eq!(resp.suggested_bbox, bbox);
    }
}

#[test]
fn resource_estimator_reports_realistic_rust_rss_bounds() {
    // ~32 km2 BBox of a small country-road stage
    let report = ResourceEstimator::estimate(40.1710, -5.6290, 40.2060, -5.5240);
    assert_eq!(report.profiles.len(), 3);
    let low = &report.profiles[0];
    let med = &report.profiles[1];
    let fast = &report.profiles[2];
    // Whole builds of boxes this size peak at 1.3 to 2.1 GB.
    assert!(
        (1000.0..=2500.0).contains(&med.estimated_peak_ram_mb),
        "Medium RAM {} MB is not what a build takes",
        med.estimated_peak_ram_mb
    );
    assert!(low.estimated_peak_ram_mb < med.estimated_peak_ram_mb);
    assert!(med.estimated_peak_ram_mb <= fast.estimated_peak_ram_mb);
}

#[test]
fn map_and_preview_report_the_same_route_length() {
    // The 2D route and the 3D preview are built from the same clicks and must measure the same
    // polyline: the preview may not retrace the route through graph nodes of its own.
    let bbox = [40.1830, -5.5560, 40.2030, -5.5150];
    let auto = PipelineRunner::snap_route(&SnapRouteRequest {
        bbox,
        waypoints: Vec::new(),
        online: false,
        route_style: RouteStyle::Auto,
        auto_route: true,
        is_circuit: false,
        cache_dir: None,
    })
    .expect("auto route on the synthetic scene");
    assert!(auto.route_latlon.len() >= 4);
    let a = auto.route_latlon[0];
    let b = auto.route_latlon[auto.route_latlon.len() / 2];

    let snap = PipelineRunner::snap_route(&SnapRouteRequest {
        bbox,
        waypoints: vec![a, b],
        online: false,
        route_style: RouteStyle::Auto,
        auto_route: false,
        is_circuit: false,
        cache_dir: None,
    })
    .expect("A-B snap route");
    assert!(
        snap.total_length_m > 100.0,
        "the A-B route is empty: {:.1} m",
        snap.total_length_m
    );

    let out = temp_out("route_length_matches");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.bbox = snap.suggested_bbox;
    req.mode = TrackModeSpec::RallyStage {
        waypoints: snap.snapped_waypoints.clone(),
    };
    let summary = PipelineRunner::preview_with_source(&req, OsmSource::Demo)
        .expect("synthetic preview");
    let difference = (summary.road_length_m - snap.total_length_m).abs();
    assert!(
        difference / snap.total_length_m.max(1.0) < 0.01,
        "map says {:.1} m and preview says {:.1} m",
        snap.total_length_m,
        summary.road_length_m
    );
    let _ = fs::remove_dir_all(&out);
}

#[test]
fn phase_memory_tracker_and_preview_report_increasing_hwm_without_network() {
    use terracorsa_pipeline::mem::{current_process_memory, PhaseMemoryTracker};

    let tracker = PhaseMemoryTracker::new(false);
    let _ = tracker.mark("inicio", None);
    let tmp = tempfile::tempdir().expect("temp dir");
    let mut req = PipelineRunner::demo_request(
        tmp.path().to_path_buf(),
        "rally",
        ResourceProfile::LowResources,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.cache_dir = Some(tmp.path().join("empty_cache"));

    let summary =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("demo preview");
    let _ = tracker.mark("fin", None);

    if cfg!(target_os = "linux") {
        let samples = tracker.samples();
        assert_eq!(samples.len(), 2);
        assert!(samples[0].rss_bytes > 0 && samples[0].hwm_bytes >= samples[0].rss_bytes);
        assert!(
            samples[1].hwm_bytes >= samples[0].hwm_bytes,
            "VmHWM must be monotonic across phases: {:?}",
            samples
        );
        let peak = summary
            .peak_ram_mb
            .expect("Linux preview must report real VmHWM");
        assert!(peak > 0.0, "expected positive peak_ram_mb, got {peak}");
        let fin = summary
            .log
            .iter()
            .find(|e| e.stage == "Fin")
            .expect("Fin journal line");
        assert!(
            fin.message.contains("RAM pico"),
            "Fin journal entry must include real peak RAM: {}",
            fin.message
        );
        if let Some(now) = current_process_memory() {
            assert!(now.hwm_mb_rounded() >= peak);
        }
    }
}
