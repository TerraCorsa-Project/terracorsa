// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Pipeline behaviour when OSM data is missing versus served by a downloaded region.
//!
//! These tests point `TERRACORSA_CACHE_DIR` at a temporary folder, so they live in their own
//! integration binary to keep that process-wide setting away from the other pipeline tests.

use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use terracorsa_core_geo::providers::regions::{
    ChunkOptions, RegionCatalog, RegionState, RegionStatus, RegionStore,
};
use terracorsa_core_geo::{BoundingBox, GeoError, LocalProjection, OrthoDiskCache};
use terracorsa_pipeline::{
    settlements_near_ends, suggest_track_name, BuildRequest, OsmSource, PipelineError,
    PipelineRunner, ResourceProfile, SimTarget, TrackModeSpec,
};
use terracorsa_road_solver::Point2;

mod support;

use support::{write_extract, Node, Way};

const BBOX: [f64; 4] = [40.1920, -5.5390, 40.1950, -5.5340];

fn fixture_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../core-geo/tests/fixtures/pueblo-inventado.osm.pbf")
}

fn catalog_json() -> String {
    r#"{
      "type": "FeatureCollection",
      "features": [
        {
          "type": "Feature",
          "properties": {
            "id": "test-region",
            "parent": "spain",
            "name": "Test Region",
            "urls": {"pbf": "https://example.org/test-region-latest.osm.pbf"}
          },
          "geometry": {
            "type": "Polygon",
            "coordinates": [[
              [-6.05, 40.15], [-5.45, 40.15], [-5.45, 40.22], [-6.05, 40.22], [-6.05, 40.15]
            ]]
          }
        }
      ]
    }"#
    .to_string()
}

fn req(out_dir: PathBuf) -> BuildRequest {
    BuildRequest {
        slug: "fixture_region".to_string(),
        display_name: "Fixture Region".to_string(),
        mode: TrackModeSpec::FreeRoam {
            polygon: Vec::new(),
        },
        profile: ResourceProfile::Fast,
        sim: SimTarget::AssettoCorsa,
        bbox: BBOX,
        out_dir,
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
    }
}

#[test]
fn missing_osm_data_is_a_typed_error_and_a_downloaded_region_is_used_offline() {
    let cache = tempfile::tempdir().unwrap();
    std::env::set_var("TERRACORSA_CACHE_DIR", cache.path());
    let regions_dir = cache.path().join("regions");
    fs::create_dir_all(&regions_dir).unwrap();
    fs::write(regions_dir.join("index-v1.json"), catalog_json()).unwrap();
    fs::write(
        regions_dir.join("sizes.json"),
        r#"{"regions":{"test-region":{"url":"https://example.org/test-region-latest.osm.pbf","bytes":48203117,"checked_unix":0}}}"#,
    )
    .unwrap();

    let out_dir = std::env::temp_dir().join(format!(
        "terracorsa_regions_pipeline_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&out_dir);
    let request = req(out_dir.clone());

    // 1. No region, no Overpass cache and no network: a typed error with a download suggestion,
    //    never a silent synthetic scene.
    let error = PipelineRunner::build_with_source(&request, OsmSource::Real)
        .expect_err("build must fail without OSM data");
    match &error {
        PipelineError::Geo(GeoError::NoOsmData {
            region: Some(suggestion),
        }) => {
            assert_eq!(suggestion.id, "test-region");
            assert_eq!(suggestion.name, "Test Region");
            assert_eq!(suggestion.size_bytes, Some(48203117));
        }
        other => panic!("expected GeoError::NoOsmData with a suggestion, got {other:?}"),
    }
    let message = error.to_string();
    assert!(
        message.contains("test-region") && message.contains("regions download"),
        "the error must point at the download command: {message}"
    );
    assert!(
        message.contains("45 MB"),
        "the suggestion must carry the extract size: {message}"
    );
    assert!(!out_dir.exists(), "a failed build must not create output");

    // 2. Import the invented village as a downloaded region and chunk it.
    let store = RegionStore::from_cache_dir(cache.path());
    let mut catalog = RegionCatalog::new(cache.path());
    assert!(catalog.load().unwrap());
    let region = catalog
        .get("test-region")
        .expect("catalog region")
        .clone();
    store.write_region_meta(&region).unwrap();
    fs::copy(fixture_path(), store.pbf_path(&region.id)).unwrap();
    let mut state = RegionState::downloading(&region.id);
    state.status = RegionStatus::Ready;
    state.data_date = Some("2026-09-03".to_string());
    store.write_state(&state).unwrap();
    store
        .chunk_pbf(
            &region.id,
            &store.pbf_path(&region.id),
            ChunkOptions::default(),
        )
        .unwrap();

    let bbox = BoundingBox::new(BBOX[0], BBOX[1], BBOX[2], BBOX[3]).unwrap();
    let proj = LocalProjection::new((BBOX[0] + BBOX[2]) / 2.0, (BBOX[1] + BBOX[3]) / 2.0).unwrap();
    let expected_names: HashSet<String> = store
        .query_bbox(&region.id, &bbox, &proj)
        .unwrap()
        .data
        .ways
        .iter()
        .filter_map(|way| way.name.clone())
        .collect();
    assert!(
        !expected_names.is_empty(),
        "the fixture must carry street names"
    );
    assert!(
        store.region_covering(&bbox).is_some(),
        "the chunked region must be discoverable offline"
    );

    // 3. Offline build without a cached DEM and without permission to flatten: a typed error
    //    naming the provider, never a flat track the user did not ask for.
    let error = PipelineRunner::build_with_source(&request, OsmSource::Real)
        .expect_err("a build without elevation data must fail");
    match &error {
        PipelineError::Geo(GeoError::NoElevationData { provider, reason }) => {
            assert!(
                provider.to_lowercase().contains("ign"),
                "the error must name the elevation provider that was due: {provider}"
            );
            assert!(!reason.is_empty(), "the error must say why the DEM failed");
        }
        other => panic!("expected GeoError::NoElevationData, got {other:?}"),
    }
    let message = error.to_string();
    assert!(
        message.contains("--allow-flat"),
        "the error must tell the user how to build flat on purpose: {message}"
    );
    assert!(!out_dir.exists(), "a failed build must not create output");

    // 4. Flat terrain only when the request says so, and the track says so in its README.
    let mut request = request;
    request.allow_flat_terrain = true;

    let summary = PipelineRunner::build_with_source(&request, OsmSource::Real)
        .expect("offline build from a downloaded region must succeed");
    assert!(summary.building_count > 0, "expected real buildings");
    assert!(
        !summary.preview.driveable_roads.is_empty(),
        "expected real drivable roads"
    );
    assert!(
        summary
            .preview
            .driveable_roads
            .iter()
            .any(|road| expected_names.contains(&road.name)),
        "the build must use the region's streets; got {:?}",
        summary
            .preview
            .driveable_roads
            .iter()
            .map(|road| &road.name)
            .collect::<Vec<_>>()
    );
    assert!(
        summary
            .warnings
            .iter()
            .all(|warning| !warning.to_lowercase().contains("synthetic")),
        "no synthetic scene may be used: {:?}",
        summary.warnings
    );
    assert!(
        !summary.preview.textures.iter().any(|t| t.contains("ortho")),
        "no orthophoto was cached yet, so the terrain must not claim one: {:?}",
        summary.preview.textures
    );
    assert!(
        summary
            .warnings
            .iter()
            .any(|warning| warning.contains("Foto aérea no disponible")),
        "without a cached orthophoto the user must be told the terrain has none: {:?}",
        summary.warnings
    );
    let ortho = summary
        .ortho
        .as_ref()
        .expect("the failed photo must reach the app as a structured summary");
    assert!(!ortho.available);
    let failure = ortho
        .failure
        .as_ref()
        .expect("a failed photo carries its reason");
    assert_eq!(failure.provider, "IGN");
    assert_eq!(failure.kind, terracorsa_core_geo::OrthoFailureKind::Network);
    assert_eq!(
        failure.attempts, 1,
        "offline builds never wait between attempts"
    );

    // The journal tells every step with its time, its source and its result.
    let journal = &summary.log;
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
    }
    for stage in [
        "Inicio",
        "OSM",
        "Relieve",
        "Foto aérea",
        "Solver",
        "Mallas",
        "Texturas",
        "Escritura",
        "Fin",
    ] {
        assert!(
            journal.iter().any(|entry| entry.stage == stage),
            "the journal must record {stage}: {journal:?}"
        );
    }
    assert!(journal
        .iter()
        .any(|entry| entry.stage == "OSM" && entry.source == "región descargada"));
    assert!(journal.iter().any(
        |entry| entry.stage == "Foto aérea" && entry.source == "caché de disco (sin conexión)"
    ));
    assert!(journal
        .iter()
        .any(|entry| entry.stage == "Relieve" && entry.source == "sin datos"));
    assert!(
        summary
            .warnings
            .iter()
            .any(|warning| warning.contains("flat ground") && warning.contains("request")),
        "the flat ground was the user's choice and the build must say so: {:?}",
        summary.warnings
    );
    let readme = fs::read_to_string(out_dir.join("README_TRACK.txt")).expect("README_TRACK.txt");
    assert!(
        readme.to_lowercase().contains("flat"),
        "a flat track must say so in its README_TRACK.txt:\n{readme}"
    );
    let attribution = fs::read_to_string(out_dir.join("ATTRIBUTION.txt")).expect("ATTRIBUTION.txt");
    assert!(
        attribution.contains("OpenStreetMap"),
        "the OSM notice must stay in ATTRIBUTION.txt:\n{attribution}"
    );
    assert!(
        attribution.contains("Geofabrik"),
        "OSM data served from a downloaded Geofabrik region must credit the extract:\n{attribution}"
    );

    // 5. An orthophoto already in the global-tile disk cache is used offline instead of falling
    //    back to procedural shading: the aerial photo of a tile is not ignored just because we
    //    are offline.
    let tile_cache = OrthoDiskCache::new(cache.path(), None);
    let tile_png = solid_png(1024, [80, 120, 70]);
    let plans = terracorsa_pipeline::plan_box_terrain_tiles(&bbox, 600.0, &[]);
    let tiles = terracorsa_pipeline::plan_ortho_grid_tiles(&plans);
    assert!(!tiles.is_empty(), "el plan tiene que pedir alguna tesela global");
    for tile in &tiles {
        let key = tile.cache_key(terracorsa_core_geo::PNOA_CACHE_TAG, 1024);
        tile_cache.put(&key, &tile_png).unwrap();
    }

    let summary = PipelineRunner::build_with_source(&request, OsmSource::Real)
        .expect("offline build with a cached per-tile orthophoto must succeed");
    assert!(
        summary
            .preview
            .textures
            .iter()
            .any(|t| t.starts_with("terrain_r")),
        "the cached per-tile orthophoto must reach the terrain texture: {:?}",
        summary.preview.textures
    );
    assert!(
        summary
            .warnings
            .iter()
            .all(|warning| !warning.contains("Orthophoto (PNOA) unavailable")),
        "a cached orthophoto is available, so there is nothing to warn about: {:?}",
        summary.warnings
    );

    // 6. A region chunked with an older filter is called out, with the re-chunk command, instead of
    //    quietly serving cells that may miss what the current query keeps.
    let mut stale_state = store
        .read_state("test-region")
        .expect("region state.json");
    stale_state.filter_version = 0;
    store.write_state(&stale_state).unwrap();

    let summary = PipelineRunner::build_with_source(&request, OsmSource::Real)
        .expect("an old-filter region must still build, with a warning");
    assert!(
        summary
            .warnings
            .iter()
            .any(|warning| warning.contains("filtro antiguo")
                && warning.contains("regions rechunk test-region")),
        "an old-filter region must be reported with the re-chunk command: {:?}",
        summary.warnings
    );

    let _ = fs::remove_dir_all(&out_dir);
    std::env::remove_var("TERRACORSA_CACHE_DIR");
}

#[test]
fn the_suggestion_names_the_villages_around_the_ends_even_outside_the_corridor() {
    // The route is snapped on a corridor about a kilometre wide; the villages that name the ends
    // of the card sit outside it, so the corridor data alone left the suggestion with the road.
    let cache = tempfile::tempdir().unwrap();
    let store = RegionStore::from_cache_dir(cache.path());
    let region = synthetic_region();
    store.write_region_meta(&region).unwrap();
    write_extract(
        &store.pbf_path(&region.id),
        &[
            Node {
                id: 10,
                lat: 40.0,
                lon: -5.9,
                tags: Vec::new(),
            },
            Node {
                id: 11,
                lat: 40.1,
                lon: -5.9,
                tags: Vec::new(),
            },
            Node {
                id: 12,
                lat: 40.2,
                lon: -5.9,
                tags: Vec::new(),
            },
            Node {
                id: 20,
                lat: 40.0005,
                lon: -5.9005,
                tags: vec![("place", "village"), ("name", "Aldea Norte")],
            },
            Node {
                id: 21,
                lat: 40.19,
                lon: -5.92,
                tags: vec![("place", "village"), ("name", "Aldea Sur")],
            },
        ],
        &[Way {
            id: 1,
            refs: vec![10, 11, 12],
            tags: vec![("highway", "primary"), ("ref", "CM-1000")],
        }],
    );
    let mut state = RegionState::downloading(&region.id);
    state.status = RegionStatus::Ready;
    state.data_date = Some("2026-09-03".to_string());
    store.write_state(&state).unwrap();
    store
        .chunk_pbf(&region.id, &store.pbf_path(&region.id), ChunkOptions::default())
        .unwrap();

    let proj = LocalProjection::new(40.1, -5.9).unwrap();
    let route: Vec<Point2> = [(40.0, -5.9), (40.2, -5.9)]
        .iter()
        .map(|&(lat, lon)| {
            let point = proj.project(lat, lon);
            Point2::new(point[0], point[1])
        })
        .collect();

    // The corridor the route is snapped on (the waypoints plus 450 m) never carried the far one.
    let corridor = BoundingBox::new(39.99595, -5.90405, 40.20405, -5.89595).unwrap();
    let mut osm = store.query_bbox(&region.id, &corridor, &proj).unwrap().data;
    let corridor_names: HashSet<String> = osm
        .nodes
        .values()
        .filter_map(|node| node.tags.get("name").cloned())
        .collect();
    assert!(
        corridor_names.contains("Aldea Norte"),
        "the village at the first end is inside the corridor: {corridor_names:?}"
    );
    assert!(
        !corridor_names.contains("Aldea Sur"),
        "the far village is 2 km away, outside the corridor: {corridor_names:?}"
    );
    assert_eq!(
        suggest_track_name(&osm, &route),
        Some("CM-1000 · Aldea Norte".to_string()),
        "without the villages around the ends the far one is missing"
    );

    // Read from the region on their own box, both villagers name the track.
    for node in settlements_near_ends(&store, &proj, &route) {
        osm.nodes.entry(node.id).or_insert(node);
    }
    assert_eq!(
        suggest_track_name(&osm, &route),
        Some("CM-1000 · Aldea Norte – Aldea Sur".to_string())
    );
}

fn synthetic_region() -> terracorsa_core_geo::providers::regions::RegionInfo {
    use terracorsa_core_geo::providers::regions::{RegionGeometry, RegionPolygon, RegionInfo};
    RegionInfo {
        id: "comarca-de-prueba".to_string(),
        parent: None,
        name: "Comarca de prueba".to_string(),
        pbf_url: "https://example.org/comarca-de-prueba-latest.osm.pbf".to_string(),
        updates_url: None,
        geometry: RegionGeometry {
            polygons: vec![RegionPolygon {
                rings: vec![vec![
                    [-6.05, 39.95],
                    [-5.75, 39.95],
                    [-5.75, 40.25],
                    [-6.05, 40.25],
                    [-6.05, 39.95],
                ]],
            }],
        },
    }
}

/// PNG liso del tamaño que pide la tesela.
fn solid_png(size: u32, rgb: [u8; 3]) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, size, size);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        let mut pixels = Vec::with_capacity((size * size * 3) as usize);
        for _ in 0..(size * size) {
            pixels.extend_from_slice(&rgb);
        }
        writer.write_image_data(&pixels).expect("png data");
    }
    out
}
