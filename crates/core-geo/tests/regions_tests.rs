// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Offline region chunking and querying, against the extract of an invented village.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use terracorsa_core_geo::providers::regions::way_is_interesting;
use terracorsa_core_geo::providers::regions::{
    region_filter_signature, ChunkOptions, RegionGeometry, RegionInfo, RegionPolygon, RegionState,
    RegionStatus, RegionStore, REGION_FILTER_SIGNATURE, REGION_FILTER_VERSION,
};
use terracorsa_core_geo::{BoundingBox, LocalProjection};

const FIXTURE_BBOX: [f64; 4] = [40.1910, -5.5400, 40.1960, -5.5330];

fn fixture_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/pueblo-inventado.osm.pbf")
}

fn bbox(min_lat: f64, min_lon: f64, max_lat: f64, max_lon: f64) -> BoundingBox {
    BoundingBox::new(min_lat, min_lon, max_lat, max_lon).unwrap()
}

fn fixture_region() -> RegionInfo {
    fixture_region_named("fixture")
}

fn fixture_region_named(id: &str) -> RegionInfo {
    let [min_lat, min_lon, max_lat, max_lon] = FIXTURE_BBOX;
    RegionInfo {
        id: id.to_string(),
        parent: Some("test-region".to_string()),
        name: format!("Fixture {id}"),
        pbf_url: "https://example.org/fixture-latest.osm.pbf".to_string(),
        updates_url: None,
        geometry: RegionGeometry {
            polygons: vec![RegionPolygon {
                rings: vec![vec![
                    [min_lon, min_lat],
                    [max_lon, min_lat],
                    [max_lon, max_lat],
                    [min_lon, max_lat],
                    [min_lon, min_lat],
                ]],
            }],
        },
    }
}

struct ScannedWay {
    id: i64,
    points: Vec<[f64; 2]>,
    tags: HashMap<String, String>,
}

/// Independent pass over the fixture with `osmpbf`, used as the reference count.
fn scan_fixture() -> Vec<ScannedWay> {
    let path = fixture_path();
    let mut ways = Vec::new();
    let mut needed: HashSet<i64> = HashSet::new();
    osmpbf::ElementReader::from_path(&path)
        .unwrap()
        .for_each(|element| {
            if let osmpbf::Element::Way(way) = element {
                let tags: HashMap<String, String> = way
                    .tags()
                    .map(|(key, value)| (key.to_string(), value.to_string()))
                    .collect();
                if way_is_interesting(&tags) {
                    let refs: Vec<i64> = way.refs().collect();
                    needed.extend(refs.iter().copied());
                    ways.push((way.id(), refs, tags));
                }
            }
        })
        .unwrap();

    let mut coords: HashMap<i64, [f64; 2]> = HashMap::new();
    osmpbf::ElementReader::from_path(&path)
        .unwrap()
        .for_each(|element| {
            let (id, lat, lon) = match element {
                osmpbf::Element::Node(node) => (node.id(), node.lat(), node.lon()),
                osmpbf::Element::DenseNode(node) => (node.id(), node.lat(), node.lon()),
                _ => return,
            };
            if needed.contains(&id) {
                coords.insert(id, [lon, lat]);
            }
        })
        .unwrap();

    ways.into_iter()
        .filter_map(|(id, refs, tags)| {
            let points: Vec<[f64; 2]> = refs
                .iter()
                .filter_map(|node_id| coords.get(node_id).copied())
                .collect();
            (points.len() >= 2).then_some(ScannedWay { id, points, tags })
        })
        .collect()
}

fn intersects(points: &[[f64; 2]], query: &BoundingBox) -> bool {
    let mut min_lon = f64::INFINITY;
    let mut min_lat = f64::INFINITY;
    let mut max_lon = f64::NEG_INFINITY;
    let mut max_lat = f64::NEG_INFINITY;
    for point in points {
        min_lon = min_lon.min(point[0]);
        min_lat = min_lat.min(point[1]);
        max_lon = max_lon.max(point[0]);
        max_lat = max_lat.max(point[1]);
    }
    min_lon <= query.max_lon
        && max_lon >= query.min_lon
        && min_lat <= query.max_lat
        && max_lat >= query.min_lat
}

fn chunked_store(options: ChunkOptions) -> (tempfile::TempDir, RegionStore) {
    let dir = tempfile::tempdir().unwrap();
    let store = RegionStore::new(dir.path().join("regions"));
    let region = fixture_region();
    store.write_region_meta(&region).unwrap();
    let mut state = RegionState::downloading(&region.id);
    state.status = RegionStatus::Ready;
    state.data_date = Some("2026-09-03".to_string());
    store.write_state(&state).unwrap();
    store
        .chunk_pbf(&region.id, &fixture_path(), options)
        .unwrap();
    (dir, store)
}

#[test]
fn two_queries_of_the_same_box_list_the_ways_in_the_same_order() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let [min_lat, min_lon, max_lat, max_lon] = FIXTURE_BBOX;
    let query = bbox(min_lat - 1e-6, min_lon - 1e-6, max_lat + 1e-6, max_lon + 1e-6);
    let proj = LocalProjection::new(
        (min_lat + max_lat) / 2.0,
        (min_lon + max_lon) / 2.0,
    )
    .unwrap();

    let ids = |ways: &[terracorsa_core_geo::RoadWay]| -> Vec<i64> {
        ways.iter().map(|way| way.id).collect()
    };
    let first = store.query_bbox("fixture", &query, &proj).unwrap();
    let second = store.query_bbox("fixture", &query, &proj).unwrap();
    assert!(
        first.data.ways.len() > 20,
        "the fixture must answer with enough ways, got {}",
        first.data.ways.len()
    );
    assert_eq!(
        ids(&first.data.ways),
        ids(&second.data.ways),
        "dos consultas iguales devolvieron las vías en otro orden: el orden de las vías de la \
         región acabará decidiendo el de las aristas del grafo y el de las mallas del .kn5"
    );
}

#[test]
fn chunked_fixture_query_returns_the_same_ways_and_buildings_as_a_direct_scan() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let query = bbox(40.1920, -5.5390, 40.1950, -5.5340);
    let center = (
        (query.min_lat + query.max_lat) / 2.0,
        (query.min_lon + query.max_lon) / 2.0,
    );
    let proj = LocalProjection::new(center.0, center.1).unwrap();

    let outcome = store.query_bbox("fixture", &query, &proj).unwrap();

    let scanned = scan_fixture();
    let expected_roads: HashSet<i64> = scanned
        .iter()
        .filter(|way| intersects(&way.points, &query))
        .filter(|way| way.tags.contains_key("highway"))
        .map(|way| way.id)
        .collect();
    let expected_buildings: HashSet<i64> = scanned
        .iter()
        .filter(|way| intersects(&way.points, &query))
        .filter(|way| !way.tags.contains_key("highway"))
        .filter(|way| {
            way.tags.contains_key("building")
                || matches!(
                    way.tags.get("historic").map(String::as_str),
                    Some("castle" | "fort" | "tower" | "citywalls" | "ruins")
                )
        })
        .map(|way| way.id)
        .collect();

    let got_roads: HashSet<i64> = outcome.data.ways.iter().map(|way| way.id).collect();
    let got_buildings: HashSet<i64> = outcome.data.buildings.iter().map(|b| b.id).collect();

    assert!(!expected_roads.is_empty(), "the fixture must contain roads");
    assert!(
        !expected_buildings.is_empty(),
        "the fixture must contain buildings"
    );
    let extra_roads: Vec<&i64> = got_roads.difference(&expected_roads).collect();
    let missing_roads: Vec<&i64> = expected_roads.difference(&got_roads).collect();
    assert!(
        extra_roads.is_empty() && missing_roads.is_empty(),
        "roads differ: extra={extra_roads:?} missing={missing_roads:?}"
    );
    let extra_buildings: Vec<&i64> = got_buildings.difference(&expected_buildings).collect();
    let missing_buildings: Vec<&i64> = expected_buildings.difference(&got_buildings).collect();
    assert!(
        extra_buildings.is_empty() && missing_buildings.is_empty(),
        "buildings differ: extra={extra_buildings:?} missing={missing_buildings:?}"
    );
    assert_eq!(
        outcome.data.ways.len(),
        got_roads.len(),
        "a way must not appear twice after merging cells"
    );
    assert_eq!(outcome.data.buildings.len(), got_buildings.len());
    assert!(outcome.cache_hit);
    assert_eq!(outcome.source, "region:fixture (datos del 2026-09-03)");
}

#[test]
fn a_way_spanning_two_cells_is_stored_in_both_and_returned_once() {
    let options = ChunkOptions {
        cell_size_deg: 0.001,
    };
    let (_dir, store) = chunked_store(options);
    let stats = store.chunk_pbf("fixture", &fixture_path(), options).unwrap();
    assert!(
        stats.cells > 1,
        "expected several cells, got {}",
        stats.cells
    );

    let scanned = scan_fixture();
    let crossing = scanned
        .iter()
        .find(|way| {
            let min_lon = way
                .points
                .iter()
                .map(|p| p[0])
                .fold(f64::INFINITY, f64::min);
            let max_lon = way
                .points
                .iter()
                .map(|p| p[0])
                .fold(f64::NEG_INFINITY, f64::max);
            (min_lon / 0.001).floor() != (max_lon / 0.001).floor()
        })
        .expect("the fixture must have a way crossing a 0.001 deg cell boundary");

    let min_lon = crossing
        .points
        .iter()
        .map(|p| p[0])
        .fold(f64::INFINITY, f64::min);
    let max_lon = crossing
        .points
        .iter()
        .map(|p| p[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let min_lat = crossing
        .points
        .iter()
        .map(|p| p[1])
        .fold(f64::INFINITY, f64::min);
    let max_lat = crossing
        .points
        .iter()
        .map(|p| p[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let query = bbox(
        min_lat - 1e-6,
        min_lon - 1e-6,
        max_lat + 1e-6,
        max_lon + 1e-6,
    );
    let proj = LocalProjection::new((min_lat + max_lat) / 2.0, (min_lon + max_lon) / 2.0).unwrap();

    let outcome = store.query_bbox("fixture", &query, &proj).unwrap();
    let occurrences = outcome
        .data
        .ways
        .iter()
        .filter(|way| way.id == crossing.id)
        .count();
    assert_eq!(
        occurrences, 1,
        "way {} must appear exactly once, got {occurrences}",
        crossing.id
    );
}

#[test]
fn rechunking_replaces_the_cells_of_the_old_filter_and_leaves_no_copies_behind() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let cells = store.cells_dir("fixture");
    let before = store.cells_usage("fixture").0;

    // A cell of the previous filter that the new pass would not write.
    let stale = cells.join("0_0.json.gz");
    std::fs::write(&stale, b"celda vieja").unwrap();

    let stats = store
        .chunk_pbf("fixture", &fixture_path(), ChunkOptions::default())
        .unwrap();

    assert_eq!(stats.cells, before, "the same extract chunks the same");
    assert!(
        !stale.exists(),
        "the cells of the old filter must be gone once the new pass succeeded"
    );
    assert!(
        !store.region_dir("fixture").join("cells.old").exists(),
        "the swap has to take its copy away"
    );
    assert!(
        !store.region_dir("fixture").join("cells.tmp").exists(),
        "the temporary folder of the pass has to be gone"
    );
}

#[test]
fn a_failed_rechunk_keeps_the_cells_the_region_had() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let [min_lat, min_lon, max_lat, max_lon] = FIXTURE_BBOX;
    let query = bbox(min_lat - 1e-6, min_lon - 1e-6, max_lat + 1e-6, max_lon + 1e-6);
    let proj = LocalProjection::new(
        (min_lat + max_lat) / 2.0,
        (min_lon + max_lon) / 2.0,
    )
    .unwrap();
    let ways_before = store.query_bbox("fixture", &query, &proj).unwrap().data.ways.len();

    // An extract that cannot be read: the pass gives up before it touches the cells folder.
    let bogus = std::env::temp_dir().join(format!("extracto-roto-{}.osm.pbf", std::process::id()));
    std::fs::write(&bogus, b"esto no es un pbf").unwrap();
    let error = store
        .chunk_pbf("fixture", &bogus, ChunkOptions::default())
        .unwrap_err();
    let _ = std::fs::remove_file(&bogus);
    assert!(
        !error.to_string().is_empty(),
        "a broken extract has to fail the pass"
    );

    let ways_after = store.query_bbox("fixture", &query, &proj).unwrap().data.ways.len();
    assert_eq!(
        ways_after, ways_before,
        "a failed pass must leave the region with the cells it had, never empty"
    );
}

#[test]
fn region_covering_finds_the_chunked_region_offline() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let inside = bbox(40.1920, -5.5390, 40.1950, -5.5340);
    let outside = bbox(40.0, -3.0, 40.01, -2.99);

    let found = store
        .region_covering(&inside)
        .expect("region must be found");
    assert_eq!(found.0.id, "fixture");
    assert_eq!(found.1.status, RegionStatus::Ready);
    assert!(store.region_covering(&outside).is_none());
}

#[test]
fn two_downloaded_neighbours_merge_without_duplicate_ways() {
    let dir = tempfile::tempdir().unwrap();
    let store = RegionStore::new(dir.path().join("regions"));
    for id in ["west", "east"] {
        let region = fixture_region_named(id);
        store.write_region_meta(&region).unwrap();
        let mut state = RegionState::downloading(id);
        state.status = RegionStatus::Ready;
        state.data_date = Some("2026-09-03".to_string());
        store.write_state(&state).unwrap();
        store
            .chunk_pbf(id, &fixture_path(), ChunkOptions::default())
            .unwrap();
    }

    let query = bbox(40.1920, -5.5390, 40.1950, -5.5340);
    let proj = LocalProjection::new(40.1935, -5.5365).unwrap();

    let covering = store.regions_covering(&query);
    assert_eq!(
        covering
            .iter()
            .map(|(meta, _)| meta.id.as_str())
            .collect::<Vec<_>>(),
        vec!["east", "west"],
        "both downloaded neighbours must be used as sources"
    );

    let ids: Vec<String> = covering.into_iter().map(|(meta, _)| meta.id).collect();
    let merged = store.query_bbox_many(&ids, &query, &proj).unwrap();
    let single = store.query_bbox("west", &query, &proj).unwrap();

    assert_eq!(
        merged.data.ways.len(),
        single.data.ways.len(),
        "the same way must not be counted twice when both regions hold it"
    );
    let unique: HashSet<i64> = merged.data.ways.iter().map(|way| way.id).collect();
    assert_eq!(unique.len(), merged.data.ways.len());
    assert!(merged.data.ways.len() == single.data.ways.len());
    assert_eq!(merged.data.buildings.len(), single.data.buildings.len());
    assert!(
        merged.source.starts_with("region:east+west"),
        "{}",
        merged.source
    );
}

#[test]
fn an_installed_child_hides_its_installed_parent() {
    let dir = tempfile::tempdir().unwrap();
    let store = RegionStore::new(dir.path().join("regions"));
    let mut parent = fixture_region_named("parent");
    parent.parent = None;
    let mut child = fixture_region_named("child");
    child.parent = Some("parent".to_string());
    for region in [&parent, &child] {
        store.write_region_meta(region).unwrap();
        let mut state = RegionState::downloading(&region.id);
        state.status = RegionStatus::Ready;
        store.write_state(&state).unwrap();
        store
            .chunk_pbf(&region.id, &fixture_path(), ChunkOptions::default())
            .unwrap();
    }

    let query = bbox(40.1920, -5.5390, 40.1950, -5.5340);
    let covering = store.regions_covering(&query);
    assert_eq!(
        covering.iter().map(|(meta, _)| meta.id.as_str()).collect::<Vec<_>>(),
        vec!["child"],
        "the child extract already contains the parent's data"
    );
}

#[test]
fn remove_deletes_the_region_folder_and_reports_the_bytes_freed() {
    let (dir, store) = chunked_store(ChunkOptions::default());
    let region_dir = store.region_dir("fixture");
    assert!(region_dir.is_dir(), "expected the fixture region to exist");
    let expected: u64 = std::fs::read_dir(&region_dir)
        .unwrap()
        .flatten()
        .map(|entry| {
            let meta = entry.metadata().unwrap();
            if meta.is_dir() {
                std::fs::read_dir(entry.path())
                    .unwrap()
                    .flatten()
                    .map(|inner| inner.metadata().unwrap().len())
                    .sum::<u64>()
            } else {
                meta.len()
            }
        })
        .sum();

    let freed = store
        .remove("fixture")
        .expect("removing a downloaded region must work");
    assert_eq!(freed, expected, "freed bytes must match what was on disk");
    assert!(!region_dir.exists(), "region folder must be gone");
    assert!(
        store.installed_ids().is_empty(),
        "no region should be left installed"
    );
    assert_eq!(
        store
            .remove("fixture")
            .expect("removing a missing region is a no-op"),
        0
    );
    drop(dir);
}

#[test]
fn catalog_record_size_caches_a_measured_size_without_any_request() {
    use terracorsa_core_geo::providers::http::MockHttpTransport;
    use terracorsa_core_geo::providers::regions::RegionCatalog;

    let dir = tempfile::tempdir().unwrap();
    let index = serde_json::json!({
        "type": "FeatureCollection",
        "features": [{
            "type": "Feature",
            "properties": {
                "id": "la-rioja",
                "name": "La Rioja",
                "urls": { "pbf": "https://example.org/la-rioja-latest.osm.pbf" }
            },
            "geometry": {
                "type": "Polygon",
                "coordinates": [[[-3.0, 41.9], [-1.6, 41.9], [-1.6, 42.6], [-3.0, 42.6], [-3.0, 41.9]]]
            }
        }]
    })
    .to_string();
    let transport = MockHttpTransport::new();
    transport.push_response("https://download.geofabrik.de/index-v1.json", 200, index);

    let mut catalog = RegionCatalog::new(dir.path());
    catalog
        .refresh(&transport)
        .expect("index refresh must parse");
    assert_eq!(catalog.size_bytes("la-rioja"), None);

    catalog
        .record_size("la-rioja", 13_900_000)
        .expect("recording a measured size must persist it");
    assert_eq!(catalog.size_bytes("la-rioja"), Some(13_900_000));
    let requests_after_record = transport.recorded_requests().len();

    let mut reloaded = RegionCatalog::new(dir.path());
    assert!(reloaded.load().unwrap(), "cached index must load");
    assert_eq!(
        reloaded.size_bytes("la-rioja"),
        Some(13_900_000),
        "the recorded size must survive a reload"
    );
    assert_eq!(
        transport.recorded_requests().len(),
        requests_after_record,
        "record_size must not issue any HTTP request"
    );
}

#[test]
fn human_bytes_keeps_one_decimal_for_small_extracts() {
    use terracorsa_core_geo::providers::regions::human_bytes;

    assert_eq!(human_bytes(14_581_590), "13,9 MB");
    assert_eq!(human_bytes(96_500_000), "92 MB");
    assert_eq!(human_bytes(1_500_000_000), "1,4 GB");
}

#[test]
fn chunking_records_the_filter_version_and_signature_in_state_json() {
    let (_dir, store) = chunked_store(ChunkOptions::default());
    let state = store.read_state("fixture").expect("state.json");
    assert_eq!(
        state.filter_version, REGION_FILTER_VERSION,
        "the cells must record the filter they were built with"
    );
    assert_eq!(
        state.filter_signature.as_deref(),
        Some(REGION_FILTER_SIGNATURE),
        "the cells must record the filter fingerprint"
    );
    assert!(!state.is_chunk_filter_stale());
}

#[test]
fn a_state_json_without_filter_version_is_reported_as_stale() {
    // What a region chunked before the filter had a version looks like on disk.
    let dir = tempfile::tempdir().unwrap();
    let store = RegionStore::new(dir.path().join("regions"));
    let region_dir = store.region_dir("fixture");
    std::fs::create_dir_all(&region_dir).unwrap();
    std::fs::write(
        store.state_path("fixture"),
        r#"{"id":"fixture","status":"ready","cells":12}"#,
    )
    .unwrap();

    let state = store.read_state("fixture").expect("state.json");
    assert_eq!(state.filter_version, 0);
    assert!(
        state.is_chunk_filter_stale(),
        "a region chunked with the old filter must be flagged for re-chunking"
    );
}

#[test]
fn the_chunk_filter_can_only_change_together_with_its_version() {
    let signature = region_filter_signature();
    assert_eq!(
        signature, REGION_FILTER_SIGNATURE,
        "El filtro de troceado cambió (OverpassClient::build_query, way_is_interesting o \
         node_is_interesting): sube REGION_FILTER_VERSION (ahora {REGION_FILTER_VERSION}) y pon \
         REGION_FILTER_SIGNATURE = \"{signature}\". Las regiones ya troceadas se avisarán como \
         antiguas y se podrán volver a trocear sin descargarlas."
    );
}

#[test]
fn the_region_filter_keeps_the_rings_the_pipeline_paves() {
    // A car park and a square are authored polygons the mesher paves, so a region chunked
    // without them would silently lose them: both have to pass the way filter the store uses.
    for (key, value) in [
        ("amenity", "parking"),
        ("place", "square"),
        ("area:highway", "pedestrian"),
    ] {
        let tags = HashMap::from([(key.to_string(), value.to_string())]);
        assert!(
            way_is_interesting(&tags),
            "`{key}={value}` is a paved area the pipeline uses: the chunk filter must keep it"
        );
    }
}

#[test]
fn the_region_filter_keeps_the_settlement_outlines() {
    // A village drawn as an outline instead of a node names the card, so the chunk filter has to
    // keep it; a plaza or a plot of land is not a settlement and is read as its own thing.
    for value in ["city", "town", "village", "hamlet", "municipality"] {
        let tags = HashMap::from([
            ("place".to_string(), value.to_string()),
            ("name".to_string(), "Pueblo Ejemplo".to_string()),
        ]);
        assert!(
            way_is_interesting(&tags),
            "`place={value}` is a settlement outline: the chunk filter must keep it"
        );
    }
}

/// Writes one cell of a region by hand, with the elements a chunk of the filter would hold.
fn write_cell(cache: &Path, id: &str, lat: f64, lon: f64, elements: serde_json::Value) -> RegionStore {
    use flate2::write::GzEncoder;
    use flate2::Compression;
    use std::io::Write;

    let store = RegionStore::new(cache.join("regions"));
    let region = fixture_region_named(id);
    store.write_region_meta(&region).unwrap();
    let mut state = RegionState::downloading(id);
    state.status = RegionStatus::Ready;
    store.write_state(&state).unwrap();
    let cells = store.cells_dir(id);
    std::fs::create_dir_all(&cells).unwrap();
    std::fs::write(
        cells.join("manifest.json"),
        r#"{"cell_size_deg": 0.05, "cell_count": 1}"#,
    )
    .unwrap();
    let cell_x = (lon / 0.05).floor() as i32;
    let cell_y = (lat / 0.05).floor() as i32;
    let mut encoder = GzEncoder::new(Vec::new(), Compression::fast());
    encoder
        .write_all(serde_json::json!({ "elements": elements }).to_string().as_bytes())
        .unwrap();
    std::fs::write(
        cells.join(format!("{cell_x}_{cell_y}.json.gz")),
        encoder.finish().unwrap(),
    )
    .unwrap();
    store
}

#[test]
fn a_settlement_drawn_as_an_outline_is_named_by_its_centre_without_a_node() {
    let dir = tempfile::tempdir().unwrap();
    let (lat, lon) = (40.1935, -5.5365);
    let ring = [
        (lon - 0.001, lat - 0.001),
        (lon + 0.001, lat - 0.001),
        (lon + 0.001, lat + 0.001),
        (lon - 0.001, lat + 0.001),
    ];
    let elements = serde_json::json!([
        {"type": "node", "id": 1, "lat": ring[0].1, "lon": ring[0].0},
        {"type": "node", "id": 2, "lat": ring[1].1, "lon": ring[1].0},
        {"type": "node", "id": 3, "lat": ring[2].1, "lon": ring[2].0},
        {"type": "node", "id": 4, "lat": ring[3].1, "lon": ring[3].0},
        {
            "type": "way",
            "id": 700,
            "nodes": [1, 2, 3, 4, 1],
            "tags": {"place": "village", "name": "Pueblo Ejemplo"},
        },
    ]);
    let store = write_cell(dir.path(), "fixture", lat, lon, elements);
    let [min_lat, min_lon, max_lat, max_lon] = FIXTURE_BBOX;
    let query = bbox(min_lat, min_lon, max_lat, max_lon);
    let proj = LocalProjection::new(lat, lon).unwrap();

    let areas = store.place_areas(&query, &proj);

    assert_eq!(areas.len(), 1, "{areas:?}");
    assert_eq!(areas[0].id, 700);
    assert_eq!(areas[0].kind, "village");
    assert_eq!(areas[0].name, "Pueblo Ejemplo");
    let [x, z] = proj.project(lat, lon);
    assert!(
        (areas[0].x - x).abs() < 1.0 && (areas[0].z - z).abs() < 1.0,
        "the centre of the outline labels it: ({}, {}) against ({x}, {z})",
        areas[0].x,
        areas[0].z
    );
}

#[test]
fn a_settlement_outline_outside_the_query_is_not_offered() {
    let dir = tempfile::tempdir().unwrap();
    let (lat, lon) = (40.1935, -5.5365);
    let elements = serde_json::json!([
        {"type": "node", "id": 1, "lat": lat, "lon": lon},
        {"type": "node", "id": 2, "lat": lat, "lon": lon + 0.001},
        {"type": "node", "id": 3, "lat": lat + 0.001, "lon": lon + 0.001},
        {
            "type": "way",
            "id": 701,
            "nodes": [1, 2, 3],
            "tags": {"place": "town", "name": "Pueblo Ejemplo"},
        },
    ]);
    let store = write_cell(dir.path(), "fixture", lat, lon, elements);
    let proj = LocalProjection::new(lat, lon).unwrap();

    // A kilometre south of the outline: the cell holds it, the query box does not.
    let away = bbox(lat - 0.02, lon - 0.02, lat - 0.015, lon - 0.015);

    assert!(
        store.place_areas(&away, &proj).is_empty(),
        "an area whose centre is outside the box must not be offered"
    );
}

