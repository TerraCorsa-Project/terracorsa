// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The official road network on top of OSM: what the run journal says, what reaches the ways, and
//! what happens when the service is not there.

use std::sync::Arc;

use terracorsa_ac_formats::{generate_attribution_txt, AttributionSource};
use terracorsa_core_geo::providers::http::MockHttpTransport;
use terracorsa_core_geo::providers::ign_roadlink::{IgnRoadLinkCache, IgnRoadLinkClient};
use terracorsa_core_geo::providers::osm::NoopSleeper;
use terracorsa_core_geo::{
    BoundingBox, BridgeStructure, HighwayKind, LocalProjection, OsmData, RoadWay, SurfaceType,
};
use terracorsa_pipeline::journal::RunJournal;
use terracorsa_pipeline::roadlink::{enrich_osm_roads, OfficialRoadQuery};

const LINKS: &str = include_str!("../../core-geo/tests/fixtures/ign-roadlink-links.gml");
const ROADS: &str = include_str!("../../core-geo/tests/fixtures/ign-roadlink-roads.gml");
const LANES: &str = include_str!("../../core-geo/tests/fixtures/ign-roadlink-number-of-lanes.gml");
const SURFACE: &str =
    include_str!("../../core-geo/tests/fixtures/ign-roadlink-surface-category.gml");
const FORM: &str = include_str!("../../core-geo/tests/fixtures/ign-roadlink-form-of-way.gml");
const CLASS: &str = include_str!("../../core-geo/tests/fixtures/ign-roadlink-functional-class.gml");

fn bbox() -> BoundingBox {
    BoundingBox::new(41.600, 0.800, 41.610, 0.810).expect("bbox")
}

fn projection() -> LocalProjection {
    LocalProjection::new(41.605, 0.805).expect("projection")
}

fn way_at(id: i64, proj: &LocalProjection, ends: [(f64, f64); 2]) -> RoadWay {
    RoadWay {
        id,
        node_ids: vec![1, 2],
        coords: ends
            .iter()
            .map(|(lat, lon)| proj.project(*lat, *lon))
            .collect(),
        highway: HighwayKind::Residential,
        lanes: None,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: BridgeStructure::Unspecified,
        layer: 0,
        tunnel: false,
        surface_type: SurfaceType::Asphalt,
        name: None,
        maxspeed_kmh: None,
        tags: Default::default(),
    }
}

fn osm_with_one_way(proj: &LocalProjection) -> OsmData {
    let mut osm = OsmData::empty(proj.origin_lat(), proj.origin_lon());
    osm.ways
        .push(way_at(42, proj, [(41.6040, 0.8030), (41.6050, 0.8040)]));
    osm
}

fn client_with(
    dir: &std::path::Path,
    transport: Arc<MockHttpTransport>,
) -> IgnRoadLinkClient {
    IgnRoadLinkClient::with_transport(
        IgnRoadLinkCache::new(dir),
        transport,
        Arc::new(NoopSleeper),
        std::time::Duration::from_millis(1),
    )
}

fn service() -> Arc<MockHttpTransport> {
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_response("TYPENAMES=tn-ro:RoadLink", 200, LINKS);
    transport.push_response("TYPENAMES=tn-ro:Road&", 200, ROADS);
    transport.push_response("TYPENAMES=tn-ro:NumberOfLanes", 200, LANES);
    transport.push_response("TYPENAMES=tn-ro:RoadSurfaceCategory", 200, SURFACE);
    transport.push_response("TYPENAMES=tn-ro:FormOfWay", 200, FORM);
    transport.push_response("TYPENAMES=tn-ro:FunctionalRoadClass", 200, CLASS);
    transport
}

#[test]
fn a_build_that_did_not_ask_for_the_official_network_does_not_touch_it() {
    let dir = tempfile::tempdir().expect("tempdir");
    let transport = service();
    let client = client_with(dir.path(), Arc::clone(&transport));
    let proj = projection();
    let mut osm = osm_with_one_way(&proj);
    let run = RunJournal::begin("prueba");
    let mut warnings = Vec::new();

    let used = enrich_osm_roads(
        &mut osm,
        &bbox(),
        &proj,
        &client,
        OfficialRoadQuery {
            requested: false,
            online: true,
        },
        &run,
        &mut warnings,
    );

    assert!(!used, "sin pedirla, la red oficial no aporta nada");
    assert!(
        transport.recorded_urls().is_empty(),
        "apagada significa cero peticiones, ni de geometría ni de atributos"
    );
    assert_eq!(osm.ways[0].lanes, None, "las vías se quedan como las dejó OSM");
    assert!(osm.official_roads.is_empty());
    assert!(warnings.is_empty(), "no hay nada que avisar: {warnings:?}");
    assert!(
        !run.entries().iter().any(|entry| entry.stage == "Red oficial"),
        "una fase que no se pidió no escribe en el registro: {:?}",
        run.entries()
    );
}

#[test]
fn asking_for_the_official_network_still_asks_the_service() {
    let dir = tempfile::tempdir().expect("tempdir");
    let transport = service();
    let client = client_with(dir.path(), Arc::clone(&transport));
    let proj = projection();
    let mut osm = osm_with_one_way(&proj);
    let run = RunJournal::begin("prueba");
    let mut warnings = Vec::new();

    let used = enrich_osm_roads(
        &mut osm,
        &bbox(),
        &proj,
        &client,
        OfficialRoadQuery {
            requested: true,
            online: true,
        },
        &run,
        &mut warnings,
    );

    assert!(used);
    assert!(
        !transport.recorded_urls().is_empty(),
        "pedida y con red, la fase pregunta al servicio"
    );
}

#[test]
fn a_service_that_is_down_is_noted_in_the_journal_and_the_roads_stay_as_osm_had_them() {
    let dir = tempfile::tempdir().expect("tempdir");
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_response("servicios.idee.es", 503, "<html>backend fetch failed</html>");
    let client = client_with(dir.path(), transport);
    let proj = projection();
    let mut osm = osm_with_one_way(&proj);
    let run = RunJournal::begin("prueba");
    let mut warnings = Vec::new();

    let used = enrich_osm_roads(
        &mut osm,
        &bbox(),
        &proj,
        &client,
        OfficialRoadQuery {
            requested: true,
            online: true,
        },
        &run,
        &mut warnings,
    );

    assert!(!used, "nothing came from the official network");
    assert_eq!(osm.ways[0].lanes, None);
    assert!(osm.official_roads.is_empty());
    assert!(
        warnings.iter().any(|warning| warning.contains("red oficial")
            || warning.contains("Red oficial")),
        "the user has to know the official network was not used: {warnings:?}"
    );
    let entries = run.entries();
    assert!(
        entries
            .iter()
            .any(|entry| entry.stage == "Red oficial" && entry.message.contains("sin datos")),
        "the journal needs a line for the official network: {entries:?}"
    );
}

#[test]
fn without_network_and_without_a_cached_tile_nothing_is_requested() {
    let dir = tempfile::tempdir().expect("tempdir");
    let transport = Arc::new(MockHttpTransport::new());
    let client = client_with(dir.path(), Arc::clone(&transport));
    let proj = projection();
    let mut osm = osm_with_one_way(&proj);
    let run = RunJournal::begin("prueba");
    let mut warnings = Vec::new();

    let used = enrich_osm_roads(
        &mut osm,
        &bbox(),
        &proj,
        &client,
        OfficialRoadQuery {
            requested: true,
            online: false,
        },
        &run,
        &mut warnings,
    );

    assert!(!used);
    assert!(transport.recorded_urls().is_empty(), "offline means offline");
    assert!(
        warnings.is_empty(),
        "an offline build was the user's choice, not a failure: {warnings:?}"
    );
    assert!(run
        .entries()
        .iter()
        .any(|entry| entry.stage == "Red oficial" && entry.message.contains("sin red")));
}

#[test]
fn what_the_official_network_says_reaches_the_way_and_the_attribution() {
    let dir = tempfile::tempdir().expect("tempdir");
    let client = client_with(dir.path(), service());
    let proj = projection();
    let mut osm = osm_with_one_way(&proj);
    let run = RunJournal::begin("prueba");
    let mut warnings = Vec::new();

    let used = enrich_osm_roads(
        &mut osm,
        &bbox(),
        &proj,
        &client,
        OfficialRoadQuery {
            requested: true,
            online: true,
        },
        &run,
        &mut warnings,
    );

    assert!(used, "the fixture describes the way");
    assert_eq!(osm.ways[0].lanes, Some(1), "lanes came from the official link");
    assert_eq!(osm.ways[0].surface_type, SurfaceType::Dirt, "unpaved");
    assert_eq!(osm.official_roads.len(), 1);
    assert_eq!(osm.official_roads[0].provider, "ign_roadlink");
    assert!(warnings.is_empty(), "nothing to warn about: {warnings:?}");

    let journal = run.entries();
    let line = journal
        .iter()
        .find(|entry| entry.stage == "Red oficial")
        .expect("one journal line for the official network");
    assert!(
        line.message.contains("emparejados") && line.message.contains("carriles"),
        "the line has to say how many links matched and where the lanes came from: {}",
        line.message
    );

    let attribution =
        generate_attribution_txt(&[AttributionSource::OpenStreetMap, AttributionSource::IgnRoadLinks]);
    assert!(attribution.contains("Instituto Geográfico Nacional"));
    assert!(attribution.contains("CC BY 4.0"));
}
