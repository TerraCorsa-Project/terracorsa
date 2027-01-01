// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Official road network (INSPIRE `tn-ro:RoadLink`) parsing, matching and enrichment.

use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use terracorsa_core_geo::providers::ign_roadlink::{
    apply_official_road_links, parse_functional_class_gml, parse_form_of_way_gml,
    parse_number_of_lanes_gml, parse_road_names_gml, parse_roadlink_gml,
    parse_surface_category_gml, IgnRoadLinkCache, IgnRoadLinkClient, OfficialFormOfWay,
    OfficialRoadClass, OfficialRoadField, OfficialRoadLink, OfficialSurface,
};
use terracorsa_core_geo::providers::http::MockHttpTransport;
use terracorsa_core_geo::providers::osm::NoopSleeper;
use terracorsa_core_geo::{
    BoundingBox, HighwayKind, LocalProjection, OsmData, RoadWay, SurfaceType,
};

fn fixture(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("reading {}: {e}", path.display()))
}

#[test]
fn road_links_keep_geometry_in_lat_lon_order_and_read_the_optional_attributes() {
    let links = parse_roadlink_gml(&fixture("ign-roadlink-links.gml")).expect("parse road links");
    assert_eq!(links.len(), 3);

    let full = &links[0];
    assert_eq!(full.id, "TN-RO_ROADLINK_VIAL_TR500000000001");
    assert_eq!(full.geometry.len(), 3);
    // EPSG:4258 declares latitude first, as WFS 2.0 requires.
    assert!((full.geometry[0][0] - 41.601).abs() < 1e-9);
    assert!((full.geometry[0][1] - 0.800).abs() < 1e-9);
    assert_eq!(full.lanes, Some(2));
    assert_eq!(full.width_m, Some(6.6));
    assert_eq!(full.surface, Some(OfficialSurface::Paved));
    assert_eq!(full.speed_limit_kmh, Some(70));
    assert_eq!(full.form_of_way, Some(OfficialFormOfWay::SingleCarriageway));
    assert_eq!(full.class, Some(OfficialRoadClass::SecondClass));
    assert_eq!(full.name.as_deref(), Some("CAMINO DEL ROBLE"));

    let bare = &links[1];
    assert_eq!(bare.lanes, Some(1));
    assert_eq!(bare.surface, None, "a nil surface is not 'unpaved'");
    assert_eq!(bare.width_m, None);
    assert_eq!(bare.speed_limit_kmh, None);
    assert_eq!(bare.form_of_way, None);
    assert_eq!(bare.class, None);
    assert_eq!(bare.name, None);

    // A collection served in lon/lat (CRS84) must not be read backwards.
    let crs84 = &links[2];
    assert!((crs84.geometry[0][0] - 41.606).abs() < 1e-9);
    assert!((crs84.geometry[0][1] - 0.805).abs() < 1e-9);
    assert!(crs84.lanes.is_none());
}

#[test]
fn free_standing_objects_join_their_road_link_by_reference() {
    let lanes = parse_number_of_lanes_gml(&fixture("ign-roadlink-number-of-lanes.gml"))
        .expect("parse number of lanes");
    let by_link: Vec<(String, u8)> = lanes
        .iter()
        .map(|obj| (obj.link_id.clone(), obj.value))
        .collect();
    assert_eq!(
        by_link,
        vec![
            ("TN-RO_ROADLINK_VIAL_TR500000000002".to_string(), 1),
            // Two one-way objects on the same link add up to the whole carriageway.
            ("TN-RO_ROADLINK_VIAL_TR500000000003".to_string(), 3),
        ]
    );

    let surface = parse_surface_category_gml(&fixture("ign-roadlink-surface-category.gml"))
        .expect("parse surface");
    assert_eq!(surface[0].value, OfficialSurface::Unpaved);
    assert_eq!(surface[1].value, OfficialSurface::Paved);

    let form = parse_form_of_way_gml(&fixture("ign-roadlink-form-of-way.gml")).expect("form of way");
    assert_eq!(form[0].value, OfficialFormOfWay::SingleCarriageway);
    assert_eq!(form[1].value, OfficialFormOfWay::Roundabout);

    let class =
        parse_functional_class_gml(&fixture("ign-roadlink-functional-class.gml")).expect("class");
    assert_eq!(class[0].value, OfficialRoadClass::ThirdClass);
}

#[test]
fn road_names_belong_to_the_road_and_reach_its_links() {
    let names = parse_road_names_gml(&fixture("ign-roadlink-roads.gml")).expect("parse road names");
    assert_eq!(names.len(), 2, "one entry per listed link");
    assert_eq!(names[0].1, "CAMINO DEL ROBLE");
    assert_eq!(names[0].0, "TN-RO_ROADLINK_VIAL_TR500000000001");
    assert_eq!(names[1].0, "TN-RO_ROADLINK_VIAL_TR500000000002");
}

fn sample_bbox() -> BoundingBox {
    BoundingBox::new(41.6000, -1.0000, 41.6200, -0.9800).expect("bbox")
}

/// Mock service that answers every layer the client asks for with the fixture of that layer.
fn mocked_service() -> Arc<MockHttpTransport> {
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_response(
        "TYPENAMES=tn-ro:RoadLink",
        200,
        fixture("ign-roadlink-links.gml"),
    );
    transport.push_response(
        "TYPENAMES=tn-ro:Road&",
        200,
        fixture("ign-roadlink-roads.gml"),
    );
    transport.push_response(
        "TYPENAMES=tn-ro:NumberOfLanes",
        200,
        fixture("ign-roadlink-number-of-lanes.gml"),
    );
    transport.push_response(
        "TYPENAMES=tn-ro:RoadSurfaceCategory",
        200,
        fixture("ign-roadlink-surface-category.gml"),
    );
    transport.push_response(
        "TYPENAMES=tn-ro:FormOfWay",
        200,
        fixture("ign-roadlink-form-of-way.gml"),
    );
    transport.push_response(
        "TYPENAMES=tn-ro:FunctionalRoadClass",
        200,
        fixture("ign-roadlink-functional-class.gml"),
    );
    transport
}

fn test_client(
    cache: &IgnRoadLinkCache,
    transport: Arc<MockHttpTransport>,
) -> IgnRoadLinkClient {
    IgnRoadLinkClient::with_transport(
        cache.clone(),
        transport,
        Arc::new(NoopSleeper),
        Duration::from_millis(1),
    )
}

#[test]
fn the_client_joins_what_the_separate_objects_say_about_each_link() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = mocked_service();
    let client = test_client(&cache, Arc::clone(&transport));

    let fetch = client.fetch_bbox(&sample_bbox(), true);
    assert!(fetch.failure.is_none(), "failure: {:?}", fetch.failure);
    assert_eq!(fetch.links.len(), 3);
    assert!(fetch.tiles >= 1);

    let by_id = |id: &str| {
        fetch
            .links
            .iter()
            .find(|link| link.id == id)
            .unwrap_or_else(|| panic!("link {id}"))
    };
    let second = by_id("TN-RO_ROADLINK_VIAL_TR500000000002");
    assert_eq!(second.lanes, Some(1), "lanes came from tn-ro:NumberOfLanes");
    assert_eq!(second.surface, Some(OfficialSurface::Unpaved));
    assert_eq!(second.form_of_way, Some(OfficialFormOfWay::SingleCarriageway));
    assert_eq!(second.class, Some(OfficialRoadClass::ThirdClass));
    assert_eq!(
        second.name, None,
        "the road name lives in a layer the service cannot answer by box"
    );

    let third = by_id("TN-RO_ROADLINK_VIAL_TR500000000003");
    assert_eq!(third.lanes, Some(3), "one object per direction");
    assert_eq!(third.name, None);
}

#[test]
fn the_client_is_a_vector_provider_and_answers_where_the_network_covers() {
    use terracorsa_core_geo::providers::VectorProvider;

    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let client = test_client(&cache, mocked_service());
    let provider: &dyn VectorProvider<Feature = OfficialRoadLink> = &client;

    assert_eq!(provider.id(), "ign_roadlink");
    assert!(
        provider.supports_bbox(&sample_bbox()),
        "the IGN network covers Spain"
    );
    let alps = BoundingBox::new(46.9400, 7.4400, 46.9600, 7.4600).expect("bbox");
    assert!(
        !provider.supports_bbox(&alps),
        "a box outside Spain is not for this network"
    );

    let links = provider
        .fetch_features(&sample_bbox())
        .expect("the mocked service answers");
    assert_eq!(links.len(), 3);
    assert!(
        links.iter().any(|link| link.lanes == Some(3)),
        "the features are the road links themselves"
    );
}

#[test]
fn the_vector_provider_reports_a_service_that_is_down_instead_of_an_empty_answer() {
    use terracorsa_core_geo::providers::VectorProvider;

    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_response("servicios.idee.es", 503, "<html>backend failed</html>");
    let client = test_client(&cache, transport);
    let provider: &dyn VectorProvider<Feature = OfficialRoadLink> = &client;

    let result = provider.fetch_features(&sample_bbox());
    assert!(
        result.is_err(),
        "a service that is down is not 'this area has no roads'"
    );
}

#[test]
fn a_tile_is_asked_once_and_the_second_build_reads_the_disk() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = mocked_service();
    let client = test_client(&cache, Arc::clone(&transport));

    let first = client.fetch_bbox(&sample_bbox(), true);
    assert!(first.requests > 0, "the first build asks the service");
    let asked = transport.recorded_urls().len();
    assert_eq!(asked, first.requests);

    let second = client.fetch_bbox(&sample_bbox(), true);
    assert_eq!(
        transport.recorded_urls().len(),
        asked,
        "cached tiles must not be requested again"
    );
    assert_eq!(second.requests, 0);
    assert_eq!(second.cache_hits, first.requests);
    assert_eq!(second.links.len(), first.links.len());
}

#[test]
fn the_bbox_goes_out_in_lon_lat_order_as_the_service_expects() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = mocked_service();
    let client = test_client(&cache, Arc::clone(&transport));

    client.fetch_bbox(&sample_bbox(), true);
    let urls = transport.recorded_urls();
    let road_layer = urls
        .iter()
        .find(|url| url.contains("TYPENAMES=tn-ro:RoadLink"))
        .expect("one request per tile for the geometry");
    // WFS 2.0 BBOX is x,y: longitude first, even for an EPSG:4326 box.
    assert!(
        road_layer.contains("BBOX=-1.") && road_layer.contains(",41."),
        "unexpected bbox: {road_layer}"
    );
    assert!(road_layer.starts_with("https://"));
}

#[test]
fn a_service_that_is_down_leaves_the_build_without_official_data() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_response("servicios.idee.es", 503, "<html>backend failed</html>");
    let client = test_client(&cache, Arc::clone(&transport));

    let fetch = client.fetch_bbox(&sample_bbox(), true);
    assert!(fetch.links.is_empty());
    assert!(fetch.failure.is_some(), "the journal needs a reason");
    assert!(
        transport.recorded_urls().len() <= 8,
        "a service that is failing is not hammered"
    );
}

#[test]
fn without_a_network_and_without_a_cache_nothing_is_requested() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = mocked_service();
    let client = test_client(&cache, Arc::clone(&transport));

    let fetch = client.fetch_bbox(&sample_bbox(), false);
    assert!(fetch.links.is_empty());
    assert!(fetch.failure.is_some());
    assert!(transport.recorded_urls().is_empty(), "offline means offline");
}

#[test]
fn a_request_the_service_drops_is_asked_again_once() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = Arc::new(MockHttpTransport::new());
    transport.push_error("TYPENAMES=tn-ro:RoadLink", "timed out");
    transport
        .push_response("TYPENAMES=tn-ro:RoadLink", 200, fixture("ign-roadlink-links.gml"));
    let client = test_client(&cache, Arc::clone(&transport));

    let fetch = client.fetch_bbox(&sample_bbox(), true);
    assert_eq!(fetch.links.len(), 3, "the second attempt brought the tile");
    assert!(fetch.requests >= 2);
}

#[test]
fn the_client_gives_up_on_the_network_when_its_time_is_spent() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cache = IgnRoadLinkCache::new(dir.path());
    let transport = mocked_service();
    // Real sleeping with a 1 s budget: the third tile never starts.
    let client = IgnRoadLinkClient::with_transport(
        cache,
        transport,
        Arc::new(terracorsa_core_geo::providers::osm::ThreadSleeper),
        Duration::from_millis(600),
    )
    .with_budget(Duration::from_secs(1));

    let started = std::time::Instant::now();
    let fetch = client.fetch_bbox(&sample_bbox(), true);
    assert!(
        started.elapsed() < Duration::from_secs(10),
        "the build cannot wait for a slow service"
    );
    assert!(
        fetch.requests <= 2,
        "requests: {} - the budget was spent",
        fetch.requests
    );
    assert!(fetch
        .failure
        .as_deref()
        .is_some_and(|reason| reason.contains("presupuesto")));
}

fn projection() -> LocalProjection {
    LocalProjection::new(41.600, -1.000).expect("projection")
}

fn road_way(id: i64, kind: HighwayKind, coords: &[[f64; 2]], tags: &[(&str, &str)]) -> RoadWay {
    RoadWay {
        id,
        node_ids: (0..coords.len() as i64).collect(),
        coords: coords.to_vec(),
        highway: kind,
        lanes: None,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_core_geo::BridgeStructure::Unspecified,
        layer: 0,
        tunnel: false,
        surface_type: SurfaceType::Asphalt,
        name: None,
        maxspeed_kmh: None,
        tags: tags
            .iter()
            .map(|(key, value)| ((*key).to_string(), (*value).to_string()))
            .collect(),
    }
}

/// Official link whose points are given in local meters, as the matcher works in meters.
fn link_in_meters(
    id: &str,
    points: &[[f64; 2]],
    proj: &LocalProjection,
) -> OfficialRoadLink {
    OfficialRoadLink {
        id: id.to_string(),
        geometry: points
            .iter()
            .map(|[x, z]| {
                let (lat, lon) = proj.unproject(*x, *z);
                [lat, lon]
            })
            .collect(),
        lanes: None,
        width_m: None,
        surface: None,
        speed_limit_kmh: None,
        form_of_way: None,
        class: None,
        name: None,
    }
}

#[test]
fn a_shifted_and_differently_split_link_still_matches_its_way() {
    let proj = projection();
    let mut osm = OsmData::empty(41.600, -1.000);
    osm.ways.push(road_way(
        7,
        HighwayKind::Residential,
        &[[0.0, 0.0], [200.0, 0.0]],
        &[],
    ));

    // The official network draws its own centre line 8 m south and cuts the way in two links.
    let mut first = link_in_meters("OFFICIAL-A", &[[0.0, 8.0], [100.0, 8.0]], &proj);
    first.lanes = Some(2);
    first.surface = Some(OfficialSurface::Paved);
    let mut second = link_in_meters("OFFICIAL-B", &[[100.0, 8.0], [200.0, 8.0]], &proj);
    second.lanes = Some(2);
    second.surface = Some(OfficialSurface::Paved);

    let summary = apply_official_road_links(&mut osm, &[first, second], &proj);
    assert_eq!(summary.matched_ways, 1);
    assert_eq!(summary.lanes, 1);
    assert_eq!(osm.ways[0].lanes, Some(2));
    assert_eq!(osm.official_roads.len(), 1);
    let provenance = &osm.official_roads[0];
    assert_eq!(provenance.way_id, 7);
    assert_eq!(provenance.link_ids.len(), 2, "the way was built from two links");
    assert!(provenance.fields.contains(&OfficialRoadField::Lanes));
    assert!(provenance.fields.contains(&OfficialRoadField::Surface));
}

#[test]
fn a_road_running_parallel_forty_metres_away_is_not_a_match() {
    let proj = projection();
    let mut osm = OsmData::empty(41.600, -1.000);
    osm.ways.push(road_way(
        7,
        HighwayKind::Residential,
        &[[0.0, 0.0], [200.0, 0.0]],
        &[],
    ));
    let mut parallel = link_in_meters("OFFICIAL-NEAR", &[[0.0, 40.0], [200.0, 40.0]], &proj);
    parallel.lanes = Some(2);

    let summary = apply_official_road_links(&mut osm, &[parallel], &proj);
    assert_eq!(summary.matched_ways, 0);
    assert!(osm.official_roads.is_empty());
    assert_eq!(osm.ways[0].lanes, None, "no data is better than wrong data");
}

#[test]
fn what_osm_already_says_is_never_overwritten() {
    let proj = projection();
    let mut osm = OsmData::empty(41.600, -1.000);
    let mut way = road_way(
        7,
        HighwayKind::Secondary,
        &[[0.0, 0.0], [200.0, 0.0]],
        &[("surface", "asphalt"), ("maxspeed", "90")],
    );
    way.lanes = Some(2);
    way.width_m = Some(7.0);
    way.maxspeed_kmh = Some(90);
    osm.ways.push(way);

    let mut link = link_in_meters("OFFICIAL-A", &[[0.0, 0.0], [200.0, 0.0]], &proj);
    link.lanes = Some(1);
    link.width_m = Some(9.5);
    link.surface = Some(OfficialSurface::Unpaved);
    link.speed_limit_kmh = Some(50);

    let summary = apply_official_road_links(&mut osm, &[link], &proj);
    assert_eq!(summary.matched_ways, 1);
    assert_eq!(summary.filled_fields(), 0);
    assert_eq!(osm.ways[0].lanes, Some(2));
    assert_eq!(osm.ways[0].width_m, Some(7.0));
    assert_eq!(osm.ways[0].surface_type, SurfaceType::Asphalt);
    assert_eq!(osm.ways[0].maxspeed_kmh, Some(90));
    assert!(
        osm.official_roads.is_empty(),
        "nothing was taken from the official network, so there is nothing to attribute"
    );
}

#[test]
fn the_attribute_of_a_way_split_between_links_comes_from_the_longest_stretch() {
    let proj = projection();
    let mut osm = OsmData::empty(41.600, -1.000);
    osm.ways.push(road_way(
        7,
        HighwayKind::Residential,
        &[[0.0, 0.0], [200.0, 0.0]],
        &[],
    ));

    let mut wide = link_in_meters("OFFICIAL-WIDE", &[[0.0, 0.0], [150.0, 0.0]], &proj);
    wide.lanes = Some(2);
    let mut narrow = link_in_meters("OFFICIAL-NARROW", &[[150.0, 0.0], [200.0, 0.0]], &proj);
    narrow.lanes = Some(1);

    apply_official_road_links(&mut osm, &[wide, narrow], &proj);
    assert_eq!(
        osm.ways[0].lanes,
        Some(2),
        "150 of the 200 metres say two lanes"
    );
}

#[test]
fn the_width_of_an_official_link_fills_a_way_that_has_none() {
    let proj = projection();
    let mut osm = OsmData::empty(41.600, -1.000);
    osm.ways.push(road_way(
        7,
        HighwayKind::Secondary,
        &[[0.0, 0.0], [200.0, 0.0]],
        &[],
    ));

    let mut link = link_in_meters("OFFICIAL-A", &[[0.0, 0.0], [200.0, 0.0]], &proj);
    link.width_m = Some(9.5);
    link.speed_limit_kmh = Some(60);

    let summary = apply_official_road_links(&mut osm, &[link], &proj);
    assert_eq!(osm.ways[0].width_m, Some(9.5));
    assert_eq!(osm.ways[0].maxspeed_kmh, Some(60));
    assert_eq!(summary.width, 1);
    assert_eq!(summary.speed_limit, 1);
    assert!(osm.official_roads[0]
        .fields
        .contains(&OfficialRoadField::Width));
}
