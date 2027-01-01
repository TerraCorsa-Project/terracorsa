// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

use std::sync::Arc;
use std::time::Duration;

use terracorsa_core_geo::{
    decode_ortho_image, defensive_tower_height_m, parse_ascii_grid, parse_catastro_gml,
    parse_geotiff_grid, parse_overpass_json, plan_extent_m, plan_ortho_mosaic, BoundingBox,
    ElevationDiskCache, ElevationGrid, GeoError, GeoProvider, HighwayKind, IgnFranceProvider,
    LocalProjection, MockHttpTransport, NoopSleeper, OrthoDiskCache, OrthoMosaicRequest,
    OsmDiskCache, OverpassClient, PnoaWmsClient, RasterCrs, SidewalkTag, Sleeper,
    SpainIgnProvider, SurfaceType, SwisstopoProvider, SyntheticOsmGenerator,
    DEFAULT_OVERPASS_ENDPOINTS, IGN_PNOA_WMS_BASE_URL, ORTHO_MISSING_TILE_RGB,
    UNMAPPED_HISTORIC_HEIGHT_LIMIT_M,
};

#[test]
fn road_way_defaults_and_local_filter() {
    let (osm, _dem) =
        SyntheticOsmGenerator::generate_mountain_pass(40.7885, -4.0038, 1200.0).unwrap();
    assert!(osm.total_road_length_m() > 1000.0);

    let sub = osm.filter_local_bounds([-300.0, -300.0, 300.0, 300.0]);
    assert!(!sub.ways.is_empty());
    assert!(sub.ways.len() <= osm.ways.len());

    let track = osm
        .ways
        .iter()
        .find(|w| w.highway == HighwayKind::Track)
        .unwrap();
    assert_eq!(track.surface_type, SurfaceType::Gravel);
    assert!(track.effective_width_m() >= 3.0);
    assert!(HighwayKind::Secondary.is_drivable());
    assert!(!HighwayKind::Footway.is_drivable());
}

#[test]
fn overpass_reads_width_carriageway_only_when_width_is_absent() {
    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1926,"lon":-5.5389},
            {"type":"way","id":30,"nodes":[1,2],"tags":{"highway":"unclassified","width:carriageway":"5.5"}},
            {"type":"way","id":31,"nodes":[1,2],"tags":{"highway":"unclassified","width":"4","width:carriageway":"3"}},
            {"type":"way","id":32,"nodes":[1,2],"tags":{"highway":"unclassified"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    let width = |id: i64| osm.ways.iter().find(|w| w.id == id).unwrap().width_m;

    assert_eq!(width(30), Some(5.5), "sin `width`, manda `width:carriageway`");
    assert_eq!(width(31), Some(4.0), "`width` manda sobre `width:carriageway`");
    assert_eq!(width(32), None, "sin ninguna etiqueta queda el defecto del tipo");
}

#[test]
fn an_unclassified_road_without_tags_is_five_and_a_half_metres_wide() {
    // El ancho del OSM (el que usan los despejes de árboles y señales) tiene que ser el mismo que
    // pinta el motor: 5,5 m, dos carriles de 2,75 m, tanto sin `lanes` como con `lanes=2`.
    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1926,"lon":-5.5389},
            {"type":"way","id":40,"nodes":[1,2],"tags":{"highway":"unclassified"}},
            {"type":"way","id":41,"nodes":[1,2],"tags":{"highway":"unclassified","lanes":"2"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    let width = |id: i64| {
        osm.ways
            .iter()
            .find(|w| w.id == id)
            .unwrap()
            .effective_width_m()
    };

    assert_eq!(width(40), 5.5);
    assert_eq!(width(41), 5.5, "dos carriles de 2,75 m");
}

#[test]
fn corridor_cells_default_size_and_validation() {
    let pts = vec![(40.780, -4.010), (40.788, -4.002), (40.795, -3.995)];
    let cells = BoundingBox::corridor_cells(&pts, 150.0).unwrap();
    assert!(!cells.is_empty());
    assert!(BoundingBox::corridor_cells(&[], 100.0).is_err());
    assert!(BoundingBox::new(41.0, -4.0, 40.0, -3.0).is_err());
}

#[test]
fn elevation_grid_nodata_and_clamping() {
    let grid = ElevationGrid::new(
        3,
        3,
        0.0,
        0.0,
        10.0,
        10.0,
        vec![
            100.0, 110.0, 120.0, 100.0, -9999.0, 120.0, 100.0, 110.0, 120.0,
        ],
        Some(-9999.0),
    )
    .unwrap();
    assert_eq!(grid.get(1, 1), None);
    assert_eq!(grid.get(0, 0), Some(100.0));
    assert_eq!(grid.min_max(), (100.0, 120.0));
    // Clamping outside bounds does not panic or return NaN
    assert!(grid.sample(-50.0, 200.0).is_finite());
    assert!(grid.sample_bicubic(5.0, 5.0).is_finite());
}

#[test]
fn overpass_returns_exhausted_error_when_all_mirrors_fail() {
    let mock = Arc::new(MockHttpTransport::new());
    for ep in DEFAULT_OVERPASS_ENDPOINTS {
        mock.push_response(*ep, 503, b"service unavailable".to_vec());
    }
    let client = OverpassClient::with_transport(
        DEFAULT_OVERPASS_ENDPOINTS
            .iter()
            .map(|s| s.to_string())
            .collect(),
        mock,
        None,
    )
    .with_sleeper(Arc::new(NoopSleeper));
    let bbox = BoundingBox::new(40.41, -3.71, 40.42, -3.70).unwrap();
    let proj = LocalProjection::new(40.415, -3.705).unwrap();
    let err = client.fetch_bbox(&bbox, &proj).unwrap_err();
    match err {
        GeoError::OverpassExhausted { failures, .. } => {
            assert_eq!(failures.len(), DEFAULT_OVERPASS_ENDPOINTS.len())
        }
        other => panic!("unexpected error variant: {other:?}"),
    }
}

#[test]
fn spain_france_swiss_providers_fetch_and_urls() {
    let ascii = "\
ncols 2
nrows 2
xllcenter 0.0
yllcenter 0.0
cellsize 0.001
NODATA_value -9999
500.0 505.0
495.0 500.0
";
    // The IGN relief answer covers the tile the Spanish box falls in: 0.06° each way, 0.01° cells.
    let mut ign_ascii =
        String::from("ncols 7\nnrows 7\nxllcenter -3.755\nyllcenter 40.395\ncellsize 0.01\nNODATA_value -9999\n");
    for _ in 0..7 {
        ign_ascii.push_str(&["500.0"; 7].join(" "));
        ign_ascii.push('\n');
    }
    let mock = Arc::new(MockHttpTransport::new());
    mock.push_response("servicios.idee.es", 200, ign_ascii.as_bytes().to_vec());
    mock.push_response("data.geopf.fr", 200, ascii.as_bytes().to_vec());
    mock.push_response("data.geo.admin.ch", 200, ascii.as_bytes().to_vec());

    let es = SpainIgnProvider::with_transport(mock.clone());
    let es_bbox = BoundingBox::new(40.40, -3.72, 40.42, -3.70).unwrap();
    let es_proj = LocalProjection::new(40.41, -3.71).unwrap();
    let es_grid = es.fetch_elevation(&es_bbox, &es_proj, 2.0).unwrap();
    assert_eq!(es_grid.sample(0.0, 0.0), 500.0);
    assert!(mock
        .recorded_urls()
        .last()
        .unwrap()
        .contains("Elevacion4258_5"));

    let _ = es.fetch_elevation(&es_bbox, &es_proj, 5.0).unwrap();
    assert!(mock
        .recorded_urls()
        .last()
        .unwrap()
        .contains("Elevacion4258_5"));

    let fr = IgnFranceProvider::with_transport(mock.clone());
    let fr_bbox = BoundingBox::new(45.80, 3.00, 45.82, 3.02).unwrap();
    let fr_proj = LocalProjection::new(45.81, 3.01).unwrap();
    assert!(fr
        .build_bd_ortho_tile_url(14, 8320, 5810)
        .contains("ORTHOIMAGERY.ORTHOPHOTOS"));
    let fr_grid = fr.fetch_elevation(&fr_bbox, &fr_proj, 1.0).unwrap();
    assert_eq!(fr_grid.width, 2);

    let ch = SwisstopoProvider::with_transport(mock);
    let ch_bbox = BoundingBox::new(46.50, 7.90, 46.52, 7.92).unwrap();
    let ch_proj = LocalProjection::new(46.51, 7.91).unwrap();
    assert!(ch
        .build_swissimage_wms_url(&ch_bbox, 256, 256)
        .contains("ch.swisstopo.swissimage"));
    let ch_grid = ch.fetch_elevation(&ch_bbox, &ch_proj, 2.0).unwrap();
    assert_eq!(ch_grid.width, 2);
}

#[test]
fn catastro_gml_supports_explicit_height() {
    let gml = r#"<?xml version="1.0" encoding="UTF-8"?>
    <FeatureCollection xmlns:gml="http://www.opengis.net/gml/3.2">
      <member>
        <Building gml:id="ES.SDGC.BU.999">
          <heightAboveGround><value>22.4</value></heightAboveGround>
          <currentUse>industrial</currentUse>
          <posList>40.400 -3.700 40.400 -3.699 40.401 -3.699 40.400 -3.700</posList>
        </Building>
      </member>
    </FeatureCollection>"#;
    let proj = LocalProjection::new(40.4005, -3.6995).unwrap();
    let blds = parse_catastro_gml(gml, &proj).unwrap();
    assert_eq!(blds.len(), 1);
    assert!((blds[0].height_m - 22.4).abs() < 1e-4);
    assert_eq!(blds[0].kind, "industrial");
}

/// Wall-clock budget for a disk-cache hit: 10x the ~50 ms it takes on an idle machine. A hit that
/// slows down under load stays far below it, while a real regression (a hit that goes back to the
/// network or re-parses its source) lands well above it.
const CACHE_HIT_BUDGET: Duration = Duration::from_millis(500);

/// Timed cache hits per path. The median ignores one-off spikes from other processes.
const CACHE_HIT_SAMPLES: usize = 5;

fn median_duration(mut samples: Vec<Duration>) -> Duration {
    samples.sort_unstable();
    samples[samples.len() / 2]
}

#[test]
fn quantized_disk_cache_hits_for_osm_and_ign_elevation_and_uses_fast_timeout() {
    let bbox1 = BoundingBox::new(40.18301, -5.55601, 40.20301, -5.51501).unwrap();
    // Perturbed by 0.00002 deg (< 1e-4 quantization step) -> must hit same cache key
    let bbox2 = BoundingBox::new(40.18303, -5.55603, 40.20303, -5.51503).unwrap();

    let query = OverpassClient::build_query(&bbox1);
    assert!(query.contains("[timeout:18]"));
    assert!(query.contains("out body qt;"));

    let tmp_dir = tempfile::tempdir().unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    let osm_json = r#"{"elements":[
        {"type":"node","id":1,"lat":40.19,"lon":-5.53},
        {"type":"node","id":2,"lat":40.191,"lon":-5.529},
        {"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"secondary","name":"N-000"}}
    ]}"#;
    mock.push_response(
        DEFAULT_OVERPASS_ENDPOINTS[1],
        200,
        osm_json.as_bytes().to_vec(),
    );
    mock.push_error(DEFAULT_OVERPASS_ENDPOINTS[0], "timeout");
    mock.push_response(DEFAULT_OVERPASS_ENDPOINTS[2], 503, b"busy".to_vec());

    let osm_client = OverpassClient::with_transport(
        DEFAULT_OVERPASS_ENDPOINTS
            .iter()
            .map(|s| s.to_string())
            .collect(),
        mock.clone(),
        Some(OsmDiskCache::new(tmp_dir.path(), None)),
    )
    .with_sleeper(Arc::new(NoopSleeper));

    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let out1 = osm_client.fetch_bbox_cached(&bbox1, &proj).unwrap();
    assert!(!out1.cache_hit);
    assert_eq!(out1.data.ways.len(), 1);

    // Time several hits and compare the median against the budget, so one slow sample on a busy
    // machine does not fail the test.
    let mut osm_hit_times = Vec::with_capacity(CACHE_HIT_SAMPLES);
    for _ in 0..CACHE_HIT_SAMPLES {
        let t0 = std::time::Instant::now();
        let out2 = osm_client.fetch_bbox_cached(&bbox2, &proj).unwrap();
        osm_hit_times.push(t0.elapsed());
        assert!(out2.cache_hit);
        assert_eq!(out2.data.ways.len(), 1);
    }
    let osm_hit = median_duration(osm_hit_times);
    assert!(
        osm_hit < CACHE_HIT_BUDGET,
        "OSM cache hit median {osm_hit:?} exceeds the {CACHE_HIT_BUDGET:?} budget"
    );

    // Elevation disk cache test (SpainIgnProvider). The answer covers the four tiles the boxes
    // span, each asked with its 0.06° margin: 0.01° cells over 0.11°.
    let mut ascii = String::from(
        "ncols 12\nnrows 12\nxllcenter -5.605\nyllcenter 40.145\ncellsize 0.01\nNODATA_value -9999\n",
    );
    for _ in 0..12 {
        ascii.push_str(&["1050.0"; 12].join(" "));
        ascii.push('\n');
    }
    let elev_mock = Arc::new(MockHttpTransport::new());
    elev_mock.push_response("servicios.idee.es", 200, ascii.as_bytes().to_vec());
    let spain = SpainIgnProvider::with_transport_and_cache(
        elev_mock.clone(),
        Some(ElevationDiskCache::new(tmp_dir.path(), None)),
    );

    // The box spans four lattice tiles (0.05°), one WCS request each; every tile is cached.
    let e1 = spain.fetch_elevation_cached(&bbox1, &proj, 5.0).unwrap();
    assert!(!e1.cache_hit);
    assert_eq!(elev_mock.recorded_urls().len(), 4);

    let mut elev_hit_times = Vec::with_capacity(CACHE_HIT_SAMPLES);
    for _ in 0..CACHE_HIT_SAMPLES {
        let t1 = std::time::Instant::now();
        let e2 = spain.fetch_elevation_cached(&bbox2, &proj, 5.0).unwrap();
        elev_hit_times.push(t1.elapsed());
        assert!(e2.cache_hit);
        assert_eq!(elev_mock.recorded_urls().len(), 4);
        assert!((e2.data.get(0, 0).unwrap() - 1050.0).abs() < 1e-3);
    }
    let elev_hit = median_duration(elev_hit_times);
    assert!(
        elev_hit < CACHE_HIT_BUDGET,
        "elevation cache hit median {elev_hit:?} exceeds the {CACHE_HIT_BUDGET:?} budget"
    );
}

#[test]
fn pnoa_ortho_cached_validates_magic_and_hits_disk_cache() {
    let tmp_dir = tempfile::tempdir().unwrap();
    let cache = OrthoDiskCache::new(tmp_dir.path(), None);

    let bbox1 = BoundingBox::new(40.18301, -5.55601, 40.20301, -5.51501).unwrap();
    let bbox2 = BoundingBox::new(40.18303, -5.55603, 40.20303, -5.51503).unwrap();

    let valid_jpeg = b"\xFF\xD8\xFF\xE0mock_pnoa_jpeg_payload".to_vec();
    let mock = Arc::new(MockHttpTransport::new());
    // PNOA answers an XML ServiceException with HTTP 200 -> retried, never cached as a photo
    mock.push_response(
        IGN_PNOA_WMS_BASE_URL,
        200,
        b"<ServiceExceptionReport>wms error</ServiceExceptionReport>".to_vec(),
    );
    mock.push_response(IGN_PNOA_WMS_BASE_URL, 200, valid_jpeg.clone());

    let client = PnoaWmsClient::with_transport_and_cache(
        IGN_PNOA_WMS_BASE_URL,
        mock.clone(),
        Some(cache.clone()),
    )
    .with_sleeper(Arc::new(NoopSleeper));

    let out1 = client.fetch_ortho_bbox_cached(bbox1, 512, 512).unwrap();
    assert!(!out1.cache_hit);
    assert_eq!(out1.data, valid_jpeg);
    assert!(out1.source.starts_with(IGN_PNOA_WMS_BASE_URL));
    assert_eq!(mock.recorded_urls().len(), 2);

    // Perturbed bbox hits quantized ortho disk cache with zero HTTP calls
    let out2 = client.fetch_ortho_bbox_cached(bbox2, 512, 512).unwrap();
    assert!(out2.cache_hit);
    assert_eq!(out2.data, valid_jpeg);
    assert_eq!(mock.recorded_urls().len(), 2);

    // Outside Spain the orthophoto is simply unavailable: no request, no Esri substitute
    let swiss_bbox = BoundingBox::new(46.500, 7.900, 46.520, 7.920).unwrap();
    let swiss_mock = Arc::new(MockHttpTransport::new());
    let swiss_client =
        PnoaWmsClient::with_transport_and_cache(IGN_PNOA_WMS_BASE_URL, swiss_mock.clone(), None);
    let swiss_err = swiss_client
        .fetch_ortho_bbox_cached(swiss_bbox, 256, 256)
        .unwrap_err();
    assert!(matches!(swiss_err, GeoError::UnsupportedRegion(_)));
    assert!(swiss_mock.recorded_urls().is_empty());
}

#[test]
fn overpass_parses_waterways_and_forest_zones_and_filters_bounds() {
    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1926,"lon":-5.5389},
            {"type":"node","id":3,"lat":40.1931,"lon":-5.5400},
            {"type":"node","id":4,"lat":40.1923,"lon":-5.5406},
            {"type":"node","id":100,"lat":42.0000,"lon":-5.5400},
            {"type":"node","id":101,"lat":42.0010,"lon":-5.5389},
            {"type":"node","id":102,"lat":42.0015,"lon":-5.5400},
            {"type":"way","id":10,"nodes":[1,2],"tags":{"waterway":"river","name":"Río de prueba","width":"18"}},
            {"type":"way","id":11,"nodes":[2,3],"tags":{"waterway":"stream"}},
            {"type":"way","id":12,"nodes":[1,2,3,1],"tags":{"natural":"wood"}},
            {"type":"way","id":13,"nodes":[1,2,4,1],"tags":{"landuse":"forest"}},
            {"type":"way","id":14,"nodes":[2,3,4,2],"tags":{"natural":"scrub"}},
            {"type":"way","id":15,"nodes":[1,3,4,1],"tags":{"landuse":"orchard"}},
            {"type":"way","id":20,"nodes":[100,101],"tags":{"waterway":"canal","name":"Far Canal"}},
            {"type":"way","id":21,"nodes":[100,101,102,100],"tags":{"landuse":"forest"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    assert_eq!(osm.waterways.len(), 3);
    assert_eq!(osm.forest_zones.len(), 5);

    let river = osm.waterways.iter().find(|w| w.id == 10).unwrap();
    assert_eq!(river.name.as_deref(), Some("Río de prueba"));
    assert_eq!(river.kind, "river");
    assert!((river.width_m - 18.0).abs() < 1e-6);
    assert_eq!(river.points.len(), 2);

    let filtered = osm.filter_local_bounds([-5000.0, -5000.0, 5000.0, 5000.0]);
    assert_eq!(filtered.waterways.len(), 2);
    assert_eq!(filtered.forest_zones.len(), 4);
}

#[test]
fn overpass_tells_a_dry_channel_from_a_permanent_one() {
    // Un cauce seco no lleva lámina: el mapa lo dice con `intermittent`, `seasonal`, el propio
    // tipo (`ditch`/`drain`) o dejando un arroyo estrecho sin `intermittent=no`.
    let proj = LocalProjection::new(40.19, -5.53).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1900,"lon":-5.5300},
            {"type":"node","id":2,"lat":40.1903,"lon":-5.5303},
            {"type":"way","id":10,"nodes":[1,2],"tags":{"waterway":"stream","intermittent":"yes"}},
            {"type":"way","id":11,"nodes":[1,2],"tags":{"waterway":"river"}},
            {"type":"way","id":12,"nodes":[1,2],"tags":{"waterway":"stream"}},
            {"type":"way","id":13,"nodes":[1,2],"tags":{"waterway":"stream","width":"8"}},
            {"type":"way","id":14,"nodes":[1,2],"tags":{"waterway":"ditch"}},
            {"type":"way","id":15,"nodes":[1,2],"tags":{"waterway":"drain"}},
            {"type":"way","id":16,"nodes":[1,2],"tags":{"waterway":"stream","intermittent":"no"}},
            {"type":"way","id":17,"nodes":[1,2],"tags":{"waterway":"river","seasonal":"yes"}},
            {"type":"way","id":18,"nodes":[1,2],"tags":{"waterway":"canal"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    let dry = |id: i64| {
        osm.waterways
            .iter()
            .find(|w| w.id == id)
            .unwrap_or_else(|| panic!("falta el cauce {id}"))
            .dry
    };
    let kind = |id: i64| {
        osm.waterways
            .iter()
            .find(|w| w.id == id)
            .unwrap()
            .kind
            .clone()
    };
    assert!(dry(10), "intermittent=yes es un cauce seco");
    assert!(!dry(11), "un río lleva agua");
    assert!(dry(12), "un arroyo estrecho sin etiqueta es seco");
    assert!(!dry(13), "un arroyo ancho lleva agua");
    assert!(dry(14), "waterway=ditch es un cauce seco");
    assert!(dry(15), "waterway=drain es un cauce seco");
    assert!(!dry(16), "intermittent=no dice que lleva agua");
    assert!(dry(17), "seasonal=yes es un cauce seco");
    assert!(!dry(18), "un canal lleva agua");
    assert_eq!(kind(14), "ditch");
    assert_eq!(kind(15), "drain");
    assert!((osm.waterways.iter().find(|w| w.id == 13).unwrap().width_m - 8.0).abs() < 1e-6);
}

#[test]
fn dem_nodata_sentinel_guard_and_short_geotiff_42113() {
    // Direct ElevationGrid::get rejects unflagged sentinels & non-finite values
    let raw_grid = ElevationGrid::new(
        2,
        2,
        0.0,
        0.0,
        5.0,
        5.0,
        vec![1100.0, -32768.0, 9500.0, f32::NAN],
        None,
    )
    .unwrap();
    assert_eq!(raw_grid.get(0, 0), Some(1100.0));
    assert_eq!(raw_grid.get(1, 0), None);
    assert_eq!(raw_grid.get(0, 1), None);
    assert_eq!(raw_grid.get(1, 1), None);

    // parse_ascii_grid replaces nodata & unflagged sentinels with valid-cell average
    let proj = LocalProjection::new(40.19, -5.53).unwrap();
    let ascii = "\
ncols 2
nrows 2
xllcenter -2.5
yllcenter -2.5
cellsize 5.0
1100.0 -9999.0
1120.0 -340000000000000000000000000000000000000.0
";
    let parsed_ascii = parse_ascii_grid(ascii, &proj, RasterCrs::LocalMeters).unwrap();
    assert_eq!(parsed_ascii.get(0, 0), Some(1100.0));
    assert_eq!(parsed_ascii.get(1, 0), Some(1110.0));
    assert_eq!(parsed_ascii.get(1, 1), Some(1110.0));
    assert!((parsed_ascii.sample(0.0, 0.0) - 1110.0).abs() < 1e-2);

    // parse_geotiff_grid handles short inline GDAL_NODATA tag 42113 (count <= 4, e.g. "-99\0")
    // plus unflagged -32768.0 sentinel without dropping to 0.0
    let mut buf = Vec::<u8>::new();
    buf.extend_from_slice(b"II");
    buf.extend_from_slice(&42u16.to_le_bytes());
    buf.extend_from_slice(&8u32.to_le_bytes());

    let num_entries = 10u16;
    let pixel_scale_off = 8u32 + 2 + u32::from(num_entries) * 12 + 4;
    let tiepoint_off = pixel_scale_off + 24;
    let data_off = tiepoint_off + 48;

    buf.extend_from_slice(&num_entries.to_le_bytes());
    let mut push_entry = |tag: u16, ftype: u16, count: u32, raw_bytes: [u8; 4]| {
        buf.extend_from_slice(&tag.to_le_bytes());
        buf.extend_from_slice(&ftype.to_le_bytes());
        buf.extend_from_slice(&count.to_le_bytes());
        buf.extend_from_slice(&raw_bytes);
    };
    push_entry(256, 4, 1, 2u32.to_le_bytes());
    push_entry(257, 4, 1, 2u32.to_le_bytes());
    push_entry(258, 3, 1, 32u32.to_le_bytes());
    push_entry(259, 3, 1, 1u32.to_le_bytes());
    push_entry(273, 4, 1, data_off.to_le_bytes());
    push_entry(279, 4, 1, 16u32.to_le_bytes());
    push_entry(339, 3, 1, 3u32.to_le_bytes());
    push_entry(33550, 12, 3, pixel_scale_off.to_le_bytes());
    push_entry(33922, 12, 6, tiepoint_off.to_le_bytes());
    push_entry(42113, 2, 4, *b"-99\0");
    buf.extend_from_slice(&0u32.to_le_bytes());

    for v in [5.0f64, 5.0, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for v in [0.0f64, 0.0, 0.0, -2.5, 2.5, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for v in [1080.0f32, -99.0, 1120.0, -32768.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }

    let parsed_tif = parse_geotiff_grid(&buf, &proj, RasterCrs::LocalMeters).unwrap();
    assert_eq!(parsed_tif.get(0, 0), Some(1080.0));
    assert_eq!(parsed_tif.get(1, 0), Some(1100.0));
    assert_eq!(parsed_tif.get(0, 1), Some(1120.0));
    assert_eq!(parsed_tif.get(1, 1), Some(1100.0));
}

#[test]
fn overpass_building_spanish_height_defaults_and_shop_metadata() {
    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1921,"lon":-5.5399},
            {"type":"node","id":3,"lat":40.1922,"lon":-5.5400},
            {"type":"way","id":10,"nodes":[1,2,3,1],"tags":{"building":"garage"}},
            {"type":"way","id":11,"nodes":[1,2,3,1],"tags":{"building":"church","name":"Iglesia de San Gil","amenity":"place_of_worship"}},
            {"type":"way","id":12,"nodes":[1,2,3,1],"tags":{"building":"apartments","shop":"bakery","name":"Panadería El Puente"}},
            {"type":"way","id":13,"nodes":[1,2,3,1],"tags":{"building":"yes"}},
            {"type":"way","id":14,"nodes":[1,2,3,1],"tags":{"building":"yes","building:levels":"4"}},
            {"type":"way","id":15,"nodes":[1,2,3,1],"tags":{"building":"castle","historic":"castle","name":"Castillo de prueba"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    assert_eq!(osm.buildings.len(), 6);

    let find = |id: i64| osm.buildings.iter().find(|b| b.id == id).unwrap();
    assert!((find(10).height_m - 3.6).abs() < 1e-4);
    assert!((find(11).height_m - 11.2).abs() < 1e-4);
    assert_eq!(find(11).name.as_deref(), Some("Iglesia de San Gil"));
    assert_eq!(
        find(11).amenity_or_shop.as_deref(),
        Some("place_of_worship")
    );

    assert!((find(12).height_m - 9.6).abs() < 1e-4);
    assert_eq!(find(12).name.as_deref(), Some("Panadería El Puente"));
    assert_eq!(find(12).amenity_or_shop.as_deref(), Some("bakery"));

    assert!((find(13).height_m - 6.2).abs() < 1e-4);
    assert!((find(14).height_m - 12.8).abs() < 1e-4);
    assert!((find(15).height_m - 11.2).abs() < 1e-4);
    assert_eq!(find(15).amenity_or_shop.as_deref(), Some("castle"));
}

#[test]
fn overpass_normalizes_seasonal_streams_and_historic_castles() {
    let bbox = BoundingBox::new(40.1838, -5.5533, 40.1982, -5.5222).unwrap();
    let query = OverpassClient::build_query(&bbox);
    assert!(query.contains("way[\"historic\"]"));

    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1923,"lon":-5.5395},
            {"type":"node","id":3,"lat":40.1926,"lon":-5.5398},
            {"type":"way","id":1,"nodes":[1,2],"tags":{"waterway":"river","name":"Río de prueba"}},
            {"type":"way","id":2,"nodes":[1,2],"tags":{"waterway":"canal"}},
            {"type":"way","id":3,"nodes":[1,2],"tags":{"waterway":"drain","width":"5"}},
            {"type":"way","id":4,"nodes":[2,3],"tags":{"waterway":"ditch"}},
            {"type":"way","id":5,"nodes":[1,3],"tags":{"waterway":"brook","name":"Arroyo de prueba"}},
            {"type":"way","id":20,"nodes":[1,2,3,1],"tags":{"historic":"tower","name":"Torre del Homenaje"}},
            {"type":"way","id":21,"nodes":[1,2,3,1],"tags":{"historic":"citywalls"}},
            {"type":"way","id":22,"nodes":[1,2,3,1],"tags":{"historic":"memorial"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    let find_ww = |id: i64| osm.waterways.iter().find(|w| w.id == id).unwrap();
    assert_eq!(find_ww(1).kind, "river");
    assert!((find_ww(1).width_m - 8.0).abs() < 1e-6);
    assert_eq!(find_ww(2).kind, "canal");
    assert!((find_ww(2).width_m - 6.0).abs() < 1e-6);

    // Los afluentes menores ya no se aplanan todos a `stream`: `drain` y `ditch` son zanjas
    // cavadas, no arroyos, y el `width` de OSM se respeta. `brook` sigue siendo un arroyo.
    let drain = find_ww(3);
    assert_eq!(drain.kind, "drain");
    assert!((drain.width_m - 5.0).abs() < 1e-6);
    let ditch = find_ww(4);
    assert_eq!(ditch.kind, "ditch");
    assert!((ditch.width_m - 1.2).abs() < 1e-6);
    let brook = find_ww(5);
    assert_eq!(brook.kind, "brook");
    assert!((brook.width_m - 1.2).abs() < 1e-6);

    // `historic=citywalls` is a curtain, not a building: it goes to the fortification walls.
    assert_eq!(osm.buildings.len(), 1);
    let tower = osm.buildings.iter().find(|b| b.id == 20).unwrap();
    assert_eq!(tower.kind, "defensive_tower");
    assert!(
        (12.0..=20.0).contains(&tower.height_m),
        "a tower with no `height` takes a tower height, got {}",
        tower.height_m
    );
    assert_eq!(tower.levels, Some(3));
    assert_eq!(tower.name.as_deref(), Some("Torre del Homenaje"));
    assert_eq!(tower.amenity_or_shop.as_deref(), Some("tower"));

    let walls = osm.castle_walls.iter().find(|w| w.id == 21).unwrap();
    assert!(walls.closed, "the four nodes of the curtain close the ring");
    assert!(walls.height_m.is_none());
}

fn solid_tile_png(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().unwrap();
        let pixels: Vec<u8> = (0..width * height).flat_map(|_| rgb).collect();
        writer.write_image_data(&pixels).unwrap();
    }
    out
}

#[test]
fn pnoa_ortho_mosaic_stitches_parallel_tiles_and_reuses_the_tile_cache() {
    let tmp_dir = tempfile::tempdir().unwrap();
    let cache = OrthoDiskCache::new(tmp_dir.path(), None);
    let bbox = BoundingBox::new(40.1700, -5.5500, 40.1900, -5.5300).unwrap();
    let request = OrthoMosaicRequest {
        target_mpp: 1.5,
        max_side: 4096,
        tile_px: 512,
    };
    let plan =
        plan_ortho_mosaic(&bbox, request.target_mpp, request.max_side, request.tile_px).unwrap();
    assert!(plan.tiles.len() >= 4, "the test needs several tiles");

    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    let mut colors = Vec::new();
    for (index, tile) in plan.tiles.iter().enumerate() {
        let color = [(index * 29 % 256) as u8, (index * 41 % 256) as u8, 90];
        colors.push(color);
        mock.push_response(
            helper.build_pnoa_crs84_jpeg_url(&tile.bbox, tile.width, tile.height),
            200,
            solid_tile_png(tile.width, tile.height, color),
        );
    }

    let client =
        PnoaWmsClient::with_transport_and_cache(IGN_PNOA_WMS_BASE_URL, mock.clone(), Some(cache))
            .with_sleeper(Arc::new(NoopSleeper));

    let mosaic = client.fetch_ortho_mosaic_cached(bbox, request).unwrap();

    assert_eq!(mosaic.width, plan.width);
    assert_eq!(mosaic.height, plan.height);
    assert_eq!(mosaic.tiles_total, plan.tiles.len() as u32);
    assert_eq!(mosaic.tiles_failed, 0);
    assert_eq!(mosaic.tiles_cached, 0);
    assert_eq!(mosaic.retries, 0);
    assert!(!mosaic.capped);
    assert_eq!(mock.recorded_urls().len(), plan.tiles.len());
    assert!((mosaic.meters_per_pixel - plan.meters_per_pixel).abs() < 1e-9);

    // The composed photo keeps each tile in its place (North-West first) and north at the top.
    let (width, height, rgb) = decode_ortho_image(&mosaic.data).unwrap();
    assert_eq!((width, height), (plan.width, plan.height));
    for (index, tile) in plan.tiles.iter().enumerate() {
        let px = ((tile.y + tile.height / 2) * width + (tile.x + tile.width / 2)) as usize * 3;
        assert_eq!(
            &rgb[px..px + 3],
            &colors[index],
            "tile {index} is misplaced"
        );
    }

    // A second run takes every tile from the per-tile disk cache: no new HTTP requests.
    let cached = client.fetch_ortho_mosaic_cached(bbox, request).unwrap();
    assert_eq!(cached.tiles_cached, cached.tiles_total);
    assert_eq!(mock.recorded_urls().len(), plan.tiles.len());
    assert_eq!(cached.data, mosaic.data);
}

#[test]
fn pnoa_ortho_mosaic_keeps_the_good_tiles_when_one_fails_and_reports_it() {
    let bbox = BoundingBox::new(40.1700, -5.5500, 40.1900, -5.5300).unwrap();
    let request = OrthoMosaicRequest {
        target_mpp: 1.5,
        max_side: 4096,
        tile_px: 512,
    };
    let plan =
        plan_ortho_mosaic(&bbox, request.target_mpp, request.max_side, request.tile_px).unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    for (index, tile) in plan.tiles.iter().enumerate() {
        let url = helper.build_pnoa_crs84_jpeg_url(&tile.bbox, tile.width, tile.height);
        if index == 1 {
            mock.push_response(url, 404, b"missing tile".to_vec());
        } else {
            let color = if index % 2 == 0 {
                [20, 120, 40]
            } else {
                [40, 90, 200]
            };
            mock.push_response(url, 200, solid_tile_png(tile.width, tile.height, color));
        }
    }
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));

    let mosaic = client.fetch_ortho_mosaic_cached(bbox, request).unwrap();

    assert_eq!(mosaic.tiles_failed, 1);
    assert_eq!(mosaic.failures.len(), 1);
    assert_eq!(mosaic.failures[0].status, Some(404));
    assert_eq!(mosaic.failures[0].attempts, 1);
    assert_eq!(mosaic.data[..8], b"\x89PNG\r\n\x1a\n"[..]);
    let (width, _, rgb) = decode_ortho_image(&mosaic.data).unwrap();
    let missing = &plan.tiles[1];
    let px =
        ((missing.y + missing.height / 2) * width + (missing.x + missing.width / 2)) as usize * 3;
    assert_eq!(&rgb[px..px + 3], ORTHO_MISSING_TILE_RGB.as_slice());
}

#[test]
fn pnoa_ortho_mosaic_fails_short_when_every_tile_fails() {
    let bbox = BoundingBox::new(40.1700, -5.5500, 40.1900, -5.5300).unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    mock.push_response(
        IGN_PNOA_WMS_BASE_URL,
        502,
        b"<html><body>gateway</body></html>".to_vec(),
    );
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));
    let request = OrthoMosaicRequest {
        target_mpp: 1.5,
        max_side: 4096,
        tile_px: 512,
    };

    let error = client.fetch_ortho_mosaic_cached(bbox, request).unwrap_err();
    let message = error.to_string();

    assert!(message.contains("IGN"));
    assert!(message.contains("502"));
    assert!(message.contains("3 intentos"));
    assert!(!message.to_lowercase().contains("<html"));
}

#[test]
fn osm_sidewalk_crossing_and_give_way_tags_are_typed() {
    let proj = LocalProjection::new(40.4200, -3.7000).unwrap();
    let json = r#"{"elements":[
        {"type":"node","id":1,"lat":40.4200,"lon":-3.7000},
        {"type":"node","id":2,"lat":40.4200,"lon":-3.6990},
        {"type":"node","id":3,"lat":40.4200,"lon":-3.6980},
        {"type":"node","id":50,"lat":40.4200,"lon":-3.6995,"tags":{"highway":"crossing","crossing":"zebra"}},
        {"type":"node","id":51,"lat":40.4200,"lon":-3.6985,"tags":{"highway":"crossing","crossing_ref":"zebra"}},
        {"type":"node","id":52,"lat":40.4200,"lon":-3.6992,"tags":{"highway":"crossing","crossing":"uncontrolled"}},
        {"type":"node","id":53,"lat":40.4200,"lon":-3.6991,"tags":{"highway":"crossing","crossing":"traffic_signals"}},
        {"type":"node","id":60,"lat":40.4200,"lon":-3.6998,"tags":{"highway":"give_way"}},
        {"type":"way","id":10,"nodes":[1,2,3],"tags":{"highway":"secondary","lanes":"4","sidewalk":"left","sidewalk:left:width":"2.2"}},
        {"type":"way","id":11,"nodes":[1,2,3],"tags":{"highway":"residential","sidewalk":"no"}},
        {"type":"way","id":12,"nodes":[1,2,3],"tags":{"highway":"tertiary","junction":"roundabout","sidewalk":"both","sidewalk:width":"1.6"}},
        {"type":"way","id":13,"nodes":[1,2,3],"tags":{"highway":"residential","sidewalk":"separate"}},
        {"type":"way","id":14,"nodes":[1,2,3],"tags":{"highway":"residential"}}
    ]}"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    let way = |id: i64| osm.ways.iter().find(|w| w.id == id).unwrap();

    let left_only = way(10);
    assert_eq!(left_only.sidewalk_tag(), Some(SidewalkTag::Left));
    assert_eq!(left_only.has_sidewalk_left(), Some(true));
    assert_eq!(left_only.has_sidewalk_right(), Some(false));
    assert_eq!(left_only.sidewalk_width_m(true), Some(2.2));
    assert_eq!(left_only.sidewalk_width_m(false), None);

    assert_eq!(way(11).has_sidewalk_left(), Some(false));
    assert_eq!(way(11).has_sidewalk_right(), Some(false));

    let roundabout = way(12);
    assert!(roundabout.is_roundabout());
    assert_eq!(roundabout.has_sidewalk_left(), Some(true));
    assert_eq!(roundabout.sidewalk_width_m(false), Some(1.6));

    assert_eq!(way(13).has_sidewalk_left(), Some(false));
    assert_eq!(way(13).has_sidewalk_right(), Some(false));

    assert_eq!(way(14).sidewalk_tag(), None);
    assert!(!way(14).is_roundabout());

    let crossing_ids: Vec<i64> = osm.crossings().iter().map(|n| n.id).collect();
    assert_eq!(
        crossing_ids,
        vec![50, 51, 52, 53],
        "zebra, marked, uncontrolled and signal-controlled crossings all get painted"
    );
    let give_way_ids: Vec<i64> = osm.give_way_nodes().iter().map(|n| n.id).collect();
    assert_eq!(give_way_ids, vec![60]);
}

/// Sleeper that remembers the requested delays instead of waiting, so retry tests stay instant.
#[derive(Default)]
struct RecordingSleeper {
    delays: std::sync::Mutex<Vec<Duration>>,
}

impl Sleeper for RecordingSleeper {
    fn sleep(&self, d: Duration) {
        self.delays.lock().unwrap().push(d);
    }
}

fn ortho_test_bbox() -> BoundingBox {
    BoundingBox::new(40.1900, -5.5500, 40.2000, -5.5300).unwrap()
}

#[test]
fn pnoa_ortho_retries_502_twice_then_keeps_the_photo_and_waits_between_attempts() {
    let bbox = ortho_test_bbox();
    let mock = Arc::new(MockHttpTransport::new());
    let html = b"<html><body><PRE>Apache error</PRE></body></html>".to_vec();
    mock.push_response(IGN_PNOA_WMS_BASE_URL, 502, html.clone());
    mock.push_response(IGN_PNOA_WMS_BASE_URL, 502, html);
    let jpeg = b"\xFF\xD8\xFF\xE0PNOA_TILE".to_vec();
    mock.push_response(IGN_PNOA_WMS_BASE_URL, 200, jpeg.clone());

    let sleeper = Arc::new(RecordingSleeper::default());
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(sleeper.clone());

    let outcome = client.fetch_ortho_bbox_cached(bbox, 512, 512).unwrap();

    assert_eq!(outcome.data, jpeg);
    assert!(!outcome.cache_hit);
    assert_eq!(mock.recorded_urls().len(), 3);
    assert_eq!(
        *sleeper.delays.lock().unwrap(),
        vec![Duration::from_secs(1), Duration::from_secs(3)]
    );
}

#[test]
fn pnoa_ortho_gives_up_after_three_attempts_with_a_short_message_and_no_html() {
    let bbox = ortho_test_bbox();
    let mock = Arc::new(MockHttpTransport::new());
    mock.push_response(
        IGN_PNOA_WMS_BASE_URL,
        502,
        b"<!DOCTYPE html><HTML><BODY><PRE>proxy failure</PRE></BODY></HTML>".to_vec(),
    );
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));

    let error = client.fetch_ortho_bbox_cached(bbox, 512, 512).unwrap_err();
    let message = error.to_string();

    assert_eq!(mock.recorded_urls().len(), 3);
    assert!(message.contains("IGN"), "provider missing: {message}");
    assert!(message.contains("502"), "status missing: {message}");
    assert!(
        message.contains("3 intentos"),
        "attempts missing: {message}"
    );
    assert!(
        !message.to_lowercase().contains("<html"),
        "leaked HTML: {message}"
    );
    assert!(!message.contains("PRE"), "leaked HTML body: {message}");
}

#[test]
fn pnoa_ortho_does_not_retry_request_dependent_4xx() {
    let bbox = ortho_test_bbox();
    let mock = Arc::new(MockHttpTransport::new());
    mock.push_response(IGN_PNOA_WMS_BASE_URL, 404, b"no such layer".to_vec());
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));

    let error = client.fetch_ortho_bbox_cached(bbox, 512, 512).unwrap_err();
    let message = error.to_string();

    assert_eq!(mock.recorded_urls().len(), 1);
    assert!(message.contains("404"), "status missing: {message}");
    assert!(message.contains("1 intento"), "attempts missing: {message}");
}

#[test]
fn pnoa_ortho_retries_a_non_image_200_and_says_so_without_the_body() {
    let bbox = ortho_test_bbox();
    let mock = Arc::new(MockHttpTransport::new());
    mock.push_response(
        IGN_PNOA_WMS_BASE_URL,
        200,
        b"<ServiceExceptionReport>LayerNotDefined</ServiceExceptionReport>".to_vec(),
    );
    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));

    let error = client.fetch_ortho_bbox_cached(bbox, 512, 512).unwrap_err();
    let message = error.to_string();

    assert_eq!(mock.recorded_urls().len(), 3);
    assert!(
        message.contains("no es una imagen"),
        "kind missing: {message}"
    );
    assert!(
        message.contains("3 intentos"),
        "attempts missing: {message}"
    );
    assert!(
        !message.contains("LayerNotDefined"),
        "leaked body: {message}"
    );
}

#[test]
fn overpass_keeps_the_conifer_patches_apart_from_the_broadleaf_woods() {
    let proj = LocalProjection::new(40.1500, -5.4500).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1500,"lon":-5.4500},
            {"type":"node","id":2,"lat":40.1500,"lon":-5.4490},
            {"type":"node","id":3,"lat":40.1510,"lon":-5.4490},
            {"type":"node","id":4,"lat":40.1510,"lon":-5.4500},
            {"type":"way","id":10,"nodes":[1,2,3,4,1],"tags":{"natural":"wood","leaf_type":"needleleaved"}},
            {"type":"way","id":11,"nodes":[1,2,3,4,1],"tags":{"landuse":"forest","wood":"coniferous"}},
            {"type":"way","id":12,"nodes":[1,2,3,4,1],"tags":{"landuse":"forest","wood":"deciduous"}},
            {"type":"way","id":13,"nodes":[1,2,3,4,1],"tags":{"natural":"wood"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();
    assert_eq!(osm.forest_zones.len(), 4, "las cuatro son bosque");
    let mut ids: Vec<i64> = osm.conifer_zones.iter().map(|zone| zone.id).collect();
    ids.sort_unstable();
    assert_eq!(ids, vec![10, 11], "solo las dos manchas de conífera");
    assert!(
        osm.conifer_zones.iter().all(|zone| zone.polygon.len() >= 3),
        "la mancha de conífera es un polígono"
    );
}

#[test]
fn overpass_reads_city_walls_and_defensive_towers_as_fortifications() {
    let proj = LocalProjection::new(40.1920, -5.5400).unwrap();
    let json = r#"{
        "elements": [
            {"type":"node","id":1,"lat":40.1920,"lon":-5.5400},
            {"type":"node","id":2,"lat":40.1921,"lon":-5.5399},
            {"type":"node","id":3,"lat":40.1922,"lon":-5.5400},
            {"type":"node","id":4,"lat":40.1922,"lon":-5.5401},
            {"type":"node","id":5,"lat":40.1926,"lon":-5.5403},
            {"type":"way","id":30,"nodes":[1,2,3,4,1],"tags":{"barrier":"city_wall","height":"10","material":"stone"}},
            {"type":"way","id":31,"nodes":[2,5],"tags":{"historic":"city_walls"}},
            {"type":"way","id":32,"nodes":[1,2,3,1],"tags":{"building":"yes","man_made":"tower","tower:type":"defensive"}},
            {"type":"way","id":33,"nodes":[1,2,3,4,1],"tags":{"building":"tower"}},
            {"type":"way","id":34,"nodes":[1,2,3,1],"tags":{"building":"yes","man_made":"tower","tower:type":"communication"}}
        ]
    }"#;

    let osm = parse_overpass_json(json, &proj).unwrap();

    // Fortification walls are curtains, never building blocks nor 1.8 m plot walls.
    let mut wall_ids: Vec<i64> = osm.castle_walls.iter().map(|w| w.id).collect();
    wall_ids.sort_unstable();
    assert_eq!(wall_ids, vec![30, 31]);
    assert!(osm.walls.is_empty(), "a city wall is not a plot wall");
    assert!(
        !osm.buildings.iter().any(|b| b.id == 30),
        "a city wall must not become a solid building"
    );
    let ring = osm.castle_walls.iter().find(|w| w.id == 30).unwrap();
    assert!(ring.closed, "a ring of four nodes closes on itself");
    assert_eq!(ring.material.as_deref(), Some("stone"));
    assert!((ring.height_m.unwrap() - 10.0).abs() < 1e-4);
    let open = osm.castle_walls.iter().find(|w| w.id == 31).unwrap();
    assert!(!open.closed);
    assert!(open.height_m.is_none(), "no height is left for the mesh default");

    // A defensive tower with no `height` gets a tower height, never the house default.
    let tower = osm.buildings.iter().find(|b| b.id == 32).unwrap();
    assert_eq!(tower.kind, "defensive_tower");
    assert!(
        (12.0..=20.0).contains(&tower.height_m),
        "a defensive tower without data must fall between 12 and 20 m, got {}",
        tower.height_m
    );
    let plain_tower = osm.buildings.iter().find(|b| b.id == 33).unwrap();
    assert_eq!(plain_tower.kind, "defensive_tower");
    assert!((12.0..=20.0).contains(&plain_tower.height_m));
    // A communication mast is a structure, not a historic tower: it keeps the kind default.
    let mast = osm.buildings.iter().find(|b| b.id == 34).unwrap();
    assert_ne!(mast.kind, "defensive_tower");
    assert!((mast.height_m - 6.2).abs() < 1e-4);
}

#[test]
fn defensive_tower_height_follows_its_plan_between_12_and_20_metres() {
    assert!((defensive_tower_height_m(0.0) - 12.0).abs() < 1e-4);
    assert!((defensive_tower_height_m(4.0) - 12.0).abs() < 1e-4);
    assert!((defensive_tower_height_m(8.0) - 15.2).abs() < 1e-4);
    assert!((defensive_tower_height_m(14.0) - 20.0).abs() < 1e-4);
    assert!((defensive_tower_height_m(40.0) - 20.0).abs() < 1e-4);
    assert!((defensive_tower_height_m(f32::NAN) - 12.0).abs() < 1e-4);
    // Whatever the plan says, a tower without mapped height stays well under the ceiling every
    // unmapped historic building obeys.
    for extent in [0.0_f32, 4.0, 8.0, 14.0, 40.0] {
        assert!(
            defensive_tower_height_m(extent) < UNMAPPED_HISTORIC_HEIGHT_LIMIT_M,
            "a tower on a {extent} m plan must stay under the historic ceiling"
        );
    }
    assert_eq!(plan_extent_m(&[[0.0, 0.0], [6.0, 0.0], [6.0, 3.0]]), 6.0);
}
