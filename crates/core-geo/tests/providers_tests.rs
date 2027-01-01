// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Offline tests for declarative TOML provider manifests, capability registries, host scheduling,
//! multi-country selection, and protocol decoders (WMS, WMTS, WCS, STAC).

use std::io::Write;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use flate2::write::ZlibEncoder;
use flate2::Compression;
use terracorsa_core_geo::{
    load_builtin_manifests, load_manifests_from_dir, ortho_grid_tile_at, wgs84_to_lv95,
    BoundingBox, Clock, GeoError, GeoProviderRegistry, HostPolicy, HostScheduler,
    HttpMethod, LocalProjection, MockHttpTransport, NoopSleeper, OrthoDiskCache, OrthoPhotoRequest,
    OrthoProviderRegistry, ProviderCatalog, ProviderManifest, Sleeper,
    VectorProvider, VectorProviderRegistry, ORTHO_GRID_TILE_PIXELS,
};

#[derive(Clone)]
struct FakeClockAndSleeper {
    now: Arc<Mutex<Instant>>,
    sleeps: Arc<Mutex<Vec<Duration>>>,
}

impl FakeClockAndSleeper {
    fn new() -> Self {
        Self {
            now: Arc::new(Mutex::new(Instant::now())),
            sleeps: Arc::new(Mutex::new(Vec::new())),
        }
    }

    fn recorded_sleeps(&self) -> Vec<Duration> {
        self.sleeps.lock().unwrap().clone()
    }
}

impl Clock for FakeClockAndSleeper {
    fn now(&self) -> Instant {
        *self.now.lock().unwrap()
    }
}

impl Sleeper for FakeClockAndSleeper {
    fn sleep(&self, duration: Duration) {
        self.sleeps.lock().unwrap().push(duration);
        let mut guard = self.now.lock().unwrap();
        *guard += duration;
    }
}

fn solid_jpeg_or_png(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
    let mut pixels = Vec::with_capacity((width * height * 3) as usize);
    for _ in 0..(width * height) {
        pixels.extend_from_slice(&rgb);
    }
    let mut out = Vec::new();
    let mut encoder = png::Encoder::new(&mut out, width, height);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().unwrap();
    writer.write_image_data(&pixels).unwrap();
    drop(writer);
    out
}

/// Builds a stripped Float32 GeoTIFF compressed with Deflate (8) and Predictor 3 (floating-point).
fn build_deflate_predictor3_geotiff(
    width: u32,
    height: u32,
    west_lon: f64,
    north_lat: f64,
    cell_deg: f64,
    values: &[f32],
) -> Vec<u8> {
    assert_eq!(values.len(), (width * height) as usize);
    let w = width as usize;
    let h = height as usize;
    let mut encoded = vec![0_u8; w * h * 4];
    for r in 0..h {
        let mut planes = vec![0_u8; w * 4];
        for c in 0..w {
            let le = values[r * w + c].to_le_bytes();
            planes[c] = le[3];
            planes[w + c] = le[2];
            planes[2 * w + c] = le[1];
            planes[3 * w + c] = le[0];
        }
        let dst = r * w * 4;
        encoded[dst] = planes[0];
        for i in 1..(w * 4) {
            encoded[dst + i] = planes[i].wrapping_sub(planes[i - 1]);
        }
    }
    let mut zlib = ZlibEncoder::new(Vec::new(), Compression::default());
    zlib.write_all(&encoded).unwrap();
    let compressed = zlib.finish().unwrap();

    let entries = 11_u16;
    let ifd_off = 8_u32;
    let scale_off = ifd_off + 2 + u32::from(entries) * 12 + 4;
    let tie_off = scale_off + 24;
    let data_off = tie_off + 48;

    let mut buf = Vec::new();
    buf.extend_from_slice(b"II");
    buf.extend_from_slice(&42_u16.to_le_bytes());
    buf.extend_from_slice(&ifd_off.to_le_bytes());
    buf.extend_from_slice(&entries.to_le_bytes());

    let push = |buf: &mut Vec<u8>, tag: u16, ftype: u16, count: u32, val: u32| {
        buf.extend_from_slice(&tag.to_le_bytes());
        buf.extend_from_slice(&ftype.to_le_bytes());
        buf.extend_from_slice(&count.to_le_bytes());
        buf.extend_from_slice(&val.to_le_bytes());
    };
    push(&mut buf, 256, 4, 1, width);
    push(&mut buf, 257, 4, 1, height);
    push(&mut buf, 258, 3, 1, 32);
    push(&mut buf, 259, 3, 1, 8); // Deflate
    push(&mut buf, 273, 4, 1, data_off);
    push(&mut buf, 278, 4, 1, height);
    push(&mut buf, 279, 4, 1, compressed.len() as u32);
    push(&mut buf, 317, 3, 1, 3); // Floating-point predictor
    push(&mut buf, 339, 3, 1, 3); // IEEE float
    push(&mut buf, 33550, 12, 3, scale_off);
    push(&mut buf, 33922, 12, 6, tie_off);
    buf.extend_from_slice(&0_u32.to_le_bytes());

    for v in [cell_deg, cell_deg, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for v in [0.0, 0.0, 0.0, west_lon, north_lat, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    buf.extend_from_slice(&compressed);
    buf
}

/// Minimal TIFF LZW compressor (MSB-first bit packing matching TIFF early-change code sizes).
fn lzw_compress_tiff(raw: &[u8]) -> Vec<u8> {
    use std::collections::HashMap;
    const CLEAR: u16 = 256;
    const EOI: u16 = 257;

    let mut out = Vec::new();
    let mut bit_buf: u32 = 0;
    let mut bit_cnt: usize = 0;
    let mut write_code = |code: u16, bits: usize| {
        bit_buf = (bit_buf << bits) | u32::from(code);
        bit_cnt += bits;
        while bit_cnt >= 8 {
            bit_cnt -= 8;
            out.push((bit_buf >> bit_cnt) as u8);
            bit_buf &= (1_u32 << bit_cnt) - 1;
        }
    };

    let mut dict: HashMap<Vec<u8>, u16> = (0..=255_u8).map(|b| (vec![b], u16::from(b))).collect();
    let mut next_code = 258_u16;
    let mut code_size = 9_usize;

    write_code(CLEAR, code_size);
    let mut current = Vec::new();
    for &b in raw {
        let mut candidate = current.clone();
        candidate.push(b);
        if dict.contains_key(&candidate) {
            current = candidate;
        } else {
            write_code(dict[&current], code_size);
            if next_code < 4095 {
                dict.insert(candidate, next_code);
                next_code += 1;
                if next_code == (1 << code_size) && code_size < 12 {
                    code_size += 1;
                }
            } else {
                write_code(CLEAR, code_size);
                dict = (0..=255_u8).map(|x| (vec![x], u16::from(x))).collect();
                next_code = 258;
                code_size = 9;
            }
            current = vec![b];
        }
    }
    if !current.is_empty() {
        write_code(dict[&current], code_size);
    }
    write_code(EOI, code_size);
    if bit_cnt > 0 {
        out.push((bit_buf << (8 - bit_cnt)) as u8);
    }
    out
}

/// Builds a tiled LZW Float32 GeoTIFF in Swiss LV95 (`EPSG:2056`).
fn build_tiled_lzw_geotiff(
    (width, height): (u32, u32),
    (tile_w, tile_h): (u32, u32),
    west_e: f64,
    north_n: f64,
    cell_m: f64,
    elev_m: f32,
) -> Vec<u8> {
    let tile_bytes: Vec<u8> = (0..(tile_w * tile_h))
        .flat_map(|_| elev_m.to_le_bytes())
        .collect();
    let compressed_tile = lzw_compress_tiff(&tile_bytes);

    let tiles_x = width.div_ceil(tile_w);
    let tiles_y = height.div_ceil(tile_h);
    let tile_count = tiles_x * tiles_y;
    assert_eq!(tile_count, 1, "helper builds single-tile TIFF");

    let entries = 11_u16;
    let ifd_off = 8_u32;
    let scale_off = ifd_off + 2 + u32::from(entries) * 12 + 4;
    let tie_off = scale_off + 24;
    let data_off = tie_off + 48;

    let mut buf = Vec::new();
    buf.extend_from_slice(b"II");
    buf.extend_from_slice(&42_u16.to_le_bytes());
    buf.extend_from_slice(&ifd_off.to_le_bytes());
    buf.extend_from_slice(&entries.to_le_bytes());

    let push = |buf: &mut Vec<u8>, tag: u16, ftype: u16, count: u32, val: u32| {
        buf.extend_from_slice(&tag.to_le_bytes());
        buf.extend_from_slice(&ftype.to_le_bytes());
        buf.extend_from_slice(&count.to_le_bytes());
        buf.extend_from_slice(&val.to_le_bytes());
    };
    push(&mut buf, 256, 4, 1, width);
    push(&mut buf, 257, 4, 1, height);
    push(&mut buf, 258, 3, 1, 32);
    push(&mut buf, 259, 3, 1, 5); // LZW
    push(&mut buf, 322, 3, 1, tile_w);
    push(&mut buf, 323, 3, 1, tile_h);
    push(&mut buf, 324, 4, 1, data_off);
    push(&mut buf, 325, 4, 1, compressed_tile.len() as u32);
    push(&mut buf, 339, 3, 1, 3);
    push(&mut buf, 33550, 12, 3, scale_off);
    push(&mut buf, 33922, 12, 6, tie_off);
    buf.extend_from_slice(&0_u32.to_le_bytes());

    for v in [cell_m, cell_m, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for v in [0.0, 0.0, 0.0, west_e, north_n, 0.0] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    buf.extend_from_slice(&compressed_tile);
    buf
}

#[test]
fn all_repo_provider_toml_files_load_and_validate_without_network() {
    let repo_providers = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../providers");
    let disk_manifests = load_manifests_from_dir(&repo_providers)
        .expect("every provider TOML in providers/ must be valid");
    let builtin = load_builtin_manifests().expect("built-in manifests must load");

    assert_eq!(disk_manifests.len(), builtin.len());
    let ids: Vec<&str> = disk_manifests.iter().map(|m| m.id.as_str()).collect();
    assert!(ids.contains(&"spain-ign"));
    assert!(ids.contains(&"ch-swisstopo"));
    assert!(ids.contains(&"nl-pdok"));
    assert!(ids.contains(&"france-ign"));
    assert!(ids.contains(&"global-fallback"));

    // Spain must NOT promise MDT02 (Elevacion4258_2) since IGN removed it from WCS.
    let spain = disk_manifests.iter().find(|m| m.id == "spain-ign").unwrap();
    let spain_elev = spain
        .capability(terracorsa_core_geo::CapabilityKind::Elevation)
        .unwrap();
    assert_eq!(spain_elev.coverage_id.as_deref(), Some("Elevacion4258_5"));
}

#[test]
fn malformed_or_incomplete_provider_toml_returns_readable_error() {
    let bad_syntax = "schema = 1\nid = [unclosed";
    let err = ProviderManifest::from_toml_str(bad_syntax).unwrap_err();
    assert!(matches!(err, GeoError::ParseError(_)));
    assert!(!err.to_string().is_empty());

    let bad_date = r#"
schema = 1
id = "xx-test"
name = "Test Provider"
country = "XX"
priority = 50
[coverage]
kind = "bbox"
bbox = [0.0, 0.0, 1.0, 1.0]
[[capability]]
kind = "ortho"
protocol = "wms"
url = "https://example.org/wms"
layer = "ortho"
resolution_m = 0.5
max_size = [0, 1024]
attribution = "Test"
checked = "2026-02-30"
[capability.licence]
id = "CC-BY-4.0"
url = "https://creativecommons.org/licenses/by/4.0/"
redistributable = true
commercial = true
share_alike = false
"#;
    let err = ProviderManifest::from_toml_str(bad_date).unwrap_err();
    assert!(err.to_string().contains("max_size"), "got: {err}");

    let bad_checked = bad_date.replace("max_size = [0, 1024]", "max_size = [1024, 1024]");
    let err = ProviderManifest::from_toml_str(&bad_checked).unwrap_err();
    assert!(err.to_string().contains("checked"), "got: {err}");
}

#[test]
fn provider_selection_picks_country_provider_and_global_fallback_at_sea() {
    let mock = Arc::new(MockHttpTransport::new());
    let elev_reg = GeoProviderRegistry::with_defaults(mock.clone());
    let ortho_reg = OrthoProviderRegistry::with_defaults(mock);

    let spain = BoundingBox::new(40.40, -3.72, 40.43, -3.68).unwrap();
    assert_eq!(elev_reg.best_provider_for_bbox(&spain).unwrap().id(), "spain-ign");
    assert_eq!(ortho_reg.best_provider_for_bbox(&spain).unwrap().id(), "spain-ign");

    let switzerland = BoundingBox::new(47.36, 8.52, 47.39, 8.56).unwrap();
    assert_eq!(
        elev_reg.best_provider_for_bbox(&switzerland).unwrap().id(),
        "ch-swisstopo"
    );
    assert_eq!(
        ortho_reg.best_provider_for_bbox(&switzerland).unwrap().id(),
        "ch-swisstopo"
    );

    let netherlands = BoundingBox::new(52.07, 5.09, 52.10, 5.13).unwrap();
    assert_eq!(
        elev_reg.best_provider_for_bbox(&netherlands).unwrap().id(),
        "nl-pdok"
    );
    assert_eq!(
        ortho_reg.best_provider_for_bbox(&netherlands).unwrap().id(),
        "nl-pdok"
    );

    let france = BoundingBox::new(48.84, 2.32, 48.87, 2.36).unwrap();
    assert_eq!(
        elev_reg.best_provider_for_bbox(&france).unwrap().id(),
        "france-ign"
    );
    assert_eq!(
        ortho_reg.best_provider_for_bbox(&france).unwrap().id(),
        "france-ign"
    );

    let atlantic = BoundingBox::new(30.00, -30.05, 30.05, -30.00).unwrap();
    assert_eq!(
        elev_reg.best_provider_for_bbox(&atlantic).unwrap().id(),
        "global-fallback"
    );
    assert_eq!(
        ortho_reg.best_provider_for_bbox(&atlantic).unwrap().id(),
        "global-fallback"
    );
}

#[test]
fn host_scheduler_enforces_lowest_shared_limits_and_waits_on_429_retry_after() {
    let clock_sleeper = FakeClockAndSleeper::new();
    let scheduler = HostScheduler::with_sleeper_and_clock(
        Arc::new(clock_sleeper.clone()),
        Arc::new(clock_sleeper.clone()),
    );

    // Provider 1 allows 10 req/s and 4 concurrent; Provider 2 on the same host allows 2 req/s and 1 concurrent.
    scheduler.register_url_policy(
        "https://shared.example.org/wms",
        HostPolicy {
            requests_per_second: Some(10.0),
            concurrency: 4,
            max_attempts: 5,
        },
    );
    scheduler.register_url_policy(
        "https://shared.example.org/wfs",
        HostPolicy {
            requests_per_second: Some(2.0),
            concurrency: 1,
            max_attempts: 3,
        },
    );

    let merged = scheduler.policy_for_host("shared.example.org").unwrap();
    assert_eq!(merged.concurrency, 1);
    assert_eq!(merged.requests_per_second, Some(2.0));
    assert_eq!(merged.max_attempts, 3);

    let mock = MockHttpTransport::new();
    mock.push_response_with_headers(
        "https://shared.example.org/wms",
        429,
        b"rate limited".to_vec(),
        &[("Retry-After", "5")],
    );
    mock.push_response("https://shared.example.org/wms", 200, b"ok-1".to_vec());
    mock.push_response("https://shared.example.org/wfs", 200, b"ok-2".to_vec());

    let r1 = scheduler
        .execute(&mock, HttpMethod::Get, "https://shared.example.org/wms", None, &[])
        .unwrap();
    assert_eq!(r1.status, 200);
    assert_eq!(r1.body, b"ok-1");

    let r2 = scheduler
        .execute(&mock, HttpMethod::Get, "https://shared.example.org/wfs", None, &[])
        .unwrap();
    assert_eq!(r2.status, 200);
    assert_eq!(r2.body, b"ok-2");

    let sleeps = clock_sleeper.recorded_sleeps();
    // 1st request: 0 wait; 429 -> sleeps 5s; retry waits for next slot; 2nd request waits 500ms (2 req/s).
    assert!(
        sleeps.contains(&Duration::from_secs(5)),
        "expected 5s Retry-After sleep, got {sleeps:?}"
    );
    assert!(
        sleeps.iter().any(|d| *d >= Duration::from_millis(500) && *d < Duration::from_secs(5)),
        "expected 500ms spacing sleep for 2 req/s limit, got {sleeps:?}"
    );
    assert_eq!(mock.recorded_urls().len(), 3);
}

#[test]
fn netherlands_wcs_deflate_predictor3_and_wmts_ortho_work_offline() {
    let mock = Arc::new(MockHttpTransport::new());
    let bbox = BoundingBox::new(52.085, 5.115, 52.090, 5.125).unwrap();
    let tiff = build_deflate_predictor3_geotiff(
        8,
        8,
        bbox.min_lon,
        bbox.max_lat,
        (bbox.max_lon - bbox.min_lon) / 8.0,
        &vec![3.75_f32; 64],
    );
    mock.push_response("https://service.pdok.nl/rws/ahn/wcs/v1_0", 200, tiff);
    mock.push_response(
        "https://service.pdok.nl/hwh/luchtfotorgb/wmts/v1_0",
        200,
        solid_jpeg_or_png(256, 256, [20, 140, 60]),
    );

    let catalog = ProviderCatalog::builtin_with_sleeper(Arc::new(NoopSleeper)).unwrap();
    let elev_reg = catalog.elevation_registry(mock.clone(), None);
    let provider = elev_reg.best_provider_for_bbox(&bbox).unwrap();
    assert_eq!(provider.id(), "nl-pdok");
    let proj = LocalProjection::new(52.0875, 5.120).unwrap();
    let grid = provider.fetch_elevation(&bbox, &proj, 5.0).unwrap();
    assert!((grid.sample(0.0, 0.0) - 3.75).abs() < 0.05);

    let ortho_reg = catalog.ortho_registry(mock.clone(), None);
    let ortho = ortho_reg.best_provider_for_bbox(&bbox).unwrap();
    assert_eq!(ortho.id(), "nl-pdok");
    let tile = ortho_grid_tile_at(52.0875, 5.120, 15);
    let png = ortho.fetch_ortho_tile(tile, ORTHO_GRID_TILE_PIXELS).unwrap();
    let (w, h, _) = terracorsa_core_geo::decode_ortho_image(&png).unwrap();
    assert_eq!((w, h), (1024, 1024));
}

#[test]
fn switzerland_stac_lzw_tiled_lv95_and_swissimage_wms_work_offline() {
    let mock = Arc::new(MockHttpTransport::new());
    let bbox = BoundingBox::new(47.379, 8.514, 47.384, 8.521).unwrap();
    let (west_e, north_n) = wgs84_to_lv95(47.386, 8.511);
    let lzw_tiff = build_tiled_lzw_geotiff(
        (64, 64),
        (64, 64),
        west_e - 100.0,
        north_n + 100.0,
        20.0,
        412.5,
    );
    let stac_json = serde_json::json!({
        "type": "FeatureCollection",
        "features": [{
            "id": "swissalti3d_test",
            "assets": {
                "swissalti3d_test_2_2056_5728.tif": {
                    "href": "https://data.geo.admin.ch/ch.swisstopo.swissalti3d/test_2_2056_5728.tif"
                }
            }
        }]
    });
    mock.push_response(
        "https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissalti3d/items",
        200,
        stac_json.to_string().into_bytes(),
    );
    mock.push_response(
        "https://data.geo.admin.ch/ch.swisstopo.swissalti3d/test_2_2056_5728.tif",
        200,
        lzw_tiff,
    );
    mock.push_response(
        "https://wms.geo.admin.ch/",
        200,
        solid_jpeg_or_png(512, 512, [90, 120, 80]),
    );

    let catalog = ProviderCatalog::builtin_with_sleeper(Arc::new(NoopSleeper)).unwrap();
    let elev_reg = catalog.elevation_registry(mock.clone(), None);
    let provider = elev_reg.best_provider_for_bbox(&bbox).unwrap();
    assert_eq!(provider.id(), "ch-swisstopo");
    let proj = LocalProjection::new(47.3815, 8.5175).unwrap();
    let grid = provider.fetch_elevation(&bbox, &proj, 2.0).unwrap();
    assert!((grid.sample(0.0, 0.0) - 412.5).abs() < 0.05);

    let ortho_reg = catalog.ortho_registry(mock, None);
    let ortho = ortho_reg.best_provider_for_bbox(&bbox).unwrap();
    let tmp = tempfile::tempdir().unwrap();
    let req = OrthoPhotoRequest {
        bbox,
        width: 256,
        height: 256,
        level: 15,
        metric_rect: None,
    };
    let batch = ortho.fetch_ortho_tiles_batch(&[req], true);
    assert!(batch.photos[0].is_ok());
    drop(tmp);
}

#[test]
fn france_uses_wmsr_and_wmts_instead_of_dead_wcs() {
    let mock = Arc::new(MockHttpTransport::new());
    let bbox = BoundingBox::new(48.840, 2.320, 48.845, 2.330).unwrap();
    let ascii = "ncols 3\nnrows 3\nxllcenter 2.320\nyllcenter 48.840\ncellsize 0.005\nNODATA_value -9999\n50 51 52\n49 50 51\n48 49 50\n";
    mock.push_response("https://data.geopf.fr/wms-r", 200, ascii.as_bytes().to_vec());
    mock.push_response(
        "https://data.geopf.fr/wmts",
        200,
        solid_jpeg_or_png(256, 256, [110, 105, 95]),
    );

    let catalog = ProviderCatalog::builtin_with_sleeper(Arc::new(NoopSleeper)).unwrap();
    let elev_reg = catalog.elevation_registry(mock.clone(), None);
    let fr_elev = elev_reg.best_provider_for_bbox(&bbox).unwrap();
    assert_eq!(fr_elev.id(), "france-ign");
    let proj = LocalProjection::new(48.8425, 2.325).unwrap();
    let grid = fr_elev.fetch_elevation(&bbox, &proj, 1.0).unwrap();
    assert!((grid.sample(0.0, 0.0) - 50.0).abs() < 2.0);
    assert!(mock
        .recorded_urls()
        .iter()
        .all(|u| !u.contains("/wcs/ows")));
    assert!(mock
        .recorded_urls()
        .iter()
        .any(|u| u.contains("https://data.geopf.fr/wms-r")
            && u.contains("ELEVATION.ELEVATIONGRIDCOVERAGE.HIGHRES")));

    let ortho_reg = catalog.ortho_registry(mock.clone(), None);
    let fr_ortho = ortho_reg.best_provider_for_bbox(&bbox).unwrap();
    let tile = ortho_grid_tile_at(48.8425, 2.325, 15);
    let bytes = fr_ortho.fetch_ortho_tile(tile, 256).unwrap();
    assert!(!bytes.is_empty());
    assert!(mock
        .recorded_urls()
        .iter()
        .any(|u| u.contains("https://data.geopf.fr/wmts") && u.contains("ORTHOIMAGERY.ORTHOPHOTOS")));

    // Check VectorProvider registry interface works cleanly.
    struct DummyRoadProvider;
    impl VectorProvider for DummyRoadProvider {
        type Feature = String;
        fn id(&self) -> &str {
            "dummy-roads"
        }
        fn supports_bbox(&self, _bbox: &BoundingBox) -> bool {
            true
        }
        fn fetch_features(&self, _bbox: &BoundingBox) -> terracorsa_core_geo::Result<Vec<String>> {
            Ok(vec!["road-link-1".to_string()])
        }
    }
    let mut vec_reg: VectorProviderRegistry<String> = VectorProviderRegistry::empty();
    vec_reg.register(100, Arc::new(DummyRoadProvider));
    assert_eq!(
        vec_reg
            .best_provider_for_bbox(&bbox)
            .unwrap()
            .fetch_features(&bbox)
            .unwrap(),
        vec!["road-link-1"]
    );
    let _ = OrthoDiskCache::default();
}
