// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

use super::*;
use crate::providers::manifest::{load_builtin_manifests, CapabilityKind, ProviderManifest};
use crate::providers::osm::NoopSleeper;
use crate::providers::registry::ProviderCatalog;

fn manifest(id: &str) -> ProviderManifest {
    load_builtin_manifests()
        .unwrap()
        .into_iter()
        .find(|m| m.id == id)
        .unwrap()
}

/// Which source answers a point first, relief and photo.
fn first(kind: CapabilityKind, lat: f64, lon: f64) -> String {
    load_builtin_manifests()
        .unwrap()
        .into_iter()
        .find(|m| m.capability(kind).is_some() && m.coverage.contains_point(lat, lon))
        .map(|m| m.id)
        .unwrap()
}

#[test]
fn new_outlines_leave_the_four_older_countries_alone() {
    let old = ["spain-ign", "france-ign", "ch-swisstopo", "nl-pdok"];
    for (lat, lon, id) in [
        (42.44, -8.64, "spain-ign"),
        (41.90, -8.87, "spain-ign"),
        (37.26, -6.95, "spain-ign"),
        (38.88, -6.97, "spain-ign"),
        (48.57, 7.75, "france-ign"),
        (45.19, 5.72, "france-ign"),
        (50.95, 1.86, "france-ign"),
        (50.72, 3.16, "france-ign"),
        (47.55, 7.59, "ch-swisstopo"),
        (46.60, 10.42, "ch-swisstopo"),
        (47.42, 9.37, "ch-swisstopo"),
        (50.85, 5.69, "nl-pdok"),
        (51.44, 5.48, "nl-pdok"),
        (53.22, 6.57, "nl-pdok"),
    ] {
        assert!(old.contains(&id));
        for kind in [CapabilityKind::Elevation, CapabilityKind::Ortho] {
            assert_eq!(first(kind, lat, lon), id, "{lat} {lon} {kind:?}");
        }
    }
}

#[test]
fn each_outline_holds_its_ground_and_stops_at_the_neighbour() {
    use CapabilityKind::{Elevation as E, Ortho as O};
    for (lat, lon, relief, photo) in [
        (51.05, 3.72, "be-digitaal-vlaanderen", "be-digitaal-vlaanderen"),
        (50.85, 4.35, "be-digitaal-vlaanderen", "be-digitaal-vlaanderen"),
        (50.94, 6.96, "de-nw-geobasis", "de-nw-geobasis"),
        (48.14, 11.58, "de-by-bvv", "de-by-bvv"),
        (52.52, 13.40, "de-bb-lgb", "de-bb-lgb"),
        (54.09, 12.14, "de-mv-laiv", "global-fallback"),
        (47.27, 11.39, "at-bev-basemap", "at-bev-basemap"),
        (46.50, 11.35, "it-bz-province", "it-bz-province"),
        (46.07, 11.12, "global-fallback", "global-fallback"),
        (46.05, 14.51, "global-fallback", "si-gurs"),
        (50.09, 14.42, "cz-cuzk", "cz-cuzk"),
        (52.23, 21.01, "pl-gugik", "pl-gugik"),
        (60.39, 5.32, "no-kartverket", "global-fallback"),
        (59.33, 18.07, "global-fallback", "global-fallback"),
        (51.51, -0.13, "gb-environment-agency", "global-fallback"),
        (51.48, -3.18, "gb-datamap-wales", "global-fallback"),
        (55.95, -3.19, "global-fallback", "global-fallback"),
        (39.74, -104.99, "us-usgs", "us-usgs"),
        (43.65, -79.38, "global-fallback", "global-fallback"),
        (25.67, -100.31, "global-fallback", "global-fallback"),
    ] {
        assert_eq!(first(E, lat, lon), relief, "relief at {lat} {lon}");
        assert_eq!(first(O, lat, lon), photo, "photo at {lat} {lon}");
    }
    assert_eq!(first(O, 38.72, -9.14), "pt-dgt");
}

/// A little-endian float GeoTIFF without compression whose cells hold `height(lat, lon)`.
fn geotiff(west: f64, north: f64, cell: [f64; 2], w: u32, h: u32, height: impl Fn(f64, f64) -> f32) -> Vec<u8> {
    let entries: [(u16, u16, u32, u32); 11] = [
        (256, 4, 1, w),
        (257, 4, 1, h),
        (258, 3, 1, 32),
        (259, 3, 1, 1),
        (273, 4, 1, 400),
        (277, 3, 1, 1),
        (278, 4, 1, h),
        (279, 4, 1, w * h * 4),
        (339, 3, 1, 3),
        (33550, 12, 3, 200),
        (33922, 12, 6, 224),
    ];
    let mut out = vec![b'I', b'I', 42, 0, 8, 0, 0, 0];
    out.extend((entries.len() as u16).to_le_bytes());
    for (tag, kind, count, value) in entries {
        out.extend(tag.to_le_bytes());
        out.extend(kind.to_le_bytes());
        out.extend(count.to_le_bytes());
        out.extend(value.to_le_bytes());
    }
    out.resize(200, 0);
    for v in [cell[0], cell[1], 0.0, 0.0, 0.0, 0.0, west, north, 0.0] {
        out.extend(v.to_le_bytes());
    }
    out.resize(400, 0);
    for row in 0..h {
        for col in 0..w {
            let lat = north - (f64::from(row) + 0.5) * cell[1];
            let lon = west + (f64::from(col) + 0.5) * cell[0];
            out.extend(height(lat, lon).to_le_bytes());
        }
    }
    out
}

/// A slope to the north-east that no tile knows the borders of.
fn slope(lat: f64, lon: f64) -> f32 {
    (500.0 + (lat - 51.0) * 4000.0 + (lon - 8.0) * 3000.0) as f32
}

/// Answers a WCS 1.0.0 with [`slope`], empty east of `edge`, and the worldwide tiles with a
/// plain of 300 m. Anything is refused once `down` is set.
struct FakeService {
    edge: f64,
    down: bool,
    urls: Mutex<Vec<String>>,
}

impl HttpTransport for FakeService {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> Result<HttpResponse> {
        self.urls.lock().unwrap().push(url.to_string());
        let answer = |status, body| Ok(HttpResponse { status, body, headers: Vec::new() });
        if url.contains("terrarium") {
            let mut png = Vec::new();
            let mut encoder = png::Encoder::new(&mut png, 256, 256);
            encoder.set_color(png::ColorType::Rgb);
            let mut writer = encoder.write_header().unwrap();
            let pixel = [129_u8, 44, 0];
            writer.write_image_data(&pixel.repeat(256 * 256)).unwrap();
            writer.finish().unwrap();
            return answer(200, png);
        }
        if self.down {
            return answer(503, b"closed".to_vec());
        }
        let value = |name: &str| {
            let rest = url.split(&format!("&{name}=")).nth(1).unwrap();
            rest.split('&').next().unwrap().to_string()
        };
        let b: Vec<f64> = value("BBOX").split(',').map(|v| v.parse().unwrap()).collect();
        let (w, h): (u32, u32) = (value("WIDTH").parse().unwrap(), value("HEIGHT").parse().unwrap());
        let cell = [(b[2] - b[0]) / f64::from(w), (b[3] - b[1]) / f64::from(h)];
        let edge = self.edge;
        answer(
            200,
            geotiff(b[0], b[3], cell, w, h, |lat, lon| {
                if lon < edge { slope(lat, lon) } else { -9999.0 }
            }),
        )
    }
}

fn service(edge: f64, down: bool) -> Arc<FakeService> {
    Arc::new(FakeService { edge, down, urls: Mutex::new(Vec::new()) })
}

fn ask(
    fake: &Arc<FakeService>,
    dir: &std::path::Path,
    bbox: &BoundingBox,
) -> Result<FetchOutcome<ElevationGrid>> {
    let (lat, lon) = bbox.center();
    let proj = LocalProjection::new(lat, lon).unwrap();
    let catalog = ProviderCatalog::builtin_with_sleeper(Arc::new(NoopSleeper)).unwrap();
    let transport: Arc<dyn HttpTransport> = Arc::clone(fake) as Arc<dyn HttpTransport>;
    let registry =
        catalog.elevation_registry(transport, Some(ElevationDiskCache::new(dir, None)));
    let provider = registry.best_provider_for_bbox(bbox).unwrap();
    assert_eq!(provider.id(), "de-nw-geobasis");
    provider.fetch_elevation_cached(bbox, &proj, 5.0)
}

#[test]
fn tiles_meet_without_a_seam_and_come_back_from_the_disk() {
    let dir = tempfile::tempdir().unwrap();
    // The border of two tiles of the lattice runs through the box, at 8.0859375 E.
    let bbox = BoundingBox::new(51.30, 8.07, 51.32, 8.10).unwrap();
    let proj = LocalProjection::new(51.31, 8.085).unwrap();
    let fake = service(180.0, false);
    let got = ask(&fake, dir.path(), &bbox).unwrap();
    let tally = got.tiles.unwrap();
    assert!(tally.total >= 2 && tally.cached == 0 && tally.filled_share == 0.0, "{tally:?}");
    for i in 0..60 {
        let lon = 8.0705 + f64::from(i) * 0.0005;
        let [x, z] = proj.project(51.31, lon);
        let gap = (got.data.sample(x, z) - slope(51.31, lon)).abs();
        assert!(gap < 0.1, "{gap} m off at {lon}");
    }
    // Another box over the same ground asks for nothing, even with the service closed.
    let closed = service(180.0, true);
    let other = BoundingBox::new(51.305, 8.075, 51.318, 8.095).unwrap();
    let again = ask(&closed, dir.path(), &other).unwrap();
    assert!(again.cache_hit);
    assert!(closed.urls.lock().unwrap().is_empty());
}

#[test]
fn ground_the_service_lacks_is_filled_from_the_worldwide_relief_without_a_step() {
    let dir = tempfile::tempdir().unwrap();
    let bbox = BoundingBox::new(51.30, 8.07, 51.32, 8.10).unwrap();
    let proj = LocalProjection::new(51.31, 8.085).unwrap();
    let got = ask(&service(8.09, false), dir.path(), &bbox).unwrap();
    let share = got.tiles.unwrap().filled_share;
    assert!((0.25..0.45).contains(&share), "{share}");
    assert!(got.data.elevations.iter().all(|v| v.is_finite() && *v > 290.0));
    let at = |lon: f64| {
        let [x, z] = proj.project(51.31, lon);
        got.data.sample(x, z)
    };
    // One cell is 7e-5 degrees: nothing jumps at the edge, and far from it the plain shows.
    let mut lon = 8.0885;
    while lon < 8.0915 {
        assert!((at(lon + 7e-5) - at(lon)).abs() < 25.0, "a step at {lon}");
        lon += 7e-5;
    }
    // 660 m past the edge a fifth of the 1700 m between both reliefs is left.
    assert!((at(8.0995) - 300.0).abs() < 400.0, "{}", at(8.0995));
}

#[test]
fn a_service_with_nothing_here_steps_aside_and_a_closed_one_is_an_error() {
    let bbox = BoundingBox::new(51.30, 8.07, 51.32, 8.10).unwrap();
    let dir = tempfile::tempdir().unwrap();
    assert!(matches!(
        ask(&service(0.0, false), dir.path(), &bbox),
        Err(GeoError::UnsupportedRegion(_))
    ));
    let dir = tempfile::tempdir().unwrap();
    assert!(matches!(
        ask(&service(180.0, true), dir.path(), &bbox),
        Err(GeoError::HttpError { status: Some(503), .. })
    ));
}

#[test]
fn files_are_found_by_their_corner_in_the_native_grid() {
    let bbox = BoundingBox::from_center_radius_m(48.14, 11.58, 900.0).unwrap();
    let tiles = native_tiles(&bbox, NativeCrs::Utm(32), 1000.0);
    let cap = manifest("de-by-bvv").capability(CapabilityKind::Elevation).cloned().unwrap();
    let urls: Vec<String> = tiles.iter().filter_map(|t| fill_template(&cap.url, t)).collect();
    assert!(urls.iter().any(|u| u.ends_with("/691_5334.tif")), "{urls:?}");
    for tile in &tiles {
        let (s, w, n, e) = degrees_of(tile, NativeCrs::Utm(32));
        let (east, north) = NativeCrs::Utm(32).forward(s, w);
        assert!((east - tile.west).abs() < 60.0 && (north - tile.south).abs() < 60.0);
        assert!(n > s && e > w);
    }
}

#[test]
fn a_block_is_looked_for_in_the_big_file_that_holds_it() {
    let bbox = BoundingBox::from_center_radius_m(47.0812, 12.8426, 300.0).unwrap();
    let cap = manifest("at-bev-basemap").capability(CapabilityKind::Elevation).cloned().unwrap();
    let tiles = native_tiles(&bbox, NativeCrs::EuropeEqualArea, cap.tile_size_m.unwrap());
    for tile in &tiles {
        let url = fill_template(&cap.url, &file_of(tile, cap.file_size_m)).unwrap();
        assert!(url.ends_with("mN2650000E4500000.tif"), "{url}");
    }
}

#[test]
fn the_horizon_is_never_asked_of_a_service_of_detail_files() {
    let catalog = ProviderCatalog::builtin_with_sleeper(Arc::new(NoopSleeper)).unwrap();
    let registry = catalog.elevation_registry(service(0.0, true), None);
    for (lat, lon, id, wide) in [
        (48.14, 11.58, "de-by-bvv", None),
        (52.37, 9.73, "de-ni-lgln", None),
        (54.45, -3.21, "gb-environment-agency", None),
        (50.94, 6.96, "de-nw-geobasis", Some(25.0)),
        (47.27, 11.39, "at-bev-basemap", Some(25.0)),
        (46.00, 2.00, "france-ign", Some(5.0)),
        (52.10, 5.80, "nl-pdok", Some(5.0)),
    ] {
        let bbox = BoundingBox::from_center_radius_m(lat, lon, 500.0).unwrap();
        let provider = registry.best_provider_for_bbox(&bbox).unwrap();
        assert_eq!((provider.id(), provider.wide_area_resolution_m()), (id, wide));
    }
}

#[test]
fn a_fine_file_is_averaged_and_its_holes_do_not_leak() {
    let mut values: Vec<f32> = (0..100).map(|i| (i % 10) as f32).collect();
    values[0] = HOLE;
    let raster = GeoRaster::new(0.5, 9.5, 1.0, 1.0, 10, 10, values, Some(HOLE)).unwrap();
    let small = reduce(raster, 5.0).unwrap();
    assert_eq!((small.width, small.height), (2, 2));
    assert_eq!((small.west, small.north, small.d_lon), (2.5, 7.5, 5.0));
    assert!((small.elevations[0] - 50.0 / 24.0).abs() < 1e-5);
    assert_eq!(small.elevations[1], 7.0);
}
