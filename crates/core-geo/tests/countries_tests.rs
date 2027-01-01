// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Every country of Europe and Latin America reaches a source for elevation and imagery.

use std::sync::Arc;

use terracorsa_core_geo::{
    country_code_at, ortho_grid_tile_at, BoundingBox, CurlHttpTransport, GeoError, GlobalFallbackProvider,
    LocalProjection, MockHttpTransport, ProviderCatalog,
};

/// One rounded point inside each country, far from any place a stage was built.
const POINTS: &[(f64, f64)] = &[
    (42.5, 1.6), (47.3, 14.5), (50.6, 4.6), (42.7, 25.3), (45.2, 15.8), (35.0, 33.0),
    (49.8, 15.5), (56.0, 9.5), (58.7, 25.5), (62.0, 26.0), (46.0, 2.0), (51.0, 10.0),
    (39.0, 22.0), (47.0, 19.5), (65.0, -18.0), (53.0, -8.0), (43.0, 12.0), (56.9, 25.0),
    (55.3, 23.8), (49.8, 6.1), (35.9, 14.4), (47.2, 28.5), (42.8, 19.3), (52.2, 5.5),
    (41.6, 21.7), (61.0, 9.0), (52.0, 19.0), (40.0, -8.0), (46.0, 25.0), (44.2, 20.9),
    (48.7, 19.5), (46.1, 14.8), (62.0, 15.0), (46.8, 8.2), (53.0, -1.5), (49.0, 32.0),
    (53.5, 28.0), (41.0, 20.0), (44.0, 17.8), (20.0, -100.0), (15.0, -90.8), (17.2, -88.7),
    (14.7, -87.0), (13.7, -88.9), (12.8, -85.5), (10.0, -84.0), (8.5, -80.0), (22.0, -79.0),
    (19.0, -70.5), (19.0, -72.3), (18.2, -66.5), (5.0, -74.0), (8.0, -66.0), (-1.5, -78.5),
    (-13.0, -73.0), (-17.0, -65.0), (-15.0, -48.0), (-23.5, -58.0), (-33.0, -56.0),
    (-35.0, -65.0), (-37.0, -72.0), (-52.0, -71.0), (5.0, -59.0), (4.0, -56.0),
];

#[test]
fn every_country_has_elevation_imagery_and_a_projection() {
    let catalog = ProviderCatalog::builtin().unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    let elevation = catalog.elevation_registry(mock.clone(), None);
    let ortho = catalog.ortho_registry(mock, None);
    for &(lat, lon) in POINTS {
        assert!(country_code_at(lat, lon).is_some(), "{lat} {lon}");
        let bbox = BoundingBox::new(lat - 0.01, lon - 0.01, lat + 0.01, lon + 0.01).unwrap();
        let chain = elevation.providers_for_bbox(&bbox);
        assert_eq!(chain.last().unwrap().id(), "global-fallback", "{lat} {lon}");
        assert!(ortho.best_provider_for_bbox(&bbox).is_some(), "{lat} {lon}");
        let proj = LocalProjection::new(lat, lon).unwrap();
        let [x, z] = proj.project(lat + 0.005, lon - 0.005);
        assert!(x < 0.0 && z < 0.0, "west is -x and north is -z at {lat} {lon}");
        let (back_lat, back_lon) = proj.unproject(x, z);
        assert!((back_lat - lat - 0.005).abs() < 1e-6 && (back_lon - lon + 0.005).abs() < 1e-6);
        let (tx, ty) = GlobalFallbackProvider::lat_lon_to_tile(lat, lon, 12);
        let tile = GlobalFallbackProvider::tile_bounds(12, tx, ty);
        assert!(tile.min_lat <= lat && lat <= tile.max_lat, "{lat} {lon}");
        assert!(tile.min_lon <= lon && lon <= tile.max_lon, "{lat} {lon}");
    }
}

#[test]
fn neighbours_of_a_national_service_are_not_asked_of_it() {
    let catalog = ProviderCatalog::builtin().unwrap();
    let ortho = catalog.ortho_registry(Arc::new(MockHttpTransport::new()), None);
    let best = |lat: f64, lon: f64| {
        let bbox = BoundingBox::new(lat - 0.01, lon - 0.01, lat + 0.01, lon + 0.01).unwrap();
        ortho.best_provider_for_bbox(&bbox).unwrap().id().to_string()
    };
    assert_eq!(best(40.0, -8.0), "pt-dgt", "Portugal");
    assert_eq!(best(51.0, -1.0), "global-fallback", "southern England");
    assert_eq!(best(50.6, 5.5), "global-fallback", "Belgium");
    assert_eq!(best(40.0, -4.0), "spain-ign");
    assert_eq!(best(40.0, -6.8), "spain-ign", "Spain beside the Portuguese frontier");
    assert_eq!(best(46.0, 2.0), "france-ign");
}

#[test]
fn a_grid_of_zeros_from_a_national_service_is_no_coverage() {
    let catalog = ProviderCatalog::builtin().unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    let zeros = "ncols 7\nnrows 7\nxllcenter -4.03\nyllcenter 39.97\ncellsize 0.01\n".to_string()
        + &"0 0 0 0 0 0 0\n".repeat(7);
    mock.push_response("https://servicios.idee.es", 200, zeros.into_bytes());
    let elevation = catalog.elevation_registry(mock, None);
    let bbox = BoundingBox::new(39.99, -4.01, 40.01, -3.99).unwrap();
    let proj = LocalProjection::new(40.0, -4.0).unwrap();
    let chain = elevation.providers_for_bbox(&bbox);
    let result = chain[0].fetch_elevation_cached(&bbox, &proj, 5.0);
    assert!(matches!(result, Err(GeoError::UnsupportedRegion(_))), "{:?}", result.err());
}

#[test]
fn imagery_coarser_than_the_grid_asks_for_the_tile_that_holds_it() {
    let catalog = ProviderCatalog::builtin().unwrap();
    let mock = Arc::new(MockHttpTransport::new());
    let ortho = catalog.ortho_registry(mock.clone(), None);
    let bbox = BoundingBox::new(-35.01, -65.01, -34.99, -64.99).unwrap();
    let provider = ortho.best_provider_for_bbox(&bbox).unwrap();
    let tile = ortho_grid_tile_at(-35.0, -65.0, 16);
    let _ = provider.fetch_ortho_tile(tile, 1024);
    let url = mock.recorded_urls().first().cloned().expect("one request");
    let want = format!("TILEMATRIX=14&TILEROW={}&TILECOL={}", tile.y / 4, tile.x / 4);
    assert!(url.contains(&want), "{url}");
}

/// Real requests, one small box per country: `cargo test ... -- --ignored --nocapture live_`.
/// One relief lookup and one photo tile each, so the public servers are barely touched.
#[test]
#[ignore = "asks the public servers"]
fn live_relief_and_photo_for_a_sample_of_countries() {
    let catalog = ProviderCatalog::builtin().unwrap();
    let transport = Arc::new(CurlHttpTransport {
        user_agent: "geo-client/1.0".to_string(),
        ..CurlHttpTransport::default()
    });
    let elevation = catalog.elevation_registry(transport.clone(), None);
    let ortho = catalog.ortho_registry(transport, None);
    for (name, lat, lon) in [
        ("FR", 45.00, 2.50), ("CH", 46.60, 7.90), ("NL", 52.10, 5.80), ("BE", 50.30, 5.30),
        ("GB", 51.20, -3.60), ("PT", 40.30, -7.60), ("DE", 50.20, 7.20), ("AT", 47.30, 14.50),
        ("IT", 43.50, 11.60), ("NO", 61.00, 9.00), ("IS", 64.50, -19.00), ("GR", 39.60, 21.40),
        ("MT", 35.88, 14.40), ("MX", 19.50, -99.90), ("CR", 10.00, -84.00), ("CO", 5.20, -74.00),
        ("BR", -22.40, -44.60), ("PE", -13.20, -72.20), ("AR", -41.20, -71.40),
        ("CL", -53.00, -71.00), ("UY", -34.40, -55.20), ("GY", 5.00, -59.00),
    ] {
        let bbox = BoundingBox::new(lat - 0.01, lon - 0.01, lat + 0.01, lon + 0.01).unwrap();
        let proj = LocalProjection::new(lat, lon).unwrap();
        let mut relief = "none".to_string();
        for provider in elevation.providers_for_bbox(&bbox) {
            match provider.fetch_elevation_cached(&bbox, &proj, 5.0) {
                Ok(outcome) => {
                    let (min, max) = outcome.data.min_max();
                    relief = format!("{} {min:.0}..{max:.0} m", provider.id());
                    break;
                }
                Err(error) => println!("  {name} {}: {:.160}", provider.id(), error.to_string()),
            }
        }
        let provider = ortho.best_provider_for_bbox(&bbox).unwrap();
        let tile = ortho_grid_tile_at(lat, lon, 16);
        let photo = match provider.fetch_ortho_tile(tile, 256) {
            Ok(bytes) => format!("{} {} bytes", provider.id(), bytes.len()),
            Err(error) => format!("{} {:.160}", provider.id(), error.to_string()),
        };
        println!("{name} | relief {relief} | photo {photo}");
    }
}
