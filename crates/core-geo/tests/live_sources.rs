// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Asks the real services for a small box each. Never part of the normal run: it needs the
//! network and the patience of public servers. Run it after touching a manifest:
//!
//! `cargo test -p terracorsa-core-geo --test live_sources -- --ignored --nocapture`
//!
//! `LIVE_ONLY=at,us` keeps the providers whose id starts so; `LIVE_OUT=<dir>` saves the photos.

use std::sync::Arc;
use std::time::{Duration, Instant};

use terracorsa_core_geo::providers::{
    ortho_grid_tile_at, CapabilityKind, CurlHttpTransport, ElevationDiskCache, HttpTransport,
    ProviderCatalog,
};
use terracorsa_core_geo::{BoundingBox, LocalProjection};

/// Provider, a summit or pass, its published height, and how far the relief may be from it.
const SPOTS: &[(&str, &str, f64, f64, f64, f64)] = &[
    ("gb-environment-agency", "Scafell Pike", 54.4542, -3.2116, 978.0, 6.0),
    ("gb-datamap-wales", "Yr Wyddfa", 53.0685, -4.0763, 1085.0, 6.0),
    ("de-by-bvv", "Grosser Arber", 49.1125, 13.1361, 1456.0, 8.0),
    ("de-nw-geobasis", "Kahler Asten", 51.1805, 8.4890, 842.0, 6.0),
    ("de-ni-lgln", "Wurmberg", 51.7570, 10.6180, 971.0, 10.0),
    ("de-bb-lgb", "Hagelberg", 52.1386, 12.5171, 200.0, 6.0),
    ("de-mv-laiv", "Helpter Berge", 53.4867, 13.6092, 179.0, 6.0),
    ("de-he-hvbg", "Wasserkuppe", 50.4980, 9.9380, 950.0, 8.0),
    ("de-sn-geosn", "Fichtelberg", 50.4290, 12.9540, 1215.0, 60.0),
    ("de-th-gdi", "Grosser Beerberg", 50.6600, 10.7480, 983.0, 60.0),
    ("de-rp-lvermgeo", "Erbeskopf", 49.7295, 7.0890, 816.0, 60.0),
    ("de-bw-lgl", "Feldberg", 47.8739, 8.0045, 1493.0, 8.0),
    ("it-bz-province", "Penser Joch", 46.8188, 11.4413, 2211.0, 20.0),
    ("at-bev-basemap", "Hochtor", 47.0812, 12.8426, 2504.0, 40.0),
    ("be-digitaal-vlaanderen", "Kemmelberg", 50.7790, 2.8130, 154.0, 6.0),
    ("pl-gugik", "Turbacz", 49.5428, 20.1114, 1310.0, 8.0),
    ("cz-cuzk", "Praded", 50.0831, 17.2309, 1491.0, 6.0),
    ("no-kartverket", "Galdhopiggen", 61.6365, 8.3125, 2469.0, 8.0),
    ("si-gurs", "Vrsic", 46.4336, 13.7436, 1611.0, 60.0),
    ("pt-dgt", "Torre", 40.3219, -7.6130, 1993.0, 60.0),
    ("us-usgs", "Pikes Peak", 38.8405, -105.0442, 4302.0, 8.0),
];

#[test]
#[ignore = "asks the real services"]
fn every_source_answers_a_known_height_and_a_photo() {
    let only = std::env::var("LIVE_ONLY").unwrap_or_default();
    let out = std::env::var("LIVE_OUT").ok();
    let transport: Arc<dyn HttpTransport> = Arc::new(CurlHttpTransport {
        max_time: Duration::from_secs(75),
        ..CurlHttpTransport::default()
    });
    let dir = tempfile::tempdir().unwrap();
    let catalog = ProviderCatalog::builtin().unwrap();
    let reliefs = catalog.elevation_registry(
        Arc::clone(&transport),
        Some(ElevationDiskCache::new(dir.path(), None)),
    );
    let photos = catalog.ortho_registry(transport, None);
    let mut failures = Vec::new();
    for &(id, place, lat, lon, height, tolerance) in SPOTS {
        if !only.is_empty() && !only.split(',').any(|p| id.starts_with(p)) {
            continue;
        }
        let bbox = BoundingBox::from_center_radius_m(lat, lon, 600.0).unwrap();
        let proj = LocalProjection::new(lat, lon).unwrap();
        // The summit is the highest node near the point: published positions are rounded.
        let mut heights = Vec::new();
        for provider in reliefs.providers_for_bbox(&bbox) {
            let started = Instant::now();
            match provider.fetch_elevation_cached(&bbox, &proj, 5.0) {
                Ok(got) => {
                    let mut top = f32::MIN;
                    for i in -10..=10 {
                        for j in -10..=10 {
                            top = top.max(got.data.sample(f64::from(i) * 5.0, f64::from(j) * 5.0));
                        }
                    }
                    println!(
                        "{id} {place}: {} says {top:.1} m (published {height}), centre {:.1}, cell {:.1} m, {:?}, {:.1} s",
                        provider.id(),
                        got.data.sample(0.0, 0.0),
                        got.data.cell_size_x,
                        got.tiles,
                        started.elapsed().as_secs_f64()
                    );
                    heights.push((provider.id().to_string(), f64::from(top)));
                }
                Err(e) => println!("{id} {place}: {} failed: {e}", provider.id()),
            }
        }
        let has = |kind| catalog.attribution_for(id, kind).is_some();
        let wanted = if has(CapabilityKind::Elevation) { id } else { "global-fallback" };
        match heights.first() {
            Some((first, top)) if first == wanted && (top - height).abs() <= tolerance => {}
            other => failures.push(format!("{id}: relief {other:?}, published {height}")),
        }

        if !has(CapabilityKind::Ortho) {
            continue;
        }
        let provider = photos.best_provider_for_bbox(&bbox).unwrap();
        let tile = ortho_grid_tile_at(lat, lon, 16);
        match provider.fetch_ortho_tile(tile, 1024) {
            Ok(bytes) if provider.id() == id => {
                println!("{id} {place}: photo of {} bytes", bytes.len());
                if let Some(out) = &out {
                    let ext = if bytes.starts_with(b"\x89PNG") { "png" } else { "jpg" };
                    std::fs::write(format!("{out}/{id}.{ext}"), bytes).unwrap();
                }
            }
            Ok(_) => failures.push(format!("{id}: photo answered by {}", provider.id())),
            Err(e) => failures.push(format!("{id}: photo {e}")),
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}
