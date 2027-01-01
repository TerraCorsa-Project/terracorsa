// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! El registro declarativo de ortofoto compone la foto sobre el rectángulo métrico de la loseta.
//!
//! La malla pone las UV lineales en `(x, z)` metros (`terrain_uv`), así que la foto tiene que
//! salir igual de lineal en ese rectángulo y no en una caja `(lat, lon)`: lejos del origen de la
//! proyección las dos cosas no coinciden y las casas de la foto se separan de las de OSM.
//! Estas pruebas pasan por el registro de proveedores que usa `pipeline` —el adaptador de PNOA y
//! el proveedor declarativo— con una foto sintética de marcas en coordenadas conocidas.

use std::sync::Arc;

use terracorsa_core_geo::providers::ortho::encode_png_rgb;
use terracorsa_core_geo::{
    decode_ortho_image, local_rect_bounding_box, BoundingBox, HttpMethod, HttpResponse,
    HttpTransport, LocalProjection, OrthoGridTile, OrthoMetricRect, OrthoPhotoRequest,
    ProviderCatalog, Result as GeoResult,
};

/// Color del fondo de la foto sintética.
const BACKGROUND_RGB: [u8; 3] = [40, 90, 140];

/// Lado de la foto de cada tesela global que sirve el transporte de prueba.
const TILE_PIXELS: u32 = 1024;

/// Loseta de prueba a 10 km al este y 5 km al norte del origen: donde la convergencia de
/// meridianos gira la malla respecto a los paralelos (≈ 1,36 mrad).
const FAR_RECT: [f64; 4] = [9_600.0, -5_400.0, 10_200.0, -4_800.0];

/// Marca de la foto: centroide con peso `R` del píxel menos el fondo.
fn measured_xz(
    rgb: &[u8],
    width: u32,
    height: u32,
    rect: [f64; 4],
    (expected_x, expected_z): (f64, f64),
) -> (f64, f64) {
    let span_x = rect[2] - rect[0];
    let span_z = rect[3] - rect[1];
    let exp_col = ((expected_x - rect[0]) / span_x) * f64::from(width) - 0.5;
    let exp_row = ((expected_z - rect[1]) / span_z) * f64::from(height) - 0.5;
    let c0 = (exp_col.round() as i32 - 10).max(0) as u32;
    let c1 = (exp_col.round() as i32 + 10).min(width as i32 - 1) as u32;
    let r0 = (exp_row.round() as i32 - 10).max(0) as u32;
    let r1 = (exp_row.round() as i32 + 10).min(height as i32 - 1) as u32;
    let mut sum_w = 0.0_f64;
    let mut sum_c = 0.0_f64;
    let mut sum_r = 0.0_f64;
    for r in r0..=r1 {
        for c in c0..=c1 {
            let index = ((r * width + c) * 3) as usize;
            let red = rgb[index];
            if red > 120 {
                let weight = f64::from(red) - f64::from(BACKGROUND_RGB[0]);
                sum_w += weight;
                sum_c += weight * f64::from(c);
                sum_r += weight * f64::from(r);
            }
        }
    }
    assert!(
        sum_w > 0.0,
        "no hay marca cerca de ({expected_x:.1}, {expected_z:.1})"
    );
    let u = (sum_c / sum_w + 0.5) / f64::from(width);
    let v = (sum_r / sum_w + 0.5) / f64::from(height);
    (rect[0] + u * span_x, rect[1] + v * span_z)
}

/// Foto sintética: fondo liso y discos blancos en las marcas geográficas dadas.
fn render_markers(
    bbox: BoundingBox,
    width: u32,
    height: u32,
    markers: &[(f64, f64)],
) -> Vec<u8> {
    let inv_two_sigma2 = 1.0 / (2.0 * 0.55 * 0.55);
    let mut canvas = Vec::with_capacity((width * height * 3) as usize);
    for row in 0..height {
        let lat =
            bbox.max_lat - (f64::from(row) + 0.5) / f64::from(height) * (bbox.max_lat - bbox.min_lat);
        let meters_per_degree_x = 111_320.0 * lat.to_radians().cos();
        for col in 0..width {
            let lon = bbox.min_lon
                + (f64::from(col) + 0.5) / f64::from(width) * (bbox.max_lon - bbox.min_lon);
            let mut alpha = 0.0_f64;
            for &(marker_lat, marker_lon) in markers {
                let dy = (lat - marker_lat) * 111_132.0;
                let dx = (lon - marker_lon) * meters_per_degree_x;
                let distance2 = dx * dx + dy * dy;
                if distance2 < 9.0 {
                    alpha = alpha.max((-distance2 * inv_two_sigma2).exp());
                }
            }
            for value in BACKGROUND_RGB {
                let mixed = f64::from(value) * (1.0 - alpha) + 255.0 * alpha;
                canvas.push(mixed.round().clamp(0.0, 255.0) as u8);
            }
        }
    }
    encode_png_rgb(&canvas, width, height).expect("png de la foto sintética")
}

/// Marcas de la prueba: esquinas donde más se nota el giro y el centro.
fn corner_markers(proj: &LocalProjection, rect: [f64; 4]) -> Vec<(f64, f64)> {
    let span_x = rect[2] - rect[0];
    let span_z = rect[3] - rect[1];
    [(0.03, 0.03), (0.97, 0.03), (0.5, 0.5), (0.03, 0.97), (0.97, 0.97)]
        .iter()
        .map(|&(fx, fz)| proj.unproject(rect[0] + fx * span_x, rect[1] + fz * span_z))
        .collect()
}

/// Petición de la foto de la loseta lejana, con o sin el rectángulo métrico.
fn far_request(proj: &LocalProjection, anchored: bool) -> OrthoPhotoRequest {
    OrthoPhotoRequest {
        bbox: local_rect_bounding_box(FAR_RECT, proj).expect("caja de la loseta"),
        width: 2048,
        height: 2048,
        level: 16,
        metric_rect: anchored.then_some(OrthoMetricRect {
            local_rect: FAR_RECT,
            proj: *proj,
        }),
    }
}

/// Error en metros de cada marca contra el rectángulo métrico de la loseta.
fn marker_errors(photo: &[u8], markers: &[(f64, f64)], proj: &LocalProjection) -> Vec<f64> {
    let (width, height, rgb) = decode_ortho_image(photo).expect("png compuesto");
    markers
        .iter()
        .map(|&(lat, lon)| {
            let [x, z] = proj.project(lat, lon);
            let (measured_x, measured_z) = measured_xz(&rgb, width, height, FAR_RECT, (x, z));
            ((measured_x - x).powi(2) + (measured_z - z).powi(2)).sqrt()
        })
        .collect()
}

fn max_error(errors: &[f64]) -> f64 {
    errors.iter().copied().fold(0.0_f64, f64::max)
}

/// Transporte que sirve un `GetMap` de PNOA como foto sintética de marcas.
struct WmsMarkers {
    markers: Vec<(f64, f64)>,
}

impl HttpTransport for WmsMarkers {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> GeoResult<HttpResponse> {
        let query = url.split('?').nth(1).expect("consulta del GetMap");
        let mut bbox = None;
        let mut width = None;
        let mut height = None;
        for pair in query.split('&') {
            let mut parts = pair.splitn(2, '=');
            match (parts.next(), parts.next()) {
                (Some("BBOX"), Some(value)) => {
                    let numbers: Vec<f64> = value
                        .split(',')
                        .map(|number| number.parse().expect("número del BBOX"))
                        .collect();
                    // `CRS:84` va en orden lon, lat (el cliente pide la PNOA con `CRS:84`).
                    bbox = BoundingBox::new(numbers[1], numbers[0], numbers[3], numbers[2]).ok();
                }
                (Some("WIDTH"), Some(value)) => width = value.parse().ok(),
                (Some("HEIGHT"), Some(value)) => height = value.parse().ok(),
                _ => {}
            }
        }
        let body = render_markers(
            bbox.expect("BBOX del GetMap"),
            width.unwrap_or(TILE_PIXELS),
            height.unwrap_or(TILE_PIXELS),
            &self.markers,
        );
        Ok(HttpResponse {
            status: 200,
            body,
            headers: vec![("Content-Type".to_string(), "image/png".to_string())],
        })
    }
}

/// Transporte que sirve teselas XYZ `.../{z}/{x}/{y}.jpg` como foto sintética de marcas.
struct XyzMarkers {
    markers: Vec<(f64, f64)>,
}

impl HttpTransport for XyzMarkers {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> GeoResult<HttpResponse> {
        let path = url.split('?').next().unwrap_or(url);
        let mut parts: Vec<&str> = path.split('/').collect();
        let extension = parts.pop().expect("nombre de tesela");
        let y: u32 = extension
            .trim_end_matches(".jpg")
            .parse()
            .expect("fila de la tesela");
        let x: u32 = parts.pop().expect("columna").parse().expect("columna");
        let level: u8 = parts.pop().expect("nivel").parse().expect("nivel");
        let tile = OrthoGridTile { level, x, y };
        let body = render_markers(
            tile.bbox().expect("caja de la tesela"),
            TILE_PIXELS,
            TILE_PIXELS,
            &self.markers,
        );
        Ok(HttpResponse {
            status: 200,
            body,
            headers: vec![("Content-Type".to_string(), "image/jpeg".to_string())],
        })
    }
}

/// Manifiesto de un proveedor de ortofoto XYZ para la prueba, en su propio directorio.
fn write_xyz_manifest(dir: &std::path::Path) -> std::path::PathBuf {
    let root = dir.join("xx");
    std::fs::create_dir_all(&root).expect("directorio del proveedor");
    let path = root.join("ortho.toml");
    let manifest = r#"
schema = 1
id = "xx-test-xyz"
name = "Test agency — Imagery"
country = "XX"
region_label = "Test"
priority = 90

[coverage]
kind = "bbox"
bbox = [40.3, -3.7, 40.7, -3.3]

[[capability]]
kind = "ortho"
protocol = "xyz"
url = "https://tiles.invalid/ortho"
max_zoom = 16
format = "image/jpeg"
epsg = [3857]
resolution_m = 0.30
max_size = [1024, 1024]
requests_per_second = 4.0
concurrency = 2
max_attempts = 1
compose_round = 12
cache_tag = "xx_test"
attribution = "© Test agency"
checked = "2026-11-19"

[capability.licence]
id = "CC-BY-4.0"
url = "https://creativecommons.org/licenses/by/4.0/"
redistributable = true
commercial = true
share_alike = false
"#;
    std::fs::write(&path, manifest).expect("manifiesto de prueba");
    path
}

#[test]
fn pnoa_registry_composes_the_photo_over_the_metric_rectangle() {
    let proj = LocalProjection::new(40.5, -3.5).expect("proyección");
    let markers = corner_markers(&proj, FAR_RECT);
    let transport = Arc::new(WmsMarkers {
        markers: markers.clone(),
    });
    let catalog = ProviderCatalog::builtin().expect("catálogo de proveedores");
    let registry = catalog.ortho_registry(transport, None);
    let anchored = far_request(&proj, true);
    let provider = registry
        .best_provider_for_bbox(&anchored.bbox)
        .expect("proveedor que cubre la loseta");
    assert_eq!(provider.id(), "spain-ign");

    let anchored_batch = provider.fetch_ortho_tiles_batch(std::slice::from_ref(&anchored), true);
    let anchored_photo = anchored_batch.photos[0]
        .as_ref()
        .expect("foto anclada al rectángulo métrico");
    let anchored_errors = marker_errors(&anchored_photo.data, &markers, &proj);
    assert!(
        max_error(&anchored_errors) < 0.25,
        "las marcas se separan {:.3} m del rectángulo métrico: {anchored_errors:?}",
        max_error(&anchored_errors)
    );

    // Sin el rectángulo métrico la foto se compone en `(lat, lon)` y las esquinas se van más de
    // medio metro: es el defecto que el ancla arregla y lo que esta prueba vigila.
    let geographic = far_request(&proj, false);
    let geographic_batch = provider.fetch_ortho_tiles_batch(std::slice::from_ref(&geographic), true);
    let geographic_photo = geographic_batch.photos[0]
        .as_ref()
        .expect("foto en la caja geográfica");
    let geographic_errors = marker_errors(&geographic_photo.data, &markers, &proj);
    assert!(
        max_error(&geographic_errors) > 0.7,
        "la caja geográfica tendría que desviarse a 10 km al este: {geographic_errors:?}"
    );
}

#[test]
fn declarative_registry_composes_the_photo_over_the_metric_rectangle() {
    let proj = LocalProjection::new(40.5, -3.5).expect("proyección");
    let markers = corner_markers(&proj, FAR_RECT);
    let dir = tempfile::tempdir().expect("directorio temporal");
    write_xyz_manifest(dir.path());
    let transport = Arc::new(XyzMarkers {
        markers: markers.clone(),
    });
    let catalog = ProviderCatalog::from_dir(dir.path()).expect("catálogo del proveedor de prueba");
    let registry = catalog.ortho_registry(transport, None);
    let anchored = far_request(&proj, true);
    let provider = registry
        .best_provider_for_bbox(&anchored.bbox)
        .expect("proveedor declarativo que cubre la loseta");
    assert_eq!(provider.id(), "xx-test-xyz");

    let anchored_batch = provider.fetch_ortho_tiles_batch(std::slice::from_ref(&anchored), true);
    let anchored_photo = anchored_batch.photos[0]
        .as_ref()
        .expect("foto anclada al rectángulo métrico");
    let anchored_errors = marker_errors(&anchored_photo.data, &markers, &proj);
    assert!(
        max_error(&anchored_errors) < 0.25,
        "las marcas se separan {:.3} m del rectángulo métrico: {anchored_errors:?}",
        max_error(&anchored_errors)
    );

    let geographic = far_request(&proj, false);
    let geographic_batch = provider.fetch_ortho_tiles_batch(std::slice::from_ref(&geographic), true);
    let geographic_photo = geographic_batch.photos[0]
        .as_ref()
        .expect("foto en la caja geográfica");
    let geographic_errors = marker_errors(&geographic_photo.data, &markers, &proj);
    assert!(
        max_error(&geographic_errors) > 0.7,
        "la caja geográfica tendría que desviarse a 10 km al este: {geographic_errors:?}"
    );
}
