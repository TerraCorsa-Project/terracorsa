// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La foto aérea se pide en una cuadrícula global: dos cajas desplazadas comparten lo descargado y
//! el reintento solo vuelve a pedir la tesela que falló.

use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use terracorsa_core_geo::{
    decode_ortho_image, ortho_grid_tiles_covering, BoundingBox, HttpMethod, HttpResponse,
    HttpTransport, NoopSleeper, OrthoDiskCache, OrthoPhotoRequest, PnoaWmsClient,
    IGN_PNOA_WMS_BASE_URL, ORTHO_GRID_TILE_PIXELS,
};

/// Un tramo de montaña de prueba, en grados.
const MIN_LAT: f64 = 40.1710;
const MIN_LON: f64 = -5.6290;
const MAX_LAT: f64 = 40.2060;
const MAX_LON: f64 = -5.5240;
/// 0,5 m/px cerca de la ruta, que a esta latitud es el nivel 16 de la cuadrícula.
const LEVEL: u8 = 16;

/// Ortofoto sintética que puede negarse a servir una caja concreta, y que apunta lo que le piden.
struct SyntheticOrtho {
    failing: Mutex<HashSet<String>>,
    requests: Mutex<Vec<(String, u32)>>,
}

impl SyntheticOrtho {
    fn new() -> Self {
        Self {
            failing: Mutex::new(HashSet::new()),
            requests: Mutex::new(Vec::new()),
        }
    }

    fn fail(&self, bbox: &BoundingBox) {
        self.failing
            .lock()
            .expect("fallos")
            .insert(bbox_key(bbox));
    }

    fn requests(&self) -> Vec<(String, u32)> {
        self.requests.lock().expect("peticiones").clone()
    }
}

fn bbox_key(bbox: &BoundingBox) -> String {
    format!(
        "{:.6},{:.6},{:.6},{:.6}",
        bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
    )
}

fn query_param(url: &str, name: &str) -> Option<String> {
    url.split('?')
        .nth(1)?
        .split('&')
        .find_map(|pair| pair.strip_prefix(&format!("{name}=")).map(str::to_string))
}

fn parse_bbox(url: &str) -> BoundingBox {
    let raw = query_param(url, "BBOX").expect("BBOX en la petición WMS");
    let parts: Vec<f64> = raw
        .split(',')
        .map(|part| part.parse::<f64>().expect("BBOX numérico"))
        .collect();
    assert_eq!(parts.len(), 4, "el BBOX tiene cuatro números: {raw}");
    BoundingBox::new(parts[1], parts[0], parts[3], parts[2]).expect("caja del BBOX")
}

/// Imagen de la caja pedida: un degradado que depende solo de la coordenada, para que dos teselas
/// vecinas encajen sin costura.
fn render(bbox: &BoundingBox, width: u32, height: u32) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("cabecera png");
        let mut rows = Vec::with_capacity((width * height * 3) as usize);
        for y in 0..height {
            let lat = bbox.max_lat
                - (f64::from(y) + 0.5) / f64::from(height) * (bbox.max_lat - bbox.min_lat);
            for x in 0..width {
                let lon = bbox.min_lon
                    + (f64::from(x) + 0.5) / f64::from(width) * (bbox.max_lon - bbox.min_lon);
                rows.extend_from_slice(&[
                    (((lon + 5.65) / 0.2) * 255.0).round().clamp(0.0, 255.0) as u8,
                    (((40.25 - lat) / 0.2) * 255.0).round().clamp(0.0, 255.0) as u8,
                    60,
                ]);
            }
        }
        writer.write_image_data(&rows).expect("png");
    }
    out
}

impl HttpTransport for SyntheticOrtho {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> terracorsa_core_geo::Result<HttpResponse> {
        let bbox = parse_bbox(url);
        let width = query_param(url, "WIDTH")
            .and_then(|raw| raw.parse::<u32>().ok())
            .expect("WIDTH");
        let height = query_param(url, "HEIGHT")
            .and_then(|raw| raw.parse::<u32>().ok())
            .expect("HEIGHT");
        self.requests
            .lock()
            .expect("peticiones")
            .push((bbox_key(&bbox), width));

        if self.failing.lock().expect("fallos").contains(&bbox_key(&bbox)) {
            return Ok(HttpResponse {
                status: 502,
                body: b"<html>gateway</html>".to_vec(),
                headers: Vec::new(),
            });
        }
        Ok(HttpResponse {
            status: 200,
            body: render(&bbox, width, height),
            headers: vec![("Content-Type".to_string(), "image/png".to_string())],
        })
    }
}

fn box_a() -> BoundingBox {
    BoundingBox::new(MIN_LAT, MIN_LON, MAX_LAT, MAX_LON).expect("caja")
}

/// La misma caja desplazada 300 m al este.
fn box_b() -> BoundingBox {
    let bbox = box_a();
    let (_, m_lon) = terracorsa_core_geo::LocalProjection::meters_per_degree(bbox.center().0);
    let shift = 300.0 / m_lon;
    BoundingBox::new(
        bbox.min_lat,
        bbox.min_lon + shift,
        bbox.max_lat,
        bbox.max_lon + shift,
    )
    .expect("caja desplazada")
}

fn request(bbox: BoundingBox, side: u32) -> OrthoPhotoRequest {
    OrthoPhotoRequest {
        bbox,
        width: side,
        height: side,
        level: LEVEL,
        metric_rect: None,
    }
}

fn client(transport: Arc<SyntheticOrtho>, cache: &std::path::Path) -> PnoaWmsClient {
    PnoaWmsClient::with_transport_and_cache(
        IGN_PNOA_WMS_BASE_URL,
        transport,
        Some(OrthoDiskCache::new(cache, None)),
    )
    .with_sleeper(Arc::new(NoopSleeper))
    .with_ortho_attempts(1)
}

fn pixel(rgb: &[u8], width: u32, x: u32, y: u32) -> [u8; 3] {
    let index = ((y * width + x) * 3) as usize;
    [rgb[index], rgb[index + 1], rgb[index + 2]]
}

#[test]
fn a_retry_asks_the_ign_only_for_the_global_tile_that_failed() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(SyntheticOrtho::new());
    let client = client(transport.clone(), dir.path());
    let bbox = box_a();
    let tiles = ortho_grid_tiles_covering(&bbox, LEVEL);
    assert!(tiles.len() >= 4, "la caja de prueba ocupa varias teselas");
    let broken = tiles[2];
    let broken_bbox = broken.bbox().expect("caja de la tesela");
    transport.fail(&broken_bbox);

    let first = client
        .fetch_ortho_tile_cached(request(bbox, 512))
        .expect("compuesta con un hueco");
    assert_eq!(first.grid_tiles, tiles.len() as u32);
    assert_eq!(first.grid_missing, 1, "solo una tesela global falló");
    assert!(first.low_quality, "el hueco tiene que apuntarse");
    assert!(!first.cached);
    let downloaded = transport.requests();
    assert_eq!(
        downloaded.len(),
        tiles.len() + 1,
        "cada tesela se pide una vez y la rota dos (completa y respaldo): {downloaded:?}"
    );

    transport.failing.lock().expect("fallos").clear();
    let retried = client
        .fetch_ortho_tile_refresh(request(bbox, 512))
        .expect("reintento");
    let after = transport.requests();
    assert_eq!(
        after.len(),
        downloaded.len() + 1,
        "el reintento solo puede pedir la tesela que falló, no las {tiles:?}: {:?}",
        &after[downloaded.len()..]
    );
    assert_eq!(after.last().expect("última").0, bbox_key(&broken_bbox));
    assert!(!retried.low_quality, "la tesela recuperada ya está completa");
    assert_eq!(retried.grid_missing, 0);
}

#[test]
fn moving_the_box_300_m_reuses_the_global_tiles_it_already_had() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(SyntheticOrtho::new());
    let client = client(transport.clone(), dir.path());

    let first = client.fetch_ortho_tiles_cached(&[request(box_a(), 512)]);
    let first_grid = first.grid.clone();
    assert!(first_grid.tiles > 0, "la primera caja tiene que pedir foto");
    assert_eq!(first_grid.cached, 0, "la caché empieza vacía");
    assert_eq!(first_grid.failed, 0);
    assert_eq!(
        transport.requests().len() as u32,
        first_grid.tiles,
        "una petición por tesela global"
    );

    let second = client.fetch_ortho_tiles_cached(&[request(box_b(), 512)]);
    let second_grid = second.grid.clone();
    assert!(second_grid.tiles > 0);
    assert!(
        second_grid.cached * 4 >= second_grid.tiles * 3,
        "con la caja movida 300 m solo deberían descargarse las teselas nuevas: {:?} de {:?}",
        second_grid,
        first_grid
    );
    let new_requests = transport.requests().len() as u32 - first_grid.tiles;
    assert_eq!(
        new_requests,
        second_grid.tiles - second_grid.cached,
        "no se puede pedir dos veces la misma tesela"
    );

    // Y la foto compuesta sigue teniendo los píxeles en su sitio: el color depende de la
    // coordenada, así que la esquina noroeste de la segunda caja vale lo que su longitud.
    let photo = second.photos[0].as_ref().expect("foto de la segunda caja");
    let (width, height, rgb) = decode_ortho_image(&photo.data).expect("png compuesto");
    assert_eq!((width, height), (photo.width, photo.height));
    let second_bbox = box_b();
    let top_left = pixel(&rgb, width, 0, 0);
    let expected_x = (((second_bbox.min_lon
        + 0.5 / f64::from(width) * (second_bbox.max_lon - second_bbox.min_lon))
        + 5.65)
        / 0.2
        * 255.0)
        .round()
        .clamp(0.0, 255.0) as u8;
    assert!(
        top_left[0].abs_diff(expected_x) <= 4,
        "el primer píxel de la caja movida tiene que ser el de su longitud: {top_left:?} contra {expected_x}"
    );
}

#[test]
fn the_composed_tile_is_a_png_of_the_side_the_texture_needs() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(SyntheticOrtho::new());
    let client = client(transport.clone(), dir.path());
    let photo = client
        .fetch_ortho_tile_cached(request(box_a(), 1024))
        .expect("foto");
    assert_eq!((photo.width, photo.height), (1024, 1024));
    let (width, height, _rgb) = decode_ortho_image(&photo.data).expect("png");
    assert_eq!((width, height), (1024, 1024));
    assert_eq!(ORTHO_GRID_TILE_PIXELS, 1024);
    assert!(!photo.cached);

    let again = client
        .fetch_ortho_tile_cached(request(box_a(), 1024))
        .expect("foto de caché");
    assert!(again.cached, "la segunda lectura sale entera de la caché");
    assert_eq!(again.grid_missing, 0);
}

/// La misma caja desplazada `offset_m` metros al este: cada foto de la tirada mira un trozo
/// distinto, así que una respuesta puesta en el sitio de otra se vería en los bytes.
fn box_shifted(offset_m: f64) -> BoundingBox {
    let bbox = box_a();
    let (_, m_lon) = terracorsa_core_geo::LocalProjection::meters_per_degree(bbox.center().0);
    let shift = offset_m / m_lon;
    BoundingBox::new(
        bbox.min_lat,
        bbox.min_lon + shift,
        bbox.max_lat,
        bbox.max_lon + shift,
    )
    .expect("caja desplazada")
}

#[test]
fn a_batch_of_photos_comes_back_in_the_order_it_was_asked() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(SyntheticOrtho::new());
    let client = client(transport.clone(), dir.path());
    let requests: Vec<OrthoPhotoRequest> = (0..6)
        .map(|index| request(box_shifted(f64::from(index) * 150.0), 512))
        .collect();

    // Las fotos de una tirada se componen a la vez; el orden de la lista es el de las peticiones.
    let batch = client.fetch_ortho_tiles_cached(&requests);
    assert_eq!(batch.photos.len(), requests.len());

    for (index, request) in requests.iter().enumerate() {
        let alone = client
            .fetch_ortho_tile_cached(*request)
            .expect("foto pedida sola");
        let in_batch = batch.photos[index].as_ref().expect("foto compuesta");
        assert_eq!(
            (in_batch.width, in_batch.height),
            (alone.width, alone.height),
            "la foto {index} tiene que ser la de su petición"
        );
        assert!(
            in_batch.data == alone.data,
            "la foto {index} de la tirada no es la misma que pedida sola: {} vs {} bytes",
            in_batch.data.len(),
            alone.data.len()
        );
    }

    // Y pedirla otra vez da exactamente lo mismo: componer una foto no depende de quién la pida.
    let again = client.fetch_ortho_tiles_cached(&requests);
    for (index, photo) in again.photos.iter().enumerate() {
        let photo = photo.as_ref().expect("compuesta");
        let first = batch.photos[index].as_ref().expect("compuesta");
        assert!(
            photo.data == first.data,
            "la foto {index} cambió entre dos tiradas idénticas"
        );
    }
}
