// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Una loseta que se guardó en su copia pequeña porque la grande no llegó no se queda así para
//! siempre: el build siguiente, si hay red, la vuelve a pedir a resolución completa y la sustituye;
//! sin red la sirve tal cual y lo dice.

use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use terracorsa_core_geo::{
    decode_ortho_image, ortho_grid_tiles_covering, BoundingBox, DegradedRetryLedger, GeoError,
    HttpMethod, HttpResponse, HttpTransport, NoopSleeper, OrthoDiskCache, OrthoGridTile,
    OrthoPhotoRequest, PnoaWmsClient, IGN_PNOA_WMS_BASE_URL, ORTHO_FALLBACK_TILE_PX,
    ORTHO_GRID_TILE_PIXELS,
};

/// Nivel de la cuadrícula global para la caja de prueba (unos 0,5 m/px a esta latitud).
const LEVEL: u8 = 16;

/// Una caja de algo más de medio kilómetro: cae en varias teselas globales.
fn test_bbox() -> BoundingBox {
    BoundingBox::new(40.1800, -5.5800, 40.1850, -5.5730).expect("caja de prueba")
}

/// Clave de caja con la misma precisión que el `BBOX` de la petición WMS.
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
    let raw = query_param(url, "BBOX").expect("BBOX en la petición");
    let parts: Vec<f64> = raw
        .split(',')
        .map(|part| part.parse::<f64>().expect("BBOX numérico"))
        .collect();
    assert_eq!(parts.len(), 4, "el BBOX tiene cuatro números: {raw}");
    BoundingBox::new(parts[1], parts[0], parts[3], parts[2]).expect("caja del BBOX")
}

/// Imagen de la caja pedida, con el color de cada píxel atado a su coordenada.
fn render(bbox: &BoundingBox, width: u32, height: u32) -> Vec<u8> {
    let mut pixels = Vec::with_capacity((width * height * 3) as usize);
    for y in 0..height {
        let lat =
            bbox.max_lat - (f64::from(y) + 0.5) / f64::from(height) * (bbox.max_lat - bbox.min_lat);
        for x in 0..width {
            let lon = bbox.min_lon
                + (f64::from(x) + 0.5) / f64::from(width) * (bbox.max_lon - bbox.min_lon);
            pixels.extend_from_slice(&[
                (((lon + 5.65) / 0.2) * 255.0).round().clamp(0.0, 255.0) as u8,
                (((40.25 - lat) / 0.2) * 255.0).round().clamp(0.0, 255.0) as u8,
                60,
            ]);
        }
    }
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("cabecera png");
        writer.write_image_data(&pixels).expect("png");
    }
    out
}

/// Servicio de foto falso: sabe qué cajas se le atragantan a resolución completa y apunta lo que
/// le piden, para que la prueba no dependa de ninguna red.
#[derive(Default)]
struct FakePnoa {
    /// Cajas cuyo tamaño completo no llega (se corta por tiempo, como el servicio real).
    too_slow: Mutex<HashSet<String>>,
    /// Peticiones recibidas: caja y ancho pedido.
    requests: Mutex<Vec<(String, u32)>>,
}

impl FakePnoa {
    fn new() -> Self {
        Self::default()
    }

    /// El tamaño completo de esta caja se corta por tiempo; su copia pequeña sí llega.
    fn time_out(&self, bbox: &BoundingBox) {
        self.too_slow
            .lock()
            .expect("cajas lentas")
            .insert(bbox_key(bbox));
    }

    /// El servicio vuelve a servir el tamaño completo.
    fn heal(&self) {
        self.too_slow.lock().expect("cajas lentas").clear();
    }

    fn requests(&self) -> Vec<(String, u32)> {
        self.requests.lock().expect("peticiones").clone()
    }

    /// Peticiones a resolución completa de una caja concreta.
    fn full_requests(&self, bbox: &BoundingBox) -> usize {
        let key = bbox_key(bbox);
        self.requests()
            .into_iter()
            .filter(|(asked, width)| *asked == key && *width >= ORTHO_GRID_TILE_PIXELS)
            .count()
    }
}

impl HttpTransport for FakePnoa {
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

        let slow = width >= ORTHO_GRID_TILE_PIXELS
            && self
                .too_slow
                .lock()
                .expect("cajas lentas")
                .contains(&bbox_key(&bbox));
        if slow {
            return Err(GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: "operation timed out".to_string(),
            });
        }
        Ok(HttpResponse {
            status: 200,
            body: render(&bbox, width, height),
            headers: vec![("Content-Type".to_string(), "image/png".to_string())],
        })
    }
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

fn client(transport: Arc<FakePnoa>, dir: &std::path::Path, online: bool) -> PnoaWmsClient {
    PnoaWmsClient::with_transport_and_cache(
        IGN_PNOA_WMS_BASE_URL,
        transport,
        Some(OrthoDiskCache::new(dir, None)),
    )
    .with_sleeper(Arc::new(NoopSleeper))
    .with_ortho_attempts(1)
    .with_degraded_refresh(online)
}

fn cache_of(dir: &std::path::Path) -> OrthoDiskCache {
    OrthoDiskCache::new(dir, None)
}

fn full_key(tile: &OrthoGridTile) -> String {
    tile.cache_key("pnoa", ORTHO_GRID_TILE_PIXELS)
}

fn coarse_key(tile: &OrthoGridTile) -> String {
    tile.cache_key("pnoa", ORTHO_FALLBACK_TILE_PX)
}

/// El primer build: el tamaño completo de una tesela se corta por tiempo, la copia de 256 px sí
/// llega, y queda guardada como tal con su nota. Devuelve la tesela que se quedó a medias.
fn first_build_that_times_out(transport: &Arc<FakePnoa>, dir: &std::path::Path) -> OrthoGridTile {
    let bbox = test_bbox();
    let tiles = ortho_grid_tiles_covering(&bbox, LEVEL);
    assert!(tiles.len() >= 2, "la caja de prueba ocupa varias teselas");
    let broken = tiles[1];
    transport.time_out(&broken.bbox().expect("caja de la tesela"));

    let client = client(Arc::clone(transport), dir, true);
    let batch = client.fetch_ortho_tiles_cached(&[request(bbox, 512)]);
    let photo = batch.photos[0].as_ref().expect("loseta compuesta");
    assert!(
        photo.low_quality,
        "la tesela que se cortó por tiempo tiene que marcarse en baja calidad"
    );
    assert_eq!(batch.grid.improved, 0, "no hay nada que mejorar todavía");
    assert_eq!(
        batch.grid.low_quality, 1,
        "solo la tesela cortada va en baja calidad: {:?}",
        batch.grid
    );
    broken
}

#[test]
fn a_timed_out_tile_is_kept_at_256_px_with_a_note_saying_so() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let broken = first_build_that_times_out(&transport, dir.path());

    let cache = cache_of(dir.path());
    assert!(
        !cache.has(&full_key(&broken)),
        "la grande no llegó: no puede haber copia completa"
    );
    assert!(
        cache.has(&coarse_key(&broken)),
        "la copia de respaldo tiene que quedar en la caché"
    );
    let note = cache
        .degraded(&coarse_key(&broken))
        .expect("la copia pequeña tiene que llevar su nota");
    assert_eq!(note.requested_side, ORTHO_GRID_TILE_PIXELS);
    assert_eq!(note.stored_side, ORTHO_FALLBACK_TILE_PX);
    assert!(note.is_degraded(), "256 px no es el tamaño que se pidió");
}

#[test]
fn the_next_build_with_network_takes_the_full_size_and_replaces_the_blurred_copy() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let broken = first_build_that_times_out(&transport, dir.path());
    let asked_before = transport.full_requests(&broken.bbox().expect("caja"));

    // El servicio se recupera y llega el build siguiente, con red: la loseta se vuelve a pedir.
    transport.heal();
    let client = client(Arc::clone(&transport), dir.path(), true);
    let batch = client.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    let photo = batch.photos[0].as_ref().expect("loseta compuesta");

    assert!(!photo.low_quality, "la loseta recuperada ya no va borrosa");
    assert_eq!(
        batch.grid.improved, 1,
        "la loseta que estaba en baja calidad tiene que contarse como mejorada: {:?}",
        batch.grid
    );
    assert_eq!(batch.grid.low_quality, 0, "{:?}", batch.grid);
    assert_eq!(
        transport.full_requests(&broken.bbox().expect("caja")),
        asked_before + 1,
        "una sola petición nueva, a resolución completa"
    );

    // La caché guarda la buena y ya no guarda la borrosa.
    let cache = cache_of(dir.path());
    let (bytes, _) = cache
        .get(&full_key(&broken))
        .expect("la copia completa tiene que quedar en la caché");
    let (width, height, _) = decode_ortho_image(&bytes).expect("png");
    assert_eq!(
        (width, height),
        (ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS),
        "la copia guardada tiene que ser la del tamaño pedido"
    );
    assert!(
        !cache.has(&coarse_key(&broken)),
        "la copia pequeña sobra cuando ya está la buena"
    );
    assert_eq!(cache.degraded(&coarse_key(&broken)), None);
}

#[test]
fn an_offline_build_serves_the_blurred_copy_and_does_not_ask_the_network() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let broken = first_build_that_times_out(&transport, dir.path());
    let asked_before = transport.requests().len();

    let client = client(Arc::clone(&transport), dir.path(), false);
    let batch = client.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    let photo = batch.photos[0].as_ref().expect("loseta compuesta");

    assert!(
        photo.low_quality,
        "sin red se sirve la copia de baja calidad, no un hueco"
    );
    assert_eq!(batch.grid.improved, 0);
    assert_eq!(
        batch.grid.low_quality, 1,
        "la loseta sigue en baja calidad: {:?}",
        batch.grid
    );
    assert_eq!(
        transport.requests().len(),
        asked_before,
        "un build sin red no puede pedir nada"
    );
    // Y la copia de la caché sigue entera, con su nota.
    let cache = cache_of(dir.path());
    assert!(cache.has(&coarse_key(&broken)));
    assert!(cache.degraded(&coarse_key(&broken)).is_some());
}

#[test]
fn a_tile_that_keeps_failing_is_asked_for_again_only_once_per_build() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let broken = first_build_that_times_out(&transport, dir.path());
    let tile_bbox = broken.bbox().expect("caja");
    let asked_before = transport.full_requests(&tile_bbox);

    // Segundo build, con red, y el servicio sigue cortándose: un solo intento.
    let client = client(Arc::clone(&transport), dir.path(), true);
    let batch = client.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    assert_eq!(batch.grid.improved, 0);
    assert_eq!(batch.grid.low_quality, 1, "{:?}", batch.grid);
    assert_eq!(
        transport.full_requests(&tile_bbox),
        asked_before + 1,
        "la mejora es un único intento por build"
    );

    // Y el mismo build no la vuelve a pedir aunque recorra la rejilla otra vez.
    let again = client.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    assert_eq!(again.grid.improved, 0);
    assert_eq!(
        transport.full_requests(&tile_bbox),
        asked_before + 1,
        "una loseta que sigue fallando se pide una vez por build, no una por pasada"
    );
}

#[test]
fn two_passes_of_the_same_build_share_the_ledger_and_ask_only_once() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let broken = first_build_that_times_out(&transport, dir.path());
    let tile_bbox = broken.bbox().expect("caja");
    let asked_before = transport.full_requests(&tile_bbox);

    // Un build recorre la rejilla dos veces (pasillo y paisaje): la mejora de una loseta se pide
    // una vez por build, no una por pasada.
    let ledger = DegradedRetryLedger::new();
    let corridor = client(Arc::clone(&transport), dir.path(), true).with_degraded_ledger(ledger.clone());
    let landscape = client(Arc::clone(&transport), dir.path(), true).with_degraded_ledger(ledger);

    let first = corridor.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    assert_eq!(first.grid.low_quality, 1, "{:?}", first.grid);
    assert_eq!(transport.full_requests(&tile_bbox), asked_before + 1);

    let second = landscape.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    assert_eq!(second.grid.low_quality, 1, "{:?}", second.grid);
    assert_eq!(
        transport.full_requests(&tile_bbox),
        asked_before + 1,
        "la segunda pasada del mismo build no vuelve a pedirla"
    );
}

#[test]
fn a_blurred_copy_saved_without_a_note_by_an_older_build_is_improved_too() {
    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    let bbox = test_bbox();
    let tiles = ortho_grid_tiles_covering(&bbox, LEVEL);
    let broken = tiles[1];
    let tile_bbox = broken.bbox().expect("caja de la tesela");

    // La caché de un build anterior: la copia pequeña está en disco, pero sin nota que la delate.
    let cache = cache_of(dir.path());
    cache
        .put(&coarse_key(&broken), &render(&tile_bbox, 256, 256))
        .expect("copia pequeña");
    assert_eq!(cache.degraded(&coarse_key(&broken)), None);

    let client = client(Arc::clone(&transport), dir.path(), true);
    let batch = client.fetch_ortho_tiles_cached(&[request(bbox, 512)]);
    assert_eq!(
        batch.grid.improved, 1,
        "sin nota también se reconoce que la loseta está a medias: {:?}",
        batch.grid
    );
    assert_eq!(batch.grid.low_quality, 0, "{:?}", batch.grid);
    assert!(
        cache.has(&full_key(&broken)),
        "la copia completa tiene que quedar en la caché"
    );
    assert!(!cache.has(&coarse_key(&broken)), "la borrosa se va");
}

#[test]
fn a_good_cached_copy_is_never_touched_nor_replaced_by_a_worse_one() {    let dir = tempfile::tempdir().expect("carpeta");
    let transport = Arc::new(FakePnoa::new());
    // El primer build se lo lleva todo.
    let first = client(Arc::clone(&transport), dir.path(), true);
    let batch = first.fetch_ortho_tiles_cached(&[request(test_bbox(), 512)]);
    assert_eq!(batch.grid.failed, 0);
    assert_eq!(batch.grid.low_quality, 0);
    let asked_after_first = transport.requests().len();

    // Ahora el servicio solo sirve la copia pequeña: el build siguiente no puede degradar nada de
    // lo que ya está bueno en la caché.
    let bbox = test_bbox();
    for tile in ortho_grid_tiles_covering(&bbox, LEVEL) {
        transport.time_out(&tile.bbox().expect("caja de la tesela"));
    }
    let second = client(Arc::clone(&transport), dir.path(), true);
    let batch = second.fetch_ortho_tiles_cached(&[request(bbox, 512)]);
    assert_eq!(batch.grid.low_quality, 0, "{:?}", batch.grid);
    assert_eq!(batch.grid.failed, 0);
    assert_eq!(
        transport.requests().len(),
        asked_after_first,
        "con la copia buena en disco no se pregunta nada"
    );

    let cache = cache_of(dir.path());
    for tile in ortho_grid_tiles_covering(&bbox, LEVEL) {
        assert!(cache.has(&full_key(&tile)), "la copia buena sigue ahí");
        assert!(
            !cache.has(&coarse_key(&tile)),
            "no puede aparecer una copia peor al lado de la buena"
        );
    }
}
