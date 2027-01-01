// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Una tesela que el servidor no sirve a resolución completa se recupera a menor resolución, y
//! volver a pedir el mosaico solo lanza peticiones para las teselas que faltan.

use std::collections::HashSet;
use std::sync::Arc;

use terracorsa_core_geo::{
    decode_ortho_image, ortho_grid_tile_at, ortho_grid_tiles_covering, plan_ortho_mosaic,
    terrain_tile_texture_side, BoundingBox, MockHttpTransport, NoopSleeper, OrthoDiskCache,
    OrthoMosaicRequest, OrthoPhotoRequest, PnoaWmsClient, TerrainPhotoBand,
    IGN_PNOA_WMS_BASE_URL, ORTHO_FALLBACK_TILE_PX, ORTHO_GRID_TILE_PIXELS,
    ORTHO_TILE_FAR_METERS_PER_PIXEL, ORTHO_TILE_MAX_SIDE, ORTHO_TILE_MID_METERS_PER_PIXEL,
    ORTHO_TILE_NEAR_METERS_PER_PIXEL,
};

const REQUEST: OrthoMosaicRequest = OrthoMosaicRequest {
    target_mpp: 1.5,
    max_side: 4096,
    tile_px: 512,
};

/// Nivel de la cuadrícula global para el presupuesto cercano a la latitud de la caja de prueba.
const ORTHO_GRID_LEVEL: u8 = 16;

const GOOD_COLOR: [u8; 3] = [20, 140, 40];
const COARSE_COLOR: [u8; 3] = [30, 60, 200];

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

fn coarse_size(width: u32, height: u32) -> (u32, u32) {
    let long = width.max(height);
    let scale = ORTHO_FALLBACK_TILE_PX as f64 / long as f64;
    (
        ((width as f64 * scale).round() as u32).max(1),
        ((height as f64 * scale).round() as u32).max(1),
    )
}

fn test_bbox() -> BoundingBox {
    BoundingBox::new(40.1700, -5.5500, 40.1900, -5.5300).expect("bbox")
}

fn pixel_at(rgb: &[u8], width: u32, x: u32, y: u32) -> [u8; 3] {
    let index = ((y * width + x) * 3) as usize;
    [rgb[index], rgb[index + 1], rgb[index + 2]]
}

#[test]
fn a_failed_tile_is_filled_with_its_coarse_copy() {
    let bbox = test_bbox();
    let plan = plan_ortho_mosaic(&bbox, REQUEST.target_mpp, REQUEST.max_side, REQUEST.tile_px)
        .expect("plan");
    assert!(plan.tiles.len() >= 4, "the test needs several tiles");

    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    for (index, tile) in plan.tiles.iter().enumerate() {
        let url = helper.build_pnoa_crs84_jpeg_url(&tile.bbox, tile.width, tile.height);
        if index == 1 {
            // La grande no llega; la pequeña de la misma caja sí.
            mock.push_response(url, 502, b"<html>gateway</html>".to_vec());
            let (coarse_w, coarse_h) = coarse_size(tile.width, tile.height);
            mock.push_response(
                helper.build_pnoa_crs84_jpeg_url(&tile.bbox, coarse_w, coarse_h),
                200,
                solid_tile_png(coarse_w, coarse_h, COARSE_COLOR),
            );
        } else {
            mock.push_response(
                url,
                200,
                solid_tile_png(tile.width, tile.height, GOOD_COLOR),
            );
        }
    }

    let client = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone())
        .with_sleeper(Arc::new(NoopSleeper));
    let mosaic = client
        .fetch_ortho_mosaic_cached(bbox, REQUEST)
        .expect("mosaico");

    assert_eq!(
        mosaic.tiles_failed, 0,
        "la tesela caída tiene que llegar en su copia de baja calidad, no quedarse gris"
    );
    assert_eq!(mosaic.tiles_low_quality, 1);
    assert_eq!(mosaic.tiles_total, plan.tiles.len() as u32);

    let (width, height, rgb) = decode_ortho_image(&mosaic.data).unwrap();
    assert_eq!((width, height), (plan.width, plan.height));
    let coarse_tile = &plan.tiles[1];
    assert_eq!(
        pixel_at(
            &rgb,
            width,
            coarse_tile.x + coarse_tile.width / 2,
            coarse_tile.y + coarse_tile.height / 2
        ),
        COARSE_COLOR,
        "la copia de baja calidad no se estiró sobre el hueco"
    );
    let good_tile = &plan.tiles[0];
    assert_eq!(
        pixel_at(
            &rgb,
            width,
            good_tile.x + good_tile.width / 2,
            good_tile.y + good_tile.height / 2
        ),
        GOOD_COLOR
    );

    // La copia se pidió a 256 px de lado largo, no al tamaño completo.
    let coarse_requests: Vec<String> = mock
        .recorded_urls()
        .into_iter()
        .filter(|url| {
            url.contains(&format!(
                "WIDTH={}",
                coarse_size(coarse_tile.width, coarse_tile.height).0
            ))
        })
        .collect();
    assert_eq!(
        coarse_requests.len(),
        1,
        "se esperaba una sola petición a la copia pequeña: {coarse_requests:?}"
    );
}

#[test]
fn a_failed_global_tile_is_filled_with_its_coarse_copy_and_is_cached() {
    let bbox = test_bbox();
    let level = ORTHO_GRID_LEVEL;
    let tiles = ortho_grid_tiles_covering(&bbox, level);
    assert!(tiles.len() >= 4, "la caja de prueba ocupa varias teselas");
    let broken = tiles[1];
    let (coarse_w, coarse_h) = coarse_size(ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS);

    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    for tile in &tiles {
        let tile_bbox = tile.bbox().expect("caja de la tesela");
        let full_url = helper.build_pnoa_crs84_jpeg_url(
            &tile_bbox,
            ORTHO_GRID_TILE_PIXELS,
            ORTHO_GRID_TILE_PIXELS,
        );
        if *tile == broken {
            // La grande no llega; la pequeña de la misma caja sí.
            mock.push_response(full_url, 502, b"<html>gateway</html>".to_vec());
            mock.push_response(
                helper.build_pnoa_crs84_jpeg_url(&tile_bbox, coarse_w, coarse_h),
                200,
                solid_tile_png(coarse_w, coarse_h, COARSE_COLOR),
            );
        } else {
            mock.push_response(
                full_url,
                200,
                solid_tile_png(ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS, GOOD_COLOR),
            );
        }
    }

    let dir = tempfile::tempdir().unwrap();
    let cache = OrthoDiskCache::new(dir.path(), None);
    let client =
        PnoaWmsClient::with_transport_and_cache(IGN_PNOA_WMS_BASE_URL, mock.clone(), Some(cache))
            .with_sleeper(Arc::new(NoopSleeper));
    let photo = client
        .fetch_ortho_tile_cached(OrthoPhotoRequest {
            bbox,
            width: 1024,
            height: 1024,
            level,
            metric_rect: None,
        })
        .expect("loseta compuesta");

    assert!(photo.low_quality, "la copia pequeña tiene que marcarse así");
    assert!(!photo.cached);
    assert_eq!((photo.width, photo.height), (1024, 1024));
    assert_eq!(photo.grid_tiles, tiles.len() as u32);
    assert_eq!(photo.grid_missing, 0, "la copia pequeña cubre el hueco");
    let (rgb_width, _, rgb) = decode_ortho_image(&photo.data).unwrap();

    // El centro de la tesela rota se ve con el color de la copia pequeña, y el de una buena con
    // el de la grande: cada tesela global cae donde le toca.
    for (tile, expected) in [(&broken, COARSE_COLOR), (&tiles[0], GOOD_COLOR)] {
        let (lat, lon) = tile.center();
        let x = ((lon - bbox.min_lon) / (bbox.max_lon - bbox.min_lon) * 1024.0) as u32;
        let y = ((bbox.max_lat - lat) / (bbox.max_lat - bbox.min_lat) * 1024.0) as u32;
        assert_eq!(
            pixel_at(&rgb, rgb_width, x.min(1023), y.min(1023)),
            expected,
            "la tesela {tile:?} no cayó en su sitio"
        );
    }

    let coarse_requests: Vec<String> = mock
        .recorded_urls()
        .into_iter()
        .filter(|url| url.contains(&format!("WIDTH={coarse_w}")))
        .collect();
    assert_eq!(
        coarse_requests.len(),
        1,
        "se esperaba una sola petición a la copia pequeña: {coarse_requests:?}"
    );

    let requests = mock.recorded_urls().len();
    // La segunda lectura, con red, vuelve a pedir la grande: la caché solo tiene la pequeña, y una
    // loseta borrosa no puede durar para siempre.
    let again = client
        .fetch_ortho_tile_cached(OrthoPhotoRequest {
            bbox,
            width: 1024,
            height: 1024,
            level,
            metric_rect: None,
        })
        .expect("loseta de caché");
    assert!(again.cached, "la copia pequeña sigue saliendo del disco");
    assert!(
        again.low_quality,
        "la grande no llegó: la loseta sigue en baja calidad"
    );
    assert_eq!(
        mock.recorded_urls().len(),
        requests + 1,
        "la mejora es un solo intento, no el presupuesto entero de reintentos"
    );

    // Y no insiste más dentro del mismo build: una loseta que falla cuesta una petición.
    let third = client
        .fetch_ortho_tile_cached(OrthoPhotoRequest {
            bbox,
            width: 1024,
            height: 1024,
            level,
            metric_rect: None,
        })
        .expect("loseta de caché");
    assert!(third.low_quality);
    assert_eq!(
        mock.recorded_urls().len(),
        requests + 1,
        "la segunda lectura del mismo build ya no pregunta"
    );
}

#[test]
fn a_refresh_retries_the_full_image_of_a_tile_that_only_had_the_coarse_copy() {
    // Una caja que cabe en una sola tesela global, para que el reintento sea uno a uno.
    let tile = ortho_grid_tile_at(40.17, -5.52, ORTHO_GRID_LEVEL);
    let bbox = tile.bbox().expect("caja de la tesela");
    let (coarse_w, coarse_h) = coarse_size(ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS);
    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    let full_url = helper.build_pnoa_crs84_jpeg_url(
        &bbox,
        ORTHO_GRID_TILE_PIXELS,
        ORTHO_GRID_TILE_PIXELS,
    );
    for _ in 0..3 {
        mock.push_response(full_url.clone(), 502, b"<html>gateway</html>".to_vec());
    }
    mock.push_response(
        helper.build_pnoa_crs84_jpeg_url(&bbox, coarse_w, coarse_h),
        200,
        solid_tile_png(coarse_w, coarse_h, COARSE_COLOR),
    );
    mock.push_response(
        full_url,
        200,
        solid_tile_png(ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS, GOOD_COLOR),
    );
    let dir = tempfile::tempdir().unwrap();
    let cache = OrthoDiskCache::new(dir.path(), None);
    let client =
        PnoaWmsClient::with_transport_and_cache(IGN_PNOA_WMS_BASE_URL, mock.clone(), Some(cache))
            .with_sleeper(Arc::new(NoopSleeper));
    let request = OrthoPhotoRequest {
        bbox,
        width: 512,
        height: 512,
        level: ORTHO_GRID_LEVEL,
        metric_rect: None,
    };

    let coarse = client
        .fetch_ortho_tile_cached(request)
        .expect("copia pequeña");
    assert!(coarse.low_quality);
    let refreshed = client
        .fetch_ortho_tile_refresh(request)
        .expect("reintento completo");
    assert!(!refreshed.low_quality, "el reintento tiene que pedir la grande");
    assert_eq!((refreshed.width, refreshed.height), (512, 512));
    let (width, height, rgb) = decode_ortho_image(&refreshed.data).unwrap();
    assert_eq!(
        ((width, height), pixel_at(&rgb, width, width / 2, height / 2)),
        ((512, 512), GOOD_COLOR)
    );
}

#[test]
fn terrain_tile_side_meets_the_near_and_far_budget() {
    for tile_m in [250.0_f64, 300.0, 400.0, 600.0, 1000.0] {
        let near = terrain_tile_texture_side(tile_m, TerrainPhotoBand::Near);
        let mid = terrain_tile_texture_side(tile_m, TerrainPhotoBand::Mid);
        let far = terrain_tile_texture_side(tile_m, TerrainPhotoBand::Far);
        assert!(near.is_power_of_two() && far.is_power_of_two());
        assert!(near <= ORTHO_TILE_MAX_SIDE && far <= ORTHO_TILE_MAX_SIDE);
        // La banda nítida de una loseta pequeña (lo que mide un cuarto junto a la ruta) llega a
        // la resolución de la foto; en una loseta entera la textura tope se queda algo corta y
        // por eso el pasillo se parte en cuartos.
        assert!(
            tile_m / f64::from(near) <= ORTHO_TILE_NEAR_METERS_PER_PIXEL
                || near == ORTHO_TILE_MAX_SIDE,
            "cerca de {tile_m} m con {near} px da {:.2} m/px",
            tile_m / f64::from(near)
        );
        assert!(
            tile_m / f64::from(mid) <= ORTHO_TILE_MID_METERS_PER_PIXEL,
            "media de {tile_m} m con {mid} px da {:.2} m/px",
            tile_m / f64::from(mid)
        );
        assert!(
            tile_m / f64::from(far) <= ORTHO_TILE_FAR_METERS_PER_PIXEL,
            "lejos de {tile_m} m con {far} px da {:.2} m/px",
            tile_m / f64::from(far)
        );
        assert!(
            far <= mid && mid <= near,
            "la textura de una banda no puede ser más grande que la de la banda más cercana"
        );
    }
}

#[test]
fn a_second_build_only_asks_for_the_tiles_that_are_missing() {
    let dir = tempfile::tempdir().unwrap();
    let cache = OrthoDiskCache::new(dir.path(), None);
    let bbox = test_bbox();
    let plan = plan_ortho_mosaic(&bbox, REQUEST.target_mpp, REQUEST.max_side, REQUEST.tile_px)
        .expect("plan");
    assert!(plan.tiles.len() >= 4, "the test needs several tiles");

    let mock = Arc::new(MockHttpTransport::new());
    let helper = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
    let failed = &plan.tiles[1];
    for (index, tile) in plan.tiles.iter().enumerate() {
        let url = helper.build_pnoa_crs84_jpeg_url(&tile.bbox, tile.width, tile.height);
        if index == 1 {
            // Tres intentos fallidos; el cuarto, cuando la pedimos otra vez, ya llega.
            for _ in 0..3 {
                mock.push_response(url.clone(), 502, b"<html>gateway</html>".to_vec());
            }
            mock.push_response(
                url.clone(),
                200,
                solid_tile_png(tile.width, tile.height, GOOD_COLOR),
            );
            let (coarse_w, coarse_h) = coarse_size(tile.width, tile.height);
            mock.push_response(
                helper.build_pnoa_crs84_jpeg_url(&tile.bbox, coarse_w, coarse_h),
                502,
                b"<html>gateway</html>".to_vec(),
            );
        } else {
            mock.push_response(
                url,
                200,
                solid_tile_png(tile.width, tile.height, GOOD_COLOR),
            );
        }
    }

    let client =
        PnoaWmsClient::with_transport_and_cache(IGN_PNOA_WMS_BASE_URL, mock.clone(), Some(cache))
            .with_sleeper(Arc::new(NoopSleeper));

    let first = client
        .fetch_ortho_mosaic_cached(bbox, REQUEST)
        .expect("mosaico");
    assert_eq!(
        first.tiles_failed, 1,
        "la tesela 502 tiene que quedar en gris"
    );
    assert_eq!(first.tiles_low_quality, 0);
    let requests_after_first = mock.recorded_urls().len();

    let second = client
        .fetch_ortho_mosaic_cached(bbox, REQUEST)
        .expect("mosaico");
    assert_eq!(
        second.tiles_failed, 0,
        "la segunda pasada recupera la tesela"
    );
    assert_eq!(second.tiles_low_quality, 0);
    assert_eq!(
        second.tiles_cached,
        plan.tiles.len() as u32 - 1,
        "las teselas buenas salen de la caché de disco, no de la red"
    );

    let new_requests = mock.recorded_urls()[requests_after_first..].to_vec();
    let distinct: HashSet<&String> = new_requests.iter().collect();
    assert_eq!(
        distinct.len(),
        1,
        "volver a pedir el mosaico solo debe pedir lo que falta: {new_requests:?}"
    );
    assert_eq!(
        distinct.iter().next().copied(),
        Some(&helper.build_pnoa_crs84_jpeg_url(&failed.bbox, failed.width, failed.height)),
        "la única petición nueva tiene que ser la tesela que faltaba, a resolución completa"
    );
}
