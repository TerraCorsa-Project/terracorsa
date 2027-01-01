// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Georreferencia de punta a punta de la foto aérea por loseta.
//!
//! Una ortofoto sintética se sirve como una tesela WMS por baldosa de terreno, se decodifica la
//! que cubre un edificio sintético y se compara con las UV que el generador de mallas escribe en
//! esa baldosa: el píxel que cae bajo el edificio tiene que ser la marca que la foto tiene en su
//! coordenada, y la UV local de la loseta, no la de la caja entera.

use std::sync::{Arc, Mutex};

use terracorsa_ac_formats::{terrain_tile_from_mesh_name, TerrainTileKey};
use terracorsa_core_geo::{
    decode_ortho_image, terrain_tile_texture_side, BoundingBox, HttpMethod, HttpResponse,
    HttpTransport, LocalProjection, PnoaWmsClient, TerrainPhotoBand,
};
use terracorsa_pipeline::{plan_terrain_tiles, terrain_uv_bounds};
use terracorsa_road_solver::{
    solve_all, terrain_uv, BuildingInput, ElevationSolverConfig, GeneratedChunk, GeneratedScene,
    HighwayKind, MeshData, MeshGenConfig, MeshMaterial, Point2, RoadInput, RoadSurfaceType,
    SurfaceKind, TrackMode,
};

/// Marca de la foto: un disco rojo en la coordenada del edificio sintético.
const MARKER_RGB: [u8; 3] = [255, 32, 32];
/// Fondo de la foto: verde de campo, nunca confundible con la marca.
const BACKGROUND_RGB: [u8; 3] = [96, 120, 72];
/// Radio de la marca en metros.
const MARKER_RADIUS_M: f64 = 20.0;

/// Ortofoto sintética: fondo liso y un disco rojo en `(marker_lat, marker_lon)`.
struct SyntheticOrtho {
    marker_lat: f64,
    marker_lon: f64,
    requested: Mutex<Vec<(u32, u32)>>,
}

impl SyntheticOrtho {
    fn color_at(&self, lat: f64, lon: f64) -> [u8; 3] {
        let (m_lat, m_lon) = LocalProjection::meters_per_degree(self.marker_lat);
        let dx = (lon - self.marker_lon) * m_lon;
        let dz = (lat - self.marker_lat) * m_lat;
        if (dx * dx + dz * dz).sqrt() <= MARKER_RADIUS_M {
            MARKER_RGB
        } else {
            BACKGROUND_RGB
        }
    }

    /// Imagen de la caja pedida: el suroeste en la primera columna y el noroeste en la primera
    /// fila.
    fn render(&self, bbox: BoundingBox, width: u32, height: u32) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, width, height);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            let mut rows = Vec::with_capacity((width * height * 3) as usize);
            for y in 0..height {
                let lat =
                    bbox.max_lat - (y as f64 + 0.5) / height as f64 * (bbox.max_lat - bbox.min_lat);
                for x in 0..width {
                    let lon = bbox.min_lon
                        + (x as f64 + 0.5) / width as f64 * (bbox.max_lon - bbox.min_lon);
                    rows.extend_from_slice(&self.color_at(lat, lon));
                }
            }
            writer.write_image_data(&rows).expect("png data");
        }
        out
    }
}

fn query_param(url: &str, name: &str) -> Option<String> {
    url.split('?')
        .nth(1)?
        .split('&')
        .find_map(|pair| pair.strip_prefix(&format!("{name}=")).map(str::to_string))
}

fn num_param<T: std::str::FromStr>(url: &str, name: &str) -> Option<T> {
    query_param(url, name).and_then(|raw| raw.parse().ok())
}

impl HttpTransport for SyntheticOrtho {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> terracorsa_core_geo::Result<HttpResponse> {
        let raw = query_param(url, "BBOX").expect("BBOX in the WMS request");
        assert!(
            url.contains("VERSION=1.3.0") && url.contains("CRS=CRS:84"),
            "la petición WMS tiene que ir en CRS:84"
        );
        let parts: Vec<f64> = raw
            .split(',')
            .map(|p| p.parse::<f64>().expect("numeric BBOX"))
            .collect();
        assert_eq!(parts.len(), 4, "WMS BBOX has four numbers");
        assert!(
            (-180.0..0.0).contains(&parts[0]) && (35.0..44.0).contains(&parts[1]),
            "el BBOX no viene en orden lon/lat: {raw}"
        );
        let bbox = BoundingBox::new(parts[1], parts[0], parts[3], parts[2]).expect("bbox");
        let width = num_param::<u32>(url, "WIDTH").expect("WIDTH");
        let height = num_param::<u32>(url, "HEIGHT").expect("HEIGHT");
        self.requested
            .lock()
            .expect("requested tiles")
            .push((width, height));
        Ok(HttpResponse {
            status: 200,
            body: self.render(bbox, width, height),
            headers: vec![("Content-Type".to_string(), "image/png".to_string())],
        })
    }
}

fn pixel_at(rgb: &[u8], width: u32, x: u32, y: u32) -> [u8; 3] {
    let index = ((y * width + x) * 3) as usize;
    [rgb[index], rgb[index + 1], rgb[index + 2]]
}

fn is_marker(color: [u8; 3]) -> bool {
    color
        .iter()
        .zip(MARKER_RGB)
        .all(|(a, b)| a.abs_diff(b) <= 2)
}

/// Centroide (en píxeles) de la marca tal y como quedó en la tesela.
fn marker_centroid(rgb: &[u8], width: u32, height: u32) -> (f64, f64, usize) {
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    let mut count = 0_usize;
    for y in 0..height {
        for x in 0..width {
            if is_marker(pixel_at(rgb, width, x, y)) {
                sum_x += x as f64 + 0.5;
                sum_y += y as f64 + 0.5;
                count += 1;
            }
        }
    }
    (sum_x / count as f64, sum_y / count as f64, count)
}

struct Case {
    name: &'static str,
    bbox: BoundingBox,
    terrain_step_m: f64,
    cell_size_m: f64,
}

fn cases() -> Vec<Case> {
    vec![
        Case {
            name: "caja pequeña",
            // Un tramo de montaña cualquiera: 700 m de este a oeste y 500 m de norte a sur.
            bbox: BoundingBox::new(40.0000, -4.0200, 40.0045, -4.0118).expect("bbox pequeña"),
            terrain_step_m: 10.0,
            cell_size_m: 250.0,
        },
        Case {
            name: "caja grande",
            // 8,7 km × 3,7 km: antes pedía una sola textura enorme; ahora son losetas.
            bbox: BoundingBox::new(40.0000, -4.0500, 40.0333, -3.9463).expect("bbox grande"),
            terrain_step_m: 20.0,
            cell_size_m: 600.0,
        },
    ]
}

/// La loseta de foto a la que pertenece una malla de terreno: su celda y, cuando la celda se parte
/// en cuartos junto a la ruta, el cuarto que es.
fn tile_key(mesh_name: &str) -> TerrainTileKey {
    terrain_tile_from_mesh_name(mesh_name)
        .unwrap_or_else(|| panic!("no es una loseta de terreno: {mesh_name}"))
}

fn run_case(case: &Case) {
    let bbox = case.bbox;
    let (origin_lat, origin_lon) = bbox.center();
    let proj = LocalProjection::new(origin_lat, origin_lon).expect("projection");

    // El edificio no está en el centro de la caja: un giro o un desplazamiento se ven.
    let marker_lat = bbox.min_lat + 0.36 * (bbox.max_lat - bbox.min_lat);
    let marker_lon = bbox.min_lon + 0.63 * (bbox.max_lon - bbox.min_lon);
    let (building_x, building_z) = {
        let p = proj.project(marker_lat, marker_lon);
        (p[0], p[1])
    };

    // Escena sintética: una carretera y un edificio justo en la marca.
    let half = (bbox.height_m() * 0.18).clamp(40.0, 120.0);
    let road_z = building_z + 150.0;
    let road = RoadInput {
        id: 1,
        name: Some("tramo de montaña de prueba".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2, 3],
        points: vec![
            Point2::new(building_x - 400.0, road_z),
            Point2::new(building_x, road_z),
            Point2::new(building_x + 400.0, road_z),
        ],
    };
    let building = BuildingInput {
        id: 7,
        polygon: vec![
            Point2::new(building_x - half, building_z - half),
            Point2::new(building_x + half, building_z - half),
            Point2::new(building_x + half, building_z + half),
            Point2::new(building_x - half, building_z + half),
        ],
        height_m: 9.0,
        levels: Some(3),
        kind: Some("house".to_string()),
        ..Default::default()
    };

    let (_, _, _, scene) = solve_all(
        std::slice::from_ref(&road),
        &[building],
        &|_x: f64, _z: f64| 1000.0,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m: case.cell_size_m,
            terrain_step_m: case.terrain_step_m,
            terrain_padding_m: 400.0,
            ..MeshGenConfig::default()
        },
    )
    .expect("escena sintética");

    let route_points: Vec<Point2> = road.points.clone();
    let plans = plan_terrain_tiles(&scene, case.cell_size_m, &proj, &route_points);

    // Vértice de la loseta que cubre el edificio, con las UV que se van al `.kn5`.
    let whole = (0, 0, None);
    let mut best = (f64::INFINITY, whole, [0.0_f32; 2], [0.0_f32; 2]);
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|chunk| chunk.meshes.iter())
        .filter(|mesh| mesh.name.starts_with("1GRASS_tile_"))
    {
        let cell = tile_key(&mesh.name);
        for vertex in &mesh.vertices {
            let dx = vertex.pos[0] as f64 - building_x;
            let dz = vertex.pos[2] as f64 - building_z;
            let dist = dx * dx + dz * dz;
            if dist < best.0 {
                best = (
                    dist,
                    cell,
                    vertex.uv,
                    [vertex.pos[0], vertex.pos[2]],
                );
            }
        }
    }
    let (vertex_dist_sq, cell, vertex_uv, vertex_xz) = best;
    assert!(
        vertex_dist_sq.sqrt() <= case.terrain_step_m,
        "{}: el vértice de terreno más cercano al edificio está a {:.1} m",
        case.name,
        vertex_dist_sq.sqrt()
    );

    let plan = plans
        .iter()
        .find(|plan| plan.slot.key(plan.cell_x, plan.cell_z) == cell)
        .unwrap_or_else(|| panic!("{}: la loseta {cell:?} no tiene plan", case.name));
    // El edificio está en el pasillo: su trozo de foto no puede ser de los del horizonte.
    assert!(
        plan.route_distance_m <= terracorsa_core_geo::ORTHO_TILE_MID_DISTANCE_M,
        "{}: el edificio queda a {:.0} m de la ruta",
        case.name,
        plan.route_distance_m
    );
    assert_eq!(
        plan.texture_side,
        terrain_tile_texture_side(plan.tile_size_m(), plan.band),
        "{}: el lado de textura es el de la banda de su trozo",
        case.name
    );
    assert!(
        plan.meters_per_pixel <= plan.band.meters_per_pixel(),
        "{}: {:.2} m/px no cumple el presupuesto de su banda",
        case.name,
        plan.meters_per_pixel
    );
    // Y la banda nítida existe de verdad en la escena, con la resolución del vuelo.
    let near = plans
        .iter()
        .find(|plan| plan.near_route)
        .unwrap_or_else(|| panic!("{}: ninguna loseta queda junto a la ruta", case.name));
    assert_eq!(
        near.texture_side,
        terrain_tile_texture_side(near.tile_size_m(), TerrainPhotoBand::Near)
    );
    assert!(
        near.meters_per_pixel <= terracorsa_core_geo::ORTHO_TILE_NEAR_METERS_PER_PIXEL,
        "{}: {:.2} m/px junto a la ruta no llega a la resolución del vuelo ({} x {:?} a {:.0} m)",
        case.name,
        near.meters_per_pixel,
        near.material,
        near.local_rect,
        near.route_distance_m
    );

    // La foto de esa loseta, pedida con su caja exacta.
    let transport = Arc::new(SyntheticOrtho {
        marker_lat,
        marker_lon,
        requested: Mutex::new(Vec::new()),
    });
    let client = PnoaWmsClient::with_transport("https://wms.invalid/pnoa", transport.clone());
    let photo = client
        .fetch_ortho_tile_cached(plan.photo_request())
        .expect("tesela completa");
    assert_eq!((photo.width, photo.height), (plan.texture_side, plan.texture_side));
    assert!(!photo.low_quality);
    let (width, height, rgb) = decode_ortho_image(&photo.data).expect("png de la tesela");
    assert_eq!((width, height), (photo.width, photo.height));

    // La marca está donde la foto la tiene: el centroide de los píxeles rojos.
    let (centroid_x, centroid_y, marked_px) = marker_centroid(&rgb, width, height);
    assert!(
        marked_px > 20,
        "{}: la marca no llegó a la tesela ({marked_px} px)",
        case.name
    );
    let expected_x =
        (marker_lon - plan.bbox.min_lon) / (plan.bbox.max_lon - plan.bbox.min_lon) * width as f64;
    let expected_y =
        (plan.bbox.max_lat - marker_lat) / (plan.bbox.max_lat - plan.bbox.min_lat) * height as f64;
    assert!(
        (centroid_x - expected_x).abs() <= 1.5 && (centroid_y - expected_y).abs() <= 1.5,
        "{}: la marca cae en ({centroid_x:.1}, {centroid_y:.1}) y debería caer en \
         ({expected_x:.1}, {expected_y:.1})",
        case.name
    );

    // La UV del vértice es local a la loseta: la misma cuenta que hace la georreferencia.
    let [x0, z0, x1, z1] = plan.local_rect;
    let expected_uv = [
        ((f64::from(vertex_xz[0]) - x0) / (x1 - x0)) as f32,
        ((f64::from(vertex_xz[1]) - z0) / (z1 - z0)) as f32,
    ];
    assert!(
        (vertex_uv[0] - expected_uv[0]).abs() < 1e-4
            && (vertex_uv[1] - expected_uv[1]).abs() < 1e-4,
        "{}: el vértice lleva UV {:?} y le toca {:?} dentro de su loseta",
        case.name,
        vertex_uv,
        expected_uv
    );

    // El píxel que cae bajo el edificio tiene que ser la marca de la foto.
    let px_x = (vertex_uv[0] * width as f32) as u32;
    let px_y = (vertex_uv[1] * height as f32) as u32;
    let under_building = pixel_at(&rgb, width, px_x.min(width - 1), px_y.min(height - 1));
    assert!(
        is_marker(under_building),
        "{}: bajo el edificio se lee {under_building:?} en el píxel ({px_x}, {px_y}) de \
         {width}×{height}, y la marca está en ({centroid_x:.1}, {centroid_y:.1})",
        case.name
    );

    // Y un punto bien lejos del edificio no es la marca (la comprobación no es trivial).
    let far_uv = [(vertex_uv[0] + 0.25).min(0.999), vertex_uv[1]];
    let far = pixel_at(
        &rgb,
        width,
        (far_uv[0] * width as f32) as u32,
        (far_uv[1] * height as f32) as u32,
    );
    assert!(
        !is_marker(far),
        "{}: el punto de control también es la marca",
        case.name
    );

    let requests = transport.requested.lock().expect("requests").clone();
    assert!(!requests.is_empty());
    for (width, height) in requests {
        assert!(width <= 2048 && height <= 2048);
    }
}

#[test]
fn the_photo_pixel_under_a_building_is_its_roof() {
    for case in cases() {
        run_case(&case);
    }
}

fn grass_mesh(name: &str) -> MeshData {
    MeshData {
        name: name.to_string(),
        material: "grass".to_string(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: Vec::new(),
        indices: Vec::new(),
    }
}

#[test]
fn every_terrain_tile_gets_one_exact_box_and_one_resolution() {
    let proj = LocalProjection::new(40.0, -2.0).expect("projection");
    let scene = GeneratedScene {
        chunks: vec![GeneratedChunk {
            cell_x: 0,
            cell_z: 0,
            origin: [0.0; 3],
            meshes: ["1GRASS_tile_-1_0", "1GRASS_tile_0_0", "1GRASS_tile_8_0"]
                .into_iter()
                .map(grass_mesh)
                .collect(),
        }],
        ai_fast_lane: Vec::new(),
        tv_cameras: Vec::new(),
        water: None,
    };
    let plans = plan_terrain_tiles(&scene, 400.0, &proj, &[Point2::new(0.0, 0.0)]);
    assert_eq!(plans.len(), 3);

    for plan in &plans {
        let [x0, z0, x1, z1] = plan.local_rect;
        let (lat, lon) = proj.unproject((x0 + x1) / 2.0, (z0 + z1) / 2.0);
        assert!(
            plan.bbox.min_lat <= lat
                && plan.bbox.max_lat >= lat
                && plan.bbox.min_lon <= lon
                && plan.bbox.max_lon >= lon,
            "la caja de {} no contiene el centro de su loseta",
            plan.material
        );
        assert!(plan.texture_side.is_power_of_two());
        let target = plan.band.meters_per_pixel();
        assert!(
            plan.meters_per_pixel <= target,
            "{} no cumple {target:.2} m/px: {:.2}",
            plan.material,
            plan.meters_per_pixel
        );
    }
    let near = plans
        .iter()
        .find(|plan| plan.cell_x == 0)
        .expect("loseta junto a la ruta");
    let far = plans
        .iter()
        .find(|plan| plan.cell_x == 8)
        .expect("loseta lejana");
    assert!(near.near_route && !far.near_route);
    assert!(far.texture_side < near.texture_side);
}

struct MultiMarkerOrtho {
    markers: Vec<(f64, f64)>,
}

impl MultiMarkerOrtho {
    fn render(&self, bbox: BoundingBox, width: u32, height: u32) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, width, height);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            let mut rows = Vec::with_capacity((width * height * 3) as usize);
            let inv_two_sigma2 = 1.0 / (2.0 * 0.55 * 0.55);
            for y in 0..height {
                let lat =
                    bbox.max_lat - (y as f64 + 0.5) / height as f64 * (bbox.max_lat - bbox.min_lat);
                let dlat_deg = 111_132.0;
                let dlon_deg = 111_320.0 * lat.to_radians().cos();
                for x in 0..width {
                    let lon = bbox.min_lon
                        + (x as f64 + 0.5) / width as f64 * (bbox.max_lon - bbox.min_lon);
                    let mut alpha = 0.0_f64;
                    for &(mlat, mlon) in &self.markers {
                        let dy = (lat - mlat) * dlat_deg;
                        let dx = (lon - mlon) * dlon_deg;
                        let d2 = dx * dx + dy * dy;
                        if d2 < 9.0 {
                            alpha = alpha.max((-d2 * inv_two_sigma2).exp());
                        }
                    }
                    let r = (f64::from(BACKGROUND_RGB[0]) * (1.0 - alpha) + 255.0 * alpha)
                        .round()
                        .clamp(0.0, 255.0) as u8;
                    let g = (f64::from(BACKGROUND_RGB[1]) * (1.0 - alpha) + 32.0 * alpha)
                        .round()
                        .clamp(0.0, 255.0) as u8;
                    let b = (f64::from(BACKGROUND_RGB[2]) * (1.0 - alpha) + 32.0 * alpha)
                        .round()
                        .clamp(0.0, 255.0) as u8;
                    rows.extend_from_slice(&[r, g, b]);
                }
            }
            writer.write_image_data(&rows).expect("png data");
        }
        out
    }
}

impl HttpTransport for MultiMarkerOrtho {
    fn request(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
    ) -> terracorsa_core_geo::Result<HttpResponse> {
        let raw = query_param(url, "BBOX").expect("BBOX");
        let parts: Vec<f64> = raw
            .split(',')
            .map(|p| p.parse::<f64>().expect("numeric BBOX"))
            .collect();
        let bbox = BoundingBox::new(parts[1], parts[0], parts[3], parts[2]).expect("bbox");
        let width = num_param::<u32>(url, "WIDTH").expect("WIDTH");
        let height = num_param::<u32>(url, "HEIGHT").expect("HEIGHT");
        Ok(HttpResponse {
            status: 200,
            body: self.render(bbox, width, height),
            headers: vec![("Content-Type".to_string(), "image/png".to_string())],
        })
    }
}

fn measure_local_red_centroid_xz(
    rgb: &[u8],
    width: u32,
    height: u32,
    local_rect: [f64; 4],
    expected_x: f64,
    expected_z: f64,
) -> (f64, f64) {
    let span_x = local_rect[2] - local_rect[0];
    let span_z = local_rect[3] - local_rect[1];
    let exp_col = ((expected_x - local_rect[0]) / span_x) * f64::from(width) - 0.5;
    let exp_row = ((expected_z - local_rect[1]) / span_z) * f64::from(height) - 0.5;
    let c0 = (exp_col.round() as i32 - 10).max(0) as u32;
    let c1 = (exp_col.round() as i32 + 10).min(width as i32 - 1) as u32;
    let r0 = (exp_row.round() as i32 - 10).max(0) as u32;
    let r1 = (exp_row.round() as i32 + 10).min(height as i32 - 1) as u32;
    let mut sum_w = 0.0_f64;
    let mut sum_c = 0.0_f64;
    let mut sum_r = 0.0_f64;
    for r in r0..=r1 {
        for c in c0..=c1 {
            let px = pixel_at(rgb, width, c, r);
            if px[0] > 120 {
                let w = f64::from(px[0]) - f64::from(BACKGROUND_RGB[0]);
                if w > 0.0 {
                    sum_w += w;
                    sum_c += w * f64::from(c);
                    sum_r += w * f64::from(r);
                }
            }
        }
    }
    assert!(sum_w > 0.0, "marker missing near ({expected_x}, {expected_z})");
    let u = (sum_c / sum_w + 0.5) / f64::from(width);
    let v = (sum_r / sum_w + 0.5) / f64::from(height);
    (local_rect[0] + u * span_x, local_rect[1] + v * span_z)
}

#[test]
fn synthetic_marker_grid_aligns_near_origin_and_at_ten_km_east() {
    let proj = LocalProjection::new(40.5, -3.5).expect("proj");
    let cell_size_m = 600.0;
    // Route runs from the origin tile (0, 0) out to the tile at (10 km E, 5 km N) = (16, -9).
    let road = RoadInput {
        id: 1,
        name: Some("tramo de prueba".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2, 3],
        points: vec![
            Point2::new(100.0, -100.0),
            Point2::new(5_000.0, -2_500.0),
            Point2::new(10_000.0, -5_000.0),
        ],
    };
    let config = MeshGenConfig {
        cell_size_m,
        terrain_step_m: 100.0,
        terrain_padding_m: 400.0,
        ..MeshGenConfig::default()
    };
    let (_, _, _, scene) = solve_all(
        std::slice::from_ref(&road),
        &[],
        &|_x: f64, _z: f64| 1000.0,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        config,
    )
    .expect("scene");

    let plans = plan_terrain_tiles(&scene, cell_size_m, &proj, &road.points);
    let near_plan = plans
        .iter()
        .find(|p| (p.cell_x, p.cell_z) == (0, -1))
        .expect("origin-adjacent tile (0, -1)")
        .clone();
    let far_plan = plans
        .iter()
        .find(|p| (p.cell_x, p.cell_z) == (16, -9))
        .expect("tile at (10 km E, 5 km N)")
        .clone();

    let mut local_targets = Vec::new();
    let mut markers = Vec::new();
    for plan in [&near_plan, &far_plan] {
        let [x0, z0, x1, z1] = plan.local_rect;
        // Include near-corner points where meridian convergence error was > 1.0 m before the fix.
        for &(fx, fz) in &[(0.03, 0.03), (0.97, 0.03), (0.5, 0.5), (0.03, 0.97), (0.97, 0.97)] {
            let x = x0 + fx * (x1 - x0);
            let z = z0 + fz * (z1 - z0);
            markers.push(proj.unproject(x, z));
            local_targets.push((plan.cell_x, plan.cell_z, x, z));
        }
    }

    let transport = Arc::new(MultiMarkerOrtho { markers });
    let client = PnoaWmsClient::with_transport("https://wms.invalid/pnoa", transport);
    let batch = client.fetch_ortho_tiles_cached(&[
        near_plan.projected_photo_request(&proj),
        far_plan.projected_photo_request(&proj),
    ]);
    let photos = [
        batch.photos[0].as_ref().expect("near photo").clone(),
        batch.photos[1].as_ref().expect("far photo").clone(),
    ];

    for (plan, photo) in [(&near_plan, &photos[0]), (&far_plan, &photos[1])] {
        let (w, h, rgb) = decode_ortho_image(&photo.data).expect("png");
        for &(cx, cz, tx, tz) in &local_targets {
            if (cx, cz) != (plan.cell_x, plan.cell_z) {
                continue;
            }
            let mesh_uv = terrain_uv(plan.local_rect, tx, tz);
            let mesh_x = plan.local_rect[0] + f64::from(mesh_uv[0]) * (plan.local_rect[2] - plan.local_rect[0]);
            let mesh_z = plan.local_rect[1] + f64::from(mesh_uv[1]) * (plan.local_rect[3] - plan.local_rect[1]);
            let (photo_x, photo_z) =
                measure_local_red_centroid_xz(&rgb, w, h, plan.local_rect, tx, tz);
            let err_m = ((photo_x - mesh_x).powi(2) + (photo_z - mesh_z).powi(2)).sqrt();
            assert!(
                err_m < 0.25,
                "tile ({cx}, {cz}) point ({tx:.1}, {tz:.1}) offset {err_m:.3} m >= 0.25 m"
            );
        }
    }
}

#[test]
fn adjacent_tiles_at_ten_km_east_share_border_marks_with_zero_seam() {
    let proj = LocalProjection::new(40.5, -3.5).expect("proj");
    let cell_size_m = 600.0;
    let road = RoadInput {
        id: 2,
        name: Some("borde entre losetas".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(9_900.0, -5_100.0), Point2::new(10_500.0, -5_100.0)],
    };
    let config = MeshGenConfig {
        cell_size_m,
        terrain_step_m: 100.0,
        terrain_padding_m: 400.0,
        ..MeshGenConfig::default()
    };
    let (_, _, _, scene) = solve_all(
        std::slice::from_ref(&road),
        &[],
        &|_x: f64, _z: f64| 1000.0,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        config,
    )
    .expect("scene");

    let plans = plan_terrain_tiles(&scene, cell_size_m, &proj, &road.points);
    // Las dos fotos que comparten el borde x = 10 200 junto a cada punto de control, sean la celda
    // entera o el cuarto que la carretera obliga a pedir por separado.
    let tile_with_edge = |edge: f64, at: usize, z: f64| {
        plans
            .iter()
            .find(|plan| {
                (plan.local_rect[at] - edge).abs() < 1e-6
                    && plan.local_rect[1] < z
                    && plan.local_rect[3] > z
            })
            .unwrap_or_else(|| panic!("ninguna loseta toca el borde {edge} a z={z}"))
    };

    // Markers placed right on the shared border x = 10_200.0 at N, center, S.
    let shared_z = [-5_350.0, -5_050.0, -4_850.0];
    let markers: Vec<(f64, f64)> = shared_z
        .iter()
        .map(|&z| proj.unproject(10_200.0, z))
        .collect();
    let transport = Arc::new(MultiMarkerOrtho { markers });
    let client = PnoaWmsClient::with_transport("https://wms.invalid/pnoa", transport);

    for &z in &shared_z {
        let left = tile_with_edge(10_200.0, 2, z);
        let right = tile_with_edge(10_200.0, 0, z);
        assert_eq!(left.local_rect[2], 10_200.0);
        assert_eq!(right.local_rect[0], 10_200.0);
        let batch = client.fetch_ortho_tiles_cached(&[
            left.projected_photo_request(&proj),
            right.projected_photo_request(&proj),
        ]);
        let (lw, lh, lrgb) =
            decode_ortho_image(&batch.photos[0].as_ref().expect("left").data).expect("left png");
        let (rw, rh, rrgb) = decode_ortho_image(&batch.photos[1].as_ref().expect("right").data)
            .expect("right png");
        let (_lx, lz) = measure_local_red_centroid_xz(&lrgb, lw, lh, left.local_rect, 10_199.5, z);
        let (_rx, rz) = measure_local_red_centroid_xz(&rrgb, rw, rh, right.local_rect, 10_200.5, z);
        assert!(
            (lz - z).abs() < 0.25 && (rz - z).abs() < 0.25 && (lz - rz).abs() < 0.05,
            "border marker at z={z} shifted across tiles: left z={lz:.3}, right z={rz:.3}"
        );
    }
}

#[test]
fn terrain_uv_bounds_encloses_all_four_bbox_corners_far_from_origin() {
    let proj = LocalProjection::new(40.5, -3.5).expect("proj");
    let sw = proj.unproject(9_600.0, -4_800.0);
    let ne = proj.unproject(10_200.0, -5_400.0);
    let bbox = BoundingBox::new(sw.0, sw.1, ne.0, ne.1).expect("bbox");
    let uv = terrain_uv_bounds(&bbox, &proj);
    for (lat, lon) in [
        (bbox.min_lat, bbox.min_lon),
        (bbox.min_lat, bbox.max_lon),
        (bbox.max_lat, bbox.min_lon),
        (bbox.max_lat, bbox.max_lon),
    ] {
        let [x, z] = proj.project(lat, lon);
        assert!(
            x >= uv[0] - 1e-9 && x <= uv[2] + 1e-9 && z >= uv[1] - 1e-9 && z <= uv[3] + 1e-9,
            "projected corner ({x}, {z}) falls outside terrain_uv_bounds {uv:?}"
        );
    }
}
