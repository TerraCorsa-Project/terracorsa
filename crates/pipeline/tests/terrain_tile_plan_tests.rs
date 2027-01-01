// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! La retícula de ortofotos por loseta: qué baldosas hay, qué caja geográfica cubre cada una y
//! con qué resolución se pide según su distancia a la ruta.

use terracorsa_core_geo::{BoundingBox, LocalProjection};
use terracorsa_pipeline::{
    plan_box_terrain_tiles, plan_ortho_grid_tiles, plan_terrain_tiles, TerrainTilePlan,
};
use terracorsa_road_solver::{
    GeneratedChunk, GeneratedScene, MeshData, MeshMaterial, Point2, SurfaceKind,
};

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

fn scene(names: &[&str]) -> GeneratedScene {
    GeneratedScene {
        chunks: vec![GeneratedChunk {
            cell_x: 0,
            cell_z: 0,
            origin: [0.0; 3],
            meshes: names.iter().map(|name| grass_mesh(name)).collect(),
        }],
        ai_fast_lane: Vec::new(),
        tv_cameras: Vec::new(),
        water: None,
    }
}

#[test]
fn one_plan_per_tile_even_when_several_grass_meshes_share_it() {
    let proj = LocalProjection::new(40.0, -2.0).expect("projection");
    let route = vec![Point2::new(10.0, 10.0)];
    let plans = plan_terrain_tiles(
        &scene(&[
            "1GRASS_tile_0_0",
            "1GRASS_verge_l_street__tile_0_0",
            "1GRASS_verge_r_street__tile_0_0",
            "1GRASS_tile_10_10",
        ]),
        400.0,
        &proj,
        &route,
    );

    assert_eq!(plans.len(), 2, "una sola textura por loseta");
    let near = plans
        .iter()
        .find(|plan| (plan.cell_x, plan.cell_z) == (0, 0))
        .expect("loseta cercana");
    let far = plans
        .iter()
        .find(|plan| (plan.cell_x, plan.cell_z) == (10, 10))
        .expect("loseta lejana");
    assert!(near.near_route && !far.near_route);
    assert_eq!(near.material, "terrain_r0c0");
    assert_eq!(near.texture_name, "terrain_r0c0.png");
    assert_eq!(far.material, "terrain_r10c10");
    // La banda cercana pide la resolución del vuelo (0,25 m/px), así que una celda de 400 m llega
    // al tope de 2048 px; la lejana se queda en 1,5 m/px.
    assert_eq!(near.texture_side, 2048, "0,20 m/px para la cercana");
    assert_eq!(far.texture_side, 512, "0,78 m/px para la lejana");
    assert!(near.meters_per_pixel <= 0.25);
    assert!(far.meters_per_pixel <= 1.5);

    // La caja de la loseta es la de su celda en la proyección, sin desplazamiento.
    let (lat, lon) = proj.unproject(200.0, 200.0);
    assert!(
        near.bbox.min_lat <= lat
            && near.bbox.max_lat >= lat
            && near.bbox.min_lon <= lon
            && near.bbox.max_lon >= lon
    );
    let (lat_far, lon_far) = proj.unproject(4200.0, 4200.0);
    assert!((far.bbox.min_lat <= lat_far) && far.bbox.max_lat >= lat_far);
    assert!((far.bbox.min_lon <= lon_far) && far.bbox.max_lon >= lon_far);
}

#[test]
fn a_tile_box_round_trips_through_the_local_projection() {
    let proj = LocalProjection::new(40.0, -2.0).expect("projection");
    let plans = plan_terrain_tiles(
        &scene(&["1GRASS_tile_-1_2"]),
        400.0,
        &proj,
        &[Point2::new(0.0, 0.0)],
    );
    let plan = &plans[0];
    let (lat, lon) = plan.bbox.center();
    let [x, z] = proj.project(lat, lon);
    assert!((x - (-200.0)).abs() < 0.5, "centro x: {x}");
    assert!((z - 1000.0).abs() < 0.5, "centro z: {z}");
    assert_eq!(plan.material, "terrain_rm1c2");
}

#[test]
fn a_tile_far_from_every_route_point_is_requested_at_lower_resolution() {
    let proj = LocalProjection::new(40.0, -2.0).expect("projection");
    let plans = plan_terrain_tiles(
        &scene(&["1GRASS_tile_0_0", "1GRASS_tile_3_3"]),
        400.0,
        &proj,
        &[Point2::new(0.0, 0.0)],
    );
    let near = plans.iter().find(|plan| plan.cell_x == 0).unwrap();
    let far = plans.iter().find(|plan| plan.cell_x == 3).unwrap();
    assert!(near.near_route);
    assert!(!far.near_route);
    assert!(far.texture_side < near.texture_side);
    assert!(near.bbox.width_m() > 0.0 && near.bbox.height_m() > 0.0);
    assert!(BoundingBox::new(
        near.bbox.min_lat,
        near.bbox.min_lon,
        near.bbox.max_lat,
        near.bbox.max_lon
    )
    .is_ok());
}

fn levels(plans: &[TerrainTilePlan]) -> Vec<u8> {
    let mut levels: Vec<u8> = plans.iter().map(|plan| plan.grid_level).collect();
    levels.sort_unstable();
    levels.dedup();
    levels
}

#[test]
fn the_grid_levels_are_the_same_for_every_resource_profile() {
    // Un tramo de montaña de prueba: unos 2,5 km de este a oeste y 3,3 de norte a sur.
    let bbox = BoundingBox::new(40.000, -1.020, 40.030, -1.000).expect("caja");
    let route = [[40.000, -1.015], [40.030, -1.005]];
    let medium = plan_box_terrain_tiles(&bbox, 400.0, &route);
    let fast = plan_box_terrain_tiles(&bbox, 600.0, &route);
    assert!(!medium.is_empty() && !fast.is_empty());

    // El perfil cambia el tamaño de celda y la textura, pero los niveles de la cuadrícula son los
    // mismos: 17 en la banda pegada a la ruta (0,25 m/px), 16 hasta los 300 m (0,5) y 15 al fondo
    // (1,5).
    assert_eq!(levels(&medium), vec![15, 16, 17]);
    assert_eq!(levels(&medium), levels(&fast));

    // Y por eso cambiar de perfil reutiliza la foto: los dos niveles son los mismos y las teselas
    // se comparten. El borde entre «cerca» y «lejos» cae en celdas distintas según el tamaño de
    // celda del perfil, así que en la franja de los 300 m puede cambiar alguna.
    let medium_tiles = plan_ortho_grid_tiles(&medium);
    let fast_tiles = plan_ortho_grid_tiles(&fast);
    assert!(!medium_tiles.is_empty() && !fast_tiles.is_empty());
    for level in levels(&medium) {
        let medium_level: Vec<_> = medium_tiles
            .iter()
            .filter(|tile| tile.level == level)
            .collect();
        let fast_level: Vec<_> = fast_tiles.iter().filter(|tile| tile.level == level).collect();
        let shared = medium_level
            .iter()
            .filter(|tile| fast_level.contains(tile))
            .count();
        assert!(
            shared * 3 >= medium_level.len() * 2,
            "nivel {level}: solo {shared} de {} teselas se comparten al cambiar de perfil",
            medium_level.len()
        );
    }
}

#[test]
fn the_grid_tiles_of_a_plan_are_counted_once_however_many_tiles_share_them() {
    let bbox = BoundingBox::new(40.000, -1.020, 40.030, -1.000).expect("caja");
    let plans = plan_box_terrain_tiles(&bbox, 400.0, &[]);
    let tiles = plan_ortho_grid_tiles(&plans);
    let mut sorted = tiles.clone();
    sorted.sort();
    sorted.dedup();
    assert_eq!(sorted.len(), tiles.len(), "hay teselas repetidas");

    // Cada loseta de 400 m toca varias teselas globales de 468 m, y las de al lado comparten las
    // suyas: la lista no puede crecer como losetas × teselas por loseta.
    let per_tile: Vec<usize> = tiles
        .iter()
        .map(|tile| {
            plans
                .iter()
                .filter(|plan| {
                    terracorsa_core_geo::ortho_grid_tiles_covering(&plan.bbox, plan.grid_level)
                        .contains(tile)
                })
                .count()
        })
        .collect();
    assert!(
        per_tile.iter().any(|count| *count > 1),
        "ninguna tesela global la usan dos losetas"
    );
    assert!(
        tiles.len() < plans.len() * 2,
        "{} teselas globales para {} losetas: tienen que compartirse",
        tiles.len(),
        plans.len()
    );
}
