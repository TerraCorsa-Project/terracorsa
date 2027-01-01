// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Perfiles de recursos: una pista no cambia por la máquina que la construye.
//
// Un perfil elige cuántos hilos corren y cuánto de la escena vive en memoria a la vez, como
// `cargo build -j1` frente a `-j16`. Lo que produce —la rejilla del terreno, la foto, el atlas de
// señales, las mallas y sus nombres— tiene que ser el mismo en los tres. La comprobación de punta
// a punta, que construye la escena sintética con cada perfil y compara sus mallas, es la prueba
// `perfiles_exportan_las_mismas_mallas` de `engine.rs`: va tras `#[ignore]` porque son tres
// construcciones completas. Aquí se comprueban los parámetros de los que depende, en milisegundos.

use std::collections::BTreeMap;

use terracorsa_pipeline::{
    plan_box_landscape, plan_box_terrain_tiles, plan_ortho_grid_tiles, EstimateOptions,
    LocalDataAvailability, PhotoResolution, ResourceEstimator, ResourceProfile, TerrainTilePlan,
    TreeDensity, TimingBook, SIGN_ATLAS_CELL_PX, TERRAIN_TILE_M,
};

fn measured_box() -> terracorsa_core_geo::BoundingBox {
    terracorsa_core_geo::BoundingBox::new(40.1710, -5.6290, 40.2060, -5.5240).expect("caja")
}

fn route() -> Vec<[f64; 2]> {
    vec![
        [40.1780, -5.6150],
        [40.1850, -5.5700],
        [40.1920, -5.5290],
    ]
}

/// The three profiles build the same terrain grid, so the same tiles and the same photo budget.
#[test]
fn every_profile_carries_the_same_terrain_grid_and_photo() {
    let bbox = measured_box();
    let route = route();

    for profile in ResourceProfile::all() {
        assert_eq!(
            profile.mesh_cell_size_m(),
            TERRAIN_TILE_M,
            "{profile:?} tiene que usar la rejilla de terreno común"
        );
        assert_eq!(
            profile.cell_size_m(),
            TERRAIN_TILE_M,
            "{profile:?} estima con la misma rejilla que construye"
        );
    }

    let plans: Vec<Vec<TerrainTilePlan>> = ResourceProfile::all()
        .iter()
        .map(|profile| plan_box_terrain_tiles(&bbox, profile.mesh_cell_size_m(), &route))
        .collect();
    let reference: Vec<(i32, i32, u32, u8)> = plans[0]
        .iter()
        .map(|plan| (plan.cell_x, plan.cell_z, plan.texture_side, plan.grid_level))
        .collect();
    assert!(!reference.is_empty(), "el plan tiene que pedir losetas");
    for (profile, other) in ResourceProfile::all().iter().zip(&plans) {
        let cells: Vec<(i32, i32, u32, u8)> = other
            .iter()
            .map(|plan| (plan.cell_x, plan.cell_z, plan.texture_side, plan.grid_level))
            .collect();
        assert_eq!(
            cells, reference,
            "{profile:?} tiene que cortar el terreno y pedir la foto igual que los demás"
        );
    }

    // Same global photo tiles and same landscape rings, whatever the profile.
    let grids: Vec<usize> = ResourceProfile::all()
        .iter()
        .map(|profile| {
            plan_ortho_grid_tiles(&plan_box_terrain_tiles(
                &bbox,
                profile.mesh_cell_size_m(),
                &route,
            ))
            .len()
        })
        .collect();
    assert!(
        grids.windows(2).all(|pair| pair[0] == pair[1]),
        "las teselas globales de la foto no pueden depender del perfil: {grids:?}"
    );
    let rings: Vec<(usize, bool)> = ResourceProfile::all()
        .iter()
        .map(|profile| {
            let plan = plan_box_landscape(&bbox, profile.mesh_cell_size_m(), &route);
            (plan.photos.len(), plan.outer_relief.is_some())
        })
        .collect();
    assert!(
        rings.windows(2).all(|pair| pair[0] == pair[1]),
        "el paisaje no puede depender del perfil: {rings:?}"
    );
}

/// The sign atlas has one resolution for every profile: it is the drawing of the signs on the
/// track, not a build budget.
#[test]
fn the_sign_atlas_has_one_resolution_for_every_profile() {
    assert_eq!(SIGN_ATLAS_CELL_PX, 512);
    let resolutions: BTreeMap<&str, u32> = ResourceProfile::all()
        .iter()
        .map(|profile| (profile.cli_name(), SIGN_ATLAS_CELL_PX))
        .collect();
    assert_eq!(resolutions.len(), 3);
    assert!(resolutions.values().all(|px| *px == 512), "{resolutions:?}");
}

/// The estimate may promise more time and less RAM, but not a different track.
#[test]
fn the_estimate_only_differs_in_threads_ram_and_time() {
    let report = ResourceEstimator::estimate_with_options(
        40.1710,
        -5.6290,
        40.2060,
        -5.5240,
        None,
        None,
        &LocalDataAvailability::default(),
        &TimingBook::default(),
        None,
        &EstimateOptions {
            photo_resolution: PhotoResolution::Normal,
            tree_density: TreeDensity::Normal,
            horizon_km: 3,
            ..EstimateOptions::default()
        },
    );
    let low = report.for_profile(ResourceProfile::LowResources).unwrap();
    let medium = report.for_profile(ResourceProfile::Medium).unwrap();
    let fast = report.for_profile(ResourceProfile::Fast).unwrap();

    // Same grid, same cell count: a profile does not cut the track into more pieces.
    assert_eq!(low.cell_count, fast.cell_count);
    assert_eq!(medium.cell_count, fast.cell_count);
    // Same content on disk: only how it is split into files changes.
    assert_eq!(low.estimated_disk_mb, fast.estimated_disk_mb);
    assert_eq!(medium.estimated_disk_mb, fast.estimated_disk_mb);
    // Threads, RAM and time do change.
    assert!(low.worker_threads <= 2);
    assert!(low.estimated_peak_ram_mb < fast.estimated_peak_ram_mb);
    assert!(medium.estimated_peak_ram_mb <= fast.estimated_peak_ram_mb);
    assert!(low.estimated_calc_secs > fast.estimated_calc_secs);
    assert!(
        low.kn5_strategy == medium.kn5_strategy && medium.kn5_strategy != fast.kn5_strategy,
        "el bajo escribe los mismos ficheros que el medio; el rápido, uno solo"
    );
}
