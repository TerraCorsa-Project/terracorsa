// SPDX-License-Identifier: AGPL-3.0-or-later

//! Ground of an open world: the core builds the cells its full-quality band reaches, and the rest
//! of the box is left to the coarse ground of the rings.

use std::collections::BTreeSet;

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, Reach, RoadGraph, RoadInput, RoadSurfaceType,
};

/// A square open world of 600 m a side with three ways: one wholly inside it, one that runs out
/// of it to the east and one that runs out to the south.
fn open_world_scene() -> (GeneratedScene, Reach, f64) {
    let road = |id: u64, pts: &[(f64, f64)], nodes: Vec<u64>| RoadInput {
        id,
        name: Some(format!("Camino {id}")),
        kind: HighwayKind::Tertiary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes,
        points: pts.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    };
    let graph = RoadGraph::from_roads(&[
        road(1, &[(100.0, 300.0), (300.0, 300.0), (500.0, 300.0)], vec![101, 102, 103]),
        road(2, &[(500.0, 300.0), (1500.0, 300.0)], vec![103, 104]),
        road(3, &[(300.0, 300.0), (300.0, -900.0)], vec![102, 105]),
    ])
    .expect("grafo");
    let polygon = [
        Point2::new(0.0, 0.0),
        Point2::new(600.0, 0.0),
        Point2::new(600.0, 600.0),
        Point2::new(0.0, 600.0),
    ];
    let solved = graph
        .solve_free_roam_inside(&polygon)
        .expect("modo libre");
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let config = MeshGenConfig::default();
    let cell_size_m = config.cell_size_m;
    let scene = MeshGenerator::new(config)
        .with_open_world(polygon.to_vec())
        .generate(&graph, &solved, &elevations, &flat, &[]);
    (scene, Reach::polygon(&polygon), cell_size_m)
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

/// The cells the surface core owns, read from the ground tiles it replaces.
fn core_cells(scene: &GeneratedScene) -> BTreeSet<(i32, i32)> {
    let mut cells = BTreeSet::new();
    for mesh in meshes(scene) {
        let Some(rest) = mesh.name.strip_prefix("1GRASS_tile_") else {
            continue;
        };
        let cell = rest.split("_s").next().unwrap_or(rest);
        let mut parts = cell.split('_');
        if let (Some(Ok(cx)), Some(Ok(cz))) = (
            parts.next().map(str::parse::<i32>),
            parts.next().map(str::parse::<i32>),
        ) {
            cells.insert((cx, cz));
        }
    }
    cells
}

/// The box of a cell, `[x_min, z_min, x_max, z_max]`.
fn cell_box(cell: (i32, i32), cell_size_m: f64) -> [f64; 4] {
    [
        f64::from(cell.0) * cell_size_m,
        f64::from(cell.1) * cell_size_m,
        f64::from(cell.0 + 1) * cell_size_m,
        f64::from(cell.1 + 1) * cell_size_m,
    ]
}

#[test]
fn an_open_world_builds_the_ground_of_its_band_and_leaves_the_rest_to_the_rings() {
    let (scene, reach, cell_size_m) = open_world_scene();
    let core = core_cells(&scene);
    assert!(!core.is_empty(), "el mundo abierto no dejó suelo");

    // Every cell the polygon covers has core ground under it: no hole inside the requested area.
    let mut inside = 0;
    for cx in -12..=12 {
        for cz in -12..=12 {
            let [x0, z0, x1, z1] = cell_box((cx, cz), cell_size_m);
            let covered = x0 >= 0.0 && z0 >= 0.0 && x1 <= 600.0 && z1 <= 600.0;
            if !covered {
                continue;
            }
            inside += 1;
            assert!(
                core.contains(&(cx, cz)),
                "la loseta ({cx}, {cz}) cae dentro del polígono y no es del núcleo"
            );
        }
    }
    assert!(inside >= 9, "el polígono cubre {inside} losetas enteras");

    // The cell the way leaves the polygon through is on the band and belongs to the core.
    assert!(reach.box_distance_m(cell_box((3, 1), cell_size_m)) <= reach.full_m());
    assert!(core.contains(&(3, 1)));

    // Far from the polygon there is no core ground: the ways there are a ribbon on the rings.
    for cell in [(5, 1), (6, 1), (8, 1), (1, -4), (1, -6)] {
        let distance = reach.box_distance_m(cell_box(cell, cell_size_m));
        assert!(
            distance > reach.full_m(),
            "la loseta {cell:?} está a {distance} m y la prueba la quería lejos"
        );
        assert!(
            !core.contains(&cell),
            "la loseta {cell:?} está a {distance} m del polígono y es del núcleo"
        );
    }
}

/// Every way the build paves lies on core ground: the plan and the ground the core owns agree.
#[test]
fn no_way_is_paved_past_the_ground_the_core_builds() {
    let (scene, _reach, cell_size_m) = open_world_scene();
    let core = core_cells(&scene);
    let mut checked = 0;
    for mesh in meshes(&scene) {
        if !(mesh.name.starts_with("1ROAD_edge_") || mesh.name.starts_with("1DIRT_edge_")) {
            continue;
        }
        for v in &mesh.vertices {
            let x = f64::from(v.pos[0]);
            let z = f64::from(v.pos[2]);
            let cell = (
                (x / cell_size_m).floor() as i32,
                (z / cell_size_m).floor() as i32,
            );
            assert!(
                core.contains(&cell),
                "{} pisa la loseta {cell:?} en ({x:.1}, {z:.1}), que no es del núcleo",
                mesh.name
            );
            checked += 1;
        }
    }
    assert!(checked > 100, "no se revisó calzada: {checked} vértices");
}
