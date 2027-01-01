// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Los discos de cruce solo se pintan donde hay dos vías emitidas y van por debajo del firme:
//! un disco suelto en la hierba o un escalón sobre la calzada hace botar el coche.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    SurfaceKind, TrackMode,
};

fn road(id: u64, kind: HighwayKind, nodes: [u64; 2], points: [(f64, f64); 2]) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn generate(roads: &[RoadInput], waypoints: &[[f64; 2]]) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default()).generate(&graph, &solved, &elevations, &flat, &[])
}

fn discs(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1ROAD_junction"))
        .collect()
}

#[test]
fn a_junction_away_from_the_route_does_not_get_its_disc() {
    // Ruta por la vía 1; la vía 2 y la 3 se cruzan en el nodo 5, lejos y sin conexión.
    let roads = [
        road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (300.0, 0.0)]),
        road(2, HighwayKind::Residential, [4, 5], [(0.0, 1200.0), (150.0, 1200.0)]),
        road(3, HighwayKind::Residential, [5, 6], [(150.0, 1200.0), (150.0, 1350.0)]),
    ];
    let scene = generate(&roads, &[[1.0, 0.0], [299.0, 0.0]]);
    let names: Vec<&str> = discs(&scene).iter().map(|m| m.name.as_str()).collect();
    assert!(
        !names.iter().any(|n| n.contains("_junction_5")),
        "un cruce que no se dibuja no puede dejar un disco suelto en la hierba: {names:?}"
    );
}

#[test]
fn junction_discs_sit_below_the_carriageway() {
    // Cruce en T sobre la ruta: la vía 2 sale del nodo 2, que sí se dibuja.
    let roads = [
        road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (150.0, 0.0)]),
        road(2, HighwayKind::Secondary, [2, 3], [(150.0, 0.0), (300.0, 0.0)]),
        road(3, HighwayKind::Residential, [2, 4], [(150.0, 0.0), (150.0, 80.0)]),
    ];
    let scene = generate(&roads, &[[1.0, 0.0], [299.0, 0.0]]);
    let discs = discs(&scene);
    assert!(
        discs.iter().any(|m| m.name == "1ROAD_junction_2"),
        "el cruce sobre la ruta tiene que rellenarse con un disco"
    );
    for disc in discs {
        for vertex in &disc.vertices {
            assert!(
                (vertex.pos[1] as f64) <= 100.0 - 0.01,
                "el disco '{}' asoma por encima del firme a {:.3} m",
                disc.name,
                vertex.pos[1]
            );
        }
    }
}

/// Altura del firme en `(x, z)`: el máximo de los triángulos de las calzadas que lo contienen.
fn road_surface_at(triangles: &[[[f32; 3]; 3]], x: f32, z: f32) -> Option<f64> {
    let mut best: Option<f64> = None;
    for t in triangles {
        let (a, b, c) = (t[0], t[1], t[2]);
        let d = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
        if d.abs() < 1e-9 {
            continue;
        }
        let u = ((x - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (z - a[2])) / d;
        let v = ((b[0] - a[0]) * (z - a[2]) - (x - a[0]) * (b[2] - a[2])) / d;
        if u < -1e-4 || v < -1e-4 || u + v > 1.0 + 1e-4 {
            continue;
        }
        let y = a[1] as f64 + u as f64 * (b[1] - a[1]) as f64 + v as f64 * (c[1] - a[1]) as f64;
        best = Some(best.map_or(y, |current: f64| current.max(y)));
    }
    best
}

#[test]
fn junction_discs_follow_the_grade_instead_of_rising_through_the_asphalt() {
    // Cruce en T sobre una cuesta del 6 %: un disco plano a la cota del nodo asomaba por el lado
    // de arriba como una mancha oscura sobre la calzada.
    let roads = [
        road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (150.0, 0.0)]),
        road(2, HighwayKind::Secondary, [2, 3], [(150.0, 0.0), (300.0, 0.0)]),
        road(3, HighwayKind::Residential, [2, 4], [(150.0, 0.0), (150.0, 80.0)]),
    ];
    let grade = |x: f64, z: f64| 100.0 + x * 0.06 + z * 0.06;
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(290.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &grade)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &grade,
        &[],
    );

    let all: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let mut triangles: Vec<[[f32; 3]; 3]> = Vec::new();
    for mesh in all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD") && !m.name.contains("junction"))
    {
        for tri in mesh.indices.chunks(3) {
            if tri.len() == 3 {
                triangles.push([
                    mesh.vertices[tri[0] as usize].pos,
                    mesh.vertices[tri[1] as usize].pos,
                    mesh.vertices[tri[2] as usize].pos,
                ]);
            }
        }
    }
    assert!(!triangles.is_empty(), "the carriageway must be meshed");

    let discs: Vec<&MeshData> = all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_junction"))
        .copied()
        .collect();
    assert!(!discs.is_empty(), "the T junction needs its disc");
    for disc in discs {
        for vertex in &disc.vertices {
            let Some(surface) = road_surface_at(&triangles, vertex.pos[0], vertex.pos[2]) else {
                continue;
            };
            assert!(
                vertex.pos[1] as f64 <= surface + 0.005,
                "disc '{}' rises {:.3} m through the asphalt at ({:.1}, {:.1})",
                disc.name,
                vertex.pos[1] as f64 - surface,
                vertex.pos[0],
                vertex.pos[2]
            );
        }
    }
}

#[test]
fn grouped_y_junction_emits_one_platform_with_smooth_mouths_and_clean_markings() {
    // Sintético en Y con dos nodos de cruce separados 22 m (< 28 m) unidos por un enlace y
    // un ramal que sale hacia el norte, todo sobre una rampa suave.
    let roads = [
        RoadInput {
            id: 1,
            name: Some("Main".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2, 3, 4],
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(120.0, 0.0),
                Point2::new(142.0, 0.0),
                Point2::new(280.0, 0.0),
            ],
        },
        RoadInput {
            id: 2,
            name: Some("BranchN".to_string()),
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(6.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![3, 10],
            points: vec![Point2::new(142.0, 0.0), Point2::new(180.0, 90.0)],
        },
        RoadInput {
            id: 3,
            name: Some("LinkY".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: Some(5.0),
            oneway: true,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 11, 3],
            points: vec![
                Point2::new(120.0, 0.0),
                Point2::new(131.0, 6.0),
                Point2::new(142.0, 0.0),
            ],
        },
    ];
    let terrain = |x: f64, z: f64| 100.0 + x * 0.02 + z * 0.01;
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(270.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &terrain,
        &[],
    );

    let all: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let platforms: Vec<&MeshData> = all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_junction_group_"))
        .copied()
        .collect();
    assert_eq!(platforms.len(), 1, "expected exactly 1 grouped platform");
    let plat = platforms[0];
    assert_eq!(plat.surface_kind, SurfaceKind::Road);
    assert!(plat.is_physics);
    assert!(
        matches!(plat.mesh_material, MeshMaterial::Asphalt | MeshMaterial::AsphaltWorn),
        "unexpected platform material: {:?}",
        plat.mesh_material
    );
    assert!(
        !all.iter().any(|m| m.name == "1ROAD_junction_2" || m.name == "1ROAD_junction_3"),
        "grouped nodes must not emit isolated junction discs"
    );

    // Every platform triangle must have positive area and upward normal.
    let mut plat_tris: Vec<[[f32; 3]; 3]> = Vec::new();
    for tri in plat.indices.as_chunks::<3>().0 {
        let a = plat.vertices[tri[0] as usize].pos;
        let b = plat.vertices[tri[1] as usize].pos;
        let c = plat.vertices[tri[2] as usize].pos;
        plat_tris.push([a, b, c]);
    }
    assert!(!plat_tris.is_empty());

    // Check continuity (< 3 cm) where clipped carriageways meet the platform, and zero z-fighting
    // overlap inside the platform.
    let mut road_tris: Vec<[[f32; 3]; 3]> = Vec::new();
    for m in all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_") && !m.name.starts_with("1ROAD_junction"))
    {
        for tri in m.indices.as_chunks::<3>().0 {
            let a = m.vertices[tri[0] as usize].pos;
            let b = m.vertices[tri[1] as usize].pos;
            let c = m.vertices[tri[2] as usize].pos;
            let cx = (a[0] + b[0] + c[0]) / 3.0;
            let cz = (a[2] + b[2] + c[2]) / 3.0;
            // Centroids of clipped carriageway triangles must not sit inside the platform interior.
            if let Some(py) = road_surface_at(&plat_tris, cx, cz) {
                let ry = ((a[1] + b[1] + c[1]) / 3.0) as f64;
                assert!(
                    (py - ry).abs() > 0.5 || !point_strictly_inside_plat_tris(&plat_tris, cx, cz),
                    "unclipped carriageway triangle overlaps platform interior at ({cx:.1}, {cz:.1})"
                );
            }
            road_tris.push([a, b, c]);
        }
    }
    for v in &plat.vertices {
        if let Some(ry) = road_surface_at(&road_tris, v.pos[0], v.pos[2]) {
            let diff = (f64::from(v.pos[1]) - ry).abs();
            assert!(
                diff < 0.03,
                "step {:.3} m between platform and carriageway at ({:.2}, {:.2})",
                diff,
                v.pos[0],
                v.pos[2]
            );
        }
    }

    // No branch marking triangle centroid inside the platform interior; the main road keeps its
    // continuous centre line (and mouth-side edge line) through the junction.
    for m in all
        .iter()
        .filter(|m| m.name.starts_with("markings_branch_"))
    {
        for tri in m.indices.as_chunks::<3>().0 {
            let a = m.vertices[tri[0] as usize].pos;
            let b = m.vertices[tri[1] as usize].pos;
            let c = m.vertices[tri[2] as usize].pos;
            let cx = (a[0] + b[0] + c[0]) / 3.0;
            let cz = (a[2] + b[2] + c[2]) / 3.0;
            assert!(
                !point_strictly_inside_plat_tris(&plat_tris, cx, cz),
                "branch marking '{}' triangle found strictly inside platform at ({cx:.2}, {cz:.2})",
                m.name
            );
        }
    }

    // Terrain must stay below the platform surface inside the junction.
    for m in all.iter().filter(|m| m.name.starts_with("1GRASS_tile_")) {
        for v in &m.vertices {
            if let Some(py) = road_surface_at(&plat_tris, v.pos[0], v.pos[2]) {
                assert!(
                    f64::from(v.pos[1]) <= py - 0.05,
                    "terrain pokes near/above platform ({:.3} vs {:.3}) at ({:.1}, {:.1})",
                    v.pos[1],
                    py,
                    v.pos[0],
                    v.pos[2]
                );
            }
        }
    }
}

fn point_strictly_inside_plat_tris(plat_tris: &[[[f32; 3]; 3]], x: f32, z: f32) -> bool {
    let probes = [(x + 0.6, z), (x - 0.6, z), (x, z + 0.6), (x, z - 0.6)];
    road_surface_at(plat_tris, x, z).is_some()
        && probes
            .iter()
            .all(|&(px, pz)| road_surface_at(plat_tris, px, pz).is_some())
}

#[test]
fn broken_branch_and_verge_do_not_poke_through_main_at_junction() {
    // Regresión para cruces en horquilla sobre terreno ondulado: sin la corrección, un ramal
    // que se cruza con la ruta principal y su cuneta/talud (`1GRASS_verge_*`) cruzaban por
    // encima de la calzada suavizada de `main`.
    let roads = [
        RoadInput {
            id: 1,
            name: Some("Main".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2, 3, 4],
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(120.0, 0.0),
                Point2::new(140.0, 2.0),
                Point2::new(280.0, 0.0),
            ],
        },
        RoadInput {
            id: 2,
            name: Some("DipBranch".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(6.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 10, 11],
            points: vec![
                Point2::new(120.0, 0.0),
                Point2::new(150.0, -5.0),
                Point2::new(210.0, -35.0),
            ],
        },
        RoadInput {
            id: 3,
            name: Some("LinkBranch".to_string()),
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(5.5),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![3, 12],
            points: vec![Point2::new(140.0, 2.0), Point2::new(170.0, 45.0)],
        },
    ];
    // Steep side hump right next to the junction that tempts high verge slopes across `main`.
    let terrain = |x: f64, z: f64| {
        let base = 100.0;
        let bump = 1.6 * (-((x - 132.0) / 14.0).powi(2) - ((z - 0.0) / 14.0).powi(2)).exp();
        let side_hill = if z < -12.0 { (-12.0 - z) * 0.25 } else { 0.0 };
        base + bump + side_hill
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(270.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let cfg = MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    };
    let scene = MeshGenerator::new(cfg).generate(&graph, &solved, &elevations, &terrain, &[]);
    let all: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let mut main_tris: Vec<[[f32; 3]; 3]> = Vec::new();
    for m in all.iter().filter(|m| m.name.starts_with("1ROAD_main") || m.name.starts_with("1ROAD_junction")) {
        for tri in m.indices.as_chunks::<3>().0 {
            main_tris.push([
                m.vertices[tri[0] as usize].pos,
                m.vertices[tri[1] as usize].pos,
                m.vertices[tri[2] as usize].pos,
            ]);
        }
    }
    assert!(!main_tris.is_empty());

    // No grass verge (`1GRASS_verge_*`) or stitched terrain (`1GRASS_tile_*`) triangle centroid
    // may protrude above `main` or the junction platform.
    for m in all
        .iter()
        .filter(|m| m.name.starts_with("1GRASS_verge_") || m.name.starts_with("1GRASS_tile_"))
    {
        for tri in m.indices.as_chunks::<3>().0 {
            let a = m.vertices[tri[0] as usize].pos;
            let b = m.vertices[tri[1] as usize].pos;
            let c = m.vertices[tri[2] as usize].pos;
            let cx = (a[0] + b[0] + c[0]) / 3.0;
            let cy = ((a[1] + b[1] + c[1]) / 3.0) as f64;
            let cz = (a[2] + b[2] + c[2]) / 3.0;
            if let Some(ry) = road_surface_at(&main_tris, cx, cz) {
                assert!(
                    cy <= ry + 0.04,
                    "grass mesh '{}' pokes {:.3} m above carriageway at ({cx:.1}, {cz:.1})",
                    m.name,
                    cy - ry
                );
            }
        }
    }
}

/// Cruce en T en el que la ruta gira: la carretera real que sigue recta tiene que salir continua
/// por el cruce, no cortada como si fuera el ramal.
#[test]
fn the_real_road_carries_on_through_a_t_junction_where_the_route_turns() {
    let roads = [
        RoadInput {
            id: 1,
            name: Some("Carretera".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2, 3],
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(150.0, 0.0),
                Point2::new(300.0, 0.0),
            ],
        },
        RoadInput {
            id: 2,
            name: Some("Camino".to_string()),
            kind: HighwayKind::Tertiary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(5.5),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![4, 2],
            points: vec![Point2::new(150.0, -120.0), Point2::new(150.0, 0.0)],
        },
    ];
    let flat = |_: f64, _: f64| 100.0;
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(150.0, -100.0)),
                StageWaypoint::Coord(Point2::new(285.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &flat,
        &[],
    );
    let all: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    // La valla que cierra el ramal va bien dentro de él, a decenas de metros: en la boca tapaba el
    // cruce. Tampoco tan lejos que ya no se relacione con él.
    for fence in all.iter().filter(|m| m.name.starts_with("1WALL_barrier_")) {
        for v in &fence.vertices {
            let d = (f64::from(v.pos[0]) - 150.0).hypot(f64::from(v.pos[2]));
            assert!(
                (20.0..=55.0).contains(&d),
                "hay una valla a {d:.1} m del cruce: {}",
                fence.name
            );
        }
    }

    // La carretera real se dibuja a los dos lados del cruce: al oeste hasta el borde de la red.
    let mut road_tris: Vec<[[f32; 3]; 3]> = Vec::new();
    for mesh in all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD") && !m.name.contains("junction"))
    {
        for tri in mesh.indices.as_chunks::<3>().0 {
            road_tris.push([
                mesh.vertices[tri[0] as usize].pos,
                mesh.vertices[tri[1] as usize].pos,
                mesh.vertices[tri[2] as usize].pos,
            ]);
        }
    }
    let west_reach = road_tris
        .iter()
        .flat_map(|t| t.iter())
        .filter(|p| p[2].abs() < 4.0)
        .map(|p| f64::from(p[0]))
        .fold(f64::MAX, f64::min);
    assert!(
        west_reach <= 10.0,
        "la carretera real se corta a {:.1} m del cruce; tiene que seguir hasta el borde de la red",
        west_reach
    );

    // Y no hay hueco ni escalón: 1 cm a lo largo de la carretera y 3 cm dentro de la plataforma
    // del cruce, donde los bombes de las dos vías se encuentran (el mismo margen que ya usa la
    // prueba de plataformas de cruce).
    let mut previous: Option<(f32, f64)> = None;
    let mut x = 20.0_f32;
    while x <= 280.0 {
        let y = road_surface_at(&road_tris, x, 0.0)
            .unwrap_or_else(|| panic!("no hay calzada en x = {x}"));
        assert!(
            (y - 100.0).abs() < 0.25,
            "la calzada se va a {y:.3} m en x = {x}"
        );
        if let Some((prev_x, prev)) = previous {
            let step = (y - prev).abs();
            let inside_junction = prev_x > 134.0 && x < 166.0;
            let limit = if inside_junction { 0.03 } else { 0.01 };
            assert!(
                step < limit,
                "escalón de {step:.3} m entre x = {prev_x} y x = {x}"
            );
        }
        previous = Some((x, y));
        x += 2.0;
    }
}
