// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Castles, fortification walls and defensive towers: a curtain of stone with a walkway and
//! merlons, thick enough to read as a wall from the road, and physics only where it can be
//! reached.

use std::collections::HashSet;

use terracorsa_road_solver::{
    build_decor_buildings, BuildingInput, DecorBuildingSettings, ElevationSolver,
    ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig, MeshGenerator,
    MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint, SurfaceKind,
    TerrainSurfaceIndex, TrackMode, Vertex, WallInput, CASTLE_WALL_DEFAULT_HEIGHT_M,
    CASTLE_WALL_MERLON_HEIGHT_M, CASTLE_WALL_MERLON_PERIOD_M, CASTLE_WALL_THICKNESS_M,
};

fn road(id: u64, kind: HighwayKind, surface: RoadSurfaceType, points: &[(f64, f64)]) -> RoadInput {
    let node_ids: Vec<u64> = (0..points.len() as u64).map(|i| id * 100 + i + 1).collect();
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind,
        surface,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

fn max_y(mesh: &MeshData) -> f32 {
    mesh.vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max)
}

/// A straight road along `z = 0`, flat terrain at 100 m, and the scene the generator makes of it.
fn scene_with_castle_walls(castle_walls: Vec<WallInput>) -> GeneratedScene {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(-60.0, 0.0), (60.0, 0.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-50.0, 0.0)),
                StageWaypoint::Coord(Point2::new(50.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("stage solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_castle_walls(castle_walls)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

fn ring(x0: f64, z0: f64, x1: f64, z1: f64) -> Vec<Point2> {
    vec![
        Point2::new(x0, z0),
        Point2::new(x1, z0),
        Point2::new(x1, z1),
        Point2::new(x0, z1),
        Point2::new(x0, z0),
    ]
}

#[test]
fn a_closed_castle_wall_near_the_road_is_a_collidable_crenellated_curtain() {
    // A 24 x 24 m curtain ring 30 m north of the road: within reach of the network.
    let walls = vec![WallInput {
        id: 77,
        points: ring(-12.0, 30.0, 12.0, 54.0),
        closed: true,
        height_m: 0.0,
        material: Some("stone".into()),
        from_farmyard: false,
    }];
    let scene = scene_with_castle_walls(walls);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "1WALL_muralla_77")
        .expect("a castle wall within 150 m of the road must be emitted with the 1WALL_ prefix");
    assert!(
        wall.is_physics,
        "a reachable castle wall must carry physics"
    );
    assert_eq!(wall.mesh_material, MeshMaterial::Stone);

    // The curtain is 2 m thick: the four faces of a straight stretch sit 2 m apart.
    let north: Vec<&Vertex> = wall
        .vertices
        .iter()
        .filter(|v| v.pos[0].abs() < 6.0 && v.pos[2] < 40.0)
        .collect();
    assert!(!north.is_empty());
    let z_min = north.iter().map(|v| v.pos[2]).fold(f32::INFINITY, f32::min);
    let z_max = north
        .iter()
        .map(|v| v.pos[2])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        ((z_max - z_min) as f64 - CASTLE_WALL_THICKNESS_M).abs() < 0.3,
        "the curtain must be {CASTLE_WALL_THICKNESS_M} m thick, got {:.2} m",
        z_max - z_min
    );

    // Default height with no mapped `height`, plus the merlons on top of the walkway.
    let walkway = 100.0 + f64::from(CASTLE_WALL_DEFAULT_HEIGHT_M);
    let top = f64::from(max_y(wall));
    assert!(
        (top - (walkway + CASTLE_WALL_MERLON_HEIGHT_M)).abs() < 0.1,
        "the merlons must stand {CASTLE_WALL_MERLON_HEIGHT_M} m over the walkway, got {top:.2}"
    );
    let at_walkway = wall
        .vertices
        .iter()
        .filter(|v| (f64::from(v.pos[1]) - walkway).abs() < 0.05)
        .count();
    assert!(
        at_walkway >= 8,
        "the walkway itself must be drawn under the merlons, found {at_walkway} vertices"
    );

    // Merlons all along the ring: one every 1.5 m of a ~96 m perimeter leaves room for dozens.
    let crest = wall
        .vertices
        .iter()
        .filter(|v| (f64::from(v.pos[1]) - (walkway + CASTLE_WALL_MERLON_HEIGHT_M)).abs() < 0.05)
        .count();
    assert!(
        crest >= 100,
        "a crenellated ring must have many merlon tops, found {crest} vertices"
    );

    // Nothing of the curtain may sit over the carriageway.
    let half_w = 3.5;
    for v in &wall.vertices {
        if v.pos[2].abs() < 20.0 {
            assert!(
                f64::from(v.pos[2].abs()) >= half_w + 0.4,
                "castle wall vertex encroached on the carriageway at z = {}",
                v.pos[2]
            );
        }
    }
}

#[test]
fn the_castle_wall_keeps_out_of_the_carriageway_when_it_crosses_it() {
    // A curtain drawn straight across the road: the pieces over the asphalt must be cut away.
    let walls = vec![WallInput {
        id: 66,
        points: vec![Point2::new(0.0, -40.0), Point2::new(0.0, 40.0)],
        closed: false,
        height_m: 0.0,
        material: None,
        from_farmyard: false,
    }];
    let scene = scene_with_castle_walls(walls);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "1WALL_muralla_66")
        .expect("the two clear stretches of a cut curtain are drawn");
    assert!(
        wall.vertices
            .iter()
            .all(|v| f64::from(v.pos[2].abs()) >= 4.4),
        "no piece of the curtain may bridge the carriageway or its half-metre clearance"
    );
}

#[test]
fn merlons_sit_every_one_and_a_half_metres_along_a_straight_curtain() {
    let walls = vec![WallInput {
        id: 88,
        points: vec![Point2::new(-15.0, 40.0), Point2::new(15.0, 40.0)],
        closed: false,
        height_m: 0.0,
        material: None,
        from_farmyard: false,
    }];
    let scene = scene_with_castle_walls(walls);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "1WALL_muralla_88")
        .expect("straight curtain");
    let crest_y = 100.0 + f64::from(CASTLE_WALL_DEFAULT_HEIGHT_M) + CASTLE_WALL_MERLON_HEIGHT_M;
    // Merlon centres: average the x of the four top vertices of each merlon.
    let mut xs: Vec<f32> = wall
        .vertices
        .iter()
        .filter(|v| (f64::from(v.pos[1]) - crest_y).abs() < 0.05)
        .map(|v| v.pos[0])
        .collect();
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    xs.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
    // Every merlon top is a quad: pairs of vertices `2 * half_len` apart, so neighbouring merlon
    // centres are a whole period apart.
    let mut centres: Vec<f32> = Vec::new();
    let mut i = 0;
    while i < xs.len() {
        if i + 1 < xs.len() && (xs[i + 1] - xs[i]) < 1.0 {
            centres.push(0.5 * (xs[i] + xs[i + 1]));
            i += 2;
        } else {
            i += 1;
        }
    }
    assert!(
        centres.len() >= 15,
        "a 30 m curtain takes about twenty merlons, found {}",
        centres.len()
    );
    let gaps: Vec<f64> = centres.windows(2).map(|w| f64::from(w[1] - w[0])).collect();
    for gap in &gaps {
        assert!(
            (gap - CASTLE_WALL_MERLON_PERIOD_M).abs() < 0.05,
            "merlons must stand one every {CASTLE_WALL_MERLON_PERIOD_M} m, got {gap:.3}"
        );
    }
}

#[test]
fn a_castle_wall_far_from_the_network_is_drawn_without_physics() {
    // 200 m from the road: still inside the corridor it draws, too far away to be walked into.
    let walls = vec![WallInput {
        id: 99,
        points: ring(-12.0, 200.0, 12.0, 224.0),
        closed: true,
        height_m: 0.0,
        material: Some("stone".into()),
        from_farmyard: false,
    }];
    let scene = scene_with_castle_walls(walls);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "DECOR_muralla_99")
        .expect("a castle wall beyond 150 m of the road is scenery, not physics");
    assert!(
        !wall.is_physics,
        "a castle wall nobody can reach must not add collision"
    );
    assert_eq!(wall.mesh_material, MeshMaterial::Stone);
}

#[test]
fn a_defensive_tower_without_height_is_stone_crenellated_and_has_no_tiled_roof() {
    let towers = vec![BuildingInput {
        id: 4242,
        polygon: vec![
            Point2::new(-4.0, 24.0),
            Point2::new(4.0, 24.0),
            Point2::new(4.0, 32.0),
            Point2::new(-4.0, 32.0),
        ],
        height_m: 15.2,
        levels: None,
        kind: Some("defensive_tower".into()),
        roof_shape: None,
        building_colour: None,
        roof_colour: None,
        building_material: None,
        amenity_or_shop: Some("tower".into()),
    }];
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(-60.0, 0.0), (60.0, 0.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-50.0, 0.0)),
                StageWaypoint::Coord(Point2::new(50.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("stage solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &flat,
        &towers,
    );
    let all = meshes(&scene);

    let walls = all
        .iter()
        .find(|m| m.name == "bldg_4242")
        .expect("the tower walls");
    assert_eq!(
        walls.mesh_material,
        MeshMaterial::Stone,
        "a defensive tower is dressed in stone, never the white render of a house"
    );
    assert!(
        !all.iter()
            .any(|m| m.name == "roof_bldg_4242" && !m.indices.is_empty()),
        "a tower with no roof data must not get a tiled roof"
    );
    // The parapet on the walkway, a mesh of its own, stands a merlon over the tower top.
    let parapet = all
        .iter()
        .find(|m| m.name == "bldg_4242_upper")
        .expect("the crenellated parapet");
    let top = f64::from(max_y(parapet));
    assert!(
        (top - 116.05).abs() < 0.15,
        "the crenellated walkway of a 15.2 m tower must reach ~116.05 m, got {top:.2}"
    );
}

#[test]
fn a_castle_in_the_landscape_band_is_stone_with_a_flat_walkway() {
    // A grass tile covering the area, so the decor band can seat its buildings on it.
    let tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex {
                pos: [-300.0, 100.0, -300.0],
                normal: [0.0, 1.0, 0.0],
                uv: [0.0, 0.0],
            },
            Vertex {
                pos: [300.0, 100.0, -300.0],
                normal: [0.0, 1.0, 0.0],
                uv: [1.0, 0.0],
            },
            Vertex {
                pos: [300.0, 100.0, 300.0],
                normal: [0.0, 1.0, 0.0],
                uv: [1.0, 1.0],
            },
            Vertex {
                pos: [-300.0, 100.0, 300.0],
                normal: [0.0, 1.0, 0.0],
                uv: [0.0, 1.0],
            },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    let roads = vec![road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        &[(-200.0, 0.0), (200.0, 0.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let route = vec![Point2::new(-200.0, 0.0), Point2::new(200.0, 0.0)];
    let buildings = vec![
        BuildingInput {
            id: 5150,
            polygon: vec![
                Point2::new(-6.0, 60.0),
                Point2::new(6.0, 60.0),
                Point2::new(6.0, 72.0),
                Point2::new(-6.0, 72.0),
            ],
            height_m: 18.0,
            levels: None,
            kind: Some("defensive_tower".into()),
            roof_shape: None,
            building_colour: None,
            roof_colour: None,
            building_material: None,
            amenity_or_shop: Some("tower".into()),
        },
        BuildingInput {
            id: 5151,
            polygon: vec![
                Point2::new(-40.0, 60.0),
                Point2::new(-28.0, 60.0),
                Point2::new(-28.0, 72.0),
                Point2::new(-40.0, 72.0),
            ],
            height_m: 7.0,
            levels: Some(2),
            kind: Some("house".into()),
            roof_shape: None,
            building_colour: None,
            roof_colour: None,
            building_material: None,
            amenity_or_shop: None,
        },
    ];
    let decor = build_decor_buildings(
        &graph,
        &HashSet::new(),
        &route,
        &buildings,
        &HashSet::new(),
        &surface,
        &DecorBuildingSettings::default(),
    );
    let stone: Vec<&MeshData> = decor
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Stone)
        .collect();
    assert!(
        !stone.is_empty(),
        "the tower of the landscape band must be drawn in stone"
    );
    // Nothing of the tower goes over its own height: a flat walkway, not a tiled pyramid.
    let tower_top = stone
        .iter()
        .flat_map(|m| m.vertices.iter())
        .filter(|v| (v.pos[0] - 0.0).abs() < 12.0 && (v.pos[2] - 66.0).abs() < 12.0)
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (f64::from(tower_top) - 118.0).abs() < 0.15,
        "an 18 m tower on 100 m ground must top out at 118 m, got {tower_top:.2}"
    );
}
