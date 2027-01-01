// SPDX-License-Identifier: AGPL-3.0-or-later

//! Material and UV-scale contract of the generated meshes: every mesh states the material it
//! is drawn with, and its UVs advance in world meters so texels keep a real size.

use terracorsa_road_solver::{
    BuildingInput, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData,
    MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    StreetAnnotations, TrackMode,
};

fn road(
    id: u64,
    kind: HighwayKind,
    surface: RoadSurfaceType,
    points: &[(f64, f64)],
) -> RoadInput {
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

fn build_scene(roads: &[RoadInput], buildings: &[BuildingInput]) -> GeneratedScene {
    build_scene_with_street(roads, buildings, StreetAnnotations::default())
}

/// The same scene built for a place of the given latitude and longitude, which is what decides the
/// roofs and the walls of the houses.
fn build_scene_at(
    roads: &[RoadInput],
    buildings: &[BuildingInput],
    street: StreetAnnotations,
    lat: f64,
    lon: f64,
) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .with_site(lat, lon)
        .generate(&graph, &solved, &elevations, &flat, buildings)
}

fn build_scene_with_street(
    roads: &[RoadInput],
    buildings: &[BuildingInput],
    street: StreetAnnotations,
) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, buildings)
}

/// Built-up area around the origin so a residential street there counts as urban.
fn village_ring() -> Vec<Point2> {
    vec![
        Point2::new(-400.0, -400.0),
        Point2::new(400.0, -400.0),
        Point2::new(400.0, 400.0),
        Point2::new(-400.0, 400.0),
    ]
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

#[test]
fn trunk_road_is_black_asphalt_and_local_street_is_worn() {
    let roads = vec![
        road(
            1,
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            &[(0.0, 0.0), (200.0, 0.0)],
        ),
        road(
            2,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[(0.0, 120.0), (200.0, 120.0)],
        ),
    ];
    let scene = build_scene(&roads, &[]);
    let all = meshes(&scene);
    let carriageways: Vec<&&MeshData> = all
        .iter()
        .filter(|m| m.name.starts_with("1ROAD") && !m.name.contains("junction"))
        .collect();
    assert!(!carriageways.is_empty(), "expected carriageway meshes");
    assert!(
        carriageways.iter().any(|m| m.mesh_material == MeshMaterial::Asphalt),
        "primary road must use black asphalt"
    );
    assert!(
        carriageways
            .iter()
            .any(|m| m.mesh_material == MeshMaterial::AsphaltWorn),
        "residential street must use the lighter worn asphalt"
    );
}

#[test]
fn gravel_and_dirt_tracks_get_their_own_material() {
    let roads = vec![
        road(
            1,
            HighwayKind::Track,
            RoadSurfaceType::Gravel,
            &[(0.0, 0.0), (150.0, 0.0)],
        ),
        road(
            2,
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[(0.0, 120.0), (150.0, 120.0)],
        ),
    ];
    let scene = build_scene(&roads, &[]);
    let all = meshes(&scene);

    let gravel = all
        .iter()
        .find(|m| m.name.starts_with("1GRAVEL") && m.is_physics)
        .expect("gravel track mesh");
    assert_eq!(gravel.mesh_material, MeshMaterial::Gravel);

    let dirt = all
        .iter()
        .find(|m| m.name.starts_with("1DIRT") && m.is_physics)
        .expect("dirt track mesh");
    assert_eq!(dirt.mesh_material, MeshMaterial::Dirt);

    let shoulder = all
        .iter()
        .find(|m| m.name.contains("shoulder") && m.is_physics)
        .expect("gravel shoulder mesh");
    assert_eq!(shoulder.mesh_material, MeshMaterial::Shoulder);
}

#[test]
fn sidewalk_is_pavement_and_curb_face_is_curb() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (200.0, 0.0)],
    )];
    let scene = build_scene_with_street(
        &roads,
        &[],
        StreetAnnotations::default().with_urban_area(village_ring()),
    );
    let all = meshes(&scene);

    let sidewalk = all
        .iter()
        .find(|m| m.name.contains("_sidewalk_"))
        .expect("sidewalk mesh");
    assert_eq!(sidewalk.mesh_material, MeshMaterial::Pavement);

    let curb = all
        .iter()
        .find(|m| m.name.contains("_curb_"))
        .expect("curb mesh");
    assert_eq!(
        curb.mesh_material,
        MeshMaterial::Curb,
        "the curb face must not reuse the racing kerb texture"
    );

    let kerbs: Vec<&&MeshData> = all.iter().filter(|m| m.name.starts_with("1KERB")).collect();
    assert!(
        kerbs.iter().all(|m| m.mesh_material == MeshMaterial::Kerb),
        "racing kerbs keep the red/white circuit texture"
    );
}

#[test]
fn house_roof_is_terracotta_and_industrial_hall_is_concrete() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 300,
            polygon: vec![
                Point2::new(10.0, 15.0),
                Point2::new(34.0, 15.0),
                Point2::new(34.0, 31.0),
                Point2::new(10.0, 31.0),
            ],
            height_m: 8.0,
            levels: Some(2),
            kind: Some("warehouse".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 7,
            polygon: vec![
                Point2::new(50.0, 15.0),
                Point2::new(62.0, 15.0),
                Point2::new(62.0, 25.0),
                Point2::new(50.0, 25.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("residential".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    let house_wall = all
        .iter()
        .find(|m| m.name == "bldg_7")
        .expect("house wall mesh");
    assert!(
        matches!(
            house_wall.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "village house walls must use a palette wall, got {:?}",
        house_wall.mesh_material
    );

    let house_roof = all
        .iter()
        .find(|m| m.name == "roof_bldg_7")
        .expect("house roof mesh");
    assert_eq!(house_roof.mesh_material, MeshMaterial::Roof);

    let hall_roof = all
        .iter()
        .find(|m| m.name == "roof_bldg_300")
        .expect("industrial hall roof");
    assert_eq!(hall_roof.mesh_material, MeshMaterial::IndustrialRoof);

    let hall_wall = all
        .iter()
        .find(|m| m.name == "bldg_300")
        .expect("industrial hall walls");
    assert_eq!(hall_wall.mesh_material, MeshMaterial::IndustrialWall);
}

#[test]
fn physics_mesh_names_keep_their_ac_surface_prefix() {
    let roads = vec![
        road(
            1,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[(0.0, 0.0), (200.0, 0.0)],
        ),
        road(
            2,
            HighwayKind::Track,
            RoadSurfaceType::Gravel,
            &[(0.0, 120.0), (200.0, 120.0)],
        ),
        road(
            3,
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[(0.0, 240.0), (200.0, 240.0)],
        ),
    ];
    let scene = build_scene(&roads, &[]);
    for mesh in meshes(&scene).iter().filter(|m| m.is_physics) {
        let prefix = mesh.surface_kind.ac_prefix();
        assert!(
            mesh.name.starts_with(prefix),
            "mesh '{}' carries surface {:?} but not its '{}' prefix",
            mesh.name,
            mesh.surface_kind,
            prefix
        );
    }
}

#[test]
fn carriageway_uvs_advance_in_world_meters() {
    let width_m = 7.0;
    let roads = vec![RoadInput {
        width_m: Some(width_m),
        ..road(
            1,
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            &[(0.0, 0.0), (100.0, 0.0)],
        )
    }];
    let scene = build_scene(&roads, &[]);
    let road_mesh = meshes(&scene)
        .into_iter()
        .find(|m| m.name.starts_with("1ROAD"))
        .expect("road mesh");

    let tile = MeshMaterial::Asphalt.uv_tile_m();
    // La sección lleva dos cuadriláteros (una mitad por lado de la cumbrera del bombeo), así que
    // el ancho completo se mide sobre los ocho vértices de la primera sección.
    let first_section = &road_mesh.vertices[..8];
    let u_min = first_section.iter().map(|v| v.uv[0]).fold(f32::INFINITY, f32::min);
    let u_max = first_section
        .iter()
        .map(|v| v.uv[0])
        .fold(f32::NEG_INFINITY, f32::max);
    let width_uv = u_max - u_min;
    assert!(
        (width_uv - width_m / tile).abs() < 1e-3,
        "carriageway UV must span width/tile = {} but spans {}",
        width_m / tile,
        width_uv
    );
    let v_min = first_section.iter().map(|v| v.uv[1]).fold(f32::INFINITY, f32::min);
    let v_max = first_section
        .iter()
        .map(|v| v.uv[1])
        .fold(f32::NEG_INFINITY, f32::max);
    let along_uv = (v_max - v_min) * tile;
    let centres: Vec<&terracorsa_road_solver::Vertex> = first_section
        .iter()
        .filter(|v| (v.uv[0] - u_min).abs() < (v.uv[0] - u_max).abs())
        .collect();
    let along_world = if centres.len() >= 2 {
        ((centres[0].pos[0] - centres[1].pos[0]).powi(2)
            + (centres[0].pos[2] - centres[1].pos[2]).powi(2))
        .sqrt()
    } else {
        0.0
    };
    assert!(
        (along_uv - along_world).abs() < 0.05,
        "carriageway UV must advance in meters: {along_uv} m of UV for {along_world} m of road"
    );
}

#[test]
fn sidewalk_uvs_give_a_0_4_m_paving_slab() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (100.0, 0.0)],
    )];
    let scene = build_scene_with_street(
        &roads,
        &[],
        StreetAnnotations::default().with_urban_area(village_ring()),
    );
    let sidewalk = meshes(&scene)
        .into_iter()
        .find(|m| m.name.contains("_sidewalk_"))
        .expect("sidewalk mesh");

    let tile = MeshMaterial::Pavement.uv_tile_m();
    let first = &sidewalk.vertices[0..4];
    let world_width = ((first[0].pos[0] - first[1].pos[0]).powi(2)
        + (first[0].pos[2] - first[1].pos[2]).powi(2))
    .sqrt();
    let uv_width = (first[1].uv[0] - first[0].uv[0]).abs() * tile;
    assert!(
        (world_width - uv_width).abs() < 0.05,
        "sidewalk UV width {uv_width} m must match its real width {world_width} m"
    );
    assert!(
        world_width >= 1.0,
        "expected a sidewalk at least 1 m wide, got {world_width}"
    );
}

#[test]
fn facade_uvs_are_world_metres_and_the_openings_come_from_the_plan() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![BuildingInput {
        id: 11,
        polygon: vec![
            Point2::new(20.0, 15.0),
            Point2::new(36.0, 15.0),
            Point2::new(36.0, 27.0),
            Point2::new(20.0, 27.0),
        ],
        height_m: 9.6,
        levels: Some(3),
        kind: Some("residential".into()),
        ..Default::default()
    }];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "bldg_11")
        .expect("house wall mesh");

    // First quad: a 16 m long wall, from the foot of the foundation to the eave. Its UVs advance
    // in world metres on both axes now that no window grid is painted into the texture.
    let (u_max, v_max) = wall.vertices[0..4].iter().fold((0.0_f32, 0.0_f32), |acc, v| {
        (acc.0.max(v.uv[0]), acc.1.max(v.uv[1]))
    });
    let tile = match wall.mesh_material {
        MeshMaterial::Stone | MeshMaterial::StoneRubble | MeshMaterial::Brick => 2.4_f32,
        other => other.uv_tile_m(),
    };
    let bays = 16.0 / tile;
    assert!(
        (u_max - bays).abs() < 0.05,
        "16 m wall must span {bays} tiles of {tile} m, got {u_max}"
    );
    // 9.6 m of wall plus the 0.6 m foundation skirt under the ground.
    let stories = 10.2 / tile;
    assert!(
        (v_max - stories).abs() < 0.05,
        "a 3-storey wall must span {stories} tiles vertically, got {v_max}"
    );

    // The openings are their own quads of the painted atlas, three bays to a floor.
    let facade = all
        .iter()
        .find(|m| m.name == "bldg_11_facade")
        .expect("facade mesh");
    assert_eq!(facade.mesh_material, MeshMaterial::FacadeAtlas);
    let in_cell = |quad: &[terracorsa_road_solver::Vertex], column: f32, row: f32| {
        let (u0, u1) = (column * 0.25, (column + 1.0) * 0.25);
        let (v0, v1) = (row * 0.25, (row + 1.0) * 0.25);
        quad.iter().all(|v| {
            v.uv[0] >= u0 - 1e-3
                && v.uv[0] <= u1 + 1e-3
                && v.uv[1] >= v0 - 1e-3
                && v.uv[1] <= v1 + 1e-3
        })
    };
    // The window cell: first column, first row of the atlas grid.
    let windows = facade
        .vertices
        .chunks(4)
        .filter(|quad| in_cell(quad, 0.0, 0.0))
        .count();
    assert!(
        windows >= 6,
        "three floors of bays want their windows, got {windows} window quads"
    );
}

#[test]
fn roof_uvs_are_one_tile_repeat_per_four_meters() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![BuildingInput {
        id: 11,
        polygon: vec![
            Point2::new(20.0, 15.0),
            Point2::new(36.0, 15.0),
            Point2::new(36.0, 27.0),
            Point2::new(20.0, 27.0),
        ],
        height_m: 6.4,
        levels: Some(2),
        kind: Some("residential".into()),
        ..Default::default()
    }];
    let scene = build_scene(&roads, &buildings);
    let roof = meshes(&scene)
        .into_iter()
        .find(|m| m.name == "roof_bldg_11")
        .expect("roof mesh");
    let tile = MeshMaterial::Roof.uv_tile_m();
    let span = (roof.vertices[0].uv[0] - roof.vertices[1].uv[0]).abs();
    let world = roof.vertices[0].pos[0] - roof.vertices[1].pos[0];
    assert!(
        (span * tile - world.abs()).abs() < 0.05,
        "roof UVs must advance in meters: {} m of UV for {} m of roof",
        span * tile,
        world.abs()
    );
}

#[test]
fn a_rally_route_keeps_each_surface_its_own_material() {
    // The route starts on a gravel track and continues on an asphalted tertiary road. Every
    // carriageway segment must carry its own OSM surface instead of the first sample's.
    let gravel = RoadInput {
        id: 1,
        name: Some("Camino de grava".into()),
        kind: HighwayKind::Track,
        surface: RoadSurfaceType::Gravel,
        lanes: 1,
        width_m: Some(3.5),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(150.0, 0.0)],
    };
    let asphalt = RoadInput {
        id: 2,
        name: Some("Carretera asfaltada".into()),
        kind: HighwayKind::Tertiary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![2, 3],
        points: vec![Point2::new(150.0, 0.0), Point2::new(300.0, 0.0)],
    };
    let graph = RoadGraph::from_roads(&[gravel, asphalt]).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(1.0, 0.0)),
                StageWaypoint::Coord(Point2::new(299.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .generate(&graph, &solved, &elevations, &flat, &[]);

    let all = meshes(&scene);
    let carriageways: Vec<&&MeshData> = all
        .iter()
        .filter(|m| {
            (m.name.starts_with("1GRAVEL_main")
                || m.name.starts_with("1ROAD_main")
                || m.name.starts_with("1DIRT_main"))
                && !m.name.contains("shoulder")
                && !m.name.contains("drain")
        })
        .collect();
    assert!(
        carriageways
            .iter()
            .any(|m| m.mesh_material == MeshMaterial::Gravel),
        "el tramo de grava tiene que llevar mat_gravel: {:?}",
        carriageways.iter().map(|m| (&m.name, m.mesh_material)).collect::<Vec<_>>()
    );
    assert!(
        carriageways
            .iter()
            .any(|m| matches!(m.mesh_material, MeshMaterial::Asphalt | MeshMaterial::AsphaltWorn)),
        "el tramo asfaltado no puede pintarse con el material del primero: {:?}",
        carriageways.iter().map(|m| (&m.name, m.mesh_material)).collect::<Vec<_>>()
    );
}

#[test]
fn facade_10m_two_floors_lays_its_door_and_its_plinth_and_keeps_the_medianera_blind() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 41,
            polygon: vec![
                Point2::new(10.0, 12.0),
                Point2::new(20.0, 12.0),
                Point2::new(20.0, 20.0),
                Point2::new(10.0, 20.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("residential".into()),
            ..Default::default()
        },
        // Narrow 1.0m end bevel & party wall against building 41 at x=20
        BuildingInput {
            id: 42,
            polygon: vec![
                Point2::new(20.1, 12.0),
                Point2::new(26.1, 12.0),
                Point2::new(26.1, 19.0),
                Point2::new(25.1, 20.0),
                Point2::new(20.1, 20.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    // The wall is one plain surface of the palette, repeated in world metres.
    let wall_41 = all
        .iter()
        .find(|m| m.name == "bldg_41")
        .expect("10m house wall");
    assert!(
        matches!(
            wall_41.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "a village wall is a palette material, got {:?}",
        wall_41.mesh_material
    );
    let first_quad = &wall_41.vertices[0..4];
    let u_max = first_quad.iter().map(|v| v.uv[0]).fold(0.0_f32, f32::max);
    let v_max = first_quad.iter().map(|v| v.uv[1]).fold(0.0_f32, f32::max);
    let tile = match wall_41.mesh_material {
        MeshMaterial::Stone | MeshMaterial::StoneRubble | MeshMaterial::Brick => 2.4_f32,
        other => other.uv_tile_m(),
    };
    assert!(
        (u_max - 10.0 / tile).abs() < 0.05 && u_max >= 1.0,
        "a 10 m wall must repeat {:.2} tiles, got u_max={u_max}",
        10.0 / tile
    );
    assert!(
        (v_max - 7.0 / tile).abs() < 0.05,
        "a 2-storey wall is {:.2} tiles high with its skirt, got v_max={v_max}",
        7.0 / tile
    );

    // The street wall carries its door and its plinth as cells of the painted atlas.
    let facade = all
        .iter()
        .find(|m| m.name == "bldg_41_facade")
        .expect("street-facing house should emit its facade atlas mesh");
    assert_eq!(facade.mesh_material, MeshMaterial::FacadeAtlas);
    // The door cell: fourth column of the first row of the atlas.
    let door = facade
        .vertices
        .chunks(4)
        .any(|quad| quad.iter().all(|v| v.uv[0] >= 0.75 - 1e-3 && v.uv[1] <= 0.25 + 1e-3));
    assert!(door, "the street wall must open with an entrance door");
    let plinth = all
        .iter()
        .find(|m| m.name == "bldg_41_zocalo")
        .expect("street-facing house should emit a ground-floor plinth");
    assert!(
        matches!(
            plinth.mesh_material,
            MeshMaterial::Stone | MeshMaterial::StoneRubble
        ),
        "the plinth is stone, got {:?}",
        plinth.mesh_material
    );

    // Narrow <1.5m face and shared party wall (medianera) stay blind, in the same wall material as
    // the street facade: a house does not change render from one face to the next.
    let blind_42 = all
        .iter()
        .find(|m| m.name == "bldg_42_blind")
        .expect("narrow face / medianera should emit blind wall mesh");
    assert!(
        matches!(
            blind_42.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "a medianera is the wall of the house without openings, got {:?}",
        blind_42.mesh_material
    );
}

#[test]
fn industrial_warehouse_40x20_has_low_slope_gable_roof_corrugated_material_and_gate() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (160.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 501,
            polygon: vec![
                Point2::new(20.0, 14.0),
                Point2::new(60.0, 14.0),
                Point2::new(60.0, 34.0),
                Point2::new(20.0, 34.0),
            ],
            height_m: 7.0,
            levels: Some(1),
            kind: Some("industrial".into()),
            ..Default::default()
        },
        // 6-vertex L-shaped industrial building must still get a sloped gabled roof
        BuildingInput {
            id: 502,
            polygon: vec![
                Point2::new(80.0, 14.0),
                Point2::new(105.0, 14.0),
                Point2::new(105.0, 26.0),
                Point2::new(93.0, 26.0),
                Point2::new(93.0, 34.0),
                Point2::new(80.0, 34.0),
            ],
            height_m: 6.5,
            levels: Some(1),
            kind: Some("warehouse".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    let wall = all
        .iter()
        .find(|m| m.name == "bldg_501")
        .expect("industrial wall");
    assert_eq!(wall.mesh_material, MeshMaterial::IndustrialWall);

    let roof = all
        .iter()
        .find(|m| m.name == "roof_bldg_501")
        .expect("industrial roof");
    assert_eq!(roof.mesh_material, MeshMaterial::IndustrialRoof);
    let min_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let max_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let ridge_h = max_y - min_y;
    let slope_deg = (ridge_h / 10.0).atan().to_degrees();
    assert!(
        (9.5..=15.5).contains(&slope_deg),
        "40x20 industrial gable roof slope should be 10-15 deg, got {slope_deg:.2} deg (ridge_h={ridge_h})"
    );
    assert!(
        all.iter()
            .any(|m| m.name == "bldg_501_gate" && m.mesh_material == MeshMaterial::IndustrialDoor),
        "street-facing industrial hall must emit a large rolling gate"
    );

    let l_roof = all
        .iter()
        .find(|m| m.name == "roof_bldg_502")
        .expect("L-shaped warehouse roof");
    let l_min_y = l_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let l_max_y = l_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        l_max_y - l_min_y > 0.8,
        "L-shaped industrial building must get a sloped gabled roof, not flat"
    );
}

#[test]
fn building_colour_and_roof_shape_tags_control_tint_and_geometry() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (140.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 601,
            polygon: vec![
                Point2::new(10.0, 12.0),
                Point2::new(24.0, 12.0),
                Point2::new(24.0, 22.0),
                Point2::new(10.0, 22.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            roof_shape: Some("hipped".into()),
            building_colour: Some("#c0a080".into()),
            roof_colour: Some("#406080".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 602,
            polygon: vec![
                Point2::new(40.0, 12.0),
                Point2::new(54.0, 12.0),
                Point2::new(54.0, 22.0),
                Point2::new(40.0, 22.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            roof_shape: Some("flat".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 603,
            polygon: vec![
                Point2::new(70.0, 12.0),
                Point2::new(84.0, 12.0),
                Point2::new(84.0, 22.0),
                Point2::new(70.0, 22.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            roof_shape: Some("gabled".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    let w601 = all.iter().find(|m| m.name == "bldg_601").unwrap();
    assert_eq!(w601.tint_rgb(), Some([0xc0, 0xa0, 0x80]));
    let r601 = all.iter().find(|m| m.name == "roof_bldg_601").unwrap();
    assert_eq!(r601.tint_rgb(), Some([0x40, 0x60, 0x80]));
    // Hipped roof on 4-vertex quad has 6 triangles (18 indices) across 4 distinct sloped normals
    assert!(r601.indices.len() >= 18);
    let mut normals: Vec<[i32; 3]> = r601
        .vertices
        .iter()
        .map(|v| {
            [
                (v.normal[0] * 100.0).round() as i32,
                (v.normal[1] * 100.0).round() as i32,
                (v.normal[2] * 100.0).round() as i32,
            ]
        })
        .collect();
    normals.sort();
    normals.dedup();
    assert!(normals.len() >= 4, "hipped roof must have 4 sloped normals, got {normals:?}");

    let r602 = all.iter().find(|m| m.name == "roof_bldg_602").unwrap();
    let flat_min_y = r602.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let flat_max_y = r602.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!((flat_max_y - flat_min_y).abs() < 0.05, "flat roof must have zero ridge");

    let r603 = all.iter().find(|m| m.name == "roof_bldg_603").unwrap();
    // 2 slopes (12 indices) + the ridge cap (12) + the soffit under the eave (one quad per wall,
    // 24) = 48. A gabled roof without its ridge or its soffit would be a hole from the street.
    assert!(
        r603.indices.len() >= 12 + 12,
        "a gabled roof needs its two slopes and the ridge cap, got {} indices",
        r603.indices.len()
    );
    let downward = r603.vertices.iter().filter(|v| v.normal[1] < -0.9).count();
    assert!(
        downward >= 8,
        "the eave overhang needs its soffit, got {downward} downward vertices"
    );
}

#[test]
fn church_gets_stone_masonry_and_bell_tower_while_narrow_house_is_not_castle() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (140.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 701,
            polygon: vec![
                Point2::new(10.0, 14.0),
                Point2::new(34.0, 14.0),
                Point2::new(34.0, 26.0),
                Point2::new(10.0, 26.0),
            ],
            height_m: 11.2,
            levels: None,
            kind: Some("church".into()),
            amenity_or_shop: Some("place_of_worship".into()),
            ..Default::default()
        },
        // Narrow three-storey townhouse (perim = 20 m, levels = 3, kind = "yes"): must NOT become a
        // castle, and keeps the pitched tile of the old town.
        BuildingInput {
            id: 702,
            polygon: vec![
                Point2::new(50.0, 14.0),
                Point2::new(55.0, 14.0),
                Point2::new(55.0, 19.0),
                Point2::new(50.0, 19.0),
            ],
            height_m: 9.6,
            levels: Some(3),
            kind: Some("yes".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    let church_wall = all.iter().find(|m| m.name == "bldg_701").unwrap();
    assert_eq!(church_wall.mesh_material, MeshMaterial::Stone);
    let church_roof = all.iter().find(|m| m.name == "roof_bldg_701").unwrap();
    assert_eq!(church_roof.mesh_material, MeshMaterial::Roof);
    let church_max_y = church_wall
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        church_max_y > 115.0,
        "elongated church must emit a bell tower rising above the 11.2m nave (terrain=100), got {church_max_y}"
    );

    let house_wall = all.iter().find(|m| m.name == "bldg_702").unwrap();
    assert!(
        matches!(
            house_wall.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "narrow old-town house must use a wall of the village palette, not guardrail/castle, got {:?}",
        house_wall.mesh_material
    );
    assert!(
        all.iter().any(|m| m.name == "roof_bldg_702" && m.mesh_material == MeshMaterial::Roof),
        "narrow old-town house must get a pitched terracotta roof"
    );

    let street_faces = terracorsa_road_solver::building_street_facades(
        &buildings[0],
        &roads,
        &|_x, _z| 100.0,
        30.0,
    );
    assert!(!street_faces.is_empty(), "church should expose its street-facing facade");
    assert!(
        street_faces[0].outward_normal.z < -0.9,
        "nearest face to road z=0 should face -Z, got {:?}",
        street_faces[0].outward_normal
    );
}

/// The brick red the tall avenue blocks wear.
const BRICK_TINT: [u8; 3] = [166, 82, 64];

fn block(id: u64, x0: f64, z0: f64, levels: u32, height_m: f32) -> BuildingInput {
    BuildingInput {
        id,
        polygon: vec![
            Point2::new(x0, z0),
            Point2::new(x0 + 30.0, z0),
            Point2::new(x0 + 30.0, z0 + 20.0),
            Point2::new(x0, z0 + 20.0),
        ],
        height_m,
        levels: Some(levels),
        kind: Some("apartments".into()),
        ..Default::default()
    }
}

#[test]
fn a_tall_block_on_a_wide_avenue_is_brick_and_flat_roofed() {
    let roads = vec![road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (200.0, 0.0)],
    )];
    let buildings = vec![block(801, 10.0, 9.0, 5, 16.0)];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);
    let wall = all.iter().find(|m| m.name == "bldg_801").unwrap();
    assert_eq!(
        wall.tint_rgb(),
        Some(BRICK_TINT),
        "a five-storey block on a wide avenue must wear brick, got {:?}",
        wall.mesh_material
    );
    let roof = all.iter().find(|m| m.name == "roof_bldg_801").unwrap();
    let min_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let max_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (max_y - min_y).abs() < 0.05,
        "the avenue blocks are flat roofed, got a {} m ridge",
        max_y - min_y
    );
}

#[test]
fn an_old_town_house_on_a_narrow_street_keeps_plaster_not_brick() {
    let mut narrow = road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    );
    narrow.width_m = Some(6.0);
    let buildings = vec![BuildingInput {
        id: 802,
        polygon: vec![
            Point2::new(10.0, 3.8),
            Point2::new(20.0, 3.8),
            Point2::new(20.0, 13.8),
            Point2::new(10.0, 13.8),
        ],
        height_m: 9.6,
        levels: Some(3),
        kind: Some("house".into()),
        ..Default::default()
    }];
    let scene = build_scene(&[narrow], &buildings);
    let all = meshes(&scene);
    let wall = all
        .iter()
        .find(|m| m.name == "bldg_802")
        .unwrap_or_else(|| panic!("names: {:?}", all.iter().map(|m| &m.name).collect::<Vec<_>>()));
    assert_ne!(
        wall.tint_rgb(),
        Some(BRICK_TINT),
        "an old-town house on a narrow street is stone or render, never brick"
    );
    let roof = all.iter().find(|m| m.name == "roof_bldg_802").unwrap();
    let min_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let max_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(max_y - min_y > 0.5, "the old-town house keeps its pitched roof");
}

#[test]
fn four_floors_are_roofed_flat_wherever_the_house_stands() {
    // A house of four floors is not a house that grew: it is a block, and a block is covered with a
    // deck and a parapet, whatever the region does with the roofs of its houses.
    let mut narrow = road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    );
    narrow.width_m = Some(6.0);
    let buildings = vec![BuildingInput {
        id: 803,
        polygon: vec![
            Point2::new(10.0, 3.8),
            Point2::new(18.0, 3.8),
            Point2::new(18.0, 11.8),
            Point2::new(10.0, 11.8),
        ],
        height_m: 12.8,
        levels: Some(4),
        kind: Some("house".into()),
        ..Default::default()
    }];
    let scene = build_scene(&[narrow], &buildings);
    let all = meshes(&scene);
    let roof = all
        .iter()
        .find(|m| m.name == "roof_bldg_803")
        .unwrap_or_else(|| panic!("names: {:?}", all.iter().map(|m| &m.name).collect::<Vec<_>>()));
    let min_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let max_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (max_y - min_y).abs() < 0.05,
        "a block of four floors is roofed flat, got a ridge of {} m",
        max_y - min_y
    );
    // The parapet is a mesh of its own, so that nothing lets its foot down to the ground.
    let wall = all.iter().find(|m| m.name == "bldg_803_upper").expect("parapet of the block");
    assert!(wall.vertices.iter().all(|v| v.pos[1] >= max_y - 0.05), "it starts on the deck");
    let wall_top = wall.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let parapet = wall_top - max_y;
    assert!(
        (0.3..=1.1).contains(&parapet),
        "the deck of a flat roof is closed by its parapet, and it rises {parapet} m"
    );
}

#[test]
fn a_five_floor_building_stands_about_sixteen_metres() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![BuildingInput {
        id: 820,
        polygon: vec![
            Point2::new(10.0, 9.0),
            Point2::new(30.0, 9.0),
            Point2::new(30.0, 24.0),
            Point2::new(10.0, 24.0),
        ],
        height_m: 0.0,
        levels: Some(5),
        kind: Some("apartments".into()),
        ..Default::default()
    }];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);
    // The roof deck is the top of the floors; the parapet that closes an azotea stands above it and
    // is not part of the 3.2 m a floor takes.
    let roof = all.iter().find(|m| m.name == "roof_bldg_820").unwrap();
    let top_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let deck_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    assert!(
        (top_y - deck_y).abs() < 0.05,
        "a block of flats is roofed flat, got a {} m ridge",
        top_y - deck_y
    );
    let height = top_y - 100.0;
    assert!(
        (15.4..=16.6).contains(&height),
        "five floors at 3.2 m are about 16 m above the ground, got {height}"
    );
}

#[test]
fn a_house_against_the_kerb_paves_the_strip_up_to_its_wall() {
    let mut narrow = road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    );
    narrow.width_m = Some(6.0);
    let buildings = vec![
        // Facade 0.8 m from the carriageway edge: the grass sliver must be paved.
        BuildingInput {
            id: 811,
            polygon: vec![
                Point2::new(10.0, 3.8),
                Point2::new(20.0, 3.8),
                Point2::new(20.0, 13.8),
                Point2::new(10.0, 13.8),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            ..Default::default()
        },
        // Eight metres back: its garden is not a sidewalk.
        BuildingInput {
            id: 812,
            polygon: vec![
                Point2::new(40.0, 11.0),
                Point2::new(50.0, 11.0),
                Point2::new(50.0, 21.0),
                Point2::new(40.0, 21.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&[narrow], &buildings);
    let all = meshes(&scene);
    let apron = all
        .iter()
        .find(|m| m.name.starts_with("1PAVEMENT_bldg_811_apron"))
        .expect("the house at the kerb needs a paved apron");
    assert_eq!(apron.mesh_material, MeshMaterial::Pavement);
    let min_z = apron.vertices.iter().map(|v| v.pos[2]).fold(f32::INFINITY, f32::min);
    let max_z = apron.vertices.iter().map(|v| v.pos[2]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        min_z >= 2.9 && max_z <= 3.85,
        "the apron runs from the kerb (2.9-3.0) to the wall (3.8), got {min_z}..{max_z}"
    );
    assert!(
        !all.iter()
            .any(|m| m.name.starts_with("1PAVEMENT_bldg_812_apron")),
        "a house set back eight metres keeps its garden"
    );
}

#[test]
fn a_low_industrial_hall_gets_cladding_and_no_house_windows() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (120.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 803,
            polygon: vec![
                Point2::new(10.0, 10.0),
                Point2::new(50.0, 10.0),
                Point2::new(50.0, 35.0),
                Point2::new(10.0, 35.0),
            ],
            height_m: 5.0,
            levels: Some(1),
            kind: Some("industrial".into()),
            ..Default::default()
        },
        // A big low `building=yes` is a nave too, even when the mapper did not say industrial.
        BuildingInput {
            id: 804,
            polygon: vec![
                Point2::new(70.0, 10.0),
                Point2::new(100.0, 10.0),
                Point2::new(100.0, 35.0),
                Point2::new(70.0, 35.0),
            ],
            height_m: 5.0,
            levels: Some(1),
            kind: Some("yes".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);
    for id in [803, 804] {
        let wall = all
            .iter()
            .find(|m| m.name == format!("bldg_{id}"))
            .unwrap_or_else(|| panic!("hall {id} needs a wall mesh"));
        assert_eq!(
            wall.mesh_material,
            MeshMaterial::IndustrialWall,
            "hall {id} must wear cladding"
        );
        let roof = all
            .iter()
            .find(|m| m.name == format!("roof_bldg_{id}"))
            .unwrap_or_else(|| panic!("hall {id} needs a roof mesh"));
        assert_eq!(
            roof.mesh_material,
            MeshMaterial::IndustrialRoof,
            "hall {id} must wear an industrial roof, not house tiles"
        );
        let house_parts: Vec<&str> = all
            .iter()
            .filter(|m| m.name.contains(&format!("bldg_{id}")))
            .filter(|m| {
                matches!(
                    m.mesh_material,
                    MeshMaterial::Facade
                        | MeshMaterial::FacadeOchre
                        | MeshMaterial::FacadeSalmon
                        | MeshMaterial::FacadeStone
                        | MeshMaterial::Door
                        | MeshMaterial::Roof
                        | MeshMaterial::Stone
                )
            })
            .map(|m| m.name.as_str())
            .collect();
        assert!(
            house_parts.is_empty(),
            "hall {id} must carry no house windows, door, plinth or tiles: {house_parts:?}"
        );
    }
}

#[test]
fn catastro_uses_style_agricultural_public_and_residential_buildings() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (160.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 901,
            polygon: vec![
                Point2::new(10.0, 12.0),
                Point2::new(26.0, 12.0),
                Point2::new(26.0, 22.0),
                Point2::new(10.0, 22.0),
            ],
            height_m: 5.0,
            levels: Some(1),
            kind: Some("2_agriculture".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 902,
            polygon: vec![
                Point2::new(40.0, 12.0),
                Point2::new(56.0, 12.0),
                Point2::new(56.0, 24.0),
                Point2::new(40.0, 24.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("4_3_publicServices".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 903,
            polygon: vec![
                Point2::new(70.0, 12.0),
                Point2::new(82.0, 12.0),
                Point2::new(82.0, 22.0),
                Point2::new(70.0, 22.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("1_residential".into()),
            ..Default::default()
        },
    ];
    let scene = build_scene(&roads, &buildings);
    let all = meshes(&scene);

    let agr_wall = all.iter().find(|m| m.name == "bldg_901").unwrap();
    assert!(
        matches!(agr_wall.mesh_material, MeshMaterial::Concrete | MeshMaterial::IndustrialWall),
        "agricultural hall must use block or cladding, got {:?}",
        agr_wall.mesh_material
    );
    let agr_roof = all.iter().find(|m| m.name == "roof_bldg_901").unwrap();
    assert_eq!(agr_roof.mesh_material, MeshMaterial::IndustrialRoof);
    assert!(
        !all.iter().any(|m| m.name.contains("bldg_901") && matches!(m.mesh_material, MeshMaterial::Facade | MeshMaterial::Door)),
        "agricultural hall must not emit house windows or door"
    );

    let pub_wall = all.iter().find(|m| m.name == "bldg_902").unwrap();
    assert_eq!(pub_wall.mesh_material, MeshMaterial::Stone, "public building must use stone");
    let pub_max_y = pub_wall.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        pub_max_y < 110.0,
        "public building must not add a church bell tower (terrain=100, height=6.4), got {pub_max_y}"
    );

    let res_wall = all.iter().find(|m| m.name == "bldg_903").unwrap();
    assert!(
        matches!(
            res_wall.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "1_residential must keep a village wall, got {:?}",
        res_wall.mesh_material
    );
}

#[test]
fn farmyard_wall_is_extruded_at_1_8m_and_cut_half_meter_clear_of_carriageway() {
    use terracorsa_road_solver::{
        ElevationSolver, ElevationSolverConfig, MeshGenerator, RoadGraph, StageWaypoint, TrackMode,
        WallInput,
    };

    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(-40.0, 0.0), (40.0, 0.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).unwrap();
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-30.0, 0.0)),
                StageWaypoint::Coord(Point2::new(30.0, 0.0)),
            ],
            split_count: 1,
        })
        .unwrap();
    let terrain = |_x: f64, _z: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .unwrap();

    // Farmyard rectangle straddling the road at z = 0 (road width = 7.0 m => half_width = 3.5 m).
    let walls = vec![WallInput {
        id: 55,
        points: vec![
            Point2::new(-12.0, -15.0),
            Point2::new(12.0, -15.0),
            Point2::new(12.0, 15.0),
            Point2::new(-12.0, 15.0),
            Point2::new(-12.0, -15.0),
        ],
        closed: true,
        height_m: 1.8,
        material: None,
        from_farmyard: true,
    }];

    let scene = MeshGenerator::new(MeshGenConfig::default())
        .with_walls(walls)
        .generate(&graph, &solved, &elevations, &terrain, &[]);
    let all = meshes(&scene);
    let wall_mesh = all
        .iter()
        .find(|m| m.name == "1WALL_tapia_55")
        .expect("corridor farmyard wall must be emitted with 1WALL_ collision prefix");
    assert!(wall_mesh.is_physics);
    assert_eq!(wall_mesh.mesh_material, MeshMaterial::Stone);

    let max_y = wall_mesh.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    // A plot wall is waist high whatever height the map gives it. The ground under this ring is
    // stitched to the road the wall crosses, so it is not quite the flat plane of the fixture.
    let max = 100.0 + terracorsa_road_solver::plot_wall::PLOT_WALL_MAX_M as f32;
    assert!(
        (100.8..=max).contains(&max_y),
        "wall top must stand waist high over the terrain (100.0), got {max_y}"
    );

    // Every wall vertex must stay outside half_width + 0.5 m clearance.
    let half_w = f64::from(graph.edges[0].width_m) * 0.5;
    for v in &wall_mesh.vertices {
        if v.pos[0].abs() < 15.0 {
            assert!(
                f64::from(v.pos[2].abs()) >= half_w + 0.48,
                "wall vertex encroached on carriageway clearance (half_w={half_w}) at z = {}",
                v.pos[2]
            );
        }
    }
}

/// A house of a village street, `w` by `d` metres, at `(x, z)`.
fn house(id: u64, x: f64, z: f64, w: f64, d: f64, levels: u32) -> BuildingInput {
    BuildingInput {
        id,
        polygon: vec![
            Point2::new(x, z),
            Point2::new(x + w, z),
            Point2::new(x + w, z + d),
            Point2::new(x, z + d),
        ],
        height_m: levels as f32 * 3.2,
        levels: Some(levels),
        kind: Some("residential".into()),
        ..Default::default()
    }
}

/// The roof mesh of `id` and the highest point of the walls of the house.
fn roof_of<'a>(scene: &'a GeneratedScene, id: u64) -> &'a MeshData {
    meshes(scene)
        .into_iter()
        .find(|m| m.name == format!("roof_bldg_{id}"))
        .expect("roof mesh")
}

fn wall_top(scene: &GeneratedScene, id: u64) -> f32 {
    meshes(scene)
        .into_iter()
        .filter(|m| m.name == format!("bldg_{id}"))
        .map(|m| m.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max))
        .fold(f32::NEG_INFINITY, f32::max)
}

#[test]
fn the_islands_roof_a_house_flat_with_a_parapet_and_the_north_roofs_it_steep() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (160.0, 0.0)],
    )];
    // Eight houses along the street: enough for the region to show its share of flat roofs.
    let buildings: Vec<BuildingInput> = (0..8)
        .map(|i| house(i as u64 + 1, 20.0 + i as f64 * 18.0, 14.0, 9.0, 8.0, 2))
        .collect();

    let islands = build_scene_at(&roads, &buildings, StreetAnnotations::default(), 28.44, -16.48);
    let north = build_scene_at(&roads, &buildings, StreetAnnotations::default(), 43.20, -6.40);

    // Flat roofs are drawn as a deck of concrete, never as tiles, and they end in a parapet.
    let mut flats = 0;
    for id in 1..=8_u64 {
        let roof = roof_of(&islands, id);
        let pitched = roof
            .vertices
            .iter()
            .any(|v| v.normal[1] > 0.05 && v.normal[1] < 0.99);
        if roof.mesh_material == MeshMaterial::Concrete && !pitched {
            flats += 1;
        }
    }
    assert!(
        flats >= 5,
        "the azotea is the roof of the islands: {flats} of 8 houses came out flat"
    );
    // The parapet of those roofs stands above the top of the wall, and never by a metre and a half.
    let id = (1..=8_u64)
        .find(|id| roof_of(&islands, *id).mesh_material == MeshMaterial::Concrete)
        .expect("a flat roof");
    let roof_y = roof_of(&islands, id)
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    // The parapet is a mesh of its own over the wall.
    let top = meshes(&islands)
        .into_iter()
        .filter(|m| m.name == format!("bldg_{id}_upper"))
        .flat_map(|m| m.vertices.iter().map(|v| v.pos[1]))
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (0.4..=1.05).contains(&(top - roof_y)),
        "a flat roof carries a parapet of 0.4-1 m: wall top {top}, roof {roof_y}"
    );

    // The Atlantic north roofs the same houses with tiles, and the ridge stands above the eave.
    let tiled = (1..=8_u64)
        .filter(|id| roof_of(&north, *id).mesh_material == MeshMaterial::Roof)
        .count();
    assert!(tiled >= 7, "the north roofs its houses with tiles, and {tiled} of 8 did");
    let ridge = roof_of(&north, 1)
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    let eave = roof_of(&north, 1)
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::INFINITY, f32::min);
    assert!(
        ridge - eave >= 1.8,
        "a steep roof of the north rises at least 1.8 m over its eave, got {}",
        ridge - eave
    );
}

#[test]
fn a_flat_roof_of_the_islands_carries_its_stair_hut_and_the_same_house_is_always_the_same() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (300.0, 0.0)],
    )];
    let buildings: Vec<BuildingInput> = (0..12)
        .map(|i| house(i as u64 + 1, 20.0 + i as f64 * 22.0, 14.0, 11.0, 10.0, 2))
        .collect();
    let first = build_scene_at(&roads, &buildings, StreetAnnotations::default(), 28.44, -16.48);
    let second = build_scene_at(&roads, &buildings, StreetAnnotations::default(), 28.44, -16.48);

    // The roof of a house of the islands is not one flat cap: on some of them the stair hut and the
    // tank stand on the deck, which is more triangles than the cap alone.
    let triangles = |scene: &GeneratedScene, id: u64| roof_of(scene, id).indices.len();
    let mut with_details = 0;
    let mut flats = 0;
    for id in 1..=12_u64 {
        if roof_of(&first, id).mesh_material != MeshMaterial::Concrete {
            continue;
        }
        flats += 1;
        // A bare cap of a convex house is two triangles: anything more is a hut or a tank.
        if triangles(&first, id) > 6 {
            with_details += 1;
        }
    }
    assert!(flats >= 8, "the islands roof {flats} of 12 houses flat");
    assert!(
        with_details >= 1,
        "some flat roof of the islands carries a stair hut or a tank"
    );
    // The answer is the same on every run, house by house.
    for id in 1..=12_u64 {
        assert_eq!(
            triangles(&first, id),
            triangles(&second, id),
            "the roof of house {id} must be the same on both runs"
        );
        assert_eq!(
            roof_of(&first, id).mesh_material,
            roof_of(&second, id).mesh_material
        );
    }
}
