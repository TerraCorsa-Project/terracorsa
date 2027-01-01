// SPDX-License-Identifier: AGPL-3.0-or-later

use std::collections::HashSet;

use terracorsa_road_solver::{
    solve_all, BuildingInput, CircuitSelection, ElevationSolver, ElevationSolverConfig,
    GridTerrain, HighwayKind, MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph,
    RoadInput, RoadStreetTags, RoadSurfaceType, RouteStrategy, SidewalkTag, SolvedModeKind,
    StageWaypoint, StreetAnnotations, SurfaceKind, TrackMode,
};

fn road(
    id: u64,
    kind: HighwayKind,
    surface: RoadSurfaceType,
    node_ids: Vec<u64>,
    pts: Vec<(f64, f64)>,
) -> RoadInput {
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
        points: pts.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    }
}

#[test]
fn test_rally_stage_a2b_routing_and_side_barriers() {
    // Build a stage with a fork/shortcut and two side roads branching off
    // Main route: 1 -> 2 -> 3 -> 4 (gravel/secondary), side branches at 2->10 and 3->11
    let roads = vec![
        road(
            1,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            vec![1, 2, 3, 4],
            vec![(0.0, 0.0), (150.0, 0.0), (300.0, 50.0), (500.0, 50.0)],
        ),
        // Side branch 1 at node 2
        road(
            2,
            HighwayKind::Unclassified,
            RoadSurfaceType::Dirt,
            vec![2, 10],
            vec![(150.0, 0.0), (150.0, 100.0)],
        ),
        // Side branch 2 at node 3
        road(
            3,
            HighwayKind::Track,
            RoadSurfaceType::Gravel,
            vec![3, 11],
            vec![(300.0, 50.0), (320.0, -80.0)],
        ),
        // Non-drivable footway at node 2 should NOT get a road-closed car barrier
        road(
            4,
            HighwayKind::Footway,
            RoadSurfaceType::Dirt,
            vec![2, 12],
            vec![(150.0, 0.0), (160.0, -40.0)],
        ),
    ];

    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 1.0)),
                StageWaypoint::Coord(Point2::new(498.0, 51.0)),
            ],
            split_count: 2,
        })
        .expect("rally solve");

    assert_eq!(solved.mode, SolvedModeKind::RallyStage);
    assert!(!solved.is_closed_loop);
    assert!(solved.total_length_m > 490.0);

    // Must have 2 drivable side road exits (way 2 and way 3), footway excluded
    assert_eq!(solved.side_road_exits.len(), 2);

    let gate_names: Vec<&str> = solved.timing_gates.iter().map(|g| g.name.as_str()).collect();
    assert_eq!(
        gate_names,
        vec!["AC_AB_START", "AC_TIME_0", "AC_TIME_1", "AC_AB_FINISH"]
    );
    assert!(solved.timing_gates[0].distance_m < solved.timing_gates[1].distance_m);
    assert!(solved.timing_gates[1].distance_m < solved.timing_gates[2].distance_m);
    assert!(solved.timing_gates[2].distance_m < solved.timing_gates[3].distance_m);
}

#[test]
fn test_street_circuit_area_cycle_and_way_sequence() {
    // 2x1 city block grid + a dead-end street + a raceway corner section
    // Nodes:
    //  1(0,0) -- 2(200,0) -- 3(400,0)
    //   |          |           |
    //  4(0,150)- 5(200,150)- 6(400,150)
    // Plus dead-end 3 -> 99(550,0)
    let mut r_top = road(
        10,
        HighwayKind::Raceway,
        RoadSurfaceType::Asphalt,
        vec![1, 2, 3],
        vec![(0.0, 0.0), (200.0, 0.0), (400.0, 0.0)],
    );
    r_top.width_m = Some(12.0);

    let roads = vec![
        r_top,
        road(11, HighwayKind::Raceway, RoadSurfaceType::Asphalt, vec![3, 6], vec![(400.0, 0.0), (400.0, 150.0)]),
        road(12, HighwayKind::Raceway, RoadSurfaceType::Asphalt, vec![6, 5, 4], vec![(400.0, 150.0), (200.0, 150.0), (0.0, 150.0)]),
        road(13, HighwayKind::Raceway, RoadSurfaceType::Asphalt, vec![4, 1], vec![(0.0, 150.0), (0.0, 0.0)]),
        // Inner shortcut bisecting the rectangle
        road(14, HighwayKind::Residential, RoadSurfaceType::Asphalt, vec![2, 5], vec![(200.0, 0.0), (200.0, 150.0)]),
        // Dead end spur
        road(15, HighwayKind::Residential, RoadSurfaceType::Asphalt, vec![3, 99], vec![(400.0, 0.0), (550.0, 0.0)]),
    ];

    let graph = RoadGraph::from_roads(&roads).expect("graph build");

    // Area mode should find the outer perimeter (~1100m), ignoring the dead-end and inner shortcut
    let solved = graph
        .solve_mode(&TrackMode::StreetCircuit {
            selection: CircuitSelection::Area {
                center: None,
                max_radius_m: None,
            },
            target_length_m: None,
        })
        .expect("area circuit");

    assert_eq!(solved.mode, SolvedModeKind::StreetCircuit);
    assert!(solved.is_closed_loop);
    assert!(
        (solved.total_length_m - 1100.0).abs() < 20.0,
        "Expected outer 1100m perimeter, got {}",
        solved.total_length_m
    );

    // Check 12 starts, 8 pits, 1 hotlap start, 3 timing gates
    let starts: HashSet<_> = solved
        .spawn_slots
        .iter()
        .filter(|s| s.name.starts_with("AC_START_"))
        .map(|s| s.name.as_str())
        .collect();
    let pits: HashSet<_> = solved
        .spawn_slots
        .iter()
        .filter(|s| s.name.starts_with("AC_PIT_"))
        .map(|s| s.name.as_str())
        .collect();
    assert_eq!(starts.len(), 12);
    assert_eq!(pits.len(), 8);
    assert!(solved
        .spawn_slots
        .iter()
        .any(|s| s.name == "AC_HOTLAP_START_0"));

    let gates: Vec<&str> = solved.timing_gates.iter().map(|g| g.name.as_str()).collect();
    assert_eq!(gates, vec!["AC_TIME_0", "AC_TIME_1", "AC_TIME_2"]);

    // Raceway corners should trigger red-white kerb zones
    assert!(
        !solved.kerb_zones.is_empty(),
        "Expected raceway high-curvature corners to generate kerb zones"
    );

    // Also test explicit WaySequence selection closing the inner left loop (1->2->5->4->1)
    let solved_seq = graph
        .solve_mode(&TrackMode::StreetCircuit {
            selection: CircuitSelection::WaySequence(vec![10, 14, 12, 13]),
            target_length_m: None,
        })
        .expect("way sequence circuit");
    assert!(solved_seq.is_closed_loop);
    assert!(solved_seq.total_length_m > 600.0);
}

#[test]
fn test_free_roam_keeps_all_roads_open() {
    let roads = vec![
        road(1, HighwayKind::Primary, RoadSurfaceType::Asphalt, vec![1, 2], vec![(0.0, 0.0), (200.0, 0.0)]),
        road(2, HighwayKind::Secondary, RoadSurfaceType::Asphalt, vec![2, 3], vec![(200.0, 0.0), (200.0, 150.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).unwrap();
    let solved = graph.solve_mode(&TrackMode::FreeRoam).unwrap();
    assert_eq!(solved.mode, SolvedModeKind::FreeRoam);
    assert!(solved.side_road_exits.is_empty());
    assert!(!solved.spawn_slots.is_empty());
}

#[test]
fn test_cg_elevation_smoothing_intersection_pinning_and_bridge_clearance() {
    // Lower road along X axis at z = 0 from x = -100 to x = +100
    // Bridge road along Z axis at x = 0 from z = -100 to z = +100 (bridge = true)
    // Plus a side junction at node 2 (x = 100, z = 0) shared by two roads
    let mut bridge_road = road(
        2,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![10, 11],
        vec![(0.0, -100.0), (0.0, 100.0)],
    );
    bridge_road.bridge = true;
    bridge_road.layer = 1;

    let roads = vec![
        road(
            1,
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            vec![1, 2],
            vec![(-100.0, 0.0), (100.0, 0.0)],
        ),
        bridge_road,
        // Junction road sharing node 2
        road(
            3,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            vec![2, 3],
            vec![(100.0, 0.0), (180.0, 60.0)],
        ),
    ];

    // Terrain with a noisy step bump along X to verify CG smoothing
    let terrain = |x: f64, _z: f64| -> f64 {
        if x > -10.0 && x < 10.0 {
            10.0
        } else {
            10.0 + (x * 0.02).sin() * 0.5
        }
    };

    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let solver = ElevationSolver::new(ElevationSolverConfig::default());
    let sol = solver.solve(&graph, &terrain).expect("CG elevation solve");

    // 1. Check intersection pinning at node 2: edge 0 end == edge 2 start == node_elevations[2]
    let node2_y = sol.node_elevations[&2];
    let edge0_end_y = sol.edge_points[0].last().unwrap().y;
    let edge2_start_y = sol.edge_points[2].first().unwrap().y;
    assert!((node2_y - edge0_end_y).abs() < 1e-10);
    assert!((node2_y - edge2_start_y).abs() < 1e-10);

    // 2. Check bridge clearance >= 4.8m
    assert_eq!(sol.crossings.len(), 1);
    let crossing = &sol.crossings[0];
    assert!(
        crossing.clearance_m >= 4.8,
        "Expected bridge clearance >= 4.8m, got {:.4}m",
        crossing.clearance_m
    );

    // 3. Check CG smoothness on bridge: no step jumps between adjacent vertices
    let bridge_pts = &sol.edge_points[1];
    for w in bridge_pts.windows(3) {
        let dy1 = w[1].y - w[0].y;
        let dy2 = w[2].y - w[1].y;
        assert!(
            (dy2 - dy1).abs() < 1.0,
            "Bridge vertical profile has sudden kink: dy1={dy1}, dy2={dy2}"
        );
    }
}

#[test]
fn test_cg_smoothing_eliminates_dem_step_discontinuity() {
    // Single straight road over a sudden 4m cliff step in DEM
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (200.0, 0.0)],
    )];
    let step_dem = |x: f64, _z: f64| -> f64 {
        if x < 100.0 { 0.0 } else { 4.0 }
    };

    let graph = RoadGraph::from_roads(&roads).unwrap();
    let sol = ElevationSolver::new(ElevationSolverConfig {
        smoothness_weight: 80.0,
        ..Default::default()
    })
    .solve(&graph, &step_dem)
    .unwrap();

    let pts = &sol.edge_points[0];
    let max_step_slope = pts
        .windows(2)
        .map(|w| (w[1].y - w[0].y).abs() / w[0].xz().dist(w[1].xz()))
        .fold(0.0_f64, f64::max);
    assert!(
        max_step_slope < 0.15,
        "CG smoothing should turn 4m DEM cliff into gentle grade, got max slope {max_step_slope}"
    );
}

#[test]
fn test_mesh_gen_banking_markings_terrain_stitching_buildings_ai_cameras() {
    // Curved mountain road (Rural Secondary) + urban flat residential branch + concave L-building
    let mut curved_pts = Vec::new();
    let mut curved_nids = Vec::new();
    for i in 0..=20 {
        let theta = (i as f64 / 20.0) * std::f64::consts::FRAC_PI_2;
        let r = 80.0;
        curved_pts.push((r * theta.sin(), r * (1.0 - theta.cos())));
        curved_nids.push(100 + i as u64);
    }

    let roads = vec![
        RoadInput {
            id: 1,
            name: Some("Mountain Pass".into()),
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: curved_nids,
            points: curved_pts.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
        },
        RoadInput {
            id: 2,
            name: Some("Village Street".into()),
            kind: HighwayKind::Residential,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(6.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![120, 121],
            points: vec![Point2::new(80.0, 80.0), Point2::new(80.0, 180.0)],
        },
    ];

    // Sloped hillside DEM that would poke through un-stitched roads, with a steep outer cliff drop on one curve section
    let terrain = |x: f64, z: f64| -> f64 {
        let base = 20.0 + x * 0.05 + z * 0.08 + (x * 0.1).sin() * 1.5;
        if x > 25.0 && x < 50.0 && z < 11.0 {
            base - 5.0 * ((11.0 - z) / 5.0).clamp(0.0, 1.0)
        } else {
            base
        }
    };

    // Concave L-shaped building near the village street
    let buildings = vec![BuildingInput {
        id: 500,
        polygon: vec![
            Point2::new(92.0, 100.0),
            Point2::new(112.0, 100.0),
            Point2::new(112.0, 110.0),
            Point2::new(102.0, 110.0),
            Point2::new(102.0, 120.0),
            Point2::new(92.0, 120.0),
        ],
        height_m: 9.0,
        levels: Some(3),
        kind: Some("residential".into()),
        ..Default::default()
    }];

    let (graph, solved, elevations, scene) = solve_all(
        &roads,
        &buildings,
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(100), StageWaypoint::NodeId(121)],
            split_count: 1,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m: 150.0,
            terrain_step_m: 5.0,
            ..Default::default()
        },
    )
    .expect("end-to-end solve");

    assert!(!scene.chunks.is_empty());

    // Collect all meshes across chunks
    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    // 1. Road mesh & banking check: rural curve has non-zero banking (outer edge higher than inner edge)
    let road_mesh = all_meshes
        .iter()
        .find(|m| m.surface_kind == SurfaceKind::Road && m.is_physics)
        .expect("road mesh present");
    assert!(!road_mesh.vertices.is_empty());
    let has_tilted_normal = road_mesh
        .vertices
        .iter()
        .any(|v| (v.normal[0].abs() > 0.02 || v.normal[2].abs() > 0.02) && v.normal[1] < 0.9999);
    assert!(has_tilted_normal, "Expected rural mountain curve banking (peralte)");

    // 2. Guardrails, the two arches of the stage, buildings and stitched grass terrain (markings
    //    and sidewalks follow the OSM profile rules and are covered by the dedicated tests).
    assert!(all_meshes.iter().any(|m| m.material == "galvanised"));
    // A point-to-point stage has one arch at the start and one at the finish: the split gate
    // (AC_TIME_0, halfway here) is a timing line, not a second start. Each arch is a lattice of
    // galvanised bars, a collider and a painted banner.
    for key in ["start", "finish"] {
        assert!(
            all_meshes
                .iter()
                .any(|m| m.name == format!("gantry_legs_{key}") && m.material == "gantry_truss"),
            "the {key} arch needs its latticed legs"
        );
        assert!(
            all_meshes
                .iter()
                .any(|m| m.name == format!("1WALL_gantry_{key}") && m.is_physics),
            "the {key} legs have to collide"
        );
        assert!(
            all_meshes
                .iter()
                .any(|m| m.name == format!("gantry_banner_{key}")
                    && m.material == format!("mat_gantry_{key}")),
            "the {key} arch needs its painted banner"
        );
    }
    // The banner hangs over the road and never reaches the carriageway: every vertex of it stands
    // at or above the clear height of the arch.
    let banner = all_meshes
        .iter()
        .find(|m| m.name == "gantry_banner_start")
        .expect("start banner");
    let lowest = banner
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .fold(f32::INFINITY, f32::min);
    let line_y = all_meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL_gantry_start"))
        .flat_map(|m| m.vertices.iter())
        .map(|v| v.pos[1])
        .fold(f32::INFINITY, f32::min);
    assert!(
        lowest - line_y >= 4.5,
        "the banner must clear the road by ~4.6 m, got {:.2} m",
        lowest - line_y
    );
    let arches: Vec<&str> = all_meshes
        .iter()
        .filter(|m| m.name.starts_with("gantry_"))
        .map(|m| m.name.as_str())
        .collect();
    assert!(
        !arches.iter().any(|name| name.contains("ac_time")),
        "no arch on the split: {arches:?}"
    );
    // The house wears one of the palette walls, tinted render or stone, never the window-grid
    // facade texture of the old boxes.
    assert!(
        all_meshes.iter().any(|m| m.name == "bldg_500"
            && matches!(
                m.mesh_material,
                MeshMaterial::Plaster
                    | MeshMaterial::Stone
                    | MeshMaterial::StoneRubble
                    | MeshMaterial::Brick
            )),
        "the house of the street must wear a village wall: {:?}",
        all_meshes
            .iter()
            .filter(|m| m.name.starts_with("bldg_500"))
            .map(|m| (m.name.as_str(), m.mesh_material))
            .collect::<Vec<_>>()
    );
    let roof = all_meshes.iter().find(|m| m.material == "roof").expect("roof mesh");
    // Concave 6-vertex L-polygon (three floors, a house and not a block): 6 pitched triangles over
    // the star centroid, the cap along the ridges and the soffit that closes the overhang under the
    // eave.
    assert!(
        roof.indices.len() >= 18,
        "the L-shaped roof keeps its 6 pitched triangles at least, got {}",
        roof.indices.len()
    );
    let roof_min_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let roof_max_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        roof_max_y - roof_min_y >= 1.2,
        "Expected pitched roof apex >= 1.2 m above eaves (each wing has its own), got {}",
        roof_max_y - roof_min_y
    );

    // 3. Terrain stitching check: no terrain tile vertex over the carriageway is above road_y.
    //    Los bordes (arcén de hierba, cuneta y taludes) son la propia carretera y arrancan en el
    //    borde del firme: en desmonte suben por encima de la rasante, que es justo su trabajo.
    let terrain_meshes: Vec<_> = all_meshes
        .iter()
        .filter(|m| m.name.starts_with("1GRASS_tile"))
        .collect();
    assert!(!terrain_meshes.is_empty());

    for tm in terrain_meshes {
        for v in &tm.vertices {
            let p = Point2::new(v.pos[0] as f64, v.pos[2] as f64);
            for edge in &graph.edges {
                if let Some(pts3) = elevations.edge_points.get(edge.idx) {
                    for w in pts3.windows(2) {
                        let ab = w[1].xz() - w[0].xz();
                        let len2 = ab.dot(ab);
                        if len2 < 1e-6 {
                            continue;
                        }
                        let t = ((p - w[0].xz()).dot(ab) / len2).clamp(0.0, 1.0);
                        let proj = w[0].xz().lerp(w[1].xz(), t);
                        if p.dist(proj) <= (edge.width_m as f64 * 0.5) {
                            let road_y = w[0].y + (w[1].y - w[0].y) * t;
                            // El firme está peraltado: la orilla de aguas arriba puede quedar
                            // hasta 24 cm por encima del eje (8 % por 3 m). El terreno se
                            // estampa bajo la superficie real de esa sección.
                            assert!(
                                (v.pos[1] as f64) <= road_y + 0.25,
                                "Terrain ({}) poked through road at ({}, {}): terrain_y={}, road_y={}",
                                tm.name,
                                v.pos[0],
                                v.pos[2],
                                v.pos[1],
                                road_y
                            );
                        }
                    }
                }
            }
        }
    }

    // 4. AI spline checks
    assert_eq!(scene.ai_fast_lane.len(), solved.centerline.len());
    for w in scene.ai_fast_lane.windows(2) {
        assert!(w[1].distance >= w[0].distance);
    }
    // The corner floor of the line is six metres per second (twenty-one an hour, the crawl a
    // hand-made stage leaves at its tightest hairpin) and the ceiling the fastest class asks for.
    assert!(
        scene
            .ai_fast_lane
            .iter()
            .all(|p| p.ideal_speed >= 6.0 && p.ideal_speed <= 65.0)
    );

    // 5. TV cameras cover [0.0, 1.0]
    assert!(!scene.tv_cameras.is_empty());
    assert!((scene.tv_cameras.first().unwrap().in_point - 0.0).abs() < 1e-6);
    assert!((scene.tv_cameras.last().unwrap().out_point - 1.0).abs() < 1e-6);

    // 6. GridTerrain helper sanity check
    let gt = GridTerrain::flat(42.0);
    assert_eq!(
        ElevationSolver::default()
            .solve(&graph, &gt)
            .unwrap()
            .node_elevations[&120]
            .round(),
        42.0
    );
}

#[test]
fn test_markings_solid_vs_dashed_and_retaining_wall_and_circuit_ai_pit() {
    // Straight section followed by a tight hairpin curve on an elevated circuit
    let roads = vec![
        RoadInput {
            id: 1,
            name: Some("Main Straight".into()),
            kind: HighwayKind::Raceway,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(10.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2],
            points: vec![Point2::new(0.0, 0.0), Point2::new(150.0, 0.0)],
        },
        RoadInput {
            id: 2,
            name: Some("Hairpin".into()),
            kind: HighwayKind::Raceway,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(10.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 3, 4],
            points: vec![
                Point2::new(150.0, 0.0),
                Point2::new(170.0, 20.0),
                Point2::new(150.0, 40.0),
            ],
        },
        RoadInput {
            id: 3,
            name: Some("Return".into()),
            kind: HighwayKind::Raceway,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(10.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![4, 1],
            points: vec![Point2::new(150.0, 40.0), Point2::new(0.0, 0.0)],
        },
    ];

    let terrain = |_x: f64, _z: f64| -> f64 { 0.0 };
    let (_, _, _, scene) = solve_all(
        &roads,
        &[],
        &terrain,
        &TrackMode::StreetCircuit {
            selection: CircuitSelection::Area {
                center: None,
                max_radius_m: None,
            },
            target_length_m: None,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("circuit solve_all");

    let markings = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .find(|m| m.material == "markings")
        .expect("markings mesh");

    // Every marking samples one of the paint bands along `v` and advances `u` with road metres.
    for v in &markings.vertices {
        let in_fresh = (0.005..=0.495).contains(&v.uv[1]);
        let in_worn = (0.505..=0.995).contains(&v.uv[1]);
        assert!(
            in_fresh || in_worn,
            "marking UV v={} falls outside the paint bands",
            v.uv[1]
        );
    }
    let min_u = markings
        .vertices
        .iter()
        .map(|v| v.uv[0])
        .fold(f32::INFINITY, f32::min);
    let max_u = markings
        .vertices
        .iter()
        .map(|v| v.uv[0])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_u - min_u > 1.0,
        "marking UV u must advance with metres along the road, got span {min_u}..{max_u}"
    );

    // StreetCircuit must also produce 1KERB meshes
    assert!(scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .any(|m| m.surface_kind == SurfaceKind::Kerb));
}

#[test]
fn test_layer_bridge_and_tunnel_under_ridge_and_auto_node_ids() {
    // Tunnel road passes straight through a 30m mountain ridge; layer=1 overpass crosses a lower road
    let roads = vec![
        RoadInput {
            id: 1,
            name: None,
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: true,
            layer: -1,
            node_ids: vec![], // auto-synthesized node IDs
            points: vec![Point2::new(-100.0, 0.0), Point2::new(100.0, 0.0)],
        },
        RoadInput {
            id: 2,
            name: None,
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 1, // higher layer without explicit bridge=true
            node_ids: vec![],
            points: vec![Point2::new(0.0, -80.0), Point2::new(0.0, 80.0)],
        },
    ];

    let ridge_terrain = |x: f64, _z: f64| -> f64 {
        if x.abs() < 30.0 {
            30.0
        } else {
            0.0
        }
    };

    let graph = RoadGraph::from_roads(&roads).expect("auto node ids");
    let sol = ElevationSolver::default()
        .solve(&graph, &ridge_terrain)
        .expect("solve");

    assert_eq!(sol.crossings.len(), 1);
    assert!(sol.crossings[0].clearance_m >= 4.8);

    // Tunnel midpoint should stay low underground instead of climbing to 30m ridge peak
    let mid_tunnel_y = sol
        .sample_edge_y_at_point(0, Point2::new(0.0, 0.0))
        .unwrap();
    assert!(
        mid_tunnel_y < 10.0,
        "Tunnel should stay smoothly low under ridge, got y={mid_tunnel_y}"
    );
}

#[test]
fn test_spatial_grid_mesh_gen_dense_town_scale_and_stitching() {
    // Simulate a dense town grid (260 roads, ~3,000 segments, 700 buildings) over 2km x 2km.
    let mut roads = Vec::new();
    let mut next_id = 1u64;
    for r in 0..130 {
        let z = -1000.0 + (r as f64) * 15.5;
        let pts: Vec<(f64, f64)> = (0..=12).map(|k| (-1000.0 + k as f64 * 165.0, z)).collect();
        let nids: Vec<u64> = (0..=12).map(|k| 1000 + r * 100 + k).collect();
        roads.push(road(next_id, HighwayKind::Residential, RoadSurfaceType::Asphalt, nids, pts));
        next_id += 1;
    }
    for c in 0..130 {
        let x = -1000.0 + (c as f64) * 15.5;
        let pts: Vec<(f64, f64)> = (0..=12).map(|k| (x, -1000.0 + k as f64 * 165.0)).collect();
        let nids: Vec<u64> = (0..=12).map(|k| 500_000 + c * 100 + k).collect();
        roads.push(road(next_id, HighwayKind::Residential, RoadSurfaceType::Asphalt, nids, pts));
        next_id += 1;
    }

    let mut buildings = Vec::with_capacity(700);
    for i in 0..700 {
        let bx = -950.0 + ((i % 28) as f64) * 68.0;
        let bz = -950.0 + ((i / 28) as f64) * 76.0;
        buildings.push(BuildingInput {
            id: i as u64 + 1,
            polygon: vec![
                Point2::new(bx, bz),
                Point2::new(bx + 12.0, bz),
                Point2::new(bx + 12.0, bz + 10.0),
                Point2::new(bx, bz + 10.0),
            ],
            height_m: 9.0,
            levels: Some(3),
            kind: Some("residential".into()),
            ..Default::default()
        });
    }

    let terrain = |x: f64, z: f64| -> f64 { 50.0 + (x * 0.005).sin() * 4.0 + z * 0.003 };
    let (_, _, _, scene) = solve_all(
        &roads,
        &buildings,
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m: 200.0,
            terrain_step_m: 15.0,
            ..Default::default()
        },
    )
    .expect("dense town solve_all");

    // Sin reloj: el índice espacial se comprueba por lo que produce. 2 km de ciudad más el
    // margen del terreno en celdas de 200 m son 13x13 como mucho; si el índice falla, cada
    // edificio o cada tramo de calle abre su propia celda y la cuenta se dispara.
    assert!(!scene.chunks.is_empty());
    assert!(
        scene.chunks.len() <= 13 * 13,
        "the spatial index opened {} chunks for a 2 km town at 200 m cells",
        scene.chunks.len()
    );
    assert!(
        scene.chunks.iter().all(|chunk| !chunk.meshes.is_empty()),
        "every chunk must carry the meshes that fall in it"
    );

    let building_meshes = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.material == "roof")
        .count();
    assert_eq!(building_meshes, 700);

    // Una loseta de terreno por celda, o sus cuatro cuartos cuando la carretera pasa cerca y la
    // foto se pide troceada: ni celdas vacías ni subdivisión de más.
    let terrain_meshes: Vec<&terracorsa_road_solver::MeshData> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1GRASS_tile_"))
        .collect();
    let mut tile_cells: std::collections::BTreeMap<(i32, i32), usize> = Default::default();
    for mesh in &terrain_meshes {
        let rest = mesh.name.strip_prefix("1GRASS_tile_").expect("tile prefix");
        let mut parts = rest.split('_');
        let cx: i32 = parts.next().expect("cx").parse().expect("cx");
        let cz: i32 = parts.next().expect("cz").parse().expect("cz");
        *tile_cells.entry((cx, cz)).or_default() += 1;
    }
    assert_eq!(
        tile_cells.len(),
        scene.chunks.len(),
        "one stitched terrain tile per chunk"
    );
    assert!(
        tile_cells
            .values()
            .all(|pieces| *pieces == 1 || *pieces == 4),
        "una loseta va entera o partida en sus cuatro cuartos"
    );
    let terrain_vertices: usize = terrain_meshes.iter().map(|m| m.vertices.len()).sum();
    // La rejilla base es 15x15 por celda. El borde de la vía afina por encima (hasta duplicar en
    // un pueblo denso) para seguir la sección del talud; el tope queda en 4x para que siga
    // cazando una subdivisión desbocada.
    assert!(
        terrain_vertices <= 169 * 15 * 15 * 4,
        "the stitched grid exploded to {terrain_vertices} vertices"
    );
}

#[test]
fn test_catmull_rom_curve_smoothing_and_banking_clamp() {
    // 1. Long straight avenue (>40m) followed by a curved mountain bend:
    //    Straight chords must NOT bow laterally across blocks, while curves subdivide smoothly (~4m).
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2, 3, 4, 5],
        vec![
            (0.0, 0.0),
            (60.0, 0.0), // 60m dead-straight chord
            (85.0, 8.0),
            (102.0, 26.0),
            (110.0, 52.0),
        ],
    )];

    let terrain = |_: f64, _: f64| 100.0;
    let (_, solved, _, scene) = solve_all(
        &roads,
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(5)],
            split_count: 1,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve curved + straight road");

    // Verify straight section samples along [0, 50] stay on z == 0.0 without Catmull-Rom bowing
    let straight_samples: Vec<_> = solved
        .centerline
        .iter()
        .filter(|p| p.pos.x <= 50.0)
        .collect();
    assert!(straight_samples.len() >= 2);
    for p in &straight_samples {
        assert!(
            p.pos.z.abs() < 1e-4,
            "Straight avenue bowed laterally at x={}: z={}",
            p.pos.x,
            p.pos.z
        );
    }

    // Verify curved section was subdivided at roughly ~4m step (more points than raw vertices)
    let curve_samples: Vec<_> = solved
        .centerline
        .iter()
        .filter(|p| p.pos.x > 60.0)
        .collect();
    assert!(
        curve_samples.len() >= 10,
        "Expected Catmull-Rom curve subdivision (~4m step), got {} samples",
        curve_samples.len()
    );

    // Verify banking tilt exists on the curve and stays within the Norma 3.1-IC table (8 % max)
    let road_mesh = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .find(|m| m.surface_kind == SurfaceKind::Road && m.is_physics)
        .expect("road mesh");
    let max_peralte_rad = (0.08_f64).atan() + 1e-3;
    let mut max_bank_seen = 0.0f64;
    for v in &road_mesh.vertices {
        let horiz = ((v.normal[0] as f64).powi(2) + (v.normal[2] as f64).powi(2)).sqrt();
        let angle = horiz.atan2(v.normal[1] as f64);
        if angle > max_bank_seen {
            max_bank_seen = angle;
        }
        assert!(
            angle <= max_peralte_rad,
            "Banking angle {angle} rad exceeded the 8 % peralte of the norm"
        );
    }
    assert!(
        max_bank_seen > 0.04,
        "Expected positive physical banking on curved mountain road, got {max_bank_seen}"
    );
}

#[test]
fn test_shoulders_embankments_guardrails_and_bridge_piers() {
    // Bridge spanning a 60m-wide gorge (drop > 5m) connected to a sharp mountain curve
    let mut bridge_road = road(
        10,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![10, 11],
        vec![(0.0, 0.0), (60.0, 0.0)],
    );
    bridge_road.bridge = true;
    bridge_road.layer = 1;

    let curve_approach = road(
        11,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![11, 12, 13],
        vec![(60.0, 0.0), (80.0, 15.0), (85.0, 40.0)],
    );

    // Terrain drops deep in the gorge [10..50] so road_y - terrain_y > 2.2m
    let terrain = |x: f64, _z: f64| -> f64 {
        if x > 5.0 && x < 55.0 {
            92.0
        } else {
            100.0
        }
    };

    let (_, _, _, scene) = solve_all(
        &[bridge_road, curve_approach],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(10), StageWaypoint::NodeId(13)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("bridge + curve solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    assert!(
        all_meshes
            .iter()
            .any(|m| m.material == "gravel_shoulder" && m.surface_kind == SurfaceKind::Gravel && m.is_physics),
        "Expected 1.1m gravel shoulders (1GRAVEL_shoulder_*)"
    );
    assert!(
        all_meshes
            .iter()
            .all(|m| m.material != "grass_embankment"
                && !m.name.starts_with("embankment_")
                && !m.name.starts_with("1WALL_retaining_")),
        "Non-bridge roads must not emit hillside embankment skirts or retaining-wall curtains"
    );
    assert!(
        all_meshes
            .iter()
            .any(|m| m.name.starts_with("1WALL_bridge_deck_") && m.material == "wall_concrete"),
        "Expected concrete bridge under-deck fascia"
    );
    let piers = all_meshes
        .iter()
        .find(|m| m.name.starts_with("1WALL_bridge_piers_") && m.material == "wall_concrete" && m.is_physics)
        .expect("Expected bridge piers (1WALL_bridge_piers_*)");
    // Each 0.9x0.9m pier uses 8 vertices and 24 indices; a 60m span at 18m spacing emits multiple piers
    assert!(
        piers.vertices.len() >= 16,
        "Expected multiple bridge piers along 60m gorge span, got {} vertices",
        piers.vertices.len()
    );
    let pier_min_y = piers.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    assert!(
        pier_min_y <= 92.0,
        "Bridge piers should extend down to gorge floor (~91.5m), min_y={pier_min_y}"
    );

    // En el tablero la protección es un pretil de hormigón, no una barandilla metálica.
    assert!(
        all_meshes
            .iter()
            .any(|m| m.name.starts_with("1WALL_bridge_parapet_") && m.is_physics),
        "Expected bridge parapet"
    );
    assert!(
        all_meshes
            .iter()
            .any(|m| m.name.starts_with("1WALL_bridge_abutment") && m.is_physics),
        "Expected bridge abutments"
    );
}

#[test]
fn test_pitched_terracotta_roofs_vs_tall_parapet_roofs() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (80.0, 0.0)],
    )];
    let buildings = vec![
        // Low-rise residential (levels=3 <= 5, id=11 no awning) -> pitched hipped Spanish terracotta roof
        BuildingInput {
            id: 11,
            polygon: vec![
                Point2::new(10.0, 12.0),
                Point2::new(26.0, 12.0),
                Point2::new(26.0, 22.0),
                Point2::new(10.0, 22.0),
            ],
            height_m: 9.0,
            levels: Some(3),
            kind: Some("residential".into()),
            ..Default::default()
        },
        // Tall building (eight floors, a block) -> flat roof + its perimeter parapet wall
        BuildingInput {
            id: 2,
            polygon: vec![
                Point2::new(40.0, 12.0),
                Point2::new(54.0, 12.0),
                Point2::new(54.0, 24.0),
                Point2::new(40.0, 24.0),
            ],
            height_m: 24.0,
            levels: Some(8),
            kind: Some("commercial".into()),
            ..Default::default()
        },
    ];
    let terrain = |_: f64, _: f64| 50.0;

    let (_, _, _, scene) = solve_all(
        &roads,
        &buildings,
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("buildings solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    // Low-rise pitched roof (id=11): ridge apex +1.5..+2.4m above 50+9=59m, 6 hipped triangles (18 indices), eaves overhang 0.25m
    let low_roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_11" && m.material == "roof")
        .expect("low-rise pitched roof");
    // 6 hipped triangles of the two slopes and their hips, the cap along the ridge and the soffit
    // under the overhang: the eave is a real overhang, not a hole from the street.
    assert!(
        low_roof.indices.len() >= 18,
        "a 4-vertex rect produces 6 hipped triangles plus the ridge cap and the soffit, got {}",
        low_roof.indices.len()
    );
    let low_down = low_roof.vertices.iter().filter(|v| v.normal[1] < -0.9).count();
    assert!(low_down >= 8, "the eave needs its soffit, got {low_down} downward vertices");
    let low_min_y = low_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let low_max_y = low_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let low_min_x = low_roof.vertices.iter().map(|v| v.pos[0]).fold(f32::INFINITY, f32::min);
    assert!((low_min_y - 59.0).abs() < 0.05);
    assert!(
        (60.5..=61.5).contains(&low_max_y),
        "Expected pitched ridge apex between +1.5m and +2.4m above eave (59m), got {low_max_y}"
    );
    assert!(
        low_min_x < 9.85,
        "Expected pitched eaves overhang extending outside x=10.0, got min_x={low_min_x}"
    );

    // Tall building (id=2): flat roof at 50+24=74 m under its deck, closed by a perimeter parapet
    // of the height the place builds.
    let tall_roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_2")
        .expect("tall flat roof");
    let tall_roof_max_y = tall_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!((tall_roof_max_y - 74.0).abs() < 0.05);

    let tall_facade = all_meshes
        .iter()
        .find(|m| m.name == "bldg_2_upper")
        .expect("parapet of the tall block");
    let tall_facade_max_y = tall_facade.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let parapet = tall_facade_max_y - 74.0;
    assert!(
        (0.4..=1.0).contains(&parapet),
        "the flat roof of the block is closed by a parapet of 0.4 to 1 m, and it rises {parapet}"
    );
}

#[test]
fn test_terrain_uv_normalized_bbox_north_up() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(-50.0, 0.0), (50.0, 0.0)],
    )];
    let terrain = |_: f64, _: f64| 10.0;
    let bounds = [-300.0, -300.0, 300.0, 300.0];
    let cell_size_m = 250.0;

    let (_, _, _, scene) = solve_all(
        &roads,
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m,
            terrain_step_m: 20.0,
            terrain_uv_bounds: Some(bounds),
            ..Default::default()
        },
    )
    .expect("terrain UV solve");

    // La caja global ya no manda: cada loseta lleva su propia ortofoto y su UV va de 0 a 1
    // dentro de la baldosa, aunque la configuración traiga una caja común.
    let terrain_meshes: Vec<_> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1GRASS_tile_"))
        .collect();
    assert!(!terrain_meshes.is_empty(), "terrain mesh");

    for terrain_mesh in terrain_meshes {
        let rest = terrain_mesh
            .name
            .strip_prefix("1GRASS_tile_")
            .expect("tile prefix");
        let (cell_text, slot) = match rest.find("_s") {
            Some(at) => {
                let slot = &rest[at + 2..];
                let (sub_x, sub_y) = slot.split_once('_').expect("slot");
                (rest[..at].to_string(), Some((sub_x, sub_y)))
            }
            None => (rest.to_string(), None),
        };
        let mut parts = cell_text.split('_');
        let cx: f64 = parts.next().expect("cx").parse().expect("cx");
        let cz: f64 = parts.next().expect("cz").parse().expect("cz");
        let split = if slot.is_some() { 2.0 } else { 1.0 };
        let (sub_x, sub_y) = match slot {
            Some((sub_x, sub_y)) => (
                sub_x.parse::<f64>().expect("sub_x"),
                sub_y.parse::<f64>().expect("sub_y"),
            ),
            None => (0.0, 0.0),
        };
        let slot_m = cell_size_m / split;
        let x0 = cx * cell_size_m + sub_x * slot_m;
        let z0 = cz * cell_size_m + sub_y * slot_m;
        for v in &terrain_mesh.vertices {
            let x = v.pos[0] as f64;
            let z = v.pos[2] as f64;
            let expected_u = ((x - x0) / slot_m) as f32;
            let expected_v = ((z - z0) / slot_m) as f32;
            assert!(
                (v.uv[0] - expected_u).abs() < 1e-4 && (v.uv[1] - expected_v).abs() < 1e-4,
                "UV mismatch at ({x},{z}) in {}: got {:?}, expected ({expected_u},{expected_v})",
                terrain_mesh.name,
                v.uv
            );
        }

        // La primera fila de la ortofoto de la loseta es el norte: v = 0 en el norte y v = 1 en
        // el sur, la misma convención que el `.kn5` y el visor (`flipY = false`).
        let north_v = terrain_mesh
            .vertices
            .iter()
            .min_by(|a, b| a.pos[2].total_cmp(&b.pos[2]))
            .unwrap()
            .uv[1];
        let south_v = terrain_mesh
            .vertices
            .iter()
            .max_by(|a, b| a.pos[2].total_cmp(&b.pos[2]))
            .unwrap()
            .uv[1];
        let west_u = terrain_mesh
            .vertices
            .iter()
            .min_by(|a, b| a.pos[0].total_cmp(&b.pos[0]))
            .unwrap()
            .uv[0];
        let east_u = terrain_mesh
            .vertices
            .iter()
            .max_by(|a, b| a.pos[0].total_cmp(&b.pos[0]))
            .unwrap()
            .uv[0];
        assert!(
            north_v < south_v,
            "North-up UV requires v(North) < v(South): {north_v} vs {south_v}"
        );
        assert!(
            east_u > west_u,
            "East-right UV requires u(East) > u(West): {east_u} vs {west_u}"
        );
    }
}

#[test]
fn test_elevation_solver_bridge_keeps_lower_road_on_dem_and_smooth_tjunction() {
    // Bridge crossing a flat surface road at DEM=100m, plus a T-junction at node 2
    let mut bridge = road(
        2,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![10, 11],
        vec![(0.0, -80.0), (0.0, 80.0)],
    );
    bridge.bridge = true;
    bridge.layer = 1;

    let roads = vec![
        road(
            1,
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            vec![1, 2],
            vec![(-80.0, 0.0), (80.0, 0.0)],
        ),
        bridge,
        road(
            3,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            vec![2, 3],
            vec![(80.0, 0.0), (150.0, 45.0)],
        ),
    ];

    let terrain = |_: f64, _: f64| 100.0;
    let graph = RoadGraph::from_roads(&roads).unwrap();
    let sol = ElevationSolver::default().solve(&graph, &terrain).unwrap();

    assert_eq!(sol.crossings.len(), 1);
    let c = &sol.crossings[0];
    assert!(c.clearance_m >= 4.8);
    // Lower road MUST stay anchored near DEM (100m), NEVER pushed underground!
    assert!(
        (c.lower_y - 100.0).abs() <= 0.6,
        "Lower road should stay anchored near DEM 100m, got lower_y={}",
        c.lower_y
    );
    assert!(
        c.upper_y >= 104.2,
        "Upper bridge should lift above DEM + clearance, got upper_y={}",
        c.upper_y
    );
}

#[test]
fn test_terrain_uvs_stay_normalised_and_tunnel_carved() {
    let mut underpass = road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(-80.0, 0.0), (80.0, 0.0)],
    );
    underpass.tunnel = true;
    underpass.layer = -1;

    // Hill rises +12m above road in the middle at x=0
    let terrain = |x: f64, _z: f64| 100.0 + (-x * x / 400.0).exp() * 12.0;
    let bounds = [-100.0, -100.0, 100.0, 100.0];

    let (graph, _, elevations, scene) = solve_all(
        &[underpass],
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m: 150.0,
            terrain_step_m: 10.0,
            terrain_uv_bounds: Some(bounds),
            ..Default::default()
        },
    )
    .expect("clipped terrain + tunnel solve");

    // Las caras casi verticales del terreno (`1GRASS_slope_tile`) llevan UV en metros del mundo
    // para que la foto no se estire; el resto del terreno lleva la ortofoto normalizada.
    let terrain_meshes: Vec<_> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| {
            m.surface_kind == SurfaceKind::Grass
                && !m.name.starts_with("embankment_")
                && !m.name.contains("slope_tile")
        })
        .collect();
    assert!(!terrain_meshes.is_empty());

    // La caja de UV solo normaliza la ortofoto: el terreno cubre todo el recorrido aunque la
    // foto se acabe antes, y las UV se recortan a [0, 1] fuera de la foto.
    for tm in &terrain_meshes {
        for v in &tm.vertices {
            assert!(
                (0.0..=1.0).contains(&v.uv[0]) && (0.0..=1.0).contains(&v.uv[1]),
                "Terrain UV {:?} outside [0, 1]",
                v.uv
            );
        }
    }

    // Verify underpass road carved an open corridor through the terrain hill (no terrain ceiling)
    let pts3 = &elevations.edge_points[graph.edges[0].idx];
    let center_road_y = pts3.iter().find(|p| p.x.abs() < 12.0).unwrap().y;
    for tm in &terrain_meshes {
        for v in &tm.vertices {
            if v.pos[0].abs() < 8.0 && v.pos[2].abs() < 4.0 {
                assert!(
                    (v.pos[1] as f64) <= center_road_y + 0.01,
                    "Underpass terrain vertex ({},{}) formed ceiling: terrain_y={} > road_y={}",
                    v.pos[0],
                    v.pos[2],
                    v.pos[1],
                    center_road_y
                );
            }
        }
    }
}

#[test]
fn test_hillside_building_proportions_v_h_and_shop_awnings() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (60.0, 0.0)],
    )];
    // Steep hillside: x=10 -> terrain 102m, x=24 -> terrain 114m
    let terrain = |x: f64, _z: f64| 100.0 + (x - 8.0).max(0.0) * 0.8;
    // A two-storey house on a steep hillside: its wall repeats at world scale and its eave hangs
    // over the street with a soffit under it.
    let buildings = vec![BuildingInput {
        id: 1,
        polygon: vec![
            Point2::new(10.0, 8.0),
            Point2::new(24.0, 8.0),
            Point2::new(24.0, 18.0),
            Point2::new(10.0, 18.0),
        ],
        height_m: 6.2,
        levels: Some(2),
        kind: Some("residential".into()),
        ..Default::default()
    }];

    let (_, _, _, scene) = solve_all(
        &roads,
        &buildings,
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("hillside building solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let walls = all_meshes
        .iter()
        .find(|m| m.name == "bldg_1")
        .expect("walls");
    let max_v = walls.vertices.iter().map(|v| v.uv[1]).fold(0.0_f32, f32::max);
    // The wall repeats in world metres over the tile of its material, and the hillside foundation
    // never stretches the render. The ground of the footprint goes from 101.6 to 112.8 m: the house
    // is seated at 104.96 m and its eave is raised over the hill, 0.8 m above the highest ground.
    let tile = match walls.mesh_material {
        MeshMaterial::Stone | MeshMaterial::StoneRubble | MeshMaterial::Brick => 2.4_f32,
        other => other.uv_tile_m(),
    };
    let expected = (112.8 + 0.8 - 104.96) / tile;
    assert!(
        (max_v - expected).abs() < 0.01,
        "Expected v_h = {expected} tiles on a {tile} m tile, got {max_v}"
    );

    // The eave hangs over the hillside street with its soffit closed: a roof that ends in mid-air
    // would show the sky from the road below.
    let roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_1")
        .expect("pitched roof");
    let eave_y = roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let soffit = roof
        .vertices
        .iter()
        .filter(|v| v.normal[1] < -0.9 && (v.pos[1] - eave_y).abs() < 0.05)
        .count();
    assert!(
        soffit >= 8,
        "the overhang needs its soffit at the eave, got {soffit} downward vertices"
    );
    // The roof reaches past the footprint on every side: a village eave hangs 0.3-0.5 m.
    let roof_min_x = roof.vertices.iter().map(|v| v.pos[0]).fold(f32::INFINITY, f32::min);
    assert!(
        roof_min_x < 10.0 - 0.3,
        "the eave must hang at least 0.3 m over the street, got {roof_min_x}"
    );
}

#[test]
fn test_sharp_90_deg_corner_bezier_fillet_and_no_bowtie_folds() {
    let sharp_road = road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![10, 11, 12],
        vec![(0.0, 0.0), (60.0, 0.0), (60.0, 60.0)],
    );
    let mut wide_sharp = sharp_road;
    wide_sharp.width_m = Some(10.0);

    let flat = |_: f64, _: f64| 50.0;

    // Verify both RallyStage centerline filleting and FreeRoam edge ribbon generation
    for mode in [
        TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(10), StageWaypoint::NodeId(12)],
            split_count: 0,
        },
        TrackMode::FreeRoam,
    ] {
        let (_, solved, _, scene) = solve_all(
            std::slice::from_ref(&wide_sharp),
            &[],
            &flat,
            &mode,
            ElevationSolverConfig::default(),
            MeshGenConfig::default(),
        )
        .expect("sharp 90-deg solve");

        if matches!(mode, TrackMode::RallyStage { .. }) {
            // Corner cutting Quadratic Bezier rounds the (60, 0) apex smoothly inside [48..60]
            let apex_dist = solved
                .centerline
                .iter()
                .map(|p| p.pos.dist(Point2::new(60.0, 0.0)))
                .fold(f64::INFINITY, f64::min);
            assert!(
                apex_dist > 1.5,
                "Expected Quadratic Bezier corner fillet to round the 90-deg corner away from (60,0), min_dist={apex_dist}"
            );
        }

        let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
        let road_meshes: Vec<_> = all_meshes
            .iter()
            .filter(|m| m.name.starts_with("1ROAD_") && !m.name.starts_with("1ROAD_junction_"))
            .collect();
        assert!(!road_meshes.is_empty());

        for rm in road_meshes {
            assert!(!rm.indices.is_empty());
            for &[i0, i1, i2] in rm.indices.as_chunks::<3>().0 {
                let a = rm.vertices[i0 as usize].pos;
                let b = rm.vertices[i1 as usize].pos;
                let c = rm.vertices[i2 as usize].pos;
                // push_quad(al, ar, br, bl) with perp=( -z, x ) produces cross2d <= 0 for every valid quad;
                // a self-intersecting bowtie >< fold flips sign to cross2d > 0.
                let cross2d =
                    (b[0] - a[0]) as f64 * (c[2] - a[2]) as f64 - (b[2] - a[2]) as f64 * (c[0] - a[0]) as f64;
                assert!(
                    cross2d <= 1e-3,
                    "Inverted / bowtie triangle detected in {} with signed area2={cross2d}",
                    rm.name
                );
            }
        }
    }
}

#[test]
fn test_junction_cleanups_disc_markings_shoulders_guardrails_and_no_hillside_curtains() {
    let mut ew_a = road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 50.0), (60.0, 50.0)],
    );
    ew_a.width_m = Some(8.0);
    let mut ew_b = road(
        2,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![2, 3],
        vec![(60.0, 50.0), (140.0, 50.0)],
    );
    ew_b.width_m = Some(8.0);
    let mut ns_a = road(
        3,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![4, 2],
        vec![(60.0, 0.0), (60.0, 50.0)],
    );
    ns_a.width_m = Some(7.0);
    let mut ns_b = road(
        4,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![2, 5],
        vec![(60.0, 50.0), (60.0, 120.0)],
    );
    ns_b.width_m = Some(7.0);

    // Flat plateau around the junction [x<=100], dropping >4m off a steep side slope for x in [105..130]
    let terrain = |x: f64, z: f64| -> f64 {
        if x > 105.0 && x < 130.0 && z < 49.0 {
            10.0
        } else {
            15.0
        }
    };

    let (_, _, _, scene) = solve_all(
        &[ew_a, ew_b, ns_a, ns_b],
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("4-way junction solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let junc = Point2::new(60.0, 50.0);

    // 1. Junction asphalt disc at (60, 50)
    let disc = all_meshes
        .iter()
        .find(|m| m.name == "1ROAD_junction_2" && m.material == "asphalt" && m.is_physics)
        .expect("Expected 1ROAD_junction_2 asphalt disc");
    // 4 anillos concéntricos de 12 lados: el primero son 12 triángulos y cada anillo
    // siguiente, 24 más (12 cuadriláteros).
    assert_eq!(
        disc.indices.len(),
        (12 + 3 * 12 * 2) * 3,
        "Expected 4-ring 12-sided junction disc"
    );
    for &[i0, i1, i2] in disc.indices.as_chunks::<3>().0 {
        let a = disc.vertices[i0 as usize].pos;
        let b = disc.vertices[i1 as usize].pos;
        let c = disc.vertices[i2 as usize].pos;
        let cross2d =
            (b[0] - a[0]) as f64 * (c[2] - a[2]) as f64 - (b[2] - a[2]) as f64 * (c[0] - a[0]) as f64;
        assert!(
            cross2d <= 1e-3,
            "Expected upward +Y winding (cross2d <= 0) matching road_mesh on {}, got {cross2d}",
            disc.name
        );
    }

    // 2. Zero hillside embankment/retaining curtains anywhere
    assert!(
        all_meshes.iter().all(|m| {
            !m.name.starts_with("embankment_")
                && m.material != "grass_embankment"
                && !m.name.starts_with("1WALL_retaining_")
        }),
        "No hillside embankment or retaining wall curtains should be emitted"
    );

    // 3. No transverse line inside the junction asphalt disc (radius = 4.16m; stop lines sit at
    //    4.8..5.5m). The longitudinal lines of the through road do cross it: the road with
    //    priority keeps its markings through the junction (Norma 8.2-IC), so only a line across
    //    the carriageway counts as a bleed.
    let mut has_stop_line_band = false;
    for m in all_meshes.iter().filter(|m| m.material == "markings") {
        for &[i0, i1, i2] in m.indices.as_chunks::<3>().0 {
            let p = [
                m.vertices[i0 as usize].pos,
                m.vertices[i1 as usize].pos,
                m.vertices[i2 as usize].pos,
            ];
            let lo = |axis: usize| p.iter().map(|v| v[axis]).fold(f32::INFINITY, f32::min);
            let hi = |axis: usize| p.iter().map(|v| v[axis]).fold(f32::NEG_INFINITY, f32::max);
            let (dx, dz) = (hi(0) - lo(0), hi(2) - lo(2));
            let (cx, cz) = (0.5 * (lo(0) + hi(0)), 0.5 * (lo(2) + hi(2)));
            let d = Point2::new(cx as f64, cz as f64).dist(junc);
            let transverse = dx.min(dz) >= 0.3 && dx.max(dz) > 2.0;
            assert!(
                !(transverse && d < 4.4),
                "Una línea transversal se cuela en el disco del cruce: dist={d}, {dx}x{dz} m en {m:?}"
            );
        }
        for v in &m.vertices {
            let d = Point2::new(v.pos[0] as f64, v.pos[2] as f64).dist(junc);
            if (4.5..=6.2).contains(&d) && (v.pos[1] - 15.0).abs() < 0.2 {
                has_stop_line_band = true;
            }
        }
    }
    assert!(
        has_stop_line_band,
        "Expected transverse stop line marking approaching the junction at [4.8..5.5]m"
    );

    // 4. Rural shoulders suppressed inside intersection zone (j_width * 0.75 + 2.0 = 8.0m; check inner < 6.0m)
    for m in all_meshes.iter().filter(|m| m.material == "gravel_shoulder") {
        for &[i0, i1, i2] in m.indices.as_chunks::<3>().0 {
            let cx = (m.vertices[i0 as usize].pos[0]
                + m.vertices[i1 as usize].pos[0]
                + m.vertices[i2 as usize].pos[0]) as f64
                / 3.0;
            let cz = (m.vertices[i0 as usize].pos[2]
                + m.vertices[i1 as usize].pos[2]
                + m.vertices[i2 as usize].pos[2]) as f64
                / 3.0;
            let d = Point2::new(cx, cz).dist(junc);
            assert!(
                d >= 5.5,
                "Gravel shoulder triangle bled into junction zone: dist={d}"
            );
        }
    }

    // 5. Guardrail emitted on the >4m outer drop (x > 105), and NEVER within 22m of the junction
    let guardrails: Vec<_> = all_meshes
        .iter()
        .filter(|m| m.material == "galvanised")
        .collect();
    assert!(!guardrails.is_empty(), "Expected guardrail on >2.8m drop far from junction");
    for g in guardrails {
        for v in &g.vertices {
            let d = Point2::new(v.pos[0] as f64, v.pos[2] as f64).dist(junc);
            assert!(
                d >= 21.5,
                "Guardrail vertex intruded within 22m of junction: dist={d}"
            );
        }
    }
}

#[test]
fn test_castle_historic_monuments_and_narrow_towers_stone_masonry() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (100.0, 0.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 10,
            polygon: vec![
                Point2::new(10.0, 20.0),
                Point2::new(24.0, 20.0),
                Point2::new(24.0, 32.0),
                Point2::new(10.0, 32.0),
            ],
            height_m: 11.0,
            levels: Some(3),
            kind: Some("castle".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 11,
            // Narrow 5x5m footprint (perim = 20m <= 24m) and tall (10.0 >= 9.0m) -> auto-detected tower
            polygon: vec![
                Point2::new(40.0, 20.0),
                Point2::new(45.0, 20.0),
                Point2::new(45.0, 25.0),
                Point2::new(40.0, 25.0),
            ],
            height_m: 10.0,
            levels: None,
            kind: Some("generic".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 12,
            // Regular 10x8m house (perim = 36m >= 32m, height = 6.5m) -> normal facade + pitched roof
            polygon: vec![
                Point2::new(65.0, 20.0),
                Point2::new(75.0, 20.0),
                Point2::new(75.0, 28.0),
                Point2::new(65.0, 28.0),
            ],
            height_m: 6.5,
            levels: Some(2),
            kind: Some("residential".into()),
            ..Default::default()
        },
    ];
    let terrain = |_: f64, _: f64| 100.0;

    let (_, _, _, scene) = solve_all(
        &roads,
        &buildings,
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("monument tower solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    let castle = all_meshes
        .iter()
        .find(|m| m.name == "bldg_10")
        .expect("castle wall mesh");
    assert_eq!(castle.material, "wall");
    assert!(all_meshes.iter().all(|m| m.name != "roof_bldg_10"));
    let merlons = all_meshes
        .iter()
        .find(|m| m.name == "bldg_10_upper")
        .expect("castle parapet mesh");
    let castle_max_y = merlons.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        castle_max_y >= 111.8,
        "Expected crenellated merlons above roof_y=111.0, got {castle_max_y}"
    );

    let tower = all_meshes
        .iter()
        .find(|m| m.name == "bldg_11")
        .expect("narrow tower wall mesh");
    assert_eq!(tower.material, "wall");
    assert!(all_meshes.iter().all(|m| m.name != "roof_bldg_11"));

    let house = all_meshes
        .iter()
        .find(|m| m.name == "bldg_12")
        .expect("control residential house");
    assert!(
        matches!(
            house.mesh_material,
            MeshMaterial::Plaster
                | MeshMaterial::Stone
                | MeshMaterial::StoneRubble
                | MeshMaterial::Brick
        ),
        "the control house must wear one of the village walls, got {:?}",
        house.mesh_material
    );
    let house_roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_12")
        .expect("control residential pitched roof");
    assert_eq!(house_roof.material, "roof");
}

#[test]
fn test_snap_and_route_points_and_offroad_waypoint_matching() {
    let mut r1 = road(
        101,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2, 3],
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 50.0)],
    );
    r1.name = Some("M-000".into());
    let mut r2 = road(
        102,
        HighwayKind::Tertiary,
        RoadSurfaceType::Asphalt,
        vec![3, 4],
        vec![(200.0, 50.0), (350.0, 120.0)],
    );
    r2.name = Some("Camino del Molino".into());
    let side = road(
        103,
        HighwayKind::Track,
        RoadSurfaceType::Dirt,
        vec![2, 5],
        vec![(100.0, 0.0), (100.0, -80.0)],
    );

    let graph = RoadGraph::from_roads(&[r1, r2, side]).expect("graph build");

    // Click far off-road in a field near start (10, 150m north) and near end (340, 260m south)
    let offroad_a = Point2::new(10.0, 150.0);
    let offroad_b = Point2::new(340.0, 260.0);
    let (snapped, route_pts) = graph.snap_and_route_points(&[offroad_a, offroad_b]);

    assert_eq!(snapped.len(), 2);
    assert_eq!(snapped[0].1, "M-000");
    assert_eq!(snapped[1].1, "Camino del Molino");
    assert!(
        snapped[0].0.dist(Point2::new(10.0, 0.0)) < 1e-4,
        "Expected off-road click to project onto M-000 at (10, 0), got {:?}",
        snapped[0].0
    );
    assert!(
        route_pts.len() >= 3,
        "Expected multi-point curved road route polyline, got {} points",
        route_pts.len()
    );

    // Also verify TrackMode::RallyStage solves smoothly from off-road StageWaypoint::Coord clicks
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::Coord(offroad_a), StageWaypoint::Coord(offroad_b)],
            split_count: 1,
        })
        .expect("off-road rally stage solve");
    assert!(solved.total_length_m >= 350.0);
}

#[test]
fn test_rally_stage_keeps_natural_crossroads_and_outer_barriers() {
    let main_road = road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2, 3],
        vec![(0.0, 0.0), (150.0, 0.0), (300.0, 0.0)],
    );
    let cross_south = road(
        2,
        HighwayKind::Tertiary,
        RoadSurfaceType::Asphalt,
        vec![2, 10, 11],
        vec![(150.0, 0.0), (150.0, -70.0), (150.0, -140.0)],
    );
    let cross_north = road(
        3,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![2, 12, 13],
        vec![(150.0, 0.0), (150.0, 60.0), (150.0, 130.0)],
    );
    // A spur that continues past the side street: it is never drawn as real road, the paisaje
    // module draws it as scenery behind the barrier.
    let far_spur = road(
        4,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![13, 14],
        vec![(150.0, 130.0), (150.0, 320.0)],
    );

    let flat = |_: f64, _: f64| 100.0;
    let (_, _, _, scene) = solve_all(
        &[main_road, cross_south, cross_north, far_spur],
        &[],
        &flat,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(3)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("rally stage with crossroads solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    assert!(
        all_meshes.iter().any(|m| m.name.starts_with("1ROAD_branch_")),
        "Expected secondary branch/crossroad road meshes in RallyStage"
    );

    // One fence to a branch, well inside it: a side street that is cut off is already closed
    // there, so no second fence stands in its mouth.
    let barriers: Vec<_> = all_meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL_barrier_"))
        .collect();
    assert_eq!(
        barriers.len(),
        2,
        "Expected one closure barrier in each side street"
    );
    // The side streets keep 30-50 m of real road and close there with a
    // barrier: neither the junction mouth nor the old 80 m frontier.
    for b in barriers {
        for v in &b.vertices {
            let reach = f64::from(v.pos[2]).abs();
            assert!(
                (29.0..=70.0).contains(&reach),
                "Barrier outside the 30-70 m of side road at z={}",
                v.pos[2]
            );
        }
    }
    let branch_reach = all_meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_branch_"))
        .flat_map(|m| m.vertices.iter())
        .map(|v| f64::from(v.pos[2]).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        branch_reach <= 70.0,
        "Side road kept beyond 50 m: {branch_reach} m"
    );
}

#[test]
fn test_spanish_edge_lines_zebra_stop_lines_delineators_parked_cars_and_outskirts_lod() {
    let mut main_hwy = road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![1, 2, 3],
        vec![(0.0, 0.0), (120.0, 0.0), (240.0, 0.0)],
    );
    main_hwy.width_m = Some(8.0);

    let mut side_street = road(
        2,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![2, 4],
        vec![(120.0, 0.0), (120.0, 160.0)],
    );
    side_street.width_m = Some(6.5);

    let buildings = vec![
        BuildingInput {
            id: 201,
            polygon: vec![
                Point2::new(128.0, 40.0),
                Point2::new(140.0, 40.0),
                Point2::new(140.0, 52.0),
                Point2::new(128.0, 52.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("residential".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 202,
            polygon: vec![
                Point2::new(128.0, 85.0),
                Point2::new(140.0, 85.0),
                Point2::new(140.0, 97.0),
                Point2::new(128.0, 97.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("residential".into()),
            ..Default::default()
        },
    ];

    let terrain = |x: f64, z: f64| 50.0 + 0.01 * x + 0.01 * z;
    let (_, _, _, scene) = solve_all(
        &[main_hwy, side_street],
        &buildings,
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig {
            cell_size_m: 100.0,
            terrain_step_m: 10.0,
            terrain_padding_m: 350.0,
            ..Default::default()
        },
    )
    .expect("spanish town details + outskirts LOD solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    // 1. Delineator posts (1.05m tall in markings_mesh) + edge lines + zebra + stop lines
    let markings: Vec<_> = all_meshes
        .iter()
        .filter(|m| m.material == "markings")
        .collect();
    assert!(!markings.is_empty());
    let max_mark_h = markings
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_mark_h >= 52.0,
        "Expected 1.05m DGT delineator posts in markings_mesh above road_y, max_y={max_mark_h}"
    );
    // Zebra crossing emitted near (120, 8.3) and/or residential mid-block
    let has_zebra_area = markings.iter().any(|m| {
        m.vertices
            .iter()
            .any(|v| (v.pos[0] - 120.0).abs() < 3.0 && (v.pos[2] - 8.3).abs() < 2.0)
    });
    assert!(
        has_zebra_area,
        "Expected zebra crossing stripes at ~8.3m from junction on Residential street"
    );

    // 2. No ambient parked cars: two boxes textured with asphalt are a block of tarmac in the lane,
    //    not a car, so the street carries none until there is a model worth looking at.
    let cars: Vec<_> = all_meshes
        .iter()
        .filter(|m| m.material == "car" && m.name.starts_with("car_ambient_"))
        .collect();
    assert!(
        cars.is_empty(),
        "Expected no ambient parked cars along the residential street, got {}",
        cars.len()
    );

    // 3. Un solo paso de terreno en toda la escena: la malla lejana ya no se hace más gruesa,
    //    porque mezclar resoluciones abría escalones y paredes verticales entre baldosas. La
    //    baldosa cercana se parte además en cuartos para la foto, así que sus trozos se suman.
    let tile_pieces = |cell: (i32, i32)| -> Vec<&terracorsa_road_solver::MeshData> {
        let prefix = format!("1GRASS_tile_{}_{}", cell.0, cell.1);
        let slot_prefix = format!("{prefix}_s");
        all_meshes
            .iter()
            .copied()
            .filter(|m| m.name == prefix || m.name.starts_with(&slot_prefix))
            .collect()
    };
    let near_pieces = tile_pieces((1, 0));
    assert!(!near_pieces.is_empty(), "near road terrain tile");
    let far_pieces = tile_pieces((-3, -3));
    assert!(!far_pieces.is_empty(), "distant outskirt terrain tile");
    let near_indices: usize = near_pieces.iter().map(|m| m.indices.len()).sum();
    let far_indices: usize = far_pieces.iter().map(|m| m.indices.len()).sum();
    // La baldosa lejana conserva la rejilla base; la cercana afina solo donde el terreno tiene
    // que seguir la sección del borde. Las aristas de las lindes nunca se parten, así que las dos
    // siguen casando en el borde.
    assert!(
        near_indices >= far_indices,
        "la baldosa cercana no puede ser más gruesa que la lejana ({near_indices}/{far_indices})"
    );
}

#[test]
fn test_roundabout_anti_float_and_interior_edge_smoothing() {
    // 4-node roundabout (20m ring edges, degree >= 3 at each hub) + 4 long spoke roads over bumpy LiDAR DEM
    let ring_nids = [1, 2, 3, 4];
    let ring_coords = [(100.0, 80.0), (120.0, 100.0), (100.0, 120.0), (80.0, 100.0)];
    let mut roads = Vec::new();
    for i in 0..4 {
        let j = (i + 1) % 4;
        roads.push(road(
            10 + i as u64,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            vec![ring_nids[i], ring_nids[j]],
            vec![ring_coords[i], ring_coords[j]],
        ));
    }
    // North, East, South, West spoke roads (long 120m roads with interior points to test 6-pass smoothing)
    roads.push(road(
        20,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![10, 101, 102, 1],
        vec![(100.0, -40.0), (100.0, 0.0), (100.0, 40.0), (100.0, 80.0)],
    ));
    roads.push(road(
        21,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![2, 103, 104, 11],
        vec![(120.0, 100.0), (160.0, 100.0), (200.0, 100.0), (240.0, 100.0)],
    ));
    roads.push(road(
        22,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![3, 105, 106, 12],
        vec![(100.0, 120.0), (100.0, 160.0), (100.0, 200.0), (100.0, 240.0)],
    ));
    roads.push(road(
        23,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![13, 107, 108, 4],
        vec![(-40.0, 100.0), (0.0, 100.0), (40.0, 100.0), (80.0, 100.0)],
    ));

    // Gentle slope + strong high-frequency LiDAR micro-bumps on interior vertices
    let terrain = |x: f64, z: f64| -> f64 {
        let base = 40.0 + 0.01 * x + 0.01 * z;
        // High-frequency jitter along spokes outside roundabout
        let r_roundabout = ((x - 100.0).powi(2) + (z - 100.0).powi(2)).sqrt();
        if r_roundabout > 25.0 {
            base + ((x * 0.35).sin() * (z * 0.35).cos()) * 0.75
        } else {
            base
        }
    };

    let (graph, _, elevations, _) = solve_all(
        &roads,
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("roundabout solve");

    // 1. Junction endpoints remain 100% pinned to node_elevations (0.0mm seam) and grades <= 0.095
    for edge in &graph.edges {
        let pts = &elevations.edge_points[edge.idx];
        assert!(
            (pts.first().unwrap().y - elevations.node_elevations[&edge.from_node]).abs() < 1e-9
        );
        assert!(
            (pts.last().unwrap().y - elevations.node_elevations[&edge.to_node]).abs() < 1e-9
        );
        for w in pts.windows(2) {
            let d = w[0].xz().dist(w[1].xz()).max(0.5);
            let grade = (w[1].y - w[0].y).abs() / d;
            assert!(
                grade <= 0.095 + 1e-5,
                "Expected <= 0.095 grade after clamp, got {grade}"
            );
        }
    }

    // 2. Roundabout hub nodes (1..=4) stay closely anchored to DEM terrain (no levitation)
    for nid in ring_nids {
        let pos = graph.nodes[&nid].pos;
        let solved_y = elevations.node_elevations[&nid];
        let dem_y = terrain(pos.x, pos.z);
        assert!(
            (solved_y - dem_y).abs() < 0.35,
            "Roundabout hub node {nid} floated away from DEM: solved={solved_y}, dem={dem_y}"
        );
    }

    // 3. Smoothness check on West spoke interior road surface: 2nd-difference bumps strongly attenuated vs raw DEM
    let west_pts = &elevations.edge_points[roads.len() - 1];
    let max_road_bump = west_pts
        .windows(3)
        .map(|w| (w[1].y - 0.5 * (w[0].y + w[2].y)).abs())
        .fold(0.0_f64, f64::max);
    let max_dem_bump = west_pts
        .windows(3)
        .map(|w| {
            let d0 = terrain(w[0].x, w[0].z);
            let d1 = terrain(w[1].x, w[1].z);
            let d2 = terrain(w[2].x, w[2].z);
            (d1 - 0.5 * (d0 + d2)).abs()
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_dem_bump > 0.30 && max_road_bump < max_dem_bump * 0.25,
        "Expected 6-pass interior edge smoothing to crush LiDAR bumps: road_bump={max_road_bump}, dem_bump={max_dem_bump}"
    );
}

#[test]
fn test_industrial_warehouse_low_slope_metallic_roof_without_awning() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (120.0, 0.0)],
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
            // Control house id=1 triggers residential awning + taller terracotta roof
            id: 1,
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
    let flat = |_: f64, _: f64| 100.0;
    let (_, _, _, scene) = solve_all(
        &roads,
        &buildings,
        &flat,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("industrial warehouse solve");

    let all_meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let ind_roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_300")
        .expect("industrial warehouse roof");
    assert_eq!(ind_roof.material, "industrial_roof");
    // 2 slopes (6 indices each) = 12 indices of the gable plus the 12 of the cap along the ridge.
    // A hall carries no domestic awning: that would be a separate `toldo` mesh, and there is none.
    assert!(
        ind_roof.indices.len() >= 24,
        "Industrial warehouse must emit its two slopes, the ridge cap and the soffit, got {}",
        ind_roof.indices.len()
    );
    assert!(
        all_meshes
            .iter()
            .all(|m| !(m.name.starts_with("bldg_300") && m.name.ends_with("_toldo"))),
        "an industrial hall carries no canvas awning"
    );
    let min_y = ind_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    let max_y = ind_roof.vertices.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
    let ridge_h = max_y - min_y;
    assert!(
        (1.35..=2.25).contains(&ridge_h),
        "Expected 10-15 deg industrial gable ridge in [1.35..2.25]m for 16m span, got {ridge_h}"
    );

    let house_roof = all_meshes
        .iter()
        .find(|m| m.name == "roof_bldg_1")
        .expect("control residential roof");
    assert_eq!(house_roof.material, "roof");
    // Two slopes, the ridge cap and the soffit of the eave: the house keeps its eave closed.
    assert!(
        house_roof.indices.len() >= 24,
        "the house roof needs its slopes and its cap, got {} indices",
        house_roof.indices.len()
    );
}

#[test]
fn test_route_strategy_auto_trace_prefers_paved_urban_or_mixed() {
    let roads = vec![
        road(
            1,
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            vec![1, 2, 3, 4],
            vec![(0.0, 0.0), (400.0, 0.0), (800.0, 0.0), (1200.0, 0.0)],
        ),
        road(
            2,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            vec![2, 10, 11, 3],
            vec![(400.0, 0.0), (400.0, 350.0), (800.0, 350.0), (800.0, 0.0)],
        ),
        road(
            3,
            HighwayKind::Track,
            RoadSurfaceType::Gravel,
            vec![1, 20, 21, 3],
            vec![(0.0, 0.0), (200.0, -280.0), (600.0, -280.0), (800.0, 0.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("strategy graph");

    let (full_wps, full_poly) = graph.auto_trace_route(RouteStrategy::FullRoad, false);
    assert!(full_wps.len() >= 2, "FullRoad should emit at least 2 waypoints");
    let full_len: f64 = full_poly.windows(2).map(|w| w[0].dist(w[1])).sum();
    assert!(full_len >= 1150.0, "FullRoad should cover long paved spine, got {full_len}");

    let (urban_wps, urban_poly) = graph.auto_trace_route(RouteStrategy::UrbanCircuit, true);
    assert!(urban_wps.len() >= 3, "UrbanCircuit should emit closed loop waypoints");
    let urban_len: f64 = urban_poly.windows(2).map(|w| w[0].dist(w[1])).sum();
    assert!(urban_len >= 1100.0, "UrbanCircuit loop should span >= 1.1km, got {urban_len}");

    let (mixed_wps, mixed_poly) = graph.auto_trace_route(RouteStrategy::MixedGravel, false);
    assert!(mixed_wps.len() >= 2 && mixed_poly.len() >= 2);
    let touches_gravel = mixed_poly.iter().any(|p| p.z < -100.0);
    assert!(touches_gravel, "MixedGravel strategy should traverse gravel branch");

    let solved_mixed = graph
        .solve_mode_with_strategy(
            &TrackMode::RallyStage {
                waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(3)],
                split_count: 2,
            },
            RouteStrategy::MixedGravel,
        )
        .expect("MixedGravel stage solve");
    assert!(
        solved_mixed.centerline.iter().any(|s| s.surface == RoadSurfaceType::Gravel),
        "Solved MixedGravel stage should take gravel route between node 1 and 3"
    );
}

#[test]
fn test_corridor_culling_reduces_off_route_buildings_and_terrain_vs_freeroam() {
    let roads = vec![
        road(
            1,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            vec![1, 2, 3],
            vec![(-700.0, 0.0), (0.0, 0.0), (700.0, 0.0)],
        ),
        road(
            2,
            HighwayKind::Unclassified,
            RoadSurfaceType::Asphalt,
            vec![10, 11],
            vec![(-650.0, 620.0), (650.0, 620.0)],
        ),
        road(
            3,
            HighwayKind::Unclassified,
            RoadSurfaceType::Asphalt,
            vec![12, 13],
            vec![(-650.0, -620.0), (650.0, -620.0)],
        ),
    ];
    let make_bldg = |id: u64, x: f64, z: f64| BuildingInput {
        id,
        polygon: vec![
            Point2::new(x, z),
            Point2::new(x + 12.0, z),
            Point2::new(x + 12.0, z + 10.0),
            Point2::new(x, z + 10.0),
        ],
        height_m: 6.5,
        levels: Some(2),
        kind: Some("residential".into()),
        ..Default::default()
    };
    let buildings = vec![
        make_bldg(10, 50.0, 18.0),
        make_bldg(11, -120.0, -25.0),
        make_bldg(20, 620.0, 650.0),
        make_bldg(21, -640.0, -650.0),
    ];

    let graph = RoadGraph::from_roads(&roads).unwrap();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .unwrap();
    let mesh_cfg = MeshGenConfig {
        terrain_uv_bounds: Some([-800.0, -800.0, 800.0, 800.0]),
        ..Default::default()
    };

    let solved_free = graph.solve_mode(&TrackMode::FreeRoam).unwrap();
    let scene_free = MeshGenerator::new(mesh_cfg.clone())
        .generate(&graph, &solved_free, &elevations, &flat, &buildings);

    let solved_rally = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(3)],
            split_count: 2,
        })
        .unwrap();
    let scene_rally = MeshGenerator::new(mesh_cfg)
        .generate(&graph, &solved_rally, &elevations, &flat, &buildings);

    let has_wall = |scene: &terracorsa_road_solver::GeneratedScene, id: u64| {
        let name = format!("bldg_{id}");
        scene
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .any(|m| m.name == name)
    };
    assert!(has_wall(&scene_rally, 10) && has_wall(&scene_rally, 11));
    assert!(!has_wall(&scene_rally, 20) && !has_wall(&scene_rally, 21));
    assert!(has_wall(&scene_free, 20) && has_wall(&scene_free, 21));
    assert!(
        scene_rally
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .any(|m| m.name.starts_with("1WALL_bldg_col_") && m.is_physics && m.is_collision_only()),
        "corridor buildings within 150 m must emit invisible 1WALL_bldg_col_* physics mesh"
    );

    let grass_verts = |scene: &terracorsa_road_solver::GeneratedScene| -> usize {
        scene
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .filter(|m| m.material == "grass")
            .map(|m| m.vertices.len())
            .sum()
    };
    assert!(
        grass_verts(&scene_rally) < grass_verts(&scene_free),
        "Rally corridor terrain ({}) should have strictly fewer vertices than full-BBox FreeRoam ({})",
        grass_verts(&scene_rally),
        grass_verts(&scene_free)
    );
}





fn scene_meshes(scene: &terracorsa_road_solver::GeneratedScene) -> Vec<&terracorsa_road_solver::MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .collect()
}

fn pavement_meshes(scene: &terracorsa_road_solver::GeneratedScene) -> Vec<&terracorsa_road_solver::MeshData> {
    scene_meshes(scene)
        .into_iter()
        .filter(|m| m.name.starts_with(SurfaceKind::Pavement.ac_prefix()))
        .collect()
}

fn build_scene(
    roads: &[RoadInput],
    buildings: &[BuildingInput],
    annotations: StreetAnnotations,
) -> terracorsa_road_solver::GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(annotations)
        .generate(&graph, &solved, &elevations, &flat, buildings)
}

#[test]
fn test_urban_sidewalk_curb_faces_width_and_t_junction_cut() {
    // T-junction: residential street along X crossed at x=150 by a residential street to the south.
    let roads = vec![
        RoadInput {
            width_m: Some(6.0),
            ..road(
                1,
                HighwayKind::Residential,
                RoadSurfaceType::Asphalt,
                vec![1, 2, 3],
                vec![(0.0, 0.0), (150.0, 0.0), (300.0, 0.0)],
            )
        },
        RoadInput {
            width_m: Some(6.0),
            ..road(
                2,
                HighwayKind::Residential,
                RoadSurfaceType::Asphalt,
                vec![2, 4],
                vec![(150.0, 0.0), (150.0, -150.0)],
            )
        },
    ];
    let scene = build_scene(
        &roads,
        &[],
        StreetAnnotations::default().with_urban_area(vec![
            Point2::new(0.0, -40.0),
            Point2::new(300.0, -40.0),
            Point2::new(300.0, 40.0),
            Point2::new(0.0, 40.0),
        ]),
    );

    let pavements = pavement_meshes(&scene);
    assert!(!pavements.is_empty(), "Expected 1PAVEMENT meshes on urban streets");
    assert!(
        pavements.iter().all(|m| m.is_physics && m.material == "pavement"),
        "Sidewalks must be physical pavement meshes"
    );

    // 1. A vertical curb face: two vertices sharing (x, z) with a 0.12..0.15 m step.
    let mut curb_faces = 0usize;
    for mesh in &pavements {
        for quad in mesh.vertices.chunks(4) {
            if quad.len() < 4 {
                continue;
            }
            for a in 0..4 {
                for b in (a + 1)..4 {
                    let (va, vb) = (quad[a], quad[b]);
                    if (va.pos[0] - vb.pos[0]).abs() < 1e-3
                        && (va.pos[2] - vb.pos[2]).abs() < 1e-3
                        && (0.11..=0.16).contains(&(va.pos[1] - vb.pos[1]).abs())
                    {
                        curb_faces += 1;
                    }
                }
            }
        }
    }
    assert!(
        curb_faces >= 4,
        "Expected visible vertical curb faces on the sidewalk, got {curb_faces}"
    );

    // 2. Default sidewalk width is 1.8 m from the carriageway edge (z = +-3 on road 1).
    let has_outer_edge = pavements.iter().any(|m| {
        m.vertices.iter().any(|v| {
            (v.pos[2] - (-3.0 - 1.8)).abs() < 0.06 && (10.0..=290.0).contains(&v.pos[0])
        })
    });
    assert!(has_outer_edge, "Expected 1.8 m default sidewalk width");

    // 3. The sidewalk never crosses the side street carriageway (x 147..153 for z < 0).
    let invader = pavements.iter().find_map(|m| {
        m.vertices.iter().find(|v| {
            (147.4..=152.6).contains(&v.pos[0]) && (-5.0..=-2.5).contains(&v.pos[2])
        })
    });
    assert!(
        invader.is_none(),
        "Sidewalk invaded the side-street carriageway at {:?}",
        invader.map(|v| v.pos)
    );
}

#[test]
fn test_sidewalk_no_tag_and_unclassified_urban_criterion() {
    // sidewalk=no on a residential street: no pavement at all.
    let roads = vec![RoadInput {
        width_m: Some(6.0),
        ..road(
            1,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            vec![1, 2],
            vec![(0.0, 0.0), (200.0, 0.0)],
        )
    }];
    let annotations = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            sidewalk: Some(SidewalkTag::No),
            ..RoadStreetTags::default()
        },
    );
    let scene = build_scene(&roads, &[], annotations);
    assert!(
        pavement_meshes(&scene).is_empty(),
        "sidewalk=no must not generate sidewalks"
    );

    // Unclassified road: sidewalks only inside a built-up area, never from a lone house.
    let unclassified = || {
        vec![
            road(
                7,
                HighwayKind::Unclassified,
                RoadSurfaceType::Asphalt,
                vec![1, 2],
                vec![(0.0, 0.0), (200.0, 0.0)],
            ),
            road(
                8,
                HighwayKind::Residential,
                RoadSurfaceType::Asphalt,
                vec![3, 4],
                vec![(0.0, 400.0), (200.0, 400.0)],
            ),
        ]
    };
    let near_building = vec![BuildingInput {
        id: 10,
        polygon: vec![
            Point2::new(20.0, 20.0),
            Point2::new(40.0, 20.0),
            Point2::new(40.0, 35.0),
            Point2::new(20.0, 35.0),
        ],
        height_m: 9.0,
        levels: None,
        kind: Some("house".to_string()),
        ..Default::default()
    }];
    let village = vec![
        Point2::new(-20.0, -20.0),
        Point2::new(220.0, -20.0),
        Point2::new(220.0, 20.0),
        Point2::new(-20.0, 20.0),
    ];

    // The Unclassified road runs along z = 0, the residential reference street along z = 400.
    let has_unclassified_sidewalk = |scene: &terracorsa_road_solver::GeneratedScene| {
        pavement_meshes(scene)
            .iter()
            .any(|m| m.vertices.iter().any(|v| v.pos[2].abs() < 100.0))
    };
    let no_buildings = build_scene(&unclassified(), &[], StreetAnnotations::default());
    assert!(
        !has_unclassified_sidewalk(&no_buildings),
        "Rural Unclassified road must stay sidewalk-free"
    );

    let with_house = build_scene(&unclassified(), &near_building, StreetAnnotations::default());
    assert!(
        !has_unclassified_sidewalk(&with_house),
        "a house beside a rural road is not a built-up area: no sidewalks"
    );

    let inside_village = build_scene(
        &unclassified(),
        &near_building,
        StreetAnnotations::default().with_urban_area(village),
    );
    assert!(
        !has_unclassified_sidewalk(&inside_village),
        "an untagged Unclassified travesía crossing a village polygon must not invent sidewalks"
    );
    let has_residential_sidewalk = pavement_meshes(&inside_village)
        .iter()
        .any(|m| m.vertices.iter().any(|v| (v.pos[2] - 400.0).abs() < 100.0));
    assert!(
        !has_residential_sidewalk,
        "the residential street outside the village polygon must stay without sidewalks"
    );
}

fn marking_vertices(scene: &terracorsa_road_solver::GeneratedScene) -> Vec<[f32; 3]> {
    scene_meshes(scene)
        .into_iter()
        .filter(|m| m.material == "markings")
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect()
}

fn flat_mark_near_z(marks: &[[f32; 3]], z: f64, pad: f64) -> bool {
    marks
        .iter()
        .any(|v| (v[2] as f64 - z).abs() < pad && (v[1] as f64 - 100.0).abs() < 0.1)
}

#[test]
fn test_lane_markings_follow_osm_lane_counts() {
    // Four lanes across a 14 m two-way primary: one separator every 3.5 m.
    let mut four_lane = road(
        1,
        HighwayKind::Primary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (300.0, 0.0)],
    );
    four_lane.lanes = 4;
    four_lane.width_m = Some(14.0);
    let scene = build_scene(&[four_lane], &[], StreetAnnotations::default());
    let marks = marking_vertices(&scene);
    for offset in [-3.5, 0.0, 3.5] {
        assert!(
            flat_mark_near_z(&marks, offset, 0.2),
            "Expected a lane separator {offset} m from the centreline of a 4-lane road"
        );
    }

    // Single-lane one-way road: no centre line between opposing directions.
    let mut oneway = road(
        3,
        HighwayKind::Tertiary,
        RoadSurfaceType::Asphalt,
        vec![5, 6],
        vec![(0.0, 200.0), (300.0, 200.0)],
    );
    oneway.lanes = 1;
    oneway.width_m = Some(5.0);
    oneway.oneway = true;
    let scene = build_scene(&[oneway], &[], StreetAnnotations::default());
    let marks = marking_vertices(&scene);
    assert!(
        !flat_mark_near_z(&marks, 200.0, 1.0),
        "A single-lane one-way road must not paint a centre line"
    );
}

#[test]
fn test_edge_lines_skipped_in_urban_streets_with_sidewalk() {
    // Urban street with a sidewalk: no white edge line, even on a wide carriageway.
    let mut urban = road(
        1,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (300.0, 0.0)],
    );
    urban.width_m = Some(7.0);
    let annotations = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            sidewalk: Some(SidewalkTag::Both),
            ..RoadStreetTags::default()
        },
    );
    let scene = build_scene(&[urban], &[], annotations);
    let marks = marking_vertices(&scene);
    assert!(
        !flat_mark_near_z(&marks, 3.24, 0.15),
        "Urban street with sidewalk must not carry an edge line"
    );

    // Rural unclassified road (no buildings, no sidewalk): edge lines stay.
    let mut rural = road(
        2,
        HighwayKind::Unclassified,
        RoadSurfaceType::Asphalt,
        vec![3, 4],
        vec![(0.0, 200.0), (300.0, 200.0)],
    );
    rural.width_m = Some(7.0);
    let scene = build_scene(&[rural], &[], StreetAnnotations::default());
    let marks = marking_vertices(&scene);
    for offset in [196.76, 203.24] {
        assert!(
            flat_mark_near_z(&marks, offset, 0.15),
            "Rural wide road must keep its edge line at {offset} m"
        );
    }
}

#[test]
fn test_sidewalk_tag_wins_over_urban_heuristic() {
    // Rural Unclassified road (no buildings) explicitly tagged sidewalk=left: one side only.
    let mut rural = road(
        1,
        HighwayKind::Unclassified,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (200.0, 0.0)],
    );
    rural.width_m = Some(6.0);
    let annotations = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            sidewalk: Some(SidewalkTag::Left),
            sidewalk_width_m: Some(2.0),
            ..RoadStreetTags::default()
        },
    );
    let scene = build_scene(&[rural], &[], annotations);
    let pavements = pavement_meshes(&scene);
    assert!(
        !pavements.is_empty(),
        "An explicit sidewalk tag must generate pavement outside the urban heuristic"
    );
    let zs: Vec<f64> = pavements
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| v.pos[2] as f64)
        .collect();
    assert!(
        zs.iter().all(|z| *z >= 2.95) || zs.iter().all(|z| *z <= -2.95),
        "sidewalk=left must build the pavement on a single side, got z range {:?}..{:?}",
        zs.iter().cloned().fold(f64::INFINITY, f64::min),
        zs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
    );
    assert!(
        zs.iter().any(|z| (z.abs() - 5.0).abs() < 0.1),
        "sidewalk:width=2.0 must widen the pavement 2 m beyond the carriageway edge"
    );
}

#[test]
fn test_osm_crossing_node_paints_zebra_and_removes_mid_block_heuristic() {
    // 5 m residential street: no lane separator (width < 5.5 m) and no edge line (urban sidewalk),
    // so every marking vertex below comes from a zebra crossing.
    let street = || {
        let mut r = road(
            1,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            vec![1, 2],
            vec![(0.0, 0.0), (300.0, 0.0)],
        );
        r.width_m = Some(5.0);
        r
    };

    // Without any OSM crossing there is no mid-block zebra every 120 m any more.
    let scene = build_scene(&[street()], &[], StreetAnnotations::default());
    let marks = marking_vertices(&scene);
    assert!(
        marks.is_empty(),
        "Untagged street without junctions must not invent crossings, got {} marking vertices",
        marks.len()
    );

    // An OSM `highway=crossing` node paints stripes exactly where it stands.
    let annotations = StreetAnnotations::default().with_crossing(Point2::new(150.0, 0.0));
    let scene = build_scene(&[street()], &[], annotations);
    let marks = marking_vertices(&scene);
    assert!(!marks.is_empty(), "OSM crossing node must paint zebra stripes");
    assert!(
        marks
            .iter()
            .all(|v| (v[0] as f64 - 150.0).abs() <= 2.1 && (v[1] as f64 - 100.0).abs() < 0.1),
        "Zebra stripes must sit only at the OSM crossing node"
    );
    // 0.5 m white bands with 0.5 m gaps across the 5 m carriageway.
    let mut bands: Vec<f32> = marks.iter().map(|v| v[2]).collect();
    bands.sort_by(|a, b| a.partial_cmp(b).unwrap());
    bands.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    assert_eq!(
        bands.len(),
        10,
        "Expected 5 bands of 0.5 m across the carriageway, got {} edge positions",
        bands.len()
    );
}

fn give_way_meshes(
    scene: &terracorsa_road_solver::GeneratedScene,
) -> Vec<&terracorsa_road_solver::MeshData> {
    scene_meshes(scene)
        .into_iter()
        .filter(|m| m.name.starts_with("markings_give_way"))
        .collect()
}

#[test]
fn test_give_way_triangles_from_osm_node_and_roundabout_entry() {
    let street = || {
        let mut r = road(
            1,
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            vec![1, 2],
            vec![(0.0, 0.0), (300.0, 0.0)],
        );
        r.width_m = Some(6.0);
        r
    };

    // Nothing painted without an OSM give-way node.
    let scene = build_scene(&[street()], &[], StreetAnnotations::default());
    assert!(
        give_way_meshes(&scene).is_empty(),
        "No give-way triangles without a give_way node or roundabout"
    );

    // `highway=give_way` at x = 150 paints a row of triangles on the stop line.
    let annotations = StreetAnnotations::default().with_give_way(Point2::new(150.0, 0.0));
    let scene = build_scene(&[street()], &[], annotations);
    let meshes = give_way_meshes(&scene);
    assert_eq!(meshes.len(), 1, "Expected one give-way mesh on the approach");
    let mesh = meshes[0];
    assert_eq!(
        mesh.vertices.len() % 3,
        0,
        "Give-way markings are triangles, got {} vertices",
        mesh.vertices.len()
    );
    assert!(
        mesh.vertices
            .iter()
            .all(|v| (v.pos[0] as f64 - 150.0).abs() <= 1.0 && (v.pos[1] as f64 - 100.0).abs() < 0.1),
        "Give-way triangles must sit on the node's stop line"
    );
    // Apexes point at the approaching driver (towards the corridor interior here).
    assert!(
        mesh.vertices.iter().any(|v| (v.pos[0] as f64 - 149.4).abs() < 0.05),
        "Expected 0.6 m apexes behind the stop line"
    );

    // Roundabout entry: the road feeding a `junction=roundabout` way gets triangles too.
    let approach = road(
        10,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![20, 21],
        vec![(0.0, 0.0), (120.0, 0.0)],
    );
    let ring = road(
        11,
        HighwayKind::Residential,
        RoadSurfaceType::Asphalt,
        vec![20, 22],
        vec![(0.0, 0.0), (0.0, -60.0)],
    );
    let annotations = StreetAnnotations::default().with_road_tags(
        11,
        RoadStreetTags {
            roundabout: true,
            ..RoadStreetTags::default()
        },
    );
    let scene = build_scene(&[approach, ring], &[], annotations);
    let meshes = give_way_meshes(&scene);
    assert_eq!(
        meshes.len(),
        1,
        "Only the approach to the roundabout gets triangles, not the ring itself"
    );
    // The node sits at the start of the approach corridor (shared with the ring), so the
    // give-way triangles are placed just outside the ring carriageway at the entry mouth (~3.2 m),
    // with their apexes pointing into the approaching street (+x).
    assert!(
        meshes[0]
            .vertices
            .iter()
            .any(|v| (2.5..=5.0).contains(&v.pos[0]) && v.pos[2].abs() < 3.0),
        "Roundabout entry must be painted at the approach mouth outside the ring"
    );
    let min_x = meshes[0]
        .vertices
        .iter()
        .map(|v| v.pos[0])
        .fold(f32::INFINITY, f32::min);
    let max_x = meshes[0]
        .vertices
        .iter()
        .map(|v| v.pos[0])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (max_x - min_x - 0.6).abs() < 0.05,
        "Roundabout entry apexes must point 0.6 m into the approaching street (span {min_x:.2}..{max_x:.2})"
    );
}

#[test]
fn buildings_near_route_get_sectored_wall_physics_while_400m_buildings_and_roofs_do_not() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![1, 2],
        vec![(0.0, 0.0), (400.0, 0.0)],
    )];
    let rect = |id: u64, x: f64, z: f64| BuildingInput {
        id,
        polygon: vec![
            Point2::new(x, z),
            Point2::new(x + 12.0, z),
            Point2::new(x + 12.0, z + 10.0),
            Point2::new(x, z + 10.0),
        ],
        height_m: 6.4,
        levels: Some(2),
        kind: Some("house".into()),
        ..Default::default()
    };
    let buildings = vec![
        rect(101, 40.0, 12.0),   // 12..22 m from route -> inside 150 m corridor
        rect(102, 80.0, 12.0),   // same 650 m sector as 101
        rect(103, 120.0, 400.0), // 400 m away -> outside 150 m corridor
    ];
    let graph = RoadGraph::from_roads(&roads).unwrap();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .unwrap();
    let solved = graph.solve_mode(&TrackMode::FreeRoam).unwrap();
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .generate(&graph, &solved, &elevations, &flat, &buildings);
    let all: Vec<&terracorsa_road_solver::MeshData> =
        scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();

    // Visible building meshes and roofs carry no 1WALL_ physics prefix.
    for id in [101, 102, 103] {
        let vis = all
            .iter()
            .find(|m| m.name == format!("bldg_{id}"))
            .unwrap_or_else(|| panic!("missing visible wall mesh for building {id}"));
        assert!(!vis.is_physics);
        assert!(!vis.name.starts_with("1WALL_"));

        let roof = all
            .iter()
            .find(|m| m.name == format!("roof_bldg_{id}"))
            .unwrap_or_else(|| panic!("missing roof mesh for building {id}"));
        assert!(!roof.is_physics);
        assert!(!roof.name.starts_with("1WALL_"));
    }

    // Both near-route buildings share a single invisible sector physics mesh, and the 400 m
    // building produces no collision geometry inside any 1WALL_bldg_col_* mesh.
    let cols: Vec<&&terracorsa_road_solver::MeshData> = all
        .iter()
        .filter(|m| m.name.starts_with("1WALL_bldg_col_"))
        .collect();
    assert_eq!(cols.len(), 1, "expected 1 grouped sector collider, got {}", cols.len());
    let col = cols[0];
    assert!(col.is_physics);
    assert!(col.is_collision_only());
    assert_eq!(col.surface_kind, SurfaceKind::Wall);
    // 2 rectangular buildings × 4 walls × 4 vertices = 32 vertices (no roof triangles).
    assert_eq!(col.vertices.len(), 32);
    assert_eq!(col.indices.len(), 2 * 4 * 6);
    assert!(
        col.vertices.iter().all(|v| v.pos[2] < 50.0),
        "building at z=400 m must not have physics walls"
    );
}
