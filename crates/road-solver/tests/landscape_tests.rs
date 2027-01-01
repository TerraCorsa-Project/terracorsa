// SPDX-License-Identifier: AGPL-3.0-or-later

//! Paisaje desde la carretera: anillos de terreno, carreteras de decorado y cruces laterales
//! que se cierran con una valla en vez de acabar en seco.

use std::collections::{BTreeSet, HashSet};

use terracorsa_road_solver::{
    build_closure_barrier, build_decor_buildings, build_decor_roads,
    build_decor_roads_on_surface, emit_far_tile, emit_mid_tile, mid_step_for_area, plan_rings,
    plan_side_stubs, BuildingInput, DecorBuildingSettings, DecorRoadSettings, ElevationSolver,
    ElevationSolverConfig, HighwayKind, MeshData, MeshGenConfig, MeshGenerator, Point2, Reach,
    RingSettings, RoadGraph, RoadInput, RoadSurfaceType, SideStubs, StageWaypoint, SurfaceKind,
    TerrainSurfaceIndex, TrackMode, RALLY_CAP_M, RALLY_FULL_M, SIDE_STUB_MAX_M, SIDE_STUB_MIN_M,
};

/// La ruta de los escenarios de estas pruebas: el eje x entre 0 y 600 m.
fn route_reach() -> Reach {
    Reach::route(&[Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)])
}

fn road(id: u64, kind: HighwayKind, surface: RoadSurfaceType, pts: &[(f64, f64)]) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind,
        surface,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (0..pts.len() as u64).map(|i| id * 100 + i + 1).collect(),
        points: pts.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn contains(rect: [f64; 4], x: f64, z: f64) -> bool {
    x >= rect[0] - 1e-6 && x <= rect[2] + 1e-6 && z >= rect[1] - 1e-6 && z <= rect[3] + 1e-6
}

// --- Plan de anillos ----------------------------------------------------------------------

#[test]
fn rings_cover_the_whole_box_without_holes() {
    let cs = 400.0;
    let settings = RingSettings::new(cs);
    let box_rect = [-1650.0, -1500.0, 1800.0, 1710.0];
    // El pasillo coge unas celdas sueltas, algunas fuera de la caja.
    let corridor: BTreeSet<(i32, i32)> = [(0, 0), (1, 0), (1, 1), (-1, -1), (5, 5), (-6, 2)]
        .into_iter()
        .collect();
    let plan = plan_rings(box_rect, &corridor, &settings);

    // Cada punto de la caja cae en una celda del pasillo o en una del anillo 1.
    let mid: HashSet<(i32, i32)> = plan.mid_cells.iter().copied().collect();
    let mut checked = 0;
    let mut x = box_rect[0];
    while x <= box_rect[2] {
        let mut z = box_rect[1];
        while z <= box_rect[3] {
            let cell = ((x / cs).floor() as i32, (z / cs).floor() as i32);
            assert!(
                corridor.contains(&cell) || mid.contains(&cell),
                "hueco en ({x}, {z}), celda {cell:?}"
            );
            checked += 1;
            z += 37.0;
        }
        x += 37.0;
    }
    assert!(checked > 1000);

    // Las celdas fuera de la caja que ha cogido el pasillo también quedan dentro del
    // rectángulo interior, y el anillo 1 no repite ninguna del pasillo.
    for cell in &corridor {
        assert!(!mid.contains(cell), "{cell:?} está en los dos anillos");
        assert!(contains(
            plan.inner_rect,
            (f64::from(cell.0) + 0.5) * cs,
            (f64::from(cell.1) + 0.5) * cs
        ));
    }
    assert!(contains(plan.inner_rect, box_rect[0], box_rect[1]));
    assert!(contains(plan.inner_rect, box_rect[2], box_rect[3]));
}

#[test]
fn outer_ring_reaches_the_requested_distance_and_leaves_no_gap() {
    let mut settings = RingSettings::new(400.0);
    settings.outer_distance_m = 3_000.0;
    let box_rect = [0.0, 0.0, 3_200.0, 2_800.0];
    let plan = plan_rings(box_rect, &BTreeSet::new(), &settings);

    // Llega a 3 km del borde de la caja por los cuatro lados.
    assert!(plan.outer_rect[0] <= box_rect[0] - 3_000.0 + 1e-6);
    assert!(plan.outer_rect[1] <= box_rect[1] - 3_000.0 + 1e-6);
    assert!(plan.outer_rect[2] >= box_rect[2] + 3_000.0 - 1e-6);
    assert!(plan.outer_rect[3] >= box_rect[3] + 3_000.0 - 1e-6);

    // Ninguna loseta exterior pisa el rectángulo interior, ni pasa del límite exterior, y
    // ninguna es mayor que el máximo.
    for tile in &plan.far_tiles {
        let [x0, z0, x1, z1] = tile.rect;
        assert!(
            x1 - x0 <= settings.far_tile_max_m + 1e-6
                && z1 - z0 <= settings.far_tile_max_m + 1e-6
        );
        let overlaps_inner = x0 < plan.inner_rect[2] - 1e-6
            && x1 > plan.inner_rect[0] + 1e-6
            && z0 < plan.inner_rect[3] - 1e-6
            && z1 > plan.inner_rect[1] + 1e-6;
        assert!(!overlaps_inner, "la loseta {} pisa el anillo interior", tile.index);
        assert!(contains(plan.outer_rect, x0, z0) && contains(plan.outer_rect, x1, z1));
    }

    // Todo punto de la corona entre el interior y el exterior cae en alguna loseta.
    let mut x = plan.outer_rect[0] + 3.0;
    while x < plan.outer_rect[2] {
        let mut z = plan.outer_rect[1] + 3.0;
        while z < plan.outer_rect[3] {
            let inside_inner = contains(plan.inner_rect, x, z);
            let covered = plan.far_tiles.iter().any(|t| contains(t.rect, x, z));
            assert!(inside_inner || covered, "hueco en el anillo exterior ({x}, {z})");
            z += 91.0;
        }
        x += 91.0;
    }

    // Las claves de celda no chocan con las del pasillo.
    let keys: HashSet<(i32, i32)> = plan.far_tiles.iter().map(|t| t.cell()).collect();
    assert_eq!(keys.len(), plan.far_tiles.len());
    assert!(keys.iter().all(|&(cx, _)| cx >= 1_000_000));
}

#[test]
fn mid_ring_step_grows_with_the_area_inside_the_budget() {
    let small = mid_step_for_area(2.0e6);
    let big = mid_step_for_area(81.0e6);
    assert!((12.0..=20.0).contains(&small));
    assert!((12.0..=20.0).contains(&big));
    assert!(big > small);
    // A 81 km² la malla de 20 m no pasa del medio millón de triángulos.
    assert!(2.0 * 81.0e6 / (big * big) < 500_000.0);
}

#[test]
fn ring_tiles_follow_the_terrain_and_hang_a_skirt() {
    let ground = |x: f64, z: f64| 100.0 + 0.05 * x + 0.02 * z;
    let mid = emit_mid_tile((2, -1), 400.0, 16.0, &ground);
    assert_eq!(mid.name, "1GRASS_tile_2_-1");
    assert!(mid.is_physics);
    assert_eq!(mid.surface_kind, SurfaceKind::Grass);
    // Una loseta de 400 m a 16 m son 25x25 celdas: 1.250 triángulos más los faldones.
    assert!(mid.indices.len() / 3 >= 1_250);
    // La superficie sigue el terreno y hay vértices más bajos que el suelo (el faldón).
    let below = mid.vertices.iter().filter(|v| {
        let g = ground(f64::from(v.pos[0]), f64::from(v.pos[2]));
        f64::from(v.pos[1]) < g - 3.0
    });
    assert!(below.count() > 50);
    for v in &mid.vertices {
        let g = ground(f64::from(v.pos[0]), f64::from(v.pos[2])) as f32;
        assert!(v.pos[1] <= g + 0.01);
    }

    let plan = plan_rings([0.0, 0.0, 800.0, 800.0], &BTreeSet::new(), &RingSettings::new(400.0));
    let ring = plan.far_ring.as_ref().expect("anillo exterior");
    let far = emit_far_tile(&plan.far_tiles[0], ring, &ground);
    assert!(far.name.starts_with("LAND_far__tile_"));
    // El anillo exterior no es física: ni prefijo de superficie ni `is_physics`.
    assert!(!far.is_physics);
    assert!(!far.name.chars().next().unwrap().is_ascii_digit());
}

// --- Carreteras de decorado -------------------------------------------------------------

fn decor_scene() -> (RoadGraph, Vec<Point2>) {
    let roads = vec![
        road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (400.0, 0.0), (800.0, 0.0)]),
        // Una vía lejana que no es la ruta: decorado.
        road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(100.0, 600.0), (500.0, 650.0), (900.0, 700.0)]),
        road(3, HighwayKind::Track, RoadSurfaceType::Dirt, &[(100.0, -500.0), (500.0, -520.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let route = vec![Point2::new(0.0, 0.0), Point2::new(800.0, 0.0)];
    (graph, route)
}

#[test]
fn decor_roads_have_no_physics_no_surface_prefix_and_no_ai() {
    let (graph, route) = decor_scene();
    let main_edges: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    assert!(!main_edges.is_empty());
    let ground = |_: f64, _: f64| Some(100.0);
    let meshes = build_decor_roads(
        &graph,
        &main_edges,
        &SideStubs::default(),
        &route,
        &Reach::route(&route),
        &ground,
        &DecorRoadSettings::default(),
    );
    assert!(!meshes.is_empty(), "las dos vías lejanas tenían que dibujarse");
    for mesh in &meshes {
        // Sin física: AC solo trata como suelo lo que lleva `1ROAD_`, `1GRASS_`...
        assert!(!mesh.is_physics, "{} es física", mesh.name);
        assert!(mesh.name.starts_with("DECOR_road_"), "{}", mesh.name);
        assert!(!mesh.name.chars().next().unwrap().is_ascii_digit());
        // Superficie que no vale para la pista: hierba, que `IS_VALID_TRACK=0`.
        assert_eq!(mesh.surface_kind, SurfaceKind::Grass, "{}", mesh.name);
        // La cinta se apoya en el terreno, ligeramente por encima (4 cm).
        for v in &mesh.vertices {
            assert!((v.pos[1] - 100.04).abs() < 0.01);
        }
    }
    // Hay asfalto y tierra, cada uno con su aspecto.
    let materials: HashSet<_> = meshes.iter().map(|m| m.mesh_material).collect();
    assert!(materials.len() >= 2);
    // La ruta no se duplica: nada de la cinta cae sobre el eje de la ruta.
    for mesh in &meshes {
        for v in &mesh.vertices {
            assert!(v.pos[2].abs() > 12.0, "cinta sobre la ruta en z={}", v.pos[2]);
        }
    }
}

#[test]
fn decor_roads_generate_no_ai_line_in_the_scene() {
    // La línea de IA sale solo de la ruta: las vías de decorado no entran en `generate`.
    let (graph, _) = decor_scene();
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 1.0)),
                StageWaypoint::Coord(Point2::new(798.0, 1.0)),
            ],
            split_count: 2,
        })
        .expect("ruta");
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .generate(&graph, &solved, &elevations, &flat, &[]);
    let last = scene.ai_fast_lane.last().expect("la IA va por la ruta");
    assert!(last.pos[0] > 700.0);
    for p in &scene.ai_fast_lane {
        assert!(p.pos[2].abs() < 20.0, "la IA se sale de la ruta en z={}", p.pos[2]);
    }
}

// --- Ramales laterales ---------------------------------------------------------------------

fn crossing_scene() -> (RoadGraph, SolvedTrackFixture) {
    let main = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (300.0, 0.0), (600.0, 0.0)]);
    // Una calle que cruza la ruta en el nodo del medio y sigue 600 m a cada lado.
    let mut south = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(300.0, 0.0), (300.0, -300.0), (300.0, -600.0)]);
    south.node_ids = vec![102, 21, 22];
    let mut main = main;
    main.node_ids = vec![101, 102, 103];
    let graph = RoadGraph::from_roads(&[main, south]).expect("grafo");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 1.0)),
                StageWaypoint::Coord(Point2::new(598.0, 1.0)),
            ],
            split_count: 2,
        })
        .expect("ruta");
    let main_edges: HashSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
    (graph, SolvedTrackFixture { solved, main_edges })
}

struct SolvedTrackFixture {
    solved: terracorsa_road_solver::SolvedTrack,
    main_edges: HashSet<usize>,
}

fn distance_to_route(x: f64, z: f64) -> f64 {
    // La ruta de la escena es el eje x entre 0 y 600.
    let cx = x.clamp(0.0, 600.0);
    ((x - cx).powi(2) + z.powi(2)).sqrt()
}

#[test]
fn a_side_road_goes_on_well_past_the_junction_and_ends_in_a_barrier() {
    let (graph, fixture) = crossing_scene();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");

    let stubs = plan_side_stubs(&graph, &fixture.main_edges, &elevations, &route_reach());
    assert_eq!(stubs.barriers.len(), 1, "un ramal, una valla");
    let barrier = &stubs.barriers[0];
    let reach = distance_to_route(barrier.pos.x, barrier.pos.z);
    // Una carretera que sigue se corta más lejos que una calle: fuera del cruce, a unos 60 m.
    assert!(
        (SIDE_STUB_MAX_M..=70.0).contains(&reach),
        "el ramal mide {reach} m"
    );
    // Mira hacia fuera de la ruta (hacia el sur, z negativa).
    assert!(barrier.outward.z < -0.9);

    // La escena dibuja ese ramal y la valla, y nada más allá.
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &fixture.solved,
        &elevations,
        &flat,
        &[],
    );
    let meshes: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    // The fence that closes the cut branch, and not the one the guidance plans for the mouth of
    // the arm, which is another barrier and stands beside the junction.
    let fences: Vec<_> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL_barrier_") && !m.name.contains("_arm_"))
        .collect();
    assert_eq!(fences.len(), 1);
    let branch_far = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_branch_"))
        .flat_map(|m| m.vertices.iter())
        .map(|v| distance_to_route(f64::from(v.pos[0]), f64::from(v.pos[2])))
        .fold(0.0_f64, f64::max);
    assert!(branch_far >= 30.0, "el ramal es demasiado corto: {branch_far} m");
    assert!(branch_far <= 70.0, "el ramal pasa de 70 m: {branch_far} m");
    // La valla cierra el ramal: está en el último metro de calzada.
    let fence_far = fences[0]
        .vertices
        .iter()
        .map(|v| distance_to_route(f64::from(v.pos[0]), f64::from(v.pos[2])))
        .fold(0.0_f64, f64::max);
    assert!((fence_far - branch_far).abs() < 1.5);
    assert!(fences[0].is_physics);
}

#[test]
fn the_barrier_of_a_cut_branch_is_perpendicular_and_stays_off_the_route_platform() {
    let (graph, fixture) = crossing_scene();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let stubs = plan_side_stubs(&graph, &fixture.main_edges, &elevations, &route_reach());
    assert_eq!(stubs.barriers.len(), 1, "un ramal, una valla");
    let barrier = &stubs.barriers[0];
    let mesh = build_closure_barrier("1WALL_barrier_0", barrier);

    // Crossways to the branch: the board looks straight down the street it closes.
    assert!(
        barrier.outward.z < -0.99 && barrier.outward.x.abs() < 0.05,
        "la valla no es perpendicular al ramal: {:?}",
        barrier.outward
    );
    // Centred on the axis of the branch (x = 300): not straddling one of its verges.
    let off_axis = barrier.pos.x - 300.0;
    assert!(
        off_axis.abs() < 0.05,
        "la valla está descabalgada del ramal: {off_axis:.2} m"
    );
    // Inside the branch, well past the mouth of the junction.
    let reach = distance_to_route(barrier.pos.x, barrier.pos.z);
    assert!(
        reach >= SIDE_STUB_MIN_M - 1.0,
        "la valla queda pegada al cruce: {reach:.1} m"
    );
    // The board covers the 6 m carriageway of the branch plus 0.4 m of verge on each side.
    let half_span = mesh
        .vertices
        .iter()
        .map(|v| (f64::from(v.pos[0]) - 300.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        (half_span - (3.0 + 0.4)).abs() < 0.05,
        "el tablón no cubre la calzada del ramal: {half_span:.2} m a cada lado"
    );
    // And no part of it reaches the platform of the route (3 m of firme plus its shoulder).
    let nearest = mesh
        .vertices
        .iter()
        .map(|v| distance_to_route(f64::from(v.pos[0]), f64::from(v.pos[2])))
        .fold(f64::MAX, f64::min);
    assert!(
        nearest >= 3.0 + 0.85,
        "la valla pisa la plataforma de la ruta: {nearest:.2} m del eje"
    );
}

#[test]
fn a_side_street_shorter_than_a_stub_gets_no_barrier_on_the_platform() {
    // A side street that ends 9 m from the route cannot be closed with a fence where it joins:
    // the fence would stand on the junction platform. It is drawn whole and left open instead.
    let main = road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(0.0, 0.0), (300.0, 0.0), (600.0, 0.0)],
    );
    let mut side = road(
        2,
        HighwayKind::Tertiary,
        RoadSurfaceType::Asphalt,
        &[(300.0, 0.0), (300.0, -9.0)],
    );
    side.node_ids = vec![102, 21];
    let mut main = main;
    main.node_ids = vec![101, 102, 103];
    let graph = RoadGraph::from_roads(&[main, side]).expect("grafo");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 1.0)),
                StageWaypoint::Coord(Point2::new(598.0, 1.0)),
            ],
            split_count: 2,
        })
        .expect("ruta");
    let main_edges: HashSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let stubs = plan_side_stubs(&graph, &main_edges, &elevations, &route_reach());
    assert!(
        stubs.barriers.is_empty(),
        "una calle que acaba en el cruce no se cierra con valla encima de la plataforma"
    );
    assert!(
        stubs.trims.is_empty(),
        "la calle se dibuja entera, sin recortar"
    );
}

#[test]
fn the_barrier_is_as_wide_as_the_road_and_striped() {
    let (graph, fixture) = crossing_scene();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let stubs = plan_side_stubs(&graph, &fixture.main_edges, &elevations, &route_reach());
    let mesh = build_closure_barrier("1WALL_barrier_0", &stubs.barriers[0]);
    let xs: Vec<f32> = mesh.vertices.iter().map(|v| v.pos[0]).collect();
    let width = xs.iter().cloned().fold(f32::MIN, f32::max) - xs.iter().cloned().fold(f32::MAX, f32::min);
    assert!(width >= stubs.barriers[0].width_m, "la valla no cubre la calzada: {width}");
    assert_eq!(mesh.mesh_material, terracorsa_road_solver::MeshMaterial::Kerb);
    let height = mesh.vertices.iter().map(|v| v.pos[1]).fold(f32::MIN, f32::max) - 100.0;
    assert!((1.0..1.6).contains(&height));
}

#[test]
fn the_rest_of_a_cut_branch_is_drawn_as_decor_behind_the_barrier() {
    let (graph, fixture) = crossing_scene();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let stubs = plan_side_stubs(&graph, &fixture.main_edges, &elevations, &route_reach());
    let mut skip = fixture.main_edges.clone();
    skip.extend(stubs.edges.iter().copied().filter(|e| !stubs.trims.contains_key(e)));
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let ground = |_: f64, _: f64| Some(100.0);
    let meshes = build_decor_roads(
        &graph,
        &skip,
        &stubs,
        &route,
        &route_reach(),
        &ground,
        &DecorRoadSettings::default(),
    );
    assert!(!meshes.is_empty());
    let nearest = meshes
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| distance_to_route(f64::from(v.pos[0]), f64::from(v.pos[2])))
        .fold(f64::MAX, f64::min);
    let barrier_reach = distance_to_route(stubs.barriers[0].pos.x, stubs.barriers[0].pos.z);
    assert!(
        nearest >= barrier_reach - 8.5,
        "el decorado empieza antes de la valla: {nearest} frente a {barrier_reach}"
    );
}

#[test]
fn a_decor_road_on_a_hillside_gets_a_level_bench_instead_of_lying_on_the_slope() {
    // A hillside at 90 % across z with a gentle 8 % along x: 18 m of relief over the width of the
    // road, which a ribbon lying on the slope reads as a bank of earth over one edge and a hole
    // beside the other.
    let terrain = |x: f64, z: f64| 100.0 + 0.9 * (z - 200.0) + 0.08 * (x - 200.0);
    let mid_tile = emit_mid_tile((0, 0), 400.0, 12.0, &terrain);
    let surface = TerrainSurfaceIndex::from_meshes([&mid_tile]);

    let roads = vec![
        road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(20.0, 40.0), (380.0, 40.0)]),
        road(2, HighwayKind::Unclassified, RoadSurfaceType::Asphalt, &[(20.0, 300.0), (380.0, 300.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    let route = vec![Point2::new(20.0, 40.0), Point2::new(380.0, 40.0)];

    let meshes = build_decor_roads_on_surface(
        &graph,
        &main_edges,
        &SideStubs::default(),
        &route,
        &Reach::everything(),
        &surface,
        &DecorRoadSettings::default(),
    );
    let names: Vec<&str> = meshes.iter().map(|m| m.name.as_str()).collect();
    assert!(names.iter().any(|n| n.starts_with("1ROAD_decor_")), "{names:?}");
    assert!(
        names.iter().any(|n| n.contains("decor_bench")),
        "the ribbon of a hillside comes with its bench: {names:?}"
    );
    let pavement: Vec<&MeshData> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .collect();
    let bench: Vec<&MeshData> = meshes
        .iter()
        .filter(|m| m.name.contains("decor_bench"))
        .collect();
    // Every triangle of the bench takes a patch of the picture, not a line of it.
    for mesh in &bench {
        for t in mesh.indices.as_chunks::<3>().0 {
            let [a, b, c] = [0, 1, 2].map(|k| &mesh.vertices[t[k] as usize]);
            let side = |u: &[f32; 3], v: &[f32; 3]| [v[0] - u[0], v[2] - u[2]];
            let (e, f) = (side(&a.pos, &b.pos), side(&a.pos, &c.pos));
            let plan = e[0] * f[1] - e[1] * f[0];
            let (s, q) = (
                [b.uv[0] - a.uv[0], b.uv[1] - a.uv[1]],
                [c.uv[0] - a.uv[0], c.uv[1] - a.uv[1]],
            );
            let picture = s[0] * q[1] - s[1] * q[0];
            assert!(
                (picture - plan / 16.0).abs() <= 0.01 + plan.abs() * 0.001,
                "bench picture {picture} over {plan} m2 of plan"
            );
        }
    }
    // The bench is the ground beside the road, so it is read as ground, with the terrain.
    let ground = TerrainSurfaceIndex::from_meshes(bench.iter().copied());

    let half = 3.0;
    let vertices: Vec<(f64, f64, f64)> = pavement
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| (f64::from(v.pos[0]), f64::from(v.pos[2]), f64::from(v.pos[1])))
        .collect();
    let edge = |z: f64| -> Vec<(f64, f64)> {
        vertices
            .iter()
            .filter(|(_, vz, _)| (vz - z).abs() <= 0.3)
            .map(|(vx, _, vy)| (*vx, *vy))
            .collect()
    };
    let (up, down) = (edge(300.0 + half), edge(300.0 - half));
    let mut checked = 0usize;
    for (x, up_y) in &up {
        // The two sides of one cross-section, not two stretches of the way.
        let Some((_, down_y)) = down.iter().find(|(ox, _)| (ox - x).abs() <= 0.02) else {
            continue;
        };
        // Level across: the platform is a shelf, not a band following the slope.
        assert!(
            (up_y - down_y).abs() <= 0.05,
            "the pavement is not level at x = {x}: {up_y:.2} against {down_y:.2}"
        );
        // And it stands on the hillside, not in it: both edges are at or over their ground.
        assert!(
            down_y + 0.01 >= terrain(*x, 300.0 - half),
            "the downhill edge sinks into the slope at x = {x}"
        );
        // The ground a metre beside an edge is the verge's, within what the audit allows there.
        for (z, near) in [
            (300.0 + half + 1.0, *up_y),
            (300.0 - half - 1.0, *down_y),
        ] {
            let at = ground
                .height_at(*x, z)
                .or_else(|| surface.height_at(*x, z))
                .expect("ground beside the ribbon");
            assert!(
                (at - near).abs() <= 0.45,
                "a metre off the edge at ({x}, {z}) the ground is {at:.2}, the edge {near:.2}"
            );
        }
        checked += 1;
    }
    assert!(checked >= 4, "only {checked} stretches checked");
}

#[test]
fn a_decor_road_on_flat_ground_stays_on_the_ground() {
    let terrain = |_: f64, _: f64| 100.0;
    let mid_tile = emit_mid_tile((0, 0), 400.0, 12.0, &terrain);
    let surface = TerrainSurfaceIndex::from_meshes([&mid_tile]);
    let roads = vec![
        road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(20.0, 40.0), (380.0, 40.0)]),
        road(2, HighwayKind::Unclassified, RoadSurfaceType::Asphalt, &[(20.0, 300.0), (380.0, 300.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    let route = vec![Point2::new(20.0, 40.0), Point2::new(380.0, 40.0)];
    let meshes = build_decor_roads_on_surface(
        &graph,
        &main_edges,
        &SideStubs::default(),
        &route,
        &Reach::everything(),
        &surface,
        &DecorRoadSettings::default(),
    );
    let mut checked = 0usize;
    for mesh in &meshes {
        for v in &mesh.vertices {
            let dy = f64::from(v.pos[1]) - 100.0;
            assert!(
                (0.03..=0.05).contains(&dy),
                "on flat ground every vertex of the ribbon and its bench sits on the ground: {dy:.3} m at ({}, {})",
                v.pos[0],
                v.pos[2]
            );
            checked += 1;
        }
    }
    assert!(checked > 100);
}

/// The core owns the ground of its own roads: its verge, its ditch and the talus of its own
/// cuttings are drawn from the section of those roads. The bench of a ribbon stops at that ground.
#[test]
fn a_bench_stops_at_the_ground_the_core_builds_beside_its_own_roads() {
    // A 90 % hillside with the route on it, and a decor way parallel to the route and 27 m up the
    // slope: every ring of the face that leans towards the route would lie over the ground of the
    // route's own cutting, and the face on the other side is clear of it.
    let terrain = |_: f64, z: f64| 100.0 + 0.9 * (z - 200.0);
    let mid_tile = emit_mid_tile((0, 0), 400.0, 12.0, &terrain);
    let surface = TerrainSurfaceIndex::from_meshes([&mid_tile]);
    let roads = vec![
        road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(20.0, 240.0), (380.0, 240.0)]),
        road(2, HighwayKind::Unclassified, RoadSurfaceType::Asphalt, &[(20.0, 267.0), (380.0, 267.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    let route = vec![Point2::new(20.0, 240.0), Point2::new(380.0, 240.0)];
    let meshes = build_decor_roads_on_surface(
        &graph,
        &main_edges,
        &SideStubs::default(),
        &route,
        &Reach::everything(),
        &surface,
        &DecorRoadSettings::default(),
    );
    let bench: Vec<&MeshData> = meshes
        .iter()
        .filter(|m| m.name.contains("decor_bench"))
        .collect();
    assert!(!bench.is_empty(), "the ribbon of a hillside keeps its bench");
    let mut far = 0usize;
    let mut near = 0usize;
    let (mut lip_min, mut lip_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for v in bench.iter().flat_map(|m| m.vertices.iter()) {
        let out = (f64::from(v.pos[2]) - 240.0).abs();
        if f64::from(v.pos[2]) < 265.0 {
            near += 1;
            let d = 267.0 - f64::from(v.pos[2]);
            lip_min = lip_min.min(d);
            lip_max = lip_max.max(d);
        }
        assert!(
            out >= 22.0,
            "the bench stands {out:.1} m from the route's centre line, on the ground of its own cut"
        );
        if out > 30.0 {
            far += 1;
        }
    }
    assert!(
        far > 0,
        "past the core's ground the bench of the ribbon is still drawn"
    );
    // The lip of the ribbon is not the core's: the ground of the first metre beside the paving is
    // held at the level of that paving, so the face keeps its first step there and stops.
    assert!(
        near > 0,
        "the lip of the ribbon still holds the ground beside its own edge"
    );
    assert!(
        lip_max - lip_min <= 1.2,
        "the face has to stop at its lip and not run {} m out over the cut",
        lip_max - lip_min
    );
}

/// The core paves every way inside the full band of a stage, not only the route and its branches:
/// that paving is the core's ground too, and the bench of a ribbon that runs beside it stops there.
#[test]
fn a_bench_stops_at_the_paving_the_core_lays_on_another_way_of_the_band() {
    // The route along z = 0, a way at z = 140 which is inside the full band (150 m) and so paved by
    // the core, and a ribbon at z = 160 which is outside it: the face of the ribbon leaning towards
    // the paved way would land on that way's own ground, and the far side is clear of it.
    let terrain = |_: f64, z: f64| 100.0 - 0.5 * (z - 140.0);
    let mid_tile = emit_mid_tile((0, 0), 400.0, 12.0, &terrain);
    let surface = TerrainSurfaceIndex::from_meshes([&mid_tile]);
    let roads = vec![
        road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(20.0, 0.0), (380.0, 0.0)]),
        road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(20.0, 140.0), (380.0, 140.0)]),
        road(3, HighwayKind::Unclassified, RoadSurfaceType::Asphalt, &[(20.0, 160.0), (380.0, 160.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    let route = vec![Point2::new(20.0, 0.0), Point2::new(380.0, 0.0)];
    let settings = DecorRoadSettings {
        full_band_paved: true,
        ..DecorRoadSettings::default()
    };
    let meshes = build_decor_roads_on_surface(
        &graph,
        &main_edges,
        &SideStubs::default(),
        &route,
        &Reach::route(&route),
        &surface,
        &settings,
    );
    let bench: Vec<&MeshData> = meshes
        .iter()
        .filter(|m| m.name.contains("decor_bench"))
        .collect();
    assert!(!bench.is_empty(), "the ribbon outside the band keeps its bench");
    let mut far = 0usize;
    for v in bench.iter().flat_map(|m| m.vertices.iter()) {
        let z = f64::from(v.pos[2]);
        assert!(
            z >= 155.0,
            "the bench reaches z = {z:.1}, over the ground the core paves at z = 140"
        );
        if z > 166.0 {
            far += 1;
        }
    }
    assert!(
        far > 0,
        "the far side of the ribbon keeps its bank: the paved way is only on one side"
    );
}

#[test]
fn decor_buildings_sit_on_terrain_near_major_roads_without_duplicating_corridor() {
    let slope = |x: f64, z: f64| 100.0 + 0.04 * x + 0.03 * z;
    let mid_tile = emit_mid_tile((0, 0), 400.0, 20.0, &slope);
    let surface = TerrainSurfaceIndex::from_meshes([&mid_tile]);

    let roads = [
        road(1, HighwayKind::Primary, RoadSurfaceType::Asphalt, &[(20.0, 40.0), (380.0, 40.0)]),
        road(
            2,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            &[(40.0, 220.0), (200.0, 220.0), (360.0, 220.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> =
        graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(20.0, 40.0), Point2::new(380.0, 40.0)];

    let rect = |cx: f64, cz: f64, hw: f64, hd: f64| {
        vec![
            Point2::new(cx - hw, cz - hd),
            Point2::new(cx + hw, cz - hd),
            Point2::new(cx + hw, cz + hd),
            Point2::new(cx - hw, cz + hd),
        ]
    };
    let buildings = vec![
        // Already emitted in corridor -> must NOT duplicate
        BuildingInput {
            id: 101,
            polygon: rect(150.0, 250.0, 8.0, 6.0),
            height_m: 7.0,
            levels: None,
            kind: None,
            ..BuildingInput::default()
        },
        // Near major decor road -> MUST emit
        BuildingInput {
            id: 102,
            polygon: rect(200.0, 260.0, 10.0, 7.0),
            height_m: 8.0,
            levels: None,
            kind: Some("house".into()),
            ..BuildingInput::default()
        },
        // Too close to main route -> skipped
        BuildingInput {
            id: 103,
            polygon: rect(150.0, 45.0, 6.0, 5.0),
            height_m: 6.0,
            levels: None,
            kind: None,
            ..BuildingInput::default()
        },
        // Too far from any major decor road -> skipped
        BuildingInput {
            id: 104,
            polygon: rect(50.0, 395.0, 6.0, 5.0),
            height_m: 6.0,
            levels: None,
            kind: None,
            ..BuildingInput::default()
        },
    ];
    let already = HashSet::from([101]);
    let settings = DecorBuildingSettings {
        search_radius_m: 80.0,
        ..DecorBuildingSettings::default()
    };
    let meshes = build_decor_buildings(
        &graph,
        &main_edges,
        &route,
        &buildings,
        &already,
        &surface,
        &settings,
    );
    // Only building 102 should be emitted: 1 wall mesh (8 tris) + 1 roof mesh (4 tris) = 12 tris.
    let wall_meshes: Vec<&MeshData> =
        meshes.iter().filter(|m| m.name.starts_with("DECOR_bldg_wall_")).collect();
    let roof_meshes: Vec<&MeshData> =
        meshes.iter().filter(|m| m.name.starts_with("DECOR_bldg_roof_")).collect();
    assert_eq!(wall_meshes.len(), 1);
    assert_eq!(roof_meshes.len(), 1);
    assert_eq!(wall_meshes[0].indices.len() / 3, 8);
    assert_eq!(roof_meshes[0].indices.len() / 3, 4);
    assert!(!wall_meshes[0].is_physics);
    assert!(!roof_meshes[0].is_physics);
    // Wall basement sits below ground so it never floats on the slope.
    let min_y = wall_meshes[0]
        .vertices
        .iter()
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::INFINITY, f64::min);
    let ground_c = surface.height_at(200.0, 260.0).unwrap();
    assert!(min_y < ground_c, "min_y={min_y:.2} >= ground={ground_c:.2}");
}

#[test]
fn mid_ring_on_eight_meter_hillside_clears_the_road_platform() {
    use terracorsa_road_solver::landscape::{ClearedTerrain, RoadPlatformClearance};
    use terracorsa_road_solver::Point3;

    // 8 m hillside rising smoothly from 100 m at z >= -14 m up to 108 m at z <= -22 m, crossed by
    // a flat road along z = -20 m inside cell (-1, -1).
    let hillside = |_x: f64, z: f64| -> f64 {
        if z >= -14.0 {
            100.0
        } else {
            let t = ((-z - 14.0) / 8.0).clamp(0.0, 1.0);
            let smooth = t * t * (3.0 - 2.0 * t);
            100.0 + 8.0 * smooth
        }
    };
    let centerline = [
        Point3::new(-100.0, 100.0, -20.0),
        Point3::new(100.0, 100.0, -20.0),
    ];
    let clearance = RoadPlatformClearance::from_roads(&[(&centerline, 3.0)], 4.0);
    let cleared = ClearedTerrain::new(&hillside, &clearance);

    let raw_mid = emit_mid_tile((-1, -1), 200.0, 20.0, &hillside);
    let safe_mid = emit_mid_tile((-1, -1), 200.0, 20.0, &cleared);

    // Without clearance, the middle ring climbs onto the 8 m cut right over the road centerline.
    let raw_platform_max = raw_mid
        .vertices
        .iter()
        .filter(|v| (v.pos[2] + 20.0).abs() <= 3.5 && (-80.0..=-5.0).contains(&v.pos[0]))
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(raw_platform_max > 104.0, "sin holgura debería subir sobre el talud");

    let safe_platform_max = safe_mid
        .vertices
        .iter()
        .filter(|v| (v.pos[2] + 20.0).abs() <= 4.0 && (-90.0..=-1.0).contains(&v.pos[0]))
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        safe_platform_max <= 99.95,
        "el anillo medio con holgura no puede superar la plataforma ({safe_platform_max:.2} m)"
    );
}

#[test]
fn short_y_link_between_route_nodes_never_places_a_barrier_on_the_route() {
    // Sintético en Y: un enlace corto de ~26 m entre dos nodos de la ruta (100 y 102)
    // y un enlace paralelo más largo (~55 m) que vuelve a la ruta, más un ramal abierto.
    let main_w = 6.0_f64;
    let roads = vec![
        RoadInput {
            id: 1,
            name: Some("Main".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(main_w as f32),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2, 3, 4, 5],
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(100.0, 0.0),
                Point2::new(125.0, 0.0),
                Point2::new(180.0, 0.0),
                Point2::new(320.0, 0.0),
            ],
        },
        // Short 26 m Y-link connecting node 2 and node 3 directly beside main.
        RoadInput {
            id: 2,
            name: Some("ShortLink".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: Some(4.5),
            oneway: true,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 3],
            points: vec![Point2::new(100.0, 0.0), Point2::new(125.0, 0.0)],
        },
        // 56 m acute slip ramp returning to route at node 4 (within `target_budget + 30 m`,
        // cut at ~38 m would sit only ~3 m from main centerline if cut!).
        RoadInput {
            id: 3,
            name: Some("SlipLink".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: Some(4.5),
            oneway: true,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![3, 20, 4],
            points: vec![
                Point2::new(125.0, 0.0),
                Point2::new(152.5, 3.0),
                Point2::new(180.0, 0.0),
            ],
        },
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(310.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let main_edges: HashSet<usize> = solved
        .route_steps
        .iter()
        .map(|s| s.edge_idx)
        .collect();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let stubs = plan_side_stubs(&graph, &main_edges, &elevations, &route_reach());

    let min_allowed = main_w * 0.5 + 1.5;
    for b in &stubs.barriers {
        let forward = b.outward.normalized();
        let right = Point2::new(-forward.z, forward.x);
        let half = f64::from(b.width_m) * 0.5 + 0.4;
        for pt in [
            b.pos.xz(),
            b.pos.xz() - right.scale(half),
            b.pos.xz() + right.scale(half),
        ] {
            // Route runs along z = 0 for x in 0..320.
            let dist = if pt.x < 0.0 {
                pt.dist(Point2::new(0.0, 0.0))
            } else if pt.x > 320.0 {
                pt.dist(Point2::new(320.0, 0.0))
            } else {
                pt.z.abs()
            };
            assert!(
                dist >= min_allowed,
                "barrier placed too close to route centerline: {dist:.2} m < {min_allowed:.2} m at {pt:?}"
            );
        }
    }
    assert!(
        stubs.barriers.is_empty(),
        "links returning to route should omit barriers instead of cutting onto the route: {:?}",
        stubs.barriers
    );
}

#[test]
fn acute_diverging_branch_pushes_barrier_past_side_stub_max_until_clear() {
    // Un ramal abierto que sale a ~8 grados del eje: a 40 m todavía está a ~5.6 m? Con sin(7°)
    // a 35 m está a 4.2 m (< half_w 3.5 + 1.5 = 5.0 m), pero a 60 m ya alcanza ~7.3 m y cabe.
    let main_w = 7.0_f64;
    let roads = vec![
        RoadInput {
            id: 1,
            name: Some("Main".to_string()),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(main_w as f32),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2, 3],
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(100.0, 0.0),
                Point2::new(300.0, 0.0),
            ],
        },
        RoadInput {
            id: 2,
            name: Some("AcuteBranch".to_string()),
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(5.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 10],
            points: vec![Point2::new(100.0, 0.0), Point2::new(220.0, 14.5)],
        },
    ];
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
    let main_edges: HashSet<usize> = solved
        .route_steps
        .iter()
        .map(|s| s.edge_idx)
        .collect();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let stubs = plan_side_stubs(&graph, &main_edges, &elevations, &route_reach());

    assert_eq!(stubs.barriers.len(), 1, "expected extended barrier on open acute branch");
    let b = &stubs.barriers[0];
    let min_allowed = main_w * 0.5 + 1.5;
    let forward = b.outward.normalized();
    let right = Point2::new(-forward.z, forward.x);
    let half = f64::from(b.width_m) * 0.5 + 0.4;
    for pt in [
        b.pos.xz(),
        b.pos.xz() - right.scale(half),
        b.pos.xz() + right.scale(half),
    ] {
        assert!(
            pt.z.abs() >= min_allowed,
            "extended barrier end/center {} m inside route (< {min_allowed} m)",
            pt.z.abs()
        );
    }
    let reach = b.pos.xz().dist(Point2::new(100.0, 0.0));
    assert!(
        reach <= SIDE_STUB_MAX_M + 30.0 + 1e-6,
        "barrier exceeded extension cap: {reach:.1} m"
    );
}

/// Una vía que se bifurca a pocos metros de la ruta sigue por cada rama, y cada rama se cierra
/// con su propia valla ya dentro de ella, no sobre la plataforma del cruce.
#[test]
fn a_branch_that_forks_inside_the_junction_closes_each_arm_with_its_own_barrier() {
    let input = |id: u64, kind: HighwayKind, nodes: Vec<u64>, pts: &[(f64, f64)]| RoadInput {
        id,
        name: None,
        kind,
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
    let roads = vec![
        input(1, HighwayKind::Primary, vec![1, 2, 3], &[(0.0, 0.0), (150.0, 0.0), (300.0, 0.0)]),
        // Sale de la ruta y a 10 m se abre en dos ramas de 90 m.
        input(2, HighwayKind::Tertiary, vec![2, 10], &[(150.0, 0.0), (150.0, -10.0)]),
        input(3, HighwayKind::Tertiary, vec![10, 11], &[(150.0, -10.0), (90.0, -80.0)]),
        input(4, HighwayKind::Tertiary, vec![10, 12], &[(150.0, -10.0), (210.0, -80.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let main_edges: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("alturas");
    let stubs = plan_side_stubs(&graph, &main_edges, &elevations, &route_reach());

    assert_eq!(stubs.barriers.len(), 2, "una valla por rama: {:?}", stubs.barriers);
    for b in &stubs.barriers {
        assert!(b.pos.z.abs() >= 25.0, "valla demasiado cerca de la ruta: {:?}", b.pos);
    }
    for way in [2, 3, 4] {
        assert!(
            stubs.edges.iter().any(|&e| graph.edges[e].way_id == way),
            "la vía {way} no se dibuja"
        );
    }
}

// --- Las tres bandas: completa, rebajada y fuera de alcance --------------------------------

/// La cinta de una vía es drivable dentro del tope y solo decorado más allá: la banda rebajada
/// se puede conducir con la colisión del suelo de debajo, la de fuera no.
#[test]
fn a_ribbon_is_drivable_inside_the_cap_and_only_decor_beyond_it() {
    // Ruta por el eje x (0..600). Una vía paralela dentro de la banda completa, otra en la
    // rebajada y otra más allá del tope.
    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    let near = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(0.0, 60.0), (600.0, 60.0)]);
    let middle = road(3, HighwayKind::Tertiary, RoadSurfaceType::Dirt, &[(0.0, 300.0), (600.0, 300.0)]);
    let far = road(4, HighwayKind::Tertiary, RoadSurfaceType::Dirt, &[(0.0, 500.0), (600.0, 500.0)]);
    let graph = RoadGraph::from_roads(&[route_road, near, middle, far]).expect("grafo");
    let skip: HashSet<usize> = graph
        .edges
        .iter()
        .filter(|e| e.way_id == 1)
        .map(|e| e.idx)
        .collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let ground = |_: f64, _: f64| Some(100.0);
    let meshes = build_decor_roads(
        &graph,
        &skip,
        &SideStubs::default(),
        &route,
        &Reach::route(&route),
        &ground,
        &DecorRoadSettings::default(),
    );

    let at = |z: f64| {
        move |m: &&MeshData| {
            m.vertices
                .iter()
                .any(|v| (f64::from(v.pos[2]) - z).abs() < 5.0)
        }
    };
    let drawn = |z: f64| -> Vec<&MeshData> {
        meshes.iter().filter(|m| at(z)(m)).collect()
    };
    let near = drawn(60.0);
    let middle = drawn(300.0);
    let far = drawn(500.0);
    // The way inside the FULL band is the core's roadway: no ribbon lies over it.
    assert!(near.is_empty(), "la vía cercana ya es calzada del núcleo");
    assert!(!middle.is_empty(), "la vía de la banda rebajada se dibuja");
    assert!(!far.is_empty(), "la vía de más allá del tope se dibuja");
    // Dentro del tope la cinta es calzada con colisión, con el prefijo de su superficie.
    for mesh in near.iter().chain(middle.iter()) {
        assert!(
            mesh.name.starts_with("1ROAD_") || mesh.name.starts_with("1DIRT_"),
            "dentro del tope la cinta es calzada: {}",
            mesh.name
        );
        assert!(mesh.is_physics, "{} no tiene colisión", mesh.name);
    }
    assert!(
        RALLY_FULL_M < 300.0 && 300.0 < RALLY_CAP_M,
        "la vía del medio tiene que caer en la banda rebajada"
    );
    // Más allá del tope, decorado sin colisión.
    for mesh in &far {
        assert!(
            mesh.name.starts_with("DECOR_road_"),
            "fuera del tope sigue siendo decorado: {}",
            mesh.name
        );
        assert!(!mesh.is_physics, "{} no debería tener colisión", mesh.name);
    }
}

/// A two-tile corridor with a curved hillside, a widened road embankment verge near the edge,
/// and a river crossing into the middle ring: with [`CoreSeam`] and clipped water bands, every
/// 2 m sample along the shared border stays within 2 cm (and fails > 0.5 m without the seam).
#[test]
fn two_tile_corridor_and_mid_ring_seam_matches_within_two_centimetres() {
    use terracorsa_road_solver::landscape::{
        emit_mid_tile_with_water_and_seam, ClearedTerrain, RoadPlatformClearance,
    };
    use terracorsa_road_solver::surface::{
        heights::{adapt_verges, HeightConfig},
        mesh::MeshConfig,
        output::{core_tile_with_lines, CoreSeam, PavedSurface},
        plan::{build_plan, PlanConfig, PlanWay},
    };
    use terracorsa_road_solver::{
        TerrainSampler, VergeConfig, WaterBand, WaterInput, WaterPlan, WaterwayInput, WaterwayKind,
    };

    struct HillTerrain;
    impl TerrainSampler for HillTerrain {
        fn sample_height(&self, x: f64, z: f64) -> f64 {
            100.0 + 4.0 * (x / 22.0).sin() + 3.0 * (z / 17.0).cos()
        }
    }

    let hill = HillTerrain;
    let cs = 200.0;
    let mid_step = 18.0;

    let mut way = PlanWay {
        points: vec![[-20.0, 100.0], [190.0, 192.0], [420.0, 110.0]],
        heights: vec![106.0, 108.0, 105.0],
        footpath: false,
        kind: HighwayKind::Secondary,
        oneway: false,
        bridge: false,
        material: terracorsa_road_solver::MeshMaterial::Asphalt,
        on_route: true,
        carriageway_m: 6.0,
        shoulder_m: 1.0,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    };
    adapt_verges(std::slice::from_mut(&mut way), &hill, &VergeConfig::default());
    let ways = [way];
    let plan = build_plan(&ways, &PlanConfig::default());

    let water_input = WaterInput {
        waterways: vec![WaterwayInput {
            id: 1,
            kind: WaterwayKind::Stream,
            width_m: Some(5.0),
            ditch: false,
            dry: false,
            points: vec![Point2::new(120.0, -80.0), Point2::new(125.0, 120.0)],
        }],
        lakes: Vec::new(),
    };
    let water = WaterPlan::build(&water_input, &hill);
    let river_lines = water.channel_lines();
    let carved = |x: f64, z: f64| water.carve(x, z, hill.sample_height(x, z));

    let corridor = [(0, 0), (1, 0)];
    let core_tiles: Vec<_> = corridor
        .iter()
        .map(|&cell| {
            core_tile_with_lines(
                &plan,
                &ways,
                &river_lines,
                &carved,
                cell,
                cs,
                &MeshConfig::default(),
                &HeightConfig::default(),
            )
        })
        .collect();
    let seam = CoreSeam::from_tiles(&core_tiles, cs);

    let corridor_set: BTreeSet<(i32, i32)> = corridor.iter().copied().collect();
    let mut mid_cells = HashSet::new();
    for cz in -1..=1 {
        for cx in -1..=2 {
            if !corridor_set.contains(&(cx, cz)) {
                mid_cells.insert((cx, cz));
            }
        }
    }

    let band_fixed = WaterBand::build(&water).clip_to(&mid_cells, cs);
    let mut fixed_mid_meshes: Vec<MeshData> = mid_cells
        .iter()
        .map(|&cell| {
            emit_mid_tile_with_water_and_seam(cell, cs, mid_step, &carved, &band_fixed, Some(&seam))
        })
        .collect();
    for (cell, mesh) in band_fixed.meshes_with_seam(cs, 2.5, &carved, Some(&seam)) {
        if mid_cells.contains(&cell) {
            fixed_mid_meshes.push(mesh);
        }
    }

    let core_meshes: Vec<&MeshData> = core_tiles
        .iter()
        .flat_map(|t| t.meshes.iter())
        .filter(|m| !m.name.contains("_deck_") && !m.name.starts_with("1WALL_"))
        .collect();
    let core_idx = TerrainSurfaceIndex::from_meshes(core_meshes);
    let paved = PavedSurface::new(&core_tiles);
    let fixed_idx = TerrainSurfaceIndex::from_meshes(fixed_mid_meshes.iter());

    // Without the seam fix (old clearance + restrict_to + unseamed mid tiles), the border fails.
    let clearance = RoadPlatformClearance::from_roads(
        &[(
            &[
                terracorsa_road_solver::Point3::new(-20.0, 106.0, 100.0),
                terracorsa_road_solver::Point3::new(190.0, 108.0, 192.0),
                terracorsa_road_solver::Point3::new(420.0, 105.0, 110.0),
            ],
            4.0,
        )],
        20.0,
    );
    let cleared = ClearedTerrain::new(&hill, &clearance);
    let carved_cleared = |x: f64, z: f64| water.carve(x, z, cleared.sample_height(x, z));
    let band_old = WaterBand::build(&water).restrict_to(&mid_cells, cs);
    let mut old_mid_meshes: Vec<MeshData> = mid_cells
        .iter()
        .map(|&cell| terracorsa_road_solver::emit_mid_tile_with_water(cell, cs, mid_step, &carved_cleared, &band_old))
        .collect();
    for (cell, mesh) in band_old.meshes(cs, 2.5, &carved_cleared) {
        if mid_cells.contains(&cell) {
            old_mid_meshes.push(mesh);
        }
    }
    let old_idx = TerrainSurfaceIndex::from_meshes(old_mid_meshes.iter());

    let mut worst_fixed = 0.0_f64;
    let mut worst_old = 0.0_f64;
    let mut checked = 0usize;
    for &(cx, cz) in &corridor {
        for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let nb = (cx + dx, cz + dz);
            if corridor_set.contains(&nb) {
                continue;
            }
            for k in 1..100 {
                let s = k as f64 * 2.0;
                let (bx, bz, cx_q, cz_q, mx_q, mz_q) = if dx != 0 {
                    let bx = (cx + i32::from(dx > 0)) as f64 * cs;
                    let bz = cz as f64 * cs + s;
                    (bx, bz, bx - dx as f64 * 1e-4, bz, bx + dx as f64 * 1e-4, bz)
                } else {
                    let bx = cx as f64 * cs + s;
                    let bz = (cz + i32::from(dz > 0)) as f64 * cs;
                    (bx, bz, bx, bz - dz as f64 * 1e-4, bx, bz + dz as f64 * 1e-4)
                };
                let cy = core_idx
                    .height_at(cx_q, cz_q)
                    .or_else(|| paved.height_at(cx_q, cz_q))
                    .expect("core sample");
                let fy = fixed_idx.height_at(mx_q, mz_q).expect("fixed mid sample");
                let oy = old_idx.height_at(mx_q, mz_q).expect("old mid sample");
                let df = (cy - fy).abs();
                worst_fixed = worst_fixed.max(df);
                worst_old = worst_old.max((cy - oy).abs());
                assert!(
                    df < 0.02,
                    "step {df:.4} m at ({bx}, {bz}) core {cy:.3} vs mid {fy:.3}"
                );
                checked += 1;
            }
        }
    }
    assert!(checked > 500);
    assert!(
        worst_old > 0.5,
        "expected >0.5 m mismatch without seam fix, got {worst_old:.3} m"
    );
    assert!(worst_fixed < 0.02, "worst fixed diff {worst_fixed:.4} m");
}

#[test]
fn decor_walls_outside_corridor_have_no_collision_and_skip_corridor_ids() {
    use std::collections::HashSet;
    use terracorsa_road_solver::{build_decor_walls, MeshData, MeshMaterial, SurfaceKind, TerrainSurfaceIndex, Vertex, WallInput};

    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(-50.0, 0.0), (50.0, 0.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).unwrap();

    // Flat 1000x1000 terrain surface at y = 100.0.
    let mut tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [-500.0, 100.0, -500.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [500.0, 100.0, -500.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [500.0, 100.0, 500.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [-500.0, 100.0, 500.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    let _ = &mut tile;

    let walls = vec![
        WallInput {
            id: 1,
            points: vec![Point2::new(0.0, 50.0), Point2::new(20.0, 50.0)],
            closed: false,
            height_m: 1.8,
            material: Some("stone".into()),
            from_farmyard: false,
        },
        WallInput {
            id: 2,
            points: vec![Point2::new(100.0, 350.0), Point2::new(140.0, 350.0), Point2::new(140.0, 390.0)],
            closed: true,
            height_m: 1.8,
            material: Some("concrete".into()),
            from_farmyard: true,
        },
    ];
    let emitted = HashSet::from([1u64]);
    let decor = build_decor_walls(&graph, &walls, &emitted, &surface);
    assert_eq!(decor.len(), 1);
    assert!(decor[0].name.starts_with("DECOR_wall_concrete_"));
    assert!(!decor[0].is_physics);
    assert_eq!(decor[0].mesh_material, MeshMaterial::Concrete);
}

#[test]
fn long_walls_subdivide_along_slopes_and_decor_walls_never_drop_to_zero() {
    use std::collections::HashSet;
    use terracorsa_road_solver::{
        build_decor_walls, MeshData, MeshMaterial, SurfaceKind, TerrainSurfaceIndex, Vertex,
        WallInput,
    };

    // 1. Long 32 m wall over a 4 m ridge in the middle (x = 16 m). Without subdivision only the
    // two endpoints are sampled, burying the middle 4 m below the ridge crest.
    let ridge_tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [0.0, 100.0, 0.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [16.0, 104.0, 0.0], normal: [0.0, 1.0, 0.0], uv: [0.5, 0.0] },
            Vertex { pos: [32.0, 100.0, 0.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [0.0, 100.0, 50.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
            Vertex { pos: [16.0, 104.0, 50.0], normal: [0.0, 1.0, 0.0], uv: [0.5, 1.0] },
            Vertex { pos: [32.0, 100.0, 50.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
        ],
        indices: vec![0, 3, 1, 1, 3, 4, 1, 4, 2, 2, 4, 5],
    };
    let ridge_surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&ridge_tile));
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        &[(-50.0, -40.0), (50.0, -40.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).unwrap();
    let ridge_walls = vec![WallInput {
        id: 76,
        points: vec![Point2::new(0.0, 20.0), Point2::new(32.0, 20.0)],
        closed: false,
        height_m: 1.8,
        material: Some("stone".into()),
        from_farmyard: false,
    }];
    let ridge_decor = build_decor_walls(&graph, &ridge_walls, &HashSet::new(), &ridge_surface);
    assert_eq!(ridge_decor.len(), 1);
    let mid_verts: Vec<f32> = ridge_decor[0]
        .vertices
        .iter()
        .filter(|v| (v.pos[0] - 16.0).abs() < 2.1)
        .map(|v| v.pos[1])
        .collect();
    assert!(
        !mid_verts.is_empty(),
        "a 32 m wall must be subdivided so intermediate vertices sample the ridge"
    );
    let mid_top = mid_verts.into_iter().fold(f32::NEG_INFINITY, f32::max);
    assert!(
        (mid_top - (104.0 + 1.1)).abs() <= 0.6,
        "wall crest over ridge must follow ground + 1.1 m (~105.1), got {mid_top:.2}"
    );

    // 2. Decor wall extending past the indexed grass tile (x = 520 > 500): must hold the valid
    // surface height instead of falling back to y = 0.0.
    let tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [-500.0, 100.0, -500.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [500.0, 100.0, -500.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [500.0, 100.0, 500.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [-500.0, 100.0, 500.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    let walls = vec![WallInput {
        id: 77,
        points: vec![Point2::new(480.0, 50.0), Point2::new(520.0, 50.0)],
        closed: false,
        height_m: 1.8,
        material: Some("stone".into()),
        from_farmyard: false,
    }];
    let decor = build_decor_walls(&graph, &walls, &HashSet::new(), &surface);
    assert_eq!(decor.len(), 1);
    let min_y = decor[0].vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
    assert!(
        min_y > 90.0,
        "decor wall vertex outside grass tile must not drop to y=0, got min_y={min_y:.2}"
    );
}

// --- La junta de la calzada completa con la cinta de la banda rebajada ----------------------

/// A way leaving the route at a right angle: paved by the core up to the FULL band, a ribbon
/// after it. The paving drawn ends a metre short of the plan (the two are sampled apart), it is
/// crowned and sits 11 cm over the ground, and there is no ground under it at all.
#[test]
fn the_ribbon_is_welded_to_the_end_of_the_paving_it_continues() {
    use terracorsa_road_solver::ribbon_joint::{JOINT_BLEND_M, JOINT_FLAT_M, JOINT_OVERLAP_M};
    use terracorsa_road_solver::{build_decor_roads_welded, MeshMaterial, Vertex};

    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    let branch = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(300.0, 0.0), (300.0, 350.0)]);
    let graph = RoadGraph::from_roads(&[route_road, branch]).expect("grafo");
    let skip: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let reach = Reach::route(&route);

    // Ground at y = 100 only past the paving: under it the core leaves no ground of its own.
    let ground_start: f32 = 149.2;
    let tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [250.0, 100.0, ground_start], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [350.0, 100.0, ground_start], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [350.0, 100.0, 400.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [250.0, 100.0, 400.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    let paving_end = RALLY_FULL_M - 1.0;
    let paving = |x: f64, z: f64| -> Option<f64> {
        ((x - 300.0).abs() <= 3.0 && (0.0..=paving_end).contains(&z))
            .then(|| 100.15 - 0.02 * (x - 300.0).abs())
    };
    let settings = DecorRoadSettings::default();
    let (meshes, report, _) = build_decor_roads_welded(
        &graph,
        &skip,
        &SideStubs::default(),
        &route,
        &reach,
        &surface,
        &settings,
        &paving,
    );
    assert_eq!((report.joints, report.welded), (1, 1), "{report:?}");
    assert!((report.max_end_shift_m - 1.0).abs() < 0.05, "{report:?}");

    let ribbon: Vec<[f32; 3]> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect();
    assert!(!ribbon.is_empty(), "the ribbon is drawn and drivable");
    let min_z = ribbon.iter().map(|p| f64::from(p[2])).fold(f64::INFINITY, f64::min);
    // It starts under the paving actually drawn (no gap) and does not lie over it further.
    assert!(min_z <= paving_end - 0.3, "the ribbon starts at {min_z}, after the paving end");
    assert!(min_z >= paving_end - JOINT_OVERLAP_M - 0.05, "the ribbon lies over the paving from {min_z}");
    let crown = |x: f32| 100.15 - 0.02 * (f64::from(x) - 300.0).abs();
    let mut at_end = 0;
    for p in &ribbon {
        let (x, y, z) = (p[0], f64::from(p[1]), f64::from(p[2]));
        if (z - paving_end).abs() < 0.01 {
            // On the end line: the level and the crown of the paving, to the millimetre.
            at_end += 1;
            assert!((y - crown(x)).abs() < 0.003, "at the end line ({x}, {z}) y {y} vs {}", crown(x));
        } else if z < paving_end {
            // Under the paving: just below it, never over it.
            assert!(y <= crown(x) + 1e-3 && y >= crown(x) - 0.03, "under the paving ({x}, {z}) y {y}");
        } else if z > paving_end + JOINT_FLAT_M + JOINT_BLEND_M + 0.1 {
            assert!((y - 100.04).abs() < 1e-3, "past the blend ({x}, {z}) y {y}");
        } else {
            assert!(y <= crown(x) + 1e-3 && y >= 100.04 - 1e-3, "in the blend ({x}, {z}) y {y}");
        }
    }
    assert!(at_end >= 3, "the end line carries the edges and the crown: {at_end} vertices");

    // The same scene without the weld is the lip: the ribbon starts on the ground, 11 cm under
    // the end of the paving, and only where there is ground.
    let lip = build_decor_roads_on_surface(&graph, &skip, &SideStubs::default(), &route, &reach, &surface, &settings);
    let first = lip
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .flat_map(|m| m.vertices.iter())
        .min_by(|a, b| a.pos[2].total_cmp(&b.pos[2]))
        .expect("ribbon");
    assert!(first.pos[2] >= ground_start - 1e-3);
    assert!((f64::from(first.pos[1]) - 100.04).abs() < 1e-3);
}

/// The paving the plan draws is not always the width of the ribbon cut from the edge, nor centred
/// on it: at the joint the ribbon reaches out to cover it, and comes back to its own section a few
/// metres on. A ribbon that stopped at its own width would leave a crack along the paving's edge.
#[test]
fn the_ribbon_covers_the_whole_width_of_the_paving_it_joins() {
    use terracorsa_road_solver::ribbon_joint::{JOINT_BLEND_M, JOINT_WIDEN_M};
    use terracorsa_road_solver::{build_decor_roads_welded, MeshMaterial, Vertex};

    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    let branch = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(300.0, 0.0), (300.0, 350.0)]);
    let graph = RoadGraph::from_roads(&[route_road, branch]).expect("grafo");
    let skip: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let reach = Reach::route(&route);
    let tile = MeshData {
        name: "1GRASS_mid_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [250.0, 100.0, 149.2], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [350.0, 100.0, 149.2], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [350.0, 100.0, 400.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [250.0, 100.0, 400.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    // The paving of the plan is 8 m wide and centred 1 m to one side of the ribbon's centre line.
    let paving_end = RALLY_FULL_M - 1.0;
    let paving = |x: f64, z: f64| -> Option<f64> {
        ((295.0..=303.0).contains(&x) && (0.0..=paving_end).contains(&z)).then_some(100.15)
    };
    let settings = DecorRoadSettings::default();
    let (meshes, report, _) = build_decor_roads_welded(
        &graph,
        &skip,
        &SideStubs::default(),
        &route,
        &reach,
        &surface,
        &settings,
        &paving,
    );
    assert_eq!((report.joints, report.welded), (1, 1), "{report:?}");
    let ribbon: Vec<[f32; 3]> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect();
    // On the end line the ribbon reaches the far edge of the paving, 5 m from its centre line.
    let at_end: Vec<[f32; 3]> = ribbon
        .iter()
        .copied()
        .filter(|p| (f64::from(p[2]) - paving_end).abs() < 0.01)
        .collect();
    assert!(at_end.len() >= 3, "{at_end:?}");
    let widest = at_end.iter().map(|p| f64::from(p[0])).fold(f64::INFINITY, f64::min);
    assert!(widest <= 295.3, "the ribbon only reaches {widest}, the paving goes to 295");
    assert!(
        at_end.iter().any(|p| f64::from(p[0]) > 302.0),
        "the other side of the paving is covered too"
    );
    // Past the taper it is back on its own section: 3 m either side of the centre line.
    let far_out = ribbon
        .iter()
        .filter(|p| f64::from(p[2]) > paving_end + JOINT_WIDEN_M + JOINT_BLEND_M)
        .map(|p| (f64::from(p[0]) - 300.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(far_out <= 3.05, "the ribbon is still {far_out:.2} m wide each side");
}

/// A way that climbs a hillside and bends back: a stretch hundreds of metres past the joint lies
/// behind the joint's line and far to its side, where the level and the cross-slope carried on
/// from the end of the paving mean nothing. There the ribbon takes its own ground, so a way that
/// doubles back is not buried under the hillside by the level of its joint.
#[test]
fn the_ribbon_beyond_the_joint_keeps_its_ground_and_not_the_level_of_the_paving() {
    use terracorsa_road_solver::{build_decor_roads_welded, MeshMaterial, Vertex};

    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    // Out of the route, up the hillside, round a hairpin and back towards the route.
    let branch = road(
        2,
        HighwayKind::Tertiary,
        RoadSurfaceType::Asphalt,
        &[
            (300.0, 0.0),
            (300.0, 150.0),
            (300.0, 260.0),
            (250.0, 300.0),
            (200.0, 220.0),
            (190.0, 140.0),
            (190.0, 120.0),
        ],
    );
    let graph = RoadGraph::from_roads(&[route_road, branch]).expect("grafo");
    let skip: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let reach = Reach::route(&route);

    // Flat ground at 100 m over the whole hillside the branch climbs.
    let tile = MeshData {
        name: "1GRASS_tile_0_0".into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [150.0, 100.0, 100.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [380.0, 100.0, 100.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [380.0, 100.0, 420.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [150.0, 100.0, 420.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    let surface = TerrainSurfaceIndex::from_meshes(std::slice::from_ref(&tile));
    // The roadway of the branch, crowned the steepest cross-slope read off a carriageway: 8 %.
    let paving_end = RALLY_FULL_M - 1.0;
    let paving = |x: f64, z: f64| -> Option<f64> {
        ((x - 300.0).abs() <= 3.0 && (0.0..=paving_end).contains(&z))
            .then(|| 100.15 - 0.08 * (x - 300.0).abs())
    };
    let settings = DecorRoadSettings::default();
    let (meshes, report, _) = build_decor_roads_welded(
        &graph,
        &skip,
        &SideStubs::default(),
        &route,
        &reach,
        &surface,
        &settings,
        &paving,
    );
    assert_eq!((report.joints, report.welded), (1, 1), "{report:?}");
    let ribbon: Vec<[f32; 3]> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect();
    // The stretch after the hairpin, 110 m to the side of the joint and behind its line.
    let back: Vec<[f32; 3]> = ribbon
        .iter()
        .copied()
        .filter(|p| f64::from(p[0]) < 250.0 && f64::from(p[2]) < 220.0)
        .collect();
    assert!(!back.is_empty(), "the ribbon does not reach the stretch after the hairpin");
    for p in &back {
        let y = f64::from(p[1]);
        assert!(
            (y - 100.04).abs() < 0.02,
            "the ribbon at ({}, {}) is at {y:.2} m over ground of 100 m",
            p[0],
            p[2]
        );
    }
    // And it keeps its own width there: no extra of a paving it is nowhere near.
    let leg: Vec<[f32; 3]> = ribbon
        .iter()
        .copied()
        .filter(|p| f64::from(p[0]) < 200.0 && f64::from(p[2]) < 135.0)
        .collect();
    assert!(!leg.is_empty(), "no stretch after the hairpin");
    let widest = leg
        .iter()
        .map(|p| (f64::from(p[0]) - 190.0).abs())
        .fold(0.0_f64, f64::max);
    assert!(widest <= 3.05, "the ribbon is {widest:.2} m wide each side there");
}

/// The ground under a ribbon is two ring tiles that overlap at two levels: a cell tile and the
/// coarser one of a neighbour hanging thirty metres over it. The ribbon is draped on the upper
/// one, which is the surface that sticks out and the one the audit reads as the ground, whatever
/// order the meshes were indexed in.
#[test]
fn the_ribbon_lies_on_the_upper_of_two_overlapping_ground_levels() {
    use terracorsa_road_solver::{build_decor_roads_welded, MeshMaterial, Vertex};

    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    let branch = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(300.0, 0.0), (300.0, 350.0)]);
    let graph = RoadGraph::from_roads(&[route_road, branch]).expect("grafo");
    let skip: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let reach = Reach::route(&route);
    let flat_tile = |name: &str, y: f32, z0: f32, z1: f32| MeshData {
        name: name.into(),
        material: "grass".into(),
        surface_kind: SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [250.0, y, z0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [350.0, y, z0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [350.0, y, z1], normal: [0.0, 1.0, 0.0], uv: [1.0, 1.0] },
            Vertex { pos: [250.0, y, z1], normal: [0.0, 1.0, 0.0], uv: [0.0, 1.0] },
        ],
        indices: vec![0, 2, 1, 0, 3, 2],
    };
    // The lower one is indexed first, so it is the tile that comes first in the index.
    let low = flat_tile("1GRASS_tile_0_0", 100.0, 149.0, 300.0);
    let high = flat_tile("1GRASS_tile_1_0", 130.0, 240.0, 400.0);
    let surface = TerrainSurfaceIndex::from_meshes([&low, &high]);
    let paving = |x: f64, z: f64| -> Option<f64> {
        ((x - 300.0).abs() <= 3.0 && (0.0..=RALLY_FULL_M - 1.0).contains(&z)).then_some(100.15)
    };
    let settings = DecorRoadSettings::default();
    let (meshes, _report, _) = build_decor_roads_welded(
        &graph,
        &skip,
        &SideStubs::default(),
        &route,
        &reach,
        &surface,
        &settings,
        &paving,
    );
    let ribbon: Vec<[f32; 3]> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_decor_"))
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect();
    // Where the two tiles overlap, the ribbon is on the upper level, 4 cm over it.
    let overlap: Vec<[f32; 3]> = ribbon
        .iter()
        .copied()
        .filter(|p| (250.0..295.0).contains(&f64::from(p[2])))
        .collect();
    assert!(!overlap.is_empty(), "the ribbon does not reach the overlap of the two tiles");
    for p in &overlap {
        let y = f64::from(p[1]);
        assert!(
            (y - 130.04).abs() < 0.02,
            "the ribbon at ({}, {}) is at {y:.2} m, not on the upper tile",
            p[0],
            p[2]
        );
    }
}

/// Inside the FULL band every way is the core's roadway, a branch of the route or not: the ribbon
/// starts where the band ends and never lies over it. Without the core it covers the way as before.
#[test]
fn the_ribbon_leaves_the_full_band_to_the_core() {
    let route_road = road(1, HighwayKind::Secondary, RoadSurfaceType::Asphalt, &[(0.0, 0.0), (600.0, 0.0)]);
    // Not linked to the route: no branch of it, but it starts inside the band.
    let loose = road(2, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, &[(300.0, 60.0), (300.0, 350.0)]);
    let graph = RoadGraph::from_roads(&[route_road, loose]).expect("grafo");
    let skip: HashSet<usize> = graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let route = vec![Point2::new(0.0, 0.0), Point2::new(600.0, 0.0)];
    let ground = |_: f64, _: f64| Some(100.0);
    let min_z = |settings: DecorRoadSettings| {
        build_decor_roads(&graph, &skip, &SideStubs::default(), &route, &Reach::route(&route), &ground, &settings)
            .iter()
            .flat_map(|m| m.vertices.iter())
            .map(|v| f64::from(v.pos[2]))
            .fold(f64::INFINITY, f64::min)
    };
    let paved = min_z(DecorRoadSettings::default());
    assert!(
        paved >= RALLY_FULL_M - 1.0 && paved <= RALLY_FULL_M,
        "with the core the ribbon starts at the band edge, not at {paved}"
    );
    let bare = min_z(DecorRoadSettings {
        full_band_paved: false,
        ..DecorRoadSettings::default()
    });
    assert!(bare <= 61.0, "without the core the ribbon covers the way from its start: {bare}");
}

/// A road that leaves the route and comes back to it through the other arm of a fork is open both
/// ways round: no fence stands beside the route, only well inside the road that goes on from it.
#[test]
fn a_fork_that_comes_back_to_the_route_has_no_fence_beside_it() {
    let input = |id: u64, nodes: Vec<u64>, pts: &[(f64, f64)]| {
        let mut r = road(id, HighwayKind::Tertiary, RoadSurfaceType::Asphalt, pts);
        r.node_ids = nodes;
        r
    };
    let roads = vec![
        input(1, vec![1, 2, 3, 4], &[(0.0, 0.0), (100.0, 0.0), (150.0, 0.0), (300.0, 0.0)]),
        // The long arm beside the route and the short one, which meet at node 10.
        input(2, vec![2, 20, 10], &[(100.0, 0.0), (130.0, -8.0), (200.0, -30.0)]),
        input(3, vec![3, 21, 10], &[(150.0, 0.0), (170.0, -25.0), (200.0, -30.0)]),
        // What goes on from there.
        input(4, vec![10, 11], &[(200.0, -30.0), (200.0, -200.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let main_edges: HashSet<usize> =
        graph.edges.iter().filter(|e| e.way_id == 1).map(|e| e.idx).collect();
    let flat = |_: f64, _: f64| 100.0;
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let stubs = plan_side_stubs(&graph, &main_edges, &elevations, &route_reach());

    for way in [2, 3, 4] {
        assert!(
            stubs.edges.iter().any(|&e| graph.edges[e].way_id == way),
            "way {way} is not drawn"
        );
    }
    for edge in graph.edges.iter().filter(|e| e.way_id == 2 || e.way_id == 3) {
        assert!(!stubs.trims.contains_key(&edge.idx), "the loop is cut on way {}", edge.way_id);
    }
    assert_eq!(stubs.barriers.len(), 1, "{:?}", stubs.barriers);
    assert!(stubs.barriers[0].pos.z < -60.0, "fence at {:?}", stubs.barriers[0].pos);
}
