// SPDX-License-Identifier: AGPL-3.0-or-later

//! La línea de IA de un mundo abierto: un recorrido cerrado por la red de la banda completa.

use std::collections::{BTreeSet, HashSet};

use terracorsa_road_solver::{
    plan_ai_loop, AiLoop, AiLoopMode, AiLoopStep, BridgeStructure, FullClip, HighwayKind, Point2,
    Reach, RoadGraph, RoadInput, RoadSurfaceType, AI_LOOP_MAX_M,
};

fn road(
    id: u64,
    kind: HighwayKind,
    node_ids: Vec<u64>,
    pts: Vec<(f64, f64)>,
) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points: pts.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    }
}

/// The ways of a graph, as the set of the band: every drivable way of it.
fn all_ways(graph: &RoadGraph) -> BTreeSet<usize> {
    graph
        .edges
        .iter()
        .filter(|edge| edge.kind.is_drivable())
        .map(|edge| edge.idx)
        .collect()
}

/// The index of the way of `way_id` that leaves `from`.
fn edge_from(graph: &RoadGraph, way_id: u64, from: u64) -> usize {
    graph
        .edges
        .iter()
        .find(|edge| edge.way_id == way_id && edge.from_node == from)
        .unwrap_or_else(|| panic!("no way {way_id} leaves node {from}"))
        .idx
}

fn ends(graph: &RoadGraph, step: AiLoopStep) -> (u64, u64) {
    let edge = &graph.edges[step.edge_idx];
    if step.forward {
        (edge.from_node, edge.to_node)
    } else {
        (edge.to_node, edge.from_node)
    }
}

/// The loop walks the graph: every way starts where the one before it ended, and the last one ends
/// where the first one started.
fn assert_closes(graph: &RoadGraph, planned: &AiLoop) {
    assert!(planned.steps.len() >= 2, "a loop has more than one way");
    let (first_from, _) = ends(graph, planned.steps[0]);
    let mut at = first_from;
    for &step in &planned.steps {
        let (from, to) = ends(graph, step);
        assert_eq!(
            from, at,
            "way {} does not start where the line stands",
            graph.edges[step.edge_idx].way_id
        );
        at = to;
    }
    assert_eq!(at, first_from, "the line has to come back to where it started");
}

fn driven_ways(planned: &AiLoop) -> BTreeSet<usize> {
    planned.steps.iter().map(|step| step.edge_idx).collect()
}

/// A 3x3 grid of 200 m blocks, all junctions of four ways, plus a 150 m lane that ends in nothing
/// at node 10: the grid can be covered once in each direction of travel, the lane has to be driven
/// out and back.
fn grid_with_a_dead_end() -> RoadGraph {
    //  7(0,400) 8(200,400) 9(400,400)
    //  4(0,200) 5(200,200) 6(400,200)
    //  1(0,0)   2(200,0)   3(400,0)   ·  10(200,-150)
    let roads = vec![
        road(1, HighwayKind::Secondary, vec![1, 2, 3], vec![(0.0, 0.0), (200.0, 0.0), (400.0, 0.0)]),
        road(2, HighwayKind::Secondary, vec![4, 5, 6], vec![(0.0, 200.0), (200.0, 200.0), (400.0, 200.0)]),
        road(3, HighwayKind::Secondary, vec![7, 8, 9], vec![(0.0, 400.0), (200.0, 400.0), (400.0, 400.0)]),
        road(4, HighwayKind::Tertiary, vec![1, 4, 7], vec![(0.0, 0.0), (0.0, 200.0), (0.0, 400.0)]),
        road(5, HighwayKind::Tertiary, vec![2, 5, 8], vec![(200.0, 0.0), (200.0, 200.0), (200.0, 400.0)]),
        road(6, HighwayKind::Tertiary, vec![3, 6, 9], vec![(400.0, 0.0), (400.0, 200.0), (400.0, 400.0)]),
        road(7, HighwayKind::Track, vec![2, 10], vec![(200.0, 0.0), (200.0, -150.0)]),
    ];
    RoadGraph::from_roads(&roads).expect("grafo de la escena")
}

#[test]
fn the_loop_closes_and_leaves_the_spawn_way_the_way_the_car_faces() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");

    assert_eq!(
        planned.steps[0],
        AiLoopStep {
            edge_idx: start,
            forward: true
        },
        "la línea tiene que arrancar por la vía del aparcamiento, en su sentido"
    );
    assert_closes(&graph, &planned);
}

#[test]
fn no_way_is_driven_twice_in_the_same_direction() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");

    let mut seen = HashSet::new();
    for &step in &planned.steps {
        assert!(
            seen.insert((step.edge_idx, step.forward)),
            "la vía {} se conduce dos veces en el mismo sentido",
            graph.edges[step.edge_idx].way_id
        );
    }
}

#[test]
fn the_loop_drives_the_cyclic_part_of_the_network_and_nothing_else() {
    let graph = grid_with_a_dead_end();
    let allowed = all_ways(&graph);
    let start = edge_from(&graph, 2, 4);
    let planned = plan_ai_loop(&graph, &allowed, start).expect("bucle");

    // The lane that goes nowhere is not on the line, and neither are the four ways the parity of
    // the junctions keeps out: what is driven is a closed loop over the rest.
    let lane = edge_from(&graph, 7, 2);
    assert!(
        !driven_ways(&planned).contains(&lane),
        "el callejón sin salida no puede estar en la línea de la IA"
    );
    assert!(
        driven_ways(&planned).len() < allowed.len(),
        "la parte cíclica es menos que la red entera"
    );
    assert_eq!(planned.mode, AiLoopMode::Core);
    assert_eq!(planned.reversals, 0);
    // The cyclic part of the grid: the six ways of the block, 2 400 m, of which the line drives
    // 1 600 m once, in one direction, without ever coming back over itself.
    assert!((planned.core_m - 2_400.0).abs() < 1.0, "{:?}", planned.core_m);
    assert!((planned.driven_m - 1_600.0).abs() < 1.0, "{:?}", planned.driven_m);
    assert!((planned.length_m - planned.driven_m).abs() < 1e-9);
    assert!((planned.network_m - 2_550.0).abs() < 1.0, "{:?}", planned.network_m);
    assert_closes(&graph, &planned);
}

#[test]
fn the_dead_end_lane_of_the_grid_stays_off_the_line() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");

    let lane = edge_from(&graph, 7, 2);
    let passes = planned
        .steps
        .iter()
        .filter(|step| step.edge_idx == lane)
        .count();
    assert_eq!(
        passes, 0,
        "un callejón sin salida se queda fuera de la línea de la IA: seguiría siendo conducido para \
         el jugador, pero la IA no sabe girar el coche en él"
    );
}

#[test]
fn no_step_of_the_line_turns_round_on_the_way_it_just_drove() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");

    for pair in planned.steps.windows(2) {
        assert!(
            pair[0].edge_idx != pair[1].edge_idx,
            "la línea da media vuelta en la vía {} y vuelve por ella",
            graph.edges[pair[0].edge_idx].way_id
        );
    }
    let (first, last) = (planned.steps[0], planned.steps[planned.steps.len() - 1]);
    assert!(
        first.edge_idx != last.edge_idx,
        "la línea da media vuelta al cerrarse sobre la vía {}",
        graph.edges[first.edge_idx].way_id
    );
    assert_eq!(planned.reversals, 0);
    assert!(!planned.mode.turns_round());
}

/// A ring of 400 m with three lanes hanging off it: the lanes are what the line has to leave out.
fn ring_with_dead_ends() -> RoadGraph {
    //  4(0,200) --- 3(400,200)
    //  |              |
    //  1(0,0)  --- 2(400,0)
    let roads = vec![
        road(1, HighwayKind::Secondary, vec![1, 2], vec![(0.0, 0.0), (400.0, 0.0)]),
        road(2, HighwayKind::Secondary, vec![2, 3], vec![(400.0, 0.0), (400.0, 200.0)]),
        road(3, HighwayKind::Secondary, vec![3, 4], vec![(400.0, 200.0), (0.0, 200.0)]),
        road(4, HighwayKind::Secondary, vec![4, 1], vec![(0.0, 200.0), (0.0, 0.0)]),
        road(5, HighwayKind::Track, vec![1, 5], vec![(0.0, 0.0), (-150.0, 0.0)]),
        road(6, HighwayKind::Track, vec![2, 6], vec![(400.0, 0.0), (550.0, 0.0)]),
        road(7, HighwayKind::Residential, vec![3, 7], vec![(400.0, 200.0), (550.0, 200.0)]),
    ];
    RoadGraph::from_roads(&roads).expect("grafo del anillo")
}

#[test]
fn the_line_of_a_ring_with_dead_ends_is_the_ring() {
    let graph = ring_with_dead_ends();
    let start = edge_from(&graph, 1, 1);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");

    let ring: BTreeSet<usize> = graph
        .edges
        .iter()
        .filter(|edge| edge.way_id <= 4)
        .map(|edge| edge.idx)
        .collect();
    assert_eq!(driven_ways(&planned), ring, "el anillo es el recorrido entero");
    assert!((planned.driven_m - 1_200.0).abs() < 1.0, "{:?}", planned.driven_m);
    assert!((planned.core_m - 1_200.0).abs() < 1.0, "{:?}", planned.core_m);
    assert_eq!(planned.mode, AiLoopMode::Core);
    assert_eq!(planned.reversals, 0);
    assert_closes(&graph, &planned);
}

/// A trunk with two branches and a lane at each end: nothing in it comes back on itself.
fn a_tree_of_ways() -> RoadGraph {
    //        4(200,200)
    //        |
    //  2(0,0)-3(100,0)-5(300,0)
    //  ...
    let roads = vec![
        road(1, HighwayKind::Secondary, vec![1, 2], vec![(-200.0, 0.0), (0.0, 0.0)]),
        road(2, HighwayKind::Secondary, vec![2, 3], vec![(0.0, 0.0), (100.0, 0.0)]),
        road(3, HighwayKind::Secondary, vec![3, 5], vec![(100.0, 0.0), (300.0, 0.0)]),
        road(4, HighwayKind::Tertiary, vec![3, 4], vec![(100.0, 0.0), (100.0, 200.0)]),
    ];
    RoadGraph::from_roads(&roads).expect("grafo del árbol")
}

#[test]
fn a_band_with_no_way_round_falls_back_to_the_tour_and_says_so() {
    let graph = a_tree_of_ways();
    let allowed = all_ways(&graph);
    let start = edge_from(&graph, 3, 3);
    let planned = plan_ai_loop(&graph, &allowed, start).expect("bucle");

    assert_eq!(
        planned.mode,
        AiLoopMode::Tour,
        "un árbol no tiene ninguna vuelta cerrada y la línea tiene que decirlo"
    );
    assert!(planned.mode.turns_round());
    assert_eq!(planned.core_m, 0.0, "no hay parte cíclica que conducir");
    assert!(planned.reversals > 0, "el recorrido da media vuelta en cada rama");
    // Every way is still driven, which is what the fallback is for.
    assert_eq!(driven_ways(&planned), allowed);
    // The ways of the line do not go through their own asphalt twice in the same direction.
    let mut seen = HashSet::new();
    for &step in &planned.steps {
        assert!(seen.insert((step.edge_idx, step.forward)), "vía doble");
    }
    assert_closes(&graph, &planned);
}

#[test]
fn a_spawn_way_off_the_cyclic_network_starts_the_line_on_the_junction() {
    // A way of 200 m and a spur of 100 m that end in a square: the square is what can be driven
    // round, so the line is the square and starts on the corner the spur reaches.
    //  6(100,300) · 5(300,300)
    //  3(0,200)   · 4(200,200)
    //  1(0,0) · 2(0,200)... the spur joins the square at its corner
    let roads = vec![
        road(1, HighwayKind::Secondary, vec![1, 2], vec![(0.0, 0.0), (0.0, 200.0)]),
        road(2, HighwayKind::Tertiary, vec![2, 3], vec![(0.0, 200.0), (0.0, 300.0)]),
        road(3, HighwayKind::Tertiary, vec![3, 4], vec![(0.0, 300.0), (200.0, 300.0)]),
        road(4, HighwayKind::Tertiary, vec![4, 5], vec![(200.0, 300.0), (200.0, 500.0)]),
        road(5, HighwayKind::Tertiary, vec![5, 6], vec![(200.0, 500.0), (0.0, 500.0)]),
        road(6, HighwayKind::Tertiary, vec![6, 3], vec![(0.0, 500.0), (0.0, 300.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let start = edge_from(&graph, 1, 1);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");
    assert_closes(&graph, &planned);
    assert_eq!(planned.mode, AiLoopMode::Core);
    assert_eq!(planned.reversals, 0);

    let square: BTreeSet<usize> = graph
        .edges
        .iter()
        .filter(|edge| edge.way_id >= 3)
        .map(|edge| edge.idx)
        .collect();
    assert_eq!(
        driven_ways(&planned),
        square,
        "la línea da la vuelta a la plaza y no sube por el ramal"
    );
    assert_eq!(
        graph.edges[planned.steps[0].edge_idx].from_node,
        3,
        "la línea arranca en la esquina de la plaza que alcanza el ramal del aparcamiento"
    );
    assert_eq!(
        graph.edges[planned.steps[0].edge_idx].way_id,
        3,
        "y sale por la primera de sus vías"
    );
}

#[test]
fn the_loop_uses_only_the_ways_of_the_full_band() {
    let graph = grid_with_a_dead_end();
    // The requested area only holds the west half of the grid: what lies outside the band of full
    // quality is a ribbon the AI must not drive on.
    let polygon = [
        Point2::new(-60.0, -60.0),
        Point2::new(120.0, -60.0),
        Point2::new(120.0, 460.0),
        Point2::new(-60.0, 460.0),
    ];
    let reach = Reach::polygon(&polygon);
    let allowed: BTreeSet<usize> = all_ways(&graph)
        .into_iter()
        .filter(|&idx| {
            let flat: Vec<Point2> = graph.edges[idx].points.clone();
            reach.clip_to_full(&flat) == FullClip::Whole
        })
        .collect();
    let start = edge_from(&graph, 2, 4);
    assert!(allowed.contains(&start), "la vía del aparcamiento está dentro");

    let planned = plan_ai_loop(&graph, &allowed, start).expect("bucle");
    for &step in &planned.steps {
        let flat: Vec<Point2> = graph.edges[step.edge_idx].points.clone();
        assert_eq!(
            reach.clip_to_full(&flat),
            FullClip::Whole,
            "la línea se mete en la vía {} fuera de la banda",
            graph.edges[step.edge_idx].way_id
        );
    }
    assert_closes(&graph, &planned);
}

#[test]
fn the_same_graph_plans_the_same_loop() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let allowed = all_ways(&graph);
    let first = plan_ai_loop(&graph, &allowed, start).expect("bucle");
    let second = plan_ai_loop(&graph, &allowed, start).expect("bucle");
    assert_eq!(first, second, "el mismo grafo da el mismo recorrido");

    // The same map read again, as the pipeline builds it twice, has to give the same line.
    let again = grid_with_a_dead_end();
    let start_again = edge_from(&again, 2, 4);
    assert_eq!(
        plan_ai_loop(&again, &all_ways(&again), start_again).expect("bucle"),
        first,
        "el mismo mapa construido otra vez da el mismo recorrido"
    );
}

/// A ring of 12 km with lanes hanging off it: the lanes are what the cap has to trim.
fn ring_with_long_lanes(lanes: u32) -> (RoadGraph, u64) {
    // The ring: 3 500 x 2 500 m of primary road (12 km), with a node on its south side for every
    // lane, so the lanes are part of the same network.
    let mut points = vec![(0.0, 0.0)];
    let mut node_ids = vec![1_u64];
    for i in 0..lanes {
        let x = 200.0 + f64::from(i) * 100.0;
        points.push((x, 0.0));
        node_ids.push(5_000 + u64::from(i));
    }
    points.extend([
        (3_500.0, 0.0),
        (3_500.0, 2_500.0),
        (0.0, 2_500.0),
        (0.0, 0.0),
    ]);
    node_ids.extend([2, 3, 4, 1]);
    let mut roads = vec![road(100, HighwayKind::Primary, node_ids, points)];
    // A 1 km residential lane south of the ring, one after another along its south side.
    for i in 0..lanes {
        let x = 200.0 + f64::from(i) * 100.0;
        roads.push(road(
            1_000 + u64::from(i),
            HighwayKind::Residential,
            vec![5_000 + u64::from(i), 9_000 + u64::from(i)],
            vec![(x, 0.0), (x, -1_000.0)],
        ));
    }
    (RoadGraph::from_roads(&roads).expect("grafo del anillo"), 100)
}

#[test]
fn the_ring_of_a_long_network_is_the_line_and_its_lanes_are_not() {
    let (graph, way) = ring_with_long_lanes(30);
    let start = edge_from(&graph, way, 1);
    let allowed = all_ways(&graph);
    assert!(
        allowed.iter().map(|&idx| graph.edges[idx].length_m).sum::<f64>() > 40_000.0,
        "la red tiene que ser grande para que el anillo sea lo único que se conduce"
    );

    let planned = plan_ai_loop(&graph, &allowed, start).expect("bucle");
    assert!(
        planned.length_m <= AI_LOOP_MAX_M,
        "el recorrido se pasa del tope: {:.0} m",
        planned.length_m
    );
    assert_closes(&graph, &planned);
    assert_eq!(planned.mode, AiLoopMode::Core);
    assert_eq!(planned.reversals, 0);
    // The ring is the cyclic part: the line is the ring, all of it and nothing else.
    let ring_edges: BTreeSet<usize> = graph
        .edges
        .iter()
        .filter(|edge| edge.way_id == way)
        .map(|edge| edge.idx)
        .collect();
    assert_eq!(driven_ways(&planned), ring_edges);
}

/// A tree over the cap: a trunk of 3 km with thirty lanes a kilometre long hanging off it.
fn a_tree_over_the_cap(lanes: u32) -> RoadGraph {
    let mut points = vec![(0.0, 0.0)];
    let mut node_ids = vec![1_u64];
    for i in 0..lanes {
        points.push((100.0 * (f64::from(i) + 1.0), 0.0));
        node_ids.push(5_000 + u64::from(i));
    }
    points.push((3_200.0, 0.0));
    node_ids.push(2);
    let mut roads = vec![road(1, HighwayKind::Primary, node_ids, points)];
    for i in 0..lanes {
        let x = 100.0 * (f64::from(i) + 1.0);
        roads.push(road(
            1_000 + u64::from(i),
            HighwayKind::Residential,
            vec![5_000 + u64::from(i), 9_000 + u64::from(i)],
            vec![(x, 0.0), (x, 1_000.0)],
        ));
    }
    RoadGraph::from_roads(&roads).expect("grafo del árbol")
}

#[test]
fn a_tree_over_the_cap_keeps_the_most_important_ways() {
    let graph = a_tree_over_the_cap(30);
    let start = edge_from(&graph, 1, 1);
    let allowed = all_ways(&graph);
    let planned = plan_ai_loop(&graph, &allowed, start).expect("bucle");
    assert!(
        planned.length_m <= AI_LOOP_MAX_M,
        "el recorrido se pasa del tope: {:.0} m",
        planned.length_m
    );
    assert_eq!(planned.mode, AiLoopMode::Tour);
    assert!(planned.reversals > 0);
    assert_closes(&graph, &planned);
    // The trunk is the important road: the cap is paid with the lanes, never with it.
    let trunk: BTreeSet<usize> = graph
        .edges
        .iter()
        .filter(|edge| edge.way_id == 1)
        .map(|edge| edge.idx)
        .collect();
    assert!(
        trunk.is_subset(&driven_ways(&planned)),
        "la vía principal no puede quedarse fuera del recorrido"
    );
}

#[test]
fn a_spawn_way_outside_the_band_has_no_loop() {
    let graph = grid_with_a_dead_end();
    let start = edge_from(&graph, 2, 4);
    let mut allowed = all_ways(&graph);
    allowed.remove(&start);
    assert!(
        plan_ai_loop(&graph, &allowed, start).is_none(),
        "sin la vía del aparcamiento en la banda no hay recorrido que dar"
    );
}

#[test]
fn a_ring_of_one_way_is_driven_out_and_back() {
    // The only way of the network: the line can only go up it and come back down.
    let roads = vec![road(
        1,
        HighwayKind::Track,
        vec![1, 2],
        vec![(0.0, 0.0), (0.0, 250.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let allowed = all_ways(&graph);
    let planned = plan_ai_loop(&graph, &allowed, 0).expect("bucle");
    assert_eq!(
        planned.steps,
        vec![
            AiLoopStep {
                edge_idx: 0,
                forward: true
            },
            AiLoopStep {
                edge_idx: 0,
                forward: false
            }
        ]
    );
    assert!((planned.length_m - 500.0).abs() < 0.01);
    assert_eq!(
        planned.mode,
        AiLoopMode::Tour,
        "una vía sola no tiene vuelta: la línea lo dice en vez de callarlo"
    );
    assert_eq!(planned.reversals, 2, "una vez al final y otra al cerrarse");
    assert_closes(&graph, &planned);
}

#[test]
fn the_block_at_the_door_of_the_spawn_is_not_the_drive_of_the_area() {
    // A 40 m block and a 2 km ring at the two ends of the street the car is parked on.
    let roads = vec![
        road(1, HighwayKind::Tertiary, vec![1, 2], vec![(0.0, 0.0), (300.0, 0.0)]),
        road(2, HighwayKind::Residential, vec![1, 3], vec![(0.0, 0.0), (-40.0, 0.0)]),
        road(3, HighwayKind::Residential, vec![3, 4], vec![(-40.0, 0.0), (-40.0, 40.0)]),
        road(4, HighwayKind::Residential, vec![4, 1], vec![(-40.0, 40.0), (0.0, 0.0)]),
        road(5, HighwayKind::Tertiary, vec![2, 5], vec![(300.0, 0.0), (800.0, 0.0)]),
        road(6, HighwayKind::Tertiary, vec![5, 6], vec![(800.0, 0.0), (800.0, 500.0)]),
        road(7, HighwayKind::Tertiary, vec![6, 7], vec![(800.0, 500.0), (300.0, 500.0)]),
        road(8, HighwayKind::Tertiary, vec![7, 2], vec![(300.0, 500.0), (300.0, 0.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let start = edge_from(&graph, 1, 1);
    let planned = plan_ai_loop(&graph, &all_ways(&graph), start).expect("bucle");
    assert_closes(&graph, &planned);
    assert!(planned.length_m > 1900.0, "la vuelta es el anillo: {} m", planned.length_m);
}

#[test]
fn the_line_starts_on_the_nearest_through_road_and_not_in_an_alley() {
    // The spur reaches the ring in an alley; the main road of the ring is one block away.
    let roads = vec![
        road(1, HighwayKind::Residential, vec![1, 2], vec![(0.0, -100.0), (0.0, 0.0)]),
        road(2, HighwayKind::Residential, vec![2, 3], vec![(0.0, 0.0), (100.0, 0.0)]),
        road(3, HighwayKind::Secondary, vec![3, 4], vec![(100.0, 0.0), (100.0, 400.0)]),
        road(4, HighwayKind::Secondary, vec![4, 5], vec![(100.0, 400.0), (0.0, 400.0)]),
        road(5, HighwayKind::Residential, vec![5, 2], vec![(0.0, 400.0), (0.0, 0.0)]),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let planned = plan_ai_loop(&graph, &all_ways(&graph), edge_from(&graph, 1, 1)).expect("bucle");
    assert_closes(&graph, &planned);
    assert_eq!(graph.edges[planned.steps[0].edge_idx].way_id, 3);
}
