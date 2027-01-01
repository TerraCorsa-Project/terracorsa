// SPDX-License-Identifier: AGPL-3.0-or-later

//! El trazado automático va por la carretera pública asfaltada: el camino de tierra queda para
//! cuando no hay otra cosa, y el registro puede decir por dónde ha ido y cuántos metros de cada vía.

use terracorsa_road_solver::{
    HighwayKind, Point2, RoadGraph, RoadInput, RoadSurfaceType, RouteStrategy, StageWaypoint,
    TrackMode,
};

fn road(
    id: u64,
    name: &str,
    kind: HighwayKind,
    surface: RoadSurfaceType,
    node_ids: &[u64],
    points: &[(f64, f64)],
) -> RoadInput {
    RoadInput {
        id,
        name: Some(name.to_string()),
        kind,
        surface,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: node_ids.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn distance_to_polyline(p: Point2, poly: &[Point2]) -> f64 {
    poly.windows(2)
        .map(|w| {
            let seg = w[1] - w[0];
            let len2 = seg.x * seg.x + seg.z * seg.z;
            let t = if len2 <= 1e-9 {
                0.0
            } else {
                (((p.x - w[0].x) * seg.x + (p.z - w[0].z) * seg.z) / len2).clamp(0.0, 1.0)
            };
            let q = Point2::new(w[0].x + seg.x * t, w[0].z + seg.z * t);
            p.dist(q)
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn auto_route_follows_the_paved_road_not_the_dirt_tracks_beside_it() {
    // Carretera asfaltada entre dos cruces, y de cada cruce sale un camino de tierra de 3 km
    // hacia el monte. El trazado más largo de la red es el de los caminos: el automático tiene
    // que quedarse en el asfalto, que es lo único que hay que conducir de verdad.
    let asphalt_shape = [(0.0, 0.0), (500.0, 40.0), (1000.0, 0.0)];
    let roads = [
        road(
            1,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 101, 3],
            &asphalt_shape,
        ),
        road(
            2,
            "Camino del monte",
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[1, 4],
            &[(0.0, 0.0), (-1500.0, -2500.0)],
        ),
        road(
            3,
            "Camino del barranco",
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[3, 5],
            &[(1000.0, 0.0), (2500.0, -2000.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let (_, polyline) = graph.auto_trace_route(RouteStrategy::Auto, false);
    assert!(polyline.len() >= 2, "the automatic trace must return a route");

    let asphalt: Vec<Point2> = asphalt_shape
        .iter()
        .map(|&(x, z)| Point2::new(x, z))
        .collect();
    for p in &polyline {
        assert!(
            distance_to_polyline(*p, &asphalt) < 2.0,
            "the automatic route left the paved road for a dirt track: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
}

#[test]
fn auto_route_still_uses_dirt_tracks_when_the_box_has_no_pavement() {
    // Sin una sola carretera asfaltada, el camino de tierra es la única opción y se usa.
    let roads = [road(
        1,
        "Camino del monte",
        HighwayKind::Track,
        RoadSurfaceType::Dirt,
        &[1, 3],
        &[(0.0, 0.0), (800.0, 300.0)],
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let (_, polyline) = graph.auto_trace_route(RouteStrategy::Auto, false);
    assert!(
        polyline.len() >= 2,
        "a box with only dirt tracks must still trace a route"
    );
    assert!(
        polyline.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>() > 300.0,
        "the traced dirt route looks empty"
    );
}


/// Carretera nacional recta y, doce metros al norte, una vía sin clasificar que cruza el arroyo
/// por un puente viejo en vez de por el caño del terraplén. Las dos se juntan en los dos extremos.
/// Devuelve el grafo y las dos polilíneas, para comprobar por cuál ha ido la ruta.
fn national_road_with_the_lane_beside_it() -> (RoadGraph, Vec<Point2>, Vec<Point2>) {
    let main_shape = [(0.0, 0.0), (300.0, 0.0), (600.0, 0.0)];
    let service_shape = [(0.0, 0.0), (100.0, 12.0), (500.0, 12.0), (600.0, 0.0)];
    let roads = [
        road(
            1,
            "Carretera nacional",
            HighwayKind::Motorway,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3],
            &main_shape,
        ),
        road(
            2,
            "",
            HighwayKind::Unclassified,
            RoadSurfaceType::Asphalt,
            &[1, 401, 402, 3],
            &service_shape,
        ),
    ];
    let polyline = |shape: &[(f64, f64)]| -> Vec<Point2> {
        shape
            .iter()
            .map(|&(x, z)| Point2::new(x, z))
            .collect::<Vec<_>>()
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    (graph, polyline(&main_shape), polyline(&service_shape))
}

fn ways_driven(graph: &RoadGraph, plan: &terracorsa_road_solver::RoutePlan) -> Vec<u64> {
    plan.steps
        .iter()
        .map(|step| graph.edges[step.edge_idx].way_id)
        .collect()
}

#[test]
fn auto_route_stays_on_the_numbered_road_instead_of_the_service_lane_beside_it() {
    // Los clics van sobre la nacional: el trazado tiene que pegarse a ella y no colarse por la
    // vía de servicio, que es más corta y más barata de recorrer.
    let (graph, main, _) = national_road_with_the_lane_beside_it();
    let plan = graph.plan_route_with_strategy(
        &[Point2::new(200.0, 0.0), Point2::new(400.0, 0.0)],
        RouteStrategy::Auto,
    );

    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &main) < 2.0,
            "the route left the national road for the service lane: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
    let driven = ways_driven(&graph, &plan);
    assert!(
        !driven.contains(&2),
        "the route drove the service lane: {driven:?}"
    );
}

#[test]
fn a_click_on_the_service_lane_keeps_the_route_on_it() {
    // El usuario pincha sobre la vía de servicio, a un metro de ella y a once de la nacional:
    // manda el clic, no la jerarquía de la carretera.
    let (graph, _, service) = national_road_with_the_lane_beside_it();
    let plan = graph.plan_route_with_strategy(
        &[Point2::new(250.0, 11.0), Point2::new(350.0, 11.0)],
        RouteStrategy::Auto,
    );

    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &service) < 2.0,
            "the route left the lane the user clicked on: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
    let driven = ways_driven(&graph, &plan);
    assert!(
        driven.contains(&2),
        "the route ignored the click on the service lane: {driven:?}"
    );
}

#[test]
fn a_click_between_the_road_and_the_lane_beside_it_picks_the_road() {
    // Dos clics seguidos caen más cerca de la vía pequeña (cuatro metros) que de la carretera
    // (ocho), pero las dos están a pocos metros: el trazado se queda en la carretera, que es lo
    // que el usuario está pinchando aunque el dedo le haya temblado.
    let (graph, main, _) = national_road_with_the_lane_beside_it();
    let plan = graph.plan_route_with_strategy(
        &[Point2::new(200.0, 8.0), Point2::new(210.0, 8.0)],
        RouteStrategy::Auto,
    );

    let driven = ways_driven(&graph, &plan);
    assert!(
        !driven.contains(&2),
        "the route fell for the nearer lane instead of the road: {driven:?}"
    );
    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &main) < 2.0,
            "the route hangs off the road: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
}

#[test]
fn route_legs_report_each_road_with_its_kind_surface_and_meters() {
    // Una calle asfaltada que continúa por un camino de tierra: el parte tiene que nombrar las
    // dos, decir qué son y cuántos metros se han recorrido de cada una.
    let roads = [
        road(
            1,
            "Calle Mayor",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[1, 2],
            &[(0.0, 0.0), (500.0, 0.0)],
        ),
        road(
            2,
            "Camino del molino",
            HighwayKind::Track,
            RoadSurfaceType::Gravel,
            &[1, 3],
            &[(0.0, 0.0), (0.0, 120.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(480.0, 0.0)),
                StageWaypoint::Coord(Point2::new(0.0, 110.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let legs = graph.route_legs(&solved.route_steps);
    assert_eq!(legs.len(), 2, "one leg per chosen road: {legs:?}");

    let street = legs.iter().find(|l| l.way_id == 1).expect("street leg");
    assert_eq!(street.name.as_deref(), Some("Calle Mayor"));
    assert_eq!(street.kind, HighwayKind::Residential);
    assert_eq!(street.surface, RoadSurfaceType::Asphalt);
    assert!(
        (street.length_m - 480.0).abs() < 30.0,
        "the street leg must report its real metres, got {:.1}",
        street.length_m
    );

    let track = legs.iter().find(|l| l.way_id == 2).expect("track leg");
    assert_eq!(track.name.as_deref(), Some("Camino del molino"));
    assert_eq!(track.kind, HighwayKind::Track);
    assert_eq!(track.surface, RoadSurfaceType::Gravel);
    assert!(
        (track.length_m - 110.0).abs() < 30.0,
        "the track leg must report its real metres, got {:.1}",
        track.length_m
    );
}

#[test]
fn route_legs_add_up_ways_that_share_a_name() {
    // Una carretera partida en dos tramos de OSM sigue siendo una sola en el parte.
    let roads = [
        road(
            1,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 2],
            &[(0.0, 0.0), (400.0, 0.0)],
        ),
        road(
            2,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[2, 3],
            &[(400.0, 0.0), (900.0, 0.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(890.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let legs = graph.route_legs(&solved.route_steps);
    assert_eq!(legs.len(), 1, "the two halves are the same road: {legs:?}");
    assert!(
        (legs[0].length_m - 880.0).abs() < 25.0,
        "the road leg must add both OSM ways, got {:.1}",
        legs[0].length_m
    );
}

/// Carretera recta y, saliendo de su punto medio en ángulo recto hacia el sur, una calleja sin
/// salida de 300 m. Devuelve el grafo y las dos polilíneas, para comprobar por cuál ha ido la ruta.
fn road_with_a_dead_end_lane() -> (RoadGraph, Vec<Point2>, Vec<Point2>) {
    let main_shape = [(0.0, 0.0), (600.0, 0.0), (1200.0, 0.0)];
    let lane_shape = [(600.0, 0.0), (600.0, -150.0), (600.0, -300.0)];
    let roads = [
        road(
            1,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 600, 3],
            &main_shape,
        ),
        road(
            2,
            "Calleja del huerto",
            HighwayKind::Unclassified,
            RoadSurfaceType::Asphalt,
            &[600, 61, 62],
            &lane_shape,
        ),
    ];
    let polyline = |shape: &[(f64, f64)]| -> Vec<Point2> {
        shape
            .iter()
            .map(|&(x, z)| Point2::new(x, z))
            .collect::<Vec<_>>()
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    (graph, polyline(&main_shape), polyline(&lane_shape))
}

#[test]
fn a_click_on_the_shoulder_of_a_dead_end_lane_hangs_on_the_road() {
    // El punto medio cae a 12 m de la calleja sin salida y a 60 m de la carretera: el router tiene
    // que llevarlo a la carretera, que es la que sigue, en vez de meterse 60 m en la calleja y
    // volver por donde ha venido.
    let (graph, main, _) = road_with_a_dead_end_lane();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(100.0, 0.0),
            Point2::new(612.0, -60.0),
            Point2::new(1100.0, 0.0),
        ],
        RouteStrategy::Auto,
    );

    assert!(
        plan.doubled_back.is_empty(),
        "the route drives a stretch twice: {:?}",
        plan.doubled_back
    );
    let driven = ways_driven(&graph, &plan);
    assert!(!driven.contains(&2), "the route drove the lane: {driven:?}");
    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &main) < 2.0,
            "the route left the road: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
    let choice = &plan.choices[1];
    assert_eq!(
        choice.chosen.as_ref().map(|road| road.way_id),
        Some(1),
        "the click must hang on the road: {choice:?}"
    );
    assert!(
        choice.alternatives.iter().any(|road| road.way_id == 2),
        "the lane the click sits on must be reported as what was near: {choice:?}"
    );
}

#[test]
fn clicks_along_one_road_never_turn_the_route_round() {
    // Cuatro clics sobre la carretera, uno de ellos a seis metros, con la calleja pasando por
    // debajo: la ruta los une hacia adelante y no vuelve sobre sus pasos.
    let (graph, main, _) = road_with_a_dead_end_lane();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(80.0, 0.0),
            Point2::new(400.0, 6.0),
            Point2::new(700.0, -4.0),
            Point2::new(1150.0, 2.0),
        ],
        RouteStrategy::Auto,
    );

    assert!(plan.uturns.is_empty(), "the route turns round: {:?}", plan.uturns);
    assert!(
        plan.doubled_back.is_empty(),
        "the route drives a stretch twice: {:?}",
        plan.doubled_back
    );
    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &main) < 2.0,
            "the route left the road: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
}

#[test]
fn a_click_at_the_end_of_the_lane_still_goes_in_and_comes_back() {
    // La ida y vuelta de verdad sigue siendo posible: el punto está al final de la calleja, así
    // que la ruta entra, llega hasta él y sale otra vez por donde ha venido.
    let (graph, main, lane) = road_with_a_dead_end_lane();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(100.0, 0.0),
            Point2::new(600.0, -290.0),
            Point2::new(1100.0, 0.0),
        ],
        RouteStrategy::Auto,
    );

    let driven = ways_driven(&graph, &plan);
    assert!(driven.contains(&2), "the route must reach the lane: {driven:?}");
    assert_eq!(
        plan.doubled_back.len(),
        1,
        "the stretch the route drives twice and back must be reported: {:?}",
        plan.doubled_back
    );
    assert_eq!(plan.doubled_back[0].way_id, 2, "{:?}", plan.doubled_back);
    assert!(
        (plan.doubled_back[0].end_m - plan.doubled_back[0].start_m) > 500.0,
        "the lane is driven twice: {:?}",
        plan.doubled_back
    );
    let lane_end = *lane.last().expect("lane end");
    assert!(
        plan.route_points
            .iter()
            .any(|p| p.dist(lane_end) < 12.0),
        "the route must drive up to the end of the lane"
    );
    assert!(distance_to_polyline(*plan.route_points.first().expect("start"), &main) < 2.0);
}

#[test]
fn the_plan_is_the_same_every_time_and_lists_the_nearest_way_first() {
    // Dos planes seguidos son iguales, y las otras vías de un clic van de la más cercana a la más
    // lejana: nada de esto puede depender del orden en que se recorran las vías.
    let (graph, _, _) = road_with_a_dead_end_lane();
    let points = [
        Point2::new(100.0, 0.0),
        Point2::new(612.0, -60.0),
        Point2::new(1100.0, 0.0),
    ];
    let first = graph.plan_route_with_strategy(&points, RouteStrategy::Auto);
    let second = graph.plan_route_with_strategy(&points, RouteStrategy::Auto);
    assert_eq!(first, second, "the same clicks must give the same route");
    for choice in &first.choices {
        let mut previous = f64::NEG_INFINITY;
        for road in &choice.alternatives {
            assert!(
                road.snap_m >= previous,
                "the alternatives must be nearest first: {choice:?}"
            );
            previous = road.snap_m;
        }
    }
}

/// A surfaced road and, thirty-five metres north of it, a track that joins it at both ends.
fn road_with_a_track_beside_it() -> RoadGraph {
    let roads = [
        road(
            1,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3],
            &[(0.0, 0.0), (1000.0, 0.0), (2000.0, 0.0)],
        ),
        road(
            2,
            "Camino del molino",
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[1, 22, 3],
            &[(0.0, 0.0), (1000.0, 35.0), (2000.0, 0.0)],
        ),
    ];
    RoadGraph::from_roads(&roads).expect("graph")
}

#[test]
fn a_click_thirty_five_metres_from_a_track_hangs_on_the_track_and_not_on_the_road_beyond() {
    // The clicks sit 35 m from the track and 52 m from the road: farther from the track than the
    // snap radius, so the track has to be offered on purpose — it is the way the clicks fell
    // next to, and the road behind it only carries the stage on.
    let graph = road_with_a_track_beside_it();
    let plan = graph.plan_route_with_strategy(
        &[Point2::new(500.0, 52.0), Point2::new(1500.0, 52.0)],
        RouteStrategy::MixedGravel,
    );

    let chosen = plan.choices[0]
        .chosen
        .as_ref()
        .expect("the click must hang on a way");
    assert_eq!(
        chosen.way_id, 2,
        "the click fell next to the track and hung on the road: {chosen:?}"
    );
    assert!(
        (chosen.snap_m - 35.0).abs() < 2.0,
        "the click must hang on the track where it is: {chosen:?}"
    );
    let driven = ways_driven(&graph, &plan);
    assert!(
        driven.contains(&2),
        "the route must drive the track the clicks are on: {driven:?}"
    );
}

/// A road 2 km long with a lane leaving it 800 m from its west end. The stage drives east, comes
/// back to the junction and goes up the lane: the only way to the lane is back the way it came.
fn road_with_a_lane_behind_the_last_click() -> (RoadGraph, Vec<Point2>) {
    let roads = [
        road(
            1,
            "Carretera comarcal",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3],
            &[(0.0, 0.0), (800.0, 0.0), (2000.0, 0.0)],
        ),
        road(
            2,
            "Camino del huerto",
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[2, 21],
            &[(800.0, 0.0), (800.0, -400.0)],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    (graph, vec![Point2::new(800.0, 0.0), Point2::new(800.0, -400.0)])
}

#[test]
fn a_click_the_stage_comes_back_from_turns_round_there_instead_of_looping_round_the_graph() {
    // Clicks 1400 → 200 → the end of the lane at 800: from the second click the lane is 600 m
    // back the way the stage came. The route turns round at that click and comes back to the
    // junction; it does not drive on to the end of the road and loop round to reach it.
    let (graph, _) = road_with_a_lane_behind_the_last_click();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(1400.0, 0.0),
            Point2::new(200.0, 0.0),
            Point2::new(800.0, -380.0),
        ],
        RouteStrategy::Auto,
    );

    assert!(
        (plan.length_m - 2180.0).abs() < 40.0,
        "the route must come back from the click and up the lane, got {:.0} m",
        plan.length_m
    );
    let west = plan
        .route_points
        .iter()
        .map(|p| p.x)
        .fold(f64::INFINITY, f64::min);
    assert!(
        west > 190.0,
        "the route drove past the click to the end of the road: westmost point {west:.0}"
    );
    let driven = ways_driven(&graph, &plan);
    assert!(
        driven.contains(&2),
        "the route must reach the lane: {driven:?}"
    );
    assert!(
        plan.detours.is_empty(),
        "coming back 600 m for a 600 m step is not a detour: {:?}",
        plan.detours
    );
}

#[test]
fn a_leg_that_has_to_loop_round_the_map_is_reported_as_a_detour() {
    // Two stub roads 3 km apart, joined only by a track that loops 2,5 km south: the leg drives
    // three times the line between its clicks. That is the map missing the way, and it is said.
    let roads = [
        road(
            1,
            "Calle del norte",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[1, 2],
            &[(0.0, 0.0), (100.0, 0.0)],
        ),
        road(
            2,
            "Calle del sur",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[3, 4],
            &[(3000.0, 0.0), (3100.0, 0.0)],
        ),
        road(
            3,
            "",
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[2, 31, 32, 3],
            &[
                (100.0, 0.0),
                (100.0, -2500.0),
                (3000.0, -2500.0),
                (3000.0, 0.0),
            ],
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let plan = graph.plan_route_with_strategy(
        &[Point2::new(50.0, 0.0), Point2::new(3050.0, 0.0)],
        RouteStrategy::Auto,
    );

    assert_eq!(
        plan.detours.len(),
        1,
        "the leg that loops round the map must be reported: {:?}",
        plan.detours
    );
    let detour = &plan.detours[0];
    assert_eq!(detour.waypoint_index, 0);
    assert!(
        detour.leg_m > 5000.0 && (detour.straight_m - 3000.0).abs() < 10.0,
        "the detour must say what it drives and what separates the clicks: {detour:?}"
    );
}

/// A stage road with a lane that leaves it, runs beside it and comes to nothing: what a click
/// sampled from a driving line falls on when the line is drawn a few metres off the map.
fn road_with_a_lane_that_goes_nowhere() -> (RoadGraph, Vec<Point2>) {
    let main_shape = [(0.0, 0.0), (0.0, 700.0), (0.0, 1400.0)];
    let lane_shape = [(0.0, 700.0), (60.0, 700.0), (60.0, 1200.0)];
    let roads = [
        road(
            1,
            "Carretera",
            HighwayKind::Unclassified,
            RoadSurfaceType::Asphalt,
            &[1, 50, 2],
            &main_shape,
        ),
        road(
            2,
            "Calle del Horno",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[50, 60, 61],
            &lane_shape,
        ),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let polyline = |shape: &[(f64, f64)]| -> Vec<Point2> {
        shape
            .iter()
            .map(|&(x, z)| Point2::new(x, z))
            .collect::<Vec<_>>()
    };
    (graph, polyline(&main_shape))
}

#[test]
fn a_click_beside_a_lane_of_the_same_class_hangs_on_the_road_it_belongs_to() {
    // El clic cae a siete metros de una calle que sale de la carretera, corre a su lado y no
    // lleva a ninguna parte, y a cincuenta y tres de la carretera que hace el tramo: la calle es
    // de la misma clase, así que también es «la carretera que hay». Colgar el clic de la calle
    // cuesta cuatrocientos metros de ir y volver; la ruta tiene que quedarse en la carretera.
    let (graph, main) = road_with_a_lane_that_goes_nowhere();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(0.0, 800.0),
            Point2::new(53.0, 1100.0),
            Point2::new(0.0, 1300.0),
        ],
        RouteStrategy::Auto,
    );

    let driven = ways_driven(&graph, &plan);
    assert!(
        !driven.contains(&2),
        "the route drove the lane that goes nowhere: {driven:?}"
    );
    assert!(
        plan.length_m < 800.0,
        "the route is {:.0} m long for 500 m of road: {:?}",
        plan.length_m,
        driven
    );
    for p in &plan.route_points {
        assert!(
            distance_to_polyline(*p, &main) < 3.0,
            "the route left the road: point ({:.1}, {:.1})",
            p.x,
            p.z
        );
    }
}

/// A road that leaves a junction, swings out 300 m, comes back within a hundred metres of it and
/// carries on, and a street that joins the two ends of the swing: the shortcut the road takes
/// round the houses.
fn road_with_a_shortcut_round_the_swing() -> RoadGraph {
    // La carretera llega de poniente a A, se va 156 m al noroeste, recorre 400 m hacia el este
    // —pasando por delante del clic— y vuelve 97 m al sur hasta F, donde sigue hacia el sur. La
    // calle une A con F en 186 m. Las dos lo son de asfalto y la carretera es la vía principal.
    let road_shape = [
        (-600.0, -80.0),
        (0.0, 0.0),
        (-150.0, 45.0),
        (252.0, 65.0),
        (180.0, 0.0),
        (180.0, -500.0),
    ];
    let street_shape = [(0.0, 0.0), (88.0, 30.0), (180.0, 0.0)];
    let roads = [
        road(
            1,
            "Carretera",
            HighwayKind::Primary,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3, 4, 5, 6],
            &road_shape,
        ),
        road(
            2,
            "Calle del Horno",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[2, 21, 5],
            &street_shape,
        ),
    ];
    RoadGraph::from_roads(&roads).expect("graph")
}

#[test]
fn the_road_that_comes_back_round_the_village_is_driven_instead_of_a_shortcut_and_a_hairpin() {
    // El clic cae a quince metros de la carretera, ochenta y dos antes de la esquina por la que
    // vuelve al sur, y a ochenta y uno del tramo que sigue hacia el sur: sus dos lados son el
    // mismo camino. Por la calle se llega antes a la altura del clic —cuatrocientos setenta y ocho
    // metros contra setecientos cincuenta—, pero hay que entrar en la carretera por la esquina,
    // subir ciento ochenta y dos metros hasta el clic y volver a bajar: doscientos metros de giro
    // de 180 grados y la misma cuesta dos veces. La carretera es la que lleva al clic de verdad.
    let graph = road_with_a_shortcut_round_the_swing();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(-500.0, -40.0),
            Point2::new(194.0, 80.0),
            Point2::new(180.0, -100.0),
        ],
        RouteStrategy::Auto,
    );

    let driven = ways_driven(&graph, &plan);
    assert!(
        !driven.contains(&2),
        "the route took the shortcut and came back along the road: {driven:?}"
    );
    assert!(
        plan.doubled_back.is_empty(),
        "the route drives a stretch twice: {:?}",
        plan.doubled_back
    );
    assert!(
        plan.uturns.is_empty(),
        "the route turns round at a click: {:?}",
        plan.uturns
    );
}

/// A through road with a village street leaving it and running away north, and a click a metre
/// from the street, twenty metres up it from the junction.
fn road_with_a_street_leaving_it() -> RoadGraph {
    let road_shape = [(-400.0, 0.0), (0.0, 0.0), (400.0, 0.0), (800.0, 0.0)];
    let street_shape = [(0.0, 0.0), (15.0, 22.0), (40.0, 60.0), (60.0, 120.0)];
    let roads = [
        road(
            1,
            "Carretera",
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3, 4],
            &road_shape,
        ),
        road(
            2,
            "Calle del Horno",
            HighwayKind::Residential,
            RoadSurfaceType::Asphalt,
            &[2, 21, 22, 23],
            &street_shape,
        ),
    ];
    RoadGraph::from_roads(&roads).expect("graph")
}

#[test]
fn a_click_on_the_first_metres_of_a_street_off_the_road_hangs_on_the_road() {
    // El clic cae a un metro de la calle que sale de la carretera y a veintitrés de la carretera,
    // pero la calle solo lleva veintidós metros hasta la junta: colgar el clic de ella es meterse
    // en la calle y salir otra vez, cuarenta y cuatro metros, mientras que llevarlo a la carretera
    // son veintitrés. La calle no es a donde va la etapa: la ruta se queda en la carretera.
    let graph = road_with_a_street_leaving_it();
    let plan = graph.plan_route_with_strategy(
        &[
            Point2::new(-300.0, 0.0),
            Point2::new(16.0, 23.0),
            Point2::new(500.0, 0.0),
        ],
        RouteStrategy::Auto,
    );

    let chosen = plan.choices[1]
        .chosen
        .as_ref()
        .expect("the click must hang on a way");
    assert_eq!(
        chosen.way_id, 1,
        "the click sits on the first metres of a street off the road and must hang on the road: \
         {chosen:?}"
    );
    assert!(
        plan.doubled_back.is_empty(),
        "the route drives up the street and back: {:?}",
        plan.doubled_back
    );
    let driven = ways_driven(&graph, &plan);
    assert!(!driven.contains(&2), "the route drove the street: {driven:?}");
    assert!(
        plan.uturns.is_empty(),
        "the route turns round at a click: {:?}",
        plan.uturns
    );
}
