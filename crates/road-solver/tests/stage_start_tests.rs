// SPDX-License-Identifier: AGPL-3.0-or-later

//! Where a stage starts: on the first good stretch of the route, not wherever its first point is.

use terracorsa_road_solver::{
    BridgeStructure, HighwayKind, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    TrackMode,
};

fn road(id: u64, nodes: Vec<u64>, points: &[(f64, f64)], bridge: bool) -> RoadInput {
    RoadInput {
        id,
        name: None,
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.5),
        oneway: false,
        bridge,
        bridge_structure: BridgeStructure::Unspecified,
        tunnel: false,
        layer: i32::from(bridge),
        node_ids: nodes,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn start_of(roads: &[RoadInput], from: (f64, f64), to: (f64, f64)) -> f64 {
    let graph = RoadGraph::from_roads(roads).expect("graph");
    let at = |p: (f64, f64)| StageWaypoint::Coord(Point2::new(p.0, p.1));
    let solved = graph
        .solve_mode(&TrackMode::RallyStage { waypoints: vec![at(from), at(to)], split_count: 1 })
        .expect("stage");
    let gate = |name: &str| {
        solved.timing_gates.iter().find(|g| g.name == name).expect("gate").distance_m
    };
    assert!(gate("AC_AB_START") < gate("AC_TIME_0") && gate("AC_TIME_0") < gate("AC_AB_FINISH"));
    gate("AC_AB_START")
}

/// The stage goes out along a road and comes back on it: the line turns round at the far end, and a
/// gate laid on that cusp has the road running backwards under one of its halves.
#[test]
fn a_gate_is_not_laid_where_the_stage_turns_round() {
    let roads = [road(1, vec![1, 2], &[(0.0, 0.0), (3000.0, 0.0)], false)];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let at = |p: (f64, f64)| StageWaypoint::Coord(Point2::new(p.0, p.1));
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![at((0.0, 0.0)), at((3000.0, 0.0)), at((40.0, 0.0))],
            split_count: 2,
        })
        .expect("stage");
    assert!(
        solved.total_length_m > 5000.0,
        "la pista va y vuelve por la misma vía: {} m",
        solved.total_length_m
    );
    for gate in &solved.timing_gates {
        for half in [gate.left, gate.right] {
            let nearest = solved
                .centerline
                .iter()
                .min_by(|a, b| a.pos.dist(half).total_cmp(&b.pos.dist(half)))
                .expect("centerline");
            assert!(
                (nearest.distance_m - gate.distance_m).abs() < 30.0,
                "{} a {:.0} m: su mitad más cercana del eje está a {:.0} m, o sea en la otra pasada",
                gate.name,
                gate.distance_m,
                nearest.distance_m
            );
        }
    }
}

/// A straight road starts at its beginning: a later start has nothing to win.
#[test]
fn a_straight_road_starts_where_it_begins() {
    let roads = [road(1, vec![1, 2], &[(0.0, 0.0), (6000.0, 0.0)], false)];
    assert!((start_of(&roads, (0.0, 0.0), (6000.0, 0.0)) - 15.0).abs() < 1e-6);
}

/// The route begins on a bridge and goes on past a side road: the cars, the arch and the first
/// metres of the stage are clear of both, and not further than they need to be.
#[test]
fn the_start_is_moved_off_a_bridge_and_a_junction() {
    let roads = [
        road(1, vec![1, 2], &[(0.0, 0.0), (60.0, 0.0)], true),
        road(2, vec![2, 3], &[(60.0, 0.0), (90.0, 0.0)], false),
        road(3, vec![3, 4], &[(90.0, 0.0), (6000.0, 0.0)], false),
        road(4, vec![3, 5], &[(90.0, 0.0), (90.0, 300.0)], false),
    ];
    let start = start_of(&roads, (0.0, 0.0), (6000.0, 0.0));
    assert!((114.0..200.0).contains(&start), "start at {start} m");
}
