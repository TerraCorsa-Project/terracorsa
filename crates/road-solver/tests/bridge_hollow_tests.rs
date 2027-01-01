// SPDX-License-Identifier: AGPL-3.0-or-later

//! A short bridge over a creek and a road bridge over a footpath: in both the road keeps its
//! level. It does not dive into the creek valley, and it is not lifted for a walker below.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GridTerrain, HighwayKind, Point2, RoadGraph,
    RoadInput, RoadSurfaceType,
};

const GROUND: f64 = 80.0;
const CELL: f64 = 5.0;

/// A DEM with 5 m cells along +x, flat at `GROUND` but for `hollow(x)` metres taken out.
fn dem(hollow: impl Fn(f64) -> f64) -> GridTerrain {
    let (cols, rows) = (300, 40);
    let mut heights = Vec::with_capacity(cols * rows);
    for _ in 0..rows {
        for c in 0..cols {
            heights.push(GROUND - hollow(-CELL + c as f64 * CELL));
        }
    }
    GridTerrain::new(-CELL, -100.0, CELL, cols, rows, heights).expect("rejilla DEM")
}

fn way(id: u64, kind: HighwayKind, bridge: bool, nodes: Vec<u64>, points: Vec<(f64, f64)>) -> RoadInput {
    RoadInput {
        id,
        name: None,
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(if kind.is_drivable() { 7.0 } else { 2.0 }),
        oneway: false,
        bridge,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: i32::from(bridge),
        node_ids: nodes,
        points: points.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    }
}

/// A main road along +x from 0 to 1300 m with a bridge from `a` to `b`.
fn road_with_bridge(a: f64, b: f64) -> Vec<RoadInput> {
    let line = |from: f64, to: f64, first_id: u64| -> (Vec<u64>, Vec<(f64, f64)>) {
        let n = ((to - from) / 10.0).ceil() as usize;
        let ids = (0..=n).map(|i| first_id + i as u64).collect();
        let pts = (0..=n).map(|i| (from + (to - from) * i as f64 / n as f64, 0.0)).collect();
        (ids, pts)
    };
    let (mut ia, pa) = line(0.0, a, 1);
    let (mut ib, pb) = line(b, 1300.0, 5000);
    let bridge_ids = vec![*ia.last().unwrap(), ib[0]];
    vec![
        way(1, HighwayKind::Primary, false, ia, pa),
        way(2, HighwayKind::Primary, true, bridge_ids, vec![(a, 0.0), (b, 0.0)]),
        way(3, HighwayKind::Primary, false, ib, pb),
    ]
}

/// Highest and lowest solved height of the main road between `x0` and `x1`.
fn main_road_range(roads: &[RoadInput], terrain: &GridTerrain, x0: f64, x1: f64) -> (f64, f64) {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let solved = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas");
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for edge in graph.edges.iter().filter(|e| e.kind == HighwayKind::Primary) {
        for p in &solved.edge_points[edge.idx] {
            if p.x >= x0 && p.x <= x1 {
                lo = lo.min(p.y);
                hi = hi.max(p.y);
            }
        }
    }
    (lo, hi)
}

#[test]
fn a_short_bridge_rides_over_the_creek_valley() {
    // A 27 m bridge in a 120 m wide, 2.6 m deep creek valley: its ends are well down the slope.
    let valley = |x: f64| {
        let d = (x - 615.0).abs();
        if d < 60.0 {
            2.6 * 0.5 * (1.0 + (std::f64::consts::PI * d / 60.0).cos())
        } else {
            0.0
        }
    };
    let roads = road_with_bridge(601.5, 628.5);
    let (lo, hi) = main_road_range(&roads, &dem(valley), 450.0, 780.0);
    assert!(
        GROUND - lo < 0.4 && hi - GROUND < 0.4,
        "la carretera baja a la vaguada del arroyo: {lo:.2}..{hi:.2} m (terreno a {GROUND} m)"
    );
}

#[test]
fn a_road_bridge_is_not_lifted_over_a_footpath() {
    // Flat ground; a footpath runs under the bridge, across the road.
    let mut roads = road_with_bridge(600.0, 630.0);
    roads.push(way(
        9,
        HighwayKind::Footway,
        false,
        vec![9001, 9002, 9003, 9004, 9005],
        vec![(615.0, -80.0), (615.0, -40.0), (615.0, 0.0), (615.0, 40.0), (615.0, 80.0)],
    ));
    let (lo, hi) = main_road_range(&roads, &dem(|_| 0.0), 450.0, 780.0);
    assert!(
        hi - GROUND < 0.4 && GROUND - lo < 0.4,
        "el puente de la carretera se levanta sobre el paseo: {lo:.2}..{hi:.2} m (terreno a {GROUND} m)"
    );
}
