// SPDX-License-Identifier: AGPL-3.0-or-later

//! Rasante sobre un relieve grueso: fuera de los países con MDT propio el suelo es un modelo
//! global de 30 m, y una carretera no puede copiarlo celda a celda ni romperse en los cruces.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, ElevationSolution, GridTerrain, HighwayKind, Point2,
    Point3, RoadGraph, RoadInput, RoadSurfaceType, TerrainSampler, TrackMode,
};

const LENGTH_M: f64 = 1200.0;
const GRADE: f64 = 0.04;

fn base_height(x: f64) -> f64 {
    300.0 + GRADE * x
}

/// Relief of 30 m cells read without interpolating: one flat tread of thirty metres and a step of
/// its own at every cell edge, which is what the global model describes when it has no detail left
/// inside a cell. A profile that copies it inherits a bump every thirty metres.
struct CoarseDem {
    cell: f64,
    offset: f64,
}

impl TerrainSampler for CoarseDem {
    fn sample_height(&self, x: f64, _z: f64) -> f64 {
        let index = (x / self.cell).floor();
        base_height(index * self.cell) + self.offset
    }

    fn cell_size_m(&self) -> Option<f64> {
        Some(self.cell)
    }
}

/// A road along +x with a vertex every `spacing` metres.
fn straight_road_of(kind: HighwayKind, spacing: f64, length_m: f64) -> RoadInput {
    let count = (length_m / spacing).round() as usize;
    let mut points = Vec::new();
    let mut node_ids = Vec::new();
    for i in 0..=count {
        points.push(Point2::new(i as f64 * spacing, 0.0));
        node_ids.push(1 + i as u64);
    }
    RoadInput {
        id: 1,
        name: Some("tramo de prueba".to_string()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(7.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points,
    }
}

fn solve(terrain: &dyn TerrainSampler, roads: &[RoadInput]) -> ElevationSolution {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let _ = graph.solve_mode(&TrackMode::FreeRoam).expect("modo");
    ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas")
}

/// The solved polyline resampled every `step` metres.
fn resample(pts: &[Point3], step: f64) -> Vec<Point3> {
    let mut out = Vec::new();
    let mut acc = 0.0;
    let mut next = 0.0;
    for w in pts.windows(2) {
        let seg = w[0].xz().dist(w[1].xz());
        if seg <= 1e-9 {
            continue;
        }
        while next <= acc + seg {
            let t = (next - acc) / seg;
            out.push(Point3::new(
                w[0].x + (w[1].x - w[0].x) * t,
                w[0].y + (w[1].y - w[0].y) * t,
                w[0].z + (w[1].z - w[0].z) * t,
            ));
            next += step;
        }
        acc += seg;
    }
    out
}

/// Steps of `audit`, in metres: a height change between two consecutive samples that the local
/// grade does not explain, past `threshold`.
fn step_count(profile: &[f64], threshold: f64) -> usize {
    const HALF: usize = 5;
    let slopes: Vec<f64> = profile.windows(2).map(|w| w[1] - w[0]).collect();
    let mut count = 0;
    for i in 0..slopes.len() {
        let from = i.saturating_sub(HALF);
        let to = (i + HALF).min(slopes.len() - 1);
        let mut window: Vec<f64> = slopes[from..=to].to_vec();
        window.sort_by(|a, b| a.total_cmp(b));
        let trend = window[window.len() / 2];
        if (slopes[i] - trend).abs() > threshold {
            count += 1;
        }
    }
    count
}

/// Largest grade between two consecutive vertices of the solved polyline.
fn worst_grade(pts: &[Point3]) -> f64 {
    pts.windows(2)
        .map(|w| {
            let d = w[0].xz().dist(w[1].xz()).max(0.1);
            (w[1].y - w[0].y).abs() / d
        })
        .fold(0.0_f64, f64::max)
}

#[test]
fn thirty_metre_stair_steps_do_not_reach_the_profile() {
    // The global relief: cells of thirty metres, each one a flat tread with a step at its edge. The
    // profile may follow the grade, not the treads — even the one of a village street, whose window
    // is two metres and a half wide because with a fine model it does follow the ground from door
    // to door.
    let terrain = CoarseDem {
        cell: 30.0,
        offset: 0.0,
    };
    let road = straight_road_of(HighwayKind::Residential, 2.5, LENGTH_M);
    let solved = solve(&terrain, &[road]);
    let pts = resample(&solved.edge_points[0], 1.0);
    let heights: Vec<f64> = pts.iter().map(|p| p.y).collect();
    let steps = step_count(&heights, 0.05);
    assert_eq!(steps, 0, "el relieve de 30 m deja {steps} escalones de mas de 5 cm");

    let first = pts.first().unwrap();
    let last = pts.last().unwrap();
    let grade = (last.y - first.y) / (last.x - first.x);
    assert!(
        ((grade - GRADE) / GRADE).abs() < 0.1,
        "la cuesta de {GRADE} se tiene que conservar: {grade:.4}"
    );
}

#[test]
fn a_coarse_relief_is_averaged_over_one_of_its_cells() {
    // The same road over the same treads, read with a five-metre model: the window of its class of
    // road is what is left, because a fine model does not need the wider one.
    let road = straight_road_of(HighwayKind::Secondary, 13.0, LENGTH_M);
    let fine = GridTerrain::new(
        -5.0,
        -30.0,
        5.0,
        260,
        12,
        (0..12)
            .flat_map(|_| (0..260).map(|c| base_height(-5.0 + 5.0 * c as f64)))
            .collect(),
    )
    .expect("rejilla fina");
    let coarse = CoarseDem {
        cell: 30.0,
        offset: 0.0,
    };
    let fine_pts = resample(&solve(&fine, &[road.clone()]).edge_points[0], 1.0);
    let coarse_pts = resample(&solve(&coarse, &[road]).edge_points[0], 1.0);
    let fine_ripple = ripple(&fine_pts);
    let coarse_ripple = ripple(&coarse_pts);
    assert!(
        coarse_ripple <= fine_ripple + 0.02,
        "el perfil del relieve grueso no puede ondular mas que el del fino: {coarse_ripple:.3} m frente a {fine_ripple:.3} m"
    );
}

/// How far the profile leaves the straight line through its ends, in metres: the ripple of the
/// treads once the grade is taken out.
fn ripple(pts: &[Point3]) -> f64 {
    let first = pts.first().unwrap();
    let last = pts.last().unwrap();
    let span = (last.x - first.x).max(1e-9);
    let grade = (last.y - first.y) / span;
    pts.iter()
        .map(|p| (p.y - first.y - grade * (p.x - first.x)).abs())
        .fold(0.0_f64, f64::max)
}

#[test]
fn a_hairpin_over_a_step_in_the_relief_keeps_its_profile_smooth() {
    // A hairpin: two legs and the turn between them, which is where a mountain road climbs through
    // the sharpest bend it has. The relief steps thirty metres right at the apex, the way a coarse
    // model does at the border of a cell it never saw. The apex is the end
    // of both ways and no pass above moves it, so left as the ground puts it the grade starts every
    // one of them with a wall — and a hairpin is exactly the shape this must not cut.
    const APEX_X: f64 = 300.0;
    let step = |x: f64, _z: f64| base_height(x) + if x >= APEX_X { 30.0 } else { 0.0 };
    let terrain = move |x: f64, z: f64| step(x, z);
    let leg = |id: u64, from: (f64, f64), to: (f64, f64), first_node: u64| {
        let count = ((to.0 - from.0).hypot(to.1 - from.1) / 12.0).round() as usize;
        let mut points = Vec::new();
        let mut node_ids = Vec::new();
        for i in 0..=count {
            let t = i as f64 / count as f64;
            points.push(Point2::new(
                from.0 + (to.0 - from.0) * t,
                from.1 + (to.1 - from.1) * t,
            ));
            node_ids.push(first_node + i as u64);
        }
        RoadInput {
            id,
            name: Some("ramal de prueba".to_string()),
            kind: HighwayKind::Secondary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids,
            points,
        }
    };
    // Up one leg, round the turn, back down the other: the turn breaks more than 57° at each end, so
    // the apex is not a bend the through-node passes look at.
    let mut up = leg(1, (0.0, 0.0), (APEX_X, 0.0), 1);
    let mut turn = leg(2, (APEX_X, 0.0), (APEX_X + 4.0, 10.0), 1000);
    turn.points.push(Point2::new(APEX_X, 20.0));
    turn.node_ids.push(*turn.node_ids.last().unwrap() + 1);
    let mut back = leg(3, (APEX_X, 20.0), (0.0, 20.0), 2000);
    let apex = turn.node_ids[0];
    let last_up = up.node_ids.len() - 1;
    up.node_ids[last_up] = apex;
    back.node_ids[0] = *turn.node_ids.last().unwrap();
    let solved = solve(&terrain, &[up, turn, back]);
    for (index, points) in solved.edge_points.iter().enumerate() {
        let grade = worst_grade(points);
        assert!(
            grade <= 0.17,
            "la arista {index} empieza la horquilla con una pendiente de {grade:.2}"
        );
        let pts = resample(points, 1.0);
        let heights: Vec<f64> = pts.iter().map(|p| p.y).collect();
        let steps = step_count(&heights, 0.05);
        assert_eq!(steps, 0, "la arista {index} deja {steps} escalones en la horquilla");
    }
}
