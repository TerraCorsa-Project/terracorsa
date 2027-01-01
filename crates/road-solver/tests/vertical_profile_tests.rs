// SPDX-License-Identifier: AGPL-3.0-or-later

//! Rasante de la calzada: el perfil vertical de una carretera real es una sucesión de acuerdos
//! parabólicos suaves. El ruido de longitud de onda corta del MDT no puede llegar al perfil
//! resuelto.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, ElevationSolution, GridTerrain, HighwayKind, Point2,
    Point3, RoadGraph, RoadInput, RoadSurfaceType, TerrainSampler, TrackMode,
};

const GRADE: f64 = 0.05;
const START_X: f64 = 0.0;
const LENGTH_M: f64 = 1300.0;

fn base_height(x: f64) -> f64 {
    40.0 + GRADE * x
}

/// A DEM with the 5 m cells an IGN MDT05 has, sampling `profile` at the cell centres.
fn dem(profile: impl Fn(f64) -> f64) -> GridTerrain {
    const CELL: f64 = 5.0;
    let cols = 320;
    let rows = 24;
    let mut heights = Vec::with_capacity(cols * rows);
    for _r in 0..rows {
        for c in 0..cols {
            let x = -CELL + c as f64 * CELL;
            heights.push(profile(x));
        }
    }
    GridTerrain::new(-CELL, -60.0, CELL, cols, rows, heights).expect("rejilla DEM")
}

/// The grade plus a 2 m ripple 10 cm high, phase-shifted so the 5 m DEM cells do not all land on
/// its zeroes: the fine noise a LiDAR DEM carries once it is resampled.
fn rippled(x: f64) -> f64 {
    base_height(x) + 0.10 * (std::f64::consts::PI * x + 0.7).sin()
}

/// A road along +x with a vertex every `spacing` metres.
fn straight_road_of(kind: HighwayKind, spacing: f64) -> RoadInput {
    let count = (LENGTH_M / spacing).round() as usize;
    let mut points = Vec::new();
    let mut node_ids = Vec::new();
    for i in 0..=count {
        points.push((START_X + i as f64 * spacing, 0.0));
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
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn solve(terrain: &dyn TerrainSampler, spacing: f64) -> ElevationSolution {
    solve_kind(terrain, HighwayKind::Secondary, spacing)
}

fn solve_kind(terrain: &dyn TerrainSampler, kind: HighwayKind, spacing: f64) -> ElevationSolution {
    let road = straight_road_of(kind, spacing);
    let graph = RoadGraph::from_roads(&[road]).expect("grafo");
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

/// Largest second difference of the resampled profile: an isolated step, in metres.
fn max_step(pts: &[Point3]) -> f64 {
    pts.windows(3)
        .map(|w| w[1].y - 0.5 * (w[0].y + w[2].y))
        .fold(0.0_f64, |m, v| m.max(v.abs()))
}

#[test]
fn two_metre_dem_ripple_never_reaches_the_solved_profile() {
    let terrain = dem(rippled);
    let pts = resample(&solve(&terrain, 13.0).edge_points[0], 0.5);
    // The ends of the axis have no neighbours of their own to average against: the filter extends
    // the line along its bearing there, which leaves a few centimetres on the first metres.
    let max_residual = pts
        .iter()
        .filter(|p| p.x > START_X + 40.0 && p.x < START_X + LENGTH_M - 40.0)
        .map(|p| (p.y - base_height(p.x)).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        max_residual < 0.01,
        "un ruido de 2 m y 10 cm no puede dejar mas de 1 cm en el perfil: {max_residual:.4} m"
    );

    let first = pts.first().unwrap();
    let last = pts.last().unwrap();
    let solved_grade = (last.y - first.y) / (last.x - first.x);
    let grade_error = ((solved_grade - GRADE) / GRADE).abs();
    assert!(
        grade_error < 0.02,
        "la cuesta real se tiene que conservar: {solved_grade:.5} frente a {GRADE:.5}"
    );
}

#[test]
fn short_dem_steps_are_ironed_out_of_the_rasante() {
    // 80 cm of the DEM 12 m long, the shape the MDT05 shows over a road that crosses a ditch or
    // an embankment: the rasante goes over it with a vertical curve, it does not copy the step.
    let step = |x: f64| {
        let in_step = (600.0..612.0).contains(&x);
        rippled(x) + if in_step { 0.80 } else { 0.0 }
    };
    let pts = resample(&solve(&dem(step), 10.0).edge_points[0], 1.0);
    // Curvature of the solved polyline, 1/m, on its own vertices: a passenger feels v²·κ, and a
    // road is built from vertical curves of a kilometre and up, so 1/1000 is the sharpest bend a
    // road may have.
    let solved = solve(&dem(step), 10.0);
    let poly = &solved.edge_points[0];
    let worst_curvature = poly
        .windows(3)
        .map(|w| {
            let d = 0.5 * (w[0].xz().dist(w[1].xz()) + w[1].xz().dist(w[2].xz())).max(0.5);
            (w[0].y - 2.0 * w[1].y + w[2].y).abs() / (d * d)
        })
        .fold(0.0_f64, f64::max);
    let worst_deviation = poly
        .iter()
        .filter(|p| (560.0..660.0).contains(&p.x))
        .map(|p| (p.y - base_height(p.x)).abs())
        .fold(0.0_f64, f64::max);
    println!(
        "curvatura {worst_curvature:.5} 1/m, desvio {worst_deviation:.4} m, vertices {}",
        poly.len()
    );
    assert!(
        worst_curvature <= 1.0 / 1000.0,
        "el escalon de 12 m y 80 cm del MDT deja una curvatura de {worst_curvature:.5} 1/m"
    );
    let biggest_step = max_step(&pts);
    assert!(
        biggest_step <= 0.03,
        "escalon de {biggest_step:.4} m entre muestras consecutivas de 0,5 m"
    );
}

#[test]
fn a_real_vertical_curve_is_kept() {
    // Crest with Kv = 2000 m: the grade goes from +5 % to -5 % over 200 m. That is a real road
    // feature and the solver must reproduce it, not flatten it.
    const KV: f64 = 2000.0;
    // The vertical curve runs from x = 400 to x = 600: 200 m at Kv 2000 turns +5 % into -5 %,
    // and the road keeps descending at -5 % afterwards.
    let value_at_600 = base_height(600.0) - 0.5 * 200.0 * 200.0 / KV;
    let crest = |x: f64| {
        if x <= 600.0 {
            let past_crest = (x - 400.0).max(0.0);
            base_height(x) - 0.5 * past_crest * past_crest / KV
        } else {
            value_at_600 - GRADE * (x - 600.0)
        }
    };
    let terrain = dem(crest);
    let pts = resample(&solve(&terrain, 10.0).edge_points[0], 0.5);
    let worst = pts
        .iter()
        .filter(|p| (20.0..=400.0).contains(&p.x))
        .map(|p| (p.y - crest(p.x)).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        worst < 0.10,
        "un acuerdo vertical real (Kv 2000 m) no se puede aplanar: desvio {worst:.4} m"
    );
    // Y las dos rampas siguen teniendo su pendiente: el acuerdo no puede comerse la cuesta.
    let grade_at = |x: f64| {
        let a = pts.iter().find(|p| p.x >= x - 0.5).unwrap();
        let b = pts.iter().rev().find(|p| p.x <= x + 0.5).unwrap();
        (b.y - a.y) / (b.x - a.x)
    };
    for (x, expected) in [(300.0, GRADE), (700.0, -GRADE)] {
        let got = grade_at(x);
        assert!(
            (got - expected).abs() < 0.005,
            "pendiente en el m {x}: {got:.4} frente a {expected:.4}"
        );
    }
}

#[test]
fn an_urban_street_keeps_an_eight_metre_repecho_of_the_ground() {
    // A village street where the ground steps up 55 cm in eight metres between two houses: the
    // MDT05 sees it (2-5 m cells) and a street that climbs it must keep the shape, not iron it
    // into a 30 m ramp. 55 cm over 8 m is a 7 % grade, well inside what a street may have.
    const RISE: f64 = 0.55;
    const RAMP: f64 = 8.0;
    let top = 600.0 + RAMP;
    let repecho = |x: f64| {
        if x <= 600.0 {
            base_height(x)
        } else if x >= top {
            base_height(x) + RISE
        } else {
            base_height(x) + RISE * (x - 600.0) / RAMP
        }
    };
    let solved = solve_kind(&dem(repecho), HighwayKind::Residential, 4.0);
    let pts = resample(&solved.edge_points[0], 0.5);
    let y_at = |x: f64| {
        pts.iter()
            .min_by(|a, b| (a.x - x).abs().total_cmp(&(b.x - x).abs()))
            .expect("perfil")
            .y
    };
    // Lo que el repecho añade dentro de sus ocho metros, por encima de la pendiente que traía
    // la calle: es el desnivel que el suavizado no puede comerse.
    let solved_extra = (y_at(top) - y_at(600.0)) - GRADE * RAMP;
    assert!(
        solved_extra >= 0.70 * RISE,
        "el repecho de 8 m y {RISE} m se queda en {solved_extra:.3} m ({:.0} %)",
        100.0 * solved_extra / RISE
    );
    let step = max_step(&pts);
    assert!(
        step <= 0.03,
        "el repecho no puede meter un escalón de {step:.4} m entre muestras de 0,5 m"
    );
}

/// The grade plus 0.3 m bumps every 35 m: what the MDT05 shows under a country road through
/// farmland (measured on a generated route: crests every 20-30 m that launched a car).
fn farmland(x: f64) -> f64 {
    base_height(x) + 0.30 * (2.0 * std::f64::consts::PI * x / 35.0).sin()
}

/// A tertiary road along +x cut into 150 m edges by a track that leaves it every 150 m.
fn country_road_with_tracks() -> RoadGraph {
    let mut main = straight_road_of(HighwayKind::Tertiary, 5.0);
    main.name = None;
    let mut roads = Vec::new();
    for (k, i) in (30..main.points.len() - 1).step_by(30).enumerate() {
        let at = main.points[i];
        roads.push(RoadInput {
            id: 100 + k as u64,
            name: None,
            kind: HighwayKind::Track,
            surface: RoadSurfaceType::Dirt,
            lanes: 1,
            width_m: Some(3.0),
            oneway: false,
            bridge: false,
            bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![main.node_ids[i], 10_000 + k as u64],
            points: vec![at, Point2::new(at.x, at.z + 40.0)],
        });
    }
    roads.push(main);
    RoadGraph::from_roads(&roads).expect("grafo")
}

/// Sharpest crest or sag of the tertiary road's profile, as `1/Kv` over a 10 m chord.
fn worst_curvature(graph: &RoadGraph, solution: &ElevationSolution) -> f64 {
    let mut pts: Vec<Point3> = graph
        .edges
        .iter()
        .filter(|e| e.kind == HighwayKind::Tertiary)
        .flat_map(|e| solution.edge_points[e.idx].iter().copied())
        .collect();
    pts.sort_by(|a, b| a.x.total_cmp(&b.x));
    pts.dedup_by(|a, b| (a.x - b.x).abs() < 1e-6);
    let pts = resample(&pts, 1.0);
    let inner: Vec<&Point3> = pts
        .iter()
        .filter(|p| p.x > START_X + 40.0 && p.x < START_X + LENGTH_M - 40.0)
        .collect();
    inner
        .windows(11)
        .map(|w| ((w[0].y - 2.0 * w[5].y + w[10].y) / 25.0).abs())
        .fold(0.0_f64, f64::max)
}

#[test]
fn a_country_road_cut_by_tracks_keeps_its_vertical_curves() {
    let terrain = dem(farmland);
    let graph = country_road_with_tracks();
    assert!(graph
        .edges
        .iter()
        .filter(|e| e.kind == HighwayKind::Tertiary)
        .all(|e| e.length_m <= 200.0));
    let config = ElevationSolverConfig::default();
    let kv = config.minor_road_profile.min_vertical_curve_kv_m;

    // Out in the fields (no edge runs through a village) the short edges are a country road, and
    // the junction with each track is a point of its profile like any other.
    let rural = ElevationSolver::new(config.clone())
        .with_village_edges(Default::default())
        .solve(&graph, &terrain)
        .expect("cotas");
    let rural_curv = worst_curvature(&graph, &rural);
    assert!(
        rural_curv <= 1.25 / kv,
        "la carretera entre campos tiene un acuerdo de Kv {:.0} m (mínimo {kv:.0} m)",
        1.0 / rural_curv
    );

    // The same edges inside a village are streets and keep more of the ground.
    let village: std::collections::HashSet<usize> = graph.edges.iter().map(|e| e.idx).collect();
    let street = ElevationSolver::new(config)
        .with_village_edges(village)
        .solve(&graph, &terrain)
        .expect("cotas");
    assert!(
        worst_curvature(&graph, &street) > 2.0 * rural_curv,
        "dentro del pueblo la calle debe seguir más el terreno"
    );
}

#[test]
fn a_mountain_road_climbing_eleven_percent_has_no_step() {
    // A secondary road up a valley side at 11 %, as some mountain stages are: the grade limit
    // has to let it climb evenly instead of falling behind the ground and catching up in a ramp.
    const STEEP: f64 = 0.11;
    let terrain = dem(|x| 40.0 + STEEP * x);
    let pts = resample(&solve(&terrain, 10.0).edge_points[0], 10.0);
    let worst = pts
        .windows(2)
        .map(|w| ((w[1].y - w[0].y) / (w[1].x - w[0].x)).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        worst < STEEP + 0.015,
        "la carretera de montaña sube a saltos: tramo al {:.1} % en una cuesta del {:.0} %",
        worst * 100.0,
        STEEP * 100.0
    );
}

/// The ground of a ravine a lane runs along: a bank a metre high across fourteen metres every
/// seventy, the swell of the hillside and the grain of a 5 m cell DEM. What a graded lane has to
/// iron out of its rasante is the bank, not the hillside.
fn ravine_ground(x: f64) -> f64 {
    let phase = x.rem_euclid(70.0);
    let bank = if phase < 14.0 {
        (std::f64::consts::PI * phase / 14.0).sin()
    } else {
        0.0
    };
    let cell = ((x / 5.0).floor() as i64).rem_euclid(4096) as u64;
    let grain = ((cell.wrapping_mul(2_654_435_761) >> 13) & 0x3ff) as f64 / 1023.0 - 0.5;
    base_height(x) + bank + 0.15 * (2.0 * std::f64::consts::PI * x / 45.0).sin() + 0.5 * grain
}

/// A hill whose top is forty metres long: the ground climbs 1,5 % to it, runs level for forty
/// metres and falls away again. The lane has to crown that top, not cut through it.
fn forty_metre_top(x: f64) -> f64 {
    const RISE: f64 = 0.015;
    const SIDE: f64 = 40.0;
    let top = 600.0 + SIDE;
    if x <= 600.0 {
        base_height(x)
    } else if x <= top {
        base_height(x) + RISE * (x - 600.0)
    } else if x <= top + SIDE {
        base_height(x) + RISE * SIDE
    } else {
        base_height(x) + RISE * SIDE - RISE * (x - top - SIDE)
    }
}

/// What the profile keeps of the waves shorter than `half_window_m` metres: the same high pass
/// `terracorsa audit` measures a built stage with.
fn high_pass_p95(pts: &[Point3], half_window_m: usize) -> f64 {
    let mut sizes = Vec::new();
    for (i, p) in pts.iter().enumerate() {
        if i < half_window_m || i + half_window_m >= pts.len() {
            continue;
        }
        // Closer than the window to either end of the axis the road is measured against itself.
        if p.x < START_X + 60.0 || p.x > START_X + LENGTH_M - 60.0 {
            continue;
        }
        let from = &pts[i - half_window_m..=i + half_window_m];
        let mean = from.iter().map(|q| q.y).sum::<f64>() / from.len() as f64;
        sizes.push((p.y - mean).abs());
    }
    sizes.sort_by(f64::total_cmp);
    if sizes.is_empty() {
        return 0.0;
    }
    let rank = 0.95 * (sizes.len() - 1) as f64;
    let low = rank.floor() as usize;
    let high = rank.ceil() as usize;
    sizes[low] + (sizes[high] - sizes[low]) * (rank - low as f64)
}

/// An unpaved track is graded: the banks and the swell of the ground beside it never reach the
/// lane, and what is left on it is the couple of centimetres of washboard a paved road here would
/// keep, not the hillside copied into the rasante.
///
/// Measured on a built stage before this, a dirt lane carried eleven centimetres of it and threw
/// the car around every metre; the same lane now carries seven, and four of the short waves.
#[test]
fn a_dirt_lane_is_graded_like_a_paved_road() {
    let mut road = straight_road_of(HighwayKind::Track, 6.0);
    road.surface = RoadSurfaceType::Dirt;
    road.lanes = 1;
    road.width_m = None;
    let graph = RoadGraph::from_roads(&[road]).expect("grafo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &dem(ravine_ground))
        .expect("cotas");
    let pts = resample(&elevations.edge_points[0], 1.0);
    let rough = high_pass_p95(&pts, 20);
    println!("pista de tierra: hp95 {rough:.3} m");
    assert!(
        rough <= 0.03,
        "la pista copia los bancos del barranco: aspereza p95 {:.1} cm",
        rough * 100.0
    );
    // It is graded, not flattened onto a straight ramp: the climb of the hillside is still there.
    let inner: Vec<&Point3> = pts
        .iter()
        .filter(|p| p.x > START_X + 60.0 && p.x < START_X + LENGTH_M - 60.0)
        .collect();
    let first = inner.first().expect("perfil");
    let last = inner.last().expect("perfil");
    let solved_grade = (last.y - first.y) / (last.x - first.x);
    assert!(
        (solved_grade - GRADE).abs() < 0.02 * GRADE,
        "la cuesta de la ladera se tiene que conservar: {solved_grade:.4} frente a {GRADE:.4}"
    );
}

/// The same ground under a paved road: an unpaved lane is no rougher than the asphalt, and the
/// roads that were already smooth keep the profile they had.
#[test]
fn a_paved_road_keeps_its_own_profile() {
    let graph = RoadGraph::from_roads(&[straight_road_of(HighwayKind::Secondary, 6.0)])
        .expect("grafo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &dem(ravine_ground))
        .expect("cotas");
    let pts = resample(&elevations.edge_points[0], 1.0);
    let paved = high_pass_p95(&pts, 20);
    assert!(
        paved <= 0.03,
        "una carretera asfaltada no puede copiar los bancos del barranco: aspereza p95 {:.1} cm",
        paved * 100.0
    );

    let mut lane = straight_road_of(HighwayKind::Track, 6.0);
    lane.surface = RoadSurfaceType::Dirt;
    let lane_graph = RoadGraph::from_roads(&[lane]).expect("grafo");
    let lane_elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&lane_graph, &dem(ravine_ground))
        .expect("cotas");
    let unpaved = high_pass_p95(&resample(&lane_elevations.edge_points[0], 1.0), 20);
    assert!(
        unpaved <= paved + 0.01,
        "la pista se queda más áspera que el asfalto sobre el mismo terreno: {:.1} frente a {:.1} cm",
        unpaved * 100.0,
        paved * 100.0
    );

    // And each class keeps its own tuning: the graded profile is the track's, not everybody's.
    let config = ElevationSolverConfig::default();
    assert_eq!(
        config.tuning_for_place(HighwayKind::Secondary, false),
        config.tuning_for_place(HighwayKind::Motorway, false)
    );
    assert_eq!(
        config.tuning_for_place(HighwayKind::Tertiary, false),
        config.minor_road_profile
    );
    assert_eq!(
        config.tuning_for_place(HighwayKind::Track, false),
        config.track_profile
    );
    assert_ne!(config.track_profile, config.minor_road_profile);
}

/// Grading the lane does not flatten the ground it crowns: the forty-metre top of a hill survives.
#[test]
fn a_real_forty_metre_top_survives_under_a_dirt_lane() {
    let mut road = straight_road_of(HighwayKind::Track, 6.0);
    road.surface = RoadSurfaceType::Dirt;
    let graph = RoadGraph::from_roads(&[road]).expect("grafo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &dem(forty_metre_top))
        .expect("cotas");
    let pts = resample(&elevations.edge_points[0], 0.5);
    let y_at = |x: f64| {
        pts.iter()
            .min_by(|a, b| (a.x - x).abs().total_cmp(&(b.x - x).abs()))
            .expect("perfil")
            .y
    };
    // The top is kept where the ground has it, and it is a top: the middle of the level forty
    // metres sits above the point where the climb becomes the top.
    let worst = [645.0, 660.0, 675.0]
        .into_iter()
        .map(|x| (y_at(x) - ground_at(forty_metre_top, x)).abs())
        .fold(0.0_f64, f64::max);
    let crown = (y_at(660.0) - y_at(600.0)) - GRADE * 60.0;
    println!("cima de 40 m: el firme sube {crown:.3} m, desvío máximo {worst:.3} m");
    assert!(
        crown >= 0.45,
        "la cima de la loma se aplana: sube {crown:.2} m donde el terreno sube 0,60 m"
    );
    assert!(
        worst <= 0.25,
        "la cima se aparta {worst:.2} m del terreno que corona"
    );
    let step = max_step(&pts);
    assert!(step <= 0.03, "la cima deja un escalón de {step:.4} m");
}

/// The height of the DEM at `x`, which is what the solver's data term sees.
fn ground_at(profile: impl Fn(f64) -> f64, x: f64) -> f64 {
    profile(x)
}

