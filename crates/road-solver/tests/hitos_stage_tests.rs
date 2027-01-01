// SPDX-License-Identifier: AGPL-3.0-or-later

//! A long stage of linked bends with nothing to fall off: the edge posts have to be there, at the
//! spacing the table of the OC 309/90 asks for, from the first metre of the straight to the last
//! metre of the last arc.

use terracorsa_road_solver::{
    barrier_marks_edge, solve_all, ElevationSolverConfig, HighwayKind, MeshGenConfig, Point2,
    RoadInput, RoadSurfaceType, StageWaypoint, TrackMode, DELINEATOR_BARRIER_MIN_RUN_M,
};

fn road(id: u64, kind: HighwayKind, node_ids: Vec<u64>, pts: Vec<(f64, f64)>) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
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

/// A stage of `bends` linked bends of `radius_m` turning `sweep_deg`, `leg_m` of straight between
/// them, laid along `+X` so it never crosses itself. Returns the polyline and its total length.
fn bendy_stage(bends: usize, radius_m: f64, sweep_deg: f64, leg_m: f64) -> (Vec<(f64, f64)>, f64) {
    let step = |x: f64, z: f64, heading: f64, distance: f64| {
        (x + distance * heading.cos(), z + distance * heading.sin())
    };
    let mut points = vec![(0.0, 0.0)];
    let (mut x, mut z) = (0.0_f64, 0.0_f64);
    let mut heading = 0.0_f64;
    let mut length = 0.0;
    let straight = leg_m / 5.0;
    let arc_steps = (sweep_deg / 5.0).round().max(1.0);
    let chord = 2.0 * radius_m * (sweep_deg.to_radians() / 2.0 / arc_steps).sin();
    for bend in 0..bends {
        (x, z) = step(x, z, heading, straight);
        points.push((x, z));
        length += straight;
        let turn = if bend % 2 == 0 { 1.0 } else { -1.0 };
        for _ in 0..arc_steps as usize {
            heading += turn * sweep_deg.to_radians() / arc_steps;
            (x, z) = step(x, z, heading, chord);
            points.push((x, z));
            length += chord;
        }
        (x, z) = step(x, z, heading, straight);
        points.push((x, z));
        length += straight;
    }
    (points, length)
}

/// Where a point falls on a polyline: its arc length along it and the signed side it stands on
/// (`true` for one margin, `false` for the other).
fn on_path(path: &[(f64, f64)], x: f64, z: f64) -> (f64, bool) {
    let mut best = (f64::INFINITY, 0.0, 0.0);
    let mut travelled = 0.0;
    for pair in path.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (dx, dz) = (b.0 - a.0, b.1 - a.1);
        let len2 = dx * dx + dz * dz;
        let len = len2.sqrt();
        let t = if len2 > 1e-9 {
            (((x - a.0) * dx + (z - a.1) * dz) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (px, pz) = (a.0 + dx * t, a.1 + dz * t);
        let distance = (px - x).hypot(pz - z);
        if distance < best.0 {
            let cross = dx * (z - a.1) - dz * (x - a.0);
            best = (distance, travelled + len * t, cross);
        }
        travelled += len;
    }
    (best.1, best.2 > 0.0)
}

/// Centres of the edge posts of a scene.
fn post_centres(scene: &terracorsa_road_solver::GeneratedScene) -> Vec<Point2> {
    let mut vertices: Vec<(f64, f64)> = Vec::new();
    for chunk in &scene.chunks {
        for mesh in chunk.meshes.iter() {
            if !mesh.name.starts_with("POST_delineator_") {
                continue;
            }
            for vertex in &mesh.vertices {
                vertices.push((f64::from(vertex.pos[0]), f64::from(vertex.pos[2])));
            }
        }
    }
    vertices.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut centres: Vec<Point2> = Vec::new();
    for (x, z) in vertices {
        if centres
            .iter()
            .any(|centre| (centre.x - x).hypot(centre.z - z) < 2.0)
        {
            continue;
        }
        centres.push(Point2::new(x, z));
    }
    centres
}

#[test]
fn a_long_stage_of_linked_bends_carries_its_posts_on_both_margins() {
    // A radius over the 150 m of the bionda's bend rule, so the outside of the arcs is not walled
    // and every margin is balized with posts along the whole stage.
    let (points, length) = bendy_stage(8, 200.0, 90.0, 150.0);
    let nodes: Vec<u64> = (0..points.len() as u64).collect();
    let last = *nodes.last().unwrap();
    let road = road(1, HighwayKind::Secondary, nodes, points.clone());
    // Ground level with the road: nothing to fall off, so no barrier takes the place of a post
    // anywhere along the stage.
    let terrain = |_x: f64, _z: f64| 100.0;
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(last)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("bendy solve");

    let posts = post_centres(&scene);
    // One post per margin every 50 m of tangent at the very least; the bends pull them closer.
    assert!(
        posts.len() as f64 >= length / 25.0,
        "una etapa de {length:.0} m lleva al menos un poste cada 50 m por lado ({:.0}), y hay {}",
        length / 25.0,
        posts.len()
    );

    for margin in [false, true] {
        let mut stations: Vec<f64> = posts
            .iter()
            .map(|post| on_path(&points, post.x, post.z))
            .filter(|(_, side)| *side == margin)
            .map(|(at, _)| at)
            .collect();
        stations.sort_by(f64::total_cmp);
        assert!(
            stations.len() >= 40,
            "el margen {margin} lleva sus postes a lo largo de toda la etapa: {}",
            stations.len()
        );
        let worst = stations
            .windows(2)
            .map(|pair| pair[1] - pair[0])
            .fold(0.0_f64, f64::max);
        // The spacing of a tangent is 50 m and the countdown is not reset where a bend starts, so a
        // step between the two bands is one spacing and a half at most. A hole of kilometres is
        // what the margin is tested for, and there is nothing here to justify one.
        assert!(
            worst <= 80.0,
            "sin barrera ni pueblo el hueco mayor es el paso de una banda a otra; el peor del margen {margin} es de {worst:.0} m en {length:.0} m de etapa"
        );
    }
}

/// A run of a few metres of beam is not a barrier: it is shorter than the two spacings a driver
/// reads as a wall beside him, so it does not take the edge post of its stretch with it. One station
/// every two metres of corridor, which is what a built road looks like.
#[test]
fn a_stub_of_barrier_does_not_mark_the_edge_but_a_run_does() {
    let along = |index: usize| index as f64 * 2.0;
    // Two stubs of eight metres among a tangent: neither is a barrier.
    let stubs: Vec<bool> = (0..50).map(|index| (10..14).contains(&index)).collect();
    let marked = barrier_marks_edge(&stubs, along, DELINEATOR_BARRIER_MIN_RUN_M);
    assert!(
        marked.iter().all(|flag| !*flag),
        "ocho metros de chapa no son una barrera: {marked:?}"
    );
    // Sixty metres of beam at 25 m of minimum: the beam marks its whole run and not one metre more.
    let run: Vec<bool> = (0..50).map(|index| (8..38).contains(&index)).collect();
    let marked = barrier_marks_edge(&run, along, DELINEATOR_BARRIER_MIN_RUN_M);
    assert!(marked[8..38].iter().all(|flag| *flag), "{marked:?}");
    assert!(!marked[0] && !marked[7] && !marked[38], "{marked:?}");
    // And the minimum itself counts: a run of 26 m marks the edge at 26 m and not at 27 m.
    let short: Vec<bool> = (0..50).map(|index| (10..23).contains(&index)).collect();
    assert!(
        barrier_marks_edge(&short, along, 26.0)
            .iter()
            .filter(|flag| **flag)
            .count()
            == 13,
        "un tramo de 26 m marca sus trece estaciones"
    );
    assert!(
        barrier_marks_edge(&short, along, 27.0)
            .iter()
            .all(|flag| !*flag),
        "por debajo del mínimo no marca el borde"
    );
}

