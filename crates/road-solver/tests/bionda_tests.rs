// SPDX-License-Identifier: AGPL-3.0-or-later

//! Biondas: dónde pone barrera el generador y cómo sale su malla.
//!
//! Los casos son los del encargo: una curva cerrada sobre un terraplén de 4 m, una recta llana y
//! dos calzadas paralelas a distinta cota.

use terracorsa_road_solver::{
    solve_all, ElevationSolverConfig, HighwayKind, MeshGenConfig, Point2, RoadInput,
    RoadSurfaceType, StageWaypoint, SurfaceKind, TrackMode,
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

/// Arco de `radius_m` alrededor de `(0, 0)` desde `from_deg` hasta `to_deg`, un punto cada 5°.
fn arc(radius_m: f64, from_deg: f64, to_deg: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut deg = from_deg;
    while deg <= to_deg + 1e-9 {
        let rad = deg.to_radians();
        out.push((radius_m * rad.cos(), radius_m * rad.sin()));
        deg += 5.0;
    }
    out
}

fn radius_of(pos: [f32; 3]) -> f64 {
    f64::from(pos[0]).hypot(f64::from(pos[2]))
}

#[test]
fn bionda_holds_the_outside_of_a_tight_bend_above_a_four_meter_drop() {
    // Curva de radio 80 m por el borde de una meseta: el terreno cae 4 m justo por fuera del
    // borde del firme y sigue llano por dentro.
    let points = arc(80.0, 0.0, 90.0);
    let nodes: Vec<u64> = (0..points.len() as u64).collect();
    let last = *nodes.last().unwrap();
    let road = road(1, HighwayKind::Tertiary, nodes, points);
    let terrain = move |x: f64, z: f64| if x.hypot(z) > 86.0 { 96.0 } else { 100.0 };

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
    .expect("bend solve");

    let meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let beams: Vec<_> = meshes
        .iter()
        .filter(|m| m.name.starts_with("guardrail_l_"))
        .collect();
    let colliders: Vec<_> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL_guardrail_l_"))
        .collect();
    assert!(
        !beams.is_empty(),
        "el exterior de una curva de 80 m sobre un terraplén de 4 m lleva bionda"
    );
    assert!(
        meshes
            .iter()
            .all(|m| !m.name.starts_with("1WALL_guardrail_r_") && !m.name.starts_with("guardrail_r_")),
        "el lado de dentro es una meseta: ahí no va bionda"
    );

    // Altura del borde exterior del firme: la viga va 0,83 m por encima (0,60 de hueco más la
    // chapa, menos los 8 cm que el arcén cae por debajo del asfalto).
    let edge_top = meshes
        .iter()
        .filter(|m| m.surface_kind == SurfaceKind::Road)
        .flat_map(|m| m.vertices.iter())
        .filter(|v| radius_of(v.pos) > 82.5)
        .map(|v| v.pos[1])
        .fold(f32::MIN, f32::max);

    for beam in &beams {
        assert_eq!(beam.material, "galvanised");
        assert!(!beam.is_physics, "la chapa se ve, el golpe lo para su bloque");
        let top = beam
            .vertices
            .iter()
            .map(|v| v.pos[1])
            .fold(f32::MIN, f32::max);
        let bottom = beam
            .vertices
            .iter()
            .map(|v| v.pos[1])
            .fold(f32::INFINITY, f32::min);
        assert!(
            (top - edge_top - 0.83).abs() < 0.08,
            "la viga tiene que ir a 0,75 m sobre el arcén (top {top}, borde {edge_top})"
        );
        // Extremos abatidos: la punta de la chapa baja al suelo y se entierra en el arcén.
        assert!(
            bottom < edge_top - 0.25,
            "los extremos de la bionda bajan al suelo, fondo {bottom}, borde {edge_top}"
        );
        for v in &beam.vertices {
            assert!(
                radius_of(v.pos) > 83.0,
                "ningún vértice de la bionda puede caer sobre la calzada: r={}",
                radius_of(v.pos)
            );
        }
    }

    // The collider: invisible, solid, its top at the top of the sheet and its foot buried, so a
    // side hit at speed cannot go through it or under it.
    assert!(!colliders.is_empty(), "la bionda tiene que colisionar (1WALL_)");
    for col in &colliders {
        assert!(col.is_physics && col.is_collision_only(), "{} se vería", col.name);
        let top = col.vertices.iter().map(|v| v.pos[1]).fold(f32::MIN, f32::max);
        let bottom = col.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
        assert!(
            (top - edge_top - 0.83).abs() < 0.08,
            "el bloque llega a lo alto de la chapa (top {top}, borde {edge_top})"
        );
        assert!(bottom < edge_top - 0.8, "el bloque se entierra bajo el arcén: {bottom}");
    }

    let posts: Vec<_> = meshes
        .iter()
        .filter(|m| m.name.starts_with("guardrail_posts_"))
        .collect();
    let post = posts.first().expect("la bionda lleva postes");
    assert_eq!(
        post.vertices.len() % 20,
        0,
        "los postes son cajas de 20 vértices"
    );
    assert!(
        post.vertices.len() >= 20 * 20,
        "un arco de 126 m lleva un poste cada 4 m, no {}",
        post.vertices.len() / 20
    );
    for v in &post.vertices {
        assert!(
            radius_of(v.pos) > 83.0,
            "un poste no puede sobresalir a la calzada: r={}",
            radius_of(v.pos)
        );
    }
}

#[test]
fn flat_straight_gets_no_bionda() {
    let road = road(
        1,
        HighwayKind::Secondary,
        vec![0, 1, 2],
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    let terrain = |_x: f64, _z: f64| 100.0;
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(2)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("straight solve");
    let meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    assert!(
        meshes.iter().all(|m| m.material != "galvanised"),
        "una recta llana sin desnivel no lleva bionda"
    );
}

#[test]
fn parallel_carriageways_at_different_levels_get_a_bionda_on_the_drop_side() {
    // Dos calzadas paralelas a 2,5 m de cota: la de arriba lleva bionda del lado del desnivel y
    // nada del lado del monte.
    let upper = road(
        1,
        HighwayKind::Secondary,
        vec![0, 1],
        vec![(-5.0, 0.0), (-5.0, 300.0)],
    );
    let lower = road(
        2,
        HighwayKind::Secondary,
        vec![2, 3],
        vec![(5.0, 0.0), (5.0, 300.0)],
    );
    let terrain = |x: f64, _z: f64| if x < 0.0 { 100.0 } else { 97.5 };
    let (_, _, _, scene) = solve_all(
        &[upper, lower],
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("parallel solve");
    let meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    let rails: Vec<_> = meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL_guardrail_"))
        .collect();
    assert!(
        !rails.is_empty(),
        "el desnivel entre las dos calzadas lleva bionda"
    );
    for rail in rails {
        for v in &rail.vertices {
            assert!(
                f64::from(v.pos[0]) > -2.2,
                "la bionda va del lado del desnivel, y este vértice de {} cae en el monte: x={}",
                rail.name,
                v.pos[0]
            );
        }
    }
}

/// The drop of the OC 35/2014 is measured across the band where the embankment starts, not at a
/// single point four metres out: a slope that only begins seven metres off the edge still gets a
/// barrier.
#[test]
fn a_four_meter_drop_that_starts_beyond_the_shoulder_still_gets_a_bionda() {
    // 200 m of tangent on the hillside: the ground only drops from 8 m off the axis (4.5 m beyond
    // the asphalt edge), so a single probe 4 m off the edge would see nothing.
    let road = road(
        1,
        HighwayKind::Secondary,
        vec![0, 1, 2],
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    let terrain = |_x: f64, z: f64| if z.abs() > 8.0 { 96.0 } else { 100.0 };
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(2)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("shelf solve");
    let meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    assert!(
        meshes.iter().any(|m| m.name.starts_with("guardrail_l_")),
        "un desnivel de 4 m que arranca pasado el arcén lleva bionda en ese lado"
    );
    assert!(
        meshes.iter().any(|m| m.name.starts_with("guardrail_r_")),
        "el otro lado es el mismo talud y también la lleva"
    );
}

/// Two barrier runs less than 50 m apart are joined into one (OC 35/2014 §6.1.4): a flat knoll in
/// the middle of the embankment does not open a hole the car drives through.
#[test]
fn two_barrier_runs_closer_than_fifty_metres_are_joined_into_one() {
    let road = road(
        1,
        HighwayKind::Secondary,
        vec![0, 1, 2],
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    // Embankment everywhere except for a flat 30 m strip halfway along.
    let terrain = |x: f64, _z: f64| {
        let flat = (95.0..125.0).contains(&x);
        if flat {
            100.0
        } else {
            96.0
        }
    };
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(2)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("gapped solve");
    let meshes: Vec<_> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    // A joined run still carries sheet in the middle of the flat gap; two loose runs leave an empty
    // opening there between their two ramped-down ends.
    let beam_vertices_in_gap = meshes
        .iter()
        .filter(|m| m.name.starts_with("guardrail_l_"))
        .flat_map(|m| m.vertices.iter())
        .filter(|v| (105.0..115.0).contains(&f64::from(v.pos[0])))
        .count();
    assert!(
        beam_vertices_in_gap > 0,
        "los tramos separados por 30 m se enlazan: la viga tiene que seguir pasando por el centro \
         del hueco"
    );
}
