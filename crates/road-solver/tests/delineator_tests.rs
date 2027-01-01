// SPDX-License-Identifier: AGPL-3.0-or-later

//! Edge posts: a rural tangent carries one post every 50 m on both margins, a tight bend pulls them
//! closer, and inside a village there is none.

use terracorsa_road_solver::{
    solve_all, ElevationSolver, ElevationSolverConfig, HighwayKind, MeshGenConfig, MeshGenerator,
    Point2, RoadGraph, RoadInput, RoadStreetTags, RoadSurfaceType, SidewalkTag, StageWaypoint,
    StreetAnnotations, TrackMode,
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

/// Centres of the edge posts of a scene.
///
/// Each post is a loose box 12 cm wide, so grouping the vertices closer than a metre is enough:
/// two posts are never that close (the shortest spacing the norm asks for is 10 m).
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
            .any(|centre| (centre.x - x).hypot(centre.z - z) < 1.0)
        {
            continue;
        }
        centres.push(Point2::new(x, z));
    }
    centres
}

#[test]
fn a_straight_rural_road_gets_a_post_every_fifty_metres_on_both_sides() {
    let points: Vec<(f64, f64)> = (0..=10).map(|i| (i as f64 * 50.0, 0.0)).collect();
    let road = road(1, HighwayKind::Secondary, (0..=10).collect(), points);
    let terrain = |_x: f64, _z: f64| 100.0;
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        &terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(10)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("straight solve");

    let posts = post_centres(&scene);
    eprintln!("posts = {posts:?}");
    let left: Vec<f64> = posts
        .iter()
        .filter(|p| p.z < -1.0)
        .map(|p| p.x)
        .collect();
    let right: Vec<f64> = posts
        .iter()
        .filter(|p| p.z > 1.0)
        .map(|p| p.x)
        .collect();
    assert!(
        left.len() >= 8 && right.len() >= 8,
        "500 m de recta llevan un poste cada 50 m por lado: izquierda {}, derecha {}",
        left.len(),
        right.len()
    );
    eprintln!("left = {left:?}");
    eprintln!("right = {right:?}");
    for side in [&left, &right] {
        let mut sorted = side.clone();
        sorted.sort_by(f64::total_cmp);
        let gaps: Vec<f64> = sorted.windows(2).map(|w| w[1] - w[0]).collect();
        for gap in gaps {
            assert!(
                (gap - 50.0).abs() < 6.0,
                "en recta los postes van cada 50 m, y aquí el hueco es de {gap} m"
            );
        }
    }
}

#[test]
fn a_tight_bend_pulls_the_posts_closer_than_the_straight_does() {
    // 200 m of tangent running into an arc of 120 m radius turning 90°: the table of the OC 309/90
    // asks for 12.5 m through the arc against the 50 m of the tangent.
    let mut points: Vec<(f64, f64)> = (0..=4).map(|i| (-200.0 + i as f64 * 50.0, 0.0)).collect();
    points.extend(arc(120.0, 0.0, 90.0));
    let nodes: Vec<u64> = (0..points.len() as u64).collect();
    let last = *nodes.last().unwrap();
    let road = road(1, HighwayKind::Secondary, nodes, points);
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
    .expect("bend solve");

    let posts = post_centres(&scene);
    let in_bend: Vec<f64> = posts
        .iter()
        .filter(|p| p.x > 1.0 && p.z > 1.0)
        .map(|p| p.x)
        .collect();
    assert!(
        in_bend.len() >= 6,
        "un cuarto de circunferencia de 120 m lleva sus postes: {}",
        in_bend.len()
    );
    // Inside the arc the posts stand much closer than the 50 m of the tangent: the table asks for
    // 12.5 m at 120 m of radius.
    let mut sorted = in_bend;
    sorted.sort_by(f64::total_cmp);
    let mut gaps: Vec<f64> = sorted.windows(2).map(|w| w[1] - w[0]).collect();
    gaps.sort_by(f64::total_cmp);
    let median = gaps[gaps.len() / 2];
    assert!(
        median < 20.0,
        "en una curva de 120 m los postes van cada 12,5 m, y la separación mediana es {median} m"
    );
}

#[test]
fn no_edge_posts_stand_inside_a_village() {
    // A village halfway along the tangent: inside it the street carries pavements and lamps, not
    // edge posts. The built-up area is tagged as it arrives from the map.
    let points: Vec<(f64, f64)> = (0..=10).map(|i| (i as f64 * 50.0, 0.0)).collect();
    let road = road(1, HighwayKind::Secondary, (0..=10).collect(), points);
    let terrain = |_x: f64, _z: f64| 100.0;
    let mode = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(10)],
        split_count: 0,
    };
    let village = vec![
        Point2::new(150.0, -60.0),
        Point2::new(300.0, -60.0),
        Point2::new(300.0, 60.0),
        Point2::new(150.0, 60.0),
    ];
    // A street through the village carries its pavement on both sides, which is what the audit
    // reads back as a kerb: the built-up ring alone builds nothing on a road that is not a street.
    let annotations = StreetAnnotations {
        urban_areas: vec![village],
        ..StreetAnnotations::default()
    }
    .with_road_tags(
        1,
        RoadStreetTags {
            sidewalk: Some(SidewalkTag::Both),
            ..Default::default()
        },
    );

    let graph = RoadGraph::from_roads(&[road]).expect("graph");
    let solved = graph.solve_mode(&mode).expect("route");
    let elevations =
        ElevationSolver::new(ElevationSolverConfig::default()).solve(&graph, &terrain).expect("elev");
    let generator = MeshGenerator::new(MeshGenConfig::default()).with_street_annotations(annotations);
    let scene = generator.generate(&graph, &solved, &elevations, &terrain, &[]);

    let posts = post_centres(&scene);
    assert!(
        posts.iter().all(|p| !(150.0..=300.0).contains(&p.x)),
        "dentro del casco urbano no va ningún hito de arista: {:?}",
        posts
            .iter()
            .filter(|p| (150.0..=300.0).contains(&p.x))
            .collect::<Vec<_>>()
    );
    // And the generator can say so: the posts left out inside the village are counted apart.
    let report = generator.delineator_report();
    assert!(
        report.skipped_in_town >= 4,
        "el informe tiene que contar los hitos que se dejan de poner en el pueblo, y cuenta {}",
        report.skipped_in_town
    );
}

#[test]
fn a_built_up_ring_alone_does_not_build_a_street() {
    // The ring says the ground is built up; it does not say the road has a pavement or a façade.
    // Neither does the map here, so the road is open road and keeps its posts: the audit reads the
    // same two witnesses, and the hole it would otherwise report is exactly this one.
    let points: Vec<(f64, f64)> = (0..=10).map(|i| (i as f64 * 50.0, 0.0)).collect();
    let road = road(1, HighwayKind::Secondary, (0..=10).collect(), points);
    let terrain = |_x: f64, _z: f64| 100.0;
    let mode = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(10)],
        split_count: 0,
    };
    let village = vec![
        Point2::new(150.0, -60.0),
        Point2::new(300.0, -60.0),
        Point2::new(300.0, 60.0),
        Point2::new(150.0, 60.0),
    ];
    let annotations = StreetAnnotations {
        urban_areas: vec![village],
        ..StreetAnnotations::default()
    };

    let graph = RoadGraph::from_roads(&[road]).expect("graph");
    let solved = graph.solve_mode(&mode).expect("route");
    let elevations =
        ElevationSolver::new(ElevationSolverConfig::default()).solve(&graph, &terrain).expect("elev");
    let generator = MeshGenerator::new(MeshGenConfig::default()).with_street_annotations(annotations);
    let scene = generator.generate(&graph, &solved, &elevations, &terrain, &[]);

    let posts = post_centres(&scene);
    assert!(
        posts.iter().any(|p| (150.0..=300.0).contains(&p.x)),
        "sin acera ni fachada la vía sigue siendo carretera y lleva sus postes"
    );
}

#[test]
fn a_house_beside_the_road_makes_the_stretch_a_street() {
    // No `landuse` ring and no plate: only the houses, which is what the audit sees as house meshes
    // and what the generator now reads from the footprints it is about to draw.
    let points: Vec<(f64, f64)> = (0..=10).map(|i| (i as f64 * 50.0, 0.0)).collect();
    let road = road(1, HighwayKind::Secondary, (0..=10).collect(), points);
    let terrain = |_x: f64, _z: f64| 100.0;
    let mode = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(10)],
        split_count: 0,
    };
    let houses: Vec<terracorsa_road_solver::BuildingInput> = (0..8_u64)
        .map(|i| terracorsa_road_solver::BuildingInput {
            id: i + 1,
            polygon: vec![
                Point2::new(150.0 + i as f64 * 12.0, 12.0),
                Point2::new(160.0 + i as f64 * 12.0, 12.0),
                Point2::new(160.0 + i as f64 * 12.0, 22.0),
                Point2::new(150.0 + i as f64 * 12.0, 22.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            kind: Some("house".into()),
            ..Default::default()
        })
        .collect();

    let graph = RoadGraph::from_roads(&[road]).expect("graph");
    let solved = graph.solve_mode(&mode).expect("route");
    let elevations =
        ElevationSolver::new(ElevationSolverConfig::default()).solve(&graph, &terrain).expect("elev");
    let generator = MeshGenerator::new(MeshGenConfig::default());
    let scene = generator.generate(&graph, &solved, &elevations, &terrain, &houses);

    let posts = post_centres(&scene);
    let inside: Vec<&Point2> = posts
        .iter()
        .filter(|p| (150.0..=250.0).contains(&p.x) && p.z > 0.0)
        .collect();
    assert!(
        inside.is_empty(),
        "the houses of the village take the posts out of their street: {inside:?}"
    );
    assert!(
        generator.delineator_report().skipped_in_town > 0,
        "the report counts the posts the village takes out"
    );
}
