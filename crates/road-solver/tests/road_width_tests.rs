// SPDX-License-Identifier: AGPL-3.0-or-later

//! Ancho de la calzada cuando OpenStreetMap no trae `width`: el defecto de cada tipo de vía y
//! la prioridad `width` de OSM > `lanes` × ancho de carril > defecto del tipo.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, HighwayKind, MeshGenConfig, MeshGenerator, Point2,
    RoadGraph, RoadInput, RoadSurfaceType, TrackMode,
};

fn road(kind: HighwayKind, lanes: u8, width_m: Option<f32>) -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Tramo de montaña de prueba".to_string()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes,
        width_m,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(400.0, 0.0)],
    }
}

fn graph(road: RoadInput) -> RoadGraph {
    RoadGraph::from_roads(&[road]).expect("graph build")
}

#[test]
fn an_untagged_unclassified_rural_road_is_five_and_a_half_metres_wide() {
    // Lo que llega desde OSM sin etiquetas: `lanes` cae al defecto del tipo (1) y no hay `width`.
    let graph = graph(road(HighwayKind::Unclassified, 1, None));
    let edge = &graph.edges[0];
    assert_eq!(edge.width_m, 5.5, "la vía sin clasificar mide 5,5 m");
    assert!(
        !edge.has_explicit_width,
        "el ancho sale del defecto del tipo, no de una etiqueta"
    );
}

#[test]
fn the_carriageway_width_reaches_the_solved_samples_and_the_mesh() {
    // El ancho no se queda en el grafo: la muestra que genera la malla lleva el mismo.
    let graph = graph(road(HighwayKind::Unclassified, 1, None));
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    assert!(!solved.centerline.is_empty());
    for sample in &solved.centerline {
        assert_eq!(sample.width_m, 5.5, "la malla se genera con el ancho del grafo");
    }
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &|_x: f64, _z: f64| 100.0)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &|_x: f64, _z: f64| 100.0,
        &[],
    );

    // Corte transversal a 200 m: qué z del firme está cubierto a cada lado del eje.
    let covered = |x: f64, z: f64| -> bool {
        scene.chunks.iter().flat_map(|c| c.meshes.iter()).any(|mesh| {
            if !mesh.name.starts_with("1ROAD") {
                return false;
            }
            mesh.indices.as_chunks::<3>().0.iter().any(|tri| {
                let p = |i: u32| mesh.vertices[i as usize].pos;
                let (a, b, c) = (p(tri[0]), p(tri[1]), p(tri[2]));
                let (ax, az) = (f64::from(a[0]), f64::from(a[2]));
                let (bx, bz) = (f64::from(b[0]), f64::from(b[2]));
                let (cx, cz) = (f64::from(c[0]), f64::from(c[2]));
                let d = (bx - ax) * (cz - az) - (cx - ax) * (bz - az);
                if d.abs() < 1e-9 {
                    return false;
                }
                let u = ((x - ax) * (cz - az) - (cx - ax) * (z - az)) / d;
                let v = ((bx - ax) * (z - az) - (x - ax) * (bz - az)) / d;
                u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6
            })
        })
    };
    let mut edge = 0.0_f64;
    let mut z = 0.0;
    while z <= 6.0 {
        if covered(200.0, z) {
            edge = z;
        }
        z += 0.01;
    }
    assert!(
        (edge - 2.75).abs() <= 0.03,
        "media calzada de 2,75 m a 200 m del inicio; medida: {edge:.3} m"
    );
}

#[test]
fn an_osm_width_beats_the_class_default_and_the_lane_count() {
    // `width=4` en OSM manda aunque la vía venga con tres carriles y su tipo pida más.
    let graph = graph(road(HighwayKind::Unclassified, 3, Some(4.0)));
    let edge = &graph.edges[0];
    assert_eq!(edge.width_m, 4.0, "el ancho de OSM manda");
    assert!(edge.has_explicit_width, "viene de una etiqueta de OSM");
}

#[test]
fn two_tagged_lanes_without_width_are_two_lane_widths() {
    // `lanes` sin `width`: dos carriles de 3,0 m en una terciaria y de 2,75 m sin clasificar.
    assert_eq!(graph(road(HighwayKind::Tertiary, 2, None)).edges[0].width_m, 6.0);
    assert_eq!(graph(road(HighwayKind::Tertiary, 4, None)).edges[0].width_m, 12.0);
    assert_eq!(
        graph(road(HighwayKind::Unclassified, 2, None)).edges[0].width_m,
        5.5,
        "dos carriles de 2,75 m"
    );
}

/// Cross-section `(lane band, paved shoulder)` of a way, as the surfaces build it.
fn section(kind: HighwayKind, lanes: u8, width_m: Option<f32>) -> (f32, f32) {
    let edge = &graph(road(kind, lanes, width_m)).edges[0];
    (
        edge.width_m - 2.0 * edge.shoulder_m,
        edge.shoulder_m,
    )
}

#[test]
fn a_way_tagged_nine_metres_wide_is_nine_metres_of_asphalt() {
    // `width=9`: el firme mide nueve metros, y dos carriles de 3,50 m dejan 1,00 m de arcén a
    // cada lado. El ancho total no cambia; lo que cambia es que el arcén es firme y no tierra.
    let edge = &graph(road(HighwayKind::Secondary, 2, Some(9.0))).edges[0];
    assert_eq!(edge.width_m, 9.0, "el ancho de OSM manda");
    assert_eq!(edge.shoulder_m, 1.0, "arcén pavimentado de un metro");
    let (band, shoulder) = section(HighwayKind::Secondary, 2, Some(9.0));
    assert!(
        (band - 7.0).abs() < 1e-4 && (shoulder - 1.0).abs() < 1e-4,
        "dos carriles de 3,50 m y 1,00 m de arcén: {band:.2} + 2×{shoulder:.2}"
    );
}

#[test]
fn a_regional_road_without_tags_keeps_its_class_width_with_paved_shoulders() {
    // Una secundaria sin etiquetas mide lo que mide su clase (6,50 m) y ese firme se reparte en
    // carriles y arcén: el borde del asfalto no se mueve, la línea de borde sí.
    let edge = &graph(road(HighwayKind::Secondary, 2, None)).edges[0];
    assert_eq!(edge.width_m, 6.5, "el ancho de la clase no cambia");
    assert_eq!(edge.shoulder_m, 0.5, "arcén pavimentado de medio metro");
    let (band, shoulder) = section(HighwayKind::Secondary, 2, None);
    assert!(
        (band - 5.5).abs() < 1e-4 && (shoulder - 0.5).abs() < 1e-4,
        "dos carriles de 2,75 m y 0,50 m de arcén: {band:.2} + 2×{shoulder:.2}"
    );
    // La primaria y la terciaria siguen la misma tabla, con su arcén.
    assert_eq!(graph(road(HighwayKind::Primary, 2, None)).edges[0].shoulder_m, 0.75);
    assert_eq!(graph(road(HighwayKind::Tertiary, 2, None)).edges[0].shoulder_m, 0.25);
}

#[test]
fn a_narrow_local_road_keeps_its_width_and_carries_no_shoulder() {
    // Los caminos y las calles no llevan arcén: el ancho de siempre, sin repartir.
    for (kind, lanes, width) in [
        (HighwayKind::Unclassified, 1, 5.5),
        (HighwayKind::Residential, 1, 5.5),
        (HighwayKind::Track, 1, 4.5),
    ] {
        let edge = &graph(road(kind, lanes, None)).edges[0];
        assert_eq!(edge.width_m, width, "{kind:?} conserva su ancho");
        assert_eq!(edge.shoulder_m, 0.0, "{kind:?} no lleva arcén");
    }
}

#[test]
fn a_photo_measured_width_wider_than_the_class_lands_in_the_shoulder() {
    // Lo que hace el paso de la foto: el ancho medido entra como `width` del camino y el reparto
    // de la clase decide cuánto es carril y cuánto arcén. Diez metros no son dos carriles de 5 m.
    let (band, shoulder) = section(HighwayKind::Secondary, 2, Some(10.0));
    assert!(
        (band - 7.0).abs() < 1e-4,
        "dos carriles de 3,50 m como mucho: {band:.2}"
    );
    assert!(
        (shoulder - 1.5).abs() < 1e-4,
        "el resto es arcén pavimentado: {shoulder:.2}"
    );
}

/// A gravel lane is graded to 4,5 m: a rally stage runs on it, and 3,5 m is the strip between two
/// fences. The floor is the lane itself, tagged width included: OSM still has the last word.
#[test]
fn a_track_without_a_width_tag_is_four_and_a_half_metres_wide() {
    let untagged = graph(road(HighwayKind::Track, 1, None));
    assert_eq!(untagged.edges[0].width_m, 4.5);
    assert!(!untagged.edges[0].has_explicit_width);
    // A tag narrower than the class default is the map's own measurement and stands.
    let tagged = graph(road(HighwayKind::Track, 1, Some(3.2)));
    assert_eq!(tagged.edges[0].width_m, 3.2);
    assert!(tagged.edges[0].has_explicit_width);
}

/// The width of a stage's lane reaches the AI line and the mesh, so what the car is given to drive
/// on is the whole lane.
#[test]
fn a_rally_stage_track_is_driven_on_four_and_a_half_metres() {
    let mut dirt = road(HighwayKind::Track, 1, None);
    dirt.surface = RoadSurfaceType::Dirt;
    dirt.node_ids = vec![1, 2, 3];
    dirt.points = vec![
        Point2::new(0.0, 0.0),
        Point2::new(200.0, 0.0),
        Point2::new(400.0, 0.0),
    ];
    let graph = graph(dirt);
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                terracorsa_road_solver::StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                terracorsa_road_solver::StageWaypoint::Coord(Point2::new(390.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    assert!(!solved.centerline.is_empty());
    for sample in &solved.centerline {
        assert_eq!(sample.width_m, 4.5, "la pista de la etapa mide 4,5 m");
    }
}

/// The bounds of the asphalt of a class: what an estimate read off a photograph may not leave.
///
/// The photo reads the pale gravel shoulder beside the tarmac as asphalt too, so the width it
/// gives is bounded by what a road of that class and lane count can be: 7,50 m on a two-lane
/// tertiary, 8,00 m on a secondary, 8,50 m on a primary. The floor is the other end: a shadow
/// across half the road is not a narrower road.
#[test]
fn the_asphalt_of_a_class_is_bounded_between_a_floor_and_a_ceiling() {
    for (kind, lanes, floor, ceiling) in [
        (HighwayKind::Tertiary, 2, 5.5_f32, 7.5_f32),
        (HighwayKind::Secondary, 2, 6.0, 8.0),
        (HighwayKind::Primary, 2, 6.5, 8.5),
        (HighwayKind::Unclassified, 2, 5.0, 7.0),
        (HighwayKind::Motorway, 2, 7.0, 9.0),
    ] {
        assert_eq!(
            kind.min_paved_width_m(lanes),
            floor,
            "{kind:?} no baja de {floor} m"
        );
        assert_eq!(
            kind.max_paved_width_m(lanes),
            ceiling,
            "{kind:?} no pasa de {ceiling} m"
        );
        assert!(
            kind.min_paved_width_m(lanes) <= kind.default_width_m(lanes),
            "{kind:?}: el defecto de la clase está entre los dos"
        );
        assert!(
            kind.max_paved_width_m(lanes) >= kind.default_width_m(lanes),
            "{kind:?}: el defecto de la clase está entre los dos"
        );
    }
    // Más carriles, más calzada: la cota crece con ellos.
    assert_eq!(
        HighwayKind::Tertiary.max_paved_width_m(4),
        14.5,
        "cuatro carriles de 3,50 m y 0,25 m de arcén a cada lado"
    );
}

/// A single-lane class carries traffic, so its bound is the bound of two lanes.
#[test]
fn a_rural_class_whose_default_lane_count_is_one_is_bounded_as_two_lanes() {
    let edge = &graph(road(HighwayKind::Unclassified, 1, None)).edges[0];
    assert_eq!(edge.width_m, 5.5);
    assert_eq!(
        edge.kind.max_paved_width_m(edge.lanes),
        5.5,
        "sin ampliar a dos carriles, el tope sería el de un carril estrecho"
    );
    assert_eq!(
        edge.kind.max_paved_width_m(edge.lanes.max(2)),
        7.0,
        "dos carriles de 3,50 m: el tope que aplica el paso de la foto"
    );
}
