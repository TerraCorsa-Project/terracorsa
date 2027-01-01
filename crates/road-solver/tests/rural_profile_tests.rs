// SPDX-License-Identifier: AGPL-3.0-or-later

//! La carretera rural es estrecha y no lleva aceras, bordillos ni línea central; la calle urbana
//! sí. Todo sale de lo que dice OSM: marcas solo con `lanes` o `lane_markings`, aceras solo con
//! `sidewalk` o dentro de un núcleo de población.

use terracorsa_road_solver::{
    find_carriageway_overlays, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind,
    MeshData, MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput,
    RoadStreetTags, RoadSurfaceType, SidewalkTag, StageWaypoint, StreetAnnotations, SurfaceKind,
    TerrainSampler, TrackMode, Vertex,
};

fn road(
    id: u64,
    kind: HighwayKind,
    width_m: f32,
    lanes: u8,
    points: &[(f64, f64)],
) -> RoadInput {
    let node_ids: Vec<u64> = (0..points.len() as u64).map(|i| id * 100 + i + 1).collect();
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes,
        width_m: Some(width_m),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn build(roads: &[RoadInput], street: StreetAnnotations) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

fn sidewalks<'a>(all: &[&'a MeshData]) -> Vec<&'a MeshData> {
    all.iter()
        .filter(|m| m.name.contains("_sidewalk_"))
        .copied()
        .collect()
}

fn curbs<'a>(all: &[&'a MeshData]) -> Vec<&'a MeshData> {
    all.iter()
        .filter(|m| m.name.contains("_curb_"))
        .copied()
        .collect()
}

fn markings<'a>(all: &[&'a MeshData]) -> Vec<&'a MeshData> {
    all.iter()
        .filter(|m| m.name.starts_with("markings"))
        .copied()
        .collect()
}

/// Flat marking vertices (the painted decals lying on the carriageway, not the vertical posts)
/// whose lateral offset from the axis (z = 0) is within `band` metres.
fn markings_at_lateral(all: &[&MeshData], band: (f64, f64)) -> usize {
    markings(all)
        .iter()
        .flat_map(|m| m.vertices.iter())
        .filter(|v| v.normal[1] > 0.9 && (v.pos[1] as f64 - 100.0).abs() < 0.25)
        .filter(|v| {
            let z = v.pos[2] as f64;
            z >= band.0 && z <= band.1
        })
        .count()
}

#[test]
fn narrow_rural_road_has_no_sidewalks_curbs_or_painted_lines() {
    // Terciaria de 5,5 m por el campo, sin etiquetas de acera ni de carriles.
    let roads = [road(1, HighwayKind::Tertiary, 5.5, 2, &[(0.0, 0.0), (400.0, 0.0)])];
    let scene = build(&roads, StreetAnnotations::default());
    let all = meshes(&scene);
    assert!(
        sidewalks(&all).is_empty(),
        "a rural road must not grow sidewalks: {:?}",
        sidewalks(&all).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    assert!(
        curbs(&all).is_empty(),
        "a rural road must not grow kerbs: {:?}",
        curbs(&all).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    assert!(
        markings_at_lateral(&all, (-0.6, 0.6)) == 0,
        "no centre line without an explicit `lanes` tag"
    );
    assert!(
        markings_at_lateral(&all, (-4.0, 4.0)) == 0,
        "a narrow road gets no painted lines at all"
    );
}

#[test]
fn urban_street_with_sidewalk_tag_gets_sidewalks_and_kerbs() {
    let roads = [road(1, HighwayKind::Residential, 5.5, 1, &[(0.0, 0.0), (200.0, 0.0)])];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            sidewalk: Some(SidewalkTag::Both),
            ..Default::default()
        },
    );
    let scene = build(&roads, street);
    let all = meshes(&scene);
    assert!(
        !sidewalks(&all).is_empty(),
        "sidewalk=both must build walkable pavement"
    );
    assert!(
        !curbs(&all).is_empty(),
        "a sidewalk carries its kerb face against the carriageway"
    );
}

#[test]
fn street_inside_a_built_up_area_gets_sidewalks_without_tags() {
    // Una calle residencial dentro del polígono del pueblo lleva aceras; la misma calle fuera,
    // no. Así una travesía no arrastra aceras kilómetros de campo.
    let roads = [
        road(1, HighwayKind::Residential, 5.5, 1, &[(0.0, 0.0), (120.0, 0.0)]),
        road(2, HighwayKind::Residential, 5.5, 1, &[(0.0, 300.0), (120.0, 300.0)]),
    ];
    let village = vec![
        Point2::new(-20.0, -20.0),
        Point2::new(140.0, -20.0),
        Point2::new(140.0, 20.0),
        Point2::new(-20.0, 20.0),
    ];
    let scene = build(&roads, StreetAnnotations::default().with_urban_area(village));
    let all = meshes(&scene);
    let walk: Vec<&MeshData> = sidewalks(&all);
    assert!(!walk.is_empty(), "the street inside the village needs sidewalks");
    let mut reaches_outside = false;
    for mesh in &walk {
        let z: f64 = mesh.vertices.iter().map(|v| v.pos[2] as f64).sum::<f64>()
            / mesh.vertices.len() as f64;
        if z > 200.0 {
            reaches_outside = true;
        }
    }
    assert!(
        !reaches_outside,
        "the same road out in the fields must stay without sidewalks"
    );
}

#[test]
fn two_lane_road_with_explicit_lanes_gets_a_centre_line() {
    let roads = [road(1, HighwayKind::Tertiary, 6.0, 2, &[(0.0, 0.0), (400.0, 0.0)])];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            lanes: Some(2),
            ..Default::default()
        },
    );
    let scene = build(&roads, street);
    let all = meshes(&scene);
    assert!(
        markings_at_lateral(&all, (-0.3, 0.3)) > 0,
        "lanes=2 paints the dashed centre line"
    );
    assert!(
        markings_at_lateral(&all, (-4.2, -3.0)) + markings_at_lateral(&all, (3.0, 4.2)) == 0,
        "a 6 m road is not wide enough for edge lines"
    );
}

#[test]
fn wide_road_or_lane_markings_tag_paints_the_edge_lines() {
    let roads = [road(1, HighwayKind::Secondary, 8.0, 2, &[(0.0, 0.0), (400.0, 0.0)])];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            lanes: Some(2),
            ..Default::default()
        },
    );
    let scene = build(&roads, street);
    let all = meshes(&scene);
    assert!(
        markings_at_lateral(&all, (-4.2, -3.0)) + markings_at_lateral(&all, (3.0, 4.2)) > 0,
        "an 8 m carriageway gets its edge lines"
    );
}

#[test]
fn lane_markings_no_suppresses_every_painted_line() {
    let roads = [road(1, HighwayKind::Secondary, 8.0, 2, &[(0.0, 0.0), (400.0, 0.0)])];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            lanes: Some(2),
            lane_markings: Some(false),
            ..Default::default()
        },
    );
    let scene = build(&roads, street);
    let all = meshes(&scene);
    assert!(
        markings_at_lateral(&all, (-6.0, 6.0)) == 0,
        "lane_markings=no means no paint at all"
    );
}

#[test]
fn stage_over_a_rural_road_keeps_the_same_quiet_profile() {
    // El mismo perfil en un rally con puntos de paso: la calzada mesada no cambia de reglas.
    let roads = [road(1, HighwayKind::Tertiary, 5.5, 2, &[(0.0, 0.0), (400.0, 0.0)])];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(390.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .generate(&graph, &solved, &elevations, &flat, &[]);
    let all = meshes(&scene);
    assert!(sidewalks(&all).is_empty());
    assert!(curbs(&all).is_empty());
    assert!(
        markings_at_lateral(&all, (-6.0, 6.0)) == 0,
        "no paint at all on the rural stage"
    );
}

#[test]
fn travesias_and_service_lanes_inside_village_do_not_invent_sidewalks() {
    let village = vec![
        Point2::new(-20.0, -30.0),
        Point2::new(140.0, -30.0),
        Point2::new(140.0, 230.0),
        Point2::new(-20.0, 230.0),
    ];
    for kind in [
        HighwayKind::Primary,
        HighwayKind::Secondary,
        HighwayKind::Tertiary,
        HighwayKind::Unclassified,
        HighwayKind::Track,
        HighwayKind::Motorway,
    ] {
        let roads = [road(1, kind, 7.0, 2, &[(0.0, 0.0), (120.0, 0.0)])];
        let scene = build(&roads, StreetAnnotations::default().with_urban_area(village.clone()));
        let all = meshes(&scene);
        assert!(
            sidewalks(&all).is_empty() && curbs(&all).is_empty(),
            "untagged {kind:?} travesía inside built-up area must not invent sidewalks or curbs"
        );
    }

    // `highway=service` (e.g. driveway/alley/parking_aisle) inside built-up area has no curbs either.
    let service_roads = [road(2, HighwayKind::Residential, 4.0, 1, &[(0.0, 40.0), (120.0, 40.0)])];
    let service_street = StreetAnnotations::default()
        .with_urban_area(village.clone())
        .with_road_tags(
            2,
            RoadStreetTags {
                is_service: true,
                ..Default::default()
            },
        );
    let service_scene = build(&service_roads, service_street);
    let service_all = meshes(&service_scene);
    assert!(
        sidewalks(&service_all).is_empty(),
        "highway=service without explicit sidewalk tag must not invent sidewalks"
    );

    // Explicit OSM `sidewalk=both` on a travesía does emit sidewalks and curbs.
    let tagged_travesia = [road(3, HighwayKind::Primary, 7.0, 2, &[(0.0, 80.0), (120.0, 80.0)])];
    let tagged_street = StreetAnnotations::default()
        .with_urban_area(village)
        .with_road_tags(
            3,
            RoadStreetTags {
                sidewalk: Some(SidewalkTag::Both),
                ..Default::default()
            },
        );
    let tagged_scene = build(&tagged_travesia, tagged_street);
    let tagged_all = meshes(&tagged_scene);
    assert!(
        !sidewalks(&tagged_all).is_empty() && !curbs(&tagged_all).is_empty(),
        "explicit sidewalk=both on an urban primary road must build sidewalks and curbs"
    );
}

#[test]
fn acute_dirt_branch_verges_and_coarse_hillside_never_cover_main_carriageway() {
    struct SteepSideTerrain;
    impl TerrainSampler for SteepSideTerrain {
        fn sample_height(&self, _x: f64, z: f64) -> f64 {
            if z < -3.0 {
                100.0 + (-z - 3.0) * 0.45
            } else {
                100.0
            }
        }
    }

    let mut dirt = road(2, HighwayKind::Track, 3.5, 1, &[(60.0, 0.0), (140.0, 28.0)]);
    dirt.surface = RoadSurfaceType::Dirt;
    dirt.node_ids = vec![102, 202];

    let mut main = road(1, HighwayKind::Primary, 7.0, 2, &[(0.0, 0.0), (60.0, 0.0), (200.0, 0.0)]);
    main.node_ids = vec![101, 102, 103];

    let graph = RoadGraph::from_roads(&[main, dirt]).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(10.0, 0.0)),
                StageWaypoint::Coord(Point2::new(190.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &SteepSideTerrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 18.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, &SteepSideTerrain, &[]);

    let overlays = find_carriageway_overlays(&scene);
    assert!(
        overlays.is_empty(),
        "no verge, coarse terrain triangle, or dirt branch may sit above the main carriageway: {overlays:?}"
    );

    // Ensure no worn branch asphalt/dirt vertex sits above main inside the carriageway width.
    let mut main_tris = Vec::new();
    let mut branch_meshes = Vec::new();
    for m in meshes(&scene) {
        if m.name.starts_with("1ROAD_main") {
            for tri in m.indices.as_chunks::<3>().0 {
                main_tris.push([
                    m.vertices[tri[0] as usize].pos,
                    m.vertices[tri[1] as usize].pos,
                    m.vertices[tri[2] as usize].pos,
                ]);
            }
        } else if m.name.starts_with("1DIRT_branch") || m.name.starts_with("1ROAD_branch") {
            branch_meshes.push(m);
        }
    }
    assert!(!main_tris.is_empty());
    for bm in branch_meshes {
        for v in &bm.vertices {
            if v.pos[0] > 10.0 && v.pos[0] < 190.0 && v.pos[2].abs() < 3.4 {
                assert!(
                    v.pos[1] < 100.05,
                    "branch mesh {} vertex {:?} must not sit above main carriageway",
                    bm.name,
                    v.pos
                );
            }
        }
    }

    // Also verify `find_carriageway_overlays` detects an offending non-carriageway patch.
    let mut dirty = scene;
    dirty.chunks[0].meshes.push(MeshData {
        name: "parking_pad".to_string(),
        material: "concrete".to_string(),
        surface_kind: SurfaceKind::Pavement,
        mesh_material: MeshMaterial::Concrete,
        is_physics: true,
        vertices: vec![
            Vertex { pos: [40.0, 100.5, -2.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
            Vertex { pos: [50.0, 100.5, -2.0], normal: [0.0, 1.0, 0.0], uv: [1.0, 0.0] },
            Vertex { pos: [45.0, 100.5, 2.0], normal: [0.0, 1.0, 0.0], uv: [0.5, 1.0] },
        ],
        indices: vec![0, 1, 2],
    });
    assert!(
        !find_carriageway_overlays(&dirty).is_empty(),
        "synthetic parking pad above carriageway must be flagged"
    );
}
