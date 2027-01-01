// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Sidewalks and on-street parking, one side at a time: a street can carry the pavement on its
//! left, the parked cars on its right, both or neither. The tags of OSM decide it
//! (`sidewalk*`, `parking:lane:*`, `parking:left|right|both`), and the parking lane is paid for
//! with carriageway on its own side, never on the other.

use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanPoint, PlanWay, Shape};
use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, ParkingLane, Point2, RoadGraph, RoadInput, RoadStreetTags, RoadSurfaceType,
    SidewalkTag, StreetAnnotations, TrackMode,
};

fn road(id: u64, kind: HighwayKind, width_m: f32, points: &[(f64, f64)]) -> RoadInput {
    let node_ids: Vec<u64> = (0..points.len() as u64).map(|i| id * 100 + i + 1).collect();
    RoadInput {
        id,
        name: Some(format!("Calle {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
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

fn has_sidewalk(scene: &GeneratedScene, side: char) -> bool {
    meshes(scene)
        .iter()
        .any(|m| m.name.contains(&format!("_sidewalk_{side}_")))
}

// ------------------------------------------------------------ one side only

#[test]
fn a_street_with_a_sidewalk_on_the_left_only_builds_it_there() {
    let roads = [road(
        1,
        HighwayKind::Residential,
        6.0,
        &[(0.0, 0.0), (240.0, 0.0)],
    )];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            sidewalk_left: Some(SidewalkTag::Left),
            sidewalk_right: Some(SidewalkTag::No),
            ..RoadStreetTags::default()
        },
    );
    let scene = build(&roads, street);
    assert!(
        has_sidewalk(&scene, 'l'),
        "sidewalk=left must build the pavement of the left side"
    );
    assert!(
        !has_sidewalk(&scene, 'r'),
        "sidewalk:right=no must leave the right side bare"
    );
    let widths = StreetAnnotations::default()
        .with_road_tags(
            1,
            RoadStreetTags {
                sidewalk_left: Some(SidewalkTag::Left),
                sidewalk_right: Some(SidewalkTag::No),
                ..RoadStreetTags::default()
            },
        )
        .sidewalk_widths_for_edge(0, 1, HighwayKind::Residential, true);
    assert_eq!(widths, [1.8, 0.0], "left side 1.8 m, right side none");
}

// ------------------------------------------------------------ parking by side

#[test]
fn a_parking_lane_along_the_kerb_leaves_no_sidewalk_of_its_own_side() {
    // Untagged sidewalk in a village: the pavement is a guess, and on the side where the cars
    // park along the kerb the guess has to give way to the parking lane.
    let untagged = RoadStreetTags {
        parking_right: Some(ParkingLane::Parallel),
        ..RoadStreetTags::default()
    };
    assert_eq!(
        terracorsa_road_solver::mesh_gen::sidewalk_sides(
            &untagged,
            HighwayKind::Residential,
            true
        ),
        (true, false),
        "parking on the right leaves the pavement on the left only"
    );

    let left = RoadStreetTags {
        parking_left: Some(ParkingLane::Angled),
        ..RoadStreetTags::default()
    };
    assert_eq!(
        terracorsa_road_solver::mesh_gen::sidewalk_sides(&left, HighwayKind::Residential, true),
        (false, true)
    );

    // What OSM says outright still wins over the guess.
    let tagged = RoadStreetTags {
        sidewalk: Some(SidewalkTag::Both),
        parking_right: Some(ParkingLane::Parallel),
        ..RoadStreetTags::default()
    };
    assert_eq!(
        terracorsa_road_solver::mesh_gen::sidewalk_sides(&tagged, HighwayKind::Residential, true),
        (true, true)
    );

    // Cars standing on the pavement need the pavement: `on_kerb` does not take it away.
    let on_kerb = RoadStreetTags {
        parking_right: Some(ParkingLane::OnKerb),
        ..RoadStreetTags::default()
    };
    assert_eq!(
        terracorsa_road_solver::mesh_gen::sidewalk_sides(&on_kerb, HighwayKind::Residential, true),
        (true, true)
    );
}

#[test]
fn parking_widths_follow_the_orientation_and_the_tag() {
    let parallel = RoadStreetTags {
        parking_right: Some(ParkingLane::Parallel),
        ..RoadStreetTags::default()
    };
    assert_eq!(parallel.parking_width_m(true), 0.0);
    assert_eq!(parallel.parking_width_m(false), 2.0);

    let angled = RoadStreetTags {
        parking_left: Some(ParkingLane::Angled),
        ..RoadStreetTags::default()
    };
    assert_eq!(angled.parking_width_m(true), 4.5);

    let half_on_kerb = RoadStreetTags {
        parking_right: Some(ParkingLane::HalfOnKerb { angled: false }),
        ..RoadStreetTags::default()
    };
    assert_eq!(half_on_kerb.parking_width_m(false), 1.0);

    let tagged = RoadStreetTags {
        parking_right: Some(ParkingLane::Parallel),
        parking_right_width_m: Some(2.6),
        ..RoadStreetTags::default()
    };
    assert!(
        (tagged.parking_width_m(false) - 2.6).abs() < 1e-3,
        "a tagged width wins, got {}",
        tagged.parking_width_m(false)
    );
}

// ------------------------------------------------------------ the paved band

fn straight_way(carriageway_m: f64, parking_m: [f64; 2]) -> PlanWay {
    // Heading north (-z): `perp()` of the direction of travel points east (+x), so a positive
    // lateral offset is the right-hand side of the way.
    PlanWay {
        points: vec![[0.0, 0.0], [0.0, -200.0]],
        heights: Vec::new(),
        footpath: false,
        kind: HighwayKind::Residential,
        oneway: false,
        bridge: false,
        material: terracorsa_road_solver::MeshMaterial::Asphalt,
        on_route: false,
        carriageway_m,
        shoulder_m: 0.0,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m,
        trim_m: Vec::new(),
    }
}

fn in_shapes(shapes: &[Shape], p: PlanPoint) -> bool {
    shapes
        .iter()
        .any(|s| terracorsa_road_solver::surface::plan::shape_contains(s, p))
}

#[test]
fn a_parallel_parking_lane_widens_the_carriageway_on_its_own_side() {
    let parking_right = straight_way(6.0, [0.0, 2.0]);
    let plan = build_plan(std::slice::from_ref(&parking_right), &PlanConfig::default());
    let probe = |lat: f64| in_shapes(&plan.carriageway, [lat, -100.0]);
    assert!(probe(4.9), "the parking lane is carriageway up to 5 m right");
    assert!(!probe(5.1), "it must not grow past the parking lane");
    assert!(probe(-2.9), "the left edge stays where the carriageway put it");
    assert!(!probe(-3.1), "the left side must not grow for a right-hand lane");

    // Same street without the parking tag: 3 m of carriageway each side of the axis.
    let bare = build_plan(&[straight_way(6.0, [0.0, 0.0])], &PlanConfig::default());
    let bare_probe = |lat: f64| in_shapes(&bare.carriageway, [lat, -100.0]);
    assert!(bare_probe(2.9) && !bare_probe(3.1));
    assert!(bare_probe(-2.9) && !bare_probe(-3.1));
}

#[test]
fn the_sidewalk_of_a_side_with_parking_runs_outside_the_parking() {
    let mut way = straight_way(6.0, [0.0, 2.0]);
    way.sidewalk_m = [0.0, 1.8];
    let plan = build_plan(&[way], &PlanConfig::default());
    let probe = |lat: f64| in_shapes(&plan.sidewalk, [lat, -100.0]);
    // 3 m of carriageway, 2 m of parking, then the pavement from 5 m to 6.8 m.
    assert!(!probe(4.5), "no pavement over the parking lane");
    assert!(probe(5.9), "the pavement starts past the parking lane");
    assert!(!probe(6.9), "and ends at its own width");
    // The parking lane is asphalt, not pavement.
    assert!(in_shapes(&plan.carriageway, [4.0, -100.0]));
}

// ------------------------------------------------------------ the parked cars

/// A row of houses along the east side of the street, close enough for the ambient cars to count
/// as parked by them (the generator only parks a car where there is somewhere to park it by).
fn houses_beside_the_street() -> Vec<terracorsa_road_solver::BuildingInput> {
    use terracorsa_road_solver::BuildingInput;
    [6.0, -34.0, -74.0, -114.0, -154.0]
        .iter()
        .enumerate()
        .map(|(i, &z)| BuildingInput {
            id: 500 + i as u64,
            polygon: vec![
                Point2::new(9.0, z),
                Point2::new(21.0, z),
                Point2::new(21.0, z + 10.0),
                Point2::new(9.0, z + 10.0),
            ],
            height_m: 6.4,
            levels: Some(2),
            ..Default::default()
        })
        .collect()
}

#[test]
fn the_street_of_a_village_carries_no_ambient_parked_cars() {
    // Two boxes textured with asphalt stand in the lane like a block of tarmac. There is no model
    // of a car to put there yet, so the street carries none, with or without a parking lane.
    let roads = [road(
        1,
        HighwayKind::Residential,
        7.0,
        &[(0.0, 0.0), (0.0, -200.0)],
    )];
    let buildings = houses_beside_the_street();
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let parking = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            parking_right: Some(ParkingLane::Parallel),
            ..RoadStreetTags::default()
        },
    );
    for street in [StreetAnnotations::default(), parking] {
        let generator = MeshGenerator::new(MeshGenConfig::default()).with_street_annotations(street);
        let scene = generator.generate(&graph, &solved, &elevations, &flat, &buildings);
        let cars = meshes(&scene)
            .iter()
            .filter(|m| m.name.starts_with("car_ambient"))
            .count();
        assert_eq!(cars, 0, "la calle no lleva coches aparcados de relleno");
    }
}
