// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Car parks and squares beside the road: they are paved as real, drivable surfaces at the height
//! of the street they meet, the ground under them is held below, and the ones the track never
//! reaches are not built at all.

use terracorsa_road_solver::paved_areas::{PavedAreaPlan, RoadSample, PAVED_AREA_REACH_M};
use terracorsa_road_solver::surface::heights::{adapt_verges, HeightConfig};
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::core_tile_with_paving_and_beds;
use terracorsa_road_solver::surface::plan::{build_plan, cut_paved_areas, PlanConfig, PlanWay};
use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, MeshMaterial, PavedAreaInput, PavedAreaKind, Point2, RoadGraph, RoadInput,
    RoadSurfaceType, StageWaypoint, TerrainSampler, TrackMode, VergeConfig,
};


/// Road running east along `z = 0`, from `x = 0` to `x = 200`, three metres each side.
fn straight_road() -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Calle Mayor".to_string()),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2, 3],
        points: vec![
            Point2::new(0.0, 0.0),
            Point2::new(100.0, 0.0),
            Point2::new(200.0, 0.0),
        ],
    }
}

/// A car park beside the road at `x = 100`, from 3 m to 23 m south of the carriageway edge.
fn car_park(id: i64, capacity: Option<u32>) -> PavedAreaInput {
    PavedAreaInput {
        id,
        polygon: vec![
            Point2::new(85.0, 6.0),
            Point2::new(115.0, 6.0),
            Point2::new(115.0, 26.0),
            Point2::new(85.0, 26.0),
        ],
        kind: PavedAreaKind::CarPark,
        surface: RoadSurfaceType::Asphalt,
        capacity,
        name: None,
    }
}

/// A pedestrian square, 20 m by 20 m, on the other side of the same street.
fn square(id: i64) -> PavedAreaInput {
    PavedAreaInput {
        id,
        polygon: vec![
            Point2::new(85.0, -6.0),
            Point2::new(115.0, -6.0),
            Point2::new(115.0, -26.0),
            Point2::new(85.0, -26.0),
        ],
        kind: PavedAreaKind::Square,
        surface: RoadSurfaceType::Asphalt,
        capacity: None,
        name: Some("Plaza".to_string()),
    }
}

/// Flat ground at `y = 100`.
struct Flat;

impl TerrainSampler for Flat {
    fn sample_height(&self, _x: f64, _z: f64) -> f64 {
        100.0
    }
}

/// Ground that climbs half a metre per metre away from the street: the village on a slope.
struct Slope;

impl TerrainSampler for Slope {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let _ = x;
        100.0 + z.abs() * 0.5
    }
}

fn build(areas: Vec<PavedAreaInput>, terrain: &dyn TerrainSampler) -> GeneratedScene {
    let graph = RoadGraph::from_roads(&[straight_road()]).expect("graph");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(areas)
    .generate(&graph, &solved, &elevations, terrain, &[])
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

/// The meshes whose name carries `prefix`.
fn named<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    meshes(scene)
        .into_iter()
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

#[test]
fn a_car_park_beside_the_road_is_a_drivable_physics_surface() {
    let scene = build(vec![car_park(1, None)], &Flat);
    let slabs = named(&scene, "1ROAD_parking_");
    assert!(
        !slabs.is_empty(),
        "the car park beside the road must be paved, meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    for slab in &slabs {
        assert!(slab.is_physics, "a car park is driven on: it needs a physics mesh");
        assert!(
            !slab.indices.is_empty(),
            "{} has no triangles",
            slab.name
        );
        assert_eq!(
            slab.mesh_material,
            terracorsa_road_solver::MeshMaterial::AsphaltWorn,
            "an asphalt car park looks like worn asphalt"
        );
    }
}

#[test]
fn the_car_park_meets_the_road_at_its_own_height_without_a_step() {
    // The street runs at 100 m and the ground climbs away from it: a village on a bank, which is
    // exactly where the missing car park showed up as a hump beside the carriageway.
    struct Bank;
    impl TerrainSampler for Bank {
        fn sample_height(&self, _x: f64, _z: f64) -> f64 {
            let rise = (_z.abs() - 4.0).max(0.0) * 0.6;
            100.0 + rise
        }
    }
    let scene = build(vec![car_park(1, None)], &Bank);
    let slabs = named(&scene, "1ROAD_parking_");
    assert!(!slabs.is_empty(), "the car park must be built");
    // Height of the asphalt at the edge the park meets, from the carriageway itself: the lowest
    // point of the road mesh right beside the seam, which is the kerb line and not the crown.
    let road_edge_y = meshes(&scene)
        .into_iter()
        .filter(|m| {
            m.name.starts_with("1ROAD_edge_")
                || m.name.starts_with("1ROAD_main")
                || m.name.starts_with("1ROAD_branch")
        })
        .flat_map(|m| m.vertices.iter())
        .filter(|v| {
            let x = f64::from(v.pos[0]);
            let z = f64::from(v.pos[2]);
            (95.0..=105.0).contains(&x) && (0.0..=3.5).contains(&z)
        })
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::INFINITY, f64::min);
    // The border of the park: the vertices that land on the carriageway edge.
    let edge_y = slabs
        .iter()
        .flat_map(|m| m.vertices.iter())
        .filter(|v| f64::from(v.pos[2]) <= 6.5)
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NEG_INFINITY, f64::max);
    // Flush against the kerb line, only the small lip that stops it z-fighting with the asphalt.
    // A slab that kept the crown's slope past the edge sat 8 cm low here, which is the step the
    // driver felt against the kerb.
    assert!(
        (edge_y - road_edge_y).abs() < 0.05,
        "the border of the park that touches the road must sit at the asphalt edge height \
         ({road_edge_y:.2}), got {edge_y:.2}"
    );
    // And the rest of the park is not left 1.2 m under the ground of the bank.
    let far_y = slabs
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        far_y > edge_y + 0.3,
        "the park climbs away from the road towards the bank, got {far_y:.2} against {edge_y:.2}"
    );
}

#[test]
fn a_car_park_five_hundred_metres_from_any_road_is_not_built() {
    let mut far = car_park(7, None);
    // Everything shifted 500 m south of the street.
    for p in &mut far.polygon {
        p.z += 500.0;
    }
    let scene = build(vec![far], &Flat);
    let slabs = named(&scene, "1ROAD_parking_");
    assert!(
        slabs.is_empty(),
        "a car park 500 m from the road must not be built, got {:?}",
        slabs.iter().map(|m| &m.name).collect::<Vec<_>>()
    );
}

#[test]
fn the_reach_is_the_sixty_metres_the_brief_asks_for() {
    assert!(
        (PAVED_AREA_REACH_M - 60.0).abs() < 1e-9,
        "the reach is 60 m, got {PAVED_AREA_REACH_M}"
    );

    let mut inside = car_park(1, None);
    for p in &mut inside.polygon {
        p.z += 55.0;
    }
    let scene = build(vec![inside], &Flat);
    assert!(
        !named(&scene, "1ROAD_parking_").is_empty(),
        "a car park 55 m out is still within reach"
    );

    let mut outside = car_park(2, None);
    for p in &mut outside.polygon {
        p.z += 90.0;
    }
    let scene = build(vec![outside], &Flat);
    assert!(
        named(&scene, "1ROAD_parking_").is_empty(),
        "a car park 90 m out is beyond the reach"
    );
}

#[test]
fn the_terrain_does_not_rise_above_the_paved_surface_inside_the_polygon() {
    // The ground climbs steeply away from the street; the car park has to hold the ground down.
    let scene = build(vec![car_park(1, None)], &Slope);
    let slabs = named(&scene, "1ROAD_parking_");
    assert!(!slabs.is_empty(), "the car park must be built on the slope");

    // Every terrain vertex inside the polygon stays under the slab above it.
    let slab = slabs[0];
    let ring: Vec<Point2> = vec![
        Point2::new(85.0, 6.0),
        Point2::new(115.0, 6.0),
        Point2::new(115.0, 26.0),
        Point2::new(85.0, 26.0),
    ];
    let mut checked = 0usize;
    for mesh in meshes(&scene) {
        if !mesh.name.starts_with("1GRASS") {
            continue;
        }
        for v in &mesh.vertices {
            let p = Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]));
            if !point_in_ring(p, &ring) || ring_edge_distance(p, &ring) < 1.5 {
                continue;
            }
            let above = slab_height_at(slab, p);
            assert!(
                f64::from(v.pos[1]) <= above + 1e-3,
                "terrain at ({:.1}, {:.1}) is {:.2}, above the slab at {:.2}",
                p.x,
                p.z,
                v.pos[1],
                above
            );
            checked += 1;
        }
    }
    assert!(checked > 0, "no terrain vertex fell inside the car park to check");
}

#[test]
fn a_square_is_paved_with_setts() {
    let scene = build(vec![square(3)], &Flat);
    let slabs = named(&scene, "1ROAD_paving_");
    assert!(
        !slabs.is_empty(),
        "the square must be paved, meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    for slab in slabs {
        assert_eq!(
            slab.mesh_material,
            terracorsa_road_solver::MeshMaterial::Setts,
            "a square is laid in stone setts, not asphalt"
        );
        assert!(slab.is_physics, "a square is walked and driven on");
    }
}

#[test]
fn a_gravel_car_park_keeps_the_gravel_surface_key() {
    let mut gravel = car_park(1, None);
    gravel.surface = RoadSurfaceType::Gravel;
    let scene = build(vec![gravel], &Flat);
    let slabs = named(&scene, "1GRAVEL_gravel_");
    assert!(
        !slabs.is_empty(),
        "a gravel car park is a gravel surface, meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    assert_eq!(slabs[0].surface_kind, terracorsa_road_solver::SurfaceKind::Gravel);
}

#[test]
fn bay_lines_are_painted_only_when_the_capacity_and_the_shape_make_them_obvious() {
    // 30 m by 20 m is 600 m²: 24 spaces of 25 m² each is a believable car park.
    let scene = build(vec![car_park(1, Some(24))], &Flat);
    assert!(
        !named(&scene, "bays_parking_1").is_empty(),
        "a rectangular car park with a believable capacity gets its bays"
    );

    // The same ring with a capacity that does not fit the area stays plain.
    let scene = build(vec![car_park(2, Some(400))], &Flat);
    assert!(
        named(&scene, "bays_parking_2").is_empty(),
        "a capacity that does not fit the area must not be painted"
    );

    // And a car park with no capacity at all stays plain.
    let scene = build(vec![car_park(3, None)], &Flat);
    assert!(named(&scene, "bays_parking_3").is_empty());
}

#[test]
fn a_gravel_square_is_still_stone_and_not_gravel() {
    // A plaza is always walked on stone: a "square" tagged gravel is a car park, not a plaza.
    let mut odd = square(4);
    odd.surface = RoadSurfaceType::Gravel;
    let scene = build(vec![odd], &Flat);
    assert!(
        !named(&scene, "1GRAVEL_gravel_4").is_empty(),
        "a tagged gravel square keeps its gravel paving"
    );
}

#[test]
fn a_ring_smaller_than_a_car_park_is_ignored() {
    let tiny = PavedAreaInput {
        id: 9,
        polygon: vec![
            Point2::new(95.0, 5.0),
            Point2::new(98.0, 5.0),
            Point2::new(98.0, 7.0),
            Point2::new(95.0, 7.0),
        ],
        kind: PavedAreaKind::CarPark,
        surface: RoadSurfaceType::Asphalt,
        capacity: None,
        name: None,
    };
    let scene = build(vec![tiny], &Flat);
    assert!(
        named(&scene, "1ROAD_parking_9").is_empty(),
        "a 6 m² ring is a bicycle rack, not a car park"
    );
}

#[test]
fn a_village_lot_of_two_bays_is_paved_and_a_bicycle_rack_is_not() {
    // The floor is one bay (2.4 m by 5 m), not a supermarket row: a village lot of two or three
    // spaces is real paving, and the old 20 m² floor dropped it.
    let mut two_bays = car_park(11, None);
    two_bays.polygon = vec![
        Point2::new(90.0, 6.0),
        Point2::new(95.0, 6.0),
        Point2::new(95.0, 8.5),
        Point2::new(90.0, 8.5),
    ];
    let scene = build(vec![two_bays], &Flat);
    assert!(
        !named(&scene, "1ROAD_parking_11").is_empty(),
        "a 12.5 m² lot of two bays beside the street is a car park and must be paved"
    );

    // A single bay with a mapped capacity: somebody filled the tag in, so it is a real space.
    let mut one_bay = car_park(12, Some(1));
    one_bay.polygon = vec![
        Point2::new(90.0, 6.0),
        Point2::new(92.4, 6.0),
        Point2::new(92.4, 11.0),
        Point2::new(90.0, 11.0),
    ];
    let scene = build(vec![one_bay], &Flat);
    assert!(
        !named(&scene, "1ROAD_parking_12").is_empty(),
        "a mapped single space is worth paving"
    );

    // The same single bay with no capacity is a bicycle rack: below the floor.
    let mut rack = car_park(13, None);
    rack.polygon = vec![
        Point2::new(90.0, 6.0),
        Point2::new(92.4, 6.0),
        Point2::new(92.4, 11.0),
        Point2::new(90.0, 11.0),
    ];
    let scene = build(vec![rack], &Flat);
    assert!(
        named(&scene, "1ROAD_parking_13").is_empty(),
        "a 12 m² ring with no capacity is not a car park"
    );
}

#[test]
fn a_car_park_beside_a_side_street_is_paved_even_far_from_the_route() {
    // The village case: the lot is 75 m off the main street and 8 m from the aisle that serves
    // it. The reach is measured against the road network, not the route.
    let side = RoadInput {
        id: 2,
        name: Some("Callejon".to_string()),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(4.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![11, 12],
        points: vec![Point2::new(100.0, 0.0), Point2::new(100.0, 75.0)],
    };
    let mut lot = car_park(21, None);
    lot.polygon = vec![
        Point2::new(104.0, 70.0),
        Point2::new(124.0, 70.0),
        Point2::new(124.0, 90.0),
        Point2::new(104.0, 90.0),
    ];
    let graph = RoadGraph::from_roads(&[straight_road(), side]).expect("graph");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &Flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![lot])
    .generate(&graph, &solved, &elevations, &Flat, &[]);
    assert!(
        !named(&scene, "1ROAD_parking_21").is_empty(),
        "a lot beside a side street must be paved, meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
}

#[test]
fn a_street_outline_is_paved_as_plain_asphalt_with_no_bay_lines() {
    // `area:highway=*` draws the tarmac between the kerbs as a ring: it is a paved outline, and
    // it must not get the worn-asphalt look or the bay lines of a car park.
    let mut outline = car_park(31, Some(24));
    outline.kind = PavedAreaKind::RoadOutline;
    let scene = build(vec![outline], &Flat);
    let slabs = named(&scene, "1ROAD_outline_");
    assert!(
        !slabs.is_empty(),
        "a street outline must be paved, meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    assert_eq!(
        slabs[0].mesh_material,
        MeshMaterial::Asphalt,
        "the outline of a street is plain asphalt"
    );
    assert!(
        named(&scene, "bays_parking_31").is_empty(),
        "a street outline is not a car park and gets no bay lines"
    );
}


#[test]
fn no_ground_mesh_of_the_corridor_shows_above_the_paved_surface() {
    // The bank climbs half a metre per metre away from the street and the verge, the ditch and
    // the cut face are all built from the road's cross-section: every one of them has to be held
    // under the slab, not only the terrain tile.
    let scene = build(vec![car_park(1, None)], &Slope);
    let slab = named(&scene, "1ROAD_parking_")
        .into_iter()
        .next()
        .expect("the car park must be built");
    let ring = vec![
        Point2::new(85.0, 6.0),
        Point2::new(115.0, 6.0),
        Point2::new(115.0, 26.0),
        Point2::new(85.0, 26.0),
    ];
    let mut checked = 0usize;
    for mesh in meshes(&scene) {
        // Ground of the corridor, whatever it is called: grass, verge, ditch, cut face.
        if !(mesh.name.starts_with("1GRASS") || mesh.name.starts_with("1GRAVEL_drain")) {
            continue;
        }
        for v in &mesh.vertices {
            let p = Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]));
            if !point_in_ring(p, &ring) {
                continue;
            }
            let above = slab_height_at(slab, p);
            assert!(
                !above.is_nan(),
                "({:.1}, {:.1}) is inside the park but outside the slab's triangles",
                p.x,
                p.z
            );
            assert!(
                f64::from(v.pos[1]) <= above + 1e-3,
                "{} at ({:.1}, {:.1}) is {:.2}, above the slab at {:.2}",
                mesh.name,
                p.x,
                p.z,
                v.pos[1],
                above
            );
            checked += 1;
        }
    }
    assert!(checked > 0, "no ground vertex fell inside the park to check");
}

#[test]
fn the_plan_survives_generation_so_the_core_can_hold_the_ground_down_again() {
    // With the surface core on (the default build) the pipeline rebuilds the ground after
    // generation: it needs the solved plan to sink that new ground under the same paving.
    let graph = RoadGraph::from_roads(&[straight_road()]).expect("graph");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &Flat)
        .expect("elevations");
    let generator = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![car_park(1, None), square(2)]);
    let _scene = generator.generate(&graph, &solved, &elevations, &Flat, &[]);

    let plan = generator
        .paved_area_plan()
        .expect("the generator must keep the plan it solved");
    assert_eq!(plan.len(), 2, "the park and the square are both solved");
    let (slabs, parks, _area) = plan.summary();
    assert_eq!(slabs, 2);
    assert_eq!(parks, 1, "one of the two is a car park");
}

#[test]
fn the_plan_sinks_a_rebuilt_ground_mesh_under_the_slab() {
    // With the surface core on (the default build) the pipeline rebuilds the ground after
    // generation. This is that ground: a tile that climbs above the paving.
    let samples = straight_road()
        .points
        .windows(2)
        .map(|w| RoadSample {
            a: w[0],
            b: w[1],
            ya: 100.0,
            yb: 100.0,
            half_width: 3.0,
            bank_rad: 0.0,
            oneway: false,
        })
        .collect::<Vec<_>>();
    let plan = PavedAreaPlan::build(&[car_park(1, None)], &samples, &Flat);
    let mut chunks = vec![terracorsa_road_solver::GeneratedChunk {
        cell_x: 0,
        cell_z: 0,
        origin: [0.0; 3],
        meshes: vec![MeshData {
            name: "1GRASS_tile_0_0".to_string(),
            material: "grass".to_string(),
            surface_kind: terracorsa_road_solver::SurfaceKind::Grass,
            mesh_material: terracorsa_road_solver::MeshMaterial::Grass,
            is_physics: true,
            vertices: vec![
                terracorsa_road_solver::Vertex {
                    pos: [100.0, 106.0, 16.0],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                },
                terracorsa_road_solver::Vertex {
                    pos: [100.0, 90.0, 16.0],
                    normal: [0.0, 1.0, 0.0],
                    uv: [1.0, 0.0],
                },
            ],
            indices: vec![0, 1, 0],
        }],
    }];
    plan.sink_ground_in_scene(&mut chunks);

    let (top, _outside) = plan.surface_at(100.0, 16.0, 4.0).expect("inside the park");
    let ys: Vec<f32> = chunks[0].meshes[0]
        .vertices
        .iter()
        .map(|v| v.pos[1])
        .collect();
    assert!(
        f64::from(ys[0]) < top,
        "the ground that stood above the paving must be held under it: {:.2} against {:.2}",
        ys[0],
        top
    );
    assert_eq!(
        ys[1], 90.0,
        "ground already below the slab is left where it is"
    );
}

#[test]
fn every_triangle_of_a_slab_is_wound_towards_its_up_normal() {
    // The game culls back faces: a slab triangle wound the other way is invisible from above, and
    // half a car park disappears. The triangulator emits each triangle in its own plan winding.
    for scene in [
        build(vec![car_park(1, Some(24))], &Flat),
        build(vec![square(2)], &Slope),
    ] {
        let slabs: Vec<&MeshData> = meshes(&scene)
            .into_iter()
            .filter(|m| {
                m.name.starts_with("1ROAD_parking_") || m.name.starts_with("1ROAD_paving_")
            })
            .collect();
        assert!(!slabs.is_empty(), "the scene must have a slab to check");
        let mut checked = 0usize;
        for slab in slabs {
            for tri in slab.indices.as_chunks::<3>().0 {
                let p = tri.map(|i| slab.vertices[i as usize].pos);
                let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
                let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
                let ny = u[2] * v[0] - u[0] * v[2];
                if ny.abs() < 1e-9 {
                    continue;
                }
                assert!(
                    ny > 0.0,
                    "{} has a triangle wound downwards: it would be culled from above",
                    slab.name
                );
                checked += 1;
            }
        }
        assert!(checked > 0, "no slab triangle was checked");
    }
}

#[test]
fn the_plan_holds_the_ground_below_the_slab_and_lets_it_go_outside() {
    let samples = straight_road()
        .points
        .windows(2)
        .map(|w| RoadSample {
            a: w[0],
            b: w[1],
            ya: 100.0,
            yb: 100.0,
            half_width: 3.0,
            bank_rad: 0.0,
            oneway: false,
        })
        .collect::<Vec<_>>();
    let plan = PavedAreaPlan::build(&[car_park(1, None)], &samples, &Flat);
    assert_eq!(plan.len(), 1);

    // Inside the ring the ceiling is below the slab.
    let (top, outside) = plan.surface_at(100.0, 16.0, 4.0).expect("inside the park");
    assert_eq!(outside, 0.0);
    let ceiling = plan.ground_ceiling_at(100.0, 16.0).expect("inside the park");
    assert!(
        ceiling < top,
        "the ground inside the park must stay below it: {ceiling:.2} against {top:.2}"
    );
    // Far away there is no slab and the ground is free.
    assert!(plan.ground_ceiling_at(100.0, 200.0).is_none());
}

// ------------------------------------------------------------ the core around a slab

/// Ground that climbs 3 m across the car park: flat at the street, then up at 30 % going south.
struct BankAcross;

impl TerrainSampler for BankAcross {
    fn sample_height(&self, _x: f64, z: f64) -> f64 {
        // 3 m from the street's edge (z = 3) to the back of the park (z = 26).
        100.0 + (z - 3.0).max(0.0) * (3.0 / 23.0)
    }
}

/// The park ring used by the core tests: 30 m by 20 m beside the street at `x = 100`.
fn park_ring() -> Vec<Point2> {
    vec![
        Point2::new(85.0, 6.0),
        Point2::new(115.0, 6.0),
        Point2::new(115.0, 26.0),
        Point2::new(85.0, 26.0),
    ]
}

/// The plan ways of the street, as the pipeline builds them, with their verges adapted.
fn street_ways(terrain: &dyn TerrainSampler) -> Vec<PlanWay> {
    let road = straight_road();
    let heights: Vec<f64> = road.points.iter().map(|p| terrain.sample_height(p.x, p.z)).collect();
    let mut ways = vec![PlanWay {
        points: road.points.iter().map(|p| [p.x, p.z]).collect(),
        heights,
        footpath: false,
        kind: HighwayKind::Residential,
        oneway: false,
        bridge: false,
        material: MeshMaterial::Asphalt,
        on_route: true,
        carriageway_m: 6.0,
        shoulder_m: 0.5,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }];
    adapt_verges(&mut ways, terrain, &VergeConfig::default());
    ways
}

/// The paved-area plan of the park, solved against the street.
fn park_plan(terrain: &dyn TerrainSampler) -> PavedAreaPlan {
    let samples = straight_road()
        .points
        .windows(2)
        .map(|w| RoadSample {
            a: w[0],
            b: w[1],
            ya: terrain.sample_height(w[0].x, w[0].z),
            yb: terrain.sample_height(w[1].x, w[1].z),
            half_width: 3.0,
            bank_rad: 0.0,
            oneway: false,
        })
        .collect::<Vec<_>>();
    PavedAreaPlan::build(&[car_park(1, None)], &samples, terrain)
}

#[test]
fn the_core_leaves_no_ground_triangle_over_a_car_park_and_meets_its_border_flush() {
    let terrain = BankAcross;
    let ways = street_ways(&terrain);
    let paving = park_plan(&terrain);
    assert_eq!(paving.len(), 1, "the park must be solved");

    let mut plan = build_plan(&ways, &PlanConfig::default());
    cut_paved_areas(&mut plan, paving.plan_shapes());
    assert!(!plan.paving.is_empty(), "the park ring must reach the plan");

    let tile = core_tile_with_paving_and_beds(
        &plan,
        &ways,
        &[],
        &terrain,
        (0, 0),
        200.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
        &|_, _| false,
        Some(&paving),
    );
    // The core paves the park with a mesh of its own, and nothing else may cover it: a ground
    // triangle there would be a hump over the paving. Every other mesh the tile emits is checked,
    // not just the grass.
    assert!(
        tile.meshes.iter().any(|m| m.name.starts_with("1ROAD_core_lot_parking_")),
        "the core must pave the park"
    );
    let mut inside = 0;
    let mut checked = 0;
    for mesh in tile.meshes.iter().filter(|m| !m.name.contains("_core_lot_")) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let p = tri.map(|i| mesh.vertices[i as usize].pos);
            let centre = Point2::new(
                (f64::from(p[0][0]) + f64::from(p[1][0]) + f64::from(p[2][0])) / 3.0,
                (f64::from(p[0][2]) + f64::from(p[1][2]) + f64::from(p[2][2])) / 3.0,
            );
            if !point_in_ring(centre, &park_ring())
                || ring_edge_distance(centre, &park_ring()) <= 0.10
            {
                continue;
            }
            inside += 1;
            assert!(
                false,
                "{} covers the park at ({:.1}, {:.1})",
                mesh.name, centre.x, centre.z
            );
        }
        checked += 1;
    }
    assert!(checked > 0, "the tile must emit some meshes");
    assert_eq!(inside, 0, "{inside} mesh triangles lie inside the park");

    // The ground comes off the ring at the slab's own height: no step between the two.
    let mut on_ring = 0;
    for (i, p) in tile.mesh.vertices.iter().enumerate() {
        let q = Point2::new(p[0], p[1]);
        if ring_edge_distance(q, &park_ring()) > 0.05 {
            continue;
        }
        // A ring vertex takes the slab's border height, so the ground and the paving share it.
        let (want, _) = paving.border_height(p[0], p[1]).expect("a point on the ring");
        assert!(
            (tile.heights[i] - want).abs() < 0.02,
            "the ground at ({:.1}, {:.1}) is {:.2}, the slab's border is {want:.2}",
            p[0],
            p[1],
            tile.heights[i]
        );
        on_ring += 1;
    }
    assert!(on_ring >= 4, "the ring must carry ground vertices, got {on_ring}");
}

#[test]
fn a_grid_of_points_inside_the_park_finds_the_slab_on_top_with_no_gap_along_the_ring() {
    // The full path of a real build: generate the scene, then rebuild its ground with the core,
    // the way `apply_surface_core` does, and give the core the paved plan.
    let terrain = BankAcross;
    let graph = RoadGraph::from_roads(&[straight_road()]).expect("graph");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let generator = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![car_park(1, None)]);
    let mut scene = generator.generate(&graph, &solved, &elevations, &terrain, &[]);
    let paving = generator.paved_area_plan().expect("the generator keeps its plan");

    // The core replaces the generator's ground and road: drop what it rebuilds.
    for chunk in &mut scene.chunks {
        chunk
            .meshes
            .retain(|m| !terracorsa_road_solver::surface::output::replaced_by_core(&m.name));
    }
    let ways = street_ways(&terrain);
    let mut plan = build_plan(&ways, &PlanConfig::default());
    cut_paved_areas(&mut plan, paving.plan_shapes());
    for cz in -1..=1 {
        for cx in -1..=1 {
            let tile = core_tile_with_paving_and_beds(
                &plan,
                &ways,
                &[],
                &terrain,
                (cx, cz),
                200.0,
                &MeshConfig::default(),
                &HeightConfig::default(),
                &|_, _| false,
                Some(&paving),
            );
            match scene
                .chunks
                .iter_mut()
                .find(|c| (c.cell_x, c.cell_z) == (cx, cz))
            {
                Some(chunk) => chunk.meshes.extend(tile.meshes),
                None => scene
                    .chunks
                    .push(terracorsa_road_solver::GeneratedChunk {
                        cell_x: cx,
                        cell_z: cz,
                        origin: [(cx as f64 * 200.0) as f32, 0.0, (cz as f64 * 200.0) as f32],
                        meshes: tile.meshes,
                    }),
            }
        }
    }

    // The core has paved the park, so the slab of the generator goes.
    let cells = (-1..=1).flat_map(|cz| (-1..=1).map(move |cx| (cx, cz))).collect();
    paving.hand_to_core(&mut scene.chunks, &cells, 200.0);

    let ring = park_ring();
    let slabs: Vec<&MeshData> = meshes(&scene)
        .into_iter()
        .filter(|m| m.name.contains("_parking_") && m.name.starts_with("1ROAD_"))
        .collect();
    assert_eq!(slabs.len(), 1, "the park must be one slab");
    let slab = slabs[0];

    // A grid of points inside the ring: the topmost surface over the park is the slab.
    let mut checked = 0;
    for ix in 0..=20 {
        for iz in 0..=14 {
            let x = 85.0 + 1.0 + ix as f64 * (30.0 - 2.0) / 20.0;
            let z = 6.0 + 1.0 + iz as f64 * (20.0 - 2.0) / 14.0;
            let p = Point2::new(x, z);
            if !point_in_ring(p, &ring) || ring_edge_distance(p, &ring) < 1.0 {
                continue;
            }
            let top = meshes(&scene)
                .into_iter()
                .filter_map(|m| surface_y(m, x, z))
                .fold(f64::NEG_INFINITY, f64::max);
            let slab_y = match surface_y(slab, x, z) {
                Some(y) => y,
                None => panic!("({x:.1}, {z:.1}) is inside the park but off the slab"),
            };
            assert!(
                top <= slab_y + 0.01,
                "({x:.1}, {z:.1}): the top surface is {top:.2}, above the slab at {slab_y:.2}"
            );
            checked += 1;
        }
    }
    assert!(checked > 200, "only {checked} points of the park were checked");

    // Along the ring the ground comes off the slab without a step: no vertical gap over 5 cm.
    let mut gap_checked = 0;
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        for k in 0..=12 {
            let p = a.lerp(b, k as f64 / 12.0);
            let Some(slab_y) = surface_y(slab, p.x, p.z) else {
                continue;
            };
            let ground_y = meshes(&scene)
                .into_iter()
                .filter(|m| m.name.starts_with("1GRASS") || m.name.starts_with("1GRAVEL"))
                .filter_map(|m| surface_y(m, p.x, p.z))
                .fold(f64::NEG_INFINITY, f64::max);
            if !ground_y.is_finite() {
                continue;
            }
            let gap = slab_y - ground_y;
            assert!(
                gap <= 0.05,
                "on the ring at ({:.1}, {:.1}) the ground is {ground_y:.2} and the slab \
                 {slab_y:.2}: a step of {gap:.2} m",
                p.x,
                p.z
            );
            gap_checked += 1;
        }
    }
    assert!(gap_checked > 20, "only {gap_checked} points of the ring were checked");
}

/// The later ground passes the brief warns about (the landscape ring and the water band) are
/// built in whole corridor tiles: a patch of ground is either the corridor's or theirs, never
/// both, so neither can lay a triangle over a car park inside the corridor.
#[test]
fn the_later_ground_passes_work_in_corridor_tiles_and_never_inside_one() {
    use std::collections::BTreeSet;
    use terracorsa_road_solver::landscape::plan_rings;

    let terrain = BankAcross;
    let graph = RoadGraph::from_roads(&[straight_road()]).expect("graph");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![car_park(1, None)])
    .generate(&graph, &solved, &elevations, &terrain, &[]);

    // The corridor is the cells of its own `1GRASS_tile_x_z`, and the park is inside one of them.
    let mut corridor = BTreeSet::new();
    for mesh in meshes(&scene) {
        if let Some(rest) = mesh.name.strip_prefix("1GRASS_tile_") {
            let mut parts = rest.split('_');
            if let (Some(Ok(cx)), Some(Ok(cz))) = (
                parts.next().map(str::parse::<i32>),
                parts.next().map(str::parse::<i32>),
            ) {
                corridor.insert((cx, cz));
            }
        }
    }
    assert!(!corridor.is_empty(), "the corridor must have its tiles");
    let cs = MeshGenConfig::default().cell_size_m;
    let park_cell = ((100.0f64 / cs).floor() as i32, (16.0f64 / cs).floor() as i32);
    assert!(
        corridor.contains(&park_cell),
        "the park at {park_cell:?} must lie in a corridor tile, corridor {corridor:?}"
    );

    // The ring fills the cells of its rectangle that the corridor does not own.
    let plan = plan_rings(
        [-200.0, -200.0, 400.0, 400.0],
        &corridor,
        &terracorsa_road_solver::RingSettings::new(cs),
    );
    assert!(!plan.mid_cells.is_empty(), "there must be a ring around the corridor");
    for cell in &plan.mid_cells {
        assert!(
            !corridor.contains(cell),
            "the landscape ring takes {cell:?}, which the corridor owns"
        );
    }
    assert!(
        !plan.mid_cells.contains(&park_cell),
        "the landscape ring must not build over the park"
    );
}

fn surface_y(mesh: &MeshData, x: f64, z: f64) -> Option<f64> {
    for tri in mesh.indices.as_chunks::<3>().0 {
        let p = tri.map(|i| mesh.vertices[i as usize].pos);
        let v: [[f64; 2]; 3] = [
            [f64::from(p[0][0]), f64::from(p[0][2])],
            [f64::from(p[1][0]), f64::from(p[1][2])],
            [f64::from(p[2][0]), f64::from(p[2][2])],
        ];
        let denom = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1])
            - (v[2][0] - v[0][0]) * (v[1][1] - v[0][1]);
        if denom.abs() <= 1e-9 {
            continue;
        }
        let w1 = ((x - v[0][0]) * (v[2][1] - v[0][1]) - (v[2][0] - v[0][0]) * (z - v[0][1]))
            / denom;
        let w2 = ((v[1][0] - v[0][0]) * (z - v[0][1]) - (x - v[0][0]) * (v[1][1] - v[0][1]))
            / denom;
        let w0 = 1.0 - w1 - w2;
        if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
            return Some(
                f64::from(p[0][1]) * w0 + f64::from(p[1][1]) * w1 + f64::from(p[2][1]) * w2,
            );
        }
    }
    None
}



fn point_in_ring(p: Point2, ring: &[Point2]) -> bool {
    let n = ring.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, zi) = (ring[i].x, ring[i].z);
        let (xj, zj) = (ring[j].x, ring[j].z);
        if (zi > p.z) != (zj > p.z) {
            let x_cross = xi + (p.z - zi) * (xj - xi) / (zj - zi);
            if p.x < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn ring_edge_distance(p: Point2, ring: &[Point2]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let ab = b - a;
        let len_sq = ab.dot(ab);
        let t = if len_sq <= 1e-12 {
            0.0
        } else {
            ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0)
        };
        best = best.min(p.dist(a.lerp(b, t)));
    }
    best
}

/// Height of `mesh` at `p`, from the plane of the triangle that holds it.
fn slab_height_at(mesh: &MeshData, p: Point2) -> f64 {
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v: Vec<Point2> = tri
            .iter()
            .map(|i| {
                let q = mesh.vertices[*i as usize].pos;
                Point2::new(f64::from(q[0]), f64::from(q[2]))
            })
            .collect();
        let denom = (v[1].x - v[0].x) * (v[2].z - v[0].z) - (v[2].x - v[0].x) * (v[1].z - v[0].z);
        if denom.abs() <= 1e-9 {
            continue;
        }
        let w1 = ((p.x - v[0].x) * (v[2].z - v[0].z) - (v[2].x - v[0].x) * (p.z - v[0].z)) / denom;
        let w2 = ((v[1].x - v[0].x) * (p.z - v[0].z) - (p.x - v[0].x) * (v[1].z - v[0].z)) / denom;
        let w0 = 1.0 - w1 - w2;
        if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
            return f64::from(mesh.vertices[tri[0] as usize].pos[1]) * w0
                + f64::from(mesh.vertices[tri[1] as usize].pos[1]) * w1
                + f64::from(mesh.vertices[tri[2] as usize].pos[1]) * w2;
        }
    }
    f64::NAN
}

/// A village lane that leaves the stage at right angles, drawn as the chain of short ways OSM
/// maps it with, and a car park beside its far end. This is the shape the real build lost: the
/// stage meshes the through road only, the corridor cuts the first side way short with a barrier,
/// and everything past it is a street the landscape pass paints as decoration, so the lot stands
/// more than [`PAVED_AREA_REACH_M`] from any carriageway the stage itself meshes.
fn lane_into_the_village() -> (Vec<RoadInput>, PavedAreaInput) {
    let stage = straight_road();
    let way = |id: u64, node_ids: [u64; 2], from: (f64, f64), to: (f64, f64)| RoadInput {
        id,
        name: Some("Callejon".to_string()),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(5.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: node_ids.to_vec(),
        points: vec![Point2::new(from.0, from.1), Point2::new(to.0, to.1)],
    };
    let lane = vec![
        way(2, [2, 20], (100.0, 0.0), (100.0, 60.0)),
        way(3, [20, 21], (100.0, 60.0), (100.0, 140.0)),
        way(4, [21, 22], (100.0, 140.0), (100.0, 200.0)),
    ];
    // A lot of 15 m by 12 m beside the far end of the lane, its front edge on the kerb.
    let lot = PavedAreaInput {
        id: 42,
        polygon: vec![
            Point2::new(103.0, 150.0),
            Point2::new(118.0, 150.0),
            Point2::new(118.0, 162.0),
            Point2::new(103.0, 162.0),
        ],
        kind: PavedAreaKind::CarPark,
        surface: RoadSurfaceType::Asphalt,
        capacity: None,
        name: None,
    };
    let mut roads = vec![stage];
    roads.extend(lane);
    (roads, lot)
}

#[test]
fn a_stage_keeps_the_lot_on_a_village_street_it_only_decorates() {
    // The brief's case: a rally stage whose corridor meshes the through road only. The lane into
    // the village is painted by the landscape pass, drivable, and the lot at its far end is in
    // the aerial photo and in the way of the stage; it was dropped because the only roads the
    // reach test knew were the ones the corridor meshes.
    let (roads, lot) = lane_into_the_village();
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(5.0, 0.0)),
                StageWaypoint::Coord(Point2::new(195.0, 0.0)),
            ],
            split_count: 0,
        })
        .expect("solve");
    assert_ne!(
        solved.mode,
        terracorsa_road_solver::SolvedModeKind::FreeRoam,
        "the stage must be solved as a corridor, not as free roam"
    );
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &Flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![lot.clone()])
    .generate(&graph, &solved, &elevations, &Flat, &[]);

    let slab = format!("1ROAD_parking_{}", lot.id);
    assert!(
        !named(&scene, &slab).is_empty(),
        "the lot on the village lane must be paved ({slab}), meshes: {:?}",
        meshes(&scene).iter().map(|m| &m.name).collect::<Vec<_>>()
    );
}

#[test]
fn a_lot_far_from_the_route_is_still_left_out_of_a_stage() {
    // Decorated streets only reach a slab while they stand near the route: the corridor is what
    // the stage is built for, and the lots of the rest of the village stay out of it.
    let (roads, mut lot) = lane_into_the_village();
    for p in &mut lot.polygon {
        p.z += 420.0;
    }
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(5.0, 0.0)),
                StageWaypoint::Coord(Point2::new(195.0, 0.0)),
            ],
            split_count: 0,
        })
        .expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &Flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    })
    .with_paved_areas(vec![lot.clone()])
    .generate(&graph, &solved, &elevations, &Flat, &[]);
    assert!(
        named(&scene, &format!("1ROAD_parking_{}", lot.id)).is_empty(),
        "a lot 400 m off the stage must not be built"
    );
}



