// SPDX-License-Identifier: AGPL-3.0-or-later

//! Stage dressing: the arches at the two lines, the props beside them and the hay bales of the
//! tight bends. The rules are checked on the plans, without a mesh in between.

use terracorsa_road_solver::stage_dressing::{
    plan_bale_groups, plan_stage_dressing, push_bale_group, ArchKind, RouteProbe, StageProp,
    ARCH_CLEAR_M, BALE_MAX_RADIUS_M, CONES_AT_START, KILOMETRE_POST_SPACING_M,
};
use terracorsa_road_solver::{
    solve_all, CircuitSelection, ElevationSolverConfig, HighwayKind, MeshData, MeshGenConfig,
    MeshMaterial, Point2, RoadInput, RoadSurfaceType, StageWaypoint, SurfaceKind, TrackMode,
};

fn road(
    id: u64,
    kind: HighwayKind,
    node_ids: Vec<u64>,
    pts: Vec<(f64, f64)>,
) -> RoadInput {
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

/// A straight stage of ~1.2 km, enough for a start line and one kilometre post.
fn straight_stage() -> Vec<RoadInput> {
    vec![road(
        1,
        HighwayKind::Secondary,
        vec![1, 2, 3, 4],
        vec![(0.0, 0.0), (400.0, 0.0), (800.0, 0.0), (1_200.0, 0.0)],
    )]
}

fn plan_of(roads: &[RoadInput], mode: TrackMode) -> terracorsa_road_solver::stage_dressing::StageDressing {
    let flat = |_: f64, _: f64| 10.0;
    let (_, solved, _, _) = solve_all(
        roads,
        &[],
        &flat,
        &mode,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    plan_stage_dressing(&solved, &|_, _| false)
}

#[test]
fn a_point_to_point_stage_gets_one_arch_at_each_end() {
    let dressing = plan_of(
        &straight_stage(),
        TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(4)],
            split_count: 1,
        },
    );
    let kinds: Vec<ArchKind> = dressing.arches.iter().map(|arch| arch.kind).collect();
    assert_eq!(
        kinds,
        vec![ArchKind::Start, ArchKind::Finish],
        "one arch per line, no arch on the split"
    );
    for arch in &dressing.arches {
        // The legs stand outside the carriageway: half the road plus the clearance.
        assert!(
            arch.half_span_m > 3.0,
            "the arch must span the road plus its shoulders, got {} m",
            arch.half_span_m
        );
        assert!(
            (arch.forward.x.hypot(arch.forward.z) - 1.0).abs() < 1e-6,
            "the forward axis of the arch is a unit vector"
        );
    }
    // The start banner is green and the finish one red: two different materials.
    assert_ne!(
        ArchKind::Start.banner_material(),
        ArchKind::Finish.banner_material()
    );
    assert!(
        (4.4..=4.8).contains(&ARCH_CLEAR_M),
        "the banner clears a truck and does not tower over the street"
    );
}

#[test]
fn the_start_line_gets_its_props_and_a_village_start_only_its_cones() {
    let stage = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(4)],
        split_count: 1,
    };
    let open = plan_of(&straight_stage(), stage.clone());
    let cones = open
        .props
        .iter()
        .filter(|prop| matches!(prop, StageProp::Cone { .. }))
        .count();
    assert_eq!(cones, CONES_AT_START, "a line is lined with cones");
    assert!(
        open.props.iter().any(|p| matches!(p, StageProp::Clock { .. })),
        "the start gets its clock"
    );
    assert!(
        open.props.iter().any(|p| matches!(p, StageProp::Tent { .. })),
        "the start gets the marshal tent"
    );

    let flat = |_: f64, _: f64| 10.0;
    let (_, solved, _, _) = solve_all(
        &straight_stage(),
        &[],
        &flat,
        &stage,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    // A start line inside a village leaves the clock and the tent out: there is a pavement and a
    // facade where they would stand.
    let urban = plan_stage_dressing(&solved, &|_, _| true);
    assert!(
        !urban
            .props
            .iter()
            .any(|p| matches!(p, StageProp::Clock { .. })),
        "a street start has no clock on a pavement"
    );
    assert!(
        !urban
            .props
            .iter()
            .any(|p| matches!(p, StageProp::Tent { .. })),
        "a street start has no tent inside a facade"
    );
    assert_eq!(
        urban
            .props
            .iter()
            .filter(|prop| matches!(prop, StageProp::Cone { .. }))
            .count(),
        CONES_AT_START
    );
}


#[test]
fn the_start_cones_rest_on_the_carriageway_not_on_the_terrain_beside_it() {
    let stage = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(4)],
        split_count: 1,
    };
    // A street cut into a slope: the terrain climbs on both sides of the line, so a cone placed
    // on the terrain at the edge of the asphalt floats above the carriageway.
    let valley = |_: f64, z: f64| 10.0 + 0.8 * z.abs();
    let (_, solved, _, scene) = solve_all(
        &straight_stage(),
        &[],
        &valley,
        &stage,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    let start = plan_stage_dressing(&solved, &|_, _| false).arches[0].distance_m;
    let line_y = solved.sample_at(start).pos;
    let cones: Vec<_> = scene
        .chunks
        .iter()
        .flat_map(|chunk| chunk.meshes.iter())
        .filter(|mesh| mesh.name.starts_with("stage_cones"))
        .collect();
    assert!(!cones.is_empty(), "the start keeps its cones");
    let foot = cones
        .iter()
        .flat_map(|mesh| mesh.vertices.iter())
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::INFINITY, f64::min);
    let road_y = valley(line_y.x, line_y.z);
    assert!(
        (foot - road_y).abs() < 0.3,
        "the foot of the cones sits on the road at {road_y:.2} m, got {foot:.2} m"
    );
}

/// Bale vertices of a stage that turns 90 degrees at node 2, with or without a road carrying on
/// straight through that junction.
fn bales_at_a_junction_turn(with_straight_on: bool) -> Vec<(f64, f64)> {
    let mut roads = vec![
        road(1, HighwayKind::Tertiary, vec![1, 2], vec![(0.0, 0.0), (300.0, 0.0)]),
        road(2, HighwayKind::Tertiary, vec![2, 3], vec![(300.0, 0.0), (300.0, 300.0)]),
    ];
    if with_straight_on {
        roads.push(road(3, HighwayKind::Tertiary, vec![2, 4], vec![(300.0, 0.0), (600.0, 0.0)]));
    }
    let flat = |_: f64, _: f64| 10.0;
    let stage = TrackMode::RallyStage {
        waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(3)],
        split_count: 1,
    };
    let (_, _, _, scene) = solve_all(
        &roads,
        &[],
        &flat,
        &stage,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    scene
        .chunks
        .iter()
        .flat_map(|chunk| chunk.meshes.iter())
        .filter(|mesh| mesh.name.starts_with("stage_bales"))
        .flat_map(|mesh| mesh.vertices.iter())
        .map(|v| (f64::from(v.pos[0]), f64::from(v.pos[2])))
        .collect()
}

#[test]
fn the_turn_of_a_junction_never_takes_bales_on_the_road_that_carries_on() {
    let alone = bales_at_a_junction_turn(false);
    assert!(
        !alone.is_empty(),
        "a lone 90 degree bend takes its bales on the outside (control)"
    );
    let at_junction = bales_at_a_junction_turn(true);
    for (x, z) in &at_junction {
        assert!(
            !(*x > 290.0 && z.abs() < 6.0),
            "a bale stands on the road that carries on straight: ({x:.1}, {z:.1})"
        );
    }
    assert!(
        at_junction.iter().all(|(x, z)| (x - 300.0).hypot(*z) > 12.0),
        "no bales inside the junction itself"
    );
}

#[test]
fn a_kilometre_post_stands_every_kilometre_and_not_before_the_last_twenty_meters() {
    let dressing = plan_of(
        &straight_stage(),
        TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(1), StageWaypoint::NodeId(4)],
            split_count: 1,
        },
    );
    let posts: Vec<u16> = dressing
        .props
        .iter()
        .filter_map(|prop| match prop {
            StageProp::KilometrePost { kilometre, .. } => Some(*kilometre),
            _ => None,
        })
        .collect();
    assert_eq!(posts, vec![1], "a 1.2 km stage has its PK 1");
    assert_eq!(dressing.kilometre_plates, posts);
    let post = dressing
        .props
        .iter()
        .find_map(|prop| match prop {
            StageProp::KilometrePost { base, facing, .. } => Some((*base, *facing)),
            _ => None,
        })
        .expect("post");
    // On the right of the direction of travel: `+Z` is south and the stage runs east, so the right
    // verge is at `+Z`.
    assert!(post.0.z > 0.0, "the post stands on the right verge");
    // The face looks back at the driver who comes up the stage.
    assert!(post.1.x < -0.9, "the plate reads towards the approach");
    assert!(KILOMETRE_POST_SPACING_M == 1_000.0);
}

fn probe(curvature: f64, guardrail: [bool; 2], urban: bool) -> RouteProbe {
    RouteProbe {
        pos: Point2::new(100.0, 0.0),
        tangent: Point2::new(1.0, 0.0),
        width_m: 7.0,
        curvature,
        urban,
        guardrail,
    }
}

#[test]
fn bales_go_on_the_outside_of_a_tight_bend_and_never_behind_a_guardrail() {
    let tight = 1.0 / (BALE_MAX_RADIUS_M * 0.5);
    // A right-hander: the outside is the left flank (slot 0).
    let right = plan_bale_groups(&[probe(tight, [false, false], false)]);
    assert_eq!(right.len(), 1, "one group per tight bend");
    let StageProp::Bales { base, away } = &right[0] else {
        panic!("a bend takes bales");
    };
    // `+X` is east, `+Z` is south and the stage runs east, so the right flank of a driver is `+Z`
    // and the outside of a right-hander is the left one (`-Z`).
    assert!(away.z < -0.9, "the group stands on the outer, left side");
    assert!(
        base.z < -3.5,
        "the group sits on the outer flank of the bend: {base:?}"
    );

    // A left-hander puts them on the right flank.
    let left = plan_bale_groups(&[probe(-tight, [false, false], false)]);
    let StageProp::Bales { away, .. } = &left[0] else {
        panic!("a left-hander takes bales");
    };
    assert!(away.z > 0.9, "the outer side of a left-hander is the right");

    // A guardrail on that edge already protects it.
    assert!(
        plan_bale_groups(&[probe(tight, [true, false], false)]).is_empty(),
        "no bales behind a bionda"
    );
    assert!(
        plan_bale_groups(&[probe(-tight, [false, true], false)]).is_empty(),
        "no bales behind a bionda on the outer flank"
    );
    // A gentle bend, a village and a wide radius take none.
    assert!(plan_bale_groups(&[probe(1.0 / 500.0, [false, false], false)]).is_empty());
    assert!(plan_bale_groups(&[probe(tight, [false, false], true)]).is_empty());
    assert!(
        plan_bale_groups(&[probe(1.0 / (BALE_MAX_RADIUS_M * 1.5), [false, false], false)])
            .is_empty(),
        "a radius above the threshold is not a tight bend"
    );
}

#[test]
fn one_bend_over_several_stations_takes_a_single_group() {
    let tight = 1.0 / (BALE_MAX_RADIUS_M * 0.5);
    let probes: Vec<RouteProbe> = (0..8)
        .map(|index| RouteProbe {
            pos: Point2::new(100.0 + index as f64, 0.0),
            ..probe(tight, [false, false], false)
        })
        .collect();
    assert_eq!(
        plan_bale_groups(&probes).len(),
        1,
        "at most one group per bend"
    );
}

#[test]
fn bales_never_stand_on_the_carriageway() {
    let tight = 1.0 / (BALE_MAX_RADIUS_M * 0.5);
    for curvature in [tight, -tight] {
        for width in [6.0_f32, 7.5, 12.0] {
            let mut sample = probe(curvature, [false, false], false);
            sample.width_m = width;
            let groups = plan_bale_groups(&[sample]);
            let StageProp::Bales { base, .. } = &groups[0] else {
                panic!("bales");
            };
            // Closest bale face to the centre line, measured on the bales themselves.
            let StageProp::Bales { away, .. } = &groups[0] else {
                panic!("bales");
            };
            let mut mesh = MeshData {
                name: "stage_bales".into(),
                material: "straw_bale".into(),
                surface_kind: SurfaceKind::Wall,
                mesh_material: MeshMaterial::StrawBale,
                is_physics: false,
                vertices: Vec::new(),
                indices: Vec::new(),
            };
            push_bale_group(&mut mesh, *base, *away, 0.0);
            let closest = mesh
                .vertices
                .iter()
                .map(|v| f64::from(v.pos[2]).abs())
                .fold(f64::INFINITY, f64::min);
            assert!(
                closest > f64::from(width) * 0.5 + 1.0,
                "the nearest bale is {closest:.2} m from the axis on a {width} m road"
            );
        }
    }
}

#[test]
fn a_freeroam_map_carries_no_stage_arch() {
    let flat = |_: f64, _: f64| 10.0;
    let (_, solved, _, _) = solve_all(
        &straight_stage(),
        &[],
        &flat,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    let dressing = plan_stage_dressing(&solved, &|_, _| false);
    assert!(
        dressing.arches.is_empty(),
        "no stage, no arch: {:?}",
        dressing.arches
    );
}

#[test]
fn the_circuit_start_line_is_the_only_gate_a_circuit_draws_an_arch_on() {
    // A closed circuit carries the gate `AC_TIME_0` at distance zero and, when it also has A2B
    // gates, those stay for a point-to-point stage. The plan keeps whatever the solver gates.
    let flat = |_: f64, _: f64| 10.0;
    // A closed loop: out east, back west along a parallel road, joined at both ends.
    let loop_roads = vec![
        road(1, HighwayKind::Secondary, vec![1, 2], vec![(0.0, 0.0), (300.0, 0.0)]),
        road(2, HighwayKind::Secondary, vec![2, 3], vec![(300.0, 0.0), (300.0, 200.0)]),
        road(3, HighwayKind::Secondary, vec![3, 4], vec![(300.0, 200.0), (0.0, 200.0)]),
        road(4, HighwayKind::Secondary, vec![4, 1], vec![(0.0, 200.0), (0.0, 0.0)]),
    ];
    let (_, solved, _, _) = solve_all(
        &loop_roads,
        &[],
        &flat,
        &TrackMode::StreetCircuit {
            selection: CircuitSelection::Area {
                center: None,
                max_radius_m: None,
            },
            target_length_m: None,
        },
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve the loop");
    let dressing = plan_stage_dressing(&solved, &|_, _| false);
    assert_eq!(
        dressing.arches.len(),
        1,
        "a circuit draws one arch, on its start line: {:?}",
        dressing.arches
    );
    assert_eq!(dressing.arches[0].kind, ArchKind::Start);
}

#[test]
fn the_arch_legs_stand_clear_of_the_carriageway_and_the_banner_hangs_over_it() {
    use terracorsa_road_solver::stage_dressing::{
        build_arch_meshes, ArchPlan, StageDressing, ARCH_BANNER_HEIGHT_M,
        ARCH_CLEAR_M, ARCH_LEG_CLEARANCE_M,
    };
    // A 7 m road on a straight line along `+X`: the arch legs go 1.10 m past the asphalt edge.
    let half_span = 7.0 / 2.0 + ARCH_LEG_CLEARANCE_M;
    let dressing = StageDressing {
        arches: vec![ArchPlan {
            kind: ArchKind::Start,
            center: Point2::new(500.0, 0.0),
            forward: Point2::new(1.0, 0.0),
            half_span_m: half_span,
            distance_m: 500.0,
        }],
        props: Vec::new(),
        kilometre_plates: Vec::new(),
    };
    let meshes = build_arch_meshes(&dressing);
    let lattice = meshes
        .iter()
        .find(|entry| entry.mesh.name == "gantry_legs_start")
        .expect("latticed legs");
    let banner = meshes
        .iter()
        .find(|entry| entry.mesh.name == "gantry_banner_start")
        .expect("painted banner");
    let collider = meshes
        .iter()
        .find(|entry| entry.mesh.name == "1WALL_gantry_start")
        .expect("collider");
    assert!(collider.mesh.is_physics, "the legs have to collide");
    assert!(!banner.mesh.is_physics, "the banner carries no collision");
    assert!(!lattice.mesh.is_physics, "the lattice is drawn, not collided");

    // `+Z` is the lateral axis of a road that runs east, so every vertex of a leg is at least the
    // half span away from the centre line: nothing of the arch stands on the asphalt.
    for entry in [&lattice, &collider] {
        for v in &entry.mesh.vertices {
            let lateral = (v.pos[2] as f64 - 0.0).abs();
            assert!(
                lateral >= 7.0 / 2.0 - 1e-3,
                "{} has a vertex {lateral:.2} m off the centre line, inside the carriageway",
                entry.mesh.name
            );
        }
    }
    // The banner spans the whole carriageway and hangs from the clear height up.
    let lowest = banner
        .mesh
        .vertices
        .iter()
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::INFINITY, f64::min);
    let highest = banner
        .mesh
        .vertices
        .iter()
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (lowest - ARCH_CLEAR_M).abs() < 1e-6,
        "the banner starts at the clear height of the arch: {lowest}"
    );
    assert!(
        (highest - (ARCH_CLEAR_M + ARCH_BANNER_HEIGHT_M)).abs() < 1e-6,
        "the banner is one board tall: {highest}"
    );
    let span = banner
        .mesh
        .vertices
        .iter()
        .map(|v| f64::from(v.pos[2]))
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| {
            (lo.min(z), hi.max(z))
        });
    assert!(
        span.1 - span.0 >= half_span * 2.0 - 1e-3,
        "the banner reaches both legs: {span:?}"
    );
    // The banner UVs are the plate itself, not a tile: it maps the whole texture across the board.
    let u_range = banner
        .mesh
        .vertices
        .iter()
        .map(|v| v.uv[1])
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
    assert!(
        (u_range.1 - u_range.0 - 1.0).abs() < 1e-4,
        "the banner maps the whole painted plate: {u_range:?}"
    );
}

#[test]
fn the_banner_word_reads_left_to_right_from_both_sides_of_the_line() {
    use terracorsa_road_solver::stage_dressing::{build_arch_meshes, ArchPlan, StageDressing};
    // Local axes: x east, -z north. A stage heading east: coming to the line the driver looks
    // east and has the north (-z) on his left; from the exit he looks west with the south (+z) on
    // his left. The start of the word (u = 0) has to be on the left of whoever reads it: seen in
    // a mirror it was the first thing a driver met at the start (measured on a generated stage).
    let dressing = StageDressing {
        arches: vec![ArchPlan {
            kind: ArchKind::Start,
            center: Point2::new(500.0, 0.0),
            forward: Point2::new(1.0, 0.0),
            half_span_m: 4.6,
            distance_m: 500.0,
        }],
        props: Vec::new(),
        kilometre_plates: Vec::new(),
    };
    let meshes = build_arch_meshes(&dressing);
    let banner = &meshes
        .iter()
        .find(|entry| entry.mesh.name == "gantry_banner_start")
        .expect("painted banner")
        .mesh;
    for (facing_x, left_z_sign, side) in [(-1.0_f32, -1.0_f32, "llegada"), (1.0, 1.0, "salida")] {
        let face: Vec<_> = banner
            .vertices
            .iter()
            .filter(|v| (v.normal[0] - facing_x).abs() < 1e-3)
            .collect();
        assert!(!face.is_empty(), "no hay cara hacia la {side}");
        let word_start = face
            .iter()
            .min_by(|a, b| a.uv[0].total_cmp(&b.uv[0]))
            .unwrap();
        assert!(
            word_start.pos[2] * left_z_sign > 0.0,
            "desde la {side} el cartel se lee en espejo (u = 0 en z = {})",
            word_start.pos[2]
        );
    }
}
