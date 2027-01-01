// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The carriageway under the AI line keeps the road's own profile where a paved area is cut into
//! the side of it.
//!
//! A car park or a mapped street outline is solved against the road it meets, and the ground
//! beside it is held under its slab. That hold is the ground's: read on the asphalt as well, it
//! pulled the carriageway down to the paving's plane wherever the two met, and the road became a
//! staircase of flat plateaus a decimetre apart under the wheels. The paving adapts to the road,
//! never the other way round.

use terracorsa_road_solver::paved_areas::{PavedAreaPlan, RoadSample};
use terracorsa_road_solver::surface::heights::{adapt_verges, HeightConfig};
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::core_tile_with_paving_and_beds;
use terracorsa_road_solver::surface::plan::{build_plan, cut_paved_areas, PlanConfig, PlanWay};
use terracorsa_road_solver::{
    HighwayKind, MeshData, MeshMaterial, PavedAreaInput, PavedAreaKind, Point2, RoadInput,
    RoadSurfaceType, TerrainSampler, VergeConfig,
};

/// Height of the ground and of the road at `x`: a steady 6 % climb eastwards.
fn climb(x: f64) -> f64 {
    100.0 + 0.06 * x
}

/// The road of the test: 220 m of asphalt climbing east at 6 %, along `z = 100`.
fn climbing_road() -> RoadInput {
    let points: Vec<Point2> = (0..=22)
        .map(|i| Point2::new(f64::from(i) * 10.0, 100.0))
        .collect();
    RoadInput {
        id: 1,
        name: Some("Camino de subida".to_string()),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (1..=23).collect(),
        points,
    }
}

/// Ground that climbs with the road.
struct Climb;

impl TerrainSampler for Climb {
    fn sample_height(&self, x: f64, _z: f64) -> f64 {
        climb(x)
    }
}

/// A car park cut into the south side of the road: its mapped ring reaches over the carriageway,
/// as the ones of a village street do.
fn car_park_over_the_edge() -> PavedAreaInput {
    PavedAreaInput {
        id: 1,
        polygon: vec![
            Point2::new(60.0, 101.5),
            Point2::new(120.0, 101.5),
            Point2::new(120.0, 118.0),
            Point2::new(60.0, 118.0),
        ],
        kind: PavedAreaKind::CarPark,
        surface: RoadSurfaceType::Asphalt,
        capacity: None,
        name: None,
    }
}

/// A stretch of street mapped as an outline, laid across the road: the paving overlaps the
/// carriageway without being a way of its own.
fn street_outline() -> PavedAreaInput {
    PavedAreaInput {
        id: 2,
        polygon: vec![
            Point2::new(140.0, 94.0),
            Point2::new(180.0, 97.0),
            Point2::new(180.0, 103.0),
            Point2::new(140.0, 106.0),
        ],
        kind: PavedAreaKind::RoadOutline,
        surface: RoadSurfaceType::Asphalt,
        capacity: None,
        name: None,
    }
}

/// The plan ways of the road, as the pipeline builds them, with their verges adapted.
fn road_ways(terrain: &dyn TerrainSampler) -> Vec<PlanWay> {
    let road = climbing_road();
    let heights: Vec<f64> = road
        .points
        .iter()
        .map(|p| terrain.sample_height(p.x, p.z))
        .collect();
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

/// The paved-area plan of the two areas, solved against the road.
fn paving_plan(terrain: &dyn TerrainSampler) -> PavedAreaPlan {
    let samples = climbing_road()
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
    PavedAreaPlan::build(
        &[car_park_over_the_edge(), street_outline()],
        &samples,
        terrain,
    )
}

/// Height of the lane under `(x, z)` on the meshes of the tile, by the plane of the triangle that
/// covers it: the same reading `terracorsa audit` takes along the AI line.
fn lane_height(meshes: &[MeshData], x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for mesh in meshes {
        // The wheel surface of the profile: the asphalt of the carriageway, not its shoulder.
        if !mesh.name.contains("core_asphalt") || mesh.name.contains("_shoulder") {
            continue;
        }
        for tri in mesh.indices.as_chunks::<3>().0 {
            let p = tri.map(|i| mesh.vertices[i as usize].pos.map(f64::from));
            let det = (p[1][2] - p[2][2]) * (p[0][0] - p[2][0]) + (p[2][0] - p[1][0]) * (p[0][2] - p[2][2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let l1 = ((p[1][2] - p[2][2]) * (x - p[2][0]) + (p[2][0] - p[1][0]) * (z - p[2][2])) / det;
            let l2 = ((p[2][2] - p[0][2]) * (x - p[2][0]) + (p[0][0] - p[2][0]) * (z - p[2][2])) / det;
            let l3 = 1.0 - l1 - l2;
            if l1 < -1e-6 || l2 < -1e-6 || l3 < -1e-6 {
                continue;
            }
            let y = l1 * p[0][1] + l2 * p[1][1] + l3 * p[2][1];
            best = Some(best.map_or(y, |b: f64| b.max(y)));
        }
    }
    best
}

/// The lane of the tile, sampled every half metre of the road under its centreline.
fn lane_profile() -> Vec<(f64, f64)> {
    let terrain = Climb;
    let ways = road_ways(&terrain);
    let paving = paving_plan(&terrain);
    assert_eq!(paving.len(), 2, "both areas must be solved");
    let mut plan = build_plan(&ways, &PlanConfig::default());
    cut_paved_areas(&mut plan, paving.plan_shapes());
    assert!(!plan.paving.is_empty(), "the paving must reach the plan");
    let tile = core_tile_with_paving_and_beds(
        &plan,
        &ways,
        &[],
        &terrain,
        (0, 0),
        250.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
        &|_, _| false,
        Some(&paving),
    );
    let mut out = Vec::new();
    let mut x = 2.0;
    while x <= 218.0 {
        if let Some(y) = lane_height(&tile.meshes, x, 100.0) {
            out.push((x, y));
        }
        x += 0.5;
    }
    out
}

#[test]
fn the_lane_under_the_line_keeps_the_profile_of_a_paved_area_cut_into_it() {
    let profile = lane_profile();
    assert!(profile.len() > 400, "the lane must be sampled, got {}", profile.len());
    let worst = profile
        .iter()
        .map(|(x, y)| (y - climb(*x)).abs())
        .fold(0.0_f64, f64::max);
    let bad: Vec<(f64, f64)> = profile
        .iter()
        .filter(|(x, y)| (y - climb(*x)).abs() > 0.02)
        .copied()
        .collect();
    assert!(
        worst < 0.02,
        "the lane must follow the road's own profile beside a paved area, worst {worst:.3} m \
         away from it at {:?}",
        &bad[..bad.len().min(6)]
    );
}

#[test]
fn a_paved_area_cut_into_the_road_leaves_no_step_under_the_line() {
    let profile = lane_profile();
    let mut worst = (0.0_f64, 0.0_f64);
    for pair in profile.windows(2) {
        let (x0, y0) = pair[0];
        let (x1, y1) = pair[1];
        // What the grade explains over the half metre between the two samples.
        let jump = (y1 - y0) - 0.06 * (x1 - x0);
        if jump.abs() > worst.1.abs() {
            worst = (x0, jump);
        }
    }
    assert!(
        worst.1.abs() < 0.05,
        "the lane steps {:.3} m at x = {:.1} m, more than the 5 cm a step is",
        worst.1,
        worst.0
    );
}
