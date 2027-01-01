// SPDX-License-Identifier: AGPL-3.0-or-later

//! A roof stays over its house: no sheet of tiles over a courtyard or a notch.

use terracorsa_road_solver::{
    BuildingInput, ElevationSolver, ElevationSolverConfig, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, TrackMode,
};

fn inside(ring: &[(f64, f64)], x: f64, z: f64) -> bool {
    let mut hit = false;
    for (i, &(ax, az)) in ring.iter().enumerate() {
        let (bx, bz) = ring[(i + 1) % ring.len()];
        if (az > z) != (bz > z) && x < ax + (z - az) / (bz - az) * (bx - ax) {
            hit = !hit;
        }
    }
    hit
}

fn distance(ring: &[(f64, f64)], x: f64, z: f64) -> f64 {
    ring.iter()
        .enumerate()
        .map(|(i, &(ax, az))| {
            let (bx, bz) = ring[(i + 1) % ring.len()];
            let (dx, dz) = (bx - ax, bz - az);
            let t = (((x - ax) * dx + (z - az) * dz) / (dx * dx + dz * dz)).clamp(0.0, 1.0);
            (x - ax - dx * t).hypot(z - az - dz * t)
        })
        .fold(f64::INFINITY, f64::min)
}

fn roof_of(plan: &[(f64, f64)], shape: &str) -> MeshData {
    let road = RoadInput {
        id: 1,
        name: None,
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(140.0, 0.0)],
    };
    let house = BuildingInput {
        id: 900,
        polygon: plan.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        height_m: 6.4,
        levels: Some(2),
        kind: Some("house".into()),
        roof_shape: Some(shape.into()),
        ..Default::default()
    };
    let graph = RoadGraph::from_roads(&[road]).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .generate(&graph, &solved, &elevations, &flat, &[house]);
    scene
        .chunks
        .iter()
        .flat_map(|c| &c.meshes)
        .find(|m| m.name == "roof_bldg_900")
        .expect("roof")
        .clone()
}

#[test]
fn a_roof_never_spans_the_void_of_its_plan() {
    let plans: [(&str, &[(f64, f64)]); 4] = [
        ("u", &[(20., 14.), (34., 14.), (34., 28.), (30., 28.), (30., 18.), (24., 18.), (24., 28.), (20., 28.)]),
        ("l", &[(20., 14.), (36., 14.), (36., 20.), (26., 20.), (26., 30.), (20., 30.)]),
        ("t", &[(20., 14.), (38., 14.), (38., 20.), (32., 20.), (32., 30.), (26., 30.), (26., 20.), (20., 20.)]),
        // A courtyard drawn as one ring: the walls go in round it through a passage.
        ("courtyard", &[(20., 14.), (36., 14.), (36., 30.), (29., 30.), (29., 26.), (32., 26.), (32., 18.),
            (24., 18.), (24., 26.), (27., 26.), (27., 30.), (20., 30.)]),
    ];
    for (name, plan) in plans {
        for shape in ["hipped", "gabled", "pyramidal"] {
            let roof = roof_of(plan, shape);
            let mut covered = 0.0;
            for t in roof.indices.chunks_exact(3) {
                let p: Vec<[f32; 3]> = t.iter().map(|&i| roof.vertices[i as usize].pos).collect();
                let x = p.iter().map(|v| f64::from(v[0])).sum::<f64>() / 3.0;
                let z = p.iter().map(|v| f64::from(v[2])).sum::<f64>() / 3.0;
                // 0.38 m of eave, a little more at a mitred corner.
                assert!(
                    inside(plan, x, z) || distance(plan, x, z) <= 0.6,
                    "{name}/{shape}: roof over the void at ({x:.1}, {z:.1})"
                );
                let area = f64::from(
                    (p[1][0] - p[0][0]) * (p[2][2] - p[0][2]) - (p[2][0] - p[0][0]) * (p[1][2] - p[0][2]),
                );
                covered += area.abs() * 0.5;
            }
            let house: f64 = plan
                .iter()
                .enumerate()
                .map(|(i, &(x, z))| {
                    let (bx, bz) = plan[(i + 1) % plan.len()];
                    x * bz - bx * z
                })
                .sum::<f64>()
                .abs()
                * 0.5;
            assert!(covered >= house, "{name}/{shape}: {covered:.1} m2 of roof over {house:.1} m2");
        }
    }
}
