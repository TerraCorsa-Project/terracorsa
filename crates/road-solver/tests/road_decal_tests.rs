// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Decals of the road surface: repairs, tar-sealed cracks, covers and the crumbled edge.
//!
//! They are gear laid a few millimetres over the carriageway, so three things have to hold before
//! they can ship: nothing is drawn outside the asphalt, the cost per kilometre stays bounded, and
//! the same road always carries the same decals.

use terracorsa_road_solver::surface::heights::HeightConfig;
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::{clip_markings_to_carriageway, core_tile};
use terracorsa_road_solver::surface::plan::{
    build_plan, PlanConfig, PlanWay, SurfaceClass, SurfacePlan,
};
use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    StreetAnnotations, SurfaceKind, TrackMode,
};

fn road(
    id: u64,
    kind: HighwayKind,
    nodes: [u64; 2],
    points: [(f64, f64); 2],
    width_m: f32,
) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(width_m),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn generate(roads: &[RoadInput], waypoints: &[[f64; 2]]) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .generate(&graph, &solved, &elevations, &flat, &[])
}

fn plan_ways(roads: &[RoadInput]) -> Vec<PlanWay> {
    roads
        .iter()
        .map(|r| PlanWay {
            points: r.points.iter().map(|p| [p.x, p.z]).collect(),
            heights: vec![100.0; r.points.len()],
            footpath: false,
            kind: r.kind,
            oneway: r.oneway,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: true,
            carriageway_m: f64::from(r.width_m.unwrap_or(6.0)),
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        })
        .collect()
}

/// Builds the plan and the core tiles of a scene and clips its overlays onto them.
fn clip_to_core(roads: &[RoadInput], scene: &mut GeneratedScene) -> SurfacePlan {
    let ways = plan_ways(roads);
    let plan = build_plan(&ways, &PlanConfig::default());
    let tiles: Vec<_> = (-2..=2)
        .flat_map(|cx| {
            let plan_ref = &plan;
            let ways_ref = &ways;
            (-2..=2).map(move |cz| {
                let ground = |_: f64, _: f64| 100.0;
                core_tile(
                    plan_ref,
                    ways_ref,
                    &ground,
                    (cx, cz),
                    100.0,
                    &MeshConfig::default(),
                    &HeightConfig::default(),
                )
            })
        })
        .collect();
    clip_markings_to_carriageway(&plan, &tiles, scene);
    plan
}

fn decal_meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.mesh_material == MeshMaterial::Decal)
        .collect()
}

/// Triangles of the decal meshes, as three `[x, y, z]` corners.
fn decal_triangles(scene: &GeneratedScene) -> Vec<[[f32; 3]; 3]> {
    let mut out = Vec::new();
    for mesh in decal_meshes(scene) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            out.push(tri.map(|i| mesh.vertices[i as usize].pos));
        }
    }
    out
}

/// A straight two kilometre road through open country.
fn rural_road() -> Vec<RoadInput> {
    vec![road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(-1000.0, 0.0), (1000.0, 0.0)],
        6.5,
    )]
}

#[test]
fn the_decals_are_laid_on_the_carriageway_and_nowhere_else() {
    let roads = rural_road();
    let mut scene = generate(&roads, &[[-990.0, 0.0], [990.0, 0.0]]);
    let plan = clip_to_core(&roads, &mut scene);
    let tris = decal_triangles(&scene);
    assert!(
        tris.len() > 500,
        "two kilometres of secondary road carry repairs, seals and edges, got {} triangles",
        tris.len()
    );
    for tri in &tris {
        let cx = ((tri[0][0] + tri[1][0] + tri[2][0]) / 3.0) as f64;
        let cz = ((tri[0][2] + tri[1][2] + tri[2][2]) / 3.0) as f64;
        assert!(
            matches!(
                plan.class_at([cx, cz]),
                Some(SurfaceClass::Carriageway | SurfaceClass::Deck)
            ),
            "a decal was drawn outside the asphalt at ({cx:.2}, {cz:.2}): {:?}",
            plan.class_at([cx, cz])
        );
        // The narrowest decal is the tar seal, and even it stays inside the 6.5 m carriageway.
        assert!(
            cz.abs() <= 3.25,
            "a decal escaped the carriageway of a 6.5 m road at z = {cz:.2}"
        );
    }
    // They are gear, not a collision surface: no name may start with a digit and a surface key.
    for mesh in decal_meshes(&scene) {
        assert!(
            mesh.mesh_material == MeshMaterial::Decal && !mesh.is_physics,
            "{} must stay visual only",
            mesh.name
        );
        assert!(
            !mesh.name.starts_with('1'),
            "{} must never look like a collision surface",
            mesh.name
        );
        assert!(mesh.name.starts_with("decals_"), "{}", mesh.name);
        assert_eq!(mesh.material, "decals");
        assert_eq!(mesh.surface_kind, SurfaceKind::Road);
    }
}

#[test]
fn the_cost_per_kilometre_of_the_decals_stays_bounded() {
    let roads = rural_road();
    let mut scene = generate(&roads, &[[-990.0, 0.0], [990.0, 0.0]]);
    clip_to_core(&roads, &mut scene);
    let tris = decal_triangles(&scene);
    let km = 2.0;
    let per_km = tris.len() as f64 / km;
    // A thousand triangles per kilometre of overlay is a few hundred quads: the paint of the same
    // road costs eight times as much, so this budget is generous and still catches a runaway.
    assert!(
        per_km < 6000.0,
        "the decals cost {per_km:.0} triangles per kilometre, over the 6000 budget"
    );
    // One mesh per tag: the whole route is a handful of draw calls, not one per decal.
    assert!(
        decal_meshes(&scene).len() <= 4,
        "{} decal meshes for one road: the overlays are not merged",
        decal_meshes(&scene).len()
    );
}

#[test]
fn the_same_road_carries_the_same_decals_every_time() {
    let first = {
        let roads = rural_road();
        let mut scene = generate(&roads, &[[-990.0, 0.0], [990.0, 0.0]]);
        clip_to_core(&roads, &mut scene);
        decal_triangles(&scene)
    };
    let second = {
        let roads = rural_road();
        let mut scene = generate(&roads, &[[-990.0, 0.0], [990.0, 0.0]]);
        clip_to_core(&roads, &mut scene);
        decal_triangles(&scene)
    };
    assert_eq!(
        first.len(),
        second.len(),
        "the number of decal triangles changed between two identical runs"
    );
    let bits = |tri: &[[f32; 3]; 3]| tri.map(|p| p.map(f32::to_bits));
    assert!(
        first.iter().zip(&second).all(|(a, b)| bits(a) == bits(b)),
        "the decals moved between two identical runs"
    );
}

#[test]
fn a_junction_mouth_carries_no_decal() {
    // Two roads meeting in a T: the paint of the junction (the give-way bar, the edge lines that
    // turn) says what the surface is there, so the decals keep clear of it.
    let roads = vec![
        road(
            1,
            HighwayKind::Secondary,
            [1, 2],
            [(-400.0, 0.0), (0.0, 0.0)],
            6.5,
        ),
        road(
            2,
            HighwayKind::Secondary,
            [2, 3],
            [(0.0, 0.0), (0.0, 200.0)],
            6.0,
        ),
        road(
            3,
            HighwayKind::Secondary,
            [2, 4],
            [(0.0, 0.0), (400.0, 0.0)],
            6.5,
        ),
    ];
    let mut scene = generate(&roads, &[[-390.0, 0.0], [390.0, 0.0]]);
    clip_to_core(&roads, &mut scene);
    let tris = decal_triangles(&scene);
    assert!(!tris.is_empty(), "the main road must still carry decals");
    for tri in &tris {
        let cx = ((tri[0][0] + tri[1][0] + tri[2][0]) / 3.0) as f64;
        let cz = ((tri[0][2] + tri[1][2] + tri[2][2]) / 3.0) as f64;
        let distance_to_junction = cx.hypot(cz);
        assert!(
            distance_to_junction > 4.0,
            "a decal was laid on the junction mouth at ({cx:.2}, {cz:.2})"
        );
    }
}
