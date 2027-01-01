// SPDX-License-Identifier: AGPL-3.0-or-later

//! The stone parapet of an unpaved track: where it goes and what it is made of.
//!
//! A track gets no bionda (there is no paved shoulder to bolt one to), so what protects a drop
//! beside a forest or mountain track is a rubble wall bedded into the verge. The cases are the
//! ones the rule has to answer: a track on a shelf gets the wall on the side that falls, a flat
//! track gets nothing, and a paved road keeps its bionda.

use terracorsa_road_solver::{
    solve_all, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshMaterial, Point2, RoadInput, RoadSurfaceType, StageWaypoint, SurfaceKind, TerrainSampler,
    TrackMode,
};

fn road(id: u64, kind: HighwayKind, surface: RoadSurfaceType, pts: Vec<(f64, f64)>) -> RoadInput {
    let nodes: Vec<u64> = (0..pts.len() as u64).collect();
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind,
        surface,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes,
        points: pts.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Solves one road from its first to its last node.
fn scene_of(
    road: RoadInput,
    terrain: &dyn TerrainSampler,
) -> GeneratedScene {
    scene_with(road, terrain, MeshGenConfig { track_parapets: true, ..MeshGenConfig::default() })
}

fn scene_with(road: RoadInput, terrain: &dyn TerrainSampler, config: MeshGenConfig) -> GeneratedScene {
    let last = road.points.len() as u64 - 1;
    let (_, _, _, scene) = solve_all(
        &[road],
        &[],
        terrain,
        &TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::NodeId(0), StageWaypoint::NodeId(last)],
            split_count: 0,
        },
        ElevationSolverConfig::default(),
        config,
    )
    .expect("track solve");
    scene
}

fn named<'a>(scene: &'a GeneratedScene, prefix: &'a str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|chunk| chunk.meshes.iter())
        .filter(|mesh| mesh.name.starts_with(prefix))
        .collect()
}

/// The track runs along X on a shelf: the ground only falls from 8 m off the axis, which is where
/// a single probe four metres off the edge would see nothing.
fn shelf_terrain(_x: f64, z: f64) -> f64 {
    if z.abs() > 8.0 {
        96.0
    } else {
        100.0
    }
}

#[test]
fn a_track_on_a_shelf_gets_its_parapet_on_the_side_that_falls() {
    let road = road(
        1,
        HighwayKind::Track,
        RoadSurfaceType::Gravel,
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    let scene = scene_of(road, &shelf_terrain);
    let walls: Vec<_> = named(&scene, "parapet_");
    assert!(
        !walls.is_empty(),
        "una pista con un desnivel de 4 m al borde lleva pretil de piedra"
    );
    assert!(
        scene
            .chunks
            .iter()
            .flat_map(|chunk| chunk.meshes.iter())
            .all(|mesh| mesh.material != "galvanised"),
        "en una pista de tierra no va bionda: no hay arcén donde atornillarla"
    );

    // The wall stands outboard of the asphalt, is made of rubble and is seen, not hit: the hit is
    // taken by its own block, like the beam's.
    for wall in &walls {
        assert_eq!(
            wall.mesh_material,
            MeshMaterial::StoneRubble,
            "{} no es de piedra",
            wall.name
        );
        assert!(!wall.is_physics, "{} no puede ser algo que el coche toque", wall.name);
        assert_eq!(wall.surface_kind, SurfaceKind::Wall);
        for vertex in &wall.vertices {
            assert!(
                f64::from(vertex.pos[2]).abs() > 2.4,
                "ningún vértice del pretil puede caer sobre la calzada: z={}",
                vertex.pos[2]
            );
        }
    }

    // Collision: one block per side, invisible and solid, from under the verge to the top of the
    // wall.
    let colliders: Vec<_> = named(&scene, "1WALL_parapet_");
    assert!(
        !colliders.is_empty(),
        "el pretil tiene que colisionar (1WALL_)"
    );
    for collider in &colliders {
        assert!(
            collider.is_physics && collider.is_collision_only(),
            "{} se vería",
            collider.name
        );
        let top = collider
            .vertices
            .iter()
            .map(|vertex| vertex.pos[1])
            .fold(f32::MIN, f32::max);
        let bottom = collider
            .vertices
            .iter()
            .map(|vertex| vertex.pos[1])
            .fold(f32::INFINITY, f32::min);
        assert!(
            (top - 100.0 - 0.70).abs() < 0.20,
            "el bloque llega a lo alto del muro: {top}"
        );
        assert!(
            bottom < 99.4,
            "el bloque se entierra bajo el arcén: {bottom}"
        );
    }
}

#[test]
fn a_flat_track_gets_no_parapet() {
    let road = road(
        1,
        HighwayKind::Track,
        RoadSurfaceType::Dirt,
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    let scene = scene_of(road, &|_x: f64, _z: f64| 100.0);
    assert!(
        named(&scene, "parapet_").is_empty() && named(&scene, "1WALL_parapet_").is_empty(),
        "una pista llana no lleva pretil: no hay desnivel que proteger"
    );
}

#[test]
fn the_same_shelf_on_a_paved_road_takes_the_bionda_and_no_parapet() {
    let road = road(
        1,
        HighwayKind::Secondary,
        RoadSurfaceType::Asphalt,
        vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)],
    );
    let scene = scene_of(road, &shelf_terrain);
    assert!(
        !named(&scene, "guardrail_l_").is_empty() && !named(&scene, "guardrail_r_").is_empty(),
        "el desnivel de una carretera asfaltada lo protege la bionda"
    );
    assert!(
        named(&scene, "parapet_").is_empty(),
        "el pretil de piedra es de la pista de tierra, no de la carretera"
    );
}

/// By default a dirt track has nothing beside it, fall or no fall: neither wall nor beam.
#[test]
fn a_dirt_track_on_a_shelf_has_no_barrier_unless_asked_for() {
    for kind in [HighwayKind::Track, HighwayKind::Unclassified] {
        let road = road(1, kind, RoadSurfaceType::Dirt, vec![(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)]);
        let scene = scene_with(road, &shelf_terrain, MeshGenConfig::default());
        for prefix in ["parapet_", "1WALL_parapet_", "guardrail_", "1WALL_guardrail_", "POST_delineator"] {
            assert!(named(&scene, prefix).is_empty(), "{kind:?}: {prefix}");
        }
    }
}
