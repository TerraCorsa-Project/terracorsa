// SPDX-License-Identifier: AGPL-3.0-or-later

//! Village facades: what a street of houses looks like from the mesh up.
//!
//! These tests pin the three things the brief asks of a village: the houses do not all wear the
//! same wall, no window is cut by the corner of its house, and the roof hangs over the street with
//! a soffit under it instead of leaving a hole.

use std::collections::BTreeSet;

use terracorsa_road_solver::facade::{self, CORNER_MARGIN_M};
use terracorsa_road_solver::{
    BuildingInput, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData,
    MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType,
    StreetAnnotations, TrackMode,
};

fn street() -> Vec<RoadInput> {
    let points = [(-60.0, 0.0), (0.0, 0.0), (60.0, 0.0)];
    vec![RoadInput {
        id: 1,
        name: Some("Calle de prueba".to_string()),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![101, 102, 103],
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }]
}

/// A row of houses on both sides of the street, `count` per side, eight metres deep.
fn village(count: u64, first_id: u64) -> Vec<BuildingInput> {
    let mut out = Vec::new();
    for i in 0..count {
        let x = -54.0 + i as f64 * 10.5;
        for side in [-1.0_f64, 1.0] {
            let z0 = if side < 0.0 { -4.5 } else { 4.5 };
            let z1 = z0 + side * 8.0;
            out.push(BuildingInput {
                id: first_id + i * 2 + u64::from(side > 0.0),
                polygon: vec![
                    Point2::new(x - 4.75, z0),
                    Point2::new(x + 4.75, z0),
                    Point2::new(x + 4.75, z1),
                    Point2::new(x - 4.75, z1),
                ],
                height_m: 0.0,
                levels: Some(1 + (i % 3) as u32),
                kind: Some("house".to_string()),
                ..Default::default()
            });
        }
    }
    out
}

fn build_scene(buildings: &[BuildingInput]) -> GeneratedScene {
    let roads = street();
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .generate(&graph, &solved, &elevations, &flat, buildings)
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

#[test]
fn a_row_of_twenty_houses_wears_at_least_four_different_walls() {
    let scene = build_scene(&village(10, 500));
    let mut walls: Vec<String> = wall_meshes(&scene)
        .into_iter()
        .map(|(_, wall)| format!("{:?}", wall.mesh_material))
        .collect();
    let total = walls.len();
    walls.sort();
    walls.dedup();
    assert_eq!(total, 20, "the village raised {total} houses");
    assert!(
        walls.len() >= 4,
        "twenty houses of a street must wear at least four walls, got {walls:?}"
    );
    // The painted window grid of the old facade textures never reaches a village wall again.
    assert!(
        walls.iter().all(|name| !name.starts_with("Facade")),
        "a village wall keeps the painted window grid out of its texture: {walls:?}"
    );
}

/// The wall meshes of the village (`bldg_<id>`) with the id they belong to.
fn wall_meshes(scene: &GeneratedScene) -> Vec<(u64, &MeshData)> {
    meshes(&scene)
        .into_iter()
        .filter_map(|m| {
            let rest = m.name.strip_prefix("bldg_")?;
            let id: u64 = rest.parse().ok()?;
            Some((id, m))
        })
        .collect()
}

#[test]
fn the_wall_of_a_house_carries_no_painted_windows_and_keeps_its_courses_square() {
    let buildings = village(4, 900);
    let scene = build_scene(&buildings);
    for (id, wall) in wall_meshes(&scene) {
        assert!(
            !matches!(
                wall.mesh_material,
                MeshMaterial::Facade
                    | MeshMaterial::FacadeOchre
                    | MeshMaterial::FacadeSalmon
                    | MeshMaterial::FacadeStone
            ),
            "house {id} still paints its windows into the wall texture"
        );
        // The UVs advance in world metres on both axes: a wall of `h` metres covers `h / tile`
        // repeats of its material, so the courses of stone keep the height a mason lays them.
        let levels = buildings
            .iter()
            .find(|b| b.id == id)
            .and_then(|b| b.levels)
            .unwrap_or(1);
        let height = 3.2 * f64::from(levels);
        let tile = match wall.mesh_material {
            MeshMaterial::Stone | MeshMaterial::StoneRubble | MeshMaterial::Brick => 2.4,
            other => f64::from(other.uv_tile_m().max(0.1)),
        };
        let u_max = wall.vertices.iter().map(|v| v.uv[0]).fold(0.0_f32, f32::max);
        let v_max = wall.vertices.iter().map(|v| v.uv[1]).fold(0.0_f32, f32::max);
        assert!(
            u_max > 0.5,
            "the wall of house {id} does not repeat: u_max {u_max}"
        );
        let expected = (height / tile) as f32;
        // The wall runs down to the foot of the foundation (0.6 m below the ground the house
        // stands on), so the tile count is that of the wall plus its skirt.
        assert!(
            v_max >= expected - 0.05 && v_max <= expected + (0.7 / tile) as f32,
            "the wall of house {id} is {v_max} tiles high, expected {expected}"
        );
    }
}

#[test]
fn every_opening_is_a_quad_of_its_own_cell_and_none_crosses_a_corner() {
    let buildings = village(6, 1_200);
    let scene = build_scene(&buildings);
    let all = meshes(&scene);
    let mut openings = 0;
    let mut kinds: BTreeSet<u32> = BTreeSet::new();
    for mesh in &all {
        if mesh.mesh_material != MeshMaterial::FacadeAtlas {
            continue;
        }
        for quad in mesh.vertices.chunks(4) {
            let u: Vec<f32> = quad.iter().map(|v| v.uv[0]).collect();
            let v: Vec<f32> = quad.iter().map(|v| v.uv[1]).collect();
            let (u_min, u_max) = (
                u.iter().cloned().fold(f32::MAX, f32::min),
                u.iter().cloned().fold(f32::MIN, f32::max),
            );
            let (v_min, v_max) = (
                v.iter().cloned().fold(f32::MAX, f32::min),
                v.iter().cloned().fold(f32::MIN, f32::max),
            );
            // Every quad sits inside one cell of the atlas: a quad that spanned two cells would
            // show half a window next to half a door.
            let cell = (u_min * facade::FACADE_ATLAS_COLUMNS as f32).floor();
            assert!(
                (u_max <= (cell + 1.0) / facade::FACADE_ATLAS_COLUMNS as f32 + 1e-5),
                "quad spans more than one atlas column: u {u_min}..{u_max}"
            );
            let row = (v_min * facade::FACADE_ATLAS_ROWS as f32).floor();
            assert!(
                (v_max <= (row + 1.0) / facade::FACADE_ATLAS_ROWS as f32 + 1e-5),
                "quad spans more than one atlas row: v {v_min}..{v_max}"
            );
            let index = (row * facade::FACADE_ATLAS_COLUMNS as f32 + cell) as u32;
            if index != facade::CELL_QUOIN && index != facade::CELL_SHUTTER {
                kinds.insert(index);
            }
            openings += 1;
        }
    }
    assert!(openings > 40, "the village laid {openings} facade quads");
    assert!(
        kinds.contains(&facade::CELL_WINDOW),
        "a village street needs windows: {kinds:?}"
    );
    assert!(
        kinds
            .iter()
            .any(|k| *k == facade::CELL_DOOR || *k == facade::CELL_GARAGE),
        "a village street needs doors: {kinds:?}"
    );
    assert!(
        kinds.contains(&facade::CELL_WINDOW_BARS),
        "the ground floor keeps its barred windows: {kinds:?}"
    );
}

#[test]
fn the_windows_of_a_house_stay_clear_of_its_corners() {
    // Every opening quad of the village lies inside the wall it belongs to, at least the corner
    // margin away from the corner of the house: the corners carry the quoins and nothing else.
    let buildings = village(6, 1_400);
    let scene = build_scene(&buildings);
    for (id, wall) in wall_meshes(&scene) {
        let Some(building) = buildings.iter().find(|b| b.id == id) else {
            continue;
        };
        let xs = building.polygon.iter().map(|p| p.x).collect::<Vec<_>>();
        let zs = building.polygon.iter().map(|p| p.z).collect::<Vec<_>>();
        let (min_x, max_x) = (
            xs.iter().cloned().fold(f64::MAX, f64::min),
            xs.iter().cloned().fold(f64::MIN, f64::max),
        );
        let (min_z, max_z) = (
            zs.iter().cloned().fold(f64::MAX, f64::min),
            zs.iter().cloned().fold(f64::MIN, f64::max),
        );
        for v in &wall.vertices {
            let (x, z) = (v.pos[0] as f64, v.pos[2] as f64);
            assert!(
                x >= min_x - 0.2 && x <= max_x + 0.2 && z >= min_z - 0.2 && z <= max_z + 0.2,
                "the wall of house {id} leaves its own footprint at {x},{z}"
            );
        }
    }
    // And the plan itself keeps the margin: a window is never laid over a corner.
    for id in 0..80_u64 {
        for len in [3.4_f64, 5.0, 7.5, 9.0, 12.0] {
            let planned = facade::plan_face(&facade::FaceRequest {
                building_id: id,
                face_index: 0,
                wall_len_m: len,
                wall_height_m: 6.4,
                levels: 2,
                street_face: true,
                takes_door: true,
                shop: false,
            });
            for opening in planned {
                assert!(
                    opening.fits(len, CORNER_MARGIN_M),
                    "{:?} of a {len} m wall (id {id}) reaches a corner",
                    opening.kind
                );
            }
        }
    }
}

#[test]
fn the_roof_hangs_over_the_street_with_a_soffit_under_it() {
    let buildings = village(3, 1_600);
    let scene = build_scene(&buildings);
    let roofs: Vec<&MeshData> = meshes(&scene)
        .into_iter()
        .filter(|m| m.name.starts_with("roof_bldg_"))
        .collect();
    assert!(!roofs.is_empty(), "the village must raise roofs");
    for roof in roofs {
        let xs = roof.vertices.iter().map(|v| v.pos[0]).fold(f32::MAX, f32::min)
            ..=roof.vertices.iter().map(|v| v.pos[0]).fold(f32::MIN, f32::max);
        let zs = roof.vertices.iter().map(|v| v.pos[2]).fold(f32::MAX, f32::min)
            ..=roof.vertices.iter().map(|v| v.pos[2]).fold(f32::MIN, f32::max);
        // A roof is wider than the house it covers by the overhang on both sides.
        let width = xs.end() - xs.start();
        let depth = zs.end() - zs.start();
        assert!(
            width >= 9.5 + 0.6 || depth >= 8.0 + 0.6,
            "{} hangs only {width} x {depth} over its 9.5 x 8 house",
            roof.name
        );
        // The soffit faces down: without it the overhang is a hole from the street.
        let downward = roof
            .vertices
            .iter()
            .filter(|v| v.normal[1] < -0.9)
            .count();
        assert!(
            downward >= 8,
            "{} has no soffit under its eave ({downward} downward vertices)",
            roof.name
        );
    }
}

