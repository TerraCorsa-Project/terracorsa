// SPDX-License-Identifier: AGPL-3.0-or-later

//! The guard that nothing is drawn above the lane has to know which surface the lane is: a gravel
//! or dirt stage has no tarmac under its wheels, so asking for `1ROAD_` leaves the guard with
//! nothing to compare against and every patch over the lane goes unnoticed.

use terracorsa_road_solver::{
    find_carriageway_overlays, GeneratedChunk, GeneratedScene, MeshData, MeshMaterial, SurfaceKind,
    Vertex,
};

/// A flat quad named `name` at height `y` over `[x0, z0, x1, z1]`.
fn quad(name: &str, kind: SurfaceKind, y: f32, [x0, z0, x1, z1]: [f32; 4]) -> MeshData {
    let vertices = [[x0, y, z0], [x1, y, z0], [x1, y, z1], [x0, y, z1]]
        .map(|pos| Vertex {
            pos,
            normal: [0.0, 1.0, 0.0],
            uv: [0.0, 0.0],
        })
        .to_vec();
    MeshData {
        name: name.to_string(),
        material: "test".to_string(),
        surface_kind: kind,
        mesh_material: MeshMaterial::Gravel,
        is_physics: true,
        vertices,
        indices: vec![0, 1, 2, 0, 2, 3],
    }
}

fn scene(meshes: Vec<MeshData>) -> GeneratedScene {
    GeneratedScene {
        chunks: vec![GeneratedChunk {
            cell_x: 0,
            cell_z: 0,
            origin: [0.0; 3],
            meshes,
        }],
        ai_fast_lane: Vec::new(),
        tv_cameras: Vec::new(),
        water: None,
    }
}

/// A patch laid half a metre over the loose lane of a gravel stage is an overlay: the lane of an
/// unpaved stage is the `1GRAVEL_` carriageway, not the tarmac the stage does not have.
#[test]
fn a_patch_over_a_gravel_lane_is_flagged() {
    for lane in [
        "1GRAVEL_core_gravel_0_0",
        "1DIRT_core_dirt_0_0",
        "1ROAD_core_asphalt_t1_0_0",
    ] {
        let overlays = find_carriageway_overlays(&scene(vec![
            quad(lane, SurfaceKind::Gravel, 100.0, [-20.0, -4.0, 20.0, 4.0]),
            quad("parking_pad", SurfaceKind::Pavement, 100.5, [0.0, -2.0, 1.0, 2.0]),
        ]));
        assert_eq!(overlays.len(), 1, "{lane}: {overlays:?}");
        assert_eq!(overlays[0].mesh_name, "parking_pad", "{lane}");
        assert!(
            (overlays[0].max_excess_m - 0.5).abs() < 0.01,
            "{lane}: {} m above the lane",
            overlays[0].max_excess_m
        );
    }
}

/// The ground of the corridor carries the same keys as the lane and is not the lane: the tile of a
/// gravel stage or the grass of the corridor is never the reference the guard measures against, so
/// a scene without a lane is left alone instead of reading its own ground as one.
#[test]
fn the_ground_of_the_corridor_is_not_the_lane() {
    for ground in [
        "1GRAVEL_tile_0_0",
        "1GRAVEL_shoulder_l_0_0",
        "1DIRT_terrain_r0c0",
        "1GRASS_tile_0_0",
    ] {
        let overlays = find_carriageway_overlays(&scene(vec![
            quad(ground, SurfaceKind::Gravel, 100.0, [-20.0, -4.0, 20.0, 4.0]),
            quad("parking_pad", SurfaceKind::Pavement, 100.5, [0.0, -2.0, 1.0, 2.0]),
        ]));
        assert!(overlays.is_empty(), "{ground}: {overlays:?}");
    }
}
