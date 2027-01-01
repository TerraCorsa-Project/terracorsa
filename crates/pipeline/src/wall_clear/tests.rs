// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

use super::*;
use terracorsa_road_solver::{MeshMaterial, SurfaceKind};

fn mesh(name: &str) -> MeshData {
    MeshData::new(name, "wall_concrete", SurfaceKind::Wall, MeshMaterial::Concrete, true)
}

fn quad(mesh: &mut MeshData, corners: [[f32; 3]; 4]) {
    let base = mesh.vertices.len() as u32;
    let vertex = |pos| Vertex { pos, normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] };
    mesh.vertices.extend(corners.map(vertex));
    mesh.indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
}

/// A flat road 6 m wide at height `y`, running along z or along x.
fn road(name: &str, y: f32, along_x: bool) -> MeshData {
    let mut m = mesh(name);
    for i in -20..20 {
        let (s, t) = (i as f32, (i + 1) as f32);
        let at = |across: f32, along: f32| {
            if along_x {
                [along, y, across]
            } else {
                [across, y, along]
            }
        };
        quad(&mut m, [at(-3.0, s), at(3.0, s), at(3.0, t), at(-3.0, t)]);
    }
    m
}

/// A wall standing on the line `x = at`, from `z0` to `z1`, between two heights.
fn wall(name: &str, x: f32, z: [f32; 2], y: [f32; 2]) -> MeshData {
    let mut m = mesh(name);
    let n = ((z[1] - z[0]) / 4.0).ceil() as usize;
    for i in 0..n {
        let step = (z[1] - z[0]) / n as f32;
        let (a, b) = (z[0] + step * i as f32, z[0] + step * (i + 1) as f32);
        quad(&mut m, [[x, y[0], a], [x, y[0], b], [x, y[1], b], [x, y[1], a]]);
    }
    m
}

/// Whether any point of a wall with collision stands over asphalt - 5 cm inside a road.
fn crosses(meshes: &[MeshData]) -> bool {
    let mut roads = Roads::default();
    meshes.iter().filter(|m| m.name.starts_with("1ROAD")).for_each(|m| roads.add(m));
    meshes
        .iter()
        .filter(|m| m.name.starts_with("1WALL"))
        .any(|m| triangles(m).any(|t| samples(&t).any(|p| roads.blocks(p))))
}

fn run(meshes: &mut Vec<MeshData>, buildings: &[Vec<[f64; 2]>]) {
    let (_, lips) = clear(meshes.iter_mut(), buildings);
    meshes.extend(lips);
}

#[test]
fn no_collision_face_crosses_the_road_of_a_bridge() {
    // The road runs along x over the bridge; the end of the slab and the abutment face lie across
    // it, a few centimetres proud of the asphalt. A parapet stands at its side.
    let mut head = wall("1WALL_bridge_deck_edge_1", 0.0, [-3.0, 3.0], [9.1, 10.12]);
    let mut face = wall("1WALL_core_abutment_0_0", 4.0, [-3.0, 3.0], [6.0, 10.04]);
    head.name = "1WALL_bridge_deck_edge_1".into();
    face.name = "1WALL_core_abutment_0_0".into();
    let mut parapet = mesh("1WALL_bridge_parapet_l_edge_1");
    quad(&mut parapet, [[-9.0, 9.0, 3.1], [9.0, 9.0, 3.1], [9.0, 11.0, 3.1], [-9.0, 11.0, 3.1]]);
    let kept = parapet.clone();
    let mut meshes = vec![road("1ROAD_core_deck_0_0", 10.0, true), head, face, parapet];
    assert!(crosses(&meshes));
    run(&mut meshes, &[]);
    assert!(!crosses(&meshes));
    for m in &meshes[1..3] {
        let top = m.vertices.iter().map(|v| v.pos[1]).fold(0.0, f32::max);
        assert!((top - 9.9).abs() < 1e-4, "{} ends at {top}", m.name);
    }
    assert_eq!(meshes[3], kept, "the parapet beside the road stays");
    let lip = meshes.iter().find(|m| m.name.starts_with("abutment_lip_")).expect("visual lip");
    assert!(lip.vertices.iter().all(|v| v.pos[1] <= 9.9901 && v.pos[1] >= 9.8999));
}

#[test]
fn a_parapet_is_cut_where_another_road_passes_at_its_level() {
    let mut meshes = vec![
        road("1ROAD_core_a", 10.0, true),
        wall("1WALL_bridge_parapet_rail_edge_2", 0.5, [-12.0, 12.0], [9.8, 11.0]),
    ];
    run(&mut meshes, &[]);
    assert!(!crosses(&meshes));
    // What lies under the asphalt is in nobody's way and may stay.
    let z: Vec<f32> =
        meshes[1].vertices.iter().filter(|v| v.pos[1] > 9.96).map(|v| v.pos[2]).collect();
    // The road covers z -3..3: both sides remain, with their ends close to its edges.
    assert!(z.iter().all(|&z| z.abs() > 2.6), "{z:?}");
    assert!(z.iter().any(|&z| (-3.0..-2.6).contains(&z)) && z.iter().any(|&z| (2.6..3.0).contains(&z)));
    assert!(z.contains(&-12.0) && z.contains(&12.0));
}

#[test]
fn a_wall_high_above_or_under_a_road_is_left_alone() {
    let over = wall("1WALL_parapet_l_1", 0.0, [-8.0, 8.0], [14.0, 15.0]);
    let under = wall("1WALL_retaining_l_1", 0.0, [-8.0, 8.0], [6.0, 9.9]);
    let mut meshes = vec![road("1ROAD_core_a", 10.0, true), over.clone(), under.clone()];
    run(&mut meshes, &[]);
    assert_eq!(&meshes[1..], &[over, under]);
}

#[test]
fn a_rail_stops_before_a_house_and_its_cut_ends_go_down() {
    let house = vec![vec![[-1.0, -4.0], [3.0, -4.0], [3.0, 4.0], [-1.0, 4.0]]];
    let mut meshes = vec![
        wall("guardrail_l_edge_3", 0.0, [-40.0, 40.0], [10.5, 10.8]),
        wall("1WALL_guardrail_l_edge_3", 0.0, [-40.0, 40.0], [9.0, 10.8]),
    ];
    run(&mut meshes, &house);
    for m in &meshes {
        assert!(m.vertices.iter().all(|v| v.pos[2].abs() >= 4.3), "{}", m.name);
    }
    let top_at = |z: f32| {
        let beam = meshes[0].vertices.iter().filter(|v| (v.pos[2] - z).abs() < 0.01);
        beam.map(|v| v.pos[1]).fold(f32::MIN, f32::max)
    };
    assert!((top_at(40.0) - 10.8).abs() < 1e-4);
    let end = meshes[0].vertices.iter().map(|v| v.pos[2]).filter(|&z| z > 0.0).fold(99.0, f32::min);
    assert!(top_at(end) < 10.4, "the end at {end} stands {}", top_at(end));
}

#[test]
fn a_stub_of_rail_left_by_a_cut_is_dropped() {
    // A road crosses the run near its start: the eight metres before it are not a barrier.
    let mut meshes = vec![
        road("1ROAD_core_a", 10.0, true),
        wall("guardrail_r_edge_4", 0.0, [-12.0, 40.0], [10.5, 10.8]),
        wall("1WALL_guardrail_r_edge_4", 0.0, [-12.0, 40.0], [9.0, 10.8]),
    ];
    run(&mut meshes, &[]);
    for m in &meshes[1..] {
        assert!(!m.vertices.is_empty());
        assert!(m.vertices.iter().all(|v| v.pos[2] > 3.0), "{}", m.name);
    }
}
