// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

use std::collections::BTreeSet;

use super::*;
use crate::kn5::Transform4x4;

/// A flat square of `n` by `n` one metre cells, from `x0`.
fn grid(name: &str, x0: f32, n: usize) -> Kn5Mesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for z in 0..=n {
        for x in 0..=n {
            let position = [x0 + x as f32, 2.0, z as f32];
            vertices.push(Kn5Vertex::new(position, [0.0, 1.0, 0.0], [x as f32 / 4.0, z as f32 / 4.0]));
        }
    }
    let at = |x: usize, z: usize| (z * (n + 1) + x) as u32;
    for z in 0..n {
        for x in 0..n {
            indices.extend([at(x, z), at(x, z + 1), at(x + 1, z + 1)]);
            indices.extend([at(x, z), at(x + 1, z + 1), at(x + 1, z)]);
        }
    }
    Kn5Mesh::visual(name, vertices, indices, 0)
}

fn scene(meshes: Vec<Kn5Mesh>) -> Kn5Scene {
    Kn5Scene {
        textures: Vec::new(),
        materials: Vec::new(),
        root: Kn5Node::Dummy {
            name: "Root".into(),
            active: true,
            transform: Transform4x4::identity(),
            children: meshes.into_iter().map(Kn5Node::Mesh).collect(),
        },
    }
}

fn meshes(scene: &Kn5Scene) -> Vec<Kn5Mesh> {
    let mut out = Vec::new();
    visit_meshes(&scene.root, &mut |mesh| out.push(mesh.clone()));
    out
}

/// Vertices of the rim of a grid.
fn rim(mesh: &Kn5Mesh, x0: f32, n: f32) -> BTreeSet<[u32; 3]> {
    mesh.vertices
        .iter()
        .map(|v| v.position)
        .filter(|p| p[0] == x0 || p[0] == x0 + n || p[2] == 0.0 || p[2] == n)
        .map(|p| p.map(f32::to_bits))
        .collect()
}

#[test]
fn far_ground_is_drawn_lighter_and_driven_on_whole() {
    let field = DriveField::from_points(&[[0.0, 0.0]]);
    let ground = grid("1GRASS_tile_1_0", 300.0, 24);
    let mut built = scene(vec![ground.clone()]);
    let before = collision_triangles(&built);
    lighten_scene(&mut built, &field);
    let after = meshes(&built);
    assert_eq!(after.len(), 2);
    let physics = &after[0];
    assert_eq!(physics.name, "1GRASS_tile_1_0");
    assert!(!physics.is_renderable);
    assert_eq!(physics.indices.len(), ground.indices.len());
    assert_eq!(collision_triangles(&built), before);
    let seen = &after[1];
    assert_eq!(seen.name, "GRASS_tile_1_0");
    assert!(seen.is_renderable);
    assert!(seen.indices.len() < ground.indices.len() / 2, "{}", seen.indices.len() / 3);
    // The rim meets the neighbours exactly.
    assert_eq!(rim(seen, 300.0, 24.0), rim(&ground, 300.0, 24.0));
}

#[test]
fn ground_next_to_the_way_is_not_moved() {
    let field = DriveField::from_points(&[[0.0, 0.0]]);
    let mut built = scene(vec![grid("1GRASS_tile_0_0", 0.0, 8)]);
    lighten_scene(&mut built, &field);
    assert_eq!(meshes(&built)[1].indices.len(), 8 * 8 * 6);
}

#[test]
fn a_bump_taller_than_the_tolerance_survives() {
    let mut bumpy = grid("ROCK_skin_0_0", 300.0, 12);
    let peak = 6 * 13 + 6;
    bumpy.vertices[peak].position[1] = 6.0;
    let (vertices, indices) = simplify(&bumpy.vertices, &bumpy.indices, &|_| 0.1);
    assert!(indices.len() < bumpy.indices.len());
    assert!(vertices.iter().any(|v| v.position[1] == 6.0));
}

/// A profile only decides which file a mesh lands in, so it may not decide what comes out.
#[test]
fn a_mesh_is_lightened_the_same_alone_or_beside_others() {
    let field = DriveField::from_points(&[[0.0, 0.0]]);
    let ground = [grid("1GRASS_tile_1_0", 300.0, 12), grid("1GRASS_tile_1_0_bank", 312.0, 12)];
    let mut wall = Kn5Mesh::visual("1WALL_tapia_1", Vec::new(), Vec::new(), 0);
    for x in 0..6 {
        piece(x as f32, 1.0, &mut wall);
    }
    let all = [ground[0].clone(), ground[1].clone(), wall];
    let lightened = |list: Vec<Kn5Mesh>| {
        let mut built = scene(list);
        lighten_scene(&mut built, &field);
        meshes(&built)
            .into_iter()
            .map(|m| (m.name, (m.vertices.len(), m.indices.len(), m.is_renderable)))
            .collect::<BTreeMap<_, _>>()
    };
    let together = lightened(all.to_vec());
    let apart: BTreeMap<_, _> = all.iter().flat_map(|m| lightened(vec![m.clone()])).collect();
    assert_eq!(together, apart);
    assert!(together.contains_key("WALL_tapia_1") && together.contains_key("GRASS_tile_1_0"));
}

/// One metre box of a plot wall along X, as the wall is laid: left, right, coping, both ends.
fn piece(x: f32, top: f32, out: &mut Kn5Mesh) {
    let (l, r, foot) = (0.175_f32, -0.175_f32, -0.45_f32);
    let (a, b) = (x, x + 1.0);
    let quads = [
        [[a, foot, l], [b, foot, l], [b, top, l], [a, top, l]],
        [[b, foot, r], [a, foot, r], [a, top, r], [b, top, r]],
        [[a, top, l], [b, top, l], [b, top, r], [a, top, r]],
        [[a, foot, r], [a, foot, l], [a, top, l], [a, top, r]],
        [[b, foot, l], [b, foot, r], [b, top, r], [b, top, l]],
    ];
    for quad in quads {
        let base = out.vertices.len() as u32;
        for p in quad {
            out.vertices.push(Kn5Vertex::new(p, [0.0, 1.0, 0.0], [p[0], p[1]]));
        }
        out.indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
    }
}

#[test]
fn a_straight_wall_is_drawn_as_long_boxes_with_only_the_steps_showing() {
    let mut wall = Kn5Mesh::visual("1WALL_tapia_1", Vec::new(), Vec::new(), 0);
    for x in 0..6 {
        piece(x as f32, if x < 4 { 1.0 } else { 1.2 }, &mut wall);
    }
    let pieces = wall.indices.len();
    let mut turned = wall.clone();
    for quad in turned.vertices.chunks_exact_mut(4) {
        quad.swap(1, 3);
    }
    plot_wall(&mut turned);
    plot_wall(&mut wall);
    assert_eq!(turned.indices.len(), wall.indices.len(), "either winding is the same wall");
    // Two boxes of three faces, the two ends of the wall and the step between the two.
    assert_eq!(wall.indices.len() / 6, 3 + 3 + 3);
    assert!(wall.indices.len() < pieces / 3);
    let step = wall
        .vertices
        .chunks_exact(4)
        .any(|q| q.iter().all(|v| v.position[0] == 4.0) && q.iter().all(|v| v.position[1] >= 1.0));
    assert!(step, "the step between the two heights is closed");
}

/// Nothing that is cut by distance may vanish while its nearest point is inside its range: the
/// window is measured to the centre of the node, so it carries the radius of the node. And the
/// paint of the road stays long enough not to be watched appearing down a straight.
#[test]
fn distance_cuts_are_measured_from_the_nearest_point() {
    let mut house = grid("bldg_3_stone", 0.0, 4);
    house.lod_out = 500.0;
    let line = grid("markings_main", 0.0, 40);
    let mut scene = scene(vec![house, line]);
    lighten_scene(&mut scene, &DriveField::from_points(&[[0.0, 0.0]]));
    for mesh in meshes(&scene) {
        let radius = mesh.bounding_sphere().1;
        let range = if mesh.name.starts_with("bldg_") {
            500.0
        } else {
            MARKINGS_LOD_OUT_M
        };
        assert!((mesh.lod_out - (range + radius)).abs() < 0.01, "{}: {}", mesh.name, mesh.lod_out);
    }
    assert!(MARKINGS_LOD_OUT_M >= 800.0 && WEAR_LOD_OUT_M >= 550.0);
}
