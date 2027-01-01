// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Made-up scenes for the tests of the checks: a straight road along +X, a few metres wide, with
//! ground beside it.

use super::scene::{classify, MeshInfo, Scene};

/// Length of the made-up road.
pub const LENGTH_M: f32 = 100.0;

/// A scene over a straight level line along +X at height 0, with no meshes. To the right of a
/// driver is +Z.
pub fn empty_scene() -> Scene {
    let points: Vec<[f32; 3]> = (0..=LENGTH_M as usize)
        .step_by(2)
        .map(|x| [x as f32, 0.0, 0.0])
        .collect();
    let sides = vec![(3.0, 3.0); points.len()];
    Scene::new(&points, &sides)
}

/// Adds the triangles of `quads` (corners in order around each) as one mesh.
pub fn add(scene: &mut Scene, name: &str, quads: &[[[f32; 3]; 4]]) {
    add_uv(scene, name, quads, [[0.0, 0.0]; 4], None);
}

/// The same with the texture coordinates of the four corners and a texture index.
pub fn add_uv(
    scene: &mut Scene,
    name: &str,
    quads: &[[[f32; 3]; 4]],
    uv: [[f32; 2]; 4],
    texture: Option<usize>,
) {
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    let mut indices = Vec::new();
    for quad in quads {
        let base = positions.len() as u32;
        positions.extend_from_slice(quad);
        uvs.extend_from_slice(&uv);
        indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
    }
    scene.add_mesh(
        MeshInfo {
            name: name.to_string(),
            class: classify(name).expect("a mesh the examination looks at"),
            visible: true,
            texture,
            material: name.to_string(),
            detail: false,
            light: 1.0,
        },
        &positions,
        &uvs,
        &indices,
    );
}

/// A level rectangle at height `y`.
pub fn flat(x0: f32, x1: f32, z0: f32, z1: f32, y: f32) -> [[f32; 3]; 4] {
    [[x0, y, z0], [x1, y, z0], [x1, y, z1], [x0, y, z1]]
}

/// An upright rectangle from `a` to `b` in plan, between two heights.
pub fn upright(a: [f32; 2], b: [f32; 2], y0: f32, y1: f32) -> [[f32; 3]; 4] {
    [
        [a[0], y0, a[1]],
        [b[0], y0, b[1]],
        [b[0], y1, b[1]],
        [a[0], y1, a[1]],
    ]
}

/// Rectangles of 2 m covering `x0..x1`, `z0..z1`, as a real mesh is cut.
pub fn tiled(x0: f32, x1: f32, z0: f32, z1: f32, y: f32) -> Vec<[[f32; 3]; 4]> {
    let mut out = Vec::new();
    let mut x = x0;
    while x < x1 - 1e-3 {
        let mut z = z0;
        while z < z1 - 1e-3 {
            out.push(flat(x, (x + 2.0).min(x1), z, (z + 2.0).min(z1), y));
            z += 2.0;
        }
        x += 2.0;
    }
    out
}

/// The road and the ground of both sides out to 14 m: a stage with nothing wrong.
pub fn good_road(scene: &mut Scene) {
    add(scene, "1ROAD_core_asphalt_0", &tiled(-2.0, LENGTH_M + 2.0, -3.0, 3.0, 0.0));
    add(scene, "1GRASS_tile_left", &tiled(-2.0, LENGTH_M + 2.0, -14.0, -3.0, 0.0));
    add(scene, "1GRASS_tile_right", &tiled(-2.0, LENGTH_M + 2.0, 3.0, 14.0, 0.0));
}
