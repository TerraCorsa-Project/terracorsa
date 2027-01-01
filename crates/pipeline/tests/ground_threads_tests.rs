// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The ground check samples its edges in parallel: the report it gives has to be the same, bit for
//! bit, with one thread and with several.
//!
//! The scene is synthetic: an uneven terrain of one-metre quads and a few dozen pavements laid
//! over it at heights that leave humps, holes and clean verges along their borders.

use terracorsa_pipeline::ground::{GroundChecker, GroundReport};

/// Terrain height at `(x, z)`: two crossed waves, enough to put the ground above some borders and
/// below others.
fn terrain_y(x: f32, z: f32) -> f32 {
    (x * 0.21).sin() * 0.9 + (z * 0.17).cos() * 0.7
}

fn terrain() -> (String, Vec<[f32; 3]>, Vec<u32>) {
    let side = 80u32;
    let mut positions = Vec::new();
    for j in 0..=side {
        for i in 0..=side {
            let (x, z) = (i as f32, j as f32);
            positions.push([x, terrain_y(x, z), z]);
        }
    }
    let mut indices = Vec::new();
    for j in 0..side {
        for i in 0..side {
            let a = j * (side + 1) + i;
            let b = a + 1;
            let c = a + side + 1;
            let d = c + 1;
            indices.extend_from_slice(&[a, c, d, a, d, b]);
        }
    }
    ("1GRASS_tile_0_0".to_string(), positions, indices)
}

/// A pavement `width` wide running along `+z` from `z0` to `z1` at `x`, at a height that follows
/// the terrain plus `lift`.
fn pavement(index: usize, x: f32, z0: f32, z1: f32, width: f32, lift: f32) -> (String, Vec<[f32; 3]>, Vec<u32>) {
    let mut positions = Vec::new();
    let steps = ((z1 - z0) / 2.0).ceil() as u32;
    for k in 0..=steps {
        let z = z0 + (z1 - z0) * k as f32 / steps as f32;
        let y = terrain_y(x, z) + lift;
        positions.push([x, y, z]);
        positions.push([x + width, y, z]);
    }
    let mut indices = Vec::new();
    for k in 0..steps {
        let a = 2 * k;
        indices.extend_from_slice(&[a, a + 1, a + 3, a, a + 3, a + 2]);
    }
    (format!("1PAVEMENT_core_sidewalk_{index}_0"), positions, indices)
}

fn scene() -> Vec<(String, Vec<[f32; 3]>, Vec<u32>)> {
    let mut meshes = vec![terrain()];
    for index in 0..36 {
        let x = 3.0 + (index % 12) as f32 * 6.3;
        let z0 = 2.0 + (index / 12) as f32 * 25.0;
        let lift = [-0.4, 0.05, 0.3, -0.15][index % 4];
        meshes.push(pavement(index, x, z0, z0 + 21.0, 1.6, lift));
    }
    meshes
}

fn check_with_threads(threads: usize) -> GroundReport {
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .expect("thread pool");
    pool.install(|| {
        let mut checker = GroundChecker::default();
        for (name, positions, indices) in scene() {
            checker.add_mesh(&name, &positions, &indices);
        }
        checker.finish()
    })
}

#[test]
fn the_ground_report_does_not_depend_on_the_thread_count() {
    let one = check_with_threads(1);
    assert!(one.edges > 100, "the scene has edges to sample: {}", one.edges);
    assert!(one.hump_samples > 0 && one.drop_samples > 0, "humps and holes to add up");
    let one = serde_json::to_string(&one).unwrap();
    for threads in [2, 4, 7] {
        let many = serde_json::to_string(&check_with_threads(threads)).unwrap();
        assert_eq!(one, many, "{threads} threads");
    }
}
