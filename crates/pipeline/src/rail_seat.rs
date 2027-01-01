// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! A guard rail stands on the shoulder, never past the edge of its bank.
//!
//! The beam is laid at a fixed distance from the carriageway, from the profile of the road. The
//! ground that is finally drawn may end nearer than that (another arm of a hairpin below, a wall
//! between the two), and the posts then hang in the air. The run is drawn in towards the road
//! wherever that happens, beam, posts and collision block together.

use std::collections::BTreeMap;

use terracorsa_road_solver::{GeneratedScene, MeshData};

/// Vertices of the box of one post.
const POST_VERTS: usize = 20;
/// Ground this far under the foot of a post is not ground it stands on (m).
const HANGS_M: f64 = 0.6;
/// Ground within this of the foot holds it (m).
const HELD_M: f64 = 0.45;
/// How far inside the edge of the bank the post is left (m).
const INSIDE_M: f64 = 0.35;
/// Step and longest search of the edge of the bank (m).
const STEP_M: f64 = 0.1;
const SEARCH_M: f64 = 2.2;
/// Directions the edge of the bank is looked for in.
const DIRECTIONS: u32 = 16;
/// How far from a post the beam takes its shift (m).
const REACH_M: f64 = 4.5;

/// Height of the drawn ground at a point.
pub type Ground<'a> = dyn Fn(f64, f64) -> Option<f64> + 'a;

/// How far a post with its foot at `(x, y, z)` has to be drawn in, as a plan vector: towards the
/// nearest ground at the height of its foot, and a little further in. Only the shoulder of its own
/// road is that high; another arm of a hairpin below is not.
fn shift_of(ground: &Ground<'_>, x: f64, y: f64, z: f64) -> [f64; 2] {
    let held = |x: f64, z: f64, slack: f64| ground(x, z).is_some_and(|g| (y - g).abs() <= slack);
    if ground(x, z).is_some_and(|g| y - g <= HANGS_M) {
        return [0.0, 0.0];
    }
    let mut far = STEP_M;
    while far <= SEARCH_M + 1e-9 {
        for k in 0..DIRECTIONS {
            let angle = f64::from(k) * std::f64::consts::TAU / f64::from(DIRECTIONS);
            let (dz, dx) = angle.sin_cos();
            if held(x + dx * far, z + dz * far, HELD_M) {
                return [dx * (far + INSIDE_M), dz * (far + INSIDE_M)];
            }
        }
        far += STEP_M;
    }
    [0.0, 0.0]
}

fn is_rail(name: &str) -> bool {
    ["guardrail_l_", "guardrail_r_", "1WALL_guardrail_"].iter().any(|p| name.starts_with(p))
}

/// Draws in every guard rail of `meshes` that hangs past its bank. Returns the posts moved.
pub fn pull_in<'a>(meshes: impl Iterator<Item = &'a mut MeshData>, ground: &Ground<'_>) -> usize {
    let mut posts = Vec::new();
    let mut rails = Vec::new();
    for mesh in meshes {
        if mesh.name.starts_with("guardrail_posts_") {
            posts.push(mesh);
        } else if is_rail(&mesh.name) {
            rails.push(mesh);
        }
    }
    let mut found: Vec<([f64; 2], [f64; 2])> = Vec::new();
    let mut moved = 0;
    for mesh in posts {
        for post in mesh.vertices.as_chunks_mut::<POST_VERTS>().0 {
            let mut centre = [0.0f64; 2];
            let mut foot = f32::INFINITY;
            for v in post.iter() {
                centre[0] += f64::from(v.pos[0]) / POST_VERTS as f64;
                centre[1] += f64::from(v.pos[2]) / POST_VERTS as f64;
                foot = foot.min(v.pos[1]);
            }
            let shift = shift_of(ground, centre[0], f64::from(foot), centre[1]);
            if shift != [0.0, 0.0] {
                moved += 1;
                for v in post.iter_mut() {
                    v.pos[0] += shift[0] as f32;
                    v.pos[2] += shift[1] as f32;
                }
            }
            found.push((centre, shift));
        }
    }
    if moved == 0 {
        return 0;
    }
    let cell = |v: f64| (v / REACH_M).floor() as i64;
    let mut grid: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (i, (p, _)) in found.iter().enumerate() {
        grid.entry((cell(p[0]), cell(p[1]))).or_default().push(i);
    }
    for mesh in rails {
        for v in &mut mesh.vertices {
            let p = [f64::from(v.pos[0]), f64::from(v.pos[2])];
            // The two nearest posts, weighed by closeness: the beam bends from one to the next.
            let mut near = [(f64::MAX, 0usize); 2];
            let (cx, cz) = (cell(p[0]), cell(p[1]));
            let around = (-1..=1).flat_map(|i| (-1..=1).map(move |k| (cx + i, cz + k)));
            for &i in around.filter_map(|key| grid.get(&key)).flatten() {
                let q = found[i].0;
                let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                if d < near[0].0 {
                    near = [(d, i), near[0]];
                } else if d < near[1].0 {
                    near[1] = (d, i);
                }
            }
            let (mut sum, mut total) = ([0.0, 0.0], 0.0);
            for (d, i) in near {
                if d <= REACH_M {
                    let w = 1.0 / d.max(0.05);
                    sum[0] += found[i].1[0] * w;
                    sum[1] += found[i].1[1] * w;
                    total += w;
                }
            }
            if total > 0.0 {
                v.pos[0] += (sum[0] / total) as f32;
                v.pos[2] += (sum[1] / total) as f32;
            }
        }
    }
    moved
}

/// [`pull_in`] over every mesh of a scene.
pub fn pull_in_scene(scene: &mut GeneratedScene, ground: &Ground<'_>) -> usize {
    pull_in(scene.chunks.iter_mut().flat_map(|c| c.meshes.iter_mut()), ground)
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_road_solver::{MeshMaterial, SurfaceKind, Vertex};

    fn mesh(name: &str, points: &[[f32; 3]]) -> MeshData {
        let mut mesh = MeshData::new(name, "galvanised", SurfaceKind::Wall, MeshMaterial::Galvanised, false);
        mesh.vertices =
            points.iter().map(|&pos| Vertex { pos, normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] }).collect();
        mesh
    }

    /// Shoulder up to z = 3.6, post line at z = 4, another road five metres below.
    #[test]
    fn a_post_past_the_edge_of_its_bank_comes_in_with_its_beam() {
        let ground = |_: f64, z: f64| Some(if z <= 3.6 { 100.0 } else { 95.0 });
        let mut posts = mesh("guardrail_posts_main", &[[0.0, 99.9, 4.0]; POST_VERTS]);
        let mut beam = mesh("guardrail_l_main", &[[0.0, 100.6, 4.0]]);
        let moved = pull_in([&mut posts, &mut beam].into_iter(), &ground);
        assert_eq!(moved, 1);
        let z = posts.vertices[0].pos[2];
        assert!((3.0..=3.3).contains(&z), "post at {z}");
        assert!((beam.vertices[0].pos[2] - z).abs() < 1e-4, "the beam goes with its post");
    }

    #[test]
    fn a_post_on_its_ground_stays() {
        let mut posts = mesh("guardrail_posts_main", &[[0.0, 99.9, 4.0]; POST_VERTS]);
        assert_eq!(pull_in([&mut posts].into_iter(), &|_, _| Some(100.0)), 0);
    }
}
