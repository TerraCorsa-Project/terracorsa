// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Trees that come out far darker than the ones around them.

use std::collections::BTreeMap;

use super::scene::{Class, Scene};
use super::{runs, Fault, Hit, Kind, Severity};

/// Side of the square of ground whose foliage counts as one tree.
const CROWN_M: f32 = 3.0;
/// Trees further than this from the line are not judged.
const REACH_M: f32 = 15.0;
/// Trees this close are the neighbours of one.
const NEIGHBOUR_M: f32 = 25.0;
const NEIGHBOURS: usize = 6;
/// Share of the brightness of its neighbours under which a tree reads as a black shape.
const DARK: f32 = 0.55;
/// Foliage a square needs before it is judged.
const LEAF_M2: f32 = 4.0;

#[derive(Clone, Copy)]
struct Crown {
    area: f32,
    light: f32,
    point: [f32; 3],
}

/// Brightness and place of the foliage of each square near the line.
fn crowns(scene: &Scene) -> Vec<Crown> {
    let mut squares: BTreeMap<(i32, i32), (f32, f32, [f32; 3])> = BTreeMap::new();
    for tri in &scene.tris {
        let mesh = &scene.meshes[tri.mesh as usize];
        let (Some(texture), Class::Tree) = (mesh.texture, mesh.class) else {
            continue;
        };
        let texture = &scene.textures[texture];
        let (mut sum, mut seen) = (0.0_f32, 0_u32);
        for i in 0..6 {
            for j in 0..6 - i {
                let w = [(i as f32 + 0.33) / 6.0, (j as f32 + 0.33) / 6.0];
                let w = [w[0], w[1], 1.0 - w[0] - w[1]];
                let uv: [f32; 2] = std::array::from_fn(|k| {
                    w[0] * tri.uv[0][k] + w[1] * tri.uv[1][k] + w[2] * tri.uv[2][k]
                });
                if let Some(lum) = texture.opaque_at(uv[0], uv[1]) {
                    sum += f32::from(lum);
                    seen += 1;
                }
            }
        }
        let area = tri.normal_area().1 * seen as f32 / 21.0;
        if seen == 0 || area <= 0.0 {
            continue;
        }
        let c = tri.centre();
        let key = ((c[0] / CROWN_M).floor() as i32, (c[2] / CROWN_M).floor() as i32);
        let square = squares.entry(key).or_insert((0.0, 0.0, [0.0; 3]));
        square.0 += area;
        square.1 += area * mesh.light * sum / seen as f32;
        for k in 0..3 {
            square.2[k] += area * c[k];
        }
    }
    squares
        .into_values()
        .filter(|(area, _, _)| *area >= LEAF_M2)
        .map(|(area, light, at)| Crown {
            area,
            light: light / area,
            point: at.map(|c| c / area),
        })
        .collect()
}

/// Trees much darker than the median of their neighbours.
pub fn dark_trees(scene: &Scene) -> Vec<Fault> {
    let crowns = crowns(scene);
    let mut hits = Vec::new();
    for (i, crown) in crowns.iter().enumerate() {
        let p = crown.point;
        let Some((station, offset)) = scene.nearest(p[0], p[2]) else {
            continue;
        };
        if offset.abs() > REACH_M {
            continue;
        }
        let mut around: Vec<f32> = crowns
            .iter()
            .enumerate()
            .filter(|(j, c)| {
                *j != i && (c.point[0] - p[0]).hypot(c.point[2] - p[2]) < NEIGHBOUR_M
            })
            .map(|(_, c)| c.light)
            .collect();
        if around.len() < NEIGHBOURS {
            continue;
        }
        around.sort_by(f32::total_cmp);
        let ratio = crown.light / around[around.len() / 2].max(1.0);
        if ratio < DARK {
            hits.push(Hit {
                key: if offset < 0.0 { "l".into() } else { "r".into() },
                station,
                offset,
                point: p,
                size: (1.0 - ratio) * crown.area.min(20.0),
            });
        }
    }
    runs(hits, 15)
        .into_iter()
        .map(|run| {
            let what = if run.count == 1 {
                "Un árbol".to_string()
            } else {
                format!("{} árboles", run.count)
            };
            let text = format!("{what} mucho más oscuro que los de alrededor.");
            let near = 1.0 / (1.0 + run.worst.offset.abs() / 6.0);
            let weight = run.worst.size * run.count as f32 * near / 10.0;
            run.fault(Kind::Foliage, Severity::Aviso, text, weight)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::scene::Texture;
    use crate::exam::testing::*;

    fn grove(dark_one: bool) -> Vec<Fault> {
        let mut scene = empty_scene();
        good_road(&mut scene);
        // Left half bright, right half dark.
        scene.textures.push(Texture {
            size: (2, 1),
            thumb: (2, 1),
            lum: vec![120, 30],
            solid: Vec::new(),
        });
        for k in 0..12 {
            let x = 5.0 + k as f32 * 4.0;
            let u = if dark_one && k == 6 { 0.75 } else { 0.25 };
            add_uv(
                &mut scene,
                &format!("TREE_0_{k}_lod0"),
                &[upright([x, 7.0], [x + 2.0, 7.0], 0.0, 5.0)],
                [[u, 0.5]; 4],
                Some(0),
            );
        }
        dark_trees(&scene)
    }

    #[test]
    fn one_black_tree_in_a_green_row_is_found() {
        assert!(grove(false).is_empty());
        let faults = grove(true);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert!((faults[0].s - 30.0).abs() < 4.0);
    }
}
