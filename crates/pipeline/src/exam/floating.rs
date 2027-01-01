// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Things that hang in the air or are sunk out of sight: signs, posts, rocks, tufts and tree
//! crowns, and signs stuck inside a wall.

use super::scene::{Class, Scene, Tri};
use super::{fault_at, runs, Fault, Hit, Kind, Severity};
use crate::grid_hash::GridMap;

/// Air under a tuft, a rock, a sign or a post before it is seen hanging.
const AIR_M: f32 = 0.3;
/// Air under the lowest leaf of a piece of crown that nothing holds.
const CROWN_AIR_M: f32 = 1.0;
/// Trees further out than this lose triangles to the edge of the scene, so they are not judged.
const TREE_REACH_M: f32 = 15.0;

/// An axis-aligned box.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Aabb {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl Aabb {
    pub fn of<'a>(points: impl IntoIterator<Item = &'a [f32; 3]>) -> Self {
        let mut b = Self {
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        };
        for p in points {
            for i in 0..3 {
                b.min[i] = b.min[i].min(p[i]);
                b.max[i] = b.max[i].max(p[i]);
            }
        }
        b
    }

    pub fn touches(&self, other: &Aabb, margin: f32) -> bool {
        (0..3).all(|i| self.min[i] <= other.max[i] + margin && other.min[i] <= self.max[i] + margin)
    }

    pub fn centre(&self) -> [f32; 3] {
        std::array::from_fn(|i| (self.min[i] + self.max[i]) * 0.5)
    }

    fn join(&mut self, other: &Aabb) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(other.min[i]);
            self.max[i] = self.max[i].max(other.max[i]);
        }
    }
}

fn root(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        parent[i as usize] = parent[parent[i as usize] as usize];
        i = parent[i as usize];
    }
    i
}

fn unite(parent: &mut [u32], a: u32, b: u32) {
    let (a, b) = (root(parent, a), root(parent, b));
    let (lo, hi) = (a.min(b), a.max(b));
    parent[hi as usize] = lo;
}

/// Groups triangles that share a corner (to a centimetre or two): one group per piece, each a
/// list of triangle indices in order.
pub(crate) fn pieces(tris: &[Tri], list: &[u32]) -> Vec<Vec<u32>> {
    let mut parent: Vec<u32> = (0..list.len() as u32).collect();
    let mut corners: GridMap<[i32; 3], u32> = GridMap::default();
    for (k, &i) in list.iter().enumerate() {
        for p in tris[i as usize].p {
            let key = p.map(|c| (c * 50.0).round() as i32);
            let first = *corners.entry(key).or_insert(k as u32);
            unite(&mut parent, first, k as u32);
        }
    }
    gather(&mut parent, list)
}

fn gather(parent: &mut [u32], list: &[u32]) -> Vec<Vec<u32>> {
    let mut slot: Vec<usize> = vec![usize::MAX; list.len()];
    let mut out: Vec<Vec<u32>> = Vec::new();
    for k in 0..list.len() {
        let r = root(parent, k as u32) as usize;
        if slot[r] == usize::MAX {
            slot[r] = out.len();
            out.push(Vec::new());
        }
        out[slot[r]].push(list[k]);
    }
    out
}

/// Groups boxes that touch: indices into `boxes`.
pub(crate) fn clusters(boxes: &[Aabb], margin: f32) -> Vec<Vec<u32>> {
    let mut parent: Vec<u32> = (0..boxes.len() as u32).collect();
    let mut grid: GridMap<(i32, i32), Vec<u32>> = GridMap::default();
    for (i, b) in boxes.iter().enumerate() {
        let cell = |v: f32| (v / 4.0).floor() as i32;
        for x in cell(b.min[0] - margin)..=cell(b.max[0] + margin) {
            for z in cell(b.min[2] - margin)..=cell(b.max[2] + margin) {
                let list = grid.entry((x, z)).or_default();
                for &j in list.iter() {
                    if boxes[j as usize].touches(b, margin) {
                        unite(&mut parent, j, i as u32);
                    }
                }
                list.push(i as u32);
            }
        }
    }
    let list: Vec<u32> = (0..boxes.len() as u32).collect();
    gather(&mut parent, &list)
}

fn support(class: Class) -> bool {
    class.is_ground_like() || class == Class::Masonry
}

/// How far above a corner ground still counts as holding it: a tuft on a steep bank has one side
/// buried deep and the other over the slope.
const BURIED_M: f32 = 4.0;

/// The air under the lowest corners of the triangles, and under the middle of them: `None` where
/// there is nothing below at all. Negative when the surface is above one of them.
fn air_under(scene: &Scene, list: &[u32], bottom: f32, slack: f32) -> Option<(f32, [f32; 3])> {
    let corners: Vec<[f32; 3]> = list
        .iter()
        .flat_map(|&i| scene.tris[i as usize].p)
        .filter(|p| p[1] <= bottom + slack)
        .collect();
    let n = corners.len().max(1) as f32;
    let middle: [f32; 3] = std::array::from_fn(|k| corners.iter().map(|p| p[k]).sum::<f32>() / n);
    let mut least: Option<(f32, [f32; 3])> = None;
    for &p in corners.iter().chain((!corners.is_empty()).then_some(&middle)) {
        let below = scene.top(p[0], p[2], p[1] + 0.4, support);
        let buried = scene.top(p[0], p[2], p[1] + BURIED_M, |k| {
            matches!(k, Class::Road | Class::Ground | Class::Skin)
        });
        let Some(y) = [below, buried]
            .into_iter()
            .flatten()
            .map(|(y, _)| y)
            .reduce(f32::max)
        else {
            continue;
        };
        if least.is_none_or(|(a, _)| p[1] - y < a) {
            least = Some((p[1] - y, p));
        }
    }
    least
}

fn box_of(scene: &Scene, list: &[u32]) -> Aabb {
    Aabb::of(list.iter().flat_map(|&i| scene.tris[i as usize].p.iter()))
}

/// The triangles of each mesh of the classes asked for.
fn by_mesh(scene: &Scene, keep: impl Fn(Class) -> bool) -> Vec<Vec<u32>> {
    let mut lists: Vec<Vec<u32>> = vec![Vec::new(); scene.meshes.len()];
    for (i, tri) in scene.tris.iter().enumerate() {
        if keep(scene.meshes[tri.mesh as usize].class) {
            lists[tri.mesh as usize].push(i as u32);
        }
    }
    lists.retain(|l| !l.is_empty());
    lists
}

/// Tufts and boulders with air under them.
fn loose_in_the_air(scene: &Scene) -> Vec<Fault> {
    let mut hits = Vec::new();
    for list in by_mesh(scene, |c| matches!(c, Class::Clutter | Class::Rock)) {
        for piece in pieces(&scene.tris, &list) {
            let b = box_of(scene, &piece);
            let Some((air, _)) = air_under(scene, &piece, b.min[1], 0.05) else {
                continue;
            };
            if air <= AIR_M {
                continue;
            }
            let c = b.centre();
            let Some((station, offset)) = scene.nearest(c[0], c[2]) else {
                continue;
            };
            if offset.abs() > 16.0 {
                continue;
            }
            let rock = scene.class_of(piece[0]) == Class::Rock;
            hits.push(Hit {
                key: format!("{}{}", u8::from(rock), if offset < 0.0 { "l" } else { "r" }),
                station,
                offset,
                point: c,
                size: air,
            });
        }
    }
    runs(hits, 10)
        .into_iter()
        .map(|run| {
            let rock = run.key.starts_with('1');
            let what = match (rock, run.count) {
                (true, 1) => "Una roca".to_string(),
                (true, n) => format!("{n} rocas"),
                (false, 1) => "Una mata".to_string(),
                (false, n) => format!("{n} matas"),
            };
            let text = format!(
                "{what} en el aire, hasta {:.0} cm sobre el suelo.",
                run.worst.size * 100.0
            );
            let severity = if rock { Severity::Grave } else { Severity::Aviso };
            let near = 1.0 / (1.0 + run.worst.offset.abs() / 6.0);
            let weight = run.count as f32 * run.worst.size * near;
            run.fault(Kind::Floating, severity, text, weight)
        })
        .collect()
}

/// Signs, posts, bales and the rest of the furniture: the parts that touch make one object, which
/// has to stand on something or hang from a wall.
fn furniture(scene: &Scene) -> Vec<Fault> {
    let mut parts: Vec<Vec<u32>> = Vec::new();
    for list in by_mesh(scene, |c| c == Class::Furniture) {
        parts.extend(pieces(&scene.tris, &list));
    }
    let boxes: Vec<Aabb> = parts.iter().map(|p| box_of(scene, p)).collect();
    let mut out = Vec::new();
    for group in clusters(&boxes, 0.2) {
        let list: Vec<u32> = group
            .iter()
            .flat_map(|&g| parts[g as usize].iter().copied())
            .collect();
        let mut b = boxes[group[0] as usize];
        for &g in &group {
            b.join(&boxes[g as usize]);
        }
        let c = b.centre();
        let Some((_, offset)) = scene.nearest(c[0], c[2]) else {
            continue;
        };
        if offset.abs() > 14.0 {
            continue;
        }
        let names: Vec<&str> = list
            .iter()
            .map(|&i| scene.mesh_of(&scene.tris[i as usize]).name.as_str())
            .collect();
        let what = if names.iter().any(|n| n.contains("SIGN")) {
            "Una señal"
        } else if names.iter().any(|n| n.to_ascii_lowercase().contains("post")) {
            "Un poste"
        } else {
            "Un objeto"
        };
        let sign = what == "Una señal";
        // A sign or a post sunk until almost nothing shows.
        if sign || what == "Un poste" {
            let top = scene.top(c[0], c[2], b.max[1] + 3.0, |k| matches!(k, Class::Ground));
            if top.is_some_and(|(y, _)| b.max[1] - y < 0.3 && y - b.min[1] > 0.3) {
                let text = format!("{what} hundid{} en el terreno.", if sign { "a" } else { "o" });
                out.extend(fault_at(scene, Kind::Floating, Severity::Aviso, c, text, 1.0));
                continue;
            }
        }
        let Some((air, low)) = air_under(scene, &list, b.min[1], 0.1) else {
            continue;
        };
        if air > AIR_M {
            // Hung from a wall, a house or a fence.
            let mut near = Vec::new();
            scene.box_tris(
                [b.min[0] - 0.2, b.min[2] - 0.2],
                [b.max[0] + 0.2, b.max[2] + 0.2],
                &mut near,
            );
            let held = near.iter().any(|&i| {
                matches!(
                    scene.class_of(i),
                    Class::Masonry | Class::Barrier | Class::Building
                ) && Aabb::of(scene.tris[i as usize].p.iter()).touches(&b, 0.2)
            });
            if !held {
                let text = format!("{what} en el aire, {:.0} cm sobre el suelo.", air * 100.0);
                out.extend(fault_at(scene, Kind::Floating, Severity::Grave, low, text, air * 5.0));
            }
        }
    }
    out
}

/// Sign plates that a wall or a house goes through.
fn signs_in_walls(scene: &Scene) -> Vec<Fault> {
    let mut hits = Vec::new();
    for list in by_mesh(scene, |c| c == Class::Furniture) {
        let name = &scene.mesh_of(&scene.tris[list[0] as usize]).name;
        if !name.contains("SIGN") {
            continue;
        }
        for plate in pieces(&scene.tris, &list) {
            let cut = plate.iter().any(|&i| {
                let p = scene.tris[i as usize].p;
                (0..3).any(|k| {
                    scene.blocked(p[k], p[(k + 1) % 3], |m| {
                        matches!(m.class, Class::Masonry | Class::Building)
                    })
                })
            });
            if cut {
                let c = box_of(scene, &plate).centre();
                if let Some((station, offset)) = scene.nearest(c[0], c[2]) {
                    if offset.abs() < 14.0 {
                        hits.push(Hit {
                            key: String::new(),
                            station,
                            offset,
                            point: c,
                            size: 1.0,
                        });
                    }
                }
            }
        }
    }
    runs(hits, 40)
        .into_iter()
        .map(|run| {
            let text = if run.count == 1 {
                "Señal metida en un muro.".to_string()
            } else {
                format!("{} señales metidas en un muro.", run.count)
            };
            run.fault(Kind::Floating, Severity::Grave, text, 2.0 * run.count as f32)
        })
        .collect()
}

/// Pieces of crown that neither a trunk nor another leaf holds to the ground.
fn crowns(scene: &Scene) -> Vec<Fault> {
    let mut hits = Vec::new();
    for list in by_mesh(scene, |c| c == Class::Tree) {
        let parts = pieces(&scene.tris, &list);
        let boxes: Vec<Aabb> = parts.iter().map(|p| box_of(scene, p)).collect();
        for group in clusters(&boxes, 0.05) {
            let mut b = boxes[group[0] as usize];
            for &g in &group {
                b.join(&boxes[g as usize]);
            }
            let c = b.centre();
            let Some((station, offset)) = scene.nearest(c[0], c[2]) else {
                continue;
            };
            if offset.abs() > TREE_REACH_M {
                continue;
            }
            let all: Vec<u32> = group
                .iter()
                .flat_map(|&g| parts[g as usize].iter().copied())
                .collect();
            let Some((air, _)) = air_under(scene, &all, b.min[1], 0.5) else {
                continue;
            };
            if air > CROWN_AIR_M {
                hits.push(Hit {
                    key: if offset < 0.0 { "l".into() } else { "r".into() },
                    station,
                    offset,
                    point: c,
                    size: air,
                });
            }
        }
    }
    runs(hits, 15)
        .into_iter()
        .map(|run| {
            let what = if run.count == 1 {
                "Un trozo de copa".to_string()
            } else {
                format!("{} trozos de copa", run.count)
            };
            let text = format!(
                "{what} en el aire sin tronco, hasta {:.0} m de alto.",
                run.worst.size
            );
            let weight = (run.count as f32).sqrt();
            run.fault(Kind::Floating, Severity::Aviso, text, weight)
        })
        .collect()
}

/// Everything that floats or is buried.
pub fn floating_objects(scene: &Scene) -> Vec<Fault> {
    let mut out = loose_in_the_air(scene);
    out.extend(furniture(scene));
    out.extend(signs_in_walls(scene));
    out.extend(crowns(scene));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    fn post(x: f32, z: f32, y0: f32, y1: f32) -> [[f32; 3]; 4] {
        upright([x, z], [x + 0.1, z], y0, y1)
    }

    #[test]
    fn a_post_and_a_tuft_on_the_ground_are_fine() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "PROP_SIGNS_0", &[post(20.0, 4.0, 0.0, 2.0)]);
        add(&mut scene, "PROP_SIGNS_1", &[upright([19.8, 4.0], [20.5, 4.0], 2.0, 2.6)]);
        add(&mut scene, "CLUTTER_0_c0", &[post(30.0, 5.0, -0.05, 0.4)]);
        let crown = upright([39.0, 6.0], [41.0, 6.0], 5.0, 7.0);
        add(&mut scene, "TREE_0_c0_lod0", &[post(40.0, 6.0, 0.0, 6.0), crown]);
        assert!(floating_objects(&scene).is_empty());
    }

    #[test]
    fn a_sign_a_tuft_and_a_crown_in_the_air_are_found() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "PROP_SIGNS_0", &[post(20.0, 4.0, 1.0, 2.0)]);
        add(&mut scene, "CLUTTER_0_c0", &[post(30.0, 5.0, 0.6, 1.0)]);
        add(&mut scene, "TREE_0_c0_lod0", &[upright([39.0, 6.0], [41.0, 6.0], 5.0, 7.0)]);
        let faults = floating_objects(&scene);
        assert_eq!(faults.len(), 3, "{faults:?}");
    }

    #[test]
    fn a_sign_through_a_wall_is_found() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1WALL_tapia_0", &[upright([10.0, 4.0], [30.0, 4.0], 0.0, 2.5)]);
        add(&mut scene, "PROP_SIGNS_0", &[upright([20.0, 3.6], [20.0, 4.4], 1.6, 2.2)]);
        let faults = floating_objects(&scene);
        assert!(faults.iter().any(|f| f.text.contains("muro")), "{faults:?}");
    }
}
