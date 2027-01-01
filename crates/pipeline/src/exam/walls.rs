// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Stone walls beside the road: tall ones that hold nothing back, short pieces on their own and
//! pieces with air under them.

use std::collections::BTreeMap;

use super::floating::{clusters, pieces, Aabb};
use super::scene::{Class, Scene};
use super::{fault_at, runs, Fault, Hit, Kind, Severity};

/// Height over the ground of both sides from which a wall is only a slab in the way of the view.
const TALL_M: f32 = 2.5;
/// Shorter than this in plan, a wall is a stray piece.
const PIECE_M: f32 = 3.0;
/// A step face lower than this is part of the ground, however short.
const SKIRT_M: f32 = 1.0;

fn ground(class: Class) -> bool {
    matches!(class, Class::Road | Class::Ground | Class::Skin)
}

/// Walls standing clear of the ground on both their sides.
fn tall(scene: &Scene) -> Vec<Fault> {
    // For each metre and side, the highest point of a wall face and the normal of that face.
    let mut crest: BTreeMap<(bool, usize), (f32, [f32; 3], [f32; 2], f32)> = BTreeMap::new();
    for tri in &scene.tris {
        if scene.meshes[tri.mesh as usize].class != Class::Masonry {
            continue;
        }
        let (n, area) = tri.normal_area();
        let flat = n[0].hypot(n[2]);
        if area <= 0.0 || flat < 0.95 {
            continue;
        }
        let c = tri.centre();
        let Some((station, offset)) = scene.nearest(c[0], c[2]) else {
            continue;
        };
        if offset.abs() > 9.0 {
            continue;
        }
        let top = tri.p.iter().map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max);
        let slot = crest
            .entry((offset < 0.0, station))
            .or_insert((f32::NEG_INFINITY, c, [0.0, 0.0], offset));
        if top > slot.0 {
            *slot = (top, c, [n[0] / flat, n[2] / flat], offset);
        }
    }
    let hits: Vec<Hit> = crest
        .into_iter()
        .filter_map(|((left, station), (top, c, n, offset))| {
            let side = |sign: f32| {
                scene
                    .top(c[0] + n[0] * 0.9 * sign, c[2] + n[1] * 0.9 * sign, top + 0.3, ground)
                    .map(|t| t.0)
            };
            let higher = side(1.0)?.max(side(-1.0)?);
            (top - higher > TALL_M).then(|| Hit {
                key: if left { "l".into() } else { "r".into() },
                station,
                offset,
                point: [c[0], higher + 1.2, c[2]],
                size: top - higher,
            })
        })
        .collect();
    runs(hits, 4)
        .into_iter()
        .filter(|run| run.count >= 3)
        .map(|run| {
            let text = format!(
                "Muro de {:.1} m que no sujeta nada, {} m de largo.",
                run.worst.size,
                run.last - run.first + 1
            );
            let near = 1.0 / (1.0 + run.worst.offset.abs() / 6.0);
            let weight = run.worst.size * (run.count as f32).sqrt() * near;
            run.fault(Kind::Wall, Severity::Grave, text, weight)
        })
        .collect()
}

/// Pieces of wall too short to be a wall, and pieces with air under them.
fn stray(scene: &Scene) -> Vec<Fault> {
    let list: Vec<u32> = (0..scene.tris.len() as u32)
        .filter(|&i| scene.class_of(i) == Class::Masonry)
        .collect();
    let parts = pieces(&scene.tris, &list);
    let boxes: Vec<Aabb> = parts
        .iter()
        .map(|p| Aabb::of(p.iter().flat_map(|&i| scene.tris[i as usize].p.iter())))
        .collect();
    let mut short = Vec::new();
    let mut air = Vec::new();
    for group in clusters(&boxes, 0.35) {
        let mut b = boxes[group[0] as usize];
        for &g in &group {
            for i in 0..3 {
                b.min[i] = b.min[i].min(boxes[g as usize].min[i]);
                b.max[i] = b.max[i].max(boxes[g as usize].max[i]);
            }
        }
        let c = b.centre();
        let Some((station, offset)) = scene.nearest(c[0], c[2]) else {
            continue;
        };
        if offset.abs() > 9.0 || b.max[1] - b.min[1] < 0.3 {
            continue;
        }
        let hit = |size: f32| Hit {
            key: if offset < 0.0 { "l".into() } else { "r".into() },
            station,
            offset,
            point: c,
            size,
        };
        // Clear of the ground under every low corner.
        let mut least = f32::INFINITY;
        for &g in &group {
            for &i in &parts[g as usize] {
                for p in scene.tris[i as usize].p {
                    if p[1] > b.min[1] + 0.1 {
                        continue;
                    }
                    let under = scene.top(p[0], p[2], p[1] + 0.3, |k| {
                        ground(k) || k == Class::Building
                    });
                    if let Some((y, _)) = under {
                        least = least.min(p[1] - y);
                    }
                }
            }
        }
        if least.is_finite() && least > 0.4 {
            air.push(hit(least));
            continue;
        }
        let extent = (b.max[0] - b.min[0]).hypot(b.max[2] - b.min[2]);
        if extent >= PIECE_M {
            continue;
        }
        let mut near = Vec::new();
        scene.box_tris(
            [b.min[0] - 0.6, b.min[2] - 0.6],
            [b.max[0] + 0.6, b.max[2] + 0.6],
            &mut near,
        );
        let joined = near.iter().any(|&i| {
            scene.class_of(i) == Class::Building
                && Aabb::of(scene.tris[i as usize].p.iter()).touches(&b, 0.6)
        });
        // The low skirt under a change of level is not a wall that lost its ends.
        let skirt = b.max[1] - b.min[1] < SKIRT_M
            && group.iter().all(|&g| {
                parts[g as usize]
                    .iter()
                    .all(|&i| scene.mesh_of(&scene.tris[i as usize]).name.contains("step"))
            });
        if !joined && !skirt {
            short.push(hit(b.max[1] - b.min[1]));
        }
    }
    let mut out = Vec::new();
    for run in runs(short, 12) {
        let text = if run.count == 1 {
            "Un trozo de muro suelto de menos de 3 m.".to_string()
        } else {
            format!("Muro roto: {} trozos sueltos en {} m.", run.count, run.last - run.first + 1)
        };
        let severity = if run.count >= 3 { Severity::Grave } else { Severity::Aviso };
        let near = 1.0 / (1.0 + run.worst.offset.abs() / 6.0);
        let weight = run.count as f32 * run.worst.size * near;
        out.push(run.fault(Kind::Wall, severity, text, weight));
    }
    for run in runs(air, 8) {
        let text = format!(
            "Trozo de muro en el aire, {:.1} m sobre el suelo.",
            run.worst.size
        );
        let weight = run.worst.size * 3.0 * run.count as f32;
        out.extend(fault_at(scene, Kind::Wall, Severity::Grave, run.worst.point, text, weight));
    }
    out
}

/// The wall faults of the stage.
pub fn walls(scene: &Scene) -> Vec<Fault> {
    let mut out = tall(scene);
    out.extend(stray(scene));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    #[test]
    fn a_low_skirt_under_a_change_of_level_is_not_a_stray_piece() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1WALL_core_step_0_0", &[upright([40.0, 4.0], [41.5, 4.0], 0.0, 0.6)]);
        assert!(walls(&scene).is_empty(), "{:?}", walls(&scene));
        add(&mut scene, "1WALL_tapia_1", &[upright([70.0, 4.0], [71.5, 4.0], 0.0, 0.6)]);
        assert_eq!(walls(&scene).len(), 1);
    }

    #[test]
    fn a_low_long_wall_and_a_retaining_wall_are_fine() {
        let mut scene = empty_scene();
        add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 102.0, -3.0, 3.0, 0.0));
        add(&mut scene, "1GRASS_l", &tiled(-2.0, 102.0, -14.0, -3.0, 0.0));
        add(&mut scene, "1GRASS_up", &tiled(-2.0, 102.0, 3.0, 14.0, 4.0));
        add(&mut scene, "1WALL_tapia_0", &[upright([0.0, 3.0], [100.0, 3.0], 0.0, 4.5)]);
        add(&mut scene, "1WALL_tapia_1", &[upright([0.0, -4.0], [100.0, -4.0], 0.0, 1.0)]);
        assert!(walls(&scene).is_empty(), "{:?}", walls(&scene));
    }

    #[test]
    fn a_tall_free_wall_and_a_stray_piece_are_found() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        let free: Vec<_> = (0..10)
            .map(|k| {
                let x = 10.0 + 2.0 * k as f32;
                upright([x, 5.0], [x + 2.0, 5.0], 0.0, 4.0)
            })
            .collect();
        add(&mut scene, "1WALL_tapia_0", &free);
        add(&mut scene, "1WALL_core_step_1", &[upright([70.0, -5.0], [71.0, -5.0], 0.0, 1.0)]);
        let faults = walls(&scene);
        assert!(faults.iter().any(|f| f.text.contains("no sujeta")), "{faults:?}");
        assert!(faults.iter().any(|f| f.text.contains("suelto")), "{faults:?}");
    }
}
