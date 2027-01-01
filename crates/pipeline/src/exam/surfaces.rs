// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The ground around the line: places with none, two drivable surfaces on top of each other, and
//! steps no wall explains.

use rayon::prelude::*;

use super::scene::{Class, Scene};
use super::{fault_at, runs, Fault, Hit, Kind, Severity};

/// How far to each side holes are looked for, and the spacing of the samples.
const REACH_M: f32 = 10.0;
const HOLE_STEP_M: f32 = 0.5;
/// Samples at each end of the line that are left alone: the track simply ends there.
const ENDS: usize = 4;
/// A riser at least this tall with no face is a slit under the ground.
const SLIT_M: f32 = 0.6;
/// Two drivable surfaces further apart than this are seen as two.
const DOUBLE_M: f32 = 0.05;
/// A jump of the ground that no slope explains.
const STEP_M: f32 = 0.15;
const PROFILE_STEP_M: f32 = 0.25;

fn covers(class: Class) -> bool {
    class.is_ground_like() || matches!(class, Class::Masonry | Class::Barrier)
}

/// Whether the driver sees `point` from a little before `station`.
pub(super) fn seen(scene: &Scene, station: usize, point: [f32; 3]) -> bool {
    [4usize, 12].iter().any(|back| {
        let eye_at = scene.stations[station.saturating_sub(*back)].p;
        let eye = [eye_at[0], eye_at[1] + 1.2, eye_at[2]];
        // Stop short of the point, so that its own rim does not hide it.
        let to: [f32; 3] = std::array::from_fn(|i| eye[i] + (point[i] - eye[i]) * 0.93);
        !scene.blocked(eye, to, |m| m.visible && covers(m.class))
    })
}

/// The profile across one station: the height of the top surface at each offset.
fn profile(
    scene: &Scene,
    station: usize,
    reach: f32,
    step: f32,
    above: f32,
    keep: fn(Class) -> bool,
) -> Vec<Option<(f32, u32)>> {
    let s = scene.stations[station];
    let n = (reach / step).round() as i32;
    (-n..=n)
        .map(|k| {
            let p = s.beside(k as f32 * step);
            scene.top(p[0], p[2], s.p[1] + above, keep)
        })
        .collect()
}

/// Regions of flagged samples of the `(station, column)` grid that touch each other.
fn regions(columns: usize, flagged: &[(usize, usize)]) -> Vec<Vec<(usize, usize)>> {
    let index: std::collections::BTreeSet<(usize, usize)> = flagged.iter().copied().collect();
    let mut done = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    for &start in &index {
        if !done.insert(start) {
            continue;
        }
        let mut region = vec![start];
        let mut at = 0;
        while at < region.len() {
            let (s, c) = region[at];
            at += 1;
            for ds in -2i64..=2 {
                for dc in -1i64..=1 {
                    let (s2, c2) = (s as i64 + ds, c as i64 + dc);
                    if s2 < 0 || c2 < 0 || c2 >= columns as i64 {
                        continue;
                    }
                    let next = (s2 as usize, c2 as usize);
                    if index.contains(&next) && done.insert(next) {
                        region.push(next);
                    }
                }
            }
        }
        out.push(region);
    }
    out
}

/// No ground at all, or a riser with no face, where the driver can see it.
pub fn holes(scene: &Scene) -> Vec<Fault> {
    let columns = (2.0 * REACH_M / HOLE_STEP_M) as usize + 1;
    let offset = |c: usize| c as f32 * HOLE_STEP_M - REACH_M;
    let last = scene.stations.len().saturating_sub(ENDS);
    let found: Vec<(Vec<(usize, usize)>, Vec<Hit>)> = (ENDS..last)
        .into_par_iter()
        .map(|station| {
            let s = scene.stations[station];
            let tops = profile(scene, station, REACH_M, HOLE_STEP_M, f32::INFINITY, covers);
            let empty: Vec<(usize, usize)> = (0..columns)
                .filter(|&c| tops[c].is_none())
                .map(|c| (station, c))
                .collect();
            // The ground only: the top of a wall or a rail is not a level of the terrain.
            let low = profile(scene, station, REACH_M, HOLE_STEP_M, 2.5, Class::is_ground_like);
            let mut slits = Vec::new();
            for c in 0..columns - 1 {
                let (Some((h0, t0)), Some((h1, t1))) = (low[c], low[c + 1]) else {
                    continue;
                };
                if (h1 - h0).abs() < SLIT_M {
                    continue;
                }
                // Only a riser that looks at the road is seen from it.
                let (higher, lower) = if h1 > h0 { (c + 1, c) } else { (c, c + 1) };
                if offset(higher).abs() <= offset(lower).abs() {
                    continue;
                }
                let deck = [t0, t1].iter().any(|&t| {
                    let name = &scene.mesh_of(&scene.tris[t as usize]).name;
                    name.contains("deck") || name.contains("bridge")
                });
                if deck {
                    continue;
                }
                let mid = (h0 + h1) * 0.5;
                let a = s.beside(offset(c) - 0.3);
                let b = s.beside(offset(c + 1) + 0.3);
                let (a, b) = ([a[0], mid, a[2]], [b[0], mid, b[2]]);
                if scene.blocked(a, b, |m| m.visible && covers(m.class)) {
                    continue;
                }
                let o = (offset(c) + offset(c + 1)) * 0.5;
                let p = s.beside(o);
                let water = [t0, t1].iter().any(|&t| scene.class_of(t) == Class::Water);
                slits.push(Hit {
                    key: format!("{}{}", u8::from(water), u8::from(o < 0.0)),
                    station,
                    offset: o,
                    point: [p[0], mid, p[2]],
                    size: (h1 - h0).abs(),
                });
            }
            (empty, slits)
        })
        .collect();
    let mut empty = Vec::new();
    let mut slits = Vec::new();
    for (e, s) in found {
        empty.extend(e);
        slits.extend(s);
    }
    let mut out = Vec::new();
    for region in regions(columns, &empty) {
        if region.len() < 3 {
            continue;
        }
        // The sample of the region nearest the line.
        let Some(&(station, c)) = region.iter().min_by(|a, b| {
            offset(a.1)
                .abs()
                .total_cmp(&offset(b.1).abs())
                .then(a.cmp(b))
        }) else {
            continue;
        };
        let s = scene.stations[station];
        let p = s.beside(offset(c));
        let area = region.len() as f32 * HOLE_STEP_M;
        let on_road = offset(c).abs() <= s.half(offset(c)) + 0.25;
        let severity = if on_road {
            Severity::Corta
        } else if seen(scene, station, p) {
            Severity::Grave
        } else {
            continue;
        };
        let text = if on_road {
            format!("Agujero en la calzada ({area:.0} m²): el coche se cae.")
        } else {
            format!(
                "Falta el suelo a {:.0} m de la línea ({area:.0} m² sin nada).",
                offset(c).abs()
            )
        };
        if let Some(fault) = fault_at(scene, Kind::Hole, severity, p, text, area) {
            out.push(fault);
        }
    }
    for run in runs(slits, 3) {
        if run.count < 3 || !seen(scene, run.worst.station, run.worst.point) {
            continue;
        }
        let length = run.last - run.first + 1;
        let text = if run.key.starts_with('1') {
            format!(
                "Lámina de agua en el aire, {:.1} m sobre el suelo, durante {length} m.",
                run.worst.size
            )
        } else {
            format!(
                "Rendija de {:.1} m bajo el terreno durante {length} m: se ve por debajo.",
                run.worst.size
            )
        };
        out.push(run.fault(Kind::Hole, Severity::Grave, text, run.count as f32 * run.worst.size));
    }
    out
}

/// Two drivable meshes over the same point at different heights.
pub fn double_surfaces(scene: &Scene) -> Vec<Fault> {
    let hits: Vec<Hit> = (0..scene.stations.len())
        .into_par_iter()
        .flat_map_iter(|station| {
            let s = scene.stations[station];
            let mut hits = Vec::new();
            let mut o = -(s.left + 0.25);
            while o <= s.right + 0.25 {
                let p = s.beside(o);
                // The highest of the carriageway and of whatever else is paved. A surface
                // under the carriageway is never seen nor touched.
                let (mut core, mut other) = (f32::NEG_INFINITY, f32::NEG_INFINITY);
                for &i in scene.cell_tris(p[0], p[2]) {
                    if scene.class_of(i) != Class::Road {
                        continue;
                    }
                    let tri = &scene.tris[i as usize];
                    if let Some(y) = tri.height_at(p[0], p[2]) {
                        if y > s.p[1] - 1.0 && y < s.p[1] + 1.5 {
                            if scene.mesh_of(tri).name.contains("core") {
                                core = core.max(y);
                            } else {
                                other = other.max(y);
                            }
                        }
                    }
                }
                let (low, high) = (core, other);
                if low.is_finite() && high - low > DOUBLE_M {
                    hits.push(Hit {
                        key: String::new(),
                        station,
                        offset: o,
                        point: [p[0], high, p[2]],
                        size: high - low,
                    });
                }
                o += 0.5;
            }
            hits.into_iter()
        })
        .collect();
    runs(hits, 3)
        .into_iter()
        .filter(|run| run.count >= 4)
        .map(|run| {
            let text = format!(
                "Dos calzadas una encima de otra (hasta {:.0} cm) durante {} m.",
                run.worst.size * 100.0,
                run.last - run.first + 1
            );
            let weight = run.count as f32 * run.worst.size;
            run.fault(Kind::DoubleSurface, Severity::Grave, text, weight)
        })
        .collect()
}

/// Whether a wall stands within `reach` of the point in plan.
fn wall_near(scene: &Scene, p: [f32; 3], reach: f32) -> bool {
    let mut near = Vec::new();
    scene.box_tris(
        [p[0] - reach, p[2] - reach],
        [p[0] + reach, p[2] + reach],
        &mut near,
    );
    near.iter()
        .any(|&i| matches!(scene.class_of(i), Class::Masonry | Class::Barrier))
}

/// Where the jumps of a profile are: `(index of the lower sample, height of the jump)`.
pub(crate) fn jumps(heights: &[Option<f32>]) -> Vec<(usize, f32)> {
    let d: Vec<Option<f32>> = heights
        .windows(2)
        .map(|w| Some(w[1]? - w[0]?))
        .collect();
    (0..d.len())
        .filter_map(|i| {
            let here = d[i]?;
            // A slope that goes on explains its share of the change.
            let slope = [i.checked_sub(1), Some(i + 1)]
                .into_iter()
                .flatten()
                .filter_map(|j| d.get(j).copied().flatten())
                .filter(|n| n.signum() == here.signum())
                .fold(0.0_f32, |m, n| m.max(n.abs()));
            let jump = here.abs() - slope;
            (jump > STEP_M).then_some((i, jump))
        })
        .collect()
}

/// Steps across the road and its verges, and along the wheel tracks.
pub fn steps(scene: &Scene) -> Vec<Fault> {
    let solid = |c: Class| matches!(c, Class::Road | Class::Ground);
    let found: Vec<Hit> = (ENDS..scene.stations.len().saturating_sub(ENDS))
        .into_par_iter()
        .flat_map_iter(|station| {
            let s = scene.stations[station];
            let next = scene.stations[station + 1];
            let mut hits = Vec::new();
            // `paved`: both sides of the step are road, not the ground next to it.
            let mut push = |offset: f32, point: [f32; 3], jump: f32, paved: bool| {
                if wall_near(scene, point, 0.6) {
                    return;
                }
                let class = if offset.abs() <= 1.2 {
                    "a"
                } else if paved && offset.abs() <= s.half(offset) - 0.4 {
                    "b"
                } else {
                    "c"
                };
                hits.push(Hit {
                    key: class.into(),
                    station,
                    offset,
                    point,
                    size: jump,
                });
            };
            let reach = s.left.max(s.right) + 2.0;
            let n = (reach / PROFILE_STEP_M).round() as i32;
            let samples: Vec<Option<(f32, u32)>> = (-n..=n)
                .map(|k| {
                    let p = s.beside(k as f32 * PROFILE_STEP_M);
                    scene.top(p[0], p[2], s.p[1] + 2.0, solid)
                })
                .collect();
            let across: Vec<Option<f32>> = samples.iter().map(|t| t.map(|t| t.0)).collect();
            let road = |i: usize| samples[i].is_some_and(|t| scene.class_of(t.1) == Class::Road);
            for (i, jump) in jumps(&across) {
                let o = (i as i32 - n) as f32 * PROFILE_STEP_M + PROFILE_STEP_M * 0.5;
                if o.abs() > s.half(o) + 2.0 {
                    continue;
                }
                // Off the road a drop away from it cannot be seen from the seat: only a step
                // that rises outwards counts there.
                if o.abs() > s.half(o) - 0.4 {
                    let rise = across[i + 1].unwrap_or(0.0) - across[i].unwrap_or(0.0);
                    if rise * o.signum() < 0.0 {
                        continue;
                    }
                }
                let mut p = s.beside(o);
                p[1] = across[i].unwrap_or(p[1]);
                push(o, p, jump, road(i) && road(i + 1));
            }
            for o in [-1.6_f32, -0.8, 0.0, 0.8, 1.6] {
                let (a, b) = (s.beside(o), next.beside(o));
                // One sample before and two after, so that the slope is known at the ends.
                let at = |k: i32| -> [f32; 3] {
                    let t = k as f32 * PROFILE_STEP_M;
                    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
                };
                let along: Vec<Option<f32>> = (-1..=5)
                    .map(|k| {
                        let p = at(k);
                        scene.top(p[0], p[2], p[1] + 2.0, solid).map(|t| t.0)
                    })
                    .collect();
                for (i, jump) in jumps(&along) {
                    if (1..=4).contains(&i) {
                        let mut p = at(i as i32 - 1);
                        p[1] = along[i].unwrap_or(p[1]);
                        push(o, p, jump, true);
                    }
                }
            }
            hits.into_iter()
        })
        .collect();
    runs(found, 5)
        .into_iter()
        .filter(|run| run.key != "c" || run.count >= 3)
        .map(|run| {
            let (severity, place) = match run.key.as_str() {
                "a" => (Severity::Corta, "en la trazada"),
                "b" => (Severity::Grave, "en la calzada"),
                _ => (Severity::Aviso, "junto a la calzada"),
            };
            let length = run.last - run.first + 1;
            let span = if length > 1 {
                format!(" durante {length} m")
            } else {
                String::new()
            };
            let text = format!(
                "Escalón de {:.0} cm {place}{span}.",
                run.worst.size * 100.0
            );
            let weight = run.worst.size * (run.count as f32).sqrt();
            run.fault(Kind::Step, severity, text, weight)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    #[test]
    fn a_whole_road_has_no_holes_steps_or_doubles() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        assert!(holes(&scene).is_empty());
        assert!(double_surfaces(&scene).is_empty());
        assert!(steps(&scene).is_empty());
    }

    #[test]
    fn a_missing_piece_of_road_is_a_hole_that_blocks() {
        let mut scene = empty_scene();
        add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 50.0, -3.0, 3.0, 0.0));
        add(&mut scene, "1ROAD_core_asphalt_1", &tiled(56.0, 102.0, -3.0, 3.0, 0.0));
        add(&mut scene, "1GRASS_tile_l", &tiled(-2.0, 102.0, -14.0, -3.0, 0.0));
        add(&mut scene, "1GRASS_tile_r", &tiled(-2.0, 102.0, 3.0, 14.0, 0.0));
        let faults = holes(&scene);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert_eq!(faults[0].severity, Severity::Corta);
        assert!((faults[0].s - 53.0).abs() <= 4.0);
    }

    #[test]
    fn a_raised_patch_over_the_road_is_a_double_surface_and_a_step() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1ROAD_branch_1", &tiled(40.0, 50.0, -1.0, 1.0, 0.25));
        let double = double_surfaces(&scene);
        assert_eq!(double.len(), 1, "{double:?}");
        let step = steps(&scene);
        assert!(step.iter().any(|f| f.severity == Severity::Corta), "{step:?}");
    }

    #[test]
    fn paving_hidden_under_the_road_is_not_a_second_road() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1PAVEMENT_bldg_1_apron", &tiled(40.0, 50.0, -3.0, -1.0, -0.3));
        assert!(double_surfaces(&scene).is_empty());
    }

    #[test]
    fn a_bank_is_not_a_step() {
        let heights: Vec<Option<f32>> = [0.0, 0.0, 0.25, 0.5, 0.75, 1.0].map(Some).to_vec();
        assert!(jumps(&heights).is_empty());
        let heights: Vec<Option<f32>> = [0.0, 0.0, 0.3, 0.3, 0.3].map(Some).to_vec();
        assert_eq!(jumps(&heights).len(), 1);
    }

    #[test]
    fn a_terrace_with_no_face_is_a_slit() {
        let mut scene = empty_scene();
        add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 102.0, -3.0, 3.0, 0.0));
        add(&mut scene, "1GRASS_tile_l", &tiled(-2.0, 102.0, -14.0, -3.0, 0.0));
        add(&mut scene, "1GRASS_tile_up", &tiled(-2.0, 102.0, 3.0, 14.0, 1.0));
        let faults = holes(&scene);
        assert!(faults.iter().any(|f| f.kind == Kind::Hole), "{faults:?}");
        // With its riser the same terrace is whole.
        add(&mut scene, "1WALL_core_step_0", &[upright([-2.0, 3.0], [102.0, 3.0], 0.0, 1.0)]);
        assert!(holes(&scene).is_empty());
    }
}
