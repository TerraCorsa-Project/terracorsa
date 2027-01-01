// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The painted edge line that comes and goes, and a road that changes width all at once.

use rayon::prelude::*;

use super::scene::{Class, Scene};
use super::{runs, Fault, Hit, Kind, Severity};

/// A gap in the line shorter than this is paint worn or dashed; longer than the other, the line
/// simply ends.
const GAP_M: (usize, usize) = (5, 60);
/// This many gaps within [`WINDOW_M`] read as a line that comes and goes.
const GAPS: usize = 3;
const WINDOW_M: usize = 200;
/// Change of width over eight metres that reads as a jump.
const WIDTH_JUMP_M: f32 = 1.8;
/// A change larger than this is a junction or a square opening, which real roads have.
const WIDTH_OPEN_M: f32 = 4.0;

/// Metres around a side road in which a change of width is its mouth.
const OPENING_M: usize = 15;

/// The stations where another road meets this one: there paint and width do change.
fn junctions(scene: &Scene) -> Vec<bool> {
    let mut out = vec![false; scene.stations.len()];
    for tri in &scene.tris {
        let name = &scene.meshes[tri.mesh as usize].name;
        if !name.contains("branch") && !name.contains("junction") && !name.contains("parking") {
            continue;
        }
        let c = tri.centre();
        if let Some((station, offset)) = scene.nearest(c[0], c[2]) {
            if offset.abs() < 12.0 {
                let from = station.saturating_sub(15);
                let to = (station + 15).min(out.len() - 1);
                out[from..=to].fill(true);
            }
        }
    }
    out
}

/// Where the road is wider than it says, has another one next to it or a fence closing one: a
/// junction, whatever its meshes are called.
fn openings(scene: &Scene) -> Vec<bool> {
    let n = scene.stations.len();
    let beside: Vec<bool> = (0..n)
        .into_par_iter()
        .map(|i| {
            let s = scene.stations[i];
            [-1.0_f32, 1.0].iter().any(|sign| {
                [3.0_f32, 5.0, 7.0].iter().any(|extra| {
                    let p = s.beside(sign * (s.half(*sign) + extra));
                    // Pavements and forecourts are not another road.
                    scene
                        .top(p[0], p[2], s.p[1] + 1.5, |c| c == Class::Road)
                        .is_some_and(|(y, t)| {
                            let name = &scene.mesh_of(&scene.tris[t as usize]).name;
                            (y - s.p[1]).abs() < 2.0
                                && !name.contains("apron")
                                && !name.contains("sidewalk")
                        })
                })
            })
        })
        .collect();
    let mut out = vec![false; n];
    for (i, &open) in beside.iter().enumerate() {
        if open {
            out[i.saturating_sub(OPENING_M)..=(i + OPENING_M).min(n - 1)].fill(true);
        }
    }
    out
}

/// Whether each metre has paint near each edge: `[left, right]`.
fn edge_paint(scene: &Scene) -> [Vec<bool>; 2] {
    let n = scene.stations.len();
    let mut out = [vec![false; n], vec![false; n]];
    for tri in &scene.tris {
        if scene.meshes[tri.mesh as usize].class != Class::Marking {
            continue;
        }
        // Points along the sides, since a long quad only has corners at its ends.
        for k in 0..3 {
            let (a, b) = (tri.p[k], tri.p[(k + 1) % 3]);
            let steps = ((b[0] - a[0]).hypot(b[2] - a[2]) / 0.5).ceil().max(1.0) as usize;
            for step in 0..=steps {
                let t = step as f32 / steps as f32;
                let (x, z) = (a[0] + (b[0] - a[0]) * t, a[2] + (b[2] - a[2]) * t);
                let Some((station, offset)) = scene.nearest(x, z) else {
                    continue;
                };
                let half = scene.stations[station].half(offset);
                if offset.abs() > 1.6 && offset.abs() < half + 0.8 {
                    out[usize::from(offset > 0.0)][station] = true;
                }
            }
        }
    }
    out
}

/// Metres of asphalt across the line at a station, 0 where the line is not on asphalt.
fn width(scene: &Scene, station: usize) -> f32 {
    let s = scene.stations[station];
    let asphalt = |offset: f32| {
        let p = s.beside(offset);
        scene.cell_tris(p[0], p[2]).iter().any(|&i| {
            let tri = &scene.tris[i as usize];
            let mesh = scene.mesh_of(tri);
            mesh.class == Class::Road
                && mesh.name.contains("asphalt")
                && tri
                    .height_at(p[0], p[2])
                    .is_some_and(|y| (y - s.p[1]).abs() < 1.0)
        })
    };
    if !asphalt(0.0) {
        return 0.0;
    }
    let side = |sign: f32| {
        let mut reach = 0.0;
        while reach < 9.0 && asphalt(sign * (reach + 0.25)) {
            reach += 0.25;
        }
        reach
    };
    side(-1.0) + side(1.0)
}

/// Edge lines that come and go, and jumps of width.
pub fn road_marks(scene: &Scene) -> Vec<Fault> {
    let n = scene.stations.len();
    if n < 20 {
        return Vec::new();
    }
    let junction = junctions(scene);
    let opening = openings(scene);
    let mut out = Vec::new();
    for (side, painted) in edge_paint(scene).iter().enumerate() {
        // Gaps with paint on both ends, away from junctions.
        let mut gaps: Vec<(usize, usize)> = Vec::new();
        let mut last: Option<usize> = None;
        for i in 0..n {
            if !painted[i] {
                continue;
            }
            if let Some(from) = last {
                let length = i - from - 1;
                if (GAP_M.0..=GAP_M.1).contains(&length) && !junction[from..=i].contains(&true) {
                    gaps.push((from + 1, length));
                }
            }
            last = Some(i);
        }
        let mut i = 0;
        while i < gaps.len() {
            let mut j = i;
            while j + 1 < gaps.len() && gaps[j + 1].0 - (gaps[j].0 + gaps[j].1) < WINDOW_M / 2 {
                j += 1;
            }
            let count = j - i + 1;
            if count >= GAPS {
                let (from, length) = gaps[i];
                let end = gaps[j].0 + gaps[j].1;
                let s = scene.stations[from];
                let offset = if side == 0 { -s.left } else { s.right };
                let name = if side == 0 { "izquierda" } else { "derecha" };
                let hit = Hit {
                    key: String::new(),
                    station: from,
                    offset,
                    point: s.beside(offset),
                    size: length as f32,
                };
                let run = super::Run {
                    key: String::new(),
                    first: from,
                    last: end,
                    count,
                    worst: hit,
                };
                let text = format!(
                    "La línea del borde {name} va y viene: {count} cortes en {} m.",
                    end - from
                );
                out.push(run.fault(Kind::Markings, Severity::Aviso, text, count as f32));
            }
            i = j + 1;
        }
    }
    let widths: Vec<f32> = (0..n).into_par_iter().map(|i| width(scene, i)).collect();
    let jumps: Vec<Hit> = (4..n - 4)
        .filter_map(|i| {
            let (a, b) = (widths[i - 4], widths[i + 4]);
            if a <= 0.0 || b <= 0.0 || widths[i] <= 0.0 || junction[i] || opening[i] {
                return None;
            }
            let jump = (b - a).abs();
            (jump > WIDTH_JUMP_M && jump < WIDTH_OPEN_M).then(|| {
                let s = scene.stations[i];
                Hit {
                    key: String::new(),
                    station: i,
                    offset: 0.0,
                    point: s.p,
                    size: jump,
                }
            })
        })
        .collect();
    out.extend(runs(jumps, 8).into_iter().map(|run| {
        let text = format!(
            "La carretera cambia de ancho de golpe: {:.1} m en 8 m.",
            run.worst.size
        );
        let weight = run.worst.size;
        run.fault(Kind::Markings, Severity::Aviso, text, weight)
    }));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    #[test]
    fn a_road_that_widens_at_a_side_road_is_a_mouth() {
        let widened = |side_road: bool| {
            let mut scene = empty_scene();
            add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 50.0, -3.0, 3.0, 0.0));
            add(&mut scene, "1ROAD_core_asphalt_1", &tiled(50.0, 102.0, -3.0, 5.0, 0.0));
            if side_road {
                add(&mut scene, "1ROAD_core_asphalt_2", &tiled(48.0, 56.0, 6.0, 12.0, 0.0));
            }
            road_marks(&scene).len()
        };
        assert_eq!(widened(false), 1);
        assert_eq!(widened(true), 0);
    }

    #[test]
    fn a_whole_line_on_an_even_road_is_fine() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "markings_main", &[flat(0.0, 100.0, 2.6, 2.7, 0.01)]);
        assert!(road_marks(&scene).is_empty());
    }

    #[test]
    fn a_broken_line_and_a_sudden_widening_are_found() {
        let mut scene = empty_scene();
        add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 60.0, -3.0, 3.0, 0.0));
        add(&mut scene, "1ROAD_core_asphalt_1", &tiled(60.0, 102.0, -4.5, 4.5, 0.0));
        let paint: Vec<_> = [0.0, 20.0, 40.0, 60.0]
            .iter()
            .map(|&x| flat(x, x + 8.0, 2.6, 2.7, 0.01))
            .collect();
        add(&mut scene, "markings_main", &paint);
        let faults = road_marks(&scene);
        assert!(faults.iter().any(|f| f.text.contains("va y viene")), "{faults:?}");
        assert!(faults.iter().any(|f| f.text.contains("ancho")), "{faults:?}");
    }
}
