// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The same sign put up again a few metres further on.

use terracorsa_road_solver::props::{SignFace, SIGN_ATLAS_COLUMNS, SIGN_ATLAS_ROWS};

use super::floating::{pieces, Aabb};
use super::scene::{Class, Scene};
use super::{fault_at, Fault, Kind, Severity};

/// Two plates of the same face closer than this are one too many.
const NEAR_M: f32 = 50.0;

/// One plate: what it says, where it is and which way it faces.
pub(super) struct Plate {
    pub what: String,
    pub centre: [f32; 3],
    pub normal: [f32; 2],
}

fn atlas_cell(uv: [[f32; 2]; 3]) -> u32 {
    let mean = |k: usize| (uv[0][k] + uv[1][k] + uv[2][k]) / 3.0;
    let at = |v: f32, n: u32| (v * n as f32).floor().clamp(0.0, n as f32 - 1.0) as u32;
    at(mean(1), SIGN_ATLAS_ROWS) * SIGN_ATLAS_COLUMNS + at(mean(0), SIGN_ATLAS_COLUMNS)
}

/// The sign plates of the stage. Curve panels are meant to be repeated, so they are left out.
pub(super) fn plates(scene: &Scene) -> Vec<Plate> {
    let mut by_mesh: Vec<Vec<u32>> = vec![Vec::new(); scene.meshes.len()];
    for (i, tri) in scene.tris.iter().enumerate() {
        let mesh = &scene.meshes[tri.mesh as usize];
        if mesh.class == Class::Furniture && mesh.name.starts_with("PROP_SIGN") {
            by_mesh[tri.mesh as usize].push(i as u32);
        }
    }
    let mut out = Vec::new();
    for list in by_mesh.iter().filter(|l| !l.is_empty()) {
        for piece in pieces(&scene.tris, list) {
            let tri = &scene.tris[piece[0] as usize];
            let mesh = scene.mesh_of(tri);
            let painted = mesh.name.contains("TOWN") || mesh.name.contains("BOARD");
            let what = if painted {
                mesh.material.clone()
            } else {
                // Cells shared by several boards name no single face: the cell itself does.
                let cell = atlas_cell(tri.uv);
                match SignFace::from_atlas_index(cell) {
                    Some(SignFace::CurveLeft | SignFace::CurveRight) => continue,
                    _ => format!("cell {cell}"),
                }
            };
            let (n, _) = tri.normal_area();
            let flat = n[0].hypot(n[2]);
            if flat < 0.5 {
                continue;
            }
            let b = Aabb::of(piece.iter().flat_map(|&i| scene.tris[i as usize].p.iter()));
            out.push(Plate {
                what,
                centre: b.centre(),
                normal: [n[0] / flat, n[2] / flat],
            });
        }
    }
    out
}

/// Signs of the same face, turned the same way, one close after another.
pub fn repeated_signs(scene: &Scene) -> Vec<Fault> {
    let plates = plates(scene);
    let mut used = vec![false; plates.len()];
    let mut out = Vec::new();
    for i in 0..plates.len() {
        if used[i] {
            continue;
        }
        let mut group = vec![i];
        let mut at = 0;
        while at < group.len() {
            let a = &plates[group[at]];
            at += 1;
            for (j, b) in plates.iter().enumerate() {
                if used[j] || group.contains(&j) || b.what != a.what {
                    continue;
                }
                let apart = (b.centre[0] - a.centre[0]).hypot(b.centre[2] - a.centre[2]);
                let same_way = a.normal[0] * b.normal[0] + a.normal[1] * b.normal[1] > 0.8;
                // Under a metre apart they are the two sides or layers of one plate.
                if same_way && apart > 1.0 && apart < NEAR_M {
                    group.push(j);
                }
            }
        }
        for &j in &group {
            used[j] = true;
        }
        if group.len() < 2 {
            continue;
        }
        let first = &plates[i];
        let spread = group
            .iter()
            .map(|&j| {
                (plates[j].centre[0] - first.centre[0]).hypot(plates[j].centre[2] - first.centre[2])
            })
            .fold(0.0_f32, f32::max);
        // A pair at both sides of the road is how a limit is announced.
        if group.len() == 2 && spread < 12.0 {
            continue;
        }
        let severity = if group.len() >= 3 {
            Severity::Grave
        } else {
            Severity::Aviso
        };
        let text = format!("La misma señal {} veces en {spread:.0} m.", group.len());
        out.extend(fault_at(
            scene,
            Kind::Sign,
            severity,
            first.centre,
            text,
            group.len() as f32,
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    fn scene_with(at: &[f32]) -> Scene {
        let mut scene = empty_scene();
        good_road(&mut scene);
        let index = SignFace::Stop.atlas_index();
        let (col, row) = (index % SIGN_ATLAS_COLUMNS, index / SIGN_ATLAS_COLUMNS);
        let u = |c: u32| c as f32 / SIGN_ATLAS_COLUMNS as f32;
        let v = |r: u32| r as f32 / SIGN_ATLAS_ROWS as f32;
        let uv = [
            [u(col), v(row + 1)],
            [u(col + 1), v(row + 1)],
            [u(col + 1), v(row)],
            [u(col), v(row)],
        ];
        for (k, &x) in at.iter().enumerate() {
            let plate = upright([x, 3.6], [x, 4.2], 1.6, 2.2);
            add_uv(&mut scene, &format!("PROP_SIGNS_{k}"), &[plate], uv, None);
        }
        scene
    }

    #[test]
    fn two_stop_signs_far_apart_are_fine() {
        assert!(repeated_signs(&scene_with(&[10.0, 90.0])).is_empty());
    }

    #[test]
    fn three_in_a_row_are_found() {
        let faults = repeated_signs(&scene_with(&[10.0, 30.0, 50.0]));
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert_eq!(faults[0].severity, Severity::Grave);
    }
}
