// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! A side road that stops in the middle of the grass, in sight of the driver.

use super::scene::{Class, Scene};
use super::surfaces::seen;
use super::{fault_at, Fault, Kind, Severity};

/// A branch that reaches further than this from the line runs out of what is examined.
const SIGHT_M: f32 = 18.0;
/// It has to leave the road by at least this much to be a road of its own.
const STUB_M: f32 = 4.0;

/// Whether road, or something that closes it, goes on at `p`.
fn goes_on(scene: &Scene, p: [f32; 3]) -> bool {
    let road = scene
        .top(p[0], p[2], p[1] + 2.0, |c| c == Class::Road)
        .is_some_and(|(y, _)| (y - p[1]).abs() < 2.0);
    if road {
        return true;
    }
    let mut near = Vec::new();
    scene.box_tris([p[0] - 1.0, p[2] - 1.0], [p[0] + 1.0, p[2] + 1.0], &mut near);
    near.iter().any(|&i| {
        matches!(
            scene.class_of(i),
            Class::Masonry | Class::Barrier | Class::Building
        )
    })
}

/// Branch roads that end in nothing near the line.
pub fn dead_ends(scene: &Scene) -> Vec<Fault> {
    let mut out = Vec::new();
    for (mesh, info) in scene.meshes.iter().enumerate() {
        if info.class != Class::Road || !info.name.contains("branch") {
            continue;
        }
        let points = || {
            scene
                .tris
                .iter()
                .filter(|t| t.mesh as usize == mesh)
                .flat_map(|t| t.p)
        };
        let beyond = |p: [f32; 3]| {
            scene.nearest(p[0], p[2]).map(|(station, _)| {
                let s = scene.stations[station].p;
                ((p[0] - s[0]).hypot(p[2] - s[2]), station)
            })
        };
        let mut far: Option<(f32, usize, [f32; 3])> = None;
        for p in points() {
            if let Some((d, station)) = beyond(p) {
                if far.is_none_or(|f| d > f.0) {
                    far = Some((d, station, p));
                }
            }
        }
        let Some((distance, station, end)) = far else {
            continue;
        };
        let half = scene.stations[station].left.max(scene.stations[station].right);
        if distance < half + STUB_M || distance > SIGHT_M {
            continue;
        }
        // The middle of the end: the corners as far out as the farthest one.
        let last: Vec<[f32; 3]> = points()
            .filter(|p| (p[0] - end[0]).hypot(p[2] - end[2]) < 7.0)
            .filter(|&p| beyond(p).is_some_and(|(d, _)| d > distance - 1.0))
            .collect();
        let n = last.len().max(1) as f32;
        let middle: [f32; 3] = std::array::from_fn(|k| last.iter().map(|p| p[k]).sum::<f32>() / n);
        let s = scene.stations[station].p;
        let (dx, dz) = (middle[0] - s[0], middle[2] - s[2]);
        let len = dx.hypot(dz).max(1e-3);
        let open = [1.0_f32, 2.5].iter().all(|&ahead| {
            !goes_on(
                scene,
                [
                    middle[0] + dx / len * ahead,
                    middle[1],
                    middle[2] + dz / len * ahead,
                ],
            )
        });
        if open && seen(scene, station, middle) {
            let text = format!("Un ramal se acaba en la nada a {distance:.0} m de la línea.");
            out.extend(fault_at(
                scene,
                Kind::DeadEnd,
                Severity::Aviso,
                middle,
                text,
                SIGHT_M - distance,
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    fn with_branch(closed: bool) -> Vec<Fault> {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1ROAD_branch_4", &tiled(40.0, 44.0, 3.0, 11.0, 0.02));
        if closed {
            add(&mut scene, "1WALL_barrier_1", &[upright([40.0, 11.2], [44.0, 11.2], 0.0, 1.0)]);
        }
        dead_ends(&scene)
    }

    #[test]
    fn a_stub_into_the_grass_is_reported_and_a_closed_one_is_not() {
        let faults = with_branch(false);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert!(with_branch(true).is_empty());
    }
}
