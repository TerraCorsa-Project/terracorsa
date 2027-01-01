// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Buildings, walls and posts that stand on the verge, almost touching the asphalt, out in the
//! country. In a village that is how streets are.

use rayon::prelude::*;

use super::corridor::inside;
use super::scene::{Class, MeshInfo, Scene};
use super::{runs, Fault, Hit, Kind, Severity};

/// Room a thing needs from the edge of the asphalt.
const CLEAR_M: f32 = 0.5;
/// Heights over the line in which something stands in the way of a car that leaves the road.
const BAND_M: (f32, f32) = (0.4, 1.5);
/// Asphalt this much wider than the line says on one side is not the edge of the road.
const OPEN_M: f32 = 1.0;
/// A station has houses when a building stands this close to the line.
const HOUSE_M: f32 = 15.0;
/// Stations looked at on each side, and how many of them need houses to make a village.
const VILLAGE_REACH: usize = 30;
const VILLAGE_STATIONS: usize = 20;

/// What the mesh is to this check, `None` when it may stand by the road.
fn noun(mesh: &MeshInfo) -> Option<&'static str> {
    let name = mesh.name.to_ascii_lowercase();
    let has = |key: &str| name.contains(key);
    // Rails, closures and bridge parapets belong to the edge of the road.
    if has("guardrail") || has("barrier") || has("bridge") || has("deck") || has("kilometre") {
        return None;
    }
    match mesh.class {
        Class::Building => Some("un edificio"),
        Class::Masonry => Some("un muro"),
        Class::Barrier if has("bldg") => Some("un edificio"),
        Class::Barrier | Class::Furniture if has("post") || has("pole") || has("sign") => {
            Some("un poste")
        }
        _ => None,
    }
}

/// Stations with houses around them.
fn villages(scene: &Scene) -> Vec<bool> {
    let n = scene.stations.len();
    let mut houses = vec![0_usize; n];
    for tri in &scene.tris {
        if scene.meshes[tri.mesh as usize].class != Class::Building {
            continue;
        }
        // A long front fills every metre between its corners.
        let at: Vec<usize> = tri
            .p
            .iter()
            .filter_map(|p| scene.nearest(p[0], p[2]))
            .filter(|(_, offset)| offset.abs() < HOUSE_M)
            .map(|(station, _)| station)
            .collect();
        if let (Some(&from), Some(&to)) = (at.iter().min(), at.iter().max()) {
            if to - from <= 2 * VILLAGE_REACH {
                houses[from..=to].fill(1);
            }
        }
    }
    (0..n)
        .map(|i| {
            let from = i.saturating_sub(VILLAGE_REACH);
            let to = (i + VILLAGE_REACH).min(n - 1);
            houses[from..=to].iter().sum::<usize>() >= VILLAGE_STATIONS
        })
        .collect()
}

/// The carriageway of the stage itself: not its shoulders, pavements or the mouths of side roads.
fn carriageway(mesh: &MeshInfo) -> bool {
    mesh.class == Class::Road
        && ["core_asphalt", "core_paving", "core_gravel", "core_dirt"]
            .iter()
            .any(|key| mesh.name.contains(key))
}

/// Metres of carriageway from the line towards `sign`; `None` off it, or where it opens far
/// wider than the line says, which is a junction or a square.
fn edge(scene: &Scene, station: usize, sign: f32) -> Option<f32> {
    let s = scene.stations[station];
    let paved = |offset: f32| {
        let p = s.beside(offset);
        scene.cell_tris(p[0], p[2]).iter().any(|&i| {
            let tri = &scene.tris[i as usize];
            let mesh = scene.mesh_of(tri);
            carriageway(mesh)
                && tri
                    .height_at(p[0], p[2])
                    .is_some_and(|y| (y - s.p[1]).abs() < 1.0)
        })
    };
    if !paved(0.0) {
        return None;
    }
    let mut reach = 0.0;
    while reach < 8.0 && paved(sign * (reach + 0.1)) {
        reach += 0.1;
    }
    (reach <= s.half(sign) + OPEN_M).then_some(reach)
}

/// Things closer to the asphalt than [`CLEAR_M`] outside villages.
pub fn verge_objects(scene: &Scene) -> Vec<Fault> {
    if scene.stations.len() < 2 {
        return Vec::new();
    }
    let village = villages(scene);
    let hits: Vec<Hit> = (0..scene.stations.len() - 1)
        .into_par_iter()
        .filter(|&station| !village[station])
        .flat_map_iter(|station| {
            let s = scene.stations[station];
            let mut found: Vec<Hit> = Vec::new();
            for sign in [-1.0_f32, 1.0] {
                let Some(edge) = edge(scene, station, sign) else {
                    continue;
                };
                let (near, far) = (sign * edge, sign * (edge + CLEAR_M));
                let lateral = (near.min(far), near.max(far));
                let (a, b) = (s.beside(lateral.0), scene.stations[station + 1].beside(lateral.1));
                let mut list = Vec::new();
                scene.box_tris(
                    [a[0].min(b[0]) - 1.0, a[2].min(b[2]) - 1.0],
                    [a[0].max(b[0]) + 1.0, a[2].max(b[2]) + 1.0],
                    &mut list,
                );
                for i in list {
                    let tri = &scene.tris[i as usize];
                    let Some(noun) = noun(scene.mesh_of(tri)) else {
                        continue;
                    };
                    let Some([_, offset, height]) =
                        inside(scene, station, &tri.p, lateral, BAND_M)
                    else {
                        continue;
                    };
                    let key = format!("{}|{noun}", u8::from(sign > 0.0));
                    if found.iter().any(|h| h.key == key) {
                        continue;
                    }
                    let mut point = s.beside(offset);
                    point[1] += height;
                    found.push(Hit {
                        key,
                        station,
                        offset,
                        point,
                        size: edge + CLEAR_M - offset.abs(),
                    });
                }
            }
            found.into_iter()
        })
        .collect();
    runs(hits, 4)
        .into_iter()
        .map(|run| {
            let noun = run.key.split_once('|').map_or("un objeto", |k| k.1);
            let length = run.last - run.first + 1;
            // A house against the road is wrong; walls hugging it happen on mountain roads.
            let severity = if noun == "un edificio" {
                Severity::Grave
            } else {
                Severity::Aviso
            };
            let span = if length > 1 {
                format!(" durante {length} m")
            } else {
                String::new()
            };
            let mut text = format!("{noun} a menos de medio metro del asfalto{span}.");
            text.replace_range(0..1, "U");
            run.fault(Kind::Verge, severity, text, (length as f32).sqrt())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    #[test]
    fn a_house_against_the_asphalt_in_the_country_is_a_fault() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "bldg_c0_0_stone_1", &[upright([40.0, 3.2], [46.0, 3.2], 0.0, 4.0)]);
        add(&mut scene, "PROP_POSTS_0_0", &[upright([70.0, -3.3], [70.1, -3.3], 0.0, 1.0)]);
        let faults = verge_objects(&scene);
        assert_eq!(faults.len(), 2, "{faults:?}");
        assert!(faults.iter().any(|f| f.severity == Severity::Grave && f.offset > 0.0), "a house");
        assert!(faults.iter().any(|f| f.severity == Severity::Aviso && f.offset < 0.0));
    }

    #[test]
    fn a_wall_beside_the_mouth_of_a_side_road_is_not_on_this_verge() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1ROAD_branch_1", &tiled(40.0, 46.0, 3.0, 9.0, 0.0));
        add(&mut scene, "1WALL_tapia_0", &[upright([40.0, 9.2], [46.0, 9.2], 0.0, 2.0)]);
        assert!(verge_objects(&scene).is_empty());
    }

    #[test]
    fn a_village_street_a_rail_and_a_wall_further_out_are_fine() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1WALL_guardrail_0", &[upright([0.0, 3.2], [100.0, 3.2], 0.0, 1.0)]);
        add(&mut scene, "1WALL_tapia_0", &[upright([0.0, -3.8], [100.0, -3.8], 0.0, 1.0)]);
        assert!(verge_objects(&scene).is_empty());
        let street: Vec<_> = (0..25)
            .map(|k| {
                let x = k as f32 * 4.0;
                upright([x, 3.2], [x + 4.0, 3.2], 0.0, 4.0)
            })
            .collect();
        add(&mut scene, "bldg_c0_0_stone_1", &street);
        assert!(verge_objects(&scene).is_empty());
    }
}
