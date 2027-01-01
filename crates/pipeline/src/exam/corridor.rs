// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Something solid where the car goes: each metre of the line is a box of the width of a car,
//! from bumper to roof, and no triangle may enter it.

use rayon::prelude::*;

use super::scene::{Class, MeshInfo, Scene, Tri};
use super::{runs, Fault, Hit, Kind, Severity};

/// Half-width of the box, each side of the line.
const HALF_M: f32 = 1.2;
/// Bottom and top of the box over the line.
const LOW_M: f32 = 0.3;
const HIGH_M: f32 = 2.0;

/// The part of `polygon` where `value` is not negative.
fn clip(polygon: &[[f32; 3]], value: impl Fn(&[f32; 3]) -> f32) -> Vec<[f32; 3]> {
    let mut out = Vec::with_capacity(polygon.len() + 1);
    for (i, a) in polygon.iter().enumerate() {
        let b = &polygon[(i + 1) % polygon.len()];
        let (va, vb) = (value(a), value(b));
        if va >= 0.0 {
            out.push(*a);
        }
        if (va >= 0.0) != (vb >= 0.0) {
            let t = va / (va - vb);
            out.push(std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t));
        }
    }
    out
}

/// The part of a triangle inside the slab that runs from `station` to the next, between the two
/// offsets of `lateral` and the two heights of `height` over the line: its mean as `[along,
/// offset, height]`.
pub(super) fn inside(
    scene: &Scene,
    station: usize,
    p: &[[f32; 3]; 3],
    lateral: (f32, f32),
    height: (f32, f32),
) -> Option<[f32; 3]> {
    let a = scene.stations[station];
    let b = scene.stations[station + 1];
    let (dx, dz) = (b.p[0] - a.p[0], b.p[2] - a.p[2]);
    let len = dx.hypot(dz);
    if len < 0.05 {
        return None;
    }
    let (fx, fz) = (dx / len, dz / len);
    let slope = (b.p[1] - a.p[1]) / len;
    let local = p.map(|v| {
        let (x, z) = (v[0] - a.p[0], v[2] - a.p[2]);
        let along = x * fx + z * fz;
        [along, -x * fz + z * fx, v[1] - a.p[1] - slope * along]
    });
    let mut polygon = local.to_vec();
    let planes: [(usize, f32, f32); 6] = [
        (0, 1.0, 0.0),
        (0, -1.0, len),
        (1, 1.0, -lateral.0),
        (1, -1.0, lateral.1),
        (2, 1.0, -height.0),
        (2, -1.0, height.1),
    ];
    for (axis, sign, shift) in planes {
        polygon = clip(&polygon, |v| sign * v[axis] + shift);
        if polygon.len() < 3 {
            return None;
        }
    }
    let n = polygon.len() as f32;
    Some(std::array::from_fn(|k| {
        polygon.iter().map(|v| v[k]).sum::<f32>() / n
    }))
}

/// Headroom the carriageway keeps free of crowns (m).
const HEADROOM_M: f32 = 4.5;

/// Crowns hanging low over the carriageway, above or beside the box of the car.
pub fn low_boughs(scene: &Scene) -> Vec<Fault> {
    if scene.stations.len() < 2 {
        return Vec::new();
    }
    let hits: Vec<Hit> = (0..scene.stations.len() - 1)
        .into_par_iter()
        .flat_map_iter(|station| {
            let s = scene.stations[station];
            let next = scene.stations[station + 1];
            // A hand short of the edge: a crown that brushes it does not hang over the road.
            let half = [(s.left - 0.2).max(0.0), (s.right - 0.2).max(0.0)];
            let pad = half[0].max(half[1]) + 0.2;
            let (lateral, height) = ((-half[0], half[1]), (LOW_M, HEADROOM_M));
            let mut near = Vec::new();
            scene.box_tris(
                [s.p[0].min(next.p[0]) - pad, s.p[2].min(next.p[2]) - pad],
                [s.p[0].max(next.p[0]) + pad, s.p[2].max(next.p[2]) + pad],
                &mut near,
            );
            let worst = near
                .into_iter()
                .map(|i| &scene.tris[i as usize])
                .filter(|tri| scene.mesh_of(tri).class == Class::Tree)
                .filter_map(|tri| {
                    inside(scene, station, &tri.p, lateral, height)
                        .filter(|_| painted_inside(scene, station, tri, lateral, height))
                })
                .min_by(|a, b| a[2].total_cmp(&b[2]).then(a[1].total_cmp(&b[1])));
            worst.map(|[_, offset, height]| {
                let mut point = s.beside(offset);
                point[1] += height;
                Hit {
                    key: String::new(),
                    station,
                    offset,
                    point,
                    size: HEADROOM_M - height,
                }
            })
        })
        .collect();
    runs(hits, 6)
        .into_iter()
        .map(|run| {
            let height = HEADROOM_M - run.worst.size;
            let text = format!(
                "Ramas a {height:.1} m sobre la calzada durante {} m.",
                run.last - run.first + 1
            );
            run.fault(Kind::Obstacle, Severity::Grave, text, run.count as f32)
        })
        .collect()
}

/// Whether the painted part of a cut-out card reaches into the slab: an empty corner of a card of
/// leaves is in nobody's way.
fn painted_inside(
    scene: &Scene,
    station: usize,
    tri: &Tri,
    lateral: (f32, f32),
    band: (f32, f32),
) -> bool {
    let mesh = scene.mesh_of(tri);
    let Some(texture) = mesh.texture else {
        return true;
    };
    let texture = &scene.textures[texture];
    if texture.lum.is_empty() {
        return true;
    }
    const GRID: usize = 12;
    let mut painted = 0;
    for i in 0..GRID {
        for j in 0..GRID - i {
            let u = (i as f32 + 0.33) / GRID as f32;
            let v = (j as f32 + 0.33) / GRID as f32;
            let w = [u, v, 1.0 - u - v];
            let p: [f32; 3] =
                std::array::from_fn(|k| (0..3).map(|c| w[c] * tri.p[c][k]).sum());
            let uv: [f32; 2] =
                std::array::from_fn(|k| (0..3).map(|c| w[c] * tri.uv[c][k]).sum());
            let s = scene.stations[station];
            let next = scene.stations[station + 1];
            let (dx, dz) = (next.p[0] - s.p[0], next.p[2] - s.p[2]);
            let len = dx.hypot(dz).max(1e-3);
            let along = ((p[0] - s.p[0]) * dx + (p[2] - s.p[2]) * dz) / len;
            let offset = (-(p[0] - s.p[0]) * dz + (p[2] - s.p[2]) * dx) / len;
            let height = p[1] - s.p[1] - (next.p[1] - s.p[1]) / len * along;
            if (0.0..=len).contains(&along)
                && (lateral.0..=lateral.1).contains(&offset)
                && (band.0..=band.1).contains(&height)
                && texture.opaque_at(uv[0], uv[1]).is_some()
            {
                painted += 1;
            }
        }
    }
    painted >= 3
}

/// What a driver would call the mesh.
fn noun(mesh: &MeshInfo) -> &'static str {
    let name = mesh.name.to_ascii_lowercase();
    let has = |key: &str| name.contains(key);
    if has("barrier") {
        "una valla"
    } else if has("guardrail") {
        "un guardarraíl"
    } else if has("tree") {
        "un árbol"
    } else if has("tapia") || has("parapet") || has("step") {
        "un muro"
    } else if has("bldg") {
        "un edificio"
    } else if has("gantry") {
        "el pórtico"
    } else if has("pole") || has("post") {
        "un poste"
    } else if has("sign") {
        "una señal"
    } else if has("rock") {
        "una roca"
    } else if mesh.class == Class::Clutter {
        "una mata"
    } else if mesh.class == Class::Ground {
        "el terreno"
    } else if mesh.class == Class::Road {
        "otra calzada"
    } else {
        "un objeto"
    }
}

/// Everything that stands in the way of the car.
pub fn obstacles(scene: &Scene) -> Vec<Fault> {
    if scene.stations.len() < 2 {
        return Vec::new();
    }
    let hits: Vec<Hit> = (0..scene.stations.len() - 1)
        .into_par_iter()
        .flat_map_iter(|station| {
            let s = scene.stations[station];
            let next = scene.stations[station + 1];
            let mut near = Vec::new();
            let pad = HALF_M + 0.2;
            scene.box_tris(
                [s.p[0].min(next.p[0]) - pad, s.p[2].min(next.p[2]) - pad],
                [s.p[0].max(next.p[0]) + pad, s.p[2].max(next.p[2]) + pad],
                &mut near,
            );
            let mut found: Vec<Hit> = Vec::new();
            for i in near {
                let tri = &scene.tris[i as usize];
                let mesh = scene.mesh_of(tri);
                if matches!(mesh.class, Class::Marking | Class::Flat | Class::Water) {
                    continue;
                }
                let Some([_, offset, height]) = inside(scene, station, &tri.p, (-HALF_M, HALF_M), (LOW_M, HIGH_M)) else {
                    continue;
                };
                if matches!(mesh.class, Class::Tree | Class::Clutter)
                    && !painted_inside(scene, station, tri, (-HALF_M, HALF_M), (LOW_M, HIGH_M))
                {
                    continue;
                }
                let key = format!("{}|{}", u8::from(!mesh.class.is_solid()), noun(mesh));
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
                    size: 1.2 - offset.abs(),
                });
            }
            found.into_iter()
        })
        .collect();
    let found = runs(hits, 6);
    // What stops the car is not listed again as something drawn across the road.
    let solid_at: Vec<(usize, usize)> = found
        .iter()
        .filter(|run| run.key.starts_with('0'))
        .map(|run| (run.first, run.last))
        .collect();
    found
        .into_iter()
        .filter(|run| {
            run.key.starts_with('0')
                || !solid_at
                    .iter()
                    .any(|&(a, b)| run.first <= b + 6 && run.last + 6 >= a)
        })
        .map(|run| {
            let (solid, noun) = run.key.split_once('|').unwrap_or(("0", "un objeto"));
            let length = run.last - run.first + 1;
            let span = if length > 1 {
                format!(" durante {length} m")
            } else {
                String::new()
            };
            let (severity, text) = if solid == "0" {
                (Severity::Corta, format!("El coche choca: hay {noun} en la carretera{span}."))
            } else {
                // Leaves and tufts are driven through; a wall or a house drawn there is worse.
                let severity = if matches!(noun, "un edificio" | "un muro" | "una roca") {
                    Severity::Grave
                } else {
                    Severity::Aviso
                };
                (severity, format!("El coche atraviesa {noun} que invade la carretera{span}."))
            };
            run.fault(Kind::Obstacle, severity, text, run.count as f32)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::scene::Texture;
    use crate::exam::testing::*;

    #[test]
    fn a_fence_across_the_road_blocks_the_stage() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1WALL_barrier_3", &[upright([50.0, -3.0], [50.0, 3.0], 0.0, 1.0)]);
        let faults = obstacles(&scene);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert_eq!(faults[0].severity, Severity::Corta);
        assert!((faults[0].s - 49.5).abs() < 2.0);
        assert!(faults[0].text.contains("valla"));
    }

    #[test]
    fn a_bough_over_the_lane_is_found_and_a_high_one_is_not() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "TREE_c0_0_0_lod0", &[flat(20.0, 24.0, -2.5, -1.5, 3.0)]);
        add(&mut scene, "TREE_c0_0_1_lod0", &[flat(60.0, 64.0, -1.0, 1.0, 5.0)]);
        let faults = low_boughs(&scene);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert!(faults[0].s < 30.0);
    }

    #[test]
    fn only_the_painted_part_of_a_card_gets_in_the_way() {
        let card = |u: f32| {
            let mut scene = empty_scene();
            good_road(&mut scene);
            // Left half painted, right half cut out.
            scene.textures.push(Texture {
                size: (2, 1),
                thumb: (2, 1),
                lum: vec![120, 120],
                solid: vec![true, false],
            });
            let quad = [upright([50.5, -1.0], [50.5, 1.0], 0.5, 1.5)];
            add_uv(&mut scene, "TREE_0_0_lod0", &quad, [[u, 0.5]; 4], Some(0));
            obstacles(&scene).len()
        };
        assert_eq!(card(0.25), 1);
        assert_eq!(card(0.75), 0);
    }

    #[test]
    fn walls_beside_the_road_and_a_high_banner_are_not_in_the_way() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "1WALL_tapia_0", &[upright([0.0, 3.0], [100.0, 3.0], 0.0, 2.0)]);
        add(&mut scene, "gantry_banner_start", &[upright([50.0, -3.0], [50.0, 3.0], 4.0, 5.0)]);
        add(&mut scene, "markings_main", &[flat(10.0, 20.0, -0.1, 0.1, 0.01)]);
        assert!(obstacles(&scene).is_empty());
    }
}
