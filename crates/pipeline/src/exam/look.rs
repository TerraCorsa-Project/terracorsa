// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Ground beside the road that looks wrong: nearly black, or with its texture pulled out of shape.

use std::collections::BTreeMap;

use terracorsa_road_solver::square::Squared;

use super::scene::{sub, Class, Scene, Texture, Tri};
use super::{runs, Fault, Hit, Kind, Severity};

/// Mean luminance under which a piece of ground reads as a black patch.
const BLACK: f32 = 22.0;
/// Ratio between the two directions of a texel from which the picture reads as smeared.
const STRETCH: f32 = 6.0;
/// Metres of one texel along its long direction before the smear is visible.
const SMEAR_M: f32 = 0.25;
/// Metres of one texel in its short direction from which ground beside the car is a flat blur.
const BLUR_M: f32 = 0.15;
/// Spread of luminance under which a texture is one plain colour.
const PLAIN: f32 = 3.0;
/// Distance from the road edge up to which the driver looks at the grain of the ground.
const NEAR_CAR_M: f32 = 3.0;
const BLURRED_M2: f32 = 20.0;
/// Length of road over which areas are added up.
const BIN: usize = 10;
/// Areas of one bin and side that make a fault.
const BLACK_M2: f32 = 25.0;
const STRETCHED_M2: f32 = 8.0;

/// Metres covered by one texel in the two directions of the texture on this triangle: `(long,
/// short)`. `None` when the triangle has no size or no texture coordinates.
pub(crate) fn texel_size(tri: &Tri, size: (usize, usize)) -> Option<(f32, f32)> {
    let texel = |uv: [f32; 2]| [uv[0] * size.0 as f32, uv[1] * size.1 as f32];
    let (a, b, c) = (texel(tri.uv[0]), texel(tri.uv[1]), texel(tri.uv[2]));
    let (t1, t2) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let det = t1[0] * t2[1] - t2[0] * t1[1];
    let (_, area) = tri.normal_area();
    if area < 1e-4 {
        return None;
    }
    if det.abs() < 1e-9 {
        // The whole triangle samples a line of the texture.
        return Some((f32::INFINITY, 0.0));
    }
    let (e1, e2) = (sub(tri.p[1], tri.p[0]), sub(tri.p[2], tri.p[0]));
    // Columns of the matrix that takes texel steps to metres.
    let du: [f32; 3] = std::array::from_fn(|i| (e1[i] * t2[1] - e2[i] * t1[1]) / det);
    let dv: [f32; 3] = std::array::from_fn(|i| (e2[i] * t1[0] - e1[i] * t2[0]) / det);
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (p, q, r) = (dot(du, du), dot(dv, dv), dot(du, dv));
    let half = (p + q) * 0.5;
    let spread = ((p - q) * (p - q) * 0.25 + r * r).sqrt();
    Some(((half + spread).sqrt(), (half - spread).max(0.0).sqrt()))
}

fn luminance(tri: &Tri, texture: &Texture) -> f32 {
    let weights = [
        [1.0 / 3.0; 3],
        [0.6, 0.2, 0.2],
        [0.2, 0.6, 0.2],
        [0.2, 0.2, 0.6],
    ];
    weights
        .iter()
        .map(|w| {
            let uv: [f32; 2] = std::array::from_fn(|k| {
                w[0] * tri.uv[0][k] + w[1] * tri.uv[1][k] + w[2] * tri.uv[2][k]
            });
            f32::from(texture.at(uv[0], uv[1]))
        })
        .sum::<f32>()
        / weights.len() as f32
}

/// Standard deviation of the luminance of a texture.
fn spread(texture: &Texture) -> f32 {
    let n = texture.lum.len().max(1) as f32;
    let mean = texture.lum.iter().map(|&v| f32::from(v)).sum::<f32>() / n;
    (texture
        .lum
        .iter()
        .map(|&v| (f32::from(v) - mean).squared())
        .sum::<f32>()
        / n)
        .sqrt()
}

/// Black, smeared or grainless ground beside the road.
pub fn ground_look(scene: &Scene) -> Vec<Fault> {
    let plain: Vec<bool> = scene
        .textures
        .iter()
        .map(|t| !t.lum.is_empty() && spread(t) < PLAIN)
        .collect();
    // (black 0, smeared 1 or grainless 2; left?; bin) -> (area, largest triangle)
    let mut bins: BTreeMap<(u8, bool, usize), (f32, f32, Hit)> = BTreeMap::new();
    for tri in &scene.tris {
        let mesh = &scene.meshes[tri.mesh as usize];
        let (Some(texture), true) = (mesh.texture, mesh.visible) else {
            continue;
        };
        if !matches!(mesh.class, Class::Ground | Class::Skin) {
            continue;
        }
        let grainless_texture = plain[texture];
        let texture = &scene.textures[texture];
        if texture.lum.is_empty() {
            continue;
        }
        let c = tri.centre();
        let Some((station, offset)) = scene.nearest(c[0], c[2]) else {
            continue;
        };
        let s = scene.stations[station];
        let out = offset.abs() - s.half(offset);
        // Beside the road, and not down a slope the driver cannot look into.
        if !(0.0..=7.0).contains(&out) || c[1] < s.p[1] - 1.0 - out * 0.15 {
            continue;
        }
        let dark = luminance(tri, texture) < BLACK;
        let smear = texel_size(tri, texture.size)
            .is_some_and(|(long, short)| long > SMEAR_M && long > STRETCH * short);
        let blur = !mesh.detail
            && out <= NEAR_CAR_M
            && (grainless_texture
                || texel_size(tri, texture.size).is_some_and(|(_, short)| short > BLUR_M));
        if !dark && !smear && !blur {
            continue;
        }
        // Ground hidden under other ground is not seen.
        let covered = scene
            .top(c[0], c[2], c[1] + 3.0, |k| k.is_ground_like())
            .is_some_and(|(y, _)| y > c[1] + 0.1);
        if covered {
            continue;
        }
        let (_, area) = tri.normal_area();
        for (flag, what) in [(dark, 0), (smear, 1), (blur, 2)] {
            if !flag {
                continue;
            }
            let entry = bins
                .entry((what, offset < 0.0, station / BIN))
                .or_insert_with(|| {
                    (
                        0.0,
                        0.0,
                        Hit {
                            key: String::new(),
                            station,
                            offset,
                            point: c,
                            size: 0.0,
                        },
                    )
                });
            entry.0 += area;
            // The picture looks at the biggest piece, nearest ones first.
            let score = area / (1.0 + out);
            if score > entry.1 {
                entry.1 = score;
                entry.2 = Hit {
                    key: String::new(),
                    station,
                    offset,
                    point: c,
                    size: 0.0,
                };
            }
        }
    }
    let hits: Vec<Hit> = bins
        .into_iter()
        .filter(|((what, _, _), (area, _, _))| {
            *area >= [BLACK_M2, STRETCHED_M2, BLURRED_M2][usize::from(*what)]
        })
        .map(|((what, left, bin), (area, _, hit))| Hit {
            key: format!("{what}{}", u8::from(left)),
            // Neighbouring bins merge.
            station: bin,
            size: area,
            ..hit
        })
        .collect();
    runs(hits, 1)
        .into_iter()
        .map(|run| {
            let what = run.key.as_bytes().first().copied().unwrap_or(b'0');
            let length = (run.last - run.first + 1) * BIN;
            let text = match what {
                b'1' => format!("Textura del terreno estirada junto a la carretera, unos {length} m."),
                b'2' => format!("Suelo sin ningún detalle al lado del coche, unos {length} m."),
                _ => format!("Terreno casi negro junto a la carretera, unos {length} m."),
            };
            let station = run.worst.point;
            let mut fault = run.fault(
                Kind::Ground,
                Severity::Aviso,
                text,
                run.worst.size * run.count as f32 / 50.0,
            );
            let s = scene.nearest(station[0], station[2]).map_or(0, |n| n.0);
            fault.s = s as f32 * super::scene::STATION_M;
            fault.end_s = fault.s + length as f32;
            fault
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;

    fn bank(uv: [[f32; 2]; 4], lum: u8) -> Scene {
        grained_bank(uv, lum, 5)
    }

    /// The same with a texture whose two halves differ by twice `grain`.
    fn grained_bank(uv: [[f32; 2]; 4], lum: u8, grain: u8) -> Scene {
        let mut scene = empty_scene();
        add(&mut scene, "1ROAD_core_asphalt_0", &tiled(-2.0, 102.0, -3.0, 3.0, 0.0));
        scene.textures.push(Texture {
            solid: Vec::new(),
            size: (64, 64),
            thumb: (2, 1),
            lum: vec![lum.saturating_sub(grain), lum + grain],
        });
        // Four-metre quads climbing gently to the right of the road.
        let quads: Vec<_> = (0..10)
            .map(|k| {
                let x = 20.0 + 4.0 * k as f32;
                [
                    [x, 0.0, 3.5],
                    [x + 4.0, 0.0, 3.5],
                    [x + 4.0, 1.0, 7.5],
                    [x, 1.0, 7.5],
                ]
            })
            .collect();
        add_uv(&mut scene, "1GRASS_tile_0", &quads, uv, Some(0));
        scene
    }

    #[test]
    fn a_grey_bank_with_square_texels_is_fine() {
        // 4 m over 1 repeat in both directions.
        let scene = bank([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], 120);
        assert!(ground_look(&scene).is_empty(), "{:?}", ground_look(&scene));
    }

    #[test]
    fn a_bank_of_one_plain_colour_has_no_detail() {
        let square = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let mut scene = grained_bank(square, 120, 0);
        // Within reach of the eyes: against the road edge.
        for tri in &mut scene.tris {
            if scene.meshes[tri.mesh as usize].texture.is_some() {
                for p in &mut tri.p {
                    p[2] -= 0.5;
                }
            }
        }
        assert!(ground_look(&scene).iter().any(|f| f.text.contains("detalle")));
    }

    #[test]
    fn black_and_smeared_banks_are_found() {
        let black = bank([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], 5);
        assert!(ground_look(&black).iter().any(|f| f.text.contains("negro")));
        let smeared = bank([[0.0, 0.0], [0.05, 0.0], [0.05, 1.0], [0.0, 1.0]], 120);
        assert!(ground_look(&smeared).iter().any(|f| f.text.contains("estirada")));
    }
}
