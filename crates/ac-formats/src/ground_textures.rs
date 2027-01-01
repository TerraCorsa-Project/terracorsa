// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Ground textures painted in code: the four detail layers of the terrain multilayer (grass, dry
//! grass, earth, rock), the two bank materials of the faces too steep for the aerial photo, and the
//! blade atlas of the 3D grass.
//!
//! All of them wrap: the noise lattices are periodic and every stroke is drawn modulo the size.

use std::sync::OnceLock;

use crate::detail_textures::{normal_map, neutralise_detail, DETAIL_MEAN_SRGB};
use crate::photo_textures::encode_png;
use crate::textures::{fbm, grain, noise, px_hash};
use crate::Result;

/// Side of the detail layers: two millimetres per texel over the two metres they repeat.
pub const GROUND_LAYER_SIZE: u32 = 1024;
/// Side of the bank textures, which cover [`BANK_PERIOD_M`].
const BANK_SIZE: u32 = 1024;
/// Metres one repeat of the earth bank texture covers on the face.
pub const BANK_PERIOD_M: f32 = 4.0;
/// Metres one repeat of the rock covers, the same on a rock bank as on the face of a cutting.
pub const ROCK_PERIOD_M: f32 = 5.0;

/// The four detail layers, in the order of `txDetailR..txDetailA`.
pub const LAYER_NAMES: [&str; 4] = [
    "terrain_detail_grass.png",
    "terrain_detail_dry.png",
    "terrain_detail_earth.png",
    "terrain_detail_rock.png",
];

/// A square canvas of brightness and tint that wraps on its borders.
struct Canvas {
    size: i64,
    rgb: Vec<[f32; 3]>,
    height: Vec<f32>,
}

impl Canvas {
    fn new(size: u32, base: impl Fn(f32, f32, u32, u32) -> ([f32; 3], f32)) -> Self {
        let mut rgb = Vec::with_capacity((size * size) as usize);
        let mut height = Vec::with_capacity((size * size) as usize);
        for y in 0..size {
            for x in 0..size {
                let u = (x as f32 + 0.5) / size as f32;
                let v = (y as f32 + 0.5) / size as f32;
                let (colour, h) = base(u, v, x, y);
                rgb.push(colour);
                height.push(h);
            }
        }
        Self {
            size: i64::from(size),
            rgb,
            height,
        }
    }

    fn put(&mut self, x: i64, y: i64, colour: [f32; 3], h: f32, alpha: f32) {
        let i = (y.rem_euclid(self.size) * self.size + x.rem_euclid(self.size)) as usize;
        for (old, new) in self.rgb[i].iter_mut().zip(colour) {
            *old += (new - *old) * alpha;
        }
        self.height[i] += (h - self.height[i]) * alpha;
    }

    /// A tapering blade from `(x, y)` along `angle`.
    fn stroke(&mut self, x: f32, y: f32, angle: f32, length: f32, width: f32, colour: [f32; 3]) {
        let (dx, dy) = (angle.cos(), angle.sin());
        let steps = length.ceil() as i64;
        for step in 0..=steps {
            let t = step as f32 / steps.max(1) as f32;
            let half = (width * (1.0 - t * 0.7) * 0.5).max(0.5);
            let (cx, cy) = (x + dx * length * t, y + dy * length * t);
            let reach = half.ceil() as i64;
            for side in -reach..=reach {
                let px = (cx - dy * side as f32).round() as i64;
                let py = (cy + dx * side as f32).round() as i64;
                // The tip catches the light and the root sits in the shade of the others.
                let lit = 0.78 + 0.34 * t;
                self.put(px, py, colour.map(|c| c * lit), 0.4 + 0.6 * t, 0.85);
            }
        }
    }

    /// A rounded stone, lit from the top left.
    fn stone(&mut self, x: f32, y: f32, rx: f32, ry: f32, colour: [f32; 3]) {
        let (ix, iy) = (rx.ceil() as i64 + 2, ry.ceil() as i64 + 2);
        for dy in -iy..=iy {
            for dx in -ix..=ix {
                let (ex, ey) = (dx as f32 / rx, dy as f32 / ry);
                let r = ex * ex + ey * ey;
                let (px, py) = (x as i64 + dx, y as i64 + dy);
                if r <= 1.0 {
                    let light = 1.0 - 0.28 * (ex + ey) - 0.12 * r;
                    self.put(px, py, colour.map(|c| c * light), 0.5 + 0.5 * (1.0 - r), 1.0);
                } else if r <= 1.6 && ex + ey > 0.3 {
                    self.put(px, py, colour.map(|c| c * 0.45), 0.2, 0.55);
                }
            }
        }
    }

    fn bytes(&self) -> Vec<u8> {
        self.rgb
            .iter()
            .flat_map(|c| c.map(|v| v.round().clamp(0.0, 255.0) as u8))
            .collect()
    }
}

/// Uniform value in `0..1` for item `i`, channel `k`.
fn roll(i: u32, k: u32, seed: u32) -> f32 {
    (px_hash(i, k, seed) & 0xFFFF) as f32 / 65_535.0
}

fn scaled(colour: [f32; 3], s: f32) -> [f32; 3] {
    colour.map(|c| c * s)
}

fn blades(canvas: &mut Canvas, count: u32, seed: u32, length: (f32, f32), colours: [[f32; 3]; 3]) {
    let size = canvas.size as f32;
    for i in 0..count {
        let colour = colours[(px_hash(i, 5, seed) % 3) as usize];
        canvas.stroke(
            roll(i, 0, seed) * size,
            roll(i, 1, seed) * size,
            roll(i, 2, seed) * std::f32::consts::TAU,
            length.0 + roll(i, 3, seed) * (length.1 - length.0),
            2.0 + roll(i, 4, seed) * 2.5,
            scaled(colour, 0.75 + roll(i, 6, seed) * 0.5),
        );
    }
}

fn stones(canvas: &mut Canvas, count: u32, seed: u32, radius: (f32, f32), colour: [f32; 3]) {
    let size = canvas.size as f32;
    for i in 0..count {
        // Many small ones and a few large ones.
        let t = roll(i, 2, seed);
        let r = radius.0 + t * t * t * (radius.1 - radius.0);
        canvas.stone(
            roll(i, 0, seed) * size,
            roll(i, 1, seed) * size,
            r,
            r * (0.6 + roll(i, 3, seed) * 0.4),
            scaled(colour, 0.75 + roll(i, 4, seed) * 0.5),
        );
    }
}

fn grass_canvas(size: u32) -> Canvas {
    let mut c = Canvas::new(size, |u, v, x, y| {
        let l = 70.0 + (fbm(u, v, 14, 3, 11) - 0.5) * 60.0 + grain(x, y, 12) * 10.0;
        ([l * 0.96, l, l * 0.86], 0.2)
    });
    let k = (size * size) as f32 / (1024.0 * 1024.0);
    blades(
        &mut c,
        (7000.0 * k) as u32,
        21,
        (14.0, 45.0),
        [[118.0, 134.0, 78.0], [84.0, 100.0, 58.0], [160.0, 152.0, 100.0]],
    );
    stones(&mut c, (120.0 * k) as u32, 22, (4.0, 16.0), [150.0, 130.0, 104.0]);
    c
}

fn dry_canvas(size: u32) -> Canvas {
    let mut c = Canvas::new(size, |u, v, x, y| {
        let l = 100.0 + (fbm(u, v, 11, 3, 31) - 0.5) * 55.0 + grain(x, y, 32) * 14.0;
        ([l, l * 0.93, l * 0.80], 0.2)
    });
    let k = (size * size) as f32 / (1024.0 * 1024.0);
    stones(&mut c, (260.0 * k) as u32, 42, (3.0, 20.0), [128.0, 110.0, 92.0]);
    blades(
        &mut c,
        (4200.0 * k) as u32,
        41,
        (22.0, 70.0),
        [[182.0, 164.0, 112.0], [142.0, 120.0, 80.0], [204.0, 190.0, 146.0]],
    );
    c
}

fn earth_canvas(size: u32) -> Canvas {
    let mut c = Canvas::new(size, |u, v, x, y| {
        let clods = fbm(u, v, 24, 3, 51) - 0.5;
        let fine = fbm(u, v, 160, 2, 52) - 0.5;
        // Lumps of 6 to 25 cm: what still reads from the car once the grain is under a pixel.
        let lump = fbm(u, v, 9, 2, 54) - 0.5;
        let l = 122.0 + lump * 70.0 + clods * 85.0 + fine * 40.0 + grain(x, y, 53) * 12.0;
        ([l * 1.08, l * 0.96, l * 0.82], 0.5 + clods + fine * 0.5 + lump * 0.6)
    });
    let k = (size * size) as f32 / (1024.0 * 1024.0);
    stones(&mut c, (1500.0 * k) as u32, 61, (2.0, 13.0), [172.0, 158.0, 138.0]);
    stones(&mut c, (110.0 * k) as u32, 62, (10.0, 30.0), [182.0, 172.0, 156.0]);
    c
}

fn rock_canvas(size: u32) -> Canvas {
    let mut c = Canvas::new(size, |u, v, x, y| {
        // Facets: two domain-warped noises whose level lines read as joints.
        let wu = u + (fbm(u, v, 6, 3, 71) - 0.5) * 0.16;
        let wv = v + (fbm(u, v, 6, 3, 72) - 0.5) * 0.16;
        let facet = noise(wu, wv, 9, 73);
        let joint = ((noise(wu, wv, 7, 74) - 0.5).abs() * 14.0).min(1.0);
        let joint_fine = ((noise(wu, wv, 23, 75) - 0.5).abs() * 9.0).min(1.0);
        let l = 118.0 + (facet - 0.5) * 80.0 + (fbm(u, v, 90, 3, 76) - 0.5) * 55.0
            + grain(x, y, 77) * 9.0;
        let l = l * (0.78 + 0.22 * joint) * (0.9 + 0.1 * joint_fine);
        ([l * 1.02, l, l * 0.96], facet * 0.6 + joint * 0.3 + joint_fine * 0.1)
    });
    let k = (size * size) as f32 / (1024.0 * 1024.0);
    // Loose gravel: this layer also covers the strip beside the asphalt.
    stones(&mut c, (900.0 * k) as u32, 81, (3.0, 18.0), [176.0, 170.0, 158.0]);
    stones(&mut c, (90.0 * k) as u32, 82, (14.0, 34.0), [160.0, 154.0, 142.0]);
    c
}

/// The four detail layers as PNG, painted once per process, and the normal map they share.
///
/// Each one is pulled towards neutral: the colour of a stretch is decided by the macro texture, and
/// the detail only says what it is made of.
pub(crate) fn detail_layers() -> Result<&'static ([Vec<u8>; 4], Vec<u8>)> {
    static LAYERS: OnceLock<Option<([Vec<u8>; 4], Vec<u8>)>> = OnceLock::new();
    LAYERS
        .get_or_init(|| paint_layers().ok())
        .as_ref()
        .ok_or_else(|| {
            crate::AcFormatsError::InvalidInput("the ground layers could not be painted".to_string())
        })
}

fn paint_layers() -> Result<([Vec<u8>; 4], Vec<u8>)> {
    let size = GROUND_LAYER_SIZE;
    let finish = |canvas: &Canvas| -> Result<Vec<u8>> {
        let mut rgb = canvas.bytes();
        neutralise_detail(&mut rgb, DETAIL_MEAN_SRGB, 0.5);
        // Held a little short of white: a layer that clips reads as glitter under the sun.
        for value in &mut rgb {
            let off = f32::from(*value) - DETAIL_MEAN_SRGB;
            let gain = if off > 0.0 { 0.9 } else { 1.0 };
            *value = (DETAIL_MEAN_SRGB + off * gain).round().clamp(0.0, 255.0) as u8;
        }
        encode_png(&rgb, size, size)
    };
    let earth = earth_canvas(size);
    let normal = encode_png(&normal_map(&earth.height, size, 5.0), size, size)?;
    Ok((
        [
            finish(&grass_canvas(size))?,
            finish(&dry_canvas(size))?,
            finish(&earth)?,
            finish(&rock_canvas(size))?,
        ],
        normal,
    ))
}

/// Detail layer and normal map of a steep face, as PNG.
pub(crate) struct BankTexture {
    pub(crate) detail: Vec<u8>,
    pub(crate) normal: Vec<u8>,
}

/// The earth face of a bank, painted once per process. A rock face takes the stone of the cuttings.
pub(crate) fn earth_bank_texture() -> Result<&'static BankTexture> {
    static BANK: OnceLock<Option<BankTexture>> = OnceLock::new();
    BANK.get_or_init(|| paint_earth_bank().ok())
        .as_ref()
        .ok_or_else(|| {
            crate::AcFormatsError::InvalidInput("the bank texture could not be painted".to_string())
        })
}

fn paint_earth_bank() -> Result<BankTexture> {
    let size = BANK_SIZE;
    // `v` runs down the face, so beds are bands of `v` warped a little along `u`.
    let beds = |u: f32, v: f32, seed: u32| {
        let warped = v + (fbm(u, v, 4, 3, seed) - 0.5) * 0.12;
        noise(0.5, warped, 17, seed + 1) - 0.5
    };
    let mut earth = Canvas::new(size, |u, v, x, y| {
        let clods = fbm(u, v, 20, 4, 91) - 0.5;
        let l = 112.0 + beds(u, v, 92) * 38.0 + clods * 70.0 + grain(x, y, 94) * 11.0;
        ([l * 1.10, l * 0.93, l * 0.74], 0.5 + clods)
    });
    stones(&mut earth, 1500, 95, (2.0, 20.0), [136.0, 120.0, 102.0]);
    // A detail layer: the colour of the face comes from the ground around it.
    let mut rgb = earth.bytes();
    neutralise_detail(&mut rgb, DETAIL_MEAN_SRGB, 0.4);
    Ok(BankTexture {
        detail: encode_png(&rgb, size, size)?,
        normal: encode_png(&normal_map(&earth.height, size, 4.0), size, size)?,
    })
}

/// Cells of the 3D grass atlas, in a single row: the layout the patch spawns everywhere grass.
pub const BLADE_CELLS: u32 = 16;
const BLADE_CELL_W: u32 = 64;
const BLADE_CELL_H: u32 = 128;

/// RGBA blade atlas of the 3D grass, `BLADE_CELLS` tufts side by side with their roots at the
/// bottom of the cell.
///
/// Red and blue stay at zero in every texel, transparent ones included: the patch reads such a
/// texel as "take the colour of the ground below, with this green as brightness", so the blades
/// always match the surface they grow from.
pub fn blade_atlas_png() -> Result<Vec<u8>> {
    let (w, h) = (BLADE_CELLS * BLADE_CELL_W, BLADE_CELL_H);
    let mut rgba = vec![0_u8; (w * h * 4) as usize];
    for texel in rgba.as_chunks_mut::<4>().0 {
        texel[1] = 170;
    }
    for cell in 0..BLADE_CELLS {
        for i in 0..11_u32 {
            let key = cell * 64 + i;
            let root = 14.0 + roll(key, 0, 201) * (BLADE_CELL_W - 28) as f32;
            let tall = (0.4 + roll(key, 1, 201) * 0.58) * BLADE_CELL_H as f32;
            let lean = (roll(key, 2, 201) - 0.5) * 34.0;
            let thick = 2.5 + roll(key, 3, 201) * 3.0;
            let shade = 0.82 + roll(key, 4, 201) * 0.3;
            let steps = tall as u32;
            for step in 0..steps {
                let t = step as f32 / steps as f32;
                let cx = root + lean * t * t;
                let half = (thick * (1.0 - t)).max(0.6) * 0.5;
                let y = BLADE_CELL_H - 1 - step;
                let from = (cx - half).floor().max(0.0) as u32;
                let to = ((cx + half).ceil() as u32).min(BLADE_CELL_W - 1);
                for x in from..=to {
                    let at = ((y * w + cell * BLADE_CELL_W + x) * 4) as usize;
                    // Darker at the root: the green channel is also the occlusion.
                    rgba[at + 1] = ((110.0 + 140.0 * t) * shade).min(255.0) as u8;
                    rgba[at + 3] = 255;
                }
            }
        }
    }
    crate::kn5::encode_rgba_png(w, h, &rgba)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(png: &[u8]) -> (u32, u32, Vec<u8>) {
        crate::dds::decode_image_rgba8(png).expect("png")
    }

    #[test]
    fn the_four_layers_are_neutral_distinct_and_repeat_without_a_seam() {
        let (layers, _) = detail_layers().expect("layers");
        for (a, layer) in layers.iter().enumerate() {
            let (w, h, rgba) = decode(layer);
            let lum = |x: u32, y: u32| f32::from(rgba[((y * w + x) * 4 + 1) as usize]);
            let mean = (0..h).flat_map(|y| (0..w).map(move |x| (x, y))).map(|(x, y)| lum(x, y)).sum::<f32>()
                / (w * h) as f32;
            assert!((160.0..200.0).contains(&mean), "layer {a} mean {mean}");
            // The step across the border is no bigger than the step between any two columns.
            let step = |x0: u32, x1: u32| (0..h).map(|y| (lum(x0, y) - lum(x1, y)).abs()).sum::<f32>() / h as f32;
            assert!(step(w - 1, 0) < step(w / 2 - 1, w / 2) * 1.6 + 3.0, "layer {a} has a seam");
            for other in layers.iter().skip(a + 1) {
                assert_ne!(layer, other);
            }
        }
    }

    #[test]
    fn the_blades_take_the_colour_of_the_ground() {
        let (w, h, rgba) = decode(&blade_atlas_png().expect("atlas"));
        assert_eq!((w, h), (1024, 128));
        assert!(rgba.as_chunks::<4>().0.iter().all(|p| p[0] == 0 && p[2] == 0 && p[1] > 0));
        let solid = rgba.as_chunks::<4>().0.iter().filter(|p| p[3] > 0).count();
        assert!(solid > 4000 && solid < (w * h) as usize / 2, "{solid} solid texels");
    }
}
