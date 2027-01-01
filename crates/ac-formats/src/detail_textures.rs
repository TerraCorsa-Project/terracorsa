// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Detail layers: the small tiled textures a multi-layer material repeats on top of its macro map.
//!
//! `ksMultilayer_fresnel_nm` draws a macro texture (an aerial photo, a tinted asphalt tile) and
//! blends up to four detail layers over it, each tiled by its own `multR..multA`. The macro says
//! what the surface looks like at distance; the detail is what the driver sees in the first metres,
//! where a photo pixel covers more ground than the windscreen fills.
//!
//! Everything painted here is generated in code, seamless by construction (the periodic noise of
//! [`crate::textures`] wraps at the tile border) and neutral, which is what a detail layer has to
//! be: it modulates the photo, so it carries structure and not a colour of its own.

use crate::photo_textures::encode_png;
use crate::textures::{fbm, grain, noise, px_hash};
use crate::Result;

/// Side of the detail layers the exporter ships: one texel covers about two millimetres of a
/// ground layer that repeats every two metres, and 1.5 mm of the asphalt grain.
pub const DETAIL_TEXTURE_SIZE: u32 = 1024;

/// Side of the ground layers made from a close-up photograph: the ground beside the road is what
/// the camera has nearest, and at this size it keeps a texel per millimetre.
pub const GROUND_DETAIL_TEXTURE_SIZE: u32 = 2048;

/// `.kn5` texture name of the asphalt aggregate grain (one texture on all four layers).
pub const ASPHALT_GRAIN_TEXTURE: &str = "asphalt_grain.png";
/// `.kn5` texture name of the asphalt aggregate normal map.
pub const ASPHALT_GRAIN_NORMAL_TEXTURE: &str = "asphalt_grain_normal.png";
/// `.kn5` texture name of the constant mask that selects the first detail layer everywhere.
pub const ASPHALT_DETAIL_MASK_TEXTURE: &str = "asphalt_mask.png";

/// Metres of carriageway the asphalt grain repeats over.
///
/// With the 8 m UV tile of the mesh and a [`DETAIL_TEXTURE_SIZE`] layer this is 1.46 mm per texel,
/// the size of the aggregate a surfacing layer carries.
pub const ASPHALT_DETAIL_PERIOD_M: f32 = 1.5;
/// Metres the asphalt normal repeats over: a little coarser than the colour so the highlight does
/// not line up with the grain texel by texel.
pub const ASPHALT_DETAIL_NORMAL_PERIOD_M: f32 = 1.2;

/// Mean sRGB of a neutral ground detail layer.
///
/// The layer multiplies the photo, so its mean is the brightness the surface keeps; the reference
/// ground details sit around 180 on 255 with a spread of 17-30.
pub const DETAIL_MEAN_SRGB: f32 = 180.0;

/// Relief of the aggregate under `(u, v)` of the asphalt grain, in `0..=1`.
fn aggregate_relief(u: f32, v: f32, x: u32, y: u32) -> f32 {
    // A chipping of 8-14 mm over a 1.5 m tile is five to nine texels across, so the grouping of
    // the chips is a noise of ~90 cells per tile and each chip keeps its own crown.
    let grouping = fbm(u, v, 90, 2, 7331) - 0.5;
    let cluster = noise(u, v, 220, 977) - 0.5;
    let binder = grain(x, y, 1013);
    let void = grain(x, y, 1171);
    (0.5 + grouping * 0.80 + cluster * 0.55 + binder * 0.45 + void * 0.22).clamp(0.0, 1.0)
}

/// Asphalt aggregate grain: a neutral grey sheet of chips and binder for the detail layers of the
/// carriageway.
///
/// It carries no repair patch, tar snake or tone of its own: those are the job of the macro tile
/// and of the decals laid over it, and repeating them every 1.5 m would read as a pattern.
pub fn asphalt_grain_png(size: u32) -> Result<Vec<u8>> {
    let size = size.max(8);
    let mut rgb = Vec::with_capacity((size * size * 3) as usize);
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let relief = aggregate_relief(u, v, x, y) - 0.5;
            // 118 on 255 with a spread of a dozen levels: the layer has to modulate the tone of the
            // stretch, not paint one.
            let lum = 118.0 + relief * 22.0;
            rgb.push((lum + 2.0).clamp(0.0, 255.0) as u8);
            rgb.push((lum + 1.0).clamp(0.0, 255.0) as u8);
            rgb.push(lum.clamp(0.0, 255.0) as u8);
        }
    }
    encode_png(&rgb, size, size)
}

/// Normal map of the asphalt aggregate, in the DirectX handedness the multi-layer shaders expect.
///
/// The slopes are gentle: a detail normal of a carriageway breaks the sun into chips, it does not
/// turn the road into gravel.
pub fn asphalt_grain_normal_png(size: u32) -> Result<Vec<u8>> {
    let size = size.max(8);
    let mut heights = vec![0.0_f32; (size * size) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            heights[(y * size + x) as usize] = aggregate_relief(u, v, x, y);
        }
    }
    let rgb = normal_map(&heights, size, 2.8);
    encode_png(&rgb, size, size)
}

/// Constant mask of a single-layer multi-layer material: `(255, 0, 0, 0)` in every texel.
///
/// The asphalt has one detail layer on all four samplers, so any constant mask that selects the
/// first channel does; 16x16 is the size the surface materials of the reference use.
pub fn constant_detail_mask_png() -> Result<Vec<u8>> {
    let mut rgba = Vec::with_capacity(16 * 16 * 4);
    for _ in 0..16 * 16 {
        rgba.extend_from_slice(&[255, 0, 0, 0]);
    }
    crate::kn5::encode_rgba_png(16, 16, &rgba)
}

/// Turns a height field into a tangent-space normal map of `size × size`.
///
/// `strength` scales the slopes: the gradients are central differences over the texel grid, so the
/// height has to be compared with the relief a texel covers.
pub(crate) fn normal_map(heights: &[f32], size: u32, strength: f32) -> Vec<u8> {
    let size_i = i64::from(size);
    let mut rgb = vec![0_u8; (size * size * 3) as usize];
    for y in 0..size {
        for x in 0..size {
            let height = |dx: i64, dy: i64| -> f32 {
                let xx = (i64::from(x) + dx).rem_euclid(size_i) as u32;
                let yy = (i64::from(y) + dy).rem_euclid(size_i) as u32;
                heights[(yy * size + xx) as usize]
            };
            let dx = (height(1, 0) - height(-1, 0)) * 0.5 * strength;
            // DirectX: the green channel runs the other way than the row index.
            let dy = -(height(0, 1) - height(0, -1)) * 0.5 * strength;
            let len = (dx * dx + dy * dy + 1.0).sqrt();
            let idx = ((y * size + x) * 3) as usize;
            rgb[idx] = ((dx / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
            rgb[idx + 1] = ((dy / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
            rgb[idx + 2] = ((1.0 / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
        }
    }
    rgb
}

/// Pulls a detail layer towards neutral grey and puts its mean on `target_mean`.
///
/// A photographic detail carries the colour of the surface it was shot on, and a layer that tints
/// every texel of the ground would fight the aerial photo that is supposed to decide the look.
/// `chroma` is the fraction of the deviation from the luminance that survives: 1 keeps the photo's
/// colour, 0 makes it grey.
pub fn neutralise_detail(rgb: &mut [u8], target_mean: f32, chroma: f32) {
    if rgb.len() < 3 {
        return;
    }
    let chroma = chroma.clamp(0.0, 1.0);
    for px in rgb.as_chunks_mut::<3>().0 {
        let lum = 0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]);
        for channel in px.iter_mut() {
            let value = f32::from(*channel);
            *channel = (lum + (value - lum) * chroma).round().clamp(0.0, 255.0) as u8;
        }
    }
    let sum: f64 = rgb.iter().map(|&v| f64::from(v)).sum();
    let mean = sum / rgb.len() as f64;
    if mean <= 1.0 || target_mean <= 0.0 {
        return;
    }
    let scale = f64::from(target_mean) / mean;
    for value in rgb.iter_mut() {
        *value = (f64::from(*value) * scale).round().clamp(0.0, 255.0) as u8;
    }
}

/// Makes an RGB image tile: the borders of the result carry the same values on both sides.
///
/// A photograph taken for a decal has no reason to wrap, and a detail layer that repeats every two
/// metres shows its seam as a line across the ground. The cross-fade of the classic "make
/// seamless" filter takes the value of each border pixel from the centre of the picture and the
/// value of each centre pixel from itself, so the opposite borders meet and the blend hides the
/// transition over half the tile.
pub fn make_tileable_rgb(rgb: &mut [u8], width: u32, height: u32) {
    if width < 4 || height < 4 || rgb.len() < (width * height * 3) as usize {
        return;
    }
    let source = rgb.to_vec();
    let sample = |x: u32, y: u32, channel: usize| -> f32 {
        let idx = ((y % height) * width + (x % width)) as usize * 3 + channel;
        f32::from(source[idx])
    };
    for y in 0..height {
        // Triangular window: 1 in the centre of the tile, 0 on its borders.
        let ty = 1.0 - ((2.0 * (y as f32 + 0.5) / height as f32) - 1.0).abs();
        for x in 0..width {
            let tx = 1.0 - ((2.0 * (x as f32 + 0.5) / width as f32) - 1.0).abs();
            let weight = (tx * ty).clamp(0.0, 1.0);
            let shifted_x = (x + width / 2) % width;
            let shifted_y = (y + height / 2) % height;
            let idx = ((y * width + x) * 3) as usize;
            for channel in 0..3 {
                let own = f32::from(source[idx + channel]);
                let shifted = sample(shifted_x, shifted_y, channel);
                rgb[idx + channel] =
                    (own * weight + shifted * (1.0 - weight)).round().clamp(0.0, 255.0) as u8;
            }
        }
    }
}

/// Per-tile factor that keeps the detail periods of neighbouring ground tiles apart.
///
/// The same four layers at the same period on every tile line up into a grid the eye picks up from
/// the car; shifting each tile's period a little breaks it without needing another texture. The
/// value is a hash of the tile and the layer, so a stage always comes out the same.
pub(crate) fn tile_period_factor(cell_x: i32, cell_z: i32, layer: usize) -> f64 {
    let hash = px_hash(cell_x as u32, cell_z as u32, 4999 + layer as u32);
    // 0.90, 0.95, 1.00, 1.05 or 1.10.
    0.90 + f64::from(hash % 5) * 0.05
}

