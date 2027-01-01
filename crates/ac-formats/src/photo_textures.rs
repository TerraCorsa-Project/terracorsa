// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Photographic surface textures for the `.kn5` writer.
//!
//! The images never live in this repository: the caller hands in the bytes it read from the
//! user cache. This module decodes them, fits them to a texel budget, re-encodes them as PNG
//! (what Assetto Corsa loads inside a `.kn5`) and upgrades the material to `ksPerPixelNM`
//! when a normal map comes along.

use std::io::Cursor;

use serde::{Deserialize, Serialize};

use crate::kn5::{Kn5Scene, Kn5Texture};
use crate::textures::{
    facade_window_overlay, FACADE_SHUTTER_U, FACADE_WINDOW_U, FACADE_WINDOW_V,
};
use crate::{AcFormatsError, Result};

/// Longest edge of the PNGs embedded in the `.kn5`.
///
/// 512 px keeps a full track with a dozen photo surfaces well under the size of a handful of
/// procedural PNGs while the material still reads as a photograph from the car.
pub const PHOTO_TEXTURE_SIZE: u32 = 512;

/// Longest edge of the carriageway's own photo tile, which is the macro layer of the asphalt.
///
/// The road is looked at from a metre and a half at up to 200 km/h, and an 8 m tile at 512 px
/// covers 1.6 cm per texel: twice as coarse as the reference track and coarser than the 512 px
/// aggregate the pipeline already paints. The CC0 source is a 1024 px photograph, so this costs a
/// resize less than it saves.
pub const ASPHALT_TONE_TEXTURE_SIZE: u32 = 1024;

/// Number of quantized asphalt tones derived from the aerial orthophoto.
pub const ASPHALT_TONE_COUNT: usize = 5;

/// Representative RGB tints for the 5 quantized asphalt tones, from fresh dark blacktop (`0`)
/// to pale weathered asphalt (`4`).
///
/// Every one lands inside [`crate::ASPHALT_ALBEDO_MIN_LINEAR`]`..=`[`crate::ASPHALT_ALBEDO_MAX_LINEAR`]
/// (0.120 / 0.128 / 0.139 / 0.157 / 0.175 linear, sRGB 97-118). The old set ran from 0.038 to
/// 0.196: the two dark tones were blacker than tar and the two pale ones were already in the
/// concrete range, which is why one stretch of photo could come out grey-white in the sun.
pub const ASPHALT_TONE_TINTS: [[u8; 3]; ASPHALT_TONE_COUNT] = [
    [98, 98, 100],
    [103, 103, 102],
    [109, 108, 105],
    [114, 113, 109],
    [119, 117, 112],
];

/// `.kn5` material name for a quantized asphalt tone (`0..=4`).
pub fn asphalt_tone_material_name(tone: u8) -> &'static str {
    match tone.min(4) {
        0 => "mat_asphalt_t0",
        1 => "mat_asphalt_t1",
        2 => "mat_asphalt_t2",
        3 => "mat_asphalt_t3",
        _ => "mat_asphalt_t4",
    }
}

/// `.kn5` diffuse texture name for a quantized asphalt tone (`0..=4`).
pub fn asphalt_tone_texture_name(tone: u8) -> &'static str {
    match tone.min(4) {
        0 => "asphalt_t0.png",
        1 => "asphalt_t1.png",
        2 => "asphalt_t2.png",
        3 => "asphalt_t3.png",
        _ => "asphalt_t4.png",
    }
}

/// Parses a quantized asphalt tone index (`0..=4`) from a `.kn5` material name.
pub fn parse_asphalt_tone_material(name: &str) -> Option<u8> {
    let suffix = name.strip_prefix("mat_asphalt_t")?;
    let idx: u8 = suffix.parse().ok()?;
    (idx < ASPHALT_TONE_COUNT as u8).then_some(idx)
}

/// Normalizes an asphalt photograph so its mean linear albedo lands on `target_linear`, keeping
/// every local variation (aggregate grain, tar patches, cracks) untouched.
///
/// The CC0 source photographs are not calibrated to anything: the shipped asphalt photo measures
/// 0.050 linear, a blacktop blacker than any road, so the game got a flat dark sheet instead of
/// asphalt. Scaling in linear light — channel by channel, not by a flat brightness offset — puts
/// the mean on the band the material expects while the contrast inside the tile survives.
pub(crate) fn calibrate_asphalt_albedo(rgb: &mut [u8], target_linear: f32) {
    if rgb.len() < 3 || target_linear <= 0.0 {
        return;
    }
    let to_linear = |v: u8| {
        let s = f32::from(v) / 255.0;
        if s <= 0.040_45 {
            s / 12.92
        } else {
            ((s + 0.055) / 1.055).powf(2.4)
        }
    };
    let to_srgb = |v: f32| {
        let v = v.clamp(0.0, 1.0);
        let s = if v <= 0.003_130_8 {
            12.92 * v
        } else {
            1.055 * v.powf(1.0 / 2.4) - 0.055
        };
        (s * 255.0).round().clamp(0.0, 255.0) as u8
    };

    let mut sum = 0.0_f64;
    for px in rgb.as_chunks::<3>().0 {
        sum += 0.299 * f64::from(to_linear(px[0]))
            + 0.587 * f64::from(to_linear(px[1]))
            + 0.114 * f64::from(to_linear(px[2]));
    }
    let mean = (sum / rgb.len().div_ceil(3) as f64) as f32;
    if mean <= 1e-6 {
        return;
    }
    let scale = target_linear / mean;
    for px in rgb.as_chunks_mut::<3>().0 {
        for channel in px.iter_mut() {
            *channel = to_srgb(to_linear(*channel) * scale);
        }
    }
}

/// Tints an RGB8 asphalt photograph towards `tint_rgb` while preserving aggregate grain,
/// tar patches, cracks, and subtle local colour variation.
pub(crate) fn tint_asphalt_rgb(rgb: &mut [u8], tint_rgb: [u8; 3]) {
    if rgb.len() < 3 {
        return;
    }
    let mut sum = 0.0_f64;
    let mut count = 0_usize;
    for px in rgb.as_chunks::<3>().0 {
        sum += 0.299 * f64::from(px[0]) + 0.587 * f64::from(px[1]) + 0.114 * f64::from(px[2]);
        count += 1;
    }
    let mean_lum = (sum / count.max(1) as f64).max(16.0) as f32;
    let tr = f32::from(tint_rgb[0]);
    let tg = f32::from(tint_rgb[1]);
    let tb = f32::from(tint_rgb[2]);
    for px in rgb.as_chunks_mut::<3>().0 {
        let r = f32::from(px[0]);
        let g = f32::from(px[1]);
        let b = f32::from(px[2]);
        let lum = 0.299 * r + 0.587 * g + 0.114 * b;
        let rel = (lum / mean_lum).clamp(0.25, 1.85);
        px[0] = (tr * rel + (r - lum) * 0.4).clamp(0.0, 255.0) as u8;
        px[1] = (tg * rel + (g - lum) * 0.4).clamp(0.0, 255.0) as u8;
        px[2] = (tb * rel + (b - lum) * 0.4).clamp(0.0, 255.0) as u8;
    }
}

/// Color bytes and, optionally, normal bytes of one surface.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhotoTextureInput {
    /// `.kn5` texture name the material binds (`asphalt.png`, `roof.png`, ...).
    pub texture_name: String,
    /// Raw JPEG or PNG bytes of the color map.
    pub color: Vec<u8>,
    /// Raw JPEG or PNG bytes of the DirectX normal map.
    pub normal: Option<Vec<u8>>,
    /// Raw JPEG or PNG bytes of a detail composed into the colour map instead of being
    /// written as a texture of its own: the wooden shutters of the facade.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<Vec<u8>>,
}

/// What [`apply_photo_textures`] actually replaced.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PhotoTextureReport {
    /// Texture names that now carry a photograph.
    pub applied: Vec<String>,
    /// Texture names that also got a `txNormal` mapping.
    pub with_normal: Vec<String>,
}

/// `.kn5` texture name of a manifest surface key.
pub fn photo_texture_name(surface_key: &str) -> Option<&'static str> {
    Some(match surface_key {
        "asphalt" => "asphalt.png",
        "asphalt_worn" => "asphalt_worn.png",
        "dirt" => "dirt.png",
        "gravel" => "gravel.png",
        "facade" => "facade.png",
        "roof" => "roof.png",
        "concrete" => "concrete.png",
        "grass" => "grass.png",
        "rock" => "rock.png",
        "ground_dirt" => "ground_dirt.png",
        "ground_rock" => "ground_rock.png",
        _ => return None,
    })
}

/// Longest edge a photo texture is fitted to: the carriageway keeps its own, finer tile because
/// it is the surface the driver looks at from a metre and a half.
fn photo_texture_size(texture_name: &str) -> u32 {
    match texture_name {
        "asphalt.png" | "asphalt_worn.png" => ASPHALT_TONE_TEXTURE_SIZE,
        _ => PHOTO_TEXTURE_SIZE,
    }
}

/// Normal-map texture name derived from a color texture name: `asphalt.png` →
/// `asphalt_normal.png`.
pub fn normal_texture_name(texture_name: &str) -> String {
    let stem = texture_name
        .strip_suffix(".png")
        .unwrap_or(texture_name);
    format!("{stem}_normal.png")
}

/// Replaces every texture in `scene` whose name matches an input and upgrades the materials
/// that bind it.
///
/// Textures the scene does not bind are skipped, so the caller can hand the whole cache to
/// every chunk and a chunk that only paints grass never pays for the asphalt decode.
pub fn apply_photo_textures(
    scene: &mut Kn5Scene,
    photos: &[PhotoTextureInput],
) -> Result<PhotoTextureReport> {
    let mut report = PhotoTextureReport::default();
    for photo in photos {
        let bound = scene.materials.iter().any(|material| {
            material
                .texture_mappings
                .iter()
                .any(|mapping| mapping.texture_name == photo.texture_name)
        });
        let Some(index) = scene
            .textures
            .iter()
            .position(|texture| texture.name == photo.texture_name)
        else {
            continue;
        };
        if !bound {
            continue;
        }

        let color = decode_image(&photo.color)?;
        let mut color = resize_to_budget(color, photo_texture_size(&photo.texture_name));
        if photo.texture_name == "facade.png" {
            match &photo.detail {
                Some(detail) => {
                    let shutter = decode_image(detail)?;
                    let shutter = resize_to_budget(shutter, PHOTO_TEXTURE_SIZE);
                    composite_photo_window(&mut color, &shutter);
                }
                None => composite_facade_window(&mut color),
            }
        }
        // Asphalt photographs are not calibrated: the CC0 source arrives at 0.05 linear, which
        // paints the road as tar. Bring the carriageway and its worn variant into the asphalt
        // band before the texture binds, so both the plain path and the tones downstream start
        // from a surface that reflects the light it should.
        if photo.texture_name == "asphalt.png" {
            crate::photo_textures::calibrate_asphalt_albedo(
                &mut color.rgb,
                crate::ASPHALT_MID_ALBEDO_LINEAR,
            );
        } else if photo.texture_name == "asphalt_worn.png" {
            crate::photo_textures::calibrate_asphalt_albedo(
                &mut color.rgb,
                crate::ASPHALT_WORN_MID_ALBEDO_LINEAR,
            );
        }
        scene.textures[index].data = encode_png(&color.rgb, color.width, color.height)?;
        scene.textures[index].active = true;
        report.applied.push(photo.texture_name.clone());

        if let Some(normal_bytes) = &photo.normal {
            let normal = decode_image(normal_bytes)?;
            let mut normal = resize_to_budget(normal, photo_texture_size(&photo.texture_name));
            renormalize(&mut normal.rgb);

            let normal_name = normal_texture_name(&photo.texture_name);
            let data = encode_png(&normal.rgb, normal.width, normal.height)?;
            match scene
                .textures
                .iter_mut()
                .find(|texture| texture.name == normal_name)
            {
                Some(texture) => {
                    texture.active = true;
                    texture.data = data;
                }
                None => scene
                    .textures
                    .push(Kn5Texture::new(normal_name.clone(), data)),
            }

            for material in &mut scene.materials {
                let binds = material
                    .texture_mappings
                    .iter()
                    .any(|mapping| mapping.texture_name == photo.texture_name);
                if binds {
                    *material = material.clone().with_normal_map(normal_name.clone());
                }
            }
            report.with_normal.push(photo.texture_name.clone());
        }
    }
    Ok(report)
}

pub(crate) struct DecodedImage {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) rgb: Vec<u8>,
}

pub(crate) fn decode_image(bytes: &[u8]) -> Result<DecodedImage> {
    if bytes.starts_with(&[0x89, b'P', b'N', b'G']) {
        decode_png(bytes)
    } else if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        decode_jpeg(bytes)
    } else {
        Err(AcFormatsError::Png(
            "photo texture is neither PNG nor JPEG".to_string(),
        ))
    }
}

fn decode_png(bytes: &[u8]) -> Result<DecodedImage> {
    let decoder = png::Decoder::new(Cursor::new(bytes));
    let mut reader = decoder
        .read_info()
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader
        .next_frame(&mut buffer)
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let data = &buffer[..info.buffer_size()];
    let (width, height) = (info.width, info.height);
    let rgb = match info.color_type {
        png::ColorType::Rgb => data.to_vec(),
        png::ColorType::Rgba => data
            .as_chunks::<4>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[1], px[2]])
            .collect(),
        png::ColorType::Grayscale => data.iter().flat_map(|&g| [g, g, g]).collect(),
        png::ColorType::GrayscaleAlpha => data
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[0], px[0]])
            .collect(),
        other => {
            return Err(AcFormatsError::Png(format!(
                "unsupported PNG color type {other:?}"
            )))
        }
    };
    Ok(DecodedImage {
        width,
        height,
        rgb,
    })
}

fn decode_jpeg(bytes: &[u8]) -> Result<DecodedImage> {
    let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(bytes));
    let pixels = decoder
        .decode()
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let info = decoder
        .info()
        .ok_or_else(|| AcFormatsError::Png("JPEG without frame header".to_string()))?;
    let rgb = match info.pixel_format {
        jpeg_decoder::PixelFormat::L8 => pixels.iter().flat_map(|&g| [g, g, g]).collect(),
        jpeg_decoder::PixelFormat::RGB24 => pixels,
        other => {
            return Err(AcFormatsError::Png(format!(
                "unsupported JPEG pixel format {other:?}"
            )))
        }
    };
    Ok(DecodedImage {
        width: u32::from(info.width),
        height: u32::from(info.height),
        rgb,
    })
}

pub(crate) fn resize_to_budget(image: DecodedImage, max_edge: u32) -> DecodedImage {
    if image.width <= max_edge && image.height <= max_edge {
        return image;
    }
    let scale = f64::from(max_edge) / f64::from(image.width.max(image.height));
    let width = ((f64::from(image.width) * scale).round() as u32).max(1);
    let height = ((f64::from(image.height) * scale).round() as u32).max(1);
    let rgb = area_resample(
        &image.rgb,
        image.width,
        image.height,
        width,
        height,
    );
    DecodedImage { width, height, rgb }
}

/// Box-filter downscale: every destination pixel averages the source pixels it covers.
fn area_resample(rgb: &[u8], src_w: u32, src_h: u32, dst_w: u32, dst_h: u32) -> Vec<u8> {
    let mut out = vec![0_u8; (dst_w * dst_h * 3) as usize];
    for y in 0..dst_h {
        let y0 = (y * src_h / dst_h).min(src_h - 1);
        let y1 = (((y + 1) * src_h) / dst_h).max(y0 + 1).min(src_h);
        for x in 0..dst_w {
            let x0 = (x * src_w / dst_w).min(src_w - 1);
            let x1 = (((x + 1) * src_w) / dst_w).max(x0 + 1).min(src_w);
            let mut sum = [0_u32; 3];
            let mut count = 0_u32;
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let base = ((sy * src_w + sx) * 3) as usize;
                    for channel in 0..3 {
                        sum[channel] += u32::from(rgb[base + channel]);
                    }
                    count += 1;
                }
            }
            let dest = ((y * dst_w + x) * 3) as usize;
            for channel in 0..3 {
                out[dest + channel] = (sum[channel] / count.max(1)) as u8;
            }
        }
    }
    out
}

/// Draws the procedural window, shutters, lintel and sill over a photographic facade.
fn composite_facade_window(image: &mut DecodedImage) {
    if image.width != image.height || image.width < 64 {
        return;
    }
    let overlay = facade_window_overlay(image.width);
    for (dst, src) in image
        .rgb
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .zip(overlay.as_chunks::<4>().0)
    {
        if src[3] != 0 {
            dst.copy_from_slice(&src[0..3]);
        }
    }
}

/// Composes the window over a photographic facade from photographs only.
///
/// The opening is the wall's own plaster seen through a dark recess, the reveal, sill and
/// lintel are the wall's pixels shaded as stone, and both leaves of the shutter keep the wood
/// of the detail map instead of the flat brown the procedural material painted.
fn composite_photo_window(image: &mut DecodedImage, shutter: &DecodedImage) {
    if image.width != image.height || image.width < 64 {
        return;
    }
    if shutter.width == 0 || shutter.height == 0 || shutter.rgb.len() < 3 {
        return;
    }
    let size = image.width;
    let (win_u0, win_u1) = FACADE_WINDOW_U;
    let (win_v0, win_v1) = FACADE_WINDOW_V;
    let wall = image.rgb.clone();
    let sample = |x: f32, y: f32| -> [f32; 3] {
        let sx = (x * (shutter.width - 1) as f32).clamp(0.0, (shutter.width - 1) as f32) as u32;
        let sy = (y * (shutter.height - 1) as f32).clamp(0.0, (shutter.height - 1) as f32) as u32;
        let base = ((sy * shutter.width + sx) * 3) as usize;
        [
            f32::from(shutter.rgb[base]),
            f32::from(shutter.rgb[base + 1]),
            f32::from(shutter.rgb[base + 2]),
        ]
    };

    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let idx = ((y * size + x) * 3) as usize;
            let wall_px = [
                f32::from(wall[idx]),
                f32::from(wall[idx + 1]),
                f32::from(wall[idx + 2]),
            ];
            let in_window = (win_u0..win_u1).contains(&u) && (win_v0..win_v1).contains(&v);
            let in_reveal = ((win_u0 - 0.014)..(win_u1 + 0.014)).contains(&u)
                && ((win_v0 - 0.014)..(win_v1 + 0.014)).contains(&v)
                && !in_window;
            let in_sill = ((win_u0 - 0.045)..(win_u1 + 0.045)).contains(&u)
                && ((win_v0 - 0.040)..(win_v0 - 0.014)).contains(&v);
            let in_lintel = ((win_u0 - 0.035)..(win_u1 + 0.035)).contains(&u)
                && ((win_v1 + 0.014)..(win_v1 + 0.050)).contains(&v);
            let leaf = FACADE_SHUTTER_U
                .iter()
                .position(|(u0, u1)| (*u0..*u1).contains(&u))
                .filter(|_| (win_v0 - 0.01..win_v1 + 0.01).contains(&v));
            let leaf_shadow = !in_window
                && !in_reveal
                && !in_sill
                && !in_lintel
                && (win_v0 - 0.012..win_v1 + 0.012).contains(&v)
                && FACADE_SHUTTER_U.iter().any(|(u0, u1)| {
                    (*u0 - 0.009..*u0).contains(&u) || (*u1..*u1 + 0.009).contains(&u)
                });

            let rgb = if let Some(leaf) = leaf {
                let (u0, u1) = FACADE_SHUTTER_U[leaf];
                let local_u = ((u - u0) / (u1 - u0)).clamp(0.0, 1.0);
                let local_v = ((v - (win_v0 - 0.01)) / ((win_v1 + 0.01) - (win_v0 - 0.01)))
                    .clamp(0.0, 1.0);
                // One crop per leaf keeps the planks vertical and the two leaves different.
                let src_u = 0.06 + leaf as f32 * 0.48 + local_u * 0.42;
                let wood = sample(src_u, local_v);
                let edge = (local_v.min(1.0 - local_v) * 14.0).clamp(0.0, 1.0);
                let shade = 0.72 + 0.22 * edge;
                [wood[0] * shade, wood[1] * shade, wood[2] * shade]
            } else if in_window {
                let un = (u - win_u0) / (win_u1 - win_u0);
                let vn = (v - win_v0) / (win_v1 - win_v0);
                // Frame and muntins are the shutter's own wood in shadow, so the opening reads
                // as joinery instead of a hole.
                let frame = 0.010 / (win_u1 - win_u0);
                let edge = un.min(1.0 - un).min(vn.min(1.0 - vn));
                let muntin = (un - 0.5).abs() * (win_u1 - win_u0) < 0.004
                    || (vn - 0.5).abs() * (win_v1 - win_v0) < 0.004;
                if edge < frame || muntin {
                    let wood = sample(0.55, 0.30);
                    let shade = if edge < frame * 0.55 { 0.42 } else { 0.55 };
                    [wood[0] * shade, wood[1] * shade, wood[2] * shade]
                } else {
                    let glass = 0.22 + 0.12 * (1.0 - vn);
                    let sheen = (1.0 - ((un * 0.7 + (1.0 - vn) * 0.3) - 0.4).abs() / 0.22).max(0.0);
                    let gain = 20.0 * sheen * sheen;
                    [
                        wall_px[0] * glass + 4.0 + gain,
                        wall_px[1] * glass + 9.0 + gain,
                        wall_px[2] * glass + 24.0 + gain,
                    ]
                }
            } else if in_reveal {
                [
                    wall_px[0] * 1.14 + 6.0,
                    wall_px[1] * 1.10 + 5.0,
                    wall_px[2] * 1.02 + 3.0,
                ]
            } else if in_sill {
                let shade = if v < win_v0 - 0.032 { 1.18 } else { 0.74 };
                [wall_px[0] * shade, wall_px[1] * shade, wall_px[2] * shade]
            } else if in_lintel {
                let shade = if v > win_v1 + 0.040 { 0.78 } else { 1.06 };
                [wall_px[0] * shade, wall_px[1] * shade, wall_px[2] * shade]
            } else if leaf_shadow {
                [wall_px[0] * 0.78, wall_px[1] * 0.78, wall_px[2] * 0.78]
            } else {
                continue;
            };
            for (dst, value) in image.rgb[idx..idx + 3].iter_mut().zip(rgb) {
                *dst = value.clamp(0.0, 255.0) as u8;
            }
        }
    }
}

/// Re-normalizes the vectors of a resized normal map so the shading stays unit length.
pub(crate) fn renormalize(rgb: &mut [u8]) {
    for px in rgb.as_chunks_mut::<3>().0 {
        let x = f32::from(px[0]) / 127.5 - 1.0;
        let y = f32::from(px[1]) / 127.5 - 1.0;
        let z = f32::from(px[2]) / 127.5 - 1.0;
        let len = (x * x + y * y + z * z).sqrt();
        if len > 1e-6 {
            for (channel, value) in [x, y, z].iter().enumerate() {
                px[channel] = (((value / len) * 0.5 + 0.5) * 255.0).round() as u8;
            }
        }
    }
}

pub(crate) fn encode_png(rgb: &[u8], width: u32, height: u32) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|error| AcFormatsError::Png(error.to_string()))?;
        writer
            .write_image_data(rgb)
            .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kn5::{default_material_index, Kn5Mesh, Kn5Node, Kn5Vertex, Transform4x4};

    fn solid_png(size: u32, rgb: [u8; 3]) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, size, size);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().unwrap();
            let px = [rgb[0], rgb[1], rgb[2]];
            let data: Vec<u8> = (0..size * size).flat_map(|_| px).collect();
            writer.write_image_data(&data).unwrap();
        }
        out
    }

    fn tiny_png(rgb: [u8; 3]) -> Vec<u8> {
        solid_png(2, rgb)
    }

    fn scene_with_material(material: &str) -> Kn5Scene {
        let mut scene = Kn5Scene::with_default_assets().unwrap();
        let mesh = Kn5Mesh::visual(
            "SURFACE_0",
            vec![
                Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                Kn5Vertex::new([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            ],
            vec![0, 1, 2],
            default_material_index(material),
        );
        scene.root = Kn5Node::dummy(
            "Root",
            Transform4x4::identity(),
            vec![Kn5Node::Mesh(mesh)],
        );
        scene
    }

    fn scene_with_asphalt() -> Kn5Scene {
        scene_with_material("mat_asphalt")
    }

    #[test]
    fn a_photo_replaces_the_procedural_texture_and_binds_the_normal_map() {
        let mut scene = scene_with_asphalt();
        let before = scene
            .textures
            .iter()
            .find(|texture| texture.name == "asphalt.png")
            .unwrap()
            .data
            .clone();
        let photos = vec![PhotoTextureInput {
            texture_name: "asphalt.png".to_string(),
            color: tiny_png([200, 30, 10]),
            normal: Some(tiny_png([128, 128, 255])),
            detail: None,
        }];

        let report = apply_photo_textures(&mut scene, &photos).unwrap();

        assert_eq!(report.applied, vec!["asphalt.png".to_string()]);
        assert_eq!(report.with_normal, vec!["asphalt.png".to_string()]);
        let texture = scene
            .textures
            .iter()
            .find(|texture| texture.name == "asphalt.png")
            .unwrap();
        assert_ne!(texture.data, before);
        let decoded = decode_image(&texture.data).unwrap();
        assert_eq!((decoded.width, decoded.height), (2, 2));
        // The asphalt photograph is normalized onto the carriageway's albedo band on the way in:
        // the flat [200, 30, 10] input is a saturated red that no asphalt has, and what ships is
        // that colour moved onto the band's mean linear reflectance, not the raw bytes.
        let mean_albedo = crate::linear_alb_of_srgb([
            ((decoded.rgb[0] as f32 + decoded.rgb[3] as f32 + decoded.rgb[6] as f32
                + decoded.rgb[9] as f32)
                / 4.0) as u8,
            ((decoded.rgb[1] as f32 + decoded.rgb[4] as f32 + decoded.rgb[7] as f32
                + decoded.rgb[10] as f32)
                / 4.0) as u8,
            ((decoded.rgb[2] as f32 + decoded.rgb[5] as f32 + decoded.rgb[8] as f32
                + decoded.rgb[11] as f32)
                / 4.0) as u8,
        ]);
        assert!(
            (crate::ASPHALT_ALBEDO_MIN_LINEAR
                ..=crate::ASPHALT_ALBEDO_MAX_LINEAR)
                .contains(&mean_albedo),
            "la foto tiene que quedar en la banda del asfalto, y da {mean_albedo:.3}"
        );
        assert!(scene
            .textures
            .iter()
            .any(|texture| texture.name == "asphalt_normal.png"));

        let material = scene
            .materials
            .iter()
            .find(|material| material.name == "mat_asphalt")
            .unwrap();
        assert_eq!(material.shader, "ksPerPixelNM");
        let normal = material
            .texture_mappings
            .iter()
            .find(|mapping| mapping.name == "txNormal")
            .unwrap();
        assert_eq!(normal.slot, 1);
        assert_eq!(normal.texture_name, "asphalt_normal.png");
        assert!(material
            .texture_mappings
            .iter()
            .any(|mapping| mapping.name == "txDiffuse" && mapping.texture_name == "asphalt.png"));
    }

    #[test]
    fn without_photos_the_photo_pass_leaves_the_carriageway_alone() {
        let mut scene = scene_with_asphalt();
        let before = scene
            .materials
            .iter()
            .find(|material| material.name == "mat_asphalt")
            .cloned()
            .expect("mat_asphalt");
        let report = apply_photo_textures(&mut scene, &[]).unwrap();
        assert_eq!(report, PhotoTextureReport::default());
        let material = scene
            .materials
            .iter()
            .find(|material| material.name == "mat_asphalt")
            .unwrap();
        assert_eq!(material.shader, before.shader);
        // The carriageway carries the relief painted from its own mix, not a photograph; what the
        // photo pass must not do is swap in a normal map of its own when there is no photo.
        assert!(material
            .texture_mappings
            .iter()
            .any(|mapping| mapping.name == "txNormal"
                && mapping.texture_name == "asphalt_normal.png"));
        assert_eq!(
            material.texture_mappings.len(),
            before.texture_mappings.len(),
            "the photo pass added or dropped a texture slot"
        );
    }

    #[test]
    fn textures_the_scene_does_not_bind_are_skipped() {
        let mut scene = scene_with_asphalt();
        // The exporter prunes the default asset table to what the chunk draws before applying.
        scene.prune_unused().unwrap();
        let photos = vec![PhotoTextureInput {
            texture_name: "roof.png".to_string(),
            color: tiny_png([1, 2, 3]),
            normal: None,
            detail: None,
        }];
        let report = apply_photo_textures(&mut scene, &photos).unwrap();
        assert!(report.applied.is_empty());
    }

    #[test]
    fn the_written_kn5_carries_both_textures_and_the_nm_shader() {
        let mut scene = scene_with_asphalt();
        apply_photo_textures(
            &mut scene,
            &[PhotoTextureInput {
                texture_name: "asphalt.png".to_string(),
                color: tiny_png([200, 30, 10]),
                normal: Some(tiny_png([128, 128, 255])),
                detail: None,
            }],
        )
        .unwrap();
        let (bytes, _) = crate::kn5::write_kn5_bytes(&scene).unwrap();
        for needle in [
            b"ksPerPixelNM".as_slice(),
            b"txDiffuse",
            b"txNormal",
            b"asphalt_normal.dds",
            b"DDS ",
        ] {
            assert!(
                bytes.windows(needle.len()).any(|window| window == needle),
                "the .kn5 must embed {:?}",
                String::from_utf8_lossy(needle)
            );
        }
    }

    #[test]
    fn a_photo_facade_keeps_the_procedural_window() {
        let mut scene = scene_with_material("mat_facade");
        apply_photo_textures(
            &mut scene,
            &[PhotoTextureInput {
                texture_name: "facade.png".to_string(),
                color: solid_png(512, [200, 180, 150]),
                normal: None,
                detail: None,
            }],
        )
        .unwrap();

        let texture = scene
            .textures
            .iter()
            .find(|texture| texture.name == "facade.png")
            .unwrap();
        let decoded = decode_image(&texture.data).unwrap();
        assert_eq!((decoded.width, decoded.height), (512, 512));
        let pixel = |x: usize, y: usize| {
            let base = (y * 512 + x) * 3;
            [decoded.rgb[base], decoded.rgb[base + 1], decoded.rgb[base + 2]]
        };
        assert_eq!(pixel(460, 460), [200, 180, 150], "the wall stays photographic");
        let glass = pixel(281, 307);
        assert!(
            glass[0] < 120 && glass[2] > glass[0],
            "the window must be drawn on top of the photo, got {glass:?}"
        );
    }

    #[test]
    fn a_photo_facade_composes_the_wooden_shutter_instead_of_the_drawn_window() {
        let mut scene = scene_with_material("mat_facade");
        apply_photo_textures(
            &mut scene,
            &[PhotoTextureInput {
                texture_name: "facade.png".to_string(),
                color: solid_png(512, [200, 180, 150]),
                normal: None,
                detail: Some(solid_png(512, [150, 90, 40])),
            }],
        )
        .unwrap();

        let texture = scene
            .textures
            .iter()
            .find(|texture| texture.name == "facade.png")
            .unwrap();
        let decoded = decode_image(&texture.data).unwrap();
        let pixel = |x: usize, y: usize| {
            let base = (y * 512 + x) * 3;
            [decoded.rgb[base], decoded.rgb[base + 1], decoded.rgb[base + 2]]
        };
        assert_eq!(pixel(460, 460), [200, 180, 150], "the wall stays photographic");
        let shutter = pixel(133, 250);
        assert!(
            shutter[0] > shutter[1] && shutter[1] > shutter[2] && shutter[0] < 150,
            "the shutter must be the photo's wood, shaded, got {shutter:?}"
        );
        let glass = pixel(230, 200);
        assert!(
            glass[0] < 120 && glass[2] >= glass[0],
            "the opening must read as a dark window, got {glass:?}"
        );
        let muntin = pixel(256, 256);
        assert!(
            muntin[0] > muntin[1] && muntin[1] > muntin[2],
            "the opening must have wooden joinery, got {muntin:?}"
        );
        let frame = pixel(166, 250);
        assert!(
            frame[0] > frame[1] && frame[1] > frame[2],
            "the window must have a wooden frame, got {frame:?}"
        );
    }

    #[test]
    fn surface_keys_map_to_the_kn5_texture_names() {
        assert_eq!(photo_texture_name("asphalt_worn"), Some("asphalt_worn.png"));
        assert_eq!(photo_texture_name("roof"), Some("roof.png"));
        assert_eq!(photo_texture_name("unknown"), None);
    }
}
