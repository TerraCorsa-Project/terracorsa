// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Reduced copies of the export textures for the 3D preview.
//!
//! The `.kn5` keeps the photo at the resolution the export asks for; the viewer draws the track
//! from the car and from the air on a modest graphics card, so a quarter of the side reads the
//! same and weighs a sixteenth. Nothing here touches the exported textures.

use crate::dds::decode_image_rgba8;
use crate::{AcFormatsError, Result};

/// A copy of `bytes` at most `max_side` pixels on its longest side, as PNG.
///
/// `None` when the image already fits (nothing to do) or when it is not a PNG or JPEG the
/// decoder understands: the preview then serves the original texture untouched.
pub fn downscale_to_png(bytes: &[u8], max_side: u32) -> Option<Vec<u8>> {
    let (width, height, rgba) = decode_image_rgba8(bytes).ok()?;
    if width <= max_side && height <= max_side {
        return None;
    }
    let scale = f64::from(max_side) / f64::from(width.max(height));
    let side_x = ((f64::from(width) * scale).round() as u32).max(1);
    let side_y = ((f64::from(height) * scale).round() as u32).max(1);
    let reduced = area_resample_rgba(&rgba, width, height, side_x, side_y);
    let opaque = reduced.as_chunks::<4>().0.iter().all(|pixel| pixel[3] == 255);
    encode_png(side_x, side_y, &reduced, opaque).ok()
}

/// Longest side of an image by its header, without decoding the pixels.
///
/// `None` for anything that is not a PNG or a JPEG.
pub fn image_side(bytes: &[u8]) -> Option<(u32, u32)> {
    if bytes.starts_with(b"\x89PNG") {
        let width = u32::from_be_bytes(bytes.get(16..20)?.try_into().ok()?);
        let height = u32::from_be_bytes(bytes.get(20..24)?.try_into().ok()?);
        return Some((width, height));
    }
    if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        let mut index = 2;
        while index + 9 < bytes.len() {
            if bytes[index] != 0xFF {
                index += 1;
                continue;
            }
            let marker = bytes[index + 1];
            if (0xC0..=0xCF).contains(&marker) && ![0xC4, 0xC8, 0xCC].contains(&marker) {
                let height = u32::from(u16::from_be_bytes([
                    *bytes.get(index + 5)?,
                    *bytes.get(index + 6)?,
                ]));
                let width = u32::from(u16::from_be_bytes([
                    *bytes.get(index + 7)?,
                    *bytes.get(index + 8)?,
                ]));
                return Some((width, height));
            }
            let length = u16::from_be_bytes([*bytes.get(index + 2)?, *bytes.get(index + 3)?]);
            index += 2 + usize::from(length);
        }
        return None;
    }
    None
}

/// Box-filter downscale: every destination pixel averages the source pixels it covers.
fn area_resample_rgba(
    rgba: &[u8],
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
) -> Vec<u8> {
    let mut out = vec![0_u8; (dst_w * dst_h * 4) as usize];
    for y in 0..dst_h {
        let y0 = (y * src_h / dst_h).min(src_h - 1);
        let y1 = (((y + 1) * src_h / dst_h).max(y0 + 1)).min(src_h);
        for x in 0..dst_w {
            let x0 = (x * src_w / dst_w).min(src_w - 1);
            let x1 = (((x + 1) * src_w / dst_w).max(x0 + 1)).min(src_w);
            let mut sum = [0_u32; 4];
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let offset = ((sy * src_w + sx) * 4) as usize;
                    for (channel, value) in sum.iter_mut().enumerate() {
                        *value += u32::from(rgba[offset + channel]);
                    }
                }
            }
            let count = (x1 - x0) * (y1 - y0);
            let offset = ((y * dst_w + x) * 4) as usize;
            for (channel, value) in sum.iter().enumerate() {
                out[offset + channel] = (value / count) as u8;
            }
        }
    }
    out
}

fn encode_png(width: u32, height: u32, rgba: &[u8], opaque: bool) -> Result<Vec<u8>> {
    let mut buffer = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut buffer, width, height);
        encoder.set_color(if opaque {
            png::ColorType::Rgb
        } else {
            png::ColorType::Rgba
        });
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|error| AcFormatsError::Png(error.to_string()))?;
        if opaque {
            let rgb: Vec<u8> = rgba
                .as_chunks::<4>()
                .0
                .iter()
                .flat_map(|pixel| [pixel[0], pixel[1], pixel[2]])
                .collect();
            writer
                .write_image_data(&rgb)
                .map_err(|error| AcFormatsError::Png(error.to_string()))?;
        } else {
            writer
                .write_image_data(rgba)
                .map_err(|error| AcFormatsError::Png(error.to_string()))?;
        }
    }
    Ok(buffer)
}
