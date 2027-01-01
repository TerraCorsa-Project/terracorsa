// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Orthophoto mosaic planning and composition: splits a bounding box into WMS tiles that keep a
//! square pixel grid, then stitches them into one PNG with North at the top.

use std::io::Cursor;

use crate::error::{GeoError, Result};
use crate::types::BoundingBox;

/// Ground resolution the mosaic aims for. 1.5 m/px reads as a photo at driving height, and an
/// 8–9 km box still fits in the texture cap below.
pub const ORTHO_TARGET_METERS_PER_PIXEL: f64 = 1.5;
/// Longest side of the composed texture. Assetto Corsa runs on DX11 and loads 4096 px textures
/// comfortably; 8192 would quadruple the decoded VRAM (256 MB in RGBA) for a terrain texture.
pub const ORTHO_MAX_TEXTURE_SIDE: u32 = 4096;
/// WMS tile size: small enough for the IGN to answer quickly, large enough to keep requests few.
pub const ORTHO_TILE_PIXELS: u32 = 1024;

/// Ground resolution of the terrain tile band that lies next to the route. 0.25 m/px is the
/// orthophoto's own resolution ([`ORTHO_SOURCE_FINEST_METERS_PER_PIXEL`]): asking the photo for
/// anything finer would only interpolate the same pixels into more texels.
pub const ORTHO_TILE_NEAR_METERS_PER_PIXEL: f64 = ORTHO_SOURCE_FINEST_METERS_PER_PIXEL;
/// Ground resolution of the band that goes from the near band out to
/// [`ORTHO_TILE_MID_DISTANCE_M`]: seen from the car but never under it, so half a metre per pixel
/// is a photograph at driving height.
pub const ORTHO_TILE_MID_METERS_PER_PIXEL: f64 = 0.5;
/// Ground resolution of a terrain tile beyond [`ORTHO_TILE_MID_DISTANCE_M`]: only seen from the
/// air and through the trees, so 1.5 m/px is enough and saves most of the texture memory.
pub const ORTHO_TILE_FAR_METERS_PER_PIXEL: f64 = 1.5;
/// A terrain tile the route comes within this distance of is in the sharp band. 60 m is several
/// times the width of the carriageway and its verges: the ground the driver actually looks at.
pub const ORTHO_TILE_NEAR_DISTANCE_M: f64 = 60.0;
/// A terrain tile farther than this from the route is considered "far".
pub const ORTHO_TILE_MID_DISTANCE_M: f64 = 300.0;
/// Longest side of a per-tile terrain texture: 2048 px over the 300 m tiles the sharp band is cut
/// into is 0.15 m/px, fine enough to show the 0.25 m/px the photo itself carries.
pub const ORTHO_TILE_MAX_SIDE: u32 = 2048;

/// Finest ground resolution the orthophoto service really publishes (the PNOA's 25 cm flight).
/// A level finer than this one would not add detail to the photo, only texels.
pub const ORTHO_SOURCE_FINEST_METERS_PER_PIXEL: f64 = 0.25;

/// How sharp the ground beside the route is asked for, by distance to it.
///
/// The three bands are what fixes the texture side of a terrain tile and the global grid level
/// its photo is read from, so the memory a build spends on terrain photos follows the distance
/// the driver is from each tile and not its area.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum TerrainPhotoBand {
    /// The route comes within [`ORTHO_TILE_NEAR_DISTANCE_M`]: the photo's own resolution.
    #[default]
    Near,
    /// Out to [`ORTHO_TILE_MID_DISTANCE_M`]: half a metre per pixel.
    Mid,
    /// Everything else: 1.5 m/px as before.
    Far,
}

impl TerrainPhotoBand {
    /// Band of a tile whose nearest ground to the route is `distance_m`.
    pub fn of_distance(distance_m: f64) -> Self {
        if distance_m <= ORTHO_TILE_NEAR_DISTANCE_M {
            Self::Near
        } else if distance_m <= ORTHO_TILE_MID_DISTANCE_M {
            Self::Mid
        } else {
            Self::Far
        }
    }

    /// Ground resolution of this band, metres per pixel.
    pub fn meters_per_pixel(self) -> f64 {
        match self {
            Self::Near => ORTHO_TILE_NEAR_METERS_PER_PIXEL,
            Self::Mid => ORTHO_TILE_MID_METERS_PER_PIXEL,
            Self::Far => ORTHO_TILE_FAR_METERS_PER_PIXEL,
        }
    }

    /// The next coarser band, or `None` for the coarsest one: the order the memory budget
    /// degrades tiles in, farthest from the route first.
    pub fn coarser(self) -> Option<Self> {
        match self {
            Self::Near => Some(Self::Mid),
            Self::Mid => Some(Self::Far),
            Self::Far => None,
        }
    }

    /// Name of the band as the journal writes it.
    pub fn label(self) -> &'static str {
        match self {
            Self::Near => "cerca",
            Self::Mid => "media",
            Self::Far => "lejos",
        }
    }
}

/// Power-of-two texture side for a terrain tile of `tile_size_m` meters at the resolution of
/// `band`.
///
/// The side is the smallest power of two that meets the band's ground resolution, clamped to
/// [`ORTHO_TILE_MAX_SIDE`]. Power-of-two sizes keep the DDS mip chain exact down to 1×1 and
/// are what Assetto Corsa expects of an embedded orthophoto.
pub fn terrain_tile_texture_side(tile_size_m: f64, band: TerrainPhotoBand) -> u32 {
    let target = band.meters_per_pixel();
    let wanted = (tile_size_m.max(1.0) / target).ceil().max(1.0);
    let mut side = 1_u32;
    while f64::from(side) < wanted && side < ORTHO_TILE_MAX_SIDE {
        side <<= 1;
    }
    side.clamp(4, ORTHO_TILE_MAX_SIDE)
}

/// Neutral grey painted where a tile could not be fetched: a visible hole, never invented terrain.
pub const ORTHO_MISSING_TILE_RGB: [u8; 3] = [128, 128, 128];

/// Longest side of the coarse copy requested when a tile fails: the IGN usually answers this one
/// when it refuses the full-size request, and a blurry roof beats a grey hole.
pub const ORTHO_FALLBACK_TILE_PX: u32 = 256;

/// One WMS request of the mosaic and the pixel rectangle it fills.
#[derive(Debug, Clone, PartialEq)]
pub struct MosaicTile {
    pub bbox: BoundingBox,
    /// Left edge inside the composed image, in pixels.
    pub x: u32,
    /// Top edge inside the composed image, in pixels (0 is North).
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

/// Tile grid that covers `bbox` without gaps and with square pixels.
#[derive(Debug, Clone, PartialEq)]
pub struct MosaicPlan {
    pub width: u32,
    pub height: u32,
    pub meters_per_pixel: f64,
    pub tiles: Vec<MosaicTile>,
    /// True when the box asked for more than [`ORTHO_MAX_TEXTURE_SIDE`] and the mosaic was shrunk.
    pub capped: bool,
}

/// Splits `bbox` into a tile grid sized for `target_mpp`, capped at `max_side` pixels per side.
pub fn plan_ortho_mosaic(
    bbox: &BoundingBox,
    target_mpp: f64,
    max_side: u32,
    tile_px: u32,
) -> Result<MosaicPlan> {
    let max_side = max_side.max(1);
    let tile_px = tile_px.clamp(1, max_side);
    let target_mpp = target_mpp.max(0.1);
    let width_m = bbox.width_m().max(1.0);
    let height_m = bbox.height_m().max(1.0);

    let mut width_px = (width_m / target_mpp).ceil().max(1.0) as u32;
    let mut height_px = (height_m / target_mpp).ceil().max(1.0) as u32;
    let capped = width_px.max(height_px) > max_side;
    if capped {
        let scale = max_side as f64 / width_px.max(height_px) as f64;
        width_px = ((width_px as f64 * scale).round() as u32).clamp(1, max_side);
        height_px = ((height_px as f64 * scale).round() as u32).clamp(1, max_side);
    }

    let cols = width_px.div_ceil(tile_px).max(1);
    let rows = height_px.div_ceil(tile_px).max(1);
    let lat_span = bbox.max_lat - bbox.min_lat;
    let lon_span = bbox.max_lon - bbox.min_lon;

    let mut tiles = Vec::with_capacity((cols * rows) as usize);
    let mut y = 0_u32;
    for row in 0..rows {
        let tile_h = split_span(height_px, rows, row);
        let mut x = 0_u32;
        for col in 0..cols {
            let tile_w = split_span(width_px, cols, col);
            let west = bbox.min_lon + lon_span * (x as f64 / width_px as f64);
            let east = bbox.min_lon + lon_span * ((x + tile_w) as f64 / width_px as f64);
            let north = bbox.max_lat - lat_span * (y as f64 / height_px as f64);
            let south = bbox.max_lat - lat_span * ((y + tile_h) as f64 / height_px as f64);
            tiles.push(MosaicTile {
                bbox: BoundingBox::new(south, west, north, east)?,
                x,
                y,
                width: tile_w,
                height: tile_h,
            });
            x += tile_w;
        }
        y += tile_h;
    }

    Ok(MosaicPlan {
        width: width_px,
        height: height_px,
        meters_per_pixel: width_m / width_px as f64,
        tiles,
        capped,
    })
}

/// Splits `total` pixels into `parts` pieces, giving the extra pixels to the first ones.
fn split_span(total: u32, parts: u32, index: u32) -> u32 {
    let base = total / parts;
    let extra = total % parts;
    base + u32::from(index < extra)
}

/// Stitches the fetched tiles into one RGB PNG. `tiles` matches [`MosaicPlan::tiles`] position by
/// position; `None` paints that rectangle with [`ORTHO_MISSING_TILE_RGB`].
pub fn compose_ortho_mosaic(plan: &MosaicPlan, tiles: &[Option<Vec<u8>>]) -> Result<Vec<u8>> {
    let mut canvas = vec![0_u8; (plan.width as usize) * (plan.height as usize) * 3];
    for px in canvas.as_chunks_mut::<3>().0 {
        px.copy_from_slice(&ORTHO_MISSING_TILE_RGB);
    }

    for (tile, bytes) in plan.tiles.iter().zip(tiles.iter()) {
        let Some(bytes) = bytes else {
            continue;
        };
        let (width, height, rgb) = decode_ortho_image(bytes)?;
        blit_rgb(
            &mut canvas,
            plan.width,
            tile.x,
            tile.y,
            tile.width,
            tile.height,
            width,
            height,
            &rgb,
        );
    }

    encode_png_rgb(&canvas, plan.width, plan.height)
}

/// Copies one tile into its rectangle, scaling it when the server answered a different size than
/// the one asked for (the coarse copy of a failed tile is enlarged this way).
///
/// The scaling is bilinear: a 256 px copy stretched over a 1024 px tile with nearest-neighbour
/// would read as a mosaic of blocks.
#[allow(clippy::too_many_arguments)]
fn blit_rgb(
    canvas: &mut [u8],
    canvas_width: u32,
    dst_x: u32,
    dst_y: u32,
    dst_w: u32,
    dst_h: u32,
    src_w: u32,
    src_h: u32,
    src: &[u8],
) {
    if src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0 {
        return;
    }
    let canvas_height = canvas.len() as u32 / (canvas_width.max(1) * 3);
    let scale_x = src_w as f64 / dst_w as f64;
    let scale_y = src_h as f64 / dst_h as f64;
    let sample = |x: u32, y: u32| -> [f64; 3] {
        let index = ((u64::from(y) * u64::from(src_w) + u64::from(x)) * 3) as usize;
        if index + 3 <= src.len() {
            [
                f64::from(src[index]),
                f64::from(src[index + 1]),
                f64::from(src[index + 2]),
            ]
        } else {
            [0.0; 3]
        }
    };
    for dy in 0..dst_h {
        let target_y = dst_y + dy;
        if target_y >= canvas_height {
            continue;
        }
        let sy = ((dy as f64 + 0.5) * scale_y - 0.5).max(0.0);
        let y0 = (sy.floor() as u32).min(src_h - 1);
        let y1 = (y0 + 1).min(src_h - 1);
        let fy = (sy - f64::from(y0)).clamp(0.0, 1.0);
        for dx in 0..dst_w {
            let target_x = dst_x + dx;
            if target_x >= canvas_width {
                continue;
            }
            let sx = ((dx as f64 + 0.5) * scale_x - 0.5).max(0.0);
            let x0 = (sx.floor() as u32).min(src_w - 1);
            let x1 = (x0 + 1).min(src_w - 1);
            let fx = (sx - f64::from(x0)).clamp(0.0, 1.0);
            let p00 = sample(x0, y0);
            let p10 = sample(x1, y0);
            let p01 = sample(x0, y1);
            let p11 = sample(x1, y1);
            let dst_index = ((u64::from(target_y) * u64::from(canvas_width) + u64::from(target_x))
                * 3) as usize;
            if dst_index + 3 > canvas.len() {
                continue;
            }
            for channel in 0..3 {
                let top = p00[channel] * (1.0 - fx) + p10[channel] * fx;
                let bottom = p01[channel] * (1.0 - fx) + p11[channel] * fx;
                canvas[dst_index + channel] = (top * (1.0 - fy) + bottom * fy).round() as u8;
            }
        }
    }
}

/// Decodes a JPEG or PNG orthophoto tile into tightly packed RGB8 pixels.
pub fn decode_ortho_image(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        decode_png(bytes)
    } else if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        decode_jpeg(bytes)
    } else {
        Err(GeoError::ParseError(
            "orthophoto tile is neither PNG nor JPEG".to_string(),
        ))
    }
}

fn decode_png(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    let mut decoder = png::Decoder::new(Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder
        .read_info()
        .map_err(|e| GeoError::ParseError(format!("invalid orthophoto PNG header: {e}")))?;
    let mut buf = vec![0; reader.output_buffer_size().unwrap_or(0)];
    let info = reader
        .next_frame(&mut buf)
        .map_err(|e| GeoError::ParseError(format!("invalid orthophoto PNG frame: {e}")))?;
    let raw = &buf[..info.buffer_size()];
    let width = info.width;
    let height = info.height;
    let rgb = match info.color_type {
        png::ColorType::Rgb => raw.to_vec(),
        png::ColorType::Rgba => raw
            .as_chunks::<4>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[1], px[2]])
            .collect(),
        png::ColorType::Grayscale => raw.iter().flat_map(|&g| [g, g, g]).collect(),
        png::ColorType::GrayscaleAlpha => raw
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[0], px[0]])
            .collect(),
        png::ColorType::Indexed => {
            return Err(GeoError::ParseError(
                "indexed orthophoto PNG was not expanded to colour".to_string(),
            ))
        }
    };
    Ok((width, height, rgb))
}

fn decode_jpeg(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(bytes));
    decoder
        .read_info()
        .map_err(|e| GeoError::ParseError(format!("invalid orthophoto JPEG header: {e}")))?;
    let pixels = decoder
        .decode()
        .map_err(|e| GeoError::ParseError(format!("invalid orthophoto JPEG data: {e}")))?;
    let info = decoder
        .info()
        .ok_or_else(|| GeoError::ParseError("orthophoto JPEG has no frame info".to_string()))?;
    let rgb = match info.pixel_format {
        jpeg_decoder::PixelFormat::RGB24 => pixels,
        jpeg_decoder::PixelFormat::L8 => pixels.iter().flat_map(|&g| [g, g, g]).collect(),
        jpeg_decoder::PixelFormat::CMYK32 => pixels
            .as_chunks::<4>()
            .0
            .iter()
            .flat_map(|px| {
                let k = u16::from(px[3]);
                let c = u16::from(px[0]) * k / 255;
                let m = u16::from(px[1]) * k / 255;
                let y = u16::from(px[2]) * k / 255;
                [(255 - c) as u8, (255 - m) as u8, (255 - y) as u8]
            })
            .collect(),
        other => {
            return Err(GeoError::ParseError(format!(
                "unsupported orthophoto JPEG pixel format {other:?}"
            )))
        }
    };
    Ok((info.width.into(), info.height.into(), rgb))
}

pub fn encode_png_rgb(rgb: &[u8], width: u32, height: u32) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.set_compression(png::Compression::Fast);
        let mut writer = encoder
            .write_header()
            .map_err(|e| GeoError::ParseError(format!("could not encode orthophoto PNG: {e}")))?;
        writer
            .write_image_data(rgb)
            .map_err(|e| GeoError::ParseError(format!("could not encode orthophoto PNG: {e}")))?;
    }
    // The encoder grows its buffer by doubling: a tile of a few megabytes keeps room for twice
    // what it holds for the whole build if it is left as it came out.
    out.shrink_to_fit();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn solid_png(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
        let mut pixels = Vec::with_capacity((width * height * 3) as usize);
        for _ in 0..(width * height) {
            pixels.extend_from_slice(&rgb);
        }
        encode_png_rgb(&pixels, width, height).unwrap()
    }

    fn pixel_at(rgb: &[u8], width: u32, x: u32, y: u32) -> [u8; 3] {
        let index = ((y * width + x) * 3) as usize;
        [rgb[index], rgb[index + 1], rgb[index + 2]]
    }

    fn decode_rgb(png: &[u8]) -> (u32, u32, Vec<u8>) {
        decode_png(png).unwrap()
    }

    #[test]
    fn plan_covers_the_bbox_with_square_pixels_and_north_on_top() {
        let bbox = BoundingBox::new(40.1710, -5.6290, 40.2060, -5.5240).unwrap();
        let plan = plan_ortho_mosaic(&bbox, 1.5, 4096, 1024).unwrap();

        assert!(
            plan.capped,
            "an 8.7 km box cannot hold 1.5 m/px under 4096 px"
        );
        assert_eq!(plan.width.max(plan.height), 4096);
        assert!(plan.meters_per_pixel > 1.9 && plan.meters_per_pixel < 2.4);
        assert_eq!(plan.tiles.len(), 8, "4 columns x 2 rows");

        let first = &plan.tiles[0];
        assert_eq!((first.x, first.y), (0, 0));
        assert!(
            (first.bbox.max_lat - bbox.max_lat).abs() < 1e-9,
            "first tile is the north one"
        );
        assert!((first.bbox.min_lon - bbox.min_lon).abs() < 1e-9);

        // The grid leaves no gap: every row and column adds up to the full texture.
        let mut sum_x = 0;
        for tile in plan.tiles.iter().filter(|t| t.y == 0) {
            assert_eq!(sum_x, tile.x);
            sum_x += tile.width;
        }
        assert_eq!(sum_x, plan.width);
        let mut sum_y = 0;
        for tile in plan.tiles.iter().filter(|t| t.x == 0) {
            assert_eq!(sum_y, tile.y);
            sum_y += tile.height;
        }
        assert_eq!(sum_y, plan.height);
        // Adjacent columns share their border exactly.
        let top_row: Vec<&MosaicTile> = plan.tiles.iter().filter(|t| t.y == 0).collect();
        assert!((top_row[0].bbox.max_lon - top_row[1].bbox.min_lon).abs() < 1e-9);
    }

    #[test]
    fn compose_joins_tiles_without_seams_and_keeps_orientation() {
        let bbox = BoundingBox::new(40.1710, -5.6290, 40.2060, -5.5240).unwrap();
        let plan = plan_ortho_mosaic(&bbox, 2.0, 4096, 1024).unwrap();
        assert!(plan.tiles.len() >= 4, "need several tiles to test seams");

        let colors: Vec<[u8; 3]> = (0..plan.tiles.len())
            .map(|i| {
                [
                    (i * 37 % 256) as u8,
                    (i * 53 % 256) as u8,
                    (i * 71 % 256) as u8,
                ]
            })
            .collect();
        let tiles: Vec<Option<Vec<u8>>> = plan
            .tiles
            .iter()
            .zip(colors.iter())
            .map(|(tile, color)| Some(solid_png(tile.width, tile.height, *color)))
            .collect();

        let png = compose_ortho_mosaic(&plan, &tiles).unwrap();
        let (width, height, rgb) = decode_rgb(&png);
        assert_eq!((width, height), (plan.width, plan.height));

        for (index, tile) in plan.tiles.iter().enumerate() {
            let color = pixel_at(
                &rgb,
                width,
                tile.x + tile.width / 2,
                tile.y + tile.height / 2,
            );
            assert_eq!(
                color, colors[index],
                "tile {index} landed in the wrong place"
            );
        }

        // North (top) and South (bottom) keep the first and last row of the plan.
        let north = plan
            .tiles
            .iter()
            .find(|t| t.bbox.max_lat >= bbox.max_lat - 1e-9)
            .unwrap();
        assert_eq!(pixel_at(&rgb, width, 1, 1), colors[0]);
        assert_eq!(north.x, 0);
        let south = plan.tiles.last().unwrap();
        assert_eq!(
            pixel_at(&rgb, width, width - 2, height - 2),
            colors[plan.tiles.len() - 1]
        );
        assert!(south.bbox.min_lat <= bbox.min_lat + 1e-9);
    }

    #[test]
    fn a_failed_tile_leaves_a_grey_hole_and_the_rest_is_still_composed() {
        let bbox = BoundingBox::new(40.1500, -5.6000, 40.1700, -5.5700).unwrap();
        let plan = plan_ortho_mosaic(&bbox, 2.0, 4096, 1024).unwrap();
        assert!(plan.tiles.len() >= 2);
        let mut tiles: Vec<Option<Vec<u8>>> = plan
            .tiles
            .iter()
            .map(|tile| Some(solid_png(tile.width, tile.height, [10, 200, 40])))
            .collect();
        tiles[1] = None;

        let png = compose_ortho_mosaic(&plan, &tiles).unwrap();
        let (width, _, rgb) = decode_rgb(&png);
        let first = &plan.tiles[0];
        let missing = &plan.tiles[1];

        assert_eq!(
            pixel_at(
                &rgb,
                width,
                first.x + first.width / 2,
                first.y + first.height / 2
            ),
            [10, 200, 40]
        );
        assert_eq!(
            pixel_at(
                &rgb,
                width,
                missing.x + missing.width / 2,
                missing.y + missing.height / 2
            ),
            ORTHO_MISSING_TILE_RGB
        );
    }

    #[test]
    fn small_boxes_keep_full_resolution_without_hitting_the_cap() {
        let bbox = BoundingBox::new(40.1900, -5.5500, 40.1950, -5.5450).unwrap();
        let plan = plan_ortho_mosaic(&bbox, 1.5, 4096, 1024).unwrap();
        assert!(!plan.capped);
        assert!(plan.width <= 1024 && plan.height <= 1024);
        assert!(plan.meters_per_pixel < 1.6);
    }
}
