// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Painted banner of a rally start or finish arch.
//!
//! The banner is generated here and never downloaded: a small self-made bitmap font sets the big
//! word of the line (`SALIDA` / `META`) on the petrol blue of the brand, a chequered band frames
//! the top and the bottom, and both ends carry an amber panel with the brand name in two lines,
//! inset from the edges so the legs of the arch never hide it. A bar under the word shows the end
//! of the stage: green at the start, red at the finish, the colour a control point shows.

use crate::bitmap_font::{ink_at, text_height, text_width};
use crate::{AcFormatsError, Result};

/// Width of a banner texture in pixels.
pub const BANNER_WIDTH: u32 = 1024;
/// Height of a banner texture in pixels: about the shape of the board across a two-lane road.
pub const BANNER_HEIGHT: u32 = 144;

/// Side of one square of the chequered band, in pixels.
const CHEQUER_CELL: u32 = 12;

/// Brand colours: petrol blue ground, amber panels, off-white word.
pub const BRAND_BLUE: [u8; 4] = [11, 61, 92, 255];
pub const BRAND_AMBER: [u8; 4] = [242, 169, 0, 255];
pub const BRAND_WHITE: [u8; 4] = [244, 241, 234, 255];
const CHEQUER_DARK: [u8; 4] = [34, 38, 42, 255];

/// Share of the width kept clear at each end, where the legs of the arch stand in front of it.
const END_INSET: u32 = 44;
/// Width of an end panel at its outer edge, and how much its inner edge leans over the height.
const PANEL_W: u32 = 196;
const PANEL_SLANT: u32 = 26;

/// Which end of the stage the arch marks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BannerKind {
    /// `SALIDA` with a green bar.
    Start,
    /// `META` with a red bar.
    Finish,
}

impl BannerKind {
    /// The word painted across the banner.
    pub fn word(self) -> &'static str {
        match self {
            Self::Start => "SALIDA",
            Self::Finish => "META",
        }
    }

    /// Texture name of this banner inside the `.kn5`.
    pub fn texture_name(self) -> &'static str {
        match self {
            Self::Start => "gantry_start.png",
            Self::Finish => "gantry_finish.png",
        }
    }

    /// Colour of the bar under the word, the one that tells the two ends apart.
    pub fn accent(self) -> [u8; 4] {
        match self {
            Self::Start => [46, 160, 67, 255],
            Self::Finish => [200, 16, 46, 255],
        }
    }
}

/// Paints the banner of `kind` as a PNG.
///
/// `mark` is the brand name set on the two end panels (`TerraCorsa` on every generated track),
/// upper case so the capitals-only font can set it; a name of more than one word, or a long one,
/// is split in two lines near its middle.
pub fn banner_png(kind: BannerKind, mark: &str) -> Result<Vec<u8>> {
    let width = BANNER_WIDTH as usize;
    let height = BANNER_HEIGHT as usize;
    let mut rgba = vec![0u8; width * height * 4];
    let chequer_h = (2 * CHEQUER_CELL) as usize;
    let stripe = 4usize;
    let band_top = chequer_h + stripe;
    let band_bottom = height - chequer_h - stripe;
    let band_h = band_bottom - band_top;

    // Inner edge of the left panel at row `y`: it leans outwards towards the bottom.
    let panel_edge = |y: usize| -> usize {
        let t = (y - band_top) as f32 / band_h.max(1) as f32;
        (END_INSET + PANEL_W) as usize - (t * PANEL_SLANT as f32) as usize
    };

    for y in 0..height {
        for x in 0..width {
            let px = if y < chequer_h || y >= height - chequer_h {
                let column = x as u32 / CHEQUER_CELL;
                let row = (y as u32 / CHEQUER_CELL) % 2;
                if (column + row) % 2 == 0 {
                    BRAND_WHITE
                } else {
                    CHEQUER_DARK
                }
            } else if y < band_top || y >= band_bottom {
                BRAND_AMBER
            } else {
                // Mirror the right half so both panels lean the same way seen from the road.
                let xm = x.min(width - 1 - x);
                if xm >= END_INSET as usize && xm < panel_edge(y) {
                    BRAND_AMBER
                } else {
                    BRAND_BLUE
                }
            };
            let offset = (y * width + x) * 4;
            rgba[offset..offset + 4].copy_from_slice(&px);
        }
    }

    // Big word, centred between the panels and shrunk until it fits with a margin.
    let word = kind.word();
    let free_w = width as u32 - 2 * (END_INSET + PANEL_W) - 40;
    let mut scale = ((band_h as u32 * 3 / 4) / text_height(1)).max(1);
    while scale > 1 && text_width(word, scale) > free_w {
        scale -= 1;
    }
    let bar_h = 6i32;
    let word_h = text_height(scale) as i32;
    let block_h = word_h + 6 + bar_h;
    let word_x = (width as i32 - text_width(word, scale) as i32) / 2;
    let word_y = band_top as i32 + (band_h as i32 - block_h) / 2;
    // Set twice, half a stroke apart, so the thin pixel font reads bold from the driver's seat.
    for dx in [0, scale as i32 / 2] {
        blit(word, &mut rgba, width, height, word_x + dx - scale as i32 / 4, word_y, scale, BRAND_WHITE);
    }
    // Bar of the end under the word, as wide as the word.
    let bar_y = word_y + word_h + 6;
    for y in bar_y..bar_y + bar_h {
        for x in word_x..word_x + text_width(word, scale) as i32 {
            let offset = (y as usize * width + x as usize) * 4;
            rgba[offset..offset + 4].copy_from_slice(&kind.accent());
        }
    }

    // The brand on both panels, in two lines, in the blue of the ground.
    let mark = mark.trim().to_ascii_uppercase();
    if !mark.is_empty() {
        let lines = split_mark(&mark);
        let longest = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1);
        let probe = "M".repeat(longest);
        let inner_w = PANEL_W - PANEL_SLANT - 24;
        let mut s = (band_h as u32 / (lines.len() as u32 * (text_height(1) + 2))).max(1);
        while s > 1 && text_width(&probe, s) > inner_w {
            s -= 1;
        }
        let line_h = text_height(s) as i32;
        let gap = s as i32 * 2;
        let total_h = lines.len() as i32 * line_h + (lines.len() as i32 - 1) * gap;
        let top = band_top as i32 + (band_h as i32 - total_h) / 2;
        let panel_mid = (END_INSET + (PANEL_W - PANEL_SLANT) / 2) as i32;
        for (i, line) in lines.iter().enumerate() {
            let w = text_width(line, s) as i32;
            let y = top + i as i32 * (line_h + gap);
            for centre in [panel_mid, width as i32 - panel_mid] {
                for dx in [0, s as i32 / 2] {
                    blit(line, &mut rgba, width, height, centre - w / 2 + dx, y, s, BRAND_BLUE);
                }
            }
        }
    }

    encode_png(BANNER_WIDTH, BANNER_HEIGHT, &rgba)
}

/// Splits the brand in two lines: at a space when there is one, else near its middle
/// (`TERRACORSA` -> `TERRA` / `CORSA`); a short name stays on one line.
fn split_mark(mark: &str) -> Vec<String> {
    if let Some((a, b)) = mark.split_once(' ') {
        return vec![a.trim().to_string(), b.trim().to_string()];
    }
    let chars: Vec<char> = mark.chars().collect();
    if chars.len() <= 6 {
        return vec![mark.to_string()];
    }
    let mid = chars.len().div_ceil(2);
    vec![chars[..mid].iter().collect(), chars[mid..].iter().collect()]
}

/// Paints `text` in the bitmap font with its top-left corner at `(origin_x, origin_y)`.
#[allow(clippy::too_many_arguments)]
fn blit(
    text: &str,
    rgba: &mut [u8],
    width: usize,
    height: usize,
    origin_x: i32,
    origin_y: i32,
    scale: u32,
    colour: [u8; 4],
) {
    let text_w = text_width(text, scale) as i32;
    let text_h = text_height(scale) as i32;
    for py in 0..text_h {
        for px in 0..text_w {
            if !ink_at(text, px, py, scale) {
                continue;
            }
            let x = origin_x + px;
            let y = origin_y + py;
            if x < 0 || y < 0 || x >= width as i32 || y >= height as i32 {
                continue;
            }
            let offset = (y as usize * width + x as usize) * 4;
            rgba[offset..offset + 4].copy_from_slice(&colour);
        }
    }
}

fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>> {
    let mut buffer = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut buffer, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|error| AcFormatsError::Png(error.to_string()))?;
        writer
            .write_image_data(rgba)
            .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    }
    Ok(buffer)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
        let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
            .read_info()
            .expect("png header");
        let mut buffer = vec![0; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buffer).expect("png data");
        buffer.truncate(info.buffer_size());
        (info.width, info.height, buffer)
    }

    fn pixel(rgba: &[u8], width: u32, x: u32, y: u32) -> [u8; 4] {
        let offset = ((y * width + x) * 4) as usize;
        rgba[offset..offset + 4].try_into().expect("rgba")
    }

    #[test]
    fn the_banner_has_a_chequered_border_and_the_colour_of_its_end() {
        for kind in [BannerKind::Start, BannerKind::Finish] {
            let (w, h, rgba) = decode(&banner_png(kind, "TerraCorsa").expect("banner"));
            assert_eq!((w, h), (BANNER_WIDTH, BANNER_HEIGHT));
            // The top row alternates light and dark squares of the chequer.
            let first = pixel(&rgba, w, 0, 0);
            let second = pixel(&rgba, w, CHEQUER_CELL, 0);
            assert_ne!(first, second, "the chequered band alternates squares");
            // The ground of the board is the brand blue, and the end bar its own colour.
            assert_eq!(pixel(&rgba, w, w / 2, 2 * CHEQUER_CELL + 8), BRAND_BLUE);
            let bar = (0..h).any(|y| pixel(&rgba, w, w / 2, y) == kind.accent());
            assert!(bar, "{} carries the bar of its end", kind.word());
        }
        assert_ne!(BannerKind::Start.accent(), BannerKind::Finish.accent());
    }

    fn count_in(rgba: &[u8], w: u32, xs: std::ops::Range<u32>, ys: std::ops::Range<u32>, c: [u8; 4]) -> usize {
        let mut n = 0;
        for y in ys {
            for x in xs.clone() {
                if pixel(rgba, w, x, y) == c {
                    n += 1;
                }
            }
        }
        n
    }

    #[test]
    fn the_word_is_large_and_white_in_the_middle_of_the_board() {
        for kind in [BannerKind::Start, BannerKind::Finish] {
            let (w, h, rgba) = decode(&banner_png(kind, "TerraCorsa").expect("banner"));
            let middle = (END_INSET + PANEL_W)..(w - END_INSET - PANEL_W);
            let band = (2 * CHEQUER_CELL + 4)..(h - 2 * CHEQUER_CELL - 4);
            let ink = count_in(&rgba, w, middle, band, BRAND_WHITE);
            assert!(ink > 3000, "{} has to read from afar: only {ink} ink pixels", kind.word());
        }
    }

    #[test]
    fn the_brand_is_set_on_both_end_panels_clear_of_the_legs() {
        let (w, h, rgba) = decode(&banner_png(BannerKind::Start, "TerraCorsa").expect("banner"));
        let band = (2 * CHEQUER_CELL + 4)..(h - 2 * CHEQUER_CELL - 4);
        let left = END_INSET..(END_INSET + PANEL_W);
        let right = (w - END_INSET - PANEL_W)..(w - END_INSET);
        for (side, xs) in [("left", left), ("right", right)] {
            let ink = count_in(&rgba, w, xs.clone(), band.clone(), BRAND_BLUE);
            let panel = count_in(&rgba, w, xs, band.clone(), BRAND_AMBER);
            assert!(panel > 8000, "the {side} panel is amber ({panel} px)");
            assert!(ink > 800, "the brand is painted on the {side} panel ({ink} px)");
        }
        // Behind the legs, at the very ends, nothing but the blue ground.
        assert_eq!(count_in(&rgba, w, 0..END_INSET - 4, band.clone(), BRAND_AMBER), 0);
        assert_eq!(count_in(&rgba, w, (w - END_INSET + 4)..w, band, BRAND_AMBER), 0);
    }

    #[test]
    fn the_brand_name_splits_in_two_lines() {
        assert_eq!(split_mark("TERRACORSA"), vec!["TERRA", "CORSA"]);
        assert_eq!(split_mark("TERRA CORSA"), vec!["TERRA", "CORSA"]);
        assert_eq!(split_mark("RALLY"), vec!["RALLY"]);
    }

    /// Writes the two banners next to the build for a look by eye; run with `--ignored`.
    #[test]
    #[ignore = "writes PNGs for a visual check"]
    fn write_banners_for_a_look() {
        let dir = std::env::temp_dir();
        for kind in [BannerKind::Start, BannerKind::Finish] {
            let png = banner_png(kind, "TerraCorsa").expect("banner");
            std::fs::write(dir.join(kind.texture_name()), png).expect("write");
        }
    }
}
