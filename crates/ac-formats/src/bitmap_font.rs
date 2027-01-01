// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Self-made 5x7 bitmap font for the painted stage textures.
//!
//! The banner of a rally arch and the plate of a kilometre post are painted with text that has
//! to be readable on a texture generated offline, so they cannot depend on the official sign
//! typeface: that one is downloaded on first use and the paint here must always work. Every glyph
//! is five columns wide and seven rows tall, one bit per pixel, which is plenty for the capitals
//! and digits these textures need and keeps the font inside the crate with no third-party asset.

/// Glyph width in cells.
pub(crate) const GLYPH_W: u32 = 5;
/// Glyph height in cells.
pub(crate) const GLYPH_H: u32 = 7;
/// Blank columns between two glyphs, in cells.
pub(crate) const GLYPH_GAP: u32 = 1;

/// Rows of `ch`, top to bottom, with bit 4 as the leftmost column.
fn glyph(ch: char) -> Option<[u8; 7]> {
    let rows = match ch.to_ascii_uppercase() {
        'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        'C' => [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110],
        'D' => [0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110],
        'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'G' => [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b11111],
        'J' => [0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100],
        'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        'M' => [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001],
        'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        'Q' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101],
        'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'W' => [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001],
        'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],
        '0' => [0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110],
        '1' => [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        '2' => [0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111],
        '3' => [0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110],
        '4' => [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010],
        '5' => [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110],
        '6' => [0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110],
        '7' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000],
        '8' => [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110],
        '9' => [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100],
        '-' => [0b00000, 0b00000, 0b00000, 0b01110, 0b00000, 0b00000, 0b00000],
        '.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00100],
        ' ' => [0; 7],
        _ => return None,
    };
    Some(rows)
}

/// Width in pixels of `text` drawn at `scale` pixels per font cell.
pub(crate) fn text_width(text: &str, scale: u32) -> u32 {
    let cells = text.chars().count() as u32;
    if cells == 0 {
        return 0;
    }
    (cells * (GLYPH_W + GLYPH_GAP) - GLYPH_GAP) * scale
}

/// Height in pixels of any line drawn at `scale`.
pub(crate) fn text_height(scale: u32) -> u32 {
    GLYPH_H * scale
}

/// Whether the pixel `(px, py)` of a box whose top-left corner is the text origin carries ink.
pub(crate) fn ink_at(text: &str, px: i32, py: i32, scale: u32) -> bool {
    if scale == 0 || px < 0 || py < 0 {
        return false;
    }
    let scale = scale as i32;
    if py >= (GLYPH_H as i32) * scale {
        return false;
    }
    let advance = (GLYPH_W + GLYPH_GAP) as i32 * scale;
    let index = px / advance;
    let character = match text.chars().nth(index as usize) {
        Some(character) => character,
        None => return false,
    };
    let column = px - index * advance;
    if column >= (GLYPH_W as i32) * scale {
        return false;
    }
    let Some(rows) = glyph(character) else {
        return false;
    };
    let row = rows[(py / scale) as usize];
    row & (1 << (GLYPH_W - 1 - (column / scale) as u32)) != 0
}

/// Lit runs `(column, row from the top, length)` of `text` on a grid [`GLYPH_H`] rows high, and
/// the width of that grid in columns. Accents fold to plain capitals and characters the font does
/// not know are dropped, so a name in another script gives an empty grid. Names painted as
/// geometry (a shop board) are built from these.
pub fn text_runs(text: &str) -> (Vec<(u16, u16, u16)>, u16) {
    let chars: Vec<char> = crate::sign_board::normalize_board_text(text).chars().take(24).collect();
    let advance = (GLYPH_W + GLYPH_GAP) as u16;
    let mut runs = Vec::new();
    for row in 0..GLYPH_H as u16 {
        for (index, &ch) in chars.iter().enumerate() {
            let Some(rows) = glyph(ch) else { continue };
            let lit = |column: u16| rows[row as usize] & (1 << (GLYPH_W as u16 - 1 - column)) != 0;
            let mut column = 0;
            while column < GLYPH_W as u16 {
                if !lit(column) {
                    column += 1;
                    continue;
                }
                let start = column;
                while column < GLYPH_W as u16 && lit(column) {
                    column += 1;
                }
                runs.push((index as u16 * advance + start, row, column - start));
            }
        }
    }
    let width = (chars.len() as u16 * advance).saturating_sub(GLYPH_GAP as u16);
    (runs, width)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_letter_and_digit_has_a_glyph() {
        for ch in "SALIDAMETRCORKP0123456789-.".chars() {
            assert!(glyph(ch).is_some(), "missing glyph for {ch}");
        }
        assert!(glyph('?').is_none(), "unknown characters stay blank");
    }

    #[test]
    fn the_ink_falls_inside_the_box_the_width_reports() {
        let scale = 8;
        let width = text_width("SALIDA", scale);
        assert_eq!(width, (6 * 6 - 1) * scale);
        let mut rightmost = 0;
        for y in 0..text_height(scale) as i32 {
            for x in 0..width as i32 {
                if ink_at("SALIDA", x, y, scale) {
                    rightmost = rightmost.max(x);
                }
            }
        }
        assert!(rightmost < width as i32, "the last cell must stay inside");
        assert!(rightmost > width as i32 - 3 * scale as i32);
        assert!(!ink_at("SALIDA", -1, 0, scale));
        assert!(!ink_at("SALIDA", 0, text_height(scale) as i32, scale));
    }

    #[test]
    fn letters_are_filled_not_stroked() {
        let scale = 4;
        let width = text_width("META", scale);
        let height = text_height(scale);
        let ink = (0..height as i32)
            .flat_map(|y| (0..width as i32).map(move |x| (x, y)))
            .filter(|&(x, y)| ink_at("META", x, y, scale))
            .count();
        let fraction = ink as f32 / (width * height) as f32;
        assert!(
            (0.10..0.55).contains(&fraction),
            "a filled 5x7 line covers a minority of its box, got {fraction:.2}"
        );
    }
}
