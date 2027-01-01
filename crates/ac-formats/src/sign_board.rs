// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Painted village and junction boards (`S-200` direction boards and confirmation boards).
//!
//! A direction board lists, with an arrow each, the destinations a driver reaches by taking the
//! branches that leave a junction; a confirmation board lists the next villages with their road
//! distance in kilometres. Both are set in the road typeface, the one the town plates use, so a
//! board and the plate beside it are written in the same hand; the built-in bitmap font is the
//! fallback for a build without the typeface, so a plate is never exported blank.
//! The boards follow the Spanish convention: a white board with black text and arrows on
//! conventional roads, blue with white text on main roads.

use serde::{Deserialize, Serialize};

use crate::bitmap_font::{ink_at, text_height, text_width};
use crate::kn5::Kn5Texture;
use crate::sign_font::{SignFont, TextMask};
use crate::{AcFormatsError, Result};

/// Width of a painted board texture in pixels.
pub const BOARD_WIDTH: u32 = 1024;
/// Height of a painted board texture in pixels (2:1, matching the plate the mesh draws).
pub const BOARD_HEIGHT: u32 = 512;

/// Which way the arrow of a direction-board row points.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoardArrow {
    Left,
    Right,
    Ahead,
}

/// One line of a board: a destination name, optionally an arrow (direction board) or a
/// road distance in kilometres (confirmation board).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BoardRow {
    pub text: String,
    /// `Some` on a direction board, `None` on a confirmation board.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arrow: Option<BoardArrow>,
    /// Road distance in kilometres on a confirmation board.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_km: Option<u16>,
}

/// A whole board to paint. Rows are drawn top to bottom.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SignBoard {
    /// `true` for a blue main-road board, `false` for a white conventional-road board.
    pub blue: bool,
    pub rows: Vec<BoardRow>,
}

impl SignBoard {
    /// Whether the board carries any paintable text. A board with nothing to say is not posted.
    pub fn is_empty(&self) -> bool {
        self.rows
            .iter()
            .all(|row| !board_text_is_paintable(&row.text))
    }
}

/// Whether the bitmap font can set any of `text`: the accents fold to plain capitals and every
/// character it does not know is dropped, so a name written in another script paints nothing.
pub fn board_text_is_paintable(text: &str) -> bool {
    !normalize_board_text(text).is_empty()
}

/// Texture name of one board slot.
pub fn sign_board_texture_name(slot: usize) -> String {
    format!("sign_board_{slot}.png")
}

/// UV rectangle of a board face: the whole texture, since the plate and the texture share the
/// same 2:1 shape (unlike the town plates, which occupy a central band of a square-ish texture).
pub fn sign_board_uv() -> [f32; 4] {
    [0.0, 0.0, 1.0, 1.0]
}

/// Paints one texture per board, in slot order. Empty boards are skipped by the caller.
pub fn sign_board_textures(boards: &[SignBoard]) -> Result<Vec<Kn5Texture>> {
    let mut out = Vec::with_capacity(boards.len());
    for (slot, board) in boards.iter().enumerate() {
        out.push(Kn5Texture::new(
            sign_board_texture_name(slot),
            paint_sign_board(board)?,
        ));
    }
    Ok(out)
}

/// Maps the common Spanish accented letters to their plain capitals so the bitmap font can set
/// them, then keeps only the characters the font knows (letters, digits, hyphen, point, slash and
/// space). A name that survives this with no characters left is reported as unpaintable.
pub(crate) fn normalize_board_text(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.trim().chars() {
        let mapped = match ch {
            'á' | 'à' | 'â' | 'ä' => 'A',
            'é' | 'è' | 'ê' | 'ë' => 'E',
            'í' | 'ì' | 'î' | 'ï' => 'I',
            'ó' | 'ò' | 'ô' | 'ö' => 'O',
            'ú' | 'ù' | 'û' | 'ü' => 'U',
            'ñ' => 'N',
            'ç' => 'C',
            c => c.to_ascii_uppercase(),
        };
        let ok = mapped.is_ascii_alphanumeric() || matches!(mapped, '-' | '.' | '/' | ' ');
        if ok {
            out.push(mapped);
        }
    }
    out.trim().to_string()
}

/// Texture width of the arrow-shaped single-destination board. It is four times its height, the
/// same 4:1 shape as the plate, so the pointed end is painted at exactly the angle the mesh draws
/// (`DIRECTION_BOARD_ARROW_LENGTH_M` / `DIRECTION_BOARD_ARROW_HEIGHT_M` in the road solver).
pub const ARROW_BOARD_WIDTH: u32 = 1024;
/// Texture height of the arrow-shaped single-destination board.
pub const ARROW_BOARD_HEIGHT: u32 = 256;
/// Share of the texture width the painted point takes. It mirrors the mesh: the plate outline runs
/// from the tip to the start of the taper over half the plate height (`0,175 m` of `1,40 m`), which
/// is what makes the slanted edges 45°.
const ARROW_BOARD_TIP_FRACTION: f32 = 0.175 / 1.40;

/// The road typeface, loaded once for the whole build. `None` when it cannot be had (no cache and
/// no network): the board is then set with the built-in bitmap font, because a plate with no
/// letters is worse than a plate in the other hand.
fn road_font() -> Option<&'static SignFont> {
    static FONT: std::sync::OnceLock<Option<SignFont>> = std::sync::OnceLock::new();
    FONT.get_or_init(|| SignFont::load().ok()).as_ref()
}

/// How a run of text sits between the bounds it was given.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RunAlign {
    Left,
    Centre,
    Right,
}

/// Paints one run of text into a board: the road typeface when it is there, the bitmap font when it
/// is not. The run is laid between `x_left` and `x_right` and `max_h` tall, and the letters shrink
/// until they fit both, so a long name never runs under the arrow or past the frame.
#[allow(clippy::too_many_arguments)]
fn paint_run(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    text: &str,
    x_left: i32,
    x_right: i32,
    centre_y: i32,
    max_h: i32,
    align: RunAlign,
    color: [u8; 4],
) {
    let room = (x_right - x_left).max(1);
    let place = |run_w: i32| -> i32 {
        match align {
            RunAlign::Left => x_left,
            RunAlign::Centre => x_left + (room - run_w) / 2,
            RunAlign::Right => x_right - run_w,
        }
    };
    if let Some(font) = road_font() {
        let mut px = max_h.max(8) as f32;
        let mut mask = font.render_text(text, px);
        // The run shrinks until it fits the width it was given, arrow and distance included.
        while let Some(m) = &mask {
            if m.width as i32 <= room || px <= 8.0 {
                break;
            }
            px *= 0.92;
            mask = font.render_text(text, px);
        }
        // The em box of a typeface is taller than its letters are: set at the height of the row,
        // the ink of a name fills barely half of it. The run grows until its ink fills the row,
        // and stops there if it would no longer fit the width.
        if let Some(m) = &mask {
            if let Some((top, bottom)) = ink_rows(m) {
                let ink = bottom - top + 1;
                if (ink as i32) < max_h {
                    let target = px * max_h as f32 / ink as f32;
                    if let Some(grown) = font.render_text(text, target) {
                        if grown.width as i32 <= room {
                            mask = Some(grown);
                        }
                    }
                }
            }
        }
        if let Some(mask) = mask {
            let x = place(mask.width as i32);
            // The ink of the run, and not its em box, sits on the middle of the row: a name with
            // no descenders is centred by its letters.
            let y = match ink_rows(&mask) {
                Some((top, bottom)) => centre_y - (top + bottom) as i32 / 2,
                None => centre_y - mask.height as i32 / 2,
            };
            blit_mask(rgba, width, height, &mask, x, y, color);
            return;
        }
    }
    let mut scale = (max_h.max(1) as u32 / text_height(1)).clamp(1, 40);
    while scale > 1 && text_width(text, scale) as i32 > room {
        scale -= 1;
    }
    let x = place(text_width(text, scale) as i32);
    let y = centre_y - text_height(scale) as i32 / 2;
    blit(rgba, width, height, text, x, y, scale, color);
}

/// Paints a rendered text mask with its top-left corner at `(x0, y0)`, blending its coverage so the
/// strokes of the typeface stay smooth on the plate.
fn blit_mask(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    mask: &TextMask,
    x0: i32,
    y0: i32,
    color: [u8; 4],
) {
    for my in 0..mask.height as i32 {
        for mx in 0..mask.width as i32 {
            let coverage = mask.coverage[my as usize * mask.width as usize + mx as usize];
            if coverage == 0 {
                continue;
            }
            let x = x0 + mx;
            let y = y0 + my;
            if x < 0 || y < 0 || x >= width as i32 || y >= height as i32 {
                continue;
            }
            let offset = (y as usize * width + x as usize) * 4;
            let alpha = f32::from(coverage) / 255.0;
            for (channel, target) in color.iter().enumerate().take(3) {
                let base = f32::from(rgba[offset + channel]);
                rgba[offset + channel] =
                    (base * (1.0 - alpha) + f32::from(*target) * alpha).round() as u8;
            }
            rgba[offset + 3] = rgba[offset + 3].max(color[3]);
        }
    }
}

/// Paints a single-destination `S-200` board: the plate is the arrow, so the texture is the plate's
/// own outline filled with the name, with no arrow drawn inside it. Returns `None` when the board
/// is not one of these (more than one row, or a row with no direction), leaving it to the
/// rectangular painter.
fn paint_arrow_board(board: &SignBoard) -> Result<Option<Vec<u8>>> {
    let [row] = board.rows.as_slice() else {
        return Ok(None);
    };
    let Some(arrow) = row.arrow else {
        return Ok(None);
    };
    let text = normalize_board_text(&row.text);
    let (background, foreground) = if board.blue {
        ([18, 68, 134, 255], [255, 255, 255, 255])
    } else {
        ([242, 242, 238, 255], [26, 26, 26, 255])
    };

    let width = ARROW_BOARD_WIDTH;
    let height = ARROW_BOARD_HEIGHT;
    let mut rgba = vec![0u8; (width * height * 4) as usize];

    // The plate: a frame of `border` px around the arrow outline, painted in two steps (the whole
    // outline in the border colour, then the inside inset by the border).
    let border = 10.0_f32;
    let points = arrow_board_points(width, height, arrow, 0.0);
    fill_arrow_plate(&mut rgba, width, height, &points, foreground);
    let inner = arrow_board_points(
        width,
        height,
        arrow,
        border,
    );
    fill_arrow_plate(&mut rgba, width, height, &inner, background);

    // The name lives in the rectangular part of the plate only: the taper has no room for a letter
    // and would cut it in half. It is centred there and shrinks until it fits.
    let taper = (ARROW_BOARD_TIP_FRACTION * width as f32) as u32;
    let side_margin = (border as u32 + 12).min(height / 6);
    let (band_start, band_end) = match arrow {
        BoardArrow::Left => (taper, width),
        _ => (0, width - taper),
    };
    let usable_w = band_end
        .saturating_sub(band_start)
        .saturating_sub(2 * side_margin);
    // The name never grows past the middle band of the plate: a letter as tall as the plate would
    // run into the frame and read as a wall of pixels from the road.
    let usable_h = ((height as f32 - 2.0 * border) * 0.62) as u32;
    if !text.is_empty() && usable_w > 0 {
        paint_run(
            &mut rgba,
            width as usize,
            height as usize,
            &text,
            band_start as i32 + side_margin as i32,
            band_end as i32 - side_margin as i32,
            (height / 2) as i32,
            usable_h as i32,
            RunAlign::Centre,
            foreground,
        );
    }
    Ok(Some(encode_png(width, height, &rgba)?))
}

/// The arrow outline in pixel coordinates, inset by `inset` px on every side.
fn arrow_board_points(
    width: u32,
    height: u32,
    arrow: BoardArrow,
    inset: f32,
) -> Vec<[f32; 2]> {
    let (w, h) = (width as f32, height as f32);
    let (top, bottom) = (inset, h - inset);
    let left = inset;
    let right = w - inset;
    // The point takes its taper from the shape of the plate, so the painted border keeps the same
    // slant as the mesh even after the inset.
    let taper = (h - 2.0 * inset).min((w - 2.0 * inset) * ARROW_BOARD_TIP_FRACTION);
    let (flat_right, tip_x) = if matches!(arrow, BoardArrow::Left) {
        (left + taper, left)
    } else {
        (right - taper, right)
    };
    let mut points = if matches!(arrow, BoardArrow::Left) {
        vec![
            [flat_right, top],
            [left, (top + bottom) * 0.5],
            [flat_right, bottom],
            [right, bottom],
            [right, top],
        ]
    } else {
        vec![
            [left, top],
            [flat_right, top],
            [tip_x, (top + bottom) * 0.5],
            [flat_right, bottom],
            [left, bottom],
        ]
    };
    points.push(points[0]);
    points
}

/// Fills the arrow plate polygon in pixel coordinates (`+Y` down), one horizontal span per row.
fn fill_arrow_plate(
    rgba: &mut [u8],
    width: u32,
    height: u32,
    points: &[[f32; 2]],
    color: [u8; 4],
) {
    let min_y = points.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min).floor().max(0.0) as i32;
    let max_y = points
        .iter()
        .map(|p| p[1])
        .fold(f32::NEG_INFINITY, f32::max)
        .ceil()
        .min(height as f32) as i32;
    for y in min_y..max_y {
        let mut xs: Vec<i32> = Vec::new();
        for pair in points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let (lo_y, hi_y) = if a[1] <= b[1] { (a[1], b[1]) } else { (b[1], a[1]) };
            let yf = y as f32 + 0.5;
            if yf < lo_y || yf > hi_y || (hi_y - lo_y).abs() < 1e-3 {
                continue;
            }
            let t = (yf - a[1]) / (b[1] - a[1]);
            xs.push((a[0] + t * (b[0] - a[0])).round() as i32);
        }
        xs.sort_unstable();
        for span in xs.as_chunks::<2>().0 {
            let x0 = span[0].max(0);
            let x1 = span[1].min(width as i32);
            for x in x0..x1 {
                if x < 0 || x >= width as i32 || y < 0 || y >= height as i32 {
                    continue;
                }
                let offset = ((y as u32 * width + x as u32) * 4) as usize;
                rgba[offset..offset + 4].copy_from_slice(&color);
            }
        }
    }
}

fn paint_sign_board(board: &SignBoard) -> Result<Vec<u8>> {
    if let Some(texture) = paint_arrow_board(board)? {
        return Ok(texture);
    }

    let (background, foreground) = if board.blue {
        ([18, 68, 134, 255], [255, 255, 255, 255])
    } else {
        ([242, 242, 238, 255], [26, 26, 26, 255])
    };

    let width = BOARD_WIDTH as usize;
    let height = BOARD_HEIGHT as usize;
    let mut rgba = vec![0u8; width * height * 4];
    for px in rgba.chunks_exact_mut(4) {
        px.copy_from_slice(&background);
    }

    // Border, drawn as a frame.
    let border = 10_u32;
    fill_rect(
        &mut rgba,
        width,
        height,
        0,
        0,
        width as u32,
        border,
        foreground,
    );
    fill_rect(
        &mut rgba,
        width,
        height,
        0,
        height as u32 - border,
        width as u32,
        height as u32,
        foreground,
    );
    fill_rect(
        &mut rgba,
        width,
        height,
        0,
        border,
        border,
        height as u32 - border,
        foreground,
    );
    fill_rect(
        &mut rgba,
        width,
        height,
        width as u32 - border,
        border,
        width as u32,
        height as u32 - border,
        foreground,
    );

    let margin = border + 18;
    let rows = board.rows.len().max(1);
    let usable_top = margin as i32;
    let usable_bottom = height as i32 - margin as i32;
    let row_h = (usable_bottom - usable_top) / rows as i32;

    for (index, row) in board.rows.iter().enumerate() {
        let text = normalize_board_text(&row.text);
        if text.is_empty() {
            continue;
        }
        let row_cy = usable_top + row_h * index as i32 + row_h / 2;

        // A row is drawn as tall as its band allows (capped so a single name does not turn into a
        // wall of pixels) and shrinks until it fits the width left beside the arrow and the
        // distance. The arrow takes its size from the letters, so a short name never ends up as a
        // small word beside a huge arrow.
        let distance = row.distance_km.map(|km| km.max(1).to_string());
        let inner_w = width as i32 - 2 * margin as i32;
        let mut scale = ((row_h as u32 * 3 / 5) / text_height(1)).clamp(1, 22);
        let layout = |scale: u32| -> (i32, i32) {
            let text_h = text_height(scale) as i32;
            let reserved = if row.arrow.is_some() { text_h * 2 } else { 0 };
            let km_w = distance
                .as_ref()
                .map(|km| text_width(km, scale) as i32 + text_h)
                .unwrap_or(0);
            (reserved, inner_w - reserved - km_w)
        };
        while scale > 1 && text_width(&text, scale) as i32 > layout(scale).1 {
            scale -= 1;
        }
        let (reserved, _) = layout(scale);
        let text_h = text_height(scale) as i32;

        match row.arrow {
            Some(arrow) => {
                // Arrow left, text to its right, both of the same height.
                let arrow_cx = margin as i32 + reserved * 2 / 5;
                let arrow_half = (text_h as u32 * 7 / 10).max(4);
                draw_arrow(&mut rgba, width, height, arrow_cx, row_cy, arrow_half, arrow, foreground);
                paint_run(
                    &mut rgba,
                    width,
                    height,
                    &text,
                    margin as i32 + reserved,
                    width as i32 - margin as i32,
                    row_cy,
                    text_h,
                    RunAlign::Left,
                    foreground,
                );
            }
            None => {
                let km_room = distance
                    .as_ref()
                    .map(|_| text_h + 8)
                    .unwrap_or(0);
                paint_run(
                    &mut rgba,
                    width,
                    height,
                    &text,
                    margin as i32,
                    width as i32 - margin as i32 - km_room,
                    row_cy,
                    text_h,
                    RunAlign::Left,
                    foreground,
                );
                if let Some(km) = &distance {
                    paint_run(
                        &mut rgba,
                        width,
                        height,
                        km,
                        width as i32 - margin as i32 - km_room,
                        width as i32 - margin as i32,
                        row_cy,
                        text_h,
                        RunAlign::Right,
                        foreground,
                    );
                }
            }
        }
    }

    encode_png(BOARD_WIDTH, BOARD_HEIGHT, &rgba)
}

/// Fills an axis-aligned pixel rectangle `[x0, x1) x [y0, y1)`.
#[allow(clippy::too_many_arguments)]
fn fill_rect(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    x0: u32,
    y0: u32,
    x1: u32,
    y1: u32,
    color: [u8; 4],
) {
    let x0 = x0.min(width as u32);
    let x1 = x1.min(width as u32);
    let y0 = y0.min(height as u32);
    let y1 = y1.min(height as u32);
    for y in y0..y1 {
        for x in x0..x1 {
            let offset = ((y as usize * width + x as usize) * 4) as usize;
            rgba[offset..offset + 4].copy_from_slice(&color);
        }
    }
}

/// Top and bottom rows of a mask that carry any ink, `None` when it carries none.
fn ink_rows(mask: &TextMask) -> Option<(u32, u32)> {
    let stride = mask.width as usize;
    let mut top = None;
    let mut bottom = 0_u32;
    for y in 0..mask.height as usize {
        let row = &mask.coverage[y * stride..(y + 1) * stride];
        if row.iter().any(|coverage| *coverage > 0) {
            if top.is_none() {
                top = Some(y as u32);
            }
            bottom = y as u32;
        }
    }
    top.map(|top| (top, bottom))
}

/// Paints `text` with its top-left corner at `(origin_x, origin_y)`.
fn blit(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    text: &str,
    origin_x: i32,
    origin_y: i32,
    scale: u32,
    color: [u8; 4],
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
            rgba[offset..offset + 4].copy_from_slice(&color);
        }
    }
}

/// Draws a filled arrow (chevron with a stem) pointing `direction`, centred at `(cx, cy)` with a
/// half-extent `size` in pixels.
fn draw_arrow(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    cx: i32,
    cy: i32,
    size: u32,
    direction: BoardArrow,
    color: [u8; 4],
) {
    let s = size as f32;
    let points: [[f32; 2]; 7] = match direction {
        BoardArrow::Ahead => [
            [0.0, -s],
            [-0.5 * s, -0.15 * s],
            [-0.16 * s, -0.15 * s],
            [-0.16 * s, 0.6 * s],
            [0.16 * s, 0.6 * s],
            [0.16 * s, -0.15 * s],
            [0.5 * s, -0.15 * s],
        ],
        BoardArrow::Left => [
            [-s, 0.0],
            [-0.15 * s, -0.5 * s],
            [-0.15 * s, -0.16 * s],
            [0.6 * s, -0.16 * s],
            [0.6 * s, 0.16 * s],
            [-0.15 * s, 0.16 * s],
            [-0.15 * s, 0.5 * s],
        ],
        BoardArrow::Right => [
            [s, 0.0],
            [0.15 * s, -0.5 * s],
            [0.15 * s, -0.16 * s],
            [-0.6 * s, -0.16 * s],
            [-0.6 * s, 0.16 * s],
            [0.15 * s, 0.16 * s],
            [0.15 * s, 0.5 * s],
        ],
    };
    fill_polygon(rgba, width, height, cx, cy, &points, color);
}

/// Fills a convex polygon given as points relative to `(cx, cy)` in pixel space (+Y down).
fn fill_polygon(
    rgba: &mut [u8],
    width: usize,
    height: usize,
    cx: i32,
    cy: i32,
    points: &[[f32; 2]],
    color: [u8; 4],
) {
    let min_y = points.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min).floor() as i32;
    let max_y = points.iter().map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max).ceil() as i32;
    for y in min_y..=max_y {
        // Horizontal scanline: gather intersections with the polygon edges.
        let mut xs: Vec<i32> = Vec::new();
        for i in 0..points.len() {
            let a = points[i];
            let b = points[(i + 1) % points.len()];
            let (lo_y, hi_y) = if a[1] <= b[1] { (a[1], b[1]) } else { (b[1], a[1]) };
            let yf = y as f32 + 0.5;
            if yf < lo_y || yf > hi_y || (hi_y - lo_y).abs() < 1e-3 {
                continue;
            }
            let t = (yf - a[1]) / (b[1] - a[1]);
            let x = a[0] + t * (b[0] - a[0]);
            xs.push((x + cx as f32).round() as i32);
        }
        xs.sort_unstable();
        for pair in xs.chunks_exact(2) {
            let x0 = pair[0].max(0);
            let x1 = pair[1].min(width as i32);
            for x in x0..x1 {
                let py = cy + y;
                if x < 0 || py < 0 || x >= width as i32 || py >= height as i32 {
                    continue;
                }
                let offset = ((py as usize * width + x as usize) * 4) as usize;
                rgba[offset..offset + 4].copy_from_slice(&color);
            }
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

    fn ink_fraction(rgba: &[u8], width: u32, height: u32, color: [u8; 4]) -> f32 {
        let hits = (0..height)
            .flat_map(|y| (0..width).map(move |x| (x, y)))
            .filter(|&(x, y)| pixel(rgba, width, x, y) == color)
            .count();
        hits as f32 / (width * height) as f32
    }

    /// Writes sample boards next to the build for a look by eye; run with `--ignored`.
    #[test]
    #[ignore = "writes PNGs for a visual check"]
    fn write_boards_for_a_look() {
        let row = |text: &str, arrow, km| BoardRow { text: text.to_string(), arrow, distance_km: km };
        let samples = [
            vec![row("VILLA", Some(BoardArrow::Left), None)],
            vec![row("VILLA ALTA", Some(BoardArrow::Left), None), row("CASA BAJA DEL RIO", Some(BoardArrow::Right), None)],
            vec![row("VILLA", None, Some(10)), row("CASA BAJA", None, Some(15)), row("MONTE", None, Some(18))],
        ];
        for (i, rows) in samples.into_iter().enumerate() {
            let png = paint_sign_board(&SignBoard { blue: false, rows }).expect("board");
            std::fs::write(std::env::temp_dir().join(format!("board_look_{i}.png")), png).expect("write");
        }
    }

    #[test]
    fn a_single_short_name_is_set_large_enough_to_read_from_the_road() {
        let board = SignBoard {
            blue: false,
            rows: vec![BoardRow {
                text: "VILLA".to_string(),
                arrow: Some(BoardArrow::Left),
                distance_km: None,
            }],
        };
        let (w, h, rgba) = decode(&paint_sign_board(&board).expect("board"));
        let black = [26, 26, 26, 255];
        // Ink rows of the right half (the name, clear of the arrow), inside the border.
        let inked: Vec<u32> = (20..h - 20)
            .filter(|&y| (w / 2..w - 20).any(|x| pixel(&rgba, w, x, y) == black))
            .collect();
        let tall = inked.last().copied().unwrap_or(0) - inked.first().copied().unwrap_or(0);
        assert!(
            tall as f32 > 0.25 * h as f32,
            "the name is only {tall} px tall on a {h} px board"
        );
        // And the arrow does not swallow half the plate.
        let arrow_cols = (20..w / 2)
            .take_while(|&x| (20..h - 20).any(|y| pixel(&rgba, w, x, y) == black))
            .count() as u32;
        assert!(arrow_cols < w / 3, "the arrow takes {arrow_cols} of {w} px");
    }

    #[test]
    fn a_single_destination_board_paints_the_arrow_plate_itself() {
        let board = |arrow| SignBoard {
            blue: false,
            rows: vec![BoardRow {
                text: "VILLA".to_string(),
                arrow: Some(arrow),
                distance_km: None,
            }],
        };
        let (w, h, rgba) = decode(&paint_sign_board(&board(BoardArrow::Left)).expect("board"));
        assert_eq!((w, h), (ARROW_BOARD_WIDTH, ARROW_BOARD_HEIGHT));
        let paper = [242, 242, 238, 255];
        let ink = [26, 26, 26, 255];
        // Leftmost painted pixel of a row: the plate's own edge at that height.
        let leading_edge = |rgba: &[u8], y: u32| {
            (0..w).find(|&x| {
                let p = pixel(rgba, w, x, y);
                p == paper || p == ink
            })
        };

        // The plate is a point on the left: at mid height its edge starts at the first columns,
        // near the top it has only moved in a long way.
        assert!(
            leading_edge(&rgba, h / 2).unwrap_or(w) < 3,
            "the tip reaches the left edge"
        );
        assert!(
            leading_edge(&rgba, 2).unwrap_or(0) > 60,
            "the top edge only starts past the taper"
        );

        // And the other way round: the right board is the mirror image.
        let (w2, h2, rgba2) = decode(&paint_sign_board(&board(BoardArrow::Right)).expect("board"));
        assert_eq!((w2, h2), (ARROW_BOARD_WIDTH, ARROW_BOARD_HEIGHT));
        let trailing_edge = |rgba: &[u8], y: u32| {
            (0..w2).rev().find(|&x| {
                let p = pixel(rgba, w2, x, y);
                p == paper || p == ink
            })
        };
        assert!(
            trailing_edge(&rgba2, h2 / 2).unwrap_or(0) >= w2 - 3,
            "its tip reaches the right edge"
        );
        assert!(
            trailing_edge(&rgba2, 2).unwrap_or(w2) < w2 - 60,
            "its top edge only starts past the taper"
        );
    }

    #[test]
    fn the_arrow_board_carries_the_name_inside_the_flat_part_of_the_plate() {
        let board = |text: &str| SignBoard {
            blue: false,
            rows: vec![BoardRow {
                text: text.to_string(),
                arrow: Some(BoardArrow::Left),
                distance_km: None,
            }],
        };
        let (w, h, rgba) = decode(&paint_sign_board(&board("VILLA")).expect("board"));
        let (_wn, _hn, plain) = decode(&paint_sign_board(&board("")).expect("board"));
        let ink = [26, 26, 26, 255];
        // The name is legible: its ink covers a real share of the plate, not a few stray pixels.
        let inked = (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .filter(|&(x, y)| pixel(&rgba, w, x, y) == ink)
            .count();
        let share = inked as f32 / (w * h) as f32;
        assert!(share > 0.02, "the name is painted, ink share {share:.3}");

        // The taper is painted by the plate alone: the same board with no name paints exactly the
        // same pixels there, so no letter ever runs into the point.
        let taper_end = (ARROW_BOARD_TIP_FRACTION * w as f32) as u32;
        let letters_in_taper = (0..h)
            .flat_map(|y| (0..=taper_end).map(move |x| (x, y)))
            .filter(|&(x, y)| pixel(&rgba, w, x, y) != pixel(&plain, w, x, y))
            .count();
        assert_eq!(
            letters_in_taper, 0,
            "the name is kept inside the flat part of the plate"
        );
    }

    #[test]
    fn a_long_name_shrinks_to_fit_the_flat_part_of_the_arrow() {
        let board = SignBoard {
            blue: false,
            rows: vec![BoardRow {
                text: "CASA BAJA DEL RIO DE ARRIBA".to_string(),
                arrow: Some(BoardArrow::Right),
                distance_km: None,
            }],
        };
        let (w, h, rgba) = decode(&paint_sign_board(&board).expect("board"));
        let ink = [26, 26, 26, 255];
        assert!(
            ink_fraction(&rgba, w, h, ink) > 0.01,
            "the long name is still painted somewhere"
        );
        // The name is squeezed into the flat part of the plate: compared with the same board with
        // no name, nothing at all is added inside the painted point.
        let mut blank = board.clone();
        blank.rows[0].text = String::new();
        let (_wn, _hn, plain) = decode(&paint_sign_board(&blank).expect("board"));
        let taper_start = w - (ARROW_BOARD_TIP_FRACTION * w as f32) as u32;
        let letters_in_taper = (0..h)
            .flat_map(|y| (taper_start..w).map(move |x| (x, y)))
            .filter(|&(x, y)| pixel(&rgba, w, x, y) != pixel(&plain, w, x, y))
            .count();
        assert_eq!(
            letters_in_taper, 0,
            "the long name never runs out into the point"
        );
    }

    #[test]
    fn a_two_row_direction_board_stays_rectangular() {
        let board = SignBoard {
            blue: false,
            rows: vec![
                BoardRow {
                    text: "VILLA ALTA".to_string(),
                    arrow: Some(BoardArrow::Left),
                    distance_km: None,
                },
                BoardRow {
                    text: "CASA BAJA".to_string(),
                    arrow: Some(BoardArrow::Right),
                    distance_km: None,
                },
            ],
        };
        let (w, h, _rgba) = decode(&paint_sign_board(&board).expect("board"));
        assert_eq!((w, h), (BOARD_WIDTH, BOARD_HEIGHT), "the multi-row board keeps its 2:1 texture");
    }

    #[test]
    fn a_white_board_paints_black_text_and_arrows() {
        let board = SignBoard {
            blue: false,
            rows: vec![
                BoardRow {
                    text: "VILLA ALTA".to_string(),
                    arrow: Some(BoardArrow::Left),
                    distance_km: None,
                },
                BoardRow {
                    text: "CASA BAJA".to_string(),
                    arrow: Some(BoardArrow::Right),
                    distance_km: None,
                },
            ],
        };
        let bytes = paint_sign_board(&board).expect("board");
        let (w, h, rgba) = decode(&bytes);
        assert_eq!((w, h), (BOARD_WIDTH, BOARD_HEIGHT));
        let black = [26, 26, 26, 255];
        assert!(
            ink_fraction(&rgba, w, h, black) > 0.02,
            "the board must carry visible text and arrows"
        );
        assert_eq!(pixel(&rgba, w, w / 2, 1), black, "the border is painted");
    }

    #[test]
    fn a_blue_board_paints_white_text() {
        let board = SignBoard {
            blue: true,
            rows: vec![BoardRow {
                text: "NORTE".to_string(),
                arrow: Some(BoardArrow::Ahead),
                distance_km: None,
            }],
        };
        let bytes = paint_sign_board(&board).expect("board");
        let (w, _h, rgba) = decode(&bytes);
        assert_eq!(pixel(&rgba, w, w / 2, 1), [255, 255, 255, 255]);
        // The white frame runs along the whole rim, so the background shows only inside it.
        assert_eq!(pixel(&rgba, w, 20, 20), [18, 68, 134, 255]);
        // And the row's text is painted white on that blue.
        let white_ink = ink_fraction(&rgba, w, _h, [255, 255, 255, 255]);
        assert!(
            white_ink > 0.05,
            "a blue board carries white text and arrows: {white_ink}"
        );
    }

    #[test]
    fn a_confirmation_board_paints_road_distances() {
        let board = SignBoard {
            blue: false,
            rows: vec![
                BoardRow {
                    text: "ALDEA".to_string(),
                    arrow: None,
                    distance_km: Some(12),
                },
                BoardRow {
                    text: "PUEBLO".to_string(),
                    arrow: None,
                    distance_km: Some(18),
                },
            ],
        };
        let bytes = paint_sign_board(&board).expect("board");
        let (w, h, rgba) = decode(&bytes);
        // The kilometres must carry ink near the right edge (right-aligned).
        let black = [26, 26, 26, 255];
        let mut right_ink = 0;
        for y in 0..h {
            for x in (w * 3 / 4)..w {
                if pixel(&rgba, w, x, y) == black {
                    right_ink += 1;
                }
            }
        }
        assert!(right_ink > 100, "kilometres are right-aligned: {right_ink} ink px");
    }

    #[test]
    fn accents_are_normalized_and_unknown_characters_dropped() {
        assert_eq!(normalize_board_text("Peñíscola"), "PENISCOLA");
        assert_eq!(normalize_board_text("  máría  "), "MARIA");
        assert_eq!(normalize_board_text("Casa/Cueva"), "CASA/CUEVA");
    }

    #[test]
    fn a_name_the_font_cannot_set_is_not_a_paintable_board() {
        assert!(board_text_is_paintable("ALDEA"));
        assert!(!board_text_is_paintable("   "));
        assert!(!board_text_is_paintable("ΑΘΗΝΑ"));
        let unpaintable = SignBoard {
            blue: false,
            rows: vec![BoardRow {
                text: "ΑΘΗΝΑ".to_string(),
                arrow: Some(BoardArrow::Left),
                distance_km: None,
            }],
        };
        assert!(unpaintable.is_empty(), "a board with no settable text is blank");
    }
}
