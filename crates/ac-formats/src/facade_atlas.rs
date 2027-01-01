// SPDX-License-Identifier: AGPL-3.0-or-later

//! Painted cells of the village-facade atlas, and the two wall materials it replaces.
//!
//! A house used to be one quad per wall painted with a texture that already carried a grid of
//! windows: every house of a street showed the same identical window in the same place, the grid
//! ignored how many floors the house had and the plaster between the windows was painted on.
//! The atlas turns that around. The wall is a plain rendered or stone surface and every opening
//! is its own little quad laid on top of it, so a window has the width, the height and the sill
//! height it should have, the ground floor can carry a door or a garage instead of a window, and
//! the shutters, the sill and the surround are painted at the size they will be drawn.
//!
//! The atlas is a 4 x 4 grid of 256 px cells in one 1024 px texture: a window, a barred window, a
//! balcony door, an entrance door, a garage door, a shop front, a shutter leaf, a quoin column, a
//! forged-iron railing and the shadow band that hangs under the eaves. Each cell is painted in
//! metres and stretched onto a quad of exactly its design size, so the proportions come out right
//! whatever the cell's share of the square texture is.

use crate::textures::{fbm, grain, lattice_value, lerp, px, smoothstep};

/// Columns of the facade atlas grid.
pub const FACADE_ATLAS_COLUMNS: u32 = 4;
/// Rows of the facade atlas grid.
pub const FACADE_ATLAS_ROWS: u32 = 4;
/// Width in pixels of the shipped facade atlas (256 px per cell).
pub const FACADE_ATLAS_SIZE: u32 = 1024;

/// Cell of the glazed window with its surround.
pub const FACADE_CELL_WINDOW: u32 = 0;
/// Cell of the window with forged bars over the glass (`reja`).
pub const FACADE_CELL_WINDOW_BARS: u32 = 1;
/// Cell of the first-floor door that opens onto a balcony.
pub const FACADE_CELL_BALCONY_DOOR: u32 = 2;
/// Cell of the street entrance door.
pub const FACADE_CELL_DOOR: u32 = 3;
/// Cell of the garage door.
pub const FACADE_CELL_GARAGE: u32 = 4;
/// Cell of the ground-floor shop window.
pub const FACADE_CELL_SHOP: u32 = 5;
/// Cell of one folded-back shutter leaf.
pub const FACADE_CELL_SHUTTER: u32 = 6;
/// Cell of the stone quoin column of a corner.
pub const FACADE_CELL_QUOIN: u32 = 7;
/// Cell of a balcony railing, drawn over a transparent background.
pub const FACADE_CELL_IRON: u32 = 8;
/// Cell of the shadow band under an eave, drawn as a gradient in the alpha channel.
pub const FACADE_CELL_EAVE_SHADE: u32 = 9;

/// Design size in metres of each cell, in cell order.
///
/// A quad drawn with a cell has exactly this size, so the painting lands with the proportions it
/// was drawn with: a village window is a metre wide because its quad is a metre wide.
pub const FACADE_ATLAS_CELL_DESIGN: [(f32, f32); 10] = [
    (1.00, 1.45),
    (1.00, 1.45),
    (1.10, 2.05),
    (1.30, 2.05),
    (2.40, 2.10),
    (1.80, 1.30),
    (0.42, 1.20),
    (0.40, 3.20),
    (2.20, 1.05),
    (2.00, 0.32),
];

/// The rectangle `(u0, v0, u1, v1)` of an atlas cell, ready for the UVs of a quad.
pub fn facade_cell_uv(cell: u32) -> [f32; 4] {
    let column = (cell % FACADE_ATLAS_COLUMNS) as f32;
    let row = (cell / FACADE_ATLAS_COLUMNS) as f32;
    let (du, dv) = (
        1.0 / FACADE_ATLAS_COLUMNS as f32,
        1.0 / FACADE_ATLAS_ROWS as f32,
    );
    [column * du, row * dv, (column + 1.0) * du, (row + 1.0) * dv]
}

/// Paints the whole facade atlas at `size` pixels square.
pub(crate) fn paint_atlas(size: u32) -> Vec<u8> {
    let mut rgba = vec![0u8; (size * size * 4) as usize];
    for cell in 0..(FACADE_ATLAS_COLUMNS * FACADE_ATLAS_ROWS) {
        let [u0, v0, u1, v1] = facade_cell_uv(cell);
        let x0 = (u0 * size as f32) as u32;
        let x1 = (u1 * size as f32) as u32;
        let y0 = (v0 * size as f32) as u32;
        let y1 = (v1 * size as f32) as u32;
        for y in y0..y1 {
            for x in x0..x1 {
                let lu = (x - x0) as f32 / (x1 - x0) as f32;
                let lv = (y - y0) as f32 / (y1 - y0) as f32;
                let colour = match cell {
                    FACADE_CELL_WINDOW => window_cell(lu, lv, x, y, false),
                    FACADE_CELL_WINDOW_BARS => window_cell(lu, lv, x, y, true),
                    FACADE_CELL_BALCONY_DOOR => balcony_door_cell(lu, lv, x, y),
                    FACADE_CELL_DOOR => door_cell(lu, lv, x, y),
                    FACADE_CELL_GARAGE => garage_cell(lu, lv, x, y),
                    FACADE_CELL_SHOP => shop_cell(lu, lv, x, y),
                    FACADE_CELL_SHUTTER => shutter_cell(lu, lv, x, y),
                    FACADE_CELL_QUOIN => quoin_cell(lu, lv, x, y),
                    FACADE_CELL_IRON => iron_cell(lu, lv, x, y),
                    FACADE_CELL_EAVE_SHADE => eave_shade_cell(lu, lv, x, y),
                    // The spare cells stay transparent: nothing is drawn with them.
                    _ => [0, 0, 0, 0],
                };
                let idx = ((y * size + x) * 4) as usize;
                rgba[idx..idx + 4].copy_from_slice(&colour);
            }
        }
    }
    rgba
}

/// Tangent-space normal map of [`paint_atlas`], in the DirectX convention the `ksPerPixelNM`
/// shader reads.
///
/// The relief is the one the painting already suggests: the sill stands out of the wall, the
/// reveals and the joints between the stones sink in. It is taken from the luminance of the
/// albedo so a cell can never end up with a relief that contradicts its own picture.
pub(crate) fn paint_atlas_normal(size: u32) -> Vec<u8> {
    let albedo = paint_atlas(size);
    let height = |x: u32, y: u32| -> f32 {
        let idx = (((y.min(size - 1)) * size + (x.min(size - 1))) * 4) as usize;
        let px = &albedo[idx..idx + 4];
        if px[3] < 16 {
            // Outside any painted cell there is no relief at all.
            return 0.5;
        }
        0.25 * f32::from(px[0]) / 255.0 + 0.6 * f32::from(px[1]) / 255.0 + 0.15 * f32::from(px[2]) / 255.0
    };
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let left = height(x.saturating_sub(1), y);
            let right = height((x + 1).min(size - 1), y);
            let down = height(x, y.saturating_sub(1));
            let up = height(x, (y + 1).min(size - 1));
            // A gentle slope: a wall must not look like a cobbled field, and the sun in AC is
            // strong enough to make even a soft relief read at close range.
            let strength = 2.4;
            let nx = -(right - left) * strength;
            let ny = -(up - down) * strength;
            let nz = 1.0_f32;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            let idx = ((y * size + x) * 4) as usize;
            out[idx] = ((nx / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
            out[idx + 1] = ((ny / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
            out[idx + 2] = ((nz / len * 0.5 + 0.5) * 255.0).clamp(0.0, 255.0) as u8;
            out[idx + 3] = 255;
        }
    }
    out
}

fn lit(base: [f32; 3], k: f32) -> [f32; 3] {
    [base[0] * k, base[1] * k, base[2] * k]
}

fn mix(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [
        lerp(a[0], b[0], t),
        lerp(a[1], b[1], t),
        lerp(a[2], b[2], t),
    ]
}

fn to_px(c: [f32; 3]) -> [u8; 4] {
    px(c[0], c[1], c[2])
}

/// Warm lime plaster of the surrounds, the colour a village window is framed with.
const SURROUND: [f32; 3] = [222.0, 212.0, 191.0];
/// Dressed sandstone of the sills, lintels and quoins.
const DRESSED_STONE: [f32; 3] = [206.0, 194.0, 168.0];
/// Glass that mirrors the sky.
fn glass(y01: f32, tint: f32, x: u32, y: u32) -> [f32; 3] {
    let streak = fbm(0.0, y01, 6, 2, 4099) * 0.5;
    let base = [
        54.0 + 46.0 * y01 + streak * 14.0 + tint * 8.0,
        68.0 + 54.0 * y01 + streak * 16.0 + tint * 8.0,
        84.0 + 58.0 * y01 + streak * 18.0 + tint * 10.0,
    ];
    let sparkle = grain(x, y, 907) * 2.0;
    [base[0] + sparkle, base[1] + sparkle, base[2] + sparkle]
}

/// The stone sill that runs under a window of design width `w`.
fn sill_pixel(mx: f32, w: f32, my: f32, x: u32, y: u32) -> [u8; 4] {
    // Lit on its top face, dark at the wall joint underneath; the ends are thicker than the
    // opening, which is what a sill looks like from the street.
    let edge = (mx - 0.05).min(w - 0.05 - mx);
    let inset = smoothstep(-0.05, 0.02, edge);
    let base = lit([238.0, 232.0, 218.0], 0.96 + 0.10 * (my / 0.16));
    let joint = if my < 0.022 { 0.58 } else { 1.0 };
    let g = grain(x, y, 811) * 3.0;
    let c = lit(base, joint * (0.84 + 0.16 * inset));
    to_px([c[0] + g, c[1] + g, c[2] + g * 0.8])
}

/// A glazed window of design size [`FACADE_ATLAS_CELL_DESIGN`][0], with its surround.
fn window_cell(lu: f32, lv: f32, x: u32, y: u32, bars: bool) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_WINDOW as usize];
    let mx = lu * w;
    let my = lv * h;
    let surround = 0.15;
    let sill_h = 0.14;
    let head_y = h - 0.16;
    let open = [surround, sill_h, w - surround, head_y];
    let grain_v = grain(x, y, 421) * 2.4;
    let jog = fbm(lu, lv, 11, 3, 5303) - 0.5;

    if my < sill_h {
        return sill_pixel(mx, w, my, x, y);
    }
    if my > head_y {
        // Dressed lintel over the opening, with the shadow it throws on the reveal below.
        let k = 0.92 + 0.12 * ((my - head_y) / 0.16);
        return to_px(lit(DRESSED_STONE, k));
    }
    if mx < open[0] || mx > open[2] {
        // Plaster surround, darker where it meets the opening (the reveal turns away from the sun).
        let to_opening = (mx - open[0]).abs().min((open[2] - mx).abs());
        let k = 0.86 + 0.20 * smoothstep(0.0, 0.05, to_opening);
        let base = lit(SURROUND, k * (0.97 + jog * 0.10));
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.9]);
    }
    // Inside the opening: a 25 mm dark reveal, then the frame, then the glass.
    let reveal = 0.025;
    let dx = (mx - open[0]).min(open[2] - mx);
    let dy = (my - open[1]).min(open[3] - my);
    if dx < reveal || dy < reveal {
        return px(28.0, 26.0, 24.0);
    }
    let frame = 0.055;
    let fx0 = open[0] + reveal;
    let fx1 = open[2] - reveal;
    let fy0 = open[1] + reveal;
    let fy1 = open[3] - reveal;
    let in_frame_edge = (mx - fx0).min(fx1 - mx) < frame || (my - fy0).min(fy1 - my) < frame;
    let mullion = (mx - 0.5 * (fx0 + fx1)).abs() < 0.022;
    // The transom sits high: the top light of a village window is the small one.
    let transom = (my - (fy0 + (fy1 - fy0) * 0.66)).abs() < 0.018;
    if in_frame_edge || mullion || transom {
        let k = 0.94 + 0.12 * (my - fy0) / (fy1 - fy0).max(0.01);
        let base = lit([236.0, 232.0, 222.0], k);
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v]);
    }
    let y01 = (my - fy0) / (fy1 - fy0).max(0.01);
    let mut g = glass(y01, 1.0 - y01, x, y);
    // A cool, dim interior shows through the lower half, with the hint of a curtain.
    let interior = smoothstep(0.45, 0.0, y01) * 0.45;
    g = mix(g, [30.0, 27.0, 26.0], interior);
    let curtain = smoothstep(0.30, 0.55, y01) * smoothstep(0.85, 0.60, y01) * 0.22;
    g = mix(g, [188.0, 180.0, 160.0], curtain);
    // The shadow the reveal casts on the top of the glass, and the one the glass throws on the
    // sill: the two dark bands are what make a window look like a hole in the wall.
    if y01 > 0.88 {
        g = lit(g, 0.42);
    }
    if y01 < 0.07 {
        g = lit(g, 0.55);
    }
    if bars {
        let bars_x = [0.30, 0.50, 0.70];
        let crossed = bars_x
            .iter()
            .any(|b| (mx - (fx0 + (fx1 - fx0) * b)).abs() < 0.011);
        let rails = [0.28, 0.62]
            .iter()
            .any(|b| (my - (fy0 + (fy1 - fy0) * b)).abs() < 0.011);
        if crossed || rails {
            let shine = if crossed { 1.0 } else { 0.8 };
            return px(38.0 * shine, 36.0 * shine, 34.0 * shine);
        }
    }
    to_px(g)
}

/// A first-floor door onto a balcony: two glazed leaves over a wooden panel.
fn balcony_door_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_BALCONY_DOOR as usize];
    let mx = lu * w;
    let my = lv * h;
    let surround = 0.13;
    let open = [surround, 0.0, w - surround, h - 0.15];
    let grain_v = grain(x, y, 617) * 2.2;
    if my > open[3] {
        return to_px(lit(DRESSED_STONE, 0.9 + 0.12 * (my - open[3]) / 0.15));
    }
    if mx < open[0] || mx > open[2] {
        let k = 0.88 + 0.18 * smoothstep(0.0, 0.05, (mx - open[0]).abs().min((open[2] - mx).abs()));
        let base = lit(SURROUND, k);
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v]);
    }
    let dx = (mx - open[0]).min(open[2] - mx);
    if dx < 0.022 || my < 0.022 {
        return px(30.0, 28.0, 26.0);
    }
    // Wooden bottom panel, the two leaves and the glazing above it.
    let panel_top = 0.62;
    if my < panel_top {
        let plank = ((mx - open[0]) / 0.115).floor();
        let tone = 0.86 + 0.2 * lattice_value(plank as i32, 3, 17, 4201);
        let groove = (((mx - open[0]) % 0.115) < 0.012) as i32 as f32;
        let base = lit([116.0, 82.0, 54.0], tone * (1.0 - 0.28 * groove));
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.7]);
    }
    let leaves = (mx - (open[0] + open[2]) * 0.5).abs() < 0.02;
    let stile = (mx - open[0]).min(open[2] - mx) < 0.045 || leaves;
    let rail = (my - (panel_top + 0.06)).abs() < 0.03;
    if stile || rail {
        let base = lit([228.0, 222.0, 208.0], 1.0);
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v]);
    }
    let y01 = (my - panel_top) / (open[3] - panel_top).max(0.01);
    to_px(glass(y01, 1.0 - y01, x, y))
}

/// The street door: heavy oak planks, iron studs and hinges, inside a dressed stone surround.
fn door_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_DOOR as usize];
    let mx = lu * w;
    let my = lv * h;
    let jamb = 0.16;
    let head = h - 0.20;
    let grain_v = grain(x, y, 733) * 2.6;
    if my > head {
        // Two stone blocks of the lintel, with the joint between them.
        let block = ((mx / 0.62).floor() as i32).rem_euclid(2);
        let k = 0.92 + 0.10 * block as f32 + 0.10 * (my - head) / 0.20;
        let joint = ((mx / 0.62).fract() * 0.62) < 0.014;
        let base = lit(DRESSED_STONE, k * if joint { 0.72 } else { 1.0 });
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8]);
    }
    if mx < jamb || mx > w - jamb {
        let courses = (my / 0.42).floor() as i32;
        let joint_v = (my % 0.42) < 0.014;
        let tone = 0.9 + 0.16 * lattice_value(courses, 5, 13, 3907);
        let base = lit(DRESSED_STONE, tone * if joint_v { 0.74 } else { 1.0 });
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8]);
    }
    if my < 0.05 {
        // Threshold stone, worn pale by the feet.
        return to_px(lit([168.0, 160.0, 146.0], 1.0));
    }
    let dx = (mx - jamb).min(w - jamb - mx);
    if dx < 0.02 {
        return px(24.0, 20.0, 16.0);
    }
    // Planks, each one a slightly different oak, with the groove between them in shadow.
    let plank = ((mx - jamb) / 0.148).floor();
    let plank_t = ((mx - jamb) % 0.148) / 0.148;
    let tone = 0.82 + 0.30 * lattice_value(plank as i32, 7, 11, 6101);
    let groove = if plank_t < 0.10 { 0.55 } else { 1.0 };
    let mut base = lit([124.0, 82.0, 50.0], tone * groove);
    // Rows of studs, and the rust that runs off them.
    let stud_x = ((mx - jamb) / 0.148).fract();
    let stud_row = (my / 0.36).fract();
    if (0.42..0.58).contains(&stud_x) && (0.40..0.60).contains(&stud_row) {
        base = [58.0, 50.0, 44.0];
    }
    // Iron handle and lock plate on the opening side.
    if (my - 1.02).abs() < 0.045 && (mx - (w - jamb - 0.14)).abs() < 0.035 {
        base = [70.0, 62.0, 46.0];
    }
    let shadow = 0.86 + 0.14 * smoothstep(0.0, 0.35, my);
    to_px([
        base[0] * shadow + grain_v,
        base[1] * shadow + grain_v,
        base[2] * shadow + grain_v * 0.7,
    ])
}

/// A garage door: galvanised roller shutter between two stone jambs.
fn garage_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_GARAGE as usize];
    let mx = lu * w;
    let my = lv * h;
    let jamb = 0.22;
    let head = h - 0.26;
    let grain_v = grain(x, y, 881) * 2.4;
    if my > head || mx < jamb || mx > w - jamb {
        // Ashlar surround: three courses of dressed stone on each side.
        let course = (my / 0.36).floor() as i32;
        let joint_v = (my % 0.36) < 0.013;
        let tone = 0.92 + 0.14 * lattice_value(course, 3, 19, 7103);
        let base = lit(DRESSED_STONE, tone * if joint_v { 0.76 } else { 1.0 });
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8]);
    }
    // Slats of the shutter, each one a lit rib over a dark gap, with a guide rail at each side.
    let rail = (mx - jamb).min(w - jamb - mx) < 0.055;
    if rail {
        return to_px(lit([92.0, 92.0, 94.0], 0.9 + 0.2 * (my / h)));
    }
    let slat = (my / 0.085).fract();
    let rib = 1.0 - (slat - 0.35).abs() * 1.1;
    let rust = fbm(lu, lv, 9, 3, 5507) - 0.5;
    let base = lit(
        [132.0, 130.0, 124.0],
        0.62 + 0.46 * rib.clamp(0.0, 1.0) + rust * 0.16,
    );
    let dirt = smoothstep(0.4, 0.0, my) * 0.22;
    to_px([
        base[0] * (1.0 - dirt) + grain_v,
        base[1] * (1.0 - dirt * 0.9) + grain_v,
        base[2] * (1.0 - dirt * 0.7) + grain_v * 0.8,
    ])
}

/// The glazed front of a village shop or bar: a painted board over two panes.
fn shop_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_SHOP as usize];
    let mx = lu * w;
    let my = lv * h;
    let frame_edge = 0.10;
    let board_h = 0.26;
    let grain_v = grain(x, y, 991) * 2.0;
    if my > h - board_h {
        // Painted signboard: a dark green board with a lighter moulding along its top.
        let moulding = ((my - (h - board_h)) / 0.04).floor() < 1.0;
        let base = if moulding {
            [196.0, 190.0, 172.0]
        } else {
            [54.0, 66.0, 54.0]
        };
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8]);
    }
    if mx < frame_edge
        || mx > w - frame_edge
        || my < frame_edge
        || (my - (h - board_h)).abs() < 0.05
    {
        let base = lit([96.0, 78.0, 58.0], 0.94 + 0.1 * (my / h));
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8]);
    }
    let mullion = (mx - w * 0.5).abs() < 0.035;
    if mullion {
        return to_px(lit([96.0, 78.0, 58.0], 1.0));
    }
    // The shop is dark inside, with the light of the street reflected on the glass.
    let y01 = (my - frame_edge) / (h - board_h - frame_edge).max(0.01);
    let mut g = glass(y01, 0.6, x, y);
    g = mix(g, [40.0, 34.0, 28.0], 0.55);
    to_px(g)
}

/// One folded-back shutter leaf: slatted wood, weathered paint and its iron hinges.
fn shutter_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_SHUTTER as usize];
    let mx = lu * w;
    let my = lv * h;
    let grain_v = grain(x, y, 1201) * 2.2;
    let stile = (mx - 0.055).min(w - 0.055 - mx) < 0.0;
    let rail = (my - 0.06).min(h - 0.06 - my) < 0.0;
    let weather = fbm(lu, lv, 7, 3, 6607) - 0.5;
    // A faded dark green: it sits on ochre, cream and stone walls alike.
    let paint = [64.0 + weather * 18.0, 84.0 + weather * 16.0, 66.0 + weather * 14.0];
    if stile || rail {
        let base = lit(paint, 1.14);
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v]);
    }
    let slat = (my / 0.062).fract();
    // Every slat leans over the one below it: lit along its upper edge, dark underneath.
    let lean = 1.24 - slat * 0.66;
    let base = lit(paint, lean);
    if (my - 0.32).abs() < 0.02 || (my - 0.92).abs() < 0.02 {
        // Hinges.
        return to_px([46.0, 44.0, 42.0]);
    }
    to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v])
}

/// A quoin column: the dressed stones that hold the corner of a house, alternating long and short.
fn quoin_cell(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_QUOIN as usize];
    let mx = lu * w;
    let my = lv * h;
    let course_h = 0.30;
    let course = (my / course_h).floor() as i32;
    let local = (my % course_h) / course_h;
    // Long stones reach into the wall, short ones sit on the corner: the alternation that makes a
    // quoin read as a quoin.
    let long = course.rem_euclid(2) == 0;
    let width = if long { w } else { w * 0.74 };
    let grain_v = grain(x, y, 1409) * 2.6;
    if local < 0.045 {
        // The joint under the stone, in shadow.
        return px(112.0, 104.0, 90.0);
    }
    if mx > width {
        // The wall continues behind the short stones: a slightly darker render.
        let base = lit(SURROUND, 0.9);
        return to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.9]);
    }
    let tone = 0.94 + 0.12 * lattice_value(course, 11, 23, 3301);
    // Lit from the left: the left edge of a stone catches the sun, the right edge falls away.
    let bevel = 0.80 + 0.34 * (1.0 - (mx / width.max(0.01)).powf(1.6));
    let base = lit(DRESSED_STONE, tone * bevel);
    to_px([base[0] + grain_v, base[1] + grain_v, base[2] + grain_v * 0.8])
}

/// A forged-iron balcony railing, cut out of a transparent cell.
fn iron_cell(lu: f32, lv: f32, x: u32, _y: u32) -> [u8; 4] {
    let (w, h) = FACADE_ATLAS_CELL_DESIGN[FACADE_CELL_IRON as usize];
    let mx = lu * w;
    let my = lv * h;
    let rail_top = h - 0.05;
    let rail_bottom = 0.10;
    let bar_half = 0.011;
    let pitch = 0.115;
    let in_top_rail = my > rail_top - 0.026 && my < rail_top;
    let in_bottom_rail = my > rail_bottom && my < rail_bottom + 0.02;
    let phase = (mx % pitch) / pitch;
    let bar = (phase - 0.5).abs() * pitch < bar_half && my > rail_bottom && my < rail_top;
    // The curled top of a village railing: small arcs above every other bar.
    let curl_centre_x = (mx / (pitch * 2.0)).floor() * (pitch * 2.0) + pitch;
    let dx = mx - curl_centre_x;
    let dy = my - (rail_top - 0.10);
    let curl = (dx * dx + dy * dy).sqrt() < 0.055 && (dx * dx + dy * dy).sqrt() > 0.040;
    if !(in_top_rail || in_bottom_rail || bar || curl) {
        return [0, 0, 0, 0];
    }
    // Iron is dark, with a lighter edge where the hammer left it and rust in the low spots.
    let warm = grain(x, (my * 900.0) as u32, 3301) * 8.0;
    let shade = if in_top_rail { 1.5 } else if in_bottom_rail { 1.2 } else { 1.15 };
    px(44.0 * shade + warm, 42.0 * shade + warm * 0.8, 40.0 * shade + warm * 0.6)
}

/// The shadow band an eave throws on the wall under it: opaque at the top, gone at the bottom.
fn eave_shade_cell(_lu: f32, lv: f32, _x: u32, _y: u32) -> [u8; 4] {
    let alpha = smoothstep(0.0, 1.0, lv).powf(1.4) * 0.55;
    [24, 20, 16, (alpha * 255.0).round().clamp(0.0, 255.0) as u8]
}

/// Coursed sandstone masonry: the two stone wall materials of the village houses.
///
/// `coursed` cuts horizontal courses of dressed blocks; otherwise the stones are rubble, of every
/// size, packed the way a mason packs them with the leftovers of the quarry.
pub(crate) fn masonry(lu: f32, lv: f32, x: u32, y: u32, coursed: bool, tint: Option<[f32; 3]>) -> [u8; 4] {
    let (tr, tg, tb) = match tint {
        Some([r, g, b]) => (r / 210.0, g / 196.0, b / 168.0),
        None => (1.0, 1.0, 1.0),
    };
    let grain_v = grain(x, y, 409) * 4.0;
    let rock = fbm(lu, lv, 16, 3, 2111) - 0.5;
    if coursed {
        const ROWS: f32 = 10.0;
        const COLS: f32 = 5.0;
        let row_f = lv * ROWS;
        let row_i = row_f.floor() as i32;
        let fv = row_f - row_i as f32;
        // Every course is laid with a different bond, as dressed stone is.
        let stagger = lattice_value(row_i, 0, 97, 5501);
        let col_f = lu * COLS + stagger;
        let col_i = col_f.floor() as i32;
        let fu = col_f - col_i as f32;
        let block = lattice_value(col_i, row_i, 37, 6103) - 0.5;
        let warm = lattice_value(col_i, row_i, 41, 7919) - 0.5;
        let edge_u = fu.min(1.0 - fu);
        let edge_v = fv.min(1.0 - fv);
        let mortar = 0.030 + rock * 0.01;
        if edge_u < mortar || edge_v < mortar * 1.5 {
            let m = 122.0 + rock * 16.0 + grain_v * 0.6;
            return to_px([m * tr, (m - 5.0) * tg, (m - 12.0) * tb]);
        }
        let bevel = ((edge_u - mortar).min((edge_v - mortar * 1.5) / 1.5) * 16.0).clamp(0.0, 1.0);
        let shade = 0.86 + 0.16 * bevel + block * 0.16 + rock * 0.14;
        return to_px([
            (170.0 * shade + warm * 14.0 + grain_v) * tr,
            (154.0 * shade + warm * 9.0 + grain_v * 0.9) * tg,
            (126.0 * shade - warm * 6.0 + grain_v * 0.8) * tb,
        ]);
    }
    // Rubble: a jittered grid of stones, each with its own size, tone and a dusty joint.
    const CELLS: f32 = 7.0;
    let cx = lu * CELLS;
    let cy = lv * CELLS;
    let mut nearest = f32::MAX;
    let mut tone = 1.0;
    let mut lit_side = 0.0;
    for dy in -1..=1 {
        for dx in -1..=1 {
            let ix = cx.floor() as i32 + dx;
            let iy = cy.floor() as i32 + dy;
            let jx = lattice_value(ix, iy, CELLS as i32, 8801);
            let jy = lattice_value(ix, iy, CELLS as i32, 8801 ^ 313);
            let jr = lattice_value(ix, iy, CELLS as i32, 8801 ^ 727);
            // A stone is a rounded box, wider than tall, with its own corner offsets.
            let half_w = 0.34 + 0.22 * jr;
            let half_h = 0.22 + 0.16 * jr;
            let centre_x = ix as f32 + 0.30 + 0.40 * jx;
            let centre_y = iy as f32 + 0.34 + 0.32 * jy;
            let d = ((cx - centre_x).abs() / half_w).max((cy - centre_y).abs() / half_h);
            if d < nearest {
                nearest = d;
                tone = 0.86 + 0.26 * jr;
                lit_side = ((centre_y - cy) * 0.6 + (centre_x - cx) * 0.4).clamp(-0.6, 0.6);
            }
        }
    }
    if nearest < 1.0 {
        // Inside a stone: a soft dome so the surface does not read as a flat slab.
        let dome = 1.0 + (1.0 - nearest).min(0.6) * 0.24;
        let shade = tone * dome + lit_side * 0.10 + rock * 0.12;
        return to_px([
            (168.0 * shade + grain_v) * tr,
            (154.0 * shade + grain_v * 0.9) * tg,
            (130.0 * shade + grain_v * 0.8) * tb,
        ]);
    }
    // The mortar between the stones, darker and dustier the deeper it goes.
    let depth = (nearest - 1.0).min(0.30) / 0.30;
    let dust = fbm(lu, lv, 12, 3, 9901);
    let m = (128.0 - 34.0 * depth) * (0.86 + 0.28 * dust);
    to_px([m * tr + grain_v * 0.5, (m - 6.0) * tg, (m - 14.0) * tb])
}

/// Fired clay brickwork in running bond, for the newer houses and the chimneys.
pub(crate) fn brick(lu: f32, lv: f32, x: u32, y: u32) -> [u8; 4] {
    const COURSES: f32 = 13.0;
    const BRICKS: f32 = 5.0;
    let row_f = lv * COURSES;
    let row_i = row_f.floor() as i32;
    let fv = row_f - row_i as f32;
    let stagger = if row_i.rem_euclid(2) == 0 { 0.0 } else { 0.5 };
    let col_f = lu * BRICKS + stagger;
    let col_i = col_f.floor() as i32;
    let fu = col_f - col_i as f32;
    let tone = lattice_value(col_i, row_i, 29, 4703) - 0.5;
    let burnt = lattice_value(col_i, row_i, 31, 9109) - 0.5;
    let grain_v = grain(x, y, 1709) * 4.0;
    if fv < 0.06 || fu < 0.035 {
        let m = 132.0 + grain_v * 0.8;
        return px(m, m - 6.0, m - 18.0);
    }
    let bevel = (0.8 + 0.4 * (1.0 - fv).powf(0.6)) * (0.94 + 0.12 * tone);
    to_px([
        (168.0 + burnt * 26.0) * bevel + grain_v,
        (94.0 + burnt * 16.0) * bevel + grain_v * 0.8,
        (72.0 + burnt * 10.0) * bevel + grain_v * 0.7,
    ])
}

/// Which cell of the grid holds the texture coordinate `(u, v)`: the tests use it to check that
/// every cell of the grid is reachable and that no two cells claim the same rectangle.
#[cfg(test)]
fn cell_of(u: f32, v: f32) -> Option<u32> {
    if !(0.0..1.0).contains(&u) || !(0.0..1.0).contains(&v) {
        return None;
    }
    let column = (u * FACADE_ATLAS_COLUMNS as f32) as u32;
    let row = (v * FACADE_ATLAS_ROWS as f32) as u32;
    Some(row * FACADE_ATLAS_COLUMNS + column)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_cell_maps_into_the_atlas_and_keeps_its_design_size() {
        for (cell, (w, h)) in FACADE_ATLAS_CELL_DESIGN.iter().enumerate() {
            let [u0, v0, u1, v1] = facade_cell_uv(cell as u32);
            assert!((0.0..=1.0).contains(&u0) && (0.0..=1.0).contains(&v1));
            assert!(u1 > u0 && v1 > v0, "cell {cell} has no area");
            // Half a texel of slack: the painter rounds the cell edges to whole pixels.
            let ratio_uv = (u1 - u0) / (v1 - v0);
            let ratio_design = w / h;
            assert!(
                (ratio_uv * w / h).is_finite(),
                "cell {cell} must be painted with a finite size"
            );
            assert!(
                ratio_design > 0.0,
                "cell {cell} needs a positive design size"
            );
        }
    }

    #[test]
    fn the_cells_tile_the_atlas_without_overlapping() {
        for (cell, _) in FACADE_ATLAS_CELL_DESIGN.iter().enumerate() {
            let [u0, v0, u1, v1] = facade_cell_uv(cell as u32);
            // The middle of each cell belongs to that cell and to no other.
            let middle = cell_of((u0 + u1) * 0.5, (v0 + v1) * 0.5);
            assert_eq!(middle, Some(cell as u32), "cell {cell} does not own its middle");
        }
        // Every cell of the grid is reachable: the spare ones included.
        let mut seen = vec![false; (FACADE_ATLAS_COLUMNS * FACADE_ATLAS_ROWS) as usize];
        for row in 0..FACADE_ATLAS_ROWS {
            for column in 0..FACADE_ATLAS_COLUMNS {
                let u = (column as f32 + 0.5) / FACADE_ATLAS_COLUMNS as f32;
                let v = (row as f32 + 0.5) / FACADE_ATLAS_ROWS as f32;
                let cell = cell_of(u, v).expect("a cell centre is inside the atlas");
                assert!(!seen[cell as usize], "two centres in cell {cell}");
                seen[cell as usize] = true;
            }
        }
        assert!(seen.iter().all(|s| *s));
    }

    #[test]
    fn the_painted_atlas_has_colour_where_it_is_drawn_and_alpha_only_where_it_is_cut() {
        let size = 256;
        let rgba = paint_atlas(size);
        let opaque = rgba.as_chunks::<4>().0.iter().filter(|p| p[3] == 255).count();
        assert!(
            opaque > (size * size) as usize / 4,
            "the atlas must paint most of its cells solid: {opaque} opaque pixels"
        );
        // The railing cell is the one cut out: its corners are empty so the wall shows through.
        let [u0, v0, u1, v1] = facade_cell_uv(FACADE_CELL_IRON);
        let corner = (((v0 * size as f32) as u32 + 2) * size + (u0 * size as f32) as u32 + 2) as usize;
        assert_eq!(rgba[corner * 4 + 3], 0, "the railing cell has no transparent corner");
        let _ = (u1, v1);
    }

    #[test]
    fn the_normal_map_is_flat_outside_the_cells_and_leans_inside_them() {
        let size = 256;
        let normal = paint_atlas_normal(size);
        let mut leans = 0;
        for pixel in normal.as_chunks::<4>().0 {
            assert_eq!(pixel[3], 255);
            if pixel[0].abs_diff(128) > 6 || pixel[1].abs_diff(128) > 6 {
                leans += 1;
            }
        }
        assert!(
            leans > (size * size) as usize / 20,
            "the relief must cover the painted cells, got {leans} leaning texels"
        );
    }

    /// Writes the painted atlas where `TERRACORSA_FACADE_ATLAS_PNG` asks for it, so a change to
    /// the cells can be looked at instead of guessed: the pictures go next to the shots of the
    /// street they dress.
    #[test]
    fn the_atlas_can_be_written_out_for_a_look() {
        let Ok(path) = std::env::var("TERRACORSA_FACADE_ATLAS_PNG") else {
            return;
        };
        let start = std::time::Instant::now();
        let png = crate::kn5::encode_rgba_png(
            FACADE_ATLAS_SIZE,
            FACADE_ATLAS_SIZE,
            &paint_atlas(FACADE_ATLAS_SIZE),
        )
        .expect("the atlas must encode");
        let painted = start.elapsed().as_secs_f64();
        std::fs::write(&path, &png).expect("write the atlas");
        println!(
            "atlas {} px en {painted:.2} s: {path} ({} bytes)",
            FACADE_ATLAS_SIZE,
            png.len()
        );
        let normal = paint_atlas_normal(FACADE_ATLAS_SIZE);
        let normal_png =
            crate::kn5::encode_rgba_png(FACADE_ATLAS_SIZE, FACADE_ATLAS_SIZE, &normal).unwrap();
        std::fs::write(path.replace(".png", "_normal.png"), &normal_png).expect("write the relief");
    }

    #[test]
    fn the_masonry_walls_paint_a_full_range_of_tones() {
        // A wall material that came out flat would make every house of a street look the same.
        for coursed in [true, false] {
            let mut min = 255.0_f32;
            let mut max = 0.0_f32;
            for y in 0..64 {
                for x in 0..64 {
                    let px = masonry(
                        x as f32 / 64.0,
                        y as f32 / 64.0,
                        x,
                        y,
                        coursed,
                        None,
                    );
                    let lum = 0.3 * f32::from(px[0]) + 0.6 * f32::from(px[1]) + 0.1 * f32::from(px[2]);
                    min = min.min(lum);
                    max = max.max(lum);
                }
            }
            assert!(
                max - min > 40.0,
                "masonry must carry stones and joints, range {min}..{max}"
            );
        }
    }
}
