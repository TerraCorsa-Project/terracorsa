// SPDX-License-Identifier: AGPL-3.0-or-later

//! What only a house with a business wears: the awning over its window and the board with its
//! name. Both stand clear of a walking head; where they would not fit, the house has none.

use crate::mesh_gen::{MeshData, Vertex};
use crate::types::Point2;

/// Lowest height of the lip of an awning over the ground outside it (m).
pub const AWNING_CLEARANCE_M: f64 = 2.2;
/// How far an awning stands out of its wall, and the least worth drawing (m).
const AWNING_DEPTH_M: f64 = 0.9;
const AWNING_MIN_DEPTH_M: f64 = 0.5;
/// Height of the lettering of a board and of the board around it (m).
const LETTER_M: f64 = 0.28;
const BOARD_M: f64 = 0.44;
/// Rows of the lettering grid.
pub const LETTER_ROWS: u16 = 7;

/// A business of the map: the house it is in carries a shop window, and the name, when the map
/// has one, is written on a board.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ShopSign {
    /// Lit runs of the name on a grid [`LETTER_ROWS`] high: `(column, row from the top, length)`.
    pub runs: Vec<(u16, u16, u16)>,
    /// Width of that grid in columns.
    pub columns: u16,
}

/// The stretch of wall a shop window takes.
#[derive(Debug, Clone, Copy)]
pub struct ShopWindow {
    pub a: Point2,
    pub c: Point2,
    pub out_n: Point2,
    /// Centre and width of the window along the wall (m).
    pub centre_m: f64,
    pub width_m: f64,
    /// Elevation of the head of the window and of the eaves.
    pub head_y: f64,
    pub wall_top: f64,
    /// Highest ground under the lip of the awning.
    pub ground_outside_y: f64,
    /// Distance from the wall to the carriageway (m).
    pub street_distance_m: f64,
}

/// Lays the awning over `window`. Returns whether it fitted.
pub fn push_awning(window: &ShopWindow, awning: &mut MeshData) -> bool {
    let len = window.a.dist(window.c);
    let depth = AWNING_DEPTH_M.min(window.street_distance_m - 0.2);
    let lip_y = (window.head_y + 0.1).max(window.ground_outside_y + AWNING_CLEARANCE_M);
    let top_y = lip_y + 0.4;
    if len < 1.0
        || depth < AWNING_MIN_DEPTH_M
        || top_y > window.wall_top - 0.1
        || lip_y > window.head_y + 0.6
    {
        return false;
    }
    let half = window.width_m * 0.5 + 0.2;
    let t0 = ((window.centre_m - half) / len).max(0.0);
    let t1 = ((window.centre_m + half) / len).min(1.0);
    let (wa, wc) = (window.a.lerp(window.c, t0), window.a.lerp(window.c, t1));
    let out = window.out_n;
    let slope = (0.4f64).hypot(depth);
    let normal = [(out.x * 0.4 / slope) as f32, (depth / slope) as f32, (out.z * 0.4 / slope) as f32];
    let u = (wa.dist(wc) * 0.25) as f32;
    let at = |p: Point2, d: f64, y: f64, uv: [f32; 2]| Vertex {
        pos: [(p.x + out.x * d) as f32, y as f32, (p.z + out.z * d) as f32],
        normal,
        uv,
    };
    awning.push_quad(
        at(wa, 0.0, top_y, [0.0, 0.0]),
        at(wc, 0.0, top_y, [u, 0.0]),
        at(wc, depth, lip_y, [u, 0.5]),
        at(wa, depth, lip_y, [0.0, 0.5]),
    );
    true
}

/// Writes the name of the shop on a board over `window`, above the awning when there is one.
/// Returns whether it fitted.
pub fn push_board(
    window: &ShopWindow,
    sign: &ShopSign,
    awning: bool,
    board: &mut MeshData,
    letters: &mut MeshData,
) -> bool {
    let len = window.a.dist(window.c);
    if sign.columns == 0 || sign.runs.is_empty() || len < 1.6 {
        return false;
    }
    let y0 = window.head_y + if awning { 0.65 } else { 0.15 };
    let y1 = y0 + BOARD_M;
    if y1 > window.wall_top - 0.05 {
        return false;
    }
    let cell = LETTER_M / f64::from(LETTER_ROWS);
    let room = len - 0.4;
    let text = f64::from(sign.columns) * cell;
    let squeeze = ((room - 0.24) / text).min(1.0);
    if squeeze < 0.5 {
        return false;
    }
    let width = (text * squeeze + 0.24).max(window.width_m.min(room));
    let centre = window.centre_m.clamp(0.2 + width * 0.5, len - 0.2 - width * 0.5);
    let n3 = [window.out_n.x as f32, 0.0, window.out_n.z as f32];
    // Seen from outside, `a -> c` runs to the left: the text is laid from the far end back.
    let quad = |mesh: &mut MeshData, from: f64, to: f64, lo: f64, hi: f64, off: f64| {
        let p0 = window.a.lerp(window.c, from / len) + window.out_n.scale(off);
        let p1 = window.a.lerp(window.c, to / len) + window.out_n.scale(off);
        let v = |p: Point2, y: f64, uv: [f32; 2]| Vertex {
            pos: [p.x as f32, y as f32, p.z as f32],
            normal: n3,
            uv,
        };
        mesh.push_quad(
            v(p0, lo, [0.0, 0.0]),
            v(p1, lo, [0.2, 0.0]),
            v(p1, hi, [0.2, 0.1]),
            v(p0, hi, [0.0, 0.1]),
        );
    };
    quad(board, centre - width * 0.5, centre + width * 0.5, y0, y1, 0.05);
    let right = centre + text * squeeze * 0.5;
    let top = (y0 + y1) * 0.5 + LETTER_M * 0.5;
    for &(column, row, run) in &sign.runs {
        let from = right - f64::from(column + run) * cell * squeeze;
        let to = right - f64::from(column) * cell * squeeze;
        let hi = top - f64::from(row) * cell;
        quad(letters, from, to, hi - cell, hi, 0.065);
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::SurfaceKind;
    use crate::types::MeshMaterial;

    fn mesh() -> MeshData {
        MeshData::new("m", "m", SurfaceKind::Wall, MeshMaterial::Plaster, false)
    }

    fn window(ground_outside_y: f64, wall_top: f64) -> ShopWindow {
        ShopWindow {
            a: Point2::new(0.0, 0.0),
            c: Point2::new(8.0, 0.0),
            out_n: Point2::new(0.0, -1.0),
            centre_m: 4.0,
            width_m: 1.8,
            head_y: 2.25,
            wall_top,
            ground_outside_y,
            street_distance_m: 3.0,
        }
    }

    #[test]
    fn an_awning_clears_a_head_or_is_not_hung() {
        let mut awning = mesh();
        assert!(push_awning(&window(0.0, 6.4), &mut awning));
        let lip = awning.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
        assert!(f64::from(lip) >= AWNING_CLEARANCE_M - 1e-6);
        // The ground outside climbs to the window, or the house is too low: none.
        assert!(!push_awning(&window(1.5, 6.4), &mut mesh()));
        assert!(!push_awning(&window(0.0, 2.6), &mut mesh()));
    }

    #[test]
    fn the_board_stays_inside_its_wall() {
        let sign = ShopSign { runs: vec![(0, 0, 5), (90, 6, 3)], columns: 95 };
        let (mut board, mut letters) = (mesh(), mesh());
        assert!(push_board(&window(0.0, 6.4), &sign, true, &mut board, &mut letters));
        for v in board.vertices.iter().chain(&letters.vertices) {
            assert!((0.0..=8.0).contains(&v.pos[0]), "{}", v.pos[0]);
        }
        assert_eq!(letters.vertices.len(), 8);
    }
}
