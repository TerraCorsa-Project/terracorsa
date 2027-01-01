// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Conifer cells of the tree atlas, painted from a small procedural 3D tree.
//!
//! A pine cannot be faked with a noisy ellipse: what tells it apart is the mass of needle tufts
//! hung on boughs, lit from above and dark inside, with a ragged outline. So the tree is built in
//! three dimensions (trunk, whorls of boughs, tufts of needles along each bough) and drawn with an
//! orthographic camera and a depth buffer into the atlas cell. Four cells hold whole trees (two
//! seeds per species, worn by every card of the tree at every distance) and two hold one bough seen
//! from above, worn by the boughs of the near crown.
//!
//! The interior of every crown is solid on purpose: an alpha-tested texture with many small holes
//! loses coverage as it is mipmapped, and the tree turns into a stick with loose tufts.

use std::f32::consts::TAU;
use std::sync::OnceLock;

use crate::square::Squared;

/// Side the cells are painted at; smaller requests are box-filtered from it.
const BASE_PX: usize = 1024;
/// Supersampling of the paint, which gives the alpha its soft edge.
const SUPER: usize = 2;

/// Height in metres of the tree the cells are painted as. Only proportions matter.
const NOMINAL_HEIGHT_M: f32 = 12.0;

/// Atlas cells painted here: the two whole trees of each pine and one bough of each.
pub const CONIFER_CELLS: [u32; 6] = [0, 5, 10, 11, 12, 13];

/// What one conifer cell shows.
#[derive(Clone, Copy)]
enum Subject {
    Tree(Species, u64),
    Bough(Species, u64),
}

#[derive(Clone, Copy, PartialEq)]
enum Species {
    /// Umbrella pine: broad domed crown high on a bare trunk.
    Umbrella,
    /// Black or Canary pine: a tall, pointed, layered cone.
    Cone,
}

impl Species {
    /// Crown width over tree height, the ratio the cards are built with.
    fn width_ratio(self) -> f32 {
        match self {
            Self::Umbrella => crate::kn5::TREE_SPECIES_WIDTH_RATIO[0],
            Self::Cone => crate::kn5::TREE_SPECIES_WIDTH_RATIO[5],
        }
    }

    /// Height fraction where the crown starts.
    fn crown_base(self) -> f32 {
        match self {
            Self::Umbrella => 0.46,
            Self::Cone => 0.30,
        }
    }

    /// Needle colours: deep shade, body and sunlit tips.
    fn palette(self) -> [[f32; 3]; 3] {
        match self {
            Self::Umbrella => [[36.0, 50.0, 26.0], [80.0, 101.0, 49.0], [136.0, 153.0, 82.0]],
            Self::Cone => [[30.0, 46.0, 30.0], [69.0, 92.0, 52.0], [122.0, 143.0, 82.0]],
        }
    }

    /// Crown radius at crown fraction `t` (0 = lowest boughs, 1 = tip), as a share of the half
    /// width of the tree.
    fn radius_at(self, t: f32) -> f32 {
        let t = t.clamp(0.0, 1.0);
        match self {
            Self::Umbrella => {
                let dome = (1.0 - ((t - 0.42) / 0.60).squared()).max(0.0).sqrt();
                0.90 * (0.62 + 0.38 * (t / 0.30).min(1.0)) * dome
            }
            // A Canary or black pine is fuller and rounder at the top than a fir.
            Self::Cone => {
                let foot = (0.66 + 1.6 * t).min(1.0);
                (0.86 * (1.0 - t.powf(1.35)).max(0.0).powf(0.80) + 0.07) * foot
            }
        }
    }
}

fn subject(index: u32) -> Option<Subject> {
    Some(match index {
        0 => Subject::Tree(Species::Umbrella, 0x51_0001),
        10 => Subject::Tree(Species::Umbrella, 0x51_0017),
        5 => Subject::Tree(Species::Cone, 0x51_0105),
        12 => Subject::Tree(Species::Cone, 0x51_0119),
        11 => Subject::Bough(Species::Umbrella, 0x51_0207),
        13 => Subject::Bough(Species::Cone, 0x51_0301),
        _ => return None,
    })
}

/// Whether atlas cell `index` is one of the conifer cells painted here.
pub fn is_conifer_cell(index: u32) -> bool {
    subject(index).is_some()
}

/// The RGBA pixels of conifer cell `index` at `size` x `size`, `None` for any other cell.
pub(crate) fn paint_conifer_cell(index: u32, size: u32) -> Option<Vec<u8>> {
    static CACHE: [OnceLock<Vec<u8>>; 14] = [const { OnceLock::new() }; 14];
    let subject = subject(index)?;
    let full = CACHE[index as usize].get_or_init(|| render(subject));
    Some(resample(full, BASE_PX, size as usize))
}

/// Box filter from a square RGBA image of side `from` to side `to`.
fn resample(source: &[u8], from: usize, to: usize) -> Vec<u8> {
    if from == to {
        return source.to_vec();
    }
    let mut out = vec![0_u8; to * to * 4];
    for y in 0..to {
        let y0 = y * from / to;
        let y1 = ((y + 1) * from / to).max(y0 + 1).min(from);
        for x in 0..to {
            let x0 = x * from / to;
            let x1 = ((x + 1) * from / to).max(x0 + 1).min(from);
            let mut sum = [0_u32; 4];
            let mut count = 0_u32;
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let at = (sy * from + sx) * 4;
                    for c in 0..4 {
                        sum[c] += u32::from(source[at + c]);
                    }
                    count += 1;
                }
            }
            for c in 0..4 {
                out[(y * to + x) * 4 + c] = (sum[c] / count.max(1)) as u8;
            }
        }
    }
    out
}

/// Deterministic generator of the shape of one tree.
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        ((x >> 24) & 0xFFFF) as f32 / 65_535.0
    }

    fn range(&mut self, low: f32, high: f32) -> f32 {
        low + (high - low) * self.unit()
    }
}

/// The picture being painted: colour and depth per supersample, plus the metres-to-pixel map.
struct Canvas {
    side: usize,
    rgb: Vec<[f32; 3]>,
    depth: Vec<f32>,
    /// Pixels per metre across and down: a cell is square but the card that wears it is not.
    scale_x: f32,
    scale_y: f32,
    origin_x: f32,
    origin_y: f32,
}

impl Canvas {
    fn new(width_m: f32, height_m: f32, origin_x: f32, origin_y: f32) -> Self {
        let side = BASE_PX * SUPER;
        Self {
            side,
            rgb: vec![[0.0; 3]; side * side],
            depth: vec![f32::NEG_INFINITY; side * side],
            scale_x: side as f32 / width_m,
            scale_y: side as f32 / height_m,
            origin_x,
            origin_y,
        }
    }

    /// Pixel of the point `(x, y)` in metres, `y` growing upwards.
    fn pixel(&self, x: f32, y: f32) -> (f32, f32) {
        (
            (x - self.origin_x) * self.scale_x,
            self.side as f32 - (y - self.origin_y) * self.scale_y,
        )
    }

    fn put(&mut self, x: usize, y: usize, z: f32, colour: [f32; 3]) {
        let at = y * self.side + x;
        if z >= self.depth[at] {
            self.depth[at] = z;
            self.rgb[at] = colour;
        }
    }

    /// A tapering stroke from `a` to `b` (metres) with half widths in metres.
    fn stroke(&mut self, a: [f32; 2], b: [f32; 2], half_a: f32, half_b: f32, z: f32, colour: [f32; 3]) {
        let (ax, ay) = self.pixel(a[0], a[1]);
        let (bx, by) = self.pixel(b[0], b[1]);
        let wa = (half_a * self.scale_x).max(1.6);
        let wb = (half_b * self.scale_x).max(1.2);
        let reach = wa.max(wb) + 1.0;
        let side = self.side as f32;
        let x0 = (ax.min(bx) - reach).floor().clamp(0.0, side) as usize;
        let x1 = (ax.max(bx) + reach).ceil().clamp(0.0, side) as usize;
        let y0 = (ay.min(by) - reach).floor().clamp(0.0, side) as usize;
        let y1 = (ay.max(by) + reach).ceil().clamp(0.0, side) as usize;
        let (dx, dy) = (bx - ax, by - ay);
        let length = (dx * dx + dy * dy).max(1e-3);
        for y in y0..y1 {
            for x in x0..x1 {
                let (px, py) = (x as f32 + 0.5 - ax, y as f32 + 0.5 - ay);
                let t = ((px * dx + py * dy) / length).clamp(0.0, 1.0);
                let (ex, ey) = (px - dx * t, py - dy * t);
                let half = wa + (wb - wa) * t;
                if ex * ex + ey * ey <= half * half {
                    // A round stroke: the flank away from the light is darker.
                    let across = (ex * dy - ey * dx).abs() * (ex - ey).signum() / length.sqrt();
                    let flank = 1.0 - 0.22 * (across / half).clamp(-1.0, 1.0);
                    self.put(x, y, z, colour.map(|c| c * flank));
                }
            }
        }
    }

    /// A tuft of needles: a small solid heart and needles radiating out of it, the upper ones in
    /// the light and the lower ones in the shade of the tuft itself.
    fn tuft(&mut self, rng: &mut Rng, centre: [f32; 3], radius: f32, colour: [f32; 3]) {
        let [x, y, z] = centre;
        self.blob(rng, [x, y - 0.08 * radius, z - 0.02], radius * 0.62, colour.map(|c| c * 0.84));
        let needles = 30;
        for k in 0..needles {
            let angle = TAU * (k as f32 + rng.unit()) / needles as f32;
            let (sin, cos) = angle.sin_cos();
            let length = radius * rng.range(0.75, 1.20);
            let light = 1.0 + 0.26 * sin + rng.range(-0.14, 0.14);
            self.stroke(
                [x + cos * radius * 0.22, y + sin * radius * 0.16],
                // Flatter than a ball: a tuft of a pine is wider than it is tall.
                [x + cos * length, y + sin * length * 0.78],
                0.030,
                0.010,
                z + 0.05 * sin + rng.range(-0.03, 0.03),
                colour.map(|c| c * light),
            );
        }
    }

    /// A lumpy solid disc: the dense heart of a tuft or of the whole crown.
    fn blob(&mut self, rng: &mut Rng, centre: [f32; 3], radius: f32, colour: [f32; 3]) {
        let (cx, cy) = self.pixel(centre[0], centre[1]);
        let (rx, ry) = (radius * self.scale_x, radius * self.scale_y * 0.8);
        let side = self.side as f32;
        let x0 = (cx - rx * 1.3).floor().clamp(0.0, side) as usize;
        let x1 = (cx + rx * 1.3).ceil().clamp(0.0, side) as usize;
        let y0 = (cy - ry * 1.3).floor().clamp(0.0, side) as usize;
        let y1 = (cy + ry * 1.3).ceil().clamp(0.0, side) as usize;
        let phase = rng.unit() * TAU;
        let lobes = rng.range(5.0, 9.0).floor();
        for y in y0..y1 {
            for x in x0..x1 {
                let dx = (x as f32 + 0.5 - cx) / rx.max(1.0);
                let dy = (y as f32 + 0.5 - cy) / ry.max(1.0);
                let r = (dx * dx + dy * dy).sqrt();
                let edge = 1.0 + 0.22 * (dy.atan2(dx) * lobes + phase).sin();
                if r <= edge {
                    // Lit from above, with a coarse mottle so the heart is not a flat patch.
                    let mottle = crate::textures::fbm(
                        x as f32 / side,
                        y as f32 / side,
                        96,
                        2,
                        9173,
                    ) - 0.5;
                    let light = 1.0 - 0.20 * dy + 0.55 * mottle;
                    self.put(x, y, centre[2], colour.map(|c| c * light));
                }
            }
        }
    }

    /// Reduces the supersamples to the cell: coverage becomes alpha.
    fn resolve(&self, ink: [f32; 3]) -> Vec<u8> {
        let size = self.side / SUPER;
        let mut out = vec![0_u8; size * size * 4];
        for y in 0..size {
            for x in 0..size {
                let mut sum = [0.0_f32; 3];
                let mut hits = 0_u32;
                for sy in 0..SUPER {
                    for sx in 0..SUPER {
                        let at = (y * SUPER + sy) * self.side + x * SUPER + sx;
                        if self.depth[at] > f32::NEG_INFINITY {
                            for c in 0..3 {
                                sum[c] += self.rgb[at][c];
                            }
                            hits += 1;
                        }
                    }
                }
                // A margin of two texels keeps one cell from bleeding into the next. The foot of
                // the cell has none: the trunk of a tree stands on it, and cards draw their UVs in.
                let margin = x < 2 || y < 2 || x + 2 >= size;
                let at = (y * size + x) * 4;
                let colour = if hits == 0 {
                    ink
                } else {
                    sum.map(|c| c / hits as f32)
                };
                let grain = crate::textures::grain(x as u32, y as u32, 223) * 7.0;
                for c in 0..3 {
                    let value = if hits == 0 { colour[c] } else { colour[c] + grain };
                    // No texel is near black: the atlas copies leaf colour around the crown.
                    out[at + c] = value.clamp(28.0, 215.0) as u8;
                }
                out[at + 3] = if margin {
                    0
                } else {
                    (255 * hits / (SUPER * SUPER) as u32) as u8
                };
            }
        }
        out
    }
}

/// Closes the small pockets of sky inside a painted crown: seen from the road they read as white
/// dots over the tree. The open air around it and the wide notches between boughs stay.
fn close_pinholes(cell: &mut [u8], size: usize, ink: [f32; 3]) {
    const LARGEST_PINHOLE_PX: usize = 2400;
    let clear = |cell: &[u8], at: usize| cell[at * 4 + 3] < 128;
    let mut seen = vec![false; size * size];
    let mut stack = Vec::new();
    let mut region = Vec::new();
    for start in 0..size * size {
        if seen[start] || !clear(cell, start) {
            continue;
        }
        seen[start] = true;
        stack.push(start);
        region.clear();
        while let Some(at) = stack.pop() {
            region.push(at);
            let (x, y) = (at % size, at / size);
            let next = [
                (x > 0).then(|| at - 1),
                (x + 1 < size).then(|| at + 1),
                (y > 0).then(|| at - size),
                (y + 1 < size).then(|| at + size),
            ];
            for n in next.into_iter().flatten() {
                if !seen[n] && clear(cell, n) {
                    seen[n] = true;
                    stack.push(n);
                }
            }
        }
        if region.len() <= LARGEST_PINHOLE_PX {
            for &at in &region {
                for c in 0..3 {
                    cell[at * 4 + c] = (ink[c] * 0.9) as u8;
                }
                cell[at * 4 + 3] = 255;
            }
        }
    }
}

fn render(subject: Subject) -> Vec<u8> {
    match subject {
        Subject::Tree(species, seed) => render_tree(species, seed),
        Subject::Bough(species, seed) => render_bough(species, seed),
    }
}

/// Colour of a tuft lit by `light` (0 deep shade, 1 full sun).
fn needle_colour(species: Species, light: f32) -> [f32; 3] {
    let [dark, body, sun] = species.palette();
    let light = light.clamp(0.0, 1.0);
    let (from, to, t) = if light < 0.55 {
        (dark, body, light / 0.55)
    } else {
        (body, sun, (light - 0.55) / 0.45)
    };
    std::array::from_fn(|c| from[c] + (to[c] - from[c]) * t)
}

const BARK: [f32; 3] = [112.0, 82.0, 58.0];

/// A whole pine seen from the side.
fn render_tree(species: Species, seed: u64) -> Vec<u8> {
    let height = NOMINAL_HEIGHT_M;
    let half = 0.5 * species.width_ratio() * height;
    let mut canvas = Canvas::new(2.0 * half, height, -half, 0.0);
    let mut rng = Rng(seed | 1);
    let base = species.crown_base() * height;
    let top = height * 0.975;
    let crown = top - base;

    // Trunk: a thin tapered column with a flare at the foot, up into the crown.
    let trunk_top = base + crown * 0.82;
    let mut y = 0.0;
    while y < trunk_top {
        let next = (y + 0.45).min(trunk_top);
        let radius = |h: f32| {
            let flare = 1.0 + 0.45 * (1.0 - h / 1.4).max(0.0).squared();
            0.22 * flare * (1.0 - 0.80 * h / height)
        };
        let shade = 0.97 + 0.06 * rng.unit();
        canvas.stroke([0.0, y], [0.0, next], radius(y), radius(next), 0.0, BARK.map(|c| c * shade));
        y = next;
    }

    // The heart of the crown: dark, dense foliage around the trunk, so no sky shows through it.
    let core_steps = 26;
    for i in 0..core_steps {
        let t = 0.06 + 0.86 * i as f32 / core_steps as f32;
        let reach = species.radius_at(t) * half;
        for _ in 0..3 {
            let x = rng.range(-0.42, 0.42) * reach;
            let light = 0.12 + 0.22 * t + 0.10 * rng.unit();
            let radius = (0.36 * reach).clamp(0.22, 1.15);
            let z = rng.range(-0.3, 0.3);
            let colour = needle_colour(species, light);
            let centre = [x, base + crown * t, z];
            canvas.blob(&mut rng, centre, radius * 0.85, colour);
            // Needles around it, so no edge of the heart is a smooth curve.
            canvas.tuft(&mut rng, centre, radius, colour);
        }
    }

    // Whorls of boughs up the trunk, each bough a line of needle tufts with side twigs.
    let (step, per_whorl) = match species {
        Species::Cone => (0.56, 5),
        Species::Umbrella => (0.52, 6),
    };
    let ceiling = match species {
        Species::Cone => top - 0.55,
        Species::Umbrella => top - 1.0,
    };
    let mut y = base + 0.15;
    let mut whorl = 0_u32;
    while y < ceiling {
        let t = (y - base) / crown;
        let turn = rng.unit() * TAU;
        for k in 0..per_whorl {
            let azimuth = turn + TAU * (k as f32 + rng.range(-0.35, 0.35)) / per_whorl as f32;
            let (sin, cos) = azimuth.sin_cos();
            // Uneven lengths and heights break the storeys: the outline is ragged, with a few
            // long boughs standing out of it and a notch here and there.
            let length = species.radius_at(t) * half * rng.range(0.55, 1.10);
            if length < 0.25 {
                continue;
            }
            let root = (y + rng.range(-0.38, 0.38)).clamp(base, ceiling);
            let (droop, lift) = match species {
                Species::Cone => (0.16, rng.range(0.14, 0.30)),
                Species::Umbrella => (-0.12, 0.04),
            };
            let at = |s: f32| -> [f32; 3] {
                let reach = length * s;
                [
                    cos * reach,
                    root - length * droop * s + length * lift * s * s * s,
                    sin * reach,
                ]
            };
            // The wood of the bough, seen through the gaps of its own needles.
            let mut previous = at(0.0);
            for i in 1..=4 {
                let next = at(i as f32 / 4.0 * 0.85);
                canvas.stroke(
                    [previous[0], previous[1]],
                    [next[0], next[1]],
                    0.055 * (1.0 - 0.18 * i as f32),
                    0.02,
                    0.5 * (previous[2] + next[2]) - 0.1,
                    BARK.map(|c| c * 0.72),
                );
                previous = next;
            }
            let tufts = ((length / 0.27).ceil() as u32).clamp(2, 16);
            for i in 0..tufts {
                let s = 0.24 + 0.76 * (i as f32 + rng.unit() * 0.6) / tufts as f32;
                let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                let spread = side * length * 0.20 * (1.1 - s).max(0.0) * rng.range(0.4, 1.6);
                let mut p = at(s.min(1.0));
                p[0] += -sin * spread;
                p[2] += cos * spread;
                p[1] += rng.range(-0.14, 0.12);
                // Light from above and from the left: the crown is brighter high up and at the
                // tips of the boughs, and dark where a bough meets the trunk.
                let light = 0.10
                    + 0.30 * t
                    + 0.36 * s
                    + 0.10 * (p[2] / half).clamp(-1.0, 1.0)
                    - 0.08 * (p[0] / half)
                    + rng.range(-0.10, 0.14)
                    + if whorl % 2 == 0 { 0.04 } else { -0.04 };
                let radius = rng.range(0.30, 0.44) * (1.0 - 0.28 * t);
                canvas.tuft(&mut rng, p, radius, needle_colour(species, light));
            }
        }
        y += step * rng.range(0.82, 1.18) * (1.0 - 0.25 * t);
        whorl += 1;
    }

    // The leader: a few small tufts up to the very tip.
    let tip_tufts = if species == Species::Cone { 7 } else { 10 };
    for i in 0..tip_tufts {
        let s = i as f32 / (tip_tufts - 1) as f32;
        let (x, y, radius) = match species {
            Species::Cone => (rng.range(-0.12, 0.12), top - 1.3 + 1.2 * s, 0.34 - 0.18 * s),
            Species::Umbrella => (rng.range(-0.55, 0.55) * half, top - 0.75 + 0.3 * rng.unit(), 0.42),
        };
        let light = 0.55 + 0.25 * s;
        canvas.tuft(&mut rng, [x, y, 0.4], radius, needle_colour(species, light));
    }

    let ink = needle_colour(species, 0.35);
    let mut cell = canvas.resolve(ink);
    close_pinholes(&mut cell, BASE_PX, ink);
    cell
}

/// One bough seen from above: it leaves the trunk at the left edge of the cell and spreads its
/// twigs towards the right one.
fn render_bough(species: Species, seed: u64) -> Vec<u8> {
    const LENGTH: f32 = 4.0;
    const WIDTH: f32 = 2.6;
    let mut canvas = Canvas::new(LENGTH, WIDTH, 0.0, -0.5 * WIDTH);
    let mut rng = Rng(seed | 1);
    canvas.stroke([0.0, 0.0], [LENGTH * 0.82, 0.0], 0.09, 0.02, 0.0, BARK.map(|c| c * 0.8));
    // Widest near the trunk third and closing to a point, the side twigs uneven.
    let spread = |s: f32| 0.46 * WIDTH * (1.0 - 0.72 * s) * (0.45 + 0.55 * (s / 0.3).min(1.0));
    let knots = 9;
    for i in 0..knots {
        let s = 0.08 + 0.84 * i as f32 / knots as f32;
        let x = s * LENGTH;
        for side in [-1.0_f32, 1.0] {
            let reach = spread(s) * rng.range(0.45, 1.15);
            let tip = [x + reach * 0.80, side * reach];
            canvas.stroke([x, 0.0], tip, 0.04, 0.015, 0.05, BARK.map(|c| c * 0.7));
            for k in 0..4 {
                let f = (k as f32 + rng.unit() * 0.7) / 3.6;
                let p = [
                    (x + (tip[0] - x) * f).min(LENGTH - 0.3),
                    tip[1] * f,
                    rng.range(0.1, 0.6),
                ];
                let light = 0.22 + 0.34 * s + 0.24 * f + rng.range(-0.12, 0.16) + 0.06 * side;
                // Small tufts: the sky shows between the twigs, so from below it is not a sheet.
                let radius = rng.range(0.17, 0.25);
                canvas.tuft(&mut rng, p, radius, needle_colour(species, light));
            }
        }
    }
    for i in 0..4 {
        let x = LENGTH - 0.42 - 0.22 * i as f32;
        canvas.tuft(&mut rng, [x, 0.0, 0.7], 0.30, needle_colour(species, 0.78));
    }
    let ink = needle_colour(species, 0.35);
    let mut cell = canvas.resolve(ink);
    close_pinholes(&mut cell, BASE_PX, ink);
    cell
}

/// One horizontal slice of the outline of a conifer cell, in cell units: at height `v` (from the
/// top) the painted part runs from `u0` to `u1`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutlinePoint {
    pub v: f32,
    pub u0: f32,
    pub u1: f32,
}

/// The polygon that wraps the painted part of a conifer cell down to `v_end`, in `bands` slices,
/// plus one more where the bare trunk begins.
///
/// A card cut to it keeps the silhouette and drops most of the sky of a cone, which is what the
/// card costs to fill. Each point is widened to the widest painted row of the bands it touches, so
/// the straight edges between two points never cut a bough. `None` for any other cell.
pub fn conifer_outline(index: u32, v_end: f32, bands: usize) -> Option<Vec<OutlinePoint>> {
    const MEASURE: usize = 256;
    let cell = paint_conifer_cell(index, MEASURE as u32)?;
    let extents: Vec<Option<(usize, usize)>> = (0..MEASURE)
        .map(|y| {
            let painted = |x: &usize| cell[(y * MEASURE + x) * 4 + 3] >= 64;
            (0..MEASURE)
                .find(painted)
                .zip((0..MEASURE).rev().find(painted))
        })
        .collect();
    let first = extents.iter().position(Option::is_some)?;
    let last = extents.iter().rposition(Option::is_some)?;
    let end = ((v_end.clamp(0.0, 1.0) * MEASURE as f32).ceil() as usize)
        .min(last + 1)
        .max(first + 1);
    let bands = bands.max(1);
    // Where the bare trunk starts, going down: a polygon that reaches it gets a slice boundary
    // there, so the card is not as wide as the lowest boughs all the way to the ground.
    let widest = extents.iter().flatten().map(|(l, r)| r - l).max().unwrap_or(0);
    let bare = (first..end)
        .rev()
        .take_while(|&y| extents[y].is_none_or(|(l, r)| r - l <= widest / 5))
        .last()
        .filter(|&y| y > first + MEASURE / 4 && y + 2 < end);
    let crown_bands = if bare.is_some() { bands.saturating_sub(1).max(1) } else { bands };
    let crown_end = bare.unwrap_or(end);
    let mut rows: Vec<usize> = (0..=crown_bands)
        .map(|k| first + (crown_end - first) * k / crown_bands)
        .collect();
    if bare.is_some() {
        // One texel below the crown, then the trunk to the foot.
        rows.push(crown_end + 1);
        rows.push(end);
    }
    let points = (0..rows.len())
        .map(|k| {
            // Each point wraps the slices above and below it, never across the trunk boundary.
            let trunk = bare.is_some() && k + 2 >= rows.len();
            let from = if trunk { rows[rows.len() - 2] } else { rows[k.saturating_sub(1)] };
            let to = if trunk {
                end
            } else {
                rows[(k + 1).min(crown_bands)]
            }
            .min(MEASURE);
            let (mut left, mut right) = (MEASURE, 0);
            for (l, r) in extents[from..to].iter().flatten() {
                left = left.min(*l);
                right = right.max(*r);
            }
            if left > right {
                (left, right) = (MEASURE / 2, MEASURE / 2);
            }
            OutlinePoint {
                v: rows[k] as f32 / MEASURE as f32,
                u0: (left as f32 - 1.0).max(0.0) / MEASURE as f32,
                u1: (right as f32 + 2.0).min(MEASURE as f32) / MEASURE as f32,
            }
        })
        .collect();
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn alpha(cell: &[u8], size: usize, x: usize, y: usize) -> u8 {
        cell[(y * size + x) * 4 + 3]
    }

    /// The crown of a painted pine is solid around the trunk at every mip: no pockets of sky, and
    /// it keeps its coverage when the cell is reduced eight times.
    #[test]
    fn a_pine_crown_is_solid_inside_and_survives_the_mips() {
        for index in [0_u32, 5, 10, 12] {
            let full = paint_conifer_cell(index, 1024).expect("conifer cell");
            let small = paint_conifer_cell(index, 128).expect("conifer cell");
            let covered = |cell: &[u8]| {
                cell.as_chunks::<4>().0.iter().filter(|p| p[3] >= 128).count() as f32
                    / (cell.len() / 4) as f32
            };
            let (near, far) = (covered(&full), covered(&small));
            assert!(near > 0.18, "cell {index} paints only {near:.2} of itself");
            assert!(
                far > near * 0.92,
                "cell {index} loses its coverage at distance: {near:.3} -> {far:.3}"
            );
            // The column around the trunk is closed all through the crown.
            let rows = 1024 * 25 / 100..1024 * 40 / 100;
            let holes = rows
                .flat_map(|y| (1024 * 46 / 100..1024 * 54 / 100).map(move |x| (x, y)))
                .filter(|&(x, y)| alpha(&full, 1024, x, y) < 128)
                .count();
            assert_eq!(holes, 0, "cell {index} has sky inside its crown");
        }
    }

    /// The outline of a cell keeps every painted pixel above its end and is narrower at the tip of
    /// a cone than at its skirt.
    #[test]
    fn the_outline_wraps_the_painted_crown() {
        let outline = conifer_outline(5, 0.70, 6).expect("outline");
        assert_eq!(outline.len(), 7, "six slices down the crown: the bare trunk starts below 0.70");
        assert!(outline.windows(2).all(|p| p[0].v < p[1].v));
        assert!(outline[0].u1 - outline[0].u0 < (outline[5].u1 - outline[5].u0) * 0.5);
        let cell = paint_conifer_cell(5, 1024).expect("conifer cell");
        let mut outside = 0;
        for pair in outline.windows(2) {
            for y in (pair[0].v * 1024.0) as usize..(pair[1].v * 1024.0) as usize {
                let t = (y as f32 / 1024.0 - pair[0].v) / (pair[1].v - pair[0].v);
                let left = pair[0].u0 + (pair[1].u0 - pair[0].u0) * t;
                let right = pair[0].u1 + (pair[1].u1 - pair[0].u1) * t;
                for x in 0..1024 {
                    let u = x as f32 / 1024.0;
                    if alpha(&cell, 1024, x, y) >= 128 && (u < left - 0.004 || u > right + 0.004) {
                        outside += 1;
                    }
                }
            }
        }
        assert_eq!(outside, 0, "the outline cuts painted boughs");
        assert!(conifer_outline(2, 1.0, 4).is_none());
    }
}
