// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! What the ground looks like: the aerial photo of each terrain tile is reworked before it is
//! embedded, the mask of its detail layers is painted, and the faces too steep for a photo taken
//! from above get a bank material of their own.
//!
//! * Everywhere, the shadows the photo carries are lifted and its burnt whites are held back.
//! * Within [`NEAR_M`] of the driven line the photo gives way to the colour of what grows there
//!   (grass, dry grass, earth, rock), and only keeps a soft tint; it comes back by [`FAR_M`].
//! * Beside the asphalt runs a strip of gravelly earth with a ragged outer edge.
//!
//! Only the look changes: no vertex moves, and the collision meshes keep their surface key.

use std::collections::{BTreeMap, HashMap};

use crate::ai::AiSplinePoint;
use crate::detail_textures::{neutralise_detail, DETAIL_MEAN_SRGB};
use crate::exporter::{terrain_tile_from_mesh_name, TerrainTileKey};
use crate::ground_textures::{earth_bank_texture, BankTexture, BANK_PERIOD_M, ROCK_PERIOD_M};
use crate::photo_textures::PhotoTextureInput;
use crate::square::Squared;
use crate::kn5::{
    Kn5Material, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, Kn5Vertex, ShaderProperty, TextureMapping,
};
use crate::textures::{fbm, px_hash};
use crate::Result;

/// Distance from the edge of the asphalt up to which the photo is only a tint.
const NEAR_M: f32 = 22.0;
/// Distance from which the photo is left as it is (but for its shadows and whites).
const FAR_M: f32 = 42.0;
/// Steeper than this a face stops showing the photo, which is stretched over it.
const BANK_SLOPE_DEG: f32 = 42.0;
/// Steeper than this the bank is bare rock and not earth.
const ROCK_SLOPE_DEG: f32 = 55.0;
/// Fewer steep triangles than this do not pay for a mesh of their own.
const MIN_BANK_TRIANGLES: usize = 4;

/// Side of the grid the route distance of a tile is sampled on.
const FIELD: usize = 256;
/// Side of the grid the slope of a tile is kept on.
const SLOPES: usize = 128;
/// Side of the low-passed photo the tint and the land cover are read from.
const LOW: usize = 64;
/// Side of the detail mask of a tile.
const MASK: usize = 512;

/// Colours of the ground near the road, sRGB: grass, dry grass, earth, rock.
const GROUND_COLOURS: [[f32; 3]; 4] = [
    [96.0, 114.0, 58.0],
    [180.0, 158.0, 98.0],
    [132.0, 102.0, 74.0],
    [154.0, 136.0, 114.0],
];
/// How hard the patches separate: the weights of the covers are raised to this power, so a spot is
/// mostly one of them and not an even brown mix of all four.
const PATCH_SHARPNESS: f32 = 2.6;
/// Height difference (m) over a few metres from which a spot counts as a crest or a gully.
const CURVE_M: f32 = 0.9;
/// The gravelly earth of the strip beside the asphalt.
const VERGE_COLOUR: [f32; 3] = [146.0, 132.0, 112.0];

/// How far from the slope limit a triangle may follow its neighbours.
const TOOTH_DEG: f32 = 9.0;
/// The two faces of a bank; a bank material is `mat_bank_<kind>_<bin>`.
pub(crate) const BANK_KINDS: [&str; 2] = ["earth", "rock"];
/// The palette of the faces: hues (brown, tan, olive) at four brightnesses. No grey: bare rock
/// beside brown earth has to look like it belongs there.
const BANK_HUES: [[f32; 3]; 3] = [[1.09, 0.99, 0.85], [1.15, 0.97, 0.76], [1.0, 1.04, 0.78]];
const BANK_LUMAS: [f32; 4] = [68.0, 84.0, 100.0, 114.0];
/// Smallest patch of bank, or of rock inside one, that keeps its own material.
const MIN_PATCH_M2: f32 = 6.0;
pub(crate) const BANK_BINS: usize = BANK_HUES.len() * BANK_LUMAS.len();
const BANK_MASK: &str = "bank_mask.png";

/// The driven line, indexed to ask how far a point of the ground is from the asphalt.
pub(crate) struct Route {
    points: Vec<[f32; 3]>,
    cells: HashMap<(i32, i32), Vec<u32>>,
}

const ROUTE_CELL: f32 = 32.0;

impl Route {
    pub(crate) fn new(line: &[AiSplinePoint]) -> Self {
        let points: Vec<[f32; 3]> = line
            .iter()
            .map(|p| {
                [
                    p.position[0],
                    p.position[2],
                    (p.width_left + p.width_right) * 0.5,
                ]
            })
            .collect();
        let mut cells: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (i, pair) in points.windows(2).enumerate() {
            let key = cell_of((pair[0][0] + pair[1][0]) * 0.5, (pair[0][1] + pair[1][1]) * 0.5);
            cells.entry(key).or_default().push(i as u32);
        }
        Self { points, cells }
    }

    /// Metres from `(x, z)` to the edge of the asphalt, `FAR_M + 1` for anything past it.
    fn edge_distance(&self, x: f32, z: f32) -> f32 {
        let (cx, cz) = cell_of(x, z);
        let mut best = FAR_M + 1.0;
        for dx in -2..=2 {
            for dz in -2..=2 {
                let Some(segments) = self.cells.get(&(cx + dx, cz + dz)) else {
                    continue;
                };
                for &i in segments {
                    let a = self.points[i as usize];
                    let b = self.points[i as usize + 1];
                    let (ex, ez) = (b[0] - a[0], b[1] - a[1]);
                    let length = ex * ex + ez * ez;
                    let t = if length > 1e-6 {
                        (((x - a[0]) * ex + (z - a[1]) * ez) / length).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let (px, pz) = (x - a[0] - ex * t, z - a[1] - ez * t);
                    let width = a[2] + (b[2] - a[2]) * t;
                    best = best.min((px * px + pz * pz).sqrt() - width);
                }
            }
        }
        best
    }
}

fn cell_of(x: f32, z: f32) -> (i32, i32) {
    ((x / ROUTE_CELL).floor() as i32, (z / ROUTE_CELL).floor() as i32)
}

/// What the dressing knows about the stage as a whole.
pub(crate) struct Ground {
    route: Route,
    /// Degrees; the drier latitudes turn part of the grass yellow.
    latitude: f32,
}

impl Ground {
    pub(crate) fn new(line: &[AiSplinePoint], latitude: f64) -> Self {
        Self {
            route: Route::new(line),
            latitude: latitude as f32,
        }
    }
}

/// Where the photo of a tile lies on the ground and how steep the ground under it is.
pub(crate) struct TileShape {
    /// `x = x0 + sx * u`, `z = z0 + sz * v`.
    x0: f64,
    sx: f64,
    z0: f64,
    sz: f64,
    altitude: f32,
    slope: Vec<f32>,
    /// Height of the ground on the slope grid, `NAN` where the tile has none.
    height: Vec<f32>,
}

impl TileShape {
    /// How far the cell stands above the ground around it (m): positive on a crest, negative in a
    /// gully, zero on a plane or where the neighbours are unknown.
    fn curve(&self, x: usize, y: usize) -> f32 {
        const REACH: isize = 3;
        if self.height.is_empty() {
            return 0.0;
        }
        let at = |dx: isize, dy: isize| {
            let x = x.saturating_add_signed(dx).min(SLOPES - 1);
            let y = y.saturating_add_signed(dy).min(SLOPES - 1);
            self.height[y * SLOPES + x]
        };
        let here = at(0, 0);
        let mut sum = 0.0;
        // Opposite pairs, so a plane gives nothing.
        for (dx, dy) in [(REACH, 0), (0, REACH)] {
            let pair = at(dx, dy) + at(-dx, -dy) - 2.0 * here;
            if pair.is_finite() {
                sum -= pair * 0.25;
            }
        }
        sum
    }
}

#[derive(Default)]
struct ShapeSum {
    n: f64,
    u: f64,
    v: f64,
    x: f64,
    y: f64,
    z: f64,
    uu: f64,
    vv: f64,
    ux: f64,
    vz: f64,
    slope: Vec<f32>,
    height: Vec<f32>,
}

/// Fits the photo of every tile of `node` onto the ground, keyed like the photos themselves.
pub(crate) fn tile_shapes(
    node: &Kn5Node,
    photo_key: &dyn Fn(TerrainTileKey) -> TerrainTileKey,
) -> BTreeMap<TerrainTileKey, TileShape> {
    let mut sums: BTreeMap<TerrainTileKey, ShapeSum> = BTreeMap::new();
    collect_shapes(node, photo_key, &mut sums);
    sums.into_iter()
        .filter_map(|(key, s)| {
            let (var_u, var_v) = (s.uu - s.u * s.u / s.n, s.vv - s.v * s.v / s.n);
            if var_u < 1e-9 || var_v < 1e-9 {
                return None;
            }
            let sx = (s.ux - s.u * s.x / s.n) / var_u;
            let sz = (s.vz - s.v * s.z / s.n) / var_v;
            Some((
                key,
                TileShape {
                    x0: (s.x - sx * s.u) / s.n,
                    sx,
                    z0: (s.z - sz * s.v) / s.n,
                    sz,
                    altitude: (s.y / s.n) as f32,
                    slope: s.slope,
                    height: s.height,
                },
            ))
        })
        .collect()
}

fn collect_shapes(
    node: &Kn5Node,
    photo_key: &dyn Fn(TerrainTileKey) -> TerrainTileKey,
    out: &mut BTreeMap<TerrainTileKey, ShapeSum>,
) {
    let children = match node {
        Kn5Node::Dummy { children, .. } => children,
        Kn5Node::Mesh(mesh) => {
            if let Some(key) = terrain_tile_from_mesh_name(&mesh.name) {
                let sum = out.entry(photo_key(key)).or_default();
                add_mesh(mesh, sum);
            }
            &mesh.children
        }
    };
    for child in children {
        collect_shapes(child, photo_key, out);
    }
}

fn add_mesh(mesh: &Kn5Mesh, s: &mut ShapeSum) {
    if s.slope.is_empty() {
        s.slope = vec![0.0; SLOPES * SLOPES];
        s.height = vec![f32::NAN; SLOPES * SLOPES];
    }
    for vertex in &mesh.vertices {
        let (u, v) = (f64::from(vertex.uv[0]), f64::from(vertex.uv[1]));
        let [x, y, z] = vertex.position.map(f64::from);
        s.n += 1.0;
        s.u += u;
        s.v += v;
        s.x += x;
        s.y += y;
        s.z += z;
        s.uu += u * u;
        s.vv += v * v;
        s.ux += u * x;
        s.vz += v * z;
    }
    for triangle in mesh.indices.as_chunks::<3>().0 {
        let corners = triangle.map(|i| mesh.vertices[i as usize]);
        let slope = face_slope_deg(corners.map(|c| c.position));
        let uv = corners.map(|c| [c.uv[0] * SLOPES as f32, c.uv[1] * SLOPES as f32]);
        let mut mark = |x: f32, y: f32| {
            let x = (x.max(0.0) as usize).min(SLOPES - 1);
            let y = (y.max(0.0) as usize).min(SLOPES - 1);
            let cell = &mut s.slope[y * SLOPES + x];
            *cell = cell.max(slope);
        };
        mark(
            (uv[0][0] + uv[1][0] + uv[2][0]) / 3.0,
            (uv[0][1] + uv[1][1] + uv[2][1]) / 3.0,
        );
        let area = (uv[1][0] - uv[0][0]) * (uv[2][1] - uv[0][1])
            - (uv[2][0] - uv[0][0]) * (uv[1][1] - uv[0][1]);
        if area.abs() < 1e-6 {
            continue;
        }
        let low = |k: usize| uv[0][k].min(uv[1][k]).min(uv[2][k]).floor().max(0.0) as usize;
        let high = |k: usize| {
            (uv[0][k].max(uv[1][k]).max(uv[2][k]).ceil() as usize).min(SLOPES)
        };
        for y in low(1)..high(1) {
            for x in low(0)..high(0) {
                let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                let side = |a: [f32; 2], b: [f32; 2]| {
                    ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / area
                };
                let (a, b, c) = (side(uv[1], uv[2]), side(uv[2], uv[0]), side(uv[0], uv[1]));
                if a >= 0.0 && b >= 0.0 && c >= 0.0 {
                    mark(px, py);
                    s.height[y * SLOPES + x] = a * corners[0].position[1]
                        + b * corners[1].position[1]
                        + c * corners[2].position[1];
                }
            }
        }
    }
}

fn face_normal(p: [[f32; 3]; 3]) -> [f32; 3] {
    let a = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let b = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Angle of the face from the horizontal; a degenerate face counts as flat.
fn face_slope_deg(p: [[f32; 3]; 3]) -> f32 {
    let n = face_normal(p);
    let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if length < 1e-9 {
        return 0.0;
    }
    (n[1].abs() / length).min(1.0).acos().to_degrees()
}

fn smooth(value: f32, from: f32, to: f32) -> f32 {
    let t = ((value - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Value noise in `0..1` over the ground, with a feature every `cell` metres: the same point gets
/// the same value whichever tile asks.
fn ground_noise(x: f32, z: f32, cell: f32, seed: u32) -> f32 {
    let (gx, gz) = (x / cell, z / cell);
    let (ix, iz) = (gx.floor(), gz.floor());
    let (fx, fz) = (smooth(gx - ix, 0.0, 1.0), smooth(gz - iz, 0.0, 1.0));
    let at = |dx: i32, dz: i32| {
        let h = px_hash(
            (ix as i32).wrapping_add(dx) as u32,
            (iz as i32).wrapping_add(dz) as u32,
            seed,
        );
        (h & 0xFFFF) as f32 / 65_535.0
    };
    let near = at(0, 0) + (at(1, 0) - at(0, 0)) * fx;
    let far = at(0, 1) + (at(1, 1) - at(0, 1)) * fx;
    near + (far - near) * fz
}

fn luma(c: [f32; 3]) -> f32 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

/// Brightness the ground keeps of a photo brightness: shadows are lifted, whites held back.
///
/// The photo was taken under one sun, and the game lights the ground again: a shadow left black in
/// the texture stays black at any hour, and a white slab burns under the default filter.
fn relit(y: f32) -> f32 {
    const KNEE: f32 = 108.0;
    const FLOOR: f32 = 50.0;
    if y < KNEE {
        FLOOR + y * (KNEE - FLOOR) / KNEE
    } else if y > 190.0 {
        190.0 + (y - 190.0) * 0.4
    } else {
        y
    }
}

/// The photo colour with [`relit`] brightness, its hue kept.
fn relight(p: [f32; 3]) -> [f32; 3] {
    let y = luma(p);
    let shift = relit(y) - y;
    p.map(|c| (c + shift).clamp(0.0, 232.0))
}

/// Weights of grass, dry grass, earth and rock for a spot the low-passed photo sees as `q`.
///
/// `curve` is the metres the spot stands above its surroundings: crests are bare, gullies green.
fn cover(
    q: [f32; 3],
    slope: f32,
    curve: f32,
    altitude: f32,
    latitude: f32,
    patch: [f32; 3],
) -> [f32; 4] {
    let y = luma(q);
    let [r, g, b] = q;
    let green = (2.0 * g - r - b) / (y + 20.0);
    let warm = (r - b) / (y + 20.0);
    let spread = (r.max(g).max(b) - r.min(g).min(b)) / (r.max(g).max(b) + 1.0);
    // Dark ground seen from above is canopy or scrub, so it is green underneath.
    let mut grass = smooth(green, 0.0, 0.12) + smooth(90.0 - y, 0.0, 35.0) * 0.7 + 0.12;
    let mut dry = smooth(warm, 0.06, 0.24) * smooth(y, 70.0, 125.0) + 0.08;
    let mut earth = smooth(warm, 0.02, 0.16) * smooth(160.0 - y, 0.0, 60.0) * 0.8 + 0.12;
    let mut rock = smooth(0.14 - spread, 0.0, 0.1) * smooth(y, 105.0, 165.0);
    // Around 30 degrees of latitude summers are dry; high up, soil is thin.
    let arid = (1.0 - (latitude.abs() - 29.0).abs() / 20.0).clamp(0.0, 1.0);
    dry += grass * arid * 0.3;
    grass *= 1.0 - arid * 0.3;
    rock += ((altitude - 1700.0) / 900.0).clamp(0.0, 0.6);
    grass *= 0.35 + 1.3 * patch[0] * patch[0];
    dry *= 0.35 + 1.3 * patch[1] * patch[1];
    earth *= 0.35 + 1.3 * patch[2] * patch[2];
    let steep = smooth(slope, 26.0, 40.0);
    earth += steep * 1.2;
    rock += smooth(slope, 40.0, 55.0) * 1.5;
    grass *= 1.0 - 0.6 * steep;
    let crest = smooth(curve, 0.1, CURVE_M);
    let gully = smooth(-curve, 0.1, CURVE_M);
    earth += crest * 0.6;
    rock += crest * 0.5;
    grass += gully * 0.8;
    let weights = [grass, dry, earth, rock].map(|w| w.powf(PATCH_SHARPNESS));
    let total: f32 = weights.iter().sum();
    weights.map(|w| w / total.max(1e-3))
}

/// Bilinear read of a square grid at `(u, v)` in `0..1`.
fn bilinear<const N: usize>(grid: &[[f32; N]], side: usize, u: f32, v: f32) -> [f32; N] {
    let fx = (u * side as f32 - 0.5).clamp(0.0, side as f32 - 1.0);
    let fy = (v * side as f32 - 0.5).clamp(0.0, side as f32 - 1.0);
    let (x, y) = (fx as usize, fy as usize);
    let (x1, y1) = ((x + 1).min(side - 1), (y + 1).min(side - 1));
    let (tx, ty) = (fx - x as f32, fy - y as f32);
    let mut out = [0.0; N];
    for (k, value) in out.iter_mut().enumerate() {
        let top = grid[y * side + x][k] + (grid[y * side + x1][k] - grid[y * side + x][k]) * tx;
        let bottom =
            grid[y1 * side + x][k] + (grid[y1 * side + x1][k] - grid[y1 * side + x][k]) * tx;
        *value = top + (bottom - top) * ty;
    }
    out
}

fn low_pass(rgba: &[u8], width: usize, height: usize) -> Vec<[f32; 3]> {
    let mut out = Vec::with_capacity(LOW * LOW);
    for j in 0..LOW {
        let y0 = j * height / LOW;
        let y1 = ((j + 1) * height / LOW).max(y0 + 1).min(height);
        for i in 0..LOW {
            let x0 = i * width / LOW;
            let x1 = ((i + 1) * width / LOW).max(x0 + 1).min(width);
            let mut sum = [0.0_f32; 3];
            let mut count = 0.0_f32;
            for y in y0..y1.max(y0) {
                for x in x0..x1.max(x0) {
                    for k in 0..3 {
                        sum[k] += f32::from(rgba[(y * width + x) * 4 + k]);
                    }
                    count += 1.0;
                }
            }
            out.push(sum.map(|s| s / count.max(1.0)));
        }
    }
    out
}

/// Everything about one spot of a tile that its colour and its mask are painted from.
struct Spot {
    /// Low-passed photo.
    q: [f32; 3],
    weights: [f32; 4],
    /// How much the ground colour replaces the photo, `0..1`.
    near: f32,
    /// How much of the gravel strip this is, `0..1`.
    verge: f32,
    x: f32,
    z: f32,
}

struct TileField<'a> {
    low: Vec<[f32; 3]>,
    shape: Option<&'a TileShape>,
    edge: Vec<[f32; 1]>,
    ground: Option<&'a Ground>,
}

impl<'a> TileField<'a> {
    fn new(
        low: Vec<[f32; 3]>,
        shape: Option<&'a TileShape>,
        ground: Option<&'a Ground>,
    ) -> Self {
        let edge = match (shape, ground) {
            (Some(shape), Some(ground)) => (0..FIELD * FIELD)
                .map(|i| {
                    let u = ((i % FIELD) as f64 + 0.5) / FIELD as f64;
                    let v = ((i / FIELD) as f64 + 0.5) / FIELD as f64;
                    [ground.route.edge_distance(
                        (shape.x0 + shape.sx * u) as f32,
                        (shape.z0 + shape.sz * v) as f32,
                    )]
                })
                .collect(),
            _ => Vec::new(),
        };
        Self {
            low,
            shape,
            edge,
            ground,
        }
    }

    fn spot(&self, u: f32, v: f32) -> Spot {
        let q = bilinear(&self.low, LOW, u, v);
        let (mut x, mut z, mut slope, mut altitude) = (u * 400.0, v * 400.0, 0.0, 0.0);
        let mut curve = 0.0;
        if let Some(shape) = self.shape {
            x = (shape.x0 + shape.sx * f64::from(u)) as f32;
            z = (shape.z0 + shape.sz * f64::from(v)) as f32;
            let sx = ((u * SLOPES as f32).max(0.0) as usize).min(SLOPES - 1);
            let sy = ((v * SLOPES as f32).max(0.0) as usize).min(SLOPES - 1);
            slope = shape.slope[sy * SLOPES + sx];
            curve = shape.curve(sx, sy);
            altitude = shape.altitude;
        }
        // Two sizes of patch, the small one ragging the outline of the large one.
        let ragged = |cell: f32, seed: u32| {
            0.65 * ground_noise(x, z, cell, seed) + 0.35 * ground_noise(x, z, cell * 0.27, seed + 40)
        };
        let patch = [ragged(7.0, 301), ragged(9.0, 302), ragged(5.0, 303)];
        let latitude = self.ground.map_or(45.0, |g| g.latitude);
        let weights = cover(q, slope, curve, altitude, latitude, patch);
        let mut near = 0.0;
        let mut verge = 0.0;
        if !self.edge.is_empty() {
            let edge = bilinear(&self.edge, FIELD, u, v)[0];
            near = 1.0 - smooth(edge, NEAR_M, FAR_M);
            if edge < 4.5 {
                let reach = 0.35 + 2.2 * ground_noise(x, z, 2.3, 304)
                    + 1.2 * (ground_noise(x, z, 0.6, 305) - 0.5)
                    + 0.5 * (ground_noise(x, z, 0.25, 308) - 0.5);
                verge = 1.0 - smooth(edge, reach - 0.15, reach + 0.15);
            }
        }
        Spot {
            q,
            weights,
            near,
            verge,
            x,
            z,
        }
    }
}

/// Colour of one photo texel `p` at `spot`.
fn ground_colour(p: [f32; 3], spot: &Spot) -> [f32; 3] {
    let lit = relight(p);
    if spot.near <= 0.0 && spot.verge <= 0.0 {
        return lit;
    }
    let mut base = [0.0_f32; 3];
    for (weight, colour) in spot.weights.iter().zip(GROUND_COLOURS) {
        for k in 0..3 {
            base[k] += weight * colour[k];
        }
    }
    let clump = ground_noise(spot.x, spot.z, 1.3, 306) - 0.5;
    let speck = ground_noise(spot.x, spot.z, 0.4, 307) - 0.5;
    let base_y = luma(base);
    let low_y = relit(luma(spot.q));
    // A soft tint: the hue of the photo around the spot and part of its light and shade.
    let shade = (1.0 + (low_y - 100.0) / 100.0 * 0.3).clamp(0.85, 1.15);
    let fine = 1.0 + clump * 0.6 + speck * 0.48;
    let q_scale = base_y / luma(spot.q).max(20.0);
    let mut out = [0.0_f32; 3];
    for k in 0..3 {
        let tinted = (base[k] * 0.75 + (spot.q[k] * q_scale).min(230.0) * 0.25) * shade * fine;
        out[k] = lit[k] + (tinted - lit[k]) * spot.near;
    }
    if spot.verge > 0.0 {
        // Single stones, light and dark.
        let pebble = ground_noise(spot.x, spot.z, 0.18, 309);
        let stone = smooth(pebble, 0.72, 0.85) * 0.45 - smooth(0.28 - pebble, 0.0, 0.13) * 0.35;
        let gravel = 1.0 + speck * 0.45 + clump * 0.18 + stone;
        for k in 0..3 {
            out[k] += (VERGE_COLOUR[k] * gravel - out[k]) * spot.verge;
        }
    }
    out.map(|c| c.clamp(0.0, 232.0))
}

fn encode_fast_png(data: &[u8], width: u32, height: u32) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    let mut encoder = png::Encoder::new(&mut out, width, height);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_compression(png::Compression::Fast);
    let mut writer = encoder
        .write_header()
        .map_err(|error| crate::AcFormatsError::Png(error.to_string()))?;
    writer
        .write_image_data(data)
        .map_err(|error| crate::AcFormatsError::Png(error.to_string()))?;
    writer
        .finish()
        .map_err(|error| crate::AcFormatsError::Png(error.to_string()))?;
    // The encoder grows its buffer by doubling; a dressed photo lives until its file is written.
    out.shrink_to_fit();
    Ok(out)
}

/// The photo of a tile as the track embeds it, and the mask of its detail layers when asked for.
pub(crate) struct DressedTile {
    pub(crate) photo: Vec<u8>,
    pub(crate) mask: Option<Vec<u8>>,
}

pub(crate) fn dress_tile(
    bytes: &[u8],
    shape: Option<&TileShape>,
    ground: Option<&Ground>,
    with_mask: bool,
) -> Result<DressedTile> {
    let (width, height, rgba) = crate::dds::decode_image_rgba8(bytes)?;
    let (w, h) = (width as usize, height as usize);
    let field = TileField::new(low_pass(&rgba, w, h), shape, ground);
    // The spot is the same over a few texels: sampled every other one and reused.
    let mut rgb = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        for x in 0..w {
            let u = (x as f32 + 0.5) / w as f32;
            let i = (y * w + x) * 4;
            let p = [
                f32::from(rgba[i]),
                f32::from(rgba[i + 1]),
                f32::from(rgba[i + 2]),
            ];
            let edge = if field.edge.is_empty() {
                FAR_M + 1.0
            } else {
                bilinear(&field.edge, FIELD, u, v)[0]
            };
            let colour = if edge < FAR_M {
                ground_colour(p, &field.spot(u, v))
            } else {
                relight(p)
            };
            rgb.extend(colour.map(|c| c.round() as u8));
        }
    }
    let photo = encode_fast_png(&rgb, width, height)?;
    let mask = if with_mask {
        let side = MASK.min(w.max(h)).max(1);
        let mut mask = Vec::with_capacity(side * side * 4);
        for y in 0..side {
            for x in 0..side {
                let spot = field.spot(
                    (x as f32 + 0.5) / side as f32,
                    (y as f32 + 0.5) / side as f32,
                );
                let mut weights = spot.weights.map(|w| w * (1.0 - spot.verge));
                // The strip beside the asphalt is gravel: the grain of the rock and earth
                // layers, and no blades.
                weights[2] += spot.verge * 0.35;
                weights[3] += spot.verge * 0.65;
                mask.extend(weights.map(|w| (w * 255.0).round().clamp(0.0, 255.0) as u8));
            }
        }
        Some(crate::kn5::encode_rgba_png(side as u32, side as u32, &mask)?)
    } else {
        None
    };
    Ok(DressedTile { photo, mask })
}

/// Moves the steep triangles of every terrain tile mesh into meshes of their own with a bank
/// material, mapped along the face instead of from above.
///
/// The triangles are the same ones and the new mesh keeps the collision prefix, so the car meets
/// exactly the same ground. Returns how many triangles moved.
///
/// The colour of a face is the colour of the ground around it, taken from the dressed photo of its
/// tile and rounded to a fixed palette ([`bank_colour`]); the texture only gives it its grain.
pub(crate) fn split_steep_faces(
    scene: &mut Kn5Scene,
    photos: &[PhotoTextureInput],
) -> Result<usize> {
    let mut walk = BankWalk {
        materials: &scene.materials,
        textures: &scene.textures,
        photos: HashMap::new(),
        used: Vec::new(),
        sum: [0.0; 3],
        count: 0.0,
    };
    let first = walk.materials.len();
    let moved = split_node(&mut scene.root, &mut walk, first);
    let BankWalk {
        used, sum, count, ..
    } = walk;
    if moved == 0 {
        return Ok(0);
    }
    let side = 4;
    let mask: Vec<u8> = [255, 0, 0, 0].repeat(side * side);
    push_texture(
        scene,
        BANK_MASK,
        crate::kn5::encode_rgba_png(side as u32, side as u32, &mask)?,
    );
    // Only what a face of the scene uses is painted.
    let uses = |kind: usize| used.iter().any(|slot| slot / BANK_BINS == kind);
    let earth = if uses(0) {
        Some(earth_bank_texture()?)
    } else {
        None
    };
    let rock = if uses(1) {
        Some(rock_face_texture(photos)?)
    } else {
        None
    };
    for slot in used {
        let (kind, bin) = (slot / BANK_BINS, slot % BANK_BINS);
        let label = BANK_KINDS[kind];
        let colour = format!("bank_{label}_{bin}.png");
        let detail = format!("bank_{label}_detail.png");
        // The rock shares the relief of the cuttings: one texture for both.
        let normal = if kind == 0 {
            "bank_earth_normal.png"
        } else {
            "rock_normal.png"
        }
        .to_string();
        push_texture(scene, &colour, bank_colour_png(bank_colour(kind, bin))?);
        if let Some(texture) = if kind == 0 { earth } else { rock.as_ref() } {
            push_texture(scene, &detail, texture.detail.clone());
            push_texture(scene, &normal, texture.normal.clone());
        }
        scene.materials.push(bank_material(
            format!("mat_bank_{label}_{bin}"),
            colour,
            &detail,
            normal,
        ));
    }
    if count > 0.0 {
        tone_rock(scene, sum.map(|c| c / count))?;
    }
    Ok(moved)
}

/// The stone of the cuttings as a detail layer: the picture and the relief `mat_rock` is drawn
/// with, photo included, in grey so that the colour of the face stays the ground's.
///
/// Built apart from the scene, so a file without a cutting of its own gets the same stone.
fn rock_face_texture(photos: &[PhotoTextureInput]) -> Result<BankTexture> {
    let mut stone = Kn5Scene {
        materials: crate::kn5::generate_default_materials()
            .into_iter()
            .filter(|m| m.name == "mat_rock")
            .collect(),
        textures: crate::kn5::default_textures_named(&["rock.png", "rock_normal.png"])?,
        root: Kn5Node::dummy("stone", crate::kn5::Transform4x4::identity(), Vec::new()),
    };
    crate::photo_textures::apply_photo_textures(&mut stone, photos)?;
    let data = |name: &str| {
        stone
            .textures
            .iter()
            .find(|t| t.name == name)
            .map(|t| t.data.clone())
            .ok_or_else(|| {
                crate::AcFormatsError::InvalidInput(format!("the texture {name} is missing"))
            })
    };
    let (width, height, rgba) = crate::dds::decode_image_rgba8(&data("rock.png")?)?;
    let mut rgb: Vec<u8> = rgba
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|p| [p[0], p[1], p[2]])
        .collect();
    neutralise_detail(&mut rgb, DETAIL_MEAN_SRGB, 0.0);
    Ok(BankTexture {
        detail: crate::photo_textures::encode_png(&rgb, width, height)?,
        normal: data("rock_normal.png")?,
    })
}

fn push_texture(scene: &mut Kn5Scene, name: &str, data: Vec<u8>) {
    if !scene.textures.iter().any(|texture| texture.name == name) {
        scene.textures.push(Kn5Texture::new(name, data));
    }
}

/// A multi-layer material whose diffuse is the local colour and whose only layer is the grain of
/// the face, repeating with the mesh UV.
fn bank_material(name: String, colour: String, detail: &str, normal: String) -> Kn5Material {
    let mut material = Kn5Material::standard_per_pixel(name, colour.clone(), 0.3, 0.3, 0.02, 4.0);
    material.shader = "ksMultilayer_fresnel_nm".to_string();
    material.texture_mappings = [
        ("txDiffuse", colour.as_str()),
        ("txMask", BANK_MASK),
        ("txDetailR", detail),
        ("txDetailG", detail),
        ("txDetailB", detail),
        ("txDetailA", detail),
    ]
    .into_iter()
    .enumerate()
    .map(|(slot, (input, texture))| TextureMapping {
        name: input.to_string(),
        slot: slot as i32,
        texture_name: texture.to_string(),
    })
    .collect();
    material.texture_mappings.push(TextureMapping {
        name: "txDetailNM".to_string(),
        slot: 21,
        texture_name: normal,
    });
    for (input, value) in [
        ("multR", 1.0),
        ("multG", 1.0),
        ("multB", 1.0),
        ("multA", 1.0),
        ("ksAlphaRef", 0.0),
        ("magicMult", 255.0 / DETAIL_MEAN_SRGB),
        ("fresnelC", 0.0),
        ("fresnelEXP", 4.0),
        ("fresnelMaxLevel", 0.0),
    ] {
        material
            .properties
            .retain(|p| !p.name.eq_ignore_ascii_case(input));
        material.properties.push(ShaderProperty::scalar(input, value));
    }
    material
        .properties
        .push(ShaderProperty::vec2("detailNMMult", [1.0, 1.0]));
    material
}

/// The palette entry nearest to a ground colour.
fn bank_bin(colour: [f32; 3]) -> usize {
    let y = luma(colour).max(1.0);
    let level = BANK_LUMAS
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - y).abs().total_cmp(&(b.1 - y).abs()))
        .map_or(0, |(i, _)| i);
    let chroma = |c: [f32; 3]| {
        let y = luma(c).max(1.0);
        [c[0] / y, c[2] / y]
    };
    let here = chroma(colour);
    let off = |hue: &[f32; 3]| {
        let c = chroma(*hue);
        (c[0] - here[0]).squared() + (c[1] - here[1]).squared()
    };
    let hue = BANK_HUES
        .iter()
        .enumerate()
        .min_by(|a, b| off(a.1).total_cmp(&off(b.1)))
        .map_or(0, |(i, _)| i);
    hue * BANK_LUMAS.len() + level
}

/// Colour of a palette entry; bare rock is the same ground, a touch greyer.
fn bank_colour(kind: usize, bin: usize) -> [f32; 3] {
    let hue = BANK_HUES[bin / BANK_LUMAS.len()];
    let y = BANK_LUMAS[bin % BANK_LUMAS.len()];
    let scale = y / luma(hue);
    let earth = hue.map(|c| c * scale);
    if kind == 0 {
        return earth;
    }
    let grey = [y * 1.02, y, y * 0.95];
    std::array::from_fn(|k| earth[k] + (grey[k] - earth[k]) * 0.2)
}

/// The diffuse of a palette entry: its colour with broad lighter and darker stains.
fn bank_colour_png(colour: [f32; 3]) -> Result<Vec<u8>> {
    const SIDE: u32 = 64;
    let mut rgb = Vec::with_capacity((SIDE * SIDE * 3) as usize);
    for y in 0..SIDE {
        for x in 0..SIDE {
            let (u, v) = (
                (x as f32 + 0.5) / SIDE as f32,
                (y as f32 + 0.5) / SIDE as f32,
            );
            let stain = 1.0 + (fbm(u, v, 4, 3, 311) - 0.5) * 0.45;
            rgb.extend(colour.map(|c| (c * stain).round().clamp(0.0, 232.0) as u8));
        }
    }
    encode_fast_png(&rgb, SIDE, SIDE)
}

/// Brings the rock of the cuttings into the palette of the stage, its light and shade kept.
fn tone_rock(scene: &mut Kn5Scene, ground: [f32; 3]) -> Result<()> {
    let Some(name) = scene
        .materials
        .iter()
        .find(|m| m.name == "mat_rock")
        .and_then(|m| {
            m.texture_mappings
                .iter()
                .find(|t| t.name == "txDiffuse")
                .map(|t| t.texture_name.clone())
        })
    else {
        return Ok(());
    };
    let Some(texture) = scene.textures.iter_mut().find(|t| t.name == name) else {
        return Ok(());
    };
    let Ok((width, height, rgba)) = crate::dds::decode_image_rgba8(&texture.data) else {
        return Ok(());
    };
    let pixel = |p: &[u8; 4]| [f32::from(p[0]), f32::from(p[1]), f32::from(p[2])];
    let pixels = rgba.as_chunks::<4>().0;
    let mean = pixels.iter().map(|p| f64::from(luma(pixel(p)))).sum::<f64>()
        / pixels.len().max(1) as f64;
    // The rock of the banks of the place, and `mat_rock` is lit like them: one stone.
    let target = bank_colour(1, bank_bin(ground));
    let rgb: Vec<u8> = pixels
        .iter()
        .flat_map(|p| {
            let relative = luma(pixel(p)) / (mean as f32).max(1.0);
            target.map(|c| (c * relative).round().clamp(0.0, 232.0) as u8)
        })
        .collect();
    texture.data = encode_fast_png(&rgb, width, height)?;
    Ok(())
}

/// What the split reads from the scene and gathers over it.
struct BankWalk<'a> {
    materials: &'a [Kn5Material],
    textures: &'a [Kn5Texture],
    /// Low-passed photo per material, empty when it has none that can be read.
    photos: HashMap<usize, Vec<[f32; 3]>>,
    /// Palette slots in the order they were first needed: their materials follow that order.
    used: Vec<usize>,
    sum: [f32; 3],
    count: f32,
}

impl BankWalk<'_> {
    fn photo(&mut self, material: usize) -> &[[f32; 3]] {
        let (materials, textures) = (self.materials, self.textures);
        self.photos.entry(material).or_insert_with(|| {
            materials
                .get(material)
                .and_then(|m| m.texture_mappings.iter().find(|t| t.name == "txDiffuse"))
                .and_then(|t| textures.iter().find(|x| x.name == t.texture_name))
                .and_then(|x| crate::dds::decode_image_rgba8(&x.data).ok())
                .map_or_else(Vec::new, |(w, h, rgba)| {
                    low_pass(&rgba, w as usize, h as usize)
                })
        })
    }

    /// Material of a palette slot, counted from `first`.
    fn material(&mut self, slot: usize, first: usize) -> usize {
        let at = self.used.iter().position(|&s| s == slot).unwrap_or_else(|| {
            self.used.push(slot);
            self.used.len() - 1
        });
        first + at
    }
}

fn split_node(node: &mut Kn5Node, walk: &mut BankWalk<'_>, first: usize) -> usize {
    let Kn5Node::Dummy { children, .. } = node else {
        return 0;
    };
    let mut moved = 0;
    let mut banks = Vec::new();
    for child in children.iter_mut() {
        match child {
            Kn5Node::Mesh(mesh) if terrain_tile_from_mesh_name(&mesh.name).is_some() => {
                let (count, made) = split_mesh(mesh, walk, first);
                moved += count;
                banks.extend(made);
            }
            other => moved += split_node(other, walk, first),
        }
    }
    // A mesh whose every triangle left has nothing to draw.
    children.retain(|child| !matches!(child, Kn5Node::Mesh(m) if m.indices.is_empty()));
    children.extend(banks.into_iter().map(Kn5Node::Mesh));
    moved
}

/// Which triangles of a mesh are bank earth (0) or rock (1).
///
/// The slope decides, and then a triangle that two of its neighbours disagree with follows them
/// when its own slope is close to the limit: that takes the teeth off the edge of a face.
fn steep_kinds(mesh: &Kn5Mesh) -> Vec<Option<usize>> {
    let triangles = mesh.indices.as_chunks::<3>().0;
    let slopes: Vec<f32> = triangles
        .iter()
        .map(|t| face_slope_deg(t.map(|i| mesh.vertices[i as usize].position)))
        .collect();
    let mut kind: Vec<Option<usize>> = slopes
        .iter()
        .map(|&s| (s > BANK_SLOPE_DEG).then_some(usize::from(s > ROCK_SLOPE_DEG)))
        .collect();
    let edges = |t: &[u32; 3]| {
        [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| (a.min(b), a.max(b)))
    };
    let mut sharing: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, triangle) in triangles.iter().enumerate() {
        for edge in edges(triangle) {
            sharing.entry(edge).or_default().push(i);
        }
    }
    for _ in 0..2 {
        let before = kind.clone();
        for (i, triangle) in triangles.iter().enumerate() {
            let around: Vec<Option<usize>> = edges(triangle)
                .iter()
                .flat_map(|e| sharing[e].iter())
                .filter(|&&n| n != i)
                .map(|&n| before[n])
                .collect();
            let steep: Vec<usize> = around.iter().copied().flatten().collect();
            if before[i].is_none() && steep.len() >= 2 && slopes[i] > BANK_SLOPE_DEG - TOOTH_DEG {
                kind[i] = steep.first().copied();
            } else if before[i].is_some()
                && around.len() - steep.len() >= 2
                && slopes[i] < BANK_SLOPE_DEG + TOOTH_DEG
            {
                kind[i] = None;
            }
        }
    }
    drop_small_patches(mesh, &mut kind);
    kind
}

/// A patch of rock smaller than [`MIN_PATCH_M2`] becomes earth, and a whole patch of bank that
/// small stays ground: a lone triangle of another material reads as a shard.
fn drop_small_patches(mesh: &Kn5Mesh, kind: &mut [Option<usize>]) {
    let triangles = mesh.indices.as_chunks::<3>().0;
    let area = |i: usize| {
        let n = face_normal(triangles[i].map(|v| mesh.vertices[v as usize].position));
        (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() * 0.5
    };
    // Corners are matched by position: neighbours need not share their vertices.
    let corner = |v: u32| mesh.vertices[v as usize].position.map(f32::to_bits);
    let edges = |t: &[u32; 3]| {
        [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| {
            let (a, b) = (corner(a), corner(b));
            (a.min(b), a.max(b))
        })
    };
    let mut sharing: HashMap<_, Vec<usize>> = HashMap::new();
    for (i, triangle) in triangles.iter().enumerate() {
        for edge in edges(triangle) {
            sharing.entry(edge).or_default().push(i);
        }
    }
    // First the rock inside the banks, then the banks as a whole.
    for (member, instead) in [
        (Some(1), Some(0)),
        (None, None),
    ] {
        let belongs = |k: Option<usize>| match member {
            Some(_) => k == member,
            None => k.is_some(),
        };
        let mut seen = vec![false; triangles.len()];
        for start in 0..triangles.len() {
            if seen[start] || !belongs(kind[start]) {
                continue;
            }
            seen[start] = true;
            let mut patch = vec![start];
            let mut next = 0;
            while next < patch.len() {
                for edge in edges(&triangles[patch[next]]) {
                    for &n in &sharing[&edge] {
                        if !seen[n] && belongs(kind[n]) {
                            seen[n] = true;
                            patch.push(n);
                        }
                    }
                }
                next += 1;
            }
            if patch.iter().map(|&i| area(i)).sum::<f32>() < MIN_PATCH_M2 {
                for i in patch {
                    kind[i] = instead;
                }
            }
        }
    }
}

/// Colour of the bank faces of a mesh: the earth of the ground that touches them. The photo under
/// a face is painted as grey rock, so it is not asked, and the result is pulled towards earth.
fn ground_around(mesh: &Kn5Mesh, kind: &[Option<usize>], photo: &[[f32; 3]]) -> [f32; 3] {
    let triangles = mesh.indices.as_chunks::<3>().0;
    let mut on_bank = vec![false; mesh.vertices.len()];
    for (triangle, _) in triangles.iter().zip(kind).filter(|(_, k)| k.is_some()) {
        for &v in triangle {
            on_bank[v as usize] = true;
        }
    }
    let mut sum = [0.0_f32; 3];
    let mut count = 0.0_f32;
    for (triangle, _) in triangles.iter().zip(kind).filter(|(_, k)| k.is_none()) {
        if photo.is_empty() || !triangle.iter().any(|&v| on_bank[v as usize]) {
            continue;
        }
        let uv = triangle.map(|i| mesh.vertices[i as usize].uv);
        let cell = |k: usize| {
            let at = (uv[0][k] + uv[1][k] + uv[2][k]) / 3.0 * LOW as f32;
            (at.max(0.0) as usize).min(LOW - 1)
        };
        let here = photo[cell(1) * LOW + cell(0)];
        for k in 0..3 {
            sum[k] += here[k];
        }
        count += 1.0;
    }
    let earth = GROUND_COLOURS[2];
    if count == 0.0 {
        return earth;
    }
    std::array::from_fn(|k| (sum[k] / count + earth[k]) * 0.5)
}

fn split_mesh(mesh: &mut Kn5Mesh, walk: &mut BankWalk<'_>, first: usize) -> (usize, Vec<Kn5Mesh>) {
    let kind = steep_kinds(mesh);
    let steep = kind.iter().flatten().count();
    if steep < MIN_BANK_TRIANGLES || !mesh.children.is_empty() {
        return (0, Vec::new());
    }
    let colour = ground_around(mesh, &kind, walk.photo(mesh.material_id));

    let mut banks = Vec::new();
    for (which, label) in ["earth", "rock"].into_iter().enumerate() {
        let mut vertices: Vec<Kn5Vertex> = Vec::new();
        let mut indices = Vec::new();
        // A vertex is copied once per direction it is mapped along.
        let mut seen: HashMap<(u32, bool), u32> = HashMap::new();
        for (triangle, _) in mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .zip(&kind)
            .filter(|(_, k)| **k == Some(which))
        {
            let n = face_normal(triangle.map(|i| mesh.vertices[i as usize].position));
            let along_z = n[0].abs() > n[2].abs();
            for &index in triangle {
                let next = vertices.len() as u32;
                let at = *seen.entry((index, along_z)).or_insert(next);
                if at == next {
                    let mut vertex = mesh.vertices[index as usize];
                    let [x, y, z] = vertex.position;
                    let along = if along_z { z } else { x };
                    let period = if which == 0 {
                        BANK_PERIOD_M
                    } else {
                        ROCK_PERIOD_M
                    };
                    vertex.uv = [along / period, -y / period];
                    vertex.tangent = if along_z { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
                    vertices.push(vertex);
                }
                indices.push(at);
            }
        }
        if indices.is_empty() || vertices.len() > usize::from(u16::MAX) {
            continue;
        }
        for k in 0..3 {
            walk.sum[k] += colour[k];
        }
        walk.count += 1.0;
        let material_id = walk.material(which * BANK_BINS + bank_bin(colour), first);

        let stem = mesh.name.trim_start_matches(|c: char| c.is_ascii_digit());
        let stem = stem
            .trim_start_matches("GRASS_")
            .trim_start_matches("tile_")
            .replace("__tile_", "_at_");
        // A mesh that collides keeps colliding as grass; a drawn-only one stays drawn-only.
        let prefix = if mesh.name.starts_with(|c: char| c.is_ascii_digit()) {
            "1GRASS_bank"
        } else {
            "BANK"
        };
        banks.push(Kn5Mesh {
            name: format!("{prefix}_{label}_{stem}"),
            vertices,
            indices,
            material_id,
            is_transparent: mesh.is_transparent,
            is_renderable: mesh.is_renderable,
            cast_shadows: mesh.cast_shadows,
            no_shadows: mesh.no_shadows,
            is_visible: mesh.is_visible,
            layer: mesh.layer,
            lod_in: mesh.lod_in,
            lod_out: mesh.lod_out,
            bounding_sphere: mesh.bounding_sphere,
            children: Vec::new(),
        });
    }

    // Drop the moved triangles and the vertices only they used.
    let mut remap = vec![u32::MAX; mesh.vertices.len()];
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for (triangle, kind) in mesh.indices.as_chunks::<3>().0.iter().zip(&kind) {
        if kind.is_some() {
            continue;
        }
        for &index in triangle {
            if remap[index as usize] == u32::MAX {
                remap[index as usize] = vertices.len() as u32;
                vertices.push(mesh.vertices[index as usize]);
            }
            indices.push(remap[index as usize]);
        }
    }
    mesh.vertices = vertices;
    mesh.indices = indices;
    (steep, banks)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line() -> Vec<AiSplinePoint> {
        (0..200)
            .map(|i| AiSplinePoint::new([i as f32, 0.0, 100.0], 3.0))
            .collect()
    }

    fn flat_shape() -> TileShape {
        TileShape {
            x0: 0.0,
            sx: 200.0,
            z0: 0.0,
            sz: 200.0,
            altitude: 500.0,
            slope: vec![0.0; SLOPES * SLOPES],
            height: Vec::new(),
        }
    }

    /// A photo of one flat colour over a 200 m tile with the road across its middle.
    fn dressed(colour: [u8; 3]) -> (usize, Vec<u8>, Vec<u8>) {
        let side = 512_u32;
        let rgba: Vec<u8> = (0..side * side)
            .flat_map(|_| [colour[0], colour[1], colour[2], 255])
            .collect();
        let photo = crate::kn5::encode_rgba_png(side, side, &rgba).expect("png");
        let ground = Ground::new(&line(), 40.0);
        let tile = dress_tile(&photo, Some(&flat_shape()), Some(&ground), true).expect("dress");
        let (_, _, photo) = crate::dds::decode_image_rgba8(&tile.photo).expect("png");
        let (_, _, mask) = crate::dds::decode_image_rgba8(&tile.mask.expect("mask")).expect("png");
        (side as usize, photo, mask)
    }

    fn at(image: &[u8], side: usize, x_m: f32, z_m: f32) -> [f32; 4] {
        let (x, y) = (
            (x_m / 200.0 * side as f32) as usize,
            (z_m / 200.0 * side as f32) as usize,
        );
        std::array::from_fn(|k| f32::from(image[(y * side + x) * 4 + k]))
    }

    fn mean_row(image: &[u8], side: usize, z_m: f32) -> f32 {
        (10..190)
            .map(|x| {
                let [r, g, b, _] = at(image, side, x as f32, z_m);
                luma([r, g, b])
            })
            .sum::<f32>()
            / 180.0
    }

    #[test]
    fn a_black_photo_is_not_black_beside_the_road_nor_far_from_it() {
        let (side, photo, _) = dressed([8, 9, 8]);
        for z in [104.5, 112.0, 130.0, 190.0] {
            let y = mean_row(&photo, side, z);
            assert!(y > 45.0, "luminance {y} at z {z}");
        }
    }

    #[test]
    fn the_photo_gives_way_near_the_road_and_comes_back_far_from_it() {
        // A blue roof colour: nothing that grows is blue.
        let (side, photo, _) = dressed([60, 110, 190]);
        let near = at(&photo, side, 100.0, 112.0);
        let far = at(&photo, side, 100.0, 180.0);
        assert!(near[2] < near[0] + 25.0, "still blue beside the road: {near:?}");
        assert!(far[2] > far[0] + 100.0, "the far photo changed hue: {far:?}");
    }

    #[test]
    fn the_strip_beside_the_asphalt_is_gravel_with_a_ragged_edge() {
        let (side, _, mask) = dressed([60, 90, 40]);
        // Outer limit of the earth layer, column by column, walking away from the road edge.
        let limit = |x: usize| {
            let start = (103.2 / 200.0 * side as f32) as usize;
            (start..start + 30)
                .find(|&y| {
                    let t = (y * side + x) * 4;
                    u32::from(mask[t + 2]) + u32::from(mask[t + 3]) < 170
                })
                .unwrap_or(start + 30)
        };
        let limits: Vec<usize> = (20..side - 20).map(limit).collect();
        let (low, high) = (limits.iter().min(), limits.iter().max());
        assert!(high.unwrap() - low.unwrap() >= 3, "straight edge: {low:?}..{high:?}");
        let just_off = at(&mask, side, 100.0, 103.4);
        assert!(just_off[2] + just_off[3] > 200.0, "no gravel at the asphalt: {just_off:?}");
    }

    fn mesh(name: &str, rise: f32) -> Kn5Mesh {
        // A strip of eight triangles climbing `rise` metres over each metre of run.
        let mut vertices = Vec::new();
        for i in 0..5 {
            for z in [0.0_f32, 1.0] {
                vertices.push(Kn5Vertex::new(
                    [i as f32, i as f32 * rise, z],
                    [0.0, 1.0, 0.0],
                    [i as f32 / 4.0, z],
                ));
            }
        }
        let mut indices = Vec::new();
        for i in 0..4_u32 {
            let a = i * 2;
            indices.extend([a, a + 1, a + 2, a + 2, a + 1, a + 3]);
        }
        Kn5Mesh::visual(name, vertices, indices, 0)
    }

    #[test]
    fn steep_faces_move_to_a_bank_mesh_with_the_same_triangles() {
        let mut scene = Kn5Scene::with_default_assets().expect("assets");
        let Kn5Node::Dummy { children, .. } = &mut scene.root else {
            panic!("root")
        };
        children.push(Kn5Node::Mesh(mesh("1GRASS_tile_0_0", 2.0)));
        children.push(Kn5Node::Mesh(mesh("1GRASS_tile_1_0", 0.2)));
        let moved = split_steep_faces(&mut scene, &[]).expect("split");
        assert_eq!(moved, 8);
        let Kn5Node::Dummy { children, .. } = &scene.root else {
            panic!("root")
        };
        let meshes: Vec<(&str, usize)> = children
            .iter()
            .filter_map(|c| match c {
                Kn5Node::Mesh(m) => Some((m.name.as_str(), m.indices.len() / 3)),
                Kn5Node::Dummy { .. } => None,
            })
            .collect();
        assert_eq!(
            meshes,
            vec![("1GRASS_tile_1_0", 8), ("1GRASS_bank_rock_0_0", 8)]
        );
        assert!(scene
            .materials
            .iter()
            .any(|m| m.name.starts_with("mat_bank_rock_")));
    }

    #[test]
    fn the_rock_of_a_cutting_is_lit_like_the_banks_it_dies_into() {
        // Lit brighter than the bank around it, the sun of the game turns a face into white plates.
        let bank = bank_material("bank".into(), "c.png".into(), "d.png", "n.png".into());
        let rock = crate::kn5::generate_default_materials()
            .into_iter()
            .find(|m| m.name == "mat_rock")
            .expect("mat_rock");
        let light = |m: &Kn5Material, key: &str| {
            m.properties.iter().find(|p| p.name == key).map(|p| p.value_a)
        };
        for key in ["ksAmbient", "ksDiffuse", "ksSpecular"] {
            assert_eq!(light(&rock, key), light(&bank, key), "{key}");
        }
    }

    #[test]
    fn a_bank_takes_the_family_of_colour_of_the_ground_around_it() {
        // Green ground gives a green-leaning face, red-brown ground a warm one.
        let green = bank_colour(0, bank_bin([80.0, 104.0, 56.0]));
        let brown = bank_colour(0, bank_bin([138.0, 110.0, 84.0]));
        assert!(green[1] > green[0], "{green:?}");
        assert!(brown[0] > brown[1], "{brown:?}");
        assert!((luma(brown) - 110.0).abs() < 22.0, "{brown:?}");
        // Grey ground does not give grey rock: every face stays in the earth family.
        let rock = bank_colour(1, bank_bin([150.0, 150.0, 150.0]));
        assert!(rock[0] > rock[2] * 1.12, "{rock:?}");
    }

    #[test]
    fn a_lone_small_bank_triangle_stays_ground() {
        // One steep strip of 1 m2 triangles is under the smallest patch; eight of them are not.
        let mut small = mesh("1GRASS_tile_0_0", 2.0);
        small.indices.truncate(12);
        assert!(steep_kinds(&small).iter().all(Option::is_none));
        assert!(steep_kinds(&mesh("1GRASS_tile_0_0", 2.0))
            .iter()
            .all(Option::is_some));
    }
}
