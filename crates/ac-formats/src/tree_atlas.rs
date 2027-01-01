// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Tree atlas painted from CC0 photographs of bark and leaves.
//!
//! The shapes, the alpha and the volume shading of every cell are the ones the procedural
//! painter already tuned (five recognisable species silhouettes, nine foliage bough cards and
//! the two seamless bark tiles). What changes here is where the colour comes from: the bark
//! tiles are the photograph itself and the foliage is filled with real leaves stamped from the
//! cut-outs of three CC0 leaf photographs, so a crown reads as leaves with veins and gaps
//! instead of noise.
//!
//! The photographs never live in this repository: the caller hands in the bytes it read from
//! the user cache. A missing cache entry keeps the procedural atlas.

use crate::kn5::{
    encode_rgba_png, Kn5Scene, TREE_ATLAS_CELLS, TREE_ATLAS_COLUMNS, TREE_ATLAS_HEIGHT,
    TREE_ATLAS_SPECIES_CELLS, TREE_ATLAS_SIZE, TREE_CELL_BARK_PALE,
};
use crate::photo_textures::{decode_image, DecodedImage};
use crate::textures::paint_tree_cell;
use crate::Result;

/// `.kn5` texture the tree material binds.
pub const TREE_ATLAS_TEXTURE: &str = "tree_atlas.png";

/// Side of one atlas cell in pixels (512 in the 2048 px 4x4 grid).
const CELL_PX: u32 = TREE_ATLAS_SIZE / TREE_ATLAS_COLUMNS;

/// Rusty leaf-green the transparent pixels carry, so the mipmaps of DXT5 never fringe a crown
/// with black.
const TRANSPARENT_INK: [u8; 3] = [58, 70, 38];

/// Alpha at which the vegetation material cuts a texel away (`ksAlphaRef` of
/// [`crate::kn5::Kn5Material::tree`]).
const ALPHA_CUTOFF: u8 = 128;

/// Mean luminance the opaque leaf texels are brought down to.
///
/// The CC0 leaves came out of the atlas at ~91 and, under AC's noon sun, read as a very yellow
/// crown; brought down to 57 the broadleaves read black from the road beside the pines.
const LEAF_TARGET_LUMA: f32 = 74.0;

/// How much of the distance between a leaf colour and its own luminance is taken away
/// (`0.20` = 20 % less saturation).
const LEAF_DESATURATION: f32 = 0.20;

/// Dilation passes that copy leaf colour into the cut-away texels around a crown.
const BLEED_PASSES: usize = 4;

/// Lowest channel value the retuned leaves may keep, so a shaded leaf interior is still a leaf
/// and not a near-black texel the bleed would copy into the crown's fringe.
const LEAF_FLOOR: f32 = 26.0;

/// One CC0 leaf photograph: colour plus its cut-out mask.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TreeLeafPhoto {
    pub color: Vec<u8>,
    pub opacity: Vec<u8>,
}

/// The bark and leaf photographs the atlas is painted from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TreeAtlasPhotos {
    pub bark_dark: Vec<u8>,
    pub bark_pale: Vec<u8>,
    pub leaf_ovate: TreeLeafPhoto,
    pub leaf_compound: TreeLeafPhoto,
    pub leaf_serrated: TreeLeafPhoto,
}

/// Which straw the leaves of a cell are stamped from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LeafKind {
    Ovate,
    Compound,
    Serrated,
}

/// How one atlas cell blends the photograph into the procedural cell.
#[derive(Debug, Clone, Copy)]
struct CellSpec {
    leaf: LeafKind,
    /// Per-channel multiplier that gives the species its own green.
    tint: [f32; 3],
    /// Range of the long side of one stamped leaf, in cell pixels.
    leaf_px: (f32, f32),
    /// Leaves stamped over the cell; more of them close the gaps of a dense oak.
    stamps: usize,
    pale_bark: bool,
    seed: u64,
}

/// Estación con la que se pintan las hojas del atlas.
///
/// El roble y el chopo son caducos: en otoño el atlas vira al cobre y al ocre, mientras que el
/// pino y la encina conservan su verde. No hay todavía un selector en la interfaz; la estación se
/// elige al componer el atlas.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TreeSeason {
    #[default]
    Summer,
    Autumn,
}

fn cell_spec(index: u32, season: TreeSeason) -> CellSpec {
    let mut spec = match index {
        // Species silhouettes (LOD1 billboards).
        0 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.74, 0.86, 0.70],
            leaf_px: (170.0, 240.0),
            stamps: 55,
            pale_bark: false,
            seed: 0x51a7_0001,
        },
        1 => CellSpec {
            leaf: LeafKind::Ovate,
            tint: [0.84, 0.94, 0.58],
            leaf_px: (150.0, 220.0),
            stamps: 55,
            pale_bark: false,
            seed: 0x51a7_0002,
        },
        2 => CellSpec {
            leaf: LeafKind::Ovate,
            tint: [0.68, 0.80, 0.62],
            leaf_px: (170.0, 250.0),
            stamps: 60,
            pale_bark: false,
            seed: 0x51a7_0003,
        },
        3 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.76, 0.86, 0.56],
            leaf_px: (180.0, 260.0),
            stamps: 55,
            pale_bark: false,
            seed: 0x51a7_0004,
        },
        4 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.82, 0.84, 0.62],
            leaf_px: (150.0, 220.0),
            stamps: 45,
            pale_bark: false,
            seed: 0x51a7_0005,
        },
        5 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.62, 0.78, 0.66],
            leaf_px: (140.0, 210.0),
            stamps: 58,
            pale_bark: false,
            seed: 0x51a7_0006,
        },
        6 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.78, 0.84, 0.82],
            leaf_px: (150.0, 220.0),
            stamps: 50,
            pale_bark: false,
            seed: 0x51a7_0007,
        },
        7 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.80, 0.94, 0.62],
            leaf_px: (170.0, 240.0),
            stamps: 58,
            pale_bark: true,
            seed: 0x51a7_0008,
        },
        8 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.94, 1.02, 0.88],
            leaf_px: (160.0, 230.0),
            stamps: 52,
            pale_bark: true,
            seed: 0x51a7_0009,
        },
        9 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.80, 0.80, 0.66],
            leaf_px: (140.0, 200.0),
            stamps: 48,
            pale_bark: false,
            seed: 0x51a7_000a,
        },
        // Foliage bough cards (LOD0): two tones for each of the eight tree species and one for
        // each of the two low scrubs.
        // Cells 10..=12 are the drooping whorl plates of the conifers: the same needle tones as
        // their old bough cards, stamped larger because one plate covers a whole bough.
        10 | 11 => CellSpec {
            leaf: LeafKind::Compound,
            tint: if index == 10 {
                [0.72, 0.86, 0.70]
            } else {
                [0.86, 0.98, 0.74]
            },
            leaf_px: (260.0, 340.0),
            stamps: 40,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        12 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.58, 0.76, 0.68],
            leaf_px: (240.0, 320.0),
            stamps: 44,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        13 => CellSpec {
            leaf: LeafKind::Compound,
            tint: [0.70, 0.88, 0.76],
            leaf_px: (190.0, 260.0),
            stamps: 46,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        14 | 15 => CellSpec {
            leaf: LeafKind::Ovate,
            tint: if index == 14 {
                [0.84, 0.94, 0.58]
            } else {
                [0.98, 1.02, 0.66]
            },
            leaf_px: (230.0, 310.0),
            stamps: 40,
            pale_bark: true,
            seed: 0x51a7_1000 + u64::from(index),
        },
        16 | 17 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: if index == 16 {
                [1.02, 1.08, 0.86]
            } else {
                [1.12, 1.14, 0.94]
            },
            leaf_px: (220.0, 300.0),
            stamps: 44,
            pale_bark: true,
            seed: 0x51a7_1000 + u64::from(index),
        },
        18 | 19 => CellSpec {
            leaf: LeafKind::Ovate,
            tint: if index == 18 {
                [0.68, 0.80, 0.62]
            } else {
                [0.80, 0.84, 0.70]
            },
            leaf_px: (220.0, 300.0),
            stamps: 42,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        20 | 21 => CellSpec {
            leaf: LeafKind::Compound,
            tint: if index == 20 {
                [0.76, 0.86, 0.56]
            } else {
                [0.90, 0.94, 0.66]
            },
            leaf_px: (240.0, 320.0),
            stamps: 42,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        22 | 23 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: if index == 22 {
                [0.80, 0.94, 0.60]
            } else {
                [0.94, 1.02, 0.70]
            },
            leaf_px: (230.0, 310.0),
            stamps: 46,
            pale_bark: true,
            seed: 0x51a7_1000 + u64::from(index),
        },
        24 | 25 => CellSpec {
            leaf: LeafKind::Compound,
            tint: if index == 24 {
                [0.86, 0.92, 0.92]
            } else {
                [0.98, 1.00, 1.00]
            },
            leaf_px: (180.0, 250.0),
            stamps: 36,
            pale_bark: false,
            seed: 0x51a7_1000 + u64::from(index),
        },
        26 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.82, 0.84, 0.62],
            leaf_px: (200.0, 280.0),
            stamps: 36,
            pale_bark: false,
            seed: 0x51a7_100d,
        },
        27 => CellSpec {
            leaf: LeafKind::Serrated,
            tint: [0.72, 0.76, 0.60],
            leaf_px: (150.0, 210.0),
            stamps: 40,
            pale_bark: false,
            seed: 0x51a7_100e,
        },
        // The two bark tiles are painted from the photograph alone.
        _ => CellSpec {
            leaf: LeafKind::Ovate,
            tint: [1.0, 1.0, 1.0],
            leaf_px: (1.0, 1.0),
            stamps: 0,
            pale_bark: index == TREE_CELL_BARK_PALE,
            seed: 0x51a7_2000 + u64::from(index),
        },
    };
    if season == TreeSeason::Autumn {
        spec.tint = match index {
            // Silueta y cartones del chopo y del sauce: amarillo ocre.
            1 | 14 | 15 | 16 | 17 => [1.25, 0.82, 0.30],
            // Silueta y cartones del roble, del olmo y del quejigo: cobre.
            3 | 7 | 20 | 21 | 22 | 23 => [1.15, 0.72, 0.34],
            _ => spec.tint,
        };
    }
    spec
}

/// A decoded photograph of the atlas: colour and, for a leaf, its cut-out.
#[derive(Debug, Clone)]
struct Photo {
    width: u32,
    height: u32,
    rgb: Vec<u8>,
    alpha: Option<Vec<u8>>,
}

impl Photo {
    fn decode(bytes: &[u8], max_edge: u32) -> Result<Self> {
        let image = decode_image(bytes)?;
        Self::from_decoded(image, None, max_edge)
    }

    fn decode_leaf(color: &[u8], opacity: &[u8], max_edge: u32) -> Result<Self> {
        let image = decode_image(color)?;
        let mask = decode_image(opacity)?;
        let alpha = mask.rgb.as_chunks::<3>().0.iter().map(|px| px[0]).collect();
        Self::from_decoded(image, Some(alpha), max_edge)
    }

    fn from_decoded(image: DecodedImage, alpha: Option<Vec<u8>>, max_edge: u32) -> Result<Self> {
        let (width, height) = (image.width.max(1), image.height.max(1));
        let scale = f64::from(max_edge) / f64::from(width.max(height)).max(1.0);
        let (dst_w, dst_h) = if scale < 1.0 {
            (
                ((f64::from(width) * scale).round() as u32).max(1),
                ((f64::from(height) * scale).round() as u32).max(1),
            )
        } else {
            (width, height)
        };
        let rgb = if (dst_w, dst_h) == (width, height) {
            image.rgb
        } else {
            box_resample(&image.rgb, width, height, dst_w, dst_h, 3)
        };
        let alpha = match alpha {
            Some(mask) if (dst_w, dst_h) != (width, height) => {
                Some(box_resample(&mask, width, height, dst_w, dst_h, 1))
            }
            other => other,
        };
        Ok(Self {
            width: dst_w,
            height: dst_h,
            rgb,
            alpha,
        })
    }

    /// Bilinear colour sample at `(u, v) ∈ [0, 1]²`.
    fn sample(&self, u: f32, v: f32) -> [f32; 3] {
        let x = (u.clamp(0.0, 1.0) * (self.width - 1) as f32).clamp(0.0, (self.width - 1) as f32);
        let y = (v.clamp(0.0, 1.0) * (self.height - 1) as f32).clamp(0.0, (self.height - 1) as f32);
        let (x0, y0) = (x as u32, y as u32);
        let (x1, y1) = ((x0 + 1).min(self.width - 1), (y0 + 1).min(self.height - 1));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let at = |px: u32, py: u32| -> [f32; 3] {
            let base = ((py * self.width + px) * 3) as usize;
            [
                f32::from(self.rgb[base]),
                f32::from(self.rgb[base + 1]),
                f32::from(self.rgb[base + 2]),
            ]
        };
        let c00 = at(x0, y0);
        let c10 = at(x1, y0);
        let c01 = at(x0, y1);
        let c11 = at(x1, y1);
        let mut out = [0.0_f32; 3];
        for channel in 0..3 {
            let top = c00[channel] * (1.0 - fx) + c10[channel] * fx;
            let bottom = c01[channel] * (1.0 - fx) + c11[channel] * fx;
            out[channel] = top * (1.0 - fy) + bottom * fy;
        }
        out
    }

    /// Half-resolution copy with a box filter, for the next level of the leaf pyramid.
    fn halved(&self) -> Option<Self> {
        if self.width < 8 || self.height < 8 {
            return None;
        }
        let width = (self.width / 2).max(1);
        let height = (self.height / 2).max(1);
        let rgb = box_resample(&self.rgb, self.width, self.height, width, height, 3);
        let alpha = self.alpha.as_ref().map(|alpha| {
            box_resample(alpha, self.width, self.height, width, height, 1)
        });
        Some(Self {
            width,
            height,
            rgb,
            alpha,
        })
    }

    /// Bilinear mask sample, `0` for a photograph without a cut-out.
    fn sample_mask(&self, u: f32, v: f32) -> f32 {
        let Some(alpha) = &self.alpha else {
            return 1.0;
        };
        let x = (u.clamp(0.0, 1.0) * (self.width - 1) as f32).clamp(0.0, (self.width - 1) as f32);
        let y = (v.clamp(0.0, 1.0) * (self.height - 1) as f32).clamp(0.0, (self.height - 1) as f32);
        let (x0, y0) = (x as u32, y as u32);
        let (x1, y1) = ((x0 + 1).min(self.width - 1), (y0 + 1).min(self.height - 1));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let at = |px: u32, py: u32| {
            f32::from(alpha[((py * self.width + px) as usize).min(alpha.len() - 1)])
        };
        let top = at(x0, y0) * (1.0 - fx) + at(x1, y0) * fx;
        let bottom = at(x0, y1) * (1.0 - fx) + at(x1, y1) * fx;
        (top * (1.0 - fy) + bottom * fy) / 255.0
    }
}

/// A leaf photograph with its mip pyramid: a leaf stamped 150 px wide samples the full image,
/// one stamped 25 px wide samples a small level, so neither turns into blocky pixels.
#[derive(Debug, Clone)]
struct Leaf {
    levels: Vec<Photo>,
}

impl Leaf {
    fn decode(color: &[u8], opacity: &[u8], max_edge: u32) -> Result<Self> {
        let mut levels = vec![Photo::decode_leaf(color, opacity, max_edge)?];
        while let Some(smaller) = levels.last().and_then(Photo::halved) {
            levels.push(smaller);
        }
        Ok(Self { levels })
    }

    /// The level whose long side best matches a stamp of `target_px` pixels.
    fn level_for(&self, target_px: f32) -> &Photo {
        let target = target_px.max(1.0);
        let mut best = &self.levels[0];
        let mut best_error = f32::INFINITY;
        for level in &self.levels {
            let error = (level.width.max(level.height) as f32 - target).abs();
            if error < best_error {
                best = level;
                best_error = error;
            }
        }
        best
    }
}

/// Builds one leaf-cluster sprite: a couple dozen real leaves stamped over one another on a
/// transparent background. Cards are painted with these, so the leaf you see in the cell is a
/// leaf and not a whole photograph shrunk to a blob.
fn leaf_cluster(leaf: &Leaf, seed: u64) -> Photo {
    const SIDE: u32 = 256;
    let mut layer = LeafLayer::new(SIDE);
    let mut rng = Rng::new(seed);
    let stamps = 34;
    for stamp in 0..stamps {
        let radius = SIDE as f32 * (0.10 + 0.07 * (rng.next() % 1000) as f32 / 1000.0);
        let angle = (rng.next() % 1000) as f32 / 1000.0 * std::f32::consts::TAU;
        // Spread the leaves over a disc with the middle a little denser than the rim.
        let theta = (rng.next() % 1000) as f32 / 1000.0 * std::f32::consts::TAU;
        let reach = SIDE as f32 * 0.42 * (0.35 + 0.65 * (rng.next() % 1000) as f32 / 1000.0);
        let cx = SIDE as f32 * 0.5 + theta.cos() * reach;
        let cy = SIDE as f32 * 0.5 + theta.sin() * reach;
        let shade = 0.78 + 0.42 * (rng.next() % 1000) as f32 / 1000.0;
        // A few leaves of a second size break the regularity of the cluster.
        let radius = if stamp % 4 == 0 { radius * 1.35 } else { radius };
        let level = leaf.level_for(radius * 2.0);
        layer.stamp(level, cx, cy, radius, angle, shade);
    }
    let mut rgb = Vec::with_capacity((SIDE * SIDE * 3) as usize);
    let mut alpha = Vec::with_capacity((SIDE * SIDE) as usize);
    for index in 0..(SIDE * SIDE) as usize {
        let coverage = layer.coverage[index];
        let color = layer.color[index];
        rgb.push(color[0].clamp(0.0, 255.0) as u8);
        rgb.push(color[1].clamp(0.0, 255.0) as u8);
        rgb.push(color[2].clamp(0.0, 255.0) as u8);
        alpha.push((coverage.clamp(0.0, 1.0) * 255.0).round() as u8);
    }
    Photo {
        width: SIDE,
        height: SIDE,
        rgb,
        alpha: Some(alpha),
    }
}

/// Box-filter resample of a `channels`-channel image.
fn box_resample(
    src: &[u8],
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
    channels: usize,
) -> Vec<u8> {
    let mut out = vec![0_u8; (dst_w * dst_h) as usize * channels];
    for y in 0..dst_h {
        let y0 = (y * src_h / dst_h).min(src_h - 1);
        let y1 = (((y + 1) * src_h) / dst_h).max(y0 + 1).min(src_h);
        for x in 0..dst_w {
            let x0 = (x * src_w / dst_w).min(src_w - 1);
            let x1 = (((x + 1) * src_w) / dst_w).max(x0 + 1).min(src_w);
            let mut sum = vec![0_u32; channels];
            let mut count = 0_u32;
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let base = ((sy * src_w + sx) as usize) * channels;
                    for (channel, slot) in sum.iter_mut().enumerate() {
                        *slot += u32::from(src[base + channel]);
                    }
                    count += 1;
                }
            }
            let dest = ((y * dst_w + x) as usize) * channels;
            for (channel, value) in sum.iter().enumerate() {
                out[dest + channel] = (value / count.max(1)) as u8;
            }
        }
    }
    out
}

/// Accumulated stamping of leaves over one cell.
struct LeafLayer {
    size: u32,
    coverage: Vec<f32>,
    color: Vec<[f32; 3]>,
}

impl LeafLayer {
    fn new(size: u32) -> Self {
        Self {
            size,
            coverage: vec![0.0; (size * size) as usize],
            color: vec![[0.0; 3]; (size * size) as usize],
        }
    }

    fn coverage_at(&self, x: u32, y: u32) -> f32 {
        self.coverage[(y * self.size + x) as usize]
    }

    fn color_at(&self, x: u32, y: u32) -> [f32; 3] {
        self.color[(y * self.size + x) as usize]
    }

    /// Stamps one leaf cut-out centred at `(cx, cy)` with `radius` pixels per half width.
    #[allow(clippy::too_many_arguments)]
    fn stamp(&mut self, leaf: &Photo, cx: f32, cy: f32, radius: f32, angle: f32, shade: f32) {
        let aspect = leaf.height as f32 / leaf.width as f32;
        let half_w = radius / 2.0;
        let half_h = half_w * aspect;
        let reach = half_w.max(half_h) * 1.05;
        let (sin, cos) = angle.sin_cos();
        let x0 = (cx - reach).floor().max(0.0) as u32;
        let x1 = (cx + reach).ceil().min(self.size as f32) as u32;
        let y0 = (cy - reach).floor().max(0.0) as u32;
        let y1 = (cy + reach).ceil().min(self.size as f32) as u32;
        for y in y0..y1 {
            for x in x0..x1 {
                let dx = x as f32 + 0.5 - cx;
                let dy = y as f32 + 0.5 - cy;
                let su = (dx * cos + dy * sin) / half_w.max(1e-3);
                let sv = (-dx * sin + dy * cos) / half_h.max(1e-3);
                if su.abs() > 1.0 || sv.abs() > 1.0 {
                    continue;
                }
                let coverage = leaf.sample_mask(0.5 + su * 0.5, 0.5 + sv * 0.5) * shade;
                let index = (y * self.size + x) as usize;
                if coverage <= self.coverage[index] {
                    continue;
                }
                let rgb = leaf.sample(0.5 + su * 0.5, 0.5 + sv * 0.5);
                self.coverage[index] = coverage;
                self.color[index] = rgb;
            }
        }
    }
}

/// Paints `spec` leaves over the cell, inside the outline the procedural painter already drew.
fn paint_leaves(clusters: &[Photo], base: &[u8], spec: &CellSpec, size: u32) -> LeafLayer {
    let mut layer = LeafLayer::new(size);
    let mut rng = Rng::new(spec.seed);
    let mut painted: Vec<u32> = Vec::new();
    for index in 0..(size * size) as usize {
        if base[index * 4 + 3] > 40 {
            painted.push(index as u32);
        }
    }
    if painted.is_empty() {
        return layer;
    }
    // A good share of the leaves closes the trunk column first: the central strip is where the
    // silhouette test looks for an unbroken run of wood from the foot into the crown, and a
    // hole punched there would cut the tree in two.
    let band: Vec<u32> = painted
        .iter()
        .copied()
        .filter(|index| {
            let x = (index % size) as f32 + 0.5;
            (x - size as f32 * 0.5).abs() < size as f32 * 0.10
        })
        .collect();
    for stamp in 0..spec.stamps {
        let pool = if !band.is_empty() && stamp % 5 < 2 {
            &band
        } else {
            &painted
        };
        let pick = pool[(rng.next() % pool.len() as u64) as usize];
        let cx = (pick % size) as f32 + 0.5;
        let cy = (pick / size) as f32 + 0.5;
        let radius = spec.leaf_px.0
            + (spec.leaf_px.1 - spec.leaf_px.0) * (rng.next() % 1000) as f32 / 1000.0;
        let angle = (rng.next() % 1000) as f32 / 1000.0 * std::f32::consts::TAU;
        // Leaves near the sunlit top of the cell are a shade brighter than the ones under the
        // crown, which is what gives the silhouette its volume at a distance.
        let vertical = 1.12 - 0.34 * (cy / size as f32);
        let shade = vertical * (0.90 + 0.20 * (rng.next() % 1000) as f32 / 1000.0);
        let cluster = &clusters[(rng.next() % clusters.len() as u64) as usize];
        layer.stamp(cluster, cx, cy, radius, angle, shade);
    }
    layer
}

/// A deterministic xorshift for the leaf scatter: two runs of the same generation paint the
/// same atlas.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
}

/// Paints one cell of the atlas from the procedural cell and the photographs.
fn paint_cell(
    index: u32,
    barks: (&Photo, &Photo),
    leaves: &LeafKindPhotos,
    spec: &CellSpec,
) -> Vec<u8> {
    let base = paint_tree_cell(index, CELL_PX);
    // The pines are painted whole, needles and bark: no leaf photograph goes over them.
    if crate::conifer::is_conifer_cell(index) {
        return base;
    }
    let mut cell = vec![0_u8; (CELL_PX * CELL_PX * 4) as usize];

    if crate::kn5::tree_atlas_is_bark_cell(index) {
        // Bark tile: the photograph itself, tiled so the trunk shows plates instead of smears.
        let bark = if spec.pale_bark { barks.1 } else { barks.0 };
        for y in 0..CELL_PX {
            for x in 0..CELL_PX {
                let u = (x as f32 / CELL_PX as f32 * 3.0).fract();
                let v = (y as f32 / CELL_PX as f32 * 3.0).fract();
                let rgb = bark.sample(u, v);
                let band = 0.88 + 0.24 * ((x as f32 * 0.013).sin() * 0.5 + 0.5);
                let shade = band * (1.06 - 0.20 * (x as f32 / CELL_PX as f32));
                let px = [
                    (rgb[0] * shade).clamp(12.0, 235.0) as u8,
                    (rgb[1] * shade).clamp(12.0, 225.0) as u8,
                    (rgb[2] * shade).clamp(10.0, 205.0) as u8,
                    255,
                ];
                put(&mut cell, x, y, px);
            }
        }
        return cell;
    }

    let leaf_photo = leaves.get(spec.leaf);
    let layer = paint_leaves(leaf_photo, &base, spec, CELL_PX);
    let mean_lum = mean_painted_luminance(&base);
    let mean_wood_lum = mean_wood_luminance(&base, CELL_PX);
    let shading = ShadingField::build(&base, CELL_PX);
    let bark_dark = barks.0;

    for y in 0..CELL_PX {
        for x in 0..CELL_PX {
            let at = ((y * CELL_PX + x) * 4) as usize;
            let alpha = base[at + 3];
            if alpha == 0 {
                put(&mut cell, x, y, [TRANSPARENT_INK[0], TRANSPARENT_INK[1], TRANSPARENT_INK[2], 0]);
                continue;
            }
            let [r, g, b] = [
                f32::from(base[at]),
                f32::from(base[at + 1]),
                f32::from(base[at + 2]),
            ];
            let u = x as f32 / CELL_PX as f32;
            let v = y as f32 / CELL_PX as f32;
            let lum = 0.299 * r + 0.587 * g + 0.114 * b;
            let wood = r > g + 4.0 && r > b + 6.0;
            let rgb = if wood {
                // Bark of the trunk and of the branches that cross the crown, shaded by the
                // flank they are on so the trunk stays round instead of a flat board.
                let shade = (lum / mean_wood_lum.max(1.0)).clamp(0.45, 1.75);
                let bark = bark_dark.sample((u * 6.0).fract(), (v * 6.0).fract());
                [
                    bark[0] * shade * 1.04,
                    bark[1] * shade * 0.98,
                    bark[2] * shade * 0.90,
                ]
            } else {
                // Volume: the leaves take the shading of the procedural cell around them. The
                // field is smoothed over the cell because the bark of the trunk, much darker
                // than the leaves, would otherwise blacken the foliage growing over it.
                let shade = (shading.at(x, y, CELL_PX) / mean_lum.max(1.0)).clamp(0.55, 1.70);
                let coverage = layer.coverage_at(x, y);
                if coverage > 0.02 {
                    let photo = layer.color_at(x, y);
                    [
                        photo[0] * spec.tint[0] * shade,
                        photo[1] * spec.tint[1] * shade,
                        photo[2] * spec.tint[2] * shade,
                    ]
                } else {
                    // Between the stamped leaves the cell keeps its own shaded tone: the cut-out
                    // of a leaf photograph is black outside the leaf, and painting it here put
                    // black stripes across the crown.
                    [r * 0.92, g * 0.94, b * 0.82]
                }
            };
            // Real leaves leave real gaps: outside the trunk strip, a spot the stamped leaves
            // never reached lets the sky through instead of a painted leaf colour.
            let centre_band = index < TREE_ATLAS_SPECIES_CELLS && (u - 0.5).abs() < 0.055;
            let punched = if wood || centre_band {
                alpha
            } else {
                let coverage = layer.coverage_at(x, y);
                let factor = smoothstep((coverage - 0.12) / 0.30);
                (f32::from(alpha) * factor).round() as u8
            };
            // A hole that the leaves opened carries the same leaf-green ink as the sky around
            // the crown: a black texel would fringe it once DXT5 averages the mipmaps.
            let rgb = if punched == 0 {
                [TRANSPARENT_INK[0], TRANSPARENT_INK[1], TRANSPARENT_INK[2]]
            } else {
                [
                    rgb[0].clamp(6.0, 240.0) as u8,
                    rgb[1].clamp(8.0, 242.0) as u8,
                    rgb[2].clamp(6.0, 232.0) as u8,
                ]
            };
            put(&mut cell, x, y, [rgb[0], rgb[1], rgb[2], punched]);
        }
    }
    cell
}

fn smoothstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Writes one texel of a [`CELL_PX`]-wide cell buffer.
fn put(cell: &mut [u8], x: u32, y: u32, px: [u8; 4]) {
    let at = ((y * CELL_PX + x) * 4) as usize;
    cell[at..at + 4].copy_from_slice(&px);
}

/// Smooth luminance of the painted foliage of one cell, coarse enough that the dark bark of the
/// trunk does not drag the leaves down.
struct ShadingField {
    side: usize,
    values: Vec<f32>,
}

impl ShadingField {
    const SIDE: usize = 24;

    fn build(base: &[u8], size: u32) -> Self {
        let side = Self::SIDE;
        let mut sum = vec![0.0_f32; side * side];
        let mut count = vec![0.0_f32; side * side];
        for y in 0..size {
            for x in 0..size {
                let at = ((y * size + x) * 4) as usize;
                if base[at + 3] < 32 {
                    continue;
                }
                let (r, g, b) = (
                    f32::from(base[at]),
                    f32::from(base[at + 1]),
                    f32::from(base[at + 2]),
                );
                if r > g + 4.0 && r > b + 6.0 {
                    continue;
                }
                let cell = (y as usize * side / size as usize) * side
                    + (x as usize * side / size as usize);
                sum[cell] += 0.299 * r + 0.587 * g + 0.114 * b;
                count[cell] += 1.0;
            }
        }
        let mut values = vec![0.0_f32; side * side];
        for index in 0..values.len() {
            if count[index] > 0.0 {
                values[index] = sum[index] / count[index];
            }
        }
        // Fill the cells with no foliage from their neighbours so a crown edge does not fall
        // to zero.
        for _ in 0..2 {
            let previous = values.clone();
            for row in 0..side {
                for column in 0..side {
                    if count[row * side + column] > 0.0 {
                        continue;
                    }
                    let mut total = 0.0;
                    let mut neighbours = 0.0;
                    for dr in -1_i32..=1 {
                        for dc in -1_i32..=1 {
                            let r = row as i32 + dr;
                            let c = column as i32 + dc;
                            if r < 0 || c < 0 || r >= side as i32 || c >= side as i32 {
                                continue;
                            }
                            let value = previous[r as usize * side + c as usize];
                            if value > 0.0 {
                                total += value;
                                neighbours += 1.0;
                            }
                        }
                    }
                    if neighbours > 0.0 {
                        values[row * side + column] = total / neighbours;
                    }
                }
            }
        }
        Self { side, values }
    }

    fn at(&self, x: u32, y: u32, size: u32) -> f32 {
        let column = (x as usize * self.side / size as usize).min(self.side - 1);
        let row = (y as usize * self.side / size as usize).min(self.side - 1);
        let value = self.values[row * self.side + column];
        if value > 0.0 {
            value
        } else {
            96.0
        }
    }
}

fn mean_wood_luminance(base: &[u8], size: u32) -> f32 {
    let mut sum = 0.0_f32;
    let mut count = 0.0_f32;
    for y in 0..size {
        for x in 0..size {
            let at = ((y * size + x) * 4) as usize;
            if base[at + 3] < 32 {
                continue;
            }
            let (r, g, b) = (
                f32::from(base[at]),
                f32::from(base[at + 1]),
                f32::from(base[at + 2]),
            );
            if r > g + 4.0 && r > b + 6.0 {
                sum += 0.299 * r + 0.587 * g + 0.114 * b;
                count += 1.0;
            }
        }
    }
    if count > 0.0 {
        sum / count
    } else {
        72.0
    }
}

fn mean_painted_luminance(base: &[u8]) -> f32 {
    let mut sum = 0.0_f32;
    let mut count = 0.0_f32;
    for px in base.as_chunks::<4>().0 {
        if px[3] < 32 {
            continue;
        }
        sum += 0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]);
        count += 1.0;
    }
    if count > 0.0 {
        sum / count
    } else {
        96.0
    }
}

/// Three clusters of real leaves per leaf photograph, so a card does not repeat the same
/// arrangement over and over.
struct LeafKindPhotos {
    ovate: Vec<Photo>,
    compound: Vec<Photo>,
    serrated: Vec<Photo>,
}

impl LeafKindPhotos {
    fn get(&self, kind: LeafKind) -> &[Photo] {
        match kind {
            LeafKind::Ovate => &self.ovate,
            LeafKind::Compound => &self.compound,
            LeafKind::Serrated => &self.serrated,
        }
    }
}

/// Composes the whole 4x4 tree atlas as an RGBA PNG from the CC0 photographs, in summer.
pub fn tree_atlas_png(photos: &TreeAtlasPhotos) -> Result<Vec<u8>> {
    tree_atlas_png_for_season(photos, TreeSeason::Summer)
}

/// Composes the atlas for a given season: [`TreeSeason::Autumn`] vira al cobre el chopo y el roble.
pub fn tree_atlas_png_for_season(photos: &TreeAtlasPhotos, season: TreeSeason) -> Result<Vec<u8>> {
    let bark_dark = Photo::decode(&photos.bark_dark, 512)?;
    let bark_pale = Photo::decode(&photos.bark_pale, 512)?;
    let clusters = |color: &[u8], opacity: &[u8], seed: u64| -> Result<Vec<Photo>> {
        let leaf = Leaf::decode(color, opacity, 512)?;
        Ok((0..3).map(|variant| leaf_cluster(&leaf, seed + variant)).collect())
    };
    let leaves = LeafKindPhotos {
        ovate: clusters(&photos.leaf_ovate.color, &photos.leaf_ovate.opacity, 0x9e51_a001)?,
        compound: clusters(
            &photos.leaf_compound.color,
            &photos.leaf_compound.opacity,
            0x9e51_a002,
        )?,
        serrated: clusters(
            &photos.leaf_serrated.color,
            &photos.leaf_serrated.opacity,
            0x9e51_a003,
        )?,
    };

    let mut atlas = vec![0_u8; (TREE_ATLAS_SIZE * TREE_ATLAS_HEIGHT * 4) as usize];
    // Every cell is painted on its own buffer and copied in afterwards: the cells do not overlap,
    // so this is the same atlas, painted on all the threads the build has.
    {
        use rayon::prelude::*;
        let painted: Vec<(u32, Vec<u8>)> = (0..TREE_ATLAS_CELLS)
            .into_par_iter()
            .map(|index| {
                let spec = cell_spec(index, TreeSeason::Summer);
                (
                    index,
                    paint_cell(index, (&bark_dark, &bark_pale), &leaves, &spec),
                )
            })
            .collect();
        for (index, cell) in painted {
            let column = (index % TREE_ATLAS_COLUMNS) as usize;
            let row = (index / TREE_ATLAS_COLUMNS) as usize;
            let bytes = (CELL_PX * 4) as usize;
            let stride = TREE_ATLAS_SIZE as usize;
            for y in 0..CELL_PX as usize {
                let start = y * bytes;
                let target = ((row * CELL_PX as usize + y) * stride + column * CELL_PX as usize) * 4;
                atlas[target..target + bytes].copy_from_slice(&cell[start..start + bytes]);
            }
        }
    }
    retune_leaves(&mut atlas);
    if season != TreeSeason::Summer {
        // The season turns the deciduous species *after* the luminance fit, so both seasons share
        // one gain and a pine keeps its tone when the poplar turns copper.
        recolor_season(&mut atlas, season);
    }
    bleed_alpha(&mut atlas);
    encode_rgba_png(TREE_ATLAS_SIZE, TREE_ATLAS_HEIGHT, &atlas)
}

/// Rescales the foliage of every cell by the ratio between its seasonal tint and its summer one.
fn recolor_season(atlas: &mut [u8], season: TreeSeason) {
    let width = TREE_ATLAS_SIZE as usize;
    for (index, px) in atlas.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        let cell = (index / width / CELL_PX as usize) * TREE_ATLAS_COLUMNS as usize
            + (index % width) / CELL_PX as usize;
        if px[3] < ALPHA_CUTOFF || is_wood(&px[..3]) || is_bark_cell(index) {
            continue;
        }
        let summer = cell_spec(cell as u32, TreeSeason::Summer).tint;
        let seasonal = cell_spec(cell as u32, season).tint;
        let channels = &mut px[..3];
        for (value, colours) in channels.iter_mut().zip(summer.iter().zip(seasonal.iter())) {
            let ratio = colours.1 / colours.0.max(1e-3);
            *value = (f32::from(*value) * ratio)
                .round()
                .clamp(LEAF_FLOOR, 250.0) as u8;
        }
    }
}

/// Brings the leaf texels down to [`LEAF_TARGET_LUMA`] with [`LEAF_DESATURATION`] less colour.
///
/// Only foliage is touched: the bark cells and the wood inside a crown keep the photograph's own
/// tone, which is what tells a trunk from a canopy from a distance. A floor keeps the shaded leaf
/// interiors out of near-black, where the bleed would copy them into the crown's fringe.
fn retune_leaves(atlas: &mut [u8]) {
    let width = TREE_ATLAS_SIZE as usize;
    let foliage = |index: usize, px: &[u8]| {
        let cell = (index / width / CELL_PX as usize) * TREE_ATLAS_COLUMNS as usize
            + (index % width) / CELL_PX as usize;
        px[3] >= ALPHA_CUTOFF
            && !is_wood(px)
            && crate::kn5::tree_atlas_is_foliage_cell(cell as u32)
            // The needle colours of the pines are already the ones wanted on screen.
            && !crate::conifer::is_conifer_cell(cell as u32)
    };

    let (mut sum, mut count) = (0.0_f64, 0.0_f64);
    for (index, px) in atlas.as_chunks::<4>().0.iter().enumerate() {
        if !foliage(index, px) {
            continue;
        }
        sum += f64::from(luminance(px));
        count += 1.0;
    }
    if count == 0.0 {
        return;
    }
    let gain = (f64::from(LEAF_TARGET_LUMA) / (sum / count).max(1.0)) as f32;

    for (index, px) in atlas.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        if !foliage(index, px) {
            continue;
        }
        let lum = luminance(px);
        let channels = &mut px[..3];
        for value in channels.iter_mut() {
            let desaturated = f32::from(*value) + (lum - f32::from(*value)) * LEAF_DESATURATION;
            *value = (desaturated * gain).round().clamp(LEAF_FLOOR, 250.0) as u8;
        }
    }
}

/// Whether the atlas cell a linear texel index falls in is one of the opaque bark tiles.
fn is_bark_cell(index: usize) -> bool {
    let width = TREE_ATLAS_SIZE as usize;
    let (x, y) = (index % width, index / width);
    let cell = (y / CELL_PX as usize) * TREE_ATLAS_COLUMNS as usize + (x / CELL_PX as usize);
    crate::kn5::tree_atlas_is_bark_cell(cell as u32)
}

/// Copies the colour of the nearest opaque texel into every cut-away texel around it.
///
/// AC mipmaps and the DXT5 block fit blend the RGB of texels below `ksAlphaRef` in, so a crown
/// whose discarded texels carry their own ink turned bluish at distance. A few dilation passes
/// paint those texels with the leaf next to them and the fringe disappears.
///
/// Only a cut-away texel that touches an opaque one is ever written: a pass copies the colour of
/// an opaque neighbour, and no pass changes an alpha, so the set of texels a pass can write is the
/// same for every pass and is collected once. Scanning the whole 4096 x 2048 atlas per pass, and
/// copying 134 MB of it to read the neighbours from, was most of the cost of the atlas with almost
/// nothing to show for it.
fn bleed_alpha(atlas: &mut [u8]) {
    let (width, height) = (TREE_ATLAS_SIZE as usize, TREE_ATLAS_HEIGHT as usize);
    let opaque_at = |atlas: &[u8], x: usize, y: usize| atlas[(y * width + x) * 4 + 3] >= ALPHA_CUTOFF;
    let mut fringe: Vec<usize> = Vec::new();
    for y in 0..height {
        for x in 0..width {
            let at = (y * width + x) * 4;
            if atlas[at + 3] >= ALPHA_CUTOFF {
                continue;
            }
            let touches = (x > 0 && opaque_at(atlas, x - 1, y))
                || (x + 1 < width && opaque_at(atlas, x + 1, y))
                || (y > 0 && opaque_at(atlas, x, y - 1))
                || (y + 1 < height && opaque_at(atlas, x, y + 1));
            if touches {
                fringe.push(at);
            }
        }
    }
    for _ in 0..BLEED_PASSES {
        let mut changed = false;
        for &at in &fringe {
            let (x, y) = ((at / 4) % width, (at / 4) / width);
            let mut sum = [0_u32; 3];
            let mut opaque = 0_u32;
            for (dx, dy) in [(-1_i32, 0_i32), (1, 0), (0, -1), (0, 1)] {
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= width as i32 || ny >= height as i32 {
                    continue;
                }
                let neighbour = (ny as usize * width + nx as usize) * 4;
                if atlas[neighbour + 3] < ALPHA_CUTOFF {
                    continue;
                }
                // A near-black texel is a shaded leaf interior, not a colour worth copying
                // into the fringe.
                if luminance(&atlas[neighbour..neighbour + 3]) < LEAF_FLOOR {
                    continue;
                }
                for channel in 0..3 {
                    sum[channel] += u32::from(atlas[neighbour + channel]);
                }
                opaque += 1;
            }
            if opaque == 0 {
                continue;
            }
            for (channel, value) in sum.iter().enumerate() {
                atlas[at + channel] = (value / opaque) as u8;
            }
            changed = true;
        }
        if !changed {
            break;
        }
    }
}

/// Rec. 601 luminance of a colour texel.
fn luminance(px: &[u8]) -> f32 {
    0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2])
}

/// Warm colours that read as wood rather than as leaves.
fn is_wood(px: &[u8]) -> bool {
    let (r, g, b) = (
        f32::from(px[0]),
        f32::from(px[1]),
        f32::from(px[2]),
    );
    r > g + 4.0 && r > b + 6.0
}

/// Replaces the tree atlas of `scene` with the photographic one.
///
/// Returns `false` when the scene draws no trees, so a chunk of bare road does not pay for the
/// atlas decode.
pub fn apply_tree_atlas(scene: &mut Kn5Scene, png: &[u8]) -> bool {
    let bound = scene.materials.iter().any(|material| {
        material
            .texture_mappings
            .iter()
            .any(|mapping| mapping.texture_name == TREE_ATLAS_TEXTURE)
    });
    if !bound {
        return false;
    }
    match scene
        .textures
        .iter_mut()
        .find(|texture| texture.name == TREE_ATLAS_TEXTURE)
    {
        Some(texture) => {
            texture.active = true;
            texture.data = png.to_vec();
            true
        }
        None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::square::Squared;
    use crate::kn5::{
        default_material_index, TREE_CELL_BARK_DARK, TREE_CELL_BARK_PALE, TREE_CELL_OAK_FOLIAGE_A,
        TREE_CELL_PINE_SILHOUETTE_B, TREE_CELL_POPLAR_FOLIAGE_A, TREE_CELL_ROBLE_FOLIAGE_A,
    };

    fn encode(width: u32, height: u32, rgba: &[u8], color: png::ColorType) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, width, height);
            encoder.set_color(color);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            writer.write_image_data(rgba).expect("png data");
        }
        out
    }

    /// Brown bark with plates: red over green over blue, so the atlas classifies it as wood.
    fn bark(rgb: [u8; 3], seed: u32) -> Vec<u8> {
        let size = 256;
        let mut data = Vec::with_capacity((size * size * 3) as usize);
        for y in 0..size {
            for x in 0..size {
                let plate = ((x * 7 + y * 3 + seed) % 23) as i32 - 11;
                let grain = ((x * 13 + y * 29) % 17) as i32 - 8;
                data.push((i32::from(rgb[0]) + plate + grain).clamp(0, 255) as u8);
                data.push((i32::from(rgb[1]) + plate / 2 + grain).clamp(0, 255) as u8);
                data.push((i32::from(rgb[2]) + grain).clamp(0, 255) as u8);
            }
        }
        encode(size, size, &data, png::ColorType::Rgb)
    }

    /// A leaf photograph: a filled blob with veins, and its cut-out.
    fn leaf(kind: LeafKind, rgb: [u8; 3]) -> TreeLeafPhoto {
        let size = 256;
        let mut color = Vec::with_capacity((size * size * 3) as usize);
        let mut mask = Vec::with_capacity((size * size) as usize);
        for y in 0..size {
            for x in 0..size {
                let u = x as f32 / size as f32;
                let v = y as f32 / size as f32;
                let inside = match kind {
                    LeafKind::Ovate => {
                        let dx = (u - 0.5) / 0.22;
                        let dy = (v - 0.5) / 0.40;
                        dx * dx + dy * dy <= 1.0
                    }
                    LeafKind::Compound => {
                        let vein = (v * 26.0).sin().abs() > 0.28;
                        (u - 0.5).abs() < 0.30 && vein
                    }
                    LeafKind::Serrated => {
                        let radius = ((u - 0.5).squared() + (v - 0.5).squared()).sqrt();
                        radius < 0.30 && (u * 37.0).sin() > -0.4
                    }
                };
                let vein = ((u * 21.0).sin() * 10.0) as i32;
                color.push((i32::from(rgb[0]) + vein).clamp(0, 255) as u8);
                color.push((i32::from(rgb[1]) + vein).clamp(0, 255) as u8);
                color.push((i32::from(rgb[2]) + vein / 2).clamp(0, 255) as u8);
                mask.push(if inside { 255 } else { 0 });
            }
        }
        TreeLeafPhoto {
            color: encode(size, size, &color, png::ColorType::Rgb),
            opacity: encode(size, size, &mask, png::ColorType::Grayscale),
        }
    }

    fn photos(bark_dark: [u8; 3], leaf_rgb: [u8; 3]) -> TreeAtlasPhotos {
        TreeAtlasPhotos {
            bark_dark: bark(bark_dark, 1),
            bark_pale: bark([150, 142, 120], 2),
            leaf_ovate: leaf(LeafKind::Ovate, leaf_rgb),
            leaf_compound: leaf(LeafKind::Compound, leaf_rgb),
            leaf_serrated: leaf(LeafKind::Serrated, leaf_rgb),
        }
    }

    struct Atlas {
        size: u32,
        /// Filas del atlas: no es cuadrado, la rejilla de celdas es de 4 x 8.
        height: u32,
        rgba: Vec<u8>,
    }

    impl Atlas {
        fn decode(png_bytes: &[u8]) -> Self {
            let mut decoder = png::Decoder::new(std::io::Cursor::new(png_bytes));
            decoder.set_transformations(png::Transformations::ALPHA);
            let mut reader = decoder.read_info().expect("atlas png");
            let mut buffer = vec![0; reader.output_buffer_size()];
            let info = reader.next_frame(&mut buffer).expect("atlas frame");
            let mut rgba = buffer[..info.buffer_size()].to_vec();
            if info.color_type == png::ColorType::Rgb {
                // No alpha channel was written: every texel is opaque.
                let mut expanded = Vec::with_capacity(rgba.len() / 3 * 4);
                for px in rgba.as_chunks::<3>().0 {
                    expanded.extend_from_slice(&[px[0], px[1], px[2], 255]);
                }
                rgba = expanded;
            }
            Self {
                size: info.width,
                height: info.height,
                rgba,
            }
        }

        fn texel(&self, x: u32, y: u32) -> [u8; 4] {
            let at = ((y * self.size + x) * 4) as usize;
            [
                self.rgba[at],
                self.rgba[at + 1],
                self.rgba[at + 2],
                self.rgba[at + 3],
            ]
        }

        fn cell_origin(&self, index: u32) -> (u32, u32) {
            let cell = self.size / TREE_ATLAS_COLUMNS;
            ((index % TREE_ATLAS_COLUMNS) * cell, (index / TREE_ATLAS_COLUMNS) * cell)
        }

        fn cell_mean(&self, index: u32) -> [f32; 3] {
            let (ox, oy) = self.cell_origin(index);
            let cell = self.size / TREE_ATLAS_COLUMNS;
            let mut sum = [0.0_f32; 3];
            let mut count = 0.0_f32;
            for y in 0..cell {
                for x in 0..cell {
                    let px = self.texel(ox + x, oy + y);
                    if px[3] < 128 {
                        continue;
                    }
                    for channel in 0..3 {
                        sum[channel] += f32::from(px[channel]);
                    }
                    count += 1.0;
                }
            }
            [
                sum[0] / count.max(1.0),
                sum[1] / count.max(1.0),
                sum[2] / count.max(1.0),
            ]
        }
    }

    #[test]
    fn the_photographic_atlas_keeps_the_cells_the_alpha_and_the_species_silhouettes() {
        let atlas = Atlas::decode(&tree_atlas_png(&photos([96, 62, 40], [70, 140, 40])).unwrap());
        assert_eq!(atlas.size, TREE_ATLAS_SIZE, "the atlas must keep its 2048 px width");
        assert_eq!(
            atlas.height, TREE_ATLAS_HEIGHT,
            "the atlas is as tall as the 4 x 8 grid needs"
        );

        let mut transparent = 0;
        let mut opaque = 0;
        let mut partial = 0;
        for y in 0..atlas.height {
            for x in 0..atlas.size {
                let px = atlas.texel(x, y);
                match px[3] {
                    0 => {
                        transparent += 1;
                        let sum = u32::from(px[0]) + u32::from(px[1]) + u32::from(px[2]);
                        assert!(
                            (24..540).contains(&sum),
                            "transparent pixels must not carry black or white ({px:?}) at ({x}, {y})"
                        );
                    }
                    255 => opaque += 1,
                    _ => partial += 1,
                }
            }
        }
        assert!(transparent > 0 && opaque > 0 && partial > 0);

        // The ten species silhouettes are still whole trees, still different from each other
        // and still let the sky through the middle band of the crown.
        let cell = atlas.size / TREE_ATLAS_COLUMNS;
        let mut masks: Vec<Vec<bool>> = Vec::new();
        for index in 0..TREE_ATLAS_SPECIES_CELLS {
            let (ox, oy) = atlas.cell_origin(index);
            let mut mask = Vec::with_capacity((cell * cell) as usize);
            for y in 0..cell {
                for x in 0..cell {
                    mask.push(atlas.texel(ox + x, oy + y)[3] > 80);
                }
            }
            let painted = mask.iter().filter(|&&painted| painted).count();
            assert!(
                painted > (cell * cell / 12) as usize,
                "silhouette {index} covers only {painted} px"
            );
            assert!(
                painted < (cell * cell * 9 / 10) as usize,
                "silhouette {index} fills the whole cell"
            );
            let holes = mask[(cell * 2 / 5 * cell) as usize..(cell * 3 / 5 * cell) as usize]
                .iter()
                .filter(|&&painted| !painted)
                .count();
            assert!(holes > 0, "silhouette {index} is a solid blob");
            masks.push(mask);
        }
        for (a, b) in [(0usize, 1usize), (1, 2), (0, 2), (2, 3), (3, 4)] {
            let differing = masks[a]
                .iter()
                .zip(masks[b].iter())
                .filter(|(p, q)| p != q)
                .count();
            assert!(
                differing > (cell * cell / 20) as usize,
                "silhouettes {a} and {b} are the same tree"
            );
        }

        // The trunk still runs unbroken from the foot into the crown, so a distant tree does not
        // look cut in two when the leaves are punched by their own cut-outs.
        for index in 0..4u32 {
            let (ox, oy) = atlas.cell_origin(index);
            for offset in 0..3u32 {
                let x = ox + cell / 2 + offset - 1;
                let mut row = cell - 1;
                while row > 0 && atlas.texel(x, oy + row)[3] > 0 {
                    row -= 1;
                }
                assert!(
                    (row as f32) <= cell as f32 * 0.42,
                    "silhouette {index}: the trunk stops at row {row} of {cell}"
                );
            }
        }

        // Bark inside the crown: the branches that cross the upper half are warm wood again.
        for index in 0..4u32 {
            let (ox, oy) = atlas.cell_origin(index);
            let mut bark_px = 0;
            for y in 0..cell / 2 {
                for x in 0..cell {
                    let [r, g, b, a] = atlas.texel(ox + x, oy + y);
                    if a == 0 {
                        continue;
                    }
                    if r > g && r > b + 16 {
                        bark_px += 1;
                    }
                }
            }
            assert!(
                bark_px > 120,
                "silhouette {index} shows only {bark_px} bark pixels inside the crown"
            );
        }
    }

    /// Mean luminance of the opaque foliage texels of the atlas, bark excluded.
    fn atlas_leaf_luminance(atlas: &Atlas) -> f32 {
        let (mut sum, mut count) = (0.0_f64, 0.0_f64);
        for index in 0..TREE_ATLAS_CELLS {
            // The pines carry their own needle colours, not the leaf photographs'.
            if crate::kn5::tree_atlas_is_bark_cell(index) || crate::conifer::is_conifer_cell(index) {
                continue;
            }
            let (ox, oy) = atlas.cell_origin(index);
            let cell = atlas.size / TREE_ATLAS_COLUMNS;
            for y in 0..cell {
                for x in 0..cell {
                    let [r, g, b, a] = atlas.texel(ox + x, oy + y);
                    if a < 128 {
                        continue;
                    }
                    let (r, g, b) = (f32::from(r), f32::from(g), f32::from(b));
                    if r > g + 4.0 && r > b + 6.0 {
                        continue;
                    }
                    sum += f64::from(0.299 * r + 0.587 * g + 0.114 * b);
                    count += 1.0;
                }
            }
            assert!(count > 0.0, "the atlas needs opaque leaves to measure");
        }
        (sum / count.max(1.0)) as f32
    }

    #[test]
    fn the_leaves_come_out_a_natural_mid_green() {
        // The CC0 leaves used to land at ~91 and painted a yellow crown under the noon sun; at
        // ~57 the wood read black from the road.
        let atlas = Atlas::decode(&tree_atlas_png(&photos([96, 62, 40], [70, 140, 40])).unwrap());
        let luma = atlas_leaf_luminance(&atlas);
        assert!(
            (71.0..=77.0).contains(&luma),
            "mean leaf luminance {luma:.1} is outside the 71-77 band"
        );
    }

    #[test]
    fn the_transparent_texels_around_a_crown_carry_the_leaf_next_to_them() {
        // AC's mipmaps and the DXT5 block fit blend the RGB of texels under ksAlphaRef in, so a
        // cut-away pixel that kept its own ink fringed the canopy.
        let atlas = Atlas::decode(&tree_atlas_png(&photos([96, 62, 40], [70, 140, 40])).unwrap());
        let mut checked = 0;
        for y in 1..atlas.height - 1 {
            for x in 1..atlas.size - 1 {
                let centre = atlas.texel(x, y);
                if centre[3] >= 128 {
                    continue;
                }
                let mut nearest: Vec<[u8; 3]> = Vec::new();
                for (dx, dy) in [(-1_i32, 0_i32), (1, 0), (0, -1), (0, 1)] {
                    let neighbour = atlas.texel((x as i32 + dx) as u32, (y as i32 + dy) as u32);
                    if neighbour[3] < 128 {
                        continue;
                    }
                    nearest.push([neighbour[0], neighbour[1], neighbour[2]]);
                }
                if nearest.is_empty() {
                    continue;
                }
                // First pass: the texel is painted with the mean of the leaves around it, so its
                // every channel has to sit between the darkest and the lightest of them.
                for channel in 0..3 {
                    let values: Vec<u8> = nearest.iter().map(|colour| colour[channel]).collect();
                    let (low, high) = (
                        *values.iter().min().unwrap_or(&0),
                        *values.iter().max().unwrap_or(&0),
                    );
                    assert!(
                        (low..=high).contains(&centre[channel]),
                        "transparent texel at ({x}, {y}) keeps channel {channel} = {}, outside \
                         the {low}-{high} of its opaque neighbours {nearest:?}",
                        centre[channel]
                    );
                }
                checked += 1;
            }
        }
        assert!(
            checked > 1_000,
            "only {checked} cut-away texels hugged an opaque one, the bleed did not run"
        );
    }

    #[test]
    fn the_bark_tiles_are_one_opaque_photograph_each() {
        let atlas = Atlas::decode(&tree_atlas_png(&photos([96, 62, 40], [70, 140, 40])).unwrap());
        let cell = atlas.size / TREE_ATLAS_COLUMNS;
        for index in [TREE_CELL_BARK_DARK, TREE_CELL_BARK_PALE] {
            let (ox, oy) = atlas.cell_origin(index);
            for y in 0..cell {
                for x in 0..cell {
                    assert_eq!(
                        atlas.texel(ox + x, oy + y)[3],
                        255,
                        "bark cell {index} must be opaque at ({x}, {y})"
                    );
                }
            }
        }
        let dark = atlas.cell_mean(TREE_CELL_BARK_DARK);
        let pale = atlas.cell_mean(TREE_CELL_BARK_PALE);
        assert!(
            dark[0] < pale[0] - 20.0,
            "the dark bark {dark:?} must be darker than the pale one {pale:?}"
        );
    }

    #[test]
    fn the_atlas_takes_its_colours_from_the_photographs() {
        let reddish = Atlas::decode(&tree_atlas_png(&photos([150, 40, 30], [40, 200, 40])).unwrap());
        let bluish = Atlas::decode(&tree_atlas_png(&photos([40, 60, 150], [200, 60, 40])).unwrap());
        let bark_a = reddish.cell_mean(TREE_CELL_BARK_DARK);
        let bark_b = bluish.cell_mean(TREE_CELL_BARK_DARK);
        assert!(
            bark_a[0] > bark_b[0] + 40.0,
            "the dark bark cell must follow the photograph: {bark_a:?} vs {bark_b:?}"
        );
        let card_a = reddish.cell_mean(9);
        let card_b = bluish.cell_mean(9);
        assert!(
            card_b[0] > card_a[0] + 15.0,
            "the foliage cards must follow the leaf photograph: {card_a:?} vs {card_b:?}"
        );
    }

    #[test]
    fn autumn_turns_the_poplar_and_the_roble_copper_and_leaves_the_pines_green() {
        let photos = photos([96, 62, 40], [70, 140, 40]);
        let summer = Atlas::decode(&tree_atlas_png(&photos).unwrap());
        let autumn = Atlas::decode(
            &tree_atlas_png_for_season(&photos, TreeSeason::Autumn).unwrap(),
        );
        for cell in [TREE_CELL_POPLAR_FOLIAGE_A, TREE_CELL_ROBLE_FOLIAGE_A] {
            let green = summer.cell_mean(cell);
            let copper = autumn.cell_mean(cell);
            assert!(
                copper[0] > green[0] + 15.0,
                "en otoño la celda {cell} tiene que virar al cobre: {green:?} -> {copper:?}"
            );
            assert!(
                copper[1] < green[1] && copper[2] < green[2],
                "en otoño baja el verde y el azul de la celda {cell}: {green:?} -> {copper:?}"
            );
        }
        for cell in [TREE_CELL_PINE_SILHOUETTE_B, TREE_CELL_OAK_FOLIAGE_A] {
            let green = summer.cell_mean(cell);
            let autumn = autumn.cell_mean(cell);
            for channel in 0..3 {
                assert!(
                    (autumn[channel] - green[channel]).abs() < 2.0,
                    "el pino y la encina no cambian de hoja en otoño (celda {cell}): \
                     {green:?} -> {autumn:?}"
                );
            }
        }
    }

    #[test]
    fn apply_tree_atlas_only_touches_a_scene_that_draws_trees() {
        let png = tree_atlas_png(&photos([96, 62, 40], [70, 140, 40])).unwrap();
        let mut scene = Kn5Scene::with_default_assets().expect("assets");
        assert!(
            apply_tree_atlas(&mut scene, &png),
            "the default scene binds the tree material"
        );
        let texture = scene
            .textures
            .iter()
            .find(|texture| texture.name == TREE_ATLAS_TEXTURE)
            .expect("tree atlas texture");
        assert_eq!(texture.data, png);

        let mut bare = Kn5Scene::with_default_assets().expect("assets");
        if let crate::kn5::Kn5Node::Dummy { children, .. } = &mut bare.root {
            children.push(crate::kn5::Kn5Node::Mesh(crate::kn5::Kn5Mesh::visual(
                "1GRASS_tile",
                vec![
                    crate::kn5::Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                    crate::kn5::Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                    crate::kn5::Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
                ],
                vec![0, 1, 2],
                default_material_index("mat_grass"),
            )));
        }
        bare.prune_unused().expect("prune");
        let before = bare
            .textures
            .iter()
            .find(|texture| texture.name == TREE_ATLAS_TEXTURE)
            .map(|texture| texture.data.clone());
        assert!(!apply_tree_atlas(&mut bare, &png), "no tree material, no atlas");
        let after = bare
            .textures
            .iter()
            .find(|texture| texture.name == TREE_ATLAS_TEXTURE)
            .map(|texture| texture.data.clone());
        assert_eq!(before, after, "a chunk without trees keeps its atlas untouched");
    }
}
