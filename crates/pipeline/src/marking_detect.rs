// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Classical computer-vision road marking detector over aerial orthophotos (phase 1: measurement
//! and debugging only, without altering road geometry).
//!
//! Given a solved track centerline and an aerial photo sampler (either PNOA global grid tiles or a
//! synthetic test sampler), the detector:
//! 1. Resamples a straightened `(s, t)` strip along the carriageway (`±(half_width + margin)`).
//! 2. Applies local background normalization along both lateral (`t`) and longitudinal (`s`) axes,
//!    so shadows, pavement patches, and asphalt brightness changes do not create false ridges.
//! 3. Detects transverse markings (zebra crossings, stop lines, speed bumps) via row projections
//!    and lateral bar periodicity.
//! 4. Detects longitudinal lines (continuous, double continuous, edge lines, and Norma 8.2-IC
//!    dashed patterns M-1.1, M-1.2, M-1.3, M-1.9, M-1.10) via column projections, autocorrelation,
//!    and phase folding.
//! 5. Emits per-stretch reports and optional debug PNG visualizations with detections overlaid.

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use serde::{Deserialize, Serialize};
use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_core_geo::providers::ortho::encode_png_rgb;
use terracorsa_core_geo::providers::ortho_grid::{
    ortho_grid_meters_per_pixel, ortho_grid_tile_at, OrthoGridImage, OrthoGridTile,
};
use terracorsa_core_geo::providers::spain::OrthoGridFetch;
use terracorsa_core_geo::types::BoundingBox;
use terracorsa_road_solver::{HighwayKind, Point2, RoadGraph, RoadSurfaceType, SolvedTrack};

use crate::engine::{pnoa_client_for_markings, solve_track_for_markings};
use crate::{PipelineError, RouteStyle, TrackModeSpec};

/// Default extra lateral margin beyond each road half-width, in meters.
pub const DEFAULT_STRIP_MARGIN_M: f64 = 2.0;

/// Default stretch length for per-segment analysis and debug PNG output, in meters.
pub const DEFAULT_STRETCH_LENGTH_M: f64 = 150.0;

/// Shortest stretch whose clean central band is evidence that the road carries no centre line.
///
/// A country road without a centre line is drawn that way for kilometres; asking for at least this
/// many metres keeps a short clean gap (a junction mouth, a resurfaced patch) from being read as
/// "no line at all".
pub const CENTRE_NONE_MIN_LENGTH_M: f64 = 150.0;

/// Widest lateral band either side of the axis where a centre line would be drawn, in meters.
///
/// A painted centre line sits within this half-width of the OSM axis: the axis is what the strip is
/// straightened about, and the line never strays further than this in the photo.
pub const CENTRE_BAND_HALF_M: f64 = 0.75;

/// Half-width of the band a centre line is looked for in when the photo shows both edge lines.
///
/// The middle of the two edge lines is the middle of the carriageway, and paint within half a metre
/// of it is the centre line and nothing else: a wheel track sits further out than that on any road
/// wide enough to paint one.
pub const CENTRE_BAND_FROM_EDGES_M: f64 = 0.60;

/// Fraction of the central band rows that may show paint and still count as "no centre line".
///
/// Measured on synthetic strips at 0.225 m/px: a road with no paint at all gives 0.00, and the same
/// road with a dashed M-1.2 line on the axis gives 0.35 (4 m of paint every 12.5 m). A fifth of the
/// rows sits between the two with a wide margin on both sides, so a stray bright pixel, a crack or
/// a passing car does not switch a painted road into "no line", and the paint of a real dashed line
/// always stays above it.
pub const CENTRE_NONE_MAX_RIDGE_FRACTION: f64 = 0.20;

/// Ridge response above which a pixel of the central band counts as paint, not asphalt.
const CENTRE_PAINT_RIDGE: f32 = 0.62;

/// Duty cycle at which a continuous line is painted on every row the strip can see.
const SOLID_DUTY_FOR_FULL_CONFIDENCE: f64 = 0.90;

/// Smallest duty cycle at which paint with no dash pattern is read as a continuous line.
///
/// A dashed line paints at most half of its run (M-1.2 puts 4 m of paint every 12.5 m), so paint
/// on half the rows or more, with no period that fits a dash class, is a line that has worn thin
/// rather than a dash pattern.
const WORN_CONTINUOUS_DUTY: f64 = 0.50;

/// Pixel source in WGS84 `(lat, lon)` degrees.
pub trait PhotoSampler {
    /// Returns RGB8 `[r, g, b]` at `(lat, lon)`, or `None` when outside covered tiles.
    fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]>;
}

/// Fast bilinear sampler over decoded [`OrthoGridImage`] tiles at one grid `level`.
pub struct OrthoGridSampler {
    level: u8,
    tiles: Vec<IndexedGridTile>,
    lookup: HashMap<(u32, u32), usize>,
}

struct IndexedGridTile {
    image: OrthoGridImage,
    bbox: BoundingBox,
}

impl OrthoGridSampler {
    /// Builds a sampler indexing `images` for `level`.
    pub fn new(level: u8, images: Vec<OrthoGridImage>) -> Self {
        let mut tiles = Vec::with_capacity(images.len());
        let mut lookup = HashMap::with_capacity(images.len());
        for image in images {
            if image.tile.level != level || image.width == 0 || image.height == 0 {
                continue;
            }
            let Some(bbox) = image.tile.bbox() else {
                continue;
            };
            let idx = tiles.len();
            lookup.insert((image.tile.x, image.tile.y), idx);
            tiles.push(IndexedGridTile { image, bbox });
        }
        Self {
            level,
            tiles,
            lookup,
        }
    }

    pub fn level(&self) -> u8 {
        self.level
    }

    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }
}

impl PhotoSampler for OrthoGridSampler {
    fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
        let tile = ortho_grid_tile_at(lat, lon, self.level);
        let &idx = self.lookup.get(&(tile.x, tile.y))?;
        let entry = &self.tiles[idx];
        let lon_span = entry.bbox.max_lon - entry.bbox.min_lon;
        let lat_span = entry.bbox.max_lat - entry.bbox.min_lat;
        if lon_span <= 0.0 || lat_span <= 0.0 {
            return None;
        }
        let fx = ((lon - entry.bbox.min_lon) / lon_span).clamp(0.0, 1.0);
        let fy = ((entry.bbox.max_lat - lat) / lat_span).clamp(0.0, 1.0);
        let sx = fx * f64::from(entry.image.width) - 0.5;
        let sy = fy * f64::from(entry.image.height) - 0.5;
        Some(sample_bilinear(&entry.image, sx, sy))
    }
}

fn sample_bilinear(image: &OrthoGridImage, src_x: f64, src_y: f64) -> [u8; 3] {
    let max_x = image.width.saturating_sub(1) as f64;
    let max_y = image.height.saturating_sub(1) as f64;
    let sx = src_x.clamp(0.0, max_x);
    let sy = src_y.clamp(0.0, max_y);
    let x0 = sx.floor() as u32;
    let y0 = sy.floor() as u32;
    let x1 = (x0 + 1).min(image.width - 1);
    let y1 = (y0 + 1).min(image.height - 1);
    let fx = sx - f64::from(x0);
    let fy = sy - f64::from(y0);
    let mut out = [0_u8; 3];
    for (ch, slot) in out.iter_mut().enumerate() {
        let p00 = pixel_channel(image, x0, y0, ch);
        let p10 = pixel_channel(image, x1, y0, ch);
        let p01 = pixel_channel(image, x0, y1, ch);
        let p11 = pixel_channel(image, x1, y1, ch);
        let top = p00 * (1.0 - fx) + p10 * fx;
        let bottom = p01 * (1.0 - fx) + p11 * fx;
        *slot = (top * (1.0 - fy) + bottom * fy).round().clamp(0.0, 255.0) as u8;
    }
    out
}

#[inline]
fn pixel_channel(image: &OrthoGridImage, x: u32, y: u32, ch: usize) -> f64 {
    let idx = ((u64::from(y) * u64::from(image.width) + u64::from(x)) * 3) as usize;
    image.rgb.get(idx + ch).map_or(0.0, |v| f64::from(*v))
}

/// Straightened road corridor image in `(s, t)` coordinates:
/// - `s` increases row by row along the route centerline (`0..rows`),
/// - `t` increases column by column from left (`t < 0`) to right (`t > 0`) (`0..cols`).
#[derive(Debug, Clone)]
pub struct StraightenedStrip {
    pub s_start_m: f64,
    pub ds_m: f64,
    pub dt_m: f64,
    pub t_half_m: f64,
    pub rows: usize,
    pub cols: usize,
    /// Tightly packed RGB8 pixels (`rows * cols * 3`).
    pub rgb: Vec<u8>,
    /// Nominal carriageway half-width (`width_m * 0.5`) at each row `s`.
    pub road_half_widths_m: Vec<f32>,
    /// Centerline curvature at each row `s` (`rad/m`).
    pub curvatures: Vec<f64>,
    /// Graph edge index at each row `s`.
    pub edge_indices: Vec<usize>,
}

impl StraightenedStrip {
    /// Lateral coordinate `t` in meters for column `col` (`< 0` left, `> 0` right).
    #[inline]
    pub fn t_at_col(&self, col: usize) -> f64 {
        (col as f64 - 0.5 * self.cols.saturating_sub(1) as f64) * self.dt_m
    }

    /// Nearest column index for lateral coordinate `t` in meters.
    pub fn col_at_t(&self, t_m: f64) -> Option<usize> {
        if self.cols == 0 || self.dt_m <= 0.0 {
            return None;
        }
        let c = (t_m / self.dt_m + 0.5 * (self.cols - 1) as f64).round();
        if c < 0.0 || c >= self.cols as f64 {
            None
        } else {
            Some(c as usize)
        }
    }

    /// Distance `s` in meters at row `row`.
    #[inline]
    pub fn s_at_row(&self, row: usize) -> f64 {
        self.s_start_m + row as f64 * self.ds_m
    }

    /// RGB pixel at `(row, col)`.
    #[inline]
    pub fn pixel(&self, row: usize, col: usize) -> [u8; 3] {
        let idx = (row * self.cols + col) * 3;
        [self.rgb[idx], self.rgb[idx + 1], self.rgb[idx + 2]]
    }
}

/// Samples a straightened `(s, t)` strip from `sampler` along `track` over `[s_start_m, s_end_m]`.
pub fn extract_straightened_strip(
    track: &SolvedTrack,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
    s_start_m: f64,
    s_end_m: f64,
    step_m: f64,
    extra_margin_m: f64,
) -> StraightenedStrip {
    let step_m = step_m.max(0.05);
    let s0 = s_start_m.max(0.0);
    let s1 = s_end_m.min(track.total_length_m).max(s0);
    let rows = (((s1 - s0) / step_m).floor() as usize + 1).max(1);

    let mut max_half_w = 3.0_f64;
    let mut row_samples = Vec::with_capacity(rows);
    for r in 0..rows {
        let s = (s0 + r as f64 * step_m).min(s1);
        let sample = track.sample_at(s);
        max_half_w = max_half_w.max(f64::from(sample.width_m) * 0.5);
        row_samples.push(sample);
    }

    let t_half_m = max_half_w + extra_margin_m.max(0.5);
    let half_cols = (t_half_m / step_m).ceil() as usize;
    let cols = half_cols * 2 + 1;
    let actual_t_half = half_cols as f64 * step_m;

    let mut rgb = vec![128_u8; rows * cols * 3];
    let mut road_half_widths_m = Vec::with_capacity(rows);
    let mut curvatures = Vec::with_capacity(rows);
    let mut edge_indices = Vec::with_capacity(rows);

    for (r, sample) in row_samples.iter().enumerate() {
        road_half_widths_m.push(sample.width_m * 0.5);
        curvatures.push(sample.curvature);
        edge_indices.push(sample.edge_idx);

        let right = sample.tangent.perp();
        for c in 0..cols {
            let t = (c as f64 - half_cols as f64) * step_m;
            let world = Point2::new(
                sample.pos.x + right.x * t,
                sample.pos.z + right.z * t,
            );
            let (lat, lon) = proj.unproject(world.x, world.z);
            let px = sampler.sample_lat_lon(lat, lon).unwrap_or([128, 128, 128]);
            let dst = (r * cols + c) * 3;
            rgb[dst..dst + 3].copy_from_slice(&px);
        }
    }

    StraightenedStrip {
        s_start_m: s0,
        ds_m: step_m,
        dt_m: step_m,
        t_half_m: actual_t_half,
        rows,
        cols,
        rgb,
        road_half_widths_m,
        curvatures,
        edge_indices,
    }
}

/// Classification of a detected marking according to Spanish Norma 8.2-IC and transverse types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum MarkingKind {
    /// Continuous single center or lane line (M-2.1 / M-2.2).
    ContinuousSingle,
    /// Double continuous center line (M-2.3a / M-2.3b).
    ContinuousDouble,
    /// Continuous carriageway edge line.
    EdgeSolid,
    /// Dashed motorway/dual-carriageway line M-1.1 (5.0 m / 12.0 m, period 17.0 m).
    DashedM1_1,
    /// Dashed conventional road line M-1.2 (3.5/9.0 m or 4.0/8.5 m, period 12.5 m).
    DashedM1_2,
    /// Dashed urban line M-1.3 (2.0 m / 5.5 m, period 7.5 m).
    DashedM1_3,
    /// Pre-warning dashed line M-1.9 (3.5 m / 1.5 m, period 5.0 m).
    PreavisoM1_9,
    /// Urban pre-warning dashed line M-1.10 (2.0 m / 1.0 m, period 3.0 m).
    PreavisoM1_10,
    /// Other periodic dashed line not matching a specific 8.2-IC class closely.
    DashedGeneric,
    /// Pedestrian zebra crossing (transverse striped block).
    ZebraCrossing,
    /// Transverse stop / give-way bar.
    StopLine,
    /// Wide transverse speed-bump / rumble marking.
    SpeedBump,
}

impl MarkingKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::ContinuousSingle => "Continua (M-2.1/M-2.2)",
            Self::ContinuousDouble => "Doble continua (M-2.3)",
            Self::EdgeSolid => "Borde continua",
            Self::DashedM1_1 => "Discontinua M-1.1 (5/12)",
            Self::DashedM1_2 => "Discontinua M-1.2 (4/8.5)",
            Self::DashedM1_3 => "Discontinua M-1.3 (2/5.5)",
            Self::PreavisoM1_9 => "Preaviso M-1.9 (3.5/1.5)",
            Self::PreavisoM1_10 => "Preaviso M-1.10 (2/1)",
            Self::DashedGeneric => "Discontinua (otra)",
            Self::ZebraCrossing => "Paso de cebra",
            Self::StopLine => "Línea de detención",
            Self::SpeedBump => "Resalto / marca ancha",
        }
    }

    pub fn is_longitudinal(self) -> bool {
        !matches!(
            self,
            Self::ZebraCrossing | Self::StopLine | Self::SpeedBump
        )
    }

    pub fn is_dashed(self) -> bool {
        matches!(
            self,
            Self::DashedM1_1
                | Self::DashedM1_2
                | Self::DashedM1_3
                | Self::PreavisoM1_9
                | Self::PreavisoM1_10
                | Self::DashedGeneric
        )
    }
}

/// Lateral role of a detected marking on the carriageway.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LateralRole {
    Center,
    LaneDivider,
    LeftEdge,
    RightEdge,
    Transverse,
}

/// One detected marking segment in `(s, t)` road coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectedMarking {
    pub kind: MarkingKind,
    pub role: LateralRole,
    pub s_start_m: f64,
    pub s_end_m: f64,
    pub length_m: f64,
    pub t_center_m: f64,
    pub t_span_m: f64,
    pub confidence: f64,
    pub period_m: Option<f64>,
    pub dash_m: Option<f64>,
    pub gap_m: Option<f64>,
    pub duty_cycle: Option<f64>,
}

/// Local response maps extracted from a [`StraightenedStrip`].
#[derive(Debug, Clone)]
pub struct MarkingResponseMaps {
    pub rows: usize,
    pub cols: usize,
    /// Per-pixel whiteness score (`luma` with mild saturation penalty).
    pub whiteness: Vec<f32>,
    /// Local-normalized lateral ridge response (high on thin longitudinal lines and zebra bars).
    pub ridge_long: Vec<f32>,
    /// Local-normalized longitudinal ridge response (high on thin transverse bars).
    pub ridge_trans: Vec<f32>,
    /// Smoothed `ridge_long` along `s`.
    pub ridge_long_smooth: Vec<f32>,
}

/// Computes local-normalized marking response maps for `strip`.
pub fn compute_marking_maps(strip: &StraightenedStrip) -> MarkingResponseMaps {
    let rows = strip.rows;
    let cols = strip.cols;
    let n = rows * cols;
    let mut whiteness = vec![0.0_f32; n];

    for (dst, px) in whiteness.iter_mut().zip(strip.rgb.as_chunks::<3>().0) {
        let r = f32::from(px[0]);
        let g = f32::from(px[1]);
        let b = f32::from(px[2]);
        let luma = 0.299 * r + 0.587 * g + 0.114 * b;
        let max_c = r.max(g).max(b);
        let min_c = r.min(g).min(b);
        let chroma = max_c - min_c;
        // Mild penalty on strongly colored pixels (terracotta roofs, green trees) while leaving
        // warm or weathered white road paint intact.
        let penalty = 0.35 * (chroma - 24.0).max(0.0);
        *dst = (luma - penalty).max(0.0);
    }

    let excl_cols = ((0.40 / strip.dt_m).round() as isize).max(1);
    let bg_cols = ((1.65 / strip.dt_m).round() as isize).max(excl_cols + 3);
    let half_s_rows = ((0.90 / strip.ds_m).round() as isize).max(1);

    let mut ridge_long = vec![0.0_f32; n];
    let mut scratch = Vec::with_capacity(64);

    for r in 0..rows {
        let r0 = (r as isize - half_s_rows).max(0) as usize;
        let r1 = (r as isize + half_s_rows).min(rows as isize - 1) as usize;

        for c in 0..cols {
            let w_val = whiteness[r * cols + c];

            // Left background window
            let l_end = c as isize - excl_cols;
            let l_start = (c as isize - bg_cols).max(0);
            let bg_l = if l_end >= l_start && l_end >= 0 {
                window_percentile(
                    &whiteness,
                    cols,
                    r0,
                    r1,
                    l_start as usize,
                    l_end as usize,
                    0.40,
                    &mut scratch,
                )
            } else {
                w_val
            };

            // Right background window
            let r_start = c as isize + excl_cols;
            let r_end = (c as isize + bg_cols).min(cols as isize - 1);
            let bg_r = if r_end >= r_start && r_start < cols as isize {
                window_percentile(
                    &whiteness,
                    cols,
                    r0,
                    r1,
                    r_start as usize,
                    r_end as usize,
                    0.40,
                    &mut scratch,
                )
            } else {
                w_val
            };

            // Minimum contrast against BOTH left and right surrounding asphalt: rejects shadow
            // edges (one side dark, one bright) and large bright patches (one or both sides
            // bright).
            let raw_diff = (w_val - bg_l).min(w_val - bg_r).max(0.0);
            if raw_diff <= 0.0 {
                continue;
            }
            let bg_mean = 0.5 * (bg_l + bg_r);
            let norm = raw_diff / (0.12 * bg_mean + 18.0);

            // Reject wide bright blobs (> ~1.0 m wide across t) such as concrete slabs or roofs.
            let half_bright_thresh = bg_mean + 0.45 * (w_val - bg_mean);
            let mut left_run = 0usize;
            for k in (0..c).rev() {
                if c - k > (bg_cols as usize) + 1 {
                    break;
                }
                if whiteness[r * cols + k] > half_bright_thresh {
                    left_run += 1;
                } else {
                    break;
                }
            }
            let mut right_run = 0usize;
            for k in (c + 1)..cols {
                if k - c > (bg_cols as usize) + 1 {
                    break;
                }
                if whiteness[r * cols + k] > half_bright_thresh {
                    right_run += 1;
                } else {
                    break;
                }
            }
            let run_width_m = (left_run + 1 + right_run) as f64 * strip.dt_m;
            let max_line_width_m = 0.95_f64.max(2.3 * strip.dt_m);
            if run_width_m <= max_line_width_m {
                ridge_long[r * cols + c] = norm;
            }
        }
    }

    // Transverse ridge response (along s): detects thin transverse markings such as stop lines.
    let excl_s = ((0.65 / strip.ds_m).round() as isize).max(1);
    let bg_s = ((2.40 / strip.ds_m).round() as isize).max(excl_s + 2);
    let mut ridge_trans = vec![0.0_f32; n];

    for r in 0..rows {
        let b_end = r as isize - excl_s;
        let b_start = (r as isize - bg_s).max(0);
        let a_start = r as isize + excl_s;
        let a_end = (r as isize + bg_s).min(rows as isize - 1);

        for c in 0..cols {
            let w_val = whiteness[r * cols + c];
            let c0 = c.saturating_sub(1);
            let c1 = (c + 1).min(cols - 1);

            let bg_before = if b_end >= b_start && b_end >= 0 {
                window_percentile(
                    &whiteness,
                    cols,
                    b_start as usize,
                    b_end as usize,
                    c0,
                    c1,
                    0.40,
                    &mut scratch,
                )
            } else {
                w_val
            };
            let bg_after = if a_end >= a_start && a_start < rows as isize {
                window_percentile(
                    &whiteness,
                    cols,
                    a_start as usize,
                    a_end as usize,
                    c0,
                    c1,
                    0.40,
                    &mut scratch,
                )
            } else {
                w_val
            };

            let raw_diff = (w_val - bg_before).min(w_val - bg_after).max(0.0);
            if raw_diff > 0.0 {
                let bg_mean = 0.5 * (bg_before + bg_after);
                ridge_trans[r * cols + c] = raw_diff / (0.12 * bg_mean + 18.0);
            }
        }
    }

    // Gentle 3-row vertical smoothing along s for longitudinal tracking.
    let mut ridge_long_smooth = vec![0.0_f32; n];
    for r in 0..rows {
        let rm = r.saturating_sub(1);
        let rp = (r + 1).min(rows - 1);
        for c in 0..cols {
            ridge_long_smooth[r * cols + c] = 0.25 * ridge_long[rm * cols + c]
                + 0.50 * ridge_long[r * cols + c]
                + 0.25 * ridge_long[rp * cols + c];
        }
    }

    MarkingResponseMaps {
        rows,
        cols,
        whiteness,
        ridge_long,
        ridge_trans,
        ridge_long_smooth,
    }
}

#[allow(clippy::too_many_arguments)]
fn window_percentile(
    buf: &[f32],
    cols: usize,
    r0: usize,
    r1: usize,
    c0: usize,
    c1: usize,
    quantile: f32,
    scratch: &mut Vec<f32>,
) -> f32 {
    scratch.clear();
    for r in r0..=r1 {
        let base = r * cols;
        scratch.extend_from_slice(&buf[base + c0..=base + c1]);
    }
    if scratch.is_empty() {
        return 0.0;
    }
    let idx = ((scratch.len() - 1) as f32 * quantile.clamp(0.0, 1.0)).round() as usize;
    let (_, val, _) = scratch.select_nth_unstable_by(idx, f32::total_cmp);
    *val
}

/// Detects transverse markings (zebra crossings, stop lines, speed bumps) on `strip`,
/// returning both the detected markings and a boolean mask over rows `[0..rows]`.
pub fn detect_transverse_markings(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
) -> (Vec<DetectedMarking>, Vec<bool>) {
    let rows = strip.rows;
    let cols = strip.cols;
    let mut mask = vec![false; rows];
    let mut markings = Vec::new();
    if rows < 3 || cols < 5 {
        return (markings, mask);
    }

    // 1) Zebra crossing detection via periodic lateral bars inside the carriageway.
    let mut zebra_row = vec![false; rows];
    let mut zebra_peaks_t: Vec<(f64, f64, f32)> = vec![(0.0, 0.0, 0.0); rows];

    for r in 0..rows {
        let half_w = f64::from(strip.road_half_widths_m[r]) + 0.30;
        let mut peaks: Vec<(f64, f32)> = Vec::new();
        for c in 1..cols.saturating_sub(1) {
            let t = strip.t_at_col(c);
            if t.abs() > half_w {
                continue;
            }
            let val = maps.ridge_long[r * cols + c];
            if val < 0.48 {
                continue;
            }
            let prev = maps.ridge_long[r * cols + c - 1];
            let next = maps.ridge_long[r * cols + c + 1];
            if val >= prev && val >= next {
                if let Some(&(last_t, last_val)) = peaks.last() {
                    if (t - last_t) < 0.60 {
                        if val > last_val {
                            *peaks.last_mut().unwrap() = (t, val);
                        }
                        continue;
                    }
                }
                peaks.push((t, val));
            }
        }

        if peaks.len() >= 3 {
            // Count consecutive peak pairs with typical crosswalk bar spacing (0.65..1.65 m).
            let mut valid_spacings = 0usize;
            for w in peaks.windows(2) {
                let d = w[1].0 - w[0].0;
                if (0.65..=1.65).contains(&d) {
                    valid_spacings += 1;
                }
            }
            let t_min = peaks.first().unwrap().0;
            let t_max = peaks.last().unwrap().0;
            let span = t_max - t_min;
            let road_w = (f64::from(strip.road_half_widths_m[r]) * 2.0).max(3.5);
            if valid_spacings >= 2 && span >= (0.35 * road_w).max(2.0) {
                let mean_score =
                    peaks.iter().map(|p| p.1).sum::<f32>() / peaks.len() as f32;
                zebra_row[r] = true;
                zebra_peaks_t[r] = (t_min, t_max, mean_score);
            }
        }
    }

    // Bridge tiny 1-row gaps (<= 0.5 m) inside zebra blocks.
    let bridge_rows = ((0.50 / strip.ds_m).round() as usize).clamp(1, 2);
    bridge_small_gaps(&mut zebra_row, bridge_rows);

    for (r0, r1) in collect_true_runs(&zebra_row) {
        let len_m = (r1 - r0 + 1) as f64 * strip.ds_m;
        if !(1.00..=6.50).contains(&len_m) {
            continue;
        }
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut score_sum = 0.0_f32;
        let mut score_cnt = 0_usize;
        for r in r0..=r1 {
            mask[r] = true;
            if zebra_peaks_t[r].2 > 0.0 {
                t_min = t_min.min(zebra_peaks_t[r].0);
                t_max = t_max.max(zebra_peaks_t[r].1);
                score_sum += zebra_peaks_t[r].2;
                score_cnt += 1;
            }
        }
        let mean_score = if score_cnt > 0 {
            f64::from(score_sum / score_cnt as f32)
        } else {
            0.7
        };
        let conf = (0.45 + 0.25 * (mean_score - 0.6).max(0.0)).clamp(0.4, 0.98);
        let s0 = strip.s_at_row(r0);
        let s1 = strip.s_at_row(r1) + strip.ds_m;
        markings.push(DetectedMarking {
            kind: MarkingKind::ZebraCrossing,
            role: LateralRole::Transverse,
            s_start_m: s0,
            s_end_m: s1,
            length_m: s1 - s0,
            t_center_m: 0.5 * (t_min + t_max),
            t_span_m: (t_max - t_min).max(0.5),
            confidence: conf,
            period_m: None,
            dash_m: None,
            gap_m: None,
            duty_cycle: None,
        });
    }

    // 2) Stop lines and speed bumps via transverse ridge response across carriageway.
    // Compute the 70th-percentile carriageway whiteness of the strip so sunlit asphalt gaps
    // between dark tree shadows are not mistaken for white transverse paint.
    let mut road_w_samples = Vec::with_capacity(rows * 8);
    for r in (0..rows).step_by(2) {
        let half_w = f64::from(strip.road_half_widths_m[r]);
        for c in 0..cols {
            if strip.t_at_col(c).abs() <= half_w {
                road_w_samples.push(maps.whiteness[r * cols + c]);
            }
        }
    }
    let road_p70 = if !road_w_samples.is_empty() {
        let idx = ((road_w_samples.len() - 1) as f32 * 0.70).round() as usize;
        *road_w_samples.select_nth_unstable_by(idx, f32::total_cmp).1
    } else {
        100.0
    };
    let min_paint_whiteness = road_p70 + 22.0;

    let mut stop_row = vec![false; rows];
    let mut stop_span: Vec<(f64, f64, f32)> = vec![(0.0, 0.0, 0.0); rows];

    for r in 0..rows {
        if mask[r] {
            continue;
        }
        let half_w = f64::from(strip.road_half_widths_m[r]) + 0.15;
        let mut road_cols = 0usize;
        let mut active_cols = 0usize;
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut sum = 0.0_f32;
        for c in 0..cols {
            let t = strip.t_at_col(c);
            if t.abs() > half_w {
                continue;
            }
            road_cols += 1;
            let v = maps.ridge_trans[r * cols + c];
            let w_px = maps.whiteness[r * cols + c];
            if v >= 0.85 && w_px >= min_paint_whiteness {
                active_cols += 1;
                t_min = t_min.min(t);
                t_max = t_max.max(t);
                sum += v;
            }
        }
        if road_cols > 0 {
            let cov = active_cols as f64 / road_cols as f64;
            let span = if active_cols > 0 {
                t_max - t_min + strip.dt_m
            } else {
                0.0
            };
            if cov >= 0.35 && span >= 2.0 {
                stop_row[r] = true;
                stop_span[r] = (t_min, t_max, sum / active_cols as f32);
            }
        }
    }

    bridge_small_gaps(&mut stop_row, 1);

    for (r0, r1) in collect_true_runs(&stop_row) {
        let len_m = (r1 - r0 + 1) as f64 * strip.ds_m;
        if !(0.20..=2.20).contains(&len_m) {
            continue;
        }
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut score_sum = 0.0_f32;
        let mut cnt = 0usize;
        for r in r0..=r1 {
            mask[r] = true;
            if stop_span[r].2 > 0.0 {
                t_min = t_min.min(stop_span[r].0);
                t_max = t_max.max(stop_span[r].1);
                score_sum += stop_span[r].2;
                cnt += 1;
            }
        }
        let kind = if len_m <= 1.05 {
            MarkingKind::StopLine
        } else {
            MarkingKind::SpeedBump
        };
        let mean_score = if cnt > 0 {
            f64::from(score_sum / cnt as f32)
        } else {
            0.85
        };
        let conf = (0.45 + 0.25 * (mean_score - 0.8).max(0.0)).clamp(0.4, 0.96);
        let s0 = strip.s_at_row(r0);
        let s1 = strip.s_at_row(r1) + strip.ds_m;
        markings.push(DetectedMarking {
            kind,
            role: LateralRole::Transverse,
            s_start_m: s0,
            s_end_m: s1,
            length_m: s1 - s0,
            t_center_m: 0.5 * (t_min + t_max),
            t_span_m: (t_max - t_min).max(strip.dt_m),
            confidence: conf,
            period_m: None,
            dash_m: None,
            gap_m: None,
            duty_cycle: None,
        });
    }

    (markings, mask)
}

fn bridge_small_gaps(flags: &mut [bool], max_gap: usize) {
    if max_gap == 0 || flags.len() < 3 {
        return;
    }
    let mut i = 0;
    while i < flags.len() {
        if flags[i] {
            let mut j = i + 1;
            while j < flags.len() && !flags[j] && (j - i - 1) <= max_gap {
                j += 1;
            }
            if j < flags.len() && flags[j] && (j - i - 1) <= max_gap {
                for slot in &mut flags[i + 1..j] {
                    *slot = true;
                }
            }
            i = j;
        } else {
            i += 1;
        }
    }
}

fn collect_true_runs(flags: &[bool]) -> Vec<(usize, usize)> {
    let mut runs = Vec::new();
    let mut start: Option<usize> = None;
    for (i, &val) in flags.iter().enumerate() {
        match (start, val) {
            (None, true) => start = Some(i),
            (Some(s), false) => {
                runs.push((s, i - 1));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        runs.push((s, flags.len() - 1));
    }
    runs
}

/// Extra lateral margin, beyond the nominal half-width, where a longitudinal line is still looked
/// for.
///
/// A line is drawn at the edge of the carriageway, and neither the map's `width` nor its axis is
/// exact: a way traced on an older flight can sit a metre off the middle of the tarmac, and a
/// width tag can understate it by as much. Without this margin both edge lines of such a stretch
/// fall outside the search and the stretch reads as unpainted.
const EDGE_SEARCH_MARGIN_M: f64 = 1.20;

/// Detects longitudinal road lines (continuous, double, edge, and Norma 8.2-IC dashed classes)
/// over `strip`, masking out `transverse_mask` rows.
pub fn detect_longitudinal_lines(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
) -> Vec<DetectedMarking> {
    let rows = strip.rows;
    let cols = strip.cols;
    if rows < 8 || cols < 5 {
        return Vec::new();
    }

    // Average nominal road half-width across the stretch so lines slightly outside nominal width
    // are still captured without picking up roadside terrain/walls. The margin has to absorb two
    // errors of the map at once: a `width` tag that understates the carriageway, and an axis drawn
    // off the middle of the tarmac. On a real mountain road both together move an edge line more
    // than half a metre from where the map puts it.
    let mean_half_w = strip
        .road_half_widths_m
        .iter()
        .map(|&w| f64::from(w))
        .sum::<f64>()
        / rows as f64;
    let lateral_limit = mean_half_w + EDGE_SEARCH_MARGIN_M;

    let mut valid_rows = 0usize;
    let mut col_active_frac = vec![0.0_f64; cols];
    let mut col_p90 = vec![0.0_f32; cols];
    let mut col_vals = Vec::with_capacity(rows);

    for c in 0..cols {
        if strip.t_at_col(c).abs() > lateral_limit {
            continue;
        }
        col_vals.clear();
        let mut active = 0usize;
        for r in 0..rows {
            if transverse_mask.get(r).copied().unwrap_or(false) {
                continue;
            }
            let v = maps.ridge_long_smooth[r * cols + c];
            col_vals.push(v);
            if v >= 0.62 {
                active += 1;
            }
        }
        if c == 0 || valid_rows == 0 {
            valid_rows = col_vals.len();
        }
        if col_vals.is_empty() {
            continue;
        }
        col_active_frac[c] = active as f64 / col_vals.len() as f64;
        let idx = ((col_vals.len() - 1) as f64 * 0.90).round() as usize;
        let (_, p90, _) = col_vals.select_nth_unstable_by(idx, f32::total_cmp);
        col_p90[c] = *p90;
    }

    // Column prominence score: p90 handles dashed lines (duty >= 25%) without dilution.
    let mut col_score = vec![0.0_f64; cols];
    for c in 0..cols {
        if col_active_frac[c] >= 0.08 && col_p90[c] >= 0.68 {
            col_score[c] = f64::from(col_p90[c]) * (0.4 + col_active_frac[c].min(0.6));
        }
    }

    // Find lateral column peaks with non-maximum suppression radius 0.80 m.
    let nms_cols = ((0.80 / strip.dt_m).round() as isize).max(1) as usize;
    let mut candidate_cols: Vec<(usize, f64)> = (0..cols)
        .filter(|&c| col_score[c] > 0.0)
        .map(|c| (c, col_score[c]))
        .collect();
    candidate_cols.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut peak_cols = Vec::new();
    let mut suppressed = vec![false; cols];
    for (c, _) in candidate_cols {
        if suppressed[c] {
            continue;
        }
        peak_cols.push(c);
        let lo = c.saturating_sub(nms_cols);
        let hi = (c + nms_cols).min(cols - 1);
        for s in &mut suppressed[lo..=hi] {
            *s = true;
        }
    }
    peak_cols.sort_unstable();

    let mut out = Vec::new();
    let track_half_cols = ((0.75 / strip.dt_m).round() as isize).max(1) as usize;
    for &c_peak in &peak_cols {
        let t_center = strip.t_at_col(c_peak);
        let sig = track_longitudinal_ridge(
            strip,
            maps,
            transverse_mask,
            c_peak,
            &peak_cols,
            track_half_cols,
        );

        // Reject slotted concrete curbs/gutters at the road edge: their bright concrete blocks are
        // cut by joints the colour of shadow, while the gaps of a painted line are the tarmac.
        let is_edge_candidate = t_center.abs() >= (0.60 * mean_half_w).max(1.4);
        if is_edge_candidate && has_dark_joints(strip, maps, transverse_mask, c_peak) {
            continue;
        }
        let is_double_center = t_center.abs() <= 1.2
            && check_double_center_line(strip, maps, transverse_mask, c_peak);

        let segments = extract_longitudinal_segments(
            strip,
            &sig,
            transverse_mask,
            t_center,
            mean_half_w,
            is_double_center,
        );
        out.extend(segments);
    }

    out.sort_by(|a, b| {
        a.s_start_m
            .total_cmp(&b.s_start_m)
            .then_with(|| a.t_center_m.total_cmp(&b.t_center_m))
    });
    out
}

/// Tracks a longitudinal line smoothly within `±track_half_cols` around `c_peak`, following
/// gentle lateral drift between the OSM centerline and the aerial photo without jumping onto
/// neighbouring lines.
fn track_longitudinal_ridge(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
    c_peak: usize,
    peak_cols: &[usize],
    track_half_cols: usize,
) -> Vec<f32> {
    let rows = strip.rows;
    let cols = strip.cols;
    let min_c = c_peak.saturating_sub(track_half_cols);
    let max_c = (c_peak + track_half_cols).min(cols - 1);
    let mut cur_c = c_peak;
    let mut sig = vec![0.0_f32; rows];

    for r in 0..rows {
        if transverse_mask.get(r).copied().unwrap_or(false) {
            continue;
        }
        let lo = cur_c.saturating_sub(1).max(min_c);
        let hi = (cur_c + 1).min(max_c);
        let mut best_c = cur_c;
        let mut best_v = maps.ridge_long_smooth[r * cols + cur_c];
        for cc in lo..=hi {
            let closer_other = peak_cols
                .iter()
                .any(|&other| other != c_peak && other.abs_diff(cc) < c_peak.abs_diff(cc));
            if closer_other {
                continue;
            }
            let v = maps.ridge_long_smooth[r * cols + cc];
            if v > best_v * 1.10 && v > 0.50 {
                best_v = v;
                best_c = cc;
            }
        }
        cur_c = best_c;
        sig[r] = best_v;
    }
    sig
}

/// Longitudinal ridge below which a row of an edge candidate does not count as showing the line.
const EDGE_ACTIVE_RIDGE: f32 = 0.45;

/// How much darker than the tarmac beside it a gap of an edge candidate has to be, as a fraction
/// of its brightness, before the gap is read as a joint cut into concrete.
///
/// A slotted drainage gutter is concrete blocks separated by joints the colour of shadow: measured
/// on a synthetic gutter, the joints sit at 0.65 of the tarmac beside them. The gaps of a painted
/// line are the tarmac itself, 0.9-1.1 of it, whether the line is dashed or just worn.
const CURB_JOINT_DARKNESS: f32 = 0.85;

/// Smallest number of gap rows before their brightness is allowed to decide anything.
const CURB_MIN_GAP_ROWS: usize = 20;

/// Returns `true` when the gaps of an edge candidate are dark joints cut into concrete rather than
/// the tarmac the paint is laid on.
///
/// This replaces a check on the transverse ridge energy, which could not tell the two apart: the
/// transverse response of a thin longitudinal feature is high whatever it is, because its background
/// window reaches across into the dimmer columns beside it, so a concrete gutter and a perfectly
/// continuous edge line both scored about the same. Brightness of the gaps does separate them, and
/// it separates them under roadside shade too, where paint and tarmac darken together.
fn has_dark_joints(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
    c_peak: usize,
) -> bool {
    let cols = strip.cols;
    // The tarmac beside the candidate, one metre towards the axis: whatever a gutter or a line is,
    // the reference has to be the carriageway and not the verge, and inwards is the carriageway.
    let ref_c = if c_peak < cols / 2 {
        (c_peak + 4).min(cols - 1)
    } else {
        c_peak.saturating_sub(4)
    };
    if ref_c == c_peak {
        return false;
    }
    let mut gap_sum = 0.0_f32;
    let mut tarmac_sum = 0.0_f32;
    let mut gap_rows = 0usize;
    for r in 0..strip.rows {
        if transverse_mask.get(r).copied().unwrap_or(false) {
            continue;
        }
        if maps.ridge_long[r * cols + c_peak] >= EDGE_ACTIVE_RIDGE {
            continue;
        }
        gap_sum += maps.whiteness[r * cols + c_peak];
        tarmac_sum += maps.whiteness[r * cols + ref_c];
        gap_rows += 1;
    }
    gap_rows >= CURB_MIN_GAP_ROWS && gap_sum < CURB_JOINT_DARKNESS * tarmac_sum
}

/// Checks if a central continuous line shows double-line evidence (two parallel peaks or wide
/// double-band signature at fine resolution).
fn check_double_center_line(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
    c_peak: usize,
) -> bool {
    if strip.dt_m > 0.30 || c_peak == 0 || c_peak + 1 >= strip.cols {
        return false;
    }
    // At <= 0.30 m/px, a double line (~0.35-0.45 m total) lights up a wider lateral footprint
    // than a single 0.12-0.15 m line across most rows.
    let mut wide_rows = 0usize;
    let mut active_rows = 0usize;
    for r in 0..strip.rows {
        if transverse_mask.get(r).copied().unwrap_or(false) {
            continue;
        }
        let center_v = maps.ridge_long[r * strip.cols + c_peak];
        if center_v < 0.75 {
            continue;
        }
        active_rows += 1;
        let left_v = maps.ridge_long[r * strip.cols + c_peak - 1];
        let right_v = maps.ridge_long[r * strip.cols + c_peak + 1];
        if left_v >= 0.55 * center_v && right_v >= 0.55 * center_v {
            wide_rows += 1;
        }
    }
    active_rows >= 20 && (wide_rows as f64 / active_rows as f64) >= 0.55
}

fn extract_longitudinal_segments(
    strip: &StraightenedStrip,
    sig: &[f32],
    transverse_mask: &[bool],
    t_center: f64,
    mean_half_w: f64,
    is_double_center: bool,
) -> Vec<DetectedMarking> {
    let mut non_trans: Vec<f32> = sig
        .iter()
        .enumerate()
        .filter(|&(r, _)| !transverse_mask.get(r).copied().unwrap_or(false))
        .map(|(_, &v)| v)
        .collect();
    if non_trans.is_empty() {
        return Vec::new();
    }
    let idx90 = ((non_trans.len() - 1) as f64 * 0.90).round() as usize;
    let (_, p90, _) = non_trans.select_nth_unstable_by(idx90, f32::total_cmp);
    if *p90 < 0.68 {
        return Vec::new();
    }
    let thresh = f64::from(*p90 * 0.40).clamp(0.55, 1.15) as f32;

    let mut active: Vec<bool> = sig
        .iter()
        .enumerate()
        .map(|(r, &v)| !transverse_mask.get(r).copied().unwrap_or(false) && v >= thresh)
        .collect();

    // Close only single-sample dropouts <= 0.45 m so 1.0 m preaviso gaps stay intact.
    if strip.ds_m <= 0.46 {
        bridge_small_gaps(&mut active, 1);
    }

    // Group active pixels into macro-segments separated by long empty spans (> 16.0 m).
    let max_bridge_rows = (16.0 / strip.ds_m).ceil() as usize;
    let mut macro_flags = active.clone();
    bridge_small_gaps(&mut macro_flags, max_bridge_rows);

    let mut results = Vec::new();
    for (r0, r1) in collect_true_runs(&macro_flags) {
        let len_m = (r1 - r0 + 1) as f64 * strip.ds_m;
        if len_m < 8.0 {
            continue;
        }
        // Check if a long segment transitions between solid and dashed halfway through.
        if len_m >= 50.0 {
            if let Some(split_r) = find_regime_split(&active[r0..=r1], strip.ds_m) {
                let mid = r0 + split_r;
                if let Some(m1) = classify_longitudinal_run(
                    strip,
                    &sig[r0..mid],
                    &active[r0..mid],
                    r0,
                    t_center,
                    mean_half_w,
                    is_double_center,
                ) {
                    results.push(m1);
                }
                if let Some(m2) = classify_longitudinal_run(
                    strip,
                    &sig[mid..=r1],
                    &active[mid..=r1],
                    mid,
                    t_center,
                    mean_half_w,
                    is_double_center,
                ) {
                    results.push(m2);
                }
                continue;
            }
        }
        if let Some(m) = classify_longitudinal_run(
            strip,
            &sig[r0..=r1],
            &active[r0..=r1],
            r0,
            t_center,
            mean_half_w,
            is_double_center,
        ) {
            results.push(m);
        }
    }

    results
}

fn find_regime_split(active: &[bool], ds_m: f64) -> Option<usize> {
    let win = (24.0 / ds_m).round().max(10.0) as usize;
    if active.len() < win * 2 + 4 {
        return None;
    }
    let mut best_diff = 0.0_f64;
    let mut best_split = None;
    for i in win..(active.len() - win) {
        let left_duty = active[..i].iter().filter(|&&b| b).count() as f64 / i as f64;
        let right_duty =
            active[i..].iter().filter(|&&b| b).count() as f64 / (active.len() - i) as f64;
        let left_solid = left_duty >= 0.78;
        let right_solid = right_duty >= 0.78;
        if left_solid != right_solid {
            let diff = (left_duty - right_duty).abs();
            if diff > best_diff {
                best_diff = diff;
                best_split = Some(i);
            }
        }
    }
    if best_diff >= 0.30 {
        best_split
    } else {
        None
    }
}

fn classify_longitudinal_run(
    strip: &StraightenedStrip,
    sig: &[f32],
    active: &[bool],
    r_offset: usize,
    t_center: f64,
    mean_half_w: f64,
    is_double_center: bool,
) -> Option<DetectedMarking> {
    let n = sig.len();
    let len_m = n as f64 * strip.ds_m;
    if len_m < 8.0 {
        return None;
    }
    let active_cnt = active.iter().filter(|&&b| b).count();
    if active_cnt == 0 {
        return None;
    }
    let duty = active_cnt as f64 / n as f64;

    let role = if t_center <= -(0.60 * mean_half_w).max(1.4) {
        LateralRole::LeftEdge
    } else if t_center >= (0.60 * mean_half_w).max(1.4) {
        LateralRole::RightEdge
    } else if t_center.abs() <= 1.25 {
        LateralRole::Center
    } else {
        LateralRole::LaneDivider
    };

    let active_mean = sig
        .iter()
        .zip(active.iter())
        .filter(|(_, &b)| b)
        .map(|(&v, _)| f64::from(v))
        .sum::<f64>()
        / active_cnt as f64;

    let s_start = strip.s_at_row(r_offset);
    let s_end = s_start + len_m;

    // Collect interior runs (discard boundary-clipped first/last runs when counting cycles).
    let raw_on = collect_true_runs(active);
    let inv: Vec<bool> = active.iter().map(|&b| !b).collect();
    let raw_off = collect_true_runs(&inv);
    let interior_on: Vec<f64> = raw_on
        .iter()
        .filter(|&&(a, b)| a > 0 && b + 1 < n)
        .map(|&(a, b)| (b - a + 1) as f64 * strip.ds_m)
        .filter(|&l| l >= 0.7)
        .collect();
    let interior_off: Vec<f64> = raw_off
        .iter()
        .filter(|&&(a, b)| a > 0 && b + 1 < n)
        .map(|&(a, b)| (b - a + 1) as f64 * strip.ds_m)
        .filter(|&l| l >= 0.7)
        .collect();

    let med_off = median_f64(&interior_off);
    let med_on = median_f64(&interior_on);

    // Periodic dashed line analysis: compute autocorrelation first so true Preaviso lines
    // (3.5/1.5 m = 70% nominal duty, up to ~79% after smoothing) are not swallowed by a pure
    // duty-cycle check before periodicity is inspected.
    let is_edge_role = matches!(role, LateralRole::LeftEdge | LateralRole::RightEdge);
    let (period_opt, auto_strength) = estimate_period_autocorr(sig, strip.ds_m);

    let min_solid_duty = if is_edge_role { 0.62 } else { 0.72 };
    let min_auto_for_high_duty = if is_edge_role { 0.45 } else { 0.42 };
    let is_solid_by_duty = duty >= 0.86 && (interior_off.is_empty() || med_off.is_some_and(|g| g < 1.0));
    if is_solid_by_duty || (duty >= min_solid_duty && auto_strength < min_auto_for_high_duty) {
        let kind = match role {
            LateralRole::LeftEdge | LateralRole::RightEdge => MarkingKind::EdgeSolid,
            LateralRole::Center if is_double_center => MarkingKind::ContinuousDouble,
            _ => MarkingKind::ContinuousSingle,
        };
        let t_span = if kind == MarkingKind::ContinuousDouble {
            0.38
        } else {
            0.15
        };
        return Some(DetectedMarking {
            kind,
            role,
            s_start_m: s_start,
            s_end_m: s_end,
            length_m: len_m,
            t_center_m: t_center,
            t_span_m: t_span,
            confidence: marking_confidence(active_mean, duty / SOLID_DUTY_FOR_FULL_CONFIDENCE),
            period_m: None,
            dash_m: None,
            gap_m: None,
            duty_cycle: Some(duty),
        });
    }

    let (period_m, dash_m, gap_m) = if let Some(p) = period_opt {
        let (on_folded, off_folded) = phase_fold_dash_length(sig, strip.ds_m, p);
        (Some(p), Some(on_folded), Some(off_folded))
    } else if let (Some(on), Some(off)) = (med_on, med_off) {
        (Some(on + off), Some(on), Some(off))
    } else {
        (None, med_on, med_off)
    };

    let mut kind = match (period_m, dash_m) {
        (Some(p), Some(d)) => {
            let folded_duty = (d / p).clamp(0.0, 1.0);
            classify_norma_8_2_ic(p, d, folded_duty)
        }
        _ => MarkingKind::DashedGeneric,
    };
    // Preaviso M-1.9 / M-1.10 only apply to center/lane lines, never road edges.
    if is_edge_role && matches!(kind, MarkingKind::PreavisoM1_9 | MarkingKind::PreavisoM1_10) {
        if duty >= 0.55 {
            kind = MarkingKind::EdgeSolid;
        } else {
            kind = MarkingKind::DashedGeneric;
        }
    }

    // Reject single brief blobs that are neither continuous nor periodic.
    if kind == MarkingKind::DashedGeneric && active_cnt as f64 * strip.ds_m < 4.0 {
        return None;
    }

    // Paint the photo shows on most rows that no dash class explains is a continuous line that has
    // worn: a real dashed line leaves its gaps along the whole run, and a run of asphalt that only
    // holds a dash in a couple of places is not a dash pattern but a line with bald patches.
    let mut period_out = period_m;
    let mut dash_out = dash_m;
    let mut gap_out = gap_m;
    if kind == MarkingKind::DashedGeneric && duty >= WORN_CONTINUOUS_DUTY {
        kind = if is_edge_role {
            MarkingKind::EdgeSolid
        } else {
            MarkingKind::ContinuousSingle
        };
        period_out = None;
        dash_out = None;
        gap_out = None;
    }

    let structure = if kind.is_dashed() {
        if kind == MarkingKind::DashedGeneric {
            auto_strength
        } else {
            0.5 + 0.5 * auto_strength
        }
    } else {
        duty / SOLID_DUTY_FOR_FULL_CONFIDENCE
    };

    let final_duty = match (period_out, dash_out) {
        (Some(p), Some(d)) if p > 0.0 => Some((d / p).clamp(0.0, 1.0)),
        _ => Some(duty),
    };

    Some(DetectedMarking {
        kind,
        role,
        s_start_m: s_start,
        s_end_m: s_end,
        length_m: len_m,
        t_center_m: t_center,
        t_span_m: 0.15,
        confidence: marking_confidence(active_mean, structure),
        period_m: period_out,
        dash_m: dash_out,
        gap_m: gap_out,
        duty_cycle: final_duty,
    })
}

fn estimate_period_autocorr(sig: &[f32], ds_m: f64) -> (Option<f64>, f64) {
    let n = sig.len();
    let min_lag = ((2.2 / ds_m).round() as usize).max(3);
    let max_lag = ((22.0 / ds_m).round() as usize).min((n * 2) / 3);
    if max_lag <= min_lag + 2 {
        return (None, 0.0);
    }

    let mean = sig.iter().map(|&v| f64::from(v)).sum::<f64>() / n as f64;
    let centered: Vec<f64> = sig.iter().map(|&v| f64::from(v) - mean).collect();
    let var0: f64 = centered.iter().map(|x| x * x).sum();
    if var0 <= 1e-9 {
        return (None, 0.0);
    }

    let mut corr = vec![0.0_f64; max_lag + 1];
    for lag in min_lag..=max_lag {
        let len = n - lag;
        let mut dot = 0.0_f64;
        let mut e1 = 0.0_f64;
        let mut e2 = 0.0_f64;
        for i in 0..len {
            let a = centered[i];
            let b = centered[i + lag];
            dot += a * b;
            e1 += a * a;
            e2 += b * b;
        }
        let denom = (e1 * e2).sqrt();
        corr[lag] = if denom > 1e-9 { dot / denom } else { 0.0 };
    }

    // Find best peak lag.
    let mut best_lag = None;
    let mut best_val = 0.22_f64;
    for lag in (min_lag + 1)..max_lag {
        let v = corr[lag];
        if v > best_val && v >= corr[lag - 1] && v >= corr[lag + 1] {
            best_val = v;
            best_lag = Some(lag);
        }
    }
    let Some(mut lag) = best_lag else {
        return (None, 0.0);
    };

    // Reduce harmonics iteratively (e.g. 4x -> 2x -> 1x) until the true fundamental period is
    // reached, so integer-aligned multiples never mask a shorter fundamental period.
    loop {
        let mut reduced = false;
        for div in [2usize, 3usize] {
            let sub = (lag as f64 / div as f64).round() as usize;
            if sub >= min_lag {
                let lo = sub.saturating_sub(2).max(min_lag);
                let hi = (sub + 2).min(max_lag);
                if let Some((sub_lag, &sub_val)) = corr[lo..=hi]
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                {
                    if sub_val >= 0.78 * best_val && sub_val >= 0.25 {
                        lag = lo + sub_lag;
                        best_val = sub_val;
                        reduced = true;
                        break;
                    }
                }
            }
        }
        if !reduced {
            break;
        }
    }

    // Parabolic sub-sample refinement around peak lag.
    let refined_lag = if lag > min_lag && lag < max_lag {
        let y0 = corr[lag - 1];
        let y1 = corr[lag];
        let y2 = corr[lag + 1];
        let denom = y0 - 2.0 * y1 + y2;
        if denom.abs() > 1e-9 {
            let delta = (0.5 * (y0 - y2) / denom).clamp(-0.5, 0.5);
            lag as f64 + delta
        } else {
            lag as f64
        }
    } else {
        lag as f64
    };

    (Some(refined_lag * ds_m), best_val)
}

fn phase_fold_dash_length(sig: &[f32], ds_m: f64, period_m: f64) -> (f64, f64) {
    let nbins = ((period_m / ds_m).round() as usize).clamp(4, 128);
    let mut sum = vec![0.0_f64; nbins];
    let mut cnt = vec![0_usize; nbins];
    for (r, &val) in sig.iter().enumerate() {
        let s = r as f64 * ds_m;
        let phase = (s.rem_euclid(period_m)) / period_m;
        let bin = ((phase * nbins as f64).floor() as usize).min(nbins - 1);
        sum[bin] += f64::from(val);
        cnt[bin] += 1;
    }
    let profile: Vec<f64> = sum
        .iter()
        .zip(cnt.iter())
        .map(|(&s, &c)| if c > 0 { s / c as f64 } else { 0.0 })
        .collect();
    let min_v = profile.iter().copied().fold(f64::INFINITY, f64::min);
    let max_v = profile.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mid = min_v + 0.45 * (max_v - min_v);
    let on_bins = profile.iter().filter(|&&v| v >= mid).count();
    let on_m = (on_bins as f64 / nbins as f64) * period_m;
    let off_m = (period_m - on_m).max(0.0);
    (on_m, off_m)
}

fn classify_norma_8_2_ic(period_m: f64, dash_m: f64, duty: f64) -> MarkingKind {
    if (14.5..=20.5).contains(&period_m) && (3.5..=7.0).contains(&dash_m) && duty <= 0.45 {
        MarkingKind::DashedM1_1
    } else if (10.0..14.5).contains(&period_m) && (2.3..=5.6).contains(&dash_m) && duty <= 0.50 {
        MarkingKind::DashedM1_2
    } else if (5.8..10.0).contains(&period_m) && duty < 0.48 {
        MarkingKind::DashedM1_3
    } else if (4.4..=5.8).contains(&period_m) && (3.0..=4.2).contains(&dash_m) {
        MarkingKind::PreavisoM1_9
    } else if (2.6..=3.6).contains(&period_m) && (1.5..=2.5).contains(&dash_m) {
        MarkingKind::PreavisoM1_10
    } else {
        MarkingKind::DashedGeneric
    }
}

/// Confidence, `0..=1`, that a longitudinal detection is really paint on the ground.
///
/// Two independent pieces of evidence have to line up: the paint has to read clearly against the
/// asphalt where it is visible (`contrast_ridge`, the mean local-normalized ridge of the rows that
/// show paint), and the shape of the response has to be one a marking makes (`structure`: paint on
/// almost every row for a continuous line, a clear periodic pattern for a dashed one).
///
/// The scale is fixed on measurements of a real orthophoto of a painted country road, not on a
/// synthetic strip: there a 0.15 m line blurred over two 0.23 m pixels reads a ridge of 0.6-1.0
/// over asphalt whose shadows and patches also reach 0.4-0.9 on single pixels. A real line
/// therefore lands around 0.85-0.95 here and a candidate the detector merely half-liked below
/// 0.7, which is where the painting gate sits.
fn marking_confidence(contrast_ridge: f64, structure: f64) -> f64 {
    (0.35 + 0.45 * (contrast_ridge / 1.10).clamp(0.0, 1.0) + 0.20 * structure.clamp(0.0, 1.0))
        .clamp(0.30, 0.99)
}

fn median_f64(values: &[f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    Some(sorted[sorted.len() / 2])
}

/// Estimates observed paint-to-paint carriageway width when both left and right edge lines exist.
pub fn estimate_observed_paint_width_m(markings: &[DetectedMarking]) -> Option<f64> {
    let left_t = markings
        .iter()
        .filter(|m| m.role == LateralRole::LeftEdge)
        .max_by(|a, b| a.length_m.total_cmp(&b.length_m))
        .map(|m| m.t_center_m)?;
    let right_t = markings
        .iter()
        .filter(|m| m.role == LateralRole::RightEdge)
        .max_by(|a, b| a.length_m.total_cmp(&b.length_m))
        .map(|m| m.t_center_m)?;
    let width = right_t - left_t;
    if width >= 3.0 {
        Some(width)
    } else {
        None
    }
}

/// Runs full marking detection on a single [`StraightenedStrip`].
pub fn detect_markings_on_strip(strip: &StraightenedStrip) -> (MarkingResponseMaps, Vec<DetectedMarking>) {
    let maps = compute_marking_maps(strip);
    let (mut transverse, mask) = detect_transverse_markings(strip, &maps);
    let mut longitudinal = detect_longitudinal_lines(strip, &maps, &mask);
    longitudinal.append(&mut transverse);
    longitudinal.sort_by(|a, b| {
        a.s_start_m
            .total_cmp(&b.s_start_m)
            .then_with(|| a.t_center_m.total_cmp(&b.t_center_m))
    });
    (maps, longitudinal)
}

/// Measures whether the photo shows a longitudinal centre line along `strip`'s central band.
///
/// Returns the fraction of rows in which any column within [`CENTRE_BAND_HALF_M`] of the axis reads
/// as paint. The answer is `None` when the strip is shorter than [`CENTRE_NONE_MIN_LENGTH_M`], when
/// its lateral resolution is too coarse to place the band, or when the strip crosses a transverse
/// marking for most of its length (a crossing paints the band without a centre line being there).
pub fn centre_band_presence(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
) -> Option<f64> {
    let half_w = strip
        .road_half_widths_m
        .iter()
        .map(|&w| f64::from(w))
        .sum::<f64>()
        / strip.rows.max(1) as f64;
    let band_half_m = CENTRE_BAND_HALF_M.max(0.35 * half_w);
    centre_band_presence_at(strip, maps, transverse_mask, 0.0, band_half_m)
}

/// [`centre_band_presence`] measured in a band centred on `band_centre_m` instead of on the axis.
///
/// The axis is where the map puts the road; the band the centre line is actually looked for in can
/// be somewhere else (see [`read_photo_paint`]), and the wear of the paint has to be measured in
/// the same band it was found in, or a line half a metre off the axis reads as almost gone.
fn centre_band_presence_at(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    transverse_mask: &[bool],
    band_centre_m: f64,
    band_half_m: f64,
) -> Option<f64> {
    if strip.rows < 4 || strip.cols < 3 {
        return None;
    }
    if strip.rows as f64 * strip.ds_m < CENTRE_NONE_MIN_LENGTH_M {
        return None;
    }
    if strip.dt_m > 0.60 {
        return None;
    }
    let left = strip.col_at_t(band_centre_m - band_half_m)?;
    let right = strip.col_at_t(band_centre_m + band_half_m)?;
    if right <= left {
        return None;
    }

    let mut considered = 0usize;
    let mut painted = 0usize;
    for r in 0..strip.rows {
        if transverse_mask.get(r).copied().unwrap_or(false) {
            continue;
        }
        considered += 1;
        let on = (left..=right).any(|c| {
            let idx = r * maps.cols + c;
            maps.ridge_long_smooth.get(idx).copied().unwrap_or(0.0) >= CENTRE_PAINT_RIDGE
        });
        if on {
            painted += 1;
        }
    }
    if considered < 4 {
        return None;
    }
    // A strip whose rows are mostly a crossing says nothing about the centre line.
    if (considered as f64) < 0.5 * strip.rows as f64 {
        return None;
    }
    Some(painted as f64 / considered as f64)
}

/// A stretch of route where the aerial photo shows no longitudinal centre line.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CentreLineAbsence {
    /// Distance along the route, in meters.
    pub s_start_m: f64,
    pub s_end_m: f64,
    /// Stretch midpoint in local meters, for the journal.
    pub mid: [f64; 2],
    pub road_name: Option<String>,
    pub highway_kind: String,
}

/// Smallest fraction of a stretch whose photo must actually be present before the central band is
/// read as "no line".
///
/// A strip whose pixels did not arrive is filled with flat grey, and flat grey reads exactly like a
/// clean unpainted lane. Requiring almost the whole stretch to come from real photo tiles is what
/// keeps a failed fetch from deleting a painted centre line.
pub const CENTRE_NONE_MIN_PHOTO_COVERAGE: f64 = 0.90;

/// Finds the stretches of `track` whose central band shows no painted centre line.
///
/// Only two-way `tertiary`/`unclassified` roads are considered: those are the country roads that
/// OSM tags `lanes=2` while the photo shows a single lane-and-a-half surface with no paint along
/// the axis. Each stretch is a full detector window (≥ [`CENTRE_NONE_MIN_LENGTH_M`]), so the answer
/// covers hundreds of meters and not a patch of fresh asphalt. A stretch whose photo is missing for
/// more than [`CENTRE_NONE_MIN_PHOTO_COVERAGE`] of its length is skipped: without the photo there is
/// nothing to see, so nothing is withdrawn.
pub fn detect_centre_line_absence_on_track(
    track: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
    level: u8,
    step_m: Option<f64>,
    stretch_length_m: f64,
    extra_margin_m: f64,
) -> Vec<CentreLineAbsence> {
    let native_mpp = ortho_grid_meters_per_pixel(level, proj.origin_lat());
    let step = step_m.unwrap_or(native_mpp).clamp(0.15, 0.55);
    let stretch_len = stretch_length_m.max(CENTRE_NONE_MIN_LENGTH_M);
    let mut out = Vec::new();
    let mut s0 = 0.0_f64;
    while s0 < track.total_length_m - 1.0 {
        let mut s1 = (s0 + stretch_len).min(track.total_length_m);
        // Do not leave a scrap of window at the end: fold it into the previous one.
        if track.total_length_m - s1 < 35.0 && track.total_length_m - s1 > 0.0 {
            s1 = track.total_length_m;
        }
        let mid = track.sample_at(0.5 * (s0 + s1));
        let edge = graph.edges.get(mid.edge_idx);
        let eligible = matches!(mid.kind, HighwayKind::Tertiary | HighwayKind::Unclassified)
            && edge.is_some_and(|e| !e.oneway);
        if eligible && stretch_photo_coverage(track, proj, sampler, s0, s1) >= CENTRE_NONE_MIN_PHOTO_COVERAGE {
            let strip =
                extract_straightened_strip(track, proj, sampler, s0, s1, step, extra_margin_m);
            let maps = compute_marking_maps(&strip);
            let (_, mask) = detect_transverse_markings(&strip, &maps);
            let absent = centre_band_presence(&strip, &maps, &mask)
                .is_some_and(|presence| presence <= CENTRE_NONE_MAX_RIDGE_FRACTION);
            if absent {
                out.push(CentreLineAbsence {
                    s_start_m: s0,
                    s_end_m: s1,
                    mid: [mid.pos.x, mid.pos.z],
                    road_name: edge.and_then(|e| e.name.clone()),
                    highway_kind: highway_kind_label(mid.kind).to_string(),
                });
            }
        }
        s0 = s1;
    }
    out
}

/// Fraction of the kerb-to-kerb corridor over `[s0, s1]` whose photo pixels actually arrived.
fn stretch_photo_coverage(
    track: &SolvedTrack,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
    s0: f64,
    s1: f64,
) -> f64 {
    let step = 5.0_f64;
    let mut total = 0usize;
    let mut present = 0usize;
    let mut s = s0;
    while s <= s1 {
        let sample = track.sample_at(s);
        let right = sample.tangent.perp();
        let half = f64::from(sample.width_m) * 0.5;
        for t in [-half, 0.0, half] {
            let p = Point2::new(
                sample.pos.x + right.x * t,
                sample.pos.z + right.z * t,
            );
            let (lat, lon) = proj.unproject(p.x, p.z);
            total += 1;
            if sampler.sample_lat_lon(lat, lon).is_some() {
                present += 1;
            }
        }
        s += step;
    }
    if total == 0 {
        0.0
    } else {
        present as f64 / total as f64
    }
}

/// Configuration for route-level detection.
#[derive(Debug, Clone)]
pub struct MarkingDetectorConfig {
    pub level: u8,
    pub step_m: Option<f64>,
    pub extra_margin_m: f64,
    pub stretch_length_m: f64,
    pub max_stretches: Option<usize>,
    pub write_debug_pngs: bool,
}

impl Default for MarkingDetectorConfig {
    fn default() -> Self {
        Self {
            level: 17,
            step_m: None,
            extra_margin_m: DEFAULT_STRIP_MARGIN_M,
            stretch_length_m: DEFAULT_STRETCH_LENGTH_M,
            max_stretches: None,
            write_debug_pngs: false,
        }
    }
}

/// Summary totals across all stretches of a route.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionSummary {
    pub total_longitudinal_m: f64,
    pub meters_by_kind: BTreeMap<String, f64>,
    pub count_by_kind: BTreeMap<String, usize>,
    pub observed_width_stretches: usize,
    pub mean_observed_paint_width_m: Option<f64>,
    pub mean_osm_width_m: f64,
}

/// Per-stretch detection report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StretchReport {
    pub stretch_idx: usize,
    pub s_start_m: f64,
    pub s_end_m: f64,
    pub length_m: f64,
    pub road_name: Option<String>,
    pub highway_kind: String,
    pub osm_width_m: f64,
    pub observed_paint_width_m: Option<f64>,
    pub markings: Vec<DetectedMarking>,
    pub debug_png: Option<String>,
    /// Whether the photo shows no longitudinal centre line along this stretch.
    ///
    /// `Some` only when the stretch is long enough and the central band is clean enough for the
    /// answer to mean something; see [`CENTRE_NONE_MIN_LENGTH_M`] and
    /// [`CENTRE_NONE_MAX_RIDGE_FRACTION`]. `None` leaves the painted centre line as OSM implies.
    #[serde(default)]
    pub centre_line_absent: Option<bool>,
    /// Response the central band shows where the centre line would be drawn.
    #[serde(default)]
    pub centre_band_presence: Option<f64>,
}

/// Complete detection report for one route at one zoom level.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectionReport {
    pub level: u8,
    pub meters_per_pixel: f64,
    pub strip_step_m: f64,
    pub total_length_m: f64,
    pub tiles_total: u32,
    pub tiles_cached: u32,
    pub tiles_low_quality: u32,
    pub tiles_failed: u32,
    pub stretches: Vec<StretchReport>,
    pub summary: DetectionSummary,
}

/// Collects every distinct global tile at `level` touched by the road corridor (`±margin_m`).
pub fn corridor_grid_tiles(
    track: &SolvedTrack,
    proj: &LocalProjection,
    level: u8,
    extra_margin_m: f64,
) -> Vec<OrthoGridTile> {
    let mut set = std::collections::BTreeSet::new();
    let step = 4.0_f64;
    let mut s = 0.0_f64;
    while s <= track.total_length_m {
        let sample = track.sample_at(s);
        let right = sample.tangent.perp();
        let span = f64::from(sample.width_m) * 0.5 + extra_margin_m;
        for &offset in &[-span, 0.0, span] {
            let p = Point2::new(
                sample.pos.x + right.x * offset,
                sample.pos.z + right.z * offset,
            );
            let (lat, lon) = proj.unproject(p.x, p.z);
            set.insert(ortho_grid_tile_at(lat, lon, level));
        }
        s += step;
    }
    set.into_iter().collect()
}

/// Orthophoto zoom level the marking detector reads, the same one the marking CLI defaults to.
///
/// At level 17 a pixel is about 0.5 m: wide enough to place a 0.15 m line, and the level the
/// disk cache already holds for the corridor after a build.
pub const MARKING_LEVEL: u8 = 17;

/// Shortest stretch the aerial photo must show the same paint along before it is painted.
///
/// A country road either carries a centre line for kilometres or does not carry one at all: a few
/// metres of paint at a junction mouth or a resurfaced patch is not a stretch, and the brief asks
/// for at least a hundred.
pub const PHOTO_PAINT_MIN_STRETCH_M: f64 = 100.0;

/// Smallest fraction of a stretch's photo that must actually be present before its paint is read.
///
/// A tile that never arrived is filled with flat grey, which reads exactly like clean asphalt;
/// the brief rejects stretches under 90 % coverage for that reason.
pub const PHOTO_PAINT_MIN_COVERAGE: f64 = 0.90;

/// Smallest confidence a detected centre line needs before the photo is allowed to paint it.
///
/// The detector's confidence scores the ridge strength where the line is visible and the shape the
/// response makes (see [`marking_confidence`]); this is the line between a line the photo shows and
/// a bright patch the detector merely half-liked. It sits below the 0.85-0.95 a clear line reads on
/// a real orthophoto and above the 0.6-0.65 that asphalt texture, a wheel track or a tar seam
/// reaches, so a worn and shadowed-but-real centre line is painted and a clean road stays blank.
pub const PHOTO_PAINT_MIN_CONFIDENCE: f64 = 0.70;

/// Smallest confidence a detected edge line needs before the photo is allowed to paint it.
///
/// An edge line is a much squarer target than a centre line — it runs along the kerb, where
/// nothing else is painted — so the detector scores it a little lower even when it is certain
/// (0.67 on a clean synthetic M-2.6, against 0.99 for the dashed axis). The bar is set just under
/// that, so a solid band at the kerb is still only painted when the photo really shows it.
pub const PHOTO_EDGE_MIN_CONFIDENCE: f64 = 0.60;

/// Smallest fraction of a stretch a centre line has to run along before the stretch is painted with
/// it.
///
/// A stretch is a fixed window of the route and the journal reports one answer for it, so the
/// answer has to be about the stretch and not about a patch inside it. A wheel track, a repaired
/// stub of tarmac or the bright band a low sun leaves read as short runs of "paint": on a real
/// photo they cover a quarter to a third of the window, while the centre lines the road really
/// carries run the whole 150 m.
pub const PHOTO_PAINT_MIN_CENTRE_COVERAGE: f64 = 0.50;

/// Narrowest and widest spacing, in meters, between the two lines that count as a road's edge
/// lines. A two-way carriageway is never narrower than a single narrow lane nor wider than a dual
/// carriageway; a pair of lines outside this window is one line and a wheel track, or a line and
/// something on the verge.
pub const PHOTO_EDGE_MIN_WIDTH_M: f64 = 3.0;
pub const PHOTO_EDGE_MAX_WIDTH_M: f64 = 10.0;

/// What the photo shows along one stretch of a two-way paved road OSM leaves without a paint tag.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhotoCentreLine {
    /// `true` when the centre paint is continuous, `false` when it is dashed.
    pub solid: bool,
    /// `Some(side)` when the photo shows a one-sided overtaking line (a continuous line beside a
    /// dashed one): `side` is `true` when the continuous line is on the left of the forward
    /// direction. `None` for a plain solid or dashed centre line.
    #[serde(default)]
    pub solid_left: Option<bool>,
    /// Confidence of the detection that decided the answer, `0..=1`.
    pub confidence: f64,
    /// Marking class as the detector labelled it (for the journal and the dash pattern).
    pub kind: MarkingKind,
}

/// What the photo shows along one stretch, painted or not.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhotoMarkingEvidence {
    /// Distance along the route, in meters.
    pub s_start_m: f64,
    pub s_end_m: f64,
    pub road_name: Option<String>,
    pub highway_kind: String,
    /// Fraction of the stretch whose photo pixels arrived.
    pub photo_coverage: f64,
    /// The centre paint the photo shows, when it shows one with enough confidence.
    pub centre: Option<PhotoCentreLine>,
    /// Wear level of the centre paint, `0.0` (crisp) .. `1.0` (almost gone), measured from the
    /// paint the photo actually shows. `None` when the stretch was not read or the centre line is
    /// not there to wear.
    #[serde(default)]
    pub centre_wear: Option<f32>,
    /// Whether the photo shows continuous edge lines at both edges of the carriageway.
    pub edges: bool,
    /// Why the stretch was not painted, when it was not.
    pub rejected: Option<String>,
}

/// Reads the centre and edge paint of one straightened strip.
///
/// The answer is `None` for the centre when the strip shows no longitudinal marking near the
/// middle of the carriageway, when the best one does not reach [`PHOTO_PAINT_MIN_CONFIDENCE`], or
/// when it covers less than [`PHOTO_PAINT_MIN_CENTRE_COVERAGE`] of the stretch. A dashed line and a
/// continuous one are told apart by the detector's own classification, so a stretch is painted with
/// the pattern the road really has.
fn read_photo_paint(
    strip: &StraightenedStrip,
    markings: &[DetectedMarking],
) -> (Option<PhotoCentreLine>, bool) {
    let band = centre_band(strip, markings);
    read_photo_paint_in_band(strip, markings, band)
}

/// Where the centre line is looked for on `strip`: `(centre, half-width)` in meters, lateral.
///
/// The strip is straightened about the OSM axis, and that axis can sit half a metre or more off the
/// middle of the carriageway: a way traced on an older flight, or drawn down the middle of a
/// corridor the tarmac does not fill, leaves the centre line out at the edge of a band centred on
/// the axis. Where the photo shows both edge lines their middle is where the centre line is drawn,
/// so the band is placed there; without them there is nothing better than the axis.
fn centre_band(strip: &StraightenedStrip, markings: &[DetectedMarking]) -> (f64, f64) {
    let half_w = strip
        .road_half_widths_m
        .iter()
        .map(|&w| f64::from(w))
        .sum::<f64>()
        / strip.rows.max(1) as f64;
    let edges = edge_pair(strip, markings);
    match edges {
        Some((left, right)) => (
            0.5 * (left.t_center_m + right.t_center_m),
            CENTRE_BAND_FROM_EDGES_M,
        ),
        None => (0.0, CENTRE_BAND_HALF_M.max(0.35 * half_w)),
    }
}

/// The two lines the photo draws at the kerbs of the carriageway, when it shows both.
fn edge_pair<'a>(
    strip: &StraightenedStrip,
    markings: &'a [DetectedMarking],
) -> Option<(&'a DetectedMarking, &'a DetectedMarking)> {
    let half_w = strip
        .road_half_widths_m
        .iter()
        .map(|&w| f64::from(w))
        .sum::<f64>()
        / strip.rows.max(1) as f64;
    // An edge line is paint drawn out at the kerb of the carriageway. Its pattern is not asked
    // here: a dappled edge line under roadside trees is read as a dashed one, and the road either
    // carries a line at each kerb or it does not.
    let edge_by_role = |wanted: LateralRole| {
        markings
            .iter()
            .filter(|m| m.kind.is_longitudinal() && m.role == wanted)
            .filter(|m| m.confidence >= PHOTO_EDGE_MIN_CONFIDENCE)
            .filter(|m| m.t_center_m.abs() >= 0.55 * half_w)
            .max_by(|a, b| a.length_m.total_cmp(&b.length_m))
    };
    let mut left_edge = edge_by_role(LateralRole::LeftEdge);
    let mut right_edge = edge_by_role(LateralRole::RightEdge);

    // The roles come from the map's nominal half-width, and that is exactly what drifts away from
    // the tarmac when the axis does: on a way traced a metre off the middle of the carriageway the
    // near edge line sits inside half the declared width and comes back as a lane divider. When one
    // side carries no edge line by role, the strongest line that leaves a plausible carriageway
    // between it and the other side is the edge line the map mislabelled.
    if left_edge.is_some() != right_edge.is_some() {
        let (known, wanted_left) = match (left_edge, right_edge) {
            (Some(left), None) => (left, false),
            (None, Some(right)) => (right, true),
            _ => unreachable!("one side is missing"),
        };
        let found = markings
            .iter()
            .filter(|m| m.kind.is_longitudinal() && m.confidence >= PHOTO_EDGE_MIN_CONFIDENCE)
            .filter(|m| {
                if wanted_left {
                    m.t_center_m < known.t_center_m
                } else {
                    m.t_center_m > known.t_center_m
                }
            })
            .filter(|m| {
                (PHOTO_EDGE_MIN_WIDTH_M..=PHOTO_EDGE_MAX_WIDTH_M)
                    .contains(&(m.t_center_m - known.t_center_m).abs())
            })
            // The longest run wins, and between runs of the same length the one that leaves the
            // carriageway nearest the axis: with the near edge line sitting in the middle of the
            // paint of a narrow road, the centre line itself is a candidate too, and the pair that
            // straddles the axis is the pair of edge lines.
            .max_by(|a, b| {
                let by_length = a.length_m.total_cmp(&b.length_m);
                if by_length == std::cmp::Ordering::Equal {
                    let mid_a = (0.5 * (a.t_center_m + known.t_center_m)).abs();
                    let mid_b = (0.5 * (b.t_center_m + known.t_center_m)).abs();
                    mid_b.total_cmp(&mid_a)
                } else {
                    by_length
                }
            });
        if wanted_left {
            left_edge = found;
        } else {
            right_edge = found;
        }
    }
    match (left_edge, right_edge) {
        (Some(left), Some(right)) => Some((left, right)),
        _ => None,
    }
}

/// [`read_photo_paint`] with the band the centre line is looked for in already chosen.
fn read_photo_paint_in_band(
    strip: &StraightenedStrip,
    markings: &[DetectedMarking],
    band: (f64, f64),
) -> (Option<PhotoCentreLine>, bool) {
    let stretch_len_m = strip.rows as f64 * strip.ds_m;
    let edges = edge_pair(strip, markings).is_some();
    let (band_centre_m, band_half_m) = band;

    // The centre is whatever longitudinal paint the detector found nearest the middle of the
    // carriageway, as long as it is not an edge line drawn out at the kerb.
    let centre_candidates: Vec<&DetectedMarking> = markings
        .iter()
        .filter(|m| m.kind.is_longitudinal())
        .filter(|m| matches!(
            m.role,
            LateralRole::Center | LateralRole::LaneDivider | LateralRole::LeftEdge | LateralRole::RightEdge
        ))
        .filter(|m| (m.t_center_m - band_centre_m).abs() <= band_half_m)
        .collect();

    let best_centre = centre_candidates
        .iter()
        .copied()
        .max_by(|a, b| a.confidence.total_cmp(&b.confidence))
        .and_then(|m| {
            let solid = matches!(
                m.kind,
                MarkingKind::ContinuousSingle | MarkingKind::ContinuousDouble
            );
            let dashed = m.kind.is_dashed();
            if !(solid || dashed) || m.confidence < PHOTO_PAINT_MIN_CONFIDENCE {
                return None;
            }
            if m.length_m < PHOTO_PAINT_MIN_CENTRE_COVERAGE * stretch_len_m {
                return None;
            }
            Some(PhotoCentreLine {
                solid,
                solid_left: None,
                confidence: m.confidence,
                kind: m.kind,
            })
        });

    // One-sided overtaking line (M-3.x): the detector, when it can resolve the two lines, labels
    // a continuous marking on one half of the centre band and a dashed one on the other half. This
    // is the photograph's say on which side is solid; anything weaker falls back to the plain
    // solid/dashed reading above.
    let one_sided = {
        let nature = |m: &DetectedMarking| {
            if matches!(m.kind, MarkingKind::ContinuousSingle | MarkingKind::ContinuousDouble) {
                Some(true)
            } else if m.kind.is_dashed() {
                Some(false)
            } else {
                None
            }
        };
        let is_left_of_band = |m: &DetectedMarking| m.t_center_m < band_centre_m;
        let pair = |left_solid: bool| {
            let solid_side = centre_candidates.iter().find(|m| {
                nature(m) == Some(true) && (is_left_of_band(m) == left_solid)
            })?;
            let dashed_side = centre_candidates.iter().find(|m| {
                nature(m) == Some(false) && (is_left_of_band(m) != left_solid)
            })?;
            if solid_side.confidence < PHOTO_PAINT_MIN_CONFIDENCE
                || dashed_side.confidence < PHOTO_PAINT_MIN_CONFIDENCE
            {
                return None;
            }
            Some(PhotoCentreLine {
                solid: false,
                solid_left: Some(left_solid),
                confidence: solid_side.confidence.min(dashed_side.confidence),
                kind: solid_side.kind,
            })
        };
        pair(true).or_else(|| pair(false))
    };

    let centre = one_sided.or(best_centre);
    (centre, edges)
}

/// Wear level of the centre paint the photo shows: `1.0 - presence / crisp_presence`, where
/// `crisp_presence` is the central-band presence a fresh line of the same kind shows. A crisp line
/// reads near `0.0`, a half-faded one near `0.5`, and a nearly gone one close to `1.0`.
fn centre_wear_from_strip(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    band: (f64, f64),
    centre: Option<&PhotoCentreLine>,
) -> Option<f32> {
    let centre = centre?;
    let (_, mask) = detect_transverse_markings(strip, maps);
    let presence = centre_band_presence_at(strip, maps, &mask, band.0, band.1)?;
    // A fresh continuous line (and a one-sided line, whose solid half is painted every row) shows
    // paint on every row of the band; a fresh dashed M-1.2 shows it on its ~32 % duty cycle.
    let crisp = if centre.solid || centre.solid_left.is_some() {
        1.0
    } else {
        0.32
    };
    Some(((1.0 - (presence / crisp).clamp(0.0, 1.0)) as f32).clamp(0.0, 1.0))
}

/// Asks the aerial photo what paint a two-way paved road carries where OSM names none.
///
/// `osm_says_paint` answers, for an edge index, whether the map itself already decided the paint
/// of that road: `lanes`/`width` tags, `marking:centre`, `lane_markings`, or a carriageway wide
/// enough that the automatic rule paints it anyway. The detector only reads stretches whose map
/// says nothing, because those are the roads the brief wants the photograph to decide.
///
/// This is the additive half of the marking detector: a stretch is only reported when its photo is
/// complete enough (≥ [`PHOTO_PAINT_MIN_COVERAGE`]), it is long enough
/// (≥ [`PHOTO_PAINT_MIN_STRETCH_M`]) and the paint it shows reaches
/// [`PHOTO_PAINT_MIN_CONFIDENCE`]; everything else is reported with the reason it was rejected,
/// so the journal can say why a road was left blank.
pub fn detect_photo_paint_on_track(
    track: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
    level: u8,
    step_m: Option<f64>,
    stretch_length_m: f64,
    extra_margin_m: f64,
    osm_says_paint: &dyn Fn(usize) -> bool,
) -> Vec<PhotoMarkingEvidence> {
    let native_mpp = ortho_grid_meters_per_pixel(level, proj.origin_lat());
    let step = step_m.unwrap_or(native_mpp).clamp(0.15, 0.55);
    let stretch_len = stretch_length_m.max(PHOTO_PAINT_MIN_STRETCH_M);
    let mut out = Vec::new();
    let mut s0 = 0.0_f64;
    while s0 < track.total_length_m - 1.0 {
        let mut s1 = (s0 + stretch_len).min(track.total_length_m);
        if track.total_length_m - s1 < 35.0 && track.total_length_m - s1 > 0.0 {
            s1 = track.total_length_m;
        }
        let mid = track.sample_at(0.5 * (s0 + s1));
        let edge = graph.edges.get(mid.edge_idx);
        // Only the paved country roads the map leaves undecided: a motorway or a street the map
        // already describes is not the photograph's business.
        let eligible = edge.is_some_and(|e| e.surface == RoadSurfaceType::Asphalt)
            && matches!(
                mid.kind,
                HighwayKind::Secondary
                    | HighwayKind::Tertiary
                    | HighwayKind::Unclassified
                    | HighwayKind::Residential
            )
            && !osm_says_paint(mid.edge_idx);
        if !eligible {
            s0 = s1;
            continue;
        }
        let coverage = stretch_photo_coverage(track, proj, sampler, s0, s1);
        let mut evidence = PhotoMarkingEvidence {
            s_start_m: s0,
            s_end_m: s1,
            road_name: edge.and_then(|e| e.name.clone()),
            highway_kind: highway_kind_label(mid.kind).to_string(),
            photo_coverage: coverage,
            centre: None,
            centre_wear: None,
            edges: false,
            rejected: None,
        };
        if s1 - s0 < PHOTO_PAINT_MIN_STRETCH_M {
            evidence.rejected = Some("tramo demasiado corto".to_string());
        } else if coverage < PHOTO_PAINT_MIN_COVERAGE {
            evidence.rejected = Some("foto incompleta".to_string());
        } else {
            let strip =
                extract_straightened_strip(track, proj, sampler, s0, s1, step, extra_margin_m);
            let (maps, markings) = detect_markings_on_strip(&strip);
            let (centre, edges) = read_photo_paint(&strip, &markings);
            if centre.is_none() && !edges {
                evidence.rejected = Some("sin pintura en la foto".to_string());
            }
            let band = centre_band(&strip, &markings);
            evidence.centre_wear = centre_wear_from_strip(&strip, &maps, band, centre.as_ref());
            evidence.centre = centre;
            evidence.edges = edges;
        }
        out.push(evidence);
        s0 = s1;
    }
    out
}

/// Runs detection across all stretches of `track` using `sampler`, optionally writing debug PNGs
/// under `debug_dir`.
#[allow(clippy::too_many_arguments)]
pub fn detect_markings_on_track(
    track: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
    level: u8,
    grid_fetch: &OrthoGridFetch,
    config: &MarkingDetectorConfig,
    debug_dir: Option<&Path>,
) -> Result<DetectionReport, PipelineError> {
    let native_mpp = ortho_grid_meters_per_pixel(level, proj.origin_lat());
    let step_m = config.step_m.unwrap_or(native_mpp).clamp(0.15, 0.55);
    let stretch_len = config.stretch_length_m.max(30.0);

    let mut stretches = Vec::new();
    let mut s0 = 0.0_f64;
    let mut idx = 0usize;

    if config.write_debug_pngs {
        if let Some(dir) = debug_dir {
            std::fs::create_dir_all(dir)?;
        }
    }

    while s0 < track.total_length_m - 1.0 {
        if let Some(max) = config.max_stretches {
            if idx >= max {
                break;
            }
        }
        let mut s1 = (s0 + stretch_len).min(track.total_length_m);
        if track.total_length_m - s1 < 35.0 && track.total_length_m - s1 > 0.0 {
            s1 = track.total_length_m;
        }

        let strip = extract_straightened_strip(
            track,
            proj,
            sampler,
            s0,
            s1,
            step_m,
            config.extra_margin_m,
        );
        let (maps, markings) = detect_markings_on_strip(&strip);
        let (_, transverse_mask) = detect_transverse_markings(&strip, &maps);
        let centre_band_presence = centre_band_presence(&strip, &maps, &transverse_mask);

        let mid_sample = track.sample_at(0.5 * (s0 + s1));
        let road_name = graph
            .edges
            .get(mid_sample.edge_idx)
            .and_then(|e| e.name.clone());
        let observed_paint_width_m = estimate_observed_paint_width_m(&markings);
        // "No centre line" is only asked of the two-way country roads where the photo can be
        // trusted to decide it: never of a motorway, a primary or a secondary, which always carry
        // one. A clean central band there is a strong answer; a band with paint is not, so it
        // stays `None` and the line is left as OSM implies.
        let centre_line_absent = match (mid_sample.kind, centre_band_presence) {
            (HighwayKind::Tertiary | HighwayKind::Unclassified, Some(presence))
                if presence <= CENTRE_NONE_MAX_RIDGE_FRACTION =>
            {
                Some(true)
            }
            _ => None,
        };

        let debug_png = if config.write_debug_pngs {
            if let Some(dir) = debug_dir {
                let filename = format!("stretch_{idx:03}_z{level}_{:.0}_{:.0}m.png", s0, s1);
                let png_bytes = render_debug_strip_png(&strip, &maps, &markings)?;
                std::fs::write(dir.join(&filename), png_bytes)?;
                Some(filename)
            } else {
                None
            }
        } else {
            None
        };

        stretches.push(StretchReport {
            stretch_idx: idx,
            s_start_m: s0,
            s_end_m: s1,
            length_m: s1 - s0,
            road_name,
            highway_kind: highway_kind_label(mid_sample.kind).to_string(),
            osm_width_m: f64::from(mid_sample.width_m),
            observed_paint_width_m,
            markings,
            debug_png,
            centre_line_absent,
            centre_band_presence,
        });

        idx += 1;
        s0 = s1;
    }

    let summary = summarize_stretches(&stretches);
    Ok(DetectionReport {
        level,
        meters_per_pixel: native_mpp,
        strip_step_m: step_m,
        total_length_m: track.total_length_m,
        tiles_total: grid_fetch.tiles,
        tiles_cached: grid_fetch.cached,
        tiles_low_quality: grid_fetch.low_quality,
        tiles_failed: grid_fetch.failed,
        stretches,
        summary,
    })
}

fn summarize_stretches(stretches: &[StretchReport]) -> DetectionSummary {
    let mut summary = DetectionSummary::default();
    let mut obs_widths = Vec::new();
    let mut osm_w_sum = 0.0_f64;

    for st in stretches {
        osm_w_sum += st.osm_width_m;
        if let Some(w) = st.observed_paint_width_m {
            obs_widths.push(w);
        }
        for m in &st.markings {
            let key = format!("{:?}", m.kind);
            *summary.count_by_kind.entry(key.clone()).or_insert(0) += 1;
            *summary.meters_by_kind.entry(key).or_insert(0.0) += m.length_m;
            if m.kind.is_longitudinal() {
                summary.total_longitudinal_m += m.length_m;
            }
        }
    }
    summary.observed_width_stretches = obs_widths.len();
    if !obs_widths.is_empty() {
        summary.mean_observed_paint_width_m =
            Some(obs_widths.iter().sum::<f64>() / obs_widths.len() as f64);
    }
    if !stretches.is_empty() {
        summary.mean_osm_width_m = osm_w_sum / stretches.len() as f64;
    }
    summary
}

fn highway_kind_label(kind: HighwayKind) -> &'static str {
    match kind {
        HighwayKind::Motorway => "motorway",
        HighwayKind::Primary => "primary",
        HighwayKind::Secondary => "secondary",
        HighwayKind::Tertiary => "tertiary",
        HighwayKind::Residential => "residential",
        HighwayKind::Unclassified => "unclassified",
        HighwayKind::Track => "track",
        HighwayKind::Raceway => "raceway",
        HighwayKind::Footway => "footway",
    }
}

/// Renders a 3-band horizontal debug PNG for one straightened strip:
/// - Top band: original aerial photo strip (`s` left-to-right, `t` top-to-bottom),
/// - Middle band: local-normalized ridge response (green = longitudinal, yellow = transverse),
/// - Bottom band: photo with color-coded detected markings and nominal road edges overlaid.
pub fn render_debug_strip_png(
    strip: &StraightenedStrip,
    maps: &MarkingResponseMaps,
    markings: &[DetectedMarking],
) -> Result<Vec<u8>, PipelineError> {
    let w = strip.rows.max(1);
    let band_h = strip.cols.max(1);
    let scale_y = if band_h < 40 { 2 } else { 1 };
    let scaled_band_h = band_h * scale_y;
    let gap = 3usize;
    let total_h = scaled_band_h * 3 + gap * 2;
    let mut canvas = vec![24_u8; w * total_h * 3];

    let put = |canvas: &mut [u8], x: usize, y: usize, rgb: [u8; 3]| {
        if x < w && y < total_h {
            let idx = (y * w + x) * 3;
            canvas[idx..idx + 3].copy_from_slice(&rgb);
        }
    };

    for r in 0..strip.rows {
        for c in 0..strip.cols {
            let photo = strip.pixel(r, c);
            let rl = (maps.ridge_long_smooth[r * strip.cols + c] * 110.0)
                .round()
                .clamp(0.0, 255.0) as u8;
            let rt = (maps.ridge_trans[r * strip.cols + c] * 110.0)
                .round()
                .clamp(0.0, 255.0) as u8;
            let resp_px = [rt, rl.max(rt / 2), (rl / 4)];

            for sy in 0..scale_y {
                let y0 = c * scale_y + sy;
                put(&mut canvas, r, y0, photo);
                put(&mut canvas, r, scaled_band_h + gap + y0, resp_px);
                put(&mut canvas, r, (scaled_band_h + gap) * 2 + y0, photo);
            }
        }
        // Mark nominal road half-width edges on bottom band.
        let half_w = f64::from(strip.road_half_widths_m[r]);
        for &edge_t in &[-half_w, half_w] {
            if let Some(c) = strip.col_at_t(edge_t) {
                for sy in 0..scale_y {
                    let y = (scaled_band_h + gap) * 2 + c * scale_y + sy;
                    put(&mut canvas, r, y, [70, 70, 90]);
                }
            }
        }
    }

    // Overlay detected markings on bottom band.
    let band3_y0 = (scaled_band_h + gap) * 2;
    for m in markings {
        let color = overlay_color(m.kind);
        let r0 = (((m.s_start_m - strip.s_start_m) / strip.ds_m).floor().max(0.0) as usize)
            .min(strip.rows.saturating_sub(1));
        let r1 = (((m.s_end_m - strip.s_start_m) / strip.ds_m).ceil().max(0.0) as usize)
            .min(strip.rows.saturating_sub(1));
        let c0 = strip
            .col_at_t(m.t_center_m - 0.5 * m.t_span_m)
            .unwrap_or(0);
        let c1 = strip
            .col_at_t(m.t_center_m + 0.5 * m.t_span_m)
            .unwrap_or(strip.cols.saturating_sub(1));
        let (c0, c1) = (c0.min(c1), c0.max(c1));
        for r in r0..=r1 {
            for c in c0..=c1 {
                for sy in 0..scale_y {
                    put(&mut canvas, r, band3_y0 + c * scale_y + sy, color);
                }
            }
        }
    }

    encode_png_rgb(&canvas, w as u32, total_h as u32).map_err(PipelineError::from)
}

fn overlay_color(kind: MarkingKind) -> [u8; 3] {
    match kind {
        MarkingKind::ContinuousSingle => [255, 70, 70],
        MarkingKind::ContinuousDouble => [255, 140, 40],
        MarkingKind::EdgeSolid => [70, 160, 255],
        MarkingKind::DashedM1_1 => [60, 230, 120],
        MarkingKind::DashedM1_2 => [80, 255, 80],
        MarkingKind::DashedM1_3 => [170, 255, 60],
        MarkingKind::PreavisoM1_9 | MarkingKind::PreavisoM1_10 => [50, 240, 240],
        MarkingKind::DashedGeneric => [180, 200, 120],
        MarkingKind::ZebraCrossing => [255, 60, 220],
        MarkingKind::StopLine | MarkingKind::SpeedBump => [255, 240, 50],
    }
}

/// End-to-end runner on real OSM + PNOA data for CLI and inspection tools.
#[allow(clippy::too_many_arguments)]
pub fn run_marking_detection_for_bbox(
    bbox: [f64; 4],
    waypoints: Vec<[f64; 2]>,
    mode: &str,
    online: bool,
    levels: &[u8],
    out_dir: &Path,
    write_debug_pngs: bool,
    max_stretches: Option<usize>,
) -> Result<Vec<DetectionReport>, PipelineError> {
    let mode_spec = match mode.trim().to_ascii_lowercase().as_str() {
        "circuit" | "streetcircuit" | "loop" => TrackModeSpec::StreetCircuit { waypoints },
        _ => TrackModeSpec::RallyStage { waypoints },
    };
    let (_bbox, proj, graph, solved) =
        solve_track_for_markings(bbox, &mode_spec, RouteStyle::Auto, online, None)?;

    std::fs::create_dir_all(out_dir)?;
    let client = pnoa_client_for_markings(online, None);
    let mut reports = Vec::with_capacity(levels.len());

    for &level in levels {
        let tiles = corridor_grid_tiles(&solved, &proj, level, DEFAULT_STRIP_MARGIN_M);
        let (images, fetch) = client.fetch_grid_images_cached(&tiles);
        let sampler = OrthoGridSampler::new(level, images);
        let config = MarkingDetectorConfig {
            level,
            max_stretches,
            write_debug_pngs,
            ..MarkingDetectorConfig::default()
        };
        let debug_sub = out_dir.join(format!("debug_z{level}"));
        let report = detect_markings_on_track(
            &solved,
            &graph,
            &proj,
            &sampler,
            level,
            &fetch,
            &config,
            Some(&debug_sub),
        )?;
        let json_path = out_dir.join(format!("markings_z{level}.json"));
        let json = serde_json::to_string_pretty(&report)
            .map_err(|e| PipelineError::InvalidRequest(format!("JSON serialization error: {e}")))?;
        std::fs::write(json_path, json)?;
        reports.push(report);
    }

    Ok(reports)
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_core_geo::providers::ortho_grid::{
        ortho_grid_tile_at, ortho_grid_tiles_covering, ORTHO_GRID_TILE_PIXELS,
    };
    use terracorsa_road_solver::{
        CenterlineSample, HighwayKind, RoadSurfaceType, SolvedModeKind, SolvedTrack,
    };

    struct FnSampler<F>(F);
    impl<F> PhotoSampler for FnSampler<F>
    where
        F: Fn(f64, f64) -> Option<[u8; 3]>,
    {
        fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
            (self.0)(lat, lon)
        }
    }

    fn straight_track(length_m: f64, width_m: f32) -> SolvedTrack {
        let step = 2.0_f64;
        let count = (length_m / step).ceil() as usize + 1;
        let centerline = (0..count)
            .map(|i| {
                let s = (i as f64 * step).min(length_m);
                CenterlineSample {
                    pos: Point2::new(s, 0.0),
                    tangent: Point2::new(1.0, 0.0),
                    distance_m: s,
                    width_m,
                    surface: RoadSurfaceType::Asphalt,
                    kind: HighwayKind::Primary,
                    curvature: 0.0,
                    is_raceway: false,
                    edge_idx: 0,
                }
            })
            .collect();
        SolvedTrack {
            mode: SolvedModeKind::RallyStage,
            centerline,
            total_length_m: length_m,
            is_closed_loop: false,
            route_steps: Vec::new(),
            uturns: Vec::new(),
            waypoint_choices: Vec::new(),
            doubled_back: Vec::new(),
            detours: Vec::new(),
            side_road_exits: Vec::new(),
            timing_gates: Vec::new(),
            spawn_slots: Vec::new(),
            kerb_zones: Vec::new(),
        }
    }

    fn det_noise(r: usize, c: usize) -> f64 {
        let mut x = (r as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ (c as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 30;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 27;
        ((x & 0xFFFF) as f64 / 65535.0 - 0.5) * 16.0
    }

    fn synthetic_strip(
        length_m: f64,
        step_m: f64,
        road_width_m: f32,
        paint_fn: impl Fn(f64, f64) -> Option<[u8; 3]>,
    ) -> StraightenedStrip {
        let rows = (length_m / step_m).round() as usize;
        let half_cols = ((f64::from(road_width_m) * 0.5 + 2.0) / step_m).ceil() as usize;
        let cols = half_cols * 2 + 1;
        let mut rgb = vec![0_u8; rows * cols * 3];
        for r in 0..rows {
            let s = r as f64 * step_m;
            for c in 0..cols {
                let t = (c as f64 - half_cols as f64) * step_m;
                let base_asphalt = (92.0 + det_noise(r, c)).clamp(30.0, 240.0);
                let px = paint_fn(s, t).unwrap_or([
                    base_asphalt as u8,
                    base_asphalt as u8,
                    (base_asphalt + 2.0).min(255.0) as u8,
                ]);
                let dst = (r * cols + c) * 3;
                rgb[dst..dst + 3].copy_from_slice(&px);
            }
        }
        StraightenedStrip {
            s_start_m: 0.0,
            ds_m: step_m,
            dt_m: step_m,
            t_half_m: half_cols as f64 * step_m,
            rows,
            cols,
            rgb,
            road_half_widths_m: vec![road_width_m * 0.5; rows],
            curvatures: vec![0.0; rows],
            edge_indices: vec![0; rows],
        }
    }

    fn paint_m12_and_edges(s: f64, t: f64, dt_m: f64) -> Option<[u8; 3]> {
        let half_px = 0.5 * dt_m;
        // Center M-1.2: 4.0 m dash / 8.5 m gap (period 12.5 m), 0.15 m wide.
        let phase = s.rem_euclid(12.5);
        let center_cov = if phase < 4.0 {
            let overlap = (t + half_px).min(0.075) - (t - half_px).max(-0.075);
            (overlap / dt_m).clamp(0.0, 1.0)
        } else {
            0.0
        };
        // Continuous edge lines at t = ±3.25 m, 0.12 m wide.
        let mut edge_cov = 0.0_f64;
        for &edge_t in &[-3.25_f64, 3.25_f64] {
            let overlap = (t + half_px).min(edge_t + 0.06) - (t - half_px).max(edge_t - 0.06);
            edge_cov = edge_cov.max((overlap / dt_m).clamp(0.0, 1.0));
        }
        let cov = center_cov.max(edge_cov);
        if cov > 0.0 {
            let v = (92.0 * (1.0 - cov) + 225.0 * cov).round() as u8;
            Some([v, v, v])
        } else {
            None
        }
    }

    #[test]
    fn detects_synthetic_m12_dashed_and_continuous_edges_with_period_and_dash() {
        let step_m = 0.225;
        let strip = synthetic_strip(160.0, step_m, 7.0, |s, t| {
            paint_m12_and_edges(s, t, step_m)
        });
        let (_maps, markings) = detect_markings_on_strip(&strip);

        let center = markings
            .iter()
            .find(|m| m.role == LateralRole::Center)
            .expect("center M-1.2 dashed line must be detected");
        assert_eq!(
            center.kind,
            MarkingKind::DashedM1_2,
            "expected M-1.2, got {center:?}"
        );
        let period = center.period_m.expect("period_m");
        let dash = center.dash_m.expect("dash_m");
        assert!(
            (period - 12.5).abs() <= 0.75,
            "expected period ~12.5 m (±0.75 m), got {period:.2}"
        );
        assert!(
            (dash - 4.0).abs() <= 0.65,
            "expected dash ~4.0 m (±0.65 m), got {dash:.2}"
        );

        let left_edge = markings
            .iter()
            .find(|m| m.role == LateralRole::LeftEdge)
            .expect("left continuous edge must be detected");
        assert_eq!(left_edge.kind, MarkingKind::EdgeSolid);
        let right_edge = markings
            .iter()
            .find(|m| m.role == LateralRole::RightEdge)
            .expect("right continuous edge must be detected");
        assert_eq!(right_edge.kind, MarkingKind::EdgeSolid);
    }

    #[test]
    fn crossing_shadow_and_bright_patch_do_not_break_or_spoof_detection() {
        let step_m = 0.225;
        let strip = synthetic_strip(160.0, step_m, 7.0, |s, t| {
            let mut px = paint_m12_and_edges(s, t, step_m).unwrap_or([92, 92, 94]);
            // Diagonal crossing shadow between s = 45..68 m: cuts brightness to 42%.
            let shadow_s0 = 45.0 + 0.4 * t;
            let shadow_s1 = 68.0 + 0.4 * t;
            if s >= shadow_s0 && s <= shadow_s1 {
                px = [
                    (f64::from(px[0]) * 0.42) as u8,
                    (f64::from(px[1]) * 0.42) as u8,
                    (f64::from(px[2]) * 0.42) as u8,
                ];
            }
            // Large bright concrete repair patch (2.6 m wide x 6 m long) in right lane.
            if (95.0..=101.0).contains(&s) && (0.6..=3.1).contains(&t) {
                px = [212, 210, 204];
            }
            Some(px)
        });
        let (_maps, markings) = detect_markings_on_strip(&strip);

        let center = markings
            .iter()
            .find(|m| m.role == LateralRole::Center)
            .expect("M-1.2 must still be detected across the shadow");
        assert_eq!(center.kind, MarkingKind::DashedM1_2);

        // No fake longitudinal lane divider or stop line inside the bright patch t in [0.6, 3.1].
        let false_lane = markings
            .iter()
            .any(|m| m.role == LateralRole::LaneDivider && (0.6..=3.0).contains(&m.t_center_m));
        assert!(!false_lane, "bright patch must not be detected as a line: {markings:?}");
        let false_stop = markings
            .iter()
            .any(|m| matches!(m.kind, MarkingKind::StopLine | MarkingKind::SpeedBump));
        assert!(
            !false_stop,
            "large bright patch must not spoof a transverse marking: {markings:?}"
        );
    }

    #[test]
    fn detects_synthetic_zebra_crossing_as_transverse() {
        let step_m = 0.225;
        let strip = synthetic_strip(80.0, step_m, 7.0, |s, t| {
            // Zebra crossing at s in [32.0, 35.6], bars 0.5 m wide every 1.0 m across [-3.2, +3.2].
            if (32.0..=35.6).contains(&s) && t.abs() <= 3.2 {
                let bar_phase = (t + 3.25).rem_euclid(1.0);
                if bar_phase < 0.5 {
                    return Some([225, 225, 225]);
                }
            }
            None
        });
        let (_maps, markings) = detect_markings_on_strip(&strip);

        let zebra = markings
            .iter()
            .find(|m| m.kind == MarkingKind::ZebraCrossing)
            .expect("zebra crossing must be detected");
        assert_eq!(zebra.role, LateralRole::Transverse);
        assert!(
            (zebra.s_start_m - 32.0).abs() <= 0.6 && (zebra.s_end_m - 35.6).abs() <= 0.6,
            "zebra s range mismatch: {zebra:?}"
        );
    }

    #[test]
    fn curved_road_straightens_constant_offset_line_into_straight_column() {
        let proj = LocalProjection::new(40.19, -5.55).unwrap();
        let radius = 80.0_f64;
        let arc_len = 120.0_f64;
        let step = 1.0_f64;
        let count = (arc_len / step) as usize + 1;
        let mut centerline = Vec::with_capacity(count);
        for i in 0..count {
            let s = i as f64 * step;
            let theta = s / radius;
            let pos = Point2::new(radius * theta.sin(), radius * (1.0 - theta.cos()));
            let tangent = Point2::new(theta.cos(), theta.sin()).normalized();
            centerline.push(CenterlineSample {
                pos,
                tangent,
                distance_m: s,
                width_m: 7.0,
                surface: RoadSurfaceType::Asphalt,
                kind: HighwayKind::Primary,
                curvature: 1.0 / radius,
                is_raceway: false,
                edge_idx: 0,
            });
        }
        let track = SolvedTrack {
            mode: SolvedModeKind::RallyStage,
            centerline,
            total_length_m: arc_len,
            is_closed_loop: false,
            route_steps: Vec::new(),
            uturns: Vec::new(),
            waypoint_choices: Vec::new(),
            doubled_back: Vec::new(),
            detours: Vec::new(),
            side_road_exits: Vec::new(),
            timing_gates: Vec::new(),
            spawn_slots: Vec::new(),
            kerb_zones: Vec::new(),
        };

        // Paint a continuous white line at constant lateral offset t = +2.80 m in world coords.
        let target_t = 2.80_f64;
        let sampler = FnSampler(|lat, lon| {
            let [wx, wz] = proj.project(lat, lon);
            // Distance from circle center (0, radius): road centerline is at r = radius,
            // tangent.perp() = (-sin theta, cos theta) points INWARD toward circle center!
            // At (s=0): pos=(0,0), tangent=(1,0), right=(0,1) -> circle center is at (0, +radius).
            // So point at offset t along right has distance (radius - t) from (0, radius).
            let dist_to_center = wx.hypot(wz - radius);
            let t_world = radius - dist_to_center;
            if (t_world - target_t).abs() <= 0.14 {
                Some([230, 230, 230])
            } else {
                Some([85, 85, 88])
            }
        });

        let step_m = 0.225;
        let strip = extract_straightened_strip(&track, &proj, &sampler, 0.0, arc_len, step_m, 2.0);
        let (_maps, markings) = detect_markings_on_strip(&strip);

        // Check row-by-row brightest column falls right at target_t with near-zero scatter.
        let mut peak_ts = Vec::with_capacity(strip.rows);
        for r in 0..strip.rows {
            let best_c = (0..strip.cols)
                .max_by_key(|&c| strip.pixel(r, c)[0])
                .unwrap();
            peak_ts.push(strip.t_at_col(best_c));
        }
        let mean_t = peak_ts.iter().sum::<f64>() / peak_ts.len() as f64;
        let max_dev = peak_ts
            .iter()
            .map(|&t| (t - mean_t).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            (mean_t - target_t).abs() <= step_m && max_dev <= step_m + 1e-6,
            "curved line must straighten into a single column: mean_t={mean_t:.3}, max_dev={max_dev:.3}"
        );

        let detected = markings
            .iter()
            .find(|m| m.role == LateralRole::RightEdge)
            .expect("curved edge line must be detected after straightening");
        assert_eq!(detected.kind, MarkingKind::EdgeSolid);
        assert!((detected.t_center_m - target_t).abs() <= 0.30);
    }

    #[test]
    fn ortho_grid_sampler_and_debug_png_roundtrip_work_offline() {
        let proj = LocalProjection::new(40.19, -5.55).unwrap();
        let track = straight_track(60.0, 6.5);
        let level = 17_u8;
        let tiles = corridor_grid_tiles(&track, &proj, level, 2.0);
        assert!(!tiles.is_empty());

        let bbox = tiles[0].bbox().unwrap();
        let covering = ortho_grid_tiles_covering(&bbox, level);
        assert!(covering.contains(&tiles[0]));

        let images: Vec<OrthoGridImage> = tiles
            .iter()
            .map(|&tile| {
                let tb = tile.bbox().unwrap();
                let side = ORTHO_GRID_TILE_PIXELS;
                let mut rgb = vec![90_u8; (side * side * 3) as usize];
                for y in 0..side {
                    let lat = tb.max_lat
                        - (f64::from(y) + 0.5) / f64::from(side) * (tb.max_lat - tb.min_lat);
                    for x in 0..side {
                        let lon = tb.min_lon
                            + (f64::from(x) + 0.5) / f64::from(side) * (tb.max_lon - tb.min_lon);
                        let [_wx, wz] = proj.project(lat, lon);
                        if wz.abs() <= 0.18 {
                            let idx = ((y * side + x) * 3) as usize;
                            rgb[idx..idx + 3].copy_from_slice(&[225, 225, 225]);
                        }
                    }
                }
                OrthoGridImage {
                    tile,
                    width: side,
                    height: side,
                    rgb,
                }
            })
            .collect();

        let sampler = OrthoGridSampler::new(level, images);
        let strip = extract_straightened_strip(&track, &proj, &sampler, 0.0, 60.0, 0.25, 2.0);
        let (maps, markings) = detect_markings_on_strip(&strip);
        assert!(
            markings.iter().any(|m| m.role == LateralRole::Center),
            "center line painted on synthetic OrthoGridImage must be detected"
        );
        let png = render_debug_strip_png(&strip, &maps, &markings).unwrap();
        assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
        let _ = ortho_grid_tile_at(40.19, -5.55, level);
    }

    #[test]
    fn detects_preaviso_and_stopline_while_rejecting_tree_shadow_gaps_and_slotted_curbs() {
        let step_m = 0.225;
        let strip = synthetic_strip(140.0, step_m, 7.0, |s, t| {
            let half_px = 0.5 * step_m;
            // Center Preaviso M-1.9: 3.5 m dash / 1.5 m gap (period 5.0 m) for s in 0..110 m.
            if s <= 110.0 {
                let phase = s.rem_euclid(5.0);
                if phase < 3.5 {
                    let overlap = (t + half_px).min(0.08) - (t - half_px).max(-0.08);
                    if overlap > 0.0 {
                        let cov = (overlap / step_m).clamp(0.0, 1.0);
                        let v = (92.0 * (1.0 - cov) + 225.0 * cov).round() as u8;
                        return Some([v, v, v]);
                    }
                }
            }
            // Genuine painted stop line at s in [114.0, 114.5] across right lane (t in 0.2..3.3).
            if (114.0..=114.5).contains(&s) && (0.2..=3.3).contains(&t) {
                return Some([225, 225, 225]);
            }
            // Tree shadows on both sides of a normal sunlit asphalt strip at s in [125..134]
            // (normal sunlit asphalt gap at 128.5..129.6 must NOT trigger StopLine).
            if ((125.0..=128.5).contains(&s) || (129.6..=134.0).contains(&s)) && t.abs() <= 3.5 {
                return Some([45, 48, 44]);
            }
            // Slotted concrete drainage curb along left edge (t in -3.45..-3.15): bright blocks
            // separated by dark joints every 1.2 m must NOT be flagged as painted edge line.
            if (-3.45..=-3.15).contains(&t) {
                let block_phase = s.rem_euclid(1.2);
                if block_phase < 0.7 {
                    return Some([195, 195, 190]);
                } else {
                    return Some([60, 60, 58]);
                }
            }
            None
        });
        let (_maps, markings) = detect_markings_on_strip(&strip);

        let preaviso = markings
            .iter()
            .find(|m| m.role == LateralRole::Center && m.kind == MarkingKind::PreavisoM1_9)
            .expect("Preaviso M-1.9 must be detected");
        assert!(
            (preaviso.period_m.unwrap_or(0.0) - 5.0).abs() <= 0.6,
            "expected ~5.0 m period, got {:?}",
            preaviso.period_m
        );

        let stops: Vec<_> = markings
            .iter()
            .filter(|m| m.kind == MarkingKind::StopLine)
            .collect();
        assert_eq!(
            stops.len(),
            1,
            "expected exactly 1 real stop line (no tree-shadow gap false positives): {stops:?}"
        );
        assert!((stops[0].s_start_m - 114.0).abs() <= 0.5);

        let left_edge_fp = markings
            .iter()
            .any(|m| m.role == LateralRole::LeftEdge);
        assert!(
            !left_edge_fp,
            "slotted concrete curb must not be detected as an edge line: {markings:?}"
        );
    }

    #[test]
    fn a_plain_road_reads_as_having_no_centre_line_and_a_painted_one_does_not() {
        // Un camino del llano, asfaltado y sin una sola marca en el eje: la banda central está
        // limpia y la foto responde que no hay línea, que es lo que apaga la línea de OSM.
        let step_m = 0.225;
        let bare = synthetic_strip(200.0, step_m, 6.0, |_s, _t| None);
        let maps = compute_marking_maps(&bare);
        let (_, mask) = detect_transverse_markings(&bare, &maps);
        let presence = centre_band_presence(&bare, &maps, &mask)
            .expect("200 m of clean asphalt has to answer");
        assert!(
            presence <= CENTRE_NONE_MAX_RIDGE_FRACTION,
            "una carretera sin marcas da {presence:.2} de banda central"
        );

        // Y con la M-1.2 pintada en el eje la banda sí tiene pintura: la respuesta no autoriza
        // a borrar nada.
        let painted = synthetic_strip(200.0, step_m, 7.0, |s, t| {
            paint_m12_and_edges(s, t, step_m)
        });
        let maps = compute_marking_maps(&painted);
        let (_, mask) = detect_transverse_markings(&painted, &maps);
        let presence = centre_band_presence(&painted, &maps, &mask)
            .expect("200 m de asfalto pintado también tiene que responder");
        assert!(
            presence > CENTRE_NONE_MAX_RIDGE_FRACTION,
            "la línea pintada deja la banda central en {presence:.2}, por debajo del corte"
        );
    }

    #[test]
    fn a_short_stretch_never_answers_that_there_is_no_centre_line() {
        // Un claro de 100 m (una boca de cruce, un remiendo de asfalto) no demuestra que la
        // carretera vaya sin línea: por corto, la foto no opina.
        let step_m = 0.225;
        let bare = synthetic_strip(100.0, step_m, 6.0, |_s, _t| None);
        let maps = compute_marking_maps(&bare);
        let (_, mask) = detect_transverse_markings(&bare, &maps);
        assert!(
            centre_band_presence(&bare, &maps, &mask).is_none(),
            "un tramo de 100 m no llega al mínimo de {CENTRE_NONE_MIN_LENGTH_M} m"
        );
    }

    /// A strip painted with the M-1.2 centre line and both edge lines, plus clean asphalt.
    fn painted_strip(length_m: f64, step_m: f64, width_m: f32) -> StraightenedStrip {
        synthetic_strip(length_m, step_m, width_m, |s, t| {
            paint_m12_and_edges(s, t, step_m)
        })
    }

    #[test]
    fn the_photo_shows_the_dashed_centre_line_and_both_edge_lines() {
        // Una carretera sin etiquetas de OSM pero con la M-1.2 y los bordes pintados: el detector
        // tiene que devolver el eje discontinuo y las dos líneas de borde, que es lo que el brief
        // pide pintar cuando el mapa no dice nada.
        let step_m = 0.225;
        let strip = painted_strip(160.0, step_m, 7.0);
        let (_, markings) = detect_markings_on_strip(&strip);
        let (centre, edges) = super::read_photo_paint(&strip, &markings);
        let centre = centre.expect("la foto muestra el eje discontinuo");
        assert!(!centre.solid, "la M-1.2 es discontinua, no continua");
        assert!(
            centre.confidence >= super::PHOTO_PAINT_MIN_CONFIDENCE,
            "confianza {:.2} por debajo del corte",
            centre.confidence
        );
        assert!(edges, "las dos líneas de borde también están pintadas");
    }

    #[test]
    fn a_plain_road_has_no_paint_for_the_photo_to_add() {
        // Asfalto limpio, sin una sola marca: no hay nada que pintar y el brief prohíbe inventarlo.
        let step_m = 0.225;
        let bare = synthetic_strip(160.0, step_m, 6.0, |_s, _t| None);
        let (_, markings) = detect_markings_on_strip(&bare);
        let (centre, edges) = super::read_photo_paint(&bare, &markings);
        assert!(centre.is_none(), "un camino limpio no tiene eje en la foto");
        assert!(!edges, "un camino limpio no tiene bordes pintados");
    }

    #[test]
    fn a_continuous_centre_line_is_read_as_solid() {
        // El brief pide distinguir continua de discontinua: una M-2.2 continua tiene que salir
        // como `solid` para que se pinte el trazo continuo y no el discontinuo.
        let step_m = 0.225;
        let strip = synthetic_strip(160.0, step_m, 7.0, |_s, t| {
            let half_px = 0.5 * step_m;
            let overlap = (t + half_px).min(0.075) - (t - half_px).max(-0.075);
            let cov = (overlap / step_m).clamp(0.0, 1.0);
            if cov > 0.0 {
                let v = (92.0 * (1.0 - cov) + 225.0 * cov).round() as u8;
                Some([v, v, v])
            } else {
                None
            }
        });
        let (_, markings) = detect_markings_on_strip(&strip);
        let (centre, _) = super::read_photo_paint(&strip, &markings);
        let centre = centre.expect("una continua tiene que leerse");
        assert!(centre.solid, "una línea continua no puede leerse como discontinua");
    }

    #[test]
    fn a_one_sided_centre_line_reads_the_correct_solid_side() {
        // M-3.x: una continua adosada a una discontinua. El detector tiene que devolver `solid_left`
        // con el lado correcto para que la malla pinte la continua en el sentido que prohíbe el
        // adelantamiento.
        let strip = synthetic_strip(200.0, 0.225, 7.0, |_s, _t| None);
        let mark = |kind: MarkingKind, t: f64| DetectedMarking {
            kind,
            role: LateralRole::Center,
            s_start_m: 0.0,
            s_end_m: 200.0,
            length_m: 200.0,
            t_center_m: t,
            t_span_m: 0.15,
            confidence: 0.99,
            period_m: None,
            dash_m: None,
            gap_m: None,
            duty_cycle: None,
        };

        // Continua a la izquierda, discontinua a la derecha.
        let left_solid = vec![
            mark(MarkingKind::ContinuousSingle, -0.15),
            mark(MarkingKind::DashedM1_2, 0.15),
        ];
        let (centre, _) = super::read_photo_paint(&strip, &left_solid);
        let left = centre.expect("línea unilateral");
        assert_eq!(
            left.solid_left,
            Some(true),
            "continua a la izquierda -> solid_left=true: {left:?}"
        );

        // Continua a la derecha, discontinua a la izquierda.
        let right_solid = vec![
            mark(MarkingKind::DashedM1_2, -0.15),
            mark(MarkingKind::ContinuousSingle, 0.15),
        ];
        let (centre, _) = super::read_photo_paint(&strip, &right_solid);
        let right = centre.expect("línea unilateral");
        assert_eq!(
            right.solid_left,
            Some(false),
            "continua a la derecha -> solid_left=false: {right:?}"
        );
    }

    /// Fraction of the pixel spanning `t ± step/2` that a line of `width_m` centred at
    /// `t_center_m` covers.
    fn line_coverage(t: f64, step_m: f64, t_center_m: f64, width_m: f64) -> f64 {
        let half_px = 0.5 * step_m;
        let half_line = 0.5 * width_m;
        let overlap =
            (t + half_px).min(t_center_m + half_line) - (t - half_px).max(t_center_m - half_line);
        (overlap / step_m).clamp(0.0, 1.0)
    }

    /// A strip that reads like an orthophoto of a road instead of like drawn geometry: asphalt of
    /// the given brightness with sensor noise, the paint `paint` says each pixel carries mixed into
    /// it, and the shade `paint` reports multiplied over the result.
    ///
    /// The mixing is the point. At 0.5 m/px a 0.15 m line covers under a third of the pixel, so the
    /// pixel lifts by a fraction of the paint's brightness: a photograph of a painted road at
    /// coarse resolution is faint, and a detector that only finds paint drawn as pure white finds
    /// nothing on it.
    fn orthophoto_strip(
        length_m: f64,
        step_m: f64,
        road_width_m: f32,
        asphalt: f64,
        noise: f64,
        paint: impl Fn(f64, f64) -> (f64, f64),
    ) -> StraightenedStrip {
        const PAINT_LUMA: f64 = 232.0;
        let rows = (length_m / step_m).round() as usize;
        let half_cols = ((f64::from(road_width_m) * 0.5 + 2.0) / step_m).ceil() as usize;
        let cols = half_cols * 2 + 1;
        let mut rgb = vec![0_u8; rows * cols * 3];
        for r in 0..rows {
            let s = r as f64 * step_m;
            for c in 0..cols {
                let t = (c as f64 - half_cols as f64) * step_m;
                let (coverage, shade) = paint(s, t);
                let coverage = coverage.clamp(0.0, 1.0);
                let base = asphalt + noise * det_noise(r, c) / 8.0;
                let luma = (base * (1.0 - coverage) + PAINT_LUMA * coverage) * shade;
                let v = luma.round().clamp(0.0, 255.0) as u8;
                let dst = (r * cols + c) * 3;
                rgb[dst..dst + 3].copy_from_slice(&[v, v, v]);
            }
        }
        StraightenedStrip {
            s_start_m: 0.0,
            ds_m: step_m,
            dt_m: step_m,
            t_half_m: half_cols as f64 * step_m,
            rows,
            cols,
            rgb,
            road_half_widths_m: vec![road_width_m * 0.5; rows],
            curvatures: vec![0.0; rows],
            edge_indices: vec![0; rows],
        }
    }

    /// Centre paint of a road in a photograph: none, a worn M-1.2 dash, or a continuous line.
    #[derive(Clone, Copy)]
    enum CentrePaint {
        None,
        Dashed(f64),
        Solid,
    }

    /// Paint of a two-way road with white edge lines and the given centre paint, `offset_m`
    /// between the map axis (t = 0) and the middle of the tarmac, crossed by shade (`shade` is the
    /// darkening factor, `1.0` in the sun).
    fn two_way_photo(
        s: f64,
        t: f64,
        step_m: f64,
        offset_m: f64,
        shade: f64,
        centre: CentrePaint,
    ) -> (f64, f64) {
        let mut coverage = line_coverage(t, step_m, offset_m - 3.20, 0.12);
        coverage = coverage.max(line_coverage(t, step_m, offset_m + 3.20, 0.12));
        match centre {
            CentrePaint::None => {}
            CentrePaint::Solid => {
                coverage = coverage.max(line_coverage(t, step_m, offset_m, 0.15));
            }
            CentrePaint::Dashed(keep) => {
                if s.rem_euclid(12.5) < 4.0 {
                    coverage = coverage.max(line_coverage(t, step_m, offset_m, 0.15) * keep);
                }
            }
        }
        (coverage, shade)
    }

    #[test]
    fn a_worn_dashed_centre_and_solid_edges_are_found_at_three_resolutions() {
        // La foto de una carretera secundaria pintada, a tres resoluciones reales de vuelo
        // (0,15 / 0,25 / 0,5 m por píxel): eje discontinuo M-1.2 desgastado y líneas de borde
        // continuas. A cada resolución el detector tiene que devolver las tres líneas, y el
        // contrato de la foto tiene que aceptar el eje discontinuo y los dos bordes.
        for &step_m in &[0.15_f64, 0.25, 0.50] {
            let strip = orthophoto_strip(200.0, step_m, 6.5, 100.0, 3.0, |s, t| {
                two_way_photo(s, t, step_m, 0.0, 1.0, CentrePaint::Dashed(0.85))
            });
            let (_, markings) = detect_markings_on_strip(&strip);
            let (centre, edges) = super::read_photo_paint(&strip, &markings);
            let centre = centre.unwrap_or_else(|| {
                panic!("a {step_m:.2} m/px el eje discontinuo tiene que encontrarse: {markings:?}")
            });
            assert!(
                !centre.solid,
                "a {step_m:.2} m/px la M-1.2 no puede leerse como continua: {markings:?}"
            );
            assert!(
                centre.confidence >= super::PHOTO_PAINT_MIN_CONFIDENCE,
                "a {step_m:.2} m/px la confianza {:.2} no llega al corte",
                centre.confidence
            );
            assert!(
                edges,
                "a {step_m:.2} m/px las dos líneas de borde tienen que encontrarse: {markings:?}"
            );
        }
    }

    #[test]
    fn a_bare_road_stays_unpainted_at_three_resolutions() {
        // El mismo asfalto y el mismo ruido, sin una sola marca: nada que pintar. Es el lado
        // conservador del detector, y tiene que aguantar en las tres resoluciones.
        for &step_m in &[0.15_f64, 0.25, 0.50] {
            let strip = orthophoto_strip(200.0, step_m, 6.5, 100.0, 3.0, |_s, _t| (0.0, 1.0));
            let (maps, markings) = detect_markings_on_strip(&strip);
            let (centre, edges) = super::read_photo_paint(&strip, &markings);
            assert!(
                centre.is_none(),
                "a {step_m:.2} m/px un camino limpio no tiene eje: {markings:?}"
            );
            assert!(
                !edges,
                "a {step_m:.2} m/px un camino limpio no tiene bordes: {markings:?}"
            );
            let (_, mask) = detect_transverse_markings(&strip, &maps);
            let presence = centre_band_presence(&strip, &maps, &mask)
                .expect("200 m de asfalto limpio tienen que responder");
            assert!(
                presence <= CENTRE_NONE_MAX_RIDGE_FRACTION,
                "a {step_m:.2} m/px el asfalto limpio da {presence:.2} de banda central"
            );
        }
    }

    #[test]
    fn an_edge_line_under_a_row_of_trees_is_still_an_edge_line() {
        // Las copas de una fila de árboles cruzan la calzada en franjas de sombra cada pocos
        // metros: la línea de borde desaparece y reaparece, y la respuesta transversal se dispara
        // en cada borde de sombra. Eso no convierte la línea en una regola de hormigón: el borde
        // sigue estando y la foto lo tiene que leer.
        let step_m = 0.225;
        let strip = orthophoto_strip(200.0, step_m, 6.5, 100.0, 3.0, |s, t| {
            let shade = if s.rem_euclid(3.0) < 1.5 { 0.55 } else { 1.0 };
            two_way_photo(s, t, step_m, 0.0, shade, CentrePaint::None)
        });
        let (_, markings) = detect_markings_on_strip(&strip);
        let (_, edges) = super::read_photo_paint(&strip, &markings);
        assert!(
            edges,
            "la sombra de los árboles no borra las líneas de borde: {markings:?}"
        );
        let left = markings
            .iter()
            .any(|m| m.role == LateralRole::LeftEdge && m.kind == MarkingKind::EdgeSolid);
        let right = markings
            .iter()
            .any(|m| m.role == LateralRole::RightEdge && m.kind == MarkingKind::EdgeSolid);
        assert!(left && right, "faltan los dos bordes: {markings:?}");
    }

    #[test]
    fn edge_lines_outside_the_width_the_map_declares_are_still_found() {
        // El mapa declara 5 m de anchura y el firme mide 6,2: las dos líneas de borde caen fuera de
        // media anchura declarada, y una búsqueda que se fía del ancho del mapa se queda dentro del
        // carril y no ve ningún borde.
        let step_m = 0.25;
        let strip = orthophoto_strip(200.0, step_m, 5.0, 100.0, 3.0, |s, t| {
            let mut coverage = line_coverage(t, step_m, -3.10, 0.12);
            coverage = coverage.max(line_coverage(t, step_m, 3.10, 0.12));
            let _ = s;
            (coverage, 1.0)
        });
        let (_, markings) = detect_markings_on_strip(&strip);
        let (_, edges) = super::read_photo_paint(&strip, &markings);
        assert!(
            edges,
            "los bordes a 3,1 m de un eje de 5 m declarados tienen que encontrarse: {markings:?}"
        );
    }

    #[test]
    fn the_centre_line_is_measured_from_the_middle_of_the_edge_lines() {
        // El eje de OSM puede ir más de un metro a un lado del centro del firme, y entonces la
        // línea central cae fuera de una banda centrada en el eje. La foto no deja de mostrarla:
        // hay que buscarla en el centro que marcan las dos líneas de borde.
        let strip = synthetic_strip(200.0, 0.225, 7.0, |_s, _t| None);
        let mark = |kind: MarkingKind, role: LateralRole, t: f64| DetectedMarking {
            kind,
            role,
            s_start_m: 0.0,
            s_end_m: 200.0,
            length_m: 200.0,
            t_center_m: t,
            t_span_m: 0.15,
            confidence: 0.95,
            period_m: None,
            dash_m: None,
            gap_m: None,
            duty_cycle: None,
        };
        let markings = vec![
            mark(MarkingKind::EdgeSolid, LateralRole::LeftEdge, -4.50),
            mark(MarkingKind::EdgeSolid, LateralRole::RightEdge, 1.90),
            mark(MarkingKind::ContinuousSingle, LateralRole::Center, -1.30),
        ];
        let (centre, edges) = super::read_photo_paint(&strip, &markings);
        assert!(edges, "las dos líneas de borde están en la foto");
        let centre = centre.expect("la línea central está a 1,3 m del eje y hay que leerla");
        assert!(centre.solid, "es una línea continua: {centre:?}");
    }
}
