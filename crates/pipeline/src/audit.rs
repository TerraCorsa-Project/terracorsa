// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Headless drivability audit of an exported track: the longitudinal profile of the drivable road
//! under the AI line.
//!
//! The audit answers a question the game would otherwise answer by launching a car into the air:
//! does the road mesh, where the AI line drives over it, have crests sharp enough to unload the
//! wheels? It reads the physics meshes a car drives on from a `.kn5` (see
//! [`is_wheel_surface_name`]: the tarmac of a road, the dirt, gravel or sand carriageway of an
//! unpaved one, and the paving of a square or a car park), builds a grid of their triangles,
//! samples the AI line every metre and ray-casts straight down at each sample,
//! taking the surface the AI line believes it is on (the candidate nearest the line's own height,
//! so a bridge over another road does not pick the bridge below).
//!
//! On the sampled profile it reports:
//!
//! - crest curvature `κ = (y[i+H] - 2·y[i] + y[i-H]) / H²` with a `H` metre half-window, and how
//!   many samples unload a car (`-κ > g/v²`) at 100, 150 and 200 km/h. The same stencil is run on
//!   the AI line's own height: a crest both share is a real feature of the terrain profile, one
//!   only the mesh has is a bump the mesh adds.
//! - the worst crests, grouped, and the worst sags (compression) the same way.
//! - steps: jumps above 5 cm between two consecutive one-metre samples.
//! - a high-pass size of the bumps shorter than the smoothing window, the agreement between the
//!   road and the AI line, and a per-kilometre table.
//!
//! Nothing here opens the game, writes to the track folder, or holds the `.kn5` in memory: the
//! reader walks the node tree mesh by mesh.

use crate::grid_hash::GridMap as HashMap;
use std::path::Path;

use terracorsa_road_solver::square::Squared;

use serde::{Deserialize, Serialize};

/// Distance between samples along the AI line, in metres.
pub const SAMPLE_STEP_M: f32 = 1.0;

/// Half-window of the curvature stencil, in metres: the second difference spans `2 · H`.
pub const CURVATURE_HALF_WINDOW_M: f32 = 5.0;

/// Half-window of the moving average the high-pass removes, in metres. `20` m each side means the
/// high-pass keeps what is shorter than roughly 40 m.
pub const SMOOTH_HALF_WINDOW_M: usize = 20;

/// Jump between two consecutive samples that counts as a step, in metres: the height change the
/// local grade does not explain, which is a crack or a lip in the mesh rather than a climb.
pub const STEP_THRESHOLD_M: f32 = 0.05;

/// Speeds whose unload threshold is reported, in km/h.
pub const REPORTED_SPEEDS_KMH: [f32; 3] = [100.0, 150.0, 200.0];

/// Standard gravity, in m/s².
pub const G: f32 = 9.81;

/// Cell side of the triangle grid used to answer a height query, in metres.
const GRID_CELL_M: f32 = 4.0;

/// Worst features a report keeps per list.
pub const WORST_FEATURES: usize = 10;

/// Environment variable that makes the audit print how long each phase took, on stderr.
pub const AUDIT_TIMES_ENV: &str = "TERRACORSA_AUDIT_TIMES";

/// Wall-clock timer of one audit phase, printed on stderr when [`AUDIT_TIMES_ENV`] is set so the
/// report on stdout (and its JSON) never changes.
pub struct PhaseTimer {
    started: std::time::Instant,
}

impl PhaseTimer {
    pub fn start() -> Self {
        Self {
            started: std::time::Instant::now(),
        }
    }

    /// Prints the time since [`PhaseTimer::start`] under `label`, when asked for.
    pub fn lap(&self, label: &str) {
        if std::env::var_os(AUDIT_TIMES_ENV).is_some() {
            eprintln!(
                "[audit time] {label}: {:.2} s",
                self.started.elapsed().as_secs_f64()
            );
        }
    }
}

/// The `.kn5` a track folder is played from: the one `models.ini` loads, or the largest `.kn5` at
/// the root when there is no `models.ini`.
///
/// The file name of the track's own chunk is not fixed — it depends on the run — and a folder can
/// carry terrain chunks and a shared-texture file next to it, so the model table is what decides
/// which one holds the road. `None` when the folder has no `.kn5` at all.
pub fn find_main_kn5(track_dir: &Path) -> Option<std::path::PathBuf> {
    if let Ok(text) = std::fs::read_to_string(track_dir.join("models.ini")) {
        let mut files: Vec<String> = text
            .lines()
            .filter_map(|line| {
                let (key, value) = line.split_once('=')?;
                let key = key.trim();
                if key.eq_ignore_ascii_case("FILE") {
                    Some(value.trim().to_string())
                } else {
                    None
                }
            })
            .filter(|file| !file.is_empty())
            .collect();
        // The terrain and the shared-texture table draw no road, so the track chunk is the one
        // that is not named after either.
        files.retain(|file| {
            let lower = file.to_ascii_lowercase();
            !lower.contains("terrain") && !lower.contains("shared")
        });
        if let Some(file) = files.first() {
            let path = track_dir.join(file);
            if path.is_file() {
                return Some(path);
            }
        }
    }
    let mut candidates: Vec<(u64, std::path::PathBuf)> = std::fs::read_dir(track_dir)
        .ok()?
        .flatten()
        .filter_map(|entry| {
            let path = entry.path();
            let name = path.file_name()?.to_string_lossy().to_ascii_lowercase();
            if path.is_file() && name.ends_with(".kn5") {
                Some((entry.metadata().ok()?.len(), path))
            } else {
                None
            }
        })
        .collect();
    candidates.sort_by_key(|(size, _)| std::cmp::Reverse(*size));
    candidates.into_iter().next().map(|(_, path)| path)
}

/// The `.kn5` files a track folder is played from, in the order `models.ini` lists them.
///
/// [`find_main_kn5`] answers which one holds the road; this answers all of them, which is what an
/// audit of the furniture and of the ground beside it needs: a layered profile keeps the road in
/// one file and the terrain in another, and a post or a barrier can be in either.
///
/// A folder without a `models.ini` falls back to every `.kn5` at its root, largest first.
pub fn track_kn5_files(track_dir: &Path) -> Vec<std::path::PathBuf> {
    let mut files: Vec<std::path::PathBuf> = Vec::new();
    if let Ok(text) = std::fs::read_to_string(track_dir.join("models.ini")) {
        for line in text.lines() {
            let Some((key, value)) = line.split_once('=') else {
                continue;
            };
            if !key.trim().eq_ignore_ascii_case("FILE") {
                continue;
            }
            let path = track_dir.join(value.trim());
            if path.is_file() {
                files.push(path);
            }
        }
    }
    if files.is_empty() {
        let mut candidates: Vec<(u64, std::path::PathBuf)> = std::fs::read_dir(track_dir)
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|entry| {
                let path = entry.path();
                let name = path.file_name()?.to_string_lossy().to_ascii_lowercase();
                if path.is_file() && name.ends_with(".kn5") {
                    Some((entry.metadata().ok()?.len(), path))
                } else {
                    None
                }
            })
            .collect();
        candidates.sort_by_key(|(size, _)| std::cmp::Reverse(*size));
        files = candidates.into_iter().map(|(_, path)| path).collect();
    }
    files
}

/// The lane of a stage and the paving under the wheels are read off the mesh names by the crate
/// that names them, so the audit, the comparison and the overlay guard ask the same question.
pub use terracorsa_road_solver::{
    is_drivable_mesh_name, is_road_mesh_name, is_wheel_surface_name, surface_key,
};

/// The drivable triangles of a track, with a grid over X/Z that answers "how high is the road
/// here".
#[derive(Debug, Clone, Default)]
pub struct RoadSurface {
    triangles: Vec<[[f32; 3]; 3]>,
    cells: HashMap<(i32, i32), Vec<u32>>,
}

impl RoadSurface {
    /// Builds the grid over `triangles` (each one three `[x, y, z]` vertices).
    pub fn from_triangles(triangles: Vec<[[f32; 3]; 3]>) -> Self {
        let mut cells: HashMap<(i32, i32), Vec<u32>> = HashMap::default();
        for (index, triangle) in triangles.iter().enumerate() {
            let index = index as u32;
            let (min_x, max_x, min_z, max_z) = triangle_bounds(triangle);
            for gx in cell_index(min_x)..=cell_index(max_x) {
                for gz in cell_index(min_z)..=cell_index(max_z) {
                    cells.entry((gx, gz)).or_default().push(index);
                }
            }
        }
        Self { triangles, cells }
    }

    /// Reads the physics meshes a car drives on from the `.kn5` at `path`: the tarmac
    /// (`^\d+ROAD`) and the loose carriageway of a gravel or dirt stage (`^\d+DIRT`,
    /// `^\d+GRAVEL`, `^\d+SAND`), and the paving of a square, a car park or a sidewalk
    /// (`^\d+PAVEMENT`), which is a surface under the wheels where the line crosses it.
    pub fn from_kn5(path: &Path) -> terracorsa_ac_formats::Result<Self> {
        Self::from_kn5_files(std::slice::from_ref(&path))
    }

    /// The same, read from every `.kn5` of `paths` as one surface.
    ///
    /// A track exported one cell per file keeps a slice of the carriageway in each of them, and a
    /// layered export can leave a shoulder in one file and the carriageway in another, so the
    /// profile under the AI line is only whole when the files are read together.
    pub fn from_kn5_files(paths: &[&Path]) -> terracorsa_ac_formats::Result<Self> {
        let mut collector = RoadCollector::default();
        for path in paths {
            terracorsa_ac_formats::kn5_read::visit_kn5(path, &mut collector)?;
        }
        Ok(collector.finish())
    }

    /// Number of triangles the surface holds.
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// The road height at `(x, z)`, or `None` when no drivable triangle covers that point.
    ///
    /// When several surfaces cover it (a bridge over a road, a junction platform over a
    /// carriageway) the one nearest `y_ref` wins: the sample is standing on the AI line, so the
    /// answering surface is the one the line is on, not the one stacked above or below.
    pub fn height(&self, x: f32, z: f32, y_ref: f32) -> Option<f32> {
        let candidates = self.cells.get(&(cell_index(x), cell_index(z)))?;
        let mut best: Option<f32> = None;
        for &index in candidates {
            let Some(y) = triangle_height_at(&self.triangles[index as usize], x, z) else {
                continue;
            };
            if best.is_none_or(|current| (y - y_ref).abs() < (current - y_ref).abs()) {
                best = Some(y);
            }
        }
        best
    }

    /// Triangles whose bounding box touches the square of side `2 · radius` around `(cx, cz)`.
    pub fn triangles_near(&self, cx: f32, cz: f32, radius: f32) -> Vec<[[f32; 3]; 3]> {
        self.triangles
            .iter()
            .filter(|triangle| {
                let (min_x, max_x, min_z, max_z) = triangle_bounds(triangle);
                max_x >= cx - radius
                    && min_x <= cx + radius
                    && max_z >= cz - radius
                    && min_z <= cz + radius
            })
            .copied()
            .collect()
    }
}

/// [`terracorsa_ac_formats::kn5_read::Kn5Visitor`] that keeps the drivable triangles of the
/// meshes it is shown, for a [`RoadSurface`] read alongside other checks in one walk.
#[derive(Debug, Default)]
pub struct RoadCollector {
    triangles: Vec<[[f32; 3]; 3]>,
}

impl RoadCollector {
    /// The surface over every triangle collected so far.
    pub fn finish(self) -> RoadSurface {
        RoadSurface::from_triangles(self.triangles)
    }
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for RoadCollector {
    fn wants_mesh(&mut self, name: &str) -> bool {
        is_wheel_surface_name(name)
    }

    fn mesh(
        &mut self,
        _name: &str,
        positions: &[[f32; 3]],
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        for fan in indices.chunks_exact(3) {
            let vertex =
                |i: u32| positions[i as usize].map(|c| if c.is_finite() { c } else { 0.0 });
            self.triangles
                .push([vertex(fan[0]), vertex(fan[1]), vertex(fan[2])]);
        }
        Ok(())
    }

    fn dummy(&mut self, _name: &str, _transform: [f32; 16]) {}
}

/// [`terracorsa_ac_formats::kn5_read::Kn5Visitor`] that keeps the triangles of the lane: the
/// carriageway of the stage, asphalt or loose, and nothing drawn beside it.
///
/// The wheel surface a car may cross is wider than the lane — the paving of a sidewalk or a square,
/// the gravel shoulder and the dirt verge — and a distance measured against that is not the width of
/// the road the AI drives on. The side distances of `ai/fast_lane.ai` are measured against this one.
#[derive(Debug, Default)]
pub struct LaneCollector {
    triangles: Vec<[[f32; 3]; 3]>,
}

impl LaneCollector {
    /// The surface over every triangle collected so far.
    pub fn finish(self) -> RoadSurface {
        RoadSurface::from_triangles(self.triangles)
    }
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for LaneCollector {
    fn wants_mesh(&mut self, name: &str) -> bool {
        is_drivable_mesh_name(name)
    }

    fn mesh(
        &mut self,
        _name: &str,
        positions: &[[f32; 3]],
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        for fan in indices.chunks_exact(3) {
            let vertex =
                |i: u32| positions[i as usize].map(|c| if c.is_finite() { c } else { 0.0 });
            self.triangles
                .push([vertex(fan[0]), vertex(fan[1]), vertex(fan[2])]);
        }
        Ok(())
    }

    fn dummy(&mut self, _name: &str, _transform: [f32; 16]) {}
}

fn triangle_bounds(triangle: &[[f32; 3]; 3]) -> (f32, f32, f32, f32) {
    let min_x = triangle[0][0].min(triangle[1][0]).min(triangle[2][0]);
    let max_x = triangle[0][0].max(triangle[1][0]).max(triangle[2][0]);
    let min_z = triangle[0][2].min(triangle[1][2]).min(triangle[2][2]);
    let max_z = triangle[0][2].max(triangle[1][2]).max(triangle[2][2]);
    (min_x, max_x, min_z, max_z)
}

fn cell_index(value: f32) -> i32 {
    (value / GRID_CELL_M).floor() as i32
}

/// How far outside a triangle in plan a point may sit and still count as on it, in metres.
///
/// A vertex stored as `f32` two kilometres out carries a fraction of a millimetre of
/// rounding, and the AI line is computed along its own path, so a sample that runs down the
/// seam between two quads sits that far outside both triangles. Two millimetres covers the
/// rounding of the storage at the far end of a stage and is nothing a wheel could fall
/// through: a real hole is metres wide.
const ROAD_EDGE_TOLERANCE_M: f32 = 0.002;

/// Height of `triangle` above `(x, z)` by barycentric interpolation, `None` outside the triangle.
///
/// The surface is the X/Z projection, which is what a ray cast straight down hits.
fn triangle_height_at(triangle: &[[f32; 3]; 3], x: f32, z: f32) -> Option<f32> {
    let [a, b, c] = *triangle;
    let determinant = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if determinant.abs() < 1e-9 {
        return None;
    }
    let l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / determinant;
    let l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / determinant;
    let l3 = 1.0 - l1 - l2;
    // Outside by less than the tolerance in plan: the barycentric weight times the height
    // of the opposite vertex over that edge is the distance out, in metres.
    if l1 < 0.0 || l2 < 0.0 || l3 < 0.0 {
        let dist_a = if l1 < 0.0 {
            let (ex, ez) = (b[0] - c[0], b[2] - c[2]);
            (-l1) * determinant.abs() / (ex * ex + ez * ez).sqrt().max(1e-9)
        } else {
            0.0
        };
        let dist_b = if l2 < 0.0 {
            let (ex, ez) = (c[0] - a[0], c[2] - a[2]);
            (-l2) * determinant.abs() / (ex * ex + ez * ez).sqrt().max(1e-9)
        } else {
            0.0
        };
        let dist_c = if l3 < 0.0 {
            let (ex, ez) = (a[0] - b[0], a[2] - b[2]);
            (-l3) * determinant.abs() / (ex * ex + ez * ez).sqrt().max(1e-9)
        } else {
            0.0
        };
        if dist_a.max(dist_b).max(dist_c) > ROAD_EDGE_TOLERANCE_M {
            return None;
        }
    }
    Some(l1 * a[1] + l2 * b[1] + l3 * c[1])
}

/// One point of the sampled AI line, with the road height found under it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Sample {
    /// Distance along the AI line from its start, in metres.
    pub s: f32,
    pub x: f32,
    pub z: f32,
    /// Height of the AI line itself.
    pub y_ai: f32,
    /// Height of the physics road under it, `None` where the road has a hole.
    pub y_road: Option<f32>,
}

impl Sample {
    /// `road - AI line` height difference, `None` where the road has a hole.
    pub fn delta(&self) -> Option<f32> {
        self.y_road.map(|road| road - self.y_ai)
    }
}

/// Samples the polyline `ai_points` every `step_m` metres of plan distance and casts down at each
/// one, the way the AI line runs over the road.
///
/// The line is left open: a closed circuit's last point is not joined to the first, which only
/// costs the closing segment of the lap.
pub fn sample_ai_line(ai_points: &[[f32; 3]], road: &RoadSurface, step_m: f32) -> Vec<Sample> {
    let step = step_m.max(0.05);
    let mut out = Vec::new();
    let Some(&first) = ai_points.first() else {
        return out;
    };
    let push = |s: f32, point: [f32; 3], out: &mut Vec<Sample>| {
        out.push(Sample {
            s,
            x: point[0],
            z: point[2],
            y_ai: point[1],
            y_road: road.height(point[0], point[2], point[1]),
        });
    };
    push(0.0, first, &mut out);
    // The distance along is accumulated in `f64`: over a 40 km line the samples are counted
    // millions of times, and an `f32` running sum loses whole metres by the end of it.
    let mut travelled = 0.0_f64;
    for pair in ai_points.windows(2) {
        let (from, to) = (pair[0], pair[1]);
        let segment = ((to[0] - from[0]).squared() + (to[2] - from[2]).squared()).sqrt();
        if !segment.is_finite() || segment <= 1e-6 {
            continue;
        }
        let segment = segment as f64;
        // The next sample goes at the first multiple of the step past where the line already is.
        let next = ((travelled / step as f64).floor() + 1.0) * step as f64;
        let mut along = next;
        while along <= travelled + segment {
            let u = ((along - travelled) / segment) as f32;
            let point = [
                from[0] + (to[0] - from[0]) * u,
                from[1] + (to[1] - from[1]) * u,
                from[2] + (to[2] - from[2]) * u,
            ];
            push(along as f32, point, &mut out);
            along += step as f64;
        }
        travelled += segment;
    }
    out
}

/// Knobs of the analysis; the defaults are the ones the command line uses.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AuditConfig {
    /// Half-window of the curvature stencil, in metres.
    pub half_window_m: f32,
    /// Half-window of the high-pass moving average, in samples.
    pub smooth_half_window: usize,
    /// Jump between two consecutive samples that counts as a step, in metres.
    pub step_threshold_m: f32,
    /// Speeds whose unload threshold is reported, in km/h.
    pub speeds_kmh: [f32; 3],
}

impl Default for AuditConfig {
    fn default() -> Self {
        Self {
            half_window_m: CURVATURE_HALF_WINDOW_M,
            smooth_half_window: SMOOTH_HALF_WINDOW_M,
            step_threshold_m: STEP_THRESHOLD_M,
            speeds_kmh: REPORTED_SPEEDS_KMH,
        }
    }
}

/// Distribution of one measurement over the samples.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Percentiles {
    pub p50: f32,
    pub p95: f32,
    pub max: f32,
}

/// A group of consecutive samples above one curvature threshold: one crest or one sag.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Feature {
    /// Distance along the AI line where the group starts and ends, in metres.
    pub start_s: f32,
    pub end_s: f32,
    /// Distance along at the worst sample of the group.
    pub s: f32,
    pub x: f32,
    pub z: f32,
    /// Signed curvature at the worst sample, `1/m`: negative on a crest, positive in a sag.
    pub curvature: f32,
    /// `road - AI line` height at the worst sample, `None` on a hole.
    pub delta_m: Option<f32>,
    /// Samples the group spans.
    pub samples: usize,
}

/// How many samples unload a car at one speed, on the road mesh and on the AI line itself.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SpeedReport {
    pub speed_kmh: f32,
    /// Curvature a crest has to be sharper than, `1/m` (`g / v²`).
    pub threshold: f32,
    /// Samples of the road profile past the threshold.
    pub road_samples: usize,
    /// Same count on the AI line's own height: a crest both have is a real feature.
    pub ai_line_samples: usize,
}

/// One row of the per-kilometre table.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct KilometreRow {
    pub km: u32,
    /// 95th percentile of the high-pass size in the kilometre, in metres.
    pub high_pass_p95: f32,
    /// Samples of the kilometre that unload a car at 150 km/h.
    pub crests_at_150: usize,
    /// Sharpest crest curvature in the kilometre, `1/m` (positive number, `-κ`).
    pub worst_curvature: f32,
    /// Where that crest is.
    pub x: f32,
    pub z: f32,
}

/// A jump between two consecutive samples.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Step {
    pub s: f32,
    pub x: f32,
    pub z: f32,
    /// Height difference `y(s+1 m) - y(s)` of the road, in metres.
    pub dy: f32,
    /// The part of `dy` the local grade does not explain: what makes it a step and not a climb.
    pub residual: f32,
}

/// Everything the audit measured, ready to print or serialize.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditReport {
    pub samples: usize,
    /// Samples with no drivable triangle under them, and the distances where they are.
    pub missing: usize,
    pub missing_spans: Vec<[f32; 2]>,
    /// Length of the sampled line, in metres.
    pub length_m: f32,
    pub road_y_min: f32,
    pub road_y_max: f32,
    pub high_pass: Percentiles,
    /// `|road - AI line|`.
    pub delta_to_ai: Percentiles,
    /// `|dy|` between consecutive samples: how steep the road gets in any given metre.
    pub grade: Percentiles,
    pub curvature_half_window_m: f32,
    pub speeds: Vec<SpeedReport>,
    /// Crests past the fastest speed's threshold, sharpest first.
    pub crests: Vec<Feature>,
    /// Sags past the same threshold, sharpest first.
    pub sags: Vec<Feature>,
    /// Worst jumps between consecutive samples, sharpest first.
    pub steps: Vec<Step>,
    /// Every jump past the threshold, including the ones not listed in `steps`.
    pub step_count: usize,
    pub per_km: Vec<KilometreRow>,
}

/// Runs the whole analysis over the sampled line.
pub fn analyze(samples: &[Sample], config: &AuditConfig) -> AuditReport {
    let length_m = samples.last().map_or(0.0, |sample| sample.s);
    let road: Vec<Option<f32>> = samples.iter().map(|sample| sample.y_road).collect();
    let half_window = (config.half_window_m / SAMPLE_STEP_M).round().max(1.0) as usize;
    let road_curvature = curvature(&road, half_window);
    let ai_curvature = curvature(
        &samples.iter().map(|sample| Some(sample.y_ai)).collect::<Vec<_>>(),
        half_window,
    );

    let heights: Vec<f32> = road.iter().flatten().copied().collect();
    let high_pass = moving_average_high_pass(&road, config.smooth_half_window);
    let high_pass_sizes: Vec<f32> = high_pass.iter().flatten().map(|v| v.abs()).collect();
    let deltas: Vec<f32> = samples.iter().filter_map(|sample| sample.delta().map(f32::abs)).collect();
    let grades: Vec<f32> = road
        .windows(2)
        .filter_map(|pair| match (pair[0], pair[1]) {
            (Some(before), Some(after)) => Some((after - before).abs()),
            _ => None,
        })
        .collect();

    let crest_threshold = |speed_kmh: f32| G / (speed_kmh / 3.6).squared();
    let speeds: Vec<SpeedReport> = config
        .speeds_kmh
        .iter()
        .map(|&speed| {
            let threshold = crest_threshold(speed);
            SpeedReport {
                speed_kmh: speed,
                threshold,
                road_samples: road_curvature
                    .iter()
                    .filter(|curvature| curvature.is_some_and(|k| -k > threshold))
                    .count(),
                ai_line_samples: ai_curvature
                    .iter()
                    .filter(|curvature| curvature.is_some_and(|k| -k > threshold))
                    .count(),
            }
        })
        .collect();

    // The grouping threshold is the one of the fastest reported speed: the sharpest crests the
    // report is asked about.
    let group_threshold = speeds.last().map_or(f32::INFINITY, |speed| speed.threshold);
    let crests = group_features(samples, &road_curvature, group_threshold, -1.0);
    let sags = group_features(samples, &road_curvature, group_threshold, 1.0);
    let (steps, step_count) = find_steps(&road, samples, config.step_threshold_m);

    AuditReport {
        samples: samples.len(),
        missing: samples.len() - heights.len(),
        missing_spans: missing_spans(samples),
        length_m,
        road_y_min: heights.iter().copied().fold(f32::INFINITY, f32::min),
        road_y_max: heights.iter().copied().fold(f32::NEG_INFINITY, f32::max),
        high_pass: percentiles(&high_pass_sizes),
        delta_to_ai: percentiles(&deltas),
        grade: percentiles(&grades),
        curvature_half_window_m: half_window as f32 * SAMPLE_STEP_M,
        speeds,
        crests,
        sags,
        steps,
        step_count,
        per_km: per_kilometre(samples, &road_curvature, &high_pass, &config.speeds_kmh),
    }
}

/// `(y[i+H] - 2·y[i] + y[i-H]) / H²` over the samples, `None` where the stencil or the heights it
/// needs are missing.
fn curvature(heights: &[Option<f32>], half_window: usize) -> Vec<Option<f32>> {
    let span = half_window as f32;
    let mut out = vec![None; heights.len()];
    if heights.len() <= 2 * half_window {
        return out;
    }
    for i in half_window..heights.len() - half_window {
        let (before, here, after) = (
            heights[i - half_window],
            heights[i],
            heights[i + half_window],
        );
        if let (Some(before), Some(here), Some(after)) = (before, here, after) {
            out[i] = Some((after - 2.0 * here + before) / (span * span));
        }
    }
    out
}

/// `y` minus the moving average of the `2 · half_window + 1` samples around it, so what is left is
/// the part of the profile shorter than that window. Aligned with the samples: `None` where there
/// is no road.
fn moving_average_high_pass(heights: &[Option<f32>], half_window: usize) -> Vec<Option<f32>> {
    let mut out = vec![None; heights.len()];
    for i in 0..heights.len() {
        let Some(here) = heights[i] else {
            continue;
        };
        let from = i.saturating_sub(half_window);
        let to = (i + half_window).min(heights.len() - 1);
        let (mut sum, mut count) = (0.0_f32, 0_usize);
        for value in heights[from..=to].iter().flatten() {
            sum += value;
            count += 1;
        }
        if count > 0 {
            out[i] = Some(here - sum / count as f32);
        }
    }
    out
}

/// Samples with no road under them, as `[start_s, end_s]` runs.
fn missing_spans(samples: &[Sample]) -> Vec<[f32; 2]> {
    let mut spans: Vec<[f32; 2]> = Vec::new();
    let mut open: Option<[f32; 2]> = None;
    for sample in samples {
        match (sample.y_road, open) {
            (None, Some(span)) => open = Some([span[0], sample.s]),
            (None, None) => open = Some([sample.s, sample.s]),
            (Some(_), Some(span)) => {
                spans.push(span);
                open = None;
            }
            (Some(_), None) => {}
        }
    }
    if let Some(span) = open {
        spans.push(span);
    }
    spans
}

fn find_steps(road: &[Option<f32>], samples: &[Sample], threshold: f32) -> (Vec<Step>, usize) {
    // The grade over `2 · STEP_TREND_HALF_WINDOW + 1` samples, taken as the median of the
    // consecutive height changes: a median ignores the one jump in the window it is measuring, so
    // a step does not hide itself in its own trend.
    let mut slopes: Vec<Option<f32>> = vec![None; road.len().saturating_sub(1)];
    for i in 0..slopes.len() {
        if let (Some(before), Some(after)) = (road[i], road[i + 1]) {
            slopes[i] = Some(after - before);
        }
    }
    let half = STEP_TREND_HALF_WINDOW;
    let mut steps = Vec::new();
    for i in 0..slopes.len() {
        let Some(dy) = slopes[i] else {
            continue;
        };
        let from = i.saturating_sub(half);
        let to = (i + half).min(slopes.len() - 1);
        let mut window: Vec<f32> = slopes[from..=to].iter().flatten().copied().collect();
        let trend = if window.is_empty() {
            0.0
        } else {
            window.sort_by(f32::total_cmp);
            window[window.len() / 2]
        };
        let residual = dy - trend;
        if residual.abs() > threshold {
            let sample = samples[i + 1];
            steps.push(Step {
                s: sample.s,
                x: sample.x,
                z: sample.z,
                dy,
                residual,
            });
        }
    }
    steps.sort_by(|left, right| {
        right
            .residual
            .abs()
            .total_cmp(&left.residual.abs())
            .then(left.s.total_cmp(&right.s))
    });
    let count = steps.len();
    steps.truncate(WORST_FEATURES);
    (steps, count)
}

/// Samples each side of the one being measured that the step trend is taken over, in samples.
const STEP_TREND_HALF_WINDOW: usize = 5;

/// Groups the runs of samples where `sign · curvature` passes `threshold` and keeps the worst
/// `WORST_FEATURES` groups, sharpest first.
fn group_features(
    samples: &[Sample],
    curvature: &[Option<f32>],
    threshold: f32,
    sign: f32,
) -> Vec<Feature> {
    let flagged = |i: usize| curvature[i].is_some_and(|k| sign * k > threshold);
    let mut groups = Vec::new();
    let mut start: Option<usize> = None;
    for i in 0..curvature.len() + 1 {
        let inside = i < curvature.len() && flagged(i);
        if inside && start.is_none() {
            start = Some(i);
        } else if !inside {
            if let Some(first) = start.take() {
                let mut worst = first;
                for j in first..i {
                    if let (Some(k), Some(best)) = (curvature[j], curvature[worst]) {
                        if sign * k > sign * best {
                            worst = j;
                        }
                    }
                }
                let sample = samples[worst];
                groups.push(Feature {
                    start_s: samples[first].s,
                    end_s: samples[i - 1].s,
                    s: sample.s,
                    x: sample.x,
                    z: sample.z,
                    curvature: curvature[worst].unwrap_or(0.0),
                    delta_m: sample.delta(),
                    samples: i - first,
                });
            }
        }
    }
    groups.sort_by(|left, right| {
        (sign * right.curvature)
            .total_cmp(&(sign * left.curvature))
            .then(left.s.total_cmp(&right.s))
    });
    groups.truncate(WORST_FEATURES);
    groups
}

fn per_kilometre(
    samples: &[Sample],
    curvature: &[Option<f32>],
    high_pass: &[Option<f32>],
    speeds_kmh: &[f32; 3],
) -> Vec<KilometreRow> {
    let length = samples.last().map_or(0.0, |sample| sample.s);
    let threshold_150 = G / (speeds_kmh[1] / 3.6).squared();
    let mut rows = Vec::new();
    for km in 0..=(length / 1000.0) as u32 {
        let from = km as f32 * 1000.0;
        let to = from + 1000.0;
        let indices: Vec<usize> = samples
            .iter()
            .enumerate()
            .filter(|(_, sample)| sample.s >= from && sample.s < to)
            .map(|(i, _)| i)
            .collect();
        if indices.is_empty() {
            continue;
        }
        let mut crests = 0;
        let mut worst = (0.0_f32, samples[indices[0]].x, samples[indices[0]].z);
        for &i in &indices {
            if let Some(k) = curvature[i] {
                if -k > threshold_150 {
                    crests += 1;
                }
                if -k > worst.0 {
                    worst = (-k, samples[i].x, samples[i].z);
                }
            }
        }
        let sizes: Vec<f32> = indices
            .iter()
            .filter_map(|&i| high_pass[i].map(f32::abs))
            .collect();
        rows.push(KilometreRow {
            km,
            high_pass_p95: percentiles(&sizes).p95,
            crests_at_150: crests,
            worst_curvature: worst.0,
            x: worst.1,
            z: worst.2,
        });
    }
    rows
}

fn percentiles(values: &[f32]) -> Percentiles {
    if values.is_empty() {
        return Percentiles {
            p50: 0.0,
            p95: 0.0,
            max: 0.0,
        };
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(f32::total_cmp);
    Percentiles {
        p50: quantile(&sorted, 0.50),
        p95: quantile(&sorted, 0.95),
        max: *sorted.last().unwrap_or(&0.0),
    }
}

/// Linear-interpolated quantile of an ascending slice, the definition `numpy.percentile` uses.
fn quantile(sorted: &[f32], q: f32) -> f32 {
    if sorted.is_empty() {
        return 0.0;
    }
    let rank = q.clamp(0.0, 1.0) * (sorted.len() - 1) as f32;
    let low = rank.floor() as usize;
    let high = rank.ceil() as usize;
    let fraction = rank - low as f32;
    sorted[low] * (1.0 - fraction) + sorted[high.min(sorted.len() - 1)] * fraction
}

/// Top-view PNG of the road triangles near a point, coloured by height, with the AI line drawn on
/// top.
///
/// Heights run from blue (lowest) to red (highest) over the triangles inside the square; the line
/// is green. This is the picture that tells a crest of the mesh from a curve of the plan.
pub fn write_plan_png(
    path: &Path,
    road: &RoadSurface,
    samples: &[Sample],
    cx: f32,
    cz: f32,
    radius: f32,
    size: usize,
) -> std::io::Result<()> {
    let size = size.max(64);
    let radius = radius.max(1.0);
    let scale = size as f32 / (2.0 * radius);
    let centre = size as f32 / 2.0;
    let to_pixel = |x: f32, z: f32| ((x - cx) * scale + centre, (z - cz) * scale + centre);

    let triangles = road.triangles_near(cx, cz, radius);
    let (mut low, mut high) = (f32::INFINITY, f32::NEG_INFINITY);
    for triangle in &triangles {
        for vertex in triangle {
            low = low.min(vertex[1]);
            high = high.max(vertex[1]);
        }
    }
    if triangles.is_empty() {
        low = 0.0;
        high = 0.0;
    }

    let mut pixels = vec![255u8; size * size * 3];
    let mut painter = Canvas {
        pixels: &mut pixels,
        size,
    };
    for triangle in &triangles {
        let mean = (triangle[0][1] + triangle[1][1] + triangle[2][1]) / 3.0;
        let t = if high > low {
            ((mean - low) / (high - low)).clamp(0.0, 1.0)
        } else {
            0.5
        };
        let colour = [
            (255.0 * t) as u8,
            60,
            (255.0 * (1.0 - t)) as u8,
        ];
        let corners = [
            to_pixel(triangle[0][0], triangle[0][2]),
            to_pixel(triangle[1][0], triangle[1][2]),
            to_pixel(triangle[2][0], triangle[2][2]),
        ];
        painter.triangle(corners, colour, [0, 0, 0]);
    }

    let line: Vec<(f32, f32)> = samples
        .iter()
        .filter(|sample| (sample.x - cx).abs() <= radius && (sample.z - cz).abs() <= radius)
        .map(|sample| to_pixel(sample.x, sample.z))
        .collect();
    for pair in line.windows(2) {
        painter.line(pair[0], pair[1], [0, 255, 0]);
    }

    let file = std::fs::File::create(path)?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), size as u32, size as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(std::io::Error::other)?;
    writer
        .write_image_data(&pixels)
        .map_err(std::io::Error::other)?;
    Ok(())
}

/// A tiny software rasterizer for the plan image: filled triangles from their three edges and a
/// thick line, both clipped to the canvas.
struct Canvas<'a> {
    pixels: &'a mut [u8],
    size: usize,
}

impl Canvas<'_> {
    fn put(&mut self, x: f32, y: f32, colour: [u8; 3]) {
        let (Ok(x), Ok(y)) = (usize::try_from(x.floor() as i64), usize::try_from(y.floor() as i64))
        else {
            return;
        };
        if x >= self.size || y >= self.size {
            return;
        }
        let base = (y * self.size + x) * 3;
        self.pixels[base..base + 3].copy_from_slice(&colour);
    }

    fn triangle(&mut self, corners: [(f32, f32); 3], fill: [u8; 3], outline: [u8; 3]) {
        let min_y = corners.iter().map(|c| c.1).fold(f32::INFINITY, f32::min);
        let max_y = corners.iter().map(|c| c.1).fold(f32::NEG_INFINITY, f32::max);
        let first = min_y.floor().max(0.0) as i64;
        let last = max_y.ceil().min(self.size as f32) as i64;
        for row in first..last {
            let y = row as f32 + 0.5;
            let mut crossings: Vec<f32> = Vec::new();
            for i in 0..3 {
                let (a, b) = (corners[i], corners[(i + 1) % 3]);
                if (a.1 <= y) != (b.1 <= y) {
                    let t = (y - a.1) / (b.1 - a.1);
                    crossings.push(a.0 + (b.0 - a.0) * t);
                }
            }
            if crossings.len() < 2 {
                continue;
            }
            crossings.sort_by(f32::total_cmp);
            let from = crossings[0].floor().max(0.0);
            let to = crossings[crossings.len() - 1].ceil().min(self.size as f32);
            let mut x = from;
            while x < to {
                self.put(x, row as f32, fill);
                x += 1.0;
            }
        }
        for i in 0..3 {
            self.line(corners[i], corners[(i + 1) % 3], outline);
        }
    }

    fn line(&mut self, from: (f32, f32), to: (f32, f32), colour: [u8; 3]) {
        let dx = to.0 - from.0;
        let dy = to.1 - from.1;
        let steps = dx.abs().max(dy.abs()).ceil().max(1.0) as i64;
        for step in 0..=steps {
            let t = step as f32 / steps as f32;
            let x = from.0 + dx * t;
            let y = from.1 + dy * t;
            self.put(x, y, colour);
            self.put(x + 1.0, y, colour);
            self.put(x, y + 1.0, colour);
        }
    }
}


