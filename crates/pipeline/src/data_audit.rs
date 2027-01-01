// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Headless audit of a track's game data: the sidecar files Assetto Corsa and Custom Shaders Patch
//! read, checked against what the game expects (`docs/datos-pista-ac.md`).
//!
//! The drivability audit in [`crate::audit`] answers "can the car drive this"; this one answers
//! "will the game read what we wrote". It covers:
//!
//! - `models.ini` and the `.kn5` files it loads, `AC_*` dummies included.
//! - `data/surfaces.ini`: required keys, ranges, the surfaces the meshes name and the ones the file
//!   defines in both directions, the `WALL` rule and the CSP extension keys.
//! - `ai/fast_lane.ai` (and `pit_lane.ai`): monotonic distances, speeds, and the side distances
//!   measured against the real carriageway edges, which is what tells a left/right swap apart.
//! - `data/cameras.ini`: contiguous coverage of the route, spacing, height over the road and the
//!   ground mesh under each camera.
//! - `data/map.ini` against `map.png`, and `ui/ui_track.json` fields.
//! - `extension/ext_config.ini` sections and keys against the documented ones.
//!
//! Everything is read-only: no file in the track folder is written, and the `.kn5` files are walked
//! node by node, so a full stage is checked in constant memory.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use terracorsa_road_solver::square::Squared;

use serde::Serialize;

use crate::audit::{LaneCollector, RoadCollector, RoadSurface};

/// How bad a finding is: `Error` is something the game reads wrong or not at all, `Warning` is
/// something legal but questionable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Severity {
    Error,
    Warning,
}

impl Severity {
    /// Tag of the finding in the text report.
    pub const fn tag(self) -> &'static str {
        match self {
            Self::Error => "ERR ",
            Self::Warning => "WARN",
        }
    }
}

/// One rule broken, with where and why.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Finding {
    pub severity: Severity,
    /// Stable rule id (`surfaces/used-but-undefined`), so a test can pin one rule alone.
    pub rule: &'static str,
    /// File and section the finding is about (`data/surfaces.ini [SURFACE_4]`).
    pub area: String,
    pub message: String,
}

impl Finding {
    fn error(rule: &'static str, area: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            severity: Severity::Error,
            rule,
            area: area.into(),
            message: message.into(),
        }
    }

    fn warning(rule: &'static str, area: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            severity: Severity::Warning,
            rule,
            area: area.into(),
            message: message.into(),
        }
    }
}

/// What the audit measured, beyond the findings.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct DataSummary {
    /// `.kn5` files `models.ini` loads.
    pub kn5_files: usize,
    /// Mesh nodes read from those files, physics or not.
    pub meshes: usize,
    /// Surface keys the `[SURFACE_n]` blocks define.
    pub surfaces_defined: usize,
    /// Surface keys the mesh names use, sorted.
    pub surfaces_used: Vec<String>,
    /// Points of `ai/fast_lane.ai`.
    pub ai_points: usize,
    /// Length of the AI line, in metres.
    pub ai_length_m: f32,
    /// Cameras in `data/cameras.ini`.
    pub cameras: usize,
    /// `AC_*` dummies found in the `.kn5` files.
    pub dummies: usize,
    /// Checks that ran.
    pub checks: usize,
}

/// Everything the data audit found.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct DataAuditReport {
    pub findings: Vec<Finding>,
    pub summary: DataSummary,
    /// The surface keys `[SURFACE_n]` blocks define, in file order.
    pub surfaces: Vec<SurfaceEntry>,
    /// The `AC_*` dummies found, by name, with their position.
    pub dummy_names: BTreeMap<String, [f32; 3]>,
    /// Where each dummy points: its local `+Z` axis, the one the car is placed along, in the X/Z
    /// plane.
    pub dummy_facing: BTreeMap<String, [f32; 2]>,
}

impl DataAuditReport {
    /// Errors found.
    pub fn errors(&self) -> usize {
        self.findings
            .iter()
            .filter(|f| f.severity == Severity::Error)
            .count()
    }

    /// Warnings found.
    pub fn warnings(&self) -> usize {
        self.findings
            .iter()
            .filter(|f| f.severity == Severity::Warning)
            .count()
    }

    /// Findings with one rule id.
    pub fn of_rule<'a>(&'a self, rule: &'a str) -> impl Iterator<Item = &'a Finding> + 'a {
        self.findings.iter().filter(move |f| f.rule == rule)
    }

    fn push(&mut self, finding: Finding) {
        self.findings.push(finding);
    }
}

/// One `[SURFACE_n]` block of `data/surfaces.ini`, as parsed.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct SurfaceEntry {
    pub section: String,
    pub key: String,
    pub friction: f32,
    pub damping: f32,
    pub is_valid_track: i32,
    pub is_pitlane: i32,
    pub dirt_additive: f32,
    pub sin_height: f32,
    pub sin_length: f32,
    pub vibration_gain: f32,
    pub vibration_length: f32,
    /// `_EXT_SURFACE_TYPE`, the CSP surface family.
    pub ext_surface_type: Option<String>,
}

/// Keys every `[SURFACE_n]` block must carry: AC reads all of them by name.
pub const SURFACE_REQUIRED_KEYS: [&str; 14] = [
    "KEY",
    "FRICTION",
    "DAMPING",
    "WAV",
    "WAV_PITCH",
    "FF_EFFECT",
    "DIRT_ADDITIVE",
    "IS_VALID_TRACK",
    "BLACK_FLAG_TIME",
    "SIN_HEIGHT",
    "SIN_LENGTH",
    "IS_PITLANE",
    "VIBRATION_GAIN",
    "VIBRATION_LENGTH",
];

/// CSP extension keys a surface block may carry on top of the AC ones.
pub const SURFACE_CSP_KEYS: [&str; 5] = [
    "_EXT_SURFACE_TYPE",
    "_EXT_SURFACE_TYPE_MODIFIER",
    "_EXT_PERLIN_NOISE",
    "_EXT_PERLIN_OCTAVES",
    "_EXT_PERLIN_PERSISTENCE",
];

/// Surface families Custom Shaders Patch documents for `_EXT_SURFACE_TYPE`.
pub const CSP_SURFACE_TYPES: [&str; 8] = [
    "EXTRATURF", "GRASS", "GRAVEL", "KERB", "OLD", "SAND", "ICE", "SNOW",
];

/// Sections of `extension/ext_config.ini` Custom Shaders Patch documents for a track.
pub const CSP_SECTIONS: [&str; 8] = [
    "BASIC",
    "RAIN_FX",
    "GRASS_FX",
    "LIGHTING",
    "VAO",
    "WIND",
    "KN5",
    "SPECTATORS",
];

/// Fields `ui/ui_track.json` needs for the menus to show the track: the name, the size of the card
/// and the mode the game opens it in.
pub const UI_TRACK_REQUIRED_FIELDS: [&str; 5] = ["name", "length", "width", "pitboxes", "run"];

/// Fields the card reads better with but that many tracks in the game leave empty: the author or
/// the city of a converted layout is often unknown. The country is not here: it has checks of its
/// own, which say what an empty one costs.
pub const UI_TRACK_OPTIONAL_FIELDS: [&str; 5] =
    ["description", "tags", "geotags", "city", "author"];

/// Keys AC reads from a `[CAMERA_n]` block.
pub const CAMERA_REQUIRED_KEYS: [&str; 8] = [
    "NAME",
    "POSITION",
    "FORWARD",
    "UP",
    "MIN_FOV",
    "MAX_FOV",
    "IN_POINT",
    "OUT_POINT",
];

/// Spacing under and over which a generated TV camera set is called out, in metres.
pub const CAMERA_INTERVAL_MIN_M: f32 = 150.0;
pub const CAMERA_INTERVAL_MAX_M: f32 = 500.0;

/// A camera closer than this to the ground mesh is inside it: an interpolated mesh sits a metre or
/// so off the height the generator sampled, in metres.
pub const CAMERA_GROUND_CLEARANCE_M: f32 = 0.5;

/// How far the `UP` vector of a camera may lean along `FORWARD` before the basis it builds is
/// skewed, in absolute dot product.
pub const CAMERA_UP_ORTHOGONAL_TOLERANCE: f32 = 0.02;

/// Reach of the line-of-sight probe that tells whether a camera frames the carriageway, in metres.
pub const CAMERA_SIGHT_STEP_M: f32 = 2.0;
pub const CAMERA_SIGHT_STEPS: usize = 100;

/// Lowest height above the ground a TV camera may sit, in metres.
pub const CAMERA_MIN_HEIGHT_M: f32 = 1.2;

/// How far the `road - AI side` comparison may drift before it counts, in metres.
pub const AI_SIDE_TOLERANCE_M: f32 = 1.0;

/// Gap between the `direction` field and the `forward` vector of the same AI point above which one
/// of them is wrong, in radians.
pub const AI_DIRECTION_SELF_TOLERANCE_RAD: f32 = 0.02;

/// Gap between an AI point's forward vector and the direction the line takes through it above which
/// it points somewhere else, in radians.
///
/// The direction the line takes is the chord of the point before it and the one after it, two metres
/// of line. A hairpin turns the tangent away from that chord by about `asin(1 / radius)`, so the
/// tightest bend a car can drive — a few metres of radius — reaches about half a radian with nothing
/// wrong with the file; a vector that points the other way is π away. This is the slack that tells
/// the two apart.
pub const AI_DIRECTION_CHORD_TOLERANCE_RAD: f32 = 0.6;

/// Cosine of the largest angle between a dummy's `+Z` and the AI line that still places the car
/// along the road, about 45°.
pub const DUMMY_FACING_MIN_DOT: f32 = 0.7;

/// How far ahead of a point the AI line is read to tell whether it turns round there, in metres.
/// An out-and-back comes back over its own asphalt within a metre or two; a hairpin of a real road
/// turns at most a hundred degrees in ten metres.
pub const AI_REVERSAL_REACH_M: f32 = 10.0;

/// Angle between the direction of travel at a point of the AI line and the one ten metres on above
/// which the line has turned round on itself, in radians (165°).
pub const AI_REVERSAL_ANGLE_RAD: f32 = 2.88;

/// Straight-line distance under which the two ends of ten metres of the AI line are the same place
/// (m). A line driven out and back comes home to within the width of two lanes; a road that turns
/// a sharp corner takes the line ten metres away from where it was.
pub const AI_REVERSAL_APART_M: f32 = 5.0;

/// Asymmetry between the two side distances of a point under which a left/right swap cannot be
/// told apart, in metres.
pub const AI_SIDE_SWAP_ASYMMETRY_M: f32 = 0.5;

/// Mutual distance between the two halves of a timing gate under which they are not a gate, in
/// metres.
pub const GATE_MIN_SPAN_M: f32 = 2.0;

/// How far the road edge probe walks out from the AI line, in metres.
const MAX_EDGE_PROBE_M: f32 = 8.0;
const EDGE_PROBE_STEP_M: f32 = 0.1;

/// Steps with no road under them that the edge probe takes as the end of the asphalt: one is a seam
/// between two meshes of the same carriageway, half a metre is the edge.
const EDGE_PROBE_MISSES: usize = 5;

/// How far the first point of `ai/pit_lane.ai` may sit from the nearest `AC_PIT_*` box, in metres:
/// the line has to describe a pit a car actually stands in.
pub const PIT_LANE_BOX_TOLERANCE_M: f32 = 1.5;

/// How far the last point of `ai/pit_lane.ai` may sit from the racing line, in metres: past it the
/// car is on its own.
pub const PIT_LANE_JOIN_TOLERANCE_M: f32 = 1.5;

/// Height over the drivable surface a pit lane point may sit before it is not on the carriageway,
/// in metres.
pub const PIT_LANE_HEIGHT_TOLERANCE_M: f32 = 1.0;

/// A minimal `[SECTION]` / `KEY=VALUE` reader: enough for the `.ini` files AC reads.
#[derive(Debug, Clone, Default)]
pub struct Ini {
    pub sections: Vec<(String, Vec<(String, String)>)>,
}

impl Ini {
    /// Parses `text`, keeping every section in file order and every key of each section.
    pub fn parse(text: &str) -> Self {
        let mut sections: Vec<(String, Vec<(String, String)>)> = Vec::new();
        for raw in text.lines() {
            let line = raw.split(';').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if let Some(name) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
                sections.push((name.trim().to_string(), Vec::new()));
                continue;
            }
            let Some((key, value)) = line.split_once('=') else {
                continue;
            };
            if let Some((_, entries)) = sections.last_mut() {
                entries.push((key.trim().to_string(), value.trim().to_string()));
            }
        }
        Self { sections }
    }

    /// Value of `key` in the first section called `name`, case-insensitively.
    pub fn get(&self, name: &str, key: &str) -> Option<&str> {
        self.sections
            .iter()
            .filter(|(section, _)| section.eq_ignore_ascii_case(name))
            .flat_map(|(_, entries)| entries.iter())
            .find(|(k, _)| k.eq_ignore_ascii_case(key))
            .map(|(_, v)| v.as_str())
    }
}

/// The surface key of a mesh AC reads as a physics surface: the token after the leading digits, up
/// to the first underscore (`1ROAD_main_3` → `ROAD`). `None` for a mesh without the digit prefix.
pub fn mesh_surface_key(name: &str) -> Option<&str> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    Some(rest.split('_').next().unwrap_or(""))
}

/// Runs every data check over the exported track in `dir`.
///
/// The checks that need the map (the city of the card) read the region cache of the default
/// location, the same one the build reads; see [`audit_track_data_with_cache`].
pub fn audit_track_data(dir: &Path) -> Result<DataAuditReport, String> {
    audit_track_data_with_cache(dir, None)
}

/// Same as [`audit_track_data`] with the cache the settings point at, when the caller has one.
pub fn audit_track_data_with_cache(
    dir: &Path,
    cache_dir: Option<&Path>,
) -> Result<DataAuditReport, String> {
    let timer = crate::audit::PhaseTimer::start();
    let mut pass = DataKn5Pass::new(dir);
    for path in pass.files() {
        // A file that cannot be walked is a finding of the report, not a failure of the audit.
        let _ = pass.walk(&path, &mut []);
    }
    timer.lap("data: reading the kn5 files");
    pass.finish_with_cache(cache_dir)
}

/// What the data checks read from one `.kn5` of the model table: its mesh count, the `AC_*`
/// dummies and the surface keys its meshes name.
#[derive(Debug, Default)]
struct FileScan {
    meshes: usize,
    dummies: BTreeMap<String, [f32; 3]>,
    facing: BTreeMap<String, [f32; 2]>,
    surfaces_used: BTreeSet<String>,
    /// Why the walk stopped early, when it did. What was read before it is kept.
    error: Option<String>,
}

/// The `.kn5` side of the data audit, read in one walk per file that other checks can share.
///
/// [`DataKn5Pass::files`] lists the files the data checks read; [`DataKn5Pass::walk`] reads one,
/// feeding any other visitor in the same walk; [`DataKn5Pass::finish`] runs the checks. The result
/// is the one [`audit_track_data`] gives, whatever else was read alongside.
pub struct DataKn5Pass {
    dir: PathBuf,
    /// The files `models.ini` loads, in its order.
    chunks: Vec<PathBuf>,
    /// The file the report names when the walk finds no drivable mesh.
    main_chunk: Option<PathBuf>,
    /// Every `.kn5` at the root, where the cameras look for the ground under them.
    probe_files: Vec<PathBuf>,
    /// Where the cameras stand, read ahead from `data/cameras.ini`.
    camera_positions: Vec<[f32; 3]>,
    /// Highest ground mesh right under each of `camera_positions`.
    camera_ground: Vec<f32>,
    scans: BTreeMap<PathBuf, FileScan>,
    /// The drivable triangles of every file walked, as one surface.
    ///
    /// A track exported one cell per file keeps a slice of the carriageway in each of them, so the
    /// road the AI line runs on and the cameras look at is only whole when the files are read
    /// together: a surface read from one of them answers for the cells it covers and for nothing
    /// else.
    road: RoadCollector,
    /// The lane of every file walked: the same carriageway without the paving and the loose bands
    /// drawn beside it. It is what the side distances of the AI line are measured against.
    lane: LaneCollector,
    /// Files walked for the road.
    road_files: usize,
    walked: BTreeSet<PathBuf>,
}

impl DataKn5Pass {
    pub fn new(dir: &Path) -> Self {
        let chunks = read_models_ini(dir, &mut DataAuditReport::default());
        let main_chunk = chunks
            .iter()
            .find(|path| is_main_chunk(path))
            .or_else(|| chunks.first())
            .cloned();
        let probe_files: Vec<PathBuf> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|entry| entry.path())
            .filter(|path| path.extension().and_then(|e| e.to_str()) == Some("kn5"))
            .collect();
        let camera_positions = read_camera_positions(dir);
        let camera_ground = vec![f32::NEG_INFINITY; camera_positions.len()];
        Self {
            dir: dir.to_path_buf(),
            chunks,
            main_chunk,
            probe_files,
            camera_positions,
            camera_ground,
            scans: BTreeMap::new(),
            road: RoadCollector::default(),
            lane: LaneCollector::default(),
            road_files: 0,
            walked: BTreeSet::new(),
        }
    }

    /// The files the data checks read: the model table, then any other `.kn5` at the root.
    pub fn files(&self) -> Vec<PathBuf> {
        let mut files = self.chunks.clone();
        for path in &self.probe_files {
            if !files.contains(path) {
                files.push(path.clone());
            }
        }
        files
    }

    /// Walks the `.kn5` at `path` once, taking what the data checks need from it (nothing if it
    /// is not one of [`DataKn5Pass::files`] or was walked already) and feeding `others` in the
    /// same walk. The error is the walk's: the data checks record it as their own.
    pub fn walk(
        &mut self,
        path: &Path,
        others: &mut [&mut dyn terracorsa_ac_formats::kn5_read::Kn5Visitor],
    ) -> terracorsa_ac_formats::Result<()> {
        use terracorsa_ac_formats::kn5_read::{visit_kn5_read_ahead, Kn5Fanout, Kn5Visitor};

        let first = !self.walked.contains(path);
        self.walked.insert(path.to_path_buf());
        let scan_it = first && self.chunks.iter().any(|chunk| chunk == path);
        // Every file the checks read is asked for its drivable meshes: the road of a track cut into
        // one file per cell is spread over all of them.
        let road_it = first;
        let probe_it = first
            && !self.camera_positions.is_empty()
            && self.probe_files.iter().any(|file| file == path);

        let mut scan = Scan::default();
        // Taken out for the walk, so this file adds its triangles to the ones already read and the
        // surface is put back once the read is over.
        let mut road = std::mem::take(&mut self.road);
        let mut lane = std::mem::take(&mut self.lane);
        let mut probe = GroundProbe {
            cameras: &self.camera_positions,
            highest: vec![f32::NEG_INFINITY; self.camera_positions.len()],
        };
        let mut visitors: Vec<&mut dyn Kn5Visitor> = Vec::new();
        if scan_it {
            visitors.push(&mut scan);
        }
        if road_it {
            visitors.push(&mut road);
            visitors.push(&mut lane);
        }
        if probe_it {
            visitors.push(&mut probe);
        }
        for other in others.iter_mut() {
            visitors.push(&mut **other);
        }
        let result = if visitors.is_empty() {
            Ok(())
        } else {
            visit_kn5_read_ahead(path, &mut Kn5Fanout::new(&mut visitors)).map(|_stats| ())
        };
        drop(visitors);

        if scan_it {
            let mut found = scan.found;
            found.error = result.as_ref().err().map(|error| error.to_string());
            self.scans.insert(path.to_path_buf(), found);
        }
        if road_it {
            self.road_files += 1;
        }
        self.road = road;
        self.lane = lane;
        if probe_it {
            // The highest ground wins, whatever the file it is in.
            for (kept, found) in self.camera_ground.iter_mut().zip(&probe.highest) {
                if *found > *kept {
                    *kept = *found;
                }
            }
        }
        result
    }

    /// Runs every data check with what the walks found.
    pub fn finish(self) -> Result<DataAuditReport, String> {
        self.finish_with_cache(None)
    }

    /// Same as [`DataKn5Pass::finish`] with the cache the map checks read their regions from.
    pub fn finish_with_cache(
        mut self,
        cache_dir: Option<&Path>,
    ) -> Result<DataAuditReport, String> {
        let dir = self.dir.clone();
        let dir = dir.as_path();
        // A file listed but never walked is walked now, so the checks always see every file.
        for path in self.files() {
            if !self.walked.contains(&path) {
                let _ = self.walk(&path, &mut []);
            }
        }
        let mut report = DataAuditReport::default();

        let chunks = read_models_ini(dir, &mut report);
        let mut dummy_names: BTreeMap<String, [f32; 3]> = BTreeMap::new();
        let mut dummy_facing: BTreeMap<String, [f32; 2]> = BTreeMap::new();
        let mut surfaces_used: BTreeSet<String> = BTreeSet::new();
        for chunk in &chunks {
            report.summary.checks += 1;
            let Some(scan) = self.scans.remove(chunk) else {
                continue;
            };
            // Merged file after file in the order of the table, so a dummy named in two files
            // keeps the one of the last, as when the files were walked in that order.
            dummy_names.extend(scan.dummies);
            dummy_facing.extend(scan.facing);
            surfaces_used.extend(scan.surfaces_used);
            match scan.error {
                None => report.summary.meshes += scan.meshes,
                Some(error) => report.push(Finding::error(
                    "kn5/unreadable",
                    chunk.display().to_string(),
                    format!("cannot walk the node tree: {error}"),
                )),
            }
        }
        report.summary.kn5_files = chunks.len();
        report.summary.dummies = dummy_names.len();
        report.summary.surfaces_used = surfaces_used.iter().cloned().collect();
        report.dummy_names = dummy_names;
        report.dummy_facing = dummy_facing;

        let camera_ground = CameraGround {
            positions: std::mem::take(&mut self.camera_positions),
            highest: std::mem::take(&mut self.camera_ground),
        };
        let main_chunk = self.main_chunk.take();
        // No file walked for the road is "no road read at all"; a walk that found no drivable mesh
        // leaves an empty surface, which the checks name as the mesh they miss.
        let road = if self.road_files > 0 {
            Some(self.road.finish())
        } else {
            None
        };
        let lane = road.as_ref().map(|_| self.lane.finish());
        audit_with_kn5_read(
            dir,
            report,
            main_chunk.as_deref(),
            road,
            lane,
            &camera_ground,
            cache_dir,
        )
    }
}

/// Highest ground mesh under each camera position, as the walks found it.
struct CameraGround {
    positions: Vec<[f32; 3]>,
    highest: Vec<f32>,
}

impl CameraGround {
    /// The ground under the camera standing at `position`, `-inf` when no ground mesh covers it.
    fn under(&self, position: [f32; 3]) -> f32 {
        let bits = position.map(f32::to_bits);
        self.positions
            .iter()
            .position(|p| p.map(f32::to_bits) == bits)
            .map(|index| self.highest[index])
            .unwrap_or(f32::NEG_INFINITY)
    }
}

/// The `POSITION` of every `[CAMERA_n]` of `data/cameras.ini`, read the way
/// [`check_cameras`] reads it, so the ground under them can be found in the walk over the files.
fn read_camera_positions(track: &Path) -> Vec<[f32; 3]> {
    let Ok(text) = std::fs::read_to_string(track.join("data").join("cameras.ini")) else {
        return Vec::new();
    };
    let ini = Ini::parse(&text);
    let mut positions = Vec::new();
    for (section, pairs) in &ini.sections {
        if !section.to_ascii_uppercase().starts_with("CAMERA_") {
            continue;
        }
        let Some(value) = pairs
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case("POSITION"))
            .map(|(_, v)| v.trim().to_string())
        else {
            continue;
        };
        let parts: Option<Vec<f32>> = value
            .split(',')
            .map(|part| part.trim().parse::<f32>().ok())
            .collect();
        if let Some(parts) = parts {
            if parts.len() == 3 {
                let position = [parts[0], parts[1], parts[2]];
                let bits = position.map(f32::to_bits);
                if !positions
                    .iter()
                    .any(|p: &[f32; 3]| p.map(f32::to_bits) == bits)
                {
                    positions.push(position);
                }
            }
        }
    }
    positions
}

/// The checks of [`audit_track_data`] once the `.kn5` files have been read.
fn audit_with_kn5_read(
    dir: &Path,
    mut report: DataAuditReport,
    main_chunk: Option<&Path>,
    road: Option<RoadSurface>,
    lane: Option<RoadSurface>,
    camera_ground: &CameraGround,
    cache_dir: Option<&Path>,
) -> Result<DataAuditReport, String> {
    let surfaces_used: BTreeSet<String> = report.summary.surfaces_used.iter().cloned().collect();
    let timer = crate::audit::PhaseTimer::start();
    let surfaces = check_surfaces(dir, &surfaces_used, &mut report);
    let projection = check_map(dir, &mut report);
    match &road {
        Some(road) if road.triangle_count() == 0 => report.push(Finding::error(
            "kn5/no-road",
            main_chunk.map(|p| p.display().to_string()).unwrap_or_default(),
            "no mesh is named like a drivable surface (digits + ROAD, DIRT, GRAVEL, SAND or PAVEMENT)",
        )),
        None => report.push(Finding::error(
            "kn5/no-road",
            main_chunk.map(|p| p.display().to_string()).unwrap_or_default(),
            "the main .kn5 has no drivable surface mesh",
        )),
        _ => {}
    }
    timer.lap("data: surfaces and map");

    let timer = crate::audit::PhaseTimer::start();
    let dummies = report.dummy_names.clone();
    let ai = check_ai(dir, road.as_ref(), lane.as_ref(), &dummies, &mut report);
    timer.lap("data: ai line");
    let timer = crate::audit::PhaseTimer::start();
    if let (Some(road), Some(ai)) = (road.as_ref(), ai.as_ref()) {
        check_ai_road(road, ai, &mut report);
    }
    timer.lap("data: surface under the line");
    // The card is named from where the stage starts, so the city check reads the map around the
    // head of the AI line, not around the middle of the box.
    let city_place = card_city_place(dir, ai.as_ref(), cache_dir);
    let timer = crate::audit::PhaseTimer::start();
    let run = check_ui(dir, city_place.as_deref(), &mut report);
    timer.lap("data: ini files");
    check_dummies(
        &report.dummy_names.clone(),
        &report.dummy_facing.clone(),
        road.as_ref(),
        ai.as_ref(),
        run.as_deref(),
        &mut report,
    );
    timer.lap("data: dummies");
    let timer = crate::audit::PhaseTimer::start();
    if let Some(ai) = &ai {
        check_cameras(dir, ai, road.as_ref(), camera_ground, &mut report);
    }
    timer.lap("data: cameras");
    let timer = crate::audit::PhaseTimer::start();
    if let Some(projection) = &projection {
        check_map_png(dir, projection, ai.as_ref(), &mut report);
    }
    check_ext_config(dir, &mut report);
    timer.lap("data: map and ext_config");

    report.summary.surfaces_defined = surfaces.len();
    report.surfaces = surfaces;
    Ok(report)
}

/// `models.ini` and the `.kn5` files it names, in the order the game loads them.
fn read_models_ini(track: &Path, report: &mut DataAuditReport) -> Vec<PathBuf> {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("models.ini")) else {
        report.push(Finding::error(
            "models/missing",
            "models.ini",
            "no models.ini: the game does not know which .kn5 files make the track",
        ));
        return list_kn5(track);
    };
    let ini = Ini::parse(&text);
    let mut files = Vec::new();
    let models: Vec<&(String, Vec<(String, String)>)> = ini
        .sections
        .iter()
        .filter(|(name, _)| name.to_ascii_uppercase().starts_with("MODEL_"))
        .collect();
    report.summary.checks += 1;
    if models.is_empty() {
        report.push(Finding::error(
            "models/no-model",
            "models.ini",
            "no [MODEL_n] section: the track loads nothing",
        ));
    }
    for (section, entries) in models {
        report.summary.checks += 1;
        for key in ["FILE", "POSITION", "ROTATION", "LOD_IN", "LOD_OUT"] {
            if !entries.iter().any(|(k, _)| k.eq_ignore_ascii_case(key)) {
                report.push(Finding::error(
                    "models/missing-key",
                    format!("models.ini [{section}]"),
                    format!("{key} is missing"),
                ));
            }
        }
        let Some(file) = ini.get(section, "FILE") else {
            continue;
        };
        let full = track.join(file);
        if !full.is_file() {
            report.push(Finding::error(
                "models/missing-file",
                format!("models.ini [{section}]"),
                format!("FILE={file} does not exist in the folder"),
            ));
        } else if !files.contains(&full) {
            files.push(full);
        }
        let lod_in = ini.get(section, "LOD_IN").and_then(|v| v.parse::<f32>().ok());
        let lod_out = ini.get(section, "LOD_OUT").and_then(|v| v.parse::<f32>().ok());
        if let (Some(lod_in), Some(lod_out)) = (lod_in, lod_out) {
            if lod_out > 0.0 && lod_out <= lod_in {
                report.push(Finding::error(
                    "models/lod-window",
                    format!("models.ini [{section}]"),
                    format!("LOD_OUT ({lod_out}) must be beyond LOD_IN ({lod_in})"),
                ));
            }
        }
    }
    if files.is_empty() {
        return list_kn5(track);
    }
    files
}

/// The `.kn5` files at the root of `track`, sorted, for a folder without a usable `models.ini`.
fn list_kn5(track: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(track)
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.path())
        .filter(|path| {
            path.is_file() && path.extension().and_then(|e| e.to_str()) == Some("kn5")
        })
        .collect();
    files.sort();
    files
}

/// `true` when `path` is the chunk that carries the drivable geometry rather than the terrain or
/// the shared texture table.
fn is_main_chunk(path: &Path) -> bool {
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    !name.contains("terrain") && !name.contains("shared") && !name.contains("textures")
}

/// [`terracorsa_ac_formats::kn5_read::Kn5Visitor`] collecting the `AC_*` dummies of one `.kn5`
/// and the surface keys its meshes name.
#[derive(Default)]
struct Scan {
    found: FileScan,
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for Scan {
    fn wants_mesh(&mut self, name: &str) -> bool {
        self.found.meshes += 1;
        if let Some(key) = mesh_surface_key(name) {
            if !key.is_empty() {
                self.found.surfaces_used.insert(key.to_string());
            }
        }
        // Only the names matter here: the geometry stays on disk.
        false
    }

    fn mesh(
        &mut self,
        _name: &str,
        _positions: &[[f32; 3]],
        _indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        Ok(())
    }

    fn dummy(&mut self, name: &str, transform: [f32; 16]) {
        if !name.starts_with("AC_") {
            return;
        }
        self.found
            .dummies
            .insert(name.to_string(), [transform[12], transform[13], transform[14]]);
        // Row 2 of the 4 × 4 is the local `+Z`, the direction the car is placed along.
        let (x, z) = (transform[8], transform[10]);
        let length = (x * x + z * z).sqrt().max(1e-6);
        self.found
            .facing
            .insert(name.to_string(), [x / length, z / length]);
    }
}

/// Reads `data/surfaces.ini` and checks every rule a surface block has to obey.
fn check_surfaces(
    track: &Path,
    used: &BTreeSet<String>,
    report: &mut DataAuditReport,
) -> Vec<SurfaceEntry> {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("data").join("surfaces.ini")) else {
        report.push(Finding::error(
            "surfaces/missing",
            "data/surfaces.ini",
            "missing: a mesh named after a surface key has no friction of its own",
        ));
        return Vec::new();
    };
    let ini = Ini::parse(&text);
    let mut entries = Vec::new();
    let mut seen: BTreeMap<String, String> = BTreeMap::new();
    let extended_physics = text.contains("ALLOW_TRACK_SCRIPTS=1");

    for (section, pairs) in &ini.sections {
        if !section.to_ascii_uppercase().starts_with("SURFACE") {
            continue;
        }
        report.summary.checks += 1;
        let area = format!("data/surfaces.ini [{section}]");
        for key in SURFACE_REQUIRED_KEYS {
            if !pairs.iter().any(|(k, _)| k.eq_ignore_ascii_case(key)) {
                report.push(Finding::error(
                    "surfaces/missing-key",
                    area.clone(),
                    format!("{key} is missing"),
                ));
            }
        }
        for (key, _) in pairs {
            let upper = key.to_ascii_uppercase();
            if !SURFACE_REQUIRED_KEYS.contains(&upper.as_str())
                && !SURFACE_CSP_KEYS.contains(&upper.as_str())
            {
                report.push(Finding::warning(
                    "surfaces/unknown-key",
                    area.clone(),
                    format!("{key} is not a key AC or CSP reads"),
                ));
            }
        }

        let number = |key: &str| -> Option<f32> {
            ini.get(section, key).and_then(|raw| raw.trim().parse().ok())
        };
        let key = ini
            .get(section, "KEY")
            .map(|k| k.trim().to_ascii_uppercase())
            .unwrap_or_default();
        if key.is_empty() {
            report.push(Finding::error(
                "surfaces/no-key",
                area.clone(),
                "KEY is empty: no mesh can name this surface",
            ));
        } else if let Some(previous) = seen.insert(key.clone(), section.clone()) {
            report.push(Finding::error(
                "surfaces/duplicate-key",
                area.clone(),
                format!("KEY={key} is already defined in [{previous}]"),
            ));
        }
        if key == "WALL" {
            report.push(Finding::error(
                "surfaces/wall-declared",
                area.clone(),
                "declaring WALL makes every 1WALL_* mesh a drivable surface instead of a solid wall",
            ));
        }

        let friction = number("FRICTION");
        let damping = number("DAMPING");
        let valid = number("IS_VALID_TRACK");
        let pitlane = number("IS_PITLANE");
        let dirt = number("DIRT_ADDITIVE");
        let sin_height = number("SIN_HEIGHT");
        let sin_length = number("SIN_LENGTH");
        let vibration_gain = number("VIBRATION_GAIN");
        let vibration_length = number("VIBRATION_LENGTH");

        for (name, value, low, high) in [
            ("FRICTION", friction, 0.3_f32, 1.2_f32),
            ("DAMPING", damping, 0.0, 1.0),
            ("DIRT_ADDITIVE", dirt, 0.0, 1.0),
            ("SIN_HEIGHT", sin_height, 0.0, 0.08),
            ("SIN_LENGTH", sin_length, 0.0, 4.0),
            ("VIBRATION_GAIN", vibration_gain, 0.0, 1.0),
            ("VIBRATION_LENGTH", vibration_length, 0.0, 2.0),
        ] {
            if let Some(value) = value {
                if !(low..=high).contains(&value) {
                    report.push(Finding::error(
                        "surfaces/range",
                        area.clone(),
                        format!("{name}={value} is outside {low}..={high}"),
                    ));
                }
            }
        }
        for (name, value) in [("IS_VALID_TRACK", valid), ("IS_PITLANE", pitlane)] {
            if let Some(value) = value {
                if value != 0.0 && value != 1.0 {
                    report.push(Finding::error(
                        "surfaces/flag",
                        area.clone(),
                        format!("{name} is a 0/1 flag, found {value}"),
                    ));
                }
            }
        }
        // AC multiplies the two into one wave: either alone is a block that does nothing.
        if let (Some(height), Some(length)) = (sin_height, sin_length) {
            if height > 0.0 && length <= 0.0 {
                report.push(Finding::error(
                    "surfaces/sin-pair",
                    area.clone(),
                    "SIN_HEIGHT is set but SIN_LENGTH is zero: no bump is generated",
                ));
            } else if length > 0.0 && height <= 0.0 {
                report.push(Finding::warning(
                    "surfaces/sin-pair",
                    area.clone(),
                    "SIN_LENGTH is set but SIN_HEIGHT is zero: no bump is generated",
                ));
            }
        }
        if valid == Some(0.0) && (key == "ROAD" || key == "PITLANE") {
            report.push(Finding::error(
                "surfaces/drivable-invalid",
                area.clone(),
                "KEY=ROAD/PITLANE must be IS_VALID_TRACK=1 or the lap never validates",
            ));
        }
        if key == "GRASS" && valid == Some(1.0) {
            report.push(Finding::error(
                "surfaces/grass-valid",
                area.clone(),
                "GRASS with IS_VALID_TRACK=1 lets a cut across the verge keep the lap",
            ));
        }
        if key == "PITLANE" && pitlane == Some(0.0) {
            report.push(Finding::error(
                "surfaces/pitlane-flag",
                area.clone(),
                "KEY=PITLANE with IS_PITLANE=0 does not enforce the pit speed limit",
            ));
        }
        // CSP parses `WAV_PITCH` as an integer unless it carries the `extended-` prefix, which is
        // also the switch that turns the track's custom physics on.
        if let Some(pitch) = ini.get(section, "WAV_PITCH") {
            let pitch = pitch.trim();
            if !pitch.is_empty() && pitch.parse::<f32>().is_err() {
                if !pitch.starts_with("extended-") {
                    report.push(Finding::error(
                        "surfaces/wav-pitch",
                        area.clone(),
                        format!("WAV_PITCH={pitch} is neither a number nor extended-<n>"),
                    ));
                } else if !extended_physics {
                    report.push(Finding::error(
                        "surfaces/wav-pitch",
                        area.clone(),
                        "WAV_PITCH=extended-* without [_SCRIPTING_PHYSICS] ALLOW_TRACK_SCRIPTS=1",
                    ));
                }
            }
        }

        let ext = ini
            .get(section, "_EXT_SURFACE_TYPE")
            .map(|value| value.trim().to_ascii_uppercase());
        if let Some(ext) = &ext {
            if !CSP_SURFACE_TYPES.contains(&ext.as_str()) {
                report.push(Finding::error(
                    "surfaces/ext-type",
                    area.clone(),
                    format!(
                        "_EXT_SURFACE_TYPE={ext} is not one of {}",
                        CSP_SURFACE_TYPES.join(", ")
                    ),
                ));
            }
        }

        entries.push(SurfaceEntry {
            section: section.clone(),
            key,
            friction: friction.unwrap_or(0.0),
            damping: damping.unwrap_or(0.0),
            is_valid_track: valid.unwrap_or(0.0) as i32,
            is_pitlane: pitlane.unwrap_or(0.0) as i32,
            dirt_additive: dirt.unwrap_or(0.0),
            sin_height: sin_height.unwrap_or(0.0),
            sin_length: sin_length.unwrap_or(0.0),
            vibration_gain: vibration_gain.unwrap_or(0.0),
            vibration_length: vibration_length.unwrap_or(0.0),
            ext_surface_type: ext,
        });
    }

    report.summary.checks += 1;
    if entries.is_empty() {
        report.push(Finding::error(
            "surfaces/no-block",
            "data/surfaces.ini",
            "no [SURFACE_n] block",
        ));
    }
    // Both directions of the mesh-name / surface-table agreement. `WALL` is the one key that must
    // stay undefined and is therefore never reported as missing.
    for key in used {
        report.summary.checks += 1;
        if key == "WALL" || seen.contains_key(key) {
            continue;
        }
        report.push(Finding::warning(
            "surfaces/used-but-undefined",
            "data/surfaces.ini",
            format!(
                "a mesh is named after the surface {key} but no [SURFACE_n] defines it: the game \
                 falls back to its own defaults for that mesh"
            ),
        ));
    }
    for key in seen.keys() {
        report.summary.checks += 1;
        if !used.contains(key) {
            report.push(Finding::warning(
                "surfaces/defined-but-unused",
                "data/surfaces.ini",
                format!("KEY={key} is defined but no mesh uses it"),
            ));
        }
    }
    entries
}

/// A `data/map.ini` projection: the numbers `map.png` is drawn with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapProjectionValues {
    pub width: f32,
    pub height: f32,
    pub scale_factor: f32,
    pub x_offset: f32,
    pub z_offset: f32,
}

impl MapProjectionValues {
    /// Pixel of a world `(x, z)`, the inverse of what the exporter writes.
    pub fn world_to_pixel(&self, x: f32, z: f32) -> (f32, f32) {
        (
            (x + self.x_offset) / self.scale_factor,
            (z + self.z_offset) / self.scale_factor,
        )
    }
}

/// Reads `data/map.ini` and checks the keys the game reads.
fn check_map(track: &Path, report: &mut DataAuditReport) -> Option<MapProjectionValues> {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("data").join("map.ini")) else {
        report.push(Finding::error(
            "map/missing",
            "data/map.ini",
            "missing: the minimap and the map Content Manager draws are empty",
        ));
        return None;
    };
    let ini = Ini::parse(&text);
    let number = |key: &str| ini.get("PARAMETERS", key).and_then(|v| v.parse::<f32>().ok());
    for key in [
        "WIDTH",
        "HEIGHT",
        "MARGIN",
        "SCALE_FACTOR",
        "X_OFFSET",
        "Z_OFFSET",
        "DRAWING_SIZE",
    ] {
        report.summary.checks += 1;
        if ini.get("PARAMETERS", key).is_none() {
            report.push(Finding::error(
                "map/missing-key",
                "data/map.ini",
                format!("[PARAMETERS] {key} is missing"),
            ));
        }
    }
    let (Some(width), Some(height), Some(scale_factor)) =
        (number("WIDTH"), number("HEIGHT"), number("SCALE_FACTOR"))
    else {
        return None;
    };
    report.summary.checks += 2;
    if width <= 0.0 || height <= 0.0 {
        report.push(Finding::error(
            "map/size",
            "data/map.ini",
            format!("WIDTH={width} HEIGHT={height}: the canvas has no area"),
        ));
    }
    if scale_factor <= 0.0 {
        report.push(Finding::error(
            "map/scale",
            "data/map.ini",
            format!("SCALE_FACTOR={scale_factor} must be positive"),
        ));
        return None;
    }
    Some(MapProjectionValues {
        width,
        height,
        scale_factor,
        x_offset: number("X_OFFSET")?,
        z_offset: number("Z_OFFSET")?,
    })
}

/// Reads `map.png` and checks it against `data/map.ini` and the route.
fn check_map_png(
    track: &Path,
    projection: &MapProjectionValues,
    ai: Option<&AiCheck>,
    report: &mut DataAuditReport,
) {
    report.summary.checks += 1;
    let Ok(bytes) = std::fs::read(track.join("map.png")) else {
        report.push(Finding::error(
            "map/no-png",
            "map.png",
            "missing: map.ini describes a picture that is not there",
        ));
        return;
    };
    let Ok((width, height, _)) = terracorsa_ac_formats::dds::decode_image_rgba8(&bytes) else {
        report.push(Finding::error(
            "map/png-unreadable",
            "map.png",
            "the image does not decode",
        ));
        return;
    };
    report.summary.checks += 1;
    if (width as f32 - projection.width).abs() > 1.5
        || (height as f32 - projection.height).abs() > 1.5
    {
        report.push(Finding::error(
            "map/size-mismatch",
            "map.png",
            format!(
                "the image is {width}x{height} but map.ini frames {}x{}",
                projection.width, projection.height
            ),
        ));
    }
    let Some(ai) = ai else {
        return;
    };
    let mut outside = 0usize;
    for point in &ai.points {
        let (px, pz) = projection.world_to_pixel(point[0], point[2]);
        if px < 0.0 || pz < 0.0 || px > width as f32 || pz > height as f32 {
            outside += 1;
        }
    }
    report.summary.checks += 1;
    if outside > 0 {
        report.push(Finding::error(
            "map/route-outside",
            "data/map.ini",
            format!(
                "{outside} AI points fall outside the {width}x{height} canvas: the drawn route \
                 leaves the map"
            ),
        ));
    }
}

/// Settlement that names the card's city for the track in `track`, read from the regions of the
/// cache (`None` when none is installed or nothing is close enough).
///
/// The card is about a place, and the export carries two pieces that say which one: the geotag is
/// the origin of the local metres everything else is written in, and the first point of the AI
/// line is where the stage starts — the same anchor the build names the card from. The audit asks
/// the offline region store the build reads, so a card that leaves the city empty on a track with a
/// village next door is told about it instead of silently passing.
fn card_city_place(track: &Path, ai: Option<&AiCheck>, cache_dir: Option<&Path>) -> Option<String> {
    let text = std::fs::read_to_string(track.join("ui").join("ui_track.json")).ok()?;
    let json = serde_json::from_str::<serde_json::Value>(&text).ok()?;
    let tag = json.get("geotags")?.as_array()?.first()?.as_str()?;
    let parts: Vec<&str> = tag.split(',').map(str::trim).collect();
    if parts.len() != 2 {
        return None;
    }
    let (lat, lon) = (parts[0].parse::<f64>().ok()?, parts[1].parse::<f64>().ok()?);
    let root = cache_dir
        .map(Path::to_path_buf)
        .unwrap_or_else(terracorsa_core_geo::providers::cache::default_geo_cache_dir);
    let store = terracorsa_core_geo::providers::regions::RegionStore::from_cache_dir(&root);
    let proj = terracorsa_core_geo::proj::LocalProjection::new(lat, lon).ok()?;
    let anchor = ai
        .and_then(|ai| ai.points.first().copied())
        .map(|point| [point[0] as f64, point[2] as f64])
        .unwrap_or([0.0, 0.0]);
    let places = crate::card_place::settlements_around(&store, &proj, anchor);
    crate::card_place::card_city(&places, anchor)
}

/// True when the text of the country field looks like an ISO 3166 alpha-2 code (`ES`, `FR`)
/// instead of a country name.
fn is_country_code(text: &str) -> bool {
    text.len() == 2 && text.chars().all(|letter| letter.is_ascii_uppercase())
}

/// Reads `ui/ui_track.json` and checks the fields Content Manager shows, returning the `run` value.
///
/// `city_place` is the settlement of the map the card should be naming, when the regions on disk
/// know one: an empty city is then an error rather than the warning a converted layout deserves.
fn check_ui(track: &Path, city_place: Option<&str>, report: &mut DataAuditReport) -> Option<String> {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("ui").join("ui_track.json")) else {
        report.push(Finding::error(
            "ui/missing",
            "ui/ui_track.json",
            "missing: the track shows no name, length or country in the menus",
        ));
        return None;
    };
    let Ok(json) = serde_json::from_str::<serde_json::Value>(&text) else {
        report.push(Finding::error(
            "ui/unparsable",
            "ui/ui_track.json",
            "the file is not valid JSON",
        ));
        return None;
    };
    let is_empty = |field: &str| match json.get(field) {
        None | Some(serde_json::Value::Null) => true,
        Some(serde_json::Value::String(text)) => text.trim().is_empty(),
        Some(serde_json::Value::Array(items)) => items.is_empty(),
        _ => false,
    };
    for field in UI_TRACK_REQUIRED_FIELDS {
        report.summary.checks += 1;
        if is_empty(field) {
            report.push(Finding::error(
                "ui/field",
                "ui/ui_track.json",
                format!("{field} is missing or empty"),
            ));
        }
    }
    for field in UI_TRACK_OPTIONAL_FIELDS {
        if field == "city" && city_place.is_some() {
            // The card had a place to write; the check below says so and says which one.
            continue;
        }
        report.summary.checks += 1;
        if is_empty(field) {
            report.push(Finding::warning(
                "ui/optional-field",
                "ui/ui_track.json",
                format!("{field} is empty: the card shows a gap where other tracks write it"),
            ));
        }
    }
    if let Some(place) = city_place {
        report.summary.checks += 1;
        if is_empty("city") {
            // A warning and not an error: the region cache tells what the map around the start of
            // the line knows, which is what the build names the card from, but a track whose data
            // is not from that map (a synthetic scene, a converted layout) may still be right to
            // leave it empty.
            report.push(Finding::warning(
                "ui/city-place",
                "ui/ui_track.json",
                format!(
                    "city is empty although the map has a place to name ({place}): the card shows \
                     a gap where other tracks write it"
                ),
            ));
        }
    }
    // The country is free text Content Manager groups tracks by: empty leaves the track out of
    // every group, and a bare code puts it in a group of its own that no other track shares.
    report.summary.checks += 1;
    let country = json
        .get("country")
        .and_then(|value| value.as_str())
        .map(str::trim);
    match country {
        None | Some("") => report.push(Finding::warning(
            "ui/country-empty",
            "ui/ui_track.json",
            "country is empty: the menus group tracks by it, so this one falls into no group",
        )),
        Some(code) if is_country_code(code) => report.push(Finding::warning(
            "ui/country-code",
            "ui/ui_track.json",
            format!(
                "country=\"{code}\" is a country code: the menus group tracks by the country name"
            ),
        )),
        Some(_) => {}
    }
    if let Some(pitboxes) = json.get("pitboxes").and_then(|v| v.as_str()) {
        report.summary.checks += 1;
        if pitboxes.trim().parse::<u32>().is_err() {
            report.push(Finding::error(
                "ui/pitboxes",
                "ui/ui_track.json",
                format!("pitboxes=\"{pitboxes}\" is not a number of slots"),
            ));
        }
    }
    if let Some(length) = json.get("length").and_then(|v| v.as_str()) {
        report.summary.checks += 1;
        let digits = length.trim().trim_end_matches(['m', 'M']).trim();
        if digits.parse::<f32>().is_err() {
            report.push(Finding::error(
                "ui/length",
                "ui/ui_track.json",
                format!("length=\"{length}\" is not a distance in metres"),
            ));
        }
    }
    if let Some(geotags) = json.get("geotags").and_then(|v| v.as_array()) {
        for tag in geotags {
            let Some(tag) = tag.as_str() else { continue };
            report.summary.checks += 1;
            let parts: Vec<&str> = tag.split(',').map(str::trim).collect();
            let ok = parts.len() == 2
                && parts[0].parse::<f64>().is_ok()
                && parts[1].parse::<f64>().is_ok();
            if !ok {
                report.push(Finding::error(
                    "ui/geotags",
                    "ui/ui_track.json",
                    format!("geotags entry \"{tag}\" is not \"lat, lon\""),
                ));
            }
        }
    }
    json.get("run")
        .and_then(|v| v.as_str())
        .map(|run| run.trim().to_ascii_lowercase())
}
/// What the audit measured of the AI line, kept for the checks that need a route.
#[derive(Debug, Clone, Default)]
pub struct AiCheck {
    /// The spline points, in order.
    pub points: Vec<[f32; 3]>,
    /// Cumulative distance at each point, in metres.
    pub distance: Vec<f32>,
    /// Distance from each point of the line to the left edge of the road, as the file records it.
    pub side_left: Vec<f32>,
    /// Distance to the right edge.
    pub side_right: Vec<f32>,
    /// Speed at each point, in m/s.
    pub speed: Vec<f32>,
    /// Total length, in metres.
    pub length_m: f32,
}

impl AiCheck {
    /// The point nearest `(x, z)` on the X/Z plane, with the distance along at that point.
    fn nearest(&self, x: f32, z: f32) -> Option<(usize, f32)> {
        let mut best = f32::INFINITY;
        let mut found = None;
        for (index, point) in self.points.iter().enumerate() {
            let distance = (point[0] - x).squared() + (point[2] - z).squared();
            if distance < best {
                best = distance;
                found = Some((index, self.distance[index]));
            }
        }
        found
    }

    /// Forward direction of the line at point `index`, in the X/Z plane.
    fn forward(&self, index: usize) -> [f32; 2] {
        let next = (index + 1).min(self.points.len() - 1);
        let previous = index.saturating_sub(1);
        let dx = self.points[next][0] - self.points[previous][0];
        let dz = self.points[next][2] - self.points[previous][2];
        let length = (dx * dx + dz * dz).sqrt().max(1e-6);
        [dx / length, dz / length]
    }
}

/// Reads `ai/fast_lane.ai` (and `pit_lane.ai` when present) and checks the spline and its extras.
///
/// `road` is every surface the wheels may cross, which is what the profile under the line and the
/// paving of a square are read from; `lane` is the carriageway alone, which is what the side
/// distances have to describe.
fn check_ai(
    track: &Path,
    road: Option<&RoadSurface>,
    lane: Option<&RoadSurface>,
    dummies: &BTreeMap<String, [f32; 3]>,
    report: &mut DataAuditReport,
) -> Option<AiCheck> {
    report.summary.checks += 1;
    let ai_path = track.join("ai").join("fast_lane.ai");
    let Ok(spline) = terracorsa_ac_formats::read_ai_file(&ai_path) else {
        report.push(Finding::error(
            "ai/missing",
            "ai/fast_lane.ai",
            "missing or unreadable: the AI has no line to follow",
        ));
        return None;
    };
    let points: Vec<[f32; 3]> = spline.points.iter().map(|p| [p.x, p.y, p.z]).collect();
    let distance: Vec<f32> = spline.points.iter().map(|p| p.dist).collect();
    let length_m = distance.last().copied().unwrap_or(0.0);
    report.summary.ai_points = points.len();
    report.summary.ai_length_m = length_m;
    report.summary.checks += 1;
    if points.len() < 2 {
        report.push(Finding::error(
            "ai/points",
            "ai/fast_lane.ai",
            format!("{} points is not a line", points.len()),
        ));
        return None;
    }

    let mut previous = 0.0_f32;
    let mut out_of_order = 0usize;
    let mut spacing = Vec::with_capacity(points.len());
    for (index, &value) in distance.iter().enumerate() {
        if index > 0 {
            if value <= previous {
                out_of_order += 1;
            }
            spacing.push(value - previous);
        }
        previous = value;
    }
    report.summary.checks += 2;
    if distance[0].abs() > 1e-3 {
        report.push(Finding::error(
            "ai/first-distance",
            "ai/fast_lane.ai",
            format!("the first point sits at {:.3} m instead of 0", distance[0]),
        ));
    }
    if out_of_order > 0 {
        report.push(Finding::error(
            "ai/dist-monotonic",
            "ai/fast_lane.ai",
            format!("{out_of_order} points do not advance the accumulated distance"),
        ));
    }
    let min_spacing = spacing.iter().copied().fold(f32::INFINITY, f32::min);
    let max_spacing = spacing.iter().copied().fold(0.0_f32, f32::max);
    report.summary.checks += 1;
    if min_spacing < 0.4 || max_spacing > 3.0 {
        report.push(Finding::warning(
            "ai/spacing",
            "ai/fast_lane.ai",
            format!(
                "point spacing runs {min_spacing:.2}..{max_spacing:.2} m; AC resamples about one \
                 point per metre and zero-length segments break its normals"
            ),
        ));
    }

    let side_left: Vec<f32> = spline.extras.iter().map(|e| e.side_left).collect();
    let side_right: Vec<f32> = spline.extras.iter().map(|e| e.side_right).collect();
    let speed: Vec<f32> = spline.extras.iter().map(|e| e.speed).collect();
    report.summary.checks += 1;
    let min_side = side_left
        .iter()
        .chain(side_right.iter())
        .copied()
        .fold(f32::INFINITY, f32::min);
    if min_side < 0.5 {
        report.push(Finding::error(
            "ai/side",
            "ai/fast_lane.ai",
            format!("a side distance goes down to {min_side:.2} m"),
        ));
    }
    report.summary.checks += 2;
    let min_speed = speed.iter().copied().fold(f32::INFINITY, f32::min);
    let max_speed = speed.iter().copied().fold(0.0_f32, f32::max);
    if min_speed <= 0.5 {
        report.push(Finding::error(
            "ai/speed",
            "ai/fast_lane.ai",
            format!("a point asks for {min_speed:.2} m/s: the AI stops there"),
        ));
    }
    if max_speed > 90.0 {
        report.push(Finding::error(
            "ai/speed",
            "ai/fast_lane.ai",
            format!("{max_speed:.1} m/s is beyond what any car in the game reaches"),
        ));
    }

    // `direction` is the heading AC steers the AI by and `forward` the vector it keeps for the same
    // point: the two are written from the same value, so a difference between them is a bug on its
    // own. They are compared with the direction the line takes through the point — the chord of the
    // point before it and the one after it — separately, with the slack a one-metre sample of a
    // hairpin needs. The chord of three points either side is what a hairpin's own turn shows up in,
    // not the vector: on a bend of a few metres radius the tangent and the six-metre chord differ by
    // half a radian with nothing wrong, which is why the test is the two-metre one.
    let angle_gap = |a: f32, b: f32| -> f32 {
        let mut delta = a - b;
        while delta > std::f32::consts::PI {
            delta -= 2.0 * std::f32::consts::PI;
        }
        while delta < -std::f32::consts::PI {
            delta += 2.0 * std::f32::consts::PI;
        }
        delta.abs()
    };
    let chord_heading = |index: usize, reach: usize| -> f32 {
        let next = (index + reach).min(points.len() - 1);
        let previous = index.saturating_sub(reach);
        (points[next][0] - points[previous][0]).atan2(points[next][2] - points[previous][2])
    };
    let mut self_gap = 0.0_f32;
    let mut self_gap_at = 0.0_f32;
    let mut chord_gap = 0.0_f32;
    let mut chord_gap_at = 0.0_f32;
    for (index, extra) in spline.extras.iter().enumerate() {
        let forward_heading = extra.forward[0].atan2(extra.forward[2]);
        let self_delta = angle_gap(extra.direction, forward_heading);
        if self_delta > self_gap {
            self_gap = self_delta;
            self_gap_at = distance[index];
        }
        let chord_delta = angle_gap(forward_heading, chord_heading(index, 1));
        if chord_delta > chord_gap {
            chord_gap = chord_delta;
            chord_gap_at = distance[index];
        }
    }
    report.summary.checks += 2;
    if self_gap > AI_DIRECTION_SELF_TOLERANCE_RAD {
        report.push(Finding::error(
            "ai/direction",
            "ai/fast_lane.ai",
            format!(
                "the heading stored at {self_gap_at:.0} m is {self_gap:.2} rad off the forward vector stored at the same point"
            ),
        ));
    }
    if chord_gap > AI_DIRECTION_CHORD_TOLERANCE_RAD {
        report.push(Finding::warning(
            "ai/direction-chord",
            "ai/fast_lane.ai",
            format!(
                "the forward vector at {chord_gap_at:.0} m points {chord_gap:.2} rad away from the direction the points around it follow"
            ),
        ));
    }

    // The AI drives the line forwards and the game gives it no way to turn the car round on a lane,
    // so a stretch the line comes back over the other way, ten metres on but a couple of metres
    // aside, is a stretch the AI stops on. A road that turns a sharp corner reverses the direction
    // of travel too, but it takes the line away from where it was, which is what tells them apart.
    report.summary.checks += 1;
    let heading_of = |index: usize| -> [f32; 2] {
        let forward = spline.extras[index].forward;
        let length = (forward[0] * forward[0] + forward[2] * forward[2]).sqrt().max(1e-6);
        [forward[0] / length, forward[2] / length]
    };
    let reversal_cos = AI_REVERSAL_ANGLE_RAD.cos();
    let mut turns = 0usize;
    let mut first_turn = 0.0_f32;
    let mut inside = false;
    for index in 0..points.len() {
        let mut ahead = index;
        while ahead + 1 < points.len() && distance[ahead] - distance[index] < AI_REVERSAL_REACH_M {
            ahead += 1;
        }
        let reversed = ahead > index && {
            let here = heading_of(index);
            let there = heading_of(ahead);
            let apart = ((points[ahead][0] - points[index][0]).squared()
                + (points[ahead][2] - points[index][2]).squared())
            .sqrt();
            apart < AI_REVERSAL_APART_M && here[0] * there[0] + here[1] * there[1] < reversal_cos
        };
        if reversed && !inside {
            turns += 1;
            if turns == 1 {
                first_turn = distance[index];
            }
        }
        inside = reversed;
    }
    if turns > 0 {
        report.push(Finding::warning(
            "ai/reversal",
            "ai/fast_lane.ai",
            format!(
                "the line turns round on itself at {turns} places (first at {first_turn:.0} m): the AI \
                 has no way to turn a car round on a lane, so it stops or runs off there"
            ),
        ));
    }

    let check = AiCheck {
        points,
        distance,
        side_left,
        side_right,
        speed,
        length_m,
    };

    // The side distances against the lane the line drives on: the carriageway, asphalt or loose,
    // and not the paving of a sidewalk or the verge drawn beside it, which are not road the AI may
    // take. Only an overestimate is dangerous: an AI that believes it has road it does not have
    // drives off it, while a road wider than the line reports (a junction platform, a lay-by) costs
    // nothing. A left/right swap shows up as an asymmetry with the wrong sign.
    if let Some(lane) = lane {
        let mut over = Vec::new();
        let mut under = 0usize;
        let mut swapped = 0usize;
        let mut swap_at = 0.0_f32;
        let mut checked = 0usize;
        let mut worst = 0.0_f32;
        let mut worst_detail = String::new();
        let step = (check.points.len() / 400).max(1);
        for index in (0..check.points.len()).step_by(step) {
            let point = check.points[index];
            let Some(y_road) = lane.height(point[0], point[2], point[1]) else {
                continue;
            };
            let [fx, fz] = check.forward(index);
            let right = [-fz, fx];
            let Some(measured_left) = edge_distance(lane, point, [-right[0], -right[1]], y_road)
            else {
                continue;
            };
            let Some(measured_right) = edge_distance(lane, point, right, y_road) else {
                continue;
            };
            checked += 1;
            let (recorded_left, recorded_right) = (check.side_left[index], check.side_right[index]);
            let excess = (recorded_left - measured_left).max(recorded_right - measured_right);
            let spare = (measured_left - recorded_left).max(measured_right - recorded_right);
            if excess > AI_SIDE_TOLERANCE_M {
                over.push(check.distance[index]);
                if excess > worst {
                    worst = excess;
                    worst_detail = format!(
                        "at {:.0} m the line reports {recorded_left:.2}/{recorded_right:.2} m over a road that reaches {measured_left:.2}/{measured_right:.2} m",
                        check.distance[index]
                    );
                }
            }
            // A pair that is asymmetric has a side that must stay on the same hand once measured.
            if (recorded_left - recorded_right).abs() > AI_SIDE_SWAP_ASYMMETRY_M
                && (measured_left - measured_right).abs() > AI_SIDE_SWAP_ASYMMETRY_M
            {
                let reported = recorded_left > recorded_right;
                let measured = measured_left > measured_right;
                if reported != measured {
                    swapped += 1;
                    if swap_at == 0.0 {
                        swap_at = check.distance[index];
                    }
                }
            }
            if spare > AI_SIDE_TOLERANCE_M {
                under += 1;
            }
        }
        report.summary.checks += 3;
        if swapped > 0 {
            report.push(Finding::error(
                "ai/side-swapped",
                "ai/fast_lane.ai",
                format!(
                    "the left and right distances are on the wrong hands at {swapped} of {checked} sampled points (first at {swap_at:.0} m)"
                ),
            ));
        }
        if !over.is_empty() {
            let first = over.first().copied().unwrap_or(0.0);
            // One sample in four hundred is a junction mouth or a lay-by the mesh cuts; a share of
            // the route that claims road it does not have is the AI measuring the verge.
            let systematic = over.len() * 100 > checked;
            let message = format!(
                "of {checked} sampled points, {} claim more road than there is (first at \
                 {first:.0} m); worst overestimate {worst:.2} m: {worst_detail}",
                over.len()
            );
            report.push(if systematic {
                Finding::error("ai/side-vs-road", "ai/fast_lane.ai", message)
            } else {
                Finding::warning("ai/side-vs-road", "ai/fast_lane.ai", message)
            });
        }
        if under > 0 {
            report.push(Finding::warning(
                "ai/side-under",
                "ai/fast_lane.ai",
                format!(
                    "{under} of {checked} sampled points drive on a road wider than the side distances describe (junction platforms, lay-bys): the AI keeps to the middle"
                ),
            ));
        }
    }

    report.summary.checks += 1;
    check_pit_lane(track, road, dummies, &check, report);

    Some(check)
}

/// Step of the walk along the AI line that looks for the surface under it, in metres: the one the
/// drivability audit samples the profile at.
const AI_ROAD_SAMPLE_M: f32 = 1.0;

/// Checks that every metre of the AI line has drivable surface under it.
///
/// The line is where the car is driven, so a sample with no drivable triangle under it is a hole in
/// the road: the wheel finds nothing and the car drops through it. It is not what the side
/// distances measure — a stretch can have road beside the line and none under it, and the deck of a
/// bridge that does not meet the asphalt of its approach is exactly that. Each sample takes the
/// triangle nearest the line's own height, so the road passing under a bridge does not answer for
/// the deck.
fn check_ai_road(road: &RoadSurface, ai: &AiCheck, report: &mut DataAuditReport) {
    report.summary.checks += 1;
    let samples = crate::audit::sample_ai_line(&ai.points, road, AI_ROAD_SAMPLE_M);
    // The runs of consecutive samples with nothing under them: one hole is one stretch, however
    // many metres of line it takes.
    let mut stretches: Vec<[f32; 4]> = Vec::new();
    let mut missing = 0usize;
    for sample in samples.iter().filter(|sample| sample.y_road.is_none()) {
        missing += 1;
        match stretches.last_mut() {
            Some(stretch) if sample.s - stretch[1] <= 1.5 * AI_ROAD_SAMPLE_M => {
                stretch[1] = sample.s;
            }
            _ => stretches.push([sample.s, sample.s, sample.x, sample.z]),
        }
    }
    if stretches.is_empty() {
        return;
    }
    let first = stretches[0];
    let rest = if stretches.len() > 1 {
        format!(", and {} more", stretches.len() - 1)
    } else {
        String::new()
    };
    report.push(Finding::error(
        "ai/no-road",
        "ai/fast_lane.ai",
        format!(
            "{missing} samples of the line have no drivable surface under them, in {} stretches: \
             the first runs {:.0}-{:.0} m, at ({:.0}, {:.0}){rest}",
            stretches.len(),
            first[0],
            first[1],
            first[2],
            first[3]
        ),
    ));
}

/// Reads `ai/pit_lane.ai` and checks that it is a pit lane: a line that starts in a pit box, stays
/// on the carriageway and ends on the racing line.
///
/// A pit lane is the only file of the pack whose two ends are pieces of the track: the game drops
/// the car where the line begins and the AI leaves it along the file, so a line that starts beside
/// the boxes or stops in the middle of the tarmac describes a pit nobody can drive out of.
fn check_pit_lane(
    track: &Path,
    road: Option<&RoadSurface>,
    dummies: &BTreeMap<String, [f32; 3]>,
    fast_lane: &AiCheck,
    report: &mut DataAuditReport,
) {
    let Ok(pit) = terracorsa_ac_formats::read_ai_file(&track.join("ai").join("pit_lane.ai")) else {
        report.push(Finding::warning(
            "ai/no-pit-lane",
            "ai/pit_lane.ai",
            "missing: Content Manager draws no pit lane and the AI has none to leave the grid by",
        ));
        return;
    };
    report.summary.checks += 1;
    if pit.points.len() < 2 {
        report.push(Finding::error(
            "ai/pit-short",
            "ai/pit_lane.ai",
            format!("{} points is not a pit lane", pit.points.len()),
        ));
        return;
    }

    let positions: Vec<[f32; 3]> = pit.points.iter().map(|p| [p.x, p.y, p.z]).collect();

    // It has to start where a car stands: at one of the boxes the pack writes as `AC_PIT_*`.
    let boxes: Vec<[f32; 3]> = dummies
        .iter()
        .filter(|(name, _)| name.starts_with("AC_PIT"))
        .map(|(_, position)| *position)
        .collect();
    if !boxes.is_empty() {
        report.summary.checks += 1;
        let start = positions[0];
        let nearest = boxes
            .iter()
            .map(|position| {
                ((position[0] - start[0]).squared() + (position[2] - start[2]).squared()).sqrt()
            })
            .fold(f32::INFINITY, f32::min);
        if nearest > PIT_LANE_BOX_TOLERANCE_M {
            report.push(Finding::error(
                "ai/pit-start",
                "ai/pit_lane.ai",
                format!(
                    "the line starts {nearest:.1} m from the nearest AC_PIT_* box: no car waits there"
                ),
            ));
        }
    }

    // It has to end on the racing line, so the car that leaves the pit joins it instead of
    // driving beside it.
    let end = *positions.last().expect("a line of at least two points");
    let gap = fast_lane
        .points
        .iter()
        .map(|lane| ((lane[0] - end[0]).squared() + (lane[2] - end[2]).squared()).sqrt())
        .fold(f32::INFINITY, f32::min);
    report.summary.checks += 1;
    if gap > PIT_LANE_JOIN_TOLERANCE_M {
        report.push(Finding::error(
            "ai/pit-no-join",
            "ai/pit_lane.ai",
            format!(
                "the line ends {gap:.1} m from ai/fast_lane.ai: a car leaving the pit never reaches \
                 the racing line"
            ),
        ));
    }

    // Every metre of it has to be on the carriageway: the pit lane is driven, not drawn.
    let Some(road) = road else {
        return;
    };
    let mut off_road: Vec<[f32; 3]> = Vec::new();
    for position in &positions {
        report.summary.checks += 1;
        match road.height(position[0], position[2], position[1]) {
            Some(height) if (position[1] - height).abs() <= PIT_LANE_HEIGHT_TOLERANCE_M => {}
            _ => {
                if off_road.len() < 3 {
                    off_road.push(*position);
                }
            }
        }
    }
    if !off_road.is_empty() {
        let first = off_road[0];
        report.push(Finding::error(
            "ai/pit-off-road",
            "ai/pit_lane.ai",
            format!(
                "{} of {} points are not on drivable surface (first at {:.0}, {:.0})",
                off_road.len(),
                positions.len(),
                first[0],
                first[2]
            ),
        ));
    }
}

/// How far the road reaches from `point` towards `direction` on the X/Z plane, in metres, up to
/// [`MAX_EDGE_PROBE_M`].
fn edge_distance(
    road: &RoadSurface,
    point: [f32; 3],
    direction: [f32; 2],
    y_road: f32,
) -> Option<f32> {
    // The carriageway is pieced together from several meshes and their triangles do not always
    // share an edge: one step with no road under it is a seam, a run of them is the end of the
    // asphalt.
    let mut distance = 0.0_f32;
    let mut misses = 0usize;
    let mut first_miss = 0.0_f32;
    while distance < MAX_EDGE_PROBE_M {
        distance += EDGE_PROBE_STEP_M;
        let x = point[0] + direction[0] * distance;
        let z = point[2] + direction[1] * distance;
        if road.height(x, z, y_road).is_some() {
            misses = 0;
            continue;
        }
        if misses == 0 {
            first_miss = distance;
        }
        misses += 1;
        if misses >= EDGE_PROBE_MISSES {
            return Some(first_miss - EDGE_PROBE_STEP_M * 0.5);
        }
    }
    None
}

/// Checks the placement of the `AC_*` dummies against the road, the AI line and the track mode.
fn check_dummies(
    dummies: &BTreeMap<String, [f32; 3]>,
    facing: &BTreeMap<String, [f32; 2]>,
    road: Option<&RoadSurface>,
    ai: Option<&AiCheck>,
    run: Option<&str>,
    report: &mut DataAuditReport,
) {
    let point_to_point = run.is_some_and(|run| run.contains("point"))
        || dummies.keys().any(|name| name.starts_with("AC_AB_"));
    let mut required: Vec<&str> = vec!["AC_START_0", "AC_PIT_0", "AC_HOTLAP_START_0"];
    if point_to_point {
        required.extend([
            "AC_AB_START_L",
            "AC_AB_START_R",
            "AC_AB_FINISH_L",
            "AC_AB_FINISH_R",
        ]);
    }
    for name in required {
        report.summary.checks += 1;
        if dummies.contains_key(name) {
            continue;
        }
        report.push(Finding::error(
            "dummies/missing",
            "models.ini",
            if name.starts_with("AC_AB_") {
                format!(
                    "{name} is missing: a point-to-point stage is timed between AC_AB_START_L/R \
                     and AC_AB_FINISH_L/R, so the stopwatch never runs"
                )
            } else {
                format!("{name} is missing: the game has nowhere to put the car")
            },
        ));
    }

    let Some(road) = road else {
        return;
    };
    for (name, position) in dummies {
        let drives = name.starts_with("AC_START")
            || name.starts_with("AC_PIT")
            || name.starts_with("AC_HOTLAP");
        if !drives {
            continue;
        }
        report.summary.checks += 1;
        let Some(y_road) = road.height(position[0], position[2], position[1]) else {
            report.push(Finding::error(
                "dummies/off-road",
                name.clone(),
                format!(
                    "at ({:.0}, {:.0}) there is no drivable surface under it",
                    position[0], position[2]
                ),
            ));
            continue;
        };
        if (position[1] - y_road).abs() > 1.0 {
            report.push(Finding::error(
                "dummies/height",
                name.clone(),
                format!(
                    "the dummy is at y={:.2} and the road under it at {y_road:.2}",
                    position[1]
                ),
            ));
        }
    }

    let Some(ai) = ai else {
        return;
    };
    for gate in ["AC_AB_START", "AC_AB_FINISH"] {
        let (Some(left), Some(right)) = (
            dummies.get(&format!("{gate}_L")),
            dummies.get(&format!("{gate}_R")),
        ) else {
            continue;
        };
        report.summary.checks += 2;
        let span = ((left[0] - right[0]).squared() + (left[2] - right[2]).squared()).sqrt();
        if span < GATE_MIN_SPAN_M {
            report.push(Finding::error(
                "dummies/gate-span",
                gate.to_string(),
                format!("the two halves are {span:.2} m apart, so they are not a gate"),
            ));
        }
        // Which half is on which side of the line, measured across the direction of travel.
        let Some((index, _)) = ai.nearest(left[0], left[2]) else {
            continue;
        };
        let [fx, fz] = ai.forward(index);
        let right_axis = [-fz, fx];
        let across = |point: &[f32; 3]| {
            (point[0] - ai.points[index][0]) * right_axis[0]
                + (point[2] - ai.points[index][2]) * right_axis[1]
        };
        let left_side = across(left);
        let right_side = across(right);
        if left_side >= right_side {
            report.push(Finding::error(
                "dummies/gate-sides",
                gate.to_string(),
                format!(
                    "{gate}_L is {left_side:+.2} m across the direction of travel and {gate}_R \
                     {right_side:+.2} m: L must be the left one"
                ),
            ));
        }
        if let (Some(half), Some(y)) = (
            edge_distance(road, ai.points[index], right_axis, ai.points[index][1]),
            edge_distance(road, ai.points[index], [-right_axis[0], -right_axis[1]], ai.points[index][1]),
        ) {
            let width = half + y;
            if span > width * 2.0 + 2.0 {
                report.push(Finding::warning(
                    "dummies/gate-width",
                    gate.to_string(),
                    format!("the gate spans {span:.1} m over a {width:.1} m road"),
                ));
            }
        }
    }

    // The car is placed along the dummy's `+Z`, so a dummy crossways to the road drops it sideways
    // into the verge with the wheels the wrong way round.
    let mut crossways = Vec::new();
    for (name, axis) in facing {
        let places_the_car = name.starts_with("AC_START")
            || name.starts_with("AC_PIT")
            || name.starts_with("AC_HOTLAP")
            || name.starts_with("AC_AB_")
            || name.starts_with("AC_TIME");
        if !places_the_car {
            continue;
        }
        let Some(position) = dummies.get(name) else {
            continue;
        };
        let Some((index, _)) = ai.nearest(position[0], position[2]) else {
            continue;
        };
        report.summary.checks += 1;
        let [fx, fz] = ai.forward(index);
        let dot = axis[0] * fx + axis[1] * fz;
        if dot < DUMMY_FACING_MIN_DOT {
            crossways.push(format!("{name} ({dot:+.2})"));
        }
    }
    if !crossways.is_empty() {
        report.push(Finding::error(
            "dummies/facing",
            "AC_* dummies",
            format!(
                "{} dummies do not point along the road, so the car is dropped across it: {}",
                crossways.len(),
                join_first(&crossways)
            ),
        ));
    }

    // The car waits behind the start gate: a start dummy past it makes the opening metres of the
    // stage run before the stopwatch starts.
    if let (Some(start), Some(gate)) = (
        dummies
            .get("AC_HOTLAP_START_0")
            .or_else(|| dummies.get("AC_START_0")),
        dummies.get("AC_AB_START_L"),
    ) {
        if let (Some((_, start_s)), Some((_, gate_s))) =
            (ai.nearest(start[0], start[2]), ai.nearest(gate[0], gate[2]))
        {
            report.summary.checks += 1;
            let ahead = start_s - gate_s;
            if ahead > 1.0 {
                report.push(Finding::error(
                    "dummies/start-order",
                    "AC_START_0",
                    format!(
                        "the start dummy is {ahead:.1} m past the start gate at {gate_s:.1} m: the \
                         stage begins already running"
                    ),
                ));
            } else if ahead < -60.0 {
                report.push(Finding::warning(
                    "dummies/start-order",
                    "AC_START_0",
                    format!("the start dummy is {:.0} m before the start gate", -ahead),
                ));
            }
        }
    }
}

/// A camera of `data/cameras.ini`, as parsed.
#[derive(Debug, Clone, PartialEq)]
pub struct ParsedCamera {
    pub name: String,
    pub position: [f32; 3],
    pub forward: [f32; 3],
    pub up: [f32; 3],
    pub min_fov: f32,
    pub max_fov: f32,
    pub in_point: f32,
    pub out_point: f32,
}

/// Reads `data/cameras.ini` and checks the set covers the route from ground that is not inside the
/// terrain.
fn check_cameras(
    track: &Path,
    ai: &AiCheck,
    road: Option<&RoadSurface>,
    camera_ground: &CameraGround,
    report: &mut DataAuditReport,
) {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("data").join("cameras.ini")) else {
        report.push(Finding::error(
            "cameras/missing",
            "data/cameras.ini",
            "missing: replays have no track camera",
        ));
        return;
    };
    let ini = Ini::parse(&text);
    let Some((_, header)) = ini
        .sections
        .iter()
        .find(|(name, _)| name.eq_ignore_ascii_case("HEADER"))
    else {
        report.push(Finding::error(
            "cameras/no-header",
            "data/cameras.ini",
            "no [HEADER]: the game does not read the set",
        ));
        return;
    };
    let header_value = |key: &str| {
        header
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(key))
            .map(|(_, v)| v.trim().to_string())
    };
    for key in ["VERSION", "CAMERA_COUNT", "SET_NAME"] {
        report.summary.checks += 1;
        if header_value(key).is_none() {
            report.push(Finding::error(
                "cameras/missing-key",
                "data/cameras.ini [HEADER]",
                format!("{key} is missing"),
            ));
        }
    }
    let mut cameras = Vec::new();
    let mut tilted = Vec::new();
    for (section, pairs) in &ini.sections {
        if !section.to_ascii_uppercase().starts_with("CAMERA_") {
            continue;
        }
        report.summary.checks += 1;
        let area = format!("data/cameras.ini [{section}]");
        for key in CAMERA_REQUIRED_KEYS {
            if !pairs.iter().any(|(k, _)| k.eq_ignore_ascii_case(key)) {
                report.push(Finding::error(
                    "cameras/missing-key",
                    area.clone(),
                    format!("{key} is missing"),
                ));
            }
        }
        let value = |key: &str| {
            pairs
                .iter()
                .find(|(k, _)| k.eq_ignore_ascii_case(key))
                .map(|(_, v)| v.trim().to_string())
        };
        let vec3 = |key: &str| -> Option<[f32; 3]> {
            let parts: Vec<f32> = value(key)?
                .split(',')
                .map(|part| part.trim().parse::<f32>().ok())
                .collect::<Option<Vec<f32>>>()?;
            (parts.len() == 3).then(|| [parts[0], parts[1], parts[2]])
        };
        let number = |key: &str| -> Option<f32> { value(key)?.parse().ok() };
        let (
            Some(position),
            Some(forward),
            Some(up),
            Some(min_fov),
            Some(max_fov),
            Some(in_point),
            Some(out_point),
        ) = (
            vec3("POSITION"),
            vec3("FORWARD"),
            vec3("UP"),
            number("MIN_FOV"),
            number("MAX_FOV"),
            number("IN_POINT"),
            number("OUT_POINT"),
        )
        else {
            continue;
        };
        report.summary.checks += 3;
        if !(max_fov >= min_fov) || min_fov <= 0.0 || max_fov > 120.0 {
            report.push(Finding::error(
                "cameras/fov",
                area.clone(),
                format!("MIN_FOV={min_fov} MAX_FOV={max_fov} is not a usable zoom range"),
            ));
        }
        let forward_len =
            (forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]).sqrt();
        if (forward_len - 1.0).abs() > 0.05 {
            report.push(Finding::error(
                "cameras/forward",
                area.clone(),
                format!("FORWARD is not a unit vector (|v| = {forward_len:.3})"),
            ));
        }
        let dot = forward[0] * up[0] + forward[1] * up[1] + forward[2] * up[2];
        if dot.abs() > CAMERA_UP_ORTHOGONAL_TOLERANCE {
            tilted.push(format!("{} ({dot:+.2})", value("NAME").unwrap_or_else(|| section.clone())));
        }
        if in_point >= out_point {
            report.push(Finding::error(
                "cameras/interval",
                area.clone(),
                format!("IN_POINT={in_point} is not before OUT_POINT={out_point}"),
            ));
        }
        cameras.push(ParsedCamera {
            name: value("NAME").unwrap_or_else(|| section.clone()),
            position,
            forward,
            up,
            min_fov,
            max_fov,
            in_point,
            out_point,
        });
    }
    report.summary.cameras = cameras.len();
    report.summary.checks += 1;
    if !tilted.is_empty() {
        report.push(Finding::error(
            "cameras/up",
            "data/cameras.ini",
            format!(
                "{} cameras carry an UP vector that is not square to FORWARD, so the view matrix is built from a skewed basis: {}",
                tilted.len(),
                join_first(&tilted)
            ),
        ));
    }
    if let Some(count) = header_value("CAMERA_COUNT").and_then(|v| v.parse::<usize>().ok()) {
        report.summary.checks += 1;
        if count != cameras.len() {
            report.push(Finding::error(
                "cameras/count",
                "data/cameras.ini [HEADER]",
                format!(
                    "CAMERA_COUNT={count} but the file holds {} cameras",
                    cameras.len()
                ),
            ));
        }
    }
    report.summary.checks += 1;
    if cameras.is_empty() {
        report.push(Finding::error(
            "cameras/empty",
            "data/cameras.ini",
            "the set holds no camera",
        ));
        return;
    }

    // The set covers the route when the intervals tile 0..1 with no hole, whatever their order.
    let mut intervals: Vec<(f32, f32, &str)> = cameras
        .iter()
        .map(|camera| (camera.in_point, camera.out_point, camera.name.as_str()))
        .collect();
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
    report.summary.checks += 2;
    if intervals[0].0.abs() > 1e-3 {
        report.push(Finding::error(
            "cameras/coverage",
            "data/cameras.ini",
            format!(
                "the first camera starts at IN_POINT={:.4}: the opening metres of the route have \
                 no camera",
                intervals[0].0
            ),
        ));
    }
    let last = intervals[intervals.len() - 1];
    if (last.1 - 1.0).abs() > 1e-3 {
        report.push(Finding::error(
            "cameras/coverage",
            "data/cameras.ini",
            format!(
                "the last camera ends at OUT_POINT={:.4}: the closing metres of the route have no \
                 camera",
                last.1
            ),
        ));
    }
    let mut gaps = Vec::new();
    for pair in intervals.windows(2) {
        let hole = pair[1].0 - pair[0].1;
        if hole > 1e-3 {
            gaps.push(format!("{:.1} m after {}", hole * ai.length_m, pair[0].2));
        }
    }
    report.summary.checks += 1;
    if !gaps.is_empty() {
        report.push(Finding::error(
            "cameras/gap",
            "data/cameras.ini",
            format!("{} holes in the coverage: {}", gaps.len(), gaps.join(", ")),
        ));
    }

    // Spacing and placement, measured along the route.
    let mut previous_s: Option<f32> = None;
    let mut short = Vec::new();
    let mut long = Vec::new();
    let mut undirected = Vec::new();
    for camera in &cameras {
        let Some((_, s)) = ai.nearest(camera.position[0], camera.position[2]) else {
            continue;
        };
        if let Some(previous) = previous_s {
            let spacing = (s - previous).abs();
            if spacing < CAMERA_INTERVAL_MIN_M {
                short.push(format!("{} at {spacing:.0} m", camera.name));
            } else if spacing > CAMERA_INTERVAL_MAX_M {
                long.push(format!("{} at {spacing:.0} m", camera.name));
            }
        }
        previous_s = Some(s);
        // A TV camera waits beside the road and looks along it, at the car coming towards it, so
        // what has to be true is that its line of sight crosses the carriageway somewhere ahead.
        if let Some(road) = road {
            let mut sees_road = false;
            for step in 1..=CAMERA_SIGHT_STEPS {
                let reach = step as f32 * CAMERA_SIGHT_STEP_M;
                let x = camera.position[0] + camera.forward[0] * reach;
                let y = camera.position[1] + camera.forward[1] * reach;
                let z = camera.position[2] + camera.forward[2] * reach;
                if road.height(x, z, y).is_some_and(|y_road| (y - y_road).abs() < 3.0) {
                    sees_road = true;
                    break;
                }
            }
            if !sees_road {
                undirected.push(format!(
                    "{} (nothing of the road within {:.0} m of its line of sight)",
                    camera.name,
                    CAMERA_SIGHT_STEPS as f32 * CAMERA_SIGHT_STEP_M
                ));
            }
        }
    }
    report.summary.checks += 2;
    if !short.is_empty() {
        report.push(Finding::warning(
            "cameras/spacing",
            "data/cameras.ini",
            format!(
                "{} cameras are closer than {CAMERA_INTERVAL_MIN_M:.0} m to the previous one: {}",
                short.len(),
                join_first(&short)
            ),
        ));
    }
    if !long.is_empty() {
        report.push(Finding::warning(
            "cameras/spacing",
            "data/cameras.ini",
            format!(
                "{} cameras are further than {CAMERA_INTERVAL_MAX_M:.0} m from the previous one: {}",
                long.len(),
                join_first(&long)
            ),
        ));
    }
    if !undirected.is_empty() {
        report.push(Finding::error(
            "cameras/aim",
            "data/cameras.ini",
            format!(
                "{} cameras do not point at the road: {}",
                undirected.len(),
                join_first(&undirected)
            ),
        ));
    }

    check_cameras_against_ground(&cameras, camera_ground, report);
}

/// The first few entries of a list, for a one-line message.
fn join_first(items: &[String]) -> String {
    items.iter().take(4).cloned().collect::<Vec<_>>().join(", ")
}

/// Reports the cameras buried in the terrain, from the ground meshes found under them.
///
/// The terrain is a mesh of its own and sits several metres away from the height sampled for the
/// road: a camera placed over the sampled ground can end up inside a bank the mesh built, and only
/// the geometry tells.
fn check_cameras_against_ground(
    cameras: &[ParsedCamera],
    camera_ground: &CameraGround,
    report: &mut DataAuditReport,
) {
    if cameras.is_empty() {
        return;
    }
    let highest: Vec<f32> = cameras
        .iter()
        .map(|camera| camera_ground.under(camera.position))
        .collect();
    let mut buried = Vec::new();
    let mut low = Vec::new();
    for (index, camera) in cameras.iter().enumerate() {
        if highest[index] == f32::NEG_INFINITY {
            continue;
        }
        report.summary.checks += 1;
        let clearance = camera.position[1] - highest[index];
        if clearance < CAMERA_GROUND_CLEARANCE_M {
            buried.push(format!(
                "{} ({clearance:+.1} m over the ground mesh)",
                camera.name
            ));
        } else if clearance < CAMERA_MIN_HEIGHT_M {
            low.push(format!("{} ({clearance:.1} m)", camera.name));
        }
    }
    if !buried.is_empty() {
        report.push(Finding::error(
            "cameras/inside-ground",
            "data/cameras.ini",
            format!(
                "{} cameras are inside or touching the terrain mesh: {}",
                buried.len(),
                join_first(&buried)
            ),
        ));
    }
    if !low.is_empty() {
        report.push(Finding::error(
            "cameras/height",
            "data/cameras.ini",
            format!(
                "{} cameras sit under {CAMERA_MIN_HEIGHT_M:.1} m over the ground: {}",
                low.len(),
                join_first(&low)
            ),
        ));
    }
}

/// [`terracorsa_ac_formats::kn5_read::Kn5Visitor`] that keeps the height of the ground mesh right
/// under each camera.
struct GroundProbe<'a> {
    /// Where the cameras stand.
    cameras: &'a [[f32; 3]],
    highest: Vec<f32>,
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for GroundProbe<'_> {
    fn wants_mesh(&mut self, name: &str) -> bool {
        // The ground is named after its surface: `1GRASS_*`.
        mesh_surface_key(name).is_some_and(|key| key == "GRASS")
    }

    fn mesh(
        &mut self,
        _name: &str,
        positions: &[[f32; 3]],
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        for triangle in indices.as_chunks::<3>().0 {
            let corners = [
                positions[triangle[0] as usize],
                positions[triangle[1] as usize],
                positions[triangle[2] as usize],
            ];
            for (index, camera) in self.cameras.iter().enumerate() {
                let x = camera[0];
                let z = camera[2];
                if x < corners[0][0].min(corners[1][0]).min(corners[2][0])
                    || x > corners[0][0].max(corners[1][0]).max(corners[2][0])
                    || z < corners[0][2].min(corners[1][2]).min(corners[2][2])
                    || z > corners[0][2].max(corners[1][2]).max(corners[2][2])
                {
                    continue;
                }
                if let Some(y) = triangle_height(&corners, x, z) {
                    if y > self.highest[index] {
                        self.highest[index] = y;
                    }
                }
            }
        }
        Ok(())
    }

    fn dummy(&mut self, _name: &str, _transform: [f32; 16]) {}
}

/// Height of `triangle` above `(x, z)`, `None` outside it.
fn triangle_height(triangle: &[[f32; 3]; 3], x: f32, z: f32) -> Option<f32> {
    let [a, b, c] = *triangle;
    let determinant = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if determinant.abs() < 1e-9 {
        return None;
    }
    let l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / determinant;
    let l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / determinant;
    let l3 = 1.0 - l1 - l2;
    if l1 < -1e-4 || l2 < -1e-4 || l3 < -1e-4 {
        return None;
    }
    Some(l1 * a[1] + l2 * b[1] + l3 * c[1])
}

/// Reads `extension/ext_config.ini` and checks the sections and keys against the documented set.
fn check_ext_config(track: &Path, report: &mut DataAuditReport) {
    report.summary.checks += 1;
    let Ok(text) = std::fs::read_to_string(track.join("extension").join("ext_config.ini")) else {
        report.push(Finding::warning(
            "csp/missing",
            "extension/ext_config.ini",
            "missing: Custom Shaders Patch then draws the plain AC track, without rain, lamps or \
             grass",
        ));
        return;
    };
    let ini = Ini::parse(&text);
    for (section, entries) in &ini.sections {
        let upper = section.to_ascii_uppercase();
        let area = format!("extension/ext_config.ini [{section}]");
        report.summary.checks += 1;
        let known = CSP_SECTIONS.contains(&upper.as_str())
            || upper.starts_with("LIGHT_")
            || upper.starts_with("LIGHT_SERIES_")
            || upper.starts_with("GRASS_FX_CONFIGURATION_")
            || upper.starts_with("GRASS_FX_ADJUSTMENT_")
            || upper.starts_with("MATERIAL_ADJUSTMENT_")
            || upper.starts_with("MESH_ADJUSTMENT_")
            || upper.starts_with("CONDITION_");
        if !known {
            report.push(Finding::warning(
                "csp/section",
                area.clone(),
                "not a section Custom Shaders Patch documents for a track",
            ));
        }
        if upper.starts_with("LIGHT") {
            check_csp_light(&area, entries, report);
        }
    }
    for (key, low, high) in [
        ("LATITUDE", -90.0_f32, 90.0_f32),
        ("LONGITUDE", -180.0, 180.0),
    ] {
        report.summary.checks += 1;
        if let Some(value) = ini.get("BASIC", key) {
            match value.trim().parse::<f32>() {
                Ok(number) if (low..=high).contains(&number) => {}
                _ => report.push(Finding::error(
                    "csp/coordinate",
                    "extension/ext_config.ini [BASIC]",
                    format!("{key}={value} is not a coordinate between {low} and {high}"),
                )),
            }
        }
    }
    // A material listed twice in one rain list is a configuration slip that only shows as a
    // missing effect.
    for key in ["PUDDLES_MATERIALS", "SOAKING_MATERIALS", "SMOOTH_MATERIALS"] {
        let Some(value) = ini.get("RAIN_FX", key) else {
            continue;
        };
        let mut seen: BTreeSet<&str> = BTreeSet::new();
        for material in value.split(',') {
            let material = material.trim();
            if material.is_empty() {
                continue;
            }
            report.summary.checks += 1;
            if !seen.insert(material) {
                report.push(Finding::warning(
                    "csp/rain-duplicate",
                    "extension/ext_config.ini [RAIN_FX]",
                    format!("{material} is listed twice in {key}"),
                ));
            }
        }
    }
}

/// Checks the shape of one `[LIGHT_n]` or `[LIGHT_SERIES_n]` block.
fn check_csp_light(area: &str, entries: &[(String, String)], report: &mut DataAuditReport) {
    let value = |key: &str| {
        entries
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(key))
            .map(|(_, v)| v.trim().to_string())
    };
    let numbers = |key: &str| -> Option<Vec<f32>> {
        value(key)?
            .split(',')
            .map(|part| part.trim().parse::<f32>().ok())
            .collect()
    };
    report.summary.checks += 1;
    let has_place = [
        "POSITION",
        "POSITION_0",
        "MESHES",
        "MESH",
        "MATERIALS",
        "LINE_FROM",
    ]
    .iter()
    .any(|key| value(key).is_some());
    if !has_place {
        report.push(Finding::error(
            "csp/light-place",
            area.to_string(),
            "a light needs POSITION, MESH, MESHES, MATERIALS or LINE_FROM",
        ));
    }
    if let Some(position) = numbers("POSITION") {
        report.summary.checks += 1;
        if position.len() != 3 {
            report.push(Finding::error(
                "csp/light-position",
                area.to_string(),
                format!("POSITION has {} numbers instead of 3", position.len()),
            ));
        }
    }
    if let Some(color) = numbers("COLOR") {
        report.summary.checks += 1;
        if !(3..=4).contains(&color.len()) {
            report.push(Finding::error(
                "csp/light-color",
                area.to_string(),
                format!(
                    "COLOR has {} numbers; it takes r, g, b and an optional intensity",
                    color.len()
                ),
            ));
        }
    }
    if let Some(direction) = numbers("DIRECTION") {
        report.summary.checks += 1;
        if direction.len() != 3 {
            report.push(Finding::error(
                "csp/light-direction",
                area.to_string(),
                format!("DIRECTION has {} numbers instead of 3", direction.len()),
            ));
        } else {
            let len = (direction[0] * direction[0]
                + direction[1] * direction[1]
                + direction[2] * direction[2])
                .sqrt();
            if (len - 1.0).abs() > 0.05 {
                report.push(Finding::error(
                    "csp/light-direction",
                    area.to_string(),
                    format!("DIRECTION is not a unit vector (|v| = {len:.3})"),
                ));
            }
        }
    }
    if let Some(range) = numbers("RANGE") {
        report.summary.checks += 1;
        if range.first().is_some_and(|value| *value <= 0.0) {
            report.push(Finding::error(
                "csp/light-range",
                area.to_string(),
                "RANGE must be positive",
            ));
        }
    }
    if let Some(spot) = numbers("SPOT") {
        report.summary.checks += 1;
        if spot.first().is_some_and(|value| !(0.0..=180.0).contains(value)) {
            report.push(Finding::error(
                "csp/light-spot",
                area.to_string(),
                "SPOT is an angle in degrees between 0 and 180",
            ));
        }
    }
}
