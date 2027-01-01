// SPDX-License-Identifier: AGPL-3.0-or-later

//! Overtaking sight distance along a solved route.
//!
//! Spanish practice does not decide where overtaking is forbidden by the curve radius alone: it
//! measures how far a driver can actually see. `Norma 3.1-IC` (2016) defines the overtaking sight
//! distance as the visible run of the axis, from the car that is overtaking to the oncoming car,
//! and `Norma 8.2-IC` paints the centre line continuous for the direction whose sight is short of
//! it.
//!
//! The measurement here is a true 3D line of sight: the driver's eye at 1,10 m over the road on
//! his own lane, the oncoming car at the same height on the opposite lane, and the ray between
//! them stops on whatever is higher at each station — the natural ground (`TerrainSampler`, which
//! is what a cut slope on the inside of a bend looks like), the road's own vertical profile (which
//! is what a crest looks like) and the roofs of the buildings in `SightObstacles`.
//!
//! Dense woods would hide the road too, but the tree placement is decided outside this crate, so
//! only the ground under them counts here.

use crate::types::{segment_crossing_2d, HighwayKind, Point2, Point3, TerrainSampler};

/// Height of the driver's eye over the carriageway, and of the roof of the oncoming car, in
/// metres (`Norma 3.1-IC`, apartado 3.2: altura de ojos 1,10 m).
pub const EYE_HEIGHT_M: f64 = 1.10;
/// Spacing of the stations where the sight distance is measured (m).
const SIGHT_EYE_STEP_M: f64 = 10.0;
/// Spacing of the oncoming cars the ray is aimed at (m).
const SIGHT_TARGET_STEP_M: f64 = 10.0;
/// Spacing of the probes along each ray (m).
const SIGHT_PROBE_STEP_M: f64 = 2.0;
/// The two ends of the ray are skipped: the probe right under the eye or under the target sits on
/// the carriageway itself and would always be below the ray, which is not an obstruction.
const SIGHT_PROBE_END_SKIP_M: f64 = 1.5;
/// How far past the edge of the asphalt a probe still counts as being on the road platform (m).
const SIGHT_PLATFORM_MARGIN_M: f64 = 0.4;
/// A ray that grazes the surface this close is taken as blocked (m).
const SIGHT_GRAZE_M: f64 = 0.02;

/// One station of the road the sight distance is measured along.
#[derive(Debug, Clone, Copy)]
pub struct SightStation {
    /// Centre of the carriageway, at the level of the road surface.
    pub pos: Point3,
    /// Unit 2D direction of travel.
    pub tangent: Point2,
    /// Half the carriageway width (m).
    pub half_width: f64,
    /// Distance along the route (m).
    pub station: f64,
}

/// The obstacles of a whole scene, bucketed so a ray does not have to look at every building.
#[derive(Debug, Clone, Default)]
pub struct SightObstacles {
    cell_m: f64,
    cells: std::collections::HashMap<(i32, i32), Vec<usize>>,
    footprints: Vec<Vec<Point2>>,
    tops: Vec<f64>,
}

impl SightObstacles {
    pub fn new(cell_m: f64) -> Self {
        Self {
            cell_m: cell_m.max(10.0),
            ..Self::default()
        }
    }

    /// Adds one obstacle: a footprint and the height its roof reaches.
    pub fn push(&mut self, footprint: Vec<Point2>, top_y: f64) {
        if footprint.len() < 3 || !top_y.is_finite() {
            return;
        }
        let idx = self.footprints.len();
        let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut min_z, mut max_z) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &footprint {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_z = min_z.min(p.z);
            max_z = max_z.max(p.z);
        }
        let cs = self.cell_m;
        let (cx0, cx1) = ((min_x / cs).floor() as i32, (max_x / cs).floor() as i32);
        let (cz0, cz1) = ((min_z / cs).floor() as i32, (max_z / cs).floor() as i32);
        for cz in cz0..=cz1 {
            for cx in cx0..=cx1 {
                self.cells.entry((cx, cz)).or_default().push(idx);
            }
        }
        self.footprints.push(footprint);
        self.tops.push(top_y);
    }

    pub fn is_empty(&self) -> bool {
        self.footprints.is_empty()
    }

    /// Indices of the obstacles standing in the cells the `a`-`b` segment walks over.
    fn candidates(&self, a: Point2, b: Point2, out: &mut Vec<usize>) {
        out.clear();
        if self.footprints.is_empty() {
            return;
        }
        let cs = self.cell_m;
        let steps = (a.dist(b) / (0.5 * cs)).ceil().max(1.0) as usize;
        let mut last: Option<(i32, i32)> = None;
        for k in 0..=steps {
            let p = a.lerp(b, k as f64 / steps as f64);
            let cell = ((p.x / cs).floor() as i32, (p.z / cs).floor() as i32);
            if last == Some(cell) {
                continue;
            }
            last = Some(cell);
            if let Some(list) = self.cells.get(&cell) {
                for &idx in list {
                    if !out.contains(&idx) {
                        out.push(idx);
                    }
                }
            }
        }
    }
}

/// Sight distance of both directions of a road, one value per station, in metres.
///
/// A value is the run the driver sees before something hides the oncoming car. `INFINITY` means
/// every target within the measuring range was visible: nothing along the road hides it.
#[derive(Debug, Clone, Default)]
pub struct SightProfile {
    pub forward: Vec<f64>,
    pub backward: Vec<f64>,
}

/// Limits of the overtaking sight distance for one design speed (m).
///
/// `Norma 3.1-IC` (2016), tablas 3.2 y 3.3: a station where the driver was allowed to overtake
/// becomes forbidden as soon as the sight distance drops below the table 3.2 value (`Da1`), and a
/// forbidden station only becomes allowed again once the sight distance reaches the larger table
/// 3.3 value (`Da2`). The two thresholds are what keeps the line from flickering at the edge of a
/// blind stretch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OvertakingLimits {
    pub da1: f64,
    pub da2: f64,
}

/// Tabla 3.2 (`Da1`, become forbidden) and tabla 3.3 (`Da2`, become allowed again) de la
/// `Norma 3.1-IC` (2016), en metros, por velocidad de proyecto en km/h. Las tablas llegan a
/// 100 km/h: por debajo de 40 y por encima de 100 se toma el valor extremo.
const OVERTAKING_TABLE: [(f64, f64, f64); 7] = [
    (40.0, 50.0, 150.0),
    (50.0, 75.0, 180.0),
    (60.0, 100.0, 220.0),
    (70.0, 130.0, 260.0),
    (80.0, 165.0, 300.0),
    (90.0, 205.0, 340.0),
    (100.0, 250.0, 400.0),
];

/// Overtaking sight limits of a design speed: the nearest tabulated speed is used, and speeds
/// outside the table take the closest tabulated row.
pub fn overtaking_limits(speed_kmh: f64) -> OvertakingLimits {
    let mut row = &OVERTAKING_TABLE[0];
    for candidate in &OVERTAKING_TABLE {
        if speed_kmh >= candidate.0 - 1e-6 {
            row = candidate;
        }
    }
    OvertakingLimits { da1: row.1, da2: row.2 }
}

/// Design speed of a road from its class, or from the OSM `maxspeed` when the map states one.
///
/// The class defaults are the generic limits of the `Reglamento General de Circulación` for each
/// kind of road (art. 48), lowered where the class itself says the road is minor: a track or a
/// village lane is not driven at the speed of a trunk road.
pub fn design_speed_kmh(kind: HighwayKind, maxspeed_kmh: Option<u16>) -> f64 {
    if let Some(speed) = maxspeed_kmh.filter(|s| *s > 0) {
        return f64::from(speed);
    }
    match kind {
        HighwayKind::Motorway | HighwayKind::Raceway => 120.0,
        HighwayKind::Primary => 100.0,
        HighwayKind::Secondary => 90.0,
        HighwayKind::Tertiary => 80.0,
        HighwayKind::Unclassified => 70.0,
        HighwayKind::Residential => 50.0,
        HighwayKind::Track | HighwayKind::Footway => 40.0,
    }
}

/// The farthest sight distance worth measuring: past the largest table value nothing changes.
pub fn max_measured_sight_m() -> f64 {
    OVERTAKING_TABLE.last().map_or(400.0, |row| row.2)
}

impl SightProfile {
    /// Measures the sight distance of both directions at every station of the road.
    ///
    /// `max_m` bounds the search: a sight distance further than that is reported as `INFINITY`,
    /// because it is past every threshold and measuring further would only cost time.
    pub fn compute(
        stations: &[SightStation],
        terrain: &dyn TerrainSampler,
        obstacles: &SightObstacles,
        max_m: f64,
    ) -> Self {
        let n = stations.len();
        let mut forward = vec![f64::INFINITY; n];
        let mut backward = vec![f64::INFINITY; n];
        if stations.len() < 2 {
            return Self { forward, backward };
        }
        let mut eyes: Vec<usize> = Vec::with_capacity(n);
        let mut last_eye_station = f64::NEG_INFINITY;
        for (i, s) in stations.iter().enumerate() {
            if i + 1 == n || s.station - last_eye_station >= SIGHT_EYE_STEP_M - 1e-6 {
                eyes.push(i);
                last_eye_station = s.station;
            }
        }
        for &i in &eyes {
            forward[i] = sight_from(stations, i, 1.0, terrain, obstacles, max_m);
            backward[i] = sight_from(stations, i, -1.0, terrain, obstacles, max_m);
        }
        // Between two measured stations nothing changes abruptly, so the value of the previous one
        // is carried over: the line is decided at the scale of the thresholds, not of the samples.
        fill_gaps(&eyes, &mut forward);
        fill_gaps(&eyes, &mut backward);
        Self { forward, backward }
    }
}

/// Copies each measured value over the samples that follow it up to the next measured station.
fn fill_gaps(eyes: &[usize], values: &mut [f64]) {
    for pair in eyes.windows(2) {
        let (from, to) = (pair[0], pair[1]);
        let value = values[from];
        for slot in &mut values[from + 1..to] {
            *slot = value;
        }
    }
}

/// Sight distance measured from the station `i`, looking in direction `dir` (`1.0` forward,
/// `-1.0` backward): the run up to the first oncoming car the driver cannot see.
fn sight_from(
    stations: &[SightStation],
    i: usize,
    dir: f64,
    terrain: &dyn TerrainSampler,
    obstacles: &SightObstacles,
    max_m: f64,
) -> f64 {
    let eye_station = stations[i];
    let right = eye_station.tangent.perp();
    let eye_lane = lane_offset(eye_station.half_width);
    let eye = Point3::new(
        eye_station.pos.x + right.x * dir * eye_lane,
        eye_station.pos.y + EYE_HEIGHT_M,
        eye_station.pos.z + right.z * dir * eye_lane,
    );
    let mut cursor = StationCursor::new(stations, i);
    let mut candidates: Vec<usize> = Vec::new();
    let mut last_visible = 0.0;
    let mut last_target_station: Option<f64> = None;
    let mut next = i as isize + dir.signum() as isize;
    while next >= 0 && (next as usize) < stations.len() {
        let j = next as usize;
        let target_station = stations[j].station;
        let run = (target_station - eye_station.station).abs();
        if run > max_m {
            break;
        }
        next += dir.signum() as isize;
        // One target every `SIGHT_TARGET_STEP_M` is enough: the car that would be overtaken is
        // always further away than that.
        let too_close = last_target_station
            .is_some_and(|p| (target_station - p).abs() < SIGHT_TARGET_STEP_M - 1e-6);
        if too_close {
            continue;
        }
        last_target_station = Some(target_station);
        let target_right = stations[j].tangent.perp();
        let target_lane = lane_offset(stations[j].half_width);
        let target = Point3::new(
            stations[j].pos.x - target_right.x * dir * target_lane,
            stations[j].pos.y + EYE_HEIGHT_M,
            stations[j].pos.z - target_right.z * dir * target_lane,
        );
        if line_of_sight_clear(
            eye,
            target,
            eye_station.half_width,
            &mut cursor,
            terrain,
            obstacles,
            &mut candidates,
        ) {
            last_visible = run;
        } else {
            return last_visible;
        }
    }
    f64::INFINITY
}

/// Half of a lane: the centre of the driver's own half of the carriageway.
fn lane_offset(half_width: f64) -> f64 {
    0.5 * half_width
}

/// Walks along a ray and stops at the first probe whose ground stands above it.
///
/// `half_width` of the eye's station decides how far the road platform reaches: a probe over the
/// asphalt is compared with the road surface, so the only thing that can hide the car there is the
/// road's own profile (a crest). A probe off the asphalt is compared with the natural ground,
/// which is where the cut slope of a bend comes in.
fn line_of_sight_clear(
    eye: Point3,
    target: Point3,
    half_width: f64,
    cursor: &mut StationCursor<'_>,
    terrain: &dyn TerrainSampler,
    obstacles: &SightObstacles,
    candidates: &mut Vec<usize>,
) -> bool {
    let from = eye.xz();
    let to = target.xz();
    let span = from.dist(to);
    if span < 1e-6 {
        return true;
    }
    let mut s = SIGHT_PROBE_END_SKIP_M;
    while s < span - SIGHT_PROBE_END_SKIP_M {
        let t = s / span;
        let p = Point3::new(
            eye.x + (target.x - eye.x) * t,
            eye.y + (target.y - eye.y) * t,
            eye.z + (target.z - eye.z) * t,
        );
        let (axis, road_y) = cursor.at(p.xz());
        let lateral = p.xz().dist(axis);
        let surface = if lateral <= half_width + SIGHT_PLATFORM_MARGIN_M {
            road_y
        } else {
            terrain.sample_height(p.x, p.z)
        };
        if p.y < surface - SIGHT_GRAZE_M {
            return false;
        }
        s += SIGHT_PROBE_STEP_M;
    }
    if !obstacles.is_empty() {
        obstacles.candidates(from, to, candidates);
        for &idx in candidates.iter() {
            if footprint_hides(
                &obstacles.footprints[idx],
                from,
                to,
                eye.y,
                target.y,
                obstacles.tops[idx],
            ) {
                return false;
            }
        }
    }
    true
}

/// True when the `a`-`b` ray (heights interpolated between `y_a` and `y_b`) goes through the
/// footprint below `top_y`.
fn footprint_hides(
    footprint: &[Point2],
    a: Point2,
    b: Point2,
    y_a: f64,
    y_b: f64,
    top_y: f64,
) -> bool {
    let n = footprint.len();
    if n < 3 {
        return false;
    }
    // The wall the ray meets first is the near one, wherever the polygon starts.
    let mut first: Option<f64> = None;
    for k in 0..n {
        let p = footprint[k];
        let q = footprint[(k + 1) % n];
        if let Some((t, _, _)) = segment_crossing_2d(a, b, p, q) {
            first = Some(first.map_or(t, |best: f64| best.min(t)));
        }
    }
    // The wall of a building stands from the ground to its roof: the ray is stopped as soon as it
    // meets a wall below the roof.
    first.is_some_and(|t| y_a + (y_b - y_a) * t < top_y)
}

/// Interpolated axis point and road level at a station, walked forward as the ray advances.
struct StationCursor<'a> {
    stations: &'a [SightStation],
    index: usize,
}

impl<'a> StationCursor<'a> {
    fn new(stations: &'a [SightStation], index: usize) -> Self {
        Self { stations, index }
    }

    /// Axis point and road level under `p`: the cursor walks to the bracket that holds it, which
    /// is monotone along the ray and therefore cheap.
    fn at(&mut self, p: Point2) -> (Point2, f64) {
        let n = self.stations.len();
        let mut best = self.index.min(n - 1);
        if n < 2 {
            return (self.stations[best].pos.xz(), self.stations[best].pos.y);
        }
        let mut best_dist = self.segment_distance(best, p);
        loop {
            let mut moved = false;
            if best + 1 < n {
                let d = self.segment_distance(best + 1, p);
                if d < best_dist - 1e-9 {
                    best += 1;
                    best_dist = d;
                    moved = true;
                }
            }
            if !moved && best > 0 {
                let d = self.segment_distance(best - 1, p);
                if d < best_dist - 1e-9 {
                    best -= 1;
                    best_dist = d;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        self.index = best;
        let a = self.stations[best];
        let b = self.stations[(best + 1).min(n - 1)];
        let t = self.lerp_t(best, p);
        (a.pos.xz().lerp(b.pos.xz(), t), a.pos.y + (b.pos.y - a.pos.y) * t)
    }

    fn lerp_t(&self, i: usize, p: Point2) -> f64 {
        let a = self.stations[i].pos.xz();
        let b = self.stations[(i + 1).min(self.stations.len() - 1)].pos.xz();
        let seg = b - a;
        let len2 = seg.dot(seg);
        if len2 > 1e-9 {
            ((p - a).dot(seg) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    fn segment_distance(&self, i: usize, p: Point2) -> f64 {
        let a = self.stations[i].pos.xz();
        let b = self.stations[(i + 1).min(self.stations.len() - 1)].pos.xz();
        p.dist(a.lerp(b, self.lerp_t(i, p)))
    }
}

/// Which stations are forbidden to overtake, one flag per station, for one direction of travel.
///
/// `from_start` walks the road in the direction the sight values were measured (forward) and
/// `false` walks it backwards, which is the same state machine as seen by the oncoming driver.
/// `da1`/`da2` carry the threshold of each station, so a stretch that changes class or speed limit
/// changes its threshold with it.
pub fn forbidden_stations(
    sight: &[f64],
    stations: &[f64],
    da1: &[f64],
    da2: &[f64],
    from_start: bool,
) -> Vec<bool> {
    let n = sight.len().min(stations.len()).min(da1.len()).min(da2.len());
    let mut flags = vec![false; n];
    if n == 0 {
        return flags;
    }
    let mut order: Vec<usize> = (0..n).collect();
    if !from_start {
        order.reverse();
    }
    // Norma 3.1-IC, apartado 3.2: the permitted/forbidden state walks the road in the direction of
    // travel, and only a sight distance beyond the table 3.3 value brings the permission back.
    let mut allowed = true;
    for &i in &order {
        let threshold = if allowed { da1[i] } else { da2[i] };
        allowed = sight[i] >= threshold;
        flags[i] = !allowed;
    }
    // The norm also merges two forbidden stretches closer to each other than the table 3.3 value:
    // painting a dashed window there would only invite an overtaking that the next bend forbids.
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut current: Option<(usize, usize)> = None;
    for (pos, &i) in order.iter().enumerate() {
        if flags[i] {
            match &mut current {
                Some((_, end)) => *end = pos,
                None => current = Some((pos, pos)),
            }
        } else if let Some(run) = current.take() {
            runs.push(run);
        }
    }
    if let Some(run) = current {
        runs.push(run);
    }
    let mut merged: Vec<(usize, usize)> = Vec::with_capacity(runs.len());
    for run in runs {
        match merged.last_mut() {
            Some(last) => {
                let gap_start = order[last.1];
                let gap_end = order[run.0];
                let gap = (stations[gap_end] - stations[gap_start]).abs();
                let needed = da2[gap_start].max(da2[gap_end]);
                if gap < needed {
                    last.1 = run.1;
                } else {
                    merged.push(run);
                }
            }
            None => merged.push(run),
        }
    }
    for (start, end) in merged {
        for &i in &order[start..=end] {
            flags[i] = true;
        }
    }
    flags
}
