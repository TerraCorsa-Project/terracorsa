// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Native Assetto Corsa binary `.ai` (`fast_lane.ai` and `pit_lane.ai`) reader and writer.
//!
//! # Exact format, version 7
//!
//! Taken field by field from AcTools (`AcTools/AiFile/AiPoint.cs`, `AiPointExtra.cs`,
//! `AiSpline.cs` and `AiSplineGrid.cs`), the reader Content Manager uses:
//!
//! ```text
//! i32  version            = 7
//! i32  point_count
//! i32  lap_time           (ms, informational)
//! i32  sample_count       (informational, usually 0)
//! point_count × { f32 x, y, z, length; i32 id }             20 bytes
//! i32  extra_count        (one extra record per point, so == point_count)
//! extra_count × { 18 × f32 }                                72 bytes
//! i32  has_grid           (0 = no spatial grid; 1 = AiSplineGrid follows)
//! ```
//!
//! The 18 floats of an extra record, in this order:
//!
//! ```text
//! speed, gas, brake, obsolete_lat_g, radius, side_left, side_right, camber, direction,
//! normal.x, normal.y, normal.z, length, forward.x, forward.y, forward.z, tag, grade
//! ```
//!
//! `radius` is in metres, `direction` is the heading in radians and `length` repeats the
//! accumulated distance of the point. The order is not free: AC dereferences these fields by
//! offset, so writing them in another order makes the AI spline unusable.
//!
//! The track builder writes `has_grid = 0`: AcTools reads that as “no grid” (`HasGrid` stays
//! `false` and the optional block is skipped), so the value disables the spatial index without
//! leaving an unread tail in the file. Real Kunos tracks carry a grid, but it is an acceleration
//! structure the game rebuilds from the points, not part of the spline geometry.
//!
//! The spline is resampled to a fixed [`AI_STEP_M`] before it is written: AC's
//! `AISpline::calculateNormals` walks consecutive points, and a spline with duplicated or
//! sub-decimetre steps gives it zero-length segments to normalise.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::{AcFormatsError, Result};

/// Assetto Corsa `.ai` binary header version.
pub const AI_FORMAT_VERSION: i32 = 7;

/// Exact serialized byte size of an [`AiPoint`] record (`[x, y, z, dist, id]`).
pub const AI_POINT_BYTES: usize = 20;

/// Exact serialized byte size of an [`AiPointExtra`] record (`18 * f32`).
pub const AI_POINT_EXTRA_BYTES: usize = 72;

/// Distance between consecutive spline points written to the file, in metres.
///
/// Reference AC splines run at roughly one point per metre; a uniform step is what keeps
/// `AISpline::calculateNormals` away from zero-length segments.
pub const AI_STEP_M: f32 = 1.0;

/// Smallest gap allowed between two consecutive written points, in metres.
pub const AI_MIN_POINT_GAP_M: f32 = 0.5;

/// Distance between the two ends of a cusp under which the line has come back over itself and the
/// point between them is a spike, in metres.
///
/// A cusp is the line going out and coming back within a metre or two: a way that doubles back on a
/// split node, a roundabout the graph enters twice. The excursion adds nothing to the route and it
/// leaves the forward vector of the point at the tip pointing the other way, which is a place the
/// AI stops on.
pub const AI_CUSP_APART_M: f32 = 1.2;

/// Length of path between the two ends of a cusp above which the excursion is a stretch of road
/// driven out and back, not a spike, in metres. A dead end of a lane is twenty or a hundred metres
/// long and has to stay: it is the only way in and out of it.
pub const AI_CUSP_PATH_M: f32 = 4.0;

/// How many times longer than the straight distance between its ends the path of a cusp has to be,
/// so that noise on a nearly straight line is not taken for one.
pub const AI_CUSP_RATIO: f32 = 1.5;

/// Radius written for a point the line runs straight through, in metres: no bend to steer. It is
/// the value the format's readers treat as «no curve» and the one a degenerate triangle of points
/// keeps.
pub const MAX_TURN_RADIUS_M: f32 = 10_000.0;

/// Lowest target speed written to a point, in metres per second: the crawl of the tightest corner.
///
/// A point asking for less than about twenty kilometres an hour is a point the AI stops on, and the
/// audit reads it as a broken spline. It matches the floor of the centreline's own speed profile
/// (`AI_LOWEST_SPEED_MPS` in the solver), so a line that estimates its speeds and one that is given
/// them agree at a hairpin.
pub const AI_LOWEST_SPEED_MPS: f32 = 6.0;

/// Value of the trailing `has_grid` field when no spatial grid follows (AcTools: `!= 0` means
/// a grid block is present).
pub const AI_NO_GRID: i32 = 0;

/// High-level spline waypoint used to build AC `.ai` files.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct AiSplinePoint {
    pub position: [f32; 3],
    pub width_left: f32,
    pub width_right: f32,
    pub camber: f32,
    pub normal: Option<[f32; 3]>,
    pub forward: Option<[f32; 3]>,
    pub side_left: f32,
    pub side_right: f32,
    /// Speed the AI should target here, in m/s. Zero or negative asks for an estimate from the
    /// local radius.
    pub speed: f32,
}

impl AiSplinePoint {
    /// Creates a spline point with symmetric half-widths and flat defaults.
    pub fn new(position: [f32; 3], half_width: f32) -> Self {
        Self {
            position,
            width_left: half_width,
            width_right: half_width,
            camber: 0.0,
            normal: None,
            forward: None,
            side_left: half_width,
            side_right: half_width,
            speed: 0.0,
        }
    }
}

/// Binary `.ai` header (16 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AiHeader {
    pub header_version: i32,
    pub point_count: i32,
    pub lap_time: i32,
    pub sample_count: i32,
}

/// 20-byte primary AI spline record `[x, y, z, dist, id]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AiPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub dist: f32,
    pub id: i32,
}

/// 72-byte extended AI spline record (`18 * f32`), in the order AC reads it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AiPointExtra {
    pub speed: f32,
    pub gas: f32,
    pub brake: f32,
    pub obsolete_lat_g: f32,
    pub radius: f32,
    pub side_left: f32,
    pub side_right: f32,
    pub camber: f32,
    pub direction: f32,
    pub normal: [f32; 3],
    pub length: f32,
    pub forward: [f32; 3],
    pub tag: f32,
    pub grade: f32,
}

/// A parsed `.ai` file: header, points, extras and whether a grid block follows.
#[derive(Debug, Clone, PartialEq)]
pub struct AiSplineFile {
    pub header: AiHeader,
    pub points: Vec<AiPoint>,
    pub extras: Vec<AiPointExtra>,
    pub has_grid: bool,
}

/// Parses the bytes of an AC `.ai` file written in format version 7.
pub fn read_ai_bytes(bytes: &[u8]) -> Result<AiSplineFile> {
    fn take<'a>(bytes: &'a [u8], pos: &mut usize, n: usize) -> Result<&'a [u8]> {
        let end = pos
            .checked_add(n)
            .filter(|end| *end <= bytes.len())
            .ok_or_else(|| {
                AcFormatsError::InvalidAi(format!(
                    "AI file ends at {} bytes but needs {} more",
                    bytes.len(),
                    n
                ))
            })?;
        let slice = &bytes[*pos..end];
        *pos = end;
        Ok(slice)
    }
    fn f32_at(bytes: &[u8], pos: &mut usize) -> Result<f32> {
        Ok(f32::from_le_bytes(take(bytes, pos, 4)?.try_into().unwrap()))
    }
    fn i32_at(bytes: &[u8], pos: &mut usize) -> Result<i32> {
        Ok(i32::from_le_bytes(take(bytes, pos, 4)?.try_into().unwrap()))
    }

    let mut pos = 0;
    let header = AiHeader {
        header_version: i32_at(bytes, &mut pos)?,
        point_count: i32_at(bytes, &mut pos)?,
        lap_time: i32_at(bytes, &mut pos)?,
        sample_count: i32_at(bytes, &mut pos)?,
    };
    if header.header_version != AI_FORMAT_VERSION {
        return Err(AcFormatsError::InvalidAi(format!(
            "unsupported AI format version {}",
            header.header_version
        )));
    }
    if header.point_count < 2 {
        return Err(AcFormatsError::InvalidAi(format!(
            "AI spline declares {} points",
            header.point_count
        )));
    }
    let n = header.point_count as usize;
    let mut points = Vec::with_capacity(n);
    for _ in 0..n {
        points.push(AiPoint {
            x: f32_at(bytes, &mut pos)?,
            y: f32_at(bytes, &mut pos)?,
            z: f32_at(bytes, &mut pos)?,
            dist: f32_at(bytes, &mut pos)?,
            id: i32_at(bytes, &mut pos)?,
        });
    }
    let extra_count = i32_at(bytes, &mut pos)?;
    if extra_count != header.point_count {
        return Err(AcFormatsError::InvalidAi(format!(
            "AI file declares {extra_count} extra records for {} points",
            header.point_count
        )));
    }
    let mut extras = Vec::with_capacity(n);
    for _ in 0..extra_count.max(0) {
        extras.push(AiPointExtra {
            speed: f32_at(bytes, &mut pos)?,
            gas: f32_at(bytes, &mut pos)?,
            brake: f32_at(bytes, &mut pos)?,
            obsolete_lat_g: f32_at(bytes, &mut pos)?,
            radius: f32_at(bytes, &mut pos)?,
            side_left: f32_at(bytes, &mut pos)?,
            side_right: f32_at(bytes, &mut pos)?,
            camber: f32_at(bytes, &mut pos)?,
            direction: f32_at(bytes, &mut pos)?,
            normal: [
                f32_at(bytes, &mut pos)?,
                f32_at(bytes, &mut pos)?,
                f32_at(bytes, &mut pos)?,
            ],
            length: f32_at(bytes, &mut pos)?,
            forward: [
                f32_at(bytes, &mut pos)?,
                f32_at(bytes, &mut pos)?,
                f32_at(bytes, &mut pos)?,
            ],
            tag: f32_at(bytes, &mut pos)?,
            grade: f32_at(bytes, &mut pos)?,
        });
    }
    let has_grid = i32_at(bytes, &mut pos)? != AI_NO_GRID;
    Ok(AiSplineFile {
        header,
        points,
        extras,
        has_grid,
    })
}

/// Reads an AC `.ai` file (`fast_lane.ai` or `pit_lane.ai`) from disk.
pub fn read_ai_file(path: &Path) -> Result<AiSplineFile> {
    let bytes = std::fs::read(path)?;
    read_ai_bytes(&bytes)
}

/// Resamples `points` at a fixed arc-length step, dropping duplicated and sub-metre input points and
/// the cusps where the line doubles back over itself.
///
/// The result never has two consecutive points closer than [`AI_MIN_POINT_GAP_M`] and starts and
/// ends on the original endpoints.
pub fn resample_spline(points: &[AiSplinePoint], step_m: f32) -> Vec<AiSplinePoint> {
    // The cusp is dropped from the waypoints before they are laid out, and from the line once it is
    // laid out: sampling a spike every metre can put the tip between two written points and leave the
    // excursion spread over the steps either side of it.
    let mut source = clean_points(points);
    let folded = drop_cusps(&mut source);
    let mut out = resample_clean(&source, step_m);
    if drop_cusps(&mut out) || folded {
        // The drop leaves one step longer than the rest where the line used to fold: the line is
        // laid out again so the spline keeps the one-metre step the game expects.
        out = resample_clean(&out, step_m);
    }
    out
}

/// Drops the point at the tip of every cusp the line folds back on, returning whether it dropped
/// any.
///
/// The test is the path between the two neighbours of a point against the straight distance between
/// them: a spike goes a metre or two out and comes back to within [`AI_CUSP_APART_M`] of where it
/// left, while a hairpin of a road comes back no closer than the width of the carriageway, and a
/// lane driven out and back is longer than [`AI_CUSP_PATH_M`]. Only the point at the tip goes, so
/// the line keeps the shape of the road and none of its points move.
fn drop_cusps(points: &mut Vec<AiSplinePoint>) -> bool {
    if points.len() < 3 {
        return false;
    }
    let mut kept: Vec<AiSplinePoint> = Vec::with_capacity(points.len());
    kept.push(points[0]);
    let mut dropped = false;
    let mut previous_dropped = false;
    let mut rejoined = false;
    for index in 1..points.len() - 1 {
        let previous = points[index - 1].position;
        let here = points[index].position;
        let next = points[index + 1].position;
        let apart = distance(previous, next);
        let path = distance(previous, here) + distance(here, next);
        // A cusp is a spike: the two ends of the excursion are on top of each other while the path
        // between them is not. A hairpin of a road turns a hundred degrees in a metre and comes back
        // no closer than the width of the carriageway, so it stays where it is.
        let cut = apart <= AI_CUSP_APART_M
            && path <= AI_CUSP_PATH_M
            && path >= AI_CUSP_RATIO * apart
            && !previous_dropped;
        previous_dropped = cut;
        if cut {
            dropped = true;
            // The point before the cusp and the one the line rejoins it at turn through the cut: the
            // tangent they carry is the one of the leg that is gone, so the direction of the line is
            // taken from the points themselves where the extras are built.
            if let Some(last) = kept.last_mut() {
                last.forward = None;
            }
            rejoined = true;
            continue;
        }
        let mut point = points[index];
        if rejoined {
            point.forward = None;
            rejoined = false;
        }
        kept.push(point);
    }
    kept.push(*points.last().expect("a line of at least three points"));
    if dropped {
        *points = kept;
    }
    dropped
}

/// The body of [`resample_spline`]: the fixed-step line over `points`.
fn resample_clean(points: &[AiSplinePoint], step_m: f32) -> Vec<AiSplinePoint> {
    let clean = clean_points(points);
    if clean.len() < 2 {
        return clean;
    }

    let mut cum = Vec::with_capacity(clean.len());
    let mut total = 0.0_f32;
    cum.push(0.0);
    for w in clean.windows(2) {
        total += distance(w[0].position, w[1].position);
        cum.push(total);
    }

    let step = step_m.max(0.5);
    let mut out = Vec::with_capacity((total / step).ceil() as usize + 2);
    out.push(clean[0]);
    let mut seg = 1usize;
    let mut target = step;
    while target <= total - step * 0.5 {
        while seg < cum.len() - 1 && cum[seg] < target {
            seg += 1;
        }
        let span = (cum[seg] - cum[seg - 1]).max(1e-6);
        let t = ((target - cum[seg - 1]) / span).clamp(0.0, 1.0);
        out.push(interpolate(&clean[seg - 1], &clean[seg], t));
        target += step;
    }
    let last = *clean.last().unwrap();
    if distance(out.last().unwrap().position, last.position) >= AI_MIN_POINT_GAP_M {
        out.push(last);
    } else if out.len() > 1 {
        let prior = out.len() - 2;
        out[prior] = interpolate(&clean[clean.len() - 2], &last, 1.0);
        out.push(last);
        if distance(out[prior].position, out[prior + 1].position) < AI_MIN_POINT_GAP_M {
            out.pop();
        }
    }
    out
}

/// The waypoints a line can be built from: the finite ones, with a point closer than
/// [`AI_MIN_POINT_GAP_M`] to the one before it dropped.
fn clean_points(points: &[AiSplinePoint]) -> Vec<AiSplinePoint> {
    let mut clean: Vec<AiSplinePoint> = Vec::with_capacity(points.len());
    for p in points {
        if !p.position.iter().all(|c| c.is_finite()) {
            continue;
        }
        if let Some(last) = clean.last() {
            let d = distance(last.position, p.position);
            if d < AI_MIN_POINT_GAP_M {
                continue;
            }
        }
        clean.push(*p);
    }
    clean
}

fn interpolate(a: &AiSplinePoint, b: &AiSplinePoint, t: f32) -> AiSplinePoint {
    let lerp = |x: f32, y: f32| x + (y - x) * t;
    AiSplinePoint {
        position: [
            lerp(a.position[0], b.position[0]),
            lerp(a.position[1], b.position[1]),
            lerp(a.position[2], b.position[2]),
        ],
        width_left: lerp(a.width_left, b.width_left),
        width_right: lerp(a.width_right, b.width_right),
        camber: lerp(a.camber, b.camber),
        normal: match (a.normal, b.normal) {
            (Some(x), Some(y)) => Some(normalize3(
                [lerp(x[0], y[0]), lerp(x[1], y[1]), lerp(x[2], y[2])],
                y,
            )),
            (Some(x), None) => Some(x),
            (None, Some(y)) => Some(y),
            (None, None) => None,
        },
        forward: match (a.forward, b.forward) {
            (Some(x), Some(y)) => Some(normalize3(
                [lerp(x[0], y[0]), lerp(x[1], y[1]), lerp(x[2], y[2])],
                y,
            )),
            (Some(x), None) => Some(x),
            (None, Some(y)) => Some(y),
            (None, None) => None,
        },
        side_left: lerp(a.side_left, b.side_left),
        side_right: lerp(a.side_right, b.side_right),
        speed: lerp(a.speed, b.speed),
    }
}

fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Builds `(AiHeader, Vec<AiPoint>, Vec<AiPointExtra>)` from raw spline waypoints.
///
/// The waypoints are resampled to [`AI_STEP_M`] first; the returned records already carry the
/// exact serialized values.
pub fn build_ai_records(
    points: &[AiSplinePoint],
    closed_loop: bool,
    estimated_lap_time_ms: Option<i32>,
) -> Result<(AiHeader, Vec<AiPoint>, Vec<AiPointExtra>)> {
    let points = resample_spline(points, AI_STEP_M);
    if points.len() < 2 {
        return Err(AcFormatsError::InvalidAi(
            "AI spline requires at least 2 points after resampling".to_string(),
        ));
    }
    if points.len() > i32::MAX as usize {
        return Err(AcFormatsError::InvalidAi(format!(
            "AI spline has {} points",
            points.len()
        )));
    }

    let n = points.len();
    let mut ai_points = Vec::with_capacity(n);
    let mut extras = Vec::with_capacity(n);

    let mut cumulative_dist = 0.0_f32;
    for i in 0..n {
        let p = points[i].position;
        if i > 0 {
            cumulative_dist += distance(points[i - 1].position, p);
        }

        ai_points.push(AiPoint {
            x: p[0],
            y: p[1],
            z: p[2],
            dist: cumulative_dist,
            id: i as i32,
        });

        let next_pos = if i + 1 < n {
            points[i + 1].position
        } else if closed_loop {
            points[0].position
        } else {
            points[i].position
        };
        let prev_pos = if i > 0 {
            points[i - 1].position
        } else if closed_loop {
            points[n - 1].position
        } else {
            points[i].position
        };

        let fwd = if let Some(f) = points[i].forward {
            normalize3(f, [0.0, 0.0, 1.0])
        } else {
            normalize3(
                [
                    next_pos[0] - prev_pos[0],
                    next_pos[1] - prev_pos[1],
                    next_pos[2] - prev_pos[2],
                ],
                [0.0, 0.0, 1.0],
            )
        };

        let normal = normalize3(points[i].normal.unwrap_or([0.0, 1.0, 0.0]), [0.0, 1.0, 0.0]);
        let direction = fwd[0].atan2(fwd[2]);

        let horiz = (fwd[0] * fwd[0] + fwd[2] * fwd[2]).sqrt().max(1e-5);
        let grade = fwd[1] / horiz;

        let radius = estimate_turn_radius(prev_pos, p, next_pos);
        let speed = if points[i].speed.is_finite() && points[i].speed > 0.0 {
            points[i].speed
        } else {
            estimate_speed(radius)
        };

        extras.push(AiPointExtra {
            speed,
            gas: 0.0,
            brake: 0.0,
            obsolete_lat_g: 0.0,
            radius,
            side_left: points[i].side_left,
            side_right: points[i].side_right,
            camber: points[i].camber,
            direction,
            normal,
            length: cumulative_dist,
            forward: fwd,
            tag: 0.0,
            grade,
        });
    }

    let total_length_m = if closed_loop {
        let last = points[n - 1].position;
        let first = points[0].position;
        cumulative_dist + distance(last, first)
    } else {
        cumulative_dist
    };

    let lap_time = estimated_lap_time_ms.unwrap_or_else(|| {
        let mean_speed = extras.iter().map(|e| e.speed).sum::<f32>() / n as f32;
        ((total_length_m / mean_speed.max(1.0)) * 1000.0) as i32
    });

    let header = AiHeader {
        header_version: AI_FORMAT_VERSION,
        point_count: n as i32,
        lap_time,
        sample_count: 0,
    };

    Ok((header, ai_points, extras))
}

/// Serializes AI spline waypoints to AC `.ai` binary bytes.
pub fn write_ai_bytes(
    points: &[AiSplinePoint],
    closed_loop: bool,
    estimated_lap_time_ms: Option<i32>,
) -> Result<Vec<u8>> {
    let (header, ai_points, extras) =
        build_ai_records(points, closed_loop, estimated_lap_time_ms)?;
    let total_size = 16
        + ai_points.len() * AI_POINT_BYTES
        + 4
        + extras.len() * AI_POINT_EXTRA_BYTES
        + 4;
    let mut out = Vec::with_capacity(total_size);
    write_ai_to_writer(&header, &ai_points, &extras, &mut out)?;
    Ok(out)
}

/// Writes an AC `.ai` file (`fast_lane.ai` or `pit_lane.ai`) to disk.
pub fn write_ai_file(
    points: &[AiSplinePoint],
    closed_loop: bool,
    estimated_lap_time_ms: Option<i32>,
    path: &Path,
) -> Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let (header, ai_points, extras) =
        build_ai_records(points, closed_loop, estimated_lap_time_ms)?;
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    write_ai_to_writer(&header, &ai_points, &extras, &mut writer)?;
    writer.flush()?;
    Ok(())
}

fn write_ai_to_writer<W: Write>(
    header: &AiHeader,
    points: &[AiPoint],
    extras: &[AiPointExtra],
    w: &mut W,
) -> Result<()> {
    w.write_all(&header.header_version.to_le_bytes())?;
    w.write_all(&header.point_count.to_le_bytes())?;
    w.write_all(&header.lap_time.to_le_bytes())?;
    w.write_all(&header.sample_count.to_le_bytes())?;

    for pt in points {
        w.write_all(&pt.x.to_le_bytes())?;
        w.write_all(&pt.y.to_le_bytes())?;
        w.write_all(&pt.z.to_le_bytes())?;
        w.write_all(&pt.dist.to_le_bytes())?;
        w.write_all(&pt.id.to_le_bytes())?;
    }

    w.write_all(&(extras.len() as i32).to_le_bytes())?;
    for ex in extras {
        for f in [
            ex.speed,
            ex.gas,
            ex.brake,
            ex.obsolete_lat_g,
            ex.radius,
            ex.side_left,
            ex.side_right,
            ex.camber,
            ex.direction,
        ] {
            w.write_all(&f.to_le_bytes())?;
        }
        for f in ex.normal {
            w.write_all(&f.to_le_bytes())?;
        }
        for f in [
            ex.length,
            ex.forward[0],
            ex.forward[1],
            ex.forward[2],
            ex.tag,
            ex.grade,
        ] {
            w.write_all(&f.to_le_bytes())?;
        }
    }

    w.write_all(&AI_NO_GRID.to_le_bytes())?;
    Ok(())
}

fn normalize3(v: [f32; 3], fallback: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-6 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        fallback
    }
}

/// Speed for a point that does not carry one: a 0.9-g lateral limit on the local radius, kept
/// between [`AI_LOWEST_SPEED_MPS`] and 50 m/s.
fn estimate_speed(radius: f32) -> f32 {
    (0.9 * 9.81 * radius.max(1.0))
        .sqrt()
        .clamp(AI_LOWEST_SPEED_MPS, 50.0)
}

/// Radius of the widest circle the line can turn on at `b`, in metres: 10 000 for a straight.
///
/// A circle through the three points is what a bend is, but it says nothing about a line that
/// comes straight back: the three points of an out-and-back lie on one line and the circle through
/// them has no radius at all, which is how a reversal used to be written down as a straight. The
/// turn the travel direction takes at `b` is what tells the two apart — zero when the line carries
/// on, π when it turns round — so the radius the line actually needs, the metres run per radian of
/// turn, is taken together with the circle's and the tighter one wins.
fn estimate_turn_radius(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f32 {
    let abx = b[0] - a[0];
    let abz = b[2] - a[2];
    let bcx = c[0] - b[0];
    let bcz = c[2] - b[2];
    let acx = c[0] - a[0];
    let acz = c[2] - a[2];

    let ab = (abx * abx + abz * abz).sqrt();
    let bc = (bcx * bcx + bcz * bcz).sqrt();
    let ac = (acx * acx + acz * acz).sqrt();
    if ab < 1e-4 || bc < 1e-4 {
        return MAX_TURN_RADIUS_M;
    }
    let turn = ((abx * bcx + abz * bcz) / (ab * bc))
        .clamp(-1.0, 1.0)
        .acos();
    let from_turn = if turn < 1e-3 {
        MAX_TURN_RADIUS_M
    } else {
        0.5 * (ab + bc) / turn
    };

    let area2 = (abx * acz - abz * acx).abs();
    let from_circle = if area2 < 1e-4 {
        MAX_TURN_RADIUS_M
    } else {
        (ab * bc * ac) / (2.0 * area2)
    };
    from_turn.min(from_circle).min(MAX_TURN_RADIUS_M)
}
