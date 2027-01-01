// SPDX-License-Identifier: AGPL-3.0-or-later

//! The `ai/pit_lane.ai` line: from the pit boxes to the point ahead where it joins the fast lane.
//!
//! Content Manager draws the pit lane out of this file, and the game's AI leaves the grid along
//! it, so it is the one spline that has to start where a car actually stands and end where the
//! racing line is. Its two ends are the whole point: a line that only walks the pit row leaves the
//! car nowhere to go, and one that starts off the boxes describes a pit no car is in.
//!
//! The line is built from the boxes the export writes as `AC_PIT_*` dummies, in the order they are
//! laid out along the road, and it then follows the fast lane with the sideways offset of the last
//! box fading to nothing, so every metre of it is on the carriageway the racing line already uses.

use crate::ai::AiSplinePoint;
use crate::exporter::SpawnTransform;
use crate::square::Squared;

/// How far the pit lane follows the fast lane from the last box before it is on the racing line,
/// in metres.
pub const PIT_MERGE_AHEAD_M: f32 = 25.0;

/// Gap between two generated points of the merge limb, in metres. The writer resamples the spline
/// anyway, so this only decides how closely the limb follows the curve of the road.
pub const PIT_MERGE_STEP_M: f32 = 2.5;

/// Speed the AI keeps inside the pit lane, in m/s (60 km/h).
pub const PIT_SPEED_MPS: f32 = 16.6;

/// Half width written for a point of the pit lane when the fast lane has nothing better, in metres.
pub const PIT_LANE_HALF_WIDTH_M: f32 = 2.5;

/// Distance between two positions on the X/Z plane, in metres.
fn distance_xz(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = b[0] - a[0];
    let dz = b[2] - a[2];
    (dx.squared() + dz.squared()).sqrt()
}

/// The pit lane of a track: the boxes in `pit_boxes`, then a limb that joins `fast_lane`.
///
/// Returns an empty vector when there is no box to start from or no racing line to join; the
/// caller then writes no file rather than an unreadable one.
pub fn pit_lane_spline(pits: &[SpawnTransform], fast_lane: &[AiSplinePoint]) -> Vec<AiSplinePoint> {
    if pits.is_empty() || fast_lane.len() < 2 {
        return Vec::new();
    }
    let lane = Lane::new(fast_lane);
    let total = lane.length();

    // The boxes are named and stored in grid order, which is not the order of the road: the line
    // has to run the way a car leaves, from the box that is rearmost along the lane.
    let mut row: Vec<(f32, [f32; 3])> = pits
        .iter()
        .filter(|pit| pit.position.iter().all(|coordinate| coordinate.is_finite()))
        .map(|pit| (lane.along_nearest([pit.position[0], pit.position[2]]), pit.position))
        .collect();
    if row.is_empty() {
        return Vec::new();
    }
    row.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1[0].total_cmp(&b.1[0]))
            .then_with(|| a.1[2].total_cmp(&b.1[2]))
    });

    let mut out: Vec<AiSplinePoint> = Vec::with_capacity(row.len() + 4);
    for &(along, position) in &row {
        let base = lane.at(along);
        let mut point = AiSplinePoint::new(
            [position[0], base.position[1], position[2]],
            PIT_LANE_HALF_WIDTH_M,
        );
        point.forward = Some(base.forward);
        point.normal = Some(base.normal);
        point.speed = PIT_SPEED_MPS;
        out.push(point);
    }

    // The limb: the sideways offset of the last box fades out along the racing line, so the line
    // ends on the fast lane instead of beside it.
    let (last_along, last_position) = *row.last().expect("a non-empty row");
    let last_base = lane.at(last_along);
    let offset = lane.lateral(last_base, [last_position[0], last_position[2]]);
    let steps = ((PIT_MERGE_AHEAD_M / PIT_MERGE_STEP_M).round() as usize).max(1);
    let mut previous = *out.last().expect("a non-empty line");
    for step in 1..=steps {
        let fraction = step as f32 / steps as f32;
        let along = (last_along + PIT_MERGE_AHEAD_M * fraction).min(total);
        let base = lane.at(along);
        let lateral = offset * (1.0 - fraction);
        let position = [
            base.position[0] + base.right[0] * lateral,
            base.position[1],
            base.position[2] + base.right[1] * lateral,
        ];
        let mut point = AiSplinePoint::new(position, PIT_LANE_HALF_WIDTH_M);
        point.forward = Some(base.forward);
        point.normal = Some(base.normal);
        point.width_left = base.width_left;
        point.width_right = base.width_right;
        point.side_left = base.width_left;
        point.side_right = base.width_right;
        point.speed = PIT_SPEED_MPS + (base.speed.max(PIT_SPEED_MPS) - PIT_SPEED_MPS) * fraction;
        if distance_xz(position, previous.position) >= 0.01 {
            out.push(point);
            previous = point;
        }
    }
    out
}

/// A point of the fast lane, as the pit lane needs it.
#[derive(Debug, Clone, Copy)]
struct LanePoint {
    position: [f32; 3],
    forward: [f32; 3],
    normal: [f32; 3],
    /// Across the lane, in the X/Z plane, in metres.
    right: [f32; 2],
    width_left: f32,
    width_right: f32,
    speed: f32,
    along: f32,
}

/// The fast lane as a polyline measured along its own length.
struct Lane {
    points: Vec<LanePoint>,
}

impl Lane {
    fn new(fast_lane: &[AiSplinePoint]) -> Self {
        let mut points = Vec::with_capacity(fast_lane.len());
        let mut along = 0.0_f32;
        for (index, source) in fast_lane.iter().enumerate() {
            if index > 0 {
                along += distance_xz(source.position, fast_lane[index - 1].position);
            }
            let next = fast_lane[(index + 1).min(fast_lane.len() - 1)].position;
            let previous = fast_lane[index.saturating_sub(1)].position;
            let mut forward = source
                .forward
                .unwrap_or([next[0] - previous[0], 0.0, next[2] - previous[2]]);
            let flat = (forward[0].squared() + forward[2].squared()).sqrt();
            forward = if flat > 1e-5 {
                [forward[0] / flat, 0.0, forward[2] / flat]
            } else {
                [0.0, 0.0, 1.0]
            };
            points.push(LanePoint {
                position: source.position,
                forward,
                normal: source.normal.unwrap_or([0.0, 1.0, 0.0]),
                right: [-forward[2], forward[0]],
                width_left: source.width_left.max(source.side_left),
                width_right: source.width_right.max(source.side_right),
                speed: source.speed,
                along,
            });
        }
        Self { points }
    }

    fn length(&self) -> f32 {
        self.points.last().map(|point| point.along).unwrap_or(0.0)
    }

    /// Distance along the lane of the point nearest `(x, z)` on the X/Z plane.
    fn along_nearest(&self, point: [f32; 2]) -> f32 {
        let mut best = (0usize, f32::INFINITY);
        for (index, lane) in self.points.iter().enumerate() {
            let distance = (lane.position[0] - point[0]).squared()
                + (lane.position[2] - point[1]).squared();
            if distance < best.1 {
                best = (index, distance);
            }
        }
        self.points[best.0].along
    }

    /// Interpolated lane point at `along` metres, clamped to the ends of the lane.
    fn at(&self, along: f32) -> LanePoint {
        let first = self.points[0];
        let last = *self.points.last().expect("a lane has points");
        if along <= first.along {
            return first;
        }
        if along >= last.along {
            return last;
        }
        let mut segment = 1usize;
        while segment < self.points.len() - 1 && self.points[segment].along < along {
            segment += 1;
        }
        let a = self.points[segment - 1];
        let b = self.points[segment];
        let span = (b.along - a.along).max(1e-6);
        let t = ((along - a.along) / span).clamp(0.0, 1.0);
        let lerp = |x: f32, y: f32| x + (y - x) * t;
        LanePoint {
            position: [
                lerp(a.position[0], b.position[0]),
                lerp(a.position[1], b.position[1]),
                lerp(a.position[2], b.position[2]),
            ],
            forward: a.forward,
            normal: a.normal,
            right: a.right,
            width_left: lerp(a.width_left, b.width_left),
            width_right: lerp(a.width_right, b.width_right),
            speed: lerp(a.speed, b.speed),
            along,
        }
    }

    /// Signed distance of `(x, z)` from `base` across the lane: positive to the right.
    fn lateral(&self, base: LanePoint, point: [f32; 2]) -> f32 {
        (point[0] - base.position[0]) * base.right[0] + (point[1] - base.position[2]) * base.right[1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ai::{read_ai_bytes, write_ai_bytes};

    /// A straight racing line along `+Z` at `x`, one point every ten metres.
    fn lane(x: f32, length_m: f32) -> Vec<AiSplinePoint> {
        (0..=(length_m as i32 / 10))
            .map(|step| {
                let mut point = AiSplinePoint::new([x, 0.0, step as f32 * 10.0], 3.5);
                point.forward = Some([0.0, 0.0, 1.0]);
                point.speed = 40.0;
                point
            })
            .collect()
    }

    fn pit(x: f32, z: f32) -> SpawnTransform {
        SpawnTransform::new([x, 0.0, z], [0.0, 0.0, 1.0])
    }

    /// The line starts on the rearmost box, has at least two points and ends on the racing line.
    #[test]
    fn the_pit_lane_starts_at_a_box_and_joins_the_fast_lane() {
        let fast_lane = lane(0.0, 200.0);
        // Two boxes beside the racing line, given in the order of the grid, not of the road.
        let pits = [pit(2.0, 40.0), pit(2.0, 8.0)];
        let line = pit_lane_spline(&pits, &fast_lane);
        assert!(line.len() >= 2, "{} points", line.len());

        let first = line[0].position;
        assert!(
            distance_xz(first, [2.0, 0.0, 8.0]) < 0.01,
            "the line starts at {first:?}, not at the rearmost box"
        );
        let last = *line.last().unwrap();
        assert!(
            last.position[0].abs() < 0.01,
            "the line ends {:.2} m beside the racing line",
            last.position[0]
        );
        assert!(
            distance_xz(last.position, [0.0, 0.0, 65.0]) < 1.0,
            "the line ends at {:?}, not a little ahead of the last box",
            last.position
        );

        // It runs forward, without doubling back: every point is behind the next one.
        for pair in line.windows(2) {
            assert!(
                pair[1].position[2] >= pair[0].position[2] - 0.01,
                "{:?} comes before {:?}",
                pair[1].position,
                pair[0].position
            );
        }
    }

    /// The file the writer produces reads back with the same points, starting at the box.
    #[test]
    fn the_written_pit_lane_reads_back_from_a_pit_box() {
        let fast_lane = lane(0.0, 120.0);
        let pits = [pit(1.8, 6.0), pit(1.8, 13.0)];
        let line = pit_lane_spline(&pits, &fast_lane);
        let bytes = write_ai_bytes(&line, false, Some(0)).expect("pit lane bytes");
        let file = read_ai_bytes(&bytes).expect("the file reads back");
        assert!(file.points.len() >= 2, "{} points", file.points.len());
        assert_eq!(file.header.lap_time, 0);
        let first = file.points[0];
        assert!(
            (first.x - 1.8).abs() < 0.01 && (first.z - 6.0).abs() < 0.01,
            "the file starts at ({}, {}), not at the pit box",
            first.x,
            first.z
        );
        assert!(
            file.points.windows(2).all(|pair| pair[1].dist > pair[0].dist),
            "the distances of the pit lane do not grow"
        );
    }

    /// One box is enough: a point-to-point stage has no pit street, only a place to start from.
    #[test]
    fn one_box_is_enough_to_leave_the_grid() {
        let fast_lane = lane(0.0, 80.0);
        let line = pit_lane_spline(&[pit(2.0, 4.0)], &fast_lane);
        assert!(line.len() >= 2, "{} points", line.len());
        assert!(distance_xz(line[0].position, [2.0, 0.0, 4.0]) < 0.01);
        assert!(line.last().unwrap().position[0].abs() < 0.01);
    }

    /// Without boxes or without a racing line there is no pit lane to write.
    #[test]
    fn no_boxes_or_no_racing_line_is_no_line() {
        assert!(pit_lane_spline(&[], &lane(0.0, 50.0)).is_empty());
        assert!(pit_lane_spline(&[pit(2.0, 4.0)], &[]).is_empty());
        let mut single = lane(0.0, 10.0);
        single.truncate(1);
        assert!(pit_lane_spline(&[pit(2.0, 4.0)], &single).is_empty());
    }
}
