// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Rigid (and optionally scaled) alignment of two AI lines in the plane.
//!
//! Two exports of the same road do not share a coordinate frame: one can be georeferenced, the
//! other centred on its own origin, one can be rotated, and a re-export can be shifted by a few
//! metres. Comparing frames of the same corner therefore starts by finding the
//! similarity transform — rotation, translation, uniform scale — that takes one line onto the
//! other, with an iterative closest point fit and a robust trim so a bridge or a badly placed
//! stretch cannot drag the fit.
//!
//! When even the best fit keeps a large residual, the two lines are not the same road: the
//! comparison then falls back to pairing the stations by equal fraction of the route length, which
//! is the only meaningful pairing left.

use serde::Serialize;

use super::metrics::RouteIndex;
use terracorsa_road_solver::square::Squared;

/// A similarity transform of the plane: rotate by `angle`, scale, translate, and shift height.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct PlanarTransform {
    pub scale: f32,
    pub angle_rad: f32,
    pub tx: f32,
    pub tz: f32,
    /// Height shift applied on top, in metres.
    pub dy: f32,
}

impl PlanarTransform {
    pub fn identity() -> Self {
        Self {
            scale: 1.0,
            angle_rad: 0.0,
            tx: 0.0,
            tz: 0.0,
            dy: 0.0,
        }
    }

    /// The transform of a point.
    pub fn apply(&self, point: [f32; 3]) -> [f32; 3] {
        let (sin, cos) = self.angle_rad.sin_cos();
        [
            self.scale * (cos * point[0] - sin * point[2]) + self.tx,
            point[1] + self.dy,
            self.scale * (sin * point[0] + cos * point[2]) + self.tz,
        ]
    }

    /// The transform of a direction: the translation and the height shift do not apply.
    pub fn apply_direction(&self, direction: [f32; 3]) -> [f32; 3] {
        let (sin, cos) = self.angle_rad.sin_cos();
        [
            self.scale * (cos * direction[0] - sin * direction[2]),
            direction[1],
            self.scale * (sin * direction[0] + cos * direction[2]),
        ]
    }

    /// The same transform as a 4 × 4 matrix in the row-major convention of the format.
    pub fn matrix(&self) -> [f32; 16] {
        let (sin, cos) = self.angle_rad.sin_cos();
        [
            self.scale * cos,
            0.0,
            self.scale * sin,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            -self.scale * sin,
            0.0,
            self.scale * cos,
            0.0,
            self.tx,
            self.dy,
            self.tz,
            1.0,
        ]
    }

    /// `next` applied after `self`.
    pub fn then(&self, next: &PlanarTransform) -> PlanarTransform {
        PlanarTransform {
            scale: self.scale * next.scale,
            angle_rad: self.angle_rad + next.angle_rad,
            tx: next.scale * (next.angle_rad.cos() * self.tx - next.angle_rad.sin() * self.tz)
                + next.tx,
            tz: next.scale * (next.angle_rad.sin() * self.tx + next.angle_rad.cos() * self.tz)
                + next.tz,
            dy: self.dy + next.dy,
        }
    }

    /// Rotation in degrees, positive from +X towards +Z.
    pub fn angle_deg(&self) -> f32 {
        // The composition of two turns can leave the angle at 343° for a -17° turn, which reads
        // wrong in a report: it is wrapped into (-180, 180].
        let mut degrees = self.angle_rad.to_degrees() % 360.0;
        if degrees > 180.0 {
            degrees -= 360.0;
        } else if degrees <= -180.0 {
            degrees += 360.0;
        }
        degrees
    }

    /// The transform that undoes this one.
    pub fn inverse(&self) -> PlanarTransform {
        let scale = if self.scale.abs() < 1e-6 {
            1.0
        } else {
            1.0 / self.scale
        };
        PlanarTransform {
            scale,
            angle_rad: -self.angle_rad,
            tx: -scale * (self.angle_rad.cos() * self.tx + self.angle_rad.sin() * self.tz),
            tz: -scale * (-self.angle_rad.sin() * self.tx + self.angle_rad.cos() * self.tz),
            dy: -self.dy,
        }
    }
}

/// How the two lines were paired.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum AlignMethod {
    /// The lines are the same road: an iterative closest point fit found the transform.
    Icp,
    /// The fit did not converge on a believable transform, so stations are paired by equal
    /// fraction of the length.
    Fractions,
}

/// Result of aligning line B onto line A.
#[derive(Debug, Clone, Serialize)]
pub struct Alignment {
    pub method: AlignMethod,
    /// Transform that takes a point of B into the frame of A.
    pub transform: PlanarTransform,
    /// Residual distance between the paired points, in metres.
    pub rms_m: f32,
    pub max_m: f32,
    /// Points the fit kept after the robust trim.
    pub matched: usize,
    /// Points of the lines that were compared.
    pub points: usize,
    /// Whether the lines run in opposite directions.
    pub reversed: bool,
    /// Residual as a share of the length of the shorter line.
    pub relative: f32,
}

impl Alignment {
    fn fractions() -> Self {
        Self {
            method: AlignMethod::Fractions,
            transform: PlanarTransform::identity(),
            rms_m: 0.0,
            max_m: 0.0,
            matched: 0,
            points: 0,
            reversed: false,
            relative: 0.0,
        }
    }
}

/// Largest residual, as a share of the shorter line, at which two lines are still taken to be the
/// same road.
const SAME_ROAD_RELATIVE_RESIDUAL: f32 = 0.02;

/// Smallest residual, in metres, under which two lines are taken to be the same road even when
/// their length is short.
const SAME_ROAD_ABSOLUTE_RESIDUAL_M: f32 = 10.0;

/// Distance under which a point of one line counts as lying on the other, in metres.
const COVERAGE_M: f32 = 10.0;

/// Aligns `b` onto `a`, trying both directions of travel, and falls back to pairing by fraction of
/// length when no fitting transform is believable.
pub fn align_routes(a: &[[f32; 3]], b: &[[f32; 3]]) -> Alignment {
    let a_resampled = super::resample(a, 5.0);
    let b_resampled = super::resample(b, 5.0);
    let mut alignment = Alignment::fractions();
    alignment.points = a_resampled.len().min(b_resampled.len());
    if a_resampled.len() < 8 || b_resampled.len() < 8 {
        return alignment;
    }
    // The direction of travel is not part of the fit — the closest-point match works on the set of
    // points, so a stage driven the other way round fits just as well — and it is read afterwards
    // from the order in which the points of B land on A.
    let Some(best) = fit(&a_resampled, &b_resampled) else {
        return alignment;
    };
    let shorter = super::route_length(&a_resampled)
        .min(super::route_length(&b_resampled))
        .max(1.0);
    let relative = best.rms_m / shorter;
    // Two exports of one road are in metres and in the same units, so a fit that has to stretch the
    // line by a third is not describing the same road even when its residual is small: a shape can
    // always be squeezed onto another one. The share of points that found a partner says the same
    // from the other side.
    let plausible_scale = (0.8..=1.25).contains(&best.transform.scale);
    let covered = best.points > 0 && best.matched as f32 / best.points as f32 >= 0.5;
    let same_road = plausible_scale
        && covered
        && (best.rms_m <= SAME_ROAD_ABSOLUTE_RESIDUAL_M
            || relative <= SAME_ROAD_RELATIVE_RESIDUAL);
    // The order in which one line lands on the other only tells the direction of travel when the
    // fit that put it there is the same road: read through a transform that squashed the line to a
    // third, it says «backwards» about a stage that is driven forwards, which is worse than saying
    // nothing.
    let reversed = same_road && best.reversed;
    if same_road {
        Alignment {
            relative,
            reversed,
            ..best
        }
    } else {
        Alignment {
            rms_m: best.rms_m,
            max_m: best.max_m,
            matched: best.matched,
            points: best.points,
            reversed,
            transform: PlanarTransform::identity(),
            method: AlignMethod::Fractions,
            relative,
        }
    }
}

/// Runs the iterative closest point fit of `b` onto `a`.
fn fit(a: &[[f32; 3]], b: &[[f32; 3]]) -> Option<Alignment> {
    let a_index = RouteIndex::new(a);
    if a_index.points().is_empty() || b.len() < 4 {
        return None;
    }
    // Neither the rotation nor the offset of the second frame is known in advance, and a wavy road
    // seen twenty degrees off is a different shape: one start lands in whatever local minimum the
    // first matches make. The sweep runs on a subsample of the line, which is what keeps it cheap
    // on a forty-kilometre stage, and the winner is refined on all of it.
    let stride = (b.len() / 400).max(1);
    let coarse: Vec<[f32; 3]> = b.iter().step_by(stride).copied().collect();
    let mut best: Option<(PlanarTransform, f32)> = None;
    for angle in candidate_angles(a, &coarse) {
        let start = initial_transform(a, &coarse, angle);
        let (transform, rms) = iterate(&a_index, &coarse, start, 30);
        if best.is_none_or(|(_, current)| rms < current) {
            best = Some((transform, rms));
        }
    }
    let (start, _) = best?;
    let (transform, _) = iterate(&a_index, b, start, 60);
    let mut transform = transform;

    // Height is not part of the planar fit: one datum can sit metres above the other, and a fit
    // that mixed them would tilt the road to compensate.
    let mut heights: Vec<f32> = Vec::with_capacity(b.len());
    let mut scored: Vec<(usize, usize, f32)> = Vec::with_capacity(b.len());
    let mut sum = 0.0_f64;
    let mut max = 0.0_f32;
    for (index, point) in b.iter().enumerate() {
        let moved = transform.apply(*point);
        let Some((arrival, target, distance)) =
            a_index.project(moved[0], moved[2], COVERAGE_M)
        else {
            continue;
        };
        heights.push(arrival[1] - moved[1]);
        sum += f64::from(distance * distance);
        max = max.max(distance);
        scored.push((index, target, distance));
    }
    if scored.is_empty() {
        return None;
    }
    heights.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    transform.dy += heights[heights.len() / 2];
    let reversed = travels_backwards(&a_index, b, &transform);
    Some(Alignment {
        method: AlignMethod::Icp,
        transform,
        rms_m: (sum / scored.len() as f64).sqrt() as f32,
        max_m: max,
        matched: scored.len(),
        points: b.len(),
        reversed,
        relative: 0.0,
    })
}

/// Turns tried at the start of the fit, in radians: every 15° plus the angle that takes the chord
/// of one line onto the chord of the other, which is usually the answer to within a few degrees.
fn candidate_angles(a: &[[f32; 3]], b: &[[f32; 3]]) -> Vec<f32> {
    let mut angles: Vec<f32> = (0..24)
        .map(|step| step as f32 * std::f32::consts::TAU / 24.0)
        .collect();
    if let (Some(a_chord), Some(b_chord)) = (chord(a), chord(b)) {
        // A chord is `[x, z]`: the angle of a direction in the plane is `atan2(z, x)`.
        angles.push(b_chord[1].atan2(b_chord[0]) - a_chord[1].atan2(a_chord[0]));
    }
    angles
}

/// Direction from the first point of a line to its last, in the plane.
fn chord(points: &[[f32; 3]]) -> Option<[f32; 2]> {
    let first = *points.first()?;
    let last = *points.last()?;
    let direction = [last[0] - first[0], last[2] - first[2]];
    let length = (direction[0] * direction[0] + direction[1] * direction[1]).sqrt();
    if length < 1.0 {
        return None;
    }
    Some([direction[0] / length, direction[1] / length])
}

/// The transform that turns `b` by `angle` and puts its centroid on the centroid of `a`.
fn initial_transform(a: &[[f32; 3]], b: &[[f32; 3]], angle: f32) -> PlanarTransform {
    let a_centroid = centroid(a);
    let b_centroid = centroid(b);
    let (sin, cos) = angle.sin_cos();
    PlanarTransform {
        scale: 1.0,
        angle_rad: angle,
        tx: a_centroid[0] - (cos * b_centroid[0] - sin * b_centroid[2]),
        tz: a_centroid[2] - (sin * b_centroid[0] + cos * b_centroid[2]),
        dy: a_centroid[1] - b_centroid[1],
    }
}

/// Runs `iterations` matching-and-fitting rounds of the closest point method and reports the
/// transform it settled on with the residual of its last round.
fn iterate(
    a_index: &RouteIndex,
    b: &[[f32; 3]],
    mut transform: PlanarTransform,
    iterations: usize,
) -> (PlanarTransform, f32) {
    let mut previous_rms = f32::INFINITY;
    for _ in 0..iterations {
        // Match every point of b, moved into the frame of a, with the closest point of the line.
        // The match is a point on a segment, not a vertex: a vertex match leaves a tangential error
        // of half the sampling step that biases both the rotation and the residual.
        let mut matched: Vec<(usize, [f32; 3], f32)> = Vec::with_capacity(b.len());
        let trim = if previous_rms.is_finite() {
            (previous_rms * 3.0).max(2.0)
        } else {
            f32::INFINITY
        };
        for (index, point) in b.iter().enumerate() {
            let moved = transform.apply(*point);
            let Some((arrival, _, distance)) = a_index.project(moved[0], moved[2], trim) else {
                continue;
            };
            matched.push((index, arrival, distance));
        }
        if matched.len() < 6 {
            break;
        }
        // Truncated fit: the furthest fifth of the pairs is what a bridge, a junction or a badly
        // placed stretch does to an alignment, and averaging it in drags the whole line.
        matched.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
        let keep = (matched.len() * 8 / 10).max(6);
        matched.truncate(keep);
        let rms = (matched
            .iter()
            .map(|(_, _, distance)| distance * distance)
            .sum::<f32>()
            / matched.len() as f32)
            .sqrt();
        if (previous_rms - rms).abs() < 1e-4 {
            previous_rms = rms;
            break;
        }
        previous_rms = rms;
        // Least-squares similarity fit of the moved points onto where they landed.
        let mut moved = Vec::with_capacity(matched.len());
        let mut targets = Vec::with_capacity(matched.len());
        for (index, arrival, _) in &matched {
            moved.push(transform.apply(b[*index]));
            targets.push(*arrival);
        }
        let Some(step) = similarity_fit(&moved, &targets) else {
            break;
        };
        transform = transform.then(&step);
    }
    (transform, previous_rms)
}

/// Whether the two lines run in opposite directions.
///
/// The closest-point fit cannot answer this on its own: it matches sets of points, and the same
/// road driven backwards is the same set, so both directions fit as well. What answers it is the
/// order in which one line lands on the other. Probes spread along B are moved into the frame of A
/// and their position along A is read; driven the same way those positions grow from B's start to
/// its end, and driven backwards they shrink. The verdict is a majority over the pairs of probes,
/// so a stretch of B that A does not have moves a few positions without flipping the answer.
///
/// It is only asked when the fit that produced those positions is the same road (see
/// [`align_routes`]): a transform that had to shrink the line to a third to make the points touch
/// is a coincidence, and the order read through it says nothing about the car.
fn travels_backwards(a_index: &RouteIndex, b: &[[f32; 3]], transform: &PlanarTransform) -> bool {
    const PROBES: usize = 16;
    /// Distance at which a probe of B still counts as lying on A: the two lines of the same road
    /// routinely sit tens of metres apart.
    const PROBE_COVERAGE_M: f32 = 60.0;
    let a_points = a_index.points();
    if a_points.len() < 4 || b.len() < 4 {
        return false;
    }
    // Length of A up to each of its points, so a projection becomes a position along the line.
    let mut along = Vec::with_capacity(a_points.len());
    let mut walked = 0.0_f32;
    for (index, point) in a_points.iter().enumerate() {
        if index > 0 {
            let before = a_points[index - 1];
            walked += ((point[0] - before[0]).squared() + (point[2] - before[2]).squared()).sqrt();
        }
        along.push(walked);
    }
    let mut positions: Vec<f32> = Vec::with_capacity(PROBES);
    for step in 0..PROBES {
        let fraction = (step as f32 + 0.5) / PROBES as f32;
        let point = b[((b.len() - 1) as f32 * fraction).round() as usize];
        let moved = transform.apply(point);
        let Some((_, target, _)) = a_index.project(moved[0], moved[2], PROBE_COVERAGE_M) else {
            continue;
        };
        positions.push(along.get(target).copied().unwrap_or(0.0));
    }
    if positions.len() < 4 {
        return false;
    }
    let mut forwards = 0;
    let mut backwards = 0;
    for first in 0..positions.len() {
        for second in first + 1..positions.len() {
            if positions[first] <= positions[second] {
                forwards += 1;
            } else {
                backwards += 1;
            }
        }
    }
    // A clear majority, not a tie: with a closed circuit, or a stage that comes back along itself,
    // the two counts stay close, and then the honest answer is that the direction is not told.
    backwards >= 3 * forwards.max(1)
}

fn centroid(points: &[[f32; 3]]) -> [f32; 3] {
    let mut sum = [0.0_f64; 3];
    for point in points {
        for axis in 0..3 {
            sum[axis] += f64::from(point[axis]);
        }
    }
    let count = points.len().max(1) as f64;
    [
        (sum[0] / count) as f32,
        (sum[1] / count) as f32,
        (sum[2] / count) as f32,
    ]
}

/// Least-squares similarity transform that takes `from` onto `to` in the XZ plane.
///
/// The closed form of the 2D Procrustes problem: the angle is the phase of the cross-correlation of
/// the centred coordinates, the scale the ratio of their lengths, and the translation puts the
/// centroids together.
fn similarity_fit(from: &[[f32; 3]], to: &[[f32; 3]]) -> Option<PlanarTransform> {
    if from.len() != to.len() || from.len() < 3 {
        return None;
    }
    let from_centroid = centroid(from);
    let to_centroid = centroid(to);
    let mut dot_sum = 0.0_f64;
    let mut cross_sum = 0.0_f64;
    let mut norm = 0.0_f64;
    for (a, b) in from.iter().zip(to.iter()) {
        let u = [f64::from(a[0] - from_centroid[0]), f64::from(a[2] - from_centroid[2])];
        let v = [f64::from(b[0] - to_centroid[0]), f64::from(b[2] - to_centroid[2])];
        dot_sum += u[0] * v[0] + u[1] * v[1];
        cross_sum += u[0] * v[1] - u[1] * v[0];
        norm += u[0] * u[0] + u[1] * u[1];
    }
    if norm < 1e-9 {
        return None;
    }
    let angle = cross_sum.atan2(dot_sum) as f32;
    let scale = (((dot_sum * dot_sum + cross_sum * cross_sum).sqrt() / norm) as f32).clamp(0.5, 2.0);
    let (sin, cos) = angle.sin_cos();
    let tx = to_centroid[0] - scale * (cos * from_centroid[0] - sin * from_centroid[2]);
    let tz = to_centroid[2] - scale * (sin * from_centroid[0] + cos * from_centroid[2]);
    Some(PlanarTransform {
        scale,
        angle_rad: angle,
        tx,
        tz,
        dy: 0.0,
    })
}

/// Pairs the point of `b` that lands closest to each point of `a`, after `transform`. Returns, for
/// each index of the resampled `a`, the index of the resampled `b` and the distance between them.
pub fn pair_for_stations(
    a: &[[f32; 3]],
    b: &[[f32; 3]],
    transform: &PlanarTransform,
) -> Vec<(usize, f32)> {
    let b_index = RouteIndex::new(b);
    let mut out = Vec::with_capacity(a.len());
    for point in a {
        let target = transform.apply(*point);
        match b_index.nearest_within(target[0], target[2], 60.0) {
            Some((distance, index)) => out.push((index, distance)),
            None => out.push((usize::MAX, f32::INFINITY)),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An open, asymmetric line: what a stage's AI line looks like, and nothing like a circle, which
    /// would line up with itself at any rotation.
    fn stage_route() -> Vec<[f32; 3]> {
        (0..=800)
            .map(|step| {
                let s = step as f32;
                [s, 0.0, 45.0 * (s / 70.0).sin() + 12.0 * (s / 23.0).cos()]
            })
            .collect()
    }

    /// A closed loop, sampled about every metre.
    fn loop_route() -> Vec<[f32; 3]> {
        let mut points = Vec::new();
        let radius = 120.0_f64;
        for step in 0..900 {
            let angle = step as f64 / 900.0 * std::f64::consts::TAU;
            points.push([
                (radius * angle.cos()) as f32,
                0.0,
                (radius * angle.sin()) as f32,
            ]);
        }
        points
    }

    #[test]
    fn recovers_a_known_planar_transform() {
        let source = stage_route();
        // Rotate 17° and shift, then add a height offset: the fit must undo all three.
        let applied = PlanarTransform {
            scale: 1.0,
            angle_rad: 17.0_f32.to_radians(),
            tx: 240.0,
            tz: -80.0,
            dy: 12.0,
        };
        let moved: Vec<[f32; 3]> = source.iter().map(|point| applied.apply(*point)).collect();
        // Align the copy onto the original: the transform found is the inverse of `applied`.
        let alignment = align_routes(&source, &moved);
        assert_eq!(
            alignment.method,
            AlignMethod::Icp,
            "rms {} m, scale {}, {}/{} paired",
            alignment.rms_m,
            alignment.transform.scale,
            alignment.matched,
            alignment.points
        );
        assert!(alignment.rms_m < 1.0, "rms {} m", alignment.rms_m);
        let recovered = alignment.transform;
        assert!(
            (recovered.angle_deg() + 17.0).abs() < 1.0,
            "angle {}",
            recovered.angle_deg()
        );
        assert!((recovered.scale - 1.0).abs() < 0.02, "scale {}", recovered.scale);
        assert!((recovered.dy + 12.0).abs() < 1.0, "dy {}", recovered.dy);
        // A point of the copy must land on the same point of the original.
        let probe = moved[100];
        let landed = recovered.apply(probe);
        let target = source[100];
        assert!(
            (landed[0] - target[0]).abs() < 1.5 && (landed[2] - target[2]).abs() < 1.5,
            "landed {landed:?} target {target:?}"
        );
    }

    #[test]
    fn two_different_lines_fall_back_to_fractions() {
        // A ring where the other track is a wavy straight: no rigid transform makes them coincide,
        // and the fit that tries must not be dressed up as one.
        let a = stage_route();
        let b = loop_route();
        let alignment = align_routes(&a, &b);
        assert_eq!(
            alignment.method,
            AlignMethod::Fractions,
            "rms {} m, scale {}",
            alignment.rms_m,
            alignment.transform.scale
        );
        assert_eq!(alignment.transform, PlanarTransform::identity());
    }

    #[test]
    fn a_shifted_copy_is_matched_and_a_reversed_one_is_detected() {
        let a = stage_route();
        let b: Vec<[f32; 3]> = a
            .iter()
            .map(|point| [point[0] + 30.0, point[1], point[2] - 15.0])
            .collect();
        let alignment = align_routes(&a, &b);
        assert_eq!(alignment.method, AlignMethod::Icp);
        assert!(!alignment.reversed);
        assert!(alignment.rms_m < 1.0, "rms {}", alignment.rms_m);
        assert!((alignment.transform.tx + 30.0).abs() < 1.5);
        // A stage driven the other way round: the same road, traversed backwards.
        let mut reversed_points = b.clone();
        reversed_points.reverse();
        let reversed = align_routes(&a, &reversed_points);
        assert_eq!(reversed.method, AlignMethod::Icp);
        assert!(reversed.reversed, "rms {}", reversed.rms_m);
        assert!(reversed.rms_m < 1.0, "rms {}", reversed.rms_m);
    }

    #[test]
    fn a_pair_the_fit_did_not_believe_is_given_no_direction() {
        // The same shape at a different scale: no believable transform makes a road a third
        // longer, so the fit is refused and the stations fall back to fractions. There is then no
        // trustworthy transform to read the direction through, and the honest answer is «not
        // reversed» whichever way round the second line is written. Reading the flag off the
        // refused fit said «reversed» about a line that goes the same way.
        let a = stage_route();
        let b: Vec<[f32; 3]> = a
            .iter()
            .map(|point| [point[0] * 1.4 + 55.0, point[1], point[2] * 1.4 - 20.0])
            .collect();
        let same = align_routes(&a, &b);
        assert_eq!(
            same.method,
            AlignMethod::Fractions,
            "rms {} m, scale {}",
            same.rms_m,
            same.transform.scale
        );
        assert!(!same.reversed, "rms {} m", same.rms_m);
        let mut reversed_points = b.clone();
        reversed_points.reverse();
        let reversed = align_routes(&a, &reversed_points);
        assert_eq!(reversed.method, AlignMethod::Fractions);
        assert!(!reversed.reversed, "rms {} m", reversed.rms_m);
    }

    #[test]
    fn two_unrelated_lines_are_given_no_direction() {
        // A ring and a wavy straight are not one road driven two ways round: the fit is refused,
        // and the report must not claim a direction it does not have. Reading the flag off the
        // refused fit is what told a stage that runs forwards that it ran backwards.
        let a = stage_route();
        let b = loop_route();
        let alignment = align_routes(&a, &b);
        assert!(!alignment.reversed);
        let mut reversed_points = b.clone();
        reversed_points.reverse();
        assert!(!align_routes(&a, &reversed_points).reversed);
    }

    #[test]
    fn a_closed_circuit_is_matched_to_itself_from_any_start() {
        // A loop is the case where the start of the line says nothing: the nearest-point fit still
        // has to bring the two copies together.
        let a = loop_route();
        let shifted: Vec<[f32; 3]> = a
            .iter()
            .map(|point| [point[0] + 70.0, point[1] + 4.0, point[2] + 35.0])
            .collect();
        let alignment = align_routes(&a, &shifted);
        assert_eq!(alignment.method, AlignMethod::Icp);
        assert!(alignment.rms_m < 1.0, "rms {}", alignment.rms_m);
        // A ring is the one shape where the transform is not unique: a turn around the centre and a
        // shift of the same size land on the same points, so only the residual is checked.
        let probe = shifted[100];
        let landed = alignment.transform.apply(probe);
        let radius = (landed[0] * landed[0] + landed[2] * landed[2]).sqrt();
        assert!((radius - 120.0).abs() < 2.0, "landed off the ring at {radius} m");
    }
}
