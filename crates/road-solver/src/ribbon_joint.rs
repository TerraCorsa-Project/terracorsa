// SPDX-License-Identifier: AGPL-3.0-or-later

//! Where a degraded ribbon meets the full-quality roadway it continues.
//!
//! A way that leaves the full-quality band keeps its real roadway up to the band edge (the
//! surface core paves it from the plan) and goes on as a cheap ribbon laid on the ground of the
//! rings. The two are built by different passes from two samplings of the same way, so left to
//! themselves they meet as a lip: the ribbon sits a few centimetres over its ground, the roadway
//! at its own profile, and the two ends need not even touch.
//!
//! This module decides which stretches of a way the ribbon draws ([`ribbon_pieces`]), so the
//! ribbon starts where the roadway stops and never lies over it, and welds the start of the
//! ribbon to the end of the roadway ([`JointWeld`]): the first metres of ribbon run back under
//! the end of the paving, take its height and cross-slope at the end line and blend down to
//! their own ground over [`JOINT_BLEND_M`]. A tyre crossing the joint changes surface, not level.

use crate::types::Point2;

/// Metres the ribbon runs back under the paving it continues: the plan the core paves and the
/// polyline of the ribbon are cut from two samplings of the same way, and this overlap is what
/// keeps a crack from opening between them.
pub const JOINT_OVERLAP_M: f64 = 0.6;

/// Metres past the end of the paving over which the ribbon keeps exactly the paving's level.
pub const JOINT_FLAT_M: f64 = 0.3;

/// Metres over which a welded ribbon blends from the paving's level to its own ground.
pub const JOINT_BLEND_M: f64 = 8.0;

/// Depth (m) under the paving at which the overlap runs, so the two surfaces never fight.
pub const JOINT_SINK_M: f64 = 0.02;

/// Largest difference (m) between the end of the paving and the ground the ribbon lies on that is
/// taken up over the shortest blend. More is still welded — the ribbon must reach the paving it
/// continues, or a wheel finds a crack — but over a longer one, so the level never steps.
pub const JOINT_MAX_LIFT_M: f64 = 0.6;

/// Steepest grade (m/m) the blend from the paving's level to the ground of the ribbon is drawn
/// with, and the longest blend (m) that is drawn before the joint is taken for another level.
const JOINT_BLEND_MAX_GRADE: f64 = 0.15;
const JOINT_MAX_BLEND_M: f64 = 40.0;

/// Difference (m) past which the end of the paving found is not the roadway this way continues
/// (a bridge deck over it, another level of a fork) and the ribbon keeps its own ground.
pub const JOINT_OTHER_LEVEL_M: f64 = 2.4;

/// How far either side of its planned place the end of the paving is looked for (m).
pub const JOINT_SEARCH_M: f64 = 2.5;

/// Shortest stretch (m) of paving along the search line that is read as a roadway ending at the
/// planned joint. A shorter one is the sliver another level of a crossing or a parallel roadway
/// leaves where it passes, and welding to it would drag the ribbon to a level that is not its own.
pub const JOINT_MIN_RUN_M: f64 = 1.0;

/// How far the ribbon reaches out at the joint to cover the end of the paving (m), at most.
///
/// The plan the core paves and the polyline of the ribbon are two samplings of the same way: at a
/// bend one of them runs a little to the side of the other, and one is often a little wider (the
/// shoulders of the plan against the carriageway of the edge). A ribbon that stops at its own
/// width there leaves a crack along the paving's edge, which a wheel crossing the joint feels.
pub const JOINT_WIDEN_MAX_M: f64 = 3.0;

/// Metres over which the ribbon gives up the width of the joint and comes back to its own.
pub const JOINT_WIDEN_M: f64 = 8.0;

/// Steepest grade (m/m) the paving's level is carried on with past its end.
const JOINT_MAX_GRADE: f64 = 0.2;

/// Steepest cross-slope (m/m) read off the end of the paving: the crown and the most banked
/// curve. A steeper reading is a verge or a step caught by the sample, not the carriageway.
const JOINT_MAX_CROSS_SLOPE: f64 = 0.1;

/// Shortest stretch (m) of way worth a ribbon piece.
const MIN_PIECE_M: f64 = 0.5;

/// A stretch of a way, in metres from its first point: `(from, to)`.
pub type Span = (f64, f64);

/// The intersection of two spans, `None` when they do not overlap.
pub fn intersect_spans(a: Span, b: Span) -> Option<Span> {
    let lo = a.0.max(b.0);
    let hi = a.1.min(b.1);
    (hi > lo + 1e-6).then_some((lo, hi))
}

/// A stretch of a way the ribbon draws.
#[derive(Debug, Clone, PartialEq)]
pub struct RibbonPiece {
    /// The polyline, oriented so the joint with the paving (if any) is at its first point.
    pub points: Vec<Point2>,
    /// Metres along `points` of the planned end of the paving: the piece continues a roadway
    /// there, and the stretch before it is the overlap that runs under the paving.
    pub joint_at_m: Option<f64>,
}

/// Length of a polyline in plan (m).
pub fn polyline_length(points: &[Point2]) -> f64 {
    points.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// The stretches of the way `points` that the ribbon draws: whatever is not `paved` (the span
/// the full-quality roadway covers) and lies within `cap` (the span still drawn at all).
///
/// A piece that touches the paving starts [`JOINT_OVERLAP_M`] under it and is oriented with that
/// end first. Pieces come in the order of the way.
pub fn ribbon_pieces(points: &[Point2], paved: Option<Span>, cap: Span) -> Vec<RibbonPiece> {
    let total = polyline_length(points);
    if points.len() < 2 || total <= 1e-6 {
        return Vec::new();
    }
    let slice = |from: f64, to: f64| crate::reach::slice_polyline(points, from, Some(to), false);
    let mut out = Vec::new();
    let Some((p0, p1)) = paved else {
        let (lo, hi) = (cap.0.max(0.0), cap.1.min(total));
        if hi - lo > MIN_PIECE_M {
            out.push(RibbonPiece {
                points: slice(lo, hi),
                joint_at_m: None,
            });
        }
        return out;
    };
    // Before the paving, walking towards it: reversed so the joint comes first.
    let (lo, hi) = (cap.0.max(0.0), p0.min(cap.1));
    if hi - lo > MIN_PIECE_M {
        let joint = p0 <= cap.1;
        let end = if joint { (p0 + JOINT_OVERLAP_M).min(total) } else { hi };
        let mut piece = slice(lo, end);
        piece.reverse();
        if piece.len() >= 2 {
            out.push(RibbonPiece {
                points: piece,
                joint_at_m: joint.then_some(end - p0),
            });
        }
    }
    // After the paving, walking away from it.
    let (lo, hi) = (p1.max(cap.0), total.min(cap.1));
    if hi - lo > MIN_PIECE_M {
        let joint = p1 >= cap.0;
        let start = if joint { (p1 - JOINT_OVERLAP_M).max(0.0) } else { lo };
        let piece = slice(start, hi);
        if piece.len() >= 2 {
            out.push(RibbonPiece {
                points: piece,
                joint_at_m: joint.then_some(p1 - start),
            });
        }
    }
    out
}

/// The point `metres` along `points` (clamped to its ends).
pub fn point_along(points: &[Point2], metres: f64) -> Point2 {
    let mut acc = 0.0;
    for w in points.windows(2) {
        let seg = w[0].dist(w[1]);
        if seg > 1e-9 && acc + seg >= metres {
            return w[0].lerp(w[1], ((metres - acc) / seg).clamp(0.0, 1.0));
        }
        acc += seg;
    }
    points.last().copied().unwrap_or(Point2::new(0.0, 0.0))
}

/// `points` with a vertex added at each of `marks` metres along it (a mark already on a vertex
/// or outside the polyline adds nothing).
pub fn with_marks(points: &[Point2], marks: &[f64]) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(points.len() + marks.len());
    let mut acc = 0.0;
    if let Some(first) = points.first() {
        out.push(*first);
    }
    for w in points.windows(2) {
        let seg = w[0].dist(w[1]);
        if seg > 1e-9 {
            let mut inner: Vec<f64> = marks
                .iter()
                .copied()
                .filter(|m| *m > acc + 1e-3 && *m < acc + seg - 1e-3)
                .collect();
            inner.sort_by(f64::total_cmp);
            for m in inner {
                out.push(w[0].lerp(w[1], (m - acc) / seg));
            }
        }
        acc += seg;
        out.push(w[1]);
    }
    out
}

/// The weld of a ribbon to the end of the paving it continues.
///
/// Built from the paving actually drawn (`road`, the height of the full-quality surface under a
/// point), not from the plan: the end line, its height at both edges and at the centre (the
/// crown) and the grade it arrives with. [`JointWeld::level`] is that end carried on as a plane
/// per half of the carriageway; [`JointWeld::apply`] puts a ribbon vertex on it near the joint
/// and blends it back to its own ground further on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointWeld {
    origin: Point2,
    dir: Point2,
    normal: Point2,
    half_m: f64,
    /// Metres along `dir` from `origin` where the paving ends.
    end_s: f64,
    centre: f64,
    /// Cross-slope (m/m) of the half on the `+normal` side, and of the other half.
    slope_pos: f64,
    slope_neg: f64,
    grade: f64,
    /// Metres the paving drawn at its end line reaches past the ribbon's own half-width on the
    /// `+normal` side, and on the other one: the ribbon covers it at the joint.
    widen_pos: f64,
    widen_neg: f64,
    /// Metres over which the ribbon goes from the level of the paving's end back to its own
    /// ground: the more the two are apart, the longer, so the joint never steps.
    blend_m: f64,
    /// The line the ribbon follows from the end of the paving, when the joint is eased along it
    /// (open worlds) and not straight ahead: points every [`RUN_STEP_M`], `run_len` of them.
    run: [Point2; RUN_POINTS],
    run_len: u8,
}

/// Points kept of the line a joint is eased along, and their spacing (m).
const RUN_POINTS: usize = 20;
const RUN_STEP_M: f64 = 3.0;

impl JointWeld {
    /// The same weld eased along `line`, which starts at the end of the paving and follows the
    /// way the ribbon takes, over `blend_m` metres. The grade the paving arrives with is carried
    /// on and fades out over that length, so the profile has no kink at the joint.
    pub fn with_run(mut self, line: &[Point2], blend_m: f64) -> Self {
        let total = polyline_length(line).min(RUN_STEP_M * (RUN_POINTS - 1) as f64);
        if line.len() < 2 || total < RUN_STEP_M {
            return self;
        }
        let pieces = (total / RUN_STEP_M).ceil() as usize;
        let pieces = pieces.min(RUN_POINTS - 1);
        for i in 0..=pieces {
            self.run[i] = point_along(line, total * i as f64 / pieces as f64);
        }
        self.run_len = (pieces + 1) as u8;
        self.blend_m = blend_m.min(total);
        self
    }

    /// Half of the carriageway (m) of the ribbon welded.
    pub fn half_m(&self) -> f64 {
        self.half_m
    }

    /// `(along, across)` of `(x, z)` on the line of the joint, `None` for a joint without one.
    pub fn run_local(&self, x: f64, z: f64) -> Option<(f64, f64)> {
        let run = &self.run[..usize::from(self.run_len)];
        if run.len() < 2 {
            return None;
        }
        let p = Point2::new(x, z);
        let mut best: Option<(f64, f64, f64)> = None;
        let mut walked = 0.0;
        for (i, w) in run.windows(2).enumerate() {
            let seg = w[1] - w[0];
            let len = seg.dot(seg).sqrt();
            if len < 1e-6 {
                continue;
            }
            let unit = seg.scale(1.0 / len);
            let mut t = (p - w[0]).dot(unit);
            // Behind the first point the line goes straight on: that is under the paving.
            if i > 0 {
                t = t.max(0.0);
            }
            t = t.min(len);
            let off = p - (w[0] + unit.scale(t));
            let dist = off.dot(off).sqrt();
            if best.is_none_or(|b| dist < b.0) {
                best = Some((dist, walked + t, off.dot(unit.perp()).signum() * dist));
            }
            walked += len;
        }
        best.map(|(_, along, across)| (along, across))
    }

    /// The height a ribbon vertex at `(along, across)` takes when its own ground is at `y`.
    pub fn blended(&self, along: f64, across: f64, y: f64) -> f64 {
        let level = self.level(along, across);
        if along < 0.0 {
            return level - JOINT_SINK_M * (-along / 0.5).clamp(0.0, 1.0);
        }
        let w = self.weight(along);
        w * level + (1.0 - w) * y
    }


    /// Looks for the end of the paving around `origin` (the planned joint), walking the centre
    /// line of the ribbon (`dir` points from the paving into the ribbon). `None` when no paving
    /// ends within [`JOINT_SEARCH_M`] of the planned joint.
    ///
    /// `ground` is the height the ribbon takes at a point it is not welded (its own ground, once
    /// lifted): of the ends of the paving the search line crosses, the one welded to is the one at
    /// that level. Another level of a fork or a parallel roadway crosses it too, and taking it
    /// would lift or sink the ribbon by the difference of the two levels. When none of them is at
    /// the ribbon's level, the one closest to the planned joint is taken (it is this way's own)
    /// as long as it is not another level altogether ([`JOINT_OTHER_LEVEL_M`]).
    pub fn find(
        origin: Point2,
        dir: Point2,
        half_m: f64,
        road: &dyn Fn(f64, f64) -> Option<f64>,
        ground: &dyn Fn(f64, f64) -> Option<f64>,
    ) -> Option<Self> {
        let dir = dir.normalized();
        let normal = dir.perp();
        let at = |s: f64, a: f64| origin + dir.scale(s) + normal.scale(a);
        let height = |s: f64, a: f64| {
            let p = at(s, a);
            road(p.x, p.z)
        };
        // From the ribbon side back towards the paving, the end of the paving is where a run of it
        // starts. A run shorter than a roadway is the paving of another level crossing the line
        // where it passes, not an end at all.
        let step = 0.05;
        let mut ends: Vec<f64> = Vec::new();
        let mut run_start: Option<f64> = None;
        let mut s = JOINT_SEARCH_M;
        while s >= -JOINT_SEARCH_M {
            match (height(s, 0.0).is_some(), run_start) {
                (true, None) => run_start = Some(s),
                (false, Some(start)) => {
                    // Paving all along the far end of the search is not an end (the ribbon runs
                    // along or over another roadway there), and a sliver is not a roadway.
                    if start - s >= JOINT_MIN_RUN_M && start < JOINT_SEARCH_M - 1e-9 {
                        ends.push(start);
                    }
                    run_start = None;
                }
                _ => {}
            }
            s -= step;
        }
        if let Some(start) = run_start {
            if start + JOINT_SEARCH_M >= JOINT_MIN_RUN_M && start < JOINT_SEARCH_M - 1e-9 {
                ends.push(start);
            }
        }
        let half = half_m.max(0.5);
        let mut best: Option<(f64, Self)> = None;
        for start in ends {
            // The run is paved at `start` and open just past it: bisect the end line.
            let (mut lo, mut hi) = (start, start + step);
            for _ in 0..10 {
                let mid = 0.5 * (lo + hi);
                if height(mid, 0.0).is_some() {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let end_s = lo;
            let back = end_s - 0.03;
            let Some(centre) = height(back, 0.0) else {
                continue;
            };
            let end = origin + dir.scale(end_s);
            // How far the end of the paving is from the ground the ribbon lies on: the smallest
            // one is the end of the roadway this way continues. One that is at that level wins
            // over any other; failing that, the one closest to the planned joint is this way's
            // own and the difference is the ground and the plan disagreeing.
            let lift = ground(end.x, end.z).map_or(0.0, |y| (centre - y).abs());
            if lift > JOINT_OTHER_LEVEL_M {
                continue;
            }
            let key = if lift <= JOINT_MAX_LIFT_M {
                lift
            } else {
                10.0 + end_s.abs()
            };
            let slope_on = |sign: f64| -> f64 {
                for frac in [0.95, 0.8, 0.6, 0.4, 0.2] {
                    let a = sign * (half * frac - 0.05).max(0.1);
                    if let Some(y) = height(back, a) {
                        return ((y - centre) / a.abs())
                            .clamp(-JOINT_MAX_CROSS_SLOPE, JOINT_MAX_CROSS_SLOPE);
                    }
                }
                0.0
            };
            let slope_pos = slope_on(1.0);
            let slope_neg = slope_on(-1.0);
            let grade = height(end_s - 1.5, 0.0).map_or(0.0, |y| {
                ((centre - y) / (1.5 - 0.03)).clamp(-JOINT_MAX_GRADE, JOINT_MAX_GRADE)
            });
            // How far the paving reaches either side of the centre line at its end line: the
            // ribbon covers it there and gives the extra width back over `JOINT_WIDEN_M`.
            let reach = |sign: f64| -> f64 {
                let mut a = 0.0;
                while a <= half + JOINT_WIDEN_MAX_M {
                    if height(back, sign * a).is_none() {
                        break;
                    }
                    a += 0.1;
                }
                a
            };
            let widen_pos = (reach(1.0) - half).clamp(0.0, JOINT_WIDEN_MAX_M);
            let widen_neg = (reach(-1.0) - half).clamp(0.0, JOINT_WIDEN_MAX_M);
            let blend_m = (lift / JOINT_BLEND_MAX_GRADE)
                .clamp(JOINT_BLEND_M, JOINT_MAX_BLEND_M);
            let weld = Self {
                origin,
                dir,
                normal,
                half_m: half,
                end_s,
                centre,
                slope_pos,
                slope_neg,
                grade,
                widen_pos,
                widen_neg,
                blend_m,
                run: [origin; RUN_POINTS],
                run_len: 0,
            };
            if best.as_ref().is_none_or(|(was, _)| key < *was) {
                best = Some((key, weld));
            }
        }
        best.map(|(_, weld)| weld)
    }

    /// Metres the paving reaches past the ribbon's own half-width at the end line, on the
    /// `+normal` side and on the other one.
    pub fn widen(&self) -> (f64, f64) {
        (self.widen_pos, self.widen_neg)
    }

    /// `(along, across)` of `(x, z)`: metres from the end of the paving into the ribbon, and
    /// metres to the `+normal` side of the centre line.
    pub fn local(&self, x: f64, z: f64) -> (f64, f64) {
        if let Some(on_run) = self.run_local(x, z) {
            return on_run;
        }
        let v = Point2::new(x, z) - self.origin;
        (v.dot(self.dir) - self.end_s, v.dot(self.normal))
    }

    /// Where the paving ends, in plan.
    pub fn end_point(&self) -> Point2 {
        self.origin + self.dir.scale(self.end_s)
    }

    /// Metres along the ribbon's own `dir` from `origin` to the end of the paving.
    pub fn end_offset_m(&self) -> f64 {
        self.end_s
    }

    /// The level of the paving's end carried on at `(along, across)`.
    ///
    /// The grade is followed under the paving and over the flat only: carried on for the whole
    /// blend it would lift the ribbon a metre over a hillside that turns, and past the flat the
    /// ground takes over anyway.
    pub fn level(&self, along: f64, across: f64) -> f64 {
        let slope = if across >= 0.0 { self.slope_pos } else { self.slope_neg };
        let rise = if self.run_len < 2 {
            along.min(JOINT_FLAT_M)
        } else {
            // The grade fades out linearly over the run: a smooth vertical curve into level.
            let a = along.min(self.blend_m);
            if a < 0.0 {
                a
            } else {
                a - a * a / (2.0 * self.blend_m)
            }
        };
        self.centre + slope * across.abs() + self.grade * rise
    }

    /// The weight of the paving's level at `along`: 1 up to the end of the flat, 0 past the blend.
    fn weight(&self, along: f64) -> f64 {
        if along <= JOINT_FLAT_M {
            return 1.0;
        }
        let t = ((along - JOINT_FLAT_M) / self.blend_m).clamp(0.0, 1.0);
        1.0 - t * t * (3.0 - 2.0 * t)
    }

    /// Metres over which this weld goes from the level of the paving's end to its own ground.
    pub fn blend_m(&self) -> f64 {
        self.blend_m
    }

    /// Whether a ribbon vertex at `(x, z)` is one the weld moves.
    pub fn reaches(&self, x: f64, z: f64) -> bool {
        let (along, across) = self.local(x, z);
        // The ribbon is widened to the paving at the joint ([`Self::widen`]): its edges belong to
        // the weld too, or they stay on the ground while the middle is at the paving's level.
        across.abs() <= self.half_m + self.widen_pos.max(self.widen_neg) + 0.75
            && along >= -(JOINT_OVERLAP_M + 2.0 * JOINT_SEARCH_M)
            && along < JOINT_FLAT_M + self.blend_m
    }

    /// The height of a ribbon vertex at `(x, z)` that lay at `y` on its ground: on the paving's
    /// level (a little under it where the paving still covers it) up to the end of the flat, and
    /// blended back to `y` over the blend of the joint.
    pub fn apply(&self, x: f64, z: f64, y: f64) -> f64 {
        if !self.reaches(x, z) {
            return y;
        }
        let (along, across) = self.local(x, z);
        self.blended(along, across, y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(len: f64) -> Vec<Point2> {
        (0..=10).map(|i| Point2::new(len * i as f64 / 10.0, 0.0)).collect()
    }

    #[test]
    fn the_ribbon_starts_under_the_end_of_the_paving_and_never_lies_over_it() {
        let points = line(200.0);
        // Paved from the first point for 60 m: one piece after it, starting under the paving.
        let pieces = ribbon_pieces(&points, Some((0.0, 60.0)), (0.0, 200.0));
        assert_eq!(pieces.len(), 1);
        let piece = &pieces[0];
        assert!((piece.points[0].x - (60.0 - JOINT_OVERLAP_M)).abs() < 1e-9);
        assert!(piece.joint_at_m.is_some_and(|at| (at - JOINT_OVERLAP_M).abs() < 1e-9));
        assert!((piece.points.last().unwrap().x - 200.0).abs() < 1e-9);

        // Paved at the far end: the piece is walked from the paving outwards.
        let pieces = ribbon_pieces(&points, Some((150.0, 200.0)), (0.0, 180.0));
        assert_eq!(pieces.len(), 1);
        assert!((pieces[0].points[0].x - (150.0 + JOINT_OVERLAP_M)).abs() < 1e-9);
        assert!(pieces[0].points.last().unwrap().x.abs() < 1e-9);

        // A cap that stops before the paving leaves no joint and no overlap.
        let pieces = ribbon_pieces(&points, Some((150.0, 200.0)), (0.0, 100.0));
        assert_eq!(pieces.len(), 1);
        assert_eq!(pieces[0].joint_at_m, None);

        // Wholly paved: nothing; not paved: the capped way.
        assert!(ribbon_pieces(&points, Some((0.0, 200.0)), (0.0, 200.0)).is_empty());
        let pieces = ribbon_pieces(&points, None, (20.0, 120.0));
        assert_eq!(pieces.len(), 1);
        assert!((polyline_length(&pieces[0].points) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn the_weld_takes_the_level_and_crown_of_the_paving_end_and_blends_to_the_ground() {
        // A paving ending at x = 50.3, on a 2 % grade, crowned 6 cm over its 3 m half-width.
        let road = |x: f64, z: f64| -> Option<f64> {
            (x <= 50.3 && z.abs() <= 3.0).then(|| 10.0 + 0.02 * x - 0.02 * z.abs())
        };
        // The ribbon lies on the ground at the level of the end of the paving.
        let ground = |x: f64, _z: f64| -> Option<f64> { Some(10.0 + 0.02 * x.min(50.3)) };
        let weld = JointWeld::find(
            Point2::new(50.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &road,
            &ground,
        )
        .expect("the paving is found");
        assert!((weld.end_point().x - 50.3).abs() < 0.01, "{:?}", weld.end_point());
        let end_y = |z: f64| 10.0 + 0.02 * 50.3 - 0.02 * z.abs();
        for z in [-3.0, -1.5, 0.0, 1.5, 3.0] {
            let y = weld.apply(50.3, z, 9.0);
            assert!((y - end_y(z)).abs() < 0.005, "at the end line {z}: {y} vs {}", end_y(z));
        }
        // Under the paving the ribbon runs just below it.
        let under = weld.apply(49.9, 0.0, 9.0);
        assert!(under < end_y(0.0) && under > end_y(0.0) - 0.03, "{under}");
        // Far past the blend it is back on its ground.
        assert!(weld.apply(50.3 + JOINT_FLAT_M + JOINT_BLEND_M + 0.5, 0.0, 9.0) - 9.0 < 0.15);
        // Half way it is in between, and it never jumps: 10 cm steps change it by little.
        let mut last = weld.apply(50.3, 0.0, 9.0);
        let mut along = 0.1;
        while along < JOINT_FLAT_M + JOINT_BLEND_M + 1.0 {
            let y = weld.apply(50.3 + along, 0.0, 9.0);
            assert!((y - last).abs() < 0.05, "step of {} at {along}", y - last);
            last = y;
            along += 0.1;
        }
        // Paving all along the search (the ribbon runs beside or over another roadway): no end,
        // no weld.
        let everywhere = |_: f64, _: f64| Some(10.0);
        assert!(JointWeld::find(
            Point2::new(50.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &everywhere,
            &ground
        )
        .is_none());
        // No paving near the planned joint: no weld.
        assert!(JointWeld::find(
            Point2::new(80.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &road,
            &ground
        )
        .is_none());
    }

    #[test]
    fn the_weld_takes_the_end_of_the_roadway_at_the_level_of_the_ground_not_another_one() {
        // A fork: the roadway the ribbon continues ends at x = 50, and another level of the fork
        // runs on from x = 51 onwards, a metre lower, crossing the search line where it passes.
        let road = |x: f64, z: f64| -> Option<f64> {
            if !(-3.0..=3.0).contains(&z) {
                return None;
            }
            if x <= 50.0 {
                return Some(10.0 + 0.02 * x);
            }
            (x >= 51.0).then_some(9.0 + 0.02 * x)
        };
        // The ribbon lies on the ground of the upper level.
        let ground = |x: f64, _z: f64| Some(10.0 + 0.02 * x.min(50.0));
        let weld = JointWeld::find(
            Point2::new(50.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &road,
            &ground,
        )
        .expect("the end of its own roadway is taken");
        assert!(
            (weld.end_point().x - 50.0).abs() < 0.05,
            "welded to ({}) instead of the end of the roadway",
            weld.end_point().x
        );
        assert!((weld.level(0.0, 0.0) - 11.0).abs() < 0.05, "{}", weld.level(0.0, 0.0));

        // With the ground a metre lower, the same paving is not the one it continues: no weld at
        // all, and the ribbon keeps its own ground rather than being dropped to the other level.
        let other = |_x: f64, _z: f64| Some(9.0);
        assert!(JointWeld::find(
            Point2::new(63.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &road,
            &other
        )
        .is_none());
    }

    #[test]
    fn a_joint_far_off_the_ground_is_welded_over_a_blend_long_enough_not_to_step() {
        // The roadway the ribbon continues ends 1.8 m over the ground the ribbon lies on: it is
        // still the roadway (nothing else is near), so it is welded — a crack is worse than a
        // ramp — but the level comes down over a blend long enough that no wheel steps.
        let road = |x: f64, z: f64| (x <= 50.0 && z.abs() <= 3.0).then_some(11.8);
        let ground = |_: f64, _: f64| Some(10.0);
        let weld = JointWeld::find(Point2::new(50.0, 0.0), Point2::new(1.0, 0.0), 3.0, &road, &ground)
            .expect("welded all the same");
        assert!(weld.blend_m() >= 11.0, "the blend is {} m", weld.blend_m());
        assert!((weld.apply(50.0, 0.0, 10.0) - 11.8).abs() < 0.03);
        let past = 50.0 + JOINT_FLAT_M + weld.blend_m() + 0.5;
        assert!((weld.apply(past, 0.0, 10.0) - 10.0).abs() < 1e-6);
        // A deck five metres over the ribbon is another level altogether: nothing is welded.
        let deck = |x: f64, z: f64| (x <= 50.0 && z.abs() <= 3.0).then_some(15.0);
        assert!(JointWeld::find(
            Point2::new(50.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &deck,
            &ground
        )
        .is_none());
    }

    #[test]
    fn the_weld_measures_how_far_the_paving_reaches_past_the_ribbon_so_it_can_cover_it() {
        // A paving 5 m wide at the end line, 2 m wider than the ribbon on the `+normal` side and
        // as much narrower on the other.
        let road = |x: f64, z: f64| -> Option<f64> {
            (x <= 50.0 && (-2.0..=8.0).contains(&z)).then_some(10.0)
        };
        let ground = |_: f64, _: f64| Some(10.0);
        let weld = JointWeld::find(
            Point2::new(50.0, 0.0),
            Point2::new(1.0, 0.0),
            3.0,
            &road,
            &ground,
        )
        .expect("the paving is found");
        let (widen_pos, widen_neg) = weld.widen();
        assert!((widen_pos - 3.0).abs() < 0.2, "{widen_pos}");
        assert_eq!(widen_neg, 0.0);
    }

    #[test]
    fn marks_add_vertices_where_asked() {
        let pts = vec![Point2::new(0.0, 0.0), Point2::new(10.0, 0.0)];
        let marked = with_marks(&pts, &[0.6, 0.9, 20.0]);
        let xs: Vec<f64> = marked.iter().map(|p| p.x).collect();
        assert_eq!(xs.len(), 4);
        assert!((xs[1] - 0.6).abs() < 1e-9 && (xs[2] - 0.9).abs() < 1e-9);
    }
}
