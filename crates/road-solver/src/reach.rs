// SPDX-License-Identifier: AGPL-3.0-or-later

//! How far each mode builds: full quality on the requested area, a cheap but drivable band
//! around it, and a hard cap beyond which nothing is drivable.
//!
//! The requested area is the route of a rally stage or a street circuit, or the polygon of an
//! open world. Everything is measured by the distance from that area:
//!
//! * [`Band::Full`]: the roads are built as real roadway, sewn into the ground and paved by the
//!   surface core, with their furniture, markings and ditches. For a stage this is the route and
//!   its junction surroundings ([`RALLY_FULL_M`]); for an open world the polygon plus a margin
//!   ([`OPEN_WORLD_MARGIN_M`]), so the edge of the polygon is not a seam in the quality.
//! * [`Band::Degraded`]: the way is still drivable but cheap: a ribbon laid on the coarse ground
//!   of the landscape rings, with no ditch, no furniture, no markings and no core ground under
//!   it. Up to [`RALLY_CAP_M`] / [`OPEN_WORLD_CAP_M`] from the area.
//! * [`Band::Outside`]: nothing drivable. The ribbons are drawn as decor without collision and
//!   every way that crosses the cap is closed with the road-closure fence a bit before it
//!   ([`CAP_FENCE_MARGIN_M`]).
//!
//! The two ends of the degraded band are what make the three surfaces meet without holes or
//! cliffs: a way loses its full-quality surface exactly where the band changes (so the ribbon
//! starts where the asphalt ends) and the fence stands inside the last metres of ribbon (so the
//! ribbon is a surface again under the fence, and not a cut into the hillside).

use std::collections::HashMap;

use crate::types::{closest_point_on_segment, Point2};

/// FULL band of a rally stage or a street circuit: distance (m) from the route whose roads are
/// built at full quality. It is the width of the drivable network the corridor has always had
/// (the fine ground of the classic tiles is 160 m), and it keeps every full-quality way well
/// inside the cells the surface core owns (360 m), so no asphalt is ever paved in a cell whose
/// ground the core does not build.
pub const RALLY_FULL_M: f64 = 150.0;

/// Cap of a rally stage or a street circuit: the last metre from the route where a degraded way
/// is still drivable. Three quarters of a kilometre of cheap road past the corridor would be a
/// second track; 400 m is what a player can see the fence from and still call it the stage's
/// world. It is also about the reach of the classic ground tiles (360 m) plus one cell, so the
/// degraded band costs no new terrain.
pub const RALLY_CAP_M: f64 = 400.0;

/// Margin of an open world: the roads keep their full quality this far outside the requested
/// polygon (m), so the polygon edge is not a line in the quality the player can see.
pub const OPEN_WORLD_MARGIN_M: f64 = 150.0;

/// Cap of an open world: past this distance (m) from the polygon nothing is drivable. The
/// degraded band outside the polygon is a margin and a cap, not a second world: 400 m is far
/// enough to drive out of the polygon without hitting a wall and close enough that the box
/// around a small polygon is not one ribbon after another.
pub const OPEN_WORLD_CAP_M: f64 = 400.0;

/// The cap fence stands this far (m) inside the cap, so its posts and its collision are never
/// straddling the line, and the ribbon under it is drivable on both sides of the board.
pub const CAP_FENCE_MARGIN_M: f64 = 6.0;

/// Cell of the spatial grid the distance field answers from (m).
const REACH_CELL_M: f64 = 64.0;

/// Which band a point of the map falls in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    /// Built at full quality: real roadway, sewn ground, surface core asphalt and ground.
    Full,
    /// Drivable but cheap: a ribbon on the coarse ground of the rings.
    Degraded,
    /// Not drivable: decor ribbons without collision, and the cap fence where a way crosses.
    Outside,
}

/// What the distances are measured from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReachKind {
    /// No requested area: every point is [`Band::Full`] (the build has no bands).
    Everything,
    /// The route of a stage: the distance to its polyline.
    Route,
    /// The polygon of an open world: zero inside, the distance to its border outside.
    Polygon,
}

/// The requested area of a build, and the bands it draws around itself.
#[derive(Debug, Clone, PartialEq)]
pub struct Reach {
    kind: ReachKind,
    full_m: f64,
    cap_m: f64,
    /// The segments of the route, or the sides of the polygon.
    segments: Vec<(Point2, Point2)>,
    /// Segment indices per [`REACH_CELL_M`] cell, so a query only looks at what is near.
    grid: HashMap<(i32, i32), Vec<u32>>,
    /// Polygon sides only: the box of the polygon, for the inside test.
    bounds: [f64; 4],
}

/// How much of a way lies inside the FULL band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FullClip {
    /// The whole way is inside.
    Whole,
    /// The way enters the band at its first point and leaves it after this many metres.
    FromStart(f64),
    /// The way enters the band at its last point and leaves it after this many metres counted
    /// from that end.
    FromEnd(f64),
    /// The way has no point inside the band.
    None,
}

/// Where a way leaves the band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// The crossing was found walking from the first point of the way.
    pub from_start: bool,
    /// Metres along the way, from the end the walk started at.
    pub along_m: f64,
    /// The point of the crossing.
    pub point: Point2,
    /// Direction of travel when leaving the area, normalised: where a fence there looks.
    pub outward: Point2,
}

impl Reach {
    /// No requested area: every point is full quality, there is no degraded band and no cap.
    pub fn everything() -> Self {
        Self {
            kind: ReachKind::Everything,
            full_m: 0.0,
            cap_m: 0.0,
            segments: Vec::new(),
            grid: HashMap::new(),
            bounds: [0.0; 4],
        }
    }

    /// The bands of a stage, measured from its route.
    pub fn route(points: &[Point2]) -> Self {
        if points.len() < 2 {
            return Self::everything();
        }
        Self::with_segments(ReachKind::Route, points.windows(2).map(|w| (w[0], w[1])).collect(), RALLY_FULL_M, RALLY_CAP_M)
    }

    /// The bands of an open world, measured from its polygon: inside is distance zero.
    pub fn polygon(points: &[Point2]) -> Self {
        if points.len() < 3 {
            return Self::everything();
        }
        let mut segments: Vec<(Point2, Point2)> = points.windows(2).map(|w| (w[0], w[1])).collect();
        segments.push((*points.last().unwrap_or(&points[0]), points[0]));
        let bounds = points.iter().fold(
            [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY],
            |mut acc, p| {
                acc[0] = acc[0].min(p.x);
                acc[1] = acc[1].min(p.z);
                acc[2] = acc[2].max(p.x);
                acc[3] = acc[3].max(p.z);
                acc
            },
        );
        let mut reach = Self::with_segments(
            ReachKind::Polygon,
            segments,
            OPEN_WORLD_MARGIN_M,
            OPEN_WORLD_CAP_M,
        );
        reach.bounds = bounds;
        reach
    }

    fn with_segments(kind: ReachKind, segments: Vec<(Point2, Point2)>, full_m: f64, cap_m: f64) -> Self {
        let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (idx, (a, b)) in segments.iter().enumerate() {
            let idx = idx as u32;
            let (x0, x1) = (a.x.min(b.x), a.x.max(b.x));
            let (z0, z1) = (a.z.min(b.z), a.z.max(b.z));
            for cx in cell_of(x0)..=cell_of(x1) {
                for cz in cell_of(z0)..=cell_of(z1) {
                    grid.entry((cx, cz)).or_default().push(idx);
                }
            }
        }
        Self {
            kind,
            full_m,
            cap_m,
            segments,
            grid,
            bounds: [0.0; 4],
        }
    }

    /// Which bands this build draws, and from what.
    pub fn kind(&self) -> ReachKind {
        self.kind
    }

    /// Whether the build has bands at all.
    pub fn is_bounded(&self) -> bool {
        self.kind != ReachKind::Everything
    }

    /// Distance (m) to the requested area: the FULL band ends at this one.
    pub fn full_m(&self) -> f64 {
        self.full_m
    }

    /// Distance (m) to the requested area past which nothing is drivable.
    pub fn cap_m(&self) -> f64 {
        self.cap_m
    }

    /// Distance (m) from `p` to the requested area, zero inside the polygon and on the route.
    ///
    /// Past the cap the exact distance is worth nothing (the band is the same whatever it is),
    /// so it is answered as [`f64::INFINITY`] once nothing lies within the cap plus a cell: the
    /// rings of the grid stop there instead of walking the whole map.
    pub fn distance_m(&self, p: Point2) -> f64 {
        if self.kind == ReachKind::Everything {
            return 0.0;
        }
        if self.kind == ReachKind::Polygon
            && p.x >= self.bounds[0]
            && p.x <= self.bounds[2]
            && p.z >= self.bounds[1]
            && p.z <= self.bounds[3]
            && self.inside_polygon(p)
        {
            return 0.0;
        }
        let reach = self.cap_m + REACH_CELL_M;
        let (cx, cz) = (cell_of(p.x), cell_of(p.z));
        let rings = (reach / REACH_CELL_M).ceil() as i32 + 1;
        let mut best = f64::INFINITY;
        for ring in 0..=rings {
            // A segment of this ring or further is at least `ring - 1` cells away: once the best
            // distance found is shorter than that, no further ring can improve it.
            if (ring as f64 - 1.0) * REACH_CELL_M >= best {
                break;
            }
            for dz in -ring..=ring {
                let edge_row = dz.abs() == ring;
                let mut dx = -ring;
                while dx <= ring {
                    let edge_col = dx.abs() == ring;
                    if edge_row || edge_col {
                        if let Some(segments) = self.grid.get(&(cx + dx, cz + dz)) {
                            for &idx in segments {
                                let (a, b) = self.segments[idx as usize];
                                let d = closest_point_on_segment(p, a, b).0;
                                if d < best {
                                    best = d;
                                }
                            }
                        }
                    }
                    dx += 1;
                }
            }
        }
        best
    }

    /// Distance (m) from an axis-aligned box `[x_min, z_min, x_max, z_max]` to the requested
    /// area: zero when the box touches it or the area covers part of the box.
    ///
    /// The bands are regions, and the ground is built box by box, so the question a build asks is
    /// whether a whole box lies within a band, not whether one of its points does.
    pub fn box_distance_m(&self, rect: [f64; 4]) -> f64 {
        if !self.is_bounded() {
            return 0.0;
        }
        if self.kind == ReachKind::Polygon {
            // A box wholly inside the polygon touches none of its sides but is at distance zero
            // from the area all the same.
            let [x0, z0, x1, z1] = rect;
            if [
                Point2::new(x0, z0),
                Point2::new(x1, z0),
                Point2::new(x0, z1),
                Point2::new(x1, z1),
            ]
            .into_iter()
            .any(|p| self.inside_polygon(p))
            {
                return 0.0;
            }
        }
        self.segments
            .iter()
            .map(|&(a, b)| segment_box_distance(a, b, rect))
            .fold(f64::INFINITY, f64::min)
    }

    /// Which band `p` falls in.
    pub fn band(&self, p: Point2) -> Band {
        if !self.is_bounded() {
            return Band::Full;
        }
        let d = self.distance_m(p);
        if d <= self.full_m {
            Band::Full
        } else if d <= self.cap_m {
            Band::Degraded
        } else {
            Band::Outside
        }
    }

    /// Whether `p` is inside the requested area (inside the polygon; on a stage, on the route).
    pub fn contains(&self, p: Point2) -> bool {
        self.distance_m(p) <= 0.0
    }

    /// How much of the polyline `points` lies inside the FULL band.
    pub fn clip_to_full(&self, points: &[Point2]) -> FullClip {
        if points.len() < 2 {
            return FullClip::None;
        }
        if !self.is_bounded() {
            return FullClip::Whole;
        }
        let full = |p: Point2| self.distance_m(p) <= self.full_m;
        if points.iter().all(|p| full(*p)) {
            return FullClip::Whole;
        }
        // The run of points inside the band that touches an end of the way: the surface a way
        // gets at full quality starts at that end and stops where the band does. A way that
        // only crosses the band (inside neither end) is left to the ribbon whole.
        if full(points[0]) {
            let mut along = 0.0;
            for w in points.windows(2) {
                let seg = w[0].dist(w[1]);
                if !full(w[1]) {
                    // `crossing_at` answers a fraction of the piece, not metres.
                    return FullClip::FromStart(along + seg * crossing_at(w[0], w[1], &full));
                }
                along += seg;
            }
            return FullClip::Whole;
        }
        if full(points[points.len() - 1]) {
            let mut along = 0.0;
            for w in points.windows(2).rev() {
                let seg = w[0].dist(w[1]);
                if !full(w[0]) {
                    return FullClip::FromEnd(along + seg * crossing_at(w[1], w[0], &full));
                }
                along += seg;
            }
            return FullClip::Whole;
        }
        FullClip::None
    }

    /// Where the polyline `points` leaves the cap, walking from the end nearest the area.
    ///
    /// `None` when the way stays inside the cap (it ends there) or never enters it.
    pub fn cap_crossing(&self, points: &[Point2]) -> Option<Crossing> {
        if !self.is_bounded() || points.len() < 2 {
            return None;
        }
        let inside = |p: Point2| self.distance_m(p) <= self.cap_m;
        let from_start = self.distance_m(points[0]) <= self.distance_m(points[points.len() - 1]);
        let walk: Vec<Point2> = if from_start {
            points.to_vec()
        } else {
            points.iter().rev().copied().collect()
        };
        let mut along = 0.0;
        for w in walk.windows(2) {
            let seg = w[0].dist(w[1]);
            if inside(w[0]) && !inside(w[1]) {
                let t = crossing_at(w[0], w[1], &inside);
                let at = along + t * seg;
                let point = w[0].lerp(w[1], t);
                let outward = (w[1] - w[0]).normalized();
                return Some(Crossing {
                    from_start,
                    along_m: at,
                    point,
                    outward,
                });
            }
            along += seg;
        }
        None
    }

    fn inside_polygon(&self, p: Point2) -> bool {
        // Crossings of a ray going east from `p` with the sides of the polygon: odd is inside.
        let mut inside = false;
        for (a, b) in &self.segments {
            if (a.z > p.z) != (b.z > p.z) {
                let t = (p.z - a.z) / (b.z - a.z);
                if p.x < a.x + (b.x - a.x) * t {
                    inside = !inside;
                }
            }
        }
        inside
    }
}

fn cell_of(v: f64) -> i32 {
    (v / REACH_CELL_M).floor() as i32
}

/// Distance (m) between a segment and an axis-aligned box `[x_min, z_min, x_max, z_max]`.
///
/// Zero when they cross. Otherwise the closest pair of points has a vertex of one of them as one
/// of its ends, so the two enumerations — the corners of the box against the segment, and the ends
/// of the segment against the box — cover it.
fn segment_box_distance(a: Point2, b: Point2, rect: [f64; 4]) -> f64 {
    let [x0, z0, x1, z1] = rect;
    if segment_hits_box(a, b, rect) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for corner in [
        Point2::new(x0, z0),
        Point2::new(x1, z0),
        Point2::new(x0, z1),
        Point2::new(x1, z1),
    ] {
        best = best.min(closest_point_on_segment(corner, a, b).0);
    }
    for end in [a, b] {
        let dx = (x0 - end.x).max(end.x - x1).max(0.0);
        let dz = (z0 - end.z).max(end.z - z1).max(0.0);
        best = best.min(dx.hypot(dz));
    }
    best
}

/// Whether a segment shares a point with an axis-aligned box (Liang-Barsky clipping).
fn segment_hits_box(a: Point2, b: Point2, rect: [f64; 4]) -> bool {
    let [x0, z0, x1, z1] = rect;
    let (dx, dz) = (b.x - a.x, b.z - a.z);
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p, q) in [(-dx, a.x - x0), (dx, x1 - a.x), (-dz, a.z - z0), (dz, z1 - a.z)] {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return false;
            }
            continue;
        }
        let t = q / p;
        if p < 0.0 {
            if t > t1 {
                return false;
            }
            t0 = t0.max(t);
        } else {
            if t < t0 {
                return false;
            }
            t1 = t1.min(t);
        }
    }
    t0 <= t1
}

/// Metres from `a` towards `b` where `inside` stops holding, by bisection: the band edges are
/// curves, and the walk only knows whether each end of the piece is inside.
fn crossing_at(a: Point2, b: Point2, inside: &dyn Fn(Point2) -> bool) -> f64 {
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for _ in 0..12 {
        let mid = 0.5 * (lo + hi);
        if inside(a.lerp(b, mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// The stretch of a polyline between `from_m` and `to_m` metres, measured from its first point
/// (`reversed` measures from its last one). Points keep their spacing; the ends are cut where
/// the metres fall, so the ribbon of a way ends exactly at the fence.
pub fn slice_polyline(points: &[Point2], from_m: f64, to_m: Option<f64>, reversed: bool) -> Vec<Point2> {
    let ordered: Vec<Point2> = if reversed {
        points.iter().rev().copied().collect()
    } else {
        points.to_vec()
    };
    if ordered.len() < 2 {
        return Vec::new();
    }
    let mut out: Vec<Point2> = Vec::new();
    let mut along = 0.0;
    let start = from_m.max(0.0);
    let end = to_m.unwrap_or(f64::INFINITY).max(start);
    for w in ordered.windows(2) {
        let seg = w[0].dist(w[1]);
        let (lo, hi) = (along, along + seg);
        if hi <= start {
            along = hi;
            continue;
        }
        if lo >= end {
            break;
        }
        if seg <= 1e-9 {
            continue;
        }
        let a = if lo < start { (start - lo) / seg } else { 0.0 };
        let b = if hi > end { (end - lo) / seg } else { 1.0 };
        let a = a.clamp(0.0, 1.0);
        let b = b.clamp(0.0, 1.0);
        let from = w[0].lerp(w[1], a);
        let to = w[0].lerp(w[1], b);
        if out.last().is_none_or(|last: &Point2| last.dist(from) > 1e-6) {
            out.push(from);
        }
        if out.last().is_none_or(|last: &Point2| last.dist(to) > 1e-6) {
            out.push(to);
        }
        along = hi;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(from: (f64, f64), to: (f64, f64)) -> Vec<Point2> {
        let steps = ((to.0 - from.0).abs().max((to.1 - from.1).abs()) / 10.0).ceil().max(1.0) as usize;
        (0..=steps)
            .map(|i| {
                let t = i as f64 / steps as f64;
                Point2::new(from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t)
            })
            .collect()
    }

    /// A way of two points 350 m apart leaving the route: the band ends 150 m along it, in
    /// metres, whatever the length of the piece the crossing falls in.
    #[test]
    fn the_full_band_is_clipped_in_metres_on_a_long_piece() {
        let reach = Reach::route(&line((0.0, 0.0), (600.0, 0.0)));
        let way = [Point2::new(300.0, 0.0), Point2::new(300.0, 350.0)];
        match reach.clip_to_full(&way) {
            FullClip::FromStart(keep) => assert!((keep - RALLY_FULL_M).abs() < 0.1, "{keep}"),
            other => panic!("{other:?}"),
        }
        let back = [way[1], way[0]];
        match reach.clip_to_full(&back) {
            FullClip::FromEnd(keep) => assert!((keep - RALLY_FULL_M).abs() < 0.1, "{keep}"),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_route_draws_the_three_bands_at_their_own_distances() {
        let reach = Reach::route(&line((0.0, 0.0), (600.0, 0.0)));
        assert_eq!(reach.kind(), ReachKind::Route);
        assert_eq!(reach.band(Point2::new(300.0, 0.0)), Band::Full);
        assert_eq!(reach.band(Point2::new(300.0, RALLY_FULL_M - 1.0)), Band::Full);
        assert_eq!(reach.band(Point2::new(300.0, RALLY_FULL_M + 1.0)), Band::Degraded);
        assert_eq!(reach.band(Point2::new(300.0, RALLY_CAP_M - 1.0)), Band::Degraded);
        assert_eq!(reach.band(Point2::new(300.0, RALLY_CAP_M + 1.0)), Band::Outside);
        // Past the ends of the route the distance is radial, not infinite along its line.
        assert_eq!(reach.band(Point2::new(700.0, 0.0)), Band::Full);
        assert_eq!(reach.band(Point2::new(800.0, 0.0)), Band::Degraded);
        assert!((reach.distance_m(Point2::new(0.0, 90.0)) - 90.0).abs() < 0.01);
    }

    #[test]
    fn an_open_world_is_full_inside_its_polygon_and_outside_the_margin() {
        let ring = vec![
            Point2::new(0.0, 0.0),
            Point2::new(800.0, 0.0),
            Point2::new(800.0, 800.0),
            Point2::new(0.0, 800.0),
        ];
        let reach = Reach::polygon(&ring);
        assert_eq!(reach.kind(), ReachKind::Polygon);
        assert_eq!(reach.band(Point2::new(400.0, 400.0)), Band::Full);
        assert_eq!(reach.distance_m(Point2::new(400.0, 400.0)), 0.0);
        // The margin keeps the full quality past the polygon, and the cap is well beyond it.
        assert_eq!(reach.band(Point2::new(400.0, -OPEN_WORLD_MARGIN_M + 5.0)), Band::Full);
        assert_eq!(reach.band(Point2::new(400.0, -OPEN_WORLD_MARGIN_M - 5.0)), Band::Degraded);
        assert_eq!(reach.band(Point2::new(400.0, -OPEN_WORLD_CAP_M - 5.0)), Band::Outside);
        assert!((reach.distance_m(Point2::new(400.0, -120.0)) - 120.0).abs() < 0.01);
    }

    #[test]
    fn a_way_leaving_the_full_band_is_clipped_where_the_band_ends() {
        let reach = Reach::route(&line((0.0, 0.0), (600.0, 0.0)));
        // A lane that leaves the route at 300 m and runs south.
        let lane = line((300.0, 0.0), (300.0, -600.0));
        match reach.clip_to_full(&lane) {
            FullClip::FromStart(keep) => {
                assert!((keep - RALLY_FULL_M).abs() < 0.5, "recorte de {keep} m");
            }
            other => panic!("esperaba un recorte desde el principio, no {other:?}"),
        }
        // The same lane read backwards keeps from its far end.
        let mut backwards = lane.clone();
        backwards.reverse();
        match reach.clip_to_full(&backwards) {
            FullClip::FromEnd(keep) => assert!((keep - RALLY_FULL_M).abs() < 0.5, "recorte de {keep} m"),
            other => panic!("esperaba un recorte desde el final, no {other:?}"),
        }
        // A lane entirely outside keeps nothing, and one that only crosses the band goes to the
        // ribbon whole: its full-quality surface would be a scrap in the middle of it.
        assert_eq!(
            reach.clip_to_full(&line((300.0, -600.0), (300.0, -200.0))),
            FullClip::None
        );
        assert_eq!(
            reach.clip_to_full(&line((300.0, 200.0), (300.0, -200.0))),
            FullClip::None
        );
    }

    #[test]
    fn the_cap_of_a_way_is_where_it_leaves_the_last_band() {
        let reach = Reach::route(&line((0.0, 0.0), (600.0, 0.0)));
        let lane = line((300.0, 0.0), (300.0, -800.0));
        let crossing = reach.cap_crossing(&lane).expect("el carril sale del tope");
        assert!(crossing.from_start);
        assert!((crossing.along_m - RALLY_CAP_M).abs() < 0.5, "a {} m", crossing.along_m);
        assert!(crossing.outward.z < -0.99, "la valla no mira hacia fuera");
        // A way that ends inside the cap has no cap: it ends where it ends.
        assert!(reach.cap_crossing(&line((300.0, 0.0), (300.0, -200.0))).is_none());
        assert!(reach.cap_crossing(&line((300.0, -200.0), (300.0, -300.0))).is_none());
    }

    #[test]
    fn a_polyline_slice_keeps_the_metres_it_was_asked_for() {
        let points = line((0.0, 0.0), (100.0, 0.0));
        let slice = slice_polyline(&points, 20.0, Some(50.0), false);
        assert!((slice[0].x - 20.0).abs() < 0.01, "empieza en {}", slice[0].x);
        assert!(
            (slice.last().unwrap().x - 50.0).abs() < 0.01,
            "acaba en {}",
            slice.last().unwrap().x
        );
        let length: f64 = slice.windows(2).map(|w| w[0].dist(w[1])).sum();
        assert!((length - 30.0).abs() < 0.01, "mide {length} m");
        // Reversed, the metres are counted from the other end.
        let reversed = slice_polyline(&points, 10.0, Some(30.0), true);
        assert!((reversed[0].x - 90.0).abs() < 0.01, "empieza en {}", reversed[0].x);
        assert!((reversed.last().unwrap().x - 70.0).abs() < 0.01);
    }

    #[test]
    fn a_box_is_as_far_from_the_area_as_its_nearest_point() {
        let ring = vec![
            Point2::new(0.0, 0.0),
            Point2::new(800.0, 0.0),
            Point2::new(800.0, 800.0),
            Point2::new(0.0, 800.0),
        ];
        let reach = Reach::polygon(&ring);
        // A box inside the polygon is at distance zero although its sides are far from all of them.
        assert_eq!(reach.box_distance_m([100.0, 100.0, 300.0, 300.0]), 0.0);
        // A box that straddles a side touches the area, and so does one with a corner on it.
        assert_eq!(reach.box_distance_m([700.0, 100.0, 900.0, 300.0]), 0.0);
        assert_eq!(reach.box_distance_m([800.0, 100.0, 900.0, 300.0]), 0.0);
        // A box outside is as far as its nearest side.
        assert!((reach.box_distance_m([810.0, 100.0, 900.0, 300.0]) - 10.0).abs() < 1e-9);
        assert!((reach.box_distance_m([900.0, 100.0, 1000.0, 300.0]) - 100.0).abs() < 1e-9);
        // Past a corner it is measured to the corner.
        let corner = reach.box_distance_m([810.0, 810.0, 900.0, 900.0]);
        assert!((corner - 14.142_135).abs() < 1e-3, "esquina a {corner} m");

        // A route measures to its polyline, and past its end to that end.
        let route = Reach::route(&line((0.0, 0.0), (600.0, 0.0)));
        assert_eq!(route.box_distance_m([100.0, -50.0, 200.0, 50.0]), 0.0);
        assert!((route.box_distance_m([100.0, 60.0, 200.0, 100.0]) - 60.0).abs() < 1e-9);
        let past_end = route.box_distance_m([700.0, 0.0, 760.0, 60.0]);
        assert!((past_end - 100.0).abs() < 1e-9, "pasado el final: {past_end} m");

        // A build with no requested area asks nothing of any box.
        assert_eq!(
            Reach::everything().box_distance_m([1e5, 1e5, 1e5 + 1.0, 1e5 + 1.0]),
            0.0
        );
    }

    #[test]
    fn without_a_requested_area_every_point_is_full_quality() {
        let reach = Reach::everything();
        assert!(!reach.is_bounded());
        assert_eq!(reach.band(Point2::new(50_000.0, 50_000.0)), Band::Full);
        assert_eq!(reach.clip_to_full(&line((0.0, 0.0), (0.0, 900.0))), FullClip::Whole);
        assert!(reach.cap_crossing(&line((0.0, 0.0), (0.0, 900.0))).is_none());
        // An empty route is no region either: a build never loses its roads to a missing one.
        assert!(!Reach::route(&[]).is_bounded());
        assert!(!Reach::polygon(&[Point2::new(0.0, 0.0); 2]).is_bounded());
    }
}
