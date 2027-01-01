// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Step 1 of the surface core: the planar map of the road network.
//!
//! Every drivable way is offset in plan to the width of each of its bands (carriageway, shoulder,
//! verge) and the offsets of all ways are unioned band by band. Each band is then cut by the
//! bands inside it, so the result is a set of regions that never overlap: a point in plan
//! belongs to exactly one surface. A junction is not a separate disc or platform any more: it is
//! simply where the carriageways of the ways that meet overlap and merge in the union.
//!
//! The regions are what the constrained triangulation (step 2) takes as its edges, and what the
//! heights (step 3) are assigned by.

use std::collections::{HashMap, HashSet};

use super::gaps::{narrow_islands, round_mouths, Levels};
use crate::square::Squared;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::simplify::SimplifyShape;
use i_overlay::float::single::SingleFloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::stroke::offset::StrokeOffset;
use i_overlay::mesh::float::style::{LineCap, LineJoin, OutlineStyle, StrokeStyle};
use rayon::prelude::*;

/// A point in plan, metres: `[x east, z south]`, the same axes as the rest of the solver.
pub type PlanPoint = [f64; 2];
/// A closed ring of points. Outer rings run counter-clockwise, holes clockwise.
pub type Ring = Vec<PlanPoint>;
/// One shape: its outer ring followed by its holes.
pub type Shape = Vec<Ring>;

/// What a region of the plan is made of. The order is the priority: where two bands would
/// overlap, the earlier one wins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SurfaceClass {
    /// A car park or a square: a paved slab of its own, meshed by the paved-area pass. The
    /// ground of the core keeps a hole over it, so no terrain triangle can ever cover the
    /// paving, and the vertices of the hole sit on the slab's border at its own height.
    Paving,
    /// The deck of a bridge, seen from above. It is not ground: the ground under it follows the
    /// terrain (the river), and the deck is a separate surface at road height on top.
    Deck,
    Carriageway,
    Shoulder,
    /// The sidewalk of an urban street, along the outside of its paved width.
    Sidewalk,
    /// A footway or path: paved or trodden ground for walking, not part of the drivable surface.
    /// It never merges with a carriageway and has no verge of its own.
    Path,
    Verge,
}

/// A way of the network as the plan needs it: its centreline and the width of each band.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanWay {
    pub points: Vec<PlanPoint>,
    /// Solved height of the road surface at each point (the longitudinal profile), or empty when
    /// it is not known (the ground under the point is used then).
    pub heights: Vec<f64>,
    /// A footway: its `carriageway_m` is the width of the path and its shoulder and verge are
    /// ignored. It goes under the carriageway and the shoulder and over the verge.
    pub footpath: bool,
    /// Kind of road, for its cross-section (urban streets get no superelevation).
    pub kind: crate::types::HighwayKind,
    /// One-way roads fall to one side only instead of from a crown.
    pub oneway: bool,
    /// A bridge: its paved width becomes deck, with square ends, and it has no verge.
    pub bridge: bool,
    /// What the carriageway looks like (asphalt, worn asphalt, dirt, gravel...).
    pub material: crate::types::MeshMaterial,
    /// Part of the route being driven. Where it meets other roads it keeps its own surface and
    /// the others adapt to it, as a main road does at a real junction.
    pub on_route: bool,
    /// Full width of the paved carriageway.
    pub carriageway_m: f64,
    /// Width of the shoulder on each side, outside the carriageway (0 for none).
    pub shoulder_m: f64,
    /// Width of the verge (ditch and talud) on each side, outside the shoulder.
    pub verge_m: f64,
    /// Width of the verge at each point, when it follows the terrain (see
    /// `heights::adapt_verges`); empty means `verge_m` everywhere.
    pub verge_widths: Vec<f64>,
    /// Sidewalk width `[left, right]` of the direction of travel (0 for none). It runs along
    /// the outside of the paved width, raised by a kerb.
    pub sidewalk_m: [f64; 2],
    /// Width of the on-street parking strip `[left, right]` of the direction of travel (0 for
    /// none). The cars park on the asphalt along the kerb, so it is carriageway: the paved band
    /// grows by it on its own side and whatever runs outside (shoulder, sidewalk) moves out.
    pub parking_m: [f64; 2],
    /// Metres of each side of the carriageway handed to the shoulder at each point, so the
    /// asphalt eases into a narrower stretch instead of stepping. The paved outline and the
    /// heights do not change; empty (or of another length than `points`) means none.
    pub trim_m: Vec<f64>,
}

impl PlanWay {
    /// Trim of each side of the carriageway at point `i`.
    pub fn trim_at(&self, i: usize) -> f64 {
        if self.trim_m.len() == self.points.len() {
            self.trim_m.get(i).copied().unwrap_or(0.0)
        } else {
            0.0
        }
    }

    /// Verge width at point `i`.
    pub fn verge_at(&self, i: usize) -> f64 {
        self.verge_widths.get(i).copied().unwrap_or(self.verge_m)
    }

    /// Half-width of the paved band of `side` (0 left, 1 right): half the carriageway plus the
    /// parking strip of that side and the shoulder.
    pub fn paved_half(&self, side: usize) -> f64 {
        self.carriageway_m * 0.5 + self.parking_m[side] + self.shoulder_m
    }
}

/// Tuning of the plan.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanConfig {
    /// Radius that rounds the corners where carriageways meet (the kerb of a junction).
    pub junction_radius_m: f64,
    /// Rings smaller than this area are dropped (slivers from nearly parallel ways).
    pub min_area_m2: f64,
}

impl Default for PlanConfig {
    fn default() -> Self {
        Self {
            junction_radius_m: 4.0,
            min_area_m2: 0.5,
        }
    }
}

/// The planar map: for each band, the shapes it covers. They never overlap one another.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SurfacePlan {
    pub carriageway: Vec<Shape>,
    pub shoulder: Vec<Shape>,
    pub path: Vec<Shape>,
    pub verge: Vec<Shape>,
    pub deck: Vec<Shape>,
    pub sidewalk: Vec<Shape>,
    /// Car parks and squares: the rings of their slabs, set by the paved-area pass before the
    /// core triangulates. Their own mesh covers them; the ground must not.
    pub paving: Vec<Shape>,
    /// The paved width (carriageway, shoulder and deck) split by the look of the road: the
    /// route keeps its own look across every junction and each other look takes what is left
    /// of its ways. They never overlap. What no look covers (the rounded corner of a junction)
    /// takes the look of the nearest way. Their borders ([`look_borders`]) are lines of the
    /// mesh, so a triangle never straddles two looks and the border is clean, not a saw.
    pub looks: Vec<(crate::types::MeshMaterial, Vec<Shape>)>,
    /// Lines inside the paving the mesh keeps as edges: the borders of the ways round a crumb of a
    /// junction that was paved over, the edges of the route that another paving covers and the
    /// rows inside a slab.
    pub seams: Vec<Ring>,
}

impl SurfaceClass {
    /// Every class, in priority order.
    pub const ALL: [SurfaceClass; 7] = [
        SurfaceClass::Paving,
        SurfaceClass::Deck,
        SurfaceClass::Carriageway,
        SurfaceClass::Shoulder,
        SurfaceClass::Sidewalk,
        SurfaceClass::Path,
        SurfaceClass::Verge,
    ];
}

impl SurfacePlan {
    /// Shapes of one band.
    pub fn shapes(&self, class: SurfaceClass) -> &[Shape] {
        match class {
            SurfaceClass::Paving => &self.paving,
            SurfaceClass::Deck => &self.deck,
            SurfaceClass::Carriageway => &self.carriageway,
            SurfaceClass::Shoulder => &self.shoulder,
            SurfaceClass::Sidewalk => &self.sidewalk,
            SurfaceClass::Path => &self.path,
            SurfaceClass::Verge => &self.verge,
        }
    }

    /// The traffic islands: holes in the paved surface (carriageway and shoulder) smaller than
    /// `max_area_m2`, like the gore of a fork or the middle of a small roundabout. A block of
    /// houses between streets is a hole too, but a much larger one.
    pub fn traffic_islands(&self, max_area_m2: f64) -> Vec<Ring> {
        let paved = union(self.carriageway.clone(), &self.shoulder);
        paved
            .iter()
            .flat_map(|shape| shape.iter().skip(1))
            .filter(|hole| ring_area(hole).abs() < max_area_m2)
            .cloned()
            .collect()
    }

    /// Whether `p` lies in one of `islands`.
    pub fn in_islands(islands: &[Ring], p: PlanPoint) -> bool {
        islands.iter().any(|ring| ring_contains(ring, p))
    }

    /// The look of the paved surface at `p`, if a look region covers it.
    pub fn look_at(&self, p: PlanPoint) -> Option<crate::types::MeshMaterial> {
        self.looks
            .iter()
            .find(|(_, shapes)| shapes.iter().any(|shape| shape_contains(shape, p)))
            .map(|(material, _)| *material)
    }

    /// The band that covers `p`, if any.
    pub fn class_at(&self, p: PlanPoint) -> Option<SurfaceClass> {
        SurfaceClass::ALL
        .into_iter()
        .find(|&class| self.shapes(class).iter().any(|shape| shape_contains(shape, p)))
    }
}

/// Signed area of a ring: positive when it runs counter-clockwise.
pub fn ring_area(ring: &[PlanPoint]) -> f64 {
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum * 0.5
}

/// Area of a shape: its outer ring minus its holes.
pub fn shape_area(shape: &Shape) -> f64 {
    shape.iter().map(|ring| ring_area(ring)).sum::<f64>().abs()
}

/// Area of a set of shapes.
pub fn shapes_area(shapes: &[Shape]) -> f64 {
    shapes.iter().map(shape_area).sum()
}

fn ring_contains(ring: &[PlanPoint], p: PlanPoint) -> bool {
    let mut inside = false;
    let n = ring.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let a = ring[i];
        let b = ring[j];
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Whether `p` is inside the outer ring of `shape` and outside all its holes.
pub fn shape_contains(shape: &Shape, p: PlanPoint) -> bool {
    let Some((outer, holes)) = shape.split_first() else {
        return false;
    };
    ring_contains(outer, p) && !holes.iter().any(|hole| ring_contains(hole, p))
}

/// Side of the cells a [`ShapeIndex`] buckets shapes in, metres.
const SHAPE_INDEX_CELL_M: f64 = 32.0;

/// The boxes of a set of shapes in a grid, so a point that falls outside all of them is answered
/// without walking every ring: the plan of a whole stage holds thousands of shapes, and the
/// marking clip asks "is this point on the carriageway" for every piece of paint it cuts.
///
/// A shape is only ever tested when its own box holds the point, so the answer is the one
/// [`shape_contains`] gives over the whole list.
#[derive(Debug, Clone, Default)]
pub struct ShapeIndex {
    cell: f64,
    /// Box of each shape, in the order of the list it was built from.
    boxes: Vec<[f64; 4]>,
    buckets: HashMap<(i64, i64), Vec<u32>>,
}

impl ShapeIndex {
    pub fn new(shapes: &[Shape]) -> Self {
        let boxes = shapes.iter().map(shape_box).collect();
        Self::from_boxes(boxes)
    }

    /// A grid over boxes already measured, for callers that keep their shapes in a list of their
    /// own and only need to know which of them can hold a point.
    pub fn from_boxes(boxes: Vec<[f64; 4]>) -> Self {
        let cell = SHAPE_INDEX_CELL_M;
        let mut buckets: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        for (i, b) in boxes.iter().enumerate() {
            if !(b[0] <= b[2] && b[1] <= b[3]) {
                continue;
            }
            for cx in (b[0] / cell).floor() as i64..=(b[2] / cell).floor() as i64 {
                for cz in (b[1] / cell).floor() as i64..=(b[3] / cell).floor() as i64 {
                    buckets.entry((cx, cz)).or_default().push(i as u32);
                }
            }
        }
        Self {
            cell,
            boxes,
            buckets,
        }
    }

    /// The indices of the shapes whose box can hold `p`, in the order the index was built.
    pub fn candidates(&self, p: PlanPoint) -> &[u32] {
        let key = (
            (p[0] / self.cell).floor() as i64,
            (p[1] / self.cell).floor() as i64,
        );
        self.buckets.get(&key).map_or(&[], Vec::as_slice)
    }

    /// Box of the shape at `i`, as `[min_x, min_z, max_x, max_z]`.
    pub fn shape_box(&self, i: usize) -> [f64; 4] {
        self.boxes[i]
    }

    /// Whether any of `shapes` holds `p`.
    pub fn any_contains(&self, shapes: &[Shape], p: PlanPoint) -> bool {
        self.candidates(p).iter().any(|&i| {
            let i = i as usize;
            let b = self.boxes[i];
            p[0] >= b[0]
                && p[0] <= b[2]
                && p[1] >= b[1]
                && p[1] <= b[3]
                && shapes.get(i).is_some_and(|shape| shape_contains(shape, p))
        })
    }
}

/// Box of one shape, `[min_x, min_z, max_x, max_z]`; inverted when it has no points.
pub fn shape_box(shape: &Shape) -> [f64; 4] {
    let mut b = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for ring in shape {
        for p in ring {
            b = [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])];
        }
    }
    b
}

/// Longest piece of an arc, metres. A fixed angle would put as many points on the 3 m cap of a
/// lane as on the 8 m cap of its verge, and the concentric caps of a dead end would bunch into a
/// knot of points; a fixed length keeps the density even.
const ARC_PIECE_M: f64 = 1.5;

/// Angle step (radians) for an arc of radius `r` cut into pieces of about [`ARC_PIECE_M`].
pub(super) fn arc_step(r: f64) -> f64 {
    (ARC_PIECE_M / r.max(0.1)).clamp(0.1, 0.78)
}

/// Offsets every way to `width(way)` and unions the result.
fn stroke_union(ways: &[PlanWay], width: impl Fn(&PlanWay) -> f64) -> Vec<Shape> {
    stroke_union_ends(ways, width, true)
}

/// The carriageway outline, with the trimmed ways drawn point by point.
pub(super) fn carriageway_union(ways: &[PlanWay]) -> Vec<Shape> {
    let has_trim = |w: &PlanWay| !w.trim_m.is_empty();
    if !ways.iter().any(has_trim) {
        return stroke_union(ways, |w| w.carriageway_m);
    }
    let (narrowed, fixed): (Vec<PlanWay>, Vec<PlanWay>) =
        ways.iter().cloned().partition(has_trim);
    union(
        stroke_union(&fixed, |w| w.carriageway_m),
        &stroke_union_variable(&narrowed, |w, i| w.carriageway_m - 2.0 * w.trim_at(i)),
    )
}

/// Like [`stroke_union`], but each way's width may change from point to point
/// (`width(way, i)`): the verge that widens where the road runs high above or deep below the
/// terrain. Ends and joins are round.
fn stroke_union_variable(ways: &[PlanWay], width: impl Fn(&PlanWay, usize) -> f64) -> Vec<Shape> {
    use i_overlay::mesh::float::variable_stroke::offset::VariableStrokeOffset;
    use i_overlay::mesh::float::variable_stroke::{StrokeVertex, VariableStrokeStyle};
    let mut rings: Vec<Ring> = Vec::new();
    for way in ways {
        if way.points.len() < 2 {
            continue;
        }
        let path: Vec<StrokeVertex<PlanPoint>> = way
            .points
            .iter()
            .enumerate()
            .map(|(i, p)| StrokeVertex::new(*p, width(way, i).max(0.0)))
            .collect();
        if path.iter().all(|v| v.width <= 0.0) {
            continue;
        }
        let narrowest = path.iter().map(|v| v.width).fold(f64::MAX, f64::min).max(0.1);
        let style = VariableStrokeStyle::new().round_angle(arc_step(narrowest * 0.5));
        for mut shape in path.variable_stroke(style) {
            if shape.first().is_some_and(|outer| ring_area(outer) < 0.0) {
                for ring in &mut shape {
                    ring.reverse();
                }
            }
            rings.extend(shape);
        }
    }
    if rings.is_empty() {
        return Vec::new();
    }
    rings
        .simplify_shape(FillRule::NonZero)
        .into_iter()
        .map(|shape| {
            let mut rings = shape.into_iter();
            let outer = rings.next();
            outer
                .into_iter()
                .chain(rings.filter(|hole| ring_area(hole).abs() >= MIN_HOLE_M2))
                .collect()
        })
        .collect()
}

/// [`stroke_union`] with a choice of ends: round, or square (cut off at the end point, as the
/// deck of a bridge ends at its abutment).
fn stroke_union_ends(
    ways: &[PlanWay],
    width: impl Fn(&PlanWay) -> f64,
    round_ends: bool,
) -> Vec<Shape> {
    stroke_union_caps(ways, width, |_| [!round_ends, !round_ends])
}

/// [`stroke_union`] with per-way `[start_square, end_square]` cap control.
fn stroke_union_caps(
    ways: &[PlanWay],
    width: impl Fn(&PlanWay) -> f64,
    square_caps: impl Fn(&PlanWay) -> [bool; 2],
) -> Vec<Shape> {
    let mut rings: Vec<Ring> = Vec::new();
    for way in ways {
        let w = width(way);
        if way.points.len() < 2 || w <= 0.0 {
            continue;
        }
        // Round ends so that ways which meet at a node overlap fully whatever their angle, and
        // round joins so a bend has no spike or notch. Square caps cut perpendicular to the road
        // at clean look transitions.
        let step = arc_step(w * 0.5);
        let [start_sq, end_sq] = square_caps(way);
        let start_cap = if start_sq { LineCap::Butt } else { LineCap::Round(step) };
        let end_cap = if end_sq { LineCap::Butt } else { LineCap::Round(step) };
        let style = StrokeStyle::new(w)
            .start_cap(start_cap)
            .end_cap(end_cap)
            .line_join(LineJoin::Round(step));
        for mut shape in way.points.stroke(style, false) {
            // The stroke can come back wound clockwise (seen on densely sampled profiles). In a
            // non-zero union a clockwise piece cancels the counter-clockwise one under it and
            // punches a hole in the road, so every piece is set to the same winding first.
            if shape.first().is_some_and(|outer| ring_area(outer) < 0.0) {
                for ring in &mut shape {
                    ring.reverse();
                }
            }
            rings.extend(shape);
        }
    }
    if rings.is_empty() {
        return Vec::new();
    }
    // The union of densely sampled ways can leave pinholes where neighbouring offsets miss each
    // other by a hair. Rounding the corners afterwards (grow, then shrink) would blow such a
    // pinhole up into a disc as wide as the kerb radius, right in the middle of the road. Real
    // holes (a block between streets, the island of a roundabout) are far larger.
    rings
        .simplify_shape(FillRule::NonZero)
        .into_iter()
        .map(|shape| {
            let mut rings = shape.into_iter();
            let outer = rings.next();
            outer
                .into_iter()
                .chain(rings.filter(|hole| ring_area(hole).abs() >= MIN_HOLE_M2))
                .collect()
        })
        .collect()
}

/// Holes smaller than this in a band's union are artefacts and are filled.
const MIN_HOLE_M2: f64 = 2.0;

/// Rounds the inside corners of a set of shapes (closing: grow by `r`, shrink by `r`). The mouths
/// of a junction get a kerb radius instead of a sharp corner; straight edges do not move.
fn round_inner_corners(shapes: Vec<Shape>, r: f64) -> Vec<Shape> {
    if r <= 0.0 || shapes.is_empty() {
        return shapes;
    }
    let grow = OutlineStyle::new(r).line_join(LineJoin::Round(arc_step(r)));
    let grown = drop_collinear(drop_collinear(shapes.clone()).outline(&grow));
    let shrink = OutlineStyle::new(-r).line_join(LineJoin::Round(arc_step(r)));
    let closed = grown.outline(&shrink);
    restore_small_holes(closed, &shapes, r)
}

/// Closing fills every hole narrower than twice the radius: the island of a small roundabout
/// would end up paved. Holes of the original that the closing filled completely are cut back
/// out. Larger holes (a block between streets) survive the closing with their corners rounded
/// and are left alone.
fn restore_small_holes(closed: Vec<Shape>, original: &[Shape], r: f64) -> Vec<Shape> {
    let limit = std::f64::consts::PI * (2.0 * r).squared();
    let mut filled: Vec<Shape> = Vec::new();
    for shape in original {
        for hole in shape.iter().skip(1) {
            let area = ring_area(hole).abs();
            if area >= limit {
                continue;
            }
            // The hole as a shape of its own (counter-clockwise outer ring).
            let mut ring = hole.clone();
            if ring_area(&ring) < 0.0 {
                ring.reverse();
            }
            let as_shape = vec![vec![ring]];
            let covered = shapes_area(&as_shape.clone().overlay(
                &closed,
                OverlayRule::Intersect,
                FillRule::NonZero,
            ));
            if covered > 0.98 * area {
                filled.extend(as_shape);
            }
        }
    }
    if filled.is_empty() {
        closed
    } else {
        difference(&closed, &filled)
    }
}

/// Removes the vertices that lie on the straight line between their neighbours. The outline
/// offset mishandles runs of exactly collinear vertices (a densely resampled straight road):
/// shrinking such a shape cut it into pieces.
pub(super) fn drop_collinear(shapes: Vec<Shape>) -> Vec<Shape> {
    shapes
        .into_iter()
        .map(|shape| {
            shape
                .into_iter()
                .map(|ring| {
                    let n = ring.len();
                    if n <= 3 {
                        return ring;
                    }
                    let mut kept: Ring = Vec::with_capacity(n);
                    for i in 0..n {
                        let prev = kept.last().copied().unwrap_or(ring[(i + n - 1) % n]);
                        let cur = ring[i];
                        let next = ring[(i + 1) % n];
                        let (ax, az) = (cur[0] - prev[0], cur[1] - prev[1]);
                        let (bx, bz) = (next[0] - cur[0], next[1] - cur[1]);
                        let cross = ax * bz - az * bx;
                        let len = (ax * ax + az * az).sqrt() + (bx * bx + bz * bz).sqrt();
                        // Off the line by less than a millimetre over the pair: drop it.
                        if cross.abs() > 1e-3 * len || (ax * bx + az * bz) < 0.0 {
                            kept.push(cur);
                        }
                    }
                    if kept.len() >= 3 {
                        kept
                    } else {
                        ring
                    }
                })
                .collect()
        })
        .collect()
}

pub(super) fn difference(subject: &[Shape], clip: &[Shape]) -> Vec<Shape> {
    if subject.is_empty() {
        return Vec::new();
    }
    if clip.is_empty() {
        return subject.to_vec();
    }
    subject
        .to_vec()
        .overlay(&clip.to_vec(), OverlayRule::Difference, FillRule::NonZero)
}

pub(super) fn drop_slivers(shapes: Vec<Shape>, min_area: f64) -> Vec<Shape> {
    shapes
        .into_iter()
        .filter(|shape| shape_area(shape) >= min_area)
        .collect()
}

pub(super) fn union(a: Vec<Shape>, b: &[Shape]) -> Vec<Shape> {
    if b.is_empty() {
        return a;
    }
    if a.is_empty() {
        return b.to_vec();
    }
    a.overlay(&b.to_vec(), OverlayRule::Union, FillRule::NonZero)
}

/// How far beside a deck the verge of the approach road is cut back to the abutment line.
const BRIDGE_VERGE_CUT_M: f64 = 8.0;

/// Direction of `way` at the point `i` of its polyline, pointing into the way (metres, unit).
fn way_direction(way: &PlanWay, i: usize) -> [f64; 2] {
    let j = if i == 0 {
        (1).min(way.points.len() - 1)
    } else {
        i - 1
    };
    let (a, b) = (way.points[i], way.points[j]);
    let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
    let len = (dx * dx + dz * dz).sqrt().max(1e-9);
    [dx / len, dz / len]
}

/// The strips of plan just past each end of a deck that no paving may cover.
///
/// The band of a way is stroked with a round cap, so that two ways meeting at a node overlap
/// whatever their angle. At an abutment that cap lays the last metres of asphalt past the line
/// where the deck begins: the asphalt hangs over the valley the deck crosses, with the embankment
/// and the abutment behind it and nothing under it, and the car that leaves the shoulder there
/// drops a dozen metres. The cut runs along the abutment line itself — the ends of the deck are cut
/// square there — so the paving of the approach stops exactly where the deck starts.
fn abutment_cuts(bridges: &[PlanWay]) -> Vec<Shape> {
    let mut cuts = Vec::new();
    for way in bridges {
        let n = way.points.len();
        if n < 2 {
            continue;
        }
        let half = way.carriageway_m * 0.5 + way.shoulder_m;
        // A round cap reaches half the width of the band past the end, in every direction, and the
        // rounding of the corners beside it a little further: the strip that has to go is that wide
        // and that deep.
        let deep = half + 0.5;
        let wide = half + 2.0;
        for at in [0usize, n - 1] {
            let p = way.points[at];
            // [`way_direction`] points into the way at either end, so at both abutments this is the
            // way into the deck: the cap of the way that closes on this end is the one that can
            // reach over the abutment line, and it is the deck's own band that has to stay whole.
            let into = way_direction(way, at);
            let across = [-into[1], into[0]];
            let near = [p[0], p[1]];
            let far = [p[0] + into[0] * deep, p[1] + into[1] * deep];
            cuts.push(vec![vec![
                [near[0] + across[0] * wide, near[1] + across[1] * wide],
                [near[0] - across[0] * wide, near[1] - across[1] * wide],
                [far[0] - across[0] * wide, far[1] - across[1] * wide],
                [far[0] + across[0] * wide, far[1] + across[1] * wide],
            ]]);
        }
    }
    cuts
}

/// Builds the planar map of `ways`.
pub fn build_plan(ways: &[PlanWay], config: &PlanConfig) -> SurfacePlan {
    let (paths, roads): (Vec<PlanWay>, Vec<PlanWay>) =
        ways.iter().cloned().partition(|w| w.footpath);
    let bridges: Vec<PlanWay> = roads.iter().filter(|w| w.bridge).cloned().collect();
    let abutments = abutment_cuts(&bridges);
    // A bridge takes part in the paved bands, so the road runs on to it without a cap at the
    // abutment, but it has no verge: under it is the valley.
    let roads: Vec<PlanWay> = roads
        .into_iter()
        .map(|mut w| {
            if w.bridge {
                w.verge_m = 0.0;
                w.verge_widths.clear();
            }
            w
        })
        .collect();
    let ways = roads.as_slice();
    let (fixed, varying): (Vec<PlanWay>, Vec<PlanWay>) =
        ways.iter().cloned().partition(|w| w.verge_widths.is_empty());
    // The verge starts past the sidewalk where there is one, and past the parking strip.
    let walk = |w: &PlanWay| w.sidewalk_m[0].max(w.sidewalk_m[1]);
    let park = |w: &PlanWay| w.parking_m[0].max(w.parking_m[1]);
    // Every outline below is a stroke union of its own widths: none of them reads another, so
    // they are laid out at the same time. Each task fills its own slot, so the shapes, their
    // order and every coordinate are the same whatever thread did the work.
    let radius = config.junction_radius_m;
    let levels = Levels::new(ways);
    let mut seams: Vec<Ring> = Vec::new();
    let mut carriageway: Vec<Shape> = Vec::new();
    let mut shoulder_outer: Vec<Shape> = Vec::new();
    let mut verge_outer: Vec<Shape> = Vec::new();
    let mut path_outer: Vec<Shape> = Vec::new();
    let mut sidewalk_outer: Vec<Shape> = Vec::new();
    let mut deck: Vec<Shape> = Vec::new();
    let mut corridor: Vec<Shape> = Vec::new();
    rayon::scope(|scope| {
        scope.spawn(|_| {
            let (strokes, parking) = rayon::join(
                // The band of a way that closes on a deck ends square on the abutment, so the
                // asphalt never runs out past it over the valley the deck crosses.
                || carriageway_union(ways),
                || {
                    // A parking lane is carriageway, not a band of its own: the cars stand on the
                    // asphalt along the kerb, so the strip only widens the paved band on the side
                    // it belongs to.
                    side_strips(
                        ways,
                        |w, side| w.parking_m[side],
                        |w, _| w.carriageway_m * 0.5,
                    )
                },
            );
            carriageway = drop_slivers(
                difference(
                    &round_mouths(union(strokes, &parking), radius, &levels, &mut seams),
                    &abutments,
                ),
                config.min_area_m2,
            );
        });
        // The outer bands get the same kerb radius. Otherwise the rounded carriageway pokes out
        // through the sharp inner corner of its shoulder and crosses its border at a grazing
        // angle, which cuts the shoulder into slivers and leaves angles no triangulation can mesh
        // well.
        scope.spawn(|_| {
            let (strokes, strips) = rayon::join(
                || stroke_union(ways, |w| w.carriageway_m + 2.0 * w.shoulder_m),
                || {
                    // On a side with parking the shoulder starts past the parking strip.
                    side_strips(
                        ways,
                        |w, side| {
                            if w.parking_m[side] > 0.0 {
                                w.parking_m[side] + w.shoulder_m
                            } else {
                                0.0
                            }
                        },
                        |w, _| w.carriageway_m * 0.5,
                    )
                },
            );
            shoulder_outer = drop_slivers(
                difference(
                    // The crumbs of this outline are borders of the carriageway already.
                    &round_mouths(union(strokes, &strips), radius, &levels, &mut Vec::new()),
                    &abutments,
                ),
                config.min_area_m2,
            );
        });
        scope.spawn(|_| {
            let (fixed_strokes, varying_strokes) = rayon::join(
                || {
                    stroke_union(&fixed, |w| {
                        w.carriageway_m + 2.0 * (w.shoulder_m + park(w) + walk(w) + w.verge_m)
                    })
                },
                || {
                    stroke_union_variable(&varying, |w, i| {
                        w.carriageway_m + 2.0 * (w.shoulder_m + park(w) + walk(w) + w.verge_at(i))
                    })
                },
            );
            verge_outer = round_inner_corners(union(fixed_strokes, &varying_strokes), radius);
        });
        scope.spawn(|_| path_outer = stroke_union(&paths, |w| w.carriageway_m));
        // Sidewalks run along the outside of the paved width, on the sides that have one, and
        // stop where they would cover another road's carriageway.
        scope.spawn(|_| sidewalk_outer = sidewalk_union(ways));
        // The decks, square at the abutments, are cut out of every other band.
        scope.spawn(|_| {
            deck = stroke_union_ends(&bridges, |w| w.carriageway_m + 2.0 * w.shoulder_m, false)
        });
        // The verge of the road arriving at a bridge would wrap round its end and stand out over
        // the valley beside the deck; it stops at the abutment instead.
        scope.spawn(|_| {
            corridor = stroke_union_ends(
                &bridges,
                |w| w.carriageway_m + 2.0 * (w.shoulder_m + BRIDGE_VERGE_CUT_M),
                false,
            )
        });
    });
    // Each band is its own outline minus everything inside it, so no two bands overlap.
    let paved = if shoulder_outer.is_empty() {
        carriageway.clone()
    } else {
        shoulder_outer
            .clone()
            .overlay(&carriageway, OverlayRule::Union, FillRule::NonZero)
    };
    let shoulder = difference(&paved, &carriageway);
    if radius > 0.0 {
        sidewalk_outer = union(sidewalk_outer, &narrow_islands(&paved, &levels));
    }
    let sidewalk = difference(&sidewalk_outer, &paved);
    let walked = union(paved.clone(), &sidewalk_outer);
    let path = difference(&path_outer, &walked);
    let verge = difference(&verge_outer, &union(walked, &path_outer));
    let cut = |shapes: Vec<Shape>| difference(&shapes, &deck);
    let all_paved = union(paved, &deck);
    let looks = road_looks(ways, &all_paved, config.min_area_m2);
    seams.extend(super::route_rows::route_edge_rows(ways, &carriageway));
    SurfacePlan {
        carriageway: drop_slivers(cut(carriageway), config.min_area_m2),
        shoulder: drop_slivers(cut(shoulder), config.min_area_m2),
        path: drop_slivers(cut(path), config.min_area_m2),
        verge: drop_slivers(difference(&verge, &corridor), config.min_area_m2),
        sidewalk: drop_slivers(cut(sidewalk), config.min_area_m2),
        deck: drop_slivers(deck, config.min_area_m2),
        paving: Vec::new(),
        looks,
        seams,
    }
}

/// Steals the car parks and squares of `paving` out of the bands of `plan`, so the core
/// triangulates the ground around them instead of over them.
///
/// The slabs are a surface of their own, meshed by the paved-area pass; handing their rings to
/// the core as shapes makes every one of their edges an edge of the ground mesh as well. A
/// ground triangle therefore cannot straddle a slab: it would have to cross one of those edges,
/// and the triangulation does not allow it. The ring's vertices come out of the core at the
/// slab's own height (see [`crate::surface::heights::vertex_heights`]), so the ground meets the
/// paving flush instead of leaving a step or a crack along its border.
///
/// Where a slab overlaps the carriageway, the carriageway wins: the asphalt is drawn over the
/// slab and a car park does not lift the street it meets.
pub fn cut_paved_areas(plan: &mut SurfacePlan, paving: Vec<Shape>) {
    if paving.is_empty() {
        return;
    }
    let paving: Vec<Shape> = paving
        .into_iter()
        .filter(|shape| !shape.is_empty() && shape_area(shape) >= SLIVER_M2)
        .collect();
    if paving.is_empty() {
        return;
    }
    let asphalt = union(union(plan.carriageway.clone(), &plan.deck), &plan.sidewalk);
    let paving = drop_slivers(difference(&paving, &asphalt), SLIVER_M2);
    if paving.is_empty() {
        return;
    }
    plan.shoulder = drop_slivers(difference(&plan.shoulder, &paving), SLIVER_M2);
    plan.path = drop_slivers(difference(&plan.path, &paving), SLIVER_M2);
    plan.verge = drop_slivers(difference(&plan.verge, &paving), SLIVER_M2);
    plan.looks = std::mem::take(&mut plan.looks)
        .into_iter()
        .map(|(material, shapes)| (material, difference(&shapes, &paving)))
        .filter(|(_, shapes)| !shapes.is_empty())
        .collect();
    plan.paving = paving;
}

/// Cuts the paving square at the ends the band makes in the ways ([`crate::band_end::end_cuts`]):
/// the round cap of a way would stand on the ribbon that goes on from there. An end another way
/// runs past keeps its cap.
pub fn cut_band_ends(plan: &mut SurfacePlan, ways: &[PlanWay], cuts: &[crate::band_end::EndCut]) {
    let strips: Vec<Shape> = cuts
        .iter()
        .filter_map(|cut| {
            let (deep, wide) = (cut.half_m + 3.0, cut.half_m + 2.0);
            let (o, n) = (cut.out, cut.out.perp());
            let at = |along: f64, across: f64| {
                [
                    cut.at.x + o.x * along + n.x * across,
                    cut.at.z + o.z * along + n.z * across,
                ]
            };
            let mid = at(0.5 * deep, 0.0);
            let crossed = ways.iter().any(|way| {
                way.points.windows(2).any(|w| {
                    let (a, b) = (
                        crate::types::Point2::new(w[0][0], w[0][1]),
                        crate::types::Point2::new(w[1][0], w[1][1]),
                    );
                    let mid = crate::types::Point2::new(mid[0], mid[1]);
                    crate::types::closest_point_on_segment(mid, a, b).0 < 0.4 * deep
                })
            });
            (!crossed).then(|| {
                vec![vec![
                    at(0.0, -wide),
                    at(deep, -wide),
                    at(deep, wide),
                    at(0.0, wide),
                ]]
            })
        })
        .collect();
    if strips.is_empty() {
        return;
    }
    plan.carriageway = difference(&plan.carriageway, &strips);
    plan.shoulder = difference(&plan.shoulder, &strips);
    plan.sidewalk = difference(&plan.sidewalk, &strips);
    plan.path = difference(&plan.path, &strips);
    plan.looks = std::mem::take(&mut plan.looks)
        .into_iter()
        .map(|(material, shapes)| (material, difference(&shapes, &strips)))
        .filter(|(_, shapes)| !shapes.is_empty())
        .collect();
}

/// A region of a band smaller than this is a sliver left by an overlay, not a surface.
const SLIVER_M2: f64 = 0.5;

/// How far past the sidewalk a façade can stand and still have the sidewalk reach it (m).
pub const FACADE_REACH_M: f64 = 4.0;

/// Extends the sidewalks of the streets up to the façades of the `buildings` beside them: in a
/// town the pavement runs to the wall, not to a strip of verge in front of it. Only where a
/// street has a sidewalk and a building stands within [`FACADE_REACH_M`] of it; the strip
/// taken comes out of the verge and the paths, never out of a carriageway or a building.
pub fn extend_sidewalks_to_facades(plan: &mut SurfacePlan, ways: &[PlanWay], buildings: &[Ring]) {
    let walk = |w: &PlanWay| w.sidewalk_m[0].max(w.sidewalk_m[1]);
    let streets: Vec<PlanWay> = ways
        .iter()
        .filter(|w| !w.footpath && !w.bridge && walk(w) > 0.0)
        .cloned()
        .collect();
    if streets.is_empty() || buildings.is_empty() {
        return;
    }
    let reach = stroke_union(&streets, |w| {
        w.carriageway_m
            + 2.0 * (w.shoulder_m + w.parking_m[0].max(w.parking_m[1]) + walk(w) + FACADE_REACH_M)
    });
    let footprints: Vec<Shape> = buildings
        .iter()
        .filter(|r| r.len() >= 3)
        .map(|r| {
            let mut ring = r.clone();
            if ring_area(&ring) < 0.0 {
                ring.reverse();
            }
            vec![ring]
        })
        .collect::<Vec<Shape>>()
        .simplify_shape(FillRule::NonZero);
    if footprints.is_empty() || reach.is_empty() {
        return;
    }
    // What the paving and the houses already take is measured before the footprints are consumed
    // by the outline below, so the box is never copied a second time.
    let paved = union(union(plan.carriageway.clone(), &plan.shoulder), &plan.deck);
    let taken = union(union(paved, &plan.sidewalk), &footprints);
    let grow = OutlineStyle::new(FACADE_REACH_M).line_join(LineJoin::Round(arc_step(FACADE_REACH_M)));
    let near_facade = drop_collinear(footprints).outline(&grow);
    let front = reach.overlay(&near_facade, OverlayRule::Intersect, FillRule::NonZero);
    let mut gap = drop_slivers(difference(&front, &taken), 0.5);
    // A strip that does not touch the street's paving would be a patch of slab in the earth
    // beside a house set back from the street: that ground stays one thing.
    let street_side = union(union(plan.carriageway.clone(), &plan.shoulder), &plan.sidewalk)
        .outline(&OutlineStyle::new(0.1));
    let touching = ShapeIndex::new(&street_side);
    gap.retain(|shape| {
        shape
            .first()
            .is_some_and(|ring| ring.iter().any(|&p| touching.any_contains(&street_side, p)))
    });
    if gap.is_empty() {
        return;
    }
    plan.verge = drop_slivers(difference(&plan.verge, &gap), 0.5);
    plan.path = drop_slivers(difference(&plan.path, &gap), 0.5);
    plan.sidewalk = union(std::mem::take(&mut plan.sidewalk), &gap);
}

/// Splits the paved width by road look. The looks of the route go first, so the route keeps
/// its surface through a junction; then the others, longest first. Each takes the paved width
/// of its own ways that no earlier look took. With a single look there is nothing to split.
fn road_looks(
    ways: &[PlanWay],
    paved: &[Shape],
    min_area: f64,
) -> Vec<(crate::types::MeshMaterial, Vec<Shape>)> {
    use crate::types::MeshMaterial;
    // (on the route, length, first way) for each look, to order them.
    let mut order: Vec<(MeshMaterial, bool, f64, usize)> = Vec::new();
    for (i, w) in ways.iter().enumerate() {
        let len: f64 = w
            .points
            .windows(2)
            .map(|p| ((p[1][0] - p[0][0]).squared() + (p[1][1] - p[0][1]).squared()).sqrt())
            .sum();
        match order.iter_mut().find(|o| o.0 == w.material) {
            Some(o) => {
                o.1 |= w.on_route;
                o.2 += len;
            }
            None => order.push((w.material, w.on_route, len, i)),
        }
    }
    if order.len() < 2 || paved.is_empty() {
        return Vec::new();
    }
    // A sealed road rules over a track where they cross, whichever of the two is driven: the
    // earth of a junction stops at the edge of the asphalt.
    let unpaved = |m: MeshMaterial| matches!(m, MeshMaterial::Gravel | MeshMaterial::Dirt);
    order.sort_by(|a, b| {
        unpaved(a.0)
            .cmp(&unpaved(b.0))
            .then(b.1.cmp(&a.1))
            .then(b.2.total_cmp(&a.2))
            .then(a.3.cmp(&b.3))
    });
    let rank_of: HashMap<MeshMaterial, usize> = order
        .iter()
        .enumerate()
        .map(|(rank, (mat, ..))| (*mat, rank))
        .collect();
    let mut endpoint_ways: HashMap<(i64, i64), Vec<(usize, MeshMaterial)>> = HashMap::new();
    for (idx, w) in ways.iter().enumerate() {
        if w.footpath || w.points.len() < 2 {
            continue;
        }
        let first = plan_pt_key(w.points[0]);
        let last = plan_pt_key(*w.points.last().unwrap());
        endpoint_ways.entry(first).or_default().push((idx, w.material));
        if last != first {
            endpoint_ways.entry(last).or_default().push((idx, w.material));
        }
    }
    let square_at_endpoint = |way_idx: usize, pt: PlanPoint, mat: MeshMaterial| -> bool {
        let my_rank = rank_of.get(&mat).copied().unwrap_or(usize::MAX);
        let Some(inc) = endpoint_ways.get(&plan_pt_key(pt)) else {
            return false;
        };
        let mut same_other = 0usize;
        let mut diff_other = 0usize;
        let mut other_rank = usize::MAX;
        for &(other_idx, other_mat) in inc {
            if other_idx == way_idx {
                continue;
            }
            if other_mat == mat {
                same_other += 1;
            } else {
                diff_other += 1;
                other_rank = other_rank.min(rank_of.get(&other_mat).copied().unwrap_or(usize::MAX));
            }
        }
        // At a clean degree-2 transition between two looks, the earlier look cuts square
        // perpendicular to the carriageway; the later look keeps a round cap that overlaps and
        // is clipped cleanly against that perpendicular edge.
        same_other == 0 && diff_other == 1 && my_rank < other_rank
    };

    // The stroke of a look and its clip against the pavement read nothing of the looks before
    // it, so they are laid out at once; only the running claim of the area already taken is
    // sequential. `order` keeps the sequence, every entry is clipped against the same claims in
    // the same order, so the shapes and their coordinates do not depend on the threads.
    let per_look: Vec<Option<(crate::types::MeshMaterial, Vec<Shape>)>> = order
        .into_par_iter()
        .map(|(material, ..)| {
            let own_indices: Vec<usize> = ways
                .iter()
                .enumerate()
                .filter(|(_, w)| w.material == material)
                .map(|(idx, _)| idx)
                .collect();
            let own: Vec<PlanWay> = own_indices.iter().map(|&i| ways[i].clone()).collect();
            // Identify each `own` way by its original index via `way.points` lookup at endpoints.
            let own_caps: Vec<[bool; 2]> = own_indices
                .iter()
                .map(|&idx| {
                    let w = &ways[idx];
                    if w.points.len() < 2 {
                        [false, false]
                    } else {
                        [
                            square_at_endpoint(idx, w.points[0], material),
                            square_at_endpoint(idx, *w.points.last().unwrap(), material),
                        ]
                    }
                })
                .collect();
            let mut next_cap = 0usize;
            let cap_map: HashMap<usize, [bool; 2]> = own
                .iter()
                .enumerate()
                .map(|(i, _)| {
                    let c = own_caps[next_cap];
                    next_cap += 1;
                    (i, c)
                })
                .collect();
            let ptr_to_pos: HashMap<*const PlanPoint, usize> = own
                .iter()
                .enumerate()
                .map(|(i, w)| (w.points.as_ptr(), i))
                .collect();
            let stroke = stroke_union_caps(
                &own,
                |w| w.carriageway_m + 2.0 * (w.shoulder_m + w.parking_m[0].max(w.parking_m[1])),
                |w| {
                    ptr_to_pos
                        .get(&w.points.as_ptr())
                        .and_then(|i| cap_map.get(i).copied())
                        .unwrap_or([false, false])
                },
            );
            if stroke.is_empty() {
                return None;
            }
            let inside =
                stroke.overlay(&paved.to_vec(), OverlayRule::Intersect, FillRule::NonZero);
            Some((material, inside))
        })
        .collect();

    let mut claimed: Vec<Shape> = Vec::new();
    let mut looks = Vec::new();
    for (material, inside) in per_look.into_iter().flatten() {
        let region = drop_slivers(difference(&inside, &claimed), min_area);
        if region.is_empty() {
            continue;
        }
        claimed = union(claimed, &region);
        looks.push((material, region));
    }
    looks
}

fn plan_pt_key(p: PlanPoint) -> (i64, i64) {
    ((p[0] * 100.0).round() as i64, (p[1] * 100.0).round() as i64)
}

/// Length (metres) of each orthophoto sampling window along an asphalt road.
pub const ASPHALT_SAMPLE_STRETCH_M: f64 = 50.0;
/// Step (metres) between overlapping 50 m sampling windows so a <80 m patch never aliases to 100 m.
const ASPHALT_SAMPLE_STEP_M: f64 = 25.0;
/// Minimum length (metres) a stretch must reach to change tone relative to its neighbours.
pub const ASPHALT_MIN_STRETCH_M: f64 = 80.0;
/// Clearance (metres) around any junction node where no asphalt tone transition may happen.
pub const ASPHALT_JUNCTION_GUARD_M: f64 = 12.0;

/// Summary of asphalt tone assignment across the road network.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AsphaltToneReport {
    /// Number of ~50 m windows measured in each quantized tone (`0..=4`).
    pub stretch_counts: [usize; 5],
    /// Number of final smoothed tone stretches (runs >= 80 m / short chains) per tone (`0..=4`).
    pub run_counts: [usize; 5],
    /// Number of resulting `PlanWay` segments per tone (`0..=4`).
    pub segment_counts: [usize; 5],
}

/// Measures, smooths (`< 80 m`), junction-guards, and applies quantized asphalt tones (`0..=4`)
/// onto asphalt [`PlanWay`]s.
///
/// `measure_stretch(points, carriageway_m)` receives the polyline of one ~50 m stretch and its
/// carriageway width, returning a quantized tone `0..=4` or `None` when the photo has no valid
/// asphalt samples there. If no stretch on the entire network yields a measurement, `ways` are
/// left untouched as `MeshMaterial::Asphalt`.
pub fn assign_asphalt_tones(
    ways: &mut Vec<PlanWay>,
    mut measure_stretch: impl FnMut(&[PlanPoint], f64) -> Option<u8>,
) -> AsphaltToneReport {
    use crate::types::MeshMaterial;

    let mut report = AsphaltToneReport::default();
    if ways.is_empty() {
        return report;
    }

    let mut endpoint_ways: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (idx, w) in ways.iter().enumerate() {
        if w.footpath || w.points.len() < 2 {
            continue;
        }
        let a = plan_pt_key(w.points[0]);
        let b = plan_pt_key(*w.points.last().unwrap());
        endpoint_ways.entry(a).or_default().push(idx);
        if b != a {
            endpoint_ways.entry(b).or_default().push(idx);
        }
    }

    let junction_keys: HashSet<(i64, i64)> = endpoint_ways
        .iter()
        .filter(|(_, inc)| {
            if inc.len() >= 3 {
                return true;
            }
            let has_route = inc.iter().any(|&i| ways[i].on_route);
            let has_other = inc.iter().any(|&i| !ways[i].on_route);
            has_route && has_other
        })
        .map(|(k, _)| *k)
        .collect();

    let chains = build_asphalt_chains(ways, &endpoint_ways, &junction_keys);
    if chains.is_empty() {
        return report;
    }

    struct ChainRuns {
        chain: AsphaltChain,
        runs: Option<Vec<(f64, f64, u8)>>,
    }

    let mut chain_runs: Vec<ChainRuns> = Vec::with_capacity(chains.len());
    for chain in chains {
        let total_len = chain.total_len;
        if total_len <= 1e-3 {
            chain_runs.push(ChainRuns { chain, runs: None });
            continue;
        }
        let n_bins = (total_len / ASPHALT_SAMPLE_STEP_M).round().max(1.0) as usize;
        let pad = 0.5 * (ASPHALT_SAMPLE_STRETCH_M - ASPHALT_SAMPLE_STEP_M).max(0.0);
        let mut bins: Vec<Option<u8>> = Vec::with_capacity(n_bins);
        for b in 0..n_bins {
            let s0 = b as f64 * total_len / n_bins as f64;
            let s1 = (b + 1) as f64 * total_len / n_bins as f64;
            let w0 = (s0 - pad).max(0.0);
            let w1 = (s1 + pad).min(total_len);
            let sub = slice_polyline(&chain.points, &chain.cum_s, w0, w1);
            let w_m = chain.width_at(0.5 * (s0 + s1));
            let tone = measure_stretch(&sub, w_m).map(|t| t.min(4));
            if let Some(t) = tone {
                report.stretch_counts[t as usize] += 1;
            }
            bins.push(tone);
        }
        let runs = if bins.iter().any(Option::is_some) {
            fill_unmeasured_bins(&mut bins);
            let mut r: Vec<(f64, f64, u8)> = bins
                .iter()
                .enumerate()
                .map(|(b, t)| {
                    let s0 = b as f64 * total_len / n_bins as f64;
                    let s1 = (b + 1) as f64 * total_len / n_bins as f64;
                    (s0, s1, t.unwrap_or(1))
                })
                .collect();
            coalesce_runs(&mut r);
            enforce_junction_guard(&mut r, &chain.junction_s, total_len, ASPHALT_JUNCTION_GUARD_M);
            merge_short_runs(&mut r, ASPHALT_MIN_STRETCH_M);
            Some(r)
        } else {
            None
        };
        chain_runs.push(ChainRuns { chain, runs });
    }

    if report.stretch_counts.iter().sum::<usize>() == 0 {
        return report;
    }

    // Record junction tones: route chains take priority over side roads.
    let mut route_junction_tones: HashMap<(i64, i64), u8> = HashMap::new();
    let mut other_junction_tones: HashMap<(i64, i64), (f64, u8)> = HashMap::new();
    for cr in &chain_runs {
        let Some(runs) = &cr.runs else {
            continue;
        };
        for &(key, s_j) in &cr.chain.junction_nodes {
            let tone = tone_at_s(runs, s_j);
            if cr.chain.on_route {
                route_junction_tones.entry(key).or_insert(tone);
            } else {
                other_junction_tones
                    .entry(key)
                    .and_modify(|entry| {
                        if cr.chain.total_len > entry.0 {
                            *entry = (cr.chain.total_len, tone);
                        }
                    })
                    .or_insert((cr.chain.total_len, tone));
            }
        }
    }

    // Short (< 80 m) or unmeasured non-route chains adopt the connected junction's tone so no
    // short side-road stub creates a tone jump against a junction.
    for cr in &mut chain_runs {
        if cr.chain.on_route {
            continue;
        }
        let is_short = cr.chain.total_len < ASPHALT_MIN_STRETCH_M;
        if is_short || cr.runs.is_none() {
            let adopted = cr
                .chain
                .junction_nodes
                .iter()
                .find_map(|(k, _)| route_junction_tones.get(k).copied())
                .or_else(|| {
                    cr.chain
                        .junction_nodes
                        .iter()
                        .find_map(|(k, _)| other_junction_tones.get(k).map(|(_, t)| *t))
                });
            if let Some(tone) = adopted {
                cr.runs = Some(vec![(0.0, cr.chain.total_len, tone)]);
            }
        }
    }

    // Map runs back onto constituent PlanWays, splitting any PlanWay that straddles a cut.
    let mut split_replacements: HashMap<usize, Vec<PlanWay>> = HashMap::new();
    for cr in &chain_runs {
        let Some(runs) = &cr.runs else {
            continue;
        };
        for &(_, _, tone) in runs {
            report.run_counts[tone.min(4) as usize] += 1;
        }
        for item in &cr.chain.items {
            let orig = &ways[item.way_idx];
            let way_len = item.s1 - item.s0;
            if way_len <= 1e-3 {
                continue;
            }
            // Collect runs overlapping [item.s0, item.s1] in the original PlanWay's direction.
            let mut local_spans: Vec<(f64, f64, u8)> = Vec::new();
            for &(r0, r1, tone) in runs {
                let lo = r0.max(item.s0);
                let hi = r1.min(item.s1);
                if hi - lo <= 1e-4 {
                    continue;
                }
                let (u0, u1) = if item.reversed {
                    (item.s1 - hi, item.s1 - lo)
                } else {
                    (lo - item.s0, hi - item.s0)
                };
                local_spans.push((u0, u1, tone));
            }
            local_spans.sort_by(|a, b| a.0.total_cmp(&b.0));
            coalesce_runs(&mut local_spans);
            // Drop sub-1 m slivers at way boundaries so every split piece has clean geometry.
            merge_short_runs(&mut local_spans, 1.0);
            if local_spans.is_empty() {
                continue;
            }
            let pieces: Vec<PlanWay> = if local_spans.len() == 1 {
                let mut w = orig.clone();
                w.material = MeshMaterial::AsphaltTone(local_spans[0].2);
                vec![w]
            } else {
                local_spans
                    .iter()
                    .map(|&(u0, u1, tone)| {
                        let mut sub = slice_plan_way(orig, u0, u1);
                        sub.material = MeshMaterial::AsphaltTone(tone);
                        sub
                    })
                    .collect()
            };
            split_replacements.insert(item.way_idx, pieces);
        }
    }

    let mut out = Vec::with_capacity(ways.len() + split_replacements.len());
    for (idx, way) in ways.drain(..).enumerate() {
        if let Some(pieces) = split_replacements.remove(&idx) {
            for p in pieces {
                if let MeshMaterial::AsphaltTone(t) = p.material {
                    report.segment_counts[t.min(4) as usize] += 1;
                }
                out.push(p);
            }
        } else {
            out.push(way);
        }
    }
    *ways = out;
    report
}

struct ChainItem {
    way_idx: usize,
    reversed: bool,
    s0: f64,
    s1: f64,
}

struct AsphaltChain {
    on_route: bool,
    items: Vec<ChainItem>,
    points: Vec<PlanPoint>,
    cum_s: Vec<f64>,
    widths: Vec<f64>,
    total_len: f64,
    junction_s: Vec<f64>,
    junction_nodes: Vec<((i64, i64), f64)>,
}

impl AsphaltChain {
    fn width_at(&self, s: f64) -> f64 {
        let pos = self.cum_s.partition_point(|&d| d < s);
        let idx = pos.min(self.widths.len().saturating_sub(1));
        self.widths.get(idx).copied().unwrap_or(6.0)
    }
}

fn polyline_cum_s(pts: &[PlanPoint]) -> Vec<f64> {
    let mut cum = Vec::with_capacity(pts.len());
    cum.push(0.0);
    for w in pts.windows(2) {
        let d = ((w[1][0] - w[0][0]).squared() + (w[1][1] - w[0][1]).squared()).sqrt();
        cum.push(cum.last().copied().unwrap_or(0.0) + d);
    }
    cum
}

fn unit_dir_at_end(pts: &[PlanPoint], at_end: bool) -> Option<[f64; 2]> {
    if pts.len() < 2 {
        return None;
    }
    if at_end {
        let p1 = *pts.last()?;
        for &p0 in pts.iter().rev().skip(1) {
            let dx = p1[0] - p0[0];
            let dz = p1[1] - p0[1];
            let len = (dx * dx + dz * dz).sqrt();
            if len >= 1e-4 {
                return Some([dx / len, dz / len]);
            }
        }
    } else {
        let p0 = pts[0];
        for &p1 in pts.iter().skip(1) {
            let dx = p1[0] - p0[0];
            let dz = p1[1] - p0[1];
            let len = (dx * dx + dz * dz).sqrt();
            if len >= 1e-4 {
                return Some([dx / len, dz / len]);
            }
        }
    }
    None
}

fn build_asphalt_chains(
    ways: &[PlanWay],
    endpoint_ways: &HashMap<(i64, i64), Vec<usize>>,
    junction_keys: &HashSet<(i64, i64)>,
) -> Vec<AsphaltChain> {
    use crate::types::MeshMaterial;

    let mut used = vec![false; ways.len()];
    let mut chains = Vec::new();

    for target_route in [true, false] {
        for start_idx in 0..ways.len() {
            let w = &ways[start_idx];
            if used[start_idx]
                || w.footpath
                || w.material != MeshMaterial::Asphalt
                || w.on_route != target_route
                || w.points.len() < 2
            {
                continue;
            }
            used[start_idx] = true;
            let mut seq: Vec<(usize, bool)> = vec![(start_idx, false)];

            let pick_next = |node_key: (i64, i64),
                             out_dir: Option<[f64; 2]>,
                             used: &[bool]|
             -> Option<(usize, bool)> {
                let inc = endpoint_ways.get(&node_key)?;
                let mut candidates: Vec<(usize, bool, f64)> = Vec::new();
                for &cand in inc {
                    if used[cand] {
                        continue;
                    }
                    let cw = &ways[cand];
                    if cw.footpath || cw.material != MeshMaterial::Asphalt || cw.on_route != target_route
                    {
                        continue;
                    }
                    if cw.points.len() < 2 {
                        continue;
                    }
                    let start_k = plan_pt_key(cw.points[0]);
                    let end_k = plan_pt_key(*cw.points.last().unwrap());
                    for rev in [false, true] {
                        let touches = if rev { end_k == node_key } else { start_k == node_key };
                        if !touches {
                            continue;
                        }
                        let in_dir = unit_dir_at_end(&cw.points, rev).map(|d| {
                            if rev {
                                [-d[0], -d[1]]
                            } else {
                                d
                            }
                        });
                        let cos = match (out_dir, in_dir) {
                            (Some(a), Some(b)) => a[0] * b[0] + a[1] * b[1],
                            _ => 1.0,
                        };
                        candidates.push((cand, rev, cos));
                    }
                }
                if candidates.is_empty() {
                    return None;
                }
                if candidates.len() == 1 && !junction_keys.contains(&node_key) {
                    return Some((candidates[0].0, candidates[0].1));
                }
                candidates.sort_by(|a, b| b.2.total_cmp(&a.2));
                let min_cos = if target_route { 0.25 } else { 0.80 };
                (candidates[0].2 >= min_cos).then_some((candidates[0].0, candidates[0].1))
            };

            // Extend forward.
            loop {
                let (last_idx, last_rev) = *seq.last().unwrap();
                let lw = &ways[last_idx];
                let end_pt = if last_rev {
                    lw.points[0]
                } else {
                    *lw.points.last().unwrap()
                };
                let out_dir = unit_dir_at_end(&lw.points, !last_rev).map(|d| {
                    if last_rev {
                        [-d[0], -d[1]]
                    } else {
                        d
                    }
                });
                let Some((next_idx, next_rev)) = pick_next(plan_pt_key(end_pt), out_dir, &used)
                else {
                    break;
                };
                used[next_idx] = true;
                seq.push((next_idx, next_rev));
            }

            // Extend backward.
            loop {
                let (first_idx, first_rev) = seq[0];
                let fw = &ways[first_idx];
                let start_pt = if first_rev {
                    *fw.points.last().unwrap()
                } else {
                    fw.points[0]
                };
                let back_dir = unit_dir_at_end(&fw.points, first_rev).map(|d| {
                    if first_rev {
                        d
                    } else {
                        [-d[0], -d[1]]
                    }
                });
                let Some((prev_idx, prev_rev_from_start)) =
                    pick_next(plan_pt_key(start_pt), back_dir, &used)
                else {
                    break;
                };
                used[prev_idx] = true;
                seq.insert(0, (prev_idx, !prev_rev_from_start));
            }

            let mut points: Vec<PlanPoint> = Vec::new();
            let mut widths: Vec<f64> = Vec::new();
            let mut items: Vec<ChainItem> = Vec::with_capacity(seq.len());
            let mut junction_nodes: Vec<((i64, i64), f64)> = Vec::new();
            let mut running_s = 0.0_f64;

            for (i, (w_idx, rev)) in seq.into_iter().enumerate() {
                let w = &ways[w_idx];
                let mut pts = w.points.clone();
                if rev {
                    pts.reverse();
                }
                let local_cum = polyline_cum_s(&pts);
                let w_len = local_cum.last().copied().unwrap_or(0.0);
                let s0 = running_s;
                let s1 = s0 + w_len;
                let k0 = plan_pt_key(pts[0]);
                let k1 = plan_pt_key(*pts.last().unwrap());
                if i == 0 && junction_keys.contains(&k0) {
                    junction_nodes.push((k0, s0));
                }
                if junction_keys.contains(&k1) {
                    junction_nodes.push((k1, s1));
                }
                if i == 0 {
                    points.extend_from_slice(&pts);
                    widths.extend(std::iter::repeat_n(w.carriageway_m, pts.len()));
                } else {
                    points.extend_from_slice(&pts[1..]);
                    widths.extend(std::iter::repeat_n(w.carriageway_m, pts.len() - 1));
                }
                items.push(ChainItem {
                    way_idx: w_idx,
                    reversed: rev,
                    s0,
                    s1,
                });
                running_s = s1;
            }

            let cum_s = polyline_cum_s(&points);
            let total_len = cum_s.last().copied().unwrap_or(0.0);
            let mut junction_s: Vec<f64> = junction_nodes.iter().map(|(_, s)| *s).collect();
            junction_s.sort_by(f64::total_cmp);
            junction_s.dedup_by(|a, b| (*a - *b).abs() < 1e-3);

            chains.push(AsphaltChain {
                on_route: target_route,
                items,
                points,
                cum_s,
                widths,
                total_len,
                junction_s,
                junction_nodes,
            });
        }
    }
    chains
}

fn tone_at_s(runs: &[(f64, f64, u8)], s: f64) -> u8 {
    runs.iter()
        .find(|&&(s0, s1, _)| s >= s0 - 1e-6 && s <= s1 + 1e-6)
        .or_else(|| runs.last())
        .map_or(1, |r| r.2)
}

fn fill_unmeasured_bins(bins: &mut [Option<u8>]) {
    let n = bins.len();
    for i in 0..n {
        if bins[i].is_some() {
            continue;
        }
        for dist in 1..n {
            if i >= dist {
                if let Some(t) = bins[i - dist] {
                    bins[i] = Some(t);
                    break;
                }
            }
            if i + dist < n {
                if let Some(t) = bins[i + dist] {
                    bins[i] = Some(t);
                    break;
                }
            }
        }
    }
}

fn coalesce_runs(runs: &mut Vec<(f64, f64, u8)>) {
    if runs.len() <= 1 {
        return;
    }
    let mut out: Vec<(f64, f64, u8)> = Vec::with_capacity(runs.len());
    for (s0, s1, tone) in runs.drain(..) {
        if s1 <= s0 + 1e-6 {
            continue;
        }
        if let Some(last) = out.last_mut() {
            if last.2 == tone {
                last.1 = s1;
                continue;
            }
        }
        out.push((s0, s1, tone));
    }
    *runs = out;
}

fn enforce_junction_guard(
    runs: &mut Vec<(f64, f64, u8)>,
    junction_s: &[f64],
    total_len: f64,
    guard_m: f64,
) {
    if runs.len() <= 1 || junction_s.is_empty() {
        return;
    }
    let max_iters = runs.len() * 2 + junction_s.len() * 2 + 4;
    for _ in 0..max_iters {
        let mut changed = false;
        for &s_j in junction_s {
            let Some(i) = (0..runs.len() - 1).find(|&i| (runs[i].1 - s_j).abs() < guard_m) else {
                continue;
            };
            let cut = runs[i].1;
            if s_j < guard_m {
                runs[i].2 = runs[i + 1].2;
                coalesce_runs(runs);
                changed = true;
                break;
            }
            if total_len - s_j < guard_m {
                runs[i + 1].2 = runs[i].2;
                coalesce_runs(runs);
                changed = true;
                break;
            }
            let len_a = cut - runs[i].0;
            let len_b = runs[i + 1].1 - cut;
            if len_a >= len_b {
                let new_cut = (s_j + guard_m).min(total_len);
                let tone_a = runs[i].2;
                runs[i].1 = new_cut;
                for r in runs.iter_mut().skip(i + 1) {
                    if r.1 <= new_cut + 1e-6 {
                        r.2 = tone_a;
                    } else if r.0 < new_cut {
                        r.0 = new_cut;
                    }
                }
            } else {
                let new_cut = (s_j - guard_m).max(0.0);
                let tone_b = runs[i + 1].2;
                runs[i + 1].0 = new_cut;
                for r in runs.iter_mut().take(i + 1) {
                    if r.0 >= new_cut - 1e-6 {
                        r.2 = tone_b;
                    } else if r.1 > new_cut {
                        r.1 = new_cut;
                    }
                }
            }
            coalesce_runs(runs);
            changed = true;
            break;
        }
        if !changed || runs.len() <= 1 {
            break;
        }
    }
}

fn merge_short_runs(runs: &mut Vec<(f64, f64, u8)>, min_len_m: f64) {
    while runs.len() > 1 {
        let shortest = runs
            .iter()
            .enumerate()
            .filter(|(_, (s0, s1, _))| (s1 - s0) < min_len_m)
            .min_by(|(_, a), (_, b)| (a.1 - a.0).total_cmp(&(b.1 - b.0)));
        let Some((idx, _)) = shortest else {
            break;
        };
        let target_tone = if idx > 0 && idx + 1 < runs.len() {
            let left = runs[idx - 1];
            let right = runs[idx + 1];
            if left.2 == right.2 || (left.1 - left.0) >= (right.1 - right.0) {
                left.2
            } else {
                right.2
            }
        } else if idx == 0 {
            runs[1].2
        } else {
            runs[idx - 1].2
        };
        runs[idx].2 = target_tone;
        coalesce_runs(runs);
    }
}

fn lerp_pt(a: PlanPoint, b: PlanPoint, t: f64) -> PlanPoint {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

fn slice_polyline(pts: &[PlanPoint], cum_s: &[f64], s0: f64, s1: f64) -> Vec<PlanPoint> {
    if pts.len() < 2 || s1 <= s0 + 1e-6 {
        return Vec::new();
    }
    let sample_at = |s: f64| -> PlanPoint {
        let pos = cum_s.partition_point(|&d| d < s);
        if pos == 0 {
            return pts[0];
        }
        if pos >= pts.len() {
            return *pts.last().unwrap();
        }
        let d0 = cum_s[pos - 1];
        let d1 = cum_s[pos];
        let span = (d1 - d0).max(1e-9);
        let t = ((s - d0) / span).clamp(0.0, 1.0);
        lerp_pt(pts[pos - 1], pts[pos], t)
    };
    let mut out = vec![sample_at(s0)];
    for (&d, &p) in cum_s.iter().zip(pts.iter()) {
        if d > s0 + 1e-5 && d < s1 - 1e-5 {
            out.push(p);
        }
    }
    out.push(sample_at(s1));
    out
}

fn slice_plan_way(way: &PlanWay, s0: f64, s1: f64) -> PlanWay {
    let cum_s = polyline_cum_s(&way.points);
    let has_h = way.heights.len() == way.points.len();
    let has_v = way.verge_widths.len() == way.points.len();

    let interp_scalar = |vals: &[f64], s: f64| -> f64 {
        let pos = cum_s.partition_point(|&d| d < s);
        if pos == 0 {
            return vals[0];
        }
        if pos >= vals.len() {
            return *vals.last().unwrap();
        }
        let d0 = cum_s[pos - 1];
        let d1 = cum_s[pos];
        let t = ((s - d0) / (d1 - d0).max(1e-9)).clamp(0.0, 1.0);
        vals[pos - 1] + (vals[pos] - vals[pos - 1]) * t
    };
    let interp_pt = |s: f64| -> PlanPoint {
        let pos = cum_s.partition_point(|&d| d < s);
        if pos == 0 {
            return way.points[0];
        }
        if pos >= way.points.len() {
            return *way.points.last().unwrap();
        }
        let d0 = cum_s[pos - 1];
        let d1 = cum_s[pos];
        let t = ((s - d0) / (d1 - d0).max(1e-9)).clamp(0.0, 1.0);
        lerp_pt(way.points[pos - 1], way.points[pos], t)
    };

    let has_t = way.trim_m.len() == way.points.len();
    let mut trim_m = if has_t { vec![interp_scalar(&way.trim_m, s0)] } else { Vec::new() };
    let mut points = vec![interp_pt(s0)];
    let mut heights = if has_h { vec![interp_scalar(&way.heights, s0)] } else { Vec::new() };
    let mut verge_widths = if has_v {
        vec![interp_scalar(&way.verge_widths, s0)]
    } else {
        Vec::new()
    };

    for (idx, &d) in cum_s.iter().enumerate() {
        if d > s0 + 1e-5 && d < s1 - 1e-5 {
            points.push(way.points[idx]);
            if has_h {
                heights.push(way.heights[idx]);
            }
            if has_v {
                verge_widths.push(way.verge_widths[idx]);
            }
            if has_t {
                trim_m.push(way.trim_m[idx]);
            }
        }
    }
    if has_t {
        trim_m.push(interp_scalar(&way.trim_m, s1));
    }
    points.push(interp_pt(s1));
    if has_h {
        heights.push(interp_scalar(&way.heights, s1));
    }
    if has_v {
        verge_widths.push(interp_scalar(&way.verge_widths, s1));
    }

    PlanWay {
        points,
        heights,
        verge_widths,
        trim_m,
        ..way.clone()
    }
}

/// The borders between two looks: the edges of each look region that run inside the paved
/// width, not along its edge. Meant for one tile's clipped plan: it probes every edge against
/// the paved shapes, which is too slow over a whole network.
pub fn look_borders(plan: &SurfacePlan) -> Vec<Vec<PlanPoint>> {
    let probe = 0.05;
    let in_paved = |p: PlanPoint| {
        [&plan.carriageway, &plan.shoulder, &plan.deck]
            .iter()
            .any(|shapes| shapes.iter().any(|s| shape_contains(s, p)))
    };
    let mut lines: Vec<Vec<PlanPoint>> = Vec::new();
    for (_, shapes) in &plan.looks {
        for ring in shapes.iter().flatten() {
            let n = ring.len();
            let mut run: Vec<PlanPoint> = Vec::new();
            for i in 0..n {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
                let len = (dx * dx + dz * dz).sqrt();
                let inner = len > 1e-6 && {
                    let m = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
                    let (nx, nz) = (-dz / len * probe, dx / len * probe);
                    in_paved([m[0] + nx, m[1] + nz]) && in_paved([m[0] - nx, m[1] - nz])
                };
                if inner {
                    if run.is_empty() {
                        run.push(a);
                    }
                    run.push(b);
                } else if run.len() >= 2 {
                    lines.push(std::mem::take(&mut run));
                } else {
                    run.clear();
                }
            }
            if run.len() >= 2 {
                lines.push(run);
            }
        }
    }
    lines
}

/// The sidewalks of every way: a strip of its width on each side that has one, just outside
/// the paved width. Square ends: a sidewalk stops at the end of its street.
fn sidewalk_union(ways: &[PlanWay]) -> Vec<Shape> {
    side_strips(
        ways,
        |w, side| w.sidewalk_m[side],
        |w, side| w.carriageway_m * 0.5 + w.shoulder_m + w.parking_m[side],
    )
}

/// The strips that run beside `ways`: one per side, `width(way, side)` metres wide, starting
/// `inboard(way, side)` metres from the centreline. `side` is 0 for the left of the direction of
/// travel and 1 for the right, the same as [`PlanWay::sidewalk_m`]. Ends are square, so a strip
/// stops at a junction instead of bulging round into it.
fn side_strips(
    ways: &[PlanWay],
    width: impl Fn(&PlanWay, usize) -> f64,
    inboard: impl Fn(&PlanWay, usize) -> f64,
) -> Vec<Shape> {
    let mut strips: Vec<PlanWay> = Vec::new();
    for way in ways {
        let n = way.points.len();
        if n < 2 {
            continue;
        }
        // `perp()` of the direction of travel points to the right (heading east it points
        // south, +z), the same convention as the cross-section.
        for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
            let w = width(way, side);
            if w <= 0.0 {
                continue;
            }
            // The centreline offset by the middle of the strip, positive to the right.
            let offset = sign * (inboard(way, side) + w * 0.5);
            let points: Vec<PlanPoint> = (0..n)
                .map(|i| {
                    let (a, b) = (
                        way.points[i.saturating_sub(1)],
                        way.points[(i + 1).min(n - 1)],
                    );
                    let (tx, tz) = (b[0] - a[0], b[1] - a[1]);
                    let len = (tx * tx + tz * tz).sqrt().max(1e-9);
                    let p = way.points[i];
                    [p[0] - tz / len * offset, p[1] + tx / len * offset]
                })
                .collect();
            let mut strip = way.clone();
            strip.points = points;
            strip.carriageway_m = w;
            strip.parking_m = [0.0; 2];
            strips.push(strip);
        }
    }
    stroke_union_ends(&strips, |w| w.carriageway_m, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_way_cut_by_the_band_ends_square() {
        let lane = way(&[[0.0, 0.0], [30.0, 0.0], [60.0, 0.0]], 5.0, 0.6, 2.5);
        let mut plan = build_plan(&[lane.clone()], &PlanConfig::default());
        assert!(plan.class_at([62.0, 0.0]).is_some_and(|c| c != SurfaceClass::Verge));
        let cut = crate::band_end::EndCut {
            at: crate::types::Point2::new(60.0, 0.0),
            out: crate::types::Point2::new(1.0, 0.0),
            half_m: 3.1,
        };
        cut_band_ends(&mut plan, &[lane], &[cut]);
        for x in [60.2, 61.0, 62.5] {
            let class = plan.class_at([x, 0.0]);
            assert!(
                !matches!(class, Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder)),
                "paved past the cut at {x}: {class:?}"
            );
        }
        assert_eq!(plan.class_at([59.0, 0.0]), Some(SurfaceClass::Carriageway));
    }

    #[test]
    fn a_trimmed_carriageway_hands_its_edge_to_the_shoulder() {
        let mut lane = way(&[[0.0, 0.0], [20.0, 0.0], [40.0, 0.0]], 4.0, 0.0, 2.0);
        let whole = build_plan(&[lane.clone()], &PlanConfig::default());
        lane.trim_m = vec![0.0, 0.5, 1.0];
        let eased = build_plan(&[lane], &PlanConfig::default());
        let lost = shapes_area(&whole.carriageway) - shapes_area(&eased.carriageway);
        assert!(lost > 30.0 && lost < 50.0, "asphalt lost: {lost}");
        assert!((shapes_area(&eased.shoulder) - lost).abs() < 1.0);
    }

    fn way(points: &[PlanPoint], carriageway: f64, shoulder: f64, verge: f64) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: Vec::new(),
            footpath: false,
            kind: crate::types::HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: carriageway,
            shoulder_m: shoulder,
            verge_m: verge,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    /// A road resampled every 5.5 m along straight runs (as the solved profile comes) has long
    /// runs of exactly collinear vertices. Rounding its corners must give it back whole: the
    /// shrink step once cut such a road in two, and the verge filled the gap.
    #[test]
    fn rounding_keeps_a_densely_resampled_road_whole() {
        // Straight runs of 5.5 m steps with four small bends, on a diagonal, far from the origin.
        let mut pts: Vec<PlanPoint> = vec![[2917.36, -1642.19]];
        let mut heading = 0.6137_f64;
        for i in 0..46 {
            heading += match i {
                5 => 7.25f64.to_radians(),
                19 => (-6.10f64).to_radians(),
                31 => 5.35f64.to_radians(),
                40 => 3.15f64.to_radians(),
                _ => 0.0,
            };
            let last = *pts.last().unwrap();
            pts.push([last[0] + 5.5 * heading.cos(), last[1] + 5.5 * heading.sin()]);
        }
        let shapes = stroke_union(&[way(&pts, 3.6, 0.0, 2.5)], |w| w.carriageway_m);
        let before = shapes_area(&shapes);
        let rounded = round_inner_corners(shapes.clone(), 4.0);
        assert_eq!(rounded.len(), 1, "pieces {:?}", rounded.iter().map(shape_area).collect::<Vec<_>>());
        assert!((shapes_area(&rounded) - before).abs() / before < 0.01);
    }

    /// A street heading east with a sidewalk on its left only: the sidewalk runs along the
    /// north side (left of travel is -z, the opposite of `perp()`), the south side keeps its
    /// verge, and the verge on the north starts past the sidewalk.
    #[test]
    fn the_sidewalk_runs_up_to_a_facade_close_to_it() {
        // Street along z = 0: carriageway 6, shoulder 0.5, sidewalk 2 on both sides, so the
        // sidewalk ends at |z| = 5.5. A house from z = 8 to 18 on one side only.
        let mut street = way(&[[-50.0, 0.0], [50.0, 0.0]], 6.0, 0.5, 3.0);
        street.sidewalk_m = [2.0, 2.0];
        let house: Ring = vec![[-10.0, 8.0], [10.0, 8.0], [10.0, 18.0], [-10.0, 18.0]];
        let mut plan = build_plan(std::slice::from_ref(&street), &PlanConfig::default());
        assert_eq!(plan.class_at([0.0, 7.0]), Some(SurfaceClass::Verge));
        extend_sidewalks_to_facades(&mut plan, std::slice::from_ref(&street), &[house]);
        // Between the sidewalk and the wall: sidewalk now.
        assert_eq!(plan.class_at([0.0, 7.0]), Some(SurfaceClass::Sidewalk));
        assert_eq!(plan.class_at([0.0, 7.9]), Some(SurfaceClass::Sidewalk));
        // Inside the house: nothing new.
        assert_ne!(plan.class_at([0.0, 12.0]), Some(SurfaceClass::Sidewalk));
        // The other side has no house: its verge stays.
        assert_eq!(plan.class_at([0.0, -7.0]), Some(SurfaceClass::Verge));
        // Far along the street, away from the house: verge too.
        assert_eq!(plan.class_at([40.0, 7.0]), Some(SurfaceClass::Verge));
    }

    #[test]
    fn a_house_set_back_from_the_pavement_gets_no_loose_patch_of_slab() {
        let mut street = way(&[[-50.0, 0.0], [50.0, 0.0]], 6.0, 0.5, 8.0);
        street.sidewalk_m = [2.0, 2.0];
        // The pavement ends at |z| = 5.5 and the wall is 5 m past it.
        let house: Ring = vec![[-10.0, 10.5], [10.0, 10.5], [10.0, 18.0], [-10.0, 18.0]];
        let mut plan = build_plan(std::slice::from_ref(&street), &PlanConfig::default());
        extend_sidewalks_to_facades(&mut plan, std::slice::from_ref(&street), &[house]);
        assert_eq!(plan.class_at([0.0, 7.5]), Some(SurfaceClass::Verge));
        assert_eq!(plan.class_at([0.0, 9.3]), Some(SurfaceClass::Verge));
    }

    #[test]
    fn a_sidewalk_lies_on_its_own_side_of_the_street() {
        let mut street = way(&[[-50.0, 0.0], [50.0, 0.0]], 6.0, 0.0, 2.5);
        street.sidewalk_m = [1.8, 0.0];
        let plan = build_plan(&[street], &PlanConfig::default());
        assert_eq!(plan.class_at([0.0, -3.9]), Some(SurfaceClass::Sidewalk));
        assert_eq!(plan.class_at([0.0, 3.9]), Some(SurfaceClass::Verge));
        assert_eq!(plan.class_at([0.0, -5.5]), Some(SurfaceClass::Verge));
        assert_eq!(plan.class_at([0.0, 0.0]), Some(SurfaceClass::Carriageway));
    }

    /// A bridge between two roads: the deck is its own surface with square ends at the
    /// abutments, the roads run right up to it, and beside the deck there is no verge, only the
    /// valley.
    #[test]
    fn a_bridge_is_a_deck_between_two_roads() {
        let mut deck = way(&[[-10.0, 0.0], [10.0, 0.0]], 6.0, 1.0, 2.5);
        deck.bridge = true;
        let plan = build_plan(
            &[
                way(&[[-100.0, 0.0], [-10.0, 0.0]], 6.0, 1.0, 2.5),
                deck,
                way(&[[10.0, 0.0], [100.0, 0.0]], 6.0, 1.0, 2.5),
            ],
            &PlanConfig::default(),
        );
        assert_eq!(plan.class_at([0.0, 0.0]), Some(SurfaceClass::Deck));
        assert_eq!(plan.class_at([0.0, 3.5]), Some(SurfaceClass::Deck), "shoulder width on the deck");
        assert_eq!(plan.class_at([-10.3, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([-9.7, 0.0]), Some(SurfaceClass::Deck));
        assert_eq!(plan.class_at([0.0, 6.0]), None, "beside the deck is the valley");
        assert_eq!(plan.class_at([-8.0, 6.0]), None, "the approach verge stops at the abutment");
        assert_eq!(plan.class_at([-20.0, 6.0]), Some(SurfaceClass::Verge));
    }

    /// A small roundabout keeps its island: carriageway, then the inner shoulder and verge, and
    /// open ground in the middle, even though the island is narrower than the kerb rounding.
    #[test]
    fn a_small_roundabout_keeps_its_island() {
        let ring: Vec<PlanPoint> = (0..=64)
            .map(|i| {
                let a = i as f64 / 64.0 * std::f64::consts::TAU;
                [10.0 * a.cos(), 10.0 * a.sin()]
            })
            .collect();
        let plan = build_plan(&[way(&ring, 6.0, 1.0, 2.5)], &PlanConfig::default());
        assert_eq!(plan.class_at([10.0, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([0.0, 6.5]), Some(SurfaceClass::Shoulder));
        assert_eq!(plan.class_at([0.0, 5.0]), Some(SurfaceClass::Verge));
        assert_eq!(plan.class_at([0.0, 0.0]), None, "the middle of the island is ground");
        // And it counts as a traffic island (no trees there).
        let islands = plan.traffic_islands(2500.0);
        assert_eq!(islands.len(), 1);
        assert!(SurfacePlan::in_islands(&islands, [0.0, 0.0]));
        assert!(!SurfacePlan::in_islands(&islands, [0.0, 30.0]));
    }

    /// A footway crossing a road: it never joins the carriageway, it runs over the verge, and it
    /// gets no verge of its own.
    #[test]
    fn a_footway_stays_out_of_the_carriageway_and_over_the_verge() {
        let mut foot = way(&[[0.0, -40.0], [0.0, 40.0]], 2.0, 0.0, 0.0);
        foot.footpath = true;
        let plan = build_plan(
            &[way(&[[-60.0, 0.0], [60.0, 0.0]], 6.0, 0.0, 3.0), foot],
            &PlanConfig::default(),
        );
        assert_eq!(plan.class_at([0.0, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([0.0, 4.5]), Some(SurfaceClass::Path));
        assert_eq!(plan.class_at([0.0, 20.0]), Some(SurfaceClass::Path));
        assert_eq!(plan.class_at([2.5, 20.0]), None);
        // The carriageway did not grow a kerb towards the path.
        assert_eq!(plan.class_at([1.5, 3.4]), Some(SurfaceClass::Verge));
    }

    #[test]
    fn a_straight_way_gives_three_bands_of_the_right_area() {
        let plan = build_plan(
            &[way(&[[0.0, 0.0], [100.0, 0.0]], 6.0, 1.0, 3.0)],
            &PlanConfig {
                junction_radius_m: 0.0,
                ..Default::default()
            },
        );
        // Round caps add a half disc at each end; the straight part dominates.
        let carriageway = shapes_area(&plan.carriageway);
        assert!((carriageway - (600.0 + std::f64::consts::PI * 9.0)).abs() < 3.0, "carriageway {carriageway}");
        let shoulder = shapes_area(&plan.shoulder);
        let paved = 800.0 + std::f64::consts::PI * 16.0;
        assert!((shoulder - (paved - 600.0 - std::f64::consts::PI * 9.0)).abs() < 4.0, "shoulder {shoulder}");
        assert_eq!(plan.class_at([50.0, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([50.0, 3.5]), Some(SurfaceClass::Shoulder));
        assert_eq!(plan.class_at([50.0, -6.0]), Some(SurfaceClass::Verge));
        assert_eq!(plan.class_at([50.0, 9.0]), None);
    }

    /// The bands of a T junction never overlap: the sum of their areas equals the area of the
    /// outermost outline, and every probe point belongs to one band at most.
    #[test]
    fn the_bands_of_a_t_junction_do_not_overlap() {
        let ways = [
            way(&[[-100.0, 0.0], [100.0, 0.0]], 7.0, 1.0, 4.0),
            way(&[[0.0, 0.0], [0.0, 80.0]], 5.0, 0.5, 3.0),
        ];
        let config = PlanConfig::default();
        let plan = build_plan(&ways, &config);
        let outer = stroke_union(&ways, |w| w.carriageway_m + 2.0 * (w.shoulder_m + w.verge_m));
        let total = shapes_area(&plan.carriageway) + shapes_area(&plan.shoulder) + shapes_area(&plan.verge);
        let outer_area = shapes_area(&outer);
        assert!(
            (total - outer_area).abs() / outer_area < 0.01,
            "bands {total:.1} m2 vs outline {outer_area:.1} m2"
        );
        // The junction is one carriageway: the two ways merged into a single shape.
        assert_eq!(plan.carriageway.len(), 1, "carriageway shapes: {}", plan.carriageway.len());
        // The centre of the junction is carriageway; the corner just off it too, thanks to the
        // kerb radius (a sharp corner would leave it to the shoulder).
        assert_eq!(plan.class_at([0.0, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([3.0, 4.2]), Some(SurfaceClass::Carriageway));
    }

    /// Two ways crossing: one carriageway shape, and the corners between the arms are rounded.
    #[test]
    fn a_crossing_merges_into_one_carriageway_with_rounded_corners() {
        let ways = [
            way(&[[-60.0, 0.0], [60.0, 0.0]], 6.0, 0.0, 3.0),
            way(&[[0.0, -60.0], [0.0, 60.0]], 6.0, 0.0, 3.0),
        ];
        let sharp = build_plan(
            &ways,
            &PlanConfig {
                junction_radius_m: 0.0,
                ..Default::default()
            },
        );
        let rounded = build_plan(&ways, &PlanConfig::default());
        assert_eq!(rounded.carriageway.len(), 1);
        // Rounding the four inner corners adds area: 4 × (r² − πr²/4) with r = 4.
        let added = shapes_area(&rounded.carriageway) - shapes_area(&sharp.carriageway);
        let expected = 4.0 * (16.0 - std::f64::consts::PI * 4.0);
        assert!((added - expected).abs() < 2.0, "rounding added {added:.2} m2, expected {expected:.2}");
        // No shoulder: the verge starts at the carriageway edge.
        assert!(rounded.shoulder.is_empty());
        assert_eq!(rounded.class_at([30.0, 4.5]), Some(SurfaceClass::Verge));
    }

    #[test]
    fn tone_cut_between_two_looks_is_perpendicular_to_the_road() {
        let mut a = way(&[[0.0, 0.0], [100.0, 0.0]], 6.0, 1.0, 2.5);
        a.material = crate::types::MeshMaterial::AsphaltTone(0);
        a.on_route = true;
        let mut b = way(&[[100.0, 0.0], [200.0, 0.0]], 6.0, 1.0, 2.5);
        b.material = crate::types::MeshMaterial::AsphaltTone(3);
        b.on_route = true;
        let plan = build_plan(&[a, b], &PlanConfig::default());
        let borders = look_borders(&plan);
        assert!(!borders.is_empty(), "expected look border between tones");
        for line in &borders {
            for pt in line {
                assert!(
                    (pt[0] - 100.0).abs() < 0.05,
                    "tone cut must be perpendicular at x = 100, got {:?}",
                    pt
                );
            }
        }
    }

    #[test]
    fn junction_never_changes_tone_and_60m_patch_merges_with_neighbours() {
        // Main route from x = 0..500 in three ways meeting a branch at x = 250.
        // The middle 60 m stretch [220..280] would measure tone 3, right across the junction at
        // x = 250, and must merge into tone 1 so neither the 60 m patch nor the junction splits.
        let mut w1 = way(&[[0.0, 0.0], [250.0, 0.0]], 6.0, 1.0, 2.5);
        w1.on_route = true;
        let mut w2 = way(&[[250.0, 0.0], [500.0, 0.0]], 6.0, 1.0, 2.5);
        w2.on_route = true;
        // Side branch at x = 250 (short 50 m stub that measures tone 4).
        let branch = way(&[[250.0, 0.0], [250.0, 50.0]], 5.0, 0.0, 2.5);

        let mut ways = vec![w1, w2, branch];
        let report = assign_asphalt_tones(&mut ways, |pts, _| {
            let mid_x = 0.5 * (pts[0][0] + pts.last().unwrap()[0]);
            let mid_z = 0.5 * (pts[0][1] + pts.last().unwrap()[1]);
            if mid_z > 5.0 {
                Some(4)
            } else if (220.0..=280.0).contains(&mid_x) {
                Some(3)
            } else {
                Some(1)
            }
        });
        assert!(report.stretch_counts[1] > 0 && report.stretch_counts[3] > 0);
        // Every piece (including the 50 m branch and the junction at x = 250) stays tone 1.
        for w in &ways {
            assert_eq!(w.material, crate::types::MeshMaterial::AsphaltTone(1));
        }

        // Now test a tone change that occurs *near* a junction (at x = 252): the cut must be
        // pushed at least ASPHALT_JUNCTION_GUARD_M outside the junction at x = 250.
        let mut r1 = way(&[[0.0, 0.0], [250.0, 0.0]], 6.0, 1.0, 2.5);
        r1.on_route = true;
        let mut r2 = way(&[[250.0, 0.0], [500.0, 0.0]], 6.0, 1.0, 2.5);
        r2.on_route = true;
        let b2 = way(&[[250.0, 0.0], [250.0, 120.0]], 5.0, 0.0, 2.5);
        let mut ways2 = vec![r1, r2, b2];
        assign_asphalt_tones(&mut ways2, |pts, _| {
            let mid_x = 0.5 * (pts[0][0] + pts.last().unwrap()[0]);
            let mid_z = 0.5 * (pts[0][1] + pts.last().unwrap()[1]);
            if mid_z > 5.0 {
                Some(4)
            } else if mid_x < 252.0 {
                Some(0)
            } else {
                Some(2)
            }
        });
        let plan = build_plan(&ways2, &PlanConfig::default());
        // Within 12 m of the junction centre (250, 0), every route point must share one tone.
        let t_left = plan.look_at([240.0, 0.0]);
        let t_center = plan.look_at([250.0, 0.0]);
        let t_right = plan.look_at([260.0, 0.0]);
        assert!(t_center.is_some());
        assert_eq!(t_left, t_center);
        assert_eq!(t_right, t_center);
    }

    /// A driven gravel track that crosses a road: the crossing is the road's asphalt, and the
    /// gravel stops at its edge.
    #[test]
    fn the_asphalt_of_a_road_rules_over_the_track_that_crosses_it() {
        let mut track = way(&[[-60.0, 0.0], [60.0, 0.0]], 6.0, 0.0, 2.0);
        track.material = crate::types::MeshMaterial::Gravel;
        track.on_route = true;
        let road = way(&[[0.0, -40.0], [0.0, 40.0]], 6.0, 0.0, 2.0);
        let plan = build_plan(&[track, road], &PlanConfig::default());
        assert_eq!(plan.look_at([0.0, 0.0]), Some(crate::types::MeshMaterial::Asphalt));
        assert_eq!(plan.look_at([20.0, 0.0]), Some(crate::types::MeshMaterial::Gravel));
    }

    /// A car park beside a street is taken out of the verge and kept as its own band, so the core
    /// has a border to triangulate the ground against instead of meshing over it.
    #[test]
    fn a_car_park_is_cut_out_of_the_verge_and_becomes_a_band_of_its_own() {
        let ways = [way(&[[-60.0, 0.0], [60.0, 0.0]], 6.0, 0.5, 8.0)];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        // A 20 m by 12 m park just outside the shoulder, south of the street.
        let park: Shape = vec![vec![
            [10.0, 4.0],
            [30.0, 4.0],
            [30.0, 16.0],
            [10.0, 16.0],
            [10.0, 4.0],
        ]];
        assert_eq!(plan.class_at([20.0, 10.0]), Some(SurfaceClass::Verge));
        let verge_before = shapes_area(&plan.verge);
        cut_paved_areas(&mut plan, vec![park]);

        assert_eq!(plan.class_at([20.0, 10.0]), Some(SurfaceClass::Paving));
        assert!(plan.class_at([0.0, 0.0]) == Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([0.0, 3.2]), Some(SurfaceClass::Shoulder));
        assert_eq!(plan.class_at([0.0, 6.0]), Some(SurfaceClass::Verge));
        assert!(shapes_area(&plan.verge) < verge_before - 100.0);
        assert!((shapes_area(&plan.paving) - 240.0).abs() < 1.0);
        // The asphalt still wins where the two would overlap.
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let over: Shape = vec![vec![
            [-10.0, -10.0],
            [10.0, -10.0],
            [10.0, 10.0],
            [-10.0, 10.0],
            [-10.0, -10.0],
        ]];
        cut_paved_areas(&mut plan, vec![over]);
        assert_eq!(plan.class_at([0.0, 0.0]), Some(SurfaceClass::Carriageway));
        assert_eq!(plan.class_at([0.0, 8.0]), Some(SurfaceClass::Paving));
    }
}
