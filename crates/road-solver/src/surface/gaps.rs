// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! What goes between the ways of the plan: which gaps are asphalt and which are not.
//!
//! The mouth of a junction needs its corners rounded, and the usual way of doing that, a closing
//! of the outline (grow, then shrink by the kerb radius), fills *every* gap narrower than twice
//! the radius with it. Two streets that run a few metres apart became one sheet of asphalt, and
//! where they stand at different heights the sheet was a ramp between them that no real road has.
//!
//! Here each piece the closing adds is judged on its own. The corner of a mouth is compact: its
//! area is a small multiple of the radius squared. The gap between two streets that part at a
//! narrow angle, or that never meet, is a long strip, and it is only rounded with a smaller
//! radius: the nose of the island between them. A piece whose sides stand at different heights is
//! never filled past a crack.
//!
//! The hole left between two carriageways at the same height is an island, and it is flat: see
//! [`narrow_islands`]. A crumb of one, too small to be anything, is asphalt.

use std::collections::{BTreeMap, BTreeSet};

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::style::{LineJoin, OutlineStyle};

use super::plan::{arc_step, drop_collinear, ring_area, shape_area, PlanPoint, PlanWay, Ring, Shape};
use crate::square::Squared;

/// One step of the rounding: the radius it closes with, as a part of the kerb radius, and the
/// largest piece it may add, in squares of that radius.
struct Rung {
    radius: f64,
    max_area: f64,
}

/// From the full kerb to a crack. A corner of angle `a` adds `cot(a/2) - (pi - a)/2` squares of
/// the radius whatever the radius is: 0.2 at a right angle, 0.7 at sixty degrees, 2.4 at thirty.
/// The third rung is the nose of the island between two streets that part at a narrow angle, and
/// it takes no strip longer than a mouth. The last one closes the cracks no surface fits in.
const RUNGS: [Rung; 4] = [
    Rung { radius: 1.0, max_area: 1.1 },
    Rung { radius: 0.5, max_area: 2.6 },
    Rung { radius: 0.19, max_area: 30.0 },
    Rung { radius: 0.06, max_area: f64::INFINITY },
];

/// Two edges further apart in height than this do not share a piece of asphalt (m).
const SAME_LEVEL_M: f64 = 1.0;
/// A piece smaller than this is the error of the arcs, not a corner (m2).
const CRUMB_M2: f64 = 0.03;
/// A hole smaller than this and narrower than twice [`LEFTOVER_HALF_M`] is no island (m2).
const LEFTOVER_M2: f64 = 12.0;
const LEFTOVER_HALF_M: f64 = 0.8;
/// An island narrower than twice this is a paved one, all kerb (m).
const ISLAND_HALF_M: f64 = 2.2;
/// How far from the edge of a way a point still counts as beside it (m).
const BESIDE_M: f64 = 8.0;

/// The heights of the ways, for asking how level the surroundings of a gap are.
pub(super) struct Levels<'a> {
    ways: &'a [PlanWay],
    cells: BTreeMap<(i64, i64), Vec<(u32, u32)>>,
}

impl<'a> Levels<'a> {
    const CELL_M: f64 = 16.0;

    pub(super) fn new(ways: &'a [PlanWay]) -> Self {
        let cell = |v: f64| (v / Self::CELL_M).floor() as i64;
        let mut cells: BTreeMap<(i64, i64), Vec<(u32, u32)>> = BTreeMap::new();
        for (w, way) in ways.iter().enumerate() {
            if way.footpath || way.heights.len() != way.points.len() {
                continue;
            }
            let reach = way.paved_half(0).max(way.paved_half(1)) + BESIDE_M;
            for (i, s) in way.points.windows(2).enumerate() {
                let range = |k: usize| {
                    cell(s[0][k].min(s[1][k]) - reach)..=cell(s[0][k].max(s[1][k]) + reach)
                };
                for cx in range(0) {
                    for cz in range(1) {
                        cells.entry((cx, cz)).or_default().push((w as u32, i as u32));
                    }
                }
            }
        }
        Self { ways, cells }
    }

    /// Height difference between the roads whose edge is within `reach` of `p`.
    fn spread_at(&self, p: PlanPoint, reach: f64) -> f64 {
        let key = ((p[0] / Self::CELL_M).floor() as i64, (p[1] / Self::CELL_M).floor() as i64);
        // The nearest point of each way: a long way passes the cell with many segments.
        let mut near: BTreeMap<u32, (f64, f64)> = BTreeMap::new();
        for &(w, i) in self.cells.get(&key).into_iter().flatten() {
            let (way, i) = (&self.ways[w as usize], i as usize);
            let (a, b) = (way.points[i], way.points[i + 1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz)
                / (dx.squared() + dz.squared()).max(1e-12))
            .clamp(0.0, 1.0);
            let d = (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dz * t);
            let h = way.heights[i] + (way.heights[i + 1] - way.heights[i]) * t;
            let best = near.entry(w).or_insert((d, h));
            if d < best.0 {
                *best = (d, h);
            }
        }
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        for (w, (d, h)) in near {
            let way = &self.ways[w as usize];
            if d - way.paved_half(0).max(way.paved_half(1)) <= reach {
                low = low.min(h);
                high = high.max(h);
            }
        }
        (high - low).max(0.0)
    }

    /// Whether the roads on both sides of a gap stand at one height all along it.
    pub(super) fn is_level(&self, ring: &[PlanPoint], reach: f64) -> bool {
        ring.iter().all(|&p| self.spread_at(p, reach) <= SAME_LEVEL_M)
    }
}

pub(super) fn outline(shapes: Vec<Shape>, by: f64) -> Vec<Shape> {
    let style = OutlineStyle::new(by).line_join(LineJoin::Round(arc_step(by.abs())));
    drop_collinear(shapes).outline(&style)
}

/// Whether nothing of `ring` is further than `half` from its border.
fn is_narrow(ring: &Ring, half: f64) -> bool {
    let mut ring = ring.clone();
    if ring_area(&ring) < 0.0 {
        ring.reverse();
    }
    outline(vec![vec![ring]], -half).iter().map(shape_area).sum::<f64>() < 0.05
}

/// Fills the crumbs of islands: holes with no room for anything, with asphalt at one height round
/// them. Their outlines go to `seams`.
fn fill_leftovers(shapes: &mut [Shape], levels: &Levels, seams: &mut Vec<Ring>) {
    for shape in shapes {
        let mut first = true;
        shape.retain(|ring| {
            let outer = std::mem::take(&mut first);
            let area = ring_area(ring).abs();
            if outer || area > LEFTOVER_M2 {
                return true;
            }
            // The hairline two outlines that share an edge can leave between them.
            if area < CRUMB_M2 {
                return false;
            }
            if !is_narrow(ring, LEFTOVER_HALF_M) || !levels.is_level(ring, 2.0 * LEFTOVER_HALF_M) {
                return true;
            }
            let mut line = ring.clone();
            line.extend(ring.first().copied());
            seams.push(line);
            false
        });
    }
}

/// Rounds the corners of the mouths of `shapes` with kerbs of radius `r`, and leaves the gaps
/// between neighbouring streets open.
///
/// `seams` takes the outline of each crumb that was paved, closed. They are edges of the ways round
/// it, and the mesh has to keep them: a triangle that spans one tilts the lane beside it.
pub(super) fn round_mouths(
    shapes: Vec<Shape>,
    r: f64,
    levels: &Levels,
    seams: &mut Vec<Ring>,
) -> Vec<Shape> {
    if r <= 0.0 || shapes.is_empty() {
        return shapes;
    }
    let mut current = shapes;
    fill_leftovers(&mut current, levels, seams);
    for (k, rung) in RUNGS.iter().enumerate() {
        let radius = r * rung.radius;
        let crack = k + 1 == RUNGS.len();
        // The holes the closing may round but not swallow.
        let holes: BTreeSet<i64> = current
            .iter()
            .flat_map(|s| s.iter().skip(1))
            .map(|h| (ring_area(h).abs() * 100.0).round() as i64)
            .collect();
        let swallows = |piece: &Shape| {
            let area = (shape_area(piece) * 100.0).round() as i64;
            holes.range(area - 2..=area + area / 50 + 2).next().is_some()
        };
        let closed = outline(outline(current.clone(), radius), -radius);
        let added = closed.overlay(&current, OverlayRule::Difference, FillRule::NonZero);
        // A smaller radius also shaves the flats of the arc a larger one has just drawn: that is
        // no corner, and it only moves the kerb and doubles its points.
        let crumb = if k == 0 { CRUMB_M2 } else { CRUMB_M2.max(0.1 * radius.squared()) };
        let mouths: Vec<Shape> = added
            .into_iter()
            .filter(|piece| {
                let area = shape_area(piece);
                area >= crumb
                    && (crack
                        || area <= rung.max_area * radius.squared()
                            && !swallows(piece)
                            && piece.first().is_some_and(|o| levels.is_level(o, 2.0 * radius)))
            })
            .collect();
        if !mouths.is_empty() {
            current = current.overlay(&mouths, OverlayRule::Union, FillRule::NonZero);
        }
    }
    fill_leftovers(&mut current, levels, seams);
    // The points a resampled way leaves along a straight edge would only add rows to the mesh.
    drop_collinear(current)
}

/// The holes of the paving `paved` that are islands between two carriageways at one height: too
/// narrow for earth to be anything but a ditch between them. A real one is a kerb with a flat
/// paved top.
pub(super) fn narrow_islands(paved: &[Shape], levels: &Levels) -> Vec<Shape> {
    paved
        .iter()
        .flat_map(|shape| shape.iter().skip(1))
        .filter(|hole| is_narrow(hole, ISLAND_HALF_M) && levels.is_level(hole, 2.0 * ISLAND_HALF_M))
        .map(|hole| {
            let mut ring = hole.clone();
            if ring_area(&ring) < 0.0 {
                ring.reverse();
            }
            vec![ring]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, PlanConfig, SurfaceClass};
    use super::*;

    fn street(points: &[PlanPoint], heights: &[f64]) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: heights.to_vec(),
            footpath: false,
            kind: crate::types::HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    fn class(ways: &[PlanWay], p: PlanPoint) -> Option<SurfaceClass> {
        build_plan(ways, &PlanConfig::default()).class_at(p)
    }

    /// Two streets side by side with four metres between their edges, that never meet.
    #[test]
    fn two_streets_side_by_side_keep_the_ground_between_them() {
        let ways = [
            street(&[[0.0, 0.0], [80.0, 0.0]], &[10.0, 10.0]),
            street(&[[0.0, 10.0], [80.0, 10.0]], &[10.0, 10.0]),
        ];
        assert_eq!(class(&ways, [40.0, 5.0]), Some(SurfaceClass::Verge));
        assert_eq!(class(&ways, [40.0, 2.5]), Some(SurfaceClass::Carriageway));
        assert_eq!(class(&ways, [40.0, 7.5]), Some(SurfaceClass::Carriageway));
    }

    /// A side street that leaves the main one at a narrow angle and goes down: asphalt at the
    /// mouth, and none between the two once they have parted.
    #[test]
    fn the_wedge_between_two_streets_that_part_is_not_asphalt() {
        let main = street(&[[-60.0, 0.0], [0.0, 0.0], [60.0, 0.0]], &[10.0, 10.0, 10.0]);
        let side = street(&[[0.0, 0.0], [60.0, 24.0]], &[10.0, 4.0]);
        let ways = [main, side];
        assert_eq!(class(&ways, [10.0, 2.0]), Some(SurfaceClass::Carriageway));
        // Three metres and a half between the edges here.
        assert_eq!(class(&ways, [25.0, 4.9]), Some(SurfaceClass::Verge));
    }

    /// The corner of a plain T keeps the full kerb, unless the side street stands at another
    /// height there.
    #[test]
    fn a_square_corner_keeps_its_kerb_only_at_one_height() {
        let main = street(&[[-60.0, 0.0], [0.0, 0.0], [60.0, 0.0]], &[10.0, 10.0, 10.0]);
        let level = street(&[[0.0, 0.0], [0.0, 60.0]], &[10.0, 11.0]);
        let cliff = street(&[[0.0, 0.0], [0.0, 5.0], [0.0, 60.0]], &[10.0, 14.0, 20.0]);
        let corner = [3.9, 3.9];
        assert_eq!(class(&[main.clone(), level], corner), Some(SurfaceClass::Carriageway));
        assert_eq!(class(&[main, cliff], corner), Some(SurfaceClass::Verge));
    }

    /// A lane that runs beside the road and joins it at both ends leaves a long narrow hole: an
    /// island. When the hole is a crumb it is asphalt, and when the lane is lower it is a bank.
    #[test]
    fn a_narrow_hole_at_grade_is_an_island_and_a_crumb_is_asphalt() {
        let lane = |off: f64, low: f64| {
            [
                street(&[[-40.0, 0.0], [0.0, 0.0], [60.0, 0.0], [100.0, 0.0]], &[10.0; 4]),
                street(
                    &[[0.0, 0.0], [15.0, off], [45.0, off], [60.0, 0.0]],
                    &[10.0, 10.0 - low, 10.0 - low, 10.0],
                ),
            ]
        };
        assert_eq!(class(&lane(8.5, 0.0), [30.0, 4.2]), Some(SurfaceClass::Sidewalk));
        assert_eq!(class(&lane(8.5, 3.0), [30.0, 4.2]), Some(SurfaceClass::Verge));
        // Three streets in a triangle, with some two square metres left in the middle.
        let ways = [
            street(&[[-40.0, 0.0], [0.0, 0.0], [12.6, 0.0], [50.0, 0.0]], &[10.0; 4]),
            street(&[[0.0, 0.0], [6.3, 10.91], [12.6, 0.0]], &[10.0; 3]),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        assert!(plan.carriageway.iter().all(|s| s.len() == 1), "a hole left in the junction");
        assert_eq!(plan.seams.len(), 1, "the edges of the streets are lost to the mesh");
    }
}
