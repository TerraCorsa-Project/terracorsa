// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The narrow strips the plan leaves between two pavings that run side by side.
//!
//! A car park drawn a metre away from its street, or a service road along the main one, left a
//! ribbon of earth or of paving slabs between two sheets of asphalt. In the street there is no such
//! ribbon: where the two stand at one height the asphalt goes on from one to the other. Where they
//! do not, the strip stays ground and is the bank between them.
//!
//! The holes that are traffic islands are not touched here (see [`super::gaps`]).

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;

use super::gaps::outline;
use super::plan::{
    difference, drop_slivers, ring_area, shape_area, shape_box, union, PlanPoint, PlanWay, Shape,
    ShapeIndex, SurfacePlan, FACADE_REACH_M,
};
use super::street_levels::StreetLevels;
use crate::paved_areas::PavedAreaPlan;
use crate::types::HighwayKind;

/// Half of the widest strip that is still asphalt (m).
const HALF_M: f64 = 1.6;
/// Two sides further apart in height than this are two levels (m).
const LEVEL_M: f64 = 0.35;
/// A piece smaller than this is an error of the arcs (m2).
const CRUMB_M2: f64 = 0.3;
/// A hole beside a slab smaller than this is no island (m2).
const LEFTOVER_M2: f64 = 12.0;
/// The largest hole of the asphalt that is a traffic island (m2).
const ISLAND_M2: f64 = 400.0;
/// How near a point has to be to a pavement to be on its border (m).
const TOUCH_M: f64 = 0.06;
/// Side of the pieces a strip is judged in (m): a street that parts in height from its neighbour
/// keeps the asphalt up to there.
const PIECE_M: f64 = 2.0;
/// Spacing of the rows of vertices a slab gets inside (m), how far they stay from its border, and
/// the shortest one worth a row.
const ROW_M: f64 = 4.0;
const ROW_INSET_M: f64 = 0.8;

/// Paves the level strips between the streets, and between them and the slabs of `paving`.
///
/// Call it once the slabs are cut into the plan ([`super::plan::cut_paved_areas`]) and at their
/// height ([`PavedAreaPlan::level_with_streets`]).
pub fn pave_between(plan: &mut SurfacePlan, ways: &[PlanWay], paving: Option<&PavedAreaPlan>) {
    let asphalt = union(plan.carriageway.clone(), &plan.shoulder);
    if asphalt.is_empty() {
        return;
    }
    let islands = small_holes(&asphalt, ISLAND_M2);
    let paved = union(asphalt, &plan.paving);
    let closed = outline(outline(paved.clone(), HALF_M), -HALF_M);
    let taken = union(paved, &plan.deck);
    let strips = drop_slivers(difference(&closed, &taken), CRUMB_M2);
    let streets = StreetLevels::new(ways);
    let on_slab = |p: PlanPoint| paving.and_then(|s| s.surface_at(p[0], p[1], 0.1)).is_some();
    let (by_slab, by_street): (Vec<Shape>, Vec<Shape>) = strips
        .into_iter()
        .partition(|strip| strip.iter().flatten().any(|&p| on_slab(p)));

    let level = |shapes: Vec<Shape>, slabs: Option<&PavedAreaPlan>| -> Vec<Shape> {
        shapes
            .into_iter()
            .flat_map(|shape| level_part(shape, &|p| is_level(p, &streets, slabs)))
            .collect()
    };
    // The sidewalk of a street in front of a car park is a real one, and it stays.
    let by_slab = level(drop_slivers(difference(&by_slab, &plan.sidewalk), CRUMB_M2), paving);
    let by_street = level(drop_slivers(difference(&by_street, &islands), CRUMB_M2), None);
    // What is left as a crumb of earth between the two, too small to be anything.
    let by_slab = {
        let whole = union(union(taken, &by_slab), &by_street);
        let crumbs: Vec<Shape> = small_holes(&whole, LEFTOVER_M2)
            .into_iter()
            .filter(|hole| hole[0].iter().any(|&p| on_slab(p)))
            .filter(|hole| hole[0].iter().all(|&p| is_level(p, &streets, paving)))
            .collect();
        union(by_slab, &crumbs)
    };
    if by_slab.is_empty() && by_street.is_empty() {
        return;
    }
    let added = union(by_slab.clone(), &by_street);
    for band in [&mut plan.sidewalk, &mut plan.verge, &mut plan.path] {
        *band = drop_slivers(difference(band, &added), CRUMB_M2);
    }
    plan.paving = union(std::mem::take(&mut plan.paving), &by_slab);
    plan.carriageway = union(std::mem::take(&mut plan.carriageway), &by_street);
}

/// Takes the pavement of a street over the slivers of earth left between it, the asphalt and the
/// strip that already runs to the walls of the houses: too narrow for a yard, they were ribbons and
/// darts of bare ground in the middle of the paving of a town.
///
/// Call it after [`pave_between`].
pub fn close_pavement_slivers(plan: &mut SurfacePlan, ways: &[PlanWay]) {
    if plan.sidewalk.is_empty() {
        return;
    }
    let asphalt = union(union(plan.carriageway.clone(), &plan.shoulder), &plan.paving);
    let islands = small_holes(&asphalt, ISLAND_M2);
    let paved = union(union(asphalt, &plan.deck), &plan.sidewalk);
    let closed = outline(outline(paved.clone(), HALF_M), -HALF_M);
    let mut slivers = difference(&difference(&closed, &paved), &islands);
    slivers.extend(difference(&small_holes(&union(paved, &slivers), LEFTOVER_M2), &islands));
    let streets = StreetLevels::new(ways);
    let walks = ShapeIndex::new(&plan.sidewalk);
    let by_a_walk = |p: PlanPoint| {
        [[TOUCH_M, 0.0], [-TOUCH_M, 0.0], [0.0, TOUCH_M], [0.0, -TOUCH_M]]
            .iter()
            .any(|d| walks.any_contains(&plan.sidewalk, [p[0] + d[0], p[1] + d[1]]))
    };
    let level = |p: PlanPoint| {
        let beside = streets.beside(p, FACADE_REACH_M);
        let heights = || beside.iter().map(|b| b.height);
        let low = heights().fold(f64::INFINITY, f64::min);
        !beside.is_empty() && heights().fold(f64::NEG_INFINITY, f64::max) - low <= LEVEL_M
    };
    let slivers: Vec<Shape> = drop_slivers(slivers, CRUMB_M2)
        .into_iter()
        .filter(|s| s.iter().flatten().any(|&p| by_a_walk(p)))
        .filter(|s| s.iter().flatten().all(|&p| level(p)))
        .collect();
    if slivers.is_empty() {
        return;
    }
    for band in [&mut plan.verge, &mut plan.path] {
        *band = drop_slivers(difference(band, &slivers), CRUMB_M2);
    }
    plan.sidewalk = union(std::mem::take(&mut plan.sidewalk), &slivers);
}

/// The holes of `shapes` smaller than `area_m2`, as shapes of their own.
fn small_holes(shapes: &[Shape], area_m2: f64) -> Vec<Shape> {
    shapes
        .iter()
        .flat_map(|shape| shape.iter().skip(1))
        .filter(|hole| ring_area(hole).abs() < area_m2)
        .map(|hole| vec![hole.iter().rev().copied().collect()])
        .collect()
}

/// Whether what stands on the sides of a strip at `p` is at one height, and is not the two
/// carriageways of a road with a median.
fn is_level(p: PlanPoint, streets: &StreetLevels, slabs: Option<&PavedAreaPlan>) -> bool {
    let beside = streets.beside(p, 2.0 * HALF_M);
    let slab = slabs.and_then(|s| s.surface_at(p[0], p[1], 2.0 * HALF_M)).map(|(y, _)| y);
    let heights = || beside.iter().map(|b| b.height).chain(slab);
    let low = heights().fold(f64::INFINITY, f64::min);
    let high = heights().fold(f64::NEG_INFINITY, f64::max);
    let median = slab.is_none()
        && beside.iter().all(|b| {
            let way = streets.way(b);
            way.oneway || way.kind == HighwayKind::Motorway
        });
    beside.len() + usize::from(slab.is_some()) >= 2 && !median && high - low <= LEVEL_M
}

/// The part of `shape` whose cells of [`PIECE_M`] are level: all of it as it came, or cut.
fn level_part(shape: Shape, level: &dyn Fn(PlanPoint) -> bool) -> Vec<Shape> {
    let b = shape_box(&shape);
    let cells = |lo: f64, hi: f64| (lo / PIECE_M).floor() as i64..=(hi / PIECE_M).floor() as i64;
    let mut keep: Vec<Shape> = Vec::new();
    let mut whole = true;
    for i in cells(b[0], b[2]) {
        for k in cells(b[1], b[3]) {
            let (x, z) = (i as f64 * PIECE_M, k as f64 * PIECE_M);
            let cell: Shape =
                vec![vec![[x, z], [x + PIECE_M, z], [x + PIECE_M, z + PIECE_M], [x, z + PIECE_M]]];
            let piece =
                vec![shape.clone()].overlay(&vec![cell], OverlayRule::Intersect, FillRule::NonZero);
            let Some(ring) = piece.first().and_then(|s| s.first()) else { continue };
            // A point of the strip and not of the cell: the middle of the piece.
            let n = ring.len() as f64;
            let at = ring.iter().fold([0.0; 2], |s, p| [s[0] + p[0] / n, s[1] + p[1] / n]);
            if level(at) {
                keep.extend(piece);
            } else {
                whole = false;
            }
        }
    }
    if whole {
        return vec![shape];
    }
    let joined = keep.split_first().map_or_else(Vec::new, |(first, rest)| {
        union(vec![first.clone()], rest)
    });
    joined.into_iter().filter(|s| shape_area(s) >= CRUMB_M2).collect()
}

/// Adds rows of vertices inside the slabs, so that the mesh follows a slab that leans or bends
/// instead of stretching one triangle from border to border.
pub fn add_slab_rows(plan: &mut SurfacePlan) {
    let index = ShapeIndex::new(&plan.paving);
    let mut rows = Vec::new();
    for (s, shape) in plan.paving.iter().enumerate() {
        let b = index.shape_box(s);
        let mut x = (b[0] / ROW_M).ceil() * ROW_M;
        while x < b[2] {
            let mut cuts: Vec<f64> = shape
                .iter()
                .flat_map(|ring| (0..ring.len()).map(move |i| (ring[i], ring[(i + 1) % ring.len()])))
                .filter(|(a, b)| (a[0] > x) != (b[0] > x))
                .map(|(a, b)| a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]))
                .collect();
            cuts.sort_by(f64::total_cmp);
            for span in cuts.chunks_exact(2) {
                let (from, to) = (span[0] + ROW_INSET_M, span[1] - ROW_INSET_M);
                if to - from < ROW_INSET_M {
                    continue;
                }
                let n = ((to - from) / ROW_M).ceil().max(1.0) as usize;
                rows.push((0..=n).map(|k| [x, from + (to - from) * k as f64 / n as f64]).collect());
            }
            x += ROW_M;
        }
    }
    plan.seams.extend(rows);
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, PlanConfig, SurfaceClass};
    use super::*;

    fn street(z: f64, heights: [f64; 2], sidewalk: [f64; 2]) -> PlanWay {
        PlanWay {
            points: vec![[0.0, z], [80.0, z]],
            heights: heights.to_vec(),
            footpath: false,
            kind: HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: sidewalk,
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    fn classes(ways: &[PlanWay], at: &[PlanPoint]) -> Vec<Option<SurfaceClass>> {
        let mut plan = build_plan(ways, &PlanConfig::default());
        pave_between(&mut plan, ways, None);
        at.iter().map(|&p| plan.class_at(p)).collect()
    }

    /// Two streets with 2.5 m between their edges: slabs between them when each has a pavement.
    #[test]
    fn a_narrow_strip_between_two_level_streets_is_asphalt() {
        let ways = [
            street(0.0, [10.0, 10.0], [0.0, 1.2]),
            street(8.5, [10.1, 10.1], [1.2, 0.0]),
        ];
        assert_eq!(classes(&ways, &[[40.0, 4.2]]), [Some(SurfaceClass::Carriageway)]);
    }

    /// A house at an angle to the street: the dart of earth between its pavement and the one of the
    /// street is paved too, and the yard past it is not.
    #[test]
    fn a_dart_of_earth_in_the_pavement_is_paved() {
        let ways = [street(0.0, [10.0, 10.0], [0.0, 1.5])];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let front = vec![vec![vec![[20.0, 6.0], [40.0, 6.5], [40.0, 9.0], [20.0, 9.0]]]];
        plan.sidewalk = union(plan.sidewalk, &front);
        plan.verge = difference(&plan.verge, &front);
        assert_eq!(plan.class_at([30.0, 5.2]), Some(SurfaceClass::Verge));
        close_pavement_slivers(&mut plan, &ways);
        assert_eq!(plan.class_at([30.0, 5.2]), Some(SurfaceClass::Sidewalk));
        assert_eq!(plan.class_at([60.0, 5.2]), Some(SurfaceClass::Verge));
    }

    /// The second street climbs away: asphalt while the two are level, ground from there on.
    #[test]
    fn the_strip_stops_being_asphalt_where_one_street_climbs() {
        let ways =
            [street(0.0, [10.0, 10.0], [0.0; 2]), street(8.5, [10.0, 14.0], [0.0; 2])];
        let got = classes(&ways, &[[2.0, 4.2], [60.0, 4.2]]);
        assert_eq!(got, [Some(SurfaceClass::Carriageway), Some(SurfaceClass::Verge)]);
    }

    #[test]
    fn a_wide_strip_and_a_median_stay_as_they_were() {
        let wide = [street(0.0, [10.0; 2], [0.0; 2]), street(10.0, [10.0; 2], [0.0; 2])];
        assert_eq!(classes(&wide, &[[40.0, 5.0]]), [Some(SurfaceClass::Verge)]);
        let median = wide.map(|mut w| {
            w.oneway = true;
            w.points.iter_mut().for_each(|p| p[1] *= 0.85);
            w
        });
        assert_eq!(classes(&median, &[[40.0, 4.2]]), [Some(SurfaceClass::Verge)]);
    }
}
