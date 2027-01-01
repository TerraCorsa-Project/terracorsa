// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The asphalt of a town stops at the walls of its houses.
//!
//! The streets are fitted to their façades before the plan is drawn, but the plan paves more than
//! the streets: the rounded mouth of a junction, the strip between two streets, a car park. In an
//! old town all three run under the corner of a house, and the wall then stood in the middle of
//! what looked like road. Here the part of them a house stands on goes back to being ground. The
//! lanes themselves are never touched.

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::simplify::SimplifyShape;
use i_overlay::float::single::SingleFloatOverlay;

use super::islands::offset;
use super::plan::{
    carriageway_union, difference, drop_slivers, ring_area, PlanWay, Ring, Shape, SurfacePlan,
};

/// A bite smaller than this (m2) stays under the wall: cutting it would only leave needles.
const MIN_BITE_M2: f64 = 0.3;
/// The same for a bite thinner than twice this (m).
const HALF_BITE_M: f64 = 0.12;
/// A leftover of asphalt smaller than this (m2) is noise of the cut.
const CRUMB_M2: f64 = 0.5;

/// Takes the paving of `plan` out from under `buildings`, except where a lane of `ways` runs.
///
/// Call it with the plan paved and before its islands are cut.
pub fn keep_off_houses(plan: &mut SurfacePlan, ways: &[PlanWay], buildings: &[Ring]) {
    let footprints: Vec<Shape> = buildings
        .iter()
        .filter(|ring| ring.len() >= 3)
        .map(|ring| {
            let mut ring = ring.clone();
            if ring_area(&ring) < 0.0 {
                ring.reverse();
            }
            vec![ring]
        })
        .collect::<Vec<Shape>>()
        .simplify_shape(FillRule::NonZero);
    if footprints.is_empty() {
        return;
    }
    let roads: Vec<PlanWay> = ways.iter().filter(|w| !w.footpath).cloned().collect();
    let free = difference(&footprints, &carriageway_union(&roads));
    let bites = |band: &[Shape]| -> Vec<Shape> {
        if band.is_empty() || free.is_empty() {
            return Vec::new();
        }
        let under = band.to_vec().overlay(&free, OverlayRule::Intersect, FillRule::NonZero);
        drop_slivers(under, MIN_BITE_M2)
            .into_iter()
            .filter(|bite| !offset(std::slice::from_ref(bite), -HALF_BITE_M).is_empty())
            .collect()
    };
    let mut cut = Vec::new();
    for band in [&mut plan.carriageway, &mut plan.shoulder, &mut plan.paving] {
        let under = bites(band);
        if !under.is_empty() {
            *band = drop_slivers(difference(band, &under), CRUMB_M2);
            cut.extend(under);
        }
    }
    if cut.is_empty() {
        return;
    }
    plan.looks = std::mem::take(&mut plan.looks)
        .into_iter()
        .map(|(material, shapes)| (material, difference(&shapes, &cut)))
        .filter(|(_, shapes)| !shapes.is_empty())
        .collect();
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, shape_contains, PlanConfig};
    use super::*;
    use crate::types::{HighwayKind, MeshMaterial};

    fn street(points: [[f64; 2]; 2]) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: vec![0.0; 2],
            footpath: false,
            kind: HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 4.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    fn paved(plan: &SurfacePlan, p: [f64; 2]) -> bool {
        plan.carriageway.iter().any(|shape| shape_contains(shape, p))
    }

    #[test]
    fn the_corner_of_a_house_is_not_paved_and_the_lanes_are() {
        let ways = [street([[-40.0, 0.0], [40.0, 0.0]]), street([[0.0, 0.0], [0.0, 40.0]])];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let corner = [2.4, 2.4];
        assert!(paved(&plan, corner), "the mouth is rounded over the corner");
        // It stands on the corner and 0.4 m inside the lane of both streets.
        let house = vec![[1.6, 1.6], [12.0, 1.6], [12.0, 12.0], [1.6, 12.0]];
        keep_off_houses(&mut plan, &ways, &[house]);
        assert!(!paved(&plan, corner));
        assert!(paved(&plan, [1.8, 20.0]) && paved(&plan, [20.0, 1.8]), "the lanes stay whole");
        assert!(paved(&plan, [1.8, 5.0]), "the lane is not cut by the house");
        assert!(paved(&plan, [-2.4, 2.4]), "the other mouth stays rounded");
    }

    #[test]
    fn a_town_whose_houses_stand_back_keeps_its_plan() {
        let ways = [street([[-40.0, 0.0], [40.0, 0.0]])];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let before = plan.carriageway.clone();
        keep_off_houses(&mut plan, &ways, &[vec![[0.0, 6.0], [9.0, 6.0], [9.0, 15.0], [0.0, 15.0]]]);
        assert_eq!(plan.carriageway, before);
    }
}
