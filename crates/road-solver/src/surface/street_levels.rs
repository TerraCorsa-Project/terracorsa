// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The streets of the plan as whoever builds beside them needs them: which ones pass a point, how
//! far their paving is and at what height it ends.

use super::heights::{owners_surface, paved_half_at, road_height, HeightConfig, WayIndex};
use super::plan::{PlanPoint, PlanWay};

/// A street that passes beside a point.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Beside {
    /// The street: a way that stands for the whole chain it belongs to.
    pub way: usize,
    /// Distance from the point to the edge of its paving (m); negative on it.
    pub out: f64,
    /// Height of its surface there: its own under the point, its edge beside it.
    pub height: f64,
    /// Height the core lays at the point: the junction arms blended where a junction is there,
    /// the street's own plane away from one. This is what a slab sharing the border meets; the
    /// own plane is what tells two streets at different levels apart.
    pub surface: f64,
}

/// The streets of the plan, indexed to be asked by point.
pub(crate) struct StreetLevels<'a> {
    ways: &'a [PlanWay],
    config: HeightConfig,
    index: WayIndex,
}

impl<'a> StreetLevels<'a> {
    pub fn new(ways: &'a [PlanWay]) -> Self {
        let config = HeightConfig::default();
        Self { ways, config: config.clone(), index: WayIndex::new(ways, config.junction_reach_m) }
    }

    pub fn way(&self, beside: &Beside) -> &PlanWay {
        &self.ways[beside.way]
    }

    /// The streets whose paving is within `reach` of `p` and that do not end before it, nearest
    /// first. `reach` is a few metres at most: past the reach of a junction the index says nothing.
    pub fn beside(&self, p: PlanPoint, reach: f64) -> Vec<Beside> {
        let feet = self.index.feet(p);
        let surface = road_height(&feet, self.ways, &self.config);
        let mut found: Vec<Beside> = feet
            .iter()
            .filter(|f| {
                let way = &self.ways[f.way];
                !way.footpath && !way.bridge && f.height.is_some() && f.ext <= reach
            })
            .map(|f| {
                let height = owners_surface(f, self.ways);
                Beside {
                    way: f.way,
                    out: f.distance - paved_half_at(&self.ways[f.way], f.lat),
                    height,
                    surface: surface.unwrap_or(height),
                }
            })
            .filter(|b| b.out <= reach)
            .collect();
        found.sort_by(|a, b| a.out.total_cmp(&b.out).then(a.way.cmp(&b.way)));
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{HighwayKind, MeshMaterial};

    fn street(points: &[[f64; 2]], heights: &[f64]) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: heights.to_vec(),
            footpath: false,
            kind: HighwayKind::Residential,
            oneway: true,
            bridge: false,
            material: MeshMaterial::Asphalt,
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

    /// Two streets meet at a junction, one two metres above the other: the surface the core lays
    /// there is the blend of the two arms, while each street still reports its own plane.
    #[test]
    fn at_a_junction_the_surface_beside_a_street_is_the_blend_of_its_arms() {
        let ways = [
            street(&[[-30.0, 0.0], [30.0, 0.0]], &[10.0, 10.0]),
            street(&[[0.0, 0.0], [0.0, 30.0]], &[12.0, 12.0]),
        ];
        let levels = StreetLevels::new(&ways);
        let beside = levels.beside([1.0, 1.0], 2.5);
        assert_eq!(beside.len(), 2, "{beside:?}");
        for b in &beside {
            assert!(
                (b.surface - 11.0).abs() < 0.2,
                "way {} surface {:.2}, not the blend of the junction",
                b.way,
                b.surface
            );
        }
        let own = |way: usize| beside.iter().find(|b| b.way == way).expect("way beside").height;
        assert!((own(0) - 10.0).abs() < 0.05, "own plane of the low street {:.2}", own(0));
        assert!((own(1) - 12.0).abs() < 0.05, "own plane of the high street {:.2}", own(1));
    }
}
