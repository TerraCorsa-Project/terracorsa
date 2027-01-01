// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Car parks and squares at the height of the street they belong to.
//!
//! A slab is first solved by the generator, before the surface core exists, against the
//! carriageways of the corridor alone: a service road beside it took the height of the ground and
//! the slab the height of the lane of the stage, two levels with an open edge between them. Here
//! the slab is solved again against the streets the core lays. The street it touches along most of
//! its border gives it its height, and the others only where they agree with that one: a street the
//! slab cannot reach on a gentle slope is another level, and the difference is taken in the strip
//! between the two.
//!
//! The core then draws the slab as one more surface of its own mesh, so it shares every vertex of
//! its border with whatever is beside it and there is no edge left to see through.

use std::collections::{BTreeMap, BTreeSet};

use super::{
    height_in_triangle, relax_heights, ring_area, ring_outside_distance, signed_area, PavedAreaPlan, Slab,
    SlabLook,
};
use crate::surface::plan::PlanWay;
use crate::surface::street_levels::StreetLevels;
use crate::mesh_gen::GeneratedChunk;
use crate::types::{Point2, TerrainSampler};

/// Gap (m) between a slab and the paving of a street up to which the two are the same ground.
const TOUCH_M: f64 = 2.5;
/// Gradient (m/m) a slab may take between two streets, and the slack (m) of the data on top.
const JOIN_SLOPE: f64 = 0.15;
const JOIN_SLACK_M: f64 = 0.10;
/// Gradient (m/m) the strip beside a slab's border may take to meet a street that agrees with the
/// slab along part of its contact: a street climbing a hillside is followed along the border even
/// where it pulls away from the gentle slope inside the slab.
const BORDER_SLOPE: f64 = 0.25;
/// Length of street (m) that a vertex inside the slab stands for, beside the asphalt of an aisle.
const AISLE_SHARE_M: f64 = 2.0;
/// Height (m) of the paint of the bays over the paving.
const BAY_LIFT_M: f64 = 0.015;

impl PavedAreaPlan {
    /// Solves the top of every slab again against the streets `ways` of the surface core.
    pub fn level_with_streets(&mut self, ways: &[PlanWay], ground: &dyn TerrainSampler) {
        if self.slabs.is_empty() {
            return;
        }
        let streets = StreetLevels::new(ways);
        for slab in &mut self.slabs {
            level(slab, &streets, ground);
        }
    }

    /// What the slab at `(x, z)`, or the nearest one within `pad_m`, is paved with. Of a square
    /// inside a car park, the square.
    pub(crate) fn look_near(&self, x: f64, z: f64, pad_m: f64) -> Option<SlabLook> {
        let p = Point2::new(x, z);
        self.slabs
            .iter()
            .filter(|s| {
                x >= s.bbox[0] - pad_m
                    && x <= s.bbox[2] + pad_m
                    && z >= s.bbox[1] - pad_m
                    && z <= s.bbox[3] + pad_m
            })
            .map(|s| (ring_outside_distance(p, &s.ring), s))
            .filter(|(out, _)| *out <= pad_m)
            .min_by(|a, b| {
                a.0.total_cmp(&b.0).then_with(|| ring_area(&a.1.ring).total_cmp(&ring_area(&b.1.ring)))
            })
            .map(|(_, s)| s.look)
    }

    /// The border of every slab with its height, closed and with the ground on its right.
    pub(crate) fn borders(&self) -> Vec<(Vec<[f64; 2]>, Vec<f64>)> {
        const STEP_M: f64 = 2.5;
        self.slabs
            .iter()
            .map(|slab| {
                let mut ring = slab.ring.clone();
                if signed_area(&ring) > 0.0 {
                    ring.reverse();
                }
                ring.extend(ring.first().copied());
                let mut line: Vec<Point2> = ring.first().copied().into_iter().collect();
                for edge in ring.windows(2) {
                    let n = (edge[0].dist(edge[1]) / STEP_M).ceil().max(1.0) as usize;
                    line.extend((1..=n).map(|k| edge[0].lerp(edge[1], k as f64 / n as f64)));
                }
                let heights = line.iter().map(|&p| slab.height_at(p)).collect();
                (line.iter().map(|p| [p.x, p.z]).collect(), heights)
            })
            .collect()
    }

    /// Leaves the slabs to the surface core inside the tiles it meshed (`cells`): their own meshes
    /// go, and the bay lines are laid again on the height the core has given them.
    pub fn hand_to_core(
        &self,
        chunks: &mut [GeneratedChunk],
        cells: &BTreeSet<(i32, i32)>,
        cell_size_m: f64,
    ) {
        let mut own = BTreeMap::new();
        for slab in &self.slabs {
            own.insert(slab.surface_mesh().name, slab);
            own.insert(format!("bays_parking_{}", slab.id), slab);
        }
        // The paving of the core, for the bay lines to lie on.
        let laid: Vec<[[f64; 3]; 3]> = chunks
            .iter()
            .flat_map(|c| &c.meshes)
            .filter(|m| m.name.contains("_core_lot_"))
            .flat_map(|m| {
                m.indices
                    .chunks_exact(3)
                    .map(|t| [0, 1, 2].map(|k| m.vertices[t[k] as usize].pos.map(f64::from)))
            })
            .collect();
        let in_core = |x: f64, z: f64| {
            cells.contains(&((x / cell_size_m).floor() as i32, (z / cell_size_m).floor() as i32))
        };
        for chunk in chunks {
            chunk.meshes.retain_mut(|mesh| {
                let Some(slab) = own.get(&mesh.name) else {
                    return true;
                };
                if mesh.name.starts_with("bays_") {
                    let Some(mut bays) = slab.bay_lines() else { return true };
                    for v in &mut bays.vertices {
                        let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
                        let top = laid
                            .iter()
                            .filter_map(|t| height_in_triangle(t, x, z))
                            .filter(|y| (y - f64::from(v.pos[1])).abs() < 1.0)
                            .reduce(f64::max);
                        if let Some(y) = top {
                            v.pos[1] = (y + BAY_LIFT_M) as f32;
                        }
                    }
                    *mesh = bays;
                    return true;
                }
                *mesh = slab.surface_mesh();
                let corners = &mesh.vertices;
                mesh.indices = mesh
                    .indices
                    .chunks_exact(3)
                    .filter(|t| {
                        let centre = |k: usize| {
                            t.iter().map(|&i| f64::from(corners[i as usize].pos[k])).sum::<f64>()
                                / 3.0
                        };
                        !in_core(centre(0), centre(2))
                    })
                    .flatten()
                    .copied()
                    .collect();
                !mesh.indices.is_empty()
            });
        }
    }
}

/// How much of the length of a street beside it each vertex stands for (m): its part of the border
/// or, inside the slab, of the aisle that runs through. The aisle of a car park touches it on both
/// sides, and it is the street the car park belongs to.
fn border_share(slab: &Slab) -> Vec<f64> {
    let mut share = vec![AISLE_SHARE_M; slab.vertices.len()];
    for &v in slab.rim.iter().flatten() {
        share[v as usize] = 0.0;
    }
    for &[a, b] in &slab.rim {
        let half = 0.5 * slab.vertices[a as usize].dist(slab.vertices[b as usize]);
        share[a as usize] += half;
        share[b as usize] += half;
    }
    share
}

fn level(slab: &mut Slab, streets: &StreetLevels, ground: &dyn TerrainSampler) {
    let share = border_share(slab);
    // Per street, the vertices it touches: `(vertex, gap, height)`. The height is the surface the
    // core lays there, the junction arms blended, which is what the slab meets at its border.
    let mut touched: BTreeMap<usize, Vec<(usize, f64, f64)>> = BTreeMap::new();
    for (i, p) in slab.vertices.iter().enumerate() {
        for s in streets.beside([p.x, p.z], TOUCH_M) {
            touched.entry(s.way).or_default().push((i, s.out, s.surface));
        }
    }
    if touched.is_empty() {
        return;
    }
    let border = |list: &[(usize, f64, f64)]| list.iter().map(|&(i, ..)| share[i]).sum::<f64>();
    let mut order: Vec<(f64, usize)> = touched.iter().map(|(&w, l)| (border(l), w)).collect();
    order.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));

    // The pins, with the gap to the street that set them: the nearer street has the vertex.
    let mut pins: BTreeMap<usize, (f64, f64)> = BTreeMap::new();
    for (_, way) in order {
        let list = &touched[&way];
        let within = |&(i, _, h): &(usize, f64, f64), slope: f64| {
            pins.iter().all(|(&k, &(_, y))| {
                (h - y).abs() <= JOIN_SLACK_M + slope * slab.vertices[i].dist(slab.vertices[k])
            })
        };
        // The first street gives the slab its level; then each one arrives only where it agrees
        // with what the slab already is — along its whole contact, or along part of it. A street
        // that agrees nowhere crosses the slab's level: it is another street, and it keeps its own.
        let fit: Vec<(usize, f64, f64)> = if pins.is_empty() {
            list.clone()
        } else if !list.iter().any(|v| within(v, JOIN_SLOPE)) {
            Vec::new()
        } else {
            // Beside the border the slab may climb or fall more steeply than inside it, in the
            // short strip that meets the street.
            list.iter().filter(|v| within(v, BORDER_SLOPE)).copied().collect()
        };
        for (i, out, h) in fit {
            let pin = pins.entry(i).or_insert((out, h));
            if out < pin.0 {
                *pin = (out, h);
            }
        }
    }
    let mut pinned = vec![false; slab.vertices.len()];
    for (i, p) in slab.vertices.iter().enumerate() {
        match pins.get(&i) {
            Some(&(_, h)) => {
                slab.heights[i] = h;
                pinned[i] = true;
            }
            None => slab.heights[i] = ground.sample_height(p.x, p.z),
        }
    }
    relax_heights(&slab.vertices, &slab.tris, &mut slab.heights, &pinned, JOIN_SLOPE);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{HighwayKind, MeshMaterial, PavedAreaInput, PavedAreaKind, RoadSurfaceType};

    fn street(points: &[[f64; 2]], heights: &[f64], on_route: bool) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: heights.to_vec(),
            footpath: false,
            kind: HighwayKind::Residential,
            oneway: true,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    /// A car park 40 m long and `wide` deep that starts 4 m from the axis of `z = 0`.
    fn park(wide: f64) -> PavedAreaPlan {
        let area = PavedAreaInput {
            id: 1,
            polygon: [[0.0, 4.0], [40.0, 4.0], [40.0, 4.0 + wide], [0.0, 4.0 + wide]]
                .map(|p| Point2::new(p[0], p[1]))
                .to_vec(),
            kind: PavedAreaKind::CarPark,
            surface: RoadSurfaceType::Asphalt,
            capacity: None,
            name: None,
        };
        let road = super::super::RoadSample {
            a: Point2::new(-20.0, 0.0),
            b: Point2::new(60.0, 0.0),
            ya: 10.0,
            yb: 10.0,
            half_width: 3.0,
            bank_rad: 0.0,
            oneway: true,
        };
        PavedAreaPlan::build(&[area], &[road], &|_: f64, _: f64| 10.0)
    }

    /// The stage passes along one side and a service road, half a metre lower, along the other:
    /// twelve metres are enough for one slope that meets both.
    #[test]
    fn a_car_park_between_two_streets_meets_both() {
        let mut plan = park(12.0);
        let ways = [
            street(&[[-20.0, 0.0], [60.0, 0.0]], &[10.0, 10.0], true),
            street(&[[-20.0, 20.0], [60.0, 20.0]], &[9.5, 9.5], false),
        ];
        plan.level_with_streets(&ways, &|_: f64, _: f64| 12.0);
        let at = |x: f64, z: f64| plan.surface_at(x, z, 0.1).expect("on the slab").0;
        let edge = |h: f64| (h - 10.0).abs();
        assert!(edge(at(20.0, 4.1)) < 0.1, "stage side at {:.2}", at(20.0, 4.1));
        assert!(edge(at(20.0, 15.9) + 0.5) < 0.1, "street side at {:.2}", at(20.0, 15.9));
        assert!((at(20.0, 10.0) - 9.75).abs() < 0.15, "middle at {:.2}", at(20.0, 10.0));
    }

    /// The aisle of the car park comes from one street and a road two metres lower passes along the
    /// far border: the slab is the aisle's, on both sides of it.
    #[test]
    fn a_car_park_has_the_level_of_the_aisle_that_runs_through_it() {
        let mut plan = park(20.0);
        let ways = [
            street(&[[-5.0, 12.0], [45.0, 12.0]], &[12.0, 12.0], false),
            street(&[[-20.0, 28.0], [60.0, 28.0]], &[10.0, 10.0], false),
        ];
        plan.level_with_streets(&ways, &|_: f64, _: f64| 12.0);
        for (x, z) in [(20.0, 8.0), (20.0, 16.0), (5.0, 6.0)] {
            let y = plan.surface_at(x, z, 0.1).expect("on the slab").0;
            assert!((y - 12.0).abs() < 0.25, "({x}, {z}) at {y:.2}");
        }
    }

    /// The street that runs the whole length of the slab has it; the stage, two metres up and only
    /// at its corner, does not lift that corner.
    #[test]
    fn a_car_park_takes_the_level_of_the_street_it_touches_most() {
        let mut plan = park(12.0);
        let ways = [
            street(&[[34.0, 0.0], [60.0, 0.0]], &[12.0, 12.0], true),
            street(&[[-20.0, 20.0], [60.0, 20.0]], &[9.5, 9.5], false),
        ];
        plan.level_with_streets(&ways, &|_: f64, _: f64| 9.5);
        for (x, z) in [(1.0, 5.0), (20.0, 10.0), (39.0, 4.5), (39.0, 15.0)] {
            let y = plan.surface_at(x, z, 0.1).expect("on the slab").0;
            assert!((y - 9.5).abs() < 0.12, "({x}, {z}) at {y:.2}");
        }
    }

    /// A street along the far border that climbs 7 % along it: level with the slab at its first
    /// metres and higher than the gentle slope of the slab allows at the far end. The strip beside
    /// the border meets it along the whole border, so no step is left at its far end.
    #[test]
    fn a_street_climbing_along_the_border_is_met_all_along_it() {
        let mut plan = park(12.0);
        // 0.07 m/m along x: 10.0 at x = 0 and 12.8 at x = 40.
        let ways = [
            street(&[[-20.0, 0.0], [60.0, 0.0]], &[10.0, 10.0], true),
            street(&[[-20.0, 20.0], [60.0, 20.0]], &[8.6, 14.2], false),
        ];
        plan.level_with_streets(&ways, &|_: f64, _: f64| 10.0);
        let at = |x: f64, z: f64| plan.surface_at(x, z, 0.1).expect("on the slab").0;
        let street_at = |x: f64| 8.6 + 5.6 * (x + 20.0) / 80.0;
        for x in [2.5, 20.0, 39.0] {
            let want = street_at(x);
            let got = at(x, 15.9);
            assert!((got - want).abs() < 0.12, "border at x {x}: {got:.2}, street {want:.2}");
        }
    }
}
