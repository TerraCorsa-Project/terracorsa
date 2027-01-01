// SPDX-License-Identifier: AGPL-3.0-or-later

//! Inside a town, as one answer.
//!
//! Three things read the same question — the kerb and the pavement of a street, the edge post that
//! does not belong in one, and the audit that says so afterwards — and they used to answer it
//! three ways. A street is where the kerb starts, so the first two marks of a town are a kerb and a
//! façade: a house up to [`TOWN_HOUSE_REACH_M`] away and a kerb up to [`TOWN_KERB_REACH_M`] away
//! make the stretch a street, a break of no more than [`TOWN_GAP_M`] between two such marks is the
//! same street (a square, a crossing, the gap between two rows of houses), and everything between
//! the first and the last mark of a run is town.
//!
//! The generator keeps walking with the same numbers, so what it decides to leave out and what the
//! audit then looks for cannot drift apart.

use std::collections::BTreeMap;

use crate::types::{closest_point_on_segment, BuildingInput, Point2};

/// How far beside the road a kerb makes the stretch a street, in metres.
pub const TOWN_KERB_REACH_M: f64 = 14.0;

/// How far beside the road a façade makes the stretch a village street, in metres.
pub const TOWN_HOUSE_REACH_M: f64 = 25.0;

/// Longest break between two marks of the same town, in metres.
///
/// A crossing, a square, the mouth of a side street or the gap between two rows of houses all fit
/// in thirty metres; a field between two villages does not.
pub const TOWN_GAP_M: f64 = 30.0;

/// The stretches of a walked line that are inside a town, station by station.
///
/// The line is walked at one station per [`TownMask::station_m`] metres, which is what the audit
/// does along the AI line; the mesh generator walks its route the same way, so a stretch of the two
/// is the same stretch.
#[derive(Debug, Clone, PartialEq)]
pub struct TownMask {
    flags: Vec<bool>,
    station_m: f64,
}

impl TownMask {
    /// An empty mask of `stations` stations, each `station_m` metres of the line.
    pub fn stations(stations: usize, station_m: f64) -> Self {
        Self { flags: vec![false; stations], station_m: station_m.max(0.1) }
    }

    /// Distance between two consecutive stations of the line, in metres.
    pub fn station_m(&self) -> f64 {
        self.station_m
    }

    /// Number of stations.
    pub fn len(&self) -> usize {
        self.flags.len()
    }

    /// Whether the line has no station at all.
    pub fn is_empty(&self) -> bool {
        self.flags.is_empty()
    }

    /// Marks the station nearest to `index` as town.
    pub fn mark(&mut self, index: usize) {
        if let Some(flag) = self.flags.get_mut(index) {
            *flag = true;
        }
    }

    /// Whether the station `index` is inside a town.
    pub fn is_town(&self, index: usize) -> bool {
        self.flags.get(index).copied().unwrap_or(false)
    }

    /// Whether the station at `distance_m` along the line is inside a town.
    pub fn is_town_at(&self, distance_m: f64) -> bool {
        let index = (distance_m / self.station_m).round();
        if index < 0.0 {
            return false;
        }
        self.is_town(index as usize)
    }

    /// Whether any station between `from_m` and `to_m` along the line is inside a town.
    pub fn any_between(&self, from_m: f64, to_m: f64) -> bool {
        let first = ((from_m.min(to_m) / self.station_m).floor().max(0.0)) as usize;
        let last = ((from_m.max(to_m) / self.station_m).ceil().max(0.0)) as usize;
        (first..=last).any(|index| self.is_town(index))
    }

    /// Fills the breaks of up to `gap_m` between two stations that are already town.
    ///
    /// The marks of a town come from the meshes and the footprints, which are metres apart; the line
    /// between them is the same street. Only the gaps between two marks are filled: a mark at the
    /// start of the line does not paint the field that runs before it.
    pub fn close_gaps(&mut self, gap_m: f64) {
        let gap = (gap_m / self.station_m).ceil() as usize;
        let mut last: Option<usize> = None;
        for index in 0..self.flags.len() {
            if !self.flags[index] {
                continue;
            }
            if let Some(previous) = last {
                if index - previous <= gap {
                    for flag in self.flags.iter_mut().take(index).skip(previous) {
                        *flag = true;
                    }
                }
            }
            last = Some(index);
        }
    }

    /// The town stretches of the line as `(from_m, to_m)` ranges, in order.
    pub fn stretches(&self) -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = Vec::new();
        let mut index = 0;
        while index < self.flags.len() {
            if !self.flags[index] {
                index += 1;
                continue;
            }
            let start = index;
            while index < self.flags.len() && self.flags[index] {
                index += 1;
            }
            out.push((start as f64 * self.station_m, (index - 1) as f64 * self.station_m));
        }
        out
    }
}

/// The houses of a scene in a coarse grid, to answer "does a façade stand within reach of here".
///
/// The footprints of a stage box are tens of thousands and the walk of a route asks the question
/// once per metre, so the houses are binned once and a query reads the few cells its reach covers.
pub struct HouseGrid<'a> {
    cell_m: f64,
    cells: BTreeMap<(i32, i32), Vec<u32>>,
    houses: Vec<&'a BuildingInput>,
}

impl<'a> HouseGrid<'a> {
    /// Bins every house of `houses` with a footprint in a grid of `cell_m` metres.
    pub fn new(houses: impl IntoIterator<Item = &'a BuildingInput>, cell_m: f64) -> Self {
        let cell_m = cell_m.max(10.0);
        let mut houses: Vec<&BuildingInput> = houses
            .into_iter()
            .filter(|house| house.polygon.len() >= 3)
            .collect();
        houses.sort_by_key(|house| house.id);
        let mut cells: BTreeMap<(i32, i32), Vec<u32>> = BTreeMap::new();
        for (index, house) in houses.iter().enumerate() {
            let (min_x, min_z, max_x, max_z) = house_box(house);
            for cx in cell_of(min_x, cell_m)..=cell_of(max_x, cell_m) {
                for cz in cell_of(min_z, cell_m)..=cell_of(max_z, cell_m) {
                    cells.entry((cx, cz)).or_default().push(index as u32);
                }
            }
        }
        Self { cell_m, cells, houses }
    }

    /// Number of houses in the grid.
    pub fn len(&self) -> usize {
        self.houses.len()
    }

    /// Whether the grid holds no house.
    pub fn is_empty(&self) -> bool {
        self.houses.is_empty()
    }

    /// Whether a façade of a house passes within `reach_m` of `p`, or the house covers `p`.
    pub fn any_within(&self, p: Point2, reach_m: f64) -> bool {
        let reach = reach_m.max(0.0);
        let c0 = cell_of(p.x - reach, self.cell_m);
        let c1 = cell_of(p.x + reach, self.cell_m);
        let d0 = cell_of(p.z - reach, self.cell_m);
        let d1 = cell_of(p.z + reach, self.cell_m);
        for cx in c0..=c1 {
            for cz in d0..=d1 {
                let Some(indices) = self.cells.get(&(cx, cz)) else {
                    continue;
                };
                for &index in indices {
                    if house_within(self.houses[index as usize], p, reach) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// `(min_x, min_z, max_x, max_z)` of the footprint of `house`.
fn house_box(house: &BuildingInput) -> (f64, f64, f64, f64) {
    let mut out = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for point in &house.polygon {
        out.0 = out.0.min(point.x);
        out.1 = out.1.min(point.z);
        out.2 = out.2.max(point.x);
        out.3 = out.3.max(point.z);
    }
    out
}

/// The cell of the grid `value` falls in.
fn cell_of(value: f64, cell_m: f64) -> i32 {
    (value / cell_m).floor() as i32
}

/// Whether the footprint of `house` comes within `reach` of `p`.
fn house_within(house: &BuildingInput, p: Point2, reach: f64) -> bool {
    let polygon = &house.polygon;
    if crate::water::point_in_ring(p.x, p.z, polygon) {
        return true;
    }
    let reach_sq = reach * reach;
    for index in 0..polygon.len() {
        let a = polygon[index];
        let b = polygon[(index + 1) % polygon.len()];
        let (distance, _, _) = closest_point_on_segment(p, a, b);
        if distance * distance <= reach_sq {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    fn house(id: u64, x: f64, z: f64) -> BuildingInput {
        BuildingInput {
            id,
            polygon: vec![
                Point2::new(x - 4.0, z - 3.0),
                Point2::new(x + 4.0, z - 3.0),
                Point2::new(x + 4.0, z + 3.0),
                Point2::new(x - 4.0, z + 3.0),
            ],
            height_m: 7.0,
            levels: Some(2),
            ..BuildingInput::default()
        }
    }

    #[test]
    fn a_mark_paints_the_street_between_two_marks_and_nothing_past_them() {
        let mut mask = TownMask::stations(400, 1.0);
        mask.mark(100);
        mask.mark(130);
        mask.close_gaps(TOWN_GAP_M);
        assert!(mask.is_town(100) && mask.is_town(130));
        assert!(mask.is_town_at(115.0), "the street between two marks is town");
        assert!(!mask.is_town(40), "the field before the first mark is not");
        assert!(!mask.is_town(260), "the road after the last mark is not");
        assert_eq!(mask.stretches(), vec![(100.0, 130.0)]);
    }

    #[test]
    fn a_break_longer_than_the_gap_is_two_towns() {
        let mut mask = TownMask::stations(600, 1.0);
        mask.mark(50);
        mask.mark(50 + (TOWN_GAP_M as usize) + 1);
        mask.close_gaps(TOWN_GAP_M);
        assert_eq!(mask.stretches().len(), 2);
        assert!(!mask.is_town(60));
    }

    #[test]
    fn the_gap_is_measured_in_metres_and_not_in_stations() {
        // The same physical town walked at 2 m per station: the 30 m break is 15 stations here.
        let mut mask = TownMask::stations(200, 2.0);
        mask.mark(25);
        mask.mark(40);
        mask.close_gaps(TOWN_GAP_M);
        assert!(mask.is_town_at(60.0), "30 m of break is still the same town at 2 m steps");
        assert!(!mask.is_town_at(20.0));
    }

    #[test]
    fn the_house_grid_answers_like_a_walk_over_every_footprint() {
        let houses: Vec<BuildingInput> = (0..40)
            .map(|i| house(i as u64 + 1, i as f64 * 30.0, 0.0))
            .collect();
        let grid = HouseGrid::new(houses.iter(), 60.0);
        let brute = |p: Point2| houses.iter().any(|h| house_within(h, p, TOWN_HOUSE_REACH_M));
        for step in 0..400 {
            let p = Point2::new(step as f64 * 3.0 - 50.0, step as f64 * 0.5 - 100.0);
            assert_eq!(grid.any_within(p, TOWN_HOUSE_REACH_M), brute(p), "at {p:?}");
        }
        assert!(grid.any_within(Point2::new(15.0, 20.0), TOWN_HOUSE_REACH_M));
        assert!(!grid.any_within(Point2::new(15.0, 40.0), TOWN_HOUSE_REACH_M));
        assert!(grid.any_within(Point2::new(0.0, 0.0), 0.0), "inside a house is a house");
        assert!(!grid.any_within(Point2::new(15.0, 0.0), 0.0), "the lane between two houses is no house");
    }

    #[test]
    fn a_marked_station_is_inside_the_town_around_it() {
        let mut mask = TownMask::stations(100, 1.0);
        for index in 10..=20 {
            mask.mark(index);
        }
        assert_eq!(mask.stretches(), vec![(10.0, 20.0)]);
        assert!(mask.any_between(5.0, 12.0));
        assert!(!mask.any_between(25.0, 45.0));
    }
}
