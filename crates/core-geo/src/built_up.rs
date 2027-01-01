// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Where the built-up area is, for the maps that never draw one.
//!
//! A road is a street while it runs between façades and a country road as soon as it leaves them:
//! the width of the asphalt, the kerb, the pavement, the shoulder, the cut slope, the speed limit
//! and where an edge post may stand all follow from that one answer. OpenStreetMap answers it with
//! `landuse=residential` polygons, and outside the countries that map them there are none: the
//! streets of a village are drawn as streets, its houses as houses, and the polygon is missing. The
//! road then runs down the middle of a village that the generator reads as open country.
//!
//! What the map does carry everywhere is the houses themselves. This module reads them back into
//! the area they describe: a grid of [`BUILT_UP_CELL_M`] cells over the scene, a cell is town when
//! enough houses stand within [`BUILT_UP_DENSITY_RADIUS_M`] of its centre, and the cells that pass
//! are joined into closed outlines — one per cluster, walls merged — which is the same kind of ring
//! the `landuse` polygons are. A settlement label (`place=city|town|village|hamlet`) lowers the
//! count, because the map is saying a village is there, and a street of the built-up classes
//! (`highway=residential|living_street`) lowers it further, because that is what OSM calls a street
//! in a housing estate.
//!
//! The rings the map drew are kept and come first: nothing here overrules a mapped `landuse`, it
//! only fills in where there is none. Everything is ordered by cell, never by a hash map, so two
//! runs of the same scene derive byte-identical rings.

use std::collections::{BTreeMap, BTreeSet};

use crate::square::Squared;
use crate::types::{HighwayKind, LandCoverKind, OsmData};

/// Side of the grid square the outlines are drawn on, in metres.
///
/// A village street is twenty metres from façade to façade and two houses of a hamlet are fifty
/// apart; a cell much smaller than the street would break a village into islands, and one much
/// larger would carry the town across the field next to it.
pub const BUILT_UP_CELL_M: f64 = 50.0;

/// Radius around the centre of a cell where its houses are counted, in metres.
///
/// Two cells: the row of houses on one side of a street and the row behind it, which is what makes
/// the difference between a village and a hamlet of three farms spread over the same ground.
pub const BUILT_UP_DENSITY_RADIUS_M: f64 = 100.0;

/// Houses within [`BUILT_UP_DENSITY_RADIUS_M`] of a cell centre that make the cell built-up.
///
/// Five is a short row of houses. Two isolated farmhouses in a field stay country, and so does a
/// farm with its barn and its shed; a village core without a `landuse=residential` polygon, or a
/// `landuse` polygon that leaves out the street the road runs along, stays town.
pub const BUILT_UP_MIN_BUILDINGS: usize = 5;

/// Radius around a settlement label where the lower count below applies, in metres.
///
/// The label sits on the village square and the houses run a street or two out of it: a hamlet of
/// two houses and a church is a village, and nothing else in the map says so.
pub const BUILT_UP_PLACE_RADIUS_M: f64 = 150.0;

/// Houses within [`BUILT_UP_DENSITY_RADIUS_M`] of a cell centre inside a settlement label's radius
/// that make the cell built-up.
///
/// Two: a house and the one across the lane. Zero or one is a label on an empty square, or a farm
/// that carries the name of the place it is nearest to, and it is not a village.
pub const BUILT_UP_MIN_BUILDINGS_AT_PLACE: usize = 2;

/// Houses within [`BUILT_UP_DENSITY_RADIUS_M`] of a cell centre that a street of the built-up
/// classes runs through before the cell is built-up.
///
/// Two again, and the street tag is the other half of the answer: `highway=residential` is a street
/// in a residential area, and a housing estate of detached houses is built-up even where the houses
/// stand a hundred metres apart and the count alone would read it as country.
pub const BUILT_UP_MIN_BUILDINGS_AT_STREET: usize = 2;

/// The built-up area of one scene: the rings that say where a road is a street.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BuiltUp {
    /// Closed rings in local metres `[x, z]`, the mapped ones first, each outline once.
    rings: Vec<Vec<[f64; 2]>>,
    /// Rings that came from a polygon the map drew (`landuse=*`, `place=*` areas).
    mapped_rings: usize,
    /// Rings derived from the houses of the scene.
    derived_rings: usize,
}

impl BuiltUp {
    /// The rings, in local metres. Each one is closed by the caller's own ring test, which is why
    /// the first point is not repeated at the end.
    pub fn rings(&self) -> &[Vec<[f64; 2]>] {
        &self.rings
    }

    /// Rings that came from a polygon the map drew.
    pub fn mapped_rings(&self) -> usize {
        self.mapped_rings
    }

    /// Rings derived from the houses.
    pub fn derived_rings(&self) -> usize {
        self.derived_rings
    }

    /// Whether nothing at all is built up in the scene.
    pub fn is_empty(&self) -> bool {
        self.rings.is_empty()
    }

    /// Whether `(x, z)` falls inside one of the rings.
    pub fn contains(&self, x: f64, z: f64) -> bool {
        self.rings.iter().any(|ring| point_in_ring(x, z, ring))
    }
}

/// The built-up area of `osm`: what the map drew, and what its houses say.
pub fn built_up_areas(osm: &OsmData) -> BuiltUp {
    let mut rings: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut mapped_rings = 0_usize;

    // What the map drew first: a mapped `landuse` is the answer, not a hint.
    let mut seen: BTreeSet<[u64; 5]> = BTreeSet::new();
    for ring in osm.urban_areas.iter() {
        if ring.len() >= 3 && seen.insert(ring_key(ring)) {
            rings.push(ring.clone());
            mapped_rings += 1;
        }
    }
    let buildings = BuildingGrid::new(&osm.buildings);
    for zone in &osm.land_cover {
        if zone.kind != LandCoverKind::Urban || zone.polygon.len() < 3 {
            continue;
        }
        // An empty industrial estate is drawn as an area of bare ground with a road through it;
        // only one with buildings in it is built-up. Same rule as the built-up test of the signs.
        if !buildings.any_inside(&zone.polygon) || !seen.insert(ring_key(&zone.polygon)) {
            continue;
        }
        rings.push(zone.polygon.clone());
        mapped_rings += 1;
    }

    let cells = built_up_cells(osm, &buildings);
    let derived = outlines(&cells);
    let derived_rings = derived.len();
    rings.extend(derived);

    BuiltUp {
        rings,
        mapped_rings,
        derived_rings,
    }
}

/// A hash-free identity for a ring: the bits of its box and its point count. Two rings that share
/// it are the same polygon for every purpose this module has, and one of them is dropped.
fn ring_key(ring: &[[f64; 2]]) -> [u64; 5] {
    let mut key = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for point in ring {
        key[0] = key[0].min(point[0]);
        key[1] = key[1].min(point[1]);
        key[2] = key[2].max(point[0]);
        key[3] = key[3].max(point[1]);
    }
    [
        key[0].to_bits(),
        key[1].to_bits(),
        key[2].to_bits(),
        key[3].to_bits(),
        ring.len() as u64,
    ]
}

/// The cells of the grid that are built-up, for the houses alone.
fn built_up_cells(osm: &OsmData, buildings: &BuildingGrid) -> BTreeSet<(i64, i64)> {
    // Settlements the map names, and the streets it calls residential: both lower the count of
    // houses a cell needs.
    let mut places: Vec<(f64, f64)> = Vec::new();
    for area in &osm.place_areas {
        if matches!(area.kind.as_str(), "city" | "town" | "village" | "hamlet") {
            places.push((area.x, area.z));
        }
    }
    let mut place_cells: BTreeSet<(i64, i64)> = BTreeSet::new();
    for (x, z) in &places {
        for cell in cells_within(*x, *z, BUILT_UP_PLACE_RADIUS_M) {
            place_cells.insert(cell);
        }
    }
    let mut street_cells: BTreeSet<(i64, i64)> = BTreeSet::new();
    for way in &osm.ways {
        if way.highway != HighwayKind::Residential || way.coords.len() < 2 {
            continue;
        }
        let tag = way
            .tags
            .get("highway")
            .map(|value| value.trim().to_ascii_lowercase());
        if !matches!(tag.as_deref(), Some("residential" | "living_street"))
            || way
                .tags
                .get("area")
                .is_some_and(|v| !v.trim().eq_ignore_ascii_case("no"))
        {
            continue;
        }
        for cell in cells_along(&way.coords) {
            street_cells.insert(cell);
        }
    }

    // A cell is a candidate when a house stands in it or in the ring of cells around it: the
    // houses that make the last cell of a village town are the ones behind it, not inside it.
    let mut candidates: BTreeSet<(i64, i64)> = BTreeSet::new();
    for (cx, cz) in buildings.cells.keys() {
        for dz in -1..=1 {
            for dx in -1..=1 {
                candidates.insert((cx + dx, cz + dz));
            }
        }
    }
    candidates.extend(place_cells.iter().copied());
    candidates.extend(street_cells.iter().copied());

    candidates
        .into_iter()
        .filter(|cell| {
            let (x, z) = cell_centre(*cell);
            let houses = buildings.count_within(x, z, BUILT_UP_DENSITY_RADIUS_M);
            houses >= BUILT_UP_MIN_BUILDINGS
                || (place_cells.contains(cell) && houses >= BUILT_UP_MIN_BUILDINGS_AT_PLACE)
                || (street_cells.contains(cell) && houses >= BUILT_UP_MIN_BUILDINGS_AT_STREET)
        })
        .collect()
}

/// The cells whose centre lies within `radius_m` of `(x, z)`.
fn cells_within(x: f64, z: f64, radius_m: f64) -> Vec<(i64, i64)> {
    let mut out = Vec::new();
    let (c0, c1) = cell_span(x, z, radius_m);
    for cz in c0.1..=c1.1 {
        for cx in c0.0..=c1.0 {
            let (px, pz) = cell_centre((cx, cz));
            if (px - x).squared() + (pz - z).squared() <= radius_m.squared() {
                out.push((cx, cz));
            }
        }
    }
    out
}

/// The cells a polyline runs through, sampled every half cell so no cell of the line is skipped.
fn cells_along(points: &[[f64; 2]]) -> Vec<(i64, i64)> {
    let mut out = Vec::new();
    let step = BUILT_UP_CELL_M * 0.5;
    for pair in points.windows(2) {
        let (ax, az) = (pair[0][0], pair[0][1]);
        let (bx, bz) = (pair[1][0], pair[1][1]);
        let len = (bx - ax).hypot(bz - az);
        let steps = ((len / step).ceil() as usize).clamp(1, 4096);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            out.push(cell_of(ax + (bx - ax) * t, az + (bz - az) * t));
        }
    }
    out
}

/// The cells of a square around `(x, z)` that covers `radius_m`, as inclusive index pairs.
fn cell_span(x: f64, z: f64, radius_m: f64) -> ((i64, i64), (i64, i64)) {
    (
        cell_of(x - radius_m, z - radius_m),
        cell_of(x + radius_m, z + radius_m),
    )
}

fn cell_of(x: f64, z: f64) -> (i64, i64) {
    (
        (x / BUILT_UP_CELL_M).floor() as i64,
        (z / BUILT_UP_CELL_M).floor() as i64,
    )
}

fn cell_centre(cell: (i64, i64)) -> (f64, f64) {
    (
        (cell.0 as f64 + 0.5) * BUILT_UP_CELL_M,
        (cell.1 as f64 + 0.5) * BUILT_UP_CELL_M,
    )
}

/// The houses of the scene in a grid of cells, so counting the ones around a point reads a handful
/// of cells instead of every footprint.
struct BuildingGrid<'a> {
    buildings: &'a [crate::types::BuildingFootprint],
    /// Building indices per cell, each one in every cell its box touches.
    cells: BTreeMap<(i64, i64), Vec<u32>>,
}

impl<'a> BuildingGrid<'a> {
    fn new(buildings: &'a [crate::types::BuildingFootprint]) -> Self {
        let mut cells: BTreeMap<(i64, i64), Vec<u32>> = BTreeMap::new();
        for (index, building) in buildings.iter().enumerate() {
            if building.polygon.is_empty() {
                continue;
            }
            let (low, high) = polygon_span(&building.polygon);
            for cz in low.1..=high.1 {
                for cx in low.0..=high.0 {
                    cells.entry((cx, cz)).or_default().push(index as u32);
                }
            }
        }
        Self { buildings, cells }
    }

    /// Number of houses within `radius_m` of `(x, z)`: one that covers the point counts, and so
    /// does one with a corner inside the radius, which is what a façade facing the road is.
    ///
    /// A footprint whose box crosses a cell border is listed in every cell it touches, so the
    /// houses that pass are collected first and counted once: a house on the corner of four cells
    /// is one house.
    fn count_within(&self, x: f64, z: f64, radius_m: f64) -> usize {
        let radius_sq = radius_m.squared();
        let (low, high) = cell_span(x, z, radius_m);
        let mut found: BTreeSet<u32> = BTreeSet::new();
        for cz in low.1..=high.1 {
            for cx in low.0..=high.0 {
                let Some(ids) = self.cells.get(&(cx, cz)) else {
                    continue;
                };
                for &index in ids {
                    if found.contains(&index) {
                        continue;
                    }
                    let building = &self.buildings[index as usize];
                    if building
                        .polygon
                        .iter()
                        .any(|p| (p[0] - x).squared() + (p[1] - z).squared() <= radius_sq)
                        || (building.polygon.len() >= 3 && point_in_ring(x, z, &building.polygon))
                    {
                        found.insert(index);
                    }
                }
            }
        }
        found.len()
    }

    /// Whether any house of the scene stands inside `polygon`.
    fn any_inside(&self, polygon: &[[f64; 2]]) -> bool {
        let (low, high) = polygon_span(polygon);
        for cz in low.1..=high.1 {
            for cx in low.0..=high.0 {
                let Some(ids) = self.cells.get(&(cx, cz)) else {
                    continue;
                };
                for &index in ids {
                    let building = &self.buildings[index as usize];
                    if building
                        .polygon
                        .iter()
                        .any(|p| point_in_ring(p[0], p[1], polygon))
                    {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// The cell span of a polygon's box.
fn polygon_span(polygon: &[[f64; 2]]) -> ((i64, i64), (i64, i64)) {
    let mut low = (f64::INFINITY, f64::INFINITY);
    let mut high = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for point in polygon {
        low.0 = low.0.min(point[0]);
        low.1 = low.1.min(point[1]);
        high.0 = high.0.max(point[0]);
        high.1 = high.1.max(point[1]);
    }
    (cell_of(low.0, low.1), cell_of(high.0, high.1))
}

/// Whether `(x, z)` lies inside `ring`.
fn point_in_ring(x: f64, z: f64, ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, zi) = (ring[i][0], ring[i][1]);
        let (xj, zj) = (ring[j][0], ring[j][1]);
        if (zi > z) != (zj > z) {
            let x_cross = xi + (z - zi) * (xj - xi) / (zj - zi);
            if x < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// One closed outline per cluster of built-up cells, walls merged into straight runs.
///
/// The boundary of the union of the cells is walked on the lattice of cell corners: every side of a
/// cell whose neighbour across it is not built-up belongs to the outline, and the sides are chained
/// head to tail. Loops that come out clockwise are holes in a cluster — the park inside a town —
/// and are dropped: the ground of a town is the town, and a hole would cost a ring test per query
/// for a square of grass.
fn outlines(cells: &BTreeSet<(i64, i64)>) -> Vec<Vec<[f64; 2]>> {
    if cells.is_empty() {
        return Vec::new();
    }
    // Sides of the boundary, oriented so the interior of the cell is on the left.
    let mut sides: Vec<((i64, i64), (i64, i64))> = Vec::new();
    let mut from: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    let has = |cell: (i64, i64)| cells.contains(&cell);
    for &(cx, cz) in cells.iter() {
        let mut boundary = |a: (i64, i64), b: (i64, i64), outside: (i64, i64)| {
            if has(outside) {
                return;
            }
            from.entry(a).or_default().push(sides.len());
            sides.push((a, b));
        };
        boundary((cx, cz), (cx + 1, cz), (cx, cz - 1));
        boundary((cx + 1, cz), (cx + 1, cz + 1), (cx + 1, cz));
        boundary((cx + 1, cz + 1), (cx, cz + 1), (cx, cz + 1));
        boundary((cx, cz + 1), (cx, cz), (cx - 1, cz));
    }

    let mut used = vec![false; sides.len()];
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let starts: Vec<(i64, i64)> = from.keys().copied().collect();
    for start in starts {
        loop {
            let Some(first) = next_side(&sides, &from, &used, start, None) else {
                break;
            };
            let mut points: Vec<(i64, i64)> = Vec::new();
            let mut point = start;
            let mut side = first;
            loop {
                used[side] = true;
                points.push(sides[side].0);
                let end = sides[side].1;
                // The direction of the side just walked, which the next one is chosen against.
                let direction = (end.0 - point.0, end.1 - point.1);
                point = end;
                if point == start {
                    break;
                }
                let Some(next) = next_side(&sides, &from, &used, point, Some(direction)) else {
                    break;
                };
                side = next;
            }
            if points.len() < 4 {
                continue;
            }
            let points = merge_collinear(&points);
            if points.len() < 4 || signed_area(&points) <= 0.0 {
                continue;
            }
            loops.push(
                points
                    .into_iter()
                    .map(|(px, pz)| [px as f64 * BUILT_UP_CELL_M, pz as f64 * BUILT_UP_CELL_M])
                    .collect(),
            );
        }
    }
    // One order for the outlines, so two runs of the same scene write the same rings: the box of
    // each one, then the number of points.
    loops.sort_by(|a, b| {
        let key = |ring: &Vec<[f64; 2]>| {
            let (low, high) = polygon_span(ring);
            (low, high, ring.len())
        };
        let (al, ah, an) = key(a);
        let (bl, bh, bn) = key(b);
        (al, ah, an).cmp(&(bl, bh, bn))
    });
    loops
}

/// The side of the boundary to walk from `point`, given the direction the walk arrived in: straight
/// on first, then the sharpest turn to the right, then to the left. Two cells that touch only at a
/// corner leave two sides to choose from; turning right keeps each of them its own loop.
fn next_side(
    sides: &[((i64, i64), (i64, i64))],
    from: &BTreeMap<(i64, i64), Vec<usize>>,
    used: &[bool],
    point: (i64, i64),
    direction: Option<(i64, i64)>,
) -> Option<usize> {
    let here = from.get(&point)?;
    let Some(dir) = direction else {
        // No direction yet: the first unused side in the order the map holds it.
        return here.iter().copied().find(|&index| !used[index]);
    };
    for wanted in [dir, (dir.1, -dir.0), (-dir.1, dir.0), (-dir.0, -dir.1)] {
        for &index in here.iter() {
            if used[index] {
                continue;
            }
            let (start, end) = sides[index];
            if end.0 - start.0 == wanted.0 && end.1 - start.1 == wanted.1 {
                return Some(index);
            }
        }
    }
    here.iter().copied().find(|&index| !used[index])
}

/// Drops the points of a rectilinear loop that only continue the wall of the one before.
fn merge_collinear(points: &[(i64, i64)]) -> Vec<(i64, i64)> {
    let n = points.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let previous = points[(i + n - 1) % n];
        let current = points[i];
        let next = points[(i + 1) % n];
        let incoming = (current.0 - previous.0, current.1 - previous.1);
        let outgoing = (next.0 - current.0, next.1 - current.1);
        if incoming == outgoing {
            continue;
        }
        out.push(current);
    }
    out
}

/// Twice the signed area of a lattice loop: positive when it turns the same way as a cell outline,
/// which is what tells an outline from a hole.
fn signed_area(points: &[(i64, i64)]) -> f64 {
    let n = points.len();
    let mut sum = 0_i64;
    for i in 0..n {
        let (x0, z0) = points[i];
        let (x1, z1) = points[(i + 1) % n];
        sum += x0 * z1 - x1 * z0;
    }
    sum as f64 * 0.5
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{BuildingFootprint, LandCoverZone, PlaceArea, RoadWay, SurfaceType};

    fn house(id: i64, x: f64, z: f64) -> BuildingFootprint {
        BuildingFootprint {
            id,
            polygon: vec![
                [x - 4.0, z - 3.0],
                [x + 4.0, z - 3.0],
                [x + 4.0, z + 3.0],
                [x - 4.0, z + 3.0],
            ],
            height_m: 7.0,
            levels: Some(2),
            kind: "house".to_string(),
            name: None,
            amenity_or_shop: None,
            roof_shape: None,
            building_colour: None,
            roof_colour: None,
            building_material: None,
        }
    }

    fn street(id: i64, points: Vec<[f64; 2]>, highway: &str) -> RoadWay {
        let mut tags = std::collections::HashMap::new();
        tags.insert("highway".to_string(), highway.to_string());
        RoadWay {
            id,
            node_ids: Vec::new(),
            coords: points,
            highway: HighwayKind::from_osm_tag(highway),
            lanes: None,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: Default::default(),
            layer: 0,
            tunnel: false,
            surface_type: SurfaceType::Asphalt,
            name: None,
            maxspeed_kmh: None,
            tags,
        }
    }

    /// Two rows of houses along a lane and no `landuse` anywhere: the map has drawn a village.
    #[test]
    fn a_village_of_houses_and_no_landuse_is_built_up() {
        let mut osm = OsmData::empty(40.0, -3.0);
        let mut id = 1;
        for i in 0..20 {
            let x = 40.0 + (i % 10) as f64 * 22.0;
            let z = if i < 10 { 40.0 } else { 78.0 };
            osm.buildings.push(house(id, x, z));
            id += 1;
        }
        let built_up = built_up_areas(&osm);
        assert!(
            built_up.derived_rings() >= 1,
            "a row of houses is a village: {:?}",
            built_up.rings()
        );
        assert!(
            built_up.contains(140.0, 60.0),
            "the lane between the two rows is inside the village"
        );
        assert!(
            !built_up.contains(-400.0, -400.0),
            "the field behind it is not"
        );
        assert_eq!(
            built_up.mapped_rings(),
            0,
            "nothing was mapped as a village"
        );
    }

    /// A farmhouse, its barn, a shed, and nothing else for a kilometre: the map has drawn a farm.
    #[test]
    fn an_isolated_farm_is_not_built_up() {
        let mut osm = OsmData::empty(40.0, -3.0);
        osm.buildings.push(house(1, 0.0, 0.0));
        osm.buildings.push(house(2, 30.0, 0.0));
        osm.buildings.push(house(3, 0.0, 34.0));
        let built_up = built_up_areas(&osm);
        assert!(built_up.is_empty(), "{:?}", built_up.rings());
        assert!(!built_up.contains(12.0, 12.0));
    }

    /// A stage that starts inside a village leaves its houses behind the start line, and the map
    /// names the place: a hamlet of two houses and a church is a village even without the count.
    #[test]
    fn a_named_hamlet_of_two_houses_is_built_up() {
        let mut osm = OsmData::empty(40.0, -3.0);
        // Two houses and no more for a kilometre: a count alone would read country.
        osm.buildings.push(house(1, 10.0, 10.0));
        osm.buildings.push(house(2, 13.0, 44.0));
        assert!(
            built_up_areas(&osm).is_empty(),
            "two houses on their own are not a village"
        );

        // The same two houses, with the map saying a village is there.
        osm.place_areas.push(PlaceArea {
            id: 7,
            kind: "hamlet".to_string(),
            name: "Aldea".to_string(),
            x: 12.0,
            z: 27.0,
        });
        let built_up = built_up_areas(&osm);
        assert!(
            built_up.derived_rings() >= 1,
            "the label makes it a village: {:?}",
            built_up.rings()
        );
        assert!(built_up.contains(12.0, 27.0), "the square of the hamlet");
        assert!(!built_up.contains(900.0, 27.0), "the field beyond it");
    }

    /// A housing estate of detached houses: the street classes are the map saying the road is a
    /// street, so two houses are enough.
    #[test]
    fn a_residential_street_with_two_houses_is_built_up() {
        let mut osm = OsmData::empty(40.0, -3.0);
        osm.buildings.push(house(1, 10.0, 10.0));
        osm.buildings.push(house(2, 10.0, 170.0));
        osm.ways.push(street(
            100,
            vec![[10.0, -40.0], [10.0, 260.0]],
            "residential",
        ));
        let built_up = built_up_areas(&osm);
        assert!(
            built_up.derived_rings() >= 1,
            "a street of the built-up classes with houses is a street: {:?}",
            built_up.rings()
        );
        assert!(
            built_up.contains(10.0, 90.0),
            "the street between the houses"
        );

        // The same lane tagged as a country road is not: no count reaches the threshold.
        let mut country = OsmData::empty(40.0, -3.0);
        country.buildings.push(house(1, 10.0, 10.0));
        country.buildings.push(house(2, 10.0, 170.0));
        country.ways.push(street(
            100,
            vec![[10.0, -40.0], [10.0, 260.0]],
            "unclassified",
        ));
        assert!(
            built_up_areas(&country).is_empty(),
            "an unclassified lane with two farms on it is country"
        );
    }

    /// A mapped `landuse=residential` is the answer, and it comes with the derived ones.
    #[test]
    fn a_mapped_landuse_ring_is_kept_as_it_is() {
        let mut osm = OsmData::empty(40.0, -3.0);
        osm.urban_areas
            .push(vec![[0.0, 0.0], [200.0, 0.0], [200.0, 200.0], [0.0, 200.0]]);
        let built_up = built_up_areas(&osm);
        assert_eq!(built_up.mapped_rings(), 1);
        assert!(built_up.contains(100.0, 100.0));
        assert!(!built_up.contains(400.0, 100.0));
    }

    /// An industrial estate drawn as an area and with no buildings in it is bare ground with a
    /// road through it; one with buildings is built-up.
    #[test]
    fn an_empty_industrial_estate_is_not_built_up() {
        let mut osm = OsmData::empty(40.0, -3.0);
        let estate = vec![[0.0, 0.0], [600.0, 0.0], [600.0, 600.0], [0.0, 600.0]];
        osm.land_cover.push(LandCoverZone {
            id: 5,
            polygon: estate.clone(),
            kind: LandCoverKind::Urban,
            name: None,
        });
        let built_up = built_up_areas(&osm);
        assert!(built_up.is_empty(), "{:?}", built_up.rings());

        osm.buildings.push(house(1, 300.0, 300.0));
        let built_up = built_up_areas(&osm);
        assert_eq!(built_up.mapped_rings(), 1);
        assert!(built_up.contains(300.0, 300.0));
    }

    /// The outline of a block of cells is its border, with the walls of the block merged.
    #[test]
    fn the_outline_of_a_block_of_cells_is_its_border() {
        let mut cells = BTreeSet::new();
        for cx in 0..3 {
            for cz in 0..2 {
                cells.insert((cx, cz));
            }
        }
        let rings = outlines(&cells);
        assert_eq!(rings.len(), 1, "{rings:?}");
        let ring = &rings[0];
        assert_eq!(ring.len(), 4, "a rectangle is four walls: {ring:?}");
        assert_eq!(ring[0], [0.0, 0.0]);
        assert_eq!(ring[1], [150.0, 0.0]);
        assert_eq!(ring[2], [150.0, 100.0]);
        assert_eq!(ring[3], [0.0, 100.0]);
    }

    /// An L of cells has six walls, and a hole is filled: the ground of a town is the town.
    #[test]
    fn an_l_shape_and_a_hole_keep_one_outline_each() {
        let mut cells = BTreeSet::new();
        cells.insert((0, 0));
        cells.insert((0, 1));
        cells.insert((1, 0));
        let rings = outlines(&cells);
        assert_eq!(rings.len(), 1, "{rings:?}");
        assert_eq!(rings[0].len(), 6, "{:?}", rings[0]);

        // A ring of eight cells around one leaves a hole; the outline is still one ring.
        let mut ringed = BTreeSet::new();
        for cx in -1..=1 {
            for cz in -1..=1 {
                if (cx, cz) != (0, 0) {
                    ringed.insert((cx, cz));
                }
            }
        }
        let rings = outlines(&ringed);
        assert_eq!(rings.len(), 1, "the hole is filled: {rings:?}");
        assert_eq!(
            rings[0].len(),
            4,
            "the outside of the block: {:?}",
            rings[0]
        );
    }

    /// Two cells that touch only at a corner are both inside the built-up area, and the field
    /// around the corner is not: whichever way the boundary is walked, the ring test answers the
    /// same.
    #[test]
    fn cells_that_touch_at_a_corner_cover_both_and_no_field() {
        let mut cells = BTreeSet::new();
        cells.insert((0, 0));
        cells.insert((1, 1));
        let rings = outlines(&cells);
        assert!(!rings.is_empty(), "the cells are somewhere");
        let inside = |x: f64, z: f64| rings.iter().any(|ring| point_in_ring(x, z, ring));
        assert!(inside(25.0, 25.0), "the first cell: {rings:?}");
        assert!(inside(75.0, 75.0), "the second cell: {rings:?}");
        assert!(
            !inside(75.0, 25.0),
            "the field beside the corner: {rings:?}"
        );
        assert!(!inside(25.0, 75.0), "and the other side of it: {rings:?}");
    }

    /// Two runs of the same scene derive the same rings, whatever order the houses arrived in.
    #[test]
    fn the_same_houses_derive_the_same_rings() {
        let mut forward = OsmData::empty(40.0, -3.0);
        let mut id = 1;
        for i in 0..30 {
            forward
                .buildings
                .push(house(id, (i % 6) as f64 * 24.0, (i / 6) as f64 * 26.0));
            id += 1;
        }
        let mut backward = forward.clone();
        backward.buildings.reverse();
        assert_eq!(
            built_up_areas(&forward).rings(),
            built_up_areas(&backward).rings()
        );
    }

    #[test]
    fn collinear_walls_of_a_loop_are_one_wall() {
        let merged = merge_collinear(&[(0, 0), (1, 0), (2, 0), (2, 1), (0, 1)]);
        assert_eq!(merged, vec![(0, 0), (2, 0), (2, 1), (0, 1)]);
    }
}
