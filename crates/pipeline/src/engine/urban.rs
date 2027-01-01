// SPDX-License-Identifier: AGPL-3.0-or-later

//! The built-up tests of the sign rules: town plates, urban speed limits and plate sizing.
//!
//! A stage box carries tens of thousands of houses, and the signs ask "is this point inside a
//! town?" once per route sample and once per mapped feature. Walking every footprint for each of
//! those points put the props stage in the seconds; the index below puts each footprint in every
//! grid cell its box (grown by the widest reach a query can ask for) touches, so a query only
//! looks at the houses that can be within reach. The answers are the same ones the linear scan
//! gave.

use std::collections::HashMap;

use terracorsa_road_solver::square::Squared;

use terracorsa_core_geo::types::{BuildingFootprint, LandCoverKind, OsmData};

use super::{point_in_polygon_xz, CenterlineSample, SolvedTrack};

/// Building distance that already counts as an urban street for DGT plate sizing.
const URBAN_BUILDING_RADIUS_M: f64 = 60.0;
/// Neighbourhood radius (m) and minimum building count for an unzoned cluster to count as urban.
/// Two isolated houses in a field stay rural; a dense village core without a `landuse=residential`
/// polygon (or a gap in one) stays urban.
const URBAN_DENSITY_RADIUS_M: f64 = 85.0;
const URBAN_DENSITY_MIN_BUILDINGS: usize = 6;
/// Maximum gap (m) along the solved route between two urban stretches that is bridged so an
/// unzoned arterial intersection inside town does not emit a false town-exit + 90.
const URBAN_GAP_BRIDGE_M: f64 = 160.0;
/// Minimum urban stretch length (m) along the solved route to post `S-500` / `S-510`; avoids
/// clipping a tiny corner of a village polygon at the edge of the route.
const URBAN_MIN_STRETCH_M: f64 = 75.0;
/// Step (m) of the walk that measures how far a built-up area runs past an end of the route.
const URBAN_EXTENT_STEP_M: f64 = 5.0;
/// Side of the cells of the index: the widest reach a query asks for, so a query only has to read
/// the cell the point falls in.
const INDEX_CELL_M: f64 = URBAN_DENSITY_RADIUS_M;

/// The buildings, the `landuse=residential` rings and the urban land cover of a stage, each one
/// indexed by position so the built-up tests read a handful of candidates instead of all of them.
pub(super) struct UrbanIndex<'a> {
    buildings: &'a [BuildingFootprint],
    /// Building ids per cell, each one repeated in every cell its box grown by [`INDEX_CELL_M`]
    /// touches.
    building_cells: HashMap<(i32, i32), Vec<u32>>,
    /// The village rings: a point inside one is town.
    rings: Polygons<'a>,
    /// The urban land cover of the map: it only counts with buildings around it.
    urban_zones: Polygons<'a>,
    has_buildings: bool,
}

/// A set of polygons in a grid, so a point only tests the ones whose box covers it.
struct Polygons<'a> {
    cells: HashMap<(i32, i32), Vec<u32>>,
    polygons: Vec<&'a [[f64; 2]]>,
}

impl<'a> Polygons<'a> {
    fn new(polygons: Vec<&'a [[f64; 2]]>) -> Self {
        let mut cells: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (index, polygon) in polygons.iter().enumerate() {
            if polygon.len() < 3 {
                continue;
            }
            let (c0x, c1x, c0z, c1z) = cell_span(box_of(polygon), 0.0);
            for cx in c0x..=c1x {
                for cz in c0z..=c1z {
                    cells.entry((cx, cz)).or_default().push(index as u32);
                }
            }
        }
        Self { cells, polygons }
    }

    /// Whether `(x, z)` lies inside one of the polygons.
    fn contains(&self, x: f64, z: f64) -> bool {
        let Some(ids) = self.cells.get(&cell_of(x, z)) else {
            return false;
        };
        ids.iter().any(|&index| {
            let polygon = self.polygons[index as usize];
            point_in_polygon_xz(x, z, polygon)
        })
    }
}

fn cell_of(x: f64, z: f64) -> (i32, i32) {
    ((x / INDEX_CELL_M).floor() as i32, (z / INDEX_CELL_M).floor() as i32)
}

/// The cells a box grown by `pad_m` touches.
fn cell_span(box_m: [f64; 4], pad_m: f64) -> (i32, i32, i32, i32) {
    let (c0x, c0z) = cell_of(box_m[0] - pad_m, box_m[1] - pad_m);
    let (c1x, c1z) = cell_of(box_m[2] + pad_m, box_m[3] + pad_m);
    (c0x, c1x, c0z, c1z)
}

/// `[min_x, min_z, max_x, max_z]` of a polygon.
fn box_of(polygon: &[[f64; 2]]) -> [f64; 4] {
    let mut out = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for point in polygon {
        out[0] = out[0].min(point[0]);
        out[1] = out[1].min(point[1]);
        out[2] = out[2].max(point[0]);
        out[3] = out[3].max(point[1]);
    }
    out
}

/// Whether any vertex of `building` is within `radius_sq` of `(x, z)`, or the building covers it.
fn building_touches_radius(b: &BuildingFootprint, x: f64, z: f64, radius_sq: f64) -> bool {
    b.polygon
        .iter()
        .any(|p| (p[0] - x).squared() + (p[1] - z).squared() <= radius_sq)
        || (b.polygon.len() >= 3 && point_in_polygon_xz(x, z, &b.polygon))
}

impl<'a> UrbanIndex<'a> {
    /// Indexes the built-up data of `osm`.
    pub(super) fn new(osm: &'a OsmData) -> Self {
        let mut building_cells: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (index, building) in osm.buildings.iter().enumerate() {
            if building.polygon.is_empty() {
                continue;
            }
            let (c0x, c1x, c0z, c1z) = cell_span(box_of(&building.polygon), INDEX_CELL_M);
            for cx in c0x..=c1x {
                for cz in c0z..=c1z {
                    building_cells
                        .entry((cx, cz))
                        .or_default()
                        .push(index as u32);
                }
            }
        }
        let rings = Polygons::new(
            osm.urban_areas
                .iter()
                .map(|ring| ring.as_slice())
                .collect(),
        );
        let urban_zones = Polygons::new(
            osm.land_cover
                .iter()
                .filter(|zone| zone.kind == LandCoverKind::Urban)
                .map(|zone| zone.polygon.as_slice())
                .collect(),
        );
        Self {
            buildings: &osm.buildings,
            building_cells,
            rings,
            urban_zones,
            has_buildings: !osm.buildings.is_empty(),
        }
    }

    /// Number of buildings within `radius_m` of `(x, z)`.
    fn count_buildings_within(&self, x: f64, z: f64, radius_m: f64) -> usize {
        let radius_sq = radius_m * radius_m;
        let Some(ids) = self.building_cells.get(&cell_of(x, z)) else {
            return 0;
        };
        ids.iter()
            .filter(|&&index| {
                building_touches_radius(&self.buildings[index as usize], x, z, radius_sq)
            })
            .count()
    }

    /// Whether a building stands within `radius_m` of `(x, z)`.
    fn any_building_within(&self, x: f64, z: f64, radius_m: f64) -> bool {
        let radius_sq = radius_m * radius_m;
        let Some(ids) = self.building_cells.get(&cell_of(x, z)) else {
            return false;
        };
        ids.iter().any(|&index| {
            building_touches_radius(&self.buildings[index as usize], x, z, radius_sq)
        })
    }

    /// Whether `(x, z)` is inside a building or within `margin_m` of one of its walls. The whole
    /// footprint counts, not just its vertices: a plate may not lean on a wall.
    pub(super) fn point_inside_building(&self, x: f64, z: f64, margin_m: f64) -> bool {
        let margin_sq = margin_m * margin_m;
        let Some(ids) = self.building_cells.get(&cell_of(x, z)) else {
            return false;
        };
        ids.iter().any(|&index| {
            let polygon = &self.buildings[index as usize].polygon;
            polygon.len() >= 3
                && (point_in_polygon_xz(x, z, polygon)
                    || polygon.windows(2).any(|wall| {
                        super::point_segment_distance_sq(
                            x,
                            z,
                            [wall[0][0], wall[0][1]],
                            [wall[1][0], wall[1][1]],
                        ) <= margin_sq
                    }))
        })
    }

    /// The village itself: `landuse=residential` rings, urban land-cover zones with buildings
    /// (filtering out empty industrial estates), or a dense cluster of buildings
    /// (`>= URBAN_DENSITY_MIN_BUILDINGS` within `URBAN_DENSITY_RADIUS_M`).
    fn is_urban_area(&self, x: f64, z: f64) -> bool {
        if self.rings.contains(x, z) {
            return true;
        }
        let density = self.count_buildings_within(x, z, URBAN_DENSITY_RADIUS_M);
        if density >= URBAN_DENSITY_MIN_BUILDINGS {
            return true;
        }
        let in_urban_landcover = self.urban_zones.contains(x, z);
        in_urban_landcover && (!self.has_buildings || density >= 3)
    }

    /// Every building vertex counts, and the whole `landuse=residential` polygon counts: a house
    /// whose first vertex is far away but whose back wall is next to the road still makes it urban.
    pub(super) fn point_is_urban(&self, x: f64, z: f64) -> bool {
        self.any_building_within(x, z, URBAN_BUILDING_RADIUS_M) || self.is_urban_area(x, z)
    }

    /// Per-sample urban flag along `solved.centerline`, bridging short non-urban gaps (`<= 160 m`)
    /// between urban stretches and dropping tiny edge clips (`< 75 m`).
    pub(super) fn route_flags(&self, solved: &SolvedTrack) -> Vec<bool> {
        let cl = &solved.centerline;
        let mut flags: Vec<bool> = cl
            .iter()
            .map(|s| self.is_urban_area(s.pos.x, s.pos.z))
            .collect();
        let n = flags.len();
        let mut i = 0;
        while i < n {
            if !flags[i] {
                let start = i;
                while i < n && !flags[i] {
                    i += 1;
                }
                let end = i;
                if start > 0 && end < n {
                    let gap = cl[end].distance_m - cl[start - 1].distance_m;
                    if gap <= URBAN_GAP_BRIDGE_M {
                        for flag in &mut flags[start..end] {
                            *flag = true;
                        }
                    }
                }
            } else {
                i += 1;
            }
        }
        let mut j = 0;
        while j < n {
            if flags[j] {
                let start = j;
                while j < n && flags[j] {
                    j += 1;
                }
                let end = j;
                let span = cl[end - 1].distance_m - cl[start].distance_m;
                // A stretch that runs off an end of the route keeps going in the polygon the stage
                // stops in, so its length is the run along the route plus what the built-up area
                // carries past that end. Measuring only the part inside the stage would read a
                // village the stage starts in the middle of as a 30 m clip and drop its fin de
                // poblado.
                let runs_off_start = start == 0;
                let runs_off_end = end == n;
                let length = if runs_off_start && runs_off_end {
                    span
                } else if runs_off_start {
                    span + self.extent_beyond_route(cl, true)
                } else if runs_off_end {
                    span + self.extent_beyond_route(cl, false)
                } else {
                    span
                };
                // A clip shorter than a village is not a village: it is the corner of a polygon the
                // route only grazes, and posting a fin de poblado there would put the exit plate of
                // a phantom town right after the entrance. A route shorter than that keeps its
                // flags.
                if length < URBAN_MIN_STRETCH_M && !(runs_off_start && runs_off_end) {
                    for flag in &mut flags[start..end] {
                        *flag = false;
                    }
                }
            } else {
                j += 1;
            }
        }
        flags
    }

    /// How far the built-up area goes on past an end of the route (`m`, at most
    /// [`URBAN_MIN_STRETCH_M`]), walking away from it along the direction the route leaves in.
    fn extent_beyond_route(&self, cl: &[CenterlineSample], at_start: bool) -> f64 {
        let (end, reference) = if at_start {
            match (cl.first(), cl.get(1)) {
                (Some(end), Some(reference)) => (end, reference),
                _ => return 0.0,
            }
        } else {
            match (cl.last(), cl.len().checked_sub(2).and_then(|i| cl.get(i))) {
                (Some(end), Some(reference)) => (end, reference),
                _ => return 0.0,
            }
        };
        let dx = end.pos.x - reference.pos.x;
        let dz = end.pos.z - reference.pos.z;
        let len = dx.hypot(dz);
        if len < 1e-6 {
            return 0.0;
        }
        let (ux, uz) = (dx / len, dz / len);
        let mut walked = 0.0;
        while walked < URBAN_MIN_STRETCH_M {
            walked = (walked + URBAN_EXTENT_STEP_M).min(URBAN_MIN_STRETCH_M);
            let x = end.pos.x + ux * walked;
            let z = end.pos.z + uz * walked;
            if !self.is_urban_area(x, z) {
                return walked - URBAN_EXTENT_STEP_M;
            }
        }
        walked
    }

    /// Whether a sign at `(x, z)` belongs to a town: it stands among buildings, on a residential
    /// street or inside an urban stretch of the route.
    pub(super) fn is_urban_sign(&self, solved: &SolvedTrack, x: f64, z: f64, flags: &[bool]) -> bool {
        if self.point_is_urban(x, z) {
            return true;
        }
        let Some(idx) = super::nearest_centerline_index(solved, x, z) else {
            return false;
        };
        let sample = &solved.centerline[idx];
        if matches!(
            sample.kind,
            super::SolverHighwayKind::Residential | super::SolverHighwayKind::Unclassified
        ) {
            return true;
        }
        let dist_sq = (sample.pos.x - x).squared() + (sample.pos.z - z).squared();
        if dist_sq <= 45.0 * 45.0 {
            return flags.get(idx).copied().unwrap_or(false);
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_core_geo::types::BuildingFootprint;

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

    /// The linear scan the index stands in for: every footprint, every query.
    fn brute_count(buildings: &[BuildingFootprint], x: f64, z: f64, radius_m: f64) -> usize {
        let radius_sq = radius_m * radius_m;
        buildings
            .iter()
            .filter(|b| building_touches_radius(b, x, z, radius_sq))
            .count()
    }

    fn brute_inside(buildings: &[BuildingFootprint], x: f64, z: f64, margin_m: f64) -> bool {
        let margin_sq = margin_m * margin_m;
        buildings.iter().any(|b| {
            b.polygon.len() >= 3
                && (point_in_polygon_xz(x, z, &b.polygon)
                    || b.polygon.windows(2).any(|wall| {
                        super::super::point_segment_distance_sq(
                            x,
                            z,
                            [wall[0][0], wall[0][1]],
                            [wall[1][0], wall[1][1]],
                        ) <= margin_sq
                    }))
        })
    }

    /// A town, a lone farmhouse and the empty field between them: the index has to answer exactly
    /// what a walk over every footprint answers, at every point of a grid that crosses all three.
    #[test]
    fn the_index_answers_like_a_walk_over_every_footprint() {
        let mut osm = terracorsa_core_geo::OsmData::empty(40.0, -3.0);
        let mut id = 1_i64;
        for gx in 0..24 {
            for gz in 0..24 {
                osm.buildings.push(house(
                    id,
                    gx as f64 * 26.0,
                    gz as f64 * 24.0,
                ));
                id += 1;
            }
        }
        // A farmhouse well clear of the town, so the far field must stay rural.
        osm.buildings.push(house(id, 1400.0, 1400.0));
        let index = UrbanIndex::new(&osm);

        for gx in -10..=70 {
            for gz in -10..=70 {
                let x = f64::from(gx) * 21.0;
                let z = f64::from(gz) * 21.0;
                assert_eq!(
                    index.count_buildings_within(x, z, URBAN_DENSITY_RADIUS_M),
                    brute_count(&osm.buildings, x, z, URBAN_DENSITY_RADIUS_M),
                    "count at ({x}, {z})"
                );
                assert_eq!(
                    index.point_inside_building(x, z, 0.35),
                    brute_inside(&osm.buildings, x, z, 0.35),
                    "footprint at ({x}, {z})"
                );
                assert_eq!(
                    index.point_is_urban(x, z),
                    brute_count(&osm.buildings, x, z, URBAN_BUILDING_RADIUS_M) > 0
                        || index.is_urban_area(x, z),
                    "urban at ({x}, {z})"
                );
            }
        }
        // The town core counts as town and the field between villages does not.
        assert!(index.point_is_urban(300.0, 300.0), "a dense grid is town");
        assert!(!index.point_is_urban(1000.0, 1000.0), "the open field is not");
        assert!(
            index.point_inside_building(1400.0, 1400.0, 0.35),
            "the lone farmhouse still counts"
        );
    }
}
