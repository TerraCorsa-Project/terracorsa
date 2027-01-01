// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Core geospatial data models for bounding boxes, grid tiling, OSM vector data,
//! and continuous elevation grids.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::error::{GeoError, Result};
use crate::square::Squared;
use crate::proj::LocalProjection;

/// Default tile cell size in meters used by [`BoundingBox::corridor_cells`].
pub const DEFAULT_CORRIDOR_CELL_SIZE_M: f64 = 500.0;

/// Geographic bounding box in WGS84 decimal degrees.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoundingBox {
    pub min_lat: f64,
    pub min_lon: f64,
    pub max_lat: f64,
    pub max_lon: f64,
}

/// Alias for [`BoundingBox`].
pub type GeoBBox = BoundingBox;

/// 2D point in projected local meter space (`[x_east_m, z_south_m]`).
pub type GeoPoint = [f64; 2];

/// A tiled sub-cell produced by [`BoundingBox::split_into_cells`] or [`BoundingBox::corridor_cells`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GridCell {
    pub row: usize,
    pub col: usize,
    pub bbox: BoundingBox,
    /// Local projected bounds `[min_x, min_z, max_x, max_z]` in meters relative to the parent bbox center.
    pub local_bounds: [f64; 4],
}

impl GridCell {
    /// Deterministic cell identifier matching `pipeline` / `ac-formats` tile naming (`tile_r{row}_c{col}`).
    pub fn tile_id(&self) -> String {
        format!("tile_r{}_c{}", self.row, self.col)
    }
}

impl BoundingBox {
    /// Creates and validates a geographic bounding box (`min_lat < max_lat`, `min_lon < max_lon`).
    pub fn new(min_lat: f64, min_lon: f64, max_lat: f64, max_lon: f64) -> Result<Self> {
        for (name, val) in [
            ("min_lat", min_lat),
            ("min_lon", min_lon),
            ("max_lat", max_lat),
            ("max_lon", max_lon),
        ] {
            if !val.is_finite() {
                return Err(GeoError::InvalidBbox(format!("{name} is not finite")));
            }
        }
        if !(-90.0..=90.0).contains(&min_lat) || !(-90.0..=90.0).contains(&max_lat) {
            return Err(GeoError::InvalidBbox(
                "latitudes must be within [-90, 90]".to_string(),
            ));
        }
        if !(-180.0..=180.0).contains(&min_lon) || !(-180.0..=180.0).contains(&max_lon) {
            return Err(GeoError::InvalidBbox(
                "longitudes must be within [-180, 180]".to_string(),
            ));
        }
        if min_lat >= max_lat || min_lon >= max_lon {
            return Err(GeoError::InvalidBbox(format!(
                "degenerate bbox: ({min_lat}, {min_lon})..({max_lat}, {max_lon})"
            )));
        }
        Ok(Self {
            min_lat,
            min_lon,
            max_lat,
            max_lon,
        })
    }

    /// Creates a square-in-meters bounding box around `(lat, lon)` with half-side `radius_m`.
    pub fn from_center_radius_m(lat: f64, lon: f64, radius_m: f64) -> Result<Self> {
        if !radius_m.is_finite() || radius_m <= 0.0 {
            return Err(GeoError::InvalidBbox(
                "radius_m must be positive and finite".to_string(),
            ));
        }
        let (m_lat, m_lon) = LocalProjection::meters_per_degree(lat);
        let d_lat = radius_m / m_lat.max(1.0);
        let d_lon = radius_m / m_lon.max(1.0);
        Self::new(
            (lat - d_lat).max(-89.5),
            (lon - d_lon).max(-180.0),
            (lat + d_lat).min(89.5),
            (lon + d_lon).min(180.0),
        )
    }

    /// Creates a bounding box enclosing `(lat, lon)` points expanded by `padding_m`.
    pub fn from_points(points: &[(f64, f64)], padding_m: f64) -> Result<Self> {
        if points.is_empty() {
            return Err(GeoError::InvalidBbox(
                "cannot build BoundingBox from empty point list".to_string(),
            ));
        }
        let mut min_lat = f64::INFINITY;
        let mut min_lon = f64::INFINITY;
        let mut max_lat = f64::NEG_INFINITY;
        let mut max_lon = f64::NEG_INFINITY;
        for &(lat, lon) in points {
            if !lat.is_finite() || !lon.is_finite() {
                return Err(GeoError::InvalidBbox(
                    "point contains non-finite coordinate".to_string(),
                ));
            }
            min_lat = min_lat.min(lat);
            min_lon = min_lon.min(lon);
            max_lat = max_lat.max(lat);
            max_lon = max_lon.max(lon);
        }
        let center_lat = 0.5 * (min_lat + max_lat);
        let (m_lat, m_lon) = LocalProjection::meters_per_degree(center_lat);
        let pad_m = padding_m.max(1.0);
        let d_lat = pad_m / m_lat.max(1.0);
        let d_lon = pad_m / m_lon.max(1.0);
        Self::new(
            (min_lat - d_lat).max(-89.5),
            (min_lon - d_lon).max(-180.0),
            (max_lat + d_lat).min(89.5),
            (max_lon + d_lon).min(180.0),
        )
    }

    /// Returns `(center_lat, center_lon)`.
    pub fn center(&self) -> (f64, f64) {
        (
            0.5 * (self.min_lat + self.max_lat),
            0.5 * (self.min_lon + self.max_lon),
        )
    }

    /// Returns `true` if `(lat, lon)` lies inside or on the boundary of this bbox.
    pub fn contains(&self, lat: f64, lon: f64) -> bool {
        lat >= self.min_lat && lat <= self.max_lat && lon >= self.min_lon && lon <= self.max_lon
    }

    /// Returns `true` if two bounding boxes overlap.
    pub fn intersects(&self, other: &BoundingBox) -> bool {
        self.min_lat <= other.max_lat
            && self.max_lat >= other.min_lat
            && self.min_lon <= other.max_lon
            && self.max_lon >= other.min_lon
    }

    /// Expands all four edges outward by `meters`.
    pub fn expand_meters(&self, meters: f64) -> Result<Self> {
        let (center_lat, _) = self.center();
        let (m_lat, m_lon) = LocalProjection::meters_per_degree(center_lat);
        let d_lat = meters / m_lat.max(1.0);
        let d_lon = meters / m_lon.max(1.0);
        Self::new(
            (self.min_lat - d_lat).max(-89.5),
            (self.min_lon - d_lon).max(-180.0),
            (self.max_lat + d_lat).min(89.5),
            (self.max_lon + d_lon).min(180.0),
        )
    }

    /// Approximate East-West width at the center latitude in meters.
    pub fn width_m(&self) -> f64 {
        let (center_lat, _) = self.center();
        LocalProjection::haversine_distance_m(center_lat, self.min_lon, center_lat, self.max_lon)
    }

    /// Approximate North-South height along the center longitude in meters.
    pub fn height_m(&self) -> f64 {
        let (_, center_lon) = self.center();
        LocalProjection::haversine_distance_m(self.min_lat, center_lon, self.max_lat, center_lon)
    }

    /// Surface area of this geographic bounding box on the WGS84 ellipsoid in square kilometers (`km^2`).
    pub fn km2(&self) -> f64 {
        // Integrate dA = R_M * R_N * cos(phi) dphi dlambda using authalic/ellipsoidal surface formula
        // On WGS84, meridional-parallel surface strip is accurate to < 0.01% using Simpson/midpoint integration.
        let d_lon_rad = (self.max_lon - self.min_lon).to_radians();
        let steps = 8usize;
        let d_lat = (self.max_lat - self.min_lat) / steps as f64;
        let mut area_m2 = 0.0;
        for i in 0..steps {
            let lat_mid = self.min_lat + (i as f64 + 0.5) * d_lat;
            let phi = lat_mid.to_radians();
            let sin_phi = phi.sin();
            let denom = 1.0 - crate::proj::WGS84_E2 * sin_phi * sin_phi;
            let r_m = crate::proj::WGS84_A * (1.0 - crate::proj::WGS84_E2) / denom.powf(1.5);
            let r_n = crate::proj::WGS84_A / denom.sqrt();
            area_m2 += r_m * r_n * phi.cos() * d_lat.to_radians() * d_lon_rad;
        }
        area_m2 / 1_000_000.0
    }

    /// Splits this bounding box into a uniform tile grid of approximately `cell_size_m` × `cell_size_m` cells.
    pub fn split_into_cells(&self, cell_size_m: f64) -> Result<Vec<GridCell>> {
        if !cell_size_m.is_finite() || cell_size_m <= 0.0 {
            return Err(GeoError::InvalidBbox(
                "cell_size_m must be positive and finite".to_string(),
            ));
        }

        let (center_lat, center_lon) = self.center();
        let proj = LocalProjection::new(center_lat, center_lon)?;

        let [west_x, north_z] = proj.project(self.max_lat, self.min_lon);
        let [east_x, south_z] = proj.project(self.min_lat, self.max_lon);
        let min_x = west_x.min(east_x);
        let max_x = west_x.max(east_x);
        let min_z = north_z.min(south_z);
        let max_z = north_z.max(south_z);

        let cols = (((max_x - min_x) / cell_size_m) - 1e-6).ceil().max(1.0) as usize;
        let rows = (((max_z - min_z) / cell_size_m) - 1e-6).ceil().max(1.0) as usize;

        let dx = (max_x - min_x) / cols as f64;
        let dz = (max_z - min_z) / rows as f64;

        let mut cells = Vec::with_capacity(rows * cols);
        for r in 0..rows {
            let z0 = min_z + r as f64 * dz;
            let z1 = min_z + (r + 1) as f64 * dz;
            for c in 0..cols {
                let x0 = min_x + c as f64 * dx;
                let x1 = min_x + (c + 1) as f64 * dx;

                // +Z is South, so z0 is max_lat (North) and z1 is min_lat (South)
                let (cell_max_lat, cell_min_lon) = proj.unproject(x0, z0);
                let (cell_min_lat, cell_max_lon) = proj.unproject(x1, z1);

                let cell_bbox = BoundingBox::new(
                    cell_min_lat.min(cell_max_lat),
                    cell_min_lon.min(cell_max_lon),
                    cell_min_lat.max(cell_max_lat),
                    cell_min_lon.max(cell_max_lon),
                )?;

                cells.push(GridCell {
                    row: r,
                    col: c,
                    bbox: cell_bbox,
                    local_bounds: [x0, z0, x1, z1],
                });
            }
        }

        Ok(cells)
    }

    /// Generates corridor grid cells of default size ([`DEFAULT_CORRIDOR_CELL_SIZE_M`]) along a `(lat, lon)` polyline,
    /// keeping only cells within `half_width_m` of the route.
    pub fn corridor_cells(points: &[(f64, f64)], half_width_m: f64) -> Result<Vec<GridCell>> {
        Self::corridor_cells_with_size(points, half_width_m, DEFAULT_CORRIDOR_CELL_SIZE_M)
    }

    /// Generates corridor grid cells of `cell_size_m` along a `(lat, lon)` polyline,
    /// keeping only cells within `half_width_m` of any polyline segment.
    pub fn corridor_cells_with_size(
        points: &[(f64, f64)],
        half_width_m: f64,
        cell_size_m: f64,
    ) -> Result<Vec<GridCell>> {
        if points.is_empty() {
            return Err(GeoError::InvalidBbox(
                "corridor_cells requires at least 1 point".to_string(),
            ));
        }
        if !half_width_m.is_finite() || half_width_m <= 0.0 {
            return Err(GeoError::InvalidBbox(
                "half_width_m must be positive and finite".to_string(),
            ));
        }

        let envelope = BoundingBox::from_points(points, half_width_m)?;
        let (center_lat, center_lon) = envelope.center();
        let proj = LocalProjection::new(center_lat, center_lon)?;

        let local_pts: Vec<[f64; 2]> = points
            .iter()
            .map(|&(lat, lon)| proj.project(lat, lon))
            .collect();

        let all_cells = envelope.split_into_cells(cell_size_m)?;
        let filtered = all_cells
            .into_iter()
            .filter(|cell| {
                let [min_x, min_z, max_x, max_z] = cell.local_bounds;
                if local_pts.len() == 1 {
                    let p = local_pts[0];
                    point_to_aabb_dist(p[0], p[1], min_x, min_z, max_x, max_z) <= half_width_m
                } else {
                    local_pts.windows(2).any(|w| {
                        segment_to_aabb_dist(w[0], w[1], min_x, min_z, max_x, max_z) <= half_width_m
                    })
                }
            })
            .collect();

        Ok(filtered)
    }
}

fn point_to_aabb_dist(px: f64, pz: f64, min_x: f64, min_z: f64, max_x: f64, max_z: f64) -> f64 {
    let dx = if px < min_x {
        min_x - px
    } else if px > max_x {
        px - max_x
    } else {
        0.0
    };
    let dz = if pz < min_z {
        min_z - pz
    } else if pz > max_z {
        pz - max_z
    } else {
        0.0
    };
    (dx * dx + dz * dz).sqrt()
}

fn point_to_segment_dist(px: f64, pz: f64, a: [f64; 2], b: [f64; 2]) -> f64 {
    let vx = b[0] - a[0];
    let vz = b[1] - a[1];
    let len_sq = vx * vx + vz * vz;
    if len_sq <= 1e-12 {
        return ((px - a[0]).squared() + (pz - a[1]).squared()).sqrt();
    }
    let t = (((px - a[0]) * vx + (pz - a[1]) * vz) / len_sq).clamp(0.0, 1.0);
    let proj_x = a[0] + t * vx;
    let proj_z = a[1] + t * vz;
    ((px - proj_x).squared() + (pz - proj_z).squared()).sqrt()
}

fn segment_intersects_aabb(
    a: [f64; 2],
    b: [f64; 2],
    min_x: f64,
    min_z: f64,
    max_x: f64,
    max_z: f64,
) -> bool {
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    let dx = b[0] - a[0];
    let dz = b[1] - a[1];

    for (p, q) in [
        (-dx, a[0] - min_x),
        (dx, max_x - a[0]),
        (-dz, a[1] - min_z),
        (dz, max_z - a[1]),
    ] {
        if p.abs() <= 1e-12 {
            if q < 0.0 {
                return false;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return false;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return false;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    t0 <= t1
}

fn segment_to_aabb_dist(
    a: [f64; 2],
    b: [f64; 2],
    min_x: f64,
    min_z: f64,
    max_x: f64,
    max_z: f64,
) -> f64 {
    if segment_intersects_aabb(a, b, min_x, min_z, max_x, max_z) {
        return 0.0;
    }
    let d1 = point_to_aabb_dist(a[0], a[1], min_x, min_z, max_x, max_z);
    let d2 = point_to_aabb_dist(b[0], b[1], min_x, min_z, max_x, max_z);
    let corners = [
        [min_x, min_z],
        [max_x, min_z],
        [max_x, max_z],
        [min_x, max_z],
    ];
    let mut best = d1.min(d2);
    for c in corners {
        best = best.min(point_to_segment_dist(c[0], c[1], a, b));
    }
    best
}

/// Classification of OSM road ways.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum HighwayKind {
    Motorway,
    Primary,
    Secondary,
    Tertiary,
    Residential,
    Unclassified,
    Track,
    Raceway,
    Footway,
}

impl HighwayKind {
    /// Parses an OSM `highway=*` tag value into [`HighwayKind`].
    pub fn from_osm_tag(tag: &str) -> Self {
        match tag.trim().to_ascii_lowercase().as_str() {
            "motorway" | "motorway_link" | "trunk" | "trunk_link" => Self::Motorway,
            "primary" | "primary_link" => Self::Primary,
            "secondary" | "secondary_link" => Self::Secondary,
            "tertiary" | "tertiary_link" => Self::Tertiary,
            "residential" | "living_street" | "service" => Self::Residential,
            "unclassified" | "road" => Self::Unclassified,
            "track" | "dirt" | "bridleway" => Self::Track,
            "raceway" => Self::Raceway,
            "footway" | "path" | "cycleway" | "pedestrian" | "steps" => Self::Footway,
            _ => Self::Unclassified,
        }
    }

    /// Default road width in meters when the `width` tag is missing.
    ///
    /// These are the same numbers the solver builds the carriageway with
    /// (`road-solver`'s `HighwayKind::default_width_m`): the clearance of trees, signs and lamps
    /// has to measure the asphalt that is actually painted.
    ///
    /// A track is 4,5 m: a gravel lane is graded by machine and two vehicles pass on it, which is
    /// what a rally stage runs on, while 3,5 m is the width of the strip between two fences. The
    /// number is the lane, not the graded platform: the shoulder is drawn beside it.
    pub fn default_width_m(self, lanes: u8) -> f32 {
        let lanes = lanes.max(1) as f32;
        match self {
            Self::Motorway => (lanes * 3.75).max(8.0),
            Self::Primary => (lanes * 3.5).max(7.0),
            Self::Secondary => (lanes * 3.25).max(6.5),
            Self::Tertiary => (lanes * 3.0).max(5.5),
            Self::Residential => (lanes * 2.85).max(5.5),
            Self::Unclassified => (lanes * 2.75).max(5.5),
            Self::Track => 4.5,
            Self::Raceway => (lanes * 5.0).max(10.0),
            Self::Footway => 2.0,
        }
    }

    /// Paved shoulder, on each side, that the road of this class carries inside the width above.
    ///
    /// A conventional Spanish road is built with a paved shoulder (arcén) on both sides: 0,75 m on
    /// the basic network, 0,50 m on the comarcal one and 0,25 m on the local one (Norma 3.1-IC,
    /// sección transversal). The shoulder is part of [`default_width_m`], not extra width: the
    /// asphalt a road of this class shows does not grow here, it is only split into lanes and the
    /// paved strip beside them, where the edge line stops being drawn. Streets, tracks and paths
    /// carry none, and the same numbers live in `road-solver`'s `HighwayKind`.
    pub fn default_paved_shoulder_m(self) -> f32 {
        match self {
            Self::Motorway => 1.0,
            Self::Primary => 0.75,
            Self::Secondary => 0.5,
            Self::Tertiary => 0.25,
            Self::Residential
            | Self::Unclassified
            | Self::Track
            | Self::Raceway
            | Self::Footway => 0.0,
        }
    }

    /// Widest lane this class is laid out with, in meters.
    ///
    /// 3,50 m is the widest lane of the Spanish standards; a measured carriageway wider than
    /// `lanes × 3,50 m` cannot be all lane, so the rest is the shoulder. It is what keeps a road
    /// photo-measured as 10 m from being modelled as two 5 m lanes.
    pub fn max_lane_width_m(self) -> f32 {
        3.5
    }

    /// Default lane count when `lanes` tag is missing.
    pub fn default_lanes(self) -> u8 {
        match self {
            Self::Motorway => 2,
            Self::Primary | Self::Secondary | Self::Tertiary | Self::Raceway => 2,
            Self::Residential | Self::Unclassified | Self::Track | Self::Footway => 1,
        }
    }

    /// Default surface type when `surface` tag is missing.
    pub fn default_surface(self) -> SurfaceType {
        match self {
            Self::Track => SurfaceType::Dirt,
            _ => SurfaceType::Asphalt,
        }
    }

    /// Whether vehicles can drive on this road class.
    pub fn is_drivable(self) -> bool {
        !matches!(self, Self::Footway)
    }
}

/// OSM `sidewalk`, `sidewalk:left` and `sidewalk:right` tagging, interpreted per side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SidewalkTag {
    Both,
    Left,
    Right,
    No,
    Separate,
}

impl SidewalkTag {
    /// Parses an OSM `sidewalk` tag value.
    pub fn from_osm_tag(tag: &str) -> Option<Self> {
        match tag.trim().to_ascii_lowercase().as_str() {
            "both" | "yes" => Some(Self::Both),
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            "no" | "none" => Some(Self::No),
            "separate" => Some(Self::Separate),
            _ => None,
        }
    }

    /// Whether the left-hand side of the way carries a sidewalk.
    pub fn has_left(self) -> bool {
        matches!(self, Self::Both | Self::Left)
    }

    /// Whether the right-hand side of the way carries a sidewalk.
    pub fn has_right(self) -> bool {
        matches!(self, Self::Both | Self::Right)
    }
}

/// Physical road surface material.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SurfaceType {
    Asphalt,
    Dirt,
    Gravel,
    Sand,
    Cobblestone,
}

impl SurfaceType {
    /// Parses an OSM `surface=*` tag value into [`SurfaceType`].
    pub fn from_osm_tag(tag: &str) -> Option<Self> {
        match tag.trim().to_ascii_lowercase().as_str() {
            "asphalt" | "paved" | "concrete" | "tarmac" => Some(Self::Asphalt),
            "dirt" | "earth" | "ground" | "mud" | "unpaved" | "clay" => Some(Self::Dirt),
            "gravel" | "fine_gravel" | "compacted" | "pebblestone" => Some(Self::Gravel),
            "sand" => Some(Self::Sand),
            "cobblestone" | "sett" | "paving_stones" => Some(Self::Cobblestone),
            _ => None,
        }
    }
}

/// How the structure that carries a bridge holds its span up, from the tags of its way.
///
/// The map names the structure with `bridge:structure`, the material with `material`, and marks
/// the old crossings with `historic=bridge`. Nothing else says whether a span is a stone arch or
/// a modern beam.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum BridgeStructure {
    /// The tags say nothing: the span and the road have to decide.
    #[default]
    Unspecified,
    /// Old masonry arch: `bridge:structure=arch`, `material=stone|masonry` or `historic=bridge`.
    MasonryArch,
    /// A structure the tags call something else (`bridge:structure=beam|truss|…`,
    /// `material=concrete|steel|…`).
    Deck,
}

impl BridgeStructure {
    /// Reads the structure tags of a bridge way.
    ///
    /// An explicit `bridge:structure` wins over the material: a beam bridge built in stone is
    /// still a beam. `historic=bridge` marks an old crossing, which on a mountain road is a
    /// masonry arch. `bridge=viaduct|aqueduct` names an engineered structure of many spans, so an
    /// otherwise untagged one is not the short country crossing that the span rule is about.
    pub fn from_tags(tags: &HashMap<String, String>) -> Self {
        if let Some(structure) = tags.get("bridge:structure") {
            match structure.trim().to_ascii_lowercase().as_str() {
                "arch" => return Self::MasonryArch,
                "" | "no" => {}
                _ => return Self::Deck,
            }
        }
        if let Some(material) = tags.get("material") {
            match material.trim().to_ascii_lowercase().as_str() {
                "stone" | "masonry" => return Self::MasonryArch,
                "" => {}
                _ => return Self::Deck,
            }
        }
        if tags
            .get("historic")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("bridge"))
        {
            return Self::MasonryArch;
        }
        if tags.get("bridge").is_some_and(|v| {
            matches!(v.trim().to_ascii_lowercase().as_str(), "viaduct" | "aqueduct")
        }) {
            return Self::Deck;
        }
        Self::Unspecified
    }
}

/// An OSM node with both geographic WGS84 and projected local meter coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmNode {
    pub id: i64,
    pub lat: f64,
    pub lon: f64,
    /// Local East coordinate in meters.
    pub x: f64,
    /// Local South coordinate in meters (`-North`).
    pub z: f64,
    pub tags: HashMap<String, String>,
}

/// A settlement mapped as an area instead of a node: a `way` or `relation` with `place=city`,
/// `town`, `village`, `hamlet` or `municipality`.
///
/// OSM usually puts a single labelled node on the village square, but a growing number of places
/// carry only the outline of the built-up area or of the municipality. What names the place is
/// either the label point Overpass reports for the area (`out center`) or the centroid of the
/// geometry the query brought; either way it is one point in local metres, which is all anything
/// downstream needs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlaceArea {
    /// OSM id of the way or relation the area comes from.
    pub id: i64,
    /// The `place` value, lowercased (`city`, `town`, `village`, `hamlet`, `municipality`).
    pub kind: String,
    /// The `name` tag, trimmed, never empty.
    pub name: String,
    /// Label point in local metres (East, South).
    pub x: f64,
    pub z: f64,
}

/// A road polyline extracted from OSM.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RoadWay {
    pub id: i64,
    pub node_ids: Vec<i64>,
    /// Ordered node coordinates `[x_meters, z_meters]` in local projection space.
    pub coords: Vec<[f64; 2]>,
    pub highway: HighwayKind,
    pub lanes: Option<u8>,
    pub width_m: Option<f32>,
    pub oneway: bool,
    pub bridge: bool,
    /// What the tags say holds the bridge span up, read from `bridge:structure`/`material`/
    /// `historic=bridge`; [`BridgeStructure::Unspecified`] when the way is not a bridge or the
    /// tags say nothing.
    #[serde(default)]
    pub bridge_structure: BridgeStructure,
    pub layer: i8,
    pub tunnel: bool,
    pub surface_type: SurfaceType,
    pub name: Option<String>,
    pub maxspeed_kmh: Option<u16>,
    pub tags: HashMap<String, String>,
}

impl RoadWay {
    /// Effective lane count using explicit OSM `lanes` or highway-kind default.
    pub fn effective_lanes(&self) -> u8 {
        self.lanes.unwrap_or_else(|| self.highway.default_lanes())
    }

    /// Effective total carriageway width in meters: `width`, then `lanes` × lane width, then the
    /// class default. An explicit `width:carriageway` arrives here as `width_m`.
    pub fn effective_width_m(&self) -> f32 {
        if let Some(w) = self.width_m {
            return w.max(1.5);
        }
        self.highway.default_width_m(self.effective_lanes())
    }

    /// Total 2D horizontal centerline length in meters.
    pub fn length_m(&self) -> f64 {
        self.coords
            .windows(2)
            .map(|w| ((w[1][0] - w[0][0]).squared() + (w[1][1] - w[0][1]).squared()).sqrt())
            .sum()
    }

    /// `sidewalk=*` tag interpreted per side, or `None` when the way is untagged.
    pub fn sidewalk_tag(&self) -> Option<SidewalkTag> {
        self.tags
            .get("sidewalk")
            .and_then(|t| SidewalkTag::from_osm_tag(t))
    }

    fn sidewalk_side_tag(&self, side: &str) -> Option<SidewalkTag> {
        self.tags
            .get(&format!("sidewalk:{side}"))
            .and_then(|t| SidewalkTag::from_osm_tag(t))
            .or_else(|| self.sidewalk_tag())
    }

    /// Sidewalk presence on the left side, `sidewalk:left` taking precedence. `None` when untagged.
    pub fn has_sidewalk_left(&self) -> Option<bool> {
        self.sidewalk_side_tag("left").map(SidewalkTag::has_left)
    }

    /// Sidewalk presence on the right side, `sidewalk:right` taking precedence. `None` when untagged.
    pub fn has_sidewalk_right(&self) -> Option<bool> {
        self.sidewalk_side_tag("right").map(SidewalkTag::has_right)
    }

    /// Width from `sidewalk:<side>:width`, falling back to `sidewalk:width`.
    pub fn sidewalk_width_m(&self, left: bool) -> Option<f32> {
        let side = if left { "left" } else { "right" };
        self.tags
            .get(&format!("sidewalk:{side}:width"))
            .and_then(|raw| parse_tag_meters(raw))
            .or_else(|| {
                self.tags
                    .get("sidewalk:width")
                    .and_then(|raw| parse_tag_meters(raw))
            })
    }

    /// Whether the way is tagged `junction=roundabout`.
    pub fn is_roundabout(&self) -> bool {
        self.tags
            .get("junction")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("roundabout"))
    }

    /// Lane count in the forward direction from `lanes:forward`.
    pub fn lanes_forward(&self) -> Option<u8> {
        self.tags
            .get("lanes:forward")
            .and_then(|s| s.trim().parse::<u8>().ok())
            .filter(|n| *n > 0)
    }

    /// Lane count in the backward direction from `lanes:backward`.
    pub fn lanes_backward(&self) -> Option<u8> {
        self.tags
            .get("lanes:backward")
            .and_then(|s| s.trim().parse::<u8>().ok())
            .filter(|n| *n > 0)
    }
}

fn parse_tag_meters(raw: &str) -> Option<f32> {
    let cleaned = raw
        .trim()
        .trim_end_matches("meters")
        .trim_end_matches("meter")
        .trim_end_matches('m')
        .trim()
        .replace(',', ".");
    cleaned.parse::<f32>().ok().filter(|v| *v > 0.0)
}

/// Extruded building footprint in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BuildingFootprint {
    pub id: i64,
    /// Closed or open polygon ring in local meters `[x, z]`.
    pub polygon: Vec<[f64; 2]>,
    pub height_m: f32,
    pub levels: Option<u16>,
    pub kind: String,
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub amenity_or_shop: Option<String>,
    #[serde(default)]
    pub roof_shape: Option<String>,
    #[serde(default)]
    pub building_colour: Option<String>,
    #[serde(default)]
    pub roof_colour: Option<String>,
    #[serde(default)]
    pub building_material: Option<String>,
}

/// Land cover classification for terrain material splatting & vegetation placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum LandCoverKind {
    Forest,
    Grass,
    Rock,
    Water,
    Sand,
    Urban,
}

/// A land-cover polygon in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LandCoverZone {
    pub id: i64,
    pub polygon: Vec<[f64; 2]>,
    pub kind: LandCoverKind,
    pub name: Option<String>,
}

/// A street light point feature in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StreetLight {
    pub id: i64,
    pub x: f64,
    pub z: f64,
    pub height_m: f32,
    pub kind: Option<String>,
}

/// A traffic sign or signal point feature in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrafficSign {
    pub id: i64,
    pub x: f64,
    pub z: f64,
    pub kind: String,
    pub text: Option<String>,
}

/// A paved outline of a street, square or footway in local meters.
///
/// `area:highway=*` is the map's way of drawing the paved surface as an area instead of as a line
/// down its middle: `area:highway=pedestrian` is a plaza, `area:highway=service` a parking aisle,
/// `area:highway=residential` the tarmac of a street between the kerbs. The ring is a drivable
/// surface, so it is paved like a car park and never walked as a footway.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PavedOutline {
    pub id: i64,
    pub polygon: Vec<[f64; 2]>,
    pub surface_type: SurfaceType,
    /// The `area:highway=*` value it was tagged with (`pedestrian`, `service`, `residential`).
    pub kind: String,
    pub name: Option<String>,
}

/// A parking lot polygon in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParkingLot {
    pub id: i64,
    pub polygon: Vec<[f64; 2]>,
    pub capacity: Option<u32>,
    pub surface_type: SurfaceType,
    pub name: Option<String>,
}

/// A pedestrian square or plaza polygon in local meters.
///
/// OSM maps these as a closed area: `place=square`, `highway=pedestrian` with `area=yes`, or
/// `area:highway=pedestrian`. They are walked over, not driven on by traffic, but they belong to
/// the same paved surface family as a car park: a flat area that meets the street beside it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Square {
    pub id: i64,
    pub polygon: Vec<[f64; 2]>,
    pub surface_type: SurfaceType,
    pub name: Option<String>,
}

/// A river, stream, or canal polyline extracted from OSM `waterway=*`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmWaterway {
    pub id: i64,
    pub name: Option<String>,
    /// Waterway classification (`"river"`, `"stream"`, `"ditch"`, etc.).
    pub kind: String,
    pub width_m: f64,
    pub points: Vec<GeoPoint>,
    /// `true` for a channel that carries no water most of the year.
    ///
    /// Inland Spain is full of dry channels: the map tags them `intermittent=yes` or
    /// `seasonal=yes`, or draws them as a `ditch`/`drain`, or leaves a narrow `stream` without
    /// `intermittent=no`. Those are a U-shaped bed with gravel and grass, never a water sheet.
    #[serde(default)]
    pub dry: bool,
}

/// A mapped single tree (`natural=tree`) in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmTree {
    pub id: i64,
    pub x: f64,
    pub z: f64,
}

/// A mapped row of trees (`natural=tree_row`) in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmTreeRow {
    pub id: i64,
    pub points: Vec<GeoPoint>,
}

/// A perimeter or boundary wall polyline (`barrier=wall`, farmyard or parcel wall) in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmWall {
    pub id: i64,
    pub points: Vec<[f64; 2]>,
    #[serde(default)]
    pub closed: bool,
    #[serde(default)]
    pub material: Option<String>,
    #[serde(default)]
    pub height_m: Option<f32>,
    #[serde(default)]
    pub from_farmyard: bool,
}

/// Field of a road that an official network supplied instead of OpenStreetMap.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OfficialRoadField {
    Lanes,
    Width,
    Surface,
    SpeedLimit,
}

/// Where an OSM way got the fields OpenStreetMap did not have.
///
/// Kept next to the ways so the journal, the attribution and any later rule can say per stretch
/// whether a value is OpenStreetMap's or the official network's.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OfficialRoadWayInfo {
    /// OSM way this belongs to.
    pub way_id: i64,
    /// Provider that supplied the values (`ign_roadlink` for the IGN network).
    pub provider: String,
    /// Official links the way was matched to, the one covering most of it first.
    pub link_ids: Vec<String>,
    /// Fields taken from the network; every other field is still OpenStreetMap's.
    pub fields: Vec<OfficialRoadField>,
}

/// Complete vector scene extracted for a region centered at `(origin_lat, origin_lon)`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OsmData {
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub nodes: HashMap<i64, OsmNode>,
    pub ways: Vec<RoadWay>,
    pub buildings: Vec<BuildingFootprint>,
    pub land_cover: Vec<LandCoverZone>,
    pub street_lights: Vec<StreetLight>,
    pub traffic_signs: Vec<TrafficSign>,
    pub parking_lots: Vec<ParkingLot>,
    /// Paved outlines drawn as `area:highway=*` rings, which are drivable surface, not footways.
    #[serde(default)]
    pub paved_outlines: Vec<PavedOutline>,
    /// Pedestrian squares and plazas (`place=square`, `highway=pedestrian` + `area=yes`,
    /// `area:highway=pedestrian`), kept apart from the car parks they often sit beside.
    #[serde(default)]
    pub squares: Vec<Square>,
    #[serde(default)]
    pub waterways: Vec<OsmWaterway>,
    #[serde(default)]
    pub forest_zones: Vec<Vec<GeoPoint>>,
    /// Manchas de bosque que OSM marca conífera (`leaf_type=needleleaved`, `wood=coniferous`).
    #[serde(default)]
    pub conifer_zones: Vec<LandCoverZone>,
    #[serde(default)]
    pub trees: Vec<OsmTree>,
    #[serde(default)]
    pub tree_rows: Vec<OsmTreeRow>,
    /// `landuse=residential` rings in local meters: the built-up areas a road has to be inside
    /// to count as urban (sidewalks, kerbs). Industrial estates are land cover, not a village.
    #[serde(default)]
    pub urban_areas: Vec<Vec<GeoPoint>>,
    /// Ways completed from an official road network and what came from it.
    #[serde(default)]
    pub official_roads: Vec<OfficialRoadWayInfo>,
    /// Perimeter walls (`barrier=wall`), farmyard boundaries, and agricultural parcel walls.
    #[serde(default)]
    pub walls: Vec<OsmWall>,
    /// Fortification walls (`barrier=city_wall`, `historic=city_walls`): thick stone curtains
    /// with a crenellated parapet, kept apart from the 1.8 m perimeter walls.
    #[serde(default)]
    pub castle_walls: Vec<OsmWall>,
    /// Settlements drawn as areas (`place=city|town|village|hamlet|municipality` on a way or a
    /// relation) with the point that labels them, for the places OSM never gave a node.
    #[serde(default)]
    pub place_areas: Vec<PlaceArea>,
}

/// Alias for [`OsmData`].
pub type OsmDataset = OsmData;

impl OsmData {
    /// Creates an empty [`OsmData`] container centered at `(origin_lat, origin_lon)`.
    pub fn empty(origin_lat: f64, origin_lon: f64) -> Self {
        Self {
            origin_lat,
            origin_lon,
            nodes: HashMap::new(),
            ways: Vec::new(),
            buildings: Vec::new(),
            land_cover: Vec::new(),
            street_lights: Vec::new(),
            traffic_signs: Vec::new(),
            parking_lots: Vec::new(),
            paved_outlines: Vec::new(),
            squares: Vec::new(),
            waterways: Vec::new(),
            forest_zones: Vec::new(),
            conifer_zones: Vec::new(),
            trees: Vec::new(),
            tree_rows: Vec::new(),
            urban_areas: Vec::new(),
            official_roads: Vec::new(),
            walls: Vec::new(),
            castle_walls: Vec::new(),
            place_areas: Vec::new(),
        }
    }

    /// Total horizontal length of all road ways in meters.
    pub fn total_road_length_m(&self) -> f64 {
        self.ways.iter().map(RoadWay::length_m).sum()
    }

    /// `highway=crossing` nodes carrying `crossing=zebra|marked|uncontrolled|traffic_signals`
    /// or `crossing_ref=zebra`, ordered by OSM id.
    pub fn crossings(&self) -> Vec<&OsmNode> {
        let mut out: Vec<&OsmNode> = self
            .nodes
            .values()
            .filter(|n| n.tags.get("highway").map(String::as_str) == Some("crossing"))
            .filter(|n| {
                matches!(
                    n.tags
                        .get("crossing")
                        .map(|s| s.trim().to_ascii_lowercase())
                        .as_deref(),
                    Some("zebra" | "marked" | "uncontrolled" | "traffic_signals")
                ) || n
                    .tags
                    .get("crossing_ref")
                    .is_some_and(|s| s.trim().eq_ignore_ascii_case("zebra"))
            })
            .collect();
        out.sort_by_key(|n| n.id);
        out
    }

    /// `highway=give_way` nodes, ordered by OSM id.
    pub fn give_way_nodes(&self) -> Vec<&OsmNode> {
        let mut out: Vec<&OsmNode> = self
            .nodes
            .values()
            .filter(|n| n.tags.get("highway").map(String::as_str) == Some("give_way"))
            .collect();
        out.sort_by_key(|n| n.id);
        out
    }

    /// Filters features overlapping a local `[min_x, min_z, max_x, max_z]` meter cell (for tiled/LowResources processing).
    pub fn filter_local_bounds(&self, bounds: [f64; 4]) -> Self {
        let [min_x, min_z, max_x, max_z] = bounds;
        let in_box = |x: f64, z: f64| x >= min_x && x <= max_x && z >= min_z && z <= max_z;
        let poly_overlaps = |pts: &[[f64; 2]]| {
            if pts.is_empty() {
                return false;
            }
            let mut p_min_x = f64::INFINITY;
            let mut p_min_z = f64::INFINITY;
            let mut p_max_x = f64::NEG_INFINITY;
            let mut p_max_z = f64::NEG_INFINITY;
            for &[x, z] in pts {
                p_min_x = p_min_x.min(x);
                p_min_z = p_min_z.min(z);
                p_max_x = p_max_x.max(x);
                p_max_z = p_max_z.max(z);
            }
            p_min_x <= max_x && p_max_x >= min_x && p_min_z <= max_z && p_max_z >= min_z
        };

        let ways: Vec<RoadWay> = self
            .ways
            .iter()
            .filter(|w| poly_overlaps(&w.coords))
            .cloned()
            .collect();

        let mut nodes = HashMap::new();
        for w in &ways {
            for &nid in &w.node_ids {
                if let Some(n) = self.nodes.get(&nid) {
                    nodes.insert(nid, n.clone());
                }
            }
        }
        for (&nid, n) in &self.nodes {
            if in_box(n.x, n.z) {
                nodes.insert(nid, n.clone());
            }
        }

        let official_roads: Vec<OfficialRoadWayInfo> = self
            .official_roads
            .iter()
            .filter(|info| ways.iter().any(|way| way.id == info.way_id))
            .cloned()
            .collect();

        Self {
            origin_lat: self.origin_lat,
            origin_lon: self.origin_lon,
            nodes,
            ways,
            buildings: self
                .buildings
                .iter()
                .filter(|b| poly_overlaps(&b.polygon))
                .cloned()
                .collect(),
            land_cover: self
                .land_cover
                .iter()
                .filter(|z| poly_overlaps(&z.polygon))
                .cloned()
                .collect(),
            street_lights: self
                .street_lights
                .iter()
                .filter(|l| in_box(l.x, l.z))
                .cloned()
                .collect(),
            traffic_signs: self
                .traffic_signs
                .iter()
                .filter(|s| in_box(s.x, s.z))
                .cloned()
                .collect(),
            parking_lots: self
                .parking_lots
                .iter()
                .filter(|p| poly_overlaps(&p.polygon))
                .cloned()
                .collect(),
            paved_outlines: self
                .paved_outlines
                .iter()
                .filter(|p| poly_overlaps(&p.polygon))
                .cloned()
                .collect(),
            squares: self
                .squares
                .iter()
                .filter(|s| poly_overlaps(&s.polygon))
                .cloned()
                .collect(),
            waterways: self
                .waterways
                .iter()
                .filter(|w| poly_overlaps(&w.points))
                .cloned()
                .collect(),
            forest_zones: self
                .forest_zones
                .iter()
                .filter(|poly| poly_overlaps(poly))
                .cloned()
                .collect(),
            conifer_zones: self
                .conifer_zones
                .iter()
                .filter(|zone| poly_overlaps(&zone.polygon))
                .cloned()
                .collect(),
            trees: self
                .trees
                .iter()
                .filter(|t| in_box(t.x, t.z))
                .cloned()
                .collect(),
            tree_rows: self
                .tree_rows
                .iter()
                .filter(|row| poly_overlaps(&row.points))
                .cloned()
                .collect(),
            urban_areas: self
                .urban_areas
                .iter()
                .filter(|poly| poly_overlaps(poly))
                .cloned()
                .collect(),
            official_roads,
            walls: self
                .walls
                .iter()
                .filter(|w| poly_overlaps(&w.points))
                .cloned()
                .collect(),
            castle_walls: self
                .castle_walls
                .iter()
                .filter(|w| poly_overlaps(&w.points))
                .cloned()
                .collect(),
            place_areas: self
                .place_areas
                .iter()
                .filter(|area| in_box(area.x, area.z))
                .cloned()
                .collect(),
        }
    }
}

/// Elevation and unit surface normal returned by [`ElevationGrid::sample_with_normal`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ElevationSample {
    pub elevation: f32,
    /// Unit normal `[nx, ny, nz]` in local Y-up space (`ny > 0`).
    pub normal: [f32; 3],
}

/// 2D floating-point elevation grid in local meter space (`+X` East, `+Z` South).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ElevationGrid {
    pub width: usize,
    pub height: usize,
    pub origin_x: f64,
    pub origin_z: f64,
    pub cell_size_x: f64,
    pub cell_size_z: f64,
    /// Row-major (`row * width + col`) elevations in meters.
    pub elevations: Vec<f32>,
    pub no_data_value: Option<f32>,
}

impl ElevationGrid {
    /// Creates and validates an [`ElevationGrid`].
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        width: usize,
        height: usize,
        origin_x: f64,
        origin_z: f64,
        cell_size_x: f64,
        cell_size_z: f64,
        elevations: Vec<f32>,
        no_data_value: Option<f32>,
    ) -> Result<Self> {
        if width < 2 || height < 2 {
            return Err(GeoError::InvalidGrid(
                "elevation grid must be at least 2x2".to_string(),
            ));
        }
        if !cell_size_x.is_finite()
            || cell_size_x <= 0.0
            || !cell_size_z.is_finite()
            || cell_size_z <= 0.0
        {
            return Err(GeoError::InvalidGrid(
                "cell_size_x and cell_size_z must be positive and finite".to_string(),
            ));
        }
        if elevations.len() != width * height {
            return Err(GeoError::InvalidGrid(format!(
                "expected {} samples for {}x{} grid, got {}",
                width * height,
                width,
                height,
                elevations.len()
            )));
        }
        Ok(Self {
            width,
            height,
            origin_x,
            origin_z,
            cell_size_x,
            cell_size_z,
            elevations,
            no_data_value,
        })
    }

    /// Generates an elevation grid by evaluating `f(x_meters, z_meters)` at each grid node.
    pub fn from_fn<F>(
        width: usize,
        height: usize,
        origin_x: f64,
        origin_z: f64,
        cell_size_x: f64,
        cell_size_z: f64,
        mut f: F,
    ) -> Result<Self>
    where
        F: FnMut(f64, f64) -> f32,
    {
        let mut elevations = Vec::with_capacity(width * height);
        for r in 0..height {
            let z = origin_z + r as f64 * cell_size_z;
            for c in 0..width {
                let x = origin_x + c as f64 * cell_size_x;
                elevations.push(f(x, z));
            }
        }
        Self::new(
            width,
            height,
            origin_x,
            origin_z,
            cell_size_x,
            cell_size_z,
            elevations,
            None,
        )
    }

    /// Creates a flat constant-elevation grid.
    pub fn flat(
        width: usize,
        height: usize,
        origin_x: f64,
        origin_z: f64,
        cell_size_m: f64,
        elevation: f32,
    ) -> Result<Self> {
        Self::new(
            width,
            height,
            origin_x,
            origin_z,
            cell_size_m,
            cell_size_m,
            vec![elevation; width * height],
            None,
        )
    }

    /// Local meter bounds `[min_x, min_z, max_x, max_z]`.
    pub fn bounds_local(&self) -> [f64; 4] {
        [
            self.origin_x,
            self.origin_z,
            self.origin_x + (self.width - 1) as f64 * self.cell_size_x,
            self.origin_z + (self.height - 1) as f64 * self.cell_size_z,
        ]
    }

    /// Reads the raw grid cell `(col, row)`, returning `None` if out of bounds, invalid, or equal to `no_data_value`.
    pub fn get(&self, col: usize, row: usize) -> Option<f32> {
        if col >= self.width || row >= self.height {
            return None;
        }
        let v = self.elevations[row * self.width + col];
        if !v.is_finite() || v <= -450.0 || v >= 9000.0 {
            return None;
        }
        if let Some(nd) = self.no_data_value {
            if (v - nd).abs() <= 1e-4 {
                return None;
            }
        }
        Some(v)
    }

    fn get_clamped(&self, col: isize, row: isize) -> f32 {
        let c = col.clamp(0, self.width as isize - 1) as usize;
        let r = row.clamp(0, self.height as isize - 1) as usize;
        self.get(c, r).unwrap_or(0.0)
    }

    /// Samples elevation in meters at `(x, z)` using bilinear interpolation (clamped at grid borders).
    pub fn sample(&self, x: f64, z: f64) -> f32 {
        let fx = ((x - self.origin_x) / self.cell_size_x).clamp(0.0, (self.width - 1) as f64);
        let fz = ((z - self.origin_z) / self.cell_size_z).clamp(0.0, (self.height - 1) as f64);

        let c0 = (fx.floor() as usize).min(self.width - 2);
        let r0 = (fz.floor() as usize).min(self.height - 2);
        let tx = (fx - c0 as f64) as f32;
        let tz = (fz - r0 as f64) as f32;

        let h00 = self.get_clamped(c0 as isize, r0 as isize);
        let h10 = self.get_clamped(c0 as isize + 1, r0 as isize);
        let h01 = self.get_clamped(c0 as isize, r0 as isize + 1);
        let h11 = self.get_clamped(c0 as isize + 1, r0 as isize + 1);

        let top = h00 * (1.0 - tx) + h10 * tx;
        let bottom = h01 * (1.0 - tx) + h11 * tx;
        top * (1.0 - tz) + bottom * tz
    }

    /// Samples elevation in meters at `(x, z)` using Catmull-Rom bicubic interpolation.
    pub fn sample_bicubic(&self, x: f64, z: f64) -> f32 {
        self.sample_with_normal(x, z).elevation
    }

    /// Samples Catmull-Rom bicubic elevation and analytic surface normal `[nx, ny, nz]` at `(x, z)`.
    pub fn sample_with_normal(&self, x: f64, z: f64) -> ElevationSample {
        let fx = ((x - self.origin_x) / self.cell_size_x).clamp(0.0, (self.width - 1) as f64);
        let fz = ((z - self.origin_z) / self.cell_size_z).clamp(0.0, (self.height - 1) as f64);

        let c0 = (fx.floor() as isize).min(self.width as isize - 2);
        let r0 = (fz.floor() as isize).min(self.height as isize - 2);
        let tx = fx - c0 as f64;
        let tz = fz - r0 as f64;

        let wx = catmull_weights(tx);
        let dwx = catmull_deriv_weights(tx);
        let wz = catmull_weights(tz);
        let dwz = catmull_deriv_weights(tz);

        let mut h = 0.0_f64;
        let mut dh_du = 0.0_f64;
        let mut dh_dv = 0.0_f64;

        for (j, dj) in (-1_isize..=2).enumerate() {
            let mut row_val = 0.0_f64;
            let mut row_du = 0.0_f64;
            for (i, di) in (-1_isize..=2).enumerate() {
                let sample = self.get_clamped(c0 + di, r0 + dj) as f64;
                row_val += wx[i] * sample;
                row_du += dwx[i] * sample;
            }
            h += wz[j] * row_val;
            dh_du += wz[j] * row_du;
            dh_dv += dwz[j] * row_val;
        }

        let dh_dx = dh_du / self.cell_size_x;
        let dh_dz = dh_dv / self.cell_size_z;

        // Right-handed Y-up normal: tangent_z (0, dh_dz, 1) x tangent_x (1, dh_dx, 0) = (-dh_dx, 1, -dh_dz)
        let nx = -dh_dx;
        let ny = 1.0_f64;
        let nz = -dh_dz;
        let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-12);

        ElevationSample {
            elevation: h as f32,
            normal: [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32],
        }
    }

    /// Returns `(min_elevation, max_elevation)` across valid grid cells.
    pub fn min_max(&self) -> (f32, f32) {
        let mut min_v = f32::INFINITY;
        let mut max_v = f32::NEG_INFINITY;
        for r in 0..self.height {
            for c in 0..self.width {
                if let Some(v) = self.get(c, r) {
                    min_v = min_v.min(v);
                    max_v = max_v.max(v);
                }
            }
        }
        if min_v.is_finite() {
            (min_v, max_v)
        } else {
            (0.0, 0.0)
        }
    }
}

/// Elevations on a regular lon/lat lattice, north at the top, as a WCS hands them back before
/// anyone decides which local metre frame the terrain will use.
///
/// `west` and `north` are the centres of the first column and the first row, so neighbouring
/// tiles can be compared at the same ground position without any projection in between. A raster
/// whose nodes are not the same samples as its neighbour's cannot be stitched without a seam,
/// whatever frame they are converted to.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeoRaster {
    pub west: f64,
    pub north: f64,
    pub d_lon: f64,
    pub d_lat: f64,
    pub width: usize,
    pub height: usize,
    pub elevations: Vec<f32>,
    pub no_data_value: Option<f32>,
}

impl GeoRaster {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        west: f64,
        north: f64,
        d_lon: f64,
        d_lat: f64,
        width: usize,
        height: usize,
        elevations: Vec<f32>,
        no_data_value: Option<f32>,
    ) -> Result<Self> {
        if width < 2 || height < 2 {
            return Err(GeoError::InvalidGrid(
                "a geographic raster needs at least 2 x 2 samples".to_string(),
            ));
        }
        if !west.is_finite()
            || !north.is_finite()
            || !d_lon.is_finite()
            || !d_lat.is_finite()
            || d_lon <= 0.0
            || d_lat <= 0.0
        {
            return Err(GeoError::InvalidGrid(
                "geographic raster georeferencing must be finite with positive cells".to_string(),
            ));
        }
        if elevations.len() != width * height {
            return Err(GeoError::InvalidGrid(format!(
                "expected {} samples for a {}x{} geographic raster, got {}",
                width * height,
                width,
                height,
                elevations.len()
            )));
        }
        Ok(Self {
            west,
            north,
            d_lon,
            d_lat,
            width,
            height,
            elevations,
            no_data_value,
        })
    }

    /// `(lat, lon)` of one node of the lattice.
    pub fn node_degrees(&self, col: usize, row: usize) -> (f64, f64) {
        (
            self.north - row as f64 * self.d_lat,
            self.west + col as f64 * self.d_lon,
        )
    }

    /// `[min_lat, min_lon, max_lat, max_lon]` of the node lattice, without the half cell that the
    /// outer samples cover past it.
    pub fn node_bounds_degrees(&self) -> [f64; 4] {
        [
            self.north - (self.height - 1) as f64 * self.d_lat,
            self.west,
            self.north,
            self.west + (self.width - 1) as f64 * self.d_lon,
        ]
    }

    /// `[min_lat, min_lon, max_lat, max_lon]` the samples cover, half a cell past the outer nodes.
    pub fn cell_bounds_degrees(&self) -> [f64; 4] {
        let [min_lat, min_lon, max_lat, max_lon] = self.node_bounds_degrees();
        [
            min_lat - 0.5 * self.d_lat,
            min_lon - 0.5 * self.d_lon,
            max_lat + 0.5 * self.d_lat,
            max_lon + 0.5 * self.d_lon,
        ]
    }

    /// Reads one sample, treating missing and out-of-range elevations as holes.
    pub fn value(&self, col: usize, row: usize) -> Option<f32> {
        if col >= self.width || row >= self.height {
            return None;
        }
        let v = self.elevations[row * self.width + col];
        if !v.is_finite() || v <= -450.0 || v >= 9000.0 {
            return None;
        }
        if let Some(nd) = self.no_data_value {
            if (v - nd).abs() <= 1e-4 {
                return None;
            }
        }
        Some(v)
    }

    /// Index ranges of the nodes that fall inside `[lat0, lat1] x [lon0, lon1]`, clipped to this
    /// raster. `None` when they share no node.
    pub fn node_range(
        &self,
        lat0: f64,
        lat1: f64,
        lon0: f64,
        lon1: f64,
    ) -> Option<(std::ops::Range<usize>, std::ops::Range<usize>)> {
        let cols = degree_range(self.west, self.d_lon, self.width, lon0, lon1);
        let rows = degree_range(self.north, -self.d_lat, self.height, lat0, lat1);
        if cols.is_empty() || rows.is_empty() {
            return None;
        }
        Some((cols, rows))
    }

    /// Bilinear elevation at `(lat, lon)`, clamped at the outer nodes. `None` when the position
    /// falls outside the raster by more than half a cell or when a sample it needs is a hole.
    pub fn sample(&self, lat: f64, lon: f64) -> Option<f32> {
        // Half a cell of grace, plus a millimetre: projecting a node and unprojecting it back
        // lands half a millimetre off, and that must not read as "outside the tile".
        let grace = 0.5 + 1e-3;
        let fx = (lon - self.west) / self.d_lon;
        let fy = (self.north - lat) / self.d_lat;
        if fx < -grace || fy < -grace || fx > (self.width - 1) as f64 + grace || fy > (self.height - 1) as f64 + grace {
            return None;
        }
        let fx = fx.clamp(0.0, (self.width - 1) as f64);
        let fy = fy.clamp(0.0, (self.height - 1) as f64);
        let c0 = (fx.floor() as usize).min(self.width - 2);
        let r0 = (fy.floor() as usize).min(self.height - 2);
        let tx = (fx - c0 as f64) as f32;
        let ty = (fy - r0 as f64) as f32;
        let h00 = self.value(c0, r0)?;
        let h10 = self.value(c0 + 1, r0)?;
        let h01 = self.value(c0, r0 + 1)?;
        let h11 = self.value(c0 + 1, r0 + 1)?;
        let top = h00 * (1.0 - tx) + h10 * tx;
        let bottom = h01 * (1.0 - tx) + h11 * tx;
        Some(top * (1.0 - ty) + bottom * ty)
    }
}

/// Node indices of an axis (`count` nodes starting at `origin`, `step` apart and negative when the
/// axis runs south) that fall inside `[lo, hi]`, clipped to the axis. Half a cell of grace at each
/// end keeps the outer nodes of an axis that shares its edge with a neighbour.
fn degree_range(origin: f64, step: f64, count: usize, lo: f64, hi: f64) -> std::ops::Range<usize> {
    let a = (lo - origin) / step;
    let b = (hi - origin) / step;
    let (near, far) = if a <= b { (a, b) } else { (b, a) };
    let first = ((near - 0.5).ceil().max(0.0) as usize).min(count);
    let last = (((far + 0.5).floor() + 1.0).max(0.0) as usize).min(count);
    first.min(last)..last
}

fn catmull_weights(t: f64) -> [f64; 4] {
    let t2 = t * t;
    let t3 = t2 * t;
    [
        0.5 * (-t + 2.0 * t2 - t3),
        0.5 * (2.0 - 5.0 * t2 + 3.0 * t3),
        0.5 * (t + 4.0 * t2 - 3.0 * t3),
        0.5 * (-t2 + t3),
    ]
}

fn catmull_deriv_weights(t: f64) -> [f64; 4] {
    let t2 = t * t;
    [
        0.5 * (-1.0 + 4.0 * t - 3.0 * t2),
        0.5 * (-10.0 * t + 9.0 * t2),
        0.5 * (1.0 + 8.0 * t - 9.0 * t2),
        0.5 * (-2.0 * t + 3.0 * t2),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bbox_area_and_grid_tiling() {
        // ~1 km x 1 km square near Madrid
        let bbox = BoundingBox::from_center_radius_m(40.4168, -3.7038, 500.0).unwrap();
        let area = bbox.km2();
        assert!(area > 0.95 && area < 1.05, "expected ~1.0 km2, got {area}");

        let cells = bbox.split_into_cells(250.0).unwrap();
        assert_eq!(cells.len(), 16);
        assert_eq!(cells[0].tile_id(), "tile_r0_c0");
    }

    #[test]
    fn corridor_cells_filters_away_off_route_cells() {
        // Diagonal SW -> NE polyline of ~3 km
        let pts = vec![(40.770, -4.020), (40.790, -3.995)];
        let envelope = BoundingBox::from_points(&pts, 200.0).unwrap();
        let full_cells = envelope.split_into_cells(400.0).unwrap();
        let corridor = BoundingBox::corridor_cells_with_size(&pts, 200.0, 400.0).unwrap();

        assert!(!corridor.is_empty());
        assert!(
            corridor.len() < full_cells.len(),
            "corridor ({}) should cull corners from full grid ({})",
            corridor.len(),
            full_cells.len()
        );
    }

    #[test]
    fn elevation_grid_bilinear_and_bicubic_normal() {
        // Tilted plane z_elev = 100 + 0.1 * x - 0.2 * z
        let grid = ElevationGrid::from_fn(10, 10, -50.0, -50.0, 10.0, 10.0, |x, z| {
            (100.0 + 0.1 * x - 0.2 * z) as f32
        })
        .unwrap();

        let bil = grid.sample(15.0, -5.0);
        let expected = 100.0 + 0.1 * 15.0 - 0.2 * (-5.0);
        assert!((bil - expected as f32).abs() < 1e-4, "bil={bil}");

        let bic = grid.sample_with_normal(15.0, -5.0);
        assert!(
            (bic.elevation - expected as f32).abs() < 1e-4,
            "bic={}",
            bic.elevation
        );
        // Normal to plane h = 100 + 0.1x - 0.2z is proportional to (-0.1, 1.0, +0.2)
        let norm_len = (0.1_f32.squared() + 1.0 + 0.2_f32.squared()).sqrt();
        assert!((bic.normal[0] - (-0.1 / norm_len)).abs() < 1e-4);
        assert!((bic.normal[1] - (1.0 / norm_len)).abs() < 1e-4);
        assert!((bic.normal[2] - (0.2 / norm_len)).abs() < 1e-4);
    }
}
