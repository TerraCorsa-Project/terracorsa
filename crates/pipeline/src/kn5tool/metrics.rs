// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Measurements taken along the AI line of a track, from its geometry.
//!
//! The structure pass of [`super::scan`] cannot answer the questions a reviewer actually asks —
//! how many metres one texel of the ground covers under the car, how many trees stand within
//! 150 m, how wide the tarmac is, how rough the profile is — because they need the vertices. This
//! module walks the geometry once and keeps only accumulators: a weighted list of texel densities
//! per band, tree clusters, the road triangles and the box of the whole scene.
//!
//! Texel density is the number that tells sharp from blurry: the metres a triangle covers divided
//! by the texels its UVs cover is the size of one texel on the ground. A road at 3 cm per texel is
//! crisp under the wheel; at 40 cm the asphalt is a smear of the orthophoto.

use std::collections::HashMap;

use terracorsa_road_solver::square::Squared;

use serde::Serialize;
use terracorsa_ac_formats::kn5_walk::{
    walk_kn5_file, Kn5MaterialEntry, Kn5MeshVisit, Kn5Sink,
};
use terracorsa_ac_formats::transform_point;

use super::scan::{surface_key, Bounds, ModelScan, SceneScan};
use super::Track;

/// Lateral distance under which a surface counts as the road itself, in metres.
pub const ROAD_BAND_M: f32 = 15.0;
/// Lateral distance under which a surface counts as the verge, in metres.
pub const VERGE_BAND_M: f32 = 15.0;
/// Lateral distance under which a surface counts as the near ground, in metres.
pub const GROUND_BAND_M: f32 = 100.0;
/// Distances at which trees are counted, in metres.
pub const TREE_BANDS_M: [f32; 3] = [50.0, 150.0, 500.0];
/// Lateral distances that bound the bands the ground skin is counted in, in metres.
pub const GROUND_BAND_EDGES_M: [f32; 4] = [0.0, 20.0, 50.0, 200.0];
/// Lateral distance under which triangles and draw calls are counted, in metres.
pub const ENVELOPE_M: f32 = 200.0;
/// Shortest cluster that counts as a tree rather than as a tuft of ground cover, in metres.
pub const TREE_MIN_HEIGHT_M: f32 = 1.5;
/// Cell of the grid that answers "how far is the AI line from here", in metres.
const ROUTE_CELL_M: f32 = 16.0;
/// Cell of the grid that says whether a point is near the route at all, in metres.
///
/// It is coarser than the lookup grid on purpose: the corridor is stamped once per cell the line
/// crosses, and at 32 m a 40 km route stamps millions of cells before the geometry is even read.
const CORRIDOR_CELL_M: f32 = 128.0;
/// How far the corridor grid marks, in metres. A cell it does not mark is at least
/// [`CORRIDOR_M`] minus one cell away from the line, which is what lets a far triangle be
/// rejected without a search.
const CORRIDOR_M: f32 = 1024.0;
/// Cell of the grid the foliage cards are clustered with, in metres.
const TREE_CLUSTER_CELL_M: f32 = 2.5;
/// Largest footprint one clump may grow to before it stops being a tree and starts being a forest,
/// in metres. A merged vegetation mesh is one cloud of cards over a whole hillside, and without this
/// cap the neighbouring clumps chain into a single lump tens of metres across.
const TREE_MAX_FOOTPRINT_M: f32 = 6.0;
/// Share of the texels of a texture that must be cut away for an alpha-tested card to read as
/// foliage rather than as a fence or a sign.
const FOLIAGE_CUT_SHARE: f32 = 0.5;

/// Distribution of the metres one texel covers, weighted by the area of every triangle.
#[derive(Debug, Clone, Serialize, Default)]
pub struct DensityStats {
    pub triangles: usize,
    /// Area the band covers, in square metres.
    pub area_m2: f64,
    /// Metres per texel, weighted by area.
    pub median: Option<f32>,
    pub p90: Option<f32>,
}

#[derive(Default)]
struct DensityAccumulator {
    samples: Vec<(f32, f32)>,
    area: f64,
    triangles: usize,
}

impl DensityAccumulator {
    fn add(&mut self, density: f32, area: f32) {
        if !density.is_finite() || density <= 0.0 || area <= 0.0 {
            return;
        }
        self.samples.push((density, area));
        self.area += f64::from(area);
        self.triangles += 1;
    }

    fn merge(&mut self, other: DensityAccumulator) {
        self.samples.extend(other.samples);
        self.area += other.area;
        self.triangles += other.triangles;
    }

    fn finish(&mut self) -> DensityStats {
        self.samples
            .sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let total: f64 = self.samples.iter().map(|(_, weight)| f64::from(*weight)).sum();
        let quantile = |q: f64| -> Option<f32> {
            if self.samples.is_empty() || total <= 0.0 {
                return None;
            }
            let target = total * q;
            let mut running = 0.0_f64;
            for (value, weight) in &self.samples {
                running += f64::from(*weight);
                if running >= target {
                    return Some(*value);
                }
            }
            self.samples.last().map(|(value, _)| *value)
        };
        DensityStats {
            triangles: self.triangles,
            area_m2: self.area,
            median: quantile(0.5),
            p90: quantile(0.9),
        }
    }
}

/// One clump of vegetation, which is how a tree is counted: a track batches hundreds of cards into
/// a single mesh, so the mesh count says nothing about the forest.
#[derive(Debug, Clone, Copy)]
struct Cluster {
    centroid: [f32; 3],
    min_y: f32,
    max_y: f32,
    /// Footprint in the plane, which is what stops a clump from swallowing its neighbours.
    min: [f32; 2],
    max: [f32; 2],
    cards: usize,
}

impl Cluster {
    /// Whether adding `other` keeps the clump inside the footprint of one tree.
    fn fits_with(&self, other: &Cluster) -> bool {
        let x = self.max[0].max(other.max[0]) - self.min[0].min(other.min[0]);
        let z = self.max[1].max(other.max[1]) - self.min[1].min(other.min[1]);
        x <= TREE_MAX_FOOTPRINT_M && z <= TREE_MAX_FOOTPRINT_M
    }

    fn absorb(&self, other: &Cluster) -> Cluster {
        let cards = self.cards + other.cards;
        // Weighted by the number of cards, so the centroid of a clump is where its foliage is.
        let centred = |first: f32, second: f32| {
            if cards == 0 {
                first
            } else {
                (first * self.cards as f32 + second * other.cards as f32) / cards as f32
            }
        };
        Cluster {
            centroid: [
                centred(self.centroid[0], other.centroid[0]),
                centred(self.centroid[1], other.centroid[1]),
                centred(self.centroid[2], other.centroid[2]),
            ],
            min_y: self.min_y.min(other.min_y),
            max_y: self.max_y.max(other.max_y),
            min: [self.min[0].min(other.min[0]), self.min[1].min(other.min[1])],
            max: [self.max[0].max(other.max[0]), self.max[1].max(other.max[1])],
            cards,
        }
    }
}

/// Groups foliage cards into one clump per tree.
///
/// The unit is the cell, not the card: a merged mesh holds thousands of cards and one node per card
/// would cost a few hundred megabytes on a full stage. A card joins the clump of its cell and then
/// the clumps of the neighbouring cells, while the joined clump still fits in the footprint of one
/// tree — that is what keeps two rows of a forest from becoming one lump.
#[derive(Default)]
struct TreeClusters {
    parent: Vec<usize>,
    cells: HashMap<(i32, i32), Vec<usize>>,
    clusters: Vec<Cluster>,
}

impl TreeClusters {
    fn find(&mut self, index: usize) -> usize {
        let mut root = index;
        while self.parent[root] != root {
            root = self.parent[root];
        }
        let mut current = index;
        while self.parent[current] != root {
            let next = self.parent[current];
            self.parent[current] = root;
            current = next;
        }
        root
    }

    fn union(&mut self, a: usize, b: usize) -> usize {
        let root_a = self.find(a);
        let root_b = self.find(b);
        if root_a == root_b {
            return root_a;
        }
        let merged = self.clusters[root_a].absorb(&self.clusters[root_b]);
        self.clusters[root_a] = merged;
        self.parent[root_b] = root_a;
        root_a
    }

    /// Records one card, given the three corners of its triangle.
    fn add_card(&mut self, corners: [[f32; 3]; 3]) {
        let centroid = [
            (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
            (corners[0][1] + corners[1][1] + corners[2][1]) / 3.0,
            (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
        ];
        let mut min = [f32::INFINITY; 2];
        let mut max = [f32::NEG_INFINITY; 2];
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for corner in &corners {
            min[0] = min[0].min(corner[0]);
            min[1] = min[1].min(corner[2]);
            max[0] = max[0].max(corner[0]);
            max[1] = max[1].max(corner[2]);
            min_y = min_y.min(corner[1]);
            max_y = max_y.max(corner[1]);
        }
        let cell = (
            (centroid[0] / TREE_CLUSTER_CELL_M).round() as i32,
            (centroid[2] / TREE_CLUSTER_CELL_M).round() as i32,
        );
        let index = match self.cells.get(&cell).and_then(|list| list.first().copied()) {
            Some(index) => index,
            None => {
                let index = self.clusters.len();
                self.clusters.push(Cluster {
                    centroid,
                    min_y,
                    max_y,
                    min,
                    max,
                    cards: 0,
                });
                self.parent.push(index);
                self.cells.entry(cell).or_default().push(index);
                index
            }
        };
        let root = self.find(index);
        let card = Cluster {
            centroid,
            min_y,
            max_y,
            min,
            max,
            cards: 1,
        };
        let grown = self.clusters[root].absorb(&card);
        self.clusters[root] = grown;
        // Then the neighbouring clumps, as long as the joined one still reads as one tree.
        let mut members: Vec<usize> = Vec::new();
        for dx in -1..=1 {
            for dz in -1..=1 {
                let neighbours: Vec<usize> = self
                    .cells
                    .get(&(cell.0 + dx, cell.1 + dz))
                    .cloned()
                    .unwrap_or_default();
                for other in neighbours {
                    let other = self.find(other);
                    if !members.contains(&other) {
                        members.push(other);
                    }
                }
            }
        }
        let mut root = self.find(index);
        for other in members {
            if other == root {
                continue;
            }
            let other = self.find(other);
            if other == root {
                continue;
            }
            if !self.clusters[root].fits_with(&self.clusters[other]) {
                continue;
            }
            root = self.union(root, other);
        }
    }

    /// Clumps tall enough to be a tree rather than a tuft of grass.
    fn finish(mut self, min_height_m: f32) -> Vec<Cluster> {
        let mut out = Vec::new();
        for index in 0..self.clusters.len() {
            if self.find(index) != index {
                continue;
            }
            let cluster = self.clusters[index];
            if cluster.max_y - cluster.min_y >= min_height_m {
                out.push(cluster);
            }
        }
        out
    }
}

/// Grid that answers how far the AI line is from a point, with a corridor mask so a point far from
/// the route costs one hash lookup instead of an expanding search.
pub struct RouteIndex {
    points: Vec<[f32; 3]>,
    grid: HashMap<(i32, i32), Vec<u32>>,
    corridor: std::collections::HashSet<(i32, i32)>,
    /// Rings needed to cover the whole line, so an unbounded search terminates.
    max_ring: i32,
    pub length_m: f32,
}

impl RouteIndex {
    /// Indexes `points` (resampled here to a 2 m step) and marks the corridor around them.
    pub fn new(points: &[[f32; 3]]) -> Self {
        let points = super::resample(points, 2.0);
        let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (index, point) in points.iter().enumerate() {
            grid.entry(Self::cell_of(point[0], point[2]))
                .or_default()
                .push(index as u32);
        }
        // The corridor is stamped once per corridor cell the line crosses, not once per point: a
        // point every 2 m would stamp the same cells a thousand times over and cost more than the
        // whole geometry pass.
        let reach = (CORRIDOR_M / CORRIDOR_CELL_M).ceil() as i32;
        let mut along: std::collections::HashSet<(i32, i32)> = std::collections::HashSet::new();
        for point in &points {
            along.insert((
                (point[0] / CORRIDOR_CELL_M).round() as i32,
                (point[2] / CORRIDOR_CELL_M).round() as i32,
            ));
        }
        let mut corridor = std::collections::HashSet::with_capacity(along.len() * 81);
        for (cx, cz) in along {
            for dx in -reach..=reach {
                for dz in -reach..=reach {
                    corridor.insert((cx + dx, cz + dz));
                }
            }
        }
        let mut bbox = (f32::INFINITY, f32::NEG_INFINITY);
        for point in &points {
            bbox.0 = bbox.0.min(point[0]).min(point[2]);
            bbox.1 = bbox.1.max(point[0]).max(point[2]);
        }
        Self {
            length_m: super::route_length(&points),
            points,
            grid,
            corridor,
            max_ring: (((bbox.1 - bbox.0) / ROUTE_CELL_M).ceil() as i32).max(0) + 2,
        }
    }

    fn cell_of(x: f32, z: f32) -> (i32, i32) {
        (
            (x / ROUTE_CELL_M).floor() as i32,
            (z / ROUTE_CELL_M).floor() as i32,
        )
    }

    /// Distance in 2D to the nearest point of the line, as `(distance, point index)`.
    pub fn nearest(&self, x: f32, z: f32) -> Option<(f32, usize)> {
        self.nearest_within(x, z, f32::INFINITY)
    }

    /// Distance in 2D to the nearest point of the line, `None` beyond `limit` metres.
    pub fn nearest_within(&self, x: f32, z: f32, limit: f32) -> Option<(f32, usize)> {
        if self.points.is_empty() {
            return None;
        }
        // The corridor mask answers "farther than the corridor" in one hash lookup, which is what
        // saves the millions of far-away triangles of a terrain that faces the whole valley. A cell
        // that is not marked is at least `CORRIDOR_M - CORRIDOR_CELL_M` from the line, so the
        // shortcut is only taken when the limit is under that.
        if limit <= CORRIDOR_M - CORRIDOR_CELL_M
            && !self.corridor.contains(&(
                (x / CORRIDOR_CELL_M).round() as i32,
                (z / CORRIDOR_CELL_M).round() as i32,
            ))
        {
            return None;
        }
        let cell = Self::cell_of(x, z);
        let max_ring = match limit.is_finite() {
            true => ((limit / ROUTE_CELL_M).ceil() as i32 + 1).min(self.max_ring),
            false => self.max_ring,
        };
        let mut best = f32::INFINITY;
        let mut best_index = 0_usize;
        for ring in 0..=max_ring {
            // Every point of this ring and the next ones is at least `ring · cell` away.
            if best <= ring as f32 * ROUTE_CELL_M {
                break;
            }
            for (cx, cz) in ring_cells(cell, ring) {
                let Some(indices) = self.grid.get(&(cx, cz)) else {
                    continue;
                };
                for &index in indices {
                    let point = self.points[index as usize];
                    let dx = point[0] - x;
                    let dz = point[2] - z;
                    let distance = (dx * dx + dz * dz).sqrt();
                    if distance < best {
                        best = distance;
                        best_index = index as usize;
                    }
                }
            }
        }
        if best.is_finite() && best <= limit {
            Some((best, best_index))
        } else {
            None
        }
    }

    /// The points of the line, resampled every 2 m.
    pub fn points(&self) -> &[[f32; 3]] {
        &self.points
    }

    /// Distance in 2D from a point to the line itself, as a polyline: `(distance, point index)`.
    ///
    /// Measuring to the nearest vertex would leave a floor of half the sampling step, which on a
    /// five-metre resample is metres of apparent residual for a transform that is exact. The two
    /// segments that meet at the nearest vertex are the ones the answer is on.
    pub fn project(&self, x: f32, z: f32, limit: f32) -> Option<([f32; 3], usize, f32)> {
        let (distance, index) = self.nearest_within(x, z, limit)?;
        if self.points.len() < 2 {
            return Some((self.points[index], index, distance));
        }
        let mut best = (self.points[index], index, distance);
        for other in [index.saturating_sub(1), index] {
            if other + 1 >= self.points.len() {
                continue;
            }
            let (a, b) = (self.points[other], self.points[other + 1]);
            let ab = [b[0] - a[0], b[2] - a[2]];
            let length_squared = ab[0] * ab[0] + ab[1] * ab[1];
            if length_squared < 1e-9 {
                continue;
            }
            let ap = [x - a[0], z - a[2]];
            let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / length_squared).clamp(0.0, 1.0);
            let closest = [
                a[0] + ab[0] * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + ab[1] * t,
            ];
            let dx = x - closest[0];
            let dz = z - closest[2];
            let segment = (dx * dx + dz * dz).sqrt();
            if segment < best.2 {
                best = (closest, other, segment);
            }
        }
        Some(best)
    }
}

/// Lateral distance to the line with a cached field, so the millions of triangles of a terrain do
/// not each pay an expanding search.
///
/// A cell of the field is exact at its centre; a query interpolates the four cells around it, which
/// is smooth enough to sort ground into bands of metres. Where the answer decides between the road
/// and the verge — under 30 m — the exact distance is measured instead, because that is where the
/// bands are narrow.
struct RouteField {
    cell: f32,
    values: HashMap<(i32, i32), f32>,
}

impl RouteField {
    fn new() -> Self {
        Self {
            cell: ROUTE_CELL_M,
            values: HashMap::new(),
        }
    }

    /// Distance to the line, `None` beyond the ground band.
    fn distance(&mut self, route: &RouteIndex, x: f32, z: f32) -> Option<f32> {
        let x0 = (x / self.cell).floor() * self.cell;
        let z0 = (z / self.cell).floor() * self.cell;
        let fx = ((x - x0) / self.cell).clamp(0.0, 1.0);
        let fz = ((z - z0) / self.cell).clamp(0.0, 1.0);
        let mut value = 0.0_f32;
        for (dx, dz, weight) in [
            (0.0_f32, 0.0_f32, (1.0 - fx) * (1.0 - fz)),
            (1.0, 0.0, fx * (1.0 - fz)),
            (0.0, 1.0, (1.0 - fx) * fz),
            (1.0, 1.0, fx * fz),
        ] {
            if weight <= 0.0 {
                continue;
            }
            value += weight * self.corner(route, x0 + dx * self.cell, z0 + dz * self.cell);
        }
        if value <= 30.0 {
            return route
                .nearest_within(x, z, 30.0)
                .map(|(distance, _)| distance);
        }
        if value > GROUND_BAND_M {
            None
        } else {
            Some(value)
        }
    }

    /// Distance at a cell centre, measured once and kept.
    fn corner(&mut self, route: &RouteIndex, x: f32, z: f32) -> f32 {
        let key = (
            (x / self.cell).floor() as i32,
            (z / self.cell).floor() as i32,
        );
        if let Some(value) = self.values.get(&key) {
            return *value;
        }
        let reach = GROUND_BAND_M * 1.2;
        let value = route
            .nearest_within(x, z, reach)
            .map(|(distance, _)| distance)
            .unwrap_or(reach);
        self.values.insert(key, value);
        value
    }
}

/// The cells of the ring at Chebyshev distance `ring` around `centre`.
fn ring_cells(centre: (i32, i32), ring: i32) -> Vec<(i32, i32)> {
    if ring == 0 {
        return vec![centre];
    }
    let mut cells = Vec::with_capacity((ring as usize + 1) * 8);
    for offset in -ring..=ring {
        cells.push((centre.0 + offset, centre.1 - ring));
        cells.push((centre.0 + offset, centre.1 + ring));
    }
    for offset in (-ring + 1)..ring {
        cells.push((centre.0 - ring, centre.1 + offset));
        cells.push((centre.0 + ring, centre.1 + offset));
    }
    cells
}

/// Width of the drivable surface along the route.
#[derive(Debug, Clone, Serialize)]
pub struct WidthStats {
    pub samples: usize,
    pub median_m: f32,
    pub p10_m: f32,
    pub p90_m: f32,
}

/// Height of the road relative to the AI line at one lateral offset, over the whole route.
#[derive(Debug, Clone, Serialize)]
pub struct CrossSample {
    /// Lateral offset in metres: positive is to the right of the direction of travel.
    pub offset_m: f32,
    /// Median of `road - AI line`, `None` when no station has road there.
    pub delta_median_m: Option<f32>,
    /// Share of the stations that found road at that offset.
    pub coverage: f32,
}

/// Profile roughness of the road, from the same analysis `terracorsa audit` runs.
#[derive(Debug, Clone, Serialize)]
pub struct RoughnessStats {
    pub samples: usize,
    /// Samples with no drivable triangle under them.
    pub missing: usize,
    /// 95th percentile of the high-pass size of the profile, in metres.
    pub high_pass_p95_m: f32,
    pub high_pass_p50_m: f32,
    /// 95th percentile of `|asphalt - AI line|`, in metres.
    pub delta_to_ai_p95_m: f32,
    /// Jumps between consecutive samples over 5 cm.
    pub steps: usize,
    /// Samples whose crest unloads a car at 150 km/h.
    pub crest_samples_150: usize,
}

/// Triangles and draw calls near the AI line.
#[derive(Debug, Clone, Serialize)]
pub struct EnvelopeStats {
    pub radius_m: f32,
    pub triangles: u64,
    pub vertices: u64,
    pub draw_calls: usize,
}

/// Triangles and horizontal area of the ground skin in one band of lateral distances.
///
/// The ground is what the driver sees fall away beside the road, and the count that says whether
/// it is coarse is how many square metres one triangle covers: a band with 2 m cells has
/// `2/2² = 0,5` triangles per square metre whatever the tessellation does with its diagonals.
#[derive(Debug, Clone, Serialize)]
pub struct GroundBandStats {
    /// Inner lateral distance of the band, in metres.
    pub from_m: f32,
    /// Outer lateral distance of the band, in metres.
    pub to_m: f32,
    pub triangles: u64,
    /// Horizontal area covered by those triangles, in square metres.
    pub area_m2: f64,
}

impl GroundBandStats {
    /// Side of the square cell that would give this density, in metres.
    pub fn cell_m(&self) -> Option<f32> {
        if self.triangles == 0 || self.area_m2 <= 0.0 {
            return None;
        }
        Some((2.0 * self.area_m2 / self.triangles as f64).sqrt() as f32)
    }
}

/// Everything measured along the AI line of one track.
#[derive(Debug, Clone, Serialize)]
pub struct TrackMetrics {
    pub length_m: f32,
    /// Exact box of every vertex read.
    pub bounds: Bounds,
    pub triangles_scanned: u64,
    pub density_road: DensityStats,
    pub density_verge: DensityStats,
    pub density_ground: DensityStats,
    /// The same three bands measured on the tiled layers of the multi-layer shaders, which is what
    /// is painted on top of the macro texture rather than the photo itself.
    pub density_road_detail: DensityStats,
    pub density_verge_detail: DensityStats,
    pub density_ground_detail: DensityStats,
    pub trees_within_50m: usize,
    pub trees_within_150m: usize,
    pub trees_within_500m: usize,
    pub trees_total: usize,
    pub tree_meshes: usize,
    pub tree_triangles: u64,
    pub tree_height_median_m: f32,
    pub tree_height_p90_m: f32,
    pub tree_height_max_m: f32,
    /// Trees per kilometre of route, within 500 m.
    pub trees_per_km: f32,
    pub envelope: EnvelopeStats,
    /// Triangles of the ground skin by lateral distance: 0-20, 20-50 and 50-200 m.
    pub ground_bands: Vec<GroundBandStats>,
    pub road_width: Option<WidthStats>,
    pub cross_section: Vec<CrossSample>,
    pub roughness: Option<RoughnessStats>,
}

/// What one walk of the geometry accumulates.
struct GeometryMetrics<'a> {
    route: &'a RouteIndex,
    /// Cached lateral distance of the triangles, so no triangle pays an expanding search.
    field: RouteField,
    /// Texels of the diffuse texture of each material of the file, resolved once.
    material_texels: Vec<f32>,
    /// The tiled layers of a multi-layer material, when it has them, resolved once as well.
    material_layers: Vec<MaterialLayers>,
    /// Whether the material alone says the mesh is vegetation, whatever the mesh is called.
    material_vegetation: Vec<bool>,
    /// Diffuse textures of the alpha-tested materials, which are the cards that could be foliage.
    alpha_textures: Vec<String>,
    /// Share of the texels of a texture that its alpha cuts away, once it has been decoded.
    cut: HashMap<String, f32>,
    matrix: [f32; 16],
    bounds: Bounds,
    triangles: u64,
    density_road: DensityAccumulator,
    density_verge: DensityAccumulator,
    density_ground: DensityAccumulator,
    density_road_detail: DensityAccumulator,
    density_verge_detail: DensityAccumulator,
    density_ground_detail: DensityAccumulator,
    trees: TreeClusters,
    tree_meshes: usize,
    tree_triangles: u64,
    road_triangles: Vec<[[f32; 3]; 3]>,
    ground_bands: [GroundBandStats; GROUND_BAND_EDGES_M.len() - 1],
}

impl<'a> GeometryMetrics<'a> {
    fn new(route: &'a RouteIndex, model: &ModelScan, matrix: [f32; 16]) -> Self {
        let texture_sizes: HashMap<String, (u32, u32)> = model
            .textures
            .iter()
            .filter_map(|texture| {
                texture
                    .kind
                    .size()
                    .map(|size| (texture.name.to_ascii_lowercase(), size))
            })
            .collect();
        // Texels of the diffuse texture of each material, resolved once: looking the name up per
        // triangle costs an allocation per triangle, which is minutes on a full stage.
        let material_texels: Vec<f32> = model
            .materials
            .iter()
            .map(|material| {
                material
                    .diffuse_texture()
                    .and_then(|name| texture_sizes.get(&name.to_ascii_lowercase()).copied())
                    .map(|(width, height)| width as f32 * height as f32)
                    .unwrap_or(0.0)
            })
            .collect();
        let material_layers: Vec<MaterialLayers> = model
            .materials
            .iter()
            .map(|material| MaterialLayers::of(material, &texture_sizes))
            .collect();
        let material_vegetation: Vec<bool> = model
            .materials
            .iter()
            .map(|material| {
                material.is_tree_shader() || super::scan::is_tree_family(&material.name)
            })
            .collect();
        // Only the diffuse of an alpha-tested material has to be looked at pixel by pixel: that is
        // where a texture cut away by its alpha reads as foliage and a fence does not.
        let mut alpha_textures: Vec<String> = Vec::new();
        for (index, material) in model.materials.iter().enumerate() {
            if !material.alpha_tested || material_vegetation.get(index).copied().unwrap_or(false) {
                continue;
            }
            if let Some(name) = material.diffuse_texture() {
                let name = name.to_ascii_lowercase();
                if !alpha_textures.contains(&name) {
                    alpha_textures.push(name);
                }
            }
        }
        Self {
            route,
            field: RouteField::new(),
            material_texels,
            material_layers,
            material_vegetation,
            alpha_textures,
            cut: HashMap::new(),
            matrix,
            bounds: Bounds::empty(),
            triangles: 0,
            density_road: DensityAccumulator::default(),
            density_verge: DensityAccumulator::default(),
            density_ground: DensityAccumulator::default(),
            density_road_detail: DensityAccumulator::default(),
            density_verge_detail: DensityAccumulator::default(),
            density_ground_detail: DensityAccumulator::default(),
            trees: TreeClusters::default(),
            tree_meshes: 0,
            tree_triangles: 0,
            road_triangles: Vec::new(),
            ground_bands: std::array::from_fn(|index| GroundBandStats {
                from_m: GROUND_BAND_EDGES_M[index],
                to_m: GROUND_BAND_EDGES_M[index + 1],
                triangles: 0,
                area_m2: 0.0,
            }),
        }
    }

    /// Files one triangle's metres per texel in the band it belongs to.
    fn add_density(&mut self, road: bool, lateral: f32, density: f32, area: f32) {
        if road && lateral <= ROAD_BAND_M {
            self.density_road.add(density, area);
        }
        if lateral <= VERGE_BAND_M {
            // The verge is what is beside the tarmac, not the tarmac itself: measuring the road
            // twice would hide the shoulder under its own numbers.
            if !road {
                self.density_verge.add(density, area);
            }
        } else if lateral <= GROUND_BAND_M {
            self.density_ground.add(density, area);
        }
    }

    /// The same for the tiled layers that sit on top of the macro texture.
    fn add_detail_density(&mut self, road: bool, lateral: f32, density: f32, area: f32) {
        if road && lateral <= ROAD_BAND_M {
            self.density_road_detail.add(density, area);
        }
        if lateral <= VERGE_BAND_M {
            if !road {
                self.density_verge_detail.add(density, area);
            }
        } else if lateral <= GROUND_BAND_M {
            self.density_ground_detail.add(density, area);
        }
    }

    /// Whether a mesh is vegetation: by its material, by its name, or by being an alpha-tested card
    /// whose texture is mostly cut away.
    fn is_vegetation(&self, mesh: &Kn5MeshVisit<'_>) -> bool {
        let id = usize::try_from(mesh.entry.material_id).ok();
        if id
            .and_then(|index| self.material_vegetation.get(index))
            .copied()
            .unwrap_or(false)
        {
            return true;
        }
        if super::scan::is_tree_family(mesh.name) {
            return true;
        }
        // A cut-out card with no other sign: foliage is what a texture of leaves and holes looks
        // like, while a fence or a sign is cut out of its texture too and is not a tree.
        let cut = mesh
            .material
            .and_then(|material| material.diffuse_texture())
            .and_then(|name| self.cut.get(&name.to_ascii_lowercase()))
            .copied()
            .unwrap_or(0.0);
        if cut >= FOLIAGE_CUT_SHARE
            && !super::scan::is_not_vegetation(mesh.name)
            && mesh
                .material
                .map(|material| !super::scan::is_not_vegetation(&material.name))
                .unwrap_or(true)
        {
            return true;
        }
        false
    }
}

/// Metres one texel covers over a triangle of `world_area` and `uv_area`.
fn texel_density(texels: f32, world_area: f32, uv_area: f32) -> Option<f32> {
    if texels <= 0.0 || uv_area <= 1e-12 || world_area <= 0.0 {
        return None;
    }
    Some((world_area / (uv_area * texels)).sqrt())
}

/// The layers of a multi-layer shader.
///
/// A terrain tile of Assetto Corsa is not one texture: `ksMultilayer_fresnel_nm` draws a macro
/// texture (the aerial photo, whose UVs the mesh carries and usually span the tile once) and blends
/// four tiled detail layers over it by a mask, each tiled by its own multiplier. Measuring only the
/// first texture reports whichever the file happens to bind first; the metres per texel of the photo
/// is the number that says how sharp the ground looks, and the detail layers say what is painted on
/// top of it.
#[derive(Debug, Clone, Copy, Default)]
struct MaterialLayers {
    /// `(texels, uv multiplier)` of the middle detail layer, `None` when the material has none.
    detail: Option<(f32, f32)>,
}

impl MaterialLayers {
    fn of(material: &Kn5MaterialEntry, sizes: &HashMap<String, (u32, u32)>) -> Self {
        if !is_multilayer_shader(&material.shader) {
            return Self::default();
        }
        let mut layers: Vec<(f32, f32)> = Vec::new();
        for mapping in &material.mappings {
            let slot = mapping.name.to_ascii_lowercase();
            // Only the colour layers: a normal map is not what makes a surface look sharp and the
            // mask is a blend weight, not a surface.
            if !slot.starts_with("txdetail") || slot.contains("nm") {
                continue;
            }
            let Some((width, height)) = sizes.get(&mapping.texture.to_ascii_lowercase()) else {
                continue;
            };
            layers.push((
                *width as f32 * *height as f32,
                detail_multiplier(material, &slot),
            ));
        }
        if layers.is_empty() {
            return Self::default();
        }
        // The middle one of the set: the shader blends four layers by its mask and the report wants
        // one number that stands for the detail work, not the finest of the four.
        layers.sort_by(|a, b| {
            let key = |layer: &(f32, f32)| layer.0 * layer.1 * layer.1;
            key(a).partial_cmp(&key(b)).unwrap_or(std::cmp::Ordering::Equal)
        });
        Self {
            detail: Some(layers[layers.len() / 2]),
        }
    }
}

/// Whether a shader blends a macro texture with tiled detail layers.
fn is_multilayer_shader(shader: &str) -> bool {
    let lower = shader.to_ascii_lowercase();
    lower.contains("multilayer") || lower.contains("multimap")
}

/// How much a detail layer scales the UVs of the mesh: `multR`, `multG`, `multB` and `multA` on the
/// multi-layer shaders, `detailUVMultiplier` on the multi-map ones.
fn detail_multiplier(material: &Kn5MaterialEntry, slot: &str) -> f32 {
    let channel = slot
        .rsplit_once("detail")
        .map(|(_, rest)| rest.chars().next().unwrap_or(' '))
        .unwrap_or(' ');
    let named = match channel {
        'r' => Some("multR"),
        'g' => Some("multG"),
        'b' => Some("multB"),
        'a' => Some("multA"),
        _ => None,
    };
    if let Some(name) = named {
        if let Some(value) = material.property(name) {
            return value.max(1.0);
        }
    }
    material.property("detailUVMultiplier").unwrap_or(1.0).max(1.0)
}

/// Whether a name is the ground skin of the corridor: the terrain tile itself, not the verge, the
/// shoulder or the ditch, which are their own meshes.
fn is_ground_skin(name: &str) -> bool {
    let Some(key) = surface_key(name) else {
        return false;
    };
    if key != "GRASS" && key != "DIRT" {
        return false;
    }
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    let Some(rest) = rest.strip_prefix(key) else {
        return false;
    };
    let rest = rest.trim_start_matches('_');
    rest.starts_with("tile_") || rest.starts_with("slope_tile_") || rest.starts_with("terrain_")
}

/// Area of a triangle projected on the horizontal plane.
fn horizontal_area(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f32 {
    0.5 * ((b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2])).abs()
}

fn triangle_area(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f32 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let cross = [
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    ];
    0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt()
}

fn uv_area(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let ac = [c[0] - a[0], c[1] - a[1]];
    0.5 * (ab[0] * ac[1] - ab[1] * ac[0]).abs()
}

/// Largest of the three axis scales of a transform, for scaling a bounding radius.
fn matrix_scale(m: &[f32; 16]) -> f32 {
    let axis = |x: f32, y: f32, z: f32| (x * x + y * y + z * z).sqrt();
    axis(m[0], m[1], m[2])
        .max(axis(m[4], m[5], m[6]))
        .max(axis(m[8], m[9], m[10]))
}

impl Kn5Sink for GeometryMetrics<'_> {
    fn wants_geometry(&mut self, _name: &str, entry: &terracorsa_ac_formats::Kn5MeshEntry) -> bool {
        // The preview carries the vertex count only; the index count comes after the vertices.
        entry.vertices >= 3
    }

    fn mesh(&mut self, mesh: &Kn5MeshVisit<'_>) {
        let world = terracorsa_ac_formats::multiply(&self.matrix, &mesh.world);
        let material = mesh.material;
        let is_tree = self.is_vegetation(mesh);
        if is_tree {
            self.tree_meshes += 1;
            self.tree_triangles += mesh.triangles() as u64;
        }
        // Only the finest tier of a tree is counted: a stage emits the same tree as `lod0`
        // (`0..260 m`) and as `lod1` (`240..900 m`), and counting both would report twice the
        // forest.
        let count_cards = is_tree && mesh.entry.lod_in <= 0.0;
        // The tarmac: the band the texel density of the asphalt is measured on.
        let road = surface_key(mesh.name) == Some("ROAD");
        // The lane the wheels drive on, tarmac or the loose surface of a gravel stage: what the
        // width, the cross-section and the profile roughness of the track are measured from.
        let drivable = crate::audit::is_drivable_mesh_name(mesh.name);
        let mut positions: Vec<[f32; 3]> = Vec::with_capacity(mesh.positions.len());
        for position in mesh.positions {
            positions.push(transform_point(&world, *position));
        }
        for position in &positions {
            self.bounds.extend(*position);
        }
        self.triangles += mesh.triangles() as u64;
        // The texel density is only measured where a diffuse texture exists, and only for the
        // meshes that reach the bands around the line: a terrain tile a kilometre away has no band
        // to report and would cost a lookup per triangle.
        let id = usize::try_from(mesh.entry.material_id).ok();
        let texels = id
            .and_then(|index| self.material_texels.get(index))
            .copied()
            .unwrap_or(0.0);
        let detail = id
            .and_then(|index| self.material_layers.get(index))
            .and_then(|layers| layers.detail);
        // A band measures the surface under the car: a card cut out of its texture is not a
        // surface, and a mesh the game does not draw (a collision hull) is not one either, so
        // neither is allowed to decide how sharp the ground looks.
        let is_surface = mesh.entry.is_visible && !material.is_some_and(|material| material.alpha_tested);
        let sphere_center = transform_point(&world, mesh.entry.sphere_center);
        let radius = mesh.entry.sphere_radius * matrix_scale(&world);
        // The ground skin is counted by band whatever its texture does: it is the surface that
        // tells coarse from fine beside the road, and every tile of it is drawn.
        let ground_skin = mesh.entry.is_visible
            && is_ground_skin(mesh.name)
            && self
                .route
                .nearest_within(
                    sphere_center[0],
                    sphere_center[2],
                    GROUND_BAND_EDGES_M[GROUND_BAND_EDGES_M.len() - 1] + radius,
                )
                .is_some();
        let bands = is_surface
            && (texels > 0.0 || detail.is_some())
            && self
                .route
                .nearest_within(sphere_center[0], sphere_center[2], GROUND_BAND_M + radius)
                .is_some();
        for triangle in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (
                triangle[0] as usize,
                triangle[1] as usize,
                triangle[2] as usize,
            );
            let corners = [positions[i0], positions[i1], positions[i2]];
            let area = triangle_area(corners[0], corners[1], corners[2]);
            if area <= 0.0 {
                continue;
            }
            let centroid = [
                (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
                (corners[0][1] + corners[1][1] + corners[2][1]) / 3.0,
                (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
            ];
            if count_cards {
                self.trees.add_card(corners);
            }
            if drivable {
                self.road_triangles.push(corners);
            }
            if ground_skin {
                let horizontal = horizontal_area(corners[0], corners[1], corners[2]);
                if let Some(lateral) = self.field.distance(self.route, centroid[0], centroid[2]) {
                    if let Some(band) = self
                        .ground_bands
                        .iter_mut()
                        .find(|band| lateral >= band.from_m && lateral < band.to_m)
                    {
                        band.triangles += 1;
                        band.area_m2 += f64::from(horizontal);
                    }
                }
            }
            if !bands {
                continue;
            }
            let Some(lateral) = self.field.distance(self.route, centroid[0], centroid[2]) else {
                continue;
            };
            let uv = uv_area(mesh.uvs[i0], mesh.uvs[i1], mesh.uvs[i2]);
            if let Some(density) = texel_density(texels, area, uv) {
                self.add_density(road, lateral, density, area);
            }
            // The tiled layers of a multi-layer shader: the mesh UVs scaled by the multiplier the
            // material declares, which is what makes a detail layer sharp and the photo coarse.
            if let Some((detail_texels, multiplier)) = detail {
                if let Some(density) = texel_density(detail_texels, area, uv * multiplier * multiplier)
                {
                    self.add_detail_density(road, lateral, density, area);
                }
            }
        }
    }

    fn wants_texture_data(
        &mut self,
        _index: usize,
        texture: &terracorsa_ac_formats::Kn5TextureEntry,
    ) -> bool {
        let name = texture.name.to_ascii_lowercase();
        self.alpha_textures.iter().any(|candidate| candidate == &name)
    }

    fn texture_data(
        &mut self,
        _index: usize,
        texture: &terracorsa_ac_formats::Kn5TextureEntry,
        bytes: &[u8],
    ) {
        let Ok((width, height, rgba)) = terracorsa_ac_formats::decode_image_rgba8(bytes) else {
            return;
        };
        let total = (width as usize * height as usize).max(1);
        let mut cut = 0_usize;
        for pixel in rgba.chunks_exact(4) {
            if pixel[3] < 128 {
                cut += 1;
            }
        }
        self.cut
            .insert(texture.name.to_ascii_lowercase(), cut as f32 / total as f32);
    }
}

/// Keeps one cluster per spot, so a tree that a track emits in two chunks is counted once.
///
/// The clusters of a file are already merged by [`TreeClusters`]; this second pass works across
/// files, keeping the tallest one at each cell of the same grid.
fn dedupe_clusters(clusters: Vec<Cluster>) -> Vec<Cluster> {
    let mut kept: HashMap<(i32, i32), usize> = HashMap::with_capacity(clusters.len());
    let mut out: Vec<Cluster> = Vec::with_capacity(clusters.len());
    for cluster in clusters {
        let cell = (
            (cluster.centroid[0] / TREE_CLUSTER_CELL_M).round() as i32,
            (cluster.centroid[2] / TREE_CLUSTER_CELL_M).round() as i32,
        );
        match kept.get(&cell) {
            Some(&index) => {
                let existing = out[index];
                if cluster.max_y - cluster.min_y > existing.max_y - existing.min_y {
                    out[index] = cluster;
                }
            }
            None => {
                kept.insert(cell, out.len());
                out.push(cluster);
            }
        }
    }
    out
}

/// Measures everything of a track that needs its geometry.
pub fn measure(track: &Track, scene: &SceneScan) -> Result<TrackMetrics, String> {
    let route = RouteIndex::new(&track.ai);
    let mut bounds = Bounds::empty();
    let mut road_triangles: Vec<[[f32; 3]; 3]> = Vec::new();
    let mut density_road = DensityAccumulator::default();
    let mut density_verge = DensityAccumulator::default();
    let mut density_ground = DensityAccumulator::default();
    let mut density_road_detail = DensityAccumulator::default();
    let mut density_verge_detail = DensityAccumulator::default();
    let mut density_ground_detail = DensityAccumulator::default();
    let mut clusters: Vec<Cluster> = Vec::new();
    let mut tree_meshes = 0;
    let mut tree_triangles = 0_u64;
    let mut triangles = 0_u64;
    let mut ground_bands: [GroundBandStats; GROUND_BAND_EDGES_M.len() - 1] =
        std::array::from_fn(|index| GroundBandStats {
            from_m: GROUND_BAND_EDGES_M[index],
            to_m: GROUND_BAND_EDGES_M[index + 1],
            triangles: 0,
            area_m2: 0.0,
        });
    for model in &scene.models {
        let Some(track_model) = track
            .models
            .iter()
            .find(|candidate| candidate.file == model.file)
        else {
            continue;
        };
        let mut sink = GeometryMetrics::new(&route, model, track_model.matrix);
        walk_kn5_file(&model.path, &mut sink)
            .map_err(|error| format!("cannot read {}: {error}", model.path.display()))?;
        bounds.union(&sink.bounds);
        road_triangles.extend(sink.road_triangles);
        density_road.merge(sink.density_road);
        density_verge.merge(sink.density_verge);
        density_ground.merge(sink.density_ground);
        density_road_detail.merge(sink.density_road_detail);
        density_verge_detail.merge(sink.density_verge_detail);
        density_ground_detail.merge(sink.density_ground_detail);
        clusters.extend(sink.trees.finish(TREE_MIN_HEIGHT_M));
        tree_meshes += sink.tree_meshes;
        tree_triangles += sink.tree_triangles;
        triangles += sink.triangles;
        for (total, model) in ground_bands.iter_mut().zip(sink.ground_bands.iter()) {
            total.triangles += model.triangles;
            total.area_m2 += model.area_m2;
        }
    }
    let length_m = route.length_m;
    // The same tree appears in the track chunk and again in the mid terrain chunk, so the clusters
    // of every file are deduplicated by position before they are counted.
    let clusters = dedupe_clusters(clusters);
    let mut within = [0_usize; 3];
    let mut heights: Vec<f32> = Vec::with_capacity(clusters.len());
    for cluster in &clusters {
        heights.push(cluster.max_y - cluster.min_y);
        for (band, limit) in TREE_BANDS_M.iter().enumerate() {
            if route
                .nearest_within(cluster.centroid[0], cluster.centroid[2], *limit)
                .is_some()
            {
                within[band] += 1;
            }
        }
    }
    heights.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let quantile = |q: f32| -> f32 {
        if heights.is_empty() {
            return 0.0;
        }
        let index = ((heights.len() - 1) as f32 * q).round() as usize;
        heights[index.min(heights.len() - 1)]
    };
    let trees_per_km = if length_m > 1.0 {
        clusters.len() as f32 / (length_m / 1000.0)
    } else {
        0.0
    };
    let envelope = envelope(scene, &route);
    let (road_width, cross_section) = road_profile(&road_triangles, &route);
    let roughness = roughness(track, &road_triangles);
    Ok(TrackMetrics {
        length_m,
        bounds,
        triangles_scanned: triangles,
        density_road: density_road.finish(),
        density_verge: density_verge.finish(),
        density_ground: density_ground.finish(),
        density_road_detail: density_road_detail.finish(),
        density_verge_detail: density_verge_detail.finish(),
        density_ground_detail: density_ground_detail.finish(),
        trees_within_50m: within[0],
        trees_within_150m: within[1],
        trees_within_500m: within[2],
        trees_total: clusters.len(),
        tree_meshes,
        tree_triangles,
        tree_height_median_m: quantile(0.5),
        tree_height_p90_m: quantile(0.9),
        tree_height_max_m: heights.last().copied().unwrap_or(0.0),
        trees_per_km,
        envelope,
        ground_bands: ground_bands.to_vec(),
        road_width,
        cross_section,
        roughness,
    })
}

/// Triangles, vertices and draw calls whose bounding sphere is within [`ENVELOPE_M`] of the line.
fn envelope(scene: &SceneScan, route: &RouteIndex) -> EnvelopeStats {
    let mut out = EnvelopeStats {
        radius_m: ENVELOPE_M,
        triangles: 0,
        vertices: 0,
        draw_calls: 0,
    };
    for model in &scene.models {
        for mesh in &model.meshes {
            if !mesh.is_drawn() {
                continue;
            }
            // The lookup is bounded by the corridor so a mesh with a huge radius cannot turn into
            // a search over the whole grid; a mesh that reaches into the envelope from outside the
            // corridor is one of the merged terrain chunks, and the radius carries it.
            let limit = (ENVELOPE_M + mesh.radius).min(CORRIDOR_M - CORRIDOR_CELL_M);
            let Some((distance, _)) =
                route.nearest_within(mesh.center[0], mesh.center[2], limit)
            else {
                continue;
            };
            if distance - mesh.radius > ENVELOPE_M {
                continue;
            }
            out.triangles += mesh.triangles as u64;
            out.vertices += mesh.vertices as u64;
            out.draw_calls += 1;
        }
    }
    out
}

/// Width of the lane and its profile across, from the physics drivable triangles: the tarmac of a
/// road or the loose surface of a gravel stage.
fn road_profile(
    triangles: &[[[f32; 3]; 3]],
    route: &RouteIndex,
) -> (Option<WidthStats>, Vec<CrossSample>) {
    if triangles.is_empty() || route.points().is_empty() {
        return (None, Vec::new());
    }
    let surface = crate::audit::RoadSurface::from_triangles(triangles.to_vec());
    let offsets = [-5.0_f32, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
    let mut widths: Vec<f32> = Vec::new();
    let mut deltas: Vec<Vec<Option<f32>>> = vec![Vec::new(); offsets.len()];
    let points = route.points();
    let step = 10.0_f32;
    let mut travelled = 0.0_f32;
    let mut last = points[0];
    let mut stations = 0_usize;
    for (index, point) in points.iter().enumerate() {
        travelled += ((point[0] - last[0]).squared() + (point[2] - last[2]).squared()).sqrt();
        last = *point;
        if travelled < step {
            continue;
        }
        travelled = 0.0;
        stations += 1;
        let ahead = points[(index + 3).min(points.len() - 1)];
        let direction = [ahead[0] - point[0], ahead[2] - point[2]];
        let length = (direction[0] * direction[0] + direction[1] * direction[1]).sqrt();
        if length < 1e-4 {
            continue;
        }
        let right = [-direction[1] / length, direction[0] / length];
        let y_ref = point[1];
        let mut extents = [0.0_f32; 2];
        for (side, sign) in [1.0_f32, -1.0].iter().enumerate() {
            let mut at = 0.0_f32;
            while at < 20.0 {
                at += 0.25;
                let x = point[0] + right[0] * sign * at;
                let z = point[2] + right[1] * sign * at;
                if surface.height(x, z, y_ref).is_none()
                    && surface.height(x, z, y_ref + 2.0).is_none()
                {
                    break;
                }
                extents[side] = at;
            }
        }
        let width = extents[0] + extents[1];
        if width > 0.5 {
            widths.push(width);
        }
        for (slot, offset) in offsets.iter().enumerate() {
            let x = point[0] + right[0] * offset;
            let z = point[2] + right[1] * offset;
            let height = surface
                .height(x, z, y_ref)
                .or_else(|| surface.height(x, z, y_ref + 2.0))
                .or_else(|| surface.height(x, z, y_ref - 2.0));
            deltas[slot].push(height.map(|height| height - point[1]));
        }
    }
    let width_stats = if widths.is_empty() {
        None
    } else {
        widths.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let pick = |q: f32| {
            let index = ((widths.len() - 1) as f32 * q).round() as usize;
            widths[index.min(widths.len() - 1)]
        };
        Some(WidthStats {
            samples: widths.len(),
            median_m: pick(0.5),
            p10_m: pick(0.1),
            p90_m: pick(0.9),
        })
    };
    let cross_section = offsets
        .iter()
        .enumerate()
        .map(|(slot, offset)| {
            let values: Vec<f32> = deltas[slot].iter().flatten().copied().collect();
            let median = if values.is_empty() {
                None
            } else {
                let mut sorted = values;
                sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                Some(sorted[sorted.len() / 2])
            };
            let coverage = if stations == 0 || deltas[slot].is_empty() {
                0.0
            } else {
                deltas[slot].iter().filter(|value| value.is_some()).count() as f32
                    / deltas[slot].len() as f32
            };
            CrossSample {
                offset_m: *offset,
                delta_median_m: median,
                coverage,
            }
        })
        .collect();
    (width_stats, cross_section)
}

/// Profile roughness the way `terracorsa audit` measures it.
fn roughness(track: &Track, road_triangles: &[[[f32; 3]; 3]]) -> Option<RoughnessStats> {
    if track.ai.len() < 4 || road_triangles.is_empty() {
        return None;
    }
    let surface = crate::audit::RoadSurface::from_triangles(road_triangles.to_vec());
    let samples = crate::audit::sample_ai_line(&track.ai, &surface, crate::audit::SAMPLE_STEP_M);
    if samples.is_empty() {
        return None;
    }
    let report = crate::audit::analyze(&samples, &crate::audit::AuditConfig::default());
    Some(RoughnessStats {
        samples: report.samples,
        missing: report.missing,
        high_pass_p95_m: report.high_pass.p95,
        high_pass_p50_m: report.high_pass.p50,
        delta_to_ai_p95_m: report.delta_to_ai.p95,
        steps: report.step_count,
        crest_samples_150: report
            .speeds
            .iter()
            .find(|speed| (speed.speed_kmh - 150.0).abs() < 1.0)
            .map(|speed| speed.road_samples)
            .unwrap_or(0),
    })
}
