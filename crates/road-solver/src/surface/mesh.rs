// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Step 2 of the surface core: one triangle mesh of the whole ground, in plan.
//!
//! The planar map (step 1) is clipped to a rectangle (a tile), and the edges of all its regions
//! go into a constrained Delaunay triangulation as edges that no triangle may cross. Borders are
//! split into short steps, and a fixed grid of ground points fills the open areas away from them.
//! There is no automatic refinement: on a real network (grazing angles, near-parallel ways) it
//! either explodes or stops half done, while this costs a known number of points every time.
//!
//! The result covers the rectangle with no gaps and no overlaps, and every triangle lies wholly
//! inside one region, so it gets exactly one surface class (or none, for open ground).
//!
//! Because the road and the terrain are the same mesh, there is no seam to stitch between them:
//! the edge of the carriageway is an edge shared by a road triangle and a ground triangle.

use std::collections::HashMap;

use crate::square::Squared;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};

use super::mesh_guard::{
    dump_tile, guarded, reconcile_borders, rectangle_mesh, Constraints, Fallback, MeshReport,
};
use super::plan::{shape_box, shape_contains, PlanPoint, Shape, ShapeIndex, SurfaceClass, SurfacePlan};
use crate::types::TerrainSampler;

/// Tuning of the triangulation.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshConfig {
    /// Every point is moved onto a grid of this step, and points in the same cell merge into one
    /// (shared region borders, rounding). A power of two keeps the grid exact in floating point.
    pub snap_m: f64,
    /// Region borders are split so that no piece is longer than this.
    pub border_step_m: f64,
    /// Spacing of the ground grid past the last of `ground_bands`. Its points are aligned to the
    /// world, not to the tile, so two neighbouring tiles share them.
    pub ground_spacing_m: f64,
    /// The graded ground grid, in increasing reach: the ground within the reach of a band of the
    /// borders of a road's own cross-section is filled with that band's spacing (see
    /// [`carries_ground_shape`]). Empty leaves one flat grid.
    pub ground_bands: Vec<GroundBand>,
    /// A grid point closer than this fraction of the spacing to a border is left out, so that
    /// no needle triangle forms between it and the border.
    pub ground_clearance: f64,
    /// A point of a graded band whose ground already lies this close to the coarse grid that
    /// covers it is left out: the fine step there only adds triangles, since the coarse one draws
    /// the same surface. Zero keeps every point of every band.
    pub ground_flat_tolerance_m: f64,
    /// How far past the borders of the road's own cross-section the graded bands are kept
    /// whatever the ground does, in metres: the ditch, the level verge, the face of a fill and
    /// the crest of a cut all lie within it, and the mesh has to hold their shape.
    pub ground_shape_reach_m: f64,
    /// Triangles with an angle below this get a clean-up pass (0 turns it off).
    pub clean_up_angle_deg: f64,
    /// The clean-up leaves triangles smaller than this alone.
    pub clean_up_min_area_m2: f64,
    /// The clean-up adds at most this fraction of the points already there.
    pub clean_up_budget: f64,
}

/// One band of the graded ground grid.
///
/// The ground is meshed finely where it is seen from the road and coarsely on the hillside, and
/// the step grows with the distance to the nearest border of the road's own cross-section. The
/// reaches below follow what a hand-made track of the same road measures: ~1 m next to the
/// asphalt, ~2 m on the slope, ~3 m out to 200 m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundBand {
    /// Grid step of this band.
    pub spacing_m: f64,
    /// Distance to the nearest border of the road this band reaches out to.
    pub reach_m: f64,
}

/// Metres past the paved edge over which the ground beside a road is the shape of the road's own
/// cross-section and not the terrain: the cut of `heights::SIDE_CUT_REACH_M` and the level verge
/// and face of a fill, which run out to the verge the way is given (up to 25 m). The graded bands
/// are kept over all of it whatever the ground does; past it the heights take the terrain, and a
/// point that refines flat ground earns nothing.
pub const GROUND_SHAPE_REACH_M: f64 = 26.0;

/// Whether the borders of `class` carry the shape the heights give the ground beside a road.
///
/// The asphalt, its shoulder and its pavement are the edge the cross-section falls from or climbs
/// to, the verge is the ditch, the level strip and the talud themselves, and the ring of a paved
/// slab is where the ground comes flush off the paving. A footpath, the deck of a bridge and the
/// border between two looks are edges of the plan that carry no height of their own: the ground
/// beside them is the terrain, so grading it buys nothing but triangles.
fn carries_ground_shape(class: SurfaceClass) -> bool {
    matches!(
        class,
        SurfaceClass::Carriageway
            | SurfaceClass::Shoulder
            | SurfaceClass::Sidewalk
            | SurfaceClass::Verge
            | SurfaceClass::Paving
    )
}

impl Default for MeshConfig {
    fn default() -> Self {
        Self {
            snap_m: 1.0 / 128.0,
            border_step_m: 5.0,
            ground_spacing_m: 8.0,
            ground_bands: vec![
                GroundBand { spacing_m: 1.0, reach_m: 6.0 },
                GroundBand { spacing_m: 2.0, reach_m: 40.0 },
                GroundBand { spacing_m: 3.0, reach_m: 200.0 },
            ],
            ground_clearance: 0.5,
            ground_flat_tolerance_m: 0.03,
            ground_shape_reach_m: GROUND_SHAPE_REACH_M,
            clean_up_angle_deg: 20.0,
            clean_up_min_area_m2: 1.0,
            clean_up_budget: 0.3,
        }
    }
}

/// The ground mesh in plan.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PlanMesh {
    pub vertices: Vec<PlanPoint>,
    /// Counter-clockwise in plan (`x` east, `z` south).
    pub triangles: Vec<[u32; 3]>,
    /// The surface of each triangle; `None` is open ground outside every road band.
    pub classes: Vec<Option<SurfaceClass>>,
}

impl PlanMesh {
    /// Area of one triangle, positive.
    pub fn triangle_area(&self, t: usize) -> f64 {
        let [a, b, c] = self.triangles[t].map(|i| self.vertices[i as usize]);
        ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs() * 0.5
    }

    /// Total area of the triangles of `class`.
    pub fn class_area(&self, class: Option<SurfaceClass>) -> f64 {
        (0..self.triangles.len())
            .filter(|&t| self.classes[t] == class)
            .map(|t| self.triangle_area(t))
            .sum()
    }
}

fn rect_shape(bounds: [f64; 4]) -> Vec<Shape> {
    let [x0, z0, x1, z1] = bounds;
    vec![vec![vec![[x0, z0], [x1, z0], [x1, z1], [x0, z1]]]]
}

/// The plan cut to `bounds` (`[min_x, min_z, max_x, max_z]`).
pub fn clip_plan(plan: &SurfacePlan, bounds: [f64; 4]) -> SurfacePlan {
    let rect = rect_shape(bounds);
    let clip = |shapes: &[Shape]| -> Vec<Shape> {
        if shapes.is_empty() {
            return Vec::new();
        }
        // The whole list goes into the cut, also the shapes that do not reach the tile: the
        // overlay is not a per-shape operation, and handing it a shorter list moves the last
        // digits of the vertices it keeps. Only the plan it is given can tell.
        shapes
            .to_vec()
            .overlay(&rect, OverlayRule::Intersect, FillRule::NonZero)
    };
    SurfacePlan {
        carriageway: clip(&plan.carriageway),
        shoulder: clip(&plan.shoulder),
        path: clip(&plan.path),
        verge: clip(&plan.verge),
        deck: clip(&plan.deck),
        sidewalk: clip(&plan.sidewalk),
        paving: clip(&plan.paving),
        looks: plan
            .looks
            .iter()
            .map(|(material, shapes)| (*material, clip(shapes)))
            .filter(|(_, shapes)| !shapes.is_empty())
            .collect(),
        // Lines, not regions: the mesh cuts them to the tile as it does the centrelines.
        seams: plan.seams.clone(),
    }
}

/// Merges points closer than the snap distance and remembers the edges between them.
struct EdgeSet {
    snap: f64,
    /// The tile's sides as snap-grid indices `[x0, z0, x1, z1]`, when there is a tile.
    sides: Option<[i64; 4]>,
    index: HashMap<(i64, i64), usize>,
    points: Vec<PlanPoint>,
    edges: Vec<[usize; 2]>,
    /// Whether the edge is a border of the road's own cross-section (see [`carries_ground_shape`]),
    /// in the order of `edges`.
    shapes: Vec<bool>,
    /// The edge of each pair of points, so a border two regions share is kept once and takes the
    /// flags of both.
    seen: HashMap<[usize; 2], usize>,
}

/// A point closer than this to a tile side lies on it. The crossings the clipping computes can
/// be off by a few millimetres at the coordinates of a real map; with a tighter tolerance they
/// were kept a grid cell inside and left a hair-thin strip of ground along the tile edge, right
/// across the road.
const ON_SIDE_M: f64 = 0.02;

impl EdgeSet {
    fn new(snap: f64) -> Self {
        Self {
            snap,
            sides: None,
            index: HashMap::new(),
            points: Vec::new(),
            edges: Vec::new(),
            shapes: Vec::new(),
            seen: HashMap::new(),
        }
    }

    /// Snap-grid index of one coordinate. Only a point that really lies on a tile side may land
    /// on it: one a few millimetres inside would otherwise be put on the side by the rounding,
    /// and appear on this tile's border but not on the neighbour's. It stays one cell inside.
    fn snap_axis(&self, v: f64, axis: usize) -> i64 {
        let k = (v / self.snap).round() as i64;
        let Some(sides) = self.sides else { return k };
        let (lo, hi) = (sides[axis], sides[axis + 2]);
        let lo_m = lo as f64 * self.snap;
        let hi_m = hi as f64 * self.snap;
        if k == lo && (v - lo_m).abs() > ON_SIDE_M {
            lo + 1
        } else if k == hi && (v - hi_m).abs() > ON_SIDE_M {
            hi - 1
        } else {
            k
        }
    }

    fn point(&mut self, p: PlanPoint) -> usize {
        let key = (self.snap_axis(p[0], 0), self.snap_axis(p[1], 1));
        let next = self.points.len();
        let id = *self.index.entry(key).or_insert(next);
        if id == next {
            // The point moves onto its cell: two points on the same border (the tile edge, say)
            // become exactly collinear instead of a hair apart, which would leave needle
            // triangles that refinement can never fix.
            self.points
                .push([key.0 as f64 * self.snap, key.1 as f64 * self.snap]);
        }
        id
    }

    fn segment(&mut self, p: PlanPoint, q: PlanPoint, shape: bool) {
        let (a, b) = (self.point(p), self.point(q));
        self.edge(a, b, shape);
    }

    /// Records the edge `a`–`b`, merging it with the one already there when the two regions it
    /// separates both name it.
    fn edge(&mut self, a: usize, b: usize, shape: bool) {
        if a == b {
            return;
        }
        let key = if a < b { [a, b] } else { [b, a] };
        if let Some(&i) = self.seen.get(&key) {
            self.shapes[i] |= shape;
            return;
        }
        self.seen.insert(key, self.edges.len());
        self.edges.push([a, b]);
        self.shapes.push(shape);
    }

    fn ring(&mut self, ring: &[PlanPoint], shape: bool) {
        let n = ring.len();
        if n < 2 {
            return;
        }
        for i in 0..n {
            let a = self.point(ring[i]);
            let b = self.point(ring[(i + 1) % n]);
            self.edge(a, b, shape);
        }
    }
}

/// A region of the mesh smaller than this is a sliver, not a surface of its own.
const SLIVER_REGION_M2: f64 = 0.5;

/// What the tables indexed by a face or by a vertex hold where there is no entry.
const NOT_A_FACE: u32 = u32::MAX;

/// Triangulates the plan inside `bounds` (`[min_x, min_z, max_x, max_z]`).
pub fn triangulate(plan: &SurfacePlan, bounds: [f64; 4], config: &MeshConfig) -> PlanMesh {
    triangulate_with_lines(plan, &[], bounds, config)
}

/// [`triangulate`] with extra lines that must be edges of the mesh: the centrelines of the
/// roads, so the crown of the carriageway (its ridge along the middle) is a row of vertices
/// instead of being flattened inside triangles that span from one edge to the other.
pub fn triangulate_with_lines(
    plan: &SurfacePlan,
    lines: &[Vec<PlanPoint>],
    bounds: [f64; 4],
    config: &MeshConfig,
) -> PlanMesh {
    triangulate_with_lines_report(plan, lines, bounds, config, None).0
}

/// [`triangulate_with_lines`], also saying what the tile's input had to be fixed into and whether
/// the library had to be given up on, so the build journal can note the tile that degraded.
///
/// `ground` is the terrain the heights will take, when it is known: the graded bands then leave
/// out the points that only refine a surface the coarse grid already draws (see
/// [`MeshConfig::ground_flat_tolerance_m`]). Without it every band is filled as it stands.
///
/// No input can make this panic: the borders are reconciled first, the triangulation is retried
/// on safer paths when the library still fails, and the last resort is the tile's own rectangle.
pub fn triangulate_with_lines_report(
    plan: &SurfacePlan,
    lines: &[Vec<PlanPoint>],
    bounds: [f64; 4],
    config: &MeshConfig,
    ground: Option<&dyn TerrainSampler>,
) -> (PlanMesh, MeshReport) {
    let clipped = clip_plan(plan, bounds);
    let mut set = EdgeSet::new(config.snap_m);
    let [x0, z0, x1, z1] = bounds;
    set.sides = Some([x0, z0, x1, z1].map(|v| (v / config.snap_m).round() as i64));
    set.ring(&[[x0, z0], [x1, z0], [x1, z1], [x0, z1]], false);
    for class in SurfaceClass::ALL {
        let shape = carries_ground_shape(class);
        for outline in clipped.shapes(class) {
            for ring in outline {
                set.ring(ring, shape);
            }
        }
    }
    for line in lines {
        for pair in line.windows(2) {
            if let Some((p, q)) = clip_segment(pair[0], pair[1], bounds) {
                set.segment(p, q, false);
            }
        }
    }

    // Borders split into short steps. Each edge is split once, so a border shared by two regions
    // gets the same points on both sides.
    let mut segments: Vec<[usize; 2]> = Vec::with_capacity(set.edges.len());
    // Whether each segment is a border of the road's own cross-section, in the order of `segments`.
    let mut shapes: Vec<bool> = Vec::with_capacity(set.edges.len());
    let edges = std::mem::take(&mut set.edges);
    let edge_shapes = std::mem::take(&mut set.shapes);
    let split = |set: &mut EdgeSet,
                 segments: &mut Vec<[usize; 2]>,
                 shapes: &mut Vec<bool>,
                 a: usize,
                 b: usize,
                 shape: bool| {
        let (p, q) = (set.points[a], set.points[b]);
        let len = ((q[0] - p[0]).squared() + (q[1] - p[1]).squared()).sqrt();
        let pieces = (len / config.border_step_m).ceil().max(1.0) as usize;
        let mut prev = a;
        for k in 1..=pieces {
            let next = if k == pieces {
                b
            } else {
                let f = k as f64 / pieces as f64;
                set.point([p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f])
            };
            if next != prev {
                segments.push([prev, next]);
                shapes.push(shape);
            }
            prev = next;
        }
    };
    // The four sides of the tile are split canonically: every point any edge puts on a side
    // (the corners and where region borders cross it, which the neighbouring tile sees too),
    // sorted along it, with even steps between consecutive ones. Splitting the edges lying on a
    // side one by one would depend on which regions touch it from inside, and two neighbouring
    // tiles would put different points on their common border: a crack.
    let corners = [set.point([x0, z0]), set.point([x1, z1])];
    let (sx0, sz0) = (set.points[corners[0]][0], set.points[corners[0]][1]);
    let (sx1, sz1) = (set.points[corners[1]][0], set.points[corners[1]][1]);
    // Side k: (fixed coordinate axis, its value, axis to sort along).
    let sides = [(0usize, sx0, 1usize), (0, sx1, 1), (1, sz0, 0), (1, sz1, 0)];
    let on_side = |p: PlanPoint, k: usize| p[sides[k].0] == sides[k].1;
    let mut side_points: [Vec<usize>; 4] = Default::default();
    for &[a, b] in &edges {
        for v in [a, b] {
            for (k, list) in side_points.iter_mut().enumerate() {
                if on_side(set.points[v], k) {
                    list.push(v);
                }
            }
        }
    }
    for ([a, b], shape) in edges.into_iter().zip(edge_shapes) {
        let lies_on_a_side = (0..4).any(|k| on_side(set.points[a], k) && on_side(set.points[b], k));
        if !lies_on_a_side {
            split(&mut set, &mut segments, &mut shapes, a, b, shape);
        }
    }
    for (k, mut list) in side_points.into_iter().enumerate() {
        let along = sides[k].2;
        list.sort_by(|&p, &q| set.points[p][along].total_cmp(&set.points[q][along]));
        list.dedup();
        for pair in list.windows(2) {
            split(&mut set, &mut segments, &mut shapes, pair[0], pair[1], false);
        }
    }
    let border_points = set.points.len();
    debug_assert_eq!(shapes.len(), segments.len());

    // Ground grid: aligned to the world and graded by the distance to the nearest border of the
    // road's own cross-section, so the ground next to the shoulder is finely meshed and the
    // hillside keeps the base step. The sides of the tile are borders of this mesh but not real
    // ones — grading by them would fill every tile along its own edge, in a grid anyone would see
    // — so they are left out.
    let mut real: Vec<bool> = vec![true; segments.len()];
    for (i, [a, b]) in segments.iter().enumerate() {
        if (0..4).any(|k| on_side(set.points[*a], k) && on_side(set.points[*b], k)) {
            real[i] = false;
        }
    }
    // The bands, in increasing reach; the last one takes in everything past the last reach.
    let mut bands: Vec<(f64, f64, f64)> = Vec::with_capacity(config.ground_bands.len() + 1);
    let mut reached = 0.0_f64;
    for band in &config.ground_bands {
        if band.spacing_m > 0.0 && band.reach_m > reached {
            bands.push((band.spacing_m, reached, band.reach_m));
            reached = band.reach_m;
        }
    }
    bands.push((config.ground_spacing_m, reached, f64::INFINITY));
    let widest = bands
        .iter()
        .map(|(spacing, _, _)| *spacing)
        .fold(0.0_f64, f64::max);
    // The borders that carry the shape of the road's own cross-section, which are the ones the
    // graded ground is measured from. A look border, a footpath or the deck of a bridge carries no
    // height of its own — the ground beside it is the terrain — so a band drawn out from one of
    // them is triangles over a surface the coarse grid draws as well, in a field the size of the
    // reach of the band. Measured from the road, the bands land where the module says: ~1 m next
    // to the asphalt, ~2 m on the slope, ~3 m out to 200 m.
    let carried: Vec<bool> = shapes
        .iter()
        .zip(&real)
        .map(|(shapes, real)| *shapes && *real)
        .collect();
    let graded_flat = config.ground_flat_tolerance_m > 0.0 && ground.is_some();
    let ground: Vec<PlanPoint> = {
        let index = BorderIndex::new(&set.points, &segments, config.ground_clearance * widest);
        let field = BorderDistance::new(bounds, &set.points, &segments, &carried);
        // The corners of the base grid the flatness test reads, so a cell of ground is sampled
        // four times and not once per point that falls in it.
        let mut corners: HashMap<(i64, i64), f64> = HashMap::new();
        let paved = PavedShapes::new(&clipped);
        let mut out: Vec<PlanPoint> = Vec::new();
        for (spacing, from, to) in bands {
            if !(spacing > 0.0) {
                continue;
            }
            let clearance = config.ground_clearance * spacing;
            // Only the graded bands keep off the asphalt: the base grid still fills the paved
            // areas as it always did, where its own clearance leaves room for a point.
            let graded_band = spacing < config.ground_spacing_m;
            let cell = |v: f64| (v / spacing).floor() as i64;
            for gx in cell(x0) + 1..=cell(x1) {
                for gz in cell(z0) + 1..=cell(z1) {
                    let g = [gx as f64 * spacing, gz as f64 * spacing];
                    if g[0] - x0 < clearance
                        || x1 - g[0] < clearance
                        || g[1] - z0 < clearance
                        || z1 - g[1] < clearance
                    {
                        continue;
                    }
                    // The coarse distance only picks the band; whether the point really clears
                    // every border is measured exactly, or a whole cell of ground next to one
                    // would be lost.
                    let distance = field.at(g);
                    if distance < from || distance >= to {
                        continue;
                    }
                    // The asphalt, its shoulder and the pavement are already meshed along their
                    // own borders and centrelines: a graded grid over them would multiply the
                    // triangles of a surface that is not the terrain.
                    if graded_band && paved.covers(g) {
                        continue;
                    }
                    if index.closer_than(g, clearance) {
                        continue;
                    }
                    // A graded point is worth a vertex only where the ground is not already drawn:
                    // beside a road, where the cross-section gives the ground the ditch, the level
                    // verge and the face of a fill, and out on ground that bends. On a flat field
                    // the coarse grid holds the same surface, and a metre of step there is
                    // triangles nobody sees.
                    if let (true, Some(terrain)) = (graded_band && graded_flat, ground) {
                        let road = distance <= config.ground_shape_reach_m;
                        let flat = !road
                            && the_ground_lies_flat(
                                terrain,
                                g,
                                config.ground_spacing_m,
                                config.ground_flat_tolerance_m,
                                &mut corners,
                            );
                        if flat {
                            // What draws the ground there instead is the cell of the base grid the
                            // point was measured against: the frame of the coarse step, and no
                            // triangle of the ground is left wider than that.
                            for corner in base_cell_corners(g, config.ground_spacing_m) {
                                if corner[0] > x0 && corner[0] < x1 && corner[1] > z0 && corner[1] < z1
                                {
                                    out.push(corner);
                                }
                            }
                            continue;
                        }
                    }
                    out.push(g);
                }
            }
        }
        out
    };
    for g in ground {
        set.point(g);
    }
    debug_assert!(set.points.len() >= border_points);

    // The borders made into a set the triangulation library can take, and then the triangulation
    // itself. The library panics on borders that overlap instead of crossing at a shared vertex
    // (see `mesh_guard`), which used to take the whole build down with it.
    let mut report = MeshReport::default();
    let (borders, fixes) = reconcile_borders(&set.points, &segments, config);
    report.split_borders = fixes.split;
    report.merged_borders = fixes.merged;
    report.dropped_borders = fixes.dropped;
    if !report.is_clean() {
        dump_tile(&set.points, &segments, bounds, config, "fixed");
    }
    let mesh = retry_ladder(&set.points, &borders, &segments, bounds, &clipped, config, &mut report);
    (mesh, report)
}

/// Triangulates a bare set of points and borders — what the dump of a tile records — with the
/// same guard rails a real tile goes through, and the classes all open ground. A test replays a
/// tile that broke the triangulation with it.
pub fn triangulate_borders(
    points: &[PlanPoint],
    borders: &[[usize; 2]],
    bounds: [f64; 4],
    config: &MeshConfig,
) -> (PlanMesh, MeshReport) {
    let mut report = MeshReport::default();
    let (fixed, fixes) = reconcile_borders(points, borders, config);
    report.split_borders = fixes.split;
    report.merged_borders = fixes.merged;
    report.dropped_borders = fixes.dropped;
    let mesh = retry_ladder(
        points,
        &fixed,
        borders,
        bounds,
        &SurfacePlan::default(),
        config,
        &mut report,
    );
    (mesh, report)
}

/// Tries the whole border set first, then the safer paths, and finally the tile's own rectangle:
/// whatever the library makes of the input, a mesh comes back and nothing panics.
///
/// `borders` is the set the reconciliation produced; `raw` is the one the tile came with, which
/// is the one worth dumping when the library still fails.
fn retry_ladder(
    points: &[PlanPoint],
    borders: &[[usize; 2]],
    raw: &[[usize; 2]],
    bounds: [f64; 4],
    clipped: &SurfacePlan,
    config: &MeshConfig,
    report: &mut MeshReport,
) -> PlanMesh {
    for (constraints, clean_up, fallback) in [
        (Constraints::All, true, None),
        (Constraints::All, false, Some(Fallback::NoCleanUp)),
        (Constraints::Accepted, false, Some(Fallback::AcceptedBorders)),
    ] {
        let attempt = guarded(|| build_mesh(points, borders, clipped, config, constraints, clean_up));
        match attempt {
            Ok(mesh) => {
                report.fallback = fallback;
                return mesh;
            }
            Err(message) => {
                if report.panic.is_none() {
                    // The input as it came, borders and all: the one to replay as a test.
                    dump_tile(points, raw, bounds, config, "panic");
                    report.panic = Some(message);
                }
            }
        }
    }
    report.fallback = Some(Fallback::Rectangle);
    rectangle_mesh(bounds, config.snap_m)
}

/// The triangulation itself: every point in, the borders as constraints, the clean-up, and the
/// surface class of every triangle from the regions the borders cut the tile into.
fn build_mesh(
    points: &[PlanPoint],
    borders: &[[usize; 2]],
    clipped: &SurfacePlan,
    config: &MeshConfig,
    constraints: Constraints,
    clean_up: bool,
) -> PlanMesh {
    let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> =
        ConstrainedDelaunayTriangulation::new();
    let mut handles = Vec::with_capacity(points.len());
    for p in points {
        match cdt.insert(Point2::new(p[0], p[1])) {
            Ok(h) => handles.push(Some(h)),
            Err(_) => handles.push(None),
        }
    }
    for [a, b] in borders {
        if let (Some(ha), Some(hb)) = (handles[*a], handles[*b]) {
            if ha != hb {
                match constraints {
                    // Splits any constraint it crosses instead of failing: after snapping, two
                    // borders may touch where the overlay left them a hair apart.
                    Constraints::All => {
                        cdt.add_constraint_and_split(ha, hb, |p| p);
                    }
                    // Safer path: a border that crosses another one is dropped rather than
                    // splitting it.
                    Constraints::Accepted => {
                        if cdt.can_add_constraint(ha, hb) {
                            cdt.add_constraint(ha, hb);
                        }
                    }
                }
            }
        }
    }
    // A light clean-up of the needles left where dense arcs face the sparse grid. With the
    // grid already in place it has little to do; the cap keeps its cost bounded whatever the
    // input, and small triangles are left alone so grazing input angles cannot set it off.
    if clean_up && config.clean_up_angle_deg > 0.0 {
        let cap = (cdt.num_vertices() as f64 * config.clean_up_budget) as usize;
        cdt.refine(
            spade::RefinementParameters::<f64>::new()
                .with_angle_limit(spade::AngleLimit::from_deg(config.clean_up_angle_deg))
                .with_min_required_area(config.clean_up_min_area_m2)
                .with_max_additional_vertices(cap)
                // Constraint edges are already split evenly. Letting refinement split them
                // again would put points on a tile's side that its neighbour does not have.
                .keep_constraint_edges()
                .exclude_outer_faces(false),
        );
    }

    // Vertices and triangles, in spade's order (deterministic for the same input).
    let vertices: Vec<PlanPoint> = cdt
        .vertices()
        .map(|v| {
            let p = v.position();
            [p.x, p.y]
        })
        .collect();
    let faces: Vec<_> = cdt.inner_faces().collect();
    // The slot of each face of the library in `faces`, indexed by the library's own face index:
    // every triangle of the tile reads it three times, and a hash for each of them was one of the
    // costs of closing a tile. The outer face is not in `faces` and keeps the sentinel.
    let mut face_slot: Vec<u32> = vec![NOT_A_FACE; cdt.num_all_faces()];
    for (i, f) in faces.iter().enumerate() {
        face_slot[f.fix().index()] = i as u32;
    }
    let triangles: Vec<[u32; 3]> = faces
        .iter()
        .map(|f| f.vertices().map(|v| v.fix().index() as u32))
        .collect();

    // Regions: faces joined across edges that are not constraints. Each region lies inside one
    // surface, so one probe decides the class of all its triangles.
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (i, face) in faces.iter().enumerate() {
        for edge in face.adjacent_edges() {
            if edge.is_constraint_edge() {
                continue;
            }
            let Some(other) = edge.rev().face().as_inner() else {
                continue;
            };
            let j = face_slot[other.fix().index()];
            if j == NOT_A_FACE {
                continue;
            }
            let (ri, rj) = (find(&mut parent, i), find(&mut parent, j as usize));
            if ri != rj {
                parent[ri.max(rj)] = ri.min(rj);
            }
        }
    }
    let area = |t: usize| -> f64 {
        let [a, b, c] = triangles[t].map(|i| vertices[i as usize]);
        ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs() * 0.5
    };
    // A region is one root of the union, so its tables are as long as the face list and indexed
    // by a face: the map a region used to be looked up in cost a hash per triangle of the tile.
    let face_area: Vec<f64> = (0..faces.len()).map(area).collect();
    // The largest triangle of each region is the probe: its centroid is far from the borders.
    let mut probe: Vec<usize> = vec![NOT_A_FACE as usize; faces.len()];
    let mut probe_area: Vec<f64> = vec![0.0; faces.len()];
    let mut region_area: Vec<f64> = vec![0.0; faces.len()];
    for (t, &a) in face_area.iter().enumerate() {
        let r = find(&mut parent, t);
        region_area[r] += a;
        if probe[r] == NOT_A_FACE as usize || a > probe_area[r] {
            probe[r] = t;
            probe_area[r] = a;
        }
    }
    let mut region_class: Vec<Option<SurfaceClass>> = vec![None; faces.len()];
    for (r, &t) in probe.iter().enumerate() {
        if t == NOT_A_FACE as usize {
            continue;
        }
        let [a, b, c] = triangles[t].map(|i| vertices[i as usize]);
        let centroid = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0];
        region_class[r] = clipped.class_at(centroid);
    }

    // Regions too small to be real: the plan drops every shape under `min_area_m2`, so a region
    // this small is a sliver the snapping or a crossing centreline cut off, and its probe may
    // land on the wrong side of a border it straddles. It takes the class of the neighbour it
    // shares most border with.
    let mut tiny: Vec<usize> = (0..faces.len())
        .filter(|&r| probe[r] != NOT_A_FACE as usize && region_area[r] < SLIVER_REGION_M2)
        .collect();
    tiny.sort_unstable();
    if !tiny.is_empty() {
        let mut shared: HashMap<(usize, usize), f64> = HashMap::new();
        for (i, face) in faces.iter().enumerate() {
            for edge in face.adjacent_edges() {
                if !edge.is_constraint_edge() {
                    continue;
                }
                let Some(other) = edge.rev().face().as_inner() else {
                    continue;
                };
                let j = face_slot[other.fix().index()];
                if j == NOT_A_FACE {
                    continue;
                }
                let (ri, rj) = (find(&mut parent, i), find(&mut parent, j as usize));
                if ri != rj {
                    let [p, q] = edge.positions();
                    *shared.entry((ri, rj)).or_default() +=
                        ((p.x - q.x).squared() + (p.y - q.y).squared()).sqrt();
                }
            }
        }
        for r in tiny {
            let best = shared
                .iter()
                .filter(|((a, b), _)| *a == r && region_area[*b] >= SLIVER_REGION_M2)
                .map(|((_, b), len)| (*len, *b))
                .max_by(|x, y| x.0.total_cmp(&y.0).then(y.1.cmp(&x.1)));
            if let Some((_, neighbour)) = best {
                region_class[r] = region_class[neighbour];
            }
        }
    }
    let classes = (0..faces.len())
        .map(|t| region_class[find(&mut parent, t)])
        .collect();

    PlanMesh {
        vertices,
        triangles,
        classes,
    }
}

/// The part of the segment `p`–`q` inside `bounds` (Liang–Barsky). A point where it leaves the
/// tile is computed from the segment and the side alone, so the neighbouring tile computes the
/// same point.
fn clip_segment(p: PlanPoint, q: PlanPoint, bounds: [f64; 4]) -> Option<(PlanPoint, PlanPoint)> {
    let [x0, z0, x1, z1] = bounds;
    let (dx, dz) = (q[0] - p[0], q[1] - p[1]);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (den, num) in [(-dx, p[0] - x0), (dx, x1 - p[0]), (-dz, p[1] - z0), (dz, z1 - p[1])] {
        if den == 0.0 {
            if num < 0.0 {
                return None;
            }
            continue;
        }
        let t = num / den;
        if den < 0.0 {
            t0 = t0.max(t);
        } else {
            t1 = t1.min(t);
        }
        if t0 > t1 {
            return None;
        }
    }
    let at = |t: f64| [p[0] + dx * t, p[1] + dz * t];
    // Snap the ends that land on a side exactly onto it.
    let fix = |mut v: PlanPoint, t: f64| {
        if t > 0.0 && t < 1.0 {
            for (axis, side) in [(0, x0), (0, x1), (1, z0), (1, z1)] {
                if (v[axis] - side).abs() < 1e-9 {
                    v[axis] = side;
                }
            }
        }
        v
    };
    Some((fix(at(t0), t0), fix(at(t1), t1)))
}

/// Side of the cells the distance to the nearest border is resolved on, to grade the ground.
const DISTANCE_CELL_M: f64 = 2.0;

/// Distance from every cell of a tile to the nearest border, in metres.
///
/// The graded ground asks this for tens of thousands of grid points per tile, so it is resolved
/// once on a coarse grid with a two-pass chamfer transform instead of being measured against every
/// border. The error is a couple of metres, and it only moves the line between two grid steps.
struct BorderDistance {
    cell: f64,
    origin: [f64; 2],
    size: [usize; 2],
    distance: Vec<f64>,
}

impl BorderDistance {
    fn new(bounds: [f64; 4], points: &[PlanPoint], segments: &[[usize; 2]], real: &[bool]) -> Self {
        let cell = DISTANCE_CELL_M;
        let [x0, z0, x1, z1] = bounds;
        let size = [
            ((x1 - x0) / cell).ceil() as usize + 1,
            ((z1 - z0) / cell).ceil() as usize + 1,
        ];
        let index = |ix: usize, iz: usize| iz * size[0] + ix;
        // A cell a border runs through starts at the exact distance of its centre to that border.
        let mut distance = vec![f64::INFINITY; size[0] * size[1]];
        // The cells are counted from the corner of the tile, so a border is bucketed by its
        // distance to that corner and not by its plan coordinate.
        let along = |v: f64, axis: usize| {
            (((v - [x0, z0][axis]) / cell).floor() as isize).clamp(0, size[axis] as isize - 1)
                as usize
        };
        for (i, [a, b]) in segments.iter().enumerate() {
            if !real[i] {
                continue;
            }
            let (p, q) = (points[*a], points[*b]);
            for iz in along(p[1].min(q[1]) - cell, 1)..=along(p[1].max(q[1]) + cell, 1) {
                for ix in along(p[0].min(q[0]) - cell, 0)..=along(p[0].max(q[0]) + cell, 0) {
                    let centre = [x0 + (ix as f64 + 0.5) * cell, z0 + (iz as f64 + 0.5) * cell];
                    let d = segment_distance(centre, p, q);
                    let slot = &mut distance[index(ix, iz)];
                    if d < *slot {
                        *slot = d;
                    }
                }
            }
        }
        // Chamfer transform: two sweeps spread the seeds over the whole grid.
        let (straight, diagonal) = (cell, cell * std::f64::consts::SQRT_2);
        for iz in 0..size[1] {
            for ix in 0..size[0] {
                let mut v = distance[index(ix, iz)];
                if ix > 0 {
                    v = v.min(distance[index(ix - 1, iz)] + straight);
                }
                if iz > 0 {
                    v = v.min(distance[index(ix, iz - 1)] + straight);
                    if ix > 0 {
                        v = v.min(distance[index(ix - 1, iz - 1)] + diagonal);
                    }
                    if ix + 1 < size[0] {
                        v = v.min(distance[index(ix + 1, iz - 1)] + diagonal);
                    }
                }
                distance[index(ix, iz)] = v;
            }
        }
        for iz in (0..size[1]).rev() {
            for ix in (0..size[0]).rev() {
                let mut v = distance[index(ix, iz)];
                if ix + 1 < size[0] {
                    v = v.min(distance[index(ix + 1, iz)] + straight);
                }
                if iz + 1 < size[1] {
                    v = v.min(distance[index(ix, iz + 1)] + straight);
                    if ix + 1 < size[0] {
                        v = v.min(distance[index(ix + 1, iz + 1)] + diagonal);
                    }
                    if ix > 0 {
                        v = v.min(distance[index(ix - 1, iz + 1)] + diagonal);
                    }
                }
                distance[index(ix, iz)] = v;
            }
        }
        Self {
            cell,
            origin: [x0, z0],
            size,
            distance,
        }
    }

    /// Distance from `p` to the nearest border, in metres.
    fn at(&self, p: PlanPoint) -> f64 {
        let along = |v: f64, axis: usize| {
            (((v - self.origin[axis]) / self.cell).floor() as isize)
                .clamp(0, self.size[axis] as isize - 1) as usize
        };
        self.distance[along(p[1], 1) * self.size[0] + along(p[0], 0)]
    }
}

/// Side of the cells the borders are bucketed in, to answer "is a border closer than this".
const BORDER_CELL_M: f64 = 4.0;

/// The border segments bucketed in plan.
struct BorderIndex<'a> {
    points: &'a [PlanPoint],
    segments: &'a [[usize; 2]],
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<usize>>,
}

impl<'a> BorderIndex<'a> {
    fn new(points: &'a [PlanPoint], segments: &'a [[usize; 2]], reach: f64) -> Self {
        let cell = BORDER_CELL_M;
        let key = |v: f64| (v / cell).floor() as i64;
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, [a, b]) in segments.iter().enumerate() {
            let (p, q) = (points[*a], points[*b]);
            for cx in key(p[0].min(q[0]) - reach)..=key(p[0].max(q[0]) + reach) {
                for cz in key(p[1].min(q[1]) - reach)..=key(p[1].max(q[1]) + reach) {
                    buckets.entry((cx, cz)).or_default().push(i);
                }
            }
        }
        Self {
            points,
            segments,
            cell,
            buckets,
        }
    }

    /// Whether any border runs closer than `reach` to `p`.
    fn closer_than(&self, p: PlanPoint, reach: f64) -> bool {
        let key = |v: f64| (v / self.cell).floor() as i64;
        let (kx, kz) = (key(p[0]), key(p[1]));
        let rings = (reach / self.cell).ceil() as i64 + 1;
        for dx in -rings..=rings {
            for dz in -rings..=rings {
                let Some(near) = self.buckets.get(&(kx + dx, kz + dz)) else {
                    continue;
                };
                for &i in near {
                    let [a, b] = self.segments[i];
                    if segment_distance(p, self.points[a], self.points[b]) < reach {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// The paved surfaces of the plan, with their boxes, to keep the ground grid off the asphalt.
struct PavedShapes<'a> {
    shapes: Vec<(&'a Shape, [f64; 4])>,
    /// Its own shapes and boxes, bucketed in plan: the graded ground asks whether a grid point
    /// is on the asphalt once per point of every band, tens of thousands of times per tile, and
    /// reading every shape each time is what the tile loop spent most of its time on.
    index: ShapeIndex,
}

impl<'a> PavedShapes<'a> {
    fn new(plan: &'a SurfacePlan) -> Self {
        let mut shapes = Vec::new();
        for class in [
            SurfaceClass::Carriageway,
            SurfaceClass::Shoulder,
            SurfaceClass::Sidewalk,
        ] {
            for shape in plan.shapes(class) {
                shapes.push((shape, shape_box(shape)));
            }
        }
        let index = ShapeIndex::from_boxes(shapes.iter().map(|(_, b)| *b).collect());
        Self { shapes, index }
    }

    fn covers(&self, p: PlanPoint) -> bool {
        self.index.candidates(p).iter().any(|&i| {
            let (shape, b) = &self.shapes[i as usize];
            p[0] >= b[0]
                && p[0] <= b[2]
                && p[1] >= b[1]
                && p[1] <= b[3]
                && shape_contains(shape, p)
        })
    }
}

/// The four corners of the cell of `cell` metres that holds `p`.
fn base_cell_corners(p: PlanPoint, cell: f64) -> [PlanPoint; 4] {
    let (x0, z0) = ((p[0] / cell).floor() * cell, (p[1] / cell).floor() * cell);
    let (x1, z1) = (x0 + cell, z0 + cell);
    [[x0, z0], [x1, z0], [x1, z1], [x0, z1]]
}

/// Whether the coarse grid of `cell` metres already draws the ground at `p`.
///
/// The graded bands put a vertex every metre or two out to 200 m of any border. On ground that is
/// flat or runs straight, the base grid of the tile draws the same surface through the four
/// corners of its cell, and the fine point only splits triangles that lie in a plane anyway. The
/// test is the distance between the terrain at `p` and the plane of every triangle those corners
/// could make: the triangulation picks one of the two diagonals of the cell, so all four are
/// measured, and `tolerance` is the largest difference that may be left unseen.
fn the_ground_lies_flat(
    ground: &dyn TerrainSampler,
    p: PlanPoint,
    cell: f64,
    tolerance: f64,
    corners: &mut HashMap<(i64, i64), f64>,
) -> bool {
    let (ix, iz) = ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64);
    let (x0, z0) = (ix as f64 * cell, iz as f64 * cell);
    let corner = |ix: i64, iz: i64, corners: &mut HashMap<(i64, i64), f64>| -> f64 {
        *corners
            .entry((ix, iz))
            .or_insert_with(|| ground.sample_height(ix as f64 * cell, iz as f64 * cell))
    };
    let h00 = corner(ix, iz, corners);
    let h10 = corner(ix + 1, iz, corners);
    let h01 = corner(ix, iz + 1, corners);
    let h11 = corner(ix + 1, iz + 1, corners);
    let u = (p[0] - x0) / cell;
    let v = (p[1] - z0) / cell;
    let planes = [
        h00 + (h10 - h00) * u + (h11 - h10) * v,
        h00 + (h01 - h00) * v + (h11 - h01) * u,
        h00 + (h10 - h00) * u + (h01 - h00) * v,
        (h10 + h01 - h11) + (h11 - h01) * u + (h11 - h10) * v,
    ];
    let at = ground.sample_height(p[0], p[1]);
    planes
        .iter()
        .all(|&plane| (at - plane).abs() <= tolerance)
}

/// Distance from `p` to the segment `a`–`b`.
fn segment_distance(p: PlanPoint, a: PlanPoint, b: PlanPoint) -> f64 {
    let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dz * dz;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (cx, cz) = (a[0] + dx * t, a[1] + dz * t);
    ((p[0] - cx).squared() + (p[1] - cz).squared()).sqrt()
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, shapes_area, PlanConfig, PlanWay};
    use super::*;

    fn way(points: &[PlanPoint], carriageway: f64, shoulder: f64, verge: f64) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: Vec::new(),
            footpath: false,
            kind: crate::types::HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: carriageway,
            shoulder_m: shoulder,
            verge_m: verge,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    fn t_junction() -> SurfacePlan {
        build_plan(
            &[
                way(&[[-100.0, 0.0], [100.0, 0.0]], 7.0, 1.0, 4.0),
                way(&[[0.0, 0.0], [0.0, 80.0]], 5.0, 0.5, 3.0),
            ],
            &PlanConfig::default(),
        )
    }

    /// The triangles tile the rectangle exactly, and each class covers the area the plan gave it.
    #[test]
    fn the_mesh_covers_the_tile_and_keeps_every_band() {
        let plan = t_junction();
        let bounds = [-60.0, -50.0, 60.0, 50.0];
        let mesh = triangulate(&plan, bounds, &MeshConfig::default());
        let total: f64 = (0..mesh.triangles.len()).map(|t| mesh.triangle_area(t)).sum();
        assert!((total - 120.0 * 100.0).abs() < 1e-6, "tile area {total}");
        let clipped = clip_plan(&plan, bounds);
        for class in [SurfaceClass::Carriageway, SurfaceClass::Shoulder, SurfaceClass::Verge] {
            let want = shapes_area(clipped.shapes(class));
            let got = mesh.class_area(Some(class));
            assert!(
                (got - want).abs() / want < 1e-3,
                "{class:?}: mesh {got:.2} m2 vs plan {want:.2} m2"
            );
        }
    }

    /// Every triangle lies inside the region it is labelled with: its centroid agrees.
    #[test]
    fn every_triangle_is_labelled_with_the_band_it_lies_in() {
        let plan = t_junction();
        let bounds = [-60.0, -50.0, 60.0, 50.0];
        let mesh = triangulate(&plan, bounds, &MeshConfig::default());
        let clipped = clip_plan(&plan, bounds);
        for (t, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = tri.map(|i| mesh.vertices[i as usize]);
            let centroid = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0];
            assert_eq!(mesh.classes[t], clipped.class_at(centroid), "triangle {t} at {centroid:?}");
        }
    }

    /// No triangle is larger than the limit, and none is a needle.
    #[test]
    fn the_triangles_respect_size_and_shape() {
        let config = MeshConfig::default();
        let mesh = triangulate(&t_junction(), [-60.0, -50.0, 60.0, 50.0], &config);
        let mut thin = 0;
        for (t, tri) in mesh.triangles.iter().enumerate() {
            let s = config.ground_spacing_m;
            assert!(mesh.triangle_area(t) <= 2.0 * s * s, "triangle {t}: {} m2", mesh.triangle_area(t));
            let [a, b, c] = tri.map(|i| mesh.vertices[i as usize]);
            let len = |p: PlanPoint, q: PlanPoint| ((p[0] - q[0]).squared() + (p[1] - q[1]).squared()).sqrt();
            let longest = len(a, b).max(len(b, c)).max(len(c, a));
            // Height over the longest side: a needle has almost none.
            let height = 2.0 * mesh.triangle_area(t) / longest;
            if height < 0.05 * longest {
                thin += 1;
            }
        }
        assert!(thin * 100 <= mesh.triangles.len(), "{thin} thin of {}", mesh.triangles.len());
    }

    /// The bands of a junction meet without grazing angles: no border is a few centimetres long
    /// (the sign of a rounded carriageway poking through a sharp shoulder corner), and the mesh
    /// stays small.
    #[test]
    fn junction_bands_meet_without_grazing_angles() {
        let plan = t_junction();
        let bounds = [-60.0, -50.0, 60.0, 50.0];
        let clipped = clip_plan(&plan, bounds);
        let mut set = EdgeSet::new(1.0 / 128.0);
        for class in [SurfaceClass::Carriageway, SurfaceClass::Shoulder, SurfaceClass::Verge] {
            for shape in clipped.shapes(class) {
                for ring in shape {
                    set.ring(ring, carries_ground_shape(class));
                }
            }
        }
        let shortest = set
            .edges
            .iter()
            .map(|[a, b]| {
                let (p, q) = (set.points[*a], set.points[*b]);
                ((p[0] - q[0]).squared() + (p[1] - q[1]).squared()).sqrt()
            })
            .fold(f64::MAX, f64::min);
        assert!(shortest > 0.2, "shortest border {shortest} m");
        let mesh = triangulate(&plan, bounds, &MeshConfig::default());
        // The tile is 120 × 100 m and its finest ground step is 1 m, so a mesh that refines
        // without a limit cannot hide under this bound: the graded band beside the borders is
        // there (it was not, before the distance field was read from the tile's own corner) and
        // the hillside keeps the coarse step.
        assert!(mesh.vertices.len() < 6000, "{} vertices", mesh.vertices.len());
    }

    /// The distance field of a tile is read from the tile's own corner: a border 3 m away is 3 m
    /// away whatever the tile it lies in, not only in the one whose corner is the world origin.
    #[test]
    fn the_distance_to_a_border_is_measured_from_the_corner_of_its_tile() {
        // A tile 200 m across, a few kilometres east and south of the origin.
        let bounds = [6080.0, -4020.0, 6280.0, -3820.0];
        // One border of the tile, straight along Z at 100 m from its west side.
        let points = [[6180.0, -4020.0], [6180.0, -3820.0]];
        let segments = [[0usize, 1usize]];
        let field = BorderDistance::new(bounds, &points, &segments, &[true]);
        for off in [1.0, 3.0, 5.0, 7.0, 20.0] {
            let east = field.at([6180.0 + off, -3920.0]);
            let west = field.at([6180.0 - off, -3920.0]);
            for (got, side) in [(east, "east"), (west, "west")] {
                assert!(
                    (got - off).abs() <= DISTANCE_CELL_M,
                    "{off} m {side} of the border: {got} m"
                );
            }
        }
    }

    /// The ground next to a border is graded in every tile: the same plan, meshed in a tile whose
    /// corner is the origin of the world and in one a few kilometres away, comes out as the same
    /// mesh moved with it. Only the tile at the origin was graded, so a stage was finely meshed
    /// beside its roads nowhere else.
    #[test]
    fn a_tile_away_from_the_origin_is_graded_like_the_one_at_the_origin() {
        let bounds = [0.0, 0.0, 120.0, 100.0];
        let plan_at = |d: [f64; 2]| {
            build_plan(
                &[
                    way(&[[-40.0 + d[0], 50.0 + d[1]], [160.0 + d[0], 50.0 + d[1]]], 7.0, 1.0, 4.0),
                    way(&[[60.0 + d[0], 50.0 + d[1]], [60.0 + d[0], 130.0 + d[1]]], 5.0, 0.5, 3.0),
                ],
                &PlanConfig::default(),
            )
        };
        // A whole number of cells of every spacing of the ground grid, so the two tiles line up.
        let shift = [2400.0, -2400.0];
        let [dx, dz] = shift;
        let here = triangulate(&plan_at([0.0, 0.0]), bounds, &MeshConfig::default());
        let there = triangulate(
            &plan_at(shift),
            [
                bounds[0] + dx,
                bounds[1] + dz,
                bounds[2] + dx,
                bounds[3] + dz,
            ],
            &MeshConfig::default(),
        );
        // The points on the grid of the snapping step, which every vertex lies on.
        let key = |p: PlanPoint| ((p[0] * 128.0).round() as i64, (p[1] * 128.0).round() as i64);
        let mut want: Vec<(i64, i64)> = here
            .vertices
            .iter()
            .map(|p| key([p[0] + dx, p[1] + dz]))
            .collect();
        let mut got: Vec<(i64, i64)> = there.vertices.iter().map(|&p| key(p)).collect();
        assert_eq!(
            got.len(),
            want.len(),
            "{} vertices against {}",
            got.len(),
            want.len()
        );
        want.sort_unstable();
        got.sort_unstable();
        assert_eq!(
            want, got,
            "a tile away from the origin is not graded like the one at it"
        );
    }

    /// Same input, same mesh: the profiles must give identical output.
    #[test]
    fn the_mesh_is_deterministic() {
        let plan = t_junction();
        let bounds = [-60.0, -50.0, 60.0, 50.0];
        let a = triangulate(&plan, bounds, &MeshConfig::default());
        let b = triangulate(&plan, bounds, &MeshConfig::default());
        assert_eq!(a, b);
    }

    /// A graded point that only refines ground the coarse grid already draws is left out, and one
    /// that refines the ground beside a road, or ground that bends, is kept.
    ///
    /// The road crosses a tile 200 m square, so most of the tile lies past the reach of its own
    /// cross-section: that open field is what the graded bands covered for nothing. On a field the
    /// 8 m grid already holds, the field keeps the coarse step alone; on a hill the very same
    /// points come back, because the coarse grid would cut the corners off it; and beside the road
    /// neither changes, because the ditch, the level verge and the face of a fill live there.
    #[test]
    fn a_flat_field_keeps_the_coarse_step_and_a_hill_keeps_its_bands() {
        let plan = build_plan(
            &[way(&[[-150.0, 0.0], [150.0, 0.0]], 7.0, 1.0, 3.0)],
            &PlanConfig::default(),
        );
        let bounds = [-100.0, -100.0, 100.0, 100.0];
        // Without the clean-up, which adds its own points wherever a triangle is thin: what this
        // test reads is the band grid alone.
        let config = MeshConfig {
            clean_up_angle_deg: 0.0,
            ..MeshConfig::default()
        };
        let build = |ground: Option<&dyn TerrainSampler>| {
            triangulate_with_lines_report(&plan, &[], bounds, &config, ground).0
        };
        let flat = |_: f64, _: f64| 0.0;
        // A dome 4 m over 30 m of run: a cell of the coarse grid chords it by about a decimetre,
        // which is more than the mesh may leave unseen.
        let dome = |x: f64, z: f64| 30.0 - 0.004 * (x * x + z * z);
        let every = build(None);
        let on_a_field = build(Some(&flat));
        let on_a_hill = build(Some(&dome));

        // The base grid of the tile, which every fine point is measured against.
        let on_base_grid = |p: PlanPoint| {
            let m = |v: f64| (v / config.ground_spacing_m).round() * config.ground_spacing_m;
            (p[0] - m(p[0])).abs() < 1e-6 && (p[1] - m(p[1])).abs() < 1e-6
        };
        // The open field: past the reach of the road's cross-section and off the sides of the
        // tile, where nothing but the terrain gives the ground its height.
        let open = |mesh: &PlanMesh| -> Vec<PlanPoint> {
            mesh.vertices
                .iter()
                .copied()
                .filter(|p| p[1].abs() > 45.0 && p[1].abs() < 95.0 && p[0].abs() < 95.0)
                .collect()
        };
        let open_fine = |mesh: &PlanMesh| open(mesh).iter().filter(|p| !on_base_grid(**p)).count();
        assert!(open_fine(&every) > 200, "{} fine points in the field", open_fine(&every));
        assert_eq!(
            open_fine(&on_a_field),
            0,
            "{} fine points left on a flat field",
            open_fine(&on_a_field)
        );
        // The corners of the coarse cell are what the test leaves the ground to, so on a flat
        // field the open one is the base grid and nothing else.
        let open_base = |mesh: &PlanMesh| open(mesh).iter().filter(|p| on_base_grid(**p)).count();
        assert!(
            open_base(&on_a_field) >= open_base(&every),
            "the field was left without the corners of its cell: {} against {}",
            open_base(&on_a_field),
            open_base(&every)
        );
        assert!(
            on_a_field.vertices.len() < every.vertices.len() * 9 / 10,
            "{} vertices on a flat field against {}",
            on_a_field.vertices.len(),
            every.vertices.len()
        );

        // Beside the road, every point of every band is still there, hill or not.
        let beside = |mesh: &PlanMesh| mesh.vertices.iter().filter(|p| p[1].abs() <= 12.0).count();
        assert_eq!(beside(&on_a_field), beside(&every), "the band beside the road moved");
        assert_eq!(beside(&on_a_hill), beside(&every), "the band beside the road moved");

        // A hill keeps its bands: the points it loses are the ones sitting on a corner of the
        // coarse grid, where the test measures no difference because the corner is the grid's own
        // vertex, and there the coarse grid has a point anyway.
        let on_a_dome = open_fine(&on_a_hill);
        let all = open_fine(&every);
        assert!(
            on_a_dome * 20 >= all * 19,
            "the hill lost its bands: {on_a_dome} of {all} points left"
        );
    }
}
