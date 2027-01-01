// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Fits urban street carriageway and sidewalk widths between surrounding building façades.
//!
//! Residential and old-town streets often carry a 5.5–7.0 m default width (plus sidewalks)
//! while the real distance between opposing façades is 3.5–5.0 m. For each urban stretch, this
//! module measures perpendicular clearance to OSM and Catastro buildings on both sides, narrows
//! sidewalks first (down to 0 m, or 0.8 m when OSM explicitly tags a sidewalk) and then the
//! carriageway (down to 3.0 m), smooths widths along connected stretches of the same street, and
//! clips any building that still intrudes more than 0.3 m into a minimum-width carriageway.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use i_overlay::mesh::float::stroke::offset::StrokeOffset;
use i_overlay::mesh::float::style::{LineCap, LineJoin, StrokeStyle};

use crate::graph::{RoadEdge, RoadGraph};
use crate::mesh_gen::{point_is_urban, sidewalk_sides, sidewalk_width_for};
use crate::types::{BuildingInput, HighwayKind, Point2, StreetAnnotations};

/// Minimum carriageway width allowed when narrowing an urban street between façades (m).
pub const MIN_URBAN_CARRIAGEWAY_M: f64 = 3.0;

/// Minimum sidewalk width kept when OSM explicitly declares a sidewalk on that side (m).
pub const MIN_OSM_SIDEWALK_M: f64 = 0.8;

/// Narrower automatic sidewalks than this are dropped rather than emitting sliver kerbs (m).
const MIN_AUTO_SIDEWALK_M: f64 = 0.4;

/// Maximum perpendicular search distance from the street centerline to a building façade (m).
const MAX_FACADE_SEARCH_M: f64 = 15.0;

/// Longitudinal spacing between perpendicular clearance samples along a stretch (m).
const SAMPLE_STEP_M: f64 = 2.0;

/// Margin skipped next to a `>= 3`-way junction on stretches longer than 8 m (m).
const JUNCTION_END_MARGIN_M: f64 = 2.0;

/// Maximum width change allowed between two consecutive stretches of the same street (m).
const MAX_WIDTH_STEP_M: f64 = 0.45;

/// Maximum sidewalk width change allowed between two consecutive stretches of the same street (m).
const MAX_SIDEWALK_STEP_M: f64 = 0.50;

/// Building encroachment past the edge of a minimum-width carriageway tolerated without clipping (m).
pub const MAX_BUILDING_INTRUSION_M: f64 = 0.30;

/// Clipped buildings left smaller than this fraction of their original area are removed.
const MIN_SURVIVING_SHARE: f64 = 0.50;

/// The same out of town, where a building that would lose more is left alone.
const MIN_TRIMMED_SHARE: f64 = 0.80;

/// Clipped buildings left smaller than this area are removed as slivers (m²).
const MIN_SURVIVING_AREA_M2: f64 = 4.0;

const GRID_CELL_M: f64 = 32.0;

/// Summary counts produced by [`fit_urban_streets_to_facades`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreetFitStats {
    /// Number of urban streets (distinct OSM ways or isolated edges) narrowed to their façades.
    pub narrowed_streets: usize,
    /// Number of buildings clipped against a minimum-width carriageway.
    pub clipped_buildings: usize,
    /// Number of buildings completely removed because less than half survived clipping.
    pub removed_buildings: usize,
}

impl StreetFitStats {
    /// Total buildings clipped or removed so they no longer block the carriageway.
    pub fn total_trimmed_buildings(self) -> usize {
        self.clipped_buildings + self.removed_buildings
    }
}

struct BuildingBox {
    ring: Vec<[f64; 2]>,
    bounds: [f64; 4],
    centroid: Point2,
}

struct BuildingGrid {
    items: Vec<BuildingBox>,
    cells: HashMap<(i32, i32), Vec<usize>>,
}

impl BuildingGrid {
    fn from_inputs(buildings: &[BuildingInput]) -> Self {
        let mut items = Vec::new();
        let mut cells: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        for b in buildings {
            let mut ring: Vec<[f64; 2]> = b.polygon.iter().map(|p| [p.x, p.z]).collect();
            if ring.len() >= 2
                && (ring[0][0] - ring[ring.len() - 1][0]).hypot(ring[0][1] - ring[ring.len() - 1][1])
                    < 1e-4
            {
                ring.pop();
            }
            if ring.len() < 3 {
                continue;
            }
            if ring_area(&ring) < 0.0 {
                ring.reverse();
            }
            let area = ring_area(&ring).abs();
            if area < 0.5 {
                continue;
            }
            let bounds = ring_bounds(&ring);
            let n = ring.len() as f64;
            let centroid = Point2::new(
                ring.iter().map(|p| p[0]).sum::<f64>() / n,
                ring.iter().map(|p| p[1]).sum::<f64>() / n,
            );
            let idx = items.len();
            items.push(BuildingBox {
                ring,
                bounds,
                centroid,
            });
            insert_bounds(&mut cells, bounds, 0.0, idx);
        }
        Self { items, cells }
    }

    fn candidates_near(&self, p: Point2, pad: f64) -> Vec<usize> {
        let c0x = ((p.x - pad) / GRID_CELL_M).floor() as i32;
        let c1x = ((p.x + pad) / GRID_CELL_M).floor() as i32;
        let c0z = ((p.z - pad) / GRID_CELL_M).floor() as i32;
        let c1z = ((p.z + pad) / GRID_CELL_M).floor() as i32;
        let mut out = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                if let Some(list) = self.cells.get(&(cx, cz)) {
                    for &idx in list {
                        if !out.contains(&idx) {
                            out.push(idx);
                        }
                    }
                }
            }
        }
        out
    }
}

fn insert_bounds(
    cells: &mut HashMap<(i32, i32), Vec<usize>>,
    b: [f64; 4],
    pad: f64,
    idx: usize,
) {
    let c0x = ((b[0] - pad) / GRID_CELL_M).floor() as i32;
    let c1x = ((b[2] + pad) / GRID_CELL_M).floor() as i32;
    let c0z = ((b[1] - pad) / GRID_CELL_M).floor() as i32;
    let c1z = ((b[3] + pad) / GRID_CELL_M).floor() as i32;
    for cx in c0x..=c1x {
        for cz in c0z..=c1z {
            cells.entry((cx, cz)).or_default().push(idx);
        }
    }
}

fn ring_bounds(ring: &[[f64; 2]]) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in ring {
        b[0] = b[0].min(p[0]);
        b[1] = b[1].min(p[1]);
        b[2] = b[2].max(p[0]);
        b[3] = b[3].max(p[1]);
    }
    b
}

fn ring_area(ring: &[[f64; 2]]) -> f64 {
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum * 0.5
}

fn point_in_ring_2d(x: f64, z: f64, ring: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let n = ring.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let a = ring[i];
        let b = ring[j];
        if (a[1] > z) != (b[1] > z) {
            let hit_x = a[0] + (z - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if x < hit_x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn shoulder_m_for_kind(kind: HighwayKind) -> f64 {
    match kind {
        HighwayKind::Motorway | HighwayKind::Primary | HighwayKind::Secondary => 1.0,
        HighwayKind::Tertiary => 0.5,
        _ => 0.0,
    }
}

/// Ray-segment intersection parameter `t >= 0` along `origin + t * dir` (where `dir` is unit).
fn ray_segment_hit(origin: Point2, dir: Point2, a: [f64; 2], b: [f64; 2]) -> Option<f64> {
    let sx = b[0] - a[0];
    let sz = b[1] - a[1];
    let denom = dir.x * sz - dir.z * sx;
    if denom.abs() < 1e-9 {
        return None;
    }
    let dx = a[0] - origin.x;
    let dz = a[1] - origin.z;
    let t = (dx * sz - dz * sx) / denom;
    let u = (dx * dir.z - dz * dir.x) / denom;
    if t >= 0.0 && (-1e-6..=1.0 + 1e-6).contains(&u) {
        Some(t)
    } else {
        None
    }
}

/// Perpendicular samples `(position, forward_unit_tangent)` along an edge.
fn edge_samples(edge: &RoadEdge, trim_start: bool, trim_end: bool) -> Vec<(Point2, Point2)> {
    let len = edge.length_m;
    if edge.points.len() < 2 || len < 1e-3 {
        return Vec::new();
    }
    let margin_s = if trim_start && len > 8.0 {
        JUNCTION_END_MARGIN_M
    } else {
        0.0
    };
    let margin_e = if trim_end && len > 8.0 {
        JUNCTION_END_MARGIN_M
    } else {
        0.0
    };
    let span = (len - margin_s - margin_e).max(0.0);
    let mut stations = Vec::new();
    if span < 0.5 {
        stations.push(0.5 * len);
    } else {
        let steps = (span / SAMPLE_STEP_M).ceil().max(2.0) as usize;
        for k in 0..=steps {
            stations.push(margin_s + span * (k as f64 / steps as f64));
        }
    }

    let mut seg_starts = Vec::with_capacity(edge.points.len());
    let mut acc = 0.0;
    seg_starts.push(0.0);
    for w in edge.points.windows(2) {
        acc += w[0].dist(w[1]);
        seg_starts.push(acc);
    }

    let mut out = Vec::with_capacity(stations.len());
    for s in stations {
        let mut seg_i = seg_starts
            .partition_point(|&d| d <= s)
            .saturating_sub(1)
            .min(edge.points.len() - 2);
        while seg_i + 1 < edge.points.len() - 1 && edge.points[seg_i].dist(edge.points[seg_i + 1]) < 1e-6 {
            seg_i += 1;
        }
        let a = edge.points[seg_i];
        let b = edge.points[seg_i + 1];
        let seg_len = a.dist(b);
        if seg_len < 1e-6 {
            continue;
        }
        let t = ((s - seg_starts[seg_i]) / seg_len).clamp(0.0, 1.0);
        let pos = a.lerp(b, t);
        let tan = Point2::new((b.x - a.x) / seg_len, (b.z - a.z) / seg_len);
        out.push((pos, tan));
    }
    out
}

/// Measures the minimum perpendicular clearance from `edge` to surrounding buildings on the left
/// and right sides (`(min_left, min_right)` within `MAX_FACADE_SEARCH_M`), plus whether both sides
/// had at least two constrained samples (used as a fallback urban check when `urban_areas` is empty).
fn measure_edge_clearances(
    edge: &RoadEdge,
    samples: &[(Point2, Point2)],
    grid: &BuildingGrid,
) -> (Option<f64>, Option<f64>, bool) {
    let mut min_left: Option<f64> = None;
    let mut min_right: Option<f64> = None;
    let mut left_hits = 0usize;
    let mut right_hits = 0usize;

    let update = |slot: &mut Option<f64>, val: f64| {
        *slot = Some(slot.map_or(val, |cur| cur.min(val)));
    };

    for &(pos, tan) in samples {
        let right = tan.perp();
        let left = Point2::new(-right.x, -right.z);
        let mut sample_l: Option<f64> = None;
        let mut sample_r: Option<f64> = None;

        for b_idx in grid.candidates_near(pos, MAX_FACADE_SEARCH_M + 2.0) {
            let b = &grid.items[b_idx];
            if pos.x < b.bounds[0] - MAX_FACADE_SEARCH_M
                || pos.x > b.bounds[2] + MAX_FACADE_SEARCH_M
                || pos.z < b.bounds[1] - MAX_FACADE_SEARCH_M
                || pos.z > b.bounds[3] + MAX_FACADE_SEARCH_M
            {
                continue;
            }
            if point_in_ring_2d(pos.x, pos.z, &b.ring) {
                let side = (b.centroid - pos).dot(right);
                if side <= 0.2 {
                    update(&mut sample_l, 0.0);
                }
                if side >= -0.2 {
                    update(&mut sample_r, 0.0);
                }
                continue;
            }
            let n = b.ring.len();
            for i in 0..n {
                let p0 = b.ring[i];
                let p1 = b.ring[(i + 1) % n];
                if let Some(d) = ray_segment_hit(pos, left, p0, p1) {
                    if d <= MAX_FACADE_SEARCH_M {
                        update(&mut sample_l, d);
                    }
                }
                if let Some(d) = ray_segment_hit(pos, right, p0, p1) {
                    if d <= MAX_FACADE_SEARCH_M {
                        update(&mut sample_r, d);
                    }
                }
                // Catch sharp building corners projecting between adjacent sample rays.
                let v = Point2::new(p0[0], p0[1]) - pos;
                let along = v.dot(tan);
                if along.abs() <= 0.55 * SAMPLE_STEP_M {
                    let lat = v.dot(right);
                    if (0.0..=MAX_FACADE_SEARCH_M).contains(&lat) {
                        update(&mut sample_r, lat);
                    } else if (-MAX_FACADE_SEARCH_M..=0.0).contains(&lat) {
                        update(&mut sample_l, -lat);
                    }
                }
            }
        }

        if let Some(d) = sample_l {
            if d <= 10.0 {
                left_hits += 1;
            }
            update(&mut min_left, d);
        }
        if let Some(d) = sample_r {
            if d <= 10.0 {
                right_hits += 1;
            }
            update(&mut min_right, d);
        }
    }

    // Ignore endpoints beyond `edge` if a corner vertex was only caught outside a trimmed end.
    let _ = edge;
    (min_left, min_right, left_hits >= 2 && right_hits >= 2)
}

#[derive(Debug, Clone, Copy)]
struct HeapItem {
    width: f64,
    edge_idx: usize,
}

impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.width.to_bits() == other.width.to_bits() && self.edge_idx == other.edge_idx
    }
}

impl Eq for HeapItem {}

impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap by width.
        other
            .width
            .total_cmp(&self.width)
            .then_with(|| self.edge_idx.cmp(&other.edge_idx))
    }
}

fn edge_outward_tangent(edge: &RoadEdge, at_node: u64) -> Option<Point2> {
    if edge.points.len() < 2 {
        return None;
    }
    if edge.from_node == at_node {
        let a = edge.points[0];
        let b = edge.points.iter().find(|p| p.dist(a) > 1e-4)?;
        Some((*b - a).normalized())
    } else if edge.to_node == at_node {
        let a = *edge.points.last()?;
        let b = edge.points.iter().rev().find(|p| p.dist(a) > 1e-4)?;
        Some((*b - a).normalized())
    } else {
        None
    }
}

/// Pairs of urban edges `(a, b, same_dir)` that continue the same street smoothly across a node.
/// `same_dir` is true when `a` and `b` run in the same forward direction (left/right sides match).
fn street_continuations(
    graph: &RoadGraph,
    is_urban: &[bool],
    drivable_deg: &HashMap<u64, usize>,
) -> Vec<Vec<(usize, bool)>> {
    let mut neighbors = vec![Vec::new(); graph.edges.len()];
    let mut by_node: HashMap<u64, Vec<usize>> = HashMap::new();
    for edge in &graph.edges {
        if is_urban[edge.idx] {
            by_node.entry(edge.from_node).or_default().push(edge.idx);
            if edge.to_node != edge.from_node {
                by_node.entry(edge.to_node).or_default().push(edge.idx);
            }
        }
    }

    for (&nid, list) in &by_node {
        let deg = drivable_deg.get(&nid).copied().unwrap_or(0);
        for i in 0..list.len() {
            for j in (i + 1)..list.len() {
                let ei = list[i];
                let ej = list[j];
                let a = &graph.edges[ei];
                let b = &graph.edges[ej];
                let same_street = deg == 2
                    || a.way_id == b.way_id
                    || (a.name.is_some() && a.name == b.name);
                if !same_street {
                    continue;
                }
                let (Some(ta), Some(tb)) =
                    (edge_outward_tangent(a, nid), edge_outward_tangent(b, nid))
                else {
                    continue;
                };
                if ta.dot(tb) <= -0.7 {
                    let same_dir = (a.to_node == nid && b.from_node == nid)
                        || (a.from_node == nid && b.to_node == nid);
                    neighbors[ei].push((ej, same_dir));
                    neighbors[ej].push((ei, same_dir));
                }
            }
        }
    }
    neighbors
}

fn stroke_edges_shape(edges: &[&RoadEdge], width_fn: impl Fn(&RoadEdge) -> f64) -> Vec<Vec<Vec<[f64; 2]>>> {
    let mut rings = Vec::new();
    for edge in edges {
        let w = width_fn(edge);
        if edge.points.len() < 2 || w <= 0.05 {
            continue;
        }
        let pts: Vec<[f64; 2]> = edge.points.iter().map(|p| [p.x, p.z]).collect();
        let style = StrokeStyle::new(w)
            .start_cap(LineCap::Butt)
            .end_cap(LineCap::Butt)
            .line_join(LineJoin::Round(0.4));
        for mut shape in pts.stroke(style, false) {
            if shape.first().is_some_and(|outer| ring_area(outer) < 0.0) {
                for ring in &mut shape {
                    ring.reverse();
                }
            }
            if let Some(outer) = shape.into_iter().next() {
                rings.push(outer);
            }
        }
    }
    if rings.is_empty() {
        return Vec::new();
    }
    use i_overlay::float::simplify::SimplifyShape;
    rings.simplify_shape(FillRule::NonZero)
}

/// Fits urban street carriageway and sidewalk widths between surrounding buildings, smooths widths
/// along each street, and clips buildings that still intrude more than 0.3 m on a minimum-width
/// carriageway.
pub fn fit_urban_streets_to_facades(
    graph: &mut RoadGraph,
    street: &mut StreetAnnotations,
    buildings: &mut Vec<BuildingInput>,
) -> StreetFitStats {
    let n_edges = graph.edges.len();
    if n_edges == 0 {
        return StreetFitStats::default();
    }

    let mut drivable_deg: HashMap<u64, usize> = HashMap::new();
    for edge in &graph.edges {
        if edge.kind.is_drivable() && !edge.tunnel && edge.layer >= 0 {
            *drivable_deg.entry(edge.from_node).or_insert(0) += 1;
            *drivable_deg.entry(edge.to_node).or_insert(0) += 1;
        }
    }

    let grid = BuildingGrid::from_inputs(buildings);

    let mut is_urban = vec![false; n_edges];
    let mut orig_w = vec![0.0_f64; n_edges];
    let mut min_w = vec![0.0_f64; n_edges];
    let mut shoulder = vec![0.0_f64; n_edges];
    let mut sw0 = vec![[0.0_f64; 2]; n_edges];
    let mut min_sw = vec![[0.0_f64; 2]; n_edges];
    let mut clear_l: Vec<Option<f64>> = vec![None; n_edges];
    let mut clear_r: Vec<Option<f64>> = vec![None; n_edges];
    let mut width = vec![0.0_f64; n_edges];

    for edge in &graph.edges {
        let i = edge.idx;
        let w0 = f64::from(edge.width_m);
        orig_w[i] = w0;
        width[i] = w0;
        min_w[i] = MIN_URBAN_CARRIAGEWAY_M.min(w0);
        if !edge.kind.is_drivable() || edge.tunnel || edge.layer < 0 || edge.points.len() < 2 {
            continue;
        }

        let trim_s = drivable_deg.get(&edge.from_node).copied().unwrap_or(0) >= 3;
        let trim_e = drivable_deg.get(&edge.to_node).copied().unwrap_or(0) >= 3;
        let samples = edge_samples(edge, trim_s, trim_e);
        if samples.is_empty() {
            continue;
        }

        let in_urban_zone = edge.kind == HighwayKind::Residential
            || samples
                .iter()
                .any(|&(p, _)| point_is_urban(p, &street.urban_areas));

        let (dl, dr, flanked) = measure_edge_clearances(edge, &samples, &grid);
        if !in_urban_zone && !flanked {
            continue;
        }
        is_urban[i] = true;
        clear_l[i] = dl;
        clear_r[i] = dr;

        let sh0 = shoulder_m_for_kind(edge.kind);
        let middle = edge.points[edge.points.len() / 2];
        let urban_mid = point_is_urban(middle, &street.urban_areas);
        let tags = street.road_tags(edge.way_id);
        let (has_l, has_r) = sidewalk_sides(&tags, edge.kind, urban_mid);
        let sl0 = if has_l {
            sidewalk_width_for(&tags, edge.kind, true)
        } else {
            0.0
        };
        let sr0 = if has_r {
            sidewalk_width_for(&tags, edge.kind, false)
        } else {
            0.0
        };
        sw0[i] = [sl0, sr0];
        min_sw[i] = [
            if tags.has_sidewalk(true) == Some(true) {
                MIN_OSM_SIDEWALK_M.min(sl0)
            } else {
                0.0
            },
            if tags.has_sidewalk(false) == Some(true) {
                MIN_OSM_SIDEWALK_M.min(sr0)
            } else {
                0.0
            },
        ];

        // Narrow sidewalks first (above), then shrink any rural shoulder down to 0 before
        // narrowing the carriageway below its table width.
        let avail_no_min_sw_l = dl.map_or(f64::INFINITY, |d| d - min_sw[i][0]);
        let avail_no_min_sw_r = dr.map_or(f64::INFINITY, |d| d - min_sw[i][1]);
        let sh = sh0
            .min((avail_no_min_sw_l - 0.5 * w0).max(0.0))
            .min((avail_no_min_sw_r - 0.5 * w0).max(0.0));
        shoulder[i] = sh;

        let lim_l = dl.map_or(f64::INFINITY, |d| d - sh - min_sw[i][0]);
        let lim_r = dr.map_or(f64::INFINITY, |d| d - sh - min_sw[i][1]);
        let half = (0.5 * w0).min(lim_l).min(lim_r).max(0.5 * min_w[i]);
        width[i] = (2.0 * half).min(w0);
    }

    // Smooth carriageway widths along connected street stretches without widening into façades.
    let continuations = street_continuations(graph, &is_urban, &drivable_deg);
    let mut heap = BinaryHeap::new();
    for (i, &urban) in is_urban.iter().enumerate() {
        if urban {
            heap.push(HeapItem {
                width: width[i],
                edge_idx: i,
            });
        }
    }
    while let Some(HeapItem {
        width: w_cur,
        edge_idx: cur,
    }) = heap.pop()
    {
        if w_cur > width[cur] + 1e-6 {
            continue;
        }
        for &(nb, _) in &continuations[cur] {
            let max_step = MAX_WIDTH_STEP_M.min(0.03 * graph.edges[nb].length_m.max(5.0));
            let cap = w_cur + max_step;
            if width[nb] > cap + 1e-4 {
                width[nb] = cap;
                heap.push(HeapItem {
                    width: cap,
                    edge_idx: nb,
                });
            }
        }
    }

    // Compute fitted sidewalks from the remaining clearance after carriageway narrowing, then smooth.
    let mut sw = vec![[0.0_f64; 2]; n_edges];
    for (i, &urban) in is_urban.iter().enumerate() {
        if !urban {
            continue;
        }
        let fit_side = |clear: Option<f64>, s0: f64, s_min: f64| -> f64 {
            let mut val = clear.map_or(s0, |d| (d - shoulder[i] - 0.5 * width[i]).clamp(s_min, s0));
            if s_min == 0.0 && val < MIN_AUTO_SIDEWALK_M {
                val = 0.0;
            }
            val
        };
        sw[i] = [
            fit_side(clear_l[i], sw0[i][0], min_sw[i][0]),
            fit_side(clear_r[i], sw0[i][1], min_sw[i][1]),
        ];
    }
    let mut sw_heap = BinaryHeap::new();
    for (i, &urban) in is_urban.iter().enumerate() {
        if urban {
            for (side, &w) in sw[i].iter().enumerate() {
                sw_heap.push(HeapItem {
                    width: w,
                    edge_idx: i * 2 + side,
                });
            }
        }
    }
    while let Some(HeapItem {
        width: w_cur,
        edge_idx: key,
    }) = sw_heap.pop()
    {
        let cur = key / 2;
        let side = key % 2;
        if w_cur > sw[cur][side] + 1e-6 {
            continue;
        }
        for &(nb, same_dir) in &continuations[cur] {
            let nb_side = if same_dir { side } else { 1 - side };
            let cap = (w_cur + MAX_SIDEWALK_STEP_M).max(min_sw[nb][nb_side]);
            if sw[nb][nb_side] > cap + 1e-4 {
                sw[nb][nb_side] = cap;
                sw_heap.push(HeapItem {
                    width: cap,
                    edge_idx: nb * 2 + nb_side,
                });
            }
        }
    }

    let mut narrowed_ways: HashSet<u64> = HashSet::new();
    for i in 0..n_edges {
        if !is_urban[i] {
            continue;
        }
        let w_changed = width[i] < orig_w[i] - 0.05;
        let sh_changed = (shoulder[i] - shoulder_m_for_kind(graph.edges[i].kind)).abs() > 0.05;
        let sw_changed = (sw[i][0] - sw0[i][0]).abs() > 0.05 || (sw[i][1] - sw0[i][1]).abs() > 0.05;
        if w_changed {
            graph.edges[i].width_m = width[i] as f32;
        }
        if sh_changed {
            street.edge_shoulders.insert(i, shoulder[i]);
        }
        if w_changed || sh_changed || sw_changed {
            street.edge_sidewalks.insert(i, sw[i]);
            let key = if graph.edges[i].way_id != 0 {
                graph.edges[i].way_id
            } else {
                (i as u64) | (1 << 63)
            };
            narrowed_ways.insert(key);
        }
    }

    // Clip or remove buildings that still intrude > 0.3 m on a minimum-width carriageway.
    let min_edges: Vec<&RoadEdge> = graph
        .edges
        .iter()
        .filter(|e| is_urban[e.idx] && f64::from(e.width_m) <= min_w[e.idx] + 0.05)
        .collect();
    let (clipped_buildings, removed_buildings) =
        clip_buildings_on_minimum_roads(&min_edges, buildings, MIN_SURVIVING_SHARE, true);
    // Out of town nothing is narrowed: a barn whose footprint steps on the track loses that strip.
    // One that would lose much more is wrong on the map, or the way goes into it: it stays.
    let open_edges: Vec<&RoadEdge> = graph
        .edges
        .iter()
        .filter(|e| {
            !is_urban[e.idx]
                && e.kind.is_drivable()
                && !e.bridge
                && !e.tunnel
                && e.layer == 0
                && e.points.len() >= 2
        })
        .collect();
    let (trimmed, _) =
        clip_buildings_on_minimum_roads(&open_edges, buildings, MIN_TRIMMED_SHARE, false);
    let clipped_buildings = clipped_buildings + trimmed;

    StreetFitStats {
        narrowed_streets: narrowed_ways.len(),
        clipped_buildings,
        removed_buildings,
    }
}

fn clip_buildings_on_minimum_roads(
    min_edges: &[&RoadEdge],
    buildings: &mut Vec<BuildingInput>,
    min_share: f64,
    may_remove: bool,
) -> (usize, usize) {
    if min_edges.is_empty() || buildings.is_empty() {
        return (0, 0);
    }

    let mut edge_cells: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (ei, edge) in min_edges.iter().enumerate() {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for p in &edge.points {
            b[0] = b[0].min(p.x);
            b[1] = b[1].min(p.z);
            b[2] = b[2].max(p.x);
            b[3] = b[3].max(p.z);
        }
        insert_bounds(&mut edge_cells, b, f64::from(edge.width_m) * 0.5 + 1.0, ei);
    }

    let mut clipped = 0usize;
    let mut removed = 0usize;
    let mut kept_buildings = Vec::with_capacity(buildings.len());

    for mut b in std::mem::take(buildings) {
        let mut ring: Vec<[f64; 2]> = b.polygon.iter().map(|p| [p.x, p.z]).collect();
        if ring.len() >= 2
            && (ring[0][0] - ring[ring.len() - 1][0]).hypot(ring[0][1] - ring[ring.len() - 1][1])
                < 1e-4
        {
            ring.pop();
        }
        if ring.len() < 3 {
            kept_buildings.push(b);
            continue;
        }
        if ring_area(&ring) < 0.0 {
            ring.reverse();
        }
        let orig_area = ring_area(&ring).abs();
        let bounds = ring_bounds(&ring);

        let c0x = (bounds[0] / GRID_CELL_M).floor() as i32;
        let c1x = (bounds[2] / GRID_CELL_M).floor() as i32;
        let c0z = (bounds[1] / GRID_CELL_M).floor() as i32;
        let c1z = (bounds[3] / GRID_CELL_M).floor() as i32;
        let mut near_idxs = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                if let Some(list) = edge_cells.get(&(cx, cz)) {
                    for &ei in list {
                        if !near_idxs.contains(&ei) {
                            near_idxs.push(ei);
                        }
                    }
                }
            }
        }
        if near_idxs.is_empty() {
            kept_buildings.push(b);
            continue;
        }

        let near_edges: Vec<&RoadEdge> = near_idxs.iter().map(|&i| min_edges[i]).collect();
        let tol_shape = stroke_edges_shape(&near_edges, |e| {
            (f64::from(e.width_m) - 2.0 * MAX_BUILDING_INTRUSION_M).max(0.2)
        });
        let b_shape = vec![vec![ring]];
        let intrude_area: f64 = b_shape
            .clone()
            .overlay(&tol_shape, OverlayRule::Intersect, FillRule::NonZero)
            .iter()
            .map(|s| s.iter().map(|r| ring_area(r)).sum::<f64>().abs())
            .sum();

        if intrude_area <= 0.01 {
            kept_buildings.push(b);
            continue;
        }

        let cut_shape = stroke_edges_shape(&near_edges, |e| f64::from(e.width_m));
        let diff = b_shape.overlay(&cut_shape, OverlayRule::Difference, FillRule::NonZero);
        // A passage cuts a house in two: what counts is all that is left of it, and the larger
        // half stays.
        let left_area: f64 = diff
            .iter()
            .filter_map(|shape| shape.first())
            .map(|outer| ring_area(outer).abs())
            .sum();
        let best_piece = diff
            .into_iter()
            .filter_map(|shape| {
                let outer = shape.into_iter().next()?;
                let area = ring_area(&outer).abs();
                Some((area, outer))
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));

        match best_piece {
            Some((area, outer))
                if left_area >= min_share * orig_area && area >= MIN_SURVIVING_AREA_M2 =>
            {
                b.polygon = outer.into_iter().map(|p| Point2::new(p[0], p[1])).collect();
                clipped += 1;
                kept_buildings.push(b);
            }
            _ if may_remove => removed += 1,
            _ => kept_buildings.push(b),
        }
    }

    *buildings = kept_buildings;
    (clipped, removed)
}

/// Counts how many buildings in `buildings` overlap any drivable non-tunnel carriageway in `graph`
/// by more than `tolerance_m` (used for diagnostics and before/after verification).
pub fn count_buildings_overlapping_carriageways(
    graph: &RoadGraph,
    buildings: &[BuildingInput],
    tolerance_m: f64,
) -> usize {
    let edges: Vec<&RoadEdge> = graph
        .edges
        .iter()
        .filter(|e| e.kind.is_drivable() && !e.tunnel && e.layer >= 0 && e.points.len() >= 2)
        .collect();
    if edges.is_empty() || buildings.is_empty() {
        return 0;
    }

    let mut edge_cells: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (ei, edge) in edges.iter().enumerate() {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for p in &edge.points {
            b[0] = b[0].min(p.x);
            b[1] = b[1].min(p.z);
            b[2] = b[2].max(p.x);
            b[3] = b[3].max(p.z);
        }
        insert_bounds(&mut edge_cells, b, f64::from(edge.width_m) * 0.5 + 1.0, ei);
    }

    let mut count = 0usize;
    for b in buildings {
        let mut ring: Vec<[f64; 2]> = b.polygon.iter().map(|p| [p.x, p.z]).collect();
        if ring.len() >= 2
            && (ring[0][0] - ring[ring.len() - 1][0]).hypot(ring[0][1] - ring[ring.len() - 1][1])
                < 1e-4
        {
            ring.pop();
        }
        if ring.len() < 3 {
            continue;
        }
        if ring_area(&ring) < 0.0 {
            ring.reverse();
        }
        let bounds = ring_bounds(&ring);
        let c0x = (bounds[0] / GRID_CELL_M).floor() as i32;
        let c1x = (bounds[2] / GRID_CELL_M).floor() as i32;
        let c0z = (bounds[1] / GRID_CELL_M).floor() as i32;
        let c1z = (bounds[3] / GRID_CELL_M).floor() as i32;
        let mut near_idxs = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                if let Some(list) = edge_cells.get(&(cx, cz)) {
                    for &ei in list {
                        if !near_idxs.contains(&ei) {
                            near_idxs.push(ei);
                        }
                    }
                }
            }
        }
        if near_idxs.is_empty() {
            continue;
        }
        let near_edges: Vec<&RoadEdge> = near_idxs.iter().map(|&i| edges[i]).collect();
        let tol_shape = stroke_edges_shape(&near_edges, |e| {
            (f64::from(e.width_m) - 2.0 * tolerance_m).max(0.2)
        });
        let b_shape = vec![vec![ring]];
        let area: f64 = b_shape
            .overlay(&tol_shape, OverlayRule::Intersect, FillRule::NonZero)
            .iter()
            .map(|s| s.iter().map(|r| ring_area(r)).sum::<f64>().abs())
            .sum();
        if area > 0.01 {
            count += 1;
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{RoadInput, RoadStreetTags, RoadSurfaceType, SidewalkTag};

    fn street_road(id: u64, kind: HighwayKind, pts: Vec<Point2>) -> RoadInput {
        let node_ids: Vec<u64> = (0..pts.len()).map(|i| id * 100 + i as u64).collect();
        RoadInput {
            id,
            name: Some("Calle de prueba".to_string()),
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids,
            points: pts,
        }
    }

    fn rect_building(id: u64, x0: f64, z0: f64, x1: f64, z1: f64) -> BuildingInput {
        BuildingInput {
            id,
            polygon: vec![
                Point2::new(x0, z0),
                Point2::new(x1, z0),
                Point2::new(x1, z1),
                Point2::new(x0, z1),
            ],
            height_m: 6.4,
            levels: Some(2),
            ..BuildingInput::default()
        }
    }

    #[test]
    fn residential_street_between_rows_narrows_to_facades_without_sidewalks() {
        let road = street_road(
            10,
            HighwayKind::Residential,
            vec![Point2::new(0.0, 0.0), Point2::new(80.0, 0.0)],
        );
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let mut street = StreetAnnotations::default().with_urban_area(vec![
            Point2::new(-10.0, -30.0),
            Point2::new(90.0, -30.0),
            Point2::new(90.0, 30.0),
            Point2::new(-10.0, 30.0),
        ]);
        // Two rows of houses at z = ±2.5 m from the centerline (5.0 m facade-to-facade).
        let mut buildings = vec![
            rect_building(1, 5.0, -10.5, 75.0, -2.5),
            rect_building(2, 5.0, 2.5, 75.0, 10.5),
        ];

        let stats = fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);

        assert_eq!(stats.narrowed_streets, 1);
        assert!(
            (graph.edges[0].width_m - 5.0).abs() <= 0.05,
            "expected ~5.0 m carriageway, got {}",
            graph.edges[0].width_m
        );
        let sw = street.sidewalk_widths_for_edge(0, 10, HighwayKind::Residential, true);
        assert_eq!(sw, [0.0, 0.0], "automatic sidewalks must shrink to 0");
        assert_eq!(
            count_buildings_overlapping_carriageways(&graph, &buildings, 0.05),
            0,
            "no building may step onto the narrowed carriageway"
        );
    }

    #[test]
    fn wide_street_without_nearby_houses_keeps_table_width() {
        let road = street_road(
            11,
            HighwayKind::Residential,
            vec![Point2::new(0.0, 0.0), Point2::new(80.0, 0.0)],
        );
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let expected_w = graph.edges[0].width_m;
        let mut street = StreetAnnotations::default().with_urban_area(vec![
            Point2::new(-10.0, -40.0),
            Point2::new(90.0, -40.0),
            Point2::new(90.0, 40.0),
            Point2::new(-10.0, 40.0),
        ]);
        let mut buildings = vec![
            rect_building(1, 5.0, -25.0, 75.0, -16.0),
            rect_building(2, 5.0, 16.0, 75.0, 25.0),
        ];

        let stats = fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);

        assert_eq!(stats.narrowed_streets, 0);
        assert_eq!(graph.edges[0].width_m, expected_w);
        assert_eq!(
            street.sidewalk_widths_for_edge(0, 11, HighwayKind::Residential, true),
            [1.8, 1.8]
        );
    }

    #[test]
    fn explicit_osm_sidewalk_keeps_eighty_centimetres_minimum() {
        let road = street_road(
            12,
            HighwayKind::Residential,
            vec![Point2::new(0.0, 0.0), Point2::new(60.0, 0.0)],
        );
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let mut street = StreetAnnotations::default().with_road_tags(
            12,
            RoadStreetTags {
                sidewalk: Some(SidewalkTag::Both),
                ..RoadStreetTags::default()
            },
        );
        // Houses at ±2.6 m (5.2 m facade-to-facade): with 0.8 m sidewalks each side, carriageway
        // narrows to 5.2 - 1.6 = 3.6 m.
        let mut buildings = vec![
            rect_building(1, 5.0, -10.0, 55.0, -2.6),
            rect_building(2, 5.0, 2.6, 55.0, 10.0),
        ];

        fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);

        assert!((graph.edges[0].width_m - 3.6).abs() <= 0.05);
        let sw = street.sidewalk_widths_for_edge(0, 12, HighwayKind::Residential, false);
        assert!((sw[0] - 0.8).abs() <= 1e-6);
        assert!((sw[1] - 0.8).abs() <= 1e-6);
    }

    #[test]
    fn a_barn_loses_the_strip_that_steps_on_a_track_and_nothing_else() {
        let mut road = street_road(
            13,
            HighwayKind::Track,
            vec![Point2::new(0.0, 0.0), Point2::new(400.0, 0.0)],
        );
        road.width_m = Some(4.0);
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let mut street = StreetAnnotations::default();
        // The first steps 1.2 m on the track; nearly all of the second, a shed, stands on it.
        let mut buildings = vec![
            rect_building(1, 50.0, 0.8, 70.0, 18.0),
            rect_building(2, 200.0, 0.4, 204.0, 2.4),
        ];
        let shed = buildings[1].polygon.clone();
        let stats = fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);
        let half = f64::from(graph.edges[0].width_m) * 0.5;
        assert_eq!((stats.clipped_buildings, stats.removed_buildings), (1, 0));
        assert!(buildings[0].polygon.iter().all(|p| p.z >= half - 1e-3));
        assert_eq!(buildings[1].polygon, shed);
    }

    #[test]
    fn a_house_over_a_passage_keeps_its_larger_half() {
        let road = street_road(
            13,
            HighwayKind::Residential,
            vec![Point2::new(0.0, 0.0), Point2::new(80.0, 0.0)],
        );
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let mut street = StreetAnnotations::default();
        let mut buildings = vec![
            rect_building(1, 30.0, -8.0, 40.0, 9.0),
            rect_building(2, 0.0, 2.0, 29.0, 10.0),
            rect_building(3, 0.0, -10.0, 29.0, -2.0),
            rect_building(4, 41.0, 2.0, 80.0, 10.0),
            rect_building(5, 41.0, -10.0, 80.0, -2.0),
        ];
        let stats = fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);
        assert_eq!(stats.removed_buildings, 0);
        let half = buildings.iter().find(|b| b.id == 1).expect("the house stays");
        assert!(half.polygon.iter().all(|p| p.z > 1.0), "{:?}", half.polygon);
    }

    #[test]
    fn building_overlapping_minimum_street_is_clipped_or_dropped() {
        let road = street_road(
            13,
            HighwayKind::Residential,
            vec![Point2::new(0.0, 0.0), Point2::new(80.0, 0.0)],
        );
        let mut graph = RoadGraph::from_roads(&[road]).unwrap();
        let mut street = StreetAnnotations::default();
        // Left house overlaps the 3.0 m minimum carriageway (edge at z = -1.5) by 0.8 m,
        // right house is tiny and mostly inside the carriageway (0.9 m of 2.0 m survives, < half).
        let mut buildings = vec![
            rect_building(1, 10.0, -10.7, 30.0, -0.7),
            rect_building(2, 40.0, 0.4, 50.0, 2.4),
            rect_building(3, 5.0, 2.5, 75.0, 10.5),
        ];

        let stats = fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);

        assert!((graph.edges[0].width_m - 3.0).abs() <= 0.05);
        assert_eq!(stats.clipped_buildings, 1);
        assert_eq!(stats.removed_buildings, 1);
        assert_eq!(buildings.len(), 2);
        assert_eq!(
            count_buildings_overlapping_carriageways(&graph, &buildings, 0.05),
            0,
            "clipped building must stop at the 1.5 m carriageway edge"
        );
    }

    #[test]
    fn consecutive_stretches_smooth_without_one_metre_steps() {
        let r0 = RoadInput {
            id: 20,
            name: Some("Calle Larga".to_string()),
            kind: HighwayKind::Residential,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2],
            points: vec![Point2::new(0.0, 0.0), Point2::new(40.0, 0.0)],
        };
        let r1 = RoadInput {
            id: 21,
            name: Some("Calle Larga".to_string()),
            kind: HighwayKind::Residential,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![2, 3],
            points: vec![Point2::new(40.0, 0.0), Point2::new(80.0, 0.0)],
        };
        let r2 = RoadInput {
            id: 22,
            name: Some("Calle Larga".to_string()),
            kind: HighwayKind::Residential,
            surface: RoadSurfaceType::Asphalt,
            lanes: 1,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![3, 4],
            points: vec![Point2::new(80.0, 0.0), Point2::new(120.0, 0.0)],
        };
        let mut graph = RoadGraph::from_roads(&[r0, r1, r2]).unwrap();
        let mut street = StreetAnnotations::default();
        // Narrow middle stretch (3.2 m between houses), wide outer stretches.
        let mut buildings = vec![
            rect_building(1, 45.0, -8.0, 75.0, -1.6),
            rect_building(2, 45.0, 1.6, 75.0, 8.0),
        ];

        fit_urban_streets_to_facades(&mut graph, &mut street, &mut buildings);

        let w0 = graph.edges[0].width_m;
        let w1 = graph.edges[1].width_m;
        let w2 = graph.edges[2].width_m;
        assert!((w1 - 3.2).abs() <= 0.05, "middle stretch stays at 3.2 m: {w1}");
        assert!((w0 - w1).abs() <= 0.5, "smooth step into stretch 0: {w0} vs {w1}");
        assert!((w2 - w1).abs() <= 0.5, "smooth step into stretch 2: {w2} vs {w1}");
    }
}
