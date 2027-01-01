// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! The strip of ground the route owns, and how to keep other things off it.
//!
//! Every pass of the route counts: a stage that comes back past the same junction, or leaves it by
//! another way, owns both strips. Fences, buildings and lineside props are all measured against the
//! same strip, in plan, as clearance beyond the edge of the carriageway.

use std::collections::{BTreeMap, BTreeSet};

use crate::mesh_gen::{MeshData, Vertex};
use crate::types::Point2;

/// One piece of the route's carriageway, in plan.
#[derive(Debug, Clone, Copy)]
struct Strip {
    a: Point2,
    b: Point2,
    half_width: f64,
}

/// The carriageway of the route as a set of strips.
#[derive(Debug, Clone, Default)]
pub struct RouteKeepOut {
    strips: Vec<Strip>,
}

impl RouteKeepOut {
    /// Builds the keep-out from the route's stations as `(position, width)` in driving order.
    pub fn from_stations(stations: impl IntoIterator<Item = (Point2, f32)>) -> Self {
        let mut strips = Vec::new();
        let mut previous: Option<(Point2, f32)> = None;
        for (pos, width) in stations {
            if let Some((a, wa)) = previous {
                if a.dist(pos) > 1e-6 {
                    strips.push(Strip {
                        a,
                        b: pos,
                        half_width: f64::from(wa.max(width)) * 0.5,
                    });
                }
            }
            previous = Some((pos, width));
        }
        Self { strips }
    }

    /// Adds one strip.
    pub fn push(&mut self, a: Point2, b: Point2, width_m: f32) {
        self.strips.push(Strip {
            a,
            b,
            half_width: f64::from(width_m) * 0.5,
        });
    }

    pub fn is_empty(&self) -> bool {
        self.strips.is_empty()
    }

    /// The point of the route's axis nearest to `p`.
    pub fn axis_point(&self, p: Point2) -> Option<Point2> {
        self.nearest(p).map(|(_, q, _)| q)
    }

    /// Distance from `p` to the nearest carriageway edge (negative on the carriageway).
    pub fn clearance(&self, p: Point2) -> f64 {
        self.nearest(p).map_or(f64::INFINITY, |(d, _, _)| d)
    }

    /// The smallest clearance along the segment `a`-`b`.
    pub fn segment_clearance(&self, a: Point2, b: Point2) -> f64 {
        let mut best = f64::INFINITY;
        for s in &self.strips {
            let reach = if best.is_finite() { best + s.half_width } else { f64::INFINITY };
            if a.x.min(b.x) - reach > s.a.x.max(s.b.x)
                || a.x.max(b.x) + reach < s.a.x.min(s.b.x)
                || a.z.min(b.z) - reach > s.a.z.max(s.b.z)
                || a.z.max(b.z) + reach < s.a.z.min(s.b.z)
            {
                continue;
            }
            best = best.min(segment_distance(a, b, s.a, s.b) - s.half_width);
        }
        best
    }

    /// `(clearance, closest point of the axis, half width)` of the strip nearest to `p`.
    fn nearest(&self, p: Point2) -> Option<(f64, Point2, f64)> {
        let mut best: Option<(f64, Point2, f64)> = None;
        for s in &self.strips {
            let q = closest_on_segment(p, s.a, s.b);
            let d = p.dist(q) - s.half_width;
            if best.is_none_or(|(b, _, _)| d < b) {
                best = Some((d, q, s.half_width));
            }
        }
        best
    }

    /// `p` moved straight out from the route until it is `margin` clear of it, or `None` when
    /// that puts it on another pass of the route.
    pub fn push_point_out(&self, p: Point2, margin: f64) -> Option<Point2> {
        match self.nearest(p) {
            Some((d, on_axis, half_width)) if d < margin => {
                let out = (p - on_axis).normalized();
                let moved = on_axis + out.scale(half_width + margin + 0.01);
                (self.clearance(moved) >= margin).then_some(moved)
            }
            _ => Some(p),
        }
    }

    /// Smallest clearance of the outline of a closed polygon.
    pub fn outline_clearance(&self, poly: &[Point2]) -> f64 {
        (0..poly.len())
            .map(|i| self.segment_clearance(poly[i], poly[(i + 1) % poly.len()]))
            .fold(f64::INFINITY, f64::min)
    }

    /// Pulls a building footprint back until its outline is `margin` clear of the route.
    ///
    /// Returns `None` when the footprint cannot be saved: it sits on the road, not beside it.
    pub fn push_footprint_back(&self, poly: &[Point2], margin: f64) -> Option<Vec<Point2>> {
        if poly.len() < 3 || self.outline_clearance(poly) >= margin {
            return Some(poly.to_vec());
        }
        // Walls long enough to run across the road between two clear corners get corners of
        // their own, so that the middle of the wall can be pulled back too.
        const STEP_M: f64 = 1.0;
        let mut out: Vec<Point2> = Vec::new();
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            out.push(a);
            if self.segment_clearance(a, b) < margin {
                let n = (a.dist(b) / STEP_M).ceil().max(1.0) as usize;
                for k in 1..n {
                    out.push(a.lerp(b, k as f64 / n as f64));
                }
            }
        }
        let inv = 1.0 / poly.len() as f64;
        let centre = poly.iter().fold(Point2::new(0.0, 0.0), |acc, p| {
            Point2::new(acc.x + p.x * inv, acc.z + p.z * inv)
        });
        if self.clearance(centre) < margin {
            return None;
        }
        for _ in 0..4 {
            for p in &mut out {
                let Some((d, on_axis, half_width)) = self.nearest(*p) else {
                    continue;
                };
                if d >= margin {
                    continue;
                }
                // Back towards the building's own side of the road, not merely away from the
                // nearest point of the axis: a corner past the axis would be thrown across.
                let towards = centre - on_axis;
                let radial = *p - on_axis;
                let dir = if radial.norm() > 1e-6 && radial.dot(towards) > 0.0 {
                    radial.normalized()
                } else {
                    towards.normalized()
                };
                *p = on_axis + dir.scale(half_width + margin + 0.02);
            }
            if self.outline_clearance(&out) >= margin {
                self.drop_straight_corners(&mut out, margin);
                return Some(out);
            }
        }
        None
    }

    /// Removes the corners added along a wall that turned out to say nothing: a wall in one
    /// piece keeps its windows.
    fn drop_straight_corners(&self, poly: &mut Vec<Point2>, margin: f64) {
        const FLAT_M: f64 = 0.1;
        let mut i = 0;
        while poly.len() > 3 && i < poly.len() {
            let n = poly.len();
            let (a, p, b) = (poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]);
            if p.dist(closest_on_segment(p, a, b)) < FLAT_M && self.segment_clearance(a, b) >= margin {
                poly.remove(i);
            } else {
                i += 1;
            }
        }
    }
}

/// Clearance a fence keeps at the very end, over the final geometry (m).
const FENCE_FINAL_CLEARANCE_M: f64 = 0.5;

/// Clearance a lineside prop of the stage keeps (m).
pub const PROP_CLEARANCE_M: f64 = 1.0;

/// Gap under which two pieces of a prop mesh are one prop: a stack of bales falls together (m).
const PIECE_GAP_M: f64 = 0.15;

impl RouteKeepOut {
    /// Whether any edge of the mesh comes closer to the route than `margin`, in plan.
    fn mesh_intrudes(&self, vertices: &[Vertex], indices: &[u32], margin: f64) -> bool {
        let at = |i: u32| {
            let p = vertices[i as usize].pos;
            Point2::new(f64::from(p[0]), f64::from(p[2]))
        };
        indices.chunks_exact(3).any(|t| {
            (0..3).any(|k| self.segment_clearance(at(t[k]), at(t[(k + 1) % 3])) < margin)
        })
    }

    /// The last word on what stands beside the route, taken over the finished meshes: a fence
    /// that reaches the carriageway is not built, and neither is a prop.
    pub fn clear_finished_meshes(&self, meshes: &mut Vec<MeshData>) {
        if self.is_empty() {
            return;
        }
        for mesh in meshes.iter_mut() {
            let name = mesh.name.as_str();
            if name.starts_with("1WALL_barrier") {
                if self.mesh_intrudes(&mesh.vertices, &mesh.indices, FENCE_FINAL_CLEARANCE_M) {
                    mesh.indices.clear();
                    mesh.vertices.clear();
                }
            } else if ["stage_bales", "stage_cones", "stage_tent", "stage_clock", "stage_kilometre"]
                .iter()
                .any(|p| name.starts_with(p))
            {
                self.drop_intruding_pieces(mesh, PROP_CLEARANCE_M);
            } else if name.starts_with("POST_delineator") {
                // Delineators stand on the edge of their own road; none may stand on a lane.
                self.drop_intruding_pieces(mesh, 0.0);
            }
        }
        meshes.retain(|m| !m.indices.is_empty());
    }

    /// Removes from a mesh of several props the ones that come closer than `margin`.
    fn drop_intruding_pieces(&self, mesh: &mut MeshData, margin: f64) {
        let piece = prop_pieces(mesh);
        let mut gone: BTreeSet<usize> = BTreeSet::new();
        for t in mesh.indices.chunks_exact(3) {
            if self.mesh_intrudes(&mesh.vertices, t, margin) {
                gone.insert(piece[t[0] as usize]);
            }
        }
        if gone.is_empty() {
            return;
        }
        let mut remap: Vec<Option<u32>> = vec![None; mesh.vertices.len()];
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        for t in mesh.indices.chunks_exact(3) {
            if gone.contains(&piece[t[0] as usize]) {
                continue;
            }
            for &i in t {
                let new = *remap[i as usize].get_or_insert_with(|| {
                    vertices.push(mesh.vertices[i as usize].clone());
                    (vertices.len() - 1) as u32
                });
                indices.push(new);
            }
        }
        mesh.vertices = vertices;
        mesh.indices = indices;
    }
}

/// Which prop each vertex of a mesh of several props belongs to: triangles that share a corner,
/// and pieces whose boxes touch, are one.
pub fn prop_pieces(mesh: &MeshData) -> Vec<usize> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<usize> = (0..mesh.vertices.len()).collect();
    let mut at_corner: BTreeMap<[i64; 3], usize> = BTreeMap::new();
    for (i, v) in mesh.vertices.iter().enumerate() {
        let key = v.pos.map(|c| (f64::from(c) * 100.0).round() as i64);
        let first = *at_corner.entry(key).or_insert(i);
        let (a, b) = (root(&mut parent, i), root(&mut parent, first));
        parent[a] = b;
    }
    for t in mesh.indices.chunks_exact(3) {
        for k in 1..3 {
            let a = root(&mut parent, t[0] as usize);
            let b = root(&mut parent, t[k] as usize);
            parent[a] = b;
        }
    }
    let mut boxes: BTreeMap<usize, [f64; 6]> = BTreeMap::new();
    for i in 0..mesh.vertices.len() {
        let r = root(&mut parent, i);
        let p = mesh.vertices[i].pos.map(f64::from);
        let b = boxes.entry(r).or_insert([p[0], p[1], p[2], p[0], p[1], p[2]]);
        for k in 0..3 {
            b[k] = b[k].min(p[k]);
            b[k + 3] = b[k + 3].max(p[k]);
        }
    }
    let boxes: Vec<(usize, [f64; 6])> = boxes.into_iter().collect();
    for (i, (a, ba)) in boxes.iter().enumerate() {
        for (b, bb) in &boxes[i + 1..] {
            if (0..3).all(|k| ba[k] <= bb[k + 3] + PIECE_GAP_M && bb[k] <= ba[k + 3] + PIECE_GAP_M) {
                let (ra, rb) = (root(&mut parent, *a), root(&mut parent, *b));
                parent[ra] = rb;
            }
        }
    }
    (0..mesh.vertices.len()).map(|i| root(&mut parent, i)).collect()
}

/// Closest point of the segment `a`-`b` to `p`.
fn closest_on_segment(p: Point2, a: Point2, b: Point2) -> Point2 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    if len2 < 1e-12 {
        return a;
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    a + ab.scale(t)
}

/// Distance between the segments `a`-`b` and `c`-`d`, zero when they cross.
fn segment_distance(a: Point2, b: Point2, c: Point2, d: Point2) -> f64 {
    let cross = |o: Point2, p: Point2, q: Point2| (p.x - o.x) * (q.z - o.z) - (p.z - o.z) * (q.x - o.x);
    if cross(a, b, c) * cross(a, b, d) < 0.0 && cross(c, d, a) * cross(c, d, b) < 0.0 {
        return 0.0;
    }
    a.dist(closest_on_segment(a, c, d))
        .min(b.dist(closest_on_segment(b, c, d)))
        .min(c.dist(closest_on_segment(c, a, b)))
        .min(d.dist(closest_on_segment(d, a, b)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight() -> RouteKeepOut {
        RouteKeepOut::from_stations([(Point2::new(-50.0, 0.0), 6.0), (Point2::new(50.0, 0.0), 6.0)])
    }

    /// A corner of a house over the edge of the road is pulled back to its own side.
    #[test]
    fn a_footprint_over_the_edge_is_pulled_back() {
        let route = straight();
        let house = [
            Point2::new(0.0, 1.2),
            Point2::new(8.0, 9.0),
            Point2::new(0.0, 12.0),
            Point2::new(-8.0, 9.0),
        ];
        let fixed = route.push_footprint_back(&house, 0.5).expect("saved");
        assert!(route.outline_clearance(&fixed) >= 0.5);
        assert!(fixed.iter().all(|p| p.z > 0.0));
    }

    /// A house whose middle is on the road is not a house beside it.
    #[test]
    fn a_footprint_standing_on_the_road_is_dropped() {
        let house = [
            Point2::new(-4.0, -4.0),
            Point2::new(4.0, -4.0),
            Point2::new(4.0, 4.0),
            Point2::new(-4.0, 4.0),
        ];
        assert!(straight().push_footprint_back(&house, 0.5).is_none());
    }
}
