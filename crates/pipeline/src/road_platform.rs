// SPDX-License-Identifier: AGPL-3.0-or-later

//! The pavement of the drivable network as a grid of segments, so a point can ask what road it is
//! standing on without walking every way of the box.
//!
//! The sign pass asks that thousands of times per stage: for each candidate spot of each plate,
//! whether the spot lies on the platform of a road other than its own, and which road is the
//! nearest one. Walking the whole network for every question cost seconds of every build; the
//! segments are binned once instead and a query reads the few cells its reach covers.
//!
//! The answers are the ones the walk gave: the same distance, measured the same way, and the same
//! nearest segment (the first in edge and point order among those at the same distance), so
//! nothing that depends on them moves.

use std::collections::HashMap;

use terracorsa_road_solver::{Point2, RoadGraph};

/// Side of a cell, metres. Wide enough that a query reads a handful of cells and narrow enough
/// that the ones it reads hold a handful of segments.
const CELL_M: f64 = 24.0;

/// One segment of a drivable edge, with the reach of its pavement from the centreline.
#[derive(Clone, Copy)]
struct PlatformSegment {
    /// Index of the edge in the graph.
    edge: usize,
    a: Point2,
    b: Point2,
    /// Half of the carriageway width: how far a point on the pavement stands from the centreline.
    half_width: f64,
}

/// The drivable segments of a graph, binned in cells of [`CELL_M`] metres.
pub struct RoadPlatformIndex {
    /// Segment indices of each cell, in the order they were binned: edge order, then point order.
    cells: HashMap<(i64, i64), Vec<u32>>,
    /// The segments of every drivable edge, in the same order.
    segments: Vec<PlatformSegment>,
    /// Half width of the widest road of the network, metres: the reach a query looks around
    /// itself for a platform that may reach into it.
    max_half_width: f64,
}

impl RoadPlatformIndex {
    /// Bins every segment of every drivable edge of `graph`.
    pub fn new(graph: &RoadGraph) -> Self {
        let mut segments: Vec<PlatformSegment> = Vec::new();
        let mut cells: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        let mut max_half_width: f64 = 0.0;
        for edge in graph.edges.iter().filter(|e| e.kind.is_drivable()) {
            let half_width = f64::from(edge.width_m) * 0.5;
            if half_width > max_half_width {
                max_half_width = half_width;
            }
            for pair in edge.points.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                let (dx, dz) = (b.x - a.x, b.z - a.z);
                if dx * dx + dz * dz < 1e-9 {
                    continue;
                }
                let index = segments.len() as u32;
                segments.push(PlatformSegment {
                    edge: edge.idx,
                    a,
                    b,
                    half_width,
                });
                let (min_x, max_x) = (a.x.min(b.x) - half_width, a.x.max(b.x) + half_width);
                let (min_z, max_z) = (a.z.min(b.z) - half_width, a.z.max(b.z) + half_width);
                for cell_x in cell_range(min_x, max_x) {
                    for cell_z in cell_range(min_z, max_z) {
                        cells.entry((cell_x, cell_z)).or_default().push(index);
                    }
                }
            }
        }
        Self {
            cells,
            segments,
            max_half_width,
        }
    }

    /// Whether `(x, z)` lies on the platform of a drivable road other than `own_edge`, keeping
    /// `clearance` metres from its edge of pavement. A plate on the shoulder of a crossing road is
    /// on the carriageway of that road.
    pub fn on_another_road(&self, own_edge: usize, x: f64, z: f64, clearance: f64) -> bool {
        let reach = self.max_half_width + clearance;
        for cell_x in cell_range(x - reach, x + reach) {
            for cell_z in cell_range(z - reach, z + reach) {
                let Some(binned) = self.cells.get(&(cell_x, cell_z)) else {
                    continue;
                };
                for &index in binned {
                    let segment = &self.segments[index as usize];
                    if segment.edge == own_edge {
                        continue;
                    }
                    if segment_distance(segment, x, z) < segment.half_width + clearance {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Nearest segment of a drivable edge to `(x, z)`: its edge index in the graph, the distance
    /// and the segment it falls on, so the verge profile can be walked out from that road.
    ///
    /// The search square grows until the best distance found falls inside it: any segment nearer
    /// than that has its box inside the square and has therefore been read already.
    pub fn nearest_segment(&self, x: f64, z: f64) -> Option<(usize, f64, Point2, Point2)> {
        if self.segments.is_empty() {
            return None;
        }
        let mut reach = CELL_M;
        loop {
            let mut best: Option<(f64, u32)> = None;
            for cell_x in cell_range(x - reach, x + reach) {
                for cell_z in cell_range(z - reach, z + reach) {
                    let Some(binned) = self.cells.get(&(cell_x, cell_z)) else {
                        continue;
                    };
                    for &index in binned {
                        let segment = &self.segments[index as usize];
                        let distance = segment_distance(segment, x, z);
                        let better = match best {
                            None => true,
                            Some((best_distance, best_index)) => {
                                distance < best_distance
                                    || (distance == best_distance && index < best_index)
                            }
                        };
                        if better {
                            best = Some((distance, index));
                        }
                    }
                }
            }
            match best {
                Some((distance, index)) if distance <= reach => {
                    let segment = &self.segments[index as usize];
                    return Some((segment.edge, distance, segment.a, segment.b));
                }
                Some(_) => reach *= 2.0,
                None => return None,
            }
        }
    }
}

/// Distance from `(x, z)` to the segment, measured the way the walk measured it.
fn segment_distance(segment: &PlatformSegment, x: f64, z: f64) -> f64 {
    let (a, b) = (segment.a, segment.b);
    let (dx, dz) = (b.x - a.x, b.z - a.z);
    let len2 = dx * dx + dz * dz;
    let t = (((x - a.x) * dx + (z - a.z) * dz) / len2).clamp(0.0, 1.0);
    (x - (a.x + dx * t)).hypot(z - (a.z + dz * t))
}

/// The cells of [`CELL_M`] that cover `[min, max]`, in growing order.
fn cell_range(min: f64, max: f64) -> std::ops::RangeInclusive<i64> {
    ((min / CELL_M).floor() as i64)..=((max / CELL_M).floor() as i64)
}
