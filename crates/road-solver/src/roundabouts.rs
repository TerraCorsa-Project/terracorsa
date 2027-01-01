// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Roundabouts read off the drawing: a short loop of one-way streets that lies on a circle.
//!
//! The map draws them as polygons of a few points, so their streets are laid again on the fitted
//! circle before the plan of the surface is built, and no closing fence is ever stood in one.

use std::collections::{BTreeMap, BTreeSet};

use crate::graph::RoadGraph;
use crate::square::Squared;
use crate::surface::plan::PlanWay;

/// The longest loop, and the most streets in it, that may still be a roundabout.
const MAX_LOOP_M: f64 = 220.0;
const MAX_LOOP_WAYS: usize = 16;
/// Radii of a roundabout (m), and how far its drawing may stray from the circle: this share of
/// the radius, or this much when that is less (m).
const RADIUS_M: (f64, f64) = (4.0, 40.0);
const STRAY_SHARE: f64 = 0.14;
const STRAY_M: f64 = 1.2;
/// Spacing of the points of a ring laid again (m).
const STEP_M: f64 = 1.2;
/// A street that leaves a moved node takes up the move over this length (m).
const TAPER_M: f64 = 6.0;

/// A roundabout: its circle and the lines that make its ring.
#[derive(Debug, Clone, PartialEq)]
pub struct Ring {
    pub centre: [f64; 2],
    pub radius: f64,
    pub members: Vec<usize>,
}

impl Ring {
    /// Whether `p` lies in the roundabout or within `margin` metres of its ring.
    pub fn holds(&self, p: [f64; 2], margin: f64) -> bool {
        (p[0] - self.centre[0]).hypot(p[1] - self.centre[1]) <= self.radius + margin
    }
}

type Node = (i64, i64);

fn node(p: [f64; 2]) -> Node {
    ((p[0] * 5.0).round() as i64, (p[1] * 5.0).round() as i64)
}

fn length(line: &[[f64; 2]]) -> f64 {
    line.windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
        .sum()
}

/// Least squares circle of `points`: centre and radius.
fn fit_circle(points: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let n = points.len() as f64;
    if points.len() < 3 {
        return None;
    }
    let mean = points
        .iter()
        .fold([0.0, 0.0], |m, p| [m[0] + p[0] / n, m[1] + p[1] / n]);
    let (mut suu, mut suv, mut svv, mut su, mut sv) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for p in points {
        let (u, v) = (p[0] - mean[0], p[1] - mean[1]);
        let w = u.squared() + v.squared();
        suu += u.squared();
        suv += u * v;
        svv += v.squared();
        su += u * w;
        sv += v * w;
    }
    let det = suu * svv - suv * suv;
    if det.abs() < 1e-6 {
        return None;
    }
    let u = 0.5 * (su * svv - sv * suv) / det;
    let v = 0.5 * (sv * suu - su * suv) / det;
    let radius = (u.squared() + v.squared() + (suu + svv) / n).sqrt();
    Some(([mean[0] + u, mean[1] + v], radius))
}

/// The circle of a loop of lines, if it lies on one and goes once round it.
fn circle_of(lines: &[(&[[f64; 2]], bool)], members: &[usize]) -> Option<Ring> {
    let mut dense: Vec<[f64; 2]> = Vec::new();
    for &m in members {
        for s in lines[m].0.windows(2) {
            let len = (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]);
            let pieces = len.ceil().max(1.0) as usize;
            for k in 0..pieces {
                let t = k as f64 / pieces as f64;
                dense.push([
                    s[0][0] + (s[1][0] - s[0][0]) * t,
                    s[0][1] + (s[1][1] - s[0][1]) * t,
                ]);
            }
        }
    }
    let (centre, radius) = fit_circle(&dense)?;
    if !(RADIUS_M.0..=RADIUS_M.1).contains(&radius) {
        return None;
    }
    let allowed = (radius * STRAY_SHARE).max(STRAY_M);
    let mut turned = 0.0;
    for i in 0..dense.len() {
        let (p, q) = (dense[i], dense[(i + 1) % dense.len()]);
        if ((p[0] - centre[0]).hypot(p[1] - centre[1]) - radius).abs() > allowed * 1.5 {
            return None;
        }
        turned += angle_between(centre, p, q);
    }
    ((turned.abs() - std::f64::consts::TAU).abs() < 0.3).then(|| Ring {
        centre,
        radius,
        members: members.to_vec(),
    })
}

/// The angle swept round `c` from `p` to `q`, between minus and plus half a turn.
fn angle_between(c: [f64; 2], p: [f64; 2], q: [f64; 2]) -> f64 {
    let (a, b) = ([p[0] - c[0], p[1] - c[1]], [q[0] - c[0], q[1] - c[1]]);
    (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1])
}

/// The roundabouts among `lines`, each a polyline and whether it is one-way (driven along the
/// order of its points).
pub fn find_rings(lines: &[(&[[f64; 2]], bool)]) -> Vec<Ring> {
    let lengths: Vec<f64> = lines.iter().map(|l| length(l.0)).collect();
    let mut leaving: BTreeMap<Node, Vec<usize>> = BTreeMap::new();
    for (i, &(line, oneway)) in lines.iter().enumerate() {
        if oneway && line.len() >= 2 && lengths[i] <= MAX_LOOP_M {
            leaving.entry(node(line[0])).or_default().push(i);
        }
    }
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut rings = Vec::new();
    for first in leaving.values().flatten().copied().collect::<BTreeSet<_>>() {
        if used.contains(&first) {
            continue;
        }
        let home = node(lines[first].0[0]);
        // Depth first over the one-way streets that go on, until one comes back to the start.
        let mut stack = vec![(vec![first], lengths[first])];
        let mut tries = 0;
        while let Some((path, run)) = stack.pop() {
            tries += 1;
            if tries > 500 {
                break;
            }
            let Some(&last) = path.last() else { continue };
            let Some(&end) = lines[last].0.last() else {
                continue;
            };
            if node(end) == home {
                if let Some(ring) = circle_of(lines, &path) {
                    used.extend(path.iter().copied());
                    rings.push(ring);
                    break;
                }
                continue;
            }
            if path.len() >= MAX_LOOP_WAYS {
                continue;
            }
            for &next in leaving.get(&node(end)).into_iter().flatten() {
                if !path.contains(&next) && !used.contains(&next) && run + lengths[next] <= MAX_LOOP_M
                {
                    let mut longer = path.clone();
                    longer.push(next);
                    stack.push((longer, run + lengths[next]));
                }
            }
        }
    }
    rings
}

/// The roundabouts of the ways of a plan.
pub fn plan_rings(ways: &[PlanWay]) -> Vec<Ring> {
    let lines: Vec<(&[[f64; 2]], bool)> = ways
        .iter()
        .map(|w| {
            (
                w.points.as_slice(),
                w.oneway && !w.bridge && !w.footpath,
            )
        })
        .collect();
    find_rings(&lines)
}

/// The roundabouts of the road graph, their members being edges.
pub fn graph_rings(graph: &RoadGraph) -> Vec<Ring> {
    let points: Vec<Vec<[f64; 2]>> = graph
        .edges
        .iter()
        .map(|e| e.points.iter().map(|p| [p.x, p.z]).collect())
        .collect();
    let lines: Vec<(&[[f64; 2]], bool)> = graph
        .edges
        .iter()
        .zip(&points)
        .map(|(e, p)| (p.as_slice(), e.oneway && !e.bridge && e.kind.is_drivable()))
        .collect();
    find_rings(&lines)
}

/// The points of a member of `ring` laid again on its circle, with the heights of the old ones
/// at the same share of the length.
fn on_circle(way: &PlanWay, ring: &Ring, ends: [[f64; 2]; 2]) -> (Vec<[f64; 2]>, Vec<f64>) {
    let c = ring.centre;
    let swept: f64 = way
        .points
        .windows(2)
        .map(|w| angle_between(c, w[0], w[1]))
        .sum();
    let start = (ends[0][1] - c[1]).atan2(ends[0][0] - c[0]);
    let pieces = (swept.abs() * ring.radius / STEP_M).ceil().max(1.0) as usize;
    let along: Vec<f64> = std::iter::once(0.0)
        .chain(way.points.windows(2).scan(0.0, |run, w| {
            *run += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            Some(*run)
        }))
        .collect();
    let total = along.last().copied().unwrap_or(0.0);
    let height = |share: f64| {
        let s = share * total;
        let i = along.partition_point(|&a| a < s).clamp(1, along.len() - 1);
        let t = ((s - along[i - 1]) / (along[i] - along[i - 1]).max(1e-9)).clamp(0.0, 1.0);
        way.heights[i - 1] + (way.heights[i] - way.heights[i - 1]) * t
    };
    let mut points = Vec::with_capacity(pieces + 1);
    let mut heights = Vec::new();
    for k in 0..=pieces {
        let share = k as f64 / pieces as f64;
        let angle = start + swept * share;
        points.push(if k == 0 {
            ends[0]
        } else if k == pieces {
            ends[1]
        } else {
            [
                c[0] + ring.radius * angle.cos(),
                c[1] + ring.radius * angle.sin(),
            ]
        });
        if way.heights.len() == way.points.len() {
            heights.push(height(share));
        }
    }
    (points, heights)
}

/// Lays the roundabouts of the plan on their circles. The stage is left as it is driven: its
/// ways do not move, nor do the nodes they share with the ring.
pub fn round_rings(ways: &mut [PlanWay]) {
    let rings = plan_rings(ways);
    if rings.is_empty() {
        return;
    }
    let held: BTreeSet<Node> = ways
        .iter()
        .filter(|w| w.on_route)
        .flat_map(|w| w.points.iter().map(|&p| node(p)))
        .collect();
    let mut moves: BTreeMap<Node, [f64; 2]> = BTreeMap::new();
    let mut members: BTreeSet<usize> = BTreeSet::new();
    for ring in &rings {
        for &m in &ring.members {
            members.insert(m);
            if ways[m].on_route {
                continue;
            }
            let way = &ways[m];
            let c = ring.centre;
            let mut ends = [way.points[0], way.points[way.points.len() - 1]];
            for end in &mut ends {
                if held.contains(&node(*end)) {
                    continue;
                }
                let d = (end[0] - c[0]).hypot(end[1] - c[1]).max(1e-9);
                let to = [
                    c[0] + (end[0] - c[0]) * ring.radius / d,
                    c[1] + (end[1] - c[1]) * ring.radius / d,
                ];
                moves.insert(node(*end), [to[0] - end[0], to[1] - end[1]]);
                *end = to;
            }
            let (points, heights) = on_circle(way, ring, ends);
            let way = &mut ways[m];
            way.points = points;
            way.heights = heights;
            way.trim_m = Vec::new();
        }
    }
    for (i, way) in ways.iter_mut().enumerate() {
        if members.contains(&i) || way.on_route || way.points.len() < 2 {
            continue;
        }
        for backwards in [false, true] {
            let last = way.points.len() - 1;
            let end = if backwards { last } else { 0 };
            let Some(&by) = moves.get(&node(way.points[end])) else {
                continue;
            };
            let mut run = 0.0;
            let mut before = way.points[end];
            for k in 0..=last {
                let at = if backwards { last - k } else { k };
                let p = way.points[at];
                run += (p[0] - before[0]).hypot(p[1] - before[1]);
                before = p;
                let share = 1.0 - run / TAPER_M;
                if share <= 0.0 {
                    break;
                }
                way.points[at] = [p[0] + by[0] * share, p[1] + by[1] * share];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{HighwayKind, MeshMaterial};

    fn way(points: &[[f64; 2]], oneway: bool) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: vec![5.0; points.len()],
            footpath: false,
            kind: HighwayKind::Secondary,
            oneway,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    /// A hexagon of radius 10 in two halves, with a street that leaves one of its corners.
    fn hexagon() -> Vec<PlanWay> {
        let at = |k: f64| {
            let a = std::f64::consts::TAU * k / 6.0;
            [10.0 * a.cos(), 10.0 * a.sin()]
        };
        vec![
            way(&[at(0.0), at(1.0), at(2.0), at(3.0)], true),
            way(&[at(3.0), at(4.0), at(5.0), at(0.0)], true),
            way(&[at(0.0), [40.0, 0.0]], false),
        ]
    }

    #[test]
    fn a_polygon_of_one_way_streets_is_laid_on_its_circle_and_stays_joined() {
        let mut ways = hexagon();
        let rings = plan_rings(&ways);
        assert_eq!(rings.len(), 1);
        round_rings(&mut ways);
        let r = rings[0].radius;
        for w in &ways[..2] {
            assert!(w.points.len() > 10);
            assert_eq!(w.points.len(), w.heights.len());
            for p in &w.points {
                assert!((p[0].hypot(p[1]) - r).abs() < 0.01, "{p:?} off {r}");
            }
        }
        assert_eq!(ways[2].points[0], ways[0].points[0]);
    }

    #[test]
    fn a_block_of_one_way_streets_is_no_roundabout() {
        let square = [[0.0, 0.0], [50.0, 0.0], [50.0, 8.0], [0.0, 8.0], [0.0, 0.0]];
        assert!(plan_rings(&[way(&square, true)]).is_empty());
        assert!(plan_rings(&[way(&hexagon()[0].points, false)]).is_empty());
    }

    #[test]
    fn the_stage_is_not_moved() {
        let mut ways = hexagon();
        ways[0].on_route = true;
        let before = ways[0].points.clone();
        round_rings(&mut ways);
        assert_eq!(ways[0].points, before);
    }
}
