// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The line along the edges of the streets of a junction.
//!
//! It follows a smoothed copy of the outline of the carriageway at the offset of the lines of the
//! roads, so convex corners come out round and notches of the outline are not copied. It runs
//! along every side of a street from the junction to the next one, stays away from paint that is
//! already there (joining it at its ends) and drops specks and small loops.

use std::collections::BTreeMap;

use super::islands::{offset, Island};
use super::junction_paint::{Junction, Near, Paint};
use super::plan::{PlanPoint, PlanWay, Shape, SurfacePlan};
use crate::square::Squared;
use crate::types::MeshMaterial;

/// Width of the line and how far inside the asphalt its middle runs (m).
const LINE_M: f64 = 0.11;
pub(super) const INSET_M: f64 = 0.31;
/// Convex corners are rounded with this much over the inset, and notches narrower than twice the
/// second are filled (m).
const ROUND_M: f64 = 0.3;
const CLOSE_M: f64 = 0.6;
/// Spacing of the points of the line and passes of the smoothing over them.
const STEP_M: f64 = 0.75;
const SMOOTH_PASSES: usize = 12;
/// The smoothing never carries the line further than this towards the edge (m).
const OUTWARD_M: f64 = 0.24;
/// The line is then pulled straight past the dents of the outline, only into the asphalt: passes,
/// and how far it may leave the smoothed outline (m).
const FAIR_PASSES: usize = 150;
const FAIR_M: f64 = 0.8;
/// A line shorter than this is a speck, a closed one shorter than the second a scribble (m).
const MIN_RUN_M: f64 = 6.0;
const MIN_LOOP_M: f64 = 25.0;
/// Two new lines closer than this are one (m).
const TWIN_M: f64 = 1.4;
/// No new line this near paint that is already there (m).
const TAKEN_M: f64 = 1.1;
/// A street is lined from a junction to the next one, but no further than this (m).
const STREET_M: f64 = 150.0;
/// Round a junction node everything is lined, mouths included (m).
const NODE_M: f64 = 20.0;

fn key(p: PlanPoint) -> (i64, i64) {
    ((p[0] * 20.0).round() as i64, (p[1] * 20.0).round() as i64)
}

/// Points beside the streets that leave `junctions`, up to the next junction of each.
fn street_sides(ways: &[PlanWay], all: &[Junction], main: &[&Junction]) -> Near {
    let mut nodes: BTreeMap<(i64, i64), &Junction> = BTreeMap::new();
    for j in all {
        nodes.insert(key(j.node), j);
    }
    let mut sides = Near::new(2.0, std::iter::empty());
    for junction in main {
        for &first in &junction.arms {
            let mut arm = first;
            let mut run = 0.0;
            'street: loop {
                let way = &ways[arm.way];
                let paved = matches!(
                    way.material,
                    MeshMaterial::Asphalt
                        | MeshMaterial::AsphaltTone(_)
                        | MeshMaterial::AsphaltWorn
                );
                if !paved {
                    break;
                }
                let half = (way.carriageway_m * 0.5 - INSET_M).max(0.0);
                let mut i = arm.at;
                while let Some(j) = i.checked_add_signed(arm.step) {
                    let Some(&b) = way.points.get(j) else { break };
                    let a = way.points[i];
                    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
                    if len > 1e-6 {
                        let n = [-(b[1] - a[1]) / len, (b[0] - a[0]) / len];
                        let pieces = (len / 1.0).ceil() as usize;
                        for k in 0..=pieces {
                            let t = k as f64 / pieces as f64;
                            let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
                            for s in [-half, half] {
                                sides.add([p[0] + n[0] * s, p[1] + n[1] * s]);
                            }
                        }
                    }
                    run += len;
                    i = j;
                    if run > STREET_M {
                        break 'street;
                    }
                    if nodes.get(&key(b)).is_some_and(|n| n.arms.len() >= 3) {
                        break 'street;
                    }
                }
                // The street goes on in the way that shares the end of this one.
                let end = way.points[i];
                let next = nodes
                    .get(&key(end))
                    .filter(|n| n.arms.len() == 2)
                    .and_then(|n| n.arms.iter().find(|a| a.way != arm.way));
                match next {
                    Some(&next) => arm = next,
                    None => break,
                }
            }
        }
    }
    sides
}

/// A ring of the outline resampled every [`STEP_M`] and smoothed. The asphalt is on its left.
fn smoothed(ring: &[PlanPoint]) -> Vec<PlanPoint> {
    let n = ring.len();
    let lengths: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .collect();
    let total: f64 = lengths.iter().sum();
    let count = (total / STEP_M).round() as usize;
    if count < 4 {
        return Vec::new();
    }
    let step = total / count as f64;
    let mut raw = Vec::with_capacity(count);
    let (mut i, mut start) = (0, 0.0);
    for k in 0..count {
        let s = k as f64 * step;
        while i + 1 < n && s > start + lengths[i] {
            start += lengths[i];
            i += 1;
        }
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let t = ((s - start) / lengths[i].max(1e-9)).clamp(0.0, 1.0);
        raw.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
    }
    let mut now = raw.clone();
    for _ in 0..SMOOTH_PASSES {
        now = (0..count)
            .map(|k| {
                let (a, b, c) = (now[(k + count - 1) % count], now[k], now[(k + 1) % count]);
                [
                    (a[0] + 2.0 * b[0] + c[0]) * 0.25,
                    (a[1] + 2.0 * b[1] + c[1]) * 0.25,
                ]
            })
            .collect();
    }
    for k in 0..count {
        let (a, b) = (raw[(k + count - 1) % count], raw[(k + 1) % count]);
        let len = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
        let out = [(b[1] - a[1]) / len, -(b[0] - a[0]) / len];
        let towards = (now[k][0] - raw[k][0]) * out[0] + (now[k][1] - raw[k][1]) * out[1];
        if towards > OUTWARD_M {
            let excess = towards - OUTWARD_M;
            now[k] = [now[k][0] - out[0] * excess, now[k][1] - out[1] * excess];
        }
    }
    faired(&raw, now)
}

/// The line drawn taut over the dents of the outline: each point moves towards its neighbours, but
/// never nearer the edge than it was, so that a notch is passed by instead of copied.
fn faired(raw: &[PlanPoint], base: Vec<PlanPoint>) -> Vec<PlanPoint> {
    let count = base.len();
    let mut now = base.clone();
    for _ in 0..FAIR_PASSES {
        now = (0..count)
            .map(|k| {
                let (a, c) = (now[(k + count - 1) % count], now[(k + 1) % count]);
                let (p, q) = (raw[(k + count - 1) % count], raw[(k + 1) % count]);
                let len = (q[0] - p[0]).hypot(q[1] - p[1]).max(1e-9);
                let out = [(q[1] - p[1]) / len, -(q[0] - p[0]) / len];
                let middle = [(a[0] + c[0]) * 0.5, (a[1] + c[1]) * 0.5];
                let moved = [middle[0] - base[k][0], middle[1] - base[k][1]];
                let towards = moved[0] * out[0] + moved[1] * out[1];
                // Across the line only, so that the points do not slide along it.
                let held = towards.clamp(-FAIR_M, 0.0);
                [base[k][0] + out[0] * held, base[k][1] + out[1] * held]
            })
            .collect();
    }
    now
}

/// The rings the lines of the carriageway may run along.
fn line_rings(carriageway: &[Shape]) -> Vec<Vec<PlanPoint>> {
    if carriageway.is_empty() {
        return Vec::new();
    }
    let shrunk = offset(carriageway, -(INSET_M + ROUND_M));
    let grown = offset(&shrunk, ROUND_M + CLOSE_M);
    let closed = offset(&grown, -CLOSE_M);
    closed
        .iter()
        .flat_map(|s| s.iter())
        .map(|ring| smoothed(ring))
        .filter(|ring| !ring.is_empty())
        .collect()
}

/// Whether paint that will stay lies within `r` of the point `p` of a ring going along
/// `towards`. Paint beyond the edge of the asphalt, on the right, is clipped away later: it does
/// not count.
fn painted(lines: &Near, p: PlanPoint, towards: [f64; 2], r: f64) -> bool {
    let len = towards[0].hypot(towards[1]).max(1e-9);
    let left = [-towards[1] / len, towards[0] / len];
    lines.any(p, r, |q| {
        (q[0] - p[0]) * left[0] + (q[1] - p[1]) * left[1] > -(INSET_M + 0.02)
    })
}

/// New points already accepted, to keep two new lines from running together.
#[derive(Default)]
struct Placed {
    cells: BTreeMap<(i64, i64), Vec<(PlanPoint, usize, usize)>>,
}

impl Placed {
    fn cell(p: PlanPoint) -> (i64, i64) {
        (
            (p[0] / TWIN_M).floor() as i64,
            (p[1] / TWIN_M).floor() as i64,
        )
    }

    fn add(&mut self, p: PlanPoint, ring: usize, i: usize) {
        self.cells
            .entry(Self::cell(p))
            .or_default()
            .push((p, ring, i));
    }

    /// Whether another line, or a far part of this one, runs beside `p`.
    fn twin(&self, p: PlanPoint, ring: usize, i: usize, count: usize) -> bool {
        let (cx, cz) = Self::cell(p);
        let near = ((2.0 * TWIN_M + 1.5) / STEP_M) as usize;
        (cx - 1..=cx + 1).any(|x| {
            (cz - 1..=cz + 1).any(|z| {
                self.cells.get(&(x, z)).is_some_and(|list| {
                    list.iter().any(|&(q, r, j)| {
                        (q[0] - p[0]).squared() + (q[1] - p[1]).squared() <= TWIN_M * TWIN_M
                            && (r != ring || i.abs_diff(j).min(count - i.abs_diff(j)) > near)
                    })
                })
            })
        })
    }
}

/// A line as one ribbon, mitred at its points.
fn ribbon(paint: &mut Paint, run: &[PlanPoint], closed: bool) {
    let n = run.len();
    let side = |i: usize| {
        let a = if i > 0 {
            run[i - 1]
        } else if closed {
            run[n - 1]
        } else {
            run[0]
        };
        let b = if i + 1 < n {
            run[i + 1]
        } else if closed {
            run[0]
        } else {
            run[n - 1]
        };
        let len = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
        [
            -(b[1] - a[1]) / len * LINE_M * 0.5,
            (b[0] - a[0]) / len * LINE_M * 0.5,
        ]
    };
    let mut s = 0.0;
    let segments = if closed { n } else { n - 1 };
    for i in 0..segments {
        let (j, a) = ((i + 1) % n, run[i]);
        let b = run[j];
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let (u, v) = (side(i), side(j));
        paint.quad(
            [
                [a[0] - u[0], a[1] - u[1]],
                [a[0] + u[0], a[1] + u[1]],
                [b[0] + v[0], b[1] + v[1]],
                [b[0] - v[0], b[1] - v[1]],
            ],
            [s, s + len],
        );
        s += len;
    }
}

/// Paints the edge lines of the streets of the `main` junctions and round the islands. `lines`
/// holds the paint already laid, closely sampled.
pub(super) fn edge_lines(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    all: &[Junction],
    main: &[&Junction],
    islands: &[Island],
    lines: &Near,
    paint: &mut Paint,
) {
    let sides = street_sides(ways, all, main);
    let nodes = Near::new(NODE_M, main.iter().map(|j| j.node));
    let island_edges = Near::new(
        2.0,
        islands.iter().flat_map(|island| {
            let ring = &island.hole;
            (0..ring.len()).flat_map(move |i| {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let pieces = (b[0] - a[0]).hypot(b[1] - a[1]).ceil().max(1.0) as usize;
                (0..pieces).map(move |k| {
                    let t = k as f64 / pieces as f64;
                    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                })
            })
        }),
    );
    // No line across the end of a street that stops.
    let ends: Vec<(PlanPoint, f64)> = all
        .iter()
        .filter(|j| j.arms.len() == 1)
        .map(|j| (j.node, ways[j.arms[0].way].carriageway_m * 0.5 + 0.2))
        .collect();
    let mut placed = Placed::default();
    for (r, ring) in line_rings(&plan.carriageway).iter().enumerate() {
        let count = ring.len();
        let zone: Vec<bool> = ring
            .iter()
            .map(|&p| {
                (sides.within(p, 1.6) || nodes.within(p, NODE_M) || island_edges.within(p, 1.2))
                    && !ends.iter().any(|&(end, r)| {
                        (p[0] - end[0]).abs() < r && (p[1] - end[1]).hypot(p[0] - end[0]) < r
                    })
            })
            .collect();
        let towards = |i: usize| {
            let (a, b) = (ring[(i + count - 1) % count], ring[(i + 1) % count]);
            [b[0] - a[0], b[1] - a[1]]
        };
        let taken = |i: usize, r: f64| painted(lines, ring[i], towards(i), r);
        let mut keep = vec![false; count];
        for i in 0..count {
            let p = ring[i];
            // No line along a track: its edge is earth.
            let track = plan.look_at(p).is_some_and(super::junction_paint::unpaved);
            if zone[i] && !track && !taken(i, TAKEN_M) && !placed.twin(p, r, i, count) {
                keep[i] = true;
                placed.add(p, r, i);
            }
        }
        // Holes of a few points are flicker of the tests, unless paint is in them.
        for i in 0..count {
            if keep[i] && !keep[(i + 1) % count] {
                let gap = (1..=5).find(|&g| keep[(i + g) % count]);
                if let Some(gap) = gap {
                    if (1..gap).all(|g| !taken((i + g) % count, TAKEN_M * 0.8)) {
                        for g in 1..gap {
                            keep[(i + g) % count] = true;
                        }
                    }
                }
            }
        }
        let Some(start) = (0..count).find(|&i| !keep[i]) else {
            let length = count as f64 * STEP_M;
            let round_island = ring.iter().any(|&p| island_edges.within(p, 1.2));
            if length >= MIN_LOOP_M || round_island && length >= MIN_RUN_M {
                ribbon(paint, ring, true);
            }
            continue;
        };
        let mut run: Vec<PlanPoint> = Vec::new();
        let mut first = 0;
        for k in 1..=count {
            let i = (start + k) % count;
            if keep[i] {
                if run.is_empty() {
                    first = i;
                }
                run.push(ring[i]);
                continue;
            }
            if run.len() as f64 * STEP_M >= MIN_RUN_M {
                // Where it stops for a line that is there, reach it: no gap between the two.
                for (from, step) in [(i, 1), (first, count - 1)] {
                    let mut at = if step == 1 {
                        from
                    } else {
                        (from + step) % count
                    };
                    for _ in 0..2 {
                        if !zone[at] || !taken(at, TAKEN_M) {
                            break;
                        }
                        if step == 1 {
                            run.push(ring[at]);
                        } else {
                            run.insert(0, ring[at]);
                        }
                        if taken(at, 0.2) {
                            break;
                        }
                        at = (at + step) % count;
                    }
                }
                ribbon(paint, &run, false);
            }
            run.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A long street with a notch in one edge: the line passes it by without a kink, and stays
    /// on the asphalt.
    #[test]
    fn a_notch_of_the_outline_is_not_copied_by_the_line() {
        let ring = [
            [0.0, 0.0],
            [18.0, 0.0],
            [19.0, 0.6],
            [21.0, 0.6],
            [22.0, 0.0],
            [40.0, 0.0],
            [40.0, 10.0],
            [0.0, 10.0],
        ];
        let line = smoothed(&ring);
        let near: Vec<PlanPoint> =
            line.iter().copied().filter(|p| p[1] < 5.0 && (10.0..30.0).contains(&p[0])).collect();
        assert!(near.len() > 20);
        assert!(near.iter().all(|p| p[1] > -1e-6), "off the asphalt");
        let kink = near
            .windows(3)
            .map(|w| (w[0][1] - 2.0 * w[1][1] + w[2][1]).abs())
            .fold(0.0, f64::max);
        assert!(kink < 0.025, "kink of {kink}");
    }
}
