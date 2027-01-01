// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cuts the plan of a house with a courtyard, a notch or a wing (U, L, T) into convex parts, so
//! each part carries its own ridge and no roof is stretched over the void between two wings.

use crate::types::Point2;

/// Sine of the turn past which a corner counts as going inwards: walls traced a few degrees off
/// are one straight wall.
const REFLEX_SINE: f64 = 0.1;
const MAX_CUTS: usize = 24;

/// The convex parts of a footprint (counter-clockwise, as the mesher keeps them), or `None` when
/// the footprint has no inward corner and is roofed in one piece.
pub(crate) fn roof_parts(footprint: &[Point2], eave_outline: &[Point2]) -> Option<Vec<Vec<Point2>>> {
    let plan = clean(footprint);
    if plan.len() < 4 || reflex_corners(&plan).is_empty() {
        return None;
    }
    // The eaves of a slot narrower than two overhangs cross each other: the walls are cut instead.
    let eave = clean(eave_outline);
    let outline = if eave.len() >= 4 && is_simple(&eave) { eave } else { plan };
    let mut parts = Vec::new();
    let mut cuts = 0;
    let mut pending = vec![outline];
    while let Some(ring) = pending.pop() {
        match (cuts < MAX_CUTS).then(|| shortest_cut(&ring)).flatten() {
            Some((from, edge, hit)) => {
                cuts += 1;
                let (a, b) = split(&ring, from, edge, hit);
                pending.extend([a, b].into_iter().map(|r| clean(&r)).filter(|r| r.len() >= 3));
            }
            None => parts.push(ring),
        }
    }
    Some(parts)
}

/// Drops repeated points and corners that do not turn.
fn clean(ring: &[Point2]) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(ring.len());
    for &p in ring {
        if out.last().is_none_or(|&q| q.dist(p) > 0.02) {
            out.push(p);
        }
    }
    while out.len() > 1 && out[0].dist(out[out.len() - 1]) <= 0.02 {
        out.pop();
    }
    let mut i = 0;
    while out.len() > 3 && i < out.len() {
        let n = out.len();
        let e1 = (out[i] - out[(i + n - 1) % n]).normalized();
        let e2 = (out[(i + 1) % n] - out[i]).normalized();
        if e1.cross(e2).abs() < 0.02 && e1.dot(e2) > 0.0 {
            out.remove(i);
        } else {
            i += 1;
        }
    }
    out
}

fn reflex_corners(ring: &[Point2]) -> Vec<usize> {
    let n = ring.len();
    (0..n)
        .filter(|&i| {
            let e1 = (ring[i] - ring[(i + n - 1) % n]).normalized();
            let e2 = (ring[(i + 1) % n] - ring[i]).normalized();
            e1.cross(e2) < -REFLEX_SINE
        })
        .collect()
}

/// The shortest way of carrying one wall of an inward corner on until it meets another wall:
/// `(corner, edge it lands on, landing point)`.
fn shortest_cut(ring: &[Point2]) -> Option<(usize, usize, Point2)> {
    let n = ring.len();
    let mut best: Option<(f64, usize, usize, Point2)> = None;
    for i in reflex_corners(ring) {
        let v = ring[i];
        let incoming = (v - ring[(i + n - 1) % n]).normalized();
        let outgoing = (v - ring[(i + 1) % n]).normalized();
        for dir in [incoming, outgoing] {
            let mut first: Option<(f64, usize)> = None;
            for j in 0..n {
                if j == i || (j + 1) % n == i {
                    continue;
                }
                let a = ring[j];
                let edge = ring[(j + 1) % n] - a;
                let denom = dir.cross(edge);
                if denom.abs() < 1e-9 {
                    continue;
                }
                let t = (a - v).cross(edge) / denom;
                let s = (a - v).cross(dir) / denom;
                if t > 0.02 && (-1e-9..=1.0 + 1e-9).contains(&s) && first.is_none_or(|(f, _)| t < f) {
                    first = Some((t, j));
                }
            }
            if let Some((t, j)) = first {
                if best.is_none_or(|(b, ..)| t < b - 1e-9) {
                    best = Some((t, i, j, v + dir.scale(t)));
                }
            }
        }
    }
    best.map(|(_, i, j, hit)| (i, j, hit))
}

fn split(ring: &[Point2], from: usize, edge: usize, hit: Point2) -> (Vec<Point2>, Vec<Point2>) {
    let n = ring.len();
    let mut a = vec![hit];
    let mut i = from;
    loop {
        a.push(ring[i]);
        if i == edge {
            break;
        }
        i = (i + 1) % n;
    }
    let mut b = vec![hit];
    let mut i = (edge + 1) % n;
    loop {
        b.push(ring[i]);
        if i == from {
            break;
        }
        i = (i + 1) % n;
    }
    (a, b)
}

fn is_simple(ring: &[Point2]) -> bool {
    let n = ring.len();
    let side = |a: Point2, b: Point2, p: Point2| (b - a).cross(p - a);
    for i in 0..n {
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (a, b, c, d) = (ring[i], ring[(i + 1) % n], ring[j], ring[(j + 1) % n]);
            if side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0 {
                return false;
            }
        }
    }
    true
}
