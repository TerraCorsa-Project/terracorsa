// SPDX-License-Identifier: AGPL-3.0-or-later

//! One wall per plane: what the neighbouring houses hide of each wall of a house.
//!
//! The footprints of a town touch and overlap: the same block mapped twice, parts that share a
//! party wall, an outline over its own pieces. Two walls in one plane flicker in the game. Here
//! each wall of a house is cut into spans, and every span says up to which height another house
//! already stands there, so that only what shows is drawn.

use crate::types::Point2;

/// How far outside (or inside) a wall the neighbour is looked for (m).
const PROBE_M: f64 = 0.2;
/// Two walls closer than this, facing the same way, are the same wall (m).
const SAME_WALL_M: f64 = 0.12;
/// Share of a footprint that has to lie inside another for the two to be one house.
const DUPLICATE_SHARE: f64 = 0.80;
/// A contained house this much taller than the one around it stands out of its roof and stays (m).
const DUPLICATE_RISE_M: f64 = 1.5;
/// Cell of the neighbour grid (m).
const CELL_M: f64 = 24.0;

/// The footprint of one house and the height of its eaves.
#[derive(Debug, Clone, Copy)]
pub struct Block<'a> {
    pub poly: &'a [Point2],
    pub roof_y: f64,
}

/// A stretch of one wall, in fractions of its length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Span {
    pub t0: f64,
    pub t1: f64,
    /// Height up to which another house covers this stretch; `-inf` when nothing does.
    pub hidden_to: f64,
    /// Another house of about the same height draws the parapet of this stretch.
    pub parapet_taken: bool,
}

/// The houses of a scene, indexed to find the neighbours of each.
pub struct Cover<'a> {
    blocks: Vec<Block<'a>>,
    boxes: Vec<[f64; 4]>,
    areas: Vec<f64>,
    cells: std::collections::BTreeMap<(i32, i32), Vec<usize>>,
    /// Houses that are a second copy of another and are not built at all.
    duplicate: Vec<bool>,
}

fn area(poly: &[Point2]) -> f64 {
    let n = poly.len();
    let mut sum = 0.0;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        sum += a.x * b.z - b.x * a.z;
    }
    (sum * 0.5).abs()
}

pub(crate) fn inside(poly: &[Point2], p: Point2) -> bool {
    let n = poly.len();
    let mut hit = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.z > p.z) != (b.z > p.z) && p.x < a.x + (p.z - a.z) / (b.z - a.z) * (b.x - a.x) {
            hit = !hit;
        }
    }
    hit
}

fn outward(a: Point2, c: Point2) -> Option<(Point2, f64)> {
    let e = c - a;
    let len = e.norm();
    (len > 1e-6).then(|| (Point2::new(e.z / len, -e.x / len), len))
}

impl<'a> Cover<'a> {
    /// Indexes `blocks`; every footprint must be wound as the mesher winds them (outward normal to
    /// the right of each edge). A footprint of fewer than three points is ignored.
    pub fn new(blocks: Vec<Block<'a>>) -> Self {
        let boxes: Vec<[f64; 4]> = blocks
            .iter()
            .map(|b| {
                b.poly.iter().fold(
                    [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY],
                    |m, p| [m[0].min(p.x), m[1].min(p.z), m[2].max(p.x), m[3].max(p.z)],
                )
            })
            .collect();
        let areas: Vec<f64> = blocks.iter().map(|b| area(b.poly)).collect();
        let mut cells: std::collections::BTreeMap<(i32, i32), Vec<usize>> = Default::default();
        for (i, b) in boxes.iter().enumerate() {
            if blocks[i].poly.len() < 3 {
                continue;
            }
            for cx in ((b[0] - 1.0) / CELL_M).floor() as i32..=((b[2] + 1.0) / CELL_M).floor() as i32
            {
                for cz in
                    ((b[1] - 1.0) / CELL_M).floor() as i32..=((b[3] + 1.0) / CELL_M).floor() as i32
                {
                    cells.entry((cx, cz)).or_default().push(i);
                }
            }
        }
        let duplicate = vec![false; blocks.len()];
        let mut cover = Self { blocks, boxes, areas, cells, duplicate };
        cover.find_duplicates();
        cover
    }

    fn neighbours(&self, i: usize) -> Vec<usize> {
        let b = self.boxes[i];
        let mut out = Vec::new();
        for cx in (b[0] / CELL_M).floor() as i32..=(b[2] / CELL_M).floor() as i32 {
            for cz in (b[1] / CELL_M).floor() as i32..=(b[3] / CELL_M).floor() as i32 {
                if let Some(ids) = self.cells.get(&(cx, cz)) {
                    out.extend(ids.iter().copied().filter(|&j| {
                        let o = self.boxes[j];
                        j != i
                            && o[0] <= b[2] + 0.5
                            && b[0] <= o[2] + 0.5
                            && o[1] <= b[3] + 0.5
                            && b[1] <= o[3] + 0.5
                    }));
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    fn find_duplicates(&mut self) {
        let mut order: Vec<usize> =
            (0..self.blocks.len()).filter(|&i| self.blocks[i].poly.len() >= 3).collect();
        // Largest first, so a copy is always measured against a house that stays.
        order.sort_by(|&a, &b| self.areas[b].total_cmp(&self.areas[a]).then(a.cmp(&b)));
        let mut placed = vec![false; self.blocks.len()];
        for i in order {
            let near = self.neighbours(i);
            let bb = self.boxes[i];
            let step = (self.areas[i] / 100.0).sqrt().max(0.25);
            let (mut all, mut covered) = (0u32, vec![0u32; near.len()]);
            let mut z = bb[1] + step * 0.5;
            while z < bb[3] {
                let mut x = bb[0] + step * 0.5;
                while x < bb[2] {
                    let p = Point2::new(x, z);
                    if inside(self.blocks[i].poly, p) {
                        all += 1;
                        for (k, &j) in near.iter().enumerate() {
                            if placed[j] && inside(self.blocks[j].poly, p) {
                                covered[k] += 1;
                            }
                        }
                    }
                    x += step;
                }
                z += step;
            }
            let copy = all > 0
                && near.iter().zip(&covered).any(|(&j, &n)| {
                    f64::from(n) >= DUPLICATE_SHARE * f64::from(all)
                        && self.blocks[i].roof_y <= self.blocks[j].roof_y + DUPLICATE_RISE_M
                });
            if copy {
                self.duplicate[i] = true;
            } else {
                placed[i] = true;
            }
        }
    }

    /// Whether house `i` is a second copy of another one.
    pub fn is_duplicate(&self, i: usize) -> bool {
        self.duplicate[i]
    }

    /// Whether `j` is the one of the two that draws a wall they share.
    fn outranks(&self, j: usize, i: usize) -> bool {
        let (a, b) = (self.blocks[j].roof_y, self.blocks[i].roof_y);
        a > b + 1e-6 || ((a - b).abs() <= 1e-6 && j < i)
    }

    /// The spans of the wall of house `i` that starts at its vertex `edge`.
    pub fn spans(&self, i: usize, edge: usize) -> Vec<Span> {
        let poly = self.blocks[i].poly;
        let whole =
            vec![Span { t0: 0.0, t1: 1.0, hidden_to: f64::NEG_INFINITY, parapet_taken: false }];
        let (a, c) = (poly[edge], poly[(edge + 1) % poly.len()]);
        let Some((n, len)) = outward(a, c) else {
            return whole;
        };
        let near: Vec<usize> =
            self.neighbours(i).into_iter().filter(|&j| !self.duplicate[j]).collect();
        if near.is_empty() {
            return whole;
        }
        let dir = Point2::new((c.x - a.x) / len, (c.z - a.z) / len);
        let mut cuts = vec![0.0, 1.0];
        for &j in &near {
            let other = self.blocks[j].poly;
            for k in 0..other.len() {
                let (p, q) = (other[k], other[(k + 1) % other.len()]);
                let along = (p - a).dot(dir) / len;
                if (p - a).dot(n).abs() <= 0.6 && along > 0.0 && along < 1.0 {
                    cuts.push(along);
                }
                // Where an edge of the neighbour crosses the line of the outer probe.
                for offset in [PROBE_M, -PROBE_M] {
                    let origin = a + n.scale(offset);
                    let e = q - p;
                    let den = dir.cross(e);
                    if den.abs() < 1e-9 {
                        continue;
                    }
                    let s = (p - origin).cross(e) / den;
                    let u = (p - origin).cross(dir) / den;
                    if (0.0..=1.0).contains(&u) && s > 0.0 && s < len {
                        cuts.push(s / len);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x, y| (*x - *y).abs() * len < 0.05);
        if let Some(last) = cuts.last_mut() {
            *last = 1.0;
        }
        let mut out: Vec<Span> = Vec::new();
        for w in cuts.windows(2) {
            let mid = a.lerp(c, (w[0] + w[1]) * 0.5);
            let (outer, inner) = (mid + n.scale(PROBE_M), mid - n.scale(PROBE_M));
            let mut hidden_to = f64::NEG_INFINITY;
            let mut parapet_taken = false;
            for &j in &near {
                let other = &self.blocks[j];
                let flush = inside(other.poly, outer);
                let same = !flush
                    && inside(other.poly, inner)
                    && self.outranks(j, i)
                    && (0..other.poly.len()).any(|k| {
                        let (p, q) = (other.poly[k], other.poly[(k + 1) % other.poly.len()]);
                        outward(p, q).is_some_and(|(m, l)| {
                            let d = Point2::new((q.x - p.x) / l, (q.z - p.z) / l);
                            let s = (mid - p).dot(d).clamp(0.0, l);
                            m.dot(n) > 0.9 && mid.dist(p + d.scale(s)) <= SAME_WALL_M
                        })
                    });
                if flush || same {
                    hidden_to = hidden_to.max(other.roof_y);
                    parapet_taken |= self.outranks(j, i)
                        && other.roof_y >= self.blocks[i].roof_y - 1.2;
                }
            }
            match out.last_mut() {
                Some(last)
                    if (last.hidden_to == hidden_to
                        || (last.hidden_to - hidden_to).abs() < 0.05)
                        && last.parapet_taken == parapet_taken =>
                {
                    last.t1 = w[1];
                }
                _ => out.push(Span { t0: w[0], t1: w[1], hidden_to, parapet_taken }),
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A rectangle wound as the mesher winds footprints.
    fn rect(x0: f64, z0: f64, x1: f64, z1: f64) -> Vec<Point2> {
        vec![Point2::new(x0, z0), Point2::new(x1, z0), Point2::new(x1, z1), Point2::new(x0, z1)]
    }

    /// The wall of `poly` on the line `x = at`, facing `+x`.
    fn east_edge(poly: &[Point2], at: f64) -> usize {
        (0..poly.len())
            .find(|&i| {
                let (a, c) = (poly[i], poly[(i + 1) % poly.len()]);
                (a.x - at).abs() < 1e-9 && (c.x - at).abs() < 1e-9
            })
            .expect("an edge on that line")
    }

    #[test]
    fn a_party_wall_of_equal_houses_is_not_drawn_at_all() {
        let (l, r) = (rect(0.0, 0.0, 10.0, 8.0), rect(10.0, 0.0, 20.0, 8.0));
        let cover = Cover::new(vec![
            Block { poly: &l, roof_y: 9.0 },
            Block { poly: &r, roof_y: 9.0 },
        ]);
        let spans = cover.spans(0, east_edge(&l, 10.0));
        assert_eq!(spans.len(), 1);
        assert_eq!(spans[0].hidden_to, 9.0);
    }

    #[test]
    fn a_taller_house_keeps_its_wall_only_above_the_lower_roof_and_only_where_it_touches() {
        let (tall, low) = (rect(0.0, 0.0, 10.0, 8.0), rect(10.0, 0.0, 20.0, 4.0));
        let cover = Cover::new(vec![
            Block { poly: &tall, roof_y: 15.0 },
            Block { poly: &low, roof_y: 6.0 },
        ]);
        let spans = cover.spans(0, east_edge(&tall, 10.0));
        let hidden: f64 = spans.iter().filter(|s| s.hidden_to == 6.0).map(|s| s.t1 - s.t0).sum();
        assert!((hidden - 0.5).abs() < 0.03, "{spans:?}");
        assert!(spans.iter().any(|s| s.hidden_to == f64::NEG_INFINITY));
    }

    #[test]
    fn a_house_mapped_twice_is_built_once_but_a_tower_on_a_block_stays() {
        let (a, b) = (rect(0.0, 0.0, 10.0, 8.0), rect(0.05, 0.0, 10.0, 8.0));
        let tower = rect(2.0, 2.0, 5.0, 5.0);
        let cover = Cover::new(vec![
            Block { poly: &a, roof_y: 9.0 },
            Block { poly: &b, roof_y: 9.0 },
            Block { poly: &tower, roof_y: 20.0 },
        ]);
        assert!(!cover.is_duplicate(0));
        assert!(cover.is_duplicate(1));
        assert!(!cover.is_duplicate(2));
    }

    #[test]
    fn two_overlapping_houses_with_a_wall_in_one_plane_draw_it_once() {
        // Same height, one wall of each on x = 10, facing the same way.
        let (a, b) = (rect(0.0, 0.0, 10.0, 8.0), rect(6.0, 4.0, 10.0, 16.0));
        let cover = Cover::new(vec![
            Block { poly: &a, roof_y: 9.0 },
            Block { poly: &b, roof_y: 9.0 },
        ]);
        // Over the shared stretch z = 4..8 only the first one draws.
        let first = cover.spans(0, east_edge(&a, 10.0));
        assert!(first.iter().all(|s| s.hidden_to < 9.0), "{first:?}");
        let second = cover.spans(1, east_edge(&b, 10.0));
        assert!(second.iter().any(|s| s.hidden_to == 9.0), "{second:?}");
        assert!(second.iter().any(|s| s.hidden_to == f64::NEG_INFINITY), "{second:?}");
    }
}
