// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Road paint of the junctions, drawn from the plan rather than from the ways one by one: the
//! edge lines of the streets of a junction and round its islands (`edge_paint`), the hatching on
//! the ends of the islands, the give-way line and triangle where a minor road meets a bigger one
//! and the direction arrow of the one-way mouths.
//!
//! The paint is laid flat at height zero in `markings_*` meshes: the pass that clips every marking
//! to the carriageway also lifts it onto the surface. It never goes over paint that is already
//! there.

use std::collections::BTreeMap;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;

use super::edge_paint::edge_lines;
use super::islands::{fill, Island};
use super::plan::{PlanPoint, PlanWay, Shape, SurfacePlan};
use crate::roundabouts::{plan_rings, Ring};
use crate::mesh_gen::{give_way_rank, MeshData, Vertex, MARKING_FRESH_V0, MARKING_FRESH_V1};
use crate::square::Squared;
use crate::types::{MeshMaterial, SurfaceKind};

/// How far inside the asphalt the lines run: the ends of a give-way line stop there (m).
const KERB_INSET_M: f64 = super::edge_paint::INSET_M;
/// How close the paint already there is sampled, for the edge lines to keep away from it (m).
const SAMPLE_M: f64 = 0.4;
/// No give-way line within this distance of other transverse paint (m).
const MOUTH_TAKEN_M: f64 = 4.0;
/// Stripes of the hatching: width and period (m).
const HATCH_W_M: f64 = 0.5;
const HATCH_PERIOD_M: f64 = 1.6;
/// Longest walk along an arm to find where its mouth ends (m).
const MOUTH_REACH_M: f64 = 30.0;

type Cell = (i64, i64);

/// Points bucketed on a grid, to ask whether one is near.
pub(super) struct Near {
    cell: f64,
    cells: BTreeMap<Cell, Vec<PlanPoint>>,
}

impl Near {
    pub(super) fn new(cell: f64, points: impl IntoIterator<Item = PlanPoint>) -> Self {
        let mut near = Self {
            cell,
            cells: BTreeMap::new(),
        };
        for p in points {
            near.add(p);
        }
        near
    }

    fn key(&self, p: PlanPoint) -> Cell {
        (
            (p[0] / self.cell).floor() as i64,
            (p[1] / self.cell).floor() as i64,
        )
    }

    pub(super) fn add(&mut self, p: PlanPoint) {
        let key = self.key(p);
        self.cells.entry(key).or_default().push(p);
    }

    /// Whether a point lies within `r` (not above the cell) of `p`.
    pub(super) fn within(&self, p: PlanPoint, r: f64) -> bool {
        self.any(p, r, |_| true)
    }

    /// Whether a point within `r` of `p` passes `wanted`.
    pub(super) fn any(&self, p: PlanPoint, r: f64, wanted: impl Fn(PlanPoint) -> bool) -> bool {
        let (cx, cz) = self.key(p);
        (cx - 1..=cx + 1).any(|x| {
            (cz - 1..=cz + 1).any(|z| {
                self.cells.get(&(x, z)).is_some_and(|list| {
                    list.iter()
                        .any(|&q| {
                            (q[0] - p[0]).squared() + (q[1] - p[1]).squared() <= r * r && wanted(q)
                        })
                })
            })
        })
    }
}

/// An end of a way at a junction: the way, the point of it and the direction it leaves by.
#[derive(Debug, Clone, Copy)]
pub(super) struct Arm {
    pub(super) way: usize,
    pub(super) at: usize,
    pub(super) step: isize,
}

pub(super) struct Junction {
    pub(super) node: PlanPoint,
    pub(super) arms: Vec<Arm>,
}

fn rank(way: &PlanWay) -> u8 {
    if way.on_route {
        u8::MAX
    } else {
        give_way_rank(way.kind)
    }
}

/// Every point of the carriageways with the arms that leave it.
fn nodes(ways: &[PlanWay]) -> Vec<Junction> {
    let key = |p: PlanPoint| ((p[0] * 20.0).round() as i64, (p[1] * 20.0).round() as i64);
    let mut nodes: BTreeMap<Cell, Junction> = BTreeMap::new();
    for (w, way) in ways.iter().enumerate() {
        if way.footpath || way.points.len() < 2 {
            continue;
        }
        for (i, &p) in way.points.iter().enumerate() {
            let junction = nodes.entry(key(p)).or_insert_with(|| Junction {
                node: p,
                arms: Vec::new(),
            });
            if i > 0 {
                junction.arms.push(Arm {
                    way: w,
                    at: i,
                    step: -1,
                });
            }
            if i + 1 < way.points.len() {
                junction.arms.push(Arm {
                    way: w,
                    at: i,
                    step: 1,
                });
            }
        }
    }
    nodes.into_values().collect()
}

pub(super) struct Paint {
    meshes: BTreeMap<(i32, i32), MeshData>,
    cell: f64,
}

impl Paint {
    fn mesh(&mut self, p: PlanPoint) -> &mut MeshData {
        let key = (
            (p[0] / self.cell).floor() as i32,
            (p[1] / self.cell).floor() as i32,
        );
        self.meshes.entry(key).or_insert_with(|| {
            MeshData::new(
                format!("markings_junction_{}_{}", key.0, key.1),
                "markings",
                SurfaceKind::Road,
                MeshMaterial::Markings,
                false,
            )
        })
    }

    /// A quad of paint; `along` is the distance run at each of its two ends.
    pub(super) fn quad(&mut self, corners: [PlanPoint; 4], along: [f64; 2]) {
        let v = |p: PlanPoint, u: f64, v: f32| Vertex {
            pos: [p[0] as f32, 0.0, p[1] as f32],
            normal: [0.0, 1.0, 0.0],
            uv: [(u / 8.0) as f32, v],
        };
        let [a0, a1, b1, b0] = corners;
        self.mesh(a0).push_quad(
            v(a0, along[0], MARKING_FRESH_V0),
            v(a1, along[0], MARKING_FRESH_V1),
            v(b1, along[1], MARKING_FRESH_V1),
            v(b0, along[1], MARKING_FRESH_V0),
        );
    }

    fn strip(&mut self, a: PlanPoint, b: PlanPoint, width: f64, s: f64) {
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dz);
        if len < 1e-6 {
            return;
        }
        let n = [-dz / len * width * 0.5, dx / len * width * 0.5];
        self.quad(
            [
                [a[0] - n[0], a[1] - n[1]],
                [a[0] + n[0], a[1] + n[1]],
                [b[0] + n[0], b[1] + n[1]],
                [b[0] - n[0], b[1] - n[1]],
            ],
            [s, s + len],
        );
    }
}

pub(super) fn unpaved(material: MeshMaterial) -> bool {
    matches!(material, MeshMaterial::Gravel | MeshMaterial::Dirt)
}

/// Oblique stripes over each end the rounding of an island left in asphalt.
fn hatching(islands: &[Island], paint: &mut Paint) {
    for island in islands {
        for nose in &island.noses {
            let Some(outer) = nose.first() else { continue };
            // The axis of the nose: its two points furthest apart.
            let mut axis = (0.0, [1.0, 0.0]);
            for (i, a) in outer.iter().enumerate() {
                for b in &outer[i + 1..] {
                    let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
                    let d = dx.hypot(dz);
                    if d > axis.0 {
                        axis = (d, [dx / d, dz / d]);
                    }
                }
            }
            if axis.0 < 2.0 {
                continue;
            }
            let [ax, az] = axis.1;
            // Stripes at sixty degrees to the axis.
            let dir = [ax * 0.5 - az * 0.866, az * 0.5 + ax * 0.866];
            let normal = [-dir[1], dir[0]];
            let project = |p: &PlanPoint| p[0] * normal[0] + p[1] * normal[1];
            let along = |p: &PlanPoint| p[0] * dir[0] + p[1] * dir[1];
            let span = |f: &dyn Fn(&PlanPoint) -> f64| {
                outer.iter().map(f).fold(
                    (f64::INFINITY, f64::NEG_INFINITY),
                    |(lo, hi), v| (lo.min(v), hi.max(v)),
                )
            };
            let (lo, hi) = span(&project);
            let (from, to) = span(&along);
            let mut at = (lo / HATCH_PERIOD_M).floor() * HATCH_PERIOD_M;
            while at < hi {
                let corner = |u: f64, v: f64| {
                    [
                        dir[0] * u + normal[0] * v,
                        dir[1] * u + normal[1] * v,
                    ]
                };
                let stripe: Shape = vec![vec![
                    corner(from - 1.0, at),
                    corner(to + 1.0, at),
                    corner(to + 1.0, at + HATCH_W_M),
                    corner(from - 1.0, at + HATCH_W_M),
                ]];
                let cut = vec![stripe].overlay(
                    &vec![nose.clone()],
                    OverlayRule::Intersect,
                    FillRule::NonZero,
                );
                for piece in &cut {
                    let Some(ring) = piece.first() else { continue };
                    let points: Vec<[f64; 3]> = ring.iter().map(|p| [p[0], 0.0, p[1]]).collect();
                    let mesh = paint.mesh(ring[0]);
                    let first = mesh.vertices.len();
                    fill(mesh, &points, 0.0, 8.0);
                    for v in &mut mesh.vertices[first..] {
                        v.uv = [v.uv[0], (MARKING_FRESH_V0 + MARKING_FRESH_V1) * 0.5];
                    }
                }
                at += HATCH_PERIOD_M;
            }
        }
    }
}

/// Distance from `p` to the centreline of a way, less its half width.
fn clearance(way: &PlanWay, p: PlanPoint) -> f64 {
    let mut best = f64::INFINITY;
    for s in way.points.windows(2) {
        let (dx, dz) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
        let t = (((p[0] - s[0][0]) * dx + (p[1] - s[0][1]) * dz)
            / (dx.squared() + dz.squared()).max(1e-12))
        .clamp(0.0, 1.0);
        best = best.min((p[0] - s[0][0] - dx * t).hypot(p[1] - s[0][1] - dz * t));
    }
    best - way.carriageway_m * 0.5
}

/// The point `d` metres along an arm from its node, and the direction leaving the node there.
fn along_arm(way: &PlanWay, arm: Arm, d: f64) -> Option<(PlanPoint, [f64; 2])> {
    let mut i = arm.at;
    let mut rest = d;
    loop {
        let j = i.checked_add_signed(arm.step)?;
        let (a, b) = (way.points[i], *way.points.get(j)?);
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if len > 1e-6 && rest <= len {
            let dir = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
            return Some(([a[0] + dir[0] * rest, a[1] + dir[1] * rest], dir));
        }
        rest -= len;
        i = j;
    }
}

/// The inverted triangle painted before a give-way line: its point towards whoever arrives.
fn triangle(paint: &mut Paint, c: PlanPoint, forward: [f64; 2]) {
    let right = [-forward[1], forward[0]];
    let at = |f: f64, r: f64| {
        [
            c[0] + forward[0] * f + right[0] * r,
            c[1] + forward[1] * f + right[1] * r,
        ]
    };
    let (point, left, far) = (at(-1.8, 0.0), at(1.8, -0.75), at(1.8, 0.75));
    paint.strip(point, left, 0.22, 0.0);
    paint.strip(point, far, 0.22, 0.0);
    paint.strip(left, far, 0.45, 0.0);
}

/// A head of an arrow: from the middle of its base `from` to its point `to`.
fn head(paint: &mut Paint, from: PlanPoint, to: PlanPoint) {
    let (dx, dz) = (to[0] - from[0], to[1] - from[1]);
    let len = dx.hypot(dz).max(1e-9);
    let n = [-dz / len * 0.45, dx / len * 0.45];
    paint.quad(
        [
            [from[0] - n[0], from[1] - n[1]],
            [from[0] + n[0], from[1] + n[1]],
            to,
            to,
        ],
        [0.0, len],
    );
}

/// A direction arrow with a branch for every turn: left, straight on, right.
fn arrow(paint: &mut Paint, c: PlanPoint, forward: [f64; 2], ways_out: [bool; 3]) {
    let right = [-forward[1], forward[0]];
    let at = |f: f64, r: f64| {
        [
            c[0] + forward[0] * f + right[0] * r,
            c[1] + forward[1] * f + right[1] * r,
        ]
    };
    let [left, ahead, to_right] = ways_out;
    paint.strip(at(-2.5, 0.0), at(if ahead { 1.2 } else { 0.0 }, 0.0), 0.18, 0.0);
    if ahead {
        head(paint, at(1.2, 0.0), at(2.6, 0.0));
    }
    for (turn, side) in [(left, -1.0), (to_right, 1.0)] {
        if turn {
            paint.strip(at(-0.2, 0.0), at(0.5, 0.4 * side), 0.18, 0.0);
            head(paint, at(0.5, 0.25 * side), at(0.5, 1.15 * side));
        }
    }
}

/// Where the arrow of a mouth stands, metres from the node, and the narrowest lane with one.
const ARROW_AT_M: f64 = 12.0;
const ARROW_MIN_WIDTH_M: f64 = 2.8;
/// Two symbols closer than this would lie on one another (m).
const SYMBOL_GAP_M: f64 = 5.5;

/// The arrow of each one-way street that arrives at a junction, telling the ways out.
fn arrows(
    ways: &[PlanWay],
    junctions: &[&Junction],
    lines: &Near,
    symbols: &mut Near,
    paint: &mut Paint,
) {
    for junction in junctions {
        for &arm in &junction.arms {
            let way = &ways[arm.way];
            if !way.oneway || arm.step > 0 || way.on_route || way.carriageway_m < ARROW_MIN_WIDTH_M
            {
                continue;
            }
            let Some((c, out)) = along_arm(way, arm, ARROW_AT_M) else {
                continue;
            };
            if along_arm(way, arm, ARROW_AT_M + 6.0).is_none() || lines.within(c, 1.0) {
                continue;
            }
            let forward = [-out[0], -out[1]];
            let right = [-forward[1], forward[0]];
            let mut ways_out = [false; 3];
            for &other in &junction.arms {
                let o = &ways[other.way];
                if (other.way == arm.way && other.step == arm.step) || o.oneway && other.step < 0 {
                    continue;
                }
                let Some((_, dir)) = along_arm(o, other, 6.0).or_else(|| along_arm(o, other, 1.0))
                else {
                    continue;
                };
                let ahead = dir[0] * forward[0] + dir[1] * forward[1];
                let across = dir[0] * right[0] + dir[1] * right[1];
                let k = if ahead > 0.766 {
                    1
                } else if across > 0.3 {
                    2
                } else if across < -0.3 {
                    0
                } else {
                    continue;
                };
                ways_out[k] = true;
            }
            if ways_out.contains(&true) && !symbols.within(c, SYMBOL_GAP_M) {
                symbols.add(c);
                arrow(paint, c, forward, ways_out);
            }
        }
    }
}

/// The dashed give-way line across the lane that arrives by each minor arm of a junction.
fn give_way_lines(
    ways: &[PlanWay],
    junctions: &[&Junction],
    rings: &[Ring],
    taken: &mut Near,
    symbols: &mut Near,
    paint: &mut Paint,
) {
    for junction in junctions {
        let top = junction
            .arms
            .iter()
            .map(|a| rank(&ways[a.way]))
            .max()
            .unwrap_or(0);
        // Whoever enters a roundabout gives way, whatever the rank of the road.
        let ring = rings.iter().find(|r| {
            r.holds(junction.node, 1.5)
                && junction.arms.iter().any(|a| r.members.contains(&a.way))
        });
        for &arm in &junction.arms {
            let way = &ways[arm.way];
            let minor = match ring {
                Some(ring) => !ring.members.contains(&arm.way),
                None => rank(way) < top,
            };
            let paved = matches!(
                way.material,
                MeshMaterial::Asphalt | MeshMaterial::AsphaltTone(_) | MeshMaterial::AsphaltWorn
            );
            // A one-way road only arrives against the direction its points run from the node.
            let narrowest = if ring.is_some() { 3.0 } else { 4.5 };
            if !minor || !paved || way.carriageway_m < narrowest || way.oneway && arm.step > 0 {
                continue;
            }
            let others: Vec<&PlanWay> = junction
                .arms
                .iter()
                .filter(|a| match ring {
                    Some(ring) => ring.members.contains(&a.way),
                    None => rank(&ways[a.way]) > rank(way),
                })
                .map(|a| &ways[a.way])
                .collect();
            let width = way.carriageway_m - 2.0 * KERB_INSET_M;
            let (offset, span) = if way.oneway {
                (0.0, width)
            } else {
                (width * 0.25, width * 0.5)
            };
            let mut d = 1.0;
            while d <= MOUTH_REACH_M {
                let Some((p, out)) = along_arm(way, arm, d) else {
                    break;
                };
                // Right of the driver, who comes against `out`.
                let right = [out[1], -out[0]];
                let lane = |k: f64| {
                    [
                        p[0] + right[0] * (offset + k * span * 0.5),
                        p[1] + right[1] * (offset + k * span * 0.5),
                    ]
                };
                if [-1.0, 0.0, 1.0]
                    .iter()
                    .any(|&k| others.iter().any(|o| clearance(o, lane(k)) < 0.5))
                {
                    d += 0.5;
                    continue;
                }
                let centre = lane(0.0);
                if !taken.within(centre, MOUTH_TAKEN_M) {
                    let dashes = ((span + 0.5) / 1.0).floor().max(1.0) as usize;
                    let start = -(dashes as f64 - 0.5) * 0.5;
                    for i in 0..dashes {
                        let at = |m: f64| [centre[0] + right[0] * m, centre[1] + right[1] * m];
                        let from = start + i as f64;
                        paint.strip(at(from), at(from + 0.5), 0.4, from);
                    }
                    taken.add(centre);
                    // Right of the driver is `right`; the symbol goes before the line.
                    if span >= 2.0 {
                        if let Some((q, back)) = along_arm(way, arm, d + 4.5) {
                            let q = [q[0] + back[1] * offset, q[1] - back[0] * offset];
                            if along_arm(way, arm, d + 7.0).is_some()
                                && !taken.within(q, 2.5)
                                && !symbols.within(q, SYMBOL_GAP_M)
                            {
                                symbols.add(q);
                                triangle(paint, q, [-back[0], -back[1]]);
                            }
                        }
                    }
                }
                break;
            }
        }
    }
}

/// The paint of the junctions of `plan`, as meshes keyed by their tile. `existing` are the
/// triangles of the paint already laid.
pub fn junction_paint(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    islands: &[Island],
    existing: impl Iterator<Item = [PlanPoint; 3]>,
    cell_size_m: f64,
) -> Vec<((i32, i32), MeshData)> {
    let mut lines = Near::new(1.5, std::iter::empty());
    let mut corners = Vec::new();
    for t in existing {
        corners.extend_from_slice(&t);
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let pieces = ((b[0] - a[0]).hypot(b[1] - a[1]) / SAMPLE_M).ceil().max(1.0) as usize;
            for k in 0..pieces {
                let u = k as f64 / pieces as f64;
                lines.add([a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]);
            }
        }
    }
    let mut taken = Near::new(MOUTH_TAKEN_M, corners);
    let all = nodes(ways);
    let junctions: Vec<&Junction> = all.iter().filter(|j| j.arms.len() >= 3).collect();
    let rings = plan_rings(ways);
    // Lanes of a town have no edge lines: a junction is painted when a road of some rank is in
    // it, and a roundabout always.
    let main: Vec<&Junction> = junctions
        .iter()
        // A crossing of tracks has no paint at all.
        .filter(|j| j.arms.iter().any(|a| !unpaved(ways[a.way].material)))
        .copied()
        .filter(|j| {
            j.arms.iter().any(|a| {
                rings.iter().any(|r| r.members.contains(&a.way))
                    || ways[a.way].on_route
                    || give_way_rank(ways[a.way].kind)
                        >= give_way_rank(crate::types::HighwayKind::Tertiary)
            })
        })
        .collect();
    let mut paint = Paint {
        meshes: BTreeMap::new(),
        cell: cell_size_m,
    };
    let mut symbols = Near::new(SYMBOL_GAP_M, std::iter::empty());
    give_way_lines(ways, &junctions, &rings, &mut taken, &mut symbols, &mut paint);
    arrows(ways, &main, &lines, &mut symbols, &mut paint);
    // The edge lines keep away from the symbols just painted too.
    for mesh in paint.meshes.values() {
        for v in &mesh.vertices {
            lines.add([f64::from(v.pos[0]), f64::from(v.pos[2])]);
        }
    }
    edge_lines(plan, ways, &all, &main, islands, &lines, &mut paint);
    hatching(islands, &mut paint);
    paint.meshes.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::super::islands::cut_traffic_islands;
    use super::super::plan::{build_plan, PlanConfig};
    use super::*;
    use crate::types::HighwayKind;

    fn street(points: &[PlanPoint], kind: HighwayKind) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: vec![10.0; points.len()],
            footpath: false,
            kind,
            oneway: false,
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

    fn painted(meshes: &[((i32, i32), MeshData)]) -> Vec<PlanPoint> {
        meshes
            .iter()
            .flat_map(|(_, m)| m.vertices.iter())
            .map(|v| [f64::from(v.pos[0]), f64::from(v.pos[2])])
            .collect()
    }

    /// The triangles of some paint, as the pass over an existing scene gives them.
    fn triangles(meshes: &[((i32, i32), MeshData)]) -> Vec<[PlanPoint; 3]> {
        meshes
            .iter()
            .flat_map(|(_, m)| {
                m.indices.chunks(3).map(|t| {
                    [0, 1, 2].map(|k| {
                        let v = &m.vertices[t[k] as usize];
                        [f64::from(v.pos[0]), f64::from(v.pos[2])]
                    })
                })
            })
            .collect()
    }

    #[test]
    fn an_edge_line_runs_from_junction_to_junction_rounded_and_without_notches() {
        // A main road with a street that leaves it, 60 m long, to a second junction.
        let ways = [
            street(&[[-60.0, 0.0], [0.0, 0.0], [60.0, 0.0]], HighwayKind::Secondary),
            street(&[[0.0, 0.0], [0.0, 60.0]], HighwayKind::Residential),
            street(&[[-30.0, 60.0], [0.0, 60.0], [30.0, 60.0]], HighwayKind::Residential),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let paint = painted(&junction_paint(&plan, &ways, &[], std::iter::empty(), 500.0));
        // Both sides of the side street are lined all the way, far from the first junction.
        for side in [-2.69, 2.69] {
            for z in (15..50).step_by(2) {
                let z = f64::from(z);
                assert!(
                    paint.iter().any(|p| (p[0] - side).abs() < 0.12 && (p[1] - z).abs() < 1.0),
                    "no line at {side} {z}"
                );
            }
        }
    }

    #[test]
    fn the_minor_road_of_a_t_gets_a_give_way_line_on_its_own_lane_outside_the_main_road() {
        let ways = [
            street(
                &[[-60.0, 0.0], [0.0, 0.0], [60.0, 0.0]],
                HighwayKind::Secondary,
            ),
            street(&[[0.0, 0.0], [0.0, 60.0]], HighwayKind::Residential),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let paint = painted(&junction_paint(&plan, &ways, &[], std::iter::empty(), 100.0));
        // Across the lane of whoever comes towards the junction: heading to -z, right is +x.
        let line: Vec<_> = paint
            .iter()
            .filter(|p| p[1] > 3.0 && p[1] < 6.0 && p[0].abs() < 2.0)
            .collect();
        assert!(!line.is_empty(), "no line at the mouth");
        assert!(line.iter().all(|p| p[0] >= -0.3), "{line:?}");
        // The main road gets none.
        assert!(!paint.iter().any(|p| p[0].abs() > 3.0 && p[0].abs() < 8.0 && p[1].abs() < 2.0));
        // Before the line, the triangle: its point towards the driver, who comes from +z.
        assert!(paint.iter().any(|p| p[1] > 9.0 && p[1] < 14.0 && (p[0] - 1.35).abs() < 0.2));
    }

    #[test]
    fn a_track_leaving_a_road_has_no_line_along_its_edges() {
        let road = street(&[[-60.0, 0.0], [0.0, 0.0], [60.0, 0.0]], HighwayKind::Secondary);
        let mut track = street(&[[0.0, 0.0], [0.0, 60.0]], HighwayKind::Track);
        track.material = MeshMaterial::Dirt;
        let ways = [road, track];
        let plan = build_plan(&ways, &PlanConfig::default());
        let meshes = junction_paint(&plan, &ways, &[], std::iter::empty(), 200.0);
        assert!(painted(&meshes).iter().all(|p| p[1] < 6.0), "paint up the track");
    }

    #[test]
    fn a_fork_is_hatched_and_its_kerbs_are_lined_and_paint_is_not_doubled() {
        let ways = [
            street(
                &[[-40.0, 0.0], [0.0, 0.0], [50.0, 0.0], [90.0, 0.0]],
                HighwayKind::Secondary,
            ),
            street(
                &[[0.0, 0.0], [25.0, 22.0], [50.0, 0.0]],
                HighwayKind::Secondary,
            ),
        ];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let islands = cut_traffic_islands(&mut plan, &ways, &[]);
        let meshes = junction_paint(&plan, &ways, &islands, std::iter::empty(), 100.0);
        let fresh = painted(&meshes);
        let below = fresh
            .iter()
            .filter(|p| (p[1] + 2.69).abs() < 0.1 && p[0] > 10.0 && p[0] < 40.0)
            .count();
        assert!(below > 0, "no line along the far kerb");
        let again = painted(&junction_paint(
            &plan,
            &ways,
            &islands,
            triangles(&meshes).into_iter(),
            100.0,
        ));
        assert!(again.len() < fresh.len() / 2);
    }
}
