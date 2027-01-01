// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Step 3 of the surface core: the height of every vertex of the ground mesh.
//!
//! Each vertex gets exactly one height, so the mesh cannot crack: a border between road and
//! verge, or between verge and ground, is a row of shared vertices, not two edges that have to
//! be made to agree. What a vertex touches decides its height:
//!
//! - **paved** (carriageway or shoulder): the solved road profile. In a junction several ways
//!   are near; their profiles are blended, weighted by how close each carriageway is. The
//!   profiles meet at the shared junction node, so the blend is smooth.
//! - **verge only**: a straight talud from the road edge down (or up) to the ground, by how far
//!   across the verge the vertex lies.
//! - **anything else** (open ground, footpaths): the ground itself.

use std::collections::{HashMap, HashSet};

use super::mesh::PlanMesh;
use super::plan::{PlanPoint, PlanWay, SurfaceClass, SurfacePlan};
use crate::square::Squared;
use crate::cross_section::{
    carriageway_offset, ditch_depth_for_section, ditch_offset, peralte_rad, smooth_peralte,
    DITCH_HALF_M, DITCH_LIP_M, MAX_PERALTE_GRAD_RAD_PER_M,
};
use crate::paved_areas::PavedAreaPlan;
use crate::types::TerrainSampler;

/// Tuning of the heights.
#[derive(Debug, Clone, PartialEq)]
pub struct HeightConfig {
    /// A paved vertex blends the profiles of the ways whose paved edge is closer than this.
    /// It covers the kerb fillets of a junction, which lie outside every single way.
    pub junction_reach_m: f64,
    /// Steepest climb, in height per metre outwards, that the ground is given over the edge of
    /// a pavement or a carriageway: the cut slope. Nearer than [`SIDE_HOLD_M`] to the edge the
    /// ground may not climb at all, and further out it climbs at most at this rate, which is
    /// what a cutting beside a street stands at.
    pub side_cut_slope: f64,
    /// Depth of the ditch that drains the verge of the ground mesh (m). It is cut in the flat
    /// ground and in a cutting, where the water has to leave the asphalt, and not on a fill,
    /// where it runs down the embankment instead.
    pub ditch_depth_m: f64,
    /// Steepest fall, in height per metre outwards, of the embankment that carries a road above
    /// the ground it crosses: the fill slope, the same 3H:2V the verge model fills at.
    pub fill_slope: f64,
    /// Width of the level verge, at the road's own level, before the fill slope starts (m).
    ///
    /// A road on an embankment has a level strip past the shoulder before the ground falls away:
    /// the water leaves the asphalt there, a plate or a post stands there, and the face of the
    /// fill starts behind it. Without it the edge of the shoulder is the top of the slope, and
    /// everything that stands beside the road stands on the face of a metre-high bank.
    pub fill_berm_m: f64,
}

impl Default for HeightConfig {
    fn default() -> Self {
        Self {
            junction_reach_m: 6.0,
            side_cut_slope: 1.0,
            ditch_depth_m: 0.42,
            fill_slope: 2.0 / 3.0,
            fill_berm_m: 1.5,
        }
    }
}

/// Steepest climb, in height per metre outwards, the ground beside a street's paving is given:
/// the cut slope. Nearer than [`SIDE_HOLD_M`] to the edge the ground may not climb at all, and
/// further out it climbs at most at this rate, which is what a cutting beside a street stands at.
pub const SIDE_CUT_SLOPE: f64 = 1.0;

/// Metres out from a paved edge over which the ground is held at or below the edge: a street's
/// pavement or asphalt has the ground at its own edge height, not climbing over it.
pub const SIDE_HOLD_M: f64 = 1.0;

/// Shortest talud that is left behind the ditch of a verge, in metres. Below it the slope is
/// steeper than a real cut, and the verge keeps its plain talud instead of a ditch.
pub const MIN_TALUD_M: f64 = 1.5;

/// Distance from the paved edge to the far lip of the ditch, in metres.
pub const DITCH_ROOM_M: f64 = DITCH_LIP_M + 2.0 * DITCH_HALF_M;

/// How far out from its paving a road without a pavement takes the ground back at the cut slope
/// before the hill is left to itself, in metres.
///
/// Past its pavement a street leaves the hill to the façades that hold it. A road in the open has
/// nothing to hold it: the ground beside it is a cutting, which runs at [`HeightConfig::
/// side_cut_slope`] until it meets the natural ground, as the verge of an open road already does.
/// This is the width past which a cut that has still not met the hill is left as it stands.
pub const SIDE_CUT_REACH_M: f64 = 24.0;

/// Metres before the end of [`SIDE_CUT_REACH_M`] over which the cut eases back into the natural
/// ground.
///
/// A hillside steeper than the cut slope climbs faster than the ground the cut takes back, so a
/// deep cutting reaches the end of its reach with the hill still standing metres over it. Ending
/// the cut there would leave a wall of raw hillside over the face: a step no car climbs and that
/// reads as a scar across the slope. Over these last metres the ground the cut holds climbs back
/// to the hill it never met, and past the reach it is the hill again. Twelve metres is what takes
/// the few metres a real cutting is left with at its crest back up at a bank of about 1,5:1.
pub const SIDE_CUT_MEET_M: f64 = 12.0;


/// A longitudinal foot of a point onto a chained road polyline.
#[derive(Debug, Clone, Copy)]
pub(super) struct Foot {
    pub(super) way: usize,
    pub(super) distance: f64,
    /// Road height at the foot, or `None` when the way has no solved profile.
    pub(super) height: Option<f64>,
    /// Signed distance from the centreline, positive towards `perp()` of the tangent (the right
    /// of the direction of travel), as the cross-section expects it.
    pub(super) lat: f64,
    /// Superelevation at the foot (rad).
    bank: f64,
    /// Verge width at the foot.
    verge: f64,
    /// Distance past an open end of the chain when the point projects outside all miter slabs.
    pub(super) ext: f64,
}

/// A continuous chain of compatible `PlanWay` segments sharing one cross-section class.
struct Chain {
    rep_way: usize,
    closed: bool,
    points: Vec<PlanPoint>,
    heights: Vec<f64>,
    verges: Vec<f64>,
    banks: Vec<f64>,
    dirs: Vec<[f64; 2]>,
    lens: Vec<f64>,
    cum_s: Vec<f64>,
    /// Whether the chain is part of the route being driven.
    route: bool,
}

/// Length of an end of a chain its grade is read over (m).
const END_GRADE_M: f64 = 5.0;

impl Chain {
    /// Climb per metre going outwards past one end of the chain (its start when `at_start`), read
    /// over its last [`END_GRADE_M`]. Zero without a profile.
    fn end_grade(&self, at_start: bool) -> f64 {
        if self.heights.len() != self.points.len() {
            return 0.0;
        }
        let total = *self.cum_s.last().unwrap_or(&0.0);
        let span = total.min(END_GRADE_M);
        if span < 1e-6 {
            return 0.0;
        }
        let at = if at_start { span } else { total - span };
        let i = self.cum_s.partition_point(|&s| s <= at).clamp(1, self.points.len() - 1) - 1;
        let t = ((at - self.cum_s[i]) / self.lens[i]).clamp(0.0, 1.0);
        let inside = self.heights[i] + (self.heights[i + 1] - self.heights[i]) * t;
        let end = self.heights[if at_start { 0 } else { self.heights.len() - 1 }];
        (end - inside) / span
    }
}

/// Road chains bucketed by grid cell, to find the ways near a point quickly.
pub(super) struct WayIndex {
    chains: Vec<Chain>,
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<(usize, usize)>>,
}

/// Quantised node key (1 mm) for stitching ways that share a vertex.
fn node_key(p: PlanPoint) -> (i64, i64) {
    ((p[0] * 1000.0).round() as i64, (p[1] * 1000.0).round() as i64)
}

/// Unit tangent pointing away from the chosen endpoint into `pts`.
fn endpoint_out_dir(pts: &[PlanPoint], at_end: bool) -> Option<[f64; 2]> {
    if at_end {
        let p0 = *pts.last()?;
        for &p in pts.iter().rev().skip(1) {
            let dx = p[0] - p0[0];
            let dz = p[1] - p0[1];
            let len = (dx * dx + dz * dz).sqrt();
            if len >= 1e-4 {
                return Some([dx / len, dz / len]);
            }
        }
    } else {
        let p0 = *pts.first()?;
        for &p in pts.iter().skip(1) {
            let dx = p[0] - p0[0];
            let dz = p[1] - p0[1];
            let len = (dx * dx + dz * dz).sqrt();
            if len >= 1e-4 {
                return Some([dx / len, dz / len]);
            }
        }
    }
    None
}

/// Whether two ways can form one continuous polyline across a shared endpoint.
fn ways_compatible(a: &PlanWay, at_end_a: bool, b: &PlanWay, at_end_b: bool) -> bool {
    let same_sidewalk = (a.sidewalk_m[0] - b.sidewalk_m[0]).abs() < 1e-3
        && (a.sidewalk_m[1] - b.sidewalk_m[1]).abs() < 1e-3;
    let same_parking = (a.parking_m[0] - b.parking_m[0]).abs() < 1e-3
        && (a.parking_m[1] - b.parking_m[1]).abs() < 1e-3;
    let symmetric = (a.sidewalk_m[0] - a.sidewalk_m[1]).abs() < 1e-3
        && (a.parking_m[0] - a.parking_m[1]).abs() < 1e-3;
    let reversible = at_end_a != at_end_b || symmetric;
    let same_heights = (a.heights.len() == a.points.len()) == (b.heights.len() == b.points.len());
    a.on_route == b.on_route
        && a.oneway == b.oneway
        && (!a.oneway || at_end_a != at_end_b)
        && a.bridge == b.bridge
        && a.kind == b.kind
        && (a.carriageway_m - b.carriageway_m).abs() < 1e-3
        && (a.shoulder_m - b.shoulder_m).abs() < 1e-3
        && same_sidewalk
        && same_parking
        && reversible
        && same_heights
}

/// Superelevation the deflection of a corner asks for, at the point between its two arms (rad).
fn corner_peralte(prev: PlanPoint, cur: PlanPoint, next: PlanPoint, kind: crate::types::HighwayKind) -> f64 {
    let v1 = [cur[0] - prev[0], cur[1] - prev[1]];
    let v2 = [next[0] - cur[0], next[1] - cur[1]];
    let l1 = (v1[0] * v1[0] + v1[1] * v1[1]).sqrt();
    let l2 = (v2[0] * v2[0] + v2[1] * v2[1]).sqrt();
    if l1 < 1e-4 || l2 < 1e-4 {
        return 0.0;
    }
    let cross = v1[0] * v2[1] - v1[1] * v2[0];
    let dot = v1[0] * v2[0] + v1[1] * v2[1];
    peralte_rad(cross.atan2(dot) / (0.5 * (l1 + l2)), kind)
}

/// Superelevation at each point of a chained way (wrapping ends when closed), with the table
/// and transition limit the old road meshes used (Norma 3.1-IC).
pub(crate) fn chain_banks(points: &[PlanPoint], kind: crate::types::HighwayKind, closed: bool) -> Vec<f64> {
    let n = points.len();
    if n < 2 {
        return vec![0.0; n];
    }
    let seg_count = n - 1;
    let corner_raw = |prev: PlanPoint, cur: PlanPoint, next: PlanPoint| -> f64 {
        corner_peralte(prev, cur, next, kind)
    };
    if closed && seg_count >= 3 {
        // Duplicate one wrap window on each side so the closing vertex smooths identically.
        let pad = seg_count.min(16);
        let total = seg_count + 2 * pad;
        let ring_pt = |idx: isize| points[idx.rem_euclid(seg_count as isize) as usize];
        let raw: Vec<f64> = (0..total)
            .map(|k| {
                let idx = k as isize - pad as isize;
                corner_raw(ring_pt(idx - 1), ring_pt(idx), ring_pt(idx + 1))
            })
            .collect();
        let mut dists = vec![0.0; total];
        for k in 1..total {
            let a = ring_pt(k as isize - 1 - pad as isize);
            let b = ring_pt(k as isize - pad as isize);
            dists[k] = dists[k - 1] + ((b[0] - a[0]).squared() + (b[1] - a[1]).squared()).sqrt();
        }
        let smoothed = smooth_peralte(&raw, &dists, MAX_PERALTE_GRAD_RAD_PER_M);
        let mut out: Vec<f64> = smoothed[pad..pad + seg_count].to_vec();
        out.push(out[0]);
        return out;
    }

    let mut distances = vec![0.0; n];
    for i in 1..n {
        distances[i] = distances[i - 1]
            + ((points[i][0] - points[i - 1][0]).squared() + (points[i][1] - points[i - 1][1]).squared()).sqrt();
    }
    let raw: Vec<f64> = (0..n)
        .map(|i| {
            if i == 0 || i + 1 == n {
                0.0
            } else {
                corner_raw(points[i - 1], points[i], points[i + 1])
            }
        })
        .collect();
    smooth_peralte(&raw, &distances, MAX_PERALTE_GRAD_RAD_PER_M)
}

/// Builds a `Chain` with deduplicated vertices, segment directions, miter tangents, and banks.
fn finalize_chain(
    rep_way: usize,
    way: &PlanWay,
    closed: bool,
    raw_pts: Vec<PlanPoint>,
    raw_heights: Vec<f64>,
    raw_verges: Vec<f64>,
) -> Option<Chain> {
    let has_heights = !raw_heights.is_empty();
    let mut points: Vec<PlanPoint> = Vec::with_capacity(raw_pts.len());
    let mut heights: Vec<f64> = if has_heights { Vec::with_capacity(raw_pts.len()) } else { Vec::new() };
    let mut verges: Vec<f64> = Vec::with_capacity(raw_pts.len());
    for i in 0..raw_pts.len() {
        if let Some(&prev) = points.last() {
            let d = ((raw_pts[i][0] - prev[0]).squared() + (raw_pts[i][1] - prev[1]).squared()).sqrt();
            if d < 1e-4 {
                continue;
            }
        }
        points.push(raw_pts[i]);
        if has_heights {
            heights.push(raw_heights[i]);
        }
        verges.push(raw_verges[i]);
    }
    if closed && points.len() >= 3 {
        let first = points[0];
        let last = *points.last().unwrap();
        let d = ((first[0] - last[0]).squared() + (first[1] - last[1]).squared()).sqrt();
        if d >= 1e-4 {
            points.push(first);
            if has_heights {
                heights.push(heights[0]);
            }
            verges.push(verges[0]);
        } else {
            let last_idx = points.len() - 1;
            points[last_idx] = first;
            if has_heights {
                heights[last_idx] = heights[0];
            }
            verges[last_idx] = verges[0];
        }
    }
    if points.len() < 2 {
        return None;
    }
    let m = points.len() - 1;
    let mut dirs = Vec::with_capacity(m);
    let mut lens = Vec::with_capacity(m);
    let mut cum_s = Vec::with_capacity(points.len());
    cum_s.push(0.0);
    for s in 0..m {
        let dx = points[s + 1][0] - points[s][0];
        let dz = points[s + 1][1] - points[s][1];
        let len = (dx * dx + dz * dz).sqrt().max(1e-9);
        dirs.push([dx / len, dz / len]);
        lens.push(len);
        cum_s.push(cum_s[s] + len);
    }
    let banks = chain_banks(&points, way.kind, closed);
    Some(Chain {
        rep_way,
        closed,
        points,
        heights,
        verges,
        banks,
        dirs,
        lens,
        cum_s,
        route: way.on_route,
    })
}

/// Least alignment (cosine of the deflection) at which two route ways are still chained through
/// a node: the route keeps its chain through turns of up to 90 degrees.
const ROUTE_TURN_MIN_ALIGN: f64 = 0.0;

/// Stitches compatible `PlanWay`s that meet smoothly end-to-end across split nodes.
fn build_chains(ways: &[PlanWay]) -> Vec<Chain> {
    type End = (usize, bool); // (way_index, at_end)
    type NodeKey = (i64, i64);
    type NodeEnd = (End, [f64; 2]);
    let mut by_node: HashMap<NodeKey, Vec<NodeEnd>> = HashMap::new();
    let mut eligible = vec![false; ways.len()];
    for (w, way) in ways.iter().enumerate() {
        if way.footpath || way.points.len() < 2 {
            continue;
        }
        eligible[w] = true;
        for at_end in [false, true] {
            if let Some(dir) = endpoint_out_dir(&way.points, at_end) {
                let pt = if at_end { *way.points.last().unwrap() } else { way.points[0] };
                by_node.entry(node_key(pt)).or_default().push(((w, at_end), dir));
            }
        }
    }

    // Mutual best-alignment pairing at each node.
    let mut best_for: HashMap<End, End> = HashMap::new();
    for ends in by_node.values() {
        if ends.len() < 2 {
            continue;
        }
        for &(e1, d1) in ends {
            // The route carries on through the node with the route, even where it turns into a
            // side street: chained with the straight-on arm instead, its profile would be blended
            // with that arm's across the junction and lose the route's say there (a crest where
            // the route turns off a road that climbs on).
            let mut best: Option<(bool, f64, End)> = None;
            for &(e2, d2) in ends {
                if e1.0 == e2.0 || !ways_compatible(&ways[e1.0], e1.1, &ways[e2.0], e2.1) {
                    continue;
                }
                let align = -(d1[0] * d2[0] + d1[1] * d2[1]);
                let route = ways[e1.0].on_route && ways[e2.0].on_route;
                if align <= if route { ROUTE_TURN_MIN_ALIGN } else { 0.5 } {
                    continue;
                }
                if best.is_none_or(|(b_route, b_align, b_e)| {
                    (route && !b_route)
                        || (route == b_route
                            && (align > b_align + 1e-12
                                || ((align - b_align).abs() <= 1e-12 && e2 < b_e)))
                }) {
                    best = Some((route, align, e2));
                }
            }
            let best = best.map(|(_, align, e)| (align, e));
            if let Some((_, partner)) = best {
                best_for.insert(e1, partner);
            }
        }
    }
    let mut links: HashMap<End, End> = HashMap::new();
    for (&e1, &e2) in &best_for {
        if best_for.get(&e2) == Some(&e1) {
            links.insert(e1, e2);
        }
    }

    let mut visited = vec![false; ways.len()];
    let mut chains = Vec::new();
    let trace_from = |start_w: usize,
                      start_reversed: bool,
                      visited: &mut [bool]| -> Option<Chain> {
        let mut pts = Vec::new();
        let mut hts = Vec::new();
        let mut vgs = Vec::new();
        let mut cur = (start_w, start_reversed);
        let mut closed = false;
        let has_h = ways[start_w].heights.len() == ways[start_w].points.len();
        loop {
            let (w, rev) = cur;
            if visited[w] {
                closed = w == start_w && rev == start_reversed && pts.len() >= 3;
                break;
            }
            visited[w] = true;
            let way = &ways[w];
            let range: Box<dyn Iterator<Item = usize>> = if rev {
                Box::new((0..way.points.len()).rev())
            } else {
                Box::new(0..way.points.len())
            };
            for idx in range {
                pts.push(way.points[idx]);
                if has_h {
                    hts.push(way.heights[idx]);
                }
                vgs.push(way.verge_at(idx));
            }
            let exit_end: End = (w, !rev);
            let Some(&next_entry) = links.get(&exit_end) else {
                break;
            };
            cur = (next_entry.0, next_entry.1);
        }
        finalize_chain(start_w, &ways[start_w], closed, pts, hts, vgs)
    };

    // Trace open chains from an unlinked entry end first, then remaining closed loops.
    for w in 0..ways.len() {
        if !eligible[w] || visited[w] {
            continue;
        }
        if !links.contains_key(&(w, false)) {
            if let Some(c) = trace_from(w, false, &mut visited) {
                chains.push(c);
            }
        } else if !links.contains_key(&(w, true)) && !ways[w].oneway {
            if let Some(c) = trace_from(w, true, &mut visited) {
                chains.push(c);
            }
        }
    }
    for w in 0..ways.len() {
        if !eligible[w] || visited[w] {
            continue;
        }
        if let Some(c) = trace_from(w, false, &mut visited) {
            chains.push(c);
        }
    }
    // The route carries one bank through the nodes of its own ways, and so does every way that
    // shares one of those nodes: two sections that meet a node with banks of their own tilt the
    // surface across the rows of the two chains between them, which the mesh draws as a step under
    // one wheel at the mouth of every street of the stage.
    let line = route_bank_line(ways);
    if !line.is_empty() {
        let mut nodes: HashSet<(i64, i64)> = HashSet::new();
        for way in ways {
            if let Some(first) = way.points.first() {
                nodes.insert(node_key(*first));
            }
            if let Some(last) = way.points.last() {
                nodes.insert(node_key(*last));
            }
        }
        for chain in chains.iter_mut() {
            let mut pinned = vec![false; chain.banks.len()];
            let mut held = false;
            for (i, p) in chain.points.iter().enumerate() {
                let key = node_key(*p);
                if !nodes.contains(&key) {
                    continue;
                }
                if let Some(&(bank, along)) = line.get(&key) {
                    // The bank is signed by the sense it was read in. A chain that runs the
                    // other way carries the same tilt of the road with the sign turned.
                    let t = tangent_at(&chain.points, i);
                    // Only the ways of the route have a sense to agree with; a street that
                    // crosses it takes the value as it is.
                    let against = t[0] * along[0] + t[1] * along[1] < 0.0;
                    chain.banks[i] = if ways[chain.rep_way].on_route && against {
                        -bank
                    } else {
                        bank
                    };
                    pinned[i] = true;
                    held = true;
                }
            }
            if held {
                settle_bank_rate(&mut chain.banks, &chain.cum_s, &pinned);
            }
        }
    }
    chains
}

/// Brings the bank of a chain back within the rate of a transition, moving the sections that are
/// not pinned and holding the ones that are: the node of the route keeps the bank the line gives it
/// and the metres around it carry it away.
fn settle_bank_rate(banks: &mut [f64], cum_s: &[f64], pinned: &[bool]) {
    for _ in 0..4 {
        for i in 1..banks.len() {
            let step = MAX_PERALTE_GRAD_RAD_PER_M * (cum_s[i] - cum_s[i - 1]).max(0.1);
            if !pinned[i] {
                banks[i] = banks[i].clamp(banks[i - 1] - step, banks[i - 1] + step);
            }
        }
        for i in (0..banks.len() - 1).rev() {
            let step = MAX_PERALTE_GRAD_RAD_PER_M * (cum_s[i + 1] - cum_s[i]).max(0.1);
            if !pinned[i] {
                banks[i] = banks[i].clamp(banks[i + 1] - step, banks[i + 1] + step);
            }
        }
    }
}

/// The bank the route carries at every point of its own ways, read once along the whole line.
///
/// The bank of a way is read over its own polyline, so where the plan splits the route in two — at
/// a change of width, of surface or of kind — each half loses the other's say in the node between
/// them: one ends the turn there and the other begins it, and the car finds a twist at a single
/// station where the two sections meet. The route is one road though. Its bank is read once along
/// the line, with the corner of every node where it belongs, and each way takes back the value of
/// its own points: one bank at the node from both sides, and the rate of a real transition
/// (Norma 3.1-IC) over the whole of it.
fn route_bank_line(ways: &[PlanWay]) -> HashMap<(i64, i64), (f64, [f64; 2])> {
    type End = (usize, bool); // (way index, entered at its end)
    let on_route =
        |w: usize| !ways[w].footpath && ways[w].on_route && ways[w].points.len() >= 2;
    let mut ends_at: HashMap<(i64, i64), Vec<(End, [f64; 2])>> = HashMap::new();
    for w in 0..ways.len() {
        if !on_route(w) {
            continue;
        }
        for at_end in [false, true] {
            if let Some(dir) = endpoint_out_dir(&ways[w].points, at_end) {
                let pt = if at_end { *ways[w].points.last().unwrap() } else { ways[w].points[0] };
                ends_at.entry(node_key(pt)).or_default().push(((w, at_end), dir));
            }
        }
    }
    // The mutual best alignment at each node: the two ends of the route that carry on into each
    // other, which is the rule the chains themselves follow.
    let mut best_for: HashMap<End, End> = HashMap::new();
    for ends in ends_at.values() {
        for &(e1, d1) in ends {
            let mut best: Option<(f64, End)> = None;
            for &(e2, d2) in ends {
                if e2.0 == e1.0 {
                    continue;
                }
                let align = -(d1[0] * d2[0] + d1[1] * d2[1]);
                if align <= ROUTE_TURN_MIN_ALIGN {
                    continue;
                }
                if best.is_none_or(|(b, be)| {
                    align > b + 1e-12 || ((align - b).abs() <= 1e-12 && e2 < be)
                }) {
                    best = Some((align, e2));
                }
            }
            if let Some((_, e2)) = best {
                best_for.insert(e1, e2);
            }
        }
    }
    let mut link: HashMap<End, End> = HashMap::new();
    let mut back: HashMap<End, End> = HashMap::new();
    for (&e1, &e2) in &best_for {
        if best_for.get(&e2) == Some(&e1) {
            link.insert(e1, e2);
            back.insert(e2, e1);
        }
    }
    let mut seen = vec![false; ways.len()];
    let mut out: HashMap<(i64, i64), (f64, [f64; 2])> = HashMap::new();
    for w in 0..ways.len() {
        if !on_route(w) || seen[w] {
            continue;
        }
        // Back to the head of the line, then forward to its end.
        let mut head: End = (w, false);
        for _ in 0..ways.len() {
            let Some(&(prev, exit)) = back.get(&head) else {
                break;
            };
            // `back` gives the end the previous way is left by: it is entered by the other one.
            // Taken as the entry, the walk turned round and cut the line where it stopped, with
            // the bank brought to zero on both sides of the cut.
            if prev == w || seen[prev] {
                break;
            }
            head = (prev, !exit);
        }
        let mut line: Vec<PlanPoint> = Vec::new();
        let mut kinds: Vec<crate::types::HighwayKind> = Vec::new();
        let mut cur = head;
        for _ in 0..=ways.len() {
            if seen[cur.0] {
                break;
            }
            seen[cur.0] = true;
            let way = &ways[cur.0];
            let range: Vec<usize> = if cur.1 {
                (0..way.points.len()).rev().collect()
            } else {
                (0..way.points.len()).collect()
            };
            for idx in range {
                let p = way.points[idx];
                if line.last().is_some_and(|q: &PlanPoint| {
                    (q[0] - p[0]).abs() < 1e-4 && (q[1] - p[1]).abs() < 1e-4
                }) {
                    continue;
                }
                line.push(p);
                kinds.push(way.kind);
            }
            let Some(&next) = link.get(&(cur.0, !cur.1)) else {
                break;
            };
            cur = next;
        }
        let m = line.len();
        if m < 2 {
            continue;
        }
        let mut dists = vec![0.0; m];
        for i in 1..m {
            let (dx, dz) = (line[i][0] - line[i - 1][0], line[i][1] - line[i - 1][1]);
            dists[i] = dists[i - 1] + (dx * dx + dz * dz).sqrt();
        }
        let raw: Vec<f64> = (0..m)
            .map(|i| {
                if i == 0 || i + 1 == m {
                    0.0
                } else {
                    corner_peralte(line[i - 1], line[i], line[i + 1], kinds[i])
                }
            })
            .collect();
        let banks = smooth_peralte(&raw, &dists, MAX_PERALTE_GRAD_RAD_PER_M);
        for (i, p) in line.iter().enumerate() {
            out.insert(node_key(*p), (banks[i], tangent_at(&line, i)));
        }
    }
    out
}

/// Direction of the polyline at point `i`, from its neighbour behind to its neighbour ahead.
fn tangent_at(points: &[PlanPoint], i: usize) -> [f64; 2] {
    let a = points[i.saturating_sub(1)];
    let b = points[(i + 1).min(points.len() - 1)];
    [b[0] - a[0], b[1] - a[1]]
}

impl WayIndex {
    pub(super) fn new(ways: &[PlanWay], reach: f64) -> Self {
        let cell = 16.0;
        let key = |v: f64| (v / cell).floor() as i64;
        let chains = build_chains(ways);
        let mut buckets: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
        for (c_idx, chain) in chains.iter().enumerate() {
            let way = &ways[chain.rep_way];
            let widest = chain.verges.iter().copied().fold(way.verge_m, f64::max);
            let pad = paved_half(way) + widest + reach;
            for s in 0..chain.points.len().saturating_sub(1) {
                let (a, b) = (chain.points[s], chain.points[s + 1]);
                for cx in key(a[0].min(b[0]) - pad)..=key(a[0].max(b[0]) + pad) {
                    for cz in key(a[1].min(b[1]) - pad)..=key(a[1].max(b[1]) + pad) {
                        buckets.entry((cx, cz)).or_default().push((c_idx, s));
                    }
                }
            }
        }
        Self {
            chains,
            cell,
            buckets,
        }
    }

    /// Nearest foot of every nearby road chain to `p`, in way order.
    ///
    /// Samples each chain with a radial-arc kernel around `d_min` so tight inner bends and
    /// sharp vertical kinks smooth out while straight grades and unchained endpoints remain exact.
    pub(super) fn feet(&self, p: PlanPoint) -> Vec<Foot> {
        const SIGMA_R: f64 = 6.0;
        let key = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let Some(segments) = self.buckets.get(&key) else {
            return Vec::new();
        };

        // `segments` is grouped in ascending `(c_idx, s)` order.
        let mut out = Vec::new();
        let mut idx = 0;
        while idx < segments.len() {
            let c_idx = segments[idx].0;
            let seg_start = idx;
            while idx < segments.len() && segments[idx].0 == c_idx {
                idx += 1;
            }
            let seg_slice = &segments[seg_start..idx];
            let chain = &self.chains[c_idx];
            let m = chain.dirs.len();
            let has_h = chain.heights.len() == chain.points.len();

            let mut d_min = f64::INFINITY;
            let mut best_euclid: Option<(usize, f64, f64)> = None;
            for &(_, s) in seg_slice {
                let a = chain.points[s];
                let len = chain.lens[s];
                let dir = chain.dirs[s];
                let (vx, vz) = (p[0] - a[0], p[1] - a[1]);
                let t_euclid = ((vx * dir[0] + vz * dir[1]) / len).clamp(0.0, 1.0);
                let ox = vx - dir[0] * len * t_euclid;
                let oz = vz - dir[1] * len * t_euclid;
                let d_seg = (ox * ox + oz * oz).sqrt();
                // perp() of tangent (dx, dz) is (-dz, dx).
                let lat_seg = vx * -dir[1] + vz * dir[0];
                if d_seg < d_min {
                    d_min = d_seg;
                    best_euclid = Some((s, t_euclid, lat_seg));
                }
            }
            let Some((s_e, t_e, lat_e)) = best_euclid else {
                continue;
            };

            let total_len = *chain.cum_s.last().unwrap();
            let s_arc = chain.cum_s[s_e] + chain.lens[s_e] * t_e;
            let end_margin = if chain.closed {
                f64::INFINITY
            } else {
                s_arc.min(total_len - s_arc).max(0.0)
            };
            let sigma_eff = if end_margin.is_infinite() {
                SIGMA_R
            } else {
                SIGMA_R.min((d_min * d_min + end_margin * end_margin).sqrt() - d_min)
            };

            let ext = if chain.closed {
                0.0
            } else if s_e == 0 && t_e <= 1e-9 {
                let d0 = chain.dirs[0];
                let u_start = (p[0] - chain.points[0][0]) * d0[0] + (p[1] - chain.points[0][1]) * d0[1];
                (-u_start).max(0.0)
            } else if s_e + 1 == m && t_e >= 1.0 - 1e-9 {
                let dm = chain.dirs[m - 1];
                let u_end = (p[0] - chain.points[m][0]) * dm[0] + (p[1] - chain.points[m][1]) * dm[1];
                u_end.max(0.0)
            } else {
                0.0
            };
            let lat_out = if end_margin < 1e-6 || d_min <= 1e-9 {
                lat_e
            } else {
                d_min.copysign(lat_e)
            };

            if sigma_eff >= 1e-4 {
                let r_cut = d_min + sigma_eff;
                let r_cut2 = r_cut * r_cut;
                let step = (sigma_eff * 0.25).clamp(0.10, 0.35);
                let mut w_sum = 0.0;
                let mut h_sum = 0.0;
                let mut bank_sum = 0.0;
                let mut verge_sum = 0.0;

                for &(_, s) in seg_slice {
                    let a = chain.points[s];
                    let len = chain.lens[s];
                    let dir = chain.dirs[s];
                    let vx = p[0] - a[0];
                    let vz = p[1] - a[1];
                    let proj = vx * dir[0] + vz * dir[1];
                    let d2_perp = (vx * vx + vz * vz - proj * proj).max(0.0);
                    if d2_perp >= r_cut2 {
                        continue;
                    }
                    let span = (r_cut2 - d2_perp).sqrt();
                    let lo = (proj - span).max(0.0);
                    let hi = (proj + span).min(len);
                    let active = hi - lo;
                    if active <= 1e-9 {
                        continue;
                    }
                    let k = ((active / step).ceil() as usize).clamp(4, 48);
                    let ds = active / k as f64;
                    for j in 0..k {
                        let s_loc = lo + (j as f64 + 0.5) * ds;
                        let qx = a[0] + dir[0] * s_loc;
                        let qz = a[1] + dir[1] * s_loc;
                        let r2 = (p[0] - qx).squared() + (p[1] - qz).squared();
                        if r2 >= r_cut2 {
                            continue;
                        }
                        let r = r2.sqrt();
                        let q = (1.0 - (r - d_min) / sigma_eff).max(0.0);
                        let w = ds * q * q * q;
                        let t = s_loc / len;
                        w_sum += w;
                        if has_h {
                            h_sum += w * (chain.heights[s] + (chain.heights[s + 1] - chain.heights[s]) * t);
                        }
                        bank_sum += w * (chain.banks[s] + (chain.banks[s + 1] - chain.banks[s]) * t);
                        verge_sum += w * (chain.verges[s] + (chain.verges[s + 1] - chain.verges[s]) * t);
                    }
                }
                if w_sum > 0.0 {
                    out.push(Foot {
                        way: chain.rep_way,
                        distance: d_min,
                        height: has_h.then(|| h_sum / w_sum),
                        lat: lat_out,
                        bank: bank_sum / w_sum,
                        verge: verge_sum / w_sum,
                        ext,
                    });
                    continue;
                }
            }

            let mut height = has_h.then(|| chain.heights[s_e] + (chain.heights[s_e + 1] - chain.heights[s_e]) * t_e);
            // The route is one road however many chains the plan cuts it into. Past its end a
            // chain of the route carries on at the grade it ends with: held level there, it
            // disagreed with the chain that takes over by the climb of those metres, and the
            // blend of the two was a crease across the lane at every change of section.
            if chain.route && ext > 0.0 {
                height = height.map(|h| h + chain.end_grade(s_e == 0 && t_e <= 1e-9) * ext.min(END_FADE_M));
            }
            let bank = chain.banks[s_e] + (chain.banks[s_e + 1] - chain.banks[s_e]) * t_e;
            let verge = chain.verges[s_e] + (chain.verges[s_e + 1] - chain.verges[s_e]) * t_e;
            out.push(Foot {
                way: chain.rep_way,
                distance: d_min,
                height,
                lat: lat_out,
                bank,
                verge,
                ext,
            });
        }
        out.sort_by_key(|f| f.way);
        out
    }
}

/// Distance over which a way's say in a junction falls to a quarter.
const JUNCTION_FALLOFF_M: f64 = 3.0;

/// Distance past an unchained open endpoint over which a way yields smoothly to continuing roads.
const END_FADE_M: f64 = 2.5;

/// How much more the route counts than a road that meets it. Inside the route's carriageway the
/// other road has about 2 % of the say; past the route's edge the other road takes over
/// gradually as the route's weight fades out at the reach.
const ROUTE_WEIGHT: f64 = 50.0;

/// How far past the route's own carriageway its profile still counts in a junction (m).
///
/// The route's say inside its carriageway stops at its kerb, plus the bit of fillet just outside
/// where the kerb is rounded. Further out it is the road that is actually there. Kept well under
/// [`HeightConfig::junction_reach_m`] so a crossing road always has somewhere to reach its own
/// plane before the junction ends.
const ROUTE_JUNCTION_REACH_M: f64 = 2.5;

/// Half-width of the paved band of `way` (m) on its widest side: half the carriageway, the
/// parking strip and the shoulder. A parking lane is asphalt at the plane of the carriageway edge.
fn paved_half(way: &PlanWay) -> f64 {
    way.carriageway_m * 0.5 + way.parking_m[0].max(way.parking_m[1]) + way.shoulder_m
}

/// [`paved_half`] on the side `lat` falls on, positive to the right of the way.
pub(super) fn paved_half_at(way: &PlanWay, lat: f64) -> f64 {
    way.paved_half(if lat < 0.0 { 0 } else { 1 })
}

/// Side (0 left, 1 right) of `way` where `lat` falls.
fn side_of(lat: f64) -> usize {
    if lat < 0.0 {
        0
    } else {
        1
    }
}

/// Slack of the paved band of a way, so a vertex a little outside it still counts as its own edge
/// (m).
///
/// A vertex on the border of a shoulder is at the band to the millimetre, but the distance the
/// feet measure is the one to the chain's polyline, which on the inside of a curve and in the
/// miter of a corner falls a few decimetres short of the band the plan drew. Half a metre is
/// well inside the metres a strip between two ways has to be before it is one, and outside it a
/// pavement border would be taken for a junction fill and pulled down to another way's cut plane.
const PAVED_BAND_SLACK_M: f64 = 0.5;

/// The nearest way whose own paved band holds the point, or `None` where it lies outside every
/// band of the scene.
///
/// The strip a junction fills between two ways — the wedge between the arms of a switchback, where
/// the two levels of a road are metres apart in height — belongs to no band: no way carries it as
/// its own surface.
fn paved_band_of<'a>(feet: &'a [Foot], ways: &[PlanWay]) -> Option<&'a Foot> {
    feet.iter()
        .filter(|f| f.height.is_some() && !ways[f.way].footpath)
        .filter(|f| f.distance <= paved_half_at(&ways[f.way], f.lat) + PAVED_BAND_SLACK_M)
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
}

/// The height of a paved vertex that lies inside the band of its own way: that way's surface, crown
/// and bank included, blended only with the ways that meet it at a point — a junction — and never
/// with a road that merely passes beside it.
///
/// Where two legs of a hairpin run a few metres apart at different heights their bands overlap in
/// plan, and the blend of the two profiles falls from one level to the other across the overlap:
/// the triangles under the line stand at fifty degrees and the mesh draws them as a wall, so the
/// car finds stone where the road should be. A way that shares no endpoint with the owner is such a
/// passer-by: its foot is excluded, so each leg keeps its full carriageway and what stands between
/// them is the retaining face, not a ramp over either. Two true legs of a junction share a node,
/// exactly the pairing the chains are built from, so they still blend and meet flush.
///
/// When that leaves no room for the face between the legs — the bands overlap without a strip
/// between them — the route wins: if the owner is not the route and a route foot whose plane
/// differs from the owner's lies within the blend reach of the vertex, the vertex takes the route's
/// plane, so the driven line keeps its asphalt and the other leg carries the wall. The route's own
/// crossings are never demoted. The reach is the blend's own (`junction_reach_m` past the paved
/// edge): along the strip between two close legs the route's centreline is a few metres off the
/// lower leg's edge row, outside its own band but well inside the reach that would otherwise
/// blend the two levels into a wall under the line.
fn own_surface_height(
    feet: &[Foot],
    ways: &[PlanWay],
    config: &HeightConfig,
    owner: &Foot,
    joined: &HashSet<(usize, usize)>,
    index: &WayIndex,
    p: PlanPoint,
) -> Option<f64> {
    // The plane of the route, and how much of it is left where the two bands stand apart.
    let mut yielded: Option<(f64, f64)> = None;
    if !ways[owner.way].on_route {
        let route = feet
            .iter()
            .filter(|f| f.height.is_some() && ways[f.way].on_route)
            .filter(|f| {
                f.distance - paved_half_at(&ways[f.way], f.lat) <= config.junction_reach_m
                    && passes_by(f, owner, ways, joined)
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
            .copied();
        if let Some(route) = route {
            let way = &ways[route.way];
            let half = paved_half_at(way, route.lat);
            let plane = route.height.unwrap()
                + carriageway_offset(route.bank, way.oneway, route.lat.clamp(-half, half));
            // With ground between the two, the bank or the wall stands there, and the lane keeps
            // its own height: lifted to the route it left a trench between them.
            let room = room_between(index, p, &route, owner, ways);
            let say = 1.0 - smoothstep(room / ROUTE_JUNCTION_REACH_M);
            if say >= 1.0 {
                return Some(plane);
            }
            yielded = Some((plane, say));
        }
    }
    let keep: Vec<Foot> = feet
        .iter()
        .filter(|f| !passes_by(f, owner, ways, joined))
        .copied()
        .collect();
    let own = road_height(&keep, ways, config).or_else(|| {
        let way = &ways[owner.way];
        let half = paved_half_at(way, owner.lat);
        owner.height.map(|h| {
            h + carriageway_offset(
                owner.bank,
                way.oneway,
                owner.lat.clamp(-half, half),
            )
        })
    });
    match (own, yielded) {
        (Some(own), Some((plane, say))) => Some(own + (plane - own) * say),
        (own, yielded) => own.or(yielded.map(|(plane, _)| plane)),
    }
}

/// Cosine of the angle between the directions `p` leaves `a` and `b` in: -1 where it lies between
/// two parallel roads, 1 where both run on the same side of it.
fn sides_of(index: &WayIndex, p: PlanPoint, a: &Foot, b: &Foot) -> f64 {
    const STEP_M: f64 = 0.05;
    let mut together = 0.0;
    for step in [[STEP_M, 0.0], [0.0, STEP_M]] {
        let moved = index.feet([p[0] + step[0], p[1] + step[1]]);
        let grown = |f: &Foot| {
            let grown = moved.iter().find(|g| g.way == f.way).map(|g| g.distance - f.distance);
            grown.unwrap_or(0.0) / STEP_M
        };
        together += grown(a) * grown(b);
    }
    together
}

/// Metres of ground between the paving of `a` and that of `b` where they pass `p`; negative where
/// the two bands overlap.
fn room_between(index: &WayIndex, p: PlanPoint, a: &Foot, b: &Foot, ways: &[PlanWay]) -> f64 {
    let bands = paved_half_at(&ways[a.way], a.lat) + paved_half_at(&ways[b.way], b.lat);
    if sides_of(index, p, a, b) < 0.0 {
        a.distance + b.distance - bands
    } else {
        (a.distance - b.distance).abs() - bands
    }
}

/// Surface height of foot `f` at its clamped lateral position: its own plane, crown and bank
/// included. The level a passing road stands at, for telling a passer-by at another level from a
/// junction arm at the same one.
pub(super) fn owners_surface(f: &Foot, ways: &[PlanWay]) -> f64 {
    let way = &ways[f.way];
    let half = paved_half_at(way, f.lat);
    f.height.unwrap_or(0.0)
        + carriageway_offset(f.bank, way.oneway, f.lat.clamp(-half, half))
}

/// Metres of level difference above which a route foot near a paved vertex is a passer-by at
/// another level, not a junction arm meeting it.
const PASSER_LEVEL_M: f64 = 1.0;

/// The same, for a way one short piece further along: a road is cut into ways at every junction
/// and change of tag, so the next but one is still this road climbing on, until it stands so far
/// above or below that it can only be the other leg of a hairpin.
const PASSER_LEVEL_NEXT_BUT_ONE_M: f64 = 3.0;

/// Whether the surface of `f` stands a storey clear of the `owner`'s: the other leg of a hairpin,
/// which can share the node of a junction with the lane and still be metres above it.
///
/// A junction arm meets its lane on the lane's own plane; a way that shares a node and stands a
/// metre over it is another level of the road, and inside the lane it has no say — the difference
/// is taken outside, where the two planes are joined by the face between them.
fn another_level(f: &Foot, owner: &Foot, ways: &[PlanWay]) -> bool {
    f.way != owner.way
        && f.height.is_some()
        && owner.height.is_some()
        && (owners_surface(f, ways) - owners_surface(owner, ways)).abs() > PASSER_LEVEL_M
}

/// The foot of the route whose own verge holds the point, when there is one.
///
/// A way that passes a storey above the route lays its own plane on the vertices it finds under
/// it, and the outer decimetres of the route's lane climb to meet it: the lane is the route's, and
/// the face between the two levels belongs to its verge.
///
/// Only beside the lane, and not past the end of a piece of the route. The verge follows the hill
/// and can be two dozen metres wide: over all of it, a piece of the route that ended further down
/// the hill gave its own height to the middle of a street nowhere near it, one or two vertices of
/// it, and that was a pit in the asphalt with walls of stone.
fn route_verge_foot<'a>(feet: &'a [Foot], ways: &[PlanWay]) -> Option<&'a Foot> {
    feet.iter()
        .filter(|f| ways[f.way].on_route && !ways[f.way].footpath && f.height.is_some())
        .filter(|f| {
            let out = f.distance - paved_half_at(&ways[f.way], f.lat);
            f.ext <= 0.0 && out > 0.0 && out <= f.verge.clamp(0.0, ROUTE_JUNCTION_REACH_M)
        })
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
}

/// The foot of the route whose own paved band holds the point, when there is one.
///
/// Nearer than the band of the street that joins it, the route is still the road the point is on:
/// the lane belongs to the stage and not to the mouth of the street beside it.
fn route_band_foot<'a>(feet: &'a [Foot], ways: &[PlanWay]) -> Option<&'a Foot> {
    feet.iter()
        .filter(|f| ways[f.way].on_route && !ways[f.way].footpath && f.height.is_some())
        .filter(|f| {
            f.distance <= paved_half_at(&ways[f.way], f.lat) + PAVED_BAND_SLACK_M
        })
        .min_by(|a, b| a.distance.total_cmp(&b.distance))
}

/// Whether `f` is the foot of a road that passes by at another level, and not of one that meets
/// the way of `owner`.
///
/// Every other way stays in the blend, also those it does not touch: which ways it touches changes
/// from one way to the next, and dropping the rest at that line left a step across the road.
fn passes_by(
    f: &Foot,
    owner: &Foot,
    ways: &[PlanWay],
    joined: &HashSet<(usize, usize)>,
) -> bool {
    if f.way == owner.way || f.height.is_none() || ways[f.way].footpath {
        return false;
    }
    let apart = (owners_surface(f, ways) - owners_surface(owner, ways)).abs();
    if apart <= PASSER_LEVEL_M || junction_partner(f, owner, ways, joined) {
        return false;
    }
    let next_but_one =
        (0..ways.len()).any(|w| joined.contains(&(f.way, w)) && joined.contains(&(w, owner.way)));
    !next_but_one || apart > PASSER_LEVEL_NEXT_BUT_ONE_M
}

/// The pairs of ways that share a point, both ways round: asked for every vertex of the paving, so
/// it is worked out once.
fn ways_sharing_a_point(ways: &[PlanWay]) -> HashSet<(usize, usize)> {
    let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, way) in ways.iter().enumerate() {
        for &p in &way.points {
            at.entry(node_key(p)).or_default().push(i);
        }
    }
    let mut joined = HashSet::new();
    for here in at.values() {
        for &a in here {
            joined.extend(here.iter().filter(|&&b| b != a).map(|&b| (a, b)));
        }
    }
    joined
}

/// Whether `a` and `b` are true legs of one junction: chained through a shared node, or two arms
/// meeting at that node.
///
/// Two legs of a switchback pass close without ever sharing an endpoint; two arms of a junction do.
/// The node may stand in the middle of a through way — a crossing road meets it there and never
/// ends — so the test looks for any point the two ways share, not only their ends. Compatible ways
/// aligned well enough to link count as well.
fn junction_partner(
    f: &Foot,
    owner: &Foot,
    ways: &[PlanWay],
    joined: &HashSet<(usize, usize)>,
) -> bool {
    if f.way == owner.way {
        return true;
    }
    let (a, b) = (&ways[f.way], &ways[owner.way]);
    if a.footpath || b.footpath {
        return false;
    }
    if joined.contains(&(f.way, owner.way)) {
        return true;
    }
    for at_end_a in [false, true] {
        let Some(da) = endpoint_out_dir(&a.points, at_end_a) else {
            continue;
        };
        for at_end_b in [false, true] {
            if !ways_compatible(a, at_end_a, b, at_end_b) {
                continue;
            }
            let Some(db) = endpoint_out_dir(&b.points, at_end_b) else {
                continue;
            };
            let align = -(da[0] * db[0] + da[1] * db[1]);
            if align > 0.5 {
                return true;
            }
        }
    }
    false
}

/// Steepest grade, in height per metre of the strip, that the paving a junction fills between two
/// levels of road ramps at.
///
/// The strip is asphalt between the band of one way and the band of another, and a car crosses it:
/// it has to leave each edge it is welded to as a ramp and not as a step. A metre of asphalt that
/// drops a metre is a hole in the junction, which is what the strip was before this: the paving
/// came off the lower way's plane held for its first metre and then climbed to the upper one, so
/// the last triangle stood at 1,3:1 and the mesh drew it as a wall. Six tenths of a metre per
/// metre is 31 degrees, which a car climbs in low gear, and it stays under the 3:4 the mesh itself
/// draws as a wall, so a ramp inside it is pavement.
pub const FILL_RAMP_GRADE: f64 = 0.6;

/// The range of heights the paving a junction fills between two levels of road may take at
/// `feet`: `(floor, ceil)`, the highest ramp still reachable from the edges below it and the
/// lowest one still reachable from the edges above it.
///
/// Each way whose own paved edge the point stands outside of frames the strip: from that edge the
/// paving may climb, or fall, no faster than [`FILL_RAMP_GRADE`]. `None` where no way frames it,
/// and a floor over the ceiling where the two levels are too far apart in height for the width the
/// fill has: there no ramp fits and the strip keeps the cut plane of its banks, a wall.
fn fill_ramp_range(feet: &[Foot], ways: &[PlanWay], config: &HeightConfig) -> Option<(f64, f64)> {
    let mut floor = f64::NEG_INFINITY;
    let mut ceil = f64::INFINITY;
    let mut framed = false;
    for f in feet {
        let way = &ways[f.way];
        if way.footpath {
            continue;
        }
        let Some(height) = f.height else { continue };
        let half = paved_half_at(way, f.lat);
        let out = f.distance - half;
        // Inside its own band the point is that way's surface, which is another branch; a way
        // whose paving is further off than the junction reaches says nothing about this strip.
        if out <= 0.0 || out > config.junction_reach_m {
            continue;
        }
        let sign = if f.lat < 0.0 { -1.0 } else { 1.0 };
        let edge = height + carriageway_offset(f.bank, way.oneway, sign * half);
        floor = floor.max(edge - FILL_RAMP_GRADE * out);
        ceil = ceil.min(edge + FILL_RAMP_GRADE * out);
        framed = true;
    }
    framed.then_some((floor, ceil))
}

/// Height of the paving between two levels where no ramp fits: on the straight face from the edge
/// that holds it lowest to the one that holds it highest.
///
/// It is where the ramp of [`fill_ramp_range`] ends when the strip gets too narrow for it, so the
/// one runs into the other. Held at the plane of the lowest way within reach instead, a single
/// vertex beside the high way dropped to a road metres away, and with the ramp on either side of
/// it that was an open pit in the asphalt.
fn face_between_levels(feet: &[Foot], ways: &[PlanWay], config: &HeightConfig) -> Option<f64> {
    // `(edge, metres out from it)` of the ways that frame the strip.
    let framing = feet.iter().filter(|f| !ways[f.way].footpath).filter_map(|f| {
        let way = &ways[f.way];
        let half = paved_half_at(way, f.lat);
        let out = f.distance - half;
        let edge = f.height? + carriageway_offset(f.bank, way.oneway, f.lat.signum() * half);
        (out > 0.0 && out <= config.junction_reach_m).then_some((edge, out))
    });
    let (mut low, mut high): (Option<(f64, f64)>, Option<(f64, f64)>) = (None, None);
    for (edge, out) in framing {
        if low.map_or(true, |(e, o)| edge + FILL_RAMP_GRADE * out < e + FILL_RAMP_GRADE * o) {
            low = Some((edge, out));
        }
        if high.map_or(true, |(e, o)| edge - FILL_RAMP_GRADE * out > e - FILL_RAMP_GRADE * o) {
            high = Some((edge, out));
        }
    }
    let ((low, from_low), (high, from_high)) = (low?, high?);
    Some(low + (high - low) * from_low / (from_low + from_high))
}

/// Widest strip of ground between two roads that has no section of its own (m): the ditch and the
/// bank of either would meet the other's before they have a bottom.
const STRIP_M: f64 = 4.4;

/// Height of the ground of a narrow strip between two roads: straight from one edge to the other.
///
/// `None` where the strip is wider than [`STRIP_M`], where a pavement runs along it, or where the
/// two edges are too far apart in height for ground to join them. Given the ditch of the nearer
/// road instead, the island between two lanes at one height was a trench under both.
fn strip_between_roads(
    index: &WayIndex,
    p: PlanPoint,
    feet: &[Foot],
    ways: &[PlanWay],
) -> Option<f64> {
    let mut near: [Option<(f64, &Foot)>; 2] = [None, None];
    for f in feet {
        let way = &ways[f.way];
        let out = f.distance - paved_half_at(way, f.lat);
        if way.footpath || way.bridge || f.height.is_none() || out <= 0.0 || out > STRIP_M {
            continue;
        }
        if near[0].map_or(true, |(o, _)| out < o) {
            near = [Some((out, f)), near[0]];
        } else if near[1].map_or(true, |(o, _)| out < o) {
            near[1] = Some((out, f));
        }
    }
    let ((out_a, a), (out_b, b)) = (near[0]?, near[1]?);
    let paved_walk = |f: &Foot| ways[f.way].sidewalk_m[side_of(f.lat)] > 0.0;
    if out_a + out_b > STRIP_M || paved_walk(a) || paved_walk(b) {
        return None;
    }
    let (edge_a, edge_b) = (owners_surface(a, ways), owners_surface(b, ways));
    // In the corner of a square crossing the ground leaves both roads: it is no strip.
    let room = out_a + out_b;
    (sides_of(index, p, a, b) < -0.7 && (edge_a - edge_b).abs() <= SIDE_CUT_SLOPE * room)
        .then(|| edge_a + (edge_b - edge_a) * out_a / (out_a + out_b))
}

/// How far out from the border of the paving of the plan the ground's hold is measured from that
/// border instead of from the band of the ways, in metres.
///
/// A junction paves past the band of the ways that meet there: the fillet of the kerb and the
/// strip that fills the wedge between two arms are drawn a metre or so wider than the
/// carriageway and the shoulder of either, and the pavement of a village street runs out to the
/// walls of its houses, up to [`super::plan::FACADE_REACH_M`] further. The ground past that drawn
/// border is metres nearer the paving than the band of the way says, and read from the band its
/// cut plane starts there: the first metres of the bank stood over the edge of the paving, and one
/// triangle ran from the edge to the ground two metres out. Within this reach the drawn border is
/// what the hold is measured from; past it the two agree to the decimetre.
///
/// It has to cover the widest widening the plan draws, or the ground just past a pavement run to
/// its façades reads as being metres out from a way whose paving it is standing against: a façade
/// is up to four metres and the kerb of a junction about as much again.
///
/// Only a plan with a pavement uses it: without one nothing paves past the band of a way by more
/// than a fillet, and the ground beside a scene of streets with no pavements is read exactly as it
/// was (see [`PavedEdgeIndex::new`]).
const PAVED_EDGE_REACH_M: f64 = 8.0;

/// The border of the paving of the plan, in a grid of cells, so the hold of the ground beside a
/// street is measured from the edge that is drawn and not from the band the ways carry.
pub struct PavedEdgeIndex {
    cell: f64,
    /// How far out from the border the index answers, in metres: [`PAVED_EDGE_REACH_M`] beside a
    /// pavement and [`PAVED_EDGE_OPEN_REACH_M`] for a plan that has none.
    reach: f64,
    cells: HashMap<(i64, i64), Vec<([f64; 2], [f64; 2])>>,
}

impl PavedEdgeIndex {
    /// Indexes every border of the paving of `plan`: carriageways, shoulders, pavements and the
    /// slabs of the paved areas.
    ///
    /// The reach is the wide one only where the plan has a pavement to run out to the walls of its
    /// houses: a plan of streets with no pavement paves no further past the band of a way than the
    /// fillet of a junction, and keeping the narrow reach there leaves the ground of such a scene
    /// bit for bit what it was.
    pub fn new(plan: &SurfacePlan) -> Self {
        const CELL_M: f64 = 4.0;
        let reach = if plan
            .shapes(SurfaceClass::Sidewalk)
            .iter()
            .any(|shape| !shape.is_empty())
        {
            PAVED_EDGE_REACH_M
        } else {
            PAVED_EDGE_OPEN_REACH_M
        };
        let mut cells: HashMap<(i64, i64), Vec<([f64; 2], [f64; 2])>> = HashMap::new();
        let paved = [
            SurfaceClass::Carriageway,
            SurfaceClass::Shoulder,
            SurfaceClass::Sidewalk,
            SurfaceClass::Paving,
        ];
        for class in paved {
            for shape in plan.shapes(class) {
                for ring in shape {
                    let n = ring.len();
                    if n < 2 {
                        continue;
                    }
                    for i in 0..n {
                        let (a, b) = (ring[i], ring[(i + 1) % n]);
                        // Every cell this stretch of border passes within the reach of, so a
                        // point asks its own cell and nothing else.
                        let x0 = (a[0].min(b[0]) - reach) / CELL_M;
                        let x1 = (a[0].max(b[0]) + reach) / CELL_M;
                        let z0 = (a[1].min(b[1]) - reach) / CELL_M;
                        let z1 = (a[1].max(b[1]) + reach) / CELL_M;
                        for cx in x0.floor() as i64..=x1.floor() as i64 {
                            for cz in z0.floor() as i64..=z1.floor() as i64 {
                                cells.entry((cx, cz)).or_default().push((a, b));
                            }
                        }
                    }
                }
            }
        }
        Self {
            cell: CELL_M,
            reach,
            cells,
        }
    }

    /// Metres from `p` to the nearest border of the paving of the plan, or [`f64::INFINITY`] where
    /// no border is within the reach of the index: past that the drawn border and the band of a
    /// way agree, and the band is what the heights read.
    pub fn out_of(&self, p: PlanPoint) -> f64 {
        let key = (
            (p[0] / self.cell).floor() as i64,
            (p[1] / self.cell).floor() as i64,
        );
        let Some(list) = self.cells.get(&key) else {
            return f64::INFINITY;
        };
        let mut out = f64::INFINITY;
        for (a, b) in list {
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 > 1e-12 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (qx, qz) = (a[0] + dx * t, a[1] + dz * t);
            let d = ((p[0] - qx).squared() + (p[1] - qz).squared()).sqrt();
            out = out.min(d);
        }
        if out > self.reach {
            f64::INFINITY
        } else {
            out
        }
    }
}

/// Height of the road surface at `p`: the profiles of the nearby ways, blended. `None` when no
/// way with a profile is near.
pub(super) fn road_height(feet: &[Foot], ways: &[PlanWay], config: &HeightConfig) -> Option<f64> {
    let mut sum = 0.0;
    let mut weights = 0.0;
    for f in feet {
        let way = &ways[f.way];
        let Some(profile) = f.height else { continue };
        // The crown and the superelevation of the cross-section. The shoulder carries on the
        // plane of the carriageway edge, and so do the parking lane and a junction fillet beyond.
        let half = paved_half_at(way, f.lat);
        let h = profile + carriageway_offset(f.bank, way.oneway, f.lat.clamp(-half, half));
        let beyond = f.distance - half;
        if beyond > config.junction_reach_m {
            continue;
        }
        // Inside its carriageway a way counts fully; the weight falls off past its edge over a
        // few metres (a sharper fall-off leaves a step in the kerb fillet where two profiles
        // disagree), and fades to nothing at the reach so that no way drops out abruptly.
        // Past an unchained open end, yield smoothly to continuing roads while keeping a tiny
        // positive floor so isolated dead-end caps stay on their profile.
        // The route outweighs the roads that meet it: they bend to its surface, not it to theirs.
        // Its reach stops at its own kerb, though: a way whose plane runs away from the route's
        // (a crossing road that climbs where the route is level, or the reverse) would otherwise
        // drag the route's profile out along itself and tilt the whole junction.
        let past_edge = (f.distance - way.carriageway_m * 0.5).max(0.0);
        let reach = if way.on_route {
            config.junction_reach_m.min(ROUTE_JUNCTION_REACH_M)
        } else {
            config.junction_reach_m
        }
        .max(0.1);
        let radial = (1.0 - beyond.max(0.0) / reach).clamp(0.0, 1.0);
        let t_ax = (1.0 - f.ext.max(0.0) / END_FADE_M).clamp(0.0, 1.0);
        let axial = 0.02 + 0.98 * t_ax;
        let fade = radial * axial;
        let boost = if way.on_route { ROUTE_WEIGHT } else { 1.0 };
        let w = boost * fade * fade / (past_edge + JUNCTION_FALLOFF_M).squared();
        if w <= 0.0 {
            continue;
        }
        sum += w * h;
        weights += w;
    }
    (weights > 0.0).then(|| sum / weights)
}

/// One height per vertex of `mesh`.
pub fn vertex_heights(
    mesh: &PlanMesh,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
) -> Vec<f64> {
    vertex_heights_over_paving(mesh, ways, ground, config, None)
}

/// [`vertex_heights`], knowing where the car parks and squares are.
///
/// A vertex of the paving ring keeps the height of the slab's border there, so the ground comes
/// off the slab flush; every other vertex near a slab stays under it, so the ground that climbs
/// towards one cannot cross its border on the way. Without a slab this is plain
/// [`vertex_heights`].
pub fn vertex_heights_over_paving(
    mesh: &PlanMesh,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
    paving: Option<&PavedAreaPlan>,
) -> Vec<f64> {
    vertex_heights_with_edges(mesh, ways, ground, config, paving, None)
}

/// [`vertex_heights_over_paving`], also knowing where the plan draws the border of its paving.
///
/// The band of a way is not always the edge the plan paves: at a junction the fillet and the
/// strip that fills the wedge are drawn wider, and the ground beside them has to leave that edge
/// and not one a metre further in. With the border of the plan the hold is measured from the edge
/// that is there; without it from the band of the ways, which is what
/// [`vertex_heights_over_paving`] does.
pub fn vertex_heights_beside_paved_edge(
    mesh: &PlanMesh,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
    paving: Option<&PavedAreaPlan>,
    edges: &PavedEdgeIndex,
) -> Vec<f64> {
    vertex_heights_with_edges(mesh, ways, ground, config, paving, Some(edges))
}

/// The heights themselves, with the drawn border of the paving when the caller has it.
fn vertex_heights_with_edges(
    mesh: &PlanMesh,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
    paving: Option<&PavedAreaPlan>,
    edges: Option<&PavedEdgeIndex>,
) -> Vec<f64> {
    let slabs = paving;
    // What each vertex touches.
    let n = mesh.vertices.len();
    let mut paved = vec![false; n];
    let mut walk = vec![false; n];
    let mut verge = vec![false; n];
    let mut ring = vec![false; n];
    let mut deck = vec![false; n];
    let mut path = vec![false; n];
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for &v in tri {
            let v = v as usize;
            match mesh.classes[t] {
                Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder) => paved[v] = true,
                Some(SurfaceClass::Sidewalk) => walk[v] = true,
                Some(SurfaceClass::Verge) => verge[v] = true,
                Some(SurfaceClass::Paving) => ring[v] = true,
                // The ground under a deck is the valley under the bridge, and no verge of any
                // road is drawn there.
                Some(SurfaceClass::Deck) => deck[v] = true,
                // A footpath is not open ground: where it runs over the verge of a road it is the
                // verge's own surface and takes its shape. Read as open ground it fell to the raw
                // hillside under the asphalt, a hole beside the paving that nothing of the
                // section asks for.
                Some(SurfaceClass::Path) => path[v] = true,
                // Open ground keeps the terrain, less whatever the paving holds it down by.
                None => {}
            }
        }
    }

    // The index has to reach as far as the ground beside a road is held: the ceiling of a cutting
    // runs out to `SIDE_CUT_REACH_M` past its paving, and a way the index does not report out
    // there is a way whose cut stops in the middle of the face, leaving the raw hillside standing
    // over it in a step.
    let index = WayIndex::new(ways, config.junction_reach_m.max(SIDE_CUT_REACH_M));
    // The road's paved edge under `p`: the blended surface near the road, the own way's edge
    // further out.
    let edge_height = |feet: &[Foot], own: &Foot, terrain: f64| -> f64 {
        road_height(feet, ways, config).unwrap_or_else(|| {
            let way = &ways[own.way];
            let half = paved_half_at(way, own.lat);
            own.height.unwrap_or(terrain)
                + carriageway_offset(own.bank, way.oneway, own.lat.clamp(-half, half))
        })
    };
    let nearest_road = |feet: &[Foot]| -> Option<Foot> {
        feet.iter()
            .filter(|f| f.height.is_some() && !ways[f.way].footpath)
            .min_by(|a, b| {
                (a.distance - paved_half_at(&ways[a.way], a.lat))
                    .total_cmp(&(b.distance - paved_half_at(&ways[b.way], b.lat)))
            })
            .copied()
    };
    // How far each vertex stands from the border of the paving the plan draws, when the caller
    // knows it: the ground leaves that edge, which is not the band of the way wherever a junction
    // paves past it.
    let drawn: Vec<f64> = match edges {
        Some(index) => mesh.vertices.iter().map(|p| index.out_of(*p)).collect(),
        None => vec![f64::INFINITY; n],
    };
    let joined = ways_sharing_a_point(ways);
    let heights: Vec<f64> = (0..n)
        .map(|v| {
            let p = mesh.vertices[v];
            // On the paving of a car park or a square, and on its ring, the slab's own height: it and
            // the ground share the border vertex, so the two meet without a step. A vertex it shares
            // with a carriageway is the road's: the slab meets the lane, not the lane the slab.
            if ring[v] && !paved[v] {
                if let Some((y, _)) = slabs.and_then(|plan| plan.surface_at(p[0], p[1], SLAB_PAD_M)) {
                    return y;
                }
            }
            let terrain = ground.sample_height(p[0], p[1]);
            let feet = index.feet(p);
            // Whether `p` stands inside the verge band of a way: past its paving and within the
            // width the section gives the ditch, the level verge and the talud. The band is where
            // the cross-section is drawn whatever triangle of the plan happens to be painted
            // there, so the shape of the ground comes from the position and not from the class of
            // the triangle: a footpath crossing the verge, the sliver an overlay leaves between
            // two bands and the strip a junction paves past every band all take it. Read as open
            // ground they fell to the raw hillside, which beside the paving is the hole the wheels
            // drop into.
            let inside_verge_band = feet.iter().any(|f| {
                let way = &ways[f.way];
                // A footpath carries no verge of its own, a bridge has none (the valley is under
                // it), and past an unchained end the band stops with the way.
                if way.footpath || way.bridge || f.height.is_none() || f.ext > 0.0 {
                    return false;
                }
                let side = side_of(f.lat);
                let start = way.paved_half(side) + way.sidewalk_m[side];
                f.distance > start && f.distance - start < f.verge
            });
            let height = if paved[v] {
                let blended_road = road_height(&feet, ways, config);
                let owner = paved_band_of(&feet, ways);
                match blended_road {
                    // A vertex inside a way's own paved band is that way's surface, crown and bank
                    // included, blended only with the arms of its junctions: a road that merely
                    // passes beside, over or under it at another level — the other leg of a hairpin,
                    // a crossing on two levels — must not drag it (see `own_surface_height`).
                    // Where nothing passes at another level the blend of every way is the surface:
                    // it fades each of them out with its distance, and a way left out of it all at
                    // once, because it joins the next one along and not this one, is a step.
                    Some(mixed) if owner.is_some_and(|f| f.height.is_some()) => {
                        // A lane of the route is the route's, also where the band that holds the
                        // vertex is the one of a street that joins it: at the mouth of the street
                        // its plane is the nearer one, and read as the owner it is the street's
                        // slope that the lane of the stage takes, twenty centimetres up under one
                        // wheel and back down within two metres. The difference between the two is
                        // taken outside the lane, in the band of the street that joins.
                        let held = owner.unwrap();
                        let own = route_band_foot(&feet, ways)
                            .or_else(|| {
                                // The band of the way the vertex is on is the nearest one, and it
                                // is a road just above the route: its plane took the outer
                                // decimetres of the lane with it. Inside the route's verge the
                                // difference between the two belongs to the verge, not to the
                                // lane — but only when the two are the two levels of one junction.
                                // A road a storey or more away is another terrace: its band is
                                // that terrace's, and the ground beside the route still hangs
                                // from the route's own edge.
                                route_verge_foot(&feet, ways).filter(|f| {
                                    if held.height.is_none() {
                                        return false;
                                    }
                                    let gap = (owners_surface(f, ways)
                                        - owners_surface(&held, ways))
                                    .abs();
                                    gap > PASSER_LEVEL_M
                                        && gap <= PASSER_LEVEL_NEXT_BUT_ONE_M
                                        && room_between(&index, p, f, held, ways) <= 0.0
                                })
                            })
                            .unwrap_or(held);
                        // In the lanes of the route only the route counts. A side road joins at
                        // its own slope, and blended in it twisted the lane on its side by a few
                        // centimetres within a metre: smooth along the middle and a bump under
                        // one wheel at every track that met the stage. It comes up to the edge of
                        // the route instead, in its own band, which still blends with it.
                        let route: Vec<Foot> = if ways[own.way].on_route {
                            let on = |f: &&Foot| {
                                ways[f.way].on_route
                                    && !passes_by(f, own, ways, &joined)
                                    && !another_level(f, own, ways)
                            };
                            feet.iter().filter(on).copied().collect()
                        } else {
                            Vec::new()
                        };
                        if let Some(lane) = road_height(&route, ways, config) {
                            lane
                        } else if feet.iter().any(|f| passes_by(f, own, ways, &joined)) {
                            own_surface_height(&feet, ways, config, own, &joined, &index, p)
                                .unwrap_or(mixed)
                        } else {
                            mixed
                        }
                    }
                    // A vertex the plan paves outside every band is the strip a junction fills
                    // between two ways: the wedge between the arms of a switchback, the mouth of a
                    // side road drawn wider than its own band. Where the two levels are near
                    // enough for the width of the fill the strip is a ramp between them, at the
                    // steepest grade a car drives, and it leaves the edge of either way flush:
                    // blending the profiles alone let it sag to the lower of the two, a step the
                    // wheels fall into, and holding it under the cut plane of the lower way did the
                    // same by another road.
                    Some(mixed) => match fill_ramp_range(&feet, ways, config) {
                        Some((floor, ceil)) if floor <= ceil => mixed.clamp(floor, ceil),
                        // Two levels too far apart in height for the width the fill has: no ramp
                        // fits there, and the strip is the face between the two edges.
                        _ => face_between_levels(&feet, ways, config).unwrap_or(mixed),
                    },
                    None => terrain,
                }
            } else if walk[v] {
                match nearest_road(&feet) {
                    Some(own) => edge_height(&feet, &own, terrain) + kerb_of(&ways[own.way]),
                    None => terrain,
                }
            } else if let Some(strip) =
                (!deck[v]).then(|| strip_between_roads(&index, p, &feet, ways)).flatten()
            {
                strip
            } else if (verge[v] || path[v] || inside_verge_band) && !deck[v] {
                let start_of = |f: &Foot| {
                    let way = &ways[f.way];
                    // The verge starts past everything paved on that side, plus the sidewalk.
                    way.paved_half(side_of(f.lat)) + way.sidewalk_m[side_of(f.lat)]
                };
                let across_of = |f: &Foot| {
                    ((f.distance - start_of(f)) / f.verge.max(0.1)).clamp(0.0, 1.0)
                };
                if let Some(own) = feet
                    .iter()
                    .filter(|f| {
                        f.height.is_some() && !ways[f.way].footpath && !ways[f.way].bridge
                    })
                    // A vertex of the plan's own verge band is the section's whatever its band
                    // says. One that only fell inside a band by position — a footpath, a sliver —
                    // has nothing to do past the verge, where the ground is the hill's again.
                    .filter(|f| verge[v] || f.distance - start_of(f) <= f.verge + 1e-9)
                    // The way that truly governs the vertex: the one whose paved edge is nearest
                    // in metres, not the smallest fraction of its own verge. A wide verge low
                    // down wins the fraction while the high road's edge is a metre away, and the
                    // section was drawn from the low road under the edge of the high one.
                    .min_by(|a, b| {
                        let out = |f: &Foot| f.distance - start_of(f);
                        out(a).total_cmp(&out(b))
                    })
                {
                    let across = across_of(own);
                    let raised = ways[own.way].sidewalk_m.iter().any(|w| *w > 0.0);
                    let lift = if raised { kerb_of(&ways[own.way]) } else { 0.0 };
                    // The verge leaves its own way's edge, not the blend of a junction: where two
                    // levels cross, the blend sits between them, and the level verge beside the
                    // high road sank metres under its shoulder.
                    let road = {
                        let way = &ways[own.way];
                        let half = paved_half_at(way, own.lat);
                        own.height.unwrap_or(terrain)
                            + carriageway_offset(own.bank, way.oneway, own.lat.clamp(-half, half))
                            + lift
                    };
                    // The ditch of a real road, the same shape the verge of the old generator
                    // has: it dips past the shoulder and comes back up to the road's own level,
                    // and the talud climbs from there, so the two meet without a step. A street
                    // with a pavement keeps the kerb straight and has none, and a verge too
                    // narrow for the ditch and the talud behind it keeps its plain talud.
                    let depth = if own.verge - DITCH_ROOM_M >= MIN_TALUD_M {
                        ditch_depth_for_section(terrain - road, config.ditch_depth_m)
                    } else {
                        0.0
                    };
                    let u = (own.distance - start_of(own)).max(0.0);
                    let dug = if depth > 0.0 { DITCH_ROOM_M } else { 0.0 };
                    let level = if depth > 0.0 {
                        if u < dug {
                            road + ditch_offset(u, depth)
                        } else {
                            let talud = ((u - dug) / (own.verge - dug).max(0.1)).clamp(0.0, 1.0);
                            road + (terrain - road) * talud
                        }
                    } else {
                        road + (terrain - road) * across
                    };
                    // A fill: the level verge at the road's own level first, then the embankment
                    // that carries it down to the ground at the fill slope. The two meet the
                    // natural ground at the toe of the slope, so the hill beside the road goes on
                    // from there without a step, and the road is no longer a metre-high wall of
                    // grass with the ground falling away from its edge.
                    let fall = road - terrain;
                    let berm = fill_berm_at(own.verge, config);
                    let carried = road - fall.min(config.fill_slope * (u - berm).max(0.0));
                    // The swale of the level verge (and the ditch of a cut) fades into the fill
                    // over the first decimetres of fall, so a verge that runs from cutting to
                    // embankment along the road changes its shape without a seam.
                    let fill = smoothstep((fall - 0.02) / 0.25);
                    let blended = level * (1.0 - fill) + carried * fill;
                    let blended_road = road_height(&feet, ways, config);
                    // Beside a street the ground comes off the edge of its paving, not off the
                    // raw hillside: what climbs there over the kerb is a hump hanging over the
                    // stones, and what falls away under it a metre out is a hole, neither of which
                    // no street has.
                    let floor = ground_floor_beside(
                        &feet,
                        ways,
                        config,
                        blended_road,
                        terrain,
                        drawn[v],
                    );
                    let held = match floor {
                        Some(floor) => blended.max(floor),
                        None => blended,
                    };
                    match ground_ceiling_beside(
                        &feet,
                        ways,
                        config,
                        blended_road,
                        terrain,
                        drawn[v],
                    ) {
                        Some(ceiling) => held.min(ceiling),
                        None => held,
                    }
                } else {
                    terrain
                }
            } else {
                // Open ground near a street is held down the same way: the hillside beside a
                // carriageway without a pavement meets its edge and climbs from it at the cut
                // slope, or a retaining wall takes the difference.
                let blended_road = road_height(&feet, ways, config);
                let floor = ground_floor_beside(&feet, ways, config, blended_road, terrain, drawn[v]);
                let ground = match floor {
                    Some(floor) => terrain.max(floor),
                    None => terrain,
                };
                match ground_ceiling_beside(&feet, ways, config, blended_road, terrain, drawn[v]) {
                    Some(ceiling) if !deck[v] => ground.min(ceiling),
                    _ => ground,
                }
            };
            // Under the paving's hold a ground vertex keeps its head down, so the hillside that
            // climbs towards a slab cannot rise over it a few metres before its border and cross
            // it on the last triangle.
            //
            // The carriageway and its shoulder are not ground. The slab was solved against the
            // road and joins it at the road's own height, so the hold has nothing to protect
            // there: read on the asphalt, it pulled the lane down to the plane of the paving
            // wherever a car park or a mapped street outline reached beside it, and the lane came
            // out as a staircase of flat plateaus a decimetre apart under the wheels. The paving
            // adapts to the road, never the other way round.
            if paved[v] {
                return height;
            }
            let height = match slabs.and_then(|plan| plan.ground_ceiling_beside_ring(p[0], p[1])) {
                Some(ceiling) => height.min(ceiling),
                None => height,
            };
            // A slab stands on its own fill: a level strip along its border and the bank of an
            // embankment past it, or its edge is the head of a cliff. Beside a street the ground
            // is the street's.
            let by_street = |f: &Foot| {
                let way = &ways[f.way];
                !way.footpath && f.distance < paved_half_at(way, f.lat) + SLAB_STREET_M
            };
            if deck[v] || feet.iter().any(by_street) {
                return height;
            }
            match slabs.and_then(|plan| plan.surface_at(p[0], p[1], SLAB_BANK_M)) {
                Some((y, out)) if out > 0.0 => height.max(
                    y - crate::paved_areas::SLAB_GROUND_CLEARANCE_M
                        - config.fill_slope * (out - config.fill_berm_m).max(0.0),
                ),
                _ => height,
            }
        })
        .collect();
    heights
}

/// How far outside the mapped ring of a slab its paving may run (m): the plan paves the narrow gap
/// between a car park and the street beside it (see [`super::between`]).
const SLAB_PAD_M: f64 = 3.5;
/// How far out from a slab the bank of its fill reaches (m), and how near the paving of a street
/// has to be for the ground to be the street's instead.
const SLAB_BANK_M: f64 = 10.0;
const SLAB_STREET_M: f64 = 5.0;

/// Height of a sidewalk above the road edge beside it.
pub const KERB_M: f64 = 0.15;

/// Width of the carriageway (m) up to which a street has no raised pavement at all, and the one
/// from which its kerb is whole.
///
/// The one-lane street of an old town is a single platform: a car as wide as the lane goes past a
/// parked one over the paving. With a kerb there the lane had a step a wheel's width from the line.
const FLUSH_STREET_M: (f64, f64) = (3.5, 4.5);

/// Height of the kerb of `way`.
pub(super) fn kerb_of(way: &PlanWay) -> f64 {
    let (flush, whole) = FLUSH_STREET_M;
    KERB_M * ((way.carriageway_m - flush) / (whole - flush)).clamp(0.0, 1.0)
}

/// The metres out from a paved edge over which the ground beside a road *in the open* is held from
/// the border the plan draws instead of from the band of the way.
///
/// In the open the two agree to within the fillet a junction rounds, which is a metre or so: past
/// this reach the band of the way is what the hold reads, exactly as it always has been. Beside a
/// pavement they do not agree any more — the paving runs out to the walls of the houses, up to
/// [`super::plan::FACADE_REACH_M`] further — so there the whole of [`PAVED_EDGE_REACH_M`] is used.
const PAVED_EDGE_OPEN_REACH_M: f64 = 3.0;

/// How far out from its centreline a way holds the ground beside it, in metres: the reach of the
/// cut through the hillside it is built in, past everything paved on that side.
///
/// A pavement is not a wall. Past the outer edge of a pavement the ground is a yard, but a yard is
/// level ground at the street's own height or a bank that climbs slowly — not a hillside standing
/// two metres over the stones a metre behind the kerb. Where the hill does climb faster than the
/// cut slope the ground still has to be taken back out to where it meets it, exactly as beside a
/// road in the open: what holds a bank is a wall or a façade, which is measured as such, and not
/// the presence of a pavement. Held over the verge alone, the raw hillside came back over the
/// pavements of every village the moment the verge the section adapts stopped short of it — behind
/// a bench, or wherever a junction paves past the band of the way.
fn hold_beside(way: &PlanWay, side: usize) -> f64 {
    way.paved_half(side) + way.sidewalk_m[side] + SIDE_CUT_REACH_M
}

/// Whether the plan may pave either side of `way` out to the walls of the houses beside it.
///
/// [`super::plan::extend_sidewalks_to_facades`] runs the paving of a street with a pavement out to
/// its façades on both sides, the one without a pavement of its own as well: what it measures is
/// the street, not the side. The ground beside that side has to be held off that paving the same
/// way as beside a pavement, or it is the raw ground a metre under a paved strip on a fill.
fn paves_to_facades(way: &PlanWay) -> bool {
    !way.footpath && !way.bridge && way.sidewalk_m.iter().any(|w| *w > 0.0)
}

/// Whether a way other than `own`, with a profile and not a footpath, has the edge of its paving
/// within [`PAVED_EDGE_REACH_M`] of the point of `feet`: near enough that the paving the plan draws
/// there may be theirs, the fill of a junction, and not the façade paving of `own`.
fn another_street_near(feet: &[Foot], ways: &[PlanWay], own: usize) -> bool {
    feet.iter().any(|g| {
        let way = &ways[g.way];
        if g.way == own || way.footpath || g.height.is_none() {
            return false;
        }
        let side = side_of(g.lat);
        g.distance - (way.paved_half(side) + way.sidewalk_m[side]) < PAVED_EDGE_REACH_M
    })
}

/// How far out the ground beside the paving of one side of a way is measured from the border the
/// plan draws, in metres: the whole of [`PAVED_EDGE_REACH_M`] beside a pavement, whose paving runs
/// out to the walls of the houses behind it, and the metre or so a junction rounds its fillet with
/// where the way has none. The side of a street without a pavement of its own counts as beside one
/// when the street has a pavement on the other side (see [`paves_to_facades`]): the plan paves
/// both sides out to the walls. Without a pavement the two agree past
/// [`PAVED_EDGE_OPEN_REACH_M`], and the band of the way is what the hold reads there, as it always
/// has been.
fn foot_drawn_out(way: &PlanWay, side: usize, drawn_out: f64) -> f64 {
    if way.sidewalk_m[side] > 0.0 || paves_to_facades(way) || drawn_out <= PAVED_EDGE_OPEN_REACH_M {
        drawn_out
    } else {
        f64::INFINITY
    }
}

/// [`foot_drawn_out`] where the border the plan draws is the one *this* way paves, in metres:
/// [`f64::INFINITY`] where it is the paving of another street.
///
/// The border is measured for the point and not for the way, so a way thirty metres off finds the
/// paving the point stands by nearer than its own band edge and takes it for its own: read off it,
/// the point lay three metres behind a kerb thirty metres away, and that way's fill face and its
/// cut plane were applied behind the kerb of the street the point is actually beside — a wall of
/// ground eleven metres over a pavement, the worst spot of every stage with pavements. What the
/// plan paves past the band of a way is its own façade or the fillet of a junction, and both are
/// inside [`PAVED_EDGE_REACH_M`]; further out than that the border belongs to some other way.
fn foot_drawn_own(way: &PlanWay, side: usize, own_out: f64, drawn_out: f64) -> f64 {
    let drawn = foot_drawn_out(way, side, drawn_out);
    if own_out - drawn > PAVED_EDGE_REACH_M {
        f64::INFINITY
    } else {
        drawn
    }
}

/// Whether the cut plane of `f` says nothing at this vertex, because the ground here is another
/// road's: one whose edge is nearer, and so far above that no bank joins the two levels.
///
/// The high road only keeps the berm it stands on, a metre and a half, and the face between the two
/// drops from there: that is where its retaining wall is built, and the low road is left clear.
/// Read without the distances, a road thirty metres up and twenty metres off dismissed the plane
/// of the low one beside its own shoulder, and the hillside came down over it; read with no
/// dismissal at all, the low plane reached under the shoulder of the high road. A bridge governs
/// no ground: what is under it is the valley's.
fn overruled(f: &Foot, feet: &[Foot], ways: &[PlanWay], config: &HeightConfig) -> bool {
    overruling_near(f, feet, ways, config).is_some()
}

/// How far, in metres, the paving of the road that dismisses the plane of `f` stands from the point
/// of `f`: `None` where no road above has its edge near enough to be the one holding the ground.
fn overruling_near(
    f: &Foot,
    feet: &[Foot],
    ways: &[PlanWay],
    config: &HeightConfig,
) -> Option<f64> {
    /// Level ground the high road keeps beside its edge.
    const UPPER_BERM_M: f64 = 1.5;
    let edge_and_out = |g: &Foot| {
        let way = &ways[g.way];
        let side = side_of(g.lat);
        let sign = if g.lat < 0.0 { -1.0 } else { 1.0 };
        let half = way.paved_half(side);
        let edge = g.height? + carriageway_offset(g.bank, way.oneway, sign * half);
        Some((edge, g.distance - half - way.sidewalk_m[side]))
    };
    let (edge, out) = edge_and_out(f)?;
    feet.iter()
        .filter(|g| g.way != f.way && !ways[g.way].footpath && !ways[g.way].bridge)
        .filter(|g| g.distance <= hold_beside(&ways[g.way], side_of(g.lat)))
        .filter_map(edge_and_out)
        .filter(|(high, near)| {
            *near < out && *near <= UPPER_BERM_M && edge < *high - config.fill_slope * out.max(1.0)
        })
        .map(|(_, near)| near)
        .min_by(f64::total_cmp)
}

/// The distance out the strip of a way is measured from: the border the plan draws where this foot
/// is the one the point stands beside, and its own paved edge where another way's paving is the one
/// that border belongs to.
///
/// The border is read for the point and not for the way, so the pavement of the street a point
/// stands beside is a border a street below reads as its own: measured from it, the lower street
/// held the strip of the upper one with its own plane and pulled the ground fourteen metres down
/// beside that kerb.
fn nearest_then(nearest: bool, own_out: f64, drawn_out: f64) -> f64 {
    if nearest {
        drawn_out
    } else {
        own_out
    }
}

/// Metres past its paving that a road keeps the cut plane of its own edge, even where the fill of a
/// road above comes down beside it: the strip the section draws at the kerb, which the section of a
/// street gives as a verge and, in a village, a pavement on top of it.
const OWN_EDGE_STRIP_M: f64 = 3.0;

/// Whether the cut plane of a road is still what holds the ground `out` metres past its own paving,
/// where the paving of the road that dismissed it stands `near` metres from the point. It is the
/// way's own edge and not the border the plan draws that the strip is measured from: a way below,
/// whose paving the plan draws nearer the point than its own band says, came out holding the strip
/// of the street above it and pulled the ground fourteen metres down beside that street's kerb.
///
/// A road higher up that keeps its own berm dismisses the plane of the low one, and out in the open
/// that is right. Read that way at the edge itself, the fill of the upper road came down onto the
/// pavement of the lower one: the ground stood nine metres over the kerb of a street with the road
/// of the hillside above it fourteen metres away, and thirty metres of its pavement read as ground
/// over the edge. The low road keeps the first metres of its own edge — its verge and its pavement
/// — and there its plane still holds the ground; the face between the two levels rises from the
/// end of that strip, at the berm of the road above, which is where its wall is built.
///
/// Where the two strips overlap — the paving of the road above stands within what the road below
/// keeps — the gap between the two edges is split between them in proportion to what each keeps,
/// so neither takes the whole bank and the face rises in between.
fn own_plane_holds(out: f64, strip: f64, near: Option<f64>) -> bool {
    let Some(near) = near else { return true };
    let split = if near >= strip {
        strip
    } else {
        strip * strip / (strip + near)
    };
    out <= split.max(0.0)
}

/// Highest the ground `p` may stand at, beside the paving of the ways of `feet`: the lowest of
/// the cut slopes off their paving edges.
///
/// The paving of a junction is drawn as a blend of the profiles of the ways that meet there, and
/// that blend climbs a metre or so over the last metre to the edge of a way that runs above the
/// one being walked. Taking the ceiling off the blend alone let the ground follow it up over the
/// edge of the lower way: a bank of ground standing on the paving. The edge of a way is its own
/// profile at its own width, and the blend may only lower it, so the ceiling is taken off the
/// lower of the two.
fn ground_ceiling_beside(
    feet: &[Foot],
    ways: &[PlanWay],
    config: &HeightConfig,
    blended: Option<f64>,
    terrain: f64,
    drawn_out: f64,
) -> Option<f64> {
    let mut ceiling: Option<f64> = None;
    // The ceiling of the feet whose own band edge is behind the paving of a junction: the ground
    // beside them leaves that paving and not their edge, and it may not stand over that cut plane
    // either, so the two are both read and the lower one is the ceiling.
    let mut behind_paving: Option<f64> = None;
    for f in feet {
        let way = &ways[f.way];
        if way.footpath {
            continue;
        }
        let side = side_of(f.lat);
        let start = way.paved_half(side) + way.sidewalk_m[side];
        let held_to = hold_beside(way, side);
        if f.distance > held_to {
            continue;
        }
        let lift = if way.sidewalk_m[side] > 0.0 { kerb_of(way) } else { 0.0 };
        let sign = if f.lat < 0.0 { -1.0 } else { 1.0 };
        let own_edge = f.height.map_or(f64::INFINITY, |height| {
            height + carriageway_offset(f.bank, way.oneway, sign * way.paved_half(side))
        });
        // How far out the vertex stands from the paving: the band of the way says one thing and
        // the border the plan draws another, and it is the drawn one the ground leaves. A vertex
        // inside the paving is at it, whatever its band says.
        let own_out = f.distance - start;
        let drawn = foot_drawn_own(way, side, own_out, drawn_out);
        let out = own_out.min(drawn);
        // Whether this is the way the point stands beside: the border the plan draws is the
        // pavement of the nearest street, and another way may be nearer than this one.
        let nearest = feet
            .iter()
            .filter(|g| !ways[g.way].footpath)
            .all(|g| g.way == f.way || f.distance <= g.distance);
        // Where the plan paves past the band of this way, the edge the ground leaves is the paving
        // of a junction and not the edge of this way: its own plane is not what the ground comes
        // off, and taken from it the bank a switchback fills between its two arms sank a metre
        // under the ramp, a wall where the two were flush.
        if own_out - drawn > PAVED_BAND_SLACK_M {
            // The paving of the fill is the blend of the ways under it, and that is the height the
            // ground beside it leaves from. Out past the reach of that blend there is no paving
            // surface to read, and beside a pavement the edge of this way, taken from its own
            // plane, is what holds the ground instead: without it the foot said nothing at all out
            // there and the raw hillside came back over the pavement the plan had run out to the
            // walls of its houses.
            // The paving of the fill is the blend of the ways under it, and the blend may sit
            // below this way's own plane where a lower street carries nearly all of its weight —
            // at a village junction the two levels are metres apart. Taken from the blend alone
            // the ceiling was a plane under the paving, and a ground held at it was a hole beside
            // a kerb of the street above: the fill is what the street stands on, so the blend is
            // only allowed to raise the edge here, never to sink it under the way's own.
            let edge = match blended {
                // The blend raises this way's edge only where this foot is the nearest one to
                // its centreline: there the point stands in this way's paving and the fill is
                // its own. Where another way's centreline is nearer, the point belongs to that
                // way, and a blend carried by a higher neighbour must not lift this way's cut
                // plane over the lower road's edge. Neither is it this way's junction when the
                // blend stands at another level: a road passing above carries it.
                Some(blend) => {
                    let same_level = blend - own_edge <= PASSER_LEVEL_M;
                    let base = if nearest && same_level { blend.max(own_edge) } else { own_edge };
                    Some(base + lift)
                }
                // No blend reaches out here, and the paving the point stands beside is still the
                // one the plan drew: the edge it leaves is this way's own, whatever the way has
                // along it. Read as nothing at all there, the ground beside the paving of a road
                // in the open — a junction that paves a strip past its band, the apron of a house,
                // the kerb of a street met at right angles — was the raw hillside, which stood its
                // metres over the stones a metre behind the edge.
                None if drawn.is_finite() || way.sidewalk_m[side] > 0.0 || paves_to_facades(way) => {
                    Some(own_edge + lift)
                }
                None => None,
            };
            if let Some(edge) = edge {
                let mut allowed = ground_beside_edge(edge, out, config);
                allowed = meet_the_hill(allowed, out, held_to - start, terrain);
                let strip = way.sidewalk_m[side] + f.verge.clamp(0.0, OWN_EDGE_STRIP_M);
                let held = own_out.min(nearest_then(nearest, own_out, out));
                if own_plane_holds(held, strip, overruling_near(f, feet, ways, config)) {
                    behind_paving = Some(behind_paving.map_or(allowed, |c: f64| c.min(allowed)));
                }
            }
            continue;
        }
        let edge = own_edge + lift;
        // Inside the paved band of a way, its own surface is the way's plane, crown and all: the
        // edge of a way is lower than its middle, and a vertex of the strip a junction fills that
        // lies inside a band may not be pulled under the plane the car drives on.
        let surface = f.height.map_or(f64::INFINITY, |height| {
            let half = paved_half_at(way, f.lat);
            height + carriageway_offset(f.bank, way.oneway, f.lat.clamp(-half, half))
        }) + lift;
        let allowed = if out <= 0.0 {
            surface
        } else {
            ground_beside_edge(edge, out, config)
        };
        // Behind a pavement or in the open, the cut reaches out to the hill or to the end of its
        // reach, and there it has to join the hill instead of standing over it.
        let allowed = meet_the_hill(allowed, out, held_to - start, terrain);
        // A second level far below this way has a cut plane of its own, and reached over the
        // whole hold it lay under this way's shoulder where the two cross in plan: the ground
        // beside the high edge sank to the low plane. Inside its own band a way's plane always
        // counts.
        let strip = way.sidewalk_m[side] + f.verge.clamp(0.0, OWN_EDGE_STRIP_M);
        let held = own_out.min(nearest_then(nearest, own_out, out));
        if out <= 0.0 || own_plane_holds(held, strip, overruling_near(f, feet, ways, config)) {
            ceiling = Some(ceiling.map_or(allowed, |current: f64| current.min(allowed)));
        }
    }
    // The ground may not stand over the cut plane of the way it stands beside. A second road at
    // a very different level has a plane of its own, and taken over the whole hold it pulls the
    // ground under the edge of the first: the low road's cut plane lay metres under the high
    // road's shoulder where the two cross in plan, and the verge beside the high carriageway
    // sank to it. The plane of a way that stands behind the paving of a junction is the tighter
    // of the two, exactly as its bank is. Read the other way round — the plane of the way at its
    // own edge taking the place of that one whenever a way at its own edge exists — a road
    // twenty metres off with nothing built on that side let the roof of a street's pavement
    // open by seventeen metres, and the ground rose between the two.
    match (ceiling, behind_paving) {
        (Some(ceiling), Some(behind)) => Some(ceiling.min(behind)),
        (Some(ceiling), None) => Some(ceiling),
        (None, behind) => behind,
    }
}

/// Highest the ground may stand `out` metres out from the paved edge of a road in the open, when
/// the cut through it is `allowed` up to there and the hill itself is at `terrain`.
///
/// Where the cut meets the hill the ground is the hill's and nothing here matters. Where it does
/// not meet it before the end of its reach, the ground climbs back to the hill over the last
/// [`SIDE_CUT_MEET_M`] of the hold `held_to` instead of dropping from the face to the raw hillside
/// in one step. The climb back is eased at both ends, so it leaves the face and arrives at the
/// hill without an edge of its own.
fn meet_the_hill(allowed: f64, out: f64, held_to: f64, terrain: f64) -> f64 {
    let gap = terrain - allowed;
    if gap <= 0.0 || held_to <= SIDE_CUT_MEET_M {
        return allowed;
    }
    let t = ((out - (held_to - SIDE_CUT_MEET_M)) / SIDE_CUT_MEET_M).clamp(0.0, 1.0);
    allowed + gap * t * t * (3.0 - 2.0 * t)
}

/// Lowest the ground may stand beside the paving of a way: the level verge of the section and
/// then the face of the fill that carries the way over the ground, eased back into it over the
/// last [`SIDE_CUT_MEET_M`] of its hold.
///
/// Any way holds the ground beside it down as well as up, exactly as it holds it up at the cut
/// slope. Off the edge of a road on a hillside the ground falls away at one or two metres per
/// metre, far steeper than the face earth stands at, so the fill of the section never meets it
/// inside the verge the plan draws — and past that verge there is nothing of the section left to
/// shape the ground with, because the verge is drawn to the end of the section. The raw hillside
/// came back four metres under the kerb at the first metre of a street, and a road with no verge
/// beside it at all — the last metres before an abutment, the strip a dropped sliver leaves — had
/// no face either: its edge was the head of a wall of ground, a cliff the wheels drop off. Carrying
/// the face of the fill out to the same reach as the cut, and easing it into the ground there,
/// leaves the embankment the section asks for and no step beside the paving.
///
/// Only the fills: over the edge is the cut's to hold, with the ditch the section cuts for it.
fn ground_floor_beside(
    feet: &[Foot],
    ways: &[PlanWay],
    config: &HeightConfig,
    blended: Option<f64>,
    terrain: f64,
    drawn_out: f64,
) -> Option<f64> {
    // Every fill this vertex asks for, with how far out its own edge stands: the ground is
    // held by the nearest edge in metres. A fill face measured from a way further off than
    // another road's edge stands over that road — a bank fifteen metres high over the low
    // carriageway where the high road crosses in plan.
    let mut fills: Vec<(f64, f64)> = Vec::new();
    for f in feet {
        let way = &ways[f.way];
        let Some(height) = f.height else { continue };
        if way.footpath || way.bridge {
            continue;
        }
        let side = side_of(f.lat);
        // Past an open end of a road there is no verge: the ground a few metres beyond the end of
        // the face is the one the road crosses, not the one it stands on, and a fill wrapped round
        // the end would stand over the valley beside an abutment.
        if f.ext > 0.0 && way.sidewalk_m[side] <= 0.0 {
            continue;
        }
        let start = way.paved_half(side) + way.sidewalk_m[side];
        let reach = hold_beside(way, side) - start;
        let own_out = f.distance - start;
        let out = own_out.min(foot_drawn_own(way, side, own_out, drawn_out));
        // The side of a street without a pavement of its own is held where the plan paved it out
        // to the houses all the same: behind that paving the verge of the section is gone, and
        // the ground on a fill was the raw ground a metre and more under the paved strip. Where
        // nothing is paved past its band that side is the verge's, as on any road in the open.
        // With another street that near, the paving past the band is the fill of their junction
        // and not this street's own: held at this street's level it stood over the edge of the
        // other one wherever the two are at different heights.
        if way.sidewalk_m[side] <= 0.0
            && paves_to_facades(way)
            && (own_out - out <= PAVED_BAND_SLACK_M || another_street_near(feet, ways, f.way))
        {
            continue;
        }
        let sign = if f.lat < 0.0 { -1.0 } else { 1.0 };
        let own_edge = height + carriageway_offset(f.bank, way.oneway, sign * way.paved_half(side));
        // The kerb of a pavement lifts the stones a step over the road, and the fill leaves that
        // edge. A road in the open has no kerb: its fill leaves the edge of the asphalt itself.
        let lift = if way.sidewalk_m[side] > 0.0 || paves_to_facades(way) {
            kerb_of(way)
        } else {
            0.0
        };
        // The fill leaves each way's own edge, never the blend of a junction: where two levels
        // cross, the blend sits between them, and read off it the fill of the upper way started
        // metres under its own edge — the hole beside the carriageway a crossing road opened —
        // while the lower way's fill climbed to the blend over its own edge.
        let edge = own_edge + lift;
        // The ground over the edge is the cutting's: a fill is what the street stands on.
        if terrain > edge - 0.02 {
            continue;
        }
        if out > reach {
            continue;
        }
        let berm = fill_berm_at(f.verge, config);
        let face = edge - config.fill_slope * (out - berm).max(0.0);
        let allowed = meet_the_hill(face, out, reach, terrain);
        fills.push((own_out, allowed));
    }
    // The fill of the nearest edge in metres holds the ground; a nearer edge that holds
    // nothing here (a pavement side the facade rule already skipped, a cut) leaves the fill
    // to this way, as it always has. No fill may lift the ground over the cut plane of a low
    // road nearer than the high one: its face stood over the low carriageway where the two
    // cross in plan.
    let cut_cap = feet
        .iter()
        .filter(|f| f.height.is_some() && !ways[f.way].footpath)
        .filter(|f| !overruled(f, feet, ways, config))
        .filter_map(|f| {
            let way = &ways[f.way];
            let side = side_of(f.lat);
            let start = way.paved_half(side) + way.sidewalk_m[side];
            if f.distance > hold_beside(way, side) {
                return None;
            }
            let own_out = f.distance - start;
            let out = own_out.min(foot_drawn_own(way, side, own_out, drawn_out));
            let sign = if f.lat < 0.0 { -1.0 } else { 1.0 };
            f.height.map(|height| {
                let lift = if way.sidewalk_m[side] > 0.0 { kerb_of(way) } else { 0.0 };
                let edge = height
                    + carriageway_offset(f.bank, way.oneway, sign * way.paved_half(side))
                    + lift;
                ground_beside_edge(edge, out, config)
            })
        })
        .fold(f64::INFINITY, f64::min);
    fills
        .into_iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, allowed)| allowed.min(cut_cap))
}

/// Highest the ground may be `out` metres out from the edge of a street's paving.
fn ground_beside_edge(edge: f64, out: f64, config: &HeightConfig) -> f64 {
    edge + config.side_cut_slope * (out - SIDE_HOLD_M).max(0.0)
}

/// Width of the level verge of a fill on a way whose verge is `verge_m` wide: the configured
/// width, shortened so that a talud of at least [`MIN_TALUD_M`] is always left behind it.
pub fn fill_berm_at(verge_m: f64, config: &HeightConfig) -> f64 {
    config.fill_berm_m.min((verge_m - MIN_TALUD_M).max(0.0))
}

/// Smooth step from `0` to `1` over `t` in `0..1`, clamped outside.
fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}


/// Narrowest and widest verge the terrain can ask for.
const VERGE_MIN_M: f64 = 2.5;
const VERGE_MAX_M: f64 = 25.0;

/// Distance from the paved edge to the far lip of the ditch, or 0 when the section has none.
fn ditch_room(slopes: &crate::cross_section::VergeConfig) -> f64 {
    if slopes.ditch_depth_m > 0.0 {
        DITCH_ROOM_M
    } else {
        0.0
    }
}

/// Narrowest verge that holds the ditch of the section and a talud behind it: with less, the
/// talud left past the ditch would be a cliff.
fn narrowest_verge(slopes: &crate::cross_section::VergeConfig) -> f64 {
    let ditch = ditch_room(slopes);
    VERGE_MIN_M.max(ditch + if ditch > 0.0 { MIN_TALUD_M } else { 0.0 })
}
/// Along a way, the verge width is widened to the widest within this distance and then
/// averaged over it, so it changes gradually instead of in steps.
const VERGE_SMOOTH_M: f64 = 10.0;

/// Sets the verge width of every way, point by point, to where its talud meets the terrain:
/// from the shoulder edge, along the level verge of a fill and then down at the fill slope (the
/// embankment), or up at the cut slope (a cutting), until it reaches the ground, on whichever side
/// needs more. A road on a high embankment or in a deep cutting gets a wide talud at a slope that
/// stands up, instead of a fixed 2.5 m that turns into a cliff.
pub fn adapt_verges(ways: &mut [PlanWay], ground: &dyn TerrainSampler, slopes: &crate::cross_section::VergeConfig) {
    let ditch = ditch_room(slopes);
    let narrowest = narrowest_verge(slopes);
    for way in ways.iter_mut() {
        let n = way.points.len();
        if way.footpath || way.bridge || n < 2 || way.heights.len() != n {
            continue;
        }
        let raw: Vec<f64> = (0..n)
            .map(|i| {
                let (a, b) = (way.points[i.saturating_sub(1)], way.points[(i + 1).min(n - 1)]);
                let (tx, tz) = (b[0] - a[0], b[1] - a[1]);
                let len = (tx * tx + tz * tz).sqrt().max(1e-9);
                let normal = [-tz / len, tx / len];
                let p = way.points[i];
                // Height at the shoulder edge: the profile with the crown's fall.
                let edge = way.heights[i] - crate::cross_section::CROWN_SLOPE * way.carriageway_m * 0.5;
                let reach = |side: f64| -> f64 {
                    // The talud starts past everything paved on that side: shoulder, parking.
                    let start = way.paved_half(if side < 0.0 { 0 } else { 1 });
                    let at = |d: f64| {
                        let o = side * (start + d);
                        ground.sample_height(p[0] + normal[0] * o, p[1] + normal[1] * o)
                    };
                    let fill = edge >= at(0.0);
                    // In a cut the ditch takes the first metres of the verge and the talud climbs
                    // from its far lip, so the talud starts there and the verge has to be wide
                    // enough to hold one behind the ditch. In a fill the level verge comes first,
                    // and the embankment falls from its far edge.
                    let from = if fill { slopes.fill_berm_m } else { ditch };
                    let mut d = from.max(0.5);
                    while d <= VERGE_MAX_M {
                        let talud = if fill {
                            edge - slopes.fill_slope * (d - from)
                        } else {
                            edge + slopes.cut_slope * (d - from)
                        };
                        let g = at(d);
                        if (fill && talud <= g) || (!fill && talud >= g) {
                            return d;
                        }
                        d += 0.5;
                    }
                    VERGE_MAX_M
                };
                (reach(1.0).max(reach(-1.0)) + 0.5).clamp(narrowest, VERGE_MAX_M)
            })
            .collect();
        // Along the way: widest within reach, then the mean, so the outline flows.
        let mut along = vec![0.0; n];
        for i in 1..n {
            let (a, b) = (way.points[i - 1], way.points[i]);
            along[i] = along[i - 1] + ((b[0] - a[0]).squared() + (b[1] - a[1]).squared()).sqrt();
        }
        let along = &along;
        let window = |i: usize| (0..n).filter(move |&j| (along[j] - along[i]).abs() <= VERGE_SMOOTH_M);
        let widened: Vec<f64> = (0..n)
            .map(|i| window(i).map(|j| raw[j]).fold(narrowest, f64::max))
            .collect();
        way.verge_widths = (0..n)
            .map(|i| {
                let (sum, count) = window(i).fold((0.0, 0usize), |(s, c), j| (s + widened[j], c + 1));
                sum / count.max(1) as f64
            })
            .collect();
    }
}

/// Height of the road surface at every vertex, for the decks: the triangles of class
/// [`SurfaceClass::Deck`] are drawn a second time with these heights, on top of the ground.
/// At the abutments the deck's vertices are the road's own, so deck and road meet exactly.
pub fn deck_heights(
    mesh: &PlanMesh,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
) -> Vec<f64> {
    let index = WayIndex::new(ways, config.junction_reach_m);
    mesh.vertices
        .iter()
        .map(|&p| {
            road_height(&index.feet(p), ways, config)
                .unwrap_or_else(|| ground.sample_height(p[0], p[1]))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::mesh::{triangulate, MeshConfig};
    use super::super::plan::{build_plan, PlanConfig};
    use super::*;

    fn road(points: &[PlanPoint], heights: &[f64]) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: heights.to_vec(),
            footpath: false,
            kind: crate::types::HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: crate::types::MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 1.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    /// A straight road on an embankment 4 m above flat ground: the carriageway falls 2 % from
    /// the crown to each edge, the shoulder carries on that plane, the level verge of the fill runs
    /// on at the road's own height, the embankment falls from there at the fill slope, and its toe
    /// sits on the ground.
    #[test]
    fn an_embankment_goes_from_the_profile_to_the_ground() {
        let config = HeightConfig::default();
        let ways = [road(&[[-80.0, 0.0], [80.0, 0.0]], &[4.0, 4.0])];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-50.0, -40.0, 50.0, 40.0], &MeshConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &config);
        let edge = 4.0 - 0.02 * 4.0;
        let berm = 4.0 + fill_berm_at(3.0, &config);
        let mut on_the_face = 0;
        for (v, p) in mesh.vertices.iter().enumerate() {
            let off = p[1].abs();
            let h = heights[v];
            if off <= 4.0 + 1e-6 {
                let want = 4.0 - 0.02 * off;
                assert!((h - want).abs() < 1e-6, "paved vertex at {p:?}: {h} vs {want}");
            } else {
                // The level verge at the road's own height, then the face of the fill, out to the
                // toe it cuts in the ground. The face goes on past the verge the plan draws: a
                // road in the open holds the ground under its edge itself, so the fill is built
                // wherever the ground is below it and not only inside the band.
                let want = if off <= berm {
                    edge
                } else {
                    (edge - config.fill_slope * (off - berm)).max(0.0)
                };
                assert!((h - want).abs() < 0.05, "talud vertex at {p:?}: {h} vs {want}");
                if want > 0.0 {
                    on_the_face += 1;
                }
            }
        }
        // The face of the fill is meshed, not one triangle from the level verge to its far edge:
        // the graded ground beside the borders is what puts vertices on it.
        assert!(on_the_face >= 8, "{on_the_face} vertices on the face of the fill");
    }

    /// A piece of the route that ends twenty metres down the road, with a verge as wide as the
    /// hill asks for, says nothing about the asphalt of a street: it opened a pit in it.
    #[test]
    fn a_street_does_not_sink_to_a_piece_of_the_route_far_below() {
        let street = road(&[[0.0, 0.0], [80.0, 0.0]], &[98.5, 98.5]);
        let mut route = road(&[[-100.0, 0.0], [-20.0, 0.0]], &[97.0, 97.0]);
        route.on_route = true;
        route.verge_m = 25.0;
        let ways = [street, route];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [0.0, -10.0, 60.0, 10.0], &MeshConfig::default());
        let heights = vertex_heights(&mesh, &ways, &|_: f64, _: f64| 97.0, &HeightConfig::default());
        let mut seen = 0;
        for (t, tri) in mesh.triangles.iter().enumerate() {
            if mesh.classes[t] != Some(SurfaceClass::Carriageway) {
                continue;
            }
            for &v in tri {
                let (p, h) = (mesh.vertices[v as usize], heights[v as usize]);
                assert!((h - 98.5).abs() < 0.2, "a pit in the street at {p:?}: {h:.2}");
                seen += 1;
            }
        }
        assert!(seen > 20);
    }

    /// The ground between two lanes at one height is as high as they are, whatever the hill does.
    #[test]
    fn the_strip_between_two_lanes_is_not_a_trench() {
        let mut ways = [
            road(&[[-80.0, 0.0], [80.0, 0.0]], &[100.0, 100.0]),
            road(&[[-80.0, 11.0], [80.0, 11.0]], &[100.0, 100.0]),
        ];
        // Wide enough for the section to dig a ditch in it.
        ways.iter_mut().for_each(|w| w.verge_m = 8.0);
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-40.0, 3.0, 40.0, 8.0], &MeshConfig::default());
        for ground in [95.0, 104.0] {
            let sampler = move |_: f64, _: f64| ground;
            let heights = vertex_heights(&mesh, &ways, &sampler, &HeightConfig::default());
            for (p, h) in mesh.vertices.iter().zip(&heights) {
                assert!((h - 99.92).abs() < 0.05, "{h:.2} at {p:?} with the hill at {ground}");
            }
        }
    }

    /// A lane two metres below the route, with three metres of ground between them, is flat at its
    /// own height; where the two bands touch, the route's edge is the route's.
    #[test]
    fn a_lane_beside_the_route_keeps_its_height_when_there_is_ground_between() {
        let sag = |z: f64| {
            let mut route = road(&[[-80.0, 0.0], [80.0, 0.0]], &[100.0, 100.0]);
            route.on_route = true;
            let ways = [route, road(&[[-80.0, z], [80.0, z]], &[98.0, 98.0])];
            let mut mesh = PlanMesh::default();
            mesh.vertices = vec![[0.0, z - 3.5], [1.0, z], [0.0, z + 3.5]];
            mesh.triangles = vec![[0, 1, 2]];
            mesh.classes = vec![Some(SurfaceClass::Carriageway)];
            let ground = |_: f64, _: f64| 98.0;
            vertex_heights(&mesh, &ways, &ground, &HeightConfig::default())
        };
        for h in sag(11.0) {
            assert!((h - 98.0).abs() < 0.15, "the lane is lifted to the route: {h:.2}");
        }
        assert!(sag(7.0)[0] > 99.5, "the wall came inside the lane of the route");
    }

    /// Paving between two roads ten metres apart in height is the face from one edge to the other:
    /// it only goes down on the way to the low road, so it can never be a pit beside the high one.
    #[test]
    fn paving_between_two_levels_never_sinks_beside_the_high_road() {
        let ways = [
            road(&[[-80.0, 0.0], [80.0, 0.0]], &[100.0, 100.0]),
            road(&[[-80.0, 14.0], [80.0, 14.0]], &[90.0, 90.0]),
        ];
        // The edges stand at z = 4 and z = 10.
        let steps: Vec<f64> = (0..9).map(|i| 4.6 + 0.6 * f64::from(i)).collect();
        let mut mesh = PlanMesh::default();
        for &z in &steps {
            mesh.vertices.extend([[0.0, z], [1.0, z]]);
        }
        for i in 0..steps.len() as u32 - 1 {
            mesh.triangles.push([2 * i, 2 * i + 1, 2 * i + 3]);
            mesh.triangles.push([2 * i, 2 * i + 3, 2 * i + 2]);
        }
        mesh.classes = vec![Some(SurfaceClass::Carriageway); mesh.triangles.len()];
        let ground = |_: f64, _: f64| 90.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &HeightConfig::default());
        for (i, &z) in steps.iter().enumerate() {
            let want = 100.0 - 10.0 * (z - 4.0) / 6.0;
            assert!((heights[2 * i] - want).abs() < 0.2, "{:.2} at z {z:.1}, not {want:.2}", heights[2 * i]);
        }
    }

    /// Slope of earth the fill stands at, as the ground audit reads it (`FILL_SLOPE_MAX`).
    const FILL_SLOPE_MAX_TEST: f64 = 0.7;

    /// A road whose plan draws no verge beside it — the last metres before an abutment, the strip a
    /// dropped sliver leaves — still holds the ground under its edge: the section's fill, with its
    /// level verge and its face, out to the toe.
    ///
    /// Without it the edge of the asphalt was the head of a wall of ground a dozen metres high: the
    /// ground beside it was the raw hillside the moment the verge stopped, and a car that leaves
    /// the road by one metre falls into the hole instead of finding a shoulder and an embankment.
    #[test]
    fn a_road_with_no_verge_beside_it_still_holds_the_ground_on_a_fill() {
        let config = HeightConfig::default();
        let mut way = road(&[[-80.0, 0.0], [80.0, 0.0]], &[100.0, 100.0]);
        way.verge_m = 0.0;
        let ways = [way];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-50.0, -40.0, 50.0, 40.0], &MeshConfig::default());
        // Twelve metres of fill: the ground lies well under the edge on both sides.
        let ground = |_: f64, _: f64| 88.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &config);
        // The road runs along x at z = 0, so the distance to its edge is the distance to the
        // centreline less half its paved band (3 m of carriageway and 1 m of shoulder).
        let edge = 100.0 - crate::cross_section::CROWN_SLOPE * 4.0;
        let mut checked = 0;
        for (v, p) in mesh.vertices.iter().enumerate() {
            let off = p[1].abs() - 4.0;
            if off <= 0.02 || off > 1.0 {
                continue;
            }
            let h = heights[v];
            // A berm and then the fill slope: no vertex of the first metre is deeper than the
            // face earth stands at, and none of them is the raw valley floor.
            assert!(
                h >= edge - FILL_SLOPE_MAX_TEST * off - 0.02,
                "ground {h:.2} at {off:.2} m from the edge of {edge:.2} m is a cliff"
            );
            assert!(h > 88.0, "the fill was not built at all: {h:.2} m");
            checked += 1;
        }
        assert!(checked >= 6, "{checked} ground vertices in the first metre");
        // Out past the toe the ground is the hill again, not a plateau of fill.
        let far = mesh
            .vertices
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1].abs() - 34.0).abs() < 1.5)
            .map(|(v, _)| heights[v])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(far <= 88.0 + 1e-6, "ground {far:.2} m out at the end of the fill");
    }

    /// A road reaching a bridge: the ground beside the approach holds its fill up to the abutment,
    /// and past the abutment it is the valley the deck crosses and nothing is filled there.
    #[test]
    fn an_approach_to_a_bridge_keeps_its_fill_up_to_the_abutment() {
        let config = HeightConfig::default();
        let approach = road(&[[-80.0, 0.0], [0.0, 0.0]], &[100.0, 100.0]);
        let mut deck = road(&[[0.0, 0.0], [120.0, 0.0]], &[100.0, 100.0]);
        deck.bridge = true;
        let ways = [approach, deck];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-90.0, -40.0, 130.0, 40.0], &MeshConfig::default());
        // The valley the deck crosses starts six metres before the abutment.
        let ground = |x: f64, _z: f64| if x > -6.0 { 88.0 } else { 100.0 };
        let heights = vertex_heights(&mesh, &ways, &ground, &config);
        let edge = 100.0 - crate::cross_section::CROWN_SLOPE * 4.0;
        let mut on_the_approach = 0;
        let mut past_the_abutment = 0;
        for (v, p) in mesh.vertices.iter().enumerate() {
            let off = p[1].abs() - 4.0;
            if off <= 0.02 || off > 1.0 {
                continue;
            }
            let h = heights[v];
            if (-8.0..-0.5).contains(&p[0]) {
                assert!(
                    h >= edge - FILL_SLOPE_MAX_TEST * off - 0.02,
                    "the fill of the approach is missing at ({:.1}, {:.1}): {h:.2} m",
                    p[0],
                    p[1]
                );
                on_the_approach += 1;
            } else if (1.0..4.0).contains(&p[0]) {
                assert!(
                    (h - 88.0).abs() < 1e-6,
                    "the ground past the abutment must be the valley, not a fill: {h:.2} at ({:.1}, {:.1})",
                    p[0],
                    p[1]
                );
                past_the_abutment += 1;
            }
        }
        assert!(on_the_approach >= 6, "{on_the_approach} vertices on the approach");
        assert!(past_the_abutment >= 4, "{past_the_abutment} vertices past the abutment");
    }

    /// A tight rural curve is superelevated: in the middle of the curve the inner edge is lower
    /// than the outer one by about the 8 % the norm gives such a radius.
    #[test]
    fn a_tight_curve_leans_into_the_bend() {
        // An arc of radius 80 m through the origin, heading east and bending north round the
        // centre (0, -80).
        let r = 80.0;
        let centre = [0.0, -r];
        let pts: Vec<PlanPoint> = (0..=60)
            .map(|i| {
                let a = (i as f64 - 30.0) * 0.03;
                [r * a.sin(), centre[1] + r * a.cos()]
            })
            .collect();
        let flat = vec![10.0; pts.len()];
        let ways = [road(&pts, &flat)];
        let mid = pts[30];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(
            &plan,
            [mid[0] - 30.0, mid[1] - 30.0, mid[0] + 30.0, mid[1] + 30.0],
            &MeshConfig::default(),
        );
        let ground = |_: f64, _: f64| 10.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &HeightConfig::default());
        // Paved vertices near the middle of the curve, split by their distance to the centre.
        let mut inner = Vec::new();
        let mut outer = Vec::new();
        for (v, p) in mesh.vertices.iter().enumerate() {
            if (p[0] - mid[0]).abs() > 6.0 {
                continue;
            }
            let d = ((p[0] - centre[0]).squared() + (p[1] - centre[1]).squared()).sqrt() - r;
            if (2.5..=3.0).contains(&d) {
                outer.push(heights[v]);
            } else if (-3.0..=-2.5).contains(&d) {
                inner.push(heights[v]);
            }
        }
        assert!(!inner.is_empty() && !outer.is_empty(), "no edge vertices found");
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let lean = mean(&outer) - mean(&inner);
        // 8 % over about 5.5 m between the probes is 0.44 m; smoothing along the curve and
        // the probe band leave a margin.
        assert!(lean > 0.3, "outer edge only {lean:.3} m above the inner one");
    }

    /// A road 10 m up on an embankment gets a level verge and a talud as wide as the fill slope
    /// needs to reach the ground (3H:2V: about 15 m plus the level strip), not a 2.5 m cliff; a
    /// road at ground level keeps the narrowest verge, which holds the ditch of the section and a
    /// talud behind it.
    #[test]
    fn the_verge_widens_to_meet_the_ground() {
        let slopes = crate::cross_section::VergeConfig::default();
        let ground = |_: f64, _: f64| 0.0;
        let mut ways = [
            road(&[[-80.0, 0.0], [0.0, 0.0], [80.0, 0.0]], &[10.0, 10.0, 10.0]),
            road(&[[-80.0, 200.0], [0.0, 200.0], [80.0, 200.0]], &[0.05, 0.05, 0.05]),
        ];
        adapt_verges(&mut ways, &ground, &slopes);
        let high = ways[0].verge_at(1);
        let edge = 10.0 - 0.02 * 3.0;
        let want = slopes.fill_berm_m + edge / slopes.fill_slope;
        assert!((high - want).abs() < 1.5, "embankment verge {high:.1} m, want about {want:.1}");
        // A flat road keeps the narrowest verge: the one that holds the ditch and a talud.
        let least = narrowest_verge(&slopes);
        assert!(
            (ways[1].verge_at(1) - least).abs() < 1e-9,
            "flat verge {}",
            ways[1].verge_at(1)
        );

        // And the talud in the mesh runs down at about that slope, with no cliff.
        let plan = build_plan(&ways[..1], &PlanConfig::default());
        let mesh = triangulate(&plan, [-40.0, -40.0, 40.0, 40.0], &MeshConfig::default());
        let heights = vertex_heights(&mesh, &ways[..1], &ground, &HeightConfig::default());
        for (t, tri) in mesh.triangles.iter().enumerate() {
            if mesh.classes[t] != Some(SurfaceClass::Verge) {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (tri[k] as usize, tri[(k + 1) % 3] as usize);
                let (pa, pb) = (mesh.vertices[a], mesh.vertices[b]);
                let run = ((pa[0] - pb[0]).squared() + (pa[1] - pb[1]).squared()).sqrt();
                let rise = (heights[a] - heights[b]).abs();
                assert!(rise <= 0.8 * run + 0.05, "talud edge {pa:?}-{pb:?}: {rise:.2} over {run:.2} m");
            }
        }
    }

    /// At a narrow fork the road that leaves climbs away on its own profile, and the route keeps
    /// its surface: along the route's centreline the other road moves it by centimetres at most.
    #[test]
    fn the_route_keeps_its_surface_at_a_fork() {
        let mut route = road(&[[-100.0, 0.0], [0.0, 0.0], [100.0, 0.0]], &[10.0, 10.0, 10.0]);
        route.on_route = true;
        let branch = road(&[[0.0, 0.0], [100.0, 14.0]], &[10.0, 13.0]);
        let ways = [route, branch];
        let index = WayIndex::new(&ways, HeightConfig::default().junction_reach_m);
        for k in 0..60 {
            let x = k as f64;
            let h = road_height(&index.feet([x, 0.0]), &ways, &HeightConfig::default()).unwrap();
            assert!((h - 10.0).abs() < 0.03, "route centreline at x={x}: {h:.3} m");
        }
    }

    /// Where the route changes its section on a slope it is cut into two chains, and past the
    /// joint each carries on at its own grade: no crease across the lane.
    #[test]
    fn the_route_keeps_its_grade_where_its_section_changes() {
        let mut low = road(&[[-60.0, 0.0], [0.0, 0.0]], &[0.0, 6.0]);
        low.on_route = true;
        let mut high = road(&[[0.0, 0.0], [60.0, 0.0]], &[6.0, 12.0]);
        high.on_route = true;
        high.carriageway_m = 5.0;
        let ways = [low, high];
        let config = HeightConfig::default();
        let index = WayIndex::new(&ways, config.junction_reach_m);
        for k in -20..=20 {
            let x = 0.25 * f64::from(k);
            let h = road_height(&index.feet([x, 0.0]), &ways, &config).unwrap();
            assert!((h - (6.0 + 0.1 * x)).abs() < 0.01, "centreline at x={x}: {h:.3} m");
        }
    }

    /// The profile is followed along the road, and a junction blends the two profiles without a
    /// step: neighbouring paved vertices never differ by more than the slope allows.
    #[test]
    fn a_junction_blends_the_profiles_without_steps() {
        let ways = [
            road(&[[-80.0, 0.0], [0.0, 0.0], [80.0, 0.0]], &[0.0, 2.0, 4.0]),
            road(&[[0.0, 0.0], [0.0, 80.0]], &[2.0, 6.0]),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-50.0, -40.0, 50.0, 50.0], &MeshConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &HeightConfig::default());
        for (t, tri) in mesh.triangles.iter().enumerate() {
            if !matches!(mesh.classes[t], Some(SurfaceClass::Carriageway)) {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (tri[k] as usize, tri[(k + 1) % 3] as usize);
                let (pa, pb) = (mesh.vertices[a], mesh.vertices[b]);
                let run = ((pa[0] - pb[0]).squared() + (pa[1] - pb[1]).squared()).sqrt();
                let rise = (heights[a] - heights[b]).abs();
                // The profiles climb 5 % at most, but they climb in different directions: in the
                // kerb fillet the surface has to twist from one to the other, which costs about
                // 10 % here. A step would show as a much steeper edge.
                assert!(rise <= 0.15 * run + 0.02, "edge {pa:?}-{pb:?}: rise {rise:.3} over {run:.2} m");
            }
        }
    }

    /// Splitting a sloped curved way at a junction node produces the exact same heights and
    /// superelevation as keeping it as a single continuous way.
    #[test]
    fn split_curved_ways_match_continuous_way() {
        let r = 80.0;
        let centre = [0.0, -r];
        let pts: Vec<PlanPoint> = (0..=60)
            .map(|i| {
                let a = (i as f64 - 30.0) * 0.03;
                [r * a.sin(), centre[1] + r * a.cos()]
            })
            .collect();
        let heights: Vec<f64> = (0..=60).map(|i| 10.0 + 0.08 * (i as f64 * 0.03 * r)).collect();

        let whole = {
            let mut w = road(&pts, &heights);
            w.on_route = true;
            [w]
        };
        let split = {
            let mut w1 = road(&pts[..=30], &heights[..=30]);
            w1.on_route = true;
            // Reverse the second half on a two-way road as imported data often does.
            let mut rev_pts = pts[30..].to_vec();
            rev_pts.reverse();
            let mut rev_h = heights[30..].to_vec();
            rev_h.reverse();
            let mut w2 = road(&rev_pts, &rev_h);
            w2.on_route = true;
            [w1, w2]
        };

        let cfg = HeightConfig::default();
        let idx_whole = WayIndex::new(&whole, cfg.junction_reach_m);
        let idx_split = WayIndex::new(&split, cfg.junction_reach_m);
        for i in 22..=38 {
            let p = pts[i];
            let next = pts[i + 1];
            let dx = next[0] - p[0];
            let dz = next[1] - p[1];
            let l = (dx * dx + dz * dz).sqrt();
            let perp = [-dz / l, dx / l];
            for lat in [-3.0, 0.0, 3.0] {
                let q = [p[0] + perp[0] * lat, p[1] + perp[1] * lat];
                let hw = road_height(&idx_whole.feet(q), &whole, &cfg).unwrap();
                let hs = road_height(&idx_split.feet(q), &split, &cfg).unwrap();
                assert!(
                    (hw - hs).abs() < 1e-4,
                    "split mismatch near node at i={i} lat={lat}: whole={hw:.4} vs split={hs:.4}"
                );
            }
        }
    }

    /// A steep hairpin bend with radius smaller than the paved half-width transitions smoothly
    /// across its inner overlap and climbs monotonically around its superelevated outer fan.
    #[test]
    fn hairpin_and_outer_bend_have_smooth_surface_without_steps() {
        let pts = [[-40.0, 2.5], [0.0, 2.5], [2.5, 0.0], [0.0, -2.5], [-40.0, -2.5]];
        let heights = [0.0, 1.2, 1.35, 1.5, 2.7];
        let cfg = HeightConfig::default();

        // Inner overlap fold on a flat-banked street: old projection snapped by ~0.42 m at z=0.
        let mut inner_way = road(&pts, &heights);
        inner_way.on_route = true;
        inner_way.kind = crate::types::HighwayKind::Residential;
        let inner_ways = [inner_way];
        let inner_idx = WayIndex::new(&inner_ways, cfg.junction_reach_m);
        let mut prev2: Option<f64> = None;
        let mut prev1: Option<f64> = None;
        for step in 0..=10 {
            let z = 2.5 - 0.5 * step as f64;
            let h = road_height(&inner_idx.feet([-2.0, z]), &inner_ways, &cfg).unwrap();
            if let (Some(h2), Some(h1)) = (prev2, prev1) {
                let d2 = (h - (2.0 * h1 - h2)).abs();
                assert!(d2 < 0.030, "inner hairpin step at z={z:.1}: d2={d2:.4} m");
            }
            prev2 = prev1;
            prev1 = Some(h);
        }

        // Superelevated outer bend fan around the apex (radius 3.0 m): must climb monotonically
        // instead of clamping or dipping at the apex.
        let mut outer_way = road(&pts, &heights);
        outer_way.on_route = true;
        let outer_ways = [outer_way];
        let outer_idx = WayIndex::new(&outer_ways, cfg.junction_reach_m);
        let h_south = road_height(&outer_idx.feet([5.13, 1.44]), &outer_ways, &cfg).unwrap();
        let h_mid = road_height(&outer_idx.feet([5.50, 0.0]), &outer_ways, &cfg).unwrap();
        let h_north = road_height(&outer_idx.feet([5.13, -1.44]), &outer_ways, &cfg).unwrap();
        assert!(h_south + 0.01 < h_mid && h_mid + 0.01 < h_north, "outer heights {h_south:.3}, {h_mid:.3}, {h_north:.3}");
    }

    /// When two route ways with different classes/widths cannot chain across a node, the ended
    /// way yields past the node instead of pulling the continuing sloped way back to node height.
    #[test]
    fn unchained_route_transition_does_not_freeze_profile() {
        let mut incoming = road(&[[-60.0, 0.0], [0.0, 0.0]], &[0.0, 0.0]);
        incoming.on_route = true;
        incoming.carriageway_m = 7.0;
        let mut outgoing = road(&[[0.0, 0.0], [60.0, 0.0]], &[0.0, 6.0]);
        outgoing.on_route = true;
        outgoing.carriageway_m = 8.0;

        let ways = [incoming, outgoing];
        let cfg = HeightConfig::default();
        let index = WayIndex::new(&ways, cfg.junction_reach_m);
        for k in 3..=10 {
            let x = k as f64;
            let h = road_height(&index.feet([x, 0.0]), &ways, &cfg).unwrap();
            let want = 0.10 * x;
            assert!((h - want).abs() < 0.01, "at x={x}: {h:.4} vs {want:.4}");
        }
    }

    /// The route carries one bank through the node that splits it in two, and the rate of a
    /// transition over the whole of its line: no twist at a single station where the two sections
    /// the plan draws meet.
    #[test]
    fn the_bank_of_the_route_runs_through_the_node_that_splits_it() {
        // A drive that turns through a node where the plan splits the way in two, the second half a
        // metre wider: the two never chain, so each reads the peralte of its own polyline and the
        // node gets one section from each side.
        let mut first = road(&[[0.0, 0.0], [40.0, 0.0], [80.0, 0.0]], &[10.0; 3]);
        first.on_route = true;
        first.carriageway_m = 6.0;
        let mut second = road(&[[80.0, 0.0], [100.0, 12.0], [110.0, 40.0]], &[10.0; 3]);
        second.on_route = true;
        second.carriageway_m = 7.0;
        let ways = [first, second];
        let chains = build_chains(&ways);
        assert_eq!(chains.len(), 2, "the two halves of the route do not chain");
        let node = node_key([80.0, 0.0]);
        let mut banks = Vec::new();
        for chain in &chains {
            let i = chain
                .points
                .iter()
                .position(|p| node_key(*p) == node)
                .expect("the node is a point of both halves of the route");
            banks.push(chain.banks[i]);
        }
        assert!(
            (banks[0] - banks[1]).abs() < 1e-9,
            "one bank at the node from both sides: {banks:?}"
        );
        assert!(banks[0].abs() > 0.01, "the node stands on a curve: {}", banks[0]);
        // And the bank develops along the line no faster than a transition of the norm.
        for chain in &chains {
            for i in 1..chain.banks.len() {
                let step = MAX_PERALTE_GRAD_RAD_PER_M * (chain.cum_s[i] - chain.cum_s[i - 1]);
                assert!(
                    (chain.banks[i] - chain.banks[i - 1]).abs() <= step + 1e-9,
                    "the bank goes from {:.4} to {:.4} rad over {:.1} m",
                    chain.banks[i - 1],
                    chain.banks[i],
                    chain.cum_s[i] - chain.cum_s[i - 1]
                );
            }
        }
    }

    /// The bank of the route is read once along the whole line, whatever order its ways come in.
    #[test]
    fn the_route_bank_line_does_not_depend_on_the_order_of_the_ways() {
        let points: Vec<PlanPoint> = (0..13)
            .map(|k| {
                let a = 0.06 * f64::from(k);
                [120.0 * a.sin(), 120.0 * (1.0 - a.cos())]
            })
            .collect();
        let piece = |from: usize, to: usize| {
            let mut way = road(&points[from..=to], &vec![0.0; to - from + 1]);
            way.on_route = true;
            way
        };
        let whole = route_bank_line(&[piece(0, 12)]);
        for order in [[0, 1, 2, 3], [3, 2, 1, 0], [2, 3, 0, 1], [1, 3, 0, 2]] {
            let pieces = [piece(0, 3), piece(3, 6), piece(6, 9), piece(9, 12)];
            let ways: Vec<PlanWay> = order.iter().map(|&i| pieces[i].clone()).collect();
            let split = route_bank_line(&ways);
            for p in &points {
                let key = node_key(*p);
                assert!(
                    (split[&key].0 - whole[&key].0).abs() < 1e-9,
                    "order {order:?} at {p:?}: {} against {}",
                    split[&key].0,
                    whole[&key].0
                );
            }
        }
    }

    /// The same node with the second half drawn towards it: its chain runs against the sense the
    /// bank of the route was read in, and the tilt of the road is the same, so the sign turns.
    #[test]
    fn the_bank_of_a_way_drawn_against_the_route_turns_its_sign() {
        let mut first = road(&[[0.0, 0.0], [40.0, 0.0], [80.0, 0.0]], &[10.0; 3]);
        first.on_route = true;
        first.carriageway_m = 6.0;
        let mut second = road(&[[110.0, 40.0], [100.0, 12.0], [80.0, 0.0]], &[10.0; 3]);
        second.on_route = true;
        second.carriageway_m = 7.0;
        let ways = [first, second];
        let chains = build_chains(&ways);
        assert_eq!(chains.len(), 2, "the two halves of the route do not chain");
        let node = node_key([80.0, 0.0]);
        let banks: Vec<f64> = chains
            .iter()
            .map(|chain| {
                let i = chain.points.iter().position(|p| node_key(*p) == node).expect("node");
                chain.banks[i]
            })
            .collect();
        assert!(banks[0].abs() > 0.01, "the node stands on a curve: {}", banks[0]);
        assert!(
            (banks[0] + banks[1]).abs() < 1e-9,
            "the two chains run against each other and tilt the road the same way: {banks:?}"
        );
    }

    /// Inside the paved band of a way the ceiling of the ground is the surface of that way, crown
    /// and all, and not the edge of it: the edge is lower than the middle, and read as the ceiling
    /// inside the band it pulls the paving of a junction down to its own edge.
    #[test]
    fn the_ceiling_inside_a_paved_band_is_the_surface_of_the_way() {
        let mut way = road(&[[-40.0, 0.0], [40.0, 0.0]], &[10.0, 10.0]);
        way.carriageway_m = 7.0;
        way.shoulder_m = 0.5;
        let ways = [way];
        let lat = 2.0;
        let feet = [Foot {
            way: 0,
            distance: lat,
            height: Some(10.0),
            lat,
            bank: 0.0,
            verge: 2.5,
            ext: 0.0,
        }];
        let ceiling = ground_ceiling_beside(
            &feet,
            &ways,
            &HeightConfig::default(),
            None,
            9.0,
            f64::INFINITY,
        )
        .unwrap();
        let surface = 10.0 + carriageway_offset(0.0, ways[0].oneway, lat);
        assert!(
            (ceiling - surface).abs() < 1e-9,
            "the ceiling of the band is {ceiling:.3} m, not the surface of the way ({surface:.3})"
        );
    }

    /// The hold of the ground is measured from the border the plan draws around its paving: the
    /// index says how far out a point stands from it, zero at the edge and unknown past the reach
    /// of the measurement out where the band of the way takes over again.
    #[test]
    fn the_hold_is_measured_from_the_border_the_plan_draws() {
        let ways = [road(&[[-40.0, 0.0], [40.0, 0.0]], &[10.0, 10.0])];
        let plan = build_plan(&ways, &PlanConfig::default());
        let edges = PavedEdgeIndex::new(&plan);
        // Half the carriageway plus the shoulder of this way: the edge of its paving.
        let edge = 6.0 * 0.5 + 1.0;
        for (out, want) in [(0.0, 0.0), (0.5, 0.5), (1.5, 1.5), (2.9, 2.9)] {
            let got = edges.out_of([10.0, edge + out]);
            assert!(
                (got - want).abs() < 1e-6,
                "at {out:.1} m out the border reads {got:.3} m"
            );
        }
        assert_eq!(
            edges.out_of([10.0, edge + PAVED_EDGE_OPEN_REACH_M + 0.5]),
            f64::INFINITY,
            "past the reach of the measurement the band of the way is what counts"
        );
        // A pavement runs out to the walls of its houses, and the index reaches as far as that:
        // behind it the ground is measured from the border the plan draws, not from the band.
        let mut paved = [road(&[[-40.0, 0.0], [40.0, 0.0]], &[10.0, 10.0])];
        paved[0].sidewalk_m = [0.5, 0.5];
        let paved_edges = PavedEdgeIndex::new(&build_plan(&paved, &PlanConfig::default()));
        let border = edge + 0.5;
        let got = paved_edges.out_of([10.0, border + 7.5]);
        assert!(
            (got - 7.5).abs() < 1e-6,
            "behind a pavement of a street the border reads {got:.3} m at 7.5 m out"
        );
        assert_eq!(
            paved_edges.out_of([10.0, border + PAVED_EDGE_REACH_M + 0.5]),
            f64::INFINITY,
            "past the walls of the houses the band of the way is what counts"
        );
    }

    /// A foot of every way near a vertex reaches some thirty metres, and the border the plan draws
    /// is measured for the point and not for the way: read off it, a street thirty metres away finds
    /// the pavement of the street the point stands by nearer than its own band edge, and applies
    /// there the face of its fill. That face stood eleven metres over a kerb on the reference
    /// stages, the worst spot of every scene with pavements.
    #[test]
    fn a_way_metres_off_does_not_leave_its_fill_behind_another_streets_kerb() {
        let config = HeightConfig::default();
        // The street the vertex stands by: a 5,5 m carriageway with a 1,8 m pavement, at 412 m.
        let mut here = road(&[[-40.0, 0.0], [40.0, 0.0]], &[412.0, 412.0]);
        here.carriageway_m = 5.5;
        here.shoulder_m = 0.0;
        here.sidewalk_m = [1.8, 1.8];
        // The street sixty metres away and eleven above it, with a pavement of its own.
        let mut above = road(&[[-40.0, 60.0], [40.0, 60.0]], &[423.0, 423.0]);
        above.carriageway_m = 5.5;
        above.shoulder_m = 0.0;
        above.sidewalk_m = [0.5, 0.5];
        let ways = [here, above];
        // The vertex sits five metres behind the pavement of the first and sixty from the second,
        // and the border the plan draws is four and a half metres off: the pavement of a village
        // street runs out past its band.
        let feet = [
            Foot {
                way: 0,
                distance: 9.86,
                height: Some(411.967),
                lat: 8.95,
                bank: 0.0,
                verge: 4.5,
                ext: 0.0,
            },
            Foot {
                way: 1,
                distance: 59.78,
                height: Some(426.886),
                lat: 59.78,
                bank: 0.0,
                verge: 7.15,
                ext: 0.0,
            },
        ];
        let terrain = 410.084;
        let drawn = 4.55;
        let floor = ground_floor_beside(&feet, &ways, &config, None, terrain, drawn)
            .expect("the street the vertex stands by is below it");
        assert!(
            (floor - terrain).abs() <= 0.5,
            "the fill of the street sixty metres away carries the ground to {floor:.2} m, {:.2} m over the hill",
            floor - terrain
        );
        let ceiling = ground_ceiling_beside(&feet, &ways, &config, None, terrain, drawn)
            .expect("the pavement of the street the vertex stands by holds the ground");
        let border = 412.0 - 0.055 + KERB_M;
        assert!(
            ceiling <= border + config.side_cut_slope * (drawn - SIDE_HOLD_M) + 0.05,
            "the cut plane behind the kerb is {ceiling:.2} m, not the {border:.2} m of the kerb plus its talud"
        );
    }

    /// The face of the fill is what a street stands on, and the blend of the ways under a junction
    /// may sit below the plane of the way it is looking at: at a village junction two levels of
    /// street are metres apart, and the lower one carries nearly all of the weight. Taken from the
    /// blend alone the ceiling there was a plane under the paving, and the ground held at it was a
    /// hole beside the kerb of the street above.
    #[test]
    fn the_blend_of_a_junction_never_sinks_the_ceiling_under_the_way_it_stands_on() {
        let config = HeightConfig::default();
        let mut here = road(&[[-40.0, 0.0], [40.0, 0.0]], &[412.0, 412.0]);
        here.carriageway_m = 5.5;
        here.shoulder_m = 0.0;
        here.sidewalk_m = [1.8, 1.8];
        let mut below = road(&[[-40.0, 0.0], [40.0, 0.0]], &[408.0, 408.0]);
        below.carriageway_m = 5.5;
        below.shoulder_m = 0.0;
        let ways = [here, below];
        let feet = [Foot {
            way: 0,
            distance: 9.86,
            height: Some(411.967),
            lat: 8.95,
            bank: 0.0,
            verge: 4.5,
            ext: 0.0,
        }];
        let border = 412.0 - 0.055 + KERB_M;
        let ceiling = ground_ceiling_beside(&feet, &ways, &config, Some(408.0), 408.0, 4.55)
            .expect("the pavement holds the ground beside it");
        assert!(
            ceiling >= border,
            "the ground behind the kerb is held at {ceiling:.2} m, {:.2} m under the edge of the pavement at {border:.2} m",
            border - ceiling
        );
    }

    /// The ground may not stand over the cut plane of any of the ways near it, and the plane of a
    /// foot whose own edge is behind the paving of a junction is the tighter of the two: taken the
    /// other way round, a road twenty metres off with nothing built on that side opened the roof of
    /// a street's pavement by seventeen metres.
    #[test]
    fn the_cut_plane_of_a_pavement_wins_over_the_one_of_a_road_in_the_open() {
        let config = HeightConfig::default();
        let mut here = road(&[[-40.0, 0.0], [40.0, 0.0]], &[412.0, 412.0]);
        here.carriageway_m = 5.5;
        here.shoulder_m = 0.0;
        here.sidewalk_m = [1.8, 1.8];
        // A road in the open whose own band edge is twenty metres off, and which paves nothing
        // past it: the border the plan draws is another street's.
        let mut open = road(&[[-40.0, 21.0], [40.0, 21.0]], &[415.289, 415.289]);
        open.carriageway_m = 5.5;
        open.shoulder_m = 0.0;
        open.verge_m = 7.4;
        let ways = [here, open];
        let feet = [
            Foot {
                way: 0,
                distance: 9.86,
                height: Some(411.967),
                lat: 8.95,
                bank: 0.0,
                verge: 4.5,
                ext: 0.0,
            },
            Foot {
                way: 1,
                distance: 21.24,
                height: Some(415.289),
                lat: -21.24,
                bank: 0.0,
                verge: 7.4,
                ext: 0.0,
            },
        ];
        let terrain = 410.084;
        let drawn = 4.55;
        let ceiling = ground_ceiling_beside(&feet, &ways, &config, None, terrain, drawn)
            .expect("the pavement holds the ground beside it");
        let border = 412.0 - 0.055 + KERB_M;
        assert!(
            ceiling <= border + config.side_cut_slope * (drawn - SIDE_HOLD_M) + 0.05,
            "the ground behind the kerb is held at {ceiling:.2} m, {:.2} m over the edge of the pavement",
            ceiling - border
        );
    }

    /// Where two carriageways overlap at very different heights, a vertex inside the lower
    /// road's band takes the blend of both profiles. Behind the drawn border of the higher
    /// road, the lower road's foot must still give its own cut plane: taken from the blend,
    /// the ceiling rose to the upper road and the ground stood metres over the lower edge.
    #[test]
    fn a_higher_neighbour_does_not_lift_the_cut_plane_of_the_lower_road() {
        let config = HeightConfig::default();
        let mut lower = road(&[[-40.0, 0.0], [40.0, 0.0]], &[10.0, 10.0]);
        lower.carriageway_m = 7.0;
        lower.shoulder_m = 1.0;
        let mut upper = road(&[[-40.0, 13.0], [40.0, 13.0]], &[16.0, 16.0]);
        upper.carriageway_m = 7.0;
        upper.shoulder_m = 1.0;
        let ways = [lower, upper];
        // The vertex stands between the two, on a drawn border of paving (drawn = 0), where the
        // blend of the two profiles is the upper road's plane, 16,2 m. The nearer edge governs.
        let ceiling = |from_lower: f64| {
            let foot = |way: usize, height: f64, lat: f64| Foot {
                way,
                distance: lat.abs(),
                height: Some(height),
                lat,
                bank: 0.0,
                verge: 3.0,
                ext: 0.0,
            };
            let feet = [foot(0, 10.0, from_lower), foot(1, 16.0, from_lower - 13.0)];
            ground_ceiling_beside(&feet, &ways, &config, Some(16.22), 14.0, 0.0)
                .expect("a road holds the ground beside it")
        };
        for from_lower in [5.0, 5.8, 6.3] {
            let held = ceiling(from_lower);
            assert!(held <= 10.5, "{held:.2} m beside the lower road, {from_lower} m out");
        }
        for from_lower in [7.2, 8.0] {
            let held = ceiling(from_lower);
            assert!(held >= 14.0, "{held:.2} m beside the upper road, {from_lower} m out");
        }
    }

    /// The side of a street with a pavement on the other side only is held behind the paving the
    /// plan ran out to the houses there, on a fill as beside a pavement; and not where another
    /// street is near enough for that paving to be the fill of their junction, where held at this
    /// street's level it would stand over the edge of the other one.
    #[test]
    fn the_side_without_a_pavement_is_held_behind_its_own_facade_paving_only() {
        let config = HeightConfig::default();
        let mut here = road(&[[-40.0, 0.0], [40.0, 0.0]], &[130.0, 130.0]);
        here.carriageway_m = 4.9;
        here.shoulder_m = 0.0;
        here.sidewalk_m = [0.0, 1.8];
        // A vertex on the side without a pavement, seven metres out of the band and a metre and
        // a bit behind the paving the plan ran out to the houses; the ground a metre under it.
        let foot = Foot {
            way: 0,
            distance: 9.5,
            height: Some(130.0),
            lat: -9.5,
            bank: 0.0,
            verge: 5.0,
            ext: 0.0,
        };
        let terrain = 129.0;
        let drawn = 1.3;
        let edge = 130.0 - 0.055 + KERB_M;
        let floor = ground_floor_beside(&[foot], &[here.clone()], &config, None, terrain, drawn)
            .expect("the paving run to the houses holds the fill behind it");
        assert!(
            edge - floor <= 0.05,
            "behind the paving the ground is held {:.2} m under its edge",
            edge - floor
        );
        // The same vertex with a street four metres lower three metres off: the paving is their
        // junction's, and nothing of this street lifts the ground over the lower one.
        let below = road(&[[-40.0, -15.0], [40.0, -15.0]], &[126.0, 126.0]);
        let other = Foot {
            way: 1,
            distance: 5.5,
            height: Some(126.0),
            lat: 5.5,
            bank: 0.0,
            verge: 5.0,
            ext: 0.0,
        };
        let floor = ground_floor_beside(&[foot, other], &[here, below], &config, None, terrain, drawn);
        assert!(floor.is_none(), "the fill of a junction is held by this street: {floor:?}");
    }

    /// The ground beside the paving the plan draws past the band of a way in the open is held from
    /// that paving: without the plane of the way beside it, a vertex out past the blend of the
    /// profiles was the raw hillside, standing its metres over the stones a metre behind the edge.
    #[test]
    fn the_paving_past_the_band_of_a_road_in_the_open_still_holds_the_ground() {
        let config = HeightConfig::default();
        let here = road(&[[-40.0, 0.0], [40.0, 0.0]], &[130.0, 130.0]);
        // Nine metres out of the band — past the reach of the blend of the profiles — and a metre
        // and a half behind the paving the plan drew there.
        let foot = Foot {
            way: 0,
            distance: 4.0 + 8.9,
            height: Some(130.0),
            lat: 12.9,
            bank: 0.0,
            verge: 3.0,
            ext: 0.0,
        };
        let terrain = 134.0;
        let drawn = 1.5;
        let ceiling =
            ground_ceiling_beside(&[foot], &[here.clone()], &config, None, terrain, drawn)
                .expect("the paving the plan drew holds the ground beside it");
        // Level with the road, out to the cut plane of the metre past the paving.
        assert!(
            (129.0..=130.5).contains(&ceiling),
            "the ground beside the paving is held at {ceiling:.2} m, not at the edge of the road"
        );
        assert!(
            ceiling < terrain - 1.0,
            "the hillside stands {:.2} m over the edge with nothing holding it",
            terrain - ceiling
        );
    }

    /// Two roads of a hillside, one above the other and fourteen metres apart in plan, with the
    /// low one a village street with a pavement: the ground beside the low pavement is held by its
    /// own cut plane, the first metres of its edge, and the face between the two levels rises from
    /// there instead of the fill of the upper road coming down onto the pavement.
    #[test]
    fn the_edge_of_the_low_street_holds_the_ground_below_the_road_above() {
        let config = HeightConfig::default();
        let mut low = road(&[[-60.0, 0.0], [60.0, 0.0]], &[100.0, 100.0]);
        low.sidewalk_m = [1.5, 1.5];
        let mut high = road(&[[-60.0, -14.0], [60.0, -14.0]], &[110.0, 110.0]);
        high.sidewalk_m = [1.0, 1.0];
        // And another street below, eighteen metres down the hillside on the other side: the two
        // levels of the switchback the ground beside the pavement of the middle one has to hold
        // away from.
        let below = road(&[[-60.0, 18.0], [60.0, 18.0]], &[90.0, 90.0]);
        let ways = [low, high, below];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-30.0, -40.0, 30.0, 30.0], &MeshConfig::default());
        // The hillside climbs from the low street to the upper one and falls to the one below.
        let ground = |_: f64, z: f64| {
            if z >= 0.0 {
                100.0 - z.min(18.0) * (10.0 / 18.0)
            } else {
                100.0 + (-z).min(14.0) * (10.0 / 14.0)
            }
        };
        let heights = vertex_heights(&mesh, &ways, &ground, &config);
        let low_edge = 2.75 + 1.5;
        let mut checked = 0;
        for (v, p) in mesh.vertices.iter().enumerate() {
            let out = -p[1] - low_edge;
            if (0.2..=3.0).contains(&out) && p[0].abs() < 40.0 {
                // What a cut off the edge of the street allows, which is what the ground beside it
                // has to be: a bank nine metres over the stones a couple of metres behind the kerb
                // is the defect this holds back.
                let allowed = 100.0 - crate::cross_section::CROWN_SLOPE * 2.75 + 0.4
                    + config.side_cut_slope * (out - 1.0).max(0.0);
                assert!(
                    heights[v] <= allowed + 0.05,
                    "el suelo va a {:.2} a {out:.1} m del borde de la calle, y su plano de desmonte deja {allowed:.2}",
                    heights[v]
                );
                checked += 1;
            }
            // Under the upper road nothing is left hanging: its own fill carries the ground.
            let under = (-14.0 + 2.25) - p[1];
            if (0.2..=1.0).contains(&under) && p[0].abs() < 40.0 {
                assert!(
                    heights[v] >= 110.0 - crate::cross_section::CROWN_SLOPE * 2.25
                        - config.fill_slope * under
                        - 0.05,
                    "un agujero bajo el borde de la vía alta: {:.2} a {under:.1} m",
                    heights[v]
                );
            }
            // And on the other side, where the hillside falls to the street below, the ground
            // beside the pavement is the fill of this street and not the plane of the one below:
            // read off the plane of the lower street, the ground sank fifteen metres under the
            // kerb of this one.
            let down = p[1] - low_edge;
            if (0.2..=3.0).contains(&down) && p[0].abs() < 40.0 {
                let edge = 100.0 - crate::cross_section::CROWN_SLOPE * 2.75;
                assert!(
                    heights[v] >= edge - config.fill_slope * down - 0.05,
                    "un agujero de {:.2} m junto al bordillo de la calle, a {down:.1} m de su borde",
                    edge - heights[v]
                );
            }
        }
        assert!(checked >= 4, "{checked} vértices junto al borde de la calle baja");
    }

    /// Two roads at very different levels crossing in plan: the ground beside the upper edge is
    /// held by the upper road's own fill, and the ground beside the lower edge is held down by
    /// the lower road's own cut plane. Read off the blend of the two profiles, the fill of the
    /// upper road started metres under its edge and the ceiling over the lower road climbed with
    /// the blend: a hole beside the high carriageway and a bank of earth over the low one, tens
    /// of metres deep where the levels are far apart.
    #[test]
    fn two_levels_crossing_hold_the_ground_by_their_own_edges() {
        let config = HeightConfig::default();
        // The high road runs east-west at 130 m; a low road crosses it at 100 m.
        let high = road(&[[-60.0, 0.0], [60.0, 0.0]], &[130.0, 130.0]);
        let low = road(&[[0.0, -60.0], [0.0, 60.0]], &[100.0, 100.0]);
        let ways = [high, low];
        let plan = build_plan(&ways, &PlanConfig::default());
        let mesh = triangulate(&plan, [-30.0, -30.0, 30.0, 30.0], &MeshConfig::default());
        // Flat ground at the low level: the high road stands on a 30 m embankment.
        let ground = |_: f64, _: f64| 100.0;
        let heights = vertex_heights(&mesh, &ways, &ground, &config);
        // Ground vertices beside either road, within the first metre of its paved edge, are
        // held by that road: neither a hole under the high edge nor a hump over the low one.
        let mut checked_high = 0;
        let mut checked_low = 0;
        for (v, p) in mesh.vertices.iter().enumerate() {
            let h = heights[v];
            // Beside the high road: |z| just past its paved band (4 m), not on the low road.
            let out_high = p[1].abs() - 4.0;
            if (0.02..=1.0).contains(&out_high) && p[0].abs() > 6.0 {
                assert!(
                    h >= 129.0 - FILL_SLOPE_MAX_TEST * out_high - 0.05,
                    "hole beside the high road at ({:.1}, {:.1}): {h:.2} m",
                    p[0], p[1]
                );
                checked_high += 1;
            }
            // Beside the low road: |x| just past its paved band, away from the high road.
            let out_low = p[0].abs() - 4.0;
            if (0.02..=1.0).contains(&out_low) && p[1].abs() > 6.0 {
                assert!(
                    h <= 101.0 + config.side_cut_slope * out_low + 0.05,
                    "hump over the low road at ({:.1}, {:.1}): {h:.2} m",
                    p[0], p[1]
                );
                checked_low += 1;
            }
        }
        assert!(checked_high >= 4, "{checked_high} vertices beside the high road");
        assert!(checked_low >= 4, "{checked_low} vertices beside the low road");
    }
}
