// SPDX-License-Identifier: AGPL-3.0-or-later

//! Topological road graph builder and track mode solver (`RallyStage`,
//! `StreetCircuit`, `FreeRoam`).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet};
use std::ops::{Add, Sub};

use crate::types::{
    centripetal_catmull_rom_2d, closest_point_on_segment, BridgeStructure, HighwayKind, Point2,
    RoadInput, RoadSurfaceType, SolverError,
};

/// Directed reference from a graph node to an incident edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeRef {
    pub edge_idx: usize,
    pub to_node: u64,
    /// `true` if traversing from `edge.from_node -> edge.to_node`, `false` if reversed.
    pub forward: bool,
}

/// A paved-only automatic route shorter than this is not a stage: the box has no real road
/// network and the trace falls back to whatever tracks exist.
const MIN_PAVED_ROUTE_M: f64 = 300.0;
/// How far from the centre of a settlement a free-roam car may start (m).
const TOWN_SPAWN_REACH_M: f64 = 600.0;
/// Metres a residential street has to be nearer the centre than a through road to win the spawn.
const TOWN_MINOR_STREET_M: f64 = 120.0;
/// Shortest street a car is parked on at the start of a free roam (m).
const TOWN_STREET_MIN_M: f64 = 40.0;

/// Topological intersection or endpoint node in the road graph.
#[derive(Debug, Clone, PartialEq)]
pub struct GraphNode {
    pub id: u64,
    pub pos: Point2,
}

/// Topological road edge connecting two `GraphNode`s, preserving all interior polyline vertices.
#[derive(Debug, Clone, PartialEq)]
pub struct RoadEdge {
    pub idx: usize,
    pub way_id: u64,
    pub name: Option<String>,
    pub kind: HighwayKind,
    pub surface: RoadSurfaceType,
    pub width_m: f32,
    /// Paved shoulder on each side, in meters, inside `width_m`; `0.0` when the road has none.
    ///
    /// It is the strip of asphalt beyond the lanes, where the edge line no longer runs. The
    /// surfaces are built as `width_m` of asphalt split into a lane band and this shoulder, so a
    /// regional road has its lanes of standard width and the rest of the asphalt is still
    /// pavement the car may use.
    pub shoulder_m: f32,
    /// Whether `width_m` came from an explicit road `width` input rather than a class default.
    pub has_explicit_width: bool,
    /// Lane count from OSM `lanes` (or the highway-kind default).
    pub lanes: u8,
    pub oneway: bool,
    pub bridge: bool,
    /// What the tags say holds the bridge span up, carried through from [RoadInput].
    pub bridge_structure: BridgeStructure,
    pub tunnel: bool,
    pub layer: i32,
    pub from_node: u64,
    pub to_node: u64,
    pub node_ids: Vec<u64>,
    pub points: Vec<Point2>,
    pub length_m: f64,
}

impl RoadEdge {
    /// Returns points ordered in the traversal direction (`forward = true` -> `from..to`, `false` -> `to..from`).
    pub fn directed_points(&self, forward: bool) -> Vec<Point2> {
        if forward {
            self.points.clone()
        } else {
            self.points.iter().copied().rev().collect()
        }
    }

    /// Returns node IDs ordered in the traversal direction.
    pub fn directed_node_ids(&self, forward: bool) -> Vec<u64> {
        if forward {
            self.node_ids.clone()
        } else {
            self.node_ids.iter().copied().rev().collect()
        }
    }

    /// Whether this way carries an asphalt (or cobbled) surface.
    pub fn is_paved(&self) -> bool {
        matches!(
            self.surface,
            RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone
        )
    }

    /// Whether the style may put the route on this way at all. «Carretera» is a promise: no
    /// tracks, no footways and no unpaved surface, however much shorter the way is.
    pub fn allows_strategy(&self, strategy: RouteStrategy) -> bool {
        match strategy {
            RouteStrategy::FullRoad => {
                !matches!(self.kind, HighwayKind::Track | HighwayKind::Footway) && self.is_paved()
            }
            _ => true,
        }
    }

    /// Strategy-weighted traversal multiplier used by `astar_path_with_strategy` and `auto_trace_route`.
    pub fn strategy_cost_factor(&self, strategy: RouteStrategy) -> f64 {
        let base = self.kind.routing_cost_factor();
        let is_unpaved = !self.is_paved();
        match strategy {
            // Auto es «la carretera que hay»: lo asfaltado y público cuesta menos que un camino
            // de tierra, que solo sale rentable cuando no hay otra cosa que llevar al trazado.
            // La escala va de la carretera nacional a la calle de servicio: la segunda no puede
            // salir más barata, o el trazado se cambia de vía en la primera curva.
            RouteStrategy::Auto => match self.kind {
                HighwayKind::Footway => 100.0,
                HighwayKind::Raceway => 0.75,
                HighwayKind::Motorway => {
                    if is_unpaved {
                        5.0
                    } else {
                        0.80
                    }
                }
                HighwayKind::Primary => {
                    if is_unpaved {
                        6.0
                    } else {
                        0.82
                    }
                }
                HighwayKind::Secondary => {
                    if is_unpaved {
                        6.0
                    } else {
                        0.86
                    }
                }
                HighwayKind::Tertiary => {
                    if is_unpaved {
                        6.0
                    } else {
                        0.92
                    }
                }
                HighwayKind::Unclassified => {
                    if is_unpaved {
                        6.0
                    } else {
                        1.50
                    }
                }
                HighwayKind::Residential => {
                    if is_unpaved {
                        6.0
                    } else {
                        1.60
                    }
                }
                HighwayKind::Track => 6.0,
            },
            RouteStrategy::FullRoad => {
                let kind_mult = match self.kind {
                    HighwayKind::Raceway => 0.65,
                    HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary => 0.72,
                    HighwayKind::Motorway => 1.15,
                    HighwayKind::Residential => 1.25,
                    HighwayKind::Unclassified => 1.65,
                    HighwayKind::Track => 4.2,
                    HighwayKind::Footway => 100.0,
                };
                if is_unpaved {
                    kind_mult * 4.8
                } else {
                    kind_mult
                }
            }
            RouteStrategy::UrbanCircuit => {
                let kind_mult = match self.kind {
                    HighwayKind::Residential | HighwayKind::Tertiary => 0.72,
                    HighwayKind::Secondary | HighwayKind::Primary | HighwayKind::Raceway => 0.82,
                    HighwayKind::Unclassified => 1.45,
                    HighwayKind::Motorway => 3.5,
                    HighwayKind::Track => 5.0,
                    HighwayKind::Footway => 100.0,
                };
                if is_unpaved {
                    kind_mult * 3.8
                } else if self.surface == RoadSurfaceType::Cobblestone {
                    kind_mult * 0.92
                } else {
                    kind_mult
                }
            }
            RouteStrategy::MixedGravel => {
                if is_unpaved || self.kind == HighwayKind::Track {
                    0.58
                } else if self.kind == HighwayKind::Unclassified {
                    0.75
                } else {
                    match self.kind {
                        HighwayKind::Secondary | HighwayKind::Tertiary => 0.92,
                        HighwayKind::Primary | HighwayKind::Raceway => 1.0,
                        HighwayKind::Residential => 1.4,
                        HighwayKind::Motorway => 3.2,
                        _ => base,
                    }
                }
            }
        }
    }
}

/// Road class as a click sees it: the national road first, the lane or the track last. Two ways of
/// the same rank are the same road to the user (the two carriageways of a divided road).
fn way_rank(kind: HighwayKind) -> u8 {
    match kind {
        HighwayKind::Motorway => 5,
        HighwayKind::Primary => 4,
        HighwayKind::Secondary => 3,
        HighwayKind::Tertiary => 2,
        HighwayKind::Residential | HighwayKind::Unclassified | HighwayKind::Raceway => 1,
        HighwayKind::Track | HighwayKind::Footway => 0,
    }
}

/// How a way is named in the plan: its OSM name, or its kind when OSM names it not.
fn way_label(edge: &RoadEdge) -> String {
    edge.name
        .clone()
        .filter(|name| !name.trim().is_empty())
        .unwrap_or_else(|| format!("{:?}", edge.kind))
}

/// Direction the stage travels at click `index`: from the click before it to the click after it, or
/// towards the next one on the first click and away from the last one before it on the last.
///
/// It is the chord of the stage at that click, not the road's tangent: clicks sit hundreds of
/// metres apart, so it only says «the stage is going this way from here», which is enough to tell
/// the road that carries the stage on from a branch that leaves it.
fn stage_direction(points: &[Point2], index: usize) -> Option<Point2> {
    let previous = index.checked_sub(1).and_then(|before| points.get(before));
    let next = points.get(index + 1);
    let delta = match (previous, next) {
        (Some(previous), Some(next)) => *next - *previous,
        (Some(previous), None) => points[index] - *previous,
        (None, Some(next)) => *next - points[index],
        (None, None) => return None,
    };
    (delta.norm() > 1e-6).then(|| delta.normalized())
}

/// Topological road network constructed from `RoadInput` polylines.
#[derive(Debug, Clone)]
pub struct RoadGraph {
    pub nodes: BTreeMap<u64, GraphNode>,
    pub edges: Vec<RoadEdge>,
    pub adjacency: BTreeMap<u64, Vec<EdgeRef>>,
}

/// Root of the set the way at `i` belongs to, with the path to it shortened on the way up.
fn group_root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Joins the sets of two ways.
fn group_join(parent: &mut [usize], a: usize, b: usize) {
    let (ra, rb) = (group_root(parent, a), group_root(parent, b));
    if ra != rb {
        let (low, high) = if ra < rb { (ra, rb) } else { (rb, ra) };
        parent[high] = low;
    }
}

impl RoadGraph {
    /// The ways that make one road, grouped.
    ///
    /// The map splits a road into ways wherever a tag changes: at every junction, on each side of a
    /// bridge, at two edits of the same afternoon. The photograph shows one road, and a road has
    /// one width and one paint, so the ways have to be read as the road they belong to. Two ways
    /// belong together when they share a name, or when they carry it on end to end through a node
    /// where nothing else meets and both are the same class and surface.
    ///
    /// Only drivable ways are grouped; a footpath through the same node does not stop the road.
    /// The groups come in the order their first way appears in `edges`, and so do the ways inside
    /// them, so two runs of the same network come out the same.
    pub fn way_groups(&self) -> Vec<Vec<u64>> {
        let mut index: BTreeMap<u64, usize> = BTreeMap::new();
        let mut ways: Vec<u64> = Vec::new();
        for edge in &self.edges {
            if !edge.kind.is_drivable() || edge.tunnel {
                continue;
            }
            let next = ways.len();
            if let std::collections::btree_map::Entry::Vacant(slot) = index.entry(edge.way_id) {
                slot.insert(next);
                ways.push(edge.way_id);
            }
        }
        if ways.is_empty() {
            return Vec::new();
        }
        let mut parent: Vec<usize> = (0..ways.len()).collect();
        // One edge of each way says what the way is: class, surface and name.
        let mut first: Vec<Option<&RoadEdge>> = vec![None; ways.len()];
        for edge in &self.edges {
            if let Some(&i) = index.get(&edge.way_id) {
                if first[i].is_none() {
                    first[i] = Some(edge);
                }
            }
        }
        // Ways that say the same name are the same road, wherever they lie in the network.
        let mut by_name: BTreeMap<String, usize> = BTreeMap::new();
        for edge in &self.edges {
            let Some(&i) = index.get(&edge.way_id) else {
                continue;
            };
            let Some(name) = edge
                .name
                .as_deref()
                .map(str::trim)
                .filter(|name| !name.is_empty())
            else {
                continue;
            };
            match by_name.entry(name.to_lowercase()) {
                std::collections::btree_map::Entry::Occupied(slot) => {
                    group_join(&mut parent, *slot.get(), i);
                }
                std::collections::btree_map::Entry::Vacant(slot) => {
                    slot.insert(i);
                }
            }
        }
        // Ways that carry on from each other: a node where exactly two drivable ways of the same
        // class and surface meet is a seam in the map, not a junction on the ground.
        for (node_id, refs) in &self.adjacency {
            let mut here: Vec<usize> = Vec::with_capacity(2);
            for reference in refs {
                let Some(edge) = self.edges.get(reference.edge_idx) else {
                    continue;
                };
                if !edge.kind.is_drivable() || edge.tunnel {
                    continue;
                }
                let Some(&i) = index.get(&edge.way_id) else {
                    continue;
                };
                if !here.contains(&i) {
                    here.push(i);
                }
            }
            if here.len() != 2 {
                continue;
            }
            let (a, b) = (here[0], here[1]);
            let (Some(ea), Some(eb)) = (first[a], first[b]) else {
                continue;
            };
            if ea.kind != eb.kind || ea.surface != eb.surface || ea.bridge != eb.bridge {
                continue;
            }
            // Two named roads that meet on a seam are only one road when the map says the same
            // name; an unnamed way joins either of them.
            let named = |name: &Option<String>| {
                name.as_deref()
                    .map(str::trim)
                    .filter(|name| !name.is_empty())
                    .map(str::to_lowercase)
            };
            if let (Some(one), Some(other)) = (named(&ea.name), named(&eb.name)) {
                if one != other {
                    continue;
                }
            }
            let _ = node_id;
            group_join(&mut parent, a, b);
        }
        let mut groups: BTreeMap<usize, Vec<u64>> = BTreeMap::new();
        for i in 0..ways.len() {
            let root = group_root(&mut parent, i);
            groups.entry(root).or_default().push(ways[i]);
        }
        groups.into_values().collect()
    }

    /// Build a topological road graph by splitting ways at shared/repeated intersection nodes.
    pub fn from_roads(roads: &[RoadInput]) -> Result<Self, SolverError> {
        if roads.is_empty() {
            return Err(SolverError::InvalidInput("No roads provided".into()));
        }

        // Normalize roads: if node_ids is empty, synthesize deterministic spatial node IDs.
        let mut normalized: Vec<(RoadInput, Vec<u64>)> = Vec::with_capacity(roads.len());
        let mut spatial_map: HashMap<(i64, i64), u64> = HashMap::new();
        let mut next_synth_id: u64 = 10_000_000_000;

        for road in roads {
            if road.points.len() < 2 {
                continue;
            }
            let nids = if road.node_ids.is_empty() {
                road.points
                    .iter()
                    .map(|p| {
                        let key = ((p.x * 100.0).round() as i64, (p.z * 100.0).round() as i64);
                        *spatial_map.entry(key).or_insert_with(|| {
                            let id = next_synth_id;
                            next_synth_id += 1;
                            id
                        })
                    })
                    .collect()
            } else if road.node_ids.len() == road.points.len() {
                road.node_ids.clone()
            } else {
                return Err(SolverError::InvalidInput(format!(
                    "Road {} has {} points but {} node_ids",
                    road.id,
                    road.points.len(),
                    road.node_ids.len()
                )));
            };
            normalized.push((road.clone(), nids));
        }

        if normalized.is_empty() {
            return Err(SolverError::InvalidInput(
                "All provided roads had fewer than 2 points".into(),
            ));
        }

        // Count occurrences of every node ID across all roads and mark endpoints as topological nodes.
        let mut node_counts: HashMap<u64, usize> = HashMap::new();
        let mut forced_topo: HashSet<u64> = HashSet::new();
        let mut node_coords: HashMap<u64, Point2> = HashMap::new();

        for (road, nids) in &normalized {
            if let Some(&first) = nids.first() {
                forced_topo.insert(first);
            }
            if let Some(&last) = nids.last() {
                forced_topo.insert(last);
            }
            for (&nid, &pt) in nids.iter().zip(road.points.iter()) {
                *node_counts.entry(nid).or_insert(0) += 1;
                node_coords.entry(nid).or_insert(pt);
            }
        }

        let topo_nodes: HashSet<u64> = node_counts
            .iter()
            .filter_map(|(&nid, &cnt)| {
                if cnt >= 2 || forced_topo.contains(&nid) {
                    Some(nid)
                } else {
                    None
                }
            })
            .collect();

        let mut nodes = BTreeMap::new();
        for &nid in &topo_nodes {
            if let Some(&pos) = node_coords.get(&nid) {
                nodes.insert(nid, GraphNode { id: nid, pos });
            }
        }

        let mut edges = Vec::new();
        let mut adjacency: BTreeMap<u64, Vec<EdgeRef>> = BTreeMap::new();
        for &nid in nodes.keys() {
            adjacency.insert(nid, Vec::new());
        }

        // Split each road at every topological node.
        for (road, nids) in &normalized {
            let width_m = road.effective_width_m();
            // The asphalt the way shows, split into the lanes and the paved shoulder beside them.
            // `width_m` keeps meaning the whole paved width, so nothing downstream that measures
            // the road (markings, decals, the AI line) starts reading a narrower road.
            let (_, shoulder_m) = road.cross_section_m();
            // Roads whose raw OSM vertices are corners rather than samples of a real bend: a
            // country road bends in arcs, so its kinks get a fillet. Bridges keep their deck,
            // tunnels their bore, and a closed way is a ring every consumer draws as one.
            let fillet_radius_m = if road.bridge || road.tunnel || is_closed_way(road, nids) {
                None
            } else {
                corner_design_radius_m(road.kind)
            };
            let mut seg_start = 0usize;
            for i in 1..nids.len() {
                let is_split = i == nids.len() - 1 || topo_nodes.contains(&nids[i]);
                if is_split {
                    let (sub_pts, sub_nids) = match fillet_radius_m {
                        Some(radius) => fillet_polyline_corners(
                            &road.points[seg_start..=i],
                            &nids[seg_start..=i],
                            radius,
                            f64::from(width_m),
                            FILLET_NODE_ID_BASE + (edges.len() as u64) * 1_000,
                        ),
                        None => (
                            road.points[seg_start..=i].to_vec(),
                            nids[seg_start..=i].to_vec(),
                        ),
                    };
                    let length_m = polyline_length(&sub_pts);
                    let from_node = sub_nids[0];
                    let to_node = *sub_nids.last().unwrap();

                    if length_m > 1e-4 || from_node != to_node {
                        let idx = edges.len();
                        edges.push(RoadEdge {
                            idx,
                            way_id: road.id,
                            name: road.name.clone(),
                            kind: road.kind,
                            surface: road.surface,
                            width_m,
                            shoulder_m,
                            has_explicit_width: road.width_m.is_some_and(|w| w > 0.5),
                            lanes: road.lanes.max(1),
                            oneway: road.oneway,
                            bridge: road.bridge,
                            bridge_structure: road.bridge_structure,
                            tunnel: road.tunnel,
                            layer: road.layer,
                            from_node,
                            to_node,
                            node_ids: sub_nids,
                            points: sub_pts,
                            length_m,
                        });
                        adjacency.entry(from_node).or_default().push(EdgeRef {
                            edge_idx: idx,
                            to_node,
                            forward: true,
                        });
                        if !road.oneway && from_node != to_node {
                            adjacency.entry(to_node).or_default().push(EdgeRef {
                                edge_idx: idx,
                                to_node: from_node,
                                forward: false,
                            });
                        }
                    }
                    seg_start = i;
                }
            }
        }

        Ok(Self {
            nodes,
            edges,
            adjacency,
        })
    }

    /// Find the nearest topological graph node to a 2D world point `(x, z)`.
    /// When `drivable_only` is true, prefers nodes incident to at least one drivable edge.
    pub fn nearest_node(&self, pos: Point2, drivable_only: bool) -> Option<u64> {
        let mut best: Option<(u64, f64)> = None;
        for (&nid, node) in &self.nodes {
            if drivable_only {
                let has_drivable = self
                    .adjacency
                    .get(&nid)
                    .map(|adj| adj.iter().any(|er| self.edges[er.edge_idx].kind.is_drivable()))
                    .unwrap_or(false);
                if !has_drivable {
                    continue;
                }
            }
            let d = node.pos.dist_sq(pos);
            if best.is_none_or(|(_, bd)| d < bd) {
                best = Some((nid, d));
            }
        }
        best.map(|(id, _)| id)
    }

    /// Find the closest edge endpoint (or edge index + projected point) to a 2D point.
    pub fn nearest_point_on_graph(&self, pos: Point2) -> Option<(usize, Point2, f64)> {
        self.nearest_point_on_graph_for(pos, RouteStrategy::Auto)
    }

    /// Closest drivable way the style admits to `pos`, as `(edge index, projection, distance)`.
    fn nearest_point_on_graph_for(
        &self,
        pos: Point2,
        strategy: RouteStrategy,
    ) -> Option<(usize, Point2, f64)> {
        let mut best: Option<(usize, Point2, f64)> = None;
        for edge in &self.edges {
            if !edge.kind.is_drivable() || !edge.allows_strategy(strategy) {
                continue;
            }
            for w in edge.points.windows(2) {
                let (d, _, proj) = closest_point_on_segment(pos, w[0], w[1]);
                if best.is_none_or(|(_, _, bd)| d < bd) {
                    best = Some((edge.idx, proj, d));
                }
            }
        }
        best
    }

    fn pick_edge_endpoint(&self, edge_idx: usize, proj: Point2, bias_target: Option<Point2>) -> u64 {
        let edge = &self.edges[edge_idx];
        let p_from = self.nodes.get(&edge.from_node).map_or(proj, |n| n.pos);
        let p_to = self.nodes.get(&edge.to_node).map_or(proj, |n| n.pos);
        let score_from = p_from.dist(proj) + bias_target.map_or(0.0, |t| 0.15 * p_from.dist(t));
        let score_to = p_to.dist(proj) + bias_target.map_or(0.0, |t| 0.15 * p_to.dist(t));
        if score_from <= score_to {
            edge.from_node
        } else {
            edge.to_node
        }
    }

    /// Nearest projection of `pt` on `edge`, as `(distance, projection, distance along the edge)`.
    fn nearest_on_edge(&self, edge: &RoadEdge, pt: Point2) -> Option<(f64, Point2, f64)> {
        let mut best: Option<(f64, Point2, f64)> = None;
        let mut along = 0.0;
        for w in edge.points.windows(2) {
            let seg = w[0].dist(w[1]);
            let (d, t, proj) = closest_point_on_segment(pt, w[0], w[1]);
            let at = along + t * seg;
            if best.is_none_or(|(bd, _, _)| d < bd) {
                best = Some((d, proj, at));
            }
            along += seg;
        }
        best
    }

    /// What it costs to hang the click on each candidate: the metres to the way plus what the
    /// way is. A click between two ways picks the bigger road, so a lane beside the road never
    /// steals it; a click that landed on a way hangs on that one unless another way is worth the
    /// move: the in-and-out the way costs when it is a short branch off a bigger road, or
    /// [`CLICK_OFF_ROAD_COST_M`] when it runs on its own.
    fn waypoint_snap_costs(
        &self,
        candidates: &[SnapCandidate],
        strategy: RouteStrategy,
    ) -> Vec<f64> {
        let ranks: Vec<u8> = candidates
            .iter()
            .map(|c| way_rank(self.edges[c.edge_idx].kind))
            .collect();
        // A click that landed on a way only holds the route there when that way is where the stage
        // goes: a click on the first metres of a village street that joins the road twenty metres
        // on is a click on the road, and the drive up the street and back is the whole of what
        // keeping it costs. The excursion the way forces is the price of moving the click, capped
        // by the flat one, so a way that runs on its own for longer than that keeps the click.
        let clicked = candidates
            .iter()
            .zip(&ranks)
            .any(|(c, _)| c.snap_m <= CLICK_ON_WAY_M);
        let move_click_cost = candidates
            .iter()
            .find(|candidate| candidate.snap_m <= CLICK_ON_WAY_M)
            .and_then(|candidate| self.click_excursion_m(candidate))
            .map_or(CLICK_OFF_ROAD_COST_M, |metres| {
                metres.min(CLICK_OFF_ROAD_COST_M)
            });
        // Only the automatic trace promises to be «la carretera que hay»; the gravel and urban
        // styles are asking for the little ways on purpose.
        let near_best = candidates
            .iter()
            .zip(&ranks)
            .filter(|(c, _)| c.snap_m <= SNAP_HIERARCHY_WINDOW_M)
            .map(|(_, &rank)| rank)
            .max()
            .filter(|_| strategy == RouteStrategy::Auto);
        candidates
            .iter()
            .zip(&ranks)
            .map(|(candidate, &rank)| {
                let mut cost = candidate.snap_m;
                if candidate.far {
                    cost += candidate.snap_m * (SNAP_CORRIDOR_COST_FACTOR - 1.0);
                }
                // Two ways to be an alternative to the way the click landed on: the lane beside
                // the road, which is the wrong side of the hierarchy and pays for it, and a way
                // of the same or a bigger class, which pays the price of moving the click and
                // nothing else. A metre of village street the click happens to fall on is worth
                // less than a metre of the road the stage drives twenty metres away.
                if candidate.snap_m > CLICK_ON_WAY_M {
                    if clicked {
                        cost += move_click_cost;
                    } else if near_best.is_some_and(|best| rank < best) {
                        cost += SNAP_HIERARCHY_COST_M;
                    }
                }
                cost
            })
            .collect()
    }

    /// What hanging a click on `candidate` would drive in and out, in metres, when the way it sits
    /// on ends there and a wider one carries on: twice the distance from the projection to the
    /// nearest end of its edge where a way of a bigger class takes over and the way itself does not
    /// run on. `None` when no bigger way is within [`CLICK_SHORT_EXCURSION_M`] of the projection or
    /// the same way carries on past that end, because then the click is where the stage goes.
    fn click_excursion_m(&self, candidate: &SnapCandidate) -> Option<f64> {
        let edge = &self.edges[candidate.edge_idx];
        let rank = way_rank(edge.kind);
        let along = if candidate.forward {
            candidate.offset_m
        } else {
            edge.length_m - candidate.offset_m
        }
        .clamp(0.0, edge.length_m);
        let mut best: Option<f64> = None;
        for (node, to_end_m) in [(edge.from_node, along), (edge.to_node, edge.length_m - along)] {
            if !(0.0..=CLICK_SHORT_EXCURSION_M).contains(&to_end_m) {
                continue;
            }
            let incident = self.adjacency.get(&node).into_iter().flatten();
            let mut wider = false;
            let mut runs_on = false;
            for other in incident {
                if other.edge_idx == edge.idx {
                    continue;
                }
                let way = &self.edges[other.edge_idx];
                if way.way_id == edge.way_id {
                    runs_on = true;
                } else if way.kind.is_drivable() && way_rank(way.kind) > rank {
                    wider = true;
                }
            }
            if wider && !runs_on {
                best = Some(best.map_or(to_end_m, |current: f64| current.min(to_end_m)));
            }
        }
        best.map(|to_end_m| to_end_m * 2.0)
    }

    /// Every drivable way orientation the route may hang a click on.
    ///
    /// The ways at the click first: those within [`SNAP_CANDIDATE_RADIUS_M`], both carriageways of
    /// a divided road included so the route can pick the one that goes toward the next point.
    ///
    /// On top of them, the ways that carry the stage on: a click that fell next to a lesser way —
    /// on the shoulder of a branch the stage does not drive, or between two mapped lines — also
    /// hangs on the nearest bigger roads whose line runs the way the stage is going there, up to
    /// [`SNAP_CORRIDOR_RADIUS_M`] away. Those cost twice the metres between the click and the way
    /// ([`SNAP_CORRIDOR_COST_FACTOR`]), so a detour into a branch and back never beats moving the
    /// click across unless the branch really is where the stage has to go.
    fn snap_candidates(
        &self,
        pt: Point2,
        strategy: RouteStrategy,
        travel: Option<Point2>,
    ) -> Vec<SnapCandidate> {
        let mut out = self.snap_candidates_near(pt, strategy);
        // The nearest way of the whole graph, asked for once: a click in the middle of nowhere
        // hangs on it, and it is what tells «the way the click fell next to» from «a way that is
        // 200 m away across the fields».
        let nearest = self.nearest_point_on_graph_for(pt, strategy);
        let nearest_m = out
            .first()
            .map(|candidate| candidate.snap_m)
            .or_else(|| nearest.map(|(_, _, distance)| distance))
            .unwrap_or(f64::INFINITY);
        let nearest_rank = out
            .first()
            .map(|candidate| way_rank(self.edges[candidate.edge_idx].kind))
            .or_else(|| nearest.map(|(edge_idx, _, _)| way_rank(self.edges[edge_idx].kind)));
        // A click that lands on a way is a click on that way, and the route starts there; and a
        // click in the middle of the fields hangs on the nearest way, as it always did. The ways
        // that carry the stage on are for the click that fell next to a lesser way: it is not the
        // way the stage drives, but it is not a field either.
        let on_a_way = out
            .iter()
            .any(|candidate| candidate.snap_m <= CLICK_ON_WAY_M);
        if !on_a_way && nearest_m <= SNAP_CORRIDOR_NEAR_M {
            // The way the click fell next to takes part in the choice whatever the metres between
            // the two: the corridor offers the roads that carry the stage on *on top of* it, never
            // instead of it, or a click 30 m from a lane hangs on the road across the fields.
            if let Some((edge_idx, proj, snap_m)) = nearest {
                if !out.iter().any(|candidate| candidate.edge_idx == edge_idx) {
                    let edge = &self.edges[edge_idx];
                    let along = self
                        .nearest_on_edge(edge, proj)
                        .map_or(0.0, |(_, _, at)| at)
                        .clamp(0.0, edge.length_m);
                    out.push(SnapCandidate {
                        edge_idx,
                        forward: true,
                        offset_m: along,
                        proj,
                        snap_m,
                        far: false,
                    });
                    if !edge.oneway && edge.from_node != edge.to_node {
                        out.push(SnapCandidate {
                            edge_idx,
                            forward: false,
                            offset_m: (edge.length_m - along).max(0.0),
                            proj,
                            snap_m,
                            far: false,
                        });
                    }
                }
            }
            for (edge_idx, proj, along, snap_m) in self.ways_towards(pt, travel, strategy) {
                let edge = &self.edges[edge_idx];
                // The corridor is for the roads that outrank the way the click fell next to. A
                // way of the same rank that runs the way the stage goes is the same road to the
                // driver — a service lane beside the road it serves, the other line of a street
                // drawn twice — and it is offered too: refusing it is what drove a stage sixty
                // metres off its road, up a driveway and back.
                if out.iter().any(|candidate| candidate.edge_idx == edge_idx)
                    || nearest_rank.is_some_and(|rank| way_rank(edge.kind) < rank)
                {
                    continue;
                }
                out.push(SnapCandidate {
                    edge_idx,
                    forward: true,
                    offset_m: along,
                    proj,
                    snap_m,
                    far: true,
                });
                if !edge.oneway && edge.from_node != edge.to_node {
                    out.push(SnapCandidate {
                        edge_idx,
                        forward: false,
                        offset_m: (edge.length_m - along).max(0.0),
                        proj,
                        snap_m,
                        far: true,
                    });
                }
            }
        }
        if out.is_empty() {
            // A click in the middle of nowhere still snaps, as it always did, to the closest way
            // the style admits instead of failing the whole route.
            if let Some((edge_idx, proj, d)) = nearest {
                let edge = &self.edges[edge_idx];
                let along = self
                    .nearest_on_edge(edge, proj)
                    .map_or(0.0, |(_, _, at)| at)
                    .clamp(0.0, edge.length_m);
                out.push(SnapCandidate {
                    edge_idx,
                    forward: true,
                    offset_m: along,
                    proj,
                    snap_m: d,
                    far: false,
                });
                if !edge.oneway && edge.from_node != edge.to_node {
                    out.push(SnapCandidate {
                        edge_idx,
                        forward: false,
                        offset_m: (edge.length_m - along).max(0.0),
                        proj,
                        snap_m: d,
                        far: false,
                    });
                }
            }
        }
        self.sort_candidates(out)
    }

    /// Nearest point of every way whose line runs along `travel`, as `(edge, projection, metres
    /// along the edge, metres from the click)`: the roads a click that landed off the road can
    /// hang on. Nearest first, at most [`MAX_CORRIDOR_CANDIDATES`], and only within
    /// [`SNAP_CORRIDOR_RADIUS_M`] of the click.
    fn ways_towards(
        &self,
        pt: Point2,
        travel: Option<Point2>,
        strategy: RouteStrategy,
    ) -> Vec<(usize, Point2, f64, f64)> {
        let Some(travel) = travel else {
            return Vec::new();
        };
        let mut found: Vec<(usize, Point2, f64, f64)> = Vec::new();
        for edge in &self.edges {
            if !edge.kind.is_drivable() || !edge.allows_strategy(strategy) || edge.points.len() < 2
            {
                continue;
            }
            let mut best: Option<(f64, Point2, f64, f64)> = None;
            let mut along = 0.0;
            for window in edge.points.windows(2) {
                let segment = window[0].dist(window[1]);
                let (distance, t, projection) = closest_point_on_segment(pt, window[0], window[1]);
                if distance <= SNAP_CORRIDOR_RADIUS_M && segment > 1e-6 {
                    let heading = (window[1] - window[0]).normalized();
                    if heading.dot(travel).abs() >= SNAP_CORRIDOR_DOT
                        && best.is_none_or(|(closest, _, _, _)| distance < closest)
                    {
                        best = Some((distance, projection, along + t * segment, distance));
                    }
                }
                along += segment;
            }
            if let Some((_, projection, at, distance)) = best {
                found.push((edge.idx, projection, at, distance));
            }
        }
        found.sort_by(|left, right| {
            left.3
                .total_cmp(&right.3)
                .then_with(|| left.0.cmp(&right.0))
        });
        found.truncate(MAX_CORRIDOR_CANDIDATES);
        found
    }

    /// The candidates within [`SNAP_CANDIDATE_RADIUS_M`] of `pt`, with no far-away fallback: what
    /// «the roads at this click» means when a reference route is measured between two clicks.
    fn snap_candidates_near(&self, pt: Point2, strategy: RouteStrategy) -> Vec<SnapCandidate> {
        let mut out = Vec::new();
        for edge in &self.edges {
            if !edge.kind.is_drivable() || !edge.allows_strategy(strategy) || edge.points.len() < 2
            {
                continue;
            }
            let Some((d, proj, along)) = self.nearest_on_edge(edge, pt) else {
                continue;
            };
            if d > SNAP_CANDIDATE_RADIUS_M {
                continue;
            }
            let along = along.clamp(0.0, edge.length_m);
            out.push(SnapCandidate {
                edge_idx: edge.idx,
                forward: true,
                offset_m: along,
                proj,
                snap_m: d,
                far: false,
            });
            if !edge.oneway && edge.from_node != edge.to_node {
                out.push(SnapCandidate {
                    edge_idx: edge.idx,
                    forward: false,
                    offset_m: (edge.length_m - along).max(0.0),
                    proj,
                    snap_m: d,
                    far: false,
                });
            }
        }
        let mut out = self.sort_candidates(out);
        // Dense junctions have dozens of ways inside the radius; the far-away nearest way the
        // route may still hang on is added by `snap_candidates` on top of these.
        out.truncate(MAX_SNAP_CANDIDATES);
        out
    }

    /// Candidates nearest first, ties broken by edge and direction so the order never depends on
    /// the way the ways were walked.
    fn sort_candidates(&self, mut out: Vec<SnapCandidate>) -> Vec<SnapCandidate> {
        out.sort_by(|a, b| {
            a.snap_m
                .total_cmp(&b.snap_m)
                .then_with(|| a.edge_idx.cmp(&b.edge_idx))
                .then_with(|| a.forward.cmp(&b.forward))
        });
        out
    }

    /// What to tell the user about one click: how far it had to move and whether it sat on a way
    /// the style refuses (a track under «Carretera»), which the route then never uses.
    fn waypoint_attachment(
        &self,
        click: Point2,
        candidate: &SnapCandidate,
        strategy: RouteStrategy,
    ) -> WaypointAttachment {
        let refused = self
            .nearest_point_on_graph_for(click, RouteStrategy::Auto)
            .and_then(|(edge_idx, _, distance)| {
                let edge = &self.edges[edge_idx];
                (!edge.allows_strategy(strategy) && distance + 1e-6 < candidate.snap_m)
                    .then_some(edge.kind)
            });
        WaypointAttachment {
            snap_m: candidate.snap_m,
            refused,
        }
    }

    /// How each click ends up on the road graph under `strategy`, in click order: the distance to
    /// the way the click hangs on and, when the click sat on a way the style refuses, its kind.
    pub fn waypoint_attachments(
        &self,
        points: &[Point2],
        strategy: RouteStrategy,
    ) -> Vec<WaypointAttachment> {
        points
            .iter()
            .enumerate()
            .map(|(index, &click)| {
                self.snap_candidates(click, strategy, stage_direction(points, index))
                    .first()
                    .map_or_else(WaypointAttachment::default, |candidate| {
                        self.waypoint_attachment(click, candidate, strategy)
                    })
            })
            .collect()
    }

    /// Unit travel direction of a candidate at its projection.
    fn candidate_direction(&self, candidate: &SnapCandidate) -> Point2 {
        let edge = &self.edges[candidate.edge_idx];
        let points = edge.directed_points(candidate.forward);
        let mut along = 0.0;
        for w in points.windows(2) {
            let seg = w[0].dist(w[1]);
            if along + seg >= candidate.offset_m - 1e-9 {
                return (w[1] - w[0]).normalized();
            }
            along += seg;
        }
        points
            .windows(2)
            .last()
            .map_or(Point2::new(1.0, 0.0), |w| (w[1] - w[0]).normalized())
    }

    /// How well a candidate points at `target`. Used only to break exact cost ties.
    fn candidate_alignment(&self, candidate: &SnapCandidate, target: Option<Point2>) -> f64 {
        let Some(target) = target else {
            return 0.0;
        };
        let delta = target - candidate.proj;
        if delta.norm() <= 1e-6 {
            return 0.0;
        }
        self.candidate_direction(candidate)
            .dot(delta.normalized())
    }

    /// Graph node where a candidate's directed traversal starts.
    fn candidate_start_node(&self, candidate: &SnapCandidate) -> u64 {
        let edge = &self.edges[candidate.edge_idx];
        if candidate.forward {
            edge.from_node
        } else {
            edge.to_node
        }
    }

    /// Graph node where a candidate's directed traversal ends.
    fn candidate_end_node(&self, candidate: &SnapCandidate) -> u64 {
        let edge = &self.edges[candidate.edge_idx];
        if candidate.forward {
            edge.to_node
        } else {
            edge.from_node
        }
    }

    /// Length of the leg a transition drives: the rest of the first way, the middle steps and the
    /// piece of the second way up to the click.
    fn transition_length(&self, from: &SnapCandidate, to: &SnapCandidate, path: &LegPath) -> f64 {
        if path.direct {
            (to.offset_m - from.offset_m).abs()
        } else {
            let from_edge = &self.edges[from.edge_idx];
            let from_m = if path.turn_round {
                from.offset_m.max(0.0)
            } else {
                (from_edge.length_m - from.offset_m).max(0.0)
            };
            let middle_m: f64 = path.middle.iter().map(EdgeStep::length_m).sum();
            from_m + middle_m + to.offset_m.max(0.0)
        }
    }

    /// What a leg that strays from the line its two clicks draw costs, on top of the ways it
    /// drives: the metres it drives beyond the metres between the two projections, at
    /// [`DETOUR_COST_PER_M`]. The projections and not the clicks, so that the same stage costs
    /// the same whether it was clicked on the road or on the line the map already snapped to it.
    fn detour_cost(&self, from: &SnapCandidate, to: &SnapCandidate, path: &LegPath) -> f64 {
        let leg_m = self.transition_length(from, to, path);
        (leg_m - from.proj.dist(to.proj)).max(0.0) * DETOUR_COST_PER_M
    }

    /// Shortest leg by road alone between two clicks, in metres: the length «Mixto» may not stray
    /// from by more than [`MIXED_MAX_DETOUR`]. `None` when a click has no road at hand, since then
    /// there is no road stretch to compare with and the track is the only way.
    fn best_road_leg_length(&self, from_pt: Point2, to_pt: Point2) -> Option<f64> {
        let from_side = self.snap_candidates_near(from_pt, RouteStrategy::FullRoad);
        let to_side = self.snap_candidates_near(to_pt, RouteStrategy::FullRoad);
        if from_side.is_empty() || to_side.is_empty() {
            return None;
        }
        let mut cache: PathCache = HashMap::new();
        let mut best: Option<f64> = None;
        for from in from_side.iter().take(MIXED_REFERENCE_CANDIDATES) {
            for to in to_side.iter().take(MIXED_REFERENCE_CANDIDATES) {
                let Some(path) =
                    self.best_transition(from, to, RouteStrategy::FullRoad, &mut cache)
                else {
                    continue;
                };
                let leg_m = self.transition_length(from, to, &path);
                if best.is_none_or(|current| leg_m < current) {
                    best = Some(leg_m);
                }
            }
        }
        best
    }

    /// Cheapest way to go from one candidate (projection + travel direction) to the next.
    fn best_transition(
        &self,
        from: &SnapCandidate,
        to: &SnapCandidate,
        strategy: RouteStrategy,
        cache: &mut PathCache,
    ) -> Option<LegPath> {
        let from_edge = &self.edges[from.edge_idx];
        let to_edge = &self.edges[to.edge_idx];
        if from.edge_idx == to.edge_idx
            && from.forward == to.forward
            && to.offset_m + 1e-6 >= from.offset_m
        {
            let cost = (to.offset_m - from.offset_m) * from_edge.strategy_cost_factor(strategy);
            return Some(LegPath {
                cost,
                middle: Vec::new(),
                direct: true,
                turn_round: false,
            });
        }

        // Leave the first edge along its own direction and join the second one at its start:
        // that is what keeps the route on the carriageway that actually goes forward.
        let entry_cost = to.offset_m.max(0.0) * to_edge.strategy_cost_factor(strategy);
        let mut leave: Vec<(f64, u64, bool)> = vec![(
            (from_edge.length_m - from.offset_m).max(0.0)
                * from_edge.strategy_cost_factor(strategy),
            self.candidate_end_node(from),
            false,
        )];
        // Or turn round at the click and come back down the same way. A stage that goes up to a
        // click and back — into a village and out, or onto a way that only joins the road behind
        // it — is driven as it is written; without this the only way back is round the whole
        // graph, and a leg of 200 m turns into kilometres of detour.
        if !from_edge.oneway && from_edge.from_node != from_edge.to_node {
            leave.push((
                from.offset_m.max(0.0) * from_edge.strategy_cost_factor(strategy)
                    + TURN_ROUND_COST_M,
                self.candidate_start_node(from),
                true,
            ));
        }
        let goal_node = self.candidate_start_node(to);
        let mut best: Option<LegPath> = None;
        for (leaving_cost, start_node, turn_round) in leave {
            let key = (start_node, goal_node);
            let middle = if start_node == goal_node {
                Some((0.0, Vec::new()))
            } else if let Some(cached) = cache.get(&key) {
                cached.clone()
            } else {
                let empty = HashSet::new();
                let found = self
                    .astar_path_with_strategy(start_node, goal_node, &empty, true, strategy)
                    .map(|steps| {
                        let cost = steps
                            .iter()
                            .map(|step| {
                                let edge = &self.edges[step.edge_idx];
                                step.length_m() * edge.strategy_cost_factor(strategy)
                            })
                            .sum::<f64>();
                        (cost, steps)
                    });
                cache.insert(key, found.clone());
                found
            };
            let Some((middle_cost, middle)) = middle else {
                continue;
            };
            let cost = leaving_cost + middle_cost + entry_cost;
            if best.as_ref().is_none_or(|current| cost < current.cost) {
                best = Some(LegPath {
                    cost,
                    middle,
                    direct: false,
                    turn_round,
                });
            }
        }
        best
    }

    /// Snaps a sequence of clicks and routes through it, choosing for each click the drivable
    /// way (either carriageway) that gives the cheapest legal route. The route starts and ends
    /// at the click projections; it never jumps to a graph node behind them.
    pub fn plan_route_with_strategy(
        &self,
        points: &[Point2],
        strategy: RouteStrategy,
    ) -> RoutePlan {
        let mut plan = RoutePlan::default();
        if points.is_empty() {
            return plan;
        }

        let candidates: Vec<Vec<SnapCandidate>> = points
            .iter()
            .enumerate()
            .map(|(index, &pt)| {
                self.snap_candidates(pt, strategy, stage_direction(points, index))
            })
            .collect();
        if candidates.iter().any(Vec::is_empty) {
            // No drivable way at all: keep the old nearest-node snap so callers still get points.
            plan.snapped = points
                .iter()
                .map(|&pt| {
                    self.nearest_node(pt, true)
                        .and_then(|nid| self.nodes.get(&nid).map(|n| n.pos))
                        .map_or((pt, "Road".to_string()), |pos| (pos, "Road".to_string()))
                })
                .collect();
            return plan;
        }

        let label_for = |candidate: &SnapCandidate| way_label(&self.edges[candidate.edge_idx]);

        if points.len() == 1 {
            let candidate = candidates[0][0];
            plan.snapped = vec![(candidate.proj, label_for(&candidate))];
            plan.attachments = vec![self.waypoint_attachment(points[0], &candidate, strategy)];
            plan.choices = self.waypoint_choices(&candidates, &[0]);
            return plan;
        }

        let count = points.len();
        // What the click itself costs at each waypoint, before any driving: how far it is from the
        // way and what the way is.
        let snap_costs: Vec<Vec<f64>> = candidates
            .iter()
            .map(|list| self.waypoint_snap_costs(list, strategy))
            .collect();
        let mut costs: Vec<Vec<f64>> = candidates
            .iter()
            .map(|list| vec![f64::INFINITY; list.len()])
            .collect();
        let mut transitions: Vec<Vec<Option<RouteTransition>>> = candidates
            .iter()
            .map(|list| vec![None; list.len()])
            .collect();
        for (index, snap) in snap_costs[0].iter().enumerate() {
            costs[0][index] = *snap;
        }

        for i in 1..count {
            let mut path_cache: PathCache = HashMap::new();
            let mut road_cache: PathCache = HashMap::new();
            // «Mixto» acepta tierra cuando es el paso natural, no cuando es un rodeo: el tramo
            // entre dos puntos seguidos no puede salir más de un 20 % más largo que el mejor
            // tramo por carretera entre esos mismos dos puntos.
            let road_reference = if strategy == RouteStrategy::MixedGravel {
                self.best_road_leg_length(points[i - 1], points[i])
            } else {
                None
            };
            for (next_idx, next) in candidates[i].iter().enumerate() {
                let mut best: Option<(f64, f64, RouteTransition)> = None;
                for (prev_idx, prev) in candidates[i - 1].iter().enumerate() {
                    let base = costs[i - 1][prev_idx];
                    if !base.is_finite() {
                        continue;
                    }
                    let Some(mut path) =
                        self.best_transition(prev, next, strategy, &mut path_cache)
                    else {
                        continue;
                    };
                    if let Some(reference) = road_reference {
                        let leg_m = self.transition_length(prev, next, &path);
                        if leg_m > reference * MIXED_MAX_DETOUR {
                            // El atajo por tierra es un rodeo: ese mismo par de puntos se une
                            // por carretera.
                            let Some(road_path) = self.best_transition(
                                prev,
                                next,
                                RouteStrategy::FullRoad,
                                &mut road_cache,
                            ) else {
                                continue;
                            };
                            path = road_path;
                        }
                    }
                    let total = base
                        + path.cost
                        + snap_costs[i][next_idx]
                        + self.detour_cost(prev, next, &path);
                    // Exact cost ties go to the carriageway pointing at the next click.
                    let tie = self.candidate_alignment(prev, points.get(i).copied())
                        + self.candidate_alignment(next, points.get(i + 1).copied());
                    let better = best.as_ref().is_none_or(|(best_cost, best_tie, _)| {
                        total < *best_cost - 1e-3
                            || ((total - *best_cost).abs() <= 1e-3 && tie > *best_tie)
                    });
                    if better {
                        best = Some((
                            total,
                            tie,
                            RouteTransition {
                                prev_idx,
                                path,
                            },
                        ));
                    }
                }
                if let Some((cost, _, transition)) = best {
                    costs[i][next_idx] = cost;
                    transitions[i][next_idx] = Some(transition);
                }
            }
        }

        let Some(last_idx) = (0..candidates[count - 1].len())
            .filter(|&idx| costs[count - 1][idx].is_finite())
            .min_by(|&a, &b| costs[count - 1][a].total_cmp(&costs[count - 1][b]))
        else {
            // No legal route: still report where each click snapped.
            plan.snapped = candidates
                .iter()
                .map(|list| (list[0].proj, label_for(&list[0])))
                .collect();
            plan.attachments = points
                .iter()
                .zip(&candidates)
                .map(|(&click, list)| self.waypoint_attachment(click, &list[0], strategy))
                .collect();
            plan.choices = self.waypoint_choices(&candidates, &vec![0; count]);
            return plan;
        };

        let mut chosen = vec![0usize; count];
        chosen[count - 1] = last_idx;
        for i in (1..count).rev() {
            let Some(transition) = transitions[i][chosen[i]].as_ref() else {
                plan.snapped = candidates
                    .iter()
                    .map(|list| (list[0].proj, label_for(&list[0])))
                    .collect();
                return plan;
            };
            chosen[i - 1] = transition.prev_idx;
        }

        let mut steps: Vec<EdgeStep> = Vec::new();
        // Steps of every leg, so the U-turn detector reads what the route really drives.
        let mut leg_steps: Vec<(usize, usize)> = Vec::with_capacity(count.saturating_sub(1));
        for i in 0..count - 1 {
            let first = steps.len();
            let from = candidates[i][chosen[i]];
            let to = candidates[i + 1][chosen[i + 1]];
            let transition = transitions[i + 1][chosen[i + 1]]
                .as_ref()
                .expect("chosen transition exists");
            if transition.path.direct {
                steps.push(EdgeStep {
                    edge_idx: from.edge_idx,
                    forward: from.forward,
                    start_m: from.offset_m.min(to.offset_m),
                    end_m: from.offset_m.max(to.offset_m),
                });
            } else {
                let from_edge = &self.edges[from.edge_idx];
                if transition.path.turn_round {
                    // Back down the way the route came in, from the click to the node it entered
                    // the way by: the same piece read the other way round.
                    if from.offset_m > 1e-6 {
                        steps.push(EdgeStep {
                            edge_idx: from.edge_idx,
                            forward: !from.forward,
                            start_m: from_edge.length_m - from.offset_m,
                            end_m: from_edge.length_m,
                        });
                    }
                } else if from_edge.length_m - from.offset_m > 1e-6 {
                    steps.push(EdgeStep {
                        edge_idx: from.edge_idx,
                        forward: from.forward,
                        start_m: from.offset_m,
                        end_m: from_edge.length_m,
                    });
                }
                steps.extend(transition.path.middle.iter().copied());
                if to.offset_m > 1e-6 {
                    steps.push(EdgeStep {
                        edge_idx: to.edge_idx,
                        forward: to.forward,
                        start_m: 0.0,
                        end_m: to.offset_m,
                    });
                }
            }
            leg_steps.push((first, steps.len()));
        }

        // A leg that drives much farther than the line the two clicks draw is the route going
        // round something: the ways are not joined where the stage goes. It is reported, never
        // silently driven.
        for (index, &(first, last)) in leg_steps.iter().enumerate() {
            let leg_m: f64 = steps[first..last].iter().map(EdgeStep::length_m).sum();
            let straight_m = candidates[index][chosen[index]]
                .proj
                .dist(candidates[index + 1][chosen[index + 1]].proj);
            if leg_m > straight_m * DETOUR_WARN_RATIO && leg_m - straight_m > DETOUR_WARN_EXCESS_M {
                plan.detours.push(RouteDetour {
                    waypoint_index: index,
                    leg_m,
                    straight_m,
                });
            }
        }

        for step in &steps {
            let edge = &self.edges[step.edge_idx];
            for point in partial_edge_points(edge, *step) {
                if plan
                    .route_points
                    .last()
                    .is_none_or(|previous| previous.dist(point) > 1e-3)
                {
                    plan.route_points.push(point);
                }
            }
        }
        plan.length_m = plan
            .route_points
            .windows(2)
            .map(|w| w[0].dist(w[1]))
            .sum();

        plan.snapped = chosen
            .iter()
            .enumerate()
            .map(|(i, &index)| {
                let candidate = candidates[i][index];
                (candidate.proj, label_for(&candidate))
            })
            .collect();
        plan.attachments = chosen
            .iter()
            .enumerate()
            .map(|(i, &index)| {
                self.waypoint_attachment(points[i], &candidates[i][index], strategy)
            })
            .collect();

        // A U-turn is reported only when the traced route really drives a stretch back the other
        // way round — the same edge reversed, or the parallel carriageway of a divided road. A
        // sharp junction that turns back without reusing the road is not a U-turn.
        plan.uturns = self.route_u_turns(&steps, &leg_steps, &plan.snapped);
        plan.choices = self.waypoint_choices(&candidates, &chosen);
        plan.doubled_back = self.doubled_back_stretches(&steps);

        plan.steps = steps;
        plan
    }

    /// Which way each click hung on, and the other ways within reach of it that the route could
    /// have taken instead.
    fn waypoint_choices(
        &self,
        candidates: &[Vec<SnapCandidate>],
        chosen: &[usize],
    ) -> Vec<WaypointChoice> {
        candidates
            .iter()
            .zip(chosen)
            .map(|(list, &picked)| {
                let chosen = list.get(picked).map(|candidate| self.waypoint_road(candidate));
                let mut alternatives: Vec<WaypointRoad> = Vec::new();
                if let Some(chosen) = chosen.as_ref() {
                    for candidate in list {
                        let road = self.waypoint_road(candidate);
                        if road.way_id == chosen.way_id
                            || road.snap_m > SNAP_CANDIDATE_RADIUS_M
                            || alternatives.iter().any(|seen| seen.way_id == road.way_id)
                        {
                            continue;
                        }
                        alternatives.push(road);
                    }
                }
                WaypointChoice {
                    chosen,
                    alternatives,
                }
            })
            .collect()
    }

    /// One candidate as the way it sits on, named the way the plan names it.
    fn waypoint_road(&self, candidate: &SnapCandidate) -> WaypointRoad {
        let edge = &self.edges[candidate.edge_idx];
        WaypointRoad {
            way_id: edge.way_id,
            name: way_label(edge),
            kind: edge.kind,
            snap_m: candidate.snap_m,
        }
    }

    /// Stretches of `steps` the route drives twice, the second time the other way round.
    ///
    /// An out-and-back is what a waypoint at the end of a way that goes nowhere else asks for: the
    /// route has to drive in to the click and drive out along the same road. Every such stretch is
    /// reported here, with the way it happens on and the point where the route turns round, so the
    /// activity log can say where the stage doubles back instead of leaving the driver to find it.
    pub fn doubled_back_stretches(&self, steps: &[EdgeStep]) -> Vec<RouteDoubleBack> {
        let mut start_m = Vec::with_capacity(steps.len());
        let mut walked = 0.0;
        for step in steps {
            start_m.push(walked);
            walked += step.length_m();
        }
        let mut out: Vec<RouteDoubleBack> = Vec::new();
        let mut index = 0;
        while index < steps.len() {
            let turn = (index + 1..steps.len())
                .take_while(|&after| start_m[after] - start_m[index] <= DOUBLED_BACK_SEARCH_M)
                .find(|&after| self.step_doubles_back(&steps[index], &steps[after]));
            let Some(after) = turn else {
                index += 1;
                continue;
            };
            // The stretch runs to the last step that comes back over ground the stretch already
            // drove, not to the first one: a lane is driven in and out in as many pieces as the
            // ways are split into.
            let mut end = after;
            for next in after + 1..steps.len() {
                if start_m[next] - start_m[index] > DOUBLED_BACK_SEARCH_M
                    || !(index..next).any(|earlier| self.step_doubles_back(&steps[earlier], &steps[next]))
                {
                    break;
                }
                end = next;
            }
            let edge = &self.edges[steps[index].edge_idx];
            out.push(RouteDoubleBack {
                start_m: start_m[index],
                end_m: start_m[end] + steps[end].length_m(),
                way_id: edge.way_id,
                name: way_label(edge),
                turn_at: self.furthest_point(&steps[index..=end]),
            });
            index = end + 1;
        }
        out
    }

    /// Point of `steps` farthest from where they start: where the route turns round.
    fn furthest_point(&self, steps: &[EdgeStep]) -> Point2 {
        let from = steps
            .first()
            .and_then(|step| self.step_points(step).first().copied())
            .unwrap_or(Point2::new(0.0, 0.0));
        let mut turn_at = from;
        let mut best = 0.0;
        for step in steps {
            for point in self.step_points(step) {
                let distance = point.dist(from);
                if distance > best {
                    best = distance;
                    turn_at = point;
                }
            }
        }
        turn_at
    }

    /// U-turns the traced route really makes, one per click the route is heading for when it turns.
    ///
    /// Only a report: the route is never trimmed nor corrected, since the click order decides it.
    fn route_u_turns(
        &self,
        steps: &[EdgeStep],
        legs: &[(usize, usize)],
        snapped: &[(Point2, String)],
    ) -> Vec<RouteUturn> {
        let mut step_end_m = Vec::with_capacity(steps.len());
        let mut walked = 0.0;
        for step in steps {
            walked += step.length_m();
            step_end_m.push(walked);
        }
        let mut waypoint_m = Vec::with_capacity(legs.len());
        let mut reached = 0.0;
        for &(first, end) in legs {
            if end > first {
                reached = step_end_m[end - 1];
            }
            waypoint_m.push(reached);
        }

        let mut doubles_back_at: Vec<f64> = Vec::new();
        let mut walked = 0.0;
        for (index, step) in steps.iter().enumerate() {
            let mut connector_m = 0.0;
            for after in &steps[index + 1..] {
                if self.step_doubles_back(step, after) {
                    doubles_back_at.push(walked + step.length_m());
                    break;
                }
                // A crossover between the two carriageways may sit in between, but no more.
                connector_m += after.length_m();
                if connector_m > UTURN_CONNECTOR_MAX_M {
                    break;
                }
            }
            walked += step.length_m();
        }

        let mut uturns: Vec<RouteUturn> = Vec::new();
        for turn_m in doubles_back_at {
            let Some(index) = waypoint_m.iter().position(|&m| m + 1e-6 >= turn_m) else {
                continue;
            };
            let waypoint_index = index + 1;
            if uturns
                .iter()
                .any(|uturn| uturn.waypoint_index == waypoint_index)
            {
                continue;
            }
            uturns.push(RouteUturn {
                waypoint_index,
                position: snapped[waypoint_index].0,
            });
        }
        uturns
    }

    /// Polyline of a (possibly partial) edge step, in traversal order.
    fn step_points(&self, step: &EdgeStep) -> Vec<Point2> {
        partial_edge_points(&self.edges[step.edge_idx], *step)
    }

    /// Unit travel direction of a step, at its end (`at_end`) or at its start.
    fn step_heading(&self, step: &EdgeStep, at_end: bool) -> Point2 {
        let points = self.step_points(step);
        let mut pairs = points.windows(2).map(|w| (w[0], w[1]));
        let pair = if at_end {
            pairs.rev().find(|(from, to)| to.dist(*from) > 1e-6)
        } else {
            pairs.find(|(from, to)| to.dist(*from) > 1e-6)
        };
        pair.map_or_else(
            || edge_entry_tangent(&self.edges[step.edge_idx], step.forward),
            |(from, to)| (to - from).normalized(),
        )
    }

    /// Points of the first or last [`UTURN_SAMPLE_SPAN_M`] metres of a step.
    fn step_end_points(&self, step: &EdgeStep, from_end: bool) -> Vec<Point2> {
        let points = self.step_points(step);
        let ordered: Vec<Point2> = if from_end {
            points.iter().rev().copied().collect()
        } else {
            points
        };
        let mut walked = 0.0;
        let mut out: Vec<Point2> = ordered.first().copied().into_iter().collect();
        for window in ordered.windows(2) {
            walked += window[0].dist(window[1]);
            if walked > UTURN_SAMPLE_SPAN_M {
                break;
            }
            out.push(window[1]);
        }
        out
    }

    /// Whether `after` drives back along the stretch `before` just came through.
    fn step_doubles_back(&self, before: &EdgeStep, after: &EdgeStep) -> bool {
        if before.edge_idx == after.edge_idx {
            return before.forward != after.forward;
        }
        let first = &self.edges[before.edge_idx];
        let second = &self.edges[after.edge_idx];
        if !(first.oneway && second.oneway) {
            return false;
        }
        // The other carriageway of a divided road runs the opposite way, right next to the first.
        if self.step_heading(before, true).dot(self.step_heading(after, false)) > UTURN_OPPOSITE_DOT
        {
            return false;
        }
        let arriving = self.step_end_points(before, true);
        let leaving = self.step_end_points(after, false);
        arriving
            .iter()
            .any(|a| leaving.iter().any(|b| a.dist(*b) <= UTURN_TWIN_MAX_GAP_M))
    }

    /// Snap arbitrary map-click points onto the nearest drivable roads and trace the shortest road polyline.
    pub fn snap_and_route_points(&self, points: &[Point2]) -> (Vec<(Point2, String)>, Vec<Point2>) {
        self.snap_and_route_points_with_strategy(points, RouteStrategy::Auto)
    }

    /// Snap arbitrary map-click points onto the nearest drivable roads and trace a strategy-weighted road polyline.
    pub fn snap_and_route_points_with_strategy(
        &self,
        points: &[Point2],
        strategy: RouteStrategy,
    ) -> (Vec<(Point2, String)>, Vec<Point2>) {
        let plan = self.plan_route_with_strategy(points, strategy);
        (plan.snapped, plan.route_points)
    }

    /// Automatically synthesizes an editable set of waypoints and continuous route polyline inside the graph
    /// according to [`RouteStrategy`] (`FullRoad`, `UrbanCircuit`, `MixedGravel`, or `Auto`).
    pub fn auto_trace_route(
        &self,
        strategy: RouteStrategy,
        is_circuit: bool,
    ) -> (Vec<(Point2, String)>, Vec<Point2>) {
        let want_circuit = is_circuit || strategy == RouteStrategy::UrbanCircuit;
        if want_circuit {
            let target = Some((1100.0, 5200.0));
            if let Ok(cycle_steps) = self.find_best_simple_cycle_with_strategy(None, None, target, strategy) {
                let mut poly = Vec::new();
                self.append_steps_points(&cycle_steps, &mut poly);
                if poly.len() >= 3 {
                    let wps = self.sample_editable_waypoints_from_steps(&cycle_steps, 5, true);
                    if wps.len() >= 3 {
                        return (wps, poly);
                    }
                }
            }
        }

        // Las carreteras públicas asfaltadas mandan: los caminos de tierra solo entran cuando no
        // hay una carretera que llevar al trazado, o cuando el estilo elegido los pide.
        let prefer_paved = matches!(strategy, RouteStrategy::Auto | RouteStrategy::FullRoad);
        let best = if prefer_paved {
            self.trace_open_route(strategy, true)
                .filter(|(_, steps)| self.steps_length_m(steps) >= MIN_PAVED_ROUTE_M)
        } else {
            None
        };
        let best = best.or_else(|| self.trace_open_route(strategy, false));

        if let Some((_, steps)) = best {
            let mut poly = Vec::new();
            self.append_steps_points(&steps, &mut poly);
            let wps = self.sample_editable_waypoints_from_steps(&steps, 5, false);
            if wps.len() >= 2 && poly.len() >= 2 {
                return (wps, poly);
            }
        }
        (Vec::new(), Vec::new())
    }

    fn steps_length_m(&self, steps: &[EdgeStep]) -> f64 {
        steps.iter().map(EdgeStep::length_m).sum()
    }

    /// Longest/best-affinity open route inside the loaded road network (2-sweep weighted diameter).
    /// With `paved_only` the walk never leaves the paved public carriageways.
    fn trace_open_route(
        &self,
        strategy: RouteStrategy,
        paved_only: bool,
    ) -> Option<(f64, Vec<EdgeStep>)> {
        let mut undirected: HashMap<u64, Vec<(usize, u64, bool)>> = HashMap::new();
        let mut preferred_nodes: Vec<u64> = Vec::new();
        for edge in &self.edges {
            if !edge.kind.is_drivable() {
                continue;
            }
            if paved_only
                && (edge.kind == HighwayKind::Raceway
                    || !matches!(
                        edge.surface,
                        RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone
                    ))
            {
                continue;
            }
            undirected
                .entry(edge.from_node)
                .or_default()
                .push((edge.idx, edge.to_node, true));
            if edge.from_node != edge.to_node {
                undirected
                    .entry(edge.to_node)
                    .or_default()
                    .push((edge.idx, edge.from_node, false));
            }
            let edge_preferred = match strategy {
                RouteStrategy::FullRoad | RouteStrategy::Auto => matches!(
                    edge.kind,
                    HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary | HighwayKind::Raceway
                ),
                RouteStrategy::UrbanCircuit => matches!(
                    edge.kind,
                    HighwayKind::Residential | HighwayKind::Tertiary | HighwayKind::Secondary
                ),
                RouteStrategy::MixedGravel => {
                    edge.kind == HighwayKind::Track
                        || edge.kind == HighwayKind::Unclassified
                        || !matches!(edge.surface, RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone)
                }
            };
            if edge_preferred && preferred_nodes.len() < 32 {
                preferred_nodes.push(edge.from_node);
            }
        }

        if undirected.is_empty() {
            return None;
        }

        // Gather spatial extreme seeds + preferred seeds
        let mut seeds: Vec<u64> = Vec::new();
        if let Some((&n_min_x, _)) = undirected.iter().min_by(|a, b| {
            self.nodes[a.0].pos.x.partial_cmp(&self.nodes[b.0].pos.x).unwrap_or(Ordering::Equal)
        }) {
            seeds.push(n_min_x);
        }
        if let Some((&n_max_x, _)) = undirected.iter().max_by(|a, b| {
            self.nodes[a.0].pos.x.partial_cmp(&self.nodes[b.0].pos.x).unwrap_or(Ordering::Equal)
        }) {
            seeds.push(n_max_x);
        }
        if let Some((&n_min_z, _)) = undirected.iter().min_by(|a, b| {
            self.nodes[a.0].pos.z.partial_cmp(&self.nodes[b.0].pos.z).unwrap_or(Ordering::Equal)
        }) {
            seeds.push(n_min_z);
        }
        for nid in preferred_nodes.into_iter().take(4) {
            if !seeds.contains(&nid) {
                seeds.push(nid);
            }
        }

        let sweep_farthest = |start: u64| -> Option<(f64, u64, Vec<EdgeStep>)> {
            let mut best_cost: HashMap<u64, f64> = HashMap::new();
            let mut prev: HashMap<u64, (u64, usize, bool)> = HashMap::new();
            let mut heap: BinaryHeap<HeapState> = BinaryHeap::new();
            best_cost.insert(start, 0.0);
            heap.push(HeapState {
                f_score: 0.0,
                g_score: 0.0,
                node: start,
            });
            while let Some(HeapState { g_score, node, .. }) = heap.pop() {
                if g_score > best_cost.get(&node).copied().unwrap_or(f64::INFINITY) + 1e-6 {
                    continue;
                }
                if let Some(nbrs) = undirected.get(&node) {
                    for &(e_idx, to_n, fwd) in nbrs {
                        let edge = &self.edges[e_idx];
                        let step_cost = (edge.length_m.max(0.5)) * edge.strategy_cost_factor(strategy);
                        let ng = g_score + step_cost;
                        if ng + 1e-6 < best_cost.get(&to_n).copied().unwrap_or(f64::INFINITY) {
                            best_cost.insert(to_n, ng);
                            prev.insert(to_n, (node, e_idx, fwd));
                            heap.push(HeapState {
                                f_score: ng,
                                g_score: ng,
                                node: to_n,
                            });
                        }
                    }
                }
            }

            let mut winner: Option<(f64, u64, Vec<EdgeStep>)> = None;
            for &target_node in best_cost.keys() {
                if target_node == start {
                    continue;
                }
                let mut steps = Vec::new();
                let mut cur = target_node;
                let mut actual_len = 0.0;
                let mut preferred_len = 0.0;
                while let Some(&(p_node, e_idx, fwd)) = prev.get(&cur) {
                    let edge = &self.edges[e_idx];
                    actual_len += edge.length_m;
                    let is_unpaved = !matches!(
                        edge.surface,
                        RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone
                    );
                    let bonus = match strategy {
                        RouteStrategy::FullRoad => {
                            if !is_unpaved
                                && matches!(
                                    edge.kind,
                                    HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary | HighwayKind::Raceway
                                )
                            {
                                1.35
                            } else if is_unpaved || edge.kind == HighwayKind::Track {
                                0.35
                            } else {
                                0.9
                            }
                        }
                        RouteStrategy::MixedGravel => {
                            if is_unpaved || edge.kind == HighwayKind::Track || edge.kind == HighwayKind::Unclassified {
                                1.65
                            } else {
                                0.95
                            }
                        }
                        RouteStrategy::UrbanCircuit => {
                            if matches!(
                                edge.kind,
                                HighwayKind::Residential | HighwayKind::Tertiary | HighwayKind::Secondary
                            ) {
                                1.3
                            } else {
                                0.85
                            }
                        }
                        RouteStrategy::Auto => 1.0,
                    };
                    preferred_len += edge.length_m * bonus;
                    steps.push(EdgeStep::full(e_idx, fwd, edge.length_m));
                    cur = p_node;
                }
                if actual_len < 60.0 {
                    continue;
                }
                if winner.as_ref().is_none_or(|(best_s, _, _)| preferred_len > *best_s) {
                    steps.reverse();
                    winner = Some((preferred_len, target_node, steps));
                }
            }
            winner
        };

        let mut best_route: Option<(f64, Vec<EdgeStep>)> = None;
        for seed in seeds {
            if let Some((_, u, _)) = sweep_farthest(seed) {
                if let Some((score, _, steps)) = sweep_farthest(u) {
                    if best_route.as_ref().is_none_or(|(bs, _)| score > *bs) {
                        best_route = Some((score, steps));
                    }
                }
            }
        }

        best_route
    }

    /// Summarises a solved route by road: the metres driven on each, with the name, kind and
    /// surface the registry reports. OSM ways sharing a name are the same road and add up.
    pub fn route_legs(&self, steps: &[EdgeStep]) -> Vec<RouteLeg> {
        let mut legs: Vec<RouteLeg> = Vec::new();
        let mut by_road: HashMap<(String, HighwayKind, RoadSurfaceType), usize> = HashMap::new();
        for step in steps {
            let Some(edge) = self.edges.get(step.edge_idx) else {
                continue;
            };
            let label = edge
                .name
                .as_deref()
                .map(str::trim)
                .filter(|n| !n.is_empty())
                .map(str::to_string)
                .unwrap_or_else(|| format!("#{}", edge.way_id));
            let key = (label, edge.kind, edge.surface);
            match by_road.get(&key) {
                Some(&i) => legs[i].length_m += step.length_m(),
                None => {
                    by_road.insert(key, legs.len());
                    legs.push(RouteLeg {
                        way_id: edge.way_id,
                        name: edge.name.clone(),
                        kind: edge.kind,
                        surface: edge.surface,
                        length_m: step.length_m(),
                    });
                }
            }
        }
        legs
    }

    fn append_steps_points(&self, steps: &[EdgeStep], route_pts: &mut Vec<Point2>) {
        for step in steps {
            for point in self.step_points(step) {
                if route_pts
                    .last()
                    .is_none_or(|previous| previous.dist(point) > 1e-3)
                {
                    route_pts.push(point);
                }
            }
        }
    }

    fn sample_editable_waypoints_from_steps(
        &self,
        steps: &[EdgeStep],
        target_count: usize,
        closed_loop: bool,
    ) -> Vec<(Point2, String)> {
        if steps.is_empty() {
            return Vec::new();
        }
        let mut samples: Vec<(f64, Point2, String)> = Vec::new();
        let mut cum = 0.0;
        for step in steps {
            let edge = &self.edges[step.edge_idx];
            let label = edge
                .name
                .clone()
                .filter(|s| !s.trim().is_empty())
                .unwrap_or_else(|| format!("{:?}", edge.kind));
            let pts = edge.directed_points(step.forward);
            for w in pts.windows(2) {
                if samples.is_empty() {
                    samples.push((0.0, w[0], label.clone()));
                }
                cum += w[0].dist(w[1]);
                samples.push((cum, w[1], label.clone()));
            }
        }
        if samples.len() < 2 || cum <= 1e-3 {
            return Vec::new();
        }

        let count = target_count.max(if closed_loop { 3 } else { 2 });
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let frac = if closed_loop {
                i as f64 / count as f64
            } else {
                i as f64 / (count - 1) as f64
            };
            let target_s = frac * cum;
            let idx = samples
                .partition_point(|s| s.0 < target_s)
                .min(samples.len() - 1);
            let (_, pt, label) = &samples[idx];
            if out.last().is_none_or(|(prev, _): &(Point2, String)| prev.dist(*pt) > 8.0) {
                out.push((*pt, label.clone()));
            }
        }
        out
    }

    /// A* shortest path between `start_node` and `goal_node` returning a sequence of directed edge steps.
    pub fn astar_path(
        &self,
        start_node: u64,
        goal_node: u64,
        forbidden_edges: &HashSet<usize>,
        respect_oneway: bool,
    ) -> Option<Vec<EdgeStep>> {
        self.astar_path_with_strategy(
            start_node,
            goal_node,
            forbidden_edges,
            respect_oneway,
            RouteStrategy::Auto,
        )
    }

    /// Strategy-weighted A* shortest path between `start_node` and `goal_node`.
    pub fn astar_path_with_strategy(
        &self,
        start_node: u64,
        goal_node: u64,
        forbidden_edges: &HashSet<usize>,
        respect_oneway: bool,
        strategy: RouteStrategy,
    ) -> Option<Vec<EdgeStep>> {
        if start_node == goal_node {
            return Some(Vec::new());
        }
        let goal_pos = self.nodes.get(&goal_node)?.pos;
        let h_mult = if strategy == RouteStrategy::MixedGravel {
            0.55
        } else {
            0.70
        };

        // Build effective adjacency if oneway can be ignored on fallback.
        let mut dist: HashMap<u64, f64> = HashMap::new();
        let mut prev: HashMap<u64, (u64, usize, bool)> = HashMap::new();
        let mut heap: BinaryHeap<HeapState> = BinaryHeap::new();

        dist.insert(start_node, 0.0);
        let h0 = self.nodes.get(&start_node)?.pos.dist(goal_pos) * h_mult;
        heap.push(HeapState {
            f_score: h0,
            g_score: 0.0,
            node: start_node,
        });

        while let Some(HeapState { g_score, node, .. }) = heap.pop() {
            if node == goal_node {
                let mut steps = Vec::new();
                let mut cur = goal_node;
                while let Some(&(p_node, e_idx, fwd)) = prev.get(&cur) {
                    steps.push(EdgeStep::full(e_idx, fwd, self.edges[e_idx].length_m));
                    cur = p_node;
                }
                steps.reverse();
                return Some(steps);
            }

            if g_score > dist.get(&node).copied().unwrap_or(f64::INFINITY) + 1e-9 {
                continue;
            }

            // Incoming direction for continuity/U-turn penalty.
            let prev_dir = prev.get(&node).map(|&(_, pe, pf)| edge_exit_tangent(&self.edges[pe], pf));

            let candidates: Vec<EdgeRef> = if respect_oneway {
                self.adjacency.get(&node).cloned().unwrap_or_default()
            } else {
                let mut list = Vec::new();
                for edge in &self.edges {
                    if edge.from_node == node {
                        list.push(EdgeRef {
                            edge_idx: edge.idx,
                            to_node: edge.to_node,
                            forward: true,
                        });
                    }
                    if edge.to_node == node && edge.from_node != edge.to_node {
                        list.push(EdgeRef {
                            edge_idx: edge.idx,
                            to_node: edge.from_node,
                            forward: false,
                        });
                    }
                }
                list
            };

            for er in candidates {
                if forbidden_edges.contains(&er.edge_idx) {
                    continue;
                }
                let edge = &self.edges[er.edge_idx];
                if !edge.kind.is_drivable() || !edge.allows_strategy(strategy) {
                    continue;
                }

                // Avoid immediate backtracking on the exact same edge unless no other choice.
                let same_prev_edge = prev.get(&node).is_some_and(|&(_, pe, _)| pe == er.edge_idx);
                if same_prev_edge {
                    continue;
                }

                let mut step_cost = edge.length_m * edge.strategy_cost_factor(strategy);
                if let Some(pdir) = prev_dir {
                    let ndir = edge_entry_tangent(edge, er.forward);
                    let dot = pdir.dot(ndir).clamp(-1.0, 1.0);
                    if dot < 0.0 {
                        // Smoothness penalty against sharp hairpins/U-turns when continuous alternatives exist.
                        step_cost += 12.0 * (-dot);
                    }
                }

                let ng = g_score + step_cost;
                if ng + 1e-9 < dist.get(&er.to_node).copied().unwrap_or(f64::INFINITY) {
                    dist.insert(er.to_node, ng);
                    prev.insert(er.to_node, (node, er.edge_idx, er.forward));
                    let h = self
                        .nodes
                        .get(&er.to_node)
                        .map_or(0.0, |n| n.pos.dist(goal_pos) * h_mult);
                    heap.push(HeapState {
                        f_score: ng + h,
                        g_score: ng,
                        node: er.to_node,
                    });
                }
            }
        }
        None
    }

    /// Solve the road graph for the requested [`TrackMode`].
    pub fn solve_mode(&self, mode: &TrackMode) -> Result<SolvedTrack, SolverError> {
        self.solve_mode_with_strategy(mode, RouteStrategy::Auto)
    }

    /// Solve the road graph for the requested [`TrackMode`] biased by [`RouteStrategy`].
    pub fn solve_mode_with_strategy(
        &self,
        mode: &TrackMode,
        strategy: RouteStrategy,
    ) -> Result<SolvedTrack, SolverError> {
        match mode {
            TrackMode::RallyStage {
                waypoints,
                split_count,
            } => self.solve_rally_stage_with_strategy(waypoints, *split_count, strategy),
            TrackMode::StreetCircuit {
                selection,
                target_length_m,
            } => self.solve_street_circuit_with_strategy(selection, *target_length_m, strategy),
            TrackMode::FreeRoam => self.solve_free_roam(),
        }
    }

    fn solve_rally_stage_with_strategy(
        &self,
        waypoints: &[StageWaypoint],
        split_count: usize,
        strategy: RouteStrategy,
    ) -> Result<SolvedTrack, SolverError> {
        if waypoints.len() < 2 {
            return Err(SolverError::InvalidInput(
                "RallyStage requires at least 2 waypoints".into(),
            ));
        }

        // Click-based A-B routes go through the same planner the 2D map uses, so both show the
        // same polyline. The route starts and ends at the click projections.
        let mut plan_uturns: Vec<RouteUturn> = Vec::new();
        let mut plan_choices: Vec<WaypointChoice> = Vec::new();
        let mut plan_detours: Vec<RouteDetour> = Vec::new();
        let mut planned_length_m: Option<f64> = None;
        let mut route_steps: Vec<EdgeStep> = Vec::new();
        if waypoints
            .iter()
            .all(|waypoint| matches!(waypoint, StageWaypoint::Coord(_)))
        {
            let points: Vec<Point2> = waypoints
                .iter()
                .filter_map(|waypoint| match waypoint {
                    StageWaypoint::Coord(point) => Some(*point),
                    _ => None,
                })
                .collect();
            let plan = self.plan_route_with_strategy(&points, strategy);
            if !plan.steps.is_empty() {
                route_steps = plan.steps;
                plan_uturns = plan.uturns;
                plan_choices = plan.choices;
                plan_detours = plan.detours;
                planned_length_m = Some(plan.length_m);
            }
        }

        if route_steps.is_empty() {
            let resolved_nodes = self.resolve_waypoints_to_nodes(waypoints)?;
            let empty_forbidden = HashSet::new();
            for w in resolved_nodes.windows(2) {
                if w[0] == w[1] {
                    continue;
                }
                let segment = self
                    .astar_path_with_strategy(w[0], w[1], &empty_forbidden, true, strategy)
                    .or_else(|| {
                        self.astar_path_with_strategy(
                            w[0],
                            w[1],
                            &empty_forbidden,
                            false,
                            strategy,
                        )
                    })
                    .ok_or_else(|| {
                        SolverError::NoPathFound(format!(
                            "No drivable path between nodes {} and {}",
                            w[0], w[1]
                        ))
                    })?;
                route_steps.extend(segment);
            }
        }

        if route_steps.is_empty() {
            return Err(SolverError::NoPathFound(
                "RallyStage waypoints collapsed to zero-length route".into(),
            ));
        }

        let centerline = self.build_centerline(&route_steps, false);
        let total_length_m =
            planned_length_m.unwrap_or_else(|| centerline.last().map_or(0.0, |c| c.distance_m));
        let side_road_exits = self.collect_side_road_exits(&route_steps);
        let kerb_zones = detect_kerb_zones(&centerline, false);

        // Timing gates: AC_AB_START, AC_TIME_*, AC_AB_FINISH
        let mut timing_gates = Vec::new();
        let start_s = if total_length_m > 50.0 {
            self.stage_start_at(&centerline, &side_road_exits, total_length_m)
        } else {
            0.0
        };
        let finish_s = if total_length_m > 50.0 {
            total_length_m - 15.0
        } else {
            total_length_m
        };
        timing_gates.push(sample_gate_at(&centerline, "AC_AB_START", start_s));

        let splits = split_count.min(16);
        for i in 0..splits {
            let frac = (i + 1) as f64 / (splits + 1) as f64;
            let s = start_s + (finish_s - start_s) * frac;
            // A split whose stretch doubles back on itself is moved to the nearest stretch of the
            // route where the gate has room: two halves laid across two passes of the same road
            // read as one pair on the same hand.
            let s = clear_gate_distance(&centerline, s, 150.0);
            timing_gates.push(sample_gate_at(&centerline, &format!("AC_TIME_{i}"), s));
        }
        timing_gates.push(sample_gate_at(
            &centerline,
            "AC_AB_FINISH",
            clear_gate_distance(&centerline, finish_s, 120.0),
        ));

        // Spawn slots near start
        let mut spawn_slots = Vec::new();
        let spawn_s = (start_s - 6.0).max(1.0).min(total_length_m * 0.25);
        let spawn_sample = sample_at_distance(&centerline, spawn_s, false);
        spawn_slots.push(SpawnSlot {
            name: "AC_START_0".into(),
            position: spawn_sample.pos,
            forward: spawn_sample.tangent,
            kind: SpawnKind::Start,
        });
        spawn_slots.push(SpawnSlot {
            name: "AC_HOTLAP_START_0".into(),
            position: spawn_sample.pos,
            forward: spawn_sample.tangent,
            kind: SpawnKind::HotlapStart,
        });
        spawn_slots.push(SpawnSlot {
            name: "AC_PIT_0".into(),
            position: spawn_sample
                .pos
                .add(spawn_sample.tangent.perp().scale(spawn_sample.width_m as f64 * 0.35)),
            forward: spawn_sample.tangent,
            kind: SpawnKind::Pit,
        });

        // Where the stage comes back over itself: an out-and-back the driver did not ask for is
        // the one thing that makes a point-to-point stage undrivable, so it is reported.
        let doubled_back = self.doubled_back_stretches(&route_steps);
        Ok(SolvedTrack {
            mode: SolvedModeKind::RallyStage,
            centerline,
            total_length_m,
            is_closed_loop: false,
            route_steps,
            uturns: plan_uturns,
            waypoint_choices: plan_choices,
            doubled_back,
            detours: plan_detours,
            side_road_exits,
            timing_gates,
            spawn_slots,
            kerb_zones,
        })
    }

    /// Distance along the route where the stage starts: the best place near its beginning.
    ///
    /// The route begins where the driver put the first point, which may be a bridge, the mouth of
    /// a junction or a roundabout, and the car stood there with the arch over it. Within the first
    /// metres of the stage the start is the stretch that is straightest and widest, off bridges
    /// and tunnels and clear of side roads; a later one has to be clearly better to win.
    fn stage_start_at(
        &self,
        centerline: &[CenterlineSample],
        exits: &[SideRoadExit],
        total_length_m: f64,
    ) -> f64 {
        const FIRST_M: f64 = 15.0;
        /// The cars stand behind the arch and the first metres are driven past it.
        const BEHIND_M: f64 = 15.0;
        const AHEAD_M: f64 = 40.0;
        const STEP_M: f64 = 5.0;
        /// Clear of the paving and the signs of a side road.
        const EXIT_CLEAR_M: f64 = 25.0;
        const PASS_PENALTY: f64 = 30.0;
        let farthest = (total_length_m * 0.05).min(400.0);
        let gate_is_clear = |s: f64| gate_clear_of_passes(centerline, s);
        let cost = |s: f64| {
            let steps = ((BEHIND_M + AHEAD_M) / STEP_M) as usize;
            let road: f64 = (0..=steps)
                .map(|k| {
                    let at = sample_at_distance(centerline, s - BEHIND_M + k as f64 * STEP_M, false);
                    let edge = self.edges.get(at.edge_idx);
                    let built = edge.is_some_and(|e| e.bridge || e.tunnel || e.layer != 0);
                    f64::from(u8::from(built)) * 10.0
                        + at.curvature.abs() * 60.0
                        + (7.0 - f64::from(at.width_m)).max(0.0) * 0.3
                })
                .sum::<f64>()
                / (steps + 1) as f64;
            let here = sample_at_distance(centerline, s, false).pos;
            let beside = exits.iter().filter(|e| e.position.dist(here) < EXIT_CLEAR_M).count();
            let crowded = if gate_is_clear(s) { 0.0 } else { PASS_PENALTY };
            road + beside as f64 + crowded + (s - FIRST_M) / 400.0
        };
        let mut best = (FIRST_M, cost(FIRST_M));
        let mut s = FIRST_M + STEP_M;
        while s <= farthest {
            let c = cost(s);
            if c < best.1 {
                best = (s, c);
            }
            s += STEP_M;
        }
        best.0
    }

    fn solve_street_circuit_with_strategy(
        &self,
        selection: &CircuitSelection,
        target_length_m: Option<(f64, f64)>,
        strategy: RouteStrategy,
    ) -> Result<SolvedTrack, SolverError> {
        let route_steps = match selection {
            CircuitSelection::WaySequence(ways) => {
                let wps: Vec<StageWaypoint> = ways.iter().copied().map(StageWaypoint::WayId).collect();
                self.route_closed_waypoints_with_strategy(&wps, strategy)?
            }
            CircuitSelection::WaypointSequence(wps) => {
                self.route_closed_waypoints_with_strategy(wps, strategy)?
            }
            CircuitSelection::Area {
                center,
                max_radius_m,
            } => self.find_best_simple_cycle_with_strategy(
                *center,
                *max_radius_m,
                target_length_m,
                strategy,
            )?,
        };

        if route_steps.is_empty() {
            return Err(SolverError::NoCycleFound(
                "Circuit cycle produced zero edges".into(),
            ));
        }

        let centerline = self.build_centerline(&route_steps, true);
        let total_length_m = centerline.last().map_or(0.0, |c| c.distance_m);
        let side_road_exits = self.collect_side_road_exits(&route_steps);
        let kerb_zones = detect_kerb_zones(&centerline, true);

        // Timing gates: AC_TIME_0 (Start/Finish), AC_TIME_1, AC_TIME_2
        let timing_gates = vec![
            sample_gate_at(&centerline, "AC_TIME_0", 0.0),
            sample_gate_at(&centerline, "AC_TIME_1", total_length_m / 3.0),
            sample_gate_at(&centerline, "AC_TIME_2", (total_length_m * 2.0) / 3.0),
        ];

        // 12 starting grid slots (AC_START_0..11), staggered 2-by-2 behind AC_TIME_0
        let mut spawn_slots = Vec::with_capacity(21);
        for i in 0..12 {
            let row = i / 2;
            let col = i % 2;
            let back_dist = 8.0 + (row as f64) * 7.5 + (col as f64) * 3.5;
            let s = wrap_distance(-back_dist, total_length_m);
            let sample = sample_at_distance(&centerline, s, true);
            let side_sign = if col == 0 { -1.0 } else { 1.0 };
            let lateral = (sample.width_m as f64 * 0.22).clamp(1.1, 2.2) * side_sign;
            let pos = sample.pos.add(sample.tangent.perp().scale(lateral));
            spawn_slots.push(SpawnSlot {
                name: format!("AC_START_{i}"),
                position: pos,
                forward: sample.tangent,
                kind: SpawnKind::Start,
            });
        }

        // 8 pit boxes (AC_PIT_0..7) parallel to main straight
        for i in 0..8 {
            let pit_s = wrap_distance(15.0 + (i as f64) * 9.0, total_length_m);
            let sample = sample_at_distance(&centerline, pit_s, true);
            let lateral = sample.width_m as f64 * 0.5 + 3.5;
            let pos = sample.pos.add(sample.tangent.perp().scale(lateral));
            spawn_slots.push(SpawnSlot {
                name: format!("AC_PIT_{i}"),
                position: pos,
                forward: sample.tangent,
                kind: SpawnKind::Pit,
            });
        }

        // Hotlap start (AC_HOTLAP_START_0) entering final sector before start/finish
        let hotlap_s = wrap_distance(-120.0_f64.max(-total_length_m * 0.2), total_length_m);
        let hotlap_sample = sample_at_distance(&centerline, hotlap_s, true);
        spawn_slots.push(SpawnSlot {
            name: "AC_HOTLAP_START_0".into(),
            position: hotlap_sample.pos,
            forward: hotlap_sample.tangent,
            kind: SpawnKind::HotlapStart,
        });

        Ok(SolvedTrack {
            mode: SolvedModeKind::StreetCircuit,
            centerline,
            total_length_m,
            is_closed_loop: true,
            route_steps,
            uturns: Vec::new(),
            waypoint_choices: Vec::new(),
            doubled_back: Vec::new(),
            detours: Vec::new(),
            side_road_exits,
            timing_gates,
            spawn_slots,
            kerb_zones,
        })
    }

    fn solve_free_roam(&self) -> Result<SolvedTrack, SolverError> {
        self.solve_free_roam_on(|_| true)
    }

    /// Free roam inside a requested polygon: the car starts on the longest drivable way that
    /// lies inside it, instead of on whichever way is longest in the whole box (which can be
    /// kilometres away, outside the area the build fills with roads).
    pub fn solve_free_roam_inside(&self, polygon: &[Point2]) -> Result<SolvedTrack, SolverError> {
        let inside = |edge: &RoadEdge| {
            !edge.points.is_empty()
                && edge.points.iter().all(|p| crate::water::point_in_ring(p.x, p.z, polygon))
        };
        match self.solve_free_roam_on(inside) {
            // A polygon with no whole way inside it keeps the plain rule: a build never loses
            // its spawn to a polygon that misses the roads.
            Ok(solved) => Ok(solved),
            Err(_) => self.solve_free_roam(),
        }
    }

    /// Free roam that starts in the middle of a settlement: on the street of the zone nearest to
    /// `town`, a through road before a residential one. That is where a driver knows where they
    /// are; the longest way of the zone tends to be a country road between two villages. Without a
    /// paved street near `town` it falls back to [`Self::solve_free_roam_inside`].
    pub fn solve_free_roam_in_town(
        &self,
        polygon: &[Point2],
        town: Point2,
    ) -> Result<SolvedTrack, SolverError> {
        let score = |edge: &RoadEdge| -> Option<f64> {
            let class_m = match edge.kind {
                HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary => 0.0,
                HighwayKind::Residential | HighwayKind::Unclassified => TOWN_MINOR_STREET_M,
                _ => return None,
            };
            let inside = polygon.len() < 3
                || edge.points.iter().all(|p| crate::water::point_in_ring(p.x, p.z, polygon));
            if !inside || edge.surface.is_unpaved() || edge.length_m < TOWN_STREET_MIN_M {
                return None;
            }
            let near = edge
                .points
                .windows(2)
                .map(|w| town.dist(crate::types::closest_point_on_segment(town, w[0], w[1]).2))
                .min_by(f64::total_cmp)?;
            (near <= TOWN_SPAWN_REACH_M).then_some(near + class_m)
        };
        let best = self
            .edges
            .iter()
            .filter_map(|edge| score(edge).map(|score| (score, edge.idx)))
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        match best {
            Some((_, idx)) => self.solve_free_roam_on(|edge| edge.idx == idx),
            None if polygon.len() >= 3 => self.solve_free_roam_inside(polygon),
            None => self.solve_free_roam(),
        }
    }

    fn solve_free_roam_on(
        &self,
        keep: impl Fn(&RoadEdge) -> bool,
    ) -> Result<SolvedTrack, SolverError> {
        // Pick the longest drivable edge (or chain) for primary spawn placement, keeping all roads open.
        let best_edge = self
            .edges
            .iter()
            .filter(|e| e.kind.is_drivable() && keep(e))
            .max_by(|a, b| a.length_m.total_cmp(&b.length_m))
            .ok_or_else(|| SolverError::InvalidInput("No drivable edges in FreeRoam graph".into()))?;

        let route_steps = vec![EdgeStep::full(best_edge.idx, true, best_edge.length_m)];
        let centerline = self.build_centerline(&route_steps, false);
        let total_length_m = centerline.last().map_or(0.0, |c| c.distance_m);
        let spawn_sample = sample_at_distance(&centerline, (total_length_m * 0.1).min(5.0), false);

        let spawn_slots = vec![
            SpawnSlot {
                name: "AC_START_0".into(),
                position: spawn_sample.pos,
                forward: spawn_sample.tangent,
                kind: SpawnKind::Start,
            },
            SpawnSlot {
                name: "AC_PIT_0".into(),
                position: spawn_sample
                    .pos
                    .add(spawn_sample.tangent.perp().scale(spawn_sample.width_m as f64 * 0.35)),
                forward: spawn_sample.tangent,
                kind: SpawnKind::Pit,
            },
            SpawnSlot {
                name: "AC_HOTLAP_START_0".into(),
                position: spawn_sample.pos,
                forward: spawn_sample.tangent,
                kind: SpawnKind::HotlapStart,
            },
        ];

        Ok(SolvedTrack {
            mode: SolvedModeKind::FreeRoam,
            centerline,
            total_length_m,
            is_closed_loop: false,
            route_steps,
            uturns: Vec::new(),
            waypoint_choices: Vec::new(),
            doubled_back: Vec::new(),
            detours: Vec::new(),
            side_road_exits: Vec::new(),
            timing_gates: Vec::new(),
            spawn_slots,
            kerb_zones: Vec::new(),
        })
    }

    fn resolve_waypoints_to_nodes(&self, waypoints: &[StageWaypoint]) -> Result<Vec<u64>, SolverError> {
        let mut nodes = Vec::with_capacity(waypoints.len());
        for (idx, wp) in waypoints.iter().enumerate() {
            match *wp {
                StageWaypoint::NodeId(nid) => {
                    if !self.nodes.contains_key(&nid) {
                        return Err(SolverError::InvalidInput(format!(
                            "Waypoint node {nid} not found in graph"
                        )));
                    }
                    nodes.push(nid);
                }
                StageWaypoint::Coord(pt) => {
                    let bias_target = waypoints.get(idx + 1).and_then(|next| match *next {
                        StageWaypoint::Coord(np) => Some(np),
                        StageWaypoint::NodeId(nid) => self.nodes.get(&nid).map(|n| n.pos),
                        StageWaypoint::WayId(_) => None,
                    });
                    if let Some((edge_idx, proj, _)) = self.nearest_point_on_graph(pt) {
                        let mut nid = self.pick_edge_endpoint(edge_idx, proj, bias_target);
                        if let Some(&prev_nid) = nodes.last() {
                            let edge = &self.edges[edge_idx];
                            if nid == prev_nid && edge.from_node != edge.to_node {
                                nid = if nid == edge.from_node {
                                    edge.to_node
                                } else {
                                    edge.from_node
                                };
                            }
                        }
                        nodes.push(nid);
                    } else {
                        let nid = self.nearest_node(pt, true).ok_or_else(|| {
                            SolverError::InvalidInput("No drivable nodes in road graph".into())
                        })?;
                        nodes.push(nid);
                    }
                }
                StageWaypoint::WayId(wid) => {
                    let matching: Vec<&RoadEdge> =
                        self.edges.iter().filter(|e| e.way_id == wid && e.kind.is_drivable()).collect();
                    if matching.is_empty() {
                        return Err(SolverError::InvalidInput(format!(
                            "Waypoint way_id {wid} not found in drivable graph edges"
                        )));
                    }
                    // Pick start or end depending on whether this is the first or subsequent waypoint.
                    if idx == 0 {
                        nodes.push(matching.first().unwrap().from_node);
                        if waypoints.len() == 1 {
                            nodes.push(matching.last().unwrap().to_node);
                        }
                    } else {
                        let prev_node = *nodes.last().unwrap();
                        let first_e = matching.first().unwrap();
                        let last_e = matching.last().unwrap();
                        if prev_node == first_e.from_node {
                            nodes.push(last_e.to_node);
                        } else if prev_node == last_e.to_node {
                            nodes.push(first_e.from_node);
                        } else {
                            nodes.push(first_e.from_node);
                            if first_e.from_node != last_e.to_node {
                                nodes.push(last_e.to_node);
                            }
                        }
                    }
                }
            }
        }
        Ok(nodes)
    }

    fn route_closed_waypoints_with_strategy(
        &self,
        waypoints: &[StageWaypoint],
        strategy: RouteStrategy,
    ) -> Result<Vec<EdgeStep>, SolverError> {
        if waypoints.len() < 2 {
            return Err(SolverError::InvalidInput(
                "StreetCircuit selection requires at least 2 waypoints/ways".into(),
            ));
        }

        // Special case: if WaySequence explicitly lists consecutive edges forming a loop, collect directly where connected.
        let mut nodes = self.resolve_waypoints_to_nodes(waypoints)?;
        if nodes.first() != nodes.last() {
            nodes.push(nodes[0]);
        }

        let mut used_edges = HashSet::new();
        let mut route = Vec::new();

        for w in nodes.windows(2) {
            if w[0] == w[1] {
                continue;
            }
            // Prefer unused edges so the closing leg doesn't double-back on the outgoing path.
            let seg = self
                .astar_path_with_strategy(w[0], w[1], &used_edges, true, strategy)
                .or_else(|| self.astar_path_with_strategy(w[0], w[1], &used_edges, false, strategy))
                .or_else(|| {
                    let empty = HashSet::new();
                    self.astar_path_with_strategy(w[0], w[1], &empty, true, strategy)
                        .or_else(|| self.astar_path_with_strategy(w[0], w[1], &empty, false, strategy))
                })
                .ok_or_else(|| {
                    SolverError::NoCycleFound(format!(
                        "Cannot close circuit between nodes {} and {}",
                        w[0], w[1]
                    ))
                })?;
            for s in &seg {
                used_edges.insert(s.edge_idx);
            }
            route.extend(seg);
        }
        Ok(route)
    }

    fn find_best_simple_cycle_with_strategy(
        &self,
        center: Option<Point2>,
        max_radius_m: Option<f64>,
        target_length_m: Option<(f64, f64)>,
        strategy: RouteStrategy,
    ) -> Result<Vec<EdgeStep>, SolverError> {
        // Filter candidate edges to drivable edges inside optional bounding circle.
        let radius_sq = max_radius_m.map(|r| r * r);
        let mut allowed_edges: HashSet<usize> = HashSet::new();
        for edge in &self.edges {
            if !edge.kind.is_drivable() || !edge.allows_strategy(strategy) {
                continue;
            }
            if let (Some(c), Some(r2)) = (center, radius_sq) {
                let inside = edge.points.iter().all(|p| p.dist_sq(c) <= r2);
                if !inside {
                    continue;
                }
            }
            allowed_edges.insert(edge.idx);
        }

        // Iteratively peel degree <= 1 nodes (undirected 2-core) to discard dead-ends.
        let mut core_edges = allowed_edges.clone();
        loop {
            let mut deg: HashMap<u64, usize> = HashMap::new();
            for &e_idx in &core_edges {
                let e = &self.edges[e_idx];
                *deg.entry(e.from_node).or_insert(0) += 1;
                *deg.entry(e.to_node).or_insert(0) += 1;
            }
            let before = core_edges.len();
            core_edges.retain(|&e_idx| {
                let e = &self.edges[e_idx];
                if e.from_node == e.to_node {
                    return true; // self-loop edge
                }
                deg.get(&e.from_node).copied().unwrap_or(0) >= 2
                    && deg.get(&e.to_node).copied().unwrap_or(0) >= 2
            });
            if core_edges.len() == before {
                break;
            }
        }

        if core_edges.is_empty() {
            return Err(SolverError::NoCycleFound(
                "No closed loop exists in the drivable road network".into(),
            ));
        }

        // Check single self-loop edge case.
        for &e_idx in &core_edges {
            let e = &self.edges[e_idx];
            if e.from_node == e.to_node && e.length_m > 1.0 {
                return Ok(vec![EdgeStep::full(e_idx, true, e.length_m)]);
            }
        }

        let forbidden_outside: HashSet<usize> = (0..self.edges.len())
            .filter(|i| !core_edges.contains(i))
            .collect();

        // Candidate cycles via edge-removal + A* (and detour expansion).
        let mut best_cycle: Option<(f64, Vec<EdgeStep>)> = None;

        // Score helper: prefers longer simple cycles (or within target_length_m) with smoother turns.
        let score_cycle = |steps: &[EdgeStep]| -> f64 {
            let len: f64 = steps.iter().map(|s| self.edges[s.edge_idx].length_m).sum();
            let len_score = match target_length_m {
                Some((min_l, max_l)) => {
                    if len < min_l {
                        len * 0.5
                    } else if len > max_l {
                        max_l - (len - max_l) * 0.25
                    } else {
                        len + 5000.0
                    }
                }
                None => len,
            };
            let raceway_bonus: f64 = steps
                .iter()
                .filter(|s| self.edges[s.edge_idx].kind == HighwayKind::Raceway)
                .map(|s| self.edges[s.edge_idx].length_m * 0.5)
                .sum();
            let strategy_bonus: f64 = steps
                .iter()
                .map(|s| {
                    let e = &self.edges[s.edge_idx];
                    let is_unpaved = !matches!(
                        e.surface,
                        RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone
                    );
                    match strategy {
                        RouteStrategy::Auto => 0.0,
                        RouteStrategy::FullRoad => {
                            if !is_unpaved
                                && matches!(
                                    e.kind,
                                    HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary
                                )
                            {
                                e.length_m * 0.45
                            } else if is_unpaved || e.kind == HighwayKind::Track {
                                -e.length_m * 0.6
                            } else {
                                0.0
                            }
                        }
                        RouteStrategy::UrbanCircuit => {
                            if !is_unpaved
                                && matches!(
                                    e.kind,
                                    HighwayKind::Residential | HighwayKind::Tertiary | HighwayKind::Secondary
                                )
                            {
                                e.length_m * 0.55
                            } else if is_unpaved || e.kind == HighwayKind::Track {
                                -e.length_m * 0.75
                            } else {
                                0.0
                            }
                        }
                        RouteStrategy::MixedGravel => {
                            if is_unpaved
                                || e.kind == HighwayKind::Track
                                || e.kind == HighwayKind::Unclassified
                            {
                                e.length_m * 0.75
                            } else {
                                0.0
                            }
                        }
                    }
                })
                .sum();
            len_score + raceway_bonus + strategy_bonus
        };

        // 1) Bounded DFS simple-cycle search from up to 16 core nodes to find exact long simple cycles on small/medium graphs.
        let mut core_nodes: Vec<u64> = core_edges
            .iter()
            .flat_map(|&idx| [self.edges[idx].from_node, self.edges[idx].to_node])
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        core_nodes.truncate(24);

        let mut dfs_budget = 40_000usize;
        for &start in &core_nodes {
            if dfs_budget == 0 {
                break;
            }
            let mut visited_nodes = HashSet::new();
            visited_nodes.insert(start);
            let mut stack: Vec<EdgeStep> = Vec::new();
            self.dfs_cycles(
                start,
                start,
                &core_edges,
                &mut visited_nodes,
                &mut stack,
                &mut dfs_budget,
                &score_cycle,
                &mut best_cycle,
            );
        }

        // 2) Edge-removal A* fallback/augmentation + detour expansion for larger graphs.
        for &e_idx in core_edges.iter().take(32) {
            let e = &self.edges[e_idx];
            let mut forb = forbidden_outside.clone();
            forb.insert(e_idx);
            if let Some(return_path) =
                self.astar_path_with_strategy(e.to_node, e.from_node, &forb, true, strategy)
            {
                let mut cycle = vec![EdgeStep::full(e_idx, true, e.length_m)];
                cycle.extend(return_path);
                if self.is_simple_cycle(&cycle) {
                    let s = score_cycle(&cycle);
                    if best_cycle.as_ref().is_none_or(|(bs, _)| s > *bs) {
                        best_cycle = Some((s, cycle));
                    }
                }
            }
        }

        if let Some((_, mut cycle)) = best_cycle {
            // Try simple 1-edge detour expansion if target_length_m isn't already exceeded.
            let cur_len: f64 = cycle.iter().map(|s| self.edges[s.edge_idx].length_m).sum();
            let can_grow = target_length_m.is_none_or(|(_, max_l)| cur_len < max_l);
            if can_grow && cycle.len() <= 64 {
                cycle = self.expand_cycle_detours(cycle, &core_edges, &score_cycle);
            }
            return Ok(cycle);
        }

        Err(SolverError::NoCycleFound(
            "Unable to extract a simple cycle from core road graph".into(),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn dfs_cycles<F>(
        &self,
        start: u64,
        cur: u64,
        core_edges: &HashSet<usize>,
        visited_nodes: &mut HashSet<u64>,
        stack: &mut Vec<EdgeStep>,
        budget: &mut usize,
        score_fn: &F,
        best: &mut Option<(f64, Vec<EdgeStep>)>,
    ) where
        F: Fn(&[EdgeStep]) -> f64,
    {
        if *budget == 0 || stack.len() > 48 {
            return;
        }
        *budget -= 1;

        let Some(adj) = self.adjacency.get(&cur) else {
            return;
        };
        for er in adj {
            if !core_edges.contains(&er.edge_idx) {
                continue;
            }
            // Don't immediately reverse along the same edge on a 2-edge cycle.
            if stack.last().is_some_and(|last| last.edge_idx == er.edge_idx) {
                continue;
            }
            if er.to_node == start && !stack.is_empty() {
                stack.push(EdgeStep::full(
                    er.edge_idx,
                    er.forward,
                    self.edges[er.edge_idx].length_m,
                ));
                let sc = score_fn(stack);
                if best.as_ref().is_none_or(|(bs, _)| sc > *bs) {
                    *best = Some((sc, stack.clone()));
                }
                stack.pop();
            } else if !visited_nodes.contains(&er.to_node) {
                visited_nodes.insert(er.to_node);
                stack.push(EdgeStep::full(
                    er.edge_idx,
                    er.forward,
                    self.edges[er.edge_idx].length_m,
                ));
                self.dfs_cycles(
                    start,
                    er.to_node,
                    core_edges,
                    visited_nodes,
                    stack,
                    budget,
                    score_fn,
                    best,
                );
                stack.pop();
                visited_nodes.remove(&er.to_node);
            }
        }
    }

    fn is_simple_cycle(&self, steps: &[EdgeStep]) -> bool {
        if steps.len() < 2 {
            return false;
        }
        let mut nodes_seen = HashSet::new();
        for (i, s) in steps.iter().enumerate() {
            let e = &self.edges[s.edge_idx];
            let from = if s.forward { e.from_node } else { e.to_node };
            if i > 0 && !nodes_seen.insert(from) {
                return false;
            }
            if i == 0 {
                nodes_seen.insert(from);
            }
        }
        let first_e = &self.edges[steps[0].edge_idx];
        let start_node = if steps[0].forward {
            first_e.from_node
        } else {
            first_e.to_node
        };
        let last_e = &self.edges[steps.last().unwrap().edge_idx];
        let end_node = if steps.last().unwrap().forward {
            last_e.to_node
        } else {
            last_e.from_node
        };
        start_node == end_node
    }

    fn expand_cycle_detours<F>(
        &self,
        mut cycle: Vec<EdgeStep>,
        core_edges: &HashSet<usize>,
        score_fn: &F,
    ) -> Vec<EdgeStep>
    where
        F: Fn(&[EdgeStep]) -> f64,
    {
        for _pass in 0..3 {
            let mut improved = false;
            let mut i = 0;
            while i < cycle.len() {
                let step = cycle[i];
                let e = &self.edges[step.edge_idx];
                let u = if step.forward { e.from_node } else { e.to_node };
                let v = if step.forward { e.to_node } else { e.from_node };

                // Nodes already used elsewhere in the cycle (excluding u and v)
                let mut blocked_nodes = HashSet::new();
                for (j, st) in cycle.iter().enumerate() {
                    if j == i {
                        continue;
                    }
                    let ej = &self.edges[st.edge_idx];
                    blocked_nodes.insert(ej.from_node);
                    blocked_nodes.insert(ej.to_node);
                }
                blocked_nodes.remove(&u);
                blocked_nodes.remove(&v);

                let mut forb: HashSet<usize> = (0..self.edges.len())
                    .filter(|idx| {
                        !core_edges.contains(idx)
                            || *idx == step.edge_idx
                            || blocked_nodes.contains(&self.edges[*idx].from_node)
                            || blocked_nodes.contains(&self.edges[*idx].to_node)
                    })
                    .collect();
                forb.insert(step.edge_idx);

                if let Some(detour) = self.astar_path(u, v, &forb, true) {
                    if detour.len() > 1 {
                        let mut candidate = Vec::with_capacity(cycle.len() + detour.len());
                        candidate.extend_from_slice(&cycle[..i]);
                        candidate.extend(detour);
                        candidate.extend_from_slice(&cycle[i + 1..]);
                        if self.is_simple_cycle(&candidate) && score_fn(&candidate) > score_fn(&cycle) + 1.0 {
                            cycle = candidate;
                            improved = true;
                            break;
                        }
                    }
                }
                i += 1;
            }
            if !improved {
                break;
            }
        }
        cycle
    }

    /// The centreline of one way on its own, sampled like the one of a route.
    pub fn way_centerline(&self, edge_idx: usize) -> Vec<CenterlineSample> {
        let Some(edge) = self.edges.get(edge_idx) else {
            return Vec::new();
        };
        self.build_centerline(&[EdgeStep::full(edge_idx, true, edge.length_m)], false)
    }

    fn build_centerline(&self, steps: &[EdgeStep], closed: bool) -> Vec<CenterlineSample> {
        // 1. Collect raw polyline vertices, apply 2 passes of Quadratic Bezier corner filleting
        //    so sharp 90-degree corners become sweeping R >= 8m curves without Catmull-Rom
        //    overshoot, then insert straightness anchors on remaining >24m straight spans.
        type CtrlPt = (Point2, f32, RoadSurfaceType, HighwayKind, usize);
        let mut raw_ctrl: Vec<CtrlPt> = Vec::new();

        for step in steps {
            let edge = &self.edges[step.edge_idx];
            let pts = self.step_points(step);
            for w in pts.windows(2) {
                if w[0].dist(w[1]) < 1e-4 {
                    continue;
                }
                raw_ctrl.push((w[0], edge.width_m, edge.surface, edge.kind, edge.idx));
            }
        }
        if !closed {
            if let Some(last_step) = steps.last() {
                let edge = &self.edges[last_step.edge_idx];
                if let Some(&last_pt) = self.step_points(last_step).last() {
                    raw_ctrl.push((last_pt, edge.width_m, edge.surface, edge.kind, edge.idx));
                }
            }
        }

        if raw_ctrl.len() < 2 {
            return Vec::new();
        }
        if closed && raw_ctrl.len() >= 2 && raw_ctrl[0].0.dist(raw_ctrl.last().unwrap().0) < 1e-3 {
            raw_ctrl.pop();
        }

        // 2 passes of corner-cutting Quadratic Bezier filleting inside convex hull (A, P_i, B).
        for pass in 0..2 {
            let len = raw_ctrl.len();
            if len < 3 {
                break;
            }
            let n_bez = if pass == 0 { 4usize } else { 2usize };
            let mut next_pts: Vec<CtrlPt> = Vec::with_capacity(len * 2);
            let push_unique = |out: &mut Vec<CtrlPt>, item: CtrlPt| {
                if out.last().is_none_or(|p| p.0.dist(item.0) > 0.05) {
                    out.push(item);
                }
            };

            if !closed {
                next_pts.push(raw_ctrl[0]);
            }
            let start_i = if closed { 0 } else { 1 };
            let end_i = if closed { len } else { len - 1 };
            for i in start_i..end_i {
                let prev_item = raw_ctrl[(i + len - 1) % len];
                let curr_item = raw_ctrl[i];
                let next_item = raw_ctrl[(i + 1) % len];
                let p_prev = prev_item.0;
                let p_curr = curr_item.0;
                let p_next = next_item.0;
                let d_prev = p_curr.dist(p_prev);
                let d_next = p_curr.dist(p_next);
                if d_prev < 0.25 || d_next < 0.25 {
                    push_unique(&mut next_pts, curr_item);
                    continue;
                }
                let t_in = (p_curr - p_prev).normalized();
                let t_out = (p_next - p_curr).normalized();
                if t_in.dot(t_out) < 0.985 {
                    let cut_in = (0.38 * d_prev).min(12.0);
                    let cut_out = (0.38 * d_next).min(12.0);
                    let a = p_curr - t_in.scale(cut_in);
                    let b = p_curr + t_out.scale(cut_out);
                    for s in 0..=n_bez {
                        let t = s as f64 / n_bez as f64;
                        let u = 1.0 - t;
                        let pt = a.scale(u * u) + p_curr.scale(2.0 * u * t) + b.scale(t * t);
                        let attr = if t < 0.5 { prev_item } else { curr_item };
                        push_unique(&mut next_pts, (pt, attr.1, attr.2, attr.3, attr.4));
                    }
                } else {
                    push_unique(&mut next_pts, curr_item);
                }
            }
            if !closed {
                push_unique(&mut next_pts, *raw_ctrl.last().unwrap());
            } else if next_pts.len() >= 2 && next_pts[0].0.dist(next_pts.last().unwrap().0) < 0.05 {
                next_pts.pop();
            }
            if next_pts.len() >= 2 {
                raw_ctrl = next_pts;
            }
        }

        // Insert straightness anchors on remaining >24m chords so straight segments stay linear.
        let mut ctrl: Vec<CtrlPt> = Vec::with_capacity(raw_ctrl.len() * 2);
        let rc_len = raw_ctrl.len();
        let rc_segs = if closed { rc_len } else { rc_len - 1 };
        for i in 0..rc_segs {
            let a = raw_ctrl[i];
            let b = raw_ctrl[(i + 1) % rc_len];
            let d = a.0.dist(b.0);
            if d < 1e-4 {
                continue;
            }
            ctrl.push(a);
            if d > 24.0 {
                let a_frac = 10.0 / d;
                ctrl.push((a.0.lerp(b.0, a_frac), a.1, a.2, a.3, a.4));
                ctrl.push((a.0.lerp(b.0, 1.0 - a_frac), a.1, a.2, a.3, a.4));
            }
        }
        if !closed {
            ctrl.push(*raw_ctrl.last().unwrap());
        }

        if ctrl.len() < 2 {
            return Vec::new();
        }
        if closed && ctrl.len() >= 2 && ctrl[0].0.dist(ctrl.last().unwrap().0) < 1e-3 {
            ctrl.pop();
        }

        // 2. Subdivide segments using Centripetal Catmull-Rom (~4m step on curves).
        let m = ctrl.len();
        let seg_count = if closed { m } else { m - 1 };
        let mut dense: Vec<CtrlPt> = Vec::with_capacity(m * 3);

        for i in 0..seg_count {
            let p1 = ctrl[i].0;
            let p2 = ctrl[(i + 1) % m].0;
            let d1 = p1.dist(p2);
            if d1 < 1e-4 {
                continue;
            }
            let p0 = if i == 0 {
                if closed {
                    ctrl[m - 1].0
                } else {
                    p1 + (p1 - p2)
                }
            } else {
                ctrl[i - 1].0
            };
            let p3 = if i + 2 >= m {
                if closed {
                    ctrl[(i + 2) % m].0
                } else if i + 1 == m - 1 {
                    p2 + (p2 - p1)
                } else {
                    ctrl[i + 2].0
                }
            } else {
                ctrl[i + 2].0
            };

            let t01 = (p1 - p0).normalized();
            let t12 = (p2 - p1).normalized();
            let t23 = (p3 - p2).normalized();
            let is_curved = t01.dot(t12) < 0.9994 || t12.dot(t23) < 0.9994;

            let step_len = if is_curved { 4.0 } else { 8.0 };
            let n_sub = (d1 / step_len).ceil().max(if is_curved { 2.0 } else { 1.0 }) as usize;
            let (_, w, s, k, e_idx) = ctrl[i];

            for sub in 0..n_sub {
                let u = sub as f64 / n_sub as f64;
                let pt = if is_curved {
                    centripetal_catmull_rom_2d(p0, p1, p2, p3, u)
                } else {
                    p1.lerp(p2, u)
                };
                dense.push((pt, w, s, k, e_idx));
            }
        }
        if !closed {
            dense.push(*ctrl.last().unwrap());
        }

        // Compute distances, tangents, and signed curvature.
        let n = dense.len();
        let mut dists = vec![0.0; n];
        for i in 1..n {
            dists[i] = dists[i - 1] + dense[i - 1].0.dist(dense[i].0);
        }

        let mut samples = Vec::with_capacity(n);
        for i in 0..n {
            let prev = if i == 0 {
                if closed {
                    dense[n - 1].0
                } else {
                    dense[0].0
                }
            } else {
                dense[i - 1].0
            };
            let cur = dense[i].0;
            let next = if i + 1 == n {
                if closed {
                    dense[0].0
                } else {
                    dense[n - 1].0
                }
            } else {
                dense[i + 1].0
            };

            let tangent = next.sub(prev).normalized();
            let curvature = if (!closed && (i == 0 || i + 1 == n)) || n < 3 {
                0.0
            } else {
                let v1 = cur.sub(prev);
                let v2 = next.sub(cur);
                let l1 = v1.norm();
                let l2 = v2.norm();
                if l1 > 1e-4 && l2 > 1e-4 {
                    let cross = v1.cross(v2);
                    let dot = v1.dot(v2);
                    let angle = cross.atan2(dot);
                    angle / (0.5 * (l1 + l2))
                } else {
                    0.0
                }
            };

            samples.push(CenterlineSample {
                pos: cur,
                tangent,
                distance_m: dists[i],
                width_m: dense[i].1,
                surface: dense[i].2,
                kind: dense[i].3,
                curvature,
                is_raceway: dense[i].3 == HighwayKind::Raceway,
                edge_idx: dense[i].4,
            });
        }
        if closed && samples.len() >= 2 {
            let closing_dist = dists[n - 1] + dense[n - 1].0.dist(dense[0].0);
            let mut closing = samples[0].clone();
            closing.distance_m = closing_dist;
            samples.push(closing);
        }
        samples
    }

    fn collect_side_road_exits(&self, steps: &[EdgeStep]) -> Vec<SideRoadExit> {
        let route_edge_set: HashSet<usize> = steps.iter().map(|s| s.edge_idx).collect();
        let mut visited_nodes: BTreeSet<u64> = BTreeSet::new();
        for s in steps {
            let e = &self.edges[s.edge_idx];
            if s.start_m <= 0.5 {
                visited_nodes.insert(e.from_node);
            }
            if s.end_m >= e.length_m - 0.5 {
                visited_nodes.insert(e.to_node);
            }
        }

        let mut exits = Vec::new();
        let mut seen_side_edges = HashSet::new();
        for nid in visited_nodes {
            let Some(node) = self.nodes.get(&nid) else {
                continue;
            };
            let Some(adj) = self.adjacency.get(&nid) else {
                continue;
            };
            for er in adj {
                if route_edge_set.contains(&er.edge_idx) {
                    continue;
                }
                let edge = &self.edges[er.edge_idx];
                if !edge.kind.is_drivable() {
                    continue;
                }
                if !seen_side_edges.insert((nid, er.edge_idx)) {
                    continue;
                }
                let dir = edge_entry_tangent(edge, er.forward);
                let offset = 3.5_f64.min(edge.length_m * 0.45);
                exits.push(SideRoadExit {
                    node_id: nid,
                    edge_idx: er.edge_idx,
                    position: node.pos.add(dir.scale(offset)),
                    direction: dir,
                    width_m: edge.width_m,
                });
            }
        }
        exits
    }

    /// Cluster nearby surface junction nodes into [`JunctionGroup`]s so complex multi-node
    /// intersections (Y-forks, slip-road triangles, closely spaced urban junctions) share a
    /// single paved platform instead of overlapping discs.
    ///
    /// Nodes within `cluster_threshold_m` (or whose nominal junction discs overlap) are merged
    /// closest-pair first while keeping the group's diameter within `max_span_m`, preventing
    /// unbounded chaining along consecutive urban blocks.
    pub fn group_junctions(
        &self,
        active_edges: Option<&HashSet<usize>>,
        valid_nodes: Option<&HashSet<u64>>,
        node_elevations: Option<&BTreeMap<u64, f64>>,
        cluster_threshold_m: f64,
        max_span_m: f64,
    ) -> Vec<JunctionGroup> {
        let is_active_surface = |edge: &RoadEdge| -> bool {
            edge.kind.is_drivable()
                && !edge.tunnel
                && !edge.bridge
                && edge.layer == 0
                && active_edges.is_none_or(|act| act.contains(&edge.idx))
        };

        let mut incident_map: BTreeMap<u64, Vec<(usize, bool)>> = BTreeMap::new();
        for edge in &self.edges {
            if !is_active_surface(edge) {
                continue;
            }
            incident_map
                .entry(edge.from_node)
                .or_default()
                .push((edge.idx, true));
            if edge.to_node != edge.from_node {
                incident_map
                    .entry(edge.to_node)
                    .or_default()
                    .push((edge.idx, false));
            }
        }

        struct Candidate {
            nid: u64,
            pos: Point2,
            radius: f64,
        }

        let mut candidates: Vec<Candidate> = Vec::new();
        let mut deg2_splits: Vec<(u64, u64, u64)> = Vec::new();

        for (&nid, inc) in &incident_map {
            if valid_nodes.is_some_and(|v| !v.contains(&nid)) {
                continue;
            }
            let Some(node) = self.nodes.get(&nid) else {
                continue;
            };
            if inc.len() < 2 {
                continue;
            }
            let max_w = inc
                .iter()
                .map(|&(e_idx, _)| f64::from(self.edges[e_idx].width_m))
                .fold(4.0_f64, f64::max);
            if inc.len() == 2 {
                let e0 = &self.edges[inc[0].0];
                let e1 = &self.edges[inc[1].0];
                let d0 = edge_entry_tangent(e0, inc[0].1);
                let d1 = edge_entry_tangent(e1, inc[1].1);
                let is_straight_split = d0.dot(d1) <= -0.90
                    && (e0.width_m - e1.width_m).abs() <= 0.5
                    && e0.surface == e1.surface;
                if is_straight_split {
                    let other0 = if inc[0].1 { e0.to_node } else { e0.from_node };
                    let other1 = if inc[1].1 { e1.to_node } else { e1.from_node };
                    deg2_splits.push((nid, other0, other1));
                    continue;
                }
            }
            candidates.push(Candidate {
                nid,
                pos: node.pos,
                radius: (max_w * 0.52).clamp(2.5, 6.5),
            });
        }

        if candidates.is_empty() {
            return Vec::new();
        }

        let n = candidates.len();
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for i in 0..n {
            for j in (i + 1)..n {
                let d = candidates[i].pos.dist(candidates[j].pos);
                let limit = cluster_threshold_m.max(candidates[i].radius + candidates[j].radius);
                if d > limit {
                    continue;
                }
                if let Some(elevs) = node_elevations {
                    if let (Some(&ya), Some(&yb)) = (
                        elevs.get(&candidates[i].nid),
                        elevs.get(&candidates[j].nid),
                    ) {
                        if (ya - yb).abs() > 0.15 * d + 1.5 {
                            continue;
                        }
                    }
                }
                pairs.push((d, i, j));
            }
        }
        pairs.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| candidates[a.1].nid.cmp(&candidates[b.1].nid))
                .then_with(|| candidates[a.2].nid.cmp(&candidates[b.2].nid))
        });

        let mut comp: Vec<usize> = (0..n).collect();
        let mut members: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();

        for (_, i, j) in pairs {
            let ci = comp[i];
            let cj = comp[j];
            if ci == cj {
                continue;
            }
            let fits_span = members[ci].iter().all(|&a| {
                members[cj]
                    .iter()
                    .all(|&b| candidates[a].pos.dist(candidates[b].pos) <= max_span_m)
            });
            if !fits_span {
                continue;
            }
            let (keep, drop) = if ci < cj { (ci, cj) } else { (cj, ci) };
            let moved = std::mem::take(&mut members[drop]);
            for idx in moved {
                comp[idx] = keep;
                members[keep].push(idx);
            }
        }

        // Map each candidate node to its group index.
        let mut group_nodes: Vec<BTreeSet<u64>> = members
            .into_iter()
            .filter(|m| !m.is_empty())
            .map(|m| m.into_iter().map(|idx| candidates[idx].nid).collect())
            .collect();

        let mut node_to_group: HashMap<u64, usize> = HashMap::new();
        for (g_idx, set) in group_nodes.iter().enumerate() {
            if set.len() >= 2 {
                for &nid in set {
                    node_to_group.insert(nid, g_idx);
                }
            }
        }

        // Absorb interior collinear degree-2 split nodes bridging two nodes in the same group.
        loop {
            let mut changed = false;
            for &(nid, other0, other1) in &deg2_splits {
                if node_to_group.contains_key(&nid) {
                    continue;
                }
                if let (Some(&g0), Some(&g1)) =
                    (node_to_group.get(&other0), node_to_group.get(&other1))
                {
                    if g0 == g1 {
                        group_nodes[g0].insert(nid);
                        node_to_group.insert(nid, g0);
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }

        let mut groups: Vec<JunctionGroup> = Vec::with_capacity(group_nodes.len());
        for set in group_nodes {
            let node_ids: Vec<u64> = set.iter().copied().collect();
            let mut sx = 0.0;
            let mut sz = 0.0;
            for &nid in &node_ids {
                if let Some(node) = self.nodes.get(&nid) {
                    sx += node.pos.x;
                    sz += node.pos.z;
                }
            }
            let center = Point2::new(sx / node_ids.len() as f64, sz / node_ids.len() as f64);

            let mut internal_edges = Vec::new();
            let mut external_edges = Vec::new();
            for edge in &self.edges {
                if !is_active_surface(edge) {
                    continue;
                }
                let in_from = set.contains(&edge.from_node);
                let in_to = set.contains(&edge.to_node);
                if in_from && in_to {
                    internal_edges.push(edge.idx);
                } else if in_from {
                    external_edges.push((edge.idx, edge.from_node, true));
                } else if in_to {
                    external_edges.push((edge.idx, edge.to_node, false));
                }
            }

            groups.push(JunctionGroup {
                node_ids,
                center,
                internal_edges,
                external_edges,
            });
        }
        groups.sort_by_key(|g| g.node_ids[0]);
        groups
    }
}

/// Coseno mínimo del quiebro para que dos vías se consideren la misma que sigue de largo por un
/// cruce. Por debajo, cualquier pareja valdría y el cruce no tendría una vía principal.
const THROUGH_MIN_STRAIGHTNESS: f64 = 0.2;

/// Peso de la clase OSM al decidir qué vía sigue de largo por un cruce. La carretera real manda
/// sobre la ruta: una primaria que atraviesa el pueblo sigue recta aunque la ruta gire.
fn through_class_weight(kind: HighwayKind) -> f64 {
    match kind {
        HighwayKind::Motorway => 6.0,
        HighwayKind::Primary => 5.0,
        HighwayKind::Secondary => 4.0,
        HighwayKind::Tertiary => 3.0,
        HighwayKind::Unclassified => 2.5,
        HighwayKind::Residential => 2.0,
        HighwayKind::Raceway => 2.0,
        HighwayKind::Track => 1.0,
        HighwayKind::Footway => 0.0,
    }
}

/// Peso de que dos aristas sean la misma vía que atraviesa el nodo: clase OSM, continuidad del
/// nombre y del `way` de OSM, anchura y ángulo. Gana la pareja con más peso.
fn through_pair_score(a: &RoadEdge, b: &RoadEdge, straightness: f64) -> f64 {
    let mut score = 3.0 * straightness;
    score += 1.5 * through_class_weight(a.kind).min(through_class_weight(b.kind));
    if a.way_id == b.way_id {
        score += 3.0;
    }
    if let (Some(na), Some(nb)) = (a.name.as_deref(), b.name.as_deref()) {
        if !na.is_empty() && na == nb {
            score += 4.0;
        }
    }
    score + 0.4 * (f64::from(a.width_m).min(f64::from(b.width_m)) / 8.0)
}

impl RoadGraph {
    /// La vía que sigue de largo por `node_id`: el par de aristas que la red real atraviesa.
    ///
    /// Se decide por clase OSM, por continuidad del nombre y del `way` y por el ángulo; la ruta
    /// no cuenta como mérito. Devuelve `None` cuando el nodo no es un cruce (menos de tres
    /// aristas) o cuando ninguna pareja sale lo bastante recta.
    pub fn through_road_at(
        &self,
        node_id: u64,
        active: Option<&HashSet<usize>>,
    ) -> Option<(usize, usize)> {
        let legs: Vec<&EdgeRef> = self
            .adjacency
            .get(&node_id)?
            .iter()
            .filter(|er| {
                let edge = &self.edges[er.edge_idx];
                edge.kind.is_drivable()
                    && !edge.bridge
                    && !edge.tunnel
                    && edge.layer == 0
                    && edge.length_m > 1.0
                    && active.is_none_or(|act| act.contains(&er.edge_idx))
            })
            .collect();
        if legs.len() < 3 {
            return None;
        }
        let mut best: Option<(f64, usize, usize)> = None;
        for i in 0..legs.len() {
            for j in (i + 1)..legs.len() {
                let a = &self.edges[legs[i].edge_idx];
                let b = &self.edges[legs[j].edge_idx];
                let out_a = edge_entry_tangent(a, legs[i].forward).scale(-1.0);
                let out_b = edge_entry_tangent(b, legs[j].forward).scale(-1.0);
                let straightness = -out_a.dot(out_b);
                if straightness < THROUGH_MIN_STRAIGHTNESS {
                    continue;
                }
                let score = through_pair_score(a, b, straightness);
                if best.is_none_or(|(best_score, _, _)| score > best_score) {
                    best = Some((score, legs[i].edge_idx, legs[j].edge_idx));
                }
            }
        }
        best.map(|(_, a, b)| (a, b))
    }

    /// Whether `edge_idx` is one of the two halves of the road that carries on through `node_id`.
    pub fn is_through_edge(
        &self,
        node_id: u64,
        edge_idx: usize,
        active: Option<&HashSet<usize>>,
    ) -> bool {
        matches!(
            self.through_road_at(node_id, active),
            Some((a, b)) if a == edge_idx || b == edge_idx
        )
    }
}

/// Default proximity threshold (m) for grouping nearby surface junction nodes into one platform.
pub const DEFAULT_JUNCTION_CLUSTER_M: f64 = 28.0;

/// Maximum 2D span (m) of a single grouped junction platform, preventing unbounded chaining.
pub const MAX_JUNCTION_GROUP_SPAN_M: f64 = 62.0;

/// Cluster of surface junction nodes that share a single paved platform (when `node_ids.len() >= 2`)
/// or an isolated single-node junction disc.
#[derive(Debug, Clone, PartialEq)]
pub struct JunctionGroup {
    pub node_ids: Vec<u64>,
    pub center: Point2,
    pub internal_edges: Vec<usize>,
    /// Approaches meeting the group: `(edge_idx, node_in_group, outgoing_is_forward)`.
    pub external_edges: Vec<(usize, u64, bool)>,
}

/// A directed edge traversal step along the solved route.
///
/// `start_m`/`end_m` delimit the traversed part of the directed edge. Whole edges use
/// `0..length_m`; the first and last steps of a route snapped to click points keep only the
/// part between the projection and the graph node, so the route starts and ends exactly where
/// the user clicked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeStep {
    pub edge_idx: usize,
    pub forward: bool,
    pub start_m: f64,
    pub end_m: f64,
}

impl EdgeStep {
    pub fn full(edge_idx: usize, forward: bool, length_m: f64) -> Self {
        Self {
            edge_idx,
            forward,
            start_m: 0.0,
            end_m: length_m.max(0.0),
        }
    }

    pub fn length_m(&self) -> f64 {
        (self.end_m - self.start_m).max(0.0)
    }
}

/// A deliberate U-turn of the route: the waypoint order puts `waypoint_index` behind the
/// direction of travel, so getting there requires turning around.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteUturn {
    /// Zero-based index of the waypoint that forces the U-turn.
    pub waypoint_index: usize,
    /// Graph position of that waypoint.
    pub position: Point2,
}

/// A stretch the route drives twice, the second time the other way round: the out-and-back that
/// only a waypoint sitting at the end of a way which goes nowhere else can ask for.
#[derive(Debug, Clone, PartialEq)]
pub struct RouteDoubleBack {
    /// Distance along the route where the stretch starts, in metres.
    pub start_m: f64,
    /// Distance along the route where the route is back on the start of the stretch, in metres.
    pub end_m: f64,
    /// Way the route drives twice (the second time the other way round).
    pub way_id: u64,
    /// Way name, or its kind when OSM names it not.
    pub name: String,
    /// Point where the route turns round.
    pub turn_at: Point2,
}

/// One way a click could hang on, as the planner sees it.
#[derive(Debug, Clone, PartialEq)]
pub struct WaypointRoad {
    /// OSM way the click sits beside.
    pub way_id: u64,
    /// Way name, or its kind when OSM names it not.
    pub name: String,
    pub kind: HighwayKind,
    /// Metres from the click to the way.
    pub snap_m: f64,
}

/// How one click was hung on the road network: the way the route took and the other ways the
/// click could have taken instead.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WaypointChoice {
    /// The way the route hangs this click on; `None` when the graph has no road at all.
    pub chosen: Option<WaypointRoad>,
    /// The other ways within the snap radius of the click, nearest first.
    pub alternatives: Vec<WaypointRoad>,
}

/// Result of snapping a click sequence to the road graph and routing through it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RoutePlan {
    /// Snapped point and road label for every click.
    pub snapped: Vec<(Point2, String)>,
    /// Route polyline, starting at the first projection and ending at the last.
    pub route_points: Vec<Point2>,
    /// Directed edge traversals, including partial first and last edges.
    pub steps: Vec<EdgeStep>,
    /// Deliberate U-turns, one per waypoint that lies behind the direction of travel.
    pub uturns: Vec<RouteUturn>,
    /// How each click ended up on the route, in click order.
    pub attachments: Vec<WaypointAttachment>,
    /// Which way each click hung on, and the ones it could have taken instead, in click order.
    pub choices: Vec<WaypointChoice>,
    /// Stretches the route comes back over itself, in route order.
    pub doubled_back: Vec<RouteDoubleBack>,
    /// Legs that drive much farther than the clicks at their ends are apart, in route order:
    /// the map has no way that joins them where the stage goes, so the route has to loop round.
    pub detours: Vec<RouteDetour>,
    /// Planar length of `route_points`, in metres.
    pub length_m: f64,
}

/// A leg that drives much farther than the clicks at its ends are apart.
///
/// It is what a stage going where the map has no way looks like from the route's side: the two
/// clicks sit hundreds of metres apart and the only way that joins them runs kilometres round, so
/// the route takes it and the leg comes out several times the line the user drew. It is reported,
/// never silently driven: either a way is missing there or the road doubles back a long way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteDetour {
    /// The click the leg leaves, zero based.
    pub waypoint_index: usize,
    /// Metres the route drives to reach the next click.
    pub leg_m: f64,
    /// Metres between the two projections, straight.
    pub straight_m: f64,
}

/// What happened to one click when the route was hung on the road graph.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WaypointAttachment {
    /// Distance from the click to the road it ended up on, in metres.
    pub snap_m: f64,
    /// Kind of the way the click sat on when the style does not allow it (a track under
    /// «Carretera»). The route starts on the nearest road the style does admit instead.
    pub refused: Option<HighwayKind>,
}

/// One drivable way orientation close enough to a click to be a snapping candidate.
#[derive(Debug, Clone, Copy)]
struct SnapCandidate {
    edge_idx: usize,
    forward: bool,
    /// Distance from the directed start of the edge to the projection, in metres.
    offset_m: f64,
    proj: Point2,
    /// Distance from the click to the projection, in metres.
    snap_m: f64,
    /// The way carries the stage on rather than sitting at the click: hanging the click on it costs
    /// more than the metres between the two, see [`SNAP_CORRIDOR_COST_FACTOR`].
    far: bool,
}

/// Edges farther than this from the click are not candidates for an A-B route. A click that lands
/// farther away can still hang on the ways that carry the stage on, see
/// [`SNAP_CORRIDOR_RADIUS_M`].
pub const SNAP_CANDIDATE_RADIUS_M: f64 = 30.0;
/// Cap for dense junctions where dozens of ways pass within the snap radius.
const MAX_SNAP_CANDIDATES: usize = 16;
/// Farthest a click may hang on a way that carries the stage on, in metres: the click landed off
/// the road (between two mapped lines, on the shoulder of a branch nobody drives), and the route
/// follows the road going the way the stage goes instead of diving into the branch to reach it.
pub const SNAP_CORRIDOR_RADIUS_M: f64 = 150.0;
/// Farthest a click may be from the way it fell next to for the roads that carry the stage on to
/// be on offer at all: past this the click is in the fields, and it hangs on the nearest way.
const SNAP_CORRIDOR_NEAR_M: f64 = 60.0;
/// Cosine under which a way is not «the road that carries the stage on»: more than 60° off the
/// direction of travel at that click.
const SNAP_CORRIDOR_DOT: f64 = 0.5;
/// Ways beyond the snap radius the route may hang a click on, nearest first.
const MAX_CORRIDOR_CANDIDATES: usize = 3;
/// What hanging a click on a way it did not land on costs, as a multiple of the metres between
/// the two: a click 90 m from the road is not a click on that road, so the route only moves it
/// there when the drive it saves is more than twice as long as the move.
const SNAP_CORRIDOR_COST_FACTOR: f64 = 2.0;
/// A click this close to a way is a click *on* that way, and the route starts there.
const CLICK_ON_WAY_M: f64 = 2.0;
/// What it costs to hang a click that landed on one way on another one instead, in metres of
/// driving: the route only moves the click across when the way it moves it to saves more than this.
const CLICK_OFF_ROAD_COST_M: f64 = 300.0;
/// How far up a way a click may sit from the wider way that way joins for the click to belong to
/// the wider one, in metres: a click on the first metres of a village street or a driveway off the
/// road is a click on the road. Past this the way runs on its own and the click stays on it.
const CLICK_SHORT_EXCURSION_M: f64 = 60.0;
/// Ways this close to a click are «the roads at the click», and the bigger one wins.
const SNAP_HIERARCHY_WINDOW_M: f64 = 20.0;
/// Extra cost of hanging the click on a lesser way when a bigger one is just as close.
const SNAP_HIERARCHY_COST_M: f64 = 60.0;
/// How much longer than the best road leg a «Mixto» leg may be: dirt is the natural way, not a
/// detour, so the route follows the road instead of looping through the fields.
const MIXED_MAX_DETOUR: f64 = 1.20;
/// What a leg that drives more metres than the clicks at its ends are apart costs on top of the
/// ways it drives, per metre of excess. The clicks are the stage: a leg that loops kilometres
/// round to join two clicks a few hundred metres apart is not the stage, however cheap each of
/// its metres is, so the cheaper-per-metre long way round never beats the short way the clicks
/// describe.
const DETOUR_COST_PER_M: f64 = 1.0;
/// What turning round at a click costs, in metres of road: a hairpin is slower than carrying on,
/// so the route only comes back over a stretch when the way the stage goes leaves it no choice.
///
/// It has to be worth more than the couple of hundred metres of road that reaching the click from
/// the other side usually costs, or the route prefers the hairpin: stopping the car, turning it
/// round and pulling away into the same road again is not cheaper than a bendy couple of hundred
/// metres, and a hairpin is the one thing the exported line cannot drive.
const TURN_ROUND_COST_M: f64 = 200.0;
/// How much longer than the line between its two clicks a leg may come out before it is reported:
/// past this the ways between the two are the long way round, either because they are not joined
/// where the stage goes or because the road there doubles back on itself.
///
/// The line between two clicks says nothing about the bends of the road between them — a mountain
/// pass comes out at twice the straight line on every other leg — so only a leg that runs several
/// times round is worth a line in the log.
pub const DETOUR_WARN_RATIO: f64 = 2.0;
/// Metres of excess under which a leg is never reported, however short the line between its
/// clicks: doubling a 50 m step is not worth a warning.
pub const DETOUR_WARN_EXCESS_M: f64 = 400.0;
/// Nearest candidates per click used to measure the road leg «Mixto» is compared with.
const MIXED_REFERENCE_CANDIDATES: usize = 6;
/// A U-turn may cross a short connector between the two carriageways of a divided road.
const UTURN_CONNECTOR_MAX_M: f64 = 200.0;
/// How much of each side of a U-turn is compared to tell whether the ways run together.
const UTURN_SAMPLE_SPAN_M: f64 = 150.0;
/// Heading cosine under which two ways count as the opposite way round (30° off a full reversal).
const UTURN_OPPOSITE_DOT: f64 = -0.87;
/// Widest gap between the two carriageways of a divided road at a U-turn, in metres.
const UTURN_TWIN_MAX_GAP_M: f64 = 40.0;
/// How far along the route a stretch that comes back over itself is looked for, in metres.
const DOUBLED_BACK_SEARCH_M: f64 = 3000.0;

/// Cache of A* results between graph nodes while choosing the cheapest waypoint combination.
type PathCache = HashMap<(u64, u64), Option<(f64, Vec<EdgeStep>)>>;

/// Best way to reach a candidate from the previous one.
#[derive(Debug, Clone)]
struct RouteTransition {
    prev_idx: usize,
    path: LegPath,
}

/// How a leg gets from one click's candidate to the next one's: where it leaves the first way,
/// what it drives in between and how it joins the second one.
#[derive(Debug, Clone)]
struct LegPath {
    /// What the leg costs on top of the piece of the second way it enters, already weighted by
    /// the style: the first way up to where the route leaves it, the steps in between and, when
    /// it turns round, the cost of turning.
    cost: f64,
    /// Steps between the two ways.
    middle: Vec<EdgeStep>,
    /// Both clicks fall on the same traversed way: the leg is the piece between them, with no
    /// graph detour.
    direct: bool,
    /// The route turns round at the click and drives the first way back out the way it came in.
    turn_round: bool,
}

/// Waypoint selector for `TrackMode::RallyStage` or `CircuitSelection::WaypointSequence`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StageWaypoint {
    /// Local `(x, z)` meters snapped to the nearest drivable road node.
    Coord(Point2),
    /// Explicit graph/OSM node ID.
    NodeId(u64),
    /// Explicit input way ID.
    WayId(u64),
}

/// Area or explicit selection mode for `TrackMode::StreetCircuit`.
#[derive(Debug, Clone, PartialEq)]
pub enum CircuitSelection {
    /// Automatically find the longest/best simple closed loop inside optional radius around `center`.
    Area {
        center: Option<Point2>,
        max_radius_m: Option<f64>,
    },
    /// User-selected sequence of way IDs closed into a circuit loop.
    WaySequence(Vec<u64>),
    /// User-selected sequence of waypoints closed into a circuit loop.
    WaypointSequence(Vec<StageWaypoint>),
}

/// Supported TerraCorsa game / track generation modes.
#[derive(Debug, Clone, PartialEq)]
pub enum TrackMode {
    /// Point-to-point A2B rally stage with road-closed barriers on side branches.
    RallyStage {
        waypoints: Vec<StageWaypoint>,
        split_count: usize,
    },
    /// Closed loop street or raceway circuit with 12 grid slots, 8 pit boxes, 3 timing sectors.
    StreetCircuit {
        selection: CircuitSelection,
        target_length_m: Option<(f64, f64)>,
    },
    /// Open world keeping all roads and intersections open.
    FreeRoam,
}

/// Automatic route-selection bias applied when routing waypoints or synthesizing stages from a BBox.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RouteStrategy {
    /// Balanced preference toward scenic paved roads.
    #[default]
    Auto,
    /// The road and nothing else: the route never uses a track, a footway or an unpaved surface,
    /// and the longest continuous paved stage inside the BBox is what the automatic trace takes.
    FullRoad,
    /// Favors interconnected urban streets and technical closed loops.
    UrbanCircuit,
    /// Dirt is allowed while it is the natural way: an unpaved link that is no more than a fifth
    /// longer than the best road stretch between the same two clicks.
    MixedGravel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolvedModeKind {
    RallyStage,
    StreetCircuit,
    FreeRoam,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CenterlineSample {
    pub pos: Point2,
    pub tangent: Point2,
    pub distance_m: f64,
    pub width_m: f32,
    pub surface: RoadSurfaceType,
    pub kind: HighwayKind,
    /// Signed horizontal curvature `dtheta / ds` in `rad/m`.
    pub curvature: f64,
    pub is_raceway: bool,
    pub edge_idx: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SideRoadExit {
    pub node_id: u64,
    pub edge_idx: usize,
    pub position: Point2,
    pub direction: Point2,
    pub width_m: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TimingGate {
    pub name: String,
    pub left: Point2,
    pub right: Point2,
    pub center: Point2,
    pub forward: Point2,
    pub distance_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpawnKind {
    Start,
    Pit,
    HotlapStart,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpawnSlot {
    pub name: String,
    pub position: Point2,
    pub forward: Point2,
    pub kind: SpawnKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KerbSide {
    Left,
    Right,
}

#[derive(Debug, Clone, PartialEq)]
pub struct KerbZone {
    pub start_distance_m: f64,
    pub end_distance_m: f64,
    pub side: KerbSide,
}

/// Result of solving road graph topology for a [`TrackMode`].
#[derive(Debug, Clone, PartialEq)]
pub struct SolvedTrack {
    pub mode: SolvedModeKind,
    pub centerline: Vec<CenterlineSample>,
    pub total_length_m: f64,
    pub is_closed_loop: bool,
    pub route_steps: Vec<EdgeStep>,
    /// Deliberate U-turns the waypoint order forces, for the activity log.
    pub uturns: Vec<RouteUturn>,
    /// Which way each click hung on and the others it could have taken, for the activity log.
    pub waypoint_choices: Vec<WaypointChoice>,
    /// Stretches the route comes back over itself, for the activity log.
    pub doubled_back: Vec<RouteDoubleBack>,
    /// Legs that drive much farther than the clicks at their ends are apart, for the activity log.
    pub detours: Vec<RouteDetour>,
    pub side_road_exits: Vec<SideRoadExit>,
    pub timing_gates: Vec<TimingGate>,
    pub spawn_slots: Vec<SpawnSlot>,
    pub kerb_zones: Vec<KerbZone>,
}

impl SolvedTrack {
    /// Sample position, tangent, width along the solved centerline at `distance_m`.
    pub fn sample_at(&self, distance_m: f64) -> CenterlineSample {
        sample_at_distance(&self.centerline, distance_m, self.is_closed_loop)
    }
}

#[derive(Debug, Clone, Copy)]
struct HeapState {
    f_score: f64,
    g_score: f64,
    node: u64,
}

impl PartialEq for HeapState {
    fn eq(&self, other: &Self) -> bool {
        self.f_score == other.f_score && self.node == other.node
    }
}

impl Eq for HeapState {}

impl Ord for HeapState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| other.node.cmp(&self.node))
    }
}

impl PartialOrd for HeapState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn polyline_length(pts: &[Point2]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// Whether a way comes back to its first node: a ring, drawn as one closed surface by every
/// consumer, which a fillet would break into a ring with rounded corners.
fn is_closed_way(road: &RoadInput, nids: &[u64]) -> bool {
    let last = road.points.len() - 1;
    nids.len() >= 3
        && nids.first() == nids.last()
        && road.points[0].dist(road.points[last]) < 1.0
}

/// Design radius of the horizontal curves a road of this class is built with, in meters.
///
/// Urban streets and footways return `None`: the corners drawn there are junction mouths and kerbs,
/// not country-road kinks, and they must keep their geometry exactly.
fn corner_design_radius_m(kind: HighwayKind) -> Option<f64> {
    match kind {
        HighwayKind::Motorway => Some(600.0),
        HighwayKind::Primary => Some(300.0),
        HighwayKind::Secondary => Some(200.0),
        HighwayKind::Tertiary | HighwayKind::Unclassified | HighwayKind::Raceway => Some(120.0),
        HighwayKind::Track => Some(40.0),
        HighwayKind::Residential | HighwayKind::Footway => None,
    }
}

/// Deflections below this are already straight. Above [`MAX_FILLET_TURN_RAD`] the vertex is a
/// switchback, a junction mouth or a bad draw: a road-class radius would cut across hundreds of
/// meters of the bend, far away from what the way looks like, so it keeps its vertex.
const MIN_FILLET_TURN_RAD: f64 = 2.0 * std::f64::consts::PI / 180.0;
const MAX_FILLET_TURN_RAD: f64 = 100.0 * std::f64::consts::PI / 180.0;
/// Share of an adjacent segment a fillet may eat, so the two fillets of a short segment never meet.
const FILLET_SEGMENT_SHARE: f64 = 0.45;
/// How far the arc may move the road away from the polyline OSM draws. Without it the largest
/// radius that fits the segments cuts the corner by `R·(1/cos(θ/2) - 1)`: over three meters on a
/// 30° kink. A real road passes a couple of metres off the traced vertices (half a lane), so the
/// arc may move it that much: with a one-metre cap a 30° kink only got a 28 m radius, a hairpin
/// at road speed; with 2.5 m it gets about 70 m.
const FILLET_MAX_DEVIATION_M: f64 = 2.5;
/// A road cannot bend tighter than twice its own carriageway: the inner edge of the asphalt would
/// reach the centre of the arc and the shoulder ribbon built on it would fold over itself. Corners
/// tighter than that keep their vertex.
const FILLET_MIN_RADIUS_WIDTHS: f64 = 2.0;
/// Arc sampling: one point every couple of meters and never more than 5 degrees of sweep.
const FILLET_SAMPLE_STEP_M: f64 = 2.5;
const FILLET_MAX_SWEEP_RAD: f64 = 5.0 * std::f64::consts::PI / 180.0;
/// Base of the IDs handed to the points a fillet inserts. They are not OSM nodes.
const FILLET_NODE_ID_BASE: u64 = 1_000_000_000_000;

/// Replaces every roundable interior vertex of `points` by a circular arc tangent to both adjacent
/// segments, the way a real road bends between two straights.
///
/// The endpoints and their node IDs are returned untouched, so junction nodes keep their exact
/// position and the edge stays attached to the same two graph nodes. Interior vertices that are
/// rounded give way to arc points carrying synthetic IDs from `synthetic_base`.
fn fillet_polyline_corners(
    points: &[Point2],
    node_ids: &[u64],
    radius_cap_m: f64,
    width_m: f64,
    synthetic_base: u64,
) -> (Vec<Point2>, Vec<u64>) {
    if points.len() < 3 {
        return (points.to_vec(), node_ids.to_vec());
    }

    let mut out_points = Vec::with_capacity(points.len());
    let mut out_ids = Vec::with_capacity(node_ids.len());
    let mut next_synthetic_id = synthetic_base;

    out_points.push(points[0]);
    out_ids.push(node_ids[0]);

    for i in 1..points.len() - 1 {
        let (prev, vertex, next) = (points[i - 1], points[i], points[i + 1]);
        let in_len = prev.dist(vertex);
        let out_len = vertex.dist(next);

        let arc = if in_len > 1e-6 && out_len > 1e-6 {
            let u = (vertex - prev).normalized();
            let v = (next - vertex).normalized();
            let turn = u.dot(v).clamp(-1.0, 1.0).acos();
            if (MIN_FILLET_TURN_RAD..=MAX_FILLET_TURN_RAD).contains(&turn) {
                let half = turn * 0.5;
                let max_tangent = FILLET_SEGMENT_SHARE * in_len.min(out_len);
                let max_deviation_radius = FILLET_MAX_DEVIATION_M / (1.0 / half.cos() - 1.0);
                let radius = (max_tangent / half.tan())
                    .min(max_deviation_radius)
                    .min(radius_cap_m);
                if radius >= FILLET_MIN_RADIUS_WIDTHS * width_m {
                    Some(fillet_arc(vertex, u, v, turn, radius))
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        match arc {
            Some(arc_points) => {
                for point in arc_points {
                    out_points.push(point);
                    out_ids.push(next_synthetic_id);
                    next_synthetic_id += 1;
                }
            }
            None => {
                out_points.push(vertex);
                out_ids.push(node_ids[i]);
            }
        }
    }

    out_points.push(points[points.len() - 1]);
    out_ids.push(node_ids[node_ids.len() - 1]);
    (out_points, out_ids)
}

/// Points of the arc that replaces the corner at `vertex`, from the tangent point on the incoming
/// segment to the tangent point on the outgoing one, both included.
fn fillet_arc(vertex: Point2, u: Point2, v: Point2, turn: f64, radius: f64) -> Vec<Point2> {
    let half = turn * 0.5;
    let tangent = radius * half.tan();
    let start = vertex - u.scale(tangent);
    let end = vertex + v.scale(tangent);
    let center = vertex + (v - u).normalized().scale(radius / half.cos());
    let start_angle = (start.z - center.z).atan2(start.x - center.x);
    let sweep = if u.cross(v) >= 0.0 { turn } else { -turn };
    let mut steps = ((radius * turn / FILLET_SAMPLE_STEP_M).ceil() as usize).max(1);
    // The sweep per step is a cap, not a target: landing exactly on it leaves the arc at the limit
    // and the rounding of the comparison puts it a hair over.
    while turn / steps as f64 >= FILLET_MAX_SWEEP_RAD * (1.0 - 1e-9) {
        steps += 1;
    }

    (0..=steps)
        .map(|k| {
            if k == 0 {
                start
            } else if k == steps {
                end
            } else {
                let angle = start_angle + sweep * (k as f64 / steps as f64);
                Point2::new(
                    center.x + radius * angle.cos(),
                    center.z + radius * angle.sin(),
                )
            }
        })
        .collect()
}


/// One OSM way a solved route runs on, with the metres actually driven along it.
#[derive(Debug, Clone, PartialEq)]
pub struct RouteLeg {
    pub way_id: u64,
    pub name: Option<String>,
    pub kind: HighwayKind,
    pub surface: RoadSurfaceType,
    pub length_m: f64,
}

/// Point at `distance` metres along a polyline.
fn point_at_polyline_distance(points: &[Point2], distance: f64) -> Point2 {
    if points.is_empty() {
        return Point2::new(0.0, 0.0);
    }
    let mut target = distance.max(0.0);
    for w in points.windows(2) {
        let segment = w[0].dist(w[1]);
        if segment <= 1e-9 {
            continue;
        }
        if target <= segment {
            return w[0].lerp(w[1], (target / segment).clamp(0.0, 1.0));
        }
        target -= segment;
    }
    *points.last().expect("non-empty polyline")
}

/// Polyline of the part of `edge` traversed by `step`, in traversal order.
fn partial_edge_points(edge: &RoadEdge, step: EdgeStep) -> Vec<Point2> {
    let directed = edge.directed_points(step.forward);
    if directed.len() < 2 {
        return directed;
    }
    let total = edge.length_m.max(0.0);
    let from = step.start_m.clamp(0.0, total);
    let to = step.end_m.clamp(from, total);
    if to - from <= 1e-6 {
        return vec![point_at_polyline_distance(&directed, from)];
    }
    let mut out = Vec::new();
    out.push(point_at_polyline_distance(&directed, from));
    let mut along = 0.0;
    let mut previous = directed[0];
    for &point in directed.iter().skip(1) {
        along += previous.dist(point);
        previous = point;
        if along > from + 1e-6 && along < to - 1e-6 {
            out.push(point);
        }
    }
    out.push(point_at_polyline_distance(&directed, to));
    out
}

fn edge_entry_tangent(edge: &RoadEdge, forward: bool) -> Point2 {
    if forward {
        if edge.points.len() >= 2 {
            edge.points[1].sub(edge.points[0]).normalized()
        } else {
            Point2::new(1.0, 0.0)
        }
    } else if edge.points.len() >= 2 {
        let n = edge.points.len();
        edge.points[n - 2].sub(edge.points[n - 1]).normalized()
    } else {
        Point2::new(1.0, 0.0)
    }
}

fn edge_exit_tangent(edge: &RoadEdge, forward: bool) -> Point2 {
    if forward {
        let n = edge.points.len();
        if n >= 2 {
            edge.points[n - 1].sub(edge.points[n - 2]).normalized()
        } else {
            Point2::new(1.0, 0.0)
        }
    } else if edge.points.len() >= 2 {
        edge.points[0].sub(edge.points[1]).normalized()
    } else {
        Point2::new(1.0, 0.0)
    }
}

fn wrap_distance(s: f64, total: f64) -> f64 {
    if total <= 1e-6 {
        return 0.0;
    }
    let mut r = s % total;
    if r < 0.0 {
        r += total;
    }
    r
}

pub(crate) fn sample_at_distance(
    centerline: &[CenterlineSample],
    distance_m: f64,
    closed: bool,
) -> CenterlineSample {
    if centerline.is_empty() {
        return CenterlineSample {
            pos: Point2::new(0.0, 0.0),
            tangent: Point2::new(1.0, 0.0),
            distance_m: 0.0,
            width_m: 6.0,
            surface: RoadSurfaceType::Asphalt,
            kind: HighwayKind::Unclassified,
            curvature: 0.0,
            is_raceway: false,
            edge_idx: 0,
        };
    }
    if centerline.len() == 1 {
        return centerline[0].clone();
    }

    let total = centerline.last().unwrap().distance_m;
    let s = if closed && total > 1e-6 {
        wrap_distance(distance_m, total)
    } else {
        distance_m.clamp(0.0, total)
    };

    let idx = centerline
        .partition_point(|c| c.distance_m <= s)
        .saturating_sub(1)
        .min(centerline.len() - 2);
    let a = &centerline[idx];
    let b = &centerline[idx + 1];
    let span = (b.distance_m - a.distance_m).max(1e-6);
    let t = ((s - a.distance_m) / span).clamp(0.0, 1.0);

    CenterlineSample {
        pos: a.pos.lerp(b.pos, t),
        tangent: a.tangent.lerp(b.tangent, t).normalized(),
        distance_m: s,
        width_m: a.width_m + (b.width_m - a.width_m) * t as f32,
        surface: a.surface,
        kind: a.kind,
        curvature: a.curvature + (b.curvature - a.curvature) * t,
        is_raceway: a.is_raceway || b.is_raceway,
        edge_idx: a.edge_idx,
    }
}

/// How close beside a timing gate another pass of the route may run and still leave the gate
/// readable, in metres.
///
/// A gate stands across the road, and its two halves have to be the two halves of *this* pass.
/// Beside another pass of the route — the way back of a stage that doubles over itself, the other
/// side of a hairpin — the nearest point of the line to a half is the other pass: the pair then
/// reads as crossed, both halves on the same hand, and the car appears across the road facing the
/// traffic that comes the other way.
const GATE_PASS_CLEAR_M: f64 = 18.0;

/// How far along the route the pass the gate is laid on has to be before a sample of the line
/// counts as another pass, in metres: the road is always within a couple of metres of its own ends.
const GATE_PASS_SELF_M: f64 = 40.0;

/// How short a stretch of the route can turn it round on the same ground, in metres.
///
/// A gate laid on a hairpin the route takes in less than this has the road running back under it:
/// the two halves stand on both passes at once, and the car is dropped facing the way it came.
const GATE_TURN_ARC_M: f64 = 30.0;

/// How far the route has to have swung off the gate's own direction before it counts as coming
/// back: the cosine of the angle between the two tangents.
const GATE_TURN_DOT: f64 = -0.5;

/// Whether the route turns round on itself at `s`.
///
/// The centres of an out-and-back are a cusp: the line arrives and leaves along the same ground, so
/// a sample a few metres before the gate and a sample a few metres after it lie on top of each
/// other pointing opposite ways. Where that happens the gate is not a gate, whatever side of the
/// road its halves are laid on.
fn road_turns_round(centerline: &[CenterlineSample], s: f64) -> bool {
    let at = sample_at_distance(centerline, s, false);
    centerline.iter().any(|sample| {
        let arc = (sample.distance_m - at.distance_m).abs();
        arc <= GATE_TURN_ARC_M
            && sample.pos.dist(at.pos) < GATE_PASS_CLEAR_M
            && sample.tangent.dot(at.tangent) < GATE_TURN_DOT
    })
}

/// Whether a timing gate laid at `s` stands clear of every other pass of the route.
fn gate_clear_of_passes(centerline: &[CenterlineSample], s: f64) -> bool {
    let at = sample_at_distance(centerline, s, false);
    if road_turns_round(centerline, s) {
        return false;
    }
    let half = f64::from(at.width_m) * 0.5 + 1.0;
    let right = at.tangent.perp();
    let ends = [at.pos.sub(right.scale(half)), at.pos.add(right.scale(half))];
    !centerline.iter().any(|sample| {
        (sample.distance_m - at.distance_m).abs() >= GATE_PASS_SELF_M
            && ends
                .iter()
                .any(|end| sample.pos.dist(*end) < GATE_PASS_CLEAR_M)
    })
}

/// The distance nearest to `s`, within `reach` metres, where a timing gate stands clear of the
/// other passes of the route; failing that, the nearest clear metre of the whole route.
///
/// A stage that comes back down the same road for a kilometre has no clear metre anywhere near its
/// middle, and a gate left there is read across two passes. A split is a timing point, so it moves
/// to the mouth of the doubled stretch rather than standing where the road runs twice.
fn clear_gate_distance(centerline: &[CenterlineSample], s: f64, reach: f64) -> f64 {
    if gate_clear_of_passes(centerline, s) {
        return s;
    }
    let total = centerline.last().map_or(0.0, |sample| sample.distance_m);
    let mut offset = 5.0;
    while offset <= reach {
        for candidate in [s + offset, s - offset] {
            if candidate < 0.0 || candidate > total {
                continue;
            }
            if gate_clear_of_passes(centerline, candidate) {
                return candidate;
            }
        }
        offset += 5.0;
    }
    let mut best: Option<f64> = None;
    let mut candidate = 0.0;
    while candidate <= total {
        if gate_clear_of_passes(centerline, candidate)
            && best.is_none_or(|best: f64| (candidate - s).abs() < (best - s).abs())
        {
            best = Some(candidate);
        }
        candidate += 5.0;
    }
    best.unwrap_or(s)
}

fn sample_gate_at(centerline: &[CenterlineSample], name: &str, s: f64) -> TimingGate {
    let sample = sample_at_distance(centerline, s, false);
    let right_dir = sample.tangent.perp();
    let half_w = sample.width_m as f64 * 0.5 + 1.0;
    TimingGate {
        name: name.to_string(),
        left: sample.pos.sub(right_dir.scale(half_w)),
        right: sample.pos.add(right_dir.scale(half_w)),
        center: sample.pos,
        forward: sample.tangent,
        distance_m: sample.distance_m,
    }
}

fn detect_kerb_zones(centerline: &[CenterlineSample], is_circuit: bool) -> Vec<KerbZone> {
    if centerline.len() < 3 {
        return Vec::new();
    }
    let total_len = centerline.last().unwrap().distance_m;
    let mut zones: Vec<KerbZone> = Vec::new();
    let mut active: Option<(f64, f64, KerbSide)> = None;

    let push_zone = |zones: &mut Vec<KerbZone>, start_s: f64, end_s: f64, side: KerbSide| {
        let pad = 6.0;
        let s0 = (start_s - pad).max(0.0);
        let s1 = (end_s + pad).min(total_len);
        if s1 - s0 >= 4.0 {
            zones.push(KerbZone {
                start_distance_m: s0,
                end_distance_m: s1,
                side,
            });
        }
    };

    for sample in centerline {
        let thresh = if sample.is_raceway {
            0.008
        } else if is_circuit {
            0.022
        } else {
            0.045
        };

        if sample.curvature.abs() >= thresh && (sample.is_raceway || is_circuit) {
            // Note: perp() is (-z, x). With cross = v1.x * v2.z - v1.z * v2.x:
            // Positive curvature turns toward +perp (Right side in our XZ convention).
            let side = if sample.curvature > 0.0 {
                KerbSide::Right
            } else {
                KerbSide::Left
            };
            match &mut active {
                Some((_, end_s, active_side)) if *active_side == side => {
                    *end_s = sample.distance_m;
                }
                Some((start_s, end_s, active_side)) => {
                    push_zone(&mut zones, *start_s, *end_s, *active_side);
                    active = Some((sample.distance_m, sample.distance_m, side));
                }
                None => {
                    active = Some((sample.distance_m, sample.distance_m, side));
                }
            }
        } else if let Some((start_s, end_s, active_side)) = active.take() {
            push_zone(&mut zones, start_s, end_s, active_side);
        }
    }

    if let Some((start_s, end_s, active_side)) = active {
        push_zone(&mut zones, start_s, end_s, active_side);
    }

    zones
}

#[cfg(test)]
mod route_snap_tests {
    use super::*;

    fn way(
        id: u64,
        node_ids: &[u64],
        points: &[(f64, f64)],
        oneway: bool,
    ) -> RoadInput {
        RoadInput {
            id,
            name: Some(format!("vía {id}")),
            kind: HighwayKind::Primary,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: node_ids.to_vec(),
            points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        }
    }

    /// Divided road: two 3 km carriageways 20 m apart, joined at 0, 2, 4 and 6 km.
    fn divided_road_graph() -> RoadGraph {
        let roads = [
            way(
                1,
                &[1, 2, 3, 4],
                &[(0.0, -10.0), (2000.0, -10.0), (4000.0, -10.0), (6000.0, -10.0)],
                true,
            ),
            way(
                2,
                &[8, 7, 6, 5],
                &[(6000.0, 10.0), (4000.0, 10.0), (2000.0, 10.0), (0.0, 10.0)],
                true,
            ),
            way(10, &[1, 5], &[(0.0, -10.0), (0.0, 10.0)], false),
            way(11, &[2, 6], &[(2000.0, -10.0), (2000.0, 10.0)], false),
            way(12, &[3, 7], &[(4000.0, -10.0), (4000.0, 10.0)], false),
            way(13, &[4, 8], &[(6000.0, -10.0), (6000.0, 10.0)], false),
        ];
        RoadGraph::from_roads(&roads).expect("divided road graph")
    }

    fn max_turn_deg(points: &[Point2]) -> f64 {
        let headings: Vec<Point2> = points
            .windows(2)
            .filter_map(|w| {
                let delta = w[1] - w[0];
                if delta.norm() > 1e-6 {
                    Some(delta.normalized())
                } else {
                    None
                }
            })
            .collect();
        headings
            .windows(2)
            .map(|w| w[0].dot(w[1]).clamp(-1.0, 1.0).acos().to_degrees())
            .fold(0.0, f64::max)
    }

    #[test]
    fn divided_road_follows_the_carriageway_that_goes_toward_the_next_click() {
        // The click falls on the carriageway that runs the other way: the route must snap to
        // the one heading east instead of turning around at the first crossover.
        let graph = divided_road_graph();
        let plan = graph.plan_route_with_strategy(
            &[Point2::new(100.0, 10.0), Point2::new(3100.0, 10.0)],
            RouteStrategy::Auto,
        );

        assert!(
            (plan.length_m - 3000.0).abs() < 150.0,
            "the route must be the 3 km between the clicks, not a U-turn: {:.1} m",
            plan.length_m
        );
        assert!(
            plan.uturns.is_empty(),
            "there is no deliberate U-turn: {:?}",
            plan.uturns
        );
        assert!(
            max_turn_deg(&plan.route_points) < 150.0,
            "the route takes a hairpin turn: {:.1}°",
            max_turn_deg(&plan.route_points)
        );
        let first = plan.route_points.first().copied().expect("route start");
        let last = plan.route_points.last().copied().expect("route end");
        assert!(
            first.dist(Point2::new(100.0, -10.0)) < 1.0,
            "the route starts on the eastbound carriageway at the click projection, got {first:?}"
        );
        assert!(
            last.dist(Point2::new(3100.0, -10.0)) < 1.0,
            "the route ends on the eastbound carriageway at the click projection, got {last:?}"
        );
    }

    /// Two one-way ways meeting in a sharp V: the second one leaves the junction 140° away from
    /// the first, so a route through them turns back without driving the same stretch again.
    fn sharp_v_graph() -> RoadGraph {
        let roads = [
            way(1, &[1, 2], &[(0.0, 0.0), (2000.0, 0.0)], true),
            way(
                2,
                &[2, 3, 4],
                &[(2000.0, 0.0), (1234.0, 643.0), (468.0, 1286.0)],
                true,
            ),
        ];
        RoadGraph::from_roads(&roads).expect("sharp V graph")
    }

    #[test]
    fn a_sharp_v_junction_does_not_report_a_u_turn() {
        // The route comes down the first branch and leaves along the other one at 140°: it turns
        // back but never drives the same stretch again, so the log must stay quiet.
        let graph = sharp_v_graph();
        let plan = graph.plan_route_with_strategy(
            &[
                Point2::new(500.0, 0.0),
                Point2::new(1800.0, 0.0),
                Point2::new(1234.0, 643.0),
            ],
            RouteStrategy::Auto,
        );

        assert!(
            plan.uturns.is_empty(),
            "a sharp V junction is not a U-turn: {:?}",
            plan.uturns
        );
        let last = plan.route_points.last().copied().expect("route end");
        assert!(
            last.dist(Point2::new(1234.0, 643.0)) < 1.0,
            "the route must reach the third click, got {last:?}"
        );
    }

    #[test]
    fn coming_back_along_the_same_two_way_road_is_a_u_turn() {
        // Out to a point and back along the same way: the route drives the same stretch the other
        // way round, which is a real U-turn and gets reported.
        let graph = RoadGraph::from_roads(&[way(
            1,
            &[1, 2],
            &[(0.0, 0.0), (3000.0, 0.0)],
            false,
        )])
        .expect("straight two-way road");
        let plan = graph.plan_route_with_strategy(
            &[
                Point2::new(700.0, 0.0),
                Point2::new(2500.0, 0.0),
                Point2::new(1000.0, 0.0),
            ],
            RouteStrategy::Auto,
        );

        assert_eq!(
            plan.uturns.len(),
            1,
            "exactly one U-turn: {:?}",
            plan.uturns
        );
        assert!(
            [Point2::new(2500.0, 0.0), Point2::new(1000.0, 0.0)]
                .iter()
                .any(|click| plan.uturns[0].position.dist(*click) < 1.0),
            "the U-turn is reported at the click the route comes back through: {:?}",
            plan.uturns
        );
    }

    #[test]
    fn a_u_turn_at_the_click_itself_is_reported() {
        // The second click sits on the end of the road: the route reaches it and drives straight
        // back, so the turn falls on the click instead of inside one leg.
        let graph = RoadGraph::from_roads(&[way(
            1,
            &[1, 2],
            &[(0.0, 0.0), (3000.0, 0.0)],
            false,
        )])
        .expect("straight two-way road");
        let plan = graph.plan_route_with_strategy(
            &[
                Point2::new(500.0, 0.0),
                Point2::new(3000.0, 0.0),
                Point2::new(1000.0, 0.0),
            ],
            RouteStrategy::Auto,
        );

        assert_eq!(
            plan.uturns.len(),
            1,
            "exactly one U-turn: {:?}",
            plan.uturns
        );
        assert!(
            plan.uturns[0].position.dist(Point2::new(3000.0, 0.0)) < 1.0,
            "the turn is reported at the click it happens on: {:?}",
            plan.uturns
        );
    }

    #[test]
    fn deliberate_u_turn_happens_at_the_nearest_crossover_and_is_reported() {
        // A, then 3 km ahead, then 1 km back: the order itself asks for a U-turn, so it is
        // made at the first crossover after the second point (4 km) and announced.
        let graph = divided_road_graph();
        let plan = graph.plan_route_with_strategy(
            &[
                Point2::new(100.0, -10.0),
                Point2::new(3100.0, -10.0),
                Point2::new(2200.0, 10.0),
            ],
            RouteStrategy::Auto,
        );

        assert_eq!(
            plan.uturns.len(),
            1,
            "exactly one deliberate U-turn: {:?}",
            plan.uturns
        );
        assert_eq!(
            plan.uturns[0].waypoint_index, 2,
            "the third click is the one that turns back"
        );
        assert!(
            plan.uturns[0].position.dist(Point2::new(2200.0, 10.0)) < 1.0,
            "the report points at the click that forces the turn, got {:?}",
            plan.uturns[0].position
        );
        let turned_at_four_km = plan
            .route_points
            .windows(2)
            .any(|w| w[0].dist(Point2::new(4000.0, -10.0)) < 2.0
                && w[1].dist(Point2::new(4000.0, 10.0)) < 2.0);
        assert!(
            turned_at_four_km,
            "the U-turn must use the 4 km crossover, the nearest one after the second click"
        );
        assert!(
            (plan.length_m - 5700.0).abs() < 300.0,
            "the route runs 3.9 km forward and 1.8 km back, got {:.1} m",
            plan.length_m
        );
    }

    #[test]
    fn route_starts_at_the_click_projection_not_at_a_node_behind() {
        let graph = RoadGraph::from_roads(&[way(
            1,
            &[1, 2],
            &[(0.0, 0.0), (3000.0, 0.0)],
            false,
        )])
        .expect("straight road");
        let plan = graph.plan_route_with_strategy(
            &[Point2::new(700.0, 0.0), Point2::new(2500.0, 0.0)],
            RouteStrategy::Auto,
        );

        assert!(
            (plan.length_m - 1800.0).abs() < 1.0,
            "the route must measure the part between the projections, got {:.1} m",
            plan.length_m
        );
        let first = plan.route_points.first().copied().expect("route start");
        let last = plan.route_points.last().copied().expect("route end");
        assert!(
            first.dist(Point2::new(700.0, 0.0)) < 1.0,
            "the route starts behind the click, got {first:?}"
        );
        assert!(
            last.dist(Point2::new(2500.0, 0.0)) < 1.0,
            "the route ends past the click, got {last:?}"
        );
    }

    #[test]
    fn two_way_road_keeps_the_same_route_as_before() {
        // Regression: on an ordinary two-way road the route still follows every bend and stays
        // within the projections, without inventing a U-turn.
        let shape = [
            (0.0, 0.0),
            (500.0, 40.0),
            (1000.0, 0.0),
            (1600.0, 100.0),
        ];
        let graph = RoadGraph::from_roads(&[way(1, &[1, 2, 3, 4], &shape, false)])
            .expect("crooked road");
        let a = Point2::new(100.0, 8.0);
        let b = Point2::new(1450.0, 75.0);
        let plan = graph.plan_route_with_strategy(&[a, b], RouteStrategy::Auto);

        assert!(plan.uturns.is_empty(), "no U-turn on a two-way road");
        assert!(
            plan.route_points.len() >= 4,
            "the route must keep the road vertices, got {}",
            plan.route_points.len()
        );
        let first = plan.route_points.first().copied().expect("route start");
        let last = plan.route_points.last().copied().expect("route end");
        assert!(first.dist(a) < 1.0);
        assert!(last.dist(b) < 1.0, "last point {last:?} is not {b:?}");
        // Length of the polyline between both projections.
        let mut expected = 0.0;
        let mut previous = first;
        for &vertex in &[Point2::new(500.0, 40.0), Point2::new(1000.0, 0.0)] {
            expected += previous.dist(vertex);
            previous = vertex;
        }
        expected += previous.dist(last);
        assert!(
            (plan.length_m - expected).abs() < 1.0,
            "the route length changed: {:.1} m vs {:.1} m",
            plan.length_m,
            expected
        );
        assert!(max_turn_deg(&plan.route_points) < 90.0);
    }

    /// Un camino de tierra `track` que enlaza los dos nodos del tramo recto de carretera. El
    /// bucle `north_m` sube al norte y vuelve: 2·north_m + 1000 m de camino, frente a 1000 m de
    /// carretera entre esos mismos nodos.
    fn detour_scene(north_m: f64) -> RoadGraph {
        let mut track = way(
            9,
            &[2, 20, 21, 3],
            &[
                (1000.0, 0.0),
                (1000.0, north_m),
                (2000.0, north_m),
                (2000.0, 0.0),
            ],
            false,
        );
        track.kind = HighwayKind::Track;
        track.surface = RoadSurfaceType::Dirt;
        let roads = [
            way(1, &[1, 2], &[(0.0, 0.0), (1000.0, 0.0)], false),
            way(2, &[2, 3], &[(1000.0, 0.0), (2000.0, 0.0)], false),
            way(3, &[3, 4], &[(2000.0, 0.0), (3000.0, 0.0)], false),
            track,
        ];
        RoadGraph::from_roads(&roads).expect("detour graph")
    }

    fn track_steps(graph: &RoadGraph, steps: &[EdgeStep]) -> usize {
        steps
            .iter()
            .filter(|step| graph.edges[step.edge_idx].kind == HighwayKind::Track)
            .count()
    }

    #[test]
    fn mixto_takes_the_track_only_when_it_is_the_short_way() {
        // 1,1 veces la carretera: el camino es el paso natural entre los dos puntos.
        let graph = detour_scene(50.0);
        let clicks = [Point2::new(500.0, 0.0), Point2::new(2500.0, 0.0)];
        let plan = graph.plan_route_with_strategy(&clicks, RouteStrategy::MixedGravel);
        assert!(
            track_steps(&graph, &plan.steps) > 0,
            "un camino que acorta el tramo es legítimo en mixto: {:.0} m",
            plan.length_m
        );
    }

    #[test]
    fn mixto_does_not_leave_the_road_for_a_longer_track() {
        // 1,25 veces la carretera: el camino es más barato por metro, pero es un rodeo. El tramo
        // mixto no puede salir más de un 20 % más largo que el mejor tramo por carretera.
        let graph = detour_scene(250.0);
        let clicks = [Point2::new(500.0, 0.0), Point2::new(2500.0, 0.0)];
        let plan = graph.plan_route_with_strategy(&clicks, RouteStrategy::MixedGravel);
        assert_eq!(
            track_steps(&graph, &plan.steps),
            0,
            "mixto se ha metido por el bucle de tierra: {:.0} m",
            plan.length_m
        );
        assert!(
            (plan.length_m - 2000.0).abs() < 1.0,
            "el tramo debe seguir la carretera: {:.0} m",
            plan.length_m
        );
    }

    #[test]
    fn mixto_does_not_take_a_loop_1_8_times_the_road() {
        // El caso del encargo: un bucle de tierra de 1,8 veces la longitud del tramo de carretera.
        let graph = detour_scene(1300.0);
        let clicks = [Point2::new(500.0, 0.0), Point2::new(2500.0, 0.0)];
        let plan = graph.plan_route_with_strategy(&clicks, RouteStrategy::MixedGravel);
        assert_eq!(
            track_steps(&graph, &plan.steps),
            0,
            "mixto se ha metido por el bucle de tierra: {:.0} m",
            plan.length_m
        );
    }

    #[test]
    fn carretera_style_never_routes_on_a_track() {
        // El camino acorta de verdad, pero el estilo «Carretera» no admite tierra.
        let graph = detour_scene(50.0);
        let clicks = [Point2::new(500.0, 0.0), Point2::new(2500.0, 0.0)];
        let plan = graph.plan_route_with_strategy(&clicks, RouteStrategy::FullRoad);
        assert_eq!(
            track_steps(&graph, &plan.steps),
            0,
            "la ruta de carretera ha usado una pista: {:.0} m",
            plan.length_m
        );
        assert!(
            (plan.length_m - 2000.0).abs() < 1.0,
            "la ruta debe seguir la carretera: {:.0} m",
            plan.length_m
        );
    }

    #[test]
    fn carretera_style_hooks_a_click_on_a_track_to_the_nearest_road() {
        // Un clic sobre una pista paralela a la carretera: con «Carretera» el punto se engancha a
        // la carretera más cercana y el plan dice a qué distancia, para poder avisarlo.
        let mut track = way(2, &[2, 11], &[(1000.0, 0.0), (1000.0, 400.0)], false);
        track.kind = HighwayKind::Track;
        track.surface = RoadSurfaceType::Dirt;
        let roads = [
            way(1, &[1, 2, 3], &[(0.0, 0.0), (1000.0, 0.0), (3000.0, 0.0)], false),
            track,
        ];
        let graph = RoadGraph::from_roads(&roads).expect("track beside the road");
        let clicks = [Point2::new(1000.0, 14.0), Point2::new(2500.0, 0.0)];

        let plan = graph.plan_route_with_strategy(&clicks, RouteStrategy::FullRoad);
        let snapped = plan.snapped.first().expect("snapped first click").0;
        assert!(
            snapped.dist(Point2::new(1000.0, 0.0)) < 1.0,
            "el punto debe engancharse a la carretera, no a la pista: {snapped:?}"
        );
        let hooked = plan.attachments.first().expect("attachment for the first click");
        assert_eq!(
            hooked.refused,
            Some(HighwayKind::Track),
            "el clic estaba en una pista y el estilo no la admite"
        );
        assert!(
            (hooked.snap_m - 14.0).abs() < 1.0,
            "la distancia a la carretera es de 14 m, no {:.1} m",
            hooked.snap_m
        );

        // Con mixto el clic se queda en la pista: no hay nada que avisar.
        let mixed = graph.plan_route_with_strategy(&clicks, RouteStrategy::MixedGravel);
        assert!(
            mixed.snapped[0].0.dist(Point2::new(1000.0, 14.0)) < 1.0,
            "mixto admite el clic sobre la pista: {:?}",
            mixed.snapped[0].0
        );
        assert_eq!(mixed.attachments.first().map(|a| a.refused), Some(None));
    }

    #[test]
    fn group_junctions_clusters_nearby_nodes_and_caps_span() {
        // Two T-junctions 22 m apart merge into one group; a third junction 50 m further along
        // stays below 62 m from the first? No, 22 + 50 = 72 m > MAX_JUNCTION_GROUP_SPAN_M, even if
        // another node sat midway at 44 m (within 28 m of 22 m), so block chaining stops cleanly.
        let mut r1 = way(1, &[1, 2, 3, 4], &[(0.0, 0.0), (100.0, 0.0), (122.0, 0.0), (168.0, 0.0)], false);
        r1.points = vec![
            Point2::new(0.0, 0.0),
            Point2::new(100.0, 0.0),
            Point2::new(122.0, 0.0),
            Point2::new(168.0, 0.0),
        ];
        let mut roads = vec![
            way(1, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)], false),
            way(2, &[2, 3], &[(100.0, 0.0), (122.0, 0.0)], false),
            way(3, &[3, 4], &[(122.0, 0.0), (146.0, 0.0)], false),
            way(4, &[4, 5], &[(146.0, 0.0), (170.0, 0.0)], false),
            way(5, &[5, 6], &[(170.0, 0.0), (260.0, 0.0)], false),
            // Side branches at nodes 2 (x=100), 3 (x=122), 4 (x=146), 5 (x=170).
            way(6, &[2, 10], &[(100.0, 0.0), (100.0, 50.0)], false),
            way(7, &[3, 11], &[(122.0, 0.0), (122.0, -50.0)], false),
            way(8, &[4, 12], &[(146.0, 0.0), (146.0, 50.0)], false),
            way(9, &[5, 13], &[(170.0, 0.0), (170.0, -50.0)], false),
        ];
        roads[0].kind = HighwayKind::Secondary;
        let _ = r1;
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let groups = graph.group_junctions(
            None,
            None,
            None,
            DEFAULT_JUNCTION_CLUSTER_M,
            MAX_JUNCTION_GROUP_SPAN_M,
        );

        assert!(
            groups.iter().any(|g| g.node_ids.contains(&2) && g.node_ids.contains(&3)),
            "nodes 22 m apart must cluster together: {groups:?}"
        );
        // Every group span must remain within MAX_JUNCTION_GROUP_SPAN_M.
        for g in &groups {
            for &a in &g.node_ids {
                for &b in &g.node_ids {
                    let pa = graph.nodes[&a].pos;
                    let pb = graph.nodes[&b].pos;
                    assert!(
                        pa.dist(pb) <= MAX_JUNCTION_GROUP_SPAN_M + 1e-6,
                        "group span exceeded cap: {:.1} m in {:?}",
                        pa.dist(pb),
                        g.node_ids
                    );
                }
            }
        }
    }

    #[test]
    fn group_junctions_keeps_isolated_t_and_excludes_bridges() {
        let mut bridge_branch = way(3, &[2, 4], &[(150.0, 0.0), (150.0, 80.0)], false);
        bridge_branch.bridge = true;
        bridge_branch.layer = 1;
        let roads = [
            way(1, &[1, 2], &[(0.0, 0.0), (150.0, 0.0)], false),
            way(2, &[2, 3], &[(150.0, 0.0), (300.0, 0.0)], false),
            way(4, &[2, 5], &[(150.0, 0.0), (150.0, -80.0)], false),
            bridge_branch,
        ];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let groups = graph.group_junctions(
            None,
            None,
            None,
            DEFAULT_JUNCTION_CLUSTER_M,
            MAX_JUNCTION_GROUP_SPAN_M,
        );
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].node_ids, vec![2]);
        assert!(groups[0].internal_edges.is_empty());
        // Bridge edge (id 3, idx 2) must not be counted in external_edges of surface group.
        assert!(groups[0].external_edges.iter().all(|&(idx, _, _)| !graph.edges[idx].bridge));
    }
}

#[cfg(test)]
mod through_road_tests {
    use super::*;

    fn way(
        id: u64,
        name: &str,
        kind: HighwayKind,
        node_ids: &[u64],
        points: &[(f64, f64)],
    ) -> RoadInput {
        RoadInput {
            id,
            name: Some(name.to_string()),
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: node_ids.to_vec(),
            points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        }
    }

    #[test]
    fn t_junction_carries_on_through_the_straight_road_not_the_route() {
        // Carretera primaria oeste-este; un camino terciario llega desde el sur. La ruta gira
        // aquí, así que la vía que sigue de largo es la primaria, no el camino.
        let roads = [
            way(1, "Carretera", HighwayKind::Primary, &[1, 2, 3], &[(0.0, 0.0), (150.0, 0.0), (300.0, 0.0)]),
            way(2, "Camino", HighwayKind::Tertiary, &[4, 2], &[(150.0, -120.0), (150.0, 0.0)]),
        ];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let (a, b) = graph.through_road_at(2, None).expect("the T has a through road");
        assert_ne!(a, b);
        for idx in [a, b] {
            assert_eq!(graph.edges[idx].kind, HighwayKind::Primary);
            assert_eq!(graph.edges[idx].name.as_deref(), Some("Carretera"));
        }
        let camino = graph
            .edges
            .iter()
            .find(|e| e.name.as_deref() == Some("Camino"))
            .expect("camino edge");
        assert!(
            !graph.is_through_edge(2, camino.idx, None),
            "el camino que gira no puede ser la vía que sigue"
        );
    }

    #[test]
    fn hierarchy_beats_a_barely_bent_lower_class_road() {
        // El camino de tierra sigue casi recto, pero la secundaria que quiebra 15° es la
        // carretera real del cruce: la clase manda sobre el ángulo.
        let roads = [
            way(1, "Secundaria", HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (140.0, 0.0)]),
            way(2, "Secundaria", HighwayKind::Secondary, &[3, 2], &[(300.0, 40.0), (140.0, 0.0)]),
            way(3, "Pista", HighwayKind::Track, &[4, 5, 2], &[(160.0, -120.0), (150.0, -60.0), (140.0, 0.0)]),
        ];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let (a, b) = graph.through_road_at(2, None).expect("through road");
        assert_eq!(graph.edges[a].name.as_deref(), Some("Secundaria"));
        assert_eq!(graph.edges[b].name.as_deref(), Some("Secundaria"));
    }

    #[test]
    fn a_node_with_two_legs_has_no_separate_through_road() {
        let roads = [
            way(1, "Carretera", HighwayKind::Primary, &[1, 2], &[(0.0, 0.0), (150.0, 0.0)]),
            way(2, "Carretera", HighwayKind::Primary, &[2, 3], &[(150.0, 0.0), (300.0, 0.0)]),
        ];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        assert_eq!(graph.through_road_at(2, None), None);
    }
}

#[cfg(test)]
mod corner_fillet_tests {
    use super::*;

    fn way(
        id: u64,
        kind: HighwayKind,
        node_ids: &[u64],
        points: &[(f64, f64)],
    ) -> RoadInput {
        RoadInput {
            id,
            name: Some(format!("vía {id}")),
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: None,
            oneway: false,
            bridge: false,
            bridge_structure: crate::types::BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: node_ids.to_vec(),
            points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        }
    }

    /// Two 60 m legs meeting in a 30° kink at `(60, 0)`.
    fn kinked_points() -> Vec<(f64, f64)> {
        let turn = 30.0_f64.to_radians();
        vec![
            (0.0, 0.0),
            (60.0, 0.0),
            (60.0 + 60.0 * turn.cos(), 60.0 * turn.sin()),
        ]
    }

    fn only_edge(graph: &RoadGraph) -> &RoadEdge {
        assert_eq!(graph.edges.len(), 1, "una sola vía, una sola arista");
        &graph.edges[0]
    }

    fn max_turn_deg(points: &[Point2]) -> f64 {
        points
            .windows(2)
            .map(|w| (w[1] - w[0]).normalized())
            .collect::<Vec<_>>()
            .windows(2)
            .map(|w| w[0].dot(w[1]).clamp(-1.0, 1.0).acos().to_degrees())
            .fold(0.0, f64::max)
    }

    fn distance_to_polyline(point: Point2, polyline: &[(f64, f64)]) -> f64 {
        polyline
            .windows(2)
            .map(|w| {
                let (a, b) = (
                    Point2::new(w[0].0, w[0].1),
                    Point2::new(w[1].0, w[1].1),
                );
                closest_point_on_segment(point, a, b).0
            })
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_tertiary_kink_becomes_an_arc_tangent_to_both_straights() {
        let raw = kinked_points();
        let roads = [way(1, HighwayKind::Tertiary, &[1, 2, 3], &raw)];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let edge = only_edge(&graph);

        assert_eq!(edge.from_node, 1);
        assert_eq!(edge.to_node, 3);
        assert_eq!(edge.points.first().copied(), Some(Point2::new(0.0, 0.0)));
        assert_eq!(
            edge.points.last().copied(),
            Some(Point2::new(raw[2].0, raw[2].1))
        );
        assert!(edge.points.len() > 4, "la curva se dibuja con varios puntos");
        assert!(
            !edge.points.contains(&Point2::new(raw[1].0, raw[1].1)),
            "el vértice en pico desaparece"
        );

        // Cada vértice del quiebro eran 30°; el arco no deja tramos con más de 5° entre sí.
        let max_turn = max_turn_deg(&edge.points);
        assert!(
            max_turn <= 5.0,
            "el arco gira {max_turn:.2}° entre puntos consecutivos"
        );
        // Y no se separa de la polilínea original más de lo que permite el tope.
        let max_offset = edge
            .points
            .iter()
            .map(|&p| distance_to_polyline(p, &raw))
            .fold(0.0, f64::max);
        assert!(
            max_offset < FILLET_MAX_DEVIATION_M + 0.05,
            "el arco se separa {max_offset:.2} m del trazado original"
        );

        assert!(
            (edge.length_m - polyline_length(&edge.points)).abs() < 1e-9,
            "la longitud de la arista es la de sus puntos"
        );
        assert!(
            edge.length_m >= polyline_length(&[Point2::new(raw[2].0, raw[2].1), Point2::new(0.0, 0.0)]),
            "el arco mide lo que miden sus dos segmentos"
        );
        assert_eq!(edge.node_ids.len(), edge.points.len());
        assert_eq!(edge.node_ids.first(), Some(&1));
        assert_eq!(edge.node_ids.last(), Some(&3));
    }

    #[test]
    fn a_straight_road_keeps_its_vertices() {
        let raw = [(0.0, 0.0), (60.0, 0.0), (120.0, 0.0)];
        let roads = [way(1, HighwayKind::Tertiary, &[1, 2, 3], &raw)];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let edge = only_edge(&graph);
        assert_eq!(
            edge.points,
            raw.iter().map(|&(x, z)| Point2::new(x, z)).collect::<Vec<_>>()
        );
        assert_eq!(edge.node_ids, vec![1, 2, 3]);
    }

    #[test]
    fn an_urban_street_keeps_its_kink() {
        let raw = kinked_points();
        let roads = [way(1, HighwayKind::Residential, &[1, 2, 3], &raw)];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let edge = only_edge(&graph);
        assert_eq!(
            edge.points,
            raw.iter().map(|&(x, z)| Point2::new(x, z)).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_junction_node_in_the_middle_stays_where_it_was() {
        // Vía terciaria con un quiebro de 30° y, más adelante, un cruce con una pista: el quiebro
        // se redondea, el cruce no se mueve ni deja de partir la vía en dos aristas.
        let turn = 30.0_f64.to_radians();
        let bend = (60.0 + 60.0 * turn.cos(), 60.0 * turn.sin());
        let roads = [
            way(
                1,
                HighwayKind::Tertiary,
                &[1, 2, 3, 4],
                &[(0.0, 0.0), (60.0, 0.0), bend, (bend.0 + 60.0, bend.1)],
            ),
            way(
                2,
                HighwayKind::Track,
                &[3, 5],
                &[bend, (bend.0, bend.1 - 40.0)],
            ),
        ];
        let graph = RoadGraph::from_roads(&roads).expect("graph build");
        let junction = graph.nodes.get(&3).expect("el cruce sigue en el grafo");
        assert_eq!(junction.pos, Point2::new(bend.0, bend.1));

        let legs: Vec<&RoadEdge> = graph
            .edges
            .iter()
            .filter(|e| e.kind == HighwayKind::Tertiary)
            .collect();
        assert_eq!(legs.len(), 2, "el cruce parte la vía en dos aristas");
        assert_eq!((legs[0].from_node, legs[0].to_node), (1, 3));
        assert_eq!((legs[1].from_node, legs[1].to_node), (3, 4));

        // El tramo que llega al cruce acaba exactamente en él...
        assert_eq!(legs[0].points.last().copied(), Some(Point2::new(bend.0, bend.1)));
        assert_eq!(legs[0].node_ids.last(), Some(&3));
        // ...y el quiebro que lleva dentro sí se ha redondeado.
        assert!(legs[0].points.len() > 3);
        assert!(max_turn_deg(&legs[0].points) <= 5.0);
        assert_eq!(graph.adjacency.get(&3).map(Vec::len), Some(3));
    }

    #[test]
    fn one_road_is_the_ways_that_carry_it_on_end_to_end() {
        // Dos vías sin nombre que se relevan en un nudo donde no hay nada más: son la misma
        // carretera, y la foto no tiene por qué leerlas por separado.
        let mut first = way(1, HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)]);
        first.name = None;
        let mut second = way(2, HighwayKind::Secondary, &[2, 3], &[(100.0, 0.0), (200.0, 0.0)]);
        second.name = None;
        let graph = RoadGraph::from_roads(&[first, second]).expect("graph");
        assert_eq!(graph.way_groups(), vec![vec![1, 2]]);

        // Un ramal en el nudo lo convierte en un cruce: cada vía vuelve a ser su propia carretera.
        let mut first = way(1, HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)]);
        first.name = None;
        let mut second = way(2, HighwayKind::Secondary, &[2, 3], &[(100.0, 0.0), (200.0, 0.0)]);
        second.name = None;
        let mut branch = way(3, HighwayKind::Tertiary, &[2, 4], &[(100.0, 0.0), (100.0, 60.0)]);
        branch.name = None;
        let graph = RoadGraph::from_roads(&[first, second, branch]).expect("graph");
        let groups = graph.way_groups();
        assert!(
            groups.contains(&vec![1]) && groups.contains(&vec![2]),
            "{groups:?}"
        );

        // Dos clases distintas tampoco se cosen, y una vía sin nombre se pega a la que la
        // continúa.
        let mut first = way(1, HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)]);
        first.name = Some("Camino Alto".to_string());
        let mut second = way(2, HighwayKind::Secondary, &[2, 3], &[(100.0, 0.0), (200.0, 0.0)]);
        second.name = None;
        let graph = RoadGraph::from_roads(&[first, second]).expect("graph");
        assert_eq!(graph.way_groups(), vec![vec![1, 2]]);

        let mut first = way(1, HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)]);
        first.name = Some("Camino Alto".to_string());
        let mut second = way(2, HighwayKind::Secondary, &[2, 3], &[(100.0, 0.0), (200.0, 0.0)]);
        second.name = Some("Camino Bajo".to_string());
        let graph = RoadGraph::from_roads(&[first, second]).expect("graph");
        let groups = graph.way_groups();
        assert!(
            groups.contains(&vec![1]) && groups.contains(&vec![2]),
            "{groups:?}"
        );

        // Y un nombre une aunque las vías no se toquen: la misma carretera en dos trozos.
        let mut first = way(1, HighwayKind::Secondary, &[1, 2], &[(0.0, 0.0), (100.0, 0.0)]);
        first.name = Some("Camino Alto".to_string());
        let mut second = way(2, HighwayKind::Secondary, &[7, 8], &[(900.0, 0.0), (1000.0, 0.0)]);
        second.name = Some("camino alto".to_string());
        let graph = RoadGraph::from_roads(&[first, second]).expect("graph");
        assert_eq!(graph.way_groups(), vec![vec![1, 2]]);
    }
}

