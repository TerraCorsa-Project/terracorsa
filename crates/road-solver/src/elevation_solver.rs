// SPDX-License-Identifier: AGPL-3.0-or-later

//! Conjugate Gradient vertical profile solver for road networks.
//!
//! Solves a sparse symmetric positive-definite (SPD) linear system balancing:
//! - DEM terrain fidelity (reduced on bridges and tunnels)
//! - Second-derivative smoothness springs along road polylines and smooth intersections
//! - Exact intersection elevation pinning (shared node variable)
//! - Active-set bridge vertical clearance constraints (`>= 4.8m` by default)

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::ops::Sub;

use crate::graph::RoadGraph;
use crate::types::{
    segment_crossing_2d, HighwayKind, Point2, Point3, SolverError, TerrainSampler, WaterInput,
};
use crate::water::{culvert_crossings, Culvert};

/// Configuration parameters for [`ElevationSolver`].
#[derive(Debug, Clone, PartialEq)]
pub struct ElevationSolverConfig {
    /// Maximum horizontal segment spacing when subdividing long road segments before solving.
    pub max_segment_len_m: f64,
    /// Data fidelity weight toward sampled DEM elevation on normal surface roads.
    pub data_weight: f64,
    /// Reduced DEM fidelity weight on bridges (`bridge = true` or `layer > 0`).
    pub bridge_data_weight: f64,
    /// Reduced DEM fidelity weight in tunnels (`tunnel = true` or `layer < 0`).
    pub tunnel_data_weight: f64,
    /// First-derivative slope tension weight (stabilizes bridges/tunnels).
    pub slope_weight: f64,
    /// Second-derivative smoothness / curvature spring weight.
    pub smoothness_weight: f64,
    /// Smoothness multiplier on bridges and tunnels.
    pub bridge_smoothness_multiplier: f64,
    /// Minimum vertical clearance in meters between upper bridge/layer and lower road.
    pub min_bridge_clearance_m: f64,
    /// Minimum vertical clearance over a footway or path that passes under the bridge.
    ///
    /// A footway is not a carriageway: a two-metre arch is enough to walk under, and forcing the
    /// 5,5 m of a road over it lifts a village bridge that crosses a river path into a pyramid.
    pub footway_clearance_m: f64,
    /// Steepest grade the ramp that feeds a raised bridge may have.
    ///
    /// A clearance is gained by climbing towards the deck, so the lift is spread over the
    /// approach at no more than this grade instead of pinching it into the crossing.
    pub bridge_ramp_grade: f64,
    /// Vertical drop under a span below which the bridge is a level one.
    ///
    /// A level bridge (a village deck over a brook, a bridge over a carriageway at its own
    /// height) rides the relief: it is not an elevated structure, so its profile is the road's
    /// own and it must not arch over the hollow. Above this drop the deck is the chord between
    /// its abutments.
    pub level_bridge_sag_m: f64,
    /// Maximum CG iterations per active-set pass.
    pub max_cg_iterations: usize,
    /// Residual L2 tolerance for Conjugate Gradient convergence.
    pub cg_tolerance: f64,
    /// Half-width, in metres, of the window that averages the DEM along the road before it
    /// becomes the data term's target.
    ///
    /// A DEM built from LiDAR carries steps of tens of centimetres that last one or two cells
    /// (a ditch, a hedge, the top of a cutting), and a road does not climb over them: it goes
    /// through with a vertical curve. Averaging with a triangular kernel zeroes everything
    /// shorter than about twice this width while leaving the grades untouched, because the mean
    /// of a straight line is that same line. 0 disables the filter.
    pub dem_filter_half_window_m: f64,
    /// Smallest vertical curve parameter `Kv` (m) the solved profile may have.
    ///
    /// The vertical alignment of a real road is a chain of parabolas with `Kv` in the thousands
    /// of metres (Norma 3.1-IC asks for `Kv >= 4000` on a crest at 100 km/h). `Kv = 1500` caps
    /// the curvature at `1/1500 1/m`, which is `a = v²/Kv ≈ 0.5 m/s²` at 100 km/h: the
    /// passenger comfort limit, so the profile can still follow a mountain road. 0 disables it.
    pub min_vertical_curve_kv_m: f64,
    /// Steepest grade the solved profile may have outside built-up streets.
    pub max_grade: f64,
    /// Vertical-profile parameters of a village street (`highway=residential|footway`).
    pub street_profile: ProfileTuning,
    /// Vertical-profile parameters of a minor road (`highway=tertiary|unclassified`).
    pub minor_road_profile: ProfileTuning,
    /// Vertical-profile parameters of an unpaved track (`highway=track`).
    pub track_profile: ProfileTuning,
}

/// Fineness of the vertical profile of one class of road.
///
/// The relief data is the same for everyone; what changes is how much of it a road of that class
/// is allowed to show. A village street steps up between two houses over eight metres and has to
/// keep that shape; a highway is a chain of kilometre-long vertical curves and must not copy the
/// two-metre noise of the DEM.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfileTuning {
    /// Maximum spacing between resampled vertices, in metres.
    pub max_segment_len_m: f64,
    /// Half-width of the DEM averaging window, in metres.
    pub dem_filter_half_window_m: f64,
    /// Smallest vertical curve parameter `Kv` the profile may have, in metres.
    pub min_vertical_curve_kv_m: f64,
    /// Steepest grade the profile may have.
    pub max_grade: f64,
    /// Weight multiplier of the second-derivative smoothness spring.
    ///
    /// A street follows the ground it runs on, so its curvature spring is weak; a highway is
    /// built from long vertical curves, so its spring wins over the DEM noise.
    pub smoothness_multiplier: f64,
    /// Weight multiplier of the first-derivative slope spring.
    ///
    /// It pulls the profile towards the mean height of its neighbours, which is right for a
    /// bridge deck and wrong for a village street that climbs: applied in full it turns an
    /// eight-metre repecho into a straight ramp.
    pub slope_multiplier: f64,
    /// Half-width, in vertices, of a median pass over the terrain before it is averaged.
    ///
    /// A single 5 m cell of the MDT that falls a metre into a street is a pothole, not a
    /// repecho: the median drops it and leaves the eight-metre ramps, which last longer than
    /// the window. 0 disables it.
    pub dem_median_half_vertices: usize,
    /// Gaussian smoothing passes over the interior of the edge.
    pub smoothing_passes: usize,
}

impl Default for ElevationSolverConfig {
    fn default() -> Self {
        Self {
            max_segment_len_m: 10.0,
            data_weight: 1.0,
            bridge_data_weight: 0.005,
            tunnel_data_weight: 0.01,
            slope_weight: 1.5,
            smoothness_weight: 140.0,
            bridge_smoothness_multiplier: 4.0,
            min_bridge_clearance_m: 5.5,
            footway_clearance_m: 2.2,
            bridge_ramp_grade: 0.08,
            level_bridge_sag_m: 1.0,
            max_cg_iterations: 5000,
            cg_tolerance: 1e-7,
            dem_filter_half_window_m: 15.0,
            min_vertical_curve_kv_m: 1500.0,
            // A cap on DEM noise, not a design grade: mountain roads climb at 11-14 %, and a cap
            // below the real grade makes the road fall behind the ground and catch up in a ramp
            // (a 26 % step on a secondary road climbing at 10.7 %).
            max_grade: 0.15,
            street_profile: ProfileTuning {
                max_segment_len_m: 2.5,
                dem_filter_half_window_m: 2.5,
                min_vertical_curve_kv_m: 110.0,
                max_grade: 0.12,
                smoothness_multiplier: 0.003,
                slope_multiplier: 0.02,
                dem_median_half_vertices: 1,
                smoothing_passes: 0,
            },
            minor_road_profile: ProfileTuning {
                max_segment_len_m: 6.0,
                dem_filter_half_window_m: 8.0,
                min_vertical_curve_kv_m: 600.0,
                max_grade: 0.15,
                smoothness_multiplier: 0.3,
                slope_multiplier: 0.3,
                dem_median_half_vertices: 0,
                smoothing_passes: 1,
            },
            // An unpaved track is graded like a road, not drawn as the hillside happens to be: a
            // blade levels the lane every season, and the ground beside it keeps the undulations a
            // car would feel on the outside of the bend. The minor road's window (8 m) leaves the
            // forty-metre waves of the relief in the profile — ten centimetres of them on a pine
            // ravine, a bump every few seconds at rally speed — so a track takes the half window
            // and the curvature spring of a highway, with its own vertical curve (`Kv` 900: a
            // graded lane at 70-80 km/h) and its higher `max_grade` left alone.
            track_profile: ProfileTuning {
                max_segment_len_m: 6.0,
                dem_filter_half_window_m: 15.0,
                min_vertical_curve_kv_m: 900.0,
                max_grade: 0.15,
                smoothness_multiplier: 1.0,
                slope_multiplier: 0.3,
                dem_median_half_vertices: 1,
                smoothing_passes: 3,
            },
        }
    }
}

impl ElevationSolverConfig {
    /// Vertical-profile parameters of a road when nothing is known about where it runs.
    ///
    /// A short tertiary or unclassified way is the street of a village —a travessía, a calle
    /// Mayor— and climbs the same eight-metre repechos as the residential ones, so it gets the
    /// same fine profile; a long one is a country road and keeps the smoother one.
    fn tuning_for(&self, kind: HighwayKind, length_m: f64) -> ProfileTuning {
        const VILLAGE_STREET_M: f64 = 200.0;
        self.tuning_for_place(kind, length_m <= VILLAGE_STREET_M)
    }

    /// Vertical-profile parameters of a road, knowing whether it runs through a village.
    ///
    /// The length of a graph edge says little: a country road is cut into short edges at every
    /// track that meets it, and with the street profile (`Kv` 110) a 22 km tertiary road copied
    /// the DEM into a crest every 20-30 m that threw a car in the air at 150 km/h.
    ///
    /// A track keeps its graded profile inside a village: the street profile follows the ground
    /// from door to door because a street is built on it, while a lane is graded wherever it runs.
    pub fn tuning_for_place(&self, kind: HighwayKind, in_village: bool) -> ProfileTuning {
        match kind {
            HighwayKind::Residential | HighwayKind::Footway => self.street_profile,
            HighwayKind::Track => self.track_profile,
            HighwayKind::Tertiary | HighwayKind::Unclassified if in_village => {
                self.street_profile
            }
            HighwayKind::Tertiary | HighwayKind::Unclassified => self.minor_road_profile,
            _ => ProfileTuning {
                max_segment_len_m: self.max_segment_len_m,
                dem_filter_half_window_m: self.dem_filter_half_window_m,
                min_vertical_curve_kv_m: self.min_vertical_curve_kv_m,
                max_grade: self.max_grade,
                smoothness_multiplier: 1.0,
                slope_multiplier: 1.0,
                dem_median_half_vertices: 0,
                smoothing_passes: 3,
            },
        }
    }
}

/// Detected 2D crossing between an upper bridge/layer segment and a lower road segment.
#[derive(Debug, Clone, PartialEq)]
pub struct BridgeCrossingInfo {
    pub upper_edge_idx: usize,
    pub lower_edge_idx: usize,
    pub pos: Point2,
    pub upper_y: f64,
    pub lower_y: f64,
    pub clearance_m: f64,
}

/// Solved vertical elevations for every node and resampled edge vertex in a [`RoadGraph`].
#[derive(Debug, Clone)]
pub struct ElevationSolution {
    /// Exact solved elevation `y` for each topological `GraphNode` ID.
    pub node_elevations: BTreeMap<u64, f64>,
    /// Solved 3D polyline points for every `RoadEdge` (indexed by `edge.idx`).
    pub edge_points: Vec<Vec<Point3>>,
    /// Detected bridge crossings and their final solved vertical clearances.
    pub crossings: Vec<BridgeCrossingInfo>,
    /// Total Conjugate Gradient iterations executed across active-set passes.
    pub cg_iterations: usize,
    /// Final CG residual norm.
    pub max_residual: f64,
    /// Ways regraded to leave the stage at its own height ([`crate::junction_grade`]): their
    /// profile is final, and nothing smooths or shifts it again.
    pub graded: std::collections::BTreeSet<usize>,
}

impl ElevationSolution {
    /// Sample the solved road elevation along `edge_idx` at normalized segment parameter or closest 2D point.
    pub fn sample_edge_y_at_point(&self, edge_idx: usize, pt: Point2) -> Option<f64> {
        let pts = self.edge_points.get(edge_idx)?;
        if pts.is_empty() {
            return None;
        }
        if pts.len() == 1 {
            return Some(pts[0].y);
        }
        let mut best_d2 = f64::INFINITY;
        let mut best_y = pts[0].y;
        for w in pts.windows(2) {
            let a = w[0].xz();
            let b = w[1].xz();
            let ab = b.sub(a);
            let len_sq = ab.dot(ab);
            let t = if len_sq > 1e-12 {
                (pt.sub(a).dot(ab) / len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let proj = a.lerp(b, t);
            let d2 = pt.dist_sq(proj);
            if d2 < best_d2 {
                best_d2 = d2;
                best_y = w[0].y + (w[1].y - w[0].y) * t;
            }
        }
        Some(best_y)
    }
}

#[derive(Debug, Clone)]
struct CrossingConstraint {
    upper_edge_idx: usize,
    lower_edge_idx: usize,
    pos: Point2,
    u0_var: usize,
    u1_var: usize,
    t_u: f64,
    l0_var: usize,
    l1_var: usize,
    t_l: f64,
    /// Vertical clearance this crossing has to keep, in metres: a carriageway below needs the
    /// full headroom, a footway or path under the bridge only a walking arch.
    required_clearance_m: f64,
}

/// Sparse symmetric matrix accumulated from quadratic energy terms.
struct SparseSpdMatrix {
    n: usize,
    rows: Vec<BTreeMap<usize, f64>>,
    rhs: Vec<f64>,
}

impl SparseSpdMatrix {
    fn new(n: usize) -> Self {
        Self {
            n,
            rows: vec![BTreeMap::new(); n],
            rhs: vec![0.0; n],
        }
    }

    /// Add `weight * (sum_k coeff_k * y_{var_k} - target)^2` to the quadratic energy.
    fn add_quadratic_term(&mut self, terms: &[(usize, f64)], target: f64, weight: f64) {
        if weight <= 0.0 || terms.is_empty() {
            return;
        }
        for &(ia, ca) in terms {
            self.rhs[ia] += weight * ca * target;
            for &(ib, cb) in terms {
                *self.rows[ia].entry(ib).or_insert(0.0) += weight * ca * cb;
            }
        }
    }

    fn mul_vec(&self, x: &[f64], out: &mut [f64]) {
        for (i, row) in self.rows.iter().enumerate() {
            let mut sum = 0.0;
            for (&j, &val) in row {
                sum += val * x[j];
            }
            out[i] = sum;
        }
    }

    fn diag_inv(&self) -> Vec<f64> {
        self.rows
            .iter()
            .enumerate()
            .map(|(i, row)| {
                let d = row.get(&i).copied().unwrap_or(1.0);
                if d.abs() > 1e-12 {
                    1.0 / d
                } else {
                    1.0
                }
            })
            .collect()
    }
}

/// Vertical profile Conjugate Gradient solver.
pub struct ElevationSolver {
    pub config: ElevationSolverConfig,
    /// Cauces de la escena: los que cruzan una vía sin puente van por un caño y la rasante no
    /// baja a su cauce.
    pub water: Option<WaterInput>,
    /// Indices of the edges that run inside a built-up area, or `None` when the scene has no
    /// built-up areas (the length of each edge then decides; see `tuning_for`).
    pub village_edges: Option<HashSet<usize>>,
}

impl Default for ElevationSolver {
    fn default() -> Self {
        Self::new(ElevationSolverConfig::default())
    }
}

impl ElevationSolver {
    pub fn new(config: ElevationSolverConfig) -> Self {
        Self {
            config,
            water: None,
            village_edges: None,
        }
    }

    /// Tells the solver which edges run through a village, so the street profile goes to those
    /// and not to every short edge of a country road.
    pub fn with_village_edges(mut self, edges: HashSet<usize>) -> Self {
        self.village_edges = Some(edges);
        self
    }

    /// Vertical-profile parameters of `edge`.
    fn tuning(&self, edge: &crate::graph::RoadEdge) -> ProfileTuning {
        match &self.village_edges {
            Some(village) => self
                .config
                .tuning_for_place(edge.kind, village.contains(&edge.idx)),
            None => self.config.tuning_for(edge.kind, edge.length_m),
        }
    }

    /// Gives the solver the scene's water so it can see which creeks cross the road on a culvert.
    pub fn with_water(mut self, water: WaterInput) -> Self {
        self.water = Some(water);
        self
    }

    /// Solve smooth elevations for all roads and intersections in `graph`.
    pub fn solve(
        &self,
        graph: &RoadGraph,
        terrain: &dyn TerrainSampler,
    ) -> Result<ElevationSolution, SolverError> {
        if graph.edges.is_empty() {
            return Err(SolverError::InvalidInput(
                "Cannot solve elevations for empty RoadGraph".into(),
            ));
        }

        // 1. Allocate variable indices: one shared variable per topological GraphNode,
        //    plus interior subdivided vertices along each RoadEdge.
        let mut node_to_var: HashMap<u64, usize> = HashMap::new();
        let mut var_coords: Vec<Point2> = Vec::new();
        let mut var_is_surface: Vec<bool> = Vec::new();
        let mut var_is_bridge: Vec<bool> = Vec::new();
        let mut var_is_tunnel: Vec<bool> = Vec::new();

        for (&nid, node) in &graph.nodes {
            let v = var_coords.len();
            node_to_var.insert(nid, v);
            var_coords.push(node.pos);
            var_is_surface.push(false);
            var_is_bridge.push(false);
            var_is_tunnel.push(false);
        }

        // Resample each edge and map its vertices to variable IDs.
        let mut edge_vars: Vec<Vec<usize>> = Vec::with_capacity(graph.edges.len());

        for edge in &graph.edges {
            let tuning = self.tuning(edge);
            let max_seg = tuning.max_segment_len_m.max(2.0);
            let mut resampled_vars = Vec::new();
            let from_var = node_to_var[&edge.from_node];
            let to_var = node_to_var[&edge.to_node];

            let mut pts_2d = Vec::with_capacity(edge.points.len());
            for w in edge.points.windows(2) {
                let d = w[0].dist(w[1]);
                if d < 1e-6 {
                    continue;
                }
                let n_sub = (d / max_seg).ceil().max(1.0) as usize;
                for k in 0..n_sub {
                    pts_2d.push(w[0].lerp(w[1], k as f64 / n_sub as f64));
                }
            }
            if let Some(&last_pt) = edge.points.last() {
                if pts_2d.last().is_none_or(|p| p.dist(last_pt) >= 1e-6) {
                    pts_2d.push(last_pt);
                }
            }
            if pts_2d.len() < 2 {
                pts_2d = edge.points.clone();
            }
            thin_vertices(&mut pts_2d, 0.5 * max_seg);

            for (i, &pt) in pts_2d.iter().enumerate() {
                let v = if i == 0 {
                    from_var
                } else if i + 1 == pts_2d.len() {
                    to_var
                } else {
                    let idx = var_coords.len();
                    var_coords.push(pt);
                    var_is_surface.push(false);
                    var_is_bridge.push(false);
                    var_is_tunnel.push(false);
                    idx
                };
                if edge.bridge || edge.layer > 0 {
                    var_is_bridge[v] = true;
                } else if edge.tunnel || edge.layer < 0 {
                    var_is_tunnel[v] = true;
                } else {
                    var_is_surface[v] = true;
                }
                resampled_vars.push(v);
            }
            edge_vars.push(resampled_vars);
        }

        let n_vars = var_coords.len();
        let culverts = self
            .water
            .as_ref()
            .map(|water| culvert_crossings(water, graph))
            .unwrap_or_default();
        let dem_heights = self.dem_targets(graph, &edge_vars, &var_coords, terrain, &culverts);

        // 2. Detect bridge / layer crossings in 2D between edges that don't share the crossing endpoint.
        let crossings = self.detect_crossings(graph, &edge_vars, &var_coords);
        let mut dem_heights = dem_heights;
        iron_bridge_hollows(
            graph,
            &node_to_var,
            &edge_vars,
            &var_coords,
            &crossings,
            &mut dem_heights,
        );

        // Un tablero que solo cruza un cauce no es una estructura elevada: va a la cota de la
        // calle. Solo el puente que salva un hueco hondo —o que pasa sobre otra vía— sigue la
        // cuerda entre sus estribos.
        let level_bridge = self.level_bridge_vars(graph, &edge_vars, &var_coords, &dem_heights, &crossings);

        // Identify surface vertices within 2 hops of a bridge endpoint for smooth abutments.
        let mut bridge_nodes: HashSet<usize> = HashSet::new();
        for (e_idx, vars) in edge_vars.iter().enumerate() {
            let edge = &graph.edges[e_idx];
            if (edge.bridge || edge.layer > 0) && vars.len() >= 2 {
                bridge_nodes.insert(vars[0]);
                bridge_nodes.insert(*vars.last().unwrap());
            }
        }
        let mut var_near_bridge = vec![false; n_vars];
        for (e_idx, vars) in edge_vars.iter().enumerate() {
            let edge = &graph.edges[e_idx];
            if edge.bridge || edge.layer > 0 || edge.tunnel || edge.layer < 0 || vars.len() < 2 {
                continue;
            }
            if bridge_nodes.contains(&vars[0]) {
                for &v in vars.iter().skip(1).take(2) {
                    var_near_bridge[v] = true;
                }
            }
            if bridge_nodes.contains(vars.last().unwrap()) {
                for &v in vars.iter().rev().skip(1).take(2) {
                    var_near_bridge[v] = true;
                }
            }
        }

        // Identify non-bridge hub nodes (undirected degree >= 3, intersections & roundabouts)
        // so roundabouts/junctions stay firmly anchored to DEM terrain and never levitate.
        let mut undirected_deg: HashMap<u64, usize> = HashMap::new();
        for edge in &graph.edges {
            if !edge.kind.is_drivable() {
                continue;
            }
            *undirected_deg.entry(edge.from_node).or_insert(0) += 1;
            if edge.to_node != edge.from_node {
                *undirected_deg.entry(edge.to_node).or_insert(0) += 1;
            }
        }
        let mut var_is_hub = vec![false; n_vars];
        let mut hub_vars = Vec::new();
        for (&nid, &v_idx) in &node_to_var {
            if undirected_deg.get(&nid).copied().unwrap_or(0) >= 3
                && !var_is_bridge[v_idx]
                && !var_is_tunnel[v_idx]
            {
                var_is_hub[v_idx] = true;
                hub_vars.push(v_idx);
            }
        }
        // The map gives them in a random order, and the matrix below adds floats hub by hub.
        hub_vars.sort_unstable();

        // 3. Build base SPD matrix terms.
        let build_matrix = |active_crossings: &BTreeSet<usize>, penalty_weight: f64| -> SparseSpdMatrix {
            let mut mat = SparseSpdMatrix::new(n_vars);

            // Data fidelity terms
            for v in 0..n_vars {
                let w = if var_is_bridge[v] && !var_is_surface[v] && !level_bridge[v] {
                    self.config.bridge_data_weight
                } else if var_is_bridge[v] && var_is_surface[v] {
                    0.05 * self.config.data_weight
                } else if var_is_tunnel[v] && !var_is_surface[v] {
                    self.config.tunnel_data_weight
                } else if var_is_hub[v] {
                    self.config.data_weight * 6.0
                } else if var_near_bridge[v] && !level_bridge[v] {
                    0.25 * self.config.data_weight
                } else {
                    self.config.data_weight
                };
                mat.add_quadratic_term(&[(v, 1.0)], dem_heights[v], w);
            }

            // Couple neighboring non-bridge junction/roundabout nodes (<= 35m apart) so roundabouts stay planar
            for i in 0..hub_vars.len() {
                let va = hub_vars[i];
                for &vb in hub_vars.iter().skip(i + 1) {
                    let d = var_coords[va].dist(var_coords[vb]);
                    if (0.5..=35.0).contains(&d) {
                        mat.add_quadratic_term(
                            &[(va, -1.0 / d), (vb, 1.0 / d)],
                            0.0,
                            self.config.smoothness_weight * 0.5,
                        );
                    }
                }
            }

            // First & second derivative terms along each edge
            for (e_idx, vars) in edge_vars.iter().enumerate() {
                let edge = &graph.edges[e_idx];
                let is_elevated = edge.bridge || edge.tunnel || edge.layer != 0;
                let smooth_w = if is_elevated {
                    self.config.smoothness_weight * self.config.bridge_smoothness_multiplier
                } else {
                    self.config.smoothness_weight
                        * self.tuning(edge).smoothness_multiplier
                };

                let slope_w = if is_elevated {
                    self.config.slope_weight
                } else {
                    self.config.slope_weight * self.tuning(edge).slope_multiplier
                };
                for w in vars.windows(2) {
                    let d = var_coords[w[0]].dist(var_coords[w[1]]).max(0.5);
                    mat.add_quadratic_term(
                        &[(w[0], -1.0 / d), (w[1], 1.0 / d)],
                        0.0,
                        slope_w * d,
                    );
                }

                for w in vars.windows(3) {
                    let d1 = var_coords[w[0]].dist(var_coords[w[1]]).max(0.5);
                    let d2 = var_coords[w[1]].dist(var_coords[w[2]]).max(0.5);
                    let d_avg = 0.5 * (d1 + d2);
                    mat.add_quadratic_term(
                        &[
                            (w[0], 1.0 / d1),
                            (w[1], -(1.0 / d1 + 1.0 / d2)),
                            (w[2], 1.0 / d2),
                        ],
                        0.0,
                        smooth_w * d_avg,
                    );
                }
            }

            // Smoothness continuity across all junctions (including T-junctions & Y-splits)
            for (&nid, adj) in &graph.adjacency {
                if adj.len() >= 2 {
                    let v_mid = node_to_var[&nid];
                    for i in 0..adj.len() {
                        for j in (i + 1)..adj.len() {
                            let e0 = &edge_vars[adj[i].edge_idx];
                            let e1 = &edge_vars[adj[j].edge_idx];
                            if e0.len() >= 2 && e1.len() >= 2 {
                                let v_a = if adj[i].forward { e0[1] } else { e0[e0.len() - 2] };
                                let v_b = if adj[j].forward { e1[1] } else { e1[e1.len() - 2] };
                                let dir_a = var_coords[v_mid].sub(var_coords[v_a]).normalized();
                                let dir_b = var_coords[v_b].sub(var_coords[v_mid]).normalized();
                                if dir_a.dot(dir_b) > 0.55 {
                                    let d1 = var_coords[v_a].dist(var_coords[v_mid]).max(0.5);
                                    let d2 = var_coords[v_mid].dist(var_coords[v_b]).max(0.5);
                                    let d_avg = 0.5 * (d1 + d2);
                                    mat.add_quadratic_term(
                                        &[
                                            (v_a, 1.0 / d1),
                                            (v_mid, -(1.0 / d1 + 1.0 / d2)),
                                            (v_b, 1.0 / d2),
                                        ],
                                        0.0,
                                        self.config.smoothness_weight * d_avg,
                                    );
                                }
                            }
                        }
                    }
                }
            }

            // Active bridge clearance penalty terms + DEM anchoring on the ground-level road
            let ground_anchor_w = self.config.data_weight * 8.0;
            for &c_idx in active_crossings {
                let c = &crossings[c_idx];
                let target_clr = c.required_clearance_m + 0.05;
                mat.add_quadratic_term(
                    &[
                        (c.u0_var, 1.0 - c.t_u),
                        (c.u1_var, c.t_u),
                        (c.l0_var, -(1.0 - c.t_l)),
                        (c.l1_var, -c.t_l),
                    ],
                    target_clr,
                    penalty_weight,
                );
                if lower_yields(graph, c) {
                    mat.add_quadratic_term(&[(c.u0_var, 1.0)], dem_heights[c.u0_var], ground_anchor_w);
                    mat.add_quadratic_term(&[(c.u1_var, 1.0)], dem_heights[c.u1_var], ground_anchor_w);
                } else {
                    mat.add_quadratic_term(&[(c.l0_var, 1.0)], dem_heights[c.l0_var], ground_anchor_w);
                    mat.add_quadratic_term(&[(c.l1_var, 1.0)], dem_heights[c.l1_var], ground_anchor_w);
                }
            }

            mat
        };

        // 4. Active-set Conjugate Gradient loop
        let mut y = dem_heights.clone();
        // Ordered: the matrix adds floats crossing by crossing, and a random order changed the last
        // bits of every height from one build to the next.
        let mut active_crossings: BTreeSet<usize> = BTreeSet::new();
        let mut total_cg_iters = 0usize;
        let mut final_res = 0.0;

        let max_passes = if crossings.is_empty() { 1 } else { 8 };
        for pass in 0..max_passes {
            // 4^pass, exact: an integer power is not left to the runtime's `pow`.
            let penalty_w = 5000.0 * (1u64 << (2 * pass)) as f64;
            let mat = build_matrix(&active_crossings, penalty_w);
            let (iters, res) = self.conjugate_gradient_solve(&mat, &mut y)?;
            total_cg_iters += iters;
            final_res = res;

            let mut newly_violated = false;
            for (idx, c) in crossings.iter().enumerate() {
                let y_u = (1.0 - c.t_u) * y[c.u0_var] + c.t_u * y[c.u1_var];
                let y_l = (1.0 - c.t_l) * y[c.l0_var] + c.t_l * y[c.l1_var];
                if y_u - y_l < c.required_clearance_m {
                    if active_crossings.insert(idx) {
                        newly_violated = true;
                    } else if pass + 1 < max_passes {
                        // Already active; escalating penalty in next pass will tighten clearance.
                        newly_violated = true;
                    }
                }
            }
            if !newly_violated {
                break;
            }
        }

        // Post-CG 3-pass Gaussian smoothing + grade-limiting (|dy/ds| <= 0.10) along non-bridge edges
        // and degree-2 junctions while preserving active bridge/tunnel clearances.
        let mut crossing_pinned: HashSet<usize> = HashSet::new();
        for &c_idx in &active_crossings {
            let c = &crossings[c_idx];
            crossing_pinned.insert(c.u0_var);
            crossing_pinned.insert(c.u1_var);
            crossing_pinned.insert(c.l0_var);
            crossing_pinned.insert(c.l1_var);
        }

        // The road that runs straight through each junction node. A country road is cut into
        // edges at every track that meets it; its node is still a point of the road's profile, so
        // it is smoothed and its vertical curve limited like any interior vertex. Left pinned, it
        // was a crest every few hundred metres.
        let through = through_nodes(
            graph,
            &node_to_var,
            &edge_vars,
            &var_coords,
            &crossing_pinned,
            |e| self.tuning(e),
        );

        // Suavizado gaussiano del interior: solo en las vías a las que su clase se lo permite.
        // Una calle de pueblo no se suaviza: sus repechos de cinco a diez metros son la calle.
        for _ in 0..3 {
            let prev_y = y.clone();
            for (e_idx, vars) in edge_vars.iter().enumerate() {
                let edge = &graph.edges[e_idx];
                if edge.bridge
                    || edge.layer > 0
                    || vars.len() < 3
                    || self.tuning(edge).smoothing_passes == 0
                {
                    continue;
                }
                for k in 1..(vars.len() - 1) {
                    let v = vars[k];
                    if crossing_pinned.contains(&v) {
                        continue;
                    }
                    y[v] = 0.25 * prev_y[vars[k - 1]] + 0.50 * prev_y[v] + 0.25 * prev_y[vars[k + 1]];
                }
            }
            for t in &through {
                if t.smooth {
                    y[t.mid] = 0.25 * prev_y[t.a] + 0.50 * prev_y[t.mid] + 0.25 * prev_y[t.b];
                }
            }
        }

        for _ in 0..3 {
            for (e_idx, vars) in edge_vars.iter().enumerate() {
                let edge = &graph.edges[e_idx];
                if edge.bridge || edge.layer > 0 || vars.len() < 3 {
                    continue;
                }
                let max_grade = self.tuning(edge).max_grade;
                for k in 1..(vars.len() - 1) {
                    let v_prev = vars[k - 1];
                    let v = vars[k];
                    if crossing_pinned.contains(&v) {
                        continue;
                    }
                    let d = var_coords[v].dist(var_coords[v_prev]).max(0.5);
                    let max_step = max_grade * d;
                    y[v] = y[v].clamp(y[v_prev] - max_step, y[v_prev] + max_step);
                }
                for k in (1..(vars.len() - 1)).rev() {
                    let v = vars[k];
                    let v_next = vars[k + 1];
                    if crossing_pinned.contains(&v) {
                        continue;
                    }
                    let d = var_coords[v].dist(var_coords[v_next]).max(0.5);
                    let max_step = max_grade * d;
                    y[v] = y[v].clamp(y[v_next] - max_step, y[v_next] + max_step);
                }
            }
        }

        // Acuerdos verticales: la rasante no puede cambiar de pendiente de golpe. Se limita la
        // curvatura de cada borde (interior, nunca los extremos ni los puntos de un cruce, que
        // están clavados) al parámetro Kv mínimo.
        for _ in 0..4 {
            for t in &through {
                let max_sag = 0.5 * t.span_m * t.span_m / t.kv_m;
                let mid = 0.5 * (y[t.a] + y[t.b]);
                y[t.mid] = y[t.mid].clamp(mid - max_sag, mid + max_sag);
            }
            for (e_idx, vars) in edge_vars.iter().enumerate() {
                let edge = &graph.edges[e_idx];
                if edge.bridge || edge.layer > 0 || vars.len() < 3 {
                    continue;
                }
                let mut ys: Vec<f64> = vars.iter().map(|&v| y[v]).collect();
                let spacings: Vec<f64> = vars
                    .windows(2)
                    .map(|w| var_coords[w[0]].dist(var_coords[w[1]]).max(0.5))
                    .collect();
                let kv_m = self.tuning(edge).min_vertical_curve_kv_m;
                let pinned: Vec<bool> = vars
                    .iter()
                    .map(|v| crossing_pinned.contains(v))
                    .collect();
                limit_vertical_curvature(
                    &mut ys,
                    &spacings,
                    kv_m,
                    &pinned,
                    VERTICAL_CURVE_PASSES,
                    None,
                );
                for (&v, h) in vars.iter().zip(ys) {
                    y[v] = h;
                }
            }
        }

        // El despeje que falte se gana subiendo, y una subida se conduce: el escalón que pide el
        // cruce se reparte por la red como una rampa a la pendiente máxima, no como un pico de
        // dos vértices en mitad del tablero.
        let mut seeds: Vec<(usize, f64)> = Vec::new();
        let mut drops: Vec<(usize, f64)> = Vec::new();
        for c in &crossings {
            let y_u = (1.0 - c.t_u) * y[c.u0_var] + c.t_u * y[c.u1_var];
            let y_l = (1.0 - c.t_l) * y[c.l0_var] + c.t_l * y[c.l1_var];
            let required = c.required_clearance_m;
            if y_u - y_l >= required {
                continue;
            }
            let deficit = (required + 0.02) - (y_u - y_l);
            let lower_edge = &graph.edges[c.lower_edge_idx];
            if lower_edge.tunnel || lower_edge.layer < 0 {
                y[c.l0_var] -= deficit;
                y[c.l1_var] -= deficit;
            } else if lower_yields(graph, c) {
                drops.push((c.l0_var, deficit * (1.0 - c.t_l)));
                drops.push((c.l1_var, deficit * c.t_l));
            } else {
                seeds.push((c.u0_var, deficit * (1.0 - c.t_u)));
                seeds.push((c.u1_var, deficit * c.t_u));
            }
        }
        if !seeds.is_empty() {
            spread_lift(&seeds, &edge_vars, &var_coords, &mut y, self.config.bridge_ramp_grade);
        }
        if !drops.is_empty() {
            // The path goes down to pass under in a ramp, along paths only: a street it joins
            // keeps its level.
            let path_vars: Vec<Vec<usize>> = edge_vars
                .iter()
                .enumerate()
                .filter(|(e, _)| !graph.edges[*e].kind.is_drivable())
                .map(|(_, vars)| vars.clone())
                .collect();
            let on_road: HashSet<usize> = edge_vars
                .iter()
                .enumerate()
                .filter(|(e, _)| graph.edges[*e].kind.is_drivable())
                .flat_map(|(_, vars)| vars.iter().copied())
                .collect();
            let mut drop = vec![0.0; y.len()];
            spread_lift(&drops, &path_vars, &var_coords, &mut drop, self.config.bridge_ramp_grade);
            for (v, d) in drop.iter().enumerate() {
                if !on_road.contains(&v) {
                    y[v] -= d;
                }
            }
        }

        // 5. Assemble outputs with 6-pass interior edge smoothing + <=0.095 grade clamp
        // keeping every edge's start/end strictly pinned to node_elevations.
        let mut node_elevations = BTreeMap::new();
        for (&nid, &var_idx) in &node_to_var {
            node_elevations.insert(nid, y[var_idx]);
        }

        let mut edge_points: Vec<Vec<Point3>> = edge_vars
            .iter()
            .map(|vars| {
                vars.iter()
                    .map(|&v| Point3::new(var_coords[v].x, y[v], var_coords[v].z))
                    .collect()
            })
            .collect();

        for (e_idx, pts) in edge_points.iter_mut().enumerate() {
            let edge = &graph.edges[e_idx];
            let tuning = self.tuning(edge);
            let max_road_grade = tuning.max_grade;
            if let Some(&y0) = node_elevations.get(&edge.from_node) {
                if let Some(first) = pts.first_mut() {
                    first.y = y0;
                }
            }
            if let Some(&y1) = node_elevations.get(&edge.to_node) {
                if let Some(last) = pts.last_mut() {
                    last.y = y1;
                }
            }
            let len = pts.len();
            if len < 3 {
                continue;
            }
            let vars = &edge_vars[e_idx];
            for _pass in 0..(tuning.smoothing_passes * 2) {
                let prev: Vec<f64> = pts.iter().map(|p| p.y).collect();
                for k in 1..(len - 1) {
                    if crossing_pinned.contains(&vars[k]) {
                        continue;
                    }
                    pts[k].y = 0.25 * prev[k - 1] + 0.50 * prev[k] + 0.25 * prev[k + 1];
                }
                for k in 1..(len - 1) {
                    if crossing_pinned.contains(&vars[k]) {
                        continue;
                    }
                    let d = pts[k].xz().dist(pts[k - 1].xz()).max(0.5);
                    let max_step = max_road_grade * d;
                    pts[k].y = pts[k].y.clamp(pts[k - 1].y - max_step, pts[k - 1].y + max_step);
                }
                for k in (1..(len - 1)).rev() {
                    if crossing_pinned.contains(&vars[k]) {
                        continue;
                    }
                    let d = pts[k].xz().dist(pts[k + 1].xz()).max(0.5);
                    let max_step = max_road_grade * d;
                    pts[k].y = pts[k].y.clamp(pts[k + 1].y - max_step, pts[k + 1].y + max_step);
                }
            }
            let mut ys: Vec<f64> = pts.iter().map(|p| p.y).collect();
            let spacings: Vec<f64> = pts
                .windows(2)
                .map(|w| w[0].xz().dist(w[1].xz()).max(0.5))
                .collect();
            limit_vertical_curvature(
                &mut ys,
                &spacings,
                tuning.min_vertical_curve_kv_m,
                &pinned_interior(vars, &crossing_pinned),
                VERTICAL_CURVE_PASSES,
                None,
            );
            for (p, h) in pts.iter_mut().zip(ys) {
                p.y = h;
            }
        }

        let crossing_infos = crossings
            .iter()
            .map(|c| {
                let upper_y = (1.0 - c.t_u) * y[c.u0_var] + c.t_u * y[c.u1_var];
                let lower_y = (1.0 - c.t_l) * y[c.l0_var] + c.t_l * y[c.l1_var];
                BridgeCrossingInfo {
                    upper_edge_idx: c.upper_edge_idx,
                    lower_edge_idx: c.lower_edge_idx,
                    pos: c.pos,
                    upper_y,
                    lower_y,
                    clearance_m: upper_y - lower_y,
                }
            })
            .collect();

        Ok(ElevationSolution {
            node_elevations,
            edge_points,
            crossings: crossing_infos,
            cg_iterations: total_cg_iters,
            max_residual: final_res,
            graded: Default::default(),
        })
    }

    /// DEM height of every variable after averaging the terrain along the road.
    ///
    /// A variable shared by two edges (a junction node) gets the mean of the two windows, so the
    /// node keeps sitting on the ground its roads see and no edge pulls it its own way.
    ///
    /// Where a creek crosses the road on a culvert the smoothed terrain is replaced by the
    /// straight line between the two ends of the structure: the rasante rides the embankment and
    /// never drops into the channel.
    fn dem_targets(
        &self,
        graph: &RoadGraph,
        edge_vars: &[Vec<usize>],
        var_coords: &[Point2],
        terrain: &dyn TerrainSampler,
        culverts: &[Culvert],
    ) -> Vec<f64> {
        let mut sum = vec![0.0; var_coords.len()];
        let mut count = vec![0.0; var_coords.len()];
        let cell_m = terrain.cell_size_m().unwrap_or(0.0);
        for (e_idx, vars) in edge_vars.iter().enumerate() {
            let coords: Vec<Point2> = vars.iter().map(|&v| var_coords[v]).collect();
            let tuning = self.tuning(&graph.edges[e_idx]);
            let window = relief_filter_half_window_m(tuning.dem_filter_half_window_m, cell_m);
            let median = tuning.dem_median_half_vertices;
            let mut filtered = filtered_dem_along(terrain, &coords, window);
            if median > 0 {
                median_filter(&mut filtered, median);
            }
            // Un tablero no va sobre un terraplén: la vaguada que salva es justo el dato que
            // dice si el puente es elevado o va a nivel, así que aquí no se rellena.
            let elevated = graph.edges[e_idx].bridge || graph.edges[e_idx].layer > 0;
            if !elevated {
                iron_culverts(&mut filtered, &coords, culverts);
            }
            for (&v, h) in vars.iter().zip(filtered) {
                sum[v] += h;
                count[v] += 1.0;
            }
        }
        var_coords
            .iter()
            .enumerate()
            .map(|(v, p)| {
                if count[v] > 0.0 {
                    sum[v] / count[v]
                } else {
                    terrain.sample_height(p.x, p.z)
                }
            })
            .collect()
    }

    /// Vertices of a bridge that is not elevated: the span crosses a hollow shallower than
    /// [`ElevationSolverConfig::level_bridge_sag_m`], so the deck is the street at its own level
    /// and keeps the relief instead of arching over a channel it does not need to clear.
    #[allow(clippy::too_many_arguments)]
    fn level_bridge_vars(
        &self,
        graph: &RoadGraph,
        edge_vars: &[Vec<usize>],
        var_coords: &[Point2],
        dem_heights: &[f64],
        crossings: &[CrossingConstraint],
    ) -> Vec<bool> {
        let mut level = vec![false; var_coords.len()];
        let mut over_another_road = vec![false; graph.edges.len()];
        for crossing in crossings {
            over_another_road[crossing.upper_edge_idx] = true;
        }
        for (e_idx, vars) in edge_vars.iter().enumerate() {
            let edge = &graph.edges[e_idx];
            if !(edge.bridge || edge.layer > 0) || vars.len() < 2 || over_another_road[e_idx] {
                continue;
            }
            let first = dem_heights[vars[0]];
            let last = dem_heights[*vars.last().unwrap()];
            let end = vars.len() - 1;
            let mut sag = f64::NEG_INFINITY;
            for (k, &v) in vars.iter().enumerate() {
                let t = k as f64 / end as f64;
                let chord = first + (last - first) * t;
                sag = sag.max(chord - dem_heights[v]);
            }
            if sag <= self.config.level_bridge_sag_m {
                for &v in vars {
                    level[v] = true;
                }
            }
        }
        level
    }

    fn detect_crossings(
        &self,
        graph: &RoadGraph,
        edge_vars: &[Vec<usize>],
        var_coords: &[Point2],
    ) -> Vec<CrossingConstraint> {
        let mut result = Vec::new();
        for i in 0..graph.edges.len() {
            for j in (i + 1)..graph.edges.len() {
                let ei = &graph.edges[i];
                let ej = &graph.edges[j];

                // Determine if one edge crosses OVER the other
                let (upper_idx, lower_idx) = if ei.layer > ej.layer
                    || (ei.bridge && !ej.bridge && ei.layer == ej.layer)
                {
                    (i, j)
                } else if ej.layer > ei.layer || (ej.bridge && !ei.bridge && ej.layer == ei.layer)
                {
                    (j, i)
                } else {
                    continue;
                };

                let u_vars = &edge_vars[upper_idx];
                let l_vars = &edge_vars[lower_idx];

                for u_seg in u_vars.windows(2) {
                    let a1 = var_coords[u_seg[0]];
                    let a2 = var_coords[u_seg[1]];
                    for l_seg in l_vars.windows(2) {
                        if u_seg[0] == l_seg[0]
                            || u_seg[0] == l_seg[1]
                            || u_seg[1] == l_seg[0]
                            || u_seg[1] == l_seg[1]
                        {
                            continue;
                        }
                        let b1 = var_coords[l_seg[0]];
                        let b2 = var_coords[l_seg[1]];
                        if let Some((t_u, t_l, pos)) = segment_crossing_2d(a1, a2, b1, b2) {
                            let duplicate = result.iter().any(|existing: &CrossingConstraint| {
                                existing.upper_edge_idx == upper_idx
                                    && existing.lower_edge_idx == lower_idx
                                    && existing.pos.dist(pos) < 0.25
                            });
                            if !duplicate {
                                result.push(CrossingConstraint {
                                    upper_edge_idx: upper_idx,
                                    lower_edge_idx: lower_idx,
                                    pos,
                                    u0_var: u_seg[0],
                                    u1_var: u_seg[1],
                                    t_u,
                                    l0_var: l_seg[0],
                                    l1_var: l_seg[1],
                                    t_l,
                                    required_clearance_m: self.clearance_over(&graph.edges[lower_idx]),
                                });
                            }
                        }
                    }
                }
            }
        }
        result
    }

    /// Headroom a road passing under a bridge has to keep above it: the full clearance for a
    /// carriageway, a walking arch over a footway or a path.
    fn clearance_over(&self, lower: &crate::graph::RoadEdge) -> f64 {
        if lower.kind.is_drivable() {
            self.config.min_bridge_clearance_m
        } else {
            self.config.footway_clearance_m
        }
    }

    fn conjugate_gradient_solve(
        &self,
        mat: &SparseSpdMatrix,
        x: &mut [f64],
    ) -> Result<(usize, f64), SolverError> {
        let n = mat.n;
        let m_inv = mat.diag_inv();
        let mut ax = vec![0.0; n];
        mat.mul_vec(x, &mut ax);

        let mut r = vec![0.0; n];
        let mut z = vec![0.0; n];
        let mut p = vec![0.0; n];
        for i in 0..n {
            r[i] = mat.rhs[i] - ax[i];
            z[i] = m_inv[i] * r[i];
            p[i] = z[i];
        }

        let mut rz: f64 = r.iter().zip(z.iter()).map(|(a, b)| a * b).sum();
        let b_norm = mat.rhs.iter().map(|v| v * v).sum::<f64>().sqrt().max(1.0);
        let tol = self.config.cg_tolerance * b_norm;

        let mut ap = vec![0.0; n];
        let mut iters = 0usize;
        let mut r_norm = r.iter().map(|v| v * v).sum::<f64>().sqrt();

        while iters < self.config.max_cg_iterations && r_norm > tol {
            mat.mul_vec(&p, &mut ap);
            let pap: f64 = p.iter().zip(ap.iter()).map(|(a, b)| a * b).sum();
            if pap.abs() < 1e-18 {
                break;
            }
            let alpha = rz / pap;
            for i in 0..n {
                x[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
                z[i] = m_inv[i] * r[i];
            }

            let rz_new: f64 = r.iter().zip(z.iter()).map(|(a, b)| a * b).sum();
            let beta = rz_new / rz.max(1e-30);
            for i in 0..n {
                p[i] = z[i] + beta * p[i];
            }
            rz = rz_new;
            r_norm = r.iter().map(|v| v * v).sum::<f64>().sqrt();
            iters += 1;
        }

        if !x.iter().all(|v| v.is_finite()) {
            return Err(SolverError::SolverDidNotConverge(
                "Non-finite values encountered during CG solve".into(),
            ));
        }

        Ok((iters, r_norm))
    }
}

/// Spacing, in metres, of the terrain samples taken inside the DEM averaging window.
const DEM_FILTER_STEP_M: f64 = 1.0;

/// Cell, in metres, of a relief model fine enough for the profile to follow it: a national LiDAR
/// MDT at five metres, an aerial-derived model at one or two. At this size one cell is a detail of
/// the ground the road is built on, and the window of each class of road decides alone.
const DEM_FINE_CELL_M: f64 = 5.0;

/// Cell, in metres, of the global relief (Terrarium / Copernicus GLO-30). One cell of it is the
/// mean of a whole bend of a hillside, so a profile that reads it vertex by vertex inherits a step
/// every thirty metres; this is the resolution the coarse window below is written for.
const DEM_COARSE_CELL_M: f64 = 30.0;

/// Length of the averaging window of a coarse relief, in cells of that relief.
///
/// The kernel is a mean along the road, so a straight grade comes out untouched whatever the
/// window; what the window removes is the detail shorter than about twice its half-width, which is
/// exactly the cell-to-cell saw of a coarse model. One cell (30 m of half-window on the global
/// relief, 60 m of road) is the width of one of its cells on each side: enough to stop the profile
/// copying the cells, and short enough to keep a crest of forty metres, a hairpin or a real
/// gradient change, which are all longer than that.
const DEM_COARSE_FILTER_CELLS: f64 = 1.0;

/// Half-window, in metres, the DEM is averaged over along a road, with the relief it is read from.
///
/// A fine model is taken at the window its class of road asks for; a coarse one widens it to one
/// of its own cells, because the road cannot be smoother than the ground it is drawn on.
fn relief_filter_half_window_m(asked_m: f64, cell_m: f64) -> f64 {
    if !(cell_m > DEM_FINE_CELL_M) {
        return asked_m;
    }
    asked_m.max(DEM_COARSE_FILTER_CELLS * cell_m)
}

/// Cumulative 2D distance along `coords`.
fn cumulative_distance(coords: &[Point2]) -> Vec<f64> {
    let mut out = Vec::with_capacity(coords.len());
    let mut acc = 0.0;
    out.push(0.0);
    for w in coords.windows(2) {
        acc += w[0].dist(w[1]);
        out.push(acc);
    }
    out
}

/// Point at arc length `s` along `coords`, clamped to its ends.
fn point_at_distance(coords: &[Point2], cumulative: &[f64], s: f64) -> Option<Point2> {
    let last = *cumulative.last()?;
    if coords.len() < 2 {
        return coords.first().copied();
    }
    if s <= 0.0 {
        return coords.first().copied();
    }
    if s >= last {
        return coords.last().copied();
    }
    let i = cumulative.partition_point(|&d| d <= s).saturating_sub(1);
    let i = i.min(coords.len() - 2);
    let span = (cumulative[i + 1] - cumulative[i]).max(1e-9);
    let t = ((s - cumulative[i]) / span).clamp(0.0, 1.0);
    Some(coords[i].lerp(coords[i + 1], t))
}

/// Terrain height under every vertex of `coords`, averaged along the road with a triangular
/// window of half-width `half_window_m`.
///
/// The kernel is a triangle rather than a box: it fades the cut instead of leaving a ring, and
/// its mean over a straight slope is the slope itself, so the grades survive untouched.
fn filtered_dem_along(
    terrain: &dyn TerrainSampler,
    coords: &[Point2],
    half_window_m: f64,
) -> Vec<f64> {
    if coords.is_empty() {
        return Vec::new();
    }
    if half_window_m <= 0.0 || coords.len() < 3 {
        return coords
            .iter()
            .map(|p| terrain.sample_height(p.x, p.z))
            .collect();
    }
    let window = half_window_m.max(DEM_FILTER_STEP_M);
    let samples = ((2.0 * window) / DEM_FILTER_STEP_M).ceil() as usize + 1;
    // The window of an end vertex hangs off the polyline. Extending the axis along its own
    // bearing keeps the window two-sided, so the end of an edge is not left the mean of one
    // slope only, which on a 5 % grade would sit 27 cm high next to a junction.
    let reach = window + DEM_FILTER_STEP_M;
    let mut extended = Vec::with_capacity(coords.len() + 2);
    let back = (coords[0] - coords[1]).normalized();
    extended.push(Point2::new(coords[0].x + back.x * reach, coords[0].z + back.z * reach));
    extended.extend_from_slice(coords);
    let tail = coords.len() - 1;
    let forward = (coords[tail] - coords[tail - 1]).normalized();
    extended.push(Point2::new(
        coords[tail].x + forward.x * reach,
        coords[tail].z + forward.z * reach,
    ));
    let cumulative = cumulative_distance(&extended);
    let filtered: Vec<f64> = extended
        .iter()
        .zip(cumulative.iter())
        .map(|(p, &s)| {
            let mut weighted = 0.0;
            let mut weight = 0.0;
            for k in 0..=samples {
                let offset = -window + 2.0 * window * k as f64 / samples as f64;
                let q = point_at_distance(&extended, &cumulative, s + offset).unwrap_or(*p);
                let w = 1.0 - (offset.abs() / (window + DEM_FILTER_STEP_M)).min(1.0);
                weighted += w * terrain.sample_height(q.x, q.z);
                weight += w;
            }
            if weight > 1e-9 {
                weighted / weight
            } else {
                terrain.sample_height(p.x, p.z)
            }
        })
        .collect();
    filtered[1..=coords.len()].to_vec()
}

/// Replaces every sample by the median of its `half` neighbours on each side.
///
/// A single MDT cell that falls a metre below the street is a pothole; a ramp that lasts longer
/// than the window survives, because its middle is the ramp.
fn median_filter(values: &mut [f64], half: usize) {
    if half == 0 || values.len() < 3 {
        return;
    }
    let original = values.to_vec();
    for (i, value) in values.iter_mut().enumerate() {
        let lo = i.saturating_sub(half);
        let hi = (i + half + 1).min(original.len());
        let mut window: Vec<f64> = original[lo..hi].to_vec();
        window.sort_by(|a, b| a.total_cmp(b));
        *value = window[window.len() / 2];
    }
}

/// Value of `targets` at arc length `s`, linearly interpolated between the two vertices.
fn target_at(targets: &[f64], cumulative: &[f64], s: f64) -> f64 {
    let i = cumulative
        .partition_point(|&d| d <= s)
        .saturating_sub(1)
        .min(targets.len().saturating_sub(2));
    let span = (cumulative[i + 1] - cumulative[i]).max(1e-9);
    let t = ((s - cumulative[i]) / span).clamp(0.0, 1.0);
    targets[i] + (targets[i + 1] - targets[i]) * t
}

/// How far from a culvert the solver looks for the end of the hollow it fills, in metres.
///
/// A 6 m deep ravine with 25 m banks is a 50 m wide fill, so the pipe itself (a dozen metres) is
/// not enough to find the ground the embankment rests on.
const CULVERT_FILL_SEARCH_M: f64 = 40.0;

/// Deviation from the chord, in metres, below which the ground counts as already outside the
/// hollow: shorter bumps are not a creek valley and are left to the DEM filter.
const CULVERT_FILL_TOLERANCE_M: f64 = 0.15;

/// Drops interior vertices closer than `min_spacing_m` to the last one kept; the ends stay.
///
/// The smoothing passes and the vertical-curve cap work vertex by vertex, so their reach in
/// metres shrinks where vertices bunch up. A rounded curve comes with a point every 2.5 m: its
/// profile kept the DEM noise that the straights on either side lost, and the crests that throw
/// a car doubled on a curvy road. The chord left between kept vertices is a few centimetres off
/// the arc, and the surface plan interpolates the heights along the edge anyway.
fn thin_vertices(pts: &mut Vec<Point2>, min_spacing_m: f64) {
    if pts.len() < 3 || min_spacing_m <= 0.0 {
        return;
    }
    let last = *pts.last().unwrap();
    let mut out: Vec<Point2> = vec![pts[0]];
    for &p in &pts[1..pts.len() - 1] {
        if out.last().unwrap().dist(p) >= min_spacing_m && p.dist(last) >= 0.5 * min_spacing_m {
            out.push(p);
        }
    }
    out.push(last);
    *pts = out;
}

/// Whether the way under a crossing is the one that gives way when the clearance is short: a
/// tunnel, or a footway or path under a road. A road is never lifted to give a walker headroom;
/// the path goes down to pass under it.
fn lower_yields(graph: &RoadGraph, c: &CrossingConstraint) -> bool {
    let lower = &graph.edges[c.lower_edge_idx];
    let upper = &graph.edges[c.upper_edge_idx];
    lower.tunnel || lower.layer < 0 || (!lower.kind.is_drivable() && upper.kind.is_drivable())
}

/// How far past each end of a bridge the banks of the hollow it spans are looked for, in metres.
///
/// A creek valley is often several times wider than the span: a 27 m bridge on a main road sat
/// in a 120 m wide hollow, and both its ends were already 2.5 m down the slope.
const BRIDGE_BANK_SEARCH_M: f64 = 80.0;

/// Fills the hollow under every bridge that does not pass over another road: the road rides the
/// chord between the two banks, as it does over a culvert, instead of diving into the valley and
/// climbing out of it.
///
/// The bridge cuts the road into three edges (approach, deck, approach), so the ironing runs on
/// the road through the bridge: at each node the straightest drivable edge is followed, up to
/// [`BRIDGE_BANK_SEARCH_M`] past each end.
fn iron_bridge_hollows(
    graph: &RoadGraph,
    node_to_var: &HashMap<u64, usize>,
    edge_vars: &[Vec<usize>],
    var_coords: &[Point2],
    crossings: &[CrossingConstraint],
    targets: &mut [f64],
) {
    let over_road: HashSet<usize> = crossings.iter().map(|c| c.upper_edge_idx).collect();
    for (e_idx, edge) in graph.edges.iter().enumerate() {
        let vars = &edge_vars[e_idx];
        if !(edge.bridge || edge.layer > 0)
            || edge.tunnel
            || !edge.kind.is_drivable()
            || over_road.contains(&e_idx)
            || vars.len() < 2
        {
            continue;
        }
        let walk = |node: u64| {
            walk_straight(graph, node_to_var, edge_vars, var_coords, e_idx, node, BRIDGE_BANK_SEARCH_M)
        };
        let (back, ahead) = (walk(edge.from_node), walk(edge.to_node));
        if back.is_empty() || ahead.is_empty() {
            continue;
        }
        let mut chain: Vec<usize> = back.iter().rev().copied().collect();
        chain.extend(vars.iter().copied());
        chain.extend(ahead.iter().copied());
        chain.dedup();
        let coords: Vec<Point2> = chain.iter().map(|&v| var_coords[v]).collect();
        let span: f64 = vars.windows(2).map(|w| var_coords[w[0]].dist(var_coords[w[1]])).sum();
        // The deck's midpoint along its own polyline.
        let mut left = span * 0.5;
        let mut mid = var_coords[vars[0]];
        for w in vars.windows(2) {
            let d = var_coords[w[0]].dist(var_coords[w[1]]);
            if d >= left && d > 0.0 {
                mid = var_coords[w[0]].lerp(var_coords[w[1]], left / d);
                break;
            }
            left -= d;
        }
        let mut local: Vec<f64> = chain.iter().map(|&v| targets[v]).collect();
        let structure = Culvert { pos: mid, half_span_m: span * 0.5 + 1.0 };
        iron_hollow(&mut local, &coords, &structure, span * 0.5 + BRIDGE_BANK_SEARCH_M);
        for (&v, h) in chain.iter().zip(local) {
            targets[v] = h;
        }
    }
}

/// Variables of the road that leaves `node` away from edge `from_edge`, following the straightest
/// drivable, non-tunnel edge at every node, until `max_m` metres are covered. The node itself is
/// not included.
fn walk_straight(
    graph: &RoadGraph,
    node_to_var: &HashMap<u64, usize>,
    edge_vars: &[Vec<usize>],
    var_coords: &[Point2],
    from_edge: usize,
    node: u64,
    max_m: f64,
) -> Vec<usize> {
    let mut out = Vec::new();
    let Some(&start) = node_to_var.get(&node) else {
        return out;
    };
    let (mut edge, mut node, mut at) = (from_edge, node, start);
    let mut covered = 0.0;
    for _ in 0..64 {
        // Bearing of the road arriving at the node.
        let vars = &edge_vars[edge];
        if vars.len() < 2 {
            break;
        }
        let prev = if vars[0] == at { vars[1] } else { vars[vars.len() - 2] };
        let dir_in = var_coords[at].sub(var_coords[prev]).normalized();
        let Some(adj) = graph.adjacency.get(&node) else {
            break;
        };
        let mut best: Option<(f64, usize, bool, u64)> = None;
        for a in adj {
            let e = &graph.edges[a.edge_idx];
            let ev = &edge_vars[a.edge_idx];
            if a.edge_idx == edge || e.tunnel || !e.kind.is_drivable() || ev.len() < 2 {
                continue;
            }
            let next = if a.forward { ev[1] } else { ev[ev.len() - 2] };
            let straight = dir_in.dot(var_coords[next].sub(var_coords[at]).normalized());
            if straight > 0.55 && best.is_none_or(|b| straight > b.0) {
                best = Some((straight, a.edge_idx, a.forward, a.to_node));
            }
        }
        let Some((_, e, forward, to)) = best else {
            break;
        };
        let mut next_vars = edge_vars[e].clone();
        if !forward {
            next_vars.reverse();
        }
        for w in next_vars.windows(2) {
            covered += var_coords[w[0]].dist(var_coords[w[1]]);
            out.push(w[1]);
            if covered >= max_m {
                return out;
            }
        }
        edge = e;
        node = to;
        at = *next_vars.last().unwrap_or(&at);
    }
    out
}

/// Replaces the smoothed terrain over a culvert by the straight line between the two banks of the
/// hollow it crosses: the road rides the embankment over the channel, it does not dip into it.
fn iron_culverts(targets: &mut [f64], coords: &[Point2], culverts: &[Culvert]) {
    for culvert in culverts {
        iron_hollow(targets, coords, culvert, CULVERT_FILL_SEARCH_M);
    }
}

/// Replaces the terrain under `culvert` (a pipe or a bridge span) by the chord between the two
/// banks of the hollow it crosses, looking for the banks up to `search_m` from its centre.
fn iron_hollow(targets: &mut [f64], coords: &[Point2], culvert: &Culvert, search_m: f64) {
    if coords.len() < 3 || targets.len() != coords.len() {
        return;
    }
    let cumulative = cumulative_distance(coords);
    let last = *cumulative.last().unwrap_or(&0.0);
    {
        let mut nearest = f64::INFINITY;
        let mut s_centre = 0.0;
        for (i, w) in coords.windows(2).enumerate() {
            let ab = w[1] - w[0];
            let len_sq = ab.x * ab.x + ab.z * ab.z;
            let t = if len_sq > 1e-12 {
                (((culvert.pos.x - w[0].x) * ab.x + (culvert.pos.z - w[0].z) * ab.z) / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let proj = w[0].lerp(w[1], t);
            let d = proj.dist(culvert.pos);
            if d < nearest {
                nearest = d;
                s_centre = cumulative[i] + (cumulative[i + 1] - cumulative[i]) * t;
            }
        }
        if nearest > culvert.half_span_m {
            return;
        }
        // The rasante over the fill is the chord between the two banks: everything the hollow
        // takes out of the terrain is put back, and the road keeps its grade across it.
        let reach_lo = (s_centre - search_m).max(0.0);
        let reach_hi = (s_centre + search_m).min(last);
        if reach_hi - reach_lo < 2.0 * culvert.half_span_m {
            return;
        }
        let (y_lo, y_hi) = (
            target_at(targets, &cumulative, reach_lo),
            target_at(targets, &cumulative, reach_hi),
        );
        let chord = |s: f64| y_lo + (y_hi - y_lo) * (s - reach_lo) / (reach_hi - reach_lo);
        // Walk out from the pipe until the ground is back on the chord: that is the bank.
        let mut lo = (s_centre - culvert.half_span_m).max(reach_lo);
        let mut hi = (s_centre + culvert.half_span_m).min(reach_hi);
        let mut s = lo;
        while s > reach_lo {
            if (target_at(targets, &cumulative, s) - chord(s)).abs() <= CULVERT_FILL_TOLERANCE_M {
                break;
            }
            lo = s;
            s -= 1.0;
        }
        let mut s = hi;
        while s < reach_hi {
            if (target_at(targets, &cumulative, s) - chord(s)).abs() <= CULVERT_FILL_TOLERANCE_M {
                break;
            }
            hi = s;
            s += 1.0;
        }
        for (k, &s) in cumulative.iter().enumerate() {
            if s > lo && s < hi {
                targets[k] = chord(s);
            }
        }
    }
}

/// Reparte una subida puntual sobre la red como una rampa de pendiente máxima.
///
/// Subir de golpe los dos vértices de un cruce deja un pico que no se puede conducir. El
/// gálibo, en cambio, se gana llegando al tablero en rampa: la subida se propaga por los bordes
/// que comparten nodo perdiendo `max_grade` metros por cada metro recorrido, y manda la semilla
/// que deje el vértice más alto. Los extremos no se fijan aquí: la pasada de acuerdos verticales
/// y el límite de pendiente que vienen detrás siguen afinando el resultado.
fn spread_lift(
    seeds: &[(usize, f64)],
    edge_vars: &[Vec<usize>],
    var_coords: &[Point2],
    y: &mut [f64],
    max_grade: f64,
) {
    if seeds.is_empty() || max_grade <= 0.0 {
        return;
    }
    let mut lift = vec![0.0_f64; y.len()];
    let mut neighbours: Vec<Vec<usize>> = vec![Vec::new(); y.len()];
    for vars in edge_vars {
        for w in vars.windows(2) {
            if w[0] != w[1] {
                neighbours[w[0]].push(w[1]);
                neighbours[w[1]].push(w[0]);
            }
        }
    }
    let mut heap = std::collections::BinaryHeap::new();
    for &(v, amount) in seeds {
        if amount > lift[v] {
            lift[v] = amount;
            heap.push((ordered(amount), v));
        }
    }
    while let Some((ordered_lift, v)) = heap.pop() {
        if ordered_lift.0 < lift[v] {
            continue;
        }
        for &n in &neighbours[v] {
            let d = var_coords[v].dist(var_coords[n]);
            let candidate = lift[v] - max_grade * d;
            if candidate > lift[n] + 1e-6 {
                lift[n] = candidate;
                heap.push((ordered(candidate), n));
            }
        }
    }
    for (y, l) in y.iter_mut().zip(lift) {
        *y += l;
    }
}

/// `f64` wrapper that orders the way a max-heap needs to.
fn ordered(value: f64) -> OrderedF64 {
    OrderedF64(value)
}

#[derive(PartialEq)]
struct OrderedF64(f64);

impl Eq for OrderedF64 {}

impl PartialOrd for OrderedF64 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrderedF64 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// Marks the vertices a curvature pass cannot move: the two ends of an edge (pinned to their
/// node) and the bridge crossings.
fn pinned_interior(vars: &[usize], crossing_pinned: &HashSet<usize>) -> Vec<bool> {
    let last = vars.len().saturating_sub(1);
    vars.iter()
        .enumerate()
        .map(|(i, v)| i == 0 || i == last || crossing_pinned.contains(v))
        .collect()
}

/// A junction node and the two neighbours along the road that runs straight through it.
struct ThroughNode {
    mid: usize,
    a: usize,
    b: usize,
    /// Mean distance from the node to `a` and `b`: the spacing the curvature uses.
    span_m: f64,
    kv_m: f64,
    smooth: bool,
}

/// The nodes a drivable road crosses straight (bearing change under ~57°), with the straightest
/// pair of edges when more than two meet. Bridges, tunnels and crossing-pinned nodes are left out.
fn through_nodes(
    graph: &RoadGraph,
    node_to_var: &HashMap<u64, usize>,
    edge_vars: &[Vec<usize>],
    var_coords: &[Point2],
    crossing_pinned: &HashSet<usize>,
    tuning: impl Fn(&crate::graph::RoadEdge) -> ProfileTuning,
) -> Vec<ThroughNode> {
    let mut out = Vec::new();
    for (&nid, adj) in &graph.adjacency {
        if adj.len() < 2 {
            continue;
        }
        let Some(&mid) = node_to_var.get(&nid) else {
            continue;
        };
        if crossing_pinned.contains(&mid) {
            continue;
        }
        // Each usable edge: its index, the vertex next to the node and the outward bearing.
        let arms: Vec<(usize, usize, Point2)> = adj
            .iter()
            .filter_map(|a| {
                let edge = &graph.edges[a.edge_idx];
                let vars = &edge_vars[a.edge_idx];
                if edge.bridge
                    || edge.tunnel
                    || edge.layer != 0
                    || !edge.kind.is_drivable()
                    || vars.len() < 2
                {
                    return None;
                }
                let next = if a.forward { vars[1] } else { vars[vars.len() - 2] };
                Some((a.edge_idx, next, var_coords[next].sub(var_coords[mid]).normalized()))
            })
            .collect();
        let mut best: Option<(f64, usize, usize)> = None;
        for i in 0..arms.len() {
            for j in (i + 1)..arms.len() {
                let straight = -arms[i].2.dot(arms[j].2);
                if straight > 0.55 && best.is_none_or(|b| straight > b.0) {
                    best = Some((straight, i, j));
                }
            }
        }
        let Some((_, i, j)) = best else {
            continue;
        };
        let (ta, tb) = (tuning(&graph.edges[arms[i].0]), tuning(&graph.edges[arms[j].0]));
        let (a, b) = (arms[i].1, arms[j].1);
        let span = 0.5 * (var_coords[a].dist(var_coords[mid]) + var_coords[mid].dist(var_coords[b]));
        out.push(ThroughNode {
            mid,
            a,
            b,
            span_m: span.max(0.1),
            kv_m: ta.min_vertical_curve_kv_m.min(tb.min_vertical_curve_kv_m).max(1e-6),
            smooth: ta.smoothing_passes > 0 || tb.smoothing_passes > 0,
        });
    }
    // Deterministic order: the adjacency map iterates in hash order.
    out.sort_by_key(|t| t.mid);
    out
}

/// Passes of the vertical-curve limit on one edge, so the curve may grow across a couple of dozen
/// vertices and no further. An edge is cut at every waypoint and its ends are pinned, so a longer
/// reach buys nothing here; the profile of the whole route gets its own, longer limit.
pub(crate) const VERTICAL_CURVE_PASSES: usize = 24;

/// Caps the vertical curvature of `ys` at `1/kv_m` along a polyline with the given 2D spacings.
///
/// `pinned[i]` keeps a vertex where it is (an edge end shared with another road, a bridge
/// abutment): the cap only bends the interior, which is what the mesh draws. Each pass carries the
/// clamp one vertex further along, so `passes` is how long the vertical curve may grow. An edge
/// solves with [`VERTICAL_CURVE_PASSES`]; the route's drawn profile, whose breaks spread over a
/// hundred metres, asks for hundreds (see `mesh_gen::smooth_route_profile`).
///
/// The vertex is clamped against the **chord** between its two neighbours, not against their mean:
/// the spacing is not the same on both sides (a vertex every 2,5 m in a bend and every 8 m on the
/// straight that follows), and against their mean a straight grade would be bent 20 cm whenever the
/// spacing changes. A parabola of curvature `1/Kv` sits `d1 · d2 / (2 · Kv)` off that chord.
///
/// `fence` keeps the result within `reach` of `ground`: a real road opens a grade break into a
/// vertical curve by cutting and filling, and a break sharp enough to need four metres of it is
/// kept as it is, curve and all, because the road cannot leave the hillside that far.
pub(crate) fn limit_vertical_curvature(
    ys: &mut [f64],
    spacings: &[f64],
    kv_m: f64,
    pinned: &[bool],
    passes: usize,
    fence: Option<(&[f64], f64)>,
) {
    if kv_m <= 0.0 || ys.len() < 3 || spacings.len() + 1 != ys.len() || passes == 0 {
        return;
    }
    let fence = fence.filter(|(ground, reach)| ground.len() == ys.len() && *reach > 0.0);
    for _ in 0..passes {
        let mut worst = 0.0_f64;
        for i in 1..ys.len() - 1 {
            if pinned.get(i).copied().unwrap_or(false) {
                continue;
            }
            let d1 = spacings[i - 1].max(0.1);
            let d2 = spacings[i].max(0.1);
            let chord = ys[i - 1] + (ys[i + 1] - ys[i - 1]) * d1 / (d1 + d2);
            let max_sag = 0.5 * d1 * d2 / kv_m;
            let limited = ys[i].clamp(chord - max_sag, chord + max_sag);
            let limited = match fence {
                Some((ground, reach)) => limited.clamp(ground[i] - reach, ground[i] + reach),
                None => limited,
            };
            worst = worst.max((limited - ys[i]).abs());
            ys[i] = limited;
        }
        if worst < 1e-6 {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dense_vertices_are_thinned_but_the_ends_stay() {
        let mut pts: Vec<Point2> = (0..=40).map(|i| Point2::new(i as f64 * 2.5, 0.0)).collect();
        thin_vertices(&mut pts, 5.0);
        assert_eq!(pts.first(), Some(&Point2::new(0.0, 0.0)));
        assert_eq!(pts.last(), Some(&Point2::new(100.0, 0.0)));
        assert!(pts.windows(2).all(|w| w[0].dist(w[1]) >= 2.5 - 1e-9));
        assert_eq!(pts.len(), 21, "un vértice cada 5 m");
    }

    fn along_x(spacing: f64, count: usize) -> Vec<Point2> {
        (0..=count)
            .map(|i| Point2::new(i as f64 * spacing, 0.0))
            .collect()
    }

    #[test]
    fn a_coarse_relief_widens_the_averaging_window_and_a_fine_one_does_not() {
        // Un MDT de 5 m o mejor se lee con la ventana de cada clase de vía; el relieve global de
        // 30 m, con una de sus propias celdas, que es lo que impide copiarlo celda a celda.
        assert_eq!(relief_filter_half_window_m(2.5, 5.0), 2.5);
        assert_eq!(relief_filter_half_window_m(2.5, DEM_FINE_CELL_M), 2.5);
        assert_eq!(relief_filter_half_window_m(15.0, 12.0), 15.0);
        assert_eq!(
            relief_filter_half_window_m(15.0, DEM_COARSE_CELL_M),
            DEM_COARSE_CELL_M
        );
        assert_eq!(relief_filter_half_window_m(2.5, DEM_COARSE_CELL_M), 30.0);
        // Sin rejilla (una escena sintética) manda la ventana de la clase de vía.
        assert_eq!(relief_filter_half_window_m(15.0, 0.0), 15.0);
    }

    #[test]
    fn the_dem_filter_keeps_a_straight_grade() {
        let terrain = |x: f64, _z: f64| 40.0 + 0.05 * x;
        let coords = along_x(13.0, 100);
        let filtered = filtered_dem_along(&terrain, &coords, 15.0);
        for (i, (p, h)) in coords.iter().zip(&filtered).enumerate() {
            assert!(
                (h - terrain(p.x, p.z)).abs() < 1e-9,
                "vertice {i} en x={}: {h} frente a {}",
                p.x,
                terrain(p.x, p.z)
            );
        }
    }

    #[test]
    fn the_dem_filter_removes_a_two_metre_ripple() {
        let terrain = |x: f64, _z: f64| 40.0 + 0.10 * (x * std::f64::consts::PI).sin();
        let coords = along_x(13.0, 100);
        let filtered = filtered_dem_along(&terrain, &coords, 15.0);
        let worst = filtered
            .iter()
            .skip(3)
            .take(filtered.len() - 6)
            .map(|h| (h - 40.0).abs())
            .fold(0.0_f64, f64::max);
        assert!(worst < 0.01, "queda {worst} m de riego de 2 m");
    }
}
