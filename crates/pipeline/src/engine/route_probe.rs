// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa route`: the road graph and the route the waypoints describe, and nothing else.
//!
//! An export spends most of its hour on relief, aerial photos, Catastro and meshes, none of which
//! change where the route goes. This pass loads the same ways from the same region, routes the same
//! waypoints with the same style and reports what the planner decided: which way each click hung
//! on, how far it had to move to reach it, how long each leg is, where the route comes back over
//! itself and where it turns round. Checking a stage's route costs a couple of minutes instead of
//! an hour.

use super::*;

/// Waypoints and box of a route-only pass, with the meaning they have for a build.
#[derive(Debug, Clone, PartialEq)]
pub struct RouteProbeRequest {
    pub bbox: [f64; 4],
    /// Clicks of the stage, `[lat, lon]` in order.
    pub waypoints: Vec<[f64; 2]>,
    pub route_style: RouteStyle,
    pub online: bool,
    pub cache_dir: Option<PathBuf>,
}

/// One way a click could hang on, as the route pass sees it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteProbeRoad {
    pub way_id: u64,
    pub name: String,
    pub kind: String,
    /// Metres from the click to the way.
    pub snap_m: f64,
}

/// One waypoint of the route pass: where the click fell, where it hung, and the leg it opens.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteProbeWaypoint {
    pub click: [f64; 2],
    pub snapped: [f64; 2],
    /// The way the route hangs this click on; `None` when the box has no drivable way at all.
    pub road: Option<RouteProbeRoad>,
    /// The other ways within the snap radius of the click, nearest first.
    pub alternatives: Vec<RouteProbeRoad>,
    /// Metres driven from this waypoint to the next one; zero on the last one.
    pub leg_m: f64,
    /// Ways first driven on that leg, in order of appearance, with the metres driven on each.
    pub leg_ways: Vec<(String, f64)>,
}

/// A stretch the route drives twice, the second time the other way round.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteProbeDoubleBack {
    pub start_m: f64,
    pub end_m: f64,
    pub length_m: f64,
    pub name: String,
    /// Where the route turns round.
    pub turn_at: [f64; 2],
}

/// What the route pass found.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteProbeReport {
    pub waypoints: Vec<RouteProbeWaypoint>,
    /// Stretches the route comes back over itself, in route order.
    pub doubled_back: Vec<RouteProbeDoubleBack>,
    /// Index of every waypoint the route turns around at.
    pub uturns: Vec<usize>,
    /// Every way the route drives, in order of appearance, with the metres driven on each.
    pub ways: Vec<(String, f64)>,
    pub road_count: usize,
    pub total_length_m: f64,
    /// The route, `[lat, lon]` point by point.
    pub route: Vec<[f64; 2]>,
    pub warnings: Vec<String>,
}

/// Waypoint split of a planned route, in metres along it.
///
/// The plan carries the projection of every click; this turns them into the leg lengths and the
/// ways each leg drives, which is what a reader of the route wants to see.
fn route_legs_along(
    plan: &terracorsa_road_solver::RoutePlan,
    graph: &RoadGraph,
) -> (Vec<f64>, Vec<Vec<(String, f64)>>, Vec<(String, f64)>) {
    let mut walked = Vec::with_capacity(plan.route_points.len());
    let mut total = 0.0;
    for pair in plan.route_points.windows(2) {
        total += pair[0].dist(pair[1]);
        walked.push(total);
    }
    // Where each click's projection sits along the route, first visit: a leg that drives into a
    // branch and back passes the projection twice, and the leg still ends at the next click.
    let at = |point: Point2| -> f64 {
        let mut best = 0.0;
        let mut best_d = f64::INFINITY;
        for (index, candidate) in plan.route_points.iter().enumerate() {
            let distance = candidate.dist(point);
            if distance < best_d - 1e-9 {
                best_d = distance;
                best = walked.get(index).copied().unwrap_or(total);
            }
        }
        best
    };
    let marks: Vec<f64> = plan.snapped.iter().map(|(point, _)| at(*point)).collect();

    let mut leg_m = Vec::with_capacity(marks.len());
    for pair in marks.windows(2) {
        leg_m.push((pair[1] - pair[0]).max(0.0));
    }
    leg_m.push(0.0);

    // The ways each leg drives and, at the same time, the ways of the whole route.
    let mut leg_ways: Vec<Vec<(String, f64)>> = vec![Vec::new(); marks.len()];
    let mut ways: Vec<(String, f64)> = Vec::new();
    let mut step_start = 0.0;
    let mut leg = 0;
    for step in &plan.steps {
        let length = step.length_m();
        let middle = step_start + length * 0.5;
        while leg + 1 < marks.len() && middle > marks[leg + 1] {
            leg += 1;
        }
        let edge = &graph.edges[step.edge_idx];
        let label = edge
            .name
            .clone()
            .filter(|name| !name.trim().is_empty())
            .unwrap_or_else(|| format!("{:?}", edge.kind));
        for list in [&mut ways, &mut leg_ways[leg]] {
            match list.iter_mut().find(|(seen, _)| *seen == label) {
                Some((_, metres)) => *metres += length,
                None => list.push((label.clone(), length)),
            }
        }
        step_start = middle + length * 0.5;
    }
    (leg_m, leg_ways, ways)
}

impl PipelineRunner {
    /// Routes the waypoints of a stage on the same road graph a build uses and reports what the
    /// planner did, without building anything.
    pub fn probe_route(req: &RouteProbeRequest) -> Result<RouteProbeReport, PipelineError> {
        let bbox = BoundingBox::new(req.bbox[0], req.bbox[1], req.bbox[2], req.bbox[3])?;
        let (origin_lat, origin_lon) = bbox.center();
        let proj = LocalProjection::new(origin_lat, origin_lon)?;
        let mut warnings: Vec<String> =
            terracorsa_core_geo::experimental_notice(origin_lat, origin_lon)
                .into_iter()
                .collect();
        let outcome = resolve_osm(
            &bbox,
            &proj,
            req.online,
            req.cache_dir.as_deref(),
            &mut warnings,
        )?;
        let osm = outcome.data;
        let roads = convert_roads(&osm);
        if roads.is_empty() {
            return Err(PipelineError::InvalidRequest(
                "No drivable roads found in selected area".to_string(),
            ));
        }
        let graph = RoadGraph::from_roads(&roads)?;
        let strategy = req.route_style.to_solver();
        let points: Vec<Point2> = req
            .waypoints
            .iter()
            .map(|&[lat, lon]| {
                let [x, z] = proj.project(lat, lon);
                Point2::new(x, z)
            })
            .collect();
        let plan = graph.plan_route_with_strategy(&points, strategy);
        let (leg_m, leg_ways, ways) = route_legs_along(&plan, &graph);

        let road = |road: &terracorsa_road_solver::WaypointRoad| RouteProbeRoad {
            way_id: road.way_id,
            name: road.name.clone(),
            kind: route_kind_label(road.kind).to_string(),
            snap_m: road.snap_m,
        };
        let waypoints = req
            .waypoints
            .iter()
            .enumerate()
            .map(|(index, &click)| {
                let choice = plan.choices.get(index);
                RouteProbeWaypoint {
                    click,
                    snapped: plan
                        .snapped
                        .get(index)
                        .map(|(point, _)| {
                            let (lat, lon) = proj.unproject(point.x, point.z);
                            [lat, lon]
                        })
                        .unwrap_or(click),
                    road: choice.and_then(|choice| choice.chosen.as_ref()).map(road),
                    alternatives: choice
                        .map(|choice| choice.alternatives.iter().map(road).collect())
                        .unwrap_or_default(),
                    leg_m: leg_m.get(index).copied().unwrap_or(0.0),
                    leg_ways: leg_ways.get(index).cloned().unwrap_or_default(),
                }
            })
            .collect();

        let doubled_back = plan
            .doubled_back
            .iter()
            .map(|stretch| {
                let (lat, lon) = proj.unproject(stretch.turn_at.x, stretch.turn_at.z);
                RouteProbeDoubleBack {
                    start_m: stretch.start_m,
                    end_m: stretch.end_m,
                    length_m: stretch.end_m - stretch.start_m,
                    name: stretch.name.clone(),
                    turn_at: [lat, lon],
                }
            })
            .collect();

        // A leg that drives several times the distance between its two clicks is the route going
        // round something the map does not have as a way. It is said, never silently driven.
        for detour in &plan.detours {
            warnings.push(format!(
                "El tramo {}→{} mide {:.0} m entre dos clics a {:.0} m ({:.1} veces la línea \
                 recta): la ruta rodea {:.0} m · si el recorrido va recto por ahí, falta esa vía en \
                 el mapa.",
                detour.waypoint_index + 1,
                detour.waypoint_index + 2,
                detour.leg_m,
                detour.straight_m,
                detour.leg_m / detour.straight_m.max(1.0),
                detour.leg_m - detour.straight_m
            ));
        }

        Ok(RouteProbeReport {
            waypoints,
            doubled_back,
            uturns: plan.uturns.iter().map(|turn| turn.waypoint_index).collect(),
            ways,
            road_count: graph.edges.len(),
            total_length_m: plan.length_m,
            route: plan
                .route_points
                .iter()
                .map(|point| {
                    let (lat, lon) = proj.unproject(point.x, point.z);
                    [lat, lon]
                })
                .collect(),
            warnings,
        })
    }
}
