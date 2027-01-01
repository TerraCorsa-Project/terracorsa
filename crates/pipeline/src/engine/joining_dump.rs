// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Writes the solved profiles of a cached area to a text file, to look at how the streets of a
//! stage meet it without building the track: `TC_BOX`, `TC_WAYPOINTS` and `TC_OUT` say what and
//! where; with `TC_OPEN` the way points are the outline of an open area. Works from the disk cache
//! only.

use super::*;

#[test]
#[ignore = "herramienta: vuelca los perfiles de una zona de la caché, no comprueba nada"]
fn vuelca_los_perfiles_de_las_calles() {
    let numbers = |s: &str| -> Vec<f64> { s.split(',').filter_map(|v| v.trim().parse().ok()).collect() };
    let b = numbers(&std::env::var("TC_BOX").expect("TC_BOX"));
    let waypoints: Vec<[f64; 2]> = std::env::var("TC_WAYPOINTS")
        .expect("TC_WAYPOINTS")
        .split(';')
        .map(numbers)
        .filter(|v| v.len() == 2)
        .map(|v| [v[0], v[1]])
        .collect();
    let bbox = BoundingBox::new(b[0], b[1], b[2], b[3]).expect("box");
    let (lat, lon) = bbox.center();
    let proj = LocalProjection::new(lat, lon).expect("projection");
    let outline: Vec<Point2> = waypoints
        .iter()
        .map(|p| proj.project(p[0], p[1]))
        .map(|[x, z]| Point2::new(x, z))
        .collect();
    let open = std::env::var_os("TC_OPEN").is_some();
    let mode = if open {
        TrackModeSpec::FreeRoam { polygon: waypoints }
    } else {
        TrackModeSpec::RallyStage { waypoints }
    };
    let mut warnings = Vec::new();
    let run = journal::RunJournal::begin("volcado");
    let mem = PhaseMemoryTracker::from_env();
    let geo = load_geo_and_elevation(
        &bbox, &proj, &mode, false, OsmSource::Real, false, None, true, &mut warnings, &run, &mem,
    )
    .expect("cached area");
    let osm = geo.osm;
    let terrain = CoreGeoTerrainSampler(&geo.grid);
    let roads = convert_roads(&osm);
    let built_up = terracorsa_core_geo::built_up_areas(&osm);
    let street = convert_street_annotations_with_built_up(&osm, built_up.rings());
    let water = convert_water(&osm, &osm.urban_areas);
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let style = RouteStyle::default();
    let solver_mode = resolve_solver_mode(&mode, &roads, &graph, style, &proj).expect("mode");
    let solved = if open {
        graph.solve_free_roam_inside(&outline).expect("open area")
    } else {
        graph.solve_mode_with_strategy(&solver_mode, style.to_solver()).expect("route")
    };
    let mut solver = ElevationSolver::new(ElevationSolverConfig::default()).with_water(water);
    if !street.urban_areas.is_empty() {
        solver = solver.with_village_edges(village_edges(&graph, &street));
    }
    let solved_heights = solver.solve(&graph, &terrain).expect("elevation");
    let reach = terracorsa_road_solver::mesh_gen::reach_of(&solved, if open { &outline } else { &[] });
    let path = std::env::var("TC_OUT").expect("TC_OUT");
    for (name, grade) in [("before", false), ("after", true)] {
        let mut elev = solved_heights.clone();
        if grade {
            terracorsa_road_solver::junction_grade::grade_joining_streets(
                &graph,
                &solved,
                &roundabout_ways(&graph, &street),
                &terrain,
                &mut elev,
            );
        }
        let plan_elev = corridor_plan_elevations(&graph, &solved, &elev, &reach);
        let ways = surface_plan_ways(&graph, &plan_elev, &solved, &street);
        let mut out = String::new();
        for e in &graph.edges {
            out += &format!(
                "E {} {} {} {:?} {:.1} {} {} {}\n",
                e.idx, e.from_node, e.to_node, e.kind, e.width_m, e.bridge, e.layer, e.way_id
            );
            for p in &elev.edge_points[e.idx] {
                let ground = terrain.sample_height(p.x, p.z);
                out += &format!("S {:.3} {:.3} {:.3} {ground:.3}\n", p.x, p.z, p.y);
            }
        }
        for w in &ways {
            out += &format!("W {} {:?} {:.1}\n", w.on_route, w.kind, w.carriageway_m);
            for (p, h) in w.points.iter().zip(&w.heights) {
                let ground = terrain.sample_height(p[0], p[1]);
                out += &format!("P {:.3} {:.3} {h:.3} {ground:.3}\n", p[0], p[1]);
            }
        }
        for s in &solved.centerline {
            out += &format!("C {:.3} {:.3} {:.2} {}\n", s.pos.x, s.pos.z, s.distance_m, s.edge_idx);
        }
        std::fs::write(format!("{path}.{name}.txt"), out).expect("write");
    }
}
