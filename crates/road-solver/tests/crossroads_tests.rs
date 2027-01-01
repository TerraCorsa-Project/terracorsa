// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Cruces de cuatro ramales sobre el núcleo de superficie: las calzadas se juntan sin escalón en
//! el nodo, la vía que cruza llega a su propio plano y el cruce no lleva grava en medio.
//!
//! Todo sintético: dos rectas que se cruzan en el origen, la principal subiendo al 6 % y la otra
//! a nivel sobre un terreno que cae de lado. Se prueban el cruce en ángulo recto y el sesgado a
//! 70°, para que la corrección no se limite a escuadrar todo.

use terracorsa_road_solver::surface::heights::{adapt_verges, HeightConfig};
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::{core_tile, replaced_by_core};
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay, SurfaceClass};
use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint, TerrainSampler,
    TrackMode,
};

// ---------------------------------------------------------------------------------------------
// Terreno y vías sintéticas
// ---------------------------------------------------------------------------------------------

/// Un plano: `base + x_grade·x + z_grade·z`.
struct Sloped {
    base: f64,
    x: f64,
    z: f64,
}

impl TerrainSampler for Sloped {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        self.base + self.x * x + self.z * z
    }
}

fn road(id: u64, kind: HighwayKind, nodes: Vec<u64>, points: &[(f64, f64)], w: f32) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Via {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(w),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Ids and points of a straight arm sampled every `step` metres.
fn line(from: (f64, f64), to: (f64, f64), step: f64, base: u64) -> (Vec<u64>, Vec<(f64, f64)>) {
    let (dx, dz) = (to.0 - from.0, to.1 - from.1);
    let len = (dx * dx + dz * dz).sqrt();
    let n = (len / step).ceil() as u64;
    let mut ids = Vec::new();
    let mut pts = Vec::new();
    for i in 0..=n {
        let t = i as f64 / n as f64;
        pts.push((from.0 + dx * t, from.1 + dz * t));
        ids.push(base + i);
    }
    (ids, pts)
}

/// The four arms of a crossroads, their input heading and half-width, and the terrain.
struct Crossroads {
    roads: Vec<RoadInput>,
    /// Unit direction of each arm away from the node, its input heading (°) and half-width (m).
    arms: Vec<([f64; 2], f64, f64)>,
    terrain: Sloped,
}

/// Two straight roads crossing at `skew_deg` in the origin: the one along x climbs at 6 %, the
/// other runs level along itself over ground that falls to one side.
fn crossroads(skew_deg: f64, cross: (HighwayKind, f32)) -> Crossroads {
    let a = skew_deg.to_radians();
    let d = [a.cos(), a.sin()];
    let (mut ie, pe) = line((0.0, 0.0), (90.0, 0.0), 10.0, 100);
    let (mut iw, pw) = line((0.0, 0.0), (-90.0, 0.0), 10.0, 150);
    let (mut inn, pn) = line((0.0, 0.0), (90.0 * d[0], 90.0 * d[1]), 10.0, 200);
    let (mut is, ps) = line((0.0, 0.0), (-90.0 * d[0], -90.0 * d[1]), 10.0, 250);
    for ids in [&mut ie, &mut iw, &mut inn, &mut is] {
        ids[0] = 2;
    }
    let (cross_kind, cross_w) = cross;
    let cross_half = f64::from(cross_w) * 0.5;
    Crossroads {
        roads: vec![
            road(1, HighwayKind::Primary, ie, &pe, 7.0),
            road(2, HighwayKind::Primary, iw, &pw, 7.0),
            road(3, cross_kind, inn, &pn, cross_w),
            road(4, cross_kind, is, &ps, cross_w),
        ],
        arms: vec![
            ([1.0, 0.0], 0.0, 3.5),
            ([-1.0, 0.0], 180.0, 3.5),
            (d, skew_deg, cross_half),
            ([-d[0], -d[1]], skew_deg + 180.0, cross_half),
        ],
        terrain: Sloped {
            base: 100.0,
            x: 0.06,
            z: 0.02,
        },
    }
}

// ---------------------------------------------------------------------------------------------
// Construcción
// ---------------------------------------------------------------------------------------------

/// The ways the surface core takes, built from the solved profile as the pipeline does.
fn plan_ways(
    graph: &RoadGraph,
    elev: &terracorsa_road_solver::ElevationSolution,
    route_edges: &std::collections::HashSet<usize>,
    terrain: &dyn TerrainSampler,
) -> Vec<PlanWay> {
    let mut ways: Vec<PlanWay> = graph
        .edges
        .iter()
        .map(|edge| {
            let pts: Vec<[f64; 2]> = elev.edge_points[edge.idx]
                .iter()
                .map(|p| [p.x, p.z])
                .collect();
            let hs: Vec<f64> = elev.edge_points[edge.idx].iter().map(|p| p.y).collect();
            let shoulder = match edge.kind {
                HighwayKind::Motorway | HighwayKind::Primary | HighwayKind::Secondary => 1.0,
                HighwayKind::Tertiary => 0.5,
                _ => 0.0,
            };
            PlanWay {
                points: pts,
                heights: hs,
                footpath: !edge.kind.is_drivable(),
                kind: edge.kind,
                oneway: edge.oneway,
                bridge: edge.bridge || edge.layer > 0,
                material: terracorsa_road_solver::MeshMaterial::Asphalt,
                on_route: route_edges.contains(&edge.idx),
                carriageway_m: f64::from(edge.width_m),
                shoulder_m: shoulder,
                verge_m: 2.5,
                verge_widths: Vec::new(),
                sidewalk_m: [0.0, 0.0],
                parking_m: [0.0, 0.0],
                trim_m: Vec::new(),
            }
        })
        .collect();
    adapt_verges(
        &mut ways,
        terrain,
        &terracorsa_road_solver::VergeConfig::default(),
    );
    ways
}

struct Built {
    /// The plan the core triangulates: which band covers which point.
    plan: terracorsa_road_solver::surface::plan::SurfacePlan,
    /// The surface the core made: what the player drives on and looks at.
    meshes: Vec<MeshData>,
}

impl Built {
    /// The carriageway: the lanes the car drives on, without the paved shoulder beside them.
    ///
    /// The shoulder is asphalt too, so it carries the `ROAD` surface; it is left out here because
    /// what these checks ask is whether the shoulder lies over the lanes, and a shoulder that
    /// counted as carriageway would find itself under every one of its own triangles.
    fn road(&self) -> Vec<&MeshData> {
        self.meshes
            .iter()
            .filter(|m| {
                m.surface_kind == terracorsa_road_solver::SurfaceKind::Road
                    && !m.name.starts_with("1ROAD_core_shoulder")
            })
            .collect()
    }

    fn shoulders(&self) -> Vec<&MeshData> {
        self.meshes
            .iter()
            .filter(|m| m.name.starts_with("1ROAD_core_shoulder"))
            .collect()
    }
}

fn solve(
    cross: &Crossroads,
) -> (
    RoadGraph,
    terracorsa_road_solver::ElevationSolution,
    std::collections::HashSet<usize>,
) {
    let graph = RoadGraph::from_roads(&cross.roads).expect("graph");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-85.0, 0.0)),
                StageWaypoint::Coord(Point2::new(85.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("route");
    let elev = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &cross.terrain)
        .expect("elevations");
    let route_edges: std::collections::HashSet<usize> =
        solved.centerline.iter().map(|s| s.edge_idx).collect();
    (graph, elev, route_edges)
}

fn build(cross: &Crossroads) -> Built {
    let (graph, elev, route_edges) = solve(cross);
    let ways = plan_ways(&graph, &elev, &route_edges, &cross.terrain);
    let plan = build_plan(&ways, &PlanConfig::default());
    let mut meshes: Vec<MeshData> = Vec::new();
    for cx in -1..=0 {
        for cz in -1..=0 {
            meshes.extend(
                core_tile(
                    &plan,
                    &ways,
                    &cross.terrain,
                    (cx, cz),
                    100.0,
                    &MeshConfig::default(),
                    &HeightConfig::default(),
                )
                .meshes,
            );
        }
    }
    Built { plan, meshes }
}

// ---------------------------------------------------------------------------------------------
// Medidas
// ---------------------------------------------------------------------------------------------

fn triangles(mesh: &MeshData) -> Vec<[[f32; 3]; 3]> {
    mesh.indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            [
                mesh.vertices[t[0] as usize].pos,
                mesh.vertices[t[1] as usize].pos,
                mesh.vertices[t[2] as usize].pos,
            ]
        })
        .collect()
}

/// The highest surface at `(x, z)`: what a ray straight down hits first.
fn surface_at(found: &[&MeshData], x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for mesh in found {
        for tri in triangles(mesh) {
            let (a, b, c) = (tri[0], tri[1], tri[2]);
            let d = (f64::from(b[0]) - f64::from(a[0])) * (f64::from(c[2]) - f64::from(a[2]))
                - (f64::from(c[0]) - f64::from(a[0])) * (f64::from(b[2]) - f64::from(a[2]));
            if d.abs() < 1e-9 {
                continue;
            }
            let u = ((x - f64::from(a[0])) * (f64::from(c[2]) - f64::from(a[2]))
                - (f64::from(c[0]) - f64::from(a[0])) * (z - f64::from(a[2])))
                / d;
            let v = ((f64::from(b[0]) - f64::from(a[0])) * (z - f64::from(a[2]))
                - (x - f64::from(a[0])) * (f64::from(b[2]) - f64::from(a[2])))
                / d;
            if u < -1e-6 || v < -1e-6 || u + v > 1.0 + 1e-6 {
                continue;
            }
            let y = f64::from(a[1])
                + u * (f64::from(b[1]) - f64::from(a[1]))
                + v * (f64::from(c[1]) - f64::from(a[1]));
            best = Some(best.map_or(y, |cur: f64| cur.max(y)));
        }
    }
    best
}

/// The carriageway band of an arm at `d` along its axis: `(centre offset, width)`.
fn band(
    plan: &terracorsa_road_solver::surface::plan::SurfacePlan,
    dir: [f64; 2],
    d: f64,
    reach: f64,
) -> Option<(f64, f64)> {
    let perp = [-dir[1], dir[0]];
    let at = |s: f64| [dir[0] * d + perp[0] * s, dir[1] * d + perp[1] * s];
    let mut lo: Option<f64> = None;
    let mut hi: Option<f64> = None;
    let mut s = -reach;
    while s <= reach {
        if plan.class_at(at(s)) == Some(SurfaceClass::Carriageway) {
            if lo.is_none() {
                lo = Some(s);
            }
            hi = Some(s);
        }
        s += 0.02;
    }
    match (lo, hi) {
        (Some(l), Some(h)) => Some((0.5 * (l + h), h - l)),
        _ => None,
    }
}

/// Worst heading error (°) of each arm over the first 15 m.
///
/// The arm's own carriageway is a band of the plan at its own half-width; the two kerbs are its
/// edges along a line across the arm. Each kerb must keep the arm's heading: its lateral offset
/// from the axis is constant. Stations where the band is wider than the arm (it has merged with
/// the other arm's, or with the fillet) say nothing about this arm's heading and are skipped.
/// This is the "X instead of +" the driver sees, measured on the pavement itself.
fn worst_heading_error(built: &Built, cross: &Crossroads) -> Vec<(f64, f64)> {
    cross
        .arms
        .iter()
        .map(|(dir, want, half)| {
            let band_at = |d: f64| band(&built.plan, *dir, d, 9.0);
            let mut worst = 0.0_f64;
            let mut d = 2.0;
            while d <= 14.0 {
                if let (Some((c0, w0)), Some((c1, w1))) = (band_at(d), band_at(d + 1.0)) {
                    // Only while this is the arm on its own: unchanged width, centred on the axis.
                    let own = (w0 - w1).abs() < 0.05 && (0.5 * (w0 + w1) - half).abs() < 1.0;
                    if own {
                        let dev = (c1 - c0).atan2(1.0).to_degrees();
                        worst = worst.max(dev.abs());
                    }
                }
                d += 0.5;
            }
            (*want, worst)
        })
        .collect()
}

/// Worst grade (%) along an arm's centreline over the first `reach` metres.
fn worst_grade(built: &Built, dir: [f64; 2], reach: f64) -> f64 {
    let road = built.road();
    let mut prev: Option<(f64, f64)> = None;
    let mut worst = 0.0_f64;
    let mut d = 0.0;
    while d <= reach {
        let p = [dir[0] * d, dir[1] * d];
        if let Some(h) = surface_at(&road, p[0], p[1]) {
            if let Some((d0, h0)) = prev {
                worst = worst.max(((h - h0) / (d - d0).max(0.05)).abs());
            }
            prev = Some((d, h));
        }
        d += 0.05;
    }
    worst * 100.0
}

/// Largest height jump (m) between two carriageway samples 5 cm apart near the node.
fn largest_step(built: &Built, reach: f64) -> f64 {
    let road = built.road();
    let mut worst = 0.0_f64;
    let mut x = -reach;
    while x <= reach {
        let mut z = -reach;
        while z <= reach {
            let Some(h0) = surface_at(&road, x, z) else {
                z += 0.1;
                continue;
            };
            for (dx, dz) in [(0.05, 0.0), (0.0, 0.05)] {
                if let Some(h1) = surface_at(&road, x + dx, z + dz) {
                    worst = worst.max((h1 - h0).abs());
                }
            }
            z += 0.1;
        }
        x += 0.1;
    }
    worst
}

/// The grade of each arm fitted on its own surface clear of the junction (10 to 20 m out),
/// carried back to the node. The height the mesh really has there must match it: every arm must
/// arrive at the node on its own profile, and the four must agree. A junction tilted up the
/// route's profile, or one where an arm bends at its mouth, misses by decimetres.
fn arm_planes_at_the_node(built: &Built, cross: &Crossroads) -> Vec<(f64, f64)> {
    let road = built.road();
    let actual = surface_at(&road, 0.0, 0.0).expect("the junction is paved");
    cross
        .arms
        .iter()
        .map(|(dir, want, _)| {
            let mut pts: Vec<(f64, f64)> = Vec::new();
            let mut d = 10.0;
            while d <= 20.0 {
                let p = [dir[0] * d, dir[1] * d];
                if let Some(h) = surface_at(&road, p[0], p[1]) {
                    pts.push((d, h));
                }
                d += 0.5;
            }
            assert!(pts.len() >= 4, "the arm at {want:.0}° is not a measured surface");
            let n = pts.len() as f64;
            let md = pts.iter().map(|p| p.0).sum::<f64>() / n;
            let mh = pts.iter().map(|p| p.1).sum::<f64>() / n;
            let num: f64 = pts.iter().map(|p| (p.0 - md) * (p.1 - mh)).sum();
            let den: f64 = pts.iter().map(|p| (p.0 - md).powi(2)).sum();
            let grade = if den.abs() < 1e-9 { 0.0 } else { num / den };
            let at_node = mh - grade * md;
            (*want, (actual - at_node).abs())
        })
        .collect()
}

/// Gravel-shoulder triangles of the core that lie over the carriageway of any arm.
fn gravel_on_carriageway(built: &Built, reach: f64) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for mesh in built.shoulders() {
        for tri in triangles(mesh) {
            let c = [
                (f64::from(tri[0][0]) + f64::from(tri[1][0]) + f64::from(tri[2][0])) / 3.0,
                (f64::from(tri[0][2]) + f64::from(tri[1][2]) + f64::from(tri[2][2])) / 3.0,
            ];
            if c[0].abs() > reach || c[1].abs() > reach {
                continue;
            }
            if surface_at(&built.road(), c[0], c[1]).is_some() {
                out.push(c);
            }
        }
    }
    out
}

/// Points of the junction heart that no road triangle covers: bare ground showing through.
fn unpaved_holes(built: &Built, cross: &Crossroads) -> Vec<[f64; 2]> {
    let road = built.road();
    let mut out = Vec::new();
    let mut x = -5.0;
    while x <= 5.0 {
        let mut z = -5.0;
        while z <= 5.0 {
            let inside = cross
                .arms
                .iter()
                .filter(|(dir, _, half)| {
                    let lat = (x * -dir[1] + z * dir[0]).abs();
                    let along = x * dir[0] + z * dir[1];
                    lat <= half - 0.5 && along.abs() <= 5.0
                })
                .count();
            if inside >= 2 && surface_at(&road, x, z).is_none() {
                out.push([x, z]);
            }
            z += 0.25;
        }
        x += 0.25;
    }
    out
}

// ---------------------------------------------------------------------------------------------
// Pruebas
// ---------------------------------------------------------------------------------------------

/// The route climbs at 6 % and the crossing road is level: the crossing road must reach its own
/// plane at the node instead of being dragged up the route's profile.
#[test]
fn a_crossing_road_reaches_its_own_plane_at_the_node() {
    for skew in [90.0, 70.0] {
        let cross = crossroads(skew, (HighwayKind::Secondary, 5.0));
        let built = build(&cross);
        let grades: Vec<(f64, f64)> = cross
            .arms
            .iter()
            .map(|(dir, want, _)| (*want, worst_grade(&built, *dir, 15.0)))
            .collect();
        println!("{skew}°: grades over the first 15 m {grades:?}");
        for (want, grade) in grades {
            assert!(
                grade <= 8.0,
                "{skew}°: the arm at {want:.0}° runs at {grade:.1} % through the junction"
            );
        }
    }
}

/// Each arm arrives at the node on its own profile, and the four profiles agree there.
#[test]
fn the_four_arms_meet_the_node_on_their_own_profiles() {
    for skew in [90.0, 70.0] {
        let cross = crossroads(skew, (HighwayKind::Secondary, 5.0));
        let built = build(&cross);
        let planes = arm_planes_at_the_node(&built, &cross);
        println!("{skew}°: arm planes vs the node {planes:?}");
        for (want, miss) in planes {
            assert!(
                miss <= 0.03,
                "{skew}°: the arm at {want:.0}° misses the node by {miss:.3} m"
            );
        }
    }
}

#[test]
fn a_right_angle_crossroads_meets_flush_and_carries_no_gravel_in_the_middle() {
    let cross = crossroads(90.0, (HighwayKind::Secondary, 5.0));
    let built = build(&cross);
    let step = largest_step(&built, 6.0);
    let gravel = gravel_on_carriageway(&built, 8.0);
    println!(
        "90°: step {:.1} mm · gravel {} triangles",
        step * 1000.0,
        gravel.len()
    );
    assert!(
        step <= 0.03,
        "a step of {:.1} mm at the junction",
        step * 1000.0
    );
    assert!(
        gravel.is_empty(),
        "gravel shoulder over the carriageway: {gravel:?}"
    );
}

#[test]
fn a_skewed_crossroads_meets_flush_and_carries_no_gravel_in_the_middle() {
    let cross = crossroads(70.0, (HighwayKind::Secondary, 5.0));
    let built = build(&cross);
    let step = largest_step(&built, 6.0);
    let gravel = gravel_on_carriageway(&built, 8.0);
    println!(
        "70°: step {:.1} mm · gravel {} triangles",
        step * 1000.0,
        gravel.len()
    );
    assert!(
        step <= 0.03,
        "a step of {:.1} mm at the junction",
        step * 1000.0
    );
    assert!(
        gravel.is_empty(),
        "gravel shoulder over the carriageway: {gravel:?}"
    );
}

/// Each arm keeps its input heading for the first 15 m: its own kerbs stay parallel to its axis,
/// so what the map draws as a "+" or a skewed cross is not shown as a narrow "X".
#[test]
fn the_arms_keep_their_heading_out_of_the_node() {
    for skew in [90.0, 70.0] {
        let cross = crossroads(skew, (HighwayKind::Secondary, 5.0));
        let built = build(&cross);
        let errors = worst_heading_error(&built, &cross);
        println!("{skew}°: heading error per arm {errors:?}");
        for (want, err) in errors {
            assert!(
                err <= 3.0,
                "{skew}°: the arm at {want:.0}° leaves the node {err:.1}° off its heading"
            );
        }
    }
}

/// The four arms must actually join: no bare ground in the middle where carriageways overlap.
#[test]
fn the_four_arms_of_a_crossroads_are_jointed_paved() {
    for skew in [90.0, 70.0] {
        let cross = crossroads(skew, (HighwayKind::Secondary, 5.0));
        let built = build(&cross);
        let holes = unpaved_holes(&built, &cross);
        assert!(
            holes.is_empty(),
            "{skew}°: bare ground inside the junction at {holes:?}"
        );
    }
}

/// The core replaces the classic road surface. A leftover drivable ribbon is a second road on top
/// of the core's asphalt, aimed at the raw way and its own profile: that is where the acute "X"
/// and the step at a junction come from. Paint and tyre tracks are allowed to stay (the pipeline
/// re-lays them on the core).
#[test]
fn the_core_leaves_no_classic_road_surface_behind() {
    let cross = crossroads(90.0, (HighwayKind::Secondary, 5.0));
    let (graph, elev, _) = solve(&cross);
    for mode in [
        TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-85.0, 0.0)),
                StageWaypoint::Coord(Point2::new(85.0, 0.0)),
            ],
            split_count: 1,
        },
        TrackMode::FreeRoam,
    ] {
        let solved = graph.solve_mode(&mode).expect("mode");
        let scene: GeneratedScene = MeshGenerator::new(MeshGenConfig::default()).generate(
            &graph,
            &solved,
            &elev,
            &cross.terrain,
            &[],
        );
        let left: Vec<String> = scene
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .filter(|m| m.is_physics && !replaced_by_core(&m.name))
            .filter(|m| {
                m.surface_kind == terracorsa_road_solver::SurfaceKind::Road
                    || m.surface_kind == terracorsa_road_solver::SurfaceKind::Gravel
                    || m.surface_kind == terracorsa_road_solver::SurfaceKind::Dirt
            })
            .map(|m| m.name.clone())
            .collect();
        assert!(
            left.is_empty(),
            "the core leaves these drivable meshes in the scene: {left:?}"
        );
    }
}
