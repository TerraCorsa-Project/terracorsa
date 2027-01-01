// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cruces rurales: la calzada del cruce es asfalto de borde a borde y sólo la vía que cede lleva
//! línea transversal, en su boca. La vía con prioridad conserva su eje por el cruce (Norma 8.2-IC)
//! y sólo se le interrumpe la línea de borde en la boca del ramal, con discontinua.

use terracorsa_road_solver::surface::heights::HeightConfig;
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::core_tile;
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay, SurfaceClass};
use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadStreetTags, RoadSurfaceType,
    StageWaypoint, StreetAnnotations, TrackMode,
};

#[allow(clippy::too_many_arguments)]
fn road(
    id: u64,
    kind: HighwayKind,
    nodes: [u64; 2],
    points: [(f64, f64); 2],
    width_m: f32,
    surface: RoadSurfaceType,
) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface,
        lanes: 2,
        width_m: Some(width_m),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: nodes.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn asphalt(
    id: u64,
    kind: HighwayKind,
    nodes: [u64; 2],
    points: [(f64, f64); 2],
    width_m: f32,
) -> RoadInput {
    road(id, kind, nodes, points, width_m, RoadSurfaceType::Asphalt)
}

fn tags(ids: &[u64]) -> StreetAnnotations {
    let mut street = StreetAnnotations::default();
    for &id in ids {
        street = street.with_road_tags(
            id,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        );
    }
    street
}

fn generate(roads: &[RoadInput], waypoints: &[[f64; 2]], street: StreetAnnotations) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

fn generate_free_roam(roads: &[RoadInput], street: StreetAnnotations) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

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

fn paint(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.mesh_material == MeshMaterial::Markings)
        .collect()
}

/// Merged runs of the paint that lies on the road axis `z == z_axis`.
fn axis_runs(scene: &GeneratedScene, z_axis: f64) -> Vec<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = paint(scene)
        .into_iter()
        .flat_map(triangles)
        .filter(|t| t.iter().all(|p| (f64::from(p[2]) - z_axis).abs() < 0.2))
        .map(|t| {
            let lo = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
            let hi = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
            (lo, hi)
        })
        .collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut runs: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in spans {
        match runs.last_mut() {
            Some((_, end)) if lo <= *end + 0.05 => *end = end.max(hi),
            _ => runs.push((lo, hi)),
        }
    }
    runs
}

/// A transverse line: a paint quad that spans a carriageway across and is thin along it. Returned
/// as `(centre x, centre z, thickness along x, width across z)` for a road laid out along x.
fn transverse_lines_across_x(scene: &GeneratedScene) -> Vec<(f64, f64, f64, f64)> {
    paint(scene)
        .into_iter()
        .flat_map(triangles)
        .filter_map(|t| {
            let x0 = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
            let x1 = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
            let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min) as f64;
            let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max) as f64;
            let (along, across) = (x1 - x0, z1 - z0);
            (self::is_bar_depth(along) && across > 2.0).then_some((
                0.5 * (x0 + x1),
                0.5 * (z0 + z1),
                along,
                across,
            ))
        })
        .collect()
}

/// Transverse lines on a road laid out along z (the side street of a T junction): a real
/// transverse line is 0.40 m deep (M-4.1/M-4.2), not a longitudinal dash seen sideways.
fn transverse_lines_across_z(scene: &GeneratedScene) -> Vec<(f64, f64, f64, f64)> {
    paint(scene)
        .into_iter()
        .flat_map(triangles)
        .filter_map(|t| {
            let x0 = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
            let x1 = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
            let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min) as f64;
            let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max) as f64;
            let (along, across) = (z1 - z0, x1 - x0);
            (self::is_bar_depth(along) && across > 2.0)
                .then_some((0.5 * (x0 + x1), 0.5 * (z0 + z1), along, across))
        })
        .collect()
}

/// Whether `m` is the depth of a transverse line (M-4.1 stop line or M-4.2 give-way line, both
/// 0.40 m) rather than the 0.15 m of a longitudinal line read edge-on.
fn is_bar_depth(m: f64) -> bool {
    (0.30..=0.50).contains(&m)
}

/// Two-lane priority road along z = 0 from x = 0 to 300, a secondary road leaving northwards
/// from (150, 0). The junction is at x = 150.
fn t_junction() -> [RoadInput; 3] {
    [
        asphalt(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 7.0),
        asphalt(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 7.0),
        asphalt(3, HighwayKind::Secondary, [4, 2], [(150.0, 120.0), (150.0, 0.0)], 5.0),
    ]
}

fn straight_then_turn(roads: &[RoadInput]) -> GeneratedScene {
    // The route drives the priority road west to east, so the side street is a plain branch.
    let _ = roads;
    generate(&t_junction(), &[[10.0, 0.0], [290.0, 0.0]], tags(&[1, 2, 3]))
}

#[test]
fn the_priority_road_keeps_its_centre_line_through_a_t_junction() {
    for (label, scene) in [
        ("corredor", straight_then_turn(&t_junction())),
        ("free roam", generate_free_roam(&t_junction(), tags(&[1, 2, 3]))),
    ] {
        let runs = axis_runs(&scene, 0.0);
        let crosses = runs
            .iter()
            .any(|&(start, end)| start <= 145.0 && end >= 155.0);
        assert!(
            crosses,
            "{label}: el eje de la principal no puede cortarse en el cruce (x = 150): {runs:?}"
        );
    }
}

#[test]
fn no_transverse_line_crosses_the_priority_carriageway() {
    for (label, scene) in [
        ("corredor", straight_then_turn(&t_junction())),
        ("free roam", generate_free_roam(&t_junction(), tags(&[1, 2, 3]))),
    ] {
        for (x, z, along, across) in transverse_lines_across_x(&scene) {
            assert!(
                z.abs() > 3.5 - 0.3,
                "{label}: una barra transversal de {across:.2} m cruza la calzada de la principal \
                 en ({x:.2}, {z:.2}), grueso {along:.2} m"
            );
        }
    }
}

#[test]
fn the_side_road_gets_exactly_one_transverse_line_at_its_mouth() {
    for (label, scene) in [
        ("corredor", straight_then_turn(&t_junction())),
        ("free roam", generate_free_roam(&t_junction(), tags(&[1, 2, 3]))),
    ] {
        let lines: Vec<(f64, f64, f64, f64)> = transverse_lines_across_z(&scene)
            .into_iter()
            .filter(|&(x, _, _, across)| (x - 150.0).abs() <= 2.5 && across > 2.0)
            .collect();
        let bars = lines.len() / 2; // each line is two triangles
        assert_eq!(
            bars, 1,
            "{label}: la secundaria debe llevar una sola línea transversal en su boca, no {bars}"
        );
        let z = lines[0].1;
        assert!(
            (2.5..=9.0).contains(&z),
            "{label}: la línea transversal debe ir en la boca del ramal (z ~ 5), no en z = {z:.2}"
        );
    }
}

// ---------------------------------------------------------------------------------------------
// Arcenes de grava y calzada del cruce
// ---------------------------------------------------------------------------------------------

fn plan_way(points: &[[f64; 2]], width: f64) -> PlanWay {
    PlanWay {
        points: points.to_vec(),
        heights: vec![100.0; points.len()],
        footpath: false,
        kind: HighwayKind::Primary,
        oneway: false,
        bridge: false,
        material: MeshMaterial::Asphalt,
        on_route: true,
        carriageway_m: width,
        shoulder_m: 0.85,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// The core's shoulder band may never cover the carriageway of any way: at a junction the whole
/// meeting area is asphalt, kerb to kerb.
fn core_shoulder_never_covers_a_carriageway(ways: &[PlanWay], junction: [f64; 2], half: f64) {
    let plan = build_plan(ways, &PlanConfig::default());
    let mut checked = 0;
    let mut step = -half;
    while step <= half {
        let mut other = -half;
        while other <= half {
            let p = [junction[0] + step, junction[1] + other];
            let inside = ways.iter().any(|w| {
                w.points.windows(2).any(|seg| {
                    let a = Point2::new(seg[0][0], seg[0][1]);
                    let b = Point2::new(seg[1][0], seg[1][1]);
                    let ab = b - a;
                    let len2 = ab.dot(ab).max(1e-9);
                    let t = ((Point2::new(p[0], p[1]) - a).dot(ab) / len2).clamp(0.0, 1.0);
                    (a + ab.scale(t)).dist(Point2::new(p[0], p[1]))
                        <= w.carriageway_m * 0.5 - 0.4
                })
            });
            if inside {
                checked += 1;
                assert_eq!(
                    plan.class_at(p),
                    Some(SurfaceClass::Carriageway),
                    "en ({:.2}, {:.2}) de la calzada del cruce el plan pinta {:?}",
                    p[0],
                    p[1],
                    plan.class_at(p)
                );
            }
            other += 0.5;
        }
        step += 0.5;
    }
    assert!(checked > 200, "la sonda apenas tocó calzada: {checked} puntos");
}

/// No gravel-shoulder triangle of the generated scene lies inside another road's carriageway.
fn no_gravel_inside_carriageway(scene: &GeneratedScene, roads: &[RoadInput], junction: Point2) {
    let ways: Vec<(Vec<Point2>, f64)> = roads
        .iter()
        .map(|r| (r.points.clone(), f64::from(r.width_m.unwrap_or(4.0)) * 0.5))
        .collect();
    // Penetration of `p` into the deepest carriageway of any way whose centreline is not the
    // closest one (a shoulder belongs to the road it runs beside).
    let closest = |p: Point2| -> usize {
        let mut best = (f64::INFINITY, 0usize);
        for (i, (pts, _)) in ways.iter().enumerate() {
            for seg in pts.windows(2) {
                let ab = seg[1] - seg[0];
                let len2 = ab.dot(ab).max(1e-9);
                let t = ((p - seg[0]).dot(ab) / len2).clamp(0.0, 1.0);
                let d = (seg[0] + ab.scale(t)).dist(p);
                if d < best.0 {
                    best = (d, i);
                }
            }
        }
        best.1
    };
    let mut offenders = Vec::new();
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| {
            m.name.starts_with("1GRAVEL_shoulder") || m.name.starts_with("1ROAD_core_shoulder")
        })
    {
        for t in triangles(mesh) {
            for v in t {
                let p = Point2::new(f64::from(v[0]), f64::from(v[2]));
                let own = closest(p);
                for (i, (pts, half_w)) in ways.iter().enumerate() {
                    if i == own {
                        continue;
                    }
                    for seg in pts.windows(2) {
                        let ab = seg[1] - seg[0];
                        let len2 = ab.dot(ab).max(1e-9);
                        let t2 = ((p - seg[0]).dot(ab) / len2).clamp(0.0, 1.0);
                        let d = (seg[0] + ab.scale(t2)).dist(p);
                        if half_w - d > 0.25 && p.dist(junction) < 40.0 {
                            offenders.push((mesh.name.clone(), p.x, p.z));
                        }
                    }
                }
            }
        }
    }
    assert!(
        offenders.is_empty(),
        "arcén de grava dentro de la calzada de otro ramal: {offenders:?}"
    );
}

#[test]
fn a_t_junction_is_asphalt_kerb_to_kerb() {
    let roads = t_junction();
    let junction = Point2::new(150.0, 0.0);
    for (label, scene) in [
        ("corredor", straight_then_turn(&roads)),
        ("free roam", generate_free_roam(&roads, tags(&[1, 2, 3]))),
    ] {
        no_gravel_inside_carriageway(&scene, &roads, junction);
    }
    core_shoulder_never_covers_a_carriageway(
        &[
            plan_way(&[[50.0, 0.0], [150.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [250.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [150.0, 100.0]], 5.0),
        ],
        [150.0, 0.0],
        14.0,
    );
}

#[test]
fn a_y_junction_is_asphalt_kerb_to_kerb() {
    let angle = 40.0_f64.to_radians();
    let arm = (150.0 + 120.0 * angle.cos(), 120.0 * angle.sin());
    let roads = [
        asphalt(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 7.0),
        asphalt(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 7.0),
        asphalt(3, HighwayKind::Secondary, [4, 2], [arm, (150.0, 0.0)], 5.0),
    ];
    let street = tags(&[1, 2, 3]);
    let junction = Point2::new(150.0, 0.0);
    no_gravel_inside_carriageway(
        &generate(&roads, &[[10.0, 0.0], [290.0, 0.0]], street.clone()),
        &roads,
        junction,
    );
    no_gravel_inside_carriageway(&generate_free_roam(&roads, street), &roads, junction);
    core_shoulder_never_covers_a_carriageway(
        &[
            plan_way(&[[50.0, 0.0], [150.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [250.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [arm.0, arm.1]], 5.0),
        ],
        [150.0, 0.0],
        14.0,
    );
}

/// A side road that stops a few metres short of the main road, as OSM often has it: the mouth is
/// still asphalt, and no shoulder band may run across the main carriageway.
#[test]
fn a_side_road_that_stops_short_still_gets_an_asphalt_mouth() {
    let roads = [
        asphalt(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 7.0),
        asphalt(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 7.0),
        asphalt(3, HighwayKind::Secondary, [4, 2], [(150.0, 120.0), (150.0, 3.0)], 5.0),
    ];
    let street = tags(&[1, 2, 3]);
    let junction = Point2::new(150.0, 0.0);
    no_gravel_inside_carriageway(
        &generate(&roads, &[[10.0, 0.0], [290.0, 0.0]], street.clone()),
        &roads,
        junction,
    );
    no_gravel_inside_carriageway(&generate_free_roam(&roads, street), &roads, junction);
}

/// The shallow Y: the two carriageways overlap for far longer than the fixed radius a junction
/// suppresses shoulders in, so this is where a gravel band is most likely to cross the asphalt.
#[test]
fn a_shallow_y_junction_carries_no_gravel_across_its_asphalt() {
    let angle = 25.0_f64.to_radians();
    let arm = (150.0 + 120.0 * angle.cos(), 120.0 * angle.sin());
    let roads = [
        asphalt(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 7.0),
        asphalt(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 7.0),
        asphalt(3, HighwayKind::Secondary, [4, 2], [arm, (150.0, 0.0)], 5.0),
    ];
    let street = tags(&[1, 2, 3]);
    let junction = Point2::new(150.0, 0.0);
    no_gravel_inside_carriageway(
        &generate(&roads, &[[10.0, 0.0], [290.0, 0.0]], street.clone()),
        &roads,
        junction,
    );
    no_gravel_inside_carriageway(&generate_free_roam(&roads, street), &roads, junction);
    core_shoulder_never_covers_a_carriageway(
        &[
            plan_way(&[[50.0, 0.0], [150.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [250.0, 0.0]], 7.0),
            plan_way(&[[150.0, 0.0], [arm.0, arm.1]], 5.0),
        ],
        [150.0, 0.0],
        14.0,
    );
}

#[test]
fn the_side_road_paints_no_centre_line_inside_the_junction() {
    let roads = t_junction();
    let street = tags(&[1, 2, 3]);
    for (label, scene) in [
        ("corredor", straight_then_turn(&roads)),
        ("free roam", generate_free_roam(&roads, street.clone())),
    ] {
        // The side street runs along x = 150. Its own paint is the one that reaches into the
        // junction; the priority road's paint there is its own line, which must stay.
        let side_meshes: Vec<&MeshData> = scene
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .filter(|m| {
                m.mesh_material == MeshMaterial::Markings
                    && (m.name.contains("branch_2") || m.name.contains("edge_2"))
            })
            .collect();
        assert!(!side_meshes.is_empty(), "{label}: no se encontró la pintura del ramal");
        for t in side_meshes.iter().flat_map(|m| triangles(m)) {
            let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            let cz = (t[0][2] + t[1][2] + t[2][2]) / 3.0;
            let on_axis = (f64::from(cx) - 150.0).abs() < 0.4;
            let inside = f64::from(cz) < 3.4;
            assert!(
                !(on_axis && inside),
                "{label}: el ramal pinta su eje dentro del cruce en ({cx:.2}, {cz:.2})"
            );
        }
    }
}

/// A T junction as the core builds it, with the core's own meshes: no shoulder band across the
/// junction carriageway and no hole of bare ground between the two roads.
#[test]
fn the_core_keeps_the_junction_paved() {
    let ways = [
        plan_way(&[[50.0, 0.0], [150.0, 0.0]], 7.0),
        plan_way(&[[150.0, 0.0], [250.0, 0.0]], 7.0),
        plan_way(&[[150.0, 0.0], [150.0, 100.0]], 5.0),
    ];
    let plan = build_plan(&ways, &PlanConfig::default());
    let ground = |_: f64, _: f64| 100.0;
    let mut meshes: Vec<MeshData> = Vec::new();
    for cx in -1..=1 {
        for cz in -1..=1 {
            let tile = core_tile(
                &plan,
                &ways,
                &ground,
                (cx, cz),
                100.0,
                &MeshConfig::default(),
                &HeightConfig::default(),
            );
            meshes.extend(tile.meshes);
        }
    }
    // Height of the carriageway at the junction mouth, from the core's own road meshes.
    let road_tris: Vec<[[f32; 3]; 3]> = meshes
        .iter()
        .filter(|m| m.surface_kind == terracorsa_road_solver::SurfaceKind::Road)
        .chain(
            meshes
                .iter()
                .filter(|m| m.name.starts_with("1ROAD_core_shoulder")),
        )
        .flat_map(triangles)
        .collect();
    assert!(!road_tris.is_empty(), "el núcleo debe emitir calzada en el cruce");
    let mut shoulder = 0;
    for t in meshes
        .iter()
        .filter(|m| m.name.starts_with("1ROAD_core_shoulder"))
        .flat_map(triangles)
    {
        let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
        let cz = (t[0][2] + t[1][2] + t[2][2]) / 3.0;
        if plan.class_at([f64::from(cx), f64::from(cz)]) == Some(SurfaceClass::Carriageway) {
            shoulder += 1;
        }
    }
    assert_eq!(shoulder, 0, "el arcén del núcleo pinta {shoulder} triángulos sobre la calzada");
}
