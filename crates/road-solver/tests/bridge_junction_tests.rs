// SPDX-License-Identifier: AGPL-3.0-or-later

//! Puentes, cruces y terreno junto al talud: la calzada tiene que ser una sola superficie, la
//! rasante no puede dar escalones y el terreno no puede abrir un pozo pegado al arcén.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint, TrackMode,
    WaterInput, WaterwayInput, WaterwayKind,
};

// ------------------------------------------------------------------ utilidades

fn road(
    id: u64,
    kind: HighwayKind,
    nodes: Vec<u64>,
    points: &[(f64, f64)],
    bridge: bool,
    layer: i32,
) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer,
        node_ids: nodes,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn scene(
    roads: &[RoadInput],
    terrain: &dyn terracorsa_road_solver::TerrainSampler,
    water: WaterInput,
    step: f64,
) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("modo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: step,
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, terrain, &[])
}

fn scene_rally(
    roads: &[RoadInput],
    terrain: &dyn terracorsa_road_solver::TerrainSampler,
    waypoints: &[(f64, f64)],
    step: f64,
) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&(x, z)| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("modo rally");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: step,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, terrain, &[])
}

fn meshes<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

fn is_carriageway(name: &str) -> bool {
    if name.starts_with("1ROAD_") {
        return !name.starts_with("1ROAD_junction");
    }
    if name.starts_with("1DIRT_") {
        return true;
    }
    name.starts_with("1GRAVEL_") && !name.contains("drain") && !name.contains("shoulder")
}

/// Todas las superficies de calzada que cubren `(x, z)`, con su cota.
fn surfaces_at(scene: &GeneratedScene, x: f64, z: f64) -> Vec<(f64, String)> {
    let mut out = Vec::new();
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| is_carriageway(&m.name))
    {
        for tri in mesh.indices.chunks(3) {
            if tri.len() < 3 {
                continue;
            }
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let den = (b[2] - c[2]) as f64 * (a[0] - c[0]) as f64
                + (c[0] - b[0]) as f64 * (a[2] - c[2]) as f64;
            if den.abs() < 1e-12 {
                continue;
            }
            let px = x as f32;
            let pz = z as f32;
            let l0 = (((b[2] - c[2]) as f64 * (px - c[0]) as f64
                + (c[0] - b[0]) as f64 * (pz - c[2]) as f64)
                / den) as f32;
            let l1 = (((c[2] - a[2]) as f64 * (px - c[0]) as f64
                + (a[0] - c[0]) as f64 * (pz - c[2]) as f64)
                / den) as f32;
            let l2 = 1.0 - l0 - l1;
            if l0 < -1e-4 || l1 < -1e-4 || l2 < -1e-4 {
                continue;
            }
            let y = l0 * a[1] + l1 * b[1] + l2 * c[1];
            out.push((y as f64, mesh.name.clone()));
        }
    }
    out
}

fn terrain_vertices(scene: &GeneratedScene) -> Vec<[f32; 3]> {
    meshes(scene, "1GRASS_tile")
        .iter()
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect()
}

// ---------------------------------------------------------------- 1. puente

#[test]
fn a_bridge_over_a_stream_is_one_surface_at_deck_height_with_no_step() {
    let roads = [
        road(1, HighwayKind::Secondary, vec![1, 2], &[(-200.0, 0.0), (-60.0, 0.0)], false, 0),
        road(2, HighwayKind::Secondary, vec![2, 3], &[(-60.0, 0.0), (60.0, 0.0)], true, 1),
        road(3, HighwayKind::Secondary, vec![3, 4], &[(60.0, 0.0), (200.0, 0.0)], false, 0),
    ];
    // Cauce de seis metros de profundidad que la carretera cruza por un puente.
    let terrain = |x: f64, _z: f64| 100.0 - 6.0 * (1.0 - (x.abs() / 25.0)).clamp(0.0, 1.0);
    let water = WaterInput {
        waterways: vec![WaterwayInput {
            id: 1,
            kind: WaterwayKind::Stream,
            width_m: Some(4.0),
            ditch: false,
            dry: false,
            points: vec![Point2::new(0.0, -80.0), Point2::new(0.0, 80.0)],
        }],
        lakes: Vec::new(),
    };
    let scene = scene(&roads, &terrain, water, 5.0);

    // Una sola superficie sobre el cauce, a la cota del tablero.
    let mut max_spread = 0.0_f64;
    let mut heights = Vec::new();
    for x in -30..=30 {
        for z in -3..=3 {
            let surfaces = surfaces_at(&scene, x as f64, z as f64);
            if surfaces.is_empty() {
                continue;
            }
            let lo = surfaces.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
            let hi = surfaces.iter().map(|s| s.0).fold(f64::NEG_INFINITY, f64::max);
            max_spread = max_spread.max(hi - lo);
            heights.push(lo);
        }
    }
    assert!(!heights.is_empty(), "el puente no tiene calzada física");
    assert!(
        max_spread < 0.5,
        "hay dos calzadas apiladas sobre el cauce: {max_spread:.2} m de diferencia"
    );
    let deck_y = heights.iter().sum::<f64>() / heights.len() as f64;
    assert!(
        deck_y > 99.0,
        "el tablero tendría que ir a la cota del puente (~100 m), no a {deck_y:.2} m"
    );
    assert!(
        deck_y - terrain(0.0, 0.0) >= 2.0,
        "el tablero queda a {:.2} m del fondo del cauce",
        deck_y - terrain(0.0, 0.0)
    );

    // La rasante entra y sale del puente sin escalón.
    for end in [-60.0_f64, 60.0] {
        let before = surfaces_at(&scene, end - 0.6, 0.0);
        let after = surfaces_at(&scene, end + 0.6, 0.0);
        assert!(!before.is_empty() && !after.is_empty(), "falta calzada en el extremo {end}");
        let yb = before.iter().map(|s| s.0).fold(f64::NEG_INFINITY, f64::max);
        let ya = after.iter().map(|s| s.0).fold(f64::NEG_INFINITY, f64::max);
        assert!(
            (ya - yb).abs() < 0.02,
            "escalón de {:.1} cm al entrar o salir del puente en x = {end}",
            (ya - yb).abs() * 100.0
        );
    }

    // Tablero, pilas y estribos.
    assert!(!meshes(&scene, "1WALL_bridge_deck").is_empty(), "falta el tablero");
    assert!(!meshes(&scene, "1WALL_bridge_piers").is_empty(), "faltan las pilas");
    let abutments: Vec<&MeshData> = meshes(&scene, "1WALL_bridge_abutment");
    assert!(
        !abutments.is_empty(),
        "el puente necesita estribos en sus dos extremos"
    );
    assert!(
        meshes(&scene, "1WALL_bridge_parapet_l").len()
            + meshes(&scene, "1WALL_bridge_parapet_r").len()
            > 0,
        "el puente necesita pretiles o barandillas"
    );

    // Debajo, agua; ninguna otra calzada.
    let water_meshes = meshes(&scene, "WATER_");
    assert!(!water_meshes.is_empty(), "el cauce tiene que llevar su lámina");
    let bottom = water_meshes
        .iter()
        .flat_map(|m| m.vertices.iter().map(|v| v.pos[1]))
        .fold(f32::INFINITY, f32::min) as f64;
    assert!(bottom < deck_y - 1.0, "la lámina está pegada al tablero");
}

// ---------------------------------------------------------------- 2. cruce

#[test]
fn a_banked_main_road_and_a_side_street_join_without_a_step() {
    let main_points = [
        (-120.0, 90.0),
        (-90.0, 52.0),
        (-60.0, 24.0),
        (-30.0, 6.0),
        (0.0, 0.0),
        (30.0, 6.0),
        (60.0, 24.0),
        (90.0, 52.0),
        (120.0, 90.0),
    ];
    let mut nodes: Vec<u64> = (1..=9).collect();
    nodes[4] = 5; // el nodo central, compartido con el ramal
    let roads = [
        road(1, HighwayKind::Secondary, nodes, &main_points, false, 0),
        road(2, HighwayKind::Residential, vec![5, 10], &[(0.0, 0.0), (0.0, -90.0)], false, 0),
    ];
    let flat = |_x: f64, _z: f64| 100.0;
    let scene = scene_rally(
        &roads,
        &flat,
        &[(-120.0, 90.0), (120.0, 90.0)],
        10.0,
    );

    let main = meshes(&scene, "1ROAD_main");
    let branch = meshes(&scene, "1ROAD_branch");
    assert!(!main.is_empty() && !branch.is_empty(), "faltan las dos calzadas");

    // En la boca del cruce las dos calzadas se solapan en planta: sus cotas tienen que
    // coincidir, con peralte y bombeo incluidos.
    let mut worst = 0.0_f64;
    let mut worst_at = (0.0, 0.0);
    for x in -8..=8 {
        for z in -8..=8 {
            if (x as f64).hypot(z as f64) > 8.0 {
                continue;
            }
            let a = surfaces_at(&scene, x as f64, z as f64);
            let main_y = a
                .iter()
                .filter(|(_, n)| n.starts_with("1ROAD_main"))
                .map(|(y, _)| *y)
                .fold(f64::NEG_INFINITY, f64::max);
            let branch_y = a
                .iter()
                .filter(|(_, n)| n.starts_with("1ROAD_branch"))
                .map(|(y, _)| *y)
                .fold(f64::NEG_INFINITY, f64::max);
            if main_y.is_finite() && branch_y.is_finite() {
                let diff = (main_y - branch_y).abs();
                if diff > worst {
                    worst = diff;
                    worst_at = (x as f64, z as f64);
                }
            }
        }
    }
    assert!(
        worst < 0.02,
        "escalón de {:.1} cm entre el ramal y la principal en ({}, {})",
        worst * 100.0,
        worst_at.0,
        worst_at.1
    );
}

// ------------------------------------------- 3. terreno sobre terraplén y cauce

#[test]
fn a_stream_does_not_dig_a_trench_through_the_road_embankment() {
    // Vaguada estrecha y profunda que la carretera cruza sobre un terraplén: el arroyo va por
    // una alcantarilla y no puede dejar un pozo con colisión pegado al arcén.
    let terrain = |x: f64, _z: f64| {
        let t = (1.0 - (x.abs() / 12.0)).clamp(0.0, 1.0);
        100.0 - 6.0 * (t * t * (3.0 - 2.0 * t))
    };
    let roads = [road(
        1,
        HighwayKind::Secondary,
        vec![1, 2],
        &[(-200.0, 0.0), (200.0, 0.0)],
        false,
        0,
    )];
    let water = WaterInput {
        waterways: vec![WaterwayInput {
            id: 2,
            kind: WaterwayKind::Stream,
            width_m: Some(4.0),
            ditch: false,
            dry: false,
            points: vec![Point2::new(0.0, -80.0), Point2::new(0.0, 80.0)],
        }],
        lakes: Vec::new(),
    };
    let scene = scene(&roads, &terrain, water, 2.5);

    let road_y = 99.0_f64; // la rasante suavizada se queda arriba del todo
    let mut worst = 0.0_f64;
    let mut worst_v = [0.0_f32; 3];
    for v in terrain_vertices(&scene) {
        let z = v[2] as f64;
        // Solo la franja del terraplén; más allá el cauce es el terreno natural de la vaguada.
        if z.abs() > 5.5 {
            continue;
        }
        let dy = road_y - v[1] as f64;
        if dy > worst {
            worst = dy;
            worst_v = v;
        }
    }
    assert!(
        worst < 2.0,
        "el terreno se hunde {worst:.2} m junto a la calzada en ({:.1}, {:.1})",
        worst_v[0],
        worst_v[2]
    );
}

// --------------------------------------- 4. desmonte con vaguada, sin pared

#[test]
fn a_gully_beside_a_cut_does_not_leave_a_vertical_wall() {
    // Ladera en desmonte (sube) con una vaguada a tres metros del arcén: el terreno no puede
    // caer en vertical desde el borde de la carretera.
    let terrain = |_x: f64, z: f64| {
        let hill = if z > 4.5 { (z - 4.5).min(30.0) } else { 0.0 };
        let gully = if (7.0..=11.0).contains(&z) {
            6.0 * (1.0 - ((z - 9.0) / 2.0).abs()).clamp(0.0, 1.0)
        } else {
            0.0
        };
        100.0 + hill - gully
    };
    let roads = [road(
        1,
        HighwayKind::Secondary,
        vec![1, 2],
        &[(-150.0, 0.0), (150.0, 0.0)],
        false,
        0,
    )];
    let scene = scene(&roads, &terrain, WaterInput::default(), 5.0);

    let mut worst_slope = 0.0_f64;
    let mut worst = ([0.0_f32; 3], [0.0_f32; 3]);
    for mesh in meshes(&scene, "1GRASS_tile") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let va = mesh.vertices[a as usize].pos;
                let vb = mesh.vertices[b as usize].pos;
                // Solo la franja pegada a la carretera.
                if va[2].abs() > 14.0 || vb[2].abs() > 14.0 || va[0].abs() > 160.0 {
                    continue;
                }
                let dx = ((vb[0] - va[0]) as f64).hypot((vb[2] - va[2]) as f64);
                if dx < 1e-6 {
                    continue;
                }
                let slope = (vb[1] - va[1]).abs() as f64 / dx;
                if slope > worst_slope {
                    worst_slope = slope;
                    worst = (va, vb);
                }
            }
        }
    }
    assert!(
        worst_slope <= 1.2,
        "pared de terreno de {:.1} m entre {:?} y {:?} (pendiente {worst_slope:.2})",
        (worst.0[1] - worst.1[1]).abs(),
        worst.0,
        worst.1
    );
}

// ------------------------------------------------ 5. muro solo con desmonte

#[test]
fn a_shallow_cut_does_not_raise_a_retaining_wall() {
    // Desmonte de 2,5 m: se resuelve con talud; un muro de contención ahí es un muro de la nada.
    let terrain = |_x: f64, z: f64| {
        if z > 4.5 {
            100.0 + (z - 4.5).min(2.5)
        } else {
            100.0
        }
    };
    let roads = [road(
        1,
        HighwayKind::Secondary,
        vec![1, 2],
        &[(-120.0, 0.0), (120.0, 0.0)],
        false,
        0,
    )];
    let scene = scene(&roads, &terrain, WaterInput::default(), 5.0);
    for wall in meshes(&scene, "1WALL_retaining") {
        for quad in wall.vertices.chunks(4) {
            let lo = quad.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
            let hi = quad.iter().map(|v| v.pos[1]).fold(f32::NEG_INFINITY, f32::max);
            let height = (hi - lo) as f64;
            assert!(
                height < 0.05,
                "muro de {height:.2} m donde solo hay un desmonte de 2,5 m ({})",
                wall.name
            );
        }
    }
}

#[test]
fn a_deep_cut_still_gets_its_retaining_wall() {
    // Desmonte de roca: el terreno sube 5,5 m casi en vertical junto al arcén.
    let terrain = |_x: f64, z: f64| if z > 4.0 { 105.5 } else { 100.0 };
    let roads = [road(
        1,
        HighwayKind::Secondary,
        vec![1, 2],
        &[(-120.0, 0.0), (120.0, 0.0)],
        false,
        0,
    )];
    let scene = scene(&roads, &terrain, WaterInput::default(), 5.0);
    let has_wall = meshes(&scene, "1WALL_retaining")
        .iter()
        .any(|m| !m.vertices.is_empty());
    assert!(has_wall, "un desmonte de más de 5 m tiene que retenerse con muro");
}

// ------------------------------------------------ 6. paso superior sintético y pretiles

#[test]
fn synthetic_overpass_has_headroom_no_pier_on_lower_road_and_no_terrain_overlap() {
    // Road A (X axis) passes over Road B (Z axis) on a bridge (`bridge=yes, layer=1`).
    let roads = [
        road(1, HighwayKind::Primary, vec![1, 2], &[(-140.0, 0.0), (-45.0, 0.0)], false, 0),
        road(2, HighwayKind::Primary, vec![2, 3], &[(-45.0, 0.0), (45.0, 0.0)], true, 1),
        road(3, HighwayKind::Primary, vec![3, 4], &[(45.0, 0.0), (140.0, 0.0)], false, 0),
        road(4, HighwayKind::Secondary, vec![5, 6], &[(0.0, -140.0), (0.0, 140.0)], false, 0),
    ];
    let flat = |_x: f64, _z: f64| 100.0;
    let scene = scene(&roads, &flat, WaterInput::default(), 5.0);

    // 1) Free headroom under the bridge deck above the lower road B at (0, 0) >= 4.5 m.
    let lower_y = surfaces_at(&scene, 0.0, 0.0)
        .into_iter()
        .map(|(y, _)| y)
        .fold(f64::INFINITY, f64::min);
    assert!(lower_y < 101.0, "lower road B at (0, 0) unexpected y={lower_y:.2}");

    let deck_min_y = meshes(&scene, "1WALL_bridge_deck")
        .iter()
        .flat_map(|m| {
            m.indices.as_chunks::<3>().0.iter().filter_map(|tri| {
                let va = m.vertices[tri[0] as usize].pos;
                let vb = m.vertices[tri[1] as usize].pos;
                let vc = m.vertices[tri[2] as usize].pos;
                let min_x = va[0].min(vb[0]).min(vc[0]);
                let max_x = va[0].max(vb[0]).max(vc[0]);
                let min_z = va[2].min(vb[2]).min(vc[2]);
                let max_z = va[2].max(vb[2]).max(vc[2]);
                if min_x <= 0.0 && max_x >= 0.0 && min_z <= 0.0 && max_z >= 0.0 {
                    Some(f64::from(va[1].min(vb[1]).min(vc[1])))
                } else {
                    None
                }
            })
        })
        .fold(f64::INFINITY, f64::min);
    assert!(deck_min_y.is_finite(), "missing bridge deck over crossing");
    let headroom = deck_min_y - lower_y;
    assert!(
        headroom >= 4.5,
        "bridge soffit headroom above lower road is only {headroom:.2} m (< 4.5 m)"
    );

    // 1b) La subida al tablero se conduce: ninguna pendiente de la calzada de arriba pasa del
    // 10 % en la rampa de acceso al paso superior.
    let mut previous: Option<(f64, f64)> = None;
    let mut worst_grade = 0.0_f64;
    for i in -60..=60 {
        let x = f64::from(i) * 1.5;
        let Some(y) = surfaces_at(&scene, x, 0.0).into_iter().map(|(y, _)| y).reduce(f64::max)
        else {
            previous = None;
            continue;
        };
        if let Some((px, py)) = previous {
            let grade = (y - py).abs() / (x - px).max(1e-6);
            worst_grade = worst_grade.max(grade);
        }
        previous = Some((x, y));
    }
    assert!(
        worst_grade <= 0.10,
        "la rampa del paso superior llega a una pendiente de {:.1} %",
        worst_grade * 100.0
    );

    // 2) No bridge mesh (parapets, piers, abutments, deck) invades either carriageway.
    for prefix in [
        "1WALL_bridge_deck",
        "1WALL_bridge_parapet_l",
        "1WALL_bridge_parapet_r",
        "1WALL_bridge_piers",
        "1WALL_bridge_abutment",
    ] {
        for m in meshes(&scene, prefix) {
            for v in &m.vertices {
                let x = f64::from(v.pos[0]);
                let y = f64::from(v.pos[1]);
                let z = f64::from(v.pos[2]);
                // Inside Road B carriageway (|x| < 2.8, |z| < 130): nothing below upper soffit.
                if x.abs() < 2.8 && z.abs() < 130.0 {
                    assert!(
                        y >= lower_y + 4.5 || y <= lower_y - 0.15,
                        "{} invades lower road B at ({x:.2}, {y:.2}, {z:.2}), lower_y={lower_y:.2}",
                        m.name
                    );
                }
                // Inside Road A carriageway (|x| < 130, |z| < 2.8): nothing pokes above upper road.
                if z.abs() < 2.8 && x.abs() < 130.0 {
                    let upper_y = surfaces_at(&scene, x, z)
                        .into_iter()
                        .map(|(ry, _)| ry)
                        .fold(f64::NEG_INFINITY, f64::max);
                    if upper_y.is_finite() {
                        assert!(
                            y <= upper_y + 0.02,
                            "{} pokes above upper road A at ({x:.2}, {y:.2}, {z:.2}), upper_y={upper_y:.2}",
                            m.name
                        );
                    }
                }
            }
        }
    }

    // 3) No terrain (`1GRASS_tile`) pokes above either carriageway.
    let grass = meshes(&scene, "1GRASS_tile");
    for s in (-100..=100).step_by(2) {
        let p = f64::from(s);
        // Check along Road A and Road B.
        for (x, z) in [(p, 0.0), (0.0, p)] {
            let road_tops = surfaces_at(&scene, x, z);
            let Some(min_road_y) = road_tops.iter().map(|(y, _)| *y).reduce(f64::min) else {
                continue;
            };
            for g in &grass {
                for tri in g.indices.as_chunks::<3>().0 {
                    let a = g.vertices[tri[0] as usize].pos;
                    let b = g.vertices[tri[1] as usize].pos;
                    let c = g.vertices[tri[2] as usize].pos;
                    let den = f64::from(b[2] - c[2]) * f64::from(a[0] - c[0])
                        + f64::from(c[0] - b[0]) * f64::from(a[2] - c[2]);
                    if den.abs() < 1e-9 {
                        continue;
                    }
                    let l0 = (f64::from(b[2] - c[2]) * (x - f64::from(c[0]))
                        + f64::from(c[0] - b[0]) * (z - f64::from(c[2])))
                        / den;
                    let l1 = (f64::from(c[2] - a[2]) * (x - f64::from(c[0]))
                        + f64::from(a[0] - c[0]) * (z - f64::from(c[2])))
                        / den;
                    let l2 = 1.0 - l0 - l1;
                    if l0 >= -1e-4 && l1 >= -1e-4 && l2 >= -1e-4 {
                        let gy = l0 * f64::from(a[1]) + l1 * f64::from(b[1]) + l2 * f64::from(c[1]);
                        assert!(
                            gy <= min_road_y - 0.02,
                            "terrain pokes at ({x:.1}, {z:.1}): gy={gy:.2} > road={min_road_y:.2}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn mid_route_bridge_parapets_stay_outside_carriageway_and_clear_junction_mouth() {
    // Main route crosses a bridge in the middle (`x = -20..20`), with a side street meeting
    // right at the bridge entry node (`x = -20`).
    let roads = [
        road(1, HighwayKind::Primary, vec![1, 2], &[(-120.0, 0.0), (-20.0, 0.0)], false, 0),
        road(2, HighwayKind::Primary, vec![2, 3], &[(-20.0, 0.0), (20.0, 0.0)], true, 1),
        road(3, HighwayKind::Primary, vec![3, 4], &[(20.0, 0.0), (120.0, 0.0)], false, 0),
        road(4, HighwayKind::Residential, vec![2, 5], &[(-20.0, 0.0), (-20.0, -80.0)], false, 0),
    ];
    let valley = |x: f64, _z: f64| 100.0 - 5.0 * (1.0 - (x.abs() / 18.0)).clamp(0.0, 1.0);
    let scene = scene_rally(&roads, &valley, &[(-115.0, 0.0), (115.0, 0.0)], 5.0);

    // Mid-route bridge must receive abutments and continuous parapets strictly within [-20, 20]
    // and strictly outside the 6m carriageway (|z| >= 3.02 m).
    assert!(
        !meshes(&scene, "1WALL_bridge_abutment").is_empty(),
        "mid-route bridge must emit abutments"
    );
    for m in meshes(&scene, "1WALL_bridge_abutment") {
        for v in &m.vertices {
            if v.pos[2].abs() < 2.9 {
                assert!(
                    v.pos[1] < 99.85,
                    "abutment pokes through carriageway at {:?}",
                    v.pos
                );
            }
        }
    }
    for prefix in ["1WALL_bridge_parapet_l", "1WALL_bridge_parapet_r"] {
        let list = meshes(&scene, prefix);
        assert!(!list.is_empty());
        for m in list {
            for v in &m.vertices {
                assert!(
                    v.pos[0] >= -20.5 && v.pos[0] <= 20.5,
                    "{} spills onto approach road at x={:.2}",
                    m.name,
                    v.pos[0]
                );
                assert!(
                    v.pos[2].abs() >= 3.01,
                    "{} overlaps carriageway at z={:.2}",
                    m.name,
                    v.pos[2]
                );
            }
        }
    }
    // Right parapet (negative Z, side of branch 4 at x=-20) must not block the side-street mouth.
    for m in meshes(&scene, "1WALL_bridge_parapet_r") {
        for v in &m.vertices {
            assert!(
                !(v.pos[0] >= -22.5 && v.pos[0] <= -17.5 && v.pos[2] < -2.9),
                "right parapet blocks side-street junction mouth at {:?}",
                v.pos
            );
        }
    }
}

// ------------------------------------- 7. el cauce sigue abierto bajo el tablero

/// Cota del terreno renderizado (`1GRASS`) en la vertical de `(x, z)`, la más alta.
fn terrain_at(scene: &GeneratedScene, x: f64, z: f64) -> Option<f64> {
    let mut top: Option<f64> = None;
    for mesh in meshes(scene, "1GRASS") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            if x < f64::from(a[0].min(b[0]).min(c[0])) - 0.01
                || x > f64::from(a[0].max(b[0]).max(c[0])) + 0.01
                || z < f64::from(a[2].min(b[2]).min(c[2])) - 0.01
                || z > f64::from(a[2].max(b[2]).max(c[2])) + 0.01
            {
                continue;
            }
            let den = f64::from(b[2] - c[2]) * f64::from(a[0] - c[0])
                + f64::from(c[0] - b[0]) * f64::from(a[2] - c[2]);
            if den.abs() < 1e-9 {
                continue;
            }
            let l0 = (f64::from(b[2] - c[2]) * (x - f64::from(c[0]))
                + f64::from(c[0] - b[0]) * (z - f64::from(c[2])))
                / den;
            let l1 = (f64::from(c[2] - a[2]) * (x - f64::from(c[0]))
                + f64::from(a[0] - c[0]) * (z - f64::from(c[2])))
                / den;
            let l2 = 1.0 - l0 - l1;
            if l0 >= -1e-4 && l1 >= -1e-4 && l2 >= -1e-4 {
                let y = l0 * f64::from(a[1]) + l1 * f64::from(b[1]) + l2 * f64::from(c[1]);
                top = Some(top.map_or(y, |t: f64| t.max(y)));
            }
        }
    }
    top
}

#[test]
fn the_ground_under_a_bridge_deck_keeps_the_channel_open() {
    // A street on a masonry bridge over a brook. The ground under the deck cannot be stamped a
    // hand's width below the asphalt: the brook has to go through the span, so the bed stays
    // dug under the whole tablero. A mound filling the arch is the "pyramid" in the middle of
    // the lane.
    let roads = [
        road(1, HighwayKind::Residential, vec![1, 2], &[(-60.0, 0.0), (-9.0, 0.0)], false, 0),
        road(2, HighwayKind::Residential, vec![2, 3], &[(-9.0, 0.0), (9.0, 0.0)], true, 1),
        road(3, HighwayKind::Residential, vec![3, 4], &[(9.0, 0.0), (60.0, 0.0)], false, 0),
    ];
    // A 1,5 m deep brook crossing the street at x = 0, six metres wide.
    let terrain = |x: f64, _z: f64| {
        let t = (1.0 - (x.abs() / 3.0)).clamp(0.0, 1.0);
        100.0 - 1.5 * t * t * (3.0 - 2.0 * t)
    };
    let water = WaterInput {
        waterways: vec![WaterwayInput {
            id: 3,
            kind: WaterwayKind::Stream,
            width_m: Some(2.0),
            ditch: false,
            dry: false,
            points: vec![Point2::new(0.0, -60.0), Point2::new(0.0, 60.0)],
        }],
        lakes: Vec::new(),
    };
    let scene = scene(&roads, &terrain, water, 2.5);

    let deck_y = surfaces_at(&scene, 0.0, 0.0)
        .into_iter()
        .map(|(y, _)| y)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(deck_y.is_finite(), "falta la calzada sobre el cauce");

    let ground = terrain_at(&scene, 0.0, 0.0).expect("falta el terreno bajo el tablero");
    assert!(
        ground <= 100.0 - 0.9,
        "el terreno bajo el tablero se queda a {:.2} m del cauce: la pirámide",
        ground - 98.5
    );
    assert!(
        deck_y - ground >= 1.5,
        "el vano queda tapado: tablero {deck_y:.2} m, terreno {ground:.2} m"
    );
}

// ------------------------------- 8. el tablero lleva acera, líneas y pretil con volumen

fn urban_bridge_scene() -> GeneratedScene {
    use terracorsa_road_solver::{RoadStreetTags, SidewalkTag, StreetAnnotations};
    // A village street with sidewalks on both sides and two lanes marked, on a bridge over a
    // two-metre brook: the deck is the street, so it carries what the street carries.
    let roads = [
        road(1, HighwayKind::Residential, vec![1, 2], &[(-60.0, 0.0), (-10.0, 0.0)], false, 0),
        road(2, HighwayKind::Residential, vec![2, 3], &[(-10.0, 0.0), (10.0, 0.0)], true, 1),
        road(3, HighwayKind::Residential, vec![3, 4], &[(10.0, 0.0), (60.0, 0.0)], false, 0),
    ];
    let terrain = |x: f64, _z: f64| 100.0 - 1.5 * (1.0 - (x.abs() / 3.0)).clamp(0.0, 1.0);
    let tags = RoadStreetTags {
        sidewalk: Some(SidewalkTag::Both),
        lanes: Some(2),
        lane_markings: Some(true),
        ..RoadStreetTags::default()
    };
    let annotations = StreetAnnotations::default().with_road_tags(1, tags).with_road_tags(2, tags).with_road_tags(3, tags);
    let graph = RoadGraph::from_roads(&roads).expect("grafo");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("modo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("cotas");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    })
    .with_street_annotations(annotations)
    .generate(&graph, &solved, &elevations, &terrain, &[])
}

#[test]
fn the_deck_carries_the_sidewalks_of_its_street() {
    let scene = urban_bridge_scene();
    let mut over_bridge = 0usize;
    for mesh in meshes(&scene, "1PAVEMENT_sidewalk") {
        for v in &mesh.vertices {
            if f64::from(v.pos[0]).abs() <= 8.0 {
                over_bridge += 1;
            }
        }
    }
    assert!(
        over_bridge >= 8,
        "la acera se corta en el puente: {over_bridge} vértices sobre el tablero"
    );
}

#[test]
fn the_deck_carries_the_lines_of_its_street() {
    // La pintura de la calzada no se corta porque haya un puente: el tablero pinta lo mismo
    // que la calle que lleva encima (salvo las bocas de los cruces de sus extremos).
    let scene = urban_bridge_scene();
    let mut over_bridge = 0usize;
    for mesh in scene.chunks.iter().flat_map(|c| c.meshes.iter()) {
        if !mesh.name.starts_with("markings") || !mesh.material.contains("marking") {
            continue;
        }
        for v in &mesh.vertices {
            if f64::from(v.pos[0]).abs() <= 8.0 {
                over_bridge += 1;
            }
        }
    }
    assert!(
        over_bridge >= 4,
        "el tablero no lleva líneas: {over_bridge} vértices de pintura sobre el puente"
    );
}

#[test]
fn bridge_parapets_have_a_kerb_and_a_coping() {
    let scene = urban_bridge_scene();
    let parapets = meshes(&scene, "1WALL_bridge_parapet");
    assert!(!parapets.is_empty(), "falta el pretil");
    let mut widest = 0.0_f64;
    let mut mid_face = 0usize;
    for mesh in &parapets {
        for v in &mesh.vertices {
            widest = widest.max(f64::from(v.pos[2]).abs() - 3.0);
        }
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize];
            let b = mesh.vertices[tri[1] as usize];
            let c = mesh.vertices[tri[2] as usize];
            if a.normal[1] > 0.9 && b.normal[1] > 0.9 && c.normal[1] > 0.9 {
                let y = f64::from(a.pos[1].min(b.pos[1]).min(c.pos[1]));
                // Un remate a media altura: el bordillo del pretil sobre el tablero.
                if (0.2..0.6).contains(&(y - 100.0)) {
                    mid_face += 1;
                }
            }
        }
    }
    assert!(
        widest >= 0.45,
        "el pretil es un muro liso de {widest:.2} m de canto, sin bordillo ni remate"
    );
    assert!(
        mid_face > 0,
        "el pretil no tiene cara horizontal a media altura (falta el bordillo)"
    );
}
