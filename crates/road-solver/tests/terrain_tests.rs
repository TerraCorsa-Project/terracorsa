// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! El terreno tiene que llegar a los dos lados de la carretera, sin agujeros ni paredes
//! verticales, y los muros de contención no pueden crecer sin límite.
//!
//! Los umbrales salen de la propia sección transversal: semi-anchura de la calzada (≤ 4 m) +
//! arcén (0,85 m) + cuneta (1,4 m) + un paso de malla de terreno (10 m aquí), con margen. Si no
//! hay suelo a 20 m a cada lado, en AC el coche se sale y cae.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, TrackMode,
};

const MAX_GROUND_DISTANCE_M: f64 = 20.0;
const MAX_WALL_HEIGHT_M: f64 = 6.5;

fn road_along_x(length_m: f64) -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Carretera de prueba".into()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(length_m, 0.0)],
    }
}

/// Ladera: desmonte a la izquierda (sube a 1:1 desde el borde) y terraplén a la derecha
/// (baja a 2:3). Fuera de la franja de la carretera el monte manda.
fn hillside() -> impl Fn(f64, f64) -> f64 {
    move |_x: f64, z: f64| {
        if z > 4.5 {
            100.0 + (z - 4.5).min(40.0)
        } else if z < -4.5 {
            100.0 - (-z - 4.5).min(60.0) * (2.0 / 3.0)
        } else {
            100.0
        }
    }
}

fn build(length_m: f64) -> (GeneratedScene, impl Fn(f64, f64) -> f64) {
    let roads = [road_along_x(length_m)];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let terrain = hillside();
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 10.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, &terrain, &[]);
    (scene, terrain)
}

fn meshes_named<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

fn terrain_vertices(scene: &GeneratedScene) -> Vec<[f32; 3]> {
    meshes_named(scene, "1GRASS_tile")
        .iter()
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect()
}

fn nearest_vertex_distance(
    grid: &std::collections::HashMap<(i32, i32), Vec<[f32; 3]>>,
    x: f64,
    z: f64,
    side: f64,
    dir: [f32; 3],
    cell: f64,
) -> f64 {
    let len = ((dir[0] * dir[0] + dir[2] * dir[2]) as f64).sqrt().max(1e-9);
    let left = [-dir[2] as f64 / len, dir[0] as f64 / len];
    let cx = (x / cell).floor() as i32;
    let cz = (z / cell).floor() as i32;
    let mut best = f64::INFINITY;
    for gx in (cx - 3)..=(cx + 3) {
        for gz in (cz - 3)..=(cz + 3) {
            let Some(list) = grid.get(&(gx, gz)) else {
                continue;
            };
            for v in list {
                let vx = v[0] as f64 - x;
                let vz = v[2] as f64 - z;
                if (vx * left[0] + vz * left[1] >= 0.0) == (side > 0.0) {
                    best = best.min((vx * vx + vz * vz).sqrt());
                }
            }
        }
    }
    best
}

#[test]
fn grass_meshes_belong_to_exactly_one_terrain_tile() {
    const CELL_M: f64 = 200.0;
    let (scene, _terrain) = build(300.0);
    let mut checked = 0_usize;
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|chunk| chunk.meshes.iter())
        .filter(|mesh| mesh.mesh_material == terracorsa_road_solver::MeshMaterial::Grass)
    {
        let (cell, slot) = {
            let text = match mesh.name.strip_prefix("1GRASS_tile_") {
                Some(rest) => rest,
                None => mesh
                    .name
                    .rsplit_once("__tile_")
                    .unwrap_or_else(|| panic!("malla de hierba sin loseta: {}", mesh.name))
                    .1,
            };
            let (cell_text, slot_text) = match text.find("_s") {
                Some(at) => (&text[..at], Some(&text[at + 2..])),
                None => (text, None),
            };
            let mut parts = cell_text.split('_');
            let cell = (
                parts.next().expect("cx").parse::<i32>().expect("cx"),
                parts.next().expect("cz").parse::<i32>().expect("cz"),
            );
            let slot = slot_text.map(|text| {
                let (sub_x, sub_y) = text.split_once('_').expect("slot");
                (
                    sub_x.parse::<i32>().expect("sub_x"),
                    sub_y.parse::<i32>().expect("sub_y"),
                )
            });
            (cell, slot)
        };
        // La loseta va entera, o partida en los cuartos que lleva su foto: el trozo mide la
        // mitad y su UV vuelve a ir de 0 a 1 dentro de él.
        let split = if slot.is_some() { 2.0 } else { 1.0 };
        let slot_m = CELL_M / split;
        let (sub_x, sub_y) = slot.unwrap_or((0, 0));
        let x0 = f64::from(cell.0) * CELL_M + f64::from(sub_x) * slot_m;
        let z0 = f64::from(cell.1) * CELL_M + f64::from(sub_y) * slot_m;
        for vertex in &mesh.vertices {
            let x = f64::from(vertex.pos[0]);
            let z = f64::from(vertex.pos[2]);
            assert!(
                (x - x0) >= -0.01 && (x - x0) <= slot_m + 0.01,
                "{} sale de su trozo en x: {x} no está en [{x0}, {}]",
                mesh.name,
                x0 + slot_m
            );
            assert!(
                (z - z0) >= -0.01 && (z - z0) <= slot_m + 0.01,
                "{} sale de su trozo en z: {z} no está en [{z0}, {}]",
                mesh.name,
                z0 + slot_m
            );
            let expected_u = ((x - x0) / slot_m) as f32;
            let expected_v = ((z - z0) / slot_m) as f32;
            assert!(
                (vertex.uv[0] - expected_u).abs() < 1e-4
                    && (vertex.uv[1] - expected_v).abs() < 1e-4,
                "{}: UV {:?} en ({x}, {z}) no es la de su trozo ({expected_u}, {expected_v})",
                mesh.name,
                vertex.uv
            );
        }
        checked += 1;
    }
    assert!(checked > 4, "la escena tiene que traer varias mallas de hierba");
}

#[test]
fn there_is_terrain_on_both_sides_of_every_spline_point() {
    let (scene, _terrain) = build(300.0);
    let vertices = terrain_vertices(&scene);
    assert!(!vertices.is_empty(), "la escena tiene que traer terreno");

    let cell = 10.0_f64;
    let mut grid: std::collections::HashMap<(i32, i32), Vec<[f32; 3]>> = Default::default();
    for v in &vertices {
        grid.entry((
            (v[0] as f64 / cell).floor() as i32,
            (v[2] as f64 / cell).floor() as i32,
        ))
        .or_default()
        .push(*v);
    }

    let points = &scene.ai_fast_lane;
    assert!(!points.is_empty(), "la escena tiene que traer la línea de la IA");
    let mut worst_left = 0.0_f64;
    let mut worst_right = 0.0_f64;
    for p in points {
        let d_left = nearest_vertex_distance(&grid, p.pos[0] as f64, p.pos[2] as f64, 1.0, p.dir, cell);
        let d_right = nearest_vertex_distance(&grid, p.pos[0] as f64, p.pos[2] as f64, -1.0, p.dir, cell);
        assert!(
            d_left <= MAX_GROUND_DISTANCE_M,
            "sin terreno a la izquierda de ({}, {}) a menos de {MAX_GROUND_DISTANCE_M} m: {d_left:.1} m",
            p.pos[0],
            p.pos[2]
        );
        assert!(
            d_right <= MAX_GROUND_DISTANCE_M,
            "sin terreno a la derecha de ({}, {}) a menos de {MAX_GROUND_DISTANCE_M} m: {d_right:.1} m",
            p.pos[0],
            p.pos[2]
        );
        worst_left = worst_left.max(d_left);
        worst_right = worst_right.max(d_right);
    }
    assert!(worst_left.is_finite() && worst_right.is_finite());
}

#[test]
fn terrain_extends_at_least_150_m_past_the_start_and_the_finish() {
    // Sin suelo más allá del arco, en AC el coche se sale de la malla y cae al vacío. 200 m son
    // unos 6 s a 120 km/h: dan para levantar el pie y girar sin salirse del mundo.
    let (scene, _terrain) = build(300.0);
    let vertices = terrain_vertices(&scene);
    assert!(!vertices.is_empty(), "la escena tiene que traer terreno");
    let min_x = vertices.iter().map(|v| v[0] as f64).fold(f64::INFINITY, f64::min);
    let max_x = vertices.iter().map(|v| v[0] as f64).fold(f64::NEG_INFINITY, f64::max);
    assert!(
        min_x <= -150.0,
        "el terreno solo llega a {:.0} m antes de la salida (x = 0)",
        min_x
    );
    assert!(
        max_x >= 450.0,
        "el terreno solo llega a {:.0} m, con la meta en x = 300",
        max_x
    );
}

#[test]
fn terrain_has_no_vertical_walls_between_neighbour_vertices() {
    let (scene, _terrain) = build(300.0);
    let mut max_slope = 0.0_f64;
    let mut max_dy = 0.0_f64;
    let mut worst = ([0.0_f32; 3], [0.0_f32; 3]);
    let mut shortest_step = f64::INFINITY;
    for mesh in meshes_named(&scene, "1GRASS_tile") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let va = mesh.vertices[a as usize].pos;
                let vb = mesh.vertices[b as usize].pos;
                let dx = ((vb[0] - va[0]) as f64).hypot((vb[2] - va[2]) as f64);
                let dy = (vb[1] - va[1]).abs() as f64;
                if dx < 1e-6 {
                    assert!(dy < 0.5, "dos vértices a la misma altura en planta con {dy:.2} m de salto");
                    continue;
                }
                shortest_step = shortest_step.min(dx);
                if dy / dx > max_slope {
                    max_slope = dy / dx;
                    worst = (va, vb);
                }
                max_dy = max_dy.max(dy);
            }
        }
    }
    // Las aristas del borde de la vía se subdividen hasta ~0,6 m para que el terreno siga la
    // sección del talud; las de las lindes y las lejos de la vía conservan el paso base.
    assert!(
        shortest_step >= 0.6,
        "ninguna arista refinada del terreno puede colapsar: {shortest_step:.2} m"
    );
    // El talud de proyecto es 1H:1V como mucho; el monte de esta prueba sube a 1:1.
    assert!(
        max_slope <= 1.2,
        "salto vertical de {max_dy:.1} m: pendiente {max_slope:.2} m/m entre {:?} y {:?}",
        worst.0,
        worst.1
    );
}

#[test]
fn retaining_walls_stay_below_the_height_limit() {
    // Desmonte de roca de cinco metros y medio: es el caso en que un muro está justificado. La
    // ladera suave de `hillside` se resuelve con talud (un muro de 1,5 m a lo largo de
    // kilómetros es precisamente lo que no queremos).
    let roads = [road_along_x(300.0)];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let terrain = |_x: f64, z: f64| if z > 4.0 { 105.5 } else { 100.0 };
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 10.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, &terrain, &[]);
    let walls = meshes_named(&scene, "1WALL_retaining");
    assert!(
        !walls.is_empty(),
        "un desmonte de seis metros junto al arcén tiene que dejar muro"
    );
    for wall in walls {
        let vertices = &wall.vertices;
        assert_eq!(vertices.len() % 4, 0, "los muros se emiten por cuadriláteros");
        for quad in vertices.chunks(4) {
            let y_min = quad.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
            let y_max = quad
                .iter()
                .map(|v| v.pos[1])
                .fold(f32::NEG_INFINITY, f32::max);
            let height = (y_max - y_min) as f64;
            assert!(
                height <= MAX_WALL_HEIGHT_M,
                "muro de {height:.2} m en {} (límite {MAX_WALL_HEIGHT_M} m)",
                wall.name
            );
        }
    }
}

fn barycentric_tri_y(p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], x: f64, z: f64) -> Option<f64> {
    let (x0, y0, z0) = (f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2]));
    let (x1, y1, z1) = (f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2]));
    let (x2, y2, z2) = (f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2]));
    let den = (z1 - z2) * (x0 - x2) + (x2 - x1) * (z0 - z2);
    if den.abs() < 1e-9 {
        return None;
    }
    let w0 = ((z1 - z2) * (x - x2) + (x2 - x1) * (z - z2)) / den;
    let w1 = ((z2 - z0) * (x - x2) + (x0 - x2) * (z - z2)) / den;
    let w2 = 1.0 - w0 - w1;
    if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
        Some(w0 * y0 + w1 * y1 + w2 * y2)
    } else {
        None
    }
}

fn sample_mesh_max_y(mesh: &MeshData, x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let p0 = mesh.vertices[tri[0] as usize].pos;
        let p1 = mesh.vertices[tri[1] as usize].pos;
        let p2 = mesh.vertices[tri[2] as usize].pos;
        let min_x = f64::from(p0[0].min(p1[0]).min(p2[0])) - 1e-4;
        let max_x = f64::from(p0[0].max(p1[0]).max(p2[0])) + 1e-4;
        let min_z = f64::from(p0[2].min(p1[2]).min(p2[2])) - 1e-4;
        let max_z = f64::from(p0[2].max(p1[2]).max(p2[2])) + 1e-4;
        if x < min_x || x > max_x || z < min_z || z > max_z {
            continue;
        }
        if let Some(y) = barycentric_tri_y(p0, p1, p2, x, z) {
            best = Some(best.map_or(y, |cur| cur.max(y)));
        }
    }
    best
}

#[test]
fn steep_eight_meter_cut_and_climbing_branch_never_poke_above_road_platform() {
    // Main two-lane road along +X crossed by a climbing narrow branch up an 8 m hillside shelf.
    let main_road = RoadInput {
        id: 1,
        name: Some("Eje principal".into()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2, 3],
        points: vec![
            Point2::new(0.0, 0.0),
            Point2::new(100.0, 0.0),
            Point2::new(200.0, 0.0),
        ],
    };
    let branch_track = RoadInput {
        id: 2,
        name: Some("Camino ascendente".into()),
        kind: HighwayKind::Track,
        surface: RoadSurfaceType::Gravel,
        lanes: 1,
        width_m: Some(3.2),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![2, 10, 11],
        points: vec![
            Point2::new(100.0, 0.0),
            Point2::new(100.0, -15.0),
            Point2::new(100.0, -90.0),
        ],
    };
    let hillside_8m = |_x: f64, z: f64| -> f64 {
        if z >= -1.0 {
            100.0
        } else {
            let t = ((-z - 1.0) / 8.0).clamp(0.0, 1.0);
            let smooth = t * t * (3.0 - 2.0 * t);
            100.0 + 8.0 * smooth
        }
    };
    let roads = [main_road, branch_track];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &hillside_8m)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, &hillside_8m, &[]);

    let road_meshes: Vec<&MeshData> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1ROAD") && m.is_physics)
        .collect();
    let grass_meshes = meshes_named(&scene, "1GRASS");
    assert!(!road_meshes.is_empty());
    assert!(!grass_meshes.is_empty());

    let mut worst_excess = f64::NEG_INFINITY;
    let mut worst_pos = (0.0, 0.0);
    for xi in 20..=180 {
        let x = xi as f64;
        for zi in -6..=6 {
            let z = zi as f64 * 0.5;
            let Some(road_y) = road_meshes
                .iter()
                .filter_map(|m| sample_mesh_max_y(m, x, z))
                .fold(None, |acc: Option<f64>, v| Some(acc.map_or(v, |c| c.max(v))))
            else {
                continue;
            };
            if let Some(grass_y) = grass_meshes
                .iter()
                .filter_map(|m| sample_mesh_max_y(m, x, z))
                .fold(None, |acc: Option<f64>, v| Some(acc.map_or(v, |c| c.max(v))))
            {
                let diff = grass_y - road_y;
                if diff > worst_excess {
                    worst_excess = diff;
                    worst_pos = (x, z);
                }
            }
        }
    }
    assert!(
        worst_excess <= -0.02,
        "ninguna malla 1GRASS puede asomar sobre la plataforma de calzada (peor exceso {worst_excess:+.3} m en {worst_pos:?})"
    );
}

#[test]
fn the_terrain_tile_the_road_crosses_is_cut_into_photo_slots() {
    // Una baldosa junto a la carretera lleva cuatro fotos de su cuarta parte; las demás siguen
    // enteras. El corte cae sobre una línea de vértices de la rejilla, así que ningún triángulo
    // queda a caballo y las UV de cada trozo vuelven a ir de 0 a 1.
    let (scene, _terrain) = build(300.0);
    let tiles = meshes_named(&scene, "1GRASS_tile_");
    assert!(!tiles.is_empty(), "la escena tiene que traer terreno");
    let split: Vec<&&MeshData> = tiles.iter().filter(|m| m.name.contains("_s")).collect();
    assert!(
        !split.is_empty(),
        "la loseta que pisa la carretera tiene que ir partida: {:?}",
        tiles.iter().map(|m| &m.name).collect::<Vec<_>>()
    );
    for piece in split {
        let slot_x0 = piece
            .vertices
            .iter()
            .map(|v| f64::from(v.pos[0]))
            .fold(f64::INFINITY, f64::min);
        let slot_x1 = piece
            .vertices
            .iter()
            .map(|v| f64::from(v.pos[0]))
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            slot_x1 - slot_x0 <= 100.0 + 1e-6,
            "{} mide {:.1} m: tiene que ser la cuarta parte de la baldosa",
            piece.name,
            slot_x1 - slot_x0
        );
    }
}

