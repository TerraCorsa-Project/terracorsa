// SPDX-License-Identifier: AGPL-3.0-or-later

//! El borde de la calzada: la calzada, el arcén y el terreno tienen que ser la misma superficie.
//! Un escalón vertical o un triángulo degenerado deja ver el faldón negro por debajo del firme.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    TerrainSampler, TrackMode,
};

const ROAD_HALF_W: f64 = 3.0;

fn straight_rural_road() -> RoadInput {
    road_of_kind(HighwayKind::Secondary)
}

fn road_of_kind(kind: HighwayKind) -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Carretera de montaña".to_string()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some((ROAD_HALF_W * 2.0) as f32),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(400.0, 0.0)],
    }
}

fn generate(terrain: impl TerrainSampler) -> GeneratedScene {
    generate_road(straight_rural_road(), terrain)
}

fn generate_road(road: RoadInput, terrain: impl TerrainSampler) -> GeneratedScene {
    let graph = RoadGraph::from_roads(&[road]).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 0.0)),
                StageWaypoint::Coord(Point2::new(398.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default()).generate(&graph, &solved, &elevations, &terrain, &[])
}

fn meshes<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

/// Cota más alta de las mallas indicadas en `(x, z)`.
fn surface_at(found: &[&MeshData], x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for mesh in found {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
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
            best = Some(best.map_or(y, |current: f64| current.max(y)));
        }
    }
    best
}

#[test]
fn the_carriageway_edge_meets_the_verge_and_the_terrain_without_a_step() {
    // Ladera del 12 % de norte a sur: la cuneta y el talud salen de verdad, y el terreno del
    // lado de abajo queda por debajo del firme.
    let terrain = |_x: f64, z: f64| 100.0 - z * 0.12;
    let scene = generate(terrain);

    let drivable: Vec<&MeshData> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1ROAD"))
        .collect();
    let every_surface = meshes(&scene, "1");
    assert!(!drivable.is_empty(), "falta la calzada");

    let mut worst: f64 = 0.0;
    let mut worst_at: Option<(f64, f64, f64)> = None;
    let mut x = 10.0;
    while x <= 390.0 {
        for side in [-1.0, 1.0] {
            let edge_z = side * ROAD_HALF_W;
            let inside = surface_at(&drivable, x, edge_z - side * 0.02)
                .unwrap_or_else(|| panic!("no hay calzada a {x} m"));
            let outside = surface_at(&every_surface, x, edge_z + side * 0.05)
                .unwrap_or_else(|| panic!("no hay superficie a {x} m, z = {}", edge_z + 0.05));
            let step = (inside - outside).abs();
            if step > worst {
                worst = step;
                worst_at = Some((x, edge_z, outside - inside));
            }
        }
        x += 5.0;
    }
    assert!(
        worst <= 0.03,
        "escalón de {:.3} m en el borde de la calzada en {:?}",
        worst,
        worst_at
    );
}

#[test]
fn the_verge_and_the_terrain_have_no_degenerate_triangles() {
    let terrain = |_x: f64, z: f64| 100.0 - z * 0.12;
    let scene = generate(terrain);
    let mut checked = 0;
    for mesh in meshes(&scene, "1GRASS") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let area = 0.5
                * ((f64::from(b[0]) - f64::from(a[0])) * (f64::from(c[2]) - f64::from(a[2]))
                    - (f64::from(c[0]) - f64::from(a[0])) * (f64::from(b[2]) - f64::from(a[2])))
                .abs();
            checked += 1;
            assert!(
                area > 1e-3,
                "triángulo degenerado de {:.6} m² en '{}'",
                area,
                mesh.name
            );
        }
    }
    assert!(checked > 100, "no se ha mirado el borde: {checked} triángulos");
}

#[test]
fn a_flat_unclassified_road_has_grass_flush_with_the_asphalt() {
    // Un llano de cultivo con lomas suaves del 3 %: el terreno sube o baja menos de medio metro
    // junto al arcén, así que no hay cuneta de grava ni cara de tierra, y la hierba llega a ras
    // del firme como en la carretera real.
    let terrain = |_x: f64, z: f64| 100.0 + z * 0.03;
    let scene = generate_road(road_of_kind(HighwayKind::Unclassified), terrain);

    let drains = meshes(&scene, "1GRAVEL_drain");
    let drain_triangles: usize = drains.iter().map(|m| m.indices.len() / 3).sum();
    assert_eq!(
        drain_triangles, 0,
        "en el llano no hay cuneta: la grava taparía la hierba del borde"
    );

    let mut dirt_vertices = 0usize;
    let mut worst: Option<(f32, f32, f32)> = None;
    for mesh in scene.chunks.iter().flat_map(|c| c.meshes.iter()) {
        if !mesh.name.starts_with("1GRASS_verge") || mesh.mesh_material != MeshMaterial::Dirt {
            continue;
        }
        for vertex in &mesh.vertices {
            let outside = (f64::from(vertex.pos[2]).abs() - ROAD_HALF_W).max(0.0);
            dirt_vertices += 1;
            if outside < 0.5 {
                let distance = outside;
                match worst {
                    Some((best, _, _)) if best <= distance as f32 => {}
                    _ => worst = Some((distance as f32, vertex.pos[0], vertex.pos[2])),
                }
            }
        }
    }
    assert!(
        worst.is_none(),
        "una franja de tierra de {:.2} m junto al asfalto en ({}, {}) — {dirt_vertices} vértices de tierra",
        worst.map_or(0.0, |w| w.0),
        worst.map_or(0.0, |w| w.1),
        worst.map_or(0.0, |w| w.2),
    );
}

#[test]
fn an_urban_street_edge_has_no_step_either() {
    // Calle sin arcén ni cuneta (el perfil urbano no los lleva): el borde del firme es lo que
    // más enseña el faldón si el terreno se estampa por debajo.
    let terrain = |_x: f64, z: f64| 100.0 - z * 0.12;
    let scene = generate_road(road_of_kind(HighwayKind::Residential), terrain);

    let drivable: Vec<&MeshData> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1ROAD"))
        .collect();
    let every_surface = meshes(&scene, "1");
    assert!(!drivable.is_empty(), "falta la calzada");

    let mut worst: f64 = 0.0;
    let mut worst_at: Option<(f64, f64)> = None;
    let mut x = 10.0;
    while x <= 390.0 {
        for side in [-1.0, 1.0] {
            let edge_z = side * ROAD_HALF_W;
            let inside = surface_at(&drivable, x, edge_z - side * 0.02)
                .unwrap_or_else(|| panic!("no hay calzada a {x} m"));
            let outside = surface_at(&every_surface, x, edge_z + side * 0.05)
                .unwrap_or_else(|| panic!("no hay superficie a {x} m, z = {}", edge_z + 0.05));
            let step = (inside - outside).abs();
            if step > worst {
                worst = step;
                worst_at = Some((x, edge_z));
            }
        }
        x += 5.0;
    }
    assert!(
        worst <= 0.03,
        "escalón de {:.3} m en el borde de la calle en {:?}",
        worst,
        worst_at
    );
}

#[test]
fn a_tight_curve_on_a_hillside_leaves_no_knife_triangles() {
    // Curva cerrada con el terreno cayendo por fuera: las secciones del borde se juntan por el
    // interior y ahí salen las cuñas si no se cortan a tiempo.
    let road = RoadInput {
        id: 1,
        name: Some("Curva".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2, 3, 4, 5],
        points: vec![
            Point2::new(0.0, 0.0),
            Point2::new(60.0, 0.0),
            Point2::new(75.0, 15.0),
            Point2::new(75.0, 40.0),
            Point2::new(60.0, 55.0),
        ],
    };
    let terrain = |_x: f64, z: f64| 100.0 - z * 0.18;
    let graph = RoadGraph::from_roads(&[road]).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(2.0, 0.0)),
                StageWaypoint::Coord(Point2::new(62.0, 55.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene =
        MeshGenerator::new(MeshGenConfig::default()).generate(&graph, &solved, &elevations, &terrain, &[]);

    let mut worst = 0.0_f64;
    let mut worst_name = String::new();
    // Solo el borde: los bordes de hierba y el talud. Las teselas del terreno (`1GRASS_tile`,
    // `1GRASS_slope_tile`) son la ladera; sus caras de 45-50° salen con triángulos finos y la
    // proporción alto/planta no dice nada de ellas (la verticalidad la mide aparte
    // `ac_inspect cuchillas`).
    for mesh in meshes(&scene, "1GRASS_verge") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let area = 0.5
                * ((f64::from(b[0]) - f64::from(a[0])) * (f64::from(c[2]) - f64::from(a[2]))
                    - (f64::from(c[0]) - f64::from(a[0])) * (f64::from(b[2]) - f64::from(a[2])))
                .abs();
            let rise = [a[1], b[1], c[1]]
                .iter()
                .fold((f32::MAX, f32::MIN), |(lo, hi), &y| (lo.min(y), hi.max(y)));
            // Una cuchilla es un triángulo de menos de 0,2 m² de planta que sube más de medio
            // metro: se ve como una hoja suelta saliendo del talud.
            let knife = area < 0.2 && (rise.1 - rise.0) > 0.5;
            let ratio = (rise.1 - rise.0) as f64 / area.sqrt();
            if knife && ratio > worst {
                worst = ratio;
                worst_name = mesh.name.clone();
            }
        }
    }
    assert!(
        worst < 6.0,
        "cuchilla en '{worst_name}': {worst:.1} m de alto por raíz de m² de planta"
    );
}

#[test]
fn a_cut_beside_the_road_leaves_no_degenerate_triangles() {
    // Desmonte de 6 m a cuatro metros del borde de la calzada: el terreno fino que se afina para
    // no asomar sobre el firme deja triángulos en cuña si la altura no es continua.
    let terrain = |_x: f64, z: f64| if z > 4.0 { 106.0 } else { 100.0 };
    let scene = generate(terrain);

    let mut checked = 0;
    for mesh in meshes(&scene, "1GRASS") {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let area = 0.5
                * ((f64::from(b[0]) - f64::from(a[0])) * (f64::from(c[2]) - f64::from(a[2]))
                    - (f64::from(c[0]) - f64::from(a[0])) * (f64::from(b[2]) - f64::from(a[2])))
                .abs();
            let rise = [a[1], b[1], c[1]]
                .iter()
                .fold((f32::MAX, f32::MIN), |(lo, hi), &y| (lo.min(y), hi.max(y)));
            checked += 1;
            assert!(
                area > 1e-3 || (rise.1 - rise.0) < 0.05,
                "triángulo degenerado de {:.6} m² en '{}'",
                area,
                mesh.name
            );
        }
    }
    assert!(checked > 100, "no se ha mirado el borde: {checked} triángulos");
}

/// Centros de la cara de arriba de cada hito, en el orden en que se emiten.
fn delineator_posts(scene: &GeneratedScene) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for mesh in meshes(scene, "POST_delineator") {
        assert_eq!(
            mesh.vertices.len() % 20,
            0,
            "un hito son cinco caras de cuatro vértices"
        );
        for post in mesh.vertices.chunks(20) {
            let top = &post[16..20];
            let x: f64 = top.iter().map(|v| f64::from(v.pos[0])).sum::<f64>() / 4.0;
            let z: f64 = top.iter().map(|v| f64::from(v.pos[2])).sum::<f64>() / 4.0;
            out.push([x, z]);
        }
    }
    out
}

/// Huecos entre hitos consecutivos del mismo borde, a lo largo de la línea recta `x`.
fn gaps_along_x(posts: &[[f64; 2]], side: f64) -> Vec<f64> {
    let mut xs: Vec<f64> = posts
        .iter()
        .filter(|p| (p[1] - side).abs() < 0.3)
        .map(|p| p[0])
        .collect();
    xs.sort_by(f64::total_cmp);
    xs.windows(2).map(|w| w[1] - w[0]).collect()
}

#[test]
fn rural_delineator_posts_sit_fifty_metres_apart_and_closer_in_a_tight_curve() {
    // Recta larga por el llano: un hito cada 50 m en los dos bordes.
    let flat = |_x: f64, _z: f64| 100.0;
    let straight = generate_road(road_of_kind(HighwayKind::Unclassified), flat);
    let posts = delineator_posts(&straight);
    assert!(!posts.is_empty(), "la vía sin clasificar no lleva hitos de arista");
    for side in [-3.55_f64, 3.55] {
        let gaps = gaps_along_x(&posts, side);
        assert!(gaps.len() >= 5, "muy pocos hitos en el borde {side}");
        for gap in gaps {
            assert!(
                (45.0..=55.0).contains(&gap),
                "en recta los hitos van cada 50 m, no cada {gap:.1} m"
            );
        }
    }

    // Curva de 60 m de radio: más juntos que en recta.
    let radius = 60.0;
    let points: Vec<Point2> = (0..=120)
        .map(|i| {
            let a = -2.0 + 4.0 * i as f64 / 120.0;
            Point2::new(radius * a.sin(), radius * a.cos() - radius)
        })
        .collect();
    let curved = RoadInput {
        id: 1,
        name: Some("Curva de prueba".to_string()),
        kind: HighwayKind::Unclassified,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some((ROAD_HALF_W * 2.0) as f32),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (0..points.len() as u64)
            .map(|i| i + 1)
            .collect::<Vec<u64>>(),
        points: points.clone(),
    };
    let curve_scene = generate_road(curved, flat);
    let curve_posts = delineator_posts(&curve_scene);
    let mut arc: Vec<f64> = curve_posts
        .iter()
        .map(|p| p[0].atan2(p[1] + radius) * radius)
        .collect();
    arc.sort_by(f64::total_cmp);
    let gaps: Vec<f64> = arc.windows(2).map(|w| w[1] - w[0]).filter(|g| *g > 15.0).collect();
    assert!(
        gaps.len() >= 2,
        "muy pocos hitos en la curva: {} posts",
        curve_posts.len()
    );
    for gap in &gaps {
        assert!(
            (20.0..=30.0).contains(gap),
            "en una curva de 60 m los hitos van cada 25 m, no cada {gap:.1} m"
        );
    }
}
