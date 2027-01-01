// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Puentes de sillería: un cruce corto de un camino rural se dibuja con arcos de piedra, y todo lo
//! demás sigue siendo el tablero de hormigón con sus pilas.
//!
//! Lo que se comprueba es lo que se puede medir en la malla: qué mallas aparecen, con qué
//! material, a qué altura llegan y —lo que no se puede romper— que la calzada no se mueve.

use terracorsa_road_solver::{
    BridgeStructure, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData,
    MeshGenConfig, MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint,
    TerrainSampler, TrackMode,
};

// ------------------------------------------------------------------ utilidades

/// Un camino cuyo vano `span_m` metros de largo va de `-span/2` a `+span/2` sobre el eje x.
fn road_with_bridge(
    id: u64,
    kind: HighwayKind,
    span_m: f64,
    structure: BridgeStructure,
) -> Vec<RoadInput> {
    let half = span_m * 0.5;
    // La entrada y la salida del puente, para que la rasante no acabe en el aire.
    vec![
        plain_road(
            id * 10 + 1,
            kind,
            vec![id * 100 + 1, id * 100 + 2],
            vec![(-half - 80.0, 0.0), (-half, 0.0)],
        ),
        RoadInput {
            id: id * 10 + 2,
            name: Some("Paso".into()),
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(6.0),
            oneway: false,
            bridge: true,
            bridge_structure: structure,
            tunnel: false,
            layer: 1,
            node_ids: vec![id * 100 + 2, id * 100 + 3],
            points: vec![Point2::new(-half, 0.0), Point2::new(half, 0.0)],
        },
        plain_road(
            id * 10 + 3,
            kind,
            vec![id * 100 + 3, id * 100 + 4],
            vec![(half, 0.0), (half + 80.0, 0.0)],
        ),
    ]
}

fn plain_road(id: u64, kind: HighwayKind, node_ids: Vec<u64>, pts: Vec<(f64, f64)>) -> RoadInput {
    RoadInput {
        id,
        name: Some("Camino".into()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points: pts.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Suelo llano a 100 m, con un cauce excavado en la banda del puente.
struct Gorge {
    bridge_half: f64,
    depth: f64,
}

impl TerrainSampler for Gorge {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let _ = z;
        if x.abs() < self.bridge_half {
            100.0 - self.depth
        } else {
            100.0
        }
    }
}

fn scene_of(roads: &[RoadInput], terrain: &dyn TerrainSampler) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::NodeId(roads[0].node_ids[0]),
                StageWaypoint::NodeId(roads[2].node_ids[1]),
            ],
            split_count: 0,
        })
        .expect("modo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 300.0,
        terrain_step_m: 10.0,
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

/// Altura de la calzada física en `(x, z)`, la más alta de las superficies de vía que lo cubren.
fn carriageway_y(scene: &GeneratedScene, x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.is_physics && m.name.starts_with("1ROAD_"))
    {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let den = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if den.abs() < 1e-6 {
                continue;
            }
            let w0 = ((b[2] - c[2]) * (x as f32 - c[0]) + (c[0] - b[0]) * (z as f32 - c[2])) / den;
            let w1 = ((c[2] - a[2]) * (x as f32 - c[0]) + (a[0] - c[0]) * (z as f32 - c[2])) / den;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                let y = f64::from(w0 * a[1] + w1 * b[1] + w2 * c[1]);
                best = Some(best.map_or(y, |prev: f64| prev.max(y)));
            }
        }
    }
    best
}

fn lowest_y(meshes: &[&MeshData]) -> f64 {
    meshes
        .iter()
        .flat_map(|m| m.vertices.iter().map(|v| f64::from(v.pos[1])))
        .fold(f64::INFINITY, f64::min)
}

// ------------------------------------------------------------ 1. arco de piedra

#[test]
fn a_short_untagged_bridge_on_a_minor_road_is_built_in_stone() {
    let roads = road_with_bridge(1, HighwayKind::Unclassified, 20.0, BridgeStructure::Unspecified);
    let terrain = Gorge { bridge_half: 10.0, depth: 8.0 };
    let scene = scene_of(&roads, &terrain);

    // Los muros de acompañamiento y las bóvedas son de piedra.
    let walls = meshes(&scene, "1WALL_bridge_stone_");
    assert!(
        !walls.is_empty(),
        "un puente corto de camino rural tiene que ser de sillería; mallas: {:?}",
        scene
            .chunks
            .iter()
            .flat_map(|c| c.meshes.iter())
            .filter(|m| m.name.contains("bridge"))
            .map(|m| m.name.clone())
            .collect::<Vec<_>>()
    );
    assert!(
        walls.iter().all(|m| m.mesh_material == terracorsa_road_solver::MeshMaterial::Stone),
        "la fábrica del puente tiene que dibujarse con piedra"
    );

    // Sin pilas de hormigón y sin losa: el arco aguanta el tablero.
    assert!(
        meshes(&scene, "1WALL_bridge_piers_").is_empty(),
        "un puente de un arco no lleva pilas"
    );
    assert!(
        meshes(&scene, "1WALL_bridge_deck_").is_empty(),
        "un puente de sillería no lleva la losa de canto de hormigón"
    );

    // El pretil de piedra va en la malla de los muros, que es de colisión: se reconoce por su
    // altura sobre el tablero, no por el nombre del hormigón.
    let deck_y = carriageway_y(&scene, 0.0, 0.0).expect("calzada sobre el puente");
    let stone_top = walls
        .iter()
        .flat_map(|m| m.vertices.iter().map(|v| f64::from(v.pos[1])))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        stone_top > deck_y + 0.8,
        "el pretil de sillería tiene que levantarse sobre el tablero: tablero {deck_y:.2}, \
         piedra hasta {stone_top:.2}"
    );
    for side in ["1WALL_bridge_stone_l_", "1WALL_bridge_stone_r_"] {
        let wall = meshes(&scene, side);
        assert!(!wall.is_empty(), "falta el muro de acompañamiento {side}");
        assert!(
            wall.iter().all(|m| m.is_physics),
            "el muro con su pretil es colisión: el coche no puede atravesarlo ({side})"
        );
    }
    let vault = meshes(&scene, "1WALL_bridge_stone_vault_");
    assert!(!vault.is_empty(), "falta la bóveda del arco");
    assert!(
        meshes(&scene, "1WALL_bridge_parapet_").is_empty(),
        "un puente de sillería no lleva el pretil de hormigón"
    );

    // La fábrica baja hasta el cauce, no se queda colgada bajo el tablero.
    let stone_bottom = lowest_y(&walls);
    assert!(
        stone_bottom <= 97.5,
        "los muros tienen que llegar al cauce (92 m), y llegan a {stone_bottom:.2} m"
    );
}

#[test]
fn a_long_bridge_keeps_the_deck_on_piers() {
    let roads = road_with_bridge(2, HighwayKind::Unclassified, 90.0, BridgeStructure::Unspecified);
    let terrain = Gorge { bridge_half: 45.0, depth: 14.0 };
    let scene = scene_of(&roads, &terrain);

    assert!(
        meshes(&scene, "1WALL_bridge_stone_").is_empty(),
        "noventa metros de vano no son el cruce corto de un puente viejo"
    );
    assert!(
        !meshes(&scene, "1WALL_bridge_deck_").is_empty(),
        "un vano largo lleva el tablero de hormigón"
    );
    assert!(
        !meshes(&scene, "1WALL_bridge_piers_").is_empty(),
        "un vano largo lleva pilas"
    );
}

#[test]
fn a_primary_road_keeps_the_deck_even_when_the_span_is_short() {
    let roads = road_with_bridge(3, HighwayKind::Primary, 16.0, BridgeStructure::Unspecified);
    let terrain = Gorge { bridge_half: 8.0, depth: 7.0 };
    let scene = scene_of(&roads, &terrain);

    assert!(
        meshes(&scene, "1WALL_bridge_stone_").is_empty(),
        "una carretera principal no cruza con arcos de sillería"
    );
    assert!(!meshes(&scene, "1WALL_bridge_deck_").is_empty());
}

#[test]
fn an_explicit_beam_structure_keeps_the_deck() {
    let roads = road_with_bridge(4, HighwayKind::Tertiary, 18.0, BridgeStructure::Deck);
    let terrain = Gorge { bridge_half: 9.0, depth: 7.0 };
    let scene = scene_of(&roads, &terrain);

    assert!(
        meshes(&scene, "1WALL_bridge_stone_").is_empty(),
        "`bridge:structure=beam` es un puente viga aunque el vano sea corto"
    );
    assert!(!meshes(&scene, "1WALL_bridge_deck_").is_empty());
}

#[test]
fn an_explicit_arch_structure_is_built_in_stone_however_long_the_span() {
    // La etiqueta manda sobre el vano: un puente de arco etiquetado se dibuja de piedra.
    let roads = road_with_bridge(5, HighwayKind::Secondary, 70.0, BridgeStructure::MasonryArch);
    let terrain = Gorge { bridge_half: 35.0, depth: 12.0 };
    let scene = scene_of(&roads, &terrain);

    assert!(
        !meshes(&scene, "1WALL_bridge_stone_").is_empty(),
        "la etiqueta de arco manda sobre la longitud del vano"
    );
    assert!(meshes(&scene, "1WALL_bridge_piers_").is_empty());
}

// -------------------------------------------------- 2. la calzada no se mueve

#[test]
fn the_drivable_deck_keeps_its_height_and_its_physics() {
    // El mismo camino con el mismo terreno, una vez con tablero y otra con arco: la calzada tiene
    // que quedar exactamente donde estaba.
    let deck_roads = road_with_bridge(6, HighwayKind::Unclassified, 20.0, BridgeStructure::Deck);
    let arch_roads =
        road_with_bridge(6, HighwayKind::Unclassified, 20.0, BridgeStructure::MasonryArch);
    let terrain = Gorge { bridge_half: 10.0, depth: 8.0 };
    let deck = scene_of(&deck_roads, &terrain);
    let arch = scene_of(&arch_roads, &terrain);

    let mut worst = 0.0_f64;
    for x in [-8.0, -4.0, 0.0, 4.0, 8.0] {
        let a = carriageway_y(&deck, x, 0.0).expect("calzada en el tablero");
        let b = carriageway_y(&arch, x, 0.0).expect("calzada en el arco");
        worst = worst.max((a - b).abs());
    }
    assert!(
        worst < 1e-3,
        "el arco ha movido la calzada {worst:.4} m respecto del tablero"
    );

    // Y sigue siendo calzada física, la superficie que pisa el coche.
    assert!(
        carriageway_y(&arch, 0.0, 0.0).is_some(),
        "sobre el puente de piedra falta la calzada física"
    );
}

/// Bottom edge of the outer face of one wall, sampled along it: `(x, y)` of the lowest vertex at
/// each `x` in `xs`.
fn wall_bottom_edge(scene: &GeneratedScene, xs: &[f64]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &x in xs {
        let mut best: Option<f64> = None;
        for mesh in meshes(scene, "1WALL_bridge_stone_l_") {
            for v in &mesh.vertices {
                if (f64::from(v.pos[0]) - x).abs() < 0.35 {
                    // The lowest vertex at this station: the foot of the wall or the intrados of
                    // the arch. The parapet above the deck is always higher, so it never wins.
                    let y = f64::from(v.pos[1]);
                    best = Some(best.map_or(y, |prev: f64| prev.min(y)));
                }
            }
        }
        if let Some(y) = best {
            out.push((x, y));
        }
    }
    out
}

#[test]
fn the_arch_of_the_wall_is_a_curve_and_not_a_staircase() {
    let roads = road_with_bridge(7, HighwayKind::Unclassified, 20.0, BridgeStructure::Unspecified);
    let terrain = Gorge { bridge_half: 10.0, depth: 8.0 };
    let scene = scene_of(&roads, &terrain);

    let xs: Vec<f64> = (0..=40).map(|i| -9.5 + i as f64 * 0.475).collect();
    let edge = wall_bottom_edge(&scene, &xs);
    assert!(
        edge.len() >= 20,
        "apenas hay borde inferior de muro que medir: {} muestras",
        edge.len()
    );

    // Sobre un arco el borde inferior sube hacia el centro y vuelve a bajar: hay un máximo en el
    // centro de la luz y no un escalón plano.
    let highest = edge
        .iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .copied()
        .expect("borde");
    assert!(
        highest.0.abs() < 3.0,
        "el punto más alto del arco está en x = {:.2}, no sobre el eje del cauce",
        highest.0
    );
    assert!(
        highest.1 > 93.0,
        "la clave del arco sube a {:.2} m, demasiado poco sobre el cauce",
        highest.1
    );

    // Y la curva tiene varios peldaños intermedios entre el arranque y la clave, no un solo
    // salto: eso es lo que distingue un arco de un agujero cuadrado.
    let mut levels: Vec<i64> = edge.iter().map(|&(_, y)| (y * 4.0).round() as i64).collect();
    levels.sort_unstable();
    levels.dedup();
    assert!(
        levels.len() >= 5,
        "el intradós solo tiene {} alturas distintas: es un escalón, no un arco",
        levels.len()
    );
}

#[test]
fn the_wall_of_the_bridge_is_a_solid_body() {
    // Las dos caras del muro y sus dos machones: desde el camino de la orilla no se ve el hueco
    // del interior, y el canto de la fábrica queda cerrado en los dos extremos del vano.
    let roads = road_with_bridge(8, HighwayKind::Unclassified, 20.0, BridgeStructure::Unspecified);
    let terrain = Gorge { bridge_half: 10.0, depth: 8.0 };
    let scene = scene_of(&roads, &terrain);

    for side in ["1WALL_bridge_stone_l_", "1WALL_bridge_stone_r_"] {
        let wall = meshes(&scene, side);
        assert!(!wall.is_empty(), "falta el muro {side}");
        // Los machones son caras casi verticales giradas al eje del puente: sus normales no
        // miran a los lados (`z`), sino a lo largo de la calzada (`x`).
        let end_faces = wall
            .iter()
            .flat_map(|m| m.indices.as_chunks::<3>().0.iter().map(move |tri| &m.vertices[tri[0] as usize]))
            .filter(|v| v.normal[2].abs() < 0.5 && v.normal[0].abs() > 0.5)
            .count();
        assert!(
            end_faces > 0,
            "el muro {side} deja el canto abierto: no hay cara de machón en los extremos"
        );
    }
}
