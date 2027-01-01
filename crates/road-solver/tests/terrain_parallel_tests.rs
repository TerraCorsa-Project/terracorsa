// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! El terreno se malla por filas de losetas a la vez: el resultado no puede depender de cuántos
//! hilos lo repartan ni del orden en que terminen, porque de ese orden sale el número de cada
//! malla en el `.kn5`.
//!
//! Las mallas de una casilla se comparan tal cual (nombre, vértices e índices) entre una tirada de
//! un hilo y otra de cuatro: cualquier trozo que se colara en otro sitio cambiaría la lista.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, MeshGenConfig, MeshGenerator, Point2, RoadGraph,
    RoadInput, RoadSurfaceType, StageWaypoint, TrackMode,
};

/// Un camino en diagonal por la caja, para que el terreno toque varias filas y columnas de losetas.
fn diagonal_road() -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Camino de prueba".into()),
        kind: terracorsa_road_solver::HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(700.0, 640.0)],
    }
}

fn hillside() -> impl Fn(f64, f64) -> f64 {
    move |x: f64, z: f64| 100.0 + 0.05 * x + 0.04 * z + 6.0 * (x / 90.0).sin()
}

/// Una tirada de la escena repartida entre `threads` hilos.
fn scene_digests(threads: usize) -> Vec<String> {
    let roads = [diagonal_road()];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let terrain = hillside();
    // En modo corredor se malla la calzada de la ruta y después se recorta lo que asoma sobre
    // ella: las dos pasadas que ahora van por casillas.
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(0.0, 0.0)),
                StageWaypoint::Coord(Point2::new(700.0, 640.0)),
            ],
            split_count: 0,
        })
        .expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let generator = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 8.0,
        ..MeshGenConfig::default()
    });
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .expect("pool");
    let scene = pool.install(|| generator.generate(&graph, &solved, &elevations, &terrain, &[]));
    scene
        .chunks
        .iter()
        .flat_map(|chunk| {
            chunk.meshes.iter().map(move |mesh| {
                let mut hash = Fnv::new();
                hash.eat_u64(chunk.cell_x as i64 as u64);
                hash.eat_u64(chunk.cell_z as i64 as u64);
                hash.eat(mesh.name.as_bytes());
                hash.eat_u64(mesh.vertices.len() as u64);
                for vertex in &mesh.vertices {
                    for channel in vertex.pos {
                        hash.eat(&channel.to_bits().to_le_bytes());
                    }
                    for channel in vertex.normal {
                        hash.eat(&channel.to_bits().to_le_bytes());
                    }
                    for channel in vertex.uv {
                        hash.eat(&channel.to_bits().to_le_bytes());
                    }
                }
                for index in &mesh.indices {
                    hash.eat(&index.to_le_bytes());
                }
                format!("{:016x}", hash.0)
            })
        })
        .collect()
}

struct Fnv(u64);

impl Fnv {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    fn eat(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.0 ^= u64::from(byte);
            self.0 = self.0.wrapping_mul(0x100_0000_01b3);
        }
    }

    fn eat_u64(&mut self, value: u64) {
        self.eat(&value.to_le_bytes());
    }
}

#[test]
fn the_terrain_is_the_same_with_one_thread_and_with_four() {
    let one = scene_digests(1);
    let four = scene_digests(4);
    assert!(
        !one.is_empty(),
        "la escena de prueba tiene que sacar mallas de terreno"
    );
    assert_eq!(
        one.len(),
        four.len(),
        "el reparto entre hilos cambió el número de mallas"
    );
    for (index, (a, b)) in one.iter().zip(four.iter()).enumerate() {
        assert_eq!(
            a, b,
            "la malla {index} cambió al repartir el terreno entre cuatro hilos"
        );
    }
}
