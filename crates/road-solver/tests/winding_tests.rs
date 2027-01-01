// SPDX-License-Identifier: AGPL-3.0-or-later

//! Orden de vértices de las caras: Assetto Corsa descarta las caras traseras, así que un
//! triángulo con el orden invertido respecto a sus normales no se ve en el juego (el tejado sale
//! negro visto desde arriba). Para cada material, la normal geométrica `(b - a) × (c - a)` tiene
//! que apuntar en el mismo sentido que la normal media de sus vértices.

use std::collections::{BTreeMap, HashMap};

use terracorsa_road_solver::{
    BuildingInput, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, LakeInput,
    MeshData, MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput,
    RoadSurfaceType, StreetAnnotations, TrackMode, WaterInput, WaterwayInput, WaterwayKind,
};

fn road_with_nodes(
    id: u64,
    kind: HighwayKind,
    node_ids: &[u64],
    points: &[(f64, f64)],
) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: None,
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: node_ids.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn building(
    id: u64,
    polygon: &[(f64, f64)],
    height_m: f32,
    levels: Option<u32>,
    kind: Option<&str>,
) -> BuildingInput {
    BuildingInput {
        id,
        polygon: polygon.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
        height_m,
        levels,
        kind: kind.map(str::to_string),
        ..Default::default()
    }
}

/// Pueblo de prueba: dos calles que se cruzan (con su abanico de cruce) y edificios de los cuatro
/// tipos de cubierta (a dos aguas, a cuatro aguas, azotea con pretil y nave industrial).
fn town_scene() -> GeneratedScene {
    let roads = vec![
        road_with_nodes(
            1,
            HighwayKind::Primary,
            &[101, 102, 103],
            &[(-120.0, 0.0), (0.0, 0.0), (120.0, 0.0)],
        ),
        road_with_nodes(
            2,
            HighwayKind::Residential,
            &[201, 102, 203],
            &[(0.0, -120.0), (0.0, 0.0), (0.0, 120.0)],
        ),
        road_with_nodes(
            3,
            HighwayKind::Residential,
            &[301, 302],
            &[(-120.0, 90.0), (120.0, 90.0)],
        ),
    ];
    let buildings = vec![
        // Rectángulo convexo: cubierta a dos aguas / a cuatro aguas.
        building(
            11,
            &[(30.0, 30.0), (42.0, 30.0), (42.0, 41.0), (30.0, 41.0)],
            7.0,
            Some(2),
            Some("house"),
        ),
        // Hexágono: cubierta en pabellón con cumbrera en el centro.
        building(
            12,
            &[
                (60.0, 30.0),
                (68.0, 34.0),
                (68.0, 42.0),
                (60.0, 46.0),
                (52.0, 42.0),
                (52.0, 34.0),
            ],
            9.0,
            Some(3),
            None,
        ),
        // Edificio alto: azotea plana con pretil.
        building(
            13,
            &[(-70.0, 30.0), (-55.0, 30.0), (-55.0, 44.0), (-70.0, 44.0)],
            22.0,
            Some(7),
            Some("apartments"),
        ),
        // Nave industrial: cubierta metálica de poca pendiente.
        building(
            14,
            &[
                (-70.0, -80.0),
                (-20.0, -80.0),
                (-20.0, -50.0),
                (-70.0, -50.0),
            ],
            5.5,
            Some(2),
            Some("warehouse"),
        ),
        // Monumento: pretil almenado y tapa de piedra.
        building(
            15,
            &[(30.0, -60.0), (44.0, -60.0), (44.0, -46.0), (30.0, -46.0)],
            16.0,
            Some(5),
            Some("monument"),
        ),
    ];

    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    // El pueblo tiene un arroyo que lo cruza y una laguna al este: las dos láminas de agua
    // tienen que ir a favor de sus normales como todo lo demás.
    let water = WaterInput {
        waterways: vec![WaterwayInput {
            id: 21,
            kind: WaterwayKind::Stream,
            width_m: Some(4.0),
            ditch: false,
            dry: false,
            points: vec![Point2::new(-140.0, -30.0), Point2::new(140.0, -30.0)],
        }],
        lakes: vec![LakeInput {
            id: 22,
            polygon: vec![
                Point2::new(80.0, -110.0),
                Point2::new(130.0, -110.0),
                Point2::new(130.0, -60.0),
                Point2::new(80.0, -60.0),
            ],
        }],
    };
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .with_water(water)
        .generate(&graph, &solved, &elevations, &flat, &buildings)
}

struct MaterialWinding {
    total: usize,
    coherent: usize,
    offenders: BTreeMap<String, usize>,
}

impl MaterialWinding {
    fn share(&self) -> f64 {
        if self.total == 0 {
            return 1.0;
        }
        self.coherent as f64 / self.total as f64
    }
}

fn winding_by_material(meshes: &[&MeshData]) -> HashMap<MeshMaterial, MaterialWinding> {
    let mut stats: HashMap<MeshMaterial, MaterialWinding> = HashMap::new();
    for mesh in meshes {
        let entry = stats.entry(mesh.mesh_material).or_insert(MaterialWinding {
            total: 0,
            coherent: 0,
            offenders: BTreeMap::new(),
        });
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = &mesh.vertices[tri[0] as usize];
            let b = &mesh.vertices[tri[1] as usize];
            let c = &mesh.vertices[tri[2] as usize];
            let positive_is_coherent = coherent(a, b, c);
            // Un triángulo de área nula no dibuja nada: no cuenta ni a favor ni en contra.
            if positive_is_coherent.is_none() {
                continue;
            }
            entry.total += 1;
            if positive_is_coherent == Some(true) {
                entry.coherent += 1;
            } else {
                *entry.offenders.entry(mesh.name.clone()).or_insert(0) += 1;
            }
        }
    }
    stats
}

fn coherent(
    a: &terracorsa_road_solver::Vertex,
    b: &terracorsa_road_solver::Vertex,
    c: &terracorsa_road_solver::Vertex,
) -> Option<bool> {
    let u = [
        b.pos[0] - a.pos[0],
        b.pos[1] - a.pos[1],
        b.pos[2] - a.pos[2],
    ];
    let v = [
        c.pos[0] - a.pos[0],
        c.pos[1] - a.pos[1],
        c.pos[2] - a.pos[2],
    ];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let area = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if area < 1e-9 {
        return None;
    }
    let avg = [
        a.normal[0] + b.normal[0] + c.normal[0],
        a.normal[1] + b.normal[1] + c.normal[1],
        a.normal[2] + b.normal[2] + c.normal[2],
    ];
    let dot = n[0] * avg[0] + n[1] * avg[1] + n[2] * avg[2];
    Some(dot >= 0.0)
}

fn offenders_note(stats: &MaterialWinding) -> String {
    let mut worst: Vec<(&String, &usize)> = stats.offenders.iter().collect();
    worst.sort_by(|a, b| b.1.cmp(a.1));
    worst
        .iter()
        .take(3)
        .map(|(name, count)| format!("{name} ({count})"))
        .collect::<Vec<_>>()
        .join(", ")
}

#[test]
fn every_material_is_wound_towards_its_vertex_normals() {
    let scene = town_scene();
    let all: Vec<&MeshData> = scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect();
    assert!(!all.is_empty(), "la escena de prueba no generó mallas");
    let stats = winding_by_material(&all);

    let mut ordered: Vec<(&MeshMaterial, &MaterialWinding)> = stats.iter().collect();
    ordered.sort_by_key(|(material, _)| format!("{material:?}"));
    let mut report = String::from("material: triángulos coherentes / total\n");
    for (material, stat) in &ordered {
        report.push_str(&format!(
            "  {material:?}: {}/{} ({:.1}%){}\n",
            stat.coherent,
            stat.total,
            stat.share() * 100.0,
            if stat.offenders.is_empty() {
                String::new()
            } else {
                format!(" — peores mallas: {}", offenders_note(stat))
            }
        ));
    }

    for (material, stat) in &ordered {
        if **material == MeshMaterial::Roof {
            assert_eq!(
                stat.share(),
                1.0,
                "el tejado tiene que ir entero a favor de sus normales\n{report}"
            );
        } else {
            assert!(
                stat.share() >= 0.99,
                "{material:?} tiene menos del 99 % de triángulos a favor de sus normales\n{report}"
            );
        }
    }
}
