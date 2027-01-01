// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cauces y láminas de agua en la malla del terreno.
//!
//! El terreno se hunde por donde pasa un río y la lámina queda entre el fondo y la orilla; la
//! cota del agua baja siempre aguas abajo, los lagos son planos, y el agua es solo dibujo: no
//! lleva prefijo de superficie ni sustituye al terreno, que es el que tiene física.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, LakeInput, MeshData,
    MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadSurfaceType,
    SurfaceKind, TerrainSampler, TrackMode, WaterBand, WaterInput, WaterPlan, WaterwayInput,
    WaterwayKind,
};

const BANK_Y: f64 = 100.0;

fn band(points: &[(f64, f64)]) -> Vec<Point2> {
    points.iter().map(|&(x, z)| Point2::new(x, z)).collect()
}

fn road(id: u64, points: &[(f64, f64)]) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Road {id}")),
        kind: HighwayKind::Residential,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (0..points.len() as u64).map(|i| id * 100 + i + 1).collect(),
        points: band(points),
    }
}

fn river(points: &[(f64, f64)], width_m: Option<f64>) -> WaterwayInput {
    WaterwayInput {
        id: 7,
        kind: WaterwayKind::River,
        width_m,
        ditch: false,
        dry: false,
        points: band(points),
    }
}

fn scene_with_water(terrain: &dyn TerrainSampler, water: WaterInput) -> GeneratedScene {
    // The road runs parallel to the river and far from it, so nothing here is the road's doing.
    let roads = vec![road(1, &[(-150.0, 70.0), (150.0, 70.0)])];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 10.0,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, terrain, &[])
}

fn meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

fn terrain_vertices(scene: &GeneratedScene) -> Vec<[f32; 3]> {
    meshes(scene)
        .iter()
        .filter(|m| m.surface_kind == SurfaceKind::Grass)
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect()
}

fn water_vertices(scene: &GeneratedScene) -> Vec<[f32; 3]> {
    meshes(scene)
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Water)
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect()
}

#[test]
fn the_channel_is_dug_under_the_axis_and_the_sheet_sits_between_bed_and_bank() {
    let flat = |_: f64, _: f64| BANK_Y;
    let scene = scene_with_water(
        &flat,
        WaterInput {
            waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
            lakes: Vec::new(),
        },
    );
    let terrain = terrain_vertices(&scene);
    assert!(!terrain.is_empty(), "the scene needs terrain to dig into");

    let axis: Vec<f32> = terrain
        .iter()
        .filter(|v| v[2].abs() <= 1.0 && v[0].abs() <= 140.0)
        .map(|v| v[1])
        .collect();
    assert!(!axis.is_empty(), "terrain must be meshed over the river axis");
    let bed = axis.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    assert!(
        bed <= (BANK_Y - 0.5) as f32,
        "the ground under the axis must be below the banks, got {bed}"
    );

    let banks: Vec<f32> = terrain
        .iter()
        .filter(|v| (20.0..=45.0).contains(&v[2].abs()))
        .map(|v| v[1])
        .collect();
    assert!(!banks.is_empty(), "there must be untouched banks");
    for h in &banks {
        assert!(
            (*h - BANK_Y as f32).abs() < 1e-2,
            "the banks must keep their natural height, got {h}"
        );
    }

    let water = water_vertices(&scene);
    assert!(!water.is_empty(), "a river needs a water sheet");
    for mesh in meshes(&scene)
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Water)
    {
        assert!(
            !mesh.indices.is_empty(),
            "{} has vertices but no triangles, so nothing would be drawn",
            mesh.name
        );
        assert_eq!(mesh.indices.len() % 3, 0, "{} has ragged indices", mesh.name);
    }
    let lowest_bed = axis.iter().copied().fold(f32::INFINITY, f32::min);
    for v in &water {
        assert!(
            v[1] > lowest_bed,
            "the sheet ({}) has to sit above the bed ({lowest_bed})",
            v[1]
        );
        assert!(
            v[1] < bank_top(&banks),
            "the sheet ({}) has to sit below the bank top ({})",
            v[1],
            bank_top(&banks)
        );
    }

    // No staircase on the dry bank: from the water edge outwards the ground only climbs, gently.
    // The strip stops 30 m short of the road, whose own stitching halo lowers the ground.
    let mut profile: Vec<(f32, f32)> = terrain
        .iter()
        .filter(|v| v[0].abs() <= 1.0 && v[2].abs() <= 40.0)
        .map(|v| (v[2].abs(), v[1]))
        .collect();
    profile.sort_by(|a, b| a.0.total_cmp(&b.0));
    for pair in profile.windows(2) {
        assert!(
            pair[1].1 >= pair[0].1 - 1e-3,
            "the bank must climb outwards, got {} then {} at |z| {} and {}",
            pair[0].1,
            pair[1].1,
            pair[0].0,
            pair[1].0
        );
        assert!(
            pair[1].1 - pair[0].1 <= 1.5,
            "a bank cell cannot step up {} m at |z| {}",
            pair[1].1 - pair[0].1,
            pair[1].0
        );
    }
}

fn bank_top(banks: &[f32]) -> f32 {
    banks.iter().copied().fold(f32::NEG_INFINITY, f32::max) - 1e-3
}

#[test]
fn the_sheet_never_climbs_downstream() {
    // The ground falls towards +X, so that is where the water runs.
    let slope = |x: f64, _z: f64| BANK_Y - 0.02 * x;
    let scene = scene_with_water(
        &slope,
        WaterInput {
            // Drawn uphill on purpose: OSM does not guarantee the drawing direction.
            waterways: vec![river(&[(150.0, 0.0), (-150.0, 0.0)], Some(10.0))],
            lakes: Vec::new(),
        },
    );
    let mut water = water_vertices(&scene);
    assert!(!water.is_empty(), "a river needs a water sheet");
    water.sort_by(|a, b| a[0].total_cmp(&b[0]));
    for pair in water.windows(2) {
        assert!(
            pair[1][1] <= pair[0][1] + 1e-3,
            "the sheet climbed downstream: {} at x={} then {} at x={}",
            pair[0][1],
            pair[0][0],
            pair[1][1],
            pair[1][0]
        );
    }
    let upstream = water.first().expect("sheet")[1];
    let downstream = water.last().expect("sheet")[1];
    assert!(
        upstream - downstream >= 1.5,
        "the sheet must follow the slope downhill, got {upstream} -> {downstream}"
    );
}

#[test]
fn a_lake_polygon_is_flat_and_the_ground_is_hollowed_under_it() {
    let slope = |x: f64, _z: f64| BANK_Y + 0.05 * x;
    let polygon = band(&[(20.0, 20.0), (80.0, 20.0), (80.0, 80.0), (20.0, 80.0)]);
    let scene = scene_with_water(
        &slope,
        WaterInput {
            waterways: Vec::new(),
            lakes: vec![LakeInput { id: 9, polygon }],
        },
    );
    let water = water_vertices(&scene);
    assert!(!water.is_empty(), "a lake needs a water sheet");
    let level = water[0][1];
    for v in &water {
        assert!(
            (v[1] - level).abs() < 1e-3,
            "a lake sheet is flat, got {level} and {}",
            v[1]
        );
    }
    assert!(
        (level as f64) < BANK_Y + 0.05 * 20.0,
        "the lake sits at the lowest point of its shore, got {level}"
    );

    let terrain = terrain_vertices(&scene);
    let inside: Vec<&[f32; 3]> = terrain
        .iter()
        .filter(|v| (25.0..=75.0).contains(&v[0]) && (25.0..=75.0).contains(&v[2]))
        .collect();
    assert!(!inside.is_empty(), "the lake needs ground under it");
    for v in &inside {
        assert!(
            v[1] < level - 0.05,
            "the ground inside the lake cannot poke above the sheet: {} at ({}, {})",
            v[1],
            v[0],
            v[2]
        );
    }
}

#[test]
fn water_is_visual_only_and_the_bed_stays_drivable_ground() {
    let flat = |_: f64, _: f64| BANK_Y;
    let scene = scene_with_water(
        &flat,
        WaterInput {
            waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
            lakes: Vec::new(),
        },
    );
    let all = meshes(&scene);
    let water_meshes: Vec<&&MeshData> = all
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Water)
        .collect();
    assert!(!water_meshes.is_empty());
    for mesh in &water_meshes {
        assert!(
            !mesh.is_physics,
            "the sheet is a picture, not a surface: {}",
            mesh.name
        );
        let first = mesh.name.chars().next().expect("a mesh needs a name");
        assert!(
            first.is_alphabetic(),
            "{} starts with a digit, AC would read it as a surface",
            mesh.name
        );
        for prefix in ["1ROAD", "1GRASS", "1KERB", "1DIRT", "1SAND", "1WALL", "1WATER"] {
            assert!(
                !mesh.name.starts_with(prefix),
                "{} carries the surface prefix {prefix}",
                mesh.name
            );
        }
    }

    // The bed is the terrain itself, and the terrain is what the wheels touch.
    let bed = all
        .iter()
        .filter(|m| m.surface_kind == SurfaceKind::Grass && m.is_physics)
        .find(|m| m.name.starts_with("1GRASS"))
        .expect("the bed must be a physics terrain mesh");
    assert!(bed.is_physics);
}

#[test]
fn a_creek_crossing_the_road_goes_through_a_culvert() {
    // A plateau with a 6 m ravine crossing it; the road runs along +x over the ravine at (0, 0).
    let terrain = |x: f64, _z: f64| BANK_Y - 6.0 * (-(x * x) / (2.0 * 12.0 * 12.0)).exp();
    let water = WaterInput {
        waterways: vec![WaterwayInput {
            id: 9,
            kind: WaterwayKind::Stream,
            width_m: Some(3.0),
            ditch: false,
            dry: false,
            points: band(&[(0.0, -120.0), (0.0, 120.0)]),
        }],
        lakes: Vec::new(),
    };
    let roads = vec![road(1, &[(-150.0, 0.0), (0.0, 0.0), (150.0, 0.0)])];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(water.clone())
        .solve(&graph, &terrain)
        .expect("elevations");

    // La rasante va sobre el terraplén: en el cruce no baja al cauce. 10 cm es el margen para
    // una boca de obra de 24 m interpolada entre dos puntos que el terreno no pone a la misma
    // cota; una carretera de verdad no baja nada.
    let dip = elevations.edge_points[0]
        .iter()
        .filter(|p| p.x.abs() <= 6.0)
        .map(|p| BANK_Y - p.y)
        .fold(0.0_f64, f64::max);
    assert!(
        dip < 0.10,
        "la rasante baja {dip:.2} m hacia el cauce en el cruce"
    );

    // Y el agua no se dibuja sobre la calzada: queda cortada a la entrada y salida del caño.
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 5.0,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &terrain, &[]);
    let wet_road: Vec<[f32; 3]> = meshes(&scene)
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Water)
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .filter(|v| v[2].abs() <= 4.0 && v[0].abs() <= 13.0)
        .collect();
    assert!(
        wet_road.is_empty(),
        "hay {} vertices de agua sobre la calzada, el primero en {:?}",
        wet_road.len(),
        wet_road.first()
    );
}

/// Cota de la lámina en la vertical de `(x, z)`, si hay agua dibujada ahí.
fn water_at(scene: &GeneratedScene, x: f64, z: f64) -> Option<f32> {
    let mut level: Option<f32> = None;
    for mesh in meshes(scene)
        .iter()
        .filter(|m| m.mesh_material == MeshMaterial::Water)
    {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices[tri[0] as usize].pos;
            let b = mesh.vertices[tri[1] as usize].pos;
            let c = mesh.vertices[tri[2] as usize].pos;
            let xf = x as f32;
            let zf = z as f32;
            if xf < a[0].min(b[0]).min(c[0]) - 0.01 || xf > a[0].max(b[0]).max(c[0]) + 0.01 {
                continue;
            }
            if zf < a[2].min(b[2]).min(c[2]) - 0.01 || zf > a[2].max(b[2]).max(c[2]) + 0.01 {
                continue;
            }
            let den = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if den.abs() < 1e-9 {
                continue;
            }
            let l0 = ((b[2] - c[2]) * (xf - c[0]) + (c[0] - b[0]) * (zf - c[2])) / den;
            let l1 = ((c[2] - a[2]) * (xf - c[0]) + (a[0] - c[0]) * (zf - c[2])) / den;
            let l2 = 1.0 - l0 - l1;
            if l0 >= -1e-4 && l1 >= -1e-4 && l2 >= -1e-4 {
                let y = l0 * a[1] + l1 * b[1] + l2 * c[1];
                level = Some(level.map_or(y, |t: f32| t.max(y)));
            }
        }
    }
    level
}

#[test]
fn a_stream_running_along_a_street_is_not_cut_into_culverts() {
    // The river runs along the street, seven metres from its edge: in a village that is the
    // normal way of things. A culvert is where a brook crosses *under* the carriageway, so the
    // water has to run whole along the street and its bed has to stay dug, not become a chain
    // of paved-over gaps.
    let flat = |_: f64, _: f64| BANK_Y;
    let roads = vec![road(1, &[(-150.0, 7.0), (150.0, 7.0)])];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(WaterInput {
            waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
            lakes: Vec::new(),
        })
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 5.0,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(WaterInput {
        waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
        lakes: Vec::new(),
    })
    .generate(&graph, &solved, &elevations, &flat, &[]);

    let mut missing = Vec::new();
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        if water_at(&scene, x, 0.0).is_none() {
            missing.push(x);
        }
    }
    assert!(
        missing.is_empty(),
        "el río se corta en {} estaciones: {missing:?}",
        missing.len()
    );

    // Y el lecho sigue hundido: el agua va por debajo de las orillas, no sobre una losa.
    let bed = terrain_vertices(&scene)
        .into_iter()
        .filter(|v| v[2].abs() <= 1.0 && v[0].abs() <= 140.0)
        .map(|v| v[1])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        bed <= (BANK_Y - 0.5) as f32,
        "el lecho se queda a la cota de la orilla: {bed}"
    );
}

#[test]
fn the_sheet_between_two_stations_has_no_fifteen_centimetre_staircase() {
    // The water follows the ground downhill. A stepped sheet (flat reaches, 15 cm drops) is the
    // staircase the car tripped over at the joints.
    let slope = |x: f64, _z: f64| BANK_Y - 0.005 * x;
    let scene = scene_with_water(
        &slope,
        WaterInput {
            waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(8.0))],
            lakes: Vec::new(),
        },
    );
    let mut levels: Vec<(f32, f32)> = Vec::new();
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        if let Some(y) = water_at(&scene, x, 0.0) {
            levels.push((x as f32, y));
        }
    }
    assert!(levels.len() >= 28, "faltan estaciones de agua: {}", levels.len());
    let mut worst = 0.0_f32;
    for pair in levels.windows(2) {
        worst = worst.max((pair[1].1 - pair[0].1).abs());
    }
    assert!(
        worst <= 0.08,
        "la lámina da un escalón de {worst:.3} m entre dos estaciones de 10 m con una pendiente del 0,5 %"
    );
}

#[test]
fn a_street_running_beside_the_river_does_not_bury_the_sheet() {
    // La calle corre pegada al río (5 m del eje, con una lámina de 12 m de ancho): el terreno que
    // estampa la vía no puede quedar por encima de la lámina. El agua se dibuja sobre el lecho,
    // no dentro de la tierra.
    let flat = |_: f64, _: f64| BANK_Y;
    let roads = vec![road(1, &[(-150.0, 5.0), (150.0, 5.0)])];
    let water = WaterInput {
        waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
        lakes: Vec::new(),
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(water.clone())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 2.5,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &flat, &[]);

    let terrain = terrain_vertices(&scene);
    let mut buried = 0usize;
    let mut worst: Option<(f32, f32, f32)> = None;
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        let Some(level) = water_at(&scene, x, 0.0) else {
            continue;
        };
        let axis = terrain
            .iter()
            .filter(|v| (v[0] - x as f32).abs() <= 0.5 && v[2].abs() <= 0.5)
            .map(|v| v[1])
            .fold(f32::NEG_INFINITY, f32::max);
        if axis >= level {
            buried += 1;
            if worst.is_none() {
                worst = Some((x as f32, axis, level));
            }
        }
    }
    assert!(
        buried == 0,
        "el lecho tapa la lámina en {buried} estaciones, la primera en {worst:?} (lecho, agua)"
    );
}

#[test]
fn the_sheet_stays_below_the_street_that_runs_beside_it() {
    // La calle va en caja junto al río: el MDT de la ladera queda 0,8 m por encima del firme y,
    // sin tope, la lámina se dibujaba 0,3 m sobre el asfalto. El agua tiene que quedar por debajo
    // de la calzada que la bordea, y su lecho por debajo de ella.
    let terrain = |_x: f64, z: f64| BANK_Y - 0.8 * (-((z - 6.0) * (z - 6.0)) / 18.0).exp();
    let roads = vec![road(1, &[(-150.0, 6.0), (150.0, 6.0)])];
    let water = WaterInput {
        waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(8.0))],
        lakes: Vec::new(),
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(water.clone())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 2.5,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &terrain, &[]);

    let road_points = &elevations.edge_points[0];
    let road_y_at = |x: f64| {
        road_points
            .iter()
            .min_by(|a, b| (a.x - x).abs().total_cmp(&(b.x - x).abs()))
            .map(|p| p.y)
            .unwrap_or(f64::NAN)
    };
    let mut above = Vec::new();
    let mut worst: Option<(f64, f64, f64)> = None;
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        let Some(level) = water_at(&scene, x, 0.0) else {
            continue;
        };
        let road_y = road_y_at(x);
        if f64::from(level) > road_y - 0.30 + 0.02 {
            above.push(x);
            if worst.is_none() {
                worst = Some((x, f64::from(level), road_y));
            }
        }
    }
    assert!(
        above.is_empty(),
        "la lámina queda por encima del firme en {} estaciones, la primera en {worst:?} \
         (x, agua, calzada)",
        above.len()
    );

    // Y el lecho sigue por debajo del agua en el eje del cauce.
    let terrain = terrain_vertices(&scene);
    let mut bed_over = 0usize;
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        let Some(level) = water_at(&scene, x, 0.0) else {
            continue;
        };
        let bed = terrain
            .iter()
            .filter(|v| (v[0] - x as f32).abs() <= 1.0 && v[2].abs() <= 1.0)
            .map(|v| v[1])
            .fold(f32::NEG_INFINITY, f32::max);
        if bed >= level {
            bed_over += 1;
        }
    }
    assert!(bed_over == 0, "el lecho tapa la lámina en {bed_over} estaciones");
}

#[test]
fn a_tributary_sets_the_level_of_the_river_at_the_confluence() {
    // El afluente llega desde el norte con su vaguada 2 m más baja y termina a 3,5 m de la orilla
    // del río. Su cauce cava esa orilla, pero el MDT de la orilla sigue a 100: la lámina del río
    // no puede quedarse sobre ella. En la confluencia manda el agua más baja.
    let terrain = |x: f64, z: f64| {
        let ramp = ((z - 6.0) / 4.0).clamp(0.0, 1.0);
        let smooth = ramp * ramp * (3.0 - 2.0 * ramp);
        100.0 - 2.0 * smooth * (-((x - 30.0) * (x - 30.0)) / 8.0).exp()
    };
    let water = WaterInput {
        waterways: vec![
            river(&[(-150.0, 0.0), (150.0, 0.0)], Some(8.0)),
            WaterwayInput {
                id: 12,
                kind: WaterwayKind::Canal,
                width_m: Some(4.0),
                ditch: false,
                dry: false,
                points: band(&[(30.0, 60.0), (30.0, 8.0)]),
            },
        ],
        lakes: Vec::new(),
    };
    let roads = vec![road(1, &[(-150.0, 80.0), (150.0, 80.0)])];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 2.5,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &terrain, &[]);

    let terrain_v = terrain_vertices(&scene);
    let mut over = Vec::new();
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        if (x - 30.0).abs() > 10.0 {
            continue;
        }
        let Some(level) = water_at(&scene, x, 0.0) else {
            continue;
        };
        for side in [-1.0f32, 1.0] {
            let z = side * 4.5;
            let bank = terrain_v
                .iter()
                .filter(|v| (v[0] - x as f32).abs() <= 0.8 && (v[2] - z).abs() <= 0.8)
                .map(|v| v[1])
                .fold(f32::NEG_INFINITY, f32::max);
            if bank.is_finite() && level > bank + 0.05 {
                over.push((x, side, level, bank));
            }
        }
    }
    assert!(
        over.is_empty(),
        "la lámina queda sobre la orilla en {} puntos, el primero en {:?} (x, lado, agua, orilla)",
        over.len(),
        over.first()
    );
}


/// Transición suave de 0 a 1 en `t`.
fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Cota del terreno en `(x, z)`, interpolando los triángulos de hierba.
fn ground_at(scene: &GeneratedScene, x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for mesh in meshes(scene)
        .iter()
        .filter(|m| m.surface_kind == SurfaceKind::Grass)
    {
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
fn a_plain_that_falls_away_beside_the_bed_keeps_the_sheet_under_both_banks() {
    // La llanura baja justo pasado el borde mojado: el MDT tiene la orilla a 100 y, medio metro
    // más allá, el terreno ya está 0,8 m por debajo (el lomo que el MDT dibuja sobre el cauce en
    // una llanura). La lámina salía por encima de ese terreno y el agua colgaba de la orilla: la
    // cota tiene que mirar la orilla entera y no un solo punto pegado al borde.
    let terrain = |_x: f64, z: f64| {
        let d = z.abs();
        100.0 - 0.8 * smoothstep((d - 4.6) / 0.4)
    };
    // La calzada va lejos del cauce: una calle a menos de 50 m ya manda sobre la cota del agua.
    let roads = vec![road(1, &[(-150.0, 140.0), (150.0, 140.0)])];
    let water = WaterInput {
        waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(8.0))],
        lakes: Vec::new(),
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::FreeRoam)
        .expect("free roam solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    // La rejilla de la exportación junto al agua (2,5 m): con celdas de 10 m el terreno no puede
    // seguir ni la orilla ni la zanja y la prueba no mide nada.
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 2.5,
        terrain_uv_bounds: Some([-160.0, -160.0, 160.0, 160.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &terrain, &[]);

    let mut above = Vec::new();
    let mut bed_over = Vec::new();
    for i in 0..=30 {
        let x = -150.0 + i as f64 * 10.0;
        let Some(level) = water_at(&scene, x, 0.0) else {
            continue;
        };
        let level = f64::from(level);
        for side in [-1.0_f64, 1.0] {
            // 1,4 m por fuera del borde mojado (4 m): ahí el MDT ya no es orilla, es llanura.
            let z = side * 5.4;
            let Some(bank) = ground_at(&scene, x, z) else {
                continue;
            };
            if level > bank {
                above.push((x, side, level, bank));
            }
        }
        let Some(bed) = ground_at(&scene, x, 0.0) else {
            continue;
        };
        if bed >= level {
            bed_over.push((x, level, bed));
        }
    }
    assert!(
        above.is_empty(),
        "la lámina queda sobre la orilla en {} puntos, el primero en {:?} (x, lado, agua, orilla)",
        above.len(),
        above.first()
    );
    assert!(
        bed_over.is_empty(),
        "el lecho tapa la lámina en {} estaciones, la primera en {:?} (x, agua, lecho)",
        bed_over.len(),
        bed_over.first()
    );
}

#[test]
fn a_low_bridge_keeps_the_water_below_the_lowered_bed_under_the_deck() {
    use terracorsa_road_solver::surface::{
        heights::HeightConfig,
        mesh::MeshConfig,
        output::{core_tile_with_lines, UNDER_DECK_CLEARANCE_M},
        plan::{build_plan, PlanConfig, PlanWay},
    };

    // Un tablero bajo (0,6 m sobre el terreno de la orilla): la malla nueva baja el cauce bajo
    // el tablero a `tablero - UNDER_DECK_CLEARANCE_M`, así que la lámina también tiene que bajar
    // por debajo de esa cota para no quedarse colgada bajo el puente ni meterse en su losa.
    let terrain = |_: f64, _: f64| BANK_Y;
    let bridge_y = BANK_Y + 0.6;
    let mut approach_west = road(1, &[(10.0, 50.0), (40.0, 50.0)]);
    approach_west.node_ids = vec![101, 102];
    let mut deck_road = road(2, &[(40.0, 50.0), (60.0, 50.0)]);
    deck_road.node_ids = vec![102, 103];
    deck_road.bridge = true;
    deck_road.layer = 1;
    let mut approach_east = road(3, &[(60.0, 50.0), (140.0, 50.0)]);
    approach_east.node_ids = vec![103, 104];
    let roads = vec![approach_west, deck_road, approach_east];

    let water = WaterInput {
        waterways: vec![river(&[(50.0, 10.0), (50.0, 140.0)], Some(6.0))],
        lakes: Vec::new(),
    };
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam");
    let mut elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(water.clone())
        .solve(&graph, &terrain)
        .expect("elevations");
    // Fijamos la cota del puente bajo (0,6 m sobre la orilla) como en los puentes rurales cortos.
    for pts in &mut elevations.edge_points {
        for p in pts {
            p.y = bridge_y;
        }
    }
    let scene = MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 2.5,
        terrain_uv_bounds: Some([0.0, 0.0, 200.0, 200.0]),
        ..MeshGenConfig::default()
    })
    .with_water(water)
    .generate(&graph, &solved, &elevations, &terrain, &[]);

    let plan_data = scene.water.as_ref().expect("water plan");
    let sheet_y = plan_data.level_at(50.0, 50.0).expect("water under bridge");
    assert!(
        sheet_y <= bridge_y - UNDER_DECK_CLEARANCE_M - 0.25,
        "bajo un tablero a {bridge_y:.2} m la lámina queda a {sheet_y:.2} m y asoma sobre el cauce rebajado"
    );

    let plan_ways: Vec<PlanWay> = graph
        .edges
        .iter()
        .enumerate()
        .map(|(idx, e)| PlanWay {
            points: elevations.edge_points[idx].iter().map(|p| [p.x, p.z]).collect(),
            heights: elevations.edge_points[idx].iter().map(|_| bridge_y).collect(),
            footpath: false,
            kind: e.kind,
            oneway: e.oneway,
            bridge: e.bridge,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: f64::from(e.width_m),
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        })
        .collect();
    let surface_plan = build_plan(&plan_ways, &PlanConfig::default());
    let river_lines = plan_data.channel_lines();
    let carved = |x: f64, z: f64| plan_data.carve(x, z, terrain(x, z));
    let tile = core_tile_with_lines(
        &surface_plan,
        &plan_ways,
        &river_lines,
        &carved,
        (0, 0),
        200.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
    );
    let core_grass: Vec<&MeshData> = tile
        .meshes
        .iter()
        .filter(|m| m.surface_kind == SurfaceKind::Grass)
        .collect();
    let bank_at = |x: f64, z: f64| -> Option<f64> {
        let mut best: Option<f64> = None;
        for m in &core_grass {
            for tri in m.indices.as_chunks::<3>().0 {
                let a = m.vertices[tri[0] as usize].pos;
                let b = m.vertices[tri[1] as usize].pos;
                let c = m.vertices[tri[2] as usize].pos;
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
                if u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6 {
                    let y = f64::from(a[1])
                        + u * (f64::from(b[1]) - f64::from(a[1]))
                        + v * (f64::from(c[1]) - f64::from(a[1]));
                    best = Some(best.map_or(y, |cur| cur.max(y)));
                }
            }
        }
        best
    };
    let bank_left = bank_at(46.2, 50.0).expect("left bank under deck");
    let bank_right = bank_at(53.8, 50.0).expect("right bank under deck");
    assert!(
        sheet_y < bank_left && sheet_y < bank_right,
        "lámina {sheet_y:.2} sobre las orillas bajo el tablero ({bank_left:.2}, {bank_right:.2})"
    );
}

#[test]
fn a_tributary_meeting_a_lower_river_meets_its_surface_without_floating_over_the_bank() {
    // El río principal corre por x=0 a cota 95 y el afluente baja desde el este (x=80, cota 100)
    // hasta desaguar en (0, 0). Sin mirar el punto medio ni distinguir la lámina del lecho del
    // río receptor, el último tramo del afluente bajaba a plomo hasta el fondo del río y dejaba
    // la lámina colgando sobre la orilla excavada.
    let terrain = |x: f64, _z: f64| 95.0 + 5.0 * smoothstep((x - 3.0) / 8.0);
    let water = WaterInput {
        waterways: vec![
            river(&[(0.0, -100.0), (0.0, 100.0)], Some(8.0)),
            WaterwayInput {
                id: 14,
                kind: WaterwayKind::Stream,
                width_m: Some(1.6),
                ditch: false,
                dry: false,
                points: band(&[(80.0, 0.0), (0.0, 0.0)]),
            },
        ],
        lakes: Vec::new(),
    };
    let plan = terracorsa_road_solver::WaterPlan::build(&water, &terrain);
    let river_level = plan.level_at(0.0, 0.0).expect("river level");
    // El afluente no debe hundirse un metro por debajo de la lámina del río receptor.
    let mouth_level = plan.level_at(2.0, 0.0).expect("mouth level");
    assert!(
        mouth_level >= river_level - 0.10,
        "el afluente se clava bajo la lámina del río ({mouth_level:.2} < {river_level:.2})"
    );
    // Fuera del ancho mojado del río (x > 4,5 m), el agua del afluente queda bajo sus dos orillas.
    for k in 5..=30 {
        let x = f64::from(k);
        let level = plan.level_at(x, 0.0).expect("tributary level");
        for side in [-1.0_f64, 1.0] {
            let z = side * 1.8;
            let bank = plan.carve(x, z, terrain(x, z));
            assert!(
                level <= bank + 0.02,
                "lámina {level:.2} sobre la orilla {bank:.2} en ({x}, {z})"
            );
        }
    }
}

/// Un tramo seco con su ancho de OSM, el eje por `z = 0` y de oeste a este.
fn dry_stream(id: i64, width_m: f64) -> WaterwayInput {
    WaterwayInput {
        id,
        kind: WaterwayKind::Stream,
        width_m: Some(width_m),
        ditch: false,
        dry: true,
        points: band(&[(-150.0, 0.0), (150.0, 0.0)]),
    }
}

/// Perfil del terreno cavado a lo largo de `z`, en `x = 0`, desde el eje hacia fuera.
fn carved_profile(plan: &WaterPlan, step: f64, out_to: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut d = 0.0_f64;
    while d <= out_to + 1e-9 {
        out.push((d, plan.carve(0.0, d, BANK_Y)));
        d += step;
    }
    out
}

#[test]
fn a_dry_stream_is_a_u_section_with_a_gravel_bed_and_no_sheet() {
    // Un arroyo intermitente del llano: lo que se ve es una sección en U con grava en el fondo,
    // sin lámina. Antes era una cinta verde, plana y sólida, a la altura del campo.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build(
        &WaterInput {
            waterways: vec![dry_stream(11, 1.2)],
            lakes: Vec::new(),
        },
        &flat,
    );

    let sheets = plan.sheets(200.0);
    assert!(
        sheets.is_empty(),
        "un cauce seco no puede llevar lámina: {} mallas de agua",
        sheets.len()
    );
    assert!(
        plan.level_at(0.0, 0.0).is_none(),
        "un cauce seco no tiene cota de agua"
    );

    let profile = carved_profile(&plan, 0.05, 3.0);
    let bed = profile[0].1;
    let depth = BANK_Y - bed;
    assert!(
        (0.60..=1.50).contains(&depth),
        "el fondo de la U está a {depth:.2} m del campo, fuera de 0,60-1,50 m"
    );
    // Fondo plano: los primeros 30 cm del eje no bajan ni un milímetro.
    for (d, h) in &profile {
        if *d <= 0.30 + 1e-9 {
            assert!(
                (h - bed).abs() < 1e-6,
                "el fondo tiene que ser plano: a {d:.2} m del eje baja a {h:.3} y el eje está en {bed:.3}"
            );
        }
    }
    // En U: de la orilla del fondo hacia fuera el terreno solo sube, hasta volver al campo.
    let mut last = f64::NEG_INFINITY;
    for (d, h) in &profile {
        assert!(
            *h >= last - 1e-6,
            "la orilla baja hacia fuera a {d:.2} m del eje: {h:.3} tras {last:.3}"
        );
        last = *h;
    }
    let outside = profile.last().expect("perfil").1;
    assert!(
        (outside - BANK_Y).abs() < 1e-6,
        "a 3 m del eje el terreno tiene que ser el campo ({BANK_Y}), y está en {outside:.3}"
    );

    // El fondo de grava: la banda del cauce saca esos triángulos del terreno con foto.
    let carved = |x: f64, z: f64| plan.carve(x, z, BANK_Y);
    let meshes = WaterBand::build(&plan).meshes(200.0, 2.5, &carved);
    let gravel: Vec<&MeshData> = meshes
        .iter()
        .map(|(_, mesh)| mesh)
        .filter(|mesh| mesh.mesh_material == MeshMaterial::Gravel)
        .collect();
    assert!(
        !gravel.is_empty(),
        "el fondo del cauce seco necesita una malla de grava"
    );
    for mesh in &gravel {
        assert!(
            mesh.name.starts_with("1GRAVEL_"),
            "el fondo de grava lleva el prefijo físico de grava: {}",
            mesh.name
        );
        assert!(!mesh.indices.is_empty(), "{} sale sin triángulos", mesh.name);
        for v in &mesh.vertices {
            assert!(
                v.pos[2].abs() <= 0.32,
                "un vértice de grava a {:.2} m del eje se sale del fondo plano ({})",
                v.pos[2],
                mesh.name
            );
        }
    }
    // Y el eje no aparece en la malla de hierba: ahí manda la grava.
    for mesh in meshes
        .iter()
        .map(|(_, mesh)| mesh)
        .filter(|mesh| mesh.mesh_material == MeshMaterial::Grass)
    {
        for v in &mesh.vertices {
            assert!(
                v.pos[2].abs() > 0.30,
                "la hierba pisa el fondo de grava en {} ({:.2} m del eje)",
                mesh.name,
                v.pos[2]
            );
        }
    }
}

#[test]
fn a_wider_dry_channel_digs_a_deeper_u() {
    // El fondo y el calado crecen con el ancho de OSM, entre 0,60 y 1,50 m.
    let flat = |_: f64, _: f64| BANK_Y;
    let depth_of = |width_m: f64| {
        let plan = WaterPlan::build(
            &WaterInput {
                waterways: vec![dry_stream(12, width_m)],
                lakes: Vec::new(),
            },
            &flat,
        );
        BANK_Y - plan.carve(0.0, 0.0, BANK_Y)
    };
    let narrow = depth_of(1.2);
    let wide = depth_of(6.0);
    assert!(
        wide > narrow + 0.1,
        "un cauce de 6 m tiene que cavar más que uno de 1,2 m ({wide:.2} frente a {narrow:.2})"
    );
    assert!(
        (0.60..=1.50).contains(&wide),
        "el calado de un cauce ancho se sale de 0,60-1,50 m: {wide:.2}"
    );
    assert!(
        (0.60..=1.50).contains(&narrow),
        "el calado de un cauce estrecho se sale de 0,60-1,50 m: {narrow:.2}"
    );
}

#[test]
fn a_river_keeps_its_sheet_at_least_a_hand_below_the_bank_edge() {
    // El río permanente sí lleva agua, pero nunca rasante con el campo: al menos 0,30 m por
    // debajo del borde de las orillas, que es lo que lo separa de una cinta verde.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build(
        &WaterInput {
            waterways: vec![river(&[(-150.0, 0.0), (150.0, 0.0)], Some(12.0))],
            lakes: Vec::new(),
        },
        &flat,
    );
    assert!(!plan.sheets(200.0).is_empty(), "un río tiene que llevar lámina");
    for k in 1..=28 {
        let x = -140.0 + f64::from(k) * 10.0;
        let level = plan.level_at(x, 0.0).expect("cota del río");
        for side in [-1.0_f64, 1.0] {
            // El borde de la orilla es el campo natural, justo pasado el talud del cauce: la
            // lámina tiene que quedar al menos 0,30 m por debajo.
            let edge = plan.carve(x, side * 9.5, BANK_Y);
            assert!(
                edge - level >= 0.30 - 1e-6,
                "la lámina queda a {:.2} m del borde de la orilla en ({x}, {:.1})",
                edge - level,
                side * 9.5
            );
            // Y en todo el talud el agua va por debajo del terreno: nunca rasante con el campo.
            let mut d = 6.2_f64;
            while d <= 9.0 {
                let bank = plan.carve(x, side * d, BANK_Y);
                assert!(
                    bank > level,
                    "la lámina se sale de la orilla a {d:.1} m del eje en ({x}, {:.1})",
                    side * d
                );
                d += 0.5;
            }
        }
    }
}

/// Una acequia de riego con su ancho interior de OSM, el eje por `z = 0` y de oeste a este.
fn ditch(id: i64, width_m: f64) -> WaterwayInput {
    WaterwayInput {
        id,
        kind: WaterwayKind::Ditch,
        width_m: Some(width_m),
        dry: false,
        ditch: true,
        points: band(&[(-150.0, 0.0), (150.0, 0.0)]),
    }
}

#[test]
fn a_ditch_is_a_raised_concrete_channel_and_not_a_dug_creek() {
    // La acequia de riego del llano no es un cauce natural: es un canal de hormigón en alto, con
    // sus paredes y su losa, y el campo de alrededor se queda como está.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build(
        &WaterInput {
            waterways: vec![ditch(21, 0.6)],
            lakes: Vec::new(),
        },
        &flat,
    );

    // Nada de zanja ni talud: fuera del ancho interior del canal el terreno es el mismo campo.
    for k in 0..=60 {
        let d = 0.35 + f64::from(k) * 0.05;
        for side in [-1.0_f64, 1.0] {
            let carved = plan.carve(0.0, side * d, BANK_Y);
            assert!(
                (carved - BANK_Y).abs() < 1e-9,
                "la acequia cava el campo a {d:.2} m del eje: {carved:.3} frente a {BANK_Y:.3}"
            );
        }
    }
    // Y dentro del ancho interior solo baja lo que ocupa el agua: 0,30 m, ni un cauce de 1,50 m.
    let centre = plan.carve(0.0, 0.0, BANK_Y);
    assert!(
        (BANK_Y - centre - 0.30).abs() < 0.02,
        "el fondo de la acequia está a {:.2} m del campo y debía quedar a 0,30",
        BANK_Y - centre
    );
    assert!(centre > BANK_Y - 0.5, "el fondo de una acequia no es el de un cauce");
    assert!(
        plan.level_at(0.0, 0.0).is_none(),
        "la acequia no es una lámina de río y no da cota de agua de cauce"
    );
    assert!(
        !plan.gravel_bed_at(0.0, 0.0),
        "una acequia no lleva fondo de grava: eso es un cauce seco"
    );

    // El hormigón: malla de paredes con prefijo físico y losa de fondo, por encima del campo.
    let meshes = plan.ditch_meshes(200.0);
    let walls: Vec<&MeshData> = meshes
        .iter()
        .map(|(_, mesh)| mesh)
        .filter(|mesh| mesh.name.starts_with("1WALL_acequia_"))
        .collect();
    assert!(!walls.is_empty(), "la acequia necesita sus paredes de hormigón");
    let top = BANK_Y + 0.20;
    for mesh in &walls {
        assert!(mesh.is_physics, "las paredes de la acequia tienen que chocar");
        assert!(
            mesh.mesh_material == MeshMaterial::Concrete,
            "la acequia se dibuja en hormigón, no en {}",
            mesh.name
        );
        let highest = mesh
            .vertices
            .iter()
            .map(|v| f64::from(v.pos[1]))
            .fold(f64::NEG_INFINITY, f64::max);
        let lowest = mesh
            .vertices
            .iter()
            .map(|v| f64::from(v.pos[1]))
            .fold(f64::INFINITY, f64::min);
        assert!(
            highest > BANK_Y,
            "las paredes suben por encima del campo ({highest:.3} frente a {BANK_Y:.3})"
        );
        assert!(
            (highest - top).abs() < 0.02,
            "el remate de la pared está a {highest:.3} y debía quedar en {top:.3}"
        );
        assert!(
            lowest <= BANK_Y - 0.28,
            "el fondo de la pared sube a {lowest:.3}: el canal se queda sin calado"
        );
        // Y ocupa la huella del canal, no una franja de veinte metros.
        for v in &mesh.vertices {
            assert!(
                v.pos[2].abs() <= 0.5,
                "un vértice de pared a {:.2} m del eje se sale de la acequia ({})",
                v.pos[2],
                mesh.name
            );
        }
    }

    // La lámina va dentro del canal, entre su losa y el remate de las paredes.
    let sheets = plan.ditch_sheets(200.0);
    assert!(!sheets.is_empty(), "la acequia lleva su lámina de agua");
    for (_, mesh) in &sheets {
        for v in &mesh.vertices {
            let y = f64::from(v.pos[1]);
            assert!(
                y > BANK_Y - 0.30 && y < top,
                "la lámina de la acequia sale del canal a {y:.3} m"
            );
            assert!(
                v.pos[2].abs() <= 0.32,
                "la lámina se sale del ancho interior del canal ({:.2} m)",
                v.pos[2]
            );
        }
    }
}

#[test]
fn a_stream_is_still_a_dug_bed_and_not_a_concrete_channel() {
    // El arroyo de siempre no cambia: cauce excavado, sin hormigón y con su lámina o su grava.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build(
        &WaterInput {
            waterways: vec![WaterwayInput {
                id: 22,
                kind: WaterwayKind::Stream,
                width_m: Some(4.0),
                dry: false,
                ditch: false,
                points: band(&[(-150.0, 0.0), (150.0, 0.0)]),
            }],
            lakes: Vec::new(),
        },
        &flat,
    );
    assert!(
        plan.carve(0.0, 0.0, BANK_Y) < BANK_Y - 0.5,
        "un arroyo sigue cavando su cauce"
    );
    assert!(
        plan.ditch_meshes(200.0).is_empty(),
        "un arroyo no lleva paredes de hormigón"
    );
    assert!(
        plan.ditch_sheets(200.0).is_empty(),
        "un arroyo no lleva la lámina de una acequia"
    );
}

#[test]
fn a_ditch_crossing_a_road_stops_at_the_culvert() {
    // Donde la acequia pasa por un caño bajo la vía, el hormigón se corta: la obra tapa el canal.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build_with_culverts(
        &WaterInput {
            waterways: vec![ditch(23, 0.6)],
            lakes: Vec::new(),
        },
        &flat,
        vec![terracorsa_road_solver::water::Culvert {
            pos: Point2::new(0.0, 0.0),
            half_span_m: 12.0,
        }],
    );
    for (_, mesh) in plan.ditch_meshes(200.0) {
        for v in &mesh.vertices {
            assert!(
                v.pos[0].abs() > 11.5,
                "el canal sigue dentro del caño en x = {:.2} ({})",
                v.pos[0],
                mesh.name
            );
        }
    }
}

/// WALLFACE_MARKER

#[test]
fn every_face_of_the_ditch_wall_faces_the_side_that_sees_it() {
    // El juego descarta las caras traseras. Cada triángulo tiene que girar hacia la normal que
    // lleva guardada, y en cada pared la cara de dentro del canal tiene que mirar al eje mientras
    // la de fuera mira al campo: si se cruzan, desde dentro del canal se ve el hueco y desde el
    // campo se ve el interior de la pared.
    let flat = |_: f64, _: f64| BANK_Y;
    let plan = WaterPlan::build(
        &WaterInput {
            waterways: vec![ditch(31, 0.6)],
            lakes: Vec::new(),
        },
        &flat,
    );
    let walls: Vec<MeshData> = plan
        .ditch_meshes(200.0)
        .into_iter()
        .map(|(_, mesh)| mesh)
        .filter(|mesh| mesh.name.starts_with("1WALL_acequia_"))
        .collect();
    assert!(!walls.is_empty(), "la acequia necesita sus paredes");

    let mut inner = 0usize;
    let mut outer = 0usize;
    for mesh in &walls {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v = tri.map(|i| mesh.vertices[i as usize]);
            let u = [
                v[1].pos[0] - v[0].pos[0],
                v[1].pos[1] - v[0].pos[1],
                v[1].pos[2] - v[0].pos[2],
            ];
            let w = [
                v[2].pos[0] - v[0].pos[0],
                v[2].pos[1] - v[0].pos[1],
                v[2].pos[2] - v[0].pos[2],
            ];
            let n = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let stored = [
                0.5 * (v[0].normal[0] + v[1].normal[0] + v[2].normal[0]),
                0.5 * (v[0].normal[1] + v[1].normal[1] + v[2].normal[1]),
                0.5 * (v[0].normal[2] + v[1].normal[2] + v[2].normal[2]),
            ];
            let dot = n[0] * stored[0] + n[1] * stored[1] + n[2] * stored[2];
            assert!(
                dot >= -1e-4,
                "una cara de la acequia gira al revés que su normal ({dot:.4}) y se descarta"
            );
            // Caras verticales de una pared: la cara interior mira al eje y la exterior al campo.
            if stored[0] * stored[0] + stored[2] * stored[2] > 0.5 {
                let centroid_z = (v[0].pos[2] + v[1].pos[2] + v[2].pos[2]) / 3.0;
                // Hacia el eje es hacia z = 0: el producto de la normal con el lado en que está la
                // pared da negativo cuando la cara mira al eje.
                let toward_axis = -centroid_z * stored[2];
                if toward_axis > 0.0 {
                    inner += 1;
                } else {
                    outer += 1;
                }
            }
        }
    }
    assert!(inner > 0, "el canal necesita caras que miren a su eje");
    assert_eq!(
        inner, outer,
        "cada pared alguna cara mira al eje y alguna al campo ({inner} y {outer})"
    );
}

