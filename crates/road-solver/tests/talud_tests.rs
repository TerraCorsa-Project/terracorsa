// SPDX-License-Identifier: AGPL-3.0-or-later

//! El talud tiene que quedar a ras del terreno. Si el terreno se hunde más que el talud, la cara
//! del talud queda colgada sobre el hueco y se ven las cuchillas.

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, StageWaypoint, TerrainSampler,
    TrackMode,
};

const HALF_W: f64 = 3.0;

/// Carretera que gira 120° en una ladera: el lado de dentro se desmonta y el de fuera se rellena.
fn curved_road() -> RoadInput {
    let radius = 28.0;
    let points: Vec<Point2> = (0..=60)
        .map(|i| {
            let a = -1.05 + 2.10 * i as f64 / 60.0;
            Point2::new(radius * a.sin(), radius * a.cos() - radius)
        })
        .collect();
    RoadInput {
        id: 1,
        name: Some("Carretera de montaña".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some((HALF_W * 2.0) as f32),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (0..=60_u64).map(|i| 100 + i).collect(),
        points,
    }
}

fn generate(terrain: impl TerrainSampler) -> GeneratedScene {
    let graph = RoadGraph::from_roads(&[curved_road()]).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-24.5, 14.0)),
                StageWaypoint::Coord(Point2::new(24.5, 14.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    // La misma rejilla de terreno que usa la exportación real (3-5 m).
    let config = MeshGenConfig {
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    };
    MeshGenerator::new(config).generate(&graph, &solved, &elevations, &terrain, &[])
}

fn meshes(scene: &GeneratedScene, keep: impl Fn(&str) -> bool) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| keep(&m.name))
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
fn a_tight_curve_on_a_hillside_leaves_the_talud_flush_with_the_terrain() {
    // Cono del 35 % alrededor del centro de la curva: la carretera va por una curva de nivel, así
    // que el lado de fuera es desmonte y el de dentro terraplén, con la rasante llana.
    let terrain = |x: f64, z: f64| {
        let r = (x * x + (z + 28.0) * (z + 28.0)).sqrt();
        100.0 + 0.35 * (r - 28.0)
    };
    let scene = generate(terrain);

    // El mismo criterio que `ac_inspect cuchillas`: el terreno es la hierba, sin las caras
    // verticales del propio terreno ni el talud.
    let grass = meshes(&scene, |n| n.starts_with("1GRASS") && !n.contains("slope"));
    let any_terrain = meshes(&scene, |n| {
        (n.starts_with("1GRASS_tile") || n.starts_with("1GRASS_slope_tile")) && !n.contains("verge")
    });
    let talud = meshes(&scene, |n| {
        n.contains("verge") && (n.contains("slope") || n.contains("rock"))
    });
    assert!(!talud.is_empty(), "la prueba no llega a generar talud");
    assert!(!grass.is_empty(), "falta el terreno de hierba");

    let mut worst = 0.0_f64;
    let mut worst_at = None;
    let mut floating = 0;
    for mesh in &talud {
        for v in &mesh.vertices {
            let (x, y, z) = (f64::from(v.pos[0]), f64::from(v.pos[1]), f64::from(v.pos[2]));
            let Some(ground) = surface_at(&grass, x, z) else {
                if surface_at(&any_terrain, x, z).is_none() {
                    floating += 1;
                }
                continue;
            };
            if y - ground > worst {
                worst = y - ground;
                worst_at = Some((x, y, z, ground, mesh.name.clone()));
            }
        }
    }
    assert_eq!(floating, 0, "{floating} vértices de talud sin terreno debajo");
    // El terreno de debajo se estampa 2 cm por debajo del talud (para que no se peleen las dos
    // caras); lo que añade la malla del terreno al interpolar su rejilla de ~0,6 m son unos
    // centímetros más. Sin el hundimiento de 0,9 m que había antes, aquí salían 1,35 m.
    assert!(
        worst <= 0.15,
        "el talud asoma {worst:.3} m sobre el terreno en {worst_at:?}"
    );
}

/// Cruce en T en una ladera: la vía de paso va por la curva de nivel y el ramal la deja
/// subiendo la ladera, así que cerca del cruce el ramal va en un desmonte de varios metros.
fn t_junction_on_a_hillside() -> Vec<RoadInput> {
    let through = RoadInput {
        id: 1,
        name: Some("Vía de paso".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(7.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![10, 11, 12],
        points: vec![Point2::new(-100.0, 0.0), Point2::new(0.0, 0.0), Point2::new(100.0, 0.0)],
    };
    let branch = RoadInput {
        id: 2,
        name: Some("Ramal".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(7.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![11, 20],
        points: vec![Point2::new(0.0, 0.0), Point2::new(0.0, 80.0)],
    };
    vec![through, branch]
}

#[test]
fn a_t_junction_rests_each_talud_on_the_ground_that_rules_there() {
    // La ladera sube hacia el norte: la vía de paso va por la curva de nivel (desmonte al norte,
    // terraplén al sur) y el ramal sube hacia el norte en un desmonte de varios metros. El
    // terreno bajo la cara del talud de un ramal tiene que ser el de su propia sección; si se
    // estampa el de otro ramal, más bajo, la cara queda colgando sobre el hueco.
    let terrain = |_x: f64, z: f64| 100.0 + 0.35 * z;
    let graph = RoadGraph::from_roads(&t_junction_on_a_hillside()).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-90.0, 0.3)),
                StageWaypoint::Coord(Point2::new(90.0, 0.3)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let scene =
        MeshGenerator::new(MeshGenConfig { terrain_step_m: 5.0, ..MeshGenConfig::default() })
            .generate(&graph, &solved, &elevations, &terrain, &[]);

    let grass = meshes(&scene, |n| n.starts_with("1GRASS") && !n.contains("slope"));
    let any_terrain = meshes(&scene, |n| {
        (n.starts_with("1GRASS_tile") || n.starts_with("1GRASS_slope_tile")) && !n.contains("verge")
    });
    let talud = meshes(&scene, |n| {
        n.contains("verge") && (n.contains("slope") || n.contains("rock"))
    });
    assert!(!talud.is_empty(), "la prueba no llega a generar talud");
    assert!(!grass.is_empty(), "falta el terreno de hierba");

    let mut worst = 0.0_f64;
    let mut worst_at = None;
    let mut floating = 0;
    for mesh in &talud {
        for v in &mesh.vertices {
            let (x, y, z) = (f64::from(v.pos[0]), f64::from(v.pos[1]), f64::from(v.pos[2]));
            let Some(ground) = surface_at(&grass, x, z) else {
                if surface_at(&any_terrain, x, z).is_none() {
                    floating += 1;
                }
                continue;
            };
            if y - ground > worst {
                worst = y - ground;
                worst_at = Some((x, y, z, ground, mesh.name.clone()));
            }
        }
    }
    assert_eq!(floating, 0, "{floating} vértices de talud sin terreno debajo");
    assert!(
        worst <= 0.15,
        "el talud asoma {worst:.3} m sobre el terreno en {worst_at:?}"
    );
}

/// Dos vías paralelas cuyos firmes se pisan: una sola superficie, sin losa apilada.
fn two_overlapping_roads() -> Vec<RoadInput> {
    let road = |id: u64, z: f64| RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(7.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![id * 10, id * 10 + 1],
        points: vec![Point2::new(-80.0, z), Point2::new(80.0, z)],
    };
    vec![road(1, 0.0), road(2, 4.0)]
}

#[test]
fn two_overlapping_carriageways_share_one_surface() {
    // La ladera sube hacia el norte: sin coser, la segunda vía se dibuja un metro por encima de la
    // primera y el coche se encuentra una losa apilada en mitad de la calzada.
    let terrain = |_x: f64, z: f64| 100.0 + 0.25 * z;
    let graph = RoadGraph::from_roads(&two_overlapping_roads()).expect("graph build");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(Point2::new(-70.0, 0.0)),
                StageWaypoint::Coord(Point2::new(70.0, 0.0)),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    let config = MeshGenConfig {
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    };
    let scene =
        MeshGenerator::new(config).generate(&graph, &solved, &elevations, &terrain, &[]);

    // Misma lista de calzadas físicas que miran `ac_inspect saltos`.
    let carriageways = meshes(&scene, |n| {
        ["1ROAD", "1DIRT", "1GRAVEL", "1PAVEMENT"]
            .iter()
            .any(|p| n.starts_with(p))
    });
    assert!(!carriageways.is_empty(), "faltan las calzadas");

    let mut worst = 0.0_f64;
    let mut worst_at = None;
    let mut holes = 0;
    let mut x = -60.0;
    while x <= 60.0 {
        for z in [1.0, 1.5, 2.0, 2.5, 3.0, 3.5] {
            let ys: Vec<f64> = carriageways
                .iter()
                .filter_map(|m| surface_at(&[m], x, z))
                .collect();
            if ys.is_empty() {
                holes += 1;
                continue;
            }
            let (lo, hi) = ys.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &y| {
                (lo.min(y), hi.max(y))
            });
            if hi - lo > worst {
                worst = hi - lo;
                worst_at = Some((x, z, lo, hi));
            }
        }
        x += 2.5;
    }
    assert_eq!(holes, 0, "{holes} muestras sin calzada en el solape");
    assert!(
        worst <= 0.05,
        "dos superficies apiladas a {worst:.3} m en {worst_at:?}"
    );
}
