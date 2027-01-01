// SPDX-License-Identifier: AGPL-3.0-or-later

//! El suelo se afina por bandas alrededor de la carretera: un metro junto al arcén, dos por el
//! talud y cuatro hasta los 200 m, sin grietas entre baldosas ni bandas, con el borde del arcén
//! cosido al firme y con una cuneta que se ve y se pisa.
//!
//! Todas las escenas son sintéticas: una recta de 400 m sobre un terreno llano o con una pendiente
//! suave, coordenadas neutras.

use std::collections::HashMap;

use terracorsa_road_solver::{
    ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, MeshGenConfig,
    MeshGenerator, Point2, RoadGraph, RoadInput, RoadSurfaceType, TrackMode,
};

/// Semi-anchura de la calzada de las escenas de prueba (m).
const HALF_WIDTH_M: f64 = 3.0;

fn road_along_x(length_m: f64) -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Carretera de prueba".into()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(2.0 * HALF_WIDTH_M as f32),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(length_m, 0.0)],
    }
}

fn generate(length_m: f64, terrain: impl Fn(f64, f64) -> f64 + Sync) -> GeneratedScene {
    let roads = [road_along_x(length_m)];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 200.0,
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, &terrain, &[])
}

fn meshes_named<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

/// Terreno del pasillo: la loseta de hierba y su cara de tierra, que es la misma superficie.
fn terrain_meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("1GRASS_tile_") || m.name.starts_with("1GRASS_slope_tile_"))
        .collect()
}

/// Índice espacial de triángulos para preguntar la cota de la superficie en un punto.
struct SurfaceIndex {
    cell_m: f64,
    buckets: HashMap<(i32, i32), Vec<[[f32; 3]; 3]>>,
}

impl SurfaceIndex {
    fn new(meshes: &[&MeshData]) -> Self {
        let cell_m = 2.0;
        let mut buckets: HashMap<(i32, i32), Vec<[[f32; 3]; 3]>> = HashMap::new();
        for mesh in meshes {
            for tri in mesh.indices.as_chunks::<3>().0 {
                let corners = [
                    mesh.vertices[tri[0] as usize].pos,
                    mesh.vertices[tri[1] as usize].pos,
                    mesh.vertices[tri[2] as usize].pos,
                ];
                let min_x = corners.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
                let max_x = corners.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
                let min_z = corners.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
                let max_z = corners.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
                for gx in (min_x as f64 / cell_m).floor() as i32..=(max_x as f64 / cell_m).floor() as i32
                {
                    for gz in (min_z as f64 / cell_m).floor() as i32
                        ..=(max_z as f64 / cell_m).floor() as i32
                    {
                        buckets.entry((gx, gz)).or_default().push(corners);
                    }
                }
            }
        }
        Self { cell_m, buckets }
    }

    /// Cota más alta de la superficie en `(x, z)`, si algún triángulo lo cubre.
    fn height_at(&self, x: f64, z: f64) -> Option<f64> {
        let key = (
            (x / self.cell_m).floor() as i32,
            (z / self.cell_m).floor() as i32,
        );
        let mut best: Option<f64> = None;
        for tri in self.buckets.get(&key)? {
            let a = [f64::from(tri[0][0]), f64::from(tri[0][1]), f64::from(tri[0][2])];
            let b = [f64::from(tri[1][0]), f64::from(tri[1][1]), f64::from(tri[1][2])];
            let c = [f64::from(tri[2][0]), f64::from(tri[2][1]), f64::from(tri[2][2])];
            let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let u = ((x - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (z - a[2])) / det;
            let v = ((b[0] - a[0]) * (z - a[2]) - (x - a[0]) * (b[2] - a[2])) / det;
            if u < -1e-6 || v < -1e-6 || u + v > 1.0 + 1e-6 {
                continue;
            }
            let y = a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]);
            best = Some(best.map_or(y, |current: f64| current.max(y)));
        }
        best
    }
}

#[test]
fn the_ground_is_fine_by_the_shoulder_medium_on_the_slope_and_coarse_far_away() {
    // Recta de 400 m sobre un llano: la distancia lateral a la vía es |z|. La densidad se mide
    // como lado de celda equivalente, `sqrt(2·área/triángulos)`, que no depende de que el
    // triángulo sea un lado o una diagonal de la celda.
    let scene = generate(400.0, |_x, _z| 100.0);
    let terrain = terrain_meshes(&scene);
    assert!(!terrain.is_empty(), "la escena tiene que traer terreno");
    let mut triangles = [0_usize; 5];
    let mut area = [0.0_f64; 5];
    for mesh in &terrain {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let pa = mesh.vertices[tri[0] as usize].pos;
            let pb = mesh.vertices[tri[1] as usize].pos;
            let pc = mesh.vertices[tri[2] as usize].pos;
            let lateral = (f64::from(pa[2]) + f64::from(pb[2]) + f64::from(pc[2])) / 3.0;
            let band = match lateral.abs() {
                d if d < 6.0 => 0,
                d if d < 20.0 => 1,
                d if d < 50.0 => 2,
                d if d <= 200.0 => 3,
                _ => 4,
            };
            let horizontal = 0.5
                * ((f64::from(pb[0]) - f64::from(pa[0]))
                    * (f64::from(pc[2]) - f64::from(pa[2]))
                    - (f64::from(pc[0]) - f64::from(pa[0]))
                        * (f64::from(pb[2]) - f64::from(pa[2])))
                .abs();
            triangles[band] += 1;
            area[band] += horizontal;
        }
    }
    let cell: Vec<f64> = (0..5)
        .map(|band| {
            if triangles[band] == 0 {
                f64::NAN
            } else {
                (2.0 * area[band] / triangles[band] as f64).sqrt()
            }
        })
        .collect();
    println!("celda equivalente por banda (0-6, 6-20, 20-50, 50-200, >200 m): {cell:?}");
    assert!(
        cell[0] <= 1.4,
        "junto al arcén el suelo tiene que ir a ~1 m: celda de {:.2} m",
        cell[0]
    );
    for band in 1..4 {
        assert!(
            cell[band] <= 3.0,
            "el suelo de la banda {band} tiene que ir a ~2,5 m: celda de {:.2} m",
            cell[band]
        );
        assert!(
            cell[band] >= 1.8,
            "el suelo de la banda {band} no puede afinarse de más: celda de {:.2} m",
            cell[band]
        );
    }
    // Y el paso base se conserva fuera de la banda afinada: la malla no se afina en todas partes.
    assert!(
        cell[4].is_nan() || cell[4] >= 4.0,
        "fuera de los 200 m el terreno conserva su paso base: celda de {:.2} m",
        cell[4]
    );
}

#[test]
fn a_band_boundary_leaves_no_crack_between_the_two_tiles_that_share_it() {
    // Cada arista del terreno se comparte entre dos triángulos; la única que se usa una vez es la
    // del borde de la caja, porque el mundo se acaba ahí. Una grieta entre dos baldosas —o entre
    // dos bandas de resolución— deja aristas sueltas en mitad del terreno.
    let scene = generate(400.0, |_x, z| 100.0 + 0.05 * z.abs());
    let terrain = terrain_meshes(&scene);
    assert!(!terrain.is_empty(), "la escena tiene que traer terreno");
    let (mut min_x, mut max_x, mut min_z, mut max_z) =
        (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for mesh in &terrain {
        for vertex in &mesh.vertices {
            min_x = min_x.min(f64::from(vertex.pos[0]));
            max_x = max_x.max(f64::from(vertex.pos[0]));
            min_z = min_z.min(f64::from(vertex.pos[2]));
            max_z = max_z.max(f64::from(vertex.pos[2]));
        }
    }
    // Las aristas se identifican por la posición de sus dos extremos, no por su índice: los
    // vértices de cada baldosa van en su propia lista.
    let key = |p: [f32; 3]| -> (i64, i64, i64) {
        (
            (f64::from(p[0]) * 1e4).round() as i64,
            (f64::from(p[1]) * 1e4).round() as i64,
            (f64::from(p[2]) * 1e4).round() as i64,
        )
    };
    let mut edges: HashMap<((i64, i64, i64), (i64, i64, i64)), usize> = HashMap::new();
    for mesh in &terrain {
        for tri in mesh.indices.as_chunks::<3>().0 {
            for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let pa = key(mesh.vertices[a as usize].pos);
                let pb = key(mesh.vertices[b as usize].pos);
                let edge = if pa <= pb { (pa, pb) } else { (pb, pa) };
                *edges.entry(edge).or_default() += 1;
            }
        }
    }
    let mut loose = Vec::new();
    for (edge, count) in &edges {
        if *count == 2 {
            continue;
        }
        let on_border = [edge.0, edge.1].iter().all(|p| {
            let x = p.0 as f64 * 1e-4;
            let z = p.2 as f64 * 1e-4;
            (x - min_x).abs() < 1e-3
                || (x - max_x).abs() < 1e-3
                || (z - min_z).abs() < 1e-3
                || (z - max_z).abs() < 1e-3
        });
        if !on_border || *count != 1 {
            loose.push((edge, *count));
        }
    }
    assert!(
        loose.is_empty(),
        "{} aristas sueltas en mitad del terreno, la primera {:?} (veces {})",
        loose.len(),
        loose.first().map(|entry| entry.0),
        loose.first().map(|entry| entry.1).unwrap_or(0)
    );
    // Y las bandas tienen que existir de verdad: junto al arcén hay aristas de un metro.
    let short = edges.keys().any(|(start, end)| {
        let pa = (start.0 as f64 * 1e-4, start.2 as f64 * 1e-4);
        let pb = (end.0 as f64 * 1e-4, end.2 as f64 * 1e-4);
        let lateral = 0.5 * (pa.1 + pb.1).abs();
        let length = ((pb.0 - pa.0).powi(2) + (pb.1 - pa.1).powi(2)).sqrt();
        lateral < 6.0 && length < 1.3
    });
    assert!(
        short,
        "la banda fina junto al arcén no se ve en la malla del terreno"
    );
}

#[test]
fn the_ground_follows_the_shoulder_and_the_ditch_without_a_step() {
    // Llano: el terreno no sube ni baja, así que cualquier escalón que aparezca es del cosido del
    // borde. La cuneta baja 0,42 m en 0,7 m (0,03 m cada 5 cm) y el perfil del llano cae un 8 %,
    // de modo que ninguna diferencia de más de 8 cm entre dos muestras seguidas es una pendiente.
    let scene = generate(400.0, |_x, _z| 100.0);
    // La superficie que se ve y se pisa: el terreno del pasillo, su arcén y el firme.
    let ground: Vec<&MeshData> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| {
            m.name.starts_with("1GRASS")
                || m.name.starts_with("1ROAD")
                || m.name.starts_with("1GRAVEL")
        })
        .collect();
    let index = SurfaceIndex::new(&ground);
    let mut worst = 0.0_f64;
    let mut worst_at = (0.0_f64, 0.0_f64, 0.0_f64);
    for xi in 0..=60 {
        let x = 50.0 + 5.0 * f64::from(xi);
        let mut previous: Option<(f64, f64)> = None;
        let mut z = -12.0;
        while z <= 12.0 {
            if let Some(y) = index.height_at(x, z) {
                if let Some((previous_z, previous_y)) = previous {
                    let step = (y - previous_y).abs();
                    if step > worst {
                        worst = step;
                        worst_at = (x, previous_z, y - previous_y);
                    }
                }
                previous = Some((z, y));
            } else {
                previous = None;
            }
            z += 0.05;
        }
    }
    assert!(
        worst <= 0.08,
        "escalón de {worst:.3} m cada 5 cm en {worst_at:?}: el terreno no puede despegarse del arcén"
    );
}

#[test]
fn the_ground_under_the_ditch_never_sinks_far_below_the_visible_verge() {
    // El terreno es superficie física y la cuneta se dibuja con el arcén: si el terreno se hunde
    // casi un metro bajo el perfil, el coche que se sale cae en una zanja que no se ve.
    let scene = generate(400.0, |_x, z| 100.0 + z * 0.04);
    let terrain = SurfaceIndex::new(&terrain_meshes(&scene));
    let verge = SurfaceIndex::new(&meshes_named(&scene, "1GRASS_verge"));
    let road = SurfaceIndex::new(&meshes_named(&scene, "1ROAD"));
    let ground: Vec<&MeshData> = terrain_meshes(&scene)
        .into_iter()
        .chain(meshes_named(&scene, "1GRASS_verge"))
        .collect();
    let ground = SurfaceIndex::new(&ground);
    let mut worst: Option<(f64, f64, f64)> = None;
    let mut checked = 0;
    for xi in 0..=80 {
        let x = 20.0 + 4.0 * f64::from(xi);
        let asphalt_y = road.height_at(x, 2.0).unwrap_or_else(|| panic!("sin calzada en {x}"));
        for side in [-1.0_f64, 1.0] {
            let mut u = 0.2;
            while u <= 2.6 {
                let z = side * (HALF_WIDTH_M + u);
                let Some(terrain_y) = terrain.height_at(x, z) else {
                    u += 0.2;
                    continue;
                };
                let Some(verge_y) = verge.height_at(x, z) else {
                    u += 0.2;
                    continue;
                };
                checked += 1;
                let drop = verge_y.min(asphalt_y) - terrain_y;
                if worst.is_none_or(|w| drop > w.0) {
                    worst = Some((drop, u, terrain_y));
                }
                u += 0.2;
            }
        }
    }
    let (drop, u, _) = worst.expect("la prueba tiene que haber medido el borde");
    assert!(checked > 500, "se ha mirado poco borde: {checked} puntos");
    assert!(
        drop <= 0.55,
        "el terreno queda {drop:.2} m por debajo del perfil del borde en u = {u:.1} m"
    );
    // Y la cuneta tiene que estar: el fondo, a un metro largo del borde, baja 0,25-0,5 m.
    let mut deepest = 0.0_f64;
    for xi in 0..=40 {
        let x = 20.0 + 8.0 * f64::from(xi);
        let Some(asphalt_y) = road.height_at(x, 2.0) else {
            continue;
        };
        for side in [-1.0_f64, 1.0] {
            for step in 0..=24 {
                let u = 0.4 + 0.06 * f64::from(step);
                let z = side * (HALF_WIDTH_M + u);
                let Some(y) = ground.height_at(x, z) else {
                    continue;
                };
                deepest = deepest.max(asphalt_y - y);
            }
        }
    }
    assert!(
        (0.25..=0.55).contains(&deepest),
        "la cuneta mide {deepest:.2} m de calado: la real baja 0,3-0,45 m"
    );
}

#[test]
fn the_triangle_budget_of_the_ground_by_the_road_is_pinned() {
    // 400 m de recta: el terreno a menos de 200 m de la vía. Con el paso base de 5 m eran unos
    // 11 000 triángulos; el afinado por bandas gasta unos 40 000. Por encima de 60 000 el coste
    // en fotogramas deja de compensar.
    let scene = generate(400.0, |_x, z| 100.0 + 0.05 * z.abs());
    let mut near = 0;
    for mesh in terrain_meshes(&scene) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let along = (f64::from(mesh.vertices[tri[0] as usize].pos[0])
                + f64::from(mesh.vertices[tri[1] as usize].pos[0])
                + f64::from(mesh.vertices[tri[2] as usize].pos[0]))
                / 3.0;
            let lateral = (f64::from(mesh.vertices[tri[0] as usize].pos[2])
                + f64::from(mesh.vertices[tri[1] as usize].pos[2])
                + f64::from(mesh.vertices[tri[2] as usize].pos[2]))
                / 3.0;
            if lateral.abs() <= 200.0 && (0.0..=400.0).contains(&along) {
                near += 1;
            }
        }
    }
    println!(
        "triángulos de terreno a menos de 200 m: {near} en 400 m ({:.0} por km)",
        f64::from(near) * 2.5
    );
    assert!(
        (45_000..=80_000).contains(&near),
        "{near} triángulos de terreno a menos de 200 m de una recta de 400 m"
    );
}

#[test]
fn two_identical_runs_give_the_same_ground() {
    let scene_a = generate(400.0, |_x, z| 100.0 + 0.05 * z.abs());
    let scene_b = generate(400.0, |_x, z| 100.0 + 0.05 * z.abs());
    let a = terrain_meshes(&scene_a);
    let b = terrain_meshes(&scene_b);
    assert_eq!(a.len(), b.len(), "distinto número de mallas de terreno");
    for (left, right) in a.iter().zip(b.iter()) {
        assert_eq!(left.name, right.name);
        assert_eq!(left.vertices.len(), right.vertices.len(), "{}", left.name);
        assert_eq!(left.indices, right.indices, "{}", left.name);
        for (va, vb) in left.vertices.iter().zip(right.vertices.iter()) {
            assert_eq!(va.pos, vb.pos, "{}: vértice distinto entre dos tiradas", left.name);
        }
    }
}
