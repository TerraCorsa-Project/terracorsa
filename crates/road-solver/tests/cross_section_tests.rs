// SPDX-License-Identifier: AGPL-3.0-or-later

//! Perfil de la carretera: peralte según la norma, bombeo en recta, terraplenes, desmontes,
//! cunetas y muros. Lo que se comprueba aquí es la geometría que acaba en el `.kn5`.

use terracorsa_road_solver::{
    solve_all, BuildingInput, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData,
    MeshGenConfig, MeshMaterial, Point2, RoadInput, RoadSurfaceType, SurfaceKind, TrackMode,
};

fn road(id: u64, kind: HighwayKind, points: &[(f64, f64)]) -> RoadInput {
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
        node_ids: (0..points.len() as u64).map(|i| id * 100 + i).collect(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Terreno llano en `base` hasta el borde del arcén y luego un escalón suave a cada lado: al
/// este (`+z`) baja `right_m` (terraplén) y al oeste (`-z`) sube `left_m` (desmonte).
fn shelf_terrain(base: f64, right_m: f64, left_m: f64) -> impl Fn(f64, f64) -> f64 {
    move |_x: f64, z: f64| {
        let ramp = |t: f64| {
            let t = t.clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        if z > 4.2 {
            base + right_m * ramp((z - 4.2) / 1.5)
        } else if z < -4.2 {
            base + left_m * ramp((-z - 4.2) / 1.5)
        } else {
            base
        }
    }
}

fn scene_with(
    roads: &[RoadInput],
    buildings: &[BuildingInput],
    terrain: &dyn terracorsa_road_solver::TerrainSampler,
) -> GeneratedScene {
    let (_, _, _, scene) = solve_all(
        roads,
        buildings,
        terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        MeshGenConfig::default(),
    )
    .expect("solve");
    scene
}

fn all_meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene.chunks.iter().flat_map(|c| c.meshes.iter()).collect()
}

fn mesh_named<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    all_meshes(scene)
        .into_iter()
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

fn road_mesh(scene: &GeneratedScene) -> &MeshData {
    all_meshes(scene)
        .into_iter()
        .find(|m| m.surface_kind == SurfaceKind::Road && m.is_physics)
        .expect("road mesh")
}

fn max_road_tilt(road_mesh: &MeshData) -> f64 {
    road_mesh
        .vertices
        .iter()
        .map(|v| {
            let horiz =
                ((v.normal[0] as f64).powi(2) + (v.normal[2] as f64).powi(2)).sqrt();
            horiz.atan2(v.normal[1] as f64)
        })
        .fold(0.0_f64, f64::max)
}

#[test]
fn tight_rural_curve_gets_the_peralte_of_the_norm() {
    #[allow(unused)]
    fn dbg(_: ()) {}
    // Curva de radio ~45 m en una carretera secundaria de montaña.
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (80.0, 0.0), (110.0, 25.0), (115.0, 70.0)],
    )];
    let terrain = |_: f64, _: f64| 300.0;
    let scene = scene_with(&roads, &[], &terrain);
    let road = road_mesh(&scene);
    let tilt = max_road_tilt(road);
    let percent = tilt.tan() * 100.0;
    assert!(
        (6.0..=8.1).contains(&percent),
        "el peralte de una curva de 45 m tiene que estar en la tabla de la norma, no en {percent:.2} %"
    );
}

#[test]
fn straight_two_way_road_drains_to_both_edges() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (40.0, 0.0), (120.0, 0.0)],
    )];
    let terrain = |_: f64, _: f64| 200.0;
    let scene = scene_with(&roads, &[], &terrain);
    let road = road_mesh(&scene);

    // La vía va hacia +x, así que el lado derecho es +z: la normal de cada mitad mira hacia su
    // borde, que es hacia donde cae el bombeo.
    let u_min = road.vertices.iter().map(|v| v.uv[0]).fold(f32::INFINITY, f32::min);
    let u_max = road
        .vertices
        .iter()
        .map(|v| v.uv[0])
        .fold(f32::NEG_INFINITY, f32::max);
    let u_mid = 0.5 * (u_min + u_max);
    let mut down = 0;
    for v in &road.vertices {
        let right_side = v.uv[0] > u_mid + 1e-3;
        let left_side = v.uv[0] < u_mid - 1e-3;
        if !right_side && !left_side {
            continue;
        }
        let outward = if right_side {
            v.normal[2] as f64
        } else {
            -(v.normal[2] as f64)
        };
        assert!(
            outward >= -1e-4,
            "ninguna mitad sube del eje a su borde: normal {outward} en el vértice {}",
            v.uv[0]
        );
        if outward > 0.005 {
            down += 1;
        }
    }
    assert!(down > 0, "el bombeo tiene que caer hacia los dos bordes");
}

#[test]
fn urban_street_keeps_its_crown_instead_of_banking() {
    let roads = vec![road(
        1,
        HighwayKind::Residential,
        &[(0.0, 0.0), (60.0, 0.0), (85.0, 20.0), (90.0, 55.0)],
    )];
    let buildings = vec![
        BuildingInput {
            id: 1,
            polygon: vec![
                Point2::new(10.0, 12.0),
                Point2::new(20.0, 12.0),
                Point2::new(20.0, 22.0),
                Point2::new(10.0, 22.0),
            ],
            height_m: 9.0,
            levels: Some(3),
            kind: Some("house".into()),
            ..Default::default()
        },
        BuildingInput {
            id: 2,
            polygon: vec![
                Point2::new(40.0, 14.0),
                Point2::new(52.0, 14.0),
                Point2::new(52.0, 24.0),
                Point2::new(40.0, 24.0),
            ],
            height_m: 7.0,
            levels: Some(2),
            kind: Some("house".into()),
            ..Default::default()
        },
    ];
    let terrain = |_: f64, _: f64| 400.0;
    let scene = scene_with(&roads, &buildings, &terrain);
    let tilt = max_road_tilt(road_mesh(&scene));
    let percent = tilt.tan() * 100.0;
    assert!(
        percent <= 2.2,
        "una calle urbana no lleva peralte, solo el bombeo del 2 %: {percent:.2} %"
    );
}

#[test]
fn peralte_develops_gradually_along_the_axis() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (120.0, 0.0), (160.0, 40.0), (170.0, 120.0), (300.0, 160.0)],
    )];
    let terrain = |_: f64, _: f64| 250.0;
    let scene = scene_with(&roads, &[], &terrain);
    let road = road_mesh(&scene);

    // Pendiente transversal de cada sección, ordenada a lo largo del eje.
    let mut sections: Vec<(f64, f64, f64)> = Vec::new();
    for v in &road.vertices {
        let key = v.uv[1] as f64;
        match sections.iter_mut().find(|s| (s.0 - key).abs() < 1e-3) {
            Some(s) => {
                s.1 = s.1.min(v.uv[0] as f64);
                s.2 = s.2.max(v.uv[0] as f64);
            }
            None => sections.push((key, v.uv[0] as f64, v.uv[0] as f64)),
        }
    }
    let mut edges: Vec<(f64, f64, f64)> = Vec::new();
    for &(key, u_min, u_max) in &sections {
        let left = road
            .vertices
            .iter()
            .find(|v| (v.uv[1] as f64 - key).abs() < 1e-3 && (v.uv[0] as f64 - u_min).abs() < 1e-6)
            .map(|v| v.pos[1] as f64);
        let right = road
            .vertices
            .iter()
            .find(|v| (v.uv[1] as f64 - key).abs() < 1e-3 && (v.uv[0] as f64 - u_max).abs() < 1e-6)
            .map(|v| v.pos[1] as f64);
        if let (Some(l), Some(r)) = (left, right) {
            edges.push((key, l, r));
        }
    }
    edges.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(edges.len() > 20, "se esperaban muchas secciones");
    let mut max_jump = 0.0_f64;
    let mut peak = 0.0_f64;
    for w in edges.windows(2) {
        let slope_a = (w[0].2 - w[0].1) / 7.0;
        let slope_b = (w[1].2 - w[1].1) / 7.0;
        max_jump = max_jump.max((slope_b - slope_a).abs());
        peak = peak.max(slope_a.abs());
    }
    let grad = terracorsa_road_solver::MAX_PERALTE_GRAD_RAD_PER_M;
    // El gradiente se limita por metro recorrido; entre dos secciones hay que dejar el margen de
    // la media de tres puntos y de que el paso entre secciones es de hasta ~4 m.
    assert!(
        max_jump <= grad * 12.0,
        "el peralte salta {max_jump:.4} m/m entre secciones consecutivas"
    );
    assert!(
        peak > 0.05,
        "la curva tiene que desarrollar peralte de verdad, no {peak:.3} m/m"
    );
}

#[test]
fn embankment_meets_the_ground_on_a_three_to_two_slope() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    let terrain = shelf_terrain(100.0, -4.0, 0.0);
    let scene = scene_with(&roads, &[], &terrain);
    let verge = mesh_named(&scene, "1GRASS_verge_r");
    assert!(!verge.is_empty(), "el terraplén necesita su talud de hierba");
    let mesh = verge[0];

    // El borde exterior del arcén está a 3,5 m del eje y el talud arranca de ahí.
    let mut profile: Vec<(f64, f64)> = mesh
        .vertices
        .iter()
        .map(|v| (v.pos[2] as f64 - 4.35, v.pos[1] as f64))
        .filter(|(u, _)| *u > 0.4)
        .collect();
    profile.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(profile.len() > 4, "el talud tiene que tener varias filas");
    let (u0, y0) = profile[0];
    let (u1, y1) = *profile.last().unwrap();
    assert!(u1 - u0 > 2.0, "el talud avanza hacia fuera");
    let slope = (y1 - y0) / (u1 - u0);
    assert!(
        (-0.85..=-0.45).contains(&slope),
        "un terraplén baja a 3H:2V (~-0,67 m/m), no {slope:.2}"
    );
    // La última fila se entierra en el terreno llano (96 m).
    assert!(
        y1 <= 96.6,
        "el talud tiene que llegar al terreno llano: acaba en {y1:.2} m"
    );
}

#[test]
fn cut_gets_a_ditch_and_a_one_to_one_slope() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    let terrain = shelf_terrain(200.0, 0.0, 1.5);
    let scene = scene_with(&roads, &[], &terrain);

    let ditch = mesh_named(&scene, "1GRAVEL_drain_l");
    assert!(!ditch.is_empty(), "un desmonte lleva cuneta de grava junto al arcén");
    let ditch_mesh = ditch[0];
    assert_eq!(ditch_mesh.surface_kind, SurfaceKind::Gravel);
    let mut profile: Vec<(f64, f64)> = ditch_mesh
        .vertices
        .iter()
        .map(|v| (-(v.pos[2] as f64) - 4.35, v.pos[1] as f64))
        .collect();
    profile.sort_by(|a, b| a.0.total_cmp(&b.0));
    let shoulder = profile.first().map(|p| p.1).unwrap_or(f64::NAN);
    let bottom = profile.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    assert!(
        (0.3..=0.6).contains(&(shoulder - bottom)),
        "la cuneta tiene que tener 0,3-0,5 m de calado, no {:.2}",
        shoulder - bottom
    );

    let verge = mesh_named(&scene, "1GRASS_verge_l");
    assert!(!verge.is_empty());
    let mut slope: Vec<(f64, f64)> = verge
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| (-(v.pos[2] as f64) - 4.35, v.pos[1] as f64))
        .filter(|(u, _)| (2.5..12.0).contains(u))
        .collect();
    slope.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(slope.len() > 3);
    let mut grades: Vec<f64> = slope
        .windows(2)
        .filter(|w| w[1].0 - w[0].0 > 0.3)
        .map(|w| (w[1].1 - w[0].1) / (w[1].0 - w[0].0))
        .filter(|g| *g > 0.3)
        .collect();
    grades.sort_by(f64::total_cmp);
    let grade = grades[grades.len() / 2];
    assert!(
        (0.7..=1.3).contains(&grade),
        "un desmonte sube a 1H:1V (~1,0 m/m), no {grade:.2}"
    );
    let top = slope.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    assert!(top > 201.0, "el talud tiene que cortar el terreno alto: {top:.2}");
}

#[test]
fn a_deep_cut_gets_a_rock_slope_instead_of_a_towering_wall() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    let terrain = shelf_terrain(200.0, 0.0, 12.0);
    let scene = scene_with(&roads, &[], &terrain);

    // Un desmonte de 12 m no se retiene con un muro: se resuelve con talud de roca.
    for wall in mesh_named(&scene, "1WALL_retaining_l") {
        let y_min = wall.vertices.iter().map(|v| v.pos[1]).fold(f32::INFINITY, f32::min);
        let y_max = wall
            .vertices
            .iter()
            .map(|v| v.pos[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            y_max - y_min <= 6.5,
            "ningún muro de contención puede pasar de 6 m: {:.2} m",
            y_max - y_min
        );
    }

    let verge = mesh_named(&scene, "1GRASS_verge_l");
    assert!(!verge.is_empty(), "el desmonte necesita su talud de hierba");
    let top = verge
        .iter()
        .flat_map(|m| m.vertices.iter())
        .map(|v| v.pos[1])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        top > 209.0,
        "el talud tiene que subir hasta la cota del monte (212 m): acaba en {top:.2} m"
    );
}

/// Cota del firme en `(x, z)` interpolando los triángulos de la malla: `None` si el punto cae
/// fuera de la calzada.
fn road_height_at(road: &MeshData, x: f64, z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for tri in road.indices.as_chunks::<3>().0 {
        let a = road.vertices[tri[0] as usize].pos;
        let b = road.vertices[tri[1] as usize].pos;
        let c = road.vertices[tri[2] as usize].pos;
        let (x0, z0) = (a[0] as f64, a[2] as f64);
        let (x1, z1) = (b[0] as f64, b[2] as f64);
        let (x2, z2) = (c[0] as f64, c[2] as f64);
        let det = (z1 - z2) * (x0 - x2) + (x2 - x1) * (z0 - z2);
        if det.abs() < 1e-9 {
            continue;
        }
        let l0 = ((z1 - z2) * (x - x2) + (x2 - x1) * (z - z2)) / det;
        let l1 = ((z2 - z0) * (x - x2) + (x0 - x2) * (z - z2)) / det;
        let l2 = 1.0 - l0 - l1;
        if l0 < -0.01 || l1 < -0.01 || l2 < -0.01 {
            continue;
        }
        let y = l0 * a[1] as f64 + l1 * b[1] as f64 + l2 * c[1] as f64;
        best = Some(best.map_or(y, |cur: f64| cur.max(y)));
    }
    best
}

#[test]
fn ai_line_stays_on_the_carriageway() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (80.0, 0.0), (110.0, 25.0), (115.0, 70.0)],
    )];
    let terrain = shelf_terrain(300.0, -4.0, 3.0);
    let scene = scene_with(&roads, &[], &terrain);
    let road = road_mesh(&scene);
    assert!(!scene.ai_fast_lane.is_empty());
    let mut gaps = Vec::new();
    for p in &scene.ai_fast_lane {
        let y = road_height_at(road, p.pos[0] as f64, p.pos[2] as f64)
            .expect("la línea de la IA tiene que caer sobre la calzada");
        gaps.push((p.pos[1] as f64 - y).abs());
    }
    let worst = gaps.iter().cloned().fold(0.0_f64, f64::max);
    assert!(
        worst < 0.1,
        "la IA tiene que ir sobre la calzada y se separa {worst:.3} m en vertical"
    );
}

struct MaterialWinding {
    total: usize,
    coherent: usize,
}

fn winding_by_material(meshes: &[&MeshData]) -> Vec<(MeshMaterial, MaterialWinding)> {
    use std::collections::HashMap;
    let mut stats: HashMap<MeshMaterial, MaterialWinding> = HashMap::new();
    for mesh in meshes {
        let entry = stats.entry(mesh.mesh_material).or_insert(MaterialWinding {
            total: 0,
            coherent: 0,
        });
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = &mesh.vertices[tri[0] as usize];
            let b = &mesh.vertices[tri[1] as usize];
            let c = &mesh.vertices[tri[2] as usize];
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
                continue;
            }
            let avg = [
                a.normal[0] + b.normal[0] + c.normal[0],
                a.normal[1] + b.normal[1] + c.normal[1],
                a.normal[2] + b.normal[2] + c.normal[2],
            ];
            entry.total += 1;
            if n[0] * avg[0] + n[1] * avg[1] + n[2] * avg[2] >= 0.0 {
                entry.coherent += 1;
            }
        }
    }
    let mut out: Vec<(MeshMaterial, MaterialWinding)> = stats.into_iter().collect();
    out.sort_by_key(|(m, _)| format!("{m:?}"));
    out
}

#[test]
fn every_material_including_slopes_ditches_and_walls_is_wound_outward() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (70.0, 0.0), (100.0, 25.0), (105.0, 80.0)],
    )];
    let terrain = shelf_terrain(300.0, 7.0, 9.0);
    let scene = scene_with(&roads, &[], &terrain);
    let meshes = all_meshes(&scene);
    assert!(!meshes.is_empty());
    let stats = winding_by_material(&meshes);
    assert!(
        stats.iter().any(|(m, _)| *m == MeshMaterial::DelineatorPost),
        "la escena tiene que llevar el mobiliario del borde"
    );
    for (material, stat) in stats {
        assert!(stat.total > 0);
        let share = stat.coherent as f64 / stat.total as f64;
        assert!(
            share >= 0.99,
            "{material:?}: solo {:.1} % de triángulos a favor de sus normales",
            share * 100.0
        );
    }
}

#[test]
fn cut_and_fill_slopes_stay_within_norm_round_smoothly_and_tight_curve_never_folds() {
    use terracorsa_road_solver::cross_section::{VergeConfig, VergeSection, DITCH_HALF_M, DITCH_LIP_M};

    let cfg = VergeConfig::default();
    let cut = VergeSection::new(100.0, 108.0, true, &cfg);
    let fill = VergeSection::new(100.0, 94.0, true, &cfg);
    assert!(
        cut.slope >= cfg.cut_slope - 1e-9 && cut.slope <= cfg.deep_cut_slope + 1e-9,
        "pendiente de desmonte fuera de norma: {}",
        cut.slope
    );
    assert!(
        fill.slope >= -cfg.fill_slope - 1e-9 && fill.slope <= 0.0,
        "pendiente de terraplén fuera de norma: {}",
        fill.slope
    );

    // Check rounded crest transition into flat 108 m hilltop (0.25 m step past ditch outer lip).
    let u_start = DITCH_LIP_M + 2.0 * DITCH_HALF_M;
    let ys: Vec<f64> = (0..32)
        .map(|i| cut.blended_profile_y(u_start + i as f64 * 0.25, 108.0))
        .collect();
    for w in ys.windows(3) {
        let d2 = ((w[2] - w[1]) - (w[1] - w[0])).abs();
        assert!(
            d2 <= 0.12,
            "acuerdo redondeado con salto brusco de {d2:.3} m en un paso de 0,25 m"
        );
    }

    // Tight S-bend along a diagonal hillside that switches cut <-> fill across the curve.
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[
            (0.0, 0.0),
            (40.0, 0.0),
            (60.0, 18.0),
            (45.0, 42.0),
            (75.0, 70.0),
            (120.0, 70.0),
        ],
    )];
    let terrain = |x: f64, z: f64| 200.0 + 0.18 * (z - 25.0) + 0.04 * x;
    let scene = scene_with(&roads, &[], &terrain);
    let stats = winding_by_material(&all_meshes(&scene));
    for (material, stat) in stats {
        let share = stat.coherent as f64 / stat.total as f64;
        assert!(
            share >= 0.99,
            "{material:?} en curva cerrada con cambio corte/relleno: solo {:.1} % coherente",
            share * 100.0
        );
    }
    let verge_verts = all_meshes(&scene)
        .into_iter()
        .filter(|m| m.name.starts_with("1GRASS_verge"))
        .flat_map(|m| m.vertices.iter())
        .count();
    assert!(verge_verts > 0, "la curva cerrada tiene que emitir taludes");
}

#[test]
fn steep_cut_faces_use_dirt_material_without_stretched_cenital_uvs() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    let terrain = shelf_terrain(200.0, 0.0, 8.0);
    let scene = scene_with(&roads, &[], &terrain);

    let all = all_meshes(&scene);
    let mut steep_dirt_tris = 0usize;
    for mesh in &all {
        if !mesh.name.starts_with("1GRASS_") {
            continue;
        }
        let tile_m = f64::from(mesh.mesh_material.uv_tile_m());
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v0 = &mesh.vertices[tri[0] as usize];
            let v1 = &mesh.vertices[tri[1] as usize];
            let v2 = &mesh.vertices[tri[2] as usize];
            let ux = f64::from(v1.pos[0] - v0.pos[0]);
            let uy = f64::from(v1.pos[1] - v0.pos[1]);
            let uz = f64::from(v1.pos[2] - v0.pos[2]);
            let wx = f64::from(v2.pos[0] - v0.pos[0]);
            let wy = f64::from(v2.pos[1] - v0.pos[1]);
            let wz = f64::from(v2.pos[2] - v0.pos[2]);
            let fnx = uy * wz - uz * wy;
            let fny = uz * wx - ux * wz;
            let fnz = ux * wy - uy * wx;
            let flen = (fnx * fnx + fny * fny + fnz * fnz).sqrt();
            if flen < 1e-5 {
                continue;
            }
            let face_ny = fny.abs() / flen;
            if face_ny < 0.70 {
                assert_ne!(
                    mesh.mesh_material,
                    MeshMaterial::Grass,
                    "cara vertical/fuerte (ny={face_ny:.2}) en {} no puede usar ortofoto cenital Grass",
                    mesh.name
                );
                if mesh.mesh_material == MeshMaterial::Dirt {
                    steep_dirt_tris += 1;
                    for (a, b) in [(v0, v1), (v1, v2), (v2, v0)] {
                        let wlen = ((f64::from(b.pos[0] - a.pos[0])).powi(2)
                            + (f64::from(b.pos[1] - a.pos[1])).powi(2)
                            + (f64::from(b.pos[2] - a.pos[2])).powi(2))
                        .sqrt();
                        let ulen = ((f64::from(b.uv[0] - a.uv[0])).powi(2)
                            + (f64::from(b.uv[1] - a.uv[1])).powi(2))
                        .sqrt();
                        if wlen > 0.25 {
                            let ratio = wlen / (ulen * tile_m).max(1e-6);
                            assert!(
                                (0.45..=2.2).contains(&ratio),
                                "densidad UV estirada en {} (wlen={wlen:.2}, ulen={ulen:.3}, ratio={ratio:.2})",
                                mesh.name
                            );
                        }
                    }
                }
            }
        }
    }
    assert!(
        steep_dirt_tris > 0,
        "el desmonte de 8 m tiene que generar caras empinadas con material Dirt"
    );
}


#[test]
fn a_steep_deep_cut_is_rock_and_a_gentle_one_is_earth() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    // El terreno sube 3 m al oeste: un desmonte de tres metros.
    let terrain = shelf_terrain(200.0, 0.0, 3.0);

    let rocky = scene_with(&roads, &[], &terrain);
    let rock = mesh_named(&rocky, "1GRASS_verge_l_rock");
    let rock_triangles: usize = rock.iter().map(|m| m.indices.len() / 3).sum();
    assert!(
        rock_triangles > 0,
        "un desmonte de tres metros y talud 1:1 es una cara de roca"
    );
    assert!(
        rock.iter().all(|m| m.mesh_material == MeshMaterial::Rock),
        "la cara de roca se pinta con mat_rock"
    );

    let gentle_config = MeshGenConfig {
        verge: terracorsa_road_solver::VergeConfig {
            cut_slope: 0.36,
            ..Default::default()
        },
        ..MeshGenConfig::default()
    };
    let (_, _, _, gentle) = solve_all(
        &roads,
        &[],
        &terrain,
        &TrackMode::FreeRoam,
        ElevationSolverConfig::default(),
        gentle_config,
    )
    .expect("solve");
    let gentle_rock: usize = mesh_named(&gentle, "1GRASS_verge_l_rock")
        .iter()
        .map(|m| m.indices.len() / 3)
        .sum();
    assert_eq!(
        gentle_rock, 0,
        "un talud del 20 % sigue siendo tierra, no roca"
    );
}

#[test]
fn a_mountain_road_retains_its_cut_with_rock_not_with_a_concrete_wall() {
    let roads = vec![road(
        1,
        HighwayKind::Secondary,
        &[(0.0, 0.0), (60.0, 0.0), (140.0, 0.0)],
    )];
    // Desmonte de 5,5 m a la izquierda: justo en la franja en que el borde se retiene con muro.
    let terrain = shelf_terrain(200.0, 0.0, 5.5);
    let scene = scene_with(&roads, &[], &terrain);

    let walls = mesh_named(&scene, "1WALL_retaining");
    let rock: Vec<_> = walls
        .iter()
        .filter(|m| !m.vertices.is_empty())
        .filter(|m| m.mesh_material == MeshMaterial::Rock)
        .collect();
    assert!(!rock.is_empty(), "el desmonte de 5,5 m tiene que retenerse con una cara de roca");
    assert!(
        rock.iter().all(|m| m.is_physics && m.surface_kind == SurfaceKind::Wall),
        "la cara de roca sigue siendo muro con colisión"
    );
    // La textura recorre la altura de la cara: con la misma UV arriba y abajo salía a rayas.
    for mesh in &rock {
        for quad in mesh.vertices.chunks(4) {
            let (foot, top) = (quad[0], quad[3]);
            if (top.pos[1] - foot.pos[1]).abs() > 1.0 {
                assert!(
                    (top.uv[1] - foot.uv[1]).abs() > 0.1,
                    "la UV vertical no cambia entre el pie ({:?}) y la cabeza ({:?})",
                    foot.uv,
                    top.uv
                );
            }
        }
    }
    assert!(
        walls
            .iter()
            .filter(|m| !m.vertices.is_empty())
            .all(|m| m.mesh_material != MeshMaterial::Concrete),
        "una carretera de monte no lleva muro de hormigón"
    );
}
