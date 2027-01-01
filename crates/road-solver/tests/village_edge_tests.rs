// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Una calle de pueblo con acera cortada en una ladera: el terreno que sube por el lado de la
//! acera no puede quedar por encima de su borde, y el que baja por el otro lado se queda como
//! está.
//!
//! Todo sintético: una calle recta, acera de 2 m en el lado izquierdo, y a su lado un terreno que
//! sube 3 m en 6 m. El comprobador es el mismo que corre `terracorsa audit --ground`: lee los
//! bordes de lo pavimentado y mira el terreno en una banda de 6 m fuera de ellos.

use terracorsa_pipeline::ground::{GroundChecker, GroundReport};
use terracorsa_road_solver::surface::heights::{HeightConfig, SIDE_HOLD_M};
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::core_tile;
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay};
use terracorsa_road_solver::{HighwayKind, MeshData, MeshMaterial};

/// Altura de la calzada en la calle y del borde de la acera, en metros.
const STREET_Y: f64 = 5.0;
/// Borde exterior de la acera, a esta distancia del eje (m): media calzada 3, arcén 1, acera 2.
const PAVEMENT_EDGE_Z: f64 = 14.0;

fn street(points: &[[f64; 2]]) -> PlanWay {
    PlanWay {
        points: points.to_vec(),
        heights: vec![STREET_Y; points.len()],
        footpath: false,
        kind: HighwayKind::Secondary,
        oneway: false,
        bridge: false,
        material: MeshMaterial::Asphalt,
        on_route: false,
        carriageway_m: 6.0,
        shoulder_m: 1.0,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [2.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// El terreno de la prueba: llano en la calle, subiendo 3 m en 6 m por el lado de la acera (z
/// menor) y bajando 1 m en 6 m por el otro.
fn hillside(_x: f64, z: f64) -> f64 {
    let up = PAVEMENT_EDGE_Z - z;
    if up > 0.0 {
        STREET_Y + 3.0 * (up / 6.0).min(1.0)
    } else {
        STREET_Y + 1.0 * (z - PAVEMENT_EDGE_Z).min(6.0) / 6.0 * -1.0
    }
}

/// Barre la escena con el comprobador de `audit --ground`.
fn check(meshes: &[MeshData]) -> GroundReport {
    let mut checker = GroundChecker::default();
    for mesh in meshes {
        let positions: Vec<[f32; 3]> = mesh.vertices.iter().map(|v| v.pos).collect();
        checker.add_mesh(&mesh.name, &positions, &mesh.indices);
    }
    checker.finish()
}

/// Altura de `mesh` en `(x, z)` por interpolación en sus triángulos.
fn mesh_height(mesh: &MeshData, x: f64, z: f64) -> Option<f64> {
    for triangle in mesh.indices.chunks_exact(3) {
        let p = [0, 1, 2].map(|k| {
            let v = mesh.vertices[triangle[k] as usize].pos;
            [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]
        });
        let d = (p[1][2] - p[2][2]) * (p[0][0] - p[2][0]) + (p[2][0] - p[1][0]) * (p[0][2] - p[2][2]);
        if d.abs() < 1e-12 {
            continue;
        }
        let l1 = ((p[1][2] - p[2][2]) * (x - p[2][0]) + (p[2][0] - p[1][0]) * (z - p[2][2])) / d;
        let l2 = ((p[2][2] - p[0][2]) * (x - p[2][0]) + (p[0][0] - p[2][0]) * (z - p[2][2])) / d;
        let l3 = 1.0 - l1 - l2;
        if l1 >= -1e-6 && l2 >= -1e-6 && l3 >= -1e-6 {
            return Some(l1 * p[0][1] + l2 * p[1][1] + l3 * p[2][1]);
        }
    }
    None
}

/// El borde exterior de la acera, leído de su propia malla.
fn pavement_edge_y(meshes: &[MeshData]) -> f64 {
    let walk = meshes
        .iter()
        .find(|m| m.name.starts_with("1PAVEMENT_core_sidewalk"))
        .expect("la calle tiene acera");
    walk.vertices
        .iter()
        .filter(|v| {
            let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
            (z - PAVEMENT_EDGE_Z).abs() < 0.2 && (0.0..20.0).contains(&x)
        })
        .map(|v| f64::from(v.pos[1]))
        .fold(f64::NAN, |acc, y| if acc.is_nan() { y } else { acc.min(y) })
}

#[test]
fn a_hillside_beside_a_pavement_meets_its_edge_instead_of_hanging_over_it() {
    let ways = [street(&[[-30.0, 20.0], [130.0, 20.0]])];
    let plan = build_plan(&ways, &PlanConfig::default());
    let tile = core_tile(
        &plan,
        &ways,
        &hillside,
        (0, 0),
        50.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
    );
    let meshes = tile.meshes;
    let edge = pavement_edge_y(&meshes);
    assert!(edge.is_finite(), "el borde de la acera tiene altura");
    let grass = meshes
        .iter()
        .find(|m| m.name.starts_with("1GRASS_tile_"))
        .expect("el terreno del núcleo es una malla propia");
    let height_at = |z: f64| -> f64 {
        // Lo más alto de la malla de terreno en la banda, por si hay varias filas de vértices.
        [1.0, 4.0, 8.0, 12.0, 16.0]
            .iter()
            .filter_map(|x| mesh_height(grass, *x, z))
            .fold(f64::NEG_INFINITY, f64::max)
    };

    // Su perfil, leído de la propia malla, del borde hacia arriba de la ladera.
    let profile: Vec<(f64, f64)> = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0]
        .iter()
        .map(|out| (*out, height_at(PAVEMENT_EDGE_Z - out)))
        .collect();
    println!("borde {edge:.3} m · perfil {profile:?}");

    // Pegado a la acera el terreno está a su altura: sobre el borde y a un metro de él no
    // asoma ni un centímetro.
    for out in [0.25, 0.5, 1.0] {
        let y = height_at(PAVEMENT_EDGE_Z - out);
        assert!(
            y <= edge + 0.01,
            "a {out:.2} m del borde el terreno está en {y:.3} m y el borde en {edge:.3}"
        );
    }
    // Y a partir de ahí sube como un desmonte, a pendiente acotada: ni un salto ni el terreno
    // crudo pegado a la acera, que es lo que hacía el montón.
    for pair in profile.windows(2) {
        let (run, rise) = (pair[1].0 - pair[0].0, pair[1].1 - pair[0].1);
        assert!(
            rise <= 1.0 * run + 0.05,
            "el terreno sube {rise:.2} m en {run:.1} m: más que el desmonte de 1:1"
        );
    }
    // La ladera sigue subiendo detrás del desmonte, no se ha aplanado todo el terreno.
    assert!(
        profile[8].1 - profile[2].1 > 1.0,
        "la ladera se ha aplanado: {:.2} m de 1 a 6 m del borde",
        profile[8].1 - profile[2].1
    );
    // Y lo que la primera parte de la banda gana no pasa de lo que un desmonte de 1:1 deja subir.
    let allowed = 1.0 * (2.0 - SIDE_HOLD_M);
    assert!(
        profile[4].1 - edge <= allowed + 0.05,
        "a 2 m del borde el terreno está {:.2} m sobre la acera, más de lo que deja un desmonte",
        profile[4].1 - edge
    );

    // El comprobador, sobre la escena: pegado a la acera no asoma nada. (Más lejos la ladera sube
    // por encima del borde, que es lo que hace un desmonte de verdad; lo que no puede haber es
    // terreno colgando sobre la acera.)
    let report = check(&meshes);
    println!("audit --ground · {} samples on pavements · rise_at_edge {:.3} m · {} hump samples", report.sidewalk_samples, report.rise_at_edge, report.hump_samples);
    assert!(report.sidewalk_samples > 100, "la acera se recorre entera: {} muestras", report.sidewalk_samples);
    assert!(
        report.rise_at_edge <= 0.05,
        "el terreno asoma {:.2} m sobre el borde de la acera", report.rise_at_edge
    );

    // El otro lado de la calle baja y se queda como estaba: sin muro ni relleno, el terreno
    // sigue cayendo por debajo del asfalto.
    let down = height_at(PAVEMENT_EDGE_Z + 6.0);
    assert!(
        down < edge - 0.3,
        "el lado que baja se rellena: a 6 m el terreno está en {down:.3} m"
    );
}
/// El comprobador de `audit --ground` no pasa en vacío: sobre una acera con un montón de 1,5 m
/// pegado a su borde, lo encuentra y dice en qué malla de terreno está y cuánto sube.
#[test]
fn the_checker_sees_a_mound_over_a_pavement() {
    let paved = quad_mesh("1PAVEMENT_core_sidewalk_0_0", [0.0, 2.0], [0.0, 10.0], |_, _| 5.0);
    // Terreno al este de la acera: a ras de su borde y subiendo 1,5 m en 2 m.
    let mound = quad_mesh("1GRASS_tile_0_0", [2.0, 8.0], [0.0, 10.0], |x, _| {
        if x <= 2.0 {
            5.0
        } else {
            5.0 + 1.5 * (x - 2.0).min(2.0) / 2.0
        }
    });
    let report = check(&[paved.clone(), mound.clone()]);
    assert!(!report.worst.is_empty(), "el montón se ve");
    let worst = &report.worst[0];
    assert!(worst.rise_m > 0.4, "sube {:.2} m", worst.rise_m);
    assert_eq!(worst.ground_meshes, vec!["1GRASS_tile_0_0".to_string()]);
    assert_eq!(worst.edge_kind, terracorsa_pipeline::ground::EdgeKind::Sidewalk);

    // La misma acera con el terreno llano: nada que marcar.
    let flat = quad_mesh("1GRASS_tile_0_0", [2.0, 8.0], [0.0, 10.0], |_, _| 5.0);
    let report = check(&[paved, flat]);
    assert!(report.worst.is_empty(), "{:?}", report.worst);
}

/// Un cuadrilátero de dos triángulos de `x` de a a b y de `z` de a a b, con su altura.
fn quad_mesh(
    name: &str,
    x: [f64; 2],
    z: [f64; 2],
    height: impl Fn(f64, f64) -> f64,
) -> MeshData {
    let corners = [[x[0], z[0]], [x[1], z[0]], [x[1], z[1]], [x[0], z[1]]];
    let mut mesh = MeshData {
        name: name.to_string(),
        material: "grass".into(),
        surface_kind: terracorsa_road_solver::SurfaceKind::Grass,
        mesh_material: MeshMaterial::Grass,
        is_physics: true,
        vertices: Vec::new(),
        indices: Vec::new(),
    };
    for &[cx, cz] in &corners {
        mesh.vertices.push(terracorsa_road_solver::Vertex {
            pos: [cx as f32, height(cx, cz) as f32, cz as f32],
            normal: [0.0, 1.0, 0.0],
            uv: [0.0, 0.0],
        });
    }
    mesh.indices = vec![0, 1, 2, 0, 2, 3];
    mesh
}