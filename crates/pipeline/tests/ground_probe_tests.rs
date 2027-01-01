// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The heights the ground audit reports are the heights of the exported mesh at the point it
//! names.
//!
//! A stretch of edge is reported from where it starts, but its highest ground (or its deepest)
//! is usually a few samples along it and up to three metres out. The report used to pair the
//! ground of that sample with the start of the stretch and the edge height there, so a look at
//! the mesh at the reported point found a height a metre or more away from the one reported.
//! Here synthetic scenes are written to a `.kn5`, read back by the audit, and the reported
//! ground is checked against the mesh at the point the report says it was read.

use std::path::{Path, PathBuf};

use terracorsa_ac_formats::kn5::{
    write_kn5_file, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4,
};
use terracorsa_pipeline::ground::{audit_ground_kn5, GroundChecker};

type Mesh = (String, Vec<[f32; 3]>, Vec<u32>);

fn write_kn5(path: &Path, meshes: &[Mesh]) {
    let children: Vec<Kn5Node> = meshes
        .iter()
        .map(|(name, positions, indices)| {
            let vertices = positions
                .iter()
                .map(|position| Kn5Vertex::new(*position, [0.0, 1.0, 0.0], [0.0, 0.0]))
                .collect();
            Kn5Mesh::collision(name.clone(), vertices, indices.clone(), 0)
        })
        .map(Kn5Node::Mesh)
        .collect();
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(1);
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy("Root", Transform4x4::identity(), children),
    };
    write_kn5_file(&scene, path).expect("kn5");
}

fn temp_kn5(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("terracorsa_ground_probe_{name}_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    dir.join("track.kn5")
}

/// Height of the street at `z`: it climbs half a metre per metre north.
fn street(z: f32) -> f32 {
    5.0 + 0.5 * z
}

/// A pavement from `x = 0` to `x = 2`, `z = 0..10`, on the street.
fn pavement() -> Mesh {
    (
        "1PAVEMENT_core_sidewalk_0_0".to_string(),
        vec![
            [0.0, street(0.0), 0.0],
            [2.0, street(0.0), 0.0],
            [2.0, street(10.0), 10.0],
            [0.0, street(10.0), 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

/// The ground east of the pavement: flush at its edge, then `step(z)` over or under the street
/// from a metre out, joined by a straight slope.
fn ground(name: &str, step: impl Fn(f32) -> f32) -> (Mesh, impl Fn(f32, f32) -> f32) {
    let columns = [2.0_f32, 3.0, 6.0, 14.0];
    let rows: Vec<f32> = (0..=20).map(|k| k as f32 * 0.5).collect();
    let height = move |x: f32, z: f32| street(z) + step(z) * (x - 2.0).clamp(0.0, 1.0);
    let mut positions = Vec::new();
    for &z in &rows {
        for &x in &columns {
            positions.push([x, height(x, z), z]);
        }
    }
    let n = columns.len() as u32;
    let mut indices = Vec::new();
    for r in 0..rows.len() as u32 - 1 {
        for c in 0..n - 1 {
            let a = r * n + c;
            indices.extend_from_slice(&[a, a + n, a + n + 1, a, a + n + 1, a + 1]);
        }
    }
    ((name.to_string(), positions, indices), height)
}

#[test]
fn a_hump_is_reported_with_the_point_its_ground_was_read_at() {
    let path = temp_kn5("hump");
    // The ground a metre out stands 0,2 m over the street for every metre north: a hump that
    // starts around z = 2 and is highest at the north end of the pavement.
    let (mesh, height) = ground("1GRASS_tile_0_0", |z| 0.2 * z);
    write_kn5(&path, &[pavement(), mesh]);
    let report = audit_ground_kn5(&path).expect("audit");
    let hump = report.worst.first().expect("the ground over the edge is a hump");
    // The stretch starts south of where its ground is highest.
    assert!(hump.z < hump.ground_z - 1.0, "{hump:#?}");
    // The reported ground is the mesh at the reported point, and the rise is measured from the
    // edge of the same sample.
    let mesh_y = height(hump.ground_x, hump.ground_z);
    assert!((hump.ground_y - mesh_y).abs() < 0.01, "ground {} against the mesh {mesh_y}", hump.ground_y);
    assert!((hump.ground_edge_y - street(hump.ground_z)).abs() < 0.01, "{hump:#?}");
    assert!((hump.ground_y - hump.ground_edge_y - hump.rise_m).abs() < 0.01, "{hump:#?}");
    // Whereas the edge where the stretch starts is not the one the rise is measured from.
    assert!((hump.ground_y - hump.edge_y - hump.rise_m).abs() > 0.5, "{hump:#?}");
    std::fs::remove_dir_all(path.parent().unwrap()).ok();
}

#[test]
fn a_drop_is_reported_with_the_point_its_ground_was_read_at() {
    let path = temp_kn5("drop");
    let (mesh, height) = ground("1GRASS_tile_0_0", |z| -0.2 * z);
    write_kn5(&path, &[pavement(), mesh]);
    let report = audit_ground_kn5(&path).expect("audit");
    let drop = report.worst_drops.first().expect("the ground under the edge is a drop");
    assert!(drop.z < drop.ground_z - 1.0, "{drop:#?}");
    let mesh_y = height(drop.ground_x, drop.ground_z);
    assert!((drop.ground_y - mesh_y).abs() < 0.01, "ground {} against the mesh {mesh_y}", drop.ground_y);
    assert!((drop.ground_edge_y - drop.ground_y - drop.drop_m).abs() < 0.01, "{drop:#?}");
    std::fs::remove_dir_all(path.parent().unwrap()).ok();
}

/// Ground meshes stacked over the same point: the core tile at the street, the tile of the ring
/// two metres under it, a horizon tile further down, and a skirt hanging four metres under the
/// seam of the core. The ground the audit reads is the top one everywhere, so none of the meshes
/// under it is a hole beside the pavement.
#[test]
fn the_meshes_under_the_top_ground_are_not_read_as_holes() {
    let path = temp_kn5("stack");
    let (core, _) = ground("1GRASS_tile_0_0_s0_0", |_| 0.0);
    let lowered = |mesh: Mesh, by: f32| -> Mesh {
        (mesh.0, mesh.1.iter().map(|p| [p[0], p[1] - by, p[2]]).collect(), mesh.2)
    };
    let ring = lowered(ground("1GRASS_tile_0_0", |_| 0.0).0, 2.0);
    let far = lowered(ground("LAND_far__tile_1000001_0", |_| 0.0).0, 30.0);
    // A skirt hanging under the core from a seam 2 m out, leaning 0,3 m on and 4 m down.
    let skirt: Mesh = (
        "1GRASS_tile_0_0_s0_1".to_string(),
        vec![
            [4.0, street(0.0), 0.0],
            [4.3, street(0.0) - 4.0, 0.0],
            [4.3, street(10.0) - 4.0, 10.0],
            [4.0, street(10.0), 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    );
    write_kn5(&path, &[pavement(), ring.clone(), far, core.clone(), skirt.clone()]);
    let report = audit_ground_kn5(&path).expect("audit");
    assert!(report.edge_samples > 0);
    assert_eq!(report.drop_samples, 0, "{:#?}", report.worst_drops);
    assert_eq!(report.hump_samples, 0, "{:#?}", report.worst);

    // And the height read at a point is the top one, whatever order the meshes came in.
    for order in [[&core, &ring, &skirt], [&skirt, &ring, &core]] {
        let mut checker = GroundChecker::default();
        for (name, positions, indices) in order {
            checker.add_mesh(name, positions, indices);
        }
        let (y, name) = checker.ground_at(4.1, 5.0).expect("ground");
        assert!((y - street(5.0)).abs() < 1e-3, "{y} from {name}");
        assert_eq!(name, "1GRASS_tile_0_0_s0_0");
    }
    std::fs::remove_dir_all(path.parent().unwrap()).ok();
}
