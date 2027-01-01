// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! `audit --ground` reads the ground of every `.kn5` of the track as one scene.
//!
//! A track exported in layers keeps the paving in one file and the ground beside it in another —
//! the medium profile writes `roads.kn5` against `terrain.kn5`, the low one a file per cell — so
//! an audit of the single file the game plays the road from found the paved edges and no ground at
//! all, and reported a track with nothing over the paving. Here a synthetic scene is written to
//! one file and to several, and both readings have to measure the same street.

use std::path::Path;

use terracorsa_ac_formats::kn5::{
    write_kn5_file, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4,
};
use terracorsa_pipeline::ground::{audit_ground_kn5, audit_ground_kn5_files, GroundReport};

/// A mesh of `name` from its corner positions and triangle indices.
type Mesh = (String, Vec<[f32; 3]>, Vec<u32>);

/// A pavement running north along `x = 2`, level at `y = 5`.
fn pavement() -> Mesh {
    (
        "1PAVEMENT_core_sidewalk_0_0".to_string(),
        vec![
            [0.0, 5.0, 0.0],
            [2.0, 5.0, 0.0],
            [2.0, 5.0, 10.0],
            [0.0, 5.0, 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

/// The ground east of the pavement, from `x = 2` to `x = 14`, at the height `height(x)`.
fn ground_with(name: &str, height: impl Fn(f32) -> f32) -> Mesh {
    let columns = [2.0_f32, 3.0, 3.5, 4.0, 6.0, 9.0, 14.0];
    let mut positions = Vec::new();
    for &x in &columns {
        positions.push([x, height(x), 0.0]);
        positions.push([x, height(x), 10.0]);
    }
    let mut indices = Vec::new();
    for i in 0..columns.len() as u32 - 1 {
        let a = 2 * i;
        indices.extend_from_slice(&[a, a + 1, a + 3, a, a + 3, a + 2]);
    }
    (name.to_string(), positions, indices)
}

/// Writes `meshes` as the root meshes of a `.kn5` at `path`.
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

/// Everything the two reports measured over the ground: the counters of what was read and the
/// voices of the check itself.
fn measured(report: &GroundReport) -> GroundReport {
    let mut copy = report.clone();
    copy.files = 0;
    copy.ground_meshes = 0;
    copy.paved_meshes = 0;
    copy
}

/// The same street written as one file and as two: the paving in one and the ground in the other,
/// which is how the layered profiles export it.
#[test]
fn a_scene_split_into_files_is_measured_as_the_same_street() {
    let dir = tempfile::tempdir().expect("tempdir");
    let hump = ground_with("1GRASS_tile_0_0", |_| 6.0);

    let whole = dir.path().join("whole.kn5");
    write_kn5(&whole, &[pavement(), hump.clone()]);
    let one = audit_ground_kn5_files(&[whole]).expect("one file");

    let paving = dir.path().join("roads.kn5");
    let ground = dir.path().join("terrain.kn5");
    write_kn5(&paving, &[pavement()]);
    write_kn5(&ground, &[hump]);
    let split = audit_ground_kn5_files(&[paving, ground]).expect("two files");

    assert_eq!(one.files, 1);
    assert_eq!(split.files, 2);
    assert_eq!(one.ground_meshes, 1);
    assert_eq!(split.ground_meshes, 1);
    assert_eq!(one.paved_meshes, 1);
    assert_eq!(split.paved_meshes, 1);
    // The check measured the same street out of both layouts, down to the counters.
    assert_eq!(
        measured(&one),
        measured(&split),
        "a split scene is not the same street:\n{one:#?}\n{split:#?}"
    );
    assert!(
        split.hump_samples > 0,
        "the hump over the paving was not found in the split scene"
    );
    assert_eq!(split.defect_samples, one.defect_samples);
}

/// The paving alone, as the old single-file audit of the file the game plays the road from read
/// it: no ground beside the edges, so nothing over them. The counters have to say so instead of
/// letting the report look like a clean track.
#[test]
fn the_paving_without_the_file_that_holds_the_ground_says_it_read_no_ground() {
    let dir = tempfile::tempdir().expect("tempdir");
    let paving = dir.path().join("roads.kn5");
    let ground = dir.path().join("terrain.kn5");
    let hump = ground_with("1GRASS_tile_0_0", |_| 6.0);
    write_kn5(&paving, &[pavement()]);
    write_kn5(&ground, &[hump]);

    let alone = audit_ground_kn5(&paving).expect("the paving alone");
    assert_eq!(alone.files, 1);
    assert_eq!(alone.ground_meshes, 0, "there is no ground in this file");
    assert!(alone.edges > 0, "the paved edges are there");
    assert_eq!(alone.hump_samples, 0, "nothing can rise over an edge");

    let together = audit_ground_kn5_files(&[paving, ground]).expect("both files");
    assert_eq!(together.ground_meshes, 1);
    assert!(
        together.hump_samples > 0,
        "with the ground file the hump is measured"
    );
}

/// A single file is read exactly as it was before the audit took a folder: the one-file entry
/// point and the file list of one entry answer the same report.
#[test]
fn one_file_gives_the_same_report_from_either_entry_point() {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("track.kn5");
    let cut = ground_with("1GRASS_tile_0_0", |x| 5.0 + (x - 3.0).max(0.0));
    write_kn5(&path, &[pavement(), cut]);

    let single = audit_ground_kn5(&path).expect("single file");
    let listed = audit_ground_kn5_files(&[path]).expect("file list");
    assert_eq!(single, listed);
    assert_eq!(single.files, 1);
    assert!(single.cutting_samples > 0, "the cut beside it is measured");
}

/// The order of the files is the order `models.ini` lists them, and a scene read in any of them is
/// the same scene: the report does not depend on it.
#[test]
fn the_report_does_not_depend_on_the_order_of_the_files() {
    let dir = tempfile::tempdir().expect("tempdir");
    let paving = dir.path().join("roads.kn5");
    let ground = dir.path().join("terrain.kn5");
    write_kn5(&paving, &[pavement()]);
    write_kn5(
        &ground,
        &[ground_with("1GRASS_tile_0_0", |x| if x >= 3.5 { 7.0 } else { 5.0 })],
    );
    let forward =
        audit_ground_kn5_files(&[paving.clone(), ground.clone()]).expect("roads first");
    let backward = audit_ground_kn5_files(&[ground, paving]).expect("terrain first");
    assert_eq!(measured(&forward), measured(&backward));
}
