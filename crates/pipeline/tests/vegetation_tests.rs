// SPDX-License-Identifier: AGPL-3.0-or-later

//! Vegetation reaches the `.kn5`: the forest polygons of a generated track end up as tree
//! meshes drawn with the tree atlas, and only the assets the chunk draws travel with it.

use std::fs;
use std::path::PathBuf;

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_vegetation_test_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

fn count(haystack: &[u8], needle: &[u8]) -> usize {
    haystack
        .windows(needle.len())
        .filter(|window| *window == needle)
        .count()
}


/// Coordenadas cuantizadas de todos los vértices `TREE_` dibujados por la vista previa, en orden estable.
fn tree_vertices(summary: &terracorsa_pipeline::BuildSummary) -> Vec<[i32; 3]> {
    let scene = summary.preview_scene.as_ref().expect("preview buffers");
    let mut coords = Vec::new();
    for mesh in summary
        .preview
        .meshes
        .iter()
        .filter(|m| m.name.starts_with("TREE_"))
    {
        for v in 0..mesh.vertex_count {
            let base = mesh.position_byte_offset + v * 12;
            let mut pt = [0i32; 3];
            for (axis, slot) in pt.iter_mut().enumerate() {
                let start = base + axis * 4;
                let value = f32::from_le_bytes(
                    scene.buffers[start..start + 4].try_into().unwrap(),
                );
                *slot = (value * 1000.0).round() as i32;
            }
            coords.push(pt);
        }
    }
    coords.sort_unstable();
    coords
}

#[test]
fn forest_polygons_grow_tree_meshes_inside_the_exported_kn5() {
    let out = temp_out("forest_kn5");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Medium,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo)
        .expect("offline demo build with forest zones");

    let trees = summary.preview.tree_count;
    assert!(trees > 0, "the demo scene has forest zones and river banks");

    let terrain = fs::read(out.join("terrain.kn5")).expect("terrain.kn5");
    let tree_meshes = count(&terrain, b"TREE_");
    assert!(
        tree_meshes > 0 && tree_meshes < trees,
        "{trees} trees must reach the .kn5 merged by spatial cell/LOD, got {tree_meshes} meshes"
    );
    assert!(
        count(&terrain, b"tree_atlas.dds") >= 1,
        "the tree meshes must carry the tree atlas"
    );
    assert!(
        count(&terrain, b"mat_tree") >= 1,
        "the tree meshes are drawn with mat_tree"
    );
    assert!(
        count(&terrain, b"sign_atlas.png") == 0,
        "a chunk without signs must not embed the sign atlas"
    );

    let _ = fs::remove_dir_all(&out);
}

#[test]
fn tree_generation_is_reproducible_across_builds() {
    let first_out = temp_out("repeat_a");
    let second_out = temp_out("repeat_b");
    let mut first_trees = None;
    for out in [first_out, second_out] {
        let req = PipelineRunner::demo_request(
            out.clone(),
            "rally",
            ResourceProfile::Fast,
            false,
            false,
            SimTarget::AssettoCorsa,
        );
        let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo)
            .expect("offline demo build");
        let planted = tree_vertices(&summary);
        assert!(!planted.is_empty(), "the demo track plants trees");
        if let Some(previous) = &first_trees {
            assert_eq!(
                previous, &planted,
                "two generations of the same track must plant the same trees"
            );
        } else {
            first_trees = Some(planted);
        }
        let _ = fs::remove_dir_all(&out);
    }
}
