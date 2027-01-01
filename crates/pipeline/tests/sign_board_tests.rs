// SPDX-License-Identifier: AGPL-3.0-or-later

//! End-to-end check of the painted junction/village boards: a real demo build must write the board
//! materials, their DDS textures and the meshes that carry them into the package on disk.

use std::fs;
use std::path::PathBuf;
use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_board_e2e_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

/// Fills every emitted `.kn5` into one buffer so a name can be looked up across the whole package.
fn kn5_bytes(files: &[String], out: &std::path::Path) -> Vec<u8> {
    let mut all = Vec::new();
    for file in files {
        let path = out.join(file);
        if let Ok(bytes) = fs::read(&path) {
            all.extend_from_slice(&bytes);
        }
    }
    all
}

#[test]
fn a_demo_build_writes_the_painted_board_assets_it_uses() {
    let out = temp_out("boards");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
    assert!(!summary.kn5_files.is_empty(), "the build writes a kn5");
    let bytes = kn5_bytes(&summary.kn5_files, &out);

    // Every board a build paints must arrive as a material and as a DDS texture of the package;
    // a plate pointing at a material with no texture would export a plain white rectangle.
    // The needles are built once: a package is a few hundred MB and a search that formats its
    // needle per window would scan it a hundred times over.
    let contains = |needle: &str| bytes.windows(needle.len()).any(|w| w == needle.as_bytes());
    let painted: Vec<usize> = (0..64)
        .filter(|slot| contains(&format!("PROP_SIGN_BOARDS_{slot}")))
        .collect();
    for slot in &painted {
        let material = format!("mat_sign_board_{slot}");
        assert!(
            contains(&material),
            "the material of board {slot} travels with its mesh"
        );
        let texture = format!("sign_board_{slot}.dds");
        assert!(
            contains(&texture),
            "the painted texture of board {slot} is converted and bound"
        );
    }

    // The demo scene tags two streets leaving its town with a `destination`, so the build must post
    // their direction boards: a scene with usable names never comes out empty.
    assert!(
        !painted.is_empty(),
        "a scene with destination tags posts painted boards"
    );
    assert!(
        painted.len() <= 16,
        "the board textures respect BOARD_SIGNS_MAX, got {}",
        painted.len()
    );
    let previewed: Vec<_> = summary
        .preview
        .poi_signs
        .iter()
        .filter(|sign| sign.board.is_some())
        .collect();
    for sign in &previewed {
        let board = sign.board.as_ref().expect("filtered on board");
        assert!(!board.is_empty(), "no board is posted without text: {sign:?}");
        assert!(
            board.rows.iter().any(|row| !row.text.trim().is_empty()),
            "every posted board names a destination: {sign:?}"
        );
    }
    assert!(
        previewed
            .iter()
            .any(|sign| sign.category == "direction_board"),
        "the destinations of the demo scene's side streets yield direction boards"
    );
    assert_eq!(
        previewed.len(),
        painted.len(),
        "every board the preview carries is painted into the package"
    );

    let _ = fs::remove_dir_all(&out);
}
