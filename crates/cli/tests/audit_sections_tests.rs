// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa audit` asked for several sections at once prints every one of them.
//!
//! The track is a synthetic 200 m strip of carriageway along `+X` with a grass apron under it and
//! an AI line down the middle: enough for every section to have something to read.

use std::path::{Path, PathBuf};
use std::process::Command;

use terracorsa_ac_formats::ai::{write_ai_file, AiSplinePoint};
use terracorsa_ac_formats::configs::{generate_models_ini, ModelEntry};
use terracorsa_ac_formats::kn5::{
    write_kn5_file, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4,
};

const ROAD_LENGTH_M: f32 = 200.0;
const ROAD_HALF_M: f32 = 3.0;

const DATA_HEADER: &str = "=== TerraCorsa audit --data ===";
const DRIVABILITY_HEADER: &str = "=== TerraCorsa audit ===";
const FURNITURE_HEADER: &str = "=== mobiliario";
const GROUND_HEADER: &str = "=== ground over paved edges ===";

/// A quad strip along `+X` at height `y`, `half` metres either side of the axis.
fn strip_mesh(name: &str, y: f32, half: f32) -> Kn5Node {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let steps = (ROAD_LENGTH_M / 10.0) as u32;
    for step in 0..=steps {
        let x = ROAD_LENGTH_M * step as f32 / steps as f32;
        vertices.push(Kn5Vertex::new([x, y, -half], [0.0, 1.0, 0.0], [0.0, 0.0]));
        vertices.push(Kn5Vertex::new([x, y, half], [0.0, 1.0, 0.0], [1.0, 0.0]));
    }
    for step in 0..steps {
        let base = step * 2;
        indices.extend([base, base + 1, base + 3, base, base + 3, base + 2]);
    }
    Kn5Node::Mesh(Kn5Mesh::collision(name, vertices, indices, 0))
}

fn build_track(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("tc_cli_audit_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("ai")).unwrap();
    let mut materials = Kn5Scene::with_default_materials().materials;
    materials.truncate(1);
    let scene = Kn5Scene {
        textures: Vec::new(),
        materials,
        root: Kn5Node::dummy(
            "Root",
            Transform4x4::identity(),
            vec![
                strip_mesh("1ROAD_main_0", 0.0, ROAD_HALF_M),
                strip_mesh("1GRASS_tile_0_0", -0.4, 30.0),
            ],
        ),
    };
    write_kn5_file(&scene, &dir.join("track.kn5")).unwrap();
    std::fs::write(
        dir.join("models.ini"),
        generate_models_ini(&[ModelEntry::new("track.kn5", 0.0, 5000.0)]),
    )
    .unwrap();
    let points: Vec<AiSplinePoint> = (0..=ROAD_LENGTH_M as i32)
        .map(|i| AiSplinePoint::new([i as f32, 0.0, 0.0], ROAD_HALF_M))
        .collect();
    write_ai_file(&points, false, None, &dir.join("ai").join("fast_lane.ai")).unwrap();
    dir
}

fn audit(track: &Path, flags: &[&str]) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_terracorsa"))
        .arg("audit")
        .arg(track)
        .args(flags)
        .output()
        .expect("the binary runs");
    assert!(
        output.status.success(),
        "audit {flags:?} failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).expect("utf-8 report")
}

#[test]
fn data_furniture_and_ground_are_all_printed() {
    let track = build_track("text");
    let out = audit(&track, &["--data", "--furniture", "--ground"]);
    for header in [DATA_HEADER, FURNITURE_HEADER, GROUND_HEADER] {
        assert!(out.contains(header), "missing {header:?} in:\n{out}");
    }
    // The time is said once, after the last section.
    assert_eq!(out.matches("Done in").count(), 1, "{out}");
    let done = out.find("Done in").unwrap();
    assert!(out.find(GROUND_HEADER).unwrap() < done, "{out}");

    let out = audit(&track, &["--furniture", "--ground"]);
    for header in [DRIVABILITY_HEADER, FURNITURE_HEADER, GROUND_HEADER] {
        assert!(out.contains(header), "missing {header:?} in:\n{out}");
    }
    assert!(!out.contains(DATA_HEADER), "{out}");

    let out = audit(&track, &["--data"]);
    assert!(out.contains(DATA_HEADER), "{out}");
    assert!(!out.contains(FURNITURE_HEADER) && !out.contains(GROUND_HEADER), "{out}");
    let _ = std::fs::remove_dir_all(&track);
}

#[test]
fn data_json_carries_the_furniture_and_ground_sections() {
    let track = build_track("json");
    let out = audit(&track, &["--data", "--furniture", "--ground", "--json"]);
    let document: serde_json::Value = serde_json::from_str(&out).expect("one JSON document");
    for key in ["report", "furniture", "ground"] {
        assert!(
            document.get(key).is_some_and(|value| !value.is_null()),
            "missing {key} in {out}"
        );
    }
    let out = audit(&track, &["--data", "--json"]);
    let document: serde_json::Value = serde_json::from_str(&out).expect("one JSON document");
    assert!(document.get("furniture").is_none() && document.get("ground").is_none());
    let _ = std::fs::remove_dir_all(&track);
}
