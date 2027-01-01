// SPDX-License-Identifier: AGPL-3.0-or-later

//! Diagnostic: what each written `.kn5` of the demo carries, per profile.

use std::path::PathBuf;

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("terracorsa_profile_disk_{}_{}", name, std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

fn read_i32(buf: &[u8], at: &mut usize) -> i32 {
    let mut b = [0u8; 4];
    b.copy_from_slice(&buf[*at..*at + 4]);
    *at += 4;
    i32::from_le_bytes(b)
}

fn read_string(buf: &[u8], at: &mut usize) -> String {
    let len = read_i32(buf, at) as usize;
    let s = String::from_utf8_lossy(&buf[*at..*at + len]).to_string();
    *at += len;
    s
}

/// (texture name, bytes) of one kn5, plus total file size.
fn kn5_textures(path: &PathBuf) -> (usize, Vec<(String, usize)>) {
    let bytes = std::fs::read(path).expect("kn5");
    let mut at = 10;
    let count = read_i32(&bytes, &mut at);
    let mut textures = Vec::new();
    for _ in 0..count {
        let _active = read_i32(&bytes, &mut at);
        let name = read_string(&bytes, &mut at);
        let len = read_i32(&bytes, &mut at) as usize;
        at += len;
        textures.push((name, len));
    }
    (bytes.len(), textures)
}

#[test]
#[ignore = "diagnostic report: builds the demo three times; run with --ignored --nocapture"]
fn report_disk_size_per_profile() {
    for profile in ResourceProfile::all() {
        let out = temp_out(profile.cli_name());
        let req = PipelineRunner::demo_request(
            out.clone(),
            "rally",
            profile,
            false,
            false,
            SimTarget::AssettoCorsa,
        );
        let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo export");
        let mut total = 0usize;
        eprintln!("=== {}", profile.cli_name());
        for file in &summary.kn5_files {
            let path = out.join(file);
            let (size, textures) = kn5_textures(&path);
            let tex_bytes: usize = textures.iter().map(|(_, len)| *len).sum();
            total += size;
            eprintln!(
                "  {file}: {:.1} MB ({:.1} MB de {} texturas)",
                size as f64 / 1_048_576.0,
                tex_bytes as f64 / 1_048_576.0,
                textures.len()
            );
            if profile == ResourceProfile::LowResources || summary.kn5_files.len() <= 3 {
                for (name, len) in &textures {
                    if *len > 1_000_000 {
                        eprintln!("      {name}: {:.2} MB", *len as f64 / 1_048_576.0);
                    }
                }
            }
        }
        eprintln!("  total {:.1} MB", total as f64 / 1_048_576.0);

        // What the 3D viewer gets, by chunk, so the preview budget is visible next to the files.
        let mut by_chunk: std::collections::BTreeMap<&str, (usize, usize, usize)> =
            std::collections::BTreeMap::new();
        for mesh in &summary.preview.meshes {
            let entry = by_chunk.entry(mesh.chunk.as_str()).or_default();
            entry.0 += 1;
            entry.1 += mesh.vertex_count;
            entry.2 += mesh.vertex_count * 32 + mesh.index_count * 4;
        }
        for (chunk, (meshes, vertices, bytes)) in &by_chunk {
            eprintln!(
                "  vista previa · {chunk}: {meshes} mallas · {vertices} vértices · {:.1} MB",
                *bytes as f64 / 1_048_576.0
            );
        }
        let _ = std::fs::remove_dir_all(&out);
    }
}
