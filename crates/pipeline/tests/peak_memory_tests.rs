// SPDX-License-Identifier: AGPL-3.0-or-later

//! Peak-memory reporting of a whole synthetic export, so the memory behaviour of the pipeline can
//! be compared across runs and changes without a full build of a real stage. Run it with
//! `TERRACORSA_MEM_LOG=1` and `--nocapture` to see the per-phase RSS samples on stderr.

use std::path::PathBuf;

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_peak_mem_{}_{}",
        name,
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

#[test]
#[ignore = "diagnostic report: builds the whole demo; run with --ignored --nocapture"]
fn a_synthetic_export_reports_its_peak_memory() {
    let out = temp_out("fast_rally");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo export");
    let peak = summary
        .peak_ram_mb
        .expect("the OS reports the process memory on this host");
    let preview = summary.preview_scene.as_ref().expect("preview buffers");
    eprintln!(
        "peak_ram_mb={peak:.1} · {} mallas · {:.1} MB de búfer · {:.1} MB de texturas",
        summary.preview.meshes.len(),
        preview.buffers.len() as f64 / 1_048_576.0,
        (preview.byte_len() - preview.buffers.len()) as f64 / 1_048_576.0
    );
    assert!(peak > 0.0, "expected a positive peak, got {peak}");
    let _ = std::fs::remove_dir_all(&out);
}
