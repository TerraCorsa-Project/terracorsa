// SPDX-License-Identifier: AGPL-3.0-or-later

//! The progress bar of a run walks a fixed list of phases and its counter only moves forward:
//! the aerial photo has its own slot and the total is the one of the list the run started with.

use std::fs;
use std::path::PathBuf;

use terracorsa_pipeline::{
    progress_history, BuildRequest, OsmSource, PhaseStep, PipelineRunner, ResourceProfile,
    SimTarget, EXPORT_PHASES, PREVIEW_PHASES,
};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_phases_test_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

fn demo_request(name: &str) -> BuildRequest {
    PipelineRunner::demo_request(
        temp_out(name),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    )
}

/// Every step of a run out of the same total, and no step below the one before it.
fn assert_walks_forward(steps: &[PhaseStep], phases: &[&str]) {
    let total = phases.len() as u8;
    assert!(!steps.is_empty(), "the run must report its phases");
    assert_eq!(
        steps.first().map(|step| step.phase_index),
        Some(1),
        "a run opens on its first phase: {steps:?}"
    );
    assert_eq!(
        steps.last().map(|step| step.phase_index),
        Some(total),
        "a run closes on its last phase: {steps:?}"
    );
    for step in steps {
        assert_eq!(
            step.total_phases, total,
            "the total is the one of the phase list and it does not change mid-run: {steps:?}"
        );
    }
    for pair in steps.windows(2) {
        assert!(
            pair[0].phase_index <= pair[1].phase_index,
            "the counter walked back from {} to {}: {steps:?}",
            pair[0].phase_index,
            pair[1].phase_index
        );
    }
    for phase in 1..=total {
        assert!(
            steps.iter().any(|step| step.phase_index == phase),
            "phase {phase} of {total} is never reported, so the list and the run do not match: \
             {steps:?}"
        );
    }
}

#[test]
fn a_preview_and_an_export_report_their_phases_forward_only() {
    let req = demo_request("preview");
    PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("synthetic preview");
    let preview = progress_history();
    assert_walks_forward(&preview, &PREVIEW_PHASES);
    let _ = fs::remove_dir_all(&req.out_dir);

    let req = demo_request("export");
    PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("synthetic export");
    let export = progress_history();
    assert_walks_forward(&export, &EXPORT_PHASES);
    let _ = fs::remove_dir_all(&req.out_dir);
}
