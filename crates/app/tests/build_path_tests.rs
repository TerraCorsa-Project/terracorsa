// SPDX-License-Identifier: AGPL-3.0-or-later

//! The app builds a track with the same threads and the same phases as the CLI.
//!
//! Both paths end up in `PipelineRunner::build_with_source`, which now installs the whole run on
//! the pool of the resource profile. This suite drives the app's own build entry point (the one
//! the Build and Install buttons reach) and the CLI's on the same synthetic demo scene, and checks
//! three things: the export is the same bytes, the stages saw the profile's pool and not the global
//! one, and the journal wrote the same phases.
//!
//! It lives in its own test binary because the worker count a stage notes is process state: no
//! other build here can overwrite it in the middle of the check.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use terracorsa_app::build_through_app;
use terracorsa_pipeline::journal::LogEntry;
use terracorsa_pipeline::profile_pool::{forget_observed_workers, observed_workers};
use terracorsa_pipeline::{
    OsmSource, PipelineRunner, ResourceProfile, SimTarget,
};

/// Half the logical cores, and never the whole machine: a build that ran on `rayon`'s global pool
/// would note a different worker count than the one this profile asks for.
const PROFILE: ResourceProfile = ResourceProfile::Medium;

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_app_build_path_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

/// Every exported file and its bytes, keyed by its path inside the track folder.
fn exported_files(root: &Path) -> BTreeMap<String, Vec<u8>> {
    fn walk(dir: &Path, root: &Path, out: &mut BTreeMap<String, Vec<u8>>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(&path, root, out);
            } else if path.is_file() {
                let key = path
                    .strip_prefix(root)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                if let Ok(bytes) = fs::read(&path) {
                    out.insert(key, bytes);
                }
            }
        }
    }
    let mut files = BTreeMap::new();
    walk(root, root, &mut files);
    files
}

/// The phases a run wrote, without repeats: the set of lines of its journal.
fn phases(entries: &[LogEntry]) -> BTreeSet<String> {
    entries.iter().map(|entry| entry.stage.clone()).collect()
}

fn entry_of<'a>(entries: &'a [LogEntry], stage: &str) -> &'a LogEntry {
    entries
        .iter()
        .find(|entry| entry.stage == stage)
        .unwrap_or_else(|| panic!("the journal has no '{stage}' line: {entries:?}"))
}

#[test]
fn the_app_builds_like_the_cli_with_the_profile_pool_and_the_same_phases() {
    let out = temp_dir("out");
    let config = temp_dir("config");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        PROFILE,
        false,
        false,
        SimTarget::AssettoCorsa,
    );

    // What the app does when Build is pressed, without a window or a socket.
    forget_observed_workers();
    let app = build_through_app(&req, &out, &config, OsmSource::Demo)
        .expect("the app must build the synthetic scene");
    let app_files = exported_files(&out);
    let app_workers = observed_workers();
    let app_phases = phases(&app.log);
    let _ = fs::remove_dir_all(&out);

    // What `terracorsa build` does: `execute_build` calls exactly this.
    forget_observed_workers();
    let cli = PipelineRunner::build_with_source(&req, OsmSource::Demo)
        .expect("the CLI must build the synthetic scene");
    let cli_files = exported_files(&out);
    let cli_workers = observed_workers();
    let cli_phases = phases(&cli.log);

    // (a) The same bytes, file by file, in the same folder.
    assert!(!app_files.is_empty(), "the app wrote nothing");
    assert_eq!(
        app_files.keys().collect::<Vec<_>>(),
        cli_files.keys().collect::<Vec<_>>(),
        "the app and the CLI must leave the same files"
    );
    for (name, bytes) in &app_files {
        assert!(
            cli_files.get(name) == Some(bytes),
            "«{name}» is not the same file on both paths ({} bytes on the app's, {} on the CLI's)",
            bytes.len(),
            cli_files.get(name).map_or(0, Vec::len)
        );
    }

    // (b) The work ran on the profile's pool, on both paths.
    assert_eq!(
        app_workers, cli_workers,
        "the app and the CLI must see the same workers"
    );
    let threads = PROFILE.worker_threads();
    let mut labels = BTreeSet::new();
    for (label, seen) in &app_workers {
        assert_eq!(
            *seen, threads,
            "«{label}» ran with {seen} rayon workers instead of the {} the profile asks for",
            threads
        );
        labels.insert(*label);
    }
    assert!(
        labels.contains("osm/relieve") && labels.contains("mallas"),
        "the provider stage and the mesh stage must both have noted their workers: {labels:?}"
    );
    // A build that escaped the profile would have noted the threads of the global pool, which is
    // the whole machine unless a shell pins it with `RAYON_NUM_THREADS` (`PROFILE` is half of it,
    // never all of it).
    let cores = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    if cores > 1 {
        assert_ne!(
            threads, cores,
            "the profile must not be sized like the global pool for this check to mean anything"
        );
    }

    // (c) The same phases, line for line.
    assert_eq!(
        app_phases, cli_phases,
        "the app and the CLI must journal the same phases"
    );
    assert!(
        app_phases.contains("Mallas") && app_phases.contains("Texturas"),
        "the build must journal its mesh and texture stages: {app_phases:?}"
    );
    assert_eq!(
        app.log.len(),
        cli.log.len(),
        "the app and the CLI must write one line per step"
    );

    // The guardrails are the sum of what each worker thread spent laying them, inside `Mallas`:
    // they say it in their message and carry no duration, so no phase counts them twice.
    for (name, run) in [("app", &app.log), ("cli", &cli.log)] {
        let biondas = entry_of(run, "Biondas");
        assert!(
            biondas.duration_ms.is_none(),
            "the {name}'s guardrails are not a phase of their own: {biondas:?}"
        );
        assert!(
            biondas.message.contains("m de bionda") && biondas.message.contains("Mallas"),
            "the {name}'s guardrail line must say its cost and where it is counted: {biondas:?}"
        );
    }

    let _ = fs::remove_dir_all(&out);
    let _ = fs::remove_dir_all(&config);
}
