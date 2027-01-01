// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Retirement of what a previous export left in a track folder.
//!
//! Assetto Corsa loads every `.kn5` it finds under the track folder, so a second export that
//! writes fewer chunks used to leave the old meshes on top of the new ones. The exporter now
//! leaves a manifest (`terracorsa-files.txt`) listing the files it wrote, and the next run
//! removes exactly those. Only paths that stay inside the track folder are ever touched: no
//! `..`, no absolute path and no symlink is followed.

use std::fs;
use std::path::{Component, Path, PathBuf};

use crate::Result;

/// Manifest the exporter writes in the track folder with the files of that export.
pub const TRACK_MANIFEST_NAME: &str = "terracorsa-files.txt";

/// Files a folder from before the manifest can only be cleaned of by name.
///
/// Every path here is fixed (the `.kn5` chunks are not: their name depends on the run), so the
/// legacy sweep also takes the `.kn5` files and `models*.ini` sitting at the root, which only the
/// exporter writes.
pub const KNOWN_EXPORT_FILES: &[&str] = &[
    "models.ini",
    "map.png",
    "README_TRACK.txt",
    "ATTRIBUTION.txt",
    "stage_manifest.json",
    "ai/fast_lane.ai",
    "ai/pit_lane.ai",
    "data/surfaces.ini",
    "data/cameras.ini",
    "data/lighting.ini",
    "data/map.ini",
    "data/pacenotes.json",
    "ui/outline.png",
    "ui/preview.png",
    "ui/ui_track.json",
    "extension/ext_config.ini",
    "extension/grass_fx/blades.dds",
    "extension/lua/cell_manifest.json",
    "extension/lua/script.lua",
];

/// Removes what the previous export of `track_dir` generated and returns the files removed.
///
/// With a manifest, only the paths it lists are candidates; without one, the fixed names of
/// [`KNOWN_EXPORT_FILES`] plus the generated `.kn5` and `models*.ini` at the root. A file the
/// user put there by hand is never in either set and stays. Paths that would leave the folder,
/// and symlinks (whose target lives elsewhere), are skipped.
pub fn prune_previous_export(track_dir: &Path) -> Result<Vec<PathBuf>> {
    let mut removed = Vec::new();
    if !track_dir.is_dir() {
        return Ok(removed);
    }
    let candidates = match fs::read_to_string(track_dir.join(TRACK_MANIFEST_NAME)) {
        Ok(text) => manifest_entries(&text),
        Err(_) => legacy_entries(track_dir),
    };
    for relative in candidates {
        let Some(path) = confined_file(track_dir, &relative) else {
            continue;
        };
        fs::remove_file(&path)?;
        removed.push(path);
    }
    Ok(removed)
}

/// Writes the manifest of the export that just finished in `track_dir`.
pub fn write_track_manifest(track_dir: &Path, files: &[PathBuf]) -> Result<()> {
    let mut entries: Vec<String> = files
        .iter()
        .filter_map(|path| relative_slash_path(track_dir, path))
        .collect();
    entries.sort();
    entries.dedup();

    let mut text = String::from(
        "# Ficheros que ha escrito TerraCorsa en esta carpeta. La próxima exportación los retira.\n",
    );
    for entry in entries {
        text.push_str(&entry);
        text.push('\n');
    }
    fs::write(track_dir.join(TRACK_MANIFEST_NAME), text)?;
    Ok(())
}

fn manifest_entries(text: &str) -> Vec<String> {
    text.lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(str::to_string)
        .collect()
}

/// The names a folder exported before the manifest can be cleaned of: the fixed outputs plus the
/// generated chunk and model files the exporter leaves at the root.
fn legacy_entries(track_dir: &Path) -> Vec<String> {
    let mut entries: Vec<String> = KNOWN_EXPORT_FILES.iter().map(|s| s.to_string()).collect();
    let Ok(dir) = fs::read_dir(track_dir) else {
        return entries;
    };
    for entry in dir.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let lower = name.to_ascii_lowercase();
        let generated =
            lower.ends_with(".kn5") || (lower.starts_with("models") && lower.ends_with(".ini"));
        if generated && !entries.iter().any(|known| known.eq_ignore_ascii_case(&name)) {
            entries.push(name);
        }
    }
    entries
}

/// `track_dir/relative` only when every step stays inside the folder as a plain file.
///
/// Anything that is not a run of ordinary names is refused (`..`, an absolute path, a Windows
/// separator), and so is a step that is a symlink: deleting through it would remove a file that
/// lives outside the track, and only the link belongs to the folder.
fn confined_file(track_dir: &Path, relative: &str) -> Option<PathBuf> {
    let trimmed = relative.trim();
    if trimmed.is_empty() || trimmed.contains('\\') || trimmed.contains('\0') {
        return None;
    }
    let candidate = Path::new(trimmed);
    if candidate.is_absolute() {
        return None;
    }
    let mut path = track_dir.to_path_buf();
    let mut is_file = false;
    for component in candidate.components() {
        let Component::Normal(name) = component else {
            return None;
        };
        path.push(name);
        let metadata = fs::symlink_metadata(&path).ok()?;
        if metadata.file_type().is_symlink() {
            return None;
        }
        is_file = metadata.is_file();
    }
    is_file.then_some(path)
}

fn relative_slash_path(track_dir: &Path, path: &Path) -> Option<String> {
    let relative = path.strip_prefix(track_dir).ok()?;
    let mut parts = Vec::new();
    for component in relative.components() {
        let Component::Normal(name) = component else {
            return None;
        };
        parts.push(name.to_string_lossy().into_owned());
    }
    if parts.is_empty() {
        None
    } else {
        Some(parts.join("/"))
    }
}
