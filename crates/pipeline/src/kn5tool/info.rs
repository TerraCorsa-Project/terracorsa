// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! `terracorsa kn5 info`: what a `.kn5` track is made of.
//!
//! Two walks: the structure pass (version, textures, materials, nodes, flags) and the geometry pass
//! that the tree count and the exact bounding box need. Nothing is decoded that the report does not
//! show, so a two-gigabyte track is measured without being loaded.

use super::metrics::measure;
use super::scan::{info_report, scan, InfoReport, TreeSummary};
use super::Track;

/// Reads a track and builds the report of `terracorsa kn5 info`.
pub fn info(track: &Track) -> Result<InfoReport, String> {
    let scene = scan(track)?;
    let metrics = measure(track, &scene)?;
    let trees = TreeSummary {
        meshes: metrics.tree_meshes,
        trees: metrics.trees_total,
        trees_per_km: metrics.trees_per_km,
        height_median_m: metrics.tree_height_median_m,
        height_p90_m: metrics.tree_height_p90_m,
        height_max_m: metrics.tree_height_max_m,
        triangles: metrics.tree_triangles,
        tallest_at: None,
    };
    let mut report = info_report(track, &scene, trees);
    // The exact box of the vertices is worth the second walk: the structure only knows spheres.
    report.totals.bounds = metrics.bounds;
    report.totals.size_m = metrics.bounds.size();
    Ok(report)
}
