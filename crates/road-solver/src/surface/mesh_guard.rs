// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Guard rails around the constrained triangulation of one tile.
//!
//! The library that builds it panics instead of failing when the constraints it is given
//! overlap, or cross a hair away from a vertex: two borders tracing the same line with their
//! vertices at different places (an edge two shapes share, a border running along a tile side),
//! or a vertex of one border lying on another one instead of ending it. That panic takes the
//! whole build down with it: a real 14 km build died 59 minutes in that way, on one tile out of
//! thirty-six.
//!
//! So the input of a tile is first made one the library can take ([`reconcile_borders`]): every
//! vertex that sits on a border cuts it in two, and no two borders overlap afterwards. If it
//! still panics, the tile is retried on safer paths and finally as its own rectangle
//! ([`rectangle_mesh`]), and the build carries on. Which tile degraded, and why, is reported to
//! the caller in a [`MeshReport`] so the journal can say it.
//!
//! `TERRACORSA_CDT_DUMP=<folder>` writes the input of every tile that had to be fixed, or that
//! panicked, as JSON, so the offending tile can be replayed as a test.

use std::cell::Cell;
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::panic::AssertUnwindSafe;
use std::sync::Once;

use super::mesh::{MeshConfig, PlanMesh};
use super::plan::PlanPoint;

/// Which of the borders an attempt may hand to the triangulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Constraints {
    /// Every border, splitting the ones they cross.
    All,
    /// Only the borders that cross nothing; the ones that do are dropped.
    Accepted,
}

/// What a tile had to give up, in the order the attempts are tried.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fallback {
    /// Every border went in, but the clean-up pass over the triangles did not.
    NoCleanUp,
    /// Only the borders that crossed nothing went in, and no clean-up.
    AcceptedBorders,
    /// The tile is two triangles of open ground: no border of the plan survived.
    Rectangle,
}

/// What the triangulation of one tile had to fix in its input, for the build journal.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshReport {
    /// Borders cut in two where a vertex of another border lay on them.
    pub split_borders: usize,
    /// Border pieces dropped because another border already covered them.
    pub merged_borders: usize,
    /// Border pieces dropped for closing on the same point twice.
    pub dropped_borders: usize,
    /// The path the tile ended on, when the library failed on the whole border set.
    pub fallback: Option<Fallback>,
    /// What the library complained about, when it did.
    pub panic: Option<String>,
}

impl MeshReport {
    /// Whether the tile needed nothing: its input went in as it came.
    pub fn is_clean(&self) -> bool {
        self.split_borders == 0
            && self.merged_borders == 0
            && self.dropped_borders == 0
            && self.fallback.is_none()
    }
}

/// The tile as two triangles of open ground: the last resort, when nothing else came out.
///
/// A degraded tile keeps its ground (the rest of the pipeline dresses it, and the neighbouring
/// tiles still share its border) but loses the borders of the plan inside it, so no road is
/// drawn over it.
pub fn rectangle_mesh(bounds: [f64; 4], snap: f64) -> PlanMesh {
    let q = |v: f64| (v / snap).round() * snap;
    let [x0, z0, x1, z1] = bounds.map(q);
    PlanMesh {
        vertices: vec![[x0, z0], [x1, z0], [x1, z1], [x0, z1]],
        triangles: vec![[0, 1, 2], [0, 2, 3]],
        classes: vec![None, None],
    }
}

/// What [`reconcile_borders`] had to change in a border set.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BorderFixes {
    /// Borders that were cut because a vertex lay on them.
    pub split: usize,
    /// Pieces dropped because the same piece was already there.
    pub merged: usize,
    /// Pieces dropped for closing on the same point twice.
    pub dropped: usize,
}

/// The border set made one the triangulation library can take: every vertex that lies on a
/// border cuts it in two, and no two borders overlap afterwards.
///
/// Borders are split into steps of [`MeshConfig::border_step_m`] from their own ends, so two
/// borders that run along the same line put their steps at different places and overlap by a
/// fraction of one. The library splits constraints that cross, but an overlap leaves its
/// bookkeeping inconsistent and it panics. Cutting both borders at every vertex of the other one
/// turns the overlap into the same piece twice, which is then dropped, and hands the library a
/// set it can take.
///
/// Coordinates were snapped to the mesh grid already, so a vertex nearer than one grid cell to a
/// border is one the snapping put on it. No border is dropped for being short: a piece one cell
/// long separates two regions as well as a long one, and dropping it joined the road with the
/// ground beside it along a whole stretch of it.
pub fn reconcile_borders(
    points: &[PlanPoint],
    borders: &[[usize; 2]],
    config: &MeshConfig,
) -> (Vec<[usize; 2]>, BorderFixes) {
    let on = config.snap_m;
    let cell = config.border_step_m.max(1.0);
    let cell_of = |v: f64| (v / cell).floor() as i64;
    let mut index: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        index.entry((cell_of(p[0]), cell_of(p[1]))).or_default().push(i);
    }
    let mut fixes = BorderFixes::default();
    let mut seen: HashSet<[usize; 2]> = HashSet::with_capacity(borders.len());
    let mut out: Vec<[usize; 2]> = Vec::with_capacity(borders.len());
    let mut cuts: Vec<(f64, usize)> = Vec::new();
    for &[a, b] in borders {
        let (p, q) = (points[a], points[b]);
        let (dx, dz) = (q[0] - p[0], q[1] - p[1]);
        let len = (dx * dx + dz * dz).sqrt();
        cuts.clear();
        for cx in cell_of(p[0].min(q[0]) - on)..=cell_of(p[0].max(q[0]) + on) {
            for cz in cell_of(p[1].min(q[1]) - on)..=cell_of(p[1].max(q[1]) + on) {
                let Some(list) = index.get(&(cx, cz)) else {
                    continue;
                };
                for &v in list {
                    if v == a || v == b {
                        continue;
                    }
                    let r = points[v];
                    // How far along the border the vertex falls, and how far off it.
                    let along = ((r[0] - p[0]) * dx + (r[1] - p[1]) * dz) / len;
                    if along <= on || along >= len - on {
                        continue;
                    }
                    let off = ((r[0] - p[0]) * dz - (r[1] - p[1]) * dx) / len;
                    if off.abs() > on {
                        continue;
                    }
                    cuts.push((along, v));
                }
            }
        }
        if cuts.is_empty() {
            push_border(&mut out, &mut seen, a, b, &mut fixes);
            continue;
        }
        cuts.sort_unstable_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        cuts.dedup();
        fixes.split += 1;
        let mut prev = a;
        for &(_, v) in &cuts {
            push_border(&mut out, &mut seen, prev, v, &mut fixes);
            prev = v;
        }
        push_border(&mut out, &mut seen, prev, b, &mut fixes);
    }
    (out, fixes)
}

/// Adds the border piece `a`–`b` unless it is already in the set, counting what it had to drop.
///
/// A piece shorter than a grid cell is kept: it separates two regions as well as a long one does,
/// and dropping it joined the road with the ground beside it along a whole stretch of it.
fn push_border(
    out: &mut Vec<[usize; 2]>,
    seen: &mut HashSet<[usize; 2]>,
    a: usize,
    b: usize,
    fixes: &mut BorderFixes,
) {
    if a == b {
        fixes.dropped += 1;
        return;
    }
    let key = if a < b { [a, b] } else { [b, a] };
    if !seen.insert(key) {
        fixes.merged += 1;
        return;
    }
    out.push([a, b]);
}

/// Runs `f`, catching a panic so one tile cannot bring the whole build down.
///
/// The message of the panic comes back as the error. It is kept off the console: the build
/// carries on, and a `panicked at` line in the log of a build that finished reads as a failure.
/// Every other thread, and every panic outside a guarded attempt, keeps the default hook.
pub fn guarded<R>(f: impl FnOnce() -> R) -> Result<R, String> {
    install_quiet_hook();
    // Saved and put back, so a guard inside another one leaves the real one quiet.
    let was_quiet = QUIET.with(|q| q.replace(true));
    let outcome = std::panic::catch_unwind(AssertUnwindSafe(f));
    QUIET.with(|q| q.set(was_quiet));
    outcome.map_err(|payload| {
        payload
            .downcast_ref::<&str>()
            .map(|s| (*s).to_string())
            .or_else(|| payload.downcast_ref::<String>().cloned())
            .unwrap_or_else(|| "panic with no message".to_string())
    })
}

thread_local! {
    /// Set while a guarded attempt runs, so the panic hook keeps quiet for it.
    static QUIET: Cell<bool> = const { Cell::new(false) };
}

/// Chains a hook that stays quiet for the guarded attempts in front of the default one, once.
fn install_quiet_hook() {
    static INSTALL: Once = Once::new();
    INSTALL.call_once(|| {
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            if QUIET.with(Cell::get) {
                return;
            }
            previous(info);
        }));
    });
}

/// The folder the tile dumps go to, when `TERRACORSA_CDT_DUMP` names one.
fn dump_folder() -> Option<String> {
    std::env::var("TERRACORSA_CDT_DUMP")
        .ok()
        .filter(|folder| !folder.is_empty())
}

/// Writes the input of one tile (its points and its borders) as JSON, so a tile that breaks the
/// triangulation can be replayed as a test. Off unless `TERRACORSA_CDT_DUMP` names a folder.
pub fn dump_tile(
    points: &[PlanPoint],
    borders: &[[usize; 2]],
    bounds: [f64; 4],
    config: &MeshConfig,
    reason: &str,
) {
    let Some(folder) = dump_folder() else {
        return;
    };
    let mut text = String::with_capacity(points.len() * 22 + borders.len() * 10 + 256);
    text.push_str("{\n");
    let _ = writeln!(text, "  \"reason\": \"{reason}\",");
    let _ = writeln!(
        text,
        "  \"bounds\": [{}, {}, {}, {}],",
        bounds[0], bounds[1], bounds[2], bounds[3]
    );
    let _ = writeln!(text, "  \"snap_m\": {},", config.snap_m);
    text.push_str("  \"points\": [");
    for (i, p) in points.iter().enumerate() {
        if i > 0 {
            text.push(',');
        }
        let _ = write!(text, "[{}, {}]", p[0], p[1]);
    }
    text.push_str("],\n  \"borders\": [");
    for (i, [a, b]) in borders.iter().enumerate() {
        if i > 0 {
            text.push(',');
        }
        let _ = write!(text, "[{a},{b}]");
    }
    text.push_str("]\n}\n");
    let name = format!("cdt_{:.0}_{:.0}_{reason}.json", bounds[0], bounds[1]);
    let path = std::path::Path::new(&folder).join(name);
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let _ = std::fs::write(path, text);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> MeshConfig {
        MeshConfig::default()
    }

    fn points(list: &[[f64; 2]]) -> Vec<PlanPoint> {
        let snap = config().snap_m;
        list.iter()
            .map(|p| [(p[0] / snap).round() * snap, (p[1] / snap).round() * snap])
            .collect()
    }

    /// Two borders along the same line with their vertices at different places — what splitting
    /// makes of two shapes that share an edge — come out as the same pieces twice, and the
    /// second copy is dropped.
    #[test]
    fn an_overlapping_border_is_cut_at_the_other_one_s_vertices() {
        let points = points(&[[0.0, 0.0], [5.0, 0.0], [10.0, 0.0], [7.0, 0.0]]);
        // A run 0–10 and a second one 0–7: they share the stretch from 0 to 7.
        let (out, fixes) = reconcile_borders(&points, &[[0, 2], [0, 3]], &config());
        assert_eq!(fixes.split, 2, "{fixes:?}");
        assert_eq!(fixes.merged, 2, "{fixes:?}");
        assert_eq!(fixes.dropped, 0, "{fixes:?}");
        assert_eq!(out, vec![[0, 1], [1, 3], [3, 2]]);
    }

    /// A set that needs nothing comes out exactly as it went in, in the same order: the output of
    /// every tile that had no problem must not change.
    #[test]
    fn a_clean_border_set_is_left_alone() {
        let points: Vec<PlanPoint> = vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0], [9.0, 2.0]];
        let borders = [[0, 1], [1, 2], [2, 3], [3, 0]];
        let (out, fixes) = reconcile_borders(&points, &borders, &config());
        assert_eq!(out, borders.to_vec());
        assert_eq!(fixes, BorderFixes::default());
    }

    /// A border only one grid cell long is kept: it separates two regions as well as a long one,
    /// and dropping it opened a hole in the road of a whole tile when it was tried.
    #[test]
    fn a_short_border_keeps_separating_its_two_regions() {
        let snap = config().snap_m;
        let points = vec![[0.0, 0.0], [snap, 0.0], [8.0, 0.0]];
        let (out, fixes) = reconcile_borders(&points, &[[0, 1], [0, 2]], &config());
        assert_eq!(fixes, BorderFixes::default(), "{fixes:?}");
        assert_eq!(out, vec![[0, 1], [0, 2]]);
    }

    /// The last resort covers the tile with two triangles of open ground.
    #[test]
    fn the_rectangle_fallback_covers_the_tile() {
        let mesh = rectangle_mesh([-10.0, 20.0, 10.0, 40.0], 1.0 / 128.0);
        let total: f64 = (0..mesh.triangles.len()).map(|t| mesh.triangle_area(t)).sum();
        assert!((total - 400.0).abs() < 1e-6, "area {total}");
        assert!(mesh.classes.iter().all(Option::is_none));
    }
}
