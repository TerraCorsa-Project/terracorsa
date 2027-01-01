// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The rayon pool a resource profile runs on.
//!
//! A [`ResourceProfile`] is the machine budget the user chose, and its `worker_threads` is what
//! that budget means in practice. Every entry point of the pipeline installs its whole run on the
//! pool of its profile ([`ProfilePool`]), so a stage cannot end up on `rayon`'s global pool by
//! calling `par_iter` outside an `install`: the photo and texture work, the outer relief, the
//! meshes, the surface core and its markings clip, the export and the live cells all run on these
//! threads. One pool per run also means the threads leave with the run instead of living on.

use std::ops::Deref;
use std::sync::{Mutex, OnceLock};

use rayon::{ThreadPool, ThreadPoolBuilder};

use crate::{PipelineError, ResourceProfile};

/// A rayon pool sized by a [`ResourceProfile`].
pub struct ProfilePool {
    pool: ThreadPool,
    profile: ResourceProfile,
}

impl ProfilePool {
    /// A pool with the worker threads `profile` asks for.
    pub fn of(profile: ResourceProfile) -> Result<Self, PipelineError> {
        let pool = ThreadPoolBuilder::new()
            .num_threads(profile.worker_threads())
            .build()
            .map_err(|error| PipelineError::ThreadPool(error.to_string()))?;
        Ok(Self { pool, profile })
    }

    /// The profile the pool was sized for.
    pub fn profile(&self) -> ResourceProfile {
        self.profile
    }

    /// How many workers the pool runs: `worker_threads` of its profile.
    pub fn threads(&self) -> usize {
        self.pool.current_num_threads()
    }

    /// The pool itself, for the code that takes a plain `rayon` pool.
    pub fn handle(&self) -> &ThreadPool {
        &self.pool
    }

    /// Runs `work` on the pool: everything it spawns with `rayon` uses these threads.
    pub fn install<T: Send>(&self, work: impl FnOnce() -> T + Send) -> T {
        self.pool.install(work)
    }
}

impl Deref for ProfilePool {
    type Target = ThreadPool;

    fn deref(&self) -> &ThreadPool {
        &self.pool
    }
}

/// Stages that asked how many rayon workers they had, in the order they asked.
fn workers_seen() -> &'static Mutex<Vec<(&'static str, usize)>> {
    static SEEN: OnceLock<Mutex<Vec<(&'static str, usize)>>> = OnceLock::new();
    SEEN.get_or_init(|| Mutex::new(Vec::new()))
}

/// Notes how many rayon workers this thread can use right now
/// (`rayon::current_num_threads()`), under a stage label.
///
/// A stage that runs inside a [`ProfilePool`] notes the profile's thread count; one that was left
/// on the global pool notes whatever `rayon` built there. The pipeline only notes it so a check
/// can tell the two apart; nothing in a build reads it back. A run leaves a handful of entries and
/// the oldest are dropped, so an app that builds for days does not grow the list.
pub fn note_workers(stage: &'static str) {
    const KEEP: usize = 32;
    let seen = rayon::current_num_threads();
    if let Ok(mut seen_log) = workers_seen().lock() {
        if seen_log.len() >= KEEP {
            seen_log.remove(0);
        }
        seen_log.push((stage, seen));
    }
}

/// Every stage noted with [`note_workers`] since the process started, in order.
pub fn observed_workers() -> Vec<(&'static str, usize)> {
    workers_seen()
        .lock()
        .map(|seen| seen.clone())
        .unwrap_or_default()
}

/// Forgets the stages noted so far, so a check can look at one run alone.
pub fn forget_observed_workers() {
    if let Ok(mut seen) = workers_seen().lock() {
        seen.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a stage notes is the thread count of the pool it is installed on.
    #[test]
    fn a_stage_inside_the_pool_notes_the_profile_threads() {
        forget_observed_workers();
        let pool = ProfilePool::of(ResourceProfile::LowResources).expect("pool");
        pool.install(|| note_workers("inside"));
        note_workers("outside");

        let seen = observed_workers();
        assert_eq!(seen.len(), 2, "{seen:?}");
        assert_eq!(seen[0].0, "inside");
        assert_eq!(
            seen[0].1,
            ResourceProfile::LowResources.worker_threads(),
            "the pool must run the threads of its profile: {seen:?}"
        );
        assert_eq!(seen[1].0, "outside");
        assert_eq!(
            seen[1].1,
            rayon::current_num_threads(),
            "outside the pool a stage sees the global one: {seen:?}"
        );
        forget_observed_workers();
        assert!(observed_workers().is_empty());
    }

    /// The pool runs the threads of its profile, and hands them to the work installed on it.
    #[test]
    fn the_pool_runs_the_threads_of_its_profile() {
        let pool = ProfilePool::of(ResourceProfile::Medium).expect("pool");
        assert_eq!(pool.profile(), ResourceProfile::Medium);
        assert_eq!(pool.threads(), ResourceProfile::Medium.worker_threads());
        assert_eq!(pool.handle().current_num_threads(), pool.threads());
        let sum: usize = pool.install(|| {
            use rayon::prelude::*;
            (0..64usize).into_par_iter().map(|n| n + 1).sum()
        });
        assert_eq!(sum, 64 * 65 / 2);
    }
}
