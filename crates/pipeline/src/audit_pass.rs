// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! One walk over the `.kn5` files of a track for every audit section asked for.
//!
//! Each section of `terracorsa audit` used to walk the files on its own: the data checks twice,
//! the road, the furniture and the ground once each. On a stage of several hundred megabytes on a
//! spinning disk the reading was nearly all of the time, and a file the cache had dropped was read
//! again for every section. Here the sections are visitors of one walk per file
//! ([`terracorsa_ac_formats::kn5_read::Kn5Fanout`]): each one is shown the same meshes in the
//! same order a walk of its own would show it, so every report keeps its numbers.

use std::path::{Path, PathBuf};

use terracorsa_ac_formats::kn5_read::{visit_kn5_read_ahead, Kn5Fanout, Kn5Visitor};

use crate::audit::{PhaseTimer, RoadCollector, RoadSurface};
use crate::data_audit::{DataAuditReport, DataKn5Pass};
use crate::furniture::{FurnitureCollector, FurnitureScene, TrackLine};
use crate::ground::{GroundChecker, GroundReport};

/// The sections the walk reads for.
#[derive(Clone, Copy, Default)]
pub struct AuditSections<'a> {
    /// The game-data checks of [`crate::data_audit`] over the folder.
    pub data: bool,
    /// The drivable road of every file, read as one surface.
    pub road: bool,
    /// The furniture beside this line, the ground kept within the corridor (metres) of it.
    pub furniture: Option<(&'a TrackLine, f32)>,
    /// The ground over the paved edges.
    pub ground: bool,
}

/// What the walk found, section by section: `None` for a section not asked for, the error of the
/// first file it could not read otherwise.
#[derive(Default)]
pub struct AuditReads {
    pub data: Option<Result<DataAuditReport, String>>,
    pub road: Option<Result<RoadSurface, String>>,
    pub furniture: Option<Result<FurnitureScene, String>>,
    pub ground: Option<Result<GroundReport, String>>,
}

/// Reads the track in `dir` once for every section of `sections`.
///
/// `files` are the `.kn5` the road, the furniture and the ground are read from, in order (the
/// list [`crate::audit::track_kn5_files`] gives); the data checks read the files their own rules
/// name, and any of those not in `files` is walked after them.
pub fn read_track(dir: &Path, files: &[PathBuf], sections: AuditSections<'_>) -> AuditReads {
    let timer = PhaseTimer::start();
    let mut data = sections.data.then(|| DataKn5Pass::new(dir));
    let mut road = sections.road.then(RoadCollector::default);
    let mut furniture = sections
        .furniture
        .map(|(line, corridor_m)| FurnitureCollector::new(line, corridor_m));
    let mut ground = sections.ground.then(GroundChecker::default);
    let mut road_error: Option<String> = None;
    let mut furniture_error: Option<String> = None;
    let mut ground_error: Option<String> = None;

    for path in files {
        // A section stops at the first file it cannot read, as a walk of its own would.
        let mut others: Vec<&mut dyn Kn5Visitor> = Vec::new();
        let road_here = road_error.is_none() && road.is_some();
        let furniture_here = furniture_error.is_none() && furniture.is_some();
        let ground_here = ground_error.is_none() && ground.is_some();
        if road_here {
            if let Some(road) = road.as_mut() {
                others.push(road);
            }
        }
        if furniture_here {
            if let Some(furniture) = furniture.as_mut() {
                others.push(furniture);
            }
        }
        if ground_here {
            if let Some(ground) = ground.as_mut() {
                others.push(ground);
            }
        }
        let result = match data.as_mut() {
            Some(data) => data.walk(path, &mut others),
            None if others.is_empty() => Ok(()),
            None => {
                visit_kn5_read_ahead(path, &mut Kn5Fanout::new(&mut others)).map(|_stats| ())
            }
        };
        drop(others);
        match result {
            Ok(()) => {
                if furniture_here {
                    if let Some(furniture) = furniture.as_mut() {
                        furniture.end_file();
                    }
                }
            }
            Err(error) => {
                let error = error.to_string();
                if road_here {
                    road_error = Some(error.clone());
                }
                if furniture_here {
                    furniture_error = Some(error.clone());
                }
                if ground_here {
                    ground_error = Some(error);
                }
            }
        }
    }
    timer.lap("reading the kn5 files");

    let mut reads = AuditReads::default();
    if let Some(data) = data {
        let timer = PhaseTimer::start();
        reads.data = Some(data.finish());
        timer.lap("data: checks");
    }
    reads.road = road.map(|road| match road_error {
        Some(error) => Err(error),
        None => Ok(road.finish()),
    });
    reads.furniture = furniture.map(|furniture| match furniture_error {
        Some(error) => Err(error),
        None => Ok(furniture.finish()),
    });
    if let Some(ground) = ground {
        let timer = PhaseTimer::start();
        reads.ground = Some(match ground_error {
            Some(error) => Err(error),
            None => Ok(ground.finish_with_files(files.len())),
        });
        timer.lap("ground: checks");
    }
    reads
}
