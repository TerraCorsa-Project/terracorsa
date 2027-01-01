// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa audit --exam`: looks at an exported track the way a driver would and lists what is
//! wrong with it, worst first.
//!
//! Every kind of fault is one function over a [`scene::Scene`] (the line and the triangles around
//! it), so each can be tested on a few made-up triangles.

pub mod arrows;
pub mod corridor;
pub mod deadend;
pub mod floating;
pub mod foliage;
pub mod look;
pub mod marks;
pub mod scene;
pub mod shots;
pub mod signs;
pub mod surfaces;
pub mod verge;
pub mod walls;

#[cfg(test)]
pub(crate) mod testing;

use std::path::Path;

use serde::Serialize;

use scene::Scene;

/// How bad a fault is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub enum Severity {
    /// Looks wrong.
    Aviso,
    /// Breaks the picture or the drive.
    Grave,
    /// The stage cannot be driven.
    Corta,
}

impl Severity {
    pub fn label(self) -> &'static str {
        match self {
            Severity::Aviso => "AVISO",
            Severity::Grave => "GRAVE",
            Severity::Corta => "CORTA",
        }
    }
}

/// Which check found the fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub enum Kind {
    Obstacle,
    Hole,
    DoubleSurface,
    Step,
    Floating,
    Wall,
    Ground,
    Markings,
    Sign,
    Arrow,
    Verge,
    Foliage,
    DeadEnd,
}

/// One fault at one place of the stage.
#[derive(Debug, Clone, Serialize)]
pub struct Fault {
    pub kind: Kind,
    pub severity: Severity,
    /// Metres along the stage where it starts and ends.
    pub s: f32,
    pub end_s: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    /// Metres to the right of the line, negative to the left.
    pub offset: f32,
    pub side: &'static str,
    pub text: String,
    /// Size used to order faults of one severity.
    pub weight: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shot: Option<String>,
}

/// The side of the road an offset is on, as seen by the driver.
pub fn side_name(offset: f32) -> &'static str {
    if offset < -1.2 {
        "izquierda"
    } else if offset > 1.2 {
        "derecha"
    } else {
        "centro"
    }
}

/// One sample a check flagged.
#[derive(Debug, Clone)]
pub(crate) struct Hit {
    /// Faults only merge hits of the same key.
    pub key: String,
    pub station: usize,
    pub offset: f32,
    pub point: [f32; 3],
    pub size: f32,
}

/// A run of hits of one key with no gap longer than `gap` stations.
pub(crate) struct Run {
    pub key: String,
    pub first: usize,
    pub last: usize,
    pub count: usize,
    /// The largest hit.
    pub worst: Hit,
}

pub(crate) fn runs(mut hits: Vec<Hit>, gap: usize) -> Vec<Run> {
    hits.sort_by(|a, b| {
        a.key
            .cmp(&b.key)
            .then(a.station.cmp(&b.station))
            .then(a.offset.total_cmp(&b.offset))
    });
    let mut out: Vec<Run> = Vec::new();
    for hit in hits {
        match out.last_mut() {
            Some(run) if run.key == hit.key && hit.station <= run.last + gap => {
                run.last = run.last.max(hit.station);
                run.count += 1;
                if hit.size > run.worst.size {
                    run.worst = hit;
                }
            }
            _ => out.push(Run {
                key: hit.key.clone(),
                first: hit.station,
                last: hit.station,
                count: 1,
                worst: hit,
            }),
        }
    }
    out
}

impl Run {
    pub(crate) fn fault(&self, kind: Kind, severity: Severity, text: String, weight: f32) -> Fault {
        Fault {
            kind,
            severity,
            s: self.first as f32 * scene::STATION_M,
            end_s: self.last as f32 * scene::STATION_M,
            x: self.worst.point[0],
            y: self.worst.point[1],
            z: self.worst.point[2],
            offset: self.worst.offset,
            side: side_name(self.worst.offset),
            text,
            weight,
            shot: None,
        }
    }
}

/// A fault at one point.
pub(crate) fn fault_at(
    scene: &Scene,
    kind: Kind,
    severity: Severity,
    point: [f32; 3],
    text: String,
    weight: f32,
) -> Option<Fault> {
    let (station, offset) = scene.nearest(point[0], point[2])?;
    let s = station as f32 * scene::STATION_M;
    Some(Fault {
        kind,
        severity,
        s,
        end_s: s,
        x: point[0],
        y: point[1],
        z: point[2],
        offset,
        side: side_name(offset),
        text,
        weight,
        shot: None,
    })
}

/// Points each fault of a severity costs.
const POINTS: [(Severity, u32); 3] = [(Severity::Corta, 40), (Severity::Grave, 4), (Severity::Aviso, 1)];
/// Points per kilometre that leave the score at 1/e of 100.
const SCORE_SCALE: f32 = 12.0;
/// Best score of a stage that cannot be driven to the end.
const BLOCKED_SCORE: u8 = 30;

/// The score of a stage, 0 to 100: `100·e^(-p/12)` with `p` the points per kilometre, a block
/// costing 40, a serious fault 4 and a warning 1. A blocked stage never passes 30.
pub fn score(blocking: usize, serious: usize, warnings: usize, length_m: f32) -> (u8, String) {
    let counts = [blocking, serious, warnings];
    let points: u64 = POINTS
        .iter()
        .zip(counts)
        .map(|((_, p), n)| u64::from(*p) * n as u64)
        .sum();
    let km = (length_m / 1000.0).max(1.0);
    let per_km = points as f32 / km;
    let mut value = (100.0 * (-per_km / SCORE_SCALE).exp()).round() as u8;
    if blocking > 0 {
        value = value.min(BLOCKED_SCORE);
    }
    let note = format!(
        "Nota del tramo {value}/100: {points} puntos ({blocking} cortes ×40, {serious} graves ×4, \
         {warnings} avisos ×1) en {km:.1} km, {per_km:.1} por km."
    );
    (value, note)
}

/// The whole report.
#[derive(Debug, Clone, Serialize)]
pub struct ExamReport {
    pub length_m: f32,
    /// Faults that stop the stage.
    pub blocking: usize,
    pub serious: usize,
    pub warnings: usize,
    /// The stage in one number, see [`score`].
    pub score: u8,
    pub score_note: String,
    /// Worst first.
    pub faults: Vec<Fault>,
}

impl ExamReport {
    pub fn new(length_m: f32, mut faults: Vec<Fault>) -> Self {
        faults.sort_by(|a, b| {
            b.severity
                .cmp(&a.severity)
                .then(b.weight.total_cmp(&a.weight))
                .then(a.s.total_cmp(&b.s))
                .then(a.kind.cmp(&b.kind))
                .then(a.x.total_cmp(&b.x))
                .then(a.z.total_cmp(&b.z))
        });
        let count = |s: Severity| faults.iter().filter(|f| f.severity == s).count();
        let (blocking, serious, warnings) = (
            count(Severity::Corta),
            count(Severity::Grave),
            count(Severity::Aviso),
        );
        let (score, score_note) = score(blocking, serious, warnings, length_m);
        Self {
            length_m,
            blocking,
            serious,
            warnings,
            score,
            score_note,
            faults,
        }
    }

    /// One line a person understands.
    pub fn summary(&self) -> String {
        let plural = |n: usize, one: &str, many: &str| {
            format!("{n} {}", if n == 1 { one } else { many })
        };
        let cut = if self.blocking == 0 {
            "sin nada que corte la carretera".to_string()
        } else {
            plural(
                self.blocking,
                "cosa que corta la carretera",
                "cosas que cortan la carretera",
            )
        };
        format!(
            "{cut}, {}, {}",
            plural(self.serious, "fallo grave", "fallos graves"),
            plural(self.warnings, "aviso", "avisos")
        )
    }

    /// The short line the app shows once a track is generated.
    pub fn ready_line(&self) -> String {
        let others = self.serious + self.warnings;
        let notes = match others {
            0 => "sin avisos".to_string(),
            1 => "1 aviso".to_string(),
            n => format!("{n} avisos"),
        };
        match self.blocking {
            0 => format!("Tramo listo: sin nada que corte la carretera, {notes}"),
            1 => format!("Ojo: hay 1 sitio que corta la carretera, y {notes}"),
            n => format!("Ojo: hay {n} sitios que cortan la carretera, y {notes}"),
        }
    }

    /// The page printed on the console, at most `limit` faults.
    pub fn page(&self, limit: usize) -> String {
        use std::fmt::Write;
        let mut out = String::new();
        let _ = writeln!(
            out,
            "Examen del tramo ({:.1} km): {}.",
            self.length_m / 1000.0,
            self.summary()
        );
        let _ = writeln!(out, "{}", self.score_note);
        for (i, f) in self.faults.iter().take(limit).enumerate() {
            let _ = writeln!(
                out,
                "{:3}. {:5}  m {:>6.0}  ({:.0}, {:.0})  {:9}  {}{}",
                i + 1,
                f.severity.label(),
                f.s,
                f.x,
                f.z,
                f.side,
                f.text,
                f.shot
                    .as_deref()
                    .map(|s| format!("  [{s}]"))
                    .unwrap_or_default()
            );
        }
        if self.faults.len() > limit {
            let _ = writeln!(
                out,
                "... y {} más (--json los trae todos).",
                self.faults.len() - limit
            );
        }
        out
    }
}

/// Every check over a loaded scene.
pub fn examine_scene(scene: &Scene) -> ExamReport {
    let checks: [fn(&Scene) -> Vec<Fault>; 14] = [
        corridor::obstacles,
        corridor::low_boughs,
        surfaces::holes,
        surfaces::double_surfaces,
        surfaces::steps,
        floating::floating_objects,
        walls::walls,
        look::ground_look,
        marks::road_marks,
        signs::repeated_signs,
        arrows::arrow_boards,
        verge::verge_objects,
        foliage::dark_trees,
        deadend::dead_ends,
    ];
    let timer = crate::audit::PhaseTimer::start();
    let faults: Vec<Fault> = {
        use rayon::prelude::*;
        let per_check: Vec<Vec<Fault>> = checks.par_iter().map(|check| check(scene)).collect();
        per_check.into_iter().flatten().collect()
    };
    timer.lap("exam: checks");
    ExamReport::new(scene.stations.len() as f32 * scene::STATION_M, faults)
}

/// Examines the track folder `dir`, with pictures of the worst faults into `shots` when given.
pub fn examine(dir: &Path, shots: Option<(&Path, usize)>) -> Result<ExamReport, String> {
    let timer = crate::audit::PhaseTimer::start();
    let track = crate::kn5tool::load_track(dir)?;
    let sides = track.ai_widths.clone();
    let scene = scene::load(&track, &sides)?;
    timer.lap("exam: reading the track");
    let mut report = examine_scene(&scene);
    if let Some((out, count)) = shots {
        let timer = crate::audit::PhaseTimer::start();
        shots::take(&track, &scene, &mut report.faults, out, count)?;
        timer.lap("exam: pictures");
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use testing::*;

    #[test]
    fn a_clean_road_reads_as_ready() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        let report = examine_scene(&scene);
        assert_eq!(report.blocking, 0, "{:?}", report.faults);
        assert_eq!(
            report.ready_line(),
            "Tramo listo: sin nada que corte la carretera, sin avisos"
        );
    }

    #[test]
    fn the_score_falls_with_faults_per_kilometre() {
        assert_eq!(score(0, 0, 0, 9000.0).0, 100);
        assert_eq!(score(0, 4, 23, 9600.0).0, 71);
        assert!(score(0, 4, 23, 4800.0).0 < 71);
        assert_eq!(score(1, 0, 0, 9000.0).0, BLOCKED_SCORE);
    }

    #[test]
    fn faults_are_listed_worst_first() {
        let mut scene = empty_scene();
        good_road(&mut scene);
        add(&mut scene, "PROP_SIGNS_0", &[upright([20.0, 5.0], [20.1, 5.0], 1.0, 2.0)]);
        add(&mut scene, "1WALL_barrier_1", &[upright([60.0, -3.0], [60.0, 3.0], 0.0, 1.0)]);
        let report = examine_scene(&scene);
        assert_eq!(report.blocking, 1, "{:?}", report.faults);
        assert_eq!(report.faults[0].kind, Kind::Obstacle);
        assert!(report.faults.windows(2).all(|w| w[0].severity >= w[1].severity));
    }
}
