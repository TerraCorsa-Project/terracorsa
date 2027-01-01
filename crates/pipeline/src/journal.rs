// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Activity journal of a generation run: every step with its local time, where its data came
//! from, what it produced and how long it took. The app shows it live through `/api/progress` and
//! saves it to one file per day in its data folder.

use std::cell::Cell;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use time::OffsetDateTime;

/// One timed step of a generation run.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogEntry {
    /// Local wall clock, `HH:MM:SS`.
    pub time: String,
    /// Step name (`OSM`, `Relieve`, `Foto aérea`, `Solver`, `Mallas`, `Texturas`, `Escritura`).
    pub stage: String,
    /// Where the data came from: `red`, `caché de disco`, `región <id>`, `preajuste`…
    pub source: String,
    pub message: String,
    pub duration_ms: Option<u64>,
}

impl LogEntry {
    /// One line for the activity box and the daily file.
    pub fn line(&self) -> String {
        match self.duration_ms {
            Some(ms) => format!(
                "{}  {} · {} · {}{}",
                self.time,
                self.stage,
                self.source,
                self.message,
                duration_label(ms)
            ),
            None => format!(
                "{}  {} · {} · {}",
                self.time, self.stage, self.source, self.message
            ),
        }
    }
}

/// A duration as a bare figure (`3.2 s`, `40 ms`), for the middle of a message: a step whose time
/// is not wall clock (the guardrails, summed over the workers) says it in its message instead of
/// carrying a duration that would be counted as a phase.
pub fn plain_duration(ms: u64) -> String {
    if ms >= 1000 {
        format!("{:.1} s", ms as f64 / 1000.0)
    } else {
        format!("{ms} ms")
    }
}

/// The same figure with the separator the journal line puts in front of a duration.
fn duration_label(ms: u64) -> String {
    format!(" · {}", plain_duration(ms))
}

/// Bytes as the journal writes them (`1.2 MB`), so the network cost of a phase is readable.
pub fn byte_label(bytes: u64) -> String {
    const KB: f64 = 1024.0;
    const MB: f64 = KB * 1024.0;
    const GB: f64 = MB * 1024.0;
    let value = bytes as f64;
    if value >= GB {
        format!("{:.1} GB", value / GB)
    } else if value >= MB {
        format!("{:.1} MB", value / MB)
    } else if value >= KB {
        format!("{:.1} KB", value / KB)
    } else {
        format!("{bytes} B")
    }
}

#[derive(Clone, Debug)]
pub struct RunJournal {
    entries: Arc<Mutex<Vec<LogEntry>>>,
    /// Phases that are open and have not written their line yet, innermost last.
    open: Arc<Mutex<Vec<OpenSpan>>>,
    started: std::time::Instant,
}

/// A phase that is still running. Everything timed inside it is one of its children and is left
/// out of the phase's own time, so no phase counts the same second twice.
#[derive(Clone, Debug)]
struct OpenSpan {
    started: std::time::Instant,
    children: Duration,
}

/// Only the newest run is published; every run keeps its own entry list for its summary.
#[derive(Default)]
struct Store {
    latest: Option<Arc<Mutex<Vec<LogEntry>>>>,
}

fn journal_store() -> &'static Mutex<Store> {
    static STORE: OnceLock<Mutex<Store>> = OnceLock::new();
    STORE.get_or_init(|| Mutex::new(Store::default()))
}

thread_local! {
    /// Wall clock the journal stamps and files lines by. A test pins it on its own thread to
    /// write on either side of midnight.
    static JOURNAL_NOW: Cell<Option<OffsetDateTime>> = const { Cell::new(None) };
}

/// Local wall clock right now.
fn journal_now() -> OffsetDateTime {
    JOURNAL_NOW
        .with(Cell::get)
        .unwrap_or_else(|| OffsetDateTime::now_local().unwrap_or_else(|_| OffsetDateTime::now_utc()))
}

/// Pins the journal clock on the current thread to a local date and time, until the guard is
/// dropped. Tests walk across midnight with it; `None` when the date does not exist.
pub fn pin_clock(year: i32, month: u8, day: u8, hour: u8, minute: u8) -> Option<PinnedClock> {
    let date = time::Date::from_calendar_date(year, time::Month::try_from(month).ok()?, day).ok()?;
    let now = date.with_hms(hour, minute, 0).ok()?.assume_utc();
    Some(PinnedClock(JOURNAL_NOW.with(|clock| clock.replace(Some(now)))))
}

/// Puts the journal clock of the thread back as it was when dropped.
pub struct PinnedClock(Option<OffsetDateTime>);

impl Drop for PinnedClock {
    fn drop(&mut self) {
        JOURNAL_NOW.with(|clock| clock.set(self.0));
    }
}

/// Local date (`YYYY-MM-DD`) for the journal.
fn date_label(now: OffsetDateTime) -> String {
    format!(
        "{:04}-{:02}-{:02}",
        now.year(),
        now.month() as u8,
        now.day()
    )
}

/// Local date (`YYYY-MM-DD`) and time (`HH:MM:SS`) for the journal.
pub fn now_stamp() -> (String, String) {
    let now = journal_now();
    (
        date_label(now),
        format!("{:02}:{:02}:{:02}", now.hour(), now.minute(), now.second()),
    )
}

impl RunJournal {
    /// Starts a run with its own entry list and records the header line.
    pub fn begin(header: impl Into<String>) -> Self {
        let journal = Self {
            entries: Arc::new(Mutex::new(Vec::new())),
            open: Arc::new(Mutex::new(Vec::new())),
            started: std::time::Instant::now(),
        };
        if let Ok(mut store) = journal_store().lock() {
            store.latest = Some(Arc::clone(&journal.entries));
        }
        journal.record("Inicio", "app", header, None);
        journal
    }

    /// Opens a phase whose line is written on [`OpenPhase::finish`], once its own work is known.
    ///
    /// While the phase is open, every timed entry recorded on this run is one of its children and
    /// its time is taken out of the phase's, so a phase that spans others (the mesh stage, which
    /// waits for the aerial photo and the surface core) does not count their seconds as its own
    /// and the run's phases add up to its total.
    pub fn open_phase(&self, stage: impl Into<String>, source: impl Into<String>) -> OpenPhase {
        let index = {
            let mut open = self
                .open
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            open.push(OpenSpan {
                started: std::time::Instant::now(),
                children: Duration::ZERO,
            });
            open.len() - 1
        };
        OpenPhase {
            journal: self.clone(),
            stage: stage.into(),
            source: source.into(),
            index,
            written: false,
        }
    }

    /// Drops the span at `index` and returns the time that was its own: what it took minus what
    /// its children took. `None` when it was already closed.
    fn close_span(&self, index: usize) -> Option<Duration> {
        let mut open = self
            .open
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if index >= open.len() {
            return None;
        }
        let span = open.remove(index);
        Some(span.started.elapsed().saturating_sub(span.children))
    }

    /// Appends one step to this run (concurrent runs never share lines).
    pub fn record(
        &self,
        stage: impl Into<String>,
        source: impl Into<String>,
        message: impl Into<String>,
        duration: Option<Duration>,
    ) {
        let (_, time) = now_stamp();
        let entry = LogEntry {
            time,
            stage: stage.into(),
            source: source.into(),
            message: message.into(),
            duration_ms: duration.map(|d| d.as_millis() as u64),
        };
        stream_to_daily_file(&entry);
        if let Some(ms) = entry.duration_ms {
            // What this line took is one of the open phase's children: that phase leaves it out of
            // its own time, so the journal never counts the same second twice.
            if let Ok(mut open) = self.open.lock() {
                if let Some(span) = open.last_mut() {
                    span.children += Duration::from_millis(ms);
                }
            }
        }
        if let Ok(mut entries) = self.entries.lock() {
            entries.push(entry);
        }
    }

    /// Snapshot of this run's entries.
    pub fn entries(&self) -> Vec<LogEntry> {
        self.entries
            .lock()
            .map(|entries| entries.clone())
            .unwrap_or_default()
    }

    /// Appends the closing line with the three slowest timed phases, in order, and the time the
    /// phases account for: the phases do not overlap (a phase leaves out what got its own line
    /// inside it), so that sum is what the run spent in its steps and is comparable with the total
    /// of the closing `Fin` line. What the two do not cover is the work no phase measures.
    ///
    /// The message carries both languages because the journal is written to the daily file as it
    /// is, without asking the interface to translate a finished run.
    pub fn record_summary(&self) {
        let mut timed: Vec<(u64, String)> = self
            .entries()
            .into_iter()
            .filter(|entry| !matches!(entry.stage.as_str(), "Inicio" | "Fin" | "Resumen"))
            .filter_map(|entry| entry.duration_ms.map(|ms| (ms, entry.stage)))
            .collect();
        timed.sort_by(|left, right| right.0.cmp(&left.0).then(left.1.cmp(&right.1)));
        let message = if timed.is_empty() {
            "sin fases medidas · no timed phases".to_string()
        } else {
            let accounted_ms: u64 = timed.iter().map(|(ms, _)| *ms).sum();
            let sum = format!(
                " · suma de las fases · phases sum: {}",
                plain_duration(accounted_ms)
            );
            let phases = timed
                .iter()
                .take(3)
                .map(|(ms, stage)| format!("{stage} {}", plain_duration(*ms)))
                .collect::<Vec<_>>()
                .join(" · ");
            format!("3 fases más lentas · slowest phases: {phases}{sum}")
        };
        self.record("Resumen", "app", message, None);
    }

    /// Elapsed time since [`Self::begin`], for the final line.
    pub fn elapsed(&self) -> Option<Duration> {
        Some(self.started.elapsed())
    }
}

/// A phase that is open: it writes its line on [`OpenPhase::finish`] with the time that was
/// really its own, leaving out whatever got a line of its own while it ran.
#[derive(Debug)]
pub struct OpenPhase {
    journal: RunJournal,
    stage: String,
    source: String,
    /// Place of the span in the run's open list.
    index: usize,
    written: bool,
}

impl OpenPhase {
    /// Closes the phase and writes its line. What the phases recorded inside it took is not
    /// counted as its own: the two are already the journal's, apart.
    pub fn finish(mut self, message: impl Into<String>) {
        let own = self.journal.close_span(self.index);
        self.written = true;
        if let Some(own) = own {
            self.journal
                .record(self.stage.clone(), self.source.clone(), message, Some(own));
        }
    }
}

impl Drop for OpenPhase {
    fn drop(&mut self) {
        // A phase whose code left early (an error on the way) writes no line, but it must not stay
        // open: the next phases would be counted as its children.
        if !self.written {
            self.journal.close_span(self.index);
        }
    }
}

/// Entries of the newest run, which is what `/api/progress` shows while it runs.
pub fn live_entries() -> Vec<LogEntry> {
    let latest = journal_store()
        .lock()
        .ok()
        .and_then(|store| store.latest.clone());
    latest
        .and_then(|entries| entries.lock().ok().map(|entries| entries.clone()))
        .unwrap_or_default()
}

/// Folder where the app keeps the daily journals, inside its data folder.
pub fn log_dir(config_dir: &Path) -> PathBuf {
    config_dir.join("logs")
}

/// Journal file of the day `now` falls on, inside `config_dir`.
fn log_path_at(config_dir: &Path, now: OffsetDateTime) -> PathBuf {
    log_dir(config_dir).join(format!("terracorsa-{}.log", date_label(now)))
}

/// Today's journal file inside `config_dir`.
pub fn daily_log_path(config_dir: &Path) -> PathBuf {
    log_path_at(config_dir, journal_now())
}

/// Appends `entries` to today's journal file, creating the folder when needed.
pub fn append_to_daily_file(config_dir: &Path, entries: &[LogEntry]) -> std::io::Result<PathBuf> {
    append_entries_at(config_dir, journal_now(), entries)
}

/// Appends `entries` to the journal file of the day `now` falls on, creating the folder when needed.
fn append_entries_at(
    config_dir: &Path,
    now: OffsetDateTime,
    entries: &[LogEntry],
) -> std::io::Result<PathBuf> {
    let path = log_path_at(config_dir, now);
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut file = OpenOptions::new().create(true).append(true).open(&path)?;
    for entry in entries {
        writeln!(file, "{}", entry.line())?;
    }
    Ok(path)
}

/// Data folder where every recorded line is written as it is recorded.
fn daily_dir_slot() -> &'static Mutex<Option<PathBuf>> {
    static SLOT: OnceLock<Mutex<Option<PathBuf>>> = OnceLock::new();
    SLOT.get_or_init(|| Mutex::new(None))
}

/// Sends every line recorded from now on to the daily journal of `config_dir` as it happens: a run
/// closed halfway keeps what it already did, and the file changes by itself at midnight.
pub fn set_daily_log_dir(config_dir: &Path) {
    let mut slot = daily_dir_slot()
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    if slot.as_deref() != Some(config_dir) {
        *slot = Some(config_dir.to_path_buf());
    }
}

/// Writes one line to the daily journal, on the day it is written.
fn stream_to_daily_file(entry: &LogEntry) {
    let dir = daily_dir_slot()
        .lock()
        .ok()
        .and_then(|slot| slot.clone());
    if let Some(dir) = dir {
        let _ = append_entries_at(&dir, journal_now(), std::slice::from_ref(entry));
    }
}

/// Adds one line when no run is open (a tile retried from the preview, for instance): it goes to
/// the newest run, which is what `/api/progress` shows, and to today's file.
pub fn record_now(
    config_dir: &Path,
    stage: impl Into<String>,
    source: impl Into<String>,
    message: impl Into<String>,
    duration: Option<Duration>,
) -> std::io::Result<()> {
    let (_, time) = now_stamp();
    let entry = LogEntry {
        time,
        stage: stage.into(),
        source: source.into(),
        message: message.into(),
        duration_ms: duration.map(|d| d.as_millis() as u64),
    };
    let latest = journal_store()
        .lock()
        .ok()
        .and_then(|store| store.latest.clone());
    if let Some(entries) = latest {
        if let Ok(mut entries) = entries.lock() {
            entries.push(entry.clone());
        }
    }
    append_to_daily_file(config_dir, &[entry]).map(|_| ())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries_carry_local_time_source_and_duration() {
        let run = RunJournal::begin("Prueba · caja 40.15,-5.55,40.25,-5.45");
        run.record(
            "Foto aérea",
            "red (IGN)",
            "8 teselas, 0 de caché",
            Some(Duration::from_secs(3)),
        );
        let entries = run.entries();
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[1].stage, "Foto aérea");
        assert_eq!(entries[1].source, "red (IGN)");
        assert_eq!(entries[1].duration_ms, Some(3000));
        assert!(entries[1].time.len() == 8 && entries[1].time.as_bytes()[2] == b':');
        assert!(entries[1].line().contains(" · 3.0 s"));
    }

    #[test]
    fn concurrent_runs_keep_their_own_lines() {
        let first = RunJournal::begin("Primera");
        let second = RunJournal::begin("Segunda");
        first.record("OSM", "red", "primera", None);
        second.record("OSM", "caché", "segunda", None);

        let first_entries = first.entries();
        let second_entries = second.entries();
        assert!(first_entries.iter().all(|entry| entry.message != "segunda"));
        assert!(second_entries
            .iter()
            .all(|entry| entry.message != "primera"));
        assert_eq!(first_entries.len(), 2);
        assert_eq!(second_entries.len(), 2);
        assert_eq!(
            live_entries().last().map(|entry| entry.message.clone()),
            Some("segunda".to_string())
        );
    }

    #[test]
    fn the_summary_names_the_three_slowest_phases() {
        let run = RunJournal::begin("Prueba");
        run.record("OSM", "red", "una calle", Some(Duration::from_secs(20)));
        run.record(
            "Foto aérea",
            "red",
            "8 teselas",
            Some(Duration::from_secs(40)),
        );
        run.record("Mallas", "motor local", "4 trozos", Some(Duration::from_millis(900)));
        run.record("Props", "motor local", "12 props", Some(Duration::from_millis(50)));
        run.record_summary();

        let entries = run.entries();
        let summary = entries.last().expect("the summary line");
        assert_eq!(summary.stage, "Resumen");
        assert!(summary.duration_ms.is_none());
        let message = &summary.message;
        assert!(
            message.contains("Foto aérea 40.0 s")
                && message.contains("OSM 20.0 s")
                && message.contains("Mallas 900 ms"),
            "the three slowest phases must be named in order: {message}"
        );
        assert!(!message.contains("Props"), "the slowly ranked list is only three: {message}");
        assert!(
            message.contains(&format!(
                "suma de las fases · phases sum: {}",
                plain_duration(20_000 + 40_000 + 900 + 50)
            )),
            "the summary must say how much the phases account for: {message}"
        );
        assert!(summary.line().contains("Resumen · app"));
    }

    #[test]
    fn a_phase_leaves_out_the_phases_recorded_inside_it() {
        let run = RunJournal::begin("Prueba");
        let phase = run.open_phase("Mallas", "motor local");
        std::thread::sleep(Duration::from_millis(40));
        // What gets a line of its own while the phase runs is not the phase's time.
        run.record(
            "Foto aérea",
            "caché de disco",
            "8 teselas",
            Some(Duration::from_millis(400)),
        );
        run.record("Núcleo", "ajuste", "2 losetas", Some(Duration::from_millis(200)));
        phase.finish("4 trozos de terreno");

        let mallas = run
            .entries()
            .into_iter()
            .find(|entry| entry.stage == "Mallas")
            .expect("the phase line");
        let own = mallas.duration_ms.expect("the phase is timed");
        assert!(
            own < 400,
            "600 ms of children cannot be the phase's own time: {own} ms"
        );
        assert_eq!(mallas.message, "4 trozos de terreno");
    }

    #[test]
    fn the_phases_of_a_run_add_up_to_its_total() {
        let run = RunJournal::begin("Prueba");
        let t_osm = std::time::Instant::now();
        std::thread::sleep(Duration::from_millis(40));
        run.record("OSM", "red", "una calle", Some(t_osm.elapsed()));

        let phase = run.open_phase("Mallas", "motor local");
        let t_photo = std::time::Instant::now();
        std::thread::sleep(Duration::from_millis(40));
        run.record("Foto aérea", "caché", "8 teselas", Some(t_photo.elapsed()));
        std::thread::sleep(Duration::from_millis(40));
        phase.finish("4 trozos de terreno");

        let elapsed = run.elapsed().expect("the run is timed").as_millis() as u64;
        let phases: u64 = run
            .entries()
            .iter()
            .filter_map(|entry| entry.duration_ms)
            .sum();
        assert!(
            phases <= elapsed + 5 && elapsed <= phases + 100,
            "the phases ({phases} ms) must add up to the run ({elapsed} ms)"
        );
    }

    #[test]
    fn a_phase_that_never_closes_leaves_no_line_and_no_open_span_behind() {
        let run = RunJournal::begin("Prueba");
        drop(run.open_phase("Mallas", "motor local"));
        run.record("OSM", "red", "una calle", Some(Duration::from_millis(30)));
        assert_eq!(run.entries().len(), 2, "the dropped phase writes nothing");

        // The next phase is not charged with the lines of one that never closed.
        let phase = run.open_phase("Props", "motor local");
        run.record("Paisaje", "motor local", "4 árboles", Some(Duration::from_millis(50)));
        phase.finish("12 props");
        let props = run
            .entries()
            .into_iter()
            .find(|entry| entry.stage == "Props")
            .expect("the phase line");
        assert!(
            props.duration_ms.expect("the phase is timed") < 50,
            "the trees are not the props' own time: {props:?}"
        );
    }

    #[test]
    fn a_run_without_timings_says_so_in_the_summary() {
        let run = RunJournal::begin("Prueba");
        run.record_summary();
        let summary = run.entries().last().cloned().expect("the summary line");
        assert!(summary.message.contains("sin fases medidas"));
    }

    #[test]
    fn byte_counts_read_in_human_units() {
        assert_eq!(byte_label(0), "0 B");
        assert_eq!(byte_label(900), "900 B");
        assert_eq!(byte_label(2048), "2.0 KB");
        assert_eq!(byte_label(3 * 1024 * 1024), "3.0 MB");
    }

    #[test]
    fn recording_a_phase_is_cheap() {
        let run = RunJournal::begin("Prueba");
        let started = std::time::Instant::now();
        for _ in 0..10_000 {
            run.record("OSM", "red", "una calle", Some(Duration::from_millis(1)));
        }
        let per_entry = started.elapsed() / 10_000;
        assert!(
            per_entry < Duration::from_micros(200),
            "recording one phase must stay in the microseconds, took {per_entry:?}"
        );
    }

    #[test]
    fn daily_file_keeps_one_line_per_step() {
        let dir = tempfile::tempdir().unwrap();
        let run = RunJournal::begin("Prueba");
        run.record(
            "OSM",
            "caché de disco",
            "120 calles",
            Some(Duration::from_millis(40)),
        );
        let path = append_to_daily_file(dir.path(), &run.entries()).unwrap();

        let saved = fs::read_to_string(&path).unwrap();
        assert!(path.starts_with(dir.path().join("logs")));
        assert!(path.extension().is_some_and(|ext| ext == "log"));
        assert!(saved.contains("OSM · caché de disco · 120 calles · 40 ms"));
        assert!(saved.lines().count() >= 2);
        assert_eq!(daily_log_path(dir.path()), path);
    }
}
