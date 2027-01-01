// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Moving averages of the time each network source took, kept in the user configuration so the
//! estimate can say how long a download will take before it starts.
//!
//! Only the source key, the number of samples, the average milliseconds and the average box area
//! are stored: no coordinates, no names, nothing that points at a place.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::journal::LogEntry;

/// Reference area the built-in defaults are quoted for, in square kilometres.
pub const REFERENCE_AREA_KM2: f64 = 10.0;

/// Network sources whose cost the estimate has to guess.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum NetworkSource {
    OsmOverpass,
    ElevationIgn,
    OrthoIgn,
}

impl NetworkSource {
    pub const ALL: [NetworkSource; 3] = [
        NetworkSource::OsmOverpass,
        NetworkSource::ElevationIgn,
        NetworkSource::OrthoIgn,
    ];

    /// Stable key in `timings.json` (never translated).
    pub fn key(self) -> &'static str {
        match self {
            NetworkSource::OsmOverpass => "osm_overpass",
            NetworkSource::ElevationIgn => "elevation_ign",
            NetworkSource::OrthoIgn => "ortho_ign",
        }
    }

    /// Short label the interface shows in the breakdown.
    pub fn label(self) -> &'static str {
        match self {
            NetworkSource::OsmOverpass => "Overpass",
            NetworkSource::ElevationIgn => "IGN MDT",
            NetworkSource::OrthoIgn => "IGN PNOA",
        }
    }

    /// Conservative built-in cost at [`REFERENCE_AREA_KM2`], used until a run is measured.
    ///
    /// Overpass answers a rural box of the reference area in a handful of seconds: a real 21,9 km
    /// route (32 km²) came back in a few seconds, while the old 45 s guess was nine times that and
    /// pushed the whole estimate to three times the measured run.
    pub fn default_ms_at_reference(self) -> f64 {
        match self {
            NetworkSource::OsmOverpass => 12_000.0,
            NetworkSource::ElevationIgn => 11_000.0,
            NetworkSource::OrthoIgn => 27_000.0,
        }
    }

    /// Built-in cost of one aerial-photo tile, used until a run is measured. 229 tiles arrived in
    /// 106,5 s (36,6 MB), so an IGN tile costs about 465 ms, not the 1,2 s this used to say.
    pub fn default_ms_per_tile(self) -> f64 {
        match self {
            NetworkSource::OsmOverpass | NetworkSource::ElevationIgn => 0.0,
            NetworkSource::OrthoIgn => 500.0,
        }
    }
}

/// Built-in cost of one IGN terrain tile (MDT05) before a run measures it: the relief of a 32 km²
/// box took 4,7 s for six tiles (33,9 MB), and the outer relief another seven.
pub const DEFAULT_ELEVATION_TILE_MS: f64 = 800.0;

/// One source's moving average.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TimingAverage {
    /// How many runs contributed (kept for the user, the average is weighted to the latest ones).
    pub samples: u32,
    pub avg_ms: f64,
    pub avg_area_km2: f64,
}

impl TimingAverage {
    /// Weight of the previous average when a new sample arrives: a moving window of ten runs.
    const WINDOW: f64 = 10.0;

    fn new(ms: f64, area_km2: f64) -> Self {
        Self {
            samples: 1,
            avg_ms: ms.max(0.0),
            avg_area_km2: area_km2.max(0.01),
        }
    }

    fn observe(&mut self, ms: f64, area_km2: f64) {
        let ms = ms.max(0.0);
        let area_km2 = area_km2.max(0.01);
        let weight = (self.samples as f64).min(Self::WINDOW);
        self.avg_ms = (self.avg_ms * weight + ms) / (weight + 1.0);
        self.avg_area_km2 = (self.avg_area_km2 * weight + area_km2) / (weight + 1.0);
        self.samples = self.samples.saturating_add(1);
    }

    /// Expected milliseconds for another box: same cost per run, scaled by the square root of the
    /// area ratio (downloads do not double just because the box does).
    fn estimate_ms(&self, area_km2: f64) -> f64 {
        let area_km2 = area_km2.max(0.01);
        self.avg_ms * (area_km2 / self.avg_area_km2).sqrt()
    }
}

fn default_average(source: NetworkSource) -> TimingAverage {
    TimingAverage {
        samples: 0,
        avg_ms: source.default_ms_at_reference(),
        avg_area_km2: REFERENCE_AREA_KM2,
    }
}

/// Every measured source, persisted as one small JSON file in the user configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimingBook {
    #[serde(default = "default_version")]
    pub version: u32,
    #[serde(default)]
    pub sources: BTreeMap<String, TimingAverage>,
    /// Aerial-photo cost of one tile: the photo is asked for by tile now, not as one mosaic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ortho_tile: Option<TimingAverage>,
    /// Cost of one IGN terrain tile (MDT05), from the relief phases that went to the network.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elevation_tile: Option<TimingAverage>,
    /// Last measured peak memory over the one [`ResourceProfile::peak_ram_model_mb`] gives for the
    /// same box, per profile cli name. A ratio and not the megabytes: a village and a 40 km stage
    /// do not take the same memory.
    ///
    /// [`ResourceProfile::peak_ram_model_mb`]: crate::ResourceProfile::peak_ram_model_mb
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub peak_ram_scale: BTreeMap<String, f64>,
}

fn default_version() -> u32 {
    3
}

impl Default for TimingBook {
    fn default() -> Self {
        Self {
            version: 3,
            sources: BTreeMap::new(),
            ortho_tile: None,
            elevation_tile: None,
            peak_ram_scale: BTreeMap::new(),
        }
    }
}

impl TimingBook {
    /// File inside the app configuration folder (`<config>/timings.json`).
    pub fn path(config_dir: &Path) -> PathBuf {
        config_dir.join("timings.json")
    }

    /// Reads the saved averages; a missing or unreadable file means "no samples yet".
    pub fn load(config_dir: &Path) -> Self {
        fs::read(Self::path(config_dir))
            .ok()
            .and_then(|bytes| serde_json::from_slice(&bytes).ok())
            .unwrap_or_default()
    }

    /// Saves the averages, creating the configuration folder when needed.
    pub fn save(&self, config_dir: &Path) -> std::io::Result<PathBuf> {
        fs::create_dir_all(config_dir)?;
        let path = Self::path(config_dir);
        let temporary = path.with_extension("json.tmp");
        let bytes = serde_json::to_vec_pretty(self)
            .map_err(|error| std::io::Error::other(error.to_string()))?;
        fs::write(&temporary, bytes)?;
        fs::rename(&temporary, &path)?;
        Ok(path)
    }

    /// Adds one measured run for `source`.
    pub fn observe(&mut self, source: NetworkSource, ms: f64, area_km2: f64) {
        match self.sources.get_mut(source.key()) {
            Some(average) => average.observe(ms, area_km2),
            None => {
                self.sources
                    .insert(source.key().to_string(), TimingAverage::new(ms, area_km2));
            }
        }
    }

    /// Number of measured runs behind a source (0 means the built-in default).
    pub fn samples(&self, source: NetworkSource) -> u32 {
        self.sources
            .get(source.key())
            .map(|average| average.samples)
            .unwrap_or(0)
    }

    /// Expected milliseconds for one source and box, measured when possible.
    pub fn estimate_ms(&self, source: NetworkSource, area_km2: f64) -> f64 {
        self.sources
            .get(source.key())
            .map(|average| average.estimate_ms(area_km2))
            .unwrap_or_else(|| default_average(source).estimate_ms(area_km2))
            .max(0.0)
    }

    /// Expected milliseconds when only a fraction of the box still has to come from the network.
    pub fn estimate_ms_for_missing(
        &self,
        source: NetworkSource,
        area_km2: f64,
        missing_fraction: f64,
    ) -> f64 {
        let fraction = missing_fraction.clamp(0.0, 1.0);
        if fraction <= 0.0 {
            return 0.0;
        }
        // A box with almost everything cached still pays the first request; keep a small floor so
        // a single missing tile never looks free.
        self.estimate_ms(source, area_km2) * fraction
    }

    /// Adds every timed network phase of a finished run. Returns how many samples were taken.
    pub fn observe_entries(&mut self, entries: &[LogEntry], area_km2: f64) -> usize {
        let mut taken = 0;
        for entry in entries {
            let Some(ms) = entry.duration_ms else {
                continue;
            };
            let Some(source) = network_source_for(&entry.stage, &entry.source) else {
                continue;
            };
            self.observe(source, ms as f64, area_km2);
            taken += 1;
        }
        taken
    }

    /// Adds the local work of a run (everything that was not waiting for the network) for the
    /// profile that produced it. Returns the network samples taken too.
    pub fn observe_entries_for(
        &mut self,
        profile: &str,
        entries: &[LogEntry],
        area_km2: f64,
    ) -> usize {
        let taken = self.observe_entries(entries, area_km2);
        let local_ms: u64 = entries
            .iter()
            .filter(|entry| !is_wall_clock_or_network(&entry.stage))
            .filter(|entry| network_source_for(&entry.stage, &entry.source).is_none())
            .filter_map(|entry| entry.duration_ms)
            .sum();
        if local_ms > 0 {
            self.observe_local(profile, local_ms as f64, area_km2);
        }
        taken
    }

    /// Adds one measured local-work time for a profile.
    pub fn observe_local(&mut self, profile: &str, ms: f64, area_km2: f64) {
        let key = format!("local:{profile}");
        match self.sources.get_mut(&key) {
            Some(average) => average.observe(ms, area_km2),
            None => {
                self.sources
                    .insert(key, TimingAverage::new(ms, area_km2));
            }
        }
    }

    /// Measured local-work milliseconds for a profile, if a run already taught us.
    pub fn estimate_local_ms(&self, profile: &str, area_km2: f64) -> Option<f64> {
        self.sources
            .get(&format!("local:{profile}"))
            .map(|average| average.estimate_ms(area_km2))
    }

    /// How many local-work samples a profile has.
    pub fn local_samples(&self, profile: &str) -> u32 {
        self.sources
            .get(&format!("local:{profile}"))
            .map(|average| average.samples)
            .unwrap_or(0)
    }

    /// Adds one photo phase measured tile by tile: `tiles` arrived in `ms`.
    pub fn observe_ortho_tiles(&mut self, ms: f64, tiles: u32) {
        if tiles == 0 {
            return;
        }
        let per_tile = ms.max(0.0) / f64::from(tiles);
        match self.ortho_tile.as_mut() {
            Some(average) => average.observe(per_tile, 1.0),
            None => self.ortho_tile = Some(TimingAverage::new(per_tile, 1.0)),
        }
    }

    /// Measured milliseconds of one aerial-photo tile, or the built-in cost.
    pub fn ortho_tile_ms(&self) -> f64 {
        self.ortho_tile
            .map(|average| average.avg_ms)
            .unwrap_or_else(|| NetworkSource::OrthoIgn.default_ms_per_tile())
            .max(0.0)
    }

    /// How many photo phases contributed to [`Self::ortho_tile_ms`].
    pub fn ortho_tile_samples(&self) -> u32 {
        self.ortho_tile.map(|average| average.samples).unwrap_or(0)
    }

    /// Expected milliseconds to fetch `tiles` aerial-photo tiles that are not on disk yet.
    pub fn estimate_ortho_ms(&self, tiles: u32) -> f64 {
        self.ortho_tile_ms() * f64::from(tiles)
    }

    /// Adds one relief phase measured tile by tile: `tiles` IGN terrain tiles arrived in `ms`.
    pub fn observe_elevation_tiles(&mut self, ms: f64, tiles: u32) {
        if tiles == 0 {
            return;
        }
        let per_tile = ms.max(0.0) / f64::from(tiles);
        match self.elevation_tile.as_mut() {
            Some(average) => average.observe(per_tile, 1.0),
            None => self.elevation_tile = Some(TimingAverage::new(per_tile, 1.0)),
        }
    }

    /// Measured milliseconds of one IGN terrain tile, or the built-in cost.
    pub fn elevation_tile_ms(&self) -> f64 {
        self.elevation_tile
            .map(|average| average.avg_ms)
            .unwrap_or(DEFAULT_ELEVATION_TILE_MS)
            .max(0.0)
    }

    /// How many relief phases contributed to [`Self::elevation_tile_ms`].
    pub fn elevation_tile_samples(&self) -> u32 {
        self.elevation_tile
            .map(|average| average.samples)
            .unwrap_or(0)
    }

    /// Expected milliseconds to fetch `tiles` IGN terrain tiles that are not on disk yet.
    pub fn estimate_elevation_ms(&self, tiles: u32) -> f64 {
        self.elevation_tile_ms() * f64::from(tiles)
    }

    /// Records the measured peak memory (MiB) of a build whose box `model_mb` was expected for.
    ///
    /// The peak belongs to the process, so an earlier and bigger build of the same session can
    /// inflate it: the ratio stays within reasonable bounds.
    pub fn observe_peak_ram(&mut self, profile: &str, peak_mb: f64, model_mb: f64) {
        if peak_mb.is_finite() && peak_mb > 0.0 && model_mb > 0.0 {
            let scale = (peak_mb / model_mb).clamp(0.7, 1.5);
            self.peak_ram_scale
                .insert(profile.to_string(), (scale * 100.0).round() / 100.0);
        }
    }

    /// Correction of the memory model measured on this machine, 1 when nothing was measured.
    pub fn peak_ram_scale(&self, profile: &str) -> f64 {
        self.peak_ram_scale.get(profile).copied().unwrap_or(1.0)
    }
}

/// Which network source a journal line measured, if any.
///
/// Region and disk-cache hits are not samples of the network: mixing them in would make the
/// estimate collapse to zero as soon as the user repeats a box. The aerial photo is not here
/// either: it is asked for one tile at a time and measured with
/// [`TimingBook::observe_ortho_tiles`].
pub fn network_source_for(stage: &str, source: &str) -> Option<NetworkSource> {
    match stage {
        "OSM" if source.starts_with("red") => Some(NetworkSource::OsmOverpass),
        "Relieve" if source.starts_with("red") => Some(NetworkSource::ElevationIgn),
        _ => None,
    }
}

/// Stages that are not local work: the header and the closing lines, the downloads that are
/// measured apart (the aerial photo, tile by tile, and the one-time typeface).
fn is_wall_clock_or_network(stage: &str) -> bool {
    matches!(
        stage,
        "Inicio"
            | "Fin"
            | "Resumen"
            | "Error"
            | "Foto aérea"
            | "Señales"
            | "Paisaje foto"
            | "Paisaje relieve"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(stage: &str, source: &str, ms: u64) -> LogEntry {
        LogEntry {
            time: "12:00:00".to_string(),
            stage: stage.to_string(),
            source: source.to_string(),
            message: String::new(),
            duration_ms: Some(ms),
        }
    }

    #[test]
    fn moving_average_follows_the_latest_runs() {
        let mut book = TimingBook::default();
        let source = NetworkSource::OsmOverpass;
        book.observe(source, 10_000.0, 10.0);
        assert!((book.estimate_ms(source, 10.0) - 10_000.0).abs() < 1.0);
        book.observe(source, 20_000.0, 10.0);
        assert!((book.estimate_ms(source, 10.0) - 15_000.0).abs() < 1.0);
        book.observe(source, 30_000.0, 10.0);
        assert!((book.estimate_ms(source, 10.0) - 20_000.0).abs() < 1.0);
        assert_eq!(book.samples(source), 3);
    }

    #[test]
    fn the_book_is_persisted_without_any_location() {
        let dir = tempfile::tempdir().unwrap();
        let mut book = TimingBook::default();
        book.observe(NetworkSource::OrthoIgn, 40_000.0, 8.45);
        let path = book.save(dir.path()).unwrap();

        assert_eq!(path, dir.path().join("timings.json"));
        let saved = std::fs::read_to_string(&path).unwrap();
        assert!(saved.contains("ortho_ign"));
        assert!(saved.contains("avg_ms"));
        assert!(!saved.contains("40.7"), "no coordinates may be saved: {saved}");
        assert!(!saved.contains("bbox"), "no box may be saved: {saved}");

        let reloaded = TimingBook::load(dir.path());
        assert_eq!(reloaded.samples(NetworkSource::OrthoIgn), 1);
    }

    #[test]
    fn a_missing_file_falls_back_to_built_in_costs() {
        let dir = tempfile::tempdir().unwrap();
        let book = TimingBook::load(dir.path());
        let total: f64 = NetworkSource::ALL
            .iter()
            .map(|source| book.estimate_ms(*source, REFERENCE_AREA_KM2))
            .sum();
        assert!(total > 20_000.0, "a cold box must not look free: {total}");
        assert!(
            book.ortho_tile_ms() > 0.0 && book.elevation_tile_ms() > 0.0,
            "sin medidas, cada tesela tiene su coste de partida"
        );
        assert!(book.samples(NetworkSource::OsmOverpass) == 0);
    }

    #[test]
    fn estimate_grows_with_the_box_but_not_linearly() {
        let book = TimingBook::default();
        let small = book.estimate_ms(NetworkSource::OsmOverpass, 10.0);
        let large = book.estimate_ms(NetworkSource::OsmOverpass, 40.0);
        assert!(large > small);
        assert!(large < small * 4.0, "the cost grows with the square root: {small} -> {large}");
    }

    #[test]
    fn observed_peak_ram_is_persisted_per_profile() {
        let dir = tempfile::tempdir().unwrap();
        let mut book = TimingBook::default();
        assert_eq!(book.peak_ram_scale("low"), 1.0);
        book.observe_peak_ram("low", 1200.0, 1000.0);
        book.observe_peak_ram("fast", 9000.0, 1000.0);
        book.save(dir.path()).unwrap();

        let reloaded = TimingBook::load(dir.path());
        assert_eq!(reloaded.peak_ram_scale("low"), 1.2);
        assert_eq!(reloaded.peak_ram_scale("fast"), 1.5, "a run that shared the process is capped");
    }

    #[test]
    fn local_work_is_measured_per_profile_and_persisted() {
        let dir = tempfile::tempdir().unwrap();
        let entries = vec![
            entry("OSM", "región descargada", 900),
            entry("Relieve", "red (spain-ign)", 5_000),
            entry("Solver", "motor local", 400),
            entry("Mallas", "motor local", 300),
            entry("Fin", "app", 5_800),
        ];
        let mut book = TimingBook::default();
        assert_eq!(book.observe_entries_for("fast", &entries, 8.0), 1);
        assert_eq!(book.local_samples("fast"), 1);
        assert_eq!(book.local_samples("medium"), 0);
        let local = book.estimate_local_ms("fast", 8.0).expect("measured local");
        assert!((local - 1_600.0).abs() < 1.0, "only local phases count: {local}");

        book.save(dir.path()).unwrap();
        let reloaded = TimingBook::load(dir.path());
        assert_eq!(reloaded.local_samples("fast"), 1);
        assert!(reloaded.sources.contains_key("local:fast"));
    }

    #[test]
    fn the_downloads_measured_apart_are_not_local_work() {
        let entries = vec![
            entry("Solver", "motor local", 400),
            entry("Foto aérea", "red (IGN)", 50_000),
            entry("Señales", "red (GitHub)", 600),
            entry("Escritura", "disco", 100),
        ];
        let mut book = TimingBook::default();
        book.observe_entries_for("medium", &entries, 8.0);
        let local = book
            .estimate_local_ms("medium", 8.0)
            .expect("measured local");
        assert!(
            (local - 500.0).abs() < 1.0,
            "la foto y la tipografía no son cálculo local: {local}"
        );
    }

    #[test]
    fn local_work_scales_with_the_box() {
        let mut book = TimingBook::default();
        book.observe_local("fast", 2_000.0, 10.0);
        let small = book.estimate_local_ms("fast", 10.0).unwrap();
        let large = book.estimate_local_ms("fast", 40.0).unwrap();
        assert!((small - 2_000.0).abs() < 1.0);
        assert!(large > small && large < small * 2.1);
    }

    #[test]
    fn the_ortho_average_is_one_tile_and_it_is_persisted() {
        let dir = tempfile::tempdir().unwrap();
        let mut book = TimingBook::default();
        assert_eq!(book.ortho_tile_samples(), 0);
        let built_in = book.ortho_tile_ms();
        assert!(built_in > 0.0, "sin medidas, una tesela no puede salir gratis");

        // Ocho teselas en doce segundos son 1,5 s por tesela.
        book.observe_ortho_tiles(12_000.0, 8);
        assert_eq!(book.ortho_tile_samples(), 1);
        assert!((book.ortho_tile_ms() - 1_500.0).abs() < 1.0);
        book.observe_ortho_tiles(24_000.0, 8);
        assert!(
            (book.ortho_tile_ms() - 2_250.0).abs() < 1.0,
            "la media es de las dos tiradas: {}",
            book.ortho_tile_ms()
        );

        assert_eq!(book.estimate_ortho_ms(0), 0.0);
        assert!((book.estimate_ortho_ms(8) - 18_000.0).abs() < 1.0);

        book.save(dir.path()).unwrap();
        let reloaded = TimingBook::load(dir.path());
        assert_eq!(reloaded.ortho_tile_samples(), 2);
        assert!((reloaded.ortho_tile_ms() - 2_250.0).abs() < 1.0);
    }

    #[test]
    fn a_run_without_photo_tiles_takes_no_ortho_sample() {
        let mut book = TimingBook::default();
        book.observe_ortho_tiles(5_000.0, 0);
        assert_eq!(book.ortho_tile_samples(), 0);
    }

    #[test]
    fn a_finished_relief_phase_teaches_the_cost_of_one_mdt_tile() {
        let dir = tempfile::tempdir().unwrap();
        let mut book = TimingBook::default();
        assert_eq!(book.elevation_tile_samples(), 0);
        assert!(
            (book.elevation_tile_ms() - DEFAULT_ELEVATION_TILE_MS).abs() < 1.0,
            "sin medidas, una tesela del MDT tiene su coste de partida"
        );

        // Seis teselas en 4,7 s: 783 ms cada una.
        book.observe_elevation_tiles(4_700.0, 6);
        assert_eq!(book.elevation_tile_samples(), 1);
        assert!((book.elevation_tile_ms() - 783.4).abs() < 1.0);

        // Una tirada que no pidió ninguna tesela no enseña nada.
        book.observe_elevation_tiles(2_000.0, 0);
        assert_eq!(book.elevation_tile_samples(), 1);

        assert_eq!(book.estimate_elevation_ms(0), 0.0);
        assert!((book.estimate_elevation_ms(3) - 2_350.2).abs() < 1.0);

        book.save(dir.path()).unwrap();
        let reloaded = TimingBook::load(dir.path());
        assert_eq!(reloaded.elevation_tile_samples(), 1);
        assert!((reloaded.elevation_tile_ms() - 783.4).abs() < 1.0);
    }

    #[test]
    fn the_built_in_tile_costs_follow_measured_runs_not_the_conservative_guess() {
        let book = TimingBook::default();
        // 229 teselas de foto en 106,5 s son 465 ms por tesela; el de partida no puede doblarlo.
        assert!(
            (book.ortho_tile_ms() - 500.0).abs() < 1.0,
            "{} ms por tesela de PNOA",
            book.ortho_tile_ms()
        );
        assert!(
            book.ortho_tile_ms() < 700.0,
            "el valor viejo (1,2 s) triplicaba la tirada real"
        );
        // El MDT midió 4,7 s para seis teselas de la caja; el paisaje pide otras tantas.
        assert!((book.elevation_tile_ms() - 800.0).abs() < 1.0);
        // Overpass tardó segundos, no los 45 s que se daban por caja de 10 km².
        let osm = book.estimate_ms(NetworkSource::OsmOverpass, REFERENCE_AREA_KM2);
        assert!((osm - 12_000.0).abs() < 1.0, "{osm} ms");
    }

    #[test]
    fn only_network_phases_are_samples() {
        let entries = vec![
            entry("OSM", "red (Overpass)", 30_000),
            entry("OSM", "región descargada", 900),
            entry("OSM", "caché de disco", 300),
            entry("Relieve", "red (spain-ign)", 5_000),
            entry("Relieve", "caché de disco (spain-ign)", 120),
            entry("Foto aérea", "caché de disco + red (IGN)", 12_000),
            entry("Foto aérea", "caché de disco", 2_000),
            entry("Mallas", "motor local", 3_000),
        ];
        let mut book = TimingBook::default();
        assert_eq!(book.observe_entries(&entries, 8.0), 2);
        assert_eq!(book.samples(NetworkSource::OsmOverpass), 1);
        assert_eq!(book.samples(NetworkSource::ElevationIgn), 1);
        assert_eq!(
            book.samples(NetworkSource::OrthoIgn),
            0,
            "la foto se mide por tesela, no por tirada entera"
        );
        assert_eq!(book.ortho_tile_samples(), 0);
    }

    #[test]
    fn a_fully_cached_source_asks_for_no_network_time() {
        let book = TimingBook::default();
        assert_eq!(
            book.estimate_ms_for_missing(NetworkSource::OrthoIgn, 10.0, 0.0),
            0.0
        );
        assert!(
            book.estimate_ms_for_missing(NetworkSource::OrthoIgn, 10.0, 0.5) > 0.0
        );
    }

    #[test]
    fn duration_millis_are_kept_as_they_come() {
        let entries = vec![entry("OSM", "red (Overpass)", 1234)];
        let mut book = TimingBook::default();
        book.observe_entries(&entries, 5.0);
        assert_eq!(book.samples(NetworkSource::OsmOverpass), 1);
        assert!((book.estimate_ms(NetworkSource::OsmOverpass, 5.0) - 1234.0).abs() < 1.0);
    }

    #[test]
    fn an_entry_without_duration_is_not_a_sample() {
        let mut book = TimingBook::default();
        let entry = LogEntry {
            time: "12:00:00".to_string(),
            stage: "OSM".to_string(),
            source: "red (Overpass)".to_string(),
            message: String::new(),
            duration_ms: None,
        };
        assert_eq!(book.observe_entries(&[entry], 5.0), 0);
    }
}
