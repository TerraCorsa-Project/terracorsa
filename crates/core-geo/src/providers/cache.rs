// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Cross-platform persistent disk caching for quantized geospatial bounding boxes
//! (`OSM` vector JSON and `TCEL` binary elevation grids).

use std::collections::BTreeSet;
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};

use serde::{Deserialize, Serialize};

use crate::error::{GeoError, Result};
use crate::proj::LocalProjection;
use crate::providers::ortho_grid::OrthoGridTile;
use crate::types::{BoundingBox, ElevationGrid, GeoRaster};

const TCEL_MAGIC: &[u8; 4] = b"TCEL";
const TCEL_VERSION: u32 = 1;

/// Returns the persistent geospatial cache directory: `$TERRACORSA_CACHE_DIR` when set,
/// otherwise `<user cache dir>/terracorsa` (`%LOCALAPPDATA%\terracorsa\cache` on Windows),
/// falling back to `<temp_dir>/terracorsa_geo_cache` only when no user cache dir exists.
pub fn default_geo_cache_dir() -> PathBuf {
    cache_dir_for(std::env::var_os("TERRACORSA_CACHE_DIR"))
}

fn cache_dir_for(env_override: Option<OsString>) -> PathBuf {
    if let Some(dir) = env_override {
        if !dir.is_empty() {
            return PathBuf::from(dir);
        }
    }
    let Some(base) = dirs::cache_dir() else {
        return std::env::temp_dir().join("terracorsa_geo_cache");
    };
    let dir = base.join("terracorsa");
    if cfg!(windows) {
        dir.join("cache")
    } else {
        dir
    }
}

/// Quantizes a bounding box's `(min_lat, min_lon, max_lat, max_lon)` to `1e-4` degree steps (~10 m)
/// so repeat preview and export passes share the same cache entry.
pub fn quantize_bbox(bbox: &BoundingBox) -> (i64, i64, i64, i64) {
    let q = |v: f64| (v * 10_000.0).round() as i64;
    (
        q(bbox.min_lat),
        q(bbox.min_lon),
        q(bbox.max_lat),
        q(bbox.max_lon),
    )
}

/// Formats a quantized bounding box tag `"{s}_{w}_{n}_{e}"`.
pub fn quantized_bbox_tag(bbox: &BoundingBox) -> String {
    let (s, w, n, e) = quantize_bbox(bbox);
    format!("{s}_{w}_{n}_{e}")
}

/// Result wrapper reporting whether data came from local disk cache or live network.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FetchOutcome<T> {
    pub data: T,
    pub cache_hit: bool,
    pub source: String,
    /// How a tiled download went; `None` for sources that are one request.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tiles: Option<TileTally>,
}

/// What a tiled download (the IGN MDT, cut into lattice tiles) cost and where each tile came from.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct TileTally {
    /// Tiles the box needed.
    pub total: u32,
    /// Tiles served from the disk cache.
    pub cached: u32,
    /// Extra tries that were needed across all tiles (a tile that succeeds at the third try adds two).
    pub retries: u32,
    /// Largest disagreement, in meters, between neighbouring tiles on their shared cells.
    pub seam_max_m: f64,
    /// Share of the box, from 0 to 1, the provider had no ground for and the worldwide relief filled.
    pub filled_share: f64,
}

/// Windows- and Unix-safe atomic file write (write temp file, then replace destination).
pub(crate) fn write_file_atomic(dir: &Path, target: &Path, bytes: &[u8]) -> Result<()> {
    fs::create_dir_all(dir)?;
    let pid = std::process::id();
    let tmp = dir.join(format!(
        "{}.{}.tmp",
        target
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("cache"),
        pid
    ));
    fs::write(&tmp, bytes)?;
    // Windows `fs::rename` fails if the target file already exists.
    if target.exists() {
        let _ = fs::remove_file(target);
    }
    if fs::rename(&tmp, target).is_err() {
        fs::write(target, bytes)?;
        let _ = fs::remove_file(&tmp);
    }
    Ok(())
}

/// Persistent disk cache for elevation grids stored in compact binary `TCEL` format.
#[derive(Debug, Clone)]
pub struct ElevationDiskCache {
    dir: PathBuf,
    max_age: Option<Duration>,
}

impl Default for ElevationDiskCache {
    fn default() -> Self {
        Self::new(default_geo_cache_dir(), None)
    }
}

impl ElevationDiskCache {
    pub fn new(dir: impl Into<PathBuf>, max_age: Option<Duration>) -> Self {
        Self {
            dir: dir.into(),
            max_age,
        }
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn cache_key(provider_id: &str, dataset_tag: &str, bbox: &BoundingBox) -> String {
        let clean_p: String = provider_id
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect();
        let clean_d: String = dataset_tag
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect();
        format!("elev_{clean_p}_{clean_d}_{}", quantized_bbox_tag(bbox))
    }

    pub fn path_for(&self, key: &str) -> PathBuf {
        self.dir.join(format!("{key}.tcel"))
    }

    /// Loads a cached elevation grid and projects it into `proj`.
    pub fn get(&self, key: &str, proj: &LocalProjection) -> Option<ElevationGrid> {
        let path = self.path_for(key);
        let meta = fs::metadata(&path).ok()?;
        if let Some(ttl) = self.max_age {
            if let Ok(modified) = meta.modified() {
                if let Ok(age) = SystemTime::now().duration_since(modified) {
                    if age > ttl {
                        return None;
                    }
                }
            }
        }
        let bytes = fs::read(&path).ok()?;
        decode_tcel(&bytes, proj).ok()
    }

    /// Persists an [`ElevationGrid`] in binary `TCEL` format using geographic bounds recovered via `proj`.
    pub fn put(&self, key: &str, grid: &ElevationGrid, proj: &LocalProjection) -> Result<()> {
        let encoded = encode_tcel(grid, proj)?;
        let target = self.path_for(key);
        write_file_atomic(&self.dir, &target, &encoded)
    }

    /// Loads a cached [`GeoRaster`] with the geographic georeferencing it was saved with. Unlike
    /// [`Self::get`], nothing is projected on the way in or out: a tile read from disk has the same
    /// lattice as the same tile just fetched, down to the last bit of its coordinates.
    pub fn get_raster(&self, key: &str) -> Option<GeoRaster> {
        let path = self.path_for(key);
        let meta = fs::metadata(&path).ok()?;
        if let Some(ttl) = self.max_age {
            if let Ok(modified) = meta.modified() {
                if let Ok(age) = SystemTime::now().duration_since(modified) {
                    if age > ttl {
                        return None;
                    }
                }
            }
        }
        let bytes = fs::read(&path).ok()?;
        decode_geo_raster(&bytes).ok()
    }

    /// Persists a [`GeoRaster`] in the same `TCEL` container as [`Self::put`], with its geographic
    /// georeferencing written as the outer edges of its cells.
    pub fn put_raster(&self, key: &str, raster: &GeoRaster) -> Result<()> {
        let encoded = encode_geo_raster(raster)?;
        let target = self.path_for(key);
        write_file_atomic(&self.dir, &target, &encoded)
    }
}

/// Writes the `TCEL` header both formats share: size, the outer edges of the cells
/// (`[west, south, east, north]`), the no-data value and the samples.
fn tcel_bytes(
    width: usize,
    height: usize,
    bounds: [f64; 4],
    elevations: &[f32],
    no_data: Option<f32>,
) -> Vec<u8> {
    let [west, south, east, north] = bounds;
    let header_len = 4 + 4 + 4 + 4 + 32 + 1 + 4;
    let mut buf = Vec::with_capacity(header_len + elevations.len() * 4);
    buf.extend_from_slice(TCEL_MAGIC);
    buf.extend_from_slice(&TCEL_VERSION.to_le_bytes());
    buf.extend_from_slice(&(width as u32).to_le_bytes());
    buf.extend_from_slice(&(height as u32).to_le_bytes());
    buf.extend_from_slice(&west.to_le_bytes());
    buf.extend_from_slice(&south.to_le_bytes());
    buf.extend_from_slice(&east.to_le_bytes());
    buf.extend_from_slice(&north.to_le_bytes());
    match no_data {
        Some(nd) => {
            buf.push(1);
            buf.extend_from_slice(&nd.to_le_bytes());
        }
        None => {
            buf.push(0);
            buf.extend_from_slice(&0.0f32.to_le_bytes());
        }
    }
    for &v in elevations {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    buf
}

/// The parts of a `TCEL` header, decoded.
struct TcelHeader {
    width: usize,
    height: usize,
    west: f64,
    south: f64,
    east: f64,
    north: f64,
    no_data: Option<f32>,
    elevations: Vec<f32>,
}

fn read_tcel(bytes: &[u8]) -> Result<TcelHeader> {
    let header_len = 53;
    if bytes.len() < header_len || &bytes[0..4] != TCEL_MAGIC {
        return Err(GeoError::ParseError("invalid TCEL cache header".into()));
    }
    let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    if version != TCEL_VERSION {
        return Err(GeoError::ParseError(format!(
            "unsupported TCEL version {version}"
        )));
    }
    let width = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
    let height = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
    let west = f64::from_le_bytes(bytes[16..24].try_into().unwrap());
    let south = f64::from_le_bytes(bytes[24..32].try_into().unwrap());
    let east = f64::from_le_bytes(bytes[32..40].try_into().unwrap());
    let north = f64::from_le_bytes(bytes[40..48].try_into().unwrap());
    let has_nodata = bytes[48] != 0;
    let nodata_val = f32::from_le_bytes(bytes[49..53].try_into().unwrap());
    let no_data = if has_nodata { Some(nodata_val) } else { None };

    let expected = width
        .checked_mul(height)
        .and_then(|n| n.checked_mul(4))
        .ok_or_else(|| GeoError::ParseError("TCEL grid dimensions overflow".into()))?;
    if bytes.len() != header_len + expected {
        return Err(GeoError::ParseError("truncated TCEL payload".into()));
    }

    let mut elevations = Vec::with_capacity(width * height);
    for &chunk in bytes[header_len..].as_chunks::<4>().0 {
        elevations.push(f32::from_le_bytes(chunk));
    }
    Ok(TcelHeader {
        width,
        height,
        west,
        south,
        east,
        north,
        no_data,
        elevations,
    })
}

fn encode_geo_raster(raster: &GeoRaster) -> Result<Vec<u8>> {
    let [south, west, north, east] = raster.cell_bounds_degrees();
    Ok(tcel_bytes(
        raster.width,
        raster.height,
        [west, south, east, north],
        &raster.elevations,
        raster.no_data_value,
    ))
}

fn decode_geo_raster(bytes: &[u8]) -> Result<GeoRaster> {
    let h = read_tcel(bytes)?;
    let width = h.width.max(1);
    let height = h.height.max(1);
    let d_lon = (h.east - h.west) / width as f64;
    let d_lat = (h.north - h.south) / height as f64;
    GeoRaster::new(
        h.west + 0.5 * d_lon,
        h.north - 0.5 * d_lat,
        d_lon,
        d_lat,
        h.width,
        h.height,
        h.elevations,
        h.no_data,
    )
}

fn encode_tcel(grid: &ElevationGrid, proj: &LocalProjection) -> Result<Vec<u8>> {
    let bounds = grid.bounds_local();
    let (north_lat, west_lon) = proj.unproject(bounds[0], bounds[1]);
    let (south_lat, east_lon) = proj.unproject(bounds[2], bounds[3]);
    Ok(tcel_bytes(
        grid.width,
        grid.height,
        [west_lon, south_lat, east_lon, north_lat],
        &grid.elevations,
        grid.no_data_value,
    ))
}

fn decode_tcel(bytes: &[u8], proj: &LocalProjection) -> Result<ElevationGrid> {
    let h = read_tcel(bytes)?;
    let [ox, oz] = proj.project(h.north, h.west);
    let [ex, sz] = proj.project(h.south, h.east);
    let dx = ((ex - ox).abs() / (h.width.saturating_sub(1).max(1)) as f64).max(0.01);
    let dz = ((sz - oz).abs() / (h.height.saturating_sub(1).max(1)) as f64).max(0.01);
    ElevationGrid::new(h.width, h.height, ox, oz, dx, dz, h.elevations, h.no_data)
}

/// Detects whether `bytes` begins with valid JPEG (`FF D8 FF`) or PNG (`89 50 4E 47`) magic bytes.
pub fn detect_image_extension(bytes: &[u8]) -> Option<&'static str> {
    if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        Some("jpg")
    } else if bytes.starts_with(&[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]) {
        Some("png")
    } else {
        None
    }
}

/// Suffix of the note written next to a tile whose image is on disk at a lower resolution than the
/// one the build asked for. It never collides with the `jpg`/`png` names of the image itself.
const ORTHO_DEGRADED_SUFFIX: &str = "lowq";

/// Note next to a cached tile that says the image is coarser than the size it was asked at.
///
/// Without it a blurred copy saved after one failed request would be served from the disk on every
/// later build, and the ground beside the road would stay blurry forever. With it an online build
/// knows which tiles are worth asking for again at the size it wanted, and an offline one knows
/// which ones it is serving blurred.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DegradedCopy {
    /// Side, in pixels, the build asked for.
    pub requested_side: u32,
    /// Side, in pixels, of the image that is actually on disk.
    pub stored_side: u32,
}

impl DegradedCopy {
    /// True when the image on disk really is coarser than the one that was asked for.
    pub fn is_degraded(&self) -> bool {
        self.stored_side < self.requested_side
    }
}

/// Ledger of the tiles whose blurred copy one build already asked the service for again.
///
/// A build walks the global grid more than once (the corridor's cells and then the landscape
/// rings). Sharing one ledger between those passes bounds the retries to a single request per
/// tile per build, so a tile that keeps failing and keeps being needed does not cost one request
/// per pass, and the count the journal prints is of the build, not of one of its passes.
#[derive(Debug, Clone, Default)]
pub struct DegradedRetryLedger {
    asked: Arc<Mutex<BTreeSet<OrthoGridTile>>>,
}

impl DegradedRetryLedger {
    pub fn new() -> Self {
        Self::default()
    }

    /// Marks `tile` as asked for again in this build; `false` when it had already been asked, so
    /// the caller serves the blurred copy it has.
    pub fn claim(&self, tile: OrthoGridTile) -> bool {
        self.asked
            .lock()
            .map(|mut asked| asked.insert(tile))
            .unwrap_or(false)
    }
}

/// Persistent disk cache for satellite/aerial orthophoto tiles (JPEG / PNG),
/// keyed by quantized bounding box (`1e-4` deg) and pixel resolution.
#[derive(Debug, Clone)]
pub struct OrthoDiskCache {
    dir: PathBuf,
    max_age: Option<Duration>,
}

impl Default for OrthoDiskCache {
    fn default() -> Self {
        Self::new(default_geo_cache_dir(), None)
    }
}

impl OrthoDiskCache {
    pub fn new(dir: impl Into<PathBuf>, max_age: Option<Duration>) -> Self {
        Self {
            dir: dir.into(),
            max_age,
        }
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn cache_key(bbox: &BoundingBox, width: u32, height: u32) -> String {
        format!("ortho_{width}x{height}_{}", quantized_bbox_tag(bbox))
    }

    /// Cache key for mosaic tiles: keeps the bbox to `1e-6` deg (~0.1 m) so a tile cached for one
    /// build is only reused when it sits exactly where the new grid needs it (no seams).
    pub fn aligned_cache_key(bbox: &BoundingBox, width: u32, height: u32) -> String {
        format!(
            "ortho_{width}x{height}_{:.6}_{:.6}_{:.6}_{:.6}",
            bbox.min_lat, bbox.min_lon, bbox.max_lat, bbox.max_lon
        )
    }

    pub fn path_for(&self, key: &str, ext: &str) -> PathBuf {
        self.dir.join(format!("{key}.{ext}"))
    }

    /// Reads a cached JPEG or PNG orthophoto if present, valid, and within `max_age`.
    pub fn get(&self, key: &str) -> Option<(Vec<u8>, PathBuf)> {
        for ext in ["jpg", "png"] {
            let path = self.path_for(key, ext);
            let Ok(meta) = fs::metadata(&path) else {
                continue;
            };
            if let Some(ttl) = self.max_age {
                if let Ok(modified) = meta.modified() {
                    if let Ok(age) = SystemTime::now().duration_since(modified) {
                        if age > ttl {
                            continue;
                        }
                    }
                }
            }
            if let Ok(bytes) = fs::read(&path) {
                if detect_image_extension(&bytes).is_some() {
                    return Some((bytes, path));
                }
            }
        }
        None
    }

    /// Persists raw orthophoto bytes after validating JPEG/PNG magic bytes.
    pub fn put(&self, key: &str, bytes: &[u8]) -> Result<PathBuf> {
        let ext = detect_image_extension(bytes).ok_or_else(|| {
            GeoError::ParseError(
                "refusing to cache non-image orthophoto response (invalid JPEG/PNG magic)".into(),
            )
        })?;
        let target = self.path_for(key, ext);
        write_file_atomic(&self.dir, &target, bytes)?;
        Ok(target)
    }

    /// Path of the note that marks `key` as stored coarser than it was asked for.
    pub fn degraded_path(&self, key: &str) -> PathBuf {
        self.dir.join(format!("{key}.{ORTHO_DEGRADED_SUFFIX}"))
    }

    /// True when the cache holds an image for `key`, without looking at its age or decoding it.
    pub fn has(&self, key: &str) -> bool {
        ["jpg", "png"]
            .iter()
            .any(|ext| self.path_for(key, ext).is_file())
    }

    /// Notes that `key` holds an image at `stored_side` pixels when `requested_side` was asked for.
    ///
    /// The note is what keeps a blurred copy from being served forever: it is the difference
    /// between "this tile is on disk" and "this tile is on disk, but not at the size the build
    /// needed".
    pub fn mark_degraded(&self, key: &str, requested_side: u32, stored_side: u32) -> Result<()> {
        let note = format!(
            "requested={}\nstored={}\n",
            requested_side.max(1),
            stored_side.max(1)
        );
        write_file_atomic(&self.dir, &self.degraded_path(key), note.as_bytes())
    }

    /// The note of `key`, when its image was stored coarser than the size it was asked at.
    pub fn degraded(&self, key: &str) -> Option<DegradedCopy> {
        let note = fs::read_to_string(self.degraded_path(key)).ok()?;
        let mut requested_side = 0_u32;
        let mut stored_side = 0_u32;
        for line in note.lines() {
            if let Some(value) = line.strip_prefix("requested=") {
                requested_side = value.trim().parse().ok()?;
            } else if let Some(value) = line.strip_prefix("stored=") {
                stored_side = value.trim().parse().ok()?;
            }
        }
        (requested_side > 0 && stored_side > 0).then_some(DegradedCopy {
            requested_side,
            stored_side,
        })
    }

    /// Forgets the note of `key`, which a full-size copy makes obsolete.
    pub fn clear_degraded(&self, key: &str) {
        let _ = fs::remove_file(self.degraded_path(key));
    }

    /// Drops the image of `key` and its note: what a tile saved as its coarse copy is worth once
    /// the full-size image has arrived.
    pub fn discard(&self, key: &str) {
        for ext in ["jpg", "png"] {
            let _ = fs::remove_file(self.path_for(key, ext));
        }
        self.clear_degraded(key);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Last component of the default cache dir: `%LOCALAPPDATA%\terracorsa\cache` on Windows,
    /// `<user cache dir>/terracorsa` elsewhere.
    fn default_suffix() -> &'static Path {
        if cfg!(windows) {
            Path::new("terracorsa/cache")
        } else {
            Path::new("terracorsa")
        }
    }

    #[test]
    fn cache_dir_lives_in_user_cache_not_temp_dir() {
        let dir = cache_dir_for(None);
        assert!(dir.ends_with(default_suffix()), "unexpected cache dir {dir:?}");
        if let Some(base) = dirs::cache_dir() {
            assert!(
                dir.starts_with(&base),
                "cache dir {dir:?} should live under {base:?}"
            );
            assert_ne!(dir, std::env::temp_dir().join("terracorsa_geo_cache"));
        }
    }

    #[test]
    fn cache_dir_honors_env_override_and_ignores_empty_value() {
        assert_eq!(
            cache_dir_for(Some(OsString::from("/var/tmp/tc-custom-cache"))),
            PathBuf::from("/var/tmp/tc-custom-cache")
        );
        assert!(cache_dir_for(Some(OsString::new())).ends_with(default_suffix()));
    }

    /// A tiny PNG, enough for the cache to recognise it as an image.
    fn png_bytes() -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, 4, 4);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().unwrap();
            writer.write_image_data(&[9_u8; 4 * 4 * 3]).unwrap();
        }
        out
    }

    #[test]
    fn a_tile_saved_coarser_than_it_was_asked_for_keeps_a_note_saying_so() {
        let dir = tempfile::tempdir().unwrap();
        let cache = OrthoDiskCache::new(dir.path(), None);
        let key = "ortho_pnoa_g16_1_2_256";
        cache.put(key, &png_bytes()).unwrap();

        assert_eq!(
            cache.degraded(key),
            None,
            "sin nota, la copia pasa por buena"
        );
        cache.mark_degraded(key, 1024, 256).unwrap();
        let note = cache.degraded(key).expect("la nota tiene que leerse");
        assert_eq!(
            note,
            DegradedCopy {
                requested_side: 1024,
                stored_side: 256
            }
        );
        assert!(note.is_degraded(), "256 px no es lo que se pidió");
        // La nota no estorba a la imagen: la copia sigue leyéndose entera.
        assert_eq!(cache.get(key).map(|(bytes, _)| bytes), Some(png_bytes()));

        // Y al llegar la buena, la nota y la copia pequeña desaparecen.
        cache.discard(key);
        assert_eq!(cache.degraded(key), None);
        assert!(!cache.has(key), "la copia pequeña sobra con la buena");
    }
}
