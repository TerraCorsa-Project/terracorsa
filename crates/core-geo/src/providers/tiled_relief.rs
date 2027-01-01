// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Relief of a national service read tile by tile on a fixed lattice, for the capabilities whose
//! manifest says `tiled = true`.
//!
//! A tile is the same piece of ground whatever box asked for it, so it is cached once and shared
//! by every stage around it. Where the service has no ground (the sea, the far side of a
//! frontier) the worldwide relief fills in, moved up or down to meet the national one at its edge.

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde_json::Value;

use crate::crs::{british_square_5km, NativeCrs};
use crate::error::{GeoError, Result};
use crate::proj::LocalProjection;
use crate::providers::cache::{ElevationDiskCache, FetchOutcome, TileTally};
use crate::providers::cog::{CogFile, RangeReader};
use crate::providers::europe_global::{GeoProvider, GlobalFallbackProvider};
use crate::providers::http::{HttpMethod, HttpResponse, HttpTransport};
use crate::providers::manifest::{CapabilitySpec, ProtocolKind};
use crate::providers::scheduler::HostScheduler;
use crate::providers::spain::{decode_geotiff, DecodedTiff};
use crate::types::{BoundingBox, ElevationGrid, GeoRaster};

/// Zoom of the lattice of the services asked by coordinates: about 3 km of ground per tile in
/// central Europe, a few hundred samples a side.
const SERVICE_ZOOM: u8 = 13;
/// Samples asked past each edge, so neighbouring tiles overlap instead of leaving a seam.
const SERVICE_MARGIN_CELLS: f64 = 2.0;
/// Side of the blocks a cloud-optimised file is read in when the manifest does not say.
const COG_BLOCK_M: f64 = 4000.0;
/// Below this share of the box with national relief, the box belongs to the next source.
const MIN_COVERED_SHARE: f64 = 0.25;
/// Without worldwide relief to fill the holes, how much of the box may be guessed.
const MAX_GUESSED_SHARE: f64 = 0.02;
/// How fast the step between both reliefs fades away from the edge of the national one.
const FILL_BLEND_M: f64 = 400.0;
/// Longest side of the grid handed over; a bigger box gets wider cells, never less ground.
const MAX_GRID_SIDE: f64 = 6000.0;
const HOLE: f32 = -9999.0;

/// One tile of the lattice: its cache name and its box, in degrees for a service asked by
/// coordinates and in metres of the native grid for files.
#[derive(Debug, Clone, PartialEq)]
struct Tile {
    key: String,
    south: f64,
    west: f64,
    north: f64,
    east: f64,
}

/// Everything needed to read one tiled capability.
pub(crate) struct TiledRelief<'a> {
    pub provider_id: &'a str,
    pub provider_name: &'a str,
    pub cache_tag: &'a str,
    pub cap: &'a CapabilitySpec,
    pub transport: &'a Arc<dyn HttpTransport>,
    pub cache: Option<&'a ElevationDiskCache>,
    pub scheduler: &'a Arc<HostScheduler>,
    /// Headers of the cloud-optimised files already opened by this provider.
    pub cogs: &'a Mutex<HashMap<String, Arc<CogFile>>>,
}

impl TiledRelief<'_> {
    pub fn fetch(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let step_m = target_resolution_m.max(self.cap.resolution_m).max(1.0);
        let crs = self.native_crs()?;
        let tiles = match crs {
            None => service_tiles(bbox),
            Some(crs) => native_tiles(bbox, crs, self.tile_size_m()),
        };
        let retries = AtomicU32::new(0);
        let rasters = self.fetch_all(&tiles, step_m, &retries)?;
        let cached = rasters.iter().filter(|(_, cached)| *cached).count() as u32;
        let rasters: Vec<GeoRaster> = rasters.into_iter().map(|(raster, _)| raster).collect();

        let mut grid = compose(&rasters, crs, bbox, proj, step_m)?;
        let filled_share = self.fill_holes(&mut grid, bbox, proj)?;
        Ok(FetchOutcome {
            data: grid,
            cache_hit: cached == tiles.len() as u32,
            source: self.cap.url.clone(),
            tiles: Some(TileTally {
                total: tiles.len() as u32,
                cached,
                retries: retries.into_inner(),
                seam_max_m: 0.0,
                filled_share,
            }),
        })
    }

    fn native_crs(&self) -> Result<Option<NativeCrs>> {
        match self.cap.native_epsg {
            None => Ok(None),
            Some(code) => NativeCrs::from_epsg(code).map(Some).ok_or_else(|| {
                GeoError::ParseError(format!("{}: unsupported EPSG:{code}", self.provider_id))
            }),
        }
    }

    fn tile_size_m(&self) -> f64 {
        self.cap.tile_size_m.unwrap_or(COG_BLOCK_M)
    }

    /// Every tile with whether it came from the disk, in the order of the lattice.
    fn fetch_all(
        &self,
        tiles: &[Tile],
        step_m: f64,
        retries: &AtomicU32,
    ) -> Result<Vec<(GeoRaster, bool)>> {
        let slots: Mutex<Vec<Option<Result<(GeoRaster, bool)>>>> =
            Mutex::new(tiles.iter().map(|_| None).collect());
        let next = AtomicUsize::new(0);
        let failed = AtomicUsize::new(0);
        // A file to unpack is big: one at a time, whatever the service allows.
        let workers = match self.cap.protocol {
            ProtocolKind::Download => 1,
            _ => self.cap.concurrency.unwrap_or(2).max(1) as usize,
        };
        std::thread::scope(|scope| {
            for _ in 0..workers.min(tiles.len()) {
                scope.spawn(|| loop {
                    let index = next.fetch_add(1, Ordering::SeqCst);
                    // One tile lost is the box lost: the rest is not asked for.
                    if index >= tiles.len() || failed.load(Ordering::SeqCst) > 0 {
                        break;
                    }
                    let result = self.tile(&tiles[index], step_m, retries);
                    if result.is_err() {
                        failed.fetch_add(1, Ordering::SeqCst);
                    }
                    if let Ok(mut slots) = slots.lock() {
                        slots[index] = Some(result);
                    }
                });
            }
        });
        let slots = slots.into_inner().unwrap_or_default();
        let mut out = Vec::with_capacity(slots.len());
        let mut complete = true;
        for slot in slots {
            match slot {
                Some(result) => out.push(result?),
                None => complete = false,
            }
        }
        if !complete {
            return Err(GeoError::InvalidGrid(format!(
                "{}: relief tiles missing",
                self.provider_name
            )));
        }
        Ok(out)
    }

    fn tile(&self, tile: &Tile, step_m: f64, retries: &AtomicU32) -> Result<(GeoRaster, bool)> {
        let key = format!(
            "{}_t1_{:.0}cm_{}",
            self.cache_tag,
            step_m * 100.0,
            tile.key
        );
        if let Some(raster) = self.cache.and_then(|cache| cache.get_raster(&key)) {
            return Ok((raster, true));
        }
        let mut raster = match self.cap.protocol {
            ProtocolKind::Wcs | ProtocolKind::Arcgis => {
                let url = self.service_url(tile, step_m);
                let resp = self.get(&url, &[], retries)?;
                if !is_tiff(&resp.body) {
                    return Err(GeoError::ParseError(format!(
                        "{}: the service did not answer a GeoTIFF: {}",
                        self.provider_name,
                        String::from_utf8_lossy(&resp.body[..resp.body.len().min(200)])
                    )));
                }
                tiff_raster(decode_geotiff(&resp.body)?)?
            }
            ProtocolKind::Download => match self.download(tile)? {
                Some(raster) => reduce(raster, step_m)?,
                None => empty_raster(tile)?,
            },
            ProtocolKind::Cog => {
                let file = file_of(tile, self.cap.file_size_m);
                let urls: Vec<String> = fill_template(&self.cap.url, &file).into_iter().collect();
                self.read_cogs(&urls, tile, step_m, retries)?
            }
            ProtocolKind::Stac => {
                let urls = self.stac_assets(tile, retries)?;
                self.read_cogs(&urls, tile, step_m, retries)?
            }
            other => {
                return Err(GeoError::UnsupportedRegion(format!(
                    "tiled elevation is not implemented for {other:?}"
                )))
            }
        };
        mark_holes(&mut raster, self.cap.empty_value);
        if let Some(cache) = self.cache {
            let _ = cache.put_raster(&key, &raster);
        }
        Ok((raster, false))
    }

    fn get(
        &self,
        url: &str,
        headers: &[(&str, &str)],
        retries: &AtomicU32,
    ) -> Result<HttpResponse> {
        let (resp, attempts) = self.scheduler.request_with_retries(
            url,
            self.cap.max_attempts,
            &|| {
                self.transport
                    .request(HttpMethod::Get, url, None, headers)
            },
        )?;
        retries.fetch_add(attempts.saturating_sub(1), Ordering::Relaxed);
        if (200..300).contains(&resp.status) {
            Ok(resp)
        } else {
            Err(http_error(url, resp.status, &resp.body))
        }
    }

    /// The request of one tile, in degrees unless the manifest names a native grid. The WCS is then
    /// asked in its 1.0.0 form, which most servers still speak: the later ones name the axes each
    /// in its own way.
    fn service_url(&self, tile: &Tile, step_m: f64) -> String {
        let base = self.cap.url.trim_end_matches('?');
        if self.cap.native_epsg.is_some() {
            // Servers that only speak 2.0.1 and only cut on their own grid, named `E` and `N`.
            let margin = SERVICE_MARGIN_CELLS * step_m;
            return format!(
                "{base}?SERVICE=WCS&VERSION=2.0.1&REQUEST=GetCoverage&COVERAGEID={}&SUBSET=E({:.0},{:.0})&SUBSET=N({:.0},{:.0})&SCALEFACTOR={:.4}&FORMAT={}",
                urlencoding::encode(self.cap.coverage_id.as_deref().unwrap_or("")),
                tile.west - margin,
                tile.east + margin,
                tile.south - margin,
                tile.north + margin,
                (self.cap.resolution_m / step_m).min(1.0),
                urlencoding::encode(self.cap.format.as_deref().unwrap_or("image/tiff")),
            );
        }
        let mid = (tile.south + tile.north) / 2.0;
        let (m_lat, m_lon) = LocalProjection::meters_per_degree(mid);
        let bbox = |margin_lat: f64, margin_lon: f64| {
            (
                tile.west - margin_lon,
                tile.south - margin_lat,
                tile.east + margin_lon,
                tile.north + margin_lat,
            )
        };
        let margin = SERVICE_MARGIN_CELLS * step_m;
        let max = self.cap.max_size.unwrap_or([2048, 2048]);
        let side = |span: f64, cell: f64, max: u32| ((span / cell).round() as u32).clamp(8, max);
        if self.cap.protocol == ProtocolKind::Arcgis {
            // The image server only cuts square cells, in degrees here: the finer of both axes.
            let cell = step_m / m_lat;
            let (w, s, e, n) = bbox(margin / m_lat, margin / m_lon);
            return format!(
                "{base}/exportImage?bbox={w:.7},{s:.7},{e:.7},{n:.7}&bboxSR=4326&imageSR=4326&size={},{}&format=tiff&pixelType=F32&interpolation=RSP_BilinearInterpolation&f=image",
                side(e - w, cell, max[0]),
                side(n - s, cell, max[1]),
            );
        }
        let (w, s, e, n) = bbox(margin / m_lat, margin / m_lon);
        format!(
            "{base}?SERVICE=WCS&VERSION=1.0.0&REQUEST=GetCoverage&COVERAGE={}&CRS=EPSG:4326&RESPONSE_CRS=EPSG:4326&BBOX={w:.7},{s:.7},{e:.7},{n:.7}&WIDTH={}&HEIGHT={}&FORMAT={}",
            urlencoding::encode(self.cap.coverage_id.as_deref().unwrap_or("")),
            side((e - w) * m_lon, step_m, max[0]),
            side((n - s) * m_lat, step_m, max[1]),
            urlencoding::encode(self.cap.format.as_deref().unwrap_or("image/tiff")),
        )
    }

    /// One file of the lattice, plain or zipped; `None` where the service has no such file.
    fn download(&self, tile: &Tile) -> Result<Option<GeoRaster>> {
        let Some(url) = fill_template(&self.cap.url, tile) else {
            return Ok(None);
        };
        let name = url.rsplit('/').next().unwrap_or("tile").replace(['?', ':', '&'], "_");
        let dir = self
            .cache
            .map_or_else(std::env::temp_dir, |cache| cache.dir().to_path_buf());
        let dest = dir.join(format!("{}_{name}.{}.part", self.cache_tag, std::process::id()));
        let attempts = self.cap.max_attempts.unwrap_or(3).max(1);
        let mut attempt = 0;
        let bytes = loop {
            attempt += 1;
            let result = {
                let _permit = self.scheduler.acquire(&url);
                self.transport.download_to_file(&url, &dest, 0, &|_, _| {})
            };
            let body = std::fs::read(&dest).unwrap_or_default();
            let _ = std::fs::remove_file(&dest);
            match result {
                Ok(file) if (200..300).contains(&file.status) => break body,
                Ok(file) if file.status == 404 => return Ok(None),
                Ok(file) if attempt >= attempts || (400..500).contains(&file.status) => {
                    return Err(http_error(&url, file.status, &body))
                }
                Err(e) if attempt >= attempts => return Err(e),
                _ => self.scheduler.pause(Duration::from_secs(2 * u64::from(attempt))),
            }
        };
        let tiff = if bytes.starts_with(b"PK") {
            unzip_tiff(&bytes)?
        } else {
            bytes
        };
        tiff_raster(decode_geotiff(&tiff)?).map(Some)
    }

    /// Files of a STAC collection that touch a block, newest first.
    fn stac_assets(&self, tile: &Tile, retries: &AtomicU32) -> Result<Vec<String>> {
        let crs = self.native_crs()?.ok_or_else(|| {
            GeoError::ParseError(format!("{}: STAC needs native_epsg", self.provider_id))
        })?;
        let (s, w, n, e) = degrees_of(tile, crs);
        let base = self.cap.url.trim_end_matches('/');
        let url = format!("{base}/items?bbox={w:.6},{s:.6},{e:.6},{n:.6}&limit=100");
        let resp = self.get(&url, &[], retries)?;
        let json: Value = serde_json::from_slice(&resp.body)
            .map_err(|e| GeoError::ParseError(format!("invalid STAC JSON: {e}")))?;
        let pattern = self.cap.asset_pattern.as_deref().unwrap_or(".tif");
        let mut found: Vec<(String, String)> = Vec::new();
        for item in json["features"].as_array().into_iter().flatten() {
            let date = item["properties"]["datetime"].as_str().unwrap_or("");
            for asset in item["assets"].as_object().into_iter().flat_map(|a| a.values()) {
                if let Some(href) = asset["href"].as_str().filter(|h| h.ends_with(pattern)) {
                    found.push((date.to_string(), href.to_string()));
                }
            }
        }
        found.sort_by(|a, b| b.cmp(a));
        Ok(found.into_iter().map(|(_, href)| href).collect())
    }

    /// Reads a block out of the files that hold it, the first one with ground winning.
    fn read_cogs(
        &self,
        urls: &[String],
        tile: &Tile,
        step_m: f64,
        retries: &AtomicU32,
    ) -> Result<GeoRaster> {
        let mut windows: Vec<GeoRaster> = Vec::new();
        for url in urls {
            let read = |start: u64, len: u64| -> Result<Vec<u8>> {
                let range = format!("bytes={start}-{}", start + len - 1);
                let resp = self.get(url, &[("Range", range.as_str())], retries)?;
                // A server that ignores the range answers the file from its first byte.
                if resp.status != 206 && start > 0 {
                    return Err(GeoError::ParseError(format!("{url}: byte ranges not served")));
                }
                Ok(resp.body)
            };
            let reader: &RangeReader = &read;
            let known = self.cogs.lock().ok().and_then(|cogs| cogs.get(url).cloned());
            let cog = match known {
                Some(cog) => cog,
                None => {
                    let cog = match CogFile::open(reader) {
                        Ok(cog) => Arc::new(cog),
                        // The lattice reaches past the files there are.
                        Err(GeoError::HttpError { status: Some(404), .. }) => continue,
                        Err(e) => return Err(e),
                    };
                    if let Ok(mut cogs) = self.cogs.lock() {
                        cogs.insert(url.clone(), Arc::clone(&cog));
                    }
                    cog
                }
            };
            let window =
                cog.read_window([tile.west, tile.south, tile.east, tile.north], step_m, reader)?;
            if let Some(mut window) = window {
                mark_holes(&mut window, self.cap.empty_value);
                windows.push(window);
            }
        }
        match windows.len() {
            0 => empty_raster(tile),
            1 => Ok(windows.remove(0)),
            _ => merge(&windows, tile),
        }
    }

    /// Fills what the national relief lacks and returns its share of the box.
    fn fill_holes(
        &self,
        grid: &mut ElevationGrid,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<f64> {
        let total = grid.elevations.len();
        let holes = grid.elevations.iter().filter(|v| !v.is_finite()).count();
        if holes == 0 {
            return Ok(0.0);
        }
        let share = holes as f64 / total as f64;
        if 1.0 - share < MIN_COVERED_SHARE {
            return Err(GeoError::UnsupportedRegion(format!(
                "{} only has relief for {:.0} % of the area",
                self.provider_name,
                (1.0 - share) * 100.0
            )));
        }
        let world = GlobalFallbackProvider::with_transport_and_cache(
            Arc::clone(self.transport),
            self.cache.cloned(),
        )
        .fetch_elevation(bbox, proj, 30.0);
        match world {
            Ok(world) => blend_holes(grid, |x, z| world.sample(x, z)),
            Err(_) if share <= MAX_GUESSED_SHARE => blend_holes(grid, |_, _| 0.0),
            Err(e) => return Err(e),
        }
        Ok(share)
    }
}

/// Gives every hole the height `world` has there plus the difference both reliefs show at the
/// nearest edge, fading with the distance. A constant `world` needs no fading.
fn blend_holes(grid: &mut ElevationGrid, world: impl Fn(f64, f64) -> f32) {
    let (width, height) = (grid.width, grid.height);
    let place = |i: usize| {
        (
            grid.origin_x + (i % width) as f64 * grid.cell_size_x,
            grid.origin_z + (i / width) as f64 * grid.cell_size_z,
        )
    };
    let base: Vec<f32> = (0..width * height)
        .map(|i| {
            let (x, z) = place(i);
            world(x, z)
        })
        .collect();
    let flat = base.iter().all(|v| *v == base[0]);
    let mut source: Vec<u32> = vec![u32::MAX; width * height];
    let mut queue = VecDeque::new();
    for (i, v) in grid.elevations.iter().enumerate() {
        if v.is_finite() {
            source[i] = i as u32;
            queue.push_back(i);
        }
    }
    let mut filled = Vec::new();
    while let Some(i) = queue.pop_front() {
        let (col, row) = (i % width, i / width);
        let near = [
            (col > 0).then(|| i - 1),
            (col + 1 < width).then(|| i + 1),
            (row > 0).then(|| i - width),
            (row + 1 < height).then(|| i + width),
        ];
        for j in near.into_iter().flatten() {
            if source[j] != u32::MAX {
                continue;
            }
            source[j] = source[i];
            let edge = source[i] as usize;
            let away = f64::hypot(
                (j % width) as f64 - (edge % width) as f64,
                (j / width) as f64 - (edge / width) as f64,
            ) * grid.cell_size_x;
            let fade = if flat { 1.0 } else { (-away / FILL_BLEND_M).exp() };
            let gap = f64::from(grid.elevations[edge] - base[edge]);
            filled.push((j, base[j] + (gap * fade) as f32));
            queue.push_back(j);
        }
    }
    for (j, v) in filled {
        grid.elevations[j] = v;
    }
}

/// Resamples the tiles on a local grid over `bbox`; what no tile holds is left as not-a-number.
fn compose(
    rasters: &[GeoRaster],
    crs: Option<NativeCrs>,
    bbox: &BoundingBox,
    proj: &LocalProjection,
    step_m: f64,
) -> Result<ElevationGrid> {
    let corners = [
        proj.project(bbox.min_lat, bbox.min_lon),
        proj.project(bbox.min_lat, bbox.max_lon),
        proj.project(bbox.max_lat, bbox.min_lon),
        proj.project(bbox.max_lat, bbox.max_lon),
    ];
    let low = |k: usize| corners.iter().map(|c| c[k]).fold(f64::INFINITY, f64::min);
    let high = |k: usize| corners.iter().map(|c| c[k]).fold(f64::NEG_INFINITY, f64::max);
    let (x0, x1, z0, z1) = (low(0), high(0), low(1), high(1));
    let step = step_m.max((x1 - x0).max(z1 - z0) / MAX_GRID_SIDE);
    let width = ((x1 - x0) / step).ceil() as usize + 1;
    let height = ((z1 - z0) / step).ceil() as usize + 1;
    let mut elevations = Vec::with_capacity(width * height);
    let mut last = 0_usize;
    for row in 0..height {
        for col in 0..width {
            let (lat, lon) = proj.unproject(x0 + col as f64 * step, z0 + row as f64 * step);
            let (north, east) = match crs {
                None => (lat, lon),
                Some(crs) => {
                    let (east, north) = crs.forward(lat, lon);
                    (north, east)
                }
            };
            // The tile of the previous node nearly always holds this one too. On the overlap
            // both tiles say the same, so the order does not change the relief.
            let value = rasters[last].sample(north, east).or_else(|| {
                rasters.iter().enumerate().find_map(|(i, raster)| {
                    let v = raster.sample(north, east)?;
                    last = i;
                    Some(v)
                })
            });
            elevations.push(value.unwrap_or(f32::NAN));
        }
    }
    if elevations.iter().all(|v| v.is_nan()) {
        return Err(GeoError::UnsupportedRegion("no relief data here".into()));
    }
    ElevationGrid::new(width, height, x0, z0, step, step, elevations, None)
}

/// Tiles of the web-map lattice under a box.
fn service_tiles(bbox: &BoundingBox) -> Vec<Tile> {
    let tile = GlobalFallbackProvider::lat_lon_to_tile;
    let (x0, y0) = tile(bbox.max_lat, bbox.min_lon, SERVICE_ZOOM);
    let (x1, y1) = tile(bbox.min_lat, bbox.max_lon, SERVICE_ZOOM);
    let mut out = Vec::new();
    for y in y0..=y1 {
        for x in x0..=x1 {
            let b = GlobalFallbackProvider::tile_bounds(SERVICE_ZOOM, x, y);
            out.push(Tile {
                key: format!("z{SERVICE_ZOOM}_{x}_{y}"),
                south: b.min_lat,
                west: b.min_lon,
                north: b.max_lat,
                east: b.max_lon,
            });
        }
    }
    out
}

/// Squares of `size` metres of the native grid under a box.
fn native_tiles(bbox: &BoundingBox, crs: NativeCrs, size: f64) -> Vec<Tile> {
    let (mut e0, mut n0) = (f64::INFINITY, f64::INFINITY);
    let (mut e1, mut n1) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for i in 0..=8 {
        let t = f64::from(i) / 8.0;
        let lat = bbox.min_lat + t * (bbox.max_lat - bbox.min_lat);
        let lon = bbox.min_lon + t * (bbox.max_lon - bbox.min_lon);
        for (lat, lon) in [
            (lat, bbox.min_lon),
            (lat, bbox.max_lon),
            (bbox.min_lat, lon),
            (bbox.max_lat, lon),
        ] {
            let (e, n) = crs.forward(lat, lon);
            e0 = e0.min(e);
            e1 = e1.max(e);
            n0 = n0.min(n);
            n1 = n1.max(n);
        }
    }
    let index = |v: f64| (v / size).floor() as i64;
    let mut out = Vec::new();
    for n in index(n0)..=index(n1) {
        for e in index(e0)..=index(e1) {
            let (west, south) = (e as f64 * size, n as f64 * size);
            out.push(Tile {
                key: format!("b{size:.0}_{e}_{n}"),
                south,
                west,
                north: south + size,
                east: west + size,
            });
        }
    }
    out
}

/// Geographic box around a native square, `(south, west, north, east)`, a little generous: found
/// by walking from a rough inverse, which is all a catalogue query needs.
fn degrees_of(tile: &Tile, crs: NativeCrs) -> (f64, f64, f64, f64) {
    let (mut s, mut w, mut n, mut e) =
        (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let (mut lat, mut lon) = (50.0, 10.0);
    for (east, north) in [
        (tile.west, tile.south),
        (tile.east, tile.south),
        (tile.west, tile.north),
        (tile.east, tile.north),
    ] {
        for _ in 0..20 {
            let (e_now, n_now) = crs.forward(lat, lon);
            let (m_lat, m_lon) = LocalProjection::meters_per_degree(lat);
            lat = (lat + (north - n_now) / m_lat).clamp(-80.0, 84.0);
            lon += (east - e_now) / m_lon;
        }
        s = s.min(lat);
        n = n.max(lat);
        w = w.min(lon);
        e = e.max(lon);
    }
    (s, w, n, e)
}

/// The square of the file a block is in: the block itself when the manifest gives no file size.
fn file_of(tile: &Tile, file_size_m: Option<f64>) -> Tile {
    let Some(size) = file_size_m else {
        return tile.clone();
    };
    let corner = |v: f64| (v / size).floor() * size;
    let (south, west) = (corner(tile.south), corner(tile.west));
    Tile {
        key: tile.key.clone(),
        south,
        west,
        north: south + size,
        east: west + size,
    }
}

/// Writes the corner of a square into the address of its file. Placeholders: `{e_km}` and
/// `{n_km}` in kilometres, `{e_m}` and `{n_m}` in metres, `{gb5km}` for the name of a 5 km square
/// of the British grid. `None` when the square has no name there.
fn fill_template(template: &str, tile: &Tile) -> Option<String> {
    let mut url = template.to_string();
    if url.contains("{gb5km}") {
        url = url.replace("{gb5km}", &british_square_5km(tile.west, tile.south)?);
    }
    Some(
        url.replace("{e_km}", &format!("{:.0}", tile.west / 1000.0))
            .replace("{n_km}", &format!("{:.0}", tile.south / 1000.0))
            .replace("{e_m}", &format!("{:.0}", tile.west))
            .replace("{n_m}", &format!("{:.0}", tile.south)),
    )
}

fn is_tiff(bytes: &[u8]) -> bool {
    bytes.starts_with(&[b'I', b'I', 42, 0]) || bytes.starts_with(&[b'M', b'M', 0, 42])
}

/// The samples of a decoded file on the lattice they stand on, holes included.
fn tiff_raster(tiff: DecodedTiff) -> Result<GeoRaster> {
    let half = if tiff.pixel_is_point { 0.0 } else { 0.5 };
    GeoRaster::new(
        tiff.tie[3] + (half - tiff.tie[0]) * tiff.scale[0],
        tiff.tie[4] - (half - tiff.tie[1]) * tiff.scale[1],
        tiff.scale[0],
        tiff.scale[1],
        tiff.width,
        tiff.height,
        tiff.values,
        tiff.no_data_value,
    )
}

/// Rewrites every way of saying "no ground" as the one hole value the cache keeps.
fn mark_holes(raster: &mut GeoRaster, empty_value: Option<f32>) {
    let nodata = raster.no_data_value;
    for v in &mut raster.elevations {
        let hole = !v.is_finite()
            || *v <= -450.0
            || *v >= 9000.0
            || nodata.is_some_and(|nd| (*v - nd).abs() <= 1e-4)
            || empty_value.is_some_and(|empty| *v == empty);
        if hole {
            *v = HOLE;
        }
    }
    raster.no_data_value = Some(HOLE);
}

fn empty_raster(tile: &Tile) -> Result<GeoRaster> {
    let (d_lon, d_lat) = ((tile.east - tile.west) / 2.0, (tile.north - tile.south) / 2.0);
    GeoRaster::new(
        tile.west + d_lon / 2.0,
        tile.north - d_lat / 2.0,
        d_lon,
        d_lat,
        2,
        2,
        vec![HOLE; 4],
        Some(HOLE),
    )
}

/// Averages whole cells down to about `step_m`, so a file of a metre a cell keeps the shape of the
/// ground instead of one sample out of twenty-five.
fn reduce(raster: GeoRaster, step_m: f64) -> Result<GeoRaster> {
    let k = (step_m / raster.d_lon + 1e-6).floor() as usize;
    if k < 2 || raster.width < 2 * k || raster.height < 2 * k {
        return Ok(raster);
    }
    let (width, height) = (raster.width / k, raster.height / k);
    let mut out = Vec::with_capacity(width * height);
    for row in 0..height {
        for col in 0..width {
            let (mut sum, mut count) = (0.0_f64, 0_u32);
            for r in row * k..(row + 1) * k {
                for c in col * k..(col + 1) * k {
                    if let Some(v) = raster.value(c, r) {
                        sum += f64::from(v);
                        count += 1;
                    }
                }
            }
            out.push(if count > 0 { (sum / f64::from(count)) as f32 } else { HOLE });
        }
    }
    let shift = (k as f64 - 1.0) / 2.0;
    GeoRaster::new(
        raster.west + shift * raster.d_lon,
        raster.north - shift * raster.d_lat,
        raster.d_lon * k as f64,
        raster.d_lat * k as f64,
        width,
        height,
        out,
        Some(HOLE),
    )
}

/// Several windows over one block, on the cells of the first, which wins where it has ground.
fn merge(windows: &[GeoRaster], tile: &Tile) -> Result<GeoRaster> {
    let (dx, dy) = (windows[0].d_lon, windows[0].d_lat);
    let width = (((tile.east - tile.west) / dx).round() as usize).max(2);
    let height = (((tile.north - tile.south) / dy).round() as usize).max(2);
    let (west, north) = (tile.west + dx / 2.0, tile.north - dy / 2.0);
    let mut out = Vec::with_capacity(width * height);
    for row in 0..height {
        for col in 0..width {
            let (n, e) = (north - row as f64 * dy, west + col as f64 * dx);
            out.push(windows.iter().find_map(|w| w.sample(n, e)).unwrap_or(HOLE));
        }
    }
    GeoRaster::new(west, north, dx, dy, width, height, out, Some(HOLE))
}

fn unzip_tiff(bytes: &[u8]) -> Result<Vec<u8>> {
    use std::io::Read;
    let bad = |e: String| GeoError::ParseError(format!("invalid relief ZIP: {e}"));
    let mut archive =
        zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| bad(e.to_string()))?;
    for i in 0..archive.len() {
        let mut file = archive.by_index(i).map_err(|e| bad(e.to_string()))?;
        let name = file.name().to_ascii_lowercase();
        if name.ends_with(".tif") || name.ends_with(".tiff") {
            let mut out = Vec::new();
            file.read_to_end(&mut out).map_err(|e| bad(e.to_string()))?;
            return Ok(out);
        }
    }
    Err(bad("no GeoTIFF inside".into()))
}

fn http_error(url: &str, status: u16, body: &[u8]) -> GeoError {
    GeoError::HttpError {
        status: Some(status),
        url: url.to_string(),
        message: String::from_utf8_lossy(&body[..body.len().min(300)]).into_owned(),
    }
}

#[cfg(test)]
#[path = "tiled_relief_tests.rs"]
mod tests;
