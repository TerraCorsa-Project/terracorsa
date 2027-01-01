// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Region extract download: resumable transfer, MD5 check, PBF sanity check, and chunking.
//!
//! Geofabrik serves `…-latest.osm.pbf` with an HTTP 307 that points at the dated file, so the
//! transfer must follow redirects. A body that is not an OSM PBF (the classic 300-byte HTML
//! page) is rejected before it can be chunked.

use std::collections::HashMap;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use md5::{Digest, Md5};

use crate::error::{GeoError, Result};
use crate::providers::http::{DownloadedFile, HttpTransport};
use crate::providers::osm::{RetryPolicy, Sleeper, ThreadSleeper};
use crate::providers::regions::catalog::RegionInfo;
use crate::providers::regions::store::{
    format_unix_date, unix_now, ChunkOptions, ChunkStats, RegionState, RegionStatus, RegionStore,
};

/// One extract transfer at a time **per cache folder**, to stay polite with the Geofabrik server.
///
/// The politeness is about a cache: two transfers into the same `<cache>/regions` fight for the
/// same partial file and ask the same server twice. Two independent folders —another profile,
/// another user, a test with its own temporary cache— have nothing to wait for, so a transfer
/// there must not queue behind a slow one elsewhere. A single process-wide lock made every cache
/// wait for every other one: with a retrying download holding it for half a minute, any other
/// transfer looked like it had never started.
fn transfer_lock(cache_root: &Path) -> Arc<Mutex<()>> {
    static LOCKS: OnceLock<Mutex<HashMap<PathBuf, Arc<Mutex<()>>>>> = OnceLock::new();
    let locks = LOCKS.get_or_init(|| Mutex::new(HashMap::new()));
    let mut locks = locks.lock().unwrap_or_else(|error| error.into_inner());
    Arc::clone(locks.entry(cache_root.to_path_buf()).or_default())
}

/// Bytes transferred so far and, when the server reports it, the final size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DownloadProgress {
    pub downloaded: u64,
    pub total: Option<u64>,
}

impl DownloadProgress {
    /// Completion ratio in `0.0..=1.0`, when the total size is known.
    pub fn fraction(&self) -> Option<f64> {
        self.total
            .filter(|total| *total > 0)
            .map(|total| (self.downloaded as f64 / total as f64).clamp(0.0, 1.0))
    }
}

/// Downloads region extracts and turns them into queryable cells.
pub struct RegionDownloader {
    store: RegionStore,
    transport: Arc<dyn HttpTransport>,
    retry: RetryPolicy,
    sleeper: Arc<dyn Sleeper>,
    progress: Option<Arc<dyn Fn(DownloadProgress) + Send + Sync>>,
    chunk_options: ChunkOptions,
    max_attempts: u32,
    /// Set from outside to stop the transfer: the download loop looks at it, deletes the partial
    /// file and gives up. curl is a child process, so a flag raised mid-transfer takes effect as
    /// soon as that attempt ends.
    cancel: Option<Arc<AtomicBool>>,
}

impl RegionDownloader {
    pub fn new(store: RegionStore, transport: Arc<dyn HttpTransport>) -> Self {
        Self {
            store,
            transport,
            retry: RetryPolicy::default(),
            sleeper: Arc::new(ThreadSleeper),
            progress: None,
            chunk_options: ChunkOptions::default(),
            max_attempts: 5,
            cancel: None,
        }
    }

    /// Stops the transfer when `cancel` is raised: the partial file is deleted and the download
    /// gives up with [`GeoError::Cancelled`].
    pub fn with_cancel(mut self, cancel: Arc<AtomicBool>) -> Self {
        self.cancel = Some(cancel);
        self
    }

    fn cancelled(&self) -> bool {
        self.cancel
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Relaxed))
    }

    pub fn with_retry_policy(mut self, retry: RetryPolicy) -> Self {
        self.retry = retry;
        self
    }

    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        self.sleeper = sleeper;
        self
    }

    /// Callback invoked on every progress update (the desktop app paints a progress bar with it).
    pub fn with_progress(
        mut self,
        progress: Arc<dyn Fn(DownloadProgress) + Send + Sync>,
    ) -> Self {
        self.progress = Some(progress);
        self
    }

    pub fn with_chunk_options(mut self, options: ChunkOptions) -> Self {
        self.chunk_options = options;
        self
    }

    pub fn store(&self) -> &RegionStore {
        &self.store
    }

    /// Downloads, verifies and chunks one region. Returns the final `ready` state.
    pub fn download_and_chunk(&self, region: &RegionInfo) -> Result<RegionState> {
        let transfer = transfer_lock(self.store.root());
        let _guard = transfer.lock().unwrap_or_else(|error| error.into_inner());
        // Persist the outline first so the region can be found offline even while downloading.
        self.store.write_region_meta(region)?;
        let mut state = self
            .store
            .read_state(&region.id)
            .unwrap_or_else(|| RegionState::downloading(&region.id));
        state.status = RegionStatus::Downloading;
        state.error = None;
        self.store.write_state(&state)?;

        if let Err(error) = self.fetch_extract(region, &mut state) {
            return Err(self.fail(&mut state, error));
        }
        // Persist the date, md5 and size the transfer just learned: chunking reads `state.json`
        // back to stamp the filter version, and without this write it would restore the empty
        // fields the download started with.
        self.store.write_state(&state)?;

        match self.store.chunk_pbf(&region.id, &self.store.pbf_path(&region.id), self.chunk_options) {
            Ok(stats) => {
                // `chunk_pbf` has just recorded the filter it chunked with; keep that and only add
                // the numbers of this pass, so writing the whole state back does not undo it.
                let mut state = self.store.read_state(&region.id).unwrap_or(state);
                state.cells = stats.cells;
                state.cells_bytes = stats.bytes;
                state.status = RegionStatus::Ready;
                state.error = None;
                self.store.write_state(&state)?;
                Ok(state)
            }
            Err(error) => Err(self.fail(&mut state, error)),
        }
    }

    /// Downloads and verifies the `.pbf` without chunking it (useful for importing big extracts).
    pub fn download_only(&self, region: &RegionInfo) -> Result<RegionState> {
        let transfer = transfer_lock(self.store.root());
        let _guard = transfer.lock().unwrap_or_else(|error| error.into_inner());
        self.store.write_region_meta(region)?;
        let mut state = self
            .store
            .read_state(&region.id)
            .unwrap_or_else(|| RegionState::downloading(&region.id));
        state.status = RegionStatus::Downloading;
        state.error = None;
        self.store.write_state(&state)?;
        match self.fetch_extract(region, &mut state) {
            Ok(()) => {
                self.store.write_state(&state)?;
                Ok(state)
            }
            Err(error) => Err(self.fail(&mut state, error)),
        }
    }

    /// Chunks an already downloaded `.pbf` (the import path for a local extract).
    pub fn chunk_existing(&self, region: &RegionInfo) -> Result<ChunkStats> {
        self.store.write_region_meta(region)?;
        // One status per region: while the cells are being rebuilt the region is neither ready nor
        // downloading, and a failure leaves it in `error` instead of looking installed.
        let mut started = self
            .store
            .read_state(&region.id)
            .unwrap_or_else(|| RegionState::downloading(&region.id));
        started.status = RegionStatus::Chunking;
        started.error = None;
        started.warnings.clear();
        self.store.write_state(&started)?;
        let stats = match self.store.chunk_pbf(
            &region.id,
            &self.store.pbf_path(&region.id),
            self.chunk_options,
        ) {
            Ok(stats) => stats,
            Err(error) => {
                let mut failed = started;
                failed.status = RegionStatus::Error;
                failed.error = Some(error.to_string());
                let _ = self.store.write_state(&failed);
                return Err(error);
            }
        };
        // `chunk_pbf` already wrote the chunk filter version; start from that state.
        let mut state = self
            .store
            .read_state(&region.id)
            .unwrap_or_else(|| RegionState::downloading(&region.id));
        state.cells = stats.cells;
        state.cells_bytes = stats.bytes;
        state.status = RegionStatus::Ready;
        state.error = None;
        if state.downloaded_at_unix.is_none() {
            state.downloaded_at_unix = Some(unix_now());
        }
        if state.size_bytes.is_none() {
            state.size_bytes = fs::metadata(self.store.pbf_path(&region.id))
                .ok()
                .map(|meta| meta.len());
        }
        if state.md5.is_none() {
            state.md5 = file_md5(&self.store.pbf_path(&region.id)).ok();
        }
        if state.data_date.is_none() {
            state.data_date = pbf_replication_date(&self.store.pbf_path(&region.id));
        }
        self.store.write_state(&state)?;
        Ok(stats)
    }

    fn fail(&self, state: &mut RegionState, error: GeoError) -> GeoError {
        state.status = RegionStatus::Error;
        state.error = Some(error.to_string());
        let _ = self.store.write_state(state);
        error
    }

    fn report(&self, downloaded: u64, total: Option<u64>) {
        if let Some(callback) = &self.progress {
            callback(DownloadProgress { downloaded, total });
        }
    }

    fn fetch_extract(&self, region: &RegionInfo, state: &mut RegionState) -> Result<()> {
        let dir = self.store.region_dir(&region.id);
        fs::create_dir_all(&dir)?;
        let pbf = self.store.pbf_path(&region.id);

        if pbf.exists() {
            let known = state.md5.as_deref();
            if known.is_some_and(|md5| file_md5(&pbf).ok().as_deref() == Some(md5)) {
                let size = fs::metadata(&pbf)?.len();
                state.size_bytes = Some(size);
                state.status = RegionStatus::Ready;
                return Ok(());
            }
            fs::remove_file(&pbf)?;
        }

        let part = self.store.part_path(&region.id);
        let mut attempt = 1_u32;
        loop {
            if self.cancelled() {
                let _ = fs::remove_file(&part);
                return Err(GeoError::Cancelled);
            }
            let resume_from = fs::metadata(&part).map(|meta| meta.len()).unwrap_or(0);
            let progress = |downloaded: u64, total: Option<u64>| self.report(downloaded, total);
            let outcome = self
                .transport
                .download_to_file(&region.pbf_url, &part, resume_from, &progress);
            if self.cancelled() {
                let _ = fs::remove_file(&part);
                return Err(GeoError::Cancelled);
            }

            let last_error = match outcome {
                Ok(file) if file.status == 416 => {
                    // The partial file is already complete or the server lost the range.
                    let _ = fs::remove_file(&part);
                    if attempt >= self.max_attempts {
                        return Err(GeoError::HttpError {
                            status: Some(416),
                            url: region.pbf_url.clone(),
                            message: "the server rejected resuming the download".to_string(),
                        });
                    }
                    self.sleeper.sleep(self.retry.backoff(attempt));
                    attempt += 1;
                    continue;
                }
                Ok(file) if (200..300).contains(&file.status) => {
                    if !looks_like_pbf(&part)? {
                        let _ = fs::remove_file(&part);
                        return Err(GeoError::ParseError(format!(
                            "the server returned something that is not an OSM PBF for {} \
                             (an HTML page from a redirect?)",
                            region.id
                        )));
                    }
                    let actual_md5 = file_md5(&part)?;
                    match self.remote_md5(&file.final_url) {
                        Some(expected) if expected != actual_md5 => {
                            let _ = fs::remove_file(&part);
                            return Err(GeoError::ParseError(format!(
                                "md5 mismatch for {}: expected {}, got {}",
                                region.id, expected, actual_md5
                            )));
                        }
                        Some(_) => {}
                        None => state.warnings.push(format!(
                            "Geofabrik publishes no .md5 for {}; the checksum was computed from the \
                             downloaded file and stored",
                            region.id
                        )),
                    }
                    let date = data_date(&file, &pbf, state.data_date.as_deref());
                    fs::rename(&part, &pbf)?;
                    let size = fs::metadata(&pbf)?.len();
                    state.md5 = Some(actual_md5);
                    state.size_bytes = Some(size);
                    state.data_date = date;
                    state.downloaded_at_unix = Some(unix_now());
                    state.status = RegionStatus::Ready;
                    return Ok(());
                }
                Ok(file) => GeoError::HttpError {
                    status: Some(file.status),
                    url: file.final_url,
                    message: "unexpected HTTP status while downloading the region".to_string(),
                },
                Err(error) => error,
            };

            if attempt >= self.max_attempts {
                return Err(last_error);
            }
            self.sleeper.sleep(self.retry.backoff(attempt));
            attempt += 1;
        }
    }

    /// Checksum Geofabrik publishes for the extract behind `final_url`, when there is one.
    ///
    /// The `-latest` URL redirects to a dated file whose own `.md5` is the one that counts, and
    /// not every extract has one (the Antarctic one answers 404): a missing checksum is a note for
    /// the log, never a reason to drop a finished download.
    fn remote_md5(&self, final_url: &str) -> Option<String> {
        let url = format!("{final_url}.md5");
        let response = self.transport.get(&url).ok()?;
        if !(200..300).contains(&response.status) {
            return None;
        }
        let text = String::from_utf8(response.body).ok()?;
        let hash = text
            .split_whitespace()
            .next()
            .unwrap_or("")
            .to_ascii_lowercase();
        (hash.len() == 32 && hash.chars().all(|c| c.is_ascii_hexdigit())).then_some(hash)
    }
}

/// True when the file starts with a valid OSM PBF blob header carrying `OSMHeader`.
pub fn looks_like_pbf(path: &Path) -> Result<bool> {
    let mut file = fs::File::open(path)?;
    let mut length_bytes = [0_u8; 4];
    if file.read_exact(&mut length_bytes).is_err() {
        return Ok(false);
    }
    let header_len = u32::from_be_bytes(length_bytes) as usize;
    // Real header blobs are a few hundred bytes; an HTML page yields a huge length.
    if header_len == 0 || header_len > 64 * 1024 {
        return Ok(false);
    }
    let mut header = vec![0_u8; header_len];
    if file.read_exact(&mut header).is_err() {
        return Ok(false);
    }
    Ok(header.windows(b"OSMHeader".len()).any(|w| w == b"OSMHeader"))
}

/// Lowercase hex MD5 of a file, streamed so large extracts do not sit in memory.
pub fn file_md5(path: &Path) -> Result<String> {
    let mut file = fs::File::open(path)?;
    let mut hasher = Md5::new();
    let mut buffer = vec![0_u8; 1 << 20];
    loop {
        let read = file.read(&mut buffer)?;
        if read == 0 {
            break;
        }
        hasher.update(&buffer[..read]);
    }
    Ok(format!("{:x}", hasher.finalize()))
}

fn data_date(file: &DownloadedFile, pbf: &Path, previous: Option<&str>) -> Option<String> {
    file.header("last-modified")
        .and_then(parse_http_date)
        .or_else(|| parse_dated_url(&file.final_url))
        .or_else(|| pbf_replication_date(pbf))
        .or_else(|| previous.map(str::to_string))
}

/// Timestamp the extract itself carries in its `OSMHeader` block (`osmosis_replication_timestamp`).
///
/// Geofabrik's dated redirect is not always visible through every transport, but the extract
/// always knows which replication run produced it.
fn pbf_replication_date(path: &Path) -> Option<String> {
    let mut reader = osmpbf::BlobReader::from_path(path).ok()?;
    let blob = reader.next()?.ok()?;
    let header = blob.to_headerblock().ok()?;
    let timestamp = header.osmosis_replication_timestamp()?;
    u64::try_from(timestamp)
        .ok()
        .filter(|timestamp| *timestamp > 0)
        .map(format_unix_date)
}

/// Parses an HTTP date (`Thu, 03 Sep 2026 21:41:12 GMT`) into `YYYY-MM-DD`.
fn parse_http_date(raw: &str) -> Option<String> {
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let mut parts = raw.split_whitespace();
    let _weekday = parts.next()?;
    let day = parts.next()?.trim_end_matches(',').parse::<u32>().ok()?;
    let month_name = parts.next()?;
    let month = MONTHS
        .iter()
        .position(|name| name.eq_ignore_ascii_case(month_name))?
        + 1;
    let year = parts.next()?.parse::<i32>().ok()?;
    Some(format!("{year:04}-{month:02}-{day:02}"))
}

/// Recovers the date from names like `andalucia-260903.osm.pbf`.
fn parse_dated_url(url: &str) -> Option<String> {
    let file_name = url.rsplit('/').next()?;
    let stem = file_name.strip_suffix(".osm.pbf")?;
    let stamp = stem.rsplit('-').next()?;
    if stamp.len() != 6 || !stamp.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let year: i32 = format!("20{}", &stamp[0..2]).parse().ok()?;
    let month: u32 = stamp[2..4].parse().ok()?;
    let day: u32 = stamp[4..6].parse().ok()?;
    if !(1..=12).contains(&month) || !(1..=31).contains(&day) {
        return None;
    }
    Some(format!("{year:04}-{month:02}-{day:02}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;
    use crate::providers::osm::NoopSleeper;
    use crate::providers::regions::catalog::{RegionGeometry, RegionPolygon};

    const PBF_URL: &str = "https://example.org/andalucia-latest.osm.pbf";
    const FINAL_URL: &str = "https://example.org/andalucia-260903.osm.pbf";

    fn body() -> Vec<u8> {
        // A minimal blob header that passes the `OSMHeader` check.
        let mut payload = Vec::new();
        payload.extend_from_slice(b"OSMHeader");
        payload.extend_from_slice(&[0_u8; 40]);
        let mut out = (payload.len() as u32).to_be_bytes().to_vec();
        out.extend_from_slice(&payload);
        out.extend_from_slice(b"PBF-CONTENT");
        out
    }

    fn md5_hex(bytes: &[u8]) -> String {
        let mut hasher = Md5::new();
        hasher.update(bytes);
        format!("{:x}", hasher.finalize())
    }

    fn varint(mut value: u64) -> Vec<u8> {
        let mut out = Vec::new();
        loop {
            let byte = (value & 0x7f) as u8;
            value >>= 7;
            if value == 0 {
                out.push(byte);
                break;
            }
            out.push(byte | 0x80);
        }
        out
    }

    fn protobuf_bytes(field: u64, payload: &[u8]) -> Vec<u8> {
        let mut out = varint((field << 3) | 2);
        out.extend(varint(payload.len() as u64));
        out.extend_from_slice(payload);
        out
    }

    fn protobuf_varint(field: u64, value: u64) -> Vec<u8> {
        let mut out = varint(field << 3);
        out.extend(varint(value));
        out
    }

    /// Minimal PBF whose `OSMHeader` carries only `osmosis_replication_timestamp`.
    fn pbf_with_replication_timestamp(timestamp: u64) -> Vec<u8> {
        let header_block = protobuf_varint(32, timestamp);
        let mut blob = protobuf_bytes(1, &header_block);
        blob.extend(protobuf_varint(2, header_block.len() as u64));
        let mut blob_header = protobuf_bytes(1, b"OSMHeader");
        blob_header.extend(protobuf_varint(3, blob.len() as u64));
        let mut out = (blob_header.len() as u32).to_be_bytes().to_vec();
        out.extend(blob_header);
        out.extend(blob);
        out
    }

    fn region() -> RegionInfo {
        RegionInfo {
            id: "andalucia".to_string(),
            parent: Some("spain".to_string()),
            name: "Andalucía".to_string(),
            pbf_url: PBF_URL.to_string(),
            updates_url: None,
            geometry: RegionGeometry {
                polygons: vec![RegionPolygon {
                    rings: vec![vec![
                        [-7.5, 36.0],
                        [-1.6, 36.0],
                        [-1.6, 38.0],
                        [-7.5, 38.0],
                        [-7.5, 36.0],
                    ]],
                }],
            },
        }
    }

    fn downloader(dir: &Path, transport: Arc<MockHttpTransport>) -> RegionDownloader {
        RegionDownloader::new(RegionStore::new(dir.join("regions")), transport)
            .with_sleeper(Arc::new(NoopSleeper))
    }

    /// Condvar the transports of a test share: how many transfers started, how many were in
    /// flight at once, and the gate that keeps them blocked until the test opens it. Waiting is
    /// done on the condition, so a loaded machine changes nothing; the timeouts are only a safety
    /// net so a regression fails instead of hanging the suite.
    #[derive(Default)]
    struct TransferGate {
        state: Mutex<GateState>,
        signal: std::sync::Condvar,
        in_flight: std::sync::atomic::AtomicUsize,
        max_in_flight: std::sync::atomic::AtomicUsize,
    }

    #[derive(Default)]
    struct GateState {
        started: usize,
        open: bool,
    }

    impl TransferGate {
        fn new() -> Arc<Self> {
            Arc::new(Self::default())
        }

        /// Called by a transfer as it starts: counts it, tells the test and blocks until opening.
        fn enter(&self) {
            let now = self
                .in_flight
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst)
                + 1;
            self.max_in_flight
                .fetch_max(now, std::sync::atomic::Ordering::SeqCst);
            let mut state = self.state.lock().unwrap_or_else(|error| error.into_inner());
            state.started += 1;
            self.signal.notify_all();
            while !state.open {
                state = self
                    .signal
                    .wait(state)
                    .unwrap_or_else(|error| error.into_inner());
            }
            drop(state);
            self.in_flight
                .fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
        }

        fn open(&self) {
            let mut state = self.state.lock().unwrap_or_else(|error| error.into_inner());
            state.open = true;
            self.signal.notify_all();
        }

        /// Blocks until `count` transfers have started. `false` only when the safety net expires.
        fn wait_for_started(&self, count: usize, timeout: std::time::Duration) -> bool {
            let deadline = std::time::Instant::now() + timeout;
            let mut state = self.state.lock().unwrap_or_else(|error| error.into_inner());
            loop {
                if state.started >= count {
                    return true;
                }
                let left = deadline.saturating_duration_since(std::time::Instant::now());
                if left.is_zero() {
                    return false;
                }
                let (guard, _) = self
                    .signal
                    .wait_timeout(state, left)
                    .unwrap_or_else(|error| error.into_inner());
                state = guard;
            }
        }

        fn max_in_flight(&self) -> usize {
            self.max_in_flight.load(std::sync::atomic::Ordering::SeqCst)
        }
    }

    /// Extract transfer that announces itself to the gate and waits there, so a test can see how
    /// many transfers a cache folder really runs at once.
    struct GatedTransfer {
        gate: Arc<TransferGate>,
    }

    impl HttpTransport for GatedTransfer {
        fn request(
            &self,
            _method: crate::providers::http::HttpMethod,
            url: &str,
            _body: Option<&[u8]>,
            _headers: &[(&str, &str)],
        ) -> Result<crate::providers::http::HttpResponse> {
            Err(GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: "this transport only transfers the extract".to_string(),
            })
        }

        fn download_to_file(
            &self,
            url: &str,
            dest: &Path,
            _resume_from: u64,
            _progress: &(dyn Fn(u64, Option<u64>) + Send + Sync),
        ) -> Result<DownloadedFile> {
            self.gate.enter();
            // A body that is not an OSM PBF ends the download at once, without the retry loop.
            let body = b"<html>no</html>";
            fs::write(dest, body)?;
            Ok(DownloadedFile {
                status: 200,
                bytes_written: body.len() as u64,
                content_length: Some(body.len() as u64),
                final_url: url.to_string(),
                headers: Vec::new(),
            })
        }
    }

    /// Two caches are two independent jobs: a transfer into one must not wait for a transfer into
    /// the other. A single process-wide lock serialized them all, so a download that was retrying
    /// —half a minute of backoff— made every other cache look like it had never started.
    #[test]
    fn transfers_into_two_different_caches_do_not_wait_for_each_other() {
        let gate = TransferGate::new();
        let first_dir = tempfile::tempdir().unwrap();
        let second_dir = tempfile::tempdir().unwrap();
        let first = RegionDownloader::new(
            RegionStore::new(first_dir.path().join("regions")),
            Arc::new(GatedTransfer {
                gate: Arc::clone(&gate),
            }),
        )
        .with_sleeper(Arc::new(NoopSleeper));
        let second = RegionDownloader::new(
            RegionStore::new(second_dir.path().join("regions")),
            Arc::new(GatedTransfer {
                gate: Arc::clone(&gate),
            }),
        )
        .with_sleeper(Arc::new(NoopSleeper));

        let safety = std::time::Duration::from_secs(20);
        let first_region = region();
        let first_job = std::thread::spawn(move || first.download_and_chunk(&first_region).is_err());
        assert!(
            gate.wait_for_started(1, safety),
            "the first transfer never started"
        );

        let second_region = region();
        let second_job =
            std::thread::spawn(move || second.download_and_chunk(&second_region).is_err());
        let both_running = gate.wait_for_started(2, safety);

        gate.open();
        assert!(first_job.join().unwrap(), "the html body must be rejected");
        assert!(second_job.join().unwrap(), "the html body must be rejected");

        assert!(
            both_running,
            "the transfer into the second cache waited for the one in the first"
        );
        assert_eq!(
            gate.max_in_flight(),
            2,
            "the two caches must have their transfer in flight at the same time"
        );
    }

    fn register_md5(transport: &MockHttpTransport, bytes: &[u8]) {
       transport.push_response(
            format!("{PBF_URL}.md5"),
            200,
            format!("{}  andalucia-latest.osm.pbf\n", md5_hex(bytes)),
        );
    }

    /// Geofabrik does not publish every checksum: the redirect target answers 404 for the `.md5`.
    fn register_missing_md5(transport: &MockHttpTransport) {
        transport.push_response(format!("{FINAL_URL}.md5"), 404, "not found");
    }

    fn register_md5_at_final_url(transport: &MockHttpTransport, bytes: &[u8]) {
        transport.push_response(
            format!("{FINAL_URL}.md5"),
            200,
            format!("{}  andalucia-260903.osm.pbf\n", md5_hex(bytes)),
        );
    }

    #[test]
    fn download_and_chunk_keeps_the_extract_metadata_in_state_json() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = fs::read(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("tests/fixtures/pueblo-inventado.osm.pbf"),
        )
        .unwrap();
        register_md5(&transport, &bytes);
        transport.push_response_with_headers(
            PBF_URL,
            200,
            bytes.clone(),
            &[("Last-Modified", "Thu, 03 Sep 2026 21:41:12 GMT")],
        );

        let state = downloader(dir.path(), transport)
            .download_and_chunk(&region())
            .unwrap();

        assert_eq!(state.status, RegionStatus::Ready);
        assert_eq!(state.data_date.as_deref(), Some("2026-09-03"));
        assert_eq!(state.md5.as_deref(), Some(md5_hex(&bytes).as_str()));
        assert_eq!(state.size_bytes, Some(bytes.len() as u64));
        assert!(state.downloaded_at_unix.is_some());
        assert!(state.cells > 0);

        let on_disk = RegionStore::new(dir.path().join("regions"))
            .read_state("andalucia")
            .unwrap();
        assert_eq!(on_disk.data_date.as_deref(), Some("2026-09-03"));
        assert_eq!(on_disk.md5.as_deref(), Some(md5_hex(&bytes).as_str()));
        assert_eq!(on_disk.size_bytes, Some(bytes.len() as u64));
        assert!(on_disk.downloaded_at_unix.is_some());
        assert_eq!(on_disk.status, RegionStatus::Ready);
    }

    #[test]
    fn download_follows_the_307_and_verifies_md5() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = body();
        register_md5_at_final_url(&transport, &bytes);
        transport.push_response_with_headers(
            PBF_URL,
            307,
            "<html>moved</html>",
            &[("Location", FINAL_URL), ("Last-Modified", "Thu, 03 Sep 2026 21:41:12 GMT")],
        );
        transport.push_response(FINAL_URL, 200, bytes.clone());

        let state = downloader(dir.path(), transport.clone())
            .download_only(&region())
            .unwrap();

        assert_eq!(state.status, RegionStatus::Ready);
        assert_eq!(state.data_date.as_deref(), Some("2026-09-03"));
        assert_eq!(state.size_bytes, Some(bytes.len() as u64));
        assert_eq!(state.md5.as_deref(), Some(md5_hex(&bytes).as_str()));
        assert!(state.warnings.is_empty(), "{:?}", state.warnings);
        let pbf = dir
            .path()
            .join("regions/andalucia/andalucia-latest.osm.pbf");
        assert_eq!(fs::read(&pbf).unwrap(), bytes);
        assert!(!dir
            .path()
            .join("regions/andalucia/andalucia-latest.osm.pbf.part")
            .exists());
        assert!(transport
            .recorded_urls()
            .contains(&FINAL_URL.to_string()));
    }

    #[test]
    fn an_extract_without_md5_is_kept_and_its_own_checksum_is_stored() {
        // Geofabrik publishes no `.md5` for some extracts (the Antarctic one answers 404): the
        // download has to go on, keep the file and record the checksum it computes itself.
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = body();
        register_missing_md5(&transport);
        transport.push_response_with_headers(
            PBF_URL,
            307,
            "<html>moved</html>",
            &[("Location", FINAL_URL), ("Last-Modified", "Thu, 03 Sep 2026 21:41:12 GMT")],
        );
        transport.push_response(FINAL_URL, 200, bytes.clone());

        let state = downloader(dir.path(), transport.clone())
            .download_only(&region())
            .unwrap();

        assert_eq!(state.status, RegionStatus::Ready);
        assert_eq!(
            state.md5.as_deref(),
            Some(md5_hex(&bytes).as_str()),
            "the checksum computed locally is what gets stored"
        );
        assert_eq!(state.size_bytes, Some(bytes.len() as u64));
        assert!(
            state
                .warnings
                .iter()
                .any(|warning| warning.contains(".md5")),
            "the log has to say the checksum could not be checked: {:?}",
            state.warnings
        );
        let pbf = dir
            .path()
            .join("regions/andalucia/andalucia-latest.osm.pbf");
        assert_eq!(fs::read(&pbf).unwrap(), bytes);
        assert!(
            !dir
                .path()
                .join("regions/andalucia/andalucia-latest.osm.pbf.part")
                .exists(),
            "the partial file cannot stay after a finished download"
        );
        assert!(
            transport
                .recorded_urls()
                .contains(&format!("{FINAL_URL}.md5")),
            "the checksum is asked for on the final, already redirected URL: {:?}",
            transport.recorded_urls()
        );
    }

    #[test]
    fn a_cancelled_download_stops_before_the_transfer_and_leaves_no_partial() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = body();
        register_md5(&transport, &bytes);
        transport.push_response(PBF_URL, 200, bytes);
        let cancel = Arc::new(AtomicBool::new(true));

        let error = downloader(dir.path(), transport.clone())
            .with_cancel(Arc::clone(&cancel))
            .download_only(&region())
            .unwrap_err();

        assert!(
            matches!(error, GeoError::Cancelled),
            "a cancel has to be its own error: {error}"
        );
        assert!(
            transport.recorded_urls().is_empty(),
            "the loop looks at the flag before it asks for anything: {:?}",
            transport.recorded_urls()
        );
        let region_dir = dir.path().join("regions/andalucia");
        assert!(!region_dir
            .join("andalucia-latest.osm.pbf.part")
            .exists());
        assert!(!region_dir.join("andalucia-latest.osm.pbf").exists());
        assert!(!region_dir.join("cells").exists());
    }

    #[test]
    fn a_partial_file_is_resumed_with_a_range_request() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = body();
        register_md5(&transport, &bytes);
        let partial = &bytes[..10];
        let rest = &bytes[10..];
        let region_dir = dir.path().join("regions/andalucia");
        fs::create_dir_all(&region_dir).unwrap();
        fs::write(
            region_dir.join("andalucia-latest.osm.pbf.part"),
            partial,
        )
        .unwrap();
        transport.push_response_with_headers(
            PBF_URL,
            206,
            rest.to_vec(),
            &[("Content-Length", &rest.len().to_string())],
        );

        let state = downloader(dir.path(), transport.clone())
            .download_only(&region())
            .unwrap();

        assert_eq!(state.status, RegionStatus::Ready);
        let pbf = region_dir.join("andalucia-latest.osm.pbf");
        assert_eq!(fs::read(&pbf).unwrap(), bytes);
        let range = transport
            .recorded_requests()
            .into_iter()
            .find(|request| request.url == PBF_URL)
            .and_then(|request| {
                request
                    .headers
                    .into_iter()
                    .find(|(name, _)| name.eq_ignore_ascii_case("range"))
            });
        assert_eq!(range.map(|(_, value)| value), Some(format!("bytes={}-", partial.len())));
    }

    #[test]
    fn md5_mismatch_is_an_error_that_deletes_the_partial_and_never_chunks() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let bytes = body();
        transport.push_response(
            format!("{PBF_URL}.md5"),
            200,
            "00000000000000000000000000000000  andalucia-latest.osm.pbf\n",
        );
        transport.push_response(PBF_URL, 200, bytes);

        let error = downloader(dir.path(), transport)
            .download_and_chunk(&region())
            .unwrap_err();

        assert!(error.to_string().contains("md5 mismatch"), "{error}");
        let region_dir = dir.path().join("regions/andalucia");
        assert!(!region_dir
            .join("andalucia-latest.osm.pbf.part")
            .exists());
        assert!(!region_dir.join("andalucia-latest.osm.pbf").exists());
        assert!(!region_dir.join("cells").exists());
        let state = RegionStore::new(dir.path().join("regions"))
            .read_state("andalucia")
            .unwrap();
        assert_eq!(state.status, RegionStatus::Error);
    }

    #[test]
    fn an_html_body_instead_of_a_pbf_is_rejected() {
        let dir = tempfile::tempdir().unwrap();
        let transport = Arc::new(MockHttpTransport::new());
        let html = b"<html><body>Not found</body></html>".to_vec();
        register_md5(&transport, &html);
        transport.push_response(PBF_URL, 200, html);

        let error = downloader(dir.path(), transport)
            .download_only(&region())
            .unwrap_err();

        assert!(
            error.to_string().contains("not an OSM PBF"),
            "unexpected error: {error}"
        );
        assert!(!dir
            .path()
            .join("regions/andalucia/andalucia-latest.osm.pbf")
            .exists());
    }

    #[test]
    fn pbf_header_replication_timestamp_gives_the_data_date() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("extract.osm.pbf");
        fs::write(&path, pbf_with_replication_timestamp(1_788_471_672)).unwrap();
        assert_eq!(pbf_replication_date(&path).as_deref(), Some("2026-09-03"));

        let empty = dir.path().join("empty.osm.pbf");
        fs::write(&empty, b"").unwrap();
        assert_eq!(pbf_replication_date(&empty), None);
    }

    #[test]
    fn http_dates_and_dated_file_names_both_yield_the_data_date() {
        assert_eq!(
            parse_http_date("Thu, 03 Sep 2026 21:41:12 GMT").as_deref(),
            Some("2026-09-03")
        );
        assert_eq!(
            parse_dated_url("https://download.geofabrik.de/europe/spain/andalucia-260903.osm.pbf")
                .as_deref(),
            Some("2026-09-03")
        );
        assert_eq!(parse_dated_url("https://example.org/region-latest.osm.pbf"), None);
    }
}
