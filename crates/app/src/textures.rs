// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! CC0 photographic textures behind `/api/textures/*`.
//!
//! The cache is the same one the pipeline reads (`<caché>/textures`, honouring
//! `TERRACORSA_CACHE_DIR`). This module only reports its state, runs the one-at-a-time download
//! worker that fills it and removes it again, so the app can offer what the CLI already did.

use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;

use serde_json::{json, Value};

use terracorsa_core_geo::providers::http::{CurlHttpTransport, HttpTransport};
use terracorsa_core_geo::providers::photos::{
    PhotoAsset, PhotoSource, PhotoTextureCache, PhotoTextureDownloader, PHOTO_TEXTURES,
    PHOTO_TEXTURE_LICENSE,
};
use terracorsa_core_geo::providers::regions::human_bytes;

use crate::http::{write_json_response, HttpRequest};

/// Approximate size of the whole 1K set (ten surfaces plus the facade's shutter photo), shown
/// before anything is downloaded.
pub const EXPECTED_TEXTURE_BYTES: u64 = 18 * 1024 * 1024;

/// One transfer of a manifest entry: the production implementation goes to the source over the
/// shared HTTP transport, the tests hand in a deterministic stand-in.
pub trait TextureFetcher: Send + Sync {
    fn fetch(&self, asset: &PhotoAsset, cache: &PhotoTextureCache) -> Result<(), String>;
}

struct HttpTextureFetcher {
    transport: Arc<dyn HttpTransport>,
}

impl TextureFetcher for HttpTextureFetcher {
    fn fetch(&self, asset: &PhotoAsset, cache: &PhotoTextureCache) -> Result<(), String> {
        PhotoTextureDownloader::new(cache.clone(), Arc::clone(&self.transport))
            .download(asset)
            .map_err(|error| error.to_string())
    }
}

#[derive(Debug, Default)]
struct Inner {
    running: bool,
    /// `true` when the startup kicked the download and no button did.
    automatic: bool,
    current: Option<&'static str>,
    done: usize,
    total: usize,
    error: Option<String>,
    worker: Option<JoinHandle<()>>,
}

/// Downloads and reports the photographic textures of the running app.
pub struct TexturesHub {
    cache: PhotoTextureCache,
    fetcher: Arc<dyn TextureFetcher>,
    auto_download: Arc<dyn Fn() -> bool + Send + Sync>,
    inner: Mutex<Inner>,
}

impl TexturesHub {
    pub fn new(
        cache: PhotoTextureCache,
        transport: Arc<dyn HttpTransport>,
        auto_download: Arc<dyn Fn() -> bool + Send + Sync>,
    ) -> Arc<Self> {
        Self::with_fetcher(
            cache,
            Arc::new(HttpTextureFetcher { transport }),
            auto_download,
        )
    }

    pub fn with_fetcher(
        cache: PhotoTextureCache,
        fetcher: Arc<dyn TextureFetcher>,
        auto_download: Arc<dyn Fn() -> bool + Send + Sync>,
    ) -> Arc<Self> {
        Arc::new(Self {
            cache,
            fetcher,
            auto_download,
            inner: Mutex::new(Inner::default()),
        })
    }

    pub fn open_default() -> Arc<Self> {
        Self::new(
            PhotoTextureCache::new(crate::regions::global().cache_dir().join("textures")),
            Arc::new(CurlHttpTransport {
                connect_timeout: std::time::Duration::from_secs(10),
                max_time: std::time::Duration::from_secs(300),
                user_agent: format!(
                    "TerraCorsa/{} (https://terracorsa.org; AGPL-3.0-or-later)",
                    env!("CARGO_PKG_VERSION")
                ),
            }),
            Arc::new(|| {
                crate::regions::global()
                    .settings()
                    .download_textures_on_start
            }),
        )
    }

    pub fn cache(&self) -> &PhotoTextureCache {
        &self.cache
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(|error| error.into_inner())
    }

    /// Manifest entries whose maps are not all on disk.
    fn missing_assets(&self) -> Vec<&'static PhotoAsset> {
        PHOTO_TEXTURES
            .iter()
            .filter(|asset| !self.cache.is_cached(asset))
            .collect()
    }

    /// Cache state, the manifest sources and the worker's progress.
    pub fn status_view(&self) -> Value {
        let statuses = self.cache.status();
        let downloaded = statuses.iter().filter(|status| status.is_cached()).count();
        let bytes: u64 = statuses.iter().map(|status| status.total_bytes()).sum();
        let assets: Vec<Value> = statuses
            .iter()
            .map(|status| {
                json!({
                    "key": status.asset.surface.key(),
                    "label": status.asset.surface.label(),
                    "source": status.asset.source.display_name(),
                    "cached": status.is_cached(),
                    "bytes": status.total_bytes(),
                    "bytes_human": human_bytes(status.total_bytes()),
                })
            })
            .collect();
        let sources: Vec<Value> = [PhotoSource::AmbientCg, PhotoSource::PolyHaven]
            .into_iter()
            .map(|source| {
                json!({
                    "id": source.key(),
                    "name": source.display_name(),
                    "license": PHOTO_TEXTURE_LICENSE,
                    "page": match source {
                        PhotoSource::AmbientCg => "https://ambientcg.com",
                        PhotoSource::PolyHaven => "https://polyhaven.com",
                    },
                })
            })
            .collect();
        let auto = (self.auto_download)();
        let inner = self.lock();
        let fraction = if inner.total > 0 {
            inner.done as f64 / inner.total as f64
        } else {
            0.0
        };
        json!({
            "cache_dir": self.cache.dir().display().to_string(),
            "total": statuses.len(),
            "downloaded": downloaded,
            "missing": statuses.len() - downloaded,
            "bytes": bytes,
            "bytes_human": human_bytes(bytes),
            "expected_bytes": EXPECTED_TEXTURE_BYTES,
            "expected_human": format!(
                "≈ {} MB",
                EXPECTED_TEXTURE_BYTES / 1_048_576
            ),
            "sources": sources,
            "assets": assets,
            "auto_download": auto,
            "error": inner.error,
            "progress": {
                "running": inner.running,
                "automatic": inner.automatic,
                "current": inner.current,
                "done": inner.done,
                "total": inner.total,
                "fraction": fraction,
            },
        })
    }

    /// Starts the one-at-a-time worker unless it is already running or nothing is missing.
    ///
    /// Returns whether a worker was started. `automatic` marks the first-run download so the
    /// interface can show a discreet notice instead of a progress panel someone opened.
    fn start_download(self: &Arc<Self>, automatic: bool) -> Result<bool, String> {
        let missing = self.missing_assets();
        if missing.is_empty() {
            return Ok(false);
        }
        let mut inner = self.lock();
        if inner.running {
            return Ok(false);
        }
        inner.running = true;
        inner.automatic = automatic;
        inner.error = None;
        inner.done = 0;
        inner.total = missing.len();
        inner.current = missing.first().map(|asset| asset.surface.key());
        let hub = Arc::clone(self);
        inner.worker = Some(std::thread::spawn(move || run_downloads(hub, missing)));
        Ok(true)
    }

    /// Deletes every cached map and returns the bytes freed.
    pub fn remove_all(&self) -> Result<u64, String> {
        if self.lock().running {
            return Err(
                "hay una descarga de texturas en curso; espera a que termine de descargar"
                    .to_string(),
            );
        }
        let dir = self.cache.dir();
        let freed = directory_size(dir);
        if dir.is_dir() {
            std::fs::remove_dir_all(dir)
                .map_err(|error| format!("no se pudo vaciar {}: {error}", dir.display()))?;
        }
        Ok(freed)
    }

    /// First-run download: starts the worker in the background when the setting allows it and
    /// something is missing. It never waits for the network.
    pub fn start_on_launch(self: &Arc<Self>) -> bool {
        if !(self.auto_download)() || self.missing_assets().is_empty() {
            return false;
        }
        let started = self.start_download(true).unwrap_or(false);
        if started {
            tracing::info!("descargando las texturas fotográficas en segundo plano");
        }
        started
    }

    /// Waits until the download worker has nothing left (used by the tests).
    pub fn wait_for_idle(&self) {
        loop {
            let handle = self.lock().worker.take();
            match handle {
                Some(handle) => {
                    let _ = handle.join();
                }
                None => {
                    let mut inner = self.lock();
                    inner.running = false;
                    inner.current = None;
                    return;
                }
            }
        }
    }
}

fn run_downloads(hub: Arc<TexturesHub>, assets: Vec<&'static PhotoAsset>) {
    for asset in assets {
        hub.lock().current = Some(asset.surface.key());
        match hub.fetcher.fetch(asset, &hub.cache) {
            Ok(()) => {
                hub.lock().done += 1;
            }
            Err(error) => {
                let mut inner = hub.lock();
                inner.error = Some(format!("{}: {error}", asset.surface.label()));
                inner.running = false;
                inner.current = None;
                return;
            }
        }
    }
    let mut inner = hub.lock();
    inner.running = false;
    inner.current = None;
    inner.done = inner.total;
}

fn directory_size(dir: &Path) -> u64 {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    entries
        .flatten()
        .map(|entry| match entry.metadata() {
            Ok(meta) if meta.is_dir() => directory_size(&entry.path()),
            Ok(meta) => meta.len(),
            Err(_) => 0,
        })
        .sum()
}

/// Texture endpoints served by the local HTTP server.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TexturesRoute {
    Status,
    Download,
    Remove,
}

pub fn route_for(method: &str, path: &str) -> Option<TexturesRoute> {
    match (method, path) {
        ("GET", "/api/textures/status") => Some(TexturesRoute::Status),
        ("POST", "/api/textures/download") => Some(TexturesRoute::Download),
        ("POST", "/api/textures/remove") => Some(TexturesRoute::Remove),
        _ => None,
    }
}

pub fn handle(
    stream: &mut std::net::TcpStream,
    hub: &Arc<TexturesHub>,
    route: TexturesRoute,
    _req: &HttpRequest,
) -> std::io::Result<()> {
    let (status, body) = respond(hub, route);
    write_json_response(stream, status, &body)
}

pub fn respond(hub: &Arc<TexturesHub>, route: TexturesRoute) -> (u16, Value) {
    match route {
        TexturesRoute::Status => (200, hub.status_view()),
        TexturesRoute::Download => match hub.start_download(false) {
            Ok(started) => (
                200,
                json!({
                    "ok": true,
                    "started": started,
                    "missing": hub.missing_assets().len(),
                }),
            ),
            Err(error) => error_response(409, "download_rejected", error),
        },
        TexturesRoute::Remove => match hub.remove_all() {
            Ok(freed) => (
                200,
                json!({
                    "ok": true,
                    "freed_bytes": freed,
                    "freed_human": human_bytes(freed),
                }),
            ),
            Err(error) => error_response(409, "remove_rejected", error),
        },
    }
}

fn error_response(status: u16, code: &str, message: String) -> (u16, Value) {
    (
        status,
        json!({ "ok": false, "error": code, "message": message }),
    )
}

static GLOBAL_TEXTURES_HUB: std::sync::OnceLock<Arc<TexturesHub>> = std::sync::OnceLock::new();

/// The process-wide hub rooted at the user's cache.
pub fn global() -> &'static Arc<TexturesHub> {
    GLOBAL_TEXTURES_HUB.get_or_init(TexturesHub::open_default)
}

/// True when the already-initialized global textures hub is actively downloading.
pub fn global_is_downloading() -> bool {
    GLOBAL_TEXTURES_HUB
        .get()
        .is_some_and(|hub| hub.lock().running)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc::{channel, Receiver, Sender};
    use tempfile::TempDir;

    /// Deterministic fetcher: writes the maps a real download would leave in the cache, can hold
    /// one entry until the test releases it and can fail a chosen entry.
    struct StubFetcher {
        calls: Mutex<Vec<&'static str>>,
        fail: Option<&'static str>,
        hold: Option<(&'static str, Mutex<Receiver<()>>)>,
    }

    impl StubFetcher {
        fn new() -> Self {
            Self {
                calls: Mutex::new(Vec::new()),
                fail: None,
                hold: None,
            }
        }

        fn failing(id: &'static str) -> Self {
            Self {
                fail: Some(id),
                ..Self::new()
            }
        }

        fn holding(id: &'static str) -> (Arc<Self>, Sender<()>) {
            let (sender, receiver) = channel();
            let fetcher = Arc::new(Self {
                hold: Some((id, Mutex::new(receiver))),
                ..Self::new()
            });
            (fetcher, sender)
        }

        fn call_count(&self) -> usize {
            self.calls.lock().unwrap().len()
        }
    }

    impl TextureFetcher for StubFetcher {
        fn fetch(&self, asset: &PhotoAsset, cache: &PhotoTextureCache) -> Result<(), String> {
            self.calls.lock().unwrap().push(asset.id);
            if let Some((held, receiver)) = &self.hold {
                if *held == asset.id {
                    let _ = receiver.lock().unwrap().recv();
                }
            }
            if self.fail == Some(asset.id) {
                return Err("sin red".to_string());
            }
            let dir = cache.asset_dir(asset);
            std::fs::create_dir_all(&dir).map_err(|error| error.to_string())?;
            std::fs::write(cache.color_path(asset), b"color").map_err(|e| e.to_string())?;
            if let Some(path) = cache.normal_path(asset) {
                std::fs::write(path, b"normal").map_err(|e| e.to_string())?;
            }
            if let Some(path) = cache.detail_path(asset) {
                std::fs::write(path, b"detail").map_err(|e| e.to_string())?;
            }
            Ok(())
        }
    }

    struct TestHub {
        hub: Arc<TexturesHub>,
        fetcher: Arc<StubFetcher>,
        dir: TempDir,
    }

    impl TestHub {
        fn new(auto: bool) -> Self {
            Self::with_fetcher(Arc::new(StubFetcher::new()), auto)
        }

        fn with_fetcher(fetcher: Arc<StubFetcher>, auto: bool) -> Self {
            let dir = tempfile::tempdir().unwrap();
            let hub = TexturesHub::with_fetcher(
                PhotoTextureCache::new(dir.path()),
                fetcher.clone(),
                Arc::new(move || auto),
            );
            Self { hub, fetcher, dir }
        }

        fn get(&self, path: &str) -> (u16, Value) {
            let route = route_for("GET", path).expect("route must exist");
            respond(&self.hub, route)
        }

        fn post(&self, path: &str) -> (u16, Value) {
            let route = route_for("POST", path).expect("route must exist");
            respond(&self.hub, route)
        }

        fn fill_cache(&self) {
            for asset in &PHOTO_TEXTURES {
                let dir = self.hub.cache().asset_dir(asset);
                std::fs::create_dir_all(&dir).unwrap();
                std::fs::write(self.hub.cache().color_path(asset), b"color").unwrap();
                if let Some(path) = self.hub.cache().normal_path(asset) {
                    std::fs::write(path, b"normal").unwrap();
                }
                if let Some(path) = self.hub.cache().detail_path(asset) {
                    std::fs::write(path, b"detail").unwrap();
                }
            }
        }
    }

    #[test]
    fn routes_cover_the_three_texture_endpoints_and_nothing_else() {
        for (method, path) in [
            ("GET", "/api/textures/status"),
            ("POST", "/api/textures/download"),
            ("POST", "/api/textures/remove"),
        ] {
            assert!(
                route_for(method, path).is_some(),
                "{method} {path} must route"
            );
        }
        assert!(route_for("POST", "/api/textures/status").is_none());
        assert!(route_for("GET", "/api/textures/download").is_none());
        assert!(route_for("GET", "/api/regions/status").is_none());
    }

    #[test]
    fn status_reports_the_manifest_sources_and_the_expected_size_before_any_download() {
        let test = TestHub::new(true);
        let (status, body) = test.get("/api/textures/status");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["total"], PHOTO_TEXTURES.len());
        assert_eq!(body["downloaded"], 0);
        assert_eq!(body["missing"], PHOTO_TEXTURES.len());
        assert_eq!(body["expected_bytes"], EXPECTED_TEXTURE_BYTES);
        assert_eq!(body["expected_human"], "≈ 18 MB");
        assert_eq!(body["bytes"], 0);
        assert_eq!(body["auto_download"], true);
        assert_eq!(body["progress"]["running"], false);
        assert_eq!(body["progress"]["fraction"], 0.0);
        assert_eq!(
            body["assets"].as_array().unwrap().len(),
            PHOTO_TEXTURES.len()
        );
        let sources = body["sources"].as_array().unwrap();
        assert_eq!(sources.len(), 2, "ambientCG and Poly Haven: {sources:?}");
        for source in sources {
            assert_eq!(source["license"], "CC0-1.0");
            assert!(source["name"].as_str().is_some());
        }
        assert!(sources.iter().any(|source| source["name"] == "Poly Haven"));
        assert!(sources.iter().any(|source| source["name"] == "ambientCG"));
    }

    #[test]
    fn a_download_fills_the_cache_and_reports_its_progress() {
        let (fetcher, release) = StubFetcher::holding(PHOTO_TEXTURES[0].id);
        let test = TestHub::with_fetcher(fetcher, true);
        let (status, body) = test.post("/api/textures/download");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["started"], true);
        assert_eq!(body["missing"], PHOTO_TEXTURES.len());

        let (_, progress) = test.get("/api/textures/status");
        assert_eq!(progress["progress"]["running"], true);
        assert_eq!(
            progress["progress"]["current"],
            PHOTO_TEXTURES[0].surface.key()
        );
        assert_eq!(progress["progress"]["done"], 0);
        assert_eq!(progress["progress"]["total"], PHOTO_TEXTURES.len());

        release.send(()).unwrap();
        test.hub.wait_for_idle();

        let (_, done) = test.get("/api/textures/status");
        assert_eq!(done["progress"]["running"], false);
        assert_eq!(done["progress"]["fraction"], 1.0);
        assert_eq!(done["downloaded"], PHOTO_TEXTURES.len());
        assert_eq!(done["missing"], 0);
        assert!(done["bytes"].as_u64().unwrap() > 0);
        assert_eq!(test.fetcher.call_count(), PHOTO_TEXTURES.len());
    }

    #[test]
    fn a_download_already_running_is_not_started_twice() {
        let (fetcher, release) = StubFetcher::holding(PHOTO_TEXTURES[0].id);
        let test = TestHub::with_fetcher(fetcher, true);
        assert_eq!(test.post("/api/textures/download").1["started"], true);
        let (status, body) = test.post("/api/textures/download");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["started"], false, "one transfer at a time");
        release.send(()).unwrap();
        test.hub.wait_for_idle();
    }

    #[test]
    fn a_failed_download_is_reported_and_can_be_retried() {
        let test =
            TestHub::with_fetcher(Arc::new(StubFetcher::failing(PHOTO_TEXTURES[1].id)), true);
        assert_eq!(test.post("/api/textures/download").1["started"], true);
        test.hub.wait_for_idle();

        let (_, status) = test.get("/api/textures/status");
        assert_eq!(status["progress"]["running"], false);
        assert_eq!(status["downloaded"], 1, "the first entry is in the cache");
        assert_eq!(status["missing"], PHOTO_TEXTURES.len() - 1);
        let error = status["error"]
            .as_str()
            .expect("the failure must be reported");
        assert!(error.contains("sin red"), "{error}");

        let (code, retry) = test.post("/api/textures/download");
        assert_eq!(code, 200);
        assert_eq!(retry["started"], true, "Reintentar starts the worker again");
        test.hub.wait_for_idle();
    }

    #[test]
    fn remove_deletes_the_texture_cache_and_reports_the_bytes_freed() {
        let test = TestHub::new(true);
        test.fill_cache();
        let (_, before) = test.get("/api/textures/status");
        assert_eq!(before["missing"], 0);

        let (status, body) = test.post("/api/textures/remove");
        assert_eq!(status, 200, "{body}");
        assert!(body["freed_bytes"].as_u64().unwrap() > 0);
        assert!(!test.dir.path().is_dir() || directory_size(test.dir.path()) == 0);

        let (_, after) = test.get("/api/textures/status");
        assert_eq!(after["downloaded"], 0);
        assert_eq!(after["bytes"], 0);
    }

    #[test]
    fn remove_is_refused_while_a_download_runs() {
        let (fetcher, release) = StubFetcher::holding(PHOTO_TEXTURES[0].id);
        let test = TestHub::with_fetcher(fetcher, true);
        assert_eq!(test.post("/api/textures/download").1["started"], true);
        let (status, body) = test.post("/api/textures/remove");
        assert_eq!(status, 409, "{body}");
        assert!(
            body["message"]
                .as_str()
                .unwrap()
                .contains("descarga de texturas"),
            "{body}"
        );
        release.send(()).unwrap();
        test.hub.wait_for_idle();
    }

    #[test]
    fn the_first_run_download_runs_in_the_background() {
        let test = TestHub::new(true);
        test.hub.start_on_launch();
        test.hub.wait_for_idle();
        let (_, status) = test.get("/api/textures/status");
        assert_eq!(status["downloaded"], PHOTO_TEXTURES.len());
        assert_eq!(status["progress"]["automatic"], true);
    }

    #[test]
    fn the_first_run_download_is_skipped_when_the_setting_is_off() {
        let test = TestHub::new(false);
        test.hub.start_on_launch();
        test.hub.wait_for_idle();
        let (_, status) = test.get("/api/textures/status");
        assert_eq!(status["downloaded"], 0);
        assert_eq!(test.fetcher.call_count(), 0);
    }

    #[test]
    fn a_complete_cache_is_not_downloaded_again_on_startup() {
        let test = TestHub::new(true);
        test.fill_cache();
        test.hub.start_on_launch();
        test.hub.wait_for_idle();
        assert_eq!(test.fetcher.call_count(), 0);
        let (_, status) = test.get("/api/textures/status");
        assert_eq!(status["missing"], 0);
    }
}
