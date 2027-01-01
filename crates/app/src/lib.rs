// SPDX-License-Identifier: AGPL-3.0-or-later

pub mod detect;
pub mod http;
pub mod regions;
mod security;
pub mod textures;

use crate::detect::detect_ac_tracks_dir;
use crate::http::{read_http_request, write_http_response, write_json_response, HttpRequest};
use terracorsa_core_geo::square::Squared;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::io;
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;
use terracorsa_core_geo::providers::http::{CurlHttpTransport, HttpTransport};
use terracorsa_core_geo::providers::spain::{mdt_lattice_tiles, mdt_tile_cache_key, PnoaWmsClient};
use terracorsa_core_geo::{
    mdt_tile_coverage, BoundingBox, ElevationDiskCache, GeoError, IgnMdtDataset, OrthoDiskCache,
    OrthoGridTile, OrthoPhotoRequest, OsmDiskCache, OverpassClient, SpainIgnProvider,
    ORTHO_FALLBACK_TILE_PX, ORTHO_GRID_TILE_PIXELS, PNOA_CACHE_TAG,
};
use terracorsa_pipeline::explain::{explain, preflight};
use terracorsa_pipeline::{
    normalize_horizon_km, peak_ram_key, BuildMode, BuildRequest, BuildSummary, CardLanguage,
    EstimateOptions, LocalDataAvailability, OrthoTileCoverage, OsmSource, PhotoResolution,
    PipelineError, PipelineRunner, ResourceEstimator, ResourceProfile, RouteStyle, SimTarget,
    SnapRouteRequest, StageSearchRequest, TimingBook, TrackModeSpec, TreeDensity,
};

pub mod preview_scene;
mod reuse;

pub const UI_INDEX_HTML: &str = include_str!("../ui/index.html");
pub const UI_APP_JS: &str = include_str!("../ui/app.js");
pub const UI_STYLE_CSS: &str = include_str!("../ui/style.css");

/// Default local HTTP port for TerraCorsa UI & CSP live cell streaming daemon.
pub const DEFAULT_DAEMON_PORT: u16 = 41077;

/// Native window control commands triggered by the custom titlebar via HTTP or WebView IPC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindowCommand {
    Minimize,
    ToggleMaximize,
    Close,
    Drag,
    Tray,
    Restore,
}

pub type WindowHandler = Arc<dyn Fn(WindowCommand) + Send + Sync>;

#[derive(Debug, Clone)]
struct LiveTrackContext {
    track_dir: PathBuf,
    origin_lat: f64,
    origin_lon: f64,
    online: bool,
    cell_size_m: f32,
    /// The profile the track was built with: its cells are generated on the same pool.
    profile: ResourceProfile,
}

#[derive(Debug)]
struct LiveDaemonState {
    active: bool,
    daemon_port: u16,
    active_slug: Option<String>,
    streamed_cells: usize,
    last_cell: Option<String>,
    tracks: HashMap<String, LiveTrackContext>,
}

impl Default for LiveDaemonState {
    fn default() -> Self {
        Self {
            active: false,
            daemon_port: DEFAULT_DAEMON_PORT,
            active_slug: None,
            streamed_cells: 0,
            last_cell: None,
            tracks: HashMap::new(),
        }
    }
}

fn live_daemon_state() -> &'static Mutex<LiveDaemonState> {
    static STATE: OnceLock<Mutex<LiveDaemonState>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(LiveDaemonState::default()))
}

/// Snapshot of live-daemon state used by the native system tray menu.
#[derive(Debug, Clone)]
pub struct LiveTraySnapshot {
    pub active: bool,
    pub daemon_port: u16,
    pub streamed_cells: usize,
    pub active_slug: Option<String>,
    pub tracks_dir: PathBuf,
}

type TrayRefreshCallback = Arc<dyn Fn() + Send + Sync>;

fn tray_refresh_slot() -> &'static Mutex<Option<TrayRefreshCallback>> {
    static SLOT: OnceLock<Mutex<Option<TrayRefreshCallback>>> = OnceLock::new();
    SLOT.get_or_init(|| Mutex::new(None))
}

/// Registers a callback invoked whenever live daemon state changes so the native system tray menu refreshes.
pub fn register_tray_refresh(cb: TrayRefreshCallback) {
    if let Ok(mut guard) = tray_refresh_slot().lock() {
        *guard = Some(cb);
    }
}

fn notify_tray_refresh() {
    let cb = tray_refresh_slot().lock().ok().and_then(|g| g.clone());
    if let Some(cb) = cb {
        cb();
    }
}

/// Returns a consistent snapshot of the live daemon and active track directory for the system tray.
pub fn live_tray_snapshot() -> LiveTraySnapshot {
    let guard = live_daemon_state()
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let tracks_dir = guard
        .active_slug
        .as_ref()
        .and_then(|slug| guard.tracks.get(slug))
        .map(|ctx| ctx.track_dir.clone())
        .unwrap_or_else(detect_ac_tracks_dir);
    LiveTraySnapshot {
        active: guard.active,
        daemon_port: guard.daemon_port,
        streamed_cells: guard.streamed_cells,
        active_slug: guard.active_slug.clone(),
        tracks_dir,
    }
}

/// Toggles the CSP Live Streaming daemon active flag and notifies any attached tray menu.
pub fn toggle_live_daemon_active() -> bool {
    let active = if let Ok(mut guard) = live_daemon_state().lock() {
        guard.active = !guard.active;
        guard.active
    } else {
        false
    };
    notify_tray_refresh();
    active
}

/// Records the bound local HTTP port so `/api/info`, `/api/live/status`, and `cell_manifest.json`
/// advertise the active daemon URL.
pub fn set_live_daemon_port(port: u16) {
    if let Ok(mut guard) = live_daemon_state().lock() {
        guard.daemon_port = port;
    }
    notify_tray_refresh();
}

fn current_daemon_url() -> (u16, String) {
    let port = live_daemon_state()
        .lock()
        .map(|g| g.daemon_port)
        .unwrap_or(DEFAULT_DAEMON_PORT);
    (port, format!("http://127.0.0.1:{port}"))
}

#[derive(Debug, Serialize)]
struct InfoResponse {
    logical_cores: usize,
    default_ac_tracks_dir: String,
    config_dir: String,
    cache_dir: String,
    daemon_port: u16,
    daemon_url: String,
    version: &'static str,
}

#[derive(Debug, Serialize)]
struct LiveStatusResponse {
    active: bool,
    daemon_port: u16,
    daemon_url: String,
    active_slug: Option<String>,
    streamed_cells: usize,
    last_cell: Option<String>,
    registered_tracks: usize,
}

#[derive(Debug, Deserialize)]
struct LiveActivateRequest {
    #[serde(default = "default_live_slug")]
    slug: String,
    #[serde(default = "default_live_mode")]
    mode: String,
    #[serde(default = "default_live_profile")]
    profile: String,
    #[serde(default = "default_sim")]
    sim: String,
    #[serde(default)]
    online: bool,
    bbox: Option<[f64; 4]>,
    #[serde(default)]
    waypoints: Vec<[f64; 2]>,
    ac_tracks_dir: Option<String>,
    #[serde(default)]
    grid_slots: Option<usize>,
    #[serde(default = "default_minimize_to_tray")]
    minimize_to_tray: bool,
    #[serde(default = "default_skip_build_if_cached")]
    build_track: bool,
    #[serde(default)]
    route_style: String,
    /// Name the user wrote for the card; the slug is only the folder name.
    #[serde(default)]
    name: Option<String>,
    /// Whether the card carries city, tags and description; the TerraCorsa credit always goes in.
    #[serde(default = "default_card_metadata")]
    include_metadata: bool,
    /// Language of the card's readable text.
    #[serde(default)]
    lang: CardLanguage,
}

fn default_live_slug() -> String {
    "terracorsa_live_track".to_string()
}

fn default_live_mode() -> String {
    "rally".to_string()
}

fn default_live_profile() -> String {
    "fast".to_string()
}

const fn default_minimize_to_tray() -> bool {
    true
}

const fn default_skip_build_if_cached() -> bool {
    true
}

#[derive(Debug, Serialize)]
struct LiveActivateResponse {
    ok: bool,
    status: LiveStatusResponse,
    summary: Option<BuildSummary>,
}

#[derive(Debug, Serialize)]
struct LiveCellResponse {
    ok: bool,
    slug: String,
    gx: i32,
    gz: i32,
    file: String,
    cached: bool,
    vertex_count: usize,
}

#[derive(Debug, Deserialize)]
struct EstimateApiRequest {
    min_lat: f64,
    min_lon: f64,
    max_lat: f64,
    max_lon: f64,
    /// The route as the editor already snapped it to the road (lat/lon along the polyline), so
    /// the estimate knows which terrain tiles the box will really ask the IGN for. Empty when the
    /// user has not drawn a route.
    #[serde(default)]
    route: Vec<[f64; 2]>,
    /// Build mode (`stage` or `free_roam`): a free roam builds the whole box in detail and takes
    /// far more memory than a stage of the same box.
    #[serde(default)]
    mode: Option<String>,
    #[serde(default)]
    photo_resolution: Option<PhotoResolution>,
    #[serde(default)]
    tree_density: Option<TreeDensity>,
    #[serde(default)]
    horizon_km: Option<u32>,
    #[serde(default)]
    cache_ortho: Option<bool>,
    #[serde(default)]
    cache_elevation: Option<bool>,
}

#[derive(Debug, Deserialize)]
struct BuildApiRequest {
    slug: String,
    mode: String,
    profile: String,
    #[serde(default = "default_sim")]
    sim: String,
    #[serde(default)]
    live_csp: bool,
    #[serde(default = "default_online")]
    online: bool,
    bbox: [f64; 4],
    #[serde(default)]
    waypoints: Vec<[f64; 2]>,
    ac_tracks_dir: Option<String>,
    #[serde(default)]
    grid_slots: Option<usize>,
    #[serde(default)]
    custom_spawn: Option<[f64; 4]>,
    #[serde(default)]
    route_style: String,
    /// Set only when the user chose a flat track after the "no elevation data" dialog.
    #[serde(default)]
    allow_flat_terrain: bool,
    #[serde(default)]
    photo_resolution: Option<PhotoResolution>,
    #[serde(default)]
    tree_density: Option<TreeDensity>,
    #[serde(default)]
    horizon_km: Option<u32>,
    #[serde(default)]
    cache_ortho: Option<bool>,
    #[serde(default)]
    cache_elevation: Option<bool>,
    /// Complete OSM with the IGN's official road network; `None` follows the saved setting.
    #[serde(default)]
    official_roads: Option<bool>,
    /// Complete OSM's buildings out of the Catastro; `None` follows the saved setting.
    #[serde(default)]
    fill_catastro_buildings: Option<bool>,
    /// Experimental: single surface mesh per tile; `None` follows the saved setting.
    #[serde(default)]
    surface_core: Option<bool>,
    /// Name the user wrote for the card; the slug is only the folder name.
    #[serde(default)]
    name: Option<String>,
    /// Whether the card carries city, tags and description; the TerraCorsa credit always goes in.
    #[serde(default = "default_card_metadata")]
    include_metadata: bool,
    /// Language of the card's readable text.
    #[serde(default)]
    lang: CardLanguage,
}

fn default_card_metadata() -> bool {
    true
}

fn default_sim() -> String {
    "ac".to_string()
}

fn default_online() -> bool {
    true
}

#[derive(Debug, Serialize)]
struct GeocodeResult {
    display_name: String,
    lat: f64,
    lon: f64,
    bbox: [f64; 4],
    source: String,
}

#[derive(Debug, Serialize)]
struct ErrorResponse {
    error: String,
}

pub fn start_server(bind_addr: &str) -> io::Result<(TcpListener, SocketAddr)> {
    let listener = TcpListener::bind(bind_addr)?;
    let addr = listener.local_addr()?;
    Ok((listener, addr))
}

pub fn serve_forever(listener: TcpListener) -> io::Result<()> {
    serve_forever_with_window(listener, None)
}

pub fn serve_forever_with_window(
    listener: TcpListener,
    window_handler: Option<WindowHandler>,
) -> io::Result<()> {
    for stream in listener.incoming() {
        match stream {
            Ok(mut s) => {
                let handler = window_handler.clone();
                std::thread::spawn(move || {
                    let _ = handle_connection_with_window(&mut s, handler.as_ref());
                });
            }
            Err(e) => {
                tracing::warn!("TCP accept error: {}", e);
            }
        }
    }
    Ok(())
}

pub fn handle_connection(stream: &mut TcpStream) -> io::Result<()> {
    handle_connection_with_window(stream, None)
}

pub fn handle_connection_with_window(
    stream: &mut TcpStream,
    window_handler: Option<&WindowHandler>,
) -> io::Result<()> {
    handle_connection_with_hub(stream, window_handler, regions::global())
}

pub fn handle_connection_with_hub(
    stream: &mut TcpStream,
    window_handler: Option<&WindowHandler>,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    // Every journal line goes to the daily file of its own day as it is recorded: a run closed
    // halfway keeps what it already did, and the file changes by itself at midnight.
    terracorsa_pipeline::journal::set_daily_log_dir(regions_hub.config_dir());
    let Some(req) = read_http_request(stream)? else {
        return Ok(());
    };

    // Only this app's own page may drive the server, whichever page is open in the browser.
    if !security::authorize(&req, stream.local_addr().ok()) {
        return write_http_response(stream, 403, "Forbidden", "text/plain", b"Forbidden");
    }

    if req.method == "OPTIONS" {
        return write_http_response(stream, 200, "OK", "text/plain", b"");
    }

    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/") | ("GET", "/index.html") => {
            let page = UI_INDEX_HTML
                .replace(security::INDEX_TOKEN_PLACEHOLDER, security::session_token());
            write_http_response(stream, 200, "OK", "text/html; charset=utf-8", page.as_bytes())
        }
        ("GET", "/app.js") => write_http_response(
            stream,
            200,
            "OK",
            "application/javascript; charset=utf-8",
            UI_APP_JS.as_bytes(),
        ),
        ("GET", "/style.css") => write_http_response(
            stream,
            200,
            "OK",
            "text/css; charset=utf-8",
            UI_STYLE_CSS.as_bytes(),
        ),
        ("GET", "/api/info") => {
            let cores = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(4);
            let (daemon_port, daemon_url) = current_daemon_url();
            let info = InfoResponse {
                logical_cores: cores,
                default_ac_tracks_dir: detect_ac_tracks_dir().to_string_lossy().into_owned(),
                config_dir: regions_hub.config_dir().to_string_lossy().into_owned(),
                cache_dir: regions_hub.cache_dir().to_string_lossy().into_owned(),
                daemon_port,
                daemon_url,
                version: env!("CARGO_PKG_VERSION"),
            };
            write_json_response(stream, 200, &info)
        }
        ("GET", "/api/geocode") => handle_geocode(stream, &req),
        ("POST", "/api/open-url") => handle_open_url(stream, &req),
        ("POST", "/api/open-folder") => handle_open_folder(stream, &req, regions_hub),
        ("GET", "/api/progress") => {
            write_json_response(stream, 200, &terracorsa_pipeline::current_progress())
        }
        ("GET", "/api/log/location") => handle_log_location(stream, regions_hub),
        ("POST", "/api/estimate") => handle_estimate(stream, &req, regions_hub),
        ("POST", "/api/snap-route") => handle_snap_route(stream, &req, regions_hub),
        ("POST", "/api/stage-search") => handle_stage_search(stream, &req, regions_hub),
        ("POST", "/api/preview") => {
            handle_build(stream, &req, BuildAction::PreviewOnly, regions_hub)
        }
        ("GET", "/api/preview/scene.bin") => handle_preview_scene_bin(stream, &req),
        ("GET", "/api/preview/texture") => handle_preview_texture(stream, &req),
        ("POST", "/api/preview/ortho/retry") => handle_ortho_retry(stream, &req, regions_hub),
        ("POST", "/api/build") | ("POST", "/api/generate") => {
            handle_build(stream, &req, BuildAction::BuildToTemp, regions_hub)
        }
        ("POST", "/api/install") => {
            handle_build(stream, &req, BuildAction::InstallToAc, regions_hub)
        }
        ("GET", "/api/live/status") => handle_live_status(stream),
        ("POST", "/api/live/activate") => handle_live_activate(stream, &req, window_handler, regions_hub),
        ("GET", "/api/live/cell") => handle_live_cell(stream, &req, regions_hub),
        ("POST" | "GET", "/api/window/minimize") => {
            handle_window_cmd(stream, window_handler, WindowCommand::Minimize)
        }
        ("POST" | "GET", "/api/window/maximize") => {
            handle_window_cmd(stream, window_handler, WindowCommand::ToggleMaximize)
        }
        ("POST" | "GET", "/api/window/close") => {
            handle_window_cmd(stream, window_handler, WindowCommand::Close)
        }
        ("POST" | "GET", "/api/window/drag") => {
            handle_window_cmd(stream, window_handler, WindowCommand::Drag)
        }
        ("POST" | "GET", "/api/window/tray") => {
            handle_window_cmd(stream, window_handler, WindowCommand::Tray)
        }
        ("POST" | "GET", "/api/window/restore") => {
            handle_window_cmd(stream, window_handler, WindowCommand::Restore)
        }
        (method, path) => match regions::route_for(method, path) {
            Some(route) => regions::handle(stream, regions_hub, route, &req),
            None => match textures::route_for(method, path) {
                Some(route) => textures::handle(stream, textures::global(), route, &req),
                None => write_http_response(stream, 404, "Not Found", "text/plain", b"Not Found"),
            },
        },
    }
}

fn handle_window_cmd(
    stream: &mut TcpStream,
    window_handler: Option<&WindowHandler>,
    cmd: WindowCommand,
) -> io::Result<()> {
    #[derive(Serialize)]
    struct WindowAck {
        ok: bool,
        headless: bool,
    }
    let headless = if let Some(handler) = window_handler {
        handler(cmd);
        false
    } else {
        true
    };
    write_json_response(stream, 200, &WindowAck { ok: true, headless })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BuildAction {
    PreviewOnly,
    BuildToTemp,
    InstallToAc,
}

fn decode_query_param(query: &str, key: &str) -> Option<String> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key {
                return Some(percent_decode(v));
            }
        }
    }
    None
}

pub(crate) fn percent_decode(s: &str) -> String {
    let mut out = Vec::with_capacity(s.len());
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b'%' if i + 2 < bytes.len() => {
                if let (Some(h), Some(l)) = (
                    (bytes[i + 1] as char).to_digit(16),
                    (bytes[i + 2] as char).to_digit(16),
                ) {
                    out.push(((h << 4) | l) as u8);
                    i += 3;
                } else {
                    out.push(bytes[i]);
                    i += 1;
                }
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn percent_encode(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else if b == b' ' {
            out.push('+');
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

fn clamp_town_bbox(lat: f64, lon: f64, raw_bbox: Option<[f64; 4]>) -> [f64; 4] {
    if let Some([min_lat, min_lon, max_lat, max_lon]) = raw_bbox {
        let d_lat = (max_lat - min_lat).abs();
        let d_lon = (max_lon - min_lon).abs();
        // Keep town/street preview boxes within a comfortable ~1.2km - 3km span
        if (0.004..=0.035).contains(&d_lat) && (0.004..=0.045).contains(&d_lon) {
            return [min_lat, min_lon, max_lat, max_lon];
        }
    }
    [lat - 0.006, lon - 0.008, lat + 0.006, lon + 0.008]
}

/// First part of a Nominatim display name, lowercased and without accents, used to spot repeats.
fn normalized_place_name(display_name: &str) -> String {
    let first = display_name.split(',').next().unwrap_or(display_name);
    let folded: String = first
        .trim()
        .to_lowercase()
        .chars()
        .map(|c| match c {
            'á' | 'à' | 'ä' | 'â' | 'ã' => 'a',
            'é' | 'è' | 'ë' | 'ê' => 'e',
            'í' | 'ì' | 'ï' | 'î' => 'i',
            'ó' | 'ò' | 'ö' | 'ô' | 'õ' => 'o',
            'ú' | 'ù' | 'ü' | 'û' => 'u',
            'ñ' => 'n',
            'ç' => 'c',
            other => other,
        })
        .filter(|c| c.is_alphanumeric() || c.is_whitespace())
        .collect();
    folded.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn distance_km_between(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let to_rad = |degrees: f64| degrees.to_radians();
    let d_lat = to_rad(lat2 - lat1);
    let d_lon = to_rad(lon2 - lon1);
    let a = (d_lat / 2.0).sin().squared()
        + to_rad(lat1).cos() * to_rad(lat2).cos() * (d_lon / 2.0).sin().squared();
    2.0 * 6371.0 * a.sqrt().atan2((1.0 - a).sqrt())
}

/// Drops a second Nominatim hit for the same place, keeping the more detailed display name.
///
/// Nominatim can return the same village once with a postcode and once without it; two different
/// places that share a name are kept when they are more than 2 km apart.
fn dedupe_geocode_results(results: Vec<GeocodeResult>) -> Vec<GeocodeResult> {
    let mut kept: Vec<GeocodeResult> = Vec::with_capacity(results.len());
    for item in results {
        let name = normalized_place_name(&item.display_name);
        let duplicate = kept.iter().position(|other| {
            normalized_place_name(&other.display_name) == name
                && distance_km_between(other.lat, other.lon, item.lat, item.lon) < 2.0
        });
        match duplicate {
            Some(index) if item.display_name.len() > kept[index].display_name.len() => {
                kept[index] = item;
            }
            Some(_) => {}
            None => kept.push(item),
        }
    }
    kept
}

fn handle_geocode(stream: &mut TcpStream, req: &HttpRequest) -> io::Result<()> {
    let query = decode_query_param(&req.query, "q")
        .unwrap_or_default()
        .trim()
        .to_string();
    if query.is_empty() {
        return write_json_response(stream, 200, &Vec::<GeocodeResult>::new());
    }

    let transport = CurlHttpTransport {
        connect_timeout: Duration::from_secs(4),
        max_time: Duration::from_secs(8),
        user_agent: format!(
            "TerraCorsa/{} (AGPL-3.0-or-later; local desktop track generator)",
            env!("CARGO_PKG_VERSION")
        ),
    };

    let encoded = percent_encode(&query);
    let urls = [
        format!(
            "https://nominatim.openstreetmap.org/search?format=jsonv2&limit=6&countrycodes=es&q={encoded}"
        ),
        format!("https://nominatim.openstreetmap.org/search?format=jsonv2&limit=6&q={encoded}"),
    ];

    for url in &urls {
        if let Ok(resp) = transport.get(url) {
            if (200..300).contains(&resp.status) {
                if let Ok(items) = serde_json::from_slice::<Vec<serde_json::Value>>(&resp.body) {
                    if !items.is_empty() {
                        let mapped: Vec<GeocodeResult> = items
                            .into_iter()
                            .filter_map(|item| {
                                let display_name = item.get("display_name")?.as_str()?.to_string();
                                let lat = item.get("lat")?.as_str()?.parse::<f64>().ok()?;
                                let lon = item.get("lon")?.as_str()?.parse::<f64>().ok()?;
                                let raw_bb = item.get("boundingbox").and_then(|arr| {
                                    let a = arr.as_array()?;
                                    if a.len() == 4 {
                                        let s = a[0].as_str()?.parse::<f64>().ok()?;
                                        let n = a[1].as_str()?.parse::<f64>().ok()?;
                                        let w = a[2].as_str()?.parse::<f64>().ok()?;
                                        let e = a[3].as_str()?.parse::<f64>().ok()?;
                                        Some([s, w, n, e])
                                    } else {
                                        None
                                    }
                                });
                                Some(GeocodeResult {
                                    display_name,
                                    lat,
                                    lon,
                                    bbox: clamp_town_bbox(lat, lon, raw_bb),
                                    source: "nominatim".to_string(),
                                })
                            })
                            .collect();
                        let mapped = dedupe_geocode_results(mapped);
                        if !mapped.is_empty() {
                            return write_json_response(stream, 200, &mapped);
                        }
                    }
                }
            }
        }
    }

    // Offline / fallback Spanish towns & mountain passes dictionary
    let lower = query.to_ascii_lowercase();
    let presets = [
        (
            "Navacerrada, Sierra de Guadarrama, Madrid, España",
            40.7302,
            -4.0155,
        ),
        (
            "Puerto de Navacerrada, Madrid/Segovia, España",
            40.7830,
            -4.0070,
        ),
        ("Ronda, Málaga, Andalucía, España", 36.7423, -5.1671),
        (
            "Potes, Picos de Europa, Cantabria, España",
            43.1536,
            -4.6231,
        ),
        ("Cercedilla, Comunidad de Madrid, España", 40.7418, -4.0586),
        ("Madrid (Paseo de la Castellana), España", 40.4340, -3.6900),
        (
            "Granada (Albaicín / Sierra Nevada), España",
            37.1773,
            -3.5986,
        ),
        (
            "Toledo (Casco Histórico), Castilla-La Mancha, España",
            39.8571,
            -4.0245,
        ),
        (
            "Segovia (Acueducto), Castilla y León, España",
            40.9481,
            -4.1184,
        ),
        ("Jaca, Pirineos, Huesca, Aragón, España", 42.5702, -0.5499),
        (
            "Cangas de Onís / Covadonga, Asturias, España",
            43.3508,
            -5.1281,
        ),
        ("Bilbao, Vizcaya, País Vasco, España", 43.2630, -2.9350),
        ("Valencia, Comunidad Valenciana, España", 39.4699, -0.3763),
        ("Sevilla, Andalucía, España", 37.3891, -5.9845),
        ("Barcelona (Montjuïc), Cataluña, España", 41.3636, 2.1583),
    ];

    let fallback: Vec<GeocodeResult> = presets
        .iter()
        .filter(|(name, _, _)| name.to_ascii_lowercase().contains(&lower))
        .map(|(name, lat, lon)| GeocodeResult {
            display_name: (*name).to_string(),
            lat: *lat,
            lon: *lon,
            bbox: clamp_town_bbox(*lat, *lon, None),
            source: "offline-preset".to_string(),
        })
        .collect();

    write_json_response(stream, 200, &fallback)
}

fn handle_open_url(stream: &mut TcpStream, req: &HttpRequest) -> io::Result<()> {
    #[derive(Deserialize)]
    struct OpenUrlRequest {
        url: String,
    }
    #[derive(Serialize)]
    struct OpenUrlAck {
        ok: bool,
        url: String,
    }
    let parsed: OpenUrlRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };
    let trimmed = parsed.url.trim();
    if !trimmed.starts_with("https://") && !trimmed.starts_with("http://") {
        return write_json_response(
            stream,
            400,
            &ErrorResponse {
                error: "Only http:// and https:// URLs are allowed".to_string(),
            },
        );
    }
    detect::open_external_url(trimmed);
    write_json_response(
        stream,
        200,
        &OpenUrlAck {
            ok: true,
            url: trimmed.to_string(),
        },
    )
}

fn resolve_open_folder_target(kind: &str, regions_hub: &regions::RegionsHub) -> Result<PathBuf, &'static str> {
    match kind.trim() {
        "cache" => Ok(regions_hub.cache_dir().to_path_buf()),
        "logs" => Ok(terracorsa_pipeline::journal::log_dir(
            regions_hub.config_dir(),
        )),
        "config" => Ok(regions_hub.config_dir().to_path_buf()),
        "ac_tracks" => Ok(detect_ac_tracks_dir()),
        _ => Err("Unknown folder kind; expected cache, logs, config, or ac_tracks"),
    }
}

fn handle_open_folder(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    #[derive(Deserialize)]
    struct OpenFolderRequest {
        kind: String,
    }
    #[derive(Serialize)]
    struct OpenFolderAck {
        ok: bool,
        kind: String,
        path: String,
    }
    let parsed: OpenFolderRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };
    let target = match resolve_open_folder_target(&parsed.kind, regions_hub) {
        Ok(path) => path,
        Err(message) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: message.to_string(),
                },
            );
        }
    };
    if parsed.kind.trim() != "ac_tracks" {
        let _ = std::fs::create_dir_all(&target);
    }
    if !target.is_dir() {
        return write_json_response(
            stream,
            404,
            &ErrorResponse {
                error: format!("Folder does not exist yet: {}", target.display()),
            },
        );
    }
    detect::open_folder(&target);
    write_json_response(
        stream,
        200,
        &OpenFolderAck {
            ok: true,
            kind: parsed.kind,
            path: target.to_string_lossy().into_owned(),
        },
    )
}

fn preview_scene_for(
    stream: &mut TcpStream,
    req: &HttpRequest,
) -> Option<std::sync::Arc<terracorsa_pipeline::PreviewScene>> {
    let id = decode_query_param(&req.query, "id").and_then(|raw| raw.parse::<u64>().ok());
    let Some(id) = id else {
        let _ = write_http_response(
            stream,
            400,
            "Bad Request",
            "text/plain; charset=utf-8",
            b"missing preview scene id",
        );
        return None;
    };
    let scene = preview_scene::get(id);
    if scene.is_none() {
        let _ = write_http_response(
            stream,
            404,
            "Not Found",
            "text/plain; charset=utf-8",
            b"preview scene expired; generate the preview again",
        );
    }
    scene
}

/// Sirve los búferes de la vista previa (posiciones, normales, UV e índices de cada malla).
fn handle_preview_scene_bin(stream: &mut TcpStream, req: &HttpRequest) -> io::Result<()> {
    let Some(scene) = preview_scene_for(stream, req) else {
        return Ok(());
    };
    write_http_response(
        stream,
        200,
        "OK",
        "application/octet-stream",
        &scene.buffers,
    )
}

/// Sirve una textura del `.kn5` (o la ortofoto) por su nombre, tal y como viajó al juego.
fn handle_preview_texture(stream: &mut TcpStream, req: &HttpRequest) -> io::Result<()> {
    let name = decode_query_param(&req.query, "name").unwrap_or_default();
    if name.is_empty() {
        return write_http_response(
            stream,
            400,
            "Bad Request",
            "text/plain; charset=utf-8",
            b"missing texture name",
        );
    }
    let id = decode_query_param(&req.query, "id").and_then(|raw| raw.parse::<u64>().ok());
    let Some(id) = id else {
        return write_http_response(
            stream,
            400,
            "Bad Request",
            "text/plain; charset=utf-8",
            b"missing preview scene id",
        );
    };
    if preview_scene::get(id).is_none() {
        return write_http_response(
            stream,
            404,
            "Not Found",
            "text/plain; charset=utf-8",
            b"preview scene expired; generate the preview again",
        );
    }
    let Some(bytes) = preview_scene::texture(id, &name) else {
        return write_http_response(
            stream,
            404,
            "Not Found",
            "text/plain; charset=utf-8",
            b"texture not in this preview scene",
        );
    };
    write_http_response(
        stream,
        200,
        "OK",
        preview_scene::texture_content_type(&bytes),
        &bytes,
    )
}

/// Respuesta de «Reintentar» la foto aérea sin regenerar la escena.
#[derive(Debug, Clone, serde::Serialize)]
struct OrthoRetryResponse {
    /// Escena cuyas texturas del terreno hay que repintar (la misma que ya está en el visor).
    id: u64,
    /// Texturas de loseta que el visor tiene que volver a pedir.
    textures: Vec<String>,
    /// Cambia en cada recompostura, para que la URL no salga de la caché del navegador.
    version: u64,
    tiles_total: u32,
    tiles_failed: u32,
    tiles_low_quality: u32,
    /// Teselas que ahora están bien y antes no.
    recovered: u32,
}

#[derive(Debug, Clone, serde::Deserialize)]
struct OrthoRetryRequest {
    id: u64,
}

/// Vuelve a pedir **solo** las teselas que faltan o que van en baja calidad —las buenas salen de
/// la caché de disco—, y deja servidas las texturas de esas losetas en la misma escena.
///
/// La escena no se toca: el visor cambia el mapa de cada material de loseta y la cámara no se
/// mueve. El `.kn5` de la siguiente exportación ya lleva las buenas, porque quedan en la caché.
fn handle_ortho_retry(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let parsed: OrthoRetryRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };
    let Some(tiles) = preview_scene::ortho_tiles(parsed.id) else {
        return write_json_response(
            stream,
            409,
            &ErrorResponse {
                error: "this preview has no aerial photo to refresh".to_string(),
            },
        );
    };
    let started = std::time::Instant::now();
    let ortho_cache = regions_hub
        .settings()
        .cache_ortho
        .then(|| OrthoDiskCache::new(regions_hub.cache_dir(), None));
    let client = PnoaWmsClient::with_transport_and_cache(
        terracorsa_core_geo::IGN_PNOA_WMS_BASE_URL,
        Arc::new(CurlHttpTransport {
            connect_timeout: Duration::from_secs(5),
            max_time: Duration::from_secs(15),
            ..CurlHttpTransport::default()
        }),
        ortho_cache,
    );
    let mut refreshed = Vec::new();
    let mut recovered = 0_u32;
    let mut low_quality = 0_u32;
    let mut failed = 0_u32;
    let mut retries = 0_u32;
    let mut photo_bytes = 0_u64;
    let mut first_error: Option<String> = None;
    for tile in &tiles {
        let Ok(bbox) = BoundingBox::new(tile.bbox[0], tile.bbox[1], tile.bbox[2], tile.bbox[3])
        else {
            failed += 1;
            continue;
        };
        match client.fetch_ortho_tile_refresh(OrthoPhotoRequest {
            bbox,
            width: tile.side,
            height: tile.side,
            level: tile.grid_level,
            metric_rect: None,
        }) {
            Ok(photo) => {
                if !tile.available {
                    recovered += 1;
                }
                if photo.low_quality {
                    low_quality += 1;
                }
                retries = retries.saturating_add(photo.retries);
                photo_bytes = photo_bytes.saturating_add(photo.data.len() as u64);
                // La copia del visor pesa lo mismo que las que trajo la escena.
                let data = terracorsa_pipeline::preview::shrink_photo_for_preview(&photo.data)
                    .unwrap_or(photo.data);
                refreshed.push((tile.texture.clone(), data));
            }
            Err(error) => {
                failed += 1;
                if first_error.is_none() {
                    first_error = Some(error.to_string());
                }
            }
        }
    }
    let _ = terracorsa_pipeline::journal::record_now(
        regions_hub.config_dir(),
        "Foto aérea",
        "red (IGN)",
        format!(
            "«Reintentar»: {} losetas pedidas, {} recuperadas · {} en baja calidad ({} px) · \
             {} fallidas · {} reintentos · {} de red",
            refreshed.len() + failed as usize,
            recovered,
            low_quality,
            terracorsa_core_geo::ORTHO_FALLBACK_TILE_PX,
            failed,
            retries,
            terracorsa_pipeline::journal::byte_label(photo_bytes)
        ),
        Some(started.elapsed()),
    );
    if refreshed.is_empty() {
        return write_json_response(
            stream,
            502,
            &ErrorResponse {
                error: first_error.unwrap_or_else(|| "no tile arrived".to_string()),
            },
        );
    }

    let good_before = preview_scene::good_tiles(parsed.id).unwrap_or(0);
    let good_now = good_before
        .saturating_add(recovered)
        .min(tiles.len() as u32);
    let Some((textures, version)) = preview_scene::set_ortho_textures(parsed.id, refreshed) else {
        return write_json_response(
            stream,
            409,
            &ErrorResponse {
                error: "this preview has no aerial photo to refresh".to_string(),
            },
        );
    };
    preview_scene::record_good_tiles(parsed.id, good_now);
    let _ = regions_hub.prune_if_needed();
    write_json_response(
        stream,
        200,
        &OrthoRetryResponse {
            id: parsed.id,
            textures,
            version,
            tiles_total: tiles.len() as u32,
            tiles_failed: failed,
            tiles_low_quality: low_quality,
            recovered,
        },
    )
}

/// Teaches the estimate what one global aerial-photo tile costs, from a finished run: only the
/// tiles that had to come from the network count, and the phase time is shared between them.
fn observe_photo_phase(
    timings: &mut TimingBook,
    grid_tiles_total: u32,
    grid_tiles_cached: u32,
    phase_ms: u64,
) {
    let from_network = grid_tiles_total.saturating_sub(grid_tiles_cached);
    timings.observe_ortho_tiles(phase_ms as f64, from_network);
}

fn handle_estimate(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let parsed: EstimateApiRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };
    let Ok(bbox) = BoundingBox::new(
        parsed.min_lat,
        parsed.min_lon,
        parsed.max_lat,
        parsed.max_lon,
    ) else {
        return write_json_response(
            stream,
            400,
            &ErrorResponse {
                error: "Invalid bounding box".to_string(),
            },
        );
    };
    let settings = regions_hub.settings();
    let options = EstimateOptions {
        photo_resolution: parsed.photo_resolution.unwrap_or(settings.photo_resolution),
        tree_density: parsed.tree_density.unwrap_or(settings.tree_density),
        horizon_km: normalize_horizon_km(parsed.horizon_km.unwrap_or(settings.horizon_km)),
        mode: parsed
            .mode
            .as_deref()
            .and_then(BuildMode::parse_wire)
            .unwrap_or(BuildMode::Stage),
    };
    let use_ortho_cache = parsed.cache_ortho.unwrap_or(settings.cache_ortho);
    let use_elevation_cache = parsed.cache_elevation.unwrap_or(settings.cache_elevation);

    let local = local_data_availability_with_options(
        regions_hub,
        &bbox,
        &parsed.route,
        options.horizon_km,
        use_ortho_cache,
        use_elevation_cache,
    );
    let timings = TimingBook::load(regions_hub.config_dir());
    let suggestion = if local.regions_covering.is_empty() {
        regions_hub.suggestions_for_bbox(&bbox).into_iter().next()
    } else {
        None
    };
    let report = ResourceEstimator::estimate_with_options(
        parsed.min_lat,
        parsed.min_lon,
        parsed.max_lat,
        parsed.max_lon,
        None,
        None,
        &local,
        &timings,
        suggestion,
        &options,
    );
    write_json_response(stream, 200, &report)
}

#[cfg(test)]
fn local_data_availability(
    regions_hub: &regions::RegionsHub,
    bbox: &BoundingBox,
    route: &[[f64; 2]],
) -> LocalDataAvailability {
    let settings = regions_hub.settings();
    local_data_availability_with_options(
        regions_hub,
        bbox,
        route,
        settings.horizon_km,
        settings.cache_ortho,
        settings.cache_elevation,
    )
}

/// What is already on disk for a box: downloaded regions plus the OSM, DEM and per-tile
/// aerial-photo caches. Only file existence and metadata are read, so it never downloads.
///
/// `route` is the road polyline the editor already has; it narrows the terrain tiles the build
/// will ask the IGN for. With no route, the whole box counts and every tile is near, which is the
/// criterion the build uses when it does not know the route yet.
fn local_data_availability_with_options(
    regions_hub: &regions::RegionsHub,
    bbox: &BoundingBox,
    route: &[[f64; 2]],
    horizon_km: u32,
    use_ortho_cache: bool,
    use_elevation_cache: bool,
) -> LocalDataAvailability {
    let cache_dir = regions_hub.cache_dir();
    let horizon_km = normalize_horizon_km(horizon_km);
    let regions_covering = regions_hub
        .store()
        .regions_covering(bbox)
        .into_iter()
        .map(|(region, _)| region.id)
        .collect();

    let osm_key = OsmDiskCache::cache_key(bbox, &OverpassClient::build_query(bbox));
    let osm_cached = OsmDiskCache::new(cache_dir, None)
        .path_for(&osm_key)
        .is_file();

    let (center_lat, center_lon) = bbox.center();
    let inside_pnoa = SpainIgnProvider::in_spain_envelope(center_lat, center_lon);
    let elev_cache = ElevationDiskCache::new(cache_dir, None);
    // The IGN relief is cut into tiles, each with its own cache entry: the box is "cached" only
    // when every tile it needs is on disk, and the estimate counts the tiles still missing.
    let elevation_tiles = if inside_pnoa {
        let mut coverage = mdt_tile_coverage(bbox, IgnMdtDataset::Mdt05, &elev_cache)
            .map(|(total, cached)| OrthoTileCoverage { total, cached })
            .unwrap_or_default();
        if !use_elevation_cache {
            coverage.cached = 0;
        }
        coverage
    } else {
        OrthoTileCoverage::default()
    };
    let elevation_cached = use_elevation_cache && elevation_tiles.is_complete();

    let ortho_cache = OrthoDiskCache::new(cache_dir, None);
    let mut ortho_tiles = BTreeMap::new();
    let mut landscape_photo_tiles = BTreeMap::new();
    let mut landscape_relief_tiles = OrthoTileCoverage::default();
    if inside_pnoa {
        // Every profile plans the same terrain grid, so the photo coverage is the same for all
        // three and it is walked once.
        let (mut corridor, mut landscape) =
            photo_tile_coverage(bbox, ResourceProfile::Medium, route, &ortho_cache, horizon_km);
        if !use_ortho_cache {
            corridor.cached = 0;
            landscape.cached = 0;
        }
        for profile in ResourceProfile::all() {
            ortho_tiles.insert(profile.cli_name().to_string(), corridor);
            landscape_photo_tiles.insert(profile.cli_name().to_string(), landscape);
        }
        landscape_relief_tiles =
            landscape_relief_coverage(bbox, ResourceProfile::Medium, route, &elev_cache, horizon_km);
        if !use_elevation_cache {
            landscape_relief_tiles.cached = 0;
        }
    }

    LocalDataAvailability {
        regions_covering,
        osm_cached,
        elevation_cached,
        elevation_tiles,
        ortho_tiles,
        landscape_photo_tiles,
        landscape_relief_tiles,
        ortho_uncovered: !inside_pnoa,
    }
}

/// Photo tiles this profile would request and how many the global-tile cache already has: the
/// corridor's first (the terrain tiles the build generates) and then the landscape rings', which
/// are counted apart so a filled corridor cache keeps meaning the same as it did.
///
/// The count is of global grid tiles, not of terrain tiles: they are what the build downloads,
/// and they do not move with the box, so a box nudged a few hundred metres only misses the tiles
/// it never had.
fn photo_tile_coverage(
    bbox: &BoundingBox,
    profile: ResourceProfile,
    route: &[[f64; 2]],
    cache: &OrthoDiskCache,
    horizon_km: u32,
) -> (OrthoTileCoverage, OrthoTileCoverage) {
    let cell_m = profile.mesh_cell_size_m();
    let corridor_plans = terracorsa_pipeline::plan_box_terrain_tiles(bbox, cell_m, route);
    let corridor: BTreeSet<OrthoGridTile> =
        terracorsa_pipeline::plan_ortho_grid_tiles(&corridor_plans)
            .into_iter()
            .collect();
    let landscape = terracorsa_pipeline::plan_box_landscape_with_horizon(
        bbox,
        cell_m,
        route,
        f64::from(horizon_km) * 1_000.0,
    );
    let mut every_plan = corridor_plans;
    every_plan.extend(landscape.photos);
    let every: BTreeSet<OrthoGridTile> = terracorsa_pipeline::plan_ortho_grid_tiles(&every_plan)
        .into_iter()
        .collect();
    let coverage = |tiles: &BTreeSet<OrthoGridTile>| OrthoTileCoverage {
        total: tiles.len() as u32,
        cached: tiles
            .iter()
            .filter(|tile| ortho_grid_tile_is_cached(cache, tile))
            .count() as u32,
    };
    let ring: BTreeSet<OrthoGridTile> = every.difference(&corridor).copied().collect();
    (coverage(&corridor), coverage(&ring))
}

/// IGN terrain tiles the outer relief of the landscape needs and how many are already on disk.
///
/// The ring is the box the landscape grows around the corridor, minus the tiles the box's own
/// relief already asks for: the estimate must not count them twice.
fn landscape_relief_coverage(
    bbox: &BoundingBox,
    profile: ResourceProfile,
    route: &[[f64; 2]],
    cache: &ElevationDiskCache,
    horizon_km: u32,
) -> OrthoTileCoverage {
    let plan = terracorsa_pipeline::plan_box_landscape_with_horizon(
        bbox,
        profile.mesh_cell_size_m(),
        route,
        f64::from(horizon_km) * 1_000.0,
    );
    let Some(outer) = plan.outer_relief else {
        return OrthoTileCoverage::default();
    };
    // The ring reads the 25 m model, whose tiles are its own even where they lie over the box.
    let ring: BTreeSet<String> = mdt_tile_keys(&outer);
    let cached = ring
        .iter()
        .filter(|key| cache.path_for(key).is_file())
        .count() as u32;
    OrthoTileCoverage {
        total: ring.len() as u32,
        cached,
    }
}

/// Cache keys of every IGN terrain tile the box needs.
fn mdt_tile_keys(bbox: &BoundingBox) -> BTreeSet<String> {
    mdt_lattice_tiles(bbox)
        .map(|tiles| {
            tiles
                .iter()
                .map(|tile| mdt_tile_cache_key(IgnMdtDataset::Mdt25, tile))
                .collect()
        })
        .unwrap_or_default()
}

/// True when the disk holds this global tile, whole or as the coarse copy the build would reuse.
fn ortho_grid_tile_is_cached(cache: &OrthoDiskCache, tile: &OrthoGridTile) -> bool {
    let key = tile.cache_key(PNOA_CACHE_TAG, ORTHO_GRID_TILE_PIXELS);
    if cache.path_for(&key, "jpg").is_file() || cache.path_for(&key, "png").is_file() {
        return true;
    }
    // A tile that only arrived blurred is on disk and an offline build serves it from there. A
    // build with network still asks the service for the full size once, so this counts as "on
    // disk", not as "sharp".
    let key = tile.cache_key(PNOA_CACHE_TAG, ORTHO_FALLBACK_TILE_PX);
    cache.path_for(&key, "jpg").is_file() || cache.path_for(&key, "png").is_file()
}

fn handle_snap_route(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let mut parsed: SnapRouteRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };
    if parsed.cache_dir.is_none() {
        parsed.cache_dir = Some(regions_hub.cache_dir().to_path_buf());
    }
    match PipelineRunner::snap_route_with_source(&parsed, OsmSource::Real) {
        Ok(resp) => write_json_response(stream, 200, &resp),
        Err(PipelineError::Geo(GeoError::NoOsmData { region })) => write_json_response(
            stream,
            409,
            &regions::no_osm_data_body(regions_hub, Some(parsed.bbox), region),
        ),
        Err(e) => write_json_response(
            stream,
            500,
            &ErrorResponse {
                error: explain(&e),
            },
        ),
    }
}

/// Busca tramos de rally dentro de la caja marcada: los candidatos vuelven con su ficha y su
/// trazado para que el mapa los pinte y el elegido se convierta en la ruta A-B normal.
fn handle_stage_search(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let mut parsed: StageSearchRequest = match serde_json::from_slice(&req.body) {
        Ok(parsed) => parsed,
        Err(error) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {error}"),
                },
            );
        }
    };
    if parsed.cache_dir.is_none() {
        parsed.cache_dir = Some(regions_hub.cache_dir().to_path_buf());
    }
    match PipelineRunner::find_stages_with_source(&parsed, OsmSource::Real) {
        Ok(resp) => write_json_response(stream, 200, &resp),
        Err(PipelineError::Geo(GeoError::NoOsmData { region })) => write_json_response(
            stream,
            409,
            &regions::no_osm_data_body(regions_hub, Some(parsed.bbox), region),
        ),
        Err(PipelineError::InvalidRequest(message)) => write_json_response(
            stream,
            400,
            &ErrorResponse { error: message },
        ),
        Err(error) => write_json_response(
            stream,
            500,
            &ErrorResponse {
                error: error.to_string(),
            },
        ),
    }
}

/// Lo que la app sabe hacer con una pista. Va inyectado para que una prueba pueda contar si
/// Instalar llegó a generar algo.
trait TrackEngine {
    fn preview(&self, req: &BuildRequest, source: OsmSource) -> Result<BuildSummary, PipelineError>;
    fn build(&self, req: &BuildRequest, source: OsmSource) -> Result<BuildSummary, PipelineError>;
}

/// El motor de verdad: calcula la pista y escribe los `.kn5`.
struct RunnerEngine;

impl TrackEngine for RunnerEngine {
    fn preview(&self, req: &BuildRequest, source: OsmSource) -> Result<BuildSummary, PipelineError> {
        PipelineRunner::preview_with_source(req, source)
    }

    fn build(&self, req: &BuildRequest, source: OsmSource) -> Result<BuildSummary, PipelineError> {
        PipelineRunner::build_with_source(req, source)
    }
}

/// Lo que sale de una petición de pista: generada por el motor o copiada de la exportación.
enum BuildOutcome {
    Generated(Box<BuildSummary>),
    Reused(reuse::CopyOutcome),
}

/// Genera la pista pedida, o copia la última exportación cuando Instalar pide exactamente lo
/// mismo que se exportó y la carpeta sigue intacta. Si la copia falla, se genera como siempre y
/// el motivo queda en los avisos.
fn generate_or_copy(
    action: BuildAction,
    req: &BuildRequest,
    out_dir: &Path,
    config_dir: &Path,
    engine: &dyn TrackEngine,
) -> Result<BuildOutcome, PipelineError> {
    let key = reuse::BuildKey::of(req);
    let mut copy_failure = None;
    // Con CSP en vivo la pista se registra para servirle celdas al juego desde su escena recién
    // generada; copiar la carpeta no la tendría, así que ahí se genera como siempre.
    if action == BuildAction::InstallToAc && !req.live_csp {
        if let Some(record) = reuse::matching_record(config_dir, &key) {
            match reuse::install_copy(&record, out_dir) {
                Ok(copied) => return Ok(BuildOutcome::Reused(copied)),
                Err(error) => copy_failure = Some(error.to_string()),
            }
        }
    }

    let result = if action == BuildAction::PreviewOnly {
        engine.preview(req, OsmSource::Real)
    } else {
        engine.build(req, OsmSource::Real)
    };
    let mut summary = result?;
    if let Some(reason) = copy_failure {
        summary.warnings.push(format!(
            "Instalar: no se pudo copiar la exportación ({reason}); se ha generado de nuevo"
        ));
    }
    if action == BuildAction::BuildToTemp {
        let (_, time) = terracorsa_pipeline::journal::now_stamp();
        let stamp = time.chars().take(5).collect::<String>();
        let record = reuse::ExportRecord::new(&key, &summary, &stamp);
        let _ = reuse::save(config_dir, &record);
    }
    Ok(BuildOutcome::Generated(Box::new(summary)))
}

/// Builds a track on the app's own path, headless: the same [`generate_or_copy`] the `/api/build`
/// and `/api/install` handlers call, with the same engine, and without a window or a socket.
///
/// It exists so a check can drive the app the way the GUI does and compare it with the CLI, which
/// runs the same pipeline: `source` is what the pipeline is asked for, and the handlers always ask
/// for [`OsmSource::Real`], so the synthetic scene of the CLI's `demo` enters through here only when
/// a check names it.
pub fn build_through_app(
    req: &BuildRequest,
    out_dir: &Path,
    config_dir: &Path,
    source: OsmSource,
) -> Result<BuildSummary, PipelineError> {
    /// The app's engine, on the OSM source the caller named instead of the handlers' `Real`.
    struct SourceEngine(OsmSource);

    impl TrackEngine for SourceEngine {
        fn preview(
            &self,
            req: &BuildRequest,
            _source: OsmSource,
        ) -> Result<BuildSummary, PipelineError> {
            PipelineRunner::preview_with_source(req, self.0)
        }

        fn build(
            &self,
            req: &BuildRequest,
            _source: OsmSource,
        ) -> Result<BuildSummary, PipelineError> {
            PipelineRunner::build_with_source(req, self.0)
        }
    }

    match generate_or_copy(
        BuildAction::BuildToTemp,
        req,
        out_dir,
        config_dir,
        &SourceEngine(source),
    )? {
        BuildOutcome::Generated(summary) => Ok(*summary),
        // Only Instalar copies a previous export; a build always generates one.
        BuildOutcome::Reused(_) => Err(PipelineError::InvalidRequest(
            "a build does not reuse an export".to_string(),
        )),
    }
}

/// The one line of the examination of an exported track, `None` for a folder it cannot read
/// (a free-roam area has no line to walk).
fn exam_line(out_dir: &Path) -> Option<String> {
    terracorsa_pipeline::exam::examine(out_dir, None)
        .ok()
        .map(|report| report.ready_line())
}

/// The build summary as the page receives it, with the examination line beside it.
fn manifest_with_exam(
    summary: &BuildSummary,
    exam_line: Option<String>,
) -> serde_json::Result<Vec<u8>> {
    let mut value = serde_json::to_value(summary)?;
    if let (Some(object), Some(line)) = (value.as_object_mut(), exam_line) {
        object.insert("exam_line".to_string(), serde_json::Value::String(line));
    }
    serde_json::to_vec(&value)
}

fn handle_build(
    stream: &mut TcpStream,
    req: &HttpRequest,
    action: BuildAction,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let parsed: BuildApiRequest = match serde_json::from_slice(&req.body) {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Invalid JSON: {e}"),
                },
            );
        }
    };

    let profile: ResourceProfile = match parsed.profile.parse() {
        Ok(p) => p,
        Err(e) => {
            return write_json_response(stream, 400, &ErrorResponse { error: e });
        }
    };

    let mode = match parsed.mode.trim().to_ascii_lowercase().as_str() {
        "rally" | "rallystage" => TrackModeSpec::RallyStage {
            waypoints: parsed.waypoints.clone(),
        },
        "circuit" | "streetcircuit" => TrackModeSpec::StreetCircuit {
            waypoints: parsed.waypoints.clone(),
        },
        "freeroam" | "free-roam" => TrackModeSpec::FreeRoam {
            polygon: parsed.waypoints.clone(),
        },
        other => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Unknown mode '{}'", other),
                },
            );
        }
    };

    let sim = match parsed.sim.trim().to_ascii_lowercase().as_str() {
        "ac" => SimTarget::AssettoCorsa,
        "ac-rally" | "ac_rally" => SimTarget::AssettoCorsaRally,
        other => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: format!("Unknown sim '{}'", other),
                },
            );
        }
    };

    let slug = sanitize_slug(&parsed.slug);
    let out_dir = if action == BuildAction::InstallToAc {
        let base = parsed
            .ac_tracks_dir
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(detect_ac_tracks_dir);
        if !base.is_dir() {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: missing_tracks_dir_message(&base),
                },
            );
        }
        base.join(&slug)
    } else {
        std::env::temp_dir().join("terracorsa_preview").join(&slug)
    };
    if let Err(error) = preflight(&out_dir) {
        return write_json_response(stream, 507, &ErrorResponse { error });
    }

    let settings = regions_hub.settings();
    let (_, daemon_url) = current_daemon_url();
    let build_req = BuildRequest {
        slug: slug.clone(),
        display_name: parsed
            .name
            .as_deref()
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| slug.replace('_', " ")),
        mode,
        profile,
        sim,
        bbox: parsed.bbox,
        out_dir: out_dir.clone(),
        live_csp: parsed.live_csp,
        online: parsed.online,
        grid_slots: parsed.grid_slots.map(|n| n.clamp(1, 64)),
        live_daemon_url: parsed.live_csp.then_some(daemon_url),
        live_daemon_token: parsed.live_csp.then(|| security::daemon_token().to_string()),
        custom_spawn: parsed.custom_spawn,
        route_style: RouteStyle::from_wire(&parsed.route_style),
        allow_flat_terrain: parsed.allow_flat_terrain,
        photo_resolution: parsed.photo_resolution.unwrap_or(settings.photo_resolution),
        tree_density: parsed.tree_density.unwrap_or(settings.tree_density),
        horizon_km: normalize_horizon_km(parsed.horizon_km.unwrap_or(settings.horizon_km)),
        cache_ortho: parsed.cache_ortho.unwrap_or(settings.cache_ortho),
        cache_elevation: parsed.cache_elevation.unwrap_or(settings.cache_elevation),
        official_roads: parsed.official_roads.unwrap_or(settings.official_roads),
        fill_catastro_buildings: parsed
            .fill_catastro_buildings
            .unwrap_or(settings.fill_catastro_buildings),
        surface_core: parsed.surface_core.unwrap_or(settings.surface_core),
        cache_dir: Some(regions_hub.cache_dir().to_path_buf()),
        include_metadata: parsed.include_metadata,
        card_language: parsed.lang,
    };

    if !cfg!(test) {
        preview_scene::clear();
    }

    let res = generate_or_copy(
        action,
        &build_req,
        &out_dir,
        regions_hub.config_dir(),
        &RunnerEngine,
    );
    let _ = regions_hub.prune_if_needed();

    // The journal already reaches the daily file phase by phase as it is recorded, so a run closed
    // halfway keeps what it did; here only the timings are booked.
    if let Ok(BuildOutcome::Generated(summary)) = &res {
        let area_km2 = ResourceEstimator::bbox_dimensions_m(
            parsed.bbox[0],
            parsed.bbox[1],
            parsed.bbox[2],
            parsed.bbox[3],
        )
        .2;
        let mut timings = TimingBook::load(regions_hub.config_dir());
        timings.observe_entries_for(profile.cli_name(), &summary.log, area_km2);
        if let Some(ortho) = summary.ortho.as_ref() {
            observe_photo_phase(
                &mut timings,
                ortho.grid_tiles_total,
                ortho.grid_tiles_cached,
                summary.timings.ortho_fetch_ms,
            );
        }
        if let Some(elevation) = summary.elevation.as_ref() {
            // Only the tiles that had to come from the network count, like the photo's.
            let from_network = elevation
                .tiles_total
                .saturating_sub(elevation.tiles_cached);
            timings.observe_elevation_tiles(summary.timings.elev_fetch_ms as f64, from_network);
        }
        if let Some(peak_ram_mb) = summary.peak_ram_mb {
            // La corrección aprendida va por perfil y modo: una zona libre no comparte su ratio
            // con los tramos, y los tramos conservan la clave antigua (sólo el perfil).
            let mode = match parsed.mode.as_str() {
                "freeroam" | "free-roam" | "free" => BuildMode::FreeRoam,
                _ => BuildMode::Stage,
            };
            let model_mb = profile.peak_ram_model_mb(area_km2, mode);
            timings.observe_peak_ram(&peak_ram_key(profile, mode), peak_ram_mb, model_mb);
        }
        // Whatever the run taught —network averages, local work or a tile cost— goes to disk.
        let _ = timings.save(regions_hub.config_dir());
    }

    match res {
        Ok(BuildOutcome::Generated(mut summary)) => {
            if let Some(scene) = summary.preview_scene.take() {
                let scene_id = preview_scene::register(scene);
                summary.preview.scene_id = Some(scene_id);
                // La foto aérea queda atada a la escena, loseta a loseta, para que
                // «Reintentar» pida solo lo que falta sin regenerar nada.
                if let Some(ortho) = summary.ortho.as_ref() {
                    if !ortho.tiles.is_empty() {
                        preview_scene::attach_ortho(
                            scene_id,
                            ortho.tiles.clone(),
                            ortho
                                .tiles_total
                                .saturating_sub(ortho.tiles_failed)
                                .saturating_sub(ortho.tiles_low_quality),
                        );
                    }
                }
            }
            if parsed.live_csp && action != BuildAction::PreviewOnly {
                register_live_track(
                    &slug,
                    summary.output_dir.clone(),
                    summary.preview.origin_lat,
                    summary.preview.origin_lon,
                    parsed.online,
                    profile,
                );
            }
            // El manifiesto se serializa al final y su tiempo no cabía en ninguna fase: se mide
            // aquí y queda en el registro diario. Es lo que el visor tarda en tener los datos.
            let exam_line = (action != BuildAction::PreviewOnly)
                .then(|| exam_line(&summary.output_dir))
                .flatten();
            let t_json = std::time::Instant::now();
            let body = match manifest_with_exam(&summary, exam_line) {
                Ok(body) => body,
                Err(e) => {
                    return write_json_response(
                        stream,
                        500,
                        &ErrorResponse {
                            error: e.to_string(),
                        },
                    )
                }
            };
            let (time, _) = terracorsa_pipeline::journal::now_stamp();
            let entry = terracorsa_pipeline::LogEntry {
                time,
                stage: "Respuesta".to_string(),
                source: "app".to_string(),
                message: format!(
                    "manifiesto de {:.1} MB · búfer y texturas de la escena por HTTP: {:.1} MB",
                    body.len() as f64 / 1_048_576.0,
                    summary.preview.scene_bytes as f64 / 1_048_576.0
                ),
                duration_ms: Some(t_json.elapsed().as_millis() as u64),
            };
            let _ = persist_activity_log(regions_hub.config_dir(), std::slice::from_ref(&entry));
            write_http_response(
                stream,
                200,
                "OK",
                "application/json; charset=utf-8",
                &body,
            )
        }
        Ok(BuildOutcome::Reused(copied)) => {
            let _ = persist_activity_log(regions_hub.config_dir(), std::slice::from_ref(&copied.entry));
            let body = match serde_json::to_vec(&copied.manifest) {
                Ok(body) => body,
                Err(e) => {
                    return write_json_response(
                        stream,
                        500,
                        &ErrorResponse {
                            error: e.to_string(),
                        },
                    )
                }
            };
            write_http_response(
                stream,
                200,
                "OK",
                "application/json; charset=utf-8",
                &body,
            )
        }
        Err(PipelineError::Geo(GeoError::NoElevationData { provider, reason })) => {
            write_json_response(
                stream,
                409,
                &regions::no_elevation_data_body(provider, reason),
            )
        }
        Err(PipelineError::Geo(GeoError::NoOsmData { region })) => write_json_response(
            stream,
            409,
            &regions::no_osm_data_body(regions_hub, Some(parsed.bbox), region),
        ),
        Err(e) => write_json_response(
            stream,
            500,
            &ErrorResponse {
                error: explain(&e),
            },
        ),
    }
}

/// What "Install in AC" answers when the folder it should write into is not there.
fn missing_tracks_dir_message(base: &Path) -> String {
    format!(
        "No encuentro la carpeta de Assetto Corsa (he mirado en «{}»). Escribe en la barra de abajo \
         la ruta de tu carpeta assettocorsa\\content\\tracks (en Steam: clic derecho en el juego → \
         Administrar → Ver archivos locales), o usa «Exportar» y copia la pista a mano.",
        base.display()
    )
}

/// Appends a run journal to today's file inside the app data folder and returns its path.
fn persist_activity_log(
    config_dir: &Path,
    entries: &[terracorsa_pipeline::LogEntry],
) -> Option<PathBuf> {
    if entries.is_empty() {
        return None;
    }
    terracorsa_pipeline::journal::append_to_daily_file(config_dir, entries).ok()
}

#[derive(Debug, Serialize)]
struct LogLocationResponse {
    path: String,
    dir: String,
}

/// Today's persistent activity journal path, so the UI can copy it next to "Copiar".
fn handle_log_location(
    stream: &mut TcpStream,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    write_json_response(stream, 200, &log_location(regions_hub))
}

/// Journal file of the day it is asked on. An empty file is created when the day has none yet, so
/// the path the UI copies always opens, and the answer follows the clock past midnight.
fn log_location(regions_hub: &regions::RegionsHub) -> LogLocationResponse {
    let path = terracorsa_pipeline::journal::daily_log_path(regions_hub.config_dir());
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let _ = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path);
    LogLocationResponse {
        path: path.to_string_lossy().into_owned(),
        dir: terracorsa_pipeline::journal::log_dir(regions_hub.config_dir())
            .to_string_lossy()
            .into_owned(),
    }
}

fn register_live_track(
    slug: &str,
    track_dir: PathBuf,
    origin_lat: f64,
    origin_lon: f64,
    online: bool,
    profile: ResourceProfile,
) {
    if let Ok(mut guard) = live_daemon_state().lock() {
        guard.active = true;
        guard.active_slug = Some(slug.to_string());
        guard.tracks.insert(
            slug.to_string(),
            LiveTrackContext {
                track_dir,
                origin_lat,
                origin_lon,
                online,
                cell_size_m: 500.0,
                profile,
            },
        );
    }
    notify_tray_refresh();
}

fn snapshot_live_status() -> LiveStatusResponse {
    let guard = live_daemon_state()
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    LiveStatusResponse {
        active: guard.active,
        daemon_port: guard.daemon_port,
        daemon_url: format!("http://127.0.0.1:{}", guard.daemon_port),
        active_slug: guard.active_slug.clone(),
        streamed_cells: guard.streamed_cells,
        last_cell: guard.last_cell.clone(),
        registered_tracks: guard.tracks.len(),
    }
}

fn handle_live_status(stream: &mut TcpStream) -> io::Result<()> {
    write_json_response(stream, 200, &snapshot_live_status())
}

fn handle_live_activate(
    stream: &mut TcpStream,
    req: &HttpRequest,
    window_handler: Option<&WindowHandler>,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let parsed: LiveActivateRequest = if req.body.is_empty() {
        serde_json::from_str("{}").map_err(io::Error::other)?
    } else {
        match serde_json::from_slice(&req.body) {
            Ok(p) => p,
            Err(e) => {
                return write_json_response(
                    stream,
                    400,
                    &ErrorResponse {
                        error: format!("Invalid JSON: {e}"),
                    },
                );
            }
        }
    };

    let slug = sanitize_slug(&parsed.slug);
    let (_, daemon_url) = current_daemon_url();
    let mut built_summary: Option<BuildSummary> = None;

    if parsed.build_track {
        let profile: ResourceProfile = match parsed.profile.parse() {
            Ok(p) => p,
            Err(e) => return write_json_response(stream, 400, &ErrorResponse { error: e }),
        };
        let mode = match parsed.mode.trim().to_ascii_lowercase().as_str() {
            "rally" | "rallystage" => TrackModeSpec::RallyStage {
                waypoints: parsed.waypoints.clone(),
            },
            "circuit" | "streetcircuit" => TrackModeSpec::StreetCircuit {
                waypoints: parsed.waypoints.clone(),
            },
            "freeroam" | "free-roam" => TrackModeSpec::FreeRoam {
                polygon: parsed.waypoints.clone(),
            },
            other => {
                return write_json_response(
                    stream,
                    400,
                    &ErrorResponse {
                        error: format!("Unknown mode '{}'", other),
                    },
                );
            }
        };
        let sim = match parsed.sim.trim().to_ascii_lowercase().as_str() {
            "ac" => SimTarget::AssettoCorsa,
            "ac-rally" | "ac_rally" => SimTarget::AssettoCorsaRally,
            other => {
                return write_json_response(
                    stream,
                    400,
                    &ErrorResponse {
                        error: format!("Unknown sim '{}'", other),
                    },
                );
            }
        };

        let bbox = parsed
            .bbox
            .unwrap_or_else(|| PipelineRunner::default_bbox_for_mode(&parsed.mode));
        let base_dir = parsed
            .ac_tracks_dir
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(detect_ac_tracks_dir);
        let out_dir = base_dir.join(&slug);

        let settings = regions_hub.settings();
        let build_req = BuildRequest {
            slug: slug.clone(),
            display_name: parsed
                .name
                .as_deref()
                .map(str::trim)
                .filter(|name| !name.is_empty())
                .map(str::to_string)
                .unwrap_or_else(|| slug.replace('_', " ")),
            mode,
            profile,
            sim,
            bbox,
            out_dir,
            live_csp: true,
            online: parsed.online,
            grid_slots: parsed.grid_slots.map(|n| n.clamp(1, 64)),
            live_daemon_url: Some(daemon_url),
            live_daemon_token: Some(security::daemon_token().to_string()),
            custom_spawn: None,
            route_style: RouteStyle::from_wire(&parsed.route_style),
            allow_flat_terrain: false,
            photo_resolution: settings.photo_resolution,
            tree_density: settings.tree_density,
            horizon_km: normalize_horizon_km(settings.horizon_km),
            cache_ortho: settings.cache_ortho,
            cache_elevation: settings.cache_elevation,
            official_roads: settings.official_roads,
            fill_catastro_buildings: settings.fill_catastro_buildings,
            surface_core: settings.surface_core,
            cache_dir: Some(regions_hub.cache_dir().to_path_buf()),
            include_metadata: parsed.include_metadata,
            card_language: parsed.lang,
        };

        match PipelineRunner::build_with_source(&build_req, OsmSource::Real) {
            Ok(summary) => {
                register_live_track(
                    &slug,
                    summary.output_dir.clone(),
                    summary.preview.origin_lat,
                    summary.preview.origin_lon,
                    parsed.online,
                    profile,
                );
                built_summary = Some(summary);
            }
            Err(e) => {
                return write_json_response(
                    stream,
                    500,
                    &ErrorResponse {
                        error: explain(&e),
                    },
                );
            }
        }
    } else if let Ok(mut guard) = live_daemon_state().lock() {
        guard.active = true;
        guard.active_slug = Some(slug.clone());
        guard.tracks.entry(slug.clone()).or_insert_with(|| {
            let bbox = parsed
                .bbox
                .unwrap_or_else(|| PipelineRunner::default_bbox_for_mode(&parsed.mode));
            let base_dir = parsed
                .ac_tracks_dir
                .as_deref()
                .filter(|s| !s.trim().is_empty())
                .map(PathBuf::from)
                .unwrap_or_else(detect_ac_tracks_dir);
            LiveTrackContext {
                track_dir: base_dir.join(&slug),
                origin_lat: (bbox[0] + bbox[2]) * 0.5,
                origin_lon: (bbox[1] + bbox[3]) * 0.5,
                online: parsed.online,
                cell_size_m: 500.0,
                // With no build behind it there is no profile to copy: the request's own, or the
                // default one when it names none.
                profile: parsed.profile.parse().unwrap_or_default(),
            }
        });
    }

    if parsed.minimize_to_tray {
        if let Some(handler) = window_handler {
            handler(WindowCommand::Tray);
        }
    }
    notify_tray_refresh();

    write_json_response(
        stream,
        200,
        &LiveActivateResponse {
            ok: true,
            status: snapshot_live_status(),
            summary: built_summary,
        },
    )
}

fn handle_live_cell(
    stream: &mut TcpStream,
    req: &HttpRequest,
    regions_hub: &Arc<regions::RegionsHub>,
) -> io::Result<()> {
    let raw_slug = decode_query_param(&req.query, "slug").unwrap_or_else(default_live_slug);
    let slug = sanitize_slug(&raw_slug);
    let gx: i32 = match decode_query_param(&req.query, "gx").and_then(|v| v.parse().ok()) {
        Some(n) => n,
        None => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: "Missing or invalid integer query param 'gx'".to_string(),
                },
            );
        }
    };
    let gz: i32 = match decode_query_param(&req.query, "gz").and_then(|v| v.parse().ok()) {
        Some(n) => n,
        None => {
            return write_json_response(
                stream,
                400,
                &ErrorResponse {
                    error: "Missing or invalid integer query param 'gz'".to_string(),
                },
            );
        }
    };

    let ctx = {
        let guard = live_daemon_state()
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        guard.tracks.get(&slug).cloned()
    }
    .unwrap_or_else(|| {
        let fallback_bbox = PipelineRunner::default_bbox_for_mode("rally");
        LiveTrackContext {
            track_dir: std::env::temp_dir()
                .join("terracorsa_live_cells")
                .join(&slug),
            origin_lat: (fallback_bbox[0] + fallback_bbox[2]) * 0.5,
            origin_lon: (fallback_bbox[1] + fallback_bbox[3]) * 0.5,
            online: false,
            cell_size_m: 500.0,
            profile: ResourceProfile::default(),
        }
    });

    let rel_file = format!("chunks/cell_{gx}_{gz}.kn5");
    let cell_path = ctx.track_dir.join(&rel_file);
    let already_exists = std::fs::metadata(&cell_path)
        .map(|m| m.len() >= 16)
        .unwrap_or(false);

    let (cached, vertex_count) = if already_exists {
        (true, 0usize)
    } else {
        let started = std::time::Instant::now();
        match PipelineRunner::build_live_cell_kn5(
            ctx.origin_lat,
            ctx.origin_lon,
            gx,
            gz,
            ctx.cell_size_m,
            &cell_path,
            ctx.online,
            ctx.profile,
        ) {
            Ok(verts) => {
                // The cell is one more step of the run: it leaves its line like the phases of a
                // build, so a session that only streams cells still says what it did.
                let _ = terracorsa_pipeline::journal::record_now(
                    regions_hub.config_dir(),
                    "Célula",
                    "motor local",
                    format!(
                        "celda {gx},{gz} de {:.0} m · {verts} vértices · perfil {}",
                        ctx.cell_size_m,
                        ctx.profile.cli_name()
                    ),
                    Some(started.elapsed()),
                );
                (false, verts)
            }
            Err(e) => {
                return write_json_response(
                    stream,
                    500,
                    &ErrorResponse {
                        error: e.to_string(),
                    },
                );
            }
        }
    };

    if let Ok(mut guard) = live_daemon_state().lock() {
        guard.active = true;
        guard.active_slug = Some(slug.clone());
        guard.streamed_cells += 1;
        guard.last_cell = Some(format!("{slug}/cell_{gx}_{gz}.kn5"));
    }
    notify_tray_refresh();

    write_json_response(
        stream,
        200,
        &LiveCellResponse {
            ok: true,
            slug,
            gx,
            gz,
            file: rel_file,
            cached,
            vertex_count,
        },
    )
}

fn sanitize_slug(raw: &str) -> String {
    let cleaned: String = raw
        .trim()
        .to_ascii_lowercase()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty() {
        "terracorsa_track".to_string()
    } else {
        cleaned
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};

    #[test]
    fn api_routes_refuse_requests_from_other_pages() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            for _ in 0..6 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut stream, None, &hub);
                }
            }
        });

        let host = format!("127.0.0.1:{}", addr.port());
        let token = security::session_token();
        let foreign_origin = "http://atacante.example";

        let plain = http_raw(addr, &format!("GET /api/info HTTP/1.1\r\nHost: {host}\r\n\r\n")).0;
        assert!(plain.contains("403 Forbidden"), "no token must be refused: {plain}");

        let foreign_host = http_raw(
            addr,
            &format!(
                "GET /api/info HTTP/1.1\r\nHost: atacante.example\r\n{}: {token}\r\n\r\n",
                security::TOKEN_HEADER
            ),
        )
        .0;
        assert!(
            foreign_host.contains("403 Forbidden"),
            "a foreign Host must be refused: {foreign_host}"
        );

        let foreign_origin = http_raw(
            addr,
            &format!(
                "GET /api/info HTTP/1.1\r\nHost: {host}\r\nOrigin: {foreign_origin}\r\n{}: {token}\r\n\r\n",
                security::TOKEN_HEADER
            ),
        )
        .0;
        assert!(
            foreign_origin.contains("403 Forbidden"),
            "a foreign Origin must be refused: {foreign_origin}"
        );

        let accepted = http_raw(
            addr,
            &format!(
                "GET /api/info HTTP/1.1\r\nHost: {host}\r\nOrigin: http://{host}\r\n{}: {token}\r\n\r\n",
                security::TOKEN_HEADER
            ),
        )
        .0;
        assert!(accepted.contains("200 OK"), "the app's own page is served: {accepted}");

        let page = http_raw(addr, &format!("GET / HTTP/1.1\r\nHost: {host}\r\n\r\n"));
        assert!(page.0.contains("200 OK"), "the page itself needs no token: {}", page.0);
        let html = String::from_utf8_lossy(&page.1);
        assert!(
            html.contains(&format!("content=\"{token}\"")),
            "the served page must carry this run's token"
        );

        let script = http_raw(addr, &format!("GET /app.js HTTP/1.1\r\nHost: {host}\r\n\r\n")).0;
        assert!(script.contains("200 OK"), "static assets need no token: {script}");

        server.join().unwrap();
    }

    #[test]
    fn the_csp_script_token_opens_only_the_read_only_live_routes() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            for _ in 0..2 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut stream, None, &hub);
                }
            }
        });

        let host = format!("127.0.0.1:{}", addr.port());
        let daemon = security::daemon_token();

        let status = http_raw(
            addr,
            &format!("GET /api/live/status?token={daemon} HTTP/1.1\r\nHost: {host}\r\n\r\n"),
        )
        .0;
        assert!(
            status.contains("200 OK"),
            "the in-game script streams cells with its own token: {status}"
        );

        let install = http_raw(
            addr,
            &format!("POST /api/build?token={daemon} HTTP/1.1\r\nHost: {host}\r\nContent-Length: 0\r\n\r\n"),
        )
        .0;
        assert!(
            install.contains("403 Forbidden"),
            "that token must not reach anything that writes: {install}"
        );

        server.join().unwrap();
    }

    #[test]
    fn responses_carry_no_cross_origin_permission() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            for _ in 0..2 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut stream, None, &hub);
                }
            }
        });

        let host = format!("127.0.0.1:{}", addr.port());
        for request in [
            format!("GET / HTTP/1.1\r\nHost: {host}\r\n\r\n"),
            format!(
                "GET /api/info HTTP/1.1\r\nHost: {host}\r\n{}: {}\r\n\r\n",
                security::TOKEN_HEADER,
                security::session_token()
            ),
        ] {
            let (head, _) = http_raw(addr, &request);
            assert!(
                !head.to_ascii_lowercase().contains("access-control-allow-origin"),
                "no response may grant CORS: {head}"
            );
        }

        server.join().unwrap();
    }

    /// Every request to the local server goes through `apiFetch`, which is the only place that
    /// attaches the session token; a bare `fetch` would be answered with 403.
    #[test]
    fn ui_reaches_the_local_server_only_through_api_fetch() {
        let src_ui = Path::new(env!("CARGO_MANIFEST_DIR")).join("src-ui");
        let mut checked = 0;
        for entry in std::fs::read_dir(&src_ui).expect("src-ui").flatten() {
            let path = entry.path();
            if path.extension().and_then(|ext| ext.to_str()) != Some("ts") {
                continue;
            }
            let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
            if name == "api.ts" || name.ends_with(".test.ts") {
                continue;
            }
            let source = std::fs::read_to_string(&path).expect("ui source");
            for (index, line) in source.lines().enumerate() {
                let bare_fetch = line.match_indices("fetch(").any(|(at, _)| {
                    line[..at]
                        .chars()
                        .next_back()
                        .is_none_or(|c| !c.is_alphanumeric() && c != '_' && c != '.')
                });
                assert!(!bare_fetch, "{name}:{}: {}", index + 1, line.trim());
            }
            checked += 1;
        }
        assert!(checked >= 10, "the interface sources must be there");
        assert!(
            UI_INDEX_HTML.contains("name=\"terracorsa-token\""),
            "the served page must carry the token meta tag"
        );
    }

    /// Raw HTTP exchange, so a binary body can be compared byte for byte.
    fn http_raw(addr: std::net::SocketAddr, request: &str) -> (String, Vec<u8>) {
        let mut stream = TcpStream::connect(addr).unwrap();
        stream.write_all(request.as_bytes()).unwrap();
        let mut response = Vec::new();
        stream.read_to_end(&mut response).unwrap();
        let split = response
            .windows(4)
            .position(|window| window == b"\r\n\r\n")
            .expect("end of headers")
            + 4;
        (
            String::from_utf8_lossy(&response[..split]).into_owned(),
            response[split..].to_vec(),
        )
    }

    /// The `Host` and token headers the app's own page sends on every request.
    fn app_auth(addr: std::net::SocketAddr) -> String {
        format!(
            "Host: 127.0.0.1:{}\r\n{}: {}",
            addr.port(),
            security::TOKEN_HEADER,
            security::session_token()
        )
    }

    fn preview_scene_test_guard() -> std::sync::MutexGuard<'static, ()> {
        static LOCK: std::sync::OnceLock<std::sync::Mutex<()>> = std::sync::OnceLock::new();
        LOCK.get_or_init(|| std::sync::Mutex::new(()))
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    #[test]
    fn preview_scene_buffers_and_textures_are_served_by_url() {
        let _guard = preview_scene_test_guard();
        use terracorsa_ac_formats::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};
        use terracorsa_pipeline::encode_preview_scenes;

        let mut scene = Kn5Scene::with_default_assets().expect("default assets");
        let grass = terracorsa_ac_formats::default_material_index("mat_grass");
        let mesh = Kn5Mesh::visual(
            "1GRASS_0_0",
            vec![
                Kn5Vertex::new([0.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([4.0, 1.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                Kn5Vertex::new([0.0, 1.0, 4.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            ],
            vec![0, 1, 2],
            grass,
        );
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(mesh));
        }
        let encoded = encode_preview_scenes([("pueblo.kn5", &scene)]);
        assert_eq!(encoded.meshes.len(), 1);
        assert_eq!(encoded.meshes[0].material, "mat_grass");
        let buffers = encoded.scene.buffers.clone();
        let id = preview_scene::register(encoded.scene);

        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            for _ in 0..3 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut stream, None, &hub);
                }
            }
        });

        let (head, body) = http_raw(
            addr,
            &format!(
                "GET /api/preview/scene.bin?id={id} HTTP/1.1\r\n{}\r\n\r\n",
                app_auth(addr)
            ),
        );
        assert!(head.contains("200 OK"), "unexpected headers: {head}");
        assert!(head.contains("application/octet-stream"));
        assert_eq!(
            body, buffers,
            "the served buffer is the one encoded from the .kn5"
        );

        let mesh = &encoded.meshes[0];
        let positions: Vec<f32> = (0..mesh.vertex_count * 3)
            .map(|i| {
                let start = mesh.position_byte_offset + i * 4;
                f32::from_le_bytes(body[start..start + 4].try_into().unwrap())
            })
            .collect();
        assert_eq!(positions, vec![0.0, 1.0, 0.0, 4.0, 1.0, 0.0, 0.0, 1.0, 4.0]);

        let (head, texture) = http_raw(
            addr,
            &format!(
                "GET /api/preview/texture?id={id}&name=grass.png HTTP/1.1\r\n{}\r\n\r\n",
                app_auth(addr)
            ),
        );
        assert!(head.contains("200 OK"), "unexpected headers: {head}");
        assert!(head.contains("image/png"));
        assert_eq!(&texture[..8], b"\x89PNG\r\n\x1a\n");

        let (head, _) = http_raw(
            addr,
            &format!(
                "GET /api/preview/scene.bin?id=999999 HTTP/1.1\r\n{}\r\n\r\n",
                app_auth(addr)
            ),
        );
        assert!(head.contains("404 Not Found"), "unexpected headers: {head}");
        server.join().unwrap();
    }

    #[test]
    fn retrying_the_aerial_photo_needs_a_preview_that_has_one() {
        let _guard = preview_scene_test_guard();
        use terracorsa_ac_formats::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};
        use terracorsa_pipeline::encode_preview_scenes;

        let mut scene = Kn5Scene::with_default_assets().expect("default assets");
        let grass = terracorsa_ac_formats::default_material_index("mat_grass");
        let mesh = Kn5Mesh::visual(
            "1GRASS_0_0",
            vec![
                Kn5Vertex::new([0.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([4.0, 1.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                Kn5Vertex::new([0.0, 1.0, 4.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            ],
            vec![0, 1, 2],
            grass,
        );
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(mesh));
        }
        let encoded = encode_preview_scenes([("test_track.kn5", &scene)]);
        let id = preview_scene::register(encoded.scene);

        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            for _ in 0..2 {
                if let Ok((mut stream, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut stream, None, &hub);
                }
            }
        });

        let body = r#"{"id":424242}"#;
        let (head, reply) = http_raw(
            addr,
            &format!(
                "POST /api/preview/ortho/retry HTTP/1.1\r\n{}\r\n\
                 Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                app_auth(addr),
                body.len()
            ),
        );
        assert!(head.contains("409 Conflict"), "unexpected headers: {head}");
        assert!(
            String::from_utf8_lossy(&reply).contains("no aerial photo"),
            "a preview without a photo has nothing to refresh: {}",
            String::from_utf8_lossy(&reply)
        );

        // Una escena viva pero sin foto atada responde lo mismo, sin salir a la red.
        let body = format!(r#"{{"id":{id}}}"#);
        let (head, reply) = http_raw(
            addr,
            &format!(
                "POST /api/preview/ortho/retry HTTP/1.1\r\n{}\r\n\
                 Content-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                app_auth(addr),
                body.len()
            ),
        );
        assert!(head.contains("409 Conflict"), "unexpected headers: {head}");
        assert!(String::from_utf8_lossy(&reply).contains("no aerial photo"));
        server.join().unwrap();
    }

    #[test]
    fn a_retried_texture_is_served_instead_of_the_one_the_preview_carried() {
        let _guard = preview_scene_test_guard();
        use terracorsa_ac_formats::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};
        use terracorsa_pipeline::encode_preview_scenes;

        let mut scene = Kn5Scene::with_default_assets().expect("default assets");
        let grass = terracorsa_ac_formats::default_material_index("mat_grass");
        let mesh = Kn5Mesh::visual(
            "1GRASS_0_0",
            vec![
                Kn5Vertex::new([0.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                Kn5Vertex::new([4.0, 1.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                Kn5Vertex::new([0.0, 1.0, 4.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
            ],
            vec![0, 1, 2],
            grass,
        );
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.push(Kn5Node::Mesh(mesh));
        }
        let encoded = encode_preview_scenes([("test_track.kn5", &scene)]);
        let id = preview_scene::register(encoded.scene);
        let tiles = vec![
            terracorsa_pipeline::OrthoTileSummary {
                cell_x: 0,
                cell_z: 0,
                bbox: [40.0, -4.02, 40.0045, -4.0118],
                texture: "terrain_r0c0.png".to_string(),
                side: 1024,
                grid_level: 16,
                available: true,
            },
            terracorsa_pipeline::OrthoTileSummary {
                cell_x: 1,
                cell_z: 0,
                bbox: [40.0, -4.0118, 40.0045, -4.0036],
                texture: "terrain_r1c0.png".to_string(),
                side: 1024,
                grid_level: 16,
                available: false,
            },
        ];
        preview_scene::attach_ortho(id, tiles.clone(), 1);

        assert_eq!(preview_scene::ortho_tiles(id), Some(tiles));
        assert_eq!(preview_scene::good_tiles(id), Some(1));

        // La textura que trajo la escena sigue ahí hasta que un reintento la sustituye.
        let original = preview_scene::texture(id, "grass.png").expect("textura de la escena");
        assert_eq!(preview_scene::texture(id, "terrain_r0c0.png"), None);

        let recomposed = b"\x89PNG\r\n\x1a\nrecompuesta".to_vec();
        let (names, version) = preview_scene::set_ortho_textures(
            id,
            vec![
                ("terrain_r0c0.png".to_string(), recomposed.clone()),
                ("terrain_r1c0.png".to_string(), recomposed.clone()),
            ],
        )
        .expect("sustituidas");
        assert_eq!(names, ["terrain_r0c0.png", "terrain_r1c0.png"]);
        assert_eq!(version, 1);
        assert_eq!(
            preview_scene::texture(id, "terrain_r0c0.png"),
            Some(recomposed.clone())
        );
        assert_eq!(preview_scene::texture(id, "terrain_r1c0.png"), Some(recomposed));
        assert_eq!(
            preview_scene::texture(id, "grass.png"),
            Some(original),
            "las demás texturas de la escena no se tocan"
        );
        preview_scene::record_good_tiles(id, 2);
        assert_eq!(preview_scene::good_tiles(id), Some(2));
    }

    #[test]
    fn preview_scene_registry_keeps_only_the_latest_scene() {
        let _guard = preview_scene_test_guard();
        preview_scene::clear();
        assert_eq!(preview_scene::active_count(), 0);

        let first = preview_scene::register(terracorsa_pipeline::PreviewScene {
            buffers: vec![1, 2, 3],
            textures: Vec::new(),
        });
        assert_eq!(preview_scene::active_count(), 1);
        assert!(preview_scene::get(first).is_some());

        let second = preview_scene::register(terracorsa_pipeline::PreviewScene {
            buffers: vec![4, 5, 6],
            textures: Vec::new(),
        });
        assert_eq!(preview_scene::active_count(), 1);
        assert!(
            preview_scene::get(first).is_none(),
            "registering a new preview must evict the previous scene"
        );
        assert!(preview_scene::get(second).is_some());
        preview_scene::clear();
    }

    #[test]
    fn a_cache_filled_by_one_profile_serves_the_others() {
        let (_dir, hub) = isolated_test_hub();
        let cache_dir = hub.cache_dir();
        let bbox = BoundingBox::new(40.700, -4.100, 40.710, -4.090).unwrap();

        let osm_key = OsmDiskCache::cache_key(&bbox, &OverpassClient::build_query(&bbox));
        std::fs::write(OsmDiskCache::new(cache_dir, None).path_for(&osm_key), b"{}").unwrap();
        let elev_cache = ElevationDiskCache::new(cache_dir, None);
        for tile in terracorsa_core_geo::providers::spain::mdt_lattice_tiles(&bbox).unwrap() {
            let elev_key = terracorsa_core_geo::providers::spain::mdt_tile_cache_key(
                terracorsa_core_geo::IgnMdtDataset::Mdt05,
                &tile,
            );
            std::fs::write(elev_cache.path_for(&elev_key), b"").unwrap();
        }

        // La caché la llena un solo perfil: las teselas globales que pide el medio.
        let ortho_cache = OrthoDiskCache::new(cache_dir, None);
        let medium = terracorsa_pipeline::plan_box_terrain_tiles(
            &bbox,
            ResourceProfile::Medium.mesh_cell_size_m(),
            &[],
        );
        let written = terracorsa_pipeline::plan_ortho_grid_tiles(&medium);
        assert!(!written.is_empty(), "el plan de losetas tiene que pedir alguna");
        for tile in &written {
            let key = tile.cache_key(PNOA_CACHE_TAG, ORTHO_GRID_TILE_PIXELS);
            std::fs::write(ortho_cache.path_for(&key, "jpg"), b"img").unwrap();
        }

        let local = local_data_availability(&hub, &bbox, &[]);
        assert!(local.osm_cached, "the OSM response is in the cache");
        assert!(local.elevation_cached, "the DEM is in the cache");
        assert!(!local.ortho_uncovered, "the box is inside the PNOA coverage");
        assert!(
            local.ortho_tiles[ResourceProfile::Medium.cli_name()].is_complete(),
            "el perfil que llenó la caché la tiene entera: {:?}",
            local.ortho_tiles[ResourceProfile::Medium.cli_name()]
        );
        for profile in ResourceProfile::all() {
            let coverage = local.ortho_tiles[profile.cli_name()];
            // Todos los perfiles cortan el terreno con la misma rejilla, así que piden exactamente
            // las mismas teselas: la caché que llenó uno sirve entera para los otros.
            assert_eq!(
                coverage,
                local.ortho_tiles[ResourceProfile::Medium.cli_name()],
                "{profile:?} tiene que pedir las mismas teselas que los demás"
            );
            assert!(
                coverage.is_complete(),
                "cambiar de perfil no puede volver a descargar la zona: {profile:?} {coverage:?}"
            );
        }
    }

    #[test]
    fn an_empty_cache_leaves_every_photo_tile_to_the_network() {
        let (_dir, hub) = isolated_test_hub();
        // Otra caja, lejos de la que llena el otro test: ni una tesela suya está en disco.
        let bbox = BoundingBox::new(40.600, -4.300, 40.610, -4.290).expect("caja");
        let local = local_data_availability(&hub, &bbox, &[]);
        for profile in ResourceProfile::all() {
            let coverage = local.ortho_tiles[profile.cli_name()];
            assert!(
                coverage.total > 0,
                "{profile:?} tiene que pedir teselas: {coverage:?}"
            );
            assert_eq!(coverage.cached, 0, "{profile:?}: {coverage:?}");
            assert_eq!(coverage.missing(), coverage.total);
        }
        assert!(!local.ortho_uncovered);
    }

    #[test]
    fn a_route_narrows_the_photo_plan_to_the_cells_it_crosses() {
        let (_dir, hub) = isolated_test_hub();
        // 3,3 km × 2,5 km, con una ruta corta en una esquina.
        let bbox = BoundingBox::new(40.600, -4.300, 40.630, -4.270).expect("caja");
        let everywhere = local_data_availability(&hub, &bbox, &[]);
        let along = local_data_availability(
            &hub,
            &bbox,
            &[[40.600, -4.300], [40.610, -4.290]],
        );
        let medium = ResourceProfile::Medium.cli_name();
        assert!(
            along.ortho_tiles[medium].total < everywhere.ortho_tiles[medium].total,
            "la ruta recorta el plan: {:?} vs {:?}",
            along.ortho_tiles[medium],
            everywhere.ortho_tiles[medium]
        );
    }

    #[test]
    fn a_finished_photo_phase_teaches_the_estimate_how_long_a_tile_takes() {
        let mut timings = TimingBook::default();
        // Ocho teselas pedidas, tres de la caché: cinco vinieron de la red en seis segundos.
        observe_photo_phase(&mut timings, 8, 3, 6_000);
        assert_eq!(timings.ortho_tile_samples(), 1);
        assert!(
            (timings.ortho_tile_ms() - 1_200.0).abs() < 1.0,
            "{} ms por tesela",
            timings.ortho_tile_ms()
        );

        // Una tirada que no pidió nada a la red no enseña nada nuevo.
        observe_photo_phase(&mut timings, 8, 8, 40);
        assert_eq!(timings.ortho_tile_samples(), 1);
    }

    /// Private isolated cache and config directories per test: prevents cross-test races on
    /// process-wide env vars, shared fixture files, or the user's real `~/.cache/terracorsa`.
    fn isolated_test_hub() -> (tempfile::TempDir, Arc<regions::RegionsHub>) {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        let config = dir.path().join("config");
        std::fs::create_dir_all(&cache).unwrap();
        std::fs::create_dir_all(&config).unwrap();
        let hub = regions::RegionsHub::new(
            cache,
            config,
            Arc::new(terracorsa_core_geo::MockHttpTransport::new()),
        );
        (dir, hub)
    }

    /// Roads for the auto-trace tests, stored where `resolve_osm` looks for Overpass responses.
    fn write_osm_fixture(cache: &std::path::Path, bbox: [f64; 4]) {
        let lats = [40.1760_f64, 40.1840, 40.1920, 40.2000];
        let lons = [-5.6000_f64, -5.5750, -5.5500, -5.5250];
        let mut elements = Vec::new();
        let mut next_node = 1_i64;
        let mut node_ids = vec![vec![0_i64; lons.len()]; lats.len()];
        for (row, lat) in lats.iter().enumerate() {
            for (col, lon) in lons.iter().enumerate() {
                node_ids[row][col] = next_node;
                elements.push(serde_json::json!({
                    "type": "node", "id": next_node, "lat": lat, "lon": lon
                }));
                next_node += 1;
            }
        }
        let mut next_way = 1_000_i64;
        for row in 0..lats.len() {
            for col in 0..lons.len() {
                if col + 1 < lons.len() {
                    elements.push(serde_json::json!({
                        "type": "way", "id": next_way,
                        "nodes": [node_ids[row][col], node_ids[row][col + 1]],
                        "tags": { "highway": "residential" }
                    }));
                    next_way += 1;
                }
                if row + 1 < lats.len() {
                    let highway = if col % 2 == 0 { "residential" } else { "track" };
                    elements.push(serde_json::json!({
                        "type": "way", "id": next_way,
                        "nodes": [node_ids[row][col], node_ids[row + 1][col]],
                        "tags": { "highway": highway }
                    }));
                    next_way += 1;
                }
            }
        }
        let bbox = terracorsa_core_geo::BoundingBox::new(bbox[0], bbox[1], bbox[2], bbox[3])
            .expect("fixture bbox");
        let tag = terracorsa_core_geo::providers::cache::quantized_bbox_tag(&bbox);
        let raw = serde_json::json!({ "elements": elements }).to_string();
        std::fs::write(cache.join(format!("osm_{tag}.json")), raw).unwrap();
    }

    #[test]
    fn serves_embedded_ui_estimate_and_preview_api() {
        let (_dir, hub) = isolated_test_hub();
        let srv_hub = Arc::clone(&hub);
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        std::thread::spawn(move || {
            for _ in 0..4 {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &srv_hub);
                }
            }
        });

        // 1. GET /
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(format!("GET / HTTP/1.1\r\n{}\r\n\r\n", app_auth(addr)).as_bytes())
                .unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"));
            assert!(resp.contains("TerraCorsa"));
        }

        // 2. GET /api/info
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(format!("GET /api/info HTTP/1.1\r\n{}\r\n\r\n", app_auth(addr)).as_bytes())
                .unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("logical_cores"));
        }

        // 3. POST /api/estimate
        {
            let body = r#"{"min_lat":40.76,"min_lon":-4.02,"max_lat":40.80,"max_lon":-3.98}"#;
            let req = format!(
                "POST /api/estimate HTTP/1.1\r\n{}\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("area_km2"));
            assert!(resp.contains("estimated_peak_ram_mb"));
            assert!(resp.contains("estimated_network_secs"));
            assert!(resp.contains("network"));
            assert!(resp.contains("local"));
        }

        // 4. POST /api/preview without any OSM data: the structured error, never a synthetic track
        {
            let body = r#"{"slug":"navacerrada_test","mode":"rally","profile":"fast","online":false,"grid_slots":18,"bbox":[40.768,-4.022,40.798,-3.992]}"#;
            let req = format!(
                "POST /api/preview HTTP/1.1\r\n{}\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("409 Conflict"), "unexpected response: {resp}");
            let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
            let parsed: serde_json::Value = serde_json::from_str(json_part).unwrap();
            assert_eq!(parsed["error"], "no_osm_data");
            assert!(
                parsed["message"]
                    .as_str()
                    .unwrap_or("")
                    .contains("No hay datos de OSM"),
                "unexpected message: {json_part}"
            );
        }
    }

    #[test]
    fn kn5_texture_settings_do_not_flip_the_image_vertically() {
        // El `.kn5` guarda las UV con la fila 0 arriba (convención DirectX) y three da la vuelta
        // a los mapas por defecto: sin `flipY = false` los árboles salen boca abajo y las
        // señales del revés. El ajuste vive en `kn5TextureSettings`, que se usa para el color y
        // para los normales.
        assert!(
            UI_APP_JS.contains("kn5TextureSettings"),
            "the .kn5 texture path must go through kn5TextureSettings"
        );
        assert!(
            UI_APP_JS.contains("flipY: false"),
            "the .kn5 textures must be uploaded without three's vertical flip"
        );
        assert!(
            UI_APP_JS.contains("texture.flipY = settings.flipY")
                || UI_APP_JS.contains("texture.flipY = settings2.flipY"),
            "kn5TextureSettings must be the one that decides flipY"
        );
        assert!(
            !UI_APP_JS.contains("flipY: true"),
            "no .kn5 texture may be flipped"
        );
    }

    #[test]
    fn ui_ships_three_and_leaflet_inside_the_bundle_without_any_cdn() {
        for text in [UI_INDEX_HTML, UI_APP_JS, UI_STYLE_CSS] {
            for cdn in ["unpkg.com", "cdn.jsdelivr.net", "cdnjs.cloudflare.com"] {
                assert!(
                    !text.contains(cdn),
                    "the app must render without a network: it still loads {cdn}"
                );
            }
        }
        assert!(
            UI_APP_JS.contains("REVISION = \"160\""),
            "three r160 must ride inside the bundle"
        );
        assert!(
            UI_APP_JS.contains("leaflet-pane"),
            "Leaflet (JavaScript and its stylesheet) must ride inside the bundle"
        );
        assert!(UI_INDEX_HTML.contains("id=\"viewer-fps\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-toggle-aids\""));
        assert!(
            !UI_INDEX_HTML.contains("unpkg.com"),
            "index.html must not load three or Leaflet from a CDN"
        );
    }

    #[test]
    fn the_viewer_journal_times_the_request_the_buffer_and_the_mount() {
        // El usuario ve los tiempos del visor en el mismo registro que las fases del servidor.
        for line in [
            "Tiempos de la petición",
            "Búfer de la escena:",
            "Montaje en el visor:",
        ] {
            assert!(
                UI_APP_JS.contains(line),
                "el visor tiene que medir y registrar «{line}»"
            );
        }
    }

    #[test]
    fn window_control_endpoints_dispatch_commands_and_ui_has_custom_titlebar_without_emojis() {
        use std::sync::Mutex;

        assert!(UI_INDEX_HTML.contains("id=\"titlebar\""));
        assert!(UI_INDEX_HTML.contains("id=\"win-close\""));
        assert!(UI_INDEX_HTML.contains("id=\"win-minimize\""));
        assert!(UI_INDEX_HTML.contains("id=\"win-maximize\""));
        assert!(
            !UI_INDEX_HTML.contains("<select"),
            "UI must use custom neumorphic dropdowns, not native <select>"
        );
        assert!(UI_INDEX_HTML.contains("fd-dropdown"));
        assert!(UI_INDEX_HTML.contains("stage-popover"));
        assert!(UI_INDEX_HTML.contains("stage-toast"));
        assert!(UI_INDEX_HTML.contains("<textarea id=\"status-box\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-copy-log\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-log-path\""));
        assert!(UI_INDEX_HTML.contains("id=\"ortho-notice\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-ortho-retry\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-ortho-close\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-tool-center\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-grid-dec\""));
        assert!(UI_INDEX_HTML.contains("id=\"grid-cars-input\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-grid-inc\""));
        assert!(UI_INDEX_HTML.contains("icon-max"));
        assert!(UI_INDEX_HTML.contains("icon-restore"));
        assert!(UI_INDEX_HTML.contains("data-i18n=\"viewer.controls.cheat3d\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-toggle-roads-overlay\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-stage-search\""));
        assert!(UI_INDEX_HTML.contains("id=\"stage-surface\""));
        assert!(UI_INDEX_HTML.contains("id=\"stage-results\""));
        assert!(UI_APP_JS.contains("/api/stage-search"));
        assert!(UI_INDEX_HTML.contains("id=\"btn-drop-here\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-back-aerial\""));
        assert!(UI_INDEX_HTML.contains("id=\"street-panel\""));
        assert!(!UI_INDEX_HTML.contains("ingame"), "the in-game view is gone");
        assert!(UI_INDEX_HTML.contains("id=\"btn-map-undo\""));
        assert!(UI_INDEX_HTML.contains("id=\"slider-move-speed\""));
        assert!(UI_INDEX_HTML.contains("id=\"sidebar-3d-controls\""));
        assert!(UI_INDEX_HTML.contains("id=\"inspector\""));
        assert!(UI_INDEX_HTML.contains("id=\"map-tool-hint\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-open-gsv\""));
        assert!(UI_INDEX_HTML.contains("class=\"library-action-dock\""));
        assert!(UI_INDEX_HTML.contains("id=\"live-daemon-card\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-live-tray\""));
        assert!(UI_INDEX_HTML.contains("id=\"route-style-selector\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-auto-trace-route\""));
        assert!(UI_INDEX_HTML.contains("id=\"popover-controls\""));
        assert!(UI_INDEX_HTML.contains("id=\"tel3d-road\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-settings\""));
        assert!(UI_INDEX_HTML.contains("id=\"settings-panel\""));
        assert!(UI_INDEX_HTML.contains("id=\"regions-tree\""));
        assert!(UI_INDEX_HTML.contains("id=\"regions-installed-list\""));
        assert!(UI_INDEX_HTML.contains("id=\"regions-queue\""));
        assert!(UI_INDEX_HTML.contains("id=\"update-period-selector\""));
        assert!(UI_INDEX_HTML.contains("id=\"when-uncovered-dropdown\""));
        assert!(UI_INDEX_HTML.contains("id=\"cache-rows\""));
        assert!(UI_INDEX_HTML.contains("id=\"map-coverage\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-coverage-download\""));
        assert!(UI_INDEX_HTML.contains("id=\"no-osm-dialog\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-no-osm-download\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-no-osm-online\""));
        assert!(UI_INDEX_HTML.contains("id=\"no-elevation-dialog\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-no-elevation-retry\""));
        assert!(UI_INDEX_HTML.contains("id=\"btn-no-elevation-flat\""));
        assert!(UI_STYLE_CSS.contains(".settings-overlay"));
        assert!(UI_STYLE_CSS.contains(".settings-card"));
        assert!(UI_STYLE_CSS.contains(".region-progress-fill"));
        assert!(UI_STYLE_CSS.contains(".map-coverage"));
        assert!(UI_STYLE_CSS.contains(".dialog-card"));
        assert!(UI_APP_JS.contains("no_osm_data"));
        assert!(UI_APP_JS.contains("no_elevation_data"));
        assert!(UI_APP_JS.contains("allow_flat_terrain"));
        assert!(UI_APP_JS.contains("fill_catastro_buildings"));
        assert!(UI_INDEX_HTML.contains("id=\"toggle-surface-core\""));
        assert!(UI_APP_JS.contains("surface_core"));
        assert!(UI_APP_JS.contains("Zona personalizada"));
        assert!(UI_APP_JS.contains("resolveZone"));
        assert!(UI_APP_JS.contains("/api/regions/which"));
        assert!(UI_APP_JS.contains("/api/regions/download"));
        assert!(UI_APP_JS.contains("/api/regions/rechunk"));
        assert!(UI_APP_JS.contains("/api/cache/usage"));
        assert!(UI_INDEX_HTML.contains("textures-section"));
        assert!(UI_APP_JS.contains("/api/textures/status"));
        assert!(UI_APP_JS.contains("/api/textures/download"));
        assert!(UI_APP_JS.contains("/api/textures/remove"));
        assert!(UI_APP_JS.contains("Downloading photographic textures in the background"));
        assert!(UI_STYLE_CSS.contains(".texture-notice"));
        assert!(!UI_INDEX_HTML.contains("codriver-hud"));
        assert!(!UI_INDEX_HTML.contains("btn-toggle-codriver"));
        assert!(!UI_APP_JS.contains("codriver-hud"));
        assert!(UI_STYLE_CSS.contains(".library-action-dock"));
        assert!(UI_STYLE_CSS.contains(".live-daemon-card"));
        assert!(UI_STYLE_CSS.contains(".fd-popover-card.collapsed .popover-toggle-btn svg"));
        assert!(UI_STYLE_CSS.contains(".notif-dot.visible"));
        for ui_text in [UI_INDEX_HTML, UI_APP_JS, UI_STYLE_CSS] {
            assert!(
                !ui_text
                    .chars()
                    .any(|c| matches!(c as u32, 0x2600..=0x27BF | 0x1F300..=0x1FAFF)),
                "UI assets must not contain emojis"
            );
        }

        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let received = Arc::new(Mutex::new(Vec::new()));
        let rec_clone = Arc::clone(&received);
        let handler: WindowHandler = Arc::new(move |cmd| {
            rec_clone.lock().unwrap().push(cmd);
        });

        let srv = std::thread::spawn(move || {
            for _ in 0..6 {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, Some(&handler), &hub);
                }
            }
        });

        for path in [
            "/api/window/minimize",
            "/api/window/maximize",
            "/api/window/drag",
            "/api/window/tray",
            "/api/window/restore",
            "/api/window/close",
        ] {
            let mut c = TcpStream::connect(addr).unwrap();
            let req = format!(
                "POST {path} HTTP/1.1\r\n{}\r\nContent-Length: 0\r\n\r\n",
                app_auth(addr)
            );
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(
                resp.contains("200 OK"),
                "unexpected response for {path}: {resp}"
            );
        }

        srv.join().unwrap();
        assert_eq!(
            *received.lock().unwrap(),
            vec![
                WindowCommand::Minimize,
                WindowCommand::ToggleMaximize,
                WindowCommand::Drag,
                WindowCommand::Tray,
                WindowCommand::Restore,
                WindowCommand::Close,
            ]
        );
    }

    #[test]
    fn live_daemon_status_activate_and_cell_stream_endpoints_work() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        set_live_daemon_port(addr.port());
        let out_dir =
            std::env::temp_dir().join(format!("terracorsa_app_live_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&out_dir);

        let srv = std::thread::spawn(move || {
            for _ in 0..4 {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &hub);
                }
            }
        });

        // 1. POST /api/live/activate (register without full build for fast unit test, then stream cell)
        {
            let body = serde_json::json!({
                "slug": "live_test_stage",
                "mode": "rally",
                "profile": "fast",
                "online": false,
                "ac_tracks_dir": out_dir.to_string_lossy(),
                "minimize_to_tray": false,
                "build_track": false,
                "bbox": [40.768, -4.022, 40.798, -3.992]
            })
            .to_string();
            let req = format!(
                "POST /api/live/activate HTTP/1.1\r\n{}\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"), "activate failed: {resp}");
            assert!(resp.contains("\"active\":true"));
        }

        // 2. GET /api/live/cell?slug=live_test_stage&gx=0&gz=1
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(
                format!(
                    "GET /api/live/cell?slug=live_test_stage&gx=0&gz=1 HTTP/1.1\r\n{}\r\n\r\n",
                    app_auth(addr)
                )
                .as_bytes(),
            )
            .unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"), "live cell failed: {resp}");
            assert!(
                resp.contains("chunks/cell_0_1.kn5"),
                "missing file field: {resp}"
            );
            assert!(
                resp.contains("\"cached\":false"),
                "expected fresh generation: {resp}"
            );
        }

        // 3. Second GET /api/live/cell hits disk cache
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(
                format!(
                    "GET /api/live/cell?slug=live_test_stage&gx=0&gz=1 HTTP/1.1\r\n{}\r\n\r\n",
                    app_auth(addr)
                )
                .as_bytes(),
            )
            .unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(
                resp.contains("\"cached\":true"),
                "expected cached cell: {resp}"
            );
        }

        // 4. GET /api/live/status reflects streamed cell count and daemon_url
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(
                format!("GET /api/live/status HTTP/1.1\r\n{}\r\n\r\n", app_auth(addr)).as_bytes(),
            )
            .unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"));
            assert!(resp.contains("live_test_stage"));
            assert!(resp.contains(&format!("127.0.0.1:{}", addr.port())));
        }

        srv.join().unwrap();
        let kn5 = out_dir.join("live_test_stage/chunks/cell_0_1.kn5");
        assert!(kn5.exists(), "expected KN5 file at {}", kn5.display());
        let bytes = std::fs::read(&kn5).unwrap();
        assert!(bytes.starts_with(b"sc6969"));
        let _ = std::fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn the_card_request_keeps_the_metadata_by_default_and_carries_the_user_name() {
        let plain: BuildApiRequest = serde_json::from_str(
            r#"{"slug":"tramo_norte","mode":"rally","profile":"fast","bbox":[0.0,0.0,1.0,1.0]}"#,
        )
        .expect("request without the card fields");
        assert_eq!(plain.name, None, "an old client sends no name");
        assert!(plain.include_metadata, "the card keeps its fields by default");
        assert_eq!(plain.lang, CardLanguage::Spanish);

        let named: BuildApiRequest = serde_json::from_str(
            r#"{"slug":"tramo_norte","mode":"rally","profile":"fast","bbox":[0.0,0.0,1.0,1.0],
                "name":"Tramo Norte","include_metadata":false,"lang":"en"}"#,
        )
        .expect("request with the card fields");
        assert_eq!(named.name.as_deref(), Some("Tramo Norte"));
        assert!(!named.include_metadata);
        assert_eq!(named.lang, CardLanguage::English);
    }

    #[test]
    fn progress_endpoint_returns_json_snapshot() {
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection(&mut s);
            }
        });
        let mut c = TcpStream::connect(addr).unwrap();
        c.write_all(
            format!("GET /api/progress HTTP/1.1\r\n{}\r\n\r\n", app_auth(addr)).as_bytes(),
        )
        .unwrap();
        let mut resp = String::new();
        c.read_to_string(&mut resp).unwrap();
        srv.join().unwrap();
        assert!(resp.contains("200 OK"), "unexpected response: {resp}");
        assert!(
            resp.contains("\"phase_index\""),
            "missing phase_index: {resp}"
        );
        assert!(
            resp.contains("\"total_phases\""),
            "missing total_phases: {resp}"
        );
    }

    #[test]
    fn log_location_endpoint_points_at_the_daily_file_and_the_journal_is_written() {
        let (_dir, hub) = isolated_test_hub();
        let config = hub.config_dir().to_path_buf();
        let srv_hub = Arc::clone(&hub);
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = std::thread::spawn(move || {
            if let Ok((mut stream, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut stream, None, &srv_hub);
            }
        });

        let (head, body) = http_raw(
            addr,
            &format!(
                "GET /api/log/location HTTP/1.1\r\n{}\r\n\r\n",
                app_auth(addr)
            ),
        );
        assert!(head.contains("200 OK"), "unexpected headers: {head}");
        let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
        let path = json["path"].as_str().expect("path");
        let logs_dir = config.join("logs").to_string_lossy().into_owned();
        assert!(path.starts_with(logs_dir.as_str()));
        assert!(path.ends_with(".log"), "daily file must be a .log: {path}");
        assert!(
            Path::new(path).parent().unwrap().is_dir(),
            "the log folder must exist so the user can open it"
        );
        assert!(json["dir"].as_str().unwrap().ends_with("logs"));
        assert_eq!(
            Path::new(path),
            terracorsa_pipeline::journal::daily_log_path(&config),
            "the endpoint points at the file of the day it is asked on"
        );
        assert!(
            Path::new(path).is_file(),
            "the daily file exists from the first request, so the path the UI copies opens"
        );
        server.join().unwrap();

        let run = terracorsa_pipeline::journal::RunJournal::begin("Prueba de registro");
        run.record("OSM", "caché de disco", "una calle", None);
        let saved =
            persist_activity_log(&config, &run.entries()).expect("the journal must be written");
        let text = std::fs::read_to_string(&saved).unwrap();
        assert!(text.contains("Inicio · app · Prueba de registro"));
        assert!(text.contains("OSM · caché de disco · una calle"));
    }

    #[test]
    fn log_location_follows_the_clock_past_midnight() {
        let (_dir, hub) = isolated_test_hub();

        let before = {
            let _clock =
                terracorsa_pipeline::journal::pin_clock(2026, 11, 18, 23, 59).expect("23:59");
            log_location(&hub)
        };
        let after = {
            let _clock =
                terracorsa_pipeline::journal::pin_clock(2026, 11, 19, 0, 1).expect("00:01");
            log_location(&hub)
        };

        assert!(
            before.path.ends_with("terracorsa-2026-11-18.log"),
            "before midnight the answer is the 18th: {before:?}"
        );
        assert!(
            after.path.ends_with("terracorsa-2026-11-19.log"),
            "past midnight the answer is the 19th: {after:?}"
        );
        assert!(
            Path::new(&after.path).is_file(),
            "the new day's file exists: {}",
            after.path
        );
    }

    #[test]
    fn open_url_rejects_non_http_schemes() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut s, None, &hub);
            }
        });
        let body = r#"{"url":"file:///etc/passwd"}"#;
        let mut c = TcpStream::connect(addr).unwrap();
        let req = format!(
            "POST /api/open-url HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
            app_auth(addr),
            body.len(),
            body
        );
        c.write_all(req.as_bytes()).unwrap();
        let mut resp = String::new();
        c.read_to_string(&mut resp).unwrap();
        srv.join().unwrap();
        assert!(
            resp.contains("400 Bad Request"),
            "expected 400 for file:// URL: {resp}"
        );
    }

    #[test]
    fn installing_into_a_folder_that_is_not_there_says_so_instead_of_creating_it() {
        let (dir, hub) = isolated_test_hub();
        let missing = dir.path().join("no_game_here");
        let body = format!(
            r#"{{"slug":"nowhere","mode":"rally","profile":"tranquilo","online":false,"bbox":[40.17,-5.62,40.20,-5.52],"ac_tracks_dir":{}}}"#,
            serde_json::to_string(&missing.to_string_lossy()).unwrap()
        );
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let server = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut s, None, &hub);
            }
        });
        let (head, answer) = http_raw(
            addr,
            &format!(
                "POST /api/install HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            ),
        );
        server.join().unwrap();
        assert!(head.contains("400 Bad Request"), "unexpected headers: {head}");
        let answer: serde_json::Value = serde_json::from_slice(&answer).expect("error body");
        let error = answer["error"].as_str().unwrap_or_default();
        assert!(error.starts_with("No encuentro la carpeta de Assetto Corsa"), "{error}");
        assert!(!missing.exists());
    }

    #[test]
    fn preview_without_any_elevation_is_a_typed_error_until_the_user_accepts_a_flat_track() {
        let (_dir, hub) = isolated_test_hub();
        let bbox = [40.1710, -5.6290, 40.2060, -5.5240];
        write_osm_fixture(hub.cache_dir(), bbox);

        let request = |allow_flat: bool| {
            format!(
                r#"{{"slug":"elevation_dialog_test","mode":"rally","profile":"fast","online":false,"bbox":{},"allow_flat_terrain":{allow_flat}}}"#,
                serde_json::to_string(&bbox).unwrap()
            )
        };
        let post = |body: &str| {
            let (listener, addr) = start_server("127.0.0.1:0").unwrap();
            let srv_hub = Arc::clone(&hub);
            let server = std::thread::spawn(move || {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &srv_hub);
                }
            });
            let (head, body) = http_raw(
                addr,
                &format!(
                    "POST /api/preview HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                    app_auth(addr),
                    body.len(),
                    body
                ),
            );
            server.join().unwrap();
            (head, body)
        };

        // Without a cached DEM and without permission: the interface gets the structured error
        // the "generate flat anyway?" dialog is built from, never a flat track.
        let (head, body) = post(&request(false));
        assert!(head.contains("409 Conflict"), "unexpected headers: {head}");
        let parsed: serde_json::Value =
            serde_json::from_slice(&body).expect("structured error body");
        // The whole body goes with the failure: the box has its OSM fixture written in the cache
        // of this very hub, so anything but `no_elevation_data` here must say which data it
        // missed (and which region it suggests) instead of only the two error codes.
        assert_eq!(
            parsed["error"], "no_elevation_data",
            "unexpected body: {parsed}"
        );
        assert!(
            parsed["provider"].as_str().unwrap_or("").contains("IGN"),
            "the dialog needs the provider that was due: {parsed}"
        );
        assert!(
            !parsed["reason"].as_str().unwrap_or("").is_empty(),
            "the dialog needs the reason: {parsed}"
        );

        // Accepting flat ground explicitly is the only way to get a track without relief.
        let (head, body) = post(&request(true));
        assert!(head.contains("200 OK"), "unexpected headers: {head}");
        let parsed: serde_json::Value = serde_json::from_slice(&body).expect("summary body");
        let warnings = parsed["warnings"].to_string();
        assert!(
            warnings.contains("flat ground") && warnings.contains("request"),
            "the summary must say the flat ground was the user's choice: {warnings}"
        );
    }

    #[test]
    fn snap_route_endpoint_without_offline_data_returns_a_structured_error() {
        let (_dir, hub) = isolated_test_hub();
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut s, None, &hub);
            }
        });
        let body = r#"{"bbox":[40.768,-4.022,40.798,-3.992],"waypoints":[[40.781,-4.010],[40.785,-4.003]],"online":false}"#;
        let mut c = TcpStream::connect(addr).unwrap();
        let req = format!(
            "POST /api/snap-route HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
            app_auth(addr),
            body.len(),
            body
        );
        c.write_all(req.as_bytes()).unwrap();
        let mut resp = String::new();
        c.read_to_string(&mut resp).unwrap();
        srv.join().unwrap();
        assert!(
            resp.contains("409 Conflict"),
            "expected 409 Conflict: {resp}"
        );
        let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
        let parsed: serde_json::Value = serde_json::from_str(json_part).unwrap();
        assert_eq!(
            parsed["error"], "no_osm_data",
            "unexpected body: {json_part}"
        );
    }

    #[test]
    fn snap_route_endpoint_supports_auto_trace_strategies_and_realistic_estimate() {
        let (_dir, hub) = isolated_test_hub();
        write_osm_fixture(hub.cache_dir(), [40.1710, -5.6290, 40.2060, -5.5240]);
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            for _ in 0..4 {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &hub);
                }
            }
        });

        for style in ["full_road", "urban_circuit", "mixed_gravel"] {
            let body = serde_json::json!({
                "bbox": [40.1710, -5.6290, 40.2060, -5.5240],
                "waypoints": [],
                "online": false,
                "route_style": style,
                "auto_route": true,
                "is_circuit": style == "urban_circuit"
            })
            .to_string();
            let req = format!(
                "POST /api/snap-route HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"), "auto-route {style} failed: {resp}");
            let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
            let parsed: serde_json::Value = serde_json::from_str(json_part).unwrap();
            assert!(
                parsed["snapped_waypoints"]
                    .as_array()
                    .is_some_and(|a| a.len() >= 2),
                "expected >=2 auto-traced waypoints for {style}: {json_part}"
            );
            assert!(
                parsed["total_length_m"].as_f64().unwrap_or(0.0) > 100.0,
                "expected non-trivial length for {style}"
            );
        }

        // Verify /api/estimate returns realistic Rust RSS bounds
        {
            let body =
                r#"{"min_lat":40.1710,"min_lon":-5.6290,"max_lat":40.2060,"max_lon":-5.5240}"#;
            let req = format!(
                "POST /api/estimate HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            assert!(resp.contains("200 OK"));
            let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
            let parsed: serde_json::Value = serde_json::from_str(json_part).unwrap();
            let profiles = parsed["profiles"].as_array().unwrap();
            assert_eq!(profiles.len(), 3);
            for p in profiles {
                let ram = p["estimated_peak_ram_mb"].as_f64().unwrap();
                assert!((200.0..16_000.0).contains(&ram), "expected a realistic peak, got {ram} MB");
            }
        }

        srv.join().unwrap();
    }

    #[test]
    fn estimate_endpoint_uses_the_build_mode_for_the_memory_model() {
        let (_dir, hub) = isolated_test_hub();
        let post_estimate = |mode: Option<&str>| -> serde_json::Value {
            let srv_hub = Arc::clone(&hub);
            let (listener, addr) = start_server("127.0.0.1:0").unwrap();
            let srv = std::thread::spawn(move || {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &srv_hub);
                }
            });
            let mut body = serde_json::json!({
                "min_lat": 40.1710,
                "min_lon": -5.6290,
                "max_lat": 40.2060,
                "max_lon": -5.5240
            });
            if let Some(mode) = mode {
                body["mode"] = serde_json::json!(mode);
            }
            let body = body.to_string();
            let req = format!(
                "POST /api/estimate HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            );
            let mut c = TcpStream::connect(addr).unwrap();
            c.write_all(req.as_bytes()).unwrap();
            let mut resp = String::new();
            c.read_to_string(&mut resp).unwrap();
            srv.join().unwrap();
            let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
            serde_json::from_str(json_part).unwrap()
        };
        let medium_ram = |report: &serde_json::Value| -> f64 {
            report["profiles"]
                .as_array()
                .unwrap()
                .iter()
                .find(|p| p["cli_name"] == "medium")
                .and_then(|p| p["estimated_peak_ram_mb"].as_f64())
                .unwrap()
        };
        let stage = post_estimate(Some("stage"));
        let open = post_estimate(Some("free_roam"));
        assert!(
            medium_ram(&open) > medium_ram(&stage),
            "una zona libre estima más RAM que un tramo de la misma caja: {} vs {}",
            medium_ram(&open),
            medium_ram(&stage)
        );
        // Sin modo (petición antigua) se estima como un tramo.
        assert_eq!(medium_ram(&post_estimate(None)), medium_ram(&stage));
    }

    #[test]
    fn stage_search_endpoint_returns_fiche_and_waypoints() {
        let (_dir, hub) = isolated_test_hub();
        write_osm_fixture(hub.cache_dir(), [40.1710, -5.6290, 40.2060, -5.5240]);
        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut s, None, &hub);
            }
        });
        let body = serde_json::json!({
            "bbox": [40.1710, -5.6290, 40.2060, -5.5240],
            "online": false,
            "surface": "asphalt",
            "km_min": 2.5,
            "km_max": 5.0
        })
        .to_string();
        let req = format!(
            "POST /api/stage-search HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
            app_auth(addr),
            body.len(),
            body
        );
        let mut c = TcpStream::connect(addr).unwrap();
        c.write_all(req.as_bytes()).unwrap();
        let mut resp = String::new();
        c.read_to_string(&mut resp).unwrap();
        srv.join().unwrap();
        assert!(resp.contains("200 OK"), "stage search failed: {resp}");
        let json_part = resp.split("\r\n\r\n").nth(1).unwrap_or("");
        let parsed: serde_json::Value = serde_json::from_str(json_part).unwrap();
        assert!(
            parsed["elapsed_ms"].as_u64().unwrap_or(u64::MAX) < 10_000,
            "la búsqueda se fue de tiempo: {json_part}"
        );
        let candidates = parsed["candidates"].as_array().expect("candidates");
        assert!(!candidates.is_empty(), "sin candidatos: {json_part}");
        for candidate in candidates {
            let length = candidate["length_m"].as_f64().unwrap();
            assert!(
                (2500.0..=5000.0).contains(&length),
                "longitud fuera del rango pedido: {length}"
            );
            assert!(
                candidate["waypoints"]
                    .as_array()
                    .is_some_and(|points| points.len() >= 2),
                "faltan puntos para la ruta A-B: {candidate}"
            );
            assert!(
                candidate["polyline"]
                    .as_array()
                    .is_some_and(|points| points.len() >= 2),
                "falta el trazado: {candidate}"
            );
            let sum = candidate["asphalt_pct"].as_f64().unwrap()
                + candidate["dirt_pct"].as_f64().unwrap();
            assert!((sum - 100.0).abs() < 1e-6, "firme incoherente: {sum}");
        }
    }

    fn place(display_name: &str, lat: f64, lon: f64) -> GeocodeResult {
        GeocodeResult {
            display_name: display_name.to_string(),
            lat,
            lon,
            bbox: [lat - 0.01, lon - 0.01, lat + 0.01, lon + 0.01],
            source: "nominatim".to_string(),
        }
    }

    #[test]
    fn geocode_deduplicates_the_same_place_with_and_without_a_postcode() {
        let results = vec![
            place("Pueblo de prueba, 28400, Comunidad de Madrid, España", 40.9, -3.7),
            place("Pueblo de prueba, Comunidad de Madrid, España", 40.901, -3.699),
            place("Otro pueblo, Comunidad de Madrid, España", 40.95, -3.75),
        ];

        let deduped = dedupe_geocode_results(results);
        assert_eq!(deduped.len(), 2, "the same name and place must appear once");
        assert!(
            deduped[0].display_name.contains("28400"),
            "the entry with the postcode is the one kept: {}",
            deduped[0].display_name
        );
        assert!(deduped.iter().any(|item| item.display_name.starts_with("Otro pueblo")));
    }

    #[test]
    fn geocode_keeps_two_places_with_the_same_name_when_they_are_far_apart() {
        let results = vec![
            place("Pueblo de prueba, España", 40.9, -3.7),
            place("Pueblo de prueba, España", 42.3, -1.8),
        ];
        assert_eq!(dedupe_geocode_results(results).len(), 2);
    }

    #[test]
    fn estimate_endpoint_scales_with_quality_and_respects_cache_toggles() {
        let (_dir, hub) = isolated_test_hub();
        let bbox = BoundingBox::new(40.76, -4.02, 40.80, -3.98).unwrap();
        for tile in terracorsa_core_geo::providers::spain::mdt_lattice_tiles(&bbox).unwrap() {
            let elev_key = terracorsa_core_geo::providers::spain::mdt_tile_cache_key(
                terracorsa_core_geo::IgnMdtDataset::Mdt05,
                &tile,
            );
            std::fs::write(
                ElevationDiskCache::new(hub.cache_dir(), None).path_for(&elev_key),
                b"123",
            )
            .unwrap();
        }

        let post_estimate = |payload: serde_json::Value| -> serde_json::Value {
            let (listener, addr) = start_server("127.0.0.1:0").unwrap();
            let srv_hub = Arc::clone(&hub);
            let srv = std::thread::spawn(move || {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = handle_connection_with_hub(&mut s, None, &srv_hub);
                }
            });
            let body = payload.to_string();
            let (head, raw) = http_raw(
                addr,
                &format!(
                    "POST /api/estimate HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                    app_auth(addr),
                    body.len(),
                    body
                ),
            );
            srv.join().unwrap();
            assert!(head.contains("200 OK"), "unexpected response: {head}");
            serde_json::from_slice(&raw).unwrap()
        };

        let baseline = post_estimate(serde_json::json!({
            "min_lat": 40.76, "min_lon": -4.02, "max_lat": 40.80, "max_lon": -3.98
        }));
        let higher = post_estimate(serde_json::json!({
            "min_lat": 40.76, "min_lon": -4.02, "max_lat": 40.80, "max_lon": -3.98,
            "horizon_km": 5,
            "tree_density": "high",
            "photo_resolution": "high",
            "cache_elevation": false
        }));

        let base_med = &baseline["profiles"][1];
        let high_med = &higher["profiles"][1];
        assert!(
            high_med["estimated_disk_mb"].as_f64().unwrap()
                > base_med["estimated_disk_mb"].as_f64().unwrap(),
            "horizon 5 km + high density + high res must raise estimated disk size"
        );
        assert!(
            baseline["local"]["elevation_cached"].as_bool().unwrap(),
            "baseline uses cached elevation tiles"
        );
        assert!(
            !higher["local"]["elevation_cached"].as_bool().unwrap(),
            "disabling cache_elevation forces re-download in estimate"
        );
    }

    #[test]
    fn open_folder_target_allows_only_known_app_directories() {
        let (_dir, hub) = isolated_test_hub();
        assert_eq!(
            resolve_open_folder_target("cache", &hub).unwrap(),
            hub.cache_dir()
        );
        assert_eq!(
            resolve_open_folder_target("config", &hub).unwrap(),
            hub.config_dir()
        );
        assert_eq!(
            resolve_open_folder_target("logs", &hub).unwrap(),
            terracorsa_pipeline::journal::log_dir(hub.config_dir())
        );
        assert!(resolve_open_folder_target("ac_tracks", &hub).is_ok());
        assert!(resolve_open_folder_target("/etc/passwd", &hub).is_err());

        let (listener, addr) = start_server("127.0.0.1:0").unwrap();
        let srv = std::thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = handle_connection_with_hub(&mut s, None, &hub);
            }
        });
        let body = r#"{"kind":"arbitrary"}"#;
        let (head, _) = http_raw(
            addr,
            &format!(
                "POST /api/open-folder HTTP/1.1\r\n{}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                app_auth(addr),
                body.len(),
                body
            ),
        );
        srv.join().unwrap();
        assert!(head.contains("400 Bad Request"));
    }

    /// Cuenta las veces que se le pide una pista y no devuelve ninguna: si se reutiliza la
    /// exportación, esta cuenta tiene que quedarse en cero.
    struct CountingEngine(std::sync::atomic::AtomicUsize);

    impl CountingEngine {
        fn calls(&self) -> usize {
            self.0.load(std::sync::atomic::Ordering::SeqCst)
        }
    }

    impl TrackEngine for CountingEngine {
        fn preview(
            &self,
            _req: &BuildRequest,
            _source: OsmSource,
        ) -> Result<BuildSummary, PipelineError> {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Err(PipelineError::InvalidRequest("no se genera en la prueba".to_string()))
        }

        fn build(
            &self,
            _req: &BuildRequest,
            _source: OsmSource,
        ) -> Result<BuildSummary, PipelineError> {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Err(PipelineError::InvalidRequest("no se genera en la prueba".to_string()))
        }
    }

    fn export_request() -> BuildRequest {
        BuildRequest {
            slug: "prueba".to_string(),
            display_name: "prueba".to_string(),
            mode: TrackModeSpec::RallyStage {
                waypoints: vec![[40.19, -5.53], [40.20, -5.52]],
            },
            profile: ResourceProfile::Medium,
            sim: SimTarget::AssettoCorsa,
            bbox: [40.17, -5.62, 40.20, -5.40],
            out_dir: PathBuf::from("salida"),
            live_csp: false,
            online: false,
            grid_slots: None,
            live_daemon_url: None,
            live_daemon_token: None,
            custom_spawn: None,
            route_style: RouteStyle::Auto,
            allow_flat_terrain: false,
            photo_resolution: Default::default(),
            tree_density: Default::default(),
            horizon_km: terracorsa_pipeline::DEFAULT_HORIZON_KM,
            cache_ortho: true,
            cache_elevation: true,
            official_roads: false,
            fill_catastro_buildings: true,
            surface_core: true,
            cache_dir: None,
            include_metadata: true,
            card_language: Default::default(),
        }
    }

    /// Deja una exportación apuntada en `config` y devuelve su carpeta.
    fn record_an_export(config: &Path, root: &Path, req: &BuildRequest) -> PathBuf {
        let exported = root.join("export/prueba");
        std::fs::create_dir_all(exported.join("data")).expect("carpeta exportada");
        std::fs::write(exported.join("terrain.kn5"), b"terreno").expect("kn5");
        std::fs::write(exported.join("data/surfaces.ini"), b"[SURFACE_0]").expect("ini");
        let key = reuse::BuildKey::of(req);
        let record = reuse::ExportRecord {
            key: key.text().to_string(),
            slug: req.slug.clone(),
            dir: exported.clone(),
            stamp: "17:23".to_string(),
            files: reuse::recorded_files(&exported).expect("ficheros"),
            manifest: serde_json::json!({"slug": "prueba", "warnings": []}),
        };
        reuse::save(config, &record).expect("registro");
        exported
    }

    #[test]
    fn installing_after_the_same_export_copies_it_and_does_not_ask_the_engine() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let req = export_request();
        record_an_export(tmp.path(), tmp.path(), &req);
        let ac_dir = tmp.path().join("ac/prueba");
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &req,
            &ac_dir,
            tmp.path(),
            &engine,
        )
        .expect("instalar");

        let BuildOutcome::Reused(copied) = outcome else {
            panic!("con la misma exportación intacta, Instalar tiene que copiarla");
        };
        assert_eq!(engine.calls(), 0, "no se puede generar lo que ya está exportado");
        assert_eq!(
            std::fs::read(ac_dir.join("terrain.kn5")).expect("kn5"),
            b"terreno"
        );
        assert_eq!(
            std::fs::read(ac_dir.join("data/surfaces.ini")).expect("ini"),
            b"[SURFACE_0]"
        );
        assert!(
            copied.entry.message.contains("17:23"),
            "{}",
            copied.entry.message
        );
    }

    #[test]
    fn installing_after_another_export_asks_the_engine_for_the_track() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let req = export_request();
        record_an_export(tmp.path(), tmp.path(), &req);
        let mut other_profile = req.clone();
        other_profile.profile = ResourceProfile::Fast;
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &other_profile,
            &tmp.path().join("ac/prueba"),
            tmp.path(),
            &engine,
        );

        assert!(outcome.is_err(), "la prueba no genera nada: el motor falla a propósito");
        assert_eq!(engine.calls(), 1, "otro perfil no se reutiliza: se genera");
    }

    #[test]
    fn installing_after_a_deleted_export_asks_the_engine_for_the_track() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let req = export_request();
        let exported = record_an_export(tmp.path(), tmp.path(), &req);
        std::fs::remove_file(exported.join("terrain.kn5")).expect("borrar el kn5");
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &req,
            &tmp.path().join("ac/prueba"),
            tmp.path(),
            &engine,
        );

        assert!(outcome.is_err(), "la prueba no genera nada: el motor falla a propósito");
        assert_eq!(engine.calls(), 1, "sin la exportación no hay nada que copiar");
    }

    #[test]
    fn installing_with_the_official_network_does_not_reuse_an_export_without_it() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let req = export_request();
        record_an_export(tmp.path(), tmp.path(), &req);
        let mut with_official = req.clone();
        with_official.official_roads = true;
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &with_official,
            &tmp.path().join("ac/prueba"),
            tmp.path(),
            &engine,
        );

        assert!(outcome.is_err(), "la prueba no genera nada: el motor falla a propósito");
        assert_eq!(
            engine.calls(),
            1,
            "la red oficial cambia los carriles y el firme: esa exportación no sirve"
        );
    }

    #[test]
    fn a_build_request_without_the_official_network_field_follows_the_saved_setting() {
        let body = serde_json::json!({
            "slug": "prueba",
            "mode": "rally",
            "profile": "fast",
            "bbox": [40.17, -5.62, 40.20, -5.40],
            "name": "Prueba"
        })
        .to_string();
        let parsed: BuildApiRequest = serde_json::from_str(&body).expect("petición válida");
        assert_eq!(
            parsed.official_roads, None,
            "sin el campo, la petición no decide: manda el ajuste guardado"
        );

        let mut saved = regions::Settings::default();
        assert!(
            !parsed.official_roads.unwrap_or(saved.official_roads),
            "por defecto la red oficial no se pide"
        );
        saved.official_roads = true;
        assert!(
            parsed.official_roads.unwrap_or(saved.official_roads),
            "con el interruptor guardado, la generación lo hereda"
        );

        assert_eq!(
            parsed.fill_catastro_buildings, None,
            "sin el campo, el Catastro lo decide el ajuste guardado"
        );
        let saved = regions::Settings::default();
        assert!(
            parsed
                .fill_catastro_buildings
                .unwrap_or(saved.fill_catastro_buildings),
            "por defecto los edificios se completan con el Catastro"
        );

        assert_eq!(
            parsed.surface_core, None,
            "sin el campo, el núcleo lo decide el ajuste guardado"
        );
        assert!(
            parsed.surface_core.unwrap_or(saved.surface_core),
            "por defecto la superficie nueva viene encendida"
        );
        let saved_off = regions::Settings {
            surface_core: false,
            ..Default::default()
        };
        assert!(
            !parsed.surface_core.unwrap_or(saved_off.surface_core),
            "al desactivar la casilla, la generación hereda el apagado"
        );
    }

    #[test]
    fn toggling_surface_core_does_not_reuse_an_export_from_the_other_mode() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let req = export_request();
        record_an_export(tmp.path(), tmp.path(), &req);
        let mut classic = req.clone();
        classic.surface_core = false;
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &classic,
            &tmp.path().join("ac/prueba"),
            tmp.path(),
            &engine,
        );

        assert!(outcome.is_err(), "la prueba no genera nada: el motor falla a propósito");
        assert_eq!(
            engine.calls(),
            1,
            "cambiar entre núcleo nuevo y superficie clásica invalida la reutilización"
        );
    }

    #[test]
    fn installing_with_live_csp_generates_so_the_game_has_its_scene() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let mut req = export_request();
        req.live_csp = true;
        record_an_export(tmp.path(), tmp.path(), &req);
        let engine = CountingEngine(std::sync::atomic::AtomicUsize::new(0));

        let outcome = generate_or_copy(
            BuildAction::InstallToAc,
            &req,
            &tmp.path().join("ac/prueba"),
            tmp.path(),
            &engine,
        );

        assert!(outcome.is_err(), "la prueba no genera nada: el motor falla a propósito");
        assert_eq!(
            engine.calls(),
            1,
            "el CSP en vivo necesita la escena recién generada: no vale copiar"
        );
    }
}
