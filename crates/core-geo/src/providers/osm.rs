// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Resilient Overpass API client, disk cache, JSON parser, and deterministic synthetic OSM generator.

use std::collections::{HashMap, HashSet, VecDeque};
use std::fs;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::Deserialize;

use crate::error::{GeoError, Result};
use crate::proj::LocalProjection;
use crate::square::Squared;
use crate::providers::cache::{
    default_geo_cache_dir, quantized_bbox_tag, write_file_atomic, FetchOutcome, TileTally,
};
use crate::providers::http::{CurlHttpTransport, HttpMethod, HttpTransport};
use crate::providers::overpass_tiles::{
    merge_payloads, payload_is_usable, payload_problem, quadrants, OVERPASS_MAX_TILE_DEPTH,
    OVERPASS_MIN_TILE_SPAN_M,
};
use crate::providers::regions::store::INTERESTING_NODE_HIGHWAYS;
use crate::types::{
    BoundingBox, BridgeStructure, BuildingFootprint, ElevationGrid, HighwayKind, LandCoverKind,
    LandCoverZone, OsmData, OsmNode, OsmTree, OsmTreeRow, OsmWall, OsmWaterway, ParkingLot,
    PavedOutline, PlaceArea, RoadWay, Square, StreetLight, SurfaceType, TrafficSign,
};

/// Default resilient Overpass API mirror endpoints in priority order.
///
/// Only public instances belong here. The three `overpass-api.de` hosts share one cluster, so the
/// community mirror of the French OSM chapter is asked before `lz4`: when that cluster is at
/// capacity it answers `502` to every one of its names.
pub const DEFAULT_OVERPASS_ENDPOINTS: &[&str] = &[
    "https://overpass.private.coffee/api/interpreter",
    "https://overpass-api.de/api/interpreter",
    "https://overpass.openstreetmap.fr/api/interpreter",
    "https://lz4.overpass-api.de/api/interpreter",
];

/// `place` values that name a settlement, whether they tag a node or the outline of an area.
pub const SETTLEMENT_PLACE_VALUES: &[&str] =
    &["city", "town", "village", "hamlet", "municipality"];

/// Local disk cache for raw Overpass JSON responses keyed by quantized bounding box (`1e-4` deg).
#[derive(Debug, Clone)]
pub struct OsmDiskCache {
    dir: PathBuf,
    max_age: Option<Duration>,
}

impl Default for OsmDiskCache {
    fn default() -> Self {
        Self::new(default_geo_cache_dir(), None)
    }
}

impl OsmDiskCache {
    /// Creates a new disk cache rooted at `dir`.
    pub fn new(dir: impl Into<PathBuf>, max_age: Option<Duration>) -> Self {
        Self {
            dir: dir.into(),
            max_age,
        }
    }

    /// Computes a deterministic cache key from the bounding box quantized to `1e-4` deg (~10 m).
    pub fn cache_key(bbox: &BoundingBox, _query: &str) -> String {
        format!("osm_{}", quantized_bbox_tag(bbox))
    }

    /// Cache key of the country under a point, quantized to `1e-4` deg (~10 m) like a box.
    ///
    /// A stage starts at the same coordinate on every rebuild, so the second build of the same
    /// area answers from disk and the card keeps its country without a network connection.
    pub fn country_key(lat: f64, lon: f64) -> String {
        format!("country_{lat:.4}_{lon:.4}")
    }

    pub fn path_for(&self, key: &str) -> PathBuf {
        self.dir.join(format!("{key}.json"))
    }

    /// Reads a cached JSON payload if present and within `max_age`.
    pub fn get(&self, key: &str) -> Option<String> {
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
        fs::read_to_string(path).ok()
    }

    /// Writes a raw JSON payload to disk atomically (Windows- and Unix-safe).
    pub fn put(&self, key: &str, json_body: &str) -> Result<()> {
        let target = self.path_for(key);
        write_file_atomic(&self.dir, &target, json_body.as_bytes())
    }

    /// The country an earlier build cached for the point `(lat, lon)`, without touching the
    /// network. `None` when nothing is cached for that point.
    pub fn cached_country(&self, lat: f64, lon: f64) -> Option<AdminCountry> {
        let json = self.get(&Self::country_key(lat, lon))?;
        parse_is_in_country(&json).ok().flatten()
    }

    /// Parses the Overpass payload cached for `bbox`, without touching the network.
    pub fn fetch_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Option<FetchOutcome<OsmData>> {
        let key = Self::cache_key(bbox, &OverpassClient::build_query(bbox));
        let json = self.get(&key)?;
        let data = parse_overpass_json(&json, proj).ok()?;
        Some(FetchOutcome {
            data,
            cache_hit: true,
            source: format!("disk-cache:{}", self.path_for(&key).display()),
            tiles: None,
        })
    }
}

/// Wait strategy injected into [`OverpassClient`] so retry tests never sleep for real.
pub trait Sleeper: Send + Sync {
    fn sleep(&self, duration: Duration);
}

/// Production sleeper backed by [`std::thread::sleep`].
#[derive(Debug, Default, Clone, Copy)]
pub struct ThreadSleeper;

impl Sleeper for ThreadSleeper {
    fn sleep(&self, duration: Duration) {
        if !duration.is_zero() {
            std::thread::sleep(duration);
        }
    }
}

/// No-op sleeper for deterministic tests and offline simulation.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoopSleeper;

impl Sleeper for NoopSleeper {
    fn sleep(&self, _duration: Duration) {}
}

/// Retry budget for a single Overpass fetch across all mirrors.
#[derive(Debug, Clone, Copy)]
pub struct RetryPolicy {
    /// Attempts against one mirror before failing over to the next one.
    pub max_attempts_per_mirror: u32,
    /// First backoff delay; doubled on every further attempt.
    pub base_delay: Duration,
    /// Upper bound applied to a server-provided `Retry-After`.
    pub max_retry_after: Duration,
    /// Wall-clock budget for the whole fetch, across all mirrors and attempts.
    pub max_total_duration: Duration,
    /// Longest a single request may take. Each attempt gets `min(this, its share of what is left)`
    /// so the first mirror that hangs cannot use up the time the other ones need.
    pub max_time_per_attempt: Duration,
    /// Wall-clock budget for the tiled fetch that follows a box no mirror would answer in one
    /// query. It is spent tile by tile, so a tile that answers leaves the rest of it to the others.
    pub max_tiled_duration: Duration,
}

impl Default for RetryPolicy {
    fn default() -> Self {
        Self {
            max_attempts_per_mirror: 3,
            base_delay: Duration::from_secs(2),
            max_retry_after: Duration::from_secs(60),
            // A nine-kilometre box takes about 30 s on the public mirrors the first time it is
            // asked for: the total has to hold that for the first server and still leave a real
            // chance to the other two.
            max_total_duration: Duration::from_secs(120),
            max_time_per_attempt: Duration::from_secs(45),
            // Sixteen tiles of a box a mirror refused have to fit here, with a retry each: a
            // build that cost half an hour is not worth losing to a busy afternoon.
            max_tiled_duration: Duration::from_secs(600),
        }
    }
}

impl RetryPolicy {
    /// Time one attempt gets: as much as is left once every server after this one keeps
    /// [`OVERPASS_MIN_ATTEMPT`], never more than [`Self::max_time_per_attempt`] and never more than
    /// what is left. With three servers and the default budget the first two get their full 45 s
    /// and the last one 30 s, so a server that hangs cannot leave the others untried.
    pub fn attempt_timeout(&self, remaining: Duration, mirrors_left: usize) -> Duration {
        let others = mirrors_left.saturating_sub(1) as u32;
        let reserve = OVERPASS_MIN_ATTEMPT * others;
        let available = remaining.saturating_sub(reserve);
        available
            .min(self.max_time_per_attempt)
            .max(OVERPASS_MIN_ATTEMPT)
            .min(remaining.max(Duration::from_secs(1)))
    }

    /// Wait before retry `attempt + 1`: 2 s, 4 s, 8 s… plus up to 25 % jitter.
    pub(crate) fn backoff(&self, attempt: u32) -> Duration {
        let factor = 1u32 << attempt.saturating_sub(1).min(6);
        let base = self.base_delay.saturating_mul(factor);
        let jitter_span_ms = (base.as_millis() as u64 / 4).max(1);
        let entropy = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|elapsed| u64::from(elapsed.subsec_nanos()))
            .unwrap_or(0);
        base + Duration::from_millis(entropy % jitter_span_ms)
    }
}

/// Why a single mirror did not serve the query.
enum MirrorFailure {
    /// This mirror failed; the next one may still answer.
    Unavailable(String),
    /// Sending the same query anywhere else is pointless (e.g. HTTP 400 malformed query).
    Fatal(GeoError),
}

/// Shortest time a mirror gets for one attempt, so the last server still has a chance at a query
/// nobody has tried yet even after another one hung.
const OVERPASS_MIN_ATTEMPT: Duration = Duration::from_secs(15);

/// Room left over the deadline a query declares for itself, so the answer of a server that used
/// every second of it is still read instead of being cut off by the client.
const OVERPASS_SERVER_GRACE: Duration = Duration::from_secs(6);

/// What an Overpass query says about its own limits in the prologue: `[timeout:18][maxsize:…]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct QueryLimits {
    /// Seconds the server may spend on the query, when it declares one.
    pub timeout_secs: Option<u32>,
    /// Memory the server may use for it, in bytes, when it declares one.
    pub maxsize_bytes: Option<u64>,
}

impl QueryLimits {
    /// Reads the limits out of a query prologue. Anything missing keeps the server's default.
    pub fn of(query: &str) -> Self {
        Self {
            timeout_secs: prologue_value(query, "timeout").and_then(|raw| raw.parse().ok()),
            maxsize_bytes: prologue_value(query, "maxsize").and_then(|raw| raw.parse().ok()),
        }
    }

    /// Shortest time an attempt is worth giving: the deadline the query gave the server plus room
    /// for the answer. Giving up before it turns a served query into a client-side timeout, and the
    /// tile is lost for a reason the client invented.
    pub fn min_attempt(&self) -> Duration {
        match self.timeout_secs {
            Some(seconds) => OVERPASS_SERVER_GRACE + Duration::from_secs(u64::from(seconds)),
            None => OVERPASS_MIN_ATTEMPT,
        }
    }
}

/// Value of one `[name:value]` setting of the query prologue.
fn prologue_value<'a>(query: &'a str, name: &str) -> Option<&'a str> {
    let setting = query.get(..query.find(';')?)?;
    let start = setting.find(&format!("[{name}:"))? + name.len() + 2;
    let rest = setting.get(start..)?;
    Some(rest.split(']').next()?.trim())
}

/// A payload that reached the reader, and where it came from.
struct ParsedFetch<T> {
    value: T,
    /// `true` when the payload was already on disk and no mirror was asked.
    cache_hit: bool,
    /// The `disk-cache:<path>` note or the mirror that answered.
    source: String,
}

/// Overpass API client with 20s timeout, sequential mirror failover with backoff, and disk caching.
pub struct OverpassClient {
    endpoints: Vec<String>,
    transport: Arc<dyn HttpTransport>,
    cache: Option<OsmDiskCache>,
    retry: RetryPolicy,
    sleeper: Arc<dyn Sleeper>,
}

impl Default for OverpassClient {
    fn default() -> Self {
        Self::new(Some(OsmDiskCache::default()))
    }
}

impl OverpassClient {
    /// Creates a production client using [`DEFAULT_OVERPASS_ENDPOINTS`], the default
    /// [`RetryPolicy`] and a disk cache.
    pub fn new(cache: Option<OsmDiskCache>) -> Self {
        let retry = RetryPolicy::default();
        Self {
            endpoints: DEFAULT_OVERPASS_ENDPOINTS
                .iter()
                .map(|s| (*s).to_string())
                .collect(),
            transport: Arc::new(CurlHttpTransport {
                connect_timeout: Duration::from_secs(5),
                // The per-attempt limit comes from the retry budget; this is the ceiling for the
                // plain `request` calls, which must not be shorter than that limit.
                max_time: retry.max_time_per_attempt,
                ..CurlHttpTransport::default()
            }),
            cache,
            retry,
            sleeper: Arc::new(ThreadSleeper),
        }
    }

    /// Creates a client with custom endpoints and [`HttpTransport`] (sequential failover for deterministic tests).
    pub fn with_transport(
        endpoints: Vec<String>,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OsmDiskCache>,
    ) -> Self {
        Self {
            endpoints,
            transport,
            cache,
            retry: RetryPolicy::default(),
            sleeper: Arc::new(ThreadSleeper),
        }
    }

    /// Overrides the retry budget.
    pub fn with_retry_policy(mut self, retry: RetryPolicy) -> Self {
        self.retry = retry;
        self
    }

    /// Overrides the injected wait strategy.
    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        self.sleeper = sleeper;
        self
    }

    pub fn endpoints(&self) -> &[String] {
        &self.endpoints
    }

    /// Builds an optimized Overpass QL query (`[timeout:18]`) retrieving roads, buildings,
    /// land cover, lights, signs, and parking lots.
    ///
    /// A settlement drawn as an area is asked for in a second statement with `out center`: the
    /// label point of the outline is all a name needs, and pulling the outline of a municipality
    /// would be megabytes of geometry for the same answer.
    pub fn build_query(bbox: &BoundingBox) -> String {
        let s = bbox.min_lat;
        let w = bbox.min_lon;
        let n = bbox.max_lat;
        let e = bbox.max_lon;
        let node_highways = INTERESTING_NODE_HIGHWAYS.join("|");
        let settlement_places = SETTLEMENT_PLACE_VALUES.join("|");
        format!(
            "[out:json][timeout:18][bbox:{s:.6},{w:.6},{n:.6},{e:.6}];\
             (\
               way[\"highway\"];\
               way[\"building\"];\
               way[\"historic\"];\
               way[\"barrier\"~\"^(wall|city_wall)$\"];\
               way[\"man_made\"=\"tower\"];\
               way[\"waterway\"];\
               way[\"landuse\"];\
               way[\"natural\"];\
               way[\"leisure\"=\"park\"];\
               way[\"amenity\"=\"parking\"];\
               way[\"place\"=\"square\"];\
               way[\"area:highway\"];\
               relation[\"type\"=\"multipolygon\"][\"amenity\"=\"parking\"];\
               relation[\"type\"=\"multipolygon\"][\"place\"=\"square\"];\
               relation[\"type\"=\"multipolygon\"][\"area:highway\"];\
               node[\"highway\"~\"^({node_highways})$\"];\
               node[\"traffic_sign\"];\
               node[\"natural\"=\"tree\"];\
               node[\"place\"];\
             );\
             (._;>;);\
             out body qt;\
             (\
               way[\"place\"~\"^({settlement_places})$\"];\
               relation[\"place\"~\"^({settlement_places})$\"];\
             );\
             out center qt;"
        )
    }

    /// Fetches Overpass JSON (checking disk cache first, then failing over across mirrors with
    /// retries) and reports whether the result came from local disk cache (`cache_hit`).
    ///
    /// When no mirror will answer the whole box in one query — it timed out server-side, it
    /// answered a `runtime error` remark with half the elements, or it sent an error page — the box
    /// is cut into tiles and each tile is asked for on its own (see [`Self::fetch_tiled`]), so a
    /// busy afternoon costs a slower build instead of a build that never happens.
    pub fn fetch_bbox_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<FetchOutcome<OsmData>> {
        let query = Self::build_query(bbox);
        let cache_key = OsmDiskCache::cache_key(bbox, &query);
        match self.fetch_parsed(&query, &cache_key, |text| parse_overpass_json(text, proj).ok()) {
            Ok(fetched) => Ok(FetchOutcome {
                data: fetched.value,
                cache_hit: fetched.cache_hit,
                source: fetched.source,
                tiles: None,
            }),
            Err(GeoError::OverpassExhausted { failures, .. })
                if tiling_may_help(bbox, &failures) =>
            {
                self.fetch_tiled(bbox, proj, failures)
            }
            Err(error) => Err(error),
        }
    }

    /// Asks for the box tile by tile, cutting a tile again whenever a mirror refuses it too.
    ///
    /// Every tile is cached on disk under its own box before its payload is merged, so a run that
    /// died half way resumes at the first tile it had not got. The payloads are merged into one
    /// document in canonical order and stored under the whole box, which is the key the whole-box
    /// query uses: the next build of the same stage reads it as a cache hit and asks nobody.
    ///
    /// A tile that cannot be got at all fails the fetch. A merged answer with a hole in it would
    /// build a stage whose missing quarter reads as an empty map, which is worse than no stage.
    fn fetch_tiled(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        whole_box_failures: Vec<String>,
    ) -> Result<FetchOutcome<OsmData>> {
        let deadline = Instant::now() + self.retry.max_tiled_duration;
        let quarters = quadrants(bbox);
        if quarters.is_empty() {
            // Nothing to cut: the box is smaller than the precision the query is written with.
            return Err(GeoError::OverpassExhausted {
                failures: whole_box_failures,
                region: None,
            });
        }
        let mut queue: VecDeque<(u32, BoundingBox)> =
            quarters.into_iter().map(|tile| (1, tile)).collect();
        let mut payloads: Vec<String> = Vec::new();
        let mut tally = TileTally::default();
        let mut failures: Vec<String> = Vec::new();

        while let Some((depth, tile)) = queue.pop_front() {
            let query = Self::build_query(&tile);
            let cache_key = OsmDiskCache::cache_key(&tile, &query);

            if let Some(cache) = &self.cache {
                if let Some(cached) = cache.get(&cache_key).filter(|text| payload_is_usable(text))
                {
                    tally.total += 1;
                    tally.cached += 1;
                    payloads.push(cached);
                    continue;
                }
            }

            let remaining = deadline.saturating_duration_since(Instant::now());
            let fetched = if remaining.is_zero() {
                Err("not tried: the tiled time budget was exhausted".to_string())
            } else {
                let form_body = format!("data={}", urlencoding::encode(&query));
                let budget = remaining.min(self.retry.max_total_duration);
                let min_attempt = QueryLimits::of(&query).min_attempt();
                match self.fetch_from_mirrors(
                    &form_body,
                    &cache_key,
                    &|text: &str| Some(text.to_string()),
                    budget,
                    min_attempt,
                ) {
                    Ok(fetched) => Ok(fetched.value),
                    // A query the server calls malformed is not a tile problem: cutting it again
                    // would only ask the same broken query in smaller pieces.
                    Err(fatal @ GeoError::HttpError { status: Some(400), .. }) => return Err(fatal),
                    Err(error) => Err(tile_failure_reason(error)),
                }
            };

            match fetched {
                Ok(payload) => {
                    tally.total += 1;
                    payloads.push(payload);
                }
                Err(reason) if depth < OVERPASS_MAX_TILE_DEPTH && Instant::now() < deadline => {
                    // A tile this size is refused as well: cut it and ask for the quarters. They go
                    // to the front of the queue so the grid fills in row-major order, which keeps
                    // the order of the payloads a property of the box and not of the network.
                    let quarters = quadrants(&tile);
                    if quarters.is_empty() {
                        tally.total += 1;
                        failures.push(format!("{}: {reason}", describe_tile(&tile)));
                        continue;
                    }
                    for quarter in quarters.into_iter().rev() {
                        queue.push_front((depth + 1, quarter));
                    }
                }
                Err(reason) => {
                    tally.total += 1;
                    failures.push(format!("{}: {reason}", describe_tile(&tile)));
                }
            }
        }

        if !failures.is_empty() {
            let mut all = whole_box_failures;
            all.extend(failures);
            return Err(GeoError::OverpassExhausted {
                failures: all,
                region: None,
            });
        }

        let merged = merge_payloads(&payloads.iter().map(String::as_str).collect::<Vec<_>>())?;
        let cache_key = OsmDiskCache::cache_key(bbox, &Self::build_query(bbox));
        let all_cached = tally.cached == tally.total;
        if let Some(cache) = &self.cache {
            // A cache that cannot be written costs the next run the download, not this one the
            // stage: the payload is already in memory.
            let _ = cache.put(&cache_key, &merged);
        }
        let source = match (&self.cache, all_cached) {
            (Some(cache), true) => format!("disk-cache:{}", cache.path_for(&cache_key).display()),
            _ => format!("tiles:{}", tally.total),
        };
        Ok(FetchOutcome {
            data: parse_overpass_json(&merged, proj)?,
            cache_hit: all_cached,
            source,
            tiles: Some(tally),
        })
    }

    /// Country the point `(lat, lon)` lies in, read from the `admin_level=2` administrative
    /// boundary that contains it.
    ///
    /// The query is `is_in` plus `out tags`: the areas around one point and their tags, never the
    /// outline of a country. The answer is cached on disk under the point, so a rebuild of the
    /// same stage without a network connection still writes the same country on the card.
    /// `Ok(None)` means the map knows no country there (open sea, or a frontier that is not
    /// mapped as an area); the caller must then leave the country empty rather than guess one.
    pub fn fetch_country_at(&self, lat: f64, lon: f64) -> Result<Option<AdminCountry>> {
        let query = build_country_query(lat, lon);
        let cache_key = OsmDiskCache::country_key(lat, lon);
        let fetched = self.fetch_parsed(&query, &cache_key, |text| {
            parse_is_in_country(text).ok()
        })?;
        Ok(fetched.value)
    }

    /// Runs `query`, answering from the disk cache when the payload there parses, and otherwise
    /// from the first mirror that answers with one that does.
    fn fetch_parsed<T>(
        &self,
        query: &str,
        cache_key: &str,
        parse: impl Fn(&str) -> Option<T>,
    ) -> Result<ParsedFetch<T>> {
        if let Some(cache) = &self.cache {
            if let Some(cached_json) = cache.get(cache_key) {
                if let Some(value) = parse(&cached_json) {
                    return Ok(ParsedFetch {
                        value,
                        cache_hit: true,
                        source: format!("disk-cache:{}", cache.path_for(cache_key).display()),
                    });
                }
            }
        }

        let form_body = format!("data={}", urlencoding::encode(query));

        self.fetch_from_mirrors(
            &form_body,
            cache_key,
            &parse,
            self.retry.max_total_duration,
            QueryLimits::of(query).min_attempt(),
        )
    }

    /// Tries every mirror in priority order, retrying transient failures, and stops at the
    /// first one that returns a parsable payload. `budget` is the whole time this query gets.
    fn fetch_from_mirrors<T>(
        &self,
        form_body: &str,
        cache_key: &str,
        parse: &impl Fn(&str) -> Option<T>,
        budget: Duration,
        min_attempt: Duration,
    ) -> Result<ParsedFetch<T>> {
        if self.endpoints.is_empty() {
            return Err(GeoError::OverpassExhausted {
                failures: vec!["no Overpass endpoint is configured".to_string()],
                region: None,
            });
        }

        let deadline = Instant::now() + budget;
        let mut failures = Vec::with_capacity(self.endpoints.len());

        for (index, endpoint) in self.endpoints.iter().enumerate() {
            if Instant::now() >= deadline {
                failures.push(format!(
                    "{endpoint}: not tried, the {}s time budget was exhausted",
                    budget.as_secs()
                ));
                continue;
            }
            let mirrors_left = self.endpoints.len() - index;
            match self.fetch_from_mirror(
                endpoint,
                form_body,
                cache_key,
                parse,
                deadline,
                mirrors_left,
                min_attempt,
            ) {
                Ok(outcome) => return Ok(outcome),
                Err(MirrorFailure::Fatal(err)) => return Err(err),
                Err(MirrorFailure::Unavailable(reason)) => {
                    failures.push(format!("{endpoint}: {reason}"));
                }
            }
        }

        Err(GeoError::OverpassExhausted {
            failures,
            region: None,
        })
    }

    /// Fetches from a single mirror, retrying HTTP 429/502/503/504 and network failures.
    ///
    /// Every attempt gets `min(max_time_per_attempt, restante / servidores_restantes)`: the budget
    /// is shared out, so a mirror that hangs cannot leave the others untried. The floor is what the
    /// query itself declares (`[timeout:18]` plus a margin), so the client never cuts off a server
    /// that is still inside the deadline it was given.
    #[allow(clippy::too_many_arguments)]
    fn fetch_from_mirror<T>(
        &self,
        endpoint: &str,
        form_body: &str,
        cache_key: &str,
        parse: &impl Fn(&str) -> Option<T>,
        deadline: Instant,
        mirrors_left: usize,
        min_attempt: Duration,
    ) -> std::result::Result<ParsedFetch<T>, MirrorFailure> {
        let headers = [("Content-Type", "application/x-www-form-urlencoded")];
        let mut attempt = 1;

        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            let attempt_timeout = self
                .retry
                .attempt_timeout(remaining, mirrors_left)
                .max(min_attempt)
                .min(remaining.max(Duration::from_secs(1)));
            let (reason, retry_after) = match self.transport.request_within(
                HttpMethod::Post,
                endpoint,
                Some(form_body.as_bytes()),
                &headers,
                attempt_timeout,
            ) {
                Ok(resp) if (200..300).contains(&resp.status) => {
                    let text = String::from_utf8(resp.body).map_err(|e| {
                        MirrorFailure::Unavailable(format!("non-UTF8 response: {e}"))
                    })?;
                    // A body that is not the answer — an HTML error page, or JSON carrying a
                    // `runtime error` remark and therefore half the elements — is not read as a
                    // shorter map. The mirror is out and the box goes to the tiling.
                    if let Some(problem) = payload_problem(&text) {
                        return Err(MirrorFailure::Unavailable(problem));
                    }
                    let value = parse(&text).ok_or_else(|| {
                        MirrorFailure::Unavailable(
                            "the payload could not be read as OSM data".to_string(),
                        )
                    })?;
                    if let Some(cache) = &self.cache {
                        let _ = cache.put(cache_key, &text);
                    }
                    return Ok(ParsedFetch {
                        value,
                        cache_hit: false,
                        source: endpoint.to_string(),
                    });
                }
                Ok(resp) if resp.status == 400 => {
                    return Err(MirrorFailure::Fatal(GeoError::HttpError {
                        status: Some(400),
                        url: endpoint.to_string(),
                        message: "the Overpass mirror rejected the query as malformed; \
                                  it is not retried"
                            .to_string(),
                    }));
                }
                Ok(resp) if is_retriable_status(resp.status) => (
                    format!("HTTP {}", resp.status),
                    resp.header("retry-after").and_then(parse_retry_after),
                ),
                Ok(resp) => {
                    return Err(MirrorFailure::Unavailable(format!("HTTP {}", resp.status)));
                }
                Err(GeoError::HttpError {
                    status: None,
                    message,
                    ..
                }) => (message, None),
                Err(e) => (e.to_string(), None),
            };

            if is_timeout_reason(&reason) {
                // Un servidor que no contesta no se reintenta: ese tiempo hace falta para probar
                // los que quedan, que a lo mejor sí responden.
                return Err(MirrorFailure::Unavailable(reason));
            }

            if attempt >= self.retry.max_attempts_per_mirror {
                return Err(MirrorFailure::Unavailable(format!(
                    "{reason} (gave up after {attempt} attempts)"
                )));
            }

            let delay = match retry_after {
                Some(wait) => wait.min(self.retry.max_retry_after),
                None => self.retry.backoff(attempt),
            };
            if Instant::now() + delay >= deadline {
                return Err(MirrorFailure::Unavailable(format!(
                    "{reason}; waiting {:.0}s would exceed the time budget of this query",
                    delay.as_secs_f64()
                )));
            }
            self.sleeper.sleep(delay);
            attempt += 1;
        }
    }

    /// Fetches Overpass JSON (checking disk cache first, then failing over across mirrors) and parses into [`OsmData`].
    pub fn fetch_bbox(&self, bbox: &BoundingBox, proj: &LocalProjection) -> Result<OsmData> {
        self.fetch_bbox_cached(bbox, proj).map(|o| o.data)
    }
}

/// Transient Overpass conditions worth retrying: rate limiting and gateway/server overload.
fn is_retriable_status(status: u16) -> bool {
    matches!(status, 429 | 502 | 503 | 504)
}

/// `true` when cutting the box and asking for smaller pieces is worth the time: one of the mirrors
/// ran out of time or memory on this query, which is the failure a smaller query does not have.
/// A box the mirrors refused because they are all down, rate-limiting everybody, is not cut: the
/// quarters would be refused by the same servers, and the user waits twice for the same answer.
fn tiling_may_help(bbox: &BoundingBox, failures: &[String]) -> bool {
    let big_enough = bbox.width_m().max(bbox.height_m()) >= OVERPASS_MIN_TILE_SPAN_M;
    big_enough
        && failures
            .iter()
            .any(|reason| asks_for_a_smaller_query(reason))
}

/// `true` when one mirror reason says the query itself was too much for it.
fn asks_for_a_smaller_query(reason: &str) -> bool {
    let reason = reason.to_ascii_lowercase();
    [
        "timed out",
        "timeout",
        "runtime error",
        "out of memory",
        "maxsize",
        "load",
        "504",
    ]
    .iter()
    .any(|needle| reason.contains(needle))
}

/// A tile named by its box, for the failure list of a fetch nobody served.
fn describe_tile(tile: &BoundingBox) -> String {
    format!(
        "tile {:.4},{:.4},{:.4},{:.4}",
        tile.min_lat, tile.min_lon, tile.max_lat, tile.max_lon
    )
}

/// Why one tile could not be got, without the sentence that tells the user what to do about it:
/// that belongs once at the end, not after every one of sixteen tiles.
fn tile_failure_reason(error: GeoError) -> String {
    match error {
        GeoError::OverpassExhausted { failures, .. } => failures.join("; "),
        other => other.to_string(),
    }
}

/// `true` when the transport gave up because the server did not answer in time. Those are not
/// retried on the same mirror: the next one may be healthy and the budget is shared.
fn is_timeout_reason(reason: &str) -> bool {
    let reason = reason.to_ascii_lowercase();
    reason.contains("timed out") || reason.contains("timeout")
}

/// Parses a `Retry-After` delay expressed in seconds (HTTP-date form is ignored).
fn parse_retry_after(value: &str) -> Option<Duration> {
    value
        .trim()
        .parse::<u64>()
        .ok()
        .map(Duration::from_secs)
}

#[derive(Debug, Deserialize)]
struct OverpassEnvelope {
    #[serde(default)]
    elements: Vec<OverpassElement>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
enum OverpassElement {
    Node {
        id: i64,
        lat: f64,
        lon: f64,
        #[serde(default)]
        tags: HashMap<String, String>,
    },
    Way {
        id: i64,
        #[serde(default)]
        nodes: Vec<i64>,
        #[serde(default)]
        tags: HashMap<String, String>,
        #[serde(default)]
        center: Option<OverpassCenter>,
    },
    Relation {
        id: i64,
        #[serde(default)]
        members: Vec<OverpassMember>,
        #[serde(default)]
        tags: HashMap<String, String>,
        #[serde(default)]
        center: Option<OverpassCenter>,
    },
    #[serde(other)]
    Other,
}

/// The label point of an area, as `out center` reports it: an area can be named without its
/// geometry ever being downloaded.
#[derive(Debug, Clone, Copy, Deserialize)]
struct OverpassCenter {
    lat: f64,
    lon: f64,
}

/// One member of an Overpass relation: its OSM type (`node`, `way`, `relation`), the element it
/// points at and its role (`outer`, `inner` or empty in a multipolygon).
#[derive(Debug, Clone, Deserialize)]
struct OverpassMember {
    #[serde(rename = "type", default)]
    kind: String,
    #[serde(rename = "ref", default)]
    reference: i64,
    #[serde(default)]
    role: String,
}

/// A relation whose members are the ways an area is stitched from.
struct AreaRelation {
    id: i64,
    /// Member way ids with the role OSM gives them.
    ways: Vec<(i64, String)>,
    tags: HashMap<String, String>,
}

/// Parses an Overpass API JSON document into projected [`OsmData`].
pub fn parse_overpass_json(json_str: &str, proj: &LocalProjection) -> Result<OsmData> {
    let envelope: OverpassEnvelope = serde_json::from_str(json_str)?;
    let mut data = OsmData::empty(proj.origin_lat(), proj.origin_lon());
    let mut raw_ways: Vec<(i64, Vec<i64>, HashMap<String, String>)> = Vec::new();
    let mut raw_relations: Vec<AreaRelation> = Vec::new();
    let mut farmyards: Vec<(i64, Vec<[f64; 2]>)> = Vec::new();

    for el in envelope.elements {
        match el {
            OverpassElement::Node { id, lat, lon, tags } => {
                let [x, z] = proj.project(lat, lon);
                if tags.get("highway").map(String::as_str) == Some("street_lamp") {
                    let height_m = tags
                        .get("height")
                        .and_then(|s| parse_meters(s))
                        .unwrap_or(8.0);
                    data.street_lights.push(StreetLight {
                        id,
                        x,
                        z,
                        height_m,
                        kind: tags.get("lamp_type").cloned(),
                    });
                }
                if tags.contains_key("traffic_sign")
                    || matches!(
                        tags.get("highway").map(String::as_str),
                        Some("traffic_signals" | "stop" | "give_way")
                    )
                {
                    let kind = tags
                        .get("traffic_sign")
                        .or_else(|| tags.get("highway"))
                        .cloned()
                        .unwrap_or_else(|| "sign".to_string());
                    data.traffic_signs.push(TrafficSign {
                        id,
                        x,
                        z,
                        kind,
                        text: tags.get("maxspeed").cloned().or_else(|| tags.get("name").cloned()),
                    });
                }
                if tags
                    .get("natural")
                    .is_some_and(|v| v.trim().eq_ignore_ascii_case("tree"))
                {
                    data.trees.push(OsmTree { id, x, z });
                }

                data.nodes.insert(
                    id,
                    OsmNode {
                        id,
                        lat,
                        lon,
                        x,
                        z,
                        tags,
                    },
                );
            }
            OverpassElement::Way {
                id,
                nodes,
                tags,
                center,
            } => {
                if nodes.is_empty() {
                    // `out center` answers with the label point of an area and no geometry.
                    if let (Some(center), Some((kind, name))) = (center, settlement_area_tags(&tags))
                    {
                        let [x, z] = proj.project(center.lat, center.lon);
                        data.place_areas.push(PlaceArea { id, kind, name, x, z });
                    }
                    continue;
                }
                raw_ways.push((id, nodes, tags));
            }
            OverpassElement::Relation {
                id,
                members,
                tags,
                center,
            } => {
                let ways: Vec<(i64, String)> = members
                    .into_iter()
                    .filter(|m| m.kind == "way")
                    .map(|m| (m.reference, m.role))
                    .collect();
                if !ways.is_empty() {
                    raw_relations.push(AreaRelation { id, ways, tags });
                } else if let (Some(center), Some((kind, name))) =
                    (center, settlement_area_tags(&tags))
                {
                    let [x, z] = proj.project(center.lat, center.lon);
                    data.place_areas.push(PlaceArea { id, kind, name, x, z });
                }
            }
            OverpassElement::Other => {}
        }
    }

    // A closed footway that traces the border of a plaza, a car park or a paved outline is that
    // surface's own edge, not a path: a plaza is often mapped with its kerb line drawn as a
    // `highway=footway` ring, and paving it again puts a kerbed path round (and over) the square.
    let area_rings: Vec<Vec<i64>> = raw_ways
        .iter()
        .filter(|(_, nodes, tags)| {
            (ring_ids_close(nodes) || tags.get("area:highway").is_some())
                && !tags
                    .get("highway")
                    .is_some_and(|v| v.trim().eq_ignore_ascii_case("footway"))
        })
        .map(|(_, nodes, _)| normalized_ring(nodes))
        .collect();

    // Multipolygon car parks and squares: OSM draws a big one as a relation whose member ways are
    // the pieces of its outline, and each piece on its own is an open line the reader drops. The
    // outline is stitched here, from the node lists of the ways the relations name.
    let way_members: HashMap<i64, Vec<i64>> = {
        let wanted: HashSet<i64> = raw_relations
            .iter()
            .flat_map(|relation| relation.ways.iter().map(|(way_id, _)| *way_id))
            .collect();
        raw_ways
            .iter()
            .filter(|(id, _, _)| wanted.contains(id))
            .map(|(id, nodes, _)| (*id, nodes.clone()))
            .collect()
    };
    stitch_area_relations(&raw_relations, &way_members, &mut data);

    // A settlement whose outline arrived as member ways (the region cells carry the geometry, not
    // a label point): the centroid of the pieces the query brought is what names it.
    for relation in &raw_relations {
        let Some((kind, name)) = settlement_area_tags(&relation.tags) else {
            continue;
        };
        let mut sum = [0.0f64; 2];
        let mut count = 0_usize;
        for (way_id, _) in &relation.ways {
            let Some(node_ids) = way_members.get(way_id) else {
                continue;
            };
            for node_id in node_ids {
                if let Some(node) = data.nodes.get(node_id) {
                    sum[0] += node.x;
                    sum[1] += node.z;
                    count += 1;
                }
            }
        }
        if count == 0 {
            continue;
        }
        let count = count as f64;
        data.place_areas.push(PlaceArea {
            id: relation.id,
            kind,
            name,
            x: sum[0] / count,
            z: sum[1] / count,
        });
    }

    for (id, node_ids, tags) in raw_ways {
        let coords: Vec<[f64; 2]> = node_ids
            .iter()
            .filter_map(|nid| data.nodes.get(nid).map(|n| [n.x, n.z]))
            .collect();
        if coords.len() < 2 {
            continue;
        }

        // The same settlement, drawn as a closed outline instead of labelled with a node.
        if let Some((kind, name)) = settlement_area_tags(&tags) {
            if let Some([x, z]) = outline_centroid(&coords) {
                data.place_areas.push(PlaceArea {
                    id,
                    kind,
                    name,
                    x,
                    z,
                });
            }
        }

        // A footway that only walks the border of a paved area is that area's outline.
        let traces_an_area = tags
            .get("highway")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("footway"))
            && is_closed_area(&node_ids, &coords)
            && area_rings.contains(&normalized_ring(&node_ids));

        if traces_an_area {
            continue;
        }
        if coords.len() >= 3 && is_closed_area(&node_ids, &coords) && is_pedestrian_square(&tags) {
            data.squares.push(Square {
                id,
                polygon: coords,
                surface_type: square_surface_type(&tags),
                name: tags.get("name").cloned(),
            });
            continue;
        }

        // A car park is an area, so it is read before the road branch: plenty of them carry
        // `highway=service` as well (`highway=service` + `amenity=parking` is the usual way of
        // saying "a parking aisle"), and the road branch used to swallow them, leaving a 6 m wide
        // service way where the mapped tarmac was and no paved area at all.
        if coords.len() >= 3
            && tags.contains_key("highway")
            && is_closed_area(&node_ids, &coords)
            && is_car_park(&tags)
        {
            data.parking_lots.push(ParkingLot {
                id,
                polygon: coords,
                capacity: tags
                    .get("capacity")
                    .and_then(|s| s.trim().split(';').next())
                    .and_then(|s| s.trim().parse::<u32>().ok()),
                surface_type: car_park_surface_type(&tags),
                name: tags.get("name").cloned(),
            });
            continue;
        }

        // `area:highway=*` is the paved outline of a street or a footway: a closed ring that
        // fills the space between the kerbs instead of drawing a line down its middle. Read
        // before the road branch, which would turn it into a 6 m wide carriageway ring with a
        // straight centre line from vertex to vertex through it.
        if coords.len() >= 3
            && !is_car_park(&tags)
            && is_closed_area(&node_ids, &coords)
            && is_paved_outline(&tags)
        {
            data.paved_outlines.push(PavedOutline {
                id,
                polygon: coords,
                surface_type: outline_surface_type(&tags),
                kind: tags
                    .get("area:highway")
                    .map(|v| v.trim().to_ascii_lowercase())
                    .unwrap_or_default(),
                name: tags.get("name").cloned(),
            });
            continue;
        }

        if let Some(hw_tag) = tags.get("highway") {
            let highway = HighwayKind::from_osm_tag(hw_tag);
            let lanes = tags.get("lanes").and_then(|s| s.trim().parse::<u8>().ok());
            // `width:carriageway` is the asphalt when `width` includes sidewalks or verges.
            let width_m = tags
                .get("width")
                .or_else(|| tags.get("width:carriageway"))
                .and_then(|s| parse_meters(s));
            let oneway = matches!(
                tags.get("oneway").map(|s| s.to_ascii_lowercase()).as_deref(),
                Some("yes" | "true" | "1" | "-1")
            );
            let bridge = tags
                .get("bridge")
                .is_some_and(|v| !matches!(v.as_str(), "no" | "false" | "0"));
            let bridge_structure = if bridge {
                BridgeStructure::from_tags(&tags)
            } else {
                BridgeStructure::Unspecified
            };
            // A passage under a house is a street at street level, not a bore under the ground,
            // even when the map gives it the layer of one.
            let passage = tags.get("tunnel").is_some_and(|v| v == "building_passage");
            let tunnel = !passage
                && tags
                    .get("tunnel")
                    .is_some_and(|v| !matches!(v.as_str(), "no" | "false" | "0"));
            let layer = tags
                .get("layer")
                .and_then(|s| s.trim().parse::<i8>().ok())
                .unwrap_or(if bridge {
                    1
                } else if tunnel {
                    -1
                } else {
                    0
                });
            // Without a tunnel a negative layer only says what is drawn over what: a square under
            // an arcade, a road in a cutting. The way itself is on the ground.
            let layer = if tunnel { layer } else { layer.max(0) };
            let surface_type = tags
                .get("surface")
                .and_then(|s| SurfaceType::from_osm_tag(s))
                .unwrap_or_else(|| highway.default_surface());
            let maxspeed_kmh = tags.get("maxspeed").and_then(|s| parse_speed_kmh(s));

            data.ways.push(RoadWay {
                id,
                node_ids,
                coords,
                highway,
                lanes,
                width_m,
                oneway,
                bridge,
                bridge_structure,
                layer,
                tunnel,
                surface_type,
                name: tags
                    .get("name")
                    .cloned()
                    .or_else(|| tags.get("ref").cloned()),
                maxspeed_kmh,
                tags,
            });
            continue;
        }

        // Fortification walls (`barrier=city_wall`, `historic=city_walls`) are a thick stone
        // curtain with a crenellated parapet, not a building and not a 1.8 m plot wall.
        if is_city_wall_tags(&tags) {
            let closed = ring_is_closed(&node_ids, &coords);
            data.castle_walls.push(OsmWall {
                id,
                points: coords,
                closed,
                material: tags
                    .get("material")
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| !s.is_empty()),
                height_m: tags.get("height").and_then(|s| parse_meters(s)),
                from_farmyard: false,
            });
            continue;
        }

        let man_made_kind = tags.get("man_made").map(|s| s.trim().to_ascii_lowercase());
        let tower_type = tags.get("tower:type").map(|s| s.trim().to_ascii_lowercase());
        let building_tag = tags.get("building").map(|s| s.trim().to_ascii_lowercase());
        // A tower mapped as a structure (`man_made=tower`, `tower:type=defensive`) without a
        // `building` tag is still a solid stone tower; no house carries that pair.
        let tower_only = building_tag.is_none()
            && man_made_kind.as_deref() == Some("tower")
            && tower_type.as_deref() == Some("defensive");
        if let Some(b_kind) = building_tag.or_else(|| tower_only.then(|| "tower".to_string())) {
            let levels = tags
                .get("building:levels")
                .and_then(|s| s.split(';').next())
                .and_then(|s| s.trim().parse::<u16>().ok());
            let amenity_or_shop = tags
                .get("shop")
                .or_else(|| tags.get("amenity"))
                .or_else(|| tags.get("tourism"))
                .or_else(|| tags.get("historic"))
                .or_else(|| tags.get("man_made"))
                .cloned();
            let is_worship = amenity_or_shop
                .as_deref()
                .is_some_and(|v| v.eq_ignore_ascii_case("place_of_worship"));
            // A defensive tower is a historic structure, not a house: without a mapped height
            // it takes the tower table (its plan decides), never the house floors.
            let is_defensive_tower = (b_kind == "tower" || man_made_kind.as_deref() == Some("tower"))
                && tower_type.as_deref() != Some("communication")
                && (tower_type.as_deref() == Some("defensive") || b_kind == "tower");
            let mapped_height = tags.get("height").and_then(|s| parse_meters(s));
            let height_m = match (mapped_height, levels) {
                (Some(h), _) => h,
                (None, Some(l)) => (l as f32) * 3.2,
                (None, None) => {
                    let implied = if is_defensive_tower {
                        defensive_tower_height_m(plan_extent_m(&coords))
                    } else {
                        default_building_height(&b_kind, is_worship)
                    };
                    // No kind default may grow into a tower block of flats.
                    implied.min(UNMAPPED_HISTORIC_HEIGHT_LIMIT_M)
                }
            };
            let name = tags.get("name").cloned();
            let roof_shape = tags
                .get("roof:shape")
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty());
            let building_colour = tags
                .get("building:colour")
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty());
            let roof_colour = tags
                .get("roof:colour")
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty());
            let building_material = tags
                .get("building:material")
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty());
            let kind = if is_defensive_tower {
                "defensive_tower".to_string()
            } else {
                b_kind.clone()
            };
            data.buildings.push(BuildingFootprint {
                id,
                polygon: coords,
                height_m,
                levels,
                kind,
                name,
                amenity_or_shop,
                roof_shape,
                building_colour,
                roof_colour,
                building_material,
            });
            continue;
        }

        // The remaining car parks: one whose tags also name a building or a wall was taken by the
        // branch above, so what lands here is the plain `amenity=parking` ring. It has to close on
        // itself, or it is not an area and the mesher has no ring to pave.
        if is_car_park(&tags) && is_closed_area(&node_ids, &coords) {
            data.parking_lots.push(ParkingLot {
                id,
                polygon: coords,
                capacity: tags
                    .get("capacity")
                    .and_then(|s| s.trim().split(';').next())
                    .and_then(|s| s.trim().parse::<u32>().ok()),
                surface_type: car_park_surface_type(&tags),
                name: tags.get("name").cloned(),
            });
            continue;
        }

        if let Some(ww_tag) = tags.get("waterway") {
            let raw_kind = ww_tag.trim().to_ascii_lowercase();
            match raw_kind.as_str() {
                "river" | "canal" | "riverbank" => {
                    let default_w = match raw_kind.as_str() {
                        "canal" => 6.0,
                        _ => 8.0,
                    };
                    let width_m = tags
                        .get("width")
                        .and_then(|s| parse_meters(s))
                        .map(f64::from)
                        .unwrap_or(default_w);
                    data.waterways.push(OsmWaterway {
                        id,
                        name: tags.get("name").cloned(),
                        kind: raw_kind.clone(),
                        width_m,
                        points: coords.clone(),
                        dry: channel_is_dry(&raw_kind, width_m, &tags),
                    });
                    if raw_kind == "riverbank" {
                        data.land_cover.push(LandCoverZone {
                            id,
                            polygon: coords,
                            kind: LandCoverKind::Water,
                            name: tags.get("name").cloned(),
                        });
                    }
                    continue;
                }
                "stream" | "brook" | "drain" | "ditch" => {
                    let width_m = tags
                        .get("width")
                        .and_then(|s| parse_meters(s))
                        .map(f64::from)
                        .unwrap_or(1.2);
                    data.waterways.push(OsmWaterway {
                        id,
                        name: tags.get("name").cloned(),
                        // `ditch` and `drain` keep their own kind: they are dug drains, not
                        // streams, and almost none of them carries water all year.
                        kind: raw_kind.clone(),
                        width_m,
                        points: coords,
                        dry: channel_is_dry(&raw_kind, width_m, &tags),
                    });
                    continue;
                }
                _ => {}
            }
        }

        if tags
            .get("natural")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("tree_row"))
        {
            if coords.len() >= 2 {
                data.tree_rows.push(OsmTreeRow { id, points: coords });
            }
            continue;
        }

        if coords.len() >= 3 {
            if let Some(hist_tag) = tags.get("historic") {
                let h_kind = hist_tag.trim().to_ascii_lowercase();
                if matches!(h_kind.as_str(), "castle" | "fort" | "tower" | "ruins") {
                    let mapped_height = tags.get("height").and_then(|s| parse_meters(s));
                    let height_m = match mapped_height {
                        Some(h) => h,
                        None => {
                            let implied = if h_kind == "tower" || h_kind == "ruins" {
                                defensive_tower_height_m(plan_extent_m(&coords))
                            } else {
                                10.5
                            };
                            implied.min(UNMAPPED_HISTORIC_HEIGHT_LIMIT_M)
                        }
                    };
                    let kind = if h_kind == "tower" && mapped_height.is_none() {
                        "defensive_tower".to_string()
                    } else {
                        "castle".to_string()
                    };
                    data.buildings.push(BuildingFootprint {
                        id,
                        polygon: coords,
                        height_m,
                        levels: Some(3),
                        kind,
                        name: tags.get("name").cloned(),
                        amenity_or_shop: Some(h_kind),
                        roof_shape: None,
                        building_colour: tags.get("building:colour").cloned(),
                        roof_colour: tags.get("roof:colour").cloned(),
                        building_material: tags.get("building:material").cloned(),
                    });
                    continue;
                }
            }
        }

        if tags
            .get("barrier")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("wall"))
        {
            let closed = ring_is_closed(&node_ids, &coords);
            data.walls.push(OsmWall {
                id,
                points: coords,
                closed,
                material: tags
                    .get("material")
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| !s.is_empty()),
                height_m: tags.get("height").and_then(|s| parse_meters(s)),
                from_farmyard: false,
            });
            continue;
        }

        if is_forest_zone_way(&tags) && coords.len() >= 3 {
            if is_conifer_wood(&tags) {
                data.conifer_zones.push(LandCoverZone {
                    id,
                    polygon: coords.clone(),
                    kind: LandCoverKind::Forest,
                    name: tags.get("name").cloned(),
                });
            }
            data.forest_zones.push(coords.clone());
        }

        if coords.len() >= 3
            && tags
                .get("landuse")
                .is_some_and(|v| v.trim().eq_ignore_ascii_case("residential"))
        {
            data.urban_areas.push(coords.clone());
        }

        if coords.len() >= 3
            && tags
                .get("landuse")
                .is_some_and(|v| v.trim().eq_ignore_ascii_case("farmyard"))
        {
            farmyards.push((id, coords.clone()));
        }

        if let Some(lc_kind) = classify_land_cover(&tags) {
            data.land_cover.push(LandCoverZone {
                id,
                polygon: coords,
                kind: lc_kind,
                name: tags.get("name").cloned(),
            });
        }
    }

    for (id, mut coords) in farmyards {
        if !farmyard_has_drawn_wall(&coords, &data.walls) {
            if let (Some(&first), Some(&last)) = (coords.first(), coords.last()) {
                if (first[0] - last[0]).squared() + (first[1] - last[1]).squared() > 0.01 {
                    coords.push(first);
                }
            }
            data.walls.push(OsmWall {
                id,
                points: coords,
                closed: true,
                material: None,
                height_m: None,
                from_farmyard: true,
            });
        }
    }

    // One order for the settlement areas, whatever order the cells or the payload listed them in.
    data.place_areas.sort_by_key(|area| area.id);

    Ok(data)
}

/// True when the tags describe a fortification wall: `barrier=city_wall` or the historic
/// spellings (`historic=city_walls`, `historic=citywalls`). Those are stone curtains with a
/// crenellated parapet, so they must not become 1.8 m plot walls or a solid building block.
fn is_city_wall_tags(tags: &HashMap<String, String>) -> bool {
    tags.get("barrier")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("city_wall"))
        || tags.get("historic").is_some_and(|v| {
            matches!(
                v.trim().to_ascii_lowercase().as_str(),
                "city_walls" | "city_wall" | "citywalls"
            )
        })
}

/// Mean of the points of an outline, dropping a last one that repeats the first: the closing
/// vertex of a ring is not an extra vertex, and counting it twice drags the label point to that
/// corner. `None` for an empty list.
pub fn outline_centroid(points: &[[f64; 2]]) -> Option<[f64; 2]> {
    let closed = points.len() >= 2 && points[0] == points[points.len() - 1];
    let ring = if closed {
        &points[..points.len() - 1]
    } else {
        points
    };
    if ring.is_empty() {
        return None;
    }
    let count = ring.len() as f64;
    let sum_x: f64 = ring.iter().map(|point| point[0]).sum();
    let sum_z: f64 = ring.iter().map(|point| point[1]).sum();
    Some([sum_x / count, sum_z / count])
}

/// `place` kind and trimmed `name` of a settlement drawn as an area, or `None` when the tags are
/// not one (a `place=square` plaza, a `place=locality` plot of land, an unnamed outline).
pub fn settlement_area_tags(tags: &HashMap<String, String>) -> Option<(String, String)> {
    let kind = tags.get("place")?.trim().to_ascii_lowercase();
    if !SETTLEMENT_PLACE_VALUES.contains(&kind.as_str()) {
        return None;
    }
    let name = tags.get("name")?.trim();
    if name.is_empty() {
        return None;
    }
    Some((kind, name.to_string()))
}

/// A country boundary that contains a point, as the `is_in` query reports it.
///
/// Nothing but the tags of the areas around one point is downloaded: a national outline is
/// millions of nodes, and all the card needs to know is which country it is in.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AdminCountry {
    /// `name:en`, the English name Content Manager groups tracks by.
    pub name_en: Option<String>,
    /// `name`, the name in the country's own language or languages.
    pub name: Option<String>,
    /// `ISO3166-1` alpha-2 code, when the boundary carries one.
    pub iso_code: Option<String>,
}

impl AdminCountry {
    /// What the card writes: the English name, then the local one, then the ISO code. `None`
    /// when the boundary carries no label at all, which is no better than an empty field.
    pub fn label(&self) -> Option<&str> {
        self.name_en
            .as_deref()
            .or(self.name.as_deref())
            .or(self.iso_code.as_deref())
    }
}

/// Overpass QL for the country around one point: the areas that contain it, kept only where they
/// are the administrative boundary at `admin_level=2`, printed with their tags and no geometry.
pub fn build_country_query(lat: f64, lon: f64) -> String {
    format!(
        "[out:json][timeout:12];is_in({lat:.6},{lon:.6})->.point;\
         area.point[\"boundary\"=\"administrative\"][\"admin_level\"=\"2\"];\
         out tags qt;"
    )
}

/// The country of an `is_in` payload, or `None` when no `admin_level=2` boundary contains the
/// point. A payload that is not the JSON the query asks for is an error.
pub fn parse_is_in_country(json_str: &str) -> Result<Option<AdminCountry>> {
    let envelope: IsInEnvelope = serde_json::from_str(json_str)?;
    let mut candidates: Vec<AdminCountry> = envelope
        .elements
        .into_iter()
        .filter(|area| {
            area.tags
                .get("boundary")
                .is_some_and(|value| value.trim().eq_ignore_ascii_case("administrative"))
                && area.tags.get("admin_level").map(|value| value.trim()) == Some("2")
        })
        .map(|area| AdminCountry {
            name_en: trimmed_tag(&area.tags, "name:en"),
            name: trimmed_tag(&area.tags, "name"),
            iso_code: trimmed_tag(&area.tags, "ISO3166-1")
                .or_else(|| trimmed_tag(&area.tags, "ISO3166-1:alpha2")),
        })
        .filter(|country| country.label().is_some())
        .collect();
    // Two level-2 boundaries can hold the same point: a claimed territory inside the country that
    // administers it, an overseas region inside its mother country. The one carrying an ISO code
    // is the country the rest of the world names; the label settles the rest, so the answer never
    // depends on the order the areas arrive in.
    candidates.sort_by(|a, b| {
        (a.iso_code.is_none(), a.label().unwrap_or_default())
            .cmp(&(b.iso_code.is_none(), b.label().unwrap_or_default()))
    });
    Ok(candidates.into_iter().next())
}

fn trimmed_tag(tags: &HashMap<String, String>, key: &str) -> Option<String> {
    tags.get(key)
        .map(|value| value.trim())
        .filter(|value| !value.is_empty())
        .map(str::to_string)
}

/// Response of an `is_in ... out tags` query: the areas around a point, without their geometry.
#[derive(Debug, Deserialize)]
struct IsInEnvelope {
    #[serde(default)]
    elements: Vec<IsInArea>,
}

#[derive(Debug, Deserialize)]
struct IsInArea {
    #[serde(default)]
    tags: HashMap<String, String>,
}

/// True when the tags describe a pedestrian square or plaza: `place=square`, `highway=pedestrian`
/// closed as an area (`area=yes`), or the `area:highway=pedestrian` spelling of the same thing.
///
/// A `highway=pedestrian` line is an ordinary walking street and stays a road; only the closed
/// ring is a surface to pave. The caller checks the ring is closed before paving it, so a
/// `highway=pedestrian` that merely encloses something (`area=yes` on a walking loop) is still a
/// path and not a plaza.
fn is_pedestrian_square(tags: &HashMap<String, String>) -> bool {
    if tags
        .get("place")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("square"))
    {
        return true;
    }
    if tags
        .get("area:highway")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("pedestrian"))
    {
        return true;
    }
    let pedestrian = tags
        .get("highway")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("pedestrian"));
    pedestrian
        && tags
            .get("area")
            .is_some_and(|v| {
                matches!(v.trim().to_ascii_lowercase().as_str(), "yes" | "1" | "true")
            })
}

/// True when the tags describe a car park that is drawn as an area.
///
/// `amenity=parking` is the plain spelling; `amenity=parking_space` names a single bay and is
/// left out, because paving each bay of a supermarket lot as its own slab is not what OSM means.
/// The value is read with the whitespace and the case trimmed: OSM data is written by hand, and
/// `amenity=Parking` or `amenity= parking ` is the same car park.
fn is_car_park(tags: &HashMap<String, String>) -> bool {
    tags.get("amenity")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("parking"))
}

/// Paving of a car park: OSM `surface=*` when tagged, asphalt otherwise.
fn car_park_surface_type(tags: &HashMap<String, String>) -> SurfaceType {
    tags.get("surface")
        .and_then(|s| SurfaceType::from_osm_tag(s))
        .unwrap_or(SurfaceType::Asphalt)
}

/// True when the tags draw the paved surface of a street as an area: `area:highway=<road class>`,
/// a spelling of every class the map knows (and `area:highway=pedestrian` among them).
///
/// The paved outline is the surface itself, so it is paved as a slab; the `highway=*` line that
/// carries the same street keeps its carriageway, and the two overlap without fighting, because
/// the plan cuts the slab out of the ground and the carriageway is drawn over it.
fn is_paved_outline(tags: &HashMap<String, String>) -> bool {
    tags.get("area:highway").is_some_and(|v| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "motorway"
                | "trunk"
                | "primary"
                | "secondary"
                | "tertiary"
                | "unclassified"
                | "residential"
                | "living_street"
                | "service"
                | "track"
                | "footway"
                | "path"
                | "pedestrian"
                | "cycleway"
                | "steps"
                | "yes"
        )
    })
}

/// Paving of a street outline: OSM `surface=*` when tagged.
///
/// The default follows what the outline fills: the tarmac of a road or a service aisle is asphalt,
/// while a footway or a path outline is the slabbed walking surface the core lays a path in.
fn outline_surface_type(tags: &HashMap<String, String>) -> SurfaceType {
    if let Some(surface) = tags.get("surface").and_then(|s| SurfaceType::from_osm_tag(s)) {
        return surface;
    }
    let walking = tags.get("area:highway").is_some_and(|v| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "footway" | "path" | "cycleway" | "steps"
        )
    });
    if walking {
        SurfaceType::Cobblestone
    } else {
        SurfaceType::Asphalt
    }
}

/// Paving of a pedestrian square: OSM `surface=*` when tagged, granite sett otherwise.
///
/// A Spanish plaza is almost never asphalt: it is slabbed or cobbled, so an untagged one takes
/// [`SurfaceType::Cobblestone`] instead of the car park default.
fn square_surface_type(tags: &HashMap<String, String>) -> SurfaceType {
    tags.get("surface")
        .and_then(|s| SurfaceType::from_osm_tag(s))
        .unwrap_or(SurfaceType::Cobblestone)
}

/// True when a way list of node ids closes on itself: same node at both ends.
fn ring_ids_close(node_ids: &[i64]) -> bool {
    node_ids.len() >= 4 && node_ids.first() == node_ids.last()
}

/// A ring of node ids as a value that compares the same whichever node it starts at, or if the
/// direction is reversed: the key for "these two ways trace the same outline".
fn normalized_ring(node_ids: &[i64]) -> Vec<i64> {
    let mut ring = node_ids.to_vec();
    if ring.len() >= 2 && ring.first() == ring.last() {
        ring.pop();
    }
    if ring.len() < 3 {
        return ring;
    }
    let forward = {
        let start = ring
            .iter()
            .enumerate()
            .min_by_key(|(_, id)| **id)
            .map(|(i, _)| i)
            .unwrap_or(0);
        let mut out = Vec::with_capacity(ring.len());
        for k in 0..ring.len() {
            out.push(ring[(start + k) % ring.len()]);
        }
        out
    };
    let mut reversed_input = ring.clone();
    reversed_input.reverse();
    let start = reversed_input
        .iter()
        .enumerate()
        .min_by_key(|(_, id)| **id)
        .map(|(i, _)| i)
        .unwrap_or(0);
    let mut backward = Vec::with_capacity(reversed_input.len());
    for k in 0..reversed_input.len() {
        backward.push(reversed_input[(start + k) % reversed_input.len()]);
    }
    forward.min(backward)
}

/// True when a way closes on itself: by first/last node id, or by coincident first/last
/// coordinate when the ids were dropped (`node_ids` shorter than the ring, a stitched relation).
fn is_closed_area(node_ids: &[i64], coords: &[[f64; 2]]) -> bool {
    ring_is_closed(node_ids, coords)
}

/// Reads the car parks and squares drawn as a multipolygon relation.
///
/// A big car park or plaza is often a relation whose `outer` members are the pieces of one
/// outline; each piece is an open way and the reader drops it. The pieces are joined here in
/// order of shared node id, and the ring they close becomes a `ParkingLot` or a `Square` with the
/// relation's id.
///
/// Only the outer ring is used. A hole (an island, a building inside the plaza) is left out of the
/// paving, which fills it: a slab with a hole is a mesh the paved-area pass cannot solve, and the
/// building on it stands on its own mesh anyway.
fn stitch_area_relations(
    relations: &[AreaRelation],
    way_members: &HashMap<i64, Vec<i64>>,
    data: &mut OsmData,
) {
    for relation in relations {
        let parking = is_car_park(&relation.tags);
        let square = is_pedestrian_square(&relation.tags);
        if !parking && !square {
            continue;
        }
        let mut outer: Vec<Vec<i64>> = Vec::new();
        for (way_id, role) in &relation.ways {
            if !role.is_empty() && !role.eq_ignore_ascii_case("outer") {
                continue;
            }
            if let Some(nodes) = way_members.get(way_id) {
                outer.push(nodes.clone());
            }
        }
        let Some(ring) = join_way_pieces(&outer) else {
            continue;
        };
        let coords: Vec<[f64; 2]> = ring
            .iter()
            .filter_map(|nid| data.nodes.get(nid).map(|n| [n.x, n.z]))
            .collect();
        if !is_closed_area(&ring, &coords) {
            continue;
        }
        if parking {
            data.parking_lots.push(ParkingLot {
                id: relation.id,
                polygon: coords,
                capacity: relation
                    .tags
                    .get("capacity")
                    .and_then(|s| s.trim().split(';').next())
                    .and_then(|s| s.trim().parse::<u32>().ok()),
                surface_type: car_park_surface_type(&relation.tags),
                name: relation.tags.get("name").cloned(),
            });
        } else {
            data.squares.push(Square {
                id: relation.id,
                polygon: coords,
                surface_type: square_surface_type(&relation.tags),
                name: relation.tags.get("name").cloned(),
            });
        }
    }
}

/// Joins the pieces of a multipolygon outline into one ring of node ids.
///
/// Each piece is used once, always at the end of the ring built so far: the shared node is the
/// one that links them, and the direction of a piece is flipped when it arrives head to tail.
/// `None` when the pieces do not close a single ring (a gap, or several separate outlines).
fn join_way_pieces(pieces: &[Vec<i64>]) -> Option<Vec<i64>> {
    let mut pieces: Vec<&Vec<i64>> = pieces.iter().filter(|p| p.len() >= 2).collect();
    if pieces.is_empty() {
        return None;
    }
    let mut ring: Vec<i64> = pieces.remove(0).clone();
    while !pieces.is_empty() {
        let tail = *ring.last()?;
        let next = pieces
            .iter()
            .position(|p| p.first() == Some(&tail) || p.last() == Some(&tail))?;
        let piece = pieces.remove(next);
        if piece.first() == Some(&tail) {
            ring.extend(piece.iter().skip(1).copied());
        } else {
            ring.extend(piece.iter().rev().skip(1).copied());
        }
    }
    Some(ring)
}

/// True when an OSM way closes on itself, by node id or by coincident first/last coordinate.
fn ring_is_closed(node_ids: &[i64], coords: &[[f64; 2]]) -> bool {
    if coords.len() < 4 {
        return false;
    }
    if node_ids.first() == node_ids.last() {
        return true;
    }
    let (Some(first), Some(last)) = (coords.first(), coords.last()) else {
        return false;
    };
    (first[0] - last[0]).squared() + (first[1] - last[1]).squared() <= 0.01
}

/// Widest side of a footprint's bounding box in meters: the plan size that decides how tall a
/// defensive tower has to be when OSM maps no `height`.
pub fn plan_extent_m(coords: &[[f64; 2]]) -> f32 {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in coords {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_z = min_z.min(p[1]);
        max_z = max_z.max(p[1]);
    }
    if !min_x.is_finite() || !min_z.is_finite() {
        return 0.0;
    }
    (max_x - min_x).max(max_z - min_z) as f32
}

/// Shortest and tallest a defensive tower may be when OSM maps no `height`.
pub const DEFENSIVE_TOWER_MIN_M: f32 = 12.0;
/// Longest a defensive tower may be when OSM maps no `height`.
pub const DEFENSIVE_TOWER_MAX_M: f32 = 20.0;
/// Ceiling for any historic building whose height OSM leaves out: nothing becomes a tower
/// block of flats by default.
pub const UNMAPPED_HISTORIC_HEIGHT_LIMIT_M: f32 = 25.0;

/// Height OSM implies for a defensive tower with no `height` and no `building:levels`.
///
/// A narrow plan is a slim tower of about [`DEFENSIVE_TOWER_MIN_M`]; a broad one (a keep with
/// corner towers inside its footprint) reaches [`DEFENSIVE_TOWER_MAX_M`]. Never a house default.
pub fn defensive_tower_height_m(plan_extent_m: f32) -> f32 {
    if !plan_extent_m.is_finite() {
        return DEFENSIVE_TOWER_MIN_M;
    }
    (DEFENSIVE_TOWER_MIN_M + (plan_extent_m - 4.0) * 0.8)
        .clamp(DEFENSIVE_TOWER_MIN_M, DEFENSIVE_TOWER_MAX_M)
}

fn point_segment_dist_sq(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dz = b[1] - a[1];
    let len_sq = dx * dx + dz * dz;
    if len_sq <= 1e-12 {
        return (p[0] - a[0]).squared() + (p[1] - a[1]).squared();
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len_sq).clamp(0.0, 1.0);
    let qx = a[0] + dx * t;
    let qz = a[1] + dz * t;
    (p[0] - qx).squared() + (p[1] - qz).squared()
}

/// True when an explicit `barrier=wall` already covers a substantial share of the farmyard edge.
fn farmyard_has_drawn_wall(ring: &[[f64; 2]], walls: &[OsmWall]) -> bool {
    let explicit: Vec<&OsmWall> = walls.iter().filter(|w| !w.from_farmyard && w.points.len() >= 2).collect();
    if explicit.is_empty() || ring.len() < 3 {
        return false;
    }
    const THRESHOLD_SQ: f64 = 3.5 * 3.5;
    let mut total = 0usize;
    let mut covered = 0usize;
    let n = ring.len();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let len = ((b[0] - a[0]).squared() + (b[1] - a[1]).squared()).sqrt();
        if len < 0.1 {
            continue;
        }
        let steps = (len / 4.0).ceil().max(1.0) as usize;
        for s in 0..steps {
            let t = (s as f64 + 0.5) / steps as f64;
            let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            total += 1;
            if explicit.iter().any(|w| {
                w.points
                    .windows(2)
                    .any(|seg| point_segment_dist_sq(p, seg[0], seg[1]) <= THRESHOLD_SQ)
            }) {
                covered += 1;
            }
        }
    }
    total > 0 && covered * 4 >= total
}

fn is_forest_zone_way(tags: &HashMap<String, String>) -> bool {
    matches!(
        tags.get("natural").map(|s| s.to_ascii_lowercase()).as_deref(),
        Some("wood" | "scrub")
    ) || matches!(
        tags.get("landuse").map(|s| s.to_ascii_lowercase()).as_deref(),
        Some("forest" | "orchard" | "wood")
    )
}

fn is_conifer_wood(tags: &HashMap<String, String>) -> bool {
    let value = |key: &str| tags.get(key).map(|s| s.trim().to_ascii_lowercase());
    matches!(
        value("leaf_type").as_deref(),
        Some("needleleaved" | "needleleaf")
    ) || matches!(value("wood").as_deref(), Some("coniferous"))
}

fn classify_land_cover(tags: &HashMap<String, String>) -> Option<LandCoverKind> {
    if let Some(lu) = tags.get("landuse").map(|s| s.to_ascii_lowercase()) {
        return match lu.as_str() {
            "forest" | "wood" => Some(LandCoverKind::Forest),
            "grass" | "meadow" | "farmland" | "orchard" | "vineyard" | "recreation_ground" => {
                Some(LandCoverKind::Grass)
            }
            "quarry" | "scree" => Some(LandCoverKind::Rock),
            "reservoir" | "basin" => Some(LandCoverKind::Water),
            "residential" | "commercial" | "industrial" | "retail" => Some(LandCoverKind::Urban),
            _ => None,
        };
    }
    if let Some(nat) = tags.get("natural").map(|s| s.to_ascii_lowercase()) {
        return match nat.as_str() {
            "wood" | "scrub" => Some(LandCoverKind::Forest),
            "grassland" | "heath" | "fell" => Some(LandCoverKind::Grass),
            "bare_rock" | "scree" | "cliff" | "rock" => Some(LandCoverKind::Rock),
            "water" | "wetland" => Some(LandCoverKind::Water),
            "sand" | "beach" | "dune" => Some(LandCoverKind::Sand),
            _ => None,
        };
    }
    if tags.get("leisure").map(String::as_str) == Some("park") {
        return Some(LandCoverKind::Grass);
    }
    None
}

/// Height OSM implies for a building that carries no `height` and no `building:levels`.
///
/// Also tells a real mapped height apart from the kind default when the Catastro floors have to
/// fill the gap: only the default may be replaced.
pub fn default_building_height(kind: &str, is_worship: bool) -> f32 {
    match kind {
        "shed" | "garage" | "garages" | "hut" | "farm_auxiliary" | "barn" => 3.6,
        "church" | "cathedral" | "chapel" | "castle" | "civic" | "public" | "townhall" => 11.2,
        "apartments" | "commercial" | "office" | "hotel" => 9.6,
        _ if is_worship => 10.2,
        _ => 6.2,
    }
}

/// Widest `waterway=stream` that is taken as dry when its tags do not say it carries water.
///
/// A brook a couple of metres wide that the map does not mark `intermittent=no` is a dry bed
/// most of the year; a wider one is a permanent course.
pub const NARROW_STREAM_MAX_M: f64 = 3.0;

/// Whether a `waterway=*` line carries no water most of the year.
///
/// Inland Spain is drawn with channels that are dry for months: `intermittent=yes`,
/// `seasonal=yes`, `waterway=ditch`/`drain`, or a narrow `stream` without `intermittent=no`.
/// Only a river, a canal and a stream mapped as permanent get a water sheet.
pub fn channel_is_dry(kind: &str, width_m: f64, tags: &HashMap<String, String>) -> bool {
    let tag_is = |key: &str, wanted: &str| {
        tags.get(key)
            .is_some_and(|value| value.trim().eq_ignore_ascii_case(wanted))
    };
    // Mapped as carrying water all year: the tag beats every other hint.
    if tag_is("intermittent", "no") {
        return false;
    }
    if tag_is("intermittent", "yes") || tag_is("seasonal", "yes") {
        return true;
    }
    match kind {
        "ditch" | "drain" => true,
        "stream" | "brook" => width_m <= NARROW_STREAM_MAX_M,
        _ => false,
    }
}

fn parse_meters(raw: &str) -> Option<f32> {
    let cleaned = raw
        .trim()
        .trim_end_matches("meters")
        .trim_end_matches("meter")
        .trim_end_matches('m')
        .trim()
        .replace(',', ".");
    cleaned.parse::<f32>().ok().filter(|v| v.is_finite() && *v > 0.0)
}

fn parse_speed_kmh(raw: &str) -> Option<u16> {
    let trimmed = raw.trim().to_ascii_lowercase();
    if let Some(num_part) = trimmed.strip_suffix("mph") {
        return num_part
            .trim()
            .parse::<f32>()
            .ok()
            .map(|mph| (mph * 1.60934).round() as u16);
    }
    let digits: String = trimmed.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<u16>().ok()
}

/// Deterministic offline synthetic generator for unit tests and `terracorsa demo`.
pub struct SyntheticOsmGenerator;

impl SyntheticOsmGenerator {
    /// Generates a deterministic Spanish mountain-pass rally stage `(OsmData, ElevationGrid)`
    /// with hairpins, a ravine bridge, a rock tunnel, side tracks, forest/rock zones, lights, and signs.
    pub fn generate_mountain_pass(
        origin_lat: f64,
        origin_lon: f64,
        length_m: f64,
    ) -> Result<(OsmData, ElevationGrid)> {
        let proj = LocalProjection::new(origin_lat, origin_lon)?;
        let span = length_m.clamp(600.0, 10_000.0);
        let mut data = OsmData::empty(origin_lat, origin_lon);
        let mut next_node_id = 1_i64;
        let mut next_way_id = 10_000_i64;

        let mut add_node = |x: f64, z: f64, tags: HashMap<String, String>| -> i64 {
            let id = next_node_id;
            next_node_id += 1;
            let (lat, lon) = proj.unproject(x, z);
            data.nodes.insert(
                id,
                OsmNode {
                    id,
                    lat,
                    lon,
                    x,
                    z,
                    tags,
                },
            );
            id
        };

        // Main mountain pass winding centerline from SW (-span/2, span/2) to NE (+span/2, -span/2)
        let n_pts = 48_usize;
        let mut spine_pts: Vec<[f64; 2]> = Vec::with_capacity(n_pts);
        let mut spine_ids: Vec<i64> = Vec::with_capacity(n_pts);
        for i in 0..n_pts {
            let t = i as f64 / (n_pts - 1) as f64;
            let base_x = (t - 0.5) * span * 0.85;
            let base_z = (0.5 - t) * span * 0.65;
            // Hairpin S-bends
            let bend_amp = span * 0.12;
            let x = base_x + (t * std::f64::consts::PI * 4.0).sin() * bend_amp;
            let z = base_z + (t * std::f64::consts::PI * 3.0).cos() * (bend_amp * 0.55);
            spine_pts.push([x, z]);
            spine_ids.push(add_node(x, z, HashMap::new()));
        }

        // Split main spine into 3 continuous ways: approach -> bridge -> climb/tunnel
        let split_a = 15;
        let split_b = 20;
        let split_c = 34;
        let split_d = 38;

        let segments = [
            (0..=split_a, false, false, 0i8, "Carretera del Puerto"),
            (split_a..=split_b, true, false, 1i8, "Puente del Barranco"),
            (split_b..=split_c, false, false, 0i8, "Carretera del Puerto"),
            (split_c..=split_d, false, true, -1i8, "Túnel de la Peña"),
            (split_d..=n_pts - 1, false, false, 0i8, "Carretera del Puerto"),
        ];

        for (range, bridge, tunnel, layer, name) in segments {
            let ids: Vec<i64> = range.clone().map(|idx| spine_ids[idx]).collect();
            let coords: Vec<[f64; 2]> = range.map(|idx| spine_pts[idx]).collect();
            let mut tags = HashMap::new();
            tags.insert("highway".into(), "secondary".into());
            tags.insert("name".into(), name.into());
            if bridge {
                tags.insert("bridge".into(), "yes".into());
            }
            if tunnel {
                tags.insert("tunnel".into(), "yes".into());
            }
            data.ways.push(RoadWay {
                id: next_way_id,
                node_ids: ids,
                coords,
                highway: HighwayKind::Secondary,
                lanes: Some(2),
                width_m: Some(7.0),
                oneway: false,
                bridge,
                bridge_structure: BridgeStructure::Unspecified,
                layer,
                tunnel,
                surface_type: SurfaceType::Asphalt,
                name: Some(name.into()),
                maxspeed_kmh: Some(70),
                tags,
            });
            next_way_id += 1;
        }

        // Add 3 branching dirt/forest side tracks connected to spine nodes
        for (idx, side_dir, label) in [
            (10usize, [140.0, 90.0], "Pista Forestal Sur"),
            (25usize, [-160.0, -70.0], "Camino del Mirador"),
            (40usize, [120.0, -110.0], "Senda de los Pinos"),
        ] {
            let anchor = spine_pts[idx];
            let anchor_id = spine_ids[idx];
            let mid = [anchor[0] + side_dir[0] * 0.5, anchor[1] + side_dir[1] * 0.5];
            let end = [anchor[0] + side_dir[0], anchor[1] + side_dir[1]];
            let mid_id = add_node(mid[0], mid[1], HashMap::new());
            let end_id = add_node(end[0], end[1], HashMap::new());
            let mut tags = HashMap::new();
            tags.insert("highway".into(), "track".into());
            tags.insert("surface".into(), "gravel".into());
            tags.insert("name".into(), label.into());
            data.ways.push(RoadWay {
                id: next_way_id,
                node_ids: vec![anchor_id, mid_id, end_id],
                coords: vec![anchor, mid, end],
                highway: HighwayKind::Track,
                lanes: Some(1),
                width_m: Some(3.5),
                oneway: false,
                bridge: false,
                bridge_structure: BridgeStructure::Unspecified,
                layer: 0,
                tunnel: false,
                surface_type: SurfaceType::Gravel,
                name: Some(label.into()),
                maxspeed_kmh: Some(30),
                tags,
            });
            next_way_id += 1;
        }

        // Mountain refuges & stone buildings
        for (i, &[bx, bz]) in [
            [spine_pts[3][0] - 28.0, spine_pts[3][1] + 22.0],
            [spine_pts[n_pts - 2][0] + 25.0, spine_pts[n_pts - 2][1] - 20.0],
        ]
        .iter()
        .enumerate()
        {
            data.buildings.push(BuildingFootprint {
                id: 20_000 + i as i64,
                polygon: vec![
                    [bx - 7.0, bz - 5.0],
                    [bx + 7.0, bz - 5.0],
                    [bx + 7.0, bz + 5.0],
                    [bx - 7.0, bz + 5.0],
                    [bx - 7.0, bz - 5.0],
                ],
                height_m: 6.5,
                levels: Some(2),
                kind: "cabin".to_string(),
                name: None,
                amenity_or_shop: None,
                roof_shape: None,
                building_colour: None,
                roof_colour: None,
                building_material: None,
            });
        }

        // Land cover zones: forest, rock cliff, grass meadow, stream
        let half = span * 0.6;
        let forest_poly = vec![
            [-half, -half],
            [0.0, -half],
            [0.0, half],
            [-half, half],
            [-half, -half],
        ];
        data.forest_zones.push(forest_poly.clone());
        data.land_cover.push(LandCoverZone {
            id: 30_001,
            polygon: forest_poly,
            kind: LandCoverKind::Forest,
            name: Some("Pinar de la Sierra".into()),
        });
        // Mountain river flowing under the ravine bridge (spine_pts[17])
        let bx = spine_pts[17][0];
        let bz = spine_pts[17][1];
        data.waterways.push(OsmWaterway {
            id: 35_001,
            name: Some("Río del Barranco".into()),
            kind: "river".to_string(),
            width_m: 12.0,
            dry: false,
            points: vec![
                [bx - 220.0, bz + 260.0],
                [bx - 60.0, bz + 80.0],
                [bx, bz],
                [bx + 70.0, bz - 90.0],
                [bx + 240.0, bz - 250.0],
            ],
        });
        data.land_cover.push(LandCoverZone {
            id: 30_002,
            polygon: vec![
                [0.0, -half],
                [half, -half],
                [half, 0.0],
                [0.0, 0.0],
                [0.0, -half],
            ],
            kind: LandCoverKind::Rock,
            name: Some("Roquedo Norte".into()),
        });
        data.land_cover.push(LandCoverZone {
            id: 30_003,
            polygon: vec![
                [0.0, 0.0],
                [half, 0.0],
                [half, half],
                [0.0, half],
                [0.0, 0.0],
            ],
            kind: LandCoverKind::Grass,
            name: Some("Pradera Alta".into()),
        });

        // Street lights & traffic signs along the pass
        for (i, idx) in [2usize, 14, 21, 33, 39, 46].iter().enumerate() {
            let p = spine_pts[*idx];
            data.street_lights.push(StreetLight {
                id: 40_000 + i as i64,
                x: p[0] + 5.5,
                z: p[1] + 5.5,
                height_m: 8.5,
                kind: Some("led".into()),
            });
            data.traffic_signs.push(TrafficSign {
                id: 50_000 + i as i64,
                x: p[0] - 5.0,
                z: p[1] - 4.0,
                kind: if i % 2 == 0 {
                    "ES:P14a".to_string()
                } else {
                    "ES:R301".to_string()
                },
                text: Some("50".to_string()),
            });
        }

        // Summit parking lot
        let end = spine_pts[n_pts - 1];
        data.parking_lots.push(ParkingLot {
            id: 60_001,
            polygon: vec![
                [end[0] + 10.0, end[1] - 12.0],
                [end[0] + 34.0, end[1] - 12.0],
                [end[0] + 34.0, end[1] + 8.0],
                [end[0] + 10.0, end[1] + 8.0],
                [end[0] + 10.0, end[1] - 12.0],
            ],
            capacity: Some(24),
            surface_type: SurfaceType::Asphalt,
            name: Some("Mirador del Puerto".into()),
        });

        // Elevation grid covering [-half, +half] at 20m resolution
        let cell = 20.0;
        let dim = ((2.0 * half) / cell).ceil() as usize + 1;
        let dem = ElevationGrid::from_fn(dim, dim, -half, -half, cell, cell, |x, z| {
            let climb = 1100.0 + (x - z) * 0.085;
            let ridge = ((x / 180.0).sin() * (z / 210.0).cos()) * 42.0;
            // Ravine trough under the bridge around spine_pts[17]
            let bx = spine_pts[17][0];
            let bz = spine_pts[17][1];
            let d_ravine = ((x - bx).squared() + (z - bz).squared()).sqrt();
            let ravine = -22.0 * (-d_ravine * d_ravine / (70.0 * 70.0)).exp();
            (climb + ridge + ravine) as f32
        })?;

        Ok((data, dem))
    }

    /// Generates a deterministic closed-loop urban street circuit `(OsmData, ElevationGrid)`
    /// with 4 connected perimeter streets, interior buildings, lights, and paddock parking.
    pub fn generate_street_circuit(
        origin_lat: f64,
        origin_lon: f64,
        radius_m: f64,
    ) -> Result<(OsmData, ElevationGrid)> {
        let proj = LocalProjection::new(origin_lat, origin_lon)?;
        let r = radius_m.clamp(200.0, 3_000.0);
        let mut data = OsmData::empty(origin_lat, origin_lon);
        // 16 loop points around a rounded technical street circuit
        let n_loop = 16_usize;
        let mut loop_ids = Vec::with_capacity(n_loop);
        let mut loop_pts = Vec::with_capacity(n_loop);
        for (i, id) in (1_i64..).take(n_loop).enumerate() {
            let theta = (i as f64 / n_loop as f64) * std::f64::consts::TAU;
            let rad_mod = r * (1.0 + 0.18 * (2.0 * theta).cos() - 0.08 * (3.0 * theta).sin());
            let x = rad_mod * theta.cos();
            let z = rad_mod * theta.sin();
            let (lat, lon) = proj.unproject(x, z);
            data.nodes.insert(
                id,
                OsmNode {
                    id,
                    lat,
                    lon,
                    x,
                    z,
                    tags: HashMap::new(),
                },
            );
            loop_ids.push(id);
            loop_pts.push([x, z]);
        }

        // Split loop into 4 named street segments (each sharing endpoints cleanly)
        let street_names = [
            "Avenida de la Meta",
            "Paseo del Parque",
            "Calle del Circuito",
            "Bulevar del Puerto",
        ];
        for (seg, street_name) in street_names.iter().enumerate() {
            let start = seg * 4;
            let mut ids = Vec::new();
            let mut coords = Vec::new();
            for step in 0..=4 {
                let idx = (start + step) % n_loop;
                ids.push(loop_ids[idx]);
                coords.push(loop_pts[idx]);
            }
            let mut tags = HashMap::new();
            tags.insert("highway".into(), "primary".into());
            tags.insert("name".into(), (*street_name).into());
            tags.insert("oneway".into(), "yes".into());
            data.ways.push(RoadWay {
                id: 100 + seg as i64,
                node_ids: ids,
                coords,
                highway: HighwayKind::Primary,
                lanes: Some(3),
                width_m: Some(10.5),
                oneway: true,
                bridge: false,
                bridge_structure: BridgeStructure::Unspecified,
                layer: 0,
                tunnel: false,
                surface_type: SurfaceType::Asphalt,
                name: Some((*street_name).into()),
                maxspeed_kmh: Some(80),
                tags,
            });
        }

        // Inner paddock buildings and lights
        for i in 0..6 {
            let angle = (i as f64 / 6.0) * std::f64::consts::TAU;
            let bx = r * 0.45 * angle.cos();
            let bz = r * 0.45 * angle.sin();
            data.buildings.push(BuildingFootprint {
                id: 500 + i as i64,
                polygon: vec![
                    [bx - 15.0, bz - 10.0],
                    [bx + 15.0, bz - 10.0],
                    [bx + 15.0, bz + 10.0],
                    [bx - 15.0, bz + 10.0],
                    [bx - 15.0, bz - 10.0],
                ],
                height_m: 12.0 + (i as f32) * 2.5,
                levels: Some(4 + i as u16),
                kind: "commercial".to_string(),
                name: None,
                amenity_or_shop: None,
                roof_shape: None,
                building_colour: None,
                roof_colour: None,
                building_material: None,
            });
        }

        for (i, p) in loop_pts.iter().enumerate() {
            data.street_lights.push(StreetLight {
                id: 800 + i as i64,
                x: p[0] * 1.04,
                z: p[1] * 1.04,
                height_m: 10.0,
                kind: Some("led".into()),
            });
        }

        data.land_cover.push(LandCoverZone {
            id: 901,
            polygon: vec![
                [-r * 0.35, -r * 0.35],
                [r * 0.35, -r * 0.35],
                [r * 0.35, r * 0.35],
                [-r * 0.35, r * 0.35],
                [-r * 0.35, -r * 0.35],
            ],
            kind: LandCoverKind::Urban,
            name: Some("Paddock".into()),
        });

        data.parking_lots.push(ParkingLot {
            id: 950,
            polygon: vec![
                [-40.0, -25.0],
                [40.0, -25.0],
                [40.0, 25.0],
                [-40.0, 25.0],
                [-40.0, -25.0],
            ],
            capacity: Some(80),
            surface_type: SurfaceType::Asphalt,
            name: Some("Boxes / Paddock".into()),
        });

        let half = r * 1.5;
        let cell = 15.0;
        let dim = ((2.0 * half) / cell).ceil() as usize + 1;
        let dem = ElevationGrid::from_fn(dim, dim, -half, -half, cell, cell, |x, z| {
            (240.0 + (x / 200.0).sin() * 4.5 + (z / 250.0).cos() * 3.0) as f32
        })?;

        Ok((data, dem))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;
    use std::sync::Mutex;

    /// Sleeper that records the requested delays instead of blocking the test thread.
    #[derive(Debug, Default)]
    struct RecordingSleeper {
        delays: Mutex<Vec<Duration>>,
    }

    impl RecordingSleeper {
        fn delays(&self) -> Vec<Duration> {
            self.delays.lock().unwrap().clone()
        }
    }

    impl Sleeper for RecordingSleeper {
        fn sleep(&self, duration: Duration) {
            self.delays.lock().unwrap().push(duration);
        }
    }

    const MIRROR_A: &str = "https://mirror-a.test/api/interpreter";
    const MIRROR_B: &str = "https://mirror-b.test/api/interpreter";

    const MINIMAL_OSM_JSON: &str = r#"{"elements":[
        {"type":"node","id":1,"lat":40.785,"lon":-4.005},
        {"type":"node","id":2,"lat":40.786,"lon":-4.004},
        {"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"secondary"}}
    ]}"#;

    #[test]
    fn a_passage_under_a_house_is_a_street_and_a_tunnel_is_not() {
        let (_, proj) = test_bbox_and_proj();
        let way = |tags: &str| {
            let json = MINIMAL_OSM_JSON.replace(r#""highway":"secondary""#, tags);
            let data = parse_overpass_json(&json, &proj).unwrap();
            (data.ways[0].tunnel, data.ways[0].layer)
        };
        let passage = r#""highway":"residential","tunnel":"building_passage""#;
        assert_eq!(way(passage), (false, 0));
        assert_eq!(way(&format!(r#"{passage},"layer":"-1""#)), (false, 0));
        assert_eq!(way(r#""highway":"residential","tunnel":"yes""#), (true, -1));
        assert_eq!(way(r#""highway":"residential","layer":"-1""#), (false, 0));
        assert_eq!(way(r#""highway":"residential","tunnel":"yes","layer":"-2""#), (true, -2));
    }

    fn test_client(
        endpoints: &[&str],
        mock: &Arc<MockHttpTransport>,
        sleeper: &Arc<RecordingSleeper>,
    ) -> OverpassClient {
        OverpassClient::with_transport(
            endpoints.iter().map(|s| (*s).to_string()).collect(),
            mock.clone(),
            None,
        )
        .with_sleeper(sleeper.clone())
    }

    fn test_bbox_and_proj() -> (BoundingBox, LocalProjection) {
        let bbox = BoundingBox::new(40.78, -4.01, 40.79, -4.00).unwrap();
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        (bbox, proj)
    }

    #[test]
    fn retry_after_header_is_honoured_then_request_succeeds() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response_with_headers(
            MIRROR_A,
            429,
            b"slow down".to_vec(),
            &[("Retry-After", "5")],
        );
        mock.push_response(MIRROR_A, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());

        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);
        let (bbox, proj) = test_bbox_and_proj();

        let outcome = client.fetch_bbox_cached(&bbox, &proj).unwrap();

        assert!(!outcome.cache_hit);
        assert_eq!(outcome.source, MIRROR_A);
        assert_eq!(outcome.data.ways.len(), 1);
        assert_eq!(mock.recorded_urls(), vec![MIRROR_A, MIRROR_A]);
        assert_eq!(sleeper.delays(), vec![Duration::from_secs(5)]);
    }

    #[test]
    fn retry_after_is_capped_at_sixty_seconds() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response_with_headers(
            MIRROR_A,
            503,
            b"busy".to_vec(),
            &[("retry-after", "300")],
        );
        mock.push_response(MIRROR_A, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());

        let sleeper = Arc::new(RecordingSleeper::default());
        // The default budget (20 s) correctly refuses a 60 s wait; this test pins the cap itself.
        let client = test_client(&[MIRROR_A], &mock, &sleeper).with_retry_policy(RetryPolicy {
            max_total_duration: Duration::from_secs(180),
            ..RetryPolicy::default()
        });
        let (bbox, proj) = test_bbox_and_proj();

        client.fetch_bbox_cached(&bbox, &proj).unwrap();

        assert_eq!(sleeper.delays(), vec![Duration::from_secs(60)]);
    }

    #[test]
    fn the_default_budget_holds_a_real_query_and_still_reaches_every_mirror() {
        let policy = RetryPolicy::default();
        // Una caja de nueve kilómetros tarda unos 30 s en el primer servidor público: el intento
        // tiene que dar para eso, y aun así los otros dos conservan una oportunidad.
        assert!(policy.max_time_per_attempt >= Duration::from_secs(35));
        assert!(policy.max_total_duration >= policy.max_time_per_attempt);
        let first = policy.attempt_timeout(policy.max_total_duration, 3);
        assert!(first >= Duration::from_secs(35));
        let second = policy.attempt_timeout(policy.max_total_duration - first, 2);
        let third = policy.attempt_timeout(policy.max_total_duration - first - second, 1);
        assert!(second >= OVERPASS_MIN_ATTEMPT && third >= OVERPASS_MIN_ATTEMPT);
    }

    #[test]
    fn mirror_failing_with_504_is_abandoned_after_three_attempts() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 504, b"gateway timeout".to_vec());
        mock.push_response(MIRROR_B, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());

        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A, MIRROR_B], &mock, &sleeper);
        let (bbox, proj) = test_bbox_and_proj();

        let outcome = client.fetch_bbox_cached(&bbox, &proj).unwrap();

        assert_eq!(outcome.source, MIRROR_B);
        assert_eq!(
            mock.recorded_urls(),
            vec![MIRROR_A, MIRROR_A, MIRROR_A, MIRROR_B]
        );
        let delays = sleeper.delays();
        assert_eq!(delays.len(), 2, "two waits between three attempts: {delays:?}");
        assert!(
            delays[0] >= Duration::from_secs(2) && delays[0] <= Duration::from_millis(2500),
            "first backoff should be ~2s: {delays:?}"
        );
        assert!(
            delays[1] >= Duration::from_secs(4) && delays[1] <= Duration::from_millis(5000),
            "second backoff should be ~4s: {delays:?}"
        );
    }

    #[test]
    fn malformed_query_400_is_not_retried() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 400, b"bad query".to_vec());
        mock.push_response(MIRROR_B, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());

        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A, MIRROR_B], &mock, &sleeper);
        let (bbox, proj) = test_bbox_and_proj();

        let err = client.fetch_bbox_cached(&bbox, &proj).unwrap_err();

        assert_eq!(mock.recorded_urls(), vec![MIRROR_A]);
        assert!(sleeper.delays().is_empty(), "400 must not wait nor retry");
        assert!(err.to_string().contains("400"), "unexpected error: {err}");
    }

    #[test]
    fn time_budget_stops_retries_before_sleeping_past_the_deadline() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response_with_headers(
            MIRROR_A,
            429,
            b"slow down".to_vec(),
            &[("Retry-After", "60")],
        );
        mock.push_response(MIRROR_A, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());

        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper).with_retry_policy(RetryPolicy {
            max_total_duration: Duration::from_secs(30),
            ..RetryPolicy::default()
        });
        let (bbox, proj) = test_bbox_and_proj();

        let err = client.fetch_bbox_cached(&bbox, &proj).unwrap_err();

        assert!(sleeper.delays().is_empty(), "must not wait beyond the budget");
        assert_eq!(mock.recorded_urls(), vec![MIRROR_A]);
        assert!(
            err.to_string().contains("time budget"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn disk_cache_hit_makes_no_http_request() {
        let tmp_dir = tempfile::tempdir().unwrap();
        let cache = OsmDiskCache::new(tmp_dir.path(), None);
        let (bbox, proj) = test_bbox_and_proj();
        let key = OsmDiskCache::cache_key(&bbox, &OverpassClient::build_query(&bbox));
        cache.put(&key, MINIMAL_OSM_JSON).unwrap();

        let mock = Arc::new(MockHttpTransport::new());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client =
            OverpassClient::with_transport(vec![MIRROR_A.to_string()], mock.clone(), Some(cache))
                .with_sleeper(sleeper.clone());

        let outcome = client.fetch_bbox_cached(&bbox, &proj).unwrap();

        assert!(outcome.cache_hit);
        assert_eq!(outcome.data.ways.len(), 1);
        assert!(mock.recorded_urls().is_empty());
        assert!(sleeper.delays().is_empty());
    }

    #[test]
    fn exhausted_error_names_every_mirror_and_its_reason() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 429, b"slow down".to_vec());
        mock.push_error(MIRROR_B, "connection timed out");

        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A, MIRROR_B], &mock, &sleeper);
        let (bbox, proj) = test_bbox_and_proj();

        let message = client
            .fetch_bbox_cached(&bbox, &proj)
            .unwrap_err()
            .to_string();

        assert!(message.contains(MIRROR_A), "missing mirror A: {message}");
        assert!(message.contains("HTTP 429"), "missing reason A: {message}");
        assert!(message.contains(MIRROR_B), "missing mirror B: {message}");
        assert!(
            message.contains("connection timed out"),
            "missing reason B: {message}"
        );
        assert_eq!(
            message.matches(";").count(),
            1,
            "one mirror entry per endpoint: {message}"
        );
        assert!(
            message.contains("regions download"),
            "a failed fetch has to say what the user can do instead: {message}"
        );
    }

    // ------------------------------------------------------------- a box no mirror answers at once

    /// A box of about 5 km a side: big enough for the tiled fallback to have something to cut.
    fn big_bbox_and_proj() -> (BoundingBox, LocalProjection) {
        let bbox = BoundingBox::new(40.70, -4.10, 40.75, -4.05).unwrap();
        let proj = LocalProjection::new(40.725, -4.075).unwrap();
        (bbox, proj)
    }

    /// The payload a mirror answers when the query ran out of time on it: a remark and a fragment.
    fn half_an_answer() -> Vec<u8> {
        br#"{"version":0.6,"remark":"runtime error: Query timed out in \"query\" at line 3",
             "elements":[{"type":"node","id":1,"lat":40.70,"lon":-4.10}]}"#
            .to_vec()
    }

    fn osm_payload(elements: &[&str]) -> Vec<u8> {
        format!(r#"{{"version":0.6,"elements":[{}]}}"#, elements.join(",")).into_bytes()
    }

    fn way_json(id: i64, nodes: &[i64]) -> String {
        format!(r#"{{"type":"way","id":{id},"nodes":{nodes:?},"tags":{{"highway":"secondary"}}}}"#)
    }

    /// One node per corner of a box and one in its middle, so each quarter carries its own.
    fn scattered_nodes(bbox: &BoundingBox) -> Vec<String> {
        let (mid_lat, mid_lon) = (0.5 * (bbox.min_lat + bbox.max_lat), 0.5 * (bbox.min_lon + bbox.max_lon));
        [
            (bbox.min_lat, bbox.min_lon),
            (bbox.min_lat, bbox.max_lon),
            (bbox.max_lat, bbox.min_lon),
            (bbox.max_lat, bbox.max_lon),
            (mid_lat, mid_lon),
        ]
        .iter()
        .enumerate()
        .map(|(index, (lat, lon))| {
            format!(r#"{{"type":"node","id":{},"lat":{lat},"lon":{lon}}}"#, index + 1)
        })
        .collect()
    }

    #[test]
    fn a_box_a_mirror_will_not_answer_at_once_is_fetched_in_tiles_and_merged() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 200, half_an_answer());
        mock.push_response(MIRROR_A, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);
        let (bbox, proj) = big_bbox_and_proj();

        let outcome = client
            .fetch_bbox_cached(&bbox, &proj)
            .expect("the tiles answer what the whole box did not");

        let tiles = outcome.tiles.expect("a tiled fetch reports its tiles");
        assert_eq!(tiles.total, 4, "the box is cut in quarters");
        assert_eq!(tiles.cached, 0);
        assert_eq!(outcome.data.ways.len(), 1, "the tile payload is the answer");
        assert_eq!(
            mock.recorded_requests().len(),
            5,
            "the whole box first, then its four quarters"
        );
        assert_eq!(outcome.source, "tiles:4");
    }

    #[test]
    fn each_tile_asks_for_its_own_quarter_of_the_box() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 200, half_an_answer());
        mock.push_response(MIRROR_A, 200, MINIMAL_OSM_JSON.as_bytes().to_vec());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);
        let (bbox, proj) = big_bbox_and_proj();

        client.fetch_bbox_cached(&bbox, &proj).unwrap();

        let boxes: Vec<String> = mock
            .recorded_requests()
            .iter()
            .filter_map(|request| {
                let body = String::from_utf8(request.body.clone()?).ok()?;
                Some(body)
            })
            .map(|body| urlencoding::decode(&body).unwrap_or_default().to_string())
            .collect();
        assert_eq!(boxes.len(), 5);
        let whole = &boxes[0];
        let quarters = &boxes[1..];
        assert!(
            whole.contains("[bbox:40.700000,-4.100000,40.750000,-4.050000]"),
            "the first request is the whole box: {whole}"
        );
        for quarter in quarters {
            assert!(
                quarter.contains("[bbox:"),
                "every tile carries its own box: {quarter}"
            );
            assert_ne!(quarter, whole, "a tile is not the whole box again");
        }
        let mut distinct: Vec<&String> = quarters.iter().collect();
        distinct.sort();
        distinct.dedup();
        assert_eq!(distinct.len(), 4, "four different quarters: {quarters:?}");
    }

    #[test]
    fn a_quarter_is_cut_again_when_the_mirror_refuses_it_too() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 200, half_an_answer());
        // Every quarter is refused, and so is every sixteenth: the cut stops at the deepest one.
        mock.push_response(MIRROR_A, 504, b"gateway timeout".to_vec());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);
        let (bbox, proj) = big_bbox_and_proj();

        let error = client.fetch_bbox_cached(&bbox, &proj).unwrap_err().to_string();

        assert_eq!(
            mock.recorded_requests().len(),
            1 + 4 * 3 + 16 * 3,
            "the whole box, four quarters and their sixteen sixteenths, three attempts each"
        );
        assert_eq!(
            error.matches("tile ").count(),
            16,
            "the failure names the finest tiles it asked for: {error}"
        );
    }

    #[test]
    fn a_tiled_fetch_gives_the_same_osm_data_as_the_whole_box_in_one_query() {
        let (bbox, proj) = big_bbox_and_proj();
        let nodes = scattered_nodes(&bbox);
        // A way that crosses the middle of the box, so both halves of it carry it, and a building.
        let crossing = way_json(900, &[1, 4, 2]);
        let building = r#"{"type":"way","id":901,"nodes":[5,1,2,5],"tags":{"building":"house"}}"#;

        // The whole box in one query: every element once, in the order the parser reads them.
        let whole_mock = Arc::new(MockHttpTransport::new());
        let mut whole_elements: Vec<&str> = nodes.iter().map(String::as_str).collect();
        whole_elements.push(&crossing);
        whole_elements.push(building);
        whole_mock.push_response(MIRROR_A, 200, osm_payload(&whole_elements));
        let sleeper = Arc::new(RecordingSleeper::default());
        let whole = test_client(&[MIRROR_A], &whole_mock, &sleeper)
            .fetch_bbox_cached(&bbox, &proj)
            .unwrap();
        assert!(whole.tiles.is_none(), "one query, one payload");

        // The same box cut in quarters: each tile carries the nodes inside it, and the crossing
        // way is carried by the two tiles it runs through.
        let corners = quadrants(&bbox);
        let tile_mock = Arc::new(MockHttpTransport::new());
        tile_mock.push_response(MIRROR_A, 200, half_an_answer());
        let per_tile: [&[&str]; 4] = [
            &[nodes[0].as_str(), nodes[4].as_str(), &crossing],
            &[nodes[1].as_str(), nodes[4].as_str(), &crossing],
            &[nodes[2].as_str(), nodes[4].as_str(), &crossing, building],
            &[nodes[3].as_str(), nodes[4].as_str(), &crossing],
        ];
        assert_eq!(corners.len(), 4);
        for elements in per_tile {
            tile_mock.push_response(MIRROR_A, 200, osm_payload(elements));
        }
        let tiled = test_client(&[MIRROR_A], &tile_mock, &sleeper)
            .fetch_bbox_cached(&bbox, &proj)
            .unwrap();

        let ways = |data: &OsmData| -> Vec<(i64, Vec<i64>)> {
            data.ways
                .iter()
                .map(|way| (way.id, way.node_ids.clone()))
                .collect()
        };
        assert_eq!(
            ways(&tiled.data),
            ways(&whole.data),
            "the tiles must give the same roads, node for node and in the same order"
        );
        assert_eq!(
            tiled
                .data
                .buildings
                .iter()
                .map(|building| building.id)
                .collect::<Vec<_>>(),
            whole
                .data
                .buildings
                .iter()
                .map(|building| building.id)
                .collect::<Vec<_>>()
        );
        assert_eq!(tiled.data.nodes.len(), whole.data.nodes.len());
        assert_eq!(
            tiled.data.ways[0].id, 900,
            "one way, not one per tile that carried it"
        );
    }

    #[test]
    fn a_tile_that_failed_is_read_from_disk_when_the_fetch_is_retried() {
        let dir = tempfile::tempdir().unwrap();
        let (bbox, proj) = big_bbox_and_proj();
        let sleeper = Arc::new(RecordingSleeper::default());
        let tile_payload = MINIMAL_OSM_JSON.as_bytes().to_vec();

        let first = Arc::new(MockHttpTransport::new());
        first.push_response(MIRROR_A, 200, half_an_answer());
        first.push_response(MIRROR_A, 200, tile_payload.clone());
        first.push_response(MIRROR_A, 200, tile_payload.clone());
        // From the third quarter on the mirror only says that it gave up.
        first.push_response(MIRROR_A, 504, b"gateway timeout".to_vec());
        let failing = OverpassClient::with_transport(
            vec![MIRROR_A.to_string()],
            first.clone(),
            Some(OsmDiskCache::new(dir.path(), None)),
        )
        .with_sleeper(sleeper.clone());
        let error = failing.fetch_bbox_cached(&bbox, &proj).unwrap_err();
        assert_eq!(
            error.to_string().matches("tile ").count(),
            8,
            "the two quarters that never answered were cut again, and so were their pieces: \
             {error}"
        );

        let second = Arc::new(MockHttpTransport::new());
        second.push_response(MIRROR_A, 200, half_an_answer());
        second.push_response(MIRROR_A, 200, tile_payload.clone());
        second.push_response(MIRROR_A, 200, tile_payload);
        let resumed = OverpassClient::with_transport(
            vec![MIRROR_A.to_string()],
            second.clone(),
            Some(OsmDiskCache::new(dir.path(), None)),
        )
        .with_sleeper(sleeper.clone());
        let outcome = resumed.fetch_bbox_cached(&bbox, &proj).unwrap();

        let tiles = outcome.tiles.expect("a tiled fetch reports its tiles");
        assert_eq!(tiles.total, 4);
        assert_eq!(tiles.cached, 2, "the two tiles that did answer are on disk");
        assert_eq!(
            second.recorded_requests().len(),
            3,
            "the whole box and the two tiles the first run never got"
        );
    }

    #[test]
    fn the_merged_payload_is_left_under_the_whole_box_for_the_next_build() {
        let dir = tempfile::tempdir().unwrap();
        let (bbox, proj) = big_bbox_and_proj();
        let sleeper = Arc::new(RecordingSleeper::default());
        let tile_payload = MINIMAL_OSM_JSON.as_bytes().to_vec();

        let first = Arc::new(MockHttpTransport::new());
        first.push_response(MIRROR_A, 200, half_an_answer());
        for _ in 0..4 {
            first.push_response(MIRROR_A, 200, tile_payload.clone());
        }
        let client = |mock: Arc<MockHttpTransport>| {
            OverpassClient::with_transport(
                vec![MIRROR_A.to_string()],
                mock,
                Some(OsmDiskCache::new(dir.path(), None)),
            )
            .with_sleeper(sleeper.clone())
        };
        let outcome = client(first).fetch_bbox_cached(&bbox, &proj).unwrap();
        assert_eq!(outcome.tiles.unwrap().cached, 0);

        // The merged payload was stored under the whole box: the next build asks nobody at all.
        let second = Arc::new(MockHttpTransport::new());
        let again = client(second.clone()).fetch_bbox_cached(&bbox, &proj).unwrap();
        assert!(again.cache_hit);
        assert!(again.source.starts_with("disk-cache:"));
        assert!(second.recorded_urls().is_empty());
    }

    #[test]
    fn a_box_every_mirror_is_too_busy_for_is_not_cut_into_tiles() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(MIRROR_A, 502, b"at capacity".to_vec());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);
        let (bbox, proj) = big_bbox_and_proj();

        let error = client.fetch_bbox_cached(&bbox, &proj).unwrap_err();

        assert!(
            !error.to_string().contains("tile "),
            "a busy server does not get asked sixteen times: {error}"
        );
        assert_eq!(
            mock.recorded_urls().len(),
            3,
            "one mirror, three attempts, and then the truth"
        );
    }

    #[test]
    fn a_road_without_name_falls_back_to_its_ref() {
        let json = r#"{"elements":[
            {"type":"node","id":1,"lat":40.10,"lon":-3.70},
            {"type":"node","id":2,"lat":40.11,"lon":-3.69},
            {"type":"way","id":20,"nodes":[1,2],
             "tags":{"highway":"primary","ref":"R-101"}}
        ]}"#;
        let proj = LocalProjection::new(40.105, -3.695).unwrap();
        let data = parse_overpass_json(json, &proj).unwrap();
        assert_eq!(data.ways.len(), 1);
        assert_eq!(
            data.ways[0].name.as_deref(),
            Some("R-101"),
            "a road with only a ref must be named by it"
        );
    }

    #[test]
    fn overpass_query_and_failover_with_disk_cache() {
        let bbox = BoundingBox::new(40.78, -4.01, 40.79, -4.00).unwrap();
        let query = OverpassClient::build_query(&bbox);
        assert!(query.contains("way[\"highway\"]"));
        assert!(query.contains("way[\"building\"]"));

        let sample_json = r##"{
            "version": 0.6,
            "elements": [
                {"type": "node", "id": 1, "lat": 40.785, "lon": -4.005},
                {"type": "node", "id": 2, "lat": 40.786, "lon": -4.004},
                {"type": "node", "id": 3, "lat": 40.7855, "lon": -4.0045, "tags": {"highway": "street_lamp", "height": "9 m"}},
                {"type": "node", "id": 4, "lat": 40.7856, "lon": -4.0044, "tags": {"traffic_sign": "ES:R301", "maxspeed": "60"}},
                {"type": "way", "id": 10, "nodes": [1, 2], "tags": {"highway": "secondary", "lanes": "2", "surface": "asphalt", "bridge": "yes", "name": "M-601"}},
                {"type": "way", "id": 11, "nodes": [1, 2, 1], "tags": {"building": "house", "building:levels": "3;2", "roof:shape": "hipped", "building:colour": "#c0a080", "roof:colour": "#884422", "building:material": "stone"}},
                {"type": "way", "id": 12, "nodes": [1, 2, 1], "tags": {"landuse": "forest", "name": "Pinar"}}
            ]
        }"##;

        let mock = Arc::new(MockHttpTransport::new());
        // First two mirrors fail, third succeeds!
        mock.push_response(DEFAULT_OVERPASS_ENDPOINTS[0], 429, b"rate limited".to_vec());
        mock.push_error(DEFAULT_OVERPASS_ENDPOINTS[1], "timeout");
        mock.push_response(DEFAULT_OVERPASS_ENDPOINTS[2], 200, sample_json.as_bytes().to_vec());

        let tmp_dir = tempfile::tempdir().unwrap();
        let cache = OsmDiskCache::new(tmp_dir.path(), Some(Duration::from_secs(3600)));
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = OverpassClient::with_transport(
            DEFAULT_OVERPASS_ENDPOINTS.iter().map(|s| s.to_string()).collect(),
            mock.clone(),
            Some(cache),
        )
        .with_sleeper(sleeper.clone());

        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let osm = client.fetch_bbox(&bbox, &proj).unwrap();

        // El primer servidor se reintenta tres veces; el que no contesta (timeout) no: se pasa al
        // siguiente, que sí tiene datos. 3 + 1 + 1 peticiones y dos esperas.
        assert_eq!(mock.recorded_urls().len(), 5);
        assert_eq!(sleeper.delays().len(), 2);
        assert_eq!(osm.ways.len(), 1);
        assert_eq!(osm.ways[0].highway, HighwayKind::Secondary);
        assert!(osm.ways[0].bridge);
        assert_eq!(osm.ways[0].name.as_deref(), Some("M-601"));
        assert_eq!(osm.buildings.len(), 1);
        assert!((osm.buildings[0].height_m - 9.6).abs() < 0.01);
        assert_eq!(osm.buildings[0].roof_shape.as_deref(), Some("hipped"));
        assert_eq!(osm.buildings[0].building_colour.as_deref(), Some("#c0a080"));
        assert_eq!(osm.buildings[0].roof_colour.as_deref(), Some("#884422"));
        assert_eq!(osm.buildings[0].building_material.as_deref(), Some("stone"));
        assert_eq!(osm.land_cover.len(), 1);
        assert_eq!(osm.land_cover[0].kind, LandCoverKind::Forest);
        assert_eq!(osm.street_lights.len(), 1);
        assert_eq!(osm.traffic_signs.len(), 1);

        // Second call hits disk cache without making any HTTP request
        let osm2 = client.fetch_bbox(&bbox, &proj).unwrap();
        assert_eq!(mock.recorded_urls().len(), 5);
        assert_eq!(osm2.ways.len(), 1);
    }

    #[test]
    fn disk_cache_returns_parsed_data_without_any_request() {
        let dir = tempfile::tempdir().unwrap();
        let cache = OsmDiskCache::new(dir.path(), None);
        let (bbox, proj) = test_bbox_and_proj();
        let key = OsmDiskCache::cache_key(&bbox, &OverpassClient::build_query(&bbox));
        cache.put(&key, MINIMAL_OSM_JSON).unwrap();

        let outcome = cache
            .fetch_cached(&bbox, &proj)
            .expect("the cached payload must be usable offline");
        assert!(outcome.cache_hit);
        assert!(outcome.source.starts_with("disk-cache:"));
        assert_eq!(outcome.data.ways.len(), 1);
    }

    #[test]
    fn overpass_query_includes_crossings_and_give_way_nodes() {
        let (bbox, _proj) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        assert!(query.contains("node[\"highway\"~\"^(street_lamp|traffic_signals|crossing|give_way)$\"]"));
        assert!(query.contains("node[\"traffic_sign\"]"));
    }

    #[test]
    fn the_limits_the_query_declares_decide_how_long_an_attempt_may_take() {
        let (bbox, _proj) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        let limits = QueryLimits::of(&query);
        assert_eq!(
            limits.timeout_secs,
            Some(18),
            "the client must read the deadline it gave the server"
        );
        assert!(
            limits.min_attempt() > Duration::from_secs(18),
            "an attempt that ends before the server's own deadline loses the tile: {}",
            limits.min_attempt().as_secs_f64()
        );
        assert!(
            limits.min_attempt() <= Duration::from_secs(30),
            "but it may not hold the whole budget either"
        );

        let with_maxsize = "[out:json][timeout:25][maxsize:1073741824];node(1);out;";
        let limits = QueryLimits::of(with_maxsize);
        assert_eq!(limits.timeout_secs, Some(25));
        assert_eq!(limits.maxsize_bytes, Some(1_073_741_824));
        assert_eq!(QueryLimits::of("node(1);out;").timeout_secs, None);
    }

    #[test]
    fn overpass_query_asks_for_pedestrian_squares() {
        let (bbox, _proj) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        assert!(
            query.contains("way[\"place\"=\"square\"]"),
            "a plaza must be requested: {query}"
        );
        assert!(
            query.contains("way[\"area:highway\"]"),
            "the area spellings of a paved surface must be requested too: {query}"
        );
        assert!(
            query.contains("relation[\"type\"=\"multipolygon\"][\"amenity\"=\"parking\"]"),
            "a car park drawn as a multipolygon must be requested: {query}"
        );
    }

    /// A square ring of four nodes around a fixed point, plus the nodes OSM would give it.
    fn square_way_json(id: i64, tags: &str) -> String {
        format!(
            r#"{{"type":"way","id":{id},"nodes":[101,102,103,104,101],"tags":{{{tags}}}}}"#
        )
    }

    const SQUARE_NODES: &str = r#"
        {"type":"node","id":101,"lat":40.7850,"lon":-4.0050},
        {"type":"node","id":102,"lat":40.7850,"lon":-4.0040},
        {"type":"node","id":103,"lat":40.7840,"lon":-4.0040},
        {"type":"node","id":104,"lat":40.7840,"lon":-4.0050},
    "#;

    fn parse_squares(ways: &[String]) -> OsmData {
        let (_bbox, proj) = test_bbox_and_proj();
        let json = format!(
            r#"{{"elements":[{SQUARE_NODES}{}]}}"#,
            ways.join(",")
        );
        parse_overpass_json(&json, &proj).expect("the square payload must parse")
    }

    #[test]
    fn a_place_square_is_parsed_as_a_paved_square_and_not_as_a_road() {
        let data = parse_squares(&[square_way_json(
            500,
            r#""place":"square","name":"Plaza","surface":"sett""#,
        )]);
        assert_eq!(data.squares.len(), 1, "the plaza must be kept as a square");
        let square = &data.squares[0];
        assert_eq!(square.id, 500);
        assert_eq!(square.polygon.len(), 5, "the ring keeps its closing node");
        assert_eq!(square.name.as_deref(), Some("Plaza"));
        assert!(data.ways.is_empty(), "a square is not a carriageway");
    }

    #[test]
    fn the_area_spelling_of_a_pedestrian_square_is_parsed_too() {
        let data = parse_squares(&[square_way_json(
            501,
            r#""area:highway":"pedestrian","surface":"cobblestone""#,
        )]);
        assert_eq!(data.squares.len(), 1, "`area:highway=pedestrian` is a plaza");
    }

    #[test]
    fn a_pedestrian_street_is_a_road_and_only_its_area_form_is_a_square() {
        // `highway=pedestrian` with `area=yes` is a closed plaza.
        let data = parse_squares(&[square_way_json(
            502,
            r#""highway":"pedestrian","area":"yes""#,
        )]);
        assert_eq!(data.squares.len(), 1, "the closed area form is a plaza");
        assert!(data.ways.is_empty(), "an area is a surface, not a street");

        // Without `area=yes` the same tags are an ordinary walking street.
        let data = parse_squares(&[square_way_json(503, r#""highway":"pedestrian""#)]);
        assert!(
            data.squares.is_empty(),
            "a walking street is a road, not a plaza to pave"
        );
        assert_eq!(data.ways.len(), 1, "the walking street stays a way");
    }

    #[test]
    fn an_untagged_square_surface_defaults_to_stone_and_a_tagged_one_is_kept() {
        let data = parse_squares(&[square_way_json(504, r#""place":"square""#)]);
        assert_eq!(
            data.squares[0].surface_type,
            SurfaceType::Cobblestone,
            "an untagged plaza is stone, never asphalt"
        );

        let data = parse_squares(&[square_way_json(
            505,
            r#""place":"square","surface":"asphalt""#,
        )]);
        assert_eq!(
            data.squares[0].surface_type,
            SurfaceType::Asphalt,
            "a tagged surface wins over the default"
        );
    }

    // ------------------------------------------------------------ car parks that were being lost

    /// Four-node ring used by the car-park tests, plus the nodes OSM would give it.
    const CAR_PARK_NODES: &str = r#"
        {"type":"node","id":201,"lat":40.7850,"lon":-4.0050},
        {"type":"node","id":202,"lat":40.7850,"lon":-4.0040},
        {"type":"node","id":203,"lat":40.7840,"lon":-4.0040},
        {"type":"node","id":204,"lat":40.7840,"lon":-4.0050},
        {"type":"node","id":301,"lat":40.7850,"lon":-4.0060},
        {"type":"node","id":302,"lat":40.7850,"lon":-4.0045},
    "#;

    fn parse_car_parks(elements: &[String]) -> OsmData {
        let (_bbox, proj) = test_bbox_and_proj();
        let json = format!(
            r#"{{"elements":[{CAR_PARK_NODES}{}]}}"#,
            elements.join(",")
        );
        parse_overpass_json(&json, &proj).expect("the car park payload must parse")
    }

    /// A closed car-park ring with `tags`.
    fn car_park_way_json(id: i64, tags: &str) -> String {
        format!(
            r#"{{"type":"way","id":{id},"nodes":[201,202,203,204,201],"tags":{{{tags}}}}}"#
        )
    }

    #[test]
    fn a_car_park_tagged_as_a_service_way_is_still_a_car_park() {
        // `highway=service` + `amenity=parking` is how a parking aisle is usually drawn. The road
        // branch used to take it first and the mapped tarmac vanished.
        let data = parse_car_parks(&[car_park_way_json(
            600,
            r#""amenity":"parking","highway":"service""#,
        )]);
        assert_eq!(data.parking_lots.len(), 1, "the ring must be a car park");
        assert!(
            data.ways.is_empty(),
            "and it must not also be a 6 m wide service way: {:?}",
            data.ways.iter().map(|w| w.id).collect::<Vec<_>>()
        );
    }

    #[test]
    fn an_amenity_value_with_odd_case_or_spaces_is_still_a_car_park() {
        // OSM is written by hand: `amenity=Parking` and `amenity= parking ` are the same ring.
        for tags in [r#""amenity":"Parking""#, r#""amenity":" parking ""#] {
            let data = parse_car_parks(&[car_park_way_json(601, tags)]);
            assert_eq!(data.parking_lots.len(), 1, "`{tags}` must be a car park");
        }
    }

    #[test]
    fn a_single_mapped_bay_is_not_a_car_park_and_an_open_ring_is_not_an_area() {
        let data = parse_car_parks(&[car_park_way_json(602, r#""amenity":"parking_space""#)]);
        assert!(
            data.parking_lots.is_empty(),
            "`amenity=parking_space` is one bay, not a lot to pave"
        );

        let open = r#"{"type":"way","id":603,"nodes":[201,202,203],"tags":{"amenity":"parking"}}"#;
        let data = parse_car_parks(&[open.to_string()]);
        assert!(
            data.parking_lots.is_empty(),
            "an open line has no ring to pave"
        );
    }

    #[test]
    fn a_car_park_drawn_as_a_multipolygon_is_stitched_into_one_ring() {
        // A big lot is often a relation whose outer members are the pieces of its outline; each
        // piece alone is an open way and used to be dropped.
        let data = parse_car_parks(&[
            r#"{"type":"way","id":604,"nodes":[201,202,301],"tags":{}}"#.to_string(),
            r#"{"type":"way","id":605,"nodes":[301,203,204,201],"tags":{}}"#.to_string(),
            r#"{"type":"relation","id":700,"members":[
                {"type":"way","ref":604,"role":"outer"},
                {"type":"way","ref":605,"role":"outer"}
            ],"tags":{"type":"multipolygon","amenity":"parking","name":"Aparcamiento"}}"#
                .to_string(),
        ]);
        assert_eq!(
            data.parking_lots.len(),
            1,
            "the relation is one car park, not two open lines"
        );
        let lot = &data.parking_lots[0];
        assert_eq!(lot.id, 700, "the mesh takes the relation id");
        assert_eq!(lot.name.as_deref(), Some("Aparcamiento"));
        assert_eq!(
            lot.polygon.first(),
            lot.polygon.last(),
            "the stitched ring closes on itself"
        );
        assert!(lot.polygon.len() >= 5, "the ring keeps every piece: {lot:?}");
    }

    #[test]
    fn a_multipolygon_square_with_an_inner_ring_paves_its_outer_outline() {
        let data = parse_car_parks(&[
            r#"{"type":"way","id":606,"nodes":[201,202,203,204,201],"tags":{}}"#.to_string(),
            r#"{"type":"relation","id":701,"members":[
                {"type":"way","ref":606,"role":"outer"}
            ],"tags":{"type":"multipolygon","place":"square"}}"#
                .to_string(),
        ]);
        assert_eq!(data.squares.len(), 1, "the plaza comes from the relation");
        assert_eq!(data.squares[0].id, 701);
    }

    #[test]
    fn a_paved_outline_from_area_highway_is_read_as_a_surface_and_not_as_a_footway() {
        // `area:highway` draws the tarmac between the kerbs as a ring. Read as a street it became
        // a footway running round the outline; it is the surface itself.
        for value in ["service", "residential", "footway", "yes", "pedestrian"] {
            let data = parse_car_parks(&[car_park_way_json(
                607,
                &format!(r#""area:highway":"{value}""#),
            )]);
            if value == "pedestrian" {
                assert_eq!(data.squares.len(), 1, "`area:highway=pedestrian` is a plaza");
                continue;
            }
            assert_eq!(
                data.paved_outlines.len(),
                1,
                "`area:highway={value}` is a paved outline"
            );
            assert_eq!(data.paved_outlines[0].kind, value);
            assert!(
                data.ways.is_empty(),
                "`area:highway={value}` must not also become a footway: {:?}",
                data.ways.iter().map(|w| w.id).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn a_square_mapped_with_its_outline_drawn_as_a_footway_keeps_only_the_surface() {
        // A plaza is often also traced with a `highway=footway` ring round its border. That ring
        // is the same outline, and paving it again as a footway puts a kerbed path over the square.
        let data = parse_car_parks(&[
            car_park_way_json(608, r#""place":"square","name":"Plaza""#),
            r#"{"type":"way","id":609,"nodes":[201,202,203,204,201],
                "tags":{"highway":"footway","footway":"sidewalk"}}"#
                .to_string(),
        ]);
        assert_eq!(data.squares.len(), 1, "the plaza is kept");
        assert!(
            data.ways.is_empty(),
            "the ring of the square must be the square, not a footway: {:?}",
            data.ways.iter().map(|w| w.id).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_footway_walking_a_street_is_still_a_path_and_not_the_streets_outline() {
        // The dedup must only fire on a ring that is an area of its own. A footway that follows
        // the carriageway, or that closes round a park, still has to be built as a path.
        let data = parse_car_parks(&[
            r#"{"type":"way","id":612,"nodes":[201,202,203],"tags":{"highway":"footway"}}"#
                .to_string(),
        ]);
        assert_eq!(data.ways.len(), 1, "an open footway stays a path");
        assert_eq!(data.ways[0].id, 612);
    }

    #[test]
    fn a_car_park_ring_also_tagged_as_a_service_area_stays_a_car_park() {
        // `amenity=parking` wins over the `area:highway=service` spelling of the same tarmac: it
        // is a lot to park in, and the bay lines and the parking look belong to it.
        let data = parse_car_parks(&[car_park_way_json(
            613,
            r#""amenity":"parking","area:highway":"service""#,
        )]);
        assert_eq!(data.parking_lots.len(), 1, "it is a car park");
        assert!(
            data.paved_outlines.is_empty(),
            "and not a second street outline on the same ring"
        );
    }

    #[test]
    fn a_walking_outline_is_paved_in_stone_and_a_road_outline_in_asphalt() {
        let data = parse_car_parks(&[car_park_way_json(614, r#""area:highway":"footway""#)]);
        assert_eq!(
            data.paved_outlines[0].surface_type,
            SurfaceType::Cobblestone,
            "a footway outline is a slabbed walking surface"
        );
        let data = parse_car_parks(&[car_park_way_json(615, r#""area:highway":"service""#)]);
        assert_eq!(
            data.paved_outlines[0].surface_type,
            SurfaceType::Asphalt,
            "a service outline is the tarmac of the aisle"
        );
    }

    #[test]
    fn a_car_park_that_shares_the_streets_nodes_is_read_as_a_car_park() {
        // Node-sharing is how OSM says the two touch: the lot's front edge is the street itself.
        let data = parse_car_parks(&[
            r#"{"type":"way","id":610,"nodes":[301,302],"tags":{"highway":"residential"}}"#
                .to_string(),
            r#"{"type":"way","id":611,"nodes":[301,302,203,204,301],
                "tags":{"amenity":"parking"}}"#
                .to_string(),
        ]);
        assert_eq!(data.parking_lots.len(), 1, "the shared front edge is fine");
        assert_eq!(data.ways.len(), 1, "the street stays a street");
        assert_eq!(data.ways[0].id, 610);
    }

    #[test]
    fn synthetic_generators_produce_valid_connected_scenes() {
        let (rally_osm, rally_dem) =
            SyntheticOsmGenerator::generate_mountain_pass(40.7885, -4.0038, 1600.0).unwrap();
        assert!(rally_osm.ways.len() >= 8);
        assert!(rally_osm.ways.iter().any(|w| w.bridge));
        assert!(rally_osm.ways.iter().any(|w| w.tunnel));
        assert!(rally_osm.ways.iter().any(|w| w.highway == HighwayKind::Track));
        assert!(!rally_osm.buildings.is_empty());
        assert!(!rally_osm.land_cover.is_empty());
        assert!(!rally_osm.parking_lots.is_empty());
        let (min_e, max_e) = rally_dem.min_max();
        assert!(max_e > min_e + 40.0);

        let (circ_osm, _circ_dem) =
            SyntheticOsmGenerator::generate_street_circuit(40.4168, -3.7038, 450.0).unwrap();
        assert_eq!(circ_osm.ways.len(), 4);
        assert!(circ_osm.ways.iter().all(|w| w.oneway));
    }

    #[test]
    fn overpass_query_asks_for_single_trees_and_tree_rows() {
        let (bbox, _proj) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        assert!(
            query.contains("node[\"natural\"=\"tree\"]"),
            "single trees must be requested: {query}"
        );
        assert!(
            query.contains("way[\"natural\"]"),
            "tree rows arrive through the natural way filter: {query}"
        );
        assert!(
            crate::providers::regions::node_is_interesting(&HashMap::from([(
                "natural".to_string(),
                "tree".to_string()
            )])),
            "the region chunking filter must keep the nodes the query fetches"
        );
    }

    #[test]
    fn overpass_query_asks_for_places_and_the_chunk_filter_keeps_them() {
        let (bbox, _proj) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        assert!(
            query.contains("node[\"place\"]"),
            "place nodes name the card's city and the suggested name: {query}"
        );
        assert!(
            crate::providers::regions::node_is_interesting(&HashMap::from([(
                "place".to_string(),
                "village".to_string()
            )])),
            "the region chunking filter must keep the places the query fetches"
        );
    }

    #[test]
    fn parses_single_trees_and_tree_rows_apart_from_forest_polygons() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let json = r#"{
            "version": 0.6,
            "elements": [
                {"type": "node", "id": 1, "lat": 40.7850, "lon": -4.0050},
                {"type": "node", "id": 2, "lat": 40.7854, "lon": -4.0040},
                {"type": "node", "id": 3, "lat": 40.7858, "lon": -4.0030},
                {"type": "node", "id": 4, "lat": 40.7862, "lon": -4.0020},
                {"type": "node", "id": 5, "lat": 40.7865, "lon": -4.0055, "tags": {"natural": "tree", "height": "9"}},
                {"type": "way", "id": 10, "nodes": [1, 2, 3, 4], "tags": {"natural": "tree_row", "name": "Alameda"}},
                {"type": "way", "id": 11, "nodes": [1, 2, 3, 1], "tags": {"landuse": "forest"}}
            ]
        }"#;

        let osm = parse_overpass_json(json, &proj).expect("parse");

        assert_eq!(osm.trees.len(), 1, "one mapped single tree");
        let [tx, tz] = proj.project(40.7865, -4.0055);
        assert!((osm.trees[0].x - tx).abs() < 1e-6);
        assert!((osm.trees[0].z - tz).abs() < 1e-6);

        assert_eq!(osm.tree_rows.len(), 1, "one mapped tree row");
        assert_eq!(osm.tree_rows[0].points.len(), 4);

        assert_eq!(
            osm.land_cover.len(),
            1,
            "the forest polygon is land cover; the row is not"
        );
        assert_eq!(osm.land_cover[0].kind, LandCoverKind::Forest);
    }

    #[test]
    fn parses_residential_land_use_as_the_built_up_area() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let json = r#"{
            "version": 0.6,
            "elements": [
                {"type": "node", "id": 1, "lat": 40.7850, "lon": -4.0050},
                {"type": "node", "id": 2, "lat": 40.7850, "lon": -4.0030},
                {"type": "node", "id": 3, "lat": 40.7860, "lon": -4.0030},
                {"type": "node", "id": 4, "lat": 40.7860, "lon": -4.0050},
                {"type": "way", "id": 10, "nodes": [1, 2, 3, 1], "tags": {"landuse": "residential"}},
                {"type": "way", "id": 11, "nodes": [1, 2, 3, 1], "tags": {"landuse": "industrial"}}
            ]
        }"#;

        let osm = parse_overpass_json(json, &proj).expect("parse");

        assert_eq!(
            osm.urban_areas.len(),
            1,
            "only landuse=residential is a village; an industrial estate is not"
        );
        assert_eq!(osm.urban_areas[0].len(), 4);
        let [x, z] = proj.project(40.7850, -4.0050);
        assert!((osm.urban_areas[0][0][0] - x).abs() < 1e-6);
        assert!((osm.urban_areas[0][0][1] - z).abs() < 1e-6);
    }

    #[test]
    fn tiled_filter_keeps_trees_inside_the_cell_only() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let json = r#"{
            "version": 0.6,
            "elements": [
                {"type": "node", "id": 1, "lat": 40.7850, "lon": -4.0050, "tags": {"natural": "tree"}},
                {"type": "node", "id": 2, "lat": 40.7890, "lon": -4.0010, "tags": {"natural": "tree"}},
                {"type": "node", "id": 3, "lat": 40.7800, "lon": -4.0100},
                {"type": "node", "id": 4, "lat": 40.7805, "lon": -4.0095},
                {"type": "way", "id": 10, "nodes": [3, 4], "tags": {"natural": "tree_row"}}
            ]
        }"#;
        let osm = parse_overpass_json(json, &proj).expect("parse");
        assert_eq!(osm.trees.len(), 2);

        let [x0, z0] = proj.project(40.7890, -4.0010);
        let cell = osm.filter_local_bounds([x0 - 30.0, z0 - 30.0, x0 + 30.0, z0 + 30.0]);
        assert_eq!(cell.trees.len(), 1, "only the tree inside the cell stays");
        assert_eq!(
            cell.tree_rows.len(),
            0,
            "a row a kilometre away must not leak into the cell"
        );
    }

    #[test]
    fn farmyard_without_wall_emits_a_closed_wall_while_walled_farmyard_does_not_duplicate() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let json = r#"{
            "version": 0.6,
            "elements": [
                {"type": "node", "id": 1, "lat": 40.7850, "lon": -4.0050},
                {"type": "node", "id": 2, "lat": 40.7850, "lon": -4.0044},
                {"type": "node", "id": 3, "lat": 40.7854, "lon": -4.0044},
                {"type": "node", "id": 4, "lat": 40.7854, "lon": -4.0050},
                {"type": "node", "id": 5, "lat": 40.7860, "lon": -4.0050},
                {"type": "node", "id": 6, "lat": 40.7860, "lon": -4.0044},
                {"type": "node", "id": 7, "lat": 40.7864, "lon": -4.0044},
                {"type": "node", "id": 8, "lat": 40.7864, "lon": -4.0050},
                {"type": "way", "id": 100, "nodes": [1, 2, 3, 4, 1], "tags": {"landuse": "farmyard"}},
                {"type": "way", "id": 101, "nodes": [5, 6, 7, 8, 5], "tags": {"landuse": "farmyard"}},
                {"type": "way", "id": 102, "nodes": [5, 6, 7, 8, 5], "tags": {"barrier": "wall", "material": "stone"}}
            ]
        }"#;

        let osm = parse_overpass_json(json, &proj).unwrap();
        assert_eq!(osm.walls.len(), 2, "unwalled farmyard + explicit barrier=wall, no duplicate");
        let explicit = osm.walls.iter().find(|w| !w.from_farmyard).unwrap();
        assert_eq!(explicit.id, 102);
        assert_eq!(explicit.material.as_deref(), Some("stone"));
        let inferred = osm.walls.iter().find(|w| w.from_farmyard).unwrap();
        assert_eq!(inferred.id, 100);
        assert!(inferred.closed);
    }

    /// The country of a point is the `admin_level=2` boundary that holds it, read in the English
    /// name the game groups tracks by, from a query that carries tags and no geometry.
    #[test]
    fn the_country_of_a_point_is_the_level_two_boundary_that_holds_it() {
        let payload = r#"{"elements":[
            {"type":"area","id":3600000001,"tags":{"boundary":"administrative","admin_level":"6","name":"Distrito"}},
            {"type":"area","id":3600000002,"tags":{"boundary":"administrative","admin_level":"2","name":"Pays Exemple","name:en":"Exampleland","ISO3166-1":"EX"}}
        ]}"#;
        let country = parse_is_in_country(payload).unwrap().expect("a country");
        assert_eq!(country.label(), Some("Exampleland"));
        assert_eq!(country.iso_code.as_deref(), Some("EX"));

        let query = build_country_query(47.658906, 13.07542);
        assert!(query.contains("is_in(47.658906,13.075420)"), "{query}");
        assert!(
            query.contains(r#"["admin_level"="2"]"#),
            "only the country level names the field: {query}"
        );
        assert!(
            query.contains("out tags"),
            "the answer must not carry the outline: {query}"
        );
    }

    /// A point the map knows no country for answers nothing: open sea, or a frontier nobody mapped
    /// as an area. That is `None`, not an empty name and certainly not a guess.
    #[test]
    fn a_point_without_a_level_two_boundary_has_no_country() {
        assert_eq!(parse_is_in_country(r#"{"elements":[]}"#).unwrap(), None);
        let only_regions = r#"{"elements":[
            {"type":"area","id":1,"tags":{"boundary":"administrative","admin_level":"4","name":"Region"}}
        ]}"#;
        assert_eq!(parse_is_in_country(only_regions).unwrap(), None);
        let nameless = r#"{"elements":[
            {"type":"area","id":2,"tags":{"boundary":"administrative","admin_level":"2"}}
        ]}"#;
        assert_eq!(parse_is_in_country(nameless).unwrap(), None);
        assert!(parse_is_in_country("<html>502 Bad Gateway</html>").is_err());
    }

    /// Two level-2 boundaries around one point: the one carrying an ISO code is the country, and
    /// the answer is the same whichever order the payload lists them in.
    #[test]
    fn overlapping_boundaries_resolve_the_same_way_every_time() {
        let claimed = r#"{"type":"area","id":2,"tags":{"boundary":"administrative","admin_level":"2","name":"Zona Reclamada"}}"#;
        let country = r#"{"type":"area","id":3,"tags":{"boundary":"administrative","admin_level":"2","name":"Zona Exemplo","ISO3166-1":"EX"}}"#;
        let forward = format!(r#"{{"elements":[{claimed},{country}]}}"#);
        let backward = format!(r#"{{"elements":[{country},{claimed}]}}"#);
        let a = parse_is_in_country(&forward).unwrap().expect("a country");
        let b = parse_is_in_country(&backward).unwrap().expect("a country");
        assert_eq!(a, b);
        assert_eq!(a.label(), Some("Zona Exemplo"));
    }

    /// The box query asks for the settlements drawn as areas, and asks for their label point only:
    /// the outline of a municipality is megabytes of geometry for the same name.
    #[test]
    fn the_bbox_query_asks_for_settlement_areas_by_their_label_point() {
        let (bbox, _) = test_bbox_and_proj();
        let query = OverpassClient::build_query(&bbox);
        assert!(
            query.contains(r#"way["place"~"^(city|town|village|hamlet|municipality)$"]"#),
            "{query}"
        );
        assert!(
            query.contains(r#"relation["place"~"^(city|town|village|hamlet|municipality)$"]"#),
            "{query}"
        );
        assert!(query.contains("out center qt;"), "{query}");
    }

    /// A settlement that arrives with only its label point becomes a place area at that point; a
    /// plaza in the same payload does not.
    #[test]
    fn a_settlement_drawn_as_an_area_is_read_without_its_outline() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let payload = r#"{"elements":[
            {"type":"way","id":20,"center":{"lat":40.7860,"lon":-4.0040},"tags":{"place":"village","name":"Aldea Exemplo"}},
            {"type":"relation","id":21,"center":{"lat":40.7840,"lon":-4.0060},"tags":{"place":"town","name":"Villa Exemplo"}},
            {"type":"way","id":22,"center":{"lat":40.7850,"lon":-4.0050},"tags":{"place":"square","name":"Plaza"}},
            {"type":"way","id":23,"center":{"lat":40.7870,"lon":-4.0030},"tags":{"place":"village"}}
        ]}"#;
        let data = parse_overpass_json(payload, &proj).unwrap();
        assert_eq!(data.place_areas.len(), 2, "{:?}", data.place_areas);
        assert_eq!(data.place_areas[0].id, 20);
        assert_eq!(data.place_areas[0].kind, "village");
        assert_eq!(data.place_areas[0].name, "Aldea Exemplo");
        assert_eq!(data.place_areas[1].id, 21);
        let [x, z] = proj.project(40.7860, -4.0040);
        assert!(
            (data.place_areas[0].x - x).abs() < 1e-6 && (data.place_areas[0].z - z).abs() < 1e-6,
            "the label point is where the map puts it"
        );
    }

    /// A settlement that arrives with its outline (a region cell) is labelled by the centroid of
    /// the geometry, which is the point the name belongs to.
    #[test]
    fn a_settlement_outline_is_labelled_by_its_centroid() {
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let payload = r#"{"elements":[
            {"type":"node","id":1,"lat":40.7850,"lon":-4.0050},
            {"type":"node","id":2,"lat":40.7850,"lon":-4.0044},
            {"type":"node","id":3,"lat":40.7856,"lon":-4.0044},
            {"type":"node","id":4,"lat":40.7856,"lon":-4.0050},
            {"type":"way","id":30,"nodes":[1,2,3,4,1],"tags":{"place":"hamlet","name":"Aldea Exemplo"}}
        ]}"#;
        let data = parse_overpass_json(payload, &proj).unwrap();
        assert_eq!(data.place_areas.len(), 1, "{:?}", data.place_areas);
        let area = &data.place_areas[0];
        assert_eq!(area.id, 30);
        assert_eq!(area.name, "Aldea Exemplo");
        let [x, z] = proj.project(40.7853, -4.0047);
        assert!(
            (area.x - x).abs() < 5.0 && (area.z - z).abs() < 5.0,
            "the centroid of the ring labels it: ({}, {}) against ({x}, {z})",
            area.x,
            area.z
        );
    }

    /// The country answer is kept under the point, so a rebuild without a network connection
    /// still writes the same card.
    #[test]
    fn the_country_of_a_point_is_cached_under_the_point() {
        let tmp_dir = tempfile::tempdir().unwrap();
        let cache = OsmDiskCache::new(tmp_dir.path(), None);
        let key = OsmDiskCache::country_key(47.658906, 13.07542);
        let payload = r#"{"elements":[
            {"type":"area","id":1,"tags":{"boundary":"administrative","admin_level":"2","name:en":"Exampleland"}}
        ]}"#;
        cache.put(&key, payload).unwrap();

        let mock = Arc::new(MockHttpTransport::new());
        let sleeper = Arc::new(RecordingSleeper::default());
        let client =
            OverpassClient::with_transport(vec![MIRROR_A.to_string()], mock.clone(), Some(cache))
                .with_sleeper(sleeper.clone());

        let country = client
            .fetch_country_at(47.658906, 13.07542)
            .unwrap()
            .expect("a country");
        assert_eq!(country.label(), Some("Exampleland"));
        assert!(mock.recorded_urls().is_empty(), "the cache answers alone");
    }

    /// Without a cache the country comes from the first mirror that answers with a country.
    #[test]
    fn the_country_of_a_point_is_asked_of_a_mirror_when_nothing_is_cached() {
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(
            MIRROR_A,
            200,
            br#"{"elements":[{"type":"area","id":1,"tags":{"boundary":"administrative","admin_level":"2","name:en":"Exampleland"}}]}"#
                .to_vec(),
        );
        let sleeper = Arc::new(RecordingSleeper::default());
        let client = test_client(&[MIRROR_A], &mock, &sleeper);

        let country = client
            .fetch_country_at(47.658906, 13.07542)
            .unwrap()
            .expect("a country");
        assert_eq!(country.label(), Some("Exampleland"));
        assert_eq!(mock.recorded_urls(), vec![MIRROR_A]);
    }
}
