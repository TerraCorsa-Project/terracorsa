// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Per-host rate limiting, concurrency gating, and HTTP 429 `Retry-After` scheduling.

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use crate::error::{GeoError, Result};
use crate::providers::http::{HttpMethod, HttpResponse, HttpTransport};
use crate::providers::manifest::{CapabilitySpec, ProviderManifest};
use crate::providers::osm::{Sleeper, ThreadSleeper};

/// Default maximum concurrent requests per host when a capability omits `concurrency`.
pub const DEFAULT_HOST_CONCURRENCY: usize = 2;
/// Default request attempts when a capability omits `max_attempts`.
pub const DEFAULT_HOST_MAX_ATTEMPTS: u32 = 3;
/// Default `Retry-After` delay when an HTTP 429 omits or sends an unparseable header.
const DEFAULT_RETRY_AFTER: Duration = Duration::from_secs(5);
/// Backoff delays for transient 5xx/408/network failures.
const TRANSIENT_RETRY_DELAYS: [Duration; 3] = [
    Duration::from_secs(1),
    Duration::from_secs(3),
    Duration::from_secs(6),
];

/// Time source abstraction so rate-limit and `Retry-After` tests run deterministically.
pub trait Clock: Send + Sync {
    fn now(&self) -> Instant;
}

/// Production wall-clock time source backed by [`Instant::now`].
#[derive(Debug, Default)]
pub struct SystemClock;

impl Clock for SystemClock {
    fn now(&self) -> Instant {
        Instant::now()
    }
}

/// Request rate and concurrency limits applied to one remote host.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HostPolicy {
    pub requests_per_second: Option<f64>,
    pub concurrency: usize,
    pub max_attempts: u32,
}

impl Default for HostPolicy {
    fn default() -> Self {
        Self {
            requests_per_second: None,
            concurrency: DEFAULT_HOST_CONCURRENCY,
            max_attempts: DEFAULT_HOST_MAX_ATTEMPTS,
        }
    }
}

impl HostPolicy {
    /// Builds a policy from a declarative [`CapabilitySpec`].
    pub fn from_capability(cap: &CapabilitySpec) -> Self {
        Self {
            requests_per_second: cap.requests_per_second.filter(|v| v.is_finite() && *v > 0.0),
            concurrency: cap
                .concurrency
                .map(|c| c.max(1) as usize)
                .unwrap_or(DEFAULT_HOST_CONCURRENCY),
            max_attempts: cap
                .max_attempts
                .map(|a| a.max(1))
                .unwrap_or(DEFAULT_HOST_MAX_ATTEMPTS),
        }
    }

    /// Merges two policies sharing a host by keeping the strictest (minimum) limit of each.
    pub fn merge_strictest(self, other: Self) -> Self {
        let requests_per_second = match (self.requests_per_second, other.requests_per_second) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) | (None, Some(a)) => Some(a),
            (None, None) => None,
        };
        Self {
            requests_per_second,
            concurrency: self.concurrency.min(other.concurrency).max(1),
            max_attempts: self.max_attempts.min(other.max_attempts).max(1),
        }
    }

    /// Minimum spacing between successive requests to this host, or zero when unthrottled.
    pub fn min_interval(&self) -> Duration {
        match self.requests_per_second {
            Some(rps) if rps.is_finite() && rps > 0.0 => Duration::from_secs_f64(1.0 / rps),
            _ => Duration::ZERO,
        }
    }
}

struct HostInner {
    policy: HostPolicy,
    in_flight: usize,
    next_allowed_at: Option<Instant>,
}

struct HostSlot {
    state: Mutex<HostInner>,
    ready: Condvar,
}

/// Shared per-host request scheduler enforcing concurrency, rate limits, and `429 Retry-After`.
pub struct HostScheduler {
    slots: Mutex<HashMap<String, Arc<HostSlot>>>,
    sleeper: Arc<dyn Sleeper>,
    clock: Arc<dyn Clock>,
}

impl Default for HostScheduler {
    fn default() -> Self {
        Self::new()
    }
}

impl HostScheduler {
    pub fn new() -> Self {
        Self::with_sleeper_and_clock(Arc::new(ThreadSleeper), Arc::new(SystemClock))
    }

    pub fn with_sleeper(sleeper: Arc<dyn Sleeper>) -> Self {
        Self::with_sleeper_and_clock(sleeper, Arc::new(SystemClock))
    }

    pub fn with_sleeper_and_clock(sleeper: Arc<dyn Sleeper>, clock: Arc<dyn Clock>) -> Self {
        Self {
            slots: Mutex::new(HashMap::new()),
            sleeper,
            clock,
        }
    }

    /// Builds a scheduler pre-populated with the strictest limits from all loaded manifests.
    pub fn from_manifests(manifests: &[ProviderManifest]) -> Self {
        let scheduler = Self::new();
        scheduler.register_manifests(manifests);
        scheduler
    }

    /// Registers all capability policies from a slice of manifests.
    pub fn register_manifests(&self, manifests: &[ProviderManifest]) {
        for manifest in manifests {
            for cap in &manifest.capability {
                self.register_url_policy(&cap.url, HostPolicy::from_capability(cap));
            }
        }
    }

    /// Registers `policy` for the host of `url`, merging with the strictest existing limits.
    pub fn register_url_policy(&self, url: &str, policy: HostPolicy) {
        if let Some(host) = host_of_url(url) {
            self.register_host_policy(&host, policy);
        }
    }

    /// Registers `policy` for `host`, merging with the strictest existing limits.
    pub fn register_host_policy(&self, host: &str, policy: HostPolicy) {
        let key = host.to_ascii_lowercase();
        let mut map = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(existing) = map.get(&key) {
            let mut inner = existing.state.lock().unwrap_or_else(|e| e.into_inner());
            inner.policy = inner.policy.merge_strictest(policy);
            existing.ready.notify_all();
        } else {
            map.insert(
                key,
                Arc::new(HostSlot {
                    state: Mutex::new(HostInner {
                        policy,
                        in_flight: 0,
                        next_allowed_at: None,
                    }),
                    ready: Condvar::new(),
                }),
            );
        }
    }

    /// Returns the effective merged policy for `host`, or `None` if unregistered.
    pub fn policy_for_host(&self, host: &str) -> Option<HostPolicy> {
        let key = host.to_ascii_lowercase();
        let map = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        map.get(&key)
            .map(|slot| slot.state.lock().unwrap_or_else(|e| e.into_inner()).policy)
    }

    fn slot_for(&self, host: &str) -> Arc<HostSlot> {
        let key = host.to_ascii_lowercase();
        let mut map = self.slots.lock().unwrap_or_else(|e| e.into_inner());
        Arc::clone(map.entry(key).or_insert_with(|| {
            Arc::new(HostSlot {
                state: Mutex::new(HostInner {
                    policy: HostPolicy::default(),
                    in_flight: 0,
                    next_allowed_at: None,
                }),
                ready: Condvar::new(),
            })
        }))
    }

    /// Acquires one concurrency + rate-limit slot for `url`, sleeping if the host requires spacing.
    pub fn acquire<'a>(&'a self, url: &str) -> HostPermit<'a> {
        let host = host_of_url(url).unwrap_or_else(|| "default".to_string());
        let slot = self.slot_for(&host);
        let wait = {
            let mut inner = slot.state.lock().unwrap_or_else(|e| e.into_inner());
            while inner.in_flight >= inner.policy.concurrency.max(1) {
                inner = slot.ready.wait(inner).unwrap_or_else(|e| e.into_inner());
            }
            let now = self.clock.now();
            let interval = inner.policy.min_interval();
            let scheduled = match inner.next_allowed_at {
                Some(next) if next > now => next,
                _ => now,
            };
            let wait = scheduled.saturating_duration_since(now);
            inner.next_allowed_at = Some(scheduled + interval);
            inner.in_flight += 1;
            wait
        };
        if wait > Duration::ZERO {
            self.sleeper.sleep(wait);
        }
        HostPermit {
            slot,
            _marker: std::marker::PhantomData,
        }
    }

    /// Records a `429 Too Many Requests` backoff window for the host of `url`.
    pub fn record_rate_limit_backoff(&self, url: &str, retry_after: Duration) {
        let host = host_of_url(url).unwrap_or_else(|| "default".to_string());
        let slot = self.slot_for(&host);
        let mut inner = slot.state.lock().unwrap_or_else(|e| e.into_inner());
        let deadline = self.clock.now() + retry_after;
        inner.next_allowed_at = Some(match inner.next_allowed_at {
            Some(prev) => prev.max(deadline),
            None => deadline,
        });
    }

    /// Executes a single HTTP request through the host scheduler, retrying HTTP `429` responses
    /// according to `Retry-After` up to the host's `max_attempts`.
    pub fn execute(
        &self,
        transport: &dyn HttpTransport,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
    ) -> Result<HttpResponse> {
        let host = host_of_url(url).unwrap_or_else(|| "default".to_string());
        let max_attempts = self
            .policy_for_host(&host)
            .map(|p| p.max_attempts.max(1))
            .unwrap_or(DEFAULT_HOST_MAX_ATTEMPTS);

        for attempt in 1..=max_attempts {
            let resp = {
                let _permit = self.acquire(url);
                transport.request(method, url, body, headers)?
            };
            if resp.status == 429 && attempt < max_attempts {
                let delay = parse_retry_after(resp.header("retry-after"));
                self.record_rate_limit_backoff(url, delay);
                self.sleeper.sleep(delay);
                continue;
            }
            return Ok(resp);
        }

        unreachable!("loop always returns on final attempt")
    }

    /// Executes an HTTP GET with retry on `429` (respecting `Retry-After`), `5xx`, `408`, and
    /// transient transport errors up to `max_attempts_override.unwrap_or(policy.max_attempts)`.
    pub fn get_with_retries(
        &self,
        transport: &dyn HttpTransport,
        url: &str,
        max_attempts_override: Option<u32>,
    ) -> Result<(HttpResponse, u32)> {
        self.request_with_retries(url, max_attempts_override, &|| transport.get(url))
    }

    /// Waits between two attempts, unless this scheduler never waits (offline lookups).
    pub(crate) fn pause(&self, wait: Duration) {
        self.sleeper.sleep(wait);
    }

    /// Same as [`Self::get_with_retries`] for a request the caller builds, headers included.
    pub(crate) fn request_with_retries(
        &self,
        url: &str,
        max_attempts_override: Option<u32>,
        request: &dyn Fn() -> Result<HttpResponse>,
    ) -> Result<(HttpResponse, u32)> {
        let host = host_of_url(url).unwrap_or_else(|| "default".to_string());
        let policy_attempts = self
            .policy_for_host(&host)
            .map(|p| p.max_attempts.max(1))
            .unwrap_or(DEFAULT_HOST_MAX_ATTEMPTS);
        let max_attempts = max_attempts_override.unwrap_or(policy_attempts).max(1);

        let mut attempts = 0_u32;
        loop {
            attempts += 1;
            let result = {
                let _permit = self.acquire(url);
                request()
            };
            match result {
                Ok(resp) if resp.status == 429 => {
                    if attempts >= max_attempts {
                        return Ok((resp, attempts));
                    }
                    let delay = parse_retry_after(resp.header("retry-after"));
                    self.record_rate_limit_backoff(url, delay);
                    self.sleeper.sleep(delay);
                }
                Ok(resp) if (500..=599).contains(&resp.status) || resp.status == 408 => {
                    if attempts >= max_attempts {
                        return Ok((resp, attempts));
                    }
                    let delay = TRANSIENT_RETRY_DELAYS
                        [(attempts as usize - 1).min(TRANSIENT_RETRY_DELAYS.len() - 1)];
                    self.sleeper.sleep(delay);
                }
                Ok(resp) => return Ok((resp, attempts)),
                Err(err) => {
                    if attempts >= max_attempts {
                        return Err(err);
                    }
                    let delay = TRANSIENT_RETRY_DELAYS
                        [(attempts as usize - 1).min(TRANSIENT_RETRY_DELAYS.len() - 1)];
                    self.sleeper.sleep(delay);
                }
            }
        }
    }
}

/// RAII concurrency guard released when a scheduled request completes or unwinds.
pub struct HostPermit<'a> {
    slot: Arc<HostSlot>,
    _marker: std::marker::PhantomData<&'a HostScheduler>,
}

impl Drop for HostPermit<'_> {
    fn drop(&mut self) {
        let mut inner = self.slot.state.lock().unwrap_or_else(|e| e.into_inner());
        inner.in_flight = inner.in_flight.saturating_sub(1);
        self.slot.ready.notify_one();
    }
}

/// Extracts the normalized lowercase host (including port if present) from an HTTP(S) URL.
pub fn host_of_url(url: &str) -> Option<String> {
    let (_, rest) = url.split_once("://")?;
    let authority = rest.split(['/', '?', '#']).next()?.trim();
    if authority.is_empty() {
        return None;
    }
    let host_port = authority
        .rsplit_once('@')
        .map(|(_, h)| h)
        .unwrap_or(authority);
    Some(host_port.to_ascii_lowercase())
}

/// Parses an HTTP `Retry-After` header value in integer seconds, clamped to a safe range.
pub fn parse_retry_after(header_value: Option<&str>) -> Duration {
    let Some(raw) = header_value else {
        return DEFAULT_RETRY_AFTER;
    };
    let trimmed = raw.trim();
    if let Ok(secs) = trimmed.parse::<u64>() {
        return Duration::from_secs(secs.clamp(1, 120));
    }
    if let Ok(secs_f) = trimmed.parse::<f64>() {
        if secs_f.is_finite() && secs_f > 0.0 {
            return Duration::from_secs_f64(secs_f.clamp(0.1, 120.0));
        }
    }
    DEFAULT_RETRY_AFTER
}

/// Convenience error builder when an HTTP status is non-2xx.
pub fn http_status_error(url: &str, resp: &HttpResponse) -> GeoError {
    GeoError::HttpError {
        status: Some(resp.status),
        url: url.to_string(),
        message: String::from_utf8_lossy(&resp.body).into_owned(),
    }
}
