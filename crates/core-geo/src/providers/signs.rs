// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Official Spanish traffic sign SVGs from Wikimedia Commons: manifest, runtime download and
//! user cache (`<cache>/signs/`).
//!
//! TerraCorsa never ships third-party sign artwork in the repository. Only verified
//! public-domain SVGs (`LicenseShortName = "Public domain"` checked against the Wikimedia
//! Commons API) are listed here, downloaded on first use into the local cache, checked against
//! their pinned SHA-256 and reused afterwards. When offline or if any download fails, the build
//! falls back to the procedural sign atlas without failing.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use crate::error::{GeoError, Result};
use crate::providers::cache::{default_geo_cache_dir, write_file_atomic};
use crate::providers::http::HttpTransport;
use crate::providers::osm::{RetryPolicy, Sleeper, ThreadSleeper};
use crate::providers::photos::sha256_hex;

/// Verified Wikimedia Commons license string (`extmetadata.LicenseShortName.value`).
pub const SIGN_SVG_LICENSE: &str = "Public domain";

/// One official Spanish traffic sign SVG entry from Wikimedia Commons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignSvgAsset {
    /// Official Spanish DGT catalogue code (`R-1`, `R-2`, `R-301-50`, `P-13a`, ...).
    pub code: &'static str,
    /// Target cell index in the 8x4 sign atlas.
    pub atlas_cell: u32,
    /// File name on Wikimedia Commons (without the `File:` prefix).
    pub commons_file: &'static str,
    /// Direct download URL for the original SVG on `upload.wikimedia.org`.
    pub url: &'static str,
    /// Commons `File:` description page URL for attribution and license checks.
    pub page_url: &'static str,
    /// License verified via Commons `imageinfo` (`extmetadata.LicenseShortName`).
    pub license: &'static str,
    /// Expected lowercase hex SHA-256 digest of the SVG bytes.
    pub sha256: &'static str,
}

/// Official Spanish traffic sign SVGs in the public domain on Wikimedia Commons.
///
/// Every entry's `commons_file`, `url`, `page_url`, `license` (`Public domain`) and `sha256`
/// were verified against the Wikimedia Commons `imageinfo` API (`extmetadata`).
pub const SIGN_SVGS: [SignSvgAsset; 23] = [
    SignSvgAsset {
        code: "R-2",
        atlas_cell: 0,
        commons_file: "Spain_traffic_signal_r2,_2023_set.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/a/a6/Spain_traffic_signal_r2%2C_2023_set.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r2,_2023_set.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "8892326c6c2caa6d0424812306304270e040a2932f1e7ed10bb4b94859cb7bff",
    },
    SignSvgAsset {
        code: "R-1",
        atlas_cell: 1,
        commons_file: "Spain_traffic_signal_r1.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/7/79/Spain_traffic_signal_r1.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r1.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "1915fc9c4f67e7f4b04313f355213ed320f759b6897859a426f39675f9b78c4a",
    },
    SignSvgAsset {
        code: "R-301-20",
        atlas_cell: 2,
        commons_file: "Spain_traffic_signal_r301-20.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/7/75/Spain_traffic_signal_r301-20.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-20.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "0855d87ffbaa51b888a2cb178d5e45f22e73122db8c43bdb2506c94fc60edb57",
    },
    SignSvgAsset {
        code: "R-301-30",
        atlas_cell: 3,
        commons_file: "Spain_traffic_signal_r301-30.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/3/39/Spain_traffic_signal_r301-30.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-30.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "6ff915cb05eef4ad3b0a6b2153a536d5945ba176d087b5ef62cc28b1ff0dc7dd",
    },
    SignSvgAsset {
        code: "R-301-40",
        atlas_cell: 4,
        commons_file: "Spain_traffic_signal_r301-40.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/f/fc/Spain_traffic_signal_r301-40.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-40.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "9565ed8dddc0648c061b2306649d71d4d55187ac7d3d9c5ba79bc65a40089faf",
    },
    SignSvgAsset {
        code: "R-301-50",
        atlas_cell: 5,
        commons_file: "Spain_traffic_signal_r301-50.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/4/48/Spain_traffic_signal_r301-50.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-50.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "8e1b2473db9201dac42a92eb26cfbd759de0672fa84fc7a5b983549e67cc34f4",
    },
    SignSvgAsset {
        code: "R-301-60",
        atlas_cell: 6,
        commons_file: "Spain_traffic_signal_r301-60.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/a/a4/Spain_traffic_signal_r301-60.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-60.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "3800bc3d23d7ea43fde2d5f351fd45208e5b18141e3a2f6820db6e56e7be4eb5",
    },
    SignSvgAsset {
        code: "R-301-70",
        atlas_cell: 7,
        commons_file: "Spain_traffic_signal_r301-70.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/6/63/Spain_traffic_signal_r301-70.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-70.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "2a76ad81a24b0d296a2b8380d7eb46e1e9f879950543143b833ed16e418dc96e",
    },
    SignSvgAsset {
        code: "R-301-80",
        atlas_cell: 8,
        commons_file: "Spain_traffic_signal_r301-80.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/7/78/Spain_traffic_signal_r301-80.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-80.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "783e2e9d048420094504e798d68b6886992d619a69458f4f9a36ba2301ae8204",
    },
    SignSvgAsset {
        code: "R-301-90",
        atlas_cell: 9,
        commons_file: "Spain_traffic_signal_r301-90.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/a/a4/Spain_traffic_signal_r301-90.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-90.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "a3657766d21a3ebda90bdc70dc115f368f6571da7a5a21b057e0a547fb27bec6",
    },
    SignSvgAsset {
        code: "R-301-100",
        atlas_cell: 10,
        commons_file: "Spain_traffic_signal_r301-100.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/0/02/Spain_traffic_signal_r301-100.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-100.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "8f8f648dc1b9e3cc4f446262e4d29561580e4371e8b1b23c265ea7e05922a698",
    },
    SignSvgAsset {
        code: "R-301-120",
        atlas_cell: 11,
        commons_file: "Spain_traffic_signal_r301-120.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/f/fd/Spain_traffic_signal_r301-120.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_r301-120.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "5ac4d3484103f7bfcae59411e0de2575c4cb009e2225751e5d7b3e67d0e8865a",
    },
    SignSvgAsset {
        code: "S-500",
        atlas_cell: 16,
        commons_file: "Spain_traffic_signal_S-500_(2003,_blank,_long_version).svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/a/a6/Spain_traffic_signal_S-500_%282003%2C_blank%2C_long_version%29.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_S-500_(2003,_blank,_long_version).svg",
        license: SIGN_SVG_LICENSE,
        sha256: "b2d3688bea239200f7aca9fa6079062f89bb133aa89251fd2decdeb734b8a986",
    },
    SignSvgAsset {
        code: "S-510",
        atlas_cell: 17,
        commons_file: "Spain_traffic_signal_s510.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/9/9c/Spain_traffic_signal_s510.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_s510.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "2bb69da09b3c5f37781f1c590f7e38ef36277f59d1cc0e070920103949f4bc62",
    },
    SignSvgAsset {
        code: "P-13a",
        atlas_cell: 18,
        commons_file: "Spain_traffic_signal_p13a.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/1/10/Spain_traffic_signal_p13a.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p13a.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "8d598ba358e9e4c0b896e9bd1bd81a771bd36a71631e4171873a20e6b379d53c",
    },
    SignSvgAsset {
        code: "P-13b",
        atlas_cell: 19,
        commons_file: "Spain_traffic_signal_p13b.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/f/fd/Spain_traffic_signal_p13b.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p13b.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "cc5f12339e02aa46d0b002583d417246a5608dcdf8eea4b0fc0dbe5f2ad2dc0c",
    },
    SignSvgAsset {
        code: "P-14a",
        atlas_cell: 20,
        commons_file: "Spain_traffic_signal_p14a.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/7/76/Spain_traffic_signal_p14a.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p14a.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "34601cd7e87e1dd2f1205c86087e166815416a50bed71572fff3f404ddc6f0c2",
    },
    SignSvgAsset {
        code: "P-14b",
        atlas_cell: 21,
        commons_file: "Spain_traffic_signal_p14b.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/3/3e/Spain_traffic_signal_p14b.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p14b.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "56bb9b32e6f9f3c7761a1e6c6399f469c0df9da26f22b01e4974607ed530b25b",
    },
    SignSvgAsset {
        code: "P-17",
        atlas_cell: 22,
        commons_file: "Spain_traffic_signal_p17.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/7/7b/Spain_traffic_signal_p17.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p17.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "e10a96f0df74bee706766069a4ab1738d8f9cd2e440ffabb3bd12ef28df79c86",
    },
    SignSvgAsset {
        code: "P-7",
        atlas_cell: 23,
        commons_file: "Spain_traffic_signal_p7.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/1/18/Spain_traffic_signal_p7.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p7.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "93140b548f8ccd78296c40f691f69aecd09aeaa956cc2756937dfee619e7b914",
    },
    SignSvgAsset {
        code: "P-8",
        atlas_cell: 24,
        commons_file: "Spain_traffic_signal_p8,_2023_set.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/0/08/Spain_traffic_signal_p8%2C_2023_set.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p8,_2023_set.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "7c7e17bb0c29b7caea34535238c02d4ed880c33b0152f1e5343ed0bb7e7ec32e",
    },
    SignSvgAsset {
        code: "P-16a",
        atlas_cell: 25,
        commons_file: "Spain_traffic_signal_p16a.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/d/da/Spain_traffic_signal_p16a.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p16a.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "850d62fa53e92f886b0f6a30b03d9cf79764f07fc3b424348026a4356e062001",
    },
    SignSvgAsset {
        code: "P-16b",
        atlas_cell: 26,
        commons_file: "Spain_traffic_signal_p16b.svg",
        url: "https://upload.wikimedia.org/wikipedia/commons/f/f2/Spain_traffic_signal_p16b.svg",
        page_url: "https://commons.wikimedia.org/wiki/File:Spain_traffic_signal_p16b.svg",
        license: SIGN_SVG_LICENSE,
        sha256: "6c23eeac924a44db6ac44cfd380fa239e7b39440d25e31d1034bfdb7c4eb0577",
    },
];

/// Looks up a manifest entry by its official DGT code (case-insensitive).
pub fn sign_svg_for_code(code: &str) -> Option<&'static SignSvgAsset> {
    SIGN_SVGS
        .iter()
        .find(|asset| asset.code.eq_ignore_ascii_case(code))
}

/// Looks up a manifest entry by its sign-atlas cell index.
pub fn sign_svg_for_cell(cell: u32) -> Option<&'static SignSvgAsset> {
    SIGN_SVGS.iter().find(|asset| asset.atlas_cell == cell)
}

/// Cache state of one sign SVG entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignSvgStatus {
    pub asset: &'static SignSvgAsset,
    pub bytes: Option<u64>,
}

impl SignSvgStatus {
    pub fn is_cached(&self) -> bool {
        self.bytes.is_some()
    }
}

/// Local cache for downloaded sign SVGs: `<cache_root>/signs/<commons_file>`.
#[derive(Debug, Clone)]
pub struct SignSvgCache {
    dir: PathBuf,
}

impl SignSvgCache {
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        Self { dir: dir.into() }
    }

    /// Cache under `<TERRACORSA_CACHE_DIR or user cache>/signs`.
    pub fn default_cache() -> Self {
        Self::new(default_geo_cache_dir().join("signs"))
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn rate_limit_marker(&self) -> PathBuf {
        self.dir.join(".rate-limited")
    }

    /// Records that Commons rate limited a download just now.
    fn mark_rate_limited(&self) {
        if fs::create_dir_all(&self.dir).is_ok() {
            let _ = fs::write(self.rate_limit_marker(), b"429\n");
        }
    }

    /// True when a rate limit was recorded less than `window` ago.
    fn rate_limited_recently(&self, window: Duration) -> bool {
        fs::metadata(self.rate_limit_marker())
            .and_then(|meta| meta.modified())
            .ok()
            .and_then(|at| at.elapsed().ok())
            .is_some_and(|age| age < window)
    }

    pub fn path(&self, asset: &SignSvgAsset) -> PathBuf {
        self.dir.join(asset.commons_file)
    }

    pub fn is_cached(&self, asset: &SignSvgAsset) -> bool {
        self.path(asset).is_file()
    }

    /// Reads `asset` from disk only if its bytes match the pinned SHA-256.
    pub fn read_verified(&self, asset: &SignSvgAsset) -> Option<Vec<u8>> {
        let bytes = fs::read(self.path(asset)).ok()?;
        if sha256_hex(&bytes) == asset.sha256 {
            Some(bytes)
        } else {
            None
        }
    }

    /// Reads all verified cached SVGs as `(atlas_cell, svg_bytes)` pairs.
    pub fn cached_svg_cells(&self) -> Vec<(u32, Vec<u8>)> {
        SIGN_SVGS
            .iter()
            .filter_map(|asset| {
                self.read_verified(asset)
                    .map(|bytes| (asset.atlas_cell, bytes))
            })
            .collect()
    }

    /// Cache state of every manifest entry.
    pub fn status(&self) -> Vec<SignSvgStatus> {
        SIGN_SVGS
            .iter()
            .map(|asset| SignSvgStatus {
                asset,
                bytes: fs::metadata(self.path(asset)).ok().map(|m| m.len()),
            })
            .collect()
    }
}

/// Outcome of fetching all missing official sign SVGs.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SignDownloadSummary {
    pub downloaded: usize,
    pub already_cached: usize,
    pub failed: Vec<(&'static str, String)>,
}

/// After a rate limit, builds skip the sign downloads for this long.
pub const RATE_LIMIT_COOLDOWN: Duration = Duration::from_secs(60 * 60);

fn is_rate_limited(error: &GeoError) -> bool {
    matches!(error, GeoError::HttpError { status: Some(429 | 503), .. })
}

/// Downloads and SHA-256-verifies official sign SVGs into [`SignSvgCache`].
pub struct SignSvgDownloader {
    cache: SignSvgCache,
    transport: Arc<dyn HttpTransport>,
    retry: RetryPolicy,
    sleeper: Arc<dyn Sleeper>,
    request_spacing: Duration,
}

impl SignSvgDownloader {
    pub fn new(cache: SignSvgCache, transport: Arc<dyn HttpTransport>) -> Self {
        Self {
            cache,
            transport,
            retry: RetryPolicy::default(),
            sleeper: Arc::new(ThreadSleeper),
            // Polite spacing for upload.wikimedia.org to avoid HTTP 429 on cold-cache bursts.
            request_spacing: Duration::from_millis(250),
        }
    }

    pub fn with_retry_policy(mut self, retry: RetryPolicy) -> Self {
        self.retry = retry;
        self
    }

    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        self.sleeper = sleeper;
        self
    }

    pub fn with_request_spacing(mut self, request_spacing: Duration) -> Self {
        self.request_spacing = request_spacing;
        self
    }

    pub fn cache(&self) -> &SignSvgCache {
        &self.cache
    }

    /// Downloads one sign SVG unless it is already cached with a matching SHA-256.
    pub fn download(&self, asset: &SignSvgAsset) -> Result<()> {
        if self.cache.read_verified(asset).is_some() {
            return Ok(());
        }
        let mut attempt = 1_u32;
        loop {
            match self.fetch_and_store(asset) {
                Ok(()) => return Ok(()),
                // A rate limit is not worth waiting for: the signs are decoration and the build
                // is blocked meanwhile. Give up at once; the procedural cell covers the gap and
                // the next build tries again.
                Err((_, err)) if is_rate_limited(&err) => return Err(err),
                Err((retry_after, err)) if attempt < self.retry.max_attempts_per_mirror => {
                    let wait = retry_after.unwrap_or_else(|| self.retry.backoff(attempt));
                    self.sleeper.sleep(wait);
                    attempt += 1;
                    let _ = err;
                }
                Err((_, err)) => return Err(err),
            }
        }
    }

    /// Downloads any missing sign SVGs, continuing on per-entry errors so partial caches still
    /// improve the track and missing entries fall back cleanly to procedural cells.
    ///
    /// The first rate limit (HTTP 429/503) stops the whole batch: the remaining signs are
    /// reported as failed without being requested, so a throttled Commons costs one request
    /// instead of minutes of waiting per sign. A rate limit also leaves a marker in the cache so
    /// the builds of the next [`RATE_LIMIT_COOLDOWN`] skip the network altogether.
    pub fn download_missing(&self) -> SignDownloadSummary {
        let mut summary = SignDownloadSummary::default();
        let cooling_down = self.cache.rate_limited_recently(RATE_LIMIT_COOLDOWN);
        let mut fetched_any = false;
        let mut rate_limited = false;
        for asset in &SIGN_SVGS {
            if self.cache.read_verified(asset).is_some() {
                summary.already_cached += 1;
                continue;
            }
            if cooling_down || rate_limited {
                summary
                    .failed
                    .push((asset.code, "Wikimedia Commons is rate limiting; skipped".to_string()));
                continue;
            }
            if fetched_any && !self.request_spacing.is_zero() {
                self.sleeper.sleep(self.request_spacing);
            }
            fetched_any = true;
            match self.download(asset) {
                Ok(()) => summary.downloaded += 1,
                Err(error) => {
                    if is_rate_limited(&error) {
                        rate_limited = true;
                        self.cache.mark_rate_limited();
                    }
                    summary.failed.push((asset.code, error.to_string()));
                }
            }
        }
        summary
    }

    fn fetch_and_store(&self, asset: &SignSvgAsset) -> std::result::Result<(), (Option<Duration>, GeoError)> {
        let response = self.transport.get(asset.url).map_err(|e| (None, e))?;
        if response.status == 429 || response.status == 503 {
            let wait = response
                .header("retry-after")
                .and_then(|v| v.trim().parse::<u64>().ok())
                .map(|secs| Duration::from_secs(secs.min(30)));
            return Err((
                wait,
                GeoError::HttpError {
                    status: Some(response.status),
                    url: asset.url.to_string(),
                    message: "Wikimedia Commons rate limited the sign SVG request".to_string(),
                },
            ));
        }
        if !(200..300).contains(&response.status) {
            return Err((
                None,
                GeoError::HttpError {
                    status: Some(response.status),
                    url: asset.url.to_string(),
                    message: "Wikimedia Commons did not serve the sign SVG".to_string(),
                },
            ));
        }
        let actual = sha256_hex(&response.body);
        if actual != asset.sha256 {
            return Err((
                None,
                GeoError::ParseError(format!(
                    "SHA-256 mismatch for {}: expected {}, got {}",
                    asset.commons_file, asset.sha256, actual
                )),
            ));
        }
        fs::create_dir_all(self.cache.dir()).map_err(|e| (None, GeoError::from(e)))?;
        write_file_atomic(self.cache.dir(), &self.cache.path(asset), &response.body)
            .map_err(|e| (None, e))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;
    use crate::providers::osm::NoopSleeper;
    use std::collections::HashSet;

    #[test]
    fn sign_manifest_has_unique_codes_cells_and_public_domain_licences() {
        let mut codes = HashSet::new();
        let mut cells = HashSet::new();
        let mut files = HashSet::new();
        for asset in &SIGN_SVGS {
            assert!(
                !asset.code.trim().is_empty(),
                "sign entry must declare its official DGT code"
            );
            assert!(
                codes.insert(asset.code),
                "duplicate official sign code: {}",
                asset.code
            );
            assert!(
                cells.insert(asset.atlas_cell),
                "duplicate atlas cell {} for {}",
                asset.atlas_cell,
                asset.code
            );
            assert!(
                files.insert(asset.commons_file),
                "duplicate Commons file {}",
                asset.commons_file
            );
            assert_eq!(
                asset.license, SIGN_SVG_LICENSE,
                "only public-domain sign SVGs are allowed ({})",
                asset.code
            );
            assert!(
                asset.url.starts_with("https://upload.wikimedia.org/wikipedia/commons/"),
                "unexpected URL for {}: {}",
                asset.code,
                asset.url
            );
            assert!(
                asset.page_url.starts_with("https://commons.wikimedia.org/wiki/File:"),
                "unexpected page URL for {}: {}",
                asset.code,
                asset.page_url
            );
            assert_eq!(
                asset.sha256.len(),
                64,
                "SHA-256 must be 64 hex chars for {}",
                asset.code
            );
            assert!(
                asset.sha256.chars().all(|c| c.is_ascii_hexdigit()),
                "SHA-256 must be hex for {}",
                asset.code
            );
        }
    }

    #[test]
    fn rate_limit_stops_the_batch_and_cools_down() {
        let dir = tempfile::tempdir().unwrap();
        let cache = SignSvgCache::new(dir.path().join("signs"));
        let transport = Arc::new(MockHttpTransport::new());
        transport.push_response(SIGN_SVGS[0].url, 429, Vec::new());

        let downloader = SignSvgDownloader::new(cache.clone(), transport.clone())
            .with_sleeper(Arc::new(NoopSleeper));
        let summary = downloader.download_missing();
        assert_eq!(transport.recorded_urls().len(), 1, "one 429 must stop the batch");
        assert_eq!(summary.failed.len(), SIGN_SVGS.len());
        assert_eq!(summary.downloaded, 0);

        // Within the cooldown the next build does not touch the network at all.
        let again = downloader.download_missing();
        assert_eq!(transport.recorded_urls().len(), 1);
        assert_eq!(again.failed.len(), SIGN_SVGS.len());
    }

    #[test]
    fn downloader_stores_verified_svg_and_rejects_bad_digest() {
        let dir = tempfile::tempdir().unwrap();
        let cache = SignSvgCache::new(dir.path().join("signs"));
        let transport = Arc::new(MockHttpTransport::new());
        let sample = b"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"64\" height=\"64\"><rect width=\"64\" height=\"64\" fill=\"#ba141a\"/></svg>";
        let asset = SignSvgAsset {
            code: "TEST-1",
            atlas_cell: 0,
            commons_file: "test_sign.svg",
            url: "https://example.org/test_sign.svg",
            page_url: "https://commons.wikimedia.org/wiki/File:test_sign.svg",
            license: SIGN_SVG_LICENSE,
            sha256: Box::leak(sha256_hex(sample).into_boxed_str()),
        };
        transport.push_response(asset.url, 200, sample.to_vec());

        let downloader = SignSvgDownloader::new(cache.clone(), transport.clone())
            .with_sleeper(Arc::new(NoopSleeper));
        downloader.download(&asset).expect("valid download");
        assert!(cache.is_cached(&asset));
        assert_eq!(cache.read_verified(&asset).as_deref(), Some(sample.as_slice()));

        // A second download hits cache without touching transport.
        downloader.download(&asset).expect("cached hit");
        assert_eq!(transport.recorded_urls().len(), 1);

        // Corrupting the cached file invalidates verification.
        std::fs::write(cache.path(&asset), b"corrupted").unwrap();
        assert!(cache.read_verified(&asset).is_none());
    }
}
