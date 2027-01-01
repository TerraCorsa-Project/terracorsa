// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Pluggable synchronous HTTP transport used by geospatial data providers.

use std::collections::HashMap;
use std::fs;
use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::error::{GeoError, Result};

/// `curl` without a console window: on Windows every child process of a GUI app
/// otherwise flashes a `cmd` window for each search or download.
fn curl_command() -> Command {
    #[allow(unused_mut)]
    let mut cmd = Command::new("curl");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    cmd
}

/// HTTP verb.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HttpMethod {
    Get,
    Post,
    Head,
}

/// Raw HTTP response bytes, status code, and response headers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HttpResponse {
    pub status: u16,
    pub body: Vec<u8>,
    /// Response headers in wire order. Names keep the server casing.
    pub headers: Vec<(String, String)>,
}

impl HttpResponse {
    /// Returns the first response header matching `name` case-insensitively.
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(key, _)| key.eq_ignore_ascii_case(name))
            .map(|(_, value)| value.as_str())
    }
}

/// Result of streaming an HTTP body straight to disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DownloadedFile {
    pub status: u16,
    /// Size of the destination file once the transfer finished (including any resumed bytes).
    pub bytes_written: u64,
    /// Expected total size of the finished file, when the server reported it.
    pub content_length: Option<u64>,
    /// URL that finally served the bytes (after redirects).
    pub final_url: String,
    pub headers: Vec<(String, String)>,
}

impl DownloadedFile {
    /// Returns the first response header matching `name` case-insensitively.
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(key, _)| key.eq_ignore_ascii_case(name))
            .map(|(_, value)| value.as_str())
    }
}

/// Abstraction over HTTP requests so all providers can be tested deterministically offline.
pub trait HttpTransport: Send + Sync {
    fn request(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
    ) -> Result<HttpResponse>;

    fn get(&self, url: &str) -> Result<HttpResponse> {
        self.request(HttpMethod::Get, url, None, &[])
    }

    /// Same as [`Self::request`] but with a wall-clock limit for this call.
    ///
    /// Transports that can enforce one do (curl's `--max-time`); for the rest it is a hint and the
    /// request is made as usual. Failover between Overpass mirrors uses it so the first server
    /// cannot eat the time budget the others need.
    fn request_within(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
        max_time: Duration,
    ) -> Result<HttpResponse> {
        let _ = max_time;
        self.request(method, url, body, headers)
    }

    /// Streams `url` into `dest`, resuming after `resume_from` bytes when the server allows it.
    ///
    /// Redirects are followed by this default implementation so that `-latest` URLs (HTTP 307 on
    /// Geofabrik) work on every transport. Large payloads (>1 GB) must override it, as the default
    /// keeps the body in memory once.
    fn download_to_file(
        &self,
        url: &str,
        dest: &Path,
        resume_from: u64,
        progress: &(dyn Fn(u64, Option<u64>) + Send + Sync),
    ) -> Result<DownloadedFile> {
        if let Some(dir) = dest.parent() {
            fs::create_dir_all(dir)?;
        }

        let mut current = url.to_string();
        let mut hops = 0_u32;
        loop {
            let range_value = format!("bytes={resume_from}-");
            let mut request_headers: Vec<(&str, &str)> = Vec::new();
            if resume_from > 0 {
                request_headers.push(("Range", range_value.as_str()));
            }
            let resp = self.request(HttpMethod::Get, &current, None, &request_headers)?;

            if (300..400).contains(&resp.status) {
                let Some(location) = resp.header("location") else {
                    return Ok(DownloadedFile {
                        status: resp.status,
                        bytes_written: 0,
                        content_length: None,
                        final_url: current,
                        headers: resp.headers,
                    });
                };
                hops += 1;
                if hops > 8 {
                    return Err(GeoError::HttpError {
                        status: Some(resp.status),
                        url: url.to_string(),
                        message: "too many redirects while downloading".to_string(),
                    });
                }
                current = resolve_redirect(&current, location);
                continue;
            }

            let reported_length = resp
                .header("content-length")
                .and_then(|value| value.trim().parse::<u64>().ok());

            if !(200..300).contains(&resp.status) {
                return Ok(DownloadedFile {
                    status: resp.status,
                    bytes_written: 0,
                    content_length: reported_length,
                    final_url: current,
                    headers: resp.headers,
                });
            }

            let append = resume_from > 0 && resp.status == 206;
            let mut file = if append {
                fs::OpenOptions::new().append(true).open(dest)?
            } else {
                fs::File::create(dest)?
            };
            file.write_all(&resp.body)?;
            drop(file);

            let bytes_written = if append { resume_from } else { 0 } + resp.body.len() as u64;
            let content_length = reported_length.map(|len| {
                if append {
                    resume_from + len
                } else {
                    len
                }
            });
            progress(bytes_written, content_length);
            return Ok(DownloadedFile {
                status: resp.status,
                bytes_written,
                content_length,
                final_url: current,
                headers: resp.headers,
            });
        }
    }
}

/// Resolves a `Location` header against the URL that sent it.
fn resolve_redirect(base: &str, location: &str) -> String {
    let location = location.trim();
    if location.starts_with("http://") || location.starts_with("https://") {
        return location.to_string();
    }
    let (scheme, rest) = base.split_once("://").unwrap_or(("https", base));
    if let Some(host_and_path) = location.strip_prefix("//") {
        return format!("{scheme}://{host_and_path}");
    }
    let host_end = rest.find('/').unwrap_or(rest.len());
    let host = &rest[..host_end];
    if location.starts_with('/') {
        return format!("{scheme}://{host}{location}");
    }
    let dir_end = rest.rfind('/').unwrap_or(host_end);
    if dir_end <= host_end {
        return format!("{scheme}://{host}/{location}");
    }
    format!("{scheme}://{}{}", &rest[..dir_end + 1], location)
}

/// Budget for a large file transfer; region extracts can exceed 1 GB and take a while.
const DOWNLOAD_MAX_TIME: Duration = Duration::from_secs(6 * 60 * 60);

/// Default production HTTP transport backed by the system `curl` binary.
#[derive(Debug, Clone)]
pub struct CurlHttpTransport {
    pub connect_timeout: Duration,
    pub max_time: Duration,
    pub user_agent: String,
}

impl Default for CurlHttpTransport {
    fn default() -> Self {
        Self {
            connect_timeout: Duration::from_secs(10),
            max_time: Duration::from_secs(60),
            user_agent: format!("TerraCorsa/{} (https://terracorsa.org; AGPL-3.0-or-later)", env!("CARGO_PKG_VERSION")),
        }
    }
}

impl CurlHttpTransport {
    /// Runs `curl` for one request with an explicit `--max-time`.
    fn run(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
        max_time: Duration,
    ) -> Result<HttpResponse> {
        let mut cmd = curl_command();
        cmd.arg("-sS")
            .arg("-L")
            .arg("--connect-timeout")
            .arg(self.connect_timeout.as_secs().max(1).to_string())
            .arg("--max-time")
            .arg(max_time.as_secs().max(1).to_string())
            .arg("-A")
            .arg(&self.user_agent)
            .arg("-D")
            .arg("-")
            .arg("-w")
            .arg("\n%{http_code}");

        match method {
            HttpMethod::Get => {
                cmd.arg("-X").arg("GET");
            }
            HttpMethod::Post => {
                cmd.arg("-X").arg("POST");
                if body.is_some() {
                    cmd.arg("--data-binary").arg("@-");
                }
            }
            HttpMethod::Head => {
                cmd.arg("-I");
            }
        }

        for &(k, v) in headers {
            cmd.arg("-H").arg(format!("{k}: {v}"));
        }

        cmd.arg(url)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());

        if method == HttpMethod::Post && body.is_some() {
            cmd.stdin(Stdio::piped());
        } else {
            cmd.stdin(Stdio::null());
        }

        let mut child = cmd.spawn().map_err(|e| GeoError::HttpError {
            status: None,
            url: url.to_string(),
            message: format!("failed to spawn curl: {e}"),
        })?;

        if let (Some(payload), Some(mut stdin)) = (body, child.stdin.take()) {
            stdin.write_all(payload).map_err(|e| GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: format!("failed to write request body to curl: {e}"),
            })?;
        }

        let output = child.wait_with_output().map_err(|e| GeoError::HttpError {
            status: None,
            url: url.to_string(),
            message: format!("curl wait failed: {e}"),
        })?;

        if !output.status.success() {
            let stderr = String::from_utf8_lossy(&output.stderr).trim().to_string();
            return Err(GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: if stderr.is_empty() {
                    format!("curl exited with {}", output.status)
                } else {
                    stderr
                },
            });
        }

        let raw = output.stdout;
        let split_pos = raw
            .iter()
            .rposition(|&b| b == b'\n')
            .ok_or_else(|| GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: "malformed curl status output".to_string(),
            })?;

        let status_str = std::str::from_utf8(&raw[split_pos + 1..])
            .unwrap_or("")
            .trim();
        let status = status_str.parse::<u16>().map_err(|_| GeoError::HttpError {
            status: None,
            url: url.to_string(),
            message: format!("invalid HTTP status '{status_str}'"),
        })?;

        let (headers, body_start) = split_response_headers(&raw[..split_pos]);

        Ok(HttpResponse {
            status,
            body: raw[body_start..split_pos].to_vec(),
            headers,
        })
    }
}

impl HttpTransport for CurlHttpTransport {
    fn request(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
    ) -> Result<HttpResponse> {
        self.run(method, url, body, headers, self.max_time)
    }

    fn request_within(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
        max_time: Duration,
    ) -> Result<HttpResponse> {
        self.run(method, url, body, headers, max_time.min(self.max_time))
    }

    /// Streams straight to `dest` with `curl -o`, resuming with `-C -` and following redirects.
    fn download_to_file(
        &self,
        url: &str,
        dest: &Path,
        resume_from: u64,
        progress: &(dyn Fn(u64, Option<u64>) + Send + Sync),
    ) -> Result<DownloadedFile> {
        if let Some(dir) = dest.parent() {
            fs::create_dir_all(dir)?;
        }

        let mut cmd = curl_command();
        cmd.arg("-sS")
            .arg("-L")
            .arg("--connect-timeout")
            .arg(self.connect_timeout.as_secs().max(1).to_string())
            .arg("--max-time")
            .arg(DOWNLOAD_MAX_TIME.as_secs().to_string())
            // A transfer that stops moving for a minute is dead, whatever the total allows.
            .arg("--speed-limit")
            .arg("1000")
            .arg("--speed-time")
            .arg("60")
            .arg("-A")
            .arg(&self.user_agent)
            .arg("-D")
            .arg("-")
            .arg("-w")
            .arg("%{http_code} %{size_download} %{url_effective}")
            .arg("-o")
            .arg(dest);
        if resume_from > 0 {
            cmd.arg("-C").arg("-");
        }
        cmd.arg(url)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());

        let mut child = cmd.spawn().map_err(|e| GeoError::HttpError {
            status: None,
            url: url.to_string(),
            message: format!("failed to spawn curl: {e}"),
        })?;

        // Report the bytes that have already landed while curl runs, so a 100 MB extract paints a
        // real progress bar instead of sitting at 0 % until the transfer finishes. The total is
        // unknown here (the header block is only parsed once curl exits); the caller may know it.
        let mut reported = resume_from;
        loop {
            match child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) => {
                    if let Ok(meta) = fs::metadata(dest) {
                        let landed = meta.len();
                        if landed != reported {
                            reported = landed;
                            progress(landed, None);
                        }
                    }
                    std::thread::sleep(Duration::from_millis(200));
                }
                Err(error) => {
                    let _ = child.kill();
                    return Err(GeoError::HttpError {
                        status: None,
                        url: url.to_string(),
                        message: format!("curl could not be waited for: {error}"),
                    });
                }
            }
        }

        let output = child.wait_with_output().map_err(|e| GeoError::HttpError {
            status: None,
            url: url.to_string(),
            message: format!("failed to read the curl output: {e}"),
        })?;

        if !output.status.success() {
            let stderr = String::from_utf8_lossy(&output.stderr).trim().to_string();
            // curl exits 33/36 when a resume range cannot be satisfied: let the caller restart.
            if matches!(output.status.code(), Some(33 | 36)) {
                return Ok(DownloadedFile {
                    status: 416,
                    bytes_written: 0,
                    content_length: None,
                    final_url: url.to_string(),
                    headers: Vec::new(),
                });
            }
            return Err(GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: if stderr.is_empty() {
                    format!("curl exited with {}", output.status)
                } else {
                    stderr
                },
            });
        }

        let parsed =
            parse_curl_download_output(&output.stdout).ok_or_else(|| GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: "malformed curl download output".to_string(),
            })?;

        let reported_length = parsed
            .headers
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case("content-length"))
            .and_then(|(_, value)| value.trim().parse::<u64>().ok());
        let resumed = parsed.status == 206 && resume_from > 0;
        let bytes_written = if resumed { resume_from } else { 0 } + parsed.transferred;
        let content_length = reported_length.map(|len| if resumed { resume_from + len } else { len });
        progress(bytes_written, content_length);

        Ok(DownloadedFile {
            status: parsed.status,
            bytes_written,
            content_length,
            final_url: parsed.final_url,
            headers: parsed.headers,
        })
    }
}

struct CurlDownloadOutput {
    headers: Vec<(String, String)>,
    status: u16,
    transferred: u64,
    final_url: String,
}

/// Splits `curl -D - -w "%{http_code} %{size_download} %{url_effective}"` stdout into the last
/// header block plus the write-out fields.
fn parse_curl_download_output(raw: &[u8]) -> Option<CurlDownloadOutput> {
    let mut headers = Vec::new();
    let mut offset = 0;
    while raw[offset..].starts_with(b"HTTP/") {
        let rest = &raw[offset..];
        let end = rest.windows(4).position(|w| w == b"\r\n\r\n")?;
        headers = parse_header_block(&rest[..end]);
        offset = skip_header_separator(raw, offset + end + 4);
    }
    let tail = std::str::from_utf8(&raw[offset..]).ok()?.trim();
    let mut parts = tail.splitn(3, ' ');
    let status = parts.next()?.parse::<u16>().ok()?;
    let transferred = parts.next()?.parse::<u64>().ok()?;
    let final_url = parts.next()?.to_string();
    Some(CurlDownloadOutput {
        headers,
        status,
        transferred,
        final_url,
    })
}

/// Splits the leading `HTTP/...` header blocks that `curl --dump-header -` writes to stdout
/// (one per redirect hop) from the response body that follows them.
fn split_response_headers(raw: &[u8]) -> (Vec<(String, String)>, usize) {
    let mut headers = Vec::new();
    let mut offset = 0;
    while raw[offset..].starts_with(b"HTTP/") {
        let rest = &raw[offset..];
        let Some(end) = rest.windows(4).position(|w| w == b"\r\n\r\n") else {
            break;
        };
        headers = parse_header_block(&rest[..end]);
        offset = skip_header_separator(raw, offset + end + 4);
    }
    (headers, offset)
}

/// `curl -D -` plus `-I` (or several redirect hops) separate header blocks with a blank line.
fn skip_header_separator(raw: &[u8], offset: usize) -> usize {
    if raw[offset..].starts_with(b"\r\nHTTP/") {
        offset + 2
    } else {
        offset
    }
}

fn parse_header_block(block: &[u8]) -> Vec<(String, String)> {
    String::from_utf8_lossy(block)
        .split("\r\n")
        .skip(1)
        .filter_map(|line| line.split_once(':'))
        .map(|(name, value)| (name.trim().to_string(), value.trim().to_string()))
        .collect()
}

type MockResponseQueue = Vec<std::result::Result<HttpResponse, String>>;

/// One request observed by [`MockHttpTransport`], including the headers and body it carried.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MockRequest {
    pub method: HttpMethod,
    pub url: String,
    pub headers: Vec<(String, String)>,
    /// Body sent, when the request carried one. A test reads it to see what was actually asked
    /// for, e.g. which box each tile of an Overpass fetch covers.
    pub body: Option<Vec<u8>>,
}

/// Deterministic in-memory mock transport for unit testing and offline simulation.
#[derive(Debug, Default, Clone)]
pub struct MockHttpTransport {
    routes: Arc<Mutex<HashMap<String, MockResponseQueue>>>,
    recorded_urls: Arc<Mutex<Vec<String>>>,
    recorded_requests: Arc<Mutex<Vec<MockRequest>>>,
}

impl MockHttpTransport {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a queued response for exact URL or URL prefix/substring match.
    pub fn push_response(&self, url_pattern: impl Into<String>, status: u16, body: impl Into<Vec<u8>>) {
        self.push_response_with_headers(url_pattern, status, body, &[]);
    }

    /// Registers a queued response carrying response headers (e.g. `Retry-After`).
    pub fn push_response_with_headers(
        &self,
        url_pattern: impl Into<String>,
        status: u16,
        body: impl Into<Vec<u8>>,
        headers: &[(&str, &str)],
    ) {
        let headers = headers
            .iter()
            .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
            .collect();
        let mut guard = self.routes.lock().unwrap();
        guard
            .entry(url_pattern.into())
            .or_default()
            .push(Ok(HttpResponse {
                status,
                body: body.into(),
                headers,
            }));
    }

    /// Registers a queued network failure for exact URL or URL substring match.
    pub fn push_error(&self, url_pattern: impl Into<String>, message: impl Into<String>) {
        let mut guard = self.routes.lock().unwrap();
        guard
            .entry(url_pattern.into())
            .or_default()
            .push(Err(message.into()));
    }

    pub fn recorded_urls(&self) -> Vec<String> {
        self.recorded_urls.lock().unwrap().clone()
    }

    pub fn recorded_requests(&self) -> Vec<MockRequest> {
        self.recorded_requests.lock().unwrap().clone()
    }
}

impl HttpTransport for MockHttpTransport {
    fn request(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
    ) -> Result<HttpResponse> {
        self.recorded_urls.lock().unwrap().push(url.to_string());
        self.recorded_requests.lock().unwrap().push(MockRequest {
            method,
            url: url.to_string(),
            headers: headers
                .iter()
                .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
                .collect(),
            body: body.map(<[u8]>::to_vec),
        });
        let mut guard = self.routes.lock().unwrap();

        if let Some(queue) = guard.get_mut(url) {
            if !queue.is_empty() {
                let item = if queue.len() > 1 {
                    queue.remove(0)
                } else {
                    queue[0].clone()
                };
                return item.map_err(|msg| GeoError::HttpError {
                    status: None,
                    url: url.to_string(),
                    message: msg,
                });
            }
        }

        // Fall back to longest matching substring pattern
        let mut best_key: Option<String> = None;
        for key in guard.keys() {
            if url.contains(key.as_str())
                && best_key.as_ref().is_none_or(|b| key.len() > b.len())
            {
                best_key = Some(key.clone());
            }
        }

        if let Some(key) = best_key {
            let queue = guard.get_mut(&key).unwrap();
            if !queue.is_empty() {
                let item = if queue.len() > 1 {
                    queue.remove(0)
                } else {
                    queue[0].clone()
                };
                return item.map_err(|msg| GeoError::HttpError {
                    status: None,
                    url: url.to_string(),
                    message: msg,
                });
            }
        }

        Err(GeoError::HttpError {
            status: Some(404),
            url: url.to_string(),
            message: "no mock response registered for URL".to_string(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn response_headers_are_split_from_body_across_redirect_hops() {
        let raw = b"HTTP/1.1 301 Moved Permanently\r\nLocation: /next\r\n\r\n\
HTTP/1.1 429 Too Many Requests\r\nRetry-After: 5\r\nContent-Type: text/plain\r\n\r\n\
{\"elements\":[]}";

        let (headers, body_start) = split_response_headers(raw);

        assert_eq!(headers.len(), 2);
        assert_eq!(&raw[body_start..], b"{\"elements\":[]}");
        let response = HttpResponse {
            status: 429,
            body: raw[body_start..].to_vec(),
            headers,
        };
        assert_eq!(response.header("retry-after"), Some("5"));
        assert_eq!(response.header("Retry-After"), Some("5"));
        assert_eq!(response.header("location"), None);
        assert_eq!(&response.body, b"{\"elements\":[]}");
    }

    #[test]
    fn header_blocks_separated_by_a_blank_line_keep_the_last_one() {
        let raw = b"HTTP/1.1 307 Temporary Redirect\r\nLocation: /final\r\n\r\n\
\r\nHTTP/1.1 200 OK\r\nContent-Length: 5\r\n\r\nbody";

        let (headers, body_start) = split_response_headers(raw);

        let response = HttpResponse {
            status: 200,
            body: raw[body_start..].to_vec(),
            headers,
        };
        assert_eq!(response.header("content-length"), Some("5"));
        assert_eq!(response.header("location"), None);
        assert_eq!(&response.body, b"body");
    }

    #[test]
    fn headerless_body_is_returned_untouched() {
        let (headers, body_start) = split_response_headers(b"{\"elements\":[]}");
        assert!(headers.is_empty());
        assert_eq!(body_start, 0);
    }

    #[test]
    fn default_user_agent_identifies_app_without_contact_details() {
        let ua = CurlHttpTransport::default().user_agent;
        assert_eq!(
            ua,
            format!("TerraCorsa/{} (https://terracorsa.org; AGPL-3.0-or-later)", env!("CARGO_PKG_VERSION"))
        );
        assert!(
            !ua.contains('@'),
            "User-Agent must not carry e-mail or personal data: {ua}"
        );
    }

    #[test]
    fn download_follows_307_redirect_and_writes_the_final_body() {
        let transport = MockHttpTransport::new();
        transport.push_response_with_headers(
            "https://example.org/region-latest.osm.pbf",
            307,
            "<html>moved</html>",
            &[(
                "Location",
                "https://example.org/region-260903.osm.pbf",
            )],
        );
        transport.push_response_with_headers(
            "https://example.org/region-260903.osm.pbf",
            200,
            b"PBF-BODY",
            &[("Content-Length", "8")],
        );

        let dir = tempfile::tempdir().unwrap();
        let dest = dir.path().join("region.osm.pbf.part");
        let seen = std::sync::Mutex::new(Vec::new());
        let progress = |done: u64, total: Option<u64>| {
            seen.lock().unwrap().push((done, total));
        };

        let outcome = transport
            .download_to_file(
                "https://example.org/region-latest.osm.pbf",
                &dest,
                0,
                &progress,
            )
            .unwrap();

        assert_eq!(outcome.status, 200);
        assert_eq!(
            outcome.final_url,
            "https://example.org/region-260903.osm.pbf"
        );
        assert_eq!(std::fs::read(&dest).unwrap(), b"PBF-BODY");
        assert_eq!(outcome.bytes_written, 8);
        assert_eq!(*seen.lock().unwrap(), vec![(8, Some(8))]);
        assert_eq!(
            transport.recorded_urls(),
            vec![
                "https://example.org/region-latest.osm.pbf".to_string(),
                "https://example.org/region-260903.osm.pbf".to_string(),
            ]
        );
    }

    #[test]
    fn download_resumes_a_partial_file_and_sends_a_range_header() {
        let transport = MockHttpTransport::new();
        transport.push_response_with_headers(
            "https://example.org/region.osm.pbf",
            206,
            b"567890",
            &[("Content-Length", "6")],
        );

        let dir = tempfile::tempdir().unwrap();
        let dest = dir.path().join("region.osm.pbf.part");
        std::fs::write(&dest, b"1234").unwrap();
        let progress = |_done: u64, _total: Option<u64>| {};

        let outcome = transport
            .download_to_file("https://example.org/region.osm.pbf", &dest, 4, &progress)
            .unwrap();

        assert_eq!(std::fs::read(&dest).unwrap(), b"1234567890");
        assert_eq!(outcome.bytes_written, 10);
        assert_eq!(outcome.content_length, Some(10));
        let recorded = transport.recorded_requests();
        assert_eq!(recorded.len(), 1);
        assert!(recorded[0]
            .headers
            .iter()
            .any(|(name, value)| name.eq_ignore_ascii_case("range") && value == "bytes=4-"));
    }

    #[test]
    fn curl_transfer_reports_progress_while_the_body_streams_in() {
        use std::io::Read;

        // A slow local server: no internet, but the transfer really takes several hundred ms.
        if Command::new("curl").arg("--version").output().is_err() {
            return;
        }
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut request = [0_u8; 1024];
            let _ = stream.read(&mut request);
            let body = vec![7_u8; 8192];
            let _ = stream.write_all(
                format!("HTTP/1.1 200 OK\r\nContent-Length: {}\r\n\r\n", body.len()).as_bytes(),
            );
            for chunk in body.chunks(1024) {
                let _ = stream.write_all(chunk);
                let _ = stream.flush();
                std::thread::sleep(Duration::from_millis(120));
            }
        });

        let dir = std::env::temp_dir().join(format!("tc_curl_progress_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let dest = dir.join("body.part");
        let seen: Arc<Mutex<Vec<u64>>> = Arc::new(Mutex::new(Vec::new()));
        let recorder = Arc::clone(&seen);
        let transport = CurlHttpTransport {
            connect_timeout: Duration::from_secs(5),
            max_time: Duration::from_secs(30),
            user_agent: "TerraCorsa-test".to_string(),
        };
        let file = transport
            .download_to_file(
                &format!("http://{addr}/region.osm.pbf"),
                &dest,
                0,
                &move |downloaded, _total| recorder.lock().unwrap().push(downloaded),
            )
            .expect("local transfer must succeed");
        server.join().unwrap();

        assert_eq!(file.status, 200);
        assert_eq!(file.bytes_written, 8192);
        let updates = seen.lock().unwrap().clone();
        assert!(
            updates.len() > 1,
            "the progress callback must fire while the body downloads, got {updates:?}"
        );
        assert!(
            updates.iter().any(|done| *done > 0 && *done < 8192),
            "expected an intermediate progress update, got {updates:?}"
        );
        assert_eq!(*updates.last().unwrap(), 8192);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn head_request_records_the_method_and_reads_content_length() {
        let transport = MockHttpTransport::new();
        transport.push_response_with_headers(
            "https://example.org/region.osm.pbf",
            200,
            Vec::new(),
            &[("Content-Length", "48203117")],
        );

        let resp = transport
            .request(HttpMethod::Head, "https://example.org/region.osm.pbf", None, &[])
            .unwrap();

        assert_eq!(resp.header("content-length"), Some("48203117"));
        assert_eq!(transport.recorded_requests()[0].method, HttpMethod::Head);
    }
}

