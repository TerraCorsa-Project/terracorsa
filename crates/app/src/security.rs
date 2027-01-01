// SPDX-License-Identifier: AGPL-3.0-or-later

//! Guards for the local HTTP server: only the app's own page may drive `/api/*`.
//!
//! The server listens on `127.0.0.1:<port>`, so any page open in the user's browser can
//! reach it. Every request must therefore prove where it comes from: a `Host` that is the
//! app's own loopback authority (which also stops DNS rebinding), an `Origin` of the app's
//! own page whenever the browser sends one, and — on `/api/*` — the session token that the
//! page the app serves carries in a `<meta>` tag.

use crate::http::HttpRequest;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// Header the served page adds to every `/api/*` request it makes. Lowercase because request
/// header names are stored that way.
pub const TOKEN_HEADER: &str = "x-terracorsa-token";

/// Placeholder `index.html` carries in its token `<meta>`; replaced when the page is served.
pub const INDEX_TOKEN_PLACEHOLDER: &str = "__TERRACORSA_API_TOKEN__";

/// Query parameter the CSP live script uses, since it cannot set headers.
const TOKEN_QUERY_PARAM: &str = "token";

/// Name of the persisted file holding the token the CSP live script carries.
const DAEMON_TOKEN_FILE: &str = "csp_daemon_token";

/// What a request has to prove before it is answered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Access {
    /// Static assets and the preview textures the page loads by URL: only the `Host` check.
    HostOnly,
    /// Every other `/api/*` route: the session token as well.
    Session,
    /// The read-only live routes, which the in-game CSP script calls without headers.
    SessionOrDaemonToken,
}

fn access_for(path: &str) -> Access {
    match path {
        "/" | "/index.html" | "/app.js" | "/style.css" => Access::HostOnly,
        // Loaded as `<img src>` / texture URLs by the 3D preview, which cannot carry headers.
        "/api/preview/texture" => Access::HostOnly,
        "/api/live/cell" | "/api/live/status" => Access::SessionOrDaemonToken,
        path if path.starts_with("/api/") => Access::Session,
        _ => Access::HostOnly,
    }
}

/// Token of this run, handed to the page when it is served. It is never written to disk, so a
/// page from another run cannot reuse it.
pub fn session_token() -> &'static str {
    static TOKEN: OnceLock<String> = OnceLock::new();
    TOKEN.get_or_init(random_hex)
}

/// Token the CSP live script carries in the track's `extension/lua` config. It outlives the
/// run, so a track built today keeps streaming after the app is restarted.
pub fn daemon_token() -> &'static str {
    static TOKEN: OnceLock<String> = OnceLock::new();
    TOKEN.get_or_init(|| load_or_create_daemon_token(crate::regions::global().config_dir()))
}

fn daemon_token_path(config_dir: &Path) -> PathBuf {
    config_dir.join(DAEMON_TOKEN_FILE)
}

fn load_or_create_daemon_token(config_dir: &Path) -> String {
    let path = daemon_token_path(config_dir);
    if let Ok(existing) = std::fs::read_to_string(&path) {
        let trimmed = existing.trim();
        if is_token(trimmed) {
            return trimmed.to_string();
        }
    }
    let fresh = random_hex();
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    if std::fs::write(&path, &fresh).is_ok() {
        restrict_permissions(&path);
    }
    fresh
}

/// Only the owner may read the token; on Windows the file already lives in the user profile.
fn restrict_permissions(path: &Path) {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600));
    }
    #[cfg(not(unix))]
    let _ = path;
}

fn is_token(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|b| b.is_ascii_hexdigit())
}

fn random_hex() -> String {
    use std::fmt::Write as _;
    let mut bytes = [0u8; 32];
    getrandom::fill(&mut bytes).expect("the system random generator is unavailable");
    let mut out = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        let _ = write!(out, "{byte:02x}");
    }
    out
}

/// Compares two tokens without stopping at the first differing byte.
fn same_token(given: &str, expected: &str) -> bool {
    if given.len() != expected.len() {
        return false;
    }
    given
        .bytes()
        .zip(expected.bytes())
        .fold(0u8, |acc, (a, b)| acc | (a ^ b))
        == 0
}

/// The authorities a request may claim: the loopback names the app is reachable by.
fn allowed_authorities(local: Option<SocketAddr>) -> Vec<String> {
    let Some(local) = local else {
        return Vec::new();
    };
    let port = local.port();
    let mut authorities = vec![format!("127.0.0.1:{port}"), format!("localhost:{port}")];
    if local.ip().is_ipv6() {
        authorities.push(format!("[::1]:{port}"));
    }
    authorities
}

fn query_token(req: &HttpRequest) -> Option<String> {
    crate::decode_query_param(&req.query, TOKEN_QUERY_PARAM)
}

/// Decides whether a request may be answered at all.
pub fn authorize(req: &HttpRequest, local: Option<SocketAddr>) -> bool {
    let authorities = allowed_authorities(local);

    let Some(host) = req.headers.get("host") else {
        return false;
    };
    if !authorities.iter().any(|a| a.eq_ignore_ascii_case(host)) {
        return false;
    }

    if let Some(origin) = req.headers.get("origin") {
        let own = authorities
            .iter()
            .map(|a| format!("http://{a}"))
            .any(|a| a.eq_ignore_ascii_case(origin));
        if !own {
            return false;
        }
    }

    let page_token_ok = |req: &HttpRequest| {
        req.headers
            .get(TOKEN_HEADER)
            .is_some_and(|given| same_token(given, session_token()))
    };

    match access_for(&req.path) {
        Access::HostOnly => true,
        Access::Session => page_token_ok(req),
        Access::SessionOrDaemonToken => {
            page_token_ok(req)
                || query_token(req).is_some_and(|given| same_token(&given, daemon_token()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    fn request(path: &str, headers: &[(&str, &str)]) -> HttpRequest {
        let (path, query) = match path.split_once('?') {
            Some((p, q)) => (p.to_string(), q.to_string()),
            None => (path.to_string(), String::new()),
        };
        HttpRequest {
            method: "GET".to_string(),
            path,
            query,
            headers: headers
                .iter()
                .map(|(k, v)| (k.to_ascii_lowercase(), v.to_string()))
                .collect::<HashMap<_, _>>(),
            body: Vec::new(),
        }
    }

    fn local() -> Option<SocketAddr> {
        "127.0.0.1:41077".parse().ok()
    }

    #[test]
    fn only_the_apps_own_authority_is_accepted() {
        let authorities = allowed_authorities(local());
        assert!(authorities.contains(&"127.0.0.1:41077".to_string()));
        assert!(authorities.contains(&"localhost:41077".to_string()));
        assert!(!authorize(
            &request("/api/info", &[("host", "127.0.0.1:41077")]),
            local()
        ));
        assert!(authorize(
            &request("/", &[("host", "127.0.0.1:41077")]),
            local()
        ));
        assert!(authorize(
            &request("/app.js", &[("host", "localhost:41077")]),
            local()
        ));
        assert!(!authorize(
            &request("/", &[("host", "atacante.example")]),
            local()
        ));
        assert!(!authorize(
            &request("/", &[("host", "127.0.0.1:41078")]),
            local()
        ));
        assert!(!authorize(&request("/", &[]), local()));
    }

    #[test]
    fn a_foreign_origin_is_refused() {
        let host = "127.0.0.1:41077";
        let own = format!("http://{host}");
        assert!(authorize(
            &request("/", &[("host", "127.0.0.1:41077"), ("origin", &own)]),
            local()
        ));
        assert!(!authorize(
            &request(
                "/",
                &[
                    ("host", "127.0.0.1:41077"),
                    ("origin", "http://atacante.example")
                ]
            ),
            local()
        ));
    }

    #[test]
    fn only_the_read_only_live_routes_accept_a_query_token() {
        assert_eq!(access_for("/api/live/cell"), Access::SessionOrDaemonToken);
        assert_eq!(access_for("/api/live/status"), Access::SessionOrDaemonToken);
        assert_eq!(access_for("/api/build"), Access::Session);
        assert_eq!(access_for("/api/install"), Access::Session);
        assert_eq!(access_for("/api/window/close"), Access::Session);
        assert_eq!(access_for("/api/preview/texture"), Access::HostOnly);
        assert_eq!(access_for("/"), Access::HostOnly);
    }

    #[test]
    fn tokens_are_compared_exactly() {
        assert!(same_token("abc", "abc"));
        assert!(!same_token("abc", "abd"));
        assert!(!same_token("ab", "abc"));
        assert!(is_token(&random_hex()));
        assert_eq!(random_hex().len(), 64);
        assert_ne!(random_hex(), random_hex());
    }
}
