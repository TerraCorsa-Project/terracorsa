// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

use std::fmt;

use thiserror::Error;

use crate::providers::regions::catalog::RegionSuggestion;

/// Unified result alias for `terracorsa-core-geo`.
pub type Result<T> = std::result::Result<T, GeoError>;

/// Why one orthophoto request failed, kept to a short sentence: the user sees this, never the
/// HTML page a broken WMS/proxy sends back.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct OrthoFailure {
    /// Provider as the user knows it (`IGN`).
    pub provider: String,
    pub kind: OrthoFailureKind,
    /// HTTP status when the server answered one.
    pub status: Option<u16>,
    /// Attempts made against this URL (1 when the failure is not retried).
    pub attempts: u32,
}

/// Failure class of an orthophoto request, serialized as a stable tag for the UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OrthoFailureKind {
    /// The server answered an error status.
    Http,
    /// The connection or the transfer ran out of time.
    Timeout,
    /// Network failure without an HTTP status.
    Network,
    /// HTTP 200 whose body was not a JPEG or PNG (an XML/HTML error page).
    NotAnImage,
}

impl OrthoFailure {
    pub fn new(
        provider: impl Into<String>,
        kind: OrthoFailureKind,
        status: Option<u16>,
        attempts: u32,
    ) -> Self {
        Self {
            provider: provider.into(),
            kind,
            status,
            attempts,
        }
    }
}

impl fmt::Display for OrthoFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: ", self.provider)?;
        match self.kind {
            OrthoFailureKind::Http => match self.status {
                Some(status) => write!(f, "error {status}")?,
                None => write!(f, "error HTTP")?,
            },
            OrthoFailureKind::Timeout => write!(f, "tiempo agotado")?,
            OrthoFailureKind::Network => write!(f, "error de red")?,
            OrthoFailureKind::NotAnImage => write!(f, "respuesta que no es una imagen")?,
        }
        let word = if self.attempts == 1 {
            "intento"
        } else {
            "intentos"
        };
        write!(f, " tras {} {}", self.attempts, word)
    }
}

/// Errors returned by geospatial projection, parsing, and provider operations.
#[derive(Debug, Error)]
pub enum GeoError {
    #[error("invalid bounding box: {0}")]
    InvalidBbox(String),

    #[error("projection error: {0}")]
    ProjectionError(String),

    #[error("HTTP request failed for {url} (status {status:?}): {message}")]
    HttpError {
        status: Option<u16>,
        url: String,
        message: String,
    },

    /// The aerial photo could not be fetched even after the retries.
    #[error("{0}")]
    OrthoUnavailable(OrthoFailure),

    /// Every mirror failed for this box, in one query or tiled: what each one answered, and the
    /// one thing the user can do about it.
    #[error(
        "{}\n{}",
        describe_overpass_failures(.failures),
        describe_overpass_advice(.region)
    )]
    OverpassExhausted {
        /// One line per mirror or tile that failed, with the reason it gave.
        failures: Vec<String>,
        /// Region whose extract covers the box, when the cached catalogue knows one.
        region: Option<RegionSuggestion>,
    },

    #[error("failed to parse geospatial data: {0}")]
    ParseError(String),

    #[error("invalid elevation grid: {0}")]
    InvalidGrid(String),

    #[error("cache I/O error: {0}")]
    CacheIo(#[from] std::io::Error),

    #[error("JSON parse error: {0}")]
    JsonError(#[from] serde_json::Error),

    #[error("XML parse error: {0}")]
    XmlError(#[from] roxmltree::Error),

    #[error("unsupported region for provider: {0}")]
    UnsupportedRegion(String),

    #[error("the download was cancelled")]
    Cancelled,

    #[error("{}", describe_no_osm_data(region))]
    NoOsmData {
        /// Region the user could download to cover this area, when the catalog knows one.
        region: Option<RegionSuggestion>,
    },

    #[error("{}", describe_no_elevation_data(provider, reason))]
    NoElevationData {
        /// Elevation provider that was due to serve the DEM for this area.
        provider: String,
        /// Why it could not: no network, service down, or nothing in the disk cache.
        reason: String,
    },
}

/// Renders the "no data for this area" error, pointing at the exact download command.
fn describe_no_osm_data(region: &Option<RegionSuggestion>) -> String {
    match region {
        Some(suggestion) => suggestion.describe(),
        None => "No hay datos de OSM para esta zona y ninguna región descargada la cubre. \
                 Descarga una región con `terracorsa regions download <id>`; \
                 `terracorsa regions which <lat1,lon1,lat2,lon2>` te dice cuál."
            .to_string(),
    }
}

/// Renders the "no elevation data" error: which provider was due, why it failed and the one
/// explicit way to accept a flat track instead of silently getting one.
fn describe_no_elevation_data(provider: &str, reason: &str) -> String {
    format!(
        "Sin datos de relieve para esta zona: el proveedor «{provider}» no ha podido servir el DEM \
         ({reason}). Sin relieve la pista saldría plana, así que no se genera. Comprueba la \
         conexión y reinténtalo, o acéptalo a propósito con `--allow-flat`."
    )
}

/// Renders the per-mirror failure list as one sentence the app can show to the user.
fn describe_overpass_failures(failures: &[String]) -> String {
    if failures.is_empty() {
        return "no Overpass mirror was available".to_string();
    }
    format!("no Overpass mirror returned data — {}", failures.join("; "))
}

/// Renders what the user can do once every mirror has failed, naming the region when the cached
/// catalogue knows which one covers the box: the extract is the only way to build the stage that
/// does not depend on a server being free today.
fn describe_overpass_advice(region: &Option<RegionSuggestion>) -> String {
    match region {
        Some(suggestion) => {
            let size = suggestion
                .human_size()
                .map(|size| format!(" ({size})"))
                .unwrap_or_default();
            format!(
                "Reinténtalo más tarde, o pásala a disco una vez y construye sin conexión: esta \
                 zona está en {}{size} — `terracorsa regions download {}`.",
                suggestion.name, suggestion.id
            )
        }
        None => "Reinténtalo más tarde, o pasa la zona a disco una vez: `terracorsa regions which \
                 <lat1,lon1,lat2,lon2>` dice qué región la cubre y `terracorsa regions download \
                 <id>` la guarda, tras lo cual la construcción ya no necesita Overpass."
            .to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn exhausted(region: Option<RegionSuggestion>) -> GeoError {
        GeoError::OverpassExhausted {
            failures: vec!["mirror: HTTP 502".to_string()],
            region,
        }
    }

    #[test]
    fn a_failed_overpass_fetch_says_which_mirror_said_what_and_what_to_do() {
        let message = exhausted(None).to_string();
        assert!(message.contains("mirror: HTTP 502"), "{message}");
        assert!(
            message.contains("regions which") && message.contains("regions download"),
            "the error has to name the way out, not only the mirror that failed: {message}"
        );
    }

    #[test]
    fn the_advice_names_the_extract_that_covers_the_box_when_it_is_known() {
        let suggestion = RegionSuggestion {
            id: "somewhere/north".to_string(),
            name: "Somewhere North".to_string(),
            size_bytes: Some(13 * 1_048_576),
        };
        let message = exhausted(Some(suggestion)).to_string();
        assert!(
            message.contains("`terracorsa regions download somewhere/north`"),
            "the exact command must be there: {message}"
        );
        assert!(message.contains("Somewhere North"), "{message}");
    }
}
