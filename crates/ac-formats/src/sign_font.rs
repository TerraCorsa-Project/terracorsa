// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Official sign typeface and the per-country sign kit.
//!
//! TerraCorsa draws every sign in code with the official typeface; it never ships a PNG or an
//! SVG of a third party's sign. The Spanish typeface is *Carretera Convencional* (CCRIGE),
//! published under the SIL Open Font License 1.1. The font is not part of the repository: it is
//! downloaded on first use from a pinned commit, checked against the SHA-256 below and stored in
//! the user texture cache next to its licence, like the photographic textures.
//!
//! Adding another country means adding one [`SignStyle`] row to [`SIGN_STYLES`]. Spain is the
//! only one implemented today; every other `traffic_sign=XX:` code falls back to it and the
//! caller is told about the fallback.

use std::io;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

use ab_glyph::{Font, FontVec, PxScale, ScaleFont};
use sha2::{Digest, Sha256};

/// Pinned commit of `swaree/CCRIGE` used for the font and its licence.
pub const CCRIGE_COMMIT: &str = "76cecc5140797aa2777c5aaf42a1b208c40a7aef";

/// `curl` without a console window: on Windows every child process of the GUI app
/// otherwise flashes a `cmd` window while the font downloads.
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

/// Raw URL of `CCRIGE.otf` at [`CCRIGE_COMMIT`].
pub const CCRIGE_FONT_URL: &str = "https://raw.githubusercontent.com/swaree/CCRIGE/76cecc5140797aa2777c5aaf42a1b208c40a7aef/CCRIGE.otf";

/// Raw URL of the SIL OFL 1.1 licence at [`CCRIGE_COMMIT`].
pub const CCRIGE_LICENSE_URL: &str = "https://raw.githubusercontent.com/swaree/CCRIGE/76cecc5140797aa2777c5aaf42a1b208c40a7aef/LICENSE";

/// SHA-256 of `CCRIGE.otf` at the pinned commit.
pub const CCRIGE_FONT_SHA256: &str =
    "37a9c4e367bb183adda2a0c8ef2e2de58bad18d4bff90ea9e2883b100041fc0d";

/// SHA-256 of the SIL OFL 1.1 `LICENSE` at the pinned commit.
pub const CCRIGE_LICENSE_SHA256: &str =
    "e055b9e0c26e38e7f6f8badc775ce8619f90921a81328cec304da5d36e8825d1";

/// Attribution line shown with the textures and written next to the font.
pub const SIGN_FONT_ATTRIBUTION: &str =
    "Sign typeface: Carretera Convencional (CCRIGE) — SIL Open Font License 1.1 — https://github.com/swaree/CCRIGE";

/// Proportions and colours of one country's sign kit.
///
/// The values come from the Spanish *Catálogo oficial de señales de la circulación y marcas
/// viales* (Real Decreto 465/2025, BOE-A-2025-12199, anexo I). An R-301 is a 900 mm circle on a
/// conventional road; the catalogue drawing gives a red ring of about 0,137 D (inner radius
/// 0,745 of the outer one) and digits about 0,33 D tall.
#[derive(Debug, Clone, Copy)]
pub struct SignStyle {
    /// ISO 3166-1 alpha-2 code this row describes.
    pub country: &'static str,
    /// Pinned font URL.
    pub font_url: &'static str,
    /// SHA-256 of the font bytes.
    pub font_sha256: &'static str,
    /// Pinned licence URL.
    pub licence_url: &'static str,
    /// SHA-256 of the licence bytes.
    pub licence_sha256: &'static str,
    /// Outer radius of the R-301 red disc as a fraction of the cell half-size.
    pub ring_outer: f32,
    /// Inner radius of the red ring as a fraction of the outer radius.
    pub ring_inner: f32,
    /// Digit size of a two-digit speed sign as a fraction of the cell (font size, in em).
    /// CCRIGE ink is about 0,41 em tall, so 0,78 gives the 0,32 D digit of the catalogue.
    pub speed_font_2: f32,
    /// Digit size of a three-digit speed sign as a fraction of the cell (font size, in em).
    pub speed_font_3: f32,
    /// `STOP` letter size as a fraction of the cell (font size, in em).
    pub stop_font: f32,
    /// Red used by the ring, `STOP` and the S-510 stripe.
    pub red: [u8; 4],
    /// Blue used by the information plates and the chevron boards.
    pub blue: [u8; 4],
}

/// Spanish kit, the first and only one implemented.
pub const SPAIN_SIGN_STYLE: SignStyle = SignStyle {
    country: "ES",
    font_url: CCRIGE_FONT_URL,
    font_sha256: CCRIGE_FONT_SHA256,
    licence_url: CCRIGE_LICENSE_URL,
    licence_sha256: CCRIGE_LICENSE_SHA256,
    ring_outer: 0.97,
    ring_inner: 0.745,
    speed_font_2: 0.78,
    speed_font_3: 0.62,
    stop_font: 0.50,
    red: [186, 20, 26, 255],
    blue: [18, 68, 134, 255],
};

/// Every implemented country kit. Only `ES` for now; the rest of the world falls back to it.
pub const SIGN_STYLES: [SignStyle; 1] = [SPAIN_SIGN_STYLE];

/// Returns the kit for `code` and whether it is a fallback (`true` outside the table).
pub fn sign_style_for_country(code: &str) -> (&'static SignStyle, bool) {
    let code = code.trim().to_ascii_uppercase();
    match SIGN_STYLES.iter().find(|style| style.country == code) {
        Some(style) => (style, false),
        None => (&SPAIN_SIGN_STYLE, true),
    }
}

/// Country prefix of an OSM `traffic_sign` value (`ES:R301` -> `ES`), if it carries one.
pub fn country_code_from_traffic_sign(kind: &str) -> Option<&str> {
    let (prefix, rest) = kind.split_once(':')?;
    if rest.is_empty() || prefix.len() != 2 || !prefix.chars().all(|c| c.is_ascii_alphabetic()) {
        return None;
    }
    Some(prefix)
}

/// A rasterized line of text, cropped to the ink and with one coverage byte per pixel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TextMask {
    pub width: u32,
    pub height: u32,
    pub coverage: Vec<u8>,
}

/// Error returned when the official typeface cannot be obtained.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SignFontError {
    /// The font is in the cache but its bytes do not match the pinned SHA-256.
    CacheCorrupted { path: PathBuf, expected: String, found: String },
    /// Download or licence fetch failed.
    DownloadFailed { detail: String, cache_hint: PathBuf },
    /// The downloaded bytes are not a font ab_glyph can parse.
    InvalidFont(String),
}

impl std::fmt::Display for SignFontError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::CacheCorrupted { path, expected, found } => write!(
                f,
                "La tipografía de señales de la caché está dañada ({path}). Se esperaba SHA-256 \
                 {expected} y se encontró {found}. Borra el fichero y vuelve a exportar. / The \
                 cached sign typeface is damaged ({path}). Expected SHA-256 {expected}, found \
                 {found}. Delete the file and export again.",
                path = path.display()
            ),
            Self::DownloadFailed { detail, cache_hint } => write!(
                f,
                "No se pudo descargar la tipografía oficial de señales CCRIGE: {detail}. \
                 Comprueba la conexión y vuelve a exportar, o copia CCRIGE.otf y su LICENSE en \
                 {}. / Could not download the official CCRIGE sign typeface: {detail}. Check \
                 the connection and export again, or copy CCRIGE.otf and its LICENSE to {}.",
                cache_hint.display(),
                cache_hint.display()
            ),
            Self::InvalidFont(detail) => write!(
                f,
                "La tipografía CCRIGE no es válida: {detail}. / The CCRIGE typeface is not \
                 valid: {detail}."
            ),
        }
    }
}

impl std::error::Error for SignFontError {}

impl From<SignFontError> for crate::AcFormatsError {
    fn from(value: SignFontError) -> Self {
        crate::AcFormatsError::SignFontUnavailable(value.to_string())
    }
}

/// A parsed typeface ready to rasterize sign labels.
#[derive(Debug)]
pub struct SignFont {
    font: FontVec,
}

/// What loading the official typeface cost, for the run journal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignFontLoad {
    /// Wall time of the whole load: a download the first time, a disk read afterwards.
    pub elapsed_ms: u64,
    /// Bytes of the typeface itself.
    pub bytes: u64,
    /// True when the typeface came from the network instead of a local copy.
    pub from_network: bool,
}

static TEST_FONT: OnceLock<Vec<u8>> = OnceLock::new();
static LAST_LOAD: OnceLock<std::sync::Mutex<Option<SignFontLoad>>> = OnceLock::new();

fn last_load() -> &'static std::sync::Mutex<Option<SignFontLoad>> {
    LAST_LOAD.get_or_init(|| std::sync::Mutex::new(None))
}

fn remember_load(started: std::time::Instant, bytes: usize, from_network: bool) {
    let load = SignFontLoad {
        elapsed_ms: started.elapsed().as_millis() as u64,
        bytes: bytes as u64,
        from_network,
    };
    if let Ok(mut slot) = last_load().lock() {
        *slot = Some(load);
    }
}

/// Takes the last typeface load of this process, once: the run journal writes one line per load.
///
/// The embedded font the tests install never records anything, so a test build leaves no
/// download in the journal.
pub fn take_last_sign_font_load() -> Option<SignFontLoad> {
    last_load().lock().ok().and_then(|mut slot| slot.take())
}

/// Bytes of the small self-made font used by the tests. It is not CCRIGE: it only exists so the
/// atlas can be rasterized offline in tests, and it leaves the production path untouched.
pub fn test_sign_font_bytes() -> &'static [u8] {
    include_bytes!("sign_font/testdata/sign_test_font.ttf")
}

/// Installs the test font for the current process. Tests call it before generating the atlas;
/// production never does, so the pinned CCRIGE download remains the only real path.
pub fn install_test_sign_font() {
    let _ = TEST_FONT.set(test_sign_font_bytes().to_vec());
}

impl SignFont {
    /// Loads the official typeface, downloading it on first use.
    pub fn load() -> Result<Self, SignFontError> {
        if cfg!(feature = "test-font") {
            return Self::from_bytes(test_sign_font_bytes().to_vec());
        }
        if let Some(bytes) = TEST_FONT.get() {
            return Self::from_bytes(bytes.clone());
        }
        let dir = sign_font_dir();
        let font_path = dir.join("CCRIGE.otf");
        let licence_path = dir.join("CCRIGE-LICENSE.txt");
        let started = std::time::Instant::now();
        if font_path.is_file() {
            let bytes = std::fs::read(&font_path).map_err(|err| SignFontError::DownloadFailed {
                detail: err.to_string(),
                cache_hint: dir.clone(),
            })?;
            verify_sha256(&bytes, CCRIGE_FONT_SHA256).map_err(|(expected, found)| {
                SignFontError::CacheCorrupted {
                    path: font_path.clone(),
                    expected,
                    found,
                }
            })?;
            if !licence_path.is_file() {
                let licence = fetch_bytes(CCRIGE_LICENSE_URL, &dir)?;
                verify_sha256(&licence, CCRIGE_LICENSE_SHA256).map_err(|(expected, found)| {
                    SignFontError::CacheCorrupted {
                        path: licence_path.clone(),
                        expected,
                        found,
                    }
                })?;
                write_atomic(&licence_path, &licence).map_err(|err| {
                    SignFontError::DownloadFailed {
                        detail: err.to_string(),
                        cache_hint: dir.clone(),
                    }
                })?;
            }
            remember_load(started, bytes.len(), false);
            return Self::from_bytes(bytes);
        }

        let font = fetch_bytes(CCRIGE_FONT_URL, &dir)?;
        verify_sha256(&font, CCRIGE_FONT_SHA256).map_err(|(expected, found)| {
            SignFontError::CacheCorrupted {
                path: font_path.clone(),
                expected,
                found,
            }
        })?;
        let licence = fetch_bytes(CCRIGE_LICENSE_URL, &dir)?;
        verify_sha256(&licence, CCRIGE_LICENSE_SHA256).map_err(|(expected, found)| {
            SignFontError::CacheCorrupted {
                path: licence_path.clone(),
                expected,
                found,
            }
        })?;
        write_atomic(&font_path, &font).map_err(|err| SignFontError::DownloadFailed {
            detail: err.to_string(),
            cache_hint: dir.clone(),
        })?;
        write_atomic(&licence_path, &licence).map_err(|err| SignFontError::DownloadFailed {
            detail: err.to_string(),
            cache_hint: dir.clone(),
        })?;
        remember_load(started, font.len(), true);
        Self::from_bytes(font)
    }

    /// Parses font bytes directly (tests and embedded callers).
    pub fn from_bytes(bytes: Vec<u8>) -> Result<Self, SignFontError> {
        let font = FontVec::try_from_vec(bytes)
            .map_err(|err| SignFontError::InvalidFont(err.to_string()))?;
        Ok(Self { font })
    }

    /// Rasterizes `text` at `px_height` pixels, cropped to the ink and anti-aliased.
    pub fn render_text(&self, text: &str, px_height: f32) -> Option<TextMask> {
        let scale = PxScale::from(px_height.max(4.0));
        let scaled = self.font.as_scaled(scale);
        let ascent = scaled.ascent();
        let mut cursor = 0.0_f32;
        let mut previous = None;
        let mut outlines = Vec::new();
        for ch in text.chars() {
            let id = self.font.glyph_id(ch);
            if let Some(prev) = previous {
                cursor += scaled.kern(prev, id);
            }
            let glyph = id.with_scale_and_position(scale, ab_glyph::point(cursor, ascent));
            if let Some(outline) = self.font.outline_glyph(glyph) {
                outlines.push(outline);
            }
            cursor += scaled.h_advance(id);
            previous = Some(id);
        }
        if outlines.is_empty() {
            return None;
        }
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for outline in &outlines {
            let bounds = outline.px_bounds();
            min_x = min_x.min(bounds.min.x);
            min_y = min_y.min(bounds.min.y);
            max_x = max_x.max(bounds.max.x);
            max_y = max_y.max(bounds.max.y);
        }
        let width = (max_x - min_x).ceil().max(1.0) as u32;
        let height = (max_y - min_y).ceil().max(1.0) as u32;
        let mut coverage = vec![0_u8; (width * height) as usize];
        for outline in &outlines {
            let bounds = outline.px_bounds();
            outline.draw(|x, y, value| {
                let px = bounds.min.x + x as f32 - min_x;
                let py = bounds.min.y + y as f32 - min_y;
                if px < 0.0 || py < 0.0 || px >= width as f32 || py >= height as f32 {
                    return;
                }
                let index = py as usize * width as usize + px as usize;
                let value = (value.clamp(0.0, 1.0) * 255.0).round() as u8;
                coverage[index] = coverage[index].max(value);
            });
        }
        Some(TextMask {
            width,
            height,
            coverage,
        })
    }
}

fn sign_font_dir() -> PathBuf {
    let base = std::env::var_os("TERRACORSA_CACHE_DIR")
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            dirs::cache_dir().map(|dir| {
                let dir = dir.join("terracorsa");
                if cfg!(windows) {
                    dir.join("cache")
                } else {
                    dir
                }
            })
        })
        .unwrap_or_else(|| std::env::temp_dir().join("terracorsa_geo_cache"));
    base.join("textures").join("fonts")
}

fn fetch_bytes(url: &str, cache_dir: &Path) -> Result<Vec<u8>, SignFontError> {
    let temp = cache_dir.join(format!(
        ".download-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos())
    ));
    if let Some(parent) = temp.parent() {
        std::fs::create_dir_all(parent).map_err(|err| SignFontError::DownloadFailed {
            detail: err.to_string(),
            cache_hint: cache_dir.to_path_buf(),
        })?;
    }
    let output = curl_command()
        .arg("-fsSL")
        .arg("--max-time")
        .arg("60")
        .arg("-o")
        .arg(&temp)
        .arg(url)
        .output()
        .map_err(|err| SignFontError::DownloadFailed {
            detail: err.to_string(),
            cache_hint: cache_dir.to_path_buf(),
        })?;
    if !output.status.success() {
        let _ = std::fs::remove_file(&temp);
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(SignFontError::DownloadFailed {
            detail: format!("{url}: {stderr}").trim().to_string(),
            cache_hint: cache_dir.to_path_buf(),
        });
    }
    let bytes = std::fs::read(&temp).map_err(|err| SignFontError::DownloadFailed {
        detail: err.to_string(),
        cache_hint: cache_dir.to_path_buf(),
    })?;
    let _ = std::fs::remove_file(&temp);
    Ok(bytes)
}

fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let temp = path.with_extension("tmp");
    std::fs::write(&temp, bytes)?;
    std::fs::rename(&temp, path)
}

fn verify_sha256(bytes: &[u8], expected: &str) -> Result<(), (String, String)> {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    let found = hasher
        .finalize()
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect::<String>();
    if found == expected {
        Ok(())
    } else {
        Err((expected.to_string(), found))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spain_is_the_implemented_kit_and_other_countries_fall_back() {
        let (spain, fallback) = sign_style_for_country("es");
        assert!(!fallback);
        assert_eq!(spain.country, "ES");
        assert_eq!(spain.font_sha256, CCRIGE_FONT_SHA256);
        let (other, fallback) = sign_style_for_country("FR");
        assert!(fallback, "France is not implemented yet");
        assert_eq!(other.country, "ES");
    }

    #[test]
    fn the_country_prefix_comes_from_the_traffic_sign_code() {
        assert_eq!(country_code_from_traffic_sign("ES:R301"), Some("ES"));
        assert_eq!(country_code_from_traffic_sign("FR:A7"), Some("FR"));
        assert_eq!(country_code_from_traffic_sign("R301"), None);
        assert_eq!(country_code_from_traffic_sign("ES:"), None);
    }

    #[test]
    fn a_download_failure_explains_what_to_do_in_spanish_and_english() {
        let error = SignFontError::DownloadFailed {
            detail: "timeout".into(),
            cache_hint: PathBuf::from("/tmp/terracorsa/textures/fonts"),
        };
        let text = error.to_string();
        assert!(text.contains("No se pudo descargar la tipografía oficial"));
        assert!(text.contains("Could not download the official CCRIGE"));
        assert!(text.contains("CCRIGE.otf"));
        assert!(text.contains("/tmp/terracorsa/textures/fonts"));
    }

    #[test]
    fn a_font_load_is_remembered_once_with_its_duration() {
        let started = std::time::Instant::now()
            .checked_sub(std::time::Duration::from_millis(1_200))
            .expect("an instant 1.2 s ago");
        remember_load(started, 40 * 1024, true);
        let load = take_last_sign_font_load().expect("the load is remembered");
        assert_eq!(load.bytes, 40 * 1024);
        assert!(load.from_network, "a first download comes from the network");
        assert!(
            load.elapsed_ms >= 1_200,
            "the load is timed: {} ms",
            load.elapsed_ms
        );
        assert!(
            take_last_sign_font_load().is_none(),
            "one load is reported once, so the journal does not repeat it"
        );
    }

    #[test]
    fn the_test_font_rasterizes_filled_glyphs() {
        let font = SignFont::from_bytes(test_sign_font_bytes().to_vec()).expect("test font");
        let mask = font.render_text("90", 48.0).expect("digits");
        assert!(mask.width > 20 && mask.height > 20);
        let opaque = mask.coverage.iter().filter(|v| **v > 128).count();
        let fraction = opaque as f32 / mask.coverage.len() as f32;
        assert!(
            fraction > 0.45,
            "the glyphs have to be filled, not stroked (opaque fraction {fraction:.2})"
        );
    }
}
