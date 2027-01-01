// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The text code that carries a track from one person to another: the mode, the points (or the
//! free roam box) and the few settings that belong to the route. One line of plain text that fits
//! in a chat message, read back without asking any server.
//!
//! ```text
//! terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310
//! terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470;40.17000,-5.41600
//! terracorsa:v1/libre/40.16504,-5.62905,40.20430,-5.41208
//! terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310?nombre=Mi%20tramo&estilo=carretera
//! ```
//!
//! Coordinates carry five decimals (about one metre). The version sits in the path from the first
//! day, so a later format can be told apart instead of read wrong.

use std::fmt;

use crate::engine::RouteStyle;

/// Every code starts with this.
pub const CODE_PREFIX: &str = "terracorsa:";
/// Format version written by [`TrackCode::encode`].
pub const CODE_VERSION: u32 = 1;
/// A circuit whose first and last point are further apart than this does not close.
pub const CIRCUIT_CLOSE_TOLERANCE_M: f64 = 5.0;
/// Spacing a GPX trace is sampled at when it is turned into stage points.
pub const GPX_SAMPLE_SPACING_M: f64 = 400.0;

/// Which mode the code describes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodeMode {
    /// Rally A-B: the points are the stage in order.
    Stage,
    /// Closed circuit: the last point repeats the first one.
    Circuit,
    /// Free Roam: what the code carries is the box, not a line.
    FreeRoam,
}

impl CodeMode {
    /// Name of the mode as the code spells it.
    pub fn wire(self) -> &'static str {
        match self {
            Self::Stage => "tramo",
            Self::Circuit => "circuito",
            Self::FreeRoam => "libre",
        }
    }

    /// Mode a code segment names, English aliases included.
    pub fn from_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "tramo" | "stage" | "rally" => Some(Self::Stage),
            "circuito" | "circuit" | "loop" => Some(Self::Circuit),
            "libre" | "freeroam" | "free-roam" | "free" => Some(Self::FreeRoam),
            _ => None,
        }
    }
}

/// What a code carries.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackCode {
    /// Rally A-B, closed circuit or free roam.
    pub mode: CodeMode,
    /// Points `[lat, lon]` in order, for `Stage` and `Circuit`. Empty for `FreeRoam`.
    pub points: Vec<[f64; 2]>,
    /// `[min_lat, min_lon, max_lat, max_lon]` of a free roam zone.
    pub bbox: Option<[f64; 4]>,
    /// Name the sender gave the track.
    pub name: Option<String>,
    /// Resource profile (`low`, `medium`, `fast`).
    pub profile: Option<String>,
    /// Route style the sender used.
    pub style: Option<RouteStyle>,
    /// What the reader has to be told about the code, never a silent fix.
    pub warnings: Vec<CodeWarning>,
}

impl TrackCode {
    /// A code for a rally A-B route.
    pub fn stage(points: Vec<[f64; 2]>) -> Self {
        Self {
            mode: CodeMode::Stage,
            points,
            bbox: None,
            name: None,
            profile: None,
            style: None,
            warnings: Vec::new(),
        }
    }

    /// The code as the text one person sends another.
    pub fn encode(&self) -> String {
        encode_code(self)
    }

    /// Reads a code back. Surrounding whitespace and line breaks are ignored.
    pub fn parse(text: &str) -> Result<Self, CodeError> {
        parse_code(text)
    }

    /// Box a build needs for this code: the free roam box, or the padded box of the points.
    pub fn build_bbox(&self) -> Option<[f64; 4]> {
        match self.mode {
            CodeMode::FreeRoam => self.bbox,
            CodeMode::Stage | CodeMode::Circuit => padded_bbox(&self.points),
        }
    }
}

/// Something the reader of a code is told, so nothing is fixed behind their back.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CodeWarning {
    /// A circuit whose first and last point are not the same place.
    CircuitNotClosed { gap_m: u32 },
}

impl CodeWarning {
    /// The warning in Spanish.
    pub fn spanish(&self) -> String {
        match self {
            Self::CircuitNotClosed { gap_m } => format!(
                "el circuito no cierra: el primer y el último punto están a {gap_m} m; se cierra con el primero"
            ),
        }
    }

    /// The warning in English.
    pub fn english(&self) -> String {
        match self {
            Self::CircuitNotClosed { gap_m } => format!(
                "the circuit does not close: the first and last point are {gap_m} m apart; it is closed with the first"
            ),
        }
    }
}

/// Why a text is not a code.
#[derive(Debug, Clone, PartialEq)]
pub enum CodeError {
    /// The text does not start with `terracorsa:`.
    MissingPrefix,
    /// A version this build does not read.
    UnknownVersion(String),
    /// Neither `tramo`, `circuito` nor `libre`.
    UnknownMode(String),
    /// The mode is not followed by `/` and a payload.
    MissingPayload,
    /// Fewer points than the mode needs.
    TooFewPoints { mode: CodeMode, found: usize },
    /// A point that is not `lat,lon`.
    BadPoint(String),
    /// A coordinate outside its range.
    OutOfRange { lat: f64, lon: f64 },
    /// A free roam box that is not `min_lat,min_lon,max_lat,max_lon`.
    BadBox(String),
    /// A box whose corners are the wrong way round.
    EmptyBox,
    /// A profile this build does not know.
    UnknownProfile(String),
    /// A style this build does not know.
    UnknownStyle(String),
}

impl CodeError {
    /// The error in Spanish.
    pub fn spanish(&self) -> String {
        match self {
            Self::MissingPrefix => {
                "el texto no es un código de TerraCorsa: debe empezar por «terracorsa:»".to_string()
            }
            Self::UnknownVersion(version) => format!(
                "versión del código no soportada: «{version}» (esta versión lee v{CODE_VERSION})"
            ),
            Self::UnknownMode(mode) => format!(
                "modo desconocido «{mode}»: se esperaba tramo, circuito o libre"
            ),
            Self::MissingPayload => {
                "al modo del código le falta la barra y los puntos o la caja".to_string()
            }
            Self::TooFewPoints { mode, found } => format!(
                "faltan puntos para un {}: hay {found} y hacen falta al menos {}",
                match mode {
                    CodeMode::Stage => "tramo",
                    CodeMode::Circuit => "circuito",
                    CodeMode::FreeRoam => "libre",
                },
                match mode {
                    CodeMode::Stage => 2,
                    CodeMode::Circuit => 3,
                    CodeMode::FreeRoam => 1,
                }
            ),
            Self::BadPoint(point) => {
                format!("punto mal escrito «{point}»: se esperaba latitud,longitud")
            }
            Self::OutOfRange { lat, lon } => format!(
                "coordenada fuera de rango: {lat:.5},{lon:.5} (latitud -90..90, longitud -180..180)"
            ),
            Self::BadBox(box_) => format!(
                "caja mal escrita «{box_}»: se esperaba min_lat,min_lon,max_lat,max_lon"
            ),
            Self::EmptyBox => "la caja no tiene área: las esquinas están al revés".to_string(),
            Self::UnknownProfile(profile) => {
                format!("perfil desconocido «{profile}»: se esperaba low, medium o fast")
            }
            Self::UnknownStyle(style) => {
                format!("estilo desconocido «{style}»: se esperaba auto, carretera, mixto o urbano")
            }
        }
    }

    /// The error in English.
    pub fn english(&self) -> String {
        match self {
            Self::MissingPrefix => {
                "this text is not a TerraCorsa code: it has to start with \"terracorsa:\"".to_string()
            }
            Self::UnknownVersion(version) => format!(
                "unsupported code version \"{version}\" (this build reads v{CODE_VERSION})"
            ),
            Self::UnknownMode(mode) => {
                format!("unknown mode \"{mode}\": expected tramo, circuito or libre")
            }
            Self::MissingPayload => {
                "the code mode is missing the slash and the points or the box".to_string()
            }
            Self::TooFewPoints { mode, found } => format!(
                "not enough points for a {}: {found} given, {} needed",
                match mode {
                    CodeMode::Stage => "stage",
                    CodeMode::Circuit => "circuit",
                    CodeMode::FreeRoam => "free roam",
                },
                match mode {
                    CodeMode::Stage => 2,
                    CodeMode::Circuit => 3,
                    CodeMode::FreeRoam => 1,
                }
            ),
            Self::BadPoint(point) => {
                format!("malformed point \"{point}\": expected latitude,longitude")
            }
            Self::OutOfRange { lat, lon } => format!(
                "coordinate out of range: {lat:.5},{lon:.5} (latitude -90..90, longitude -180..180)"
            ),
            Self::BadBox(box_) => format!(
                "malformed box \"{box_}\": expected min_lat,min_lon,max_lat,max_lon"
            ),
            Self::EmptyBox => "the box has no area: its corners are the wrong way round".to_string(),
            Self::UnknownProfile(profile) => {
                format!("unknown profile \"{profile}\": expected low, medium or fast")
            }
            Self::UnknownStyle(style) => {
                format!("unknown style \"{style}\": expected auto, carretera, mixto or urbano")
            }
        }
    }
}

impl fmt::Display for CodeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(formatter, "{} · {}", self.spanish(), self.english())
    }
}

impl std::error::Error for CodeError {}

/// Route style a name stands for, as the code and the command line spell it.
pub fn parse_style(raw: &str) -> Option<RouteStyle> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "" | "auto" => Some(RouteStyle::Auto),
        "carretera" | "full_road" | "fullroad" | "road" => Some(RouteStyle::FullRoad),
        "mixto" | "mixed_gravel" | "mixedgravel" | "mixed" | "gravel" => {
            Some(RouteStyle::MixedGravel)
        }
        "urbano" | "urban_circuit" | "urbancircuit" | "urban" => Some(RouteStyle::UrbanCircuit),
        _ => None,
    }
}

/// Name the code writes for a style.
pub fn style_wire(style: RouteStyle) -> &'static str {
    match style {
        RouteStyle::Auto => "auto",
        RouteStyle::FullRoad => "carretera",
        RouteStyle::UrbanCircuit => "urbano",
        RouteStyle::MixedGravel => "mixto",
    }
}

/// Box around a set of points with room for the roads beside them: 450 m of margin and at least
/// 1200 m across, the same box the map builds for a route.
pub fn padded_bbox(points: &[[f64; 2]]) -> Option<[f64; 4]> {
    let mut min_lat = f64::INFINITY;
    let mut min_lon = f64::INFINITY;
    let mut max_lat = f64::NEG_INFINITY;
    let mut max_lon = f64::NEG_INFINITY;
    for [lat, lon] in points {
        min_lat = min_lat.min(*lat);
        max_lat = max_lat.max(*lat);
        min_lon = min_lon.min(*lon);
        max_lon = max_lon.max(*lon);
    }
    if !min_lat.is_finite() || !min_lon.is_finite() {
        return None;
    }
    let mid_lat = 0.5 * (min_lat + max_lat);
    let cos_lat = mid_lat.to_radians().cos().abs().max(0.2);
    let pad_lat = 450.0 / 111_111.0;
    let pad_lon = 450.0 / (111_111.0 * cos_lat);
    min_lat -= pad_lat;
    max_lat += pad_lat;
    min_lon -= pad_lon;
    max_lon += pad_lon;

    let min_span_lat = 1200.0 / 111_111.0;
    let min_span_lon = 1200.0 / (111_111.0 * cos_lat);
    if max_lat - min_lat < min_span_lat {
        let center = 0.5 * (min_lat + max_lat);
        min_lat = center - 0.5 * min_span_lat;
        max_lat = center + 0.5 * min_span_lat;
    }
    if max_lon - min_lon < min_span_lon {
        let center = 0.5 * (min_lon + max_lon);
        min_lon = center - 0.5 * min_span_lon;
        max_lon = center + 0.5 * min_span_lon;
    }
    Some([
        min_lat.max(-90.0),
        min_lon.max(-180.0),
        max_lat.min(90.0),
        max_lon.min(180.0),
    ])
}

/// Great-circle distance between two points, in metres.
pub fn distance_m(from: [f64; 2], to: [f64; 2]) -> f64 {
    let lat = 0.5 * (from[0] + to[0]).to_radians();
    let dx = (to[1] - from[1]) * lat.cos() * 111_111.0;
    let dy = (to[0] - from[0]) * 111_111.0;
    (dx * dx + dy * dy).sqrt()
}

/// Points of a GPX trace (`<trkpt>` or `<rtept>`), in file order.
pub fn gpx_points(xml: &str) -> Result<Vec<[f64; 2]>, CodeError> {
    let mut points = Vec::new();
    for tag in ["trkpt", "rtept"] {
        points.extend(gpx_tag_points(xml, tag));
    }
    Ok(points)
}

fn gpx_tag_points(xml: &str, tag: &str) -> Vec<[f64; 2]> {
    let open = format!("<{tag}");
    let mut out = Vec::new();
    let mut rest = xml;
    while let Some(start) = rest.find(&open) {
        let after = &rest[start + open.len()..];
        let Some(end) = after.find('>') else {
            break;
        };
        if let Some(point) = gpx_point(&after[..end]) {
            out.push(point);
        }
        rest = &after[end..];
    }
    out
}

fn gpx_point(attributes: &str) -> Option<[f64; 2]> {
    let lat = gpx_attribute(attributes, "lat")?;
    let lon = gpx_attribute(attributes, "lon")?;
    (lat.abs() <= 90.0 && lon.abs() <= 180.0).then_some([lat, lon])
}

fn gpx_attribute(attributes: &str, name: &str) -> Option<f64> {
    let at = attributes.find(&format!("{name}="))?;
    let rest = &attributes[at + name.len() + 1..];
    let quote = rest.chars().next()?;
    if quote != '"' && quote != '\'' {
        return None;
    }
    let value = &rest[1..];
    let end = value.find(quote)?;
    value[..end].trim().parse().ok()
}

/// Thins a trace down to one point every `spacing_m`, always keeping both ends.
pub fn sample_trace(points: &[[f64; 2]], spacing_m: f64) -> Vec<[f64; 2]> {
    let spacing = spacing_m.max(1.0);
    let mut out: Vec<[f64; 2]> = Vec::new();
    let mut walked = 0.0;
    for (index, &point) in points.iter().enumerate() {
        match out.last() {
            None => out.push(point),
            Some(&previous) => {
                walked += distance_m(previous, point);
                if index + 1 == points.len() || walked >= spacing {
                    out.push(point);
                    walked = 0.0;
                }
            }
        }
    }
    out
}

fn encode_code(code: &TrackCode) -> String {
    let mut text = format!("{CODE_PREFIX}v{CODE_VERSION}/{}", code.mode.wire());
    match code.mode {
        CodeMode::FreeRoam => {
            if let Some([min_lat, min_lon, max_lat, max_lon]) = code.bbox {
                text.push('/');
                text.push_str(&format!(
                    "{min_lat:.5},{min_lon:.5},{max_lat:.5},{max_lon:.5}"
                ));
            }
        }
        CodeMode::Stage | CodeMode::Circuit => {
            text.push('/');
            let points: Vec<String> = code
                .points
                .iter()
                .map(|&[lat, lon]| format!("{lat:.5},{lon:.5}"))
                .collect();
            text.push_str(&points.join(";"));
        }
    }
    let mut params: Vec<String> = Vec::new();
    if let Some(name) = code.name.as_deref().map(str::trim).filter(|n| !n.is_empty()) {
        params.push(format!("nombre={}", percent_encode(name)));
    }
    if let Some(profile) = code.profile.as_deref() {
        params.push(format!("perfil={}", percent_encode(profile)));
    }
    if let Some(style) = code.style {
        params.push(format!("estilo={}", style_wire(style)));
    }
    if !params.is_empty() {
        text.push('?');
        text.push_str(&params.join("&"));
    }
    text
}

fn parse_mode_segment(segment: &str) -> Result<(CodeMode, &str), CodeError> {
    let (mode_name, payload) = segment
        .split_once('/')
        .ok_or(CodeError::MissingPayload)?;
    let mode = CodeMode::from_wire(mode_name)
        .ok_or_else(|| CodeError::UnknownMode(mode_name.to_string()))?;
    Ok((mode, payload))
}

fn parse_code(text: &str) -> Result<TrackCode, CodeError> {
    let trimmed = text.trim();
    let lower = trimmed.to_ascii_lowercase();
    if !lower.starts_with(CODE_PREFIX) {
        return Err(CodeError::MissingPrefix);
    }
    let rest = &trimmed[CODE_PREFIX.len()..];

    let (version, rest) = split_version(rest)?;
    if version > CODE_VERSION {
        return Err(CodeError::UnknownVersion(format!("v{version}")));
    }

    let (path, query) = match rest.split_once('?') {
        Some((path, query)) => (path, Some(query)),
        None => (rest, None),
    };

    let (mode, payload) = parse_mode_segment(path)?;
    let mut code = TrackCode {
        mode,
        points: Vec::new(),
        bbox: None,
        name: None,
        profile: None,
        style: None,
        warnings: Vec::new(),
    };

    match mode {
        CodeMode::Stage | CodeMode::Circuit => {
            code.points = parse_points(payload)?;
            let needed = if mode == CodeMode::Circuit { 3 } else { 2 };
            if code.points.len() < needed {
                return Err(CodeError::TooFewPoints {
                    mode,
                    found: code.points.len(),
                });
            }
            if mode == CodeMode::Circuit {
                let first = code.points[0];
                let last = code.points[code.points.len() - 1];
                let gap = distance_m(first, last);
                if gap > CIRCUIT_CLOSE_TOLERANCE_M {
                    code.warnings.push(CodeWarning::CircuitNotClosed {
                        gap_m: gap.round() as u32,
                    });
                    code.points.push(first);
                }
            }
        }
        CodeMode::FreeRoam => {
            code.bbox = Some(parse_box(payload)?);
        }
    }

    if let Some(query) = query {
        for pair in query.split('&').map(str::trim).filter(|p| !p.is_empty()) {
            let (key, value) = pair.split_once('=').unwrap_or((pair, ""));
            let key = percent_decode(key);
            let value = percent_decode(value);
            match key.trim() {
                "nombre" => {
                    let name = value.trim().to_string();
                    if !name.is_empty() {
                        code.name = Some(name);
                    }
                }
                "perfil" => {
                    let profile = value.trim().to_ascii_lowercase();
                    if !matches!(profile.as_str(), "low" | "medium" | "fast") {
                        return Err(CodeError::UnknownProfile(value));
                    }
                    code.profile = Some(profile);
                }
                "estilo" => {
                    code.style = Some(
                        parse_style(&value)
                            .ok_or_else(|| CodeError::UnknownStyle(value.clone()))?,
                    );
                }
                // A parameter this build does not know is another build's business.
                _ => {}
            }
        }
    }

    Ok(code)
}

fn split_version(rest: &str) -> Result<(u32, &str), CodeError> {
    let Some((head, tail)) = rest.split_once('/') else {
        return Ok((CODE_VERSION, rest));
    };
    let Some(number) = head.strip_prefix('v').or_else(|| head.strip_prefix('V')) else {
        return Ok((CODE_VERSION, rest));
    };
    match number.parse::<u32>() {
        Ok(version) => Ok((version, tail)),
        Err(_) => Ok((CODE_VERSION, rest)),
    }
}

fn parse_points(payload: &str) -> Result<Vec<[f64; 2]>, CodeError> {
    payload
        .split(';')
        .map(str::trim)
        .filter(|point| !point.is_empty())
        .map(parse_point)
        .collect()
}

fn parse_point(raw: &str) -> Result<[f64; 2], CodeError> {
    let (lat, lon) = raw
        .split_once(',')
        .ok_or_else(|| CodeError::BadPoint(raw.to_string()))?;
    let lat = lat
        .trim()
        .parse::<f64>()
        .map_err(|_| CodeError::BadPoint(raw.to_string()))?;
    let lon = lon
        .trim()
        .parse::<f64>()
        .map_err(|_| CodeError::BadPoint(raw.to_string()))?;
    if !(lat.is_finite() && lon.is_finite()) || lat.abs() > 90.0 || lon.abs() > 180.0 {
        return Err(CodeError::OutOfRange { lat, lon });
    }
    Ok([lat, lon])
}

fn parse_box(payload: &str) -> Result<[f64; 4], CodeError> {
    let numbers: Vec<&str> = payload.split(',').map(str::trim).collect();
    if numbers.len() != 4 {
        return Err(CodeError::BadBox(payload.to_string()));
    }
    let mut values = [0.0_f64; 4];
    for (index, raw) in numbers.iter().enumerate() {
        values[index] = raw
            .parse::<f64>()
            .map_err(|_| CodeError::BadBox(payload.to_string()))?;
    }
    let [min_lat, min_lon, max_lat, max_lon] = values;
    if !values.iter().all(|value| value.is_finite())
        || min_lat.abs() > 90.0
        || max_lat.abs() > 90.0
        || min_lon.abs() > 180.0
        || max_lon.abs() > 180.0
    {
        return Err(CodeError::OutOfRange {
            lat: min_lat,
            lon: min_lon,
        });
    }
    if min_lat >= max_lat || min_lon >= max_lon {
        return Err(CodeError::EmptyBox);
    }
    Ok([min_lat, min_lon, max_lat, max_lon])
}

fn percent_encode(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for byte in text.bytes() {
        if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'.' | b'_' | b'~') {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    out
}

fn percent_decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut index = 0;
    while index < bytes.len() {
        match bytes[index] {
            b'%' if index + 2 < bytes.len() => {
                let hex = std::str::from_utf8(&bytes[index + 1..index + 3]).ok();
                match hex.and_then(|hex| u8::from_str_radix(hex, 16).ok()) {
                    Some(byte) => {
                        out.push(byte);
                        index += 3;
                    }
                    None => {
                        out.push(bytes[index]);
                        index += 1;
                    }
                }
            }
            b'+' => {
                out.push(b' ');
                index += 1;
            }
            byte => {
                out.push(byte);
                index += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stage_points() -> Vec<[f64; 2]> {
        vec![
            [40.17000, -5.41600],
            [40.18740, -5.53310],
            [40.17830, -5.60470],
        ]
    }

    #[test]
    fn a_stage_code_round_trips_with_its_settings() {
        let mut code = TrackCode::stage(stage_points());
        code.name = Some("Tramo de la sierra".to_string());
        code.profile = Some("fast".to_string());
        code.style = Some(RouteStyle::FullRoad);

        let text = code.encode();
        assert_eq!(
            text,
            "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470\
             ?nombre=Tramo%20de%20la%20sierra&perfil=fast&estilo=carretera"
        );
        let read = TrackCode::parse(&text).expect("the code reads back");
        assert_eq!(read.mode, CodeMode::Stage);
        assert_eq!(read.points, stage_points());
        assert_eq!(read.name.as_deref(), Some("Tramo de la sierra"));
        assert_eq!(read.profile.as_deref(), Some("fast"));
        assert_eq!(read.style, Some(RouteStyle::FullRoad));
        assert!(read.warnings.is_empty());
        assert_eq!(read.encode(), text, "encoding twice gives the same code");
    }

    #[test]
    fn the_three_modes_of_the_format_are_read() {
        let stage = TrackCode::parse(
            "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310",
        )
        .expect("stage code");
        assert_eq!(stage.mode, CodeMode::Stage);
        assert_eq!(stage.points.len(), 2);

        let circuit = TrackCode::parse(
            "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470",
        )
        .expect("circuit code");
        assert_eq!(circuit.mode, CodeMode::Circuit);
        assert_eq!(circuit.points.len(), 4, "the loop is closed with the first point");
        assert_eq!(circuit.points.last(), circuit.points.first());
        assert_eq!(
            circuit.warnings,
            vec![CodeWarning::CircuitNotClosed { gap_m: 16_047 }]
        );

        let free = TrackCode::parse("terracorsa:v1/libre/40.16504,-5.62905,40.20430,-5.41208")
            .expect("free roam code");
        assert_eq!(free.mode, CodeMode::FreeRoam);
        assert_eq!(
            free.bbox,
            Some([40.16504, -5.62905, 40.20430, -5.41208])
        );
        assert_eq!(
            free.build_bbox(),
            Some([40.16504, -5.62905, 40.20430, -5.41208])
        );
    }

    #[test]
    fn a_circuit_that_already_closes_is_left_alone() {
        let code = TrackCode::parse(
            "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17000,-5.41600",
        )
        .expect("closed circuit");
        assert!(code.warnings.is_empty(), "{:?}", code.warnings);
        assert_eq!(code.points.len(), 3);
    }

    #[test]
    fn a_code_without_a_version_reads_as_version_one() {
        let code = TrackCode::parse("terracorsa:tramo/40.17000,-5.41600;40.18740,-5.53310")
            .expect("versionless code");
        assert_eq!(code.mode, CodeMode::Stage);
        assert_eq!(code.points.len(), 2);
    }

    #[test]
    fn surrounding_whitespace_and_line_breaks_are_ignored() {
        let code = TrackCode::parse(
            "\n  terracorsa:v1/tramo/40.17000,-5.41600 ; 40.18740,-5.53310\n",
        )
        .expect("pasted code");
        assert_eq!(code.points[1], [40.18740, -5.53310]);
    }

    #[test]
    fn a_broken_code_says_what_is_wrong_in_both_languages() {
        let cases: Vec<(&str, CodeError)> = vec![
            ("hola", CodeError::MissingPrefix),
            (
                "terracorsa:v9/tramo/40.15,-5.35;40.25,-5.45",
                CodeError::UnknownVersion("v9".into()),
            ),
            (
                "terracorsa:v1/vuelta/40.15,-5.35;40.25,-5.45",
                CodeError::UnknownMode("vuelta".into()),
            ),
            (
                "terracorsa:v1/tramo",
                CodeError::MissingPayload,
            ),
            (
                "terracorsa:v1/tramo/40.15,-5.35",
                CodeError::TooFewPoints {
                    mode: CodeMode::Stage,
                    found: 1,
                },
            ),
            (
                "terracorsa:v1/tramo/40.15;40.25,-5.45",
                CodeError::BadPoint("40.15".into()),
            ),
            (
                "terracorsa:v1/tramo/40.15,-5.35;91.0,-5.45",
                CodeError::OutOfRange {
                    lat: 91.0,
                    lon: -5.45,
                },
            ),
            (
                "terracorsa:v1/libre/40.15,-5.35,40.25",
                CodeError::BadBox("40.15,-5.35,40.25".into()),
            ),
            (
                "terracorsa:v1/libre/40.25,-5.35,40.15,-6.1",
                CodeError::EmptyBox,
            ),
            (
                "terracorsa:v1/tramo/40.15,-5.35;40.25,-5.45?perfil=turbo",
                CodeError::UnknownProfile("turbo".into()),
            ),
            (
                "terracorsa:v1/tramo/40.15,-5.35;40.25,-5.45?estilo=tierra",
                CodeError::UnknownStyle("tierra".into()),
            ),
        ];
        for (text, expected) in cases {
            let error = TrackCode::parse(text).expect_err(text);
            assert_eq!(error, expected, "{text}");
            assert!(!error.spanish().is_empty());
            assert!(!error.english().is_empty());
            assert_ne!(error.spanish(), error.english());
        }
    }

    #[test]
    fn parameters_are_percent_decoded_and_unknown_ones_are_kept_out_of_the_way() {
        let code = TrackCode::parse(
            "terracorsa:v1/tramo/40.15,-5.35;40.25,-5.45?nombre=Ca%C3%B1ada+del+Sur&extra=1&estilo=mixto",
        )
        .expect("code with parameters");
        assert_eq!(code.name.as_deref(), Some("Cañada del Sur"));
        assert_eq!(code.style, Some(RouteStyle::MixedGravel));
        assert_eq!(code.profile, None);
    }

    #[test]
    fn the_bbox_of_a_stage_leaves_room_for_the_roads_beside_the_points() {
        let bbox = padded_bbox(&[[40.170, -5.4160], [40.170, -5.4160]]).expect("box");
        let width_m = (bbox[2] - bbox[0]) * 111_111.0;
        let height_m = (bbox[3] - bbox[1]) * 111_111.0 * 40.17_f64.to_radians().cos();
        assert!((width_m - 1200.0).abs() < 1.0, "{width_m}");
        assert!((height_m - 1200.0).abs() < 1.0, "{height_m}");

        let wide = padded_bbox(&[[40.15, -5.55], [40.21, -5.35]]).expect("box");
        assert!(wide[0] < 40.15 && wide[2] > 40.21);
        assert!(wide[1] < -5.55 && wide[3] > -5.35);
        assert_eq!(padded_bbox(&[]), None);
    }

    #[test]
    fn a_gpx_trace_turns_into_stage_points_one_every_400_m() {
        // Puntos cada 200 m: el muestreo se queda con uno de cada dos.
        let xml = r#"<?xml version="1.0"?>
            <gpx><trk><trkseg>
              <trkpt lat="40.1700" lon="-5.4160"><ele>900</ele></trkpt>
              <trkpt lat="40.1718" lon="-5.4160"></trkpt>
              <trkpt lat="40.1736" lon="-5.4160"></trkpt>
              <trkpt lat="40.1754" lon="-5.4160"></trkpt>
              <trkpt lat="40.1772" lon="-5.4160"></trkpt>
            </trkseg></trk>
            <rte><rtept lat="40.1790" lon="-5.4160"/></rte>"#;
        let points = gpx_points(xml).expect("gpx points");
        assert_eq!(points.len(), 6);
        assert_eq!(points[0], [40.1700, -5.4160]);
        assert_eq!(points[5], [40.1790, -5.4160]);

        let sampled = sample_trace(&points, GPX_SAMPLE_SPACING_M);
        assert_eq!(sampled.len(), 4, "{sampled:?}");
        assert_eq!(sampled.first(), points.first());
        assert_eq!(sampled.last(), points.last());
        for pair in sampled.windows(2) {
            let step = distance_m(pair[0], pair[1]);
            assert!(
                (step - 400.0).abs() < 5.0 || pair[1] == *points.last().unwrap(),
                "paso de {step:.0} m"
            );
        }
    }
}
