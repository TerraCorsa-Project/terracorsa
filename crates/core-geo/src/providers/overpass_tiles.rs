// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Cutting a box into tiles for Overpass, and merging what the tiles answered.
//!
//! A box of tens of square kilometres is the usual thing a busy public mirror refuses: it either
//! runs out of time server-side or answers half of it. Cutting the box into quarters, and each
//! quarter into quarters again, keeps every query small enough to be served by a server that is
//! already loaded. The merge below is what makes the cut invisible to the rest of the program: the
//! elements of the tiles are put in one canonical order (type, then id) and deduplicated, so the
//! payload does not depend on which mirror answered a tile, on how the box was cut, or on the order
//! the tiles came back in.

use std::collections::BTreeMap;

use serde_json::{json, Value};

use crate::error::{GeoError, Result};
use crate::types::BoundingBox;

/// Deepest cut of a tile before a tiled fetch gives up: `2` means at most a 4×4 grid.
pub const OVERPASS_MAX_TILE_DEPTH: u32 = 2;

/// A box narrower than this is not worth cutting: the quarter of it is a couple of streets.
pub const OVERPASS_MIN_TILE_SPAN_M: f64 = 2000.0;

/// Coordinates go into the query with six decimals (`build_query`), so a shared edge has to be
/// computed already rounded to that: two neighbouring tiles that round the same midpoint
/// differently would leave a five-centimetre strip where a node belongs to neither of them.
const QUERY_DECIMALS: f64 = 1e6;

/// Rounds a coordinate the way [`crate::providers::osm::OverpassClient::build_query`] prints it.
pub fn query_coordinate(value: f64) -> f64 {
    (value * QUERY_DECIMALS).round() / QUERY_DECIMALS
}

/// The four quarters of `bbox`, row-major from the south-west corner.
///
/// The edges of the parent are kept as they are and only the midpoints are computed, so the
/// quarters cover exactly the parent box and each pair of neighbours shares the very same edge.
/// A quarter with no area (a box shorter than the printed precision) is not returned.
pub fn quadrants(bbox: &BoundingBox) -> Vec<BoundingBox> {
    let mid_lat = query_coordinate(0.5 * (bbox.min_lat + bbox.max_lat))
        .clamp(bbox.min_lat, bbox.max_lat);
    let mid_lon = query_coordinate(0.5 * (bbox.min_lon + bbox.max_lon))
        .clamp(bbox.min_lon, bbox.max_lon);
    let lat_edges = [bbox.min_lat, mid_lat, bbox.max_lat];
    let lon_edges = [bbox.min_lon, mid_lon, bbox.max_lon];

    let mut tiles = Vec::with_capacity(4);
    for row in 0..2 {
        for col in 0..2 {
            let (min_lat, max_lat) = (lat_edges[row], lat_edges[row + 1]);
            let (min_lon, max_lon) = (lon_edges[col], lon_edges[col + 1]);
            if min_lat >= max_lat || min_lon >= max_lon {
                continue;
            }
            if let Ok(tile) = BoundingBox::new(min_lat, min_lon, max_lat, max_lon) {
                tiles.push(tile);
            }
        }
    }
    tiles
}

/// Grid of `4^depth` tiles covering `bbox`, in the same row-major order as [`quadrants`].
pub fn tiles_at_depth(bbox: &BoundingBox, depth: u32) -> Vec<BoundingBox> {
    let mut tiles = vec![*bbox];
    for _ in 0..depth {
        tiles = tiles.iter().flat_map(quadrants).collect();
    }
    tiles
}

/// Merges Overpass payloads into one document holding every element of the tiles exactly once.
///
/// An element that two tiles both returned (every way that crosses a seam, and every node of it)
/// is kept once, from the first tile that carried it. The result is ordered by type and then by
/// id, which is a property of the data and not of the mirror that answered or of the tile it came
/// from, so the same box always produces the same bytes.
pub fn merge_payloads(payloads: &[&str]) -> Result<String> {
    let mut merged: BTreeMap<(u8, i64), Value> = BTreeMap::new();

    for payload in payloads {
        let document: Value = serde_json::from_str(payload).map_err(|error| {
            GeoError::ParseError(format!("an Overpass tile payload is not JSON: {error}"))
        })?;
        let elements = document
            .get("elements")
            .and_then(Value::as_array)
            .ok_or_else(|| {
                GeoError::ParseError(
                    "an Overpass tile payload has no `elements` to merge".to_string(),
                )
            })?;
        for element in elements {
            let key = element_key(element)?;
            merged.entry(key).or_insert_with(|| element.clone());
        }
    }

    let elements: Vec<&Value> = merged.values().collect();
    serde_json::to_string(&json!({ "version": 0.6, "elements": elements }))
        .map_err(|error| GeoError::ParseError(format!("could not write the merged payload: {error}")))
}

/// Why a payload answered by a mirror cannot be trusted, as one short line for the user and the log.
///
/// `None` means the body is the JSON the query asked for. A body that is not JSON at all (an HTML
/// error page from the server's front end) and a JSON envelope carrying a `runtime error` remark
/// (a query that ran out of time or memory, and is therefore half an answer) are both refused: the
/// second one used to be accepted as if it were the whole box.
pub fn payload_problem(body: &str) -> Option<String> {
    match serde_json::from_str::<Value>(body) {
        Ok(document) => {
            let remark = document
                .get("remark")
                .and_then(Value::as_str)
                .unwrap_or_default();
            if remark.to_ascii_lowercase().contains("error") {
                return Some(format!("the server stopped the query: {}", shorten(remark)));
            }
            if document.get("elements").and_then(Value::as_array).is_none() {
                return Some(
                    "unparsable response: the payload is not the JSON the query asks for"
                        .to_string(),
                );
            }
            None
        }
        Err(_) => Some(format!(
            "unparsable response: the payload is not the JSON the query asks for ({})",
            shorten(&body_reason(body))
        )),
    }
}

/// `true` when a payload can be read as the answer of the query.
pub fn payload_is_usable(body: &str) -> bool {
    payload_problem(body).is_none()
}

/// The sentence a mirror put in a body that is not OSM data: the red `Error` paragraph of an
/// Overpass page, or the first line of prose of a front-end page ("…is currently at capacity").
fn body_reason(body: &str) -> String {
    if let Some(rest) = body.split("Error</strong>").nth(1) {
        let after_colon = rest.split_once(':').map_or(rest, |(_, tail)| tail);
        return after_colon
            .split('<')
            .next()
            .unwrap_or(after_colon)
            .trim()
            .to_string();
    }
    for line in body.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('<') || line.starts_with('#') {
            continue;
        }
        return line.to_string();
    }
    String::new()
}

/// Collapses the whitespace of a server sentence and keeps it short enough for one log line.
fn shorten(text: &str) -> String {
    const LIMIT: usize = 160;
    let collapsed = text.split_whitespace().collect::<Vec<_>>().join(" ");
    if collapsed.chars().count() <= LIMIT {
        return collapsed;
    }
    let mut short: String = collapsed.chars().take(LIMIT).collect();
    short.push('…');
    short
}

/// Sort key of an Overpass element: its type (`node`, `way`, `relation` in that order) and its id.
fn element_key(element: &Value) -> Result<(u8, i64)> {
    let kind = element.get("type").and_then(Value::as_str).unwrap_or_default();
    let rank = match kind {
        "node" => 0,
        "way" => 1,
        "relation" => 2,
        _ => 3,
    };
    let id = element
        .get("id")
        .and_then(Value::as_i64)
        .ok_or_else(|| {
            GeoError::ParseError(format!(
                "an Overpass element has no id to merge it by: {}",
                shorten(&element.to_string())
            ))
        })?;
    Ok((rank, id))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_of(min_lat: f64, min_lon: f64, max_lat: f64, max_lon: f64) -> BoundingBox {
        BoundingBox::new(min_lat, min_lon, max_lat, max_lon).unwrap()
    }

    /// `true` when the tiles, taken together, still cover every corner of `parent`.
    fn covers(tiles: &[BoundingBox], parent: &BoundingBox) -> bool {
        let min_lat = tiles.iter().map(|tile| tile.min_lat).fold(f64::INFINITY, f64::min);
        let min_lon = tiles.iter().map(|tile| tile.min_lon).fold(f64::INFINITY, f64::min);
        let max_lat = tiles
            .iter()
            .map(|tile| tile.max_lat)
            .fold(f64::NEG_INFINITY, f64::max);
        let max_lon = tiles
            .iter()
            .map(|tile| tile.max_lon)
            .fold(f64::NEG_INFINITY, f64::max);
        min_lat <= parent.min_lat
            && min_lon <= parent.min_lon
            && max_lat >= parent.max_lat
            && max_lon >= parent.max_lon
    }

    #[test]
    fn the_quarters_of_a_box_cover_it_without_gaps_or_overlaps() {
        let bbox = box_of(10.0, 20.0, 10.125, 20.25);
        let tiles = quadrants(&bbox);
        assert_eq!(tiles.len(), 4, "a box splits into four quarters");
        assert!(covers(&tiles, &bbox));

        let covered: f64 = tiles.iter().map(|tile| tile.km2()).sum();
        assert!(
            (covered - bbox.km2()).abs() < bbox.km2() * 1e-6,
            "the quarters add up to the parent: {covered} vs {}",
            bbox.km2()
        );
        assert_eq!(tiles[0].min_lat, bbox.min_lat);
        assert_eq!(tiles[0].min_lon, bbox.min_lon);
        assert_eq!(tiles[3].max_lat, bbox.max_lat);
        assert_eq!(tiles[3].max_lon, bbox.max_lon);
    }

    #[test]
    fn neighbouring_quarters_share_the_very_same_edge() {
        // The edge is printed with six decimals: two tiles that rounded the midpoint apart would
        // leave a strip where a node belongs to neither of them.
        let bbox = box_of(10.001, 20.003, 10.007, 20.009);
        let tiles = quadrants(&bbox);
        assert_eq!(tiles.len(), 4);
        assert_eq!(
            tiles[0].max_lat, tiles[2].min_lat,
            "the shared latitude must be the same number"
        );
        assert_eq!(
            tiles[0].max_lon, tiles[1].min_lon,
            "and so must the shared longitude"
        );
    }

    #[test]
    fn a_box_narrower_than_the_printed_precision_is_still_covered_by_its_cut() {
        // The midpoint cannot be printed inside such a box: the quarter that would come out empty
        // is not asked for, and what is left still reaches both edges of the parent.
        let bbox = box_of(10.0, 20.0, 10.0000001, 20.0000001);
        let tiles = quadrants(&bbox);
        assert!(tiles.len() < 4, "not every quarter is a box of its own");
        assert!(covers(&tiles, &bbox), "the parent is still covered: {tiles:?}");
    }

    #[test]
    fn two_levels_of_cutting_cover_the_parent_with_sixteen_boxes() {
        let bbox = box_of(10.0, 20.0, 10.16, 20.16);
        let tiles = tiles_at_depth(&bbox, OVERPASS_MAX_TILE_DEPTH);
        assert_eq!(tiles.len(), 16);
        assert!(covers(&tiles, &bbox));
        let covered: f64 = tiles.iter().map(|tile| tile.km2()).sum();
        assert!(
            (covered - bbox.km2()).abs() < bbox.km2() * 1e-6,
            "sixteen tiles add up to the parent: {covered} vs {}",
            bbox.km2()
        );
    }

    const NODES: &[&str] = &[
        r#"{"type":"node","id":1,"lat":10.0,"lon":20.0}"#,
        r#"{"type":"node","id":2,"lat":10.1,"lon":20.1}"#,
    ];

    const WAY_10: &str = r#"{"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"secondary"}}"#;

    fn payload(elements: &[&str]) -> String {
        format!(r#"{{"version":0.6,"elements":[{}]}}"#, elements.join(","))
    }

    fn merged_elements(payloads: &[&str]) -> Vec<Value> {
        let merged = merge_payloads(payloads).expect("the tiles must merge");
        let document: Value = serde_json::from_str(&merged).unwrap();
        document
            .get("elements")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default()
    }

    #[test]
    fn an_element_two_tiles_both_carried_is_merged_once() {
        let way_11 = r#"{"type":"way","id":11,"nodes":[2,3],"tags":{"highway":"track"}}"#;
        let west = payload(&[NODES[0], NODES[1], WAY_10]);
        let east = payload(&[NODES[0], NODES[1], WAY_10, way_11]);
        let elements = merged_elements(&[&west, &east]);
        let ids: Vec<i64> = elements
            .iter()
            .map(|element| element["id"].as_i64().unwrap())
            .collect();
        assert_eq!(ids, vec![1, 2, 10, 11], "each element once, nodes first");
    }

    #[test]
    fn the_merged_order_does_not_depend_on_the_order_of_the_tiles() {
        let way_11 = r#"{"type":"way","id":11,"nodes":[1,2],"tags":{"highway":"track"}}"#;
        let square = r#"{"type":"relation","id":20,"members":[],"tags":{"place":"square"}}"#;
        let west = payload(&[NODES[0], NODES[1], WAY_10]);
        let east = payload(&[NODES[0], NODES[1], way_11, square]);
        assert_eq!(
            merge_payloads(&[&west, &east]).unwrap(),
            merge_payloads(&[&east, &west]).unwrap(),
            "the boxes come back in any order; the payload must not"
        );
    }

    #[test]
    fn an_html_error_page_from_the_front_end_is_refused_with_its_own_sentence() {
        let body = "<html><body><p><strong style=\"color:#FF0000\">Error</strong>: \
                    runtime error: Query timed out in \"recurse\" at line 6 </p></body></html>";
        let problem = payload_problem(body).expect("an HTML page is not a payload");
        assert!(
            problem.contains("Query timed out"),
            "the sentence of the server must reach the user: {problem}"
        );
    }

    #[test]
    fn a_payload_the_server_answered_after_a_timeout_is_half_an_answer_and_is_refused() {
        let body = r#"{"version":0.6,"remark":"runtime error: Query timed out in \"query\" at line 3",
                       "elements":[{"type":"node","id":1,"lat":1.0,"lon":2.0}]}"#;
        let problem = payload_problem(body).expect("a runtime error remark is not an answer");
        assert!(
            problem.contains("Query timed out"),
            "the remark must be reported: {problem}"
        );
        assert!(!payload_is_usable(body));
    }

    #[test]
    fn the_reason_of_a_capacity_page_is_the_sentence_it_prints() {
        let body = "# 502 Gateway Timeout\n\nThis Overpass API server is currently at capacity. \
                    All query workers are busy\n";
        let problem = payload_problem(body).unwrap();
        assert!(
            problem.contains("at capacity"),
            "the prose of the page, not its title: {problem}"
        );
    }

    #[test]
    fn a_payload_without_elements_is_not_usable() {
        assert!(payload_problem(r#"{"version":0.6}"#).is_some());
        assert!(payload_problem("<html><body>nope</body></html>").is_some());
        assert!(payload_is_usable(r#"{"elements":[]}"#));
    }

    #[test]
    fn a_long_server_sentence_is_cut_to_one_log_line() {
        let long = format!("Error</strong>: {}", "a".repeat(400));
        let problem = payload_problem(&long).unwrap();
        assert!(
            problem.chars().count() < 260,
            "a log line may not carry the whole page: {} chars",
            problem.chars().count()
        );
    }
}
