// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Structure of a bridge, read from the tags of its way.
//!
//! `bridge=yes` only says there is a crossing. What holds it up is in `bridge:structure`, in
//! `material`, or in `historic=bridge` for the old crossings nobody tagged beyond that.

use terracorsa_core_geo::{parse_overpass_json, BridgeStructure, LocalProjection};

fn structure_of(json: &str, way_id: i64) -> BridgeStructure {
    let proj = LocalProjection::new(40.181, -5.612).expect("projection");
    let osm = parse_overpass_json(json, &proj).expect("osm");
    osm.ways
        .iter()
        .find(|w| w.id == way_id)
        .unwrap_or_else(|| panic!("way {way_id} not parsed"))
        .bridge_structure
}

/// Nodes 1 and 2 plus one bridge way per tag set, ids from `first_id` upwards in order.
fn ways_json(first_id: i64, tags: &[&str]) -> String {
    let mut out = String::from(
        r#"{"elements":[
      {"type":"node","id":1,"lat":40.1810,"lon":-5.6120},
      {"type":"node","id":2,"lat":40.1810,"lon":-5.6110}"#,
    );
    for (i, tag) in tags.iter().enumerate() {
        out.push_str(&format!(
            r#",
      {{"type":"way","id":{},"nodes":[1,2],"tags":{{"highway":"tertiary"{}}}}}"#,
            first_id + i as i64,
            tag
        ));
    }
    out.push_str("\n    ]}");
    out
}

#[test]
fn the_structure_tag_names_the_arch() {
    let json = ways_json(
        1,
        &[
            r#","bridge":"yes","bridge:structure":"arch""#,
            r#","bridge":"yes","bridge:structure":"beam""#,
            r#","bridge":"yes","bridge:structure":"truss""#,
        ],
    );
    assert_eq!(structure_of(&json, 1), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 2), BridgeStructure::Deck);
    assert_eq!(structure_of(&json, 3), BridgeStructure::Deck);
}

#[test]
fn the_material_names_the_arch_when_the_structure_does_not() {
    let json = ways_json(
        10,
        &[
            r#","bridge":"yes","material":"stone""#,
            r#","bridge":"yes","material":"masonry""#,
            r#","bridge":"yes","material":"concrete""#,
            r#","bridge":"yes","material":"steel""#,
        ],
    );
    assert_eq!(structure_of(&json, 10), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 11), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 12), BridgeStructure::Deck);
    assert_eq!(structure_of(&json, 13), BridgeStructure::Deck);
}

#[test]
fn the_structure_tag_wins_over_the_material() {
    // Un puente viga de sillería sigue siendo un puente viga: la losa manda sobre la fábrica.
    let json = ways_json(
        20,
        &[
            r#","bridge":"yes","bridge:structure":"beam","material":"stone""#,
            r#","bridge":"yes","bridge:structure":"arch","material":"concrete""#,
        ],
    );
    assert_eq!(structure_of(&json, 20), BridgeStructure::Deck);
    assert_eq!(structure_of(&json, 21), BridgeStructure::MasonryArch);
}

#[test]
fn historic_bridge_marks_an_old_masonry_crossing() {
    let json = ways_json(
        30,
        &[
            r#","bridge":"yes","historic":"bridge""#,
            r#","bridge":"yes","historic":"manor""#,
        ],
    );
    assert_eq!(structure_of(&json, 30), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 31), BridgeStructure::Unspecified);
}

#[test]
fn a_viaduct_or_an_aqueduct_is_an_engineered_structure() {
    // Un viaducto sin más etiquetas no es el cruce corto de un camino de monte.
    let json = ways_json(
        40,
        &[
            r#","bridge":"viaduct""#,
            r#","bridge":"aqueduct""#,
            r#","bridge":"yes""#,
        ],
    );
    assert_eq!(structure_of(&json, 40), BridgeStructure::Deck);
    assert_eq!(structure_of(&json, 41), BridgeStructure::Deck);
    assert_eq!(structure_of(&json, 42), BridgeStructure::Unspecified);
}

#[test]
fn an_untagged_bridge_is_left_for_the_span_and_the_road_to_decide() {
    let json = ways_json(50, &[r#","bridge":"yes""#, r#","bridge":"no""#]);
    assert_eq!(structure_of(&json, 50), BridgeStructure::Unspecified);
    assert_eq!(structure_of(&json, 51), BridgeStructure::Unspecified);
}

#[test]
fn the_tags_of_a_way_that_is_not_a_bridge_are_not_structure() {
    // `material` en una calzada habla del firme, no de la estructura: sin `bridge` no hay puente.
    let json = ways_json(60, &[r#","material":"stone""#]);
    assert_eq!(structure_of(&json, 60), BridgeStructure::Unspecified);
}

#[test]
fn tags_are_read_without_case_or_surrounding_space() {
    let json = ways_json(
        70,
        &[
            r#","bridge":"yes","bridge:structure":" Arch ""#,
            r#","bridge":"yes","material":" STONE""#,
            r#","bridge":"yes","historic":"Bridge""#,
        ],
    );
    assert_eq!(structure_of(&json, 70), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 71), BridgeStructure::MasonryArch);
    assert_eq!(structure_of(&json, 72), BridgeStructure::MasonryArch);
}
