// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Rule that decides whether an OSM way is asphalt or unpaved.
//!
//! Without a `surface` tag every road class from `unclassified` upwards is asphalt; only
//! `highway=track` and an explicit `surface=gravel|unpaved|dirt|…` are left unpaved.

use terracorsa_core_geo::{parse_overpass_json, LocalProjection, SurfaceType};

fn surface_of(json: &str, way_id: i64) -> SurfaceType {
    let proj = LocalProjection::new(40.181, -5.612).expect("projection");
    let osm = parse_overpass_json(json, &proj).expect("osm");
    osm.ways
        .iter()
        .find(|w| w.id == way_id)
        .unwrap_or_else(|| panic!("way {way_id} not parsed"))
        .surface_type
}

#[test]
fn missing_surface_is_asphalt_from_unclassified_upwards() {
    let json = r#"{"elements":[
      {"type":"node","id":1,"lat":40.1810,"lon":-5.6120},
      {"type":"node","id":2,"lat":40.1810,"lon":-5.6110},
      {"type":"way","id":1,"nodes":[1,2],"tags":{"highway":"tertiary"}},
      {"type":"way","id":2,"nodes":[1,2],"tags":{"highway":"secondary"}},
      {"type":"way","id":3,"nodes":[1,2],"tags":{"highway":"primary"}},
      {"type":"way","id":4,"nodes":[1,2],"tags":{"highway":"residential"}},
      {"type":"way","id":5,"nodes":[1,2],"tags":{"highway":"unclassified"}},
      {"type":"way","id":6,"nodes":[1,2],"tags":{"highway":"trunk"}}
    ]}"#;
    for id in 1..=6 {
        assert_eq!(
            surface_of(json, id),
            SurfaceType::Asphalt,
            "la vía {id} sin etiqueta surface tiene que ser asfalto"
        );
    }
}

#[test]
fn track_without_surface_stays_unpaved() {
    let json = r#"{"elements":[
      {"type":"node","id":1,"lat":40.1810,"lon":-5.6120},
      {"type":"node","id":2,"lat":40.1810,"lon":-5.6110},
      {"type":"way","id":7,"nodes":[1,2],"tags":{"highway":"track"}},
      {"type":"way","id":8,"nodes":[1,2],"tags":{"highway":"track","tracktype":"grade1"}},
      {"type":"way","id":9,"nodes":[1,2],"tags":{"highway":"track","tracktype":"grade4"}}
    ]}"#;
    for id in 7..=9 {
        let surface = surface_of(json, id);
        assert!(
            !matches!(surface, SurfaceType::Asphalt),
            "un camino de tierra no puede salir asfaltado (vía {id}: {surface:?})"
        );
    }
}

#[test]
fn explicit_unpaved_surface_wins_on_paved_road_classes() {
    let json = r#"{"elements":[
      {"type":"node","id":1,"lat":40.1810,"lon":-5.6120},
      {"type":"node","id":2,"lat":40.1810,"lon":-5.6110},
      {"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"tertiary","surface":"gravel"}},
      {"type":"way","id":11,"nodes":[1,2],"tags":{"highway":"tertiary","surface":"unpaved"}},
      {"type":"way","id":12,"nodes":[1,2],"tags":{"highway":"unclassified","surface":"compacted"}},
      {"type":"way","id":13,"nodes":[1,2],"tags":{"highway":"tertiary","surface":"dirt"}},
      {"type":"way","id":14,"nodes":[1,2],"tags":{"highway":"primary","surface":"asphalt"}},
      {"type":"way","id":15,"nodes":[1,2],"tags":{"highway":"tertiary","surface":"paved"}}
    ]}"#;
    assert_eq!(surface_of(json, 10), SurfaceType::Gravel);
    assert_eq!(surface_of(json, 11), SurfaceType::Dirt);
    assert_eq!(surface_of(json, 12), SurfaceType::Gravel);
    assert_eq!(surface_of(json, 13), SurfaceType::Dirt);
    assert_eq!(surface_of(json, 14), SurfaceType::Asphalt);
    assert_eq!(surface_of(json, 15), SurfaceType::Asphalt);
}
