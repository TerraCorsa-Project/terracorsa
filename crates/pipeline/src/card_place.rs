// SPDX-License-Identifier: AGPL-3.0-or-later

//! The city and the country of the Content Manager card, read from the OSM data the build already
//! has.
//!
//! `ui/ui_track.json` shows a gap where other tracks write the city when the card leaves it empty,
//! and a build knows plenty of places: the settlement nodes of the box it loaded, and — when a
//! region is installed — the ones of the districts around it, which is where the town that names a
//! stage usually sits. The choice is a pure function of those nodes and one anchor, so two builds
//! of the same box pick the same name.
//!
//! The anchor is the start of the route for a rally stage or a circuit, and the centre of the
//! area for an open world: the driver reads the card as "where the stage starts".
//!
//! A bigger place is allowed to be farther: each candidate is scored by its distance divided by
//! the weight of its `place` kind, and the smallest score wins. A town may be two and a half times
//! as far as a hamlet before it loses, a village one and a half, and a plot of land or a
//! neighbourhood never names the card at all. Outside [`CARD_PLACE_REACH_M`] nothing is offered: a
//! name from the next province would be a guess, and an empty city is the honest answer.

use std::path::Path;

use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_core_geo::providers::osm::{AdminCountry, SETTLEMENT_PLACE_VALUES};
use terracorsa_core_geo::providers::regions::{RegionCatalog, RegionStore};
use terracorsa_core_geo::types::{BoundingBox, OsmData, OsmNode, PlaceArea};
use terracorsa_road_solver::Point2;

/// OSM `place` values that name a settlement: a square, a neighbourhood or a plot of land close to
/// the route is not the city of the card.
pub const SETTLEMENT_PLACES: &[&str] = SETTLEMENT_PLACE_VALUES;

/// How far from the anchor a settlement may sit and still name the card, in metres.
pub const CARD_PLACE_REACH_M: f64 = 8_000.0;

/// Keys that name the country of a place in OSM, in the order they are trusted.
const COUNTRY_TAGS: &[&str] = &["is_in:country", "addr:country"];

/// A named settlement read from OSM.
#[derive(Debug, Clone, PartialEq)]
pub struct Settlement {
    /// OSM id, which makes the pick independent of the order the places arrive in: the node id,
    /// or the way/relation id of a settlement drawn as an area, made negative so the two kinds of
    /// id never shadow each other.
    pub id: i64,
    /// The `place` value (`city`, `town`, `village`, `hamlet`, `municipality`).
    pub kind: String,
    /// The `name` tag, trimmed.
    pub name: String,
    /// Country the node declares (`is_in:country` or `addr:country`), when it declares one.
    pub country: Option<String>,
    /// Local metres, as the projection of the build.
    pub x: f64,
    pub z: f64,
}

impl Settlement {
    /// Everything the card needs from one OSM node, or `None` when it is not a named settlement.
    pub fn from_node(node: &OsmNode) -> Option<Self> {
        let kind = node.tags.get("place")?.trim().to_ascii_lowercase();
        if !SETTLEMENT_PLACES.contains(&kind.as_str()) {
            return None;
        }
        let name = node.tags.get("name")?.trim().to_string();
        if name.is_empty() {
            return None;
        }
        let country = COUNTRY_TAGS.iter().find_map(|key| {
            node.tags
                .get(*key)
                .map(|value| value.trim())
                .filter(|value| !value.is_empty())
                .map(str::to_string)
        });
        Some(Self {
            id: node.id,
            kind,
            name,
            country,
            x: node.x,
            z: node.z,
        })
    }

    /// The same, for a settlement the map draws as an area instead of labelling with a node.
    ///
    /// The area keeps its OSM id made negative: way and relation ids are counted apart from node
    /// ids, so a way 300 and a node 300 are two different places and must not shadow each other
    /// when the lists are merged.
    pub fn from_area(area: &PlaceArea) -> Option<Self> {
        let kind = area.kind.trim().to_ascii_lowercase();
        if !SETTLEMENT_PLACES.contains(&kind.as_str()) {
            return None;
        }
        let name = area.name.trim();
        if name.is_empty() {
            return None;
        }
        Some(Self {
            id: -area.id,
            kind,
            name: name.to_string(),
            country: None,
            x: area.x,
            z: area.z,
        })
    }
}

/// How much farther a settlement of `kind` may be before a smaller one wins.
///
/// The figures keep the order a person would: a city over a town over a village over a hamlet,
/// and a municipality — the whole administrative term — at the level of a town.
pub fn place_weight(kind: &str) -> f64 {
    match kind {
        "city" => 4.0,
        "town" => 2.5,
        "municipality" => 2.0,
        "village" => 1.6,
        "hamlet" => 1.0,
        _ => 1.0,
    }
}

/// Named settlements of the OSM data the build loaded, one entry per place.
///
/// Both spellings count: the labelled node, and the outline of the place, whose label point is
/// all the card needs. A place drawn both ways appears twice under the same name, and the pick
/// then chooses whichever of the two points is nearer the anchor — the name is the same.
pub fn settlements_of(osm: &OsmData) -> Vec<Settlement> {
    let mut out: Vec<Settlement> = osm.nodes.values().filter_map(Settlement::from_node).collect();
    out.extend(osm.place_areas.iter().filter_map(Settlement::from_area));
    out.sort_by_key(|place| place.id);
    out
}

/// The settlement a zone is known by: the biggest one inside `polygon`, and between equals the one
/// nearest its middle. The administrative terms do not count: their point is nowhere in particular.
pub fn main_settlement<'a>(places: &'a [Settlement], polygon: &[Point2]) -> Option<&'a Settlement> {
    if polygon.len() < 3 {
        return None;
    }
    let n = polygon.len() as f64;
    let mid_x = polygon.iter().map(|p| p.x).sum::<f64>() / n;
    let mid_z = polygon.iter().map(|p| p.z).sum::<f64>() / n;
    let from_middle = |place: &Settlement| (place.x - mid_x).hypot(place.z - mid_z);
    places
        .iter()
        .filter(|place| place.kind != "municipality")
        .filter(|place| terracorsa_road_solver::water::point_in_ring(place.x, place.z, polygon))
        .min_by(|a, b| {
            place_weight(&b.kind)
                .total_cmp(&place_weight(&a.kind))
                .then_with(|| from_middle(a).total_cmp(&from_middle(b)))
                .then_with(|| a.id.cmp(&b.id))
        })
}

/// Adds `places` to `base`, keeping the first entry of each node id.
pub fn merge_settlements(base: &mut Vec<Settlement>, places: Vec<Settlement>) {
    for place in places {
        if !base.iter().any(|known| known.id == place.id) {
            base.push(place);
        }
    }
    base.sort_by_key(|place| place.id);
}

/// The settlement that names the card, or `None` when there is none within [`CARD_PLACE_REACH_M`]
/// of `anchor`.
///
/// The choice does not depend on the order of `places`: the score is compared first, then the
/// distance, then the name and finally the node id, so two entries with the same score and
/// distance still resolve the same way on every run.
pub fn pick_card_place(
    places: &[Settlement],
    anchor: [f64; 2],
    reach_m: f64,
) -> Option<&Settlement> {
    places
        .iter()
        .filter_map(|place| {
            let distance = (place.x - anchor[0]).hypot(place.z - anchor[1]);
            if !distance.is_finite() || distance > reach_m {
                return None;
            }
            let score = distance / place_weight(&place.kind);
            Some((score, distance, place))
        })
        .min_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.total_cmp(&b.1))
                .then_with(|| a.2.name.cmp(&b.2.name))
                .then_with(|| a.2.id.cmp(&b.2.id))
        })
        .map(|(_, _, place)| place)
}

/// The city of the card: the name of the settlement of the loaded data that names `anchor`.
pub fn card_city(places: &[Settlement], anchor: [f64; 2]) -> Option<String> {
    pick_card_place(places, anchor, CARD_PLACE_REACH_M).map(|place| place.name.clone())
}

/// What the build knows about the country of the card, most trustworthy first.
#[derive(Debug, Clone, Copy, Default)]
pub struct CountrySources<'a> {
    /// The `admin_level=2` boundary the anchor sits in, when a query answered for that point. The
    /// only source that is right anywhere on Earth, and the only one that says it in English.
    pub boundary: Option<&'a AdminCountry>,
    /// Country the installed region hangs from in the region tree (Geofabrik names it in English).
    pub region: Option<&'a str>,
    /// Settlements of the box that carry a country tag themselves.
    pub places: &'a [Settlement],
    /// Anchor of the card, in local metres.
    pub anchor: [f64; 2],
}

/// The country the card writes, or an empty string when nothing names one.
///
/// An empty country is the honest answer for a build that could not learn where it is: Content
/// Manager leaves the field blank, and a wrong country is worse than a blank one. The boundary
/// that contains the point wins, because it is the only source that works outside the regions a
/// user may or may not have installed; then the name of the region the extract came from; and
/// last the country a village of the box declares about itself.
pub fn card_country(sources: CountrySources<'_>) -> String {
    sources
        .boundary
        .and_then(AdminCountry::label)
        .map(str::to_string)
        .or_else(|| {
            sources
                .region
                .map(str::trim)
                .filter(|name| !name.is_empty())
                .map(str::to_string)
        })
        .or_else(|| tagged_country(sources.places, sources.anchor))
        .unwrap_or_default()
}

/// The country a place of the loaded box declares (`is_in:country`, then `addr:country`).
///
/// Only the settlements near the anchor are read: a building of another country inside a box that
/// crosses a frontier must not name the card.
pub fn tagged_country(places: &[Settlement], anchor: [f64; 2]) -> Option<String> {
    let mut best: Option<(f64, &str, &str)> = None;
    for place in places {
        let Some(country) = place.country.as_deref() else {
            continue;
        };
        let distance = (place.x - anchor[0]).hypot(place.z - anchor[1]);
        if !distance.is_finite() || distance > CARD_PLACE_REACH_M {
            continue;
        }
        let improves = match best {
            None => true,
            Some((best_distance, best_name, best_country)) => {
                distance < best_distance
                    || (distance == best_distance
                        && (place.name.as_str(), country) < (best_name, best_country))
            }
        };
        if improves {
            best = Some((distance, place.name.as_str(), country));
        }
    }
    best.map(|(_, _, country)| country.to_string())
}

/// Country of the installed regions that cover `bbox`, read from the cached region tree.
///
/// The tree is Geofabrik's: a continent holds countries, a country holds its districts. The walk
/// climbs from the installed region to the entry whose parent is top level, which is the country,
/// and returns its name (a district hands back the country it hangs from, a country hands back
/// itself). Nothing is asked of the network: a cache without the index answers `None`, and the
/// card then writes no country rather than a made-up one.
pub fn region_country(cache_dir: Option<&Path>, bbox: &BoundingBox) -> Option<String> {
    let root = cache_dir
        .map(Path::to_path_buf)
        .unwrap_or_else(terracorsa_core_geo::providers::cache::default_geo_cache_dir);
    let store = RegionStore::from_cache_dir(&root);
    let mut catalog = RegionCatalog::new(&root);
    if !matches!(catalog.load(), Ok(true)) {
        return None;
    }
    let mut ids: Vec<String> = store
        .regions_covering(bbox)
        .into_iter()
        .map(|(meta, _)| meta.id)
        .collect();
    ids.sort();
    ids.into_iter().find_map(|id| country_of(&catalog, &id))
}

/// Name of the country `id` hangs from, walking the region tree up through its parents.
pub fn country_of(catalog: &RegionCatalog, id: &str) -> Option<String> {
    let mut current = catalog.get(id)?;
    loop {
        let parent = catalog.get(current.parent()?)?;
        if parent.parent().is_none() {
            return Some(current.name.clone());
        }
        current = parent;
    }
}

/// Box of `reach_m` metres around a projected point, in WGS84.
pub fn place_reach_bbox(
    proj: &LocalProjection,
    x: f64,
    z: f64,
    reach_m: f64,
) -> Option<BoundingBox> {
    let (lat, lon) = proj.unproject(x, z);
    let d_lat = reach_m / 111_111.0;
    let cos_lat = lat.to_radians().cos().abs().max(0.2);
    let d_lon = reach_m / (111_111.0 * cos_lat);
    BoundingBox::new(lat - d_lat, lon - d_lon, lat + d_lat, lon + d_lon).ok()
}

/// Settlements of the installed regions within [`CARD_PLACE_REACH_M`] of `anchor`.
///
/// The box of a stage is a corridor; the town that names it usually sits outside. Only the cells
/// already on disk are read, so this never asks the network and answers nothing when no region is
/// installed. Both the labelled nodes and the outlines of the places are read: a settlement mapped
/// only as an area has no node to find.
pub fn settlements_around(
    store: &RegionStore,
    proj: &LocalProjection,
    anchor: [f64; 2],
) -> Vec<Settlement> {
    let Some(bbox) = place_reach_bbox(proj, anchor[0], anchor[1], CARD_PLACE_REACH_M) else {
        return Vec::new();
    };
    let mut out: Vec<Settlement> = store
        .place_nodes(&bbox, proj)
        .iter()
        .filter_map(Settlement::from_node)
        .collect();
    out.extend(
        store
            .place_areas(&bbox, proj)
            .iter()
            .filter_map(Settlement::from_area),
    );
    out.sort_by_key(|place| place.id);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn place(id: i64, kind: &str, name: &str, x: f64, z: f64) -> Settlement {
        Settlement {
            id,
            kind: kind.to_string(),
            name: name.to_string(),
            country: None,
            x,
            z,
        }
    }

    /// Builds the OSM data of a handful of tagged nodes, one per `(id, tags, x)`.
    fn nodes(entries: &[(i64, &[(&str, &str)], f64)]) -> OsmData {
        let mut osm = OsmData::empty(39.0, -1.0);
        for (id, tags, x) in entries {
            let mut node = OsmNode {
                id: *id,
                lat: 39.0,
                lon: -1.0,
                x: *x,
                z: 0.0,
                tags: std::collections::HashMap::new(),
            };
            for (key, value) in tags.iter() {
                node.tags.insert((*key).to_string(), (*value).to_string());
            }
            osm.nodes.insert(*id, node);
        }
        osm
    }

    /// The nearest of two places of the same kind wins.
    #[test]
    fn a_zone_is_known_by_its_biggest_settlement_and_not_by_the_one_in_its_middle() {
        let place = |id: i64, kind: &str, name: &str, x: f64, z: f64| Settlement {
            id,
            kind: kind.to_string(),
            name: name.to_string(),
            country: None,
            x,
            z,
        };
        let places = vec![
            place(1, "hamlet", "Aldea", 0.0, 0.0),
            place(2, "town", "Villa", 1800.0, 900.0),
            place(3, "municipality", "Término", 10.0, 0.0),
            place(4, "city", "Ciudad", 9000.0, 0.0),
        ];
        let zone: Vec<Point2> = [(-2000.0, -1000.0), (2000.0, -1000.0), (2000.0, 1000.0), (-2000.0, 1000.0)]
            .map(|(x, z)| Point2::new(x, z))
            .to_vec();
        assert_eq!(main_settlement(&places, &zone).map(|p| p.name.as_str()), Some("Villa"));
        assert!(main_settlement(&places[3..], &zone).is_none());
        assert!(main_settlement(&places, &[]).is_none());
    }

    #[test]
    fn the_nearest_settlement_names_the_card() {
        let places = vec![
            place(1, "village", "Lejos", 0.0, 5_000.0),
            place(2, "village", "Cerca", 0.0, 900.0),
        ];
        let picked = pick_card_place(&places, [0.0, 0.0], CARD_PLACE_REACH_M).expect("a place");
        assert_eq!(picked.name, "Cerca");
    }

    /// A bigger place takes the card when it is close: twice the distance of a hamlet is enough
    /// for a town, five times is not, and the plot-of-land-sized names never take it.
    #[test]
    fn a_bigger_place_wins_only_when_it_is_close() {
        let town_close = vec![
            place(1, "hamlet", "Aldea", 0.0, 600.0),
            place(2, "town", "Villa", 0.0, 1_200.0),
        ];
        assert_eq!(
            pick_card_place(&town_close, [0.0, 0.0], CARD_PLACE_REACH_M)
                .map(|place| place.name.as_str()),
            Some("Villa"),
            "a town twice as far as the hamlet has to name the card"
        );

        let town_far = vec![
            place(1, "hamlet", "Aldea", 0.0, 600.0),
            place(2, "town", "Villa", 0.0, 3_000.0),
        ];
        assert_eq!(
            pick_card_place(&town_far, [0.0, 0.0], CARD_PLACE_REACH_M)
                .map(|place| place.name.as_str()),
            Some("Aldea"),
            "five times the distance of a hamlet is not close"
        );

        let city_close = vec![
            place(1, "village", "Pueblo", 0.0, 2_000.0),
            place(2, "city", "Ciudad", 0.0, 4_500.0),
        ];
        assert_eq!(
            pick_card_place(&city_close, [0.0, 0.0], CARD_PLACE_REACH_M)
                .map(|place| place.name.as_str()),
            Some("Ciudad"),
            "a city twice as far as a village still names the card"
        );

        let only_small = vec![
            place(1, "hamlet", "Aldea", 0.0, 600.0),
            place(2, "village", "Pueblo", 0.0, 6_000.0),
        ];
        assert_eq!(
            pick_card_place(&only_small, [0.0, 0.0], CARD_PLACE_REACH_M)
                .map(|place| place.name.as_str()),
            Some("Aldea"),
            "a village ten times as far as the hamlet does not take the card"
        );
    }

    /// Nothing within the reach, nothing on the card; the same names in another order pick the
    /// same one.
    #[test]
    fn the_pick_is_bounded_and_does_not_depend_on_the_order() {
        let far = vec![place(1, "city", "Ciudad", 0.0, CARD_PLACE_REACH_M + 1.0)];
        assert!(pick_card_place(&far, [0.0, 0.0], CARD_PLACE_REACH_M).is_none());

        let mut forward = vec![
            place(3, "village", "Uno", 100.0, 0.0),
            place(4, "village", "Dos", -100.0, 0.0),
        ];
        let mut backward = forward.clone();
        backward.reverse();
        let a = pick_card_place(&forward, [0.0, 0.0], CARD_PLACE_REACH_M).map(|p| p.name.clone());
        let b = pick_card_place(&backward, [0.0, 0.0], CARD_PLACE_REACH_M).map(|p| p.name.clone());
        assert_eq!(a, b, "the same places in another order picked another one");
        assert_eq!(
            a.as_deref(),
            Some("Dos"),
            "two places at the same distance resolve by name"
        );

        forward.clear();
        assert!(pick_card_place(&forward, [0.0, 0.0], CARD_PLACE_REACH_M).is_none());
    }

    /// A plot of land or a neighbourhood never names the card, and neither does an unnamed one.
    #[test]
    fn only_settlements_with_a_name_are_candidates() {
        let osm = nodes(&[
            (1, &[("place", "locality"), ("name", "Parcela")], 10.0),
            (2, &[("place", "village")], 20.0),
            (3, &[("place", "hamlet"), ("name", "  ")], 30.0),
            (4, &[("place", "village"), ("name", "Pueblo")], 40.0),
        ]);

        let places = settlements_of(&osm);
        assert_eq!(places.len(), 1, "{places:?}");
        assert_eq!(places[0].name, "Pueblo");
        assert_eq!(card_city(&places, [0.0, 0.0]).as_deref(), Some("Pueblo"));
    }

    /// The country comes from the place tags, nearest first, and never from a country that is not
    /// declared.
    #[test]
    fn the_country_is_what_the_place_declares() {
        let osm = nodes(&[(1, &[("place", "village"), ("name", "Pueblo")], 1_000.0)]);
        let places = settlements_of(&osm);
        assert_eq!(tagged_country(&places, [0.0, 0.0]), None);

        let osm = nodes(&[
            (1, &[("place", "village"), ("name", "Pueblo")], 1_000.0),
            (
                2,
                &[
                    ("place", "town"),
                    ("name", "Villa"),
                    ("addr:country", "ES"),
                ],
                2_000.0,
            ),
            (
                3,
                &[
                    ("place", "hamlet"),
                    ("name", "Aldea"),
                    ("is_in:country", "Francia"),
                ],
                500.0,
            ),
        ]);
        let places = settlements_of(&osm);
        assert_eq!(
            tagged_country(&places, [0.0, 0.0]).as_deref(),
            Some("Francia"),
            "the nearest place with a country names it"
        );
    }

    /// A point inside a fake `admin_level=2` boundary takes its name, in English, from the answer
    /// the map gives for that point, whatever the box or the installed regions know.
    #[test]
    fn a_point_inside_a_country_boundary_gets_that_country_on_the_card() {
        use terracorsa_core_geo::providers::osm::parse_is_in_country;

        let payload = r#"{"elements":[
            {"type":"area","id":3600000001,"tags":{"boundary":"administrative","admin_level":"4","name":"Region"}},
            {"type":"area","id":3600000002,"tags":{"boundary":"administrative","admin_level":"2","name":"Pays Exemple","name:en":"Exampleland","ISO3166-1":"EX"}}
        ]}"#;
        let boundary = parse_is_in_country(payload).unwrap().expect("a country");
        let places = vec![place(1, "village", "Pueblo", 0.0, 900.0)];

        let country = card_country(CountrySources {
            boundary: Some(&boundary),
            region: None,
            places: &places,
            anchor: [0.0, 0.0],
        });

        assert_eq!(country, "Exampleland");
    }

    /// Offline, with no boundary answer and no region installed, the card leaves the country
    /// empty: an empty field is the honest answer, and a made-up country is not.
    #[test]
    fn without_boundary_or_region_the_country_is_empty() {
        let places = vec![place(1, "village", "Pueblo", 0.0, 900.0)];
        let country = card_country(CountrySources {
            boundary: None,
            region: None,
            places: &places,
            anchor: [0.0, 0.0],
        });
        assert_eq!(country, "");
    }

    /// The order of trust: the boundary, then the region the extract came from, then what a place
    /// of the box says about itself.
    #[test]
    fn the_boundary_wins_over_the_region_and_the_tags() {
        use terracorsa_core_geo::providers::osm::AdminCountry;

        let boundary = AdminCountry {
            name_en: Some("Exampleland".to_string()),
            name: Some("Pays Exemple".to_string()),
            iso_code: Some("EX".to_string()),
        };
        let tagged = Settlement {
            country: Some("EX".to_string()),
            ..place(1, "village", "Pueblo", 0.0, 900.0)
        };
        let places = vec![tagged];
        let anchor = [0.0, 0.0];

        assert_eq!(
            card_country(CountrySources {
                boundary: Some(&boundary),
                region: Some("Regionland"),
                places: &places,
                anchor,
            }),
            "Exampleland"
        );
        assert_eq!(
            card_country(CountrySources {
                boundary: None,
                region: Some("Regionland"),
                places: &places,
                anchor,
            }),
            "Regionland"
        );
        assert_eq!(
            card_country(CountrySources {
                boundary: None,
                region: None,
                places: &places,
                anchor,
            }),
            "EX"
        );
    }

    /// A settlement the map draws as an area, with no node anywhere, still names the card.
    #[test]
    fn a_place_drawn_as_an_area_names_the_card_without_a_node() {
        use terracorsa_core_geo::types::PlaceArea;

        let mut osm = nodes(&[]);
        osm.place_areas.push(PlaceArea {
            id: 700,
            kind: "village".to_string(),
            name: "Pueblo".to_string(),
            x: 0.0,
            z: 1_200.0,
        });
        osm.place_areas.push(PlaceArea {
            id: 701,
            kind: "town".to_string(),
            name: "Villa".to_string(),
            x: 0.0,
            z: 1_500.0,
        });

        let places = settlements_of(&osm);
        assert_eq!(places.len(), 2, "{places:?}");
        assert_eq!(
            card_city(&places, [0.0, 0.0]).as_deref(),
            Some("Villa"),
            "a town two and a half times as far as a village still names the card"
        );
        // The area keeps its id made negative, so a way 700 never shadows a node 700.
        assert!(places.iter().all(|place| place.id < 0), "{places:?}");
    }
}

