// SPDX-License-Identifier: AGPL-3.0-or-later

//! Which houses of the map hold a business, and what their board reads.
//!
//! A shop is a building tagged as one, or the building a shop point stands in or against. Only
//! these houses get a shop window, an awning and a name.

use std::collections::BTreeMap;

use terracorsa_core_geo::{OsmData, OsmNode};
use terracorsa_road_solver::shopfront::ShopSign;

/// `amenity` values that open onto the street with a shop front.
const SHOP_AMENITIES: [&str; 10] = [
    "bar", "cafe", "restaurant", "pub", "fast_food", "pharmacy", "bank", "post_office",
    "ice_cream", "marketplace",
];
/// `shop` values are free text: these are the common ones a building carries as its only tag.
const SHOP_VALUES: [&str; 24] = [
    "yes", "bakery", "supermarket", "convenience", "butcher", "greengrocer", "clothes",
    "hairdresser", "hardware", "kiosk", "newsagent", "florist", "shoes", "furniture",
    "electronics", "confectionery", "deli", "tobacco", "optician", "jewelry", "books",
    "beauty", "car_repair", "doityourself",
];
/// A point this far from a wall still belongs to that house (m).
const POINT_REACH_M: f64 = 4.0;

fn is_business(value: &str) -> bool {
    let low = value.trim().to_ascii_lowercase();
    SHOP_AMENITIES.contains(&low.as_str()) || SHOP_VALUES.contains(&low.as_str())
}

fn sign(name: Option<&str>) -> ShopSign {
    let (runs, columns) = terracorsa_ac_formats::text_runs(name.unwrap_or_default());
    ShopSign { runs, columns }
}

/// Distance from `p` to a footprint, zero inside it.
fn distance_to(poly: &[[f64; 2]], p: [f64; 2]) -> f64 {
    let n = poly.len();
    let mut inside = false;
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
        {
            inside = !inside;
        }
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / (dx * dx + dz * dz).max(1e-9))
            .clamp(0.0, 1.0);
        best = best.min((p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dz * t));
    }
    if inside {
        0.0
    } else {
        best
    }
}

/// The businesses of `osm`, keyed by the id the mesher knows each building by.
pub(super) fn shop_fronts(osm: &OsmData) -> BTreeMap<u64, ShopSign> {
    let mut out = BTreeMap::new();
    for b in &osm.buildings {
        if b.amenity_or_shop.as_deref().is_some_and(is_business) {
            out.insert(b.id.unsigned_abs(), sign(b.name.as_deref()));
        }
    }
    let mut points: Vec<&OsmNode> = osm
        .nodes
        .values()
        .filter(|n| {
            n.tags.contains_key("shop")
                || n.tags.get("amenity").is_some_and(|v| SHOP_AMENITIES.contains(&v.as_str()))
        })
        .collect();
    points.sort_by_key(|n| n.id);
    for node in points {
        let p = [node.x, node.z];
        let nearest = osm
            .buildings
            .iter()
            .filter(|b| {
                b.polygon.len() >= 3
                    && (b.polygon[0][0] - p[0]).abs() < 80.0
                    && (b.polygon[0][1] - p[1]).abs() < 80.0
            })
            .map(|b| (distance_to(&b.polygon, p), b.id.unsigned_abs()))
            .filter(|&(d, _)| d <= POINT_REACH_M)
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        if let Some((_, id)) = nearest {
            let entry = out.entry(id).or_default();
            if entry.columns == 0 {
                *entry = sign(node.tags.get("name").map(String::as_str));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_businesses_count_and_a_point_finds_its_house() {
        assert!(is_business("bar") && is_business("Bakery"));
        assert!(!is_business("place_of_worship") && !is_business("townhall"));
        let poly = [[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]];
        assert_eq!(distance_to(&poly, [5.0, 4.0]), 0.0);
        assert!((distance_to(&poly, [13.0, 4.0]) - 3.0).abs() < 1e-9);
        assert!(sign(Some("Peña")).columns > 0);
        assert_eq!(sign(None).columns, 0);
    }
}
