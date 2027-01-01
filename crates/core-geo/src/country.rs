// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Which country a coordinate is in, roughly, for the countries of Europe and Latin America.
//!
//! The table is a list of latitude/longitude boxes read in order, first match wins, so it needs no
//! network and answers the same on every run. It is coarse on purpose: near a frontier it can name
//! the neighbour. It only picks per-country road defaults and the data-quality label; it never
//! decides which elevation or imagery source is asked, and it is never written on the track card
//! (that comes from the map's own boundaries).

/// `(ISO 3166-1 alpha-2, [min_lat, min_lon, max_lat, max_lon])`. Smaller countries come before
/// the larger ones whose box holds them.
const COUNTRY_BOXES: &[(&str, [f64; 4])] = &[
    // Europe: small states first.
    ("AD", [42.43, 1.41, 42.66, 1.79]),
    ("MC", [43.72, 7.40, 43.76, 7.44]),
    ("SM", [43.89, 12.40, 43.99, 12.52]),
    ("LI", [47.05, 9.47, 47.27, 9.64]),
    ("MT", [35.79, 14.17, 36.09, 14.58]),
    ("CY", [34.55, 32.25, 35.71, 34.60]),
    ("LU", [49.45, 5.74, 50.18, 6.52]),
    ("IS", [63.2, -24.6, 66.6, -13.4]),
    ("IE", [51.35, -10.7, 54.20, -5.95]),
    ("IE", [54.20, -10.7, 55.45, -7.45]),
    ("GB", [49.90, -6.50, 51.10, 1.45]),
    ("GB", [51.10, -5.80, 52.00, 1.80]),
    ("GB", [52.00, -5.40, 55.30, 1.80]),
    ("GB", [54.00, -8.20, 55.30, -5.40]),
    ("GB", [55.30, -7.70, 60.90, 0.00]),
    // Portugal: mainland boxes that stay on its side of the frontier, then the islands.
    ("PT", [36.90, -9.60, 39.00, -7.55]),
    ("PT", [39.00, -9.60, 39.70, -7.60]),
    ("PT", [39.70, -9.60, 41.75, -7.20]),
    ("PT", [32.3, -31.5, 39.8, -15.8]),
    ("ES", [27.5, -18.3, 29.5, -13.3]),
    ("ES", [36.0, -7.55, 42.6, 0.0]),
    ("ES", [41.75, -9.40, 43.40, -1.80]),
    ("ES", [38.6, 0.0, 41.3, 4.4]),
    ("NL", [51.45, 3.35, 53.55, 6.90]),
    ("BE", [49.50, 2.55, 51.45, 6.35]),
    ("CH", [45.83, 5.96, 47.75, 9.55]),
    ("AT", [46.40, 9.55, 47.70, 13.0]),
    ("AT", [46.65, 13.0, 48.75, 17.10]),
    ("SI", [45.45, 13.45, 46.65, 16.40]),
    ("XK", [41.85, 20.05, 43.25, 21.75]),
    ("ME", [41.85, 18.45, 43.35, 20.05]),
    ("AL", [39.65, 19.25, 42.20, 20.95]),
    ("MK", [40.85, 20.80, 42.35, 22.95]),
    ("BA", [42.55, 15.75, 45.15, 19.45]),
    ("HR", [42.40, 13.50, 46.55, 19.40]),
    ("IT", [43.80, 6.65, 46.50, 13.60]),
    ("IT", [37.90, 8.15, 43.80, 18.50]),
    ("IT", [36.60, 12.30, 38.30, 15.70]),
    ("FR", [42.33, -5.20, 49.50, 7.60]),
    ("FR", [49.50, -2.00, 50.20, 4.90]),
    ("FR", [50.20, 1.50, 50.85, 3.00]),
    ("FR", [41.30, 8.50, 43.05, 9.60]),
    ("DK", [54.55, 8.05, 57.80, 12.70]),
    ("DK", [54.95, 14.65, 55.35, 15.20]),
    ("DE", [47.25, 5.85, 55.05, 14.10]),
    ("CZ", [48.55, 12.10, 51.05, 18.85]),
    ("SK", [47.75, 16.85, 49.60, 22.55]),
    ("HU", [45.75, 16.10, 48.55, 22.90]),
    ("MD", [45.45, 26.65, 48.50, 30.15]),
    ("RO", [43.65, 20.25, 48.25, 29.75]),
    ("BG", [41.25, 22.35, 44.20, 28.65]),
    ("GR", [34.80, 19.35, 41.70, 26.65]),
    ("RS", [42.25, 18.85, 46.20, 23.00]),
    ("PL", [49.00, 14.10, 54.85, 24.15]),
    ("LT", [53.90, 20.95, 56.45, 26.85]),
    ("LV", [55.65, 20.95, 58.10, 28.25]),
    ("EE", [57.50, 21.75, 59.70, 28.25]),
    ("NO", [57.90, 4.50, 63.00, 11.80]),
    ("NO", [63.00, 7.00, 68.00, 15.50]),
    ("NO", [68.00, 12.00, 71.30, 31.20]),
    ("FI", [59.70, 20.50, 70.10, 31.60]),
    ("SE", [55.30, 11.10, 69.10, 24.20]),
    ("BY", [51.25, 23.20, 56.20, 32.80]),
    ("UA", [44.35, 22.10, 52.40, 40.25]),
    ("TR", [35.80, 26.00, 42.15, 44.80]),
    // Latin America: the Guianas, Central America and the Caribbean first.
    ("BZ", [15.85, -89.25, 18.50, -87.45]),
    ("SV", [13.10, -90.15, 14.45, -87.70]),
    ("GT", [13.70, -92.25, 17.85, -88.20]),
    ("HN", [13.00, -89.35, 16.55, -83.10]),
    ("NI", [10.70, -87.70, 15.05, -82.70]),
    ("CR", [8.00, -86.00, 11.20, -82.55]),
    ("PA", [7.15, -83.05, 9.70, -77.15]),
    ("CU", [19.80, -85.00, 23.30, -74.10]),
    ("HT", [18.00, -74.50, 20.10, -71.65]),
    ("DO", [17.45, -72.00, 19.95, -68.30]),
    ("PR", [17.90, -67.30, 18.55, -65.20]),
    ("SR", [1.85, -58.05, 6.05, -54.00]),
    ("GF", [2.10, -54.55, 5.80, -51.60]),
    ("GY", [1.15, -61.40, 8.60, -57.20]),
    // United States: the 48 states in boxes that leave out most of Canada and Mexico, and Hawaii.
    ("US", [32.75, -125.00, 49.00, -95.00]),
    ("US", [32.75, -95.00, 46.50, -84.70]),
    ("US", [41.70, -87.00, 45.90, -83.20]),
    ("US", [32.75, -84.70, 41.70, -69.90]),
    ("US", [41.70, -78.90, 43.20, -69.90]),
    ("US", [43.20, -76.00, 45.00, -66.95]),
    ("US", [45.00, -70.80, 47.30, -67.80]),
    ("US", [32.00, -113.00, 32.75, -79.00]),
    ("US", [29.80, -102.30, 32.00, -79.00]),
    ("US", [24.40, -97.00, 29.80, -79.90]),
    ("US", [18.80, -160.50, 22.40, -154.70]),
    ("MX", [17.85, -117.20, 32.75, -92.00]),
    ("MX", [14.50, -106.00, 17.85, -92.20]),
    ("MX", [17.85, -92.00, 21.65, -86.70]),
    ("UY", [-35.00, -58.20, -30.10, -53.10]),
    ("PY", [-27.60, -62.65, -19.30, -54.25]),
    ("EC", [-5.00, -81.10, 1.45, -75.20]),
    ("VE", [0.60, -72.00, 12.25, -59.80]),
    ("CO", [-4.25, -79.05, 12.50, -66.85]),
    ("CL", [-56.00, -75.80, -32.00, -70.00]),
    ("CL", [-32.00, -72.00, -17.50, -69.00]),
    ("PE", [-18.40, -81.40, -0.05, -68.65]),
    ("BO", [-22.90, -69.65, -9.65, -57.45]),
    ("AR", [-55.10, -73.60, -21.80, -57.60]),
    ("AR", [-28.20, -57.60, -25.50, -53.65]),
    ("BR", [-33.75, -74.00, 5.30, -34.75]),
];

/// ISO 3166-1 alpha-2 code of the country under `(lat, lon)`, or `None` outside the countries of
/// the table.
pub fn country_code_at(lat: f64, lon: f64) -> Option<&'static str> {
    COUNTRY_BOXES
        .iter()
        .find(|(_, [min_lat, min_lon, max_lat, max_lon])| {
            (*min_lat..=*max_lat).contains(&lat) && (*min_lon..=*max_lon).contains(&lon)
        })
        .map(|(code, _)| *code)
}

/// The notice a stage outside Spain carries wherever data quality is shown, or `None` in Spain,
/// the only country whose sources and road rules have been checked on real stages.
pub fn experimental_notice(lat: f64, lon: f64) -> Option<String> {
    let code = country_code_at(lat, lon);
    if code == Some("ES") {
        return None;
    }
    Some(format!(
        "Zona experimental ({}): datos y normas de carretera sin comprobar aquí. Si conoces una \
         fuente abierta mejor para tu país, mira docs/paises.md.",
        code.unwrap_or("país sin identificar")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_inside_each_country_names_it() {
        for (code, lat, lon) in [
            ("GB", 53.0, -1.5), ("IE", 53.0, -8.0), ("FR", 46.0, 2.0), ("BE", 50.6, 4.6),
            ("DE", 51.0, 10.0), ("IT", 43.0, 12.0), ("PT", 40.0, -8.0), ("ES", 40.0, -4.0),
            ("AT", 47.3, 14.5), ("NO", 61.0, 9.0), ("SE", 62.0, 15.0), ("FI", 62.0, 26.0),
            ("PL", 52.0, 19.0), ("RO", 46.0, 25.0), ("GR", 39.0, 22.0), ("MT", 35.9, 14.4),
            ("CY", 35.0, 33.0), ("IS", 65.0, -18.0), ("MX", 20.0, -100.0), ("GT", 15.0, -90.8),
            ("CO", 5.0, -74.0), ("BR", -15.0, -48.0), ("AR", -35.0, -65.0), ("CL", -37.0, -72.0),
            ("US", 39.0, -105.0), ("US", 35.6, -83.5), ("US", 44.3, -71.3), ("US", 31.0, -98.0),
            ("US", 27.0, -81.0), ("US", 19.8, -155.5), ("MX", 32.5, -115.0), ("MX", 25.7, -100.3),
            ("PE", -13.0, -73.0), ("UY", -33.0, -56.0), ("GY", 5.0, -59.0), ("SR", 4.0, -56.0),
        ] {
            assert_eq!(country_code_at(lat, lon), Some(code), "{lat} {lon}");
        }
        assert_eq!(country_code_at(35.3, 138.7), None);
        assert_eq!(country_code_at(43.65, -79.38), None);
    }

    #[test]
    fn only_spain_is_not_experimental() {
        assert_eq!(experimental_notice(40.0, -4.0), None);
        assert!(experimental_notice(40.0, -8.0).is_some_and(|n| n.contains("(PT)")));
        assert!(experimental_notice(-35.0, -65.0).is_some_and(|n| n.contains("(AR)")));
    }
}
