// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Per-country traffic-sign rules (generic speed limits, curve warning thresholds, town
//! boundary signage, placement side, and advance warning distances).
//!
//! Adding another country requires adding one [`SignRules`] table to [`COUNTRY_SIGN_RULES`].

use terracorsa_ac_formats::country_code_from_traffic_sign;
use terracorsa_core_geo::{country_code_at, OsmData};
use terracorsa_road_solver::HighwayKind as SolverHighwayKind;

/// Road-sign placement and deduction rules for a country or convention baseline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SignRules {
    /// ISO 3166-1 alpha-2 country code (or `"EU"` for the generic European baseline).
    pub country: &'static str,
    /// `true` for right-hand traffic (signs placed on the right), `false` for left-hand traffic.
    pub right_hand_traffic: bool,
    /// Generic motorway speed limit outside town (`km/h`).
    pub motorway_rural_kmh: u16,
    /// Generic motorway speed limit inside an urban corridor (`km/h`).
    pub motorway_urban_kmh: u16,
    /// Generic speed limit on conventional roads outside town (`km/h`).
    pub conventional_rural_kmh: u16,
    /// Generic speed limit on urban through-roads ("travesías": primary/secondary/trunk) (`km/h`).
    pub urban_travesia_kmh: u16,
    /// Generic speed limit on urban streets with two or more lanes per direction (`km/h`).
    pub urban_multi_lane_kmh: u16,
    /// Generic speed limit on urban streets with one lane per direction (`km/h`).
    pub urban_single_lane_kmh: u16,
    /// Generic speed limit on shared-surface urban streets ("plataforma única") (`km/h`).
    pub urban_shared_surface_kmh: u16,
    /// Reference speed of an unpaved road (`km/h`): a track has no posted limit, so the curve rules
    /// judge it with the speed its surface allows. A neighbouring value in every table keeps the
    /// generator and the audit reading the same number.
    pub unpaved_reference_kmh: u16,
    /// Whether town entry/exit plates (`S-500` / `S-510` or Vienna `E,9a` / `E,9b`) are posted.
    pub emit_town_boundary_signs: bool,
    /// Minimum longitudinal spacing between two signs on the same side (`m`), except logical pairs.
    pub min_same_side_spacing_m: f64,
    /// Maximum straight gap (`m`) between consecutive sharp curves on conventional roads before
    /// grouping them under a single `P-14` successive-curves warning.
    pub curve_group_gap_rural_m: f64,
    /// Maximum gap (`m`) between consecutive sharp curves in urban/low-speed sections for `P-14`.
    pub curve_group_gap_urban_m: f64,
    /// Width ratio threshold (`bridge_width / approach_width`) below which `P-17` narrowing fires.
    pub bridge_narrowing_ratio: f64,
    /// Minimum sustained road grade (`rise / run`) that triggers a `P-16` steep-grade warning.
    pub steep_grade_threshold: f64,
    /// Maximum radius thresholds `(min_speed_kmh, max_radius_m)` checked descending by speed.
    pub curve_radius_thresholds: &'static [(u16, f64)],
    /// Advance warning distances `(min_speed_kmh, distance_m)` checked descending by speed.
    pub advance_warning_distances: &'static [(u16, f64)],
}

/// Spanish traffic-sign rules.
///
/// Sources:
/// - Reglamento General de Circulación (RGC, RD 1428/2003, amended by RD 970/2020):
///   - art. 48.1.a: `120 km/h` on motorways/autovías, `90 km/h` on conventional roads (`trunk`,
///     `primary`, `secondary`, `tertiary`, `unclassified`).
///   - art. 50.1 (RD 970/2020): `20 km/h` on shared carriageway/sidewalk streets (`living_street`),
///     `30 km/h` on single-lane-per-direction urban streets, `50 km/h` on 2+ lanes per direction.
///   - art. 50.4 (RD 970/2020): `50 km/h` generic limit on urban through-roads ("travesías").
/// - Norma 8.1-IC (*Señalización vertical*, Orden FOM/534/2014):
///   - 4.3.1: warning signs (`P-*`) placed `150..250 m` before the hazard (`150 m` on conventional
///     roads at `70..90 km/h`, `200 m` at `>= 100 km/h`, reduced to `>= 50 m` in urban/low-speed).
///   - Catálogo oficial (BOE-A-2025-12199): `S-500` / `S-510` town entry/exit plates.
/// - Norma 3.1-IC (*Trazado*, Orden FOM/273/2016, Tabla 4.1 minimum radii by design speed):
///   - `Vp=120 -> Rmin=700 m`, `100 -> 450 m`, `90 -> ~345 m`, `80 -> 250 m`, `70 -> ~180 m`,
///     `60 -> 130 m`, `50 -> 85 m`, `40 -> 50 m`.
/// - Estimations (not fixed as single numbers in the standards):
///   - Curve warning thresholds set around `0.55..0.75 * Rmin` (`220 m` at `90 km/h`, so `R=60 m`
///     triggers a `P-13`/`P-14` warning while `R=600 m` does not).
///   - Minimum same-side spacing `25 m` (Norma 8.1-IC requires spacing so consecutive plates do
///     not obscure each other; `25 m` is an engineering floor for urban/rural mixed routes).
///   - Successive-curves grouping gap `250 m` rural / `120 m` urban, bridge narrowing ratio `0.85`,
///     and steep grade threshold `0.08` (8%).
pub const SPAIN_SIGN_RULES: SignRules = SignRules {
    country: "ES",
    right_hand_traffic: true,
    motorway_rural_kmh: 120,
    motorway_urban_kmh: 80,
    conventional_rural_kmh: 90,
    urban_travesia_kmh: 50,
    urban_multi_lane_kmh: 50,
    urban_single_lane_kmh: 30,
    urban_shared_surface_kmh: 20,
    unpaved_reference_kmh: 50,
    emit_town_boundary_signs: true,
    min_same_side_spacing_m: 25.0,
    curve_group_gap_rural_m: 250.0,
    curve_group_gap_urban_m: 120.0,
    bridge_narrowing_ratio: 0.85,
    steep_grade_threshold: 0.08,
    curve_radius_thresholds: &[
        (110, 400.0),
        (95, 300.0),
        (85, 220.0),
        (75, 170.0),
        (65, 130.0),
        (55, 95.0),
        (45, 65.0),
        (35, 40.0),
        (0, 22.0),
    ],
    advance_warning_distances: &[
        (100, 200.0),
        (70, 150.0),
        (50, 75.0),
        (0, 40.0),
    ],
};

/// Generic European baseline derived from the 1968 Vienna Convention on Road Signs and Signals.
///
/// Uses standard `120 / 90 / 50 km/h` generic limits (Vienna Convention art. 13 / European
/// default), right-hand traffic, `E,9a` / `E,9b` town entry/exit plates, and the same
/// geometric estimation thresholds for curve warnings, advance distances, and spacing.
pub const EUROPEAN_DEFAULT_SIGN_RULES: SignRules = SignRules {
    country: "EU",
    right_hand_traffic: true,
    motorway_rural_kmh: 120,
    motorway_urban_kmh: 80,
    conventional_rural_kmh: 90,
    urban_travesia_kmh: 50,
    urban_multi_lane_kmh: 50,
    urban_single_lane_kmh: 50,
    urban_shared_surface_kmh: 20,
    unpaved_reference_kmh: 50,
    emit_town_boundary_signs: true,
    min_same_side_spacing_m: 25.0,
    curve_group_gap_rural_m: 250.0,
    curve_group_gap_urban_m: 120.0,
    bridge_narrowing_ratio: 0.85,
    steep_grade_threshold: 0.08,
    curve_radius_thresholds: SPAIN_SIGN_RULES.curve_radius_thresholds,
    advance_warning_distances: SPAIN_SIGN_RULES.advance_warning_distances,
};

/// A row that differs from the European baseline only in its side of the road and its general
/// limits: motorway, rural road and built-up street, in `km/h`.
const fn limits(
    country: &'static str,
    right_hand_traffic: bool,
    motorway: u16,
    rural: u16,
    town: u16,
) -> SignRules {
    SignRules {
        country,
        right_hand_traffic,
        motorway_rural_kmh: motorway,
        conventional_rural_kmh: rural,
        urban_travesia_kmh: town,
        urban_multi_lane_kmh: town,
        urban_single_lane_kmh: town,
        ..EUROPEAN_DEFAULT_SIGN_RULES
    }
}

/// Country-specific rule tables. Adding another country is appending one row here.
///
/// Apart from Spain these are the usual general limits of a car, written from general knowledge and
/// not checked against each country's law: a correction with its source is welcome. Countries that
/// match the European baseline (120 / 90 / 50) have no row. Miles per hour are given in `km/h`
/// (30, 60 and 70 mph). Germany's motorway carries its advisory speed.
pub const COUNTRY_SIGN_RULES: &[SignRules] = &[
    SPAIN_SIGN_RULES,
    // Europe.
    limits("GB", false, 112, 96, 48),
    limits("IE", false, 120, 80, 50),
    limits("MT", false, 80, 80, 50),
    limits("CY", false, 100, 80, 50),
    limits("FR", true, 130, 80, 50),
    limits("IT", true, 130, 90, 50),
    limits("DE", true, 130, 100, 50),
    limits("AT", true, 130, 100, 50),
    limits("CH", true, 120, 80, 50),
    limits("NL", true, 100, 80, 50),
    limits("LU", true, 130, 90, 50),
    limits("DK", true, 130, 80, 50),
    limits("NO", true, 110, 80, 50),
    limits("SE", true, 110, 70, 50),
    limits("FI", true, 120, 80, 50),
    limits("IS", true, 90, 90, 50),
    limits("PL", true, 140, 90, 50),
    limits("CZ", true, 130, 90, 50),
    limits("SK", true, 130, 90, 50),
    limits("HU", true, 130, 90, 50),
    limits("SI", true, 130, 90, 50),
    limits("HR", true, 130, 90, 50),
    limits("RO", true, 130, 90, 50),
    limits("BG", true, 140, 90, 50),
    limits("GR", true, 130, 90, 50),
    limits("RS", true, 130, 80, 50),
    // America. The United States go by state: the usual 70, 55 and 25 mph.
    limits("US", true, 112, 88, 40),
    limits("MX", true, 110, 90, 50),
    limits("AR", true, 130, 110, 40),
    limits("BR", true, 110, 80, 50),
    limits("CL", true, 120, 100, 50),
    limits("CO", true, 100, 80, 50),
    limits("PE", true, 100, 90, 40),
    limits("UY", true, 110, 90, 45),
    limits("GY", false, 100, 64, 48),
    limits("SR", false, 80, 80, 40),
];

impl SignRules {
    /// Looks up the rule table for an ISO 3166-1 alpha-2 country code, falling back to the
    /// Vienna Convention European default when the country has no dedicated table yet.
    pub fn for_country(code: Option<&str>) -> &'static SignRules {
        let Some(code) = code.map(str::trim).filter(|c| !c.is_empty()) else {
            return &EUROPEAN_DEFAULT_SIGN_RULES;
        };
        COUNTRY_SIGN_RULES
            .iter()
            .find(|r| r.country.eq_ignore_ascii_case(code))
            .unwrap_or(&EUROPEAN_DEFAULT_SIGN_RULES)
    }

    /// Selects the rule table for an [`OsmData`] scene from explicit `traffic_sign=XX:` prefixes,
    /// or from the scene origin coordinates (Iberian/Spanish envelope -> `ES`, else `EU`).
    pub fn for_osm(osm: &OsmData) -> &'static SignRules {
        for sign in &osm.traffic_signs {
            if let Some(code) = country_code_from_traffic_sign(&sign.kind) {
                return Self::for_country(Some(code));
            }
        }
        let country = country_code_at(osm.origin_lat, osm.origin_lon);
        // The envelope reaches Portugal, which has its own side of the frontier.
        if is_in_spain_envelope(osm.origin_lat, osm.origin_lon) && country != Some("PT") {
            return &SPAIN_SIGN_RULES;
        }
        Self::for_country(country)
    }

    /// Sign placement side (`+1.0` for right-hand traffic, `-1.0` for left-hand traffic).
    pub fn side_sign(&self) -> f64 {
        if self.right_hand_traffic {
            1.0
        } else {
            -1.0
        }
    }

    /// Generic legal speed limit (`km/h`) when OSM has no `maxspeed`, or `None` for tracks/paths.
    pub fn generic_speed_limit(
        &self,
        kind: SolverHighwayKind,
        is_trunk: bool,
        oneway: bool,
        lanes: u8,
        urban: bool,
        shared_surface: bool,
    ) -> Option<u16> {
        match kind {
            SolverHighwayKind::Motorway if !is_trunk => Some(if urban {
                self.motorway_urban_kmh
            } else {
                self.motorway_rural_kmh
            }),
            SolverHighwayKind::Motorway | SolverHighwayKind::Primary | SolverHighwayKind::Secondary => {
                Some(if urban {
                    self.urban_travesia_kmh
                } else {
                    self.conventional_rural_kmh
                })
            }
            SolverHighwayKind::Tertiary
            | SolverHighwayKind::Unclassified
            | SolverHighwayKind::Residential => {
                if !urban {
                    Some(self.conventional_rural_kmh)
                } else if shared_surface {
                    Some(self.urban_shared_surface_kmh)
                } else {
                    let single_lane_per_dir = if oneway { lanes <= 1 } else { lanes <= 2 };
                    Some(if single_lane_per_dir {
                        self.urban_single_lane_kmh
                    } else {
                        self.urban_multi_lane_kmh
                    })
                }
            }
            SolverHighwayKind::Track
            | SolverHighwayKind::Raceway
            | SolverHighwayKind::Footway => None,
        }
    }

    /// Effective speed limit along a road segment: honors OSM `maxspeed`, except inside an urban
    /// area where a stray rural limit (`>= conventional_rural_kmh`, e.g. `90`) on a non-motorway
    /// is replaced by the urban generic rule (`50` / `30` / `20`).
    #[allow(clippy::too_many_arguments)]
    pub fn effective_speed_limit(
        &self,
        kind: SolverHighwayKind,
        is_trunk: bool,
        oneway: bool,
        lanes: u8,
        urban: bool,
        shared_surface: bool,
        osm_maxspeed: Option<u16>,
    ) -> Option<u16> {
        if let Some(raw) = osm_maxspeed {
            let is_pure_motorway = matches!(kind, SolverHighwayKind::Motorway) && !is_trunk;
            if urban && !is_pure_motorway && raw >= self.conventional_rural_kmh {
                return self.generic_speed_limit(
                    kind,
                    is_trunk,
                    oneway,
                    lanes,
                    true,
                    shared_surface,
                );
            }
            return Some(raw);
        }
        self.generic_speed_limit(kind, is_trunk, oneway, lanes, urban, shared_surface)
    }

    /// Curve radius (`m`) at or below which a curve warning sign (`P-13`/`P-14`) is posted for
    /// `speed_kmh`.
    pub fn curve_radius_threshold_m(&self, speed_kmh: u16) -> f64 {
        for &(min_speed, radius) in self.curve_radius_thresholds {
            if speed_kmh >= min_speed {
                return radius;
            }
        }
        22.0
    }

    /// Longitudinal advance distance (`m`) before a hazard where a `P-*` warning plate stands.
    pub fn advance_warning_distance_m(&self, speed_kmh: u16) -> f64 {
        for &(min_speed, dist) in self.advance_warning_distances {
            if speed_kmh >= min_speed {
                return dist;
            }
        }
        40.0
    }
}

fn is_in_spain_envelope(lat: f64, lon: f64) -> bool {
    // Peninsular Spain + Balearic Islands + Canary Islands rough geographic envelope.
    ((35.9..=43.9).contains(&lat) && (-9.5..=4.5).contains(&lon))
        || ((27.5..=29.5).contains(&lat) && (-18.3..=-13.3).contains(&lon))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spain_rules_never_return_90_in_urban_areas() {
        for kind in [
            SolverHighwayKind::Primary,
            SolverHighwayKind::Secondary,
            SolverHighwayKind::Tertiary,
            SolverHighwayKind::Unclassified,
            SolverHighwayKind::Residential,
        ] {
            for oneway in [false, true] {
                for lanes in [1_u8, 2, 4] {
                    let limit = SPAIN_SIGN_RULES
                        .effective_speed_limit(kind, false, oneway, lanes, true, false, Some(90))
                        .expect("urban limit");
                    assert!(
                        limit <= 50,
                        "{kind:?} oneway={oneway} lanes={lanes} gave urban limit {limit}"
                    );
                }
            }
        }
        // Single-lane-per-direction residential/tertiary gets 30 km/h per RD 970/2020.
        assert_eq!(
            SPAIN_SIGN_RULES.generic_speed_limit(
                SolverHighwayKind::Residential,
                false,
                false,
                2,
                true,
                false
            ),
            Some(30)
        );
        assert_eq!(
            SPAIN_SIGN_RULES.generic_speed_limit(
                SolverHighwayKind::Tertiary,
                false,
                false,
                2,
                true,
                false
            ),
            Some(30)
        );
        // Travesía (Primary) gets 50 km/h per RGC art. 50.4.
        assert_eq!(
            SPAIN_SIGN_RULES.generic_speed_limit(
                SolverHighwayKind::Primary,
                false,
                false,
                2,
                true,
                false
            ),
            Some(50)
        );
        // Trunk outside town is conventional 90, inside town 50 (not 120 motorway).
        assert_eq!(
            SPAIN_SIGN_RULES.generic_speed_limit(
                SolverHighwayKind::Motorway,
                true,
                false,
                2,
                false,
                false
            ),
            Some(90)
        );
        assert_eq!(
            SPAIN_SIGN_RULES.generic_speed_limit(
                SolverHighwayKind::Motorway,
                true,
                false,
                2,
                true,
                false
            ),
            Some(50)
        );
    }

    #[test]
    fn the_place_picks_the_side_of_the_road_and_the_limits() {
        let at = |lat, lon| SignRules::for_osm(&OsmData::empty(lat, lon));
        assert_eq!(at(53.0, -1.5).side_sign(), -1.0);
        assert_eq!(at(5.0, -59.0).side_sign(), -1.0);
        assert_eq!(at(46.0, 2.0).conventional_rural_kmh, 80);
        assert_eq!(at(40.0, -8.0).country, "EU");
        assert_eq!(at(40.0, -4.0).country, "ES");
        assert_eq!(at(-35.0, -65.0).country, "AR");
    }

    #[test]
    fn curve_threshold_at_90_catches_60m_and_ignores_600m() {
        let thresh = SPAIN_SIGN_RULES.curve_radius_threshold_m(90);
        assert!(60.0 <= thresh, "60 m curve at 90 km/h must warn (thresh={thresh})");
        assert!(600.0 > thresh, "600 m curve at 90 km/h must not warn (thresh={thresh})");
    }

    #[test]
    fn unknown_country_falls_back_to_vienna_european_default() {
        assert_eq!(SignRules::for_country(Some("ES")).country, "ES");
        assert_eq!(SignRules::for_country(Some("ZZ")).country, "EU");
        assert_eq!(SignRules::for_country(None).country, "EU");
        assert_eq!(
            SignRules::for_country(Some("ZZ")).urban_single_lane_kmh,
            50
        );
    }
}
