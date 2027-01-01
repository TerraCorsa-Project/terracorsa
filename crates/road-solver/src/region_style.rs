// SPDX-License-Identifier: AGPL-3.0-or-later

//! What the houses of a place are roofed and walled with, from its coordinates.
//!
//! The map says what a house is, not how the land builds it: an untagged building on the islands is
//! still an azotea nine times out of ten, and the same untagged building in the wet mountains of the
//! north is a steep tiled roof with a stone wall under it. This module is that knowledge as data: a
//! table of latitude/longitude boxes, each one with the pitches, the share of flat roofs, the
//! covering, the parapet and the wall palette its houses wear.
//!
//! Everything here is a `f64` table read in order, first match wins, and every choice per building
//! comes from a hash of its id: two runs of the same scene build the same houses, and a street of
//! twenty houses shows a palette instead of a single repeated box.
//!
//! The boxes are coarser than the truth on purpose. A town that sits on the line between two of
//! them keeps the more general style, and a village is never special-cased: the answer is a region
//! (the islands, the south-east coast, the wet north) and the local materials of that region.

use crate::facade::WallFinish;

/// How the pitched roofs of a region are covered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoofCovering {
    /// Fired clay barrel tiles: the roof of most of the land.
    Tile,
    /// Slate slabs, laid in courses: the wet mountains and the high passes.
    Slate,
}

/// One region of the table: its roofs, its walls and the local building customs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoofStyle {
    /// A name for the report and the tests, never written into the scene.
    pub name: &'static str,
    /// Share of the houses whose roof is flat when the map says nothing, `0.0..=1.0`.
    pub flat_share: f64,
    /// Rise of a pitched roof as a fraction of half its span.
    pub pitch_rise: f64,
    /// Bounds of that rise in meters, so a wide hall and a narrow house both get a believable pitch.
    pub pitch_bounds: (f64, f64),
    /// What a pitched roof is covered with.
    pub covering: RoofCovering,
    /// Tint of the covering, `None` for the terracotta of the texture itself.
    pub covering_tint: Option<[u8; 3]>,
    /// Tint of the top of a flat roof: lime, gravel or concrete, never tiles.
    pub deck_tint: [u8; 3],
    /// Parapet height of a flat roof in meters.
    pub parapet_m: (f64, f64),
    /// Share of the flat roofs that carry a stair hut or a water tank, `0.0..=1.0`.
    pub roof_details: f64,
    /// The wall finishes of the region, with their weight in the street.
    pub walls: &'static [(WallFinish, u32)],
}

impl RoofStyle {
    /// The pitch of a pitched roof of this region for a footprint `minor_span_m` across.
    pub fn ridge_lift(&self, minor_span_m: f64) -> f64 {
        (minor_span_m * 0.5 * self.pitch_rise).clamp(self.pitch_bounds.0, self.pitch_bounds.1)
    }

    /// Whether the house with `building_id` is roofed flat, from the share of the region.
    ///
    /// The hash of the id and not a running counter: the same house is flat on every run, and the
    /// pitch of a street follows the region's share instead of alternating house by house.
    pub fn is_flat(&self, building_id: u64) -> bool {
        if self.flat_share <= 0.0 {
            return false;
        }
        if self.flat_share >= 1.0 {
            return true;
        }
        let unit = (mix64(building_id ^ 0x5f3a_1c27) % 10_000) as f64 / 10_000.0;
        unit < self.flat_share
    }

    /// Parapet height of the flat roof of the house with `building_id`, in meters.
    pub fn parapet_for(&self, building_id: u64) -> f64 {
        let unit = (mix64(building_id ^ 0x2b7e_1516) % 1_000) as f64 / 1_000.0;
        self.parapet_m.0 + (self.parapet_m.1 - self.parapet_m.0) * unit
    }

    /// Whether the flat roof of the house with `building_id` carries a stair hut or a water tank.
    pub fn has_roof_details(&self, building_id: u64) -> bool {
        if self.roof_details <= 0.0 {
            return false;
        }
        let unit = (mix64(building_id ^ 0x7d41_9e63) % 10_000) as f64 / 10_000.0;
        unit < self.roof_details
    }

    /// The finish the house with `building_id` wears when the map names no material and no colour.
    pub fn wall_finish(&self, building_id: u64) -> WallFinish {
        let total: u32 = self.walls.iter().map(|(_, weight)| *weight).sum();
        if total == 0 {
            return WallFinish::for_building(building_id);
        }
        let mut pick = (mix64(building_id) % u64::from(total)) as u32;
        for (finish, weight) in self.walls {
            if pick < *weight {
                return *finish;
            }
            pick -= *weight;
        }
        self.walls.last().map_or_else(|| WallFinish::for_building(building_id), |(f, _)| *f)
    }
}

/// The roof and wall customs of one place, from its latitude and longitude.
///
/// The boxes are read in order and the first one that holds the point wins, so the small ones (the
/// slate mountains inside the wet north) come before the wide ones they sit in. A point outside
/// every box keeps `TEMPERATE`, which is the tiled roof and the mixed palette the generator draws
/// everywhere else.
pub fn style_at(lat: f64, lon: f64) -> &'static RoofStyle {
    REGIONS
        .iter()
        .find(|region| {
            lat >= region.lat.0 && lat <= region.lat.1 && lon >= region.lon.0 && lon <= region.lon.1
        })
        .map_or(&TEMPERATE, |region| region.style)
}

/// A box of the table and what its houses wear.
#[derive(Debug, Clone, Copy)]
pub struct RegionBox {
    /// Latitude range of the box, south to north.
    pub lat: (f64, f64),
    /// Longitude range of the box, west to east.
    pub lon: (f64, f64),
    /// Roofs and walls of the box.
    pub style: &'static RoofStyle,
}

/// Slate: the wet mountains of the north-west and the high passes, where the roof is stone.
pub static SLATE: RoofStyle = RoofStyle {
    name: "slate",
    flat_share: 0.02,
    pitch_rise: 0.36,
    pitch_bounds: (2.2, 3.4),
    covering: RoofCovering::Slate,
    covering_tint: Some([96, 102, 108]),
    deck_tint: [168, 168, 166],
    parapet_m: (0.45, 0.75),
    roof_details: 0.0,
    walls: &[
        (WallFinish::Ashlar, 3),
        (WallFinish::Rubble, 3),
        (WallFinish::LimeWhite, 2),
    ],
};

/// The wet north: steeper pitches, stone and white render, and rain on the wall.
pub static WET_NORTH: RoofStyle = RoofStyle {
    name: "wet_north",
    flat_share: 0.04,
    pitch_rise: 0.30,
    pitch_bounds: (2.0, 3.0),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [186, 182, 174],
    parapet_m: (0.45, 0.8),
    roof_details: 0.0,
    walls: &[
        (WallFinish::Ashlar, 3),
        (WallFinish::Rubble, 3),
        (WallFinish::LimeWhite, 2),
        (WallFinish::LimeGrey, 1),
    ],
};

/// The islands: low pitches, some flat roofs, sandstone and whitewash.
pub static ISLANDS: RoofStyle = RoofStyle {
    name: "islands",
    flat_share: 0.25,
    pitch_rise: 0.19,
    pitch_bounds: (1.2, 1.9),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [206, 200, 186],
    parapet_m: (0.5, 0.85),
    roof_details: 0.02,
    walls: &[
        (WallFinish::Ashlar, 3),
        (WallFinish::LimeWhite, 3),
        (WallFinish::LimeCream, 2),
        (WallFinish::Rubble, 1),
    ],
};

/// The dry south-east coast: the azotea of the levant, white and ochre walls.
pub static DRY_SOUTH_EAST: RoofStyle = RoofStyle {
    name: "dry_south_east",
    flat_share: 0.70,
    pitch_rise: 0.18,
    pitch_bounds: (1.1, 1.8),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [216, 206, 186],
    parapet_m: (0.5, 0.9),
    roof_details: 0.25,
    walls: &[
        (WallFinish::LimeWhite, 5),
        (WallFinish::LimeOchre, 3),
        (WallFinish::LimeCream, 1),
        (WallFinish::Ashlar, 1),
    ],
};

/// The dry islands on the African shelf: the flat roof with its parapet is the roof, and the tank
/// stands on it.
pub static DRY_ISLANDS: RoofStyle = RoofStyle {
    name: "dry_islands",
    flat_share: 0.90,
    pitch_rise: 0.16,
    pitch_bounds: (1.0, 1.7),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [218, 212, 198],
    parapet_m: (0.55, 1.0),
    roof_details: 0.35,
    walls: &[
        (WallFinish::LimeWhite, 6),
        (WallFinish::LimeCream, 2),
        (WallFinish::LimeOchre, 2),
        (WallFinish::LimeGrey, 1),
    ],
};

/// The dry inland south: low tiled roofs over whitewashed walls.
pub static DRY_INLAND: RoofStyle = RoofStyle {
    name: "dry_inland",
    flat_share: 0.06,
    pitch_rise: 0.20,
    pitch_bounds: (1.3, 2.0),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [208, 198, 178],
    parapet_m: (0.45, 0.8),
    roof_details: 0.04,
    walls: &[
        (WallFinish::LimeWhite, 6),
        (WallFinish::LimeCream, 2),
        (WallFinish::LimeOchre, 1),
        (WallFinish::Rubble, 1),
        (WallFinish::Brick, 1),
    ],
};

/// Everything else: the tiled pitch and the mixed palette the generator has always drawn.
pub static TEMPERATE: RoofStyle = RoofStyle {
    name: "temperate",
    flat_share: 0.0,
    pitch_rise: 0.22,
    pitch_bounds: (1.5, 2.4),
    covering: RoofCovering::Tile,
    covering_tint: None,
    deck_tint: [196, 192, 182],
    parapet_m: (0.5, 0.8),
    roof_details: 0.0,
    walls: &[
        (WallFinish::LimeOchre, 1),
        (WallFinish::LimeWhite, 1),
        (WallFinish::Ashlar, 1),
        (WallFinish::LimeCream, 1),
        (WallFinish::Rubble, 1),
        (WallFinish::LimeGrey, 1),
        (WallFinish::Brick, 1),
    ],
};

/// The table, read in order: the small regions first, the wide ones they sit in after.
pub static REGIONS: [RegionBox; 8] = [
    // A chain of high passes along the north-east ridge, where the roof is slate.
    RegionBox { lat: (42.45, 43.10), lon: (-0.95, 1.30), style: &SLATE },
    // The slate mountains of the north-west: two boxes so the coast between them keeps the tiles.
    RegionBox { lat: (42.25, 43.55), lon: (-7.65, -6.55), style: &SLATE },
    RegionBox { lat: (42.30, 42.90), lon: (-7.05, -6.25), style: &SLATE },
    // The islands.
    RegionBox { lat: (27.0, 29.75), lon: (-18.50, -13.00), style: &DRY_ISLANDS },
    RegionBox { lat: (38.45, 40.20), lon: (1.00, 4.55), style: &ISLANDS },
    // The dry south-east coast: the levant and the land behind it.
    RegionBox { lat: (36.50, 38.80), lon: (-3.10, -0.05), style: &DRY_SOUTH_EAST },
    // The dry inland south.
    RegionBox { lat: (35.90, 38.90), lon: (-7.70, -1.90), style: &DRY_INLAND },
    // The wet north: the Atlantic coast and its mountains, from the western cape to the eastern
    // valley.
    RegionBox { lat: (41.70, 43.90), lon: (-9.60, -1.10), style: &WET_NORTH },
];

/// The mixer the per-building choices are hashed with: the splitmix64 finalizer.
///
/// A hash and not a generator: the choice for one building never depends on how many were built
/// before it, which is what keeps a chunked, parallel build byte-identical to a serial one.
pub fn mix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = x;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_dry_islands_are_mostly_flat_and_the_wet_north_is_steep() {
        let islands = style_at(28.44, -16.48);
        assert_eq!(islands.name, "dry_islands");
        assert!(islands.flat_share >= 0.85, "the azotea is the roof there");
        let north = style_at(43.20, -6.40);
        assert_eq!(north.name, "wet_north");
        assert!(north.pitch_rise > islands.pitch_rise * 1.5, "the rain needs the pitch");
        assert!(north.flat_share < 0.1);
        assert_eq!(north.covering, RoofCovering::Tile);
    }

    #[test]
    fn the_slate_mountains_win_over_the_wide_wet_box() {
        let slate = style_at(42.70, -7.10);
        assert_eq!(slate.name, "slate");
        assert_eq!(slate.covering, RoofCovering::Slate);
        // The same latitude in the plain, away from the mountains, is the wet north.
        assert_eq!(style_at(42.70, -8.50).name, "wet_north");
        assert_eq!(style_at(42.80, 0.70).name, "slate");
    }

    #[test]
    fn the_dry_coast_and_the_dry_interior_differ() {
        assert_eq!(style_at(37.60, -1.00).name, "dry_south_east");
        assert_eq!(style_at(37.60, -4.70).name, "dry_inland");
        assert!(style_at(37.60, -1.00).flat_share > style_at(37.60, -4.70).flat_share);
        assert_eq!(style_at(39.60, 3.20).name, "islands");
    }

    #[test]
    fn a_place_outside_the_table_keeps_the_generic_roof() {
        let far = style_at(48.85, 2.35);
        assert_eq!(far.name, "temperate");
        assert_eq!(far.covering, RoofCovering::Tile);
        assert_eq!(far.flat_share, 0.0);
        // The retired pitch and palette the generator draws everywhere else stay as they were.
        assert_eq!(far.ridge_lift(20.0), 2.2);
    }

    #[test]
    fn the_flat_share_is_a_share_and_not_a_coin_per_house() {
        let style = &DRY_ISLANDS;
        let flat = (1..=2_000_u64).filter(|id| style.is_flat(*id)).count();
        let share = flat as f64 / 2_000.0;
        assert!((share - style.flat_share).abs() < 0.05, "share was {share}");
        // The same house answers the same way every time.
        assert_eq!(style.is_flat(1234), style.is_flat(1234));
    }

    #[test]
    fn every_wall_of_the_palette_is_used_and_the_palette_is_stable() {
        let style = &DRY_SOUTH_EAST;
        let mut seen = std::collections::BTreeSet::new();
        for id in 1..=500_u64 {
            seen.insert(format!("{:?}", style.wall_finish(id)));
            assert_eq!(style.wall_finish(id), style.wall_finish(id));
        }
        assert_eq!(seen.len(), style.walls.len(), "every finish of the palette appears");
        // White leads the street of the dry coast: it is the most weighted finish.
        let white = (1..=500_u64)
            .filter(|id| style.wall_finish(*id) == WallFinish::LimeWhite)
            .count();
        assert!(white > 500 / 2, "whitewash is the wall there, got {white}");
    }

    #[test]
    fn the_parapet_and_the_pitch_stay_in_their_bounds() {
        for style in [
            &DRY_ISLANDS,
            &DRY_SOUTH_EAST,
            &ISLANDS,
            &WET_NORTH,
            &SLATE,
            &TEMPERATE,
        ] {
            for id in 1..=200_u64 {
                let parapet = style.parapet_for(id);
                assert!(parapet >= style.parapet_m.0 && parapet <= style.parapet_m.1);
            }
            for span in [4.0_f64, 9.0, 20.0, 40.0] {
                let lift = style.ridge_lift(span);
                assert!(lift >= style.pitch_bounds.0 && lift <= style.pitch_bounds.1);
            }
        }
    }
}
