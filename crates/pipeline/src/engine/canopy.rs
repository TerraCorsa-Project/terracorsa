// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Foliage cards that make the volume of a 3D tree crown (`LOD0`).
//!
//! A crown used to be a short table of cards per species, most of them only 35-45 degrees off the
//! horizontal: from the cockpit such a crown is a stack of flat slices, and the eye reads the
//! nearest slice edge-on as a hard line across the tree. This module lays the cards out as a
//! *volume*: rings of steep cards around the crown trunk (so every viewing azimuth has cards
//! facing it), a handful of near-horizontal caps that close the top, and a size that follows the
//! silhouette of the species, so the 3D crown and the `LOD1` billboard of the same tree have the
//! same outline. Sizes, azimuths, tilts and the foliage tone each card wears are jittered
//! from a per-tree seed, so no two trees of a wood are the same card set and neighbouring cards of
//! one crown never paint the same clump in the same light.
//!
//! All lengths are fractions of the crown box: `radial` and `half_width` in half widths,
//! `height` and `half_height` in crown heights (0 = foot of the crown, 1 = its top).

use std::f32::consts::TAU;

use terracorsa_road_solver::square::Squared;

/// Outline of the crown in the vertical plane: the silhouette the atlas paints, as a fraction of
/// the crown half width at a height fraction (0 at the bottom, 1 at the top).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum CrownShape {
    /// Wide, flat-topped pine (umbrella pine): broad at the top, bare trunk below.
    Umbrella,
    /// Narrow cone with the widest boughs at the foot (black pine of the high slopes).
    Cone,
    /// Round, sometimes lobed dome of the holm oak, the deciduous oak and the elm.
    Round,
    /// Tall narrow column of the poplar.
    Column,
    /// Round crown with drooping outer foliage (the willow of the wet bank).
    Droop,
    /// Knee-high cushion without a trunk: Mediterranean scrub.
    Cushion,
    /// A mat over the ground: the low undergrowth that fills the gaps between the trees, wider
    /// than it is tall and with hardly any card, so a whole hillside of it stays cheap.
    Mat,
    /// Squat, ragged grey-green mass of the juniper.
    Irregular,
}

impl CrownShape {
    /// Fraction of the crown half width at `t` (0 = foot of the crown, 1 = its top).
    fn width_at(self, t: f32) -> f32 {
        let t = t.clamp(0.0, 1.0);
        match self {
            // Bare at the foot, widest at 60 % of the crown, closed and flattened on top.
            Self::Umbrella => {
                let rise = (t / 0.55).min(1.0);
                let dome = 1.0 - 0.55 * ((t - 0.62) / 0.38).max(0.0).squared();
                (0.28 + 0.72 * rise) * dome
            }
            // A cone: widest at the ground, tapering to a point.
            Self::Cone => (1.0 - 0.88 * t).max(0.10),
            // An ellipsoid, a little wider below the middle.
            Self::Round => (1.0 - (2.0 * t - 1.0).squared()).max(0.0).sqrt() * (0.92 + 0.16 * (1.0 - t)),
            // A column with a rounded top and foot.
            Self::Column => {
                let head = (1.0 - ((t - 0.82) / 0.18).max(0.0).squared()).max(0.0).sqrt();
                let foot = (0.55 + 0.45 * (t / 0.18).min(1.0)).min(1.0);
                head * foot
            }
            // A dome whose outer foliage hangs below its widest point.
            Self::Droop => {
                let dome = (1.0 - ((t - 0.62) / 0.42).abs().squared()).max(0.0).sqrt();
                dome * (0.55 + 0.45 * (t / 0.35).min(1.0))
            }
            // A mound: full width almost to the ground, closed on top.
            Self::Cushion => {
                let r = t / 1.1;
                (1.0 - r * r.squared()).max(0.15)
            }
            // A flat mat: nearly its whole width at the foot, closing slowly towards the top.
            Self::Mat => (1.0 - 0.42 * t * t).max(0.30),
            // A lumpy mass, wide at the foot and never quite closed.
            Self::Irregular => (1.0 - 0.72 * t).max(0.18),
        }
    }

    /// The rings of cards: `(height fraction, tilt from the horizontal in radians, share of the
    /// cards of the crown)`. A tilt near `PI / 2` is a vertical card; a tilt near `0` is a
    /// horizontal cap.
    fn rings(self) -> &'static [(f32, f32, f32)] {
        use std::f32::consts::FRAC_PI_2 as V;
        match self {
            // Steep skirt below, wide shoulder, flat caps on top.
            Self::Umbrella => &[
                (0.16, V * 0.80, 0.16),
                (0.42, V * 0.88, 0.22),
                (0.66, V * 0.94, 0.26),
                (0.84, V * 0.62, 0.20),
                (0.96, V * 0.12, 0.16),
            ],
            // A cone: the skirts hang steeply and shorten towards the point.
            Self::Cone => &[
                (0.10, V * 0.62, 0.24),
                (0.36, V * 0.78, 0.26),
                (0.60, V * 0.86, 0.24),
                (0.82, V * 0.92, 0.16),
                (0.96, V * 0.40, 0.10),
            ],
            // A round dome: cards all around, a couple of caps on top.
            Self::Round => &[
                (0.14, V * 0.74, 0.18),
                (0.38, V * 0.86, 0.24),
                (0.62, V * 0.90, 0.26),
                (0.82, V * 0.70, 0.18),
                (0.94, V * 0.24, 0.14),
            ],
            // A column: nearly vertical cards stacked in the tall body, caps on the head.
            Self::Column => &[
                (0.14, V * 0.92, 0.18),
                (0.36, V * 0.95, 0.22),
                (0.58, V * 0.96, 0.24),
                (0.78, V * 0.92, 0.22),
                (0.94, V * 0.50, 0.14),
            ],
            // A dome with hanging outer foliage.
            Self::Droop => &[
                (0.12, V * 0.52, 0.22),
                (0.34, V * 0.72, 0.24),
                (0.58, V * 0.88, 0.24),
                (0.80, V * 0.78, 0.18),
                (0.94, V * 0.30, 0.12),
            ],
            // A low mound: cards leaning out and down, one cap on top.
            Self::Cushion => &[
                (0.18, V * 0.52, 0.42),
                (0.52, V * 0.70, 0.36),
                (0.86, V * 0.30, 0.22),
            ],
            // A mat of undergrowth: two rows of cards laid almost flat over the ground, so what the
            // driver sees is the top of the clump and not a board standing in the grass.
            Self::Mat => &[(0.20, V * 0.42, 0.55), (0.70, V * 0.26, 0.45)],
            // A ragged juniper: steep, uneven cards and one wide cap.
            Self::Irregular => &[
                (0.14, V * 0.58, 0.24),
                (0.40, V * 0.78, 0.28),
                (0.66, V * 0.90, 0.26),
                (0.88, V * 0.56, 0.22),
            ],
        }
    }

    /// Cards the crown spends on its volume, before the coverage of each ring is fitted to the
    /// circumference of the crown it has to close.
    fn card_target(self) -> usize {
        match self {
            Self::Umbrella | Self::Cone => 18,
            Self::Round | Self::Column | Self::Droop => 16,
            Self::Irregular => 13,
            Self::Cushion => 10,
            // The mat is the cheapest crown of all: a hillside of it may hold thousands.
            Self::Mat => 6,
        }
    }
}

/// One foliage card of a crown, in the crown's local frame (see the module docs for the units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct CrownCard {
    /// Azimuth around the vertical axis, in radians.
    pub azimuth_rad: f32,
    /// Tilt of the card plane from the horizontal: `PI / 2` is a vertical card, `0` a flat one.
    pub tilt_rad: f32,
    /// Offset of the card centre from the crown axis, in half widths.
    pub radial: f32,
    /// Height of the card centre above the foot of the crown, in crown heights.
    pub height: f32,
    /// Half width of the card along its horizontal axis, in crown half widths.
    pub half_width: f32,
    /// Half height of the card along its tilted axis, in crown heights.
    pub half_height: f32,
    /// Wears the second foliage tone of the species instead of the first one, so neighbouring
    /// cards of one crown differ in light instead of painting the same clump twice.
    pub alt_tone: bool,
    /// Mirrors the card horizontally.
    pub flip_u: bool,
    /// Mirrors the card vertically: a hanging clump reads as a tuft of the upper bough.
    pub flip_v: bool,
}

/// Deterministic uniform value in `[0, 1)` for a card index and a seed.
fn jitter(seed: u32, index: u32, salt: u32) -> f32 {
    let mut h = seed
        ^ index.wrapping_mul(0x9e37_79b9)
        ^ salt.wrapping_mul(0x85eb_ca6b);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2c1b_3c6d);
    h ^= h >> 12;
    h = h.wrapping_mul(0x297a_2d39);
    h ^= h >> 15;
    (h & 0xFFFF) as f32 / 65_536.0
}

/// Symmetric jitter in `[-1, 1)`.
fn spread(seed: u32, index: u32, salt: u32) -> f32 {
    jitter(seed, index, salt) * 2.0 - 1.0
}

/// Lays the cards of one crown out as a volume.
///
/// Each ring of [`CrownShape::rings`] gets as many cards as it needs to close its circumference
/// (never fewer than three, one every 40 degrees at most), placed at its own height, tilted along
/// the ring and offset out to the width the species has there. Every card is then jittered in
/// azimuth, radius, height, tilt, size and foliage tone from `seed`, so a wood of the same species
/// never repeats a tree nor a card.
pub(super) fn crown_cards(shape: CrownShape, seed: u32) -> Vec<CrownCard> {
    let mut cards = Vec::with_capacity(shape.card_target() + 4);
    let target = shape.card_target() as f32;
    let mut index = 0_u32;
    for (ring, &(height, tilt, share)) in shape.rings().iter().enumerate() {
        let width = shape.width_at(height);
        // A ring wraps the crown with at least four cards (one every 90 degrees, and the rings are
        // staggered between them) and at most six, so a wide shoulder does not spend a card per
        // centimetre of arc while no ring leaves a face-sized hole.
        let count = ((target * share).round() as usize).clamp(4, 6);
        let step = TAU / count as f32;
        // Rings are staggered so a card of one ring does not stand directly over the card of the
        // next one: a column of coincident cards reads as one flat sheet from the side.
        let phase = if ring % 2 == 0 { 0.0 } else { step * 0.5 };
        for k in 0..count {
            let id = index;
            index += 1;
            let jitter_az = spread(seed, id, 0x11) * step * 0.30;
            let azimuth = phase + step * k as f32 + jitter_az;
            let jitter_tilt = spread(seed, id, 0x22) * 0.16;
            let jitter_h = spread(seed, id, 0x33) * 0.055;
            let jitter_radial = spread(seed, id, 0x44) * 0.22;
            let scale = 0.86 + 0.30 * jitter(seed, id, 0x55);
            // A card of a ring sits out at the crown surface and leans inwards, so the crown is
            // a closed volume and not a hoop of flat boards around an empty core.
            let radial = (width * (0.52 + 0.26 * jitter(seed, id, 0x66)) + jitter_radial * width * 0.20)
                .clamp(0.05, 1.25);
            cards.push(CrownCard {
                azimuth_rad: azimuth,
                tilt_rad: (tilt + jitter_tilt).clamp(0.06, std::f32::consts::FRAC_PI_2),
                radial,
                height: (height + jitter_h).clamp(0.02, 1.02),
                half_width: (width * 0.62 * scale * (0.90 + 0.35 * jitter(seed, id, 0x77)))
                    .clamp(0.10, 1.10),
                half_height: (0.46 + 0.22 * jitter(seed, id, 0x88)) * scale,
                alt_tone: jitter(seed, id, 0x99) > 0.45,
                flip_u: jitter(seed, id, 0xaa) > 0.5,
                flip_v: jitter(seed, id, 0xbb) > 0.5,
            });
        }
    }
    // A couple of extra caps close the top of a tall crown: from an aerial view or a crest above
    // the tree, the crown must be a canopy and not a hoop.
    let crown_caps = match shape {
        CrownShape::Umbrella => 3,
        CrownShape::Round | CrownShape::Column => 2,
        CrownShape::Cone | CrownShape::Droop | CrownShape::Irregular => 1,
        CrownShape::Cushion => 2,
        // One cap is the whole of a mat: what the eye sees of it is its lid.
        CrownShape::Mat => 1,
    };
    for k in 0..crown_caps {
        let id = index;
        index += 1;
        let height = match shape {
            // The umbrella pine's crown is a table: its caps sit wide and flat, high up.
            CrownShape::Umbrella => 0.78 + 0.10 * k as f32,
            _ => 0.80 + 0.07 * k as f32,
        };
        let width = shape.width_at(height);
        cards.push(CrownCard {
            azimuth_rad: TAU * (k as f32 / crown_caps as f32) + spread(seed, id, 0x1d) * 0.5,
            tilt_rad: 0.10 + 0.10 * jitter(seed, id, 0x2d),
            radial: 0.18 * jitter(seed, id, 0x3d),
            height: height.min(1.0),
            half_width: (width * 0.85).clamp(0.15, 1.10),
            half_height: (0.42 + 0.12 * jitter(seed, id, 0x4d)),
            alt_tone: jitter(seed, id, 0x5d) > 0.5,
            flip_u: jitter(seed, id, 0x6d) > 0.5,
            flip_v: jitter(seed, id, 0x7d) > 0.5,
        });
    }
    cards
}

#[cfg(test)]
mod tests {
    use super::*;

    const SHAPES: [CrownShape; 8] = [
        CrownShape::Umbrella,
        CrownShape::Cone,
        CrownShape::Round,
        CrownShape::Column,
        CrownShape::Droop,
        CrownShape::Cushion,
        CrownShape::Irregular,
        CrownShape::Mat,
    ];

    /// The cards of a crown are a volume: they go all the way round the trunk, most of them stand
    /// steep enough to face a driver standing next to the tree, and none of them towers over the
    /// crown it belongs to.
    #[test]
    fn a_crown_wraps_its_trunk_with_steep_cards() {
        for shape in SHAPES {
            let cards = crown_cards(shape, 0x1234_5678);
            // A mat lies almost flat over the ground: its cards are a lid, not a wall, so the
            // rules of a crown that has to face the driver from every side do not apply to it.
            let flat = shape == CrownShape::Mat;
            assert!(
                cards.len() >= 9,
                "{shape:?} paints only {} cards: a crown needs a volume",
                cards.len()
            );
            // Azimuths cover the whole circle: no gap wider than 100 degrees, which is where a
            // crown would show a flat slice from one side.
            let mut azimuths: Vec<f32> = cards.iter().map(|c| c.azimuth_rad.rem_euclid(TAU)).collect();
            azimuths.sort_by(f32::total_cmp);
            let mut widest = azimuths[0] + TAU - azimuths[azimuths.len() - 1];
            for pair in azimuths.windows(2) {
                widest = widest.max(pair[1] - pair[0]);
            }
            if !flat {
                assert!(
                    widest <= 100.0_f32.to_radians(),
                    "{shape:?} leaves a {:.0} degree hole in its crown",
                    widest.to_degrees()
                );
            }
            // Over half of the cards of a crown stand within 35 degrees of the vertical, and the
            // flat ones that close the top are a minority: the slice look came from a crown of
            // pancakes. A cushion leans its cards outwards on purpose, so a quarter is enough
            // there.
            let steep = cards
                .iter()
                .filter(|c| c.tilt_rad > std::f32::consts::FRAC_PI_2 * 0.62)
                .count();
            let wanted = match shape {
                CrownShape::Cushion => cards.len() / 4,
                CrownShape::Mat => 0,
                _ => cards.len() * 11 / 20,
            };
            assert!(
                steep >= wanted,
                "{shape:?} has only {steep} steep cards out of {}",
                cards.len()
            );
            if flat {
                // Most of it is a lid: a mat that stood its cards up would be a bush.
                let lying = cards
                    .iter()
                    .filter(|c| c.tilt_rad < std::f32::consts::FRAC_PI_2 * 0.62)
                    .count();
                assert!(
                    lying * 2 >= cards.len(),
                    "{shape:?} stands {lying} of its {} cards up",
                    cards.len()
                );
            }
            assert!(
                cards.iter().any(|c| c.tilt_rad < 0.30),
                "{shape:?} leaves the top of the crown open"
            );
            for card in &cards {
                assert!(
                    (0.0..=1.05).contains(&card.height),
                    "{shape:?} puts a card at height {}",
                    card.height
                );
                assert!(card.half_width >= 0.10 && card.half_width <= 1.10);
                assert!(card.radial <= 1.3, "a card outside its crown: {}", card.radial);
            }
            // Both foliage tones of the species are used by one crown, so its cards do not paint
            // the same clump in the same light one next to the other.
            assert!(cards.iter().any(|c| c.alt_tone) && cards.iter().any(|c| !c.alt_tone));
            assert!(cards.iter().any(|c| c.flip_u) && cards.iter().any(|c| !c.flip_u));
        }
    }

    /// The same tree grows the same crown, and two trees grow different ones: the tilt, the tone
    /// and the size of every card come from the seed.
    #[test]
    fn the_cards_are_stable_per_tree_and_never_repeat_between_trees() {
        let one = crown_cards(CrownShape::Round, 0x0bad_c0de);
        let again = crown_cards(CrownShape::Round, 0x0bad_c0de);
        assert_eq!(one, again, "the same seed must paint the same crown");
        let other = crown_cards(CrownShape::Round, 0x0bad_c0df);
        assert_ne!(one, other, "a neighbouring tree must not be a copy");
        assert!(
            other
                .iter()
                .zip(&one)
                .any(|(a, b)| (a.tilt_rad - b.tilt_rad).abs() > 0.01
                    && (a.half_width - b.half_width).abs() > 0.01),
            "two trees grow the same crown"
        );
    }

    /// The outline of a species follows the shape it is known by: the umbrella pine is widest at
    /// the top, the cone at the foot, the column reaches the top at nearly its full width where
    /// the round crown has already closed, and the cushion hugs the ground.
    #[test]
    fn the_outline_of_each_species_is_the_one_it_is_known_by() {
        assert!(CrownShape::Umbrella.width_at(0.75) > CrownShape::Umbrella.width_at(0.15) * 1.8);
        assert!(CrownShape::Cone.width_at(0.15) > CrownShape::Cone.width_at(0.85) * 2.0);
        assert!(CrownShape::Column.width_at(0.88) > 0.90);
        assert!(CrownShape::Column.width_at(0.88) > CrownShape::Round.width_at(0.88) * 1.25);
        assert!(CrownShape::Round.width_at(0.5) > CrownShape::Round.width_at(0.95));
        assert!(CrownShape::Cushion.width_at(0.10) > 0.8);
        assert!(CrownShape::Cushion.width_at(0.10) > CrownShape::Cushion.width_at(0.95) * 1.6);
        // The mat is a lid over the ground: its whole width at the foot and barely narrower at the
        // top, where a cushion has already closed.
        assert!(CrownShape::Mat.width_at(0.05) > 0.95);
        assert!(CrownShape::Mat.width_at(1.0) > 0.54);
        assert!(CrownShape::Mat.width_at(1.0) > CrownShape::Cushion.width_at(1.0) * 1.5);
    }
}
