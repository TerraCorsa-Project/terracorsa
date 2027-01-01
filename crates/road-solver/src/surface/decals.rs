// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Where the decals of the road surface go: repair patches, tar snakes, manholes, the broken edge
//! of the asphalt and the oily centre of a lane.
//!
//! The decals are cheap overlay meshes: one quad a few centimetres above the carriageway, sharing
//! one atlas and one alpha-blended material, so a stage full of them is a single draw call. What
//! they add is the surface a driver actually reads at speed, which a tile repeated every eight
//! metres cannot: a patch of fresh mix where the pavement was cut, a black seal along a crack, the
//! cast-iron cover of a village drain, the edge of the asphalt crumbling into the gravel.
//!
//! Placement is scheduled, not sampled per segment: every kind of decal has a spacing along the
//! road, and the position of the n-th slot is jittered by a hash of `(road seed, n, kind)`. Three
//! consequences, and all three are what the tests pin:
//!
//! - the density per kilometre is the spacing divided by the road class, whatever the sample rate
//!   of the generator, so it can be measured and held to a target;
//! - the same road always produces the same decals, in the same order, with no hash map in sight:
//!   the output stays deterministic;
//! - a decal is placed where the road is, not where the mesh generator happens to cut it, so a
//!   patch never straddles a junction platform or a bridge deck: callers mark those segments as
//!   [`DecalSegment::blocked`].
//!
//! Nothing here knows about vertices: [`plan_segment`] answers in the frame of one segment of
//! carriageway (distance along it, offset across it) and the mesh generator turns each [`Decal`]
//! into a quad.

use crate::types::HighwayKind;

/// Atlas grid the decal meshes sample. It has to match the one the `ac-formats` painter and the
/// material use; a test of the pipeline compares the two.
pub const DECAL_ATLAS_COLUMNS: u32 = 4;
/// Row count of the decal atlas.
pub const DECAL_ATLAS_ROWS: u32 = 4;

/// Cell of the atlas painting a repair patch of fresh mix.
pub const DECAL_CELL_PATCH_FRESH: u32 = 0;
/// Cell of the atlas painting a surface dressing (chip seal).
pub const DECAL_CELL_PATCH_CHIP_SEAL: u32 = 1;
/// Cell of the atlas painting a tar-sealed crack.
pub const DECAL_CELL_TAR_CRACK: u32 = 2;
/// Cell of the atlas painting a manhole cover.
pub const DECAL_CELL_MANHOLE: u32 = 3;
/// Cell of the atlas painting the broken edge of the asphalt.
pub const DECAL_CELL_BROKEN_EDGE: u32 = 4;
/// Cell of the atlas painting the oily centre of a lane.
pub const DECAL_CELL_LANE_OIL: u32 = 5;

/// One kind of decal laid over the carriageway.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecalKind {
    /// A repair patch of fresh mix, darker and smoother than the road around it.
    PatchFresh,
    /// A patch of surface dressing (chip seal), paler and coarser.
    PatchChipSeal,
    /// A tar-sealed crack running along the road.
    TarCrack,
    /// A tar-sealed crack running across it.
    TarCrackAcross,
    /// A cast-iron manhole or drain cover.
    Manhole,
    /// The crumbling border of the asphalt against the gravel shoulder.
    BrokenEdge,
    /// The oily, unpolished centre of a lane.
    LaneOil,
}

impl DecalKind {
    /// Atlas cell this kind samples.
    pub fn atlas_cell(self) -> u32 {
        match self {
            Self::PatchFresh => DECAL_CELL_PATCH_FRESH,
            Self::PatchChipSeal => DECAL_CELL_PATCH_CHIP_SEAL,
            Self::TarCrack | Self::TarCrackAcross => DECAL_CELL_TAR_CRACK,
            Self::Manhole => DECAL_CELL_MANHOLE,
            Self::BrokenEdge => DECAL_CELL_BROKEN_EDGE,
            Self::LaneOil => DECAL_CELL_LANE_OIL,
        }
    }

    /// Metres of road one `u` tile of this kind covers, for the decals that repeat along the road
    /// (a snake, the edge, the oil), `None` for the ones that draw their whole cell once (a patch,
    /// a cover).
    pub fn repeat_m(self) -> Option<f64> {
        match self {
            // A crack is drawn in tiles of 1.5 m, short enough that its wander never repeats
            // visibly along a 40 m crack and long enough that the texel stays under a centimetre.
            Self::TarCrack | Self::TarCrackAcross => Some(1.5),
            // The edge and the oil are noise, so they tile without a pattern; a longer tile keeps
            // the texel small.
            Self::BrokenEdge => Some(2.5),
            Self::LaneOil => Some(3.0),
            Self::PatchFresh | Self::PatchChipSeal | Self::Manhole => None,
        }
    }

    /// Whether the cell is sampled with `u` along the road (`false`) or across it (`true`), which
    /// is how one crack cell serves both a longitudinal and a transverse seal.
    pub fn u_across(self) -> bool {
        matches!(self, Self::TarCrackAcross)
    }
}

/// How much of each kind of decal a stretch of road carries.
///
/// The distances are what a Spanish secondary or local road shows over a kilometre: a repair
/// patch every 70 m, a tar-sealed crack every 120 m of which about 35 m are visible, a manhole
/// every 45 m inside a village, and the edge crumbling into the gravel for a third of its length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecalDensity {
    /// Mean distance between repair patches (m), fresh mix and chip seal together.
    pub patch_spacing_m: f64,
    /// Mean distance between the tar snakes that run along the road (m).
    pub crack_spacing_m: f64,
    /// Length of one tar snake (m), minimum and maximum.
    pub crack_len_m: (f64, f64),
    /// Mean distance between the tar snakes that run across the road (m).
    pub cross_crack_spacing_m: f64,
    /// Mean distance between manholes inside a village (m). `0.0` outside one.
    pub manhole_spacing_m: f64,
    /// Mean distance between the stretches of crumbled asphalt edge (m). `0.0` on a road with no
    /// gravel shoulder to crumble into.
    pub edge_spacing_m: f64,
}

impl DecalDensity {
    /// Decals of a road of class `kind`: a motorway is patched and sealed but has no crumbling
    /// gravel edge, a village street is full of patches and drains.
    pub fn for_class(kind: HighwayKind) -> Self {
        match kind {
            HighwayKind::Motorway => Self {
                patch_spacing_m: 110.0,
                crack_spacing_m: 200.0,
                crack_len_m: (25.0, 70.0),
                cross_crack_spacing_m: 260.0,
                manhole_spacing_m: 0.0,
                edge_spacing_m: 0.0,
            },
            HighwayKind::Primary => Self {
                patch_spacing_m: 85.0,
                crack_spacing_m: 150.0,
                crack_len_m: (20.0, 60.0),
                cross_crack_spacing_m: 200.0,
                manhole_spacing_m: 0.0,
                edge_spacing_m: 90.0,
            },
            HighwayKind::Secondary => Self {
                patch_spacing_m: 70.0,
                crack_spacing_m: 120.0,
                crack_len_m: (18.0, 55.0),
                cross_crack_spacing_m: 160.0,
                manhole_spacing_m: 0.0,
                edge_spacing_m: 55.0,
            },
            HighwayKind::Tertiary | HighwayKind::Unclassified => Self {
                patch_spacing_m: 60.0,
                crack_spacing_m: 100.0,
                crack_len_m: (15.0, 50.0),
                cross_crack_spacing_m: 140.0,
                manhole_spacing_m: 0.0,
                edge_spacing_m: 45.0,
            },
            HighwayKind::Residential => Self {
                patch_spacing_m: 45.0,
                crack_spacing_m: 80.0,
                crack_len_m: (12.0, 40.0),
                cross_crack_spacing_m: 110.0,
                manhole_spacing_m: 45.0,
                edge_spacing_m: 35.0,
            },
            HighwayKind::Track | HighwayKind::Raceway | HighwayKind::Footway => Self {
                patch_spacing_m: 0.0,
                crack_spacing_m: 0.0,
                crack_len_m: (0.0, 0.0),
                cross_crack_spacing_m: 0.0,
                manhole_spacing_m: 0.0,
                edge_spacing_m: 0.0,
            },
        }
    }

    /// Average number of decals of one kind per kilometre, for the build log and the tests.
    pub fn per_km(&self) -> DecalPerKm {
        let mean_crack_len = 0.5 * (self.crack_len_m.0 + self.crack_len_m.1);
        // What actually gets drawn: a slot is skipped by its own hash, so the expectation is the
        // schedule times the fraction of slots that survive.
        let span = |spacing: f64, skip: f64| {
            if spacing > 0.0 {
                (1.0 - skip) * 1000.0 / spacing
            } else {
                0.0
            }
        };
        DecalPerKm {
            patches: span(self.patch_spacing_m, PATCH_SKIP),
            cracks: span(self.crack_spacing_m, CRACK_SKIP),
            crack_metres: span(self.crack_spacing_m, CRACK_SKIP) * mean_crack_len,
            cross_cracks: span(self.cross_crack_spacing_m, CROSS_CRACK_SKIP),
            manholes: span(self.manhole_spacing_m, MANHOLE_SKIP),
            edge_stretches: span(self.edge_spacing_m, EDGE_SKIP),
        }
    }
}

/// Expected decals of each kind over a kilometre of road.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DecalPerKm {
    pub patches: f64,
    pub cracks: f64,
    pub crack_metres: f64,
    pub cross_cracks: f64,
    pub manholes: f64,
    pub edge_stretches: f64,
}

/// What the planner is told about one segment of carriageway.
///
/// A segment is whatever the mesh generator is about to draw: a stretch between two consecutive
/// samples, a couple of metres long at most, which every decal fits inside.
#[derive(Clone, Copy, Debug)]
pub struct DecalSegment {
    /// Distance along the road at the start of the segment (m), the schedule's clock.
    pub s_m: f64,
    /// Length of the segment along the road (m).
    pub len_m: f64,
    /// Half the width of the carriageway (m).
    pub half_width_m: f64,
    /// Lanes the carriageway carries, as the wheel tracks count them.
    pub lanes: u8,
    /// Whether the road is one way.
    pub oneway: bool,
    /// Road class, which decides the density.
    pub kind: HighwayKind,
    /// Inside a village or a town.
    pub urban: bool,
    /// Seed of the road, so two roads never carry the same decals.
    pub seed: u32,
    /// A junction platform, a bridge deck or a tunnel: no decal at all, the painted lines of the
    /// platform and the joints of the deck already say what the surface is.
    pub blocked: bool,
}

/// One decal, in the frame of the segment it belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decal {
    pub kind: DecalKind,
    /// Distance along the segment (m) where the decal starts.
    pub s_start: f64,
    /// Distance along the segment (m) where it ends.
    pub s_end: f64,
    /// Centre offset from the centreline (m, right positive), at the start and at the end: a tar
    /// snake wanders, a patch does not.
    pub lateral_start: f64,
    pub lateral_end: f64,
    /// Half the width across the road (m).
    pub half_width_m: f64,
    /// Phase of the `u` coordinate, in tiles, for the kinds that repeat along the road.
    pub u_phase: f32,
}

impl Decal {
    /// Length of the decal along the road (m).
    pub fn len_m(&self) -> f64 {
        self.s_end - self.s_start
    }

    /// The offsets its two edges reach, as `[low, high]` across the road (m).
    pub fn lateral_span(&self) -> [f64; 2] {
        let lo = self.lateral_start.min(self.lateral_end) - self.half_width_m;
        let hi = self.lateral_start.max(self.lateral_end) + self.half_width_m;
        [lo, hi]
    }
}

/// Smallest decal the generator draws: anything shorter is a sliver clipped by the end of a
/// segment and reads as dirt on the road.
pub const MIN_DECAL_LEN_M: f64 = 0.30;

/// Distance from the edge of the carriageway every decal keeps clear (m), so nothing is painted
/// over the cut where the asphalt meets the shoulder unless it is the edge decal itself.
pub const DECAL_EDGE_MARGIN_M: f64 = 0.05;

/// Fraction of the half width of the carriageway a repair or a cover keeps within.
///
/// A patch is laid by the maintenance crew in a whole lane, never across the edge line nor over
/// the joint where the asphalt is sewn to the shoulder, so it is kept well inside the asphalt: a
/// two-metre patch on a seven-metre road still lands entirely on the carriageway.
pub const PATCH_INSIDE_FRACTION: f64 = 0.72;

/// Half the width of a tar-sealed crack, seal included (m).
pub const TAR_CRACK_HALF_W_M: f64 = 0.16;

/// Half the width of the crumbled-edge strip (m).
pub const BROKEN_EDGE_HALF_W_M: f64 = 0.20;

/// Half the width of the oily centre of a lane (m).
pub const LANE_OIL_HALF_W_M: f64 = 0.55;

/// Half the width of a manhole cover plus its frame (m).
pub const MANHOLE_HALF_W_M: f64 = 0.36;

/// Range of the length of a repair patch along the road (m).
pub const PATCH_LEN_M: (f64, f64) = (1.20, 3.00);

/// Range of the width of a repair patch across the road (m).
pub const PATCH_WIDTH_M: (f64, f64) = (1.00, 2.40);

/// Mean distance between the covers of a village street (m): water, drains and telephone, one
/// every few tens of metres along the lane.
pub const URBAN_MANHOLE_SPACING_M: f64 = 45.0;

/// Range of the length of one stretch of crumbled asphalt edge (m). Short enough that two of them
/// never overlap whatever the spacing of the road class.
pub const EDGE_LEN_M: (f64, f64) = (10.0, 24.0);

/// Fraction of the scheduled slots that are skipped, so the spacing averages out instead of
/// ticking like a clock and no two roads look alike.
const PATCH_SKIP: f64 = 0.35;
const CRACK_SKIP: f64 = 0.40;
const CROSS_CRACK_SKIP: f64 = 0.30;
const MANHOLE_SKIP: f64 = 0.20;
const EDGE_SKIP: f64 = 0.30;

const SALT_PATCH: u32 = 0x0b1e_5a17;
const SALT_PATCH_TONE: u32 = 0x5c31_2e0b;
const SALT_CRACK: u32 = 0x1d2c_3b4a;
const SALT_CROSS: u32 = 0x7a19_0c2d;
const SALT_MANHOLE: u32 = 0x33f1_a6c5;
const SALT_EDGE: u32 = 0x6c8d_1153;


/// A hash of three numbers into `0..=u32::MAX`, the only source of variation here.
fn hash_mix(a: u32, b: u32, salt: u32) -> u32 {
    let mut h = a
        .wrapping_mul(0x27d4_eb2d)
        .wrapping_add(b.wrapping_mul(0x1656_67b1))
        ^ salt.wrapping_mul(0x9e37_79b9);
    h ^= h >> 15;
    h = h.wrapping_mul(0x85eb_ca6b);
    h ^= h >> 13;
    h = h.wrapping_mul(0xc2b2_ae35);
    h ^ (h >> 16)
}

/// A hash of three numbers into `0.0..1.0`.
fn hash01(a: u32, b: u32, salt: u32) -> f64 {
    f64::from(hash_mix(a, b, salt) >> 8) / 16_777_216.0
}

/// Wanders the centre of a tar snake along the road: `0.35 m` amplitude over tens of metres, so a
/// crack follows the joint of the pavement instead of the centreline.
fn crack_wander(s_abs: f64, seed: u32) -> f64 {
    let phase = hash01(seed, 0, SALT_CRACK) * std::f64::consts::TAU;
    let phase2 = hash01(seed, 1, SALT_CRACK) * std::f64::consts::TAU;
    (s_abs / 11.0 + phase).sin() * 0.32 + (s_abs / 4.3 + phase2).sin() * 0.16
}

/// Clamps a decal's centre so the quad stays inside the carriageway, and reports whether the
/// clamped decal still has a width worth drawing.
fn fit_lateral(centre: f64, half_width: f64, half_width_road: f64) -> Option<f64> {
    fit_lateral_within(centre, half_width, half_width_road, 1.0)
}

/// [`fit_lateral`] over the inner `fraction` of the carriageway, for the decals that must stay
/// clear of the edge line and of the joint with the shoulder.
fn fit_lateral_within(
    centre: f64,
    half_width: f64,
    half_width_road: f64,
    fraction: f64,
) -> Option<f64> {
    let limit = half_width_road * fraction - DECAL_EDGE_MARGIN_M - half_width;
    if limit < 0.0 {
        return None;
    }
    Some(centre.clamp(-limit, limit))
}

/// Decals of one segment of carriageway, in the segment's own frame, in a fixed order.
///
/// The order is by kind and then by position along the road, so the mesh generator can walk the
/// slice and push quads without sorting anything.
pub fn plan_segment(seg: &DecalSegment) -> Vec<Decal> {
    let mut out = Vec::new();
    if seg.blocked || seg.len_m <= 0.0 || seg.half_width_m <= 0.0 {
        return out;
    }
    let density = DecalDensity::for_class(seg.kind);
    // A dirt track or a raceway has no asphalt to repair: a class with no schedule lays nothing,
    // not even the oil of the lanes it does not have.
    if density.patch_spacing_m <= 0.0 {
        return out;
    }
    let hw = seg.half_width_m;
    let s0 = seg.s_m;
    let s1 = seg.s_m + seg.len_m;

    // Repair patches: one slot every `patch_spacing_m`, half fresh mix and half surface dressing.
    if density.patch_spacing_m > 0.0 {
        for slot in slots_in(s0, s1, density.patch_spacing_m) {
            if hash01(seg.seed, slot as u32, SALT_PATCH) < PATCH_SKIP {
                continue;
            }
            let spacing = density.patch_spacing_m;
            let start = slot as f64 * spacing
                + hash01(seg.seed, slot as u32, SALT_PATCH ^ 0x11) * spacing * 0.8;
            if start < s0 || start >= s1 {
                continue;
            }
            // A patch is one quad sampling the whole cell, so it is never cut by the end of a
            // segment: it is shortened to fit, and dropped when what is left is a sliver.
            let len = lerp_pair(
                PATCH_LEN_M,
                hash01(seg.seed, slot as u32, SALT_PATCH ^ 0x22),
            )
            .min(s1 - start);
            if len < MIN_DECAL_LEN_M {
                continue;
            }
            let width = lerp_pair(
                PATCH_WIDTH_M,
                hash01(seg.seed, slot as u32, SALT_PATCH ^ 0x33),
            );
            let half = width * 0.5;
            let spread = (hw * PATCH_INSIDE_FRACTION - DECAL_EDGE_MARGIN_M - half).max(0.0);
            let tone = hash01(seg.seed, slot as u32, SALT_PATCH_TONE);
            let centre = (tone * 2.0 - 1.0) * spread;
            if let Some(centre) = fit_lateral_within(centre, half, hw, PATCH_INSIDE_FRACTION) {
                out.push(Decal {
                    kind: if tone < 0.75 {
                        DecalKind::PatchFresh
                    } else {
                        DecalKind::PatchChipSeal
                    },
                    s_start: start - s0,
                    s_end: start - s0 + len,
                    lateral_start: centre,
                    lateral_end: centre,
                    half_width_m: half,
                    u_phase: 0.0,
                });
            }
        }
    }

    // Tar snakes along the road: a crack every `crack_spacing_m`, several tens of metres long, so
    // most segments of a stretch that has one carry a piece of it.
    if density.crack_spacing_m > 0.0 {
        for slot in slots_in(s0 - density.crack_len_m.1, s1, density.crack_spacing_m) {
            if hash01(seg.seed, slot as u32, SALT_CRACK ^ 0x01) < CRACK_SKIP {
                continue;
            }
            let spacing = density.crack_spacing_m;
            let start = slot as f64 * spacing
                + hash01(seg.seed, slot as u32, SALT_CRACK ^ 0x02) * spacing * 0.6;
            let len = lerp_pair(
                density.crack_len_m,
                hash01(seg.seed, slot as u32, SALT_CRACK ^ 0x03),
            );
            let (a, b) = (start.max(s0), (start + len).min(s1));
            if b - a < MIN_DECAL_LEN_M {
                continue;
            }
            // The crack sits in the middle of one side of the carriageway, never along the
            // painted lines (a seal wandering beside one makes it look cut out by hand), and
            // wanders a little; the offset is computed from the distance along the whole road,
            // so it continues across the segments the generator cuts.
            let side = if hash01(seg.seed, slot as u32, SALT_CRACK ^ 0x04) < 0.5 {
                -1.0
            } else {
                1.0
            };
            let base = side * hw * 0.5;
            let phase = hash01(seg.seed, slot as u32, SALT_CRACK ^ 0x05) * 3.0;
            let centre_at = |s: f64| {
                let centre = base + crack_wander(s, seg.seed) * 0.35;
                fit_lateral(centre, TAR_CRACK_HALF_W_M, hw).unwrap_or(0.0)
            };
            out.push(Decal {
                kind: DecalKind::TarCrack,
                s_start: a - s0,
                s_end: b - s0,
                lateral_start: centre_at(a),
                lateral_end: centre_at(b),
                half_width_m: TAR_CRACK_HALF_W_M,
                u_phase: phase as f32,
            });
        }
    }

    // Transverse cracks: a seal across the whole carriageway.
    if density.cross_crack_spacing_m > 0.0 {
        for slot in slots_in(s0, s1, density.cross_crack_spacing_m) {
            if hash01(seg.seed, slot as u32, SALT_CROSS) < CROSS_CRACK_SKIP {
                continue;
            }
            let spacing = density.cross_crack_spacing_m;
            let start = slot as f64 * spacing
                + hash01(seg.seed, slot as u32, SALT_CROSS ^ 0x11) * spacing * 0.8;
            let half = TAR_CRACK_HALF_W_M;
            if start < s0 || start + 2.0 * half > s1 {
                continue;
            }
            out.push(Decal {
                kind: DecalKind::TarCrackAcross,
                s_start: start - s0,
                s_end: start - s0 + 2.0 * half,
                lateral_start: 0.0,
                lateral_end: 0.0,
                half_width_m: hw - DECAL_EDGE_MARGIN_M,
                u_phase: hash01(seg.seed, slot as u32, SALT_CROSS ^ 0x12) as f32,
            });
        }
    }

    // Manholes: only inside a village, and only where the carriageway is wide enough to hold one.
    // A village street carries covers whatever its class: the water and the drains run under it.
    let manhole_spacing = if seg.urban {
        URBAN_MANHOLE_SPACING_M
    } else {
        density.manhole_spacing_m
    };
    if manhole_spacing > 0.0 && hw * 2.0 >= 4.0 {
        for slot in slots_in(s0, s1, manhole_spacing) {
            if hash01(seg.seed, slot as u32, SALT_MANHOLE) < MANHOLE_SKIP {
                continue;
            }
            let spacing = manhole_spacing;
            let start = slot as f64 * spacing
                + hash01(seg.seed, slot as u32, SALT_MANHOLE ^ 0x11) * spacing * 0.8;
            let size = 2.0 * MANHOLE_HALF_W_M;
            if start < s0 || start + size > s1 {
                continue;
            }
            let lanes = seg.lanes.max(1) as f64;
            let lane_w = (hw * 2.0) / lanes;
            let lane = (hash01(seg.seed, slot as u32, SALT_MANHOLE ^ 0x22) * lanes)
                .floor()
                .min(lanes - 1.0);
            let centre = -hw + lane_w * (lane + 0.5);
            if let Some(centre) = fit_lateral(centre, MANHOLE_HALF_W_M, hw) {
                out.push(Decal {
                    kind: DecalKind::Manhole,
                    s_start: start - s0,
                    s_end: start - s0 + size,
                    lateral_start: centre,
                    lateral_end: centre,
                    half_width_m: MANHOLE_HALF_W_M,
                    u_phase: 0.0,
                });
            }
        }
    }

    // The crumbled border of the asphalt, one side at a time, in stretches of a few dozen metres.
    // The stretch and its jitter are kept inside the spacing, so two of them never overlap and the
    // count per kilometre is the one the density promises.
    if density.edge_spacing_m > 0.0 && hw > BROKEN_EDGE_HALF_W_M + 0.4 {
        for slot in slots_in(s0 - EDGE_LEN_M.1, s1, density.edge_spacing_m) {
            if hash01(seg.seed, slot as u32, SALT_EDGE) < EDGE_SKIP {
                continue;
            }
            let spacing = density.edge_spacing_m;
            let start = slot as f64 * spacing
                + hash01(seg.seed, slot as u32, SALT_EDGE ^ 0x11) * spacing * 0.5;
            let len = lerp_pair(
                EDGE_LEN_M,
                hash01(seg.seed, slot as u32, SALT_EDGE ^ 0x22),
            );
            let (a, b) = (start.max(s0), (start + len).min(s1));
            if b - a < MIN_DECAL_LEN_M {
                continue;
            }
            let side = if hash01(seg.seed, slot as u32, SALT_EDGE ^ 0x33) < 0.5 {
                -1.0
            } else {
                1.0
            };
            let centre = side * (hw - BROKEN_EDGE_HALF_W_M - DECAL_EDGE_MARGIN_M);
            out.push(Decal {
                kind: DecalKind::BrokenEdge,
                s_start: a - s0,
                s_end: b - s0,
                lateral_start: centre,
                lateral_end: centre,
                half_width_m: BROKEN_EDGE_HALF_W_M,
                u_phase: hash01(seg.seed, slot as u32, SALT_EDGE ^ 0x44) as f32,
            });
        }
    }

    // The oily centre of each lane, wherever the carriageway carries more than a single track.
    let tracks = lane_count(seg);
    if tracks >= 2 && hw * 2.0 >= 5.0 {
        let lane_w = (hw * 2.0) / tracks as f64;
        for lane in 0..tracks {
            let centre = -hw + lane_w * (lane as f64 + 0.5);
            let Some(centre) = fit_lateral(centre, LANE_OIL_HALF_W_M, hw) else {
                continue;
            };
            let phase = hash01(seg.seed, lane as u32, SALT_CRACK ^ 0x77)
                + seg.s_m / DecalKind::LaneOil.repeat_m().unwrap_or(3.0);
            out.push(Decal {
                kind: DecalKind::LaneOil,
                s_start: 0.0,
                s_end: seg.len_m,
                lateral_start: centre,
                lateral_end: centre,
                half_width_m: LANE_OIL_HALF_W_M,
                u_phase: phase as f32,
            });
        }
    }

    out
}

/// Lanes the carriageway carries, counted the way the wheel tracks are.
fn lane_count(seg: &DecalSegment) -> usize {
    if seg.lanes >= 2 {
        seg.lanes as usize
    } else if seg.oneway || seg.half_width_m * 2.0 >= 5.5 {
        2
    } else {
        1
    }
}

/// Slots of a schedule of `spacing` metres that can produce a decal touching `[s0, s1)`.
fn slots_in(s0: f64, s1: f64, spacing: f64) -> std::ops::RangeInclusive<i64> {
    if spacing <= 0.0 || s1 <= s0 {
        return 0..=-1;
    }
    let first = (s0 / spacing).floor() as i64 - 1;
    let last = (s1 / spacing).floor() as i64 + 1;
    first..=last
}

/// A value between the two ends of `range` at `t` in `0..1`.
fn lerp_pair(range: (f64, f64), t: f64) -> f64 {
    range.0 + (range.1 - range.0) * t.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight road of `len_m` metres cut into `step_m` segments, `half_width_m` wide.
    fn road(
        len_m: f64,
        step_m: f64,
        half_width_m: f64,
        kind: HighwayKind,
        urban: bool,
    ) -> Vec<DecalSegment> {
        let count = (len_m / step_m) as usize;
        (0..count)
            .map(|i| DecalSegment {
                s_m: i as f64 * step_m,
                len_m: step_m,
                half_width_m,
                lanes: 2,
                oneway: false,
                kind,
                urban,
                seed: 0x51ed_c0de,
                blocked: false,
            })
            .collect()
    }

    fn plan_all(segments: &[DecalSegment]) -> Vec<Decal> {
        segments.iter().flat_map(plan_segment).collect()
    }

    /// Plans a road and reports `(absolute start along the road, decal)` pairs, so a test can tell
    /// one crack cut into pieces from several cracks.
    fn plan_slices(segments: &[DecalSegment]) -> Vec<(f64, Decal)> {
        let mut out = Vec::new();
        for segment in segments {
            for decal in plan_segment(segment) {
                out.push((segment.s_m + decal.s_start, decal));
            }
        }
        out
    }

    /// Number of stretches (runs of pieces that meet end to end) of one kind.
    fn stretches(slices: &[(f64, Decal)], kind: DecalKind) -> usize {
        let mut runs = 0;
        let mut last_end: Option<f64> = None;
        for (start, decal) in slices.iter().filter(|(_, d)| d.kind == kind) {
            let continues = last_end.is_some_and(|end| (end - start).abs() < 1e-9);
            if !continues {
                runs += 1;
            }
            last_end = Some(start + decal.len_m());
        }
        runs
    }


    #[test]
    fn the_density_per_kilometre_of_a_secondary_road_lands_on_its_target() {
        let segments = road(4000.0, 2.0, 3.25, HighwayKind::Secondary, false);
        let slices = plan_slices(&segments);
        let target = DecalDensity::for_class(HighwayKind::Secondary).per_km();
        let count = |predicate: &dyn Fn(&Decal) -> bool| -> f64 {
            slices.iter().filter(|(_, d)| predicate(d)).count() as f64 / 4.0
        };
        let patches =
            count(&|d| matches!(d.kind, DecalKind::PatchFresh | DecalKind::PatchChipSeal));
        // A crack is drawn as one quad per segment, so its pieces have to be gathered back into
        // the stretches they came from before counting them.
        let cracks = stretches(&slices, DecalKind::TarCrack) as f64 / 4.0;
        let across = count(&|d| d.kind == DecalKind::TarCrackAcross);
        let edges = stretches(&slices, DecalKind::BrokenEdge) as f64 / 4.0;
        // The expected value of a schedule with a skip fraction, within a quarter: what the test
        // holds is that the density follows the road class, not the exact count of a hash.
        let near = |got: f64, want: f64| (got - want).abs() <= want * 0.25 + 1.0;
        assert!(
            near(patches, target.patches),
            "{patches} patches/km, target {:.1}",
            target.patches
        );
        assert!(
            near(cracks, target.cracks),
            "{cracks} cracks/km, target {:.1}",
            target.cracks
        );
        assert!(
            near(across, target.cross_cracks),
            "{across} cross cracks/km, target {:.1}",
            target.cross_cracks
        );
        let pieces = slices.iter().filter(|(_, d)| d.kind == DecalKind::BrokenEdge).count();
        assert!(
            near(edges, target.edge_stretches),
            "{edges} edge stretches/km ({pieces} pieces), target {:.1}",
            target.edge_stretches
        );
        // The metres of visible crack are what a driver sees: tens of metres per kilometre.
        let crack_m: f64 = slices
            .iter()
            .filter(|(_, d)| d.kind == DecalKind::TarCrack)
            .map(|(_, d)| d.len_m())
            .sum::<f64>()
            / 4.0;
        assert!(
            near(crack_m, target.crack_metres),
            "{crack_m:.0} m of crack/km, target {:.0}",
            target.crack_metres
        );
    }

    #[test]
    fn a_village_street_carries_manholes_and_a_motorway_does_not() {
        let village = road(3000.0, 2.0, 2.9, HighwayKind::Residential, true);
        let manholes = plan_all(&village)
            .iter()
            .filter(|d| d.kind == DecalKind::Manhole)
            .count();
        assert!(manholes >= 30, "a 3 km street carries a manhole every few tens of metres, got {manholes}");
        let motorway = road(3000.0, 2.0, 6.0, HighwayKind::Motorway, false);
        assert!(
            plan_all(&motorway).iter().all(|d| d.kind != DecalKind::Manhole),
            "a motorway has no manholes"
        );
    }

    #[test]
    fn no_decal_reaches_outside_the_carriageway() {
        for kind in [
            HighwayKind::Motorway,
            HighwayKind::Secondary,
            HighwayKind::Residential,
            HighwayKind::Track,
        ] {
            for half_width in [2.4, 2.75, 3.25, 5.0] {
                let segments = road(600.0, 2.0, half_width, kind, true);
                for decal in plan_all(&segments) {
                    let [lo, hi] = decal.lateral_span();
                    assert!(
                        lo >= -half_width - 1e-9 && hi <= half_width + 1e-9,
                        "{:?} reaches {lo:.2}..{hi:.2} on a {:.2} m half carriageway",
                        decal.kind,
                        half_width
                    );
                }
            }
        }
    }

    #[test]
    fn every_decal_stays_inside_its_own_segment() {
        let segments = road(500.0, 1.5, 3.25, HighwayKind::Secondary, true);
        for decal in plan_all(&segments) {
            assert!(decal.s_start >= -1e-9, "{decal:?} starts before its segment");
            assert!(
                decal.s_end <= 1.5 + 1e-9,
                "{decal:?} runs past the end of its segment"
            );
            assert!(decal.len_m() >= MIN_DECAL_LEN_M - 1e-9 || decal.kind == DecalKind::LaneOil);
        }
    }

    #[test]
    fn a_blocked_segment_carries_nothing() {
        let mut segments = road(300.0, 2.0, 3.25, HighwayKind::Secondary, true);
        for segment in &mut segments {
            segment.blocked = true;
        }
        assert!(plan_all(&segments).is_empty());
    }

    #[test]
    fn the_same_road_always_gives_the_same_decals_and_two_roads_do_not() {
        let first = plan_all(&road(400.0, 2.0, 3.25, HighwayKind::Secondary, true));
        let second = plan_all(&road(400.0, 2.0, 3.25, HighwayKind::Secondary, true));
        assert_eq!(first, second, "the placement must not depend on anything but the seed");
        let mut other = road(400.0, 2.0, 3.25, HighwayKind::Secondary, true);
        for segment in &mut other {
            segment.seed ^= 0x9e37_79b9;
        }
        let third = plan_all(&other);
        assert_ne!(first, third, "a different road must not repeat the same decals");
    }

    #[test]
    fn a_narrow_track_carries_no_decal_at_all() {
        let segments = road(500.0, 2.0, 2.75, HighwayKind::Track, false);
        assert!(plan_all(&segments).is_empty());
    }

    #[test]
    fn the_snake_of_a_long_crack_continues_across_segments() {
        // A crack is cut into one quad per segment; the offsets of two neighbouring quads have to
        // meet, so the seal reads as one line instead of a staircase.
        let segments = road(2000.0, 2.0, 3.25, HighwayKind::Secondary, false);
        let mut pieces: Vec<(f64, Decal)> = Vec::new();
        for segment in &segments {
            for decal in plan_segment(segment) {
                if decal.kind == DecalKind::TarCrack {
                    pieces.push((segment.s_m, decal));
                }
            }
        }
        assert!(pieces.len() > 40, "expected a long crack, got {} pieces", pieces.len());
        let mut joined = 0;
        for pair in pieces.windows(2) {
            let (s0, a) = (&pair[0].0, &pair[0].1);
            let (s1, b) = (&pair[1].0, &pair[1].1);
            if (s0 + a.len_m() - s1).abs() < 1e-6 && (a.lateral_end - b.lateral_start).abs() < 1e-9
            {
                joined += 1;
            }
        }
        assert!(joined >= 10, "only {joined} pieces of crack meet their neighbour");
    }
}
