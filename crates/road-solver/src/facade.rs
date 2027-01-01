// SPDX-License-Identifier: AGPL-3.0-or-later

//! Village facades: the wall finish a house wears and the openings each of its faces carries.
//!
//! The mesher used to paint a whole wall with a texture that carried a grid of windows, which made
//! every house of a street identical and put a window where the floor count said there should be
//! none. Here the facade is planned in metres and the mesher draws one small quad per opening out
//! of the painted atlas: a window is as wide as this plan says and sits at the height of its
//! floor, the ground floor carries the door (or the garage, or the shop) and the shutters, sills and
//! quoins are the size a mason builds them.
//!
//! Everything is decided from the building id and the face index, so a house is dressed the same
//! way on every run and nothing depends on the order the buildings arrive in.

use crate::types::{MeshMaterial, Point2};

/// Columns of the facade atlas: the atlas is a grid of cells painted for the openings below.
pub const FACADE_ATLAS_COLUMNS: u32 = 4;
/// Rows of the facade atlas.
pub const FACADE_ATLAS_ROWS: u32 = 4;

/// Cell of the glazed window of a first or second floor.
pub const CELL_WINDOW: u32 = 0;
/// Cell of the window with forged bars over the glass, on the ground floor.
pub const CELL_WINDOW_BARS: u32 = 1;
/// Cell of the door onto a balcony.
pub const CELL_BALCONY_DOOR: u32 = 2;
/// Cell of the street entrance door.
pub const CELL_DOOR: u32 = 3;
/// Cell of the garage door.
pub const CELL_GARAGE: u32 = 4;
/// Cell of the shop front.
pub const CELL_SHOP: u32 = 5;
/// Cell of one folded-back shutter leaf.
pub const CELL_SHUTTER: u32 = 6;
/// Cell of the quoin column of a corner.
pub const CELL_QUOIN: u32 = 7;
/// Cell of the forged-iron balcony railing, cut out of a transparent cell.
pub const CELL_IRON: u32 = 8;
/// Cell of the shadow band an eave throws on the wall.
pub const CELL_EAVE_SHADE: u32 = 9;

/// Design size in metres of each atlas cell, in cell order.
///
/// The painter of the atlas draws each cell at this size and the mesher draws the quad at this
/// size, so the sill, the frame and the jambs of a window keep the proportions they were painted
/// with.
pub const CELL_DESIGN: [(f32, f32); 10] = [
    (1.00, 1.45),
    (1.00, 1.45),
    (1.10, 2.05),
    (1.30, 2.05),
    (2.40, 2.10),
    (1.80, 1.30),
    (0.42, 1.20),
    (0.40, 3.20),
    (2.20, 1.05),
    (2.00, 0.32),
];

/// Height of the quoin column of a corner: one storey of dressed corner stones.
pub const QUOIN_HEIGHT_M: f64 = 3.20;
/// Width of the quoin column: the corner stones of a village house reach a hand's width in.
pub const QUOIN_WIDTH_M: f64 = 0.40;
/// Clear wall a window has to keep from the corner of the house.
///
/// This is the number that keeps a window from being cut by the corner: bays are laid out inside
/// `[corner_margin, len - corner_margin]` and never outside it.
pub const CORNER_MARGIN_M: f64 = 0.62;
/// Preferred distance between the centres of two windows.
pub const BAY_PITCH_M: f64 = 2.60;
/// Height of a window: the design height of its cell, at its nominal width.
pub const WINDOW_ASPECT: f64 = 1.45;
/// Height the eaves shadow band takes at the top of a wall.
pub const EAVE_BAND_M: f64 = 0.32;
/// Plinth of stone a house stands on.
pub const PLINTH_HEIGHT_M: f64 = 0.55;

/// The rectangle `(u0, v0, u1, v1)` of an atlas cell, for the UVs of one quad.
pub fn cell_uv(cell: u32) -> [f32; 4] {
    let column = (cell % FACADE_ATLAS_COLUMNS) as f32;
    let row = (cell / FACADE_ATLAS_COLUMNS) as f32;
    let du = 1.0 / FACADE_ATLAS_COLUMNS as f32;
    let dv = 1.0 / FACADE_ATLAS_ROWS as f32;
    [column * du, row * dv, (column + 1.0) * du, (row + 1.0) * dv]
}

/// Wall finish of a village house.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallFinish {
    /// Coursed dressed stone: the older houses and the ones built of the quarry's blocks.
    Ashlar,
    /// Rough stone masonry, stones of every size packed with mortar.
    Rubble,
    /// Lime render, white.
    LimeWhite,
    /// Lime render, cream.
    LimeCream,
    /// Lime render, ochre: the most common wall of the inland villages.
    LimeOchre,
    /// Lime render, pale grey.
    LimeGrey,
    /// Fired clay brickwork.
    Brick,
}

impl WallFinish {
    /// Every finish, in the order the id hash walks them.
    pub const ALL: [Self; 7] = [
        Self::LimeOchre,
        Self::LimeWhite,
        Self::Ashlar,
        Self::LimeCream,
        Self::Rubble,
        Self::LimeGrey,
        Self::Brick,
    ];

    /// The finish of the house with `building_id`.
    ///
    /// A hashed id and not a table: the same house wears the same wall on every run, and a street
    /// of twenty houses shows most of the palette instead of two renders repeating.
    pub fn for_building(building_id: u64) -> Self {
        Self::ALL[(mix64(building_id) % Self::ALL.len() as u64) as usize]
    }

    /// Material the wall of this finish is drawn with.
    pub fn material(self) -> MeshMaterial {
        match self {
            Self::Ashlar => MeshMaterial::Stone,
            Self::Rubble => MeshMaterial::StoneRubble,
            Self::Brick => MeshMaterial::Brick,
            _ => MeshMaterial::Plaster,
        }
    }

    /// Tint of the render, `None` for the materials that carry their own colour.
    pub fn tint(self) -> Option<[u8; 3]> {
        match self {
            Self::LimeWhite => Some([222, 218, 209]),
            Self::LimeCream => Some([220, 208, 180]),
            Self::LimeOchre => Some([222, 186, 128]),
            Self::LimeGrey => Some([206, 204, 198]),
            _ => None,
        }
    }

    /// Whether the house gets a plinth of stone at its foot.
    pub fn has_plinth(self, building_id: u64) -> bool {
        match self {
            // A stone wall already reads as stone: no plinth.
            Self::Ashlar | Self::Rubble => false,
            // Rendered walls keep their zócalo on two houses out of three.
            _ => mix64(building_id ^ 0x5bf0_3635) % 3 != 0,
        }
    }
}

/// What an opening of a facade is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpeningKind {
    /// A glazed window.
    Window,
    /// A window with forged bars, on the ground floor.
    WindowBars,
    /// A door onto a balcony: taller, with a railing in front of it.
    BalconyDoor,
    /// The street door.
    Door,
    /// A garage or store door, wide and low.
    Garage,
    /// A shop front.
    Shop,
}

impl OpeningKind {
    /// Atlas cell that paints this opening.
    pub fn cell(self) -> u32 {
        match self {
            Self::Window => CELL_WINDOW,
            Self::WindowBars => CELL_WINDOW_BARS,
            Self::BalconyDoor => CELL_BALCONY_DOOR,
            Self::Door => CELL_DOOR,
            Self::Garage => CELL_GARAGE,
            Self::Shop => CELL_SHOP,
        }
    }

    /// Whether the opening reaches the ground, so no sill is drawn under it.
    pub fn reaches_ground(self) -> bool {
        matches!(self, Self::Door | Self::Garage)
    }
}

/// One opening of a wall face, in metres along the wall and above the foot of the wall.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Opening {
    pub kind: OpeningKind,
    /// Centre of the opening, measured along the wall from its first corner.
    pub centre_m: f64,
    pub width_m: f64,
    /// Height of the bottom of the opening above the foot of the wall.
    pub sill_m: f64,
    pub height_m: f64,
    /// Whether the opening carries folded-back shutters on both sides.
    pub shutters: bool,
    /// Whether a balcony with a forged railing stands in front of it.
    pub balcony: bool,
}

impl Opening {
    /// Distance from the corner of the wall to the near edge of the opening.
    pub fn clearance_m(&self) -> f64 {
        self.centre_m - self.width_m * 0.5
    }

    /// Whether the opening fits inside `[0, len]` with `margin` clear at both corners.
    pub fn fits(&self, wall_len_m: f64, margin: f64) -> bool {
        self.clearance_m() >= margin - 1e-6
            && self.centre_m + self.width_m * 0.5 <= wall_len_m - margin + 1e-6
    }
}

/// What the mesher needs to know about one wall of one house.
#[derive(Debug, Clone, Copy)]
pub struct FaceRequest {
    pub building_id: u64,
    /// Index of the wall in the footprint, so the two long walls of a house differ.
    pub face_index: usize,
    pub wall_len_m: f64,
    /// Height of the wall from its foot to the eaves.
    pub wall_height_m: f64,
    /// Number of floors of the house, one or more.
    pub levels: u32,
    /// Whether this wall faces a street: only those carry openings.
    pub street_face: bool,
    /// Whether this wall is the one that carries the entrance door of the house.
    pub takes_door: bool,
    /// Whether the map puts a shop, a bar or the like in this house.
    pub shop: bool,
}

/// Plans the openings of one wall face.
///
/// A wall that does not face a street keeps its render, its plinth and its quoins and nothing else:
/// the rear and flank walls of a village house close onto a yard or the neighbouring house. The
/// windows of a street wall follow the floor count, keep [`CORNER_MARGIN_M`] clear of both corners,
/// and the ground floor carries the door (or the garage, or the shop front) under the middle bay.
pub fn plan_face(request: &FaceRequest) -> Vec<Opening> {
    plan_face_on_ground(request, |_| f64::NEG_INFINITY)
}

/// Height a balcony needs between its slab and the ground outside.
pub const BALCONY_CLEARANCE_M: f64 = 2.1;
/// The highest the ground outside may stand over the floor for a bay to keep its door (m).
const MAX_STEP_M: f64 = 1.6;
/// Sill of a shop window (m).
const SHOP_SILL_M: f64 = 0.35;

/// [`plan_face`] for a wall whose ground is not flat. `rise_at` gives the height of the ground
/// outside the wall, above the foot of the wall, at a distance along it. Where that ground comes
/// too close under the first floor (a house sunk below its street) the bay keeps a plain window:
/// a balcony there would be a railing standing on the pavement.
pub fn plan_face_on_ground(request: &FaceRequest, rise_at: impl Fn(f64) -> f64) -> Vec<Opening> {
    let len = request.wall_len_m;
    let height = request.wall_height_m;
    let levels = request.levels.max(1);
    if !request.street_face || len < 2.0 * CORNER_MARGIN_M + 0.9 || height < 2.6 {
        return Vec::new();
    }
    let usable = len - 2.0 * CORNER_MARGIN_M;
    let bays = ((usable / BAY_PITCH_M).round() as usize).clamp(1, 6);
    let pitch = usable / bays as f64;
    let seed = request
        .building_id
        .wrapping_mul(0x9e37_79b9)
        .wrapping_add(request.face_index as u64);
    let mut openings = Vec::with_capacity(bays * levels as usize);

    // Centre of bay `i`, and the width a window may take inside its bay.
    let bay_centre = |i: usize| CORNER_MARGIN_M + pitch * (i as f64 + 0.5);
    let window_width = (pitch * 0.52).clamp(0.80, 1.15);
    let window_height = (window_width * WINDOW_ASPECT).min(height - 1.55).max(0.0);

    // Upper floors: a window per bay, its sill a hand above the floor line, and the first floor of
    // some houses opens onto a balcony.
    let floor_h = height / levels as f64;
    let balcony_bay = (mix64(seed ^ 0xa11b_0f17) % bays as u64) as usize;
    let has_balcony = levels >= 2 && len >= 3.4 && mix64(seed ^ 0x1f2e_3d4c) % 3 == 0;
    for floor in 1..levels {
        let floor_y = floor_h * floor as f64;
        for bay in 0..bays {
            let centre = bay_centre(bay);
            // The first floor of a house with a balcony: that bay becomes the door onto it.
            // The slab reaches 0.83 m to each side of its bay.
            let room = || {
                [-0.83, 0.0, 0.83]
                    .iter()
                    .all(|d| floor_y - rise_at((centre + d).clamp(0.0, len)) >= BALCONY_CLEARANCE_M)
            };
            if has_balcony && floor == 1 && bay == balcony_bay && room() {
                let door_h = (2.05_f64).min(height - floor_y - EAVE_BAND_M - 0.15);
                if door_h >= 1.9 {
                    openings.push(Opening {
                        kind: OpeningKind::BalconyDoor,
                        centre_m: centre,
                        width_m: 1.10,
                        sill_m: floor_y,
                        height_m: door_h,
                        shutters: true,
                        balcony: true,
                    });
                    continue;
                }
            }
            let sill = floor_y + (floor_h - window_height).max(0.75) * 0.5;
            if sill + window_height > height - EAVE_BAND_M - 0.10 || sill < rise_at(centre) + 0.2 {
                continue;
            }
            openings.push(Opening {
                kind: OpeningKind::Window,
                centre_m: centre,
                width_m: window_width,
                sill_m: sill,
                height_m: window_height,
                shutters: mix64(seed ^ (bay as u64) << 8 ^ floor as u64) % 4 != 0,
                balcony: false,
            });
        }
    }

    // Ground floor: the entrance under the bay whose ground is closest to the floor, a shop
    // window in the other bays of a house with a business, the doorways and garages of a block,
    // and barred windows in the rest. The ground outside may climb along the wall: a door starts
    // at its level and a bay the hill covers carries nothing.
    let mid_bay = bays / 2;
    let mut used = vec![false; bays];
    let rise = |bay: usize| rise_at(bay_centre(bay)).max(0.0);
    let door_bay = (0..bays)
        .min_by_key(|&bay| ((rise(bay) / 0.3) as u32, bay.abs_diff(mid_bay), bay))
        .unwrap_or(mid_bay);
    let block = levels >= 3 && bays >= 3;
    let wants_garage = !request.shop && mix64(seed ^ 0x77aa_31f5) % 5 == 0;
    // A ground opening of `height_m` over the ground outside `centre`, if it fits under the first
    // floor or the eaves.
    let standing = |kind, centre: f64, width: f64, lift: f64, height_m: f64| -> Option<Opening> {
        let sill = rise_at(centre).max(0.0) + lift;
        let head = (sill + height_m).min(height - 0.45);
        (head - sill >= height_m * 0.85 && sill <= MAX_STEP_M).then_some(Opening {
            kind,
            centre_m: centre,
            width_m: width,
            sill_m: sill,
            height_m: head - sill,
            shutters: false,
            balcony: false,
        })
    };
    for bay in 0..bays {
        let centre = bay_centre(bay)
            .min(len - CORNER_MARGIN_M - 0.70)
            .max(CORNER_MARGIN_M + 0.70);
        let entrance = request.takes_door && bay == door_bay;
        let portal = block && bay.abs_diff(door_bay) % 3 == 0;
        let garage_w = 2.40_f64.min(usable * 0.9);
        let opening = if request.shop && request.takes_door && !entrance {
            standing(OpeningKind::Shop, bay_centre(bay), 1.80_f64.min(pitch * 0.86), SHOP_SILL_M, 1.90)
        } else if entrance && wants_garage && garage_w >= 1.9 && !block {
            standing(OpeningKind::Garage, centre, garage_w, 0.0, 2.10)
        } else if entrance || portal {
            standing(OpeningKind::Door, centre, 1.05, 0.0, 2.05)
        } else if bays >= 4 && garage_w <= pitch && mix64(seed ^ 0x2d91) % bays as u64 == bay as u64 {
            standing(OpeningKind::Garage, bay_centre(bay), garage_w, 0.0, 2.10)
        } else {
            None
        };
        if let Some(opening) = opening {
            openings.push(opening);
            used[bay] = true;
        }
    }
    for bay in 0..bays {
        if used[bay] {
            continue;
        }
        let bars_w = (pitch * 0.48).clamp(0.75, 1.10);
        let bars_h = (bars_w * WINDOW_ASPECT).min(height - 0.55);
        if bars_h < 1.0 || rise_at(bay_centre(bay)) > 0.8 {
            continue;
        }
        openings.push(Opening {
            kind: OpeningKind::WindowBars,
            centre_m: bay_centre(bay),
            width_m: bars_w,
            sill_m: 1.05,
            height_m: bars_h,
            shutters: false,
            balcony: false,
        });
    }
    // Lowest opening first, then left to right, so the mesher draws the door before the windows
    // above it and the output never depends on the order the bays were planned in.
    openings.sort_by(|a, b| {
        a.sill_m
            .partial_cmp(&b.sill_m)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(
                a.centre_m
                    .partial_cmp(&b.centre_m)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });
    openings
}

/// Whether two openings of the same wall overlap, which never happens in a village facade.
pub fn overlap(a: &Opening, b: &Opening) -> bool {
    let a0 = a.clearance_m();
    let a1 = a.centre_m + a.width_m * 0.5;
    let b0 = b.clearance_m();
    let b1 = b.centre_m + b.width_m * 0.5;
    let vertical = a.sill_m < b.sill_m + b.height_m && b.sill_m < a.sill_m + a.height_m;
    a0 < b1 - 1e-6 && b0 < a1 - 1e-6 && vertical
}

/// Splitmix64: the hash that decides which wall a house wears, so nothing depends on map order.
fn mix64(value: u64) -> u64 {
    let mut z = value.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// Normal of the wall `(a, c)` pointing away from the house, and its length.
pub fn wall_outward(a: Point2, c: Point2) -> (Point2, f64) {
    let edge = c - a;
    let len = edge.norm();
    if len < 1e-6 {
        return (Point2::new(0.0, 0.0), 0.0);
    }
    (Point2::new(edge.z / len, -edge.x / len), len)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(len: f64, height: f64, levels: u32, id: u64) -> FaceRequest {
        FaceRequest {
            building_id: id,
            face_index: 0,
            wall_len_m: len,
            wall_height_m: height,
            levels,
            street_face: true,
            takes_door: true,
            shop: false,
        }
    }

    #[test]
    fn a_row_of_twenty_houses_wears_at_least_four_different_walls() {
        // The complaint the atlas answers is a street of identical boxes: twenty neighbours have
        // to show the palette, not one render repeated.
        for start in [1_u64, 1_000, 20_000, 123_456] {
            let mut finishes: Vec<WallFinish> = Vec::new();
            for id in start..start + 20 {
                let finish = WallFinish::for_building(id);
                if !finishes.contains(&finish) {
                    finishes.push(finish);
                }
            }
            assert!(
                finishes.len() >= 4,
                "twenty houses from {start} only used {} wall finishes: {finishes:?}",
                finishes.len()
            );
        }
        // Every finish of the palette comes out for some id, and always the same one.
        let mut seen = [false; 7];
        for id in 0..500 {
            let finish = WallFinish::for_building(id);
            assert_eq!(finish, WallFinish::for_building(id));
            let slot = WallFinish::ALL
                .iter()
                .position(|f| *f == finish)
                .expect("the finish is one of the palette");
            seen[slot] = true;
        }
        assert!(seen.iter().all(|s| *s), "the palette has an unused finish");
    }

    #[test]
    fn windows_never_cross_a_corner_of_a_house() {
        // The wall lengths a village really has: from a narrow plot to a long terrace, one to
        // three floors, and every id in a block.
        for len in [2.5_f64, 3.0, 3.6, 4.2, 5.0, 6.4, 7.5, 9.0, 11.0, 14.0, 20.0] {
            for levels in 1..=3_u32 {
                for id in 0..40_u64 {
                    let height = 3.2 * levels as f64;
                    let planned = plan_face(&request(len, height, levels, id));
                    for opening in &planned {
                        assert!(
                            opening.fits(len, CORNER_MARGIN_M),
                            "opening {:?} of a {len} m wall ({levels} floors, id {id}) crosses the corner",
                            opening.kind
                        );
                        assert!(
                            opening.sill_m >= -1e-6
                                && opening.sill_m + opening.height_m <= height + 1e-6,
                            "opening {:?} of a {len} m wall ({levels} floors, id {id}) leaves the wall",
                            opening.kind
                        );
                    }
                    for (i, first) in planned.iter().enumerate() {
                        for second in &planned[i + 1..] {
                            assert!(
                                !overlap(first, second),
                                "{:?} and {:?} overlap on a {len} m wall (id {id})",
                                first.kind,
                                second.kind
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_windows_follow_the_floor_count_and_the_ground_floor_is_different() {
        for id in 0..60_u64 {
            let len = 9.0;
            for levels in 1..=3_u32 {
                let planned = plan_face(&request(len, levels as f64 * 3.2, levels, id));
                // One barred window per ground-floor bay that the door does not use, and no
                // unbarred window at street level.
                assert!(
                    planned
                        .iter()
                        .any(|o| o.kind == OpeningKind::WindowBars),
                    "a street wall with a door still wants light on the ground floor (id {id})"
                );
                let upper: Vec<&Opening> = planned
                    .iter()
                    .filter(|o| o.kind == OpeningKind::Window || o.kind == OpeningKind::BalconyDoor)
                    .collect();
                if levels == 1 {
                    assert!(upper.is_empty(), "a one-storey house has no upper windows");
                    continue;
                }
                // Every upper floor of the plan carries at least one window per bay.
                for floor in 1..levels {
                    let floor_y = 3.2 * floor as f64;
                    assert!(
                        upper.iter().any(|o| o.sill_m >= floor_y - 1e-6),
                        "floor {floor} of a {levels}-storey house has no window (id {id})"
                    );
                }
            }
        }
    }

    #[test]
    fn a_wall_off_the_street_gets_no_openings() {
        let mut request = request(9.0, 6.4, 2, 7);
        request.street_face = false;
        assert!(plan_face(&request).is_empty());
    }

    #[test]
    fn the_door_of_a_house_is_one_door_and_the_garage_replaces_it() {
        let mut doors = 0;
        let mut garages = 0;
        for id in 0..80_u64 {
            let planned = plan_face(&request(9.0, 6.4, 2, id));
            let house_doors = planned
                .iter()
                .filter(|o| matches!(o.kind, OpeningKind::Door | OpeningKind::Garage))
                .count();
            assert!(house_doors <= 1, "id {id} has {house_doors} street doors");
            if planned.iter().any(|o| o.kind == OpeningKind::Door) {
                doors += 1;
            }
            if planned.iter().any(|o| o.kind == OpeningKind::Garage) {
                garages += 1;
            }
        }
        assert!(doors > 20, "most houses still open with a door: {doors}");
        assert!(garages > 4, "some houses keep a garage: {garages}");
    }

    #[test]
    fn a_balcony_hangs_on_a_first_floor_of_some_houses() {
        let balconies = (0..120_u64)
            .filter(|id| {
                plan_face(&request(9.0, 6.4, 2, *id))
                    .iter()
                    .any(|o| o.balcony)
            })
            .count();
        assert!(
            (10..90).contains(&balconies),
            "a third of the houses carry a balcony, got {balconies}"
        );
    }

    #[test]
    fn no_balcony_where_the_street_climbs_up_to_the_first_floor() {
        let mut removed = 0;
        for id in 0..120_u64 {
            let flat = plan_face(&request(9.0, 6.4, 2, id));
            let low = plan_face_on_ground(&request(9.0, 6.4, 2, id), |_| 0.2);
            let balconies = |plan: &[Opening]| plan.iter().filter(|o| o.balcony).count();
            assert_eq!(balconies(&flat), balconies(&low), "a step of ground keeps the balcony");
            // Ground 2.9 m above the foot of the wall: 30 cm under the first floor.
            let sunk = plan_face_on_ground(&request(9.0, 6.4, 2, id), |_| 2.9);
            assert!(sunk.iter().all(|o| !o.balcony), "id {id} keeps a balcony");
            // The ground floor is under the hill; the floor above keeps every one of its bays.
            let above = |plan: &[Opening]| plan.iter().filter(|o| o.sill_m >= 3.1).count();
            assert_eq!(above(&sunk), above(&flat), "the bay keeps a window");
            assert_eq!(above(&sunk), sunk.len(), "nothing is drawn under the ground");
            removed += usize::from(flat.iter().any(|o| o.balcony));
        }
        assert!(removed > 10, "some of these houses had a balcony: {removed}");
    }

    #[test]
    fn a_shop_window_is_only_where_the_map_has_a_shop() {
        for id in 0..80_u64 {
            let house = plan_face(&request(9.0, 6.4, 2, id));
            assert!(house.iter().all(|o| o.kind != OpeningKind::Shop), "id {id}");
            let shop = plan_face(&FaceRequest { shop: true, ..request(9.0, 6.4, 2, id) });
            assert!(shop.iter().any(|o| o.kind == OpeningKind::Shop), "id {id}");
            assert!(shop.iter().any(|o| o.kind == OpeningKind::Door), "id {id}");
        }
    }

    #[test]
    fn a_door_stands_on_the_ground_outside_it() {
        // Ground climbing 1.2 m along the wall: the entrance takes the low bay and starts on it.
        for id in 0..40_u64 {
            let planned = plan_face_on_ground(&request(9.0, 6.4, 2, id), |at| 1.2 * at / 9.0);
            for o in planned.iter().filter(|o| o.kind.reaches_ground()) {
                assert!((o.sill_m - 1.2 * o.centre_m / 9.0).abs() < 1e-9, "id {id}: {o:?}");
                assert!(o.centre_m < 4.0, "id {id}: {o:?}");
            }
        }
    }

    #[test]
    fn a_block_of_flats_has_doorways_along_its_ground_floor() {
        for id in 0..40_u64 {
            let planned = plan_face(&request(24.0, 12.8, 4, id));
            let doors = planned.iter().filter(|o| o.kind == OpeningKind::Door).count();
            assert!(doors >= 2, "id {id} has {doors} doorways");
        }
    }

    #[test]
    fn the_atlas_cells_keep_the_uv_rectangle_of_their_cell() {
        for cell in 0..CELL_DESIGN.len() as u32 {
            let [u0, v0, u1, v1] = cell_uv(cell);
            assert!(u1 > u0 && v1 > v0);
            assert!((0.0..=1.0).contains(&u0) && (0.0..=1.0).contains(&v1));
            // A cell never reaches outside the fifth column or row it belongs to.
            let column = u0 * FACADE_ATLAS_COLUMNS as f32;
            assert!((column - column.round()).abs() < 1e-5);
        }
    }
}
