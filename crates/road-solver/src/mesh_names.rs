// SPDX-License-Identifier: AGPL-3.0-or-later

//! Surfaces read off the names of the physics meshes.
//!
//! Assetto Corsa decides the physics of a mesh from its name: one or more digits (the `1` that
//! makes it a collision surface) followed by a surface key, up to the first underscore. The
//! generator names every surface it draws that way, so asking a name what it is drawn with answers
//! which surfaces the wheels are on where the car drives.
//!
//! Two questions are asked of a name, and they are not the same one:
//!
//! - the lane of the stage, the surface the profile and the width of the carriageway are measured
//!   on: a road, and the loose carriageway of a gravel or dirt stage;
//! - the surface the wheels stand on under the AI line, which is also the paving of a square, a
//!   sidewalk or a car park the car is allowed to drive over.

/// Keys of the AC physics surfaces a car drives on: tarmac, and the loose ones a gravel or dirt
/// stage is built from.
const DRIVABLE_KEYS: [&str; 4] = ["ROAD", "DIRT", "GRAVEL", "SAND"];

/// Key of paving: a town square, a car park, a sidewalk. The car drives on it, but it is not a
/// lane of the carriageway.
const PAVING_KEY: &str = "PAVEMENT";

/// Tokens of a loose surface's name that place it off the carriageway: the ground past the road,
/// which carries the same key so the wheels that leave the lane spin on gravel or dirt.
const NON_CARRIAGEWAY_TOKENS: [&str; 7] = [
    "tile", "terrain", "shoulder", "verge", "drain", "bed", "slope",
];

/// Returns `true` for a mesh the wheels drive along: a digit prefix and a drivable surface key, and
/// for the loose keys the carriageway itself rather than the ground beyond it.
///
/// A gravel stage has no `1ROAD_` mesh left under its wheels — the carriageway is `1DIRT_` or
/// `1GRAVEL_` — and the same keys name the gravel bed of a dry channel and the shoulder that runs
/// beside the lane. Measuring the profile of the road means measuring the lane, so the loose keys
/// count only where the name does not say it is one of those bands.
pub fn is_drivable_mesh_name(name: &str) -> bool {
    let Some(key) = surface_key(name) else {
        return false;
    };
    if key == "ROAD" {
        return true;
    }
    DRIVABLE_KEYS.contains(&key) && !names_a_band(name, key)
}

/// Returns `true` for a mesh that is a surface under the wheels even when it is not the lane: the
/// carriageway of the stage, and the paving of a square or a car park the line runs over.
///
/// A town square, the apron of a building or the sidewalk of a street is drawn with the `PAVEMENT`
/// key, and the car drives on it wherever the line crosses it. Asking only for the lane would call
/// that stretch a hole in the road, which is what the audit and the overlay guard must not do. The
/// bands of the ground keep the same key on a loose surface and stay out, as they do for the lane.
pub fn is_wheel_surface_name(name: &str) -> bool {
    if is_drivable_mesh_name(name) {
        return true;
    }
    surface_key(name) == Some(PAVING_KEY) && !names_a_band(name, PAVING_KEY)
}

/// Returns `true` for an AC physics road surface name: one or more digits followed by the `ROAD`
/// surface key, which is what makes the game treat the mesh as drivable tarmac.
///
/// The key is the token up to the first underscore, exactly as AC splits the name, so a mesh
/// called `1ROADX` is not a road while `1ROAD` and `1ROAD_main_t3` are.
pub fn is_road_mesh_name(name: &str) -> bool {
    surface_key(name) == Some("ROAD")
}

/// Whether the tokens after the surface key place a loose or paved surface off the carriageway
/// (`1GRAVEL_shoulder_l_3`, `1PAVEMENT_tile_0_0`).
fn names_a_band(name: &str, key: &str) -> bool {
    let rest = name
        .trim_start_matches(|c: char| c.is_ascii_digit())
        .trim_start_matches(key)
        .trim_start_matches('_');
    rest.split('_')
        .any(|token| NON_CARRIAGEWAY_TOKENS.contains(&token))
}

/// The surface key of a physics mesh name: the token after the leading digits, up to the first
/// underscore. `None` when the name has no digit prefix, which no physics surface has.
pub fn surface_key(name: &str) -> Option<&str> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    Some(rest.split('_').next().unwrap_or(""))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The lane of a stage is the tarmac, or the loose carriageway of an unpaved one. The ground
    /// past it carries the same key and is not the lane.
    #[test]
    fn the_lane_is_the_carriageway_and_not_the_ground_past_it() {
        for name in [
            "1ROAD_main_t0",
            "1ROAD_core_asphalt_t1_-4_3",
            "12ROAD_junction",
            "1ROAD",
            "1DIRT_core_dirt_-1_2",
            "1GRAVEL_main_2",
            "1SAND_core_sand_0_0",
        ] {
            assert!(is_drivable_mesh_name(name), "{name} is driven along");
        }
        for name in [
            "1DIRT_tile_-1_-1",
            "1GRAVEL_tile_0_1",
            "1GRAVEL_core_shoulder_-4_1",
            "1DIRT_terrain_r0c0",
            "1DIRT_shoulder_c-1_-5",
            "1GRAVEL_drain_2_3",
            "1DIRT_slope",
            "1GRASS_tile_0_0",
            "1PAVEMENT_core_sidewalk_0_0",
            "1KERB_core_0_0",
            "markings_main",
            "DIRT_main",
            "1ROADX",
            "1ROADX_main",
            "ROAD_main",
        ] {
            assert!(!is_drivable_mesh_name(name), "{name} is not the lane");
        }
    }

    /// The paving of a square is under the wheels without being a lane: the audit and the overlay
    /// guard have to see it, and the bands of the ground still do not count.
    #[test]
    fn paving_is_under_the_wheels_without_being_a_lane() {
        for name in [
            "1PAVEMENT_core_sidewalk_0_0",
            "1PAVEMENT_decor_paving_3_-2",
            "1PAVEMENT_bldg_42_apron",
            "1ROAD_core_asphalt_0_0",
        ] {
            assert!(is_wheel_surface_name(name), "{name} carries the wheels");
        }
        for name in [
            "1PAVEMENT_tile_0_0",
            "1PAVEMENT_shoulder_l_0_0",
            "1PAVEMENT_verge_0_0",
            "1GRASS_tile_0_0",
            "1KERB_core_0_0",
            "PAVEMENT_core_0_0",
        ] {
            assert!(!is_wheel_surface_name(name), "{name} is not under the wheels");
        }
        // Every lane is a wheel surface as well.
        for name in ["1ROAD_main", "1GRAVEL_core_gravel_1_1", "1DIRT_main"] {
            assert!(is_wheel_surface_name(name), "{name}");
        }
    }
}
