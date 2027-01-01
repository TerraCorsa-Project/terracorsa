// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! What the ground over a paved edge is: the cutting a road in a hillside is meant to have, a
//! hillside a wall or a house holds back, or a defect of the mesh.
//!
//! The checker of `terracorsa audit --ground` is fed synthetic scenes: a pavement with a clean
//! cut beside it, the same pavement with a step over it, the same step behind a wall and behind
//! the roof of a house.

use terracorsa_pipeline::ground::{DropClass, GroundChecker, GroundReport, HumpClass};

/// A pavement running north along `x = 2`, level with the ground under it.
fn pavement() -> (String, Vec<[f32; 3]>, Vec<u32>) {
    (
        "1PAVEMENT_core_sidewalk_0_0".to_string(),
        vec![
            [0.0, 5.0, 0.0],
            [2.0, 5.0, 0.0],
            [2.0, 5.0, 10.0],
            [0.0, 5.0, 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

/// The ground east of the pavement, from `x = 2` to `x = 14`, at the height `height(x)`.
fn ground_with(name: &str, height: impl Fn(f32) -> f32) -> (String, Vec<[f32; 3]>, Vec<u32>) {
    let columns = [2.0_f32, 3.0, 3.5, 4.0, 6.0, 9.0, 14.0];
    let mut positions = Vec::new();
    for &x in &columns {
        positions.push([x, height(x), 0.0]);
        positions.push([x, height(x), 10.0]);
    }
    let mut indices = Vec::new();
    for i in 0..columns.len() as u32 - 1 {
        let a = 2 * i;
        // The quad of this column and the next: `a` and `a + 1` at this one, `a + 2` and
        // `a + 3` at the next.
        indices.extend_from_slice(&[a, a + 1, a + 3, a, a + 3, a + 2]);
    }
    (name.to_string(), positions, indices)
}

/// A vertical face at `x`, `from` to `to` in height, along z: a wall.
fn wall_at(x: f32, from: f32, to: f32) -> (String, Vec<[f32; 3]>, Vec<u32>) {
    (
        "1WALL_core_step_0_0".to_string(),
        vec![
            [x, from, 0.0],
            [x, to, 0.0],
            [x, to, 10.0],
            [x, from, 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

/// A flat roof over `x` from `from` to `to`, at `y`: a house.
fn roof_over(from: f32, to: f32, y: f32) -> (String, Vec<[f32; 3]>, Vec<u32>) {
    (
        "roof_bldg_1".to_string(),
        vec![
            [from, y, 0.0],
            [to, y, 0.0],
            [to, y, 10.0],
            [from, y, 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

/// A paved band at `y` from `from` to `to` in x, along z: a second level of road.
fn paved_at(name: &str, from: f32, to: f32, y: f32) -> (String, Vec<[f32; 3]>, Vec<u32>) {
    (
        name.to_string(),
        vec![
            [from, y, 0.0],
            [to, y, 0.0],
            [to, y, 10.0],
            [from, y, 10.0],
        ],
        vec![0, 1, 2, 0, 2, 3],
    )
}

fn check(meshes: &[(String, Vec<[f32; 3]>, Vec<u32>)]) -> GroundReport {
    let mut checker = GroundChecker::default();
    for (name, positions, indices) in meshes {
        checker.add_mesh(name, positions, indices);
    }
    checker.finish()
}

#[test]
fn a_clean_cut_beside_a_pavement_is_not_a_defect() {
    // The ground holds the height of the pavement's edge over the first metre and climbs from
    // there at 1:1: the cutting a street in a hillside is built with.
    let cut = ground_with("1GRASS_tile_0_0", |x| 5.0 + (x - 3.0).max(0.0));
    let report = check(&[pavement(), cut]);
    assert!(report.hump_samples > 0, "the cutting rises over the edge");
    assert_eq!(
        report.defect_samples, 0,
        "a cut at 1:1 is no defect: {:#?}",
        report.worst
    );
    assert!(report.cutting_samples > 0, "the rise is the cutting");
    assert_eq!(
        report.cutting_samples
            + report.held_samples
            + report.terrace_samples
            + report.defect_samples,
        report.hump_samples,
        "every hump falls in exactly one class"
    );
    assert_eq!(report.worst[0].class, HumpClass::Cutting);
}

#[test]
fn a_hump_over_a_pavement_is_a_defect() {
    // Ground level with the pavement and a metre over it: a bank of earth lying on the stones.
    let hump = ground_with("1GRASS_tile_0_0", |_| 6.0);
    let report = check(&[pavement(), hump]);
    assert!(report.defect_samples > 0, "the hump is a defect");
    assert_eq!(report.cutting_samples, 0, "nothing here looks like a cut");
    assert!(
        report.defect_rise_at_edge > 0.5,
        "the ground stands {:.2} m over the edge",
        report.defect_rise_at_edge
    );
    assert_eq!(report.worst[0].class, HumpClass::Defect);
    assert_eq!(report.worst_defects[0].class, HumpClass::Defect);
    assert_eq!(
        report.worst_defects[0].ground_meshes,
        vec!["1GRASS_tile_0_0".to_string()]
    );
    assert_eq!(report.defects_by_family.len(), 1);
    assert_eq!(report.defects_by_family[0].family, "1PAVEMENT_core_sidewalk");
    assert!(report.defects_by_family[0].length_m > 0.0);
}

#[test]
fn a_step_over_a_pavement_is_a_defect_but_a_wall_holding_it_is_not() {
    // A flat verge and then two metres of ground in half a metre: a step, which a mesh only has
    // where the terrain was never lowered.
    let step = ground_with("1GRASS_tile_0_0", |x| if x >= 3.5 { 7.0 } else { 5.0 });
    let report = check(&[pavement(), step.clone()]);
    assert!(report.defect_samples > 0, "the step is a defect");
    assert_eq!(report.worst[0].class, HumpClass::Defect);

    // The same step with a wall standing in front of it: the ground over the edge is high on
    // purpose and the wall holds it.
    let report = check(&[pavement(), step, wall_at(3.5, 5.0, 7.0)]);
    assert_eq!(
        report.defect_samples, 0,
        "the wall holds the step: {:#?}",
        report.worst
    );
    assert!(report.held_samples > 0, "the rise is held by the wall");
    assert_eq!(report.worst[0].class, HumpClass::Held);
}

#[test]
fn the_hill_a_house_stands_on_is_held_by_the_house() {
    // Ground two metres over the pavement, with the roof of a house over it: the yard behind a
    // façade climbs, and no mesh is at fault for it.
    let hill = ground_with("1GRASS_tile_0_0", |x| if x >= 3.5 { 7.0 } else { 5.0 });
    let report = check(&[pavement(), hill, roof_over(3.0, 9.0, 7.0)]);
    assert_eq!(
        report.defect_samples, 0,
        "the house holds the hill: {:#?}",
        report.worst
    );
    assert!(report.held_samples > 0);
}

#[test]
fn the_relief_skin_of_a_rock_face_is_not_ground() {
    // The core draws a bare stone face twice: the ground the car drives on, and a skin of the
    // same face pushed a few centimetres off it so the strata can be moulded into it. The skin
    // is decoration without a collision surface, and it stands out of the face towards the road:
    // measured as ground it is a hump of half a metre hanging over the verge of every cutting.
    let face = ground_with("1GRASS_tile_0_0", |x| 5.0 + (x - 3.0).max(0.0));
    let skin = ground_with("ROCK_skin_0_0", |x| 5.45 + (x - 2.9).max(0.0));
    let report = check(&[pavement(), face, skin]);
    assert!(
        report.hump_samples > 0,
        "the face climbs over the edge of the pavement"
    );
    assert_eq!(
        report.defect_samples, 0,
        "the skin of the face is drawn over the verge, not ground: {:#?}",
        report.worst_defects
    );
    assert_eq!(report.worst[0].class, HumpClass::Cutting);
    assert_eq!(
        report.worst[0].ground_meshes,
        vec!["1GRASS_tile_0_0".to_string()],
        "the ground over the edge is the face itself"
    );
}

#[test]
fn the_bank_up_to_a_second_level_of_road_is_not_a_defect() {
    // A switchback: two paved surfaces three and a half metres apart in height, and the ground
    // between them climbing from the lower edge to the upper one at 1:1. The bank is steeper than
    // the margin a cut is allowed and nothing built holds it, but no mesh is at fault for it: the
    // level it climbs to is right there.
    let upper = paved_at("1PAVEMENT_core_sidewalk_1_0", 6.0, 9.0, 8.5);
    let bank = ground_with("1GRASS_tile_0_0", |x| (5.0 + (x - 2.0)).min(8.5));
    let report = check(&[pavement(), upper.clone(), bank]);
    assert!(report.hump_samples > 0, "the bank rises over the edge");
    assert_eq!(
        report.defect_samples, 0,
        "the bank up to the level above is no defect: {:#?}",
        report.worst_defects
    );
    assert!(
        report.terrace_samples > 0,
        "the bank is not reported as its own kind of rise"
    );
    assert_eq!(report.worst[0].class, HumpClass::Terrace);
    assert_eq!(report.worst[0].class.label(), "terrace");
    assert_eq!(
        report.cutting_samples
            + report.held_samples
            + report.terrace_samples
            + report.defect_samples,
        report.hump_samples,
        "every hump falls in exactly one class"
    );

    // The same level of road above a hump that stands over the edge is still a defect: a step is
    // no bank, however high the road behind it runs.
    let step = ground_with("1GRASS_tile_0_0", |x| if x >= 2.5 { 8.0 } else { 5.0 });
    let report = check(&[pavement(), upper, step]);
    assert!(
        report.defect_samples > 0,
        "a step under a level of road is no bank: {:#?}",
        report.worst
    );
    assert_eq!(report.terrace_samples, 0);
}

#[test]
fn the_report_does_not_depend_on_the_order_the_meshes_arrive_in() {
    let cut = ground_with("1GRASS_tile_0_0", |x| 5.0 + (x - 3.0).max(0.0));
    let step = ground_with("1GRASS_tile_9_0", |x| if x >= 3.5 { 7.0 } else { 5.0 });
    let wall = wall_at(3.5, 5.0, 7.0);
    let forward = check(&[pavement(), cut.clone(), step.clone(), wall.clone()]);
    let backward = check(&[wall, step, cut, pavement()]);
    assert_eq!(forward.hump_samples, backward.hump_samples);
    assert_eq!(forward.defect_samples, backward.defect_samples);
    assert_eq!(forward.held_samples, backward.held_samples);
    assert_eq!(forward.cutting_length_m, backward.cutting_length_m);
    assert_eq!(forward.worst.len(), backward.worst.len());
    for (left, right) in forward.worst.iter().zip(backward.worst.iter()) {
        assert_eq!(left.class, right.class);
        assert!((left.rise_m - right.rise_m).abs() < 1e-4);
    }
}

/// The ground under an edge is read the other way round from the ground over it: a vertex pulled
/// below the paving leaves a pit the wheels drop into, and neither the ditch of a verge nor the
/// embankment of a fill is that.
#[test]
fn a_hole_under_a_pavement_is_a_defect_but_a_ditch_and_a_bank_are_not() {
    // Ground a metre under the pavement from its very edge: a hole beside the stones.
    let hole = ground_with("1GRASS_tile_0_0", |_| 4.0);
    let report = check(&[pavement(), hole]);
    assert!(
        report.drop_defect_samples > 0,
        "the hole under the edge is a defect: {:#?}",
        report.worst_drops
    );
    assert!(
        report.drop_at_edge > 0.9,
        "the ground stands {:.2} m under the edge",
        report.drop_at_edge
    );
    assert_eq!(report.worst_drops[0].class, DropClass::Defect);
    assert_eq!(report.drops_by_family.len(), 1);
    assert_eq!(report.drops_by_family[0].family, "1PAVEMENT_core_sidewalk");
    assert_eq!(
        report.ditch_samples + report.bank_samples + report.drop_defect_samples,
        report.drop_samples,
        "every drop falls in exactly one class"
    );
    assert_eq!(report.hump_samples, 0, "nothing rises over the paving here");

    // The ditch of the verge: it dips under the edge and its far lip comes back to it.
    let ditch = ground_with("1GRASS_tile_0_0", |x| {
        let u = x - 2.0;
        let depth = if u <= 0.35 {
            0.0
        } else if u <= 1.05 {
            -0.5 * ((u - 0.35) / 0.7)
        } else if u <= 1.75 {
            -0.5 * (1.0 - (u - 1.05) / 0.7)
        } else {
            0.0
        };
        5.0 + depth
    });
    let report = check(&[pavement(), ditch]);
    assert!(
        report.ditch_samples > 0,
        "the ditch is read as one: {:#?}",
        report.worst_drops
    );
    assert_eq!(
        report.drop_defect_samples, 0,
        "a ditch is no hole: {:#?}",
        report.worst_drops
    );

    // The embankment of a fill: the ground leaves the edge and falls away at the fill slope.
    let bank = ground_with("1GRASS_tile_0_0", |x| 5.0 - 0.5 * (x - 2.0).max(0.0));
    let report = check(&[pavement(), bank]);
    assert_eq!(
        report.drop_defect_samples, 0,
        "a bank at the fill slope is no hole: {:#?}",
        report.worst_drops
    );
    assert!(report.bank_samples > 0, "the bank is read as one");
}

/// A barrier holds the drop it stands over, not a hole on the near side of it: a wall three
/// metres out from the edge leaves the hole between the paving and the wall open, and only a
/// barrier between the edge and the bottom of the hole makes it a drop the road is held on.
#[test]
fn a_wall_past_the_hole_does_not_hold_it() {
    // Ground a metre under the pavement from its very edge.
    let hole = || ground_with("1GRASS_tile_0_0", |_| 4.0);
    let report = check(&[pavement(), hole(), wall_at(5.0, 4.0, 6.0)]);
    assert!(report.drop_samples > 0);
    assert_eq!(
        report.held_drop_samples, 0,
        "a wall past the hole holds it: {:#?}",
        report.worst_drops
    );
    assert_eq!(report.drop_defect_samples, report.drop_samples);

    // A guardrail at the edge of the paving holds the same drop.
    let report = check(&[pavement(), hole(), wall_at(2.3, 4.0, 6.0)]);
    assert!(report.drop_samples > 0);
    assert_eq!(report.held_drop_samples, report.drop_samples);
    assert_eq!(report.worst_drops[0].class, DropClass::Held);
}
