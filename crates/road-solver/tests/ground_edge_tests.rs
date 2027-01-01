// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The ground a core tile leaves beside its paving, measured with the checker of
//! `terracorsa audit --ground`.
//!
//! A street with pavements on a steep hillside, a dirt track in a gully and a junction on a
//! platform all have the same rule: the ground comes off the edge of the paving and climbs away
//! at the cut slope, never over the stones. Everything here is synthetic: a straight way, a
//! ground given by a closure, neutral coordinates.

use terracorsa_pipeline::ground::{GroundChecker, GroundReport};
use terracorsa_road_solver::surface::heights::HeightConfig;
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::{core_tile, CoreTile};
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay};
use terracorsa_road_solver::{HighwayKind, TerrainSampler};

/// Height of the paving of the ways of these tests, in metres.
const ROAD_Y: f64 = 5.0;

/// A straight way along x at `z = 20`, with the bands given.
fn way(
    kind: HighwayKind,
    material: terracorsa_road_solver::MeshMaterial,
    width_m: f64,
    sidewalk_m: f64,
    shoulder_m: f64,
) -> PlanWay {
    // A point every four metres, as the dense profile of a solved way comes out of the pipeline.
    let points: Vec<[f64; 2]> = (-30..=130).step_by(4).map(|x| [x as f64, 20.0]).collect();
    PlanWay {
        heights: vec![ROAD_Y; points.len()],
        points,
        footpath: false,
        kind,
        oneway: false,
        bridge: false,
        material,
        on_route: false,
        carriageway_m: width_m,
        shoulder_m,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [sidewalk_m, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// One tile of the scene of `ways`, over `ground`.
fn tile(ways: &[PlanWay], ground: &dyn TerrainSampler) -> CoreTile {
    let plan = build_plan(ways, &PlanConfig::default());
    core_tile(
        &plan,
        ways,
        ground,
        (0, 0),
        50.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
    )
}

/// The checker of `audit --ground` over the meshes of a tile.
fn check(tile: &CoreTile) -> GroundReport {
    let mut checker = GroundChecker::default();
    for mesh in &tile.meshes {
        let positions: Vec<[f32; 3]> = mesh.vertices.iter().map(|v| v.pos).collect();
        checker.add_mesh(&mesh.name, &positions, &mesh.indices);
    }
    checker.finish()
}

#[test]
fn a_street_with_pavements_on_a_steep_hill_leaves_no_ground_over_the_kerb() {
    // Two metres of ground per metre, climbing away from the uphill pavement: the worst a street
    // in a village is built on.
    let street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        2.0,
        1.0,
    );
    let hill = |_x: f64, z: f64| ROAD_Y + 2.0 * (14.0 - z).max(0.0);
    let tile = tile(&[street], &hill);
    let report = check(&tile);
    println!(
        "street on 2:1 · {} samples · rise at edge {:.2} · cutting {} held {} defect {}",
        report.edge_samples,
        report.rise_at_edge,
        report.cutting_samples,
        report.held_samples,
        report.defect_samples
    );
    assert!(report.edge_samples > 100, "the pavement is walked whole");
    assert!(
        report.rise_at_edge <= 0.05,
        "the ground stands {:.2} m over the edge of the pavement",
        report.rise_at_edge
    );
    assert_eq!(
        report.defect_samples, 0,
        "no ground hangs over the kerb: {:#?}",
        report.worst_defects
    );
}

/// A street without a pavement on a fill three metres and a half deep: the ground under its edge is
/// the level verge and then the face of the embankment, and never the raw ground it stands on. The
/// first metre is what `audit --ground` reads as a hole when something lifts it and then stops.
///
/// This is the fence for the other side of the same hold: beside a pavement a fill is carried out to
/// the reach of the cut by `ground_floor_beside`, and beside a street with no pavement it is the
/// verge band that carries it — up to the width the verge was adapted to and no further. A ground
/// that falls to the hill inside the first metre is a hole the wheels drop into, and none of these
/// three scenes may have one.
#[test]
fn a_street_on_a_fill_without_a_pavement_holds_its_first_metre() {
    let edge = 20.0 + (5.5 * 0.5 + 0.85);
    // The street alone, a crossing four metres away, and two ways meeting end to end without
    // chaining: the three ways a fill can find itself unheld at the mouth of a junction.
    for (label, crossing, unchained) in [
        ("sola", false, false),
        ("con un cruce a cuatro metros", true, false),
        ("con un nodo que no encadena", false, true),
    ] {
        let mut street = way(
            HighwayKind::Residential,
            terracorsa_road_solver::MeshMaterial::Asphalt,
            5.5,
            0.0,
            0.85,
        );
        let mut others: Vec<PlanWay> = Vec::new();
        if unchained {
            street.points = (-30..=25).step_by(4).map(|x| [x as f64, 20.0]).collect();
            street.heights = vec![ROAD_Y; street.points.len()];
            let mut next = way(
                HighwayKind::Residential,
                terracorsa_road_solver::MeshMaterial::Asphalt,
                6.0,
                0.0,
                0.85,
            );
            next.points = (25..=130).step_by(4).map(|x| [x as f64, 20.0]).collect();
            next.heights = vec![ROAD_Y; next.points.len()];
            others.push(next);
        }
        if crossing {
            let mut branch = way(
                HighwayKind::Residential,
                terracorsa_road_solver::MeshMaterial::Asphalt,
                5.5,
                0.0,
                0.85,
            );
            branch.points = (0..=14).map(|k| [25.0, -14.0 + 4.0 * k as f64]).collect();
            branch.heights = vec![ROAD_Y; branch.points.len()];
            others.push(branch);
        }
        let mut ways = vec![street];
        ways.extend(others);
        // The street stands three metres and a half over the ground it crosses.
        let fill = |_x: f64, _z: f64| ROAD_Y - 3.6;
        let tile = tile_adapted(&mut ways, &fill);
        let report = check(&tile);
        println!(
            "calzada sobre terraplen · {label} · drop defect {} ({:.1} m, max {:.2}) · rise defect {}",
            report.drop_defect_samples, report.drop_defect_length_m, report.drop_at_edge, report.defect_samples
        );
        let paved_edge = ROAD_Y - terracorsa_road_solver::cross_section::CROWN_SLOPE * 5.5 * 0.5;
        for out in [0.25, 0.5, 0.75, 1.0] {
            let y = height_at(&tile, 27.0, edge + out).expect("the ground beside the street is meshed");
            assert!(
                paved_edge - y <= 0.4,
                "{label}: {out:.2} m out the ground is {:.2} m under the edge of the shoulder",
                paved_edge - y
            );
        }
        assert_eq!(
            report.drop_defect_samples, 0,
            "{label}: the fill leaves a hole beside the street: {:#?}",
            report.worst_drops
        );
    }
}

/// A street whose pavement stands at the foot of a bank three metres of ground per metre high,
/// with the verge the plan carries and with the verge widened to meet the ground: what the section
/// climbs out of the kerb at is its own cut slope, and the bank is joined past the reach of it,
/// not thrown across whatever width of verge the plan happens to draw.
#[test]
fn a_street_at_the_foot_of_a_bank_does_not_turn_its_verge_into_a_cliff() {
    // The street runs along x at z = 30, so the bank climbing towards -z stays inside the tile.
    let mut street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        2.0,
        1.0,
    );
    street.points = street.points.iter().map(|p| [p[0], 30.0]).collect();
    let border = 30.0 - (6.0 * 0.5 + 1.0 + 2.0);
    let hill = move |_x: f64, z: f64| ROAD_Y + 3.0 * (border - z).max(0.0);
    for adapted in [false, true] {
        let mut ways = [street.clone()];
        let tile = if adapted {
            tile_adapted(&mut ways, &hill)
        } else {
            tile(&ways, &hill)
        };
        let report = check(&tile);
        println!(
            "street at the foot of a 3:1 bank · adapted {adapted} · verge {:.1} m · rise at edge {:.2} · cutting {} defect {} ({:.1} m)",
            ways[0].verge_at(20),
            report.rise_at_edge,
            report.cutting_samples,
            report.defect_samples,
            report.defect_length_m
        );
        // The ground comes off the edge of the pavement flush and climbs at the cut slope from
        // there: at half a metre and at two it is the section's talud, not the bank.
        let edge = ROAD_Y + terracorsa_road_solver::surface::heights::KERB_M;
        for out in [0.5, 1.0, 2.0] {
            let y = height_at(&tile, 25.0, border - out).expect("the ground behind the pavement");
            let allowed = if out <= 1.0 { 0.4 } else { 0.4 + 1.1 * (out - 1.0) };
            assert!(
                y - edge <= allowed,
                "adapted {adapted}: {out:.1} m behind the pavement the ground stands {:.2} m over its edge",
                y - edge
            );
        }
        // And the bank past the reach of the cut is still the bank.
        let up = height_at(&tile, 25.0, border - 20.0).expect("the bank is meshed");
        assert!(
            up > ROAD_Y + 30.0,
            "adapted {adapted}: the bank is flattened to {:.1} m at twenty metres out",
            up - ROAD_Y
        );
        assert_eq!(
            report.defect_samples, 0,
            "adapted {adapted}: the bank stands over the kerb: {:#?}",
            report.worst_defects
        );
    }
}

/// A street with a pavement on each side, cut into a hillside that crosses it: a level bench a
/// metre behind each pavement, the hill climbing from the bench on one side and falling away on
/// the other, both at 1,5 m per metre — steeper than the cut slope and than the fill slope.
///
/// The verge of the section stops where its talud meets the ground it samples, and behind a
/// pavement that is the bench: three metres or so, well inside the six the audit walks. The hold of
/// the ground carries on past it to the hill — the same reach an open road takes — and this is the
/// scene that pins what that must not do: the bench is flat ground at the street's own height, the
/// yard behind a kerb, and it has to stay where it is. Only ground over the cut plane is taken
/// back, and only ground under the fill plane is carried up.
#[test]
fn a_street_with_pavements_holds_the_ground_past_the_bench_behind_them() {
    // The outer border of either pavement: half the carriageway, the shoulder and the pavement.
    let edge = 6.0 * 0.5 + 1.0 + 2.0;
    let bench = 1.0;
    let hill = move |_x: f64, z: f64| {
        let off = 20.0 - z;
        let behind = off.abs() - (edge + bench);
        if behind <= 0.0 {
            ROAD_Y
        } else if off > 0.0 {
            ROAD_Y + 1.5 * behind
        } else {
            ROAD_Y - 1.5 * behind
        }
    };
    let mut street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        2.0,
        1.0,
    );
    street.sidewalk_m = [2.0, 2.0];
    let mut ways = [street];
    let tile = tile_adapted(&mut ways, &hill);

    // The verge the section gives the street: the talud meets the bench a few metres out.
    let verge = ways[0].verge_at(20);
    println!("street across a hillside · verge {verge:.1} m");

    let report = check(&tile);
    println!(
        "street across a hillside · {} pavement samples · rise at edge {:.2} · drop at edge {:.2} · defect {} ({:.1} m) · drop defect {} ({:.1} m)",
        report.sidewalk_samples,
        report.rise_at_edge,
        report.drop_at_edge,
        report.defect_samples,
        report.defect_length_m,
        report.drop_defect_samples,
        report.drop_defect_length_m
    );
    assert!(report.sidewalk_samples > 100, "both pavements are walked");

    // The ground the audit walks leaves the edge of the paving flush: no rise over the kerb and no
    // hole under it, on the side that climbs and on the side that falls away.
    for out in [0.5, 1.0] {
        for side in [-1.0_f64, 1.0] {
            let z = 20.0 - side * (edge + out);
            let y = height_at(&tile, 25.0, z).expect("the ground beside the pavement is meshed");
            assert!(
                (y - ROAD_Y).abs() <= 0.35,
                "{out:.1} m behind the pavement on the side {side:+.0}: {y:.2} m, not the edge of the street at {ROAD_Y:.2}"
            );
        }
    }
    assert_eq!(
        report.defect_samples, 0,
        "the ground hangs over the pavement: {:#?}",
        report.worst_defects
    );
    assert_eq!(
        report.drop_defect_samples, 0,
        "the ground falls away under the pavement: {:#?}",
        report.worst_drops
    );

    // And the hillside behind the bench is still a hillside: what the hold takes back is the face
    // of a cut and the face of a fill, not the whole slope flattened.
    let up = height_at(&tile, 25.0, 20.0 - (edge + 10.0)).expect("the hill above is meshed");
    assert!(
        up > ROAD_Y + 4.0,
        "the hill above the street is flattened to {:.2} m",
        up - ROAD_Y
    );
    let down = height_at(&tile, 25.0, 20.0 + (edge + 10.0)).expect("the hill below is meshed");
    assert!(
        down < ROAD_Y - 4.0,
        "the hill below the street is filled up to {:.2} m",
        down - ROAD_Y
    );
}

/// One tile of the scene of `ways` whose pavements are run out to the walls of `houses`, the way a
/// village street's are: the plan paves to the façade, so the border the audit walks as the edge of
/// the pavement is metres outside the band of the way.
fn tile_to_facades(
    ways: &mut [PlanWay],
    houses: &[Vec<[f64; 2]>],
    ground: &dyn TerrainSampler,
) -> CoreTile {
    terracorsa_road_solver::surface::heights::adapt_verges(
        ways,
        ground,
        &terracorsa_road_solver::VergeConfig::default(),
    );
    let mut plan = build_plan(ways, &PlanConfig::default());
    terracorsa_road_solver::surface::plan::extend_sidewalks_to_facades(&mut plan, ways, houses);
    core_tile(
        &plan,
        ways,
        ground,
        (0, 0),
        64.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
    )
}

/// A narrow village street whose half-metre pavements are run out to the walls of the houses that
/// stand four metres behind them, on a hillside that climbs behind those houses on one side and
/// falls away on the other at two metres per metre.
///
/// The plan paves to the façade, so the border the audit walks as the edge of the pavement is four
/// metres outside the band of the way, and the ground beside it is four metres further from the
/// carriageway than the band says — past the reach over which the blended surface of the road is
/// known at all. Read from the band, the hold of the ground stopped before the paving did, and the
/// raw hillside came back over the kerb and under it: the shape of the worst defects of the
/// reference stages, all of them behind the pavement of a street.
#[test]
fn a_pavement_run_to_the_facades_holds_the_ground_behind_it() {
    let mut street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        4.6,
        0.5,
        0.4,
    );
    street.sidewalk_m = [0.5, 0.5];
    // The border of the pavement as the band of the way draws it, and the wall of the houses four
    // metres behind it: the reach of a façade.
    let pavement = 4.6 * 0.5 + 0.4 + 0.5;
    let wall = pavement + 4.0;
    let hill = move |_x: f64, z: f64| {
        let behind = z - 20.0;
        let yard = wall + 1.0;
        if behind.abs() <= yard {
            ROAD_Y
        } else if behind < 0.0 {
            ROAD_Y + 2.0 * (-behind - yard)
        } else {
            ROAD_Y - 2.0 * (behind - yard)
        }
    };
    let houses = [
        vec![
            [-30.0, 20.0 - wall],
            [130.0, 20.0 - wall],
            [130.0, 20.0 - wall - 8.0],
            [-30.0, 20.0 - wall - 8.0],
        ],
        vec![
            [130.0, 20.0 + wall],
            [-30.0, 20.0 + wall],
            [-30.0, 20.0 + wall + 8.0],
            [130.0, 20.0 + wall + 8.0],
        ],
    ];
    let mut ways = [street];
    let tile = tile_to_facades(&mut ways, &houses, &hill);
    let report = check(&tile);
    println!(
        "pavement to the facades · {} samples · rise at edge {:.2} · drop at edge {:.2} · defect {} ({:.1} m) · drop defect {} ({:.1} m)",
        report.sidewalk_samples,
        report.rise_at_edge,
        report.drop_at_edge,
        report.defect_samples,
        report.defect_length_m,
        report.drop_defect_samples,
        report.drop_defect_length_m
    );
    assert!(report.sidewalk_samples > 100, "the pavements are walked");
    // The ground the audit walks leaves the edge of the paving flush on both sides, out to the
    // three metres over which a rise is a hump and the first metre over which a dip is a hole.
    // Held from the band of the way instead, this flank was 64 m of defect on either side of the
    // street: the whole pavement had the raw hillside over it and the valley under it.
    for out in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0] {
        for side in [-1.0_f64, 1.0] {
            let z = 20.0 - side * (wall + out);
            let y = height_at(&tile, 30.0, z).expect("the ground behind the pavement is meshed");
            let allowed = if out <= 1.0 { 0.4 } else { 0.4 + 1.1 * (out - 1.0) };
            let drop = if out <= 1.0 { 0.4 } else { f64::INFINITY };
            // The edge of the pavement stands a kerb over the street's own plane.
            let edge = ROAD_Y + terracorsa_road_solver::surface::heights::KERB_M;
            assert!(
                y - edge <= allowed,
                "{out:.1} m behind the pavement on the side {side:+.0}: the ground stands {:.2} m over its edge",
                y - edge
            );
            assert!(
                edge - y <= drop,
                "{out:.1} m behind the pavement on the side {side:+.0}: the ground is {:.2} m under its edge",
                edge - y
            );
        }
    }
    // What is left is the rows the tile itself cuts and the split vertices of the drawn border.
    assert!(
        report.defect_length_m <= 2.0,
        "the hillside hangs over the pavement: {:#?}",
        report.worst_defects
    );
    assert!(
        report.drop_defect_length_m <= 1.0,
        "the ground falls away under the pavement: {:#?}",
        report.worst_drops
    );
}

/// A street on a fill with a pavement on one side only, and houses on the other: the plan runs the
/// paving out to their façades on that side too, because it measures the street and not the side.
///
/// Nothing of the section is left behind that paving, and the side has no pavement of its own, so
/// nothing held the ground there: on a fill it was the raw ground under a paved strip, the hole a
/// wheel drops into at the edge of a village. The one hold the ground had was the fill face of a
/// street metres away taking that paving for its own, which put it as far over the strip as the
/// other street stood over this one.
#[test]
fn the_paving_run_to_the_houses_on_the_side_without_a_pavement_holds_its_fill() {
    let mut street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        4.6,
        1.8,
        0.4,
    );
    // The pavement is on the left of the direction of travel (towards -z) only.
    street.sidewalk_m = [1.8, 0.0];
    let band = 4.6 * 0.5 + 0.4;
    // The wall of the houses on the side without a pavement, near enough for the paving the plan
    // runs to them to reach the road: a strip that did not would be left as open ground.
    let wall = band + 3.5;
    let houses = [vec![
        [130.0, 20.0 + wall],
        [-30.0, 20.0 + wall],
        [-30.0, 20.0 + wall + 8.0],
        [130.0, 20.0 + wall + 8.0],
    ]];
    // The street stands three metres and a half over the ground it crosses.
    let fill = |_x: f64, _z: f64| ROAD_Y - 3.6;
    let mut ways = [street];
    let tile = tile_to_facades(&mut ways, &houses, &fill);
    let report = check(&tile);
    println!(
        "paving to the houses without a pavement · {} sidewalk samples · drop at edge {:.2} · drop defect {} ({:.1} m)",
        report.sidewalk_samples, report.drop_at_edge, report.drop_defect_samples, report.drop_defect_length_m
    );
    // Where the paving the plan ran out ends on that side.
    let paved_to = (0..500)
        .map(|k| band + 0.02 * k as f64)
        .filter(|out| {
            tile.meshes.iter().any(|m| {
                m.name.starts_with("1PAVEMENT") && {
                    let pos: Vec<[f64; 2]> =
                        m.vertices.iter().map(|v| [f64::from(v.pos[0]), f64::from(v.pos[2])]).collect();
                    m.indices.chunks(3).any(|t| {
                        let [a, b, c] = [pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]];
                        inside([30.0, 20.0 + out], a, b, c)
                    })
                }
            })
        })
        .last()
        .expect("the plan paves the side without a pavement out towards the houses");
    assert!(paved_to + 0.3 > wall, "the paving reaches the houses: {paved_to:.2} of {wall:.2}");
    assert!(
        report.drop_defect_length_m <= 1.0,
        "the ground falls away under the paving: {:#?}",
        report.worst_drops
    );
}

/// Whether `p` lies in the triangle `a b c` in plan.
fn inside(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], u: [f64; 2], v: [f64; 2]| (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0]);
    let (d1, d2, d3) = (cross(a, b, p), cross(b, c, p), cross(c, a, p));
    let neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(neg && pos)
}

#[test]
fn a_dirt_track_in_a_gully_is_not_buried_by_its_banks() {
    // A track at the foot of a gully whose banks climb 1,5 m per metre: the hillside has to be
    // taken back, or the banks stand on the track.
    let track = way(
        HighwayKind::Track,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.0,
        0.0,
        0.0,
    );
    let gully = |_x: f64, z: f64| ROAD_Y + 1.5 * (z - 22.0).abs().max(0.0);
    let tile = tile(&[track], &gully);
    let report = check(&tile);
    println!(
        "track in a gully · rise at edge {:.2} · cutting {} defect {}",
        report.rise_at_edge, report.cutting_samples, report.defect_samples
    );
    assert!(report.hump_samples > 0, "the banks rise over the track");
    assert!(
        report.rise_at_edge <= 0.05,
        "the bank stands {:.2} m over the edge of the track",
        report.rise_at_edge
    );
    assert_eq!(
        report.defect_samples, 0,
        "the banks are cut back, not hanging over the track: {:#?}",
        report.worst_defects
    );
}

#[test]
fn a_junction_on_a_hill_has_no_ground_over_its_paving() {
    // Two streets meeting at a right angle on the flank of a hill: the mouth of the junction is
    // the place where the rows that hold the ground are cut back, and the ground used to rise
    // there over the paving.
    let main = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        1.0,
    );
    let mut branch = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        1.0,
    );
    branch.points = vec![[14.0, -10.0], [14.0, 20.0], [14.0, 50.0]];
    branch.heights = vec![ROAD_Y; 3];
    // The hill climbs away from the main road at 0,7 m per metre, which is the flank a village
    // street climbs; the branch runs up it.
    let hill = |_x: f64, z: f64| ROAD_Y + 0.7 * (16.0 - z).max(0.0) + 0.004 * (z - 16.0).max(0.0);
    let tile = tile(&[main, branch], &hill);
    let report = check(&tile);
    println!(
        "junction on a hill · rise at edge {:.2} · cutting {} held {} defect {} ({:.1} m)",
        report.rise_at_edge,
        report.cutting_samples,
        report.held_samples,
        report.defect_samples,
        report.defect_length_m
    );
    // The cut the ground comes off is the one built everywhere but the rounded corner of the
    // kerb: there the paving of the junction is drawn wider than the band of either way, so the
    // ground a metre past the border is a little over the cut slope. What the fix does is keep it
    // off the paving itself and out of the band: a metre at the corner, not the eleven of the
    // raw hillside the whole flank had.
    assert!(
        report.cutting_samples > 100,
        "the flank beside the junction is a cutting: {} samples",
        report.cutting_samples
    );
    assert!(
        report.defect_length_m <= 12.0,
        "the ground hangs {:.1} m of edge over the paving of the junction, out of {}",
        report.defect_length_m,
        report.hump_length_m
    );
    assert!(
        report.rise_at_edge <= 1.05,
        "the ground stands {:.2} m over the paving of the junction",
        report.rise_at_edge
    );
}

#[test]
fn the_same_tile_twice_is_the_same_tile() {
    let street = way(
        HighwayKind::Residential,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        2.0,
        1.0,
    );
    let hill = |_x: f64, z: f64| ROAD_Y + 1.5 * (14.0 - z).max(0.0);
    let first = tile(&[street.clone()], &hill);
    let second = tile(&[street], &hill);
    assert_eq!(first.meshes.len(), second.meshes.len());
    for (left, right) in first.meshes.iter().zip(second.meshes.iter()) {
        assert_eq!(left.name, right.name);
        assert_eq!(
            left.vertices.iter().map(|v| v.pos).collect::<Vec<_>>(),
            right.vertices.iter().map(|v| v.pos).collect::<Vec<_>>(),
            "the vertices of {} moved between two runs",
            left.name
        );
    }
    assert_eq!(check(&first), check(&second));
}

#[test]
fn a_road_cut_into_a_hill_that_starts_over_its_edge_holds_it_back() {
    // The hillside stands over the shoulder of a rural road from the first centimetre and climbs
    // at 0,9 m per metre: a cutting of eleven metres that has to be taken out of the hill, not a
    // bank lying on the shoulder.
    let road = way(
        HighwayKind::Tertiary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.5,
        0.0,
        1.0,
    );
    // The outer edge of the shoulder of this way: half the carriageway plus the shoulder.
    let edge_z = 20.0 - (6.5 * 0.5 + 1.0);
    let hill = move |_x: f64, z: f64| ROAD_Y + 0.2 + 0.9 * (edge_z - z).max(0.0);
    let tile = tile(&[road], &hill);
    let report = check(&tile);
    println!(
        "road cut into a hill · rise at edge {:.2} · cutting {} defect {}",
        report.rise_at_edge, report.cutting_samples, report.defect_samples
    );
    assert!(
        report.rise_at_edge <= 0.05,
        "the hill stands {:.2} m over the edge of the shoulder",
        report.rise_at_edge
    );
    assert_eq!(
        report.defect_samples, 0,
        "the cutting is taken out of the hill: {:#?}",
        report.worst_defects
    );
}

/// One tile of the scene of `ways`, with their verges widened where the road leaves the ground, the
/// way the pipeline widens them before it meshes the core.
fn tile_adapted(ways: &mut [PlanWay], ground: &dyn TerrainSampler) -> CoreTile {
    terracorsa_road_solver::surface::heights::adapt_verges(
        ways,
        ground,
        &terracorsa_road_solver::VergeConfig::default(),
    );
    tile(ways, ground)
}

/// Height of the ground of a tile at `(x, z)`: the tile's own surface, interpolated inside its
/// triangle, whether it is paving, verge or open ground.
fn height_at(tile: &CoreTile, x: f64, z: f64) -> Option<f64> {
    let mesh = &tile.mesh;
    let heights = &tile.heights;
    let mut best: Option<f64> = None;
    for tri in &mesh.triangles {
        let a = mesh.vertices[tri[0] as usize];
        let b = mesh.vertices[tri[1] as usize];
        let c = mesh.vertices[tri[2] as usize];
        let d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        if d.abs() < 1e-9 {
            continue;
        }
        let u = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (z - a[1])) / d;
        let v = ((b[0] - a[0]) * (z - a[1]) - (x - a[0]) * (b[1] - a[1])) / d;
        if u < -1e-6 || v < -1e-6 || u + v > 1.0 + 1e-6 {
            continue;
        }
        let y = heights[tri[0] as usize]
            + u * (heights[tri[1] as usize] - heights[tri[0] as usize])
            + v * (heights[tri[2] as usize] - heights[tri[0] as usize]);
        best = Some(best.map_or(y, |current: f64| current.max(y)));
    }
    best
}

/// The heights across the verge of a road over a flat ground, taken from the outer edge of the
/// shoulder outwards at `side`, in 5 cm steps: `(metres out, height)`.
fn verge_profile(tile: &CoreTile, edge_z: f64, side: f64, reach: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut u = 0.0;
    while u <= reach + 1e-9 {
        let z = edge_z + side * u;
        if let Some(y) = height_at(tile, 25.0, z) {
            out.push((u, y));
        }
        u += 0.05;
    }
    out
}

/// A road on an embankment: the ground beside the shoulder is level at the road's own level over
/// the verge that carries the furniture, and then falls at the fill slope to the ground, which goes
/// on from the toe without a step. It used to fall away from the edge of the shoulder from the
/// first centimetre, so the road stood on a wall of grass and a plate or a post beside it hung over
/// the face of the fill.
#[test]
fn an_embankment_falls_from_a_level_verge_to_the_ground() {
    let mut roads = [way(
        HighwayKind::Tertiary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        0.85,
    )];
    let ground_y = ROAD_Y - 1.0;
    let flat = move |_x: f64, _z: f64| ground_y;
    let tile = tile_adapted(&mut roads, &flat);
    let cfg = HeightConfig::default();
    let edge_z = 20.0 + (6.0 * 0.5 + 0.85);
    let shoulder = height_at(&tile, 25.0, edge_z).expect("the shoulder is meshed");
    let profile = verge_profile(&tile, edge_z, 1.0, 8.0);
    assert!(profile.len() > 100, "the profile is walked whole");

    // Level, at the road's own level, over the level verge of the section.
    for (u, y) in &profile {
        if *u <= cfg.fill_berm_m - 0.1 {
            assert!(
                (y - shoulder).abs() < 0.05,
                "the verge {u:.2} m out stands {:.2} m under the edge of the shoulder",
                shoulder - y
            );
        }
    }

    // Then the embankment, at the fill slope, and never a step: no two samples 5 cm apart drop more
    // than the slope allows, and the face never climbs back up.
    let mut toe: Option<(f64, f64)> = None;
    for pair in profile.windows(2) {
        let (u0, y0) = pair[0];
        let (u1, y1) = pair[1];
        let fall = y0 - y1;
        assert!(
            fall <= cfg.fill_slope * (u1 - u0) + 0.02,
            "the ground drops {fall:.3} m in {:.2} m at {u1:.2} m out: a step, not an embankment",
            u1 - u0
        );
        assert!(
            fall > -0.02,
            "the embankment climbs {:.3} m back up at {u1:.2} m out",
            -fall
        );
        if y1 < ground_y + 0.02 && toe.is_none() {
            toe = Some((u1, y1));
        }
    }
    let (toe_u, toe_y) = toe.expect("the embankment meets the ground inside the verge");
    assert!(
        (toe_y - ground_y).abs() < 0.05,
        "the toe of the fill sits {toe_y:.2} m, not on the ground ({ground_y:.2})"
    );
    assert!(
        toe_u <= cfg.fill_berm_m + (shoulder - ground_y) / cfg.fill_slope + 1.0,
        "the toe is {toe_u:.1} m out, further than the fill slope needs"
    );

    // And the open ground past the toe is the ground itself: the hill meets the verge flush.
    for u in [toe_u + 0.5, toe_u + 1.5, toe_u + 3.0] {
        let y = height_at(&tile, 25.0, edge_z + u).expect("the ground past the toe is meshed");
        assert!(
            (y - ground_y).abs() < 0.05,
            "the ground {u:.1} m out sits {y:.2} m, not at {ground_y:.2}"
        );
    }
}

/// A plate stands on the level verge of an embankment: inside its own 0,6 m footprint the ground is
/// level and at the height of the shoulder, which is what the placement of a plate asks for before
/// it posts anything beside a road.
#[test]
fn a_plate_stands_on_the_level_verge_of_an_embankment() {
    let mut roads = [way(
        HighwayKind::Tertiary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        0.85,
    )];
    let ground_y = ROAD_Y - 1.0;
    let flat = move |_x: f64, _z: f64| ground_y;
    let tile = tile_adapted(&mut roads, &flat);
    let edge_z = 20.0 + (6.0 * 0.5 + 0.85);
    let shoulder = height_at(&tile, 25.0, edge_z).expect("the shoulder is meshed");
    // Where a plate stands: at the edge of the platform, just past the shoulder.
    for out in [0.75, 1.0, 1.25] {
        let centre = edge_z + out;
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for dx in [-0.3_f64, 0.0, 0.3] {
            for dz in [-0.3_f64, 0.0, 0.3] {
                let y = height_at(&tile, 25.0 + dx, centre + dz).expect("meshed under the plate");
                low = low.min(y);
                high = high.max(y);
            }
        }
        assert!(
            high - low <= 0.10,
            "the footprint of a plate {out:.2} m out is not level: {:.3} m of relief",
            high - low
        );
        assert!(
            (0.5 * (high + low) - shoulder).abs() <= 0.75,
            "a plate {out:.2} m out stands {:.2} m off the shoulder",
            0.5 * (high + low) - shoulder
        );
    }
}

/// A road on a shelf: cut into the hill on one side and on an embankment on the other. The cut
/// drains into its ditch and climbs from it at the cut slope; the fill carries a level verge at the
/// road's own level before it falls at the fill slope. A cutting has no level verge and a fill has
/// no ditch, and neither of them stands over the paving.
#[test]
fn a_cutting_climbs_from_the_ditch_to_the_ground() {
    let mut roads = [way(
        HighwayKind::Tertiary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        0.85,
    )];
    // The hill goes on up on the -z side of the road and falls away on the +z side.
    let uphill_y = ROAD_Y + 1.0;
    let downhill_y = ROAD_Y - 1.0;
    let shelf = move |_x: f64, z: f64| {
        if z < 20.0 {
            uphill_y
        } else {
            downhill_y
        }
    };
    let tile = tile_adapted(&mut roads, &shelf);
    let cfg = HeightConfig::default();
    let edge_z = 20.0 + (6.0 * 0.5 + 0.85);

    // The cut side: a ditch comes off the shoulder, the hillside climbs from it at the cut slope
    // and meets the ground it is cut into.
    let shoulder = height_at(&tile, 25.0, 20.0 - (6.0 * 0.5 + 0.85)).expect("the shoulder");
    let profile = verge_profile(&tile, 20.0 - (6.0 * 0.5 + 0.85), -1.0, 8.0);
    let lowest = profile.iter().fold((0.0, f64::INFINITY), |acc, &(u, y)| {
        if y < acc.1 {
            (u, y)
        } else {
            acc
        }
    });
    assert!(
        shoulder - lowest.1 > 0.2,
        "the ditch is only {:.2} m under the shoulder",
        shoulder - lowest.1
    );
    assert!(lowest.0 < 3.0, "the ditch is {:.1} m out", lowest.0);
    let mut meets = false;
    for pair in profile.windows(2) {
        let (u0, y0) = pair[0];
        let (u1, y1) = pair[1];
        if u0 < lowest.0 {
            continue;
        }
        let rise = y1 - y0;
        assert!(
            rise <= cfg.side_cut_slope * (u1 - u0) + 0.02,
            "the cutting climbs {rise:.3} m in {:.2} m at {u1:.2} m out",
            u1 - u0
        );
        assert!(
            rise > -0.02,
            "the cutting drops {:.3} m at {u1:.2} m out",
            -rise
        );
        if (y1 - uphill_y).abs() < 0.05 {
            meets = true;
        }
    }
    assert!(meets, "the cutting never meets the ground it is cut into");

    // The fill side: level at the road's own level over the verge, and no ditch in it.
    let shoulder = height_at(&tile, 25.0, edge_z).expect("the shoulder");
    for (u, y) in verge_profile(&tile, edge_z, 1.0, cfg.fill_berm_m - 0.1) {
        assert!(
            (y - shoulder).abs() < 0.05,
            "the verge of the fill {u:.2} m out stands {:.2} m under the shoulder",
            shoulder - y
        );
    }

    let report = check(&tile);
    assert!(
        report.rise_at_edge <= 0.05,
        "the hill stands {:.2} m over the edge of the shoulder",
        report.rise_at_edge
    );
    assert_eq!(
        report.defect_samples, 0,
        "the cutting hangs over its own paving: {:#?}",
        report.worst_defects
    );
}

/// Two levels of road a few metres apart in plan and metres apart in height — the two arms of a
/// switchback, and the dirt track that joins the upper one — on a hillside.
///
/// The plan paves the strip between the two levels as it paves any junction, and what that strip
/// cannot do is climb the whole difference between the two profiles: blending them welded the
/// levels with a ramp of 1,3:1 that lifted the ground beside the lower road with it, three metres
/// over the cut plane of its shoulder. The strip is the bank between the two edges, so it stays
/// under the cut plane of the ways that frame it and the bank is built at the cut slope.
#[test]
fn the_strip_between_two_levels_of_road_is_a_bank_at_the_cut_slope() {
    let mut lower = way(
        HighwayKind::Secondary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.95,
        0.0,
        0.5,
    );
    lower.verge_m = 15.0;
    lower.verge_widths = vec![15.0; lower.points.len()];
    let mut upper = way(
        HighwayKind::Track,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.5,
        0.0,
        0.0,
    );
    upper.points = upper
        .points
        .iter()
        .map(|p| [p[0], p[1] - 12.0])
        .collect();
    upper.heights = vec![ROAD_Y + 4.5; upper.points.len()];
    upper.verge_m = 9.4;
    upper.verge_widths = vec![9.4; upper.points.len()];
    // The hillside climbs half a metre per metre towards the upper level and the track sits on an
    // embankment 1,4 m over it.
    let hill = move |_x: f64, z: f64| {
        let up = 20.0 - z;
        ROAD_Y + 0.5 * up - 1.4 * ((up - 6.0) / 2.0).clamp(0.0, 1.0)
    };
    let roads = [lower, upper];
    let tile = tile(&roads, &hill);
    let report = check(&tile);
    // The outer edge of the shoulder of the lower way, and the plane of its cut from there out.
    let edge_y = ROAD_Y
        - terracorsa_road_solver::cross_section::CROWN_SLOPE * 3.475;
    let edge_z = 20.0 - (6.95 * 0.5 + 0.5);
    let mut worst = (f64::NEG_INFINITY, 0.0_f64);
    for mesh in &tile.meshes {
        for v in &mesh.vertices {
            let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
            if (x - 25.0).abs() > 1.0 {
                continue;
            }
            let out = edge_z - z;
            // The strip between the two ways is ground, not paving: the upper one's own band is
            // its surface and may stand where its profile does, with the level berm it keeps
            // beside its edge.
            let berm = HeightConfig::default().fill_berm_m;
            let on_upper_band = (z - 8.0).abs() <= 4.5 * 0.5 + berm + 0.1;
            if out <= -1.0 || out > 18.0 || on_upper_band {
                continue;
            }
            let plane = edge_y + HeightConfig::default().side_cut_slope * (out - 1.0).max(0.0);
            let over = f64::from(v.pos[1]) - plane;
            if over > worst.0 {
                worst = (over, out);
            }
        }
    }
    println!(
        "two levels · rise at edge {:+.2} · cut {} defect {} ({:.1} m) · worst over the cut plane {:+.2} m at {:.1} m out",
        report.rise_at_edge,
        report.cutting_samples,
        report.defect_samples,
        report.defect_length_m,
        worst.0,
        worst.1
    );
    assert!(
        worst.0 <= 0.4,
        "the strip between the two levels stands {:.2} m over the cut plane of the lower way, {:.1} m out",
        worst.0,
        worst.1
    );
    assert_eq!(
        report.defect_samples, 0,
        "the bank between the two levels hangs over the lower road: {:#?}",
        report.worst_defects
    );
    // The ground beside the strip leaves the strip's own border and not the edge of the lower way:
    // read off that edge it stood a metre under the ramp, a wall where the two were flush.
    let paving: Vec<[f32; 3]> = tile
        .meshes
        .iter()
        .filter(|m| {
            matches!(
                m.surface_kind,
                terracorsa_road_solver::SurfaceKind::Road
                    | terracorsa_road_solver::SurfaceKind::Pavement
            )
        })
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .collect();
    let mut step = (0.0_f64, [0.0_f32; 2]);
    let mut checked = 0usize;
    for mesh in &tile.meshes {
        if mesh.surface_kind != terracorsa_road_solver::SurfaceKind::Grass {
            continue;
        }
        for v in &mesh.vertices {
            let near = paving
                .iter()
                .map(|p| {
                    let d = ((p[0] - v.pos[0]).powi(2) + (p[2] - v.pos[2]).powi(2)).sqrt();
                    (d, p[1] - v.pos[1])
                })
                .filter(|(d, _)| *d <= 2.0)
                .fold(None, |best: Option<(f32, f32)>, (d, dy)| match best {
                    Some((bd, _)) if bd <= d => best,
                    _ => Some((d, dy)),
                });
            if let Some((_, below)) = near {
                checked += 1;
                if f64::from(below) > step.0 {
                    step = (f64::from(below), [v.pos[0], v.pos[2]]);
                }
            }
        }
    }
    println!(
        "two levels · {checked} ground vertices by the paving · the worst stands {:.2} m under it at ({:.1},{:.1})",
        step.0, step.1[0], step.1[1]
    );
    assert!(checked > 20, "the ground by the paving was measured: {checked}");
    assert!(
        step.0 <= 0.6,
        "the ground stands {:.2} m under the paving next to it at ({:.1},{:.1})",
        step.0,
        step.1[0],
        step.1[1]
    );
}

/// Two dirt tracks crossing on the flank of a hill, where the ground leaves the edge of the track
/// and climbs at half a metre per metre.
///
/// The first metre of that climb is held at the edge of the paving. The mouth of a crossing keeps
/// no row of vertices of its own — a row there stands inside the paving of the junction and holds
/// nothing the heights do not — so the hold has to be measured from the border the plan draws, and
/// not from the band of the way: a junction paves a metre past the band, and from the band the cut
/// plane started a metre too far out. One triangle ran from the edge of the track to the ground two
/// metres out and crossed the hold on the way: 5,2 m of the mouth's edge carried a bank 0,88 m high
/// at the first metre.
#[test]
fn the_mouth_of_a_junction_holds_the_first_metre_of_its_bank() {
    let main = way(
        HighwayKind::Track,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.5,
        0.0,
        0.0,
    );
    let mut branch = way(
        HighwayKind::Track,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.5,
        0.0,
        0.0,
    );
    branch.points = vec![[16.0, -20.0], [15.0, 20.0], [13.0, 60.0]];
    branch.heights = vec![ROAD_Y; 3];
    // The hill climbs away from the main track from the outer edge of its paving.
    let edge_z = 20.0 - 4.5 * 0.5;
    let hill = move |_x: f64, z: f64| ROAD_Y + 0.5 * (edge_z - z).max(0.0);
    let tile = tile(&[main, branch], &hill);
    let report = check(&tile);
    println!(
        "junction of two tracks · rise at edge {:+.2} · cutting {} defect {} ({:.1} m)",
        report.rise_at_edge, report.cutting_samples, report.defect_samples, report.defect_length_m
    );
    assert!(report.hump_samples > 50, "the bank rises beside the tracks");
    assert_eq!(
        report.defect_samples, 0,
        "the bank climbs over the edge of the track by the crossing: {:#?}",
        report.worst_defects
    );
    assert!(
        report.rise_at_edge <= 0.4,
        "the ground stands {:.2} m over the edge of the track within a metre",
        report.rise_at_edge
    );
}

/// The strip a junction fills between two levels of road: a side road a metre and a bit over the
/// one it joins, and the corner of asphalt the junction rounds between the two.
///
/// The paving of that corner lies between both edges and has to be a ramp a car drives, and not a
/// hole. Read off the cut plane of the lower way it left that edge flat for its first metre and
/// carried the whole difference in the last half of the strip: the corner of the junction sank to
/// the plane of the lower road and the triangle to the way above it stood at more than 1:1, which
/// the mesh draws as a wall and the wheels drop into.
#[test]
fn the_strip_a_junction_fills_between_two_levels_is_a_ramp() {
    let mut main = way(
        HighwayKind::Secondary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.95,
        0.0,
        0.5,
    );
    // The route keeps its own surface across the junction: the other road bends to it.
    main.on_route = true;
    let mut branch = way(
        HighwayKind::Track,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.5,
        0.0,
        0.0,
    );
    branch.points = (0..=12).map(|k| [25.0, 24.0 - 4.0 * k as f64]).collect();
    branch.heights = vec![ROAD_Y + 0.7; branch.points.len()];
    branch.verge_m = 6.0;
    // The hill climbs away from the main road towards the branch, as the flank of the junction.
    let hill = move |_x: f64, z: f64| ROAD_Y + 0.2 * (20.0 - z).max(0.0);
    let tile = tile(&[main, branch], &hill);

    // The plane of the main road, away from the junction: what the lower level is here.
    // The paved surfaces of the two ways, whatever they are made of.
    let paving = |m: &terracorsa_road_solver::MeshData| {
        !matches!(
            m.surface_kind,
            terracorsa_road_solver::SurfaceKind::Grass | terracorsa_road_solver::SurfaceKind::Wall
        )
    };
    let mean_height = |x: (f64, f64), z: (f64, f64)| -> Option<f64> {
        let mut sum = 0.0;
        let mut count = 0usize;
        for m in tile.meshes.iter().filter(|m| paving(m)) {
            for v in &m.vertices {
                let (vx, vz) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
                if x.0 <= vx && vx <= x.1 && z.0 <= vz && vz <= z.1 {
                    sum += f64::from(v.pos[1]);
                    count += 1;
                }
            }
        }
        (count > 0).then(|| sum / count as f64)
    };

    let lower = mean_height((8.0, 12.0), (18.0, 22.0)).expect("the carriageway");
    let upper = ROAD_Y + 0.7;
    assert!(upper - lower > 0.6, "the two levels differ by {:.2} m", upper - lower);
    // The edge of each way, read off the mesh where the way leaves the corner: the fill starts
    // there and its height is measured from those two.
    let lower_edge = mean_height((10.0, 20.0), (15.9, 16.1)).expect("the lower edge");
    let upper_edge = mean_height((27.0, 27.5), (8.0, 15.0)).expect("the upper edge");

    // The corner of the junction: the paving outside both bands, which no way carries as its own
    // surface.
    let grade = terracorsa_road_solver::surface::heights::FILL_RAMP_GRADE;
    let mut fill: Vec<(f64, f64, f64)> = Vec::new();
    for m in tile.meshes.iter().filter(|m| paving(m)) {
        for v in &m.vertices {
            let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
            // Past the band of the main way (z = 16,02) and of the branch (x = 27,25).
            if (27.85..31.0).contains(&x) && (13.4..15.4).contains(&z) {
                fill.push((x, z, f64::from(v.pos[1])));
            }
        }
    }
    assert!(
        fill.len() >= 2,
        "the corner of the junction was paved: {} vertices",
        fill.len()
    );
    println!(
        "junction fill · {} vertices · planes {lower:.2} to {upper:.2} · edges {lower_edge:.2} to {upper_edge:.2}",
        fill.len()
    );
    for (x, z, y) in &fill {
        let out_lower = 16.025 - z;
        let out_upper = x - 27.25;
        println!("  fill ({x:.2},{z:.2}) at {y:.3} · out {out_lower:.2}/{out_upper:.2}");
        assert!(
            *y <= lower_edge + grade * out_lower + 0.02,
            "the fill at ({x:.1},{z:.1}) stands {:.2} m over the plane of the lower road: a step",
            y - lower_edge
        );
        assert!(
            *y >= upper_edge - grade * out_upper - 0.02,
            "the fill at ({x:.1},{z:.1}) is {:.2} m under the plane of the way above it, {out_upper:.2} m out: a hole",
            upper_edge - y
        );
    }

    // And it is a ramp: no two vertices of the fill are joined by a face steeper than the ramp.
    let mut worst = (0.0_f64, [0.0_f32; 2]);
    for m in tile.meshes.iter().filter(|m| paving(m)) {
        for fan in m.indices.chunks_exact(3) {
            let p = [0, 1, 2].map(|k| m.vertices[fan[k] as usize].pos);
            let centre = (
                f64::from((p[0][0] + p[1][0] + p[2][0]) / 3.0),
                f64::from((p[0][2] + p[1][2] + p[2][2]) / 3.0),
            );
            if !(27.85..31.0).contains(&centre.0) || !(13.4..15.4).contains(&centre.1) {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (p[k], p[(k + 1) % 3]);
                let plan = (f64::from(a[0] - b[0]).powi(2) + f64::from(a[2] - b[2]).powi(2)).sqrt();
                if plan < 0.05 {
                    continue;
                }
                let grade = (f64::from(a[1] - b[1]) / plan).abs();
                if grade > worst.0 {
                    worst = (grade, [(a[0] + b[0]) / 2.0, (a[2] + b[2]) / 2.0]);
                }
            }
        }
    }
    println!(
        "junction fill · steepest face {:.2} m/m at ({:.1},{:.1})",
        worst.0, worst.1[0], worst.1[1]
    );
    assert!(
        worst.0 <= 0.8,
        "the fill climbs {:.2} m per metre at ({:.1},{:.1}): a step and not a ramp",
        worst.0,
        worst.1[0],
        worst.1[1]
    );
}

/// A footpath runs over the verge of a road on a fill: the trail is the verge's own surface, so the
/// ground comes off the edge of the paving flush and the trail does not dig a hole in the first
/// metre of it. Read as open ground, every vertex of the trail fell to the raw hillside two metres
/// under the asphalt, and the audit saw a hole beside the road that nothing of the section asks for.
#[test]
fn a_footpath_over_the_fill_of_a_road_is_not_a_hole_beside_it() {
    let mut roads = [way(
        HighwayKind::Tertiary,
        terracorsa_road_solver::MeshMaterial::Asphalt,
        6.0,
        0.0,
        0.85,
    )];
    // A trail of four metres running across the verge, from the edge of the shoulder outwards.
    let mut trail = way(
        HighwayKind::Footway,
        terracorsa_road_solver::MeshMaterial::Dirt,
        4.0,
        0.0,
        0.0,
    );
    trail.footpath = true;
    trail.verge_m = 0.0;
    let edge_z = 20.0 + (6.0 * 0.5 + 0.85);
    let trail_z = edge_z + 2.0;
    trail.points = trail.points.iter().map(|p| [p[0], trail_z]).collect();
    let mut ways = [roads[0].clone(), trail];
    let ground_y = ROAD_Y - 2.0;
    let flat = move |_x: f64, _z: f64| ground_y;
    terracorsa_road_solver::surface::heights::adapt_verges(
        &mut roads,
        &flat,
        &terracorsa_road_solver::VergeConfig::default(),
    );
    ways[0] = roads[0].clone();
    let tile = tile(&ways, &flat);
    let report = check(&tile);
    println!(
        "footpath over a fill · drop at edge {:.2} · drops {} ({:.1} m) · defect {} ({:.1} m)",
        report.drop_at_edge,
        report.drop_samples,
        report.drop_length_m,
        report.drop_defect_samples,
        report.drop_defect_length_m
    );
    assert!(
        report.edge_samples > 0,
        "the edge of the paving is walked at all"
    );
    assert_eq!(
        report.drop_defect_samples, 0,
        "the trail digs a hole beside the paving: {:#?}",
        report.worst_drops
    );
    // And the first metre of the verge is level with the edge of the shoulder, over the trail too.
    for u in [0.25, 0.5, 0.75, 1.0] {
        let y = height_at(&tile, 25.0, edge_z + u).expect("the verge is meshed");
        assert!(
            (y - ROAD_Y).abs() < 0.1,
            "the ground {u:.2} m out stands {:.2} m from the road",
            y - ROAD_Y
        );
    }
}
