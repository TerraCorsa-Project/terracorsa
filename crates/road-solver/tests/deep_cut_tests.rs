// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! A road cut into a hillside steeper than the cut slope: how far the cut runs, how it meets the
//! hill, and how much of its face is stone.
//!
//! Everything here is synthetic: a straight way, a ground given by a closure, neutral coordinates.
//! The way sits at a place inside its grid cell whose far side is 22 m into the hillside, which is
//! about where the cut of a steep hillside used to stop and the raw ground came back in a step.

use terracorsa_road_solver::surface::heights::{
    vertex_heights, HeightConfig, SIDE_CUT_MEET_M, SIDE_CUT_REACH_M,
};
use terracorsa_road_solver::surface::mesh::{triangulate, GroundBand, MeshConfig, PlanMesh};
use terracorsa_road_solver::surface::output::{core_tile, CoreTile};
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay};
use terracorsa_road_solver::{HighwayKind, MeshData, MeshMaterial, TerrainSampler};

/// Height of the paving of these tests, in metres.
const ROAD_Y: f64 = 5.0;
/// The way runs along x at this z, in metres.
const WAY_Z: f64 = 42.0;
/// Half the carriageway plus the shoulder: how far the paved band reaches each side of the way.
const PAVED_HALF_M: f64 = 4.0;

/// A straight way along x at `z = WAY_Z`, no pavement, a metre of shoulder.
fn way() -> PlanWay {
    let points: Vec<[f64; 2]> = (-30..=130).step_by(4).map(|x| [x as f64, WAY_Z]).collect();
    PlanWay {
        heights: vec![ROAD_Y; points.len()],
        points,
        footpath: false,
        kind: HighwayKind::Tertiary,
        oneway: false,
        bridge: false,
        material: MeshMaterial::Asphalt,
        on_route: false,
        carriageway_m: 6.0,
        shoulder_m: 1.0,
        verge_m: 2.5,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// The paved edge of [`way`] north of it: the road is cut into the hillside on that side.
fn edge_z() -> f64 {
    WAY_Z - PAVED_HALF_M
}

/// A hillside climbing north from the paved edge at `slope` metres per metre. South of the way the
/// ground is level with the road.
fn hillside(slope: f64) -> impl Fn(f64, f64) -> f64 {
    move |_x: f64, z: f64| ROAD_Y + slope * (edge_z() - z).max(0.0)
}

/// The ground falling away from the way on both sides at `slope` metres per metre: a fill.
fn embankment(slope: f64) -> impl Fn(f64, f64) -> f64 {
    move |_x: f64, z: f64| ROAD_Y - slope * (z - WAY_Z).abs()
}

/// The ground of the plan, raised, over `bounds`.
///
/// `mesh_config` decides how finely: the default grid of a tile, or a metre out to the end of the
/// reach to see the shape of the cut without the coarseness of the hillside grid in the way.
fn raised(
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    bounds: [f64; 4],
    mesh_config: &MeshConfig,
) -> (PlanMesh, Vec<f64>) {
    let plan = build_plan(ways, &PlanConfig::default());
    let mesh = triangulate(&plan, bounds, mesh_config);
    let heights = vertex_heights(&mesh, ways, ground, &HeightConfig::default());
    (mesh, heights)
}

/// The one tile of the scene of `ways` over `ground`.
fn tile(ways: &[PlanWay], ground: &dyn TerrainSampler) -> CoreTile {
    let plan = build_plan(ways, &PlanConfig::default());
    core_tile(
        &plan,
        ways,
        ground,
        (0, 0),
        60.0,
        &MeshConfig::default(),
        &HeightConfig::default(),
    )
}

/// The ground of the cross-section at `x = 0`, north of the way: how far out of the paved edge and
/// how high each vertex of the ground stands, nearest the road first.
fn cross_section(mesh: &PlanMesh, heights: &[f64]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = mesh
        .vertices
        .iter()
        .zip(heights)
        .filter(|(p, _)| p[0].abs() <= 1.0 && p[1] < edge_z())
        .map(|(p, h)| (edge_z() - p[1], *h))
        .collect();
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6);
    out
}

/// The height of the ground `out` metres out of the paved edge, at the vertex nearest to it.
fn height_at(profile: &[(f64, f64)], out: f64) -> (f64, f64) {
    let mut best: Option<(f64, f64, f64)> = None;
    for &(at, h) in profile {
        let d = (at - out).abs();
        if best.is_none_or(|b| d < b.0) {
            best = Some((d, at, h));
        }
    }
    let (_, at, h) = best.expect("the cross-section has vertices");
    assert!(
        (at - out).abs() < 0.01,
        "the cross-section has no vertex {out} m out, only one at {at} m"
    );
    (at, h)
}

/// The cut holds the ground at its slope out to the end of its reach, and then climbs back to the
/// hill it never met instead of dropping to it in a step.
///
/// The hillside stands at 1,2 m per metre, so the cut at 1:1 falls further behind it the further
/// out it goes and the two never meet inside the reach: the worst case of a steep hillside, where
/// the raw ground used to come back 22 m out over a face of five metres.
#[test]
fn a_deep_cut_holds_its_reach_and_meets_the_hill_without_a_step() {
    let ground = hillside(1.2);
    let ways = [way()];
    // A metre out to the end of the reach, so a step is a step and not a grid line.
    let fine = MeshConfig {
        ground_bands: vec![GroundBand {
            spacing_m: 1.0,
            reach_m: 40.0,
        }],
        ..MeshConfig::default()
    };
    let (mesh, heights) = raised(&ways, &ground, [-30.0, 2.0, 30.0, 58.0], &fine);
    let profile = cross_section(&mesh, &heights);
    assert!(
        profile.len() > 20,
        "the cross-section has {} vertices",
        profile.len()
    );

    // The ground is the cut slope: level with the edge of the paving and climbing from it at 1:1,
    // over the whole stretch before the ease back to the hill.
    let held_to = SIDE_CUT_REACH_M - SIDE_CUT_MEET_M;
    for &out in &[2.0, 4.0, 6.0, 8.0, 10.0, held_to] {
        let (_, got) = height_at(&profile, out);
        let want = ROAD_Y - 0.02 * 3.0 + (out - 1.0).max(0.0);
        assert!(
            (got - want).abs() < 0.35,
            "{out:.0} m out the ground is {got:.2} m and the cut stands at {want:.2} m"
        );
        let hill = ground(0.0, edge_z() - out);
        assert!(
            got < hill - 1.0,
            "{out:.0} m out the ground is the raw hillside ({got:.2} of {hill:.2} m)"
        );
    }

    // No step: between two neighbouring vertices the ground never climbs much faster than the
    // hillside it is cut into, out to the end of the reach.
    let mut worst = (0.0_f64, 0.0_f64);
    for pair in profile.windows(2) {
        let (out_a, a) = pair[0];
        let (out_b, b) = pair[1];
        let run = out_b - out_a;
        if run <= 1e-6 || out_b > SIDE_CUT_REACH_M + 0.5 {
            continue;
        }
        let slope = (b - a) / run;
        if slope > worst.0 {
            worst = (slope, out_a);
        }
    }
    assert!(
        worst.0 < 2.0,
        "the ground climbs {:.2} m per metre {:.0} m out: a wall, not a bank",
        worst.0,
        worst.1
    );

    // And at the end of the reach it is the hill again, with nothing of the cut standing over it.
    let (_, at_reach) = height_at(&profile, SIDE_CUT_REACH_M);
    let hill = ground(0.0, edge_z() - SIDE_CUT_REACH_M);
    assert!(
        (at_reach - hill).abs() < 0.4,
        "at the end of the reach the ground is {at_reach:.2} m and the hill {hill:.2} m"
    );
}

/// The whole face of a deep cut is stone: the rock of the uphill side goes up with the cut, not up
/// to a metre count of its own.
#[test]
fn the_whole_face_of_a_deep_cut_is_rock() {
    let cut = tile(&[way()], &hillside(1.2));
    let named = |prefix: &str| -> Vec<&MeshData> {
        cut.meshes
            .iter()
            .filter(|mesh| mesh.name.starts_with(prefix))
            .collect()
    };
    let rock = named("1GRASS_core_rock_");
    assert!(!rock.is_empty(), "the face of the cut is not stone at all");
    let top = rock
        .iter()
        .flat_map(|mesh| mesh.vertices.iter())
        .map(|v| f64::from(v.pos[1]) - ROAD_Y)
        .fold(f64::MIN, f64::max);
    assert!(
        top > 16.0,
        "the stone of the face stops {top:.1} m over the road, under the top of the cut"
    );

    // And the ground tile carries no face of its own over the foot of the cut: no band of grass
    // between the stone and the top, which is the seam every deep cutting used to show.
    // The outline of the stone is broken by the bank, so scraps of it do reach in.
    let (mut face, mut grass) = (0.0_f64, 0.0_f64);
    for mesh in named("1GRASS_tile_").into_iter().chain(rock.iter().copied()) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let pos = tri.map(|i| mesh.vertices[i as usize].pos);
            let rise = (0..3).map(|k| f64::from(pos[k][1]) - ROAD_Y).sum::<f64>() / 3.0;
            let out = edge_z() - (0..3).map(|k| f64::from(pos[k][2])).sum::<f64>() / 3.0;
            if !(2.0..15.0).contains(&rise) || out < 1.0 {
                continue;
            }
            let side = |k: usize| [f64::from(pos[k][0] - pos[0][0]), f64::from(pos[k][2] - pos[0][2])];
            let (u, v) = (side(1), side(2));
            let area = 0.5 * (u[0] * v[1] - u[1] * v[0]).abs();
            face += area;
            if mesh.name.starts_with("1GRASS_tile_") {
                grass += area;
            }
        }
    }
    assert!(
        grass < 0.08 * face,
        "{grass:.0} m² of grass in a face of {face:.0} m²: the face is not stone"
    );

    // A fill is earth: the same hill on the downhill side is no face at all.
    let fill = embankment(1.2);
    let filled = tile(&[way()], &fill);
    assert!(
        !filled
            .meshes
            .iter()
            .any(|mesh| mesh.name.starts_with("1GRASS_core_rock_")),
        "the bank of a fill was painted as stone"
    );
}

/// A hillside the cut climbs faster than is no cutting at all: the ground is left exactly as the
/// terrain has it, and a fill is untouched as well.
#[test]
fn a_gentle_slope_and_a_fill_are_left_as_they_were() {
    let ways = [way()];
    let keep = |z: f64| (z - WAY_Z).abs() > 7.0;
    // A hillside at 0,6 m per metre: the cut at 1:1 climbs away from it and takes nothing.
    let gentle = hillside(0.6);
    let (mesh, heights) = raised(&ways, &gentle, [-30.0, 2.0, 30.0, 58.0], &MeshConfig::default());
    for (v, p) in mesh.vertices.iter().enumerate() {
        if !keep(p[1]) {
            continue;
        }
        let terrain = gentle(p[0], p[1]);
        assert!(
            (heights[v] - terrain).abs() < 1e-6,
            "gentle hillside at {p:?}: {:.3} m, the terrain has {terrain:.3} m",
            heights[v]
        );
    }
    // A fill: the ground falls away from the way faster than an embankment may, so it is held up
    // to the face of the embankment (never cut below the terrain, never over the road), and the
    // cut of the hillside takes nothing from it.
    let fill = embankment(1.2);
    let (mesh, heights) = raised(&ways, &fill, [-30.0, 2.0, 30.0, 58.0], &MeshConfig::default());
    for (v, p) in mesh.vertices.iter().enumerate() {
        if !keep(p[1]) {
            continue;
        }
        let terrain = fill(p[0], p[1]);
        assert!(
            heights[v] >= terrain - 1e-6 && heights[v] <= ROAD_Y + 1e-6,
            "fill at {p:?}: {:.3} m, the terrain has {terrain:.3} m and the road {ROAD_Y:.3} m",
            heights[v]
        );
    }
}

/// The same tile twice is the same tile: nothing of the cut depends on the order of a map.
#[test]
fn a_deep_cut_is_the_same_tile_twice() {
    let first = tile(&[way()], &hillside(1.2));
    let second = tile(&[way()], &hillside(1.2));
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
}
