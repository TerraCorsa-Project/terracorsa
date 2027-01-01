// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! A large synthetic stage that can be timed phase by phase, to see what the mesh stage costs
//! before and after a change without building a real area.
//!
//! Only the timing harness uses it (`cargo test --release -p terracorsa-pipeline --lib
//! mallas_largas -- --ignored --nocapture`); nothing in the exported track depends on this
//! module.

use std::collections::HashMap;

use terracorsa_road_solver::square::Squared;

use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_core_geo::types::{
    BridgeStructure as GeoBridgeStructure, BuildingFootprint, ElevationGrid, HighwayKind,
    LandCoverKind, LandCoverZone, OsmData, OsmNode, OsmWaterway, ParkingLot, RoadWay, StreetLight,
    SurfaceType as GeoSurface, TrafficSign,
};

/// Target length of the winding route the scene carries (m).
const ROUTE_TARGET_M: f64 = 6000.0;
/// Sample spacing of the route spine (m).
const SPINE_STEP_M: f64 = 14.0;
/// Spacing of the villages along the route (m).
const VILLAGE_SPACING_M: f64 = 1100.0;
/// Streets per village, on each side of the main road.
const STREETS_PER_SIDE: usize = 9;
/// Half-size of the square the scene fills (m). The road meshes reach well past the route, so a
/// long route inside a big box is what makes the stage expensive.
const FIELD_HALF_M: f64 = 3300.0;
/// Cells of the DEM grid over the box.
const DEM_CELLS: usize = 141;

/// One deterministic synthetic stage: a long winding main road with villages, side streets,
/// buildings, a river, car parks and forest, laid out inside a large box.
pub(crate) struct BenchScene {
    pub osm: OsmData,
    pub grid: ElevationGrid,
    #[allow(dead_code)]
    pub base_elev_m: f32,
    /// The box the scene fills, as the requested area a build would carry.
    pub bbox: terracorsa_core_geo::types::BoundingBox,
    /// The two ends of the main road, to ask for the stage that drives all of it.
    pub route_ends: [[f64; 2]; 2],
}

/// The spine of the route: a tooled-in serpentine across the box, with the length the rally
/// stage solver will actually drive.
fn spine(origin_lat: f64, origin_lon: f64) -> Vec<[f64; 2]> {
    let proj = LocalProjection::new(origin_lat, origin_lon).expect("local projection");
    let _ = &proj;
    let mut pts = Vec::new();
    let mut x = -FIELD_HALF_M * 0.82;
    let mut z = -FIELD_HALF_M * 0.55;
    let mut heading = 0.22_f64;
    let mut s = 0.0_f64;
    let mut i = 0usize;
    while s < ROUTE_TARGET_M {
        pts.push([x, z]);
        // Long sweeping bends with the odd tight hairpin, so the cross-section and the plan both
        // have work to do.
        let bend = (s / 210.0).sin() * 0.020 + (s / 63.0).cos() * 0.012;
        heading += bend;
        if i % 47 == 0 {
            heading += 0.55;
        }
        x += heading.cos() * SPINE_STEP_M;
        z += heading.sin() * SPINE_STEP_M;
        // Keep the serpentine inside the box: turn it back before it leaves.
        if x.abs() > FIELD_HALF_M * 0.80 {
            heading = std::f64::consts::PI - heading;
        }
        if z.abs() > FIELD_HALF_M * 0.76 {
            heading = -heading;
        }
        s += SPINE_STEP_M;
        i += 1;
    }
    pts
}

impl BenchScene {
    /// Builds the scene. `origin_lat`/`origin_lon` are neutral coordinates: the scene is not
    /// anywhere.
    pub fn build(origin_lat: f64, origin_lon: f64) -> Self {
        let proj = LocalProjection::new(origin_lat, origin_lon).expect("local projection");
        let mut data = OsmData::empty(origin_lat, origin_lon);
        let mut next_node = 1_i64;
        let mut next_way = 10_000_i64;
        let mut add_node = |data: &mut OsmData, x: f64, z: f64| -> i64 {
            let id = next_node;
            next_node += 1;
            let (lat, lon) = proj.unproject(x, z);
            data.nodes.insert(
                id,
                OsmNode {
                    id,
                    lat,
                    lon,
                    x,
                    z,
                    tags: HashMap::new(),
                },
            );
            id
        };

        let spine_pts = spine(origin_lat, origin_lon);
        let spine_ids: Vec<i64> = spine_pts
            .iter()
            .map(|p| add_node(&mut data, p[0], p[1]))
            .collect();

        // The main road, split in ways as OSM would split it (a village street between two
        // stretches of open road), so the plan chains several of them.
        let mid = spine_pts.len() / 2;
        let splits: Vec<(usize, usize, &str)> = vec![
            (0, mid / 2, "Carretera de la Sierra"),
            (mid / 2, mid, "Avenida del Valle"),
            (mid, spine_pts.len() - 1, "Carretera del Puerto"),
        ];
        for (a, b, name) in splits {
            let mut tags = HashMap::new();
            tags.insert("highway".into(), "secondary".into());
            tags.insert("name".into(), name.into());
            data.ways.push(RoadWay {
                id: next_way,
                node_ids: spine_ids[a..=b].to_vec(),
                coords: spine_pts[a..=b].to_vec(),
                highway: HighwayKind::Secondary,
                lanes: Some(2),
                width_m: Some(7.5),
                oneway: false,
                bridge: false,
                bridge_structure: GeoBridgeStructure::Deck,
                layer: 0,
                tunnel: false,
                surface_type: GeoSurface::Asphalt,
                name: Some(name.into()),
                maxspeed_kmh: Some(70),
                tags,
            });
            next_way += 1;
        }

        // A bridge over the ravine, in the middle of the second stretch.
        let bridge_at = mid / 4 * 3;
        {
            let a = spine_ids[bridge_at];
            let b = spine_ids[bridge_at + 1];
            let mut tags = HashMap::new();
            tags.insert("highway".into(), "secondary".into());
            tags.insert("bridge".into(), "yes".into());
            data.ways.push(RoadWay {
                id: next_way,
                node_ids: vec![a, b],
                coords: vec![spine_pts[bridge_at], spine_pts[bridge_at + 1]],
                highway: HighwayKind::Secondary,
                lanes: Some(2),
                width_m: Some(7.5),
                oneway: false,
                bridge: true,
                bridge_structure: GeoBridgeStructure::Deck,
                layer: 1,
                tunnel: false,
                surface_type: GeoSurface::Asphalt,
                name: Some("Puente del Barranco".into()),
                maxspeed_kmh: Some(60),
                tags,
            });
            next_way += 1;
        }

        // Villages along the road: a square, two streets per side, and a residential ring so the
        // plan has urban widths, sidewalks and junctions to solve.
        let villages = (ROUTE_TARGET_M / VILLAGE_SPACING_M) as usize;
        let mut light_id = 40_000_i64;
        for v in 0..villages.max(1) {
            let idx = ((v as f64 + 0.8) * VILLAGE_SPACING_M / SPINE_STEP_M) as usize;
            let Some(&centre) = spine_pts.get(idx.min(spine_pts.len() - 1)) else {
                continue;
            };
            let next = spine_pts[(idx + 1).min(spine_pts.len() - 1)];
            let dir = [next[0] - centre[0], next[1] - centre[1]];
            let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt().max(1e-6);
            let dir = [dir[0] / len, dir[1] / len];
            let right = [-dir[1], dir[0]];

            // Built-up ring around the village, so the streets count as urban.
            let r = 210.0;
            let ring: Vec<[f64; 2]> = (0..24)
                .map(|k| {
                    let t = k as f64 / 24.0 * std::f64::consts::TAU;
                    [
                        centre[0] + t.cos() * r,
                        centre[1] + t.sin() * r * 0.85,
                    ]
                })
                .chain(std::iter::once([
                    centre[0] + r,
                    centre[1],
                ]))
                .collect();
            data.urban_areas.push(ring);

            // Streets leaving the main road on both sides, with a crossroads ring at the end.
            for side in [-1.0_f64, 1.0] {
                let mut ends: Vec<[f64; 2]> = Vec::new();
                for k in 0..STREETS_PER_SIDE {
                    let along = (k as f64 - STREETS_PER_SIDE as f64 * 0.5) * 18.0;
                    let base = [
                        centre[0] + dir[0] * along,
                        centre[1] + dir[1] * along,
                    ];
                    let reach = 70.0 + (k as f64 % 3.0) * 22.0;
                    let end = [
                        base[0] + right[0] * reach * side,
                        base[1] + right[1] * reach * side,
                    ];
                    let mid_pt = [
                        base[0] + right[0] * reach * 0.5 * side,
                        base[1] + right[1] * reach * 0.5 * side,
                    ];
                    let a = add_node(&mut data, base[0], base[1]);
                    let m = add_node(&mut data, mid_pt[0], mid_pt[1]);
                    let e = add_node(&mut data, end[0], end[1]);
                    ends.push(end);
                    let mut tags = HashMap::new();
                    tags.insert("highway".into(), "residential".into());
                    tags.insert("name".into(), format!("Calle {k}"));
                    tags.insert("sidewalk".into(), "both".into());
                    data.ways.push(RoadWay {
                        id: next_way,
                        node_ids: vec![a, m, e],
                        coords: vec![base, mid_pt, end],
                        highway: HighwayKind::Residential,
                        lanes: Some(2),
                        width_m: Some(6.0),
                        oneway: false,
                        bridge: false,
                        bridge_structure: GeoBridgeStructure::Unspecified,
                        layer: 0,
                        tunnel: false,
                        surface_type: GeoSurface::Asphalt,
                        name: Some(format!("Calle {k}")),
                        maxspeed_kmh: Some(30),
                        tags,
                    });
                    next_way += 1;
                }
                // A connecting street between the ends of the side streets.
                for pair in ends.windows(2) {
                    let a = add_node(&mut data, pair[0][0], pair[0][1]);
                    let b = add_node(&mut data, pair[1][0], pair[1][1]);
                    let mut tags = HashMap::new();
                    tags.insert("highway".into(), "residential".into());
                    tags.insert("name".into(), "Ronda".into());
                    data.ways.push(RoadWay {
                        id: next_way,
                        node_ids: vec![a, b],
                        coords: vec![pair[0], pair[1]],
                        highway: HighwayKind::Residential,
                        lanes: Some(1),
                        width_m: Some(5.0),
                        oneway: false,
                        bridge: false,
                        bridge_structure: GeoBridgeStructure::Unspecified,
                        layer: 0,
                        tunnel: false,
                        surface_type: GeoSurface::Asphalt,
                        name: Some("Ronda".into()),
                        maxspeed_kmh: Some(30),
                        tags,
                    });
                    next_way += 1;
                }
            }

            // Street lights and a signalised junction per village.
            for k in 0..12 {
                let along = (k as f64 - 6.0) * 12.0;
                data.street_lights.push(StreetLight {
                    id: light_id,
                    x: centre[0] + dir[0] * along + right[0] * 5.0,
                    z: centre[1] + dir[1] * along + right[1] * 5.0,
                    height_m: 8.0,
                    kind: Some("led".into()),
                });
                light_id += 1;
            }
            data.traffic_signs.push(TrafficSign {
                id: 50_000 + v as i64,
                x: centre[0],
                z: centre[1],
                kind: "traffic_signals".to_string(),
                text: None,
            });
            let end_pt = spine_pts[(idx + 6).min(spine_pts.len() - 1)];
            data.parking_lots.push(ParkingLot {
                id: 60_000 + v as i64,
                polygon: vec![
                    [end_pt[0] + 12.0, end_pt[1] - 14.0],
                    [end_pt[0] + 36.0, end_pt[1] - 14.0],
                    [end_pt[0] + 36.0, end_pt[1] + 6.0],
                    [end_pt[0] + 12.0, end_pt[1] + 6.0],
                    [end_pt[0] + 12.0, end_pt[1] - 14.0],
                ],
                capacity: Some(20),
                surface_type: GeoSurface::Asphalt,
                name: Some(format!("Aparcamiento {v}")),
            });
        }

        // Buildings: a grid of houses over the whole box, kept clear of the streets by the same
        // rule the mesh stage uses (they are placed on a grid and the ones on a road are dropped
        // later by the street fitter, which is part of the pipeline).
        let mut bldg = 20_000_i64;
        let spacing = 31.0;
        let cells = (FIELD_HALF_M / spacing) as i32;
        for gx in -cells..=cells {
            for gz in -cells..=cells {
                let hash = (gx.wrapping_mul(73_856_093) ^ gz.wrapping_mul(19_349_663)) as u32;
                let x = gx as f64 * spacing + ((hash % 13) as f64 - 6.0) * 1.2;
                let z = gz as f64 * spacing + (((hash / 13) % 13) as f64 - 6.0) * 1.2;
                if x.abs() > FIELD_HALF_M || z.abs() > FIELD_HALF_M {
                    continue;
                }
                let hw = 4.0 + (hash % 4) as f64;
                let hd = 3.5 + ((hash / 4) % 4) as f64;
                let poly = vec![
                    [x - hw, z - hd],
                    [x + hw, z - hd],
                    [x + hw, z + hd],
                    [x - hw, z + hd],
                    [x - hw, z - hd],
                ];
                data.buildings.push(BuildingFootprint {
                    id: bldg,
                    polygon: poly,
                    height_m: 6.0 + (hash % 8) as f32,
                    levels: Some(2 + (hash % 3) as u16),
                    kind: "house".to_string(),
                    name: None,
                    amenity_or_shop: None,
                    roof_shape: None,
                    building_colour: None,
                    roof_colour: None,
                    building_material: None,
                });
                bldg += 1;
            }
        }

        // A river crossing the whole box, under the bridge.
        let bridge_pt = spine_pts[bridge_at];
        let mut river = Vec::new();
        for k in 0..=60 {
            let t = k as f64 / 60.0 - 0.5;
            river.push([
                bridge_pt[0] + t * FIELD_HALF_M * 1.2,
                bridge_pt[1] + (t * std::f64::consts::PI * 3.0).sin() * 90.0,
            ]);
        }
        data.waterways.push(OsmWaterway {
            id: 70_001,
            name: Some("Río de la Vega".into()),
            kind: "river".to_string(),
            width_m: 12.0,
            dry: false,
            points: river,
        });

        // Forest over half the box, so the trees and the land cover are there too.
        for k in 0..40usize {
            let ang = k as f64 * 0.31;
            let rad = 400.0 + (k as f64 * 53.0) % 2400.0;
            let fx = ang.cos() * rad;
            let fz = ang.sin() * rad;
            let r = 60.0 + (k % 5) as f64 * 25.0;
            data.land_cover.push(LandCoverZone {
                id: 31_000 + k as i64,
                polygon: vec![
                    [fx - r, fz - r],
                    [fx + r, fz - r],
                    [fx + r, fz + r],
                    [fx - r, fz + r],
                    [fx - r, fz - r],
                ],
                kind: LandCoverKind::Forest,
                name: Some("Pinar".into()),
            });
        }

        // The box of the scene, as the area a build would request.
        let mut min_lat = f64::INFINITY;
        let mut max_lat = f64::NEG_INFINITY;
        let mut min_lon = f64::INFINITY;
        let mut max_lon = f64::NEG_INFINITY;
        for (x, z) in [
            (-FIELD_HALF_M, -FIELD_HALF_M),
            (FIELD_HALF_M, -FIELD_HALF_M),
            (FIELD_HALF_M, FIELD_HALF_M),
            (-FIELD_HALF_M, FIELD_HALF_M),
        ] {
            let (lat, lon) = proj.unproject(x, z);
            min_lat = min_lat.min(lat);
            max_lat = max_lat.max(lat);
            min_lon = min_lon.min(lon);
            max_lon = max_lon.max(lon);
        }
        let bbox = terracorsa_core_geo::types::BoundingBox::new(min_lat, min_lon, max_lat, max_lon)
            .expect("synthetic box");

        // Rolling relief with a ravine under the bridge.
        let cell = 2.0 * FIELD_HALF_M / (DEM_CELLS - 1) as f64;
        let grid = ElevationGrid::from_fn(
            DEM_CELLS,
            DEM_CELLS,
            -FIELD_HALF_M,
            -FIELD_HALF_M,
            cell,
            cell,
            |x, z| {
                let ridge = (x / 310.0).sin() * (z / 265.0).cos() * 45.0;
                let climb = 900.0 + (x - z) * 0.05;
                let d = ((x - bridge_pt[0]).squared() + (z - bridge_pt[1]).squared()).sqrt();
                let ravine = -22.0 * (-d * d / (90.0 * 90.0)).exp();
                (climb + ridge + ravine) as f32
            },
        )
        .expect("synthetic DEM");

        let (min_e, _) = grid.min_max();
        let mut grid = grid;
        if min_e.is_finite() {
            for v in &mut grid.elevations {
                if v.is_finite() {
                    *v -= min_e;
                } else {
                    *v = 0.0;
                }
            }
        }
        Self {
            osm: data,
            grid,
            base_elev_m: if min_e.is_finite() { min_e } else { 0.0 },
            bbox,
            route_ends: [spine_pts[0], spine_pts[spine_pts.len() - 1]],
        }
    }
}
