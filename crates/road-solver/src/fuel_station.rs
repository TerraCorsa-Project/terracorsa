// SPDX-License-Identifier: AGPL-3.0-or-later

//! Petrol stations (`amenity=fuel`): a flat canopy on pillars over the pumps, a low glazed shop,
//! a totem with no brand and a tarmac forecourt, instead of a village house with a chimney.

use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{BuildingInput, MeshMaterial, Point2, SurfaceKind};

/// Underside and top of the canopy over the ground (m): a lorry passes under it.
const CANOPY_UNDER_M: f64 = 4.6;
const CANOPY_TOP_M: f64 = 5.3;
/// Height of the shop (m), and where its glass starts and ends.
const SHOP_M: f64 = 3.4;
const SILL_M: f64 = 0.4;
const HEAD_M: f64 = 2.7;
/// Buildings of one station stand this near each other (m).
const SAME_STATION_M: f64 = 40.0;
/// Tarmac kept round the buildings of a station (m).
const APRON_M: f64 = 10.0;

const WHITE: &str = "fuel_white#e8e8e4";
const BAND: &str = "fuel_band#3c5a6e";
const PUMP: &str = "fuel_pump#b4463c";

pub fn is_fuel_station(amenity: Option<&str>) -> bool {
    amenity.is_some_and(|v| v.trim().eq_ignore_ascii_case("fuel"))
}

/// The canopy of a station is the building the map draws as a roof.
pub fn is_canopy(b: &BuildingInput) -> bool {
    is_fuel_station(b.amenity_or_shop.as_deref())
        && b.kind.as_deref().is_some_and(|k| k.eq_ignore_ascii_case("roof") || k.eq_ignore_ascii_case("canopy"))
}

/// The forecourts: one ring round the buildings of each station, to be paved flush with the road.
pub fn forecourts(stations: &[Vec<Point2>]) -> Vec<Vec<Point2>> {
    let mut group: Vec<usize> = (0..stations.len()).collect();
    for i in 0..stations.len() {
        for j in 0..i {
            let near = stations[i]
                .iter()
                .any(|a| stations[j].iter().any(|b| a.dist(*b) < SAME_STATION_M));
            if near && group[i] != group[j] {
                let (from, to) = (group[i], group[j]);
                for g in &mut group {
                    if *g == from {
                        *g = to;
                    }
                }
            }
        }
    }
    let mut rings = Vec::new();
    for root in 0..stations.len() {
        let mut points = Vec::new();
        for (i, ring) in stations.iter().enumerate() {
            if group[i] != root {
                continue;
            }
            for p in ring {
                for k in 0..8 {
                    let (dx, dz) = [
                        (1.0, 0.0), (0.7, 0.7), (0.0, 1.0), (-0.7, 0.7),
                        (-1.0, 0.0), (-0.7, -0.7), (0.0, -1.0), (0.7, -0.7),
                    ][k];
                    points.push(Point2::new(p.x + dx * APRON_M, p.z + dz * APRON_M));
                }
            }
        }
        if !points.is_empty() {
            rings.push(hull(points));
        }
    }
    rings
}

/// Convex hull, counter-clockwise (monotone chain).
fn hull(mut points: Vec<Point2>) -> Vec<Point2> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.z.total_cmp(&b.z)));
    let mut out: Vec<Point2> = Vec::new();
    for pass in 0..2 {
        let start = out.len();
        for &p in &points {
            while out.len() >= start + 2
                && (out[out.len() - 1] - out[out.len() - 2]).cross(p - out[out.len() - 2]) <= 0.0
            {
                out.pop();
            }
            out.push(p);
        }
        out.pop();
        if pass == 0 {
            points.reverse();
        }
    }
    out
}

fn mesh(name: String, material: &str, kind: MeshMaterial, solid: bool) -> MeshData {
    MeshData::new(name, material, SurfaceKind::Wall, kind, solid)
}

fn v(p: Point2, y: f64, n: [f32; 3], uv: [f64; 2]) -> Vertex {
    Vertex { pos: [p.x as f32, y as f32, p.z as f32], normal: n, uv: [uv[0] as f32, uv[1] as f32] }
}

/// The upright faces of a counter-clockwise ring between two heights, seen from outside.
fn sides(mesh: &mut MeshData, ring: &[Point2], y0: f64, y1: f64) {
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        let len = a.dist(b);
        if len < 1e-3 {
            continue;
        }
        let n = [((b.z - a.z) / len) as f32, 0.0, (-(b.x - a.x) / len) as f32];
        let u = len / 3.0;
        mesh.push_quad(
            v(a, y0, n, [0.0, 0.0]),
            v(b, y0, n, [u, 0.0]),
            v(b, y1, n, [u, (y1 - y0) / 3.0]),
            v(a, y1, n, [0.0, (y1 - y0) / 3.0]),
        );
    }
}

/// A flat lid over the ring, facing up or down.
fn lid(mesh: &mut MeshData, ring: &[Point2], tris: &[[usize; 3]], y: f64, up: bool) {
    let n = [0.0, if up { 1.0 } else { -1.0 }, 0.0];
    for t in tris {
        let order = if up { *t } else { [t[0], t[2], t[1]] };
        let q = order.map(|i| v(ring[i], y, n, [ring[i].x * 0.25, ring[i].z * 0.25]));
        mesh.push_tri(q[0], q[1], q[2]);
    }
}

fn block(mesh: &mut MeshData, centre: Point2, u: Point2, half_u: f64, half_v: f64, y0: f64, y1: f64) {
    let w = Point2::new(-u.z, u.x);
    let at = |a: f64, b: f64| Point2::new(centre.x + u.x * a + w.x * b, centre.z + u.z * a + w.z * b);
    let ring = [at(-half_u, -half_v), at(half_u, -half_v), at(half_u, half_v), at(-half_u, half_v)];
    sides(mesh, &ring, y0, y1);
    lid(mesh, &ring, &[[0, 1, 2], [0, 2, 3]], y1, true);
}

/// Direction of the longest wall, and the extent of the ring along and across it.
fn axes(ring: &[Point2]) -> (Point2, Point2, f64, f64) {
    let mut u = Point2::new(1.0, 0.0);
    let mut longest = 0.0;
    for i in 0..ring.len() {
        let e = ring[(i + 1) % ring.len()] - ring[i];
        if e.norm() > longest {
            longest = e.norm();
            u = e.normalized();
        }
    }
    let w = Point2::new(-u.z, u.x);
    let span = |d: Point2| {
        ring.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |s, p| (s.0.min(p.dot(d)), s.1.max(p.dot(d))))
    };
    let (a, b) = (span(u), span(w));
    let (cu, cw) = ((a.0 + a.1) * 0.5, (b.0 + b.1) * 0.5);
    let centre = Point2::new(u.x * cu + w.x * cw, u.z * cu + w.z * cw);
    (u, centre, a.1 - a.0, b.1 - b.0)
}

/// Canopy, pillars, pumps and totem. `blocked` says where nothing may stand on the ground (a
/// carriageway); `totem` is the spot by the road for the totem, if there is one.
pub(crate) fn canopy_meshes(
    id: u64,
    ring: &[Point2],
    tris: &[[usize; 3]],
    ground_y: f64,
    blocked: &dyn Fn(Point2) -> bool,
    totem: Option<Point2>,
) -> Vec<MeshData> {
    // Named so that nothing lets the slab down to the ground as if it were a wall.
    let mut slab = mesh(format!("roof_bldg_{id}"), WHITE, MeshMaterial::Concrete, false);
    lid(&mut slab, ring, tris, ground_y + CANOPY_TOP_M, true);
    lid(&mut slab, ring, tris, ground_y + CANOPY_UNDER_M, false);
    let mut band = mesh(format!("bldg_{id}_upper"), BAND, MeshMaterial::Concrete, false);
    sides(&mut band, ring, ground_y + CANOPY_UNDER_M, ground_y + CANOPY_TOP_M);

    let (u, centre, long, wide) = axes(ring);
    let w = Point2::new(-u.z, u.x);
    let mut pillars = mesh(format!("1WALL_bldg_{id}"), WHITE, MeshMaterial::Concrete, true);
    let mut pumps = mesh(format!("bldg_{id}_gate"), PUMP, MeshMaterial::Concrete, false);
    let stations: &[f64] = if long >= 9.0 { &[-0.28, 0.28] } else { &[0.0] };
    for &s in stations {
        let at = |a: f64, b: f64| {
            Point2::new(centre.x + u.x * a + w.x * b, centre.z + u.z * a + w.z * b)
        };
        let pillar = at(s * long, 0.0);
        if !blocked(pillar) {
            block(&mut pillars, pillar, u, 0.17, 0.17, ground_y - 0.1, ground_y + CANOPY_UNDER_M);
        }
        for side in [-1.0, 1.0] {
            let pump = at(s * long, side * (wide * 0.18).clamp(0.7, 1.6));
            if !blocked(pump) {
                block(&mut pumps, pump, u, 0.45, 0.25, ground_y - 0.05, ground_y + 1.5);
            }
        }
    }
    let mut out = vec![slab, band, pillars, pumps];
    if let Some(spot) = totem {
        let mut post = mesh(format!("1WALL_bldg_{id}_totem"), BAND, MeshMaterial::Concrete, true);
        block(&mut post, spot, u, 0.6, 0.18, ground_y - 0.3, ground_y + 5.5);
        out.push(post);
    }
    out.retain(|m| !m.indices.is_empty());
    out
}

/// The shop: a low box, glazed all round between a sill and a white fascia, with a flat roof.
pub(crate) fn shop_meshes(
    id: u64,
    ring: &[Point2],
    tris: &[[usize; 3]],
    ground_y: f64,
) -> Vec<MeshData> {
    let mut wall = mesh(format!("bldg_{id}"), WHITE, MeshMaterial::Concrete, false);
    sides(&mut wall, ring, ground_y - 0.1, ground_y + SILL_M);
    let mut glass = mesh(format!("bldg_{id}_clerestory"), "fuel_glass", MeshMaterial::Clerestory, false);
    sides(&mut glass, ring, ground_y + SILL_M, ground_y + HEAD_M);
    let mut fascia = mesh(format!("bldg_{id}_upper"), WHITE, MeshMaterial::Concrete, false);
    sides(&mut fascia, ring, ground_y + HEAD_M, ground_y + SHOP_M);
    let mut roof = mesh(format!("roof_bldg_{id}"), "roof_deck", MeshMaterial::Concrete, false);
    lid(&mut roof, ring, tris, ground_y + SHOP_M, true);
    vec![wall, glass, fascia, roof]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x: f64, z: f64, s: f64) -> Vec<Point2> {
        vec![Point2::new(x, z), Point2::new(x + s, z), Point2::new(x + s, z + s), Point2::new(x, z + s)]
    }

    #[test]
    fn a_station_is_one_forecourt_round_its_buildings() {
        let rings = forecourts(&[square(0.0, 0.0, 6.0), square(20.0, 0.0, 8.0), square(300.0, 0.0, 6.0)]);
        assert_eq!(rings.len(), 2);
        let width = rings[0].iter().map(|p| p.x).fold(f64::MIN, f64::max)
            - rings[0].iter().map(|p| p.x).fold(f64::MAX, f64::min);
        assert!((width - 28.0 - 2.0 * APRON_M).abs() < 1e-6, "{width}");
    }

    #[test]
    fn the_canopy_stands_clear_of_the_ground_and_nothing_stands_in_the_road() {
        let ring = square(0.0, 0.0, 12.0);
        let tris = [[0, 1, 2], [0, 2, 3]];
        let made = canopy_meshes(7, &ring, &tris, 10.0, &|_| false, None);
        for m in made.iter().filter(|m| m.name == "roof_bldg_7" || m.name == "bldg_7_upper") {
            assert!(m.vertices.iter().all(|q| q.pos[1] >= 14.5));
        }
        assert!(made.iter().any(|m| m.name == "1WALL_bldg_7"));
        let in_road = canopy_meshes(7, &ring, &tris, 10.0, &|_| true, None);
        assert!(in_road.iter().all(|m| !m.name.starts_with("1WALL")));
    }
}
