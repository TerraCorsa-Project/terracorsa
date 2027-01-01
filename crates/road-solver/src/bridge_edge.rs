//! The edge of a bridge deck in town: the pavement carried on over the water and a dark metal
//! railing at its outer side, instead of the concrete parapet of the open road.

use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{MeshMaterial, Point2, Point3, SurfaceKind};

/// Tint of the painted steel of a railing.
const PAINT: &str = "metal#252927";
/// Height of the handrail over the pavement (m).
const RAIL_HEIGHT_M: f64 = 1.05;
/// Height of the lower rail over the pavement (m).
const LOW_RAIL_M: f64 = 0.12;
/// Distance between posts and between bars (m).
const POST_STEP_M: f64 = 2.0;
const BAR_STEP_M: f64 = 0.16;
/// How far inside the edge of the pavement the railing stands (m).
const RAIL_INSET_M: f64 = 0.10;

/// One side of one segment of deck: the edge of the asphalt and the way out of the road.
#[derive(Debug, Clone, Copy)]
pub(crate) struct DeckEdge {
    pub a: Point3,
    pub b: Point3,
    pub out_a: Point2,
    pub out_b: Point2,
    /// Stations of both ends along the road (m).
    pub s: [f64; 2],
}

impl DeckEdge {
    /// The point `out` metres outwards and `up` metres above the edge, at `t` of the segment.
    fn at(&self, t: f64, out: f64, up: f64) -> Point3 {
        let ends = [(self.a, self.out_a), (self.b, self.out_b)]
            .map(|(p, o)| Point3::new(p.x + o.x * out, p.y + up, p.z + o.z * out));
        Point3::new(
            ends[0].x + (ends[1].x - ends[0].x) * t,
            ends[0].y + (ends[1].y - ends[0].y) * t,
            ends[0].z + (ends[1].z - ends[0].z) * t,
        )
    }
}

/// The meshes of the town edges of the bridges of one corridor.
pub(crate) struct TownEdges {
    pub walk: MeshData,
    pub railing: MeshData,
    pub collider: MeshData,
}

impl TownEdges {
    pub(crate) fn new(tag: &str) -> Self {
        Self {
            walk: MeshData::new(
                format!("1PAVEMENT_bridge_walk_{tag}"),
                "paving",
                SurfaceKind::Pavement,
                MeshMaterial::Pavement,
                true,
            ),
            railing: MeshData::new(
                format!("bridge_railing_{tag}"),
                PAINT,
                SurfaceKind::Wall,
                MeshMaterial::Galvanised,
                false,
            ),
            collider: MeshData::new(
                format!("1WALL_bridge_parapet_rail_{tag}"),
                MeshData::COLLISION_MATERIAL,
                SurfaceKind::Wall,
                MeshMaterial::Wall,
                true,
            ),
        }
    }

    /// Lays one segment: a pavement `width` metres wide raised `kerb` over the asphalt, its
    /// outer fascia and soffit down to `depth` under the road, and the railing on top.
    pub(crate) fn push(&mut self, edge: &DeckEdge, width: f64, kerb: f64, depth: f64) {
        if width > 0.0 {
            let walk = &mut self.walk;
            let out = [edge.out_a.x + edge.out_b.x, 0.0, edge.out_a.z + edge.out_b.z];
            let len = out[0].hypot(out[2]).max(1e-9);
            let out = [out[0] / len, 0.0, out[2] / len];
            let back = [-out[0], 0.0, -out[2]];
            let strip = |walk: &mut MeshData, near: (f64, f64), far: (f64, f64), n: [f64; 3]| {
                quad(
                    walk,
                    [
                        edge.at(0.0, near.0, near.1),
                        edge.at(1.0, near.0, near.1),
                        edge.at(1.0, far.0, far.1),
                        edge.at(0.0, far.0, far.1),
                    ],
                    n,
                );
            };
            strip(walk, (0.0, kerb), (width, kerb), [0.0, 1.0, 0.0]);
            strip(walk, (0.0, 0.0), (0.0, kerb), back);
            strip(walk, (width, -depth), (width, kerb), out);
            strip(walk, (0.0, -depth), (width, -depth), [0.0, -1.0, 0.0]);
        }
        let line = (width - RAIL_INSET_M).max(RAIL_INSET_M);
        let base = if width > 0.0 { kerb } else { 0.0 };
        let [s_a, s_b] = edge.s;
        let length = (s_b - s_a).max(1e-6);
        for (low, high) in [
            (RAIL_HEIGHT_M - 0.06, RAIL_HEIGHT_M),
            (LOW_RAIL_M, LOW_RAIL_M + 0.04),
        ] {
            beam(&mut self.railing, edge, line, 0.03, base + low, base + high);
        }
        // Posts and bars stand at whole multiples of their step along the road, so the rhythm
        // carries over from one segment to the next.
        let mut k = (s_a / BAR_STEP_M).ceil() as i64;
        while (k as f64) * BAR_STEP_M < s_b {
            let s = k as f64 * BAR_STEP_M;
            let post = k % (POST_STEP_M / BAR_STEP_M).round() as i64 == 0;
            let (half, top) = if post {
                (0.04, RAIL_HEIGHT_M + 0.05)
            } else {
                (0.012, RAIL_HEIGHT_M - 0.04)
            };
            let t = (s - s_a) / length;
            upright(&mut self.railing, edge, t, half / length, line, half, base, base + top);
            k += 1;
        }
        // A flat-faced collider, so a car that leans on the railing slides along it.
        beam(&mut self.collider, edge, line, 0.05, -0.2, base + RAIL_HEIGHT_M);
    }
}

/// A rectangular bar along the whole segment, `half` wide each side of `line`.
fn beam(mesh: &mut MeshData, edge: &DeckEdge, line: f64, half: f64, low: f64, high: f64) {
    let out = [edge.out_a.x, 0.0, edge.out_a.z];
    let back = [-out[0], 0.0, -out[2]];
    let (near, far) = (line - half, line + half);
    for (p, q, n) in [
        ((near, low), (near, high), back),
        ((far, low), (far, high), out),
        ((near, high), (far, high), [0.0, 1.0, 0.0]),
        ((near, low), (far, low), [0.0, -1.0, 0.0]),
    ] {
        quad(
            mesh,
            [
                edge.at(0.0, p.0, p.1),
                edge.at(1.0, p.0, p.1),
                edge.at(1.0, q.0, q.1),
                edge.at(0.0, q.0, q.1),
            ],
            n,
        );
    }
}

/// A square upright at `t` of the segment, `dt` of it wide each side.
#[allow(clippy::too_many_arguments)]
fn upright(
    mesh: &mut MeshData,
    edge: &DeckEdge,
    t: f64,
    dt: f64,
    line: f64,
    half: f64,
    low: f64,
    high: f64,
) {
    let out = [edge.out_a.x, 0.0, edge.out_a.z];
    let along = [edge.b.x - edge.a.x, 0.0, edge.b.z - edge.a.z];
    let len = along[0].hypot(along[2]).max(1e-9);
    let along = [along[0] / len, 0.0, along[2] / len];
    let neg = |v: [f64; 3]| [-v[0], -v[1], -v[2]];
    let corner = [
        (t - dt, line - half),
        (t + dt, line - half),
        (t + dt, line + half),
        (t - dt, line + half),
    ];
    for (k, n) in [neg(out), along, out, neg(along)].into_iter().enumerate() {
        let (p, q) = (corner[k], corner[(k + 1) % 4]);
        quad(
            mesh,
            [
                edge.at(p.0, p.1, low),
                edge.at(q.0, q.1, low),
                edge.at(q.0, q.1, high),
                edge.at(p.0, p.1, high),
            ],
            n,
        );
    }
}

/// Pushes a flat quad wound so that its front faces `normal`.
fn quad(mesh: &mut MeshData, mut p: [Point3; 4], normal: [f64; 3]) {
    let u = [p[1].x - p[0].x, p[1].y - p[0].y, p[1].z - p[0].z];
    let v = [p[2].x - p[0].x, p[2].y - p[0].y, p[2].z - p[0].z];
    let cross = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    if cross[0] * normal[0] + cross[1] * normal[1] + cross[2] * normal[2] < 0.0 {
        p.swap(1, 3);
    }
    let tile = f64::from(MeshMaterial::Pavement.uv_tile_m());
    let n = [normal[0] as f32, normal[1] as f32, normal[2] as f32];
    let [a, b, c, d] = p.map(|q| Vertex {
        pos: q.to_f32_array(),
        normal: n,
        uv: if normal[1].abs() > 0.5 {
            [(q.x / tile) as f32, (q.z / tile) as f32]
        } else {
            [((q.x + q.z) / tile) as f32, (q.y / tile) as f32]
        },
    });
    mesh.push_quad(a, b, c, d);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edge() -> DeckEdge {
        DeckEdge {
            a: Point3::new(0.0, 5.0, 0.0),
            b: Point3::new(0.0, 5.0, -4.0),
            out_a: Point2::new(-1.0, 0.0),
            out_b: Point2::new(-1.0, 0.0),
            s: [0.0, 4.0],
        }
    }

    #[test]
    fn the_pavement_is_at_kerb_height_and_the_railing_on_its_outer_side() {
        let mut town = TownEdges::new("t");
        town.push(&edge(), 1.5, 0.14, 0.85);
        let top: Vec<_> = town.walk.vertices.iter().filter(|v| v.normal[1] > 0.5).collect();
        assert!(!top.is_empty() && top.iter().all(|v| (v.pos[1] - 5.14).abs() < 1e-4));
        assert!(town.railing.vertices.iter().all(|v| (-1.46..-1.34).contains(&v.pos[0])));
        let highest = town.railing.vertices.iter().map(|v| v.pos[1]).fold(0.0, f32::max);
        assert!((highest - 6.24).abs() < 1e-4, "post top at {highest}");
        assert!(town.collider.is_collision_only());
    }

    #[test]
    fn every_face_of_the_walk_is_wound_to_its_normal() {
        let mut town = TownEdges::new("t");
        town.push(&edge(), 1.5, 0.14, 0.85);
        for mesh in [&town.walk, &town.railing] {
            for t in mesh.indices.chunks(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize]);
                let u: [f32; 3] = std::array::from_fn(|k| b.pos[k] - a.pos[k]);
                let v: [f32; 3] = std::array::from_fn(|k| c.pos[k] - a.pos[k]);
                let cross = [
                    u[1] * v[2] - u[2] * v[1],
                    u[2] * v[0] - u[0] * v[2],
                    u[0] * v[1] - u[1] * v[0],
                ];
                let dot: f32 = (0..3).map(|k| cross[k] * a.normal[k]).sum();
                assert!(dot > 0.0, "{} {:?}", mesh.name, a.normal);
            }
        }
    }
}
