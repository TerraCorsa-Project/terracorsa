//! Vertex normals of the paved surfaces of a tile.
//!
//! The ground, the carriageway and the deck of a bridge share the vertices of one plan mesh, and
//! smoothing over all of its triangles lends the road the slope of whatever hangs from its edge.
//! Under a deck that is the whole valley: the last metres of paving came out with normals lying
//! almost flat, drawn as a black band across the road. Paving is lit by paving only.

use super::plan::SurfaceClass;

/// Normals for the carriageway, the shoulder and the deck: the average of the paved triangles
/// meeting at each vertex, steps left out. `deck` carries the road height over a bridge, where
/// `positions` is the ground under it. A vertex with no paved triangle keeps `fallback`.
pub(super) fn road_normals(
    triangles: &[[u32; 3]],
    classes: &[Option<SurfaceClass>],
    positions: &[[f32; 3]],
    deck: Option<&[[f32; 3]]>,
    fallback: &[[f32; 3]],
    is_step: fn([[f32; 3]; 3]) -> bool,
    up_normal: fn([[f32; 3]; 3]) -> [f32; 3],
) -> Vec<[f32; 3]> {
    let mut sum = vec![[0.0f32; 3]; positions.len()];
    for (tri, class) in triangles.iter().zip(classes) {
        let at = match class {
            Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder) => positions,
            Some(SurfaceClass::Deck) => deck.unwrap_or(positions),
            _ => continue,
        };
        let corners = tri.map(|i| at[i as usize]);
        if is_step(corners) {
            continue;
        }
        let n = up_normal(corners);
        for &i in tri {
            for k in 0..3 {
                sum[i as usize][k] += n[k];
            }
        }
    }
    sum.iter()
        .zip(fallback)
        .map(|(n, other)| {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if len > 1e-9 {
                [n[0] / len, n[1] / len, n[2] / len]
            } else {
                *other
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn up(p: [[f32; 3]; 3]) -> [f32; 3] {
        let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
        let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let s = if n[1] < 0.0 { -1.0 } else { 1.0 };
        [s * n[0], s * n[1], s * n[2]]
    }

    fn step(p: [[f32; 3]; 3]) -> bool {
        let n = up(p);
        n[1] / (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9) < 0.5
    }

    /// A level road on a deck: the ground under it drops into the valley, and none of that may
    /// reach the normals of the paving.
    #[test]
    fn the_valley_under_a_deck_does_not_tilt_its_paving() {
        // Vertices 0 and 1 on the abutment, 2 out over the valley, 3 on the verge below.
        let ground = [[0.0, 5.0, 0.0], [0.0, 5.0, 4.0], [3.0, 0.0, 0.0], [1.0, 1.0, -2.0]];
        let deck = [[0.0, 5.0, 0.0], [0.0, 5.0, 4.0], [3.0, 5.0, 0.0], [1.0, 1.0, -2.0]];
        let triangles = [[0, 1, 2], [0, 2, 3]];
        let classes = [Some(SurfaceClass::Deck), Some(SurfaceClass::Verge)];
        let fallback = [[1.0, 0.0, 0.0]; 4];
        let normals =
            road_normals(&triangles, &classes, &ground, Some(&deck), &fallback, step, up);
        for n in &normals[..3] {
            assert!(n[1] > 0.999, "normal {n:?}");
        }
        assert_eq!(normals[3], fallback[3]);
    }
}
