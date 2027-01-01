// SPDX-License-Identifier: AGPL-3.0-or-later

//! Graded resolution of the ground around the road.
//!
//! One grid step for the whole corridor draws the verge, the ditch and the foot of a cut with the
//! same facets as a hillside a hundred metres away, which is the first thing the driver notices:
//! straight polygon edges where the ground meets the shoulder and a silhouette made of large
//! triangles. The ground is refined towards the road instead, in bands, and a coarse step is kept
//! outside them so the triangle budget stays where it was.
//!
//! The band of a point comes from a coarse field of the distance to the nearest carriageway edge.
//! The field is built once per scene and sampled bilinearly, so the answer is a smooth function of
//! the position: two tiles that share an edge ask for the same step at the same midpoint and split
//! it the same way, and no crack can open between them.

use crate::types::Point2;

/// Lateral distance (m) from the carriageway edge out to which the ground keeps the finest step:
/// the gravel edge, the ditch and the first metre of the slope.
pub const FINE_REACH_M: f64 = 6.0;
/// Lateral distance (m) out to which the ground keeps the intermediate step. Past it the hills are
/// far enough from the road that the base step of the corridor does not read as facets.
pub const GRADE_REACH_M: f64 = 200.0;
/// Levels of halving of the base step next to the shoulder: with a 5 m corridor the ground there
/// is a 1,25 m grid, which is what draws the gravel edge, the ditch and its outer lip.
pub const FINE_LEVELS: u32 = 2;
/// Levels of halving over the rest of the graded band: 2,5 m with a 5 m corridor, the square grid
/// a hand-made track of the same road uses over the verge and the first slope.
pub const MEDIUM_LEVELS: u32 = 1;
/// An edge has to be this much longer than the step of its band before it is split.
///
/// Halving is what keeps the mesh watertight, and the diagonal of a square cell is 1,41 times its
/// side: without this margin every cell whose side already sits on the step would split again just
/// to halve its diagonal, which doubles the triangles of a band without making it any finer.
pub const SPLIT_RATIO: f64 = 1.45;
/// Cell (m) of the distance field. The field only decides band boundaries, so a coarse cell is
/// enough and keeps the whole box in a couple of megabytes.
pub const FIELD_CELL_M: f64 = 8.0;
/// Value stored for the carriageway edge itself, in metres. Inside the asphalt the distance is
/// negative —a point three metres inside a six-metre road is minus three— and storing it with a
/// bias keeps the field a straight line across the edge, which is what makes the interpolation
/// between two nodes land on the real distance instead of on the average of two clamped values.
const FIELD_BIAS_M: f64 = 32.0;
/// Node value at which the field saturates (m): anything further away is out of every band.
const FIELD_MAX_M: f64 = 255.0 - FIELD_BIAS_M;

/// Distance from every point of the ground to the nearest carriageway edge, sampled on a coarse
/// square grid and clamped at [`FIELD_MAX_M`] metres.
///
/// The mesh generator asks it for the step an edge of the terrain should have. It is built from
/// the road segments in the order the scene solved them, so the field is the same on every run.
#[derive(Debug, Clone, PartialEq)]
pub struct RoadDistanceField {
    origin: Point2,
    cell_m: f64,
    cols: usize,
    rows: usize,
    /// Distance in metres to the nearest carriageway edge, row-major, saturating at the cap.
    nodes: Vec<u8>,
}

impl RoadDistanceField {
    /// Builds the field over `rect` (`[x_min, z_min, x_max, z_max]`) from the road segments given
    /// as `(start, end, half_width)`.
    pub fn new(rect: [f64; 4], cell_m: f64, roads: impl IntoIterator<Item = (Point2, Point2, f64)>) -> Self {
        let cell = if cell_m.is_finite() && cell_m > 0.0 {
            cell_m
        } else {
            FIELD_CELL_M
        };
        let width = (rect[2] - rect[0]).max(0.0);
        let depth = (rect[3] - rect[1]).max(0.0);
        let cols = ((width / cell).ceil() as usize)
            .saturating_add(1)
            .clamp(2, 1 << 14);
        let rows = ((depth / cell).ceil() as usize)
            .saturating_add(1)
            .clamp(2, 1 << 14);
        let origin = Point2::new(rect[0], rect[1]);
        let mut field = Self {
            origin,
            cell_m: cell,
            cols,
            rows,
            nodes: vec![u8::MAX; cols * rows],
        };
        let reach = FIELD_MAX_M;
        let (x_max, z_max) = (
            origin.x + (cols - 1) as f64 * cell,
            origin.z + (rows - 1) as f64 * cell,
        );
        for (a, b, half_width) in roads {
            let half_width = if half_width.is_finite() {
                half_width.max(0.0)
            } else {
                0.0
            };
            let lo_x = (a.x.min(b.x) - reach - cell).max(origin.x);
            let hi_x = (a.x.max(b.x) + reach + cell).min(x_max);
            let lo_z = (a.z.min(b.z) - reach - cell).max(origin.z);
            let hi_z = (a.z.max(b.z) + reach + cell).min(z_max);
            if hi_x < lo_x || hi_z < lo_z {
                continue;
            }
            let ix0 = ((lo_x - origin.x) / cell).floor().max(0.0) as usize;
            let ix1 = (((hi_x - origin.x) / cell).ceil() as usize).min(cols - 1);
            let iz0 = ((lo_z - origin.z) / cell).floor().max(0.0) as usize;
            let iz1 = (((hi_z - origin.z) / cell).ceil() as usize).min(rows - 1);
            for iz in iz0..=iz1 {
                let z = origin.z + iz as f64 * cell;
                for ix in ix0..=ix1 {
                    let x = origin.x + ix as f64 * cell;
                    let distance = point_segment_distance(Point2::new(x, z), a, b) - half_width;
                    let value = (distance + FIELD_BIAS_M).clamp(0.0, 255.0) as u8;
                    let slot = iz * cols + ix;
                    if value < field.nodes[slot] {
                        field.nodes[slot] = value;
                    }
                }
            }
        }
        field
    }

    /// Distance (m) from `(x, z)` to the nearest carriageway edge, interpolated between nodes.
    ///
    /// Points outside the rect report infinity: they are past the graded band by construction.
    pub fn distance_m(&self, x: f64, z: f64) -> f64 {
        if self.nodes.is_empty() || !x.is_finite() || !z.is_finite() {
            return f64::INFINITY;
        }
        let fx = (x - self.origin.x) / self.cell_m;
        let fz = (z - self.origin.z) / self.cell_m;
        // Fuera de la caja no hay campo: el rectángulo del terreno lleva al menos 200 m de margen
        // sobre las vías, así que ahí fuera no hay banda fina que pedir y devolver la distancia
        // del borde dejaría afinadas las losetas que se salen del rectángulo.
        if fx < 0.0 || fz < 0.0 || fx > (self.cols - 1) as f64 || fz > (self.rows - 1) as f64 {
            return f64::INFINITY;
        }
        let ix = (fx.floor() as usize).min(self.cols.saturating_sub(2));
        let iz = (fz.floor() as usize).min(self.rows.saturating_sub(2));
        let tx = fx - ix as f64;
        let tz = fz - iz as f64;
        let at = |dx: usize, dz: usize| -> f64 {
            f64::from(self.nodes[(iz + dz) * self.cols + ix + dx])
        };
        let near = at(0, 0) + (at(1, 0) - at(0, 0)) * tx;
        let far = at(0, 1) + (at(1, 1) - at(0, 1)) * tx;
        (near + (far - near) * tz - FIELD_BIAS_M).max(0.0)
    }

    /// Levels of halving the ground asks for at `(x, z)`: 2 next to the shoulder, 1 over the rest
    /// of the graded band and 0 (the base step) beyond it.
    pub fn levels_at(&self, x: f64, z: f64) -> u32 {
        let distance = self.distance_m(x, z);
        if distance <= FINE_REACH_M {
            FINE_LEVELS
        } else if distance <= GRADE_REACH_M {
            MEDIUM_LEVELS
        } else {
            0
        }
    }

    /// Step (m) the ground should use at `(x, z)`, from the base step of the corridor.
    pub fn target_step_m(&self, x: f64, z: f64, base_step_m: f64) -> f64 {
        if !(base_step_m.is_finite() && base_step_m > 0.0) {
            return base_step_m;
        }
        let levels = self.levels_at(x, z);
        base_step_m / f64::from(1_u32 << levels)
    }
}

/// Distance (m) from `p` to the segment `a`–`b` in plan.
fn point_segment_distance(p: Point2, a: Point2, b: Point2) -> f64 {
    let ab = b - a;
    let length_sq = ab.dot(ab);
    if length_sq <= 1e-12 {
        return p.dist(a);
    }
    let t = ((p - a).dot(ab) / length_sq).clamp(0.0, 1.0);
    p.dist(a.lerp(b, t))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight_west_east(length_m: f64) -> Vec<(Point2, Point2, f64)> {
        let mut out = Vec::new();
        let mut x = 0.0;
        while x < length_m {
            out.push((
                Point2::new(x, 0.0),
                Point2::new(x + 4.0, 0.0),
                3.0,
            ));
            x += 4.0;
        }
        out
    }

    fn field(length_m: f64) -> RoadDistanceField {
        RoadDistanceField::new(
            [-60.0, -400.0, length_m + 60.0, 400.0],
            FIELD_CELL_M,
            straight_west_east(length_m),
        )
    }

    #[test]
    fn the_field_measures_the_distance_to_the_carriageway_edge() {
        let field = field(400.0);
        assert!(field.distance_m(200.0, 3.0) <= 1.5, "sobre el borde del firme");
        assert!(field.distance_m(200.0, 6.0) >= 2.0 && field.distance_m(200.0, 6.0) <= 4.0);
        assert!(field.distance_m(200.0, 30.0) >= 26.0 && field.distance_m(200.0, 30.0) <= 28.0);
        assert!(field.distance_m(200.0, 120.0) >= 116.0);
        assert!(field.distance_m(200.0, 1.0) <= 0.5, "dentro del firme no hay distancia");
    }

    #[test]
    fn the_step_is_fine_at_the_shoulder_medium_on_the_slope_and_base_far_away() {
        let field = field(400.0);
        let base = 5.0;
        assert_eq!(field.target_step_m(200.0, 4.0, base), base / 4.0);
        assert_eq!(field.target_step_m(200.0, 20.0, base), base / 2.0);
        assert_eq!(field.target_step_m(200.0, 120.0, base), base / 2.0);
        assert_eq!(field.target_step_m(200.0, 320.0, base), base);
        // Las bandas salen del paso base: un corredor más grueso las baja con él.
        let coarse_base = 3.0;
        assert_eq!(field.target_step_m(200.0, 4.0, coarse_base), coarse_base / 4.0);
        assert_eq!(field.target_step_m(200.0, 120.0, coarse_base), coarse_base / 2.0);
    }

    #[test]
    fn a_cell_that_already_sits_on_its_step_is_not_split_again_for_its_diagonal() {
        // El afinado parte aristas, y la diagonal de una celda cuadrada mide 1,41 veces su lado:
        // con un margen menor que eso cada celda afinada se partiría otra vez solo para bajar la
        // diagonal, y la banda gastaría el doble de triángulos sin ganar detalle.
        assert!(SPLIT_RATIO > std::f64::consts::SQRT_2);
        assert!(SPLIT_RATIO < 1.6, "el margen no puede dejar aristas de más del 60 % del paso");
    }

    #[test]
    fn the_step_never_goes_finer_than_the_base_step_of_the_scene() {
        let field = field(400.0);
        for base in [0.5_f64, 1.0, 3.0] {
            for z in [1.0, 10.0, 60.0, 300.0] {
                assert!(field.target_step_m(200.0, z, base) <= base);
            }
        }
    }

    #[test]
    fn the_bands_are_a_smooth_function_of_the_position_so_neighbours_agree() {
        // Dos puntos a un milímetro a cada lado de una linde de baldosa piden el mismo paso: la
        // decisión no depende de la baldosa que pregunta, solo del punto.
        let field = field(400.0);
        for x in [100.0_f64, 100.001] {
            for z in [-30.0, 3.0, 60.0] {
                let step = field.target_step_m(x, z, 5.0);
                let mirrored = field.target_step_m(x - 0.0005, z, 5.0);
                assert!(
                    (step - mirrored).abs() < 1e-9,
                    "el paso cambia con la baldosa: {step} frente a {mirrored}"
                );
            }
        }
    }

    #[test]
    fn a_field_without_roads_keeps_the_base_step_everywhere() {
        let empty = RoadDistanceField::new([0.0, 0.0, 100.0, 100.0], FIELD_CELL_M, Vec::new());
        assert_eq!(empty.target_step_m(50.0, 50.0, 7.0), 7.0);
    }
}
