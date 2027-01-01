// SPDX-License-Identifier: AGPL-3.0-or-later

//! `audit --walk`: every carriageway of an exported track, not only the line of the AI.
//!
//! The drivable surfaces (`1ROAD_`, `1DIRT_`, `1GRAVEL_`) are sampled on a grid of
//! [`CELL_M`], so both wheel lines of every road are walked whatever its direction. Two faults
//! are listed:
//!
//! * a **step**: along one of four directions the surface breaks by more than [`STEP_M`] between
//!   samples [`CELL_M`] apart, over the grade it carries on either side;
//! * a **wall**: a near-vertical face with collision standing over the surface with paving on
//!   both sides of it. The barriers that close a road on purpose are counted apart.

use std::collections::HashMap;
use std::path::Path;

use terracorsa_ac_formats::kn5_read::visit_kn5_meshes;

use crate::audit::track_kn5_files;

/// Side of a sample (m).
const CELL_M: f64 = 0.5;
/// Break (m) from which a step is listed.
const STEP_M: f64 = 0.03;
/// Two heights further apart than this (m) are two levels, not a step.
const LEVEL_M: f64 = 1.5;
/// Side (m) of the squares the faulty samples are grouped in.
const SITE_M: f64 = 12.0;

/// One place with a fault.
#[derive(Debug, Clone, PartialEq)]
pub struct Site {
    pub x: f64,
    pub z: f64,
    pub y: f64,
    /// Height (m) of the step, or of the wall over the surface.
    pub size_m: f64,
    /// Samples of the place with the fault.
    pub samples: usize,
    pub mesh: String,
}

/// What the walk found, worst first.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WalkReport {
    /// Drivable surface sampled (m²).
    pub paved_m2: f64,
    pub steps: Vec<Site>,
    pub walls: Vec<Site>,
    /// Walls that are road-closure barriers: meant to be there.
    pub closures: usize,
}

#[derive(Default)]
struct Grid {
    /// `(height, mesh)` of each level of a cell: the highest surface of the level.
    cells: HashMap<(i32, i32), Vec<(f32, u32)>>,
    names: Vec<String>,
}

impl Grid {
    fn add(&mut self, name: &str, positions: &[[f32; 3]], indices: &[u32]) {
        let id = self.names.len() as u32;
        self.names.push(name.to_string());
        for tri in indices.chunks_exact(3) {
            let t = [0, 1, 2].map(|k| {
                let p = positions.get(tri[k] as usize).copied().unwrap_or([0.0; 3]);
                p.map(f64::from)
            });
            self.raster(&t, id);
        }
    }

    /// Samples the triangle at the centres of the cells it covers.
    fn raster(&mut self, t: &[[f64; 3]; 3], id: u32) {
        let [a, b, c] = *t;
        let det = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
        if det.abs() < 1e-7 {
            return;
        }
        let lo = |k: usize| a[k].min(b[k]).min(c[k]);
        let hi = |k: usize| a[k].max(b[k]).max(c[k]);
        let first = |v: f64| (v / CELL_M - 0.5).ceil() as i32;
        let last = |v: f64| (v / CELL_M - 0.5).floor() as i32;
        for i in first(lo(0))..=last(hi(0)) {
            for j in first(lo(2))..=last(hi(2)) {
                let (x, z) = ((f64::from(i) + 0.5) * CELL_M, (f64::from(j) + 0.5) * CELL_M);
                let wa = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / det;
                let wb = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / det;
                let wc = 1.0 - wa - wb;
                if wa < -1e-6 || wb < -1e-6 || wc < -1e-6 {
                    continue;
                }
                let y = (wa * a[1] + wb * b[1] + wc * c[1]) as f32;
                let levels = self.cells.entry((i, j)).or_default();
                match levels
                    .iter_mut()
                    .find(|l| f64::from((l.0 - y).abs()) < LEVEL_M)
                {
                    Some(level) => {
                        if y > level.0 {
                            *level = (y, id);
                        }
                    }
                    None => levels.push((y, id)),
                }
            }
        }
    }

    /// Forgets the surfaces that lie right under the ones of `cover`.
    fn leave_out_under(&mut self, cover: &Grid) {
        for (cell, levels) in &cover.cells {
            if let Some(own) = self.cells.get_mut(cell) {
                own.retain(|l| {
                    !levels.iter().any(|c| c.0 > l.0 && f64::from(c.0 - l.0) < LEVEL_M)
                });
            }
        }
    }

    /// The surface of the cell on the level of `y`.
    fn near(&self, cell: (i32, i32), y: f32) -> Option<(f32, u32)> {
        self.cells
            .get(&cell)?
            .iter()
            .copied()
            .filter(|l| f64::from((l.0 - y).abs()) < LEVEL_M)
            .min_by(|a, b| (a.0 - y).abs().total_cmp(&(b.0 - y).abs()))
    }

    fn height_at(&self, x: f64, z: f64, y: f32) -> Option<f32> {
        let cell = ((x / CELL_M).floor() as i32, (z / CELL_M).floor() as i32);
        self.near(cell, y).map(|l| l.0)
    }
}

/// The break between a cell and the next one in direction `d`: what is left of their difference
/// once the grade on each side of the pair is taken off. `None` without paving all along.
fn break_at(grid: &Grid, cell: (i32, i32), y: f32, d: (i32, i32)) -> Option<f32> {
    let at = |k: i32, from: f32| grid.near((cell.0 + d.0 * k, cell.1 + d.1 * k), from);
    let next = at(1, y)?.0;
    let before = at(-1, y)?.0;
    let after = at(2, next)?.0;
    let here = next - y;
    let (g0, g1) = (y - before, after - next);
    // A step stands out from the grades of both sides; a change of grade matches one of them.
    Some((here - g0).abs().min((here - g1).abs()))
}

/// Samples of faults grouped in squares, the worst sample of each standing for it.
#[derive(Default)]
struct Sites(HashMap<(i64, i64), Site>);

impl Sites {
    fn add(&mut self, x: f64, z: f64, y: f64, size_m: f64, mesh: &str) {
        let key = ((x / SITE_M).floor() as i64, (z / SITE_M).floor() as i64);
        let site = self.0.entry(key).or_insert_with(|| Site {
            x,
            z,
            y,
            size_m,
            samples: 0,
            mesh: mesh.to_string(),
        });
        site.samples += 1;
        if size_m > site.size_m {
            (site.x, site.z, site.y, site.size_m) = (x, z, y, size_m);
            site.mesh = mesh.to_string();
        }
    }

    fn sorted(self) -> Vec<Site> {
        let mut out: Vec<Site> = self.0.into_values().collect();
        out.sort_by(|a, b| {
            b.size_m
                .total_cmp(&a.size_m)
                .then(a.x.total_cmp(&b.x))
                .then(a.z.total_cmp(&b.z))
        });
        out
    }
}

/// A road to drive on. The gravel of the ground tiles (`1GRAVEL_tile_`) is field, not road.
fn is_surface(name: &str) -> bool {
    !name.starts_with("1GRAVEL_tile_")
        && ["1ROAD", "1DIRT", "1GRAVEL"]
            .iter()
            .any(|p| name.starts_with(p))
}

/// The kerb and the top of a traffic island. The asphalt goes on under them, out of reach.
fn is_island(name: &str) -> bool {
    name.starts_with("1PAVEMENT_island_")
}

/// A mesh with collision that is not a surface to drive on, to be looked at as a wall.
fn is_wall(name: &str) -> bool {
    name.starts_with("1WALL")
}

/// Walks every carriageway of the track in `dir`.
pub fn walk(dir: &Path) -> Result<WalkReport, String> {
    let files = track_kn5_files(dir);
    if files.is_empty() {
        return Err(format!("No .kn5 found in {}", dir.display()));
    }
    let mut grid = Grid::default();
    let mut islands = Grid::default();
    let mut walls: Vec<(String, Vec<[[f64; 3]; 3]>)> = Vec::new();
    for file in &files {
        visit_kn5_meshes(
            file,
            |name| is_surface(name) || is_wall(name) || is_island(name),
            |name, positions, indices| {
                if is_island(name) {
                    islands.add(name, positions, indices);
                    return Ok(());
                }
                if is_surface(name) {
                    grid.add(name, positions, indices);
                    return Ok(());
                }
                let tris = indices
                    .chunks_exact(3)
                    .map(|tri| {
                        [0, 1, 2].map(|k| {
                            positions
                                .get(tri[k] as usize)
                                .copied()
                                .unwrap_or([0.0; 3])
                                .map(f64::from)
                        })
                    })
                    .collect();
                walls.push((name.to_string(), tris));
                Ok(())
            },
        )
        .map_err(|e| format!("{}: {e}", file.display()))?;
    }

    grid.leave_out_under(&islands);

    let mut report = WalkReport::default();
    let mut steps = Sites::default();
    let mut keys: Vec<(i32, i32)> = grid.cells.keys().copied().collect();
    keys.sort_unstable();
    for &cell in &keys {
        for &(y, mesh) in &grid.cells[&cell] {
            report.paved_m2 += CELL_M * CELL_M;
            for d in [(1, 0), (0, 1), (1, 1), (1, -1)] {
                let Some(step) = break_at(&grid, cell, y, d) else {
                    continue;
                };
                if f64::from(step) > STEP_M {
                    steps.add(
                        (f64::from(cell.0) + 0.5) * CELL_M,
                        (f64::from(cell.1) + 0.5) * CELL_M,
                        f64::from(y),
                        f64::from(step),
                        &grid.names[mesh as usize],
                    );
                }
            }
        }
    }
    report.steps = steps.sorted();

    let mut standing = Sites::default();
    let mut closures = Sites::default();
    for (name, tris) in &walls {
        let closure = name.starts_with("1WALL_barrier");
        for t in tris {
            wall_samples(&grid, t, |x, z, y, over| {
                if closure {
                    closures.add(x, z, y, over, name);
                } else {
                    standing.add(x, z, y, over, name);
                }
            });
        }
    }
    report.walls = standing.sorted();
    report.closures = closures.sorted().len();
    Ok(report)
}

/// Calls `found(x, z, y, height over the surface)` for the points of a near-vertical face that
/// stand in a carriageway.
fn wall_samples(grid: &Grid, t: &[[f64; 3]; 3], mut found: impl FnMut(f64, f64, f64, f64)) {
    let [a, b, c] = *t;
    let e = |p: [f64; 3], q: [f64; 3]| [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
    let (u, v) = (e(a, b), e(a, c));
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    let flat = (n[0] * n[0] + n[2] * n[2]).sqrt();
    if len < 1e-6 || n[1].abs() > 0.4 * len || flat < 1e-9 {
        return;
    }
    let across = [n[0] / flat, n[2] / flat];
    // Points over the face, a quarter of a metre apart.
    let longest = [(a, b), (b, c), (c, a)]
        .iter()
        .map(|(p, q)| ((q[0] - p[0]) * (q[0] - p[0]) + (q[2] - p[2]) * (q[2] - p[2])).sqrt())
        .fold(0.0, f64::max);
    let parts = (longest / 0.25).ceil().clamp(1.0, 200.0) as usize;
    let top = a[1].max(b[1]).max(c[1]);
    let bottom = a[1].min(b[1]).min(c[1]);
    for i in 0..=parts {
        for j in 0..=(parts - i) {
            let (wa, wb) = (i as f64 / parts as f64, j as f64 / parts as f64);
            let wc = 1.0 - wa - wb;
            let p = [0, 1, 2].map(|k| wa * a[k] + wb * b[k] + wc * c[k]);
            // Paving on both sides of the face, on one level.
            let side = |s: f64| {
                grid.height_at(p[0] + across[0] * s, p[2] + across[1] * s, p[1] as f32)
                    .map(f64::from)
            };
            let (Some(left), Some(right)) = (side(0.8), side(-0.8)) else {
                continue;
            };
            if (left - right).abs() > 0.4 {
                continue;
            }
            // And past both ends of it: the wall between two houses that comes out flush with the
            // paving of the street is not in the street.
            let past = |s: f64| {
                grid.height_at(p[0] - across[1] * s, p[2] + across[0] * s, p[1] as f32).is_some()
            };
            if !(past(0.5) && past(-0.5)) {
                continue;
            }
            let road = 0.5 * (left + right);
            // The face has to cross the height of a wheel or a bumper here.
            if top > road + 0.015 && bottom < road + 1.0 && p[1] > road + 0.015 && p[1] < road + 1.0
            {
                found(p[0], p[2], road, p[1] - road);
            }
        }
    }
}

impl WalkReport {
    /// The report as text, `limit` places of each kind.
    pub fn page(&self, limit: usize) -> String {
        let mut out = format!(
            "Calzada recorrida: {:.0} m² · escalones: {} sitios · paredes en la calzada: {} \
             sitios · cierres de carretera sobre asfalto: {}\n",
            self.paved_m2,
            self.steps.len(),
            self.walls.len(),
            self.closures
        );
        for (title, list) in [("Escalones", &self.steps), ("Paredes", &self.walls)] {
            out.push_str(&format!("{title}:\n"));
            for s in list.iter().take(limit) {
                out.push_str(&format!(
                    "  {:6.1} cm  x {:8.1}  z {:8.1}  y {:7.2}  {:5} muestras  {}\n",
                    s.size_m * 100.0,
                    s.x,
                    s.z,
                    s.y,
                    s.samples,
                    s.mesh
                ));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad(x0: f32, x1: f32, y0: f32, y1: f32) -> ([[f32; 3]; 4], [u32; 6]) {
        (
            [[x0, y0, 0.0], [x1, y1, 0.0], [x1, y1, 6.0], [x0, y0, 6.0]],
            [0, 1, 2, 0, 2, 3],
        )
    }

    fn worst(parts: &[([[f32; 3]; 4], [u32; 6])]) -> f32 {
        let mut grid = Grid::default();
        for (p, i) in parts {
            grid.add("1ROAD_t", p, i);
        }
        let mut worst = 0.0_f32;
        for (&cell, levels) in &grid.cells {
            for &(y, _) in levels {
                if let Some(step) = break_at(&grid, cell, y, (1, 0)) {
                    worst = worst.max(step);
                }
            }
        }
        worst
    }

    #[test]
    fn a_step_is_found_and_a_change_of_grade_is_not() {
        let flat = quad(0.0, 10.0, 0.0, 0.0);
        assert!(worst(&[flat, quad(10.0, 20.0, 0.1, 0.1)]) > 0.09);
        assert!(worst(&[flat, quad(10.0, 20.0, 0.0, 1.0)]) < 0.03);
        assert!(worst(&[quad(0.0, 20.0, 0.0, 2.0)]) < 0.001);
    }

    #[test]
    fn the_asphalt_under_an_island_is_not_walked() {
        let (mut grid, mut island) = (Grid::default(), Grid::default());
        let (p, i) = quad(0.0, 20.0, 0.0, 0.0);
        grid.add("1ROAD_t", &p, &i);
        let (p, i) = quad(8.0, 12.0, 0.15, 0.15);
        island.add("1PAVEMENT_island_top_1", &p, &i);
        grid.leave_out_under(&island);
        assert_eq!(grid.height_at(10.2, 3.2, 0.0), None);
        assert_eq!(grid.height_at(4.2, 3.2, 0.0), Some(0.0));
    }

    #[test]
    fn a_face_across_the_road_is_found_and_one_below_it_is_not() {
        let mut grid = Grid::default();
        let (p, i) = quad(0.0, 20.0, 0.0, 0.0);
        grid.add("1ROAD_t", &p, &i);
        let hits = |top: f64| {
            let mut n = 0;
            let t = [[10.0, -1.0, 0.0], [10.0, -1.0, 6.0], [10.0, top, 3.0]];
            wall_samples(&grid, &t, |_, _, _, _| n += 1);
            n
        };
        assert!(hits(0.12) > 0);
        assert_eq!(hits(-0.1), 0);
        // The end of a wall that stops at the edge of the paving.
        let mut at_the_edge = 0;
        let end = [[10.0, -1.0, -6.0], [10.0, -1.0, 0.2], [10.0, 3.0, 0.2]];
        wall_samples(&grid, &end, |_, _, _, _| at_the_edge += 1);
        assert_eq!(at_the_edge, 0);
    }
}
