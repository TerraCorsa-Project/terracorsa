// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Probe of the joint between the full-quality roadway and the degraded ribbon of an exported
//! track.
//!
//! `cargo run --release -p terracorsa-pipeline --example seam_probe -- <track_dir>`
//!
//! Every border edge of the full-quality paving (`1ROAD_core_*`, `1DIRT_core_*`,
//! `1GRAVEL_core_*`) is walked every 0.25 m. From each sample the probe steps outward, away from
//! the paving, until it meets a drivable ribbon of the degraded band (`1ROAD_decor_*`,
//! `1DIRT_decor_*`, `1GRAVEL_decor_*`, `1PAVEMENT_decor_*`) within 1.5 m. Where it does, the
//! sample is a point of a seam: the horizontal gap between the paving and the ribbon and the
//! vertical step from the edge to the ribbon are what a tyre crossing it feels.

use std::collections::HashMap;
use std::path::PathBuf;

use terracorsa_ac_formats::kn5_read::visit_kn5_meshes;
use terracorsa_pipeline::audit::track_kn5_files;

const CELL: f32 = 4.0;
const SAMPLE_STEP: f32 = 0.25;
const REACH: f32 = 1.5;
const MARCH: f32 = 0.05;

fn is_full(name: &str) -> bool {
    ["1ROAD_core_", "1DIRT_core_", "1GRAVEL_core_"]
        .iter()
        .any(|p| name.starts_with(p))
}

fn is_ribbon(name: &str) -> bool {
    ["1ROAD_decor_", "1DIRT_decor_", "1GRAVEL_decor_", "1PAVEMENT_decor_"]
        .iter()
        .any(|p| name.starts_with(p))
}

#[derive(Default)]
struct Surface {
    tris: Vec<[[f32; 3]; 3]>,
    cells: HashMap<(i32, i32), Vec<u32>>,
}

impl Surface {
    fn add(&mut self, positions: &[[f32; 3]], indices: &[u32]) {
        for fan in indices.chunks_exact(3) {
            let t = [0, 1, 2].map(|k| positions.get(fan[k] as usize).copied().unwrap_or([0.0; 3]));
            let id = self.tris.len() as u32;
            let x0 = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
            let x1 = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
            let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
            let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
            self.tris.push(t);
            for cx in (x0 / CELL).floor() as i32..=(x1 / CELL).floor() as i32 {
                for cz in (z0 / CELL).floor() as i32..=(z1 / CELL).floor() as i32 {
                    self.cells.entry((cx, cz)).or_default().push(id);
                }
            }
        }
    }

    /// Highest height of the surface over `(x, z)`.
    fn height(&self, x: f32, z: f32) -> Option<f32> {
        let ids = self.cells.get(&((x / CELL).floor() as i32, (z / CELL).floor() as i32))?;
        let mut best: Option<f32> = None;
        for &id in ids {
            let [a, b, c] = self.tris[id as usize];
            let det = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let wa = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / det;
            let wb = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / det;
            let wc = 1.0 - wa - wb;
            if wa < -1e-4 || wb < -1e-4 || wc < -1e-4 {
                continue;
            }
            let y = wa * a[1] + wb * b[1] + wc * c[1];
            best = Some(best.map_or(y, |cur| cur.max(y)));
        }
        best
    }
}

fn key(p: [f32; 3]) -> [i64; 3] {
    p.map(|c| (f64::from(c) * 100.0).round() as i64)
}

/// The cell of a core ground tile from its name (`1GRASS_tile_<cx>_<cz>...`).
fn core_tile_cell(name: &str) -> Option<(i32, i32)> {
    let rest = name.strip_prefix("1GRASS_tile_")?;
    let mut parts = rest.split('_');
    let cx = parts.next()?.parse().ok()?;
    let cz = parts.next()?.parse().ok()?;
    Some((cx, cz))
}

/// How many decor-house triangles of the rings stand on a cell whose ground the core builds.
fn decor_houses_on_core_cells(dir: &std::path::Path) {
    let mut core_cells: std::collections::HashSet<(i32, i32)> = Default::default();
    // The side of a cell, from the widest core tile in plan.
    let mut cell_m: f32 = 0.0;
    let mut houses: Vec<[f32; 2]> = Vec::new();
    for file in track_kn5_files(dir) {
        // The ring tiles share the name; the core's are the ones of the corridor files.
        let ring_file = file
            .file_name()
            .is_some_and(|f| f.to_string_lossy().starts_with("terrain_mid") || f.to_string_lossy().starts_with("terrain_far"));
        visit_kn5_meshes(
            &file,
            |name| core_tile_cell(name).is_some() || name.starts_with("DECOR_bldg_"),
            |name, positions, indices| {
                if let Some(cell) = core_tile_cell(name) {
                    if ring_file {
                        return Ok(());
                    }
                    core_cells.insert(cell);
                    let (lo, hi) = positions.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |acc, p| {
                        (acc.0.min(p[0]), acc.1.max(p[0]))
                    });
                    cell_m = cell_m.max(hi - lo);
                    return Ok(());
                }
                for fan in indices.chunks_exact(3) {
                    let c = [0, 1, 2].map(|k| positions.get(fan[k] as usize).copied().unwrap_or([0.0; 3]));
                    houses.push([(c[0][0] + c[1][0] + c[2][0]) / 3.0, (c[0][2] + c[1][2] + c[2][2]) / 3.0]);
                }
                Ok(())
            },
        )
        .expect("read kn5");
    }
    // Skirts make a tile a little wider than its cell: round to the nearest 10 m.
    let cell = ((cell_m / 10.0).floor() * 10.0).max(20.0);
    let inside = houses
        .iter()
        .filter(|p| core_cells.contains(&((p[0] / cell).floor() as i32, (p[1] / cell).floor() as i32)))
        .count();
    println!(
        "decor houses: {} triangles, {} of them on {} core cells of {:.0} m",
        houses.len(),
        inside,
        core_cells.len(),
        cell
    );
}

fn main() {
    let dir = PathBuf::from(std::env::args().nth(1).expect("track dir"));
    if std::env::args().any(|a| a == "--houses") {
        decor_houses_on_core_cells(&dir);
        return;
    }
    let mut full = Surface::default();
    let mut ribbon = Surface::default();
    let mut borders: HashMap<([i64; 3], [i64; 3]), (u32, [[f32; 3]; 2])> = HashMap::new();
    for file in track_kn5_files(&dir) {
        visit_kn5_meshes(
            &file,
            |name| is_full(name) || is_ribbon(name),
            |name, positions, indices| {
                if is_ribbon(name) {
                    ribbon.add(positions, indices);
                    return Ok(());
                }
                full.add(positions, indices);
                for fan in indices.chunks_exact(3) {
                    let p = [0, 1, 2]
                        .map(|k| positions.get(fan[k] as usize).copied().unwrap_or([0.0; 3]));
                    for k in 0..3 {
                        let (a, b) = (p[k], p[(k + 1) % 3]);
                        let (ka, kb) = (key(a), key(b));
                        let k2 = if ka <= kb { (ka, kb) } else { (kb, ka) };
                        borders.entry(k2).and_modify(|e| e.0 += 1).or_insert((1, [a, b]));
                    }
                }
                Ok(())
            },
        )
        .expect("read kn5");
    }
    let mut edges: Vec<[[f32; 3]; 2]> = borders
        .values()
        .filter(|(count, _)| *count == 1)
        .map(|(_, e)| *e)
        .collect();
    edges.sort_by(|l, r| {
        (l[0][0], l[0][2], l[1][0], l[1][2])
            .partial_cmp(&(r[0][0], r[0][2], r[1][0], r[1][2]))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut samples = 0usize;
    let mut steps: Vec<(f32, f32, f32)> = Vec::new();
    let mut gaps: Vec<(f32, f32, f32)> = Vec::new();
    for [a, b] in &edges {
        let (dx, dz) = (b[0] - a[0], b[2] - a[2]);
        let len = (dx * dx + dz * dz).sqrt();
        if len < 1e-3 {
            continue;
        }
        let (nx, nz) = (-dz / len, dx / len);
        let pieces = (len / SAMPLE_STEP).ceil().max(1.0) as usize;
        for i in 0..=pieces {
            let t = i as f32 / pieces as f32;
            let (x, y, z) = (a[0] + dx * t, a[1] + (b[1] - a[1]) * t, a[2] + dz * t);
            samples += 1;
            // Outward is the side the paving does not cover.
            let side = if full.height(x + nx * 0.1, z + nz * 0.1).is_none() {
                1.0
            } else if full.height(x - nx * 0.1, z - nz * 0.1).is_none() {
                -1.0
            } else {
                continue;
            };
            // Under the edge itself a ribbon that slides under the paving is already the joint.
            let mut d = 0.0;
            while d <= REACH {
                let (px, pz) = (x + side * nx * d, z + side * nz * d);
                if let Some(yr) = ribbon.height(px, pz) {
                    let step = yr - y;
                    steps.push((step, x, z));
                    if d > 0.1 {
                        gaps.push((d, x, z));
                    }
                    break;
                }
                d += MARCH;
            }
        }
    }
    let met = steps.len();
    let mut abs: Vec<f32> = steps.iter().map(|s| s.0.abs()).collect();
    abs.sort_by(|l, r| l.partial_cmp(r).unwrap_or(std::cmp::Ordering::Equal));
    let pct = |q: f64| -> f32 {
        if abs.is_empty() {
            0.0
        } else {
            abs[((abs.len() - 1) as f64 * q).round() as usize]
        }
    };
    println!(
        "{} border samples of the full paving, {} meet a ribbon within {:.1} m",
        samples, met, REACH
    );
    println!(
        "step |ribbon - edge|: p50 {:.3} m, p95 {:.3} m, max {:.3} m; >2 cm {}, >5 cm {}, >10 cm {}",
        pct(0.5),
        pct(0.95),
        pct(1.0),
        abs.iter().filter(|s| **s > 0.02).count(),
        abs.iter().filter(|s| **s > 0.05).count(),
        abs.iter().filter(|s| **s > 0.10).count()
    );
    let down = steps.iter().filter(|s| s.0 < -0.02).count();
    let up = steps.iter().filter(|s| s.0 > 0.02).count();
    println!("ribbon below the edge by >2 cm: {down}; above by >2 cm: {up}");
    let max_gap = gaps.iter().map(|g| g.0).fold(0.0, f32::max);
    println!(
        "gaps over 10 cm between paving and ribbon: {} samples, widest {:.2} m",
        gaps.len(),
        max_gap
    );
    for (step, x, z) in steps.iter().step_by((steps.len() / 6).max(1)).take(6) {
        println!("  sample step {step:+.3} m at ({x:.1}, {z:.1})");
    }
    steps.sort_by(|l, r| r.0.abs().partial_cmp(&l.0.abs()).unwrap_or(std::cmp::Ordering::Equal));
    for (step, x, z) in steps.iter().take(8) {
        println!("  worst step {step:+.3} m at ({x:.1}, {z:.1})");
    }
    gaps.sort_by(|l, r| r.0.partial_cmp(&l.0).unwrap_or(std::cmp::Ordering::Equal));
    for (gap, x, z) in gaps.iter().take(5) {
        println!("  widest gap {gap:.2} m at ({x:.1}, {z:.1})");
    }
}
