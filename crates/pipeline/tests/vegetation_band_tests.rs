// SPDX-License-Identifier: AGPL-3.0-or-later

//! Measuring rig for the vegetation of an exported stage: how many trees and mats reach the verge,
//! how tall they are and what they cost in triangles and draw calls within 200 m of the road.
//!
//! It reads an already built track folder (its `.kn5` files and `ai/fast_lane.ai`), so it needs no
//! network and no rebuild. The test is `#[ignore]`d because it points at a real folder; run it with
//!
//! ```text
//! VEG_TRACK_DIR=/d/Temp/some_track cargo test --release -p terracorsa-pipeline \
//!     --test vegetation_band_tests -- --ignored --nocapture
//! ```
//!
//! A tree is read from its billboard: every tree of an `LOD1` or `far` mesh is a fixed block of
//! vertices, so the centroid of the block is its trunk and the extent of the block its height.

use std::path::Path;

use terracorsa_ac_formats::kn5_read::visit_kn5_meshes;

/// Vertices one billboard tree carries in the `.kn5` (a star of four planes plus its lid).
const VERTICES_PER_TREE: usize = 40;

/// Radii (m) of the profile the rig prints.
const RADII: [f64; 4] = [50.0, 150.0, 200.0, 500.0];

/// Height (m) up to which a plant is a mat of undergrowth and not a tree.
const MAT_MAX_HEIGHT_M: f32 = 1.6;

/// Coarse field of distances to the route, so a mesh of hundreds of trees is measured without
/// walking the whole AI line for every vertex.
struct DistanceField {
    x0: f64,
    z0: f64,
    cell_m: f64,
    cols: usize,
    rows: usize,
    dist_m: Vec<f32>,
}

impl DistanceField {
    fn from_points(points: &[[f64; 2]], pad_m: f64, cell_m: f64) -> Option<Self> {
        let first = points.first()?;
        let (mut min_x, mut max_x, mut min_z, mut max_z) = (first[0], first[0], first[1], first[1]);
        for p in points {
            min_x = min_x.min(p[0]);
            max_x = max_x.max(p[0]);
            min_z = min_z.min(p[1]);
            max_z = max_z.max(p[1]);
        }
        let x0 = min_x - pad_m;
        let z0 = min_z - pad_m;
        let cols = (((max_x + pad_m - x0) / cell_m).ceil() as usize + 1).clamp(2, 4096);
        let rows = (((max_z + pad_m - z0) / cell_m).ceil() as usize + 1).clamp(2, 4096);
        let mut dist_m = vec![f32::MAX / 4.0; cols * rows];
        for pair in points.windows(2) {
            let len = ((pair[1][0] - pair[0][0]).powi(2) + (pair[1][1] - pair[0][1]).powi(2)).sqrt();
            let pieces = (len / (cell_m * 0.5)).ceil().max(1.0) as usize;
            for k in 0..=pieces {
                let t = k as f64 / pieces as f64;
                let x = pair[0][0] + (pair[1][0] - pair[0][0]) * t;
                let z = pair[0][1] + (pair[1][1] - pair[0][1]) * t;
                let col = (((x - x0) / cell_m).round() as isize).clamp(0, cols as isize - 1) as usize;
                let row = (((z - z0) / cell_m).round() as isize).clamp(0, rows as isize - 1) as usize;
                dist_m[row * cols + col] = 0.0;
            }
        }
        let step = cell_m as f32;
        let diag = step * std::f32::consts::SQRT_2;
        for row in 0..rows {
            for col in 0..cols {
                let here = row * cols + col;
                let mut best = dist_m[here];
                if col > 0 {
                    best = best.min(dist_m[here - 1] + step);
                }
                if row > 0 {
                    best = best.min(dist_m[here - cols] + step);
                    if col > 0 {
                        best = best.min(dist_m[here - cols - 1] + diag);
                    }
                    if col + 1 < cols {
                        best = best.min(dist_m[here - cols + 1] + diag);
                    }
                }
                dist_m[here] = best;
            }
        }
        for row in (0..rows).rev() {
            for col in (0..cols).rev() {
                let here = row * cols + col;
                let mut best = dist_m[here];
                if col + 1 < cols {
                    best = best.min(dist_m[here + 1] + step);
                }
                if row + 1 < rows {
                    best = best.min(dist_m[here + cols] + step);
                    if col + 1 < cols {
                        best = best.min(dist_m[here + cols + 1] + diag);
                    }
                    if col > 0 {
                        best = best.min(dist_m[here + cols - 1] + diag);
                    }
                }
                dist_m[here] = best;
            }
        }
        Some(Self {
            x0,
            z0,
            cell_m,
            cols,
            rows,
            dist_m,
        })
    }

    fn at(&self, x: f64, z: f64) -> f64 {
        let col = (((x - self.x0) / self.cell_m).round() as isize).clamp(0, self.cols as isize - 1)
            as usize;
        let row = (((z - self.z0) / self.cell_m).round() as isize).clamp(0, self.rows as isize - 1)
            as usize;
        f64::from(self.dist_m[row * self.cols + col])
    }
}

#[test]
#[ignore = "reads a real exported track; run by hand with VEG_TRACK_DIR"]
fn vegetation_of_an_exported_stage() {
    let Ok(dir) = std::env::var("VEG_TRACK_DIR") else {
        panic!("set VEG_TRACK_DIR to a built track folder");
    };
    let dir = Path::new(&dir);
    let ai_path = dir.join("ai").join("fast_lane.ai");
    let ai = terracorsa_ac_formats::read_ai_file(&ai_path).expect("fast_lane.ai");
    let route: Vec<[f64; 2]> = ai
        .points
        .iter()
        .map(|p| [f64::from(p.x), f64::from(p.z)])
        .collect();
    let mut length_m = 0.0_f64;
    for pair in route.windows(2) {
        length_m += (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
    }
    let field = DistanceField::from_points(&route, 400.0, 16.0).expect("distance field");

    let mut wood = [0usize; RADII.len()];
    let mut scrub = [0usize; RADII.len()];
    let mut heights: Vec<f32> = Vec::new();
    let (mut triangles_200, mut draw_calls_200, mut triangles_all) = (0usize, 0usize, 0usize);
    let (mut triangles_200_lod0, mut draw_calls_200_lod0) = (0usize, 0usize);

    let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(dir)
        .expect("track folder")
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|path| path.extension().is_some_and(|ext| ext == "kn5"))
        .collect();
    files.sort();
    for path in &files {
        visit_kn5_meshes(
            path,
            |name| name.starts_with("TREE_") || name.starts_with("1WALL_tree"),
            |name, positions, indices| {
                let triangles = indices.len() / 3;
                triangles_all += triangles;
                let mut nearest = f64::INFINITY;
                for vertex in positions.iter().step_by(6) {
                    nearest = nearest.min(field.at(f64::from(vertex[0]), f64::from(vertex[2])));
                }
                if nearest <= 200.0 {
                    triangles_200 += triangles;
                    draw_calls_200 += 1;
                    if name.ends_with("_lod0") {
                        triangles_200_lod0 += triangles;
                        draw_calls_200_lod0 += 1;
                    }
                }
                // Every tree of an LOD1 or far mesh is a fixed block of vertices.
                let billboards = (name.ends_with("_lod1") || name.ends_with("_far"))
                    && positions.len() >= VERTICES_PER_TREE;
                if billboards {
                    for block in positions.chunks(VERTICES_PER_TREE) {
                        if block.len() < VERTICES_PER_TREE {
                            continue;
                        }
                        let count = block.len() as f32;
                        let cx = block.iter().map(|v| v[0]).sum::<f32>() / count;
                        let cz = block.iter().map(|v| v[2]).sum::<f32>() / count;
                        let (mut low, mut high) = (f32::MAX, f32::MIN);
                        for vertex in block {
                            low = low.min(vertex[1]);
                            high = high.max(vertex[1]);
                        }
                        let height = high - low;
                        let distance = field.at(f64::from(cx), f64::from(cz));
                        let mat = height <= MAT_MAX_HEIGHT_M;
                        for (slot, radius) in RADII.iter().enumerate() {
                            if distance > *radius {
                                continue;
                            }
                            if mat {
                                scrub[slot] += 1;
                            } else {
                                wood[slot] += 1;
                            }
                        }
                        if !mat {
                            heights.push(height);
                        }
                    }
                }
                Ok(())
            },
        )
        .expect("read kn5");
    }
    heights.sort_by(f32::total_cmp);
    let quantile = |q: f64| -> f32 {
        if heights.is_empty() {
            return 0.0;
        }
        heights[((heights.len() - 1) as f64 * q).round() as usize]
    };

    let km = (length_m / 1_000.0).max(1e-6);
    println!(
        "{}: route {:.0} m ({km:.2} km), {} tree billboards, {} kn5 files",
        dir.display(),
        length_m,
        wood[0] + wood[1] + wood[2] + wood[3],
        files.len()
    );
    for (slot, radius) in RADII.iter().enumerate() {
        println!(
            "  within {radius:>3.0} m: {:>6} trees ({:>7.0} / km) · {:>5} mats ({:>6.0} / km)",
            wood[slot],
            wood[slot] as f64 / km,
            scrub[slot],
            scrub[slot] as f64 / km
        );
    }
    println!(
        "  tree height: median {:.1} m, p90 {:.1} m",
        quantile(0.5),
        quantile(0.9)
    );
    println!(
        "  vegetation within 200 m: {triangles_200} triangles in {draw_calls_200} draw calls \
         (of which {triangles_200_lod0} triangles in {draw_calls_200_lod0} 3D crown meshes)"
    );
    println!("  vegetation in the whole track: {triangles_all} triangles");
}
