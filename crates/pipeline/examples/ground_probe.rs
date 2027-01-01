// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Independent probe of the ground heights of an exported track.
//!
//! `cargo run --release -p terracorsa-pipeline --example ground_probe -- <track_dir> <points.txt>
//! [--random N] [--seed S] [--out probe.jsonl]`
//!
//! For every `(x, z)` of `points.txt` (one `x z [tag]` per line) and, with `--random`, for `N`
//! points picked near the vertices of the paved meshes, it lists every triangle of every mesh of
//! every `.kn5` of the track that covers the point in plan, with its file, its mesh name, the
//! height interpolated on it (in `f64`) and the vertical part of its normal. That walk is its own:
//! it streams the files through the reader and tests every triangle, with no grid and no name
//! filter. Then it builds the ground audit's own checker over the same files and asks it for the
//! height it reads at the same points, so the two can be compared line by line.
//!
//! Dummy nodes with a transform other than the identity are reported too: the reader hands the
//! mesh positions as stored, and a node that moves its children would put them elsewhere.

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};

use terracorsa_ac_formats::kn5_read::{visit_kn5, Kn5Visitor};
use terracorsa_pipeline::audit::track_kn5_files;
use terracorsa_pipeline::ground::{
    is_built_mesh_name, is_ground_mesh_name, is_paved_edge_mesh_name, GroundChecker,
};

/// Side of the cells the points are bucketed in: metres.
const CELL: f64 = 2.0;

struct Point {
    x: f64,
    z: f64,
    tag: String,
}

#[derive(Clone)]
struct Hit {
    file: String,
    mesh: String,
    y: f64,
    normal_y: f64,
}

struct Probe<'a> {
    file: String,
    points: &'a [Point],
    buckets: &'a HashMap<(i64, i64), Vec<usize>>,
    hits: &'a mut Vec<Vec<Hit>>,
    dummies: &'a mut Vec<String>,
    /// Mesh name families of every file with the class the audit gives them, and how many nodes.
    families: &'a mut std::collections::BTreeMap<String, usize>,
}

fn bucket(v: f64) -> i64 {
    (v / CELL).floor() as i64
}

impl Kn5Visitor for Probe<'_> {
    fn wants_mesh(&mut self, name: &str) -> bool {
        let family: String = name
            .split('_')
            .filter(|part| part.parse::<i64>().is_err())
            .collect::<Vec<_>>()
            .join("_");
        *self
            .families
            .entry(format!("{} {} {family}", self.file, class_of(name)))
            .or_default() += 1;
        true
    }

    fn mesh(&mut self, name: &str, positions: &[[f32; 3]], indices: &[u32]) -> terracorsa_ac_formats::Result<()> {
        for tri in indices.chunks_exact(3) {
            let p = [0, 1, 2].map(|k| {
                let v = positions[tri[k] as usize];
                [v[0] as f64, v[1] as f64, v[2] as f64]
            });
            let (min_x, max_x) = (p[0][0].min(p[1][0]).min(p[2][0]), p[0][0].max(p[1][0]).max(p[2][0]));
            let (min_z, max_z) = (p[0][2].min(p[1][2]).min(p[2][2]), p[0][2].max(p[1][2]).max(p[2][2]));
            if !(min_x.is_finite() && max_x.is_finite() && min_z.is_finite() && max_z.is_finite()) {
                continue;
            }
            if max_x - min_x > 4000.0 || max_z - min_z > 4000.0 {
                // A triangle that large is tested against every point.
                for (i, point) in self.points.iter().enumerate() {
                    self.test(i, point, &p, name);
                }
                continue;
            }
            for bx in bucket(min_x)..=bucket(max_x) {
                for bz in bucket(min_z)..=bucket(max_z) {
                    let Some(list) = self.buckets.get(&(bx, bz)) else { continue };
                    for &i in list {
                        let point = &self.points[i];
                        if point.x < min_x || point.x > max_x || point.z < min_z || point.z > max_z {
                            continue;
                        }
                        self.test(i, point, &p, name);
                    }
                }
            }
        }
        Ok(())
    }

    fn dummy(&mut self, name: &str, transform: [f32; 16]) {
        let identity = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        if transform.iter().zip(identity).any(|(a, b)| (a - b).abs() > 1e-6) {
            self.dummies.push(format!("{} {name} {:?}", self.file, transform));
        }
    }
}

impl Probe<'_> {
    fn test(&mut self, i: usize, point: &Point, p: &[[f64; 3]; 3], name: &str) {
        let [a, b, c] = *p;
        let det = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
        if det.abs() < 1e-12 {
            return;
        }
        let l1 = ((b[2] - c[2]) * (point.x - c[0]) + (c[0] - b[0]) * (point.z - c[2])) / det;
        let l2 = ((c[2] - a[2]) * (point.x - c[0]) + (a[0] - c[0]) * (point.z - c[2])) / det;
        let l3 = 1.0 - l1 - l2;
        if l1 < -1e-9 || l2 < -1e-9 || l3 < -1e-9 {
            return;
        }
        let y = l1 * a[1] + l2 * b[1] + l3 * c[1];
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
        self.hits[i].push(Hit {
            file: self.file.clone(),
            mesh: name.to_string(),
            y,
            normal_y: n[1] / len,
        });
    }
}

/// Picks `count` paved vertices with a fixed generator and pushes each a random 0,5–6 m off.
fn random_points(files: &[PathBuf], count: usize, seed: u64) -> Vec<Point> {
    let mut state = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    let mut next = move || {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((state >> 11) as f64) / ((1u64 << 53) as f64)
    };
    // Reservoir of paved vertices.
    let mut reservoir: Vec<[f64; 2]> = Vec::new();
    let mut seen = 0usize;
    for path in files {
        terracorsa_ac_formats::kn5_read::visit_kn5_meshes(
            path,
            is_paved_edge_mesh_name,
            |_, positions, _| {
                for v in positions {
                    seen += 1;
                    if reservoir.len() < count {
                        reservoir.push([v[0] as f64, v[2] as f64]);
                    } else {
                        let r = (next() * seen as f64) as usize;
                        if r < count {
                            reservoir[r] = [v[0] as f64, v[2] as f64];
                        }
                    }
                }
                Ok(())
            },
        )
        .expect("read kn5");
    }
    reservoir
        .into_iter()
        .enumerate()
        .map(|(i, [x, z])| {
            let angle = next() * std::f64::consts::TAU;
            let out = 0.5 + next() * 5.5;
            Point {
                x: x + angle.cos() * out,
                z: z + angle.sin() * out,
                tag: format!("random{i}"),
            }
        })
        .collect()
}

fn class_of(name: &str) -> &'static str {
    if is_built_mesh_name(name) {
        "built"
    } else if is_ground_mesh_name(name) {
        "ground"
    } else if is_paved_edge_mesh_name(name) {
        "paved"
    } else {
        "other"
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let track = PathBuf::from(&args[0]);
    let mut points: Vec<Point> = Vec::new();
    let mut random = 0usize;
    let mut seed = 1u64;
    let mut out = PathBuf::from("probe.jsonl");
    let mut k = 1;
    while k < args.len() {
        match args[k].as_str() {
            "--random" => {
                random = args[k + 1].parse().expect("--random N");
                k += 2;
            }
            "--seed" => {
                seed = args[k + 1].parse().expect("--seed S");
                k += 2;
            }
            "--out" => {
                out = PathBuf::from(&args[k + 1]);
                k += 2;
            }
            path => {
                let text = std::fs::read_to_string(Path::new(path)).expect("points file");
                for line in text.lines() {
                    let parts: Vec<&str> = line.split_whitespace().collect();
                    if parts.len() < 2 {
                        continue;
                    }
                    let (Ok(x), Ok(z)) = (parts[0].parse(), parts[1].parse()) else { continue };
                    points.push(Point {
                        x,
                        z,
                        tag: parts.get(2).unwrap_or(&"").to_string(),
                    });
                }
                k += 1;
            }
        }
    }
    let files = track_kn5_files(&track);
    eprintln!("{} files", files.len());
    if random > 0 {
        points.extend(random_points(&files, random, seed));
    }
    eprintln!("{} points", points.len());

    // The independent walk.
    let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        buckets.entry((bucket(p.x), bucket(p.z))).or_default().push(i);
    }
    let mut hits: Vec<Vec<Hit>> = vec![Vec::new(); points.len()];
    let mut dummies: Vec<String> = Vec::new();
    let mut families = std::collections::BTreeMap::new();
    for path in &files {
        let mut probe = Probe {
            file: path.file_name().unwrap().to_string_lossy().into_owned(),
            points: &points,
            buckets: &buckets,
            hits: &mut hits,
            dummies: &mut dummies,
            families: &mut families,
        };
        visit_kn5(path, &mut probe).expect("read kn5");
        eprintln!("probed {}", path.display());
    }
    for (family, count) in &families {
        eprintln!("family {family} x{count}");
    }
    eprintln!("{} dummy nodes with a transform that is not the identity", dummies.len());
    for d in dummies.iter().take(20) {
        eprintln!("  {d}");
    }

    // The audit's own reading.
    let mut checker = GroundChecker::default();
    for path in &files {
        terracorsa_ac_formats::kn5_read::visit_kn5_meshes(
            path,
            |name| is_paved_edge_mesh_name(name) || is_ground_mesh_name(name) || is_built_mesh_name(name),
            |name, positions, indices| {
                checker.add_mesh(name, positions, indices);
                Ok(())
            },
        )
        .expect("read kn5");
    }
    let mut file = std::fs::File::create(&out).expect("out file");
    for (i, point) in points.iter().enumerate() {
        let audit = checker.ground_at(point.x as f32, point.z as f32);
        let mut list = hits[i].clone();
        list.sort_by(|a, b| b.y.total_cmp(&a.y));
        let hits_json: Vec<serde_json::Value> = list
            .iter()
            .map(|h| {
                serde_json::json!({
                    "file": h.file, "mesh": h.mesh, "y": h.y, "ny": h.normal_y, "class": class_of(&h.mesh)
                })
            })
            .collect();
        let line = serde_json::json!({
            "tag": point.tag,
            "x": point.x,
            "z": point.z,
            "audit_y": audit.map(|(y, _)| y),
            "audit_mesh": audit.map(|(_, m)| m.to_string()),
            "paved": checker.paved_at(point.x as f32, point.z as f32),
            "hits": hits_json,
        });
        writeln!(file, "{line}").expect("write");
    }
    eprintln!("wrote {}", out.display());
}
