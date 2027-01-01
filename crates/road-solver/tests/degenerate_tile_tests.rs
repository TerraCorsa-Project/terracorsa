// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The input of a real tile that broke the constrained triangulation of the ground, replayed.
//!
//! A 14 km build died 59 minutes in on `assertion failed: !previous_region.is_empty() ||
//! from == final_vertex`, inside the library that triangulates each tile. The tile is in
//! `fixtures/degenerate_tile.txt`, cut down to the five borders that still break it: a vertex of
//! one border lies on another border, exactly on one and 1.8 mm off the other (one grid cell of
//! the snapped mesh), and the library gets a crossing a hair from a vertex where it needs a
//! crossing at one.
//!
//! The mesh of a tile is never handed that input any more: [`reconcile_borders`] cuts every
//! border at the vertices that lie on it first, and if the library fails anyway the tile falls
//! back instead of taking the build down. These tests pin both.

use terracorsa_road_solver::surface::mesh::{triangulate_borders, MeshConfig};
use terracorsa_road_solver::surface::mesh_guard::reconcile_borders;

const TILE: &str = include_str!("fixtures/degenerate_tile.txt");

/// The tile of the fixture, parsed.
struct Tile {
    bounds: [f64; 4],
    snap_m: f64,
    points: Vec<[f64; 2]>,
    borders: Vec<[usize; 2]>,
}

fn tile() -> Tile {
    let mut tile = Tile {
        bounds: [0.0; 4],
        snap_m: 1.0 / 128.0,
        points: Vec::new(),
        borders: Vec::new(),
    };
    for line in TILE.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_whitespace();
        let key = parts.next().expect("key");
        let numbers: Vec<f64> = parts.map(|v| v.parse().expect("number")).collect();
        match key {
            "bounds" => {
                assert_eq!(numbers.len(), 4, "bounds of the fixture");
                tile.bounds.copy_from_slice(&numbers);
            }
            "snap" => tile.snap_m = numbers[0],
            "point" => {
                assert_eq!(numbers.len(), 2, "point of the fixture");
                tile.points.push([numbers[0], numbers[1]]);
            }
            "border" => {
                assert_eq!(numbers.len(), 2, "border of the fixture");
                tile.borders.push([numbers[0] as usize, numbers[1] as usize]);
            }
            other => panic!("unknown line of the fixture: {other}"),
        }
    }
    tile
}

impl Tile {
    fn config(&self) -> MeshConfig {
        MeshConfig {
            snap_m: self.snap_m,
            ..MeshConfig::default()
        }
    }
}

/// Area of the convex hull of `points` (monotone chain), the area a triangulation of them must
/// cover exactly.
fn hull_area(points: &[[f64; 2]]) -> f64 {
    let mut sorted: Vec<[f64; 2]> = points.to_vec();
    sorted.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    sorted.dedup();
    if sorted.len() < 3 {
        return 0.0;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower: Vec<[f64; 2]> = Vec::new();
    for &p in &sorted {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<[f64; 2]> = Vec::new();
    for &p in sorted.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    let hull: Vec<[f64; 2]> = lower.into_iter().chain(upper).collect();
    let mut area = 0.0;
    for i in 0..hull.len() {
        let (a, b) = (hull[i], hull[(i + 1) % hull.len()]);
        area += a[0] * b[1] - b[0] * a[1];
    }
    (area * 0.5).abs()
}

/// The tile that used to panic now meshes, on the first path, with nothing given up: the borders
/// are cut at the vertices that lie on them and the library takes them.
#[test]
fn the_tile_that_broke_the_triangulation_meshes_whole() {
    let tile = tile();
    let (mesh, report) =
        triangulate_borders(&tile.points, &tile.borders, tile.bounds, &tile.config());
    assert_eq!(report.panic, None, "the library panicked anyway: {report:?}");
    assert_eq!(report.fallback, None, "the tile had to fall back: {report:?}");
    assert_eq!(report.split_borders, 2, "{report:?}");
    assert_eq!(report.merged_borders, 0, "{report:?}");
    assert_eq!(report.dropped_borders, 0, "{report:?}");
    let total: f64 = (0..mesh.triangles.len()).map(|t| mesh.triangle_area(t)).sum();
    let hull = hull_area(&tile.points);
    assert!(
        (total - hull).abs() < 1e-6 * hull.max(1.0),
        "triangles cover {total} of the {hull} m2 of the input"
    );
    for t in 0..mesh.triangles.len() {
        assert!(mesh.triangle_area(t) > 0.0, "triangle {t} is degenerate");
    }
}

/// The borders the vertices lie on are cut at them, so the library gets crossings that are
/// vertices instead of crossings a hair away from them.
#[test]
fn the_borders_a_vertex_lies_on_are_cut_at_it() {
    let tile = tile();
    let (borders, fixes) = reconcile_borders(&tile.points, &tile.borders, &tile.config());
    assert_eq!(fixes.split, 2, "{fixes:?}");
    assert_eq!(fixes.merged, 0, "{fixes:?}");
    assert_eq!(borders.len(), tile.borders.len() + 2);
    let cut = |a: usize, b: usize| borders.iter().any(|&[p, q]| (p, q) == (a, b) || (p, q) == (b, a));
    // Vertex 7 lay on border 0-1, and vertex 5 on border 7-8.
    assert!(cut(0, 7) && cut(7, 1), "{borders:?}");
    assert!(cut(7, 5) && cut(5, 8), "{borders:?}");
    assert!(!cut(0, 1) && !cut(7, 8), "{borders:?}");
}
