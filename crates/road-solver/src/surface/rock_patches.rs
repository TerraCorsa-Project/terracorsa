// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Rock faces that join the bank around them: scraps of stone too small to read as a face are
//! left as ground, and the relief skin lies down on the face wherever the stone ends.

use std::collections::BTreeMap;

use crate::surface::mesh::PlanMesh;

/// Smallest patch of rock (m² of face) that stays rock. Smaller, it is a pale shard in a bank.
pub const MIN_ROCK_PATCH_M2: f64 = 8.0;

fn edge(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

fn cross(p: [[f32; 3]; 3]) -> [f64; 3] {
    let p = p.map(|q| q.map(f64::from));
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}

fn length(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Splits the rock triangles of a tile into those of patches big enough to stay rock and the
/// crumbs that go back to the ground. A patch is a run of triangles joined edge to edge. One that
/// reaches the open border of the tile may go on in the next one and is kept.
pub fn drop_small_patches(
    triangles: &[[u32; 3]],
    positions: &[[f32; 3]],
    rock: Vec<usize>,
) -> (Vec<usize>, Vec<usize>) {
    let mut uses: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    for t in triangles {
        for k in 0..3 {
            *uses.entry(edge(t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    let mut parent: Vec<usize> = (0..rock.len()).collect();
    let mut owner: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for (i, &t) in rock.iter().enumerate() {
        for k in 0..3 {
            let e = edge(triangles[t][k], triangles[t][(k + 1) % 3]);
            if let Some(&other) = owner.get(&e) {
                let (a, b) = (find(&mut parent, i), find(&mut parent, other));
                parent[a.max(b)] = a.min(b);
            } else {
                owner.insert(e, i);
            }
        }
    }
    let mut area = vec![0.0_f64; rock.len()];
    let mut open = vec![false; rock.len()];
    for (i, &t) in rock.iter().enumerate() {
        let root = find(&mut parent, i);
        area[root] += 0.5 * length(cross(triangles[t].map(|v| positions[v as usize])));
        open[root] |= (0..3).any(|k| uses[&edge(triangles[t][k], triangles[t][(k + 1) % 3])] == 1);
    }
    let (mut keep, mut crumbs) = (Vec::new(), Vec::new());
    for (i, &t) in rock.iter().enumerate() {
        let root = find(&mut parent, i);
        if area[root] >= MIN_ROCK_PATCH_M2 || open[root] {
            keep.push(t);
        } else {
            crumbs.push(t);
        }
    }
    (keep, crumbs)
}

/// How deep into a patch the bank can bite (m), and the length of its bays.
const BITE_M: f64 = 1.4;
const BAY_M: f64 = 2.2;
/// Most of the depth of a patch the bank can take.
const BITE_SHARE: f64 = 0.5;
const BITE_SEED: u64 = 0x0072_6167;
/// Side of the buckets the border segments are looked up in; not under [`BITE_M`].
const BUCKET_M: f64 = 4.0;

/// Breaks the outline of the rock: the triangles nearer the border of their patch than a wandering
/// depth go back to the bank. Whole triangles only, so the ground the car touches is unchanged.
/// The border of the tile is left alone, as the patch goes on in the next one, and so is the foot
/// of a face: a cutting is stone down to its ditch. A narrow face loses less, never all of it.
/// Returns `(rock, eaten)`.
pub fn ragged_edge(
    mesh: &PlanMesh,
    positions: &[[f32; 3]],
    rock: Vec<usize>,
) -> (Vec<usize>, Vec<usize>) {
    let height =
        |t: usize| mesh.triangles[t].iter().map(|&v| f64::from(positions[v as usize][1])).sum::<f64>() / 3.0;
    let middle = |t: usize| {
        let c = mesh.triangles[t].map(|i| mesh.vertices[i as usize]);
        [(c[0][0] + c[1][0] + c[2][0]) / 3.0, (c[0][1] + c[1][1] + c[2][1]) / 3.0]
    };
    // Triangles that share an edge, how many of them are stone, and the two sides of a border.
    let mut uses: BTreeMap<(u32, u32), (u32, u32, usize, usize)> = BTreeMap::new();
    let mut is_rock = vec![false; mesh.triangles.len()];
    for &t in &rock {
        is_rock[t] = true;
    }
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let count = uses.entry(edge(tri[k], tri[(k + 1) % 3])).or_default();
            count.0 += 1;
            if is_rock[t] {
                count.1 += 1;
                count.2 = t;
            } else {
                count.3 = t;
            }
        }
    }
    let cell = |v: f64| (v / BUCKET_M).floor() as i64;
    let mut border: BTreeMap<(i64, i64), Vec<[[f64; 2]; 2]>> = BTreeMap::new();
    for (&(a, b), &(all, stone, inside, outside)) in &uses {
        if all == 2 && stone == 1 {
            let (p, q) = (middle(inside), middle(outside));
            let foot = height(inside) - height(outside) > 0.3 * (p[0] - q[0]).hypot(p[1] - q[1]);
            if foot {
                continue;
            }
            let (a, b) = (mesh.vertices[a as usize], mesh.vertices[b as usize]);
            for x in cell(a[0].min(b[0]))..=cell(a[0].max(b[0])) {
                for z in cell(a[1].min(b[1]))..=cell(a[1].max(b[1])) {
                    border.entry((x, z)).or_default().push([a, b]);
                }
            }
        }
    }
    // How far inside its patch each triangle is, and how deep the patch goes.
    let depth: Vec<f64> = rock
        .iter()
        .map(|&t| {
            let mid = middle(t);
            let (cx, cz) = (cell(mid[0]), cell(mid[1]));
            (cx - 1..=cx + 1)
                .flat_map(|x| (cz - 1..=cz + 1).map(move |z| (x, z)))
                .flat_map(|key| border.get(&key).into_iter().flatten())
                .map(|&[a, b]| {
                    let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
                    let s = (((mid[0] - a[0]) * dx + (mid[1] - a[1]) * dz)
                        / (dx * dx + dz * dz).max(1e-12))
                    .clamp(0.0, 1.0);
                    (mid[0] - a[0] - dx * s).hypot(mid[1] - a[1] - dz * s)
                })
                .fold(BUCKET_M, f64::min)
        })
        .collect();
    let mut parent: Vec<usize> = (0..rock.len()).collect();
    let mut owner: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for (i, &t) in rock.iter().enumerate() {
        let tri = mesh.triangles[t];
        for k in 0..3 {
            let e = edge(tri[k], tri[(k + 1) % 3]);
            if let Some(&other) = owner.get(&e) {
                let (a, b) = (find(&mut parent, i), find(&mut parent, other));
                parent[a.max(b)] = a.min(b);
            } else {
                owner.insert(e, i);
            }
        }
    }
    let mut deepest = vec![0.0_f64; rock.len()];
    for i in 0..rock.len() {
        let patch = find(&mut parent, i);
        deepest[patch] = deepest[patch].max(depth[i]);
    }
    let (mut keep, mut eaten) = (Vec::new(), Vec::new());
    for (i, &t) in rock.iter().enumerate() {
        let mid = middle(t);
        let most = BITE_M.min(BITE_SHARE * deepest[find(&mut parent, i)]);
        let bite = most * crate::rock::noise([mid[0], 0.0, mid[1]], BAY_M, BITE_SEED);
        if depth[i] < bite {
            eaten.push(t);
        } else {
            keep.push(t);
        }
    }
    (keep, eaten)
}

/// What the relief skin knows of each corner of the rock of a tile: the normal it is pushed along,
/// shared by the triangles that meet there, and how far out it may stand (0 where the stone ends).
pub struct SkinCorners {
    corners: BTreeMap<u32, ([f64; 3], f64)>,
}

impl SkinCorners {
    pub fn new(mesh: &PlanMesh, positions: &[[f32; 3]], rock: &[usize]) -> Self {
        let mut corners: BTreeMap<u32, ([f64; 3], f64)> = BTreeMap::new();
        for &t in rock {
            let mut n = cross(mesh.triangles[t].map(|v| positions[v as usize]));
            if n[1] < 0.0 {
                n = n.map(|c| -c);
            }
            for v in mesh.triangles[t] {
                let corner = corners.entry(v).or_insert(([0.0; 3], 1.0));
                for k in 0..3 {
                    corner.0[k] += n[k];
                }
            }
        }
        // A corner shared with anything that is not rock, or on the open border of the tile, is
        // where the stone ends: the skin lies down there.
        let mut is_rock = vec![false; mesh.triangles.len()];
        for &t in rock {
            is_rock[t] = true;
        }
        let mut uses: BTreeMap<(u32, u32), u32> = BTreeMap::new();
        for (t, tri) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                *uses.entry(edge(tri[k], tri[(k + 1) % 3])).or_default() += 1;
                if !is_rock[t] {
                    if let Some(corner) = corners.get_mut(&tri[k]) {
                        corner.1 = 0.0;
                    }
                }
            }
        }
        for (&(a, b), &count) in &uses {
            if count == 1 {
                for v in [a, b] {
                    if let Some(corner) = corners.get_mut(&v) {
                        corner.1 = 0.0;
                    }
                }
            }
        }
        for corner in corners.values_mut() {
            let len = length(corner.0).max(1e-9);
            corner.0 = corner.0.map(|c| c / len);
        }
        Self { corners }
    }

    /// Normal and weight of the three corners of a rock triangle.
    pub fn of(&self, tri: [u32; 3]) -> ([[f64; 3]; 3], [f64; 3]) {
        let c = tri.map(|v| self.corners.get(&v).copied().unwrap_or(([0.0, 1.0, 0.0], 0.0)));
        (c.map(|c| c.0), c.map(|c| c.1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A grid of `n` x `n` squares of side 2 m, two triangles each, row by row.
    fn grid(n: u32) -> (Vec<[u32; 3]>, Vec<[f32; 3]>) {
        let p = (0..=n)
            .flat_map(|z| (0..=n).map(move |x| [x as f32 * 2.0, 0.0, z as f32 * 2.0]))
            .collect();
        let t = (0..n * n)
            .flat_map(|i| {
                let a = i / n * (n + 1) + i % n;
                let below = a + n + 1;
                [[a, a + 1, below], [below, a + 1, below + 1]]
            })
            .collect();
        (t, p)
    }

    #[test]
    fn the_outline_of_a_patch_is_broken_and_the_tile_border_is_left() {
        let (t, p) = grid(8);
        let mesh = PlanMesh {
            vertices: p.iter().map(|q| [f64::from(q[0]), f64::from(q[2])]).collect(),
            classes: vec![None; t.len()],
            triangles: t,
        };
        // Rows 2 to 5 across the whole tile: two straight borders inside it, at z = 4 and z = 12.
        let rock: Vec<usize> = (2 * 2 * 8..2 * 6 * 8).collect();
        let (keep, eaten) = ragged_edge(&mesh, &p, rock);
        let area = |list: &[usize]| list.iter().map(|&t| mesh.triangle_area(t)).sum::<f64>();
        assert!((area(&keep) + area(&eaten) - 16.0 * 8.0).abs() < 1e-6, "no ground lost");
        // Some of the triangles along the two borders go, not all of them: the line is broken.
        assert!(!eaten.is_empty() && eaten.len() < 32, "{}", eaten.len());
        for &t in &eaten {
            let z = mesh.triangles[t].iter().map(|&v| mesh.vertices[v as usize][1]).sum::<f64>() / 3.0;
            assert!((z - 4.0).abs() < 1.4 || (z - 12.0).abs() < 1.4, "eaten in the middle: {z}");
        }
    }

    #[test]
    fn a_scrap_of_rock_in_a_bank_is_dropped_and_a_face_is_kept() {
        let (t, p) = grid(8);
        let square = |x: usize, z: usize| [2 * (z * 8 + x), 2 * (z * 8 + x) + 1];
        // One square of 4 m2 inside the grid, three in a row (12 m2), one on the open border.
        let scrap = square(2, 2);
        let face = [square(2, 5), square(3, 5), square(4, 5)].concat();
        let border = square(0, 0);
        let rock = [&scrap[..], &face, &border].concat();
        let (keep, crumbs) = drop_small_patches(&t, &p, rock);
        assert_eq!(crumbs, scrap);
        assert_eq!(keep, [&face[..], &border].concat());
    }
}
