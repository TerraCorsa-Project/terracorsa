// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cuts the ground of a long stage into several `.kn5` files.
//!
//! A file is prepared whole: its photos are repainted, its masks drawn and its meshes copied before
//! the first byte is written. On a long stage that is several gigabytes at once, so the ground is
//! cut by area and every piece is prepared, written and dropped before the next one starts. Each
//! piece carries its own textures, because the game looks for them in the file of the material and
//! nowhere else.
//!
//! The cut only looks at the meshes, never at the machine: every resource mode writes the same
//! files, and a stage under the limit keeps the files it always had.

use std::collections::BTreeMap;

use crate::exporter::{terrain_tile_from_mesh_name, Kn5ChunkInput};
use crate::kn5::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};

/// Weight of the ground tiles one file may hold, as [`tile_weight`] counts it.
const FILE_WEIGHT_LIMIT: usize = 512 << 20;

/// What the photo and the mask of one tile weigh while they are repainted.
const PHOTO_WEIGHT: usize = 4 << 20;

type Cell = (i32, i32);

/// Cuts the ground of every chunk over the limit, leaving the pieces where the chunk was.
///
/// The first piece keeps the name of the file and everything that is not a ground tile (trees,
/// clutter, water, rock), whose textures would otherwise be repeated in every piece.
pub fn split_by_area(chunks: Vec<Kn5ChunkInput>) -> Vec<Kn5ChunkInput> {
    split_over(chunks, FILE_WEIGHT_LIMIT)
}

fn split_over(chunks: Vec<Kn5ChunkInput>, limit: usize) -> Vec<Kn5ChunkInput> {
    let mut out = Vec::with_capacity(chunks.len());
    for chunk in chunks {
        split_chunk(chunk, limit, &mut out);
    }
    out
}

fn split_chunk(mut chunk: Kn5ChunkInput, limit: usize, out: &mut Vec<Kn5ChunkInput>) {
    let Kn5Node::Dummy { children, .. } = &mut chunk.scene.root else {
        out.push(chunk);
        return;
    };
    let mut weights: BTreeMap<Cell, usize> = BTreeMap::new();
    for child in children.iter() {
        if let Some((cell, mesh)) = ground_tile(child) {
            *weights.entry(cell).or_insert(0) += tile_weight(mesh);
        }
    }
    let mut areas = Vec::new();
    cut_in_areas(weights.into_iter().collect(), limit, &mut areas);
    if areas.len() < 2 {
        out.push(chunk);
        return;
    }

    let area_of: BTreeMap<Cell, usize> = areas
        .iter()
        .enumerate()
        .flat_map(|(area, cells)| cells.iter().map(move |cell| (*cell, area)))
        .collect();
    let mut rest = Vec::new();
    let mut pieces: Vec<Vec<Kn5Node>> = areas.iter().map(|_| Vec::new()).collect();
    for child in std::mem::take(children) {
        match ground_tile(&child).map(|(cell, _)| area_of[&cell]) {
            Some(area) => pieces[area].push(child),
            None => rest.push(child),
        }
    }
    *children = rest;

    let stem = chunk
        .filename
        .strip_suffix(".kn5")
        .unwrap_or(&chunk.filename)
        .to_string();
    // The root's own fields are copied once: cloning the whole node would deep-copy the children
    // it keeps (the trees and the rest that stay in the first file) once per piece.
    let (root_name, root_active, root_transform) = match &chunk.scene.root {
        Kn5Node::Dummy {
            name,
            active,
            transform,
            ..
        } => (name.clone(), *active, *transform),
        Kn5Node::Mesh(_) => unreachable!("the root was checked to be a dummy above"),
    };
    let grounds: Vec<Kn5ChunkInput> = pieces
        .into_iter()
        .enumerate()
        .map(|(index, meshes)| Kn5ChunkInput {
            filename: format!("{stem}_{}.kn5", index + 1),
            lod_in: chunk.lod_in,
            lod_out: chunk.lod_out,
            scene: Kn5Scene {
                textures: chunk.scene.textures.clone(),
                materials: chunk.scene.materials.clone(),
                root: Kn5Node::Dummy {
                    name: root_name.clone(),
                    active: root_active,
                    transform: root_transform,
                    children: meshes,
                },
            },
            world_bounds: chunk.world_bounds,
        })
        .collect();
    out.push(chunk);
    out.extend(grounds);
}

/// The ground tile a node is, with the cell of its photo.
fn ground_tile(node: &Kn5Node) -> Option<(Cell, &Kn5Mesh)> {
    let Kn5Node::Mesh(mesh) = node else {
        return None;
    };
    let (x, z, _) = terrain_tile_from_mesh_name(&mesh.name)?;
    Some(((x, z), mesh))
}

/// Bytes a tile takes while its file is prepared: the mesh, the copy the game draws and the photo.
fn tile_weight(mesh: &Kn5Mesh) -> usize {
    let bytes = mesh.vertices.len() * size_of::<Kn5Vertex>() + mesh.indices.len() * size_of::<u32>();
    2 * bytes + PHOTO_WEIGHT
}

/// Halves `cells` across their longer side until each part is under the limit.
fn cut_in_areas(mut cells: Vec<(Cell, usize)>, limit: usize, areas: &mut Vec<Vec<Cell>>) {
    let total: usize = cells.iter().map(|(_, weight)| weight).sum();
    if total <= limit || cells.len() < 2 {
        if !cells.is_empty() {
            areas.push(cells.into_iter().map(|(cell, _)| cell).collect());
        }
        return;
    }
    let span = |of: fn(&Cell) -> i32| {
        let values = cells.iter().map(|(cell, _)| of(cell));
        values.clone().max().unwrap_or(0) - values.min().unwrap_or(0)
    };
    if span(|cell| cell.0) >= span(|cell| cell.1) {
        cells.sort_by_key(|(cell, _)| (cell.0, cell.1));
    } else {
        cells.sort_by_key(|(cell, _)| (cell.1, cell.0));
    }
    let mut before = 0;
    let half = cells
        .iter()
        .position(|(_, weight)| {
            before += weight;
            before * 2 >= total
        })
        .unwrap_or(0);
    let far = cells.split_off((half + 1).min(cells.len() - 1));
    cut_in_areas(cells, limit, areas);
    cut_in_areas(far, limit, areas);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh(name: &str) -> Kn5Node {
        let corner = |x, z| Kn5Vertex::new([x, 0.0, z], [0.0, 1.0, 0.0], [x, z]);
        Kn5Node::Mesh(Kn5Mesh::visual(
            name,
            vec![corner(0.0, 0.0), corner(1.0, 0.0), corner(0.0, 1.0)],
            vec![0, 2, 1],
            0,
        ))
    }

    fn chunk(names: &[String]) -> Kn5ChunkInput {
        let mut scene = Kn5Scene::with_default_materials();
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            children.extend(names.iter().map(|name| mesh(name)));
        }
        Kn5ChunkInput::new("terrain.kn5", scene).with_lod(0.0, 900.0)
    }

    fn names(chunk: &Kn5ChunkInput) -> Vec<&str> {
        let Kn5Node::Dummy { children, .. } = &chunk.scene.root else {
            return Vec::new();
        };
        children
            .iter()
            .filter_map(|child| match child {
                Kn5Node::Mesh(mesh) => Some(mesh.name.as_str()),
                Kn5Node::Dummy { .. } => None,
            })
            .collect()
    }

    fn stage() -> Vec<String> {
        let mut meshes: Vec<String> = (0..10)
            .flat_map(|x| [format!("1GRASS_tile_{x}_0_s0_0"), format!("1GRASS_tile_{x}_0_s1_0")])
            .collect();
        meshes.push("tree_0_0".to_string());
        meshes
    }

    #[test]
    fn a_short_stage_keeps_its_file() {
        let out = split_by_area(vec![chunk(&stage())]);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].filename, "terrain.kn5");
        assert_eq!(names(&out[0]).len(), 21);
    }

    #[test]
    fn a_long_stage_is_cut_and_loses_nothing() {
        let out = split_over(vec![chunk(&stage())], 5 * (PHOTO_WEIGHT + 400));
        assert!(out.len() > 3, "{} files", out.len());
        assert_eq!(out[0].filename, "terrain.kn5");
        assert_eq!(names(&out[0]), ["tree_0_0"]);
        assert_eq!(out[1].filename, "terrain_1.kn5");
        assert!(out.iter().all(|piece| piece.lod_out == 900.0));
        let mut all: Vec<&str> = out.iter().flat_map(names).collect();
        all.sort_unstable();
        let mut expected = stage();
        expected.sort_unstable();
        assert_eq!(all, expected);
        // The two halves of a cell share the photo of the cell: they are never parted.
        for piece in &out[1..] {
            assert_eq!(names(piece).len() % 2, 0, "{:?}", names(piece));
        }
    }
}
