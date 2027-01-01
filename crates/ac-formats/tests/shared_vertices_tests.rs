// SPDX-License-Identifier: AGPL-3.0-or-later

//! The vertex buffer the writer hands over: a tile laid out quad by quad repeats its corners, and
//! the writer writes each of them once and points every triangle at the first copy. What is drawn
//! does not change —the same triangles with the same corners, in the same order— and what a vertex
//! has beyond its position (a hard edge, a different texel) keeps it apart.

use terracorsa_ac_formats::kn5_walk::{
    walk_kn5_reader, Kn5MeshEntry, Kn5MeshVisit, Kn5NodeEntry, Kn5Sink,
};
use terracorsa_ac_formats::{
    write_kn5_bytes, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex,
};

/// Positions and indices of every mesh the walk hands over.
#[derive(Default)]
struct Geometry {
    meshes: Vec<(String, Vec<[f32; 3]>, Vec<u32>)>,
}

impl Kn5Sink for Geometry {
    fn wants_geometry(&mut self, _name: &str, entry: &Kn5MeshEntry) -> bool {
        entry.vertices >= 3
    }

    fn mesh(&mut self, mesh: &Kn5MeshVisit<'_>) {
        self.meshes.push((
            mesh.name.to_string(),
            mesh.positions.to_vec(),
            mesh.indices.to_vec(),
        ));
    }

    fn node(&mut self, _node: &Kn5NodeEntry, _world: &[f32; 16], _depth: usize) {}
}

fn write_and_walk(meshes: Vec<Kn5Mesh>) -> Vec<(String, Vec<[f32; 3]>, Vec<u32>)> {
    let mut scene = Kn5Scene::with_default_materials();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.extend(meshes.into_iter().map(Kn5Node::Mesh));
    }
    let (bytes, _) = write_kn5_bytes(&scene).expect("write");
    let mut geometry = Geometry::default();
    walk_kn5_reader(std::io::Cursor::new(&bytes), &mut geometry).expect("walk");
    geometry.meshes
}

/// The corners of every triangle, in order: what the rasterizer sees.
fn corners(positions: &[[f32; 3]], indices: &[u32]) -> Vec<[f32; 3]> {
    indices
        .iter()
        .map(|&i| positions[i as usize])
        .collect()
}

fn top() -> [f32; 3] {
    [0.0, 1.0, 0.0]
}

/// Two quads of a ground tile, the second one repeating two corners of the first.
fn tile() -> (Kn5Mesh, Vec<[f32; 3]>) {
    let quad_a = [
        ([0.0, 0.0, 0.0], [0.0, 0.0]),
        ([1.0, 0.0, 0.0], [1.0, 0.0]),
        ([1.0, 0.0, 1.0], [1.0, 1.0]),
        ([0.0, 0.0, 1.0], [0.0, 1.0]),
    ];
    let quad_b = [
        ([1.0, 0.0, 0.0], [1.0, 0.0]),
        ([1.0, 0.0, 1.0], [1.0, 1.0]),
        ([2.0, 0.0, 1.0], [2.0, 1.0]),
        ([2.0, 0.0, 0.0], [2.0, 0.0]),
    ];
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for quad in [quad_a, quad_b] {
        let base = vertices.len() as u32;
        for (position, uv) in quad {
            vertices.push(Kn5Vertex::new(position, top(), uv));
        }
        triangles.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    let drawn: Vec<[f32; 3]> = triangles
        .iter()
        .map(|&i| vertices[i as usize].position)
        .collect();
    (
        Kn5Mesh::visual("1GRASS_tile_0_0", vertices, triangles, 0),
        drawn,
    )
}

#[test]
fn a_tile_that_repeats_its_corners_is_written_with_each_corner_once() {
    let (mesh, drawn) = tile();
    assert_eq!(mesh.vertices.len(), 8, "la baldosa se escribe con 8 esquinas");
    let walked = write_and_walk(vec![mesh]);
    let (name, positions, indices) = &walked[0];
    assert_eq!(name, "1GRASS_tile_0_0");
    assert_eq!(positions.len(), 6, "las dos esquinas repetidas se escriben una vez");
    assert_eq!(
        corners(positions, indices),
        drawn,
        "el dibujo es el mismo: los mismos triangulos con las mismas esquinas y en el mismo orden"
    );
}

#[test]
fn a_mesh_without_repeats_is_written_as_it_comes() {
    let vertices = vec![
        Kn5Vertex::new([0.0, 0.0, 0.0], top(), [0.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 0.0], top(), [1.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 1.0], top(), [1.0, 1.0]),
    ];
    let indices = vec![0, 1, 2];
    let walked = write_and_walk(vec![Kn5Mesh::visual("1GRASS_tile_1_0", vertices, indices, 0)]);
    let (_, positions, written) = &walked[0];
    assert_eq!(positions.len(), 3);
    assert_eq!(written, &[0, 1, 2]);
}

#[test]
fn a_hard_edge_or_a_different_texel_keeps_its_own_vertex() {
    // Misma posicion, normal distinta: la arista dura se queda con dos esquinas.
    let hard = Kn5Mesh::visual(
        "1GRASS_hard",
        vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], top(), [0.0, 0.0]),
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0]),
            Kn5Vertex::new([1.0, 0.0, 0.0], top(), [1.0, 0.0]),
        ],
        vec![0, 1, 2],
        0,
    );
    // Misma posicion y normal, otro texel: la costura de la textura se queda con dos esquinas.
    let seam = Kn5Mesh::visual(
        "1GRASS_seam",
        vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], top(), [0.0, 0.0]),
            Kn5Vertex::new([0.0, 0.0, 0.0], top(), [1.0, 0.0]),
            Kn5Vertex::new([0.0, 0.0, 1.0], top(), [0.0, 1.0]),
        ],
        vec![0, 1, 2],
        0,
    );
    let walked = write_and_walk(vec![hard, seam]);
    for (name, positions, _) in &walked {
        assert_eq!(positions.len(), 3, "{name} no puede perder la arista ni la costura");
    }
}
