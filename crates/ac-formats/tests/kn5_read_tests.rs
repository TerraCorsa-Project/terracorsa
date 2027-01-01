// SPDX-License-Identifier: AGPL-3.0-or-later

//! The `.kn5` reader must give back the names, positions and indices the writer emitted, with the
//! tree's names in the same order, and must leave every other byte of the file alone.

use terracorsa_ac_formats::kn5_read::{
    visit_kn5_meshes, visit_kn5_meshes_from, Kn5ReadStats, KN5_VERTEX_BYTES,
};
use terracorsa_ac_formats::{
    write_kn5_bytes, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, Transform4x4,
};

struct SeenMesh {
    name: String,
    positions: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

fn collect(bytes: &[u8], filter: impl FnMut(&str) -> bool) -> (Vec<SeenMesh>, Kn5ReadStats) {
    let mut meshes = Vec::new();
    let stats = visit_kn5_meshes_from(
        std::io::Cursor::new(bytes),
        filter,
        |name, positions, indices| {
            meshes.push(SeenMesh {
                name: name.to_string(),
                positions: positions.to_vec(),
                indices: indices.to_vec(),
            });
            Ok(())
        },
    )
    .expect("read kn5");
    (meshes, stats)
}

fn strip_mesh(name: &str, y: f32) -> Kn5Mesh {
    let vertices = vec![
        Kn5Vertex::new([-4.0, y, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([4.0, y, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([4.0, y + 0.5, 10.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        Kn5Vertex::new([-4.0, y + 0.5, 10.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
    ];
    Kn5Mesh::visual(name, vertices, vec![0, 1, 2, 0, 2, 3], 0)
}

/// A small scene written by the real writer comes back with the same mesh names in tree order and
/// the same positions and indices, while the meshes the filter skips are still counted.
#[test]
fn round_trip_gives_back_names_positions_and_indices() {
    let mut scene = Kn5Scene::with_default_materials();
    let road = strip_mesh("1ROAD_main", 12.5);
    let wall = Kn5Mesh::collision(
        "1WALL_guardrail",
        vec![
            Kn5Vertex::new([0.0, 0.4, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([0.0, 0.4, 5.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([0.0, 0.9, 5.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
        ],
        vec![0, 1, 2],
        0,
    );
    let grass = strip_mesh("1GRASS_shoulder", 12.0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::dummy(
            "Group",
            Transform4x4::from_translation(100.0, 0.0, -50.0),
            vec![
                Kn5Node::Mesh(road.clone()),
                Kn5Node::Mesh(grass.clone()),
            ],
        ));
        children.push(Kn5Node::Mesh(wall.clone()));
    }
    let (bytes, write_stats) = write_kn5_bytes(&scene).expect("write");

    let (all, stats) = collect(&bytes, |_| true);
    assert_eq!(all.len(), 3);
    assert_eq!(stats.mesh_nodes, 3);
    assert_eq!(stats.visited_meshes, 3);
    assert_eq!(stats.vertices, write_stats.total_vertices);
    assert_eq!(stats.triangles, write_stats.total_triangles);

    let names: Vec<&str> = all.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["1ROAD_main", "1GRASS_shoulder", "1WALL_guardrail"]);

    // Dummy transforms are not applied: the reader hands back the vertex data as it stands in the
    // file, which is what a physics mesh's world coordinates already are.
    let expected: [[f32; 3]; 4] = [
        [-4.0, 12.5, 0.0],
        [4.0, 12.5, 0.0],
        [4.0, 13.0, 10.0],
        [-4.0, 13.0, 10.0],
    ];
    assert_eq!(all[0].positions, expected);
    assert_eq!(all[0].indices, vec![0, 1, 2, 0, 2, 3]);
    assert_eq!(all[2].positions.len(), 3);
    assert_eq!(all[2].indices, vec![0, 1, 2]);

    let (roads, road_stats) = collect(&bytes, |name| {
        let mut chars = name.chars();
        chars.next().is_some_and(|c| c.is_ascii_digit()) && name.contains("ROAD")
    });
    assert_eq!(roads.len(), 1);
    assert_eq!(roads[0].name, "1ROAD_main");
    assert_eq!(road_stats.mesh_nodes, 3);
    assert_eq!(road_stats.visited_meshes, 1);
    assert_eq!(road_stats.triangles, 2);
}

/// The reader has to walk the whole tree of a real file layout: textures with payloads, the
/// material table with properties and mappings, and a mesh cut into `u16` parts under a dummy.
#[test]
fn round_trip_skips_textures_and_materials_and_reads_split_meshes() {
    let mut scene = Kn5Scene::with_default_assets().expect("defaults");
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for t in 0..24_000u32 {
        let base = t * 3;
        let x = t as f32 * 0.5;
        vertices.push(Kn5Vertex::new([x, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]));
        vertices.push(Kn5Vertex::new([x + 0.4, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]));
        vertices.push(Kn5Vertex::new([x, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]));
        indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
    let big = Kn5Mesh::visual("1ROAD_big", vertices, indices, 0);
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(big));
    }
    let (bytes, write_stats) = write_kn5_bytes(&scene).expect("write");
    assert!(write_stats.split_meshes > 0);

    let (parts, stats) = collect(&bytes, |_| true);
    assert_eq!(stats.mesh_nodes, parts.len());
    assert!(parts.len() > 1, "the oversized mesh must arrive as its parts");
    assert_eq!(stats.vertices, write_stats.total_vertices);
    assert_eq!(stats.triangles, write_stats.total_triangles);
    for part in &parts {
        assert!(part.name.starts_with("1ROAD_big"), "part name {}", part.name);
        assert_eq!(part.indices.len(), part.positions.len());
        assert!(part.positions.iter().all(|p| p[1] == 0.0));
    }
}

/// Reading from disk touches the same geometry as reading from memory.
#[test]
fn round_trip_from_a_file_on_disk() {
    let mut scene = Kn5Scene::with_default_materials();
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(strip_mesh("1ROAD_file", -3.25)));
    }
    let (bytes, _) = write_kn5_bytes(&scene).expect("write");
    let dir = std::env::temp_dir().join(format!(
        "tc-kn5-read-{}-{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let path = dir.join("scene.kn5");
    std::fs::write(&path, &bytes).expect("write file");

    let mut seen = Vec::new();
    let stats = visit_kn5_meshes(
        &path,
        |_| true,
        |name, positions, indices| {
            seen.push((name.to_string(), positions.to_vec(), indices.to_vec()));
            Ok(())
        },
    )
    .expect("read from disk");
    std::fs::remove_dir_all(&dir).ok();

    assert_eq!(stats.mesh_nodes, 1);
    assert_eq!(seen.len(), 1);
    assert_eq!(seen[0].0, "1ROAD_file");
    assert_eq!(seen[0].1[0], [-4.0, -3.25, 0.0]);
    assert_eq!(seen[0].2.len(), 6);
    assert_eq!(stats.vertices * KN5_VERTEX_BYTES, 4 * KN5_VERTEX_BYTES);
}

/// A file that does not start with the magic is reported instead of being walked as garbage.
#[test]
fn a_foreign_header_is_an_error() {
    let mut bytes = vec![0u8; 32];
    bytes[..6].copy_from_slice(b"not-a-");
    let error = visit_kn5_meshes_from(std::io::Cursor::new(bytes), |_| true, |_, _, _| Ok(()))
        .expect_err("must fail");
    assert!(error.to_string().contains("is not 'sc6969'"), "{error}");
}

/// The texture coordinates are only decoded when they are asked for, and when they are they come
/// back vertex by vertex: a merged plate mesh can only be told apart by its atlas cell, and the
/// atlas cell lives in the UVs.
#[test]
fn the_uv_walk_gives_back_each_vertex_texture_coordinates() {
    let mut scene = Kn5Scene::with_default_materials();
    let plate = Kn5Mesh::visual(
        "PROP_SIGNS_0_0",
        vec![
            Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.125, 0.25]),
            Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.25, 0.25]),
            Kn5Vertex::new([1.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.25, 0.5]),
        ],
        vec![0, 1, 2],
        0,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(plate));
    }
    let (bytes, _) = write_kn5_bytes(&scene).expect("write");

    let mut uv_seen: Vec<Vec<[f32; 2]>> = Vec::new();
    visit_kn5_meshes_with_uv_from_bytes(&bytes, |name, positions, uvs, indices| {
        assert_eq!(name, "PROP_SIGNS_0_0");
        assert_eq!(positions.len(), uvs.len());
        assert_eq!(indices.len(), 3);
        uv_seen.push(uvs.to_vec());
        Ok(())
    })
    .expect("read uvs");

    assert_eq!(
        uv_seen,
        vec![vec![[0.125, 0.25], [0.25, 0.25], [0.25, 0.5]]]
    );

    // The plain walk never pays for them: no UV vector is built and the callback still sees the
    // same geometry.
    let (meshes, stats) = collect(&bytes, |_| true);
    assert_eq!(stats.visited_meshes, 1);
    assert_eq!(meshes[0].positions.len(), 3);
}

/// [`visit_kn5_meshes_with_uv`] takes a path, so a scene written in memory is dropped into a
/// temporary folder first and the folder is removed whatever the walk does.
fn visit_kn5_meshes_with_uv_from_bytes<F>(bytes: &[u8], on_mesh: F) -> terracorsa_ac_formats::Result<Kn5ReadStats>
where
    F: FnMut(&str, &[[f32; 3]], &[[f32; 2]], &[u32]) -> terracorsa_ac_formats::Result<()>,
{
    let dir = std::env::temp_dir().join(format!(
        "tc-kn5-uv-{}-{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let path = dir.join("scene.kn5");
    std::fs::write(&path, bytes).expect("write file");
    let out = terracorsa_ac_formats::kn5_read::visit_kn5_meshes_with_uv(&path, |_| true, on_mesh);
    std::fs::remove_dir_all(&dir).ok();
    out
}

/// What a visitor records of a walk: every mesh it was handed, with or without its UVs, and every
/// dummy.
struct Recorder {
    wanted: fn(&str) -> bool,
    uv: bool,
    asked: usize,
    meshes: Vec<(String, Vec<[f32; 3]>, Option<Vec<[f32; 2]>>, Vec<u32>)>,
    dummies: Vec<(String, [f32; 16])>,
}

impl Recorder {
    fn new(wanted: fn(&str) -> bool, uv: bool) -> Self {
        Self {
            wanted,
            uv,
            asked: 0,
            meshes: Vec::new(),
            dummies: Vec::new(),
        }
    }
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for Recorder {
    fn wants_mesh(&mut self, name: &str) -> bool {
        self.asked += 1;
        (self.wanted)(name)
    }

    fn mesh(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        self.mesh_uv(name, positions, None, indices)
    }

    fn mesh_uv(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        self.meshes.push((
            name.to_string(),
            positions.to_vec(),
            uvs.map(|uvs| uvs.to_vec()),
            indices.to_vec(),
        ));
        Ok(())
    }

    fn dummy(&mut self, name: &str, transform: [f32; 16]) {
        self.dummies.push((name.to_string(), transform));
    }

    fn wants_uv(&self) -> bool {
        self.uv
    }
}

/// Several visitors fed by one walk see exactly what a walk of their own shows them: the meshes
/// they ask for in file order, the UVs only when they want them, every dummy.
#[test]
fn a_fanout_walk_shows_each_visitor_what_its_own_walk_shows() {
    use terracorsa_ac_formats::kn5_read::{visit_kn5_from, Kn5Fanout, Kn5Visitor};

    let mut scene = Kn5Scene::with_default_assets().expect("defaults");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(strip_mesh("1ROAD_a", 1.0)));
        children.push(Kn5Node::dummy(
            "AC_START_0",
            Transform4x4::identity(),
            vec![Kn5Node::Mesh(strip_mesh("PROP_SIGNS_0_0", 2.0))],
        ));
        children.push(Kn5Node::Mesh(strip_mesh("1GRASS_tile_0_0", 3.0)));
        children.push(Kn5Node::Mesh(strip_mesh("1ROAD_b", 4.0)));
    }
    let (bytes, _) = write_kn5_bytes(&scene).expect("write");

    let roads: fn(&str) -> bool = |name| name.contains("ROAD");
    let not_grass: fn(&str) -> bool = |name| !name.contains("GRASS");
    let none: fn(&str) -> bool = |_| false;
    let alone = |wanted, uv| {
        let mut recorder = Recorder::new(wanted, uv);
        visit_kn5_from(std::io::Cursor::new(&bytes), &mut recorder).expect("walk");
        recorder
    };
    let expected = [alone(roads, false), alone(not_grass, true), alone(none, false)];

    let mut first = Recorder::new(roads, false);
    let mut second = Recorder::new(not_grass, true);
    let mut third = Recorder::new(none, false);
    {
        let mut visitors: Vec<&mut dyn Kn5Visitor> = vec![&mut first, &mut second, &mut third];
        visit_kn5_from(std::io::Cursor::new(&bytes), &mut Kn5Fanout::new(&mut visitors))
            .expect("fanout walk");
    }
    for (got, want) in [first, second, third].iter().zip(&expected) {
        assert_eq!(got.asked, want.asked);
        assert_eq!(got.meshes, want.meshes);
        assert_eq!(got.dummies, want.dummies);
    }
    assert_eq!(expected[0].meshes.len(), 2);
    assert!(expected[0].meshes.iter().all(|mesh| mesh.2.is_none()));
    assert!(expected[1].meshes.iter().all(|mesh| mesh.2.is_some()));
    assert!(expected[2].meshes.is_empty());
    assert!(!expected[2].dummies.is_empty());
}
