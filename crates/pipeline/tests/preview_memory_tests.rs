// SPDX-License-Identifier: AGPL-3.0-or-later

//! Peak memory of encoding the 3D preview of a track built scene by scene.
//!
//! A real stage hands the encoder a gigabyte of geometry in a couple of hundred scenes; this bench
//! scales a handful of them up so the buffer's behaviour shows in seconds. Run it alone, so the
//! process high-water mark belongs to the encoder:
//!
//! ```text
//! cargo test --release -p terracorsa-pipeline --test preview_memory_tests -- --nocapture
//! ```

use terracorsa_ac_formats::{Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex};
use terracorsa_pipeline::mem::current_process_memory;
use terracorsa_pipeline::PreviewEncoder;

/// Vertices of each scene, close to a landscape tile of a real corridor.
const VERTICES_PER_SCENE: usize = 120_000;
/// Scenes handed to the encoder, one at a time.
const SCENES: usize = 40;

/// A scene drawn as a strip of quads, `vertices` long.
fn strip_scene(index: usize, vertices: usize) -> Kn5Scene {
    let mut scene = Kn5Scene::with_default_materials();
    let mut verts = Vec::with_capacity(vertices);
    let mut indices = Vec::with_capacity(vertices * 3);
    for i in 0..vertices {
        let x = i as f32 * 0.5;
        let z = index as f32 * 100.0;
        verts.push(Kn5Vertex::new([x, 0.0, z], [0.0, 1.0, 0.0], [x, z]));
    }
    for i in 0..vertices.saturating_sub(2) {
        let base = i as u32;
        indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            format!("strip_{index}"),
            verts,
            indices,
            0,
        )));
    }
    scene
}

#[test]
fn encoding_the_preview_scene_by_scene_reports_its_peak_memory() {
    let mut encoder = PreviewEncoder::new();
    let before = current_process_memory().expect("the OS reports the process memory");
    let started = std::time::Instant::now();
    for index in 0..SCENES {
        let scene = strip_scene(index, VERTICES_PER_SCENE);
        encoder.push_scene("terrain.kn5", &scene);
    }
    let encoded = encoder.finish();
    let elapsed = started.elapsed();
    let after = current_process_memory().expect("the OS reports the process memory");

    let bytes = encoded.scene.buffers.len();
    assert_eq!(encoded.meshes.len(), SCENES);
    eprintln!(
        "{} mallas · {:.1} MB de búfer ({:.1} MB de capacidad) · {:.1} s · pico del proceso {:.0} MB antes, {:.0} MB después",
        encoded.meshes.len(),
        bytes as f64 / 1_048_576.0,
        encoded.scene.buffers.capacity() as f64 / 1_048_576.0,
        elapsed.as_secs_f64(),
        before.hwm_mb(),
        after.hwm_mb()
    );
    assert_eq!(
        encoded.scene.buffers.capacity(),
        bytes,
        "the buffer the viewer keeps holds no spare room"
    );
}
