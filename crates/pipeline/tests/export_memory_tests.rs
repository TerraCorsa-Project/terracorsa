// SPDX-License-Identifier: AGPL-3.0-or-later

//! Peak memory of writing the `.kn5` of a synthetic track.
//!
//! The real report comes from a stage of tens of kilometres, which takes half an hour to build;
//! this bench stands in for it with a chunk as big as the ones a real export writes, so the cost
//! of the writer can be compared across changes in seconds. Run it alone, so the process
//! high-water mark belongs to the export:
//!
//! ```text
//! cargo test --release -p terracorsa-pipeline --test export_memory_tests -- --nocapture
//! ```

use std::path::PathBuf;

use terracorsa_ac_formats::{
    AssettoCorsaExporter, Kn5ChunkInput, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, SimExporter,
    TrackKind, TrackPackageInput,
};
use terracorsa_pipeline::mem::current_process_memory;

/// Side of the square grid a terrain tile of this size would have.
const GRID_SIDE: usize = 1_200;
/// Tiles in the one chunk, so the chunk is as heavy as a real single-file track.
const TILES: usize = 4;

/// A square grid `side` by `side` vertices, two triangles per cell.
fn grid_mesh(name: &str, side: usize, material_id: usize) -> Kn5Mesh {
    let mut vertices = Vec::with_capacity(side * side);
    let mut indices = Vec::with_capacity((side - 1) * (side - 1) * 6);
    for row in 0..side {
        for col in 0..side {
            let x = col as f32 * 8.0;
            let z = row as f32 * 8.0;
            let y = ((x * 0.01).sin() + (z * 0.013).cos()) * 12.0;
            vertices.push(Kn5Vertex::new([x, y, z], [0.0, 1.0, 0.0], [col as f32, row as f32]));
        }
    }
    for row in 0..side - 1 {
        for col in 0..side - 1 {
            let base = (row * side + col) as u32;
            let next = base + side as u32;
            indices.extend_from_slice(&[base, next, base + 1, base + 1, next, next + 1]);
        }
    }
    Kn5Mesh::visual(name, vertices, indices, material_id)
}

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_export_memory_{}_{}",
        name,
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// Writes a chunk as heavy as a real one and reports the high-water mark of the process.
///
/// The numbers this prints are the ones the task asks for: the peak of the export phase, with the
/// geometry it has to keep alive and whatever the writer needs on top of it.
#[test]
fn exporting_a_heavy_chunk_reports_its_peak_memory() {
    let out = temp_out("heavy_chunk");

    let mut scene = Kn5Scene::with_default_assets().expect("default assets");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        for tile in 0..TILES {
            children.push(Kn5Node::Mesh(grid_mesh(
                &format!("bench_tile_{tile}"),
                GRID_SIDE,
                0,
            )));
        }
    }
    let vertices: usize = TILES * GRID_SIDE * GRID_SIDE;

    let mut input = TrackPackageInput::default();
    input.slug = "export_memory".to_string();
    input.name = "Export Memory".to_string();
    input.track_kind = TrackKind::RallyStage;
    input.kn5_chunks.push(Kn5ChunkInput::new("track.kn5", scene));

    let before = current_process_memory().expect("the OS reports the process memory");
    let started = std::time::Instant::now();
    let report = AssettoCorsaExporter::new()
        .export_streaming(&mut input, &out, |_, _| {})
        .expect("export");
    let elapsed = started.elapsed();
    let after = current_process_memory().expect("the OS reports the process memory");

    let written: u64 = report
        .kn5_files
        .iter()
        .filter_map(|file| std::fs::metadata(out.join(file)).ok())
        .map(|meta| meta.len())
        .sum();
    eprintln!(
        "{} vértices · {:.1} MB escritos · {:.1} s · pico del proceso {:.0} MB antes, {:.0} MB después",
        vertices,
        written as f64 / 1_048_576.0,
        elapsed.as_secs_f64(),
        before.hwm_mb(),
        after.hwm_mb()
    );
    assert!(written > 0, "the export wrote a .kn5");
    assert!(
        after.hwm_mb() >= before.hwm_mb(),
        "the high-water mark never goes down"
    );
    let _ = std::fs::remove_dir_all(&out);
}
