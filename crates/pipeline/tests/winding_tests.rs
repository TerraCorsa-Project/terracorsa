// SPDX-License-Identifier: AGPL-3.0-or-later

//! Orden de vértices de las caras del `.kn5`: Assetto Corsa descarta las caras traseras, así que
//! todo triángulo tiene que girar hacia donde apuntan las normales de sus vértices. Medido sobre la
//! escena que la vista previa sirve para el pueblo de demostración, que es la que se escribe en el
//! `.kn5` (materiales `mat_roof`, `mat_post`, `mat_sign`, ...).

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_winding_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

fn read_f32(buffers: &[u8], offset: usize, count: usize) -> Vec<f32> {
    (0..count)
        .map(|i| {
            let at = offset + i * 4;
            f32::from_le_bytes(buffers[at..at + 4].try_into().unwrap())
        })
        .collect()
}

fn read_u32(buffers: &[u8], offset: usize, count: usize) -> Vec<u32> {
    (0..count)
        .map(|i| {
            let at = offset + i * 4;
            u32::from_le_bytes(buffers[at..at + 4].try_into().unwrap())
        })
        .collect()
}

fn cross(u: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[test]
fn every_kn5_material_is_wound_towards_its_vertex_normals() {
    let out = temp_out("materials");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "freeroam",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary =
        PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("offline demo build");
    let buffers = summary
        .preview_scene
        .as_ref()
        .expect("preview carries its buffers")
        .buffers
        .clone();

    // (triángulos visibles, triángulos que giran hacia sus normales)
    let mut stats: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    for mesh in &summary.preview.meshes {
        let positions = read_f32(&buffers, mesh.position_byte_offset, mesh.vertex_count * 3);
        let normals = read_f32(&buffers, mesh.normal_byte_offset, mesh.vertex_count * 3);
        let indices = read_u32(&buffers, mesh.index_byte_offset, mesh.index_count);
        let position = |i: u32| -> [f64; 3] {
            let at = i as usize * 3;
            [
                positions[at] as f64,
                positions[at + 1] as f64,
                positions[at + 2] as f64,
            ]
        };
        let normal = |i: u32| -> [f64; 3] {
            let at = i as usize * 3;
            [
                normals[at] as f64,
                normals[at + 1] as f64,
                normals[at + 2] as f64,
            ]
        };
        let entry = stats.entry(mesh.material.clone()).or_insert((0, 0));
        for tri in indices.as_chunks::<3>().0 {
            let (a, b, c) = (position(tri[0]), position(tri[1]), position(tri[2]));
            let geometric = cross(sub(b, a), sub(c, a));
            let area = (geometric[0] * geometric[0]
                + geometric[1] * geometric[1]
                + geometric[2] * geometric[2])
                .sqrt();
            // Un triángulo de área nula no dibuja nada: no cuenta.
            if area < 1e-9 {
                continue;
            }
            let (na, nb, nc) = (normal(tri[0]), normal(tri[1]), normal(tri[2]));
            let mean = [
                na[0] + nb[0] + nc[0],
                na[1] + nb[1] + nc[1],
                na[2] + nb[2] + nc[2],
            ];
            entry.0 += 1;
            if geometric[0] * mean[0] + geometric[1] * mean[1] + geometric[2] * mean[2] >= 0.0 {
                entry.1 += 1;
            }
        }
    }
    let _ = fs::remove_dir_all(&out);

    assert!(
        !stats.is_empty(),
        "la escena de demostración no trae materiales"
    );
    assert!(
        stats.contains_key("mat_roof"),
        "la escena de demostración tiene tejados que comprobar"
    );

    let mut report = String::from("material: triángulos a favor de sus normales / total\n");
    for (material, (total, coherent)) in &stats {
        report.push_str(&format!(
            "  {material}: {coherent}/{total} ({:.1}%)\n",
            *coherent as f64 * 100.0 / *total as f64
        ));
    }
    for (material, (total, coherent)) in &stats {
        if material == "mat_roof" {
            assert_eq!(
                coherent, total,
                "el tejado va entero a favor de sus normales o el juego lo pinta negro\n{report}"
            );
        } else {
            assert!(
                *coherent * 100 >= *total * 99,
                "{material} tiene menos del 99 % de triángulos a favor de sus normales\n{report}"
            );
        }
    }
}
