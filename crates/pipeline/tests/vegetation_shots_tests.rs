// SPDX-License-Identifier: AGPL-3.0-or-later

//! Measuring rig for the vegetation of a synthetic stage: triangles and draw calls per kilometre,
//! atlas memory and check renders from the driver's seat.
//!
//! The stage is the synthetic demo scene, so it needs no network and no real data. The test is
//! `#[ignore]`d because it writes PNGs and takes a while; run it with
//!
//! ```text
//! VEG_SHOTS_DIR=/d/Temp/veg_shots cargo test --release -p terracorsa-pipeline \
//!     --test vegetation_shots_tests -- --ignored --nocapture
//! ```
//!
//! and it prints the numbers of the run and writes `<dir>/<label>/ruta-NN.png`.
//!
//! Set `VEG_SHOTS_LABEL` to the folder name (`before`, `after`).

use std::fs;
use std::path::PathBuf;

use terracorsa_core_geo::LocalProjection;
use terracorsa_pipeline::render::{render_views, route_cameras, RenderInput};
use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn temp_out(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_veg_shots_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

/// Which family of vegetation a mesh name belongs to: near 3D trees (`lod0`), the crossed cards
/// (`lod1`/`lod2`), physics trunks or the ground cover of the verge.
fn family(name: &str) -> &'static str {
    if name.starts_with("1WALL_tree") {
        "collision trunks"
    } else if name.starts_with("TREE_") && name.ends_with("_lod0") {
        "trees lod0"
    } else if name.starts_with("TREE_") && name.ends_with("_lod1") {
        "trees lod1"
    } else if name.starts_with("TREE_") && name.ends_with("_lod2") {
        "trees lod2"
    } else if name.starts_with("TREE_") && name.ends_with("_far") {
        "trees far"
    } else if name.starts_with("TREE_") {
        "trees other"
    } else if name.contains("CLUTTER") || name.starts_with("COVER") {
        "verge cover"
    } else {
        "other"
    }
}

#[test]
#[ignore = "writes PNGs and builds the demo stage; run by hand while tuning the vegetation"]
fn vegetation_of_a_synthetic_forest_road() {
    let out = temp_out("build");
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let started = std::time::Instant::now();
    let summary =
        PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("demo preview");
    println!(
        "preview built in {:.1} s: route {:.0} m, {} trees",
        started.elapsed().as_secs_f64(),
        summary.road_length_m,
        summary.preview.tree_count
    );
    for entry in &summary.log {
        println!("  log: {}", entry.line());
    }

    let km = (summary.road_length_m / 1000.0).max(1e-6);
    let mut rows: Vec<(&str, usize, usize)> = Vec::new();
    for mesh in &summary.preview.meshes {
        let key = family(&mesh.name);
        match rows.iter_mut().find(|(name, _, _)| *name == key) {
            Some(row) => {
                row.1 += 1;
                row.2 += mesh.index_count / 3;
            }
            None => rows.push((key, 1, mesh.index_count / 3)),
        }
    }
    rows.sort_by(|a, b| b.2.cmp(&a.2));
    println!("{:>18} {:>10} {:>12} {:>14}", "family", "meshes", "triangles", "tris / km");
    for (name, meshes, triangles) in &rows {
        println!(
            "{name:>18} {meshes:>10} {triangles:>12} {:>14.0}",
            *triangles as f64 / km
        );
    }
    let total: usize = rows.iter().map(|r| r.2).sum();
    println!("{:>18} {:>10} {total:>12}", "ALL", summary.preview.meshes.len());

    if let Some(scene) = summary.preview_scene.as_ref() {
        for (name, bytes) in &scene.textures {
            if name.contains("tree") || name.contains("cover") {
                // PNG IHDR: width and height are the two big-endian u32 after the signature and
                // the chunk header.
                let side = (bytes.len() > 24).then(|| {
                    let width = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
                    let height = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
                    (width, height)
                });
                println!(
                    "texture {name}: {} KiB on the wire, {:?} px, BC3 in the .kn5 ~{:.1} MB",
                    bytes.len() / 1024,
                    side,
                    side.map_or(0.0, |(w, h)| {
                        // BC3 is one byte per pixel plus a third of it again for the mip chain.
                        f64::from(w) * f64::from(h) * 4.0 / 3.0 / 1_048_576.0
                    })
                );
            }
        }
        let near = rows
            .iter()
            .find(|(name, _, _)| *name == "trees lod0")
            .map(|r| r.2)
            .unwrap_or(0);
        println!(
            "near trees (lod0): {near} triangles, {:.0} per km of route",
            near as f64 / km
        );
    }

    let dir = std::env::var("VEG_SHOTS_DIR").unwrap_or_else(|_| {
        std::env::temp_dir()
            .join("veg_shots")
            .to_string_lossy()
            .into_owned()
    });
    let label = std::env::var("VEG_SHOTS_LABEL").unwrap_or_else(|_| "shot".to_string());
    let shots = PathBuf::from(dir).join(label);
    let _ = fs::remove_dir_all(&shots);

    // Cameras down the middle of the stage, at eye height, looking along the road.
    let points = &summary.preview.road_points;
    assert!(points.len() > 8, "the demo stage has a route");
    let middle = points[points.len() / 2];
    let projection = LocalProjection::new(summary.preview.origin_lat, summary.preview.origin_lon)
        .expect("projection");
    let (lat, lon) = projection.unproject(f64::from(middle[0]), f64::from(middle[2]));
    let cameras = route_cameras(
        points,
        summary.preview.origin_lat,
        summary.preview.origin_lon,
        (lat, lon),
        240.0,
        80.0,
    )
    .expect("route cameras");
    let scene = summary.preview_scene.as_ref().expect("preview buffers");
    let input = RenderInput {
        origin_lat: summary.preview.origin_lat,
        origin_lon: summary.preview.origin_lon,
        meshes: &summary.preview.meshes,
        materials: &summary.preview.materials,
        scene,
    };
    let views = render_views(&input, &cameras, 960, 540, &shots, &[]).expect("render");
    // The vegetation atlases themselves, so the crowns of a render can be traced back to the
    // cells they are cut from.
    for (name, bytes) in &scene.textures {
        if name == "tree_atlas.png" || name == "ground_cover.png" {
            let _ = fs::write(shots.join(name), bytes);
        }
    }
    for view in &views {
        println!(
            "  {} -> {} ({} triangles, {} sky pixels)",
            view.name,
            view.path.display(),
            view.triangles_drawn,
            view.sky_pixels
        );
    }
    println!("{} views written to {}", views.len(), shots.display());
    if std::env::var("VEG_SHOTS_KN5").is_ok() {
        // The export itself: how much of the disk the vegetation costs, and the peak memory of the
        // build. A track embeds the tree atlas in every chunk that draws a tree, so this is where
        // the size of the atlas shows up.
        let started = std::time::Instant::now();
        let built = PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("demo build");
        let mut total = 0_u64;
        for name in &built.kn5_files {
            let size = fs::metadata(built.output_dir.join(name))
                .map(|meta| meta.len())
                .unwrap_or(0);
            println!("  kn5 {name}: {:.1} MB", size as f64 / 1_048_576.0);
            total += size;
        }
        println!(
            "export: {} files, {:.1} MB, built in {:.1} s, peak RAM {:?} MB",
            built.kn5_files.len(),
            total as f64 / 1_048_576.0,
            started.elapsed().as_secs_f64(),
            built.peak_ram_mb.map(|mb| mb.round())
        );
        let _ = fs::remove_dir_all(&built.output_dir);
    }
    let _ = fs::remove_dir_all(&out);
}
