// SPDX-License-Identifier: AGPL-3.0-or-later

//! Check renders of the road surface from the driver's eye on the synthetic scene.
//!
//! `cargo run --release -p terracorsa-pipeline --example asfalto_shots -- <out_dir>` paints the
//! same fixed cameras every time, so a change to the asphalt texture, to its normal map or to the
//! decals laid over it can be compared picture by picture: the driver's eye at 1.1 m, the same
//! spots square on from above, and the repair patch and tar seal of the route found by the cell of
//! the atlas their vertices sample.
//!
//! It builds the demo request: no real map data is fetched and nothing is written outside
//! `out_dir`, which is where the PNGs of every camera go.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::Instant;

use terracorsa_pipeline::render::{render_views, route_cameras, RenderCamera, RenderInput};
use terracorsa_pipeline::{OsmSource, PipelineRunner, PreviewMesh, PreviewScene, ResourceProfile, SimTarget};

fn main() {
    let out_dir = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .expect("usage: asfalto_shots <out_dir>");
    let started = Instant::now();
    let work = std::env::temp_dir().join("terracorsa_asfalto_shots_work");
    let req = PipelineRunner::demo_request(
        work,
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::preview_with_source(&req, OsmSource::Demo)
        .expect("the synthetic scene must build");
    println!(
        "scene in {:.1} s: {} meshes, {} materials, {:.0} m of road",
        started.elapsed().as_secs_f64(),
        summary.preview.meshes.len(),
        summary.preview.materials.len(),
        summary.road_length_m
    );
    let scene = summary.preview_scene.as_ref().expect("preview buffers");
    report_scene(&summary.preview.meshes, summary.road_length_m);

    let projection = terracorsa_core_geo::LocalProjection::new(
        summary.preview.origin_lat,
        summary.preview.origin_lon,
    )
    .expect("scene origin");
    let points = &summary.preview.road_points;
    assert!(points.len() > 20, "the demo route must have points");
    let near = points.len() / 2;
    let heading = f64::from(points[near + 1][0] - points[near][0])
        .atan2(-f64::from(points[near + 1][2] - points[near][2]))
        .to_degrees()
        .rem_euclid(360.0);
    let (near_lat, near_lon) = projection.unproject(
        f64::from(points[near][0]),
        f64::from(points[near][2]),
    );
    let camera = |name: &str, height_m: f64, heading_deg: f64, pitch_deg: f64| RenderCamera {
        name: name.to_string(),
        lat: near_lat,
        lon: near_lon,
        height_m,
        heading_deg,
        pitch_deg,
        fov_deg: 60.0,
    };
    let mut cameras = vec![
        camera("ojo", 1.1, heading, -4.0),
        camera("cerca", 1.1, heading, -18.0),
        camera("alto", 6.0, heading, -30.0),
    ];

    // One camera over a repair patch and another over a tar seal, both found by the atlas cell
    // their vertices sample, so the decals can be looked at whole.
    for (kind, lat, lon) in decal_spots(&summary.preview.meshes, scene, &projection) {
        cameras.push(RenderCamera {
            name: format!("decal-{kind}"),
            lat,
            lon,
            height_m: 8.0,
            heading_deg: 0.0,
            pitch_deg: -89.0,
            fov_deg: 45.0,
        });
    }

    let route = route_cameras(
        points,
        summary.preview.origin_lat,
        summary.preview.origin_lon,
        (near_lat, near_lon),
        80.0,
        20.0,
    )
    .unwrap_or_default();
    for cam in route.iter().take(3) {
        // The same spots square on from above, and a long stretch of the road from 70 m.
        for (prefix, height, pitch, fov) in [("plano", 9.0, -88.0, 50.0), ("tramo", 70.0, -89.0, 60.0)]
        {
            cameras.push(RenderCamera {
                name: format!("{prefix}-{}", cam.name),
                lat: cam.lat,
                lon: cam.lon,
                height_m: height,
                heading_deg: cam.heading_deg,
                pitch_deg: pitch,
                fov_deg: fov,
            });
        }
    }
    cameras.extend(route.into_iter().map(|mut cam| {
        cam.height_m = 1.1;
        cam.pitch_deg = -3.0;
        cam
    }));

    let input = RenderInput {
        origin_lat: summary.preview.origin_lat,
        origin_lon: summary.preview.origin_lon,
        meshes: &summary.preview.meshes,
        materials: &summary.preview.materials,
        scene,
    };
    // What every twentieth pixel shows, so a mesh that draws nothing can be told from a mesh that
    // is not there at all.
    let mut picks = Vec::new();
    for y in (10..540).step_by(20) {
        for x in (10..960).step_by(20) {
            picks.push((x, y));
        }
    }
    let painted = Instant::now();
    let views = render_views(&input, &cameras, 960, 540, &out_dir, &picks).expect("render");
    for view in &views {
        let mut on_decals = 0;
        let mut meshes: BTreeMap<&str, usize> = BTreeMap::new();
        for (_, _, mesh) in &view.picked {
            let key = mesh
                .as_deref()
                .map(|name| name.split(' ').next().unwrap_or(name))
                .unwrap_or("sky");
            *meshes.entry(key).or_default() += 1;
            if key.starts_with("decals_") {
                on_decals += 1;
            }
        }
        println!(
            "  {} -> {} (ground {:?}, {} triangles, {} sky, {on_decals} picks on decals)",
            view.name,
            view.path.display(),
            view.ground_y,
            view.triangles_drawn,
            view.sky_pixels
        );
    }
    println!(
        "painted {} views in {:.1} s",
        views.len(),
        painted.elapsed().as_secs_f64()
    );
}

/// Triangles of every material in the scene, and those of the overlays, per kilometre.
fn report_scene(meshes: &[PreviewMesh], road_length_m: f64) {
    let km = (road_length_m / 1000.0).max(0.001);
    let mut triangles = 0usize;
    let mut per_material: BTreeMap<&str, usize> = BTreeMap::new();
    let mut overlays = 0usize;
    for mesh in meshes {
        triangles += mesh.index_count / 3;
        *per_material.entry(mesh.material.as_str()).or_default() += mesh.index_count / 3;
        if ["markings", "wear", "decals"]
            .iter()
            .any(|kind| mesh.material == format!("mat_{kind}"))
        {
            overlays += mesh.index_count / 3;
        }
    }
    println!("{triangles} triangles in the scene");
    for (material, tris) in &per_material {
        println!(
            "  {material:<28} {tris:>8} tris  ({:.1} per km)",
            *tris as f64 / km
        );
    }
    println!(
        "the overlays on the carriageway cost {overlays} triangles ({:.1} per km)",
        overlays as f64 / km
    );
}

/// One point over a repair patch and another over a tar seal, in latitude and longitude.
///
/// The camera is put over the middle of the first decal of each kind it finds in the mesh, so a
/// patch or a snake of seal lands whole in the frame.
fn decal_spots(
    meshes: &[PreviewMesh],
    scene: &PreviewScene,
    projection: &terracorsa_core_geo::LocalProjection,
) -> Vec<(String, f64, f64)> {
    let mut spots: Vec<(String, f64, f64)> = Vec::new();
    for (kind, cell) in [("parche", 0u32), ("grieta", 2u32)] {
        let (u0, v0) = ((cell % 4) as f32 * 0.25, (cell / 4) as f32 * 0.25);
        let mut hit = None;
        for mesh in meshes
            .iter()
            .filter(|m| m.material == "mat_decals" && m.name.starts_with("decals_main"))
        {
            let positions = &scene.buffers
                [mesh.position_byte_offset..mesh.position_byte_offset + mesh.vertex_count * 12];
            let uvs =
                &scene.buffers[mesh.uv_byte_offset..mesh.uv_byte_offset + mesh.vertex_count * 8];
            let verts: Vec<([f64; 3], [f32; 2])> = positions
                .as_chunks::<4>()
                .0
                .chunks(3)
                .zip(uvs.as_chunks::<4>().0.chunks(2))
                .map(|(p, uv)| {
                    (
                        [
                            f64::from(f32::from_le_bytes(p[0])),
                            f64::from(f32::from_le_bytes(p[1])),
                            f64::from(f32::from_le_bytes(p[2])),
                        ],
                        [f32::from_le_bytes(uv[0]), f32::from_le_bytes(uv[1])],
                    )
                })
                .collect();
            if let Some(quad) = verts.chunks(4).find(|q| {
                q.len() == 4
                    && q.iter()
                        .all(|(_, uv)| uv[0] >= u0 - 0.01 && uv[0] <= u0 + 0.26 - 0.01 && uv[1] >= v0 - 0.01 && uv[1] <= v0 + 0.26 - 0.01)
            }) {
                let x = quad.iter().map(|(p, _)| p[0]).sum::<f64>() / 4.0;
                let z = quad.iter().map(|(p, _)| p[2]).sum::<f64>() / 4.0;
                hit = Some((x, z));
                break;
            }
        }
        if let Some((x, z)) = hit {
            let (lat, lon) = projection.unproject(x, z);
            spots.push((kind.to_string(), lat, lon));
        }
    }
    spots
}
