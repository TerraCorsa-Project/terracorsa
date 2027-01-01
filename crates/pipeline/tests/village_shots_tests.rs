// SPDX-License-Identifier: AGPL-3.0-or-later

//! Shots of a synthetic village street from the driver's seat and from above.
//!
//! The houses of a village are judged from the street, and this test paints the street: it writes
//! a synthetic OpenStreetMap extract with one residential street and twenty houses on both sides,
//! runs the whole pipeline over it (mesh generation, textures, the `.kn5` scenes and the preview
//! buffers) and photographs the result from fixed cameras. Two runs with the same cameras show
//! what a change to the buildings did.
//!
//! The pictures go to `TERRACORSA_VILLAGE_SHOTS` when that variable names a folder; without it the
//! test still builds and checks the street, so `cargo test` never writes where nobody asked.
//!
//! It sets `TERRACORSA_CACHE_DIR`, so it lives in its own binary to keep that process-wide setting
//! away from the other pipeline tests.

use std::fs;
use std::path::PathBuf;

use terracorsa_core_geo::providers::regions::{
    ChunkOptions, RegionGeometry, RegionInfo, RegionPolygon, RegionState, RegionStatus, RegionStore,
};
use terracorsa_core_geo::{BoundingBox, LocalProjection};
use terracorsa_pipeline::render::{render_views, RenderCamera, RenderInput};
use terracorsa_pipeline::{
    BuildRequest, OsmSource, PipelineRunner, ResourceProfile, SimTarget, TrackModeSpec,
};

mod support;

use support::{write_extract, Node, Way};

/// Corner of the synthetic village, in neutral coordinates away from any real place.
const ORIGIN: (f64, f64) = (40.0, -5.9);
/// Half width of the build box around the street, in degrees.
const HALF_BOX_DEG: f64 = 0.0012;

fn projection() -> LocalProjection {
    LocalProjection::new(ORIGIN.0, ORIGIN.1).expect("projection")
}

/// One house footprint in local metres, wound clockwise (the mesher fixes the winding itself).
fn house(cx: f64, cz: f64, width: f64, depth: f64) -> Vec<(f64, f64)> {
    let (hw, hd) = (width * 0.5, depth * 0.5);
    vec![
        (cx - hw, cz - hd),
        (cx - hw, cz + hd),
        (cx + hw, cz + hd),
        (cx + hw, cz - hd),
        (cx - hw, cz - hd),
    ]
}

/// Nodes and ways of the synthetic street: one residential street, ten houses on each side and a
/// yard wall (tapia) closing a corner, all in local metres around the origin.
fn village_extract() -> (Vec<Node>, Vec<Way>) {
    let proj = projection();
    let mut nodes: Vec<Node> = Vec::new();
    let mut ways: Vec<Way> = Vec::new();
    let mut next_id = 1_i64;

    let mut node = |nodes: &mut Vec<Node>, x: f64, z: f64| -> i64 {
        let (lat, lon) = proj.unproject(x, z);
        let id = next_id;
        next_id += 1;
        nodes.push(Node {
            id,
            lat,
            lon,
            tags: Vec::new(),
        });
        id
    };

    // The street: sixty metres each way, a node every twelve metres.
    let street_refs: Vec<i64> = (-60..=60)
        .step_by(12)
        .map(|x| node(&mut nodes, f64::from(x), 0.0))
        .collect();
    ways.push(Way {
        id: 1000,
        refs: street_refs,
        tags: vec![("highway", "residential"), ("width", "6")],
    });

    // Ten houses on the north side and ten on the south, fronts four metres off the centre line.
    for (i, x) in (-52_i32..=-7).step_by(5).enumerate() {
        let x = f64::from(x);
        let levels = ["1", "2", "3"][i % 3];
        let roof = if i % 2 == 0 { "gabled" } else { "hipped" };
        let material = ["stone", "brick", "", "plaster"][i % 4];
        for (side, sz) in [(-1.0_f64, -1.0_f64), (1.0, 1.0)] {
            let cz = 4.5 * side + 4.0 * sz;
            let ring = house(x, cz, 9.0, 8.0);
            let refs: Vec<i64> = ring.iter().map(|&(x, z)| node(&mut nodes, x, z)).collect();
            let mut tags = vec![
                ("building", "house"),
                ("building:levels", levels),
                ("roof:shape", roof),
            ];
            if !material.is_empty() {
                tags.push(("building:material", material));
            }
            ways.push(Way {
                id: 2000 + ways.len() as i64,
                refs,
                tags,
            });
        }
    }

    // A yard wall behind the last house of the north row.
    let wall_refs: Vec<i64> = [(-8.0, -13.0), (4.0, -13.0)]
        .iter()
        .map(|&(x, z)| node(&mut nodes, x, z))
        .collect();
    ways.push(Way {
        id: 3000,
        refs: wall_refs,
        tags: vec![("barrier", "wall"), ("material", "stone")],
    });

    (nodes, ways)
}

fn catalog_json() -> String {
    r#"{
      "type": "FeatureCollection",
      "features": [
        {
          "type": "Feature",
          "properties": {
            "id": "village-shots",
            "parent": "spain",
            "name": "Village Shots",
            "urls": {"pbf": "https://example.org/village-shots-latest.osm.pbf"}
          },
          "geometry": {
            "type": "Polygon",
            "coordinates": [[
              [-5.95, 39.99], [-5.85, 39.99], [-5.85, 40.01], [-5.95, 40.01], [-5.95, 39.99]
            ]]
          }
        }
      ]
    }"#
    .to_string()
}

fn synthetic_region() -> RegionInfo {
    RegionInfo {
        id: "village-shots".to_string(),
        parent: None,
        name: "Village Shots".to_string(),
        pbf_url: "https://example.org/village-shots-latest.osm.pbf".to_string(),
        updates_url: None,
        geometry: RegionGeometry {
            polygons: vec![RegionPolygon {
                rings: vec![vec![
                    [-5.95, 39.99],
                    [-5.85, 39.99],
                    [-5.85, 40.01],
                    [-5.95, 40.01],
                    [-5.95, 39.99],
                ]],
            }],
        },
    }
}

fn request(out_dir: PathBuf) -> BuildRequest {
    BuildRequest {
        slug: "village_shots".to_string(),
        display_name: "Village Shots".to_string(),
        mode: TrackModeSpec::FreeRoam {
            polygon: Vec::new(),
        },
        profile: ResourceProfile::Fast,
        sim: SimTarget::AssettoCorsa,
        bbox: [
            ORIGIN.0 - HALF_BOX_DEG,
            ORIGIN.1 - HALF_BOX_DEG,
            ORIGIN.0 + HALF_BOX_DEG,
            ORIGIN.1 + HALF_BOX_DEG,
        ],
        out_dir,
        live_csp: false,
        online: false,
        official_roads: false,
        grid_slots: None,
        live_daemon_url: None,
        live_daemon_token: None,
        custom_spawn: None,
        route_style: Default::default(),
        allow_flat_terrain: true,
        fill_catastro_buildings: false,
        surface_core: true,
        photo_resolution: Default::default(),
        tree_density: Default::default(),
        horizon_km: terracorsa_pipeline::DEFAULT_HORIZON_KM,
        cache_ortho: false,
        cache_elevation: false,
        cache_dir: None,
        include_metadata: false,
        card_language: Default::default(),
    }
}

/// The cameras of the run: the driver's eye at 1.1 m looking down the street, the same place from
/// fifteen metres up, and a head-on look at one facade from the kerb.
fn cameras() -> Vec<RenderCamera> {
    let proj = projection();
    let at = |name: &str, x: f64, z: f64, height: f64, heading: f64, pitch: f64| {
        let (lat, lon) = proj.unproject(x, z);
        RenderCamera {
            name: name.to_string(),
            lat,
            lon,
            height_m: height,
            heading_deg: heading,
            pitch_deg: pitch,
            fov_deg: 65.0,
        }
    };
    vec![
        at("calle_1m1", -40.0, 0.6, 1.1, 90.0, 0.0),
        at("plaza_15m", -40.0, 0.6, 15.0, 90.0, -32.0),
        at("fachada_1m1", -52.0, -1.2, 1.1, 0.0, 4.0),
    ]
}

#[test]
fn village_street_shots() {
    let cache = tempfile::tempdir().unwrap();
    std::env::set_var("TERRACORSA_CACHE_DIR", cache.path());
    let regions_dir = cache.path().join("regions");
    fs::create_dir_all(&regions_dir).unwrap();
    fs::write(regions_dir.join("index-v1.json"), catalog_json()).unwrap();

    let store = RegionStore::from_cache_dir(cache.path());
    let region = synthetic_region();
    store.write_region_meta(&region).unwrap();
    let (nodes, ways) = village_extract();
    write_extract(&store.pbf_path(&region.id), &nodes, &ways);
    let mut state = RegionState::downloading(&region.id);
    state.status = RegionStatus::Ready;
    state.data_date = Some("2026-01-01".to_string());
    store.write_state(&state).unwrap();
    store
        .chunk_pbf(&region.id, &store.pbf_path(&region.id), ChunkOptions::default())
        .unwrap();
    assert!(store
        .region_covering(&BoundingBox::new(
            ORIGIN.0 - HALF_BOX_DEG,
            ORIGIN.1 - HALF_BOX_DEG,
            ORIGIN.0 + HALF_BOX_DEG,
            ORIGIN.1 + HALF_BOX_DEG,
        )
        .unwrap())
        .is_some());

    let out_dir = std::env::temp_dir().join(format!(
        "terracorsa_village_shots_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&out_dir);
    let summary = PipelineRunner::preview_with_source(&request(out_dir.clone()), OsmSource::Real)
        .expect("the synthetic village must build");
    assert!(
        summary.building_count >= 20,
        "expected the twenty houses of the street, got {}",
        summary.building_count
    );
    let scene = summary.preview_scene.as_ref().expect("preview scene");

    // The numbers the report quotes: triangles per house, for the houses alone.
    let (house_triangles, house_meshes) = summary
        .preview
        .meshes
        .iter()
        .filter(|mesh| mesh.name.starts_with("bldg_") || mesh.name.starts_with("roof_bldg_"))
        .fold((0usize, 0usize), |(triangles, meshes), mesh| {
            (triangles + mesh.index_count / 3, meshes + 1)
        });
    println!(
        "casas: {} · mallas: {house_meshes} · triángulos: {house_triangles} · \
         por casa: {:.1}",
        summary.building_count,
        house_triangles as f64 / summary.building_count.max(1) as f64
    );
    let materials: Vec<&str> = summary
        .preview
        .materials
        .iter()
        .filter(|material| {
            material.name.contains("facade")
                || material.name.contains("plaster")
                || material.name.contains("stone")
                || material.name.contains("brick")
                || material.name.contains("atlas")
        })
        .map(|material| material.name.as_str())
        .collect();
    println!("materiales de fachada: {materials:?}");
    println!("texturas: {}", scene.textures.len());

    if let Ok(dir) = std::env::var("TERRACORSA_VILLAGE_SHOTS") {
        let input = RenderInput {
            origin_lat: summary.preview.origin_lat,
            origin_lon: summary.preview.origin_lon,
            meshes: &summary.preview.meshes,
            materials: &summary.preview.materials,
            scene,
        };
        let picks: Vec<(usize, usize)> = std::env::var("TERRACORSA_VILLAGE_PICKS")
            .ok()
            .map(|text| {
                text.split(';')
                    .filter_map(|pair| {
                        let (x, y) = pair.split_once(',')?;
                        Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let views = render_views(&input, &cameras(), 960, 640, PathBuf::from(dir).as_path(), &picks)
            .expect("render the village");
        for view in &views {
            println!(
                "{} -> {} ({} triángulos)",
                view.name,
                view.path.display(),
                view.triangles_drawn
            );
            for (x, y, mesh) in &view.picked {
                println!("  pick {x},{y}: {}", mesh.as_deref().unwrap_or("cielo"));
            }
        }
    }

    let _ = fs::remove_dir_all(&out_dir);
    std::env::remove_var("TERRACORSA_CACHE_DIR");
}

