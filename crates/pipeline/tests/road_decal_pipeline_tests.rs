// SPDX-License-Identifier: AGPL-3.0-or-later

//! The road reaches the preview with its relief and its decals.

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

#[test]
fn both_crates_agree_on_the_decal_atlas_grid() {
    use terracorsa_ac_formats::kn5;
    use terracorsa_road_solver::surface::decals;

    assert_eq!(
        decals::DECAL_ATLAS_COLUMNS, kn5::DECAL_ATLAS_COLUMNS,
        "the mesh generator and the painter disagree on the columns of the decal atlas"
    );
    assert_eq!(
        decals::DECAL_ATLAS_ROWS, kn5::DECAL_ATLAS_ROWS,
        "the mesh generator and the painter disagree on the rows of the decal atlas"
    );
    // Every kind of decal samples a cell that exists, and the two crates number them the same.
    let cells = [
        (
            decals::DecalKind::PatchFresh.atlas_cell(),
            kn5::DECAL_CELL_PATCH_DARK,
        ),
        (
            decals::DecalKind::PatchChipSeal.atlas_cell(),
            kn5::DECAL_CELL_PATCH_CHIPSEAL,
        ),
        (
            decals::DecalKind::TarCrack.atlas_cell(),
            kn5::DECAL_CELL_TAR_CRACK,
        ),
        (
            decals::DecalKind::TarCrackAcross.atlas_cell(),
            kn5::DECAL_CELL_TAR_CRACK,
        ),
        (
            decals::DecalKind::Manhole.atlas_cell(),
            kn5::DECAL_CELL_MANHOLE,
        ),
        (
            decals::DecalKind::BrokenEdge.atlas_cell(),
            kn5::DECAL_CELL_BROKEN_EDGE,
        ),
        (
            decals::DecalKind::LaneOil.atlas_cell(),
            kn5::DECAL_CELL_LANE_OIL,
        ),
    ];
    for (mesh_cell, paint_cell) in cells {
        assert_eq!(mesh_cell, paint_cell);
        assert!(mesh_cell < kn5::DECAL_ATLAS_COLUMNS * kn5::DECAL_ATLAS_ROWS);
        let [u0, v0, u1, v1] = kn5::decal_uv(mesh_cell);
        assert!(u0 < u1 && v0 < v1, "cell {mesh_cell} has an empty rectangle");
        assert!((0.0..=1.0).contains(&u0) && (0.0..=1.0).contains(&v1));
    }
}

#[test]
fn the_preview_serves_the_carriageway_relief_and_its_decals() {
    let out = std::env::temp_dir().join(format!(
        "terracorsa_decal_pipeline_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&out);
    let req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Fast,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    let summary = PipelineRunner::preview_with_source(&req, OsmSource::Demo).expect("preview");
    let scene = summary.preview_scene.as_ref().expect("preview buffers");

    // The carriageway is a multi-layer material whose aggregate relief is the detail normal map
    // the .kn5 binds, so the viewer and the .kn5 agree.
    let asphalt = summary
        .preview
        .materials
        .iter()
        .find(|m| m.name == "mat_asphalt")
        .expect("mat_asphalt");
    assert_eq!(asphalt.shader, "ksMultilayer_fresnel_nm");
    assert_eq!(
        asphalt.detail_normal_texture.as_deref(),
        Some("asphalt_grain_normal.png"),
        "the detail normal map of the carriageway must reach the preview"
    );
    assert!(scene.texture("asphalt_grain_normal.png").is_some());

    // The decals are gear blended over the road: one material, one atlas, no depth write.
    let decals = summary
        .preview
        .materials
        .iter()
        .find(|m| m.name == "mat_decals")
        .expect("mat_decals");
    assert_eq!(decals.blend, "alpha_blend");
    assert!(!decals.alpha_tested);
    assert_eq!(decals.diffuse_texture.as_deref(), Some("decals.png"));
    assert!(scene.texture("decals.png").is_some());
    assert!(
        summary
            .preview
            .meshes
            .iter()
            .any(|m| m.material == "mat_decals" && m.index_count > 0),
        "the synthetic scene must carry decal meshes on its asphalt"
    );
    // And they are named as overlays, never as a collision surface.
    for mesh in summary
        .preview
        .meshes
        .iter()
        .filter(|m| m.material == "mat_decals")
    {
        assert!(mesh.name.starts_with("decals_"), "{}", mesh.name);
    }

    let _ = std::fs::remove_dir_all(&out);
}
