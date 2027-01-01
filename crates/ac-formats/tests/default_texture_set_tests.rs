// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Las texturas procedurales por defecto se dibujan por nombre y una sola vez: el juego que pide
//! un trozo no paga las que no enlaza, y el hueco del atlas de árboles queda vacío cuando la foto
//! lo va a llenar. Lo que se escribe en el `.kn5` tiene que ser lo mismo de siempre.

use terracorsa_ac_formats::{
    default_textures_named, generate_procedural_png, prepare_single_kn5_scene_consuming,
    Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, ProceduralTextureKind, TrackPackageInput, TrackSpawns,
    TREE_ATLAS_SIZE,
};

/// Un triángulo que dibuja el material `material_id`, para que el atlas de árboles quede enlazado.
fn scene_drawing(material_id: usize) -> Kn5Scene {
    let verts = vec![
        Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
        Kn5Vertex::new([1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
    ];
    let mut scene = Kn5Scene::with_default_assets().expect("assets");
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(Kn5Mesh::visual(
            "TREE_c0_0_0_lod1",
            verts,
            vec![0, 1, 2],
            material_id,
        )));
    }
    scene
}

fn atlas_of(scene: &Kn5Scene) -> Option<Vec<u8>> {
    scene
        .textures
        .iter()
        .find(|texture| texture.name == "tree_atlas.png")
        .map(|texture| texture.data.clone())
}

#[test]
fn only_the_textures_named_are_drawn_and_they_keep_their_order() {
    let drawn = default_textures_named(&["grass.png", "tree_atlas.png", "brick.png"])
        .expect("texturas por nombre");
    let names: Vec<&str> = drawn.iter().map(|texture| texture.name.as_str()).collect();
    assert_eq!(
        names,
        vec!["grass.png", "tree_atlas.png", "brick.png"],
        "el orden tiene que ser el del juego por defecto, que es el que numera el .kn5"
    );
    let grass = generate_procedural_png(ProceduralTextureKind::Grass, 256).expect("grass");
    assert_eq!(drawn[0].data, grass, "la textura dibujada cambió de bytes");

    // El segundo trozo que pide las mismas no las vuelve a dibujar, y recibe lo mismo.
    let again = default_textures_named(&["grass.png"]).expect("texturas por nombre");
    assert_eq!(again.len(), 1);
    assert_eq!(again[0].data, drawn[0].data, "la caché devolvió otros bytes");
}

#[test]
fn a_photographic_atlas_leaves_the_procedural_one_out_and_nothing_else_empty() {
    let photographic = generate_procedural_png(ProceduralTextureKind::Brick, 256).expect("foto");
    let input = TrackPackageInput {
        slug: "atlas".to_string(),
        kn5_chunks: vec![terracorsa_ac_formats::Kn5ChunkInput::new(
            "terrain.kn5",
            scene_drawing(terracorsa_ac_formats::default_material_index("mat_tree")),
        )],
        tree_atlas_png: Some(photographic.clone()),
        ..Default::default()
    };
    let prepared = prepare_single_kn5_scene_consuming(
        &input,
        0,
        scene_drawing(terracorsa_ac_formats::default_material_index("mat_tree")),
        &TrackSpawns::default(),
        false,
    )
    .expect("escena preparada");
    assert_eq!(
        atlas_of(&prepared),
        Some(photographic),
        "el atlas de árboles tiene que ser el de la foto"
    );
    assert!(
        prepared
            .textures
            .iter()
            .all(|texture| !texture.data.is_empty()),
        "ninguna textura del .kn5 puede quedarse vacía"
    );
}

#[test]
fn without_a_photograph_the_procedural_atlas_is_still_drawn() {
    let input = TrackPackageInput {
        slug: "atlas".to_string(),
        kn5_chunks: vec![terracorsa_ac_formats::Kn5ChunkInput::new(
            "terrain.kn5",
            scene_drawing(terracorsa_ac_formats::default_material_index("mat_tree")),
        )],
        tree_atlas_png: None,
        ..Default::default()
    };
    let prepared = prepare_single_kn5_scene_consuming(
        &input,
        0,
        scene_drawing(terracorsa_ac_formats::default_material_index("mat_tree")),
        &TrackSpawns::default(),
        false,
    )
    .expect("escena preparada");
    let procedural =
        generate_procedural_png(ProceduralTextureKind::TreeAtlas, TREE_ATLAS_SIZE).expect("atlas");
    assert_eq!(
        atlas_of(&prepared),
        Some(procedural),
        "sin foto, el atlas de árboles tiene que ser el procedural de siempre"
    );
}
