// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! A track folder belongs to TerraCorsa only where TerraCorsa wrote: a new export retires what
//! the previous one generated (its manifest) and never touches anything else, inside the folder.

use std::fs;
use std::path::{Path, PathBuf};

use terracorsa_ac_formats::{
    prune_previous_export, AssettoCorsaExporter, AttributionSource, CspLiveConfig, Kn5ChunkInput,
    Kn5Mesh, Kn5Node, Kn5Scene, Kn5Vertex, SimExporter, StreetLightInput, TrackKind,
    TrackPackageInput, TrackSpawns, CARD_PREVIEW_HEIGHT, CARD_PREVIEW_WIDTH, TRACK_MANIFEST_NAME,
};

fn tmp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("tc66_cleanup_{tag}"));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("carpeta temporal");
    dir
}

fn scene(mesh_name: &str) -> Kn5Scene {
    let mut scene = Kn5Scene::with_default_assets().unwrap();
    let mesh = Kn5Mesh::visual(
        mesh_name,
        vec![
            Kn5Vertex::new([-4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
            Kn5Vertex::new([4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
            Kn5Vertex::new([4.0, 0.0, 50.0], [0.0, 1.0, 0.0], [1.0, 1.0]),
            Kn5Vertex::new([-4.0, 0.0, 50.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
        ],
        vec![0, 1, 2, 0, 2, 3],
        0,
    );
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.push(Kn5Node::Mesh(mesh));
    }
    scene
}

/// A small mountain test stage with exactly the chunks asked for.
fn package(chunks: &[&str]) -> TrackPackageInput {
    TrackPackageInput {
        slug: "tramo_prueba".to_string(),
        name: "Tramo de montaña de prueba".to_string(),
        description: "Tramo de prueba".to_string(),
        country: "España".to_string(),
        city: String::new(),
        author: "TerraCorsa".to_string(),
        tags: vec!["rally".to_string()],
        track_kind: TrackKind::RallyStage,
        length_m: 50.0,
        width_m: 8.0,
        pitboxes: 2,
        grid_slots: None,
        origin_lat: 40.0,
        origin_lon: -1.0,
        data_sources: vec![AttributionSource::OpenStreetMap],
        provider_attributions: Vec::new(),
        kn5_chunks: chunks
            .iter()
            .enumerate()
            .map(|(i, name)| Kn5ChunkInput::new(*name, scene(&format!("1ROAD_{i}"))))
            .collect(),
        spawns: TrackSpawns::default(),
        fast_lane: vec![
            terracorsa_ac_formats::AiSplinePoint::new([0.0, 0.0, 0.0], 4.0),
            terracorsa_ac_formats::AiSplinePoint::new([0.0, 0.0, 50.0], 4.0),
        ],
        street_lights: vec![StreetLightInput::default()],
        cameras: Vec::new(),
        outline_points: Vec::new(),
        sun_pitch_deg: 35.0,
        sun_heading_deg: 45.0,
        enable_csp_live: false,
        csp_live_config: CspLiveConfig::default(),
        terrain_ortho_texture: None,
        terrain_tiles: Vec::new(),
        terrain_tile_size_m: 0.0,
        used_surfaces: Vec::new(),
        preview_photo: None,
        photo_textures: Vec::new(),
        tree_atlas_png: None,
        sign_atlas_png: None,
        flat_terrain_by_choice: false,
    }
}

fn export(pkg: &TrackPackageInput, dir: &Path) {
    AssettoCorsaExporter::new()
        .export(pkg, dir)
        .expect("exportar el tramo");
}

#[test]
fn a_second_export_retires_what_the_first_wrote_and_keeps_hand_placed_files() {
    let dir = tmp_dir("segunda");
    export(&package(&["capa_a.kn5", "capa_b.kn5"]), &dir);

    let manifest = fs::read_to_string(dir.join(TRACK_MANIFEST_NAME)).expect("manifiesto");
    assert!(manifest.lines().any(|line| line == "capa_b.kn5"));
    assert!(manifest.lines().any(|line| line == "models.ini"));

    // Lo que el usuario deja a mano en la carpeta no lo ha escrito el exportador.
    fs::write(dir.join("nota_del_usuario.txt"), "no tocar").unwrap();
    fs::write(dir.join("data/ajuste_personal.ini"), "[MIO]\nX=1\n").unwrap();

    export(&package(&["capa_a.kn5"]), &dir);

    assert!(!dir.join("capa_b.kn5").exists(), "el .kn5 viejo se retira");
    assert!(dir.join("capa_a.kn5").exists(), "el .kn5 nuevo está");
    assert!(dir.join("models.ini").exists());
    assert_eq!(
        fs::read_to_string(dir.join("nota_del_usuario.txt")).unwrap(),
        "no tocar"
    );
    assert!(
        dir.join("data/ajuste_personal.ini").exists(),
        "un fichero ajeno dentro de data/ se queda"
    );

    let manifest = fs::read_to_string(dir.join(TRACK_MANIFEST_NAME)).expect("manifiesto");
    assert!(!manifest.lines().any(|line| line == "capa_b.kn5"));
}

#[test]
fn a_folder_from_before_the_manifest_loses_only_the_known_names() {
    let dir = tmp_dir("legado");
    fs::create_dir_all(dir.join("data")).unwrap();
    fs::create_dir_all(dir.join("ui")).unwrap();
    fs::write(dir.join("roads.kn5"), b"viejo").unwrap();
    fs::write(dir.join("buildings.kn5"), b"viejo").unwrap();
    fs::write(dir.join("models.ini"), b"viejo".as_slice()).unwrap();
    fs::write(dir.join("data/surfaces.ini"), "viejo").unwrap();
    fs::write(dir.join("map.png"), b"viejo").unwrap();
    fs::write(dir.join("personal.txt"), "mio").unwrap();
    fs::write(dir.join("data/personal.ini"), "mio").unwrap();

    export(&package(&["capa_a.kn5"]), &dir);

    for gone in ["roads.kn5", "buildings.kn5"] {
        assert!(!dir.join(gone).exists(), "{gone} era de una exportación vieja");
    }
    // Lo que sí se vuelve a escribir se rehace, no se queda el de antes.
    assert_ne!(
        fs::read(dir.join("map.png")).unwrap(),
        b"viejo".as_slice(),
        "map.png se rehace"
    );
    assert_ne!(
        fs::read_to_string(dir.join("data/surfaces.ini")).unwrap(),
        "viejo"
    );
    assert_eq!(fs::read_to_string(dir.join("personal.txt")).unwrap(), "mio");
    assert_eq!(
        fs::read_to_string(dir.join("data/personal.ini")).unwrap(),
        "mio"
    );
    let models = fs::read_to_string(dir.join("models.ini")).unwrap();
    assert!(models.contains("capa_a.kn5"), "models.ini se reescribe");
}

#[test]
fn manifest_paths_that_leave_the_folder_are_ignored() {
    let base = tmp_dir("rutas");
    let dir = base.join("pista");
    fs::create_dir_all(&dir).unwrap();
    let outside = base.join("fuera.txt");
    fs::write(&outside, "no tocar").unwrap();
    fs::write(dir.join("viejo.kn5"), b"viejo").unwrap();

    let absolute = outside.to_string_lossy().into_owned();
    fs::write(
        dir.join(TRACK_MANIFEST_NAME),
        format!("../fuera.txt\n{absolute}\ndata/../viejo.kn5\nviejo.kn5\n"),
    )
    .unwrap();

    prune_previous_export(&dir).expect("limpiar");

    assert!(outside.exists(), "una ruta absoluta no puede sacar la limpieza");
    assert!(base.join("fuera.txt").exists(), "ni un ..");
    assert!(!dir.join("viejo.kn5").exists(), "la entrada válida sí se borra");
}

#[cfg(unix)]
#[test]
fn a_symlink_inside_the_folder_never_deletes_its_target() {
    use std::os::unix::fs::symlink;

    let base = tmp_dir("enlaces");
    let dir = base.join("pista");
    fs::create_dir_all(&dir).unwrap();
    let outside_file = base.join("secreto.txt");
    fs::write(&outside_file, "no tocar").unwrap();
    let outside_dir = base.join("ui_ajena");
    fs::create_dir_all(&outside_dir).unwrap();
    fs::write(outside_dir.join("preview.png"), b"ajena").unwrap();

    symlink(&outside_file, dir.join("enlace.txt")).unwrap();
    symlink(&outside_dir, dir.join("ui")).unwrap();
    fs::write(
        dir.join(TRACK_MANIFEST_NAME),
        "enlace.txt\nui/preview.png\n",
    )
    .unwrap();

    prune_previous_export(&dir).expect("limpiar");

    assert_eq!(fs::read_to_string(&outside_file).unwrap(), "no tocar");
    assert!(outside_dir.join("preview.png").exists());
}

#[test]
fn the_content_manager_card_images_are_written_at_card_size_and_are_not_empty() {
    let dir = tmp_dir("tarjetas");
    export(&package(&["capa_a.kn5"]), &dir);

    for rel in ["ui/preview.png", "ui/outline.png"] {
        let bytes = fs::read(dir.join(rel)).expect("imagen de la tarjeta de CM");
        assert!(
            bytes.len() > 2_000,
            "{rel} pesa {} bytes, no es una imagen de verdad",
            bytes.len()
        );
        let (w, h, rgba) = decode_rgba_png(&bytes);
        assert_eq!((w, h), (CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT), "{rel}");
        assert_eq!(rgba.len(), (w * h * 4) as usize);
        assert!(
            rgba.iter().skip(3).step_by(4).any(|&alpha| alpha == 255),
            "{rel} tiene que pintar algo"
        );
    }
}

fn decode_rgba_png(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("cabecera png");
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).expect("datos png");
    assert_eq!(info.color_type, png::ColorType::Rgba);
    buf.truncate(info.buffer_size());
    (info.width, info.height, buf)
}
