// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! DDS comprimido con mipmaps: BC1 para lo opaco, BC3 cuando hay alfa, y todas las texturas de
//! un `.kn5` salen así.

use terracorsa_ac_formats::{
    encode_dds_rgba8_mipmapped, write_kn5_bytes, Kn5Scene, KN5_MAGIC,
};

fn dds_header(bytes: &[u8]) -> (u32, u32, u32, [u8; 4]) {
    assert_eq!(&bytes[..4], b"DDS ");
    let height = u32::from_le_bytes(bytes[12..16].try_into().unwrap());
    let width = u32::from_le_bytes(bytes[16..20].try_into().unwrap());
    let mips = u32::from_le_bytes(bytes[28..32].try_into().unwrap());
    let fourcc: [u8; 4] = bytes[84..88].try_into().unwrap();
    (width, height, mips, fourcc)
}

fn solid_rgba(width: u32, height: u32, rgba: [u8; 4]) -> Vec<u8> {
    let mut out = Vec::with_capacity((width * height * 4) as usize);
    for _ in 0..(width * height) {
        out.extend_from_slice(&rgba);
    }
    out
}

#[test]
fn opaque_textures_are_bc1_with_the_full_mip_chain() {
    let dds = encode_dds_rgba8_mipmapped(8, 8, &solid_rgba(8, 8, [210, 40, 30, 255]))
        .expect("dds bc1");
    let (width, height, mips, fourcc) = dds_header(&dds);
    assert_eq!((width, height, mips), (8, 8, 4), "8→4→2→1");
    assert_eq!(&fourcc, b"DXT1");

    // 8×8 y sus mips: (2×2 + 1×1 + 1×1 + 1×1) bloques de 8 bytes.
    assert_eq!(dds.len(), 128 + (4 + 1 + 1 + 1) * 8);

    let mut rgba = vec![0_u8; 8 * 8 * 4];
    texpresso::Format::Bc1.decompress(&dds[128..], 8, 8, &mut rgba);
    let centre = &rgba[(4 * 8 + 4) * 4..(4 * 8 + 4) * 4 + 4];
    assert!(
        centre[0].abs_diff(210) <= 6
            && centre[1].abs_diff(40) <= 6
            && centre[2].abs_diff(30) <= 6,
        "el bloque decodificado no conserva el color: {centre:?}"
    );
}

#[test]
fn an_alpha_channel_switches_the_texture_to_bc3() {
    let mut rgba = solid_rgba(8, 8, [40, 120, 60, 255]);
    for pixel in rgba.as_chunks_mut::<4>().0.iter_mut().take(32) {
        pixel[3] = 0;
    }
    let dds = encode_dds_rgba8_mipmapped(8, 8, &rgba).expect("dds bc3");
    let (width, height, mips, fourcc) = dds_header(&dds);
    assert_eq!((width, height, mips), (8, 8, 4));
    assert_eq!(&fourcc, b"DXT5", "el alfa necesita BC3");
    assert_eq!(dds.len(), 128 + (4 + 1 + 1 + 1) * 16);

    let mut decoded = vec![0_u8; 8 * 8 * 4];
    texpresso::Format::Bc3.decompress(&dds[128..], 8, 8, &mut decoded);
    assert!(decoded[3] < 16, "la mitad izquierda era transparente");
    let right = (5 * 8 + 6) * 4 + 3;
    assert!(decoded[right] > 240, "la mitad derecha era opaca");
}

fn read_i32(bytes: &[u8], cursor: &mut usize) -> i32 {
    let value = i32::from_le_bytes(bytes[*cursor..*cursor + 4].try_into().unwrap());
    *cursor += 4;
    value
}

fn read_string(bytes: &[u8], cursor: &mut usize) -> String {
    let len = read_i32(bytes, cursor) as usize;
    let text = String::from_utf8(bytes[*cursor..*cursor + len].to_vec()).unwrap();
    *cursor += len;
    text
}

#[test]
fn every_texture_written_into_the_kn5_is_a_dds_with_mips() {
    let scene = Kn5Scene::with_default_assets().expect("default assets");
    let (bytes, _) = write_kn5_bytes(&scene).expect("write kn5");
    assert_eq!(&bytes[..KN5_MAGIC.len()], KN5_MAGIC);

    let mut cursor = KN5_MAGIC.len() + 4;
    let textures = read_i32(&bytes, &mut cursor);
    assert!(textures > 10, "la escena de pruebas trae las texturas base");
    let mut names = Vec::new();
    for _ in 0..textures {
        let _active = read_i32(&bytes, &mut cursor);
        let name = read_string(&bytes, &mut cursor);
        let len = read_i32(&bytes, &mut cursor) as usize;
        let data = &bytes[cursor..cursor + len];
        cursor += len;
        assert!(name.ends_with(".dds"), "textura sin extensión DDS: {name}");
        assert_eq!(&data[..4], b"DDS ", "textura sin cabecera DDS: {name}");
        let (_, _, mips, fourcc) = dds_header(data);
        assert!(mips > 1, "la textura {name} no lleva mipmaps");
        assert!(
            &fourcc == b"DXT1" || &fourcc == b"DXT5",
            "formato inesperado en {name}: {fourcc:?}"
        );
        names.push(name);
    }

    let materials = read_i32(&bytes, &mut cursor);
    let mut bindings = Vec::new();
    for _ in 0..materials {
        let _name = read_string(&bytes, &mut cursor);
        let _shader = read_string(&bytes, &mut cursor);
        cursor += 1; // blend
        cursor += 1; // alpha tested
        let _depth = read_i32(&bytes, &mut cursor);
        let properties = read_i32(&bytes, &mut cursor);
        for _ in 0..properties {
            let _property = read_string(&bytes, &mut cursor);
            cursor += 40;
        }
        let mappings = read_i32(&bytes, &mut cursor);
        for _ in 0..mappings {
            let _slot_name = read_string(&bytes, &mut cursor);
            let _slot = read_i32(&bytes, &mut cursor);
            let texture = read_string(&bytes, &mut cursor);
            bindings.push(texture);
        }
    }
    assert!(!bindings.is_empty());
    for texture in bindings {
        assert!(
            texture.ends_with(".dds"),
            "un material sigue apuntando a {texture}"
        );
        assert!(
            names.iter().any(|name| name == &texture),
            "el material apunta a una textura que no está en el .kn5: {texture}"
        );
    }
}
