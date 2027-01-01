// SPDX-License-Identifier: AGPL-3.0-or-later

//! Decoding the DDS surfaces a `.kn5` embeds, with pixels that are known before the decode.

use terracorsa_ac_formats::dds::{
    decode_dds_rgba8, encode_dds_rgba8_mipmapped, parse_dds_header, DdsFormat, DDS_HEADER_BYTES,
};
use terracorsa_ac_formats::AcFormatsError;

/// A 128-byte DDS header with the given fields, followed by `data`.
fn dds_with_header(
    width: u32,
    height: u32,
    flags: u32,
    fourcc: &[u8; 4],
    bits: u32,
    masks: [u32; 4],
    mipmaps: u32,
    data: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(DDS_HEADER_BYTES + data.len());
    out.extend_from_slice(b"DDS ");
    out.extend_from_slice(&124_u32.to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&height.to_le_bytes());
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&0_u32.to_le_bytes()); // pitch or linear size
    out.extend_from_slice(&0_u32.to_le_bytes()); // depth
    out.extend_from_slice(&mipmaps.to_le_bytes());
    for _ in 0..11 {
        out.extend_from_slice(&0_u32.to_le_bytes());
    }
    out.extend_from_slice(&32_u32.to_le_bytes()); // pixel format size
    // DDPF_FOURCC for a compressed fourCC, DDPF_RGB when the channels carry masks.
    let pixel_flags = if fourcc == &[0; 4] { 0x40_u32 } else { 0x4 };
    out.extend_from_slice(&pixel_flags.to_le_bytes()); // pixel format flags
    out.extend_from_slice(fourcc);
    out.extend_from_slice(&bits.to_le_bytes());
    for mask in masks {
        out.extend_from_slice(&mask.to_le_bytes());
    }
    out.extend_from_slice(&0_u32.to_le_bytes()); // caps
    for _ in 0..4 {
        out.extend_from_slice(&0_u32.to_le_bytes());
    }
    assert_eq!(out.len(), DDS_HEADER_BYTES);
    out.extend_from_slice(data);
    out
}

#[test]
fn an_uncompressed_bgra_surface_decodes_to_its_known_pixels() {
    // Two pixels: blue-ish then red-ish, in BGRA order.
    let data = [10_u8, 20, 30, 255, 200, 100, 50, 128];
    let bytes = dds_with_header(
        2,
        1,
        0,
        &[0; 4],
        32,
        [0x00ff_0000, 0x0000_ff00, 0x0000_00ff, 0xff00_0000],
        1,
        &data,
    );
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.width, 2);
    assert_eq!(header.height, 1);
    assert_eq!(header.format, DdsFormat::Bgra8);
    assert_eq!(header.mipmaps, 1);
    let (width, height, rgba) = decode_dds_rgba8(&bytes).expect("decode");
    assert_eq!((width, height), (2, 1));
    assert_eq!(&rgba[0..4], &[30, 20, 10, 255]);
    assert_eq!(&rgba[4..8], &[50, 100, 200, 128]);
}

#[test]
fn an_uncompressed_rgba_surface_keeps_its_channel_order() {
    let data = [1_u8, 2, 3, 4, 5, 6, 7, 8];
    let bytes = dds_with_header(
        1,
        2,
        0,
        &[0; 4],
        32,
        [0x0000_00ff, 0x0000_ff00, 0x00ff_0000, 0xff00_0000],
        1,
        &data,
    );
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Rgba8);
    let (_, _, rgba) = decode_dds_rgba8(&bytes).expect("decode");
    assert_eq!(&rgba[0..4], &[1, 2, 3, 4]);
    assert_eq!(&rgba[4..8], &[5, 6, 7, 8]);
}

#[test]
fn an_uncompressed_24_bit_surface_decodes_as_bgr() {
    let data = [10_u8, 20, 30, 40, 50, 60];
    let bytes = dds_with_header(2, 1, 0, &[0; 4], 24, [0, 0, 0, 0], 1, &data);
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Bgr8);
    let (_, _, rgba) = decode_dds_rgba8(&bytes).expect("decode");
    assert_eq!(&rgba[0..4], &[30, 20, 10, 255]);
    assert_eq!(&rgba[4..8], &[60, 50, 40, 255]);
}

#[test]
fn a_bc1_surface_written_by_the_encoder_comes_back_close_to_the_source() {
    let rgba: Vec<u8> = (0..16 * 16)
        .flat_map(|index| {
            let x = index % 16;
            let y = index / 16;
            [(x * 16) as u8, (y * 16) as u8, 120, 255]
        })
        .collect();
    let bytes = encode_dds_rgba8_mipmapped(16, 16, &rgba).expect("encode");
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Bc1);
    assert!(header.mipmaps > 1, "the encoder writes a mip chain");
    let (width, height, decoded) = decode_dds_rgba8(&bytes).expect("decode");
    assert_eq!((width, height), (16, 16));
    // The first mip is decoded, not the chain: same size as the source.
    assert_eq!(decoded.len(), rgba.len());
    // A block compressor keeps four colours per 4×4 block, so the block means must match.
    for block in 0..16 {
        let mut source_mean = [0.0_f32; 3];
        let mut decoded_mean = [0.0_f32; 3];
        for ty in 0..4 {
            for tx in 0..4 {
                let x = (block % 4) * 4 + tx;
                let y = (block / 4) * 4 + ty;
                let at = (y * 16 + x) * 4;
                for channel in 0..3 {
                    source_mean[channel] += f32::from(rgba[at + channel]) / 16.0;
                    decoded_mean[channel] += f32::from(decoded[at + channel]) / 16.0;
                }
            }
        }
        for channel in 0..3 {
            let difference = (source_mean[channel] - decoded_mean[channel]).abs();
            assert!(
                difference < 12.0,
                "block {block} channel {channel}: {source_mean:?} vs {decoded_mean:?}"
            );
        }
    }
    // BC1 alpha of an opaque surface stays opaque.
    for texel in 0..256 {
        assert_eq!(decoded[texel * 4 + 3], 255);
    }
}

#[test]
fn a_bc3_surface_keeps_its_alpha_gradient() {
    let rgba: Vec<u8> = (0..32 * 32)
        .flat_map(|index| {
            let x = index % 32;
            let alpha = if x < 16 { 0 } else { 255 };
            [200, 60, 30, alpha]
        })
        .collect();
    let bytes = encode_dds_rgba8_mipmapped(32, 32, &rgba).expect("encode");
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Bc3);
    let (_, _, decoded) = decode_dds_rgba8(&bytes).expect("decode");
    // Left half transparent, right half opaque, within the tolerance of a block codec.
    assert!(decoded[3] < 20, "left alpha {}", decoded[3]);
    let right = (24 * 32 + 24) * 4 + 3;
    assert!(decoded[right] > 235, "right alpha {}", decoded[right]);
}

#[test]
fn a_dx10_header_names_its_block_format() {
    let mut bytes = dds_with_header(4, 4, 0, b"DX10", 0, [0, 0, 0, 0], 1, &[]);
    // The DX10 extension: dxgiFormat, resourceDimension, misc, arraySize, miscFlags2.
    bytes.extend_from_slice(&77_u32.to_le_bytes());
    bytes.extend_from_slice(&[0_u8; 16]);
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Bc3);
    // A BC7 surface is named but not decoded: the caller reports it instead of painting a guess.
    let mut bc7 = dds_with_header(4, 4, 0, b"DX10", 0, [0, 0, 0, 0], 1, &[]);
    bc7.extend_from_slice(&98_u32.to_le_bytes());
    bc7.extend_from_slice(&[0_u8; 16]);
    let header = parse_dds_header(&bc7).expect("header");
    assert_eq!(header.format, DdsFormat::Bc7);
    assert!(!header.format.is_decodable());
    match decode_dds_rgba8(&bc7) {
        Err(AcFormatsError::Dds(message)) => assert!(message.contains("BC7"), "{message}"),
        other => panic!("BC7 must be reported, not decoded: {other:?}"),
    }
}

#[test]
fn a_surface_shorter_than_its_blocks_is_an_error_and_not_a_panic() {
    let bytes = dds_with_header(64, 64, 0, b"DXT1", 0, [0, 0, 0, 0], 1, &[0u8; 8]);
    assert!(decode_dds_rgba8(&bytes).is_err());
    // Not a DDS at all.
    assert!(parse_dds_header(b"nope").is_err());
    assert!(decode_dds_rgba8(b"").is_err());
}

#[test]
fn a_sixteen_bit_masked_surface_is_expanded() {
    // One RGB565 pixel: pure red is 0xF800, in little-endian bytes.
    let bytes = dds_with_header(1, 1, 0, &[0; 4], 16, [0xf800, 0x07e0, 0x001f, 0], 1, &[0x00, 0xf8]);
    let header = parse_dds_header(&bytes).expect("header");
    assert_eq!(header.format, DdsFormat::Rgb565);
    let (_, _, rgba) = decode_dds_rgba8(&bytes).expect("decode");
    assert_eq!(&rgba[0..4], &[255, 0, 0, 255]);
}
