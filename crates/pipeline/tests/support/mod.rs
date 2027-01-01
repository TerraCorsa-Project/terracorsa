// SPDX-License-Identifier: AGPL-3.0-or-later

//! Minimal OpenStreetMap PBF writer for the region tests.
//!
//! The chunker reads real Geofabrik extracts, so a test that wants `place` nodes next to a road
//! has to hand it a real PBF. This writes the subset of the format the reader understands (plain
//! nodes and ways, one string table, uncompressed blobs), so the tests need no third-party data.

use std::fs;
use std::path::Path;

/// One OSM node to write.
pub struct Node {
    pub id: i64,
    pub lat: f64,
    pub lon: f64,
    pub tags: Vec<(&'static str, &'static str)>,
}

/// One OSM way to write.
pub struct Way {
    pub id: i64,
    pub refs: Vec<i64>,
    pub tags: Vec<(&'static str, &'static str)>,
}

/// Writes `nodes` and `ways` as an OSM PBF extract at `path`.
pub fn write_extract(path: &Path, nodes: &[Node], ways: &[Way]) {
    let mut strings: Vec<String> = vec![String::new()];
    let mut node_messages = Vec::new();
    for node in nodes {
        let mut message = Vec::new();
        varint_field(1, zigzag(node.id), &mut message);
        if !node.tags.is_empty() {
            let mut keys = Vec::new();
            let mut values = Vec::new();
            for (key, value) in &node.tags {
                varint(intern(&mut strings, key), &mut keys);
                varint(intern(&mut strings, value), &mut values);
            }
            bytes_field(2, &keys, &mut message);
            bytes_field(3, &values, &mut message);
        }
        varint_field(8, zigzag(units(node.lat)), &mut message);
        varint_field(9, zigzag(units(node.lon)), &mut message);
        node_messages.push(message);
    }

    let mut way_messages = Vec::new();
    for way in ways {
        let mut message = Vec::new();
        varint_field(1, way.id as u64, &mut message);
        if !way.tags.is_empty() {
            let mut keys = Vec::new();
            let mut values = Vec::new();
            for (key, value) in &way.tags {
                varint(intern(&mut strings, key), &mut keys);
                varint(intern(&mut strings, value), &mut values);
            }
            bytes_field(2, &keys, &mut message);
            bytes_field(3, &values, &mut message);
        }
        let mut refs = Vec::new();
        let mut previous = 0_i64;
        for reference in &way.refs {
            // `Way.refs` is delta coded, like the dense node columns.
            varint(zigzag(*reference - previous), &mut refs);
            previous = *reference;
        }
        bytes_field(8, &refs, &mut message);
        way_messages.push(message);
    }

    let mut string_table = Vec::new();
    for value in &strings {
        bytes_field(1, value.as_bytes(), &mut string_table);
    }

    let mut node_group = Vec::new();
    for message in &node_messages {
        bytes_field(1, message, &mut node_group);
    }
    let mut way_group = Vec::new();
    for message in &way_messages {
        bytes_field(3, message, &mut way_group);
    }

    let mut block = Vec::new();
    bytes_field(1, &string_table, &mut block);
    bytes_field(2, &node_group, &mut block);
    bytes_field(2, &way_group, &mut block);

    let mut header = Vec::new();
    bytes_field(4, b"OsmSchema-V0.6", &mut header);

    let mut file = Vec::new();
    file.extend(blob(b"OSMHeader", &header));
    file.extend(blob(b"OSMData", &block));
    fs::write(path, file).expect("write the synthetic extract");
}

/// One length-prefixed `BlobHeader` + `Blob` pair carrying `payload` uncompressed.
fn blob(kind: &[u8], payload: &[u8]) -> Vec<u8> {
    let mut data = Vec::new();
    bytes_field(1, payload, &mut data);

    let mut header = Vec::new();
    bytes_field(1, kind, &mut header);
    varint_field(3, data.len() as u64, &mut header);

    let mut out = (header.len() as u32).to_be_bytes().to_vec();
    out.extend(header);
    out.extend(data);
    out
}

/// Degrees in the integer grid of the format (granularity 100 nanodegrees).
fn units(degrees: f64) -> i64 {
    (degrees * 1e7).round() as i64
}

/// Index of `value` in the string table, appending it when it is new.
fn intern(strings: &mut Vec<String>, value: &str) -> u64 {
    match strings.iter().position(|known| known == value) {
        Some(index) => index as u64,
        None => {
            strings.push(value.to_string());
            (strings.len() - 1) as u64
        }
    }
}

fn varint(mut value: u64, out: &mut Vec<u8>) {
    loop {
        let byte = (value & 0x7f) as u8;
        value >>= 7;
        if value == 0 {
            out.push(byte);
            return;
        }
        out.push(byte | 0x80);
    }
}

fn zigzag(value: i64) -> u64 {
    ((value << 1) ^ (value >> 63)) as u64
}

fn key(field: u32, wire: u32, out: &mut Vec<u8>) {
    varint(((field as u64) << 3) | wire as u64, out);
}

fn varint_field(field: u32, value: u64, out: &mut Vec<u8>) {
    key(field, 0, out);
    varint(value, out);
}

fn bytes_field(field: u32, payload: &[u8], out: &mut Vec<u8>) {
    key(field, 2, out);
    varint(payload.len() as u64, out);
    out.extend_from_slice(payload);
}
