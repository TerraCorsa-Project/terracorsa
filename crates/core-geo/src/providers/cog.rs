// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Reads a window out of a cloud-optimised GeoTIFF with byte ranges, without fetching the file:
//! national reliefs are published as files of tens of gigabytes.

use crate::error::{GeoError, Result};
use crate::providers::spain::{decompress_tiff_chunk, undo_tiff_predictor};
use crate::types::GeoRaster;

/// `read(start, len)`: the bytes of the file from `start`, fewer at its end.
pub(crate) type RangeReader<'a> = dyn Fn(u64, u64) -> Result<Vec<u8>> + 'a;

/// First read: the header and, in most files, every directory.
const HEAD_BYTES: u64 = 65_536;
/// Unwanted bytes read along rather than making another request.
const JOIN_GAP: u64 = 32_768;
const MAX_RUN: u64 = 8 << 20;
/// Tables and chunks past these sizes mean a file this reader misread.
const MAX_TABLE_BYTES: u64 = 32 << 20;
const MAX_CHUNK_BYTES: u64 = 64 << 20;
const MAX_LEVELS: usize = 16;
const NO_DATA: f32 = -9999.0;

/// One resolution of the file.
#[derive(Debug, Clone)]
struct Level {
    width: u64,
    height: u64,
    tile_w: u64,
    tile_h: u64,
    compression: u16,
    predictor: u16,
    offsets: Table,
    counts: Table,
    /// Ground size of a cell.
    cell: [f64; 2],
}

/// Where an array of integers lives: `width` bytes each, `count` of them.
#[derive(Debug, Clone, Copy)]
struct Table {
    at: u64,
    width: u64,
    count: u64,
}

/// The header of an open file.
#[derive(Debug)]
pub(crate) struct CogFile {
    /// Outer north-west corner.
    west: f64,
    north: f64,
    no_data: Option<f32>,
    levels: Vec<Level>,
}

struct Head<'a> {
    bytes: Vec<u8>,
    start: u64,
    read: &'a RangeReader<'a>,
}

impl Head<'_> {
    /// `len` bytes at `at`, read again from there when the buffer does not hold them.
    fn at(&mut self, at: u64, len: u64) -> Result<&[u8]> {
        let held = self.start + self.bytes.len() as u64;
        if at < self.start || at.saturating_add(len) > held {
            if len > MAX_TABLE_BYTES {
                return Err(bad("table too big"));
            }
            self.bytes = (self.read)(at, len.max(8192))?;
            self.start = at;
        }
        let from = (at - self.start) as usize;
        self.bytes
            .get(from..from + len as usize)
            .ok_or_else(|| bad("the file ends too soon"))
    }
}

fn bad(why: &str) -> GeoError {
    GeoError::ParseError(format!("cloud-optimised GeoTIFF: {why}"))
}

/// Little-endian integer of any width up to eight bytes.
fn uint(bytes: &[u8]) -> u64 {
    bytes.iter().rev().fold(0, |acc, b| (acc << 8) | u64::from(*b))
}

impl CogFile {
    /// Reads the directories. Only little-endian tiled 32-bit float files are taken, classic or
    /// BigTIFF, which is how every relief of this kind is published.
    pub fn open(read: &RangeReader) -> Result<Self> {
        let mut head = Head {
            bytes: read(0, HEAD_BYTES)?,
            start: 0,
            read,
        };
        let big = match head.at(0, 4)? {
            [b'I', b'I', 42, 0] => false,
            [b'I', b'I', 43, 0] => true,
            _ => return Err(bad("not a little-endian TIFF")),
        };
        let mut next = if big { uint(head.at(8, 8)?) } else { uint(head.at(4, 4)?) };
        let (count_len, entry_len, inline) = if big { (8, 20, 8) } else { (2, 12, 4) };

        let mut file = Self {
            west: 0.0,
            north: 0.0,
            no_data: None,
            levels: Vec::new(),
        };
        let mut cell = None;
        for _ in 0..MAX_LEVELS {
            if next == 0 {
                break;
            }
            let entries = uint(head.at(next, count_len)?);
            if entries > 512 {
                return Err(bad("directory too long"));
            }
            let body = next + count_len;
            let dir = head.at(body, entries * entry_len + inline)?.to_vec();
            next = uint(&dir[(entries * entry_len) as usize..]);

            let mut ints = std::collections::HashMap::new();
            let mut tables = std::collections::HashMap::new();
            for i in 0..entries {
                let e = &dir[(i * entry_len) as usize..((i + 1) * entry_len) as usize];
                let (tag, kind) = (uint(&e[0..2]), uint(&e[2..4]));
                let width = match kind {
                    1 | 2 => 1,
                    3 => 2,
                    4 => 4,
                    12 | 16 => 8,
                    _ => continue,
                };
                let half = inline as usize;
                let count = uint(&e[4..4 + half]);
                let value = &e[4 + half..];
                let fits = count.saturating_mul(width) <= inline;
                let at = if fits {
                    body + i * entry_len + 4 + inline
                } else {
                    uint(value)
                };
                if fits && kind != 12 {
                    ints.insert(tag, uint(&value[..width as usize]));
                }
                tables.insert(tag, Table { at, width, count });
            }
            let int = |tag: u64, default: u64| ints.get(&tag).copied().unwrap_or(default);

            if file.levels.is_empty() {
                let mut doubles = |tag: u64, n: u64| -> Result<Vec<f64>> {
                    let table = tables
                        .get(&tag)
                        .filter(|t| t.count >= n && t.width == 8)
                        .ok_or_else(|| bad("not georeferenced"))?;
                    Ok(head
                        .at(table.at, n * 8)?
                        .chunks_exact(8)
                        .map(|b| f64::from_bits(uint(b)))
                        .collect())
                };
                let scale = doubles(33550, 2)?;
                let tie = doubles(33922, 6)?;
                if !(scale[0] > 0.0 && scale[1] > 0.0) {
                    return Err(bad("cell size"));
                }
                // The registry of the raster space: 2 means the tie is the centre of a cell.
                let mut half = 0.0;
                if let Some(keys) = tables.get(&34735).filter(|t| t.count <= 4096) {
                    let raw = head.at(keys.at, keys.count * 2)?;
                    let keys: Vec<u64> = raw.chunks_exact(2).map(uint).collect();
                    if keys.chunks_exact(4).skip(1).any(|k| k[0] == 1025 && k[3] == 2) {
                        half = 0.5;
                    }
                }
                file.west = tie[3] - (tie[0] + half) * scale[0];
                file.north = tie[4] + (tie[1] + half) * scale[1];
                if let Some(text) = tables.get(&42113).filter(|t| t.count < 64) {
                    let raw = head.at(text.at, text.count)?;
                    file.no_data = String::from_utf8_lossy(raw)
                        .trim_end_matches('\0')
                        .trim()
                        .parse()
                        .ok();
                }
                cell = Some((scale[0], scale[1], int(256, 0) as f64, int(257, 0) as f64));
            }
            // Masks carry bit 4 of the subfile type; they are not relief.
            if int(254, 0) & 4 != 0 {
                continue;
            }
            let (Some(offsets), Some(counts)) = (tables.get(&324), tables.get(&325)) else {
                return Err(bad("not tiled"));
            };
            if int(258, 1) != 32 || int(339, 1) != 3 {
                return Err(bad("samples are not 32-bit floats"));
            }
            let (sx, sy, full_w, full_h) = cell.ok_or_else(|| bad("not georeferenced"))?;
            let level = Level {
                width: int(256, 0),
                height: int(257, 0),
                tile_w: int(322, 0),
                tile_h: int(323, 0),
                compression: int(259, 1) as u16,
                predictor: int(317, 1) as u16,
                offsets: *offsets,
                counts: *counts,
                cell: [
                    sx * full_w / int(256, 1).max(1) as f64,
                    sy * full_h / int(257, 1).max(1) as f64,
                ],
            };
            let tiles = level.width.div_ceil(level.tile_w.max(1))
                * level.height.div_ceil(level.tile_h.max(1));
            if level.tile_w == 0
                || level.tile_h == 0
                || level.tile_w > 4096
                || level.tile_h > 4096
                || level.offsets.count < tiles
                || level.counts.count < tiles
            {
                return Err(bad("tile layout"));
            }
            file.levels.push(level);
        }
        if file.levels.is_empty() {
            return Err(bad("no image"));
        }
        Ok(file)
    }

    /// The cells over `[west, south, east, north]` plus one around, from the coarsest resolution
    /// still as fine as `step_m`. `None` when the file does not reach the window.
    pub fn read_window(
        &self,
        window: [f64; 4],
        step_m: f64,
        read: &RangeReader,
    ) -> Result<Option<GeoRaster>> {
        let level = self
            .levels
            .iter()
            .filter(|l| l.cell[0] <= step_m * 1.01)
            .max_by(|a, b| a.cell[0].total_cmp(&b.cell[0]))
            .unwrap_or(&self.levels[0]);
        let [west, south, east, north] = window;
        let clip = |from: f64, to: f64, count: u64| {
            let first = (from.floor() - 1.0).max(0.0) as u64;
            let last = ((to.ceil() + 1.0).max(0.0) as u64).min(count);
            (first, last)
        };
        let [dx, dy] = level.cell;
        let (c0, c1) = clip((west - self.west) / dx, (east - self.west) / dx, level.width);
        let (r0, r1) = clip((self.north - north) / dy, (self.north - south) / dy, level.height);
        if c1 < c0 + 2 || r1 < r0 + 2 {
            return Ok(None);
        }

        let across = level.width.div_ceil(level.tile_w);
        let (tx0, tx1) = (c0 / level.tile_w, (c1 - 1) / level.tile_w);
        let (ty0, ty1) = (r0 / level.tile_h, (r1 - 1) / level.tile_h);
        let (first, last) = (ty0 * across + tx0, ty1 * across + tx1);
        let offsets = read_table(&level.offsets, first, last, read)?;
        let counts = read_table(&level.counts, first, last, read)?;
        let mut wanted: Vec<(u64, u64, u64)> = Vec::new();
        for ty in ty0..=ty1 {
            for tx in tx0..=tx1 {
                let index = ty * across + tx;
                let at = (index - first) as usize;
                let (offset, len) = (offsets[at], counts[at]);
                if len > MAX_CHUNK_BYTES {
                    return Err(bad("tile too big"));
                }
                // A tile of nothing but holes is not written.
                if offset > 0 && len > 0 {
                    wanted.push((offset, len, index));
                }
            }
        }
        wanted.sort_unstable();

        let (width, height) = ((c1 - c0) as usize, (r1 - r0) as usize);
        let mut out = vec![NO_DATA; width * height];
        let mut i = 0;
        while i < wanted.len() {
            let start = wanted[i].0;
            let mut end = start + wanted[i].1;
            let mut j = i + 1;
            while j < wanted.len()
                && wanted[j].0 <= end + JOIN_GAP
                && wanted[j].0 + wanted[j].1 - start <= MAX_RUN
            {
                end = end.max(wanted[j].0 + wanted[j].1);
                j += 1;
            }
            let run = read(start, end - start)?;
            for &(offset, len, index) in &wanted[i..j] {
                let from = (offset - start) as usize;
                let chunk = run
                    .get(from..from + len as usize)
                    .ok_or_else(|| bad("short answer"))?;
                let samples = level.decode(chunk)?;
                let (left, top) = (index % across * level.tile_w, index / across * level.tile_h);
                for row in top.max(r0)..(top + level.tile_h).min(r1) {
                    for col in left.max(c0)..(left + level.tile_w).min(c1) {
                        let v = samples[((row - top) * level.tile_w + col - left) as usize];
                        let hole = !v.is_finite() || self.no_data.is_some_and(|nd| v == nd);
                        if !hole {
                            out[(row - r0) as usize * width + (col - c0) as usize] = v;
                        }
                    }
                }
            }
            i = j;
        }
        GeoRaster::new(
            self.west + (c0 as f64 + 0.5) * dx,
            self.north - (r0 as f64 + 0.5) * dy,
            dx,
            dy,
            width,
            height,
            out,
            Some(NO_DATA),
        )
        .map(Some)
    }
}

impl Level {
    fn decode(&self, chunk: &[u8]) -> Result<Vec<f32>> {
        let (w, h) = (self.tile_w as usize, self.tile_h as usize);
        let mut bytes = decompress_tiff_chunk(chunk, self.compression, w * h * 4)?;
        if bytes.len() < w * h * 4 {
            return Err(bad("short tile"));
        }
        undo_tiff_predictor(&mut bytes, w, h, 4, self.predictor, true)?;
        Ok(bytes
            .chunks_exact(4)
            .map(|b| f32::from_bits(uint(b) as u32))
            .collect())
    }
}

fn read_table(table: &Table, first: u64, last: u64, read: &RangeReader) -> Result<Vec<u64>> {
    let len = (last - first + 1) * table.width;
    if len > MAX_TABLE_BYTES {
        return Err(bad("table too big"));
    }
    let raw = read(table.at + first * table.width, len)?;
    if (raw.len() as u64) < len {
        return Err(bad("short table"));
    }
    Ok(raw[..len as usize]
        .chunks_exact(table.width as usize)
        .map(uint)
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A classic TIFF of 8 x 8 cells of 10 m in tiles of 4, without compression, each sample its
    /// index, and one tile left unwritten.
    fn sample_file() -> Vec<u8> {
        let doubles = |v: &[f64]| v.iter().flat_map(|d| d.to_le_bytes()).collect::<Vec<u8>>();
        let mut out = vec![0_u8; 400];
        let mut offsets = Vec::new();
        for t in 0..4_u32 {
            if t == 3 {
                offsets.push(0_u32);
                continue;
            }
            offsets.push(out.len() as u32);
            for r in 0..4 {
                for c in 0..4 {
                    let (col, row) = (t % 2 * 4 + c, t / 2 * 4 + r);
                    out.extend_from_slice(&((row * 8 + col) as f32).to_le_bytes());
                }
            }
        }
        let words = |v: &[u32]| v.iter().flat_map(|d| d.to_le_bytes()).collect::<Vec<u8>>();
        out[200..216].copy_from_slice(&words(&offsets));
        out[216..232].copy_from_slice(&words(&[64, 64, 64, 0]));
        out[232..256].copy_from_slice(&doubles(&[10.0, 10.0, 0.0]));
        out[256..304].copy_from_slice(&doubles(&[0.0, 0.0, 0.0, 1000.0, 2000.0, 0.0]));
        let entries: [(u16, u16, u32, u32); 12] = [
            (256, 3, 1, 8),
            (257, 3, 1, 8),
            (258, 3, 1, 32),
            (259, 3, 1, 1),
            (317, 3, 1, 1),
            (322, 3, 1, 4),
            (323, 3, 1, 4),
            (324, 4, 4, 200),
            (325, 4, 4, 216),
            (339, 3, 1, 3),
            (33550, 12, 3, 232),
            (33922, 12, 6, 256),
        ];
        out[0..8].copy_from_slice(&[b'I', b'I', 42, 0, 8, 0, 0, 0]);
        out[8..10].copy_from_slice(&12_u16.to_le_bytes());
        for (i, (tag, kind, count, value)) in entries.iter().enumerate() {
            let at = 10 + i * 12;
            out[at..at + 2].copy_from_slice(&tag.to_le_bytes());
            out[at + 2..at + 4].copy_from_slice(&kind.to_le_bytes());
            out[at + 4..at + 8].copy_from_slice(&count.to_le_bytes());
            out[at + 8..at + 12].copy_from_slice(&value.to_le_bytes());
        }
        out
    }

    #[test]
    fn a_window_lands_on_its_own_cells_and_holes_stay_holes() {
        let bytes = sample_file();
        let asked = std::cell::RefCell::new(0_u64);
        let read = |start: u64, len: u64| -> Result<Vec<u8>> {
            *asked.borrow_mut() += len;
            let end = ((start + len) as usize).min(bytes.len());
            Ok(bytes[start as usize..end].to_vec())
        };
        let cog = CogFile::open(&read).unwrap();
        let raster = cog
            .read_window([1030.0, 1950.0, 1060.0, 1980.0], 10.0, &read)
            .unwrap()
            .unwrap();
        // Centre of column 2, row 3, whose neighbour below is in another tile.
        assert_eq!(raster.sample(1965.0, 1025.0), Some(26.0));
        // Column 5, row 5 is in the tile that was never written.
        assert_eq!(raster.sample(1945.0, 1055.0), None);
        assert!(cog.read_window([5000.0, 0.0, 6000.0, 1000.0], 10.0, &read).unwrap().is_none());
    }

    #[test]
    fn a_cut_or_foreign_file_is_an_error_and_not_a_panic() {
        let bytes = sample_file();
        for cut in [0, 3, 9, 60, 190, 240] {
            let read = |start: u64, len: u64| -> Result<Vec<u8>> {
                let end = ((start + len) as usize).min(cut);
                Ok(bytes[(start as usize).min(end)..end].to_vec())
            };
            assert!(CogFile::open(&read).is_err(), "cut at {cut}");
        }
    }
}
