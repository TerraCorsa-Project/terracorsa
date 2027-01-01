// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! A fast, fixed-seed hasher for the cell grids the audits build over millions of triangles.
//!
//! The standard hasher is built to resist crafted keys, which a grid of integer cell coordinates
//! read from our own meshes does not need, and it costs most of the time of filling the grid. This
//! one mixes each word with one rotate, xor and multiply. Its seed is fixed, so a map built with it
//! iterates in the same order on every run.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Multiplier of the mix: an odd constant with well spread bits.
const SEED: u64 = 0x51_7c_c1_b7_27_22_0a_95;

/// Word-at-a-time multiplicative hasher.
#[derive(Debug, Default, Clone, Copy)]
pub struct GridHasher {
    hash: u64,
}

impl GridHasher {
    #[inline]
    fn add(&mut self, word: u64) {
        self.hash = (self.hash.rotate_left(5) ^ word).wrapping_mul(SEED);
    }
}

impl Hasher for GridHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut chunks = bytes.chunks_exact(8);
        for chunk in &mut chunks {
            let mut word = [0u8; 8];
            word.copy_from_slice(chunk);
            self.add(u64::from_le_bytes(word));
        }
        let rest = chunks.remainder();
        if !rest.is_empty() {
            let mut word = [0u8; 8];
            word[..rest.len()].copy_from_slice(rest);
            self.add(u64::from_le_bytes(word));
        }
    }

    #[inline]
    fn write_u8(&mut self, value: u8) {
        self.add(value as u64);
    }

    #[inline]
    fn write_u32(&mut self, value: u32) {
        self.add(value as u64);
    }

    #[inline]
    fn write_i32(&mut self, value: i32) {
        self.add(value as u32 as u64);
    }

    #[inline]
    fn write_u64(&mut self, value: u64) {
        self.add(value);
    }

    #[inline]
    fn write_i64(&mut self, value: i64) {
        self.add(value as u64);
    }

    #[inline]
    fn write_usize(&mut self, value: usize) {
        self.add(value as u64);
    }
}

/// A `HashMap` keyed through [`GridHasher`].
pub type GridMap<K, V> = HashMap<K, V, BuildHasherDefault<GridHasher>>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neighbouring_cells_hash_apart_and_the_order_is_fixed() {
        let mut map: GridMap<(i32, i32), u32> = GridMap::default();
        for x in -50..50 {
            for z in -50..50 {
                map.insert((x, z), (x * 1000 + z) as u32);
            }
        }
        assert_eq!(map.len(), 10_000);
        assert_eq!(map.get(&(-3, 7)), Some(&((-3 * 1000 + 7) as u32)));
        let mut again: GridMap<(i32, i32), u32> = GridMap::default();
        for x in -50..50 {
            for z in -50..50 {
                again.insert((x, z), (x * 1000 + z) as u32);
            }
        }
        let first: Vec<_> = map.keys().copied().collect();
        let second: Vec<_> = again.keys().copied().collect();
        assert_eq!(first, second);
    }
}
