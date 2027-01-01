// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! How large each texture of a painting run is decoded, so that all of them fit in memory.
//!
//! Every texture a camera can see is decoded: when they do not fit at full size, the ones that
//! need the least detail on screen (large and far from every camera) are decoded smaller, down to
//! a few texels, instead of being left out.

use std::collections::{BTreeMap, BinaryHeap};

/// Longest side below which a texture is never reduced.
const MIN_SIDE: usize = 16;
/// Metres added to every distance, so that everything close counts the same.
const NEAR_M: f32 = 6.0;

/// One texture a run is going to decode.
#[derive(Debug, Clone, Copy)]
pub struct Demand {
    pub width: usize,
    pub height: usize,
    /// Metres from the nearest camera to the nearest mesh that binds it.
    pub distance: f32,
}

/// Bytes of the RGBA8 image of a `width`×`height` texture decoded with longest side `side`.
pub fn decoded_bytes(width: usize, height: usize, side: usize) -> usize {
    let (w, h) = fitted(width, height, side);
    w * h * 4
}

/// Size of a `width`×`height` image whose longest side may not pass `side`.
pub fn fitted(width: usize, height: usize, side: usize) -> (usize, usize) {
    let max = width.max(height);
    if max <= side || width == 0 || height == 0 {
        return (width, height);
    }
    let scale = side as f32 / max as f32;
    (
        ((width as f32 * scale).round() as usize).max(1),
        ((height as f32 * scale).round() as usize).max(1),
    )
}

/// What [`plan`] decided.
#[derive(Debug, Clone, Default)]
pub struct Plan {
    /// Longest side of each texture.
    pub sides: BTreeMap<String, usize>,
    /// Textures decoded below what they would have had with memory to spare.
    pub reduced: usize,
    /// Bytes all of them take once decoded.
    pub bytes: usize,
}

/// Longest side of every texture of `demands` so that together they take at most `budget` bytes,
/// never above `max_side`. When even the smallest sides do not fit, they are all left at the
/// smallest: [`Plan::bytes`] then says by how much the budget is passed.
pub fn plan(demands: &BTreeMap<String, Demand>, max_side: usize, budget: usize) -> Plan {
    let mut plan = Plan::default();
    // Side on screen is about side of the texture over distance: the largest product is the one
    // with most texels to spare.
    let spare = |side: usize, distance: f32| (side as f32 * (distance + NEAR_M)) as u64;
    let mut queue: BinaryHeap<(u64, &str)> = BinaryHeap::new();
    for (name, demand) in demands {
        let side = demand.width.max(demand.height).min(max_side).max(1);
        plan.bytes += decoded_bytes(demand.width, demand.height, side);
        plan.sides.insert(name.clone(), side);
        if side > MIN_SIDE {
            queue.push((spare(side, demand.distance), name.as_str()));
        }
    }
    let full = plan.sides.clone();
    while plan.bytes > budget {
        let Some((_, name)) = queue.pop() else {
            break;
        };
        let demand = demands[name];
        let side = plan.sides[name];
        let half = (side / 2).max(MIN_SIDE);
        plan.bytes -= decoded_bytes(demand.width, demand.height, side);
        plan.bytes += decoded_bytes(demand.width, demand.height, half);
        plan.sides.insert(name.to_string(), half);
        if half > MIN_SIDE {
            queue.push((spare(half, demand.distance), name));
        }
    }
    plan.reduced = plan
        .sides
        .iter()
        .filter(|(name, side)| **side < full[*name])
        .count();
    plan
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(side: usize, distance: f32) -> Demand {
        Demand {
            width: side,
            height: side,
            distance,
        }
    }

    #[test]
    fn everything_keeps_its_size_when_it_fits() {
        let demands = BTreeMap::from([("a".to_string(), square(512, 3.0))]);
        let plan = plan(&demands, 1024, 4 << 20);
        assert_eq!(plan.sides["a"], 512);
        assert_eq!(plan.reduced, 0);
    }

    #[test]
    fn many_textures_are_all_kept_and_the_far_ones_give_way() {
        let demands: BTreeMap<String, Demand> = (0..600)
            .map(|i| (format!("t{i:03}"), square(1024, i as f32)))
            .collect();
        let plan = plan(&demands, 1024, 64 << 20);
        assert_eq!(plan.sides.len(), 600);
        assert!(plan.bytes <= 64 << 20, "{}", plan.bytes);
        assert!(plan.sides.values().all(|&side| side >= MIN_SIDE));
        assert!(plan.sides["t000"] > plan.sides["t599"]);
    }

    #[test]
    fn an_impossible_budget_says_so_instead_of_dropping_textures() {
        let demands = BTreeMap::from([("a".to_string(), square(64, 1.0))]);
        let plan = plan(&demands, 1024, 8);
        assert_eq!(plan.sides["a"], MIN_SIDE);
        assert!(plan.bytes > 8);
    }
}
