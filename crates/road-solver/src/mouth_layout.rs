// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The order of the paint in the mouth of a street, from the main road inwards: zebra crossing,
//! stop line, the word. Never one on top of another.

use crate::types::Point2;

/// Half the depth of a zebra crossing and the clear gap the stop line keeps behind it (m).
const ZEBRA_AND_GAP_M: f64 = 3.2;
/// A crossing this far behind the line (towards the driver) would be under the line or the word.
const WORD_REACH_M: f64 = 6.5;
/// And one this far ahead of it would still touch the line (m).
const AHEAD_REACH_M: f64 = 3.0;

/// How far back from `stop` (against `approach`, the way the driver goes) the stop line has to
/// move so that it stands behind every crossing near it. `half_width` is that of the road.
pub(crate) fn set_back_from_crossings(
    stop: Point2,
    approach: Point2,
    half_width: f64,
    crossings: &[Point2],
) -> f64 {
    let mut upstream: Vec<f64> = crossings
        .iter()
        .filter_map(|&c| {
            let d = c - stop;
            let back = -(d.x * approach.x + d.z * approach.z);
            let across = (d.x * approach.z - d.z * approach.x).abs();
            (across <= half_width + 1.0).then_some(back)
        })
        .collect();
    upstream.sort_by(f64::total_cmp);
    let mut shift = 0.0;
    for back in upstream {
        if back - shift >= -AHEAD_REACH_M && back - shift <= WORD_REACH_M {
            shift = (back + ZEBRA_AND_GAP_M).max(shift);
        }
    }
    shift
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_stop_line_goes_behind_a_crossing_it_would_cover() {
        let east = Point2::new(1.0, 0.0);
        let stop = Point2::new(0.0, 0.0);
        let at = |x: f64| set_back_from_crossings(stop, east, 3.0, &[Point2::new(x, 0.0)]);
        // A crossing on top of the line, and one under the word behind it.
        assert!((at(0.0) - 3.2).abs() < 1e-9);
        assert!((at(-2.0) - 5.2).abs() < 1e-9);
        // Well ahead of the line, well behind the word, or on another street: nothing moves.
        assert_eq!(at(5.0), 0.0);
        assert_eq!(at(-9.0), 0.0);
        assert_eq!(set_back_from_crossings(stop, east, 3.0, &[Point2::new(0.0, 8.0)]), 0.0);
    }
}
