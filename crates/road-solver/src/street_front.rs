// SPDX-License-Identifier: AGPL-3.0-or-later

//! Where the ground floor of a house stands: at the level of the street its fronts look at.
//!
//! A house seated on the mean of the ground under it has, on a slope, a blind plinth of several
//! metres over the lower street and doors hanging on it. Here the floor follows the street: the
//! back of the house is buried in the hill instead of the front being raised.

/// What a house keeps of wall over the highest ground of its fronts: one storey (m).
const STOREY_M: f64 = 2.8;
/// The most a house grows to keep that storey (m): two floors on a steep street.
const MAX_RAISE_M: f64 = 6.4;
/// The eaves stand at least this much over the hill behind (m), or the ground comes out through
/// the roof of a house seated on the street below.
pub const OVER_HILL_M: f64 = 0.8;

/// Level of the ground floor and of the eaves of a house.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seat {
    pub ground_y: f64,
    pub roof_y: f64,
}

/// Seats a house of height `height_m` on the street levels sampled along its fronts; `hill_y` is
/// the highest ground inside its footprint. `None` when it looks at no street, and the house keeps
/// the seat the ground under it gives.
pub fn seat_on_street(levels: &[f64], hill_y: f64, height_m: f64) -> Option<Seat> {
    let low = levels.iter().copied().filter(|l| l.is_finite()).min_by(f64::total_cmp)?;
    let high = levels.iter().copied().filter(|l| l.is_finite()).max_by(f64::total_cmp)?;
    let roof_y = (low + height_m).max((high + STOREY_M).min(low + height_m + MAX_RAISE_M));
    let roof_y = if hill_y.is_finite() { roof_y.max(hill_y + OVER_HILL_M) } else { roof_y };
    Some(Seat { ground_y: low, roof_y })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_floor_stands_on_the_lowest_point_of_the_street() {
        let seat = seat_on_street(&[102.0, 100.0, 101.0], 103.0, 9.6).unwrap();
        assert_eq!(seat.ground_y, 100.0);
        assert!((seat.roof_y - 109.6).abs() < 1e-9);
    }

    #[test]
    fn a_steep_street_raises_the_eaves_but_never_the_floor() {
        let seat = seat_on_street(&[100.0, 106.0], f64::NEG_INFINITY, 6.4).unwrap();
        assert_eq!(seat.ground_y, 100.0);
        assert!((seat.roof_y - 108.8).abs() < 1e-9);
        assert!(seat_on_street(&[], 0.0, 6.4).is_none());
    }

    #[test]
    fn the_hill_behind_does_not_come_out_through_the_roof() {
        let seat = seat_on_street(&[100.0, 100.0], 111.0, 6.4).unwrap();
        assert_eq!(seat.ground_y, 100.0);
        assert!((seat.roof_y - 111.8).abs() < 1e-9);
    }
}
