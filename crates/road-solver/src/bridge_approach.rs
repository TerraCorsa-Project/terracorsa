//! The guard-rail that leads onto a bridge in open country.
//!
//! A parapet met head on stops a car dead, so the steel beam of the approach runs up to it at
//! full height, closing in to the parapet line, and only its far end slopes down to the ground.

/// Length of guard-rail every rural approach of a bridge gets (m).
pub(crate) const APPROACH_M: f64 = 16.0;
/// Length over which the beam closes in from the shoulder to the parapet line (m).
pub(crate) const FLARE_M: f64 = 10.0;

/// Marks the segments within [`APPROACH_M`] of a bridge as needing the beam. `station` holds
/// the distance along the road of every sample, one more than there are segments. The walk away
/// from the bridge stops at the first segment `allowed` refuses.
pub(crate) fn require_barrier_at_bridge_ends(
    need: &mut [bool],
    bridge: &[bool],
    station: &[f64],
    allowed: impl Fn(usize) -> bool,
) {
    let count = need.len();
    for first in 0..count {
        if !bridge[first] {
            continue;
        }
        if first > 0 && !bridge[first - 1] {
            let mut j = first;
            while j > 0 && !bridge[j - 1] && station[first] - station[j] < APPROACH_M && allowed(j - 1)
            {
                j -= 1;
                need[j] = true;
            }
        }
        if first + 1 < count && !bridge[first + 1] {
            let mut j = first + 1;
            while j < count && !bridge[j] && station[j] - station[first + 1] < APPROACH_M && allowed(j)
            {
                need[j] = true;
                j += 1;
            }
        }
    }
}

/// Distance to the nearest end of a run that has to slope down; `joins` says which of its two
/// ends runs into a parapet instead.
pub(crate) fn terminal_distance(s: f64, total: f64, joins: [bool; 2]) -> f64 {
    let start = if joins[0] { f64::INFINITY } else { s };
    let end = if joins[1] { f64::INFINITY } else { total - s };
    start.min(end)
}

/// How far the beam at `s` has closed in towards the parapet line, 0 to 1.
pub(crate) fn closing(s: f64, total: f64, joins: [bool; 2]) -> f64 {
    let near = |d: f64, joined: bool| if joined { (1.0 - d / FLARE_M).clamp(0.0, 1.0) } else { 0.0 };
    near(s, joins[0]).max(near(total - s, joins[1]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_approaches_get_their_beam_up_to_the_allowed_length() {
        let bridge: Vec<bool> = (0..20).map(|i| (8..12).contains(&i)).collect();
        let station: Vec<f64> = (0..=20).map(|i| f64::from(i) * 4.0).collect();
        let mut need = vec![false; 20];
        require_barrier_at_bridge_ends(&mut need, &bridge, &station, |_| true);
        let marked: Vec<usize> = (0..20).filter(|&i| need[i]).collect();
        assert_eq!(marked, [4, 5, 6, 7, 12, 13, 14, 15]);
    }

    #[test]
    fn a_joined_end_keeps_its_height_and_closes_in() {
        assert_eq!(terminal_distance(30.0, 30.0, [false, true]), 30.0);
        assert_eq!(terminal_distance(0.0, 30.0, [false, true]), 0.0);
        assert_eq!(closing(30.0, 30.0, [false, true]), 1.0);
        assert_eq!(closing(0.0, 30.0, [false, true]), 0.0);
    }
}
