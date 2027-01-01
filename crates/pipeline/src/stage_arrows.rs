// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Where the arrow boards of a rally stage stand and what each one says.
//!
//! A board is only worth posting where the arriving driver can read it, and its arrow is drawn
//! from the line the stage really takes past the junction, seen from the board's own place.

use terracorsa_road_solver::props::{Prop, PropKind, SignFace};
use terracorsa_road_solver::types::{BuildingInput, Point2, TerrainSampler};
use terracorsa_road_solver::{CenterlineSample, GuidedJunction, RouteKeepOut, SolvedTrack};

use crate::road_platform::RoadPlatformIndex;

/// How far before the junction the board at its mouth may stand, in order of preference (m).
const NEAR_BACK_M: [f64; 7] = [12.0, 16.0, 20.0, 25.0, 30.0, 36.0, 8.0];
/// The same for the board that announces the junction.
const FAR_BACK_M: [f64; 5] = [70.0, 60.0, 80.0, 52.0, 90.0];
/// A board has to be in view from this far back along the line (m).
const READ_M: f64 = 40.0;
/// Widest angle off the driver's nose at which a board is still read from there (deg).
const READ_CONE_DEG: f64 = 30.0;
/// The line of sight may leave the carriageway by this much before a house or a bank hides it (m).
const SIGHT_VERGE_M: f64 = 2.5;
/// Room between the edge of the carriageway and the middle of the plate, before its half width (m).
const VERGE_M: f64 = 1.3;
/// The same, for a plate pushed against the foot of a bank that starts right at the road.
const TIGHT_VERGE_M: f64 = 0.9;
/// A plate whose foot is this far above or below the road under the board's station stands up
/// a bank or down a drop, not beside the road (m).
const LEVEL_UP_M: f32 = 0.3;
const LEVEL_DOWN_M: f32 = 1.0;
/// Under this turn the stage goes straight on (deg).
const AHEAD_DEG: f64 = 25.0;
/// How far past the junction the way out is read (m).
const EXIT_M: f64 = 30.0;
/// A board announcing a junction from afar is only true while the road up to it keeps its
/// heading (deg).
const ANNOUNCE_BEND_DEG: f64 = 35.0;
/// Two boards of one face turned the same way are never closer than this (m).
const REPEAT_M: f64 = terracorsa_road_solver::GUIDANCE_REPEAT_M;

/// What the placement asks of its surroundings.
pub(crate) trait Surroundings {
    /// The station of the route at `distance_m`.
    fn station(&self, distance_m: f64) -> CenterlineSample;
    /// Distance from `p` to the nearest carriageway of the route, negative on it.
    fn route_clearance(&self, p: Point2) -> f64;
    /// Whether a plate may stand at `p`: off every other road and outside every house.
    fn free(&self, p: Point2, own_edge: usize) -> bool;
    fn ground(&self, p: Point2) -> f32;
    fn urban(&self, p: Point2) -> bool;
    /// Whether the ground actually drawn leaves `plate` down a drop from the road at `beside`,
    /// where nothing can be read. The elevation model [`Self::ground`] reads does not show it.
    fn sunk(&self, _plate: &Prop, _beside: Point2) -> bool {
        false
    }
}

/// Signed turn from `from` to `to` (deg), positive to the driver's right.
fn turn_deg(from: Point2, to: Point2) -> f64 {
    let cross = from.x * to.z - from.z * to.x;
    let dot = from.x * to.x + from.z * to.z;
    cross.atan2(dot).to_degrees()
}

/// The arrow a driver heading `heading` needs for a road that leaves along `exit`.
fn face_for(heading: Point2, exit: Point2) -> SignFace {
    let turn = turn_deg(heading, exit);
    if turn.abs() < AHEAD_DEG {
        SignFace::StageArrowAhead
    } else if turn > 0.0 {
        SignFace::StageArrowRight
    } else {
        SignFace::StageArrowLeft
    }
}

/// A turn the driver meets that the arrow must not contradict (deg).
const CONTRADICTION_DEG: f64 = 38.0;
/// A board "straight on" is not posted where the line turns this much right after it (deg).
const AHEAD_LIMIT_DEG: f64 = 45.0;

/// The arrow of a board at `distance_m` for a stage that leaves along `exit`: the way out of the
/// junction, unless the driver meets a marked turn the other way first.
fn honest_face(around: &impl Surroundings, distance_m: f64, until_m: f64, exit: Point2) -> SignFace {
    let heading = around.station(distance_m).tangent;
    let turn_over = |from: f64, to: f64| {
        turn_deg(heading, around.station(to).pos - around.station(from).pos)
    };
    let said = face_for(heading, exit);
    if said == SignFace::StageArrowAhead {
        let next = turn_over(distance_m + 10.0, distance_m + 40.0);
        return if next.abs() <= AHEAD_LIMIT_DEG {
            said
        } else if next > 0.0 {
            SignFace::StageArrowRight
        } else {
            SignFace::StageArrowLeft
        };
    }
    let mut x = distance_m;
    while x < until_m {
        let turn = turn_over(x, x + 10.0);
        if turn.abs() >= CONTRADICTION_DEG {
            return if turn > 0.0 {
                SignFace::StageArrowRight
            } else {
                SignFace::StageArrowLeft
            };
        }
        x += 2.0;
    }
    said
}

/// Whether the driver [`READ_M`] before `distance_m` sees a plate standing at `spot`.
fn read_from_afar(around: &impl Surroundings, distance_m: f64, spot: Point2) -> bool {
    let eye = around.station((distance_m - READ_M).max(0.0));
    let to = spot - eye.pos;
    if turn_deg(eye.tangent, to).abs() > READ_CONE_DEG {
        return false;
    }
    (1..10).all(|i| {
        let q = eye.pos + to.scale(f64::from(i) / 10.0);
        around.route_clearance(q) <= SIGHT_VERGE_M
    })
}

/// A board for the junction at `along_m`, standing one of `backs` before it.
fn board(
    around: &impl Surroundings,
    along_m: f64,
    backs: &[f64],
    announcing: bool,
    clearance_m: f64,
) -> Option<Prop> {
    let exit = around.station(along_m + EXIT_M).pos - around.station(along_m).pos;
    if exit.norm() < 1.0 {
        return None;
    }
    let arriving = around.station((along_m - 8.0).max(0.0)).tangent;
    // Fallbacks, best first: beside the road but seen late, seen but up a bank, neither.
    let mut late: Option<Prop> = None;
    let mut banked: Option<Prop> = None;
    let mut unseen: Option<Prop> = None;
    for &back in backs {
        let distance = along_m - back;
        if distance < 0.0 {
            continue;
        }
        let at = around.station(distance);
        if announcing && turn_deg(at.tangent, arriving).abs() > ANNOUNCE_BEND_DEG {
            continue;
        }
        let face = honest_face(around, distance, along_m + EXIT_M, exit);
        let urban = around.urban(at.pos);
        let half = f64::from(at.width_m) * 0.5 + f64::from(face.plate(urban).half_width_m);
        let road = around.ground(at.pos);
        // The driver's right first, then the left: a board on either verge is read. Each side
        // at its usual distance first, then against the edge.
        for (side, verge) in [
            (1.0, VERGE_M),
            (1.0, TIGHT_VERGE_M),
            (-1.0, VERGE_M),
            (-1.0, TIGHT_VERGE_M),
        ] {
            let spot = at.pos + at.tangent.perp().scale((half + verge) * side);
            if around.route_clearance(spot) < clearance_m.min(verge)
                || !around.free(spot, at.edge_idx)
            {
                continue;
            }
            let foot = around.ground(spot);
            let level = foot - road <= LEVEL_UP_M && road - foot <= LEVEL_DOWN_M;
            let prop = Prop {
                base: [spot.x as f32, foot, spot.z as f32],
                facing: [-at.tangent.x as f32, -at.tangent.z as f32],
                kind: PropKind::Sign {
                    face,
                    urban,
                    town: None,
                    board: None,
                },
            };
            if around.sunk(&prop, at.pos) {
                continue;
            }
            match (level, read_from_afar(around, distance, spot)) {
                (true, true) => return Some(prop),
                (true, false) => late.get_or_insert(prop),
                (false, true) => banked.get_or_insert(prop),
                (false, false) => unseen.get_or_insert(prop),
            };
        }
    }
    // One announcing from afar is only worth posting where it is read; the level test reads
    // the elevation model, which the drawn ground need not follow, so it does not veto it.
    // At the mouth, better a board seen late or up a bank than none.
    if announcing {
        banked
    } else {
        late.or(banked).or(unseen)
    }
}

pub(crate) fn is_arrow(prop: &Prop) -> bool {
    matches!(
        prop.kind,
        PropKind::Sign {
            face: SignFace::StageArrowLeft | SignFace::StageArrowRight | SignFace::StageArrowAhead,
            ..
        }
    )
}

/// The arrow boards of the guided `junctions`, in route order.
pub(crate) fn plan_arrows(
    junctions: &[GuidedJunction],
    around: &impl Surroundings,
    clearance_m: f64,
) -> Vec<Prop> {
    let mut posted: Vec<Prop> = Vec::new();
    // Every junction gets its own board before any gets the announcing one.
    for (backs, announcing) in [(&NEAR_BACK_M[..], false), (&FAR_BACK_M[..], true)] {
        for junction in junctions {
            let Some(prop) = board(around, junction.along_m, backs, announcing, clearance_m) else {
                continue;
            };
            let repeated = posted.iter().any(|other| {
                let apart = f64::from(
                    (other.base[0] - prop.base[0]).hypot(other.base[2] - prop.base[2]),
                );
                let same_way = other.facing[0] * prop.facing[0] + other.facing[1] * prop.facing[1];
                apart < REPEAT_M && same_way > 0.7 && same_face(other, &prop)
            });
            if !repeated {
                posted.push(prop);
            }
        }
    }
    posted
}

/// The stations a board of `junctions` may stand beside, for whoever has to know the ground
/// there before the boards are placed.
pub(crate) fn board_stations(junctions: &[GuidedJunction], solved: &SolvedTrack) -> Vec<(f64, f64)> {
    junctions
        .iter()
        .flat_map(|j| NEAR_BACK_M.iter().chain(&FAR_BACK_M).map(|back| j.along_m - back))
        .filter(|&d| d >= 0.0)
        .map(|d| {
            let pos = solved.sample_at(d).pos;
            (pos.x, pos.z)
        })
        .collect()
}

/// Puts `arrows` in place of whatever arrow boards `props` carries.
pub(crate) fn replace_arrows(props: &mut Vec<Prop>, arrows: Vec<Prop>) {
    props.retain(|p| !is_arrow(p));
    props.extend(arrows);
}

/// The stage as the generator has it.
pub(crate) struct StageSurroundings<'a> {
    pub solved: &'a SolvedTrack,
    pub route: RouteKeepOut,
    pub roads: RoadPlatformIndex,
    pub buildings: &'a [BuildingInput],
    pub terrain: &'a dyn TerrainSampler,
    pub urban: &'a dyn Fn(f64, f64) -> bool,
    pub sunk: &'a dyn Fn(&Prop, Point2) -> bool,
}

/// Room a plate keeps from the walls of a house and from another road (m).
const PLATE_ROOM_M: f64 = 0.6;

/// Whether `p` is inside `polygon` or closer than `room` to its sides.
fn in_footprint(p: Point2, polygon: &[Point2], room: f64) -> bool {
    let mut inside = false;
    for i in 0..polygon.len() {
        let (a, b) = (polygon[i], polygon[(i + 1) % polygon.len()]);
        let ab = b - a;
        let t = ((p - a).dot(ab) / ab.dot(ab).max(1e-12)).clamp(0.0, 1.0);
        if p.dist(a + ab.scale(t)) < room {
            return true;
        }
        if (a.z > p.z) != (b.z > p.z) && p.x < a.x + (p.z - a.z) / (b.z - a.z) * ab.x {
            inside = !inside;
        }
    }
    inside
}

impl Surroundings for StageSurroundings<'_> {
    fn station(&self, distance_m: f64) -> CenterlineSample {
        self.solved.sample_at(distance_m)
    }

    fn route_clearance(&self, p: Point2) -> f64 {
        self.route.clearance(p)
    }

    fn free(&self, p: Point2, own_edge: usize) -> bool {
        !self.roads.on_another_road(own_edge, p.x, p.z, PLATE_ROOM_M)
            && !self
                .buildings
                .iter()
                .any(|b| in_footprint(p, &b.polygon, PLATE_ROOM_M))
    }

    fn ground(&self, p: Point2) -> f32 {
        self.terrain.sample_height(p.x, p.z) as f32
    }

    fn urban(&self, p: Point2) -> bool {
        (self.urban)(p.x, p.z)
    }

    fn sunk(&self, plate: &Prop, beside: Point2) -> bool {
        (self.sunk)(plate, beside)
    }
}

fn same_face(a: &Prop, b: &Prop) -> bool {
    match (&a.kind, &b.kind) {
        (PropKind::Sign { face: a, .. }, PropKind::Sign { face: b, .. }) => a == b,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_road_solver::types::{HighwayKind, RoadSurfaceType};

    /// A stage that runs along +X for 200 m and then turns square to the right (+Z).
    struct Corner;

    impl Surroundings for Corner {
        fn station(&self, d: f64) -> CenterlineSample {
            let (pos, tangent) = if d <= 200.0 {
                (Point2::new(d, 0.0), Point2::new(1.0, 0.0))
            } else {
                (Point2::new(200.0, d - 200.0), Point2::new(0.0, 1.0))
            };
            CenterlineSample {
                pos,
                tangent,
                distance_m: d,
                width_m: 6.0,
                surface: RoadSurfaceType::Asphalt,
                kind: HighwayKind::Secondary,
                curvature: 0.0,
                is_raceway: false,
                edge_idx: 0,
            }
        }

        fn route_clearance(&self, p: Point2) -> f64 {
            let first = (p.x - p.x.clamp(0.0, 200.0)).hypot(p.z);
            let second = (p.x - 200.0).hypot(p.z - p.z.clamp(0.0, 200.0));
            first.min(second) - 3.0
        }

        fn free(&self, _: Point2, _: usize) -> bool {
            true
        }

        fn ground(&self, _: Point2) -> f32 {
            0.0
        }

        fn urban(&self, _: Point2) -> bool {
            false
        }
    }

    #[test]
    fn the_boards_before_a_right_hander_say_right_and_face_the_driver() {
        let near = board(&Corner, 200.0, &NEAR_BACK_M, false, 1.0).expect("a board");
        let far = board(&Corner, 200.0, &FAR_BACK_M, true, 1.0).expect("a board");
        for prop in [near, far] {
            assert!(matches!(
                prop.kind,
                PropKind::Sign {
                    face: SignFace::StageArrowRight,
                    ..
                }
            ));
            assert_eq!(prop.facing, [-1.0, -0.0]);
            assert!(prop.base[0] < 200.0);
        }
    }

    /// The same corner with a bank rising on the driver's right.
    struct Banked;

    impl Surroundings for Banked {
        fn station(&self, d: f64) -> CenterlineSample {
            Corner.station(d)
        }
        fn route_clearance(&self, p: Point2) -> f64 {
            Corner.route_clearance(p)
        }
        fn free(&self, p: Point2, edge: usize) -> bool {
            Corner.free(p, edge)
        }
        fn ground(&self, p: Point2) -> f32 {
            (p.z - 1.0).max(0.0) as f32
        }
        fn urban(&self, p: Point2) -> bool {
            Corner.urban(p)
        }
    }

    #[test]
    fn a_board_stands_beside_the_road_and_not_up_the_bank() {
        let near = board(&Banked, 200.0, &NEAR_BACK_M, false, 1.0).expect("a board");
        assert!(near.base[2] < 0.0, "on the level side, not at {:?}", near.base);
    }

    /// The same corner where the drawn ground drops away on the driver's right.
    struct Ditched;

    impl Surroundings for Ditched {
        fn station(&self, d: f64) -> CenterlineSample {
            Corner.station(d)
        }
        fn route_clearance(&self, p: Point2) -> f64 {
            Corner.route_clearance(p)
        }
        fn free(&self, p: Point2, edge: usize) -> bool {
            Corner.free(p, edge)
        }
        fn ground(&self, p: Point2) -> f32 {
            Corner.ground(p)
        }
        fn urban(&self, p: Point2) -> bool {
            Corner.urban(p)
        }
        fn sunk(&self, plate: &Prop, _: Point2) -> bool {
            plate.base[2] > 0.0
        }
    }

    #[test]
    fn a_board_is_never_posted_down_a_drop() {
        for (backs, announcing) in [(&NEAR_BACK_M[..], false), (&FAR_BACK_M[..], true)] {
            let prop = board(&Ditched, 200.0, backs, announcing, 1.0).expect("a board");
            assert!(prop.base[2] < 0.0, "out of the ditch, not at {:?}", prop.base);
        }
    }

    #[test]
    fn a_junction_round_a_bend_is_not_announced_from_before_it() {
        // The board 70 m before this junction would stand before the square corner.
        assert!(board(&Corner, 230.0, &[70.0], true, 1.0).is_none());
    }
}
