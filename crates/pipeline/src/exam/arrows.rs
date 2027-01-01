// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Stage arrow boards that lie: what the arrow says against where the line goes, read from the
//! board's own place and facing.

use terracorsa_road_solver::props::SignFace;

use super::scene::{Scene, STATION_M};
use super::signs::plates;
use super::{fault_at, Fault, Kind, Severity};

/// How far before the board it has to be in view (m).
const READ_M: f32 = 40.0;
/// How far past the board the turn it announces may begin (m): the advance board stands this far
/// before its junction.
const ANNOUNCE_M: f32 = 110.0;
/// A board "straight on" lies when the line turns more than this right after it (deg).
const AHEAD_MAX_DEG: f32 = 55.0;
/// A turn the arrow can be about (deg).
const TURN_DEG: f32 = 15.0;
/// A turn the other way that the driver takes before the announced one (deg).
const WRONG_WAY_DEG: f32 = 40.0;

/// Signed angle from `from` to `to` in plan (deg), positive to the driver's right.
fn angle_deg(from: [f32; 2], to: [f32; 2]) -> f32 {
    let cross = from[0] * to[1] - from[1] * to[0];
    let dot = from[0] * to[0] + from[1] * to[1];
    cross.atan2(dot).to_degrees()
}

/// Position of the line `m` metres along, clamped to its ends.
fn point(scene: &Scene, m: f32) -> [f32; 2] {
    let last = scene.stations.len() - 1;
    let i = ((m / STATION_M).round().max(0.0) as usize).min(last);
    let p = scene.stations[i].p;
    [p[0], p[2]]
}

fn chord(scene: &Scene, from: f32, to: f32) -> [f32; 2] {
    let (a, b) = (point(scene, from), point(scene, to));
    [b[0] - a[0], b[1] - a[1]]
}

/// What is wrong with an arrow, if anything: `said` is -1 for left, 0 straight on, 1 right.
fn lie(scene: &Scene, s: f32, heading: [f32; 2], said: i8) -> Option<String> {
    let end = scene.stations.len() as f32 * STATION_M;
    if said == 0 {
        let turn = angle_deg(heading, chord(scene, s + 10.0, s + 40.0));
        return (turn.abs() > AHEAD_MAX_DEG).then(|| {
            format!(
                "La flecha señala a otro lado: dice de frente y la ruta gira {:.0}° a la {}.",
                turn.abs(),
                if turn > 0.0 { "derecha" } else { "izquierda" }
            )
        });
    }
    let (says, other) = if said < 0 {
        ("izquierda", "derecha")
    } else {
        ("derecha", "izquierda")
    };
    let mut x = s;
    while x < (s + ANNOUNCE_M).min(end - 10.0) {
        // Positive when the line turns the way the arrow says.
        let turn = angle_deg(heading, chord(scene, x, x + 10.0)) * f32::from(said);
        if turn >= TURN_DEG {
            return None;
        }
        if turn <= -WRONG_WAY_DEG {
            return Some(format!(
                "La flecha señala a otro lado: dice {says} y la ruta gira a la {other}."
            ));
        }
        x += 2.0;
    }
    Some(format!(
        "La flecha señala a otro lado: dice {says} y la ruta sigue recta."
    ))
}

/// Arrow boards that point somewhere else, turn their back or cannot be seen coming.
pub fn arrow_boards(scene: &Scene) -> Vec<Fault> {
    if scene.stations.len() < 2 {
        return Vec::new();
    }
    let faces = [
        (SignFace::StageArrowLeft, -1_i8),
        (SignFace::StageArrowAhead, 0),
        (SignFace::StageArrowRight, 1),
    ];
    let mut out = Vec::new();
    for plate in plates(scene) {
        let Some(&(_, said)) = faces
            .iter()
            .find(|(face, _)| plate.what == format!("cell {}", face.atlas_index()))
        else {
            continue;
        };
        let Some((station, _)) = scene.nearest(plate.centre[0], plate.centre[2]) else {
            continue;
        };
        let s = station as f32 * STATION_M;
        // The way a driver looks when the board is square in front of them.
        let heading = [-plate.normal[0], -plate.normal[1]];
        let mut report = |severity, text: String, weight| {
            out.extend(fault_at(scene, Kind::Arrow, severity, plate.centre, text, weight));
        };
        let line = chord(scene, s - 3.0, s + 3.0);
        if angle_deg(heading, line).abs() > 70.0 {
            report(
                Severity::Grave,
                "El cartel de flecha no mira al que llega.".to_string(),
                2.0,
            );
            continue;
        }
        if let Some(text) = lie(scene, s, heading, said) {
            report(Severity::Grave, text, 3.0);
            continue;
        }
        if s >= READ_M {
            let eye = point(scene, s - READ_M);
            let to = [plate.centre[0] - eye[0], plate.centre[2] - eye[1]];
            let ahead = chord(scene, s - READ_M, s - READ_M + 6.0);
            if angle_deg(ahead, to).abs() > 40.0 {
                report(
                    Severity::Aviso,
                    format!("El cartel de flecha no se ve desde {READ_M:.0} m antes."),
                    1.0,
                );
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exam::testing::*;
    use terracorsa_road_solver::props::{SIGN_ATLAS_COLUMNS, SIGN_ATLAS_ROWS};

    /// A board at `x`, right of a road along +X, turned towards the arriving driver.
    fn with_board(scene: &mut Scene, face: SignFace, x: f32) {
        let index = face.atlas_index();
        let (col, row) = (index % SIGN_ATLAS_COLUMNS, index / SIGN_ATLAS_COLUMNS);
        let u = |c: u32| c as f32 / SIGN_ATLAS_COLUMNS as f32;
        let v = |r: u32| r as f32 / SIGN_ATLAS_ROWS as f32;
        let uv = [
            [u(col), v(row + 1)],
            [u(col + 1), v(row + 1)],
            [u(col + 1), v(row)],
            [u(col), v(row)],
        ];
        // Wound so that the face looks back along -X.
        let plate = upright([x, 3.6], [x, 4.6], 1.0, 2.0);
        add_uv(scene, "PROP_SIGNS_0", &[plate], uv, None);
    }

    /// A road that runs along +X for 60 m and then turns right (towards +Z).
    fn right_hander() -> Scene {
        let mut points: Vec<[f32; 3]> = (0..=60).step_by(2).map(|x| [x as f32, 0.0, 0.0]).collect();
        points.extend((2..=60).step_by(2).map(|z| [60.0, 0.0, z as f32]));
        let sides = vec![(3.0, 3.0); points.len()];
        Scene::new(&points, &sides)
    }

    #[test]
    fn straight_on_before_a_square_right_is_a_lie() {
        let mut scene = right_hander();
        with_board(&mut scene, SignFace::StageArrowAhead, 50.0);
        let faults = arrow_boards(&scene);
        assert_eq!(faults.len(), 1, "{faults:?}");
        assert_eq!(faults[0].severity, Severity::Grave);
    }

    #[test]
    fn the_arrow_of_the_turn_is_fine_and_the_other_is_not() {
        let mut scene = right_hander();
        with_board(&mut scene, SignFace::StageArrowRight, 50.0);
        assert!(arrow_boards(&scene).is_empty(), "{:?}", arrow_boards(&scene));
        let mut scene = right_hander();
        with_board(&mut scene, SignFace::StageArrowLeft, 50.0);
        assert_eq!(arrow_boards(&scene).len(), 1);
    }
}
