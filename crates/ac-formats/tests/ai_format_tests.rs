// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Pins the exact Assetto Corsa `.ai` version 7 layout (AcTools `AiSpline.cs` /
//! `AiPoint.cs` / `AiPointExtra.cs`) and the fixed-step resampling.

use terracorsa_ac_formats::{
    read_ai_bytes, resample_spline, write_ai_bytes, AiSplinePoint, AI_FORMAT_VERSION,
    AI_MIN_POINT_GAP_M, AI_NO_GRID, AI_POINT_BYTES, AI_POINT_EXTRA_BYTES, AI_STEP_M,
};

fn straight_m(length_m: f32, source_step_m: f32) -> Vec<AiSplinePoint> {
    let count = (length_m / source_step_m).round() as usize;
    (0..=count)
        .map(|i| {
            let mut p = AiSplinePoint::new([0.0, 2.0, i as f32 * source_step_m], 4.5);
            p.speed = 20.0;
            p
        })
        .collect()
}

#[test]
fn file_has_the_exact_ac_version_7_layout() {
    let bytes = write_ai_bytes(&straight_m(100.0, 10.0), false, Some(12_345)).expect("write");
    let n = read_ai_bytes(&bytes).expect("read").points.len();

    // 16 header + 20 per point + 4 extra counter + 72 per extra + 4 "no grid".
    assert_eq!(bytes.len(), 16 + n * AI_POINT_BYTES + 4 + n * AI_POINT_EXTRA_BYTES + 4);
    assert_eq!(&bytes[..4], &AI_FORMAT_VERSION.to_le_bytes());
    assert_eq!(
        i32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize,
        n
    );
    // The extra counter AC reads right after the last point must be the point count.
    let counter_at = 16 + n * AI_POINT_BYTES;
    assert_eq!(
        i32::from_le_bytes(bytes[counter_at..counter_at + 4].try_into().unwrap()) as usize,
        n
    );
    // First point id is a 32-bit field, not a u16.
    assert_eq!(
        i32::from_le_bytes(bytes[16 + 16..16 + 20].try_into().unwrap()),
        0
    );
    // Trailing value disables the optional grid block.
    let tail = &bytes[bytes.len() - 4..];
    assert_eq!(i32::from_le_bytes(tail.try_into().unwrap()), AI_NO_GRID);
}

#[test]
fn extra_fields_are_written_in_the_order_ac_reads_them() {
    let mut pts = straight_m(40.0, 4.0);
    for (i, p) in pts.iter_mut().enumerate() {
        p.speed = 10.0 + i as f32;
        p.side_left = 3.0;
        p.side_right = 4.0;
        p.camber = 0.125;
        p.normal = Some([0.0, 1.0, 0.0]);
        p.forward = Some([0.0, 1.0, 0.0]);
    }
    let bytes = write_ai_bytes(&pts, false, Some(1)).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");
    let n = file.points.len();
    let first_extra = 16 + n * AI_POINT_BYTES + 4;
    let f = |index: usize| {
        f32::from_le_bytes(
            bytes[first_extra + index * 4..first_extra + index * 4 + 4]
                .try_into()
                .unwrap(),
        )
    };
    // speed, gas, brake, latG, radius, sideLeft, sideRight, camber, direction,
    // normal.xyz, length, forward.xyz, tag, grade
    assert!((f(0) - 10.0).abs() < 1e-4, "speed ocupa el primer float");
    assert_eq!(f(5), 3.0, "sideLeft en el sexto");
    assert_eq!(f(6), 4.0, "sideRight en el séptimo");
    assert!((f(7) - 0.125).abs() < 1e-6, "camber en el octavo");
    assert!((f(10) - 1.0).abs() < 1e-5, "normal.y en el undécimo");
    assert!((f(14) - 1.0).abs() < 1e-5, "forward.y en el decimoquinto");
}

#[test]
fn writing_then_reading_round_trips_points_and_extras() {
    let pts: Vec<AiSplinePoint> = (0..60)
        .map(|i| {
            let t = i as f32 / 59.0;
            let mut p = AiSplinePoint::new(
                [100.0 + 30.0 * t.sin(), 40.0 + 0.1 * i as f32, -50.0 + 120.0 * t],
                3.5,
            );
            p.speed = 15.0 + 5.0 * t;
            p.camber = 0.02;
            p.normal = Some([0.0, 1.0, 0.0]);
            p.forward = Some([1.0, 0.0, 0.0]);
            p
        })
        .collect();

    let bytes = write_ai_bytes(&pts, false, Some(9_000)).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");

    assert_eq!(file.header.header_version, AI_FORMAT_VERSION);
    assert_eq!(file.header.lap_time, 9_000);
    assert_eq!(file.header.sample_count, 0);
    assert!(!file.has_grid);
    assert_eq!(file.points.len(), file.extras.len());
    assert!(file.points.len() >= 2);

    for (i, point) in file.points.iter().enumerate() {
        assert_eq!(point.id, i as i32);
        assert!(point.dist.is_finite());
        if i > 0 {
            assert!(point.dist > file.points[i - 1].dist);
        }
    }
    assert_eq!(file.points[0].x, pts[0].position[0]);
    assert_eq!(file.points[0].y, pts[0].position[1]);
    assert_eq!(file.points[0].z, pts[0].position[2]);
    let last_src = pts.last().unwrap().position;
    let last = file.points.last().unwrap();
    assert!((last.x - last_src[0]).abs() < 1e-3);
    assert!((last.y - last_src[1]).abs() < 1e-3);
    assert!((last.z - last_src[2]).abs() < 1e-3);

    for extra in &file.extras {
        assert!(extra.speed > 0.0, "AC necesita una velocidad objetivo");
        assert!(extra.radius > 0.0);
        assert!(extra.normal[1] > 0.5, "normal hacia arriba");
        assert!(extra.length.is_finite());
        assert!((extra.forward[0] * extra.forward[0]
            + extra.forward[1] * extra.forward[1]
            + extra.forward[2] * extra.forward[2]
            - 1.0)
            .abs()
            < 1e-4);
    }
}

#[test]
fn resampling_writes_a_regular_one_metre_step() {
    let bytes = write_ai_bytes(&straight_m(100.0, 5.0), false, None).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");
    let points = &file.points;
    let gaps: Vec<f32> = points.windows(2).map(|w| w[1].dist - w[0].dist).collect();
    let min = gaps.iter().cloned().fold(f32::INFINITY, f32::min);
    let max = gaps.iter().cloned().fold(0.0_f32, f32::max);
    let mean = gaps.iter().sum::<f32>() / gaps.len() as f32;
    assert!(
        (mean - AI_STEP_M).abs() < 0.05,
        "paso medio {mean} en vez de {AI_STEP_M}"
    );
    assert!(min >= AI_MIN_POINT_GAP_M, "paso mínimo {min}");
    assert!(max <= AI_STEP_M * 1.5, "paso máximo {max}");
    assert_eq!(points.len(), 101, "100 m a 1 m dejan 101 puntos");
}

#[test]
fn duplicated_and_sub_metre_input_points_never_reach_the_file() {
    let mut pts = Vec::new();
    let mut z = 0.0_f32;
    for i in 0..80 {
        let step = if i % 5 == 0 { 0.05 } else { 1.7 };
        z += step;
        pts.push(AiSplinePoint::new([0.0, 0.0, z], 4.0));
        if i % 7 == 0 {
            pts.push(AiSplinePoint::new([0.0, 0.0, z], 4.0));
        }
    }
    let bytes = write_ai_bytes(&pts, false, None).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");
    let min = file
        .points
        .windows(2)
        .map(|w| {
            let (a, b) = (&w[0], &w[1]);
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let dz = b.z - a.z;
            (dx * dx + dy * dy + dz * dz).sqrt()
        })
        .fold(f32::INFINITY, f32::min);
    assert!(
        min >= AI_MIN_POINT_GAP_M,
        "dos puntos consecutivos a {min} m (< {AI_MIN_POINT_GAP_M})"
    );
}

#[test]
fn resample_spline_keeps_the_endpoints_and_the_target_step() {
    let src = straight_m(25.0, 3.0);
    let out = resample_spline(&src, 1.0);
    assert_eq!(out[0].position, src[0].position);
    assert_eq!(out.last().unwrap().position, src.last().unwrap().position);
    for w in out.windows(2) {
        let d = {
            let dx = w[1].position[0] - w[0].position[0];
            let dy = w[1].position[1] - w[0].position[1];
            let dz = w[1].position[2] - w[0].position[2];
            (dx * dx + dy * dy + dz * dz).sqrt()
        };
        assert!(d >= AI_MIN_POINT_GAP_M, "paso de {d}");
        assert!(d <= 1.5, "paso de {d}");
    }
}

/// The spline of a line that goes out along a lane and comes back down it: one point per metre
/// out, then one per metre home on the other side of the lane.
fn out_and_back_m(out_m: f32, apart_m: f32) -> Vec<AiSplinePoint> {
    let count = out_m.round() as usize;
    let mut out: Vec<AiSplinePoint> = (0..=count)
        .map(|i| AiSplinePoint::new([0.0, 2.0, i as f32], 3.0))
        .collect();
    for i in (0..count).rev() {
        out.push(AiSplinePoint::new([apart_m, 2.0, i as f32], 3.0));
    }
    out
}

#[test]
fn the_radius_of_a_point_the_line_turns_back_on_is_the_turn_and_not_a_straight() {
    // Los tres puntos de una ida y vuelta están sobre una recta, así que la circunferencia que los
    // une no existe y el punto salía escrito como si la línea siguiera recta: el AI llegaba a un
    // giro de 180 grados creyendo que la carretera continuaba. El radio tiene que ser el del giro
    // —metros por radián de viraje— y no diez kilómetros. Da igual que la vuelta venga por el
    // mismo sitio o medio metro al lado, que es como la deja el carril de la línea.
    for apart in [0.0_f32, 0.5] {
        let bytes = write_ai_bytes(&out_and_back_m(20.0, apart), false, None).expect("write");
        let file = read_ai_bytes(&bytes).expect("read");
        let turn = file
            .extras
            .iter()
            .map(|extra| extra.radius)
            .fold(f32::INFINITY, f32::min);
        assert!(
            turn < 2.0,
            "turning back with the two legs {apart} m apart is written as a {turn:.1} m radius"
        );
    }
}

#[test]
fn a_bend_keeps_the_radius_of_the_circle_through_its_three_points() {
    // En un viraje de verdad los dos métodos coinciden: el radio escrito sigue siendo el de la
    // circunferencia, no uno más cerrado porque la línea también vira.
    let mut pts = Vec::new();
    for i in 0..=60 {
        let angle = i as f32 / 60.0 * std::f32::consts::FRAC_PI_2;
        pts.push(AiSplinePoint::new(
            [25.0 * angle.sin(), 2.0, 25.0 * (1.0 - angle.cos())],
            3.0,
        ));
    }
    let bytes = write_ai_bytes(&pts, false, None).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");
    // A quarter of a 25 m circle sampled one metre at a time: every point but the ends is a 25 m
    // radius, and one metre of line turns about a twenty-fifth of a radian.
    for extra in &file.extras {
        assert!(
            extra.radius > 20.0,
            "a 25 m bend is written as a {:.1} m radius",
            extra.radius
        );
    }
}

/// A line that bulges a metre or two to one side and comes back over itself, the way a way that
/// doubles back on a split node reaches the writer.
fn line_with_a_cusp(length_m: f32, at_m: f32) -> Vec<AiSplinePoint> {
    let mut points: Vec<AiSplinePoint> = Vec::new();
    let mut z = 0.0_f32;
    while z < length_m {
        points.push(AiSplinePoint::new([0.0, 0.0, z], 3.0));
        if (z - at_m).abs() < 0.01 {
            // Out to the side and back: the point at the tip is 0.6 m off the line, and the two
            // ends of the excursion are 0.8 m apart.
            points.push(AiSplinePoint::new([0.6, 0.0, z + 0.4], 3.0));
            z += 0.8;
            points.push(AiSplinePoint::new([0.06, 0.0, z], 3.0));
        }
        z += 1.0;
    }
    points
}

/// The heading of the chord through the written point before and the one after, in radians.
fn chord_heading(points: &[terracorsa_ac_formats::AiPoint], index: usize) -> f32 {
    let next = (index + 1).min(points.len() - 1);
    let previous = index.saturating_sub(1);
    (points[next].x - points[previous].x).atan2(points[next].z - points[previous].z)
}

fn angle_gap(a: f32, b: f32) -> f32 {
    let mut delta = a - b;
    while delta > std::f32::consts::PI {
        delta -= 2.0 * std::f32::consts::PI;
    }
    while delta < -std::f32::consts::PI {
        delta += 2.0 * std::f32::consts::PI;
    }
    delta.abs()
}

#[test]
fn a_cusp_never_reaches_the_file() {
    // A way that doubles back on a split node leaves the line going out a metre or two and coming
    // straight back. Written as it comes, the point at the tip carries a forward vector pointing the
    // other way, and the AI stops on it.
    let source = line_with_a_cusp(60.0, 30.0);
    let bytes = write_ai_bytes(&source, false, None).expect("write");
    let file = read_ai_bytes(&bytes).expect("read");
    let worst_x = file
        .points
        .iter()
        .map(|point| point.x.abs())
        .fold(0.0_f32, f32::max);
    assert!(
        worst_x < 0.2,
        "the cusp reached the file: a point {worst_x:.2} m off the line"
    );
    let mut worst_gap = 0.0_f32;
    for (index, extra) in file.extras.iter().enumerate() {
        let gap = angle_gap(
            extra.forward[0].atan2(extra.forward[2]),
            chord_heading(&file.points, index),
        );
        worst_gap = worst_gap.max(gap);
    }
    assert!(
        worst_gap < 0.2,
        "a forward vector points {worst_gap:.2} rad away from the line it is written on"
    );
    // The line is a straight sixty metres: the excursion added nothing to it and took nothing out.
    let length = file.points.last().expect("a line").dist;
    assert!((length - 60.0).abs() < 2.0, "the line is {length:.1} m long");
}
