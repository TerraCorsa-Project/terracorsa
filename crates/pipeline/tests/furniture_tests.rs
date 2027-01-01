// SPDX-License-Identifier: AGPL-3.0-or-later

//! The furniture audit: what counts as a gap in the edge posts, when a bend carries no panels,
//! when a drop goes without a barrier and when a town plate marks a street through a village.

use terracorsa_pipeline::furniture::{
    audit_furniture, audit_furniture_with_limit, FurnitureScene, Side, TrackLine,
    BEND_CHEVRON_REACH_M, GAP_FACTOR, MIN_PANELS_PER_BEND,
};
use terracorsa_road_solver::props::SignFace;

/// A straight line `length_m` metres long running north (-Z), one station per metre.
fn straight_line(length_m: f32) -> TrackLine {
    let points: Vec<[f32; 3]> = (0..=length_m.round() as i32)
        .map(|i| [0.0, 100.0, -(i as f32)])
        .collect();
    TrackLine::new(&points, 1.0).expect("line")
}

/// An arc of `radius_m` starting at the origin and turning right (towards +X), one station per
/// metre of arc.
fn arc_line(radius_m: f32, sweep_rad: f32) -> TrackLine {
    let stations = (radius_m * sweep_rad).round().max(30.0) as i32;
    let mut points: Vec<[f32; 3]> = Vec::new();
    // 200 m of straight run-in: the 150 m of advance warning fit, and the curvature of the arc
    // never falls off the end of the line.
    for i in 0..200 {
        points.push([0.0, 100.0, -(i as f32)]);
    }
    for i in 1..=stations {
        let a = sweep_rad * i as f32 / stations as f32;
        points.push([
            radius_m * (1.0 - a.cos()),
            100.0,
            -200.0 - radius_m * a.sin(),
        ]);
    }
    let last = *points.last().unwrap();
    let dir = [sweep_rad.sin(), 0.0, -sweep_rad.cos()];
    for i in 1..=30 {
        points.push([
            last[0] + dir[0] * i as f32,
            100.0,
            last[2] + dir[2] * i as f32,
        ]);
    }
    TrackLine::new(&points, 1.0).expect("arc line")
}

/// A curve panel at `(x, z, y)`.
fn panel(scene: &mut FurnitureScene, x: f32, y: f32, z: f32, face: SignFace) {
    scene.add_mesh(
        "PROP_SIGNS_0_0",
        &[
            [x - 0.4, y, z],
            [x + 0.4, y, z],
            [x, y + 0.4, z],
        ],
        Some(&[
            atlas_uv_centre(face),
            atlas_uv_centre(face),
            atlas_uv_centre(face),
        ]),
        &[0, 1, 2],
    );
}

/// The centre of the UV rectangle of one face of the atlas.
fn atlas_uv_centre(face: SignFace) -> [f32; 2] {
    let rect = face.atlas_uv();
    [(rect[0] + rect[2]) * 0.5, (rect[1] + rect[3]) * 0.5]
}

/// Puts the ground at `height` over a square `half_m` metres to the side around `(x, z)`.
fn ground_at(scene: &mut FurnitureScene, x: f32, z: f32, half_m: f32, height: f32) {
    scene.add_ground_triangle([
        [x - half_m, height, z - half_m],
        [x + half_m, height, z - half_m],
        [x, height, z + half_m],
    ]);
}

fn kinds(report: &terracorsa_pipeline::furniture::FurnitureReport) -> Vec<String> {
    report
        .violations
        .iter()
        .map(|violation| violation.kind.clone())
        .collect()
}

#[test]
fn a_straight_line_with_a_post_every_fifty_metres_on_both_sides_has_no_holes() {
    let line = straight_line(500.0);
    let mut scene = FurnitureScene::default();
    for i in 0..=10 {
        let station = 10.0 + i as f32 * 48.0;
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    let report = audit_furniture(&scene, &line);
    assert_eq!(report.sides[Side::Left.index()].delineators, 11);
    assert_eq!(report.sides[Side::Right.index()].delineators, 11);
    assert!(
        (report.sides[0].spacing_median_m - 48.0).abs() < 1.0,
        "la separación mediana es la de la recta: {}",
        report.sides[0].spacing_median_m
    );
    assert!(
        kinds(&report).iter().all(|kind| kind != "delineator_gap"),
        "una recta balizada cada 50 m no tiene huecos: {:?}",
        kinds(&report)
    );
}

#[test]
fn one_hundred_and_fifty_metres_without_a_post_is_a_hole_of_more_than_twice_the_spacing() {
    let line = straight_line(500.0);
    let mut scene = FurnitureScene::default();
    for i in 0..=10 {
        let station = 10.0 + i as f32 * 48.0;
        // The hole: between 154 and 298 there is nothing.
        if (150.0..=300.0).contains(&station) {
            continue;
        }
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    let report = audit_furniture(&scene, &line);
    let holes: Vec<&terracorsa_pipeline::furniture::FurnitureViolation> = report
        .violations
        .iter()
        .filter(|violation| violation.kind == "delineator_gap")
        .collect();
    assert_eq!(holes.len(), 2, "el hueco sale en los dos lados: {holes:?}");
    // The posts left are the one at 106 m and the one at 298 m: 192 m of hole between them, far
    // beyond twice the spacing a tangent asks for (50 m).
    assert!(
        holes[0].detail.contains("de un hueco de 240 m"),
        "el hueco entre los dos postes que quedan son 240 m, y dice: {}",
        holes[0].detail
    );
    assert!(GAP_FACTOR * 50.0 < 192.0);
}

#[test]
fn a_hole_covered_by_a_barrier_is_not_a_hole() {
    let line = straight_line(500.0);
    let mut scene = FurnitureScene::default();
    for i in 0..=10 {
        let station = 10.0 + i as f32 * 48.0;
        if (150.0..=300.0).contains(&station) {
            continue;
        }
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    // A bionda along the whole hole, on both sides.
    scene.add_mesh(
        "guardrail_l_main",
        &(150..300)
            .map(|station| [-4.5, 100.4, -(station as f32)])
            .collect::<Vec<_>>(),
        None,
        &[],
    );
    scene.add_mesh(
        "guardrail_r_main",
        &(150..300)
            .map(|station| [4.5, 100.4, -(station as f32)])
            .collect::<Vec<_>>(),
        None,
        &[],
    );
    let report = audit_furniture(&scene, &line);
    assert!(
        kinds(&report).iter().all(|kind| kind != "delineator_gap"),
        "donde va la barrera no falta el hito: {:?}",
        kinds(&report)
    );
    assert!(
        report.sides[0].guardrail_m > 140.0 && report.sides[1].guardrail_m > 140.0,
        "la barrera cubre el hueco en los dos lados: {:?}",
        [report.sides[0].guardrail_m, report.sides[1].guardrail_m]
    );
}

#[test]
fn posts_inside_a_kerbed_street_are_reported_as_inside_a_village() {
    let line = straight_line(400.0);
    let mut scene = FurnitureScene::default();
    for i in 0..=8 {
        let station = 10.0 + i as f32 * 48.0;
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    // Pavements from 100 to 250 m: this is a street through a village.
    scene.add_mesh(
        "1PAVEMENT_core_0_0",
        &(100..250)
            .map(|station| [3.2, 100.1, -(station as f32)])
            .collect::<Vec<_>>(),
        None,
        &[],
    );
    let report = audit_furniture(&scene, &line);
    let in_town = report
        .violations
        .iter()
        .filter(|violation| violation.kind == "delineator_in_town")
        .count();
    assert!(
        in_town >= 6,
        "los hitos de dentro de la travesía se denuncian uno a uno, y salen {in_town}"
    );
}

#[test]
fn a_lone_entry_plate_does_not_turn_the_rest_of_the_stage_into_a_village() {
    let line = straight_line(400.0);
    let mut scene = FurnitureScene::default();
    for i in 0..=8 {
        let station = 10.0 + i as f32 * 48.0;
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    // The `S-500` of a village the map names, with no `S-510` behind it: it says where the village
    // begins, not that the three hundred metres of open road after it are a street.
    scene.add_mesh(
        "PROP_SIGNS_TOWN_0",
        &[
            [3.0, 101.0, -100.0],
            [3.2, 101.0, -100.1],
            [3.0, 101.4, -100.0],
            [3.2, 101.4, -100.1],
        ],
        None,
        &[],
    );
    let report = audit_furniture(&scene, &line);
    assert_eq!(report.town_entries, 1, "el cartel de entrada se cuenta");
    assert_eq!(report.town_exits, 0, "no hay cartel de salida");
    assert!(
        kinds(&report).iter().all(|kind| kind != "delineator_in_town"),
        "una entrada sin salida no hace poblado el resto de la pista: {:?}",
        kinds(&report)
    );
}

#[test]
fn a_bend_announced_by_the_series_plate_of_a_previous_bend_is_not_reported() {
    // Three bends of ninety metres of arc twenty metres apart, alternating hand, and one `P-14`
    // before the first: the plate announces the whole series, so the second and third bends are
    // warned too.
    let speed = terracorsa_pipeline::sign_rules::SPAIN_SIGN_RULES;
    let radius = 60.0_f32;
    let sweep = std::f32::consts::FRAC_PI_2;
    let mut points: Vec<[f32; 3]> = vec![[0.0, 100.0, 0.0]];
    let (mut x, mut z) = (0.0_f32, 0.0_f32);
    // Heading in radians: zero runs north (-Z), positive turns towards +X.
    let mut heading = 0.0_f32;
    let advance = |heading: f32, x: &mut f32, z: &mut f32, points: &mut Vec<[f32; 3]>| {
        *x += heading.sin();
        *z -= heading.cos();
        points.push([*x, 100.0, *z]);
    };
    for _ in 0..200 {
        advance(heading, &mut x, &mut z, &mut points);
    }
    for bend in 0..3 {
        let turn = if bend % 2 == 0 { 1.0_f32 } else { -1.0 };
        let arc = (radius * sweep).round() as usize;
        for _ in 0..arc {
            heading += turn / radius;
            advance(heading, &mut x, &mut z, &mut points);
        }
        // Forty metres of straight: short enough for one `P-14` series, long enough that the audit
        // keeps the three bends apart instead of merging them into one.
        for _ in 0..40 {
            advance(heading, &mut x, &mut z, &mut points);
        }
    }
    for _ in 0..60 {
        advance(heading, &mut x, &mut z, &mut points);
    }
    let line = TrackLine::new(&points, 1.0).expect("serie de curvas");
    let bends = line.bends(speed.curve_radius_threshold_m(speed.conventional_rural_kmh) as f32);
    assert_eq!(bends.len(), 3, "la línea tiene tres curvas: {bends:?}");

    // The battery of panels of every bend and the single P-14 before the first.
    let mut scene = FurnitureScene::default();
    for (start, end) in &bends {
        let mut station = *start as f32;
        while station <= *end as f32 {
            let index = (station.round() as usize).min(line.station_count() - 1);
            let (pos, _tangent, _radius) = line.station(index).expect("station");
            panel(&mut scene, pos[0], pos[1], pos[2], SignFace::CurveRight);
            station += 6.0;
        }
    }
    let first_start = bends[0].0 as f32;
    let warn_index = ((first_start - 150.0).max(4.0)).round() as usize;
    let (warn_pos, warn_tangent, _wr) = line.station(warn_index).expect("warning station");
    // On the driver's side of the route, which is where a plate announces a curve.
    let right = [-warn_tangent[1], warn_tangent[0]];
    panel(
        &mut scene,
        warn_pos[0] + right[0] * 4.0,
        warn_pos[1],
        warn_pos[2] + right[1] * 4.0,
        SignFace::WarningCurvesRight,
    );
    let report = audit_furniture(&scene, &line);
    let missing: Vec<_> = report
        .violations
        .iter()
        .filter(|violation| violation.kind == "bend_without_warning")
        .collect();
    assert!(
        missing.is_empty(),
        "un P-14 anuncia toda la serie, no solo la primera curva: {missing:?}"
    );
    assert!(
        report
            .bends
            .iter()
            .all(|bend| bend.warning_before_m.is_some()),
        "las tres curvas cuentan como advertidas: {:?}",
        report.bends
    );
}

#[test]
fn a_bend_inside_a_village_is_excluded_with_its_reason() {
    let line = arc_line(120.0, std::f32::consts::FRAC_PI_2);
    let bends = line.bends(220.0);
    assert_eq!(bends.len(), 1);
    let (start, end) = bends[0];
    let mut scene = FurnitureScene::default();
    // A pavement along the whole bend: a street through a village.
    scene.add_mesh(
        "1PAVEMENT_core_0_0",
        &(start..=end)
            .map(|station| {
                let (pos, _tangent, _radius) = line.station(station).expect("station");
                [pos[0] + 3.4, pos[1] + 0.1, pos[2]]
            })
            .collect::<Vec<_>>(),
        None,
        &[],
    );
    let report = audit_furniture(&scene, &line);
    assert_eq!(
        report.bends[0].excluded.as_deref(),
        Some("en poblado"),
        "la curva de dentro del pueblo dice por qué no lleva nada"
    );
    let found = kinds(&report);
    assert!(
        !found.iter().any(|kind| kind == "bend_without_warning"),
        "no se denuncia como falta una curva que la regla excluye: {found:?}"
    );
    assert!(
        !found.iter().any(|kind| kind == "bend_without_chevrons"),
        "ni sus paneles: {found:?}"
    );
}

#[test]
fn the_audit_judges_the_curves_with_the_limit_it_is_given() {
    // A 150 m bend is dangerous at 90 km/h (threshold 220 m) and gentle at 50 km/h (threshold 95).
    let line = arc_line(150.0, std::f32::consts::FRAC_PI_2);
    let reported = |report: &terracorsa_pipeline::furniture::FurnitureReport| {
        report
            .violations
            .iter()
            .filter(|violation| violation.kind == "bend_without_warning")
            .count()
    };
    let generic = audit_furniture(&FurnitureScene::default(), &line);
    assert_eq!(generic.reference_kmh, 90, "sin límite se juzga con el genérico");
    assert_eq!(reported(&generic), 1, "a 90 km/h la curva pide su P-13");
    let slow = audit_furniture_with_limit(&FurnitureScene::default(), &line, Some(50));
    assert_eq!(slow.reference_kmh, 50);
    assert_eq!(
        reported(&slow),
        0,
        "a 50 km/h la misma curva no llega al umbral y no pide nada"
    );
}

#[test]
fn a_bend_without_panels_or_warning_is_reported_and_a_balizado_one_is_not() {
    let line = arc_line(120.0, std::f32::consts::FRAC_PI_2);
    let bends = line.bends(220.0);
    assert_eq!(bends.len(), 1, "el arco es una sola curva: {bends:?}");
    let (start, end) = bends[0];
    let start_m = start as f32;

    // Nothing at first: no panels and no warning.
    let empty = FurnitureScene::default();
    let report = audit_furniture(&empty, &line);
    assert_eq!(report.bends.len(), 1);
    assert!(
        (report.bends[0].radius_m - 120.0).abs() < 12.0,
        "el radio medido es el del arco: {}",
        report.bends[0].radius_m
    );
    let found = kinds(&report);
    assert!(
        found.iter().any(|kind| kind == "bend_without_chevrons"),
        "una curva de 120 m sin paneles se denuncia: {found:?}"
    );
    assert!(
        found.iter().any(|kind| kind == "bend_without_warning"),
        "una curva de 120 m sin P-13 se denuncia: {found:?}"
    );

    // With its battery (one every R/10 = 12 m) and its P-13 150 m before.
    let mut scene = FurnitureScene::default();
    let step = 12.0_f32;
    let mut at = start_m;
    while at <= end as f32 + BEND_CHEVRON_REACH_M {
        let _ = &mut at;
        let index = (at.round() as usize).min(line.station_count() - 1);
        let (pos, _tangent, _radius) = line.station(index).expect("station");
        panel(&mut scene, pos[0] - 3.0, pos[1], pos[2], SignFace::CurveRight);
        at += step;
    }
    let warn_index = ((start_m - 150.0).max(4.0)).round() as usize;
    let (warn_pos, _wt, _wr) = line.station(warn_index).expect("warning station");
    panel(
        &mut scene,
        warn_pos[0] + 3.0,
        warn_pos[1],
        warn_pos[2],
        SignFace::WarningCurveRight,
    );
    let report = audit_furniture(&scene, &line);
    let found = kinds(&report);
    assert!(
        !found.iter().any(|kind| kind == "bend_without_chevrons"),
        "la curva balizada no se denuncia: {found:?}"
    );
    assert!(
        !found.iter().any(|kind| kind == "bend_without_warning"),
        "la curva advertida no se denuncia: {found:?}"
    );
    assert!(
        report.chevron_panels >= MIN_PANELS_PER_BEND,
        "la batería tiene sus paneles: {}",
        report.chevron_panels
    );
    let before = report.bends[0].warning_before_m.expect("distancia del aviso");
    assert!(
        (before - 150.0).abs() < 3.0,
        "el aviso queda 150 m antes del arco: {before}"
    );
}

#[test]
fn a_drop_of_more_than_three_metres_without_a_barrier_is_reported() {
    let line = straight_line(400.0);
    let mut scene = FurnitureScene::default();
    // The ground drops 5 m at 8 m from the axis, on the right side and only on the second half.
    for station in 0..=400 {
        let z = -(station as f32);
        ground_at(&mut scene, 8.0, z, 1.0, 95.0);
        ground_at(&mut scene, -8.0, z, 1.0, 100.0);
    }
    let report = audit_furniture(&scene, &line);
    let drops: Vec<_> = report
        .violations
        .iter()
        .filter(|violation| violation.kind == "drop_without_barrier")
        .collect();
    assert_eq!(drops.len(), 1, "el desnivel se denuncia una vez: {drops:?}");
    assert_eq!(drops[0].side, Some(Side::Right), "es el lado que cae");
    assert!(
        (report.sides[Side::Right.index()].drop_without_barrier_m - 400.0).abs() < 5.0,
        "y se miden sus metros: {}",
        report.sides[Side::Right.index()].drop_without_barrier_m
    );
    assert_eq!(
        report.sides[Side::Left.index()].drop_without_barrier_m,
        0.0,
        "el lado que no cae no tiene desnivel"
    );

    // With the barrier in place the drop is protected.
    let beam: Vec<[f32; 3]> = (0..=400)
        .map(|station| [4.5, 100.4, -(station as f32)])
        .collect();
    scene.add_mesh("guardrail_r_main", &beam, None, &[]);
    let report = audit_furniture(&scene, &line);
    assert!(
        kinds(&report)
            .iter()
            .all(|kind| kind != "drop_without_barrier"),
        "con barrera el desnivel está protegido: {:?}",
        kinds(&report)
    );
}

/// The barrier of a real track is one continuous wall, and the audit only sees the vertices of its
/// mesh. A beam drawn one vertex every three metres protects the metres between them; a run that
/// really stops leaves a hole.
#[test]
fn the_metres_between_two_vertices_of_the_same_barrier_are_protected() {
    let line = straight_line(400.0);
    let mut scene = FurnitureScene::default();
    for station in 0..=400 {
        let z = -(station as f32);
        ground_at(&mut scene, 8.0, z, 1.0, 95.0);
        ground_at(&mut scene, -8.0, z, 1.0, 95.0);
    }
    // One vertex every three metres, as a corridor station is drawn: not one per metre of line.
    let sparse: Vec<[f32; 3]> = (0..=400)
        .step_by(3)
        .chain(std::iter::once(400))
        .flat_map(|station| [[-3.2, 100.5, -(station as f32)], [3.2, 100.5, -(station as f32)]])
        .collect();
    scene.add_mesh("guardrail_l_main", &sparse, None, &[]);
    scene.add_mesh("guardrail_r_main", &sparse, None, &[]);
    let report = audit_furniture(&scene, &line);
    assert!(
        kinds(&report)
            .iter()
            .all(|kind| kind != "drop_without_barrier"),
        "la viga cubre los metros entre sus vértices: {:?}",
        kinds(&report)
    );
    assert!(
        report.sides[Side::Right.index()].guardrail_m > 390.0,
        "la cobertura es la del tramo entero: {}",
        report.sides[Side::Right.index()].guardrail_m
    );

    // A real hole — the two halves of a run separated by twenty metres — is still a hole.
    let mut scene = FurnitureScene::default();
    for station in 0..=400 {
        let z = -(station as f32);
        ground_at(&mut scene, 8.0, z, 1.0, 95.0);
        ground_at(&mut scene, -8.0, z, 1.0, 95.0);
    }
    let broken: Vec<[f32; 3]> = (0..=400)
        .step_by(3)
        .filter(|station| !(150..170).contains(station))
        .map(|station| [3.2, 100.5, -(station as f32)])
        .collect();
    scene.add_mesh("guardrail_r_main", &broken, None, &[]);
    let report = audit_furniture(&scene, &line);
    let drops: Vec<_> = report
        .violations
        .iter()
        .filter(|violation| violation.kind == "drop_without_barrier")
        .collect();
    assert!(
        drops
            .iter()
            .any(|violation| (violation.at_m - 150.0).abs() < 5.0),
        "el hueco de veinte metros sigue siendo un hueco: {drops:?}"
    );
}

/// The stone parapet of an unpaved track is containment as well, but its metres are not metres of
/// bionda: a dirt stage keeps reporting that it carries no beam.
#[test]
fn the_parapet_of_a_track_protects_the_drop_without_counting_as_a_guardrail() {
    let line = straight_line(400.0);
    let mut scene = FurnitureScene::default();
    for station in 0..=400 {
        let z = -(station as f32);
        ground_at(&mut scene, 8.0, z, 1.0, 95.0);
        ground_at(&mut scene, -8.0, z, 1.0, 95.0);
    }
    let report = audit_furniture(&scene, &line);
    assert!(
        kinds(&report)
            .iter()
            .any(|kind| kind == "drop_without_barrier"),
        "sin nada al borde los dos lados caen"
    );

    let left: Vec<[f32; 3]> = (0..=400)
        .map(|station| [-3.2, 100.5, -(station as f32)])
        .collect();
    let right: Vec<[f32; 3]> = (0..=400)
        .map(|station| [3.2, 100.5, -(station as f32)])
        .collect();
    scene.add_mesh("parapet_l_main", &left, None, &[]);
    scene.add_mesh("parapet_r_main", &right, None, &[]);
    let report = audit_furniture(&scene, &line);
    assert!(
        kinds(&report)
            .iter()
            .all(|kind| kind != "drop_without_barrier"),
        "el pretil protege el desnivel: {:?}",
        kinds(&report)
    );
    assert_eq!(
        [report.sides[0].guardrail_m, report.sides[1].guardrail_m],
        [0.0, 0.0],
        "un pretil no son metros de bionda"
    );
}

/// The stations of `line` every `step_m`, as the vertices of a carriageway mesh.
fn carriageway_vertices(line: &TrackLine, step_m: usize) -> Vec<[f32; 3]> {
    (0..line.station_count())
        .step_by(step_m)
        .filter_map(|index| line.station(index).map(|(pos, _tangent, _radius)| pos))
        .collect()
}

/// A track of dirt or gravel is not a paved road that has lost its posts: the white post does not
/// exist on a forest track, its edge is marked by the stone parapet, and the audit must not read
/// kilometres of a dirt stage as a hole in the balizamiento of an asphalt one.
#[test]
fn a_dirt_track_is_not_a_hole_between_the_edge_posts_of_a_paved_road() {
    let line = straight_line(600.0);
    let mut scene = FurnitureScene::default();
    // Two posts, one at either end of the stretch and nothing in between.
    for station in [10.0_f32, 590.0] {
        for side in [-3.6_f32, 3.6] {
            scene.delineators.push([side, 100.0, -station]);
        }
    }
    let paved = audit_furniture(&scene, &line);
    assert!(
        kinds(&paved).iter().any(|kind| kind == "delineator_gap"),
        "sobre asfalto los 580 m sin poste son un hueco: {:?}",
        kinds(&paved)
    );
    assert_eq!(paved.unpaved_m, 0.0, "el firme del asfalto no es de tierra");

    // The same line with the carriageway of a track.
    scene.add_mesh(
        "1DIRT_core_dirt_main_0",
        &carriageway_vertices(&line, 10),
        None,
        &[],
    );
    let dirt = audit_furniture(&scene, &line);
    assert!(
        !kinds(&dirt).iter().any(|kind| kind == "delineator_gap"),
        "en una pista de tierra el hueco de hitos no es un defecto: {:?}",
        kinds(&dirt)
    );
    assert!(
        dirt.unpaved_m > 500.0,
        "la auditoría dice cuántos metros van sin pavimentar: {}",
        dirt.unpaved_m
    );
}

/// A bend of a dirt track is judged at the speed of the surface, not at the generic limit of a
/// paved road: a 150 m bend is gentle at 50 km/h and still wants its battery at 30 m of radius.
#[test]
fn the_curves_of_a_dirt_track_are_judged_at_the_speed_of_the_track() {
    let wide = arc_line(150.0, std::f32::consts::FRAC_PI_2);
    let paved = audit_furniture(&FurnitureScene::default(), &wide);
    assert!(
        kinds(&paved)
            .iter()
            .any(|kind| kind == "bend_without_chevrons"),
        "a 90 km/h una curva de 150 m pide su batería: {:?}",
        kinds(&paved)
    );

    let mut dirt = FurnitureScene::default();
    dirt.add_mesh(
        "1GRAVEL_core_gravel_main_0",
        &carriageway_vertices(&wide, 5),
        None,
        &[],
    );
    let report = audit_furniture(&dirt, &wide);
    assert!(
        !kinds(&report)
            .iter()
            .any(|kind| kind == "bend_without_chevrons"),
        "a la velocidad de la pista la misma curva no llega al umbral: {:?}",
        kinds(&report)
    );
    assert_eq!(
        report.bends[0].excluded.as_deref(),
        Some("curva suave para su velocidad"),
        "y la curva dice por qué no lleva paneles"
    );

    // A bend that is tight even for a track keeps its battery.
    let tight_line = arc_line(30.0, std::f32::consts::FRAC_PI_2);
    let mut tight = FurnitureScene::default();
    tight.add_mesh(
        "1GRAVEL_core_gravel_main_0",
        &carriageway_vertices(&tight_line, 5),
        None,
        &[],
    );
    let report = audit_furniture(&tight, &tight_line);
    assert!(
        kinds(&report)
            .iter()
            .any(|kind| kind == "bend_without_chevrons"),
        "una curva de 30 m pide balizamiento aunque el firme sea de grava: {:?}",
        kinds(&report)
    );
}
