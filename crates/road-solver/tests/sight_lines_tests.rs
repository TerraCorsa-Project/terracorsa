// SPDX-License-Identifier: AGPL-3.0-or-later

//! La línea central sale de la distancia de visibilidad de adelantamiento, no del radio: donde el
//! conductor no ve al coche que viene, la continua; donde solo uno de los dos sentidos no ve, la
//! continua adosada a una discontinua; donde se ve, la discontinua (Norma 3.1-IC, tablas 3.2 y 3.3,
//! y Norma 8.2-IC).
//!
//! Las carreteras son sintéticas y el terreno es una función: una cresta, un desmonte en el
//! interior de una curva y un llano abierto.

use terracorsa_road_solver::sight::{
    design_speed_kmh, forbidden_stations, max_measured_sight_m, overtaking_limits, SightProfile,
    SightStation,
};
use terracorsa_road_solver::{
    CentreLine, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData,
    MeshGenConfig, MeshGenerator, MeshMaterial, Point2, Point3, RoadGraph, RoadInput,
    RoadStreetTags, RoadSurfaceType, StageWaypoint, StreetAnnotations, TerrainSampler, TrackMode,
};

fn road(id: u64, kind: HighwayKind, width_m: f32, points: &[(f64, f64)]) -> RoadInput {
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(width_m),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (0..points.len() as u64).map(|i| id * 1000 + i + 1).collect(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn generate_road(
    road: &RoadInput,
    terrain: impl TerrainSampler,
    street: StreetAnnotations,
) -> GeneratedScene {
    let routes = vec![road.clone()];
    let graph = RoadGraph::from_roads(&routes).expect("graph build");
    let first = *routes[0].points.first().unwrap();
    let last = *routes[0].points.last().unwrap();
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![StageWaypoint::Coord(first), StageWaypoint::Coord(last)],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &terrain)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &terrain, &[])
}

fn generate(road: &RoadInput, terrain: impl TerrainSampler) -> GeneratedScene {
    generate_road(road, terrain, StreetAnnotations::default())
}

fn paint_triangles(scene: &GeneratedScene) -> Vec<[[f32; 3]; 3]> {
    let mut out = Vec::new();
    for mesh in scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m: &&MeshData| m.mesh_material == MeshMaterial::Markings)
    {
        for tri in mesh.indices.as_chunks::<3>().0 {
            out.push([
                mesh.vertices[tri[0] as usize].pos,
                mesh.vertices[tri[1] as usize].pos,
                mesh.vertices[tri[2] as usize].pos,
            ]);
        }
    }
    out
}

/// Longitudinal runs `(start, length)` along x of the paint that lies on one side of the axis:
/// `side = 0.0` is the axis itself (`|z| < 0.2`), `1.0` the right of the direction of travel and
/// `-1.0` the left.
fn centre_runs(triangles: &[[[f32; 3]; 3]], side: f64) -> Vec<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = triangles
        .iter()
        .filter(|t| {
            if side == 0.0 {
                t.iter().all(|p| p[2].abs() < 0.2)
            } else {
                let z = t.iter().map(|p| f64::from(p[2])).sum::<f64>() / 3.0;
                z * side > 0.01 && z.abs() < 0.5
            }
        })
        .map(|t| {
            let lo = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
            let hi = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
            (lo, hi)
        })
        .collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut runs: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in spans {
        match runs.last_mut() {
            Some((_, end)) if lo <= *end + 0.02 => *end = (*end).max(hi),
            _ => runs.push((lo, hi)),
        }
    }
    runs.into_iter().map(|(s, e)| (s, e - s)).collect()
}

/// Paint triangles whose lateral offset from the axis falls inside `band`, counting only the flat
/// paint lying on the road (`y` around 100 m, the level the synthetic terrain is built on).
fn paint_in_band(triangles: &[[[f32; 3]; 3]], band: (f64, f64)) -> usize {
    triangles
        .iter()
        .filter(|t| t.iter().all(|p| p[1] > 99.0))
        .filter(|t| {
            let z = t.iter().map(|p| f64::from(p[2])).sum::<f64>() / 3.0;
            z >= band.0 && z <= band.1
        })
        .count()
}

/// Painted run length inside the `lo..hi` window of x, in metres.
fn covered_in(runs: &[(f64, f64)], lo: f64, hi: f64) -> f64 {
    runs.iter()
        .map(|(start, len)| (start + len).min(hi) - start.max(lo))
        .filter(|v| *v > 0.0)
        .sum()
}

/// Longest painted run that overlaps the `lo..hi` window of x, in metres.
fn longest_in(runs: &[(f64, f64)], lo: f64, hi: f64) -> f64 {
    runs.iter()
        .filter(|(start, len)| start + len > lo && *start < hi)
        .map(|(_, len)| *len)
        .fold(0.0, f64::max)
}

/// A crest along the axis: level ground, a climb up to `x = 340` and a symmetric descent, the top
/// standing 20 m over both feet (a 10 % grade, a mountain pass). A driver climbing it cannot see
/// the oncoming car over the top; the one coming down sees the road below.
fn crest_terrain(x: f64, _z: f64) -> f64 {
    const TOP: f64 = 340.0;
    const RISE: f64 = 20.0;
    const HALF: f64 = 200.0;
    let dx = (x - TOP).abs();
    100.0 + if dx >= HALF { 0.0 } else { RISE * (1.0 - dx / HALF) }
}

#[test]
fn a_crest_forbids_overtaking_to_the_direction_that_climbs_it() {
    // 700 m de secundaria: el que sube la cresta no ve al coche que viene por el otro lado, el que
    // baja lo ve desde lo alto. Cada sentido lleva su continua por donde no ve y su discontinua
    // donde sí: la cresta deja dos líneas de un solo sentido, una a cada lado del collado, y no
    // una doble continua.
    let road = road(1, HighwayKind::Secondary, 6.5, &[(0.0, 0.0), (700.0, 0.0)]);
    let scene = generate(&road, crest_terrain);
    let tris = paint_triangles(&scene);
    assert!(
        !tris.is_empty(),
        "la vía tiene que llevar eje: sin pintura no hay nada que medir"
    );

    let right = centre_runs(&tris, 1.0);
    let left = centre_runs(&tris, -1.0);

    // Subida: continua del lado del que sube (el derecho, en el sentido de la marcha) y
    // discontinua del otro.
    assert!(
        covered_in(&right, 150.0, 290.0) > 130.0,
        "la subida tiene que ir con continua del lado del que sube: {right:?}"
    );
    assert!(
        longest_in(&right, 150.0, 290.0) > 120.0,
        "la continua de la subida no puede partirse en trazos: {right:?}"
    );
    assert!(
        longest_in(&left, 150.0, 290.0) < 6.0,
        "el sentido contrario ve el coche que viene desde abajo y sigue discontinuo: {left:?}"
    );

    // Bajada: se invierte. La continua pasa al lado izquierdo y el derecho vuelve a ver.
    assert!(
        covered_in(&left, 380.0, 520.0) > 120.0,
        "la bajada tiene que ir con continua del lado de la marcha contraria: {left:?}"
    );
    assert!(
        longest_in(&left, 380.0, 520.0) > 100.0,
        "la continua de la bajada no puede partirse: {left:?}"
    );
    assert!(
        longest_in(&right, 380.0, 520.0) < 6.0,
        "el sentido de la marcha ve la bajada y sigue discontinuo: {right:?}"
    );
}

#[test]
fn an_open_straight_keeps_the_dashed_centre_line() {
    // Llano de cultivo sin nada que tape la vista: el conductor ve al coche que viene en toda la
    // recta y el eje sigue discontinuo (M-1.2, 4 m de trazo y 12,5 m de período).
    let road = road(1, HighwayKind::Secondary, 6.5, &[(0.0, 0.0), (400.0, 0.0)]);
    let flat = |_: f64, _: f64| 100.0;
    let scene = generate(&road, flat);
    let runs = centre_runs(&paint_triangles(&scene), 0.0);
    assert!(runs.len() >= 6, "pocos trazos en una recta abierta: {runs:?}");
    for (_, len) in &runs {
        assert!(
            (len - 4.0).abs() < 0.3,
            "trazo de {len:.2} m en una recta con visibilidad, debía ser 4,0: {runs:?}"
        );
    }
}

#[test]
fn a_narrow_minor_road_gets_no_lines_at_all() {
    // 4,5 m de terciaria de pueblo: por debajo del ancho que pide la norma no lleva ni líneas de
    // borde ni eje, aunque tenga dos carriles.
    let road = road(1, HighwayKind::Tertiary, 4.5, &[(0.0, 0.0), (300.0, 0.0)]);
    let flat = |_: f64, _: f64| 100.0;
    let scene = generate(&road, flat);
    let tris = paint_triangles(&scene);
    assert_eq!(
        paint_in_band(&tris, (-6.0, 6.0)),
        0,
        "una vía de 4,5 m no lleva pintura en el eje ni en los bordes"
    );
}

#[test]
fn a_marking_centre_tag_still_paints_a_narrow_road() {
    // La misma vía estrecha, pero el mapa dice que el eje está pintado: la etiqueta manda sobre el
    // ancho, igual que manda sobre la foto.
    let road = road(1, HighwayKind::Tertiary, 4.5, &[(0.0, 0.0), (300.0, 0.0)]);
    let flat = |_: f64, _: f64| 100.0;
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            centre_line: Some(CentreLine::Dashed),
            ..RoadStreetTags::default()
        },
    );
    let scene = generate_road(&road, flat, street);
    let tris = paint_triangles(&scene);
    assert!(
        paint_in_band(&tris, (-0.3, 0.3)) > 0,
        "marking:centre=dashed deja el eje en una vía estrecha"
    );
    assert_eq!(
        paint_in_band(&tris, (-2.2, -1.8)) + paint_in_band(&tris, (1.8, 2.2)),
        0,
        "la etiqueta pide el eje, no las líneas de borde"
    );
}

/// Stations of an arc of `radius` around the origin, at the given road level, with the carriageway
/// width of the tests and its station measured along the arc.
fn arc_stations(radius: f64, from_deg: f64, to_deg: f64, count: usize) -> Vec<SightStation> {
    let arc = radius * (to_deg - from_deg).to_radians();
    (0..=count)
        .map(|i| {
            let t = i as f64 / count as f64;
            let a = (from_deg + (to_deg - from_deg) * t).to_radians();
            SightStation {
                pos: Point3::new(radius * a.cos(), 100.0, radius * a.sin()),
                // Driving anticlockwise, so the tangent is the derivative of the position.
                tangent: Point2::new(-a.sin(), a.cos()),
                half_width: 3.25,
                station: arc * t,
            }
        })
        .collect()
}

/// Straight stations along `+x` at the given road level.
fn straight_stations(length_m: f64, step_m: f64) -> Vec<SightStation> {
    let mut out = Vec::new();
    let mut s = 0.0;
    while s <= length_m + 1e-6 {
        out.push(SightStation {
            pos: Point3::new(s, 100.0, 0.0),
            tangent: Point2::new(1.0, 0.0),
            half_width: 3.25,
            station: s,
        });
        s += step_m;
    }
    out
}

#[test]
fn a_cut_slope_inside_a_bend_hides_the_road_from_both_directions() {
    // El desmonte del interior de la curva: la cuerda de la visual se mete en el terreno, así que
    // ninguno de los dos sentidos ve al coche que viene y la línea es continua para los dos.
    let stations = arc_stations(200.0, -20.0, 60.0, 24);
    let cut = |x: f64, z: f64| {
        let r = (x * x + z * z).sqrt();
        100.0 + (200.0 - r).max(0.0) * 0.5
    };
    let profile = SightProfile::compute(
        &stations,
        &cut,
        &Default::default(),
        max_measured_sight_m(),
    );
    let limits = overtaking_limits(90.0);
    let da1 = vec![limits.da1; stations.len()];
    let da2 = vec![limits.da2; stations.len()];
    let along: Vec<f64> = stations.iter().map(|s| s.station).collect();
    let forward = forbidden_stations(&profile.forward, &along, &da1, &da2, true);
    let backward = forbidden_stations(&profile.backward, &along, &da1, &da2, false);

    let middle = stations.len() / 3..2 * stations.len() / 3;
    for i in middle {
        assert!(
            profile.forward[i].is_finite() && profile.forward[i] < 100.0,
            "el desmonte tiene que cortar la visual de la marcha en {i}: {} m",
            profile.forward[i]
        );
        assert!(
            profile.backward[i].is_finite() && profile.backward[i] < 100.0,
            "y también la del sentido contrario en {i}: {} m",
            profile.backward[i]
        );
        assert!(
            forward[i] && backward[i],
            "con las dos visuales cortadas el eje es continuo, y en {i} no lo es"
        );
    }
}

#[test]
fn an_open_straight_leaves_both_directions_clear() {
    // Sin nada que estorbe, la visual llega más allá del máximo que la norma distingue y ningún
    // sentido tiene prohibido adelantar.
    let stations = straight_stations(600.0, 10.0);
    let flat = |_: f64, _: f64| 100.0;
    let profile = SightProfile::compute(
        &stations,
        &flat,
        &Default::default(),
        max_measured_sight_m(),
    );
    let limits = overtaking_limits(90.0);
    let da1 = vec![limits.da1; stations.len()];
    let da2 = vec![limits.da2; stations.len()];
    let along: Vec<f64> = stations.iter().map(|s| s.station).collect();
    assert!(forbidden_stations(&profile.forward, &along, &da1, &da2, true)
        .iter()
        .all(|f| !f));
    assert!(forbidden_stations(&profile.backward, &along, &da1, &da2, false)
        .iter()
        .all(|f| !f));
}

#[test]
fn the_norm_keeps_the_permission_until_a_long_stretch_of_clear_sight() {
    // Tablas 3.2 y 3.3 juntas: se prohíbe al bajar de Da1 y solo se vuelve a permitir al llegar a
    // Da2, que es más exigente. Y dos tramos prohibidos separados por menos de Da2 se pintan como
    // uno solo (el reajuste de la norma).
    let along: Vec<f64> = (0..=70).map(|i| i as f64 * 10.0).collect();
    let n = along.len();
    let limits = overtaking_limits(90.0);
    assert_eq!(limits.da1, 205.0);
    assert_eq!(limits.da2, 340.0);
    let da1 = vec![limits.da1; n];
    let da2 = vec![limits.da2; n];

    let mut sight = vec![f64::INFINITY; n];
    // Dos ventanas sin visibilidad separadas por 60 m de vista despejada: menos de Da2, así que la
    // norma las une en un solo tramo continuo.
    for station in [200.0, 260.0, 320.0, 340.0] {
        sight[along.iter().position(|s| *s == station).unwrap()] = 40.0;
    }
    let flags = forbidden_stations(&sight, &along, &da1, &da2, true);
    let forbidden: Vec<f64> = along
        .iter()
        .zip(&flags)
        .filter(|(_, f)| **f)
        .map(|(s, _)| *s)
        .collect();
    assert_eq!(forbidden.first(), Some(&200.0), "{forbidden:?}");
    assert_eq!(forbidden.last(), Some(&340.0), "{forbidden:?}");
    assert!(
        forbidden.len() == 15,
        "el reajuste tiene que rellenar el hueco entre los dos tramos: {forbidden:?}"
    );

    // Una visual de 250 m supera Da1 pero no Da2: quien ya venía sin poder adelantar sigue sin
    // poder, y solo vuelve a permitirse al llegar a 340 m.
    let mut sight = vec![f64::INFINITY; n];
    sight[20] = 40.0;
    sight[21] = 250.0;
    sight[22] = 250.0;
    sight[23] = 250.0;
    sight[24] = 340.0;
    let flags = forbidden_stations(&sight, &along, &da1, &da2, true);
    assert!(flags[20] && flags[21] && flags[22] && flags[23]);
    assert!(!flags[24], "con 340 m de visual vuelve a permitirse");
}

#[test]
fn the_speed_comes_from_the_map_and_then_from_the_road_class() {
    assert_eq!(design_speed_kmh(HighwayKind::Secondary, Some(60)), 60.0);
    assert_eq!(design_speed_kmh(HighwayKind::Secondary, None), 90.0);
    assert!(overtaking_limits(120.0).da1 >= overtaking_limits(80.0).da1);
    assert!(overtaking_limits(30.0).da1 <= overtaking_limits(40.0).da1);
}
