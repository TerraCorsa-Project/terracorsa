// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Marcas viales según la Norma 8.2-IC (catálogo de marcas viales, BOE 17-06-2025,
//! BOE-A-2025-12199): la línea central sigue a `overtaking`, a las curvas sin visibilidad y a los
//! cruces, la línea de detención (M-4.1) tiene 0,40 m de grueso y ocupa el carril o la calzada, la
//! continua que releva a una discontinua se anuncia con flechas de retorno (M-5.2), y lo que la foto
//! aérea muestra pintado se pinta aunque OSM no lo declare.

use terracorsa_road_solver::surface::heights::HeightConfig;
use terracorsa_road_solver::surface::mesh::MeshConfig;
use terracorsa_road_solver::surface::output::{clip_markings_to_carriageway, core_tile};
use terracorsa_road_solver::surface::plan::{build_plan, PlanConfig, PlanWay, SurfaceClass, SurfacePlan};
use terracorsa_road_solver::{
    CentreLine, ElevationSolver, ElevationSolverConfig, GeneratedScene, HighwayKind, MeshData, PhotoPaint,
    MeshGenConfig, MeshGenerator, MeshMaterial, Point2, RoadGraph, RoadInput, RoadStreetTags,
    RoadSurfaceType, SidewalkTag, StageWaypoint, StreetAnnotations, TrackMode,
};

fn road(
    id: u64,
    kind: HighwayKind,
    nodes: [u64; 2],
    points: [(f64, f64); 2],
    width_m: f32,
) -> RoadInput {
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
        node_ids: nodes.to_vec(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

fn generate(
    roads: &[RoadInput],
    waypoints: &[[f64; 2]],
    street: StreetAnnotations,
) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

fn paint_meshes(scene: &GeneratedScene) -> Vec<&MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.mesh_material == MeshMaterial::Markings)
        .collect()
}

/// Triangles of the paint meshes, as three `[x, y, z]` corners.
fn paint_triangles(scene: &GeneratedScene) -> Vec<[[f32; 3]; 3]> {
    let mut out = Vec::new();
    for mesh in paint_meshes(scene) {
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

/// Longitudinal runs `(start, length)` along x where the paint lies on the axis `|z| < 0.2`
/// (the centre line of a road laid out along x), merged where they touch.
fn centre_runs(triangles: &[[[f32; 3]; 3]]) -> Vec<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = triangles
        .iter()
        .filter(|t| t.iter().all(|p| p[2].abs() < 0.2))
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
            Some((_, end)) if lo <= *end + 0.02 => *end = end.max(hi),
            _ => runs.push((lo, hi)),
        }
    }
    runs.into_iter().map(|(s, e)| (s, e - s)).collect()
}

fn straight_two_way(street: StreetAnnotations) -> GeneratedScene {
    let roads = [road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(0.0, 0.0), (300.0, 0.0)],
        6.0,
    )];
    generate(&roads, &[[0.0, 0.0], [300.0, 0.0]], street)
}

/// The same straight two-way road at 7 m, wide enough for edge lines too, generated with the
/// stretches the aerial photo reports as having no centre line.
fn straight_two_way_without_centre_line(stretches: Vec<(f64, f64)>) -> GeneratedScene {
    let roads = [road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(0.0, 0.0), (300.0, 0.0)],
        7.0,
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let waypoints = [[0.0, 0.0], [300.0, 0.0]];
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: waypoints
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .with_centre_line_absent(stretches)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

/// The reference road of the suppression tests: 7 m of asphalt, two ways, edge lines and all.
fn straight_two_way_wide() -> GeneratedScene {
    let roads = [road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(0.0, 0.0), (300.0, 0.0)],
        7.0,
    )];
    generate(&roads, &[[0.0, 0.0], [300.0, 0.0]], StreetAnnotations::default())
}

#[test]
fn the_photo_takes_the_centre_line_off_the_stretch_it_does_not_show() {
    // El camino comarcal del aviso: OSM dice `lanes=2` y el generador pinta la línea central, pero
    // la foto no muestra ninguna. Se quita la línea solo en el tramo medido, y la de borde queda.
    let with = straight_two_way_wide();
    let without = straight_two_way_without_centre_line(vec![(0.0, 300.0)]);

    let centre_before = centre_runs(&paint_triangles(&with));
    assert!(
        !centre_before.is_empty(),
        "sin foto, la línea central de OSM tiene que seguir pintándose"
    );

    let centre_after = centre_runs(&paint_triangles(&without));
    assert!(
        centre_after.is_empty(),
        "la foto dice que no hay línea central y se sigue pintando: {centre_after:?}"
    );

    // Las líneas de borde no se tocan: siguen donde estaban.
    let edge_count = |scene: &GeneratedScene| -> usize {
        paint_triangles(scene)
            .iter()
            .filter(|t| t.iter().all(|p| p[2].abs() > 1.5))
            .count()
    };
    assert!(
        edge_count(&without) > 0,
        "las líneas de borde no dependen de la foto y tienen que seguir"
    );
    assert_eq!(
        edge_count(&with),
        edge_count(&without),
        "borrar la línea central no puede tocar las de borde"
    );
}

#[test]
fn a_stretch_the_photo_does_not_cover_keeps_its_centre_line() {
    // El tramo medido es 100-300 m: los primeros 100 m siguen con la línea de OSM, y solo se apaga
    // donde la foto lo dice.
    let scene = straight_two_way_without_centre_line(vec![(100.0, 300.0)]);
    let runs = centre_runs(&paint_triangles(&scene));
    assert!(
        !runs.is_empty(),
        "el tramo que la foto no mide conserva su línea central"
    );
    for (start, len) in &runs {
        assert!(
            *start <= 101.0,
            "hay línea central nueva en {start:.1}+{len:.1} m, dentro del tramo que la foto apaga"
        );
    }
}


#[test]
fn untagged_rural_road_gets_dashed_m12_centre_line() {
    // M-1.2 de carretera convencional: trazo 4 m, hueco 8,5 m, período 12,5 m.
    let scene = straight_two_way(StreetAnnotations::default());
    let runs = centre_runs(&paint_triangles(&scene));
    let full: Vec<_> = runs.iter().filter(|(_, len)| *len > 3.0).collect();
    assert!(full.len() >= 6, "pocos trazos en 300 m: {runs:?}");
    for (_, len) in &runs {
        assert!((len - 4.0).abs() < 0.3, "trazo de {len:.2} m, debía ser 4,0: {runs:?}");
    }
    for pair in runs.windows(2) {
        let period = pair[1].0 - pair[0].0;
        assert!((period - 12.5).abs() < 0.3, "período {period:.2} m, debía ser 12,5");
    }
}

#[test]
fn overtaking_no_gives_one_continuous_centre_line() {
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            overtaking: Some(false),
            ..RoadStreetTags::default()
        },
    );
    let scene = straight_two_way(street);
    let runs = centre_runs(&paint_triangles(&scene));
    let covered: f64 = runs.iter().map(|(_, len)| len).sum();
    assert!(
        runs.len() == 1 && covered > 270.0,
        "con overtaking=no debe haber una continua de ~300 m, salen {runs:?}"
    );
}

#[test]
fn explicit_double_centre_line_paints_two_lines() {
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            centre_line: Some(CentreLine::Double),
            ..RoadStreetTags::default()
        },
    );
    let scene = straight_two_way(street);
    let tris = paint_triangles(&scene);
    // Dos líneas de 0,15 m separadas por 0,10 m: el centro queda libre y hay pintura con el centro
    // de cada triángulo hacia ±0,125 m.
    let centroid_z = |t: &[[f32; 3]; 3]| (t[0][2] + t[1][2] + t[2][2]) as f64 / 3.0;
    let on_centre = tris
        .iter()
        .filter(|t| centroid_z(t).abs() < 0.03)
        .count();
    let left = tris
        .iter()
        .filter(|t| (centroid_z(t) + 0.125).abs() < 0.03)
        .count();
    let right = tris
        .iter()
        .filter(|t| (centroid_z(t) - 0.125).abs() < 0.03)
        .count();
    assert_eq!(on_centre, 0, "la doble continua no pinta el eje");
    assert!(left > 0 && right > 0, "faltan las dos líneas: {left} y {right}");
}

#[test]
fn stop_bars_are_forty_centimetres_thick_and_only_on_the_road_that_yields() {
    // Carretera secundaria de dos sentidos con una vía menor que entra desde el sur (eje z).
    let roads = [
        road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 6.0),
        road(2, HighwayKind::Secondary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 6.0),
        road(
            4,
            HighwayKind::Residential,
            [4, 2],
            [(150.0, -150.0), (150.0, 0.0)],
            6.0,
        ),
    ];
    let scene = generate(&roads, &[[0.0, 0.0], [300.0, 0.0]], StreetAnnotations::default());
    // Cada línea se ve como dos triángulos con la misma caja: se cuentan por su centro.
    let mut bars: Vec<(f64, f64, f64, f64)> = Vec::new();
    for t in paint_triangles(&scene) {
        let ext = |axis: usize| {
            let lo = t.iter().map(|p| p[axis]).fold(f32::INFINITY, f32::min);
            let hi = t.iter().map(|p| p[axis]).fold(f32::NEG_INFINITY, f32::max);
            (lo, hi)
        };
        let (x0, x1) = ext(0);
        let (z0, z1) = ext(2);
        let (dx, dz) = ((x1 - x0) as f64, (z1 - z0) as f64);
        let is_bar = (dx - 0.40).abs() < 0.02 && (dz - 6.0).abs() < 0.2
            || (dz - 0.40).abs() < 0.02 && (dx - 6.0).abs() < 0.2;
        if is_bar {
            let centre = (
                0.5 * (x0 + x1) as f64,
                0.5 * (z0 + z1) as f64,
                dx,
                dz,
            );
            if !bars.iter().any(|b| (b.0 - centre.0).abs() < 0.01 && (b.1 - centre.1).abs() < 0.01) {
                bars.push(centre);
            }
        }
    }
    // Only the road that gives way stops: the minor road gets its bar 5,15 m before the node,
    // and the secondary that runs through keeps going (bars across it were seen in a generated
    // stage at every track that left the route).
    assert_eq!(
        bars.len(),
        1,
        "una sola línea de detención, en la vía menor: {bars:?}"
    );
    let (x, z, _, _) = bars[0];
    assert!(
        (x - 150.0).abs() < 0.5 && (z + 5.15).abs() < 0.3,
        "la línea va en la vía menor antes del cruce: {bars:?}"
    );
}

#[test]
fn urban_primary_travesia_without_lanes_gets_urban_m13_centre_line() {
    // An urban 7 m primary travesia without an explicit OSM `lanes` tag must still get an
    // urban M-1.3 dashed centre line (2.0 m on / 5.5 m off, period 7.5 m) and no edge lines.
    let mut travesia = road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (200.0, 0.0)], 7.0);
    travesia.lanes = 1;
    let town = vec![
        Point2::new(-20.0, -30.0),
        Point2::new(220.0, -30.0),
        Point2::new(220.0, 30.0),
        Point2::new(-20.0, 30.0),
    ];
    let scene = generate(
        &[travesia],
        &[[0.0, 0.0], [200.0, 0.0]],
        StreetAnnotations::default()
            .with_urban_area(town.clone())
            .with_road_tags(
                1,
                RoadStreetTags {
                    sidewalk: Some(SidewalkTag::Both),
                    ..Default::default()
                },
            ),
    );
    let tris = paint_triangles(&scene);
    let runs = centre_runs(&tris);
    assert!(
        runs.len() >= 10,
        "expected urban M-1.3 dashes along 200 m travesia: {runs:?}"
    );
    for (_, len) in &runs {
        assert!((len - 2.0).abs() < 0.25, "expected 2.0 m M-1.3 dash, got {len:.2}");
    }
    for pair in runs.windows(2) {
        let period = pair[1].0 - pair[0].0;
        assert!((period - 7.5).abs() < 0.25, "expected 7.5 m M-1.3 period, got {period:.2}");
    }
    let has_edge = tris.iter().any(|t| {
        t.iter()
            .any(|p| p[1] < 100.2 && (p[2].abs() - 3.2).abs() < 0.35)
    });
    assert!(!has_edge, "urban street with sidewalks must not paint M-2.6 edge lines");

    // An untagged urban residential street of the same width stays without a centre line.
    let mut residential = road(
        2,
        HighwayKind::Residential,
        [3, 4],
        [(0.0, 0.0), (200.0, 0.0)],
        7.0,
    );
    residential.lanes = 1;
    let res_scene = generate(
        &[residential],
        &[[0.0, 0.0], [200.0, 0.0]],
        StreetAnnotations::default().with_urban_area(town),
    );
    assert!(
        centre_runs(&paint_triangles(&res_scene)).is_empty(),
        "untagged urban residential street must remain without a centre line"
    );
}

#[test]
fn untagged_rural_secondary_with_default_width_has_no_lines_unless_lanes_tagged() {
    // A rural secondary road without `lanes` or `width` (relying only on class default 6.5 m)
    // must stay bare; adding `lanes=2` enables the M-1.2 dashed centre line.
    let mut default_sec = road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (250.0, 0.0)], 6.5);
    default_sec.width_m = None;

    let bare_scene = generate(
        std::slice::from_ref(&default_sec),
        &[[0.0, 0.0], [250.0, 0.0]],
        StreetAnnotations::default(),
    );
    let bare_tris = paint_triangles(&bare_scene);
    assert!(
        centre_runs(&bare_tris).is_empty(),
        "untagged rural secondary with class-default width must not paint a centre line"
    );
    let has_flat_edge = bare_tris
        .iter()
        .any(|t| t.iter().all(|p| (p[1] as f64 - 100.0).abs() < 0.25));
    assert!(
        !has_flat_edge,
        "untagged rural secondary with class-default width must not paint edge lines"
    );

    // Narrow explicit width (< 6.0 m) without `lanes` also stays bare.
    let narrow_sec = road(2, HighwayKind::Secondary, [3, 4], [(0.0, 0.0), (250.0, 0.0)], 5.5);
    let narrow_scene = generate(
        &[narrow_sec],
        &[[0.0, 0.0], [250.0, 0.0]],
        StreetAnnotations::default(),
    );
    assert!(
        centre_runs(&paint_triangles(&narrow_scene)).is_empty(),
        "narrow 5.5 m secondary without `lanes` must not paint a centre line"
    );

    // Same default-width secondary with explicit `lanes=2` gets its M-1.2 dashed centre line.
    let tagged_scene = generate(
        &[default_sec],
        &[[0.0, 0.0], [250.0, 0.0]],
        StreetAnnotations::default().with_road_tags(
            1,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        ),
    );
    let runs = centre_runs(&paint_triangles(&tagged_scene));
    assert!(
        runs.len() >= 10,
        "rural secondary with lanes=2 must paint M-1.2 dashes: {runs:?}"
    );
}

#[test]
fn degree_two_tag_split_node_keeps_continuous_dashed_phase_and_no_stop_bar() {
    // Two ways meeting at a degree-2 tag-change node (e.g. speed limit change at x = 150)
    // must keep an unbroken M-1.2 dashed phase and emit no stop bar at the split.
    let roads = [
        road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 6.0),
        road(2, HighwayKind::Secondary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 6.0),
    ];
    let scene = generate(&roads, &[[0.0, 0.0], [300.0, 0.0]], StreetAnnotations::default());
    let tris = paint_triangles(&scene);
    let runs = centre_runs(&tris);
    assert!(runs.len() >= 20, "expected continuous dashes across 300 m: {runs:?}");
    for (_, len) in &runs {
        assert!(
            (len - 4.0).abs() < 0.3,
            "expected uniform 4.0 m dash across degree-2 split, got {len:.2}: {runs:?}"
        );
    }
    for pair in runs.windows(2) {
        let period = pair[1].0 - pair[0].0;
        assert!(
            (period - 12.5).abs() < 0.3,
            "expected uninterrupted 12.5 m period across degree-2 split, got {period:.2}: {runs:?}"
        );
    }
    // No transverse stop bar (0.40 m x 6.0 m) anywhere along the road.
    let has_stop_bar = tris.iter().any(|t| {
        let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        (z1 - z0) > 2.0
    });
    assert!(!has_stop_bar, "degree-2 tag split must not emit stop bars");
}

#[test]
fn parallel_track_beside_highway_does_not_suppress_centre_line() {
    // A parallel track 2.0 m beside the highway centerline does not cross it and must not
    // erase the highway's centre line.
    let mut track = road(2, HighwayKind::Track, [3, 4], [(0.0, 2.0), (300.0, 2.0)], 3.6);
    track.surface = RoadSurfaceType::Dirt;
    let roads = [
        road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (300.0, 0.0)], 7.0),
        track,
    ];
    let scene = generate(&roads, &[[0.0, 0.0], [300.0, 0.0]], StreetAnnotations::default());
    let runs = centre_runs(&paint_triangles(&scene));
    assert!(
        runs.len() >= 15,
        "parallel track must not suppress the primary highway centre line: {runs:?}"
    );
}

#[test]
fn one_sided_sidewalk_keeps_edge_line_on_bare_side() {
    let roads = [road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(0.0, 0.0), (200.0, 0.0)],
        8.0,
    )];
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            lanes: Some(2),
            sidewalk_left: Some(SidewalkTag::Left),
            sidewalk_right: Some(SidewalkTag::No),
            ..Default::default()
        },
    );
    let scene = generate(&roads, &[[0.0, 0.0], [200.0, 0.0]], street);
    let tris = paint_triangles(&scene);
    // The M-2.6 stands 3,165 m off the axis: half the asphalt (4 m) less the recess of the
    // standard (0.26 m) less the paved shoulder of a secondary (0.5 m) less half the line.
    let has_left_edge = tris.iter().any(|t| {
        t.iter()
            .all(|p| (p[1] as f64 - 100.0).abs() < 0.25 && (p[2] as f64 + 3.165).abs() < 0.2)
    });
    let has_right_edge = tris.iter().any(|t| {
        t.iter()
            .all(|p| (p[1] as f64 - 100.0).abs() < 0.25 && (p[2] as f64 - 3.165).abs() < 0.2)
    });
    assert!(!has_left_edge, "left side has a sidewalk and must not carry an edge line");
    assert!(has_right_edge, "right side has no sidewalk and must keep its M-2.6 edge line");
}

#[test]
fn two_way_trunk_uses_m12_interurban_and_m13_in_urban_travesia() {
    let roads = [road(1, HighwayKind::Motorway, [1, 2], [(0.0, 0.0), (400.0, 0.0)], 8.0)];
    let rural_scene = generate(&roads, &[[0.0, 0.0], [400.0, 0.0]], StreetAnnotations::default());
    let rural_runs = centre_runs(&paint_triangles(&rural_scene));
    assert!(rural_runs.len() >= 15, "expected M-1.2 dashes on rural trunk: {rural_runs:?}");
    for (_, len) in &rural_runs {
        assert!((len - 4.0).abs() < 0.3, "expected 4.0 m M-1.2 dash, got {len:.2}");
    }

    let town = vec![
        Point2::new(-20.0, -30.0),
        Point2::new(420.0, -30.0),
        Point2::new(420.0, 30.0),
        Point2::new(-20.0, 30.0),
    ];
    let urban_scene = generate(
        &roads,
        &[[0.0, 0.0], [400.0, 0.0]],
        StreetAnnotations::default().with_urban_area(town),
    );
    let urban_runs = centre_runs(&paint_triangles(&urban_scene));
    assert!(urban_runs.len() >= 25, "expected M-1.3 dashes on urban trunk: {urban_runs:?}");
    for (_, len) in &urban_runs {
        assert!((len - 2.0).abs() < 0.3, "expected 2.0 m M-1.3 dash, got {len:.2}");
    }
}

#[test]
fn t_junction_with_stop_node_paints_stop_bar_word_and_dashed_main_mouth_edge() {
    // Principal (8 m, 2 carriles) por z = 0; secundaria (6 m, 2 carriles) entra desde z = +120
    // con un nodo `highway=stop` a 6 m del cruce.
    let roads = [
        road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 8.0),
        road(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 8.0),
        road(
            3,
            HighwayKind::Secondary,
            [4, 2],
            [(150.0, 120.0), (150.0, 0.0)],
            6.0,
        ),
    ];
    let street = StreetAnnotations::default()
        .with_road_tags(
            1,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        )
        .with_road_tags(
            2,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        )
        .with_road_tags(
            3,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        )
        .with_stop(Point2::new(150.0, 6.0));
    let scene = generate(&roads, &[[10.0, 0.0], [290.0, 0.0]], street);
    let tris = paint_triangles(&scene);

    // 1. El eje de la principal sigue continuo a través del cruce (sin corte en x = 150).
    let runs = centre_runs(&tris);
    assert!(
        runs.iter().any(|&(s, len)| s <= 125.0 && s + len >= 175.0),
        "el eje de la principal debe cruzar continuo por x = 150: {runs:?}"
    );

    // 2. El borde opuesto (z ~ -2,92) es continuo por el cruce; el de la boca (z ~ +2,92) se
    //    interrumpe con trazos cortos (~1 m) frente a la secundaria. La línea va sobre el borde
    //    del carril: media calzada (4 m) menos el retranqueo de la norma (0,26 m) menos el arcén
    //    de una principal (0,75 m) menos media línea.
    let edge_runs = |z_target: f32| -> Vec<(f64, f64)> {
        let mut spans: Vec<(f64, f64)> = tris
            .iter()
            .filter(|t| t.iter().all(|p| (p[2] - z_target).abs() < 0.25))
            .map(|t| {
                let lo = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
                let hi = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
                (lo, hi)
            })
            .collect();
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut out: Vec<(f64, f64)> = Vec::new();
        for (lo, hi) in spans {
            match out.last_mut() {
                Some((_, end)) if lo <= *end + 0.02 => *end = end.max(hi),
                _ => out.push((lo, hi)),
            }
        }
        out.into_iter().map(|(s, e)| (s, e - s)).collect()
    };
    let opposite_runs = edge_runs(-2.915);
    assert!(
        opposite_runs
            .iter()
            .any(|&(s, len)| s <= 120.0 && s + len >= 180.0),
        "el borde opuesto a la boca debe seguir continuo: {opposite_runs:?}"
    );
    let mouth_runs = edge_runs(2.915);
    let mouth_dashes: Vec<_> = mouth_runs
        .iter()
        .filter(|&&(s, len)| s >= 143.0 && s + len <= 157.0 && (len - 1.0).abs() < 0.25)
        .collect();
    assert!(
        mouth_dashes.len() >= 2,
        "el borde de la principal en la boca debe ir con discontinua de ~1 m: {mouth_runs:?}"
    );

    // 3. La secundaria lleva la línea de detención (0,40 m) en z ~ 6 y la palabra STOP aguas arriba (z ~ 8,2).
    let has_stop_bar = tris.iter().any(|t| {
        let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        let x0 = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let x1 = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
        (z1 - z0 - 0.40).abs() < 0.05 && (0.5 * (z0 + z1) - 6.0).abs() < 0.5 && (x1 - x0) > 2.0
    });
    assert!(has_stop_bar, "falta la línea de detención de 0,40 m en la secundaria");

    let stop_word_tris: Vec<_> = tris
        .iter()
        .filter(|t| {
            let cz = (t[0][2] + t[1][2] + t[2][2]) / 3.0;
            let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            (7.0..=9.5).contains(&cz) && (150.3..=153.5).contains(&cx)
        })
        .collect();
    // S(5 quads) + T(2 quads) + O(4 quads) + P(4 quads) = 15 quads = 30 triangles.
    assert_eq!(
        stop_word_tris.len(),
        30,
        "la palabra STOP debe generar 15 cuadriláteros (30 triángulos) en el carril de aproximación"
    );

    // 4. Ninguna marca de la secundaria invade la calzada de la principal (|z| < 4).
    for m in paint_meshes(&scene)
        .into_iter()
        .filter(|m| m.name.starts_with("markings_branch_"))
    {
        for v in &m.vertices {
            assert!(
                v.pos[2].abs() >= 3.9,
                "marca del ramal '{}' invade la calzada principal en {:?}",
                m.name,
                v.pos
            );
        }
    }
}

#[test]
fn traffic_island_and_core_carriageway_clipping_leave_no_marks_outside_asphalt() {
    // Horquilla en Y con una isleta cerrada en medio: la malla del núcleo recorta todas las
    // marcas contra la calzada real (`Carriageway | Deck`), dejando 0 marcas dentro de la isleta
    // ni sobre los arcenes.
    let roads = [
        road(1, HighwayKind::Primary, [1, 2], [(-80.0, 0.0), (-20.0, 0.0)], 8.0),
        road(2, HighwayKind::Primary, [2, 3], [(-20.0, 0.0), (20.0, -9.0)], 8.0),
        road(3, HighwayKind::Primary, [2, 4], [(-20.0, 0.0), (20.0, 9.0)], 8.0),
        road(4, HighwayKind::Primary, [3, 5], [(20.0, -9.0), (80.0, 0.0)], 8.0),
        road(5, HighwayKind::Primary, [4, 5], [(20.0, 9.0), (80.0, 0.0)], 8.0),
    ];
    let mut scene = generate(&roads, &[[-70.0, 0.0], [75.0, 0.0]], StreetAnnotations::default());

    let plan_ways: Vec<PlanWay> = roads
        .iter()
        .map(|r| PlanWay {
            points: r.points.iter().map(|p| [p.x, p.z]).collect(),
            heights: vec![100.0; r.points.len()],
            footpath: false,
            kind: r.kind,
            oneway: r.oneway,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: r.id == 1 || r.id == 2 || r.id == 4,
            carriageway_m: 8.0,
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        })
        .collect();
    let plan = build_plan(&plan_ways, &PlanConfig::default());
    let islands = plan.traffic_islands(2500.0);
    assert!(!islands.is_empty(), "la horquilla cerrada debe formar una isleta");

    // Inyecta además una marca falsa cruzando la isleta y el arcén para probar el recorte del núcleo.
    let v = |x: f32, z: f32| terracorsa_road_solver::Vertex {
        pos: [x, 100.02, z],
        normal: [0.0, 1.0, 0.0],
        uv: [0.45, 0.0],
    };
    let rogue = MeshData {
        name: "markings_rogue".to_string(),
        material: "markings".to_string(),
        surface_kind: terracorsa_road_solver::SurfaceKind::Road,
        mesh_material: MeshMaterial::Markings,
        is_physics: false,
        vertices: vec![
            v(10.0, -2.0),
            v(15.0, -2.0),
            v(15.0, 2.0),
            v(10.0, 2.0),
            v(-50.0, 4.2),
            v(-40.0, 4.2),
            v(-40.0, 4.8),
            v(-50.0, 4.8),
        ],
        indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
    };
    scene.chunks[0].meshes.push(rogue);

    let tiles: Vec<_> = (-1..=0)
        .flat_map(|cx| {
            let plan_ref = &plan;
            let ways_ref = &plan_ways;
            (-1..=0).map(move |cz| {
                let ground = |_: f64, _: f64| 100.0;
                core_tile(
                    plan_ref,
                    ways_ref,
                    &ground,
                    (cx, cz),
                    100.0,
                    &MeshConfig::default(),
                    &HeightConfig::default(),
                )
            })
        })
        .collect();

    clip_markings_to_carriageway(&plan, &tiles, &mut scene);

    let tris = paint_triangles(&scene);
    assert!(!tris.is_empty(), "la carretera principal debe conservar sus marcas");
    for tri in &tris {
        let cx = ((tri[0][0] + tri[1][0] + tri[2][0]) / 3.0) as f64;
        let cz = ((tri[0][2] + tri[1][2] + tri[2][2]) / 3.0) as f64;
        if SurfacePlan::in_islands(&islands, [cx, cz]) {
            panic!(
                "marca encontrada dentro de la isleta en ({cx:.2}, {cz:.2}), plan.class_at={:?}, tri={tri:?}",
                plan.class_at([cx, cz])
            );
        }
        assert!(
            matches!(plan.class_at([cx, cz]), Some(SurfaceClass::Carriageway | SurfaceClass::Deck)),
            "marca fuera de la calzada del núcleo en ({cx:.2}, {cz:.2}): {:?}",
            plan.class_at([cx, cz])
        );
    }
}

#[test]
fn roundabout_emits_ring_edge_lines_and_entry_give_way_but_not_on_oneway_exit() {
    // Glorieta de 4 nodos (radio 20 m) con un ramal de entrada (oneway) y otro de salida (oneway).
    let mut ring_segs = Vec::new();
    let ring_nids = [10_u64, 11, 12, 13];
    let ring_pts = [(20.0, 0.0), (0.0, 20.0), (-20.0, 0.0), (0.0, -20.0)];
    let mut street = StreetAnnotations::default();
    for i in 0..4 {
        let j = (i + 1) % 4;
        let mut r = road(
            100 + i as u64,
            HighwayKind::Secondary,
            [ring_nids[i], ring_nids[j]],
            [ring_pts[i], ring_pts[j]],
            6.0,
        );
        r.oneway = true;
        r.lanes = 1;
        ring_segs.push(r);
        street = street.with_road_tags(
            100 + i as u64,
            RoadStreetTags {
                roundabout: true,
                lanes: Some(1),
                ..Default::default()
            },
        );
    }
    let mut entry = road(
        201,
        HighwayKind::Secondary,
        [20, 10],
        [(100.0, 0.0), (20.0, 0.0)],
        6.0,
    );
    entry.oneway = true;
    entry.lanes = 1;
    let mut exit = road(
        202,
        HighwayKind::Secondary,
        [12, 21],
        [(-20.0, 0.0), (-100.0, 0.0)],
        6.0,
    );
    exit.oneway = true;
    exit.lanes = 1;
    let mut roads = ring_segs;
    roads.push(entry);
    roads.push(exit);

    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(street)
        .generate(&graph, &solved, &elevations, &flat, &[]);

    let give_ways: Vec<_> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("markings_give_way_"))
        .collect();
    assert!(!give_ways.is_empty(), "la entrada a la glorieta debe llevar triángulos de ceda");
    for gw in &give_ways {
        for v in &gw.vertices {
            assert!(
                v.pos[0] > 20.0,
                "la salida de un sentido no debe llevar ceda el paso (v={:?})",
                v.pos
            );
        }
    }
    // El anillo debe emitir líneas de borde (`markings_edge_*`).
    let ring_marks: usize = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with("markings_") && !m.name.starts_with("markings_give_way"))
        .map(|m| m.indices.len() / 3)
        .sum();
    assert!(ring_marks > 10, "el anillo y la boca deben llevar líneas de borde y ceda: {ring_marks}");
}

#[test]
fn short_link_below_period_emits_no_longitudinal_stub() {
    // Enlace corto de 8 m (< período M-1.2 de 12,5 m) unido a dos cruces: no debe emitir
    // ningún trozo suelto de línea longitudinal.
    let roads = [
        road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (100.0, 0.0)], 8.0),
        road(2, HighwayKind::Primary, [2, 3], [(100.0, 0.0), (108.0, 0.0)], 8.0),
        road(3, HighwayKind::Primary, [3, 4], [(108.0, 0.0), (208.0, 0.0)], 8.0),
        road(4, HighwayKind::Secondary, [2, 5], [(100.0, 0.0), (100.0, 60.0)], 6.0),
        road(5, HighwayKind::Secondary, [3, 6], [(108.0, 0.0), (108.0, -60.0)], 6.0),
    ];
    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("free roam");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default()).generate(
        &graph,
        &solved,
        &elevations,
        &flat,
        &[],
    );
    let link_mesh = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .find(|m| m.name == "markings_edge_1");
    if let Some(m) = link_mesh {
        assert!(
            m.indices.is_empty(),
            "el tramo de 8 m menor que el período no debe emitir marcas longitudinales"
        );
    }
}

/// Lateral `[z_min, z_max]` thickness of flat paint triangles whose centroid sits within `tol` of `z_target`.
fn longitudinal_line_widths_at(tris: &[[[f32; 3]; 3]], z_target: f64, tol: f64) -> Vec<f64> {
    tris.iter()
        .filter(|t| {
            let cz = (t[0][2] + t[1][2] + t[2][2]) as f64 / 3.0;
            let cy = (t[0][1] + t[1][1] + t[2][1]) as f64 / 3.0;
            (cy - 100.0).abs() < 0.25 && (cz - z_target).abs() < tol
        })
        .map(|t| {
            let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min) as f64;
            let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max) as f64;
            z1 - z0
        })
        .filter(|w| *w > 0.01)
        .collect()
}

#[test]
fn line_widths_follow_8_2_ic_for_conventional_narrow_and_urban_roads() {
    // 1. Conventional 8 m rural road with shoulders -> 15 cm centre line and 15 cm edge lines.
    let conv = [road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (200.0, 0.0)], 8.0)];
    let conv_scene = generate(&conv, &[[0.0, 0.0], [200.0, 0.0]], StreetAnnotations::default());
    let conv_tris = paint_triangles(&conv_scene);
    let centre_w = longitudinal_line_widths_at(&conv_tris, 0.0, 0.15);
    assert!(!centre_w.is_empty(), "conventional road must emit a centre line");
    for w in &centre_w {
        assert!(
            (w - 0.15).abs() < 0.005,
            "conventional centre line must be 0.15 m wide, got {w:.4}"
        );
    }
    // The edge line lies on the lane edge: half the asphalt (4 m) less the recess of the standard
    // (0.26 m) less the paved shoulder of the class (0.5 m on a secondary) less half the line.
    let edge_w = longitudinal_line_widths_at(&conv_tris, 3.165, 0.20);
    assert!(!edge_w.is_empty(), "8 m conventional road must emit edge lines");
    for w in &edge_w {
        assert!(
            (w - 0.15).abs() < 0.005,
            "conventional edge line must be 0.15 m wide, got {w:.4}"
        );
    }

    // 2. Narrow < 6 m rural road with explicit lanes=2 -> 10 cm line width.
    let narrow = [road(1, HighwayKind::Secondary, [1, 2], [(0.0, 0.0), (200.0, 0.0)], 5.6)];
    let narrow_scene = generate(
        &narrow,
        &[[0.0, 0.0], [200.0, 0.0]],
        StreetAnnotations::default().with_road_tags(
            1,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        ),
    );
    let narrow_w = longitudinal_line_widths_at(&paint_triangles(&narrow_scene), 0.0, 0.15);
    assert!(!narrow_w.is_empty(), "5.6 m road with lanes=2 must emit a centre line");
    for w in &narrow_w {
        assert!(
            (w - 0.10).abs() < 0.005,
            "road narrower than 6 m must use 0.10 m line width, got {w:.4}"
        );
    }

    // 3. Urban 7 m road with sidewalks (no shoulder) -> 10 cm line width.
    let urban_poly = vec![
        Point2::new(-20.0, -30.0),
        Point2::new(220.0, -30.0),
        Point2::new(220.0, 30.0),
        Point2::new(-20.0, 30.0),
    ];
    let urban = [road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (200.0, 0.0)], 7.0)];
    let urban_scene = generate(
        &urban,
        &[[0.0, 0.0], [200.0, 0.0]],
        StreetAnnotations::default().with_urban_area(urban_poly),
    );
    let urban_w = longitudinal_line_widths_at(&paint_triangles(&urban_scene), 0.0, 0.15);
    assert!(!urban_w.is_empty(), "urban primary must emit a centre line");
    for w in &urban_w {
        assert!(
            (w - 0.10).abs() < 0.005,
            "urban road without shoulders must use 0.10 m line width, got {w:.4}"
        );
    }
}

#[test]
fn longitudinal_uv_u_advances_with_metres_across_dashes() {
    let scene = straight_two_way(StreetAnnotations::default());
    let meshes = paint_meshes(&scene);
    let u_vals: Vec<f32> = meshes
        .iter()
        .flat_map(|m| m.vertices.iter().filter(|v| v.pos[2].abs() < 0.2))
        .map(|v| v.uv[0])
        .collect();
    assert!(!u_vals.is_empty());
    let min_u = u_vals.iter().copied().fold(f32::INFINITY, f32::min);
    let max_u = u_vals.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_u - min_u > 20.0,
        "UV u must advance with metres along the 300 m road, got {min_u}..{max_u}"
    );
}

#[test]
fn zebra_crossing_has_50_cm_bands_50_cm_gaps_4_m_long_and_wheel_wear_uvs() {
    let roads = [road(
        1,
        HighwayKind::Residential,
        [1, 2],
        [(0.0, 0.0), (200.0, 0.0)],
        7.0,
    )];
    let street = StreetAnnotations::default()
        .with_road_tags(
            1,
            RoadStreetTags {
                sidewalk: Some(SidewalkTag::Both),
                ..Default::default()
            },
        )
        .with_crossing(Point2::new(100.0, 0.0));
    let scene = generate(&roads, &[[0.0, 0.0], [200.0, 0.0]], street);
    let tris: Vec<_> = paint_triangles(&scene)
        .into_iter()
        .filter(|t| {
            let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            (cx - 100.0).abs() <= 2.1
        })
        .collect();
    assert!(!tris.is_empty(), "zebra crossing must emit marking triangles");

    // Group triangles into individual zebra bands by their lateral center z.
    let mut bands: Vec<(f64, f64, f64)> = Vec::new();
    for t in &tris {
        let x0 = t.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min) as f64;
        let x1 = t.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max) as f64;
        let z0 = t.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min) as f64;
        let z1 = t.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max) as f64;
        let dx = x1 - x0;
        let dz = z1 - z0;
        assert!(
            (dx - 4.0).abs() < 0.05,
            "zebra band must be 4.0 m long parallel to the street axis, got {dx:.3}"
        );
        assert!(
            (dz - 0.50).abs() < 0.02,
            "zebra band must be 0.50 m wide, got {dz:.3}"
        );
        let cz = 0.5 * (z0 + z1);
        if !bands.iter().any(|b| (b.0 - cz).abs() < 0.05) {
            bands.push((cz, dz, dx));
        }
    }
    bands.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(bands.len(), 7, "7.0 m carriageway fits 7 bands of 0.50 m / 0.50 m gap: {bands:?}");
    for pair in bands.windows(2) {
        let pitch = pair[1].0 - pair[0].0;
        assert!(
            (pitch - 1.00).abs() < 0.02,
            "50 cm band + 50 cm gap requires 1.00 m pitch, got {pitch:.3}"
        );
    }

    // Inner carriageway stripes use worn band (v > 0.5), outer curb stripes use fresh band (v < 0.5).
    for m in paint_meshes(&scene) {
        for v in &m.vertices {
            if v.pos[2].abs() < 1.5 {
                assert!(
                    v.uv[1] >= 0.50,
                    "inner zebra stripe at z={} must sample worn band, got v={}",
                    v.pos[2],
                    v.uv[1]
                );
            } else if v.pos[2].abs() > 2.8 {
                assert!(
                    v.uv[1] <= 0.50,
                    "outer curb zebra stripe at z={} must sample fresh band, got v={}",
                    v.pos[2],
                    v.uv[1]
                );
            }
        }
    }
}

#[test]
fn stop_word_follows_m64_dimensions() {
    let roads = [
        road(1, HighwayKind::Primary, [1, 2], [(0.0, 0.0), (150.0, 0.0)], 8.0),
        road(2, HighwayKind::Primary, [2, 3], [(150.0, 0.0), (300.0, 0.0)], 8.0),
        road(3, HighwayKind::Secondary, [4, 2], [(150.0, 120.0), (150.0, 0.0)], 6.0),
    ];
    let street = StreetAnnotations::default()
        .with_road_tags(
            3,
            RoadStreetTags {
                lanes: Some(2),
                ..Default::default()
            },
        )
        .with_stop(Point2::new(150.0, 6.0));
    let scene = generate(&roads, &[[10.0, 0.0], [290.0, 0.0]], street);
    let stop_pts: Vec<[f32; 3]> = paint_triangles(&scene)
        .into_iter()
        .filter(|t| {
            let cz = (t[0][2] + t[1][2] + t[2][2]) / 3.0;
            let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            (7.0..=9.5).contains(&cz) && (150.3..=153.5).contains(&cx)
        })
        .flatten()
        .collect();
    let z0 = stop_pts.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
    let z1 = stop_pts.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
    let x0 = stop_pts.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
    let x1 = stop_pts.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        ((z1 - z0) - 1.60).abs() < 0.05,
        "M-6.4 STOP height must be 1.60 m, got {:.3}",
        z1 - z0
    );
    assert!(
        ((x1 - x0) - 2.09).abs() < 0.05,
        "M-6.4 STOP width must be 2.09 m on a 3.0 m lane, got {:.3}",
        x1 - x0
    );
}
/// Builds the hairpin used by the return-arrow test: a straight run, a blind curve and a return
/// leg, all on one way.
fn hairpin_road() -> RoadInput {
    let mut points: Vec<(f64, f64)> = Vec::new();
    for i in 0..=12 {
        points.push((i as f64 * 10.0, 0.0));
    }
    let cx = 120.0;
    let r = 26.0;
    for i in 1..=16 {
        let a = std::f64::consts::FRAC_PI_2 * i as f64 / 16.0;
        points.push((cx - r + r * a.cos(), r * a.sin()));
    }
    for i in 0..=12 {
        points.push((cx - 2.0 * r + i as f64 * 10.0, 2.0 * r));
    }
    RoadInput {
        id: 1,
        name: Some("Vía con curva ciega".to_string()),
        kind: HighwayKind::Secondary,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: (1..=points.len() as u64).collect(),
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Signed lateral offset (metres) of a point from the solved centreline: positive to the right of
/// the direction of travel, and `None` when the point is farther than `max_m` from the road.
fn lateral_offset(
    samples: &[(f64, Point2, Point2)],
    p: [f32; 3],
    max_m: f64,
) -> Option<f64> {
    let px = f64::from(p[0]);
    let pz = f64::from(p[2]);
    let mut best: Option<(f64, f64)> = None;
    for &(s, pos, tan) in samples {
        let _ = s;
        let d = ((px - pos.x).powi(2) + (pz - pos.z).powi(2)).sqrt();
        if best.is_none_or(|b| d < b.0) {
            let right = tan.perp();
            let lat = (px - pos.x) * right.x + (pz - pos.z) * right.z;
            best = Some((d, lat));
        }
    }
    let (d, lat) = best?;
    (d <= max_m).then_some(lat)
}

#[test]
fn a_blind_curve_paints_no_invented_return_arrows() {
    // Carretera convencional que entra en una curva cerrada sin visibilidad: el eje pasa de
    // discontinua a continua, pero no se pintan flechas de retorno (M-5.2). Ninguna fuente dice
    // dónde están, y deducirlas las ponía en carreteras que no las tienen, en el carril del otro
    // sentido y montadas unas sobre otras (visto en una etapa generada).
    let input = hairpin_road();
    let first = input.points[0];
    let last = *input.points.last().unwrap();
    let graph = RoadGraph::from_roads(&[input]).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::Coord(first),
                StageWaypoint::Coord(last),
            ],
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    let scene = MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .generate(&graph, &solved, &elevations, &flat, &[]);

    // The route in road coordinates: the solved centreline sampled every two metres.
    let samples: Vec<(f64, Point2, Point2)> = {
        let mut v = Vec::new();
        let mut s = 0.0;
        while s <= solved.total_length_m {
            let c = solved.sample_at(s);
            v.push((s, c.pos, c.tangent));
            s += 2.0;
        }
        v
    };

    let tris = paint_triangles(&scene);
    assert!(!tris.is_empty(), "sin pintura no hay nada que analizar");

    // Where the paint sits across the road: the centre line is a band around 0, an edge line near
    // ±2.7 m, and the return arrows in the lane between them.
    let mut in_lane = 0usize;
    for t in &tris {
        let centroid = [
            (t[0][0] + t[1][0] + t[2][0]) / 3.0,
            (t[0][1] + t[1][1] + t[2][1]) / 3.0,
            (t[0][2] + t[1][2] + t[2][2]) / 3.0,
        ];
        if let Some(lat) = lateral_offset(&samples, centroid, 6.0) {
            if lat.abs() > 0.6 && lat.abs() < 2.4 {
                in_lane += 1;
            }
        }
    }
    assert!(
        in_lane == 0,
        "no hay pintura en mitad del carril, \
         y solo {in_lane} triángulos caen fuera del eje y de las líneas de borde"
    );
}

#[test]
fn photo_evidence_paints_a_centre_line_where_osm_gives_none() {
    // El brief: en una vía de doble sentido sin `lanes` ni ancho, si la foto muestra el eje con
    // confianza se pinta. Aquí la foto lo muestra discontinuo y OSM no dice nada de anchura, así
    // que sin la evidencia el eje no saldría y con ella sí.
    let scene = straight_two_way(StreetAnnotations::default());
    let runs_without = centre_runs(&paint_triangles(&scene));
    assert!(
        !runs_without.is_empty(),
        "sin foto, la regla por clase ya pinta la M-1.2 en una secundaria"
    );

    // La misma vía, pero con la evidencia de la foto pidiendo el eje continuo: el trazo tiene que
    // cambiar de discontinuo a continuo, que es lo que la foto decide.
    let street = StreetAnnotations::default().with_road_photo_paint(
        1,
        PhotoPaint {
            centre: Some(CentreLine::Solid),
            edges: false,
        },
    );
    let scene = straight_two_way(street);
    let runs = centre_runs(&paint_triangles(&scene));
    let covered: f64 = runs.iter().map(|(_, len)| len).sum();
    assert!(
        runs.len() == 1 && covered > 270.0,
        "la foto pide eje continuo y el resultado es {runs:?}"
    );
}

#[test]
fn a_marking_centre_tag_beats_the_photo() {
    // Lo que dice el mapa manda sobre lo que sugiere el vuelo: `marking:centre=none` deja la vía
    // sin eje aunque la foto diga que hay uno.
    let street = StreetAnnotations::default()
        .with_road_tags(
            1,
            RoadStreetTags {
                centre_line: Some(CentreLine::None),
                ..RoadStreetTags::default()
            },
        )
        .with_road_photo_paint(
            1,
            PhotoPaint {
                centre: Some(CentreLine::Solid),
                edges: false,
            },
        );
    let scene = straight_two_way(street);
    let runs = centre_runs(&paint_triangles(&scene));
    assert!(
        runs.is_empty(),
        "marking:centre=none tiene que ganar a la foto, y salen {runs:?}"
    );
}

#[test]
fn tyre_track_bands_are_paint_and_never_a_collision_surface() {
    // AC reads any name that starts with a digit and a surface key (`1ROAD_`, `1WALL_`) as a
    // collision mesh. A band 1.5 cm over the asphalt with such a name would be what the wheels
    // touch, with a wall's grip.
    let scene = straight_two_way(StreetAnnotations::default());
    let names: Vec<&str> = scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .map(|m| m.name.as_str())
        .collect();
    let names: Vec<&str> = names.into_iter().filter(|n| n.contains("wear")).collect();
    assert!(!names.is_empty(), "la carretera debería llevar bandas de rodadura");
    for name in names {
        assert!(
            !name.starts_with(|c: char| c.is_ascii_digit()),
            "la banda de rodadura «{name}» sería una superficie de colisión"
        );
    }
}

/// Lateral runs of the centre paint on one side of the axis: triangles whose centroid sits on
/// `side` (`+1.0` right, `-1.0` left) and within half a metre of the axis, merged along x.
fn centre_runs_side(triangles: &[[[f32; 3]; 3]], side: f64) -> Vec<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = triangles
        .iter()
        .filter(|t| {
            let cz = (t[0][2] + t[1][2] + t[2][2]) as f64 / 3.0;
            cz * side > 0.01 && cz.abs() < 0.5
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
            Some((_, end)) if lo <= *end + 0.02 => *end = end.max(hi),
            _ => runs.push((lo, hi)),
        }
    }
    runs.into_iter().map(|(s, e)| (s, e - s)).collect()
}

/// The same straight two-way 6 m road, but with the photo's per-stretch wear map applied to the
/// centre paint.
fn straight_two_way_with_worn(stretches: Vec<(f64, f64, f32)>) -> GeneratedScene {
    let roads = [road(
        1,
        HighwayKind::Secondary,
        [1, 2],
        [(0.0, 0.0), (300.0, 0.0)],
        6.0,
    )];
    let graph = RoadGraph::from_roads(&roads).expect("graph build");
    let flat = |_: f64, _: f64| 100.0;
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: [[0.0, 0.0], [300.0, 0.0]]
                .iter()
                .map(|&[x, z]| StageWaypoint::Coord(Point2::new(x, z)))
                .collect(),
            split_count: 1,
        })
        .expect("rally solve");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, &flat)
        .expect("elevations");
    MeshGenerator::new(MeshGenConfig::default())
        .with_street_annotations(StreetAnnotations::default())
        .with_centre_line_worn(stretches)
        .generate(&graph, &solved, &elevations, &flat, &[])
}

#[test]
fn overtaking_forward_no_backward_yes_paints_solid_right_and_dashed_left() {
    // `overtaking:forward=no` + `overtaking:backward=yes`: adelantar solo se permite en el sentido
    // contrario (a la izquierda del sentido de la marcha), así que la continua va a la derecha y la
    // discontinua a la izquierda.
    let street = StreetAnnotations::default().with_road_tags(
        1,
        RoadStreetTags {
            overtaking_forward: Some(false),
            overtaking_backward: Some(true),
            ..RoadStreetTags::default()
        },
    );
    let scene = straight_two_way(street);
    let tris = paint_triangles(&scene);

    let right = centre_runs_side(&tris, 1.0);
    let left = centre_runs_side(&tris, -1.0);

    // Derecha: una sola continua de ~300 m.
    let right_covered: f64 = right.iter().map(|(_, len)| len).sum();
    assert!(
        right_covered > 270.0 && right.len() <= 2,
        "la continua debe ir a la derecha y no partirse: {right:?}"
    );
    // Izquierda: discontinua M-1.2 (trazos de 4 m, período 12,5 m).
    assert!(left.len() >= 15, "la izquierda debe ir discontinua: {left:?}");
    for (_, len) in &left {
        assert!(
            (len - 4.0).abs() < 0.3,
            "trazo izquierdo de {len:.2} m, debía ser 4,0: {left:?}"
        );
    }
}

#[test]
fn worn_photo_paints_gapped_and_broken_centre_dashes() {
    // El brief: la foto muestra la pintura desgastada y la línea central sale desgastada (trazos
    // rotos y faltantes), no perfecta; donde la foto es nítida la línea queda nítida.
    let crisp = straight_two_way(StreetAnnotations::default());
    let worn = straight_two_way_with_worn(vec![(0.0, 300.0, 1.0)]);

    let crisp_runs = centre_runs(&paint_triangles(&crisp));
    let worn_runs = centre_runs(&paint_triangles(&worn));
    let crisp_covered: f64 = crisp_runs.iter().map(|(_, len)| len).sum();
    let worn_covered: f64 = worn_runs.iter().map(|(_, len)| len).sum();

    assert!(
        crisp_covered > 80.0,
        "la línea nítida cubre ~96 m de trazos, salen {crisp_covered:.1}: {crisp_runs:?}"
    );
    assert!(
        worn_covered < crisp_covered * 0.5,
        "la línea desgastada pierde trazos: nítida {crisp_covered:.1} m, desgastada {worn_covered:.1} m"
    );
    assert!(
        worn_runs.len() < crisp_runs.len(),
        "menos trazos al desgastarse: {crisp_runs:?} -> {worn_runs:?}"
    );
}
