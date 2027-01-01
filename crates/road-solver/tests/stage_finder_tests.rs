// SPDX-License-Identifier: AGPL-3.0-or-later

//! El buscador propone tramos dentro de la caja: uno revirado cuando se piden curvas, el camino
//! de tierra cuando se pide tierra, variedad cuando no se pide nada, y nunca dos versiones casi
//! iguales del mismo tramo. Todo sin red y siempre igual para la misma caja y los mismos filtros.

use terracorsa_road_solver::stage_finder::{
    find_stages, CornerPreference, LengthPreference, ReliefPreference, StageQuery,
    SurfacePreference, VillagePreference,
};
use terracorsa_road_solver::{
    HighwayKind, Point2, RoadGraph, RoadInput, RoadSurfaceType,
};

fn road(
    id: u64,
    kind: HighwayKind,
    surface: RoadSurfaceType,
    node_ids: &[u64],
    points: &[(f64, f64)],
) -> RoadInput {
    // Sin IDs explícitos cada punto es un nodo propio: solo los extremos parten la vía, así que
    // las curvas del trazado quedan dentro de una sola arista.
    let node_ids = if node_ids.is_empty() {
        (0..points.len() as u64).map(|i| id * 1000 + i).collect()
    } else {
        node_ids.to_vec()
    };
    RoadInput {
        id,
        name: Some(format!("Vía {id}")),
        kind,
        surface,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge: false,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids,
        points: points.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
    }
}

/// Una carretera recta de 8 km, otra revirada de unos 7 km y un camino de tierra recto de 8 km.
fn three_roads() -> RoadGraph {
    let straight: Vec<(f64, f64)> = (0..=20).map(|i| (i as f64 * 400.0, 0.0)).collect();
    let mut twisty = Vec::new();
    for i in 0..=20 {
        let z = if i % 2 == 0 { -150.0 } else { 150.0 };
        twisty.push((i as f64 * 200.0, 6000.0 + z));
    }
    let dirt = vec![(0.0, 12000.0), (8000.0, 12000.0)];
    let roads = [
        road(
            1,
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[],
            &straight,
        ),
        road(
            2,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            &[],
            &twisty,
        ),
        road(
            3,
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[],
            &dirt,
        ),
    ];
    RoadGraph::from_roads(&roads).expect("grafo sintético")
}

fn flat(_x: f64, _z: f64) -> f64 {
    0.0
}

fn query() -> StageQuery {
    StageQuery::default()
}

#[test]
fn twisty_filter_puts_the_twisty_asphalt_road_first() {
    let graph = three_roads();
    let q = StageQuery {
        corners: Some(CornerPreference::Twisty),
        ..query()
    };
    let candidates = find_stages(&graph, &q, &flat, &[]);
    assert!(!candidates.is_empty(), "el buscador no propuso ningún tramo");
    assert!(
        candidates[0].curves_per_km > 8.0,
        "el primero debería ser el revirado: {:.1} curvas/km",
        candidates[0].curves_per_km
    );
}

#[test]
fn dirt_filter_puts_the_track_first() {
    let graph = three_roads();
    let q = StageQuery {
        surface: Some(SurfacePreference::Dirt),
        ..query()
    };
    let candidates = find_stages(&graph, &q, &flat, &[]);
    assert!(!candidates.is_empty(), "el buscador no propuso ningún camino");
    assert!(
        candidates[0].paved_fraction() < 0.05,
        "el primero debería ser de tierra: {:.0} % asfalto",
        candidates[0].paved_fraction() * 100.0
    );
}

#[test]
fn without_filters_the_selection_mixes_pavement_and_dirt() {
    let graph = three_roads();
    let candidates = find_stages(&graph, &query(), &flat, &[]);
    assert!(!candidates.is_empty(), "el buscador no propuso ningún tramo");
    assert!(
        candidates.iter().any(|c| c.paved_fraction() > 0.9),
        "sin filtros tiene que haber un tramo de asfalto"
    );
    assert!(
        candidates.iter().any(|c| c.paved_fraction() < 0.1),
        "sin filtros tiene que haber un tramo de tierra"
    );
}

#[test]
fn a_requested_length_keeps_every_candidate_inside_the_window() {
    let graph = three_roads();
    let q = StageQuery {
        length: Some(LengthPreference::ApproxKm(5.0)),
        ..query()
    };
    let candidates = find_stages(&graph, &q, &flat, &[]);
    assert!(!candidates.is_empty(), "no hay candidatos de unos 5 km");
    for candidate in &candidates {
        assert!(
            (3500.0..=6500.0).contains(&candidate.length_m),
            "candidato de {:.0} m fuera de la ventana de 5 km",
            candidate.length_m
        );
    }
}

/// Dos variantes del mismo tramo, una por la carretera y otra por un desvío de 200 m de fondo,
/// y un camino de tierra aparte. Las dos variantes comparten más del 30 % de su recorrido.
fn near_duplicate_roads() -> RoadGraph {
    let main = [(0.0, 0.0), (800.0, 0.0), (4200.0, 0.0), (5000.0, 0.0)];
    let detour = [(800.0, 0.0), (2500.0, 200.0), (4200.0, 0.0)];
    let dirt = [(0.0, 5000.0), (5000.0, 5000.0)];
    let roads = [
        road(
            1,
            HighwayKind::Tertiary,
            RoadSurfaceType::Asphalt,
            &[1, 2, 3, 4],
            &main,
        ),
        road(
            2,
            HighwayKind::Secondary,
            RoadSurfaceType::Asphalt,
            &[2, 5, 3],
            &detour,
        ),
        road(
            3,
            HighwayKind::Track,
            RoadSurfaceType::Dirt,
            &[],
            &dirt,
        ),
    ];
    RoadGraph::from_roads(&roads).expect("grafo con variantes")
}

#[test]
fn two_near_duplicate_candidates_do_not_come_out_together() {
    let graph = near_duplicate_roads();
    let q = StageQuery {
        surface: Some(SurfacePreference::Asphalt),
        length: Some(LengthPreference::ApproxKm(5.0)),
        max_results: 5,
        ..query()
    };
    let candidates = find_stages(&graph, &q, &flat, &[]);
    assert!(!candidates.is_empty(), "no hay candidatos asfaltados de 5 km");
    for (i, a) in candidates.iter().enumerate() {
        for b in candidates.iter().skip(i + 1) {
            let shared = a.shared_length_m(b);
            let shortest = a.length_m.min(b.length_m);
            assert!(
                shared / shortest.max(1.0) <= 0.31,
                "dos candidatos comparten {:.0} % de vía y no deberían salir juntos",
                100.0 * shared / shortest.max(1.0)
            );
        }
    }
    assert_eq!(
        candidates.len(),
        1,
        "las dos variantes del mismo tramo no pueden salir las dos: {:?}",
        candidates.iter().map(|c| c.length_m).collect::<Vec<_>>()
    );
}

#[test]
fn the_same_box_and_filters_give_the_same_candidates() {
    let graph = three_roads();
    let q = StageQuery {
        corners: Some(CornerPreference::Medium),
        relief: Some(ReliefPreference::Flat),
        villages: Some(VillagePreference::Avoid),
        ..query()
    };
    let first = find_stages(&graph, &q, &flat, &[]);
    let second = find_stages(&graph, &q, &flat, &[]);
    assert!(!first.is_empty(), "no hay candidatos que comparar");
    assert_eq!(first.len(), second.len(), "el número de candidatos cambia");
    for (a, b) in first.iter().zip(second.iter()) {
        assert_eq!(a.length_m.to_bits(), b.length_m.to_bits(), "longitud distinta");
        assert_eq!(a.score.to_bits(), b.score.to_bits(), "puntuación distinta");
        assert_eq!(a.points, b.points, "trazado distinto");
    }
}

#[test]
fn the_relief_comes_from_the_elevation_sampler() {
    let graph = three_roads();
    let slope = |x: f64, _z: f64| x * 0.02;
    let q = StageQuery {
        surface: Some(SurfacePreference::Asphalt),
        length: Some(LengthPreference::ApproxKm(5.0)),
        ..query()
    };
    let candidates = find_stages(&graph, &q, &slope, &[]);
    assert!(!candidates.is_empty(), "no hay candidatos con relieve");
    let candidate = &candidates[0];
    assert!(
        (candidate.ascent_m - 100.0).abs() < 15.0,
        "la subida de 5 km al 2 % debería rondar 100 m: {:.1} m",
        candidate.ascent_m
    );
    assert!(
        (candidate.max_slope_pct - 2.0).abs() < 0.5,
        "la pendiente máxima debería rondar el 2 %: {:.2} %",
        candidate.max_slope_pct
    );
}
