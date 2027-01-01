// SPDX-License-Identifier: AGPL-3.0-or-later

//! Puente entre los datos reales de la caja (OSM y relieve) y el buscador de tramos.
//!
//! Clasifica el firme de cada vía (con `surface`, `tracktype` y el tipo de vía), convierte los
//! núcleos de población en círculos y traduce el trazado local a latitud y longitud.

use std::path::PathBuf;

use serde::{Deserialize, Serialize};
use terracorsa_core_geo::{
    BoundingBox, BridgeStructure, HighwayKind as GeoHighwayKind, LocalProjection, OsmData, RoadWay,
    SurfaceType,
};
use terracorsa_road_solver::stage_finder::{
    find_stages, CornerPreference, LengthPreference, ReliefPreference, Settlement, StageCandidate,
    StageQuery, SurfacePreference, VillagePreference,
};
use terracorsa_road_solver::{
    HighwayKind, Point2, RoadGraph, RoadInput, RoadSurfaceType, SolverError,
};

use crate::engine::PipelineError;

/// Firme pedido.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StageSurface {
    Asphalt,
    Dirt,
    Mixed,
}

/// Curvas pedidas.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StageCorners {
    Fast,
    Medium,
    Twisty,
}

/// Desnivel pedido.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StageRelief {
    Flat,
    Medium,
    Mountain,
}

/// Qué hacer con los pueblos.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StageVillages {
    Avoid,
    Allow,
}

/// Petición de búsqueda de tramos. Todos los filtros son opcionales.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StageSearchRequest {
    /// `[min_lat, min_lon, max_lat, max_lon]` de la caja marcada.
    pub bbox: [f64; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<StageSurface>,
    /// Longitud mínima y máxima pedidas, en kilómetros.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub km_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub km_max: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corners: Option<StageCorners>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relief: Option<StageRelief>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub villages: Option<StageVillages>,
    #[serde(default = "default_max_results")]
    pub max_results: usize,
    #[serde(default = "default_online")]
    pub online: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cache_dir: Option<PathBuf>,
}

fn default_max_results() -> usize {
    5
}

fn default_online() -> bool {
    true
}

impl StageSearchRequest {
    /// Traduce la petición a los filtros del motor. Una longitud sin rango es «aproximada».
    pub fn to_query(&self) -> Result<StageQuery, String> {
        let length = match (self.km_min, self.km_max) {
            (None, None) => None,
            (Some(km), None) | (None, Some(km)) => Some(LengthPreference::ApproxKm(valid_km(km)?)),
            (Some(a), Some(b)) => {
                let (a, b) = (valid_km(a)?, valid_km(b)?);
                let (lo, hi) = (a.min(b), a.max(b));
                if (hi - lo) < 1e-9 {
                    Some(LengthPreference::ApproxKm(lo))
                } else {
                    Some(LengthPreference::RangeKm(lo, hi))
                }
            }
        };
        Ok(StageQuery {
            surface: self.surface.map(Into::into),
            length,
            corners: self.corners.map(Into::into),
            relief: self.relief.map(Into::into),
            villages: self.villages.map(Into::into),
            max_results: self.max_results,
        })
    }
}

fn valid_km(km: f64) -> Result<f64, String> {
    if !km.is_finite() || km <= 0.0 {
        return Err(format!("Longitud no válida: {km} km"));
    }
    Ok(km)
}

impl From<StageSurface> for SurfacePreference {
    fn from(value: StageSurface) -> Self {
        match value {
            StageSurface::Asphalt => SurfacePreference::Asphalt,
            StageSurface::Dirt => SurfacePreference::Dirt,
            StageSurface::Mixed => SurfacePreference::Mixed,
        }
    }
}

impl From<StageCorners> for CornerPreference {
    fn from(value: StageCorners) -> Self {
        match value {
            StageCorners::Fast => CornerPreference::Fast,
            StageCorners::Medium => CornerPreference::Medium,
            StageCorners::Twisty => CornerPreference::Twisty,
        }
    }
}

impl From<StageRelief> for ReliefPreference {
    fn from(value: StageRelief) -> Self {
        match value {
            StageRelief::Flat => ReliefPreference::Flat,
            StageRelief::Medium => ReliefPreference::Medium,
            StageRelief::Mountain => ReliefPreference::Mountain,
        }
    }
}

impl From<StageVillages> for VillagePreference {
    fn from(value: StageVillages) -> Self {
        match value {
            StageVillages::Avoid => VillagePreference::Avoid,
            StageVillages::Allow => VillagePreference::Allow,
        }
    }
}

/// Un tramo encontrado, con su ficha y los puntos para convertirlo en ruta A-B.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StageCandidateResponse {
    pub id: usize,
    pub length_m: f64,
    /// Porcentaje del recorrido sobre asfalto o adoquín.
    pub asphalt_pct: f64,
    /// Porcentaje del recorrido sin asfaltar.
    pub dirt_pct: f64,
    pub curves_per_km: f64,
    pub ascent_m: f64,
    pub descent_m: f64,
    pub max_slope_pct: f64,
    pub villages: usize,
    pub mean_width_m: f64,
    pub score: f64,
    /// Puntos editables de la ruta A-B, del inicio al final.
    pub waypoints: Vec<[f64; 2]>,
    /// Trazado completo sobre las vías.
    pub polyline: Vec<[f64; 2]>,
    /// Nombres de las vías que recorre, en orden y sin repetir.
    pub road_names: Vec<String>,
}

/// Respuesta de la búsqueda.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StageSearchResponse {
    pub candidates: Vec<StageCandidateResponse>,
    pub bbox: [f64; 4],
    pub elapsed_ms: u64,
    pub warnings: Vec<String>,
}

/// Vías de OSM listas para el grafo del buscador, con el firme ya clasificado.
///
/// `highway=track` y `tracktype` son tierra aunque no traigan `surface`: una pista agrícola no se
/// convierte en asfalto por omisión.
pub fn stage_roads(osm: &OsmData) -> Vec<RoadInput> {
    osm.ways
        .iter()
        .filter(|way| way.coords.len() >= 2 && way.highway.is_drivable())
        .map(|way| {
            let points: Vec<Point2> = way
                .coords
                .iter()
                .map(|coord| Point2::new(coord[0], coord[1]))
                .collect();
            let node_ids: Vec<u64> = way.node_ids.iter().map(|id| id.unsigned_abs()).collect();
            road_input_from_way(way, node_ids, points)
        })
        .collect()
}

/// Vías de OSM recortadas a los tramos que caen dentro de `bbox`, manteniendo los `node_ids`
/// originales para conservar los cruces interiores sin que ningún candidato salga de la caja.
pub fn stage_roads_in_bbox(
    osm: &OsmData,
    proj: &LocalProjection,
    bbox: &BoundingBox,
) -> Vec<RoadInput> {
    let mut out = Vec::new();
    for way in &osm.ways {
        if way.coords.len() < 2 || !way.highway.is_drivable() {
            continue;
        }
        let mut run_points: Vec<Point2> = Vec::new();
        let mut run_nodes: Vec<u64> = Vec::new();
        for (idx, coord) in way.coords.iter().enumerate() {
            let (lat, lon) = proj.unproject(coord[0], coord[1]);
            if bbox.contains(lat, lon) {
                run_points.push(Point2::new(coord[0], coord[1]));
                let node_id = way
                    .node_ids
                    .get(idx)
                    .map(|id| id.unsigned_abs())
                    .unwrap_or_else(|| way.id.unsigned_abs().saturating_mul(10_000) + idx as u64);
                run_nodes.push(node_id);
            } else if run_points.len() >= 2 {
                out.push(road_input_from_way(
                    way,
                    std::mem::take(&mut run_nodes),
                    std::mem::take(&mut run_points),
                ));
            } else {
                run_points.clear();
                run_nodes.clear();
            }
        }
        if run_points.len() >= 2 {
            out.push(road_input_from_way(way, run_nodes, run_points));
        }
    }
    out
}

fn road_input_from_way(
    way: &RoadWay,
    node_ids: Vec<u64>,
    points: Vec<Point2>,
) -> RoadInput {
    RoadInput {
        id: way.id.unsigned_abs(),
        name: way
            .name
            .clone()
            .or_else(|| way.tags.get("ref").map(|r| r.trim().to_string()))
            .filter(|name| !name.is_empty()),
        kind: solver_kind(way.highway),
        surface: stage_surface(way),
        lanes: way.effective_lanes(),
        width_m: way.width_m,
        oneway: way.oneway,
        bridge: way.bridge,
        bridge_structure: terracorsa_road_solver::BridgeStructure::Unspecified,
        tunnel: way.tunnel,
        layer: i32::from(way.layer),
        node_ids,
        points,
    }
}

fn solver_kind(kind: GeoHighwayKind) -> HighwayKind {
    match kind {
        GeoHighwayKind::Motorway => HighwayKind::Motorway,
        GeoHighwayKind::Primary => HighwayKind::Primary,
        GeoHighwayKind::Secondary => HighwayKind::Secondary,
        GeoHighwayKind::Tertiary => HighwayKind::Tertiary,
        GeoHighwayKind::Residential => HighwayKind::Residential,
        GeoHighwayKind::Unclassified => HighwayKind::Unclassified,
        GeoHighwayKind::Track => HighwayKind::Track,
        GeoHighwayKind::Raceway => HighwayKind::Raceway,
        GeoHighwayKind::Footway => HighwayKind::Footway,
    }
}

fn stage_surface(way: &RoadWay) -> RoadSurfaceType {
    let has_surface_tag = way
        .tags
        .get("surface")
        .is_some_and(|raw| SurfaceType::from_osm_tag(raw).is_some());
    if has_surface_tag {
        return solver_surface(way.surface_type);
    }
    if way.tags.contains_key("tracktype") || way.highway == GeoHighwayKind::Track {
        return RoadSurfaceType::Dirt;
    }
    solver_surface(way.surface_type)
}

fn solver_surface(surface: SurfaceType) -> RoadSurfaceType {
    match surface {
        SurfaceType::Asphalt => RoadSurfaceType::Asphalt,
        SurfaceType::Dirt => RoadSurfaceType::Dirt,
        SurfaceType::Gravel => RoadSurfaceType::Gravel,
        SurfaceType::Sand => RoadSurfaceType::Sand,
        SurfaceType::Cobblestone => RoadSurfaceType::Cobblestone,
    }
}

/// Núcleos de población de la caja, como círculos de radio según su tamaño.
pub fn stage_settlements(osm: &OsmData) -> Vec<Settlement> {
    osm.nodes
        .values()
        .filter_map(|node| {
            let place = node.tags.get("place")?.trim().to_ascii_lowercase();
            let radius_m = match place.as_str() {
                "city" => 2_500.0,
                "town" | "municipality" => 1_500.0,
                "village" => 700.0,
                "hamlet" => 400.0,
                _ => return None,
            };
            Some(Settlement {
                center: Point2::new(node.x, node.z),
                radius_m,
            })
        })
        .collect()
}

/// Busca los tramos sobre el OSM ya resuelto y el relieve de la caja.
pub(crate) fn candidates_for_osm(
    osm: &OsmData,
    proj: &LocalProjection,
    bbox: &BoundingBox,
    elevation: &dyn Fn(f64, f64) -> f64,
    query: &StageQuery,
) -> Result<Vec<StageCandidateResponse>, PipelineError> {
    let roads = stage_roads_in_bbox(osm, proj, bbox);
    if roads.is_empty() {
        return Err(PipelineError::Solver(SolverError::InvalidInput(
            "La caja no tiene ninguna vía conducible".into(),
        )));
    }
    let graph = RoadGraph::from_roads(&roads)?;
    let settlements = stage_settlements(osm);
    let found = find_stages(&graph, query, elevation, &settlements);
    Ok(found
        .iter()
        .map(|candidate| to_response(candidate, &graph, proj))
        .collect())
}

fn to_response(
    candidate: &StageCandidate,
    graph: &RoadGraph,
    proj: &LocalProjection,
) -> StageCandidateResponse {
    let mut road_names: Vec<String> = Vec::new();
    for &edge in &candidate.edge_indices {
        let Some(name) = graph.edges.get(edge).and_then(|edge| edge.name.as_deref()) else {
            continue;
        };
        let name = name.trim();
        if !name.is_empty() && road_names.last().map(String::as_str) != Some(name) {
            road_names.push(name.to_string());
        }
    }
    StageCandidateResponse {
        id: candidate.id,
        length_m: candidate.length_m,
        asphalt_pct: candidate.paved_fraction() * 100.0,
        dirt_pct: (1.0 - candidate.paved_fraction()) * 100.0,
        curves_per_km: candidate.curves_per_km,
        ascent_m: candidate.ascent_m,
        descent_m: candidate.descent_m,
        max_slope_pct: candidate.max_slope_pct,
        villages: candidate.village_crossings,
        mean_width_m: candidate.mean_width_m,
        score: candidate.score,
        waypoints: waypoints_along(&candidate.points, proj),
        polyline: candidate
            .points
            .iter()
            .map(|point| lat_lon(*point, proj))
            .collect(),
        road_names,
    }
}

/// Puntos editables de la ruta A-B: los dos extremos y hasta ocho intermedios, más juntos cuanto
/// más largo es el tramo para que el planificador no se escape por un atajo.
fn waypoints_along(points: &[Point2], proj: &LocalProjection) -> Vec<[f64; 2]> {
    let Some(&first) = points.first() else {
        return Vec::new();
    };
    let Some(&last) = points.last() else {
        return Vec::new();
    };
    let total: f64 = points.windows(2).map(|w| w[0].dist(w[1])).sum();
    let count = ((total / 1_200.0).round() as usize).clamp(4, 10);
    let mut out = vec![lat_lon(first, proj)];
    let mut walked = 0.0;
    let mut next = total / count as f64;
    for window in points.windows(2) {
        let segment = window[0].dist(window[1]);
        if segment <= 1e-9 {
            continue;
        }
        while next < walked + segment {
            let t = ((next - walked) / segment).clamp(0.0, 1.0);
            let point = Point2::new(
                window[0].x + (window[1].x - window[0].x) * t,
                window[0].z + (window[1].z - window[0].z) * t,
            );
            out.push(lat_lon(point, proj));
            next += total / count as f64;
        }
        walked += segment;
    }
    let end = lat_lon(last, proj);
    if out.last() != Some(&end) {
        out.push(end);
    }
    out
}

fn lat_lon(point: Point2, proj: &LocalProjection) -> [f64; 2] {
    let (lat, lon) = proj.unproject(point.x, point.z);
    [lat, lon]
}

/// Caja de la petición como [`BoundingBox`] validada.
pub(crate) fn request_bbox(request: &StageSearchRequest) -> Result<BoundingBox, PipelineError> {
    BoundingBox::new(
        request.bbox[0].min(request.bbox[2]),
        request.bbox[1].min(request.bbox[3]),
        request.bbox[0].max(request.bbox[2]),
        request.bbox[1].max(request.bbox[3]),
    )
    .map_err(PipelineError::Geo)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[test]
    fn candidates_stay_strictly_inside_requested_bbox() {
        let bbox = BoundingBox::new(40.15, -5.55, 40.19, -5.49).unwrap();
        let (clat, clon) = bbox.center();
        let proj = LocalProjection::new(clat, clon).unwrap();

        let coords_latlon = [
            (40.17, -5.59), // outside west
            (40.17, -5.54), // inside
            (40.17, -5.52), // inside
            (40.17, -5.50), // inside
            (40.17, -5.45), // outside east
        ];
        let coords: Vec<[f64; 2]> = coords_latlon
            .iter()
            .map(|&(lat, lon)| proj.project(lat, lon))
            .collect();
        let node_ids: Vec<i64> = (1..=coords.len() as i64).collect();
        let way = RoadWay {
            id: 100,
            name: Some("Carretera de prueba".into()),
            highway: GeoHighwayKind::Secondary,
            surface_type: SurfaceType::Asphalt,
            lanes: Some(2),
            width_m: Some(6.5),
            maxspeed_kmh: None,
            oneway: false,
            bridge: false,
            bridge_structure: BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids,
            coords,
            tags: HashMap::new(),
        };
        let mut osm = OsmData::empty(clat, clon);
        osm.ways.push(way);

        let query = StageQuery {
            length: Some(LengthPreference::ApproxKm(3.0)),
            ..StageQuery::default()
        };
        let candidates = candidates_for_osm(&osm, &proj, &bbox, &|_, _| 0.0, &query).unwrap();
        assert!(!candidates.is_empty(), "expected a stage inside bbox");
        for candidate in &candidates {
            for &[lat, lon] in candidate.polyline.iter().chain(candidate.waypoints.iter()) {
                assert!(
                    bbox.contains(lat, lon),
                    "candidate point ({lat}, {lon}) fell outside bbox {bbox:?}"
                );
            }
        }
    }

    #[test]
    fn track_without_surface_tag_is_classified_as_dirt() {
        let mut tags = HashMap::new();
        tags.insert("tracktype".to_string(), "grade3".to_string());
        let way = RoadWay {
            id: 200,
            name: None,
            highway: GeoHighwayKind::Track,
            surface_type: SurfaceType::Asphalt,
            lanes: None,
            width_m: None,
            maxspeed_kmh: None,
            oneway: false,
            bridge: false,
            bridge_structure: BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: vec![1, 2],
            coords: vec![[0.0, 0.0], [100.0, 0.0]],
            tags,
        };
        let mut osm = OsmData::empty(40.17, -5.52);
        osm.ways.push(way);
        let roads = stage_roads(&osm);
        assert_eq!(roads.len(), 1);
        assert_eq!(roads[0].surface, RoadSurfaceType::Dirt);
    }
}
