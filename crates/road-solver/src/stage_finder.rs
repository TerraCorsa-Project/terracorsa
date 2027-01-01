// SPDX-License-Identifier: AGPL-3.0-or-later

//! Buscador de tramos de rally dentro de una caja.
//!
//! Recibe el grafo de vías conducibles ya construido (con el firme de cada arista), un muestreador
//! de relieve y los pueblos de la zona, y devuelve los mejores tramos punto a punto que cumplen
//! los filtros, variados entre sí. No toca la red ni el sistema de ficheros: todo lo que necesita
//! llega por argumentos, así que la misma caja y los mismos filtros dan siempre el mismo resultado.

use std::collections::HashSet;

use crate::graph::{EdgeRef, RoadEdge, RoadGraph};
use crate::types::{Point2, RoadSurfaceType};

/// Cuánto se permite desviar una longitud pedida «aproximada»: unos 8 km son de 5,6 a 10,4 km.
const LENGTH_TOLERANCE: f64 = 0.30;
/// Ventana de longitudes cuando no se pide ninguna: ni un tramo de aparcamiento ni una etapa infinita.
const VARIETY_MIN_LENGTH_M: f64 = 2_500.0;
const VARIETY_MAX_LENGTH_M: f64 = 20_000.0;
/// Longitudes que se prueban sin filtros, para que haya un tramo corto, uno medio y uno largo.
const VARIETY_MILESTONES_M: [f64; 5] = [3_000.0, 5_000.0, 8_000.0, 12_000.0, 16_000.0];
/// Un recorte de arista más corto que esto no da un tramo: el candidato acabaría en el cruce.
const MIN_TAIL_M: f64 = 40.0;
/// Pasos por paseo y semillas: acotan el trabajo en una caja grande.
const MAX_WALK_STEPS: usize = 150;
const MAX_SEEDS: usize = 200;
const WALKS_PER_SEED: usize = 2;
/// Tope de aristas exploradas y de candidatos guardados en toda la búsqueda.
const MAX_EXPANDED_EDGES: usize = 400_000;
const MAX_DRAFTS: usize = 600;
/// Paso del muestreo del trazado para relieve y travesías.
const PROFILE_STEP_M: f64 = 20.0;

/// Firme que pide el usuario.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfacePreference {
    /// Todo asfalto (o adoquín, que también se conduce).
    Asphalt,
    /// Todo sin asfaltar: tierra, grava o arena.
    Dirt,
    /// Asfalto y tierra, sin que domine ninguno.
    Mixed,
}

/// Longitud pedida: aproximada («unos 8 km») o un rango explícito.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LengthPreference {
    ApproxKm(f64),
    RangeKm(f64, f64),
}

/// Curvas pedidas, en curvas por kilómetro (una curva son 30° acumulados de giro).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CornerPreference {
    Fast,
    Medium,
    Twisty,
}

/// Desnivel pedido, en metros de subida acumulada por kilómetro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReliefPreference {
    Flat,
    Medium,
    Mountain,
}

/// Qué hacer con los pueblos que atraviesa el tramo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VillagePreference {
    Avoid,
    Allow,
}

/// Filtros del buscador. Todos son opcionales: sin ninguno se propone variedad.
#[derive(Debug, Clone, PartialEq)]
pub struct StageQuery {
    pub surface: Option<SurfacePreference>,
    pub length: Option<LengthPreference>,
    pub corners: Option<CornerPreference>,
    pub relief: Option<ReliefPreference>,
    pub villages: Option<VillagePreference>,
    pub max_results: usize,
}

impl Default for StageQuery {
    fn default() -> Self {
        Self {
            surface: None,
            length: None,
            corners: None,
            relief: None,
            villages: None,
            max_results: 5,
        }
    }
}

impl StageQuery {
    /// Sin ningún filtro: el buscador propone variedad.
    pub fn is_unfiltered(&self) -> bool {
        self.surface.is_none()
            && self.length.is_none()
            && self.corners.is_none()
            && self.relief.is_none()
            && self.villages.is_none()
    }

    /// Ventana de longitudes que cumplen el filtro, en metros.
    pub fn length_window_m(&self) -> (f64, f64) {
        match self.length {
            Some(LengthPreference::ApproxKm(km)) => {
                let target = km.max(0.1) * 1000.0;
                (target * (1.0 - LENGTH_TOLERANCE), target * (1.0 + LENGTH_TOLERANCE))
            }
            Some(LengthPreference::RangeKm(a, b)) => {
                let lo = a.min(b).max(0.1) * 1000.0;
                let hi = a.max(b).max(0.1) * 1000.0;
                (lo, hi)
            }
            None => (VARIETY_MIN_LENGTH_M, VARIETY_MAX_LENGTH_M),
        }
    }
}

/// Pueblo o núcleo de la caja: un círculo que el tramo atraviesa o no.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settlement {
    pub center: Point2,
    pub radius_m: f64,
}

/// Ficha de un tramo candidato.
#[derive(Debug, Clone, PartialEq)]
pub struct StageCandidate {
    /// Identificador estable dentro de una búsqueda; 1 es el primero propuesto.
    pub id: usize,
    /// Trazado completo, sobre las vías del grafo.
    pub points: Vec<Point2>,
    /// Aristas que recorre, en orden, para medir cuánto comparte con otro candidato.
    pub edge_indices: Vec<usize>,
    /// Metros recorridos de cada arista de [`Self::edge_indices`] (un recorte final es parcial).
    pub edge_lengths_m: Vec<f64>,
    pub length_m: f64,
    pub paved_m: f64,
    pub unpaved_m: f64,
    /// Curvas por kilómetro: cada 30° acumulados de giro cuentan como una curva.
    pub curves_per_km: f64,
    /// Metros de subida y de bajada acumulados, del relieve.
    pub ascent_m: f64,
    pub descent_m: f64,
    /// Pendiente máxima entre dos muestras del relieve, en tanto por ciento.
    pub max_slope_pct: f64,
    /// Número de núcleos de población distintos que atraviesa.
    pub village_crossings: usize,
    /// Ancho medio de la vía, ponderado por longitud.
    pub mean_width_m: f64,
    pub score: f64,
    /// Nodo del grafo donde empieza, para desempatar de forma estable.
    pub start_node: u64,
}

impl StageCandidate {
    /// Fracción de recorrido sobre asfalto o adoquín.
    pub fn paved_fraction(&self) -> f64 {
        if self.length_m <= 0.0 {
            0.0
        } else {
            (self.paved_m / self.length_m).clamp(0.0, 1.0)
        }
    }

    /// Metros de subida por kilómetro.
    pub fn ascent_per_km(&self) -> f64 {
        self.ascent_m / (self.length_m / 1000.0).max(0.1)
    }

    /// Metros de vía que comparte con otro candidato, sin mirar el sentido de la marcha.
    pub fn shared_length_m(&self, other: &StageCandidate) -> f64 {
        let mut shared = 0.0;
        for (&edge, &len) in self.edge_indices.iter().zip(self.edge_lengths_m.iter()) {
            if let Some(pos) = other.edge_indices.iter().position(|&e| e == edge) {
                shared += len.min(other.edge_lengths_m[pos]);
            }
        }
        shared
    }
}

/// Busca tramos dentro de `graph` que cumplan `query`.
///
/// `elevation` devuelve la cota del terreno en coordenadas locales `(x, z)`; `settlements` son los
/// núcleos de población que cuentan como travesía. El resultado va del mejor al peor, ya sin dos
/// tramos que compartan más del 30 % de su recorrido ni con fichas casi idénticas.
pub fn find_stages(
    graph: &RoadGraph,
    query: &StageQuery,
    elevation: &dyn Fn(f64, f64) -> f64,
    settlements: &[Settlement],
) -> Vec<StageCandidate> {
    let window = query.length_window_m();
    let milestones = milestones_for(query, window);
    let flavors = flavors_for(query);

    let mut seeds: Vec<u64> = graph
        .adjacency
        .iter()
        .filter(|(_, edges)| edges.iter().any(|er| graph.edges[er.edge_idx].kind.is_drivable()))
        .filter(|(_, edges)| edges.len() != 2)
        .map(|(&node, _)| node)
        .collect();
    if seeds.is_empty() {
        seeds = graph
            .adjacency
            .iter()
            .filter(|(_, edges)| edges.iter().any(|er| graph.edges[er.edge_idx].kind.is_drivable()))
            .map(|(&node, _)| node)
            .collect();
    }
    seeds.sort_by_key(|&node| (stable_hash(node), node));
    seeds.truncate(MAX_SEEDS);

    let mut search = WalkSearch {
        graph,
        window,
        milestones: &milestones,
        drafts: Vec::new(),
        seen: HashSet::new(),
    };
    let per_flavor_drafts = (MAX_DRAFTS / flavors.len().max(1)).max(20);
    let per_flavor_budget = (MAX_EXPANDED_EDGES / flavors.len().max(1)).max(10_000);
    for flavor in flavors {
        // Cada firme tiene su parte del trabajo: el asfalto no puede acaparar la búsqueda y
        // dejar sin candidatos al camino de tierra.
        let draft_limit = search.drafts.len() + per_flavor_drafts;
        let mut budget = per_flavor_budget;
        for &seed in &seeds {
            for walk_index in 0..WALKS_PER_SEED {
                search.walk(seed, flavor, walk_index, &mut budget, draft_limit);
                if budget == 0 || search.drafts.len() >= draft_limit {
                    break;
                }
            }
            if budget == 0 || search.drafts.len() >= draft_limit {
                break;
            }
        }
    }
    let drafts = search.drafts;

    let mut candidates: Vec<StageCandidate> = drafts
        .iter()
        .filter_map(|draft| build_candidate(graph, draft, elevation, settlements))
        .collect();
    for candidate in &mut candidates {
        candidate.score = score(candidate, query);
    }
    candidates.sort_by(|a, b| {
        b.score
            .total_cmp(&a.score)
            .then(a.length_m.total_cmp(&b.length_m))
            .then(a.start_node.cmp(&b.start_node))
            .then_with(|| compare_points(&a.points, &b.points))
    });

    let max_results = query.max_results.clamp(1, 8);
    let chosen = select_varied(&candidates, query, max_results);
    chosen
        .into_iter()
        .enumerate()
        .map(|(index, candidate_index)| {
            let mut candidate = candidates[candidate_index].clone();
            candidate.id = index + 1;
            candidate
        })
        .collect()
}

/// Longitudes, en metros, que se prueban en cada paseo.
fn milestones_for(query: &StageQuery, (lo, hi): (f64, f64)) -> Vec<f64> {
    let mut milestones: Vec<f64> = match query.length {
        Some(LengthPreference::ApproxKm(km)) => vec![km.max(0.1) * 1000.0],
        Some(LengthPreference::RangeKm(a, b)) => vec![(a + b) * 500.0],
        None => VARIETY_MILESTONES_M.to_vec(),
    };
    milestones.retain(|m| *m >= lo && *m <= hi);
    if milestones.is_empty() {
        milestones.push((lo + hi) * 0.5);
    }
    milestones
}

/// Filtros de firme con los que se generan los paseos.
fn flavors_for(query: &StageQuery) -> Vec<Flavor> {
    match query.surface {
        Some(SurfacePreference::Asphalt) => vec![Flavor::Paved],
        Some(SurfacePreference::Dirt) => vec![Flavor::Dirt],
        Some(SurfacePreference::Mixed) => vec![Flavor::Any],
        None => vec![Flavor::Paved, Flavor::Dirt, Flavor::Any],
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Flavor {
    Paved,
    Dirt,
    Any,
}

#[derive(Debug, Clone)]
struct WalkStep {
    edge_idx: usize,
    length_m: f64,
}

#[derive(Debug, Clone)]
struct Draft {
    steps: Vec<WalkStep>,
    points: Vec<Point2>,
    start_node: u64,
}

struct WalkSearch<'a> {
    graph: &'a RoadGraph,
    window: (f64, f64),
    milestones: &'a [f64],
    drafts: Vec<Draft>,
    seen: HashSet<(Vec<(usize, i64)>, i64)>,
}

impl WalkSearch<'_> {
    /// Paseo guiado desde una semilla: sigue la vía más recta en cada cruce, salvo en el paseo
    /// «divergente», que toma la segunda opción para no quedarse siempre en la carretera principal.
    fn walk(
        &mut self,
        seed: u64,
        flavor: Flavor,
        walk_index: usize,
        budget: &mut usize,
        draft_limit: usize,
    ) {
        let Some(seed_node) = self.graph.nodes.get(&seed) else {
            return;
        };
        let mut node = seed;
        let mut used_edges: HashSet<usize> = HashSet::new();
        let mut used_nodes: HashSet<u64> = HashSet::new();
        used_nodes.insert(seed);
        let mut steps: Vec<WalkStep> = Vec::new();
        let mut points: Vec<Point2> = vec![seed_node.pos];
        let mut walked = 0.0;
        let mut heading: Option<Point2> = None;
        let mut next_milestone = 0usize;

        for depth in 0..MAX_WALK_STEPS {
            if *budget == 0 || self.drafts.len() >= draft_limit {
                return;
            }
            let options: Vec<EdgeRef> = self
                .graph
                .adjacency
                .get(&node)
                .map(|edges| {
                    edges
                        .iter()
                        .copied()
                        .filter(|er| {
                            let edge = &self.graph.edges[er.edge_idx];
                            !used_edges.contains(&er.edge_idx)
                                && !used_nodes.contains(&er.to_node)
                                && edge.kind.is_drivable()
                                && flavor_allows(edge, flavor)
                        })
                        .collect()
                })
                .unwrap_or_default();
            if options.is_empty() {
                break;
            }

            let mut ranked: Vec<(f64, u64, EdgeRef)> = options
                .iter()
                .map(|er| {
                    let entry = entry_heading(&self.graph.edges[er.edge_idx], er.forward);
                    let alignment = heading.map_or(0.0, |dir| dir.dot(entry));
                    (
                        alignment,
                        stable_hash(
                            seed ^ (er.edge_idx as u64) << 17
                                ^ (er.forward as u64) << 33
                                ^ (depth as u64) << 7,
                        ),
                        *er,
                    )
                })
                .collect();
            ranked.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
            let pick = if walk_index > 0 && ranked.len() > 1 { 1 } else { 0 };
            let er = ranked[pick].2;

            let edge = &self.graph.edges[er.edge_idx];
            let directed = edge.directed_points(er.forward);
            *budget = budget.saturating_sub(1);

            // Un candidato puede terminar dentro de la arista, justo en la longitud pedida.
            while next_milestone < self.milestones.len()
                && self.milestones[next_milestone] <= walked + edge.length_m + 1e-9
            {
                let want = self.milestones[next_milestone] - walked;
                if want > MIN_TAIL_M && want < edge.length_m - MIN_TAIL_M {
                    if let Some(cut) = trim_points(&directed, want) {
                        let mut cut_steps = steps.clone();
                        cut_steps.push(WalkStep {
                            edge_idx: er.edge_idx,
                            length_m: want,
                        });
                        let mut cut_points = points.clone();
                        cut_points.extend(cut.iter().skip(1).copied());
                        self.record(cut_steps, cut_points, walked + want, seed);
                    }
                }
                next_milestone += 1;
            }

            points.extend(directed.iter().skip(1).copied());
            steps.push(WalkStep {
                edge_idx: er.edge_idx,
                length_m: edge.length_m,
            });
            walked += edge.length_m;
            used_edges.insert(er.edge_idx);
            used_nodes.insert(er.to_node);
            heading = directed
                .iter()
                .rev()
                .zip(directed.iter().rev().skip(1))
                .find(|(to, from)| to.dist(**from) > 1e-6)
                .map(|(to, from)| (*to - *from).normalized());
            node = er.to_node;

            if walked >= self.window.0 && walked <= self.window.1 {
                self.record(steps.clone(), points.clone(), walked, seed);
            }
            if walked > self.window.1 {
                break;
            }
        }
    }

    fn record(
        &mut self,
        steps: Vec<WalkStep>,
        points: Vec<Point2>,
        length_m: f64,
        start_node: u64,
    ) {
        if self.drafts.len() >= MAX_DRAFTS
            || points.len() < 2
            || length_m < self.window.0
            || length_m > self.window.1
        {
            return;
        }
        let mut key: Vec<(usize, i64)> = steps
            .iter()
            .map(|step| (step.edge_idx, (step.length_m * 10.0).round() as i64))
            .collect();
        key.sort_unstable();
        let signature = (key, (length_m * 10.0).round() as i64);
        if self.seen.insert(signature) {
            self.drafts.push(Draft {
                steps,
                points,
                start_node,
            });
        }
    }
}

fn flavor_allows(edge: &RoadEdge, flavor: Flavor) -> bool {
    match flavor {
        Flavor::Any => true,
        Flavor::Paved => is_paved(edge),
        Flavor::Dirt => !is_paved(edge),
    }
}

fn is_paved(edge: &RoadEdge) -> bool {
    matches!(
        edge.surface,
        RoadSurfaceType::Asphalt | RoadSurfaceType::Cobblestone
    )
}

/// Puntos de la arista hasta `want` metros de su inicio, con el corte interpolado.
fn trim_points(points: &[Point2], want: f64) -> Option<Vec<Point2>> {
    if points.len() < 2 || want <= 0.0 {
        return None;
    }
    let mut out = vec![points[0]];
    let mut walked = 0.0;
    for window in points.windows(2) {
        let (from, to) = (window[0], window[1]);
        let segment = to.dist(from);
        if segment <= 1e-9 {
            continue;
        }
        if walked + segment >= want {
            let t = ((want - walked) / segment).clamp(0.0, 1.0);
            let cut = Point2::new(from.x + (to.x - from.x) * t, from.z + (to.z - from.z) * t);
            if cut.dist(*out.last()?) > 1e-6 {
                out.push(cut);
            }
            return (out.len() >= 2).then_some(out);
        }
        out.push(to);
        walked += segment;
    }
    None
}

/// Dirección con la que se entra en la arista en el sentido `forward`.
fn entry_heading(edge: &RoadEdge, forward: bool) -> Point2 {
    let points: Vec<Point2> = if forward {
        edge.points.clone()
    } else {
        edge.points.iter().rev().copied().collect()
    };
    points
        .windows(2)
        .find(|w| w[1].dist(w[0]) > 1e-6)
        .map_or(Point2::new(1.0, 0.0), |w| (w[1] - w[0]).normalized())
}

fn build_candidate(
    graph: &RoadGraph,
    draft: &Draft,
    elevation: &dyn Fn(f64, f64) -> f64,
    settlements: &[Settlement],
) -> Option<StageCandidate> {
    if draft.steps.is_empty() {
        return None;
    }
    let mut length_m = 0.0;
    let mut paved_m = 0.0;
    let mut width_sum = 0.0;
    let mut edge_indices = Vec::with_capacity(draft.steps.len());
    let mut edge_lengths_m = Vec::with_capacity(draft.steps.len());
    for step in &draft.steps {
        let edge = graph.edges.get(step.edge_idx)?;
        length_m += step.length_m;
        if is_paved(edge) {
            paved_m += step.length_m;
        }
        width_sum += f64::from(edge.width_m) * step.length_m;
        edge_indices.push(step.edge_idx);
        edge_lengths_m.push(step.length_m);
    }
    if length_m <= 0.0 {
        return None;
    }
    let samples = sample_along(&draft.points, PROFILE_STEP_M);
    let (ascent_m, descent_m, max_slope_pct) = relief_of(&samples, elevation);
    let village_crossings = settlements
        .iter()
        .filter(|settlement| {
            samples
                .iter()
                .any(|(point, _)| point.dist(settlement.center) <= settlement.radius_m)
        })
        .count();

    Some(StageCandidate {
        id: 0,
        points: draft.points.clone(),
        edge_indices,
        edge_lengths_m,
        length_m,
        paved_m,
        unpaved_m: length_m - paved_m,
        curves_per_km: curves_per_km(&draft.points, length_m),
        ascent_m,
        descent_m,
        max_slope_pct,
        village_crossings,
        mean_width_m: width_sum / length_m,
        score: 0.0,
        start_node: draft.start_node,
    })
}

/// Puntos del trazado cada `step_m` metros, con su distancia desde el inicio.
fn sample_along(points: &[Point2], step_m: f64) -> Vec<(Point2, f64)> {
    let mut out = Vec::new();
    let Some(&first) = points.first() else {
        return out;
    };
    out.push((first, 0.0));
    let mut walked = 0.0;
    let mut next = step_m;
    for window in points.windows(2) {
        let (from, to) = (window[0], window[1]);
        let segment = to.dist(from);
        if segment <= 1e-9 {
            continue;
        }
        while next <= walked + segment {
            let t = ((next - walked) / segment).clamp(0.0, 1.0);
            out.push((
                Point2::new(from.x + (to.x - from.x) * t, from.z + (to.z - from.z) * t),
                next,
            ));
            next += step_m;
        }
        walked += segment;
    }
    if let Some(&last) = points.last() {
        if out.last().is_none_or(|(_, d)| walked - d > 1e-6) {
            out.push((last, walked));
        }
    }
    out
}

/// Subida, bajada y pendiente máxima del trazado sobre el relieve.
fn relief_of(
    samples: &[(Point2, f64)],
    elevation: &dyn Fn(f64, f64) -> f64,
) -> (f64, f64, f64) {
    let mut ascent = 0.0;
    let mut descent = 0.0;
    let mut max_slope: f64 = 0.0;
    let mut previous: Option<(f64, f64)> = None;
    for (point, distance) in samples {
        let height = elevation(point.x, point.z);
        if !height.is_finite() {
            continue;
        }
        if let Some((prev_height, prev_distance)) = previous {
            let run = distance - prev_distance;
            if run > 1.0 {
                let rise = height - prev_height;
                if rise > 0.0 {
                    ascent += rise;
                } else {
                    descent -= rise;
                }
                max_slope = max_slope.max((rise.abs() / run * 100.0).min(60.0));
            }
        }
        previous = Some((height, *distance));
    }
    (ascent, descent, max_slope)
}

/// Curvas por kilómetro: cada 30° acumulados de giro cuentan como una curva.
fn curves_per_km(points: &[Point2], length_m: f64) -> f64 {
    if length_m <= 1.0 {
        return 0.0;
    }
    let mut total_deg = 0.0;
    let mut heading: Option<Point2> = None;
    for window in points.windows(2) {
        let (from, to) = (window[0], window[1]);
        let segment = to.dist(from);
        if segment < 2.0 {
            continue;
        }
        let dir = (to - from).normalized();
        if let Some(prev) = heading {
            total_deg += prev.dot(dir).clamp(-1.0, 1.0).acos().to_degrees();
        }
        heading = Some(dir);
    }
    total_deg / 30.0 / (length_m / 1000.0)
}

fn score(candidate: &StageCandidate, query: &StageQuery) -> f64 {
    let mut score = 100.0;
    if let Some(preference) = query.surface {
        let paved = candidate.paved_fraction();
        let penalty = match preference {
            SurfacePreference::Asphalt => 1.0 - paved,
            SurfacePreference::Dirt => paved,
            SurfacePreference::Mixed => ((paved - 0.5).abs() / 0.5).clamp(0.0, 1.0),
        };
        score -= 60.0 * penalty;
    }
    if let Some(length) = query.length {
        let target = match length {
            LengthPreference::ApproxKm(km) => km.max(0.1) * 1000.0,
            LengthPreference::RangeKm(a, b) => (a + b) * 500.0,
        };
        score -= 25.0 * ((candidate.length_m - target).abs() / target).min(0.35) / 0.35;
    }
    if let Some(corners) = query.corners {
        let target = match corners {
            CornerPreference::Fast => 3.0,
            CornerPreference::Medium => 8.0,
            CornerPreference::Twisty => 15.0,
        };
        score -= 30.0 * ((candidate.curves_per_km - target).abs() / target).min(1.5);
    }
    if let Some(relief) = query.relief {
        let target = match relief {
            ReliefPreference::Flat => 5.0,
            ReliefPreference::Medium => 20.0,
            ReliefPreference::Mountain => 40.0,
        };
        score -= 30.0 * ((candidate.ascent_per_km() - target).abs() / target).min(1.5);
    }
    match query.villages {
        Some(VillagePreference::Avoid) => score -= 12.0 * candidate.village_crossings as f64,
        Some(VillagePreference::Allow) => {
            score += 2.0 * candidate.village_crossings.min(5) as f64
        }
        None => {}
    }
    score
}

/// Elige los mejores sin repetir tramo: ni más del 30 % de vía compartida, ni fichas casi iguales.
/// Sin filtros, además, prima cubrir firme y longitudes distintas.
fn select_varied(
    candidates: &[StageCandidate],
    query: &StageQuery,
    max_results: usize,
) -> Vec<usize> {
    let mut chosen: Vec<usize> = Vec::new();
    let variety = query.is_unfiltered();
    while chosen.len() < max_results {
        let mut best: Option<(f64, usize)> = None;
        for (index, candidate) in candidates.iter().enumerate() {
            if chosen.contains(&index) {
                continue;
            }
            if chosen
                .iter()
                .any(|&other| too_similar(candidate, &candidates[other]))
            {
                continue;
            }
            let novelty = if variety {
                novelty_bonus(candidate, &chosen, candidates)
            } else {
                0.0
            };
            let key = candidate.score + novelty;
            let better = match best {
                None => true,
                Some((best_key, best_index)) => {
                    key > best_key + 1e-9
                        || ((key - best_key).abs() <= 1e-9
                            && compare_stage(candidate, &candidates[best_index]).is_lt())
                }
            };
            if better {
                best = Some((key, index));
            }
        }
        let Some((_, index)) = best else {
            break;
        };
        chosen.push(index);
    }
    chosen
}

fn too_similar(a: &StageCandidate, b: &StageCandidate) -> bool {
    let shared = a.shared_length_m(b);
    if shared / a.length_m.max(1.0) > 0.30 || shared / b.length_m.max(1.0) > 0.30 {
        return true;
    }
    let same_surface = (a.paved_fraction() - b.paved_fraction()).abs() < 0.15;
    let curves = a.curves_per_km.max(b.curves_per_km).max(1.0);
    let same_curves = (a.curves_per_km - b.curves_per_km).abs() <= 0.30 * curves;
    let relief = a.ascent_per_km().max(b.ascent_per_km()).max(1.0);
    let same_relief = (a.ascent_per_km() - b.ascent_per_km()).abs() <= 0.35 * relief;
    let same_length = (a.length_m - b.length_m).abs() <= 0.20 * a.length_m.max(b.length_m);
    same_surface && same_curves && same_relief && same_length
}

/// Puntos extra por cubrir un firme y una franja de longitud que todavía no estén en la selección.
fn novelty_bonus(
    candidate: &StageCandidate,
    chosen: &[usize],
    candidates: &[StageCandidate],
) -> f64 {
    let mut bonus = 0.0;
    let class = surface_class(candidate);
    if !chosen
        .iter()
        .any(|&index| surface_class(&candidates[index]) == class)
    {
        bonus += 40.0;
    }
    let band = length_band(candidate.length_m);
    if !chosen
        .iter()
        .any(|&index| length_band(candidates[index].length_m) == band)
    {
        bonus += 15.0;
    }
    bonus
}

fn surface_class(candidate: &StageCandidate) -> u8 {
    let paved = candidate.paved_fraction();
    if paved >= 0.70 {
        0
    } else if paved <= 0.30 {
        1
    } else {
        2
    }
}

fn length_band(length_m: f64) -> u8 {
    if length_m < 6_000.0 {
        0
    } else if length_m <= 12_000.0 {
        1
    } else {
        2
    }
}

fn compare_stage(a: &StageCandidate, b: &StageCandidate) -> std::cmp::Ordering {
    a.length_m
        .total_cmp(&b.length_m)
        .then(a.start_node.cmp(&b.start_node))
        .then_with(|| compare_points(&a.points, &b.points))
}

fn compare_points(a: &[Point2], b: &[Point2]) -> std::cmp::Ordering {
    for (left, right) in a.iter().zip(b.iter()) {
        let ordering = left
            .x
            .total_cmp(&right.x)
            .then(left.z.total_cmp(&right.z));
        if ordering.is_ne() {
            return ordering;
        }
    }
    a.len().cmp(&b.len())
}

/// Hash estable de 64 bits (SplitMix64): el mismo número da siempre el mismo orden.
fn stable_hash(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9E37_79B9_7F4A_7C15);
    value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    value ^ (value >> 31)
}
