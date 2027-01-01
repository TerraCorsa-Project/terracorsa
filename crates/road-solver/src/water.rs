// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cauces y láminas de agua.
//!
//! El terreno se hunde por el eje de cada río (o dentro de cada polígono de agua) y encima se
//! tiende una malla plana: la lámina. La cota de la lámina sale del propio terreno, bajando
//! siempre aguas abajo, así que el agua no puede quedar colgada por encima de la orilla ni
//! subir en el sentido de la corriente.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::graph::RoadGraph;
use crate::mesh_gen::{MeshData, Vertex};
use crate::surface::output::{BorderSide, CoreSeam};
use crate::types::{
    segment_crossing_2d, LakeInput, MeshMaterial, Point2, SurfaceKind, TerrainSampler, WaterInput,
    WaterwayKind, IRRIGATION_CANAL_MAX_WIDTH_M,
};

/// Longitud de la obra de drenaje a cada lado del eje de la vía, en metros.
///
/// Una calzada de 7 m con sus arcenes y el pie del terraplén ocupa unos 20 m; 12 m a cada lado
/// cubre la obra completa sin dejar el cauce cortado justo al borde del firme.
pub const CULVERT_HALF_SPAN_M: f64 = 12.0;

/// Un cauce que pasa por debajo de una vía sin puente: cruza por un caño.
///
/// La rasante no puede bajar al cauce en ese punto (la carretera va sobre el terraplén) y el
/// agua no se dibuja sobre la calzada: queda cortada a la entrada y a la salida de la obra.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Culvert {
    /// Punto donde el eje del cauce corta el de la vía.
    pub pos: Point2,
    /// Radio de la obra a cada lado del cruce, en metros.
    pub half_span_m: f64,
}

impl Culvert {
    /// Si `p` cae dentro de la obra de drenaje.
    pub fn contains(&self, p: Point2) -> bool {
        self.pos.dist(p) <= self.half_span_m
    }
}

/// Si alguno de los extremos o el punto medio del tramo cae dentro de un caño: la lámina y la
/// banda fina paran antes del terraplén sin excavar para no trepar por él.
fn segment_in_culvert(culverts: &[Culvert], a: Point2, b: Point2) -> bool {
    let mid = a.lerp(b, 0.5);
    culverts
        .iter()
        .any(|c| c.contains(a) || c.contains(mid) || c.contains(b))
}

/// Cruces de un cauce con una vía sin `bridge=yes`: en OSM eso es un caño, no un puente.
///
/// Cuenta también el cauce que se mete dentro del ancho de la calzada sin llegar a cortarla (una
/// cuneta o un regato dibujado sobre el mismo eje): el agua no puede quedar sobre el asfalto.
pub fn culvert_crossings(water: &WaterInput, graph: &RoadGraph) -> Vec<Culvert> {
    let mut out: Vec<Culvert> = Vec::new();
    for waterway in &water.waterways {
        let width = waterway
            .width_m
            .filter(|w| w.is_finite() && *w > 0.0)
            .unwrap_or_else(|| waterway.kind.default_width_m())
            .clamp(MIN_WIDTH_M, MAX_WIDTH_M);
        let half_span = (width * 0.5).max(1.0) + CULVERT_HALF_SPAN_M;
        let mut push = |pos: Point2| {
            let duplicate = out
                .iter()
                .any(|c: &Culvert| c.pos.dist(pos) < CULVERT_HALF_SPAN_M);
            if !duplicate {
                out.push(Culvert { pos, half_span_m: half_span });
            }
        };
        for edge in &graph.edges {
            if !edge.kind.is_drivable() || edge.bridge || edge.layer > 0 || edge.points.len() < 2 {
                continue;
            }
            for w in waterway.points.windows(2) {
                for road in edge.points.windows(2) {
                    if let Some((_, _, pos)) = segment_crossing_2d(road[0], road[1], w[0], w[1]) {
                        push(pos);
                    }
                }
            }
            // Cauce cuyo eje se mete en la calzada (un regato dibujado sobre el mismo eje, una
            // cuneta que la atraviesa): el agua no puede quedar sobre el asfalto. Que el cauce
            // pase *al lado* de la calzada no es un caño: en un pueblo el río va pegado a la
            // calle y cortarlo en trozos dejaría el cauce sin excavar y la lámina a jirones.
            let carriageway_half = edge.width_m as f64 * 0.5;
            for station in densify(&waterway.points, STATION_STEP_M) {
                for road in edge.points.windows(2) {
                    let (d, t) = point_segment_distance(station.x, station.z, road[0], road[1]);
                    if d <= carriageway_half {
                        push(road[0].lerp(road[1], t));
                        break;
                    }
                }
            }
        }
    }
    out
}

/// Separación máxima entre estaciones al tender la lámina, en metros.
const STATION_STEP_M: f64 = 5.0;

/// Resguardo entre la orilla y la lámina, en metros.
const FREEBOARD_M: f64 = 0.30;

/// A street whose edge is this close to the water runs along its bank, in meters.
const STREET_ALONGSIDE_M: f64 = 1.5;

/// How far the water of each kind of channel sits below the top of its banks, in meters.
fn bank_drop_m(kind: WaterwayKind) -> f64 {
    match kind {
        WaterwayKind::River => 1.3,
        WaterwayKind::Canal => 0.8,
        WaterwayKind::Stream => 0.6,
        WaterwayKind::Drain | WaterwayKind::Ditch | WaterwayKind::Other => FREEBOARD_M,
    }
}

/// Resguardo entre la lámina y el firme de una calzada que pasa a su lado, en metros.
///
/// Un cauce junto a una calle en desmonte sale del MDT por encima del firme: la lámina se veía
/// cuatro decímetros sobre el asfalto. El agua tiene que quedar por debajo de la calzada que la
/// bordea.
pub const ROAD_CLEARANCE_M: f64 = 0.30;

/// Distancia a la orilla a la que se mide el terreno que manda sobre la lámina, en metros.
///
/// No se mide justo en el borde mojado: ahí el terreno ya lo ha bajado la propia excavación del
/// cauce, y la lámina se clavaría en su lecho. Se mide en dos puntos porque en una llanura el
/// MDT hace un lomo sobre el cauce y el terreno cae justo pasado el primero: con un solo punto
/// pegado al borde, la lámina quedaba 0,1-0,2 m por encima del terreno de fuera de la orilla.
const BANK_SAMPLES_M: [f64; 2] = [0.50, 1.50];

/// Margen de la banda de terreno que se genera fina junto al cauce, en metros.
const BAND_MARGIN_M: f64 = 1.0;

/// Ancho del talud seco que enlaza el borde del agua con el terreno natural, en metros.
const BANK_RUN_M: f64 = 3.0;

/// Pendiente del talud sumergido: metros horizontales por cada metro de calado.
const WET_SLOPE: f64 = 1.2;

/// Fondo plano y calado de un cauce seco, en metros.
///
/// Un cauce seco no tiene cota de agua: es una sección en U cavada en el terreno. Los dos
/// crecen con el ancho que trae OSM, entre estos dos extremos.
const DRY_BED_MIN_M: f64 = 0.60;
const DRY_BED_MAX_M: f64 = 1.50;
const DRY_DEPTH_MIN_M: f64 = 0.60;
const DRY_DEPTH_MAX_M: f64 = 1.50;

/// Ancho de OSM a partir del cual un cauce seco se lleva el fondo y el calado máximos, en metros.
const DRY_FULL_WIDTH_M: f64 = 8.0;

/// Talud de las orillas de un cauce seco: metros horizontales por cada metro de calado.
const DRY_BANK_SLOPE: f64 = 1.6;

/// Banda de orilla de un lago en la que el terreno baja hasta el fondo, en metros.
const SHORE_RUN_M: f64 = 8.0;

/// Calado del fondo de un lago bajo la lámina, en metros.
const LAKE_DEPTH_M: f64 = 1.0;

/// Ancho mínimo y máximo que se le acepta a un `width` de OSM, en metros.
const MIN_WIDTH_M: f64 = 1.0;
const MAX_WIDTH_M: f64 = 60.0;

/// Ancho interior de una acequia cuando OSM no trae `width`, en metros.
const DITCH_INNER_WIDTH_M: f64 = 0.6;

/// Grosor de las paredes de hormigón de una acequia, en metros.
const DITCH_WALL_M: f64 = 0.12;

/// Altura de las paredes de una acequia sobre el campo que la rodea, en metros.
///
/// La acequia de riego va en alto: el agua entra por gravedad y el canal tiene que quedar por
/// encima de la parcela que sirve, no enterrado bajo el camino.
const DITCH_WALL_TOP_M: f64 = 0.20;

/// Calado interior de una acequia, del remate de las paredes al fondo, en metros.
const DITCH_INNER_DEPTH_M: f64 = 0.50;

/// Cuánto se hunde el fondo de una acequia en el campo que la rodea, en metros.
///
/// Es lo que sobra del calado una vez descontado lo que asoma la pared: con 0,30 m el canal entra
/// lo justo para que el agua no quede al ras del suelo y las paredes sobresalen 0,20 m. El terreno
/// solo se hunde dentro del ancho interior: no hay talud ni zanja fuera del hormigón.
const DITCH_SINK_M: f64 = DITCH_INNER_DEPTH_M - DITCH_WALL_TOP_M;


/// Celda del índice de segmentos de agua, en metros. Tiene que cubrir de sobra el cauce más
/// ancho para que la consulta de un punto encuentre siempre su segmento.
const INDEX_CELL_M: f64 = 64.0;

/// Un punto del eje de un cauce con la cota de la lámina que le toca.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Station {
    p: Point2,
    level: f64,
}

/// Un tramo de río, arroyo o canal ya cubicado.
#[derive(Debug, Clone, PartialEq)]
struct Reach {
    id: i64,
    stations: Vec<Station>,
    /// Semiancho de la lámina (la mitad del ancho de OSM), en metros.
    ///
    /// Un cauce seco no tiene lámina: ahí queda a cero y manda [`Self::bed_half_m`].
    wet_half_m: f64,
    /// Semiancho del fondo plano del cauce, en metros.
    bed_half_m: f64,
    /// Calado bajo la lámina (o bajo el terreno natural, si está seco), en metros.
    depth_m: f64,
    /// Cauce seco: sección en U con fondo de grava y sin lámina de agua.
    dry: bool,
    /// Acequia de riego: canal de hormigón en alto, con paredes, y sin excavar el terreno.
    ditch: bool,
}

impl Reach {
    /// Altura que el terreno tiene que tener en `(d, base)`: a `d` metros del eje, con el
    /// terreno natural a `base` y la lámina a `level`.
    ///
    /// En una acequia solo baja la franja interior del canal, que es la que ocupa el agua: fuera de
    /// las paredes el campo se queda como está, sin talud ni zanja.
    fn target_height(&self, d: f64, level: f64, base: f64) -> f64 {
        if self.ditch {
            return if d <= self.bed_half_m {
                base - DITCH_SINK_M
            } else {
                base
            };
        }
        if self.dry {
            return self.dry_target_height(d, base);
        }
        let bed = level - self.depth_m;
        if d <= self.bed_half_m {
            bed
        } else if d <= self.wet_half_m {
            let t = (d - self.bed_half_m) / (self.wet_half_m - self.bed_half_m).max(1e-6);
            bed + t * self.depth_m
        } else if d <= self.wet_half_m + BANK_RUN_M {
            let t = (d - self.wet_half_m) / BANK_RUN_M;
            let smooth = t * t * (3.0 - 2.0 * t);
            level + (base - level) * smooth
        } else {
            base
        }
    }

    /// Sección en U de un cauce seco: fondo plano a [`Self::depth_m`] bajo el terreno natural y
    /// las orillas subiendo hasta él.
    ///
    /// No hay cota de agua que respetar, así que el cauce se cava contra el terreno de cada
    /// punto: el fondo sigue el declive del llano sin tramos llanos ni escalones.
    fn dry_target_height(&self, d: f64, base: f64) -> f64 {
        let bed = base - self.depth_m;
        let top = self.dry_top_half_m();
        if d <= self.bed_half_m {
            bed
        } else if d <= top {
            let t = (d - self.bed_half_m) / (top - self.bed_half_m).max(1e-6);
            let smooth = t * t * (3.0 - 2.0 * t);
            bed + (base - bed) * smooth
        } else {
            base
        }
    }

    /// Radio hasta el que el cauce modifica el terreno, en metros.
    fn influence_radius_m(&self) -> f64 {
        if self.ditch {
            // La acequia solo hunde la franja interior; las paredes no tocan el terreno.
            self.wet_half_m
        } else if self.dry {
            self.dry_top_half_m()
        } else {
            self.wet_half_m + BANK_RUN_M
        }
    }

    /// Semiancho del borde superior de las orillas de un cauce seco, en metros.
    fn dry_top_half_m(&self) -> f64 {
        self.bed_half_m + self.depth_m * DRY_BANK_SLOPE
    }

    /// Fondo plano y calado de un cauce seco a partir del ancho de OSM.
    ///
    /// Entre [`DRY_BED_MIN_M`] y [`DRY_BED_MAX_M`] de fondo y lo mismo de calado, creciendo con
    /// el ancho: un regato de un metro se lleva el mínimo y un barranco ancho, el máximo.
    fn dry_profile(width: f64) -> (f64, f64) {
        let t = ((width - MIN_WIDTH_M) / (DRY_FULL_WIDTH_M - MIN_WIDTH_M)).clamp(0.0, 1.0);
        (
            0.5 * (DRY_BED_MIN_M + (DRY_BED_MAX_M - DRY_BED_MIN_M) * t),
            DRY_DEPTH_MIN_M + (DRY_DEPTH_MAX_M - DRY_DEPTH_MIN_M) * t,
        )
    }
}

/// Un lago o embalse ya cubicado.
#[derive(Debug, Clone, PartialEq)]
struct Lake {
    id: i64,
    polygon: Vec<Point2>,
    level: f64,
    min: Point2,
    max: Point2,
}

impl Lake {
    fn contains(&self, x: f64, z: f64) -> bool {
        x >= self.min.x && x <= self.max.x && z >= self.min.z && z <= self.max.z
            && point_in_ring(x, z, &self.polygon)
    }

    /// Altura del terreno dentro del lago: baja hasta el fondo lejos de la orilla.
    fn target_height(&self, x: f64, z: f64) -> f64 {
        let shore = distance_to_ring(x, z, &self.polygon);
        let t = (shore / SHORE_RUN_M).clamp(0.0, 1.0);
        let smooth = t * t * (3.0 - 2.0 * t);
        self.level - LAKE_DEPTH_M * smooth
    }
}

/// Todos los cauces y lagos de la escena, con su cota ya resuelta.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WaterPlan {
    reaches: Vec<Reach>,
    lakes: Vec<Lake>,
    /// Caños: cruces de cauce bajo una vía sin puente.
    culverts: Vec<Culvert>,
    /// Índice espacial de los segmentos de cauce: celda → segmentos.
    index: HashMap<(i32, i32), Vec<u32>>,
    /// Segmentos `(punto a, punto b, cota a, cota b, cauce)`, uno por pareja de estaciones.
    segments: Vec<(Point2, Point2, f64, f64, u32)>,
}

impl WaterPlan {
    /// Cubica el agua de la escena: anchos, calados y cotas de lámina a partir del terreno.
    pub fn build(input: &WaterInput, terrain: &dyn TerrainSampler) -> Self {
        Self::build_with_culverts(input, terrain, Vec::new())
    }

    /// Igual que [`Self::build`], sabiendo además qué cauces pasan por un caño bajo una vía.
    pub fn build_with_culverts(
        input: &WaterInput,
        terrain: &dyn TerrainSampler,
        culverts: Vec<Culvert>,
    ) -> Self {
        Self::build_with_culverts_and_decks(input, terrain, culverts, &|_, _| None)
    }

    /// Igual que [`Self::build_with_culverts`], con la altura del firme de las calzadas que
    /// pasan junto al cauce: la lámina se queda siempre
    /// [`ROAD_CLEARANCE_M`] por debajo de ella.
    ///
    /// El MDT ve la ladera, no el desmonte: donde una calle va en caja junto al río la cota del
    /// terreno deja el agua por encima del asfalto. `deck` devuelve la cota del firme en `(x, z)`
    /// si hay calzada ahí.
    pub fn build_with_culverts_and_decks(
        input: &WaterInput,
        terrain: &dyn TerrainSampler,
        culverts: Vec<Culvert>,
        deck: &dyn Fn(f64, f64) -> Option<(f64, f64)>,
    ) -> Self {
        let mut plan = Self {
            culverts,
            ..Self::default()
        };
        for waterway in &input.waterways {
            let width = waterway
                .width_m
                .filter(|w| w.is_finite() && *w > 0.0)
                .unwrap_or_else(|| waterway.kind.default_width_m())
                .clamp(MIN_WIDTH_M, MAX_WIDTH_M);
            // A dry channel has no water surface: what gets dug is a section, not a level.
            // An irrigation ditch is not dug at all: its bed is the ground it stands on.
            let (wet_half, bed_half, depth) = if waterway.ditch {
                let inner = waterway
                    .width_m
                    .filter(|w| w.is_finite() && *w > 0.0)
                    .unwrap_or(DITCH_INNER_WIDTH_M)
                    .clamp(DITCH_INNER_WIDTH_M, IRRIGATION_CANAL_MAX_WIDTH_M);
                (inner * 0.5, inner * 0.5, DITCH_INNER_DEPTH_M)
            } else if waterway.dry {
                let (bed_half, depth) = Reach::dry_profile(width);
                (0.0, bed_half, depth)
            } else {
                let depth = waterway.kind.depth_m(width);
                let wet_half = width * 0.5;
                let bed_half = (wet_half - depth * WET_SLOPE).max(wet_half * 0.25);
                (wet_half, bed_half, depth)
            };
            let sample_half = wet_half.max(bed_half);
            let stations = if waterway.ditch {
                ditch_stations(&waterway.points, terrain)
            } else {
                let drop = bank_drop_m(waterway.kind);
                reach_stations(&waterway.points, sample_half, drop, terrain, deck)
            };
            let Some(stations) = stations else {
                continue;
            };
            plan.reaches.push(Reach {
                id: waterway.id,
                stations,
                wet_half_m: wet_half,
                bed_half_m: bed_half,
                depth_m: depth,
                dry: waterway.dry,
                ditch: waterway.ditch,
            });
        }
        for lake in &input.lakes {
            if let Some(lake) = lake_plan(lake, terrain) {
                plan.lakes.push(lake);
            }
        }
        plan.rebuild_index();
        plan.settle_confluences(terrain);
        plan
    }

    /// Baja la lámina donde otro cauce ha excavado la orilla o la propia lámina entra en otro río.
    ///
    /// En una confluencia el afluente trae una cota más baja y su zanja cava la orilla del río:
    /// sin esto, la lámina del río se quedaba colgada cuatro decímetros sobre el terreno que el
    /// afluente ya había hundido. Dentro del ancho mojado de otro cauce la lámina enlaza con su
    /// superficie de agua (sin hundirse hasta el fondo de su lecho); en la orilla seca de otro
    /// cauce se queda `FREEBOARD_M` por debajo del terreno excavado. Manda el agua más baja y la
    /// cota sigue bajando aguas abajo.
    fn settle_confluences(&mut self, terrain: &dyn TerrainSampler) {
        for _pass in 0..2 {
            let mut levels: Vec<Vec<f64>> = Vec::with_capacity(self.reaches.len());
            for r in 0..self.reaches.len() {
                // A dry channel has no sheet to settle: its bed is dug against the ground.
                if self.reaches[r].dry {
                    levels.push(self.reaches[r].stations.iter().map(|s| s.level).collect());
                    continue;
                }
                let wet = self.reaches[r].wet_half_m;
                let pts: Vec<Point2> = self.reaches[r].stations.iter().map(|s| s.p).collect();
                let mut out = Vec::with_capacity(pts.len());
                let mut running = f64::INFINITY;
                for i in 0..pts.len() {
                    let normal = station_normal(&pts, i);
                    let mut level = self.reaches[r].stations[i].level;
                    let mut sample_at = |x: f64, z: f64| {
                        let base = terrain.sample_height(x, z);
                        if !base.is_finite() {
                            return;
                        }
                        if let Some(other_level) = self.other_wet_level(r, x, z) {
                            level = level.min(other_level);
                            return;
                        }
                        let h = self.carve_others(r, x, z, base);
                        if h < base - 1e-6 {
                            level = level.min(h - FREEBOARD_M);
                        }
                    };
                    let mut sample_cross = |pt: Point2| {
                        sample_at(pt.x, pt.z);
                        for side in [-1.0_f64, 1.0] {
                            sample_at(pt.x + normal.x * side * wet, pt.z + normal.z * side * wet);
                            for sample in BANK_SAMPLES_M {
                                let d = wet + sample;
                                sample_at(pt.x + normal.x * side * d, pt.z + normal.z * side * d);
                            }
                        }
                    };
                    sample_cross(pts[i]);
                    // Si el tramo siguiente entra en la orilla o el cauce de otro río, bajar ya
                    // en esta estación evita que el plano inclinado de la lámina cruce la orilla
                    // del receptor por el aire.
                    if i + 1 < pts.len() {
                        sample_cross(pts[i].lerp(pts[i + 1], 0.5));
                    }
                    running = running.min(level);
                    out.push(running);
                }
                levels.push(out);
            }
            for (r, row) in levels.into_iter().enumerate() {
                for (i, level) in row.into_iter().enumerate() {
                    self.reaches[r].stations[i].level = level;
                }
            }
            self.rebuild_index();
        }
    }

    /// Cota de la lámina de otro cauce cuando `(x, z)` cae dentro de su ancho mojado.
    fn other_wet_level(&self, skip: usize, x: f64, z: f64) -> Option<f64> {
        if self.index.is_empty() {
            return None;
        }
        let on_culvert = self.culverts.iter().any(|c| c.contains(Point2::new(x, z)));
        if on_culvert {
            return None;
        }
        let cell = (
            (x / INDEX_CELL_M).floor() as i32,
            (z / INDEX_CELL_M).floor() as i32,
        );
        let mut lowest: Option<f64> = None;
        for &seg_idx in self.index.get(&cell)? {
            let (a, b, level_a, level_b, reach_idx) = self.segments[seg_idx as usize];
            if reach_idx as usize == skip {
                continue;
            }
            let reach = &self.reaches[reach_idx as usize];
            if reach.dry {
                continue;
            }
            let (d, t) = point_segment_distance(x, z, a, b);
            if d <= reach.wet_half_m {
                let level = level_a + (level_b - level_a) * t;
                lowest = Some(lowest.map_or(level, |cur| cur.min(level)));
            }
        }
        lowest
    }

    /// [`Self::carve`] sin el cauce `skip`: lo que excavan los demás cauces y los lagos.
    fn carve_others(&self, skip: usize, x: f64, z: f64, base: f64) -> f64 {
        let mut h = base;
        let on_culvert = self.culverts.iter().any(|c| c.contains(Point2::new(x, z)));
        if !self.index.is_empty() && !on_culvert {
            let cell = (
                (x / INDEX_CELL_M).floor() as i32,
                (z / INDEX_CELL_M).floor() as i32,
            );
            if let Some(candidates) = self.index.get(&cell) {
                for &seg_idx in candidates {
                    let (a, b, level_a, level_b, reach_idx) = self.segments[seg_idx as usize];
                    if reach_idx as usize == skip {
                        continue;
                    }
                    let reach = &self.reaches[reach_idx as usize];
                    let (d, t) = point_segment_distance(x, z, a, b);
                    if d <= reach.influence_radius_m() {
                        let level = level_a + (level_b - level_a) * t;
                        h = h.min(reach.target_height(d, level, base));
                    }
                }
            }
        }
        for lake in &self.lakes {
            if lake.contains(x, z) {
                h = h.min(lake.target_height(x, z));
            }
        }
        h
    }

    /// Si no hay ni un río ni un lago, el terreno y las escenas quedan como estaban.
    pub fn is_empty(&self) -> bool {
        self.reaches.is_empty() && self.lakes.is_empty()
    }

    /// Altura del terreno en `(x, z)` una vez hundido el cauce y el fondo de los lagos.
    pub fn carve(&self, x: f64, z: f64, base: f64) -> f64 {
        let mut h = base;
        // Bajo una vía sin puente el cauce va por un caño: el terraplén no se abre, así que el
        // terreno de la obra se queda entero y es la calzada la que pasa por encima.
        let on_culvert = self.culverts.iter().any(|c| c.contains(Point2::new(x, z)));
        if !self.index.is_empty() && !on_culvert {
            let cell = (
                (x / INDEX_CELL_M).floor() as i32,
                (z / INDEX_CELL_M).floor() as i32,
            );
            if let Some(candidates) = self.index.get(&cell) {
                for &seg_idx in candidates {
                    let (a, b, level_a, level_b, reach_idx) = self.segments[seg_idx as usize];
                    let reach = &self.reaches[reach_idx as usize];
                    let (d, t) = point_segment_distance(x, z, a, b);
                    if d <= reach.influence_radius_m() {
                        let level = level_a + (level_b - level_a) * t;
                        h = h.min(reach.target_height(d, level, base));
                    }
                }
            }
        }
        for lake in &self.lakes {
            if lake.contains(x, z) {
                h = h.min(lake.target_height(x, z));
            }
        }
        h
    }

    /// Las líneas de cada cauce que una malla tiene que seguir para que el corte se vea: el eje,
    /// el borde del fondo plano, la orilla mojada y el final del talud de la orilla, a los dos
    /// lados. Con la rejilla del terreno sola, un cauce de pocos metros cae entre dos vértices
    /// y la excavación no aparece.
    pub fn channel_lines(&self) -> Vec<Vec<[f64; 2]>> {
        let mut lines = Vec::new();
        for reach in &self.reaches {
            let n = reach.stations.len();
            if n < 2 {
                continue;
            }
            let normals: Vec<Point2> = (0..n)
                .map(|i| {
                    let a = reach.stations[i.saturating_sub(1)].p;
                    let b = reach.stations[(i + 1).min(n - 1)].p;
                    (b - a).normalized().perp()
                })
                .collect();
            let mut offsets = vec![0.0];
            if reach.dry {
                // The U of a dry channel: the edges of its gravel bed and the top of its banks.
                let top = reach.dry_top_half_m();
                for d in [reach.bed_half_m, top] {
                    if d > 0.05 {
                        offsets.push(d);
                        offsets.push(-d);
                    }
                }
            } else {
                for d in [reach.bed_half_m, reach.wet_half_m, reach.wet_half_m + BANK_RUN_M] {
                    if d > 0.05 {
                        offsets.push(d);
                        offsets.push(-d);
                    }
                }
            }
            for o in offsets {
                lines.push(
                    reach
                        .stations
                        .iter()
                        .zip(&normals)
                        .map(|(s, n)| [s.p.x + n.x * o, s.p.z + n.z * o])
                        .collect(),
                );
            }
        }
        lines
    }

    /// Cota de la lámina en `(x, z)`, si el punto cae dentro de la influencia de un cauce.
    ///
    /// Sirve para saber si una calzada está a la altura del agua (va a su lado) o muy por encima
    /// (pasa por un puente sobre el cauce).
    pub fn level_at(&self, x: f64, z: f64) -> Option<f64> {
        if self.index.is_empty() {
            return None;
        }
        let cell = (
            (x / INDEX_CELL_M).floor() as i32,
            (z / INDEX_CELL_M).floor() as i32,
        );
        let mut best: Option<(f64, f64)> = None;
        for &seg_idx in self.index.get(&cell)? {
            let (a, b, level_a, level_b, reach_idx) = self.segments[seg_idx as usize];
            let reach = &self.reaches[reach_idx as usize];
            // A dry channel has no sheet, so nothing has to clear it. An irrigation ditch is a
            // raised channel, not a carved bed: no road has to sit above it either.
            if reach.dry || reach.ditch {
                continue;
            }
            let (d, t) = point_segment_distance(x, z, a, b);
            if d <= reach.influence_radius_m() && best.is_none_or(|(_, best_d)| d < best_d) {
                best = Some((level_a + (level_b - level_a) * t, d));
            }
        }
        best.map(|(level, _)| level)
    }

    /// Igual que [`Self::carve`] pero sin tocar los cauces: junto a un terraplén el arroyo va
    /// por una alcantarilla, mientras que el vaso de un lago sigue hundido.
    pub fn carve_lakes(&self, x: f64, z: f64, base: f64) -> f64 {
        let mut h = base;
        for lake in &self.lakes {
            if lake.contains(x, z) {
                h = h.min(lake.target_height(x, z));
            }
        }
        h
    }

    /// Si `(x, z)` cae en el fondo de grava de un cauce seco.
    ///
    /// El núcleo del pasillo saca esos triángulos del terreno con foto y los manda a una malla
    /// `1GRAVEL_`: es el fondo que se ve en la U.
    pub fn gravel_bed_at(&self, x: f64, z: f64) -> bool {
        if self.index.is_empty() {
            return false;
        }
        let on_culvert = self.culverts.iter().any(|c| c.contains(Point2::new(x, z)));
        if on_culvert {
            return false;
        }
        let cell = (
            (x / INDEX_CELL_M).floor() as i32,
            (z / INDEX_CELL_M).floor() as i32,
        );
        let Some(candidates) = self.index.get(&cell) else {
            return false;
        };
        candidates.iter().any(|&seg_idx| {
            let (a, b, _, _, reach_idx) = self.segments[seg_idx as usize];
            let reach = &self.reaches[reach_idx as usize];
            let (d, _) = point_segment_distance(x, z, a, b);
            reach.dry && d <= reach.bed_half_m
        })
    }

    /// Hunde el lecho bajo la lámina: solo dentro del ancho mojado del cauce y de los lagos.
    ///
    /// La franja de terreno que estampa una vía se queda a la cota de la calzada, y una vía que
    /// corre pegada al río estampaba también el cauce: el agua quedaba enterrada y la cinta
    /// verde aparecía y desaparecía a trozos. Aquí el lecho manda: donde se dibuja agua, el
    /// terreno está por debajo. El talud de la orilla no se toca.
    pub fn carve_bed(&self, x: f64, z: f64, base: f64) -> f64 {
        let mut h = base;
        let on_culvert = self.culverts.iter().any(|c| c.contains(Point2::new(x, z)));
        if !self.index.is_empty() && !on_culvert {
            let cell = (
                (x / INDEX_CELL_M).floor() as i32,
                (z / INDEX_CELL_M).floor() as i32,
            );
            if let Some(candidates) = self.index.get(&cell) {
                for &seg_idx in candidates {
                    let (a, b, level_a, level_b, reach_idx) = self.segments[seg_idx as usize];
                    let reach = &self.reaches[reach_idx as usize];
                    let (d, t) = point_segment_distance(x, z, a, b);
                    // En un cauce seco manda solo su fondo de grava: el talud de las orillas se
                    // queda como estaba, que ahí manda el terraplén de la vía.
                    let radius = if reach.dry {
                        reach.bed_half_m
                    } else {
                        reach.wet_half_m
                    };
                    if d <= radius {
                        let level = level_a + (level_b - level_a) * t;
                        h = h.min(reach.target_height(d, level, base));
                    }
                }
            }
        }
        for lake in &self.lakes {
            if lake.contains(x, z) {
                h = h.min(lake.target_height(x, z));
            }
        }
        h
    }

    /// Si el rectángulo `[x0..x1] × [z0..z1]` toca agua a menos de `radius` metros: sirve para
    /// afinar la rejilla del terreno justo donde hay cauce.
    pub fn touches(&self, x0: f64, z0: f64, x1: f64, z1: f64, radius: f64) -> bool {
        for (a, b, _, _, _) in &self.segments {
            if segment_near_box(*a, *b, x0, z0, x1, z1, radius) {
                return true;
            }
        }
        self.lakes.iter().any(|lake| {
            lake.max.x >= x0 - radius
                && lake.min.x <= x1 + radius
                && lake.max.z >= z0 - radius
                && lake.min.z <= z1 + radius
        })
    }

    /// Láminas de agua repartidas por celda de escena, listas para meter en sus chunks.
    ///
    /// Cada trozo lleva un nombre sin prefijo de superficie (`WATER_r0_-3_5`): el juego tiene
    /// que dibujarlo, no convertirlo en suelo ni en pared.
    pub fn sheets(&self, cell_size_m: f64) -> Vec<((i32, i32), MeshData)> {
        let uv_tile = MeshMaterial::Water.uv_tile_m() as f64;
        let mut sheets: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
        for reach in &self.reaches {
            // Un cauce seco no lleva lámina: su U se ve con el fondo de grava, sin agua.
            if reach.dry {
                continue;
            }
            let mut builder =
                SheetBuilder::new(cell_size_m, format!("WATER_r{}", reach.id.unsigned_abs()));
            let n = reach.stations.len();
            for i in 0..n.saturating_sub(1) {
                let a = reach.stations[i];
                let b = reach.stations[i + 1];
                // Bajo la vía el cauce va por un caño: ahí no hay lámina, la obra tapa el agua.
                if segment_in_culvert(&self.culverts, a.p, b.p) {
                    continue;
                }
                // Las dos orillas se trazan con la bisectriz de cada estación, no con la normal
                // del tramo: en una curva, dos tramos con su normal dejan una cuña seca en el
                // lado exterior y la lámina se ve a trozos justo donde el río tuerce.
                let half = reach.wet_half_m + 0.15;
                let (left_a, right_a) = bank_offsets(&reach.stations, i, half);
                let (left_b, right_b) = bank_offsets(&reach.stations, i + 1, half);
                let quad = [
                    sheet_vertex(a.p + right_a, a.level, uv_tile),
                    sheet_vertex(a.p + left_a, a.level, uv_tile),
                    sheet_vertex(b.p + left_b, b.level, uv_tile),
                    sheet_vertex(b.p + right_b, b.level, uv_tile),
                ];
                builder.push_quad(quad, &mut sheets);
            }
        }
        for lake in &self.lakes {
            let mut builder =
                SheetBuilder::new(cell_size_m, format!("WATER_l{}", lake.id.unsigned_abs()));
            for tri in triangulate(&lake.polygon) {
                builder.push_tri(
                    [
                        sheet_vertex(lake.polygon[tri[0]], lake.level, uv_tile),
                        sheet_vertex(lake.polygon[tri[1]], lake.level, uv_tile),
                        sheet_vertex(lake.polygon[tri[2]], lake.level, uv_tile),
                    ],
                    &mut sheets,
                );
            }
        }
        sheets.into_iter().collect()
    }

    /// Mallas del hormigón de las acequias: la losa del fondo y las dos paredes de cada canal,
    /// repartidas por celda de escena.
    ///
    /// Las paredes llevan el prefijo físico `1WALL_`: el coche que se mete en una acequia choca
    /// con el hormigón, no cae en un agujero. La losa es solo dibujo: no puede ser suelo, porque
    /// es la superficie por la que se anda dentro del canal.
    pub fn ditch_meshes(&self, cell_size_m: f64) -> Vec<((i32, i32), MeshData)> {
        let cs = cell_size_m.max(10.0);
        let tile = f64::from(MeshMaterial::Concrete.uv_tile_m());
        let cell_of = |p: Point2| ((p.x / cs).floor() as i32, (p.z / cs).floor() as i32);
        let mut walls: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
        let mut beds: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
        for reach in &self.reaches {
            if !reach.ditch {
                continue;
            }
            let n = reach.stations.len();
            let inner = reach.wet_half_m;
            let outer = inner + DITCH_WALL_M;
            for i in 0..n.saturating_sub(1) {
                let a = reach.stations[i];
                let b = reach.stations[i + 1];
                // Bajo la vía el cauce va por un caño: ahí el canal se corta, la obra lo tapa.
                let mid = a.p.lerp(b.p, 0.5);
                if segment_in_culvert(&self.culverts, a.p, mid)
                    || segment_in_culvert(&self.culverts, mid, b.p)
                {
                    continue;
                }
                // Las esquinas se trazan por la bisectriz de cada estación: dos tramos con su
                // normal dejan cuñas abiertas en el lado exterior de la curva.
                let a_r = offset_point(&reach.stations, i, inner);
                let a_l = offset_point(&reach.stations, i, -inner);
                let b_r = offset_point(&reach.stations, i + 1, inner);
                let b_l = offset_point(&reach.stations, i + 1, -inner);
                let a_wr = offset_point(&reach.stations, i, outer);
                let a_wl = offset_point(&reach.stations, i, -outer);
                let b_wr = offset_point(&reach.stations, i + 1, outer);
                let b_wl = offset_point(&reach.stations, i + 1, -outer);
                // El fondo va dentro del canal y el remate de la pared sale por encima del campo:
                // la estación trae la cota del terreno, que es la del borde de la losa.
                let (bota, botb) = (a.level - DITCH_SINK_M, b.level - DITCH_SINK_M);
                let (tpa, tpb) = (a.level + DITCH_WALL_TOP_M, b.level + DITCH_WALL_TOP_M);
                let dir = (b.p - a.p).normalized();
                let axis = Point2::new(dir.z, -dir.x);

                // La losa del fondo, de una pared interior a la otra.
                let bed_cell = cell_of(Point2::new(
                    0.25 * (a_r.x + a_l.x + b_r.x + b_l.x),
                    0.25 * (a_r.z + a_l.z + b_r.z + b_l.z),
                ));
                let bed = beds.entry(bed_cell).or_insert_with(|| {
                    MeshData::new(
                        format!("acequia_losa_{}_{}", bed_cell.0, bed_cell.1),
                        "wall_concrete",
                        SurfaceKind::Grass,
                        MeshMaterial::Concrete,
                        false,
                    )
                });
                let bed_v = |p: Point2, y: f64| Vertex {
                    pos: [p.x as f32, y as f32, p.z as f32],
                    normal: [0.0, 1.0, 0.0],
                    uv: [(p.x / tile) as f32, (p.z / tile) as f32],
                };
                bed.push_quad(
                    bed_v(a_r, bota),
                    bed_v(a_l, bota),
                    bed_v(b_l, botb),
                    bed_v(b_r, botb),
                );

                // Cada pared: dos caras verticales y el remate de arriba. La cara de dentro del
                // canal mira al eje y la de fuera, al campo.
                for (side, (ia, ib, oa, ob)) in [
                    (1.0_f64, (a_r, b_r, a_wr, b_wr)),
                    (-1.0_f64, (a_l, b_l, a_wl, b_wl)),
                ] {
                    // `offset_point` puts `+inner` on the `-axis` side, so the normal that points
                    // to the axis is `axis * side` and the one that points to the field is its
                    // opposite: the inner face of the channel and the face the field sees.
                    let inward = Point2::new(axis.x * side, axis.z * side);
                    let outward = Point2::new(axis.x * -side, axis.z * -side);
                    let cell = cell_of(Point2::new(
                        0.25 * (ia.x + ib.x + oa.x + ob.x),
                        0.25 * (ia.z + ib.z + oa.z + ob.z),
                    ));
                    let mesh = walls.entry(cell).or_insert_with(|| {
                        MeshData::new(
                            format!("1WALL_acequia_{}_{}", cell.0, cell.1),
                            "wall_concrete",
                            SurfaceKind::Wall,
                            MeshMaterial::Concrete,
                            true,
                        )
                    });
                    let v = |p: Point2, y: f64, n: [f32; 3]| Vertex {
                        pos: [p.x as f32, y as f32, p.z as f32],
                        normal: n,
                        uv: [
                            ((p.x * axis.x + p.z * axis.z) / tile) as f32,
                            (y / tile) as f32,
                        ],
                    };
                    let n_in = [inward.x as f32, 0.0, inward.z as f32];
                    let n_out = [outward.x as f32, 0.0, outward.z as f32];
                    // Cara interior del canal.
                    mesh.push_quad(
                        v(ia, bota, n_in),
                        v(ib, botb, n_in),
                        v(ib, tpb, n_in),
                        v(ia, tpa, n_in),
                    );
                    // Cara exterior, la que ve el campo.
                    mesh.push_quad(
                        v(ob, botb, n_out),
                        v(oa, bota, n_out),
                        v(oa, tpa, n_out),
                        v(ob, tpb, n_out),
                    );
                    // Remate de arriba de la pared: mira al cielo.
                    let n_up = [0.0, 1.0, 0.0];
                    mesh.push_quad(
                        v(oa, tpa, n_up),
                        v(ia, tpa, n_up),
                        v(ib, tpb, n_up),
                        v(ob, tpb, n_up),
                    );
                }
            }
        }
        walls.extend(beds);
        walls.retain(|_, mesh| !mesh.indices.is_empty());
        walls.into_iter().collect()
    }

    /// Lámina de agua de las acequias, a [`DITCH_WATER_FRACTION`] de su calado interior.
    pub fn ditch_sheets(&self, cell_size_m: f64) -> Vec<((i32, i32), MeshData)> {
        let uv_tile = MeshMaterial::Water.uv_tile_m() as f64;
        let mut out: BTreeMap<(i32, i32), MeshData> = BTreeMap::new();
        for reach in &self.reaches {
            if !reach.ditch {
                continue;
            }
            let mut builder = SheetBuilder::new(
                cell_size_m,
                format!("WATER_acequia{}", reach.id.unsigned_abs()),
            );
            // La lámina va dentro del canal: por debajo del remate de las paredes y por encima de
            // la losa del fondo.
            let level_of = |s: &Station| s.level + DITCH_WALL_TOP_M - 0.10;
            let inner = (reach.wet_half_m - 0.02).max(0.05);
            for i in 0..reach.stations.len().saturating_sub(1) {
                let a = reach.stations[i];
                let b = reach.stations[i + 1];
                let mid = a.p.lerp(b.p, 0.5);
                if segment_in_culvert(&self.culverts, a.p, mid)
                    || segment_in_culvert(&self.culverts, mid, b.p)
                {
                    continue;
                }
                let (left_a, right_a) = bank_offsets(&reach.stations, i, inner);
                let (left_b, right_b) = bank_offsets(&reach.stations, i + 1, inner);
                let quad = [
                    sheet_vertex(a.p + right_a, level_of(&a), uv_tile),
                    sheet_vertex(a.p + left_a, level_of(&a), uv_tile),
                    sheet_vertex(b.p + left_b, level_of(&b), uv_tile),
                    sheet_vertex(b.p + right_b, level_of(&b), uv_tile),
                ];
                builder.push_quad(quad, &mut out);
            }
        }
        out.into_iter().collect()
    }

    fn rebuild_index(&mut self) {
        self.segments.clear();
        self.index.clear();
        for (reach_idx, reach) in self.reaches.iter().enumerate() {
            for pair in reach.stations.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                let seg_idx = self.segments.len() as u32;
                self.segments
                    .push((a.p, b.p, a.level, b.level, reach_idx as u32));
                let expand = INDEX_CELL_M + reach.influence_radius_m();
                let c0x = ((a.p.x.min(b.p.x) - expand) / INDEX_CELL_M).floor() as i32;
                let c1x = ((a.p.x.max(b.p.x) + expand) / INDEX_CELL_M).floor() as i32;
                let c0z = ((a.p.z.min(b.p.z) - expand) / INDEX_CELL_M).floor() as i32;
                let c1z = ((a.p.z.max(b.p.z) + expand) / INDEX_CELL_M).floor() as i32;
                for cx in c0x..=c1x {
                    for cz in c0z..=c1z {
                        self.index.entry((cx, cz)).or_default().push(seg_idx);
                    }
                }
            }
        }
    }

}

/// Una forma convexa de la banda de terreno de un cauce: un cuadrilátero entre dos estaciones o
/// un triángulo del vaso de un lago.
#[derive(Debug, Clone, PartialEq)]
struct BandShape {
    corners: [Point2; 4],
    triangle: bool,
    /// Aristas que dan al terreno natural (las que llevan faldón).
    outer: [bool; 4],
    /// Fondo de grava de un cauce seco: sus triángulos van a una malla `1GRAVEL_`.
    gravel_bed: bool,
}

/// Cuadrilátero de banda entre dos estaciones, con el sentido de giro ya corregido.
///
/// `outer` viene en el orden de `corners` (`[a+lado0, a+lado1, b+lado1, b+lado0]`). Si hay que
/// darle la vuelta para que mire arriba, las aristas cambian de sitio y la lista se reordena con
/// ellas: el faldón tiene que seguir cayendo por el lado que da al terreno natural.
fn band_quad(corners: [Point2; 4], outer: [bool; 4], gravel_bed: bool) -> BandShape {
    if signed_area(&corners) < 0.0 {
        // Con `[c1, c0, c3, c2]` las aristas laterales (1 y 3) se intercambian y quedan del
        // revés, así que sus dos marcas también.
        BandShape {
            corners: [corners[1], corners[0], corners[3], corners[2]],
            triangle: false,
            outer: [outer[0], outer[3], outer[2], outer[1]],
            gravel_bed,
        }
    } else {
        BandShape {
            corners,
            triangle: false,
            outer,
            gravel_bed,
        }
    }
}

/// Punto a `offset` metros del eje en la estación `i`, medido por la bisectriz de la curva.
fn offset_point(stations: &[Station], i: usize, offset: f64) -> Point2 {
    let p = stations[i].p;
    if offset.abs() < 1e-9 {
        return p;
    }
    let (positive, negative) = bank_offsets(stations, i, offset.abs());
    p + if offset > 0.0 { positive } else { negative }
}

/// Banda de terreno que acompaña a cada cauce, para generarla fina fuera del pasillo.
///
/// El anillo de paisaje se malla a 12-20 m: una faceta de esa rejilla cruza por encima de la
/// lámina y el agua se ve a trozos. La banda son los cuadriláteros que ocupa el cauce a lo largo
/// de sus estaciones (y los triángulos de cada lago), con las mismas esquinas que el recorte de
/// la loseta gruesa: así el terreno fino y la loseta encajan en la misma línea y la lámina queda
/// con su lecho por debajo en todo el recorrido.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WaterBand {
    shapes: Vec<BandShape>,
    /// Formas que tocan cada celda del índice de 32 m.
    index: HashMap<(i32, i32), Vec<u32>>,
    /// When clipped to a set of middle-ring cells, boundary-crossing shapes are generated at full
    /// detail and clipped to each cell in this set so neighbouring shapes never lose matching edges.
    allowed_cells: Option<(HashSet<(i32, i32)>, f64)>,
}

/// Celda del índice espacial de la banda, en metros.
const BAND_INDEX_CELL_M: f64 = 32.0;

impl WaterBand {
    /// Construye la banda de todos los cauces y lagos del plan.
    pub fn build(plan: &WaterPlan) -> Self {
        let mut shapes = Vec::new();
        for reach in &plan.reaches {
            let half = reach.influence_radius_m() + BAND_MARGIN_M;
            let n = reach.stations.len();
            for i in 0..n.saturating_sub(1) {
                let a = reach.stations[i];
                let b = reach.stations[i + 1];
                // Bajo un caño no hay lámina ni zanja: la obra tapa el cauce.
                if segment_in_culvert(&plan.culverts, a.p, b.p) {
                    continue;
                }
                // Cuadrilátero de `o0` a `o1` metros del eje, entre las dos estaciones.
                let quad = |o0: f64, o1: f64| -> [Point2; 4] {
                    [
                        offset_point(&reach.stations, i, o0),
                        offset_point(&reach.stations, i, o1),
                        offset_point(&reach.stations, i + 1, o1),
                        offset_point(&reach.stations, i + 1, o0),
                    ]
                };
                if reach.dry {
                    // Un cauce seco se tiende en tres tiras: el fondo de grava y las dos
                    // orillas. Así el borde del fondo es arista de la malla y la U no se
                    // redondea, y cada tira va con su material.
                    let bed = reach.bed_half_m;
                    shapes.push(band_quad(
                        quad(-bed, bed),
                        [i == 0, false, i + 2 == n, false],
                        true,
                    ));
                    shapes.push(band_quad(
                        quad(bed, half),
                        [i == 0, true, i + 2 == n, false],
                        false,
                    ));
                    shapes.push(band_quad(
                        quad(-half, -bed),
                        [i == 0, false, i + 2 == n, true],
                        false,
                    ));
                } else {
                    shapes.push(band_quad(
                        quad(-half, half),
                        [i == 0, true, i + 2 == n, true],
                        false,
                    ));
                }
            }
        }
        for lake in &plan.lakes {
            for tri in triangulate(&lake.polygon) {
                let mut corners = [
                    lake.polygon[tri[0]],
                    lake.polygon[tri[1]],
                    lake.polygon[tri[2]],
                    lake.polygon[tri[2]],
                ];
                if signed_area(&corners[..3]) < 0.0 {
                    corners.swap(1, 2);
                }
                shapes.push(BandShape {
                    corners,
                    triangle: true,
                    outer: [true, true, true, false],
                    gravel_bed: false,
                });
            }
        }
        let mut band = Self {
            shapes,
            index: HashMap::new(),
            allowed_cells: None,
        };
        band.rebuild_index();
        band
    }

    fn rebuild_index(&mut self) {
        self.index.clear();
        for (i, shape) in self.shapes.iter().enumerate() {
            let (x0, z0, x1, z1) = shape_bounds(shape);
            let c0x = (x0 / BAND_INDEX_CELL_M).floor() as i32;
            let c1x = (x1 / BAND_INDEX_CELL_M).floor() as i32;
            let c0z = (z0 / BAND_INDEX_CELL_M).floor() as i32;
            let c1z = (z1 / BAND_INDEX_CELL_M).floor() as i32;
            for cx in c0x..=c1x {
                for cz in c0z..=c1z {
                    self.index.entry((cx, cz)).or_default().push(i as u32);
                }
            }
        }
    }

    /// Si no hay ningún cauce ni lago.
    pub fn is_empty(&self) -> bool {
        self.shapes.is_empty()
    }

    /// Banda limitada a las celdas dadas: fuera de ellas se descartan las formas.
    ///
    /// El pasillo ya tiene su terreno fino y su cauce excavado, y no se recorta: una forma que
    /// pisa una celda del pasillo dejaría media loseta del anillo 1 cortada y su banda sin
    /// tender (un agujero en el suelo). Se descarta entera y esa decena de metros de agua queda
    /// sobre la malla gruesa, como antes.
    pub fn restrict_to(&self, cells: &HashSet<(i32, i32)>, cell_size_m: f64) -> Self {
        let cs = cell_size_m.max(10.0);
        let shapes: Vec<BandShape> = self
            .shapes
            .iter()
            .filter(|shape| {
                let (x0, z0, x1, z1) = shape_bounds(shape);
                let c0x = (x0 / cs).floor() as i32;
                let c1x = (x1 / cs).floor() as i32;
                let c0z = (z0 / cs).floor() as i32;
                let c1z = (z1 / cs).floor() as i32;
                (c0x..=c1x).all(|cx| {
                    (c0z..=c1z).all(|cz| cells.contains(&(cx, cz)))
                })
            })
            .cloned()
            .collect();
        let mut band = Self {
            shapes,
            index: HashMap::new(),
            allowed_cells: None,
        };
        band.rebuild_index();
        band
    }

    /// Clip-to-cells variant of [`Self::restrict_to`]: keeps every band shape that touches `cells`
    /// so boundary-crossing shapes are subdivided consistently and their triangles are clipped to
    /// `cells` during mesh generation.
    pub fn clip_to(&self, cells: &HashSet<(i32, i32)>, cell_size_m: f64) -> Self {
        let cs = cell_size_m.max(10.0);
        let shapes: Vec<BandShape> = self
            .shapes
            .iter()
            .filter(|shape| {
                let (x0, z0, x1, z1) = shape_bounds(shape);
                let c0x = (x0 / cs).floor() as i32;
                let c1x = (x1 / cs).floor() as i32;
                let c0z = (z0 / cs).floor() as i32;
                let c1z = (z1 / cs).floor() as i32;
                (c0x..=c1x).any(|cx| (c0z..=c1z).any(|cz| cells.contains(&(cx, cz))))
            })
            .cloned()
            .collect();
        let mut band = Self {
            shapes,
            index: HashMap::new(),
            allowed_cells: Some((cells.clone(), cs)),
        };
        band.rebuild_index();
        band
    }

    /// Returns all unique outer-bank corners of band shapes inside `rect` (expanded slightly).
    pub fn outer_corners_in_rect(&self, rect: [f64; 4]) -> Vec<Point2> {
        let [x0, z0, x1, z1] = rect;
        let c0x = ((x0 - 0.5) / BAND_INDEX_CELL_M).floor() as i32;
        let c1x = ((x1 + 0.5) / BAND_INDEX_CELL_M).floor() as i32;
        let c0z = ((z0 - 0.5) / BAND_INDEX_CELL_M).floor() as i32;
        let c1z = ((z1 + 0.5) / BAND_INDEX_CELL_M).floor() as i32;
        let mut seen_shapes: Vec<u32> = Vec::new();
        let mut corners: Vec<Point2> = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                let Some(ids) = self.index.get(&(cx, cz)) else {
                    continue;
                };
                for &id in ids {
                    if seen_shapes.contains(&id) {
                        continue;
                    }
                    seen_shapes.push(id);
                    let shape = &self.shapes[id as usize];
                    let m = if shape.triangle { 3 } else { 4 };
                    for k in 0..m {
                        if !shape.outer[k] {
                            continue;
                        }
                        for p in [shape.corners[k], shape.corners[(k + 1) % m]] {
                            if p.x >= x0 - 0.1
                                && p.x <= x1 + 0.1
                                && p.z >= z0 - 0.1
                                && p.z <= z1 + 0.1
                                && !corners.iter().any(|c| c.dist(p) < 1e-4)
                            {
                                corners.push(p);
                            }
                        }
                    }
                }
            }
        }
        corners
    }

    /// Whether `p` lies inside or within `tol` metres of any shape in the band.
    pub fn contains_point(&self, p: Point2, tol: f64) -> bool {
        let c0x = ((p.x - tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c1x = ((p.x + tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c0z = ((p.z - tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c1z = ((p.z + tol) / BAND_INDEX_CELL_M).floor() as i32;
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                let Some(ids) = self.index.get(&(cx, cz)) else {
                    continue;
                };
                for &id in ids {
                    let shape = &self.shapes[id as usize];
                    let m = if shape.triangle { 3 } else { 4 };
                    let inside = (0..m).all(|k| {
                        let a = shape.corners[k];
                        let b = shape.corners[(k + 1) % m];
                        let len = a.dist(b);
                        len <= 1e-9 || (b - a).cross(p - a) / len >= -tol
                    });
                    if inside {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// If `p` lies on an outer edge of a band shape inside `cell`, returns the linearly
    /// interpolated height along that band edge so the cut middle-ring tile stays collinear with
    /// the band's 3D edge.
    pub fn outer_edge_height(
        &self,
        p: Point2,
        cell: (i32, i32),
        rect: [f64; 4],
        terrain: &dyn TerrainSampler,
        seam: Option<&CoreSeam>,
    ) -> Option<f64> {
        let tol = 1e-3;
        let c0x = ((p.x - tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c1x = ((p.x + tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c0z = ((p.z - tol) / BAND_INDEX_CELL_M).floor() as i32;
        let c1z = ((p.z + tol) / BAND_INDEX_CELL_M).floor() as i32;
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                let Some(ids) = self.index.get(&(cx, cz)) else {
                    continue;
                };
                for &id in ids {
                    let shape = &self.shapes[id as usize];
                    let m = if shape.triangle { 3 } else { 4 };
                    let (sx0, sz0, sx1, sz1) = shape_bounds(shape);
                    let clipped = self.allowed_cells.as_ref().is_some_and(|(cells, cs)| {
                        let b0x = (sx0 / cs).floor() as i32;
                        let b1x = (sx1 / cs).floor() as i32;
                        let b0z = (sz0 / cs).floor() as i32;
                        let b1z = (sz1 / cs).floor() as i32;
                        !(b0x..=b1x).all(|x| (b0z..=b1z).all(|z| cells.contains(&(x, z))))
                    });
                    for k in 0..m {
                        if !shape.outer[k] {
                            continue;
                        }
                        let a = shape.corners[k];
                        let b = shape.corners[(k + 1) % m];
                        let (pa, pb) = if clipped {
                            let Some(seg) = clip_segment_to_rect(a, b, rect) else {
                                continue;
                            };
                            seg
                        } else {
                            (a, b)
                        };
                        let (d, t) = point_segment_distance(p.x, p.z, pa, pb);
                        if d <= 1e-4 {
                            let end_y = |q: Point2| -> f64 {
                                if let Some(seam) = seam {
                                    if let Some((side, along)) = border_side_for_point(q, rect) {
                                        if let Some(y) = seam.height_on_border(cell, side, along) {
                                            return f64::from(y);
                                        }
                                    }
                                }
                                terrain.sample_height(q.x, q.z)
                            };
                            let ya = end_y(pa);
                            let yb = end_y(pb);
                            return Some(ya + (yb - ya) * t);
                        }
                    }
                }
            }
        }
        None
    }

    /// Si la banda toca el rectángulo dado.
    pub fn touches_rect(&self, x0: f64, z0: f64, x1: f64, z1: f64) -> bool {
        let c0x = (x0 / BAND_INDEX_CELL_M).floor() as i32;
        let c1x = (x1 / BAND_INDEX_CELL_M).floor() as i32;
        let c0z = (z0 / BAND_INDEX_CELL_M).floor() as i32;
        let c1z = (z1 / BAND_INDEX_CELL_M).floor() as i32;
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                let Some(ids) = self.index.get(&(cx, cz)) else {
                    continue;
                };
                for &shape in ids {
                    let (sx0, sz0, sx1, sz1) = shape_bounds(&self.shapes[shape as usize]);
                    if sx1 >= x0 && sx0 <= x1 && sz1 >= z0 && sz0 <= z1 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Recorta un triángulo en planta por la banda: devuelve los polígonos que quedan fuera.
    ///
    /// Cada forma es convexa, así que la resta se hace arista a arista y cada trozo que queda es
    /// convexo también: se puede triangular en abanico sin grietas.
    pub fn cut(&self, tri: [Point2; 3]) -> Vec<Vec<Point2>> {
        let (mut min_x, mut min_z) = (f64::INFINITY, f64::INFINITY);
        let (mut max_x, mut max_z) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &tri {
            min_x = min_x.min(p.x);
            min_z = min_z.min(p.z);
            max_x = max_x.max(p.x);
            max_z = max_z.max(p.z);
        }
        let c0x = (min_x / BAND_INDEX_CELL_M).floor() as i32;
        let c1x = (max_x / BAND_INDEX_CELL_M).floor() as i32;
        let c0z = (min_z / BAND_INDEX_CELL_M).floor() as i32;
        let c1z = (max_z / BAND_INDEX_CELL_M).floor() as i32;
        let mut candidates: Vec<u32> = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                if let Some(ids) = self.index.get(&(cx, cz)) {
                    for &id in ids {
                        if !candidates.contains(&id) {
                            candidates.push(id);
                        }
                    }
                }
            }
        }
        let mut polys = vec![tri.to_vec()];
        for id in candidates {
            let shape = &self.shapes[id as usize];
            let (sx0, sz0, sx1, sz1) = shape_bounds(shape);
            if sx1 < min_x - 1e-6 || sx0 > max_x + 1e-6 || sz1 < min_z - 1e-6 || sz0 > max_z + 1e-6
            {
                continue;
            }
            let mut next = Vec::new();
            for poly in polys {
                subtract_convex(&poly, shape, &mut next);
            }
            polys = next;
            if polys.is_empty() {
                break;
            }
        }
        polys
    }

    /// Mallas finas de la banda, repartidas por celda de escena.
    ///
    /// `terrain` tiene que devolver ya el terreno excavado por el cauce: los vértices de la banda
    /// se muestrean de él en cada punto.
    pub fn meshes(
        &self,
        cell_size_m: f64,
        detail_m: f64,
        terrain: &dyn TerrainSampler,
    ) -> Vec<((i32, i32), MeshData)> {
        self.meshes_with_seam(cell_size_m, detail_m, terrain, None)
    }

    /// Like [`Self::meshes`], aligning clipped boundary vertices and edges to `seam` where a
    /// river crosses from the middle ring into the surface core.
    pub fn meshes_with_seam(
        &self,
        cell_size_m: f64,
        detail_m: f64,
        terrain: &dyn TerrainSampler,
        seam: Option<&CoreSeam>,
    ) -> Vec<((i32, i32), MeshData)> {
        // The flag is part of the key so the gravel bed and the grass banks of a dry channel
        // never end up in the same mesh.
        let mut meshes: BTreeMap<((i32, i32), bool), MeshData> = BTreeMap::new();
        let detail = detail_m.max(1.0);
        for shape in &self.shapes {
            let mut points: Vec<[Point2; 3]> = Vec::new();
            if shape.triangle {
                let [a, b, c] = [shape.corners[0], shape.corners[1], shape.corners[2]];
                let edge = a.dist(b).max(b.dist(c)).max(c.dist(a));
                let k = ((edge / detail).ceil() as usize).clamp(1, 48);
                for i in 0..k {
                    for j in 0..k - i {
                        let p0 = barycentric(a, b, c, i as f64 / k as f64, j as f64 / k as f64);
                        let p1 = barycentric(
                            a,
                            b,
                            c,
                            (i + 1) as f64 / k as f64,
                            j as f64 / k as f64,
                        );
                        let p2 = barycentric(
                            a,
                            b,
                            c,
                            i as f64 / k as f64,
                            (j + 1) as f64 / k as f64,
                        );
                        points.push([p0, p1, p2]);
                        if i + j + 2 <= k {
                            let p3 = barycentric(
                                a,
                                b,
                                c,
                                (i + 1) as f64 / k as f64,
                                (j + 1) as f64 / k as f64,
                            );
                            points.push([p1, p3, p2]);
                        }
                    }
                }
            } else {
                let [right_a, left_a, left_b, right_b] = shape.corners;
                let width = right_a.dist(left_a).max(right_b.dist(left_b));
                let n = ((width / detail).ceil() as usize).clamp(1, 64);
                for i in 0..n {
                    let t0 = i as f64 / n as f64;
                    let t1 = (i + 1) as f64 / n as f64;
                    let a0 = right_a.lerp(left_a, t0);
                    let a1 = right_a.lerp(left_a, t1);
                    let b0 = right_b.lerp(left_b, t0);
                    let b1 = right_b.lerp(left_b, t1);
                    points.push([a0, b0, a1]);
                    points.push([a1, b0, b1]);
                }
            }
            let (sx0, sz0, sx1, sz1) = shape_bounds(shape);
            let needs_clip = self.allowed_cells.as_ref().and_then(|(cells, cs)| {
                let c0x = (sx0 / cs).floor() as i32;
                let c1x = (sx1 / cs).floor() as i32;
                let c0z = (sz0 / cs).floor() as i32;
                let c1z = (sz1 / cs).floor() as i32;
                let all_in = (c0x..=c1x).all(|cx| (c0z..=c1z).all(|cz| cells.contains(&(cx, cz))));
                (!all_in).then_some((cells, *cs, c0x, c1x, c0z, c1z))
            });
            for tri in points {
                if let Some((cells, cs, c0x, c1x, c0z, c1z)) = needs_clip {
                    for cx in c0x..=c1x {
                        for cz in c0z..=c1z {
                            if !cells.contains(&(cx, cz)) {
                                continue;
                            }
                            let rect = cell_rect((cx, cz), cs);
                            for sub in clip_triangle_to_rect(tri, rect) {
                                let mesh = band_mesh_entry(&mut meshes, (cx, cz), shape.gravel_bed);
                                if let Some(seam) = seam.filter(|s| s.touches_mid_cell((cx, cz))) {
                                    push_band_tri_with_seam(mesh, sub, (cx, cz), rect, terrain, seam);
                                } else {
                                    mesh.push_tri(
                                        band_vertex(sub[0], terrain, rect),
                                        band_vertex(sub[1], terrain, rect),
                                        band_vertex(sub[2], terrain, rect),
                                    );
                                }
                            }
                        }
                    }
                } else {
                    let cell = centroid_cell(&tri, cell_size_m);
                    let rect = cell_rect(cell, cell_size_m);
                    let mesh = band_mesh_entry(&mut meshes, cell, shape.gravel_bed);
                    if let Some(seam) = seam.filter(|s| s.touches_mid_cell(cell)) {
                        push_band_tri_with_seam(mesh, tri, cell, rect, terrain, seam);
                    } else {
                        mesh.push_tri(
                            band_vertex(tri[0], terrain, rect),
                            band_vertex(tri[1], terrain, rect),
                            band_vertex(tri[2], terrain, rect),
                        );
                    }
                }
            }
            // Faldón en las aristas que dan al terreno natural: tapa el escalón que deja la
            // loseta gruesa al no seguir la misma rejilla en el borde de la banda.
            let m = if shape.triangle { 3 } else { 4 };
            for k in 0..m {
                if !shape.outer[k] {
                    continue;
                }
                let a = shape.corners[k];
                let b = shape.corners[(k + 1) % m];
                if a.dist(b) <= 1e-6 {
                    continue;
                }
                let emit_skirt = |meshes: &mut BTreeMap<((i32, i32), bool), MeshData>, cell: (i32, i32), pa: Point2, pb: Point2| {
                    let rect = cell_rect(cell, cell_size_m);
                    let (va, vb) = match seam.filter(|s| s.touches_mid_cell(cell)) {
                        Some(seam) => (
                            band_vertex_with_seam(pa, cell, rect, terrain, seam),
                            band_vertex_with_seam(pb, cell, rect, terrain, seam),
                        ),
                        None => (
                            band_vertex(pa, terrain, rect),
                            band_vertex(pb, terrain, rect),
                        ),
                    };
                    let mut low_a = va;
                    let mut low_b = vb;
                    low_a.pos[1] -= BAND_SKIRT_M as f32;
                    low_b.pos[1] -= BAND_SKIRT_M as f32;
                    band_mesh_entry(meshes, cell, shape.gravel_bed).push_quad(va, vb, low_b, low_a);
                };
                if let Some((cells, cs, c0x, c1x, c0z, c1z)) = needs_clip {
                    for cx in c0x..=c1x {
                        for cz in c0z..=c1z {
                            if !cells.contains(&(cx, cz)) {
                                continue;
                            }
                            if let Some((ca, cb)) = clip_segment_to_rect(a, b, cell_rect((cx, cz), cs)) {
                                emit_skirt(&mut meshes, (cx, cz), ca, cb);
                            }
                        }
                    }
                } else {
                    let mid = a.lerp(b, 0.5);
                    let cell = centroid_cell(&[a, b, mid], cell_size_m);
                    emit_skirt(&mut meshes, cell, a, b);
                }
            }
        }
        // El fondo de grava lleva la textura en metros de mundo, no la foto de la loseta.
        let tile = f64::from(MeshMaterial::Gravel.uv_tile_m());
        for ((_, gravel_bed), mesh) in &mut meshes {
            if *gravel_bed {
                for v in &mut mesh.vertices {
                    v.uv = [(f64::from(v.pos[0]) / tile) as f32, (f64::from(v.pos[2]) / tile) as f32];
                }
            }
        }
        meshes.into_iter().map(|((cell, _), mesh)| (cell, mesh)).collect()
    }
}

fn clip_triangle_to_rect(tri: [Point2; 3], rect: [f64; 4]) -> Vec<[Point2; 3]> {
    let mut poly = tri.to_vec();
    if signed_area(&poly) < 0.0 {
        poly.reverse();
    }
    let planes = [
        (Point2::new(rect[0], rect[3]), Point2::new(rect[0], rect[1])),
        (Point2::new(rect[2], rect[1]), Point2::new(rect[2], rect[3])),
        (Point2::new(rect[0], rect[1]), Point2::new(rect[2], rect[1])),
        (Point2::new(rect[2], rect[3]), Point2::new(rect[0], rect[3])),
    ];
    for (a, b) in planes {
        let len = a.dist(b);
        poly = clip_halfplane(&poly, a, b, len, true);
        if poly.len() < 3 {
            return Vec::new();
        }
    }
    if signed_area(&poly).abs() <= 1e-6 {
        return Vec::new();
    }
    (1..poly.len() - 1)
        .filter_map(|k| {
            let sub = [poly[0], poly[k], poly[k + 1]];
            (signed_area(&sub).abs() > 1e-7).then_some(sub)
        })
        .collect()
}

fn clip_segment_to_rect(a: Point2, b: Point2, rect: [f64; 4]) -> Option<(Point2, Point2)> {
    let (dx, dz) = (b.x - a.x, b.z - a.z);
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    for (den, num) in [
        (-dx, a.x - rect[0]),
        (dx, rect[2] - a.x),
        (-dz, a.z - rect[1]),
        (dz, rect[3] - a.z),
    ] {
        if den == 0.0 {
            if num < 0.0 {
                return None;
            }
            continue;
        }
        let t = num / den;
        if den < 0.0 {
            t0 = t0.max(t);
        } else {
            t1 = t1.min(t);
        }
        if t0 > t1 {
            return None;
        }
    }
    let pa = a.lerp(b, t0);
    let pb = a.lerp(b, t1);
    (pa.dist(pb) > 1e-5).then_some((pa, pb))
}

fn border_side_for_point(p: Point2, rect: [f64; 4]) -> Option<(BorderSide, f64)> {
    const EPS: f64 = 1e-4;
    if (p.x - rect[0]).abs() < EPS {
        Some((BorderSide::West, p.z))
    } else if (p.x - rect[2]).abs() < EPS {
        Some((BorderSide::East, p.z))
    } else if (p.z - rect[1]).abs() < EPS {
        Some((BorderSide::North, p.x))
    } else if (p.z - rect[3]).abs() < EPS {
        Some((BorderSide::South, p.x))
    } else {
        None
    }
}

fn common_border_side(a: Point2, b: Point2, rect: [f64; 4]) -> Option<(BorderSide, f64, f64)> {
    const EPS: f64 = 1e-4;
    if (a.x - rect[0]).abs() < EPS && (b.x - rect[0]).abs() < EPS {
        Some((BorderSide::West, a.z, b.z))
    } else if (a.x - rect[2]).abs() < EPS && (b.x - rect[2]).abs() < EPS {
        Some((BorderSide::East, a.z, b.z))
    } else if (a.z - rect[1]).abs() < EPS && (b.z - rect[1]).abs() < EPS {
        Some((BorderSide::North, a.x, b.x))
    } else if (a.z - rect[3]).abs() < EPS && (b.z - rect[3]).abs() < EPS {
        Some((BorderSide::South, a.x, b.x))
    } else {
        None
    }
}

fn band_vertex_with_seam(
    p: Point2,
    cell: (i32, i32),
    rect: [f64; 4],
    terrain: &dyn TerrainSampler,
    seam: &CoreSeam,
) -> Vertex {
    let mut v = band_vertex(p, terrain, rect);
    if let Some((side, along)) = border_side_for_point(p, rect) {
        if let Some(y) = seam.height_on_border(cell, side, along) {
            v.pos[1] = y;
        }
    }
    v
}

fn push_band_tri_with_seam(
    mesh: &mut MeshData,
    tri: [Point2; 3],
    cell: (i32, i32),
    rect: [f64; 4],
    terrain: &dyn TerrainSampler,
    seam: &CoreSeam,
) {
    let verts = tri.map(|p| band_vertex_with_seam(p, cell, rect, terrain, seam));
    let mut edge_splits: [Vec<Vertex>; 3] = Default::default();
    let mut split_edges = 0usize;
    for k in 0..3 {
        let a = tri[k];
        let b = tri[(k + 1) % 3];
        if let Some((side, a_along, b_along)) = common_border_side(a, b, rect) {
            let pts = seam.points_between(cell, side, a_along, b_along);
            if !pts.is_empty() {
                split_edges += 1;
                edge_splits[k] = pts
                    .into_iter()
                    .map(|pos| {
                        let mut v = band_vertex(
                            Point2::new(f64::from(pos[0]), f64::from(pos[2])),
                            terrain,
                            rect,
                        );
                        v.pos = pos;
                        v
                    })
                    .collect();
            }
        }
    }
    if split_edges == 0 {
        mesh.push_tri(verts[0], verts[1], verts[2]);
        return;
    }
    if split_edges == 1 {
        let e = edge_splits.iter().position(|s| !s.is_empty()).unwrap();
        let opp = verts[(e + 2) % 3];
        let mut prev = verts[e];
        for mid in edge_splits[e].iter().copied() {
            mesh.push_tri(opp, prev, mid);
            prev = mid;
        }
        mesh.push_tri(opp, prev, verts[(e + 1) % 3]);
        return;
    }
    // Two edges of the triangle lie on core-shared borders: fan from the triangle centroid so no
    // collinear boundary triangle is produced.
    let c_pt = Point2::new(
        (tri[0].x + tri[1].x + tri[2].x) / 3.0,
        (tri[0].z + tri[1].z + tri[2].z) / 3.0,
    );
    let centre = band_vertex(c_pt, terrain, rect);
    let mut ring = Vec::new();
    for k in 0..3 {
        ring.push(verts[k]);
        ring.extend_from_slice(&edge_splits[k]);
    }
    for k in 0..ring.len() {
        mesh.push_tri(centre, ring[k], ring[(k + 1) % ring.len()]);
    }
}

/// Caída del faldón que cierra la junta entre la banda fina y la loseta gruesa, en metros.
const BAND_SKIRT_M: f64 = 1.5;

fn shape_bounds(shape: &BandShape) -> (f64, f64, f64, f64) {
    let mut b = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    let m = if shape.triangle { 3 } else { 4 };
    for p in &shape.corners[..m] {
        b.0 = b.0.min(p.x);
        b.1 = b.1.min(p.z);
        b.2 = b.2.max(p.x);
        b.3 = b.3.max(p.z);
    }
    b
}

/// Resta una forma convexa de un polígono convexo: los trozos de fuera van a `out`.
fn subtract_convex(poly: &[Point2], shape: &BandShape, out: &mut Vec<Vec<Point2>>) {
    let m = if shape.triangle { 3 } else { 4 };
    let mut rem = poly.to_vec();
    let mut local_out: Vec<Vec<Point2>> = Vec::new();
    for k in 0..m {
        let a = shape.corners[k];
        let b = shape.corners[(k + 1) % m];
        let len = a.dist(b);
        if len <= 1e-9 {
            continue;
        }
        let mut all_out = true;
        let mut all_in = true;
        for v in &rem {
            let d = (b - a).cross(*v - a) / len;
            if d > 1e-5 {
                all_out = false;
            }
            if d < -1e-5 {
                all_in = false;
            }
        }
        if all_out {
            out.push(poly.to_vec());
            return;
        }
        if all_in {
            continue;
        }
        let outside = clip_halfplane(&rem, a, b, len, false);
        if outside.len() >= 3 && signed_area(&outside).abs() > 1e-9 {
            local_out.push(outside);
        }
        rem = clip_halfplane(&rem, a, b, len, true);
        if rem.len() < 3 {
            out.push(poly.to_vec());
            return;
        }
    }
    if signed_area(&rem).abs() <= 1e-9 {
        out.push(poly.to_vec());
        return;
    }
    out.extend(local_out);
}

/// Recorta un polígono por una recta: se queda con el lado positivo o con el negativo.
fn clip_halfplane(poly: &[Point2], a: Point2, b: Point2, len: f64, keep_positive: bool) -> Vec<Point2> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    let n = poly.len();
    if n == 0 {
        return out;
    }
    for i in 0..n {
        let va = poly[i];
        let vb = poly[(i + 1) % n];
        let da = (b - a).cross(va - a) / len;
        let db = (b - a).cross(vb - a) / len;
        let in_a = if keep_positive { da >= -1e-9 } else { da <= 1e-9 };
        let in_b = if keep_positive { db >= -1e-9 } else { db <= 1e-9 };
        match (in_a, in_b) {
            (true, true) => out.push(vb),
            (true, false) | (false, true) => {
                let den = da - db;
                if den.abs() > 1e-12 {
                    let t = (da / den).clamp(0.0, 1.0);
                    out.push(va.lerp(vb, t));
                }
                if in_b {
                    out.push(vb);
                }
            }
            (false, false) => {}
        }
    }
    out
}

fn barycentric(a: Point2, b: Point2, c: Point2, u: f64, v: f64) -> Point2 {
    let w = (1.0 - u - v).max(0.0);
    Point2::new(a.x * w + b.x * u + c.x * v, a.z * w + b.z * u + c.z * v)
}

fn band_vertex(p: Point2, terrain: &dyn TerrainSampler, rect: [f64; 4]) -> Vertex {
    let h = terrain.sample_height(p.x, p.z);
    let e = 1.0;
    let hx = terrain.sample_height(p.x + e, p.z) - terrain.sample_height(p.x - e, p.z);
    let hz = terrain.sample_height(p.x, p.z + e) - terrain.sample_height(p.x, p.z - e);
    let n = [-hx / (2.0 * e), 1.0, -hz / (2.0 * e)];
    let len = (n[0] * n[0] + 1.0 + n[2] * n[2]).sqrt().max(1e-6);
    Vertex {
        pos: [p.x as f32, h as f32, p.z as f32],
        normal: [(n[0] / len) as f32, (1.0 / len) as f32, (n[2] / len) as f32],
        uv: crate::mesh_gen::terrain_uv(rect, p.x, p.z),
    }
}

/// Malla de la banda para una celda: el terreno estampado con la foto, o el fondo de grava de un
/// cauce seco.
fn band_mesh(cell: (i32, i32), gravel_bed: bool) -> MeshData {
    if gravel_bed {
        MeshData::new(
            format!("1GRAVEL_tile_{}_{}", cell.0, cell.1),
            "gravel",
            SurfaceKind::Gravel,
            MeshMaterial::Gravel,
            true,
        )
    } else {
        MeshData::new(
            mid_tile_name(cell),
            "grass",
            SurfaceKind::Grass,
            MeshMaterial::Grass,
            true,
        )
    }
}

/// La malla de la banda de una celda, creada la primera vez que hace falta.
fn band_mesh_entry(
    meshes: &mut BTreeMap<((i32, i32), bool), MeshData>,
    cell: (i32, i32),
    gravel_bed: bool,
) -> &mut MeshData {
    meshes
        .entry((cell, gravel_bed))
        .or_insert_with(|| band_mesh(cell, gravel_bed))
}

fn cell_rect(cell: (i32, i32), cell_size_m: f64) -> [f64; 4] {
    let cs = cell_size_m.max(10.0);
    [
        f64::from(cell.0) * cs,
        f64::from(cell.1) * cs,
        f64::from(cell.0 + 1) * cs,
        f64::from(cell.1 + 1) * cs,
    ]
}

fn centroid_cell(points: &[Point2], cell_size_m: f64) -> (i32, i32) {
    let cs = cell_size_m.max(10.0);
    let n = points.len() as f64;
    let cx = (points.iter().map(|p| p.x).sum::<f64>() / n / cs).floor() as i32;
    let cz = (points.iter().map(|p| p.z).sum::<f64>() / n / cs).floor() as i32;
    (cx, cz)
}

fn mid_tile_name(cell: (i32, i32)) -> String {
    format!("1GRASS_tile_{}_{}", cell.0, cell.1)
}

/// Desplazamiento de las dos orillas en la estación `i`, con la bisectriz de la curva.
///
/// La normal de un tramo sirve para él solo; en una curva, el tramo siguiente arranca con otra
/// normal y entre las dos queda una cuña sin agua en el lado exterior. La bisectriz alargada por
/// `1/cos` cierra la junta: los dos tramos comparten la misma orilla.
fn bank_offsets(stations: &[Station], i: usize, half: f64) -> (Point2, Point2) {
    let n = stations.len();
    let dir_prev = if i > 0 {
        (stations[i].p - stations[i - 1].p).normalized()
    } else {
        (stations[1].p - stations[0].p).normalized()
    };
    let dir_next = if i + 1 < n {
        (stations[i + 1].p - stations[i].p).normalized()
    } else {
        dir_prev
    };
    let n_prev = dir_prev.perp();
    let n_next = dir_next.perp();
    let sum = n_prev + n_next;
    let len = (sum.x * sum.x + sum.z * sum.z).sqrt();
    if len < 1e-6 {
        // Vuelta cerrada: no hay bisectriz que valga, se queda con la normal del tramo.
        return (n_prev.scale(half), n_prev.scale(-half));
    }
    let miter = sum.scale(1.0 / len);
    let cos = if miter.dot(n_prev).abs() > 1e-6 {
        miter.dot(n_prev)
    } else {
        1.0
    };
    // Un codo cerrado estira la orilla e metros; más de cuatro veces el ancho ya es una esquina.
    let stretch = (1.0 / cos).clamp(1.0, 4.0);
    (miter.scale(half * stretch), miter.scale(-half * stretch))
}

/// Vértice de la lámina: plano, mirando arriba, con UV en metros de mundo.
fn sheet_vertex(p: Point2, level: f64, uv_tile: f64) -> Vertex {
    Vertex {
        pos: [p.x as f32, level as f32, p.z as f32],
        normal: [0.0, 1.0, 0.0],
        uv: [(p.x / uv_tile) as f32, (p.z / uv_tile) as f32],
    }
}

/// Va juntando los triángulos de una lámina en una malla por celda de escena.
struct SheetBuilder {
    cell_m: f64,
    name_prefix: String,
}

impl SheetBuilder {
    fn new(cell_m: f64, name_prefix: String) -> Self {
        Self {
            cell_m: cell_m.max(10.0),
            name_prefix,
        }
    }

    fn push_quad(
        &mut self,
        quad: [Vertex; 4],
        sheets: &mut BTreeMap<(i32, i32), MeshData>,
    ) {
        let cx = ((quad.iter().map(|v| v.pos[0]).sum::<f32>() / 4.0) as f64 / self.cell_m).floor()
            as i32;
        let cz = ((quad.iter().map(|v| v.pos[2]).sum::<f32>() / 4.0) as f64 / self.cell_m).floor()
            as i32;
        let name = format!("{}_{cx}_{cz}", self.name_prefix);
        let mesh = sheets.entry((cx, cz)).or_insert_with(|| {
            MeshData::new(
                name,
                "water",
                SurfaceKind::Water,
                MeshMaterial::Water,
                false,
            )
        });
        mesh.push_quad(quad[0], quad[1], quad[2], quad[3]);
    }

    fn push_tri(
        &mut self,
        tri: [Vertex; 3],
        sheets: &mut BTreeMap<(i32, i32), MeshData>,
    ) {
        let cx = ((tri.iter().map(|v| v.pos[0]).sum::<f32>() / 3.0) as f64 / self.cell_m).floor()
            as i32;
        let cz = ((tri.iter().map(|v| v.pos[2]).sum::<f32>() / 3.0) as f64 / self.cell_m).floor()
            as i32;
        let name = format!("{}_{cx}_{cz}", self.name_prefix);
        let mesh = sheets.entry((cx, cz)).or_insert_with(|| {
            MeshData::new(
                name,
                "water",
                SurfaceKind::Water,
                MeshMaterial::Water,
                false,
            )
        });
        mesh.push_tri(tri[0], tri[1], tri[2]);
    }
}

/// Estaciones del eje de un cauce con su cota de lámina.
///
/// Los puntos se ordenan de aguas arriba a aguas abajo (se da la vuelta a la línea si el terreno
/// sube en el orden de OSM), se remuestrean cada pocos metros y la cota baja siempre, estación a
/// estación: se queda con el terreno más bajo de su ventana y se le resta el resguardo de la
/// orilla. La lámina sigue así el declive del cauce, sin tramos llanos ni escalones que el coche
/// encuentre en una junta.
///
/// La lámina queda además por debajo de las dos orillas y del firme de la calzada que bordea el
/// cauce: una calle en desmonte deja el MDT por encima del asfalto y el agua se veía sobre él.
fn reach_stations(
    points: &[Point2],
    wet_half: f64,
    drop_m: f64,
    terrain: &dyn TerrainSampler,
    deck: &dyn Fn(f64, f64) -> Option<(f64, f64)>,
) -> Option<Vec<Station>> {
    let mut line = dedup_points(points);
    if line.len() < 2 {
        return None;
    }
    let first = terrain.sample_height(line[0].x, line[0].z);
    let last = terrain.sample_height(line[line.len() - 1].x, line[line.len() - 1].z);
    if !first.is_finite() || !last.is_finite() {
        return None;
    }
    // Downstream is where the ground is lower; OSM does not guarantee the drawing direction.
    if last > first {
        line.reverse();
    }
    let densified = densify(&line, STATION_STEP_M);
    let raw: Vec<f64> = densified
        .iter()
        .map(|p| terrain.sample_height(p.x, p.z) - FREEBOARD_M)
        .collect();
    let mut stations = Vec::with_capacity(densified.len());
    let mut running = f64::INFINITY;
    for (i, p) in densified.iter().enumerate() {
        let lo = raw[i.saturating_sub(1)];
        let hi = raw[(i + 1).min(raw.len() - 1)];
        // The water cannot sit above the lowest bank of its window, and it never climbs.
        let mut local = raw[i].min(lo).min(hi).min(running);
        let normal = station_normal(&densified, i);
        let mut sample_bank_and_road = |pt: Point2| {
            let center = terrain.sample_height(pt.x, pt.z);
            if center.is_finite() {
                local = local.min(center - FREEBOARD_M);
            }
            // A street running along the bank keeps its verge up to the water: the sheet stays
            // there where it was, or the verge would cover it. A road over the middle of the
            // channel is a crossing, not a street alongside.
            let on_road = |x: f64, z: f64, reach: f64| deck(x, z).is_some_and(|(_, gap)| gap <= reach);
            let street_alongside = !on_road(pt.x, pt.z, 0.0)
                && [-1.0, 1.0].iter().any(|side| {
                    let d = (wet_half + 1.0) * side;
                    on_road(pt.x + normal.x * d, pt.z + normal.z * d, STREET_ALONGSIDE_M)
                });
            for side in [-1.0, 1.0] {
                for sample in BANK_SAMPLES_M {
                    let d = wet_half + sample;
                    let x = pt.x + normal.x * side * d;
                    let z = pt.z + normal.z * side * d;
                    let bank = terrain.sample_height(x, z);
                    if bank.is_finite() {
                        local = local.min(bank - FREEBOARD_M);
                    }
                }
                // The banks have to stand well over the water, or the sheet reads as a strip
                // of the meadow. Measured past the slope of the bank: where the model already
                // has a channel, its top is out there and nothing more is dug.
                let d = wet_half + BANK_RUN_M + 1.0;
                let top = terrain
                    .sample_height(pt.x + normal.x * side * d, pt.z + normal.z * side * d);
                if top.is_finite() && !street_alongside {
                    local = local.min(top - drop_m);
                }
            }
            // La calzada que pasa al lado manda sobre la cota del agua. Se mira también en los dos
            // bordes de la lámina: una calle de 6 m cabe justo al lado del cauce.
            for side in [-1.0, 0.0, 1.0] {
                let d = (wet_half + 1.0) * side;
                if let Some((road_y, _)) = deck(pt.x + normal.x * d, pt.z + normal.z * d) {
                    if road_y.is_finite() {
                        local = local.min(road_y - ROAD_CLEARANCE_M);
                    }
                }
            }
        };
        sample_bank_and_road(*p);
        if i + 1 < densified.len() {
            sample_bank_and_road(p.lerp(densified[i + 1], 0.5));
        }
        running = local;
        stations.push(Station { p: *p, level: local });
    }
    Some(stations)
}

/// Normal en XZ de la estación `i`, por la bisectriz de sus vecinas.
fn station_normal(points: &[Point2], i: usize) -> Point2 {
    let a = points[i.saturating_sub(1)];
    let b = points[(i + 1).min(points.len() - 1)];
    let dir = (b - a).normalized();
    if dir.x.is_finite() && dir.z.is_finite() && (dir.x != 0.0 || dir.z != 0.0) {
        dir.perp()
    } else {
        Point2::new(1.0, 0.0)
    }
}

/// Estaciones del eje de una acequia, con la cota del campo que pisa cada una.
///
/// Una acequia no lleva cota de agua de cauce: es un canal construido que sigue el terreno. La
/// cota baja siempre aguas abajo para que el agua corra, y se queda con el terreno más bajo de su
/// ventana para que el canal pueda hundirse en él sin colgarse en un lomo del MDT.
fn ditch_stations(points: &[Point2], terrain: &dyn TerrainSampler) -> Option<Vec<Station>> {
    let mut line = dedup_points(points);
    if line.len() < 2 {
        return None;
    }
    let first = terrain.sample_height(line[0].x, line[0].z);
    let last = terrain.sample_height(line[line.len() - 1].x, line[line.len() - 1].z);
    if !first.is_finite() || !last.is_finite() {
        return None;
    }
    // Downstream is where the ground is lower; OSM does not guarantee the drawing direction.
    if last > first {
        line.reverse();
    }
    let densified = densify(&line, STATION_STEP_M);
    let raw: Vec<f64> = densified
        .iter()
        .map(|p| terrain.sample_height(p.x, p.z))
        .collect();
    let mut stations = Vec::with_capacity(densified.len());
    let mut running = f64::INFINITY;
    for (i, p) in densified.iter().enumerate() {
        let lo = raw[i.saturating_sub(1)];
        let hi = raw[(i + 1).min(raw.len() - 1)];
        let local = raw[i].min(lo).min(hi).min(running);
        if !local.is_finite() {
            return None;
        }
        running = local;
        stations.push(Station { p: *p, level: local });
    }
    Some(stations)
}

/// Cota y contorno de un lago: la lámina va a la cota más baja de su orilla, y el terreno baja
/// por dentro para que no asome.
fn lake_plan(input: &LakeInput, terrain: &dyn TerrainSampler) -> Option<Lake> {
    let mut polygon = dedup_points(&input.polygon);
    if polygon.len() >= 2 && polygon[0].dist(polygon[polygon.len() - 1]) < 1e-3 {
        polygon.pop();
    }
    if polygon.len() < 3 {
        return None;
    }
    let mut min_level = f64::INFINITY;
    for p in &polygon {
        min_level = min_level.min(terrain.sample_height(p.x, p.z));
    }
    if !min_level.is_finite() {
        return None;
    }
    let mut min = Point2::new(f64::INFINITY, f64::INFINITY);
    let mut max = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in &polygon {
        min = Point2::new(min.x.min(p.x), min.z.min(p.z));
        max = Point2::new(max.x.max(p.x), max.z.max(p.z));
    }
    Some(Lake {
        id: input.id,
        polygon,
        level: min_level - FREEBOARD_M,
        min,
        max,
    })
}

/// Quita puntos repetidos y los que están prácticamente encima del anterior.
fn dedup_points(points: &[Point2]) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(points.len());
    for p in points {
        if out.last().is_none_or(|last| last.dist(*p) > 0.5) {
            out.push(*p);
        }
    }
    out
}

/// Remuestrea la línea para que no queden tramos más largos que `step` metros.
fn densify(points: &[Point2], step: f64) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(points.len());
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let len = a.dist(b);
        let parts = ((len / step).ceil() as usize).max(1);
        for k in 0..parts {
            out.push(a.lerp(b, k as f64 / parts as f64));
        }
    }
    if let Some(last) = points.last() {
        out.push(*last);
    }
    out
}

/// Distancia de un punto a un segmento y parámetro `t` del punto más próximo.
fn point_segment_distance(x: f64, z: f64, a: Point2, b: Point2) -> (f64, f64) {
    let abx = b.x - a.x;
    let abz = b.z - a.z;
    let len2 = abx * abx + abz * abz;
    if len2 < 1e-12 {
        let dx = x - a.x;
        let dz = z - a.z;
        return ((dx * dx + dz * dz).sqrt(), 0.0);
    }
    let t = (((x - a.x) * abx + (z - a.z) * abz) / len2).clamp(0.0, 1.0);
    let px = a.x + abx * t;
    let pz = a.z + abz * t;
    let dx = x - px;
    let dz = z - pz;
    ((dx * dx + dz * dz).sqrt(), t)
}

/// Si el segmento `a-b` pasa a menos de `radius` del rectángulo dado.
fn segment_near_box(a: Point2, b: Point2, x0: f64, z0: f64, x1: f64, z1: f64, radius: f64) -> bool {
    if a.x.max(b.x) < x0 - radius
        || a.x.min(b.x) > x1 + radius
        || a.z.max(b.z) < z0 - radius
        || a.z.min(b.z) > z1 + radius
    {
        return false;
    }
    // Sample the segment: a channel is a few tens of metres wide, so a 2 m sampling is enough
    // to know whether it crosses the tile band.
    let len = a.dist(b);
    let steps = ((len / 2.0).ceil() as usize).max(1);
    (0..=steps).any(|k| {
        let p = a.lerp(b, k as f64 / steps as f64);
        p.x >= x0 - radius && p.x <= x1 + radius && p.z >= z0 - radius && p.z <= z1 + radius
    })
}

/// Si `(x, z)` cae dentro del anillo (rayo hacia +X).
pub fn point_in_ring(x: f64, z: f64, ring: &[Point2]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, zi) = (ring[i].x, ring[i].z);
        let (xj, zj) = (ring[j].x, ring[j].z);
        if (zi > z) != (zj > z) {
            let x_cross = xi + (z - zi) * (xj - xi) / (zj - zi);
            if x < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Distancia de un punto al borde del anillo.
fn distance_to_ring(x: f64, z: f64, ring: &[Point2]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    let mut j = n - 1;
    for i in 0..n {
        let (d, _) = point_segment_distance(x, z, ring[j], ring[i]);
        best = best.min(d);
        j = i;
    }
    best
}

/// Triangula un anillo simple en el plano XZ por orejas.
fn triangulate(polygon: &[Point2]) -> Vec<[usize; 3]> {
    let n = polygon.len();
    if n < 3 {
        return Vec::new();
    }
    let mut remaining: Vec<usize> = (0..n).collect();
    if signed_area(polygon) < 0.0 {
        remaining.reverse();
    }
    let mut out = Vec::with_capacity(n - 2);
    let mut guard = 0;
    while remaining.len() > 3 && guard < n * n {
        guard += 1;
        let count = remaining.len();
        let mut ear_found = false;
        for k in 0..count {
            let i0 = remaining[(k + count - 1) % count];
            let i1 = remaining[k];
            let i2 = remaining[(k + 1) % count];
            let (a, b, c) = (polygon[i0], polygon[i1], polygon[i2]);
            if (b - a).cross(c - b) <= 1e-9 {
                continue;
            }
            let mut contains_other = false;
            for &v in &remaining {
                if v == i0 || v == i1 || v == i2 {
                    continue;
                }
                if point_in_triangle(polygon[v], a, b, c) {
                    contains_other = true;
                    break;
                }
            }
            if contains_other {
                continue;
            }
            out.push([i0, i1, i2]);
            remaining.remove(k);
            ear_found = true;
            break;
        }
        if !ear_found {
            break;
        }
    }
    if remaining.len() == 3 {
        out.push([remaining[0], remaining[1], remaining[2]]);
    }
    out
}

fn signed_area(polygon: &[Point2]) -> f64 {
    let n = polygon.len();
    let mut area = 0.0;
    for i in 0..n {
        let a = polygon[i];
        let b = polygon[(i + 1) % n];
        area += a.x * b.z - b.x * a.z;
    }
    area * 0.5
}

fn point_in_triangle(p: Point2, a: Point2, b: Point2, c: Point2) -> bool {
    let d1 = (b - a).cross(p - a);
    let d2 = (c - b).cross(p - b);
    let d3 = (a - c).cross(p - c);
    let has_neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let has_pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(has_neg && has_pos)
}

#[cfg(test)]
mod bank_tests {
    use super::*;
    use crate::types::WaterwayInput;

    struct Ground(fn(f64) -> f64);
    impl TerrainSampler for Ground {
        fn sample_height(&self, _x: f64, z: f64) -> f64 {
            (self.0)(z)
        }
    }

    fn sheet_level(kind: WaterwayKind, ground: &Ground) -> f64 {
        let input = WaterInput {
            waterways: vec![WaterwayInput {
                id: 1,
                kind,
                width_m: Some(8.0),
                points: vec![Point2::new(0.0, 0.0), Point2::new(100.0, 0.0)],
                dry: false,
                ditch: false,
            }],
            lakes: Vec::new(),
        };
        WaterPlan::build(&input, ground).level_at(50.0, 0.0).expect("a sheet")
    }

    #[test]
    fn a_river_across_a_flat_meadow_runs_well_below_its_banks() {
        let flat = Ground(|_| 10.0);
        assert!((sheet_level(WaterwayKind::River, &flat) - 8.7).abs() < 1e-6);
        assert!((sheet_level(WaterwayKind::Stream, &flat) - 9.4).abs() < 1e-6);
    }

    #[test]
    fn a_channel_already_in_the_terrain_is_not_dug_again() {
        // A bed 3 m deep and 12 m across: its top is where the banks are measured.
        let channel = Ground(|z| if z.abs() < 6.0 { 7.0 } else { 10.0 });
        assert!((sheet_level(WaterwayKind::River, &channel) - 6.7).abs() < 1e-6);
    }
}
