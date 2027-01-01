// SPDX-License-Identifier: AGPL-3.0-or-later

//! El ancho del firme medido en la foto aérea: cuándo se cree la medida y cuándo no.
//!
//! La foto dibuja la carretera como una banda de brillo parecido sobre el terreno de al lado, y el
//! detector lee los bordes de esa banda. Todo se prueba con una foto sintética dibujada aquí: una
//! carretera recta de un ancho conocido, con su arcén, su aparcamiento y su terreno, de modo que la
//! medida que sale se puede comparar con la que se metió.

use terracorsa_core_geo::LocalProjection;
use terracorsa_pipeline::marking_detect::PhotoSampler;
use terracorsa_pipeline::paved_width::{
    apply_measured_widths, measure_paved_width_on_track, paved_extent_m, MeasuredWidth,
    MAX_PAVED_M, MIN_PAVED_M, PROFILE_HALF_SPAN_M, PROFILE_STEP_M,
};
use terracorsa_road_solver::{
    BridgeStructure, HighwayKind, Point2, RoadGraph, RoadInput, RoadSurfaceType, SolvedTrack,
    StreetAnnotations, TrackMode,
};

/// Origin of the synthetic corridor: a neutral spot, no real place.
const ORIGIN: (f64, f64) = (40.0, 0.0);

fn proj() -> LocalProjection {
    LocalProjection::new(ORIGIN.0, ORIGIN.1).expect("projection")
}

/// A straight road of `width_m` of asphalt along `+x`, `length_m` long.
fn road(width_m: Option<f32>, length_m: f64) -> RoadInput {
    road_of(HighwayKind::Secondary, 2, width_m, length_m)
}

fn road_of(kind: HighwayKind, lanes: u8, width_m: Option<f32>, length_m: f64) -> RoadInput {
    RoadInput {
        id: 1,
        name: Some("Carretera de prueba".to_string()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes,
        width_m,
        oneway: false,
        bridge: false,
        bridge_structure: BridgeStructure::Unspecified,
        tunnel: false,
        layer: 0,
        node_ids: vec![1, 2],
        points: vec![Point2::new(0.0, 0.0), Point2::new(length_m, 0.0)],
    }
}

fn solved(graph: &RoadGraph) -> SolvedTrack {
    graph.solve_mode(&TrackMode::FreeRoam).expect("solve")
}

/// A photograph of a road `paved_m` wide over ground: the asphalt is a bright grey band and the
/// ground a dark one, which is what the flight shows on a dry hillside.
struct PaintedRoad {
    paved_m: f64,
    ground: u8,
    asphalt: u8,
    /// Lateral offset of the axis in the photograph: the map is not always drawn on the middle.
    offset_m: f64,
    /// A paved slab the size of a car park beside the road: `(from_s, to_s, side, reach_m)`, with
    /// `side` at `+1` on the right of the axis and `-1` on the left.
    slab: Option<(f64, f64, f64, f64)>,
}

impl PaintedRoad {
    fn new(paved_m: f64, ground: u8, asphalt: u8, offset_m: f64) -> Self {
        Self {
            paved_m,
            ground,
            asphalt,
            offset_m,
            slab: None,
        }
    }

    fn with_slab(mut self, from_s: f64, to_s: f64, side: f64, reach_m: f64) -> Self {
        self.slab = Some((from_s, to_s, side, reach_m));
        self
    }
}

impl PhotoSampler for PaintedRoad {
    fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
        let [x, z] = proj().project(lat, lon);
        let lateral = (z - self.offset_m).abs();
        let mut paved = lateral <= self.paved_m * 0.5;
        if let Some((from_s, to_s, side, reach_m)) = self.slab {
            // The slab sits on one side of the road and shares its brightness: from the axis to
            // `reach_m` outwards.
            if x >= from_s && x <= to_s && (z - self.offset_m) * side >= 0.0 && lateral <= reach_m {
                paved = true;
            }
        }
        let value = if paved { self.asphalt } else { self.ground };
        Some([value, value, value])
    }
}

/// A photograph that shows nothing: the tiles never arrived.
struct NoPhoto;

impl PhotoSampler for NoPhoto {
    fn sample_lat_lon(&self, _lat: f64, _lon: f64) -> Option<[u8; 3]> {
        None
    }
}

fn measured(photo: &PaintedRoad) -> Vec<MeasuredWidth> {
    let graph = RoadGraph::from_roads(&[road(None, 600.0)]).expect("graph");
    let track = solved(&graph);
    measure_paved_width_on_track(&track, &graph, &proj(), photo)
}

#[test]
fn a_wide_road_on_the_photo_comes_out_as_wide() {
    // Diez metros de asfalto en la foto: la medida sale a diez, no a los 6,5 m de la clase.
    let found = measured(&PaintedRoad::new(10.0, 80, 200, 0.0));
    let way = found.first().expect("una medida por vía");
    assert!(
        (way.width_m() - 10.0).abs() <= 0.4,
        "la foto muestra 10 m y se miden {:.2} m",
        way.width_m()
    );
    assert!(way.stations >= 50, "{} estaciones", way.stations);
}

#[test]
fn the_band_is_read_relative_to_the_road_and_not_by_an_absolute_brightness() {
    // La misma carretera sobre terreno claro y asfalto oscuro: el detector no depende de cuál de
    // los dos es más brillante.
    for (label, photo) in [
        ("claro", PaintedRoad::new(9.0, 70, 210, 0.0)),
        ("oscuro", PaintedRoad::new(9.0, 215, 60, 0.0)),
    ] {
        let found = measured(&photo);
        let way = found.first().expect("una medida por vía");
        assert!(
            (way.width_m() - 9.0).abs() <= 0.4,
            "asfalto {label}: se miden {:.2} m de 9",
            way.width_m()
        );
    }
}

#[test]
fn an_axis_drawn_off_the_middle_of_the_asphalt_still_measures_the_whole_road() {
    // El eje de OSM puede ir medio metro a un lado del centro del firme: el ancho total no cambia.
    let found = measured(&PaintedRoad::new(9.0, 80, 200, 0.8));
    let way = found.first().expect("una medida por vía");
    assert!(
        (way.width_m() - 9.0).abs() <= 0.6,
        "con el eje desplazado se miden {:.2} m de 9",
        way.width_m()
    );
}

/// The photograph reads the pale gravel shoulder beside the tarmac as asphalt: on dry ground the
/// two are within the same twenty luma units, and a car park beside the road is the same tarmac.
/// Both are taken off the measurement: the stations that see them are dropped against the median
/// of their own way, side by side.
#[test]
fn a_car_park_beside_the_road_keeps_the_width_of_the_road() {
    let photo = PaintedRoad::new(6.0, 80, 200, 0.0).with_slab(250.0, 400.0, 1.0, 11.0);
    let found = measured(&photo);
    let way = found.first().expect("una medida por vía");
    assert!(
        (way.width_m() - 6.0).abs() <= 0.6,
        "un aparcamiento de 150 m no ensancha la carretera: {:.2} m",
        way.width_m()
    );
    for (label, side) in [("izquierda", way.left_m), ("derecha", way.right_m)] {
        assert!(
            (side - 3.0).abs() <= 0.4,
            "el lado {label} sigue en su mitad de calzada: {side:.2} m"
        );
    }
}

/// A station whose band runs off the end of the profile is not a road: there is nothing beside it
/// to end the band, only ground as bright as the tarmac.
#[test]
fn a_band_that_never_ends_inside_the_profile_reads_nothing() {
    let samples = ((2.0 * PROFILE_HALF_SPAN_M / PROFILE_STEP_M) as usize) + 1;
    let centre = samples / 2;
    // Terreno claro y firme casi tan claro: la banda no se acaba dentro del perfil.
    let mut pale_field = vec![Some(185.0); samples];
    for v in &mut pale_field[centre - 10..=centre + 10] {
        *v = Some(200.0);
    }
    assert_eq!(paved_extent_m(&pale_field), None);
    // Y una carretera dibujada en medio, sí: aquí la banda es oscura sobre terreno claro.
    let mut band = vec![Some(200.0); samples];
    let half = (8.0 * 0.5 / PROFILE_STEP_M) as usize;
    for v in &mut band[centre - half..=centre + half] {
        *v = Some(60.0);
    }
    let (left, right) = paved_extent_m(&band).expect("la banda se ve");
    assert!(
        ((right - left) - 8.0).abs() <= 0.3,
        "banda de {:.2} m",
        right - left
    );
}

#[test]
fn no_photograph_measures_nothing() {
    // Sin foto no hay medida: la pista se queda con el ancho que dice el mapa.
    let graph = RoadGraph::from_roads(&[road(None, 600.0)]).expect("graph");
    let track = solved(&graph);
    let found = measure_paved_width_on_track(&track, &graph, &proj(), &NoPhoto);
    assert!(found.is_empty(), "{found:?}");
}

/// A lateral profile of `width_m` of bright asphalt over dark ground, centred on the axis.
fn band_profile(width_m: f64) -> Vec<Option<f32>> {
    let samples = ((2.0 * PROFILE_HALF_SPAN_M / PROFILE_STEP_M) as usize) + 1;
    let mut luma = vec![Some(90.0); samples];
    let centre = samples / 2;
    let half = (width_m * 0.5 / PROFILE_STEP_M) as usize;
    for v in &mut luma[centre - half..=centre + half] {
        *v = Some(200.0);
    }
    luma
}

#[test]
fn a_station_with_no_band_gives_no_extent() {
    // Un perfil plano (una foto en gris, o el terreno sin carretera) no tiene borde que medir.
    let flat = vec![Some(120.0); 401];
    assert_eq!(paved_extent_m(&flat), None);
    // Y una carretera dibujada, sí.
    let (left, right) = paved_extent_m(&band_profile(9.0)).expect("la banda se ve");
    assert!(
        ((right - left) - 9.0).abs() <= 0.3,
        "banda de {:.2} m",
        right - left
    );
    // Una banda que no llega al ancho mínimo de una calzada no es una carretera.
    assert_eq!(paved_extent_m(&band_profile(MIN_PAVED_M - 1.5)), None);
    // Ni una más ancha que cualquier calzada única: eso son dos vías o un cruce.
    assert_eq!(paved_extent_m(&band_profile(MAX_PAVED_M + 2.0)), None);
}

/// Environment of a way the photo can move: graph, solved track and the street annotations.
fn scene(kind: HighwayKind, lanes: u8, width_m: Option<f32>) -> (RoadGraph, SolvedTrack, StreetAnnotations)
{
    let graph = RoadGraph::from_roads(&[road_of(kind, lanes, width_m, 600.0)]).expect("graph");
    let track = solved(&graph);
    (graph, track, StreetAnnotations::default())
}

fn measurement(width_m: f64, stations: usize) -> MeasuredWidth {
    MeasuredWidth {
        way_id: 1,
        name: Some("Carretera de prueba".to_string()),
        left_m: width_m * 0.5,
        right_m: width_m * 0.5,
        stations,
        spread_m: 0.5,
        read_stations: stations,
    }
}

#[test]
fn the_measurement_narrows_a_road_as_well_as_widening_it() {
    // La clase dice 6,5 m y la foto lee 7,6: la carretera toma la foto.
    let (mut graph, mut track, mut street) = scene(HighwayKind::Secondary, 2, None);
    let before = graph.edges[0].width_m;
    assert_eq!(before, 6.5);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(7.6, 60)],
        &|_p| false,
    );
    assert_eq!(applied.len(), 1, "la medida se aplica");
    assert!((graph.edges[0].width_m - 7.6).abs() < 1e-4);
    assert!(
        (graph.edges[0].shoulder_m - 0.5).abs() < 1e-4,
        "dos carriles de 3,30 m y 0,50 m de arcén: {:.2} m",
        graph.edges[0].shoulder_m
    );
    for sample in &track.centerline {
        assert!((sample.width_m - graph.edges[0].width_m).abs() < 1e-4);
    }

    // Y al revés: la foto lee más de medio metro menos que la clase y la carretera se estrecha.
    let (mut graph, mut track, mut street) = scene(HighwayKind::Tertiary, 2, None);
    assert_eq!(graph.edges[0].width_m, 6.0);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(5.2, 60)],
        &|_p| false,
    );
    assert_eq!(applied.len(), 1, "una foto más estrecha también manda");
    assert!(
        (graph.edges[0].width_m - 5.5).abs() < 1e-4,
        "y aún así no baja del mínimo de su clase: {:.2} m",
        graph.edges[0].width_m
    );
    assert!(applied[0].bounded, "el mínimo de la clase es el que decide");

    // Medio metro de diferencia no es una medida: la carretera se queda como está.
    for width in [6.2, 7.0] {
        let (mut graph, mut track, mut street) = scene(HighwayKind::Secondary, 2, None);
        let applied = apply_measured_widths(
            &mut graph,
            &mut track,
            &mut street,
            &[measurement(width, 60)],
            &|_p| false,
        );
        assert!(
            applied.is_empty(),
            "{width} m contra los 6,5 de la clase no es una medida: {applied:?}"
        );
        assert!((graph.edges[0].width_m - 6.5).abs() < 1e-4);
    }
}

/// The photograph reads the pale shoulder as asphalt, so what it asks for is bounded by the class:
/// a two-lane tertiary is at most 7,50 m of tarmac, whatever the band says.
#[test]
fn the_class_bound_decides_the_width_the_photo_asks_for() {
    let (mut graph, mut track, mut street) = scene(HighwayKind::Tertiary, 2, None);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(11.5, 91)],
        &|_p| false,
    );
    assert_eq!(applied.len(), 1);
    let change = &applied[0];
    assert!(
        (change.applied_m - 7.5).abs() < 1e-4,
        "una terciaria de dos carriles no pasa de 7,50 m: {:.2}",
        change.applied_m
    );
    assert!(change.bounded, "el tope de la clase es el que decide");
    assert!((change.measured_m - 11.5).abs() < 1e-4);
    assert!((graph.edges[0].width_m - 7.5).abs() < 1e-4);

    // Y por abajo: una foto que lee 4,0 m en un camino no lo deja en un carril de 4 m.
    let (mut graph, mut track, mut street) = scene(HighwayKind::Unclassified, 1, None);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(4.0, 60)],
        &|_p| false,
    );
    assert_eq!(applied.len(), 1);
    assert!(
        (applied[0].applied_m - 5.0).abs() < 1e-4,
        "el mínimo de la clase manda: {:.2}",
        applied[0].applied_m
    );
    assert!(applied[0].bounded);
}

/// A `width` tag is a survey of its own: the photo only fills in where the map is silent.
#[test]
fn a_way_with_a_width_tag_is_not_remeasured() {
    let (mut graph, mut track, mut street) = scene(HighwayKind::Secondary, 2, Some(9.0));
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(6.0, 60)],
        &|_p| false,
    );
    assert!(applied.is_empty(), "la etiqueta de OSM manda: {applied:?}");
    assert!((graph.edges[0].width_m - 9.0).abs() < 1e-4);
}

#[test]
fn a_street_inside_a_village_keeps_the_width_its_facades_give_it() {
    // En el pueblo el ancho lo manda la fachada; la foto no lo toca.
    let (mut graph, mut track, mut street) = scene(HighwayKind::Secondary, 2, None);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(9.0, 60)],
        &|_p| true,
    );
    assert!(applied.is_empty(), "dentro del pueblo no se aplica");
    // Y una calle de la clase urbana tampoco, aunque el punto caiga fuera del polígono.
    let (mut graph, mut track, mut street) = scene(HighwayKind::Residential, 2, None);
    let applied = apply_measured_widths(
        &mut graph,
        &mut track,
        &mut street,
        &[measurement(9.0, 60)],
        &|_p| false,
    );
    assert!(applied.is_empty(), "una calle no se mide");
}

/// A photograph of a road whose asphalt changes width at `split_m`: the two halves are the same
/// road in the map, split in two unnamed ways.
struct StepRoad {
    near_m: f64,
    far_m: f64,
    split_m: f64,
}

impl PhotoSampler for StepRoad {
    fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
        let [x, _z] = proj().project(lat, lon);
        let paved_m = if x < self.split_m {
            self.near_m
        } else {
            self.far_m
        };
        let lateral = _z.abs();
        let value = if lateral <= paved_m * 0.5 { 200 } else { 80 };
        Some([value, value, value])
    }
}

#[test]
fn one_road_without_a_name_is_measured_once() {
    // Dos vías sin nombre que se relevan en un nudo donde no hay nada más: la foto lee 7,5 m en la
    // primera y 6,5 m en la segunda, que es el error de la foto y no un cambio de la carretera. La
    // carretera se mide una vez y las dos vías toman la misma medida.
    let mut first = road_of(HighwayKind::Secondary, 2, None, 600.0);
    first.name = None;
    first.node_ids = vec![1, 2];
    let mut second = road_of(HighwayKind::Secondary, 2, None, 600.0);
    second.id = 2;
    second.name = None;
    second.node_ids = vec![2, 3];
    second.points = vec![Point2::new(600.0, 0.0), Point2::new(1200.0, 0.0)];
    let graph = RoadGraph::from_roads(&[first, second]).expect("graph");
    let track = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                terracorsa_road_solver::StageWaypoint::Coord(Point2::new(0.0, 0.0)),
                terracorsa_road_solver::StageWaypoint::Coord(Point2::new(1200.0, 0.0)),
            ],
            split_count: 0,
        })
        .expect("solve");
    let photo = StepRoad {
        near_m: 7.5,
        far_m: 6.5,
        split_m: 600.0,
    };
    let found = measure_paved_width_on_track(&track, &graph, &proj(), &photo);
    assert_eq!(found.len(), 2, "una medida por vía");
    let widths: Vec<f64> = found.iter().map(|m| m.width_m()).collect();
    assert!(
        (widths[0] - widths[1]).abs() < 1e-6,
        "la misma carretera con dos anchos: {widths:?}"
    );
    assert!(
        (6.4..=7.6).contains(&widths[0]),
        "la medida de la carretera sale de sus vías y no de una: {:.2} m",
        widths[0]
    );
}
