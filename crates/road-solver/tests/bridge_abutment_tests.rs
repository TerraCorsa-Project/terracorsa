// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! El estribo de un puente: el firme del terraplén acaba en el estribo, no en el aire, y el tablero
//! apoya en una cara que llega al fondo del cauce con sus aletas por los lados.
//!
//! Las dos cosas se miden aquí sobre escenas de laboratorio: un puente recto sobre un barranco, con
//! su terraplén a cada lado. La primera se lee en el plan de la superficie (las bandas de firme que
//! dibuja el núcleo); la segunda, en las mallas del puente.

use terracorsa_road_solver::surface::plan::{
    build_plan, PlanConfig, PlanPoint, PlanWay, SurfaceClass,
};
use terracorsa_road_solver::{
    is_drivable_mesh_name, BridgeStructure, ElevationSolver, ElevationSolverConfig, GeneratedScene,
    HighwayKind, MeshData, MeshGenConfig, MeshGenerator, Point2, RoadGraph, RoadInput,
    RoadSurfaceType, StageWaypoint, TerrainSampler, TrackMode,
};

/// Un barranco recto: suelo a 100 m y el cauce a `100 - depth` entre `-half` y `+half` sobre el eje
/// x, con las laderas tendidas en los `slope` metros de cada orilla.
struct Gorge {
    /// Coordenada x del eje del cauce.
    centre: f64,
    half: f64,
    depth: f64,
    slope: f64,
}

impl TerrainSampler for Gorge {
    fn sample_height(&self, x: f64, _z: f64) -> f64 {
        let out = ((x - self.centre).abs() - self.half).max(0.0);
        let fall = (1.0 - out / self.slope.max(1e-6)).clamp(0.0, 1.0);
        100.0 - self.depth * fall
    }
}

// --------------------------------------------------------------- 1. el plan del firme

fn way(points: &[(f64, f64)], bridge: bool) -> PlanWay {
    PlanWay {
        points: points.iter().map(|(x, z)| [*x, *z]).collect::<Vec<PlanPoint>>(),
        heights: points.iter().map(|_| 100.0).collect(),
        footpath: false,
        kind: HighwayKind::Secondary,
        oneway: false,
        bridge,
        material: terracorsa_road_solver::MeshMaterial::Asphalt,
        on_route: true,
        carriageway_m: 6.0,
        shoulder_m: 1.0,
        verge_m: 3.0,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// Los extremos de las bandas de firme del terraplén que caen dentro del vano: lo que el terraplén
/// pisa del puente sin ser tablero. `across` limita la medida a la banda que queda a menos de esos
/// metros del eje, que es la calzada por la que se sale del estribo.
fn paving_over_the_span(
    plan: &terracorsa_road_solver::surface::plan::SurfacePlan,
    across: f64,
) -> f64 {
    let mut worst: f64 = 0.0;
    for shape in plan.carriageway.iter().chain(plan.shoulder.iter()) {
        for ring in shape {
            for p in ring {
                if p[0] > 0.05 && p[0] < 39.95 && p[1].abs() <= across {
                    worst = worst.max(p[0].min(39.95 - p[0]).min(4.0));
                }
            }
        }
    }
    worst
}

/// El firme de un terraplén que llega a un puente acaba en la línea del estribo: el casquete
/// redondo del extremo de la vía dejaba cuatro metros de arcén colgados sobre el cauce, con el
/// relleno y el estribo por detrás y nada debajo.
#[test]
fn the_paving_of_an_approach_stops_at_the_abutment() {
    let ways = [
        way(&[(-120.0, 0.0), (0.0, 0.0)], false),
        way(&[(0.0, 0.0), (40.0, 0.0)], true),
        way(&[(40.0, 0.0), (160.0, 0.0)], false),
    ];
    let plan = build_plan(&ways, &PlanConfig::default());
    assert!(!plan.deck.is_empty(), "el vano se dibuja como tablero");
    let inside = paving_over_the_span(&plan, f64::INFINITY);
    assert!(
        inside <= 0.05,
        "el firme del terraplén entra {inside:.2} m en el vano: tiene que acabar en el estribo"
    );

    // Y el tablero sigue pavimentado de un estribo al otro.
    let mut deck_x: f64 = f64::NEG_INFINITY;
    for shape in &plan.deck {
        for ring in shape {
            for p in ring {
                deck_x = deck_x.max(p[0]);
            }
        }
    }
    assert!(deck_x >= 39.0, "el tablero no llega al segundo estribo: {deck_x:.2}");
}

/// Un terraplén que llega al puente en curva —la carretera tuerce justo en el estribo— deja el
/// casquete redondo del extremo de través del tablero: son los metros de firme colgados sobre el
/// cauce que el audit mide como agujero. La banda tiene que acabar en la línea del estribo también
/// aquí.
///
/// La medida se toma en la calzada: con la vía entrando muy torcida, la esquina de su banda asoma
/// unos decímetros por el canto del tablero, donde va el pretil.
#[test]
fn a_bent_approach_does_not_pave_over_the_span_either() {
    for offset in [20.0_f64, 40.0, 80.0] {
        let ways = [
            way(&[(-120.0, -offset), (0.0, 0.0)], false),
            way(&[(0.0, 0.0), (40.0, 0.0)], true),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let inside = paving_over_the_span(&plan, f64::INFINITY);
        assert!(
            inside <= 0.05,
            "con {offset:.0} m de desvío el firme del terraplén entra {inside:.2} m en el vano"
        );
    }
}

// ---------------------------------------------------- 2. el estribo en las mallas del puente

fn bridge_over_a_gorge(id: u64, kind: HighwayKind, span_m: f64, structure: BridgeStructure) -> Vec<RoadInput> {
    let half = span_m * 0.5;
    let road = |id: u64, node_ids: Vec<u64>, points: Vec<(f64, f64)>, bridge: bool| RoadInput {
        id,
        name: Some("Camino".into()),
        kind,
        surface: RoadSurfaceType::Asphalt,
        lanes: 2,
        width_m: Some(6.0),
        oneway: false,
        bridge,
        bridge_structure: structure,
        tunnel: false,
        layer: if bridge { 1 } else { 0 },
        node_ids,
        points: points.into_iter().map(|(x, z)| Point2::new(x, z)).collect(),
    };
    vec![
        road(id * 10 + 1, vec![id * 100 + 1, id * 100 + 2], vec![(-half - 80.0, 0.0), (-half, 0.0)], false),
        road(id * 10 + 2, vec![id * 100 + 2, id * 100 + 3], vec![(-half, 0.0), (half, 0.0)], true),
        road(id * 10 + 3, vec![id * 100 + 3, id * 100 + 4], vec![(half, 0.0), (half + 80.0, 0.0)], false),
    ]
}

fn scene_of(roads: &[RoadInput], terrain: &dyn TerrainSampler) -> GeneratedScene {
    let graph = RoadGraph::from_roads(roads).expect("grafo");
    let solved = graph
        .solve_mode(&TrackMode::RallyStage {
            waypoints: vec![
                StageWaypoint::NodeId(roads[0].node_ids[0]),
                StageWaypoint::NodeId(roads[2].node_ids[1]),
            ],
            split_count: 0,
        })
        .expect("modo");
    let elevations = ElevationSolver::new(ElevationSolverConfig::default())
        .solve(&graph, terrain)
        .expect("cotas");
    MeshGenerator::new(MeshGenConfig {
        cell_size_m: 300.0,
        terrain_step_m: 5.0,
        ..MeshGenConfig::default()
    })
    .generate(&graph, &solved, &elevations, terrain, &[])
}

fn meshes<'a>(scene: &'a GeneratedScene, prefix: &str) -> Vec<&'a MeshData> {
    scene
        .chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter(|m| m.name.starts_with(prefix))
        .collect()
}

/// Los vértices de las mallas del estribo que caen en una ventana de la escena.
fn vertices_in<'a>(
    scene: &'a GeneratedScene,
    prefix: &str,
    x: (f64, f64),
    z: (f64, f64),
) -> Vec<[f32; 3]> {
    meshes(scene, prefix)
        .into_iter()
        .flat_map(|m| m.vertices.iter().map(|v| v.pos))
        .filter(|v| {
            let (px, pz) = (f64::from(v[0]), f64::from(v[2]));
            px >= x.0 && px <= x.1 && pz >= z.0 && pz <= z.1
        })
        .collect()
}

fn lowest(vertices: &[[f32; 3]]) -> f64 {
    vertices
        .iter()
        .map(|v| f64::from(v[1]))
        .fold(f64::INFINITY, f64::min)
}

fn highest(vertices: &[[f32; 3]]) -> f64 {
    vertices
        .iter()
        .map(|v| f64::from(v[1]))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// En el puente de sillería el estribo cierra el terraplén de un borde del firme al otro: los muros
/// de acompañamiento llegan al cauce por los lados, pero en medio de la calzada no había nada y el
/// firme acababa once metros sobre el agua. Se mide en la franja central del extremo, donde el muro
/// de fábrica no llega.
#[test]
fn the_abutment_of_a_stone_bridge_closes_the_end_across_the_road() {
    let span = 24.0;
    let roads = bridge_over_a_gorge(1, HighwayKind::Unclassified, span, BridgeStructure::Unspecified);
    let terrain = Gorge { centre: 0.0, half: span * 0.5, depth: 11.0, slope: 6.0 };
    let scene = scene_of(&roads, &terrain);
    let bed = terrain.sample_height(0.0, 0.0);
    for end in [-span * 0.5, span * 0.5] {
        let middle = vertices_in(&scene, "1WALL_bridge_stone_l_", (end - 0.4, end + 0.4), (-1.0, 1.0));
        assert!(
            !middle.is_empty(),
            "no hay cara de estribo en medio de la calzada en {end:.0} m"
        );
        let bottom = lowest(&middle);
        assert!(
            bottom <= bed + 0.6,
            "el estribo de {end:.0} m se queda a {bottom:.2} m y el cauce está a {bed:.2} m"
        );
    }
}

/// Y en el puente de losa el estribo baja al cauce con sus aletas por los dos lados de la calzada,
/// metidas en el terraplén.
#[test]
fn the_abutment_of_a_deck_bridge_closes_the_end_and_turns_into_wings() {
    let span = 60.0;
    let roads = bridge_over_a_gorge(2, HighwayKind::Primary, span, BridgeStructure::Deck);
    let terrain = Gorge { centre: 0.0, half: span * 0.5, depth: 12.0, slope: 8.0 };
    let scene = scene_of(&roads, &terrain);
    let bed = terrain.sample_height(0.0, 0.0);
    let prefix = "1WALL_bridge_abutment_";
    for end in [-span * 0.5, span * 0.5] {
        // La cara de medio a medio del extremo: el cajón de los estribos viejos queda 0,8 m a cada
        // lado y no entra en esta ventana.
        let middle = vertices_in(&scene, prefix, (end - 0.4, end + 0.4), (-1.0, 1.0));
        assert!(
            !middle.is_empty(),
            "no hay cara de estribo en medio de la calzada en {end:.0} m"
        );
        assert!(
            lowest(&middle) <= bed + 0.6,
            "el estribo de {end:.0} m no baja al cauce ({:.2} m sobre {bed:.2} m)",
            lowest(&middle)
        );
        // Las aletas corren hacia el terraplén por los dos lados del firme.
        let approach = if end < 0.0 {
            (end - 10.0, end - 2.0)
        } else {
            (end + 2.0, end + 10.0)
        };
        for (side, across) in [("izquierda", (-4.6_f64, -3.0)), ("derecha", (3.0, 4.6))] {
            let wing = vertices_in(&scene, prefix, approach, across);
            assert!(
                wing.len() >= 2,
                "no hay aleta {side} en el estribo de {end:.0} m"
            );
            assert!(
                highest(&wing) - lowest(&wing) > 0.2 && lowest(&wing) < 99.0,
                "la aleta {side} de {end:.0} m no baja del firme al suelo: de {:.2} a {:.2}",
                lowest(&wing),
                highest(&wing)
            );
        }
    }
}

// ------------------------------------------- 3. el firme de punta a punta, sin escalón

/// Walk of the centre line of a straight road with a bridge in the middle: the strip of the
/// bridge, at `-` the deck's half length to `+`.
const WALK_M: f64 = 30.0;

/// The bands a wheel may roll on. The verge beside the road is not one of them: a wheel that
/// finds no paving under it drops.
fn drivable_class(class: Option<SurfaceClass>) -> bool {
    matches!(
        class,
        Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder | SurfaceClass::Deck)
    )
}

/// The paving of an approach stops on the abutment line and the deck starts there: the plan has to
/// be continuous from one approach, across the deck, to the other, with no strip of verge between
/// them. The cut that keeps the round cap of the approach off the valley was laid on the wrong side
/// of the far abutment — `way_direction` already points into the way at both ends — and left a
/// trench as deep as the half width of the band plus half a metre, four and a half metres of a six
/// metre road, right where a car leaves the deck.
#[test]
fn the_paving_runs_from_the_approach_over_the_deck_and_out_again() {
    let span = 40.0;
    let ways = [
        way(&[(-120.0, 0.0), (0.0, 0.0)], false),
        way(&[(0.0, 0.0), (span, 0.0)], true),
        way(&[(span, 0.0), (160.0, 0.0)], false),
    ];
    let plan = build_plan(&ways, &PlanConfig::default());
    for offset in [0.0_f64, 1.5, -1.5, 3.0, -3.0] {
        let mut x = -WALK_M;
        while x <= span + WALK_M {
            let class = plan.class_at([x, offset]);
            assert!(
                drivable_class(class),
                "no paving under the wheel at {x:.2} m, {offset:.1} m aside: {class:?}"
            );
            x += 0.25;
        }
    }
}

/// Height of the first triangle a wheel ray cast straight down from above hits at `(x, z)`.
fn triangle_height_under(triangle: [[f32; 3]; 3], x: f64, z: f64) -> Option<f64> {
    let [a, b, c] = triangle.map(|v| v.map(f64::from));
    let determinant = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if determinant.abs() < 1e-9 {
        return None;
    }
    let l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / determinant;
    let l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / determinant;
    let l3 = 1.0 - l1 - l2;
    if l1 < -1e-6 || l2 < -1e-6 || l3 < -1e-6 {
        return None;
    }
    Some(l1 * a[1] + l2 * b[1] + l3 * c[1])
}

/// Highest drivable triangle of the paving under `(x, z)`: the surface a wheel ray cast down from
/// above would hit first, or `None` where the road has a hole.
fn wheel_height(meshes: &[MeshData], x: f64, z: f64) -> Option<f64> {
    let mut highest: Option<f64> = None;
    for mesh in meshes.iter().filter(|mesh| is_drivable_mesh_name(&mesh.name)) {
        for fan in mesh.indices.chunks_exact(3) {
            let triangle = [0, 1, 2].map(|k| mesh.vertices[fan[k] as usize].pos);
            let Some(y) = triangle_height_under(triangle, x, z) else {
                continue;
            };
            if highest.is_none_or(|best| y > best) {
                highest = Some(y);
            }
        }
    }
    highest
}

/// Side of the tile the surface core builds in the test, metres.
const TILE_M: f64 = 300.0;

/// The paving the surface core draws for the tile `(0, 0)` of `ways`: the asphalt and the deck of
/// the exported track, which are the core's triangles and not the old generator's own band.
fn core_paving(ways: &[PlanWay], terrain: &dyn TerrainSampler) -> Vec<MeshData> {
    use terracorsa_road_solver::surface::{
        heights::HeightConfig, mesh::MeshConfig, output::core_tile_with_paving_and_beds,
    };
    let plan = build_plan(ways, &PlanConfig::default());
    core_tile_with_paving_and_beds(
        &plan,
        ways,
        &[],
        terrain,
        (0, 0),
        TILE_M,
        &MeshConfig::default(),
        &HeightConfig::default(),
        &|_, _| false,
        None,
    )
    .meshes
}

/// A wheel down the centre line and at both wheel tracks of a bridge meets drivable ground from
/// thirty metres before the deck to thirty metres past it, and the surface it meets never jumps:
/// the approach and the deck are one road, and a car crossing either abutment runs over a joint,
/// not off a step.
///
/// The road runs along `x` at `z = 100` inside the tile, on ground that falls away ten metres over
/// the twenty metres of each abutment, so a sample with no paving under it finds nothing at all.
#[test]
fn a_wheel_ray_finds_road_from_the_approach_to_the_deck() {
    let (deck_start, deck_end) = (40.0, 80.0);
    let ways = [
        way(&[(-100.0, 100.0), (deck_start, 100.0)], false),
        way(&[(deck_start, 100.0), (deck_end, 100.0)], true),
        way(&[(deck_end, 100.0), (200.0, 100.0)], false),
    ];
    let terrain = Gorge {
        centre: deck_start + (deck_end - deck_start) * 0.5,
        half: (deck_end - deck_start) * 0.5,
        depth: 10.0,
        slope: 6.0,
    };
    let meshes = core_paving(&ways, &terrain);
    for offset in [0.0_f64, 1.5, -1.5] {
        let z = 100.0 + offset;
        let mut previous: Option<(f64, f64)> = None;
        let mut x = deck_start - WALK_M;
        while x <= deck_end + WALK_M {
            let y = wheel_height(&meshes, x, z);
            assert!(
                y.is_some(),
                "no drivable triangle under the wheel at {x:.2} m, {offset:+.1} m aside"
            );
            let y = y.unwrap_or_default();
            if let Some((previous_x, previous_y)) = previous {
                assert!(
                    (y - previous_y).abs() <= 0.05,
                    "the road steps {:.0} cm between {previous_x:.2} and {x:.2} m, {offset:+.1} m aside",
                    (y - previous_y).abs() * 100.0
                );
            }
            previous = Some((x, y));
            x += 0.25;
        }
    }
}




