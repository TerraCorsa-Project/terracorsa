// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Timing of the mesh, surface core, props and `.kn5` writing stages on a large synthetic stage,
//! with the same steps the pipeline runs (`run_solver_stage`, `apply_surface_core`, the props
//! builders and the exporter writer), so a change can be measured without building a real area.
//!
//! Every phase is also digested: the meshes, the props and trees, and the bytes of the `.kn5`
//! files that come out, so a change that moves a single coordinate or byte shows up here.
//!
//! `cargo test --release -p terracorsa-pipeline --lib mallas_largas -- --ignored --nocapture`

use std::time::Instant;

use terracorsa_road_solver::{
    surface::{
        heights::{adapt_verges, HeightConfig},
        output::{core_tile_prepared, CoreSeamBuilder, CoreTilePrep},
        plan::{build_plan, cut_paved_areas, extend_sidewalks_to_facades, PlanConfig},
    },
    ElevationSolution, ElevationSolver, ElevationSolverConfig, MeshGenerator, MeshGenConfig,
    RouteStrategy, SolvedModeKind, StageWaypoint, TrackMode, VergeConfig,
};

use super::bench_scene::BenchScene;
use super::*;

/// The scene is laid out around a neutral origin over open water-less ground, so no real place
/// name or coordinate ends up in the repository.
const ORIGIN_LAT: f64 = 40.0;
const ORIGIN_LON: f64 = 0.0;

/// The directory the writing phase fills while it is measured, under the system temp folder.
const KN5_DIR_NAME: &str = "terracorsa-bench-kn5";
/// The texture cache of the writing phase, kept between runs like the build cache it stands for.
const DDS_DIR_NAME: &str = "terracorsa-bench-dds";

/// What each phase of the stage cost, in milliseconds, plus the size of what it produced.
#[derive(Default)]
struct Timings {
    solve_ms: f64,
    plan_ms: f64,
    mesh_ms: f64,
    core_ms: f64,
    /// The plan of the core (its strokes, the sidewalk extension and the paved rings) and the
    /// tile loop that meshes it.
    core_plan_ms: f64,
    /// The sidewalk extension to the building façades, which walks every building of the box.
    core_facades_ms: f64,
    core_tiles_ms: f64,
    probe_ms: f64,
    sign_props_ms: f64,
    settle_ms: f64,
    lamps_ms: f64,
    trees_ms: f64,
    roads_ms: f64,
    poi_ms: f64,
    signals_ms: f64,
    clutter_ms: f64,
    surfaces_ms: f64,
    pack_ms: f64,
    write_ms: f64,
    core_tiles: usize,
    core_triangles: usize,
    chunks: usize,
    meshes: usize,
    vertices: usize,
    trees: usize,
    props: usize,
    signs: usize,
    clutter: usize,
    kn5_files: usize,
    kn5_bytes: u64,
}

impl Timings {
    /// The phase the build journals as "Núcleo": the surface core, plus the probe of the mesh it
    /// built, the signs placed against it and the props settled onto it.
    fn core_total_ms(&self) -> f64 {
        self.core_ms + self.probe_ms + self.sign_props_ms + self.settle_ms
    }

    /// The phase the build journals as "Props": lamps, trees and the road and sign work. The
    /// verge clutter is journaled apart (`Paisaje`) but costs the same kind of work, so it is
    /// reported next to it.
    fn props_total_ms(&self) -> f64 {
        self.lamps_ms + self.trees_ms + self.roads_ms + self.poi_ms + self.signals_ms
    }
}

/// A pass over the whole synthetic stage: the timings and one digest per output family.
struct Pass {
    timings: Timings,
    mesh_digest: String,
    props_digest: String,
    kn5_digest: String,
}

#[test]
#[ignore = "escena sintética grande: mide las fases de mallas, núcleo, props y escritura, no comprueba nada"]
fn mallas_largas_mide_las_fases() {
    let scene = BenchScene::build(ORIGIN_LAT, ORIGIN_LON);
    let kn5_dir = std::env::temp_dir().join(KN5_DIR_NAME);
    // The writing phase compresses its textures into a cache of its own, the way a build does;
    // the first run of a fresh folder is the cold one.
    terracorsa_ac_formats::set_disk_cache_dir(Some(std::env::temp_dir().join(DDS_DIR_NAME)));
    let runs = 2;
    for run in 0..runs {
        let pass = run_once(&scene, Some(&kn5_dir));
        let t = &pass.timings;
        println!(
            "run {run}: solver {:.0} ms · plan {:.0} ms · mallas {:.0} ms \\
             · núcleo {:.0} ms (malla {:.0} · sonda {:.0} · señales {:.0} · asentado {:.0}) \\
             · props {:.0} ms (farolas {:.0} · árboles {:.0} · viales {:.0} · señales {:.0} \\
             · semáforos {:.0}) · cuneta {:.0} ms",
            t.solve_ms,
            t.plan_ms,
            t.mesh_ms,
            t.core_total_ms(),
            t.core_ms,
            t.probe_ms,
            t.sign_props_ms,
            t.settle_ms,
            t.props_total_ms(),
            t.lamps_ms,
            t.trees_ms,
            t.roads_ms,
            t.poi_ms,
            t.signals_ms,
            t.clutter_ms,
        );
        println!(
            "run {run}: terreno {:.0} ms · paquete {:.0} ms · escritura {:.0} ms \\
             · núcleo malla: plan {:.0} ms · fachadas {:.0} ms · losetas {:.0} ms",
            t.surfaces_ms,
            t.pack_ms,
            t.write_ms,
            t.core_plan_ms,
            t.core_facades_ms,
            t.core_tiles_ms,
        );
        println!(
            "run {run}: {} losetas core, {} triángulos core, {} chunks, {} mallas, {} vértices \
             · {} árboles, {} props, {} señales, {} matas · {} archivos .kn5, {:.1} MB",
            t.core_tiles,
            t.core_triangles,
            t.chunks,
            t.meshes,
            t.vertices,
            t.trees,
            t.props,
            t.signs,
            t.clutter,
            t.kn5_files,
            t.kn5_bytes as f64 / 1_048_576.0,
        );
        println!(
            "run {run}: huella mallas {} · props {} · kn5 {}",
            pass.mesh_digest, pass.props_digest, pass.kn5_digest
        );
    }
    let _ = std::fs::remove_dir_all(&kn5_dir);
}

/// Prints the digest of the large stage's meshes, props and `.kn5` bytes, so two builds (before
/// and after a change) can be compared without keeping the scenes in memory.
#[test]
#[ignore = "escena sintética grande: imprime el resumen de sus mallas para comparar dos versiones"]
fn mallas_largas_imprime_huella() {
    let scene = BenchScene::build(ORIGIN_LAT, ORIGIN_LON);
    let pass = run_once(&scene, None);
    println!("huella mallas {}", pass.mesh_digest);
    println!("huella props {}", pass.props_digest);
}

/// FNV-1a accumulator, so every digest of this harness is the same flavour.
struct Fnv(u64);

impl Fnv {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    fn eat(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x100_0000_01b3);
        }
    }

    fn eat_u64(&mut self, value: u64) {
        self.eat(&value.to_le_bytes());
    }

    fn eat_f32(&mut self, value: f32) {
        self.eat(&value.to_bits().to_le_bytes());
    }

    fn hex(self) -> String {
        format!("{:016x}", self.0)
    }
}

/// FNV-1a over the scene's meshes in their emission order, so a change that alters a single
/// coordinate shows up as a different digest.
fn scene_digest(scene: &GeneratedScene) -> String {
    let mut hash = Fnv::new();
    hash.eat_u64(scene.chunks.len() as u64);
    for chunk in &scene.chunks {
        hash.eat_u64(chunk.cell_x as i64 as u64);
        hash.eat_u64(chunk.cell_z as i64 as u64);
        hash.eat_u64(chunk.meshes.len() as u64);
        for mesh in &chunk.meshes {
            hash.eat(mesh.name.as_bytes());
            hash.eat_u64(mesh.vertices.len() as u64);
            for v in &mesh.vertices {
                for c in v.pos.iter().chain(v.normal.iter()) {
                    hash.eat_f32(*c);
                }
                for c in &v.uv {
                    hash.eat_f32(*c);
                }
            }
            hash.eat_u64(mesh.indices.len() as u64);
            for i in &mesh.indices {
                hash.eat(&i.to_le_bytes());
            }
        }
    }
    hash.hex()
}

/// FNV-1a over the trees, props and verge clutter in placement order: what the props phase
/// decided, independent of the geometry the packer later draws for it.
fn props_digest(
    trees: &[TreePlacement],
    props: &[Prop],
    clutter: &[ground::ClutterPlacement],
) -> String {
    let mut hash = Fnv::new();
    hash.eat_u64(trees.len() as u64);
    for tree in trees {
        for c in tree.position {
            hash.eat_f32(c);
        }
        hash.eat_f32(tree.height_m);
        hash.eat_f32(tree.rotation_rad);
        hash.eat_f32(tree.lean_rad);
        hash.eat_f32(tree.lean_dir_rad);
        hash.eat_f32(tree.crown_scale);
        hash.eat_u64(u64::from(tree.variant));
        hash.eat_u64(u64::from(tree.near_route) | (u64::from(tree.trunk_collision) << 1));
        hash.eat(tree.species.log_name().as_bytes());
    }
    hash.eat_u64(props.len() as u64);
    for prop in props {
        for c in prop.base {
            hash.eat_f32(c);
        }
        for c in prop.facing {
            hash.eat_f32(c);
        }
        hash.eat(format!("{:?}", prop.kind).as_bytes());
    }
    hash.eat_u64(clutter.len() as u64);
    for piece in clutter {
        for c in piece.position {
            hash.eat_f32(c);
        }
        hash.eat(format!("{:?}", piece.kind).as_bytes());
        hash.eat_f32(piece.width_m);
        hash.eat_f32(piece.height_m);
        hash.eat_f32(piece.rotation_rad);
    }
    hash.hex()
}

/// FNV-1a over the files the writer produced, in the order they were written.
fn files_digest(files: &[PathBuf]) -> String {
    let mut hash = Fnv::new();
    for path in files {
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .unwrap_or_default();
        hash.eat(name.as_bytes());
        if let Ok(bytes) = std::fs::read(path) {
            hash.eat_u64(bytes.len() as u64);
            hash.eat(&bytes);
        }
    }
    hash.hex()
}

/// Nitidez del terreno y memoria de su foto en la escena sintética grande: metros por téxel por
/// bandas de distancia a la ruta, megabytes de DDS por kilómetro y el reparto de lados de textura.
#[test]
#[ignore = "escena sintética grande: mide la nitidez del terreno, no comprueba nada"]
fn mallas_largas_mide_la_nitidez_del_terreno() {
    let scene = BenchScene::build(ORIGIN_LAT, ORIGIN_LON);
    let prepared = prepare(&scene);
    let terrain_sampler = CoreGeoTerrainSampler(&scene.grid);
    let generated = generator(&prepared).generate(
        &prepared.graph,
        &prepared.solved,
        &prepared.elev_solution,
        &terrain_sampler,
        &prepared.buildings,
    );
    let proj = LocalProjection::new(ORIGIN_LAT, ORIGIN_LON).expect("proyección");
    let solved = prepared.solved;
    let route_points: Vec<Point2> = solved.centerline.iter().map(|sample| sample.pos).collect();
    let route_m = super::photo_sharpness::route_length_m(&route_points);
    let mut plans = super::plan_terrain_tiles(&generated, 600.0, &proj, &route_points);
    let density = super::photo_sharpness::measure_texel_density(&generated, &plans, &route_points);
    println!(
        "antes: cerca {:.3} m/téxel ({:.0} m²) · media {:.3} · lejos {:.3} · {} losetas · \
         {:.1} MB · {:.1} MB/km · ruta {:.2} km",
        density.near_m_per_texel,
        density.near_area_m2,
        density.mid_m_per_texel,
        density.far_m_per_texel,
        plans.len(),
        density.dds_bytes as f64 / (1024.0 * 1024.0),
        density.megabytes_per_km(),
        route_m / 1000.0
    );
    let budget = super::enforce_terrain_photo_budget(&mut plans, route_m);
    let after = super::photo_sharpness::measure_texel_density(&generated, &plans, &route_points);
    let mut sides: std::collections::BTreeMap<(u8, u32), usize> = Default::default();
    for plan in &plans {
        *sides
            .entry((plan.grid_level, plan.texture_side))
            .or_default() += 1;
    }
    println!(
        "después: cerca {:.3} m/téxel · media {:.3} · lejos {:.3} · {} losetas · {:.1} MB · \
         {:.1} MB/km · presupuesto {:.1} MB, {} losetas rebajadas",
        after.near_m_per_texel,
        after.mid_m_per_texel,
        after.far_m_per_texel,
        plans.len(),
        after.dds_bytes as f64 / (1024.0 * 1024.0),
        after.megabytes_per_km(),
        budget.budget_bytes as f64 / (1024.0 * 1024.0),
        budget.degraded
    );
    println!("nivel/lado: {sides:?}");
}

/// Everything the mesh stage needs, built the way `run_solver_stage` builds it.
struct Prepared {
    graph: RoadGraph,
    solved: SolvedTrack,
    elev_solution: ElevationSolution,
    buildings: Vec<BuildingInput>,
    street_annotations: StreetAnnotations,
    water_input: WaterInput,
    paved_inputs: Vec<PavedAreaInput>,
    plan_ways: Vec<PlanWay>,
    plan_buildings: Vec<Vec<[f64; 2]>>,
    mesh_config: MeshGenConfig,
}

fn prepare(scene: &BenchScene) -> Prepared {
    let terrain_sampler = CoreGeoTerrainSampler(&scene.grid);
    let roads = convert_roads(&scene.osm);
    let buildings = convert_buildings(&scene.osm);
    let street_annotations = convert_street_annotations(&scene.osm);
    let water_input = convert_water(&scene.osm, &scene.osm.urban_areas);
    let paved_inputs = convert_paved_areas(&scene.osm);

    let graph = RoadGraph::from_roads(&roads).expect("graph");
    let first = StageWaypoint::Coord(Point2::new(scene.route_ends[0][0], scene.route_ends[0][1]));
    let last = StageWaypoint::Coord(Point2::new(scene.route_ends[1][0], scene.route_ends[1][1]));
    let solved = graph
        .solve_mode_with_strategy(
            &TrackMode::RallyStage {
                waypoints: vec![first, last],
                split_count: 0,
            },
            RouteStrategy::FullRoad,
        )
        .expect("route");
    let mut elev_solver = ElevationSolver::new(ElevationSolverConfig::default())
        .with_water(water_input.clone());
    if !street_annotations.urban_areas.is_empty() {
        elev_solver = elev_solver.with_village_edges(village_edges(&graph, &street_annotations));
    }
    let mut elev_solution: ElevationSolution =
        elev_solver.solve(&graph, &terrain_sampler).expect("elev");
    terracorsa_road_solver::junction_grade::grade_joining_streets(
        &graph,
        &solved,
        &roundabout_ways(&graph, &street_annotations),
        &terrain_sampler,
        &mut elev_solution,
    );
    let reach = terracorsa_road_solver::reach_of(&solved, &[]);
    let plan_elevations = corridor_plan_elevations(&graph, &solved, &elev_solution, &reach);
    let mut plan_ways = surface_plan_ways(&graph, &plan_elevations, &solved, &street_annotations);
    clip_plan_to_full(&mut plan_ways, &reach);
    adapt_verges(&mut plan_ways, &terrain_sampler, &VergeConfig::default());
    let plan_buildings: Vec<Vec<[f64; 2]>> = buildings
        .iter()
        .map(|b| b.polygon.iter().map(|p| [p.x, p.z]).collect())
        .collect();
    let mesh_config = MeshGenConfig {
        cell_size_m: ResourceProfile::Medium.mesh_cell_size_m(),
        terrain_step_m: 4.0,
        ..MeshGenConfig::default()
    };
    Prepared {
        graph,
        solved,
        elev_solution,
        buildings,
        street_annotations,
        water_input,
        paved_inputs,
        plan_ways,
        plan_buildings,
        mesh_config,
    }
}

/// The generator of the scene, with the same attachments the pipeline gives it.
fn generator(prepared: &Prepared) -> MeshGenerator {
    MeshGenerator::new(prepared.mesh_config.clone())
        .with_street_annotations(prepared.street_annotations.clone())
        .with_water(prepared.water_input.clone())
        .with_paved_areas(prepared.paved_inputs.clone())
}

/// Runs every phase of the stage once, timing each one. `kn5_dir` decides whether the writing
/// phase runs: without it the pass stops before the `.kn5` files.
fn run_once(scene: &BenchScene, kn5_dir: Option<&Path>) -> Pass {
    let terrain_sampler = CoreGeoTerrainSampler(&scene.grid);
    let proj = LocalProjection::new(ORIGIN_LAT, ORIGIN_LON).expect("local projection");
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(ResourceProfile::Medium.worker_threads())
        .build()
        .expect("thread pool");
    let mut timings = Timings::default();

    let t = Instant::now();
    let mut prepared = prepare(scene);
    timings.solve_ms = elapsed_ms(t);

    let t = Instant::now();
    let mesh_generator = generator(&prepared);
    let mesh_config = prepared.mesh_config.clone();
    timings.plan_ms = elapsed_ms(t);

    let t = Instant::now();
    let mut generated = mesh_generator.generate(
        &prepared.graph,
        &prepared.solved,
        &prepared.elev_solution,
        &terrain_sampler,
        &prepared.buildings,
    );
    timings.mesh_ms = elapsed_ms(t);
    let mesh_digest = scene_digest(&generated);

    // Núcleo: the surface core replaces the ground and the road of every tile, and then the props
    // and the objects of the corridor are settled on the mesh it built.
    let t = Instant::now();
    let (core_tiles, core_triangles, islands, _seam) = measure_core(
        &mut generated,
        &mut prepared.plan_ways,
        &prepared.plan_buildings,
        &terrain_sampler,
        mesh_generator.paved_area_plan(),
        mesh_config.cell_size_m,
        &pool,
        &mut timings,
    );
    if let Some(plan) = mesh_generator.paved_area_plan() {
        plan.sink_ground_in_scene(&mut generated.chunks);
    }
    timings.core_ms = elapsed_ms(t);
    timings.core_tiles = core_tiles;
    timings.core_triangles = core_triangles;

    // Terreno: the surface grids the props are placed against. It is its own phase in the build,
    // so it is timed apart instead of being charged to the props.
    let t = Instant::now();
    let road_surface = RoadSurfaceGrid::from_scene(&generated);
    let ground = GroundSurfaceGrid::from_scene(&generated);
    timings.surfaces_ms = elapsed_ms(t);

    let t = Instant::now();
    let (mut street_lights, lamp_props) = build_street_lights(
        &scene.osm,
        &prepared.solved,
        &prepared.elev_solution,
        &terrain_sampler,
    );
    timings.lamps_ms = elapsed_ms(t);

    let route_field_points: Vec<[f64; 2]> = if prepared.solved.mode == SolvedModeKind::FreeRoam {
        scene
            .osm
            .ways
            .iter()
            .filter(|way| way.highway.is_drivable())
            .flat_map(|way| way.coords.iter().copied())
            .collect()
    } else {
        prepared
            .solved
            .centerline
            .iter()
            .map(|s| [s.pos.x, s.pos.z])
            .collect()
    };
    let route_field = forest::DistanceField::from_points(&route_field_points, 2_000.0, 32.0);

    let t = Instant::now();
    let trees = build_trees_with_density(
        &scene.osm,
        &prepared.solved,
        &prepared.buildings,
        &TreeSite {
            bbox: &scene.bbox,
            proj: &proj,
            road_surface: &road_surface,
            ground: &ground,
            forest: None,
            vegetation: None,
            route_field: route_field.as_ref(),
        },
        1.0,
    );
    timings.trees_ms = elapsed_ms(t);

    let t = Instant::now();
    let clutter = ground::build_clutter(
        &prepared.solved,
        &ground::ClutterSite {
            road_surface: &road_surface,
            ground: &ground,
            photo: None,
        },
        1.0,
    );
    timings.clutter_ms = elapsed_ms(t);

    let t = Instant::now();
    let driveable_roads = build_driveable_roads(
        &prepared.graph,
        &prepared.solved,
        &prepared.elev_solution,
        &terrain_sampler,
    );
    timings.roads_ms = elapsed_ms(t);

    let t = Instant::now();
    let poi_signs = build_poi_signs(
        &scene.osm,
        &prepared.graph,
        &prepared.solved,
        &prepared.elev_solution,
        &terrain_sampler,
        &driveable_roads,
    );
    timings.poi_ms = elapsed_ms(t);

    let mut props = lamp_props;
    let town_names = collect_town_names(&poi_signs);
    let board_signs = collect_board_signs(&poi_signs);
    let t = Instant::now();
    props.extend(build_traffic_signal_props(
        &scene.osm,
        &prepared.graph,
        &prepared.solved,
        &terrain_sampler,
    ));
    timings.signals_ms = elapsed_ms(t);

    // The rest of the core: the probe over the mesh the core built, the signs placed against it
    // and the props settled onto it. The build journals all of this under "Núcleo".
    let t = Instant::now();
    let core_probe = Some({
        let anchors = props
            .iter()
            .map(|p| (f64::from(p.base[0]), f64::from(p.base[2])))
            .chain(poi_signs.iter().map(|s| (f64::from(s.x), f64::from(s.z))))
            .collect::<Vec<_>>();
        let object_points = collect_scene_object_anchor_points(&generated);
        CoreSurfaceProbe::from_scene_with_reaches(
            &generated,
            &road_surface,
            anchors,
            object_points,
        )
    });
    timings.probe_ms = elapsed_ms(t);

    let t = Instant::now();
    props.extend(build_sign_props_with_core(
        &poi_signs,
        &scene.osm,
        &prepared.graph,
        &prepared.elev_solution,
        &prepared.solved,
        &terrain_sampler,
        &town_names,
        core_probe.as_ref(),
    ));
    timings.sign_props_ms = elapsed_ms(t);

    let t = Instant::now();
    if let Some(core) = core_probe.as_ref() {
        settle_props_on_core(&mut props, &mut street_lights, core, &islands);
        settle_scene_objects_on_core(&mut generated, core, Some(&ground));
    }
    timings.settle_ms = elapsed_ms(t);
    drop(core_probe);

    timings.trees = trees.len();
    timings.props = props.len();
    timings.signs = poi_signs.len();
    timings.clutter = clutter.len();
    for chunk in &generated.chunks {
        timings.meshes += chunk.meshes.len();
        timings.vertices += chunk.meshes.iter().map(|m| m.vertices.len()).sum::<usize>();
    }
    timings.chunks = generated.chunks.len();
    let props_hash = props_digest(&trees, &props, &clutter);

    // Empaquetado: the parent pipeline moves the meshes into the layer scenes of the profile.
    let t = Instant::now();
    let kn5_chunks = build_medium_layered_chunks(
        &pool,
        std::mem::take(&mut generated.chunks),
        &props,
        &trees,
        &clutter,
        &town_names,
        &board_signs,
    )
    .expect("kn5 chunks");
    timings.pack_ms = elapsed_ms(t);

    // Escritura: textures to DDS, then the node tree of every file, the way the exporter does it.
    let mut written: Vec<PathBuf> = Vec::new();
    let t = Instant::now();
    if let Some(dir) = kn5_dir {
        std::fs::create_dir_all(dir).expect("kn5 dir");
        if let Ok(entries) = std::fs::read_dir(dir) {
            for entry in entries.flatten() {
                let _ = std::fs::remove_file(entry.path());
            }
        }
        let pkg = TrackPackageInput {
            slug: "bench".to_string(),
            name: "Bench".to_string(),
            ..TrackPackageInput::default()
        };
        let spawns = TrackSpawns::default();
        for (idx, chunk) in kn5_chunks.into_iter().enumerate() {
            let filename = chunk.filename.clone();
            let scene = prepare_single_kn5_scene_consuming(&pkg, idx, chunk.scene, &spawns, false)
                .expect("escena .kn5");
            let path = dir.join(&filename);
            write_kn5_file(&scene, &path).expect("escritura .kn5");
            if let Ok(meta) = std::fs::metadata(&path) {
                timings.kn5_bytes += meta.len();
            }
            written.push(path);
        }
    }
    timings.write_ms = elapsed_ms(t);
    timings.kn5_files = written.len();
    let kn5_hash = if written.is_empty() {
        "sin escritura".to_string()
    } else {
        files_digest(&written)
    };

    Pass {
        timings,
        mesh_digest,
        props_digest: props_hash,
        kn5_digest: kn5_hash,
    }
}

fn elapsed_ms(start: Instant) -> f64 {
    start.elapsed().as_secs_f64() * 1000.0
}

/// The tile loop of `apply_surface_core`, without the parts that only depend on the markings.
#[allow(clippy::too_many_arguments)]
fn measure_core(
    scene: &mut GeneratedScene,
    plan_ways: &mut [PlanWay],
    plan_buildings: &[Vec<[f64; 2]>],
    ground: &CoreGeoTerrainSampler<'_>,
    paving: Option<PavedAreaPlan>,
    cell_size_m: f64,
    pool: &rayon::ThreadPool,
    timings: &mut Timings,
) -> (
    usize,
    usize,
    Vec<Vec<[f64; 2]>>,
    terracorsa_road_solver::surface::output::CoreSeam,
) {
    let t = Instant::now();
    let mut plan = build_plan(plan_ways, &PlanConfig::default());
    timings.core_plan_ms = elapsed_ms(t);
    let t = Instant::now();
    extend_sidewalks_to_facades(&mut plan, plan_ways, plan_buildings);
    timings.core_facades_ms = elapsed_ms(t);
    let t = Instant::now();
    let paving_plan = paving.filter(|p| p.len() > 0);
    if let Some(paving) = paving_plan.as_ref() {
        cut_paved_areas(&mut plan, paving.plan_shapes());
    }
    timings.core_plan_ms += elapsed_ms(t);
    let mut cells = BTreeMap::new();
    for (c, chunk) in scene.chunks.iter().enumerate() {
        for mesh in &chunk.meshes {
            if mesh.name.starts_with("1GRASS_tile_") {
                cells.entry((chunk.cell_x, chunk.cell_z)).or_insert(c);
            }
        }
    }
    let keys: Vec<(i32, i32)> = cells.keys().copied().collect();
    let river_lines = scene
        .water
        .as_ref()
        .map(|w| w.channel_lines())
        .unwrap_or_default();
    let carved = |x: f64, z: f64| {
        let y = ground.sample_height(x, z);
        scene.water.as_ref().map_or(y, |w| w.carve(x, z, y))
    };
    let gravel_bed = |x: f64, z: f64| scene.water.as_ref().is_some_and(|w| w.gravel_bed_at(x, z));
    let mesh_cfg = terracorsa_road_solver::surface::mesh::MeshConfig::default();
    let height_cfg = HeightConfig::default();
    let mut triangles = 0usize;
    let count = keys.len();
    let t = Instant::now();
    let prep = CoreTilePrep::new(plan_ways, &river_lines, &carved, &height_cfg);
    let seam = {
        use rayon::prelude::*;
        let mut builder = CoreSeamBuilder::new(keys.iter().copied(), cell_size_m);
        let tiles: Vec<_> = pool.install(|| {
            keys.par_iter()
                .map(|&cell| {
                    core_tile_prepared(
                        &plan,
                        plan_ways,
                        &prep,
                        &carved,
                        cell,
                        cell_size_m,
                        &mesh_cfg,
                        &height_cfg,
                        &gravel_bed,
                        paving_plan.as_ref(),
                        &terracorsa_road_solver::rock::RockZones::default(),
                    )
                })
                .collect()
        });
        for tile in tiles {
            builder.add_tile(&tile);
            triangles += tile.meshes.iter().map(|m| m.indices.len() / 3).sum::<usize>();
            // The engine drops the old ground and road of the tile and keeps the core meshes
            // in the chunk they belong to; the harness does the second half, so the writing
            // phase carries the core and its digest covers it.
            let chunk = cells[&tile.cell];
            scene.chunks[chunk].meshes.extend(tile.meshes);
        }
        builder.finish()
    };
    timings.core_tiles_ms = elapsed_ms(t);
    let islands = plan.traffic_islands(TRAFFIC_ISLAND_MAX_M2);
    let _ = SolvedModeKind::RallyStage;
    (count, triangles, islands, seam)
}
