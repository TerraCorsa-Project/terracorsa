// SPDX-License-Identifier: AGPL-3.0-or-later

mod args;
mod usage_en;

use args::{
    parse_args, resolve_build_args, usage_text, AuditArgs, BuildArgs, BuscarArgs, CliCommand,
    DemoArgs, DetectMarkingsArgs, EstimateArgs, Kn5Command, Kn5InfoArgs, Kn5CompareArgs,
    Kn5RenderArgs, HorizonArgs, RegionsArgs, RegionsCommand, RenderArgs, RouteArgs, TexturesArgs,
    TexturesCommand,
};
use terracorsa_pipeline::render::{
    core_preview, plan_window, render_plan, render_plan_mesh, render_views, route_cameras,
    RenderCamera, RenderInput,
};
use terracorsa_road_solver::surface::heights::{deck_heights, vertex_heights, HeightConfig};
use terracorsa_road_solver::surface::mesh::{triangulate, MeshConfig};
use terracorsa_road_solver::surface::plan::{build_plan, extend_sidewalks_to_facades, PlanConfig};
use std::io::Write;
use std::path::Path;
use std::process;
use std::sync::Arc;
use std::time::Instant;
use terracorsa_core_geo::providers::http::CurlHttpTransport;
use terracorsa_core_geo::providers::photos::{
    PhotoTextureCache, PhotoTextureDownloader, PHOTO_TEXTURES, TREE_TEXTURES,
};
use terracorsa_core_geo::providers::regions::{
    file_md5, human_bytes, unix_now, DownloadProgress, RegionCatalog, RegionDownloader, RegionInfo,
    RegionState, RegionStatus, RegionStore, REGION_FILTER_VERSION,
};
use terracorsa_core_geo::BoundingBox;
use terracorsa_pipeline::journal::byte_label;
use terracorsa_pipeline::share_code::{gpx_points, sample_trace, TrackCode, GPX_SAMPLE_SPACING_M};
use terracorsa_pipeline::{
    BuildRequest, OsmSource, PipelineRunner, ResourceEstimator, ResourceProfile, RouteProbeRequest,
    SimTarget, StageSearchRequest, TrackModeSpec,
};

fn main() {
    let cmd = match parse_args(std::env::args()) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Error: {e}\n");
            eprintln!("{}", usage_text(usage_en::speaks_spanish()));
            process::exit(2);
        }
    };

    match cmd {
        CliCommand::Help => {
            println!("{}", usage_text(usage_en::speaks_spanish()));
        }
        CliCommand::Estimate(est) => run_estimate(est),
        CliCommand::Build(bld) => run_build(bld),
        CliCommand::Buscar(buscar) => run_buscar(buscar),
        CliCommand::Route(route) => run_route(route),
        CliCommand::Render(render) => run_render(render),
        CliCommand::Demo(demo) => run_demo(demo),
        CliCommand::Regions(regions) => run_regions(regions),
        CliCommand::Textures(textures) => run_textures(textures),
        CliCommand::DetectMarkings(detect) => run_detect_markings(detect),
        CliCommand::Audit(audit) => run_audit(audit),
        CliCommand::Kn5(kn5) => run_kn5(kn5),
        CliCommand::Horizon(horizon) => run_horizon(horizon),
    }
}

/// `horizon`: paints the landscape rings from the driver's eye on a made-up relief and reports
/// what the far ring costs.
fn run_horizon(args: HorizonArgs) {
    let mut check = terracorsa_pipeline::horizon::HorizonCheck::new(args.shots);
    check.width = args.width;
    check.height = args.height;
    check.horizon_m = args.horizon_km * 1_000.0;
    check.headings = args.headings;
    check.fov_deg = args.fov_deg;
    let started = Instant::now();
    let report = match terracorsa_pipeline::horizon::run(&check) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("Error: {error}");
            process::exit(1);
        }
    };
    println!(
        "Landscape rings: {} tiles of the rest of the box ({} triangles) and {} tiles of horizon \
         out to {:.1} km ({} triangles), painted in {:.1} s",
        report.mid_tiles,
        report.mid_triangles,
        report.far_tiles,
        report.far_reach_km,
        report.far_triangles,
        started.elapsed().as_secs_f64()
    );
    println!(
        "  rings {} ms · made-up photos {} ms · paint {} ms · peak memory {:.0} MB",
        report.plan_ms, report.photo_ms, report.paint_ms, report.peak_ram_mb
    );
    println!(
        "  horizon photo: {} tiles, {:.1} MB before DDS · seam from above: {} sky pixels",
        report.far_tiles,
        report.far_photo_bytes as f64 / (1024.0 * 1024.0),
        report.seam_sky_pixels
    );
    for view in &report.views {
        println!(
            "  {} (heading {:.0}) -> {} : {} sky pixels, {} of them below the eye",
            view.name,
            view.heading_deg,
            view.path.display(),
            view.sky_pixels,
            view.sky_below_eye
        );
    }
}

/// `kn5 info`, `kn5 render` and `kn5 compare`: inspection of an exported track folder.
fn run_kn5(command: Kn5Command) {
    let started = Instant::now();
    match command {
        Kn5Command::Info(args) => run_kn5_info(args, started),
        Kn5Command::Render(args) => run_kn5_render(args, started),
        Kn5Command::Compare(args) => run_kn5_compare(args, started),
    }
}

fn load_kn5_track(path: &Path) -> terracorsa_pipeline::kn5tool::Track {
    match terracorsa_pipeline::kn5tool::load_track(path) {
        Ok(track) => track,
        Err(error) => {
            eprintln!("Cannot read {}: {error}", path.display());
            process::exit(1);
        }
    }
}

fn run_kn5_info(args: Kn5InfoArgs, started: Instant) {
    let track = load_kn5_track(&args.track);
    let report = match terracorsa_pipeline::kn5tool::info::info(&track) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("{error}");
            process::exit(1);
        }
    };
    if args.json {
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
    } else {
        print!("{}", terracorsa_pipeline::kn5tool::scan::info_text(&report));
        println!("\nLeído en {:.1} s", started.elapsed().as_secs_f32());
    }
}

fn run_kn5_render(args: Kn5RenderArgs, started: Instant) {
    let track = load_kn5_track(&args.track);
    let scene = match terracorsa_pipeline::kn5tool::scan::scan(&track) {
        Ok(scene) => scene,
        Err(error) => {
            eprintln!("{error}");
            process::exit(1);
        }
    };
    let options = terracorsa_pipeline::kn5tool::render::RenderOptions {
        out: args.out.clone(),
        along_ai: args.along_ai,
        cameras: args.cameras.clone(),
        top: args.top.clone(),
        size: (args.width, args.height),
    };
    let outcome = match terracorsa_pipeline::kn5tool::render::render(&track, &scene, &options) {
        Ok(outcome) => outcome,
        Err(error) => {
            eprintln!("{error}");
            process::exit(1);
        }
    };
    println!(
        "{} imagen(es) en {} ({:.1} s, {} triángulos pintados, {} mallas descartadas, {} texturas, {} MB, {} reducidas para que quepan todas)",
        outcome.images.len(),
        args.out.display(),
        started.elapsed().as_secs_f32(),
        outcome.painted_triangles,
        outcome.culled_meshes,
        outcome.textures,
        outcome.texture_bytes / (1 << 20),
        outcome.reduced_textures
    );
    for warning in &outcome.warnings {
        eprintln!("Aviso: {warning}");
    }
    println!(
        "El mapa de densidad colorea los metros por texel: azul 1 mm, verde 1 cm, amarillo 10 cm, rojo 1 m; negro es superficie sin textura."
    );
}

fn run_kn5_compare(args: Kn5CompareArgs, started: Instant) {
    let a = load_kn5_track(&args.a);
    let b = load_kn5_track(&args.b);
    let options = terracorsa_pipeline::kn5tool::compare::CompareOptions {
        out: args.out.clone(),
        stations: args.stations,
        size: (args.width, args.height),
    };
    let outcome = match terracorsa_pipeline::kn5tool::compare::compare(&a, &b, &options) {
        Ok(outcome) => outcome,
        Err(error) => {
            eprintln!("{error}");
            process::exit(1);
        }
    };
    let alignment = &outcome.alignment;
    match alignment.method {
        terracorsa_pipeline::kn5tool::align::AlignMethod::Icp => println!(
            "Misma carretera: residuo {:.2} m RMS ({:.2} % de la longitud), giro {:.2}°, escala {:.4}, altura {:.1} m{}",
            alignment.rms_m,
            alignment.relative * 100.0,
            alignment.transform.angle_deg(),
            alignment.transform.scale,
            alignment.transform.dy,
            if alignment.reversed { ", al revés" } else { "" }
        ),
        terracorsa_pipeline::kn5tool::align::AlignMethod::Fractions => println!(
            "No son la misma carretera (residuo {:.1} m): estaciones emparejadas por fracción de la longitud",
            alignment.rms_m
        ),
    }
    println!(
        "Informe: {}\nImágenes: {} ({:.1} s, {} triángulos pintados)",
        outcome.report.display(),
        outcome.images.len(),
        started.elapsed().as_secs_f32(),
        outcome.painted_triangles
    );
    for warning in &outcome.warnings {
        eprintln!("Aviso: {warning}");
    }
}

/// `audit --exam`: the faults a driver would see; exit code 2 when one stops the stage.
fn run_exam(args: &AuditArgs, started: Instant) {
    let shots = args.shots.as_deref().map(|dir| (dir, args.max_shots));
    let report = match terracorsa_pipeline::exam::examine(&args.track, shots) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("{error}");
            process::exit(1);
        }
    };
    if args.json {
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
    } else {
        print!("{}", report.page(60));
        println!("Hecho en {:.1} s.", started.elapsed().as_secs_f64());
    }
    if report.blocking > 0 {
        process::exit(2);
    }
}

fn run_audit(args: AuditArgs) {
    let started = Instant::now();
    if args.walk {
        match terracorsa_pipeline::walk_check::walk(&args.track) {
            Ok(report) => print!("{}", report.page(200)),
            Err(error) => {
                eprintln!("{error}");
                process::exit(1);
            }
        }
        return;
    }
    if args.exam {
        run_exam(&args, started);
        return;
    }
    if args.data {
        run_data_audit(&args, started);
        return;
    }
    let files = terracorsa_pipeline::audit::track_kn5_files(&args.track);
    if files.is_empty() {
        eprintln!(
            "No .kn5 found in {}: point audit at an exported track folder.",
            shown(&args.track)
        );
        process::exit(1);
    }
    // A stage can be exported as several files — one per cell, or the carriageway in one layer and
    // the ground beside it in another — so the road the line runs on is read from all of them. The
    // file `models.ini` plays the road from is the one the report names.
    let main = terracorsa_pipeline::audit::find_main_kn5(&args.track)
        .unwrap_or_else(|| files[0].clone());
    let ai_path = args.track.join("ai").join("fast_lane.ai");
    let ai = match terracorsa_ac_formats::read_ai_file(&ai_path) {
        Ok(ai) => ai,
        Err(error) => {
            eprintln!("Cannot read {}: {error}", shown(&ai_path));
            process::exit(1);
        }
    };
    let points: Vec<[f32; 3]> = ai.points.iter().map(|p| [p.x, p.y, p.z]).collect();
    // The road, the furniture and the ground are read in one walk over the files.
    let line = furniture_line(&args, &points);
    let mut reads = terracorsa_pipeline::audit_pass::read_track(
        &args.track,
        &files,
        terracorsa_pipeline::audit_pass::AuditSections {
            data: false,
            road: true,
            furniture: line.as_ref().map(|line| (line, furniture_corridor_m())),
            ground: args.ground,
        },
    );
    let road = match reads.road.take() {
        Some(Ok(road)) => road,
        Some(Err(error)) => {
            eprintln!("Cannot read the .kn5 of {}: {error}", shown(&args.track));
            process::exit(1);
        }
        None => terracorsa_pipeline::audit::RoadSurface::default(),
    };
    if road.triangle_count() == 0 {
        eprintln!(
            "The {} .kn5 of {} hold no drivable physics mesh (a name starting with a digit and the ROAD, DIRT, GRAVEL, SAND or PAVEMENT key).",
            files.len(),
            shown(&args.track)
        );
        process::exit(1);
    }

    let timer = terracorsa_pipeline::audit::PhaseTimer::start();
    let samples = terracorsa_pipeline::audit::sample_ai_line(
        &points,
        &road,
        terracorsa_pipeline::audit::SAMPLE_STEP_M,
    );
    let report = terracorsa_pipeline::audit::analyze(
        &samples,
        &terracorsa_pipeline::audit::AuditConfig::default(),
    );
    timer.lap("drivability: sampling and analysis");

    if let Some(path) = &args.csv {
        if let Err(error) = write_audit_csv(path, &samples) {
            eprintln!("Cannot write {}: {error}", shown(path));
            process::exit(1);
        }
    }
    if let Some(plan) = &args.plan {
        if let Err(error) = terracorsa_pipeline::audit::write_plan_png(
            &plan.out,
            &road,
            &samples,
            plan.x,
            plan.z,
            plan.radius,
            1000,
        ) {
            eprintln!("Cannot write {}: {error}", shown(&plan.out));
            process::exit(1);
        }
    }

    let (furniture, ground) = finish_optional_sections(&args, line.as_ref(), &mut reads);
    let draw = finish_draw_section(&args);
    if args.json {
        let mut document = serde_json::json!({
            "kn5": shown(&main),
            "kn5_files": files
                .iter()
                .map(shown)
                .collect::<Vec<String>>(),
            "ai_line": shown(&ai_path),
            "ai_points": points.len(),
            "road_triangles": road.triangle_count(),
            "report": report,
            "ground": ground,
        });
        if let Some(furniture) = &furniture {
            document["furniture"] = serde_json::to_value(furniture).unwrap_or_default();
        }
        if let Some(draw) = &draw {
            document["draw"] = serde_json::to_value(draw).unwrap_or_default();
        }
        println!("{}", serde_json::to_string_pretty(&document).unwrap());
    } else {
        print_audit_summary(&main, &files, &points, &road, &report);
        print_optional_sections(furniture.as_ref(), ground.as_ref(), draw.as_ref());
        println!("\nDone in {:.1} s.", started.elapsed().as_secs_f64());
    }
    if let Some(path) = &args.csv {
        println!("\nProfile written to {}", shown(path));
    }
    if let Some(plan) = &args.plan {
        println!("Plan written to {}", shown(&plan.out));
    }
}

/// A path as the audit shows it: the user's own folder becomes `~`, because people paste this
/// output in public reports and that folder carries their account name.
fn shown(path: impl AsRef<Path>) -> String {
    let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME"));
    shown_from(path.as_ref(), home.as_deref().map(Path::new))
}

fn shown_from(path: &Path, home: Option<&Path>) -> String {
    let text = path.display().to_string();
    let Some(home) = home.map(|home| home.display().to_string()) else {
        return text;
    };
    let unify = |text: &str| text.replace('\\', "/").to_ascii_lowercase();
    let home = unify(&home);
    let home = home.trim_end_matches('/');
    // The replacements keep every byte in its place, so an offset found in one is good in the other.
    match unify(&text).find(home) {
        Some(at) if !home.is_empty() => {
            let rest = &text[at + home.len()..];
            if rest.is_empty() || rest.starts_with(['/', '\\']) {
                format!("~{rest}")
            } else {
                text
            }
        }
        _ => text,
    }
}

#[cfg(test)]
mod shown_tests {
    use super::*;

    #[test]
    fn the_account_name_never_reaches_the_audit_output() {
        let home = Some(Path::new(r"C:\Users\someone"));
        let shown = |path: &str| shown_from(Path::new(path), home);
        assert_eq!(shown(r"C:\Users\someone\tracks\a"), r"~\tracks\a");
        assert_eq!(shown("c:/users/Someone/tracks/a"), "~/tracks/a");
        assert_eq!(shown(r"\\?\C:\Users\someone\a"), r"~\a");
        assert_eq!(shown(r"D:\games\a"), r"D:\games\a");
        assert_eq!(shown(r"C:\Users\someone2\a"), r"C:\Users\someone2\a");
        assert_eq!(shown_from(Path::new("a"), None), "a");
    }
}

fn print_optional_sections(
    furniture: Option<&terracorsa_pipeline::furniture::FurnitureReport>,
    ground: Option<&terracorsa_pipeline::ground::GroundReport>,
    draw: Option<&terracorsa_pipeline::draw_cost::DrawReport>,
) {
    if let Some(furniture) = furniture {
        print_furniture_summary(furniture);
    }
    if let Some(ground) = ground {
        print_ground_summary(ground);
    }
    if let Some(draw) = draw {
        print!("\n{}", terracorsa_pipeline::draw_cost::text(draw));
    }
}

/// `audit --draw`: the cost model of the frames along the AI line.
fn finish_draw_section(args: &AuditArgs) -> Option<terracorsa_pipeline::draw_cost::DrawReport> {
    if !args.draw {
        return None;
    }
    let track = load_kn5_track(&args.track);
    let timer = terracorsa_pipeline::audit::PhaseTimer::start();
    let report = match terracorsa_pipeline::draw_cost::measure(
        &track,
        &terracorsa_pipeline::draw_cost::DrawOptions::default(),
    ) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("Cannot model the frames of {}: {error}", shown(&args.track));
            process::exit(1);
        }
    };
    timer.lap("draw: modelling the frames");
    Some(report)
}

/// `audit --data`: the game-data checks over the same folder, followed by the `--furniture` and
/// `--ground` sections when they are asked for too.
fn run_data_audit(args: &AuditArgs, started: Instant) {
    let files = if args.furniture || args.ground {
        let files = terracorsa_pipeline::audit::track_kn5_files(&args.track);
        if files.is_empty() {
            eprintln!(
                "No .kn5 found in {}: point audit at an exported track folder.",
                shown(&args.track)
            );
            process::exit(1);
        }
        files
    } else {
        Vec::new()
    };
    let points: Vec<[f32; 3]> = if args.furniture {
        let ai_path = args.track.join("ai").join("fast_lane.ai");
        match terracorsa_ac_formats::read_ai_file(&ai_path) {
            Ok(ai) => ai.points.iter().map(|p| [p.x, p.y, p.z]).collect(),
            Err(error) => {
                eprintln!("Cannot read {}: {error}", shown(&ai_path));
                process::exit(1);
            }
        }
    } else {
        Vec::new()
    };
    // The data checks, the furniture and the ground are read in one walk over the files.
    let line = furniture_line(args, &points);
    let mut reads = terracorsa_pipeline::audit_pass::read_track(
        &args.track,
        &files,
        terracorsa_pipeline::audit_pass::AuditSections {
            data: true,
            road: false,
            furniture: line.as_ref().map(|line| (line, furniture_corridor_m())),
            ground: args.ground,
        },
    );
    let report = match reads
        .data
        .take()
        .unwrap_or_else(|| Err("the data checks did not run".to_string()))
    {
        Ok(report) => report,
        Err(error) => {
            eprintln!("Cannot audit {}: {error}", shown(&args.track));
            process::exit(1);
        }
    };
    let (furniture, ground) = finish_optional_sections(args, line.as_ref(), &mut reads);
    let draw = finish_draw_section(args);
    if args.json {
        let mut document = serde_json::json!({
            "track": shown(&args.track),
            "errors": report.errors(),
            "warnings": report.warnings(),
            "report": report,
        });
        if let Some(furniture) = &furniture {
            document["furniture"] = serde_json::to_value(furniture).unwrap_or_default();
        }
        if let Some(ground) = &ground {
            document["ground"] = serde_json::to_value(ground).unwrap_or_default();
        }
        if let Some(draw) = &draw {
            document["draw"] = serde_json::to_value(draw).unwrap_or_default();
        }
        println!("{}", serde_json::to_string_pretty(&document).unwrap());
        return;
    }
    print_data_audit_summary(&report);
    print_optional_sections(furniture.as_ref(), ground.as_ref(), draw.as_ref());
    println!("\nDone in {:.1} s.", started.elapsed().as_secs_f64());
}

fn print_data_audit_summary(report: &terracorsa_pipeline::data_audit::DataAuditReport) {
    use terracorsa_pipeline::data_audit::Severity;

    let summary = &report.summary;
    println!("=== TerraCorsa audit --data ===");
    println!(
        "{} .kn5 · {} meshes · {} surfaces defined, {} used",
        summary.kn5_files,
        summary.meshes,
        summary.surfaces_defined,
        summary.surfaces_used.len()
    );
    println!(
        "AI line {} points · {:.0} m · cameras {} · dummies {} · {} checks",
        summary.ai_points,
        summary.ai_length_m,
        summary.cameras,
        summary.dummies,
        summary.checks
    );
    if !summary.surfaces_used.is_empty() {
        println!("surfaces used: {}", summary.surfaces_used.join(", "));
    }
    for surface in &report.surfaces {
        let ext = surface
            .ext_surface_type
            .as_ref()
            .map(|ext| format!(" ext={ext}"))
            .unwrap_or_default();
        println!(
            "  {:>8}  grip {:.2}  damping {:.2}  sin {:.3}/{:.2} m  valid {}{ext}",
            surface.key,
            surface.friction,
            surface.damping,
            surface.sin_height,
            surface.sin_length,
            surface.is_valid_track
        );
    }
    let mut dummies: Vec<&String> = report.dummy_names.keys().collect();
    dummies.sort();
    if !dummies.is_empty() {
        let names: Vec<String> = dummies.iter().map(|name| (*name).clone()).collect();
        println!("dummies: {}", names.join(", "));
    }

    println!(
        "\n{} errors, {} warnings",
        report.errors(),
        report.warnings()
    );
    for severity in [Severity::Error, Severity::Warning] {
        for finding in report
            .findings
            .iter()
            .filter(|finding| finding.severity == severity)
        {
            println!(
                "  {} {:<28} {}: {}",
                severity.tag(),
                finding.rule,
                finding.area,
                finding.message
            );
        }
    }
}

fn write_audit_csv(path: &Path, samples: &[terracorsa_pipeline::audit::Sample]) -> std::io::Result<()> {    let mut out = std::io::BufWriter::new(std::fs::File::create(path)?);
    writeln!(out, "s,x,z,y_ai,y_road")?;
    for sample in samples {
        match sample.y_road {
            Some(road) => writeln!(
                out,
                "{:.0},{:.2},{:.2},{:.3},{:.3}",
                sample.s, sample.x, sample.z, sample.y_ai, road
            )?,
            None => writeln!(
                out,
                "{:.0},{:.2},{:.2},{:.3},",
                sample.s, sample.x, sample.z, sample.y_ai
            )?,
        }
    }
    out.flush()
}

fn print_audit_summary(
    main: &Path,
    files: &[std::path::PathBuf],
    points: &[[f32; 3]],
    road: &terracorsa_pipeline::audit::RoadSurface,
    report: &terracorsa_pipeline::audit::AuditReport,
) {
    use terracorsa_pipeline::audit::{Feature, KilometreRow};

    let _ = points;
    println!("=== TerraCorsa audit ===");
    if files.len() == 1 {
        println!(
            "{} · {} drivable triangles · {:.0} m",
            shown(main),
            road.triangle_count(),
            report.length_m
        );
    } else {
        // The road of a stage split into several files is the road of all of them, and saying how
        // many were read is what tells a full audit from one that found nothing to measure.
        println!(
            "{} .kn5 read as one scene (road from {}) · {} drivable triangles · {:.0} m",
            files.len(),
            shown(main),
            road.triangle_count(),
            report.length_m
        );
    }
    println!(
        "samples {} (1 m) · missing {} · road y {:.1}..{:.1} m",
        report.samples, report.missing, report.road_y_min, report.road_y_max
    );
    if report.missing > 0 {
        let spans: Vec<String> = report
            .missing_spans
            .iter()
            .map(|[from, to]| {
                if (to - from) < 1.0 {
                    format!("{from:.0} m")
                } else {
                    format!("{from:.0}..{to:.0} m")
                }
            })
            .collect();
        println!("  holes (no road under the AI line): {}", spans.join(", "));
    }
    println!(
        "high-pass |hp|: p50 {:.3} p95 {:.3} max {:.3} m",
        report.high_pass.p50, report.high_pass.p95, report.high_pass.max
    );
    println!(
        "|road - ai line|: p95 {:.2} max {:.2} m",
        report.delta_to_ai.p95, report.delta_to_ai.max
    );
    println!(
        "|dy| per metre (grade): p95 {:.3} max {:.3} m",
        report.grade.p95, report.grade.max
    );
    println!(
        "crest curvature over a {:.0} m half-window (unloads when -kappa > g/v^2):",
        report.curvature_half_window_m
    );
    for speed in &report.speeds {
        println!(
            "  {:>5.0} km/h  kappa < -{:.4}   road {:>5} samples   ai line {:>5} samples",
            speed.speed_kmh, speed.threshold, speed.road_samples, speed.ai_line_samples
        );
    }

    let print_features = |title: &str, features: &[Feature]| {
        if features.is_empty() {
            println!("\n{title}: none");
            return;
        }
        println!("\n{title} ({} groups, sharpest first):", features.len());
        println!("      at m     x         z      curvature   road-ai   span m");
        for feature in features {
            let delta = match feature.delta_m {
                Some(delta) => format!("{delta:+.3}"),
                None => "  -   ".to_string(),
            };
            println!(
                "  {:>7.0}  {:>8.0}  {:>8.0}  {:>10.4}  {:>8}  {:>6.0}",
                feature.s,
                feature.x,
                feature.z,
                feature.curvature,
                delta,
                feature.end_s - feature.start_s
            );
        }
    };
    print_features("crests", &report.crests);
    print_features("sags (compression)", &report.sags);

    if report.step_count == 0 {
        println!("\nsteps over 5 cm between samples: none");
    } else {
        println!(
            "\nsteps over 5 cm between samples (what the grade does not explain): {}",
            report.step_count
        );
        for step in &report.steps {
            println!(
                "  {:>7.0} m  ({:.0}, {:.0})  dy {:+.3} m  residual {:+.3} m",
                step.s, step.x, step.z, step.dy, step.residual
            );
        }
    }

    println!("\n km   hp_p95  crests@150  worst_curv   where(x,z)");
    for row in &report.per_km {
        let KilometreRow {
            km,
            high_pass_p95,
            crests_at_150,
            worst_curvature,
            x,
            z,
        } = *row;
        println!(
            "{km:>4}  {high_pass_p95:>6.3}  {crests_at_150:>10}  {worst_curvature:>10.4}   ({x:.0},{z:.0})"
        );
    }
}

/// Reads the furniture of the track folder and measures it against the norms.
/// The furniture line of the AI points, when `--furniture` asks for it and the line is long
/// enough; the reason it is not is said by [`finish_optional_sections`].
fn furniture_line(
    args: &AuditArgs,
    points: &[[f32; 3]],
) -> Option<terracorsa_pipeline::furniture::TrackLine> {
    use terracorsa_pipeline::furniture::{TrackLine, STATION_STEP_M};
    if !args.furniture {
        return None;
    }
    TrackLine::new(points, STATION_STEP_M)
}

/// What the walk read for `--furniture`: the scene is only kept within this distance of the line,
/// the terrain of a stage being mostly hillsides the audit never asks about.
fn furniture_corridor_m() -> f32 {
    terracorsa_pipeline::furniture::FURNITURE_REACH_M * 2.0
}

/// The `--furniture` and `--ground` sections from what the walk read, each `None` when it was not
/// asked for. They are independent of the main section, so `--data` and the drivability check
/// both carry them.
fn finish_optional_sections(
    args: &AuditArgs,
    line: Option<&terracorsa_pipeline::furniture::TrackLine>,
    reads: &mut terracorsa_pipeline::audit_pass::AuditReads,
) -> (
    Option<terracorsa_pipeline::furniture::FurnitureReport>,
    Option<terracorsa_pipeline::ground::GroundReport>,
) {
    let furniture = if args.furniture {
        let Some(line) = line else {
            eprintln!(
                "The AI line of {} is too short to audit its furniture.",
                shown(&args.track)
            );
            process::exit(1);
        };
        let scene = match reads.furniture.take() {
            Some(Ok(scene)) => scene,
            Some(Err(error)) => {
                eprintln!(
                    "Cannot read the furniture of {}: {error}",
                    shown(&args.track)
                );
                process::exit(1);
            }
            None => terracorsa_pipeline::furniture::FurnitureScene::default(),
        };
        let timer = terracorsa_pipeline::audit::PhaseTimer::start();
        let report = terracorsa_pipeline::furniture::audit_furniture_with_limit(
            &scene,
            line,
            args.limit_kmh,
        );
        timer.lap("furniture: checks");
        Some(report)
    } else {
        None
    };
    let ground = match reads.ground.take() {
        Some(Ok(report)) => Some(report),
        Some(Err(error)) => {
            eprintln!(
                "Cannot read the ground of {}: {error}",
                shown(&args.track)
            );
            process::exit(1);
        }
        None => None,
    };
    (furniture, ground)
}
fn print_furniture_summary(report: &terracorsa_pipeline::furniture::FurnitureReport) {
    use terracorsa_pipeline::furniture::{BendRow, FurnitureKilometreRow, Side, SideTotals};

    println!("\n=== mobiliario (reglas en docs/normas-carretera.md) ===");
    println!(
        "{:.0} m · {} estaciones de 1 m · suelo leído en {} celdas",
        report.length_m, report.stations, report.ground_cells
    );
    println!(
        "curvas medidas con el límite de {} km/h (--limit-kmh para el de la vía)",
        report.reference_kmh
    );
    if report.unpaved_m > 0.0 {
        println!(
            "{:.0} m de firme sin pavimentar: ni hito de arista ni curva al límite de la vía pavimentada (docs/normas-carretera.md §6)",
            report.unpaved_m
        );
    }
    let name = |side: Side| match side {
        Side::Left => "izquierdo",
        Side::Right => "derecho",
    };
    println!(
        "\n{:<10} {:>6} {:>8} {:>6} {:>6} {:>9} {:>9} {:>10}",
        "lado", "hitos", "sep.med", "p90", "huecos", "hueco máx", "bionda", "desniv.s/b"
    );
    for (index, totals) in report.sides.iter().enumerate() {
        let SideTotals {
            delineators,
            spacing_median_m,
            spacing_p90_m,
            longest_gap_m,
            gaps,
            guardrail_m,
            drop_without_barrier_m,
        } = *totals;
        println!(
            "{:<10} {:>6} {:>6.0} m {:>4.0} m {:>6} {:>7.0} m {:>7.0} m {:>8.0} m",
            name(side_of_index(index)),
            delineators,
            spacing_median_m,
            spacing_p90_m,
            gaps,
            longest_gap_m,
            guardrail_m,
            drop_without_barrier_m
        );
    }
    let bends = &report.bends;
    let without_panels = bends
        .iter()
        .filter(|bend| bend.panels_required > 0 && bend.panels == 0)
        .count();
    let sparse = bends
        .iter()
        .filter(|bend| bend.panels > 0 && bend.uncovered_m > 0.0)
        .count();
    let without_warning = bends
        .iter()
        .filter(|bend| bend.excluded.is_none() && bend.warning_before_m.is_none())
        .count();
    let excluded = |reason: &str| {
        bends
            .iter()
            .filter(|bend| bend.excluded.as_deref() == Some(reason))
            .count()
    };
    println!(
        "\ncurvas (radio ≤ {:.0} m): {} · sin panel {} · con un hueco de arco sin panel {} · sin P-13/P-14 {}",
        terracorsa_pipeline::sign_rules::SPAIN_SIGN_RULES
            .curve_radius_threshold_m(terracorsa_pipeline::sign_rules::SPAIN_SIGN_RULES.conventional_rural_kmh),
        bends.len(),
        without_panels,
        sparse,
        without_warning
    );
    println!(
        "sin mobiliario de curva por regla: {} en poblado · {} con señal oficial · {} curvas suaves para su velocidad",
        excluded("en poblado"),
        excluded("señal oficial"),
        excluded("curva suave para su velocidad")
    );
    let without_return = bends
        .iter()
        .filter(|bend| bend.warning_before_m.is_some() && bend.return_warning_before_m.is_none())
        .count();
    if without_return > 0 {
        println!(
            "avisos para el sentido contrario: {without_return} curva(s) con P-13/P-14 del sentido de la ruta y sin el del otro sentido"
        );
    }
    println!(
        "paneles de curva {} · carteles de poblado {} S-500 / {} S-510 · hitos kilométricos {} · señales {}",
        report.chevron_panels,
        report.town_entries,
        report.town_exits,
        report.kilometre_posts,
        report.signs.len()
    );
    if !bends.is_empty() {
        let mut worst: Vec<&BendRow> = bends.iter().collect();
        worst.sort_by(|a, b| {
            a.radius_m
                .partial_cmp(&b.radius_m)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        println!("\ncurvas más cerradas (10 primeras):");
        println!(
            "     m       radio   arco   paneles  sep.media  lado        P-13/P-14 antes        paneles pedidos"
        );
        for bend in worst.iter().take(10) {
            let warning = bend.excluded.clone().unwrap_or_else(|| {
                bend.warning_before_m
                    .map(|before| {
                        format!(
                            "{} a {before:.0} m",
                            bend.warning_code.as_deref().unwrap_or("?")
                        )
                    })
                    .unwrap_or_else(|| "no".to_string())
            });
            println!(
                "  {:>6.0}  {:>7.0} m  {:>4.0} m  {:>6}  {:>7.0} m  {:<10}  {warning:<22}  {}/{}",
                bend.start_m,
                bend.radius_m,
                bend.len_m,
                bend.panels,
                bend.spacing_m,
                name(bend.side),
                bend.panels,
                bend.panels_required
            );
        }
    }

    println!(
        "\n km   hitos_izq hitos_der  sep_izq sep_der  huecos_i huecos_d  paneles  bionda_izq bionda_der  desniv_izq desniv_der  poblado"
    );
    for row in &report.per_km {
        let FurnitureKilometreRow {
            km,
            delineators_left,
            delineators_right,
            spacing_left_m,
            spacing_right_m,
            gaps_left,
            gaps_right,
            chevron_panels,
            guardrail_left_m,
            guardrail_right_m,
            drop_without_barrier_left_m,
            drop_without_barrier_right_m,
            town_plates,
        } = *row;
        println!(
            "{km:>4}  {delineators_left:>9} {delineators_right:>9}  {spacing_left_m:>6.0}  {spacing_right_m:>6.0}  {gaps_left:>8} {gaps_right:>8} {chevron_panels:>8}  {guardrail_left_m:>9.0} {guardrail_right_m:>10.0}  {drop_without_barrier_left_m:>9.0} {drop_without_barrier_right_m:>10.0}  {town_plates:>7}"
        );
    }

    if report.violations.is_empty() {
        println!("\ninfracciones: ninguna");
        return;
    }
    println!("\ninfracciones ({}):", report.violations.len());
    for violation in &report.violations {
        let side = violation
            .side
            .map(|side| format!(", {}", name(side)))
            .unwrap_or_default();
        println!(
            "  {:<26} {:>7.0} m{side:<12} {}",
            violation.kind, violation.at_m, violation.detail
        );
    }
}

/// The ground check: where ground rises over a pavement, kerb or carriageway edge.
fn print_ground_summary(report: &terracorsa_pipeline::ground::GroundReport) {
    println!("\n=== ground over paved edges ===");
    println!(
        "{} .kn5 · {} ground meshes · {} paved meshes",
        report.files, report.ground_meshes, report.paved_meshes
    );
    if report.ground_meshes == 0 {
        println!(
            "NO ground mesh was read: the ground beside the paving is not in these files, so nothing below measures it."
        );
    }
    println!(
        "{} paved edge segments · {} samples along them · rise over the edge p50 {:+.2} p95 {:+.2} max {:+.2} m",
        report.edges, report.edge_samples, report.rise_p50, report.rise_p95, report.rise_max
    );
    println!(
        "{} of them on pavements · rise within {:.0} m of the edge: max {:+.2} m (a hump hangs here; a cutting climbs further out)",
        report.sidewalk_samples,
        terracorsa_pipeline::ground::RISE_EDGE_M,
        report.rise_at_edge
    );
    if report.hump_samples == 0 {
        println!(
            "ground over the edge within {:.0} m by more than {:.1} m: none",
            terracorsa_pipeline::ground::RISE_REACH_M,
            terracorsa_pipeline::ground::RISE_LIMIT_M
        );
    } else {
        println!(
            "ground over the edge within {:.0} m by more than {:.1} m: {} samples · {:.0} m of edge",
            terracorsa_pipeline::ground::RISE_REACH_M,
            terracorsa_pipeline::ground::RISE_LIMIT_M,
            report.hump_samples,
            report.hump_length_m
        );
        println!("  of which, what the ground over the edge is:");
        println!(
            "    a cutting, at most {:.1}:1 from the verge      {:>7} samples · {:>6.0} m",
            terracorsa_pipeline::ground::CUT_SLOPE_MAX,
            report.cutting_samples,
            report.cutting_length_m
        );
        println!(
            "    the face of a cut in stone, at most {:.1}:1     {:>7} samples · {:>6.0} m",
            terracorsa_pipeline::ground::ROCK_CUT_SLOPE_MAX,
            report.rock_cut_samples,
            report.rock_cut_length_m
        );
        println!(
            "    held by a wall, a parapet or a façade      {:>7} samples · {:>6.0} m",
            report.held_samples, report.held_length_m
        );
        println!(
            "    the bank up to a level of road above       {:>7} samples · {:>6.0} m",
            report.terrace_samples, report.terrace_length_m
        );
        println!(
            "    DEFECT, nothing holding it                 {:>7} samples · {:>6.0} m",
            report.defect_samples, report.defect_length_m
        );
        if report.defect_samples > 0 {
            println!(
                "    of the defects, ground over the edge within {:.0} m: max {:+.2} m",
                terracorsa_pipeline::ground::RISE_EDGE_M,
                report.defect_rise_at_edge
            );
            println!("  defects by kind of edge (worst first):");
            println!("     length  samples    rise        where(x,z)  edge mesh family");
            for row in &report.defects_by_family {
                println!(
                    "  {:>7.0} m {:>7}  {:>+6.2}   ({:>6.0},{:>7.0})  {}",
                    row.length_m, row.samples, row.rise_max, row.x, row.z, row.family
                );
            }
            println!("  worst defects (highest first):");
            println!(
                "      x         z    length   rise   at m   edge y  ground y   ground read at (x, z)  edge mesh / ground meshes"
            );
            for hump in &report.worst_defects {
                print_hump(hump);
            }
        }
        println!("worst stretches (highest first):");
        println!(
            "      x         z    length   rise   at m   edge y  ground y   ground read at (x, z)  edge mesh / ground meshes"
        );
        for hump in &report.worst {
            print_hump(hump);
        }
    }
    // The same edges read the other way round: ground that sinks under the paving.
    if report.drop_samples == 0 {
        println!(
            "ground under the edge within {:.0} m by more than {:.1} m: none (deepest {:+.2} m)",
            terracorsa_pipeline::ground::DROP_REACH_M,
            terracorsa_pipeline::ground::DROP_LIMIT_M,
            -report.drop_at_edge
        );
        return;
    }
    println!(
        "ground under the edge within {:.0} m by more than {:.1} m: {} samples · {:.0} m of edge · deepest {:+.2} m",
        terracorsa_pipeline::ground::DROP_REACH_M,
        terracorsa_pipeline::ground::DROP_LIMIT_M,
        report.drop_samples,
        report.drop_length_m,
        -report.drop_at_edge
    );
    println!("  of which, what the ground under the edge is:");
    println!(
        "    the ditch of the verge                     {:>7} samples · {:>6.0} m",
        report.ditch_samples, report.ditch_length_m
    );
    println!(
        "    the bank of a fill, falling away           {:>7} samples · {:>6.0} m",
        report.bank_samples, report.bank_length_m
    );
    println!(
        "    a drop a barrier or a wall stands on       {:>7} samples · {:>6.0} m",
        report.held_drop_samples, report.held_drop_length_m
    );
    println!(
        "    the bank down to a level of road below     {:>7} samples · {:>6.0} m",
        report.terrace_drop_samples, report.terrace_drop_length_m
    );
    println!(
        "    DEFECT, a hole beside the road             {:>7} samples · {:>6.0} m",
        report.drop_defect_samples, report.drop_defect_length_m
    );
    if report.drop_defect_samples == 0 {
        return;
    }
    println!("  holes by kind of edge (worst first):");
    println!("     length  samples    drop        where(x,z)  edge mesh family");
    for row in &report.drops_by_family {
        println!(
            "  {:>7.0} m {:>7}  {:>+6.2}   ({:>6.0},{:>7.0})  {}",
            row.length_m, row.samples, -row.drop_max, row.x, row.z, row.family
        );
    }
    println!("  worst holes (deepest first):");
    println!(
        "      x         z    length   drop   at m   edge y  ground y   ground read at (x, z)  edge mesh / ground meshes"
    );
    for drop in &report.worst_drops {
        print_drop(drop);
    }
}

/// One stretch of edge with ground under it, as the reports list it: where it starts, and the
/// edge and the ground of its deepest sample, with the point that ground was read at.
fn print_drop(drop: &terracorsa_pipeline::ground::Drop) {
    println!(
        "  {:>7.0}  {:>8.0}  {:>6.0} m  {:>+5.2}  {:>4.1} m  {:>6.2}  {:>8.2}  ({:>8.2},{:>8.2})  {} ({}, {}) / {}",
        drop.x,
        drop.z,
        drop.length_m,
        -drop.drop_m,
        drop.distance_m,
        drop.ground_edge_y,
        drop.ground_y,
        drop.ground_x,
        drop.ground_z,
        drop.edge_mesh,
        drop.edge_kind.label(),
        drop.class.label(),
        drop.ground_meshes.join(", ")
    );
}

/// One stretch of edge with ground over it, as the reports list it: where it starts, and the
/// edge and the ground of its highest sample, with the point that ground was read at.
fn print_hump(hump: &terracorsa_pipeline::ground::Hump) {
    println!(
        "  {:>7.0}  {:>8.0}  {:>6.0} m  {:>+5.2}  {:>4.1} m  {:>6.2}  {:>8.2}  ({:>8.2},{:>8.2})  {} ({}, {}) / {}",
        hump.x,
        hump.z,
        hump.length_m,
        hump.rise_m,
        hump.distance_m,
        hump.ground_edge_y,
        hump.ground_y,
        hump.ground_x,
        hump.ground_z,
        hump.edge_mesh,
        hump.edge_kind.label(),
        hump.class.label(),
        hump.ground_meshes.join(", ")
    );
}

fn side_of_index(index: usize) -> terracorsa_pipeline::furniture::Side {
    if index == 1 {
        terracorsa_pipeline::furniture::Side::Right
    } else {
        terracorsa_pipeline::furniture::Side::Left
    }
}

fn run_detect_markings(args: DetectMarkingsArgs) {
    let started = Instant::now();
    match terracorsa_pipeline::run_marking_detection_for_bbox(
        args.bbox,
        args.waypoints,
        &args.mode,
        args.online,
        &args.levels,
        &args.out,
        args.debug_png,
        args.max_stretches,
    ) {
        Ok(reports) => {
            for report in &reports {
                println!(
                    "=== Nivel {} ({:.3} m/px, paso {:.3} m) · {:.1} m totales ===",
                    report.level,
                    report.meters_per_pixel,
                    report.strip_step_m,
                    report.total_length_m
                );
                println!(
                    "  Teselas globales: {} totales | {} caché | {} baja calidad | {} fallidas",
                    report.tiles_total,
                    report.tiles_cached,
                    report.tiles_low_quality,
                    report.tiles_failed
                );
                println!(
                    "  Tramos analizados: {} | Longitud total de marcas longitudinales: {:.1} m",
                    report.stretches.len(),
                    report.summary.total_longitudinal_m
                );
                if let Some(obs_w) = report.summary.mean_observed_paint_width_m {
                    println!(
                        "  Ancho entre líneas de borde (medido en {} tramos): {:.2} m (OSM medio: {:.2} m)",
                        report.summary.observed_width_stretches,
                        obs_w,
                        report.summary.mean_osm_width_m
                    );
                }
                for (kind, count) in &report.summary.count_by_kind {
                    let meters = report.summary.meters_by_kind.get(kind).copied().unwrap_or(0.0);
                    println!("    {:<20} {:>4} uds · {:>7.1} m", kind, count, meters);
                }
                println!(
                    "  JSON: {}",
                    args.out
                        .join(format!("markings_z{}.json", report.level))
                        .display()
                );
                if args.debug_png {
                    println!(
                        "  PNGs: {}",
                        args.out.join(format!("debug_z{}", report.level)).display()
                    );
                }
            }
            println!("Completado en {:.1} s.", started.elapsed().as_secs_f64());
        }
        Err(e) => {
            eprintln!("Marking detection failed: {e}");
            process::exit(1);
        }
    }
}

fn run_buscar(args: BuscarArgs) {
    let started = Instant::now();
    let request = StageSearchRequest {
        bbox: args.bbox,
        surface: args.surface,
        km_min: args.km_min,
        km_max: args.km_max,
        corners: args.corners,
        relief: args.relief,
        villages: args.villages,
        max_results: 5,
        online: args.online,
        cache_dir: None,
    };
    let response = match PipelineRunner::find_stages(&request) {
        Ok(response) => response,
        Err(error) => {
            eprintln!("Error: {error}");
            process::exit(1);
        }
    };
    for warning in &response.warnings {
        eprintln!("Aviso: {warning}");
    }
    if response.candidates.is_empty() {
        println!(
            "Ningún tramo cumple los filtros en esta caja ({} ms).",
            response.elapsed_ms
        );
        return;
    }
    println!(
        "Tramos encontrados: {} ({} ms de búsqueda)",
        response.candidates.len(),
        response.elapsed_ms
    );
    for candidate in &response.candidates {
        println!(
            "Tramo {} · {:.2} km · {:.0} % asfalto / {:.0} % tierra · {:.1} curvas/km · \
             subida {:.0} m, bajada {:.0} m · pendiente máx. {:.1} % · {} travesías · \
             ancho medio {:.1} m · puntuación {:.1}",
            candidate.id,
            candidate.length_m / 1000.0,
            candidate.asphalt_pct,
            candidate.dirt_pct,
            candidate.curves_per_km,
            candidate.ascent_m,
            candidate.descent_m,
            candidate.max_slope_pct,
            candidate.villages,
            candidate.mean_width_m,
            candidate.score
        );
        if !candidate.road_names.is_empty() {
            println!("  Vías: {}", candidate.road_names.join(" · "));
        }
        let code = TrackCode::stage(candidate.waypoints.clone()).encode();
        println!("  Código: {code}");
        let points: Vec<String> = candidate
            .waypoints
            .iter()
            .map(|[lat, lon]| format!("{lat:.6},{lon:.6}"))
            .collect();
        println!("  Puntos: {}", points.join(";"));
    }
    println!(
        "Tiempo total: {:.2} s",
        started.elapsed().as_secs_f64()
    );
}

/// `route`: ways, waypoints and the route between them, without building anything.
fn run_route(args: RouteArgs) {
    let started = Instant::now();
    let request = RouteProbeRequest {
        bbox: args.bbox,
        waypoints: args.waypoints.clone(),
        route_style: args.style.unwrap_or_default(),
        online: args.online,
        cache_dir: None,
    };
    let report = match PipelineRunner::probe_route(&request) {
        Ok(report) => report,
        Err(error) => {
            eprintln!("Error: {error}");
            process::exit(1);
        }
    };
    if let Some(path) = &args.out {
        let mut text = String::with_capacity(report.route.len() * 24);
        for [lat, lon] in &report.route {
            text.push_str(&format!("{lat:.6},{lon:.6}\n"));
        }
        if let Err(error) = std::fs::write(path, text) {
            eprintln!("Error: no se pudo escribir {}: {error}", path.display());
            process::exit(1);
        }
    }
    if args.json {
        match serde_json::to_string_pretty(&report) {
            Ok(text) => println!("{text}"),
            Err(error) => {
                eprintln!("Error: {error}");
                process::exit(1);
            }
        }
        return;
    }

    println!(
        "Ruta · {} puntos · {:.0} m · {} vías en la caja",
        report.waypoints.len(),
        report.total_length_m,
        report.road_count
    );
    for (index, waypoint) in report.waypoints.iter().enumerate() {
        let [lat, lon] = waypoint.click;
        let road = match &waypoint.road {
            Some(road) => format!("«{}» ({}) a {:.0} m", road.name, road.kind, road.snap_m),
            None => "sin vía".to_string(),
        };
        println!(
            "{:>3}  clic {lat:.6},{lon:.6} · {road} · tramo {:.0} m",
            index + 1,
            waypoint.leg_m
        );
        if !waypoint.alternatives.is_empty() {
            let others: Vec<String> = waypoint
                .alternatives
                .iter()
                .map(|other| format!("«{}» a {:.0} m", other.name, other.snap_m))
                .collect();
            println!("     también al lado: {}", others.join(" · "));
        }
        if !waypoint.leg_ways.is_empty() {
            let ways: Vec<String> = waypoint
                .leg_ways
                .iter()
                .map(|(name, metres)| format!("{name} {metres:.0} m"))
                .collect();
            println!("     por: {}", ways.join(" · "));
        }
    }
    if !report.doubled_back.is_empty() {
        println!("Vuelve sobre sí misma:");
        for stretch in &report.doubled_back {
            let [lat, lon] = stretch.turn_at;
            println!(
                "  {:.0} m de los {:.0} a los {:.0} por «{}» · gira en {lat:.6},{lon:.6}",
                stretch.length_m, stretch.start_m, stretch.end_m, stretch.name
            );
        }
    }
    if !report.uturns.is_empty() {
        let points: Vec<String> = report
            .uturns
            .iter()
            .map(|index| (index + 1).to_string())
            .collect();
        println!("Gira en el sitio en los puntos: {}", points.join(", "));
    }
    for warning in &report.warnings {
        eprintln!("Aviso: {warning}");
    }
    println!(
        "Tiempo total: {:.2} s",
        started.elapsed().as_secs_f64()
    );
}

fn run_estimate(est: EstimateArgs) {
    let [min_lat, min_lon, max_lat, max_lon] = est.bbox;
    let report = ResourceEstimator::estimate(min_lat, min_lon, max_lat, max_lon);

    if est.json {
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
        return;
    }

    println!("=== TerraCorsa Resource Estimate ===");
    if let Some(notice) = terracorsa_core_geo::experimental_notice(
        (min_lat + max_lat) * 0.5,
        (min_lon + max_lon) * 0.5,
    ) {
        println!("{notice}");
    }
    println!(
        "BBox: ({:.5}, {:.5}) -> ({:.5}, {:.5})",
        min_lat, min_lon, max_lat, max_lon
    );
    println!(
        "Dimensions: {:.0}m x {:.0}m ({:.3} km²)",
        report.width_m, report.height_m, report.area_km2
    );
    println!(
        "Estimated streets: {} | Estimated buildings: {}",
        report.estimated_streets, report.estimated_buildings
    );
    println!();

    let selected = est
        .profile
        .as_deref()
        .map(|p| p.parse::<ResourceProfile>())
        .transpose()
        .unwrap_or_else(|e| {
            eprintln!("Error: {e}");
            process::exit(2);
        });

    for p in &report.profiles {
        if let Some(sel) = selected {
            if p.profile != sel {
                continue;
            }
        }
        println!("[{}] {}", p.cli_name, p.label);
        println!(
            "  Threads: {} | Cells: {} | Peak RAM: {:.1} MB | Disk: {:.1} MB | Time: ~{:.1}s",
            p.worker_threads,
            p.cell_count,
            p.estimated_peak_ram_mb,
            p.estimated_disk_mb,
            p.estimated_time_secs
        );
        println!("  Strategy: {}", p.kn5_strategy);
    }
}

fn parse_mode(mode: &str) -> TrackModeSpec {
    match mode.trim().to_ascii_lowercase().as_str() {
        "rally" | "rallystage" | "a2b" => TrackModeSpec::RallyStage {
            waypoints: Vec::new(),
        },
        "circuit" | "streetcircuit" | "loop" => TrackModeSpec::StreetCircuit {
            waypoints: Vec::new(),
        },
        "freeroam" | "free-roam" | "open" => TrackModeSpec::FreeRoam {
            polygon: Vec::new(),
        },
        other => {
            eprintln!(
                "Unknown mode '{}'. Expected rally, circuit, or freeroam.",
                other
            );
            process::exit(2);
        }
    }
}

fn parse_sim(sim: &str) -> SimTarget {
    match sim.trim().to_ascii_lowercase().as_str() {
        "ac" | "assetto-corsa" => SimTarget::AssettoCorsa,
        "ac-rally" | "ac_rally" | "rally" => SimTarget::AssettoCorsaRally,
        other => {
            eprintln!("Unknown simulator '{}'. Expected ac or ac-rally.", other);
            process::exit(2);
        }
    }
}

fn run_build(bld: BuildArgs) {
    let req = request_from_build_args(bld);
    execute_build(&req, OsmSource::Real);
}

fn run_render(args: RenderArgs) {
    let mut cameras = Vec::new();
    if let Some(path) = &args.cams_file {
        let text = std::fs::read_to_string(path).unwrap_or_else(|e| {
            eprintln!("Error: cannot read {}: {e}", path.display());
            process::exit(2);
        });
        cameras.extend(RenderCamera::parse_list(&text).unwrap_or_else(|e| {
            eprintln!("Error: {e}");
            process::exit(2);
        }));
    }
    for cam in &args.cams {
        cameras.push(RenderCamera::parse(cam).unwrap_or_else(|e| {
            eprintln!("Error: {e}");
            process::exit(2);
        }));
    }
    let req = request_from_build_args(args.build);
    let started = Instant::now();
    let summary = PipelineRunner::preview_with_source(&req, OsmSource::Real).unwrap_or_else(|e| {
        eprintln!("Error: {e}");
        process::exit(1);
    });
    let Some(scene) = summary.preview_scene.as_ref() else {
        eprintln!("Error: the preview came back without a scene to paint");
        process::exit(1);
    };
    println!(
        "Preview built in {:.1} s: {} meshes, {} materials",
        started.elapsed().as_secs_f64(),
        summary.preview.meshes.len(),
        summary.preview.materials.len()
    );
    // The same activity log `build` prints: the numbers of the run (props, lamps, barriers) are
    // what makes a render comparable with the next one.
    for entry in &summary.log {
        println!("  {}", entry.line());
    }
    if let Some((lat, lon, span, step)) = args.route_cams {
        match route_cameras(
            &summary.preview.road_points,
            summary.preview.origin_lat,
            summary.preview.origin_lon,
            (lat, lon),
            span,
            step,
        ) {
            Ok(route) => {
                for cam in &route {
                    println!(
                        "  route camera {}: {:.6},{:.6} heading {:.0}",
                        cam.name, cam.lat, cam.lon, cam.heading_deg
                    );
                }
                cameras.extend(route);
            }
            Err(e) => {
                eprintln!("Error: {e}");
                process::exit(2);
            }
        }
    }
    let input = RenderInput {
        origin_lat: summary.preview.origin_lat,
        origin_lon: summary.preview.origin_lon,
        meshes: &summary.preview.meshes,
        materials: &summary.preview.materials,
        scene,
    };
    let painted = Instant::now();
    match render_views(&input, &cameras, args.width, args.height, &args.shots, &args.picks) {
        Ok(views) => {
            for view in &views {
                println!(
                    "  {} -> {} (ground {}, {} triangles, {} sky pixels {:?})",
                    view.name,
                    view.path.display(),
                    view.ground_y
                        .map_or_else(|| "none: camera outside the terrain".to_string(), |y| format!("{y:.1} m")),
                    view.triangles_drawn,
                    view.sky_pixels,
                    view.sky_samples
                );
                for (x, y, mesh) in &view.picked {
                    println!("    pick {x},{y}: {}", mesh.as_deref().unwrap_or("sky"));
                }
            }
            println!(
                "Painted {} views in {:.1} s",
                views.len(),
                painted.elapsed().as_secs_f64()
            );
        }
        Err(e) => {
            eprintln!("Error: {e}");
            process::exit(1);
        }
    }
    if let Some((lat, lon, size_m)) = args.plan {
        let started = Instant::now();
        let mut plan = build_plan(&summary.plan_ways, &PlanConfig::default());
        extend_sidewalks_to_facades(&mut plan, &summary.plan_ways, &summary.plan_buildings);
        let built = started.elapsed().as_secs_f64();
        // How the streets carry their pavements and their parked cars: both sides, one side or
        // neither. A footway is not a street; a street split at a junction counts once per piece.
        let (both, one, none, parked) = summary.plan_ways.iter().filter(|w| !w.footpath).fold(
            (0usize, 0usize, 0usize, 0usize),
            |acc, w| {
                let parked = acc.3 + usize::from(w.parking_m.iter().any(|p| *p > 0.0));
                let walked = match (w.sidewalk_m[0] > 0.0, w.sidewalk_m[1] > 0.0) {
                    (true, true) => (acc.0 + 1, acc.1, acc.2),
                    (false, false) => (acc.0, acc.1, acc.2 + 1),
                    _ => (acc.0, acc.1 + 1, acc.2),
                };
                (walked.0, walked.1, walked.2, parked)
            },
        );
        println!(
            "Streets: {both} with a sidewalk on both sides, {one} on one side, {none} without; \
             {parked} with a parking lane"
        );
        let path = args.shots.join("plan.png");
        match render_plan(
            &plan,
            summary.preview.origin_lat,
            summary.preview.origin_lon,
            (lat, lon),
            size_m,
            args.width.max(args.height),
            &path,
        ) {
            Ok(counts) => println!(
                "Planar map of {} ways built in {built:.2} s: {} carriageway, {} shoulder, {} path, {} verge, {} deck, {} sidewalk shapes -> {} (pixels: carriageway {}, shoulder {}, path {}, verge {}, deck {}, sidewalk {}, other {})",
                summary.plan_ways.len(),
                plan.carriageway.len(),
                plan.shoulder.len(),
                plan.path.len(),
                plan.verge.len(),
                plan.deck.len(),
                plan.sidewalk.len(),
                path.display(),
                counts[0],
                counts[1],
                counts[2],
                counts[3],
                counts[4],
                counts[5],
                counts[6]
            ),
            Err(e) => {
                eprintln!("Error: {e}");
                process::exit(1);
            }
        }
        // Step 2 of the core: the ground mesh of the same window.
        let window = plan_window(
            summary.preview.origin_lat,
            summary.preview.origin_lon,
            (lat, lon),
            size_m,
        )
        .unwrap_or_else(|e| {
            eprintln!("Error: {e}");
            process::exit(1);
        });
        let started = Instant::now();
        let mesh = triangulate(&plan, window, &MeshConfig::default());
        let meshed = started.elapsed().as_secs_f64();
        let mesh_path = args.shots.join("plan-mesh.png");
        if let Err(e) = render_plan_mesh(&mesh, window, args.width.max(args.height), &mesh_path) {
            eprintln!("Error: {e}");
            process::exit(1);
        }
        println!(
            "Ground mesh of the window in {meshed:.2} s: {} vertices, {} triangles -> {}",
            mesh.vertices.len(),
            mesh.triangles.len(),
            mesh_path.display()
        );
        // Step 3: heights, and the same cameras on the core mesh, into shots/core/.
        let Some(grid) = summary.ground.as_ref() else {
            eprintln!("Error: the preview came back without ground heights");
            process::exit(1);
        };
        let started = Instant::now();
        let ground = |x: f64, z: f64| f64::from(grid.sample(x, z));
        let heights = vertex_heights(&mesh, &summary.plan_ways, &ground, &HeightConfig::default());
        let decks = deck_heights(&mesh, &summary.plan_ways, &ground, &HeightConfig::default());
        let raised = started.elapsed().as_secs_f64();
        let (core_meshes, core_materials, core_scene) = core_preview(&mesh, &heights, Some(&decks));
        let core_input = RenderInput {
            origin_lat: summary.preview.origin_lat,
            origin_lon: summary.preview.origin_lon,
            meshes: &core_meshes,
            materials: &core_materials,
            scene: &core_scene,
        };
        let core_dir = args.shots.join("core");
        match render_views(&core_input, &cameras, args.width, args.height, &core_dir, &args.picks) {
            Ok(views) => {
                println!(
                    "Core heights in {raised:.2} s; {} views of the core mesh -> {}",
                    views.len(),
                    core_dir.display()
                );
                for view in &views {
                    println!(
                        "    core {}: {} sky pixels {:?}",
                        view.name, view.sky_pixels, view.sky_samples
                    );
                    for (x, y, mesh) in &view.picked {
                        println!("    core {} pick {x},{y}: {}", view.name, mesh.as_deref().unwrap_or("sky"));
                    }
                }
            }
            Err(e) => {
                eprintln!("Error: {e}");
                process::exit(1);
            }
        }
    }
}

/// Resolves a share code or a GPX into plain build options and turns them into a request.
fn request_from_build_args(bld: BuildArgs) -> BuildRequest {
    let (bld, notes) = resolve_build_args(bld).unwrap_or_else(|error| {
        eprintln!("Error: {error}");
        process::exit(2);
    });
    for note in notes {
        eprintln!("Aviso: {note}");
    }
    let profile: ResourceProfile = bld.profile.clone().unwrap_or_default().parse().unwrap_or_else(|e| {
        eprintln!("Error: {e}");
        process::exit(2);
    });
    let mode_name = bld.mode.clone().unwrap_or_else(|| "rally".to_string());
    let waypoints = match &bld.gpx {
        Some(path) => gpx_waypoints(path),
        None => bld.waypoints.clone(),
    };
    let mut mode_spec = parse_mode(&mode_name);
    if !waypoints.is_empty() {
        match &mut mode_spec {
            TrackModeSpec::RallyStage { waypoints: stage } | TrackModeSpec::StreetCircuit { waypoints: stage } => {
                *stage = waypoints.clone();
            }
            // En un mundo abierto los puntos son el polígono de la zona pedida: lo de dentro se
            // construye a plena calidad y lo de fuera se degrada.
            TrackModeSpec::FreeRoam { polygon } => {
                if waypoints.len() < 3 {
                    eprintln!(
                        "Warning: a free-roam polygon needs at least three points; the whole box is built instead."
                    );
                } else {
                    *polygon = waypoints.clone();
                }
            }
        }
    }
    let sim = parse_sim(&bld.sim);
    let bbox = bld
        .bbox
        .unwrap_or_else(|| PipelineRunner::default_bbox_for_mode(&mode_name));
    let name = bld.name.clone().unwrap_or_else(|| "compartido".to_string());

    BuildRequest {
        slug: name.clone(),
        display_name: name.replace('_', " "),
        mode: mode_spec,
        profile,
        sim,
        bbox,
        out_dir: bld.out,
        live_csp: bld.live_csp,
        online: bld.online,
        grid_slots: None,
        live_daemon_url: None,
        // El token del daemon vive en la carpeta de configuración de la app: una pista montada
        // desde aquí no lo lleva, así que su script en vivo solo servirá celdas que ya estén en
        // disco. Para el daemon en vivo completo, genera la pista desde la app.
        live_daemon_token: None,
        custom_spawn: None,
        route_style: bld.style.unwrap_or_default(),
        allow_flat_terrain: bld.allow_flat,
        photo_resolution: Default::default(),
        tree_density: Default::default(),
        horizon_km: terracorsa_pipeline::DEFAULT_HORIZON_KM,
        cache_ortho: true,
        cache_elevation: true,
        official_roads: bld.official_roads,
        fill_catastro_buildings: bld.fill_catastro_buildings,
        surface_core: bld.surface_core,
        cache_dir: None,
        include_metadata: true,
        card_language: Default::default(),
    }
}

/// Points of a GPX trace, thinned to one every 400 m so a trace of thousands of fixes does not
/// become thousands of clicks.
fn gpx_waypoints(path: &Path) -> Vec<[f64; 2]> {
    let xml = std::fs::read_to_string(path).unwrap_or_else(|error| {
        eprintln!("No se pudo leer el GPX {}: {error}", path.display());
        process::exit(2);
    });
    let points = gpx_points(&xml).unwrap_or_else(|error| {
        eprintln!("GPX ilegible {}: {error}", path.display());
        process::exit(2);
    });
    if points.len() < 2 {
        eprintln!(
            "El GPX {} no trae una traza con al menos dos puntos (<trkpt> o <rtept>).",
            path.display()
        );
        process::exit(2);
    }
    let sampled = sample_trace(&points, GPX_SAMPLE_SPACING_M);
    println!(
        "GPX {}: {} puntos, muestreado a uno cada {:.0} m -> {} puntos de ruta.",
        path.display(),
        points.len(),
        GPX_SAMPLE_SPACING_M,
        sampled.len()
    );
    sampled
}

fn run_demo(demo: DemoArgs) {
    let profile: ResourceProfile = demo.profile.parse().unwrap_or_else(|e| {
        eprintln!("Error: {e}");
        process::exit(2);
    });
    let sim = parse_sim(&demo.sim);
    let req = PipelineRunner::demo_request(
        demo.out,
        &demo.mode,
        profile,
        demo.live_csp,
        demo.online,
        sim,
    );
    execute_build(&req, OsmSource::Demo);
}

fn build_footer(peak_ram_mb: Option<f64>, kn5_bytes: u64) -> String {
    let ram = match peak_ram_mb {
        Some(mb) => format!("RAM pico: {} MB", mb.round() as u64),
        None => "RAM pico: n/d".to_string(),
    };
    format!("  {} | KN5 en disco: {}", ram, byte_label(kn5_bytes))
}

fn execute_build(req: &BuildRequest, source: OsmSource) {
    println!(
        "Building '{}' | profile={} | sim={:?} | live_csp={} | online={} | osm={}",
        req.slug,
        req.profile.cli_name(),
        req.sim,
        req.live_csp,
        req.online,
        match source {
            OsmSource::Real => "real",
            OsmSource::Demo => "demo",
        }
    );
    if let Err(error) = terracorsa_pipeline::explain::preflight(&req.out_dir) {
        eprintln!("Build failed: {error}");
        process::exit(1);
    }
    // The app keeps a copy of the track for its 3D viewer; with this set, a measured build costs
    // what the app costs.
    let built = if std::env::var_os("TERRACORSA_KEEP_VIEWER").is_some() {
        PipelineRunner::build_with_source(req, source)
    } else {
        PipelineRunner::build_files_with_source(req, source)
    };
    match built {
        Ok(summary) => {
            println!("Track generated at: {}", summary.output_dir.display());
            println!(
                "  KN5 files ({}): {}",
                summary.kn5_files.len(),
                summary.kn5_files.join(", ")
            );
            println!(
                "  Cells: {} | Road length: {:.1} m | Buildings: {} | Drivable roads: {}",
                summary.cell_count,
                summary.road_length_m,
                summary.building_count,
                summary.preview.driveable_roads.len()
            );
            let kn5_bytes = summary
                .kn5_files
                .iter()
                .filter_map(|nombre| std::fs::metadata(summary.output_dir.join(nombre)).ok())
                .map(|metadata| metadata.len())
                .sum();
            println!("{}", build_footer(summary.peak_ram_mb, kn5_bytes));
            for w in &summary.warnings {
                println!("  [warn] {}", w);
            }
            for entry in &summary.log {
                println!("  {}", entry.line());
            }
        }
        Err(e) => {
            eprintln!("Build failed: {}", terracorsa_pipeline::explain::explain(&e));
            process::exit(1);
        }
    }
}

type CliResult = Result<(), String>;

fn run_regions(args: RegionsArgs) {
    let result = match args.command {
        RegionsCommand::List { parent } => regions_list(parent.as_deref()),
        RegionsCommand::Download { id } => regions_download(&id),
        RegionsCommand::Status => regions_status(),
        RegionsCommand::Remove { id } => regions_remove(&id),
        RegionsCommand::Which { bbox } => regions_which(bbox),
        RegionsCommand::Import { id, pbf } => regions_import(&id, &pbf),
        RegionsCommand::Rechunk { id } => regions_rechunk(&id),
    };
    if let Err(error) = result {
        eprintln!("Error: {error}");
        process::exit(1);
    }
}

fn run_textures(args: TexturesArgs) {
    let result = match args.command {
        TexturesCommand::Status => textures_status(),
        TexturesCommand::Download => textures_download(),
    };
    if let Err(error) = result {
        eprintln!("Error: {error}");
        process::exit(1);
    }
}

fn textures_status() -> CliResult {
    let cache = PhotoTextureCache::default_cache();
    let status = cache.status();
    println!("Caché de texturas: {}", cache.dir().display());
    println!();
    let mut total = 0_u64;
    let mut cached = 0_usize;
    for entry in &status {
        total += entry.total_bytes();
        let state = if entry.is_cached() {
            cached += 1;
            "en caché"
        } else if entry.color_bytes.is_some() {
            "incompleta"
        } else {
            "no descargada"
        };
        println!(
            "  {:<14} {:<22} {:<14} {:>10}  {}",
            entry.asset.surface.label(),
            entry.asset.id,
            entry.asset.source.display_name(),
            human_bytes(entry.total_bytes()),
            state
        );
    }
    println!();
    println!(
        "{} de {} texturas en caché ({})",
        cached,
        status.len(),
        human_bytes(total)
    );
    let tree_status = cache.tree_status();
    println!();
    println!("Árboles (corteza y hojas del atlas):");
    let mut tree_total = 0_u64;
    let mut tree_cached = 0_usize;
    for entry in &tree_status {
        tree_total += entry.total_bytes();
        let state = if entry.is_cached() {
            tree_cached += 1;
            "en caché"
        } else if entry.color_bytes.is_some() {
            "incompleta"
        } else {
            "no descargada"
        };
        println!(
            "  {:<16} {:<24} {:<14} {:>10}  {}",
            entry.asset.kind.label(),
            entry.asset.id,
            entry.asset.source.display_name(),
            human_bytes(entry.total_bytes()),
            state
        );
    }
    println!();
    println!(
        "{} de {} texturas de árbol en caché ({})",
        tree_cached,
        tree_status.len(),
        human_bytes(tree_total)
    );
    if cached < status.len() || tree_cached < tree_status.len() {
        println!("Descarga las que faltan con `terracorsa textures download`.");
    }
    Ok(())
}

fn textures_download() -> CliResult {
    let cache = PhotoTextureCache::default_cache();
    let downloader =
        PhotoTextureDownloader::new(cache.clone(), Arc::new(CurlHttpTransport::default()));
    println!("Caché de texturas: {}", cache.dir().display());
    let total = PHOTO_TEXTURES.len();
    let mut downloaded = 0_usize;
    let mut failures = Vec::new();
    for (index, asset) in PHOTO_TEXTURES.iter().enumerate() {
        let label = format!(
            "[{}/{}] {} ({}, {})",
            index + 1,
            total,
            asset.surface.label(),
            asset.name,
            asset.source.display_name()
        );
        if cache.is_cached(asset) {
            println!("{label}: ya en caché");
            continue;
        }
        println!("{label}: descargando…");
        match downloader.download(asset) {
            Ok(()) => {
                downloaded += 1;
                println!("{label}: listo");
            }
            Err(error) => {
                eprintln!("{label}: error: {error}");
                failures.push(asset.surface.label());
            }
        }
    }
    let tree_total = TREE_TEXTURES.len();
    for (index, asset) in TREE_TEXTURES.iter().enumerate() {
        let label = format!(
            "[{}/{}] {} ({}, {})",
            index + 1,
            tree_total,
            asset.kind.label(),
            asset.name,
            asset.source.display_name()
        );
        if cache.is_tree_cached(asset) {
            println!("{label}: ya en caché");
            continue;
        }
        println!("{label}: descargando…");
        match downloader.download_tree_texture(asset) {
            Ok(()) => {
                downloaded += 1;
                println!("{label}: listo");
            }
            Err(error) => {
                eprintln!("{label}: error: {error}");
                failures.push(asset.kind.label());
            }
        }
    }
    println!();
    println!(
        "Descargadas {downloaded} texturas; {} ya estaban en caché.",
        total + tree_total - downloaded - failures.len()
    );
    if failures.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "no se pudieron descargar ({}). La generación seguirá con las texturas procedurales \
             para esas superficies.",
            failures.join(", ")
        ))
    }
}

/// Loads the Geofabrik index, refreshing it when it is older than a week. Without network the
/// cached copy is still usable.
fn load_catalog() -> Result<RegionCatalog, String> {
    let mut catalog = RegionCatalog::default();
    let transport = CurlHttpTransport::default();
    match catalog.load() {
        Ok(true) if !catalog.needs_refresh() => return Ok(catalog),
        Ok(_) => {}
        Err(error) => eprintln!("Aviso: no se pudo leer el índice en caché ({error})."),
    }
    match catalog.refresh(&transport) {
        Ok(()) => Ok(catalog),
        Err(error) if !catalog.regions().is_empty() => {
            eprintln!(
                "Aviso: no se pudo refrescar el índice de Geofabrik ({error}); uso la copia guardada."
            );
            Ok(catalog)
        }
        Err(error) => Err(format!(
            "no se pudo obtener el índice de Geofabrik: {error}"
        )),
    }
}

fn regions_list(parent: Option<&str>) -> CliResult {
    let catalog = load_catalog()?;
    let store = RegionStore::default();
    let selected: Vec<&RegionInfo> = match parent {
        Some(parent) => {
            if catalog.get(parent).is_none() {
                return Err(format!(
                    "la región '{parent}' no existe en el índice de Geofabrik"
                ));
            }
            catalog.children(parent)
        }
        None => catalog.regions().iter().collect(),
    };
    if selected.is_empty() {
        println!("No hay regiones que mostrar.");
        return Ok(());
    }
    println!("{:<34} {:<32} {:>10}  LOCAL", "ID", "NOMBRE", "TAMAÑO");
    for region in &selected {
        let size = catalog
            .size_bytes(&region.id)
            .map(human_bytes)
            .unwrap_or_else(|| "-".to_string());
        let local = local_state(store.read_state(&region.id).as_ref());
        println!(
            "{:<34} {:<32} {:>10}  {}",
            region.id, region.name, size, local
        );
    }
    if parent.is_none() {
        println!(
            "\n{} regiones. Filtra con `--parent <id>`, por ejemplo `--parent spain`.",
            selected.len()
        );
    }
    Ok(())
}

fn local_state(state: Option<&RegionState>) -> String {
    match state {
        None => "-".to_string(),
        Some(state) => match state.status {
            RegionStatus::Downloading => "descargando".to_string(),
            RegionStatus::Chunking => "troceando".to_string(),
            RegionStatus::Ready => {
                let base = match state.data_date.as_deref() {
                    Some(date) => format!("lista (datos {date})"),
                    None => "lista".to_string(),
                };
                if state.is_chunk_filter_stale() {
                    format!(
                        "{base}; troceada con filtro antiguo (regions rechunk {})",
                        state.id
                    )
                } else {
                    base
                }
            }
            RegionStatus::Error => format!(
                "error: {}",
                state
                    .error
                    .clone()
                    .unwrap_or_else(|| "desconocido".to_string())
            ),
        },
    }
}

fn regions_download(id: &str) -> CliResult {
    let catalog = load_catalog()?;
    let region = catalog.get(id).cloned().ok_or_else(|| {
        format!(
            "la región '{id}' no existe en el índice de Geofabrik; \
             `terracorsa regions list --parent spain` muestra las disponibles"
        )
    })?;
    let store = RegionStore::default();
    println!("Descargando {} ({}) ...", region.name, region.id);
    let started = Instant::now();
    let downloader = RegionDownloader::new(store.clone(), Arc::new(CurlHttpTransport::default()))
        .with_progress(Arc::new(|progress: DownloadProgress| {
            let percent = progress
                .fraction()
                .map(|fraction| format!("{:6.2}%", fraction * 100.0))
                .unwrap_or_else(|| "     ?".to_string());
            let total = progress
                .total
                .map(human_bytes)
                .unwrap_or_else(|| "?".to_string());
            eprint!(
                "\r  {percent}  {} / {total}   ",
                human_bytes(progress.downloaded)
            );
            let _ = std::io::stderr().flush();
        }));
    let state = downloader
        .download_and_chunk(&region)
        .map_err(|error| error.to_string())?;
    eprintln!();
    print_region_state(&store, &state);
    println!("  Tiempo: {:.1} s", started.elapsed().as_secs_f64());
    println!("  Carpeta: {}", store.region_dir(&region.id).display());
    Ok(())
}

fn print_region_state(store: &RegionStore, state: &RegionState) {
    let (cells, cells_bytes) = store.cells_usage(&state.id);
    println!("Región {} lista.", state.id);
    println!(
        "  Datos del: {}",
        state.data_date.as_deref().unwrap_or("fecha desconocida")
    );
    println!(
        "  Extracto: {}",
        state
            .size_bytes
            .map(human_bytes)
            .unwrap_or_else(|| "?".to_string())
    );
    println!("  Celdas: {cells} ({})", human_bytes(cells_bytes));
    if let Some(md5) = &state.md5 {
        println!("  MD5: {md5}");
    }
}

fn regions_status() -> CliResult {
    let store = RegionStore::default();
    let ids = store.installed_ids();
    println!("Caché de regiones: {}", store.root().display());
    if ids.is_empty() {
        println!("No hay regiones descargadas.");
        println!(
            "Lista las disponibles con `terracorsa regions list --parent spain` \
             y descarga una con `terracorsa regions download <id>`."
        );
        return Ok(());
    }
    println!(
        "{:<34} {:<12} {:>10} {:>9} {:>12}  ESTADO",
        "ID", "DATOS", "EXTRACTO", "CELDAS", "TAMAÑO CELDAS"
    );
    let mut total_bytes = 0_u64;
    for id in ids {
        let state = store.read_state(&id);
        let (cells, cells_bytes) = store.cells_usage(&id);
        let pbf_bytes = std::fs::metadata(store.pbf_path(&id))
            .map(|meta| meta.len())
            .unwrap_or(0);
        total_bytes += pbf_bytes + cells_bytes;
        println!(
            "{:<34} {:<12} {:>10} {:>9} {:>12}  {}",
            id,
            state
                .as_ref()
                .and_then(|state| state.data_date.clone())
                .unwrap_or_else(|| "?".to_string()),
            human_bytes(pbf_bytes),
            cells,
            human_bytes(cells_bytes),
            local_state(state.as_ref())
        );
    }
    println!("\nTotal en disco: {}", human_bytes(total_bytes));
    Ok(())
}

fn regions_remove(id: &str) -> CliResult {
    let store = RegionStore::default();
    let dir = store.region_dir(id);
    if !dir.is_dir() {
        return Err(format!(
            "la región '{id}' no está descargada ({})",
            dir.display()
        ));
    }
    let bytes = directory_size(&dir);
    std::fs::remove_dir_all(&dir)
        .map_err(|error| format!("no se pudo borrar {}: {error}", dir.display()))?;
    println!(
        "Región '{id}' eliminada ({} liberados).",
        human_bytes(bytes)
    );
    Ok(())
}

fn directory_size(dir: &Path) -> u64 {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    entries
        .flatten()
        .map(|entry| {
            let path = entry.path();
            match entry.metadata() {
                Ok(meta) if meta.is_dir() => directory_size(&path),
                Ok(meta) => meta.len(),
                Err(_) => 0,
            }
        })
        .sum()
}

fn regions_which(bbox: [f64; 4]) -> CliResult {
    let bbox = BoundingBox::new(bbox[0], bbox[1], bbox[2], bbox[3])
        .map_err(|error: terracorsa_core_geo::GeoError| error.to_string())?;
    let mut catalog = load_catalog()?;
    let Some(region) = catalog.region_for_bbox(&bbox).cloned() else {
        println!("Ninguna región de Geofabrik contiene entera la caja indicada.");
        return Ok(());
    };
    if catalog.size_bytes(&region.id).is_none() {
        if let Err(error) = catalog.refresh_size(&region.id, &CurlHttpTransport::default()) {
            eprintln!("Aviso: no se pudo consultar el tamaño de la región ({error}).");
        }
    }
    let size = catalog
        .size_bytes(&region.id)
        .map(human_bytes)
        .unwrap_or_else(|| "desconocido".to_string());
    let store = RegionStore::default();
    let state = store.read_state(&region.id);
    let ready = state.as_ref().is_some_and(|state| state.is_ready())
        && store.cells_dir(&region.id).join("manifest.json").exists();
    println!("Región: {} ({})", region.name, region.id);
    if let Some(parent) = region.parent() {
        println!("Dentro de: {parent}");
    }
    println!("Tamaño: {size}");
    if ready {
        let date = state
            .as_ref()
            .and_then(|state| state.data_date.clone())
            .map(|date| format!(" (datos del {date})"))
            .unwrap_or_default();
        println!("Descargada: sí{date}");
    } else {
        println!(
            "Descargada: no — descárgala con `terracorsa regions download {}`",
            region.id
        );
    }
    Ok(())
}

fn regions_import(id: &str, pbf: &Path) -> CliResult {
    if !pbf.is_file() {
        return Err(format!("no existe el fichero {}", pbf.display()));
    }
    let catalog = load_catalog()?;
    let region = catalog
        .get(id)
        .cloned()
        .ok_or_else(|| format!("la región '{id}' no existe en el índice de Geofabrik"))?;
    let store = RegionStore::default();
    std::fs::create_dir_all(store.region_dir(id)).map_err(|error| error.to_string())?;
    let dest = store.pbf_path(id);
    if dest.as_path() != pbf {
        std::fs::copy(pbf, &dest)
            .map_err(|error| format!("no se pudo copiar {}: {error}", pbf.display()))?;
    }
    let size = std::fs::metadata(&dest)
        .map_err(|error| error.to_string())?
        .len();
    let md5 = file_md5(&dest).map_err(|error| error.to_string())?;
    let mut state = RegionState::downloading(id);
    state.md5 = Some(md5);
    state.size_bytes = Some(size);
    state.downloaded_at_unix = Some(unix_now());
    store
        .write_state(&state)
        .map_err(|error| error.to_string())?;
    store
        .write_region_meta(&region)
        .map_err(|error| error.to_string())?;

    println!("Troceando {} ({}) ...", region.name, human_bytes(size));
    let started = Instant::now();
    let downloader = RegionDownloader::new(store.clone(), Arc::new(CurlHttpTransport::default()));
    let stats = downloader
        .chunk_existing(&region)
        .map_err(|error| error.to_string())?;
    println!("  Celdas: {} ({})", stats.cells, human_bytes(stats.bytes));
    println!(
        "  Vías: {} | Nodos con coordenadas: {}",
        stats.ways, stats.nodes
    );
    println!("  Tiempo: {:.1} s", started.elapsed().as_secs_f64());
    println!("  Carpeta: {}", store.region_dir(id).display());
    Ok(())
}

fn regions_rechunk(id: &str) -> CliResult {
    let store = RegionStore::default();
    let region = store.read_region_meta(id).ok_or_else(|| {
        format!(
            "la región '{id}' no está descargada ({}); descárgala con \
             `terracorsa regions download {id}`",
            store.region_dir(id).display()
        )
    })?;
    let pbf = store.pbf_path(id);
    if !pbf.is_file() {
        return Err(format!(
            "falta el extracto {}; vuelve a descargar la región con `terracorsa regions download {id}`",
            pbf.display()
        ));
    }
    let state = store.read_state(id);
    let previous = state
        .as_ref()
        .map(|state| {
            if state.is_chunk_filter_stale() {
                format!("filtro v{} (antiguo)", state.filter_version)
            } else {
                format!("filtro v{}", state.filter_version)
            }
        })
        .unwrap_or_else(|| "sin trocear".to_string());
    println!(
        "Volviendo a trocear {} con el filtro actual (v{}), sin descargarla otra vez; \
         antes estaba con {previous} ...",
        region.name, REGION_FILTER_VERSION
    );
    let started = Instant::now();
    let downloader = RegionDownloader::new(store.clone(), Arc::new(CurlHttpTransport::default()));
    let stats = downloader
        .chunk_existing(&region)
        .map_err(|error| error.to_string())?;
    println!("  Celdas: {} ({})", stats.cells, human_bytes(stats.bytes));
    println!(
        "  Vías: {} | Nodos con coordenadas: {}",
        stats.ways, stats.nodes
    );
    println!("  Tiempo: {:.1} s", started.elapsed().as_secs_f64());
    println!(
        "  Carpeta: {}",
        store.region_dir(region.id.as_str()).display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::build_footer;

    #[test]
    fn footer_con_ram_y_tamano_kn5() {
        let linea = build_footer(Some(4876.0), 1_395_864_371);
        assert!(linea.contains("4876 MB"), "linea: {linea}");
        assert!(linea.contains("GB"), "linea: {linea}");
    }

    #[test]
    fn footer_sin_ram() {
        let linea = build_footer(None, 0);
        assert!(linea.contains("n/d"), "linea: {linea}");
    }
}
