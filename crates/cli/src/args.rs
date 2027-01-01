// SPDX-License-Identifier: AGPL-3.0-or-later

use std::path::PathBuf;

use terracorsa_pipeline::kn5tool::render::{FreeCamera, TopView};
use terracorsa_pipeline::share_code::{CodeMode, TrackCode};
use terracorsa_pipeline::{
    RouteStyle, StageCorners, StageRelief, StageSurface, StageVillages,
};

#[derive(Debug, Clone, PartialEq)]
pub enum CliCommand {
    Estimate(EstimateArgs),
    Build(BuildArgs),
    Buscar(BuscarArgs),
    Route(RouteArgs),
    Render(RenderArgs),
    Demo(DemoArgs),
    Regions(RegionsArgs),
    Textures(TexturesArgs),
    DetectMarkings(DetectMarkingsArgs),
    Audit(AuditArgs),
    Kn5(Kn5Command),
    Horizon(HorizonArgs),
    Help,
}

/// `kn5`: look inside, paint and compare any Assetto Corsa track.
#[derive(Debug, Clone, PartialEq)]
pub enum Kn5Command {
    Info(Kn5InfoArgs),
    Render(Kn5RenderArgs),
    Compare(Kn5CompareArgs),
}

/// `kn5 info <carpeta|fichero.kn5> [--json]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5InfoArgs {
    pub track: PathBuf,
    pub json: bool,
}

/// `kn5 render <carpeta> --out <dir> [...]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5RenderArgs {
    pub track: PathBuf,
    pub out: PathBuf,
    /// Stations along the AI line; 0 renders none.
    pub along_ai: usize,
    pub cameras: Vec<FreeCamera>,
    pub top: Option<TopView>,
    pub width: usize,
    pub height: usize,
}

/// `kn5 compare <pista_a> <pista_b> --out <dir> [...]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5CompareArgs {
    pub a: PathBuf,
    pub b: PathBuf,
    pub out: PathBuf,
    pub stations: usize,
    pub width: usize,
    pub height: usize,
}

/// `horizon`: paints the landscape rings from the driver's eye on a made-up relief, to check the
/// distant ground and where the sky meets it, without the game.
#[derive(Debug, Clone, PartialEq)]
pub struct HorizonArgs {
    /// Folder for the PNGs.
    pub shots: PathBuf,
    pub width: usize,
    pub height: usize,
    /// Distance from the box to the edge of the far ring, in kilometres.
    pub horizon_km: f64,
    /// Compass headings of the panoramas, in degrees.
    pub headings: Vec<f64>,
    /// Vertical field of view of each panorama, in degrees.
    pub fov_deg: f64,
}

/// `audit`: headless drivability check of an already exported track folder, or `--data` for the
/// game-data check of the same folder.
#[derive(Debug, Clone, PartialEq)]
pub struct AuditArgs {
    /// Folder with the track's `.kn5` and `ai/fast_lane.ai`.
    pub track: PathBuf,
    /// Print the report as JSON instead of the text summary.
    pub json: bool,
    /// Check the game data (`.ini`, `.ai`, `ui_track.json`, `ext_config.ini`) instead of the
    /// drivable profile.
    pub data: bool,
    /// Also write the per-metre profile as CSV here.
    pub csv: Option<PathBuf>,
    /// Also write a top-view PNG around `x,z` with `radius` metres of road into `out.png`.
    pub plan: Option<PlanArgs>,
    /// Also audit the roadside furniture (posts, curve panels, barriers, plates) against the norms.
    pub furniture: bool,
    /// Posted speed limit of the road (`km/h`) the curve furniture is judged with. Without it the
    /// audit uses the generic limit of a conventional road, which is stricter than a slower one.
    pub limit_kmh: Option<u16>,
    /// Also run the ground check: ground rising over a pavement, kerb or carriageway edge.
    pub ground: bool,
    /// Also model the cost of a frame along the AI line: draw calls, triangles and the screen area
    /// the cards of the vegetation lay over each other, split by family.
    pub draw: bool,
    /// Look at the track as a driver would and list its faults, worst first.
    pub exam: bool,
    /// Walk every carriageway and list its steps and the walls standing in it.
    pub walk: bool,
    /// With `exam`: folder for a picture from the driver's seat of each of the worst faults.
    pub shots: Option<PathBuf>,
    /// With `shots`: how many of the worst faults get a picture.
    pub max_shots: usize,
}

/// `--plan x,z,radius,out.png`.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanArgs {
    pub x: f32,
    pub z: f32,
    pub radius: f32,
    pub out: PathBuf,
}

/// `buscar`: tramos de rally dentro de una caja, con todos los filtros opcionales.
#[derive(Debug, Clone, PartialEq)]
pub struct BuscarArgs {
    pub bbox: [f64; 4],
    pub surface: Option<StageSurface>,
    /// Longitud mínima y máxima pedidas, en kilómetros.
    pub km_min: Option<f64>,
    pub km_max: Option<f64>,
    pub corners: Option<StageCorners>,
    pub relief: Option<StageRelief>,
    pub villages: Option<StageVillages>,
    pub online: bool,
}

/// `render`: builds the preview of a track in memory and paints it from fixed cameras.
#[derive(Debug, Clone, PartialEq)]
pub struct RenderArgs {
    /// The track to build, with the same options as `build` (`--out` is where the preview
    /// writes its working files).
    pub build: BuildArgs,
    /// `name:lat,lon,height,heading,pitch[,fov]`, one per `--cam`.
    pub cams: Vec<String>,
    /// File with one camera per line, same format.
    pub cams_file: Option<PathBuf>,
    pub width: usize,
    pub height: usize,
    /// Folder for the PNGs.
    pub shots: PathBuf,
    /// Pixels `x,y` whose mesh is reported for every camera (`--pick`, repeatable).
    pub picks: Vec<(usize, usize)>,
    /// `lat,lon,size_m`: also paint the surface core's planar map seen from above (`plan.png`).
    pub plan: Option<(f64, f64, f64)>,
    /// `lat,lon,span_m,step_m`: cameras along the route around that point (`--route-cams`).
    pub route_cams: Option<(f64, f64, f64, f64)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DetectMarkingsArgs {
    pub bbox: [f64; 4],
    pub waypoints: Vec<[f64; 2]>,
    pub mode: String,
    pub out: PathBuf,
    pub levels: Vec<u8>,
    pub online: bool,
    pub debug_png: bool,
    pub max_stretches: Option<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TexturesArgs {
    pub command: TexturesCommand,
}

#[derive(Debug, Clone, PartialEq)]
pub enum TexturesCommand {
    /// `textures status`
    Status,
    /// `textures download`
    Download,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RegionsArgs {
    pub command: RegionsCommand,
}

#[derive(Debug, Clone, PartialEq)]
pub enum RegionsCommand {
    /// `regions list [--parent <id>]`
    List { parent: Option<String> },
    /// `regions download <id>`
    Download { id: String },
    /// `regions status`
    Status,
    /// `regions remove <id>`
    Remove { id: String },
    /// `regions which <min_lat,min_lon,max_lat,max_lon>`
    Which { bbox: [f64; 4] },
    /// `regions import <id> <archivo.osm.pbf>`
    Import { id: String, pbf: PathBuf },
    /// `regions rechunk <id>`
    Rechunk { id: String },
}

#[derive(Debug, Clone, PartialEq)]
pub struct EstimateArgs {
    pub bbox: [f64; 4],
    pub profile: Option<String>,
    pub json: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BuildArgs {
    /// Slug of the track. `None` lets a shared code or a GPX file name it.
    pub name: Option<String>,
    /// `rally`, `circuit` or `freeroam`. `None` means a shared code decides, or `rally`.
    pub mode: Option<String>,
    /// `low`, `medium` or `fast`. `None` means a shared code decides, or `medium`.
    pub profile: Option<String>,
    pub out: PathBuf,
    pub bbox: Option<[f64; 4]>,
    /// Route points `[lat, lon]` for `rally` and `circuit`, which an empty list lets the router
    /// choose; in `freeroam` they are the polygon of the requested area.
    pub waypoints: Vec<[f64; 2]>,
    pub live_csp: bool,
    pub sim: String,
    pub online: bool,
    /// Accept a flat track when the area has no elevation data, instead of failing.
    pub allow_flat: bool,
    /// Complete OSM with the IGN's official road network (lanes, width, surface).
    pub official_roads: bool,
    /// Complete OSM's buildings out of the Catastro; on unless `--no-catastro-buildings`.
    pub fill_catastro_buildings: bool,
    /// Experimental: single surface mesh per tile; on unless `--no-surface-core`.
    pub surface_core: bool,
    /// Route style: which kinds of way the route may use. `None` means Auto.
    pub style: Option<RouteStyle>,
    /// Text code to share a track (`terracorsa:v1/tramo/…`), instead of mode, points and box.
    pub code: Option<String>,
    /// GPX file whose trace becomes the points of the stage, one every 400 m.
    pub gpx: Option<PathBuf>,
}

/// `route`: the road graph and the route the waypoints describe, without building anything.
#[derive(Debug, Clone, PartialEq)]
pub struct RouteArgs {
    pub bbox: [f64; 4],
    pub waypoints: Vec<[f64; 2]>,
    /// Route style: which kinds of way the route may use. `None` means Auto.
    pub style: Option<RouteStyle>,
    pub online: bool,
    /// Print the report as JSON instead of the text summary.
    pub json: bool,
    /// Also write the route as `lat,lon` per line, in the format `--waypoints` takes.
    pub out: Option<PathBuf>,
}

/// Route style names the CLI and the shared track code accept.
pub fn parse_route_style(raw: &str) -> Result<RouteStyle, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "" | "auto" => Ok(RouteStyle::Auto),
        "carretera" | "full_road" | "fullroad" | "road" => Ok(RouteStyle::FullRoad),
        "mixto" | "mixed_gravel" | "mixedgravel" | "mixed" | "gravel" => {
            Ok(RouteStyle::MixedGravel)
        }
        "urbano" | "urban_circuit" | "urbancircuit" | "urban" => Ok(RouteStyle::UrbanCircuit),
        other => Err(format!(
            "Invalid route style '{other}'. Expected auto, carretera, mixto or urbano."
        )),
    }
}

/// A name the command line can use as a track folder: ASCII letters, digits and underscores.
fn slugify(raw: &str) -> String {
    let mut out = String::new();
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
        } else if !out.ends_with('_') {
            out.push('_');
        }
    }
    out.trim_matches('_').to_string()
}

/// Fills what the command line left unsaid from a shared code (and from the GPX file name), so the
/// rest of the program sees one plain set of options. A flag written on this command always wins
/// over what the code carries.
///
/// Returns the resolved options and the things the user has to be told about the code.
pub fn resolve_build_args(mut args: BuildArgs) -> Result<(BuildArgs, Vec<String>), String> {
    let mut notes = Vec::new();
    if let Some(text) = args.code.take() {
        if !args.waypoints.is_empty() {
            return Err("usa --waypoints o --code, no los dos".to_string());
        }
        if args.gpx.is_some() {
            return Err("usa --gpx o --code, no los dos".to_string());
        }
        let code = TrackCode::parse(&text).map_err(|error| error.to_string())?;
        args.waypoints = match code.mode {
            CodeMode::Stage | CodeMode::Circuit => code.points.clone(),
            CodeMode::FreeRoam => Vec::new(),
        };
        if args.mode.is_none() {
            args.mode = Some(
                match code.mode {
                    CodeMode::Stage => "rally",
                    CodeMode::Circuit => "circuit",
                    CodeMode::FreeRoam => "freeroam",
                }
                .to_string(),
            );
        }
        if args.bbox.is_none() {
            args.bbox = code.build_bbox();
        }
        if args.style.is_none() {
            args.style = code.style;
        }
        if args.profile.is_none() {
            args.profile = code.profile.clone();
        }
        if args.name.is_none() {
            args.name = code
                .name
                .as_deref()
                .map(slugify)
                .filter(|name| !name.is_empty());
        }
        for warning in &code.warnings {
            notes.push(format!("{} · {}", warning.spanish(), warning.english()));
        }
    }
    if args.name.is_none() {
        args.name = args
            .gpx
            .as_deref()
            .and_then(|path| path.file_stem())
            .and_then(|stem| stem.to_str())
            .map(slugify)
            .filter(|name| !name.is_empty());
    }
    if args.name.is_none() {
        args.name = Some("compartido".to_string());
    }
    if args.mode.is_none() {
        args.mode = Some("rally".to_string());
    }
    if args.profile.is_none() {
        args.profile = Some("medium".to_string());
    }
    Ok((args, notes))
}

/// Parses `lat,lon;lat,lon;...` into route points.
pub fn parse_waypoints(s: &str) -> Result<Vec<[f64; 2]>, String> {
    s.split(';')
        .map(str::trim)
        .filter(|point| !point.is_empty())
        .map(|point| {
            let (lat, lon) = point
                .split_once(',')
                .ok_or_else(|| format!("Invalid waypoint '{point}'. Expected lat,lon"))?;
            let lat = lat
                .trim()
                .parse::<f64>()
                .map_err(|e| format!("Invalid waypoint latitude '{lat}': {e}"))?;
            let lon = lon
                .trim()
                .parse::<f64>()
                .map_err(|e| format!("Invalid waypoint longitude '{lon}': {e}"))?;
            Ok([lat, lon])
        })
        .collect()
}

#[derive(Debug, Clone, PartialEq)]
pub struct DemoArgs {
    pub out: PathBuf,
    pub mode: String,
    pub profile: String,
    pub live_csp: bool,
    pub sim: String,
    pub online: bool,
}

pub fn parse_bbox(s: &str) -> Result<[f64; 4], String> {
    let parts: Vec<&str> = s.split(',').map(|p| p.trim()).collect();
    if parts.len() != 4 {
        return Err(format!(
            "Invalid bbox '{}'. Expected min_lat,min_lon,max_lat,max_lon",
            s
        ));
    }
    let min_lat = parts[0]
        .parse::<f64>()
        .map_err(|e| format!("Invalid min_lat: {e}"))?;
    let min_lon = parts[1]
        .parse::<f64>()
        .map_err(|e| format!("Invalid min_lon: {e}"))?;
    let max_lat = parts[2]
        .parse::<f64>()
        .map_err(|e| format!("Invalid max_lat: {e}"))?;
    let max_lon = parts[3]
        .parse::<f64>()
        .map_err(|e| format!("Invalid max_lon: {e}"))?;
    Ok([min_lat, min_lon, max_lat, max_lon])
}

pub fn parse_args<I>(args: I) -> Result<CliCommand, String>
where
    I: IntoIterator<Item = String>,
{
    let mut iter = args.into_iter();
    let _bin = iter.next();
    let sub = match iter.next() {
        Some(s) => s,
        None => return Ok(CliCommand::Help),
    };

    if sub == "-h" || sub == "--help" || sub == "help" {
        return Ok(CliCommand::Help);
    }

    let rest: Vec<String> = iter.collect();
    match sub.as_str() {
        "estimate" => parse_estimate(&rest),
        "build" => parse_build(&rest),
        "buscar" => parse_buscar(&rest),
        "route" => parse_route(&rest),
        "render" => parse_render(&rest),
        "demo" => parse_demo(&rest),
        "regions" => parse_regions(&rest),
        "textures" => parse_textures(&rest),
        "detect-markings" => parse_detect_markings(&rest),
        "audit" => parse_audit(&rest),
        "kn5" => parse_kn5(&rest),
        "horizon" => parse_horizon(&rest),
        other => Err(format!("Unknown subcommand '{}'. Use --help for usage.", other)),
    }
}

/// `kn5 info|render|compare ...`.
fn parse_kn5(args: &[String]) -> Result<CliCommand, String> {
    let Some(sub) = args.first() else {
        return Err(
            "Missing kn5 subcommand. Use kn5 info, kn5 render or kn5 compare.".to_string(),
        );
    };
    let rest = &args[1..];
    match sub.as_str() {
        "-h" | "--help" | "help" => Ok(CliCommand::Help),
        "info" => parse_kn5_info(rest),
        "render" => parse_kn5_render(rest),
        "compare" => parse_kn5_compare(rest),
        other => Err(format!(
            "Unknown kn5 subcommand '{}'. Use info, render or compare.",
            other
        )),
    }
}

fn parse_kn5_info(args: &[String]) -> Result<CliCommand, String> {
    let mut track: Option<PathBuf> = None;
    let mut json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--json" => json = true,
            "-h" | "--help" => return Ok(CliCommand::Help),
            other if other.starts_with('-') => {
                return Err(format!("Unknown option '{}' for kn5 info", other))
            }
            folder => {
                if track.is_some() {
                    return Err(format!(
                        "kn5 info takes one track folder or .kn5 file, got a second one: '{folder}'"
                    ));
                }
                track = Some(PathBuf::from(folder));
            }
        }
        i += 1;
    }
    let track = track.ok_or_else(|| "Missing required <carpeta_pista> for kn5 info".to_string())?;
    Ok(CliCommand::Kn5(Kn5Command::Info(Kn5InfoArgs { track, json })))
}

fn parse_kn5_render(args: &[String]) -> Result<CliCommand, String> {
    let mut track: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut along_ai = 0_usize;
    let mut cameras: Vec<FreeCamera> = Vec::new();
    let mut top: Option<TopView> = None;
    let (mut width, mut height) = (960_usize, 540_usize);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "--along-ai" => {
                let value = take_val(args, &mut i, "--along-ai")?;
                along_ai = value
                    .parse::<usize>()
                    .map_err(|e| format!("Invalid --along-ai '{value}': {e}"))?;
                if along_ai == 0 || along_ai > 64 {
                    return Err(format!(
                        "Invalid --along-ai '{along_ai}': use 1 to 64 stations"
                    ));
                }
            }
            "--cam" => {
                let value = take_val(args, &mut i, "--cam")?;
                let name = format!("cam-{:02}", cameras.len());
                cameras.push(FreeCamera::parse(&name, &value)?);
            }
            "--top" => top = Some(TopView::parse(&take_val(args, &mut i, "--top")?)?),
            "--size" => {
                let (w, h) = parse_size_pair(&take_val(args, &mut i, "--size")?)?;
                width = w;
                height = h;
            }
            "-h" | "--help" => return Ok(CliCommand::Help),
            other if other.starts_with('-') => {
                return Err(format!("Unknown option '{}' for kn5 render", other))
            }
            folder => {
                if track.is_some() {
                    return Err(format!(
                        "kn5 render takes one track folder, got a second one: '{folder}'"
                    ));
                }
                track = Some(PathBuf::from(folder));
            }
        }
        i += 1;
    }
    let track = track.ok_or_else(|| "Missing required <carpeta_pista> for kn5 render".to_string())?;
    let out = out.ok_or_else(|| "Missing required --out <dir> for kn5 render".to_string())?;
    Ok(CliCommand::Kn5(Kn5Command::Render(Kn5RenderArgs {
        track,
        out,
        along_ai,
        cameras,
        top,
        width,
        height,
    })))
}

fn parse_kn5_compare(args: &[String]) -> Result<CliCommand, String> {
    let mut tracks: Vec<PathBuf> = Vec::new();
    let mut out: Option<PathBuf> = None;
    let mut stations = 8_usize;
    let (mut width, mut height) = (960_usize, 540_usize);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "--stations" => {
                let value = take_val(args, &mut i, "--stations")?;
                stations = value
                    .parse::<usize>()
                    .map_err(|e| format!("Invalid --stations '{value}': {e}"))?;
                if stations == 0 || stations > 64 {
                    return Err(format!(
                        "Invalid --stations '{stations}': use 1 to 64 stations"
                    ));
                }
            }
            "--size" => {
                let (w, h) = parse_size_pair(&take_val(args, &mut i, "--size")?)?;
                width = w;
                height = h;
            }
            "-h" | "--help" => return Ok(CliCommand::Help),
            other if other.starts_with('-') => {
                return Err(format!("Unknown option '{}' for kn5 compare", other))
            }
            folder => tracks.push(PathBuf::from(folder)),
        }
        i += 1;
    }
    if tracks.len() != 2 {
        return Err(format!(
            "kn5 compare takes two track folders, got {}",
            tracks.len()
        ));
    }
    let out = out.ok_or_else(|| "Missing required --out <dir> for kn5 compare".to_string())?;
    Ok(CliCommand::Kn5(Kn5Command::Compare(Kn5CompareArgs {
        a: tracks[0].clone(),
        b: tracks[1].clone(),
        out,
        stations,
        width,
        height,
    })))
}

/// `WxH`, with the sizes the check renders accept.
fn parse_size_pair(value: &str) -> Result<(usize, usize), String> {
    let (w, h) = value
        .split_once(['x', 'X'])
        .ok_or_else(|| format!("Invalid --size '{value}'. Expected WxH, e.g. 960x540"))?;
    let width = w
        .trim()
        .parse::<usize>()
        .map_err(|e| format!("Invalid --size width '{w}': {e}"))?;
    let height = h
        .trim()
        .parse::<usize>()
        .map_err(|e| format!("Invalid --size height '{h}': {e}"))?;
    if !(64..=4096).contains(&width) || !(64..=4096).contains(&height) {
        return Err(format!(
            "Invalid --size '{value}': both sides must be 64 to 4096 pixels"
        ));
    }
    Ok((width, height))
}

fn take_val(args: &[String], i: &mut usize, flag: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("Missing value after {}", flag))
}

fn parse_estimate(args: &[String]) -> Result<CliCommand, String> {
    let mut bbox: Option<[f64; 4]> = None;
    let mut profile: Option<String> = None;
    let mut json = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--bbox" => bbox = Some(parse_bbox(&take_val(args, &mut i, "--bbox")?)?),
            "--profile" => profile = Some(take_val(args, &mut i, "--profile")?),
            "--json" => json = true,
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for estimate", unknown)),
        }
        i += 1;
    }
    let bbox = bbox.ok_or_else(|| "Missing required --bbox min_lat,min_lon,max_lat,max_lon".to_string())?;
    Ok(CliCommand::Estimate(EstimateArgs {
        bbox,
        profile,
        json,
    }))
}

fn parse_buscar(args: &[String]) -> Result<CliCommand, String> {
    let mut bbox: Option<[f64; 4]> = None;
    let mut surface = None;
    let mut km_min = None;
    let mut km_max = None;
    let mut corners = None;
    let mut relief = None;
    let mut villages = None;
    let mut online = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--bbox" => bbox = Some(parse_bbox(&take_val(args, &mut i, "--bbox")?)?),
            "--firme" => {
                let raw = take_val(args, &mut i, "--firme")?;
                surface = Some(match raw.trim().to_ascii_lowercase().as_str() {
                    "asfalto" | "asphalt" => StageSurface::Asphalt,
                    "tierra" | "dirt" => StageSurface::Dirt,
                    "mixto" | "mixed" => StageSurface::Mixed,
                    other => return Err(format!("Invalid --firme '{other}'. Use asfalto, tierra or mixto")),
                });
            }
            "--km" => {
                let raw = take_val(args, &mut i, "--km")?;
                let (lo, hi) = parse_km_range(&raw)?;
                km_min = Some(lo);
                km_max = Some(hi);
            }
            "--curvas" => {
                let raw = take_val(args, &mut i, "--curvas")?;
                corners = Some(match raw.trim().to_ascii_lowercase().as_str() {
                    "rapido" | "rápido" | "fast" => StageCorners::Fast,
                    "medio" | "medium" => StageCorners::Medium,
                    "revirado" | "twisty" => StageCorners::Twisty,
                    other => return Err(format!("Invalid --curvas '{other}'. Use rapido, medio or revirado")),
                });
            }
            "--desnivel" => {
                let raw = take_val(args, &mut i, "--desnivel")?;
                relief = Some(match raw.trim().to_ascii_lowercase().as_str() {
                    "llano" | "flat" => StageRelief::Flat,
                    "medio" | "medium" => StageRelief::Medium,
                    "montana" | "montaña" | "mountain" => StageRelief::Mountain,
                    other => return Err(format!("Invalid --desnivel '{other}'. Use llano, medio or montana")),
                });
            }
            "--pueblos" => {
                let raw = take_val(args, &mut i, "--pueblos")?;
                villages = Some(match raw.trim().to_ascii_lowercase().as_str() {
                    "evitar" | "avoid" => StageVillages::Avoid,
                    "permitir" | "allow" => StageVillages::Allow,
                    other => return Err(format!("Invalid --pueblos '{other}'. Use evitar or permitir")),
                });
            }
            "--online" => online = true,
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for buscar", unknown)),
        }
        i += 1;
    }
    let bbox =
        bbox.ok_or_else(|| "Missing required --bbox min_lat,min_lon,max_lat,max_lon".to_string())?;
    if let (Some(lo), Some(hi)) = (km_min, km_max) {
        if !lo.is_finite() || !hi.is_finite() || lo <= 0.0 || hi <= 0.0 {
            return Err("Invalid --km: lengths must be positive numbers".to_string());
        }
        if lo > hi {
            return Err(format!("Invalid --km '{lo}-{hi}': the minimum is larger than the maximum"));
        }
    }
    Ok(CliCommand::Buscar(BuscarArgs {
        bbox,
        surface,
        km_min,
        km_max,
        corners,
        relief,
        villages,
        online,
    }))
}

/// `8` es «unos 8 km»; `6-10` es el rango de 6 a 10 km.
fn parse_km_range(raw: &str) -> Result<(f64, f64), String> {
    let raw = raw.trim();
    let parse = |value: &str| -> Result<f64, String> {
        let km = value
            .trim()
            .replace(',', ".")
            .parse::<f64>()
            .map_err(|e| format!("Invalid --km '{raw}': {e}"))?;
        if !km.is_finite() || km <= 0.0 {
            return Err(format!("Invalid --km '{raw}': lengths must be positive"));
        }
        Ok(km)
    };
    match raw.split_once('-') {
        Some((lo, hi)) => Ok((parse(lo)?, parse(hi)?)),
        None => {
            let km = parse(raw)?;
            Ok((km, km))
        }
    }
}

fn parse_build(args: &[String]) -> Result<CliCommand, String> {
    let mut name: Option<String> = None;
    let mut mode: Option<String> = None;
    let mut profile: Option<String> = None;
    let mut out: Option<PathBuf> = None;
    let mut bbox: Option<[f64; 4]> = None;
    let mut waypoints: Vec<[f64; 2]> = Vec::new();
    let mut live_csp = false;
    let mut sim = "ac".to_string();
    let mut online = false;
    let mut allow_flat = false;
    let mut official_roads = false;
    let mut fill_catastro_buildings = true;
    let mut surface_core = true;
    let mut style: Option<RouteStyle> = None;
    let mut code: Option<String> = None;
    let mut gpx: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--name" => name = Some(take_val(args, &mut i, "--name")?),
            "--mode" => mode = Some(take_val(args, &mut i, "--mode")?),
            "--style" => style = Some(parse_route_style(&take_val(args, &mut i, "--style")?)?),
            "--profile" => profile = Some(take_val(args, &mut i, "--profile")?),
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "--bbox" => bbox = Some(parse_bbox(&take_val(args, &mut i, "--bbox")?)?),
            "--waypoints" => {
                waypoints = parse_waypoints(&take_val(args, &mut i, "--waypoints")?)?
            }
            "--code" => code = Some(take_val(args, &mut i, "--code")?),
            "--gpx" => gpx = Some(PathBuf::from(take_val(args, &mut i, "--gpx")?)),
            "--live-csp" => live_csp = true,
            "--sim" => sim = take_val(args, &mut i, "--sim")?,
            "--online" => online = true,
            "--allow-flat" => allow_flat = true,
            "--official-roads" => official_roads = true,
            "--no-catastro-buildings" => fill_catastro_buildings = false,
            "--surface-core" => surface_core = true,
            "--no-surface-core" => surface_core = false,
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for build", unknown)),
        }
        i += 1;
    }

    let out = out.ok_or_else(|| "Missing required --out <dir>".to_string())?;

    Ok(CliCommand::Build(BuildArgs {
        name,
        mode,
        profile,
        out,
        bbox,
        waypoints,
        live_csp,
        sim,
        online,
        allow_flat,
        official_roads,
        fill_catastro_buildings,
        surface_core,
        style,
        code,
        gpx,
    }))
}

/// `render` takes every `build` option plus its own: `--cam` (repeatable), `--cams <file>`,
/// `--size WxH` and `--shots <dir>`.
fn parse_render(args: &[String]) -> Result<CliCommand, String> {
    let mut cams: Vec<String> = Vec::new();
    let mut cams_file: Option<PathBuf> = None;
    let mut width = 1600usize;
    let mut height = 900usize;
    let mut shots: Option<PathBuf> = None;
    let mut picks: Vec<(usize, usize)> = Vec::new();
    let mut plan: Option<(f64, f64, f64)> = None;
    let mut route_cams: Option<(f64, f64, f64, f64)> = None;
    let mut rest: Vec<String> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--cam" => cams.push(take_val(args, &mut i, "--cam")?),
            "--cams" => cams_file = Some(PathBuf::from(take_val(args, &mut i, "--cams")?)),
            "--shots" => shots = Some(PathBuf::from(take_val(args, &mut i, "--shots")?)),
            "--plan" => {
                let value = take_val(args, &mut i, "--plan")?;
                let numbers: Vec<f64> = value
                    .split(',')
                    .map(|v| v.trim().parse::<f64>())
                    .collect::<Result<_, _>>()
                    .map_err(|e| format!("Invalid --plan '{value}': {e}"))?;
                let [lat, lon, size] = numbers[..] else {
                    return Err(format!("Invalid --plan '{value}'. Expected lat,lon,size_m"));
                };
                plan = Some((lat, lon, size));
            }
            "--route-cams" => {
                let value = take_val(args, &mut i, "--route-cams")?;
                let numbers: Vec<f64> = value
                    .split(',')
                    .map(|v| v.trim().parse::<f64>())
                    .collect::<Result<_, _>>()
                    .map_err(|e| format!("Invalid --route-cams '{value}': {e}"))?;
                let [lat, lon, span, step] = numbers[..] else {
                    return Err(format!(
                        "Invalid --route-cams '{value}'. Expected lat,lon,span_m,step_m"
                    ));
                };
                route_cams = Some((lat, lon, span, step));
            }
            "--pick" => {
                let value = take_val(args, &mut i, "--pick")?;
                let (x, y) = value
                    .split_once(',')
                    .ok_or_else(|| format!("Invalid --pick '{value}'. Expected x,y in pixels"))?;
                let x = x
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --pick x '{x}': {e}"))?;
                let y = y
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --pick y '{y}': {e}"))?;
                picks.push((x, y));
            }
            "--size" => {
                let value = take_val(args, &mut i, "--size")?;
                let (w, h) = value
                    .split_once(['x', 'X'])
                    .ok_or_else(|| format!("Invalid --size '{value}'. Expected WxH, e.g. 1600x900"))?;
                width = w
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --size width '{w}': {e}"))?;
                height = h
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --size height '{h}': {e}"))?;
            }
            "-h" | "--help" => return Ok(CliCommand::Help),
            other => rest.push(other.to_string()),
        }
        i += 1;
    }
    if cams.is_empty() && cams_file.is_none() && plan.is_none() && route_cams.is_none() {
        return Err("render needs at least one --cam name:lat,lon,height,heading,pitch or a --cams file".to_string());
    }
    let shots = shots.ok_or_else(|| "Missing required --shots <dir> for the PNGs".to_string())?;
    let build = match parse_build(&rest)? {
        CliCommand::Build(build) => build,
        _ => return Ok(CliCommand::Help),
    };
    Ok(CliCommand::Render(RenderArgs {
        build,
        cams,
        cams_file,
        width,
        height,
        shots,
        picks,
        plan,
        route_cams,
    }))
}

fn parse_demo(args: &[String]) -> Result<CliCommand, String> {
    let mut out: Option<PathBuf> = None;
    let mut mode = "rally".to_string();
    let mut profile = "medium".to_string();
    let mut live_csp = false;
    let mut sim = "ac".to_string();
    let mut online = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "--mode" => mode = take_val(args, &mut i, "--mode")?,
            "--profile" => profile = take_val(args, &mut i, "--profile")?,
            "--live-csp" => live_csp = true,
            "--sim" => sim = take_val(args, &mut i, "--sim")?,
            "--online" => online = true,
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for demo", unknown)),
        }
        i += 1;
    }

    let out = out.ok_or_else(|| "Missing required --out <dir>".to_string())?;
    Ok(CliCommand::Demo(DemoArgs {
        out,
        mode,
        profile,
        live_csp,
        sim,
        online,
    }))
}

fn parse_levels(s: &str) -> Result<Vec<u8>, String> {
    let mut levels = Vec::new();
    for part in s.split(',').map(str::trim).filter(|p| !p.is_empty()) {
        let level = part
            .parse::<u8>()
            .map_err(|e| format!("Invalid grid level '{part}': {e}"))?;
        if level > 22 {
            return Err(format!("Grid level {level} out of range [0, 22]"));
        }
        if !levels.contains(&level) {
            levels.push(level);
        }
    }
    if levels.is_empty() {
        return Err("Expected at least one grid level (e.g. 16,17)".to_string());
    }
    Ok(levels)
}

/// `route`: ways, waypoints and the route between them, without building anything.
fn parse_route(args: &[String]) -> Result<CliCommand, String> {
    let mut bbox: Option<[f64; 4]> = None;
    let mut waypoints: Vec<[f64; 2]> = Vec::new();
    let mut style: Option<RouteStyle> = None;
    let mut online = false;
    let mut json = false;
    let mut out: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--bbox" => bbox = Some(parse_bbox(&take_val(args, &mut i, "--bbox")?)?),
            "--waypoints" => {
                waypoints = parse_waypoints(&take_val(args, &mut i, "--waypoints")?)?
            }
            "--style" => style = Some(parse_route_style(&take_val(args, &mut i, "--style")?)?),
            "--online" => online = true,
            "--json" => json = true,
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for route", unknown)),
        }
        i += 1;
    }

    let bbox = bbox
        .ok_or_else(|| "Missing required --bbox min_lat,min_lon,max_lat,max_lon".to_string())?;
    if waypoints.len() < 2 {
        return Err("route needs at least two waypoints in --waypoints".to_string());
    }
    Ok(CliCommand::Route(RouteArgs {
        bbox,
        waypoints,
        style,
        online,
        json,
        out,
    }))
}

fn parse_detect_markings(args: &[String]) -> Result<CliCommand, String> {
    let mut bbox: Option<[f64; 4]> = None;
    let mut waypoints: Vec<[f64; 2]> = Vec::new();
    let mut mode = "rally".to_string();
    let mut out: Option<PathBuf> = None;
    let mut levels = vec![17_u8];
    let mut online = false;
    let mut debug_png = false;
    let mut max_stretches: Option<usize> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--bbox" => bbox = Some(parse_bbox(&take_val(args, &mut i, "--bbox")?)?),
            "--waypoints" => {
                waypoints = parse_waypoints(&take_val(args, &mut i, "--waypoints")?)?
            }
            "--mode" => mode = take_val(args, &mut i, "--mode")?,
            "--out" => out = Some(PathBuf::from(take_val(args, &mut i, "--out")?)),
            "--levels" => levels = parse_levels(&take_val(args, &mut i, "--levels")?)?,
            "--online" => online = true,
            "--debug-png" => debug_png = true,
            "--max-stretches" => {
                let raw = take_val(args, &mut i, "--max-stretches")?;
                let val = raw
                    .parse::<usize>()
                    .map_err(|e| format!("Invalid --max-stretches '{raw}': {e}"))?;
                max_stretches = Some(val.max(1));
            }
            "-h" | "--help" => return Ok(CliCommand::Help),
            unknown => return Err(format!("Unknown option '{}' for detect-markings", unknown)),
        }
        i += 1;
    }

    let bbox = bbox.ok_or_else(|| {
        "Missing required --bbox min_lat,min_lon,max_lat,max_lon".to_string()
    })?;
    let out = out.ok_or_else(|| "Missing required --out <dir>".to_string())?;
    Ok(CliCommand::DetectMarkings(DetectMarkingsArgs {
        bbox,
        waypoints,
        mode,
        out,
        levels,
        online,
        debug_png,
        max_stretches,
    }))
}

/// `--plan x,z,radius,out.png`: the top-view picture of the road around a point.
fn parse_plan_arg(value: &str) -> Result<PlanArgs, String> {
    let parts: Vec<&str> = value.split(',').map(str::trim).collect();
    if parts.len() != 4 {
        return Err(format!(
            "Invalid --plan '{value}'. Expected x,z,radio,<plano.png>"
        ));
    }
    let number = |raw: &str, what: &str| {
        raw.parse::<f32>()
            .map_err(|e| format!("Invalid --plan {what} '{raw}': {e}"))
    };
    let radius = number(parts[2], "radio")?;
    if !(radius > 0.0) {
        return Err(format!("Invalid --plan radio '{radius}': must be positive"));
    }
    if parts[3].is_empty() {
        return Err("Invalid --plan: missing the output PNG".to_string());
    }
    Ok(PlanArgs {
        x: number(parts[0], "x")?,
        z: number(parts[1], "z")?,
        radius,
        out: PathBuf::from(parts[3]),
    })
}

fn parse_audit(args: &[String]) -> Result<CliCommand, String> {
    let mut track: Option<PathBuf> = None;
    let mut json = false;
    let mut data = false;
    let mut csv = None;
    let mut plan = None;
    let mut furniture = false;
    let mut ground = false;
    let mut draw = false;
    let mut limit_kmh = None;
    let mut exam = false;
    let mut walk = false;
    let mut shots = None;
    let mut max_shots = 20usize;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--json" => json = true,
            "--data" => data = true,
            "--furniture" => furniture = true,
            "--ground" => ground = true,
            "--draw" => draw = true,
            "--exam" => exam = true,
            "--walk" => walk = true,
            "--shots" => shots = Some(PathBuf::from(take_val(args, &mut i, "--shots")?)),
            "--max-shots" => {
                let raw = take_val(args, &mut i, "--max-shots")?;
                max_shots = raw
                    .parse::<usize>()
                    .ok()
                    .filter(|n| (1..=64).contains(n))
                    .ok_or_else(|| format!("--max-shots needs 1 to 64, got '{raw}'"))?;
            }
            "--limit-kmh" => {
                let raw = take_val(args, &mut i, "--limit-kmh")?;
                limit_kmh = Some(
                    raw.parse::<u16>()
                        .map_err(|_| format!("--limit-kmh needs a speed in km/h, got '{raw}'"))?,
                );
            }
            "--csv" => csv = Some(PathBuf::from(take_val(args, &mut i, "--csv")?)),
            "--plan" => plan = Some(parse_plan_arg(&take_val(args, &mut i, "--plan")?)?),
            "-h" | "--help" => return Ok(CliCommand::Help),
            other if other.starts_with('-') => {
                return Err(format!("Unknown option '{}' for audit", other))
            }
            folder => {
                if track.is_some() {
                    return Err(format!(
                        "audit takes one track folder, got a second one: '{folder}'"
                    ));
                }
                track = Some(PathBuf::from(folder));
            }
        }
        i += 1;
    }
    let track = track.ok_or_else(|| "Missing required <carpeta_pista> for audit".to_string())?;
    Ok(CliCommand::Audit(AuditArgs {
        track,
        json,
        data,
        csv,
        plan,
        furniture,
        limit_kmh,
        ground,
        draw,
        exam,
        walk,
        shots,
        max_shots,
    }))
}

/// `horizon`: the landscape rings painted from the driver's eye on a made-up relief.
fn parse_horizon(args: &[String]) -> Result<CliCommand, String> {
    let mut shots: Option<PathBuf> = None;
    let mut width = 1_280usize;
    let mut height = 720usize;
    let mut horizon_km = terracorsa_pipeline::horizon::CHECK_HORIZON_M / 1_000.0;
    let mut headings = vec![0.0_f64, 90.0, 180.0, 270.0];
    let mut fov_deg = 62.0_f64;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--shots" => shots = Some(PathBuf::from(take_val(args, &mut i, "--shots")?)),
            "--size" => {
                let value = take_val(args, &mut i, "--size")?;
                let (w, h) = value
                    .split_once(['x', 'X'])
                    .ok_or_else(|| format!("Invalid --size '{value}'. Expected WxH, e.g. 1280x720"))?;
                width = w
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --size width '{w}': {e}"))?;
                height = h
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --size height '{h}': {e}"))?;
            }
            "--horizon-km" => {
                let value = take_val(args, &mut i, "--horizon-km")?;
                horizon_km = value
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --horizon-km '{value}': {e}"))?;
                if !(horizon_km > 0.0) {
                    return Err(format!("Invalid --horizon-km '{value}': must be positive"));
                }
            }
            "--headings" => {
                let value = take_val(args, &mut i, "--headings")?;
                headings = value
                    .split(',')
                    .map(|part| {
                        part.trim()
                            .parse::<f64>()
                            .map_err(|e| format!("Invalid --headings value '{}': {e}", part.trim()))
                    })
                    .collect::<Result<_, _>>()?;
                if headings.is_empty() {
                    return Err("--headings needs at least one heading".to_string());
                }
            }
            "--fov" => {
                let value = take_val(args, &mut i, "--fov")?;
                fov_deg = value
                    .trim()
                    .parse()
                    .map_err(|e| format!("Invalid --fov '{value}': {e}"))?;
                if !(5.0..=170.0).contains(&fov_deg) {
                    return Err(format!("Invalid --fov '{value}': must be between 5 and 170"));
                }
            }
            "-h" | "--help" => return Ok(CliCommand::Help),
            other => return Err(format!("Unknown option '{}' for horizon", other)),
        }
        i += 1;
    }
    let shots = shots.ok_or_else(|| "Missing required --shots <dir> for horizon".to_string())?;
    Ok(CliCommand::Horizon(HorizonArgs {
        shots,
        width,
        height,
        horizon_km,
        headings,
        fov_deg,
    }))
}

/// The help, in Spanish or in English. The usage lines are written once: English only changes the
/// names of the placeholders.
pub fn usage_text(spanish: bool) -> String {
    let full = usage_text_es();
    if spanish {
        return full.to_string();
    }
    let mut usage = full.split("NOTAS:\n").next().unwrap_or(full).to_string();
    for (es, en) in [
        ("<opciones de build>", "<build options>"),
        ("<nombre:lat,lon,alto,rumbo,cabeceo[,fov]>", "<name:lat,lon,height,heading,pitch[,fov]>"),
        ("x,y,z,rumbo,cabeceo[,fov]", "x,y,z,heading,pitch[,fov]"),
        ("lat,lon,tramo,paso", "lat,lon,stretch,step"),
        ("lat,lon,metros", "lat,lon,metres"),
        ("x,z,radio", "x,z,radius"),
        ("carpeta_pista", "track_folder"),
        ("fichero", "file"),
        ("<traza.gpx>", "<trace.gpx>"),
        ("<ruta.txt>", "<route.txt>"),
        ("<perfil.csv>", "<profile.csv>"),
        ("<plano.png>", "<plan.png>"),
        ("<archivo.osm.pbf>", "<file.osm.pbf>"),
        ("<pista_a> <pista_b>", "<track_a> <track_b>"),
    ] {
        usage = usage.replace(es, en);
    }
    usage + crate::usage_en::NOTES_EN
}

fn usage_text_es() -> &'static str {
    "\
TerraCorsa CLI — Real-World Assetto Corsa Track Generator (AGPL-3.0-or-later)

USAGE:
  terracorsa estimate --bbox <min_lat,min_lon,max_lat,max_lon> [--profile low|medium|fast] [--json]
  terracorsa build [--name <slug>] --mode rally|circuit|freeroam --profile low|medium|fast --out <dir> [--bbox <lat1,lon1,lat2,lon2>] [--waypoints <lat,lon;lat,lon;...>] [--style auto|carretera|mixto|urbano] [--live-csp] [--sim ac|ac-rally] [--online] [--allow-flat] [--official-roads] [--no-catastro-buildings] [--surface-core|--no-surface-core]
  terracorsa build --out <dir> --code \"terracorsa:v1/tramo/…\" [--style …] [--online]
  terracorsa build --out <dir> --gpx <traza.gpx> [--name <slug>] [--style …]
  terracorsa buscar --bbox <min_lat,min_lon,max_lat,max_lon> [--firme asfalto|tierra|mixto] [--km 8|6-10] [--curvas rapido|medio|revirado] [--desnivel llano|medio|montana] [--pueblos evitar|permitir] [--online]
  terracorsa route --bbox <min_lat,min_lon,max_lat,max_lon> --waypoints <lat,lon;lat,lon;...> [--style auto|carretera|mixto|urbano] [--online] [--json] [--out <ruta.txt>]
  terracorsa render <opciones de build> --shots <dir> (--cam <nombre:lat,lon,alto,rumbo,cabeceo[,fov]>)... [--cams <fichero>] [--size 1600x900] [--pick x,y]... [--plan lat,lon,metros] [--route-cams lat,lon,tramo,paso]
  terracorsa demo --out <dir> [--mode rally|circuit|freeroam] [--profile low|medium|fast] [--live-csp] [--sim ac|ac-rally]
  terracorsa detect-markings --bbox <min_lat,min_lon,max_lat,max_lon> [--waypoints <lat,lon;...>] [--mode rally|circuit] --out <dir> [--levels 16,17] [--online] [--debug-png] [--max-stretches N]
  terracorsa audit <carpeta_pista> [--data] [--furniture] [--ground] [--draw] [--json] [--csv <perfil.csv>] [--plan x,z,radio,<plano.png>] [--limit-kmh <n>]
  terracorsa audit <carpeta_pista> --exam [--shots <dir>] [--max-shots <n>] [--json]
  terracorsa audit <carpeta_pista> --walk
  terracorsa kn5 info <carpeta_pista|fichero.kn5> [--json]
  terracorsa kn5 render <carpeta_pista> --out <dir> [--along-ai N] [--cam x,y,z,rumbo,cabeceo[,fov]]... [--top x,z,radio] [--size 960x540]
  terracorsa kn5 compare <pista_a> <pista_b> --out <dir> [--stations N] [--size 960x540]
  terracorsa horizon --shots <dir> [--size 1280x720] [--horizon-km 12] [--headings 0,90,180,270] [--fov 62]
  terracorsa regions list [--parent <id>]
  terracorsa regions download <id>
  terracorsa regions status
  terracorsa regions remove <id>
  terracorsa regions which <lat1,lon1,lat2,lon2>
  terracorsa regions import <id> <archivo.osm.pbf>
  terracorsa regions rechunk <id>
  terracorsa textures status
  terracorsa textures download

NOTAS:
  --profile es el modo de carga: low = tranquilo, medium = equilibrado, fast = a-tope (valen los
  dos nombres). La pista es la misma en los tres.
  build usa datos reales: región descargada, caché de Overpass o red (--online). Sin datos
  devuelve un error que indica la región que hay que descargar. demo genera siempre la escena
  sintética.
  buscar propone entre 3 y 5 tramos dentro de la caja con su ficha (longitud, firme, curvas,
  desnivel, travesías y ancho) y los puntos en el formato de --waypoints, listos para build
  --mode rally. Sin filtros propone variedad. El relieve sale de la caché del IGN; si falta y no
  se pasa --online, el desnivel sale a cero y se avisa.
  route carga las mismas vías de la misma región que build, traza la ruta por los --waypoints con
  el mismo estilo y cuenta lo que ha decidido: a qué vía se engancha cada punto y a qué distancia,
  los metros de cada tramo, por dónde va, dónde vuelve sobre sí misma y dónde gira. Cuesta minutos
  en vez de la hora de un build, así que sirve para corregir los puntos antes de exportar. --out
  escribe la ruta como lat,lon por línea, en el mismo formato que toma --waypoints.
  Sin relieve (sin conexión y sin DEM en la caché, o con el servicio caído) build falla en vez
  de sacar la pista plana; repite con --online para reintentar el relieve o con --allow-flat
  para generar en llano a propósito (el README_TRACK.txt de la pista lo dirá).
  --official-roads completa OpenStreetMap con la red oficial del IGN (carriles, ancho y firme
  donde OSM no los trae). Viene apagada: el primer build de cada zona puede tardar hasta dos
  minutos más.
  Las casas que OSM no mapea salen del Catastro (huella y plantas) y se añaden como edificios
  propios; viene encendido, y --no-catastro-buildings lo apaga (útil para comparar una escena
  con la de antes). Pide teselas del Catastro a lo largo del pasillo de la ruta: el primer build
  de cada zona tarda algo más y luego sale de la caché, también sin conexión.
  --surface-core / --no-surface-core enciende o apaga la superficie nueva (suelo y carretera en
  una sola malla por loseta); viene encendida por defecto. TERRACORSA_CORE=1|0 manda sobre el
  ajuste y las opciones de línea de órdenes.
  En freeroam los --waypoints son el polígono de la zona pedida (tres puntos o más): dentro se
  construye a plena calidad, alrededor queda una banda degradada y más allá el tope cierra las
  vías que se alejan. Sin polígono se construye la caja entera, como siempre.
  render genera la vista previa en memoria y la pinta por software (sin navegador ni GPU) desde
  cada cámara, con un PNG por cámara en --shots. Cámara: alto en metros sobre el suelo, rumbo
  en grados (0 norte, 90 este), cabeceo en grados (negativo mira abajo) y campo de visión
  vertical opcional (60 por defecto). El fichero de --cams lleva una cámara por línea y admite
  comentarios con #. Acepta también --code y --gpx. --pick x,y dice, en cada cámara, qué malla
  y material se ven en ese píxel (para averiguar qué es una línea o una mancha rara). --plan
  pinta además el mapa de superficies del núcleo nuevo visto desde arriba (plan.png): un cuadrado
  de esos metros centrado en lat,lon. --route-cams pone cámaras a la altura de los ojos a lo
  largo de la ruta, alrededor del punto lat,lon: un tramo de esos metros, una cada «paso»
  metros, mirando hacia donde va la carretera (ruta-00, ruta-01…).
  --code monta la pista que describe un código compartido (terracorsa:v1/tramo/…, circuito o
  libre): pone el modo, los puntos o la caja, el estilo y el perfil que traiga. Lo que se escriba
  en esta misma orden manda sobre el código, salvo --waypoints, que no se mezcla con él.
  --gpx toma la traza de un GPX (<trkpt> o <rtept>) como puntos del tramo, muestreada a un punto
  cada 400 m.
  horizon pinta el paisaje de alrededor desde la altura del ojo del conductor sobre un relieve
  inventado, sin datos reales, con el anillo medio y el del horizonte tal como los genera un
  build, y un PNG por rumbo en --shots. Sirve para mirar el antes y el después de un cambio en
  el paisaje lejano sin abrir el juego. --horizon-km es la distancia de la caja al borde del
  anillo exterior.
  audit comprueba sin abrir el juego si una pista ya exportada se puede conducir: lee los .kn5 que
  carga models.ini como una sola escena (no los carga enteros en memoria), se queda con las mallas
  físicas de asfalto (nombre = dígitos + ROAD), muestrea ai/fast_lane.ai cada metro y lanza un rayo
  hacia abajo en cada punto. Informa de la longitud, de los puntos sin asfalto debajo (agujeros), de
  la diferencia |asfalto - línea de IA| (p95 y máximo), de las crestas que descargan el coche a 100,
  150 y 200 km/h (curvatura en ventana de 5 m, agrupadas y con su distancia, x y z) comparadas con
  la curvatura de la propia línea de IA (así se distingue un badén que mete la malla de una cresta
  real del perfil), de las compresiones más duras, de los escalones de más de 5 cm entre muestras
  y de una tabla por kilómetro. --csv escribe el perfil metro a metro, y --plan un PNG cenital de
  la carretera coloreada por altura con la línea de IA encima, alrededor de x,z con ese radio.
  --furniture añade la auditoría del mobiliario: hitos de arista por lado (cuántos, su separación
  mediana y su p90 y los huecos de más del doble de lo pedido), paneles de curva por curva con su
  radio, señales P-13/P-14 antes de cada curva, metros de barrera y desnivel sin barrera, carteles
  de poblado por travesía e hitos kilométricos, en una tabla por kilómetro y una lista de lo que no
  cumple. Las reglas y su norma están en docs/normas-carretera.md.
  --ground añade la comprobación del suelo junto a los bordes pavimentados (aceras, bordillos,
  calzada y arcén), y lee el suelo de todos los .kn5 de la carpeta como una escena: la pista que se
  exporta en capas deja el pavimento en un fichero y el suelo en otro, y el resumen dice cuántos
  ficheros y cuántas mallas de suelo ha leído, para que un cero no se confunda con una pista limpia.
  --draw modela lo que cuesta una imagen: una cámara cada 100 m a lo largo de la línea de IA,
  60° de ancho en 1280x720, y en cada una las mallas que el juego mantendría en la lista de dibujo
  (esfera envolvente dentro del frustum y dentro de su ventana lod_in/lod_out), sus triángulos y el
  área de pantalla que las tarjetas de vegetación (recortadas contra el borde de la imagen) echan
  unas sobre otras, que es el sobrecoste de un bosque. Da media, p95 y la cámara más cara por
  familia: árboles por nivel de detalle, matorral, terreno, carretera y edificios. Sirve para
  comparar dos versiones de la misma pista sin abrir el juego. Después cierra con la comprobación
  de que no se ha comprado el ahorro con árboles que nadie dibuja: reparte el suelo que ocupan las
  copas en celdas de 4 m, y dice qué parte de cada franja de distancia no tiene ninguna capa de su
  árbol en la lista de dibujo, tanto midiendo la ventana al centro de la esfera como a su
  superficie. Un ahorro con huecos no vale.
  --exam examina la pista como la vería quien conduce: cosas en la carretera, agujeros, escalones,
  objetos en el aire, muros sueltos o que no sujetan nada, terreno negro o estirado, líneas de
  borde y señales repetidas. Lista los fallos del peor al menos grave, con el metro del tramo;
  --shots guarda una foto desde el asiento de cada uno de los peores (20, o --max-shots).
  Sale con código 2 si algo corta la carretera.
  Solo devuelve un código de error si no puede leer la entrada.
  Con --data comprueba los datos del juego que lleva la carpeta: surfaces.ini
  (claves, rangos, superficies que usan las mallas y que el fichero define, y el truco de WALL),
  ai/fast_lane.ai (distancias acumuladas, velocidades y los lados medidos contra el borde real de
  la calzada, que es lo que delata unos lados cambiados), data/cameras.ini (recorrido cubierto sin
  huecos, separación, altura sobre la pista y suelo de la malla bajo cada cámara), data/map.ini
  contra map.png, ui/ui_track.json y extension/ext_config.ini. También comprueba que los muñecos
  AC_START / AC_PIT / AC_HOTLAP_START / AC_AB_* / AC_TIME_* estén, caigan sobre la calzada y
  miren hacia donde va la línea de IA. No escribe nada en la carpeta.
  kn5 lee cualquier pista exportada, nuestra o de otra procedencia, sin abrir el juego y sin GPU.
  La carpeta se recorre por models.ini (o por todos sus .kn5 si no lo hay) y la línea de IA sale de
  ai/fast_lane.ai. info resume versión del formato, texturas con su formato y tamaño, shaders,
  familias de mallas, superficies físicas, rangos LOD, vértices y triángulos, llamadas de dibujo y
  árboles (contados agrupando sus cartulinas, con altura mediana y p90). render pinta por software
  con texturas, sol, bruma y recorte alfa: --along-ai pone cámaras a 1,1 m del suelo mirando hacia
  donde va la línea, --cam una cámara suelta en metros (x,y,z con rumbo 0 hacia -Z y cabeceo
  negativo mirando abajo) y --top una vista cenital de ese radio; cada vista sale además como mapa
  de densidad de texel (…-densidad.png: azul 1 mm por texel, rojo 1 m por texel, negro sin textura).
  compare ajusta las dos líneas de IA con una transformación rígida en el plano (giro, traslación y
  escala, con residuo) y pinta cada estación con las dos pistas en la misma imagen, A a la izquierda
  y B a la derecha; si el residuo dice que no son la misma carretera, empareja por fracción igual de
  la longitud. Deja report.md con la tabla de medidas (texel de asfalto, arcén y terreno, árboles por
  km en tres anillos, triángulos y llamadas de dibujo a menos de 200 m, memoria de texturas, ancho
  del asfalto, sección transversal y aspereza del perfil) y rutas.png con las dos líneas superpuestas.
"
}

fn parse_regions(args: &[String]) -> Result<CliCommand, String> {
    let mut iter = args.iter();
    let sub = iter
        .next()
        .ok_or_else(|| "Missing regions subcommand. Use list, download, status, remove or which.".to_string())?;
    let rest: Vec<&str> = iter.map(String::as_str).collect();

    let command = match sub.as_str() {
        "list" => {
            let mut parent = None;
            let mut i = 0;
            while i < rest.len() {
                match rest[i] {
                    "--parent" => {
                        i += 1;
                        parent = Some(
                            rest.get(i)
                                .ok_or_else(|| "Missing value after --parent".to_string())?
                                .to_string(),
                        );
                    }
                    "-h" | "--help" => return Ok(CliCommand::Help),
                    unknown => return Err(format!("Unknown option '{}' for regions list", unknown)),
                }
                i += 1;
            }
            RegionsCommand::List { parent }
        }
        "download" => RegionsCommand::Download {
            id: rest
                .first()
                .ok_or_else(|| "Missing region id after 'regions download'".to_string())?
                .to_string(),
        },
        "status" => {
            if let Some(unknown) = rest.first() {
                return Err(format!("Unknown argument '{}' for regions status", unknown));
            }
            RegionsCommand::Status
        }
        "remove" => RegionsCommand::Remove {
            id: rest
                .first()
                .ok_or_else(|| "Missing region id after 'regions remove'".to_string())?
                .to_string(),
        },
        "which" => RegionsCommand::Which {
            bbox: parse_bbox(
                rest.first()
                    .ok_or_else(|| "Missing bbox after 'regions which'".to_string())?,
            )?,
        },
        "import" => {
            let id = rest
                .first()
                .ok_or_else(|| "Missing region id after 'regions import'".to_string())?
                .to_string();
            let pbf = rest
                .get(1)
                .ok_or_else(|| "Missing .osm.pbf path after 'regions import <id>'".to_string())?;
            RegionsCommand::Import {
                id,
                pbf: PathBuf::from(pbf),
            }
        }
        "rechunk" => RegionsCommand::Rechunk {
            id: rest
                .first()
                .ok_or_else(|| "Missing region id after 'regions rechunk'".to_string())?
                .to_string(),
        },
        other => {
            return Err(format!(
                "Unknown regions subcommand '{}'. Use list, download, status, remove, which, import or rechunk.",
                other
            ))
        }
    };

    Ok(CliCommand::Regions(RegionsArgs { command }))
}

fn parse_textures(args: &[String]) -> Result<CliCommand, String> {
    let command = match args.first().map(String::as_str) {
        Some("status") => TexturesCommand::Status,
        Some("download") => TexturesCommand::Download,
        Some(other) => {
            return Err(format!(
                "Unknown textures subcommand '{}'. Use status or download.",
                other
            ))
        }
        None => {
            return Err(
                "Missing textures subcommand. Use status or download.".to_string(),
            )
        }
    };
    if let Some(unknown) = args.get(1) {
        return Err(format!("Unknown argument '{}' for textures", unknown));
    }
    Ok(CliCommand::Textures(TexturesArgs { command }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_demo_and_build_commands() {
        let cmd = parse_args(
            [
                "terracorsa",
                "demo",
                "--out",
                "/tmp/demo",
                "--mode",
                "rally",
                "--profile",
                "low",
                "--live-csp",
            ]
            .into_iter()
            .map(String::from),
        )
        .unwrap();

        assert_eq!(
            cmd,
            CliCommand::Demo(DemoArgs {
                out: PathBuf::from("/tmp/demo"),
                mode: "rally".into(),
                profile: "low".into(),
                live_csp: true,
                sim: "ac".into(),
                online: false,
            })
        );

        let est = parse_args(
            [
                "terracorsa",
                "estimate",
                "--bbox",
                "40.76,-4.02,40.80,-3.98",
                "--profile",
                "fast",
            ]
            .into_iter()
            .map(String::from),
        )
        .unwrap();
        assert!(matches!(est, CliCommand::Estimate(_)));
    }

    #[test]
    fn build_takes_flat_terrain_only_when_the_flag_is_given() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x", "--allow-flat"]).unwrap(),
            CliCommand::Build(BuildArgs {
                allow_flat: true,
                ..
            })
        ));
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x"]).unwrap(),
            CliCommand::Build(BuildArgs {
                allow_flat: false,
                ..
            })
        ));
    }

    #[test]
    fn build_takes_the_official_road_network_only_when_the_flag_is_given() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x", "--official-roads"]).unwrap(),
            CliCommand::Build(BuildArgs {
                official_roads: true,
                ..
            })
        ));
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x"]).unwrap(),
            CliCommand::Build(BuildArgs {
                official_roads: false,
                ..
            })
        ));
    }

    #[test]
    fn build_fills_the_buildings_from_the_catastro_unless_the_flag_turns_it_off() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x"]).unwrap(),
            CliCommand::Build(BuildArgs {
                fill_catastro_buildings: true,
                ..
            })
        ));
        assert!(matches!(
            parse(&[
                "build",
                "--name",
                "x",
                "--out",
                "/tmp/x",
                "--no-catastro-buildings"
            ])
            .unwrap(),
            CliCommand::Build(BuildArgs {
                fill_catastro_buildings: false,
                ..
            })
        ));
    }

    #[test]
    fn build_enables_the_surface_core_by_default_and_honours_both_flags() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert!(matches!(
            parse(&["build", "--name", "x", "--out", "/tmp/x"]).unwrap(),
            CliCommand::Build(BuildArgs {
                surface_core: true,
                ..
            })
        ));
        assert!(matches!(
            parse(&[
                "build",
                "--name",
                "x",
                "--out",
                "/tmp/x",
                "--no-surface-core"
            ])
            .unwrap(),
            CliCommand::Build(BuildArgs {
                surface_core: false,
                ..
            })
        ));
        assert!(matches!(
            parse(&[
                "build",
                "--name",
                "x",
                "--out",
                "/tmp/x",
                "--no-surface-core",
                "--surface-core"
            ])
            .unwrap(),
            CliCommand::Build(BuildArgs {
                surface_core: true,
                ..
            })
        ));
        assert!(matches!(
            parse(&[
                "render",
                "--name",
                "x",
                "--out",
                "/tmp/x",
                "--shots",
                "/tmp/shots",
                "--cam",
                "a:40.15,-5.45,10,0,-10",
                "--no-surface-core"
            ])
            .unwrap(),
            CliCommand::Render(RenderArgs {
                build: BuildArgs {
                    surface_core: false,
                    ..
                },
                ..
            })
        ));
    }

    #[test]
    fn build_takes_the_route_style_and_refuses_unknown_names() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert_eq!(
            parse(&["build", "--name", "x", "--out", "/tmp/x"])
                .unwrap(),
            CliCommand::Build(BuildArgs {
                name: Some("x".into()),
                mode: None,
                profile: None,
                out: PathBuf::from("/tmp/x"),
                bbox: None,
                waypoints: Vec::new(),
                live_csp: false,
                sim: "ac".into(),
                online: false,
                allow_flat: false,
                official_roads: false,
                fill_catastro_buildings: true,
                surface_core: true,
                style: None,
                code: None,
                gpx: None,
            })
        );
        for (raw, expected) in [
            ("carretera", RouteStyle::FullRoad),
            ("mixto", RouteStyle::MixedGravel),
            ("urbano", RouteStyle::UrbanCircuit),
        ] {
            assert!(matches!(
                parse(&["build", "--name", "x", "--out", "/tmp/x", "--style", raw]).unwrap(),
                CliCommand::Build(BuildArgs { style: Some(style), .. }) if style == expected
            ));
        }
        assert!(
            parse(&["build", "--name", "x", "--out", "/tmp/x", "--style", "tierra"]).is_err(),
            "an unknown style must fail instead of falling back to auto"
        );
    }

    #[test]
    fn a_shared_code_fills_mode_points_box_style_and_profile() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        let code = "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310\
                    ?nombre=Tramo%20del%20norte&perfil=fast&estilo=carretera";
        let parsed = parse(&["build", "--out", "/tmp/x", "--code", code]).unwrap();
        let (resolved, notes) = resolve_build_args(match parsed {
            CliCommand::Build(build) => build,
            other => panic!("expected a build command, got {other:?}"),
        })
        .unwrap();
        assert!(notes.is_empty());
        assert_eq!(resolved.name.as_deref(), Some("tramo_del_norte"));
        assert_eq!(resolved.mode.as_deref(), Some("rally"));
        assert_eq!(resolved.profile.as_deref(), Some("fast"));
        assert_eq!(resolved.style, Some(RouteStyle::FullRoad));
        assert_eq!(
            resolved.waypoints,
            vec![[40.17, -5.4160], [40.18740, -5.53310]]
        );
        let bbox = resolved.bbox.expect("box around the points");
        assert!(bbox[0] < 40.17 && bbox[2] > 40.18740);

        // Lo escrito en esta orden manda sobre el código.
        let overridden = parse(&[
            "build",
            "--out",
            "/tmp/x",
            "--name",
            "a_mano",
            "--style",
            "mixto",
            "--code",
            code,
        ])
        .unwrap();
        let (resolved, _) = resolve_build_args(match overridden {
            CliCommand::Build(build) => build,
            other => panic!("expected a build command, got {other:?}"),
        })
        .unwrap();
        assert_eq!(resolved.name.as_deref(), Some("a_mano"));
        assert_eq!(resolved.style, Some(RouteStyle::MixedGravel));

        // Un circuito y una caja libre cambian el modo que pone el código.
        let circuit = "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470";
        let free = "terracorsa:v1/libre/40.16504,-5.62905,40.20430,-5.41208";
        for (text, mode) in [(circuit, "circuit"), (free, "freeroam")] {
            let parsed = parse(&["build", "--out", "/tmp/x", "--code", text]).unwrap();
            let (resolved, notes) = resolve_build_args(match parsed {
                CliCommand::Build(build) => build,
                other => panic!("expected a build command, got {other:?}"),
            })
            .unwrap();
            assert_eq!(resolved.mode.as_deref(), Some(mode));
            if mode == "freeroam" {
                assert!(resolved.waypoints.is_empty());
                assert_eq!(
                    resolved.bbox,
                    Some([40.16504, -5.62905, 40.20430, -5.41208])
                );
            } else {
                assert_eq!(resolved.waypoints.len(), 4, "el circuito se cierra con el primero");
            }
            if mode == "circuit" {
                assert_eq!(notes.len(), 1, "el circuito no cierra y hay que decirlo: {notes:?}");
                assert!(notes[0].contains("no cierra"));
            }
        }
    }

    #[test]
    fn a_shared_code_does_not_mix_with_waypoints_or_a_gpx() {
        let build = |args: &[&str]| {
            let parsed = parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
            .unwrap();
            match parsed {
                CliCommand::Build(build) => build,
                other => panic!("expected a build command, got {other:?}"),
            }
        };
        let code = "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310";
        assert!(resolve_build_args(build(&[
            "build",
            "--out",
            "/tmp/x",
            "--code",
            code,
            "--waypoints",
            "40.15,-5.35;40.25,-5.45",
        ]))
        .is_err());
        assert!(resolve_build_args(build(&[
            "build",
            "--out",
            "/tmp/x",
            "--code",
            code,
            "--gpx",
            "/tmp/traza.gpx",
        ]))
        .is_err());
        assert!(
            resolve_build_args(build(&[
                "build",
                "--out",
                "/tmp/x",
                "--code",
                "terracorsa:v1/vuelta/40.15,-5.35;40.25,-5.45",
            ]))
            .unwrap_err()
            .contains("desconocido")
        );
    }

    #[test]
    fn a_gpx_names_the_track_after_the_file() {
        let build = |args: &[&str]| {
            let parsed = parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
            .unwrap();
            match parsed {
                CliCommand::Build(build) => build,
                other => panic!("expected a build command, got {other:?}"),
            }
        };
        let (resolved, _) = resolve_build_args(build(&[
            "build",
            "--out",
            "/tmp/x",
            "--gpx",
            "/tmp/Ruta del Norte.gpx",
        ]))
        .unwrap();
        assert_eq!(resolved.name.as_deref(), Some("ruta_del_norte"));
        assert_eq!(resolved.gpx, Some(PathBuf::from("/tmp/Ruta del Norte.gpx")));
    }

    #[test]
    fn build_takes_route_waypoints_in_order() {
        let cmd = parse_args(
            [
                "terracorsa",
                "build",
                "--name",
                "x",
                "--out",
                "/tmp/x",
                "--waypoints",
                "40.1890,-5.5410; 40.2020 , -5.6200",
            ]
            .into_iter()
            .map(String::from),
        )
        .unwrap();
        match cmd {
            CliCommand::Build(build) => {
                assert_eq!(build.waypoints, vec![[40.1890, -5.5410], [40.202, -5.62]]);
            }
            other => panic!("expected a build command, got {other:?}"),
        }
        assert!(parse_waypoints("40.8").is_err());
        assert!(parse_waypoints("a,b").is_err());
        assert!(parse_waypoints("").unwrap().is_empty());
    }

    #[test]
    fn route_takes_the_box_the_points_the_style_and_where_to_write_the_line() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };

        assert_eq!(
            parse(&[
                "route",
                "--bbox",
                "39.5,-0.85,39.6,-0.74",
                "--waypoints",
                "39.54,-0.77;39.60,-0.78",
                "--style",
                "carretera",
                "--out",
                "ruta.txt",
                "--online",
            ])
            .unwrap(),
            CliCommand::Route(RouteArgs {
                bbox: [39.5, -0.85, 39.6, -0.74],
                waypoints: vec![[39.54, -0.77], [39.6, -0.78]],
                style: Some(RouteStyle::FullRoad),
                online: true,
                json: false,
                out: Some(PathBuf::from("ruta.txt")),
            })
        );
        assert_eq!(
            parse(&[
                "route",
                "--bbox",
                "39.5,-0.85,39.6,-0.74",
                "--waypoints",
                "39.54,-0.77;39.60,-0.78",
            ])
            .unwrap(),
            CliCommand::Route(RouteArgs {
                bbox: [39.5, -0.85, 39.6, -0.74],
                waypoints: vec![[39.54, -0.77], [39.6, -0.78]],
                style: None,
                online: false,
                json: false,
                out: None,
            })
        );
        assert!(parse(&["route", "--waypoints", "39.54,-0.77;39.6,-0.78"])
            .unwrap_err()
            .contains("--bbox"));
        assert!(parse(&[
            "route",
            "--bbox",
            "39.5,-0.85,39.6,-0.74",
            "--waypoints",
            "39.54,-0.77"
        ])
        .unwrap_err()
        .contains("at least two waypoints"));
        assert!(parse(&[
            "route",
            "--bbox",
            "39.5,-0.85,39.6,-0.74",
            "--waypoints",
            "39.54,-0.77;39.6,-0.78",
            "--nope"
        ])
        .unwrap_err()
        .contains("Unknown option"));
    }

    #[test]
    fn parses_every_regions_subcommand() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };

        assert_eq!(
            parse(&["regions", "list", "--parent", "spain"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::List {
                    parent: Some("spain".into())
                }
            })
        );
        assert_eq!(
            parse(&["regions", "download", "andalucia"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Download {
                    id: "andalucia".into()
                }
            })
        );
        assert_eq!(
            parse(&["regions", "status"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Status
            })
        );
        assert_eq!(
            parse(&["regions", "remove", "extremadura"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Remove {
                    id: "extremadura".into()
                }
            })
        );
        assert_eq!(
            parse(&["regions", "which", "40.18,-5.55,40.20,-5.52"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Which {
                    bbox: [40.18, -5.55, 40.20, -5.52]
                }
            })
        );
        assert_eq!(
            parse(&["regions", "import", "extremadura", "/tmp/extremadura.osm.pbf"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Import {
                    id: "extremadura".into(),
                    pbf: PathBuf::from("/tmp/extremadura.osm.pbf"),
                }
            })
        );
        assert_eq!(
            parse(&["regions", "rechunk", "extremadura"]).unwrap(),
            CliCommand::Regions(RegionsArgs {
                command: RegionsCommand::Rechunk {
                    id: "extremadura".into()
                }
            })
        );
    }

    #[test]
    fn parses_every_textures_subcommand() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert_eq!(
            parse(&["textures", "status"]).unwrap(),
            CliCommand::Textures(TexturesArgs {
                command: TexturesCommand::Status
            })
        );
        assert_eq!(
            parse(&["textures", "download"]).unwrap(),
            CliCommand::Textures(TexturesArgs {
                command: TexturesCommand::Download
            })
        );
        assert!(parse(&["textures"]).is_err());
        assert!(parse(&["textures", "remove"]).is_err());
    }

    #[test]
    fn regions_subcommands_reject_missing_arguments() {
        let err = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
            .unwrap_err()
        };
        assert!(err(&["regions"]).contains("subcommand"));
        assert!(err(&["regions", "download"]).contains("region id"));
        assert!(err(&["regions", "which"]).contains("bbox"));
        assert!(err(&["regions", "list", "--parent"]).contains("--parent"));
        assert!(err(&["regions", "nope"]).contains("Unknown regions subcommand"));
    }

    #[test]
    fn parses_detect_markings_command() {
        let cmd = parse_args(
            [
                "terracorsa",
                "detect-markings",
                "--bbox",
                "40.1650,-5.6290,40.2043,-5.4120",
                "--waypoints",
                "40.1874,-5.5331;40.1760,-5.6130",
                "--out",
                "/tmp/out",
                "--levels",
                "16,17",
                "--online",
                "--debug-png",
            ]
            .into_iter()
            .map(String::from),
        )
        .unwrap();
        assert_eq!(
            cmd,
            CliCommand::DetectMarkings(DetectMarkingsArgs {
                bbox: [40.1650, -5.6290, 40.2043, -5.4120],
                waypoints: vec![[40.1874, -5.5331], [40.1760, -5.6130]],
                mode: "rally".into(),
                out: PathBuf::from("/tmp/out"),
                levels: vec![16, 17],
                online: true,
                debug_png: true,
                max_stretches: None,
            })
        );
    }

    #[test]
    fn parses_buscar_filters_and_rejects_bad_lengths() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        let cmd = parse(&[
            "buscar",
            "--bbox",
            "40.1650,-5.6290,40.2043,-5.4120",
            "--firme",
            "tierra",
            "--km",
            "6-10",
            "--curvas",
            "revirado",
            "--desnivel",
            "montana",
            "--pueblos",
            "evitar",
        ])
        .unwrap();
        assert_eq!(
            cmd,
            CliCommand::Buscar(BuscarArgs {
                bbox: [40.1650, -5.6290, 40.2043, -5.4120],
                surface: Some(StageSurface::Dirt),
                km_min: Some(6.0),
                km_max: Some(10.0),
                corners: Some(StageCorners::Twisty),
                relief: Some(StageRelief::Mountain),
                villages: Some(StageVillages::Avoid),
                online: false,
            })
        );
        let plain = parse(&["buscar", "--bbox", "40.0,-2.0,40.1,-1.9"]).unwrap();
        assert_eq!(
            plain,
            CliCommand::Buscar(BuscarArgs {
                bbox: [40.0, -2.0, 40.1, -1.9],
                surface: None,
                km_min: None,
                km_max: None,
                corners: None,
                relief: None,
                villages: None,
                online: false,
            })
        );
        let approx = parse(&["buscar", "--bbox", "40.0,-2.0,40.1,-1.9", "--km", "8"]).unwrap();
        assert_eq!(
            approx,
            CliCommand::Buscar(BuscarArgs {
                bbox: [40.0, -2.0, 40.1, -1.9],
                surface: None,
                km_min: Some(8.0),
                km_max: Some(8.0),
                corners: None,
                relief: None,
                villages: None,
                online: false,
            })
        );
        assert!(parse(&["buscar"]).is_err());
        assert!(parse(&["buscar", "--bbox", "40.0,-2.0,40.1,-1.9", "--km", "0"]).is_err());
        assert!(parse(&["buscar", "--bbox", "40.0,-2.0,40.1,-1.9", "--km", "10-6"]).is_err());
        assert!(
            parse(&["buscar", "--bbox", "40.0,-2.0,40.1,-1.9", "--firme", "barro"]).is_err()
        );
    }
}

    #[test]
    fn audit_takes_a_track_folder_and_its_outputs() {
        let parse = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
        };
        assert_eq!(
            parse(&["audit", "C:/tracks/stage"]).unwrap(),
            CliCommand::Audit(AuditArgs {
                track: PathBuf::from("C:/tracks/stage"),
                json: false,
                data: false,
                csv: None,
                plan: None,
                furniture: false,
                limit_kmh: None,
                ground: false,
                draw: false,
                exam: false,
                walk: false,
                shots: None,
                max_shots: 20,
            })
        );
        assert_eq!(
            parse(&[
                "audit",
                "C:/tracks/stage",
                "--json",
                "--ground",
                "--csv",
                "perfil.csv",
                "--plan",
                "1200,-340,150,plano.png",
                "--furniture",
            ])
            .unwrap(),
            CliCommand::Audit(AuditArgs {
                track: PathBuf::from("C:/tracks/stage"),
                json: true,
                data: false,
                csv: Some(PathBuf::from("perfil.csv")),
                plan: Some(PlanArgs {
                    x: 1200.0,
                    z: -340.0,
                    radius: 150.0,
                    out: PathBuf::from("plano.png"),
                }),
                furniture: true,
                limit_kmh: None,
                ground: true,
                draw: false,
                exam: false,
                walk: false,
                shots: None,
                max_shots: 20,
            })
        );
        let err = |args: &[&str]| {
            parse_args(
                std::iter::once("terracorsa")
                    .chain(args.iter().copied())
                    .map(String::from),
            )
            .unwrap_err()
        };
        assert!(err(&["audit"]).contains("carpeta_pista"));
        assert!(err(&["audit", "a", "b"]).contains("one track folder"));
        assert!(err(&["audit", "a", "--nope"]).contains("Unknown option"));
        assert!(err(&["audit", "a", "--csv"]).contains("--csv"));
        assert!(err(&["audit", "a", "--plan", "1,2,3"]).contains("Expected x,z,radio"));
        assert!(err(&["audit", "a", "--plan", "1,2,0,out.png"]).contains("must be positive"));
        assert_eq!(
            parse(&["audit", "C:/tracks/stage", "--data"]).unwrap(),
            CliCommand::Audit(AuditArgs {
                track: PathBuf::from("C:/tracks/stage"),
                json: false,
                data: true,
                csv: None,
                plan: None,
                furniture: false,
                limit_kmh: None,
                ground: false,
                draw: false,
                exam: false,
                walk: false,
                shots: None,
                max_shots: 20,
            })
        );
    }
