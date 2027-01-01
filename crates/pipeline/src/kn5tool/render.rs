// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! `terracorsa kn5 render`: frames of any `.kn5` track, painted by software.
//!
//! Every station of the route is painted twice: with its textures, which is what the driver sees,
//! and as a texel-density map, which is the number behind "this ground looks sharper than that
//! one". Both come from the same walk of the geometry.

use std::path::PathBuf;

use super::paint::paint_track;
use super::raster::{PaintMode, Panel, Sheet};
use super::scan::SceneScan;
use super::{stations_along_route, Station, Track, DEFAULT_FOV_DEG};

/// One camera given on the command line: `x,y,z,yaw,pitch[,fov]`.
#[derive(Debug, Clone, PartialEq)]
pub struct FreeCamera {
    pub name: String,
    pub position: [f32; 3],
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub fov_deg: f32,
}

impl FreeCamera {
    /// Parses `x,y,z,yaw,pitch[,fov]` into a camera named `name`.
    pub fn parse(name: &str, text: &str) -> Result<Self, String> {
        let values: Vec<f32> = text
            .split(',')
            .map(|value| {
                value
                    .trim()
                    .parse::<f32>()
                    .map_err(|error| format!("Camera '{name}': invalid number '{}': {error}", value.trim()))
            })
            .collect::<Result<_, _>>()?;
        if values.len() != 5 && values.len() != 6 {
            return Err(format!(
                "Camera '{name}': expected 5 or 6 numbers (x,y,z,yaw,pitch[,fov]), got {}",
                values.len()
            ));
        }
        let camera = Self {
            name: name.to_string(),
            position: [values[0], values[1], values[2]],
            yaw_deg: values[3],
            pitch_deg: values[4],
            fov_deg: values.get(5).copied().unwrap_or(DEFAULT_FOV_DEG),
        };
        if !(1.0..=170.0).contains(&camera.fov_deg) {
            return Err(format!("Camera '{name}': field of view must be 1-170 degrees"));
        }
        Ok(camera)
    }
}

/// A top-down view centred on a point of the track.
#[derive(Debug, Clone, PartialEq)]
pub struct TopView {
    pub x: f32,
    pub z: f32,
    pub radius_m: f32,
}

impl TopView {
    /// Parses `x,z,radius`.
    pub fn parse(text: &str) -> Result<Self, String> {
        let values: Vec<f32> = text
            .split(',')
            .map(|value| {
                value
                    .trim()
                    .parse::<f32>()
                    .map_err(|error| format!("--top: invalid number '{}': {error}", value.trim()))
            })
            .collect::<Result<_, _>>()?;
        if values.len() != 3 {
            return Err(format!("--top expects x,z,radius, got {}", values.len()));
        }
        if values[2] <= 0.0 {
            return Err("--top: the radius must be positive".to_string());
        }
        Ok(Self {
            x: values[0],
            z: values[1],
            radius_m: values[2],
        })
    }
}

/// What a render run produced.
#[derive(Debug, Clone, Default)]
pub struct RenderOutcome {
    pub images: Vec<PathBuf>,
    pub stations: Vec<Station>,
    pub painted_triangles: u64,
    pub culled_meshes: usize,
    pub textures: usize,
    pub texture_bytes: usize,
    pub reduced_textures: usize,
    pub warnings: Vec<String>,
}

/// Options of `terracorsa kn5 render`.
#[derive(Debug, Clone)]
pub struct RenderOptions {
    pub out: PathBuf,
    /// Stations along the AI line; 0 renders none.
    pub along_ai: usize,
    pub cameras: Vec<FreeCamera>,
    pub top: Option<TopView>,
    pub size: (usize, usize),
}

/// Renders the requested frames of a track.
pub fn render(track: &Track, scene: &SceneScan, options: &RenderOptions) -> Result<RenderOutcome, String> {
    std::fs::create_dir_all(&options.out)
        .map_err(|error| format!("cannot create {}: {error}", options.out.display()))?;
    let stations = if options.along_ai > 0 && track.ai.len() > 1 {
        stations_along_route(&track.ai, options.along_ai, "ai")
    } else {
        Vec::new()
    };
    let mut sheets: Vec<Sheet> = Vec::new();
    let mut panels: Vec<Panel> = Vec::new();
    let mut plan: Vec<(String, Vec<usize>, Vec<usize>)> = Vec::new();

    for station in &stations {
        let shaded = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::Shaded));
        let density = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::TexelDensity));
        panels.push(Panel::new(
            shaded,
            0,
            0,
            options.size.0,
            options.size.1,
            station.eye,
            station.yaw_deg,
            station.pitch_deg,
            station.fov_deg,
            PaintMode::Shaded,
            station.name.clone(),
        ));
        panels.push(Panel::new(
            density,
            0,
            0,
            options.size.0,
            options.size.1,
            station.eye,
            station.yaw_deg,
            station.pitch_deg,
            station.fov_deg,
            PaintMode::TexelDensity,
            station.name.clone(),
        ));
        plan.push((station.name.clone(), vec![shaded], vec![density]));
    }

    for camera in &options.cameras {
        let shaded = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::Shaded));
        let density = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::TexelDensity));
        for (sheet, mode) in [(shaded, PaintMode::Shaded), (density, PaintMode::TexelDensity)] {
            panels.push(Panel::new(
                sheet,
                0,
                0,
                options.size.0,
                options.size.1,
                camera.position,
                camera.yaw_deg,
                camera.pitch_deg,
                camera.fov_deg,
                mode,
                camera.name.clone(),
            ));
        }
        plan.push((camera.name.clone(), vec![shaded], vec![density]));
    }

    if let Some(top) = &options.top {
        let shaded = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::Shaded));
        let density = sheets.len();
        sheets.push(Sheet::new(options.size.0, options.size.1, PaintMode::TexelDensity));
        let ground = if scene.sphere_bounds().is_empty() {
            0.0
        } else {
            scene.sphere_bounds().max[1]
        };
        // A camera far enough above the point for the field of view to cover the radius.
        let fov_deg = 60.0_f32;
        let eye = [
            top.x,
            ground + top.radius_m / (fov_deg.to_radians() * 0.5).tan(),
            top.z,
        ];
        for (sheet, mode) in [(shaded, PaintMode::Shaded), (density, PaintMode::TexelDensity)] {
            panels.push(
                Panel::new(
                    sheet,
                    0,
                    0,
                    options.size.0,
                    options.size.1,
                    eye,
                    0.0,
                    -90.0,
                    fov_deg,
                    mode,
                    "planta".to_string(),
                )
                .as_map(),
            );
        }
        plan.push(("planta".to_string(), vec![shaded], vec![density]));
    }

    if panels.is_empty() {
        return Err(
            "nothing to render: ask for --along-ai N, --cam ... or --top x,z,radius".to_string(),
        );
    }

    let report = paint_track(track, scene, &mut sheets, &panels)?;
    let mut images = Vec::new();
    for (name, shaded, density) in plan {
        for (suffix, list) in [("", shaded), ("-densidad", density)] {
            for sheet in list {
                let path = options.out.join(format!("{name}{suffix}.png"));
                sheets[sheet]
                    .write_png(&path)
                    .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
                images.push(path);
            }
        }
    }
    Ok(RenderOutcome {
        images,
        stations,
        painted_triangles: report.painted_triangles,
        culled_meshes: report.culled_meshes,
        textures: report.textures,
        texture_bytes: report.texture_bytes,
        reduced_textures: report.reduced_textures,
        warnings: report.warnings,
    })
}
