// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Assetto Corsa & Custom Shaders Patch configuration and raster generators.

use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

use crate::csp_live::generate_live_surfaces_header;
use crate::exporter::{TrackKind, TrackPackageInput};
use crate::kn5::encode_rgba_png;
use crate::Result;

/// Entry in `models.ini` representing one `.kn5` file and its LOD window.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModelEntry {
    pub file: String,
    pub position: [f32; 3],
    pub rotation: [f32; 3],
    pub lod_in: f32,
    pub lod_out: f32,
}

impl ModelEntry {
    pub fn new(file: impl Into<String>, lod_in: f32, lod_out: f32) -> Self {
        Self {
            file: file.into(),
            position: [0.0, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0],
            lod_in,
            lod_out,
        }
    }
}

/// Generates `models.ini` supporting both single-`.kn5` and multi-chunk `.kn5` layouts.
pub fn generate_models_ini(entries: &[ModelEntry]) -> String {
    let mut out = String::new();
    for (idx, entry) in entries.iter().enumerate() {
        let _ = writeln!(out, "[MODEL_{idx}]");
        let _ = writeln!(out, "FILE={}", entry.file);
        let _ = writeln!(
            out,
            "POSITION={:.3},{:.3},{:.3}",
            entry.position[0], entry.position[1], entry.position[2]
        );
        let _ = writeln!(
            out,
            "ROTATION={:.3},{:.3},{:.3}",
            entry.rotation[0], entry.rotation[1], entry.rotation[2]
        );
        let _ = writeln!(out, "LOD_IN={:.0}", entry.lod_in);
        let _ = writeln!(out, "LOD_OUT={:.0}", entry.lod_out);
        out.push('\n');
    }
    out
}

/// One `[SURFACE_n]` block of `data/surfaces.ini`.
///
/// The numbers follow the usual values of the Kunos tracks and of the community: asphalt around
/// 0.98, grass 0.60-0.75, dirt 0.70-0.80, gravel 0.62-0.70. Departing from them on the loose
/// surfaces is what makes leaving the road feel like wet clay: with `DAMPING` near the top of the
/// range the suspension stiffens on every rut and with `FRICTION` well below the range the car
/// ploughs in and cannot climb back onto the asphalt. Grass stays `IS_VALID_TRACK=0` because it
/// is not part of the circuit (it is what invalidates a cut lap), and the slowdown comes from the
/// grip and the damping, not from that flag.
struct SurfaceDef {
    key: &'static str,
    friction: f32,
    damping: f32,
    is_valid_track: u8,
    is_pitlane: u8,
    dirt_additive: f32,
    sin_height: f32,
    sin_length: f32,
    vibration_gain: f32,
    vibration_length: f32,
    ext_surface_type: Option<&'static str>,
}

const ALL_SURFACES: &[SurfaceDef] = &[
    SurfaceDef {
        key: "ROAD",
        friction: 0.98,
        damping: 0.0,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.0,
        sin_height: 0.0,
        sin_length: 0.0,
        vibration_gain: 0.0,
        vibration_length: 0.0,
        ext_surface_type: None,
    },
    SurfaceDef {
        key: "PITLANE",
        friction: 0.96,
        damping: 0.0,
        is_valid_track: 1,
        is_pitlane: 1,
        dirt_additive: 0.0,
        sin_height: 0.0,
        sin_length: 0.0,
        vibration_gain: 0.0,
        vibration_length: 0.0,
        ext_surface_type: None,
    },
    SurfaceDef {
        key: "PAVEMENT",
        friction: 0.92,
        damping: 0.01,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.0,
        sin_height: 0.005,
        sin_length: 0.4,
        vibration_gain: 0.1,
        vibration_length: 0.5,
        ext_surface_type: None,
    },
    SurfaceDef {
        key: "KERB",
        friction: 0.94,
        damping: 0.0,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.0,
        sin_height: 0.012,
        sin_length: 0.35,
        vibration_gain: 0.45,
        vibration_length: 0.8,
        ext_surface_type: Some("KERB"),
    },
    SurfaceDef {
        key: "GRASS",
        friction: 0.72,
        damping: 0.02,
        is_valid_track: 0,
        is_pitlane: 0,
        dirt_additive: 0.4,
        sin_height: 0.020,
        sin_length: 1.60,
        vibration_gain: 0.2,
        vibration_length: 1.0,
        ext_surface_type: Some("GRASS"),
    },
    SurfaceDef {
        key: "SAND",
        friction: 0.55,
        damping: 0.20,
        is_valid_track: 0,
        is_pitlane: 0,
        dirt_additive: 0.7,
        sin_height: 0.030,
        sin_length: 1.5,
        vibration_gain: 0.2,
        vibration_length: 1.2,
        ext_surface_type: Some("SAND"),
    },
    SurfaceDef {
        key: "DIRT",
        friction: 0.76,
        damping: 0.04,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.6,
        sin_height: 0.020,
        sin_length: 1.20,
        vibration_gain: 0.28,
        vibration_length: 0.9,
        ext_surface_type: Some("GRAVEL"),
    },
    SurfaceDef {
        key: "GRAVEL",
        friction: 0.70,
        damping: 0.06,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.75,
        sin_height: 0.020,
        sin_length: 1.00,
        vibration_gain: 0.34,
        vibration_length: 0.7,
        ext_surface_type: Some("GRAVEL"),
    },
    SurfaceDef {
        key: "WATER",
        friction: 0.35,
        damping: 0.65,
        is_valid_track: 0,
        is_pitlane: 0,
        dirt_additive: 0.0,
        sin_height: 0.0,
        sin_length: 0.0,
        vibration_gain: 0.05,
        vibration_length: 1.0,
        // CSP has no water family for SurfacesFX: the documented ones are EXTRATURF, GRASS,
        // GRAVEL, KERB, OLD, SAND, ICE and SNOW, so a `WATER` value is a key the patch ignores.
        ext_surface_type: None,
    },
    SurfaceDef {
        key: "SNOW",
        friction: 0.48,
        damping: 0.18,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.5,
        sin_height: 0.03,
        sin_length: 1.1,
        vibration_gain: 0.18,
        vibration_length: 1.0,
        ext_surface_type: Some("SNOW"),
    },
    // No `WALL` entry on purpose: AC only treats `1WALL_*` meshes as solid collision walls
    // when `WALL` is *not* a surface. Declaring it turns every wall into drivable ground: the
    // wheels climb the sloped ends of a guardrail and the car passes straight through vertical
    // faces (buildings, trunks, the tall part of the guardrail). Tested in AC on 2026-11-24.
    SurfaceDef {
        key: "LOOSE",
        friction: 0.78,
        damping: 0.06,
        is_valid_track: 1,
        is_pitlane: 0,
        dirt_additive: 0.8,
        sin_height: 0.020,
        sin_length: 1.05,
        vibration_gain: 0.32,
        vibration_length: 0.75,
        ext_surface_type: Some("GRAVEL"),
    },
];

/// Generates `data/surfaces.ini` with the whole TerraCorsa surface catalogue.
///
/// When `csp_live_enabled` is `true`, prepends `[_SCRIPTING_PHYSICS]`
/// `ALLOW_TRACK_SCRIPTS=1` and sets `WAV_PITCH=extended-0`.
pub fn generate_surfaces_ini(csp_live_enabled: bool) -> String {
    generate_surfaces_ini_for(csp_live_enabled, &[])
}

/// The surface key AC reads off a mesh name: the token after the leading digits, up to the first
/// underscore (`1ROAD_main_3` → `ROAD`). `None` when the name does not start with a digit, which is
/// how AC tells a visual mesh from a physics surface.
pub fn surface_key_of_mesh(name: &str) -> Option<&str> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    Some(rest.split('_').next().unwrap_or(""))
}

/// Same as [`generate_surfaces_ini`], writing only the surfaces `used` names.
///
/// A block that no mesh names is dead weight in the file the user reads and takes to the track
/// forum: on a rural stage the snow and the sand blocks have nothing to drive on. `used` empty
/// keeps the whole catalogue, which is what the preview and the tests ask for.
pub fn generate_surfaces_ini_for(csp_live_enabled: bool, used: &[String]) -> String {
    let mut out = String::new();
    if csp_live_enabled {
        out.push_str(generate_live_surfaces_header());
        out.push('\n');
    }

    let wav_pitch = if csp_live_enabled { "extended-0" } else { "0" };

    let written: Vec<&SurfaceDef> = ALL_SURFACES
        .iter()
        .filter(|surface| used.is_empty() || used.iter().any(|key| key == surface.key))
        .collect();
    for (idx, s) in written.iter().enumerate() {
        let _ = writeln!(out, "[SURFACE_{idx}]");
        let _ = writeln!(out, "KEY={}", s.key);
        let _ = writeln!(out, "FRICTION={:.2}", s.friction);
        let _ = writeln!(out, "DAMPING={:.2}", s.damping);
        out.push_str("WAV=\n");
        let _ = writeln!(out, "WAV_PITCH={wav_pitch}");
        out.push_str("FF_EFFECT=0\n");
        let _ = writeln!(out, "DIRT_ADDITIVE={:.2}", s.dirt_additive);
        let _ = writeln!(out, "IS_VALID_TRACK={}", s.is_valid_track);
        out.push_str("BLACK_FLAG_TIME=0\n");
        let _ = writeln!(out, "SIN_HEIGHT={:.3}", s.sin_height);
        let _ = writeln!(out, "SIN_LENGTH={:.2}", s.sin_length);
        let _ = writeln!(out, "IS_PITLANE={}", s.is_pitlane);
        let _ = writeln!(out, "VIBRATION_GAIN={:.2}", s.vibration_gain);
        let _ = writeln!(out, "VIBRATION_LENGTH={:.2}", s.vibration_length);
        if let Some(ext) = s.ext_surface_type {
            let _ = writeln!(out, "_EXT_SURFACE_TYPE={ext}");
        }
        out.push('\n');
    }
    out
}

/// Returns `true` when `key` is one of the 12 AC surface keys written to `data/surfaces.ini`.
pub fn is_valid_surface_key(key: &str) -> bool {
    ALL_SURFACES.iter().any(|s| s.key == key)
}

/// Trackside TV camera definition for `data/cameras.ini`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackCamera {
    pub name: String,
    pub position: [f32; 3],
    pub forward: [f32; 3],
    pub up: [f32; 3],
    pub min_fov: f32,
    pub max_fov: f32,
    pub in_point: f32,
    pub out_point: f32,
}

/// Up vector of a camera that looks along `forward`: the world up made square to it.
///
/// AC builds the view matrix of a TV camera out of `FORWARD` and `UP`, and the cameras of the
/// tracks that ship with the game carry a pair that is orthogonal. A plain `(0, 1, 0)` next to a
/// forward that points down leaks into the basis and rolls the picture.
pub fn camera_up(forward: [f32; 3]) -> [f32; 3] {
    let len = (forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]).sqrt();
    if len < 1e-5 {
        return [0.0, 1.0, 0.0];
    }
    let forward = [forward[0] / len, forward[1] / len, forward[2] / len];
    // world_up - forward * (forward · world_up), with world_up = (0, 1, 0).
    let dot = forward[1];
    let up = [
        -forward[0] * dot,
        1.0 - forward[1] * dot,
        -forward[2] * dot,
    ];
    let up_len = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
    if up_len < 1e-4 {
        // A camera looking straight up or down has no world up to lean on.
        return [0.0, 0.0, 1.0];
    }
    [up[0] / up_len, up[1] / up_len, up[2] / up_len]
}

/// Builds a default set of elevated roadside TV cameras spaced evenly along a spline.
pub fn auto_cameras_from_points(points: &[[f32; 3]], count: usize) -> Vec<TrackCamera> {
    if points.len() < 2 || count == 0 {
        let forward = [-1.0, -0.3, 0.0];
        return vec![TrackCamera {
            name: "CAM_0".to_string(),
            position: [12.0, 6.0, 0.0],
            forward,
            up: camera_up(forward),
            min_fov: 18.0,
            max_fov: 45.0,
            in_point: 0.0,
            out_point: 1.0,
        }];
    }

    let cam_count = count.min(points.len());
    let mut cams = Vec::with_capacity(cam_count);
    for c in 0..cam_count {
        let idx = (c * points.len()) / cam_count;
        let next_idx = (idx + 1).min(points.len() - 1);
        let prev_idx = idx.saturating_sub(1);
        let p = points[idx];
        let a = points[prev_idx];
        let b = points[next_idx];
        let tx = b[0] - a[0];
        let tz = b[2] - a[2];
        let tlen = (tx * tx + tz * tz).sqrt().max(1e-4);
        // Right lateral offset ~14m, height +6.5m
        let nx = -tz / tlen;
        let nz = tx / tlen;
        let side = if c % 2 == 0 { 1.0 } else { -1.0 };
        let cam_pos = [p[0] + nx * 14.0 * side, p[1] + 6.5, p[2] + nz * 14.0 * side];
        let fx = p[0] - cam_pos[0];
        let fy = (p[1] + 1.0) - cam_pos[1];
        let fz = p[2] - cam_pos[2];
        let flen = (fx * fx + fy * fy + fz * fz).sqrt().max(1e-4);

        let in_pt = c as f32 / cam_count as f32;
        let out_pt = (c + 1) as f32 / cam_count as f32;
        let forward = [fx / flen, fy / flen, fz / flen];
        cams.push(TrackCamera {
            name: format!("CAM_{c}"),
            position: cam_pos,
            forward,
            up: camera_up(forward),
            min_fov: 15.0,
            max_fov: 45.0,
            in_point: in_pt,
            out_point: out_pt,
        });
    }
    cams
}

/// Generates `data/cameras.ini`.
pub fn generate_cameras_ini(cameras: &[TrackCamera], set_name: &str) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "[HEADER]");
    let _ = writeln!(out, "VERSION=3");
    let _ = writeln!(out, "CAMERA_COUNT={}", cameras.len());
    let _ = writeln!(out, "SET_NAME={set_name}\n");

    for (idx, cam) in cameras.iter().enumerate() {
        let _ = writeln!(out, "[CAMERA_{idx}]");
        let _ = writeln!(out, "NAME={}", cam.name);
        let _ = writeln!(
            out,
            "POSITION={:.3},{:.3},{:.3}",
            cam.position[0], cam.position[1], cam.position[2]
        );
        let _ = writeln!(
            out,
            "FORWARD={:.4},{:.4},{:.4}",
            cam.forward[0], cam.forward[1], cam.forward[2]
        );
        let _ = writeln!(
            out,
            "UP={:.3},{:.3},{:.3}",
            cam.up[0], cam.up[1], cam.up[2]
        );
        let _ = writeln!(out, "MIN_FOV={:.1}", cam.min_fov);
        let _ = writeln!(out, "MAX_FOV={:.1}", cam.max_fov);
        let _ = writeln!(out, "IN_POINT={:.4}", cam.in_point);
        let _ = writeln!(out, "OUT_POINT={:.4}", cam.out_point);
        out.push_str(
            "SHADOW_SPLIT0=1.8\n\
             SHADOW_SPLIT1=20\n\
             SHADOW_SPLIT2=180\n\
             NEAR_PLANE=0.1\n\
             FAR_PLANE=15000\n\
             MIN_EXPOSURE=0\n\
             MAX_EXPOSURE=10000\n\
             DOF_FACTOR=0\n\
             DOF_RANGE=10000\n\
             DOF_FOCUS=0\n\
             DOF_MANUAL=0\n\
             SPLINE=\n\
             SPLINE_ROTATION=0\n\
             FOV_GAMMA=1\n\n",
        );
    }
    out
}

/// Generates `data/lighting.ini`.
pub fn generate_lighting_ini(sun_pitch_deg: f32, sun_heading_deg: f32) -> String {
    format!(
        "[LIGHTING]\n\
         SUN_PITCH_ANGLE={sun_pitch_deg:.1}\n\
         SUN_HEADING_ANGLE={sun_heading_deg:.1}\n\
         AMBIENT_MULT=1.0\n\
         DIFFUSE_MULT=1.0\n"
    )
}

/// Point that lifts the pen: the drawing of an open world is every street of the zone, and a list
/// of points is one line only until one of these.
pub const OUTLINE_BREAK: [f32; 2] = [f32::NAN, f32::NAN];

/// Projection mapping world `(x, z)` coordinates to `map.png` / `outline.png` pixels.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MapProjection {
    pub width: u32,
    pub height: u32,
    pub margin: u32,
    pub scale_factor: f32,
    pub x_offset: f32,
    pub z_offset: f32,
    pub drawing_size: u32,
}

/// Canvas of the Content Manager card images: 16:9, the shape of the box CM draws them in.
pub const CARD_PREVIEW_WIDTH: u32 = 1024;
pub const CARD_PREVIEW_HEIGHT: u32 = 576;

impl MapProjection {
    /// Fits a square/rectangular map canvas to the supplied 2D `[x, z]` points.
    pub fn from_points(points: &[[f32; 2]], max_dim: u32, margin: u32) -> Self {
        let max_dim = max_dim.max(128);
        if points.is_empty() {
            return Self {
                width: max_dim,
                height: max_dim,
                margin,
                scale_factor: 1.0,
                x_offset: (max_dim / 2) as f32,
                z_offset: (max_dim / 2) as f32,
                drawing_size: 8,
            };
        }

        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_z = f32::INFINITY;
        let mut max_z = f32::NEG_INFINITY;
        for &[x, z] in points {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_z = min_z.min(z);
            max_z = max_z.max(z);
        }

        let span_x = (max_x - min_x).max(10.0);
        let span_z = (max_z - min_z).max(10.0);
        let usable = (max_dim - 2 * margin) as f32;
        let scale_factor = (span_x.max(span_z) / usable).max(0.05);

        let width = ((span_x / scale_factor).ceil() as u32 + 2 * margin).max(128);
        let height = ((span_z / scale_factor).ceil() as u32 + 2 * margin).max(128);
        let x_offset = -min_x + (margin as f32) * scale_factor;
        let z_offset = -min_z + (margin as f32) * scale_factor;

        Self {
            width,
            height,
            margin,
            scale_factor,
            x_offset,
            z_offset,
            drawing_size: 10,
        }
    }

    /// Projection of the two Content Manager card images (`ui/outline.png` and `ui/preview.png`).
    ///
    /// Both are written on this same canvas and with this same projection because Content Manager
    /// superposes them: the preview fills its card and the outline is fitted inside it, so with two
    /// different shapes the blue line ended up magnified and shifted against the white one. A fixed
    /// 16:9 canvas with the route centred gives the same picture either way.
    pub fn for_card(points: &[[f32; 2]]) -> Self {
        Self::fit_canvas(points, CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT, 32)
    }

    /// Fits `points` inside a fixed `width`×`height` canvas, centred, keeping `margin` pixels free.
    pub fn fit_canvas(points: &[[f32; 2]], width: u32, height: u32, margin: u32) -> Self {
        let width = width.max(128);
        let height = height.max(128);
        let margin = margin.min(width / 4).min(height / 4);
        if points.is_empty() {
            return Self {
                width,
                height,
                margin,
                scale_factor: 1.0,
                x_offset: (width / 2) as f32,
                z_offset: (height / 2) as f32,
                drawing_size: 10,
            };
        }

        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_z = f32::INFINITY;
        let mut max_z = f32::NEG_INFINITY;
        for &[x, z] in points {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_z = min_z.min(z);
            max_z = max_z.max(z);
        }

        let span_x = (max_x - min_x).max(1.0);
        let span_z = (max_z - min_z).max(1.0);
        let usable_w = (width - 2 * margin) as f32;
        let usable_h = (height - 2 * margin) as f32;
        let scale_factor = (span_x / usable_w).max(span_z / usable_h).max(0.05);

        // The axis the route does not fill keeps an equal border on both sides.
        let pad_x = (usable_w - span_x / scale_factor) / 2.0;
        let pad_z = (usable_h - span_z / scale_factor) / 2.0;
        let x_offset = (margin as f32 + pad_x) * scale_factor - min_x;
        let z_offset = (margin as f32 + pad_z) * scale_factor - min_z;

        Self {
            width,
            height,
            margin,
            scale_factor,
            x_offset,
            z_offset,
            drawing_size: 10,
        }
    }

    /// Converts world `(x, z)` meters to pixel coordinates `(px, py)`.
    pub fn world_to_pixel(&self, x: f32, z: f32) -> (f32, f32) {
        (
            (x + self.x_offset) / self.scale_factor,
            (z + self.z_offset) / self.scale_factor,
        )
    }
}

/// Generates `data/map.ini` matching [`MapProjection`].
pub fn generate_map_ini(proj: &MapProjection) -> String {
    format!(
        "[PARAMETERS]\n\
         WIDTH={}\n\
         HEIGHT={}\n\
         MARGIN={}\n\
         SCALE_FACTOR={:.4}\n\
         X_OFFSET={:.3}\n\
         Z_OFFSET={:.3}\n\
         DRAWING_SIZE={}\n",
        proj.width,
        proj.height,
        proj.margin,
        proj.scale_factor,
        proj.x_offset,
        proj.z_offset,
        proj.drawing_size
    )
}

/// Renders `map.png` (transparent background with crisp white track line).
pub fn render_map_png(points: &[[f32; 2]], proj: &MapProjection) -> Result<Vec<u8>> {
    render_polyline_png(points, proj, [0, 0, 0, 0], [255, 255, 255, 255], 3)
}

/// Renders `ui/outline.png` (transparent background with crisp white outline).
pub fn render_outline_png(points: &[[f32; 2]], proj: &MapProjection) -> Result<Vec<u8>> {
    render_polyline_png(points, proj, [0, 0, 0, 0], [255, 255, 255, 255], 4)
}

/// Renders `ui/preview.png` (stylized dark topographic card with track path and start dot).
///
/// It shares the canvas and the projection of `ui/outline.png`: Content Manager superposes both
/// images, so a path drawn with another framing would show the blue line off the white one.
pub fn render_preview_png(points: &[[f32; 2]], proj: &MapProjection) -> Result<Vec<u8>> {
    let width = proj.width;
    let height = proj.height;
    let mut rgba = vec![0u8; (width * height * 4) as usize];

    // Subtle dark slate gradient + contour grid
    for y in 0..height {
        for x in 0..width {
            let idx = ((y * width + x) * 4) as usize;
            let t = y as f32 / height as f32;
            let grid = (x % 64 == 0) || (y % 64 == 0);
            let r = (18.0 + 12.0 * (1.0 - t) + if grid { 8.0 } else { 0.0 }) as u8;
            let g = (24.0 + 18.0 * (1.0 - t) + if grid { 10.0 } else { 0.0 }) as u8;
            let b = (34.0 + 26.0 * (1.0 - t) + if grid { 14.0 } else { 0.0 }) as u8;
            rgba[idx] = r;
            rgba[idx + 1] = g;
            rgba[idx + 2] = b;
            rgba[idx + 3] = 255;
        }
    }

    if points.len() >= 2 {
        draw_polyline(
            &mut rgba,
            width,
            height,
            points,
            proj,
            [56, 189, 248, 255],
            5,
        );
        let (sx, sy) = proj.world_to_pixel(points[0][0], points[0][1]);
        draw_disc(&mut rgba, width, height, sx, sy, 9, [34, 197, 94, 255]);
    }

    encode_rgba_png(width, height, &rgba)
}

/// Draws the route over the aerial photo whose ground box is `photo_rect`
/// `[min_x, min_z, max_x, max_z]` in the same local metres as `points`.
///
/// The photo fills the card and the route is drawn on it as a thick white line over a dark
/// outline, with a green dot at the start and a red one at the finish. Content Manager shows this
/// card next to `ui/outline.png`, so the two share the canvas and the projection and the blue
/// line of the outline stays on top of the white one.
///
/// `photo` is the PNG the build already downloaded for the corridor; a photo that does not
/// decode falls back to nothing, and the exporter keeps the stylized card.
pub fn render_preview_png_on_photo(
    points: &[[f32; 2]],
    proj: &MapProjection,
    photo: &[u8],
    photo_rect: [f32; 4],
) -> Option<Vec<u8>> {
    let (width, height, rgba) = crate::dds::decode_image_rgba8(photo).ok()?;
    if width == 0 || height == 0 || points.len() < 2 {
        return None;
    }
    let (photo_w, photo_h) = (width as f32, height as f32);
    let out_w = proj.width;
    let out_h = proj.height;
    let mut canvas = vec![0u8; (out_w * out_h * 4) as usize];
    // Where the photo does not reach, the card keeps the dark slate of the stylized one instead
    // of leaving a transparent margin Content Manager would draw as a hole.
    for pixel in canvas.as_chunks_mut::<4>().0 {
        pixel.copy_from_slice(&[24, 30, 40, 255]);
    }

    // Every pixel of the card maps back to a pixel of the photo through the same projection that
    // places the route, so the line always follows the tarmac it was drawn on.
    let (world_x0, world_z0) = pixel_to_world(proj, 0.0, 0.0);
    let (world_x1, world_z1) = pixel_to_world(proj, out_w as f32, out_h as f32);
    let span_x = (world_x1 - world_x0).max(1e-3);
    let span_z = (world_z1 - world_z0).max(1e-3);
    let rect_span_x = (photo_rect[2] - photo_rect[0]).max(1e-3);
    let rect_span_z = (photo_rect[3] - photo_rect[1]).max(1e-3);
    let mut covered = 0usize;
    for y in 0..out_h {
        let wz = world_z0 + span_z * (y as f32 + 0.5) / out_h as f32;
        let fy = (wz - photo_rect[1]) / rect_span_z;
        if !(0.0..=1.0).contains(&fy) {
            continue;
        }
        let sy = ((fy * photo_h) as u32).min(height - 1);
        for x in 0..out_w {
            let wx = world_x0 + span_x * (x as f32 + 0.5) / out_w as f32;
            let fx = (wx - photo_rect[0]) / rect_span_x;
            if !(0.0..=1.0).contains(&fx) {
                continue;
            }
            covered += 1;
            let sx = ((fx * photo_w) as u32).min(width - 1);
            let src = ((sy * width + sx) * 4) as usize;
            let dst = ((y * out_w + x) * 4) as usize;
            // The photo is used as it arrived, only slightly veiled so the route reads on it.
            for channel in 0..3 {
                let value = f32::from(rgba[src + channel]) * 0.78 + 24.0;
                canvas[dst + channel] = value.clamp(0.0, 255.0) as u8;
            }
            canvas[dst + 3] = 255;
        }
    }
    // A photo that covers none of the framed area would leave the route on an empty card: that is
    // the caller's cue to keep the stylized one.
    if covered * 100 < (out_w * out_h) as usize {
        return None;
    }

    let outline: Vec<[f32; 2]> = points.to_vec();
    draw_polyline(&mut canvas, out_w, out_h, &outline, proj, [16, 18, 20, 255], 9);
    draw_polyline(&mut canvas, out_w, out_h, &outline, proj, [246, 246, 242, 255], 6);
    let (sx, sy) = proj.world_to_pixel(points[0][0], points[0][1]);
    draw_disc(&mut canvas, out_w, out_h, sx, sy, 11, [22, 128, 60, 255]);
    // An open world has a start and no finish.
    if !points.iter().any(|point| point[0].is_nan()) {
        let (fx, fy) = proj.world_to_pixel(
            points[points.len() - 1][0],
            points[points.len() - 1][1],
        );
        draw_disc(&mut canvas, out_w, out_h, fx, fy, 11, [168, 32, 34, 255]);
    }
    encode_rgba_png(out_w, out_h, &canvas).ok()
}

/// World `(x, z)` of a pixel, the inverse of [`MapProjection::world_to_pixel`].
fn pixel_to_world(proj: &MapProjection, px: f32, py: f32) -> (f32, f32) {
    (
        px * proj.scale_factor - proj.x_offset,
        py * proj.scale_factor - proj.z_offset,
    )
}

fn render_polyline_png(
    points: &[[f32; 2]],
    proj: &MapProjection,
    bg: [u8; 4],
    fg: [u8; 4],
    radius: i32,
) -> Result<Vec<u8>> {
    let mut rgba = vec![0u8; (proj.width * proj.height * 4) as usize];
    if bg[3] != 0 {
        for px in rgba.as_chunks_mut::<4>().0 {
            px.copy_from_slice(&bg);
        }
    }
    if points.len() >= 2 {
        draw_polyline(&mut rgba, proj.width, proj.height, points, proj, fg, radius);
    }
    encode_rgba_png(proj.width, proj.height, &rgba)
}

/// Radius of the pen (px): `route` for a stage, thinner for the street map of an open world, where
/// a whole town has to stay readable.
fn pen(points: &[[f32; 2]], route: i32) -> i32 {
    if points.iter().any(|point| point[0].is_nan()) {
        (route / 3).max(1)
    } else {
        route
    }
}

fn draw_polyline(
    rgba: &mut [u8],
    width: u32,
    height: u32,
    points: &[[f32; 2]],
    proj: &MapProjection,
    color: [u8; 4],
    radius: i32,
) {
    let radius = pen(points, radius);
    for win in points.windows(2) {
        // See `OUTLINE_BREAK`.
        if win[0][0].is_nan() || win[1][0].is_nan() {
            continue;
        }
        let (x0, y0) = proj.world_to_pixel(win[0][0], win[0][1]);
        let (x1, y1) = proj.world_to_pixel(win[1][0], win[1][1]);
        let steps = ((x1 - x0).hypot(y1 - y0).ceil() as i32).max(1);
        for s in 0..=steps {
            let t = s as f32 / steps as f32;
            let px = x0 + (x1 - x0) * t;
            let py = y0 + (y1 - y0) * t;
            draw_disc(rgba, width, height, px, py, radius, color);
        }
    }
}

fn draw_disc(
    rgba: &mut [u8],
    width: u32,
    height: u32,
    cx: f32,
    cy: f32,
    radius: i32,
    color: [u8; 4],
) {
    let ix = cx.round() as i32;
    let iy = cy.round() as i32;
    let r2 = radius * radius;
    for dy in -radius..=radius {
        for dx in -radius..=radius {
            if dx * dx + dy * dy > r2 {
                continue;
            }
            let x = ix + dx;
            let y = iy + dy;
            if x >= 0 && y >= 0 && (x as u32) < width && (y as u32) < height {
                let idx = ((y as u32 * width + x as u32) * 4) as usize;
                rgba[idx..idx + 4].copy_from_slice(&color);
            }
        }
    }
}

/// Streetlight definition for CSP `[LIGHT_N]` sections in `extension/ext_config.ini`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StreetLightInput {
    pub position: [f32; 3],
    pub direction: [f32; 3],
    pub color: [u8; 3],
    pub range_m: f32,
    pub spot_deg: f32,
}

impl Default for StreetLightInput {
    fn default() -> Self {
        Self {
            position: [0.0, 7.0, 0.0],
            direction: [0.0, -1.0, 0.0],
            color: [255, 214, 158],
            range_m: 26.0,
            spot_deg: 110.0,
        }
    }
}

/// Where the blade atlas of the 3D grass is written, relative to `extension/`.
pub const GRASS_FX_TEXTURE: &str = "grass_fx/blades.dds";

/// Materials that are never grown on and hide the grass under them: the carriageway, its edges and
/// everything built. The patch looks from above, so a roof keeps the grass out of its house.
const GRASS_FX_OCCLUDERS: &str = "mat_asphalt, mat_asphalt_t0, mat_asphalt_t1, mat_asphalt_t2, \
    mat_asphalt_t3, mat_asphalt_t4, mat_asphalt_worn, mat_markings, mat_wear, mat_decals, \
    mat_pavement, mat_setts, mat_curb, mat_kerb, mat_gravel, mat_shoulder, mat_dirt, \
    mat_concrete, mat_wall, mat_stone, mat_stone_rubble, mat_roof, mat_industrial_roof, \
    mat_bank_earth, mat_bank_rock, mat_water";

/// The Grass FX sections of `ext_config.ini`: 3D grass on the `ground` materials.
///
/// Without the patch none of this is read. Keys are those of the public `acc-extension-config`
/// wiki, page "Tracks – Grass FX".
pub fn generate_grass_fx_section(ground: &[String]) -> String {
    let ground = ground.join(", ");
    let mut out = String::new();
    let _ = writeln!(out, "[GRASS_FX]");
    // Materials the patch grows grass on, and materials that hide it.
    let _ = writeln!(out, "GRASS_MATERIALS={ground}");
    // The bank faces are named after their palette entry.
    let banks: String = crate::ground_dress::BANK_KINDS
        .iter()
        .flat_map(|kind| {
            (0..crate::ground_dress::BANK_BINS).map(move |bin| format!(", mat_bank_{kind}_{bin}"))
        })
        .collect();
    let _ = writeln!(out, "OCCLUDING_MATERIALS={GRASS_FX_OCCLUDERS}{banks}");
    // Grass only grows where the ground colour says so. MAIN: how green it has to be (higher is
    // patchier); RED: how far towards yellow still counts, for dry grass; MIN/MAX: the luminance
    // band, which leaves out black and bright bare ground.
    out.push_str(
        "MASK_MAIN_THRESHOLD=0.4\n\
         MASK_RED_THRESHOLD=0.3\n\
         MASK_MIN_LUMINANCE=0.03\n\
         MASK_MAX_LUMINANCE=0.45\n",
    );
    // SIZE: 1 is low track grass; TIDY and CUT: 0 is wild and uncut; WIDTH: blade width against
    // its height.
    out.push_str(
        "SHAPE_SIZE=0.9\n\
         SHAPE_TIDY=0.0\n\
         SHAPE_CUT=0.0\n\
         SHAPE_WIDTH=1.0\n",
    );
    // Our own blades: one row of 16 tufts, which take the colour of the ground below.
    let _ = writeln!(out, "TEXTURE={GRASS_FX_TEXTURE}");
    let _ = writeln!(out, "TEXTURE_GRID=16, 1\n");
    // Configuration A is thin grass for bare earth, B grows nothing, for rock.
    out.push_str(
        "[GRASS_FX_CONFIGURATION_A]\n\
         MASK_MAIN_THRESHOLD=1.0\n\
         SHAPE_SIZE=0.6\n\n\
         [GRASS_FX_CONFIGURATION_B]\n\
         MASK_MAIN_THRESHOLD=10\n\n",
    );
    // The channels of the multilayer mask are grass, dry grass, earth and rock: -10 keeps the
    // settings above, "A, 1" and "B, 1" switch to that configuration.
    let _ = writeln!(out, "[GRASS_FX_ADJUSTMENT_0]");
    let _ = writeln!(out, "MATERIALS={ground}");
    out.push_str(
        "USE_MULTILAYER_MASK=1\n\
         MASK_R=-10\n\
         MASK_G=-10\n\
         MASK_B=A, 1\n\
         MASK_A=B, 1\n\n",
    );
    out
}

/// Generates `extension/ext_config.ini` for Custom Shaders Patch.
pub fn generate_ext_config_ini(
    origin_lat: f64,
    origin_lon: f64,
    street_lights: &[StreetLightInput],
) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "[BASIC]");
    let _ = writeln!(out, "SUPPORTS_WIND=1");
    let _ = writeln!(out, "LATITUDE={origin_lat:.6}");
    let _ = writeln!(out, "LONGITUDE={origin_lon:.6}\n");

    out.push_str(
        "[RAIN_FX]\n\
         PUDDLES_MATERIALS=mat_asphalt, mat_asphalt_t0, mat_asphalt_t1, mat_asphalt_t2, mat_asphalt_t3, mat_asphalt_t4, mat_asphalt_worn, mat_pavement, mat_setts, mat_curb, mat_kerb, mat_concrete\n\
         SOAKING_MATERIALS=mat_asphalt, mat_asphalt_t0, mat_asphalt_t1, mat_asphalt_t2, mat_asphalt_t3, mat_asphalt_t4, mat_asphalt_worn, mat_pavement, mat_setts, mat_curb, mat_wall, mat_concrete, mat_roof, mat_facade, mat_facade_ochre, mat_facade_salmon, mat_facade_stone, mat_stone, mat_plaster, mat_industrial_wall, mat_industrial_roof, mat_dirt, mat_gravel, mat_shoulder\n\
         SMOOTH_MATERIALS=mat_asphalt, mat_asphalt_t0, mat_asphalt_t1, mat_asphalt_t2, mat_asphalt_t3, mat_asphalt_t4, mat_asphalt_worn, mat_pavement, mat_setts\n\
         ROUGH_MATERIALS=mat_grass, mat_dirt, mat_gravel, mat_shoulder, mat_concrete\n\
         LINES_MATERIALS=mat_markings\n\n",
    );

    // Grass FX is not here: it needs the names of the ground materials of the stage, so the
    // exporter appends [`generate_grass_fx_section`] when the ground is made of terrain tiles.

    out.push_str(
        "[MATERIAL_ADJUSTMENT_0]\n\
         ACTIVE=1\n\
         MATERIALS=mat_facade, mat_facade_ochre, mat_facade_salmon, mat_facade_stone\n\
         KEY_0=ksEmissive\n\
         VALUE_0=1.6, 1.3, 0.85\n\
         CONDITION=NIGHT_SMOOTH\n\n",
    );

    out.push_str(
        "[LIGHT_SERIES_0]\n\
         ACTIVE=1\n\
         DESCRIPTION=Spanish Roadside Warm Streetlamps\n\
         MATERIALS=mat_asphalt, mat_asphalt_t0, mat_asphalt_t1, mat_asphalt_t2, mat_asphalt_t3, mat_asphalt_t4, mat_concrete, mat_wall\n\
         OFFSET=0, 6.5, 0\n\
         DIRECTION=0, -1, 0\n\
         COLOR=255, 210, 150, 1.8\n\
         RANGE=24.0\n\
         SPOT=125.0\n\
         CONDITION=NIGHT_SMOOTH\n\n",
    );

    for (idx, light) in street_lights.iter().enumerate() {
        let _ = writeln!(out, "[LIGHT_{idx}]");
        out.push_str("ACTIVE=1\n");
        let _ = writeln!(
            out,
            "POSITION={:.3}, {:.3}, {:.3}",
            light.position[0], light.position[1], light.position[2]
        );
        let _ = writeln!(
            out,
            "DIRECTION={:.4}, {:.4}, {:.4}",
            light.direction[0], light.direction[1], light.direction[2]
        );
        let _ = writeln!(
            out,
            "COLOR={},{},{},2.0",
            light.color[0], light.color[1], light.color[2]
        );
        let _ = writeln!(out, "RANGE={:.1}", light.range_m);
        let _ = writeln!(out, "SPOT={:.1}", light.spot_deg);
        out.push_str("CONDITION=NIGHT_SMOOTH\n\n");
    }

    out
}

#[derive(Serialize)]
struct UiTrackJson<'a> {
    name: &'a str,
    description: &'a str,
    tags: &'a [String],
    geotags: Vec<String>,
    country: &'a str,
    city: &'a str,
    length: String,
    width: String,
    pitboxes: String,
    run: &'a str,
    author: &'a str,
    version: &'a str,
    url: &'a str,
}

/// Mention that credits the tool in `ui_track.json`; it is never removed from the card.
pub const TERRACORSA_DESCRIPTION_CREDIT: &str = "Generated with TerraCorsa";

/// Credit that goes in `ui_track.json` when the user removes the optional fields.
pub const TERRACORSA_NAME: &str = "TerraCorsa";

/// Composes the card description: the user's text plus the tool credit, which always goes in.
fn ui_track_description(description: &str) -> String {
    let body = description.trim();
    if body.is_empty() {
        TERRACORSA_DESCRIPTION_CREDIT.to_string()
    } else if body.contains(TERRACORSA_NAME) {
        body.to_string()
    } else {
        format!("{body} · {TERRACORSA_DESCRIPTION_CREDIT}")
    }
}

/// Generates `ui/ui_track.json` for Assetto Corsa and Content Manager.
///
/// The name is whatever the user wrote. `author` and the credit inside the description always
/// mention TerraCorsa; the optional fields (city, tags, description text) arrive empty when the
/// user switched them off.
pub fn generate_ui_track_json(input: &TrackPackageInput) -> Result<String> {
    generate_ui_track_json_with_pitboxes(input, input.pitboxes)
}

/// Same as [`generate_ui_track_json`] with an explicit pitbox count, avoiding cloning `input`.
pub fn generate_ui_track_json_with_pitboxes(
    input: &TrackPackageInput,
    pitboxes: u32,
) -> Result<String> {
    let run = match input.track_kind {
        TrackKind::Circuit => "clockwise",
        TrackKind::RallyStage => "point to point",
        TrackKind::FreeRoam => "free roam",
    };
    let description = ui_track_description(&input.description);
    let author = match input.author.trim() {
        "" => TERRACORSA_NAME,
        author => author,
    };

    let payload = UiTrackJson {
        name: &input.name,
        description: &description,
        tags: &input.tags,
        geotags: vec![format!("{:.5}, {:.5}", input.origin_lat, input.origin_lon)],
        country: &input.country,
        city: &input.city,
        length: format!("{:.0} m", input.length_m),
        width: format!("{:.1} m", input.width_m),
        pitboxes: pitboxes.to_string(),
        run,
        author,
        version: "1.0",
        url: "https://terracorsa.org/",
    };

    Ok(serde_json::to_string_pretty(&payload)?)
}

/// Generates `README_TRACK.txt` with track details; licence notices live in `ATTRIBUTION.txt`.
pub fn generate_readme_track(
    name: &str,
    slug: &str,
    origin_lat: f64,
    origin_lon: f64,
    flat_terrain_by_choice: bool,
) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "{name} ({slug})");
    let _ = writeln!(out, "Generated by TerraCorsa (AGPL-3.0-or-later)");
    let _ = writeln!(out, "Origin GPS: {origin_lat:.6}, {origin_lon:.6}\n");
    if flat_terrain_by_choice {
        out.push_str(
            "Terrain: FLAT ON PURPOSE. This area has no elevation data available, so the track\n\
             was generated without real relief because the user chose to. Do not read its\n\
             height as the real terrain.\n\n",
        );
    }
    out.push_str("Data sources and licences: see ATTRIBUTION.txt\n");
    out
}
