// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Looking inside, painting and comparing Assetto Corsa tracks somebody already exported.
//!
//! The rest of the pipeline knows the scene it is about to write and measures that model; this
//! module starts from the `.kn5` files on disk, ours or anybody else's, and answers the questions
//! a reviewer asks about a finished track: how many textures and of what format, which shaders,
//! how many triangles and draw calls, how sharp the ground is under the car, how many trees there
//! are and how big, what the road surface looks like across, and how two tracks of the same road
//! differ frame by frame.
//!
//! Everything runs on the CPU: a streaming walk of each `.kn5` for the structure
//! ([`scan`]), a second walk for the geometry a measurement needs ([`metrics`], [`paint`]), a
//! software painter for the frames ([`raster`]) and a planar fit of the two AI lines for the
//! comparison ([`align`]).

pub mod align;
pub mod budget;
pub mod compare;
pub mod info;
pub mod metrics;
pub mod paint;
pub mod raster;
pub mod render;
pub mod scan;

use std::path::{Path, PathBuf};

use terracorsa_ac_formats::read_ai_file;

/// One `.kn5` of a track folder and where `models.ini` puts it.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackModel {
    pub file: String,
    pub path: PathBuf,
    /// Transform of the model in the track's frame, from `POSITION` and `ROTATION`.
    pub matrix: [f32; 16],
    pub lod_in: f32,
    pub lod_out: f32,
}

/// A track folder: the `.kn5` files the track loads and its AI line.
#[derive(Debug, Clone)]
pub struct Track {
    /// Folder the track lives in, or the folder of the single file it was pointed at.
    pub dir: PathBuf,
    /// Name shown in the reports.
    pub name: String,
    pub models: Vec<TrackModel>,
    /// Points of `ai/fast_lane.ai`, empty when the track has none.
    pub ai: Vec<[f32; 3]>,
    /// Half-width the AI line declares on the left and on the right, when it says.
    pub ai_widths: Vec<(f32, f32)>,
}

impl Track {
    /// Paths of every `.kn5` the track loads, in `models.ini` order.
    pub fn kn5_paths(&self) -> Vec<PathBuf> {
        self.models.iter().map(|model| model.path.clone()).collect()
    }

    /// Length of the AI line in metres, 0 when there is none.
    pub fn ai_length_m(&self) -> f32 {
        route_length(&self.ai)
    }
}

/// Loads a track from a folder or from one `.kn5` file.
///
/// A folder is read through its `models.ini`, which is what the game loads and what says in which
/// frame each chunk sits; without one, every `.kn5` at the root is taken, sorted by name so two
/// runs of the tool see the same order.
pub fn load_track(path: &Path) -> Result<Track, String> {
    let path = without_verbatim_prefix(
        path.canonicalize()
            .map_err(|error| format!("{}: {error}", path.display()))?,
    );
    if path.is_file() {
        let dir = path
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| path.clone());
        let name = path
            .file_stem()
            .map(|stem| stem.to_string_lossy().into_owned())
            .unwrap_or_else(|| "track".to_string());
        let mut track = Track {
            dir: dir.clone(),
            name,
            models: vec![TrackModel {
                file: path
                    .file_name()
                    .map(|file| file.to_string_lossy().into_owned())
                    .unwrap_or_default(),
                path: path.clone(),
                matrix: terracorsa_ac_formats::IDENTITY,
                lod_in: 0.0,
                lod_out: 0.0,
            }],
            ai: Vec::new(),
            ai_widths: Vec::new(),
        };
        track.ai = read_ai_line(&dir);
        return Ok(track);
    }
    if !path.is_dir() {
        return Err(format!("{} is neither a folder nor a file", path.display()));
    }
    let name = path
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "track".to_string());
    let models = match read_models_ini(&path) {
        Some(models) if !models.is_empty() => models,
        _ => kn5_files(&path),
    };
    if models.is_empty() {
        return Err(format!("no .kn5 in {}", path.display()));
    }
    let ai = read_ai_line(&path);
    let ai_widths = read_ai_widths(&path);
    Ok(Track {
        dir: path,
        name,
        models,
        ai,
        ai_widths,
    })
}

/// The same path without the `\\?\` marker Windows puts in front of a canonical path.
///
/// It is a reading aid, not a change of the path: `\\?\D:\pistas\x` and `\\?\UNC\host\share\x` are
/// what the reports would print otherwise, and nobody writes a folder down like that. The marker is
/// only dropped when it names a drive or a share, and a path that would then pass the length the
/// plain form allows keeps it.
fn without_verbatim_prefix(path: PathBuf) -> PathBuf {
    #[cfg(windows)]
    {
        use std::path::{Component, Prefix};
        let mut rest = path.components();
        let Some(Component::Prefix(prefix)) = rest.next() else {
            return path;
        };
        let mut rebuilt = match prefix.kind() {
            Prefix::VerbatimDisk(drive) => PathBuf::from(format!("{}:\\", char::from(drive))),
            Prefix::VerbatimUNC(host, share) => PathBuf::from(format!(
                r"\\{}\{}",
                host.to_string_lossy(),
                share.to_string_lossy()
            )),
            _ => return path,
        };
        for component in rest {
            rebuilt.push(component.as_os_str());
        }
        // The plain form stops at 260 characters; past that the marker has to stay.
        if rebuilt.as_os_str().len() >= 260 {
            return path;
        }
        return rebuilt;
    }
    #[cfg(not(windows))]
    path
}

/// The `[MODEL_n]` blocks of `models.ini`, in file order.
fn read_models_ini(dir: &Path) -> Option<Vec<TrackModel>> {
    let text = std::fs::read_to_string(dir.join("models.ini")).ok()?;
    let mut models: Vec<TrackModel> = Vec::new();
    let mut current: Option<TrackModel> = None;
    for line in text.lines() {
        let line = line.split(';').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('[') {
            if let Some(model) = current.take() {
                models.push(model);
            }
            current = Some(TrackModel {
                file: String::new(),
                path: PathBuf::new(),
                matrix: terracorsa_ac_formats::IDENTITY,
                lod_in: 0.0,
                lod_out: 0.0,
            });
            continue;
        }
        let Some((key, value)) = line.split_once('=') else {
            continue;
        };
        let Some(model) = current.as_mut() else {
            continue;
        };
        let key = key.trim().to_ascii_uppercase();
        let value = value.trim();
        match key.as_str() {
            "FILE" => model.file = value.to_string(),
            "POSITION" => {
                if let Some(position) = parse_triple(value) {
                    model.matrix[12] = position[0];
                    model.matrix[13] = position[1];
                    model.matrix[14] = position[2];
                }
            }
            "ROTATION" => {
                if let Some(rotation) = parse_triple(value) {
                    model.matrix = multiply(&rotation_matrix(rotation), &model.matrix);
                }
            }
            "LOD_IN" => model.lod_in = value.parse().unwrap_or(0.0),
            "LOD_OUT" => model.lod_out = value.parse().unwrap_or(0.0),
            _ => {}
        }
    }
    if let Some(model) = current.take() {
        models.push(model);
    }
    models.retain(|model| !model.file.is_empty());
    for model in &mut models {
        model.path = dir.join(&model.file);
    }
    models.retain(|model| model.path.is_file());
    Some(models)
}

/// Every `.kn5` at the root of a folder without a `models.ini`, by name.
fn kn5_files(dir: &Path) -> Vec<TrackModel> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(dir)
        .map(|entries| {
            entries
                .flatten()
                .map(|entry| entry.path())
                .filter(|path| {
                    path.is_file()
                        && path
                            .extension()
                            .is_some_and(|extension| extension.eq_ignore_ascii_case("kn5"))
                })
                .collect()
        })
        .unwrap_or_default();
    paths.sort();
    paths
        .into_iter()
        .map(|path| TrackModel {
            file: path
                .file_name()
                .map(|file| file.to_string_lossy().into_owned())
                .unwrap_or_default(),
            path,
            matrix: terracorsa_ac_formats::IDENTITY,
            lod_in: 0.0,
            lod_out: 0.0,
        })
        .collect()
}

fn read_ai_line(dir: &Path) -> Vec<[f32; 3]> {
    let path = dir.join("ai").join("fast_lane.ai");
    match read_ai_file(&path) {
        Ok(spline) => spline
            .points
            .iter()
            .map(|point| [point.x, point.y, point.z])
            .collect(),
        Err(_) => Vec::new(),
    }
}

fn read_ai_widths(dir: &Path) -> Vec<(f32, f32)> {
    let path = dir.join("ai").join("fast_lane.ai");
    match read_ai_file(&path) {
        Ok(spline) if spline.extras.len() == spline.points.len() => spline
            .extras
            .iter()
            .map(|extra| (extra.side_left, extra.side_right))
            .collect(),
        _ => Vec::new(),
    }
}

fn parse_triple(text: &str) -> Option<[f32; 3]> {
    let mut values = text.split(',').map(|value| value.trim().parse::<f32>());
    let x = values.next()?.ok()?;
    let y = values.next()?.ok()?;
    let z = values.next()?.ok()?;
    Some([x, y, z])
}

/// Rotation of `models.ini`, in degrees around X, then Y, then Z, in the row-major convention of
/// the format.
fn rotation_matrix(degrees: [f32; 3]) -> [f32; 16] {
    let (x, y, z) = (
        (degrees[0] as f64).to_radians(),
        (degrees[1] as f64).to_radians(),
        (degrees[2] as f64).to_radians(),
    );
    let rotation_x = [
        1.0,
        0.0,
        0.0,
        0.0,
        0.0,
        x.cos() as f32,
        x.sin() as f32,
        0.0,
        0.0,
        -(x.sin() as f32),
        x.cos() as f32,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ];
    let rotation_y = [
        y.cos() as f32,
        0.0,
        -(y.sin() as f32),
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        y.sin() as f32,
        0.0,
        y.cos() as f32,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ];
    let rotation_z = [
        z.cos() as f32,
        z.sin() as f32,
        0.0,
        0.0,
        -(z.sin() as f32),
        z.cos() as f32,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ];
    terracorsa_ac_formats::multiply(&rotation_z, &terracorsa_ac_formats::multiply(&rotation_y, &rotation_x))
}

fn multiply(a: &[f32; 16], b: &[f32; 16]) -> [f32; 16] {
    terracorsa_ac_formats::multiply(a, b)
}

/// Length of a polyline in metres, the gap between the last and the first point included when the
/// line closes on itself.
pub fn route_length(points: &[[f32; 3]]) -> f32 {
    let mut length = 0.0_f32;
    for pair in points.windows(2) {
        length += distance(pair[0], pair[1]);
    }
    if points.len() > 2 {
        let gap = distance(points[points.len() - 1], points[0]);
        // A circuit is stored as a closed loop; a stage's ends are far apart.
        if gap < 50.0 {
            length += gap;
        }
    }
    length
}

/// Distance between two points.
pub fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// One camera of a check render.
#[derive(Debug, Clone, PartialEq)]
pub struct Station {
    pub name: String,
    /// Where the camera stands, in the frame of its own track.
    pub eye: [f32; 3],
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub fov_deg: f32,
}

/// Default vertical field of view of the check frames.
pub const DEFAULT_FOV_DEG: f32 = 60.0;

/// Height of the eye above the surface under it, in metres.
pub const EYE_HEIGHT_M: f32 = 1.1;

/// `n` cameras evenly spaced along `points`, at eye height, looking where the line goes.
pub fn stations_along_route(points: &[[f32; 3]], count: usize, prefix: &str) -> Vec<Station> {
    if points.is_empty() || count == 0 {
        return Vec::new();
    }
    let resampled = resample(points, 2.0);
    let mut stations = Vec::with_capacity(count);
    for index in 0..count {
        let fraction = (index as f32 + 0.5) / count as f32;
        let at = ((fraction * resampled.len() as f32) as usize).min(resampled.len() - 1);
        let point = resampled[at];
        let ahead = resampled[(at + 3).min(resampled.len() - 1)];
        let direction = [ahead[0] - point[0], 0.0, ahead[2] - point[2]];
        let length = (direction[0] * direction[0] + direction[2] * direction[2]).sqrt();
        let yaw = if length > 1e-4 {
            (direction[0] / length).atan2(-direction[2] / length).to_degrees()
        } else {
            0.0
        };
        stations.push(Station {
            name: format!("{prefix}-{index:02}"),
            eye: [point[0], point[1] + EYE_HEIGHT_M, point[2]],
            yaw_deg: yaw,
            pitch_deg: -2.0,
            fov_deg: DEFAULT_FOV_DEG,
        });
    }
    stations
}

/// Resamples a polyline to a `step_m` spacing in 2D.
pub fn resample(points: &[[f32; 3]], step_m: f32) -> Vec<[f32; 3]> {
    if points.len() < 2 || step_m <= 0.0 {
        return points.to_vec();
    }
    let step = step_m.max(0.1);
    let mut out = vec![points[0]];
    let mut next_at = step;
    let mut walked = 0.0_f32;
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let gap = distance_2d(a, b);
        if gap <= 1e-6 {
            continue;
        }
        while walked + gap >= next_at {
            let t = (next_at - walked) / gap;
            out.push([
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + (b[2] - a[2]) * t,
            ]);
            next_at += step;
        }
        walked += gap;
    }
    let last_point = points[points.len() - 1];
    if distance_2d(*out.last().unwrap_or(&last_point), last_point) > step * 0.25 {
        out.push(last_point);
    }
    out
}

fn distance_2d(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dz = a[2] - b[2];
    (dx * dx + dz * dz).sqrt()
}

#[cfg(all(test, windows))]
mod tests {
    use super::without_verbatim_prefix;
    use std::path::PathBuf;

    #[test]
    fn a_canonical_windows_path_loses_its_verbatim_marker() {
        let canonical = PathBuf::from(r"\\?\D:\pistas\tramo");
        assert_eq!(
            without_verbatim_prefix(canonical),
            PathBuf::from(r"D:\pistas\tramo")
        );
        let share = PathBuf::from(r"\\?\UNC\equipo\pistas\tramo");
        assert_eq!(
            without_verbatim_prefix(share),
            PathBuf::from(r"\\equipo\pistas\tramo")
        );
        // A path that never had the marker is left as it was.
        let plain = PathBuf::from(r"D:\pistas\tramo");
        assert_eq!(without_verbatim_prefix(plain.clone()), plain);
    }
}
