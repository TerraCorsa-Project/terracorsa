// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Software check renders of a generated scene from fixed cameras.
//!
//! Neither the agents nor the reviewer can open the 3D viewer, so a change to the geometry used to
//! be judged by numbers alone (the talud sticks out 0.3 m less) while what the driver sees went
//! unchecked. This module paints the same meshes, materials and textures the viewer receives
//! (the [`PreviewMesh`]/[`PreviewMaterial`] manifest plus the [`PreviewScene`] buffers) from a set
//! of cameras placed by latitude and longitude, and writes one PNG per camera. It runs on the
//! CPU only: no browser, no GPU, the same picture on every machine, so a before and an after can
//! be compared side by side.
//!
//! The shading is deliberately simple (diffuse texture, one sun, ambient light, distance haze and
//! alpha cut-out for foliage): it is there to show shapes, seams, gaps and misplaced objects, not
//! to look like the game.

use std::collections::HashMap;
use std::io::Cursor;
use std::path::{Path, PathBuf};

use rayon::prelude::*;
use terracorsa_core_geo::LocalProjection;

use crate::preview::{PreviewMaterial, PreviewMesh, PreviewScene};

/// One check camera: where it stands, how high above the ground and where it looks.
#[derive(Debug, Clone, PartialEq)]
pub struct RenderCamera {
    /// File-safe name; the PNG is written as `<name>.png`.
    pub name: String,
    pub lat: f64,
    pub lon: f64,
    /// Height of the eye above the ground under it, in metres.
    pub height_m: f64,
    /// Compass heading in degrees: 0 north, 90 east.
    pub heading_deg: f64,
    /// Pitch in degrees: negative looks down.
    pub pitch_deg: f64,
    /// Vertical field of view in degrees.
    pub fov_deg: f64,
}

impl RenderCamera {
    /// Parses `name:lat,lon,height,heading,pitch[,fov]`, the format of `--cam` and of each line
    /// of a cameras file.
    pub fn parse(text: &str) -> Result<Self, String> {
        let text = text.trim();
        let (name, rest) = text
            .split_once(':')
            .ok_or_else(|| format!("Camera '{text}': expected name:lat,lon,height,heading,pitch[,fov]"))?;
        let name = name.trim();
        if name.is_empty()
            || !name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
        {
            return Err(format!(
                "Camera name '{name}': use only letters, digits, '-' and '_'"
            ));
        }
        let values: Vec<f64> = rest
            .split(',')
            .map(|v| {
                v.trim()
                    .parse::<f64>()
                    .map_err(|e| format!("Camera '{name}': invalid number '{}': {e}", v.trim()))
            })
            .collect::<Result<_, _>>()?;
        if values.len() != 5 && values.len() != 6 {
            return Err(format!(
                "Camera '{name}': expected 5 or 6 numbers (lat,lon,height,heading,pitch[,fov]), got {}",
                values.len()
            ));
        }
        let camera = RenderCamera {
            name: name.to_string(),
            lat: values[0],
            lon: values[1],
            height_m: values[2],
            heading_deg: values[3],
            pitch_deg: values[4],
            fov_deg: values.get(5).copied().unwrap_or(60.0),
        };
        if !(-90.0..=90.0).contains(&camera.lat) || !(-180.0..=180.0).contains(&camera.lon) {
            return Err(format!("Camera '{name}': latitude or longitude out of range"));
        }
        if !(1.0..=170.0).contains(&camera.fov_deg) {
            return Err(format!("Camera '{name}': field of view must be 1-170 degrees"));
        }
        Ok(camera)
    }

    /// Parses a cameras file: one camera per line, `#` starts a comment, blank lines are skipped.
    pub fn parse_list(text: &str) -> Result<Vec<Self>, String> {
        text.lines()
            .map(|line| line.split('#').next().unwrap_or("").trim())
            .filter(|line| !line.is_empty())
            .map(Self::parse)
            .collect()
    }
}

/// Everything the painter needs from a preview, borrowed.
pub struct RenderInput<'a> {
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub meshes: &'a [PreviewMesh],
    pub materials: &'a [PreviewMaterial],
    pub scene: &'a PreviewScene,
}

/// What a camera saw, for the report.
#[derive(Debug, Clone)]
pub struct RenderedView {
    pub name: String,
    pub path: PathBuf,
    /// Height of the ground under the camera, when there was ground.
    pub ground_y: Option<f32>,
    pub triangles_drawn: usize,
    /// For each requested pixel, the mesh and material seen there; `None` is sky.
    pub picked: Vec<(usize, usize, Option<String>)>,
    /// Pixels where no mesh was drawn. In a view looking straight down on the ground every one
    /// of them is a hole in the ground (fault H1).
    pub sky_pixels: usize,
    /// The first few sky pixels, to look at them with `--pick`.
    pub sky_samples: Vec<(usize, usize)>,
}

#[derive(Clone)]
struct Texture {
    width: usize,
    height: usize,
    /// RGBA8.
    pixels: Vec<u8>,
    /// Mean luminance of the tile in `0..=1`, so a detail layer can be read as a relative grain
    /// instead of dragging the photo down to its own albedo.
    mean_luminance: f32,
    /// Halved copies, built on the first filtered read (detail layers only).
    mips: std::sync::OnceLock<Vec<Texture>>,
}

impl Texture {
    /// The chain of halves below this image, box filtered.
    fn chain(&self) -> Vec<Texture> {
        let mut chain: Vec<Texture> = Vec::new();
        loop {
            let from = chain.last().unwrap_or(self);
            if from.width < 2 || from.height < 2 {
                return chain;
            }
            let (width, height) = (from.width / 2, from.height / 2);
            let mut pixels = Vec::with_capacity(width * height * 4);
            for y in 0..height {
                for x in 0..width {
                    for k in 0..4 {
                        let at = |dx: usize, dy: usize| {
                            u16::from(from.pixels[((2 * y + dy) * from.width + 2 * x + dx) * 4 + k])
                        };
                        pixels.push(((at(0, 0) + at(1, 0) + at(0, 1) + at(1, 1) + 2) / 4) as u8);
                    }
                }
            }
            chain.push(Texture {
                width,
                height,
                pixels,
                mean_luminance: self.mean_luminance,
                mips: std::sync::OnceLock::new(),
            });
        }
    }

    /// Bilinear read at mip level `lod`: what the game's filtering shows of a texture whose texels
    /// are `2^lod` to the pixel.
    fn filtered(&self, u: f32, v: f32, lod: f32) -> [f32; 3] {
        let level = lod.round().max(0.0) as usize;
        let image = if level == 0 {
            self
        } else {
            let chain = self.mips.get_or_init(|| self.chain());
            chain.get(level.min(chain.len()).wrapping_sub(1)).unwrap_or(self)
        };
        let x = (u - u.floor()) * image.width as f32 - 0.5;
        let y = (v - v.floor()) * image.height as f32 - 0.5;
        let (tx, ty) = (x - x.floor(), y - y.floor());
        let wrap = |i: f32, n: usize| (i as i64).rem_euclid(n as i64) as usize;
        let (x0, y0) = (wrap(x.floor(), image.width), wrap(y.floor(), image.height));
        let (x1, y1) = ((x0 + 1) % image.width, (y0 + 1) % image.height);
        let mut out = [0.0_f32; 3];
        for (k, value) in out.iter_mut().enumerate() {
            let at = |x: usize, y: usize| f32::from(image.pixels[(y * image.width + x) * 4 + k]);
            let top = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * tx;
            let bottom = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * tx;
            *value = (top + (bottom - top) * ty) / 255.0;
        }
        out
    }

    fn sample(&self, u: f32, v: f32) -> [u8; 4] {
        let fu = u - u.floor();
        let fv = v - v.floor();
        let x = ((fu * self.width as f32) as usize).min(self.width - 1);
        let y = ((fv * self.height as f32) as usize).min(self.height - 1);
        let i = (y * self.width + x) * 4;
        [
            self.pixels[i],
            self.pixels[i + 1],
            self.pixels[i + 2],
            self.pixels[i + 3],
        ]
    }
}

fn decode_texture(bytes: &[u8]) -> Option<Texture> {
    if bytes.starts_with(&[0x89, b'P', b'N', b'G']) {
        let mut decoder = png::Decoder::new(Cursor::new(bytes));
        decoder.set_transformations(png::Transformations::normalize_to_color8());
        let mut reader = decoder.read_info().ok()?;
        let mut buf = vec![0; reader.output_buffer_size()?];
        let info = reader.next_frame(&mut buf).ok()?;
        let raw = &buf[..info.buffer_size()];
        let pixels: Vec<u8> = match info.color_type {
            png::ColorType::Rgba => raw.to_vec(),
            png::ColorType::Rgb => raw
                .as_chunks::<3>()
                .0
                .iter()
                .flat_map(|p| [p[0], p[1], p[2], 255])
                .collect(),
            png::ColorType::Grayscale => raw.iter().flat_map(|&g| [g, g, g, 255]).collect(),
            png::ColorType::GrayscaleAlpha => raw
                .as_chunks::<2>()
                .0
                .iter()
                .flat_map(|p| [p[0], p[0], p[0], p[1]])
                .collect(),
            png::ColorType::Indexed => return None,
        };
        return Some(Texture {
            width: info.width as usize,
            height: info.height as usize,
            mean_luminance: mean_luminance(&pixels),
            mips: std::sync::OnceLock::new(),
            pixels,
        });
    }
    if bytes.starts_with(&[0xFF, 0xD8]) {
        let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(bytes));
        let raw = decoder.decode().ok()?;
        let info = decoder.info()?;
        let pixels: Vec<u8> = match info.pixel_format {
            jpeg_decoder::PixelFormat::RGB24 => raw
                .as_chunks::<3>()
                .0
                .iter()
                .flat_map(|p| [p[0], p[1], p[2], 255])
                .collect(),
            jpeg_decoder::PixelFormat::L8 => raw.iter().flat_map(|&g| [g, g, g, 255]).collect(),
            _ => return None,
        };
        return Some(Texture {
            width: info.width as usize,
            height: info.height as usize,
            mean_luminance: mean_luminance(&pixels),
            mips: std::sync::OnceLock::new(),
            pixels,
        });
    }
    None
}

/// Mean luminance of an RGBA8 tile in `0..=1`.
fn mean_luminance(pixels: &[u8]) -> f32 {
    if pixels.is_empty() {
        return 0.5;
    }
    let mut sum = 0.0_f64;
    for pixel in pixels.as_chunks::<4>().0 {
        sum += 0.2126 * f64::from(pixel[0])
            + 0.7152 * f64::from(pixel[1])
            + 0.0722 * f64::from(pixel[2]);
    }
    let mean = (sum / (pixels.len() / 4) as f64 / 255.0) as f32;
    mean.clamp(0.02, 1.0)
}

/// A mesh unpacked from the binary buffer, with its bounds.
struct Mesh<'a> {
    name: &'a str,
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
    material: Option<&'a PreviewMaterial>,
    physical: bool,
    min: [f32; 3],
    max: [f32; 3],
    lod_in: f32,
    lod_out: f32,
}

fn read_f32s(buf: &[u8], offset: usize, count: usize) -> Option<Vec<f32>> {
    let end = offset.checked_add(count.checked_mul(4)?)?;
    let bytes = buf.get(offset..end)?;
    Some(
        bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b))
            .collect(),
    )
}

fn read_u32s(buf: &[u8], offset: usize, count: usize) -> Option<Vec<u32>> {
    let end = offset.checked_add(count.checked_mul(4)?)?;
    let bytes = buf.get(offset..end)?;
    Some(
        bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| u32::from_le_bytes(*b))
            .collect(),
    )
}

fn unpack_meshes<'a>(input: &RenderInput<'a>) -> Vec<Mesh<'a>> {
    let by_name: HashMap<&str, &PreviewMaterial> = input
        .materials
        .iter()
        .map(|m| (m.name.as_str(), m))
        .collect();
    let buf = &input.scene.buffers;
    input
        .meshes
        .iter()
        .filter_map(|m| {
            let pos = read_f32s(buf, m.position_byte_offset, m.vertex_count * 3)?;
            let nor = read_f32s(buf, m.normal_byte_offset, m.vertex_count * 3)?;
            let uv = read_f32s(buf, m.uv_byte_offset, m.vertex_count * 2)?;
            let indices = read_u32s(buf, m.index_byte_offset, m.index_count)?;
            let positions: Vec<[f32; 3]> = pos.as_chunks::<3>().0.to_vec();
            if positions.is_empty() {
                return None;
            }
            let mut min = [f32::MAX; 3];
            let mut max = [f32::MIN; 3];
            for p in &positions {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
            }
            Some(Mesh {
                name: m.name.as_str(),
                positions,
                normals: nor.as_chunks::<3>().0.to_vec(),
                uvs: uv.as_chunks::<2>().0.to_vec(),
                indices,
                material: by_name.get(m.material.as_str()).copied(),
                physical: m.name.chars().next().is_some_and(|c| c.is_ascii_digit()),
                min,
                max,
                lod_in: m.lod_in,
                lod_out: m.lod_out,
            })
        })
        .collect()
}

/// Height of the highest physical surface under `(x, z)`, the ground the car would stand on.
fn ground_height(meshes: &[Mesh<'_>], x: f32, z: f32) -> Option<f32> {
    let mut best: Option<f32> = None;
    for mesh in meshes.iter().filter(|m| m.physical) {
        if x < mesh.min[0] || x > mesh.max[0] || z < mesh.min[2] || z > mesh.max[2] {
            continue;
        }
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.positions[tri[0] as usize];
            let b = mesh.positions[tri[1] as usize];
            let c = mesh.positions[tri[2] as usize];
            let d = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if d.abs() < 1e-9 {
                continue;
            }
            let w0 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / d;
            let w1 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / d;
            let w2 = 1.0 - w0 - w1;
            if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                continue;
            }
            let y = w0 * a[1] + w1 * b[1] + w2 * c[1];
            best = Some(best.map_or(y, |b: f32| b.max(y)));
        }
    }
    best
}

const SKY_TOP: [f32; 3] = [0.36, 0.55, 0.85];
const SKY_HORIZON: [f32; 3] = [0.78, 0.85, 0.93];
/// Untextured fallback for a material without a diffuse texture.
const FALLBACK: [f32; 3] = [0.7, 0.7, 0.7];

struct View {
    eye: [f32; 3],
    right: [f32; 3],
    up: [f32; 3],
    forward: [f32; 3],
    focal: f32,
    width: usize,
    height: usize,
}

const NEAR: f32 = 0.2;
/// Distance the painter keeps drawing to (m). It is not the game's draw distance: the far ring of
/// the landscape reaches a dozen kilometres and cutting it here would hide the very thing a
/// horizon check looks at.
const FAR: f32 = 30_000.0;

/// How far the distance haze runs (m): the ground at the edge of the far ring keeps a fifth of
/// its own colour, so its shape can still be read.
const HAZE_SPAN_M: f32 = 16_000.0;

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Texture UV per metre of a triangle, from its two areas.
fn uv_density(positions: [[f32; 3]; 3], uvs: [[f32; 2]; 3]) -> f32 {
    let a = sub(positions[1], positions[0]);
    let b = sub(positions[2], positions[0]);
    let n = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    let world = dot(n, n).sqrt();
    let uv = ((uvs[1][0] - uvs[0][0]) * (uvs[2][1] - uvs[0][1])
        - (uvs[2][0] - uvs[0][0]) * (uvs[1][1] - uvs[0][1]))
        .abs();
    if world <= 1e-9 {
        return 0.0;
    }
    (uv / world).sqrt()
}

/// Tangent frame of a triangle: the world directions its texture `u` and `v` run in.
///
/// Built from the positions and the UVs of the three corners, then made perpendicular to `normal`
/// so a normal map sampled in that frame tilts the surface and not the camera.
fn tangent_frame(positions: [[f32; 3]; 3], uvs: [[f32; 2]; 3], normal: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let edge1 = sub(positions[1], positions[0]);
    let edge2 = sub(positions[2], positions[0]);
    let duv1 = [uvs[1][0] - uvs[0][0], uvs[1][1] - uvs[0][1]];
    let duv2 = [uvs[2][0] - uvs[0][0], uvs[2][1] - uvs[0][1]];
    let det = duv1[0] * duv2[1] - duv2[0] * duv1[1];
    let mut tangent = if det.abs() > 1e-12 {
        [
            (edge1[0] * duv2[1] - edge2[0] * duv1[1]) / det,
            (edge1[1] * duv2[1] - edge2[1] * duv1[1]) / det,
            (edge1[2] * duv2[1] - edge2[2] * duv1[1]) / det,
        ]
    } else {
        // A degenerate UV layout falls back to any direction across the surface.
        let axis = if normal[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 0.0, 1.0] };
        [
            normal[1] * axis[2] - normal[2] * axis[1],
            normal[2] * axis[0] - normal[0] * axis[2],
            normal[0] * axis[1] - normal[1] * axis[0],
        ]
    };
    // Gram-Schmidt against the normal, so the frame is orthonormal.
    let along = dot(tangent, normal);
    tangent = [tangent[0] - normal[0] * along, tangent[1] - normal[1] * along, tangent[2] - normal[2] * along];
    let tangent = normalize(tangent);
    let bitangent = [
        normal[1] * tangent[2] - normal[2] * tangent[1],
        normal[2] * tangent[0] - normal[0] * tangent[2],
        normal[0] * tangent[1] - normal[1] * tangent[0],
    ];
    (tangent, normalize(bitangent))
}

/// Interpolates three world vectors with barycentric weights `w`.
fn interpolate3(v: [[f32; 3]; 3], w: [f32; 3]) -> [f32; 3] {
    [
        v[0][0] * w[0] + v[1][0] * w[1] + v[2][0] * w[2],
        v[0][1] * w[0] + v[1][1] * w[1] + v[2][1] * w[2],
        v[0][2] * w[0] + v[1][2] * w[1] + v[2][2] * w[2],
    ]
}

/// A vector of unit length, or `[0, 1, 0]` when it has none.
fn normalize(v: [f32; 3]) -> [f32; 3] {
    let len = dot(v, v).sqrt();
    if len < 1e-9 {
        return [0.0, 1.0, 0.0];
    }
    [v[0] / len, v[1] / len, v[2] / len]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

impl View {
    /// Camera space: x right, y up, z forward (depth).
    fn to_camera(&self, p: [f32; 3]) -> [f32; 3] {
        let d = sub(p, self.eye);
        [dot(d, self.right), dot(d, self.up), dot(d, self.forward)]
    }

    fn project(&self, c: [f32; 3]) -> [f32; 2] {
        [
            self.width as f32 * 0.5 + self.focal * c[0] / c[2],
            self.height as f32 * 0.5 - self.focal * c[1] / c[2],
        ]
    }
}

/// A vertex after the camera transform, with what is interpolated across the triangle.
#[derive(Clone, Copy)]
struct ClipVertex {
    cam: [f32; 3],
    uv: [f32; 2],
    shade: f32,
}

fn lerp_vertex(a: ClipVertex, b: ClipVertex, t: f32) -> ClipVertex {
    ClipVertex {
        cam: [
            a.cam[0] + (b.cam[0] - a.cam[0]) * t,
            a.cam[1] + (b.cam[1] - a.cam[1]) * t,
            a.cam[2] + (b.cam[2] - a.cam[2]) * t,
        ],
        uv: [
            a.uv[0] + (b.uv[0] - a.uv[0]) * t,
            a.uv[1] + (b.uv[1] - a.uv[1]) * t,
        ],
        shade: a.shade + (b.shade - a.shade) * t,
    }
}

/// Clips a triangle against the near plane; returns 0, 1 or 2 triangles.
fn clip_near(tri: [ClipVertex; 3]) -> Vec<[ClipVertex; 3]> {
    let inside: Vec<bool> = tri.iter().map(|v| v.cam[2] >= NEAR).collect();
    let count = inside.iter().filter(|&&i| i).count();
    match count {
        3 => vec![tri],
        0 => Vec::new(),
        _ => {
            let mut poly: Vec<ClipVertex> = Vec::with_capacity(4);
            for i in 0..3 {
                let a = tri[i];
                let b = tri[(i + 1) % 3];
                let a_in = a.cam[2] >= NEAR;
                let b_in = b.cam[2] >= NEAR;
                if a_in {
                    poly.push(a);
                }
                if a_in != b_in {
                    let t = (NEAR - a.cam[2]) / (b.cam[2] - a.cam[2]);
                    poly.push(lerp_vertex(a, b, t));
                }
            }
            (1..poly.len().saturating_sub(1))
                .map(|i| [poly[0], poly[i], poly[i + 1]])
                .collect()
        }
    }
}

/// The four detail layers of a `ksMultilayer` terrain material, resolved to texture indices.
///
/// The game multiplies the photo by the detail layer its mask picks for each texel; the check
/// render does the same, so a near-road frame shows the grain the driver sees and not a flat
/// aerial photo.
#[derive(Clone, Copy)]
struct TerrainDetail {
    mask: usize,
    detail: [Option<usize>; 4],
    mult: [f32; 4],
}

/// Multiplies `rgb` by the colour of the detail layer the mask picks for this texel, relative to
/// the layer's own mean.
///
/// `uv_per_pixel` is how much of the tile UV one pixel covers: each layer is read from the mip
/// level that matches, so the grain fades into its mean with distance by itself, as in the game.
fn apply_terrain_detail(
    textures: &[Texture],
    detail: &TerrainDetail,
    rgb: [f32; 3],
    u: f32,
    v: f32,
    uv_per_pixel: f32,
) -> [f32; 3] {
    let mask = textures[detail.mask].sample(u, v);
    let mut grain = [0.0_f32; 3];
    let mut total = 0.0_f32;
    for (channel, weight) in mask.iter().enumerate() {
        let weight = f32::from(*weight) / 255.0;
        if weight <= 0.0 {
            continue;
        }
        let Some(index) = detail.detail[channel] else {
            continue;
        };
        total += weight;
        let layer = &textures[index];
        let mult = detail.mult[channel].max(1.0);
        let lod = (uv_per_pixel * mult * layer.width as f32).max(1.0).log2();
        let texel = layer.filtered(u * mult, v * mult, lod);
        for k in 0..3 {
            grain[k] += weight * texel[k] / layer.mean_luminance.max(0.05);
        }
    }
    if total <= 0.0 {
        return rgb;
    }
    std::array::from_fn(|k| (rgb[k] * (grain[k] / total).clamp(0.35, 1.6)).clamp(0.0, 1.0))
}

/// A screen-space triangle ready to fill, with its material.
struct ScreenTri {
    p: [[f32; 2]; 3],
    /// 1/z per vertex, for perspective-correct interpolation and depth.
    inv_z: [f32; 3],
    uv_over_z: [[f32; 2]; 3],
    /// World normals of the three corners, so a normal map can tilt the one the sun sees.
    normals: [[f32; 3]; 3],
    /// Lighting of the three corners without a normal map, interpolated per pixel.
    shade: [f32; 3],
    /// Tangent frame of the triangle: the directions `u` and `v` of its texture run in world space.
    tangent: [f32; 3],
    bitangent: [f32; 3],
    /// Light the material adds on its own, and how much of the sun it takes.
    ambient_shade: f32,
    diffuse_shade: f32,
    texture: Option<usize>,
    /// `txNormal` of the material, or the `txDetailNM` of a multi-layer one: sampled per pixel to
    /// tilt the shading normal.
    normal_texture: Option<usize>,
    /// How many times the normal repeats over the mesh UV: 1 for a `txNormal`, the detail
    /// multiplier for the normal of a multi-layer material.
    normal_mult: f32,
    alpha_cut: bool,
    alpha_blend: bool,
    uv_scale: f32,
    flat: [f32; 3],
    emissive: [f32; 3],
    /// Detail layers of a multilayer terrain material, `None` for every other surface.
    detail: Option<TerrainDetail>,
    /// Texture UV covered by one metre of the surface.
    uv_per_m: f32,
    /// Index of the mesh it came from, for picking.
    mesh: u32,
}

/// One painted view: the RGB8 picture, the triangles drawn and, per pixel, the index of the mesh
/// seen there plus one (0 is sky).
struct Painted {
    rgb: Vec<u8>,
    drawn: usize,
    ids: Vec<u32>,
}

fn sky_colour(row: usize, height: usize, view: &View) -> [f32; 3] {
    // How far above the horizon this row looks, from the camera pitch and the focal length.
    let dy = height as f32 * 0.5 - row as f32;
    let ray_up = dot(view.forward, [0.0, 1.0, 0.0]) + dy / view.focal * dot(view.up, [0.0, 1.0, 0.0]);
    let t = ray_up.clamp(0.0, 0.6) / 0.6;
    [
        SKY_HORIZON[0] + (SKY_TOP[0] - SKY_HORIZON[0]) * t,
        SKY_HORIZON[1] + (SKY_TOP[1] - SKY_HORIZON[1]) * t,
        SKY_HORIZON[2] + (SKY_TOP[2] - SKY_HORIZON[2]) * t,
    ]
}

/// Paints one view into an RGB8 buffer and returns it with the number of triangles drawn.
fn paint(
    meshes: &[Mesh<'_>],
    textures: &[Texture],
    texture_index: &HashMap<&str, usize>,
    view: &View,
) -> Painted {
    let sun = {
        let s = [0.35f32, 0.85, 0.40];
        let l = dot(s, s).sqrt();
        [s[0] / l, s[1] / l, s[2] / l]
    };

    // Transform, clip and project every visible triangle once.
    let tris: Vec<ScreenTri> = meshes
        .par_iter()
        .enumerate()
        .flat_map_iter(|(mesh_index, mesh)| {
            let mut out: Vec<ScreenTri> = Vec::new();
            // Cull the whole mesh when its box is behind the camera or outside its LOD range.
            let centre = [
                (mesh.min[0] + mesh.max[0]) * 0.5,
                (mesh.min[1] + mesh.max[1]) * 0.5,
                (mesh.min[2] + mesh.max[2]) * 0.5,
            ];
            let half = sub(mesh.max, centre);
            let radius = dot(half, half).sqrt();
            let to_centre = sub(centre, view.eye);
            let distance = dot(to_centre, to_centre).sqrt();
            if dot(to_centre, view.forward) < -radius || distance - radius > FAR {
                return out.into_iter();
            }
            if mesh.lod_out > 0.0 && (distance - radius > mesh.lod_out || distance + radius < mesh.lod_in) {
                return out.into_iter();
            }
            let material = mesh.material;
            let texture = material
                .and_then(|m| m.diffuse_texture.as_deref())
                .and_then(|name| texture_index.get(name).copied());
            let alpha_cut = material.is_some_and(|m| m.alpha_tested);
            let alpha_blend = material.is_some_and(|m| !m.alpha_tested && m.blend == "alpha_blend");
            let uv_scale = material.map_or(1.0, |m| if m.uv_scale > 0.0 { m.uv_scale } else { 1.0 });
            let detail = material
                .and_then(|m| m.mask_texture.as_deref())
                .and_then(|mask| texture_index.get(mask).copied())
                .map(|mask| {
                    let material = material.expect("a mask only comes from a material");
                    let mut layers: [Option<usize>; 4] = [None; 4];
                    for (channel, name) in material.detail_textures.iter().take(4).enumerate() {
                        layers[channel] = texture_index.get(name.as_str()).copied();
                    }
                    TerrainDetail {
                        mask,
                        detail: layers,
                        mult: material.detail_mults,
                    }
                });
            let ambient = material.map_or(0.45, |m| m.ambient.clamp(0.1, 1.0));
            let diffuse = material.map_or(0.6, |m| m.diffuse.clamp(0.0, 1.5));
            let emissive = material.map_or([0.0; 3], |m| m.emissive);
            // A multi-layer material has no `txNormal`: its relief is the detail normal, sampled
            // with its own multiplier over the mesh UV.
            let detail_normal = material
                .and_then(|m| m.detail_normal_texture.as_deref())
                .and_then(|name| texture_index.get(name).copied());
            let (normal_texture, normal_mult) = match detail_normal {
                Some(index) => (
                    Some(index),
                    material.map_or(1.0, |m| m.detail_normal_mult.max(1.0)),
                ),
                None => (
                    material
                        .and_then(|m| m.normal_texture.as_deref())
                        .and_then(|name| texture_index.get(name).copied()),
                    1.0,
                ),
            };
            // AC materials carry small ambient/diffuse factors tuned for its own lighting; here
            // they only nudge a fixed sky-plus-sun level.
            let ambient_shade = 0.55 + 0.15 * ambient;
            let diffuse_shade = 0.45 + 0.1 * diffuse;
            for tri in mesh.indices.as_chunks::<3>().0 {
                let idx = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
                if idx.iter().any(|&i| i >= mesh.positions.len()) {
                    continue;
                }
                let normals = idx.map(|i| mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]));
                let (tangent, bitangent) = tangent_frame(
                    idx.map(|i| mesh.positions[i]),
                    idx.map(|i| mesh.uvs.get(i).copied().unwrap_or([0.0, 0.0])),
                    normals[0],
                );
                let uv_per_m = uv_density(
                    idx.map(|i| mesh.positions[i]),
                    idx.map(|i| mesh.uvs.get(i).copied().unwrap_or([0.0, 0.0])),
                );
                let verts = idx.map(|i| {
                    let n = mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let lambert = dot(n, sun).abs();
                    ClipVertex {
                        cam: view.to_camera(mesh.positions[i]),
                        uv: mesh.uvs.get(i).copied().unwrap_or([0.0, 0.0]),
                        shade: (ambient_shade + diffuse_shade * lambert).min(1.4),
                    }
                });
                for clipped in clip_near(verts) {
                    if clipped.iter().all(|v| v.cam[2] > FAR) {
                        continue;
                    }
                    let p = clipped.map(|v| view.project(v.cam));
                    let min_x = p.iter().map(|q| q[0]).fold(f32::MAX, f32::min);
                    let max_x = p.iter().map(|q| q[0]).fold(f32::MIN, f32::max);
                    let min_y = p.iter().map(|q| q[1]).fold(f32::MAX, f32::min);
                    let max_y = p.iter().map(|q| q[1]).fold(f32::MIN, f32::max);
                    if max_x < 0.0
                        || max_y < 0.0
                        || min_x >= view.width as f32
                        || min_y >= view.height as f32
                    {
                        continue;
                    }
                    let inv_z = clipped.map(|v| 1.0 / v.cam[2]);
                    out.push(ScreenTri {
                        p,
                        inv_z,
                        uv_over_z: [
                            [clipped[0].uv[0] * inv_z[0], clipped[0].uv[1] * inv_z[0]],
                            [clipped[1].uv[0] * inv_z[1], clipped[1].uv[1] * inv_z[1]],
                            [clipped[2].uv[0] * inv_z[2], clipped[2].uv[1] * inv_z[2]],
                        ],
                        normals,
                        shade: clipped.map(|v| v.shade),
                        tangent,
                        bitangent,
                        ambient_shade,
                        diffuse_shade,
                        texture,
                        normal_texture,
                        normal_mult,
                        alpha_cut,
                        alpha_blend,
                        uv_scale,
                        flat: FALLBACK,
                        emissive,
                        detail,
                        uv_per_m,
                        mesh: mesh_index as u32,
                    });
                }
            }
            out.into_iter()
        })
        .collect();

    // Fill in horizontal bands so each band owns its rows of the colour and depth buffers.
    const BAND: usize = 32;
    let width = view.width;
    let height = view.height;
    let mut colour = vec![0u8; width * height * 3];
    let mut depth = vec![0f32; width * height];
    let mut ids = vec![0u32; width * height];
    colour
        .par_chunks_mut(width * 3 * BAND)
        .zip(depth.par_chunks_mut(width * BAND))
        .zip(ids.par_chunks_mut(width * BAND))
        .enumerate()
        .for_each(|(band, ((colour, depth), ids))| {
            let row0 = band * BAND;
            let rows = depth.len() / width;
            // Sky first.
            for r in 0..rows {
                let sky = sky_colour(row0 + r, height, view);
                for x in 0..width {
                    let i = (r * width + x) * 3;
                    colour[i] = (sky[0] * 255.0) as u8;
                    colour[i + 1] = (sky[1] * 255.0) as u8;
                    colour[i + 2] = (sky[2] * 255.0) as u8;
                }
            }
            // Opaque and alpha-tested geometry first so blended decals composite over real ground.
            for blend_pass in [false, true] {
                for tri in &tris {
                    if tri.alpha_blend != blend_pass {
                        continue;
                    }
                    // Rows of this band the triangle may cover, in whole rows. (Clamping the float
                    // bound to the band's last row dropped any triangle that started a fraction
                    // into that row: a one-pixel line of sky every BAND rows, mistaken for holes in
                    // the ground.)
                    let tri_min_y = tri.p.iter().map(|q| q[1]).fold(f32::MAX, f32::min);
                    let tri_max_y = tri.p.iter().map(|q| q[1]).fold(f32::MIN, f32::max);
                    if tri_max_y < row0 as f32 || tri_min_y >= (row0 + rows) as f32 {
                        continue;
                    }
                    let first_row = (tri_min_y.max(0.0).floor() as usize).max(row0);
                    let last_row = (tri_max_y.floor().max(0.0) as usize).min(row0 + rows - 1);
                    if first_row > last_row {
                        continue;
                    }
                    let min_x = tri.p.iter().map(|q| q[0]).fold(f32::MAX, f32::min).max(0.0);
                    let max_x = tri
                        .p
                        .iter()
                        .map(|q| q[0])
                        .fold(f32::MIN, f32::max)
                        .min(width as f32 - 1.0);
                    let [a, b, c] = tri.p;
                    let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                    if area.abs() < 1e-8 {
                        continue;
                    }
                    for y in first_row..=last_row {
                        let py = y as f32 + 0.5;
                        for x in (min_x.floor() as usize)..=(max_x.floor() as usize) {
                            let px = x as f32 + 0.5;
                            let w0 = ((b[0] - px) * (c[1] - py) - (b[1] - py) * (c[0] - px)) / area;
                            let w1 = ((c[0] - px) * (a[1] - py) - (c[1] - py) * (a[0] - px)) / area;
                            let w2 = 1.0 - w0 - w1;
                            // A small tolerance: with a strict test, rounding leaves pixels whose
                            // centre sits on an edge shared by two triangles outside both, and the
                            // sky shows through as one-pixel horizontal cracks. The overlap it
                            // creates is resolved by the depth test.
                            const EDGE_EPS: f32 = -1e-4;
                            if w0 < EDGE_EPS || w1 < EDGE_EPS || w2 < EDGE_EPS {
                                continue;
                            }
                            let iz = w0 * tri.inv_z[0] + w1 * tri.inv_z[1] + w2 * tri.inv_z[2];
                            let di = (y - row0) * width + x;
                            // Larger 1/z is nearer; the buffer starts at 0 (infinitely far).
                            if iz <= depth[di] {
                                continue;
                            }
                            let z = 1.0 / iz;
                            // The raw tile UV: the mask and the detail layers of a multilayer
                            // terrain are indexed by it, while the photo takes `uv_scale`.
                            let u_tile = (w0 * tri.uv_over_z[0][0]
                                + w1 * tri.uv_over_z[1][0]
                                + w2 * tri.uv_over_z[2][0])
                                * z;
                            let v_tile = (w0 * tri.uv_over_z[0][1]
                                + w1 * tri.uv_over_z[1][1]
                                + w2 * tri.uv_over_z[2][1])
                                * z;
                            let (rgb, alpha) = match tri.texture {
                                Some(t) => {
                                    let texel = textures[t]
                                        .sample(u_tile * tri.uv_scale, v_tile * tri.uv_scale);
                                    if tri.alpha_cut && texel[3] < 128 {
                                        continue;
                                    }
                                    if tri.alpha_blend && texel[3] == 0 {
                                        continue;
                                    }
                                    (
                                        [
                                            texel[0] as f32 / 255.0,
                                            texel[1] as f32 / 255.0,
                                            texel[2] as f32 / 255.0,
                                        ],
                                        if tri.alpha_blend {
                                            texel[3] as f32 / 255.0
                                        } else {
                                            1.0
                                        },
                                    )
                                }
                                None => (tri.flat, 1.0),
                            };
                            let uv_per_pixel = tri.uv_per_m * z / view.focal;
                            let rgb = match tri.detail {
                                Some(detail) => apply_terrain_detail(
                                    textures,
                                    &detail,
                                    rgb,
                                    u_tile,
                                    v_tile,
                                    uv_per_pixel,
                                ),
                                None => rgb,
                            };
                            if !tri.alpha_blend {
                                depth[di] = iz;
                            }
                            ids[di] = tri.mesh + 1;
                            // A material with a normal map tilts the surface under the sun with
                            // the texel of the map: that relief is what makes asphalt read as
                            // aggregate instead of as a flat grey sheet.
                            let shade = match tri.normal_texture {
                                Some(nt) => {
                                    let nu = u_tile * tri.normal_mult;
                                    let nv = v_tile * tri.normal_mult;
                                    // A tiled map is read at the mip that matches the pixel, so it
                                    // flattens with distance instead of shimmering.
                                    let tilt = if tri.normal_mult > 1.0 {
                                        let lod = (uv_per_pixel
                                            * tri.normal_mult
                                            * textures[nt].width as f32)
                                            .max(1.0)
                                            .log2();
                                        let texel = textures[nt].filtered(nu, nv, lod);
                                        [texel[0] * 2.0 - 1.0, texel[1] * 2.0 - 1.0]
                                    } else {
                                        let texel = textures[nt].sample(nu, nv);
                                        [
                                            f32::from(texel[0]) / 127.5 - 1.0,
                                            f32::from(texel[1]) / 127.5 - 1.0,
                                        ]
                                    };
                                    let normal = normalize(interpolate3(tri.normals, [w0, w1, w2]));
                                    let tilted = normalize([
                                        normal[0]
                                            + tri.tangent[0] * tilt[0]
                                            + tri.bitangent[0] * tilt[1],
                                        normal[1]
                                            + tri.tangent[1] * tilt[0]
                                            + tri.bitangent[1] * tilt[1],
                                        normal[2]
                                            + tri.tangent[2] * tilt[0]
                                            + tri.bitangent[2] * tilt[1],
                                    ]);
                                    (tri.ambient_shade + tri.diffuse_shade * dot(tilted, sun).abs())
                                        .min(1.4)
                                }
                                None => w0 * tri.shade[0] + w1 * tri.shade[1] + w2 * tri.shade[2],
                            };
                            let haze = ((z - 300.0) / HAZE_SPAN_M).clamp(0.0, 0.8);
                            let i = di * 3;
                            for k in 0..3 {
                                let lit = (rgb[k] * shade + tri.emissive[k]).min(1.0);
                                let out = lit + (SKY_HORIZON[k] - lit) * haze;
                                if alpha < 0.999 {
                                    let dst = colour[i + k] as f32 / 255.0;
                                    let blended = dst + (out - dst) * alpha;
                                    colour[i + k] = (blended.clamp(0.0, 1.0) * 255.0) as u8;
                                } else {
                                    colour[i + k] = (out.clamp(0.0, 1.0) * 255.0) as u8;
                                }
                            }
                        }
                    }
                }
            }
        });
    Painted {
        rgb: colour,
        drawn: tris.len(),
        ids,
    }
}

/// Which pixels of one camera saw no mesh at all (`true` is sky), row-major.
///
/// It is the same picture [`render_views`] writes; the mask is for a caller that has to prove the
/// ground has no holes (a check of the ring seams, the horizon under its edge) instead of looking
/// at colours, which cannot tell hazy ground from sky.
pub fn sky_mask(
    input: &RenderInput<'_>,
    camera: &RenderCamera,
    width: usize,
    height: usize,
) -> Result<Vec<bool>, String> {
    if width < 16 || height < 16 || width > 8192 || height > 8192 {
        return Err("Render size must be between 16 and 8192 pixels per side".to_string());
    }
    let projection = LocalProjection::new(input.origin_lat, input.origin_lon)
        .map_err(|e| format!("Invalid scene origin: {e}"))?;
    let meshes = unpack_meshes(input);
    let mut textures: Vec<Texture> = Vec::new();
    let mut texture_index: HashMap<&str, usize> = HashMap::new();
    for (name, bytes) in &input.scene.textures {
        if let Some(texture) = decode_texture(bytes) {
            texture_index.insert(name.as_str(), textures.len());
            textures.push(texture);
        }
    }
    let [x, z] = projection.project(camera.lat, camera.lon);
    let (x, z) = (x as f32, z as f32);
    let ground_y = ground_height(&meshes, x, z);
    let eye = [x, ground_y.unwrap_or(0.0) + camera.height_m as f32, z];
    let view = camera_view(eye, camera, width, height);
    let painted = paint(&meshes, &textures, &texture_index, &view);
    Ok(painted.ids.iter().map(|&id| id == 0).collect())
}

fn write_png(path: &Path, width: usize, height: usize, rgb: &[u8]) -> std::io::Result<()> {
    let file = std::fs::File::create(path)?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(std::io::Error::other)?;
    writer.write_image_data(rgb).map_err(std::io::Error::other)?;
    Ok(())
}

/// The view of a camera standing at `eye`: heading 0 looks north (-Z), 90 east (+X).
fn camera_view(eye: [f32; 3], camera: &RenderCamera, width: usize, height: usize) -> View {
    let h = camera.heading_deg.to_radians() as f32;
    let p = camera.pitch_deg.to_radians() as f32;
    let forward = [h.sin() * p.cos(), p.sin(), -h.cos() * p.cos()];
    let right = [h.cos(), 0.0, h.sin()];
    // up = right × forward, so that a level camera has up = +Y.
    let up = [
        right[1] * forward[2] - right[2] * forward[1],
        right[2] * forward[0] - right[0] * forward[2],
        right[0] * forward[1] - right[1] * forward[0],
    ];
    let focal = height as f32 * 0.5 / (camera.fov_deg.to_radians() as f32 * 0.5).tan();
    View {
        eye,
        right,
        up,
        forward,
        focal,
        width,
        height,
    }
}

/// Paints the planar surface map seen from above: a square of `size_m` metres centred on
/// `(lat, lon)`, `pixels` per side, north up. Carriageway dark grey, shoulder light grey, path
/// red, verge brown, deck blue, the rest pale. Returns how many pixels each class covered, in
/// that order.
pub fn render_plan(
    plan: &terracorsa_road_solver::surface::plan::SurfacePlan,
    origin_lat: f64,
    origin_lon: f64,
    centre: (f64, f64),
    size_m: f64,
    pixels: usize,
    path: &Path,
) -> Result<[usize; 7], String> {
    use terracorsa_road_solver::surface::plan::{shape_contains, Shape, SurfaceClass};
    if !(16..=8192).contains(&pixels) || size_m <= 0.0 {
        return Err("Plan size must be 16-8192 pixels and a positive number of metres".to_string());
    }
    let projection = LocalProjection::new(origin_lat, origin_lon)
        .map_err(|e| format!("Invalid scene origin: {e}"))?;
    let [cx, cz] = projection.project(centre.0, centre.1);
    let half = size_m * 0.5;
    let (min_x, min_z) = (cx - half, cz - half);
    let step = size_m / pixels as f64;

    // Only the shapes whose box touches the window, with their boxes.
    let classes = [
        (SurfaceClass::Carriageway, [60u8, 60, 64]),
        (SurfaceClass::Shoulder, [160, 160, 160]),
        (SurfaceClass::Path, [200, 70, 60]),
        (SurfaceClass::Verge, [150, 110, 70]),
        (SurfaceClass::Deck, [70, 110, 200]),
        (SurfaceClass::Sidewalk, [205, 200, 150]),
    ];
    let mut candidates: Vec<(usize, [f64; 4], &Shape)> = Vec::new();
    for (ci, (class, _)) in classes.iter().enumerate() {
        for shape in plan.shapes(*class) {
            let Some(outer) = shape.first() else { continue };
            let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
            for p in outer {
                b[0] = b[0].min(p[0]);
                b[1] = b[1].min(p[1]);
                b[2] = b[2].max(p[0]);
                b[3] = b[3].max(p[1]);
            }
            if b[2] >= min_x && b[0] <= min_x + size_m && b[3] >= min_z && b[1] <= min_z + size_m {
                candidates.push((ci, b, shape));
            }
        }
    }

    let rows: Vec<(Vec<u8>, [usize; 7])> = (0..pixels)
        .into_par_iter()
        .map(|row| {
            let mut line = Vec::with_capacity(pixels * 3);
            let mut counts = [0usize; 7];
            // Row 0 is the north edge: z grows to the south.
            let z = min_z + (row as f64 + 0.5) * step;
            for col in 0..pixels {
                let x = min_x + (col as f64 + 0.5) * step;
                let hit = candidates
                    .iter()
                    .filter(|(_, b, _)| x >= b[0] && x <= b[2] && z >= b[1] && z <= b[3])
                    .filter(|(_, _, shape)| shape_contains(shape, [x, z]))
                    .map(|(ci, _, _)| *ci)
                    .min();
                let rgb = match hit {
                    Some(ci) => {
                        counts[ci] += 1;
                        classes[ci].1
                    }
                    None => {
                        counts[6] += 1;
                        [232, 226, 210]
                    }
                };
                line.extend_from_slice(&rgb);
            }
            (line, counts)
        })
        .collect();
    let mut rgb = Vec::with_capacity(pixels * pixels * 3);
    let mut counts = [0usize; 7];
    for (line, c) in rows {
        rgb.extend_from_slice(&line);
        for k in 0..7 {
            counts[k] += c[k];
        }
    }
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("Cannot create {}: {e}", dir.display()))?;
    }
    write_png(path, pixels, pixels, &rgb).map_err(|e| format!("Cannot write {}: {e}", path.display()))?;
    Ok(counts)
}

/// The ground mesh of the surface core as preview meshes, so the same cameras can photograph it:
/// one mesh per surface, each a flat colour, all sharing the smooth normals of the whole mesh
/// (a step or a crack between surfaces shows up as a dark seam).
pub fn core_preview(
    mesh: &terracorsa_road_solver::surface::mesh::PlanMesh,
    heights: &[f64],
    deck_heights: Option<&[f64]>,
) -> (Vec<PreviewMesh>, Vec<PreviewMaterial>, PreviewScene) {
    use terracorsa_road_solver::surface::plan::SurfaceClass;
    let lift = |heights: &[f64]| -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
        let positions: Vec<[f32; 3]> = mesh
            .vertices
            .iter()
            .zip(heights)
            .map(|(p, h)| [p[0] as f32, *h as f32, p[1] as f32])
            .collect();
        let mut normals = vec![[0.0f32; 3]; positions.len()];
        for tri in &mesh.triangles {
            let [a, b, c] = tri.map(|i| positions[i as usize]);
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let mut n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            if n[1] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            for &i in tri {
                for k in 0..3 {
                    normals[i as usize][k] += n[k];
                }
            }
        }
        for n in &mut normals {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
            *n = [n[0] / len, n[1] / len, n[2] / len];
        }
        (positions, normals)
    };
    let ground_set = lift(heights);
    let deck_set = deck_heights.map(lift);

    // (class, mesh name, colour, drawn at deck height). The deck's triangles are drawn twice:
    // the ground under the bridge, and the deck itself on top.
    let classes: [(Option<SurfaceClass>, &str, [u8; 3], bool); 9] = [
        (Some(SurfaceClass::Sidewalk), "1PAVEMENT_core_sidewalk", [205, 200, 150], false),
        (Some(SurfaceClass::Paving), "1ROAD_core_paving", [168, 158, 132], false),
        (Some(SurfaceClass::Carriageway), "1ROAD_core", [70, 70, 74], false),
        (Some(SurfaceClass::Shoulder), "1ROAD_core_shoulder", [150, 150, 150], false),
        (Some(SurfaceClass::Path), "1SAND_core_path", [190, 80, 70], false),
        (Some(SurfaceClass::Verge), "1GRASS_core_verge", [135, 110, 70], false),
        (None, "1GRASS_core_ground", [115, 140, 80], false),
        (Some(SurfaceClass::Deck), "1GRASS_core_under_deck", [100, 125, 70], false),
        (Some(SurfaceClass::Deck), "1ROAD_core_deck", [95, 95, 100], true),
    ];
    let mut buffers: Vec<u8> = Vec::new();
    let mut meshes = Vec::new();
    let mut materials = Vec::new();
    let mut textures = Vec::new();
    for (class, name, rgb, on_deck) in classes {
        let (positions, normals) = match (on_deck, &deck_set) {
            (false, _) => (&ground_set.0, &ground_set.1),
            (true, Some(set)) => (&set.0, &set.1),
            (true, None) => continue,
        };
        let tris: Vec<[u32; 3]> = mesh
            .triangles
            .iter()
            .zip(&mesh.classes)
            .filter(|(_, c)| **c == class)
            .map(|(t, _)| *t)
            .collect();
        if tris.is_empty() {
            continue;
        }
        // Only the vertices this surface uses.
        let mut remap: HashMap<u32, u32> = HashMap::new();
        let mut used: Vec<u32> = Vec::new();
        let indices: Vec<u32> = tris
            .iter()
            .flatten()
            .map(|&v| {
                *remap.entry(v).or_insert_with(|| {
                    used.push(v);
                    (used.len() - 1) as u32
                })
            })
            .collect();
        let pos_off = buffers.len();
        for &v in &used {
            for x in positions[v as usize] {
                buffers.extend_from_slice(&x.to_le_bytes());
            }
        }
        let nor_off = buffers.len();
        for &v in &used {
            for x in normals[v as usize] {
                buffers.extend_from_slice(&x.to_le_bytes());
            }
        }
        let uv_off = buffers.len();
        for &v in &used {
            let p = positions[v as usize];
            for x in [p[0] * 0.25, p[2] * 0.25] {
                buffers.extend_from_slice(&x.to_le_bytes());
            }
        }
        let idx_off = buffers.len();
        for i in &indices {
            buffers.extend_from_slice(&i.to_le_bytes());
        }
        let material = format!("mat_{name}");
        let texture = format!("{name}.png");
        let mut png_bytes = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut png_bytes, 2, 2);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            if let Ok(mut writer) = encoder.write_header() {
                let _ = writer.write_image_data(&rgb.repeat(4));
            }
        }
        textures.push((texture.clone(), png_bytes));
        materials.push(PreviewMaterial {
            name: material.clone(),
            shader: "ksPerPixel".to_string(),
            alpha_tested: false,
            blend: "opaque".to_string(),
            diffuse_texture: Some(texture),
            normal_texture: None,
            ambient: 0.4,
            diffuse: 0.6,
            specular: 0.0,
            specular_exp: 1.0,
            emissive: [0.0; 3],
            uv_scale: 1.0,
            mask_texture: None,
            detail_textures: Vec::new(),
            detail_mults: [1.0; 4],
            detail_normal_texture: None,
            detail_normal_mult: 1.0,
        });
        meshes.push(PreviewMesh {
            name: name.to_string(),
            chunk: "core.kn5".to_string(),
            material,
            vertex_count: used.len(),
            index_count: indices.len(),
            position_byte_offset: pos_off,
            normal_byte_offset: nor_off,
            uv_byte_offset: uv_off,
            index_byte_offset: idx_off,
            lod_in: 0.0,
            lod_out: 0.0,
        });
    }
    (meshes, materials, PreviewScene { buffers, textures })
}

/// Cameras along the route around `(lat, lon)`: from `span_m / 2` before the nearest route point
/// to `span_m / 2` after it, one every `step_m`, at eye height and looking along the road.
/// They show how a street changes (width, how tight a bend is, how steep) without placing each
/// camera by hand. Named `ruta-00`, `ruta-01`, ... in driving order.
pub fn route_cameras(
    road_points: &[[f32; 3]],
    origin_lat: f64,
    origin_lon: f64,
    near: (f64, f64),
    span_m: f64,
    step_m: f64,
) -> Result<Vec<RenderCamera>, String> {
    if road_points.len() < 2 || step_m <= 0.0 || span_m <= 0.0 {
        return Err("Route cameras need a route and a positive span and step".to_string());
    }
    let projection = LocalProjection::new(origin_lat, origin_lon)
        .map_err(|e| format!("Invalid scene origin: {e}"))?;
    let [nx, nz] = projection.project(near.0, near.1);
    // Distance along the route of every point.
    let mut along = vec![0.0f64; road_points.len()];
    for i in 1..road_points.len() {
        let (a, b) = (road_points[i - 1], road_points[i]);
        along[i] = along[i - 1] + f64::from((b[0] - a[0]).hypot(b[2] - a[2]));
    }
    let nearest = (0..road_points.len())
        .min_by(|&i, &j| {
            let d = |k: usize| (f64::from(road_points[k][0]) - nx).hypot(f64::from(road_points[k][2]) - nz);
            d(i).total_cmp(&d(j))
        })
        .unwrap_or(0);
    let start = (along[nearest] - span_m * 0.5).max(0.0);
    let end = (along[nearest] + span_m * 0.5).min(along[along.len() - 1]);
    let mut cameras = Vec::new();
    let mut s = start;
    let mut k = 1;
    while s <= end {
        while k + 1 < along.len() && along[k] < s {
            k += 1;
        }
        let (a, b) = (road_points[k - 1], road_points[k]);
        let seg = (along[k] - along[k - 1]).max(1e-6);
        let t = ((s - along[k - 1]) / seg).clamp(0.0, 1.0);
        let x = f64::from(a[0]) + f64::from(b[0] - a[0]) * t;
        let z = f64::from(a[2]) + f64::from(b[2] - a[2]) * t;
        // Look along the road: heading 0 is north (-z), 90 east (+x).
        let heading = f64::from(b[0] - a[0]).atan2(-f64::from(b[2] - a[2])).to_degrees().rem_euclid(360.0);
        let (lat, lon) = projection.unproject(x, z);
        cameras.push(RenderCamera {
            name: format!("ruta-{:02}", cameras.len()),
            lat,
            lon,
            height_m: 1.7,
            heading_deg: heading,
            pitch_deg: -3.0,
            fov_deg: 70.0,
        });
        s += step_m;
    }
    Ok(cameras)
}

/// The square of `size_m` metres centred on `(lat, lon)`, in the scene's plan coordinates:
/// `[min_x, min_z, max_x, max_z]`.
pub fn plan_window(
    origin_lat: f64,
    origin_lon: f64,
    centre: (f64, f64),
    size_m: f64,
) -> Result<[f64; 4], String> {
    let projection = LocalProjection::new(origin_lat, origin_lon)
        .map_err(|e| format!("Invalid scene origin: {e}"))?;
    let [cx, cz] = projection.project(centre.0, centre.1);
    let half = size_m * 0.5;
    Ok([cx - half, cz - half, cx + half, cz + half])
}

/// Paints the ground mesh of a plan window seen from above, north up: each triangle filled with
/// the colour of its surface (as in [`render_plan`]) and its edges drawn in black, so the size
/// and shape of the triangles can be judged.
pub fn render_plan_mesh(
    mesh: &terracorsa_road_solver::surface::mesh::PlanMesh,
    window: [f64; 4],
    pixels: usize,
    path: &Path,
) -> Result<(), String> {
    use terracorsa_road_solver::surface::plan::SurfaceClass;
    if !(16..=8192).contains(&pixels) {
        return Err("Plan size must be 16-8192 pixels".to_string());
    }
    let [min_x, min_z, max_x, _] = window;
    let scale = pixels as f64 / (max_x - min_x);
    let to_px = |p: [f64; 2]| [(p[0] - min_x) * scale, (p[1] - min_z) * scale];
    let colour = |class: Option<SurfaceClass>| match class {
        Some(SurfaceClass::Paving) => [150u8, 140, 120],
        Some(SurfaceClass::Carriageway) => [60u8, 60, 64],
        Some(SurfaceClass::Shoulder) => [160, 160, 160],
        Some(SurfaceClass::Path) => [200, 70, 60],
        Some(SurfaceClass::Verge) => [150, 110, 70],
        Some(SurfaceClass::Deck) => [70, 110, 200],
        Some(SurfaceClass::Sidewalk) => [205, 200, 150],
        None => [232, 226, 210],
    };
    let mut rgb = vec![255u8; pixels * pixels * 3];
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let [a, b, c] = tri.map(|i| to_px(mesh.vertices[i as usize]));
        let fill = colour(mesh.classes[t]);
        let lo_x = a[0].min(b[0]).min(c[0]).floor().max(0.0) as usize;
        let hi_x = (a[0].max(b[0]).max(c[0]).ceil() as usize).min(pixels);
        let lo_y = a[1].min(b[1]).min(c[1]).floor().max(0.0) as usize;
        let hi_y = (a[1].max(b[1]).max(c[1]).ceil() as usize).min(pixels);
        let edge = |p: [f64; 2], q: [f64; 2], x: f64, y: f64| (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
        let area = edge(a, b, c[0], c[1]);
        if area == 0.0 {
            continue;
        }
        for y in lo_y..hi_y {
            for x in lo_x..hi_x {
                let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
                let w = [edge(b, c, px, py), edge(c, a, px, py), edge(a, b, px, py)];
                if w.iter().all(|v| v * area >= 0.0) {
                    let i = (y * pixels + x) * 3;
                    rgb[i..i + 3].copy_from_slice(&fill);
                }
            }
        }
    }
    // Edges, one pixel wide.
    for tri in &mesh.triangles {
        let pts = tri.map(|i| to_px(mesh.vertices[i as usize]));
        for k in 0..3 {
            let (p, q) = (pts[k], pts[(k + 1) % 3]);
            let steps = ((q[0] - p[0]).abs().max((q[1] - p[1]).abs()).ceil() as usize).max(1);
            for s in 0..=steps {
                let f = s as f64 / steps as f64;
                let (x, y) = (p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f);
                if x >= 0.0 && y >= 0.0 && (x as usize) < pixels && (y as usize) < pixels {
                    let i = (y as usize * pixels + x as usize) * 3;
                    rgb[i..i + 3].copy_from_slice(&[20, 20, 20]);
                }
            }
        }
    }
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("Cannot create {}: {e}", dir.display()))?;
    }
    write_png(path, pixels, pixels, &rgb).map_err(|e| format!("Cannot write {}: {e}", path.display()))
}

/// Renders every camera to `<out_dir>/<name>.png`.
///
/// `picks` are pixels `(x, y)`; for each one the view reports the name of the mesh seen there,
/// to find out what an odd line or patch in a picture is.
pub fn render_views(
    input: &RenderInput<'_>,
    cameras: &[RenderCamera],
    width: usize,
    height: usize,
    out_dir: &Path,
    picks: &[(usize, usize)],
) -> Result<Vec<RenderedView>, String> {
    if width < 16 || height < 16 || width > 8192 || height > 8192 {
        return Err("Render size must be between 16 and 8192 pixels per side".to_string());
    }
    std::fs::create_dir_all(out_dir)
        .map_err(|e| format!("Cannot create {}: {e}", out_dir.display()))?;
    let projection = LocalProjection::new(input.origin_lat, input.origin_lon)
        .map_err(|e| format!("Invalid scene origin: {e}"))?;
    let meshes = unpack_meshes(input);

    let mut textures: Vec<Texture> = Vec::new();
    let mut texture_index: HashMap<&str, usize> = HashMap::new();
    for (name, bytes) in &input.scene.textures {
        if let Some(texture) = decode_texture(bytes) {
            texture_index.insert(name.as_str(), textures.len());
            textures.push(texture);
        }
    }

    let mut views = Vec::with_capacity(cameras.len());
    for camera in cameras {
        let [x, z] = projection.project(camera.lat, camera.lon);
        let (x, z) = (x as f32, z as f32);
        let ground_y = ground_height(&meshes, x, z);
        let eye = [x, ground_y.unwrap_or(0.0) + camera.height_m as f32, z];
        let view = camera_view(eye, camera, width, height);
        let painted = paint(&meshes, &textures, &texture_index, &view);
        let path = out_dir.join(format!("{}.png", camera.name));
        write_png(&path, width, height, &painted.rgb)
            .map_err(|e| format!("Cannot write {}: {e}", path.display()))?;
        let picked = picks
            .iter()
            .filter(|(x, y)| *x < width && *y < height)
            .map(|&(x, y)| {
                let id = painted.ids[y * width + x];
                let mesh = (id > 0).then(|| {
                    let mesh = &meshes[id as usize - 1];
                    let material = mesh.material.map_or("?", |m| m.name.as_str());
                    format!("{} ({material})", mesh.name)
                });
                (x, y, mesh)
            })
            .collect();
        let sky: Vec<usize> = painted
            .ids
            .iter()
            .enumerate()
            .filter(|(_, id)| **id == 0)
            .map(|(i, _)| i)
            .collect();
        views.push(RenderedView {
            name: camera.name.clone(),
            path,
            ground_y,
            triangles_drawn: painted.drawn,
            picked,
            sky_pixels: sky.len(),
            sky_samples: sky.iter().take(5).map(|i| (i % width, i / width)).collect(),
        });
    }
    Ok(views)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_camera_line_parses_with_and_without_field_of_view() {
        let cam = RenderCamera::parse("puente:40.18760,-5.54120,1.7,270,-5").unwrap();
        assert_eq!(cam.name, "puente");
        assert_eq!(cam.fov_deg, 60.0);
        let cam = RenderCamera::parse("alto:40.15,-5.55,120,90,-35,45").unwrap();
        assert_eq!(cam.height_m, 120.0);
        assert_eq!(cam.fov_deg, 45.0);
    }

    #[test]
    fn bad_camera_lines_are_refused_with_a_reason() {
        assert!(RenderCamera::parse("sin-dos-puntos 1,2,3,4,5").is_err());
        assert!(RenderCamera::parse("../fuera:1,2,3,4,5").is_err());
        assert!(RenderCamera::parse("pocos:1,2,3").is_err());
        assert!(RenderCamera::parse("lat:95,2,3,4,5").is_err());
        assert!(RenderCamera::parse("fov:40,-1,2,3,4,0").is_err());
    }

    /// A level camera looking north has +Y up, +X to its right and looks down -Z; turning to
    /// heading 90 looks east. Catches an upside-down picture.
    #[test]
    fn a_level_camera_is_upright_and_headings_follow_the_compass() {
        let cam = RenderCamera::parse("n:40,-2,1.7,0,0").unwrap();
        let view = camera_view([0.0; 3], &cam, 100, 100);
        assert!((view.up[1] - 1.0).abs() < 1e-6, "up {:?}", view.up);
        assert!((view.forward[2] + 1.0).abs() < 1e-6, "forward {:?}", view.forward);
        assert!((view.right[0] - 1.0).abs() < 1e-6, "right {:?}", view.right);
        // A point 10 m north and 2 m up projects above the centre of the picture.
        let p = view.project(view.to_camera([0.0, 2.0, -10.0]));
        assert!(p[1] < 50.0, "a point above the eye must be in the upper half, got {p:?}");
        let east = camera_view([0.0; 3], &RenderCamera::parse("e:40,-2,1.7,90,0").unwrap(), 100, 100);
        assert!((east.forward[0] - 1.0).abs() < 1e-6, "forward {:?}", east.forward);
    }

    #[test]
    fn a_cameras_file_skips_comments_and_blank_lines() {
        let list = RenderCamera::parse_list(
            "# banco de zonas\n\npuente:40.18760,-5.54120,1.7,270,-5 # a ras\nalto:40.15,-5.55,120,90,-35\n",
        )
        .unwrap();
        assert_eq!(list.len(), 2);
        assert_eq!(list[1].name, "alto");
    }

    /// A grid of quads, each split into two triangles, seen from above at an odd angle: no pixel
    /// inside the grid may show the sky through a crack between neighbours.
    #[test]
    fn neighbouring_triangles_leave_no_cracks() {
        // Large triangles, and small ones of a few pixels: many of those start a fraction of a
        // row into the last row of a band, which once left a line of sky every band.
        for (n, cell) in [(40usize, 7.3f32), (160, 1.825)] {
            grid_has_no_cracks(n, cell);
        }
    }

    fn grid_has_no_cracks(n: usize, cell: f32) {
        let mut positions: Vec<[f32; 3]> = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                // A slight wave so the triangles are not all coplanar.
                let x = i as f32 * cell - 146.0;
                let z = j as f32 * cell - 146.0;
                positions.push([x, (x * 0.05).sin() * 2.0 + (z * 0.07).cos() * 1.5, z]);
            }
        }
        let mut indices: Vec<u32> = Vec::new();
        for j in 0..n {
            for i in 0..n {
                let a = (j * (n + 1) + i) as u32;
                let b = a + 1;
                let c = a + (n + 1) as u32;
                let d = c + 1;
                indices.extend_from_slice(&[a, c, b, b, c, d]);
            }
        }
        let count = positions.len();
        let mesh = Mesh {
            name: "1GRASS_grid",
            positions,
            normals: vec![[0.0, 1.0, 0.0]; count],
            uvs: vec![[0.0, 0.0]; count],
            indices,
            material: None,
            physical: true,
            min: [-146.0, -4.0, -146.0],
            max: [146.0, 4.0, 146.0],
            lod_in: 0.0,
            lod_out: 0.0,
        };
        let cam = RenderCamera::parse("arriba:40,-2,80,23,-80,40").unwrap();
        let view = camera_view([0.0, 80.0, 0.0], &cam, 400, 300);
        let painted = paint(std::slice::from_ref(&mesh), &[], &HashMap::new(), &view);
        assert!(painted.ids.iter().all(|&id| id == 1), "every pixel should pick the grid");
        let rgb = painted.rgb;
        // The whole picture is inside the grid: every pixel must be the grey fallback.
        let cracks = rgb
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|p| p[2] > p[0] + 20)
            .count();
        assert_eq!(cracks, 0, "{cracks} sky pixels showed through the grid");
    }

    /// A flat red quad straight ahead of a camera fills the middle of the picture, and the sky
    /// stays above it.
    /// A 16 x 16 RGBA PNG of one colour, for a test material.
    fn solid_png(rgba: [u8; 4]) -> Vec<u8> {
        let mut bytes = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut bytes, 16, 16);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            writer
                .write_image_data(&rgba.repeat(16 * 16))
                .expect("png data");
        }
        bytes
    }

    /// A 16 x 16 RGBA PNG of a normal map: `tilt` is the red channel of the left half and the
    /// green one of the top half, so every texel of the map points somewhere else.
    fn bumpy_normal_png(tilt: u8) -> Vec<u8> {
        let mut pixels = Vec::with_capacity(16 * 16 * 4);
        for y in 0..16 {
            for x in 0..16 {
                let r = if x % 2 == 0 { 128 + tilt / 2 } else { 128 - tilt / 2 };
                let g = if y % 2 == 0 { 128 + tilt / 2 } else { 128 - tilt / 2 };
                pixels.extend_from_slice(&[r, g, 255, 255]);
            }
        }
        let mut bytes = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut bytes, 16, 16);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            writer.write_image_data(&pixels).expect("png data");
        }
        bytes
    }

    /// Paints a flat quad seen from above, with the given normal map bound to its material.
    fn paint_a_quad(normal: Option<Vec<u8>>) -> Painted {
        let positions: [[f32; 3]; 4] = [
            [-50.0, 0.0, -100.0],
            [50.0, 0.0, -100.0],
            [50.0, 0.0, -10.0],
            [-50.0, 0.0, -10.0],
        ];
        let uvs: [[f32; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let mut buffers: Vec<u8> = Vec::new();
        let pos_off = buffers.len();
        for p in positions {
            for v in p {
                buffers.extend_from_slice(&v.to_le_bytes());
            }
        }
        let nor_off = buffers.len();
        for _ in 0..4 {
            for v in [0.0f32, 1.0, 0.0] {
                buffers.extend_from_slice(&v.to_le_bytes());
            }
        }
        let uv_off = buffers.len();
        for uv in uvs {
            for v in uv {
                buffers.extend_from_slice(&v.to_le_bytes());
            }
        }
        let idx_off = buffers.len();
        for i in [0u32, 1, 2, 0, 2, 3] {
            buffers.extend_from_slice(&i.to_le_bytes());
        }
        let mut textures = vec![("surface.png".to_string(), solid_png([128, 128, 128, 255]))];
        if let Some(bytes) = normal {
            textures.push(("surface_normal.png".to_string(), bytes));
        }
        let material = PreviewMaterial {
            name: "mat_test".to_string(),
            shader: "ksPerPixelNM".to_string(),
            alpha_tested: false,
            blend: "opaque".to_string(),
            diffuse_texture: Some("surface.png".to_string()),
            normal_texture: if textures.len() > 1 {
                Some("surface_normal.png".to_string())
            } else {
                None
            },
            ambient: 0.25,
            diffuse: 0.25,
            specular: 0.0,
            specular_exp: 1.0,
            emissive: [0.0; 3],
            uv_scale: 1.0,
            mask_texture: None,
            detail_textures: Vec::new(),
            detail_mults: [1.0; 4],
            detail_normal_texture: None,
            detail_normal_mult: 1.0,
        };
        let mesh = PreviewMesh {
            name: "1ROAD_test".to_string(),
            chunk: "test.kn5".to_string(),
            material: "mat_test".to_string(),
            vertex_count: 4,
            index_count: 6,
            position_byte_offset: pos_off,
            normal_byte_offset: nor_off,
            uv_byte_offset: uv_off,
            index_byte_offset: idx_off,
            lod_in: 0.0,
            lod_out: 0.0,
        };
        let scene = PreviewScene { buffers, textures };
        let input = RenderInput {
            origin_lat: 40.0,
            origin_lon: -2.0,
            meshes: std::slice::from_ref(&mesh),
            materials: std::slice::from_ref(&material),
            scene: &scene,
        };
        let meshes = unpack_meshes(&input);
        let mut texture_list: Vec<Texture> = Vec::new();
        let mut index: HashMap<&str, usize> = HashMap::new();
        for (name, bytes) in &scene.textures {
            if let Some(texture) = decode_texture(bytes) {
                index.insert(name.as_str(), texture_list.len());
                texture_list.push(texture);
            }
        }
        let view = View {
            eye: [0.0, 5.0, 0.0],
            right: [1.0, 0.0, 0.0],
            up: [0.0, 1.0, 0.0],
            forward: [0.0, 0.0, -1.0],
            focal: 50.0,
            width: 64,
            height: 64,
        };
        paint(&meshes, &texture_list, &index, &view)
    }

    #[test]
    fn a_normal_map_tilts_the_sun_and_changes_the_picture() {
        // Without a normal map the road is painted with the normal of its vertices; with one,
        // every texel tilts the surface under the sun, which is what makes the aggregate read.
        let flat = paint_a_quad(Some(solid_png([128, 128, 255, 255])));
        let tilted = paint_a_quad(Some(bumpy_normal_png(120)));
        let plain = paint_a_quad(None);
        // Only the pixels the quad covers, and the mean of the whole picture over them.
        let covered: Vec<usize> = (0..flat.ids.len()).filter(|i| flat.ids[*i] == 1).collect();
        assert!(
            covered.len() > 200,
            "the test quad covers {} pixels, too few to judge",
            covered.len()
        );
        let mean = |painted: &Painted| -> f64 {
            let sum: f64 = covered.iter().map(|i| f64::from(painted.rgb[i * 3])).sum();
            sum / covered.len() as f64
        };
        // A flat map points straight up, so it shades like no map at all.
        assert!(
            (mean(&flat) - mean(&plain)).abs() < 1.5,
            "a flat normal map must not change the picture: {} vs {}",
            mean(&flat),
            mean(&plain)
        );
        // A bumpy one moves the light texel by texel, even when its mean lands on the same grey.
        let mut moved = 0;
        for i in &covered {
            if flat.rgb[i * 3].abs_diff(tilted.rgb[i * 3]) > 2 {
                moved += 1;
            }
        }
        assert!(
            moved > 200,
            "the normal map tilted only {moved} pixels: the relief never reaches the picture"
        );
    }

    #[test]
    fn a_quad_in_front_of_the_camera_is_painted_where_expected() {
        let positions: [[f32; 3]; 4] = [
            [-50.0, 0.0, -100.0],
            [50.0, 0.0, -100.0],
            [50.0, 0.0, -10.0],
            [-50.0, 0.0, -10.0],
        ];
        let mut buffers: Vec<u8> = Vec::new();
        let pos_off = buffers.len();
        for p in positions {
            for v in p {
                buffers.extend_from_slice(&v.to_le_bytes());
            }
        }
        let nor_off = buffers.len();
        for _ in 0..4 {
            for v in [0.0f32, 1.0, 0.0] {
                buffers.extend_from_slice(&v.to_le_bytes());
            }
        }
        let uv_off = buffers.len();
        for _ in 0..8 {
            buffers.extend_from_slice(&0.0f32.to_le_bytes());
        }
        let idx_off = buffers.len();
        for i in [0u32, 1, 2, 0, 2, 3] {
            buffers.extend_from_slice(&i.to_le_bytes());
        }
        let mesh = PreviewMesh {
            name: "1GRASS_test".to_string(),
            chunk: "test.kn5".to_string(),
            material: "mat_test".to_string(),
            vertex_count: 4,
            index_count: 6,
            position_byte_offset: pos_off,
            normal_byte_offset: nor_off,
            uv_byte_offset: uv_off,
            index_byte_offset: idx_off,
            lod_in: 0.0,
            lod_out: 0.0,
        };
        let scene = PreviewScene {
            buffers,
            textures: Vec::new(),
        };
        let input = RenderInput {
            origin_lat: 40.0,
            origin_lon: -2.0,
            meshes: std::slice::from_ref(&mesh),
            materials: &[],
            scene: &scene,
        };
        let meshes = unpack_meshes(&input);
        assert_eq!(ground_height(&meshes, 0.0, -50.0), Some(0.0));
        assert_eq!(ground_height(&meshes, 0.0, 50.0), None);

        let view = View {
            eye: [0.0, 5.0, 0.0],
            right: [1.0, 0.0, 0.0],
            up: [0.0, 1.0, 0.0],
            forward: [0.0, 0.0, -1.0],
            focal: 50.0,
            width: 100,
            height: 100,
        };
        let painted = paint(&meshes, &[], &HashMap::new(), &view);
        assert_eq!(painted.drawn, 2);
        // Picking: the quad at row 60, sky at row 2.
        assert_eq!(painted.ids[60 * 100 + 50], 1);
        assert_eq!(painted.ids[2 * 100 + 50], 0);
        let rgb = painted.rgb;
        let pixel = |x: usize, y: usize| {
            let i = (y * 100 + x) * 3;
            [rgb[i], rgb[i + 1], rgb[i + 2]]
        };
        // The quad spans rows ~52 (100 m away) to 75 (10 m away): row 60 is on it and shows the
        // grey fallback, not sky blue; row 90 is nearer than the quad and stays sky.
        let ground = pixel(50, 60);
        assert!(ground[0].abs_diff(ground[2]) < 10, "ground pixel {ground:?} should be grey");
        // Top row: sky, bluer than it is red.
        let sky = pixel(50, 2);
        assert!(sky[2] > sky[0], "sky pixel {sky:?} should be blue");
    }

    #[test]
    fn core_and_mid_ring_seam_has_zero_sky_pixels_from_zenith() {
        use std::collections::{BTreeSet, HashSet};
        use terracorsa_road_solver::landscape::emit_mid_tile_with_water_and_seam;
        use terracorsa_road_solver::surface::{
            heights::{adapt_verges, HeightConfig},
            mesh::MeshConfig,
            output::{core_tile_with_lines_and_beds, CoreSeam},
            plan::{build_plan, PlanConfig, PlanWay},
        };
        use terracorsa_road_solver::{
            HighwayKind, MeshData, MeshMaterial, Point2, TerrainSampler, VergeConfig, WaterBand,
            WaterInput, WaterPlan, WaterwayInput, WaterwayKind,
        };

        struct HillTerrain;
        impl TerrainSampler for HillTerrain {
            fn sample_height(&self, x: f64, z: f64) -> f64 {
                100.0 + 4.0 * (x / 22.0).sin() + 3.0 * (z / 17.0).cos()
            }
        }

        let hill = HillTerrain;
        let cs = 200.0;
        let mut way = PlanWay {
            points: vec![[-20.0, 100.0], [190.0, 192.0], [420.0, 110.0]],
            heights: vec![106.0, 108.0, 105.0],
            footpath: false,
            kind: HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: true,
            carriageway_m: 6.0,
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        };
        adapt_verges(std::slice::from_mut(&mut way), &hill, &VergeConfig::default());
        let ways = [way];
        let plan = build_plan(&ways, &PlanConfig::default());
        let water_input = WaterInput {
            waterways: vec![WaterwayInput {
                id: 1,
                kind: WaterwayKind::Stream,
                width_m: Some(5.0),
                ditch: false,
                dry: false,
                points: vec![Point2::new(120.0, -80.0), Point2::new(125.0, 120.0)],
            }],
            lakes: Vec::new(),
        };
        let water = WaterPlan::build(&water_input, &hill);
        let river_lines = water.channel_lines();
        let carved = |x: f64, z: f64| water.carve(x, z, hill.sample_height(x, z));
        let gravel_bed = |x: f64, z: f64| water.gravel_bed_at(x, z);

        let corridor = [(0, 0), (1, 0)];
        let core_tiles: Vec<_> = corridor
            .iter()
            .map(|&cell| {
                core_tile_with_lines_and_beds(
                    &plan,
                    &ways,
                    &river_lines,
                    &carved,
                    cell,
                    cs,
                    &MeshConfig::default(),
                    &HeightConfig::default(),
                    &gravel_bed,
                )
            })
            .collect();
        let seam = CoreSeam::from_tiles(&core_tiles, cs);
        let corridor_set: BTreeSet<(i32, i32)> = corridor.iter().copied().collect();
        let mut mid_cells = HashSet::new();
        for cz in -1..=1 {
            for cx in -1..=2 {
                if !corridor_set.contains(&(cx, cz)) {
                    mid_cells.insert((cx, cz));
                }
            }
        }
        let band = WaterBand::build(&water).clip_to(&mid_cells, cs);
        let mut all_meshes: Vec<&MeshData> = Vec::new();
        let mid_meshes: Vec<MeshData> = mid_cells
            .iter()
            .map(|&cell| emit_mid_tile_with_water_and_seam(cell, cs, 18.0, &carved, &band, Some(&seam)))
            .collect();
        let band_meshes: Vec<MeshData> = band
            .meshes_with_seam(cs, 2.5, &carved, Some(&seam))
            .into_iter()
            .filter(|(c, _)| mid_cells.contains(c))
            .map(|(_, m)| m)
            .collect();
        for t in &core_tiles {
            for m in &t.meshes {
                all_meshes.push(m);
            }
        }
        for m in &mid_meshes {
            all_meshes.push(m);
        }
        for m in &band_meshes {
            all_meshes.push(m);
        }

        let mut buffers = Vec::new();
        let mut preview_meshes = Vec::new();
        for m in all_meshes {
            if m.indices.is_empty() {
                continue;
            }
            let pos_off = buffers.len();
            for v in &m.vertices {
                for x in v.pos {
                    buffers.extend_from_slice(&x.to_le_bytes());
                }
            }
            let nor_off = buffers.len();
            for v in &m.vertices {
                for x in v.normal {
                    buffers.extend_from_slice(&x.to_le_bytes());
                }
            }
            let uv_off = buffers.len();
            for v in &m.vertices {
                for x in v.uv {
                    buffers.extend_from_slice(&x.to_le_bytes());
                }
            }
            let idx_off = buffers.len();
            for i in &m.indices {
                buffers.extend_from_slice(&i.to_le_bytes());
            }
            preview_meshes.push(PreviewMesh {
                name: m.name.clone(),
                chunk: "test.kn5".to_string(),
                material: "mat".to_string(),
                vertex_count: m.vertices.len(),
                index_count: m.indices.len(),
                position_byte_offset: pos_off,
                normal_byte_offset: nor_off,
                uv_byte_offset: uv_off,
                index_byte_offset: idx_off,
                lod_in: 0.0,
                lod_out: 0.0,
            });
        }
        let scene = PreviewScene {
            buffers,
            textures: Vec::new(),
        };
        let input = RenderInput {
            origin_lat: 40.0,
            origin_lon: -2.0,
            meshes: &preview_meshes,
            materials: &[],
            scene: &scene,
        };
        let unpacked = unpack_meshes(&input);
        let proj = LocalProjection::new(40.0, -2.0).expect("proj");
        for (name, x, z) in [
            ("rio", 122.0, 0.0),
            ("carretera", 400.0, 117.0),
            ("talud", 190.0, 200.0),
            ("ladera", 0.0, 100.0),
        ] {
            let (lat, lon) = proj.unproject(x, z);
            let cam = RenderCamera {
                name: name.to_string(),
                lat,
                lon,
                height_m: 40.0,
                heading_deg: 0.0,
                pitch_deg: -89.9,
                fov_deg: 60.0,
            };
            let ground_y = ground_height(&unpacked, x as f32, z as f32).unwrap_or(100.0);
            let view = camera_view([x as f32, ground_y + 40.0, z as f32], &cam, 320, 240);
            let painted = paint(&unpacked, &[], &HashMap::new(), &view);
            let sky_coords: Vec<(usize, usize)> = painted
                .ids
                .iter()
                .enumerate()
                .filter(|(_, &id)| id == 0)
                .map(|(i, _)| (i % 320, i / 320))
                .collect();
            assert_eq!(
                sky_coords.len(),
                0,
                "camera {name} saw {} sky pixels, first 10: {:?}",
                sky_coords.len(),
                &sky_coords[..sky_coords.len().min(10)]
            );
        }
    }
}
