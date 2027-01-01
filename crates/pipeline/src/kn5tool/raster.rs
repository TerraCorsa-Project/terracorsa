// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Software painter of a `.kn5` scene, shared by the `kn5 render` and `kn5 compare` commands.
//!
//! A [`Sheet`] is one output image with its depth buffer; a [`Panel`] is a camera painted into a
//! rectangle of a sheet, which is what puts two tracks side by side in one PNG. Textures are
//! decoded on demand through [`TextureCache`], at sizes that keep the peak bounded: a track can embed a
//! couple of gigabytes of orthophotos and a check render only needs the handful of tiles its
//! frames actually show.
//!
//! Shading is the simple model of the rest of the project: the diffuse texel times a sun and an
//! ambient term taken from the material, alpha cut-out for foliage, alpha blend for markings and a
//! distance haze. It is meant to be read for shape, texture grain and density, not to look like
//! the game.

use std::collections::{BTreeMap, HashMap};
use std::path::Path;
use std::sync::OnceLock;

use terracorsa_ac_formats::{decode_image_rgba8, Kn5MaterialEntry};

/// A decoded RGBA8 texture.
pub struct Texture {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
    /// Halved copies, built on the first filtered read (detail layers only).
    mips: OnceLock<Vec<Texture>>,
}

/// The mask and the tiled layers of a multi-layer material: what the game multiplies the diffuse
/// by.
pub struct DetailLayers<'a> {
    pub mask: &'a Texture,
    /// Layer and repeats over the mesh UV, in the order of the mask channels.
    pub layers: [Option<(&'a Texture, f32)>; 4],
}

impl DetailLayers<'_> {
    /// Colour factor at `(u, v)`, each layer relative to its own mean so that it adds grain and
    /// tint without changing the brightness, read at the mip level of a pixel that covers
    /// `uv_per_pixel` of the mesh UV.
    pub fn factor(&self, u: f32, v: f32, uv_per_pixel: f32) -> [f32; 3] {
        let mask = self.mask.sample(u, v);
        let mut sum = [0.0_f32; 3];
        let mut total = 0.0_f32;
        for (weight, layer) in mask.iter().zip(&self.layers) {
            let weight = f32::from(*weight) / 255.0;
            let Some((layer, mult)) = layer else {
                continue;
            };
            if weight <= 0.0 {
                continue;
            }
            total += weight;
            let lod = (uv_per_pixel * mult * layer.width as f32).max(1.0).log2();
            let texel = layer.level(lod).sample(u * mult, v * mult);
            let mean = layer.level(f32::MAX).sample(0.5, 0.5);
            let mean = (f32::from(mean[0]) + f32::from(mean[1]) + f32::from(mean[2])) / 3.0;
            for k in 0..3 {
                sum[k] += weight * f32::from(texel[k]) / mean.max(8.0);
            }
        }
        if total <= 0.0 {
            return [1.0; 3];
        }
        sum.map(|s| s / total)
    }
}

impl Texture {
    /// A texture from its RGBA8 pixels.
    pub fn new(width: usize, height: usize, pixels: Vec<u8>) -> Self {
        Self {
            width,
            height,
            pixels,
            mips: OnceLock::new(),
        }
    }

    /// The mip level `lod` halvings down, the smallest one past the end of the chain.
    fn level(&self, lod: f32) -> &Texture {
        let level = lod.round().max(0.0) as usize;
        if level == 0 {
            return self;
        }
        let chain = self.mips.get_or_init(|| {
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
                                u16::from(
                                    from.pixels[((2 * y + dy) * from.width + 2 * x + dx) * 4 + k],
                                )
                            };
                            let sum = at(0, 0) + at(1, 0) + at(0, 1) + at(1, 1);
                            pixels.push(((sum + 2) / 4) as u8);
                        }
                    }
                }
                chain.push(Texture {
                    width,
                    height,
                    pixels,
                    mips: OnceLock::new(),
                });
            }
        });
        chain
            .get(level.min(chain.len()).wrapping_sub(1))
            .unwrap_or(self)
    }

    /// Bilinear sample at `(u, v)`, wrapping, which is how the shaders read a tiling texture.
    pub fn sample(&self, u: f32, v: f32) -> [u8; 4] {
        if self.width == 0 || self.height == 0 {
            return [255, 255, 255, 255];
        }
        let x = u * self.width as f32 - 0.5;
        let y = v * self.height as f32 - 0.5;
        let x0 = x.floor();
        let y0 = y.floor();
        let fx = x - x0;
        let fy = y - y0;
        let wrap = |value: f32, size: usize| -> usize {
            let value = value as i64;
            value.rem_euclid(size as i64) as usize
        };
        let x0 = wrap(x0, self.width);
        let y0 = wrap(y0, self.height);
        let x1 = wrap(x0 as f32 + 1.0, self.width);
        let y1 = wrap(y0 as f32 + 1.0, self.height);
        let at = |x: usize, y: usize| {
            let i = (y * self.width + x) * 4;
            [
                f32::from(self.pixels[i]),
                f32::from(self.pixels[i + 1]),
                f32::from(self.pixels[i + 2]),
                f32::from(self.pixels[i + 3]),
            ]
        };
        let (a, b, c, d) = (at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1));
        let mut out = [0_u8; 4];
        for channel in 0..4 {
            let top = a[channel] + (b[channel] - a[channel]) * fx;
            let bottom = c[channel] + (d[channel] - c[channel]) * fx;
            out[channel] = (top + (bottom - top) * fy).round().clamp(0.0, 255.0) as u8;
        }
        out
    }
}

/// Longest side a texture is decoded to. A check frame is a few hundred pixels wide, so a 4K
/// orthophoto is resampled down before it costs 64 MB.
pub const TEXTURE_MAX_SIDE: usize = 1024;

/// Bytes of decoded textures one rendering run aims to stay within.
pub const TEXTURE_BUDGET_BYTES: usize = 384 << 20;

/// Decoded textures of one rendering run, keyed by the name the materials bind.
///
/// Nothing is left out for lack of memory: the sides to decode each texture at are worked out
/// beforehand by [`super::budget::plan`].
#[derive(Default)]
pub struct TextureCache {
    textures: HashMap<String, Option<Texture>>,
    bytes: usize,
    sides: BTreeMap<String, usize>,
}

impl TextureCache {
    /// A cache decoding each texture, by lower-case name, with the longest side `sides` gives it.
    pub fn new(sides: BTreeMap<String, usize>) -> Self {
        Self {
            textures: HashMap::new(),
            bytes: 0,
            sides,
        }
    }

    /// The texture bound under `name`, or `None` when it is not in the file or cannot be decoded.
    pub fn get(&self, name: &str) -> Option<&Texture> {
        self.textures
            .get(&name.to_ascii_lowercase())
            .and_then(|entry| entry.as_ref())
    }

    /// Whether the payload of `name` still has to be read.
    pub fn wants(&self, name: &str) -> bool {
        !self.textures.contains_key(&name.to_ascii_lowercase())
    }

    /// Decodes `name` from the bytes the `.kn5` carries.
    pub fn insert(&mut self, name: &str, bytes: &[u8]) {
        let key = name.to_ascii_lowercase();
        let side = self.sides.get(&key).copied().unwrap_or(TEXTURE_MAX_SIDE);
        let decoded = decode_image_rgba8(bytes).ok().and_then(|(width, height, pixels)| {
            let (width, height, pixels) = fit_texture(width as usize, height as usize, pixels, side);
            Some(Texture {
                width,
                height,
                pixels,
                mips: OnceLock::new(),
            })
        });
        if let Some(texture) = &decoded {
            self.bytes += texture.pixels.len();
        }
        self.textures.insert(key, decoded);
    }

    /// Total bytes of decoded pixels.
    pub fn bytes(&self) -> usize {
        self.bytes
    }

    /// Textures the cache holds, decoded.
    pub fn decoded_count(&self) -> usize {
        self.textures
            .values()
            .filter(|texture| texture.is_some())
            .count()
    }
}

/// Box-filter downscale of a texture wider or taller than `side`.
fn fit_texture(width: usize, height: usize, pixels: Vec<u8>, side: usize) -> (usize, usize, Vec<u8>) {
    let (out_w, out_h) = super::budget::fitted(width, height, side);
    if (out_w, out_h) == (width, height) {
        return (width, height, pixels);
    }
    let mut out = vec![0_u8; out_w * out_h * 4];
    for y in 0..out_h {
        let sy0 = y * height / out_h;
        let sy1 = (((y + 1) * height) / out_h).max(sy0 + 1).min(height);
        for x in 0..out_w {
            let sx0 = x * width / out_w;
            let sx1 = (((x + 1) * width) / out_w).max(sx0 + 1).min(width);
            let mut sum = [0_u32; 4];
            let mut count = 0_u32;
            for sy in sy0..sy1 {
                for sx in sx0..sx1 {
                    let base = (sy * width + sx) * 4;
                    for channel in 0..4 {
                        sum[channel] += u32::from(pixels[base + channel]);
                    }
                    count += 1;
                }
            }
            let dest = (y * out_w + x) * 4;
            for channel in 0..4 {
                out[dest + channel] = (sum[channel] / count.max(1)) as u8;
            }
        }
    }
    (out_w, out_h, out)
}

/// What a panel paints: the scene with its textures, or the metres-per-texel of every surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaintMode {
    Shaded,
    TexelDensity,
}

/// One camera painted into a rectangle of a sheet.
#[derive(Debug, Clone)]
pub struct Panel {
    /// Index into the sheets of the run.
    pub sheet: usize,
    /// Top-left corner of the rectangle inside the sheet.
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
    pub eye: [f32; 3],
    pub right: [f32; 3],
    pub up: [f32; 3],
    pub forward: [f32; 3],
    pub focal: f32,
    pub mode: PaintMode,
    /// How the panel is named in the report.
    pub label: String,
    /// Whether the panel is a map rather than a frame seen from the driver's seat: the LOD window of
    /// a mesh is left out, which would otherwise empty it, since the tiers of a terrain stop at a few
    /// kilometres and that is the height a map is taken from, and so is the distance haze, which at
    /// that height washes the picture out.
    pub is_map: bool,
}

impl Panel {
    /// A panel painted into the rectangle `(x, y, width, height)` of a sheet.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        sheet: usize,
        x: usize,
        y: usize,
        width: usize,
        height: usize,
        eye: [f32; 3],
        yaw_deg: f32,
        pitch_deg: f32,
        fov_deg: f32,
        mode: PaintMode,
        label: impl Into<String>,
    ) -> Self {
        let mut panel = Self {
            sheet,
            x,
            y,
            width,
            height,
            eye,
            right: [1.0, 0.0, 0.0],
            up: [0.0, 1.0, 0.0],
            forward: [0.0, 0.0, -1.0],
            focal: 1.0,
            mode,
            label: label.into(),
            is_map: false,
        };
        panel.aim(yaw_deg, pitch_deg, fov_deg);
        panel
    }

    /// The same panel read as a map: no LOD window in the culling and no distance haze.
    pub fn as_map(mut self) -> Self {
        self.is_map = true;
        self
    }

    /// Points the panel: yaw 0 looks towards -Z, +90 towards +X, pitch negative looks down.
    pub fn aim(&mut self, yaw_deg: f32, pitch_deg: f32, fov_deg: f32) {
        let yaw = yaw_deg.to_radians();
        let pitch = pitch_deg.to_radians();
        let forward = [
            yaw.sin() * pitch.cos(),
            pitch.sin(),
            -yaw.cos() * pitch.cos(),
        ];
        let right = [yaw.cos(), 0.0, yaw.sin()];
        // up = right × forward, so a level camera has up = +Y.
        let up = [
            right[1] * forward[2] - right[2] * forward[1],
            right[2] * forward[0] - right[0] * forward[2],
            right[0] * forward[1] - right[1] * forward[0],
        ];
        self.forward = forward;
        self.right = right;
        self.up = up;
        self.focal = self.height as f32 * 0.5 / (fov_deg.to_radians() * 0.5).tan();
    }

    /// The point in the space of this panel: x right, y up, z forward.
    pub fn to_camera(&self, point: [f32; 3]) -> [f32; 3] {
        let d = [
            point[0] - self.eye[0],
            point[1] - self.eye[1],
            point[2] - self.eye[2],
        ];
        [
            dot(d, self.right),
            dot(d, self.up),
            dot(d, self.forward),
        ]
    }

    fn project(&self, camera: [f32; 3]) -> [f32; 2] {
        [
            self.x as f32 + self.width as f32 * 0.5 + self.focal * camera[0] / camera[2],
            self.y as f32 + self.height as f32 * 0.5 - self.focal * camera[1] / camera[2],
        ]
    }
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Sky gradient of the shaded mode.
const SKY_TOP: [f32; 3] = [0.36, 0.55, 0.85];
const SKY_HORIZON: [f32; 3] = [0.78, 0.85, 0.93];

/// Colour of the density mode where there is nothing to measure.
const DENSITY_SKY: [f32; 3] = [0.08, 0.08, 0.1];

/// Untextured fallback for a material without a diffuse texture.
const FALLBACK: [f32; 3] = [0.62, 0.62, 0.62];

/// Near plane of the painter, in metres.
const NEAR: f32 = 0.15;

/// One output image and its depth buffer.
pub struct Sheet {
    pub width: usize,
    pub height: usize,
    /// RGB8.
    pub rgb: Vec<u8>,
    depth: Vec<f32>,
    /// Triangles the panels of this sheet actually painted.
    pub painted: usize,
    mode: PaintMode,
}

impl Sheet {
    pub fn new(width: usize, height: usize, mode: PaintMode) -> Self {
        let mut sheet = Self {
            width,
            height,
            rgb: vec![0; width * height * 3],
            depth: vec![f32::INFINITY; width * height],
            painted: 0,
            mode,
        };
        sheet.fill_sky();
        sheet
    }

    fn fill_sky(&mut self) {
        for y in 0..self.height {
            let t = y as f32 / self.height as f32;
            let colour = match self.mode {
                PaintMode::Shaded => [
                    SKY_TOP[0] + (SKY_HORIZON[0] - SKY_TOP[0]) * t,
                    SKY_TOP[1] + (SKY_HORIZON[1] - SKY_TOP[1]) * t,
                    SKY_TOP[2] + (SKY_HORIZON[2] - SKY_TOP[2]) * t,
                ],
                PaintMode::TexelDensity => DENSITY_SKY,
            };
            for x in 0..self.width {
                let i = (y * self.width + x) * 3;
                for channel in 0..3 {
                    self.rgb[i + channel] = (colour[channel].clamp(0.0, 1.0) * 255.0) as u8;
                }
            }
        }
    }

    /// Writes the sheet as a PNG.
    pub fn write_png(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let file = std::fs::File::create(path)?;
        let mut encoder = png::Encoder::new(
            std::io::BufWriter::new(file),
            self.width as u32,
            self.height as u32,
        );
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(std::io::Error::other)?;
        writer
            .write_image_data(&self.rgb)
            .map_err(std::io::Error::other)?;
        Ok(())
    }
}

/// A triangle of the scene ready to be painted: camera-space corners, texture coordinates, the
/// light level of each corner and, for the density view, the metres one texel of its texture
/// covers.
pub struct PaintTriangle<'a> {
    pub cam: [[f32; 3]; 3],
    pub uv: [[f32; 2]; 3],
    /// Level of the sun-and-ambient term at each corner.
    pub shade: [f32; 3],
    pub emissive: [f32; 3],
    /// Metres per texel of this triangle, `None` when it has no measurable texture.
    pub density: Option<f32>,
    pub texture: Option<&'a Texture>,
    /// Colour painted where the material has no diffuse texture.
    pub base: [u8; 4],
    pub alpha_cut: f32,
    pub blend: bool,
    /// Detail layers of a multi-layer material.
    pub detail: Option<&'a DetailLayers<'a>>,
    /// Texture UV covered by one metre of the triangle, for the mip level of the layers.
    pub uv_per_m: f32,
}

/// Paints one triangle of `panel` into `sheet`. Returns whether any pixel was written.
pub fn paint_triangle(sheet: &mut Sheet, panel: &Panel, triangle: &PaintTriangle<'_>) -> bool {
    let mut polygon: Vec<[f32; 3]> = Vec::with_capacity(4);
    let mut uv_polygon: Vec<[f32; 2]> = Vec::with_capacity(4);
    let mut shade_polygon: Vec<f32> = Vec::with_capacity(4);
    let inside: Vec<bool> = triangle.cam.iter().map(|cam| cam[2] >= NEAR).collect();
    let count = inside.iter().filter(|&&inside| inside).count();
    if count == 0 {
        return false;
    }
    if count == 3 {
        polygon.extend_from_slice(&triangle.cam);
        uv_polygon.extend_from_slice(&triangle.uv);
        shade_polygon.extend_from_slice(&triangle.shade);
    } else {
        for i in 0..3 {
            let j = (i + 1) % 3;
            let (a, b) = (triangle.cam[i], triangle.cam[j]);
            if inside[i] {
                polygon.push(a);
                uv_polygon.push(triangle.uv[i]);
                shade_polygon.push(triangle.shade[i]);
            }
            if inside[i] != inside[j] {
                let t = (NEAR - a[2]) / (b[2] - a[2]);
                polygon.push([
                    a[0] + (b[0] - a[0]) * t,
                    a[1] + (b[1] - a[1]) * t,
                    NEAR,
                ]);
                let (ua, ub) = (triangle.uv[i], triangle.uv[j]);
                uv_polygon.push([ua[0] + (ub[0] - ua[0]) * t, ua[1] + (ub[1] - ua[1]) * t]);
                let (sa, sb) = (triangle.shade[i], triangle.shade[j]);
                shade_polygon.push(sa + (sb - sa) * t);
            }
        }
    }
    if polygon.len() < 3 {
        return false;
    }
    let mut painted = false;
    for i in 1..polygon.len() - 1 {
        painted |= paint_polygon(
            sheet,
            panel,
            triangle,
            [
                (polygon[0], uv_polygon[0], shade_polygon[0]),
                (polygon[i], uv_polygon[i], shade_polygon[i]),
                (polygon[i + 1], uv_polygon[i + 1], shade_polygon[i + 1]),
            ],
        );
    }
    painted
}

fn paint_polygon(
    sheet: &mut Sheet,
    panel: &Panel,
    triangle: &PaintTriangle<'_>,
    corners: [([f32; 3], [f32; 2], f32); 3],
) -> bool {
    let screen: Vec<[f32; 2]> = corners.iter().map(|(cam, _, _)| panel.project(*cam)).collect();
    let inverse_z: Vec<f32> = corners.iter().map(|(cam, _, _)| 1.0 / cam[2]).collect();
    let min_x = screen
        .iter()
        .map(|p| p[0])
        .fold(f32::INFINITY, f32::min)
        .floor()
        .max(panel.x as f32) as i64;
    let max_x = screen
        .iter()
        .map(|p| p[0])
        .fold(f32::NEG_INFINITY, f32::max)
        .ceil()
        .min((panel.x + panel.width) as f32 - 1.0) as i64;
    let min_y = screen
        .iter()
        .map(|p| p[1])
        .fold(f32::INFINITY, f32::min)
        .floor()
        .max(panel.y as f32) as i64;
    let max_y = screen
        .iter()
        .map(|p| p[1])
        .fold(f32::NEG_INFINITY, f32::max)
        .ceil()
        .min((panel.y + panel.height) as f32 - 1.0) as i64;
    if min_x > max_x || min_y > max_y {
        return false;
    }
    let area = edge(screen[0], screen[1], screen[2]);
    if area.abs() < 1e-9 {
        return false;
    }
    let sign = if area > 0.0 { 1.0 } else { -1.0 };
    let mut painted = false;
    for py in min_y..=max_y {
        for px in min_x..=max_x {
            let point = [px as f32 + 0.5, py as f32 + 0.5];
            let w0 = edge(screen[1], screen[2], point) * sign / area.abs();
            let w1 = edge(screen[2], screen[0], point) * sign / area.abs();
            let w2 = edge(screen[0], screen[1], point) * sign / area.abs();
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let reciprocal = w0 * inverse_z[0] + w1 * inverse_z[1] + w2 * inverse_z[2];
            if reciprocal <= 0.0 {
                continue;
            }
            let z = 1.0 / reciprocal;
            if z < NEAR {
                continue;
            }
            let index = py as usize * sheet.width + px as usize;
            if z >= sheet.depth[index] {
                continue;
            }
            let u = (w0 * corners[0].1[0] * inverse_z[0]
                + w1 * corners[1].1[0] * inverse_z[1]
                + w2 * corners[2].1[0] * inverse_z[2])
                * z;
            let v = (w0 * corners[0].1[1] * inverse_z[0]
                + w1 * corners[1].1[1] * inverse_z[1]
                + w2 * corners[2].1[1] * inverse_z[2])
                * z;
            let rgba = match triangle.texture {
                Some(texture) => texture.sample(u, v),
                None => triangle.base,
            };
            let alpha = f32::from(rgba[3]) / 255.0;
            if triangle.alpha_cut > 0.0 && alpha < triangle.alpha_cut {
                continue;
            }
            let shade = w0 * corners[0].2 + w1 * corners[1].2 + w2 * corners[2].2;
            let colour = match panel.mode {
                PaintMode::Shaded => {
                    let mut texel = [
                        f32::from(rgba[0]) / 255.0,
                        f32::from(rgba[1]) / 255.0,
                        f32::from(rgba[2]) / 255.0,
                    ];
                    if let Some(detail) = triangle.detail {
                        let factor = detail.factor(u, v, triangle.uv_per_m * z / panel.focal);
                        for channel in 0..3 {
                            texel[channel] = (texel[channel] * factor[channel]).min(1.0);
                        }
                    }
                    let mut out = [0.0_f32; 3];
                    for channel in 0..3 {
                        let lit = (texel[channel] * shade + triangle.emissive[channel]).min(1.0);
                        let haze = if panel.is_map {
                            0.0
                        } else {
                            ((z - 400.0) / 6000.0).clamp(0.0, 0.8)
                        };
                        out[channel] = lit + (SKY_HORIZON[channel] - lit) * haze;
                    }
                    out
                }
                PaintMode::TexelDensity => density_colour(triangle.density),
            };
            let i = index * 3;
            if triangle.blend && panel.mode == PaintMode::Shaded {
                for channel in 0..3 {
                    let destination = f32::from(sheet.rgb[i + channel]) / 255.0;
                    let mixed = destination + (colour[channel] - destination) * alpha;
                    sheet.rgb[i + channel] = (mixed.clamp(0.0, 1.0) * 255.0) as u8;
                }
            } else {
                for channel in 0..3 {
                    sheet.rgb[i + channel] = (colour[channel].clamp(0.0, 1.0) * 255.0) as u8;
                }
                sheet.depth[index] = z;
            }
            painted = true;
        }
    }
    painted
}

fn edge(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Metres per texel over the range the density view colours: 1 mm (blue, sharp) to 1 m (red,
/// blurred). A `None` triangle is drawn black: nothing to measure there.
fn density_colour(density: Option<f32>) -> [f32; 3] {
    let Some(density) = density else {
        return [0.0, 0.0, 0.0];
    };
    let fine = 0.001_f32;
    let coarse = 1.0_f32;
    let t = ((density.max(1e-5).log2() - fine.log2()) / (coarse.log2() - fine.log2()))
        .clamp(0.0, 1.0);
    // Blue → cyan → green → yellow → red.
    let stops = [
        [0.1_f32, 0.2, 1.0],
        [0.0, 0.9, 0.9],
        [0.1, 0.9, 0.1],
        [1.0, 0.9, 0.0],
        [1.0, 0.1, 0.05],
    ];
    let scaled = t * (stops.len() - 1) as f32;
    let index = (scaled.floor() as usize).min(stops.len() - 2);
    let local = scaled - index as f32;
    let mut out = [0.0_f32; 3];
    for channel in 0..3 {
        out[channel] =
            stops[index][channel] + (stops[index + 1][channel] - stops[index][channel]) * local;
    }
    out
}

/// Shading of one material: ambient and diffuse taken from the shader uniforms, with the values a
/// Kunos material usually carries as a fallback.
pub struct MaterialShading {
    pub ambient: f32,
    pub diffuse: f32,
    pub emissive: [f32; 3],
    pub alpha_cut: f32,
    pub blend: bool,
}

impl MaterialShading {
    /// Reads the lighting terms of a material.
    pub fn of(material: Option<&Kn5MaterialEntry>) -> Self {
        match material {
            Some(material) => Self {
                ambient: material.property("ksAmbient").unwrap_or(0.55),
                diffuse: material.property("ksDiffuse").unwrap_or(0.45),
                emissive: material
                    .properties
                    .iter()
                    .find(|property| property.name.eq_ignore_ascii_case("ksEmissive"))
                    .map(|property| [property.values[2], property.values[3], property.values[4]])
                    .unwrap_or([0.0; 3]),
                alpha_cut: if material.is_alpha_cut() {
                    material.property("ksAlphaRef").unwrap_or(0.5).clamp(0.0, 1.0)
                } else {
                    0.0
                },
                blend: material.is_blended() && !material.is_alpha_cut(),
            },
            None => Self {
                ambient: 0.55,
                diffuse: 0.45,
                emissive: [0.0; 3],
                alpha_cut: 0.0,
                blend: false,
            },
        }
    }

    /// Light level of a surface whose normal is `normal`, with the sun of the check renders.
    ///
    /// The level multiplies the texel, so a face turned away from the sun is darker by the
    /// `ksDiffuse` share of the material instead of going black.
    pub fn shade(&self, normal: [f32; 3]) -> f32 {
        let sun = [0.38_f32, 0.82, 0.42];
        let length = (sun[0] * sun[0] + sun[1] * sun[1] + sun[2] * sun[2]).sqrt();
        let sun = [sun[0] / length, sun[1] / length, sun[2] / length];
        let n = {
            let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
                .sqrt();
            if length < 1e-6 {
                [0.0, 1.0, 0.0]
            } else {
                [normal[0] / length, normal[1] / length, normal[2] / length]
            }
        };
        let lambert = dot(n, sun).abs().clamp(0.0, 1.0);
        // The floor is the skylight every surface of the game also receives: without it the dark
        // forest and the slopes turned away from the sun read as black, which hides the very
        // texture grain the check frame is meant to show.
        (self.ambient + self.diffuse * lambert).clamp(0.45, 1.6)
    }

    /// Fallback colour of a material without a diffuse texture, from its shading terms.
    pub fn flat_colour(&self) -> [u8; 4] {
        let value = (self.ambient + self.diffuse).clamp(0.1, 1.0);
        [
            (FALLBACK[0] * value * 255.0) as u8,
            (FALLBACK[1] * value * 255.0) as u8,
            (FALLBACK[2] * value * 255.0) as u8,
            255,
        ]
    }
}
