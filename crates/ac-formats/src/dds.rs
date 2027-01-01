// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! DDS comprimido para las texturas del `.kn5`.
//!
//! Assetto Corsa 2014 carga DDS BC1/DXT1 y BC3/DXT5 con mipmaps de forma nativa. Una ortofoto de
//! 1024×1024 en RGBA ocupa 4 MB en VRAM; en DXT1 con la cadena completa baja a unos 0,67 MB y no
//! pierde nitidez a la distancia a la que se mira el terreno. El codificador es `texpresso`
//! (MIT): puro Rust, sin dependencias nativas y con BC1/BC3 en el mismo crate.

use std::collections::{HashMap, HashSet};
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};

use crate::kn5::Kn5Scene;
use crate::{AcFormatsError, Result};

/// `true` when the bytes already are a DDS container.
pub fn is_dds(bytes: &[u8]) -> bool {
    bytes.starts_with(b"DDS ")
}

/// Bytes of a DDS file header, the DX10 extension included.
pub const DDS_HEADER_BYTES: usize = 128;

/// Bytes of the optional DX10 header that follows a `DX10` fourCC.
const DDS_DX10_HEADER_BYTES: usize = 20;

/// Pixel layout of a DDS surface, from the fourCC of the pixel format or, when there is none, from
/// the bit count and channel masks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DdsFormat {
    /// `DXT1`: RGB with a 1-bit alpha.
    Bc1,
    /// `DXT3`/`DXT2`: 4-bit paletted alpha plus BC1 colour.
    Bc2,
    /// `DXT5`/`DXT4`: interpolated alpha plus BC1 colour.
    Bc3,
    /// `ATI1`/`BC4U`: a single interpolated channel.
    Bc4,
    /// `ATI2`/`BC5U`: two interpolated channels, the usual normal map.
    Bc5,
    /// `BC7`: block-compressed RGBA. Read from the format table, not decoded.
    Bc7,
    /// 32-bit with 8 bits per channel, whatever the channel order.
    Rgba8,
    Bgra8,
    /// 24 bits per pixel.
    Rgb8,
    Bgr8,
    /// 16-bit masked colour.
    Rgb565,
    Rgba4444,
    /// Single 8-bit channel.
    Gray8,
    /// Anything else, keyed by its fourCC or bit count.
    Unknown(u32),
}

impl DdsFormat {
    /// Short label used in the reports (`BC1`, `BGRA8`, `one-channel 32-bit`...).
    pub fn label(self) -> &'static str {
        match self {
            DdsFormat::Bc1 => "BC1",
            DdsFormat::Bc2 => "BC2",
            DdsFormat::Bc3 => "BC3",
            DdsFormat::Bc4 => "BC4",
            DdsFormat::Bc5 => "BC5",
            DdsFormat::Bc7 => "BC7",
            DdsFormat::Rgba8 => "RGBA8",
            DdsFormat::Bgra8 => "BGRA8",
            DdsFormat::Rgb8 => "RGB8",
            DdsFormat::Bgr8 => "BGR8",
            DdsFormat::Rgb565 => "RGB565",
            DdsFormat::Rgba4444 => "RGBA4444",
            DdsFormat::Gray8 => "GRAY8",
            DdsFormat::Unknown(key) => match key {
                0 => "uncompressed",
                _ => "unknown",
            },
        }
    }

    /// Blocks of 4×4 texels rather than one texel per element.
    pub fn is_block_compressed(self) -> bool {
        matches!(
            self,
            DdsFormat::Bc1
                | DdsFormat::Bc2
                | DdsFormat::Bc3
                | DdsFormat::Bc4
                | DdsFormat::Bc5
                | DdsFormat::Bc7
        )
    }

    /// Bytes per 4×4 block of a compressed format, or 0 when it is not compressed.
    pub fn block_bytes(self) -> usize {
        match self {
            DdsFormat::Bc1 | DdsFormat::Bc4 => 8,
            DdsFormat::Bc2 | DdsFormat::Bc3 | DdsFormat::Bc5 | DdsFormat::Bc7 => 16,
            _ => 0,
        }
    }

    /// Decodable into RGBA8 here: the block formats of the compressor and the masked uncompressed
    /// layouts. BC7 is reported but not decoded.
    pub fn is_decodable(self) -> bool {
        !matches!(self, DdsFormat::Bc7 | DdsFormat::Unknown(_))
    }
}

/// The parts of a DDS header a track has to be measured with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DdsHeaderInfo {
    pub width: u32,
    pub height: u32,
    /// Number of mip levels the header declares, 1 when it declares none.
    pub mipmaps: u32,
    pub format: DdsFormat,
    /// Bytes of the whole file, header included, as it sits in the `.kn5`.
    pub bytes: usize,
}

/// Reads the header of a DDS surface without touching its pixels.
pub fn parse_dds_header(bytes: &[u8]) -> Result<DdsHeaderInfo> {
    if !is_dds(bytes) {
        return Err(AcFormatsError::Dds("not a DDS container".to_string()));
    }
    let word = |offset: usize| -> Result<u32> {
        bytes
            .get(offset..offset + 4)
            .map(|slice| u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
            .ok_or_else(|| AcFormatsError::Dds(format!("ends at byte {offset}")))
    };
    if bytes.len() < DDS_HEADER_BYTES {
        return Err(AcFormatsError::Dds(format!(
            "{} bytes is shorter than a DDS header",
            bytes.len()
        )));
    }
    let height = word(12)?;
    let width = word(16)?;
    let mipmaps = word(28)?.max(1);
    let pixel_flags = word(80)?;
    let fourcc = bytes.get(84..88).unwrap_or(&[0; 4]);
    let rgb_bits = word(88)?;
    let masks = [word(92)?, word(96)?, word(100)?, word(104)?];
    let format = if pixel_flags & 0x4 != 0 {
        // A compressed surface, or the DX10 extension that names one.
        format_from_fourcc(fourcc, bytes)?
    } else {
        // Uncompressed: the bit count and the channel masks say how it is laid out.
        format_from_masks(rgb_bits, masks)
    };
    if width == 0 || height == 0 || width > 32_768 || height > 32_768 {
        return Err(AcFormatsError::Dds(format!(
            "implausible size {width}×{height}"
        )));
    }
    Ok(DdsHeaderInfo {
        width,
        height,
        mipmaps,
        format,
        bytes: bytes.len(),
    })
}

fn format_from_fourcc(fourcc: &[u8], bytes: &[u8]) -> Result<DdsFormat> {
    match fourcc {
        b"DXT1" => return Ok(DdsFormat::Bc1),
        b"DXT2" | b"DXT3" => return Ok(DdsFormat::Bc2),
        b"DXT4" | b"DXT5" => return Ok(DdsFormat::Bc3),
        b"ATI1" | b"BC4U" => return Ok(DdsFormat::Bc4),
        b"ATI2" | b"BC5U" => return Ok(DdsFormat::Bc5),
        b"BC7\0" => return Ok(DdsFormat::Bc7),
        b"DX10" => {}
        other => {
            let key = u32::from_le_bytes([other[0], other[1], other[2], other[3]]);
            return Ok(DdsFormat::Unknown(key));
        }
    }
    // The DX10 extension names the format with a DXGI number right after the 128-byte header.
    let dxgi = bytes
        .get(DDS_HEADER_BYTES..DDS_HEADER_BYTES + 4)
        .map(|slice| u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
        .ok_or_else(|| AcFormatsError::Dds("DX10 header is missing".to_string()))?;
    Ok(match dxgi {
        70 | 71 | 72 => DdsFormat::Bc1,
        73 | 74 | 75 => DdsFormat::Bc2,
        76 | 77 | 78 => DdsFormat::Bc3,
        79 | 80 | 81 => DdsFormat::Bc4,
        82 | 83 | 84 => DdsFormat::Bc5,
        97 | 98 | 99 => DdsFormat::Bc7,
        27 | 28 | 29 => DdsFormat::Rgba8,
        87 | 91 | 92 => DdsFormat::Bgra8,
        other => DdsFormat::Unknown(other),
    })
}

fn format_from_masks(bits: u32, masks: [u32; 4]) -> DdsFormat {
    match bits {
        32 => {
            if masks[3] != 0 {
                if masks[0] == 0x00ff_0000 {
                    DdsFormat::Bgra8
                } else {
                    DdsFormat::Rgba8
                }
            } else if masks[0] == 0x00ff_0000 {
                DdsFormat::Bgr8
            } else {
                DdsFormat::Rgb8
            }
        }
        24 => DdsFormat::Bgr8,
        16 => {
            if masks[3] != 0 {
                DdsFormat::Rgba4444
            } else {
                DdsFormat::Rgb565
            }
        }
        8 => DdsFormat::Gray8,
        other => DdsFormat::Unknown(other),
    }
}

/// Decodes the first mip level of a DDS surface into `(width, height, RGBA8)`.
///
/// A block format the decoder does not carry (BC7) is an error, not a guess: the caller reports it
/// as an undecoded texture instead of painting a wrong colour.
pub fn decode_dds_rgba8(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    let header = parse_dds_header(bytes)?;
    let (width, height) = (header.width as usize, header.height as usize);
    let mut out = vec![0_u8; width * height * 4];
    let data_start = if bytes.get(84..88) == Some(b"DX10") {
        DDS_HEADER_BYTES + DDS_DX10_HEADER_BYTES
    } else {
        DDS_HEADER_BYTES
    };
    let data = bytes
        .get(data_start..)
        .ok_or_else(|| AcFormatsError::Dds("no pixel data after the header".to_string()))?;
    let needed = match header.format {
        DdsFormat::Bc1 | DdsFormat::Bc4 => block_bytes_needed(width, height, 8),
        DdsFormat::Bc2 | DdsFormat::Bc3 | DdsFormat::Bc5 => block_bytes_needed(width, height, 16),
        _ => 0,
    };
    if header.format.is_block_compressed() {
        if header.format == DdsFormat::Bc7 {
            return Err(AcFormatsError::Dds("BC7 is not decoded".to_string()));
        }
        if data.len() < needed {
            return Err(AcFormatsError::Dds(format!(
                "{} bytes of blocks for a {width}×{height} surface that needs {needed}",
                data.len()
            )));
        }
        let format = match header.format {
            DdsFormat::Bc1 => texpresso::Format::Bc1,
            DdsFormat::Bc2 => texpresso::Format::Bc2,
            DdsFormat::Bc3 => texpresso::Format::Bc3,
            DdsFormat::Bc4 => texpresso::Format::Bc4,
            _ => texpresso::Format::Bc5,
        };
        format.decompress(&data[..needed], width, height, &mut out);
        return Ok((header.width, header.height, out));
    }
    decode_uncompressed(data, width, height, bytes, &mut out)?;
    Ok((header.width, header.height, out))
}

fn block_bytes_needed(width: usize, height: usize, block: usize) -> usize {
    width.div_ceil(4) * height.div_ceil(4) * block
}

/// Expands the masked uncompressed layouts, which is how a `.kn5` of a car or of some mod teams
/// keeps its UI art.
fn decode_uncompressed(
    data: &[u8],
    width: usize,
    height: usize,
    bytes: &[u8],
    out: &mut [u8],
) -> Result<()> {
    let word = |offset: usize| -> u32 {
        bytes
            .get(offset..offset + 4)
            .map(|slice| u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
            .unwrap_or(0)
    };
    let bits = word(88) as usize;
    let masks = [word(92), word(96), word(100), word(104)];
    let step = bits.div_ceil(8).max(1);
    if step == 0 || data.len() < width * height * step {
        return Err(AcFormatsError::Dds(format!(
            "{} bytes of pixels for a {width}×{height} surface of {bits} bits",
            data.len()
        )));
    }
    let unpack = |px: u32, mask: u32| -> u8 {
        if mask == 0 {
            return 255;
        }
        let shift = mask.trailing_zeros();
        let bits = mask.count_ones();
        let max = u32::MAX >> (32 - bits);
        let value = (px & mask) >> shift;
        ((value as f32 / max as f32) * 255.0).round() as u8
    };
    for i in 0..width * height {
        let raw = &data[i * step..i * step + step];
        let px = match step {
            1 => u32::from(raw[0]),
            2 => u32::from(u16::from_le_bytes([raw[0], raw[1]])),
            3 => u32::from(raw[0]) | u32::from(raw[1]) << 8 | u32::from(raw[2]) << 16,
            _ => u32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]),
        };
        let pixel = &mut out[i * 4..i * 4 + 4];
        if masks[0] == 0 && masks[1] == 0 && masks[2] == 0 {
            if step == 3 {
                // A 24-bit surface without masks is BGR, the order Direct3D always used for it.
                pixel.copy_from_slice(&[raw[2], raw[1], raw[0], 255]);
                continue;
            }
            // Otherwise it is a single luminance channel repeated over RGB.
            let gray = if step >= 2 {
                ((px >> (bits - 8)) & 0xff) as u8
            } else {
                px as u8
            };
            pixel.copy_from_slice(&[gray, gray, gray, 255]);
            continue;
        }
        for channel in 0..3 {
            pixel[channel] = unpack(px, masks[channel]);
        }
        pixel[3] = unpack(px, masks[3]);
    }
    Ok(())
}

/// RangeFit keeps the compression of a whole stage (dozens of 1024 px tiles) in the seconds
/// range, which matters far more here than the last few percent of block quality.
fn encode_params() -> texpresso::Params {
    texpresso::Params {
        algorithm: texpresso::Algorithm::RangeFit,
        ..texpresso::Params::default()
    }
}

/// Encoded DDS keyed by the source bytes: the low-profile exporter writes one cell at a time and
/// every scene starts from the same procedural textures, so compressing them again per cell would
/// dominate the build.
///
/// It is bounded: the shared textures repeat in every cell and are worth keeping, but the ortho
/// photo of each cell is converted once and never seen again, and caching those would hold the
/// whole track's DDS in memory (a 186-cell stage is well over a gigabyte).
static DDS_CACHE: OnceLock<Mutex<DdsCache>> = OnceLock::new();

/// Encoded textures kept for reuse, plus which of them are seen again.
///
/// A texture is only kept once a second scene asks for it, so a one-off ortho tile never enters
/// the cache and the repeated defaults and atlases are compressed exactly once.
#[derive(Default)]
struct DdsCache {
    encoded: HashMap<u64, Vec<u8>>,
    seen_once: HashSet<u64>,
}

impl DdsCache {
    fn get(&self, key: u64) -> Option<Vec<u8>> {
        self.encoded.get(&key).cloned()
    }

    /// Records a miss: the first miss just remembers the key, the second keeps the encoded bytes.
    fn keep_after_second_miss(&mut self, key: u64, dds: &[u8]) {
        if self.seen_once.remove(&key) {
            self.encoded.insert(key, dds.to_vec());
        } else {
            self.seen_once.insert(key);
        }
    }
}

fn bytes_cache_key(bytes: &[u8]) -> u64 {
    // FNV-1a: the key names the file the encoded texture is cached in, so it has to be the same
    // one across builds and across compiler versions; the standard hasher promises neither.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x100_0000_01b3);
    }
    hash ^ (bytes.len() as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
}

/// Directory the encoded textures are kept in between builds, so a rebuild of the same stage does
/// not compress the same orthophoto and the same atlases again. It is set once by the caller (the
/// build cache folder); until then, and when it is `None`, textures are only cached in memory.
static DDS_DISK_DIR: OnceLock<Option<PathBuf>> = OnceLock::new();

/// Points the encoded-texture cache at a folder, or turns it off with `None`. The first call wins:
/// a build sets it once and every later build of the process reuses the same folder.
pub fn set_disk_cache_dir(dir: Option<PathBuf>) {
    let _ = DDS_DISK_DIR.set(dir);
}

/// The file an encoded texture of `key` is kept in, or `None` when the disk cache is off.
fn disk_path(key: u64) -> Option<PathBuf> {
    let dir = DDS_DISK_DIR.get()?.as_deref()?;
    Some(dir.join(format!("{key:016x}.dds")))
}

/// The cached DDS of `key`, when the folder carries one that is a DDS at all.
fn read_disk_cache(key: u64) -> Option<Vec<u8>> {
    let path = disk_path(key)?;
    let bytes = std::fs::read(path).ok()?;
    is_dds(&bytes).then_some(bytes)
}

/// Keeps the encoded texture of `key` for the next build. Best effort: a cache that cannot be
/// written costs a re-encode, never a failed build.
fn write_disk_cache(key: u64, dds: &[u8]) {
    let Some(path) = disk_path(key) else {
        return;
    };
    let Some(dir) = path.parent() else {
        return;
    };
    if std::fs::create_dir_all(dir).is_err() {
        return;
    }
    // Written beside the target and renamed over it, so a build that dies mid-write never leaves
    // a truncated texture that the next build would trust. Two threads may encode the same pixels
    // at once: each one writes its own file.
    static WRITES: AtomicU64 = AtomicU64::new(0);
    let turn = WRITES.fetch_add(1, Ordering::Relaxed);
    let temp = path.with_extension(format!("tmp{}_{turn}", std::process::id()));
    if std::fs::write(&temp, dds).is_err() {
        return;
    }
    if std::fs::rename(&temp, &path).is_err() {
        let _ = std::fs::remove_file(&temp);
    }
}

/// Encodes an RGBA8 image as a compressed DDS with a mip chain down to 1×1.
///
/// BC1/DXT1 when every pixel is opaque, BC3/DXT5 as soon as any pixel carries alpha: the tree
/// atlas and the billboards need the gradient, and a 1-bit BC1 alpha would cut them to a hard
/// silhouette.
pub fn encode_dds_rgba8_mipmapped(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>> {
    encode_mipmapped(width, height, rgba, None)
}

/// The atlas of alpha-tested foliage: a grid of `(columns, rows)` cells whose every mip keeps the
/// share of texels that pass the alpha test.
const COVERAGE_GRID: (u32, u32) = (crate::kn5::TREE_ATLAS_COLUMNS, crate::kn5::TREE_ATLAS_ROWS);

/// Alpha at which the vegetation material cuts a texel away.
const COVERAGE_CUT: usize = 128;

/// Scales the alpha of each cell of one mip so that as many of its texels pass the test as in the
/// full-size cell. Averaging alpha pushes a ragged crown under the cut and a distant wood goes bald.
fn keep_coverage(level: &mut [u8], width: u32, height: u32, targets: &[f32]) {
    let (columns, rows) = COVERAGE_GRID;
    let (cell_w, cell_h) = (width / columns, height / rows);
    if cell_w < 4 || cell_h < 4 {
        return;
    }
    for (index, &target) in targets.iter().enumerate() {
        let (column, row) = (index as u32 % columns, index as u32 / columns);
        let texels = || {
            (row * cell_h..(row + 1) * cell_h).flat_map(move |y| {
                (column * cell_w..(column + 1) * cell_w)
                    .map(move |x| ((y * width + x) * 4 + 3) as usize)
            })
        };
        let mut histogram = [0_u32; 256];
        for at in texels() {
            histogram[usize::from(level[at])] += 1;
        }
        // The alpha above which lies the share of texels the full cell keeps.
        let wanted = (target * (cell_w * cell_h) as f32).round() as u32;
        let mut kept = 0_u32;
        let Some(threshold) = (1..256).rev().find(|&alpha| {
            kept += histogram[alpha];
            kept >= wanted
        }) else {
            continue;
        };
        if wanted == 0 || threshold >= COVERAGE_CUT {
            continue;
        }
        let scale = (COVERAGE_CUT as f32 / threshold as f32).min(4.0);
        for at in texels() {
            level[at] = (f32::from(level[at]) * scale).ceil().min(255.0) as u8;
        }
    }
}

/// Share of the texels of each cell of the grid that pass the alpha test.
fn cell_coverage(rgba: &[u8], width: u32, height: u32) -> Vec<f32> {
    let (columns, rows) = COVERAGE_GRID;
    let (cell_w, cell_h) = (width / columns, height / rows);
    (0..columns * rows)
        .map(|index| {
            let (column, row) = (index % columns, index / columns);
            let kept = (row * cell_h..(row + 1) * cell_h)
                .flat_map(|y| (column * cell_w..(column + 1) * cell_w).map(move |x| (x, y)))
                .filter(|&(x, y)| {
                    usize::from(rgba[((y * width + x) * 4 + 3) as usize]) >= COVERAGE_CUT
                })
                .count();
            kept as f32 / (cell_w * cell_h).max(1) as f32
        })
        .collect()
}

fn encode_mipmapped(
    width: u32,
    height: u32,
    rgba: &[u8],
    coverage: Option<()>,
) -> Result<Vec<u8>> {
    let expected = (width as usize) * (height as usize) * 4;
    if width == 0 || height == 0 || rgba.len() != expected {
        return Err(AcFormatsError::InvalidKn5(format!(
            "DDS source buffer length {} != expected {} for {width}×{height}",
            rgba.len(),
            expected
        )));
    }
    let (width, height, rgba) = fit_to_dds_size(width, height, rgba);
    let format = if rgba
        .as_chunks::<4>()
        .0
        .iter()
        .any(|pixel| pixel[3] < 250)
    {
        texpresso::Format::Bc3
    } else {
        texpresso::Format::Bc1
    };

    let mut mips: Vec<(u32, u32, Vec<u8>)> = Vec::new();
    let mut level_w = width;
    let mut level_h = height;
    let mut level_rgba = rgba;
    let targets = coverage.map(|()| cell_coverage(&level_rgba, width, height));
    loop {
        let mut blocks = vec![0_u8; format.compressed_size(level_w as usize, level_h as usize)];
        // The next mip is averaged from the untouched alpha; only what is written is scaled.
        let scaled = targets.as_ref().filter(|_| level_w < width).map(|targets| {
            let mut level = level_rgba.clone();
            keep_coverage(&mut level, level_w, level_h, targets);
            level
        });
        format.compress(
            scaled.as_deref().unwrap_or(&level_rgba),
            level_w as usize,
            level_h as usize,
            encode_params(),
            &mut blocks,
        );
        mips.push((level_w, level_h, blocks));
        if level_w == 1 && level_h == 1 {
            break;
        }
        let next_w = (level_w / 2).max(1);
        let next_h = (level_h / 2).max(1);
        level_rgba = downsample_rgba(&level_rgba, level_w, level_h, next_w, next_h);
        level_w = next_w;
        level_h = next_h;
    }

    let top = &mips[0];
    let linear_size = top.2.len() as u32;
    let fourcc: &[u8; 4] = if format == texpresso::Format::Bc3 {
        b"DXT5"
    } else {
        b"DXT1"
    };
    let mut out = dds_header(width, height, mips.len() as u32, linear_size, fourcc);
    for (_, _, blocks) in &mips {
        out.extend_from_slice(blocks);
    }
    Ok(out)
}

/// Decodes a PNG or JPEG and returns it as a compressed DDS with mipmaps.
///
/// Bytes that already are a DDS are returned untouched, so the writer can call this on every
/// texture without caring where it came from.
pub fn encode_image_to_dds(bytes: &[u8]) -> Result<Vec<u8>> {
    encode_cached(bytes, None)
}

/// [`encode_image_to_dds`] for the texture called `name`: the tree atlas keeps the coverage of its
/// alpha-tested cells in every mip.
pub fn encode_texture_to_dds(name: &str, bytes: &[u8]) -> Result<Vec<u8>> {
    let atlas = name == crate::tree_atlas::TREE_ATLAS_TEXTURE;
    encode_cached(bytes, atlas.then_some(()))
}

fn encode_cached(bytes: &[u8], coverage: Option<()>) -> Result<Vec<u8>> {
    if is_dds(bytes) {
        return Ok(bytes.to_vec());
    }
    let key = bytes_cache_key(bytes);
    // The same pixels compressed another way are another file.
    let key = if coverage.is_some() { key ^ 0x00C0_7E6A_u64 } else { key };
    let cache = DDS_CACHE.get_or_init(|| Mutex::new(DdsCache::default()));
    if let Ok(guard) = cache.lock() {
        if let Some(hit) = guard.get(key) {
            return Ok(hit);
        }
    }
    // The same photo was compressed by an earlier build of this stage: the bytes are the ones
    // that build wrote.
    if let Some(dds) = read_disk_cache(key) {
        if let Ok(mut guard) = cache.lock() {
            guard.keep_after_second_miss(key, &dds);
        }
        return Ok(dds);
    }
    let (width, height, rgba) = decode_rgba(bytes)?;
    let dds = encode_mipmapped(width, height, &rgba, coverage)?;
    if let Ok(mut guard) = cache.lock() {
        guard.keep_after_second_miss(key, &dds);
    }
    write_disk_cache(key, &dds);
    Ok(dds)
}

/// Returns a copy of `scene` whose embedded textures are all DDS with mipmaps and whose material
/// bindings point at the new `.dds` names. The original scene is untouched: the preview keeps
/// serving PNG/JPEG that the browser can decode.
pub fn scene_with_dds_textures(scene: &Kn5Scene) -> Result<Kn5Scene> {
    let mut out = scene.clone();
    let mut renamed = Vec::with_capacity(out.textures.len());
    for texture in &mut out.textures {
        let data = encode_texture_to_dds(&texture.name, &texture.data)?;
        texture.data = data;
        let name = dds_name(&texture.name);
        renamed.push((texture.name.clone(), name.clone()));
        texture.name = name;
    }
    for material in &mut out.materials {
        for mapping in &mut material.texture_mappings {
            if let Some((_, new_name)) = renamed
                .iter()
                .find(|(old_name, _)| old_name == &mapping.texture_name)
            {
                mapping.texture_name = new_name.clone();
            }
        }
    }
    Ok(out)
}

/// `.png`/`.jpg`/`.jpeg` → `.dds`; any other name keeps its stem and gains `.dds`.
pub fn dds_name(name: &str) -> String {
    let stem = name
        .strip_suffix(".png")
        .or_else(|| name.strip_suffix(".jpg"))
        .or_else(|| name.strip_suffix(".jpeg"))
        .unwrap_or(name);
    format!("{stem}.dds")
}

fn dds_header(
    width: u32,
    height: u32,
    mipmaps: u32,
    linear_size: u32,
    fourcc: &[u8; 4],
) -> Vec<u8> {
    const DDSD_CAPS: u32 = 0x1;
    const DDSD_HEIGHT: u32 = 0x2;
    const DDSD_WIDTH: u32 = 0x4;
    const DDSD_PIXELFORMAT: u32 = 0x1000;
    const DDSD_MIPMAPCOUNT: u32 = 0x2_0000;
    const DDSD_LINEARSIZE: u32 = 0x8_0000;
    const DDPF_FOURCC: u32 = 0x4;
    const DDSCAPS_COMPLEX: u32 = 0x8;
    const DDSCAPS_TEXTURE: u32 = 0x1000;
    const DDSCAPS_MIPMAP: u32 = 0x40_0000;

    let mut out = Vec::with_capacity(128);
    out.extend_from_slice(b"DDS ");
    out.extend_from_slice(&124_u32.to_le_bytes());
    out.extend_from_slice(
        &(DDSD_CAPS
            | DDSD_HEIGHT
            | DDSD_WIDTH
            | DDSD_PIXELFORMAT
            | DDSD_MIPMAPCOUNT
            | DDSD_LINEARSIZE)
            .to_le_bytes(),
    );
    out.extend_from_slice(&height.to_le_bytes());
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&linear_size.to_le_bytes());
    out.extend_from_slice(&0_u32.to_le_bytes()); // depth
    out.extend_from_slice(&mipmaps.to_le_bytes());
    for _ in 0..11 {
        out.extend_from_slice(&0_u32.to_le_bytes());
    }
    out.extend_from_slice(&32_u32.to_le_bytes());
    out.extend_from_slice(&DDPF_FOURCC.to_le_bytes());
    out.extend_from_slice(fourcc);
    out.extend_from_slice(&[0_u8; 20]); // bit counts and masks
    out.extend_from_slice(&(DDSCAPS_TEXTURE | DDSCAPS_COMPLEX | DDSCAPS_MIPMAP).to_le_bytes());
    for _ in 0..4 {
        out.extend_from_slice(&0_u32.to_le_bytes());
    }
    out
}

/// Brings any image to dimensions with a clean mip chain. Power-of-two square textures (all the
/// procedural ones and every terrain tile) pass through untouched.
fn fit_to_dds_size(width: u32, height: u32, rgba: &[u8]) -> (u32, u32, Vec<u8>) {
    if width.is_power_of_two() && height.is_power_of_two() && width >= 4 && height >= 4 {
        return (width, height, rgba.to_vec());
    }
    let max_dim = width.max(height);
    let target = max_dim.next_power_of_two().clamp(4, 4096);
    let scale = f64::from(target) / f64::from(max_dim);
    let new_w = ((f64::from(width) * scale).round() as u32).max(4).next_power_of_two();
    let new_h = ((f64::from(height) * scale).round() as u32).max(4).next_power_of_two();
    (
        new_w,
        new_h,
        downsample_rgba(rgba, width, height, new_w, new_h),
    )
}

/// Box-filter downscale of an RGBA8 image, alpha included.
fn downsample_rgba(rgba: &[u8], src_w: u32, src_h: u32, dst_w: u32, dst_h: u32) -> Vec<u8> {
    let mut out = vec![0_u8; (dst_w * dst_h * 4) as usize];
    for y in 0..dst_h {
        let y0 = (y * src_h / dst_h).min(src_h - 1);
        let y1 = (((y + 1) * src_h) / dst_h).max(y0 + 1).min(src_h);
        for x in 0..dst_w {
            let x0 = (x * src_w / dst_w).min(src_w - 1);
            let x1 = (((x + 1) * src_w) / dst_w).max(x0 + 1).min(src_w);
            let mut sum = [0_u32; 4];
            let mut count = 0_u32;
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let base = ((sy * src_w + sx) * 4) as usize;
                    for channel in 0..4 {
                        sum[channel] += u32::from(rgba[base + channel]);
                    }
                    count += 1;
                }
            }
            let dest = ((y * dst_w + x) * 4) as usize;
            for channel in 0..4 {
                out[dest + channel] = (sum[channel] / count.max(1)) as u8;
            }
        }
    }
    out
}

/// Decodes a PNG or JPEG into `(width, height, RGBA8)`. The pipeline reads the aerial photos
/// with it to find where the woods are.
pub fn decode_image_rgba8(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    decode_rgba(bytes)
}

fn decode_rgba(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        decode_png_rgba(bytes)
    } else if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        decode_jpeg_rgba(bytes)
    } else if is_dds(bytes) {
        decode_dds_rgba8(bytes)
    } else {
        Err(AcFormatsError::Png(
            "texture is neither PNG, JPEG nor DDS".to_string(),
        ))
    }
}

fn decode_png_rgba(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    let mut decoder = png::Decoder::new(Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder
        .read_info()
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader
        .next_frame(&mut buffer)
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let data = &buffer[..info.buffer_size()];
    let rgba = match info.color_type {
        png::ColorType::Rgba => data.to_vec(),
        png::ColorType::Rgb => data
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[1], px[2], 255])
            .collect(),
        png::ColorType::Grayscale => data
            .iter()
            .flat_map(|&g| [g, g, g, 255])
            .collect(),
        png::ColorType::GrayscaleAlpha => data
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[0], px[0], px[1]])
            .collect(),
        other => {
            return Err(AcFormatsError::Png(format!(
                "unsupported PNG color type {other:?}"
            )))
        }
    };
    Ok((info.width, info.height, rgba))
}

fn decode_jpeg_rgba(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>)> {
    let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(bytes));
    let pixels = decoder
        .decode()
        .map_err(|error| AcFormatsError::Png(error.to_string()))?;
    let info = decoder
        .info()
        .ok_or_else(|| AcFormatsError::Png("JPEG without frame header".to_string()))?;
    let rgba = match info.pixel_format {
        jpeg_decoder::PixelFormat::L8 => pixels
            .iter()
            .flat_map(|&g| [g, g, g, 255])
            .collect(),
        jpeg_decoder::PixelFormat::RGB24 => pixels
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|px| [px[0], px[1], px[2], 255])
            .collect(),
        other => {
            return Err(AcFormatsError::Png(format!(
                "unsupported JPEG pixel format {other:?}"
            )))
        }
    };
    Ok((u32::from(info.width), u32::from(info.height), rgba))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dds_names_replace_the_source_extension() {
        assert_eq!(dds_name("grass.png"), "grass.dds");
        assert_eq!(dds_name("pnoa.jpg"), "pnoa.dds");
        assert_eq!(dds_name("terrain_r1c2"), "terrain_r1c2.dds");
    }

    /// The compression of a texture is kept under the cache folder, named by its content, and the
    /// next build reads the same bytes back instead of compressing them again.
    #[test]
    fn the_compressed_texture_is_cached_on_disk_by_content() {
        let dir = std::env::temp_dir().join(format!("tc_dds_cache_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        set_disk_cache_dir(Some(dir.clone()));

        let png = crate::kn5::generate_procedural_png(
            crate::kn5::ProceduralTextureKind::Asphalt,
            32,
        )
        .expect("procedural png");
        let dds = encode_image_to_dds(&png).expect("dds");
        let key = bytes_cache_key(&png);
        let path = dir.join(format!("{key:016x}.dds"));
        let written = std::fs::read(&path).expect("the texture is kept on disk");
        assert_eq!(written, dds, "the file holds the bytes the build wrote");
        assert!(is_dds(&written), "a DDS container");
        assert_eq!(
            encode_image_to_dds(&png).expect("dds"),
            dds,
            "the same texture compresses to the same bytes"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }
}
