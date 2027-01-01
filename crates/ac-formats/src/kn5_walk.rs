// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Full streaming walk of a Kunos `.kn5`, the sibling of [`crate::kn5_read`].
//!
//! [`crate::kn5_read`] hands out mesh positions and indices and nothing else, which is all the
//! exporter needs to check its own output. Looking at a track somebody else built needs the rest
//! of the file: the embedded textures and their pixel layout, the material table with its shader
//! and its texture bindings, the node tree with the transform each node accumulates from its
//! parents, and the per-mesh flags, LOD distances, layer and bounding sphere.
//!
//! The file is walked in one pass of bounded memory: a texture payload is only read when the sink
//! asks for it, one mesh's vertices are only decoded when the sink asks for them, and both buffers
//! are reused by the next texture or mesh. That is what lets a 1 GB track be measured without
//! loading it.
//!
//! The layout is the one of the format, and it is the one [`crate::kn5::write_kn5_to_writer`]
//! emits, field by field:
//!
//! ```text
//! "sc6969", i32 version            (a version above 5 carries one more i32)
//! i32 texture_count  × { i32 active, string name, i32 len, len bytes }
//! i32 material_count × { name, shader, u8 blend, u8 alpha_tested, i32 depth,
//!                        i32 prop_count × { string name, 10 × f32 },
//!                        i32 mapping_count × { string name, i32 slot, string texture } }
//! node                             (recursive, see [`walk_node`])
//! ```
//!
//! A node is `i32 class, string name, i32 child_count, u8 active`; a dummy (`class = 1`) then
//! carries its 4 × 4 `f32` transform, a mesh (`class = 2`) the three flags `castShadow`,
//! `isVisible` and `isTransparent`, its `44`-byte vertices, its `u16` indices, the material id,
//! the layer, the two LOD distances, the bounding sphere and the `isRenderable` byte.
//!
//! Nothing in a foreign file is trusted: a length or a count that cannot be what it says, a node
//! class this reader does not know (a skinned node, say) or an index past the vertex count ends
//! the walk of that file with a warning, and whatever was read before is returned.

use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::Path;

use crate::dds::{parse_dds_header, DdsFormat, DdsHeaderInfo};
use crate::{AcFormatsError, Result};

/// Bytes of one vertex record: position, normal, uv and tangent.
pub const KN5_VERTEX_BYTES: usize = 44;

/// Node class of a transform-only node.
pub const KN5_NODE_DUMMY: i32 = 1;

/// Node class of a triangle mesh.
pub const KN5_NODE_MESH: i32 = 2;

/// Deepest node nesting the walker accepts before calling the rest of the file lost.
const MAX_NODE_DEPTH: usize = 128;

/// Largest vertex, index or child count one node may declare.
const MAX_ELEMENTS: usize = 1 << 24;

/// Longest name a `.kn5` string may carry, which bounds what a corrupt length can allocate.
const MAX_STRING_BYTES: usize = 1 << 16;

/// Bytes of the head of a texture payload read to find out its pixel layout: a DDS header plus
/// the DX10 extension that names the format is the longest of them.
const TEXTURE_PEEK_BYTES: usize = crate::dds::DDS_HEADER_BYTES + 20;

/// Pixel layout of one embedded texture, as far as it can be told without decoding it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kn5TextureKind {
    /// A DDS surface, with the fields of its header.
    Dds(DdsHeaderInfo),
    /// A PNG image.
    Png { width: u32, height: u32 },
    /// A JPEG image, whose size is not read here.
    Jpeg,
    /// Anything else, kept by its byte length.
    Unknown,
}

impl Kn5TextureKind {
    /// Side of the image the shaders sample, or `None` when it is not known.
    pub fn size(&self) -> Option<(u32, u32)> {
        match self {
            Kn5TextureKind::Dds(header) => Some((header.width, header.height)),
            Kn5TextureKind::Png { width, height } => Some((*width, *height)),
            _ => None,
        }
    }

    /// Short label of the pixel layout (`BC1`, `BGRA8`, `PNG`...).
    pub fn label(&self) -> &'static str {
        match self {
            Kn5TextureKind::Dds(header) => header.format.label(),
            Kn5TextureKind::Png { .. } => "PNG",
            Kn5TextureKind::Jpeg => "JPEG",
            Kn5TextureKind::Unknown => "unknown",
        }
    }

    /// Blocks of 4×4 texels rather than one texel per element.
    pub fn is_block_compressed(&self) -> bool {
        matches!(self, Kn5TextureKind::Dds(header) if header.format.is_block_compressed())
    }

    /// File formats this walker can decode into RGBA.
    pub fn is_decodable(&self) -> bool {
        match self {
            Kn5TextureKind::Dds(header) => header.format.is_decodable(),
            Kn5TextureKind::Png { .. } | Kn5TextureKind::Jpeg => true,
            Kn5TextureKind::Unknown => false,
        }
    }

    /// The DDS format when the payload is a DDS surface.
    pub fn dds_format(&self) -> Option<DdsFormat> {
        match self {
            Kn5TextureKind::Dds(header) => Some(header.format),
            _ => None,
        }
    }
}

/// One entry of the texture table of a `.kn5`.
#[derive(Debug, Clone)]
pub struct Kn5TextureEntry {
    pub active: bool,
    pub name: String,
    /// Bytes of the payload as it sits in the file.
    pub bytes: usize,
    pub kind: Kn5TextureKind,
}

/// One texture binding of a material: which sampler it feeds and which texture it points at.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5TextureMapping {
    pub name: String,
    pub slot: i32,
    pub texture: String,
}

/// One shader uniform of a material: its ten floats, kept as they are so an unknown shader still
/// carries its values.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5ShaderProperty {
    pub name: String,
    pub values: [f32; 10],
}

impl Kn5ShaderProperty {
    /// The value a scalar uniform carries.
    pub fn scalar(&self) -> f32 {
        self.values[0]
    }
}

/// One entry of the material table.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5MaterialEntry {
    pub name: String,
    pub shader: String,
    /// Raw blend mode of the file: 0 opaque, 1 alpha blend, 2 alpha test of the older shaders.
    pub blend_mode: u8,
    pub alpha_tested: bool,
    pub depth_mode: i32,
    pub properties: Vec<Kn5ShaderProperty>,
    pub mappings: Vec<Kn5TextureMapping>,
}

impl Kn5MaterialEntry {
    /// A scalar uniform, when the material carries it.
    pub fn property(&self, name: &str) -> Option<f32> {
        self.properties
            .iter()
            .find(|property| property.name.eq_ignore_ascii_case(name))
            .map(Kn5ShaderProperty::scalar)
    }

    /// The texture bound to a sampler name (`txDiffuse`, `txNormal`...).
    pub fn texture(&self, sampler: &str) -> Option<&str> {
        self.mappings
            .iter()
            .find(|mapping| mapping.name.eq_ignore_ascii_case(sampler))
            .map(|mapping| mapping.texture.as_str())
    }

    /// The diffuse texture, which is the colour a mesh with this material shows.
    pub fn diffuse_texture(&self) -> Option<&str> {
        self.texture("txDiffuse").or_else(|| {
            self.mappings
                .iter()
                .find(|mapping| mapping.slot == 0)
                .map(|mapping| mapping.texture.as_str())
        })
    }

    /// Whether the material is drawn blended, which the node flag alone does not say.
    pub fn is_blended(&self) -> bool {
        self.blend_mode != 0
    }

    /// Alpha cut-out: the texel either is or is not there, so the surface still writes depth.
    pub fn is_alpha_cut(&self) -> bool {
        self.alpha_tested
            || self
                .property("ksAlphaRef")
                .is_some_and(|reference| reference > 0.0)
    }

    /// The shader draws vegetation: the game's tree shader or one of the alphatest variants of it.
    pub fn is_tree_shader(&self) -> bool {
        let shader = self.shader.to_ascii_lowercase();
        shader.contains("tree") || shader.contains("grass") || shader.contains("foliage")
    }
}

/// Header fields of a mesh node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kn5MeshEntry {
    pub cast_shadows: bool,
    pub is_visible: bool,
    pub is_transparent: bool,
    pub vertices: usize,
    pub indices: usize,
    pub material_id: i32,
    pub layer: i32,
    pub lod_in: f32,
    pub lod_out: f32,
    /// Bounding sphere as the file stores it: centre and radius.
    pub sphere_center: [f32; 3],
    pub sphere_radius: f32,
    pub is_renderable: bool,
}

impl Kn5MeshEntry {
    /// Triangles the mesh draws.
    pub fn triangles(&self) -> usize {
        self.indices / 3
    }
}

/// One node of the tree. A dummy node carries no mesh, a mesh node carries no children in the
/// files the exporter writes but may have them in a foreign one.
#[derive(Debug, Clone, PartialEq)]
pub struct Kn5NodeEntry {
    pub class: i32,
    pub name: String,
    pub active: bool,
    /// Transform of the node in the space of its parent, row-major with the translation in
    /// `[12..15]`, the layout of the file.
    pub local: [f32; 16],
    pub children: usize,
    pub mesh: Option<Kn5MeshEntry>,
}

/// The geometry of one mesh, borrowed for the length of the call that hands it over.
pub struct Kn5MeshVisit<'a> {
    pub name: &'a str,
    pub entry: &'a Kn5MeshEntry,
    pub material: Option<&'a Kn5MaterialEntry>,
    /// Transform from the node's own space to the file's, parents included.
    pub world: [f32; 16],
    pub positions: &'a [[f32; 3]],
    pub normals: &'a [[f32; 3]],
    pub uvs: &'a [[f32; 2]],
    pub indices: &'a [u32],
}

impl Kn5MeshVisit<'_> {
    /// Triangles of the mesh.
    pub fn triangles(&self) -> usize {
        self.indices.len() / 3
    }
}

/// What a walk has to be told about the file as it goes.
///
/// Every method has a default that ignores what it is given, so a sink that only wants geometry
/// skips the material table for free.
pub trait Kn5Sink {
    /// Version word and table sizes, before anything else.
    fn header(&mut self, _version: i32, _textures: usize, _materials: usize) {}

    /// One entry of the texture table.
    fn texture(&mut self, _index: usize, _texture: &Kn5TextureEntry) {}

    /// Whether the payload of this texture is needed; only then is it read.
    fn wants_texture_data(&mut self, _index: usize, _texture: &Kn5TextureEntry) -> bool {
        false
    }

    /// Payload of a texture whose [`Kn5Sink::wants_texture_data`] said yes.
    fn texture_data(&mut self, _index: usize, _texture: &Kn5TextureEntry, _bytes: &[u8]) {}

    /// One entry of the material table.
    fn material(&mut self, _index: usize, _material: &Kn5MaterialEntry) {}

    /// One node, after its own body and before its children.
    fn node(&mut self, _node: &Kn5NodeEntry, _world: &[f32; 16], _depth: usize) {}

    /// Whether the vertices of this mesh are needed; only then are they decoded.
    ///
    /// The entry given here is a preview: it carries the vertex count and the flags, which the file
    /// stores before the geometry, but the index count is still zero because it comes after it.
    /// Decide on `entry.vertices`.
    fn wants_geometry(&mut self, _name: &str, _entry: &Kn5MeshEntry) -> bool {
        false
    }

    /// The geometry of a mesh whose [`Kn5Sink::wants_geometry`] said yes.
    fn mesh(&mut self, _mesh: &Kn5MeshVisit<'_>) {}
}

/// What one walk of a `.kn5` read.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Kn5WalkStats {
    pub version: i32,
    pub textures: usize,
    pub materials: usize,
    pub nodes: usize,
    pub mesh_nodes: usize,
    pub vertices: u64,
    pub triangles: u64,
    /// Payload bytes of the texture table.
    pub texture_bytes: u64,
    /// Bytes of the whole file.
    pub file_bytes: u64,
    /// Warnings raised while reading; the walk kept going after each of them unless it also says
    /// it stopped.
    pub warnings: Vec<String>,
    /// Set when the rest of the file could not be read, so the numbers above are partial.
    pub stopped: Option<String>,
}

/// Walks the `.kn5` at `path`.
pub fn walk_kn5_file(path: &Path, sink: &mut impl Kn5Sink) -> Result<Kn5WalkStats> {
    let file = File::open(path)?;
    let bytes = file.metadata()?.len();
    let mut stats = walk_kn5_reader(BufReader::with_capacity(1 << 20, file), sink)?;
    stats.file_bytes = bytes;
    Ok(stats)
}

/// Walks a `.kn5` already in memory or on any reader, which is what the tests use.
pub fn walk_kn5_reader<R: Read + Seek>(
    reader: R,
    sink: &mut impl Kn5Sink,
) -> Result<Kn5WalkStats> {
    let mut walk = Walk {
        cursor: Cursor { inner: reader, pos: 0 },
        stats: Kn5WalkStats::default(),
        materials: Vec::new(),
        scratch: Scratch::default(),
    };
    walk.run(sink)?;
    Ok(walk.stats)
}

/// Position in the stream plus the little-endian primitives the format is made of.
struct Cursor<R> {
    inner: R,
    pos: u64,
}

impl<R: Read + Seek> Cursor<R> {
    fn read_exact(&mut self, buf: &mut [u8]) -> Result<()> {
        self.inner.read_exact(buf).map_err(|error| {
            AcFormatsError::InvalidKn5(format!("ends at byte {}: {error}", self.pos))
        })?;
        self.pos += buf.len() as u64;
        Ok(())
    }

    /// Reads up to `len` bytes into `buf`, for a peek that must not fail on a short file.
    fn read_up_to(&mut self, len: usize) -> Result<Vec<u8>> {
        let mut buf = vec![0u8; len];
        let mut filled = 0;
        while filled < len {
            match self.inner.read(&mut buf[filled..])? {
                0 => break,
                n => filled += n,
            }
        }
        self.pos += filled as u64;
        buf.truncate(filled);
        Ok(buf)
    }

    fn reset(&mut self, start: u64) -> Result<()> {
        self.inner.seek(SeekFrom::Start(start))?;
        self.pos = start;
        Ok(())
    }

    fn skip(&mut self, bytes: u64) -> Result<()> {
        let offset = i64::try_from(bytes).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("{} bytes to skip is out of range", bytes))
        })?;
        self.inner.seek(SeekFrom::Current(offset)).map_err(|error| {
            AcFormatsError::InvalidKn5(format!(
                "cannot skip {bytes} bytes at {}: {error}",
                self.pos
            ))
        })?;
        self.pos += bytes;
        Ok(())
    }

    fn u8(&mut self) -> Result<u8> {
        let mut buf = [0u8; 1];
        self.read_exact(&mut buf)?;
        Ok(buf[0])
    }

    fn i32(&mut self) -> Result<i32> {
        let mut buf = [0u8; 4];
        self.read_exact(&mut buf)?;
        Ok(i32::from_le_bytes(buf))
    }

    fn f32(&mut self) -> Result<f32> {
        let mut buf = [0u8; 4];
        self.read_exact(&mut buf)?;
        Ok(f32::from_le_bytes(buf))
    }

    fn matrix(&mut self) -> Result<[f32; 16]> {
        let mut out = [0.0_f32; 16];
        for value in &mut out {
            *value = self.f32()?;
        }
        Ok(out)
    }

    /// A length-prefixed name.
    fn string(&mut self) -> Result<String> {
        let len = self.i32()?;
        let len = usize::try_from(len).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("string of {len} bytes at byte {}", self.pos - 4))
        })?;
        if len > MAX_STRING_BYTES {
            return Err(AcFormatsError::InvalidKn5(format!(
                "string of {len} bytes at byte {} is not a name",
                self.pos - 4
            )));
        }
        let mut buf = vec![0u8; len];
        self.read_exact(&mut buf)?;
        Ok(String::from_utf8_lossy(&buf).into_owned())
    }

    /// A non-negative count of the elements of one mesh or one node.
    fn count(&mut self, what: &str) -> Result<usize> {
        let count = self.i32()?;
        let count = usize::try_from(count).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("{what} count {count} at byte {}", self.pos - 4))
        })?;
        if count > MAX_ELEMENTS {
            return Err(AcFormatsError::InvalidKn5(format!(
                "{what} count {count} at byte {} is out of range",
                self.pos - 4
            )));
        }
        Ok(count)
    }
}

/// Buffers reused by every texture and every mesh of a file.
#[derive(Default)]
struct Scratch {
    texture: Vec<u8>,
    vertices: Vec<u8>,
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    index_bytes: Vec<u8>,
    indices: Vec<u32>,
}

struct Walk<R> {
    cursor: Cursor<R>,
    stats: Kn5WalkStats,
    materials: Vec<Kn5MaterialEntry>,
    scratch: Scratch,
}

impl<R: Read + Seek> Walk<R> {
    fn run(&mut self, sink: &mut impl Kn5Sink) -> Result<()> {
        self.cursor.pos = 0;
        let mut magic = [0u8; 6];
        self.cursor.read_exact(&mut magic)?;
        if &magic != crate::kn5::KN5_MAGIC {
            return Err(AcFormatsError::InvalidKn5(format!(
                "header {:?} is not '{}'",
                String::from_utf8_lossy(&magic),
                String::from_utf8_lossy(crate::kn5::KN5_MAGIC)
            )));
        }
        let version = self.cursor.i32()?;
        if version > crate::kn5::KN5_VERSION {
            // Versions above 5 carry one more word before the tables.
            self.cursor.skip(4)?;
        }
        self.stats.version = version;
        let textures = self.cursor.count("texture")?;
        self.stats.textures = textures;
        // The material count comes after the payloads, so the header callback is sent once it is
        // known; the texture count is already exact at that point.
        let mut texture_entries = Vec::with_capacity(textures);
        for index in 0..textures {
            let entry = self.read_texture_header()?;
            let payload_start = self.cursor.pos;
            if sink.wants_texture_data(index, &entry) {
                self.scratch.texture.clear();
                self.scratch.texture.resize(entry.bytes, 0);
                self.cursor.read_exact(&mut self.scratch.texture)?;
                sink.texture_data(index, &entry, &self.scratch.texture);
            } else {
                self.cursor.reset(payload_start)?;
                self.cursor.skip(entry.bytes as u64)?;
            }
            self.stats.texture_bytes += entry.bytes as u64;
            sink.texture(index, &entry);
            texture_entries.push(entry);
        }
        let materials = self.cursor.count("material")?;
        self.stats.materials = materials;
        sink.header(version, textures, materials);
        for index in 0..materials {
            let material = self.read_material()?;
            sink.material(index, &material);
            self.materials.push(material);
        }
        self.walk_node(0, &IDENTITY, sink)?;
        self.materials.clear();
        Ok(())
    }

    /// Reads the head of a texture payload, finds out its layout and returns to the start of it.
    ///
    /// A DDS header is 128 bytes and a PNG IHDR ends before byte 33, so a short peek is enough to
    /// know the layout of the surface without holding megabytes of pixels.
    fn read_texture_header(&mut self) -> Result<Kn5TextureEntry> {
        let active = self.cursor.i32()? != 0;
        let name = self.cursor.string()?;
        let bytes = self.cursor.i32()?;
        let bytes = usize::try_from(bytes).map_err(|_| {
            AcFormatsError::InvalidKn5(format!(
                "texture '{name}' of {bytes} bytes at byte {}",
                self.cursor.pos - 4
            ))
        })?;
        let start = self.cursor.pos;
        let peek = self.cursor.read_up_to(bytes.min(TEXTURE_PEEK_BYTES))?;
        let kind = texture_kind(&peek);
        self.cursor.reset(start)?;
        Ok(Kn5TextureEntry {
            active,
            name,
            bytes,
            kind,
        })
    }

    fn read_material(&mut self) -> Result<Kn5MaterialEntry> {
        let name = self.cursor.string()?;
        let shader = self.cursor.string()?;
        let blend_mode = self.cursor.u8()?;
        let alpha_tested = self.cursor.u8()? != 0;
        let depth_mode = self.cursor.i32()?;
        let property_count = self.cursor.count("material property")?;
        let mut properties = Vec::with_capacity(property_count);
        for _ in 0..property_count {
            let name = self.cursor.string()?;
            let mut values = [0.0_f32; 10];
            for value in &mut values {
                *value = self.cursor.f32()?;
            }
            properties.push(Kn5ShaderProperty { name, values });
        }
        let mapping_count = self.cursor.count("texture mapping")?;
        let mut mappings = Vec::with_capacity(mapping_count);
        for _ in 0..mapping_count {
            let name = self.cursor.string()?;
            let slot = self.cursor.i32()?;
            let texture = self.cursor.string()?;
            mappings.push(Kn5TextureMapping {
                name,
                slot,
                texture,
            });
        }
        Ok(Kn5MaterialEntry {
            name,
            shader,
            blend_mode,
            alpha_tested,
            depth_mode,
            properties,
            mappings,
        })
    }

    /// Walks one node and its children, handing the sink each node with the transform its parents
    /// accumulated.
    fn walk_node(
        &mut self,
        depth: usize,
        parent: &[f32; 16],
        sink: &mut impl Kn5Sink,
    ) -> Result<()> {
        if depth > MAX_NODE_DEPTH {
            let message = format!(
                "node tree deeper than {MAX_NODE_DEPTH} levels at byte {}",
                self.cursor.pos
            );
            self.stats.stopped = Some(message.clone());
            self.stats.warnings.push(message);
            return Ok(());
        }
        let class = self.cursor.i32()?;
        let name = self.cursor.string()?;
        let children = self.cursor.count("child")?;
        let active = self.cursor.u8()? != 0;
        let mut mesh = None;
        let local = match class {
            KN5_NODE_DUMMY => self.cursor.matrix()?,
            // A mesh node carries no transform of its own: it sits where its parent puts it.
            KN5_NODE_MESH => {
                let (entry, _) = self.read_mesh(&name, parent, sink)?;
                mesh = Some(entry);
                IDENTITY
            }
            other => {
                let message = format!(
                    "node '{name}' has class {other} at byte {}, which this reader does not know; \
                     the rest of the file was not read",
                    self.cursor.pos
                );
                self.stats.stopped = Some(message.clone());
                self.stats.warnings.push(message);
                return Ok(());
            }
        };
        let world = multiply(parent, &local);
        self.stats.nodes += 1;
        let entry = Kn5NodeEntry {
            class,
            name,
            active,
            local,
            children,
            mesh,
        };
        sink.node(&entry, &world, depth);
        for _ in 0..children {
            self.walk_node(depth + 1, &world, sink)?;
            if self.stats.stopped.is_some() {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Reads the body of a mesh node, decodes its geometry when the sink asks for it, and hands it
    /// over.
    fn read_mesh(
        &mut self,
        name: &str,
        parent: &[f32; 16],
        sink: &mut impl Kn5Sink,
    ) -> Result<(Kn5MeshEntry, [f32; 16])> {
        let cast_shadows = self.cursor.u8()? != 0;
        let is_visible = self.cursor.u8()? != 0;
        let is_transparent = self.cursor.u8()? != 0;
        let vertices = self.cursor.count("vertex")?;
        let entry_probe = Kn5MeshEntry {
            cast_shadows,
            is_visible,
            is_transparent,
            vertices,
            indices: 0,
            material_id: 0,
            layer: 0,
            lod_in: 0.0,
            lod_out: 0.0,
            sphere_center: [0.0; 3],
            sphere_radius: 0.0,
            is_renderable: true,
        };
        let wanted = sink.wants_geometry(name, &entry_probe);

        let vertex_start = self.cursor.pos;
        if wanted {
            self.scratch.vertices.clear();
            self.scratch.vertices.resize(vertices * KN5_VERTEX_BYTES, 0);
            self.cursor.read_exact(&mut self.scratch.vertices)?;
        } else {
            self.cursor.reset(vertex_start)?;
            self.cursor.skip((vertices * KN5_VERTEX_BYTES) as u64)?;
        }
        let index_count = self.cursor.count("index")?;
        let indices_start = self.cursor.pos;
        if wanted {
            self.scratch.index_bytes.clear();
            self.scratch.index_bytes.resize(index_count * 2, 0);
            self.cursor.read_exact(&mut self.scratch.index_bytes)?;
        } else {
            self.cursor.reset(indices_start)?;
            self.cursor.skip((index_count * 2) as u64)?;
        }
        let material_id = self.cursor.i32()?;
        let layer = self.cursor.i32()?;
        let lod_in = self.cursor.f32()?;
        let lod_out = self.cursor.f32()?;
        let mut sphere_center = [0.0_f32; 3];
        for value in &mut sphere_center {
            *value = self.cursor.f32()?;
        }
        let sphere_radius = self.cursor.f32()?;
        let is_renderable = self.cursor.u8()? != 0;
        let entry = Kn5MeshEntry {
            vertices,
            indices: index_count,
            material_id,
            layer,
            lod_in,
            lod_out,
            sphere_center,
            sphere_radius,
            is_renderable,
            ..entry_probe
        };
        self.stats.mesh_nodes += 1;
        self.stats.vertices += vertices as u64;
        self.stats.triangles += (index_count / 3) as u64;
        if !wanted {
            return Ok((entry, IDENTITY));
        }

        // The geometry is decoded from the raw record, so a mesh whose indices point outside its
        // vertices can still be described: it is dropped from the drawing instead.
        self.scratch.positions.clear();
        self.scratch.normals.clear();
        self.scratch.uvs.clear();
        for vertex in self.scratch.vertices.chunks_exact(KN5_VERTEX_BYTES) {
            let at = |offset: usize| {
                f32::from_le_bytes([
                    vertex[offset],
                    vertex[offset + 1],
                    vertex[offset + 2],
                    vertex[offset + 3],
                ])
            };
            self.scratch.positions.push([at(0), at(4), at(8)]);
            self.scratch.normals.push([at(12), at(16), at(20)]);
            self.scratch.uvs.push([at(24), at(28)]);
        }
        self.scratch.indices.clear();
        let mut broken_index = false;
        for pair in self.scratch.index_bytes.chunks_exact(2) {
            let index = u16::from_le_bytes([pair[0], pair[1]]);
            if index as usize >= vertices {
                broken_index = true;
                break;
            }
            self.scratch.indices.push(u32::from(index));
        }
        if broken_index {
            self.stats.warnings.push(format!(
                "mesh '{name}' has an index past its {vertices} vertices; its geometry was not read"
            ));
            return Ok((entry, IDENTITY));
        }
        let material = usize::try_from(material_id)
            .ok()
            .and_then(|index| self.materials.get(index));
        let visit = Kn5MeshVisit {
            name,
            entry: &entry,
            material,
            world: *parent,
            positions: &self.scratch.positions,
            normals: &self.scratch.normals,
            uvs: &self.scratch.uvs,
            indices: &self.scratch.indices,
        };
        sink.mesh(&visit);
        Ok((entry, IDENTITY))
    }
}

/// Finds out the layout of a texture payload from its first bytes.
fn texture_kind(head: &[u8]) -> Kn5TextureKind {
    if head.starts_with(b"DDS ") {
        return match parse_dds_header(head) {
            Ok(header) => Kn5TextureKind::Dds(header),
            Err(_) => Kn5TextureKind::Unknown,
        };
    }
    if head.starts_with(b"\x89PNG\r\n\x1a\n") && head.len() >= 24 {
        let width = u32::from_be_bytes([head[16], head[17], head[18], head[19]]);
        let height = u32::from_be_bytes([head[20], head[21], head[22], head[23]]);
        return Kn5TextureKind::Png { width, height };
    }
    if head.starts_with(&[0xFF, 0xD8, 0xFF]) {
        return Kn5TextureKind::Jpeg;
    }
    Kn5TextureKind::Unknown
}

/// The identity transform of the format: row-major, translation in `[12..15]`.
pub const IDENTITY: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

/// `a * b` in the row-major convention of the file, so `b` is applied before `a`.
pub fn multiply(a: &[f32; 16], b: &[f32; 16]) -> [f32; 16] {
    let mut out = [0.0_f32; 16];
    for row in 0..4 {
        for column in 0..4 {
            let mut sum = 0.0_f32;
            for k in 0..4 {
                sum += a[row * 4 + k] * b[k * 4 + column];
            }
            out[row * 4 + column] = sum;
        }
    }
    out
}

/// Applies a transform to a point: `p * m` with the translation of the fourth row-column.
pub fn transform_point(m: &[f32; 16], p: [f32; 3]) -> [f32; 3] {
    [
        p[0] * m[0] + p[1] * m[4] + p[2] * m[8] + m[12],
        p[0] * m[1] + p[1] * m[5] + p[2] * m[9] + m[13],
        p[0] * m[2] + p[1] * m[6] + p[2] * m[10] + m[14],
    ]
}

/// Applies the rotation and scale of a transform to a direction.
pub fn transform_direction(m: &[f32; 16], d: [f32; 3]) -> [f32; 3] {
    [
        d[0] * m[0] + d[1] * m[4] + d[2] * m[8],
        d[0] * m[1] + d[1] * m[5] + d[2] * m[9],
        d[0] * m[2] + d[1] * m[6] + d[2] * m[10],
    ]
}
