// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Streaming reader for Kunos `.kn5` files, the counterpart of the writer in [`crate::kn5`].
//!
//! Only the node tree's mesh geometry is decoded: the embedded textures and the material table
//! are seeked over, and one mesh's vertices are held only while its node is visited, so a track of
//! several hundred megabytes is walked in constant memory.
//!
//! Two walks are offered. [`visit_kn5_meshes`] hands over position and indices only, which is what
//! a consumer that measures the geometry needs; [`visit_kn5_meshes_with_uv`] also hands the
//! texture coordinates, which is how a consumer tells apart two plates sharing one merged mesh
//! (every sign face of a track lives in the same atlas-textured node, and the atlas cell is the
//! only thing that says which sign a triangle is).
//!
//! The layout read here is the one [`crate::kn5::write_kn5_to_writer`] emits, field by field:
//!
//! ```text
//! "sc6969", i32 version            (a version above 5 carries one more i32)
//! i32 texture_count  × { i32 active, string name, i32 len, len bytes }
//! i32 material_count × { name, shader, u8 blend, u8 alpha_tested, i32 depth,
//!                        i32 prop_count × { string name, 10 × f32 },
//!                        i32 mapping_count × { string name, i32 slot, string texture } }
//! node                             (recursive, see [`read_node`])
//! ```
//!
//! A node is `i32 class, string name, i32 child_count, u8 active`; a dummy (`class = 1`) then
//! carries its 4 × 4 `f32` transform, a mesh (`class = 2`) the three flags `castShadow`,
//! `isVisible` and `isTransparent`, its `44`-byte vertices `[pos3, normal3, uv2, tangent3]`, its
//! `u16` indices, the material id, layer, the two LOD distances, the bounding sphere and the
//! `isRenderable` byte. Children follow the body of either kind.

use std::fs::File;
use std::io::{BufReader, Read, Seek};
use std::path::Path;

use crate::{AcFormatsError, Result};

/// Bytes of one `.kn5` vertex record: position, normal, uv and tangent.
pub const KN5_VERTEX_BYTES: usize = 44;

/// Deepest node nesting the reader accepts before calling the file corrupt.
const MAX_NODE_DEPTH: usize = 128;

/// Largest vertex or index count the reader accepts in one mesh, to bound an allocation a corrupt
/// header could ask for.
const MAX_MESH_ELEMENTS: usize = 1 << 24;

/// Read buffer the walk keeps over the file.
const READ_BUFFER_BYTES: usize = 1 << 20;

/// What one pass over a `.kn5` node tree found.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Kn5ReadStats {
    /// Mesh nodes in the file, whatever their name.
    pub mesh_nodes: usize,
    /// Mesh nodes the name filter accepted, whose geometry was handed to the callback.
    pub visited_meshes: usize,
    /// Vertices of the visited meshes.
    pub vertices: usize,
    /// Triangles of the visited meshes.
    pub triangles: usize,
}

/// What a walk over a `.kn5` node tree reports.
///
/// A mesh whose geometry is not wanted is stepped over with a seek instead of being decoded, so a
/// pass over a track file whose only interest is the object names stays in constant memory.
pub trait Kn5Visitor {
    /// Whether the geometry of the mesh called `name` is worth decoding.
    fn wants_mesh(&mut self, name: &str) -> bool;
    /// Geometry of a mesh [`Kn5Visitor::wants_mesh`] accepted, borrowed while the node is visited.
    fn mesh(&mut self, name: &str, positions: &[[f32; 3]], indices: &[u32]) -> Result<()>;
    /// A dummy node: its name and its 4 × 4 transform, row-major, translation in the last row.
    fn dummy(&mut self, name: &str, transform: [f32; 16]);
    /// Whether the texture coordinates of wanted meshes should be decoded too.
    fn wants_uv(&self) -> bool {
        false
    }
    /// Geometry of a wanted mesh with its texture coordinates when [`Kn5Visitor::wants_uv`] is
    /// true (`None` otherwise). Defaults to [`Kn5Visitor::mesh`].
    fn mesh_uv(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        _uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) -> Result<()> {
        self.mesh(name, positions, indices)
    }
}

/// Reads the node tree of the `.kn5` at `path`, handing it node by node to `visitor`.
pub fn visit_kn5<V: Kn5Visitor>(path: &Path, visitor: &mut V) -> Result<Kn5ReadStats> {
    let file = File::open(path)?;
    visit_kn5_from(file, visitor)
}

/// [`visit_kn5`] with the file read ahead on a background thread
/// ([`crate::read_ahead::ReadAhead`]), so the disk keeps reading while the meshes are decoded:
/// the walk to use over a whole track, where nearly every byte of geometry is wanted.
pub fn visit_kn5_read_ahead<V: Kn5Visitor>(path: &Path, visitor: &mut V) -> Result<Kn5ReadStats> {
    let file = crate::read_ahead::ReadAhead::open(path)?;
    visit_kn5_from(file, visitor)
}

/// [`visit_kn5`] over any reader, which is what lets a caller read a `.kn5` already in memory.
/// The reader is buffered here, so a raw file is the right thing to pass.
pub fn visit_kn5_from<R, V>(reader: R, visitor: &mut V) -> Result<Kn5ReadStats>
where
    R: Read + Seek,
    V: Kn5Visitor,
{
    let mut cursor = Cursor {
        inner: BufReader::with_capacity(READ_BUFFER_BYTES, reader),
        pos: 0,
    };
    read_header(&mut cursor)?;
    skip_textures(&mut cursor)?;
    skip_materials(&mut cursor)?;
    let mut stats = Kn5ReadStats::default();
    let mut scratch = MeshScratch::default();
    read_node(&mut cursor, 0, visitor, &mut scratch, &mut stats)?;
    Ok(stats)
}

/// Reads the node tree of the `.kn5` at `path`, handing the geometry of every mesh whose name
/// `wanted` accepts to `on_mesh` as `(name, positions, indices)`.
///
/// The positions and indices are borrowed from a buffer that is reused mesh by mesh, so the
/// callback has to copy what it needs to keep. Nothing else of the file is decoded.
pub fn visit_kn5_meshes<W, F>(path: &Path, wanted: W, mut on_mesh: F) -> Result<Kn5ReadStats>
where
    W: FnMut(&str) -> bool,
    F: FnMut(&str, &[[f32; 3]], &[u32]) -> Result<()>,
{
    let file = File::open(path)?;
    visit_meshes_from(
        file,
        wanted,
        false,
        |name, positions, _uvs, indices| on_mesh(name, positions, indices),
    )
}

/// [`visit_kn5_meshes`] with the texture coordinates of every vertex, handed to `on_mesh` as
/// `(name, positions, uvs, indices)`.
pub fn visit_kn5_meshes_with_uv<W, F>(path: &Path, wanted: W, mut on_mesh: F) -> Result<Kn5ReadStats>
where
    W: FnMut(&str) -> bool,
    F: FnMut(&str, &[[f32; 3]], &[[f32; 2]], &[u32]) -> Result<()>,
{
    let file = File::open(path)?;
    visit_meshes_from(
        file,
        wanted,
        true,
        |name, positions, uvs, indices| {
            on_mesh(name, positions, uvs.unwrap_or(&[]), indices)
        },
    )
}

/// [`visit_kn5_meshes`] over any reader, which is what lets a caller read a `.kn5` already in
/// memory without a temporary file.
pub fn visit_kn5_meshes_from<R, W, F>(reader: R, wanted: W, mut on_mesh: F) -> Result<Kn5ReadStats>
where
    R: Read + Seek,
    W: FnMut(&str) -> bool,
    F: FnMut(&str, &[[f32; 3]], &[u32]) -> Result<()>,
{
    visit_meshes_from(reader, wanted, false, move |name, positions, _uvs, indices| {
        on_mesh(name, positions, indices)
    })
}

/// The walk both closure entry points share: `keep_uv` decides whether the texture coordinates
/// are decoded or merely skipped over.
fn visit_meshes_from<R, W, F>(reader: R, wanted: W, keep_uv: bool, on_mesh: F) -> Result<Kn5ReadStats>
where
    R: Read + Seek,
    W: FnMut(&str) -> bool,
    F: FnMut(&str, &[[f32; 3]], Option<&[[f32; 2]]>, &[u32]) -> Result<()>,
{
    let mut adapter = MeshOnlyVisitor {
        wanted,
        keep_uv,
        on_mesh,
    };
    visit_kn5_from(reader, &mut adapter)
}

/// Several [`Kn5Visitor`]s fed by one walk over a file.
///
/// Each visitor sees exactly what a walk of its own would show it: the meshes it asks for, in file
/// order, with the texture coordinates only when it wants them, and every dummy. The file is read
/// once whatever the number of visitors, which is what makes several checks over a track of
/// hundreds of megabytes cost one read of it.
pub struct Kn5Fanout<'a, 'v> {
    visitors: &'a mut [&'v mut dyn Kn5Visitor],
    /// Which visitors asked for the mesh being read.
    wanted: Vec<bool>,
}

impl<'a, 'v> Kn5Fanout<'a, 'v> {
    pub fn new(visitors: &'a mut [&'v mut dyn Kn5Visitor]) -> Self {
        let wanted = vec![false; visitors.len()];
        Self { visitors, wanted }
    }
}

impl Kn5Visitor for Kn5Fanout<'_, '_> {
    fn wants_mesh(&mut self, name: &str) -> bool {
        // Every visitor is asked, even once one has said yes: some count the meshes they see.
        let mut any = false;
        for (visitor, wanted) in self.visitors.iter_mut().zip(self.wanted.iter_mut()) {
            *wanted = visitor.wants_mesh(name);
            any |= *wanted;
        }
        any
    }

    fn mesh(&mut self, name: &str, positions: &[[f32; 3]], indices: &[u32]) -> Result<()> {
        self.mesh_uv(name, positions, None, indices)
    }

    fn dummy(&mut self, name: &str, transform: [f32; 16]) {
        for visitor in self.visitors.iter_mut() {
            visitor.dummy(name, transform);
        }
    }

    fn wants_uv(&self) -> bool {
        self.visitors
            .iter()
            .zip(&self.wanted)
            .any(|(visitor, wanted)| *wanted && visitor.wants_uv())
    }

    fn mesh_uv(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) -> Result<()> {
        for (visitor, wanted) in self.visitors.iter_mut().zip(&self.wanted) {
            if !*wanted {
                continue;
            }
            let own_uvs = if visitor.wants_uv() { uvs } else { None };
            visitor.mesh_uv(name, positions, own_uvs, indices)?;
        }
        Ok(())
    }
}

/// [`Kn5Visitor`] that only cares about meshes, the shape of [`visit_kn5_meshes`].
struct MeshOnlyVisitor<W, F> {
    wanted: W,
    keep_uv: bool,
    on_mesh: F,
}

impl<W, F> Kn5Visitor for MeshOnlyVisitor<W, F>
where
    W: FnMut(&str) -> bool,
    F: FnMut(&str, &[[f32; 3]], Option<&[[f32; 2]]>, &[u32]) -> Result<()>,
{
    fn wants_mesh(&mut self, name: &str) -> bool {
        (self.wanted)(name)
    }

    fn mesh(&mut self, name: &str, positions: &[[f32; 3]], indices: &[u32]) -> Result<()> {
        (self.on_mesh)(name, positions, None, indices)
    }

    fn dummy(&mut self, _name: &str, _transform: [f32; 16]) {}

    fn wants_uv(&self) -> bool {
        self.keep_uv
    }

    fn mesh_uv(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) -> Result<()> {
        (self.on_mesh)(name, positions, uvs, indices)
    }
}

/// Position in the stream plus the little-endian primitives the format is made of.
struct Cursor<R> {
    inner: BufReader<R>,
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

    fn skip(&mut self, bytes: u64) -> Result<()> {
        let offset = i64::try_from(bytes).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("{} bytes to skip is out of range", bytes))
        })?;
        // `seek_relative` stays inside the read buffer when it can. A plain seek through a
        // `BufReader` throws the whole buffer away, and the file is full of small fields to step
        // over (a bounding sphere per mesh, every material property): a seek for each of them
        // re-read the same megabyte thousands of times.
        self.inner.seek_relative(offset).map_err(|error| {
            AcFormatsError::InvalidKn5(format!("cannot skip {bytes} bytes at {}: {error}", self.pos))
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

    /// A length-prefixed name. Every string in a `.kn5` is short (a node, material or texture
    /// name), so an implausible length is a corrupt header rather than a name to allocate.
    fn string(&mut self) -> Result<String> {
        let len = self.i32()?;
        let len = usize::try_from(len).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("string of {len} bytes at byte {}", self.pos - 4))
        })?;
        if len > u16::MAX as usize {
            return Err(AcFormatsError::InvalidKn5(format!(
                "string of {len} bytes at byte {} is not a name",
                self.pos - 4
            )));
        }
        let mut buf = vec![0u8; len];
        self.read_exact(&mut buf)?;
        Ok(String::from_utf8_lossy(&buf).into_owned())
    }

    /// A non-negative element count, checked against what one mesh may hold.
    fn element_count(&mut self, what: &str) -> Result<usize> {
        let count = self.i32()?;
        let count = usize::try_from(count).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("{what} count {count} at byte {}", self.pos - 4))
        })?;
        if count > MAX_MESH_ELEMENTS {
            return Err(AcFormatsError::InvalidKn5(format!(
                "{what} count {count} at byte {} is out of range",
                self.pos - 4
            )));
        }
        Ok(count)
    }
}

fn read_header<R: Read + Seek>(cursor: &mut Cursor<R>) -> Result<()> {
    let mut magic = [0u8; 6];
    cursor.read_exact(&mut magic)?;
    if &magic != crate::kn5::KN5_MAGIC {
        return Err(AcFormatsError::InvalidKn5(format!(
            "header {:?} is not '{}'",
            String::from_utf8_lossy(&magic),
            String::from_utf8_lossy(crate::kn5::KN5_MAGIC)
        )));
    }
    let version = cursor.i32()?;
    if version > crate::kn5::KN5_VERSION {
        // Versions above 5 carry one extra word the writer never emits; AC itself only reads the
        // node tree after skipping it.
        cursor.skip(4)?;
    }
    Ok(())
}

fn skip_textures<R: Read + Seek>(cursor: &mut Cursor<R>) -> Result<()> {
    let count = cursor.element_count("texture")?;
    for _ in 0..count {
        let _active = cursor.i32()?;
        let _name = cursor.string()?;
        let len = cursor.i32()?;
        let len = u64::try_from(len).map_err(|_| {
            AcFormatsError::InvalidKn5(format!("texture of {len} bytes at byte {}", cursor.pos - 4))
        })?;
        cursor.skip(len)?;
    }
    Ok(())
}

fn skip_materials<R: Read + Seek>(cursor: &mut Cursor<R>) -> Result<()> {
    let count = cursor.element_count("material")?;
    for _ in 0..count {
        let _name = cursor.string()?;
        let _shader = cursor.string()?;
        let _blend = cursor.u8()?;
        let _alpha_tested = cursor.u8()?;
        let _depth_mode = cursor.i32()?;
        let properties = cursor.element_count("material property")?;
        for _ in 0..properties {
            let _property = cursor.string()?;
            cursor.skip(40)?;
        }
        let mappings = cursor.element_count("texture mapping")?;
        for _ in 0..mappings {
            let _mapping = cursor.string()?;
            let _slot = cursor.i32()?;
            let _texture = cursor.string()?;
        }
    }
    Ok(())
}

/// Reused buffers for the mesh being read, so a tree of thousands of meshes allocates once.
#[derive(Default)]
struct MeshScratch {
    vertices: Vec<u8>,
    index_bytes: Vec<u8>,
    uvs: Vec<[f32; 2]>,
}

fn read_node<R, V>(
    cursor: &mut Cursor<R>,
    depth: usize,
    visitor: &mut V,
    scratch: &mut MeshScratch,
    stats: &mut Kn5ReadStats,
) -> Result<()>
where
    R: Read + Seek,
    V: Kn5Visitor,
{
    if depth > MAX_NODE_DEPTH {
        return Err(AcFormatsError::InvalidKn5(format!(
            "node tree deeper than {MAX_NODE_DEPTH} levels at byte {}",
            cursor.pos
        )));
    }
    let class = cursor.i32()?;
    let name = cursor.string()?;
    let children = cursor.element_count("child")?;
    let _active = cursor.u8()?;
    match class {
        1 => {
            let mut bytes = [0u8; 64];
            cursor.read_exact(&mut bytes)?;
            let mut transform = [0.0_f32; 16];
            for (slot, word) in transform.iter_mut().zip(bytes.chunks_exact(4)) {
                *slot = f32::from_le_bytes([word[0], word[1], word[2], word[3]]);
            }
            visitor.dummy(&name, transform);
        }
        2 => read_mesh_body(cursor, &name, visitor, scratch, stats)?,
        other => {
            return Err(AcFormatsError::InvalidKn5(format!(
                "node '{name}' has class {other} at byte {}",
                cursor.pos
            )))
        }
    }
    for _ in 0..children {
        read_node(cursor, depth + 1, visitor, scratch, stats)?;
    }
    Ok(())
}

fn read_mesh_body<R, V>(
    cursor: &mut Cursor<R>,
    name: &str,
    visitor: &mut V,
    scratch: &mut MeshScratch,
    stats: &mut Kn5ReadStats,
) -> Result<()>
where
    R: Read + Seek,
    V: Kn5Visitor,
{
    let _cast_shadows = cursor.u8()?;
    let _is_visible = cursor.u8()?;
    let _is_transparent = cursor.u8()?;

    let vertex_count = cursor.element_count("vertex")?;
    let keep = visitor.wants_mesh(name);
    let keep_uv = visitor.wants_uv();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    scratch.uvs.clear();
    if keep {
        scratch.vertices.resize(vertex_count * KN5_VERTEX_BYTES, 0);
        cursor.read_exact(&mut scratch.vertices)?;
        positions.reserve(vertex_count);
        if keep_uv {
            scratch.uvs.reserve(vertex_count);
        }
        for vertex in scratch.vertices.chunks_exact(KN5_VERTEX_BYTES) {
            let at = |offset: usize| {
                f32::from_le_bytes([vertex[offset], vertex[offset + 1], vertex[offset + 2], vertex[offset + 3]])
            };
            positions.push([at(0), at(4), at(8)]);
            if keep_uv {
                scratch.uvs.push([at(24), at(28)]);
            }
        }
    } else {
        cursor.skip((vertex_count * KN5_VERTEX_BYTES) as u64)?;
    }

    let index_count = cursor.element_count("index")?;
    let mut indices: Vec<u32> = Vec::new();
    if keep {
        scratch.index_bytes.resize(index_count * 2, 0);
        cursor.read_exact(&mut scratch.index_bytes)?;
        indices.reserve(index_count);
        for (i, pair) in scratch.index_bytes.chunks_exact(2).enumerate() {
            let index = u16::from_le_bytes([pair[0], pair[1]]);
            if index as usize >= vertex_count {
                return Err(AcFormatsError::InvalidKn5(format!(
                    "mesh '{name}' index {i} points at vertex {index} of {vertex_count}"
                )));
            }
            indices.push(index as u32);
        }
    } else {
        cursor.skip((index_count * 2) as u64)?;
    }

    let _material_id = cursor.i32()?;
    let _layer = cursor.i32()?;
    let _lod_in = cursor.f32()?;
    let _lod_out = cursor.f32()?;
    cursor.skip(16)?; // bounding-sphere center and radius
    let _is_renderable = cursor.u8()?;

    stats.mesh_nodes += 1;
    if keep {
        stats.visited_meshes += 1;
        stats.vertices += positions.len();
        stats.triangles += indices.len() / 3;
        let uvs = keep_uv.then_some(scratch.uvs.as_slice());
        visitor.mesh_uv(name, &positions, uvs, &indices)?;
    }
    Ok(())
}
