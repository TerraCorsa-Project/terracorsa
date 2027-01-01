// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Native Kunos `.kn5` (version 5) binary writer, procedural texture generator,
//! and automatic 16-bit vertex-index mesh splitter.

use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::path::Path;
use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

use crate::sign_font::{SignFont, TextMask, SPAIN_SIGN_STYLE};
use crate::{AcFormatsError, Result};

/// Kunos `.kn5` file magic header (`sc6969`).
pub const KN5_MAGIC: &[u8; 6] = b"sc6969";

/// Supported `.kn5` binary format version.
pub const KN5_VERSION: i32 = 5;

/// Maximum number of vertices per `.kn5` mesh due to `u16` index buffers.
pub const KN5_MAX_VERTICES_U16: usize = 65_535;

/// Node discriminant values in Kunos `.kn5` files.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeClass {
    Dummy = 1,
    Mesh = 2,
}

/// Material blend mode (`u8` in `.kn5`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BlendMode {
    Opaque = 0,
    AlphaBlend = 1,
    AlphaToCoverage = 2,
}

/// Material depth buffer mode (`i32` in `.kn5` v5).
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DepthMode {
    DepthNormal = 0,
    DepthNoWrite = 1,
    DepthOff = 2,
}

/// Procedural fallback texture categories for self-contained tracks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ProceduralTextureKind {
    Asphalt,
    AsphaltWorn,
    Grass,
    Kerb,
    Wall,
    Facade,
    FacadeOchre,
    FacadeSalmon,
    Markings,
    TreeAtlas,
    Concrete,
    Roof,
    Dirt,
    Gravel,
    Pavement,
    Curb,
    Shoulder,
    Water,
    WaterNormal,
    Stone,
    FacadeStone,
    Plaster,
    Door,
    IndustrialWall,
    IndustrialRoof,
    IndustrialDoor,
    Clerestory,
    /// Rock cut face of a road cutting (limestone and sandstone, bedded).
    Rock,
    /// Normal map of the rock face: the ledges of its beds and its joints, for `ksPerPixelNM`.
    RockNormal,
    /// Granite sett or stone slab of a square or plaza, laid in courses.
    Setts,
    /// Galvanised lattice of a rally arch.
    Truss,
    /// White `PK` plate of a kilometre post.
    KilometrePost,
    /// Orange traffic cone.
    Cone,
    /// Round straw bale.
    StrawBale,
    /// Painted plywood board of the start clock.
    ClockBoard,
    /// Blue canvas of a marshal tent.
    TentCanvas,
    /// Tyre-track wear band drawn over the carriageway.
    Wear,
    /// Cards and chips of the ground next to the road: dry grass tufts, scrub, pebbles, rock.
    GroundCover,
    /// Normal map of the carriageway: aggregate and tar-seal relief for `ksPerPixelNM`.
    AsphaltNormal,
    /// Atlas of the decals laid over the road: patches, tar snakes, manhole, broken edge, oil.
    Decals,
    /// Cells of the village-facade atlas: windows, doors, shutters, quoins and the ironwork.
    FacadeAtlas,
    /// Relief of [`ProceduralTextureKind::FacadeAtlas`], for the `ksPerPixelNM` shader.
    FacadeAtlasNormal,
    /// Rough stone masonry: a yard wall or a rubble-built house.
    StoneRubble,
    /// Fired clay brickwork in running bond.
    Brick,
    /// Galvanised steel of the guardrail beam and its posts: zinc spangle, tube draw grain.
    Galvanised,
    /// White edge post with its black band and its amber reflector, running up the post.
    DelineatorPost,
}

impl ProceduralTextureKind {
    /// Every kind, in the order the default asset set builds them.
    pub const ALL: [Self; 46] = [
        Self::Asphalt,
        Self::Grass,
        Self::Kerb,
        Self::Wall,
        Self::Facade,
        Self::Markings,
        Self::TreeAtlas,
        Self::Concrete,
        Self::Roof,
        Self::AsphaltWorn,
        Self::Dirt,
        Self::Gravel,
        Self::Pavement,
        Self::Curb,
        Self::Shoulder,
        Self::FacadeOchre,
        Self::FacadeSalmon,
        Self::Water,
        Self::WaterNormal,
        Self::Stone,
        Self::FacadeStone,
        Self::Plaster,
        Self::Door,
        Self::IndustrialWall,
        Self::IndustrialRoof,
        Self::IndustrialDoor,
        Self::Clerestory,
        Self::Rock,
        Self::RockNormal,
        Self::Setts,
        Self::Truss,
        Self::KilometrePost,
        Self::Cone,
        Self::StrawBale,
        Self::ClockBoard,
        Self::TentCanvas,
        Self::Wear,
        Self::GroundCover,
        Self::AsphaltNormal,
        Self::Decals,
        Self::FacadeAtlas,
        Self::FacadeAtlasNormal,
        Self::StoneRubble,
        Self::Brick,
        Self::Galvanised,
        Self::DelineatorPost,
    ];

    /// Canonical `.kn5` texture filename for this procedural surface.
    pub fn default_filename(self) -> &'static str {
        match self {
            Self::Asphalt => "asphalt.png",
            Self::AsphaltWorn => "asphalt_worn.png",
            Self::Grass => "grass.png",
            Self::Kerb => "kerb.png",
            Self::Wall => "wall.png",
            Self::Facade => "facade.png",
            Self::FacadeOchre => "facade_ochre.png",
            Self::FacadeSalmon => "facade_salmon.png",
            Self::Markings => "markings.png",
            Self::TreeAtlas => "tree_atlas.png",
            Self::Concrete => "concrete.png",
            Self::Roof => "roof.png",
            Self::Dirt => "dirt.png",
            Self::Gravel => "gravel.png",
            Self::Pavement => "pavement.png",
            Self::Curb => "curb.png",
            Self::Shoulder => "shoulder.png",
            Self::Water => "water.png",
            Self::WaterNormal => "water_normal.png",
            Self::Stone => "stone.png",
            Self::FacadeStone => "facade_stone.png",
            Self::Plaster => "plaster.png",
            Self::Door => "door.png",
            Self::IndustrialWall => "industrial_wall.png",
            Self::IndustrialRoof => "industrial_roof.png",
            Self::IndustrialDoor => "industrial_door.png",
            Self::Clerestory => "clerestory.png",
            Self::Rock => "rock.png",
            Self::RockNormal => "rock_normal.png",
            Self::Setts => "setts.png",
            Self::Truss => "truss.png",
            Self::KilometrePost => "kilometre_post.png",
            Self::Cone => "traffic_cone.png",
            Self::StrawBale => "straw_bale.png",
            Self::ClockBoard => "clock_board.png",
            Self::TentCanvas => "tent_canvas.png",
            Self::Wear => "wear.png",
            Self::GroundCover => "ground_cover.png",
            Self::AsphaltNormal => "asphalt_normal.png",
            Self::Decals => "decals.png",
            Self::FacadeAtlas => "facade_atlas.png",
            Self::FacadeAtlasNormal => "facade_atlas_normal.png",
            Self::StoneRubble => "stone_rubble.png",
            Self::Brick => "brick.png",
            Self::Galvanised => "galvanised.png",
            Self::DelineatorPost => "delineator_post.png",
        }
    }

    /// Texel resolution of the shipped texture: the carriageway and its normal map get 1024 px,
    /// the tree atlas 2048 px wide, walking surfaces and house shells 512 px, the rest 256 px.
    pub fn default_size(self) -> u32 {
        match self {
            // The carriageway is the surface the driver stares at all stage, and its aggregate is
            // millimetres across: at the 8 m repeat of the road UVs, 1024 px give one texel per
            // ~8 mm, which is one chipping of the mix.
            Self::Asphalt | Self::AsphaltWorn => crate::textures::ASPHALT_TILE_PX,
            Self::Dirt
            | Self::Gravel
            | Self::Pavement
            | Self::Facade
            | Self::FacadeOchre
            | Self::FacadeSalmon
            | Self::FacadeStone
            | Self::Stone
            | Self::IndustrialWall
            | Self::Roof
            | Self::Markings => 512,
            Self::TreeAtlas => TREE_ATLAS_SIZE,
            // The normal map is the same mix at the same texel size, so a chipping is one texel of
            // both and the highlight breaks exactly where the picture shows the chip.
            Self::AsphaltNormal => crate::textures::ASPHALT_TILE_PX,
            // A patch fills a whole cell, and a patch of fresh mix seen from a car is the size of
            // a windscreen: 256 px per cell keeps its chippings readable.
            Self::Decals => DECAL_ATLAS_SIZE,
            Self::Grass
            | Self::Kerb
            | Self::Wall
            | Self::Concrete
            | Self::Curb
            | Self::Shoulder
            | Self::Water
            | Self::WaterNormal
            | Self::Plaster
            | Self::Door
            | Self::IndustrialRoof
            | Self::IndustrialDoor
            | Self::Clerestory
            | Self::Truss
            | Self::KilometrePost
            | Self::Cone
            | Self::StrawBale
            | Self::ClockBoard
            | Self::TentCanvas => 256,
            Self::Rock => 512,
            // The normal map is the same face at the same texel size, so a ledge is one texel of
            // both and the highlight breaks exactly where the picture shows the bed.
            Self::RockNormal => 512,
            // A plaza is walked over and seen at arm's length, so its setts are worth the same
            // resolution as asphalt.
            Self::Setts => 512,
            // The band is stretched along the road, so one 256 px tile covers its whole width
            // without losing the feathered edge that keeps it from looking painted on.
            Self::Wear => 256,
            // Eight 128 px cells: a grass tuft or a clump of scrub is cut out on a few dozen
            // texels, and a pebble bed only has to read at arm's length.
            Self::GroundCover => GROUND_COVER_SIZE,
            // The atlas is read at arm's length from the street: 256 px per cell of a metre or
            // two keeps the sill and the frame of a window crisp at three metres.
            Self::FacadeAtlas => crate::facade_atlas::FACADE_ATLAS_SIZE,
            Self::FacadeAtlasNormal => crate::facade_atlas::FACADE_ATLAS_SIZE,
            // A rubble wall and a brick wall are seen at a few metres: the same detail budget as
            // the dressed stone of the village.
            Self::StoneRubble => 512,
            Self::Brick => 256,
            // Zinc spangle and the tube draw grain are read at arm's length from the road.
            Self::Galvanised => 256,
            // The post is 12 cm across: 256 px keep its band and its reflector square.
            Self::DelineatorPost => 256,
        }
    }
}

/// An embedded texture stored in the `.kn5` header table.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kn5Texture {
    pub active: bool,
    pub name: String,
    pub data: Vec<u8>,
}

impl Kn5Texture {
    /// Creates an active embedded texture from raw PNG or DDS bytes.
    pub fn new(name: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            active: true,
            name: name.into(),
            data,
        }
    }

    /// Creates a procedural PNG texture for the requested surface type.
    pub fn procedural_png(kind: ProceduralTextureKind, size: u32) -> Result<Self> {
        let data = generate_procedural_png(kind, size)?;
        Ok(Self::new(kind.default_filename(), data))
    }
}

/// A shader uniform property in a `.kn5` material.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ShaderProperty {
    pub name: String,
    pub value_a: f32,
    pub value_b: [f32; 2],
    pub value_c: [f32; 3],
    pub value_d: [f32; 4],
}

impl ShaderProperty {
    /// Creates a scalar float property (`value_a` populated, others zeroed).
    pub fn scalar(name: impl Into<String>, value: f32) -> Self {
        Self {
            name: name.into(),
            value_a: value,
            value_b: [0.0; 2],
            value_c: [0.0; 3],
            value_d: [0.0; 4],
        }
    }

    /// Creates a 2-component float property (`value_b` populated, e.g. `detailNMMult`).
    pub fn vec2(name: impl Into<String>, value: [f32; 2]) -> Self {
        Self {
            name: name.into(),
            value_a: 0.0,
            value_b: value,
            value_c: [0.0; 3],
            value_d: [0.0; 4],
        }
    }

    /// Creates a 3-component float property (`value_c` populated, e.g. `ksEmissive`).
    pub fn vec3(name: impl Into<String>, value: [f32; 3]) -> Self {
        Self {
            name: name.into(),
            value_a: 0.0,
            value_b: [0.0; 2],
            value_c: value,
            value_d: [0.0; 4],
        }
    }
}

/// Texture sampler binding on a `.kn5` material.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TextureMapping {
    pub name: String,
    pub slot: i32,
    pub texture_name: String,
}

impl TextureMapping {
    pub fn diffuse(texture_name: impl Into<String>) -> Self {
        Self {
            name: "txDiffuse".to_string(),
            slot: 0,
            texture_name: texture_name.into(),
        }
    }

    /// Binds a normal map to the `txNormal` slot used by the `ksPerPixelNM` shader.
    pub fn normal(texture_name: impl Into<String>) -> Self {
        Self {
            name: "txNormal".to_string(),
            slot: 1,
            texture_name: texture_name.into(),
        }
    }
}

/// Material definition stored in a `.kn5` file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kn5Material {
    pub name: String,
    pub shader: String,
    pub blend_mode: BlendMode,
    pub alpha_tested: bool,
    pub depth_mode: DepthMode,
    pub properties: Vec<ShaderProperty>,
    pub texture_mappings: Vec<TextureMapping>,
}

impl Kn5Material {
    /// Whether the material is drawn by blending, which is what the node header's `transparent`
    /// flag selects in Assetto Corsa: a mesh with it set goes to the sorted transparent pass,
    /// gets no depth write and draws over nearer opaque meshes.
    ///
    /// Alpha test is not blending. `ksPerPixelAT` with `ksAlphaRef` cuts the texel instead of
    /// mixing it, writes depth like an opaque surface and belongs in the opaque pass; that is how
    /// the Kunos tracks ship their tree nodes (`transparent = 0`). Flagging them transparent only
    /// costs sorting and lets a far canopy paint over a near trunk.
    pub fn is_blended(&self) -> bool {
        self.blend_mode != BlendMode::Opaque
    }

    /// Creates a standard `ksPerPixel` opaque material with common AC shader properties.
    pub fn standard_per_pixel(
        name: impl Into<String>,
        diffuse_texture: impl Into<String>,
        ambient: f32,
        diffuse: f32,
        specular: f32,
        specular_exp: f32,
    ) -> Self {
        Self {
            name: name.into(),
            shader: "ksPerPixel".to_string(),
            blend_mode: BlendMode::Opaque,
            alpha_tested: false,
            depth_mode: DepthMode::DepthNormal,
            properties: vec![
                ShaderProperty::scalar("ksAmbient", ambient),
                ShaderProperty::scalar("ksDiffuse", diffuse),
                ShaderProperty::scalar("ksSpecular", specular),
                ShaderProperty::scalar("ksSpecularEXP", specular_exp),
                ShaderProperty::vec3("ksEmissive", [0.0, 0.0, 0.0]),
            ],
            texture_mappings: vec![TextureMapping::diffuse(diffuse_texture)],
        }
    }

    /// Binds a normal map and switches the material to the `ksPerPixelNM` shader.
    pub fn with_normal_map(mut self, normal_texture: impl Into<String>) -> Self {
        self.shader = "ksPerPixelNM".to_string();
        self.texture_mappings
            .retain(|mapping| !mapping.name.eq_ignore_ascii_case("txNormal"));
        self.texture_mappings
            .push(TextureMapping::normal(normal_texture));
        self
    }

    /// Creates an alpha-blended `ksPerPixel` material for road markings.
    ///
    /// Uses `BlendMode::AlphaBlend` + `DepthMode::DepthNoWrite` instead of `ksPerPixelAT` so soft
    /// feathered edges and worn wheel-track regions let the asphalt show through smoothly and
    /// mipmaps fade naturally at 20-60 m without binary alpha-test popping or shimmer.
    pub fn road_markings(
        name: impl Into<String>,
        diffuse_texture: impl Into<String>,
        ambient: f32,
        diffuse: f32,
        specular: f32,
        specular_exp: f32,
    ) -> Self {
        let mut mat =
            Self::standard_per_pixel(name, diffuse_texture, ambient, diffuse, specular, specular_exp);
        mat.blend_mode = BlendMode::AlphaBlend;
        mat.alpha_tested = false;
        mat.depth_mode = DepthMode::DepthNoWrite;
        mat
    }

    /// Creates an alpha-tested `ksPerPixelAT` material for vegetation atlases.
    ///
    /// `ksTree` is the tree-billboard shader of Assetto Corsa, and it lights a card with its own
    /// flat model. The 3D crowns carry a spherical normal per corner, which is the whole reason a
    /// crown reads as a volume from the cockpit: `ksPerPixelAT` evaluates those normals per pixel
    /// with the standard sun and ambient of every other surface, so a crown shades round and the
    /// sunlit side of a bough picks up its sheen, while the hard `ksAlphaRef` cut keeps the leaf
    /// edges and writes depth like an opaque surface. Both it and the far billboards bind nothing
    /// but `txDiffuse`, so nothing here needs the Custom Shaders Patch.
    pub fn tree(name: impl Into<String>, atlas_texture: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            shader: "ksPerPixelAT".to_string(),
            // Alpha test only, no blending: with `blend = 2` the canopy cards were mixed without
            // depth sorting and the trunks behind showed through them in AC. A hard cut at
            // `ksAlphaRef` writes depth like an opaque surface, so the nearest leaf always wins.
            blend_mode: BlendMode::Opaque,
            alpha_tested: true,
            depth_mode: DepthMode::DepthNormal,
            properties: vec![
                // A little more skylight than the walls take: the shaded half of a wood is most
                // of what the road sees of it, and it read black.
                ShaderProperty::scalar("ksAmbient", 0.42),
                // A per-pixel material takes the light its normals say: the low diffuse of the
                // old billboard shader would leave the shaded half of every crown black.
                ShaderProperty::scalar("ksDiffuse", 0.55),
                ShaderProperty::scalar("ksSpecular", 0.03),
                ShaderProperty::scalar("ksSpecularEXP", 10.0),
                ShaderProperty::scalar("ksAlphaRef", 0.5),
                ShaderProperty::vec3("ksEmissive", [0.0, 0.0, 0.0]),
            ],
            texture_mappings: vec![TextureMapping::diffuse(atlas_texture)],
        }
    }

    /// Creates the alpha-tested material of the ground-cover clutter: tufts, scrub, pebbles and
    /// rocks cut out of [`GROUND_COVER_SIZE`]-wide atlas cells.
    ///
    /// `ksPerPixelAT` with `ksAlphaRef` cuts the texel instead of blending it, writes depth like an
    /// opaque surface and lives in the opaque pass, which is what a card standing on the ground
    /// needs (a blended card would sort wrongly against the terrain it stands on). Its normals lean
    /// to the sky, and a per-pixel material is what makes the lean read as a lit tuft.
    pub fn ground_cover(name: impl Into<String>, atlas_texture: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            shader: "ksPerPixelAT".to_string(),
            blend_mode: BlendMode::Opaque,
            alpha_tested: true,
            depth_mode: DepthMode::DepthNormal,
            properties: vec![
                // Brighter than a tree crown: these cards are read at 2-20 m, in the sun and
                // against the photo, and a dark register turns the verge into a black band.
                ShaderProperty::scalar("ksAmbient", 0.40),
                ShaderProperty::scalar("ksDiffuse", 0.50),
                ShaderProperty::scalar("ksSpecular", 0.0),
                ShaderProperty::scalar("ksSpecularEXP", 1.0),
                ShaderProperty::scalar("ksAlphaRef", 0.45),
                ShaderProperty::vec3("ksEmissive", [0.0, 0.0, 0.0]),
            ],
            texture_mappings: vec![TextureMapping::diffuse(atlas_texture)],
        }
    }

    /// Creates a night-emissive `ksPerPixel` material (e.g., building windows or markings).
    pub fn emissive(
        name: impl Into<String>,
        diffuse_texture: impl Into<String>,
        emissive_rgb: [f32; 3],
    ) -> Self {
        Self {
            name: name.into(),
            shader: "ksPerPixel".to_string(),
            blend_mode: BlendMode::Opaque,
            alpha_tested: false,
            depth_mode: DepthMode::DepthNormal,
            properties: vec![
                ShaderProperty::scalar("ksAmbient", 0.30),
                ShaderProperty::scalar("ksDiffuse", 0.60),
                ShaderProperty::scalar("ksSpecular", 0.05),
                ShaderProperty::scalar("ksSpecularEXP", 12.0),
                ShaderProperty::vec3("ksEmissive", emissive_rgb),
            ],
            texture_mappings: vec![TextureMapping::diffuse(diffuse_texture)],
        }
    }
}

/// 4x4 transform matrix in Assetto Corsa / DirectX row-major layout.
///
/// Translation `(tx, ty, tz)` resides in indices `[12, 13, 14]`, with `m[15] = 1.0`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Transform4x4 {
    pub m: [f32; 16],
}

impl Default for Transform4x4 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Transform4x4 {
    /// Identity 4x4 transform.
    pub const fn identity() -> Self {
        Self {
            m: [
                1.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, 0.0, //
                0.0, 0.0, 0.0, 1.0, //
            ],
        }
    }

    /// Pure translation transform at `(x, y, z)`.
    pub const fn from_translation(x: f32, y: f32, z: f32) -> Self {
        Self {
            m: [
                1.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, 0.0, //
                x, y, z, 1.0, //
            ],
        }
    }

    /// Builds an orthonormal Y-up transform positioned at `pos` whose `+Z` axis aligns
    /// with `forward` (the convention used by Assetto Corsa `AC_START_*`, `AC_PIT_*`,
    /// and timing gate dummies).
    pub fn from_position_and_forward(pos: [f32; 3], forward: [f32; 3]) -> Self {
        let f_len =
            (forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]).sqrt();
        let f = if f_len > 1e-6 {
            [
                forward[0] / f_len,
                forward[1] / f_len,
                forward[2] / f_len,
            ]
        } else {
            [0.0, 0.0, 1.0]
        };

        let world_up = if f[1].abs() > 0.99 {
            [0.0, 0.0, 1.0]
        } else {
            [0.0, 1.0, 0.0]
        };

        // right = normalize(cross(world_up, f))
        let rx = world_up[1] * f[2] - world_up[2] * f[1];
        let ry = world_up[2] * f[0] - world_up[0] * f[2];
        let rz = world_up[0] * f[1] - world_up[1] * f[0];
        let r_len = (rx * rx + ry * ry + rz * rz).sqrt().max(1e-6);
        let r = [rx / r_len, ry / r_len, rz / r_len];

        // up = cross(f, r)
        let u = [
            f[1] * r[2] - f[2] * r[1],
            f[2] * r[0] - f[0] * r[2],
            f[0] * r[1] - f[1] * r[0],
        ];

        Self {
            m: [
                r[0], r[1], r[2], 0.0, //
                u[0], u[1], u[2], 0.0, //
                f[0], f[1], f[2], 0.0, //
                pos[0], pos[1], pos[2], 1.0, //
            ],
        }
    }

    /// Extracts the translation vector `[tx, ty, tz]`.
    pub const fn translation(&self) -> [f32; 3] {
        [self.m[12], self.m[13], self.m[14]]
    }
}

/// Vertex layout in a `.kn5` mesh (44 bytes per vertex).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Kn5Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
    pub tangent: [f32; 3],
}

impl Kn5Vertex {
    pub const fn new(position: [f32; 3], normal: [f32; 3], uv: [f32; 2]) -> Self {
        Self {
            position,
            normal,
            uv,
            tangent: [1.0, 0.0, 0.0],
        }
    }

    pub const fn with_tangent(
        position: [f32; 3],
        normal: [f32; 3],
        uv: [f32; 2],
        tangent: [f32; 3],
    ) -> Self {
        Self {
            position,
            normal,
            uv,
            tangent,
        }
    }
}

/// Triangle mesh payload for a `NodeClass::Mesh` node.
///
/// Indices use `u32` here so callers can pass arbitrarily large meshes; [`write_kn5_bytes`]
/// and [`split_mesh_16bit`] automatically partition any mesh exceeding 65,535 vertices into
/// `<name>_sub0`, `<name>_sub1`, ... child meshes with valid `u16` index buffers.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kn5Mesh {
    pub name: String,
    pub vertices: Vec<Kn5Vertex>,
    pub indices: Vec<u32>,
    pub material_id: usize,
    pub is_transparent: bool,
    pub is_renderable: bool,
    pub cast_shadows: bool,
    /// Never casts a shadow, even though it is opaque and renderable: far terrain and
    /// scenery would only spend the shadow pass. The writer otherwise gives every opaque
    /// renderable mesh a shadow.
    #[serde(default)]
    pub no_shadows: bool,
    pub is_visible: bool,
    pub layer: i32,
    pub lod_in: f32,
    pub lod_out: f32,
    /// Sphere the writer puts in the node, when it must not be the one its vertices give.
    ///
    /// Assetto Corsa culls a node by the distance to the sphere written in it, and compares that
    /// distance with the `lod_in`/`lod_out` of the node. The tiers of one group of trees are three
    /// nodes with three different meshes, so left to their vertices they carry three different
    /// spheres: the crown leaves the draw list on its own sphere while the cards fade in on a
    /// wider one, and the trees in between are drawn by neither. Giving the three the sphere of
    /// the group makes one distance drive all of them, so overlapping windows leave no gap.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounding_sphere: Option<([f32; 3], f32)>,
    pub children: Vec<Kn5Node>,
}

impl Kn5Mesh {
    /// Creates a visible, shadow-casting mesh with sensible AC defaults.
    pub fn visual(
        name: impl Into<String>,
        vertices: Vec<Kn5Vertex>,
        indices: Vec<u32>,
        material_id: usize,
    ) -> Self {
        Self {
            name: name.into(),
            vertices,
            indices,
            material_id,
            is_transparent: false,
            is_renderable: true,
            cast_shadows: true,
            no_shadows: false,
            is_visible: true,
            layer: 0,
            lod_in: 0.0,
            lod_out: 0.0,
            bounding_sphere: None,
            children: Vec::new(),
        }
    }

    /// Creates an invisible physics-only collision mesh (`is_renderable = false`).
    ///
    /// Use AC surface prefixes (`1ROAD_*`, `1GRASS_*`, `1KERB_*`, `1DIRT_*`,
    /// `1SAND_*`, `1WALL_*`) for `name`.
    pub fn collision(
        name: impl Into<String>,
        vertices: Vec<Kn5Vertex>,
        indices: Vec<u32>,
        material_id: usize,
    ) -> Self {
        Self {
            name: name.into(),
            vertices,
            indices,
            material_id,
            is_transparent: false,
            is_renderable: false,
            cast_shadows: false,
            no_shadows: false,
            is_visible: false,
            layer: 0,
            lod_in: 0.0,
            lod_out: 0.0,
            bounding_sphere: None,
            children: Vec::new(),
        }
    }

    /// Returns `true` when this mesh's name carries an AC physics prefix (`1WALL_*`, `1ROAD_*`, ...).
    pub fn is_physics_mesh(&self) -> bool {
        is_physics_mesh_name(&self.name)
    }

    /// Gives the mesh the sphere the writer must put in its node, instead of the one its vertices
    /// describe.
    pub fn set_bounding_sphere(&mut self, center: [f32; 3], radius: f32) {
        self.bounding_sphere = Some((center, radius));
    }

    /// The `(center, radius)` the node carries: the one set on purpose when there is one, the box
    /// of the vertices otherwise.
    pub fn written_bounding_sphere(&self) -> ([f32; 3], f32) {
        self.bounding_sphere.unwrap_or_else(|| self.bounding_sphere())
    }

    /// Computes `(center, radius)` bounding sphere from vertex positions.
    pub fn bounding_sphere(&self) -> ([f32; 3], f32) {
        if self.vertices.is_empty() {
            return ([0.0, 0.0, 0.0], 0.0);
        }
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for v in &self.vertices {
            for i in 0..3 {
                min[i] = min[i].min(v.position[i]);
                max[i] = max[i].max(v.position[i]);
            }
        }
        let center = [
            0.5 * (min[0] + max[0]),
            0.5 * (min[1] + max[1]),
            0.5 * (min[2] + max[2]),
        ];
        let mut max_r2 = 0.0_f32;
        for v in &self.vertices {
            let dx = v.position[0] - center[0];
            let dy = v.position[1] - center[1];
            let dz = v.position[2] - center[2];
            max_r2 = max_r2.max(dx * dx + dy * dy + dz * dz);
        }
        (center, max_r2.sqrt())
    }
}

/// Returns `true` when `name` uses AC's physics-mesh naming convention (`<digit><SURFACE_KEY>[_*]`)
/// with one of the surface keys defined in `data/surfaces.ini`, or `WALL`: AC's solid collision
/// key, which is deliberately left out of `surfaces.ini` (declaring it makes walls drivable).
pub fn is_physics_mesh_name(name: &str) -> bool {
    let Some(key) = crate::configs::surface_key_of_mesh(name) else {
        return false;
    };
    key == "WALL" || crate::configs::is_valid_surface_key(key)
}

/// Scene graph node in a `.kn5` file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Kn5Node {
    Dummy {
        name: String,
        active: bool,
        transform: Transform4x4,
        children: Vec<Kn5Node>,
    },
    Mesh(Kn5Mesh),
}

impl Kn5Node {
    /// Creates an active `Dummy` node with children.
    pub fn dummy(
        name: impl Into<String>,
        transform: Transform4x4,
        children: Vec<Kn5Node>,
    ) -> Self {
        Self::Dummy {
            name: name.into(),
            active: true,
            transform,
            children,
        }
    }

    /// Returns the node's name.
    pub fn name(&self) -> &str {
        match self {
            Self::Dummy { name, .. } => name,
            Self::Mesh(mesh) => &mesh.name,
        }
    }
}

/// Complete `.kn5` scene ready to be serialized to binary bytes.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kn5Scene {
    pub textures: Vec<Kn5Texture>,
    pub materials: Vec<Kn5Material>,
    pub root: Kn5Node,
}

impl Kn5Scene {
    /// Creates an empty scene with a `"Root"` dummy node, populated with default
    /// procedural textures and standard AC materials (`road`, `grass`, `kerb`,
    /// `wall`, `facade`, `markings`, `tree`, `dirt`, `sand`, `gravel`, `water`,
    /// `snow`, `pavement`, `loose`).
    pub fn with_default_assets() -> Result<Self> {
        let textures = generate_default_textures()?;
        let materials = generate_default_materials();
        Ok(Self {
            textures,
            materials,
            root: Kn5Node::dummy("Root", Transform4x4::identity(), Vec::new()),
        })
    }

    /// Calls `visit` with every mesh of the scene, depth first, in tree order.
    pub fn for_each_mesh(&self, visit: &mut dyn FnMut(&Kn5Mesh)) {
        fn walk(node: &Kn5Node, visit: &mut dyn FnMut(&Kn5Mesh)) {
            match node {
                Kn5Node::Dummy { children, .. } => {
                    for child in children {
                        walk(child, visit);
                    }
                }
                Kn5Node::Mesh(mesh) => {
                    visit(mesh);
                    for child in &mesh.children {
                        walk(child, visit);
                    }
                }
            }
        }
        walk(&self.root, visit);
    }

    /// Creates an empty scene with the standard material table and no textures embedded yet;
    /// `prepare_kn5_scenes` fills in only the default PNGs that surviving materials actually bind.
    pub fn with_default_materials() -> Self {
        Self {
            textures: Vec::new(),
            materials: generate_default_materials(),
            root: Kn5Node::dummy("Root", Transform4x4::identity(), Vec::new()),
        }
    }

    /// Drops every material no mesh in the tree references and every texture no remaining
    /// material binds, remapping each mesh's `material_id` to its new slot.
    ///
    /// A scene starts from the full default asset set, so a chunk that only draws grass and the
    /// orthophoto would otherwise carry the other sixteen materials and their PNGs. This is the
    /// one place the reduction happens: callers build scenes against the default table and prune
    /// once, right before the `.kn5` is written.
    ///
    /// Fails with [`AcFormatsError::InvalidKn5`] when a mesh points outside the material table,
    /// instead of writing a file the game cannot load.
    pub fn prune_unused(&mut self) -> Result<()> {
        let mut used = Vec::new();
        collect_used_material_ids(&self.root, self.materials.len(), &mut used)?;
        used.sort_unstable();
        used.dedup();

        let mut remap = vec![usize::MAX; self.materials.len()];
        let mut kept = Vec::with_capacity(used.len());
        for old in used {
            remap[old] = kept.len();
            kept.push(self.materials[old].clone());
        }

        let mut bound_textures: HashSet<&str> = HashSet::new();
        for material in &kept {
            for mapping in &material.texture_mappings {
                bound_textures.insert(mapping.texture_name.as_str());
            }
        }
        self.textures.retain(|t| bound_textures.contains(t.name.as_str()));

        remap_material_ids(&mut self.root, &remap);
        self.materials = kept;
        Ok(())
    }
}

fn collect_used_material_ids(
    node: &Kn5Node,
    material_count: usize,
    used: &mut Vec<usize>,
) -> Result<()> {
    match node {
        Kn5Node::Mesh(mesh) => {
            if mesh.material_id >= material_count {
                return Err(AcFormatsError::InvalidKn5(format!(
                    "mesh '{}' references material {} but the scene has {}",
                    mesh.name, mesh.material_id, material_count
                )));
            }
            used.push(mesh.material_id);
            for child in &mesh.children {
                collect_used_material_ids(child, material_count, used)?;
            }
        }
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                collect_used_material_ids(child, material_count, used)?;
            }
        }
    }
    Ok(())
}

fn remap_material_ids(node: &mut Kn5Node, remap: &[usize]) {
    match node {
        Kn5Node::Mesh(mesh) => {
            mesh.material_id = remap[mesh.material_id];
            for child in &mut mesh.children {
                remap_material_ids(child, remap);
            }
        }
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                remap_material_ids(child, remap);
            }
        }
    }
}

static DEFAULT_TEXTURES: OnceLock<Vec<Kn5Texture>> = OnceLock::new();

/// Procedural textures already drawn in this process, by their index in
/// [`ProceduralTextureKind::ALL`].
///
/// The set costs seconds to draw and the tree atlas is most of it, so a scene asks only for the
/// names it binds and a second scene asking for the same name gets the one already drawn.
fn drawn_default_textures() -> &'static std::sync::Mutex<HashMap<usize, Kn5Texture>> {
    static DRAWN: OnceLock<std::sync::Mutex<HashMap<usize, Kn5Texture>>> = OnceLock::new();
    DRAWN.get_or_init(|| std::sync::Mutex::new(HashMap::new()))
}

/// Draws the default textures whose `.kn5` name is in `names`, in
/// [`ProceduralTextureKind::ALL`] order.
///
/// Each one is drawn at most once per process, so the order and the bytes of the result are the
/// same whether a scene asks for one name or for all of them.
pub fn default_textures_named(names: &[&str]) -> Result<Vec<Kn5Texture>> {
    let wanted: Vec<(usize, ProceduralTextureKind)> = ProceduralTextureKind::ALL
        .iter()
        .copied()
        .enumerate()
        .filter(|(_, kind)| names.contains(&kind.default_filename()))
        .collect();
    let pending: Vec<(usize, ProceduralTextureKind)> = {
        let drawn = drawn_default_textures()
            .lock()
            .unwrap_or_else(|poison| poison.into_inner());
        wanted
            .iter()
            .copied()
            .filter(|(index, _)| !drawn.contains_key(index))
            .collect()
    };
    if !pending.is_empty() {
        let encoded: Vec<(usize, Result<Kn5Texture>)> = {
            use rayon::prelude::*;
            pending
                .par_iter()
                .map(|&(index, kind)| {
                    (index, Kn5Texture::procedural_png(kind, kind.default_size()))
                })
                .collect()
        };
        let mut drawn = drawn_default_textures()
            .lock()
            .unwrap_or_else(|poison| poison.into_inner());
        for (index, texture) in encoded {
            drawn.insert(index, texture?);
        }
    }
    let drawn = drawn_default_textures()
        .lock()
        .unwrap_or_else(|poison| poison.into_inner());
    Ok(wanted
        .iter()
        .filter_map(|(index, _)| drawn.get(index).cloned())
        .collect())
}

fn generate_default_textures_uncached() -> Result<Vec<Kn5Texture>> {
    let names: Vec<&str> = ProceduralTextureKind::ALL
        .iter()
        .map(|kind| kind.default_filename())
        .collect();
    default_textures_named(&names)
}

/// Generates one procedural PNG texture per [`ProceduralTextureKind`], at the resolution of
/// [`ProceduralTextureKind::default_size`].
///
/// The set is cached in-process via [`OnceLock`] so multi-chunk exports and live-streaming
/// cell builders avoid re-encoding the PNG buffers for every `.kn5` file.
pub fn generate_default_textures() -> Result<Vec<Kn5Texture>> {
    if let Some(cached) = DEFAULT_TEXTURES.get() {
        return Ok(cached.clone());
    }
    let generated = generate_default_textures_uncached()?;
    let _ = DEFAULT_TEXTURES.set(generated.clone());
    Ok(generated)
}

/// Names of the materials written by [`generate_default_materials`], in index order.
pub const DEFAULT_MATERIAL_NAMES: [&str; 44] = [
    "mat_asphalt",
    "mat_grass",
    "mat_kerb",
    "mat_wall",
    "mat_facade",
    "mat_markings",
    "mat_tree",
    "mat_concrete",
    "mat_roof",
    "mat_asphalt_worn",
    "mat_dirt",
    "mat_gravel",
    "mat_pavement",
    "mat_curb",
    "mat_shoulder",
    "mat_facade_ochre",
    "mat_facade_salmon",
    "mat_water",
    "mat_stone",
    "mat_facade_stone",
    "mat_plaster",
    "mat_door",
    "mat_industrial_wall",
    "mat_industrial_roof",
    "mat_industrial_door",
    "mat_clerestory",
    "mat_rock",
    "mat_setts",
    "mat_truss",
    "mat_cone",
    "mat_straw_bale",
    "mat_kilometre_post",
    "mat_clock_board",
    "mat_tent_canvas",
    "mat_wear",
    "mat_ground_cover",
    "mat_decals",
    "mat_facade_atlas",
    "mat_facade_iron",
    "mat_eave_shade",
    "mat_stone_rubble",
    "mat_brick",
    "mat_galvanised",
    "mat_delineator_post",
];

/// Index of a standard material inside [`generate_default_materials`].
///
/// Unknown names fall back to `mat_asphalt` (index `0`), the neutral surface.
pub fn default_material_index(name: &str) -> usize {
    DEFAULT_MATERIAL_NAMES
        .iter()
        .position(|known| *known == name)
        .unwrap_or(0)
}

/// A building facade: it keeps the night glazing of [`Kn5Material::emissive`] (`ksEmissive`) but
/// takes the low ambient/diffuse of painted plaster, so the noon sun does not blow the walls out.
fn facade_material(
    name: impl Into<String>,
    diffuse_texture: impl Into<String>,
    emissive_rgb: [f32; 3],
) -> Kn5Material {
    let mut material = Kn5Material::emissive(name, diffuse_texture, emissive_rgb);
    for (property, value) in [("ksAmbient", 0.22), ("ksDiffuse", 0.25)] {
        if let Some(prop) = material
            .properties
            .iter_mut()
            .find(|prop| prop.name == property)
        {
            prop.value_a = value;
        }
    }
    material
}

/// Generates a standard set of AC materials referencing [`generate_default_textures`].
///
/// Material indices follow [`DEFAULT_MATERIAL_NAMES`]:
/// - `0`: `mat_asphalt`
/// - `1`: `mat_grass`
/// - `2`: `mat_kerb`
/// - `3`: `mat_wall`
/// - `4`: `mat_facade`
/// - `5`: `mat_markings`
/// - `6`: `mat_tree`
/// - `7`: `mat_concrete`
/// - `8`: `mat_roof`
/// - `9`: `mat_asphalt_worn`
/// - `10`: `mat_dirt`
/// - `11`: `mat_gravel`
/// - `12`: `mat_pavement`
/// - `13`: `mat_curb`
/// - `14`: `mat_shoulder`
/// - `15`: `mat_facade_ochre`
/// - `16`: `mat_facade_salmon`
/// - `17`: `mat_water`
///
/// AC's noon sun multiplies the texture by `ksDiffuse` and adds `ksAmbient`, so the old
/// 0.30 / 0.48-0.55 range washed the asphalt out to white. The values below are the ones the
/// official tracks ship (asphalt 0.22 / 0.24 without specular, terrain, walls and concrete
/// around 0.27 / 0.26, facades 0.22 / 0.25, trees 0.36 / 0.22) and the ones compared in AC on
/// 2026-11-24. They are only half of what makes the road read as asphalt: the other half is the
/// diffuse itself, which has to sit in the 0.12-0.18 linear albedo band
/// ([`crate::ASPHALT_ALBEDO_MIN_LINEAR`]). Markings stay brighter than the asphalt so the lines
/// still read in the sun; water is left alone, it is the only surface meant to mirror the sky.
pub fn generate_default_materials() -> Vec<Kn5Material> {
    vec![
        // The carriageway carries the relief of its own aggregate: the diffuse and the normal map
        // are painted from the same mix, so the sun breaks on the chippings the picture shows.
        Kn5Material::standard_per_pixel("mat_asphalt", "asphalt.png", 0.22, 0.24, 0.04, 8.0)
            .with_normal_map("asphalt_normal.png"),
        Kn5Material::standard_per_pixel("mat_grass", "grass.png", 0.27, 0.26, 0.02, 4.0),
        Kn5Material::standard_per_pixel("mat_kerb", "kerb.png", 0.27, 0.26, 0.08, 12.0),
        Kn5Material::standard_per_pixel("mat_wall", "wall.png", 0.27, 0.26, 0.05, 28.0),
        facade_material("mat_facade", "facade.png", [0.15, 0.12, 0.08]),
        Kn5Material::road_markings("mat_markings", "markings.png", 0.30, 0.40, 0.12, 16.0),
        Kn5Material::tree("mat_tree", "tree_atlas.png"),
        Kn5Material::standard_per_pixel("mat_concrete", "concrete.png", 0.27, 0.26, 0.05, 10.0),
        Kn5Material::standard_per_pixel("mat_roof", "roof.png", 0.27, 0.26, 0.06, 12.0),
        Kn5Material::standard_per_pixel(
            "mat_asphalt_worn",
            "asphalt_worn.png",
            0.22,
            0.24,
            0.04,
            8.0,
        )
        .with_normal_map("asphalt_normal.png"),
        Kn5Material::standard_per_pixel("mat_dirt", "dirt.png", 0.27, 0.26, 0.02, 6.0),
        Kn5Material::standard_per_pixel("mat_gravel", "gravel.png", 0.27, 0.26, 0.03, 8.0),
        Kn5Material::standard_per_pixel("mat_pavement", "pavement.png", 0.27, 0.26, 0.06, 14.0),
        Kn5Material::standard_per_pixel("mat_curb", "curb.png", 0.27, 0.26, 0.10, 16.0),
        Kn5Material::standard_per_pixel("mat_shoulder", "shoulder.png", 0.27, 0.26, 0.03, 8.0),
        facade_material("mat_facade_ochre", "facade_ochre.png", [0.15, 0.12, 0.08]),
        facade_material("mat_facade_salmon", "facade_salmon.png", [0.15, 0.12, 0.08]),
        // Inland river water: dark green-brown and only a modest glint over a ripple normal
        // map. A strong specular turns the sheet into a mirror of the sky that reads as a road.
        Kn5Material::standard_per_pixel("mat_water", "water.png", 0.22, 0.26, 0.16, 110.0)
            .with_normal_map("water_normal.png"),
        Kn5Material::standard_per_pixel("mat_stone", "stone.png", 0.27, 0.26, 0.05, 10.0),
        facade_material("mat_facade_stone", "facade_stone.png", [0.15, 0.12, 0.08]),
        Kn5Material::standard_per_pixel("mat_plaster", "plaster.png", 0.27, 0.26, 0.04, 8.0),
        Kn5Material::standard_per_pixel("mat_door", "door.png", 0.22, 0.25, 0.12, 18.0),
        Kn5Material::standard_per_pixel(
            "mat_industrial_wall",
            "industrial_wall.png",
            0.27,
            0.26,
            0.05,
            22.0,
        ),
        Kn5Material::standard_per_pixel(
            "mat_industrial_roof",
            "industrial_roof.png",
            0.27,
            0.26,
            0.05,
            24.0,
        ),
        Kn5Material::standard_per_pixel(
            "mat_industrial_door",
            "industrial_door.png",
            0.28,
            0.50,
            0.22,
            28.0,
        ),
        Kn5Material::emissive("mat_clerestory", "clerestory.png", [0.10, 0.14, 0.18]),
        // The sandstone of a cutting is matte and lit exactly like the banks around it: any brighter
        // and the sun of the game turns it into white plates stuck in the slope. The relief of its beds and its joints goes in its
        // own normal map, painted from the same height field as the diffuse.
        Kn5Material::standard_per_pixel("mat_rock", "rock.png", 0.30, 0.30, 0.02, 4.0)
            .with_normal_map("rock_normal.png"),
        // El losado de una plaza es granito mate y lavado: poca especular y un brillo bajo, no el
        // pulido de una acera nueva.
        Kn5Material::standard_per_pixel("mat_setts", "setts.png", 0.26, 0.24, 0.03, 10.0),
        // La celosía galvanizada del arco y la chapa del cartel son metálicas y mate.
        Kn5Material::standard_per_pixel("mat_truss", "truss.png", 0.42, 0.66, 0.34, 44.0),
        Kn5Material::standard_per_pixel("mat_cone", "traffic_cone.png", 0.46, 0.72, 0.20, 18.0),
        Kn5Material::standard_per_pixel("mat_straw_bale", "straw_bale.png", 0.40, 0.62, 0.02, 6.0),
        Kn5Material::standard_per_pixel("mat_kilometre_post", "kilometre_post.png", 0.38, 0.66, 0.10, 12.0),
        Kn5Material::standard_per_pixel("mat_clock_board", "clock_board.png", 0.40, 0.68, 0.08, 10.0),
        Kn5Material::standard_per_pixel("mat_tent_canvas", "tent_canvas.png", 0.34, 0.58, 0.04, 6.0),
        // Tyre tracks: a dark, matte band blended over the asphalt. Alpha blending, no depth
        // write, so it darkens the surface under it without cutting a hole in the road or
        // shimmering against the carriageway it reuses.
        Kn5Material::road_markings("mat_wear", "wear.png", 0.20, 0.22, 0.0, 6.0),
        // Verge clutter: cut-out vegetation cards and chips of rock in one material, so the whole
        // verge of a chunk is a single draw call.
        Kn5Material::ground_cover("mat_ground_cover", "ground_cover.png"),
        // Decals of the road surface: patches, tar snakes, manholes, the broken edge and the oily
        // centre of a lane, all in one atlas and one alpha-blended material, so a stage of them is
        // one draw call per chunk. No depth write, exactly like the paint they sit next to.
        Kn5Material::road_markings("mat_decals", "decals.png", 0.20, 0.26, 0.03, 10.0),
        // Las fachadas del pueblo: the wall is a plain surface and every window, door, shutter,
        // quoin and shadow band is a quad of this atlas. The normal map gives the sill, the
        // reveals and the joints the relief the sun needs to draw them.
        facade_material("mat_facade_atlas", "facade_atlas.png", [0.05, 0.04, 0.03])
            .with_normal_map("facade_atlas_normal.png"),
        // The same atlas, cut out: the balcony railing is a card of forged iron and the wall
        // behind it has to show through the gaps.
        Kn5Material::ground_cover("mat_facade_iron", "facade_atlas.png"),
        // The shadow an eave casts on the wall under it: a band that darkens the render without
        // hiding it, so it blends instead of writing depth.
        Kn5Material::road_markings("mat_eave_shade", "facade_atlas.png", 0.0, 1.0, 0.0, 1.0),
        // Rough stone masonry of the yard walls and the rubble-built houses.
        Kn5Material::standard_per_pixel("mat_stone_rubble", "stone_rubble.png", 0.27, 0.26, 0.05, 10.0),
        // Fired clay brickwork.
        Kn5Material::standard_per_pixel("mat_brick", "brick.png", 0.26, 0.26, 0.04, 8.0),
        // Galvanised steel: the beam of the guardrail and its posts are zinc, not stone. The
        // spangle of the coating is the albedo, and the specular of the metal is what keeps them
        // from reading as two grey lumps beside the road.
        Kn5Material::standard_per_pixel(
            "mat_galvanised",
            "galvanised.png",
            0.40,
            0.62,
            0.45,
            42.0,
        ),
        // The white edge post: white paint, a black band and an amber reflector. Matte, because a
        // post is read by its shape and not by a highlight.
        Kn5Material::standard_per_pixel(
            "mat_delineator_post",
            "delineator_post.png",
            0.42,
            0.70,
            0.10,
            14.0,
        ),
    ]
}

/// Painted banners of the two ends of a stage: white board, the word of the line and the credit.
///
/// They are not part of the default set because the word depends on the end the arch marks, and
/// only a stage carries an arch at all; [`crate::banner::banner_png`] paints them on demand.
pub fn gantry_banner_materials() -> Vec<(Kn5Material, Kn5Texture)> {
    use crate::banner::{banner_png, BannerKind};
    let mut out = Vec::with_capacity(2);
    for (kind, material) in [
        (BannerKind::Start, "mat_gantry_start"),
        (BannerKind::Finish, "mat_gantry_finish"),
    ] {
        let Ok(png) = banner_png(kind, "TerraCorsa") else {
            continue;
        };
        out.push((
            Kn5Material::standard_per_pixel(material, kind.texture_name(), 0.44, 0.74, 0.06, 12.0),
            Kn5Texture::new(kind.texture_name(), png),
        ));
    }
    out
}

/// Builds a material matching a standard surface's shading properties, bound to a custom texture.
///
/// Every slot of the base other than its diffuse survives: a tone sheet of the asphalt keeps the
/// relief of the surface it was tinted from instead of dropping to a flat `ksPerPixel`.
pub fn build_surface_material(
    base_material_name: &str,
    material_name: impl Into<String>,
    texture_name: impl Into<String>,
) -> Kn5Material {
    let mut mat = generate_default_materials()
        .into_iter()
        .find(|m| m.name == base_material_name)
        .unwrap_or_else(|| {
            Kn5Material::standard_per_pixel(base_material_name, "", 0.30, 0.54, 0.06, 12.0)
        });
    mat.name = material_name.into();
    let others: Vec<TextureMapping> = mat
        .texture_mappings
        .drain(..)
        .filter(|mapping| !mapping.name.eq_ignore_ascii_case("txDiffuse"))
        .collect();
    mat.texture_mappings = vec![TextureMapping::diffuse(texture_name)];
    mat.texture_mappings.extend(others);
    mat
}

/// Encodes a deterministic procedural RGBA PNG texture for the given surface type.
///
/// Textures are seamless by construction: the painters in [`crate::textures`] only use noise
/// that wraps on the tile border.
pub fn generate_procedural_png(kind: ProceduralTextureKind, size: u32) -> Result<Vec<u8>> {
    let size = size.max(8);
    // The tree atlas is the one texture that is not square: `size` is its width and the height
    // follows from the 4 x 8 grid so every cell stays square and a crown keeps its shape.
    if kind == ProceduralTextureKind::TreeAtlas {
        let height = (size * TREE_ATLAS_ROWS / TREE_ATLAS_COLUMNS).max(8);
        let rgba = crate::textures::paint_tree_atlas(size);
        return encode_rgba_png(size, height, &rgba);
    }
    // The ground-cover atlas is a 4 x 2 grid of square cells of `size / 4` pixels.
    if kind == ProceduralTextureKind::GroundCover {
        let height = (size * GROUND_COVER_ROWS / GROUND_COVER_COLUMNS).max(8);
        let rgba = crate::textures::paint_ground_cover_atlas(size);
        return encode_rgba_png(size, height, &rgba);
    }
    // The carriageway normal map is derived from a whole height buffer, not painted texel by
    // texel, so its gradients are the ones the tile would give on a real surface.
    if kind == ProceduralTextureKind::AsphaltNormal {
        let rgba = crate::textures::paint_asphalt_normal(size);
        return encode_rgba_png(size, size, &rgba);
    }
    if kind == ProceduralTextureKind::RockNormal {
        let rgba = crate::textures::paint_rock_normal(size);
        return encode_rgba_png(size, size, &rgba);
    }
    let rgba = crate::textures::paint(kind, size);
    encode_rgba_png(size, size, &rgba)
}

/// Encodes a procedural RGBA PNG texture tinted with `tint_rgb`.
pub fn generate_tinted_procedural_png(
    kind: ProceduralTextureKind,
    size: u32,
    tint_rgb: [u8; 3],
) -> Result<Vec<u8>> {
    let size = size.max(8);
    let rgba = crate::textures::paint_tinted(kind, size, tint_rgb);
    encode_rgba_png(size, size, &rgba)
}

/// Column count of the procedural sign atlas.
pub const SIGN_ATLAS_COLUMNS: u32 = 8;

/// Row count of the procedural sign atlas.
pub const SIGN_ATLAS_ROWS: u32 = 4;

/// Number of painted cells in the procedural sign atlas.
pub const SIGN_ATLAS_CELLS: u32 = SIGN_ATLAS_COLUMNS * SIGN_ATLAS_ROWS;

/// Default resolution (px) of the procedural sign atlas.
///
/// 2048 x 1024 leaves 256 px per sign, a power of two and enough for the anti-aliased glyphs
/// and the 48-sided plate. The 8x4 grid also makes room for the S-500/S-510 plates without a
/// second material.
pub const SIGN_ATLAS_SIZE: u32 = 2048;

/// Height (px) of the sign atlas; the cells stay square with the 8x4 grid.
pub const SIGN_ATLAS_HEIGHT: u32 = SIGN_ATLAS_SIZE * SIGN_ATLAS_ROWS / SIGN_ATLAS_COLUMNS;

/// Atlas cell holding the Spanish `STOP` octagon (`R-2`).
pub const SIGN_CELL_STOP: u32 = 0;
/// Atlas cell holding the `CEDA EL PASO` inverted triangle (`R-1`).
pub const SIGN_CELL_YIELD: u32 = 1;
/// First atlas cell of the DGT speed-limit ladder (`20`, `30`, ... `120`).
pub const SIGN_CELL_SPEED_FIRST: u32 = 2;
/// Atlas cell holding a left-bending chevron board.
pub const SIGN_CELL_CHEVRON_LEFT: u32 = 12;
/// Atlas cell holding a right-bending chevron board.
pub const SIGN_CELL_CHEVRON_RIGHT: u32 = 13;
/// Atlas cell holding the generic blue information plate.
pub const SIGN_CELL_BLUE_PLATE: u32 = 14;
/// Atlas cell holding the flat gray back of a sign plate.
pub const SIGN_CELL_BACK: u32 = 15;
/// Atlas cell holding the white `S-500` town entry plate.
pub const SIGN_CELL_TOWN_ENTRY: u32 = 16;
/// Atlas cell holding the white `S-510` town exit plate with the red stripe.
pub const SIGN_CELL_TOWN_EXIT: u32 = 17;
/// Atlas cell holding the `P-13a` right curve warning triangle.
pub const SIGN_CELL_WARNING_CURVE_RIGHT: u32 = 18;
/// Atlas cell holding the `P-13b` left curve warning triangle.
pub const SIGN_CELL_WARNING_CURVE_LEFT: u32 = 19;
/// Atlas cell holding the `P-14a` successive curves (first right) warning triangle.
pub const SIGN_CELL_WARNING_CURVES_RIGHT: u32 = 20;
/// Atlas cell holding the `P-14b` successive curves (first left) warning triangle.
pub const SIGN_CELL_WARNING_CURVES_LEFT: u32 = 21;
/// Atlas cell holding the `P-17` road narrowing warning triangle.
pub const SIGN_CELL_WARNING_NARROWING: u32 = 22;
/// Atlas cell holding the `P-7` gated level crossing warning triangle.
pub const SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS: u32 = 23;
/// Atlas cell holding the `P-8` ungated level crossing warning triangle.
pub const SIGN_CELL_WARNING_LEVEL_CROSSING: u32 = 24;
/// Atlas cell holding the `P-16a` steep descent warning triangle.
pub const SIGN_CELL_WARNING_STEEP_DESCENT: u32 = 25;
/// Atlas cell holding the `P-16b` steep ascent warning triangle.
pub const SIGN_CELL_WARNING_STEEP_ASCENT: u32 = 26;
/// Atlas cell holding the `R-101` no-entry disc.
pub const SIGN_CELL_NO_ENTRY: u32 = 27;
/// Atlas cell holding the stage arrow board pointing to the driver's left.
pub const SIGN_CELL_STAGE_LEFT: u32 = 28;
/// Atlas cell holding the stage arrow board pointing to the driver's right.
pub const SIGN_CELL_STAGE_RIGHT: u32 = 29;
/// Atlas cell holding the stage arrow board pointing straight on.
pub const SIGN_CELL_STAGE_AHEAD: u32 = 30;

/// Column count of the procedural tree atlas.
pub const TREE_ATLAS_COLUMNS: u32 = 4;

/// Row count of the procedural tree atlas.
///
/// Eight rows of four square cells: ten species silhouettes, eighteen foliage cards and the bark
/// tiles. Four of the foliage cells belong to the conifers: a second whole tree and one bough of
/// each pine (see [`crate::conifer`]). The grid grew from 4 x 4 to 4 x 8 when the species list
/// did; the cells stayed 512 px so the leaves kept their detail, and the texture grew taller
/// instead of wider. It stays at 4 x 8 on purpose: the writer fits every texture to a
/// power-of-two size, and a taller grid would be rescaled and squash the cells.
pub const TREE_ATLAS_ROWS: u32 = 8;

/// Number of painted cells in the 4x8 procedural tree atlas:
/// - `0..=9`: full-tree silhouettes for distant LOD1 billboards (`Pine`, `Poplar`, `Oak`,
///   `Roble`, `Shrub`, `Laricio`, `Sabina`, `Olmo`, `Sauce`, `Broom`)
/// - `10..=13`: the second whole tree and one bough of each pine
/// - `14..=27`: foliage cards for 3D LOD0 crowns (with tonal variants)
/// - `28..=31`: seamless opaque bark tiles for 3D LOD0 trunks (the two used ones and two spare
///   tones, so a new species never has to move the bark cells)
pub const TREE_ATLAS_CELLS: u32 = TREE_ATLAS_COLUMNS * TREE_ATLAS_ROWS;

/// Number of full-tree species silhouettes in the tree atlas.
pub const TREE_ATLAS_SPECIES_CELLS: u32 = 10;

/// Number of foliage bough/cluster cards painted after the species silhouettes.
pub const TREE_ATLAS_FOLIAGE_CELLS: u32 = 18;

/// Resolution (px) of the procedural tree atlas width (1024 px per cell in the 4x8 grid).
///
/// A near tree fills a third of the screen with one bough card, and at 512 px per cell a card seen
/// from two metres was an enlarged blur. The atlas is painted once per build on every thread, so
/// the four times the pixels cost a few seconds; the texture costs 33 MB as BC3 in the `.kn5`
/// (8 MB at 512 px cells) for all the vegetation of the track, against the five 4096 px atlases
/// the reference track of the measurements ships split by height class.
pub const TREE_ATLAS_SIZE: u32 = 4096;

/// Height (px) of the procedural tree atlas: as tall as the 4 x 8 grid needs so the cells stay
/// square and a crown is not painted squashed.
pub const TREE_ATLAS_HEIGHT: u32 = TREE_ATLAS_SIZE * TREE_ATLAS_ROWS / TREE_ATLAS_COLUMNS;

/// Atlas cell holding the full-tree silhouette of an umbrella pine (`LOD1`).
pub const TREE_CELL_PINE_SILHOUETTE: u32 = 0;
/// Atlas cell holding the full-tree silhouette of a riparian poplar (`LOD1`).
pub const TREE_CELL_POPLAR_SILHOUETTE: u32 = 1;
/// Atlas cell holding the full-tree silhouette of a holm oak (`LOD1`).
pub const TREE_CELL_OAK_SILHOUETTE: u32 = 2;
/// Atlas cell holding the full-tree silhouette of a deciduous oak (`LOD1`).
pub const TREE_CELL_ROBLE_SILHOUETTE: u32 = 3;
/// Atlas cell holding the full-tree silhouette of a low Mediterranean shrub (`LOD1`).
pub const TREE_CELL_SHRUB_SILHOUETTE: u32 = 4;
/// Atlas cell holding the full-tree silhouette of a black pine (`LOD1`).
pub const TREE_CELL_LARICIO_SILHOUETTE: u32 = 5;
/// Atlas cell holding the full-tree silhouette of a Spanish juniper (`LOD1`).
pub const TREE_CELL_SABINA_SILHOUETTE: u32 = 6;
/// Atlas cell holding the full-tree silhouette of an elm (`LOD1`).
pub const TREE_CELL_OLMO_SILHOUETTE: u32 = 7;
/// Atlas cell holding the full-tree silhouette of a willow (`LOD1`).
pub const TREE_CELL_SAUCE_SILHOUETTE: u32 = 8;
/// Atlas cell holding the full-tree silhouette of a low thorny broom cushion (`LOD1`).
pub const TREE_CELL_BROOM_SILHOUETTE: u32 = 9;
/// The second whole umbrella pine, so a wood does not repeat one outline.
pub const TREE_CELL_PINE_SILHOUETTE_B: u32 = 10;
/// One bough of the umbrella pine seen from above, worn by the boughs of the near crown.
pub const TREE_CELL_PINE_BOUGH: u32 = 11;
/// The second whole black pine.
pub const TREE_CELL_LARICIO_SILHOUETTE_B: u32 = 12;
/// One bough of the black pine seen from above.
pub const TREE_CELL_LARICIO_BOUGH: u32 = 13;
/// First poplar foliage cluster cell (`LOD0`).
pub const TREE_CELL_POPLAR_FOLIAGE_A: u32 = 14;
/// Second poplar foliage cluster cell (`LOD0`, brighter green-gold variant).
pub const TREE_CELL_POPLAR_FOLIAGE_B: u32 = 15;
/// First willow foliage cluster cell (`LOD0`).
pub const TREE_CELL_SAUCE_FOLIAGE_A: u32 = 16;
/// Second willow foliage cluster cell (`LOD0`, silvery pale variant).
pub const TREE_CELL_SAUCE_FOLIAGE_B: u32 = 17;
/// First holm oak foliage cluster cell (`LOD0`).
pub const TREE_CELL_OAK_FOLIAGE_A: u32 = 18;
/// Second holm oak foliage cluster cell (`LOD0`, dusty sage variant).
pub const TREE_CELL_OAK_FOLIAGE_B: u32 = 19;
/// First deciduous oak (`roble`) foliage cluster cell (`LOD0`).
pub const TREE_CELL_ROBLE_FOLIAGE_A: u32 = 20;
/// Second deciduous oak (`roble`) foliage cluster cell (`LOD0`, warm olive variant).
pub const TREE_CELL_ROBLE_FOLIAGE_B: u32 = 21;
/// First elm foliage cluster cell (`LOD0`).
pub const TREE_CELL_OLMO_FOLIAGE_A: u32 = 22;
/// Second elm foliage cluster cell (`LOD0`, yellow-green variant).
pub const TREE_CELL_OLMO_FOLIAGE_B: u32 = 23;
/// First juniper foliage cluster cell (`LOD0`, blue-green scale foliage).
pub const TREE_CELL_SABINA_FOLIAGE_A: u32 = 24;
/// Second juniper foliage cluster cell (`LOD0`, grey-green variant).
pub const TREE_CELL_SABINA_FOLIAGE_B: u32 = 25;
/// Shrub (`matorral`) foliage cluster cell (`LOD0`).
pub const TREE_CELL_SHRUB_FOLIAGE: u32 = 26;
/// Broom (`aliaga`, `romero`) foliage cluster cell (`LOD0`).
pub const TREE_CELL_BROOM_FOLIAGE: u32 = 27;
/// Seamless dark furrowed bark tile for pine, oak and shrub trunks (`LOD0`).
pub const TREE_CELL_BARK_DARK: u32 = 28;
/// Seamless pale grey-silver furrowed bark tile for poplar and willow trunks (`LOD0`).
pub const TREE_CELL_BARK_PALE: u32 = 29;

/// Whether an atlas cell is one of the opaque bark tiles (the two in use and the spare tones).
pub fn tree_atlas_is_bark_cell(index: u32) -> bool {
    index >= TREE_CELL_BARK_DARK
}

/// Whether an atlas cell carries foliage (silhouettes, bough cards and whorl plates), as opposed
/// to an opaque bark tile.
pub fn tree_atlas_is_foliage_cell(index: u32) -> bool {
    index < TREE_CELL_BARK_DARK
}

/// Crown width of each silhouette as a fraction of its height, in [`TREE_ATLAS_SPECIES_CELLS`]
/// order (umbrella pine, tall narrow poplar, round holm oak, broad deciduous oak, low shrub,
/// narrow black pine, squat juniper, vase-shaped elm, drooping willow, low broom cushion).
/// The crossed planes of a distant tree take their width from here so the leaves keep the shape
/// they were painted with.
pub const TREE_SPECIES_WIDTH_RATIO: [f32; 10] =
    [0.80, 0.40, 0.88, 0.92, 1.35, 0.62, 0.72, 0.86, 1.02, 1.25];

/// UV rectangle `[u0, v0, u1, v1]` of one tree-atlas cell (paint order is row-major).
pub fn tree_atlas_uv(index: u32) -> [f32; 4] {
    let index = index.min(TREE_ATLAS_CELLS - 1);
    let col = index % TREE_ATLAS_COLUMNS;
    let row = index / TREE_ATLAS_COLUMNS;
    let du = 1.0 / TREE_ATLAS_COLUMNS as f32;
    let dv = 1.0 / TREE_ATLAS_ROWS as f32;
    [
        col as f32 * du,
        row as f32 * dv,
        (col + 1) as f32 * du,
        (row + 1) as f32 * dv,
    ]
}

/// UV rectangle `[u0, v0, u1, v1]` of one tree-atlas cell inset by `inset_frac` of the cell size
/// on each edge, preventing bilinear/mipmap bleeding from neighboring atlas cells.
pub fn tree_atlas_uv_inset(index: u32, inset_frac: f32) -> [f32; 4] {
    let [u0, v0, u1, v1] = tree_atlas_uv(index);
    let du = (u1 - u0) * inset_frac.clamp(0.0, 0.25);
    let dv = (v1 - v0) * inset_frac.clamp(0.0, 0.25);
    [u0 + du, v0 + dv, u1 - du, v1 - dv]
}

/// Column count of the decal atlas.
///
/// The decals laid over the carriageway share one sheet and one material, so a whole stage of
/// patches, tar snakes and manholes costs a single draw call per chunk. The mesh generator of the
/// road solver samples the same grid, and a test of the pipeline keeps both sides in step.
pub const DECAL_ATLAS_COLUMNS: u32 = 4;

/// Row count of the decal atlas.
pub const DECAL_ATLAS_ROWS: u32 = 4;

/// Width (px) of the decal atlas: 256 px per cell, the size of a repair patch seen from the car.
pub const DECAL_ATLAS_SIZE: u32 = 1024;

/// Repair patch of fresh mix: darker and smoother than the road, its joint sealed with tar.
pub const DECAL_CELL_PATCH_DARK: u32 = 0;
/// Surface dressing (chip seal): paler, coarser, ragged edge.
pub const DECAL_CELL_PATCH_CHIPSEAL: u32 = 1;
/// Tar-sealed crack running along `u`, periodic so a long crack continues across tiles.
pub const DECAL_CELL_TAR_CRACK: u32 = 2;
/// Cast-iron manhole cover, the kind a village street has in the middle of the lane.
pub const DECAL_CELL_MANHOLE: u32 = 3;
/// Broken edge of the asphalt: `v = 0` sound surface, `v = 1` loose stones.
pub const DECAL_CELL_BROKEN_EDGE: u32 = 4;
/// Oily, unpolished centre of a lane.
pub const DECAL_CELL_LANE_OIL: u32 = 5;

/// UV rectangle `[u0, v0, u1, v1]` of one decal-atlas cell (paint order is row-major).
pub fn decal_uv(index: u32) -> [f32; 4] {
    let col = index % DECAL_ATLAS_COLUMNS;
    let row = index / DECAL_ATLAS_COLUMNS;
    let du = 1.0 / DECAL_ATLAS_COLUMNS as f32;
    let dv = 1.0 / DECAL_ATLAS_ROWS as f32;
    [
        col as f32 * du,
        row as f32 * dv,
        (col + 1) as f32 * du,
        (row + 1) as f32 * dv,
    ]
}

/// Column count of the ground-cover atlas.
pub const GROUND_COVER_COLUMNS: u32 = 4;

/// Row count of the ground-cover atlas.
pub const GROUND_COVER_ROWS: u32 = 2;

/// Number of painted cells in the ground-cover atlas.
pub const GROUND_COVER_CELLS: u32 = GROUND_COVER_COLUMNS * GROUND_COVER_ROWS;

/// Width (px) of the procedural ground-cover atlas: 128 px per cell.
pub const GROUND_COVER_SIZE: u32 = 512;

/// Height (px) of the ground-cover atlas, so its cells stay square like the tree atlas ones.
pub const GROUND_COVER_HEIGHT: u32 = GROUND_COVER_SIZE * GROUND_COVER_ROWS / GROUND_COVER_COLUMNS;

/// Sun-bleached grass tuft, the card that fills the dry verge.
pub const GROUND_CELL_TUFT_DRY: u32 = 0;
/// Green grass tuft for the shady and irrigated stretches of the same verge.
pub const GROUND_CELL_TUFT_GREEN: u32 = 1;
/// Low scrub clump (matorral) of the dark green patches of the photo.
pub const GROUND_CELL_SCRUB: u32 = 2;
/// Thorny broom cushion (aliaga), the yellow-green wave of the open hillside.
pub const GROUND_CELL_BROOM: u32 = 3;
/// Loose stones and grit, painted on the small pebbles of the verge.
pub const GROUND_CELL_PEBBLE: u32 = 4;
/// Fractured rock face, painted on the outcrops.
pub const GROUND_CELL_ROCK: u32 = 5;
/// Bare earth with its own grain, for the tufts and stones sitting on a worn patch.
pub const GROUND_CELL_EARTH: u32 = 6;
/// Dark leaf litter under the trees of the photo.
pub const GROUND_CELL_LITTER: u32 = 7;

/// UV rectangle `[u0, v0, u1, v1]` of one ground-cover-atlas cell (paint order is row-major).
pub fn ground_cover_uv(index: u32) -> [f32; 4] {
    let index = index.min(GROUND_COVER_CELLS - 1);
    let col = index % GROUND_COVER_COLUMNS;
    let row = index / GROUND_COVER_COLUMNS;
    let du = 1.0 / GROUND_COVER_COLUMNS as f32;
    let dv = 1.0 / GROUND_COVER_ROWS as f32;
    [
        col as f32 * du,
        row as f32 * dv,
        (col + 1) as f32 * du,
        (row + 1) as f32 * dv,
    ]
}

/// UV rectangle of one ground-cover cell inset on each edge, so a card never samples the
/// neighbour cell when the mip chain widens.
pub fn ground_cover_uv_inset(index: u32, inset_frac: f32) -> [f32; 4] {
    let [u0, v0, u1, v1] = ground_cover_uv(index);
    let du = (u1 - u0) * inset_frac.clamp(0.0, 0.25);
    let dv = (v1 - v0) * inset_frac.clamp(0.0, 0.25);
    [u0 + du, v0 + dv, u1 - du, v1 - dv]
}

/// UV rectangle `[u0, v0, u1, v1]` of one sign-atlas cell (paint order is row-major).
pub fn sign_atlas_uv(index: u32) -> [f32; 4] {
    let index = index.min(SIGN_ATLAS_CELLS - 1);
    let col = index % SIGN_ATLAS_COLUMNS;
    let row = index / SIGN_ATLAS_COLUMNS;
    let du = 1.0 / SIGN_ATLAS_COLUMNS as f32;
    let dv = 1.0 / SIGN_ATLAS_ROWS as f32;
    [
        col as f32 * du,
        row as f32 * dv,
        (col + 1) as f32 * du,
        (row + 1) as f32 * dv,
    ]
}

/// Material index map returned by [`append_prop_assets`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PropAssetIndices {
    pub sign: usize,
    pub post: usize,
    pub lamp_post: usize,
    pub lamp: usize,
    pub signal_head: usize,
    pub signal_red: usize,
    pub signal_off: usize,
    /// One index per town-name plate, in `PropMaterial::SignTown` slot order (`2 * name + exit`).
    pub town: Vec<usize>,
    /// One index per painted junction/village board, in `PropMaterial::SignBoard` slot order.
    pub board: Vec<usize>,
}

const PROP_TEXTURES: [(&str, [u8; 4]); 5] = [
    ("prop_lamp.png", [255, 224, 176, 255]),
    ("prop_lamp_post.png", [72, 76, 80, 255]),
    ("prop_signal_head.png", [38, 38, 40, 255]),
    ("prop_signal_red.png", [236, 32, 24, 255]),
    ("prop_signal_off.png", [26, 26, 26, 255]),
];

const PROP_MATERIALS: [&str; 7] = [
    "mat_sign",
    "mat_post",
    "mat_lamp",
    "mat_signal_head",
    "mat_signal_red",
    "mat_signal_off",
    "mat_lamp_post",
];

static PROP_TEXTURES_CACHE: OnceLock<Vec<Kn5Texture>> = OnceLock::new();
static TOWN_PLATE_CACHE: OnceLock<std::sync::Mutex<HashMap<String, Vec<Kn5Texture>>>> =
    OnceLock::new();
static SIGN_ATLAS_1024: OnceLock<Vec<u8>> = OnceLock::new();
static SIGN_ATLAS_512: OnceLock<Vec<u8>> = OnceLock::new();

fn sign_atlas_cached(size: u32) -> Result<Vec<u8>> {
    let slot = if size == 1024 {
        Some(&SIGN_ATLAS_1024)
    } else if size == 512 {
        Some(&SIGN_ATLAS_512)
    } else {
        None
    };
    if let Some(cache) = slot {
        if let Some(cached) = cache.get() {
            return Ok(cached.clone());
        }
        let generated = paint_sign_atlas(size)?;
        let _ = cache.set(generated.clone());
        return Ok(generated);
    }
    paint_sign_atlas(size)
}

/// Generates the procedural `sign_atlas.png` (2048 x 1024 at full size).
///
/// The atlas holds every DGT face drawn by the track builder and is cached in-process:
/// `STOP`, `CEDA EL PASO`, the `20..120` speed ladder, curve chevrons, a generic blue plate,
/// the `S-500`/`S-510` town plates and the gray back used by the reverse side of every plate.
/// `size` is the atlas width; the height follows from the 8x4 grid so the cells stay square.
pub fn sign_atlas_png(size: u32) -> Result<Vec<u8>> {
    sign_atlas_cached(size.max(64))
}

/// Returns the shared prop textures (`sign_atlas.png` plus the galvanized post texture, the dark
/// paint of the lamp columns and the flat paint swatches used by lamp lenses and signal heads),
/// generating them on first use.
pub fn prop_textures() -> Result<Vec<Kn5Texture>> {
    if let Some(cached) = PROP_TEXTURES_CACHE.get() {
        return Ok(cached.clone());
    }
    let mut out = Vec::with_capacity(PROP_TEXTURES.len() + 2);
    out.push(Kn5Texture::new(
        "sign_atlas.png",
        sign_atlas_cached(SIGN_ATLAS_SIZE)?,
    ));
    out.push(Kn5Texture::new(
        "prop_post.png",
        encode_rgba_png(128, 128, &crate::textures::galvanized_steel(128))?,
    ));
    for (name, rgba) in PROP_TEXTURES {
        out.push(Kn5Texture::new(name, solid_png(8, rgba)?));
    }
    let _ = PROP_TEXTURES_CACHE.set(out.clone());
    Ok(out)
}

/// Replaces `sign_atlas.png` in `scene` with a pre-rendered PNG (e.g. built from downloaded
/// official SVGs at the profile's cell resolution). Returns `false` if the scene draws no signs.
pub fn apply_sign_atlas(scene: &mut Kn5Scene, png: &[u8]) -> bool {
    let bound = scene.materials.iter().any(|material| {
        material
            .texture_mappings
            .iter()
            .any(|mapping| mapping.texture_name == "sign_atlas.png")
    });
    if !bound {
        return false;
    }
    match scene
        .textures
        .iter_mut()
        .find(|texture| texture.name == "sign_atlas.png")
    {
        Some(texture) => {
            texture.active = true;
            texture.data = png.to_vec();
            true
        }
        None => false,
    }
}

/// Appends the shared prop textures and materials to `scene` and returns their indices.
///
/// Every traffic sign shares `mat_sign` (the atlas), every pole shares `mat_post`, and the lamp
/// lenses and signal heads get one material each, so a whole track needs a handful of materials
/// no matter how many signs it carries. `town_names` adds one painted plate pair (`S-500` and
/// `S-510`) per town. The operation is idempotent.
pub fn append_prop_assets(
    scene: &mut Kn5Scene,
    town_names: &[String],
) -> Result<PropAssetIndices> {
    append_prop_assets_with_boards(scene, town_names, &[])
}

/// [`append_prop_assets`] with the painted junction/village boards (`S-200` direction and
/// confirmation boards) in addition to the town plates.
pub fn append_prop_assets_with_boards(
    scene: &mut Kn5Scene,
    town_names: &[String],
    boards: &[crate::sign_board::SignBoard],
) -> Result<PropAssetIndices> {
    for texture in prop_textures()? {
        if !scene.textures.iter().any(|t| t.name == texture.name) {
            scene.textures.push(texture);
        }
    }
    for texture in town_plate_textures(town_names)? {
        if !scene.textures.iter().any(|t| t.name == texture.name) {
            scene.textures.push(texture);
        }
    }
    for texture in crate::sign_board::sign_board_textures(boards)? {
        if !scene.textures.iter().any(|t| t.name == texture.name) {
            scene.textures.push(texture);
        }
    }

    let mut materials = vec![
        Kn5Material::standard_per_pixel("mat_sign", "sign_atlas.png", 0.50, 0.88, 0.22, 24.0),
        Kn5Material::standard_per_pixel("mat_post", "prop_post.png", 0.36, 0.68, 0.62, 52.0),
        Kn5Material::emissive("mat_lamp", "prop_lamp.png", [0.85, 0.68, 0.38]),
        Kn5Material::standard_per_pixel(
            "mat_lamp_post",
            "prop_lamp_post.png",
            0.22,
            0.42,
            0.22,
            16.0,
        ),
        Kn5Material::standard_per_pixel(
            "mat_signal_head",
            "prop_signal_head.png",
            0.3,
            0.6,
            0.12,
            10.0,
        ),
        Kn5Material::emissive("mat_signal_red", "prop_signal_red.png", [1.0, 0.12, 0.08]),
        Kn5Material::standard_per_pixel(
            "mat_signal_off",
            "prop_signal_off.png",
            0.22,
            0.4,
            0.06,
            6.0,
        ),
    ];
    for slot in 0..(town_names.len() * 2) {
        materials.push(Kn5Material::standard_per_pixel(
            format!("mat_sign_town_{slot}"),
            town_plate_texture_name(slot),
            0.55,
            0.92,
            0.35,
            42.0,
        ));
    }
    for slot in 0..boards.len() {
        materials.push(Kn5Material::standard_per_pixel(
            format!("mat_sign_board_{slot}"),
            crate::sign_board::sign_board_texture_name(slot),
            0.55,
            0.92,
            0.35,
            42.0,
        ));
    }
    for material in materials.drain(..) {
        if !scene.materials.iter().any(|m| m.name == material.name) {
            scene.materials.push(material);
        }
    }

    let index_of = |name: &str| {
        scene
            .materials
            .iter()
            .position(|m| m.name == name)
            .unwrap_or(0)
    };
    Ok(PropAssetIndices {
        sign: index_of(PROP_MATERIALS[0]),
        post: index_of(PROP_MATERIALS[1]),
        lamp_post: index_of(PROP_MATERIALS[6]),
        lamp: index_of(PROP_MATERIALS[2]),
        signal_head: index_of(PROP_MATERIALS[3]),
        signal_red: index_of(PROP_MATERIALS[4]),
        signal_off: index_of(PROP_MATERIALS[5]),
        town: (0..(town_names.len() * 2))
            .map(|slot| index_of(&format!("mat_sign_town_{slot}")))
            .collect(),
        board: (0..boards.len())
            .map(|slot| index_of(&format!("mat_sign_board_{slot}")))
            .collect(),
    })
}

/// Width and height of one painted town plate texture. Both are powers of two so the `.kn5` DDS
/// conversion never rescales it (which would stretch the name); the 3:1 plate is painted in the
/// central band (checked by `town_plate_uv`), the same trick the atlas uses for the town cells.
pub const TOWN_PLATE_WIDTH: u32 = 1024;
pub const TOWN_PLATE_HEIGHT: u32 = 512;
/// Fraction of the texture height the 3:1 plate occupies: `2/3` of 512 px keeps 1024 x 341.
pub const TOWN_PLATE_BAND_HALF: f32 = 2.0 / 3.0;

/// UV rectangle of the 3:1 plate inside its power-of-two texture.
pub fn town_plate_uv() -> [f32; 4] {
    [0.0, 1.0 / 6.0, 1.0, 5.0 / 6.0]
}

/// Texture name of one town plate slot (`2 * name index + exit`).
pub fn town_plate_texture_name(slot: usize) -> String {
    format!("sign_town_{slot}.png")
}

/// Paints the town plates for the names of this track: two textures per name, entry and exit, in
/// the slot order [`PropMaterial::SignTown`] uses. The name is set in the official CCRIGE typeface
/// by [`SignFont`]; when the font cannot be loaded or has no glyph for the name the function fails,
/// so a plate is never exported blank.
pub fn town_plate_textures(names: &[String]) -> Result<Vec<Kn5Texture>> {
    if names.is_empty() {
        return Ok(Vec::new());
    }
    let key = names.join("\u{1f}");
    let cache = TOWN_PLATE_CACHE.get_or_init(|| std::sync::Mutex::new(HashMap::new()));
    if let Ok(guard) = cache.lock() {
        if let Some(cached) = guard.get(&key) {
            return Ok(cached.clone());
        }
    }
    let font = SignFont::load()?;
    let mut out = Vec::with_capacity(names.len() * 2);
    for (index, name) in names.iter().enumerate() {
        let name = name.trim();
        if name.is_empty() {
            return Err(AcFormatsError::SignFontUnavailable(
                "una placa de poblado sin nombre no se puede rotular".to_string(),
            ));
        }
        for exit in [false, true] {
            let slot = index * 2 + usize::from(exit);
            out.push(Kn5Texture::new(
                town_plate_texture_name(slot),
                paint_town_plate(&font, name, exit)?,
            ));
        }
    }
    if let Ok(mut guard) = cache.lock() {
        guard.insert(key, out.clone());
    }
    Ok(out)
}

/// Paints one `S-500` (entry, `exit == false`) or `S-510` (exit, red diagonal band over the name)
/// plate with its town name centred.
fn paint_town_plate(font: &SignFont, name: &str, exit: bool) -> Result<Vec<u8>> {
    const WHITE: [u8; 4] = [242, 242, 238, 255];
    const BLACK: [u8; 4] = [26, 26, 26, 255];
    let red = SPAIN_SIGN_STYLE.red;
    let (width, height) = (TOWN_PLATE_WIDTH, TOWN_PLATE_HEIGHT);
    let mut canvas = PlateCanvas::new(width, height);
    canvas.fill(WHITE);
    let band = TOWN_PLATE_BAND_HALF;
    // The Spanish village plate is white with a red border (orla), thick enough to read as red
    // from the road.
    let frame = [[-1.0, -band], [1.0, -band], [1.0, band], [-1.0, band]];
    canvas.fill_polygon(&frame, red);
    canvas.fill_rect(
        -0.97,
        -band + 0.045,
        0.97,
        band - 0.045,
        WHITE,
    );

    // The S-510 band runs under the letters: the name stays readable on top of it.
    if exit {
        canvas.fill_polygon(
            &[
                [-0.97, -0.30 * band],
                [0.97, 0.20 * band],
                [0.97, -0.02 * band],
                [-0.97, -0.52 * band],
            ],
            red,
        );
    }
    // The name in capitals, as large as the plate takes.
    let name = name.to_uppercase();
    let name = name.as_str();
    let mut glyph_px = height as f32 * band * 0.80;
    let mut mask = font.render_text(name, glyph_px).ok_or_else(|| {
        AcFormatsError::SignFontUnavailable(format!(
            "la tipografía no tiene glifos para «{name}»"
        ))
    })?;
    while mask.width as f32 > width as f32 * 0.88 && glyph_px > 8.0 {
        glyph_px *= 0.9;
        mask = font.render_text(name, glyph_px).ok_or_else(|| {
            AcFormatsError::SignFontUnavailable(format!(
                "la tipografía no tiene glifos para «{name}»"
            ))
        })?;
    }
    canvas.draw_mask(&mask, [0.0, 0.0], BLACK);
    encode_rgba_png(width, height, &canvas.rgba)
}

/// Small painter for a named plate: normalized `[-1, 1]` coordinates, `+Y` up, row 0 at the top
/// of the texture, four samples per pixel so the frame and the diagonal band stay smooth.
struct PlateCanvas {
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

impl PlateCanvas {
    fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            rgba: vec![0; (width * height * 4) as usize],
        }
    }

    fn fill(&mut self, color: [u8; 4]) {
        for px in self.rgba.as_chunks_mut::<4>().0 {
            *px = color;
        }
    }

    fn blend(&mut self, x: i32, y: i32, color: [u8; 4], alpha: f32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let i = ((y as u32 * self.width + x as u32) * 4) as usize;
        let a = alpha.clamp(0.0, 1.0);
        for (c, target) in color.iter().enumerate().take(3) {
            let base = self.rgba[i + c] as f32;
            self.rgba[i + c] = (base * (1.0 - a) + *target as f32 * a).round() as u8;
        }
        self.rgba[i + 3] = self.rgba[i + 3].max(color[3]);
    }

    fn fill_rect(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, color: [u8; 4]) {
        self.fill_polygon(&[[x0, y0], [x1, y0], [x1, y1], [x0, y1]], color);
    }

    fn fill_polygon(&mut self, polygon: &[[f32; 2]], color: [u8; 4]) {
        for py in 0..self.height {
            for px in 0..self.width {
                let mut covered = 0_u32;
                for sy in [0.25_f32, 0.75] {
                    for sx in [0.25_f32, 0.75] {
                        let nx = 2.0 * (px as f32 + sx) / self.width as f32 - 1.0;
                        let ny = 1.0 - 2.0 * (py as f32 + sy) / self.height as f32;
                        if point_in_polygon([nx, ny], polygon) {
                            covered += 1;
                        }
                    }
                }
                if covered > 0 {
                    self.blend(px as i32, py as i32, color, covered as f32 / 4.0);
                }
            }
        }
    }

    fn draw_mask(&mut self, mask: &TextMask, center: [f32; 2], color: [u8; 4]) {
        let center_x = ((center[0] + 1.0) * 0.5 * self.width as f32).round() as i32;
        let center_y = ((1.0 - center[1]) * 0.5 * self.height as f32).round() as i32;
        let x0 = center_x - mask.width as i32 / 2;
        let y0 = center_y - mask.height as i32 / 2;
        for my in 0..mask.height as i32 {
            for mx in 0..mask.width as i32 {
                let coverage = mask.coverage[my as usize * mask.width as usize + mx as usize];
                if coverage == 0 {
                    continue;
                }
                self.blend(
                    x0 + mx,
                    y0 + my,
                    color,
                    coverage as f32 / 255.0,
                );
            }
        }
    }
}

fn solid_png(size: u32, rgba: [u8; 4]) -> Result<Vec<u8>> {
    let mut px = Vec::with_capacity((size * size * 4) as usize);
    for _ in 0..(size * size) {
        px.extend_from_slice(&rgba);
    }
    encode_rgba_png(size, size, &px)
}

/// Outline of a sign-atlas cell in normalized `[-1, 1]` coordinates (`+Y` up).
///
/// Every plate mesh maps its own outline onto this normalized square, so the painted face
/// and the geometry stay aligned whatever the physical plate size is.
fn cell_outline(kind: CellShape) -> Vec<[f32; 2]> {
    match kind {
        CellShape::Octagon => {
            let r = 1.0 / (std::f32::consts::PI / 8.0).cos();
            (0..8)
                .map(|i| {
                    let a = (22.5 + 45.0 * i as f32).to_radians();
                    [r * a.cos(), r * a.sin()]
                })
                .collect()
        }
        CellShape::TriangleUp => vec![[-1.0, -1.0], [1.0, -1.0], [0.0, 1.0]],
        CellShape::TriangleDown => vec![[-1.0, 1.0], [1.0, 1.0], [0.0, -1.0]],
        CellShape::Square => vec![[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]],
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CellShape {
    Octagon,
    TriangleUp,
    TriangleDown,
    Square,
}

struct AtlasCanvas {
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

impl AtlasCanvas {
    fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            rgba: vec![0; (width * height * 4) as usize],
        }
    }

    fn cell_px(&self) -> i32 {
        (self.width / SIGN_ATLAS_COLUMNS) as i32
    }

    fn cell_origin(&self, index: u32) -> (i32, i32) {
        let cell = self.cell_px();
        (
            (index % SIGN_ATLAS_COLUMNS) as i32 * cell,
            (index / SIGN_ATLAS_COLUMNS) as i32 * cell,
        )
    }

    fn plot(&mut self, index: u32, px: i32, py: i32, color: [u8; 4]) {
        let cell = self.cell_px();
        if !(0..cell).contains(&px) || !(0..cell).contains(&py) {
            return;
        }
        let (ox, oy) = self.cell_origin(index);
        let x = ox + px;
        let y = oy + py;
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let i = ((y as u32 * self.width + x as u32) * 4) as usize;
        self.rgba[i..i + 4].copy_from_slice(&color);
    }

    fn fill_cell(&mut self, index: u32, color: [u8; 4]) {
        let cell = self.cell_px();
        for y in 0..cell {
            for x in 0..cell {
                self.plot(index, x, y, color);
            }
        }
    }

    /// Fills a normalized (`[-1, 1]`, `+Y` up) polygon inside the given cell.
    ///
    /// Each pixel takes four samples: that is what keeps the 48-sided plate and the ring smooth
    /// when the sign is seen up close, without rendering the whole atlas at twice the size.
    fn fill_polygon(&mut self, index: u32, polygon: &[[f32; 2]], color: [u8; 4]) {
        let cell = self.cell_px();
        if cell <= 0 {
            return;
        }
        let (ox, oy) = self.cell_origin(index);
        for py in 0..cell {
            for px in 0..cell {
                let mut covered = 0_u32;
                for sy in [0.25_f32, 0.75] {
                    for sx in [0.25_f32, 0.75] {
                        let nx = 2.0 * (px as f32 + sx) / cell as f32 - 1.0;
                        let ny = 1.0 - 2.0 * (py as f32 + sy) / cell as f32;
                        if point_in_polygon([nx, ny], polygon) {
                            covered += 1;
                        }
                    }
                }
                if covered > 0 {
                    self.blend(
                        ox + px,
                        oy + py,
                        color,
                        covered as f32 / 4.0,
                    );
                }
            }
        }
    }

    fn fill_scaled_polygon(&mut self, index: u32, polygon: &[[f32; 2]], scale: f32, color: [u8; 4]) {
        let scaled: Vec<[f32; 2]> = polygon.iter().map(|p| [p[0] * scale, p[1] * scale]).collect();
        self.fill_polygon(index, &scaled, color);
    }

    fn fill_disc(&mut self, index: u32, cx: f32, cy: f32, radius: f32, color: [u8; 4]) {
        let disc: Vec<[f32; 2]> = (0..64)
            .map(|i| {
                let a = std::f32::consts::TAU * i as f32 / 64.0;
                [cx + radius * a.cos(), cy + radius * a.sin()]
            })
            .collect();
        self.fill_polygon(index, &disc, color);
    }

    fn fill_rect(&mut self, index: u32, x0: f32, y0: f32, x1: f32, y1: f32, color: [u8; 4]) {
        self.fill_polygon(index, &[[x0, y0], [x1, y0], [x1, y1], [x0, y1]], color);
    }

    fn draw_thick_polyline(
        &mut self,
        index: u32,
        points: &[[f32; 2]],
        half_width: f32,
        color: [u8; 4],
    ) {
        for pair in points.windows(2) {
            let [ax, ay] = pair[0];
            let [bx, by] = pair[1];
            let dx = bx - ax;
            let dy = by - ay;
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1e-5 {
                continue;
            }
            let nx = -dy / len * half_width;
            let ny = dx / len * half_width;
            self.fill_polygon(
                index,
                &[
                    [ax + nx, ay + ny],
                    [bx + nx, by + ny],
                    [bx - nx, by - ny],
                    [ax - nx, ay - ny],
                ],
                color,
            );
        }
        for &[px, py] in points {
            self.fill_disc(index, px, py, half_width, color);
        }
    }

    fn draw_arrow_head(
        &mut self,
        index: u32,
        tip: [f32; 2],
        dir: [f32; 2],
        length: f32,
        half_width: f32,
        color: [u8; 4],
    ) {
        let norm = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt().max(1e-5);
        let ux = dir[0] / norm;
        let uy = dir[1] / norm;
        let px = -uy;
        let py = ux;
        let base = [tip[0] - ux * length, tip[1] - uy * length];
        self.fill_polygon(
            index,
            &[
                tip,
                [base[0] + px * half_width, base[1] + py * half_width],
                [base[0] - px * half_width, base[1] - py * half_width],
            ],
            color,
        );
    }

    /// Draws a rasterized, anti-aliased glyph mask centred at `(cx, cy)` (normalized, `+Y` up).
    fn draw_mask(
        &mut self,
        index: u32,
        mask: &TextMask,
        cx: f32,
        cy: f32,
        color: [u8; 4],
    ) {
        let cell = self.cell_px();
        if cell <= 0 || mask.width == 0 || mask.height == 0 {
            return;
        }
        let (ox, oy) = self.cell_origin(index);
        let center_x = ((cx + 1.0) * 0.5 * cell as f32).round() as i32;
        let center_y = ((1.0 - cy) * 0.5 * cell as f32).round() as i32;
        let x0 = center_x - mask.width as i32 / 2;
        let y0 = center_y - mask.height as i32 / 2;
        for my in 0..mask.height as i32 {
            for mx in 0..mask.width as i32 {
                let coverage = mask.coverage[my as usize * mask.width as usize + mx as usize];
                if coverage == 0 {
                    continue;
                }
                self.blend(
                    ox + x0 + mx,
                    oy + y0 + my,
                    color,
                    coverage as f32 / 255.0,
                );
            }
        }
    }

    /// Draws `text` with the official typeface, centred at `center`.
    fn draw_text(
        &mut self,
        index: u32,
        font: &SignFont,
        text: &str,
        center: [f32; 2],
        glyph_px: f32,
        color: [u8; 4],
    ) {
        if let Some(mask) = font.render_text(text, glyph_px) {
            self.draw_mask(index, &mask, center[0], center[1], color);
        }
    }

    /// Adds the subtle wear and the slightly different tone each real plate has, with a fixed
    /// seed so every build produces the same atlas.
    fn age_cell(&mut self, index: u32, seed: u32) {
        let cell = self.cell_px();
        if cell <= 0 {
            return;
        }
        let (ox, oy) = self.cell_origin(index);
        let tone = (seed % 7) as i16 - 3;
        for py in 0..cell {
            for px in 0..cell {
                let x = ox + px;
                let y = oy + py;
                if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
                    continue;
                }
                let i = ((y as u32 * self.width + x as u32) * 4) as usize;
                if self.rgba[i + 3] == 0 {
                    continue;
                }
                let hash = (px as u32)
                    .wrapping_mul(73_856_093)
                    .wrapping_add((py as u32).wrapping_mul(19_349_663))
                    .wrapping_add(seed.wrapping_mul(83_492_791));
                // Sparse specks keep the plate from looking like flat paint without turning the
                // atlas into noise that no PNG or DDS can compress.
                let speck = if hash & 0x3 == 0 {
                    (hash & 0x7) as i16 - 3
                } else {
                    0
                };
                let streak = if (hash >> 8).is_multiple_of(991) {
                    -14
                } else if (hash >> 12).is_multiple_of(1499) {
                    10
                } else {
                    0
                };
                let delta = tone + speck + streak;
                for channel in 0..3 {
                    let value = self.rgba[i + channel] as i16 + delta;
                    self.rgba[i + channel] = value.clamp(0, 255) as u8;
                }
            }
        }
    }

    fn blend(&mut self, x: i32, y: i32, color: [u8; 4], alpha: f32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let i = ((y as u32 * self.width + x as u32) * 4) as usize;
        let a = alpha.clamp(0.0, 1.0);
        for (c, target) in color.iter().enumerate().take(3) {
            let base = self.rgba[i + c] as f32;
            self.rgba[i + c] = (base * (1.0 - a) + *target as f32 * a).round() as u8;
        }
        self.rgba[i + 3] = self.rgba[i + 3].max(color[3]);
    }
}

fn point_in_polygon([px, py]: [f32; 2], polygon: &[[f32; 2]]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = polygon[i];
        let [xj, yj] = polygon[j];
        if (yi > py) != (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn paint_sign_atlas(width: u32) -> Result<Vec<u8>> {
    let font = SignFont::load()?;
    let canvas = paint_procedural_sign_canvas(width, Some(&font));
    encode_rgba_png(canvas.width, canvas.height, &canvas.rgba)
}

/// Builds the 8x4 sign atlas PNG with `cell_px` pixels per cell (`128` low, `256` medium, `512`
/// fast/high), starting from the procedural fallback canvas and rasterizing each `(cell, svg)`
/// entry with `resvg`. Invalid SVGs leave their cell procedural and record a warning instead of
/// failing the export.
pub fn sign_atlas_png_with_svgs(
    cell_px: u32,
    svgs: &[(u32, Vec<u8>)],
) -> Result<(Vec<u8>, Vec<String>)> {
    let cell_px = cell_px.max(32);
    let width = cell_px * SIGN_ATLAS_COLUMNS;
    let font = SignFont::load().ok();
    let mut canvas = paint_procedural_sign_canvas(width, font.as_ref());
    let mut warnings = Vec::new();
    for (cell_index, svg_bytes) in svgs {
        if let Err(reason) = rasterize_svg_into_cell(&mut canvas, *cell_index, svg_bytes) {
            warnings.push(format!(
                "No se pudo rasterizar la señal SVG de la casilla {cell_index}: {reason}; se mantiene la procedural."
            ));
        }
    }
    let png = encode_rgba_png(canvas.width, canvas.height, &canvas.rgba)?;
    Ok((png, warnings))
}

fn rasterize_svg_into_cell(
    canvas: &mut AtlasCanvas,
    cell_index: u32,
    svg_bytes: &[u8],
) -> std::result::Result<(), String> {
    if cell_index >= SIGN_ATLAS_CELLS {
        return Err(format!("índice de casilla fuera de rango ({cell_index})"));
    }
    let cell = canvas.cell_px().max(1) as u32;
    let is_town_band = cell_index == SIGN_CELL_TOWN_ENTRY || cell_index == SIGN_CELL_TOWN_EXIT;
    let target_w = cell;
    let target_h = if is_town_band { (cell / 3).max(4) } else { cell };

    let tree = resvg::usvg::Tree::from_data(svg_bytes, &resvg::usvg::Options::default())
        .map_err(|e| e.to_string())?;
    let svg_size = tree.size();
    if svg_size.width() <= 0.0 || svg_size.height() <= 0.0 {
        return Err("el SVG tiene dimensiones nulas".to_string());
    }

    let render_scaled = |sx: f32, sy: f32, tx: f32, ty: f32| -> std::result::Result<Vec<u8>, String> {
        let mut pixmap = resvg::tiny_skia::Pixmap::new(target_w, target_h)
            .ok_or_else(|| "no se pudo reservar el búfer de píxeles".to_string())?;
        let transform = resvg::tiny_skia::Transform::from_scale(sx, sy).post_translate(tx, ty);
        resvg::render(&tree, transform, &mut pixmap.as_mut());
        Ok(pixmap.take())
    };

    let sx = target_w as f32 / svg_size.width();
    let sy = target_h as f32 / svg_size.height();
    let mut premul = render_scaled(sx, sy, 0.0, 0.0)?;

    // Trim any transparent margin inside the SVG canvas so the drawn plate aligns edge-to-edge
    // with the 3D PlateShape mesh.
    if let Some((min_x, min_y, max_x, max_y)) = alpha_bbox(&premul, target_w, target_h) {
        let margin_x = min_x + (target_w - 1 - max_x);
        let margin_y = min_y + (target_h - 1 - max_y);
        if margin_x > 2 || margin_y > 2 {
            let bw = (max_x - min_x + 1) as f32;
            let bh = (max_y - min_y + 1) as f32;
            let zoom_x = target_w as f32 / bw;
            let zoom_y = target_h as f32 / bh;
            premul = render_scaled(
                sx * zoom_x,
                sy * zoom_y,
                -(min_x as f32) * zoom_x,
                -(min_y as f32) * zoom_y,
            )?;
        }
    }

    let straight = unpremultiply_and_fill_border(&premul, target_w, target_h);
    if is_town_band {
        canvas.fill_cell(cell_index, [242, 242, 238, 255]);
    }
    let y_off = if is_town_band { (cell - target_h) / 2 } else { 0 };
    for py in 0..target_h {
        for px in 0..target_w {
            let i = ((py * target_w + px) * 4) as usize;
            canvas.plot(
                cell_index,
                px as i32,
                (y_off + py) as i32,
                [straight[i], straight[i + 1], straight[i + 2], straight[i + 3]],
            );
        }
    }
    Ok(())
}

fn alpha_bbox(premul: &[u8], w: u32, h: u32) -> Option<(u32, u32, u32, u32)> {
    let mut min_x = w;
    let mut min_y = h;
    let mut max_x = 0_u32;
    let mut max_y = 0_u32;
    let mut any = false;
    for y in 0..h {
        for x in 0..w {
            let a = premul[((y * w + x) * 4 + 3) as usize];
            if a > 8 {
                any = true;
                min_x = min_x.min(x);
                min_y = min_y.min(y);
                max_x = max_x.max(x);
                max_y = max_y.max(y);
            }
        }
    }
    any.then_some((min_x, min_y, max_x, max_y))
}

/// Converts premultiplied tiny-skia RGBA into opaque straight RGBA, bleeding the nearest opaque
/// border pixel into transparent corners so rounded SVG corners never turn black on `mat_sign`.
fn unpremultiply_and_fill_border(premul: &[u8], w: u32, h: u32) -> Vec<u8> {
    let n = (w * h) as usize;
    let mut straight = vec![0_u8; n * 4];
    let mut border_sum = [0_u64; 3];
    let mut border_count = 0_u64;

    for idx in 0..n {
        let off = idx * 4;
        let a = premul[off + 3];
        if a == 255 {
            straight[off] = premul[off];
            straight[off + 1] = premul[off + 1];
            straight[off + 2] = premul[off + 2];
            straight[off + 3] = 255;
        } else if a > 0 {
            let a16 = u16::from(a);
            for c in 0..3 {
                let v = ((u16::from(premul[off + c]) * 255 + a16 / 2) / a16).min(255) as u8;
                straight[off + c] = v;
            }
            straight[off + 3] = a;
        }
    }

    // Collect an average outer-edge color from opaque pixels near the perimeter as fallback.
    let edge_band = (w.min(h) / 10).max(2);
    for y in 0..h {
        for x in 0..w {
            if x >= edge_band && x + edge_band < w && y >= edge_band && y + edge_band < h {
                continue;
            }
            let off = ((y * w + x) * 4) as usize;
            if premul[off + 3] > 200 {
                border_sum[0] += u64::from(straight[off]);
                border_sum[1] += u64::from(straight[off + 1]);
                border_sum[2] += u64::from(straight[off + 2]);
                border_count += 1;
            }
        }
    }
    let fallback_rgb = match std::num::NonZeroU64::new(border_count) {
        Some(cnt) => [
            (border_sum[0] / cnt) as u8,
            (border_sum[1] / cnt) as u8,
            (border_sum[2] / cnt) as u8,
        ],
        None => [242, 242, 238],
    };

    // Nearest opaque pixel per row/column (fast two-pass propagation) so transparent corners
    // match the exact rim color adjacent to them, then composite anti-aliased edge pixels.
    let mut fill_rgb = vec![fallback_rgb; n];
    let mut has_fill = vec![false; n];
    for idx in 0..n {
        if premul[idx * 4 + 3] > 200 {
            let off = idx * 4;
            fill_rgb[idx] = [straight[off], straight[off + 1], straight[off + 2]];
            has_fill[idx] = true;
        }
    }
    for y in 0..h as usize {
        let row = y * w as usize;
        for x in 1..w as usize {
            if !has_fill[row + x] && has_fill[row + x - 1] {
                fill_rgb[row + x] = fill_rgb[row + x - 1];
                has_fill[row + x] = true;
            }
        }
        for x in (0..w as usize - 1).rev() {
            if !has_fill[row + x] && has_fill[row + x + 1] {
                fill_rgb[row + x] = fill_rgb[row + x + 1];
                has_fill[row + x] = true;
            }
        }
    }
    for x in 0..w as usize {
        for y in 1..h as usize {
            let cur = y * w as usize + x;
            let prev = (y - 1) * w as usize + x;
            if !has_fill[cur] && has_fill[prev] {
                fill_rgb[cur] = fill_rgb[prev];
                has_fill[cur] = true;
            }
        }
        for y in (0..h as usize - 1).rev() {
            let cur = y * w as usize + x;
            let next = (y + 1) * w as usize + x;
            if !has_fill[cur] && has_fill[next] {
                fill_rgb[cur] = fill_rgb[next];
                has_fill[cur] = true;
            }
        }
    }

    for (px, &bg) in straight.as_chunks_mut::<4>().0.iter_mut().zip(&fill_rgb) {
        let a = px[3];
        if a == 255 {
            continue;
        }
        if a == 0 {
            px[..3].copy_from_slice(&bg);
        } else {
            let alpha = f32::from(a) / 255.0;
            for (dst, &bk_u8) in px[..3].iter_mut().zip(&bg) {
                let fg = f32::from(*dst);
                let bk = f32::from(bk_u8);
                *dst = (fg * alpha + bk * (1.0 - alpha)).round() as u8;
            }
        }
        px[3] = 255;
    }

    straight
}

fn paint_procedural_sign_canvas(width: u32, font: Option<&SignFont>) -> AtlasCanvas {
    let height = width * SIGN_ATLAS_ROWS / SIGN_ATLAS_COLUMNS;
    let mut canvas = AtlasCanvas::new(width, height);
    let cell = canvas.cell_px();
    let style = SPAIN_SIGN_STYLE;
    const WHITE: [u8; 4] = [242, 242, 238, 255];
    const BLACK: [u8; 4] = [26, 26, 26, 255];
    let red = style.red;
    let blue = style.blue;

    // STOP octagon: red field, white rim, white letters.
    let octagon = cell_outline(CellShape::Octagon);
    canvas.fill_cell(SIGN_CELL_STOP, red);
    canvas.fill_scaled_polygon(SIGN_CELL_STOP, &octagon, 0.94, WHITE);
    canvas.fill_scaled_polygon(SIGN_CELL_STOP, &octagon, 0.80, red);
    if let Some(font) = font {
        canvas.draw_text(
            SIGN_CELL_STOP,
            font,
            "STOP",
            [0.0, 0.0],
            cell as f32 * style.stop_font,
            WHITE,
        );
    }

    // CEDA EL PASO: a white triangle with a red border, outside the triangle transparent.
    let triangle = cell_outline(CellShape::TriangleDown);
    canvas.fill_scaled_polygon(SIGN_CELL_YIELD, &triangle, 1.0, red);
    canvas.fill_scaled_polygon(SIGN_CELL_YIELD, &triangle, 0.82, WHITE);

    // Speed ladder: white plate, a red ring with the official thickness, filled black digits.
    for (offset, speed) in [20u32, 30, 40, 50, 60, 70, 80, 90, 100, 120]
        .into_iter()
        .enumerate()
    {
        let index = SIGN_CELL_SPEED_FIRST + offset as u32;
        canvas.fill_cell(index, WHITE);
        canvas.fill_disc(index, 0.0, 0.0, style.ring_outer, red);
        canvas.fill_disc(index, 0.0, 0.0, style.ring_outer * style.ring_inner, WHITE);
        if let Some(font) = font {
            let label = speed.to_string();
            let glyph_px = if label.len() >= 3 {
                cell as f32 * style.speed_font_3
            } else {
                cell as f32 * style.speed_font_2
            };
            canvas.draw_text(index, font, &label, [0.0, 0.0], glyph_px, BLACK);
        }
    }

    // Chevron boards: three white chevrons side by side on the blue panel used on conventional
    // roads, all of them pointing the way the road turns. Stacked one over the other they touch at
    // the corners and the board reads as a zigzag instead of as an arrow into the bend.
    let panel = cell_outline(CellShape::Square);
    for (index, mirrored) in [(SIGN_CELL_CHEVRON_LEFT, false), (SIGN_CELL_CHEVRON_RIGHT, true)] {
        canvas.fill_cell(index, blue);
        canvas.fill_scaled_polygon(index, &panel, 0.98, WHITE);
        canvas.fill_scaled_polygon(index, &panel, 0.92, blue);
        let flip = if mirrored { 1.0 } else { -1.0 };
        for centre in [-0.56_f32, 0.0, 0.56] {
            let apex = [centre + flip * 0.22, 0.0];
            let upper = [centre - flip * 0.18, 0.46];
            let lower = [centre - flip * 0.18, -0.46];
            let thickness = 0.15;
            let apex_in = [apex[0] - flip * thickness, apex[1]];
            let upper_in = [upper[0] - flip * thickness, upper[1]];
            let lower_in = [lower[0] - flip * thickness, lower[1]];
            canvas.fill_polygon(index, &[apex, upper, upper_in, apex_in], WHITE);
            canvas.fill_polygon(index, &[apex, lower, lower_in, apex_in], WHITE);
        }
    }

    // Generic blue information plate: blue field with a white frame.
    canvas.fill_cell(SIGN_CELL_BLUE_PLATE, blue);
    canvas.fill_scaled_polygon(SIGN_CELL_BLUE_PLATE, &panel, 0.96, WHITE);
    canvas.fill_scaled_polygon(SIGN_CELL_BLUE_PLATE, &panel, 0.86, blue);

    // S-500 / S-510: the plate only uses the central third of the cell (3:1 UV rectangle).
    let town = |hw: f32, hh: f32| -> Vec<[f32; 2]> {
        vec![[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]]
    };
    for (index, is_exit) in [(SIGN_CELL_TOWN_ENTRY, false), (SIGN_CELL_TOWN_EXIT, true)] {
        canvas.fill_cell(index, WHITE);
        canvas.fill_polygon(index, &town(1.0, 1.0 / 3.0), WHITE);
        // Black frame, as the catalogue draws S-500/S-510 (BOE-A-2025-12199, anexo I).
        canvas.fill_polygon(index, &town(1.0, 1.0 / 3.0), BLACK);
        canvas.fill_polygon(index, &town(0.965, 0.275), WHITE);
        if is_exit {
            // The S-510 red diagonal band, bottom-left to top-right.
            canvas.fill_polygon(
                index,
                &[
                    [-1.0, -0.18],
                    [1.0, 0.18],
                    [1.0, 0.02],
                    [-1.0, -0.34],
                ],
                red,
            );
        }
    }

    // Plate back: galvanized steel, dark enough that a low sun does not turn it into a blank
    // white face. Slightly cool and grainy, as an unpainted back looks.
    let cell_px = canvas.cell_px();
    for y in 0..cell_px {
        for x in 0..cell_px {
            let hash = ((x.wrapping_mul(73856093)) ^ (y.wrapping_mul(19349663))) & 0xFF;
            let tint = (hash % 13) as i16 - 6;
            let value = (96_i16 + tint).clamp(78, 114) as u8;
            canvas.plot(
                SIGN_CELL_BACK,
                x,
                y,
                [value, value, value.saturating_add(8), 255],
            );
        }
    }

    // DGT P-* warning triangles (red rim, white field, black pictogram).
    let tri_up = cell_outline(CellShape::TriangleUp);
    let tri_up_inner: Vec<[f32; 2]> = tri_up
        .iter()
        .map(|p| [p[0] * 0.72, -1.0 / 3.0 + (p[1] + 1.0 / 3.0) * 0.72])
        .collect();
    let paint_warning_base = |canvas: &mut AtlasCanvas, index: u32| {
        canvas.fill_polygon(index, &tri_up, red);
        canvas.fill_polygon(index, &tri_up_inner, WHITE);
    };
    let mirror_x = |pts: &[[f32; 2]]| -> Vec<[f32; 2]> {
        pts.iter().map(|p| [-p[0], p[1]]).collect()
    };

    // P-13a / P-13b: single dangerous curve (right / left).
    let curve_single = [
        [-0.08, -0.60],
        [-0.08, -0.26],
        [0.02, -0.08],
        [0.20, 0.04],
    ];
    for (index, mirror) in [
        (SIGN_CELL_WARNING_CURVE_RIGHT, false),
        (SIGN_CELL_WARNING_CURVE_LEFT, true),
    ] {
        paint_warning_base(&mut canvas, index);
        let pts = if mirror {
            mirror_x(&curve_single)
        } else {
            curve_single.to_vec()
        };
        canvas.draw_thick_polyline(index, &pts, 0.075, BLACK);
        let tip = if mirror { [-0.30, 0.10] } else { [0.30, 0.10] };
        let dir = if mirror { [-0.85, 0.52] } else { [0.85, 0.52] };
        canvas.draw_arrow_head(index, tip, dir, 0.22, 0.15, BLACK);
    }

    // P-14a / P-14b: successive dangerous curves (first right / first left).
    let curve_double = [
        [-0.06, -0.64],
        [-0.06, -0.44],
        [0.14, -0.26],
        [-0.14, -0.02],
        [0.06, 0.16],
    ];
    for (index, mirror) in [
        (SIGN_CELL_WARNING_CURVES_RIGHT, false),
        (SIGN_CELL_WARNING_CURVES_LEFT, true),
    ] {
        paint_warning_base(&mut canvas, index);
        let pts = if mirror {
            mirror_x(&curve_double)
        } else {
            curve_double.to_vec()
        };
        canvas.draw_thick_polyline(index, &pts, 0.068, BLACK);
        let tip = if mirror { [-0.14, 0.27] } else { [0.14, 0.27] };
        let dir = if mirror { [-0.62, 0.78] } else { [0.62, 0.78] };
        canvas.draw_arrow_head(index, tip, dir, 0.20, 0.135, BLACK);
    }

    // P-17: road narrowing on both sides.
    paint_warning_base(&mut canvas, SIGN_CELL_WARNING_NARROWING);
    for side in [-1.0_f32, 1.0] {
        canvas.draw_thick_polyline(
            SIGN_CELL_WARNING_NARROWING,
            &[
                [side * 0.34, -0.64],
                [side * 0.34, -0.40],
                [side * 0.14, -0.14],
                [side * 0.14, 0.18],
            ],
            0.055,
            BLACK,
        );
    }

    // P-7: level crossing with barriers (picket gate).
    paint_warning_base(&mut canvas, SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS);
    canvas.fill_rect(SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS, -0.36, -0.26, 0.36, -0.18, BLACK);
    canvas.fill_rect(SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS, -0.36, -0.48, 0.36, -0.40, BLACK);
    for px in [-0.28_f32, -0.14, 0.0, 0.14, 0.28] {
        canvas.fill_rect(
            SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS,
            px - 0.032,
            -0.60,
            px + 0.032,
            -0.08,
            BLACK,
        );
    }

    // P-8: level crossing without barriers (locomotive silhouette).
    paint_warning_base(&mut canvas, SIGN_CELL_WARNING_LEVEL_CROSSING);
    canvas.fill_rect(SIGN_CELL_WARNING_LEVEL_CROSSING, -0.22, -0.44, 0.14, -0.16, BLACK);
    canvas.fill_rect(SIGN_CELL_WARNING_LEVEL_CROSSING, 0.08, -0.44, 0.28, -0.02, BLACK);
    canvas.fill_rect(SIGN_CELL_WARNING_LEVEL_CROSSING, -0.18, -0.16, -0.08, 0.02, BLACK);
    canvas.fill_polygon(
        SIGN_CELL_WARNING_LEVEL_CROSSING,
        &[[-0.22, -0.44], [-0.34, -0.52], [-0.22, -0.52]],
        BLACK,
    );
    for wx in [-0.14_f32, 0.02, 0.18] {
        canvas.fill_disc(SIGN_CELL_WARNING_LEVEL_CROSSING, wx, -0.50, 0.065, BLACK);
    }
    canvas.fill_disc(SIGN_CELL_WARNING_LEVEL_CROSSING, -0.06, 0.12, 0.055, BLACK);
    canvas.fill_disc(SIGN_CELL_WARNING_LEVEL_CROSSING, 0.06, 0.22, 0.065, BLACK);

    // P-16a / P-16b: steep descent / ascent slope wedge.
    paint_warning_base(&mut canvas, SIGN_CELL_WARNING_STEEP_DESCENT);
    canvas.fill_polygon(
        SIGN_CELL_WARNING_STEEP_DESCENT,
        &[[-0.38, -0.60], [0.38, -0.60], [-0.38, -0.10]],
        BLACK,
    );
    paint_warning_base(&mut canvas, SIGN_CELL_WARNING_STEEP_ASCENT);
    canvas.fill_polygon(
        SIGN_CELL_WARNING_STEEP_ASCENT,
        &[[-0.38, -0.60], [0.38, -0.60], [0.38, -0.10]],
        BLACK,
    );

    // No entry: a red disc with the white bar across it. The bar is 0,72 of the diameter wide and
    // a fifth of it tall, so it reads as a bar and not as a second plate.
    canvas.fill_disc(SIGN_CELL_NO_ENTRY, 0.0, 0.0, 0.98, red);
    canvas.fill_rect(SIGN_CELL_NO_ENTRY, -0.70, -0.21, 0.70, 0.21, WHITE);

    // Stage arrow boards: one large red arrow on the yellow field of a rally board. The arrow is
    // the whole plate, so it is read from a hundred metres away and in the rain.
    const AMBER: [u8; 4] = [248, 202, 42, 255];
    let arrow_right = [
        [-0.64, -0.16],
        [0.16, -0.16],
        [0.16, -0.46],
        [0.70, 0.0],
        [0.16, 0.46],
        [0.16, 0.16],
        [-0.64, 0.16],
    ];
    let arrow_ahead = [
        [-0.16, -0.64],
        [-0.16, 0.16],
        [-0.46, 0.16],
        [0.0, 0.70],
        [0.46, 0.16],
        [0.16, 0.16],
        [0.16, -0.64],
    ];
    let mirror = |points: [[f32; 2]; 7]| -> [[f32; 2]; 7] {
        points.map(|[x, y]| [-x, y])
    };
    for (index, arrow) in [
        (SIGN_CELL_STAGE_LEFT, mirror(arrow_right)),
        (SIGN_CELL_STAGE_RIGHT, arrow_right),
        (SIGN_CELL_STAGE_AHEAD, arrow_ahead),
    ] {
        canvas.fill_cell(index, AMBER);
        canvas.fill_polygon(index, &arrow, red);
    }

    for index in 0..=SIGN_CELL_STAGE_AHEAD {
        canvas.age_cell(index, index.wrapping_mul(2_654_435_761).wrapping_add(17));
    }

    canvas
}

/// Encodes an uncompressed RGBA8 DDS texture (useful when DDS bytes are requested).
pub fn generate_dds_rgba8(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>> {
    let expected = (width as usize) * (height as usize) * 4;
    if rgba.len() != expected {
        return Err(AcFormatsError::InvalidKn5(format!(
            "DDS RGBA buffer length {} != expected {}",
            rgba.len(),
            expected
        )));
    }
    let mut out = Vec::with_capacity(128 + rgba.len());
    out.extend_from_slice(b"DDS ");
    out.extend_from_slice(&124u32.to_le_bytes()); // dwSize
    out.extend_from_slice(&0x0002_1007u32.to_le_bytes()); // CAPS | HEIGHT | WIDTH | PIXELFORMAT
    out.extend_from_slice(&height.to_le_bytes());
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&(width * 4).to_le_bytes()); // pitch
    out.extend_from_slice(&0u32.to_le_bytes()); // depth
    out.extend_from_slice(&1u32.to_le_bytes()); // mipmapCount
    for _ in 0..11 {
        out.extend_from_slice(&0u32.to_le_bytes());
    }
    // DDS_PIXELFORMAT (32 bytes)
    out.extend_from_slice(&32u32.to_le_bytes()); // dwSize
    out.extend_from_slice(&0x41u32.to_le_bytes()); // DDPF_RGB | DDPF_ALPHAPIXELS
    out.extend_from_slice(&0u32.to_le_bytes()); // fourCC
    out.extend_from_slice(&32u32.to_le_bytes()); // RGBBitCount
    out.extend_from_slice(&0x0000_00FFu32.to_le_bytes()); // R mask
    out.extend_from_slice(&0x0000_FF00u32.to_le_bytes()); // G mask
    out.extend_from_slice(&0x00FF_0000u32.to_le_bytes()); // B mask
    out.extend_from_slice(&0xFF00_0000u32.to_le_bytes()); // A mask
    // dwCaps1..4 + reserved2
    out.extend_from_slice(&0x1000u32.to_le_bytes()); // DDSCAPS_TEXTURE
    for _ in 0..4 {
        out.extend_from_slice(&0u32.to_le_bytes());
    }
    out.extend_from_slice(rgba);
    Ok(out)
}

pub(crate) fn encode_rgba_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>> {
    let mut buf = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut buf, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|e| AcFormatsError::Png(e.to_string()))?;
        writer
            .write_image_data(rgba)
            .map_err(|e| AcFormatsError::Png(e.to_string()))?;
    }
    // The encoder grows its buffer by doubling; paying back the slack the tile is done with.
    buf.shrink_to_fit();
    Ok(buf)
}

/// Splits a [`Kn5Mesh`] whose vertex count exceeds `max_vertices` (default [`KN5_MAX_VERTICES_U16`])
/// into multiple sub-meshes named `<base>_sub0`, `<base>_sub1`, etc., remapping vertex buffers
/// cleanly so every chunk fits in `u16` indices.
///
/// Any child nodes attached to `mesh` are moved onto the first sub-mesh (`_sub0`).
pub fn split_mesh_16bit(mesh: &Kn5Mesh, max_vertices: usize) -> Result<Vec<Kn5Mesh>> {
    if !(3..=KN5_MAX_VERTICES_U16).contains(&max_vertices) {
        return Err(AcFormatsError::InvalidKn5(format!(
            "max_vertices ({max_vertices}) must be within 3..={KN5_MAX_VERTICES_U16}"
        )));
    }
    if !mesh.indices.len().is_multiple_of(3) {
        return Err(AcFormatsError::InvalidKn5(format!(
            "Mesh '{}' has {} indices, which is not divisible by 3",
            mesh.name,
            mesh.indices.len()
        )));
    }
    for &idx in &mesh.indices {
        if (idx as usize) >= mesh.vertices.len() {
            return Err(AcFormatsError::InvalidKn5(format!(
                "Mesh '{}' has out-of-bounds vertex index {idx} (vertex count {})",
                mesh.name,
                mesh.vertices.len()
            )));
        }
    }

    if mesh.vertices.len() <= max_vertices {
        return Ok(vec![mesh.clone()]);
    }

    let mut chunks: Vec<Kn5Mesh> = Vec::new();
    let mut cur_verts: Vec<Kn5Vertex> = Vec::new();
    let mut cur_indices: Vec<u32> = Vec::new();
    let mut remap: HashMap<u32, u32> = HashMap::new();

    for tri in mesh.indices.as_chunks::<3>().0 {
        let mut needed_new = 0usize;
        for &global_idx in tri {
            if !remap.contains_key(&global_idx) {
                needed_new += 1;
            }
        }
        // Account for duplicate indices inside the same triangle
        let unique_in_tri = if tri[0] == tri[1] && tri[1] == tri[2] {
            1
        } else if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            2
        } else {
            3
        };
        let actual_new = needed_new.min(unique_in_tri);

        if cur_verts.len() + actual_new > max_vertices && !cur_indices.is_empty() {
            let sub_idx = chunks.len();
            chunks.push(Kn5Mesh {
                name: format!("{}_sub{sub_idx}", mesh.name),
                vertices: std::mem::take(&mut cur_verts),
                indices: std::mem::take(&mut cur_indices),
                material_id: mesh.material_id,
                is_transparent: mesh.is_transparent,
                is_renderable: mesh.is_renderable,
                cast_shadows: mesh.cast_shadows,
                no_shadows: mesh.no_shadows,
                is_visible: mesh.is_visible,
                layer: mesh.layer,
                lod_in: mesh.lod_in,
                lod_out: mesh.lod_out,
                bounding_sphere: mesh.bounding_sphere,
                children: if sub_idx == 0 {
                    mesh.children.clone()
                } else {
                    Vec::new()
                },
            });
            remap.clear();
        }

        for &global_idx in tri {
            let local_idx = match remap.get(&global_idx) {
                Some(&id) => id,
                None => {
                    let id = cur_verts.len() as u32;
                    cur_verts.push(mesh.vertices[global_idx as usize]);
                    remap.insert(global_idx, id);
                    id
                }
            };
            cur_indices.push(local_idx);
        }
    }

    if !cur_indices.is_empty() || chunks.is_empty() {
        let sub_idx = chunks.len();
        chunks.push(Kn5Mesh {
            name: format!("{}_sub{sub_idx}", mesh.name),
            vertices: cur_verts,
            indices: cur_indices,
            material_id: mesh.material_id,
            is_transparent: mesh.is_transparent,
            is_renderable: mesh.is_renderable,
            cast_shadows: mesh.cast_shadows,
            no_shadows: mesh.no_shadows,
            is_visible: mesh.is_visible,
            layer: mesh.layer,
            lod_in: mesh.lod_in,
            lod_out: mesh.lod_out,
            bounding_sphere: mesh.bounding_sphere,
            children: if sub_idx == 0 {
                mesh.children.clone()
            } else {
                Vec::new()
            },
        });
    }

    Ok(chunks)
}

/// Statistics returned after writing a `.kn5` file.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Kn5WriteStats {
    pub total_vertices: usize,
    pub total_triangles: usize,
    pub split_meshes: usize,
}

/// Exact number of bytes [`write_kn5_bytes`] emits for a [`Kn5Scene`].
///
/// The textures are encoded one at a time and only their lengths are kept, so sizing a scene does
/// not hold a second copy of its texture payload; a texture the DDS cache has already kept comes
/// back for free.
pub fn estimate_kn5_byte_size(scene: &Kn5Scene) -> usize {
    let textures: Vec<usize> = scene
        .textures
        .iter()
        .map(|texture| {
            crate::dds::encode_texture_to_dds(&texture.name, &texture.data)
                .map(|data| data.len())
                // A texture that cannot be decoded still gives a useful lower bound; the writer
                // reports the real error.
                .unwrap_or(texture.data.len())
        })
        .collect();
    let mut size = KN5_MAGIC.len() + 4 + 4;
    for (texture, dds_len) in scene.textures.iter().zip(&textures) {
        size += 4 + 4 + crate::dds::dds_name(&texture.name).len() + 4 + dds_len;
    }
    size += materials_size(scene);
    size + node_size(&scene.root)
}

/// Bytes the material table takes, with every texture name swapped for the one it is written as.
fn materials_size(scene: &Kn5Scene) -> usize {
    let mut size = 4; // material count
    for mat in &scene.materials {
        size += 4 + mat.name.len() + 4 + mat.shader.len() + 1 + 1 + 4;
        size += 4; // properties count
        for prop in &mat.properties {
            size += 4 + prop.name.len() + 40;
        }
        size += 4; // texture mappings count
        for mapping in &mat.texture_mappings {
            size += 4
                + mapping.name.len()
                + 4
                + 4
                + written_texture_name(scene, &mapping.texture_name).len();
        }
    }
    size
}

/// Exact bytes [`write_node`] emits for `node`.
///
/// An oversized mesh is measured by the same [`split_mesh_16bit`] cut the writer applies, one mesh
/// at a time, so the two cannot disagree and no full copy of the tree is built to size it.
fn node_size(node: &Kn5Node) -> usize {
    match node {
        Kn5Node::Dummy { name, children, .. } => {
            let mut size = dummy_node_size(name);
            for child in children {
                size += match oversized_parts_of_node(child) {
                    // The parts of an oversized mesh sit directly in the dummy, so the dummy is
                    // measured one part at a time, exactly as the writer emits them.
                    Ok(Some(parts)) => parts.iter().map(mesh_node_size).sum::<usize>(),
                    _ => node_size(child),
                };
            }
            size
        }
        // The split failures are already reported by the writer; here they just mean the mesh
        // cannot be measured, so fall back to its unsplit size.
        Kn5Node::Mesh(mesh) if mesh.vertices.len() > KN5_MAX_VERTICES_U16 => {
            match split_mesh_16bit(mesh, KN5_MAX_VERTICES_U16) {
                Ok(parts) => {
                    let mut size = dummy_node_size(&mesh.name);
                    for part in &parts {
                        size += mesh_node_size(part);
                    }
                    for child in &mesh.children {
                        size += node_size(child);
                    }
                    size
                }
                Err(_) => mesh_node_size(mesh),
            }
        }
        Kn5Node::Mesh(mesh) => {
            let mut size = mesh_node_size(mesh);
            for child in &mesh.children {
                size += node_size(child);
            }
            size
        }
    }
}

fn dummy_node_size(name: &str) -> usize {
    4 + 4 + name.len() + 4 + 1 + 64
}

fn mesh_node_size(mesh: &Kn5Mesh) -> usize {
    57 + mesh.name.len() + mesh.vertices.len() * 44 + mesh.indices.len() * 2
}

/// Serializes a [`Kn5Scene`] into a complete Kunos `.kn5` v5 byte buffer with
/// exact upfront `Vec` capacity (zero reallocations).
pub fn write_kn5_bytes(scene: &Kn5Scene) -> Result<(Vec<u8>, Kn5WriteStats)> {
    let exact_bytes = estimate_kn5_byte_size(scene);
    let mut out = Vec::with_capacity(exact_bytes);
    let stats = write_kn5_to_writer(&mut out, scene)?;
    Ok((out, stats))
}

/// Writes a [`Kn5Scene`] directly to disk as a Kunos `.kn5` v5 binary file.
///
/// The scene is serialized straight into a buffered file: no byte buffer of the whole track is
/// built, and a mesh over the `u16` index limit is cut into sub-meshes as it is written instead of
/// being copied whole into a prepared copy of the node tree.
pub fn write_kn5_file(scene: &Kn5Scene, path: &Path) -> Result<Kn5WriteStats> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let file = std::fs::File::create(path)?;
    let mut writer = std::io::BufWriter::with_capacity(1 << 20, file);
    let stats = write_kn5_to_writer(&mut writer, scene)?;
    writer.flush()?;
    Ok(stats)
}

/// Converts the scene's embedded textures to DDS (with mipmaps), writing one at a time.
///
/// Only [`TEXTURES_AT_ONCE`] encoded textures are alive at a time: they are written and dropped
/// before the next ones, so a scene carrying a hundred orthophoto tiles never holds a second,
/// encoded copy of all of them. `scene.textures` keeps the PNG/JPEG source, which is what the 3D
/// preview serves.
fn write_kn5_textures<W: Write>(w: &mut W, scene: &Kn5Scene) -> Result<()> {
    use rayon::prelude::*;
    write_i32(w, scene.textures.len() as i32)?;
    let at_once = rayon::current_num_threads().clamp(1, TEXTURES_AT_ONCE);
    for batch in scene.textures.chunks(at_once) {
        let encoded: Vec<Result<Vec<u8>>> = batch
            .par_iter()
            .map(|texture| crate::dds::encode_texture_to_dds(&texture.name, &texture.data))
            .collect();
        for (texture, data) in batch.iter().zip(encoded) {
            let data = data?;
            write_i32(w, if texture.active { 1 } else { 0 })?;
            write_kn5_string(w, &crate::dds::dds_name(&texture.name))?;
            write_i32(w, data.len() as i32)?;
            w.write_all(&data)?;
        }
    }
    Ok(())
}

/// Textures encoded side by side while a file is written. Each one takes some forty megabytes
/// while it is being encoded, at the moment the build holds the most memory.
const TEXTURES_AT_ONCE: usize = 4;

/// The name a material binding carries for the texture `name`.
///
/// Every embedded texture is written as `.dds`, so a binding that points at one has to say so.
fn written_texture_name(scene: &Kn5Scene, name: &str) -> String {
    let embedded = scene.textures.iter().any(|texture| texture.name == name);
    let lower = name.to_ascii_lowercase();
    let image = [".png", ".jpg", ".jpeg"]
        .iter()
        .any(|extension| lower.ends_with(extension));
    if embedded || image {
        crate::dds::dds_name(name)
    } else {
        name.to_string()
    }
}

/// Writes the material table, moving every texture binding to the `.dds` name the writer emits.
fn write_kn5_materials<W: Write>(w: &mut W, scene: &Kn5Scene) -> Result<()> {
    write_i32(w, scene.materials.len() as i32)?;
    for mat in &scene.materials {
        write_kn5_string(w, &mat.name)?;
        write_kn5_string(w, &mat.shader)?;
        w.write_all(&[mat.blend_mode as u8])?;
        w.write_all(&[u8::from(mat.alpha_tested)])?;
        write_i32(w, mat.depth_mode as i32)?;

        write_i32(w, mat.properties.len() as i32)?;
        for prop in &mat.properties {
            write_kn5_string(w, &prop.name)?;
            write_f32(w, prop.value_a)?;
            for f in prop.value_b {
                write_f32(w, f)?;
            }
            for f in prop.value_c {
                write_f32(w, f)?;
            }
            for f in prop.value_d {
                write_f32(w, f)?;
            }
        }

        write_i32(w, mat.texture_mappings.len() as i32)?;
        for mapping in &mat.texture_mappings {
            write_kn5_string(w, &mapping.name)?;
            write_i32(w, mapping.slot)?;
            let bound = written_texture_name(scene, &mapping.texture_name);
            write_kn5_string(w, &bound)?;
        }
    }
    Ok(())
}

/// Serializes header, textures, materials and the node tree of `scene` into `w`.
fn write_kn5_to_writer<W: Write>(w: &mut W, scene: &Kn5Scene) -> Result<Kn5WriteStats> {
    // 1. Header: magic + version (5)
    w.write_all(KN5_MAGIC)?;
    write_i32(w, KN5_VERSION)?;

    // 2. Embedded textures, DDS with mipmaps
    write_kn5_textures(w, scene)?;

    // 3. Materials
    write_kn5_materials(w, scene)?;

    // 4. Node hierarchy, cutting any mesh over the `u16` index limit as it is written
    let mut stats = Kn5WriteStats::default();
    stats.split_meshes = count_meshes_over_limit(&scene.root);
    write_node(w, &scene.root, &scene.materials, &mut stats)?;
    Ok(stats)
}

fn count_meshes_over_limit(node: &Kn5Node) -> usize {
    match node {
        Kn5Node::Dummy { children, .. } => children.iter().map(count_meshes_over_limit).sum(),
        Kn5Node::Mesh(m) => {
            usize::from(m.vertices.len() > KN5_MAX_VERTICES_U16)
                + m.children.iter().map(count_meshes_over_limit).sum::<usize>()
        }
    }
}

/// Sub-meshes of a mesh over the `u16` index limit, or `None` when it already fits.
///
/// The cut leaves the source mesh untouched and holds one mesh's worth of vertices at a time, so
/// the writer can spill a whole track of oversized terrain meshes to disk without a copy of the
/// scene to hold it.
fn oversized_parts(mesh: &Kn5Mesh) -> Result<Option<Vec<Kn5Mesh>>> {
    if mesh.vertices.len() <= KN5_MAX_VERTICES_U16 {
        return Ok(None);
    }
    Ok(Some(split_mesh_16bit(mesh, KN5_MAX_VERTICES_U16)?))
}

/// The parts of `node` when the writer has to cut it, `None` for a node written as it is.
fn oversized_parts_of_node(node: &Kn5Node) -> Result<Option<Vec<Kn5Mesh>>> {
    match node {
        Kn5Node::Mesh(mesh) => oversized_parts(mesh),
        Kn5Node::Dummy { .. } => Ok(None),
    }
}

/// Number of child nodes the file holds for `children`.
///
/// A cut mesh does not add a node of its own under a dummy: its parts take the place of the node,
/// which is the tree the writer used to prepare before writing and the shape every `.kn5` of the
/// exporter already has.
///
/// The count is only exact after cutting, so a mesh over the limit is cut here and again when it
/// is written; each cut is dropped before the next one, which costs time on the few meshes of a
/// stage that are that big and no memory.
fn written_children_count(children: &[Kn5Node]) -> Result<usize> {
    let mut count = 0;
    for child in children {
        count += match oversized_parts_of_node(child)? {
            Some(parts) => parts.len(),
            None => 1,
        };
    }
    Ok(count)
}

fn write_node<W: Write>(
    w: &mut W,
    node: &Kn5Node,
    materials: &[Kn5Material],
    stats: &mut Kn5WriteStats,
) -> Result<()> {
    match node {
        Kn5Node::Dummy {
            name,
            active,
            transform,
            children,
        } => {
            write_i32(w, NodeClass::Dummy as i32)?;
            write_kn5_string(w, name)?;
            write_i32(w, written_children_count(children)? as i32)?;
            w.write_all(&[u8::from(*active)])?;
            for &val in &transform.m {
                write_f32(w, val)?;
            }
            for child in children {
                match oversized_parts_of_node(child)? {
                    Some(parts) => {
                        for part in &parts {
                            write_mesh_node(w, part, materials, stats)?;
                            for grandchild in &part.children {
                                write_node(w, grandchild, materials, stats)?;
                            }
                        }
                    }
                    None => write_node(w, child, materials, stats)?,
                }
            }
        }
        Kn5Node::Mesh(mesh) => match oversized_parts(mesh)? {
            // A mesh reached as a node of its own is wrapped in the dummy named after it, the way
            // it was before the writer spilt the tree: `_sub0`, `_sub1`... inside.
            Some(parts) => {
                write_i32(w, NodeClass::Dummy as i32)?;
                write_kn5_string(w, &mesh.name)?;
                write_i32(w, parts.len() as i32)?;
                w.write_all(&[1u8])?;
                for &val in &Transform4x4::identity().m {
                    write_f32(w, val)?;
                }
                for part in &parts {
                    write_mesh_node(w, part, materials, stats)?;
                    for child in &part.children {
                        write_node(w, child, materials, stats)?;
                    }
                }
            }
            None => {
                write_mesh_node(w, mesh, materials, stats)?;
                for child in &mesh.children {
                    write_node(w, child, materials, stats)?;
                }
            }
        },
    }
    Ok(())
}

/// Writes the vertices of a mesh once each and points the triangles at the first copy.
///
/// The pipeline lays a tile out quad by quad, so a grass, gravel or wear tile repeats over half its
/// vertices —same position, normal, tangent and UV— and every repetition costs 44 bytes. Merging
/// them leaves the picture as it was: the triangles keep their order and their corners, only the
/// vertex buffer shrinks. Everything that reads the geometry of a mesh —the writer and the preview
/// buffers— takes it from here, so the two cannot disagree.
pub fn shared_vertices(mesh: &Kn5Mesh) -> Option<(Vec<Kn5Vertex>, Vec<u32>)> {
    let mut first: HashMap<[u32; 11], u32> = HashMap::with_capacity(mesh.vertices.len());
    let mut vertices: Vec<Kn5Vertex> = Vec::with_capacity(mesh.vertices.len());
    let mut remap: Vec<u32> = Vec::with_capacity(mesh.vertices.len());
    for v in &mesh.vertices {
        let key = [
            v.position[0].to_bits(),
            v.position[1].to_bits(),
            v.position[2].to_bits(),
            v.normal[0].to_bits(),
            v.normal[1].to_bits(),
            v.normal[2].to_bits(),
            v.uv[0].to_bits(),
            v.uv[1].to_bits(),
            v.tangent[0].to_bits(),
            v.tangent[1].to_bits(),
            v.tangent[2].to_bits(),
        ];
        let next = vertices.len() as u32;
        let index = *first.entry(key).or_insert_with(|| {
            vertices.push(Kn5Vertex {
                position: v.position,
                normal: v.normal,
                uv: v.uv,
                tangent: v.tangent,
            });
            next
        });
        remap.push(index);
    }
    if vertices.len() == mesh.vertices.len() {
        return None;
    }
    let indices = mesh.indices.iter().map(|&i| remap[i as usize]).collect();
    Some((vertices, indices))
}

/// Writes one mesh node that already fits in `u16` indices, children not included.
fn write_mesh_node<W: Write>(
    w: &mut W,
    mesh: &Kn5Mesh,
    materials: &[Kn5Material],
    stats: &mut Kn5WriteStats,
) -> Result<()> {
    if mesh.material_id >= materials.len() && !materials.is_empty() {
        return Err(AcFormatsError::InvalidKn5(format!(
            "Mesh '{}' references material_id {}, but only {} materials exist",
            mesh.name,
            mesh.material_id,
            materials.len()
        )));
    }
    write_i32(w, NodeClass::Mesh as i32)?;
    write_kn5_string(w, &mesh.name)?;
    write_i32(w, mesh.children.len() as i32)?;

    // Cabecera del nodo malla tal como la lee AC: `active` (común a todos los nodos),
    // y luego `castShadows`, `isVisible`, `isTransparent`. El `isRenderable` va al final
    // del nodo, tras la esfera envolvente. Con el orden cambiado AC recibe `active = 0`
    // en toda malla opaca y no la dibuja (solo quedaban los árboles), o mete todas las
    // mallas en la pasada de transparencias. Solo va a la pasada de transparencias lo que
    // de verdad se mezcla: el alpha test (los árboles) recorta el texel y escribe
    // profundidad, así que se dibuja como opaco, igual que en las pistas de Kunos.
    let material = materials.get(mesh.material_id);
    let is_blended = material.is_some_and(Kn5Material::is_blended);
    let transparent = mesh.is_transparent || is_blended;
    let cast_shadows =
        !mesh.no_shadows && (mesh.cast_shadows || (mesh.is_renderable && !transparent));
    w.write_all(&[1u8])?; // active
    w.write_all(&[u8::from(cast_shadows)])?;
    w.write_all(&[u8::from(mesh.is_visible)])?;
    w.write_all(&[u8::from(transparent)])?;

    let shared = shared_vertices(mesh);
    let (vertices, indices) = match &shared {
        Some((v, i)) => (v.as_slice(), i.as_slice()),
        None => (mesh.vertices.as_slice(), mesh.indices.as_slice()),
    };

    write_i32(w, vertices.len() as i32)?;
    for v in vertices {
        let mut buf = [0u8; 44];
        buf[0..4].copy_from_slice(&v.position[0].to_le_bytes());
        buf[4..8].copy_from_slice(&v.position[1].to_le_bytes());
        buf[8..12].copy_from_slice(&v.position[2].to_le_bytes());
        buf[12..16].copy_from_slice(&v.normal[0].to_le_bytes());
        buf[16..20].copy_from_slice(&v.normal[1].to_le_bytes());
        buf[20..24].copy_from_slice(&v.normal[2].to_le_bytes());
        buf[24..28].copy_from_slice(&v.uv[0].to_le_bytes());
        buf[28..32].copy_from_slice(&v.uv[1].to_le_bytes());
        buf[32..36].copy_from_slice(&v.tangent[0].to_le_bytes());
        buf[36..40].copy_from_slice(&v.tangent[1].to_le_bytes());
        buf[40..44].copy_from_slice(&v.tangent[2].to_le_bytes());
        w.write_all(&buf)?;
    }

    write_i32(w, indices.len() as i32)?;
    for &idx in indices {
        let idx_u16 = u16::try_from(idx).map_err(|_| {
            AcFormatsError::InvalidKn5(format!(
                "Mesh '{}' has index {idx} exceeding u16",
                mesh.name
            ))
        })?;
        w.write_all(&idx_u16.to_le_bytes())?;
    }

    write_i32(w, mesh.material_id as i32)?;
    write_i32(w, mesh.layer)?;
    write_f32(w, mesh.lod_in)?;
    write_f32(w, mesh.lod_out)?;

    let (center, radius) = mesh.written_bounding_sphere();
    for f in center {
        write_f32(w, f)?;
    }
    write_f32(w, radius)?;
    w.write_all(&[u8::from(mesh.is_renderable)])?;

    stats.total_vertices += mesh.vertices.len();
    stats.total_triangles += mesh.indices.len() / 3;
    Ok(())
}

fn write_kn5_string<W: Write>(w: &mut W, s: &str) -> Result<()> {
    let bytes = s.as_bytes();
    write_i32(w, bytes.len() as i32)?;
    w.write_all(bytes)?;
    Ok(())
}

fn write_i32<W: Write>(w: &mut W, v: i32) -> Result<()> {
    w.write_all(&v.to_le_bytes())?;
    Ok(())
}

fn write_f32<W: Write>(w: &mut W, v: f32) -> Result<()> {
    w.write_all(&v.to_le_bytes())?;
    Ok(())
}
