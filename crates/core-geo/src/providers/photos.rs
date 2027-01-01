// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! CC0 photographic surface textures: manifest, one-time download and user cache.
//!
//! TerraCorsa never hosts or redistributes third-party imagery. This module holds only the
//! fixed list of resources (source, id, URL, license and SHA-256) and the code that fetches
//! them once into the user cache, verifies the digest and reuses them afterwards.

use std::fs;
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use zip::ZipArchive;

use crate::error::{GeoError, Result};
use crate::providers::cache::{default_geo_cache_dir, write_file_atomic};
use crate::providers::http::HttpTransport;
use crate::providers::osm::{RetryPolicy, Sleeper, ThreadSleeper};

/// License of every resource in [`PHOTO_TEXTURES`].
pub const PHOTO_TEXTURE_LICENSE: &str = "CC0-1.0";

/// Surface a photographic texture replaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PhotoSurface {
    /// Main carriageway: dark, coarse asphalt.
    Asphalt,
    /// Secondary road: paler, patched asphalt.
    AsphaltWorn,
    /// Unpaved track.
    Dirt,
    /// Compacted gravel road.
    Gravel,
    /// Rendered village wall (no windows: those are painted on top by the exporter).
    Facade,
    /// Curved Arabic roof tile.
    Roof,
    /// Concrete of industrial halls and bridges.
    Concrete,
    /// Dry grass terrain.
    Grass,
    /// Rock cut face of a road cutting: reddish sandstone.
    Rock,
    /// Bare soil seen from close by, as the grain laid over the aerial photo.
    GroundDirt,
    /// Stony ground seen from close by, as the grain laid over the aerial photo.
    GroundRock,
}

impl PhotoSurface {
    /// Every surface, in the order the manifest lists them. Pavements and kerb stones are not
    /// here: they are generated, because their tiles must keep their real size.
    pub const ALL: [Self; 11] = [
        Self::Asphalt,
        Self::AsphaltWorn,
        Self::Dirt,
        Self::Gravel,
        Self::Facade,
        Self::Roof,
        Self::Concrete,
        Self::Grass,
        Self::Rock,
        Self::GroundDirt,
        Self::GroundRock,
    ];

    /// Stable key used in cache paths and reports.
    pub const fn key(self) -> &'static str {
        match self {
            Self::Asphalt => "asphalt",
            Self::AsphaltWorn => "asphalt_worn",
            Self::Dirt => "dirt",
            Self::Gravel => "gravel",
            Self::Facade => "facade",
            Self::Roof => "roof",
            Self::Concrete => "concrete",
            Self::Grass => "grass",
            Self::Rock => "rock",
            Self::GroundDirt => "ground_dirt",
            Self::GroundRock => "ground_rock",
        }
    }

    /// Human-readable Spanish label used by the CLI.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Asphalt => "asfalto",
            Self::AsphaltWorn => "asfalto gastado",
            Self::Dirt => "tierra",
            Self::Gravel => "grava",
            Self::Facade => "fachada",
            Self::Roof => "tejado",
            Self::Concrete => "hormigón",
            Self::Grass => "hierba seca",
            Self::Rock => "roca",
            Self::GroundDirt => "suelo de tierra",
            Self::GroundRock => "suelo de piedra",
        }
    }
}

/// Where a photographic texture comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PhotoSource {
    /// <https://polyhaven.com> (CC0).
    PolyHaven,
    /// <https://ambientcg.com> (CC0).
    AmbientCg,
}

impl PhotoSource {
    /// Directory name inside the texture cache.
    pub const fn key(self) -> &'static str {
        match self {
            Self::PolyHaven => "polyhaven",
            Self::AmbientCg => "ambientcg",
        }
    }

    /// Name shown to the user and in `ATTRIBUTION.txt`.
    pub const fn display_name(self) -> &'static str {
        match self {
            Self::PolyHaven => "Poly Haven",
            Self::AmbientCg => "ambientCG",
        }
    }
}

/// One map (color or normal) of a photographic texture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhotoMap {
    /// File name inside the asset archive and in the cache directory.
    pub file_name: &'static str,
    /// Direct download URL when the map is not carried inside an archive.
    pub url: Option<&'static str>,
    /// SHA-256 of `url` when the map is a direct download.
    pub sha256: Option<&'static str>,
}

/// How the maps of an asset are transferred.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhotoDownload {
    /// ambientCG publishes one 1K-JPG zip that holds every map.
    Archive {
        url: &'static str,
        sha256: &'static str,
    },
    /// Poly Haven serves each map as its own JPG file.
    Files,
}

impl PhotoDownload {
    /// URL of the archive when the maps are transferred together.
    pub fn archive_url(self) -> Option<&'static str> {
        match self {
            Self::Archive { url, .. } => Some(url),
            Self::Files => None,
        }
    }
}

/// A fixed entry of the photographic texture manifest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhotoAsset {
    /// Surface this texture replaces.
    pub surface: PhotoSurface,
    /// Resource id at the source.
    pub id: &'static str,
    /// Human name of the resource.
    pub name: &'static str,
    pub source: PhotoSource,
    /// Original resource page, shown to the user for credit and license checks.
    pub page_url: &'static str,
    pub license: &'static str,
    pub download: PhotoDownload,
    pub color: PhotoMap,
    pub normal: Option<PhotoMap>,
    /// Photographic detail composed into the surface tile instead of being written as a
    /// texture of its own (the wooden shutters of the facade).
    pub detail: Option<PhotoMap>,
}

impl PhotoAsset {
    /// URL of the color map when it is downloaded on its own.
    pub fn color_url(&self) -> Option<&'static str> {
        self.color.url
    }

    /// SHA-256 of the color map when it is downloaded on its own.
    pub fn color_sha256(&self) -> Option<&'static str> {
        self.color.sha256
    }

    /// True when this asset carries a normal map (AC's `txNormal` slot).
    pub fn has_normal(&self) -> bool {
        self.normal.is_some()
    }
}

/// The whole manifest: one CC0 resource per surface.
///
/// Poly Haven serves each map as a 1K JPG, ambientCG publishes a 1K-JPG zip with every map. The
/// two close-up grounds are 2K: they repeat every two metres right under the camera.
/// Normal maps are the DirectX variants: Assetto Corsa's `ksPerPixelNM` expects the green
/// channel pointing down, unlike OpenGL's convention.
pub const PHOTO_TEXTURES: [PhotoAsset; 11] = [
    PhotoAsset {
        surface: PhotoSurface::Asphalt,
        id: "Road012A",
        name: "Road 012 A",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Road012A",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Road012A_1K-JPG.zip",
            sha256: "4b5a23613ad8aec610972cae9ae553fc3892464f76b727f71d06e2be679e9811",
        },
        color: PhotoMap {
            file_name: "Road012A_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        normal: Some(PhotoMap {
            file_name: "Road012A_1K-JPG_NormalDX.jpg",
            url: None,
            sha256: None,
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::AsphaltWorn,
        id: "Asphalt031",
        name: "Asphalt 031",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Asphalt031",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Asphalt031_1K-JPG.zip",
            sha256: "f98114b8fb083fc65925c3b4568b131e37c9a23357d432a16e59676dbc69f964",
        },
        color: PhotoMap {
            file_name: "Asphalt031_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        normal: Some(PhotoMap {
            file_name: "Asphalt031_1K-JPG_NormalDX.jpg",
            url: None,
            sha256: None,
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::Dirt,
        id: "dirt",
        name: "Dirt",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/dirt",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "dirt_diff_1k.jpg",
            url: Some("https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/dirt/dirt_diff_1k.jpg"),
            sha256: Some("6ce6ca7e28ed046f7f93fa60dcb29f8cf42cd5a539adc5676675acccfa34efd3"),
        },
        normal: None,
    },
    PhotoAsset {
        surface: PhotoSurface::Gravel,
        id: "Gravel043",
        name: "Gravel 043",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Gravel043",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Gravel043_1K-JPG.zip",
            sha256: "bca54835c7c71bea4b4b9f27fbef127d666fa1cf7de16f2b04f0ceb4294e784c",
        },
        color: PhotoMap {
            file_name: "Gravel043_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        normal: Some(PhotoMap {
            file_name: "Gravel043_1K-JPG_NormalDX.jpg",
            url: None,
            sha256: None,
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::Facade,
        id: "plastered_wall",
        name: "Plastered Wall",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/plastered_wall",
        license: PHOTO_TEXTURE_LICENSE,
        // A real wooden shutter, composed over the wall where the procedural material used to
        // paint its window: Poly Haven has plenty of village walls but no complete facade with
        // windows, and painting them by code is what made the wall look like a cartoon.
        detail: Some(PhotoMap {
            file_name: "facade_shutter_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/wood_shutter/wood_shutter_diff_1k.jpg",
            ),
            sha256: Some("105782fbf53fe803c8ef781bb441f525b23c571a3bc688d208989d805bfaaeea"),
        }),
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "plastered_wall_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/plastered_wall/plastered_wall_diff_1k.jpg",
            ),
            sha256: Some("73312ebb6eabc8e0a55addd8a82a8924bcd1e717b9488a887cc77f14b6ea554e"),
        },
        normal: Some(PhotoMap {
            file_name: "plastered_wall_nor_dx_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/plastered_wall/plastered_wall_nor_dx_1k.jpg",
            ),
            sha256: Some("c2e51bbd9edc6ba2343e81b01c3f9c141f51b076c423d9fd683c9a61af7f5074"),
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::Roof,
        id: "clay_roof_tiles",
        name: "Clay Roof Tiles",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/clay_roof_tiles",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "clay_roof_tiles_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/clay_roof_tiles/clay_roof_tiles_diff_1k.jpg",
            ),
            sha256: Some("aac0f4e742a2cce21afb5dfb523b47c720c6a8e2782a312b823608fe3f80eae6"),
        },
        normal: Some(PhotoMap {
            file_name: "clay_roof_tiles_nor_dx_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/clay_roof_tiles/clay_roof_tiles_nor_dx_1k.jpg",
            ),
            sha256: Some("1d08fb2dbb3d91c601c612b43232c3f26977559dbe6e6ae57b17904fa0e46b60"),
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::Concrete,
        id: "Concrete048",
        name: "Concrete 048",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Concrete048",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Concrete048_1K-JPG.zip",
            sha256: "af13b985a7a72c89f2a8e0c8ef5651a8f13126bf792b5ca5f6a0861712156df6",
        },
        color: PhotoMap {
            file_name: "Concrete048_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        normal: None,
    },
    PhotoAsset {
        surface: PhotoSurface::Grass,
        id: "withered_grass",
        name: "Withered Grass",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/withered_grass",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "withered_grass_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/withered_grass/withered_grass_diff_1k.jpg",
            ),
            sha256: Some("8bebfb639ef74f651bc445526c46c845beee52a86d831848b82eb2bbbf2d98ee"),
        },
        normal: None,
    },
    // La cara del desmonte de arenisca rojiza: el acantilado fotografiado tiene el grano y las
    // vetas horizontales de la roca cortada, no el de una pared de sillares.
    PhotoAsset {
        surface: PhotoSurface::Rock,
        id: "cliff_side",
        name: "Cliff Side",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/cliff_side",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "cliff_side_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/cliff_side/cliff_side_diff_1k.jpg",
            ),
            sha256: Some("5c6858541108fc34e5726ecf4d8d942d6301155c489e7341619260f2909570c5"),
        },
        normal: Some(PhotoMap {
            file_name: "cliff_side_nor_dx_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/cliff_side/cliff_side_nor_dx_1k.jpg",
            ),
            sha256: Some("14a4e0295dab099700d7031f4bb444b6328e2a4380b7d54b57e61c4e073dc40b"),
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::GroundDirt,
        id: "red_dirt_mud_01",
        name: "Red Dirt Mud 01",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/red_dirt_mud_01",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "red_dirt_mud_01_diff_2k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/red_dirt_mud_01/red_dirt_mud_01_diff_2k.jpg",
            ),
            sha256: Some("d5367afb82bd4fc09ec234e0c09ec43a7f6fc14dbe0469fe5ed7045b7660631e"),
        },
        normal: Some(PhotoMap {
            file_name: "red_dirt_mud_01_nor_dx_2k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/red_dirt_mud_01/red_dirt_mud_01_nor_dx_2k.jpg",
            ),
            sha256: Some("6325120384c88de1fef65774c477f22fcfd4502c888fa185dea53ca65e829de7"),
        }),
    },
    PhotoAsset {
        surface: PhotoSurface::GroundRock,
        id: "rock_ground_02",
        name: "Rock Ground 02",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/rock_ground_02",
        license: PHOTO_TEXTURE_LICENSE,
        detail: None,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "rock_ground_02_diff_2k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/rock_ground_02/rock_ground_02_diff_2k.jpg",
            ),
            sha256: Some("c8d35e03a2d2b2dfb39d686e44e45b9ceff3bdc5e9ed9e82393997b1d2a48880"),
        },
        normal: None,
    },
];

/// Part of the tree atlas that a CC0 photograph paints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TreeTextureKind {
    /// Fissured brown bark of pines, holm oaks and roble trunks.
    BarkDark,
    /// Pale grey bark of the poplars of the river banks.
    BarkPale,
    /// Broad ovate leaf of the poplars and the holm oaks.
    LeafOvate,
    /// Compound many-leaflet leaf: the roble boughs and the pine needle sprays.
    LeafCompound,
    /// Serrated leaf of the low scrub.
    LeafSerrated,
}

impl TreeTextureKind {
    /// Every kind, in the order the manifest lists them.
    pub const ALL: [Self; 5] = [
        Self::BarkDark,
        Self::BarkPale,
        Self::LeafOvate,
        Self::LeafCompound,
        Self::LeafSerrated,
    ];

    /// Stable key used in cache paths and reports.
    pub const fn key(self) -> &'static str {
        match self {
            Self::BarkDark => "bark_dark",
            Self::BarkPale => "bark_pale",
            Self::LeafOvate => "leaf_ovate",
            Self::LeafCompound => "leaf_compound",
            Self::LeafSerrated => "leaf_serrated",
        }
    }

    /// Human-readable Spanish label used by the CLI.
    pub const fn label(self) -> &'static str {
        match self {
            Self::BarkDark => "corteza oscura",
            Self::BarkPale => "corteza clara",
            Self::LeafOvate => "hoja oval",
            Self::LeafCompound => "hoja compuesta",
            Self::LeafSerrated => "hoja aserrada",
        }
    }

    /// True for the leaves, which need a cut-out opacity map; the barks are opaque tiles.
    pub const fn is_leaf(self) -> bool {
        matches!(
            self,
            Self::LeafOvate | Self::LeafCompound | Self::LeafSerrated
        )
    }
}

/// A fixed entry of the tree texture manifest: one CC0 photograph of bark or leaves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TreeTextureAsset {
    pub kind: TreeTextureKind,
    /// Resource id at the source.
    pub id: &'static str,
    /// Human name of the resource.
    pub name: &'static str,
    pub source: PhotoSource,
    /// Original resource page, shown to the user for credit and license checks.
    pub page_url: &'static str,
    pub license: &'static str,
    pub download: PhotoDownload,
    pub color: PhotoMap,
    /// Cut-out mask of a leaf photograph: the tree atlas draws its alpha from here.
    pub opacity: Option<PhotoMap>,
}

/// The whole tree manifest: the barks and leaves the atlas is painted from.
///
/// The leaves are ambientCG material sets (colour plus opacity inside one 1K JPG zip); the
/// barks are single Poly Haven 1K JPGs.
pub const TREE_TEXTURES: [TreeTextureAsset; 5] = [
    TreeTextureAsset {
        kind: TreeTextureKind::BarkDark,
        id: "pine_bark",
        name: "Pine Bark",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/pine_bark",
        license: PHOTO_TEXTURE_LICENSE,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "pine_bark_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/pine_bark/pine_bark_diff_1k.jpg",
            ),
            sha256: Some("89ddfbff0388d30caff902ba600cdf75eb1e651ca71ece6594b5a9b27abb47ab"),
        },
        opacity: None,
    },
    TreeTextureAsset {
        kind: TreeTextureKind::BarkPale,
        id: "japanese_hackberry_bark",
        name: "Japanese Hackberry Bark",
        source: PhotoSource::PolyHaven,
        page_url: "https://polyhaven.com/a/japanese_hackberry_bark",
        license: PHOTO_TEXTURE_LICENSE,
        download: PhotoDownload::Files,
        color: PhotoMap {
            file_name: "japanese_hackberry_bark_diff_1k.jpg",
            url: Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/japanese_hackberry_bark/japanese_hackberry_bark_diff_1k.jpg",
            ),
            sha256: Some("7fe83e97d403417c736af39f5b7713d0d887d2f985ec9078054579b402040540"),
        },
        opacity: None,
    },
    TreeTextureAsset {
        kind: TreeTextureKind::LeafOvate,
        id: "Leaf001",
        name: "Leaf 001",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Leaf001",
        license: PHOTO_TEXTURE_LICENSE,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Leaf001_1K-JPG.zip",
            sha256: "9f5fbaf05e0f5049bc6d17681ee522ab87e3f642990d91c027643440acecdda8",
        },
        color: PhotoMap {
            file_name: "Leaf001_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        opacity: Some(PhotoMap {
            file_name: "Leaf001_1K-JPG_Opacity.jpg",
            url: None,
            sha256: None,
        }),
    },
    TreeTextureAsset {
        kind: TreeTextureKind::LeafCompound,
        id: "Leaf003",
        name: "Leaf 003",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Leaf003",
        license: PHOTO_TEXTURE_LICENSE,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Leaf003_1K-JPG.zip",
            sha256: "68dfdf0ae89146d4cb80c29ee6cb8c86e4575efdb18b841f84dc7ee82178164f",
        },
        color: PhotoMap {
            file_name: "Leaf003_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        opacity: Some(PhotoMap {
            file_name: "Leaf003_1K-JPG_Opacity.jpg",
            url: None,
            sha256: None,
        }),
    },
    TreeTextureAsset {
        kind: TreeTextureKind::LeafSerrated,
        id: "Leaf002",
        name: "Leaf 002",
        source: PhotoSource::AmbientCg,
        page_url: "https://ambientcg.com/a/Leaf002",
        license: PHOTO_TEXTURE_LICENSE,
        download: PhotoDownload::Archive {
            url: "https://ambientcg.com/get?file=Leaf002_1K-JPG.zip",
            sha256: "fbfd7f17528c9f0ac2fde45c08d45a5d2536573a3e405f5a857330346a6445eb",
        },
        color: PhotoMap {
            file_name: "Leaf002_1K-JPG_Color.jpg",
            url: None,
            sha256: None,
        },
        opacity: Some(PhotoMap {
            file_name: "Leaf002_1K-JPG_Opacity.jpg",
            url: None,
            sha256: None,
        }),
    },
];

/// Manifest entry for a part of the tree atlas.
pub fn tree_texture(kind: TreeTextureKind) -> &'static TreeTextureAsset {
    TREE_TEXTURES
        .iter()
        .find(|asset| asset.kind == kind)
        .expect("the manifest lists every TreeTextureKind")
}

/// Manifest entry for a surface.
pub fn photo_asset(surface: PhotoSurface) -> &'static PhotoAsset {
    PHOTO_TEXTURES
        .iter()
        .find(|asset| asset.surface == surface)
        .expect("the manifest lists every PhotoSurface")
}

/// Raw color and normal bytes of one cached texture, plus its optional composed detail.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PhotoMaps {
    pub color: Vec<u8>,
    pub normal: Option<Vec<u8>>,
    pub detail: Option<Vec<u8>>,
}

/// State of one manifest entry in the user cache.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhotoTextureStatus {
    pub asset: &'static PhotoAsset,
    pub color_bytes: Option<u64>,
    pub normal_bytes: Option<u64>,
}

impl PhotoTextureStatus {
    /// True when every map the manifest asks for is on disk.
    pub fn is_cached(&self) -> bool {
        self.color_bytes.is_some()
            && (self.normal_bytes.is_some() || !self.asset.has_normal())
    }

    /// Bytes occupied by the cached maps of this entry.
    pub fn total_bytes(&self) -> u64 {
        self.color_bytes.unwrap_or(0) + self.normal_bytes.unwrap_or(0)
    }
}

/// Cache state of one tree manifest entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TreeTextureStatus {
    pub asset: &'static TreeTextureAsset,
    pub color_bytes: Option<u64>,
    pub opacity_bytes: Option<u64>,
}

impl TreeTextureStatus {
    /// True when every map the manifest asks for is on disk.
    pub fn is_cached(&self) -> bool {
        self.color_bytes.is_some() && (self.opacity_bytes.is_some() || self.asset.opacity.is_none())
    }

    /// Bytes occupied by the cached maps of this entry.
    pub fn total_bytes(&self) -> u64 {
        self.color_bytes.unwrap_or(0) + self.opacity_bytes.unwrap_or(0)
    }
}

/// Colour and, for a leaf, cut-out mask bytes of one cached tree texture.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TreeTextureMaps {
    pub color: Vec<u8>,
    pub opacity: Option<Vec<u8>>,
}

/// One-time download cache for photographic textures: `<dir>/<source>/<id>/<map file>`.
#[derive(Debug, Clone)]
pub struct PhotoTextureCache {
    dir: PathBuf,
}

impl PhotoTextureCache {
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        Self { dir: dir.into() }
    }

    /// Cache under the same root the geospatial data uses (`TERRACORSA_CACHE_DIR` or the
    /// system user cache), in a `textures` subdirectory.
    pub fn default_cache() -> Self {
        Self::new(default_geo_cache_dir().join("textures"))
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Directory that holds all maps of `asset`.
    pub fn asset_dir(&self, asset: &PhotoAsset) -> PathBuf {
        self.dir.join(asset.source.key()).join(asset.id)
    }

    pub fn color_path(&self, asset: &PhotoAsset) -> PathBuf {
        self.asset_dir(asset).join(asset.color.file_name)
    }

    pub fn normal_path(&self, asset: &PhotoAsset) -> Option<PathBuf> {
        asset
            .normal
            .map(|normal| self.asset_dir(asset).join(normal.file_name))
    }

    /// Path of the detail map composed into the surface tile, when the manifest asks for one.
    pub fn detail_path(&self, asset: &PhotoAsset) -> Option<PathBuf> {
        asset
            .detail
            .map(|detail| self.asset_dir(asset).join(detail.file_name))
    }

    /// True when the color map and, if the manifest asks for them, the normal and detail maps
    /// exist.
    pub fn is_cached(&self, asset: &PhotoAsset) -> bool {
        if !self.color_path(asset).is_file() {
            return false;
        }
        if let Some(path) = self.normal_path(asset) {
            if !path.is_file() {
                return false;
            }
        }
        match self.detail_path(asset) {
            Some(path) => path.is_file(),
            None => true,
        }
    }

    /// Reads the cached maps of `asset`, or `None` when it is not fully downloaded.
    pub fn maps(&self, asset: &PhotoAsset) -> Option<PhotoMaps> {
        if !self.is_cached(asset) {
            return None;
        }
        let color = fs::read(self.color_path(asset)).ok()?;
        let normal = match self.normal_path(asset) {
            Some(path) => Some(fs::read(path).ok()?),
            None => None,
        };
        let detail = match self.detail_path(asset) {
            Some(path) => Some(fs::read(path).ok()?),
            None => None,
        };
        Some(PhotoMaps {
            color,
            normal,
            detail,
        })
    }

    /// Absolute paths of the cached maps, for reports and tests.
    pub fn cached_paths(&self, asset: &PhotoAsset) -> Option<(PathBuf, Option<PathBuf>)> {
        if !self.is_cached(asset) {
            return None;
        }
        Some((self.color_path(asset), self.normal_path(asset)))
    }

    /// Cache state of every manifest entry.
    pub fn status(&self) -> Vec<PhotoTextureStatus> {
        PHOTO_TEXTURES
            .iter()
            .map(|asset| {
                let color_bytes = fs::metadata(self.color_path(asset)).ok().map(|m| m.len());
                let normal_bytes = self
                    .normal_path(asset)
                    .and_then(|path| fs::metadata(path).ok().map(|m| m.len()));
                PhotoTextureStatus {
                    asset,
                    color_bytes,
                    normal_bytes,
                }
            })
            .collect()
    }

    /// Manifest entries that are fully cached.
    pub fn cached_assets(&self) -> Vec<&'static PhotoAsset> {
        PHOTO_TEXTURES
            .iter()
            .filter(|asset| self.is_cached(asset))
            .collect()
    }

    /// Directory that holds the maps of a tree texture.
    pub fn tree_asset_dir(&self, asset: &TreeTextureAsset) -> PathBuf {
        self.dir.join(asset.source.key()).join(asset.id)
    }

    pub fn tree_color_path(&self, asset: &TreeTextureAsset) -> PathBuf {
        self.tree_asset_dir(asset).join(asset.color.file_name)
    }

    pub fn tree_opacity_path(&self, asset: &TreeTextureAsset) -> Option<PathBuf> {
        asset
            .opacity
            .map(|opacity| self.tree_asset_dir(asset).join(opacity.file_name))
    }

    /// True when the colour map and, for a leaf, its cut-out mask are on disk.
    pub fn is_tree_cached(&self, asset: &TreeTextureAsset) -> bool {
        if !self.tree_color_path(asset).is_file() {
            return false;
        }
        match self.tree_opacity_path(asset) {
            Some(path) => path.is_file(),
            None => true,
        }
    }

    /// Reads the cached maps of a tree texture, or `None` when it is not fully downloaded.
    pub fn tree_maps(&self, asset: &TreeTextureAsset) -> Option<TreeTextureMaps> {
        if !self.is_tree_cached(asset) {
            return None;
        }
        let color = fs::read(self.tree_color_path(asset)).ok()?;
        let opacity = match self.tree_opacity_path(asset) {
            Some(path) => Some(fs::read(path).ok()?),
            None => None,
        };
        Some(TreeTextureMaps { color, opacity })
    }

    /// Cache state of every tree manifest entry.
    pub fn tree_status(&self) -> Vec<TreeTextureStatus> {
        TREE_TEXTURES
            .iter()
            .map(|asset| TreeTextureStatus {
                asset,
                color_bytes: fs::metadata(self.tree_color_path(asset))
                    .ok()
                    .map(|m| m.len()),
                opacity_bytes: self
                    .tree_opacity_path(asset)
                    .and_then(|path| fs::metadata(path).ok().map(|m| m.len())),
            })
            .collect()
    }
}

/// Downloads and verifies photographic textures, one at a time.
pub struct PhotoTextureDownloader {
    cache: PhotoTextureCache,
    transport: Arc<dyn HttpTransport>,
    retry: RetryPolicy,
    sleeper: Arc<dyn Sleeper>,
}

impl PhotoTextureDownloader {
    pub fn new(cache: PhotoTextureCache, transport: Arc<dyn HttpTransport>) -> Self {
        Self {
            cache,
            transport,
            retry: RetryPolicy::default(),
            sleeper: Arc::new(ThreadSleeper),
        }
    }

    pub fn with_retry_policy(mut self, retry: RetryPolicy) -> Self {
        self.retry = retry;
        self
    }

    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        self.sleeper = sleeper;
        self
    }

    pub fn cache(&self) -> &PhotoTextureCache {
        &self.cache
    }

    /// Downloads one asset unless it is already cached, retrying with backoff.
    pub fn download(&self, asset: &PhotoAsset) -> Result<()> {
        if self.cache.is_cached(asset) {
            return Ok(());
        }
        let mut attempt = 1_u32;
        loop {
            match self.fetch_and_store(asset) {
                Ok(()) => return Ok(()),
                Err(_) if attempt < self.retry.max_attempts_per_mirror => {
                    self.sleeper.sleep(self.retry.backoff(attempt));
                    attempt += 1;
                }
                Err(error) => return Err(error),
            }
        }
    }

    /// Downloads one bark or leaf photograph unless it is already cached, retrying with backoff.
    pub fn download_tree_texture(&self, asset: &TreeTextureAsset) -> Result<()> {
        if self.cache.is_tree_cached(asset) {
            return Ok(());
        }
        let mut attempt = 1_u32;
        loop {
            match self.fetch_tree_and_store(asset) {
                Ok(()) => return Ok(()),
                Err(_) if attempt < self.retry.max_attempts_per_mirror => {
                    self.sleeper.sleep(self.retry.backoff(attempt));
                    attempt += 1;
                }
                Err(error) => return Err(error),
            }
        }
    }

    fn fetch_tree_and_store(&self, asset: &TreeTextureAsset) -> Result<()> {
        let (color, opacity) = match asset.download {
            PhotoDownload::Archive { url, sha256 } => {
                let archive = self.fetch_url(url, Some(sha256))?;
                let mut zip =
                    ZipArchive::new(Cursor::new(archive.as_slice())).map_err(|error| {
                        GeoError::ParseError(format!(
                            "the download of {} is not a zip: {error}",
                            asset.id
                        ))
                    })?;
                let color = read_zip_member(&mut zip, asset.color.file_name, asset.id)?;
                let opacity = match asset.opacity {
                    Some(map) => Some(read_zip_member(&mut zip, map.file_name, asset.id)?),
                    None => None,
                };
                (color, opacity)
            }
            PhotoDownload::Files => {
                let color = self.fetch_direct_map(asset.id, &asset.color)?;
                let opacity = match asset.opacity {
                    Some(map) => Some(self.fetch_direct_map(asset.id, &map)?),
                    None => None,
                };
                (color, opacity)
            }
        };

        let dir = self.cache.tree_asset_dir(asset);
        fs::create_dir_all(&dir)?;
        write_file_atomic(&dir, &self.cache.tree_color_path(asset), &color)?;
        if let (Some(bytes), Some(path)) = (&opacity, self.cache.tree_opacity_path(asset)) {
            write_file_atomic(&dir, &path, bytes)?;
        }
        Ok(())
    }

    fn fetch_direct_map(&self, id: &str, map: &PhotoMap) -> Result<Vec<u8>> {
        let url = map.url.ok_or_else(|| {
            GeoError::ParseError(format!("manifest entry {id} has no URL for {}", map.file_name))
        })?;
        let sha = map.sha256.ok_or_else(|| {
            GeoError::ParseError(format!(
                "manifest entry {id} has no SHA-256 for {}",
                map.file_name
            ))
        })?;
        self.fetch_url(url, Some(sha))
    }

    fn fetch_and_store(&self, asset: &PhotoAsset) -> Result<()> {
        let (color, normal, detail) = match asset.download {
            PhotoDownload::Archive { url, sha256 } => {
                if asset.detail.is_some() {
                    return Err(GeoError::ParseError(format!(
                        "manifest entry {} asks for a detail map but downloads an archive",
                        asset.id
                    )));
                }
                let archive = self.fetch_url(url, Some(sha256))?;
                let (color, normal) = self.extract_archive(asset, &archive)?;
                (color, normal, None)
            }
            PhotoDownload::Files => {
                let color_url = asset.color.url.ok_or_else(|| {
                    GeoError::ParseError(format!(
                        "manifest entry {} has no color URL",
                        asset.id
                    ))
                })?;
                let color_sha = asset.color.sha256.ok_or_else(|| {
                    GeoError::ParseError(format!(
                        "manifest entry {} has no color SHA-256",
                        asset.id
                    ))
                })?;
                let color = self.fetch_url(color_url, Some(color_sha))?;
                let normal = match asset.normal {
                    Some(map) => {
                        let url = map.url.ok_or_else(|| {
                            GeoError::ParseError(format!(
                                "manifest entry {} has no normal URL",
                                asset.id
                            ))
                        })?;
                        let sha = map.sha256.ok_or_else(|| {
                            GeoError::ParseError(format!(
                                "manifest entry {} has no normal SHA-256",
                                asset.id
                            ))
                        })?;
                        Some(self.fetch_url(url, Some(sha))?)
                    }
                    None => None,
                };
                let detail = match asset.detail {
                    Some(map) => {
                        let url = map.url.ok_or_else(|| {
                            GeoError::ParseError(format!(
                                "manifest entry {} has no detail URL",
                                asset.id
                            ))
                        })?;
                        let sha = map.sha256.ok_or_else(|| {
                            GeoError::ParseError(format!(
                                "manifest entry {} has no detail SHA-256",
                                asset.id
                            ))
                        })?;
                        Some(self.fetch_url(url, Some(sha))?)
                    }
                    None => None,
                };
                (color, normal, detail)
            }
        };

        let dir = self.cache.asset_dir(asset);
        fs::create_dir_all(&dir)?;
        write_file_atomic(&dir, &self.cache.color_path(asset), &color)?;
        if let (Some(bytes), Some(map)) = (&normal, &asset.normal) {
            write_file_atomic(&dir, &dir.join(map.file_name), bytes)?;
        }
        if let (Some(bytes), Some(map)) = (&detail, &asset.detail) {
            write_file_atomic(&dir, &dir.join(map.file_name), bytes)?;
        }
        Ok(())
    }

    fn extract_archive(&self, asset: &PhotoAsset, archive: &[u8]) -> Result<(Vec<u8>, Option<Vec<u8>>)> {
        let mut zip = ZipArchive::new(Cursor::new(archive)).map_err(|error| {
            GeoError::ParseError(format!("the download of {} is not a zip: {error}", asset.id))
        })?;
        let color = read_zip_member(&mut zip, asset.color.file_name, asset.id)?;
        let normal = match asset.normal {
            Some(map) => Some(read_zip_member(&mut zip, map.file_name, asset.id)?),
            None => None,
        };
        Ok((color, normal))
    }

    fn fetch_url(&self, url: &str, expected_sha256: Option<&str>) -> Result<Vec<u8>> {
        let response = self.transport.get(url)?;
        if !(200..300).contains(&response.status) {
            return Err(GeoError::HttpError {
                status: Some(response.status),
                url: url.to_string(),
                message: "the texture source did not serve the file".to_string(),
            });
        }
        if let Some(sha256) = expected_sha256 {
            verify_sha256(url, &response.body, sha256)?;
        }
        Ok(response.body)
    }
}

fn read_zip_member(
    archive: &mut ZipArchive<Cursor<&[u8]>>,
    name: &str,
    id: &str,
) -> Result<Vec<u8>> {
    let mut member = archive.by_name(name).map_err(|error| {
        GeoError::ParseError(format!("{id}: the archive has no map '{name}': {error}"))
    })?;
    let mut bytes = Vec::with_capacity(member.size() as usize);
    member.read_to_end(&mut bytes)?;
    Ok(bytes)
}

/// SHA-256 of `bytes` as lowercase hex.
pub fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut out = String::with_capacity(64);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(out, "{byte:02x}");
    }
    out
}

fn verify_sha256(url: &str, bytes: &[u8], expected: &str) -> Result<()> {
    let actual = sha256_hex(bytes);
    if actual == expected {
        Ok(())
    } else {
        Err(GeoError::ParseError(format!(
            "SHA-256 mismatch for {url}: expected {expected}, got {actual}"
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;
    use std::io::Write;
    use zip::write::SimpleFileOptions;

    fn leaked(value: String) -> &'static str {
        Box::leak(value.into_boxed_str())
    }

    fn direct_asset(url: &'static str, sha256: &'static str, body_name: &'static str) -> PhotoAsset {
        PhotoAsset {
            surface: PhotoSurface::Asphalt,
            id: "TestAsset",
            name: "Test asset",
            source: PhotoSource::PolyHaven,
            page_url: "https://example.org/test",
            license: PHOTO_TEXTURE_LICENSE,
            detail: None,
            download: PhotoDownload::Files,
            color: PhotoMap {
                file_name: body_name,
                url: Some(url),
                sha256: Some(sha256),
            },
            normal: None,
        }
    }

    fn downloader(dir: &Path) -> (PhotoTextureDownloader, Arc<MockHttpTransport>) {
        let transport = Arc::new(MockHttpTransport::new());
        let downloader = PhotoTextureDownloader::new(PhotoTextureCache::new(dir), transport.clone())
            .with_sleeper(Arc::new(crate::providers::osm::NoopSleeper));
        (downloader, transport)
    }

    #[test]
    fn the_tree_manifest_lists_one_cc0_https_resource_per_part_with_its_digest() {
        assert_eq!(TREE_TEXTURES.len(), TreeTextureKind::ALL.len());
        for kind in TreeTextureKind::ALL {
            assert_eq!(
                TREE_TEXTURES.iter().filter(|a| a.kind == kind).count(),
                1,
                "kind {} must have exactly one asset",
                kind.key()
            );
        }
        let mut ids: Vec<&str> = TREE_TEXTURES.iter().map(|a| a.id).collect();
        ids.sort_unstable();
        let unique = ids.len();
        ids.dedup();
        assert_eq!(ids.len(), unique, "two manifest entries share a resource id");

        for asset in &TREE_TEXTURES {
            assert_eq!(asset.license, "CC0-1.0", "{} must be CC0", asset.id);
            assert!(asset.page_url.starts_with("https://"), "{} page", asset.id);
            assert_eq!(
                asset.opacity.is_some(),
                asset.kind.is_leaf(),
                "{}: only a leaf photograph carries a cut-out",
                asset.id
            );
            match asset.download {
                PhotoDownload::Archive { url, sha256 } => {
                    assert!(url.starts_with("https://"), "{} archive URL", asset.id);
                    assert_eq!(sha256.len(), 64, "{} archive sha256", asset.id);
                    assert!(
                        sha256.chars().all(|c| c.is_ascii_hexdigit()),
                        "{} sha",
                        asset.id
                    );
                    assert!(asset.color.url.is_none(), "{} colour comes from the zip", asset.id);
                }
                PhotoDownload::Files => {
                    for map in [Some(asset.color), asset.opacity].into_iter().flatten() {
                        let url = map.url.expect("direct download URL");
                        let sha = map.sha256.expect("direct download sha256");
                        assert!(url.starts_with("https://"), "{} URL", asset.id);
                        assert_eq!(sha.len(), 64, "{} sha256", asset.id);
                        assert!(sha.chars().all(|c| c.is_ascii_hexdigit()), "{} sha", asset.id);
                    }
                }
            }
        }
        assert_eq!(tree_texture(TreeTextureKind::BarkDark).id, "pine_bark");
        assert_eq!(tree_texture(TreeTextureKind::BarkPale).id, "japanese_hackberry_bark");
        assert_eq!(tree_texture(TreeTextureKind::LeafOvate).id, "Leaf001");
        assert_eq!(tree_texture(TreeTextureKind::LeafCompound).id, "Leaf003");
        assert_eq!(tree_texture(TreeTextureKind::LeafSerrated).id, "Leaf002");
    }

    #[test]
    fn a_leaf_archive_lands_in_the_cache_with_its_cut_out_and_is_not_fetched_twice() {
        let dir = tempfile::tempdir().unwrap();
        let color_body = b"leaf colour".to_vec();
        let opacity_body = b"leaf cut-out".to_vec();
        let mut zip_bytes = Vec::new();
        {
            let mut writer = zip::ZipWriter::new(Cursor::new(&mut zip_bytes));
            let options = SimpleFileOptions::default();
            writer.start_file("Leaf_1K-JPG_Color.jpg", options).unwrap();
            writer.write_all(&color_body).unwrap();
            writer.start_file("Leaf_1K-JPG_Opacity.jpg", options).unwrap();
            writer.write_all(&opacity_body).unwrap();
            writer.finish().unwrap();
        }
        let asset = TreeTextureAsset {
            kind: TreeTextureKind::LeafOvate,
            id: "LeafTest",
            name: "Leaf test",
            source: PhotoSource::AmbientCg,
            page_url: "https://example.org/leaf",
            license: PHOTO_TEXTURE_LICENSE,
            download: PhotoDownload::Archive {
                url: leaked("https://example.org/leaf.zip".into()),
                sha256: leaked(sha256_hex(&zip_bytes)),
            },
            color: PhotoMap {
                file_name: "Leaf_1K-JPG_Color.jpg",
                url: None,
                sha256: None,
            },
            opacity: Some(PhotoMap {
                file_name: "Leaf_1K-JPG_Opacity.jpg",
                url: None,
                sha256: None,
            }),
        };
        let (downloader, transport) = downloader(dir.path());
        transport.push_response("https://example.org/leaf.zip", 200, zip_bytes);

        downloader.download_tree_texture(&asset).unwrap();
        assert!(downloader.cache().is_tree_cached(&asset));
        let maps = downloader.cache().tree_maps(&asset).unwrap();
        assert_eq!(maps.color, color_body);
        assert_eq!(maps.opacity, Some(opacity_body));
        assert_eq!(transport.recorded_urls().len(), 1);

        downloader.download_tree_texture(&asset).unwrap();
        assert_eq!(
            transport.recorded_urls().len(),
            1,
            "a cached leaf is not downloaded again"
        );

        std::fs::remove_file(downloader.cache().tree_opacity_path(&asset).unwrap()).unwrap();
        assert!(
            !downloader.cache().is_tree_cached(&asset),
            "the cut-out is part of the entry: a leaf without it would be a green rectangle"
        );
    }

    #[test]
    fn a_bark_is_one_direct_jpg_checked_against_its_digest() {
        let dir = tempfile::tempdir().unwrap();
        let body = b"bark jpeg bytes".to_vec();
        let asset = TreeTextureAsset {
            kind: TreeTextureKind::BarkPale,
            id: "BarkTest",
            name: "Bark test",
            source: PhotoSource::PolyHaven,
            page_url: "https://example.org/bark",
            license: PHOTO_TEXTURE_LICENSE,
            download: PhotoDownload::Files,
            color: PhotoMap {
                file_name: "bark.jpg",
                url: Some("https://example.org/bark.jpg"),
                sha256: Some(leaked(sha256_hex(&body))),
            },
            opacity: None,
        };
        let (bark_downloader, bark_transport) = downloader(dir.path());
        bark_transport.push_response("https://example.org/bark.jpg", 200, body.clone());
        bark_downloader.download_tree_texture(&asset).unwrap();
        assert_eq!(
            std::fs::read(bark_downloader.cache().tree_color_path(&asset)).unwrap(),
            body
        );
        assert_eq!(bark_downloader.cache().tree_maps(&asset).unwrap().opacity, None);

        let other_dir = tempfile::tempdir().unwrap();
        let body = b"the wrong bytes".to_vec();
        let bad = TreeTextureAsset {
            color: PhotoMap {
                file_name: "bark.jpg",
                url: Some("https://example.org/bark.jpg"),
                sha256: Some("0".repeat(64).leak()),
            },
            ..asset
        };
        let (bad_downloader, bad_transport) = downloader(other_dir.path());
        bad_transport.push_response("https://example.org/bark.jpg", 200, body);
        let error = bad_downloader.download_tree_texture(&bad).unwrap_err();
        assert!(error.to_string().contains("SHA-256 mismatch"), "{error}");
        assert!(!bad_downloader.cache().is_tree_cached(&bad));
    }

    #[test]
    fn manifest_is_one_cc0_https_entry_per_surface() {
        assert_eq!(PHOTO_TEXTURES.len(), PhotoSurface::ALL.len());
        for surface in PhotoSurface::ALL {
            assert_eq!(
                PHOTO_TEXTURES.iter().filter(|a| a.surface == surface).count(),
                1,
                "surface {} must have exactly one asset",
                surface.key()
            );
        }
        for asset in &PHOTO_TEXTURES {
            assert_eq!(asset.license, "CC0-1.0", "{} must be CC0", asset.id);
            assert!(asset.page_url.starts_with("https://"), "{} page", asset.id);
            match asset.download {
                PhotoDownload::Archive { url, sha256 } => {
                    assert!(url.starts_with("https://"), "{} archive URL", asset.id);
                    assert_eq!(sha256.len(), 64, "{} archive sha256", asset.id);
                    assert!(sha256.chars().all(|c| c.is_ascii_hexdigit()), "{} sha", asset.id);
                    assert!(asset.color.url.is_none(), "{} color comes from the zip", asset.id);
                }
                PhotoDownload::Files => {
                    let url = asset.color.url.expect("direct color URL");
                    let sha = asset.color.sha256.expect("direct color sha256");
                    assert!(url.starts_with("https://"), "{} color URL", asset.id);
                    assert_eq!(sha.len(), 64, "{} color sha256", asset.id);
                    assert!(sha.chars().all(|c| c.is_ascii_hexdigit()), "{} sha", asset.id);
                }
            }
            if let Some(normal) = asset.normal {
                match asset.download {
                    PhotoDownload::Archive { .. } => {
                        assert!(normal.url.is_none(), "{} normal is inside the zip", asset.id)
                    }
                    PhotoDownload::Files => {
                        assert!(normal.url.is_some_and(|u| u.starts_with("https://")));
                        assert!(normal.sha256.is_some_and(|s| s.len() == 64));
                    }
                }
            }
            if let Some(detail) = asset.detail {
                assert!(
                    matches!(asset.download, PhotoDownload::Files),
                    "{}: a composed detail needs direct downloads",
                    asset.id
                );
                assert!(detail.url.is_some_and(|u| u.starts_with("https://")));
                assert!(detail.sha256.is_some_and(|s| s.len() == 64));
            }
        }
        assert!(photo_asset(PhotoSurface::Roof).id == "clay_roof_tiles");
        assert!(photo_asset(PhotoSurface::Roof).has_normal());
        let rock = photo_asset(PhotoSurface::Rock);
        assert_eq!(rock.id, "cliff_side");
        assert!(rock.has_normal(), "la roca lleva su mapa de normales");
        assert_eq!(
            rock.color_url(),
            Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/cliff_side/cliff_side_diff_1k.jpg"
            )
        );
        assert_eq!(
            rock.color_sha256().map(str::len),
            Some(64),
            "la roca declara el sha256 de su descarga"
        );
        let facade = photo_asset(PhotoSurface::Facade);
        assert_eq!(facade.id, "plastered_wall");
        assert_eq!(
            facade.detail.and_then(|detail| detail.url),
            Some(
                "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/wood_shutter/wood_shutter_diff_1k.jpg"
            ),
            "the facade must compose a real wooden shutter"
        );
    }

    #[test]
    fn a_detail_map_is_downloaded_and_completes_the_cache_entry() {
        let dir = tempfile::tempdir().unwrap();
        let color_body = b"wall jpeg".to_vec();
        let detail_body = b"shutter jpeg".to_vec();
        let asset = PhotoAsset {
            surface: PhotoSurface::Facade,
            id: "TestFacade",
            name: "Test facade",
            source: PhotoSource::PolyHaven,
            page_url: "https://example.org/facade",
            license: PHOTO_TEXTURE_LICENSE,
            detail: Some(PhotoMap {
                file_name: "shutter.jpg",
                url: Some("https://example.org/shutter.jpg"),
                sha256: Some(leaked(sha256_hex(&detail_body))),
            }),
            download: PhotoDownload::Files,
            color: PhotoMap {
                file_name: "wall.jpg",
                url: Some("https://example.org/wall.jpg"),
                sha256: Some(leaked(sha256_hex(&color_body))),
            },
            normal: None,
        };
        let (downloader, transport) = downloader(dir.path());
        transport.push_response("https://example.org/wall.jpg", 200, color_body);
        transport.push_response("https://example.org/shutter.jpg", 200, detail_body.clone());

        downloader.download(&asset).unwrap();
        assert!(downloader.cache().is_cached(&asset));
        let detail_path = downloader.cache().detail_path(&asset).unwrap();
        assert_eq!(std::fs::read(&detail_path).unwrap(), detail_body);
        assert_eq!(
            downloader.cache().maps(&asset).unwrap().detail,
            Some(detail_body)
        );

        std::fs::remove_file(&detail_path).unwrap();
        assert!(!downloader.cache().is_cached(&asset), "the detail is part of the entry");
    }

    #[test]
    fn a_matching_digest_lands_in_the_cache_and_is_reused() {
        let dir = tempfile::tempdir().unwrap();
        let body = b"pretend jpeg bytes".to_vec();
        let sha = leaked(sha256_hex(&body));
        let asset = direct_asset(leaked("https://example.org/a.jpg".into()), sha, "a.jpg");
        let (downloader, transport) = downloader(dir.path());
        transport.push_response("https://example.org/a.jpg", 200, body.clone());

        downloader.download(&asset).unwrap();
        assert!(downloader.cache().is_cached(&asset));
        assert_eq!(
            std::fs::read(downloader.cache().color_path(&asset)).unwrap(),
            body
        );
        assert_eq!(transport.recorded_urls().len(), 1);

        downloader.download(&asset).unwrap();
        assert_eq!(transport.recorded_urls().len(), 1, "cached assets are not re-downloaded");
    }

    #[test]
    fn a_wrong_digest_is_an_error_and_leaves_nothing_usable() {
        let dir = tempfile::tempdir().unwrap();
        let body = b"the wrong bytes".to_vec();
        let sha = "0".repeat(64);
        let asset = direct_asset(
            leaked("https://example.org/b.jpg".into()),
            leaked(sha),
            "b.jpg",
        );
        let (downloader, transport) = downloader(dir.path());
        transport.push_response("https://example.org/b.jpg", 200, body);

        let error = downloader.download(&asset).unwrap_err();
        assert!(error.to_string().contains("SHA-256 mismatch"), "{error}");
        assert!(!downloader.cache().is_cached(&asset));
        assert!(!downloader.cache().color_path(&asset).exists());
    }

    #[test]
    fn a_down_source_is_reported_and_writes_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let body = b"never served".to_vec();
        let sha = leaked(sha256_hex(&body));
        let asset = direct_asset(
            leaked("https://example.org/down.jpg".into()),
            sha,
            "down.jpg",
        );
        let (downloader, transport) = downloader(dir.path());
        transport.push_error("https://example.org/down.jpg", "connection refused");

        let error = downloader.download(&asset).unwrap_err();
        assert!(error.to_string().contains("connection refused"), "{error}");
        assert!(!downloader.cache().is_cached(&asset));
    }

    #[test]
    fn an_archive_is_extracted_to_the_maps_the_manifest_uses() {
        let dir = tempfile::tempdir().unwrap();
        let mut zip_bytes = Vec::new();
        {
            let mut writer = zip::ZipWriter::new(Cursor::new(&mut zip_bytes));
            let options = SimpleFileOptions::default();
            writer.start_file("Pkg_1K-JPG_Color.jpg", options).unwrap();
            writer.write_all(b"color").unwrap();
            writer.start_file("Pkg_1K-JPG_NormalDX.jpg", options).unwrap();
            writer.write_all(b"normal").unwrap();
            writer.finish().unwrap();
        }
        let sha = leaked(sha256_hex(&zip_bytes));
        let asset = PhotoAsset {
            surface: PhotoSurface::Gravel,
            id: "Pkg",
            name: "Package",
            source: PhotoSource::AmbientCg,
            page_url: "https://example.org/pkg",
            license: PHOTO_TEXTURE_LICENSE,
            detail: None,
            download: PhotoDownload::Archive {
                url: leaked("https://example.org/pkg.zip".into()),
                sha256: sha,
            },
            color: PhotoMap {
                file_name: "Pkg_1K-JPG_Color.jpg",
                url: None,
                sha256: None,
            },
            normal: Some(PhotoMap {
                file_name: "Pkg_1K-JPG_NormalDX.jpg",
                url: None,
                sha256: None,
            }),
        };
        let (downloader, transport) = downloader(dir.path());
        transport.push_response("https://example.org/pkg.zip", 200, zip_bytes);

        downloader.download(&asset).unwrap();
        let maps = downloader.cache().maps(&asset).unwrap();
        assert_eq!(maps.color, b"color");
        assert_eq!(maps.normal.unwrap(), b"normal");
    }
}
