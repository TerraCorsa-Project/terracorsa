// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Step 4 of the surface core: the ground of each tile as game meshes.
//!
//! Every tile is triangulated on its own (step 2) and raised (step 3). Its triangles are then
//! grouped into meshes the rest of the pipeline already knows how to dress:
//!
//! - **the ground** (open ground, verge, footpaths, the valley under a deck) keeps the name of the
//!   old terrain tile, `1GRASS_tile_{cx}_{cz}`, with UVs from 0 to 1 across the tile, so it gets
//!   the tile's orthophoto like before;
//! - **the carriageway and shoulder**, split by the look regions of the plan (asphalt, worn
//!   asphalt, dirt, gravel, paving; the nearest way where no region covers), with physics
//!   prefixes `1ROAD_`, `1DIRT_` or `1GRAVEL_`.
//!
//! Neighbouring tiles share their border exactly: the border points come from where the plan
//! crosses the tile edge (the same on both sides) and the even splits between them, and the
//! ground grid is aligned to the world, never to the tile.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::square::Squared;
use super::heights::{
    deck_heights, fill_berm_at, vertex_heights_beside_paved_edge, HeightConfig, PavedEdgeIndex,
    SIDE_CUT_REACH_M, SIDE_CUT_SLOPE, SIDE_HOLD_M,
};
use super::mesh::{clip_plan, triangulate_with_lines_report, MeshConfig, PlanMesh};
use super::mesh_guard::MeshReport;
use super::plan::{look_borders, PlanWay, ShapeIndex, SurfaceClass, SurfacePlan};
use crate::rock::{self, RockZones};
use super::mouth_banks::lower_banks_at_mouths;
use super::rock_patches::{drop_small_patches, ragged_edge, SkinCorners};
use crate::mesh_gen::{
    segment_box_distance, terrain_uv, GeneratedScene, MeshData, Vertex,
    TERRAIN_PHOTO_SLOTS_PER_AXIS, TERRAIN_PHOTO_SPLIT_RADIUS_M,
};
use crate::paved_areas::{PavedAreaPlan, SlabLook};
use crate::types::{MeshMaterial, Point2, SurfaceKind, TerrainSampler};

/// Asphalt and the other road textures repeat every this many metres.
const ROAD_UV_REPEAT_M: f64 = 8.0;
/// The sidewalk paving slabs repeat every this many metres.
const PAVING_UV_REPEAT_M: f64 = 2.0;

/// The core ground of one tile.
#[derive(Debug, Clone)]
pub struct CoreTile {
    pub cell: (i32, i32),
    pub mesh: PlanMesh,
    pub heights: Vec<f64>,
    /// Road height at every vertex, for the deck triangles; `None` when the tile has no deck.
    pub deck_heights: Option<Vec<f64>>,
    pub meshes: Vec<MeshData>,
    /// What the triangulation of this tile had to fix or give up, for the build journal.
    pub report: MeshReport,
}

/// Which side of a tile a shared boundary lies on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BorderSide {
    West,
    East,
    North,
    South,
}

impl BorderSide {
    fn opposite(self) -> Self {
        match self {
            Self::West => Self::East,
            Self::East => Self::West,
            Self::North => Self::South,
            Self::South => Self::North,
        }
    }

    fn neighbor_offset(self) -> (i32, i32) {
        match self {
            Self::West => (-1, 0),
            Self::East => (1, 0),
            Self::North => (0, -1),
            Self::South => (0, 1),
        }
    }

    /// Index into `[x, y, z]` of the coordinate that varies along this side.
    pub fn along_axis(self) -> usize {
        match self {
            Self::West | Self::East => 2,
            Self::North | Self::South => 0,
        }
    }
}

type SeamSides = HashMap<((i32, i32), BorderSide), Vec<[f32; 3]>>;

/// Outer boundary of the surface core where corridor tiles meet the middle ring.
///
/// Keyed by each neighbouring middle-ring cell so every middle-ring tile touching the core can
/// stitch directly to the exact `[x, y, z]` vertices and heights of the core.
#[derive(Debug, Clone, Default)]
pub struct CoreSeam {
    pub cell_size_m: f64,
    sides: SeamSides,
    corners: HashMap<(i32, i32), f32>,
}

/// Builds a [`CoreSeam`] one tile at a time, so the pipeline can drop each batch of core tiles
/// as soon as it is in the scene. It needs every core cell up front to know which sides face
/// the middle ring.
#[derive(Debug, Clone)]
pub struct CoreSeamBuilder {
    cs: f64,
    core_cells: HashSet<(i32, i32)>,
    sides: SeamSides,
    corners: HashMap<(i32, i32), f32>,
}

impl CoreSeamBuilder {
    pub fn new(core_cells: impl IntoIterator<Item = (i32, i32)>, cell_size_m: f64) -> Self {
        Self {
            cs: cell_size_m.max(20.0),
            core_cells: core_cells.into_iter().collect(),
            sides: HashMap::new(),
            corners: HashMap::new(),
        }
    }

    pub fn finish(self) -> CoreSeam {
        CoreSeam {
            cell_size_m: self.cs,
            sides: self.sides,
            corners: self.corners,
        }
    }

    /// Takes the outer border vertices of one core tile.
    pub fn add_tile(&mut self, tile: &CoreTile) {
        let cs = self.cs;
        let core_cells = &self.core_cells;
        let sides = &mut self.sides;
        let corners = &mut self.corners;
        {
            let (cx, cz) = tile.cell;
            let x0 = f64::from(cx) * cs;
            let z0 = f64::from(cz) * cs;
            let x1 = f64::from(cx + 1) * cs;
            let z1 = f64::from(cz + 1) * cs;

            let mut west: Vec<[f32; 3]> = Vec::new();
            let mut east: Vec<[f32; 3]> = Vec::new();
            let mut north: Vec<[f32; 3]> = Vec::new();
            let mut south: Vec<[f32; 3]> = Vec::new();

            for mesh in &tile.meshes {
                if mesh.name.contains("_deck_") || mesh.name.starts_with("1WALL_") {
                    continue;
                }
                for v in &mesh.vertices {
                    let x = f64::from(v.pos[0]);
                    let z = f64::from(v.pos[2]);
                    if (x - x0).abs() < 1e-3 {
                        west.push([x0 as f32, v.pos[1], v.pos[2]]);
                    }
                    if (x - x1).abs() < 1e-3 {
                        east.push([x1 as f32, v.pos[1], v.pos[2]]);
                    }
                    if (z - z0).abs() < 1e-3 {
                        north.push([v.pos[0], v.pos[1], z0 as f32]);
                    }
                    if (z - z1).abs() < 1e-3 {
                        south.push([v.pos[0], v.pos[1], z1 as f32]);
                    }
                    for (dx, dz, cx_pos, cz_pos) in [
                        (0, 0, x0, z0),
                        (1, 0, x1, z0),
                        (0, 1, x0, z1),
                        (1, 1, x1, z1),
                    ] {
                        if (x - cx_pos).abs() < 1e-3 && (z - cz_pos).abs() < 1e-3 {
                            corners.entry((cx + dx, cz + dz)).or_insert(v.pos[1]);
                        }
                    }
                }
            }

            let dedup_side = |mut pts: Vec<[f32; 3]>, side: BorderSide| -> Vec<[f32; 3]> {
                let axis = side.along_axis();
                pts.sort_by(|a, b| a[axis].total_cmp(&b[axis]));
                let mut out: Vec<[f32; 3]> = Vec::with_capacity(pts.len());
                for p in pts {
                    if let Some(last) = out.last() {
                        if (p[axis] - last[axis]).abs() < 1e-4 {
                            continue;
                        }
                    }
                    out.push(p);
                }
                // Snap exact corner coordinates onto the tile corners so adjacent edges agree bit-for-bit.
                if let Some(first) = out.first_mut() {
                    first[axis] = match side {
                        BorderSide::West | BorderSide::East => z0 as f32,
                        BorderSide::North | BorderSide::South => x0 as f32,
                    };
                }
                if let Some(last) = out.last_mut() {
                    last[axis] = match side {
                        BorderSide::West | BorderSide::East => z1 as f32,
                        BorderSide::North | BorderSide::South => x1 as f32,
                    };
                }
                out
            };

            for (side, pts) in [
                (BorderSide::West, west),
                (BorderSide::East, east),
                (BorderSide::North, north),
                (BorderSide::South, south),
            ] {
                let (nx, nz) = side.neighbor_offset();
                let nb = (cx + nx, cz + nz);
                if core_cells.contains(&nb) {
                    continue;
                }
                let cleaned = dedup_side(pts, side);
                if cleaned.len() >= 2 {
                    sides.insert((nb, side.opposite()), cleaned);
                }
            }
        }
    }
}

impl CoreSeam {
    /// Extracts the shared outer boundary from the generated core tiles.
    pub fn from_tiles(tiles: &[CoreTile], cell_size_m: f64) -> Self {
        let mut builder = CoreSeamBuilder::new(tiles.iter().map(|t| t.cell), cell_size_m);
        for tile in tiles {
            builder.add_tile(tile);
        }
        builder.finish()
    }

    /// Whether a middle-ring cell touches any core tile side or corner.
    pub fn touches_mid_cell(&self, cell: (i32, i32)) -> bool {
        [
            BorderSide::West,
            BorderSide::East,
            BorderSide::North,
            BorderSide::South,
        ]
        .into_iter()
        .any(|s| self.sides.contains_key(&(cell, s)))
            || [(0, 0), (1, 0), (0, 1), (1, 1)]
                .into_iter()
                .any(|(dx, dz)| self.corners.contains_key(&(cell.0 + dx, cell.1 + dz)))
    }

    /// Core vertices along `side` of middle-ring `cell`, sorted ascending along that edge.
    pub fn side_for_mid(&self, cell: (i32, i32), side: BorderSide) -> Option<&[[f32; 3]]> {
        self.sides.get(&(cell, side)).map(Vec::as_slice)
    }

    /// Height of a core corner `(ix, iz)` at `(ix * cell_size_m, iz * cell_size_m)`.
    pub fn corner_height(&self, corner: (i32, i32)) -> Option<f32> {
        self.corners.get(&corner).copied()
    }

    /// Piecewise-linear height along `side` of `cell` at coordinate `along`.
    pub fn height_on_border(&self, cell: (i32, i32), side: BorderSide, along: f64) -> Option<f32> {
        let pts = self.side_for_mid(cell, side)?;
        let axis = side.along_axis();
        if pts.is_empty() {
            return None;
        }
        let a = along as f32;
        if a <= pts[0][axis] {
            return Some(pts[0][1]);
        }
        let last = pts.len() - 1;
        if a >= pts[last][axis] {
            return Some(pts[last][1]);
        }
        let pos = pts.partition_point(|p| p[axis] < a);
        let i = pos.saturating_sub(1).min(last - 1);
        let a0 = f64::from(pts[i][axis]);
        let a1 = f64::from(pts[i + 1][axis]);
        let span = a1 - a0;
        if span.abs() < 1e-9 {
            return Some(pts[i][1]);
        }
        let t = ((along - a0) / span).clamp(0.0, 1.0);
        Some((f64::from(pts[i][1]) + (f64::from(pts[i + 1][1]) - f64::from(pts[i][1])) * t) as f32)
    }

    /// Core vertices strictly between `a_along` and `b_along`, ordered from `a_along` to `b_along`.
    pub fn points_between(
        &self,
        cell: (i32, i32),
        side: BorderSide,
        a_along: f64,
        b_along: f64,
    ) -> Vec<[f32; 3]> {
        let Some(pts) = self.side_for_mid(cell, side) else {
            return Vec::new();
        };
        let axis = side.along_axis();
        let lo = a_along.min(b_along) + 1e-4;
        let hi = a_along.max(b_along) - 1e-4;
        if lo >= hi {
            return Vec::new();
        }
        let mut out: Vec<[f32; 3]> = pts
            .iter()
            .copied()
            .filter(|p| {
                let c = f64::from(p[axis]);
                c > lo && c < hi
            })
            .collect();
        if a_along > b_along {
            out.reverse();
        }
        out
    }
}

/// Triangulates, raises and dresses the tile `cell` (of `cell_size_m` metres).
pub fn core_tile(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
) -> CoreTile {
    core_tile_with_lines(plan, ways, &[], ground, cell, cell_size_m, mesh_config, height_config)
}

/// [`core_tile`] with extra lines the mesh must follow (the banks of a river, so the channel
/// the ground sampler carves shows up).
#[allow(clippy::too_many_arguments)]
pub fn core_tile_with_lines(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    extra_lines: &[Vec<[f64; 2]>],
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
) -> CoreTile {
    core_tile_with_lines_and_beds(
        plan,
        ways,
        extra_lines,
        ground,
        cell,
        cell_size_m,
        mesh_config,
        height_config,
        &|_, _| false,
    )
}

/// Everything the core asks of the ways and the ground that does not depend on the tile it is
/// meshing: the centrelines and the rows of ground beside the streets, which are edges of every
/// tile, and the material lookup of the asphalt under a point.
///
/// Building it once per stage instead of once per tile is what the tile loop used to spend most
/// of its time on: the rows beside the streets read the ground four times per point of every
/// way of the whole stage, and a stage has twenty tiles.
pub struct CoreTilePrep<'a> {
    /// The lines of the callers and the way centrelines, in that order: edges of every tile,
    /// which the triangulation cuts to the one it is building.
    lines: Vec<Vec<[f64; 2]>>,
    /// The rows of ground beside the streets. They come after the borders of the looks in the
    /// list of lines of a tile, the order the mesh has always been built with.
    strips: Vec<Vec<[f64; 2]>>,
    nearest: NearestWay<'a>,
}

impl<'a> CoreTilePrep<'a> {
    pub fn new(
        ways: &'a [PlanWay],
        extra_lines: &[Vec<[f64; 2]>],
        ground: &dyn TerrainSampler,
        height_config: &HeightConfig,
    ) -> Self {
        let mut lines: Vec<Vec<[f64; 2]>> = ways
            .iter()
            .filter(|w| !w.footpath)
            .map(|w| w.points.clone())
            .collect();
        lines.extend(extra_lines.iter().cloned());
        Self {
            lines,
            strips: strip_lines(ways, ground, height_config),
            nearest: NearestWay::new(ways),
        }
    }
}

/// [`core_tile_with_paving_and_beds`], with the work that does not depend on the tile already
/// done by [`CoreTilePrep`].
#[allow(clippy::too_many_arguments)]
pub fn core_tile_prepared(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    prep: &CoreTilePrep,
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
    in_gravel_bed: &dyn Fn(f64, f64) -> bool,
    paving: Option<&PavedAreaPlan>,
    rock_zones: &RockZones,
) -> CoreTile {
    core_tile_raised(
        plan,
        ways,
        prep,
        ground,
        cell,
        cell_size_m,
        mesh_config,
        height_config,
        in_gravel_bed,
        paving,
        rock_zones,
    )
}

/// [`core_tile_with_lines_and_beds`], knowing where the car parks and squares are so the ground
/// leaves a hole over each of them and meets their borders at their own height.
///
/// Without a rock mask: [`core_tile_with_paving_and_rock`] is this with the outcrops of the map.
#[allow(clippy::too_many_arguments)]
pub fn core_tile_with_paving_and_beds(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    extra_lines: &[Vec<[f64; 2]>],
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
    in_gravel_bed: &dyn Fn(f64, f64) -> bool,
    paving: Option<&PavedAreaPlan>,
) -> CoreTile {
    core_tile_raised(
        plan,
        ways,
        &CoreTilePrep::new(ways, extra_lines, ground, height_config),
        ground,
        cell,
        cell_size_m,
        mesh_config,
        height_config,
        in_gravel_bed,
        paving,
        &RockZones::default(),
    )
}

/// [`core_tile_with_lines_and_beds`], knowing where the dry channels have their gravel bed.
///
/// `in_gravel_bed` answers whether a point of the ground lies in the bed of a dry channel: those
/// triangles leave the grass tile as a `1GRAVEL_` mesh, so the U comes out with gravel on the
/// bottom instead of a painted strip.
#[allow(clippy::too_many_arguments)]
pub fn core_tile_with_lines_and_beds(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    extra_lines: &[Vec<[f64; 2]>],
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
    in_gravel_bed: &dyn Fn(f64, f64) -> bool,
) -> CoreTile {
    core_tile_raised(
        plan,
        ways,
        &CoreTilePrep::new(ways, extra_lines, ground, height_config),
        ground,
        cell,
        cell_size_m,
        mesh_config,
        height_config,
        in_gravel_bed,
        None,
        &RockZones::default(),
    )
}

/// [`core_tile_with_paving_and_beds`], knowing where the map says the ground is bare stone.
///
/// `rock_zones` are the outcrops of the map (`natural=bare_rock`, `natural=cliff`,
/// `natural=scree`, `landuse=quarry`): a face of a metre that no talud of earth would hold is
/// rock there and earth anywhere else.
#[allow(clippy::too_many_arguments)]
pub fn core_tile_with_paving_and_rock(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    extra_lines: &[Vec<[f64; 2]>],
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
    in_gravel_bed: &dyn Fn(f64, f64) -> bool,
    paving: Option<&PavedAreaPlan>,
    rock_zones: &RockZones,
) -> CoreTile {
    core_tile_raised(
        plan,
        ways,
        &CoreTilePrep::new(ways, extra_lines, ground, height_config),
        ground,
        cell,
        cell_size_m,
        mesh_config,
        height_config,
        in_gravel_bed,
        paving,
        rock_zones,
    )
}

/// The rows of vertices the ground beside a street is given where the road does not sit on the
/// land: the edge of the paving, the end of the level verge of a fill and the end of the band the
/// ground is held flat over, plus the crest of a cut.
///
/// The ground beside a street is held at the height of that edge and climbs from it at the cut
/// slope, or falls from it at the fill slope (see `heights::vertex_heights_over_paving`), which
/// only works if the mesh has vertices to hold: with the nearest ground point eight metres out,
/// one triangle runs from the pavement to the raw hillside and the ground rises over the kerb
/// along it, or drops from the shoulder as a single wall of grass. A street on ground that already
/// lies at its edge needs none of this, so no row is drawn there and a flat street or a junction
/// keeps the mesh it always had.
///
/// The rows are an offset outline of the way, mitered at its own corners the way the verge of the
/// plan is. They are cut to the tile by the triangulation, and both the test that decides where a
/// row is drawn and the test that keeps it off other streets' asphalt read only the ways and the
/// terrain, never the tile, so two neighbouring tiles keep exactly the same rows and share their
/// border vertices.
fn strip_lines(
    ways: &[PlanWay],
    ground: &dyn TerrainSampler,
    config: &HeightConfig,
) -> Vec<Vec<[f64; 2]>> {
    // The end of the band the ground is held flat over: the hold of `heights::SIDE_HOLD_M`.
    const HOLD_M: f64 = SIDE_HOLD_M;
    // How far out the terrain is read to decide whether the hillside climbs over the edge: the
    // reach of the row that would hold it.
    const SEE_M: f64 = 3.0;
    // Over the edge by this much, the hillside is already over the pavement: metres.
    const CLIMB_M: f64 = 0.05;
    // Widest cut the row of the crest is drawn out at: metres. The cut is held back as far as
    // `heights::SIDE_CUT_REACH_M`, and the row goes with it: drawn only out to a shorter reach it
    // stopped in the middle of a deep face, and the triangles above it were left spanning from
    // the cut to the raw hillside.
    const CREST_MAX_M: f64 = SIDE_CUT_REACH_M;
    // A crest row closer than this to the row over the verge is the same row: metres.
    const CREST_MIN_STEP_M: f64 = 0.5;
    let paved = PavedBands::new(ways);
    // The offset outline of one side of a way, `width` metres out, mitered at its corners.
    let outline = |way: &PlanWay, sign: f64, width: &dyn Fn(usize) -> f64| -> Vec<[f64; 2]> {
        let n = way.points.len();
        let normals: Vec<[f64; 2]> = (0..n)
            .map(|i| {
                let (a, b) = (
                    way.points[i.saturating_sub(1)],
                    way.points[(i + 1).min(n - 1)],
                );
                let (tx, tz) = (b[0] - a[0], b[1] - a[1]);
                let len = (tx * tx + tz * tz).sqrt().max(1e-9);
                // perp() of the direction of travel points to the right.
                [-tz / len * sign, tx / len * sign]
            })
            .collect();
        (0..n)
            .map(|i| {
                let (prev, next) = (normals[i.saturating_sub(1)], normals[(i + 1).min(n - 1)]);
                let sum = [prev[0] + next[0], prev[1] + next[1]];
                let len = (sum[0] * sum[0] + sum[1] * sum[1]).sqrt();
                // The miter normal, stretched so the rows meet exactly on the corner.
                let (nx, nz) = if len < 1e-9 {
                    (normals[i][0], normals[i][1])
                } else {
                    (sum[0] / len, sum[1] / len)
                };
                let miter = (nx * normals[i][0] + nz * normals[i][1]).max(0.35);
                let w = width(i) / miter;
                [way.points[i][0] + nx * w, way.points[i][1] + nz * w]
            })
            .collect()
    };
    // The height the street's paving carries at point `i` of the way, at the middle of it when
    // the profile is not known: what the ground beside it must not climb over.
    let street_height = |way: &PlanWay, i: usize| -> Option<f64> {
        if way.heights.len() == way.points.len() {
            Some(way.heights[i])
        } else {
            way.heights.first().copied()
        }
    };
    // The ground `out` metres out from the paved edge at point `i`, on the side of `sign`.
    let ground_at = |way: &PlanWay, sign: f64, i: usize, out: f64| -> f64 {
        let n = way.points.len();
        let (a, b) = (
            way.points[i.saturating_sub(1)],
            way.points[(i + 1).min(n - 1)],
        );
        let (tx, tz) = (b[0] - a[0], b[1] - a[1]);
        let len = (tx * tx + tz * tz).sqrt().max(1e-9);
        let o = sign * out;
        ground.sample_height(
            way.points[i][0] - tz / len * o,
            way.points[i][1] + tx / len * o,
        )
    };
    let mut lines = Vec::new();
    for (own, way) in ways.iter().enumerate() {
        let n = way.points.len();
        if n < 2 || way.footpath || way.bridge {
            continue;
        }
        for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
            let edge_offset = way.paved_half(side) + way.sidewalk_m[side];
            let edge = outline(way, sign, &|_| edge_offset);
            // Where the terrain already stands over the edge before the row that holds it, and
            // where the cut that takes it back meets the hill again: the crest.
            let (climbing, crest): (Vec<bool>, Vec<f64>) = (0..n)
                .map(|i| {
                    let Some(y) = street_height(way, i) else {
                        return (false, 0.0);
                    };
                    let at = |out: f64| ground_at(way, sign, i, out);
                    // Read past the end of the flat band, not from the centreline: what matters
                    // is the ground beyond the pavement's edge.
                    let climbs = (0..=3).any(|k| {
                        let out = edge_offset + HOLD_M + k as f64 * SEE_M / 3.0;
                        at(out) > y + CLIMB_M
                    });
                    if !climbs {
                        return (false, 0.0);
                    }
                    // The ground is taken back at the cut slope until it meets the hill: one row
                    // out at the crest keeps the face between them the cut the heights give it,
                    // instead of one triangle spanning from the pavement to the raw hillside.
                    //
                    // The cut stops where the ground beside the street is held: behind a pavement
                    // the hill belongs to the houses that hold it, so the row is the end of the
                    // verge the street meshes; in the open the cut runs on to the hill, as far as
                    // the heights take it back.
                    let held_to = if way.sidewalk_m[side] > 0.0 {
                        way.verge_at(i).max(HOLD_M) + HOLD_M
                    } else {
                        SIDE_CUT_REACH_M
                    };
                    let mut crest = held_to.min(CREST_MAX_M);
                    let mut out = HOLD_M + 1.0;
                    while out < held_to {
                        if at(edge_offset + out) <= y + SIDE_CUT_SLOPE * (out - HOLD_M) {
                            crest = out;
                            break;
                        }
                        out += 1.0;
                    }
                    (true, crest)
                })
                .unzip();
            // Where the ground lies under the edge of the paving by more than a rounding, the road
            // is on an embankment: the verge is level for `fill_berm_m` and the face of the fill
            // falls from there to the ground. The row of its end is what holds that face in the
            // mesh; without it the verge is one triangle from the shoulder to the ground, and the
            // road stands on a wall of grass with nothing level beside it.
            let under: Vec<bool> = (0..n)
                .map(|i| {
                    let Some(y) = street_height(way, i) else {
                        return false;
                    };
                    ground_at(way, sign, i, edge_offset + SIDE_HOLD_M) < y - CLIMB_M
                })
                .collect();
            // The edge row is the paving's own border and always belongs; the rows over the verge
            // only where the road leaves the ground is the reason they are there.
            if !climbing.iter().any(|c| *c) && !under.iter().any(|u| *u) {
                continue;
            }
            let mut rows: Vec<(Vec<[f64; 2]>, Vec<bool>)> =
                vec![(edge.clone(), vec![true; n])];
            if climbing.iter().any(|c| *c) {
                let mut cut_rows = vec![outline(way, sign, &|_| edge_offset + HOLD_M)];
                if way.verge_at(0) > HOLD_M {
                    cut_rows.push(outline(way, sign, &|i| edge_offset + way.verge_at(i)));
                }
                let widest_crest = crest.iter().copied().fold(0.0_f64, f64::max);
                if widest_crest > way.verge_at(0).max(HOLD_M) + CREST_MIN_STEP_M {
                    cut_rows.push(outline(way, sign, &|i| {
                        edge_offset + crest[i].max(HOLD_M + CREST_MIN_STEP_M)
                    }));
                }
                for row in cut_rows {
                    rows.push((row, climbing.clone()));
                }
            }
            if under.iter().any(|u| *u) {
                let row = outline(way, sign, &|i| {
                    edge_offset + fill_berm_at(way.verge_at(i), config)
                });
                rows.push((row, under.clone()));
            }
            for (row, here) in rows {
                let mut open: Option<[f64; 2]> = None;
                for (i, pair) in row.windows(2).enumerate() {
                    let middle = [
                        (pair[0][0] + pair[1][0]) * 0.5,
                        (pair[0][1] + pair[1][1]) * 0.5,
                    ];
                    // A row stops where another street's pavement takes over, and over the verge
                    // only continues where the road leaves the ground there.
                    let drop =
                        paved.covers(middle, own, -JUNCTION_CLEAR_M) || !(here[i] || here[i + 1]);
                    if drop {
                        if let Some(from) = open.take() {
                            lines.push(vec![from, pair[0]]);
                        }
                    } else if open.is_none() {
                        open = Some(pair[0]);
                    }
                }
                if let Some(from) = open {
                    if let Some(last) = row.last() {
                        lines.push(vec![from, *last]);
                    }
                }
            }
        }
    }
    lines
}


/// How far inside another way's pavement a row is still dropped, in metres.
///
/// Where two streets cross, the paved band of a way runs on through the junction: a row kept
/// clear of its asphalt alone would still hold the ground one side of the crossing where the
/// asphalt of the junction is a few centimetres away, and the carriageway would tilt into the
/// junction towards it. A row gives up the junction's whole mouth instead.
///
/// What that leaves is the mouth of the crossing unmeshed: the ground there is held by the
/// heights of the tile, not by a row. A row kept through it is a row of ground vertices standing
/// inside the paving of the junction, where they take the ceiling of the way and not the surface
/// the junction is paved with: a crossing road that keeps its own plane at the node ran at 9,7 %
/// with them, against a limit of 8.
const JUNCTION_CLEAR_M: f64 = 4.0;

/// The paved band of every way, in a grid, to tell whether a point is on a street's pavement.
struct PavedBands<'a> {
    ways: &'a [PlanWay],
    cell: f64,
    cells: HashMap<(i64, i64), Vec<(usize, usize)>>,
}

impl<'a> PavedBands<'a> {
    fn new(ways: &'a [PlanWay]) -> Self {
        const CELL_M: f64 = 8.0;
        let mut cells: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
        for (w, way) in ways.iter().enumerate() {
            if way.footpath {
                continue;
            }
            let half = way.paved_half(0).max(way.paved_half(1))
                + way.sidewalk_m[0].max(way.sidewalk_m[1]);
            for (s, pair) in way.points.windows(2).enumerate() {
                let x0 = pair[0][0].min(pair[1][0]) - half;
                let x1 = pair[0][0].max(pair[1][0]) + half;
                let z0 = pair[0][1].min(pair[1][1]) - half;
                let z1 = pair[0][1].max(pair[1][1]) + half;
                for cx in (x0 / CELL_M).floor() as i64..=(x1 / CELL_M).floor() as i64 {
                    for cz in (z0 / CELL_M).floor() as i64..=(z1 / CELL_M).floor() as i64 {
                        cells.entry((cx, cz)).or_default().push((w, s));
                    }
                }
            }
        }
        Self {
            ways,
            cell: CELL_M,
            cells,
        }
    }

    /// Whether `p` lies on another way's paved band, shrunk by `clear_m` so a point that only
    /// grazes the edge of the asphalt does not count.
    fn covers(&self, p: [f64; 2], own: usize, clear_m: f64) -> bool {
        let key = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let Some(list) = self.cells.get(&key) else {
            return false;
        };
        list.iter().any(|&(w, s)| {
            // The way's own band is where its rows belong, so only other ways can exclude them.
            if w == own {
                return false;
            }
            let way = &self.ways[w];
            let (a, b) = (way.points[s], way.points[s + 1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 < 1e-12 {
                0.0
            } else {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            };
            let (qx, qz) = (a[0] + dx * t, a[1] + dz * t);
            let distance = ((p[0] - qx).squared() + (p[1] - qz).squared()).sqrt();
            // The side of the way the point falls on decides the band it must clear.
            let side = if dx * (p[1] - a[1]) - dz * (p[0] - a[0]) > 0.0 { 1 } else { 0 };
            let half = way.paved_half(side) + way.sidewalk_m[side] - clear_m;
            distance < half
        })
    }
}
#[allow(clippy::too_many_arguments)]
fn core_tile_raised(
    plan: &SurfacePlan,
    ways: &[PlanWay],
    prep: &CoreTilePrep,
    ground: &dyn TerrainSampler,
    cell: (i32, i32),
    cell_size_m: f64,
    mesh_config: &MeshConfig,
    height_config: &HeightConfig,
    in_gravel_bed: &dyn Fn(f64, f64) -> bool,
    paving: Option<&PavedAreaPlan>,
    rock_zones: &RockZones,
) -> CoreTile {

    let x0 = f64::from(cell.0) * cell_size_m;
    let z0 = f64::from(cell.1) * cell_size_m;
    let bounds = [x0, z0, x0 + cell_size_m, z0 + cell_size_m];
    // The centrelines of the roads are edges of the mesh: the crown of the carriageway is a
    // ridge along them, and triangles spanning from one edge to the other would flatten it
    // into a few centimetres of washboard.
    // The plan around this tile (a metre past it, so its edges fall outside the tile), for the
    // looks of the road and the borders between them.
    let local = clip_plan(plan, [bounds[0] - 1.0, bounds[1] - 1.0, bounds[2] + 1.0, bounds[3] + 1.0]);
    // The centrelines of the roads, the caller's lines and the rows beside the streets: the same
    // for every tile, so they are built once per stage and only cut to this one here.
    let mut centrelines: Vec<Vec<[f64; 2]>> = prep.lines.clone();
    centrelines.extend(look_borders(&local));
    centrelines.extend(plan.seams.iter().cloned());
    centrelines.extend(prep.strips.iter().cloned());
    // The terrain the heights will take is what tells a graded band that refines the shape of the
    // road beside it from one that only refines ground the coarse grid already draws.
    let (mesh, report) =
        triangulate_with_lines_report(plan, &centrelines, bounds, mesh_config, Some(ground));
    // The ground leaves the edge of the paving the plan draws: at a junction that edge is wider
    // than the band of the ways, and the hold of the first metre of the bank is measured from it.
    let paved_edges = PavedEdgeIndex::new(&local);
    let mut heights = vertex_heights_beside_paved_edge(
        &mesh,
        ways,
        ground,
        height_config,
        paving,
        &paved_edges,
    );
    lower_banks_at_mouths(&mesh, ways, &mut heights);
    // Smooth normals over the whole tile.
    let positions: Vec<[f32; 3]> = mesh
        .vertices
        .iter()
        .zip(&heights)
        .map(|(p, h)| [p[0] as f32, *h as f32, p[1] as f32])
        .collect();
    let mut normals = vec![[0.0f32; 3]; positions.len()];
    for tri in &mesh.triangles {
        let n = up_normal(tri.map(|i| positions[i as usize]));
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
    // Which mesh each triangle goes to. A deck triangle is drawn twice: as the ground under the
    // bridge and as the road surface on top.
    let nearest = &prep.nearest;
    let look_at = |p: [f64; 2]| local.look_at(p).unwrap_or_else(|| nearest.material_at(p));
    let mut groups: BTreeMap<Group, Vec<usize>> = BTreeMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let [a, b, c] = tri.map(|i| mesh.vertices[i as usize]);
        let centre = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0];
        match mesh.classes[t] {
            // A car park or a square, with the paving of its slab. Drawn here and not by the
            // paved-area pass, it shares its border with whatever is beside it.
            Some(SurfaceClass::Paving) => {
                let p = tri.map(|i| positions[i as usize]);
                let low = p.iter().map(|q| q[1]).fold(f32::INFINITY, f32::min);
                let high = p.iter().map(|q| q[1]).fold(f32::NEG_INFINITY, f32::max);
                if is_step(p) && high - low > PAVING_STEP_M {
                    groups.entry(Group::Step).or_default().push(t);
                } else if let Some(look) =
                    paving.and_then(|s| s.look_near(centre[0], centre[1], PAVING_PAD_M))
                {
                    groups.entry(Group::Paving(look)).or_default().push(t);
                }
            }
            Some(SurfaceClass::Carriageway) if is_step(tri.map(|i| positions[i as usize])) => {
                groups.entry(Group::Step).or_default().push(t);
            }
            Some(SurfaceClass::Carriageway) => {
                let rank = material_rank(look_at(centre));
                groups.entry(Group::Road(rank)).or_default().push(t);
            }
            // A step inside the shoulder is a wall and not pavement: the same rule the lanes
            // follow, or a car could climb a vertical face that reads as a strip of tarmac.
            Some(SurfaceClass::Shoulder) if is_step(tri.map(|i| positions[i as usize])) => {
                groups.entry(Group::Step).or_default().push(t);
            }
            Some(SurfaceClass::Shoulder) => {
                groups.entry(Group::Shoulder).or_default().push(t);
            }
            Some(SurfaceClass::Deck) => {
                groups.entry(Group::Ground).or_default().push(t);
                let rank = material_rank(look_at(centre));
                groups.entry(Group::Deck(rank)).or_default().push(t);
            }
            Some(SurfaceClass::Sidewalk) => groups.entry(Group::Sidewalk).or_default().push(t),
            _ if in_gravel_bed(centre[0], centre[1]) => {
                groups.entry(Group::Bed).or_default().push(t);
            }
            // The uphill face of a cutting is stone where the real road cuts it: it leaves the
            // grass tile and is drawn with the rock material, while the physics stays the same
            // ground it always was (the name keeps the `1GRASS_` prefix of the tile).
            _ if ground_is_rock_face(*tri, &positions, ground, rock_zones, &nearest) => {
                groups.entry(Group::Rock).or_default().push(t);
            }
            _ => groups.entry(Group::Ground).or_default().push(t),
        }
    }
    if let Some(steps) = groups.remove(&Group::Step) {
        let (walls, crumbs) = split_short_steps(&mesh.triangles, &positions, steps);
        if !walls.is_empty() {
            groups.insert(Group::Step, walls);
        }
        if !crumbs.is_empty() {
            let ground = groups.entry(Group::Ground).or_default();
            ground.extend(crumbs);
            ground.sort_unstable();
        }
    }
    if let Some(rock) = groups.remove(&Group::Rock) {
        let (rock, mut crumbs) = drop_small_patches(&mesh.triangles, &positions, rock);
        // The stone does not stop along a ruled line: its outline is eaten into by the bank.
        let (rock, eaten) = ragged_edge(&mesh, &positions, rock);
        let (rock, slivers) = drop_small_patches(&mesh.triangles, &positions, rock);
        crumbs.extend(eaten);
        crumbs.extend(slivers);
        if !rock.is_empty() {
            groups.insert(Group::Rock, rock);
        }
        if !crumbs.is_empty() {
            let ground = groups.entry(Group::Ground).or_default();
            ground.extend(crumbs);
            ground.sort_unstable();
        }
    }
    // The deck surface at road height, where there is one.
    let deck_raised: Option<Vec<f64>> = groups
        .keys()
        .any(|g| matches!(g, Group::Deck(_)))
        .then(|| deck_heights(&mesh, ways, ground, height_config));
    let deck_positions: Option<Vec<[f32; 3]>> = deck_raised.as_ref().map(|hs| {
        hs.iter()
            .zip(&mesh.vertices)
            .map(|(h, p)| [p[0] as f32, *h as f32, p[1] as f32])
            .collect()
    });
    let paved_normals = super::road_normals::road_normals(
        &mesh.triangles,
        &mesh.classes,
        &positions,
        deck_positions.as_deref(),
        &normals,
        is_step,
        up_normal,
    );

    let (cx, cz) = cell;
    let kerbs = super::kerbs::kerbs(&mesh, &positions, ways, cell);
    // The face triangles are kept aside before the groups are consumed: the skin of the whole
    // tile is built from them once the rock mesh is in place.
    let rock_tris: Vec<usize> = groups.get(&Group::Rock).cloned().unwrap_or_default();
    let mut meshes = Vec::new();
    for (group, tris) in groups {
        let mut out = match group {
            Group::Ground => MeshData::new(
                format!("1GRASS_tile_{cx}_{cz}"),
                "grass",
                SurfaceKind::Grass,
                MeshMaterial::Grass,
                true,
            ),
            Group::Bed => MeshData::new(
                format!("1GRAVEL_tile_{cx}_{cz}"),
                "gravel",
                SurfaceKind::Gravel,
                MeshMaterial::Gravel,
                true,
            ),
            Group::Sidewalk => MeshData::new(
                format!("1PAVEMENT_core_sidewalk_{cx}_{cz}"),
                "paving",
                SurfaceKind::Pavement,
                MeshMaterial::Pavement,
                true,
            ),
            Group::Paving(look) => look.empty_mesh(&format!("core_lot_{}_{cx}_{cz}", look.tag())),
            // The shoulder is a band of the plan, not a look, and it is asphalt: it is the paved
            // arcén of the road, the strip the car may still drive on, so it takes the `ROAD`
            // surface of the carriageway and a tone of its own so the two still read apart. With
            // the `ROAD` key in its name it is also part of what two tracks of the same road
            // compare as the width of the asphalt, which is exactly what it is.
            Group::Shoulder => MeshData::new(
                format!("1ROAD_core_shoulder_{cx}_{cz}"),
                "asphalt_shoulder",
                SurfaceKind::Road,
                MeshMaterial::AsphaltWorn,
                true,
            ),
            Group::Step => MeshData::new(
                format!("1WALL_core_step_{cx}_{cz}"),
                "stone",
                SurfaceKind::Wall,
                MeshMaterial::Stone,
                true,
            ),
            // The face of the cutting. It keeps the `1GRASS_` name of the ground it came from, so
            // the physics of that slope is exactly the one it had, and takes the rock material.
            Group::Rock => MeshData::new(
                format!("1GRASS_core_rock_{cx}_{cz}"),
                "rock",
                SurfaceKind::Grass,
                MeshMaterial::Rock,
                true,
            ),
            Group::Road(rank) | Group::Deck(rank) => {
                let material = RANKED[rank];
                let (prefix, tag, kind) = road_look(material);
                let part = if matches!(group, Group::Deck(_)) { "deck_" } else { "" };
                MeshData::new(
                    format!("{prefix}_core_{part}{tag}_{cx}_{cz}"),
                    tag,
                    kind,
                    material,
                    true,
                )
            }
        };
        // Keyed by vertex and by whether it is drawn as the ground under a deck.
        let mut remap: Vec<u32> = vec![u32::MAX; mesh.vertices.len() * 4];
        for &t in &tris {
            let tri = mesh.triangles[t];
            // The ground under a deck lies on the terrain at every vertex, its abutment corners
            // included: those carry the road height for the road beside them, and a triangle
            // from one abutment to the other would stretch a sheet at road height across the
            // whole valley. The step at the abutment is the abutment wall's.
            let on_deck = matches!(group, Group::Deck(_));
            let under_deck = !on_deck && mesh.classes[t] == Some(SurfaceClass::Deck);
            let position = |v: u32| -> [f32; 3] {
                if let (true, Some(deck)) = (on_deck, &deck_positions) {
                    deck[v as usize]
                } else if under_deck {
                    let p = mesh.vertices[v as usize];
                    let y = under_deck_height(ground, p, deck_raised.as_ref().map(|d| d[v as usize]));
                    [p[0] as f32, y as f32, p[1] as f32]
                } else if matches!(group, Group::Sidewalk) {
                    let p = positions[v as usize];
                    [p[0], p[1] + kerbs.lift[v as usize], p[2]]
                } else {
                    positions[v as usize]
                }
            };
            // The game culls back faces: wind every triangle so it faces up.
            let order = if up_facing(tri.map(position)) {
                [tri[0], tri[1], tri[2]]
            } else {
                [tri[0], tri[2], tri[1]]
            };
            // A step face is seen from the road below and from the terrace above: both faces,
            // the back one with its own vertices and the normal turned round.
            let back = [order[0], order[2], order[1]];
            let faces: &[([u32; 3], bool)] = if matches!(group, Group::Step) {
                &[(order, false), (back, true)]
            } else {
                &[(order, false)]
            };
            if matches!(group, Group::Step) {
                // A wall is flat-shaded: each face gets its own vertices and its own normal, so the
                // light falls on it as on a wall and the winding agrees with the normal.
                for (face, _) in faces {
                    let p = face.map(position);
                    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
                    let w = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
                    let n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
                    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
                    // Same convention as the road: the normal is (b - a) × (c - a) in index order.
                    let n = [n[0] / len, n[1] / len, n[2] / len];
                    let tile = f64::from(MeshMaterial::Stone.uv_tile_m());
                    for (k, &v) in face.iter().enumerate() {
                        let q = mesh.vertices[v as usize];
                        out.vertices.push(Vertex {
                            pos: p[k],
                            normal: n,
                            uv: [((q[0] + q[1]) / tile) as f32, (f64::from(p[k][1]) / tile) as f32],
                        });
                        out.indices.push(out.vertices.len() as u32 - 1);
                    }
                }
                continue;
            }
            // A rock face is projected from one side, the same for its three corners.
            let along_z = matches!(group, Group::Rock)
                && rock::mapped_along_z(up_normal(order.map(position)));
            for (v, is_back) in faces.iter().flat_map(|(f, b)| f.iter().map(move |&v| (v, *b))) {
                // Every vertex of a tile is written up to three times here (as the ground, as the
                // face turned round, and again under a deck; a rock face, once per projection), and
                // the slot of each of them is a number, not a hash.
                let slot = v as usize * 4
                    + usize::from(under_deck) * 2
                    + usize::from(is_back || along_z);
                if remap[slot] == u32::MAX {
                    let p = mesh.vertices[v as usize];
                    let uv = match group {
                        Group::Ground => terrain_uv(bounds, p[0], p[1]),
                        Group::Bed => {
                            let tile = f64::from(MeshMaterial::Gravel.uv_tile_m());
                            [(p[0] / tile) as f32, (p[1] / tile) as f32]
                        }
                        // A wall face: the texture runs along it and up it.
                        Group::Step => {
                            let tile = f64::from(MeshMaterial::Stone.uv_tile_m());
                            let y = f64::from(positions[v as usize][1]);
                            [((p[0] + p[1]) / tile) as f32, (y / tile) as f32]
                        }
                        Group::Road(rank) | Group::Deck(rank) => {
                            // Setts keep their own size: on the 8 m tile of the asphalt each
                            // stone of a cobbled street would be four times too big.
                            let tile = match RANKED[rank] {
                                MeshMaterial::Setts => f64::from(MeshMaterial::Setts.uv_tile_m()),
                                _ => ROAD_UV_REPEAT_M,
                            };
                            [(p[0] / tile) as f32, (p[1] / tile) as f32]
                        }
                        Group::Sidewalk => [
                            (p[0] / PAVING_UV_REPEAT_M) as f32,
                            (p[1] / PAVING_UV_REPEAT_M) as f32,
                        ],
                        Group::Paving(look) => {
                            let tile = look.uv_tile_m();
                            [(p[0] / tile) as f32, (p[1] / tile) as f32]
                        }
                        Group::Shoulder => {
                            let tile = f64::from(MeshMaterial::AsphaltWorn.uv_tile_m());
                            [(p[0] / tile) as f32, (p[1] / tile) as f32]
                        }
                        Group::Rock => {
                            let tile = f64::from(MeshMaterial::Rock.uv_tile_m());
                            let y = f64::from(position(v)[1]);
                            rock::rock_uv([p[0], y, p[1]], along_z, tile)
                        }
                    };
                    let n = match group {
                        Group::Road(_) | Group::Deck(_) | Group::Shoulder => {
                            paved_normals[v as usize]
                        }
                        _ => normals[v as usize],
                    };
                    out.vertices.push(Vertex {
                        pos: position(v),
                        normal: if is_back { [-n[0], -n[1], -n[2]] } else { n },
                        uv,
                    });
                    remap[slot] = out.vertices.len() as u32 - 1;
                }
                out.indices.push(remap[slot]);
            }
        }
        meshes.push(out);
    }
    meshes.extend(kerbs.mesh);
    // The relief of the rock faces: the same triangles, split into pieces small enough to carry a
    // ledge and pushed out along their normal. It is decoration, with a name that carries no
    // surface key, so the car never touches it and the physical talud stays where it was.
    if !rock_tris.is_empty() {
        let mut skin = MeshData::new(
            format!("ROCK_skin_{cx}_{cz}"),
            "rock",
            SurfaceKind::Grass,
            MeshMaterial::Rock,
            false,
        );
        rock_skin_mesh(&mut skin, &rock_tris, &mesh, &positions);
        if !skin.indices.is_empty() {
            meshes.push(skin);
        }
    }
    if let Some(walls) = abutment_walls(
        &mesh,
        &positions,
        ground,
        deck_raised.as_deref(),
        cell,
        bounds,
    ) {
        meshes.push(walls);
    }

    // The photo of the ground is asked for by the slot when the cell has the road nearby (see
    // `TERRAIN_PHOTO_SLOTS_PER_AXIS`): the core rebuilds this whole tile, and without this cut
    // its photo would be the one of the whole cell again, which is the blurry one.
    if photo_slots_for_tile(bounds, ways) > 1 {
        let whole_cell = format!("1GRASS_tile_{}_{}", cell.0, cell.1);
        let mut split: Vec<MeshData> = Vec::with_capacity(meshes.len());
        for mesh in meshes {
            if mesh.name == whole_cell {
                split.extend(split_ground_tile_for_photo(
                    &mesh,
                    bounds,
                    TERRAIN_PHOTO_SLOTS_PER_AXIS,
                ));
            } else {
                split.push(mesh);
            }
        }
        meshes = split;
    }

    CoreTile {
        cell,
        mesh,
        heights,
        deck_heights: deck_raised,
        meshes,
        report,
    }
}

/// Sides each axis of a tile's ground is cut into for the aerial photo: the same cut the mesh
/// generator makes ([`TERRAIN_PHOTO_SLOTS_PER_AXIS`]) when a road comes within
/// [`TERRAIN_PHOTO_SPLIT_RADIUS_M`] of the tile, and the whole cell otherwise.
fn photo_slots_for_tile(bounds: [f64; 4], ways: &[PlanWay]) -> usize {
    let radius2 = TERRAIN_PHOTO_SPLIT_RADIUS_M * TERRAIN_PHOTO_SPLIT_RADIUS_M;
    let near = ways.iter().filter(|way| !way.footpath).any(|way| {
        way.points.windows(2).any(|pair| {
            segment_box_distance(
                Point2::new(pair[0][0], pair[0][1]),
                Point2::new(pair[1][0], pair[1][1]),
                bounds,
            ) <= radius2
        })
    });
    if near {
        TERRAIN_PHOTO_SLOTS_PER_AXIS
    } else {
        1
    }
}

/// Cuts the ground mesh of a tile into the photo slots its cell is divided into.
///
/// The core triangulates the ground over the whole tile, so a triangle can straddle a slot
/// border, and assigning it to one slot would stretch its UV over the neighbour's ground. Every
/// triangle is clipped to each slot it touches and the pieces get the UV of their own slot
/// normalised to it, which is what the material of `1GRASS_tile_{cx}_{cz}_s{sx}_{sy}` expects.
/// Vertices are shared inside a slot by position, so the mesh keeps the size of the original one.
fn split_ground_tile_for_photo(mesh: &MeshData, bounds: [f64; 4], slots: usize) -> Vec<MeshData> {
    let slots = slots.max(1);
    let [x0, z0, x1, z1] = bounds;
    let slot_x = (x1 - x0) / slots as f64;
    let slot_z = (z1 - z0) / slots as f64;
    let mut pieces: Vec<MeshData> = (0..slots * slots)
        .map(|k| {
            MeshData::new(
                format!("{}_s{}_{}", mesh.name, k % slots, k / slots),
                mesh.material.clone(),
                mesh.surface_kind,
                mesh.mesh_material,
                mesh.is_physics,
            )
        })
        .collect();
    let mut maps: Vec<HashMap<[u32; 3], u32>> = vec![HashMap::new(); pieces.len()];
    let mut poly: Vec<Vertex> = Vec::with_capacity(8);
    let mut clipped: Vec<Vertex> = Vec::with_capacity(8);
    for triangle in mesh.indices.as_chunks::<3>().0 {
        let corners = triangle.map(|index| mesh.vertices[index as usize]);
        let min_x = corners.iter().map(|v| f64::from(v.pos[0])).fold(f64::INFINITY, f64::min);
        let max_x = corners.iter().map(|v| f64::from(v.pos[0])).fold(f64::NEG_INFINITY, f64::max);
        let min_z = corners.iter().map(|v| f64::from(v.pos[2])).fold(f64::INFINITY, f64::min);
        let max_z = corners.iter().map(|v| f64::from(v.pos[2])).fold(f64::NEG_INFINITY, f64::max);
        let last = slots as i64 - 1;
        let sx0 = (((min_x - x0) / slot_x).floor() as i64).clamp(0, last) as usize;
        let sx1 = (((max_x - x0) / slot_x).floor() as i64).clamp(0, last) as usize;
        let sy0 = (((min_z - z0) / slot_z).floor() as i64).clamp(0, last) as usize;
        let sy1 = (((max_z - z0) / slot_z).floor() as i64).clamp(0, last) as usize;
        for sub_y in sy0..=sy1 {
            for sub_x in sx0..=sx1 {
                let bx0 = x0 + sub_x as f64 * slot_x;
                let bz0 = z0 + sub_y as f64 * slot_z;
                let bx1 = bx0 + slot_x;
                let bz1 = bz0 + slot_z;
                poly.clear();
                poly.extend_from_slice(&corners);
                // `clip_poly_halfplane_xz` keeps the left of `a -> b`: the four edges of the slot
                // walked so that their left is the inside.
                for (a, b) in [
                    ([bx0, 0.0, bz0], [bx1, 0.0, bz0]),
                    ([bx1, 0.0, bz1], [bx0, 0.0, bz1]),
                    ([bx0, 0.0, bz1], [bx0, 0.0, bz0]),
                    ([bx1, 0.0, bz0], [bx1, 0.0, bz1]),
                ] {
                    clip_poly_halfplane_xz(&poly, a, b, &mut clipped);
                    std::mem::swap(&mut poly, &mut clipped);
                    if poly.len() < 3 {
                        break;
                    }
                }
                if poly.len() < 3 {
                    continue;
                }
                let slot = sub_y * slots + sub_x;
                let (target, map) = (&mut pieces[slot], &mut maps[slot]);
                let uv_box = [bx0, bz0, bx1, bz1];
                for fan in 1..poly.len() - 1 {
                    let (a, b, c) = (poly[0].pos, poly[fan].pos, poly[fan + 1].pos);
                    // A triangle the clip shaved down to a line along the border is not ground:
                    // it would only add a sliver of zero area to the mesh.
                    let twice_area = (f64::from(b[0] - a[0]) * f64::from(c[2] - a[2])
                        - f64::from(b[2] - a[2]) * f64::from(c[0] - a[0]))
                        .abs();
                    if twice_area < 1e-6 {
                        continue;
                    }
                    for vertex in [poly[0], poly[fan], poly[fan + 1]] {
                        let key = [
                            vertex.pos[0].to_bits(),
                            vertex.pos[1].to_bits(),
                            vertex.pos[2].to_bits(),
                        ];
                        let index = *map.entry(key).or_insert_with(|| {
                            let mut vertex = vertex;
                            vertex.uv = terrain_uv(
                                uv_box,
                                f64::from(vertex.pos[0]),
                                f64::from(vertex.pos[2]),
                            );
                            target.vertices.push(vertex);
                            (target.vertices.len() - 1) as u32
                        });
                        target.indices.push(index);
                    }
                }
            }
        }
    }
    pieces.retain(|piece| !piece.indices.is_empty());
    pieces
}

/// The ground under a deck stays at least this far below it. The elevation model is coarse
/// (5 m) and often keeps the road embankment over a small stream, which would put the "valley"
/// above the deck.
pub const UNDER_DECK_CLEARANCE_M: f64 = 1.5;

/// Height of the ground under a deck at `p`: the terrain, but never closer to the deck than
/// [`UNDER_DECK_CLEARANCE_M`].
fn under_deck_height(ground: &dyn TerrainSampler, p: [f64; 2], deck: Option<f64>) -> f64 {
    let terrain = ground.sample_height(p[0], p[1]);
    match deck {
        Some(d) => terrain.min(d - UNDER_DECK_CLEARANCE_M),
        None => terrain,
    }
}

/// Whether a plan edge lies on the border of the tile, where the mesh is cut and an edge with a
/// single triangle is not the end of anything.
fn edge_on_tile_border(mesh: &PlanMesh, a: u32, b: u32, bounds: [f64; 4]) -> bool {
    let on = |p: [f64; 2]| {
        [
            (p[0] - bounds[0]).abs(),
            (p[0] - bounds[2]).abs(),
            (p[1] - bounds[1]).abs(),
            (p[1] - bounds[3]).abs(),
        ]
        .iter()
        .any(|&d| d < 0.01)
    };
    on(mesh.vertices[a as usize]) || on(mesh.vertices[b as usize])
}

/// Walls where the road meets the ground under a deck. The road keeps its height up to the
/// abutment and the ground under the deck lies on the terrain, so between them there is a
/// vertical step; without a wall, a slanted look through it would see under the road. The end of
/// the deck itself is one of those steps: the paving of the approach is cut back to the abutment
/// line, so the last edge of the deck has the valley on its far side and nothing but this wall
/// holds the car that leaves the road there.
fn abutment_walls(
    mesh: &PlanMesh,
    positions: &[[f32; 3]],
    ground: &dyn TerrainSampler,
    deck: Option<&[f64]>,
    cell: (i32, i32),
    bounds: [f64; 4],
) -> Option<MeshData> {
    // Every edge with the triangles on each side of it.
    let mut sides: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            sides.entry((a.min(b), a.max(b))).or_default().push(t);
        }
    }
    let mut wall = MeshData::new(
        format!("1WALL_core_abutment_{}_{}", cell.0, cell.1),
        "concrete",
        SurfaceKind::Wall,
        MeshMaterial::Concrete,
        true,
    );
    for ((a, b), tris) in sides {
        let is_deck = |t: usize| mesh.classes[t] == Some(SurfaceClass::Deck);
        let deck_side = match tris[..] {
            [t0, t1] => match (is_deck(t0), is_deck(t1)) {
                (true, false) => t0,
                (false, true) => t1,
                _ => continue,
            },
            // A deck triangle with nothing on its far side: the end of the bridge. On the border
            // of the tile this is not an abutment — the deck carries on in the next tile, which
            // builds the face if it ends there — so the edge is left to that tile.
            [t0] => {
                if !is_deck(t0) || edge_on_tile_border(mesh, a, b, bounds) {
                    continue;
                }
                t0
            }
            _ => continue,
        };
        // The face starts at the road, and the road over a deck is the deck: the height of the
        // ground beside it is the fill up to the abutment, and past the abutment it is the valley
        // the deck crosses, so the wall would fold away to nothing exactly where the bridge ends.
        let top = [a, b].map(|v| {
            let at = positions[v as usize];
            match deck {
                Some(deck) => [at[0], at[1].max(deck[v as usize] as f32), at[2]],
                None => at,
            }
        });
        let bottom = [a, b].map(|v| {
            let p = mesh.vertices[v as usize];
            under_deck_height(ground, p, deck.map(|d| d[v as usize])) as f32
        });
        if (top[0][1] - bottom[0]).abs() < 0.01 && (top[1][1] - bottom[1]).abs() < 0.01 {
            continue;
        }
        // Facing the valley under the deck.
        let centre = mesh.triangles[deck_side].map(|i| mesh.vertices[i as usize]);
        let cx = (centre[0][0] + centre[1][0] + centre[2][0]) / 3.0;
        let cz = (centre[0][1] + centre[1][1] + centre[2][1]) / 3.0;
        let (dx, dz) = (top[1][0] - top[0][0], top[1][2] - top[0][2]);
        let mut n = [-dz, 0.0, dx];
        let towards = (cx as f32 - top[0][0]) * n[0] + (cz as f32 - top[0][2]) * n[2];
        if towards < 0.0 {
            n = [-n[0], 0.0, -n[2]];
        }
        let len = (n[0] * n[0] + n[2] * n[2]).sqrt().max(1e-6);
        let normal = [n[0] / len, 0.0, n[2] / len];
        let width = (dx * dx + dz * dz).sqrt();
        let vertex = |p: [f32; 3], u: f32, v: f32| Vertex {
            pos: p,
            normal,
            uv: [u / 4.0, v / 4.0],
        };
        wall.push_quad(
            vertex(top[0], 0.0, top[0][1]),
            vertex(top[1], width, top[1][1]),
            vertex([top[1][0], bottom[1], top[1][2]], width, bottom[1]),
            vertex([top[0][0], bottom[0], top[0][2]], 0.0, bottom[0]),
        );
    }
    (!wall.indices.is_empty()).then_some(wall)
}

/// How far from its mapped ring the paving of a slab may be drawn (m).
const PAVING_PAD_M: f64 = 4.0;
/// A lip of a slab lower than this is a kerb, and not a wall (m).
const PAVING_STEP_M: f32 = 0.4;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Group {
    Ground,
    /// Gravel bed of a dry channel: `1GRAVEL_` with the gravel texture.
    Bed,
    Road(usize),
    Deck(usize),
    Sidewalk,
    /// A car park or a square.
    Paving(SlabLook),
    /// The unpaved band outside the carriageway edge, drawn with the lighter shoulder material.
    Shoulder,
    /// A carriageway triangle that stands up: the step between two roads at different levels
    /// that the plan joined. Drawn and collided as a stone wall, never as road.
    Step,
    /// A triangle of the uphill face of a cutting: drawn with the rock material, with the physics
    /// of the ground it belongs to.
    Rock,
}

/// Whether a triangle of the ground is the face of a cutting in stone.
///
/// The height of the face is measured over the road beside it: how far the ground of the triangle
/// stands above the asphalt of the nearest way, which is the height of the cutting (an embankment
/// stands below it). A talud of earth of the same height and slope is left as it is, and so is one
/// in a town, where the cut of a street is a wall or a bank, not a cliff.
fn ground_is_rock_face(
    tri: [u32; 3],
    positions: &[[f32; 3]],
    ground: &dyn TerrainSampler,
    zones: &RockZones,
    nearest: &NearestWay<'_>,
) -> bool {
    let p = tri.map(|i| positions[i as usize]);
    let n = up_normal(p);
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len <= 1e-6 {
        return false;
    }
    let up_ny = (n[1] / len).abs();
    // A face flatter than the steepest outcrop of the map is ground whatever the map says.
    if up_ny > rock::OUTCROP_MAX_NY {
        return false;
    }
    let centre = [
        (f64::from(p[0][0]) + f64::from(p[1][0]) + f64::from(p[2][0])) / 3.0,
        (f64::from(p[0][2]) + f64::from(p[1][2]) + f64::from(p[2][2])) / 3.0,
    ];
    let Some((road_y, past_edge)) = nearest.road_side(centre) else {
        return false;
    };
    let mapped = !zones.is_empty() && zones.contains(centre[0], centre[1]);
    // Beyond the band the verge of the road takes, only the map can make the hillside stone: a
    // steep slope a hundred metres out is the mountain, not the cutting.
    let cut_m = if past_edge <= rock::ROCK_FACE_REACH_M || mapped {
        p.iter()
            .map(|q| f64::from(q[1]) - road_y)
            .fold(f64::MIN, f64::max)
    } else {
        f64::MIN
    };
    // The slope of the hillside itself, which is what makes a mapped outcrop a face even where
    // the road did not cut it at all.
    let natural_slope = if mapped {
        natural_slope_m_per_m(ground, centre[0], centre[1])
    } else {
        0.0
    };
    rock::is_rock_face(cut_m, up_ny, natural_slope, mapped, nearest.is_urban(centre))
}

/// Steepness (m/m) of the natural terrain at a point, from the raster a few metres around it.
fn natural_slope_m_per_m(ground: &dyn TerrainSampler, x: f64, z: f64) -> f64 {
    const REACH_M: f64 = 1.5;
    let dx = (ground.sample_height(x + REACH_M, z) - ground.sample_height(x - REACH_M, z))
        / (2.0 * REACH_M);
    let dz = (ground.sample_height(x, z + REACH_M) - ground.sample_height(x, z - REACH_M))
        / (2.0 * REACH_M);
    if dx.is_finite() && dz.is_finite() {
        dx.hypot(dz)
    } else {
        0.0
    }
}

/// The visual skin of the rock faces of a tile: every face triangle split into pieces small
/// enough to carry a ledge and pushed out along its normal (see [`rock::subdivided_skin`]).
///
/// Vertices are shared by quantized position, so the pieces of two triangles that meet along an
/// edge draw the same points on it and the skin of a whole cutting has no crack.
fn rock_skin_mesh(
    skin: &mut MeshData,
    tris: &[usize],
    mesh: &PlanMesh,
    positions: &[[f32; 3]],
) {
    let mut seen: HashMap<([i64; 3], bool), u32> = HashMap::new();
    let corners = SkinCorners::new(mesh, positions, tris);
    for &t in tris {
        let tri = mesh.triangles[t];
        let p = tri.map(|i| positions[i as usize]);
        let order = if up_facing(p) {
            [tri[0], tri[1], tri[2]]
        } else {
            [tri[0], tri[2], tri[1]]
        };
        let q = order.map(|i| positions[i as usize].map(f64::from));
        let n = up_normal(order.map(|i| positions[i as usize]));
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
        let n = [n[0] / len, n[1] / len, n[2] / len];
        let tile = f64::from(MeshMaterial::Rock.uv_tile_m());
        let along_z = rock::mapped_along_z(n);
        let (normals, weights) = corners.of(order);
        for piece in rock::subdivided_skin(q, normals, weights) {
            for corner in piece {
                let key = (
                    corner.map(|c| (c * 1024.0).round() as i64),
                    along_z,
                );
                let index = match seen.get(&key) {
                    Some(&index) => index,
                    None => {
                        let index = skin.vertices.len() as u32;
                        skin.vertices.push(Vertex {
                            pos: [corner[0] as f32, corner[1] as f32, corner[2] as f32],
                            normal: n,
                            uv: rock::rock_uv(corner, along_z, tile),
                        });
                        seen.insert(key, index);
                        index
                    }
                };
                skin.indices.push(index);
            }
        }
    }
}

/// Steepest carriageway triangle that is still road: `|n.y|` of its normal. Below it (about 37°,
/// 75 %, far past any street) the triangle is the face between two roads on different levels (a
/// street on a terrace above the route, joined to it only by steps), and a car must hit it as a
/// wall, not drive up it.
pub const ROAD_STEP_MIN_NY: f32 = 0.80;

fn is_step(p: [[f32; 3]; 3]) -> bool {
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    let rise = p[0][1].max(p[1][1]).max(p[2][1]) - p[0][1].min(p[1][1]).min(p[2][1]);
    len > 1e-6 && (n[1] / len).abs() < ROAD_STEP_MIN_NY && rise > STEP_MIN_RISE_M
}

/// A steep sliver that rises less than this is road: as a wall it is an edge the car hits (m).
const STEP_MIN_RISE_M: f32 = 0.05;

/// A step shorter than this in plan is not a wall: it reads as a lump of stone on its own (m).
const STEP_WALL_MIN_M: f32 = 3.0;

/// Splits the `steps` of a tile into those of walls and those of short lumps standing alone. A run
/// that reaches the border of the tile's mesh may go on next door and stays a wall.
fn split_short_steps(
    triangles: &[[u32; 3]],
    positions: &[[f32; 3]],
    steps: Vec<usize>,
) -> (Vec<usize>, Vec<usize>) {
    // Edges used by a single triangle are the border of the mesh.
    let mut edges: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    for tri in triangles {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            *edges.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let border: BTreeSet<u32> = edges
        .iter()
        .filter(|(_, &n)| n == 1)
        .flat_map(|(&(a, b), _)| [a, b])
        .collect();
    fn root(parent: &mut BTreeMap<u32, u32>, i: u32) -> u32 {
        let up = *parent.entry(i).or_insert(i);
        if up == i {
            return i;
        }
        let top = root(parent, up);
        parent.insert(i, top);
        top
    }
    let mut parent = BTreeMap::new();
    for &t in &steps {
        let [a, b, c] = triangles[t];
        for other in [b, c] {
            let (x, y) = (root(&mut parent, a), root(&mut parent, other));
            parent.insert(x, y);
        }
    }
    // `[min x, min z, max x, max z, touches the border]` of each run.
    let mut runs: BTreeMap<u32, ([f32; 4], bool)> = BTreeMap::new();
    for &t in &steps {
        let run = runs.entry(root(&mut parent, triangles[t][0])).or_insert((
            [f32::INFINITY, f32::INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY],
            false,
        ));
        for i in triangles[t] {
            let p = positions[i as usize];
            run.0 = [run.0[0].min(p[0]), run.0[1].min(p[2]), run.0[2].max(p[0]), run.0[3].max(p[2])];
            run.1 |= border.contains(&i);
        }
    }
    steps.into_iter().partition(|&t| {
        let (b, open) = runs[&root(&mut parent, triangles[t][0])];
        open || (b[2] - b[0]).hypot(b[3] - b[1]) >= STEP_WALL_MIN_M
    })
}

/// The road looks, in a fixed order so meshes come out in the same order every time.
const RANKED: [MeshMaterial; 10] = [
    MeshMaterial::AsphaltTone(0),
    MeshMaterial::AsphaltTone(1),
    MeshMaterial::AsphaltTone(2),
    MeshMaterial::AsphaltTone(3),
    MeshMaterial::AsphaltTone(4),
    MeshMaterial::Asphalt,
    MeshMaterial::AsphaltWorn,
    MeshMaterial::Setts,
    MeshMaterial::Gravel,
    MeshMaterial::Dirt,
];

fn material_rank(material: MeshMaterial) -> usize {
    RANKED.iter().position(|m| *m == material).unwrap_or(6)
}

/// Physics prefix, material tag and surface kind of a road look.
fn road_look(material: MeshMaterial) -> (&'static str, &'static str, SurfaceKind) {
    match material {
        MeshMaterial::Asphalt => ("1ROAD", "asphalt", SurfaceKind::Road),
        MeshMaterial::AsphaltTone(tone) => {
            let tag = match tone.min(4) {
                0 => "asphalt_t0",
                1 => "asphalt_t1",
                2 => "asphalt_t2",
                3 => "asphalt_t3",
                _ => "asphalt_t4",
            };
            ("1ROAD", tag, SurfaceKind::Road)
        }
        MeshMaterial::Setts => ("1ROAD", "paving", SurfaceKind::Road),
        MeshMaterial::Gravel => ("1GRAVEL", "gravel", SurfaceKind::Gravel),
        MeshMaterial::Dirt => ("1DIRT", "dirt", SurfaceKind::Dirt),
        _ => ("1ROAD", "asphalt_worn", SurfaceKind::Road),
    }
}

fn up_normal(p: [[f32; 3]; 3]) -> [f32; 3] {
    let [a, b, c] = p;
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    if n[1] < 0.0 {
        [-n[0], -n[1], -n[2]]
    } else {
        n
    }
}

fn up_facing(p: [[f32; 3]; 3]) -> bool {
    let [a, b, c] = p;
    let u = [b[0] - a[0], b[2] - a[2]];
    let v = [c[0] - a[0], c[2] - a[2]];
    // y of (b - a) × (c - a).
    u[1] * v[0] - u[0] * v[1] >= 0.0
}

/// The look of the nearest drivable way to a point.
struct NearestWay<'a> {
    ways: &'a [PlanWay],
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<(usize, usize)>>,
}

impl<'a> NearestWay<'a> {
    fn new(ways: &'a [PlanWay]) -> Self {
        let cell = 16.0;
        let key = |v: f64| (v / cell).floor() as i64;
        let mut buckets: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
        for (w, way) in ways.iter().enumerate() {
            if way.footpath {
                continue;
            }
            let pad = way.carriageway_m * 0.5
                + way.shoulder_m
                + way.parking_m[0].max(way.parking_m[1])
                + rock::ROCK_FACE_REACH_M;
            for s in 0..way.points.len().saturating_sub(1) {
                let (a, b) = (way.points[s], way.points[s + 1]);
                for cx in key(a[0].min(b[0]) - pad)..=key(a[0].max(b[0]) + pad) {
                    for cz in key(a[1].min(b[1]) - pad)..=key(a[1].max(b[1]) + pad) {
                        buckets.entry((cx, cz)).or_default().push((w, s));
                    }
                }
            }
        }
        Self {
            ways,
            cell,
            buckets,
        }
    }

    /// Whether the nearest drivable way to a point is a street of a town.
    fn is_urban(&self, p: [f64; 2]) -> bool {
        let key = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best: Option<(f64, usize)> = None;
        for &(w, s) in self.buckets.get(&key).map(Vec::as_slice).unwrap_or(&[]) {
            let way = &self.ways[w];
            let (a, b) = (way.points[s], way.points[s + 1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = ((p[0] - a[0] - dx * t).squared() + (p[1] - a[1] - dz * t).squared()).sqrt();
            if best.is_none_or(|b| d < b.0 || (d == b.0 && w < b.1)) {
                best = Some((d, w));
            }
        }
        best.is_some_and(|(_, w)| self.ways[w].kind.is_urban())
    }

    /// Height of the road surface beside a point and how far the point lies past the paved edge
    /// of that road: what the face of a cutting stands over.
    fn road_side(&self, p: [f64; 2]) -> Option<(f64, f64)> {
        let key = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best: Option<(f64, f64, usize, usize)> = None;
        for &(w, s) in self.buckets.get(&key).map(Vec::as_slice).unwrap_or(&[]) {
            let way = &self.ways[w];
            if way.footpath {
                continue;
            }
            let (a, b) = (way.points[s], way.points[s + 1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = ((p[0] - a[0] - dx * t).squared() + (p[1] - a[1] - dz * t).squared()).sqrt();
            // Measured past the paved edge, so the wide road of a junction wins over the narrow
            // one that also runs by, and ties go to the lowest way index.
            let out = d - way.paved_half(if dx * (p[1] - a[1]) - dz * (p[0] - a[0]) > 0.0 { 1 } else { 0 });
            if best.is_none_or(|b| out < b.0 || (out == b.0 && w < b.2)) {
                best = Some((out, t, w, s));
            }
        }
        let (out, t, w, s) = best?;
        let way = &self.ways[w];
        if way.heights.len() != way.points.len() {
            return None;
        }
        let a = way.heights[s];
        let b = *way.heights.get(s + 1).unwrap_or(&a);
        Some((a + (b - a) * t, out))
    }

    fn material_at(&self, p: [f64; 2]) -> MeshMaterial {
        let key = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best = (f64::MAX, usize::MAX, MeshMaterial::AsphaltWorn);
        let mut best_route: Option<(f64, usize, MeshMaterial)> = None;
        for &(w, s) in self.buckets.get(&key).map(Vec::as_slice).unwrap_or(&[]) {
            let way = &self.ways[w];
            let (a, b) = (way.points[s], way.points[s + 1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            // Distance past the carriageway edge, so a wide road wins over a narrow one at a
            // junction; ties go to the lower way index, for the same result every time.
            let d = ((p[0] - a[0] - dx * t).squared() + (p[1] - a[1] - dz * t).squared()).sqrt()
                - way.carriageway_m * 0.5
                - way.parking_m[0].max(way.parking_m[1]);
            if d < best.0 || (d == best.0 && w < best.1) {
                best = (d, w, way.material);
            }
            if way.on_route
                && d <= way.shoulder_m + 6.0
                && best_route.is_none_or(|r| d < r.0 || (d == r.0 && w < r.1))
            {
                best_route = Some((d, w, way.material));
            }
        }
        // Outside every carriageway (the rounded corner fillet of a junction), the route keeps its
        // own asphalt tone so an asphalt junction never splits between the route and a side branch,
        // without stealing non-asphalt side streets (dirt, gravel, paving).
        let is_asphalt = |m: MeshMaterial| {
            matches!(
                m,
                MeshMaterial::Asphalt | MeshMaterial::AsphaltWorn | MeshMaterial::AsphaltTone(_)
            )
        };
        if best.0 > 0.0 && is_asphalt(best.2) {
            if let Some(route) = best_route {
                if is_asphalt(route.2) {
                    return route.2;
                }
            }
        }
        best.2
    }
}

/// Height of the core's paved surface (carriageway and shoulder) under a point, to lay the road
/// markings and anything else that sits on the road onto it.
pub struct PavedSurface {
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<[[f64; 3]; 3]>>,
}

impl PavedSurface {
    /// Grid cell size (metres) used to bucket paved triangles.
    pub const CELL_M: f64 = 8.0;

    pub fn new(tiles: &[CoreTile]) -> Self {
        let mut surface = Self {
            cell: Self::CELL_M,
            buckets: HashMap::new(),
        };
        for tile in tiles {
            surface.add_tile(tile, None);
        }
        surface
    }

    /// Empty paved surface ready to receive tiles incrementally.
    pub fn empty() -> Self {
        Self {
            cell: Self::CELL_M,
            buckets: HashMap::new(),
        }
    }

    /// Adds the paved triangles of `tile`, optionally restricting to buckets in `needed_cells`.
    pub fn add_tile(&mut self, tile: &CoreTile, needed_cells: Option<&HashSet<(i64, i64)>>) {
        let cell = self.cell;
        let key = |v: f64| (v / cell).floor() as i64;
        for (t, tri) in tile.mesh.triangles.iter().enumerate() {
            let heights = match (tile.mesh.classes[t], &tile.deck_heights) {
                (Some(SurfaceClass::Carriageway | SurfaceClass::Shoulder), _) => &tile.heights,
                (Some(SurfaceClass::Deck), Some(deck)) => deck,
                _ => continue,
            };
            let p = tri.map(|i| {
                let v = tile.mesh.vertices[i as usize];
                [v[0], heights[i as usize], v[1]]
            });
            let (lo_x, hi_x) = (p[0][0].min(p[1][0]).min(p[2][0]), p[0][0].max(p[1][0]).max(p[2][0]));
            let (lo_z, hi_z) = (p[0][2].min(p[1][2]).min(p[2][2]), p[0][2].max(p[1][2]).max(p[2][2]));
            for cx in key(lo_x)..=key(hi_x) {
                for cz in key(lo_z)..=key(hi_z) {
                    if needed_cells.is_some_and(|filter| !filter.contains(&(cx, cz))) {
                        continue;
                    }
                    self.buckets.entry((cx, cz)).or_default().push(p);
                }
            }
        }
    }

    /// Height of the paved surface at `(x, z)`, or `None` off the pavement.
    pub fn height_at(&self, x: f64, z: f64) -> Option<f64> {
        let key = ((x / self.cell).floor() as i64, (z / self.cell).floor() as i64);
        for [a, b, c] in self.buckets.get(&key)? {
            let d = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if d.abs() < 1e-12 {
                continue;
            }
            let w0 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / d;
            let w1 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / d;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
                return Some(w0 * a[1] + w1 * b[1] + w2 * c[1]);
            }
        }
        None
    }
}

/// Whether a mesh of the old generator is ground or road surface that the core replaces.
pub fn replaced_by_core(name: &str) -> bool {
    // The classic generator draws the carriageway of each way on its own (`1ROAD_edge_<n>` for a
    // free-roam way, `1ROAD_main` and `1ROAD_branch_<n>` for a corridor route), sometimes with
    // its gravel shoulder beside it. Every one of them stands on the plan the core has already
    // paved, and a leftover ribbon is exactly the acute "X" and the step a driver sees at a
    // junction: the old strip is aimed at the raw way and its own profile, the core's surface at
    // the merged junction. The paint and the tyre tracks stay: the pipeline lays them on the
    // core's surface afterwards.
    //
    // The prefix carries the surface key of the way, so a gravel or dirt stage draws its route as
    // `1DIRT_main` or `1GRAVEL_main`: those are the same ribbon as `1ROAD_main`, and leaving them
    // behind lays a second lane half a metre above the core's (a step the wheels climb on every
    // crest) with its own material.
    // A tunnel is the exception: the plan leaves the bore out (it is drawn by its own meshes), so
    // whoever builds the plan skips those with [`edge_index_in_name`] and [`is_tunnel_edge`].
    const PREFIXES: [&str; 24] = [
        "1GRASS_tile_",
        "1GRASS_slope_tile_",
        "1GRASS_verge_",
        "1GRAVEL_tile_",
        "1GRAVEL_shoulder_",
        "1GRAVEL_drain_",
        "1ROAD_main",
        "1ROAD_junction",
        "1ROAD_branch",
        "1ROAD_edge_",
        "1ROAD_road_",
        "1DIRT_main",
        "1DIRT_junction",
        "1DIRT_branch",
        "1DIRT_edge_",
        "1DIRT_road_",
        "1GRAVEL_main",
        "1GRAVEL_junction",
        "1GRAVEL_branch",
        "1GRAVEL_edge_",
        "1GRAVEL_road_",
        "1PAVEMENT_curb_",
        "1PAVEMENT_sidewalk_",
        "1ROAD_test",
    ];
    PREFIXES.iter().any(|p| name.starts_with(p))
}

/// The edge index at the end of a per-way mesh name (`1ROAD_edge_12`, `1GRAVEL_shoulder_r_edge_3`).
pub fn edge_index_in_name(name: &str) -> Option<usize> {
    let tail = name.rsplit_once("_edge_")?.1;
    tail.parse().ok()
}

/// Lays the road markings onto the core's paved surface, keeping them this far above it.
pub const MARKING_LIFT_M: f64 = 0.012;

/// Triangles of a marking mesh clipped as one piece of work. A triangle is clipped against the
/// surface on its own, so a long mesh is cut into ranges of this size and the ranges go through at
/// the same time; small enough to fill the threads with the few long meshes the route lays.
const MARKING_CLIP_RANGE_TRIS: usize = 192;

/// Side of the grid the carriageway surface is filed in (m): a point asks only for the triangles
/// of its own cell, so the clip of a marking vertex does not walk the whole stage.
const CARRIAGEWAY_CELL_M: f64 = 8.0;

/// Spatial index of the core's carriageway and bridge-deck triangles (never shoulders,
/// sidewalks, verges, or islands), used to clip road markings cleanly to the real asphalt
/// surface and project every vertex onto it.
pub struct CarriagewaySurface {
    cell: f64,
    tris: Vec<[[f64; 3]; 3]>,
    buckets: HashMap<(i64, i64), Vec<u32>>,
}

/// The carriageway and deck triangles of one core tile, ready to be folded into a
/// [`CarriagewaySurface`]: the triangles in the order the tile has them, and the indices of each
/// one under every grid cell it touches.
pub struct CarriagewayPart {
    tris: Vec<[[f64; 3]; 3]>,
    buckets: BTreeMap<(i64, i64), Vec<u32>>,
}

/// The carriageway and the decks of a plan in a grid, so asking whether a point lies on the
/// asphalt does not walk every ring of the plan: the marking clip asks it for every piece of
/// paint it cuts and for every triangle of every core tile.
pub struct PavedIndex {
    carriageway: ShapeIndex,
    deck: ShapeIndex,
}

impl PavedIndex {
    pub fn new(plan: &SurfacePlan) -> Self {
        Self {
            carriageway: ShapeIndex::new(&plan.carriageway),
            deck: ShapeIndex::new(&plan.deck),
        }
    }

    /// Whether `p` lies on the carriageway or on a deck of `plan`.
    pub fn contains(&self, plan: &SurfacePlan, p: [f64; 2]) -> bool {
        self.carriageway.any_contains(&plan.carriageway, p)
            || self.deck.any_contains(&plan.deck, p)
    }
}

impl CarriagewaySurface {
    pub fn new(tiles: &[CoreTile], plan: &SurfacePlan) -> Self {
        let paved = PavedIndex::new(plan);
        let mut surface = Self::empty();
        for tile in tiles {
            surface.add_tile(tile, plan, &paved);
        }
        surface
    }

    pub fn empty() -> Self {
        Self {
            cell: CARRIAGEWAY_CELL_M,
            tris: Vec::new(),
            buckets: HashMap::new(),
        }
    }

    /// Takes the carriageway and deck triangles of one core tile.
    pub fn add_tile(&mut self, tile: &CoreTile, plan: &SurfacePlan, paved: &PavedIndex) {
        self.add_part(Self::tile_part(tile, plan, paved));
    }

    /// The carriageway and deck triangles of one core tile, sampled on their own.
    ///
    /// A tile is sampled on whatever thread cut it and folded in afterwards with [`Self::add_part`],
    /// so the tiles of a batch do not queue on one thread to walk their triangles. The part carries
    /// its triangles in the tile's own order and its grid entries by cell, which is what makes the
    /// fold give the surface the tiles would have built one after another.
    pub fn tile_part(tile: &CoreTile, plan: &SurfacePlan, paved: &PavedIndex) -> CarriagewayPart {
        let cell = CARRIAGEWAY_CELL_M;
        let key = |v: f64| (v / cell).floor() as i64;
        let mut tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut buckets: BTreeMap<(i64, i64), Vec<u32>> = BTreeMap::new();
        let in_plan_carriageway = |pt: [f64; 2]| -> bool { paved.contains(plan, pt) };
        for (t, tri) in tile.mesh.triangles.iter().enumerate() {
            let heights = match (tile.mesh.classes[t], &tile.deck_heights) {
                (Some(SurfaceClass::Carriageway), _) => &tile.heights,
                (Some(SurfaceClass::Deck), Some(deck)) => deck,
                _ => continue,
            };
            let mut p = tri.map(|i| {
                let v = tile.mesh.vertices[i as usize];
                [v[0], heights[i as usize], v[1]]
            });
            let area2 = (p[1][0] - p[0][0]) * (p[2][2] - p[0][2])
                - (p[1][2] - p[0][2]) * (p[2][0] - p[0][0]);
            if area2.abs() < 1e-10 {
                continue;
            }
            let cx_tri = (p[0][0] + p[1][0] + p[2][0]) / 3.0;
            let cz_tri = (p[0][2] + p[1][2] + p[2][2]) / 3.0;
            if !in_plan_carriageway([cx_tri, cz_tri]) {
                continue;
            }
            if area2 < 0.0 {
                p.swap(1, 2);
            }
            let tri_idx = tris.len() as u32;
            tris.push(p);
            let lo_x = p[0][0].min(p[1][0]).min(p[2][0]);
            let hi_x = p[0][0].max(p[1][0]).max(p[2][0]);
            let lo_z = p[0][2].min(p[1][2]).min(p[2][2]);
            let hi_z = p[0][2].max(p[1][2]).max(p[2][2]);
            for cx in key(lo_x)..=key(hi_x) {
                for cz in key(lo_z)..=key(hi_z) {
                    buckets.entry((cx, cz)).or_default().push(tri_idx);
                }
            }
        }
        CarriagewayPart { tris, buckets }
    }

    /// Folds a part made by [`Self::tile_part`] into the surface. Folding the parts of a batch in
    /// the order the tiles were cut gives the same triangles in the same order, and every grid cell
    /// keeps the triangles of the tiles in that same order.
    pub fn add_part(&mut self, part: CarriagewayPart) {
        let base = self.tris.len() as u32;
        self.tris.extend_from_slice(&part.tris);
        for (cell, tris) in part.buckets {
            let bucket = self.buckets.entry(cell).or_default();
            bucket.extend(tris.iter().map(|index| index + base));
        }
    }

    /// Clips `mesh` against the core's carriageway/deck triangles so no marking extends onto
    /// shoulders, islands, sidewalks, or terrain, and lifts each vertex `lift_m` above the core
    /// surface.
    ///
    /// The lift is what keeps the layers of the road in their order: the paint of the lane at
    /// [`MARKING_LIFT_M`], the decals a few millimetres under it, and both clear of the asphalt.
    pub fn clip_mesh(
        &self,
        mesh: &mut MeshData,
        plan: &SurfacePlan,
        paved: &PavedIndex,
        lift_m: f64,
    ) {
        if mesh.indices.is_empty() {
            return;
        }
        use rayon::prelude::*;
        let old_verts = std::mem::take(&mut mesh.vertices);
        let old_idx = std::mem::take(&mut mesh.indices);
        let tris = old_idx.len() / 3;
        // A triangle of paint is clipped against the surface on its own, so the mesh is cut into
        // ranges of triangles and they are clipped at the same time, then filed back in their
        // order: the same mesh comes out, and the long marking mesh of the route (one mesh for the
        // whole stage) is no longer one thread's work.
        let ranges: Vec<std::ops::Range<usize>> = (0..tris)
            .step_by(MARKING_CLIP_RANGE_TRIS)
            .map(|from| from..(from + MARKING_CLIP_RANGE_TRIS).min(tris))
            .collect();
        let parts: Vec<MeshData> = if ranges.len() > 1 {
            ranges
                .par_iter()
                .map(|range| self.clip_range(&old_verts, &old_idx, plan, paved, lift_m, range))
                .collect()
        } else {
            ranges
                .iter()
                .map(|range| self.clip_range(&old_verts, &old_idx, plan, paved, lift_m, range))
                .collect()
        };
        for part in parts {
            let base = mesh.vertices.len() as u32;
            mesh.vertices.extend_from_slice(&part.vertices);
            mesh.indices.extend(part.indices.iter().map(|index| index + base));
        }
    }

    /// Triangles `range` of a marking mesh, clipped against the surface and lifted onto it, in a
    /// mesh of their own.
    fn clip_range(
        &self,
        old_verts: &[Vertex],
        old_idx: &[u32],
        plan: &SurfacePlan,
        paved: &PavedIndex,
        lift_m: f64,
        range: &std::ops::Range<usize>,
    ) -> MeshData {
        let mut out = MeshData::new(
            String::new(),
            "",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        let in_plan_carriageway = |pt: [f64; 2]| -> bool { paved.contains(plan, pt) };
        let mut candidates: Vec<u32> = Vec::new();
        let mut poly: Vec<Vertex> = Vec::with_capacity(8);
        let mut next_poly: Vec<Vertex> = Vec::with_capacity(8);
        let key = |v: f64| (v / self.cell).floor() as i64;

        for tri in old_idx[range.start * 3..range.end * 3].as_chunks::<3>().0 {
            let v0 = old_verts[tri[0] as usize];
            let v1 = old_verts[tri[1] as usize];
            let v2 = old_verts[tri[2] as usize];
            let lo_x = f64::from(v0.pos[0].min(v1.pos[0]).min(v2.pos[0]));
            let hi_x = f64::from(v0.pos[0].max(v1.pos[0]).max(v2.pos[0]));
            let lo_z = f64::from(v0.pos[2].min(v1.pos[2]).min(v2.pos[2]));
            let hi_z = f64::from(v0.pos[2].max(v1.pos[2]).max(v2.pos[2]));

            candidates.clear();
            for cx in key(lo_x)..=key(hi_x) {
                for cz in key(lo_z)..=key(hi_z) {
                    if let Some(list) = self.buckets.get(&(cx, cz)) {
                        candidates.extend_from_slice(list);
                    }
                }
            }
            if candidates.is_empty() {
                continue;
            }
            candidates.sort_unstable();
            candidates.dedup();

            for &tri_idx in &candidates {
                let ct = &self.tris[tri_idx as usize];
                let t_lo_x = ct[0][0].min(ct[1][0]).min(ct[2][0]);
                let t_hi_x = ct[0][0].max(ct[1][0]).max(ct[2][0]);
                let t_lo_z = ct[0][2].min(ct[1][2]).min(ct[2][2]);
                let t_hi_z = ct[0][2].max(ct[1][2]).max(ct[2][2]);
                if hi_x < t_lo_x || lo_x > t_hi_x || hi_z < t_lo_z || lo_z > t_hi_z {
                    continue;
                }

                poly.clear();
                poly.extend_from_slice(&[v0, v1, v2]);
                for edge in [(ct[0], ct[1]), (ct[1], ct[2]), (ct[2], ct[0])] {
                    if poly.len() < 3 {
                        break;
                    }
                    clip_poly_halfplane_xz(&poly, edge.0, edge.1, &mut next_poly);
                    std::mem::swap(&mut poly, &mut next_poly);
                }
                if poly.len() < 3 || poly_area_xz(&poly) <= 1e-6 {
                    continue;
                }

                let denom = (ct[1][0] - ct[0][0]) * (ct[2][2] - ct[0][2])
                    - (ct[1][2] - ct[0][2]) * (ct[2][0] - ct[0][0]);
                if denom.abs() < 1e-12 {
                    continue;
                }
                for v in &mut poly {
                    let px = f64::from(v.pos[0]);
                    let pz = f64::from(v.pos[2]);
                    let w0 = ((ct[2][0] - ct[1][0]) * (pz - ct[1][2])
                        - (ct[2][2] - ct[1][2]) * (px - ct[1][0]))
                        / denom;
                    let w1 = ((ct[0][0] - ct[2][0]) * (pz - ct[2][2])
                        - (ct[0][2] - ct[2][2]) * (px - ct[2][0]))
                        / denom;
                    let w2 = 1.0 - w0 - w1;
                    let h = w0 * ct[0][1] + w1 * ct[1][1] + w2 * ct[2][1];
                    v.pos[1] = (h + lift_m) as f32;
                }
                for i in 1..poly.len() - 1 {
                    let cx_sub = (f64::from(poly[0].pos[0])
                        + f64::from(poly[i].pos[0])
                        + f64::from(poly[i + 1].pos[0]))
                        / 3.0;
                    let cz_sub = (f64::from(poly[0].pos[2])
                        + f64::from(poly[i].pos[2])
                        + f64::from(poly[i + 1].pos[2]))
                        / 3.0;
                    if in_plan_carriageway([cx_sub, cz_sub]) {
                        out.push_tri(poly[0], poly[i], poly[i + 1]);
                    }
                }
            }
        }
        out
    }
}

/// Clips all `markings_*` meshes in `scene` to the core's carriageway/deck surface and drops
/// any empty marking meshes that end up completely outside the asphalt.
pub fn clip_markings_to_carriageway(
    plan: &SurfacePlan,
    tiles: &[CoreTile],
    scene: &mut GeneratedScene,
) {
    let paved = PavedIndex::new(plan);
    clip_markings_to_surface(&CarriagewaySurface::new(tiles, plan), plan, &paved, scene);
}

/// [`clip_markings_to_carriageway`] with a surface built tile by tile.
pub fn clip_markings_to_surface(
    carriageway: &CarriagewaySurface,
    plan: &SurfacePlan,
    paved: &PavedIndex,
    scene: &mut GeneratedScene,
) {
    use rayon::prelude::*;
    for chunk in &mut scene.chunks {
        // The tyre tracks and the decals ride on the asphalt exactly like the paint, so they are
        // clipped and lifted onto the new surface with it; they keep their own material and are
        // never touched by the marking rules themselves. The decals sit a few millimetres under
        // the paint, so a patch never hides the line that crosses it.
        // A mesh is clipped into itself and reads only the surface and the plan, so the overlays
        // of a chunk go through at the same time; the work is filed back at the mesh it belongs
        // to, in the order of the chunk, so the scene comes out the same as it did one by one.
        chunk.meshes.par_iter_mut().for_each(|mesh| {
            if !is_surface_overlay(&mesh.name) {
                return;
            }
            let lift = if mesh.name.starts_with("decals_") {
                DECAL_LIFT_M
            } else {
                MARKING_LIFT_M
            };
            carriageway.clip_mesh(mesh, plan, paved, lift);
        });
        chunk
            .meshes
            .retain(|m| !is_surface_overlay(&m.name) || !m.indices.is_empty());
        // Clipping gives every triangle its own three vertices, so a long marking mesh can pass
        // the 65 535 vertices a `.kn5` mesh holds. The writer would split it behind the preview's
        // back; split it here, with names of its own, so both see the same meshes.
        let mut parts = Vec::new();
        for mesh in &mut chunk.meshes {
            if is_surface_overlay(&mesh.name) && mesh.vertices.len() > MARKING_MESH_MAX_VERTICES {
                parts.extend(split_marking_mesh(mesh));
            }
        }
        chunk.meshes.extend(parts);
    }
}

/// Lift of the decals over the core surface (m), under the paint of the lane.
pub const DECAL_LIFT_M: f64 = 0.008;

/// Whether a mesh is one of the overlays laid on the carriageway: the paint, the tyre tracks and
/// the decals all ride on the core surface and are clipped and lifted with it.
pub fn is_surface_overlay(name: &str) -> bool {
    name.starts_with("markings_") || name.starts_with("wear_") || name.starts_with("decals_")
}

/// Vertices per marking mesh, under the `.kn5` 16-bit index limit.
pub const MARKING_MESH_MAX_VERTICES: usize = 60_000;

/// Keeps the first [`MARKING_MESH_MAX_VERTICES`] worth of triangles in `mesh` and returns the
/// rest as `<name>_part<N>` meshes.
fn split_marking_mesh(mesh: &mut MeshData) -> Vec<MeshData> {
    let vertices = std::mem::take(&mut mesh.vertices);
    let indices = std::mem::take(&mut mesh.indices);
    let empty = |name: String| MeshData {
        name,
        vertices: Vec::new(),
        indices: Vec::new(),
        ..mesh.clone()
    };
    let mut out: Vec<MeshData> = vec![empty(mesh.name.clone())];
    let mut remap: HashMap<u32, u32> = HashMap::new();
    for tri in indices.as_chunks::<3>().0 {
        let fresh = tri.iter().filter(|i| !remap.contains_key(i)).count();
        if out.last().is_some_and(|m| m.vertices.len() + fresh > MARKING_MESH_MAX_VERTICES) {
            let n = out.len();
            out.push(empty(format!("{}_part{n}", mesh.name)));
            remap.clear();
        }
        let cur = out.last_mut().expect("at least one part");
        for &i in tri {
            let local = *remap.entry(i).or_insert_with(|| {
                cur.vertices.push(vertices[i as usize]);
                (cur.vertices.len() - 1) as u32
            });
            cur.indices.push(local);
        }
    }
    let mut out = out.into_iter();
    let first = out.next().expect("at least one part");
    mesh.vertices = first.vertices;
    mesh.indices = first.indices;
    out.collect()
}

fn clip_poly_halfplane_xz(poly: &[Vertex], a: [f64; 3], b: [f64; 3], out: &mut Vec<Vertex>) {
    out.clear();
    let dx = b[0] - a[0];
    let dz = b[2] - a[2];
    let len = (dx * dx + dz * dz).sqrt();
    if len <= 1e-12 {
        return;
    }
    let n = poly.len();
    for i in 0..n {
        let va = &poly[i];
        let vb = &poly[(i + 1) % n];
        let da = (dx * (f64::from(va.pos[2]) - a[2]) - dz * (f64::from(va.pos[0]) - a[0])) / len;
        let db = (dx * (f64::from(vb.pos[2]) - a[2]) - dz * (f64::from(vb.pos[0]) - a[0])) / len;
        let in_a = da >= -1e-7;
        let in_b = db >= -1e-7;
        match (in_a, in_b) {
            (true, true) => out.push(*vb),
            (true, false) => {
                let t = (da / (da - db)).clamp(0.0, 1.0);
                out.push(lerp_mark_vertex(va, vb, t));
            }
            (false, true) => {
                let t = (db / (db - da)).clamp(0.0, 1.0);
                out.push(lerp_mark_vertex(vb, va, t));
                out.push(*vb);
            }
            (false, false) => {}
        }
    }
}

fn lerp_mark_vertex(a: &Vertex, b: &Vertex, t: f64) -> Vertex {
    let t = t as f32;
    let pos = [
        a.pos[0] + (b.pos[0] - a.pos[0]) * t,
        a.pos[1] + (b.pos[1] - a.pos[1]) * t,
        a.pos[2] + (b.pos[2] - a.pos[2]) * t,
    ];
    let nx = a.normal[0] + (b.normal[0] - a.normal[0]) * t;
    let ny = a.normal[1] + (b.normal[1] - a.normal[1]) * t;
    let nz = a.normal[2] + (b.normal[2] - a.normal[2]) * t;
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    let normal = if len > 1e-6 {
        [nx / len, ny / len, nz / len]
    } else {
        a.normal
    };
    let uv = [
        a.uv[0] + (b.uv[0] - a.uv[0]) * t,
        a.uv[1] + (b.uv[1] - a.uv[1]) * t,
    ];
    Vertex { pos, normal, uv }
}

fn poly_area_xz(poly: &[Vertex]) -> f64 {
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = &poly[i];
        let b = &poly[(i + 1) % poly.len()];
        sum += f64::from(a.pos[0]) * f64::from(b.pos[2])
            - f64::from(b.pos[0]) * f64::from(a.pos[2]);
    }
    0.5 * sum.abs()
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, PlanConfig};
    use super::*;

    /// The classic route ribbon goes away whatever its surface key: a gravel or dirt stage draws
    /// its carriageway as `1DIRT_main` or `1GRAVEL_main`, and leaving that behind lays a second
    /// lane above the core's, a step the wheels climb on every crest of the stage.
    #[test]
    fn the_classic_route_ribbon_is_replaced_on_an_unpaved_stage_too() {
        for name in [
            "1ROAD_main",
            "1DIRT_main",
            "1DIRT_main_2",
            "1GRAVEL_main",
            "1GRAVEL_branch_7",
            "1DIRT_branch_3",
            "1GRAVEL_tile_-1_2",
            "1GRAVEL_shoulder_-4_1",
        ] {
            assert!(replaced_by_core(name), "{name} is drawn by the core");
        }
        // The core's own meshes, the paint and the tyre tracks are not the classic ribbon.
        for name in [
            "1DIRT_core_dirt_-1_2",
            "1GRAVEL_core_gravel_3_-4",
            "1GRAVEL_core_shoulder_-4_1",
            "markings_main",
            "wear_main",
            "decals_main",
        ] {
            assert!(!replaced_by_core(name), "{name} stays");
        }
    }

    #[test]
    fn a_marking_mesh_over_the_kn5_limit_splits_into_named_parts_with_every_triangle() {
        let v = |x: f32| Vertex { pos: [x, 0.0, 0.0], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] };
        let tris = 50_000usize;
        let mut mesh = MeshData {
            name: "markings_main".into(),
            material: "markings".into(),
            surface_kind: SurfaceKind::Road,
            mesh_material: MeshMaterial::Markings,
            is_physics: false,
            vertices: (0..tris * 3).map(|i| v(i as f32)).collect(),
            indices: (0..(tris * 3) as u32).collect(),
        };
        let parts = split_marking_mesh(&mut mesh);
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0].name, "markings_main_part1");
        assert_eq!(parts[1].name, "markings_main_part2");
        let all = std::iter::once(&mesh).chain(parts.iter());
        let mut total = 0;
        for m in all {
            assert!(m.vertices.len() <= MARKING_MESH_MAX_VERTICES);
            assert!(m.indices.iter().all(|&i| (i as usize) < m.vertices.len()));
            total += m.indices.len() / 3;
        }
        assert_eq!(total, tris);
    }

    /// The paint of a lane of the road the tests below cut: a strip of quads of 0.2 m along the
    /// straight route that crosses the tile at `(0, 0)`, `lateral_m` from its centreline, from
    /// `s0` to `s1` along it.
    fn paint_along(name: &str, lateral_m: f64, s0: f64, s1: f64) -> MeshData {
        let (a, b) = ([-30.0_f64, 21.3], [130.0_f64, 27.9]);
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dz * dz).sqrt();
        let (tx, tz) = (dx / len, dz / len);
        let at = |s: f64, lateral: f64| {
            let (x, z) = (a[0] + tx * s - tz * lateral, a[1] + tz * s + tx * lateral);
            Vertex {
                pos: [x as f32, 0.0, z as f32],
                normal: [0.0, 1.0, 0.0],
                uv: [0.0, 0.0],
            }
        };
        let mut mesh = MeshData::new(
            name,
            "markings",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        let step = 0.2;
        let quads = ((s1 - s0) / step).round() as usize;
        for k in 0..quads {
            let s = s0 + k as f64 * step;
            let (p0, p1) = (at(s, lateral_m - 0.075), at(s, lateral_m + 0.075));
            let (p2, p3) = (at(s + step, lateral_m + 0.075), at(s + step, lateral_m - 0.075));
            mesh.push_tri(p0, p1, p2);
            mesh.push_tri(p0, p2, p3);
        }
        mesh
    }

    /// The surface of the core over the tile at `(0, 0)` of the hundred metres the road crosses,
    /// for the marking tests.
    fn lane_surface() -> (SurfacePlan, PavedIndex, CarriagewaySurface) {
        let ways = [way(&[[-30.0, 21.3], [130.0, 27.9]], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let tile = core_tile(
            &plan,
            &ways,
            &ground,
            (0, 0),
            100.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
        );
        let paved = PavedIndex::new(&plan);
        let surface = CarriagewaySurface::new(std::slice::from_ref(&tile), &plan);
        (plan, paved, surface)
    }

    /// A tile is sampled on its own and folded into the surface where it belongs: the result is
    /// the surface the tiles build when they walk into it one after another, with the same
    /// triangles in the same order and the same grid under every one of them.
    #[test]
    fn a_tile_sampled_on_its_own_folds_into_the_surface_in_tile_order() {
        let ways = [way(&[[-30.0, 21.3], [130.0, 27.9]], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let paved = PavedIndex::new(&plan);
        let ground = |_: f64, _: f64| 0.0;
        let tiles: Vec<CoreTile> = [(0, 0), (1, 0)]
            .into_iter()
            .map(|cell| {
                core_tile(
                    &plan,
                    &ways,
                    &ground,
                    cell,
                    100.0,
                    &MeshConfig::default(),
                    &HeightConfig::default(),
                )
            })
            .collect();

        // What the surface has to hold: the tiles stitched one after another, every triangle with
        // the index it takes in the whole surface and every grid cell with the triangles of each
        // tile in tile order. Each tile is measured on its own, so this does not depend on how the
        // parts of a batch are folded.
        let mut expected_tris: Vec<[[f64; 3]; 3]> = Vec::new();
        let mut expected_buckets: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        for tile in &tiles {
            let one = CarriagewaySurface::new(std::slice::from_ref(tile), &plan);
            let base = expected_tris.len() as u32;
            expected_tris.extend_from_slice(&one.tris);
            for (cell, tris) in &one.buckets {
                let bucket = expected_buckets.entry(*cell).or_default();
                bucket.extend(tris.iter().map(|index| index + base));
            }
        }
        assert!(
            !expected_tris.is_empty(),
            "the tiles have asphalt for the surface to measure"
        );

        // Sampled on their own, as the batch of the core does it, and folded in tile order.
        let parts: Vec<CarriagewayPart> = tiles
            .iter()
            .map(|tile| CarriagewaySurface::tile_part(tile, &plan, &paved))
            .collect();
        let mut folded = CarriagewaySurface::empty();
        for part in parts {
            folded.add_part(part);
        }

        assert_eq!(
            folded.tris, expected_tris,
            "the same triangles in the same order"
        );
        assert_eq!(
            folded.buckets, expected_buckets,
            "and every triangle under the same grid cells"
        );
    }

    /// A long marking mesh is clipped range by range and joined back in its own order: what comes
    /// out is the paint the clip makes triangle by triangle.
    #[test]
    fn a_long_marking_mesh_is_clipped_the_same_in_ranges_as_triangle_by_triangle() {
        let (plan, paved, surface) = lane_surface();
        let paint = paint_along("markings_main", 0.0, 32.0, 67.0);
        assert!(
            paint.indices.len() / 3 > MARKING_CLIP_RANGE_TRIS,
            "the strip has to be cut into more than one range: {} triangles",
            paint.indices.len() / 3
        );

        let mut whole = paint.clone();
        surface.clip_mesh(&mut whole, &plan, &paved, MARKING_LIFT_M);
        assert!(
            !whole.indices.is_empty(),
            "the paint of the lane survives the clip"
        );

        // The same clip, one triangle of the strip at a time, joined in the order of the mesh.
        let mut piecewise = MeshData::new(
            "markings_main",
            "markings",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        for tri in paint.indices.as_chunks::<3>().0 {
            let mut one = MeshData::new(
                "markings_main",
                "markings",
                SurfaceKind::Road,
                MeshMaterial::Markings,
                false,
            );
            one.vertices = tri.iter().map(|&i| paint.vertices[i as usize]).collect();
            one.indices = vec![0, 1, 2];
            surface.clip_mesh(&mut one, &plan, &paved, MARKING_LIFT_M);
            let base = piecewise.vertices.len() as u32;
            piecewise.vertices.extend_from_slice(&one.vertices);
            piecewise.indices.extend(one.indices.iter().map(|i| i + base));
        }
        assert_eq!(whole.vertices, piecewise.vertices);
        assert_eq!(whole.indices, piecewise.indices);
    }

    /// The overlays of a chunk are clipped at the same time and land in the order of the chunk; the
    /// mesh the surface leaves empty goes, and the rest of the chunk is left alone.
    #[test]
    fn the_overlays_of_a_chunk_are_clipped_in_the_order_of_the_chunk() {
        let (plan, paved, surface) = lane_surface();
        let mut ground = MeshData::new(
            "1GRASS_tile_0_0",
            "grass",
            SurfaceKind::Grass,
            MeshMaterial::Grass,
            true,
        );
        let corner = |x: f32, z: f32| Vertex {
            pos: [x, 0.0, z],
            normal: [0.0, 1.0, 0.0],
            uv: [0.0, 0.0],
        };
        ground.push_tri(corner(10.0, 10.0), corner(20.0, 10.0), corner(20.0, 20.0));
        let ground_before = (ground.vertices.clone(), ground.indices.clone());
        let paint = paint_along("markings_main", 0.0, 32.0, 52.0);
        let decals = paint_along("decals_main", 1.0, 32.0, 52.0);
        let mut scene = GeneratedScene {
            chunks: vec![crate::mesh_gen::GeneratedChunk {
                cell_x: 0,
                cell_z: 0,
                origin: [0.0, 0.0, 0.0],
                meshes: vec![
                    ground,
                    paint.clone(),
                    // Off the carriageway: the clip leaves nothing of it and it goes.
                    paint_along("markings_far", 20.0, 32.0, 52.0),
                    decals.clone(),
                ],
            }],
            ai_fast_lane: Vec::new(),
            tv_cameras: Vec::new(),
            water: None,
        };
        clip_markings_to_surface(&surface, &plan, &paved, &mut scene);

        let names: Vec<&str> = scene.chunks[0]
            .meshes
            .iter()
            .map(|m| m.name.as_str())
            .collect();
        assert_eq!(names, ["1GRASS_tile_0_0", "markings_main", "decals_main"]);
        let (vertices, indices) = (&scene.chunks[0].meshes[0].vertices, &scene.chunks[0].meshes[0].indices);
        assert_eq!((vertices, indices), (&ground_before.0, &ground_before.1));

        // Each overlay is its own mesh's clip, with the lift of its layer.
        for (mesh, source, lift) in [
            (&scene.chunks[0].meshes[1], paint, MARKING_LIFT_M),
            (&scene.chunks[0].meshes[2], decals, DECAL_LIFT_M),
        ] {
            let mut alone = source;
            surface.clip_mesh(&mut alone, &plan, &paved, lift);
            assert_eq!(mesh.vertices, alone.vertices);
            assert_eq!(mesh.indices, alone.indices);
        }
    }

    fn way(points: &[[f64; 2]], material: MeshMaterial) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: vec![5.0; points.len()],
            footpath: false,
            kind: crate::types::HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    /// Two neighbouring tiles share every vertex of their common border, at the same height:
    /// no crack can open between them.
    #[test]
    fn neighbouring_tiles_share_their_border() {
        let ways = [
            way(&[[-30.0, 7.0], [130.0, 41.0]], MeshMaterial::Asphalt),
            way(&[[40.0, -30.0], [61.0, 120.0]], MeshMaterial::Dirt),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |x: f64, z: f64| 0.03 * x + 0.02 * z;
        let tile = |c| {
            core_tile(&plan, &ways, &ground, c, 50.0, &MeshConfig::default(), &HeightConfig::default())
        };
        let (a, b) = (tile((0, 0)), tile((1, 0)));
        let border = |t: &CoreTile| -> Vec<(i64, i64, i64)> {
            let mut v: Vec<_> = t
                .mesh
                .vertices
                .iter()
                .zip(&t.heights)
                .filter(|(p, _)| (p[0] - 50.0).abs() < 1e-9)
                .map(|(p, h)| ((p[0] * 1e6) as i64, (p[1] * 1e6) as i64, (h * 1e6).round() as i64))
                .collect();
            v.sort();
            v
        };
        let (ba, bb) = (border(&a), border(&b));
        assert!(ba.len() > 5, "{} border vertices", ba.len());
        assert_eq!(ba, bb);
    }

    /// Far from the origin, where the clipping is a few millimetres off, a road crossing a tile
    /// edge is road right up to the edge on both tiles: no thin strip of ground along it.
    #[test]
    fn no_ground_sliver_where_a_road_crosses_a_tile_edge() {
        let (a, b) = ([2806.25, -58.5], [3047.75, 61.3]);
        let ways = [way(&[a, b], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 100.0;
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dz * dz).sqrt();
        for cell in [(14, -1), (14, 0)] {
            let tile = core_tile(&plan, &ways, &ground, cell, 200.0, &MeshConfig::default(), &HeightConfig::default());
            for (t, tri) in tile.mesh.triangles.iter().enumerate() {
                let [p, q, r] = tri.map(|i| tile.mesh.vertices[i as usize]);
                let c = [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0];
                let lateral = ((c[0] - a[0]) * -dz + (c[1] - a[1]) * dx).abs() / len;
                let along = ((c[0] - a[0]) * dx + (c[1] - a[1]) * dz) / len;
                // Away from the round ends, within the carriageway.
                if lateral < 2.5 && along > 5.0 && along < len - 5.0 {
                    assert_eq!(
                        tile.mesh.classes[t],
                        Some(SurfaceClass::Carriageway),
                        "tile {cell:?}: triangle at {c:?}, {lateral:.2} m from the centreline"
                    );
                }
            }
        }
    }

    /// Along a straight, level road the surface a wheel rolls on is smooth (second differences
    /// every 0.5 m stay at millimetres) and keeps its crown: triangles from one edge to the other
    /// would flatten the middle 6 cm low.
    #[test]
    fn a_street_on_a_terrace_above_the_route_meets_it_with_a_wall_not_a_ramp() {
        // A route along x at 5 m and a street on a terrace 4 m above it whose end reaches the
        // route's edge without a junction (only steps join them in the real village). The plan
        // joins their asphalt; the face between the two levels must come out as a stone wall,
        // and no road triangle may stand up like a wall.
        let route = way(&[[0.0, 25.0], [50.0, 25.0]], MeshMaterial::Asphalt);
        let mut street = way(&[[25.0, 47.0], [25.0, 31.0]], MeshMaterial::Asphalt);
        street.heights = vec![9.0; 2];
        let ways = [route, street];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, z: f64| if z > 30.0 { 9.0 } else { 5.0 };
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 50.0, &MeshConfig::default(), &HeightConfig::default());
        for mesh in tile.meshes.iter().filter(|m| m.name.starts_with("1ROAD_")) {
            for t in mesh.indices.chunks(3) {
                let p = [0, 1, 2].map(|k| mesh.vertices[t[k] as usize].pos);
                assert!(!is_step(p), "{} has a road triangle standing up: {p:?}", mesh.name);
            }
        }
        let step = tile
            .meshes
            .iter()
            .find(|m| m.name.starts_with("1WALL_core_step_"))
            .expect("the face between the two levels is a wall");
        assert!(step.is_physics && step.material == "stone");
    }

    /// Two legs of a hairpin run a few metres apart at different heights without ever meeting:
    /// each keeps its full carriageway, the step stands between the bands and not on either, and
    /// where the bands overlap with no strip between them the route still has road under its line.
    #[test]
    fn two_close_legs_at_different_heights_each_keep_their_carriageway() {
        // A U: a lower leg at 5 m out along x, a turn at the far end, and an upper leg at 9 m
        // back along x, 9 m to its side. At 6 m of carriageway and 1 m of shoulder the paved bands
        // are 8 m wide: between the straight legs there is a strip of ground for the retaining
        // face, and the corner of the turn is where the two levels stand closest in plan.
        let mut lower = way(&[[-30.0, 20.0], [60.0, 20.0]], MeshMaterial::Asphalt);
        lower.on_route = true;
        let mut turn = way(&[[60.0, 20.0], [69.0, 24.5]], MeshMaterial::Asphalt);
        turn.heights = vec![7.0, 7.0];
        let mut upper = way(&[[69.0, 29.0], [-30.0, 29.0]], MeshMaterial::Asphalt);
        upper.heights = vec![9.0, 9.0];
        let ways = [lower, turn, upper];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 5.0;
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 100.0, &MeshConfig::default(), &HeightConfig::default());
        let paved = PavedSurface::new(std::slice::from_ref(&tile));
        // Every metre of the route's centreline has drivable asphalt under it, flat: no wall,
        // no ramp. The upper leg is not the route here, and where the bands leave it no strip
        // the route's plane takes its edge row — the wall falls on the upper leg, as it should.
        for x in (2..58).step_by(2) {
            let y = paved
                .height_at(x as f64, 20.0)
                .unwrap_or_else(|| panic!("no road under the route at x={x}"));
            assert!(
                (y - 5.0).abs() < 0.30,
                "road under the route at x={x} is at {y:.2}, want 5"
            );
        }
        // And no step triangle stands on the route's centreline along the straight legs: the
        // retaining face belongs between the bands, and where the route's plane has taken the
        // upper leg's edge row the face lies on that leg, never under the driven line. A triangle
        // that runs along the tile edge is the border the neighbouring tile shares, and the turn's
        // corner is where the bands overlap in plan: neither is the face between the legs.
        let step = tile
            .meshes
            .iter()
            .find(|m| m.name.starts_with("1WALL_core_step_"))
            .expect("the face between the levels is a wall");
        for t in step.indices.chunks(3) {
            let p = [0, 1, 2].map(|k| step.vertices[t[k] as usize].pos);
            if p.iter().any(|q| q[0] <= 2.0 || q[0] >= 98.0 || q[0] >= 48.0) {
                continue;
            }
            for q in &p {
                assert!(
                    (q[2] - 20.0).abs() > 0.6,
                    "step vertex {q:?} sits on the route's centreline"
                );
            }
        }

        // With the centrelines 5 m apart there is no strip between the bands: the route keeps its
        // asphalt under its line and the wall falls on the other leg.
        let mut lower = way(&[[-30.0, 20.0], [60.0, 20.0]], MeshMaterial::Asphalt);
        lower.on_route = true;
        let mut turn = way(&[[60.0, 20.0], [65.0, 22.5]], MeshMaterial::Asphalt);
        turn.heights = vec![7.0, 7.0];
        let mut upper = way(&[[65.0, 25.0], [-30.0, 25.0]], MeshMaterial::Asphalt);
        upper.heights = vec![9.0, 9.0];
        let ways = [lower, turn, upper];
        let plan = build_plan(&ways, &PlanConfig::default());
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 100.0, &MeshConfig::default(), &HeightConfig::default());
        let paved = PavedSurface::new(std::slice::from_ref(&tile));
        for x in (2..58).step_by(2) {
            let y = paved
                .height_at(x as f64, 20.0)
                .unwrap_or_else(|| panic!("no road under the route at x={x}"));
            assert!(
                (y - 5.0).abs() < 0.30,
                "road under the route at x={x} is at {y:.2}, want 5"
            );
        }

        // The same U with the route on the upper leg (9 m) and the lower leg off it: the driven
        // line keeps its asphalt along the whole leg.
        let lower = way(&[[-30.0, 20.0], [60.0, 20.0]], MeshMaterial::Asphalt);
        let mut turn = way(&[[60.0, 20.0], [69.0, 24.5]], MeshMaterial::Asphalt);
        turn.heights = vec![7.0, 7.0];
        let mut upper = way(&[[69.0, 29.0], [-30.0, 29.0]], MeshMaterial::Asphalt);
        upper.on_route = true;
        upper.heights = vec![9.0, 9.0];
        let ways = [lower, turn, upper];
        let plan = build_plan(&ways, &PlanConfig::default());
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 100.0, &MeshConfig::default(), &HeightConfig::default());
        let paved = PavedSurface::new(std::slice::from_ref(&tile));
        for x in (6..58).step_by(2) {
            let y = paved
                .height_at(x as f64, 29.0)
                .unwrap_or_else(|| panic!("no road under the route at x={x}"));
            assert!(
                (y - 9.0).abs() < 0.30,
                "road under the route at x={x} is at {y:.2}, want 9"
            );
        }
    }

    #[test]
    fn a_straight_road_is_smooth_and_crowned() {
        let ways = [way(&[[-30.0, 21.3], [130.0, 27.9]], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 50.0, &MeshConfig::default(), &HeightConfig::default());
        let paved = PavedSurface::new(std::slice::from_ref(&tile));
        let (dx, dz) = (160.0f64, 6.6f64);
        let len = (dx * dx + dz * dz).sqrt();
        let (tx, tz) = (dx / len, dz / len);
        for lateral in [-2.5, -1.5, -0.5, 0.5, 1.5, 2.5] {
            let at = |s: f64| {
                let x = -30.0 + tx * s - tz * lateral;
                let z = 21.3 + tz * s + tx * lateral;
                paved.height_at(x, z)
            };
            let hs: Vec<f64> = (0..80).filter_map(|k| at(35.0 + k as f64 * 0.5)).collect();
            assert!(hs.len() > 70, "lateral {lateral}: only {} samples on the road", hs.len());
            let worst = hs
                .windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).abs())
                .fold(0.0, f64::max);
            assert!(worst < 0.005, "lateral {lateral}: washboard {worst:.4} m");
            // And the crown is there: 2 % down from the centreline to each side.
            let want = 5.0 - 0.02 * f64::abs(lateral);
            let mean = hs.iter().sum::<f64>() / hs.len() as f64;
            assert!((mean - want).abs() < 0.005, "lateral {lateral}: {mean:.3} m, crown wants {want:.3} m");
        }
    }

    /// The shoulder is asphalt: the same `ROAD` surface as the lanes, so the car brakes on it and
    /// two tracks of the same road measure the same width of tarmac, and its own mesh so it still
    /// reads apart from the lanes.
    #[test]
    fn the_shoulder_is_paved_and_keeps_its_own_mesh() {
        let ways = [way(&[[-30.0, 21.3], [130.0, 21.3]], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let tile = core_tile(
            &plan,
            &ways,
            &ground,
            (0, 0),
            50.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
        );
        let shoulder = tile
            .meshes
            .iter()
            .find(|m| m.name.starts_with("1ROAD_core_shoulder_"))
            .expect("el arcén tiene su propia malla");
        assert_eq!(shoulder.surface_kind, SurfaceKind::Road, "el arcén es firme");
        assert!(shoulder.is_physics, "el coche rueda por el arcén");
        assert_eq!(shoulder.mesh_material, MeshMaterial::AsphaltWorn);
        // The band is outside the lanes and inside the edge of the asphalt: the way is 6 m of
        // carriageway with 1 m of shoulder on each side.
        let mut lateral: Vec<f64> = shoulder
            .indices
            .chunks_exact(3)
            .map(|tri| {
                let c = tri
                    .iter()
                    .map(|&i| shoulder.vertices[i as usize].pos)
                    .fold([0.0f64; 3], |mut acc, p| {
                        acc[0] += f64::from(p[0]) / 3.0;
                        acc[2] += f64::from(p[2]) / 3.0;
                        acc
                    });
                (c[2] - 21.3).abs()
            })
            .collect();
        lateral.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mid = lateral[lateral.len() / 2];
        assert!(
            (mid - 3.5).abs() < 0.25,
            "el arcén va de 3 a 4 m del eje; mediana medida: {mid:.2} m"
        );
    }

    /// The ground keeps the old tile name and UVs from 0 to 1, the road gets its look, and every
    /// triangle faces up.
    #[test]
    fn tile_meshes_are_named_dressed_and_face_up() {
        let ways = [
            way(&[[-30.0, 20.0], [130.0, 20.0]], MeshMaterial::Asphalt),
            way(&[[25.0, 20.0], [25.0, 120.0]], MeshMaterial::Dirt),
        ];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 50.0, &MeshConfig::default(), &HeightConfig::default());
        let names: Vec<&str> = tile.meshes.iter().map(|m| m.name.as_str()).collect();
        // The road crosses this tile, so its ground is cut into the four photo slots.
        for sub_y in 0..2 {
            for sub_x in 0..2 {
                let slot = format!("1GRASS_tile_0_0_s{sub_x}_{sub_y}");
                assert!(names.contains(&slot.as_str()), "{names:?}");
            }
        }
        assert!(names.contains(&"1ROAD_core_asphalt_0_0"), "{names:?}");
        assert!(names.contains(&"1DIRT_core_dirt_0_0"), "{names:?}");
        for m in &tile.meshes {
            for tri in m.indices.as_chunks::<3>().0 {
                let p = tri.map(|i| m.vertices[i as usize].pos);
                let u = [p[1][0] - p[0][0], p[1][2] - p[0][2]];
                let v = [p[2][0] - p[0][0], p[2][2] - p[0][2]];
                assert!(u[1] * v[0] - u[0] * v[1] >= 0.0, "{} has a triangle facing down", m.name);
            }
            if m.name.starts_with("1GRASS_tile_") {
                for v in &m.vertices {
                    assert!((0.0..=1.0).contains(&v.uv[0]) && (0.0..=1.0).contains(&v.uv[1]));
                }
            }
        }
        // The paved surface answers on the road and not off it.
        let paved = PavedSurface::new(std::slice::from_ref(&tile));
        assert!(paved.height_at(10.0, 20.0).is_some());
        assert!(paved.height_at(10.0, 40.0).is_none());
    }

    /// A cutting in stone: the road runs along `z = 20` at 5 m with the hillside climbing at
    /// `slope` m/m from its centreline, so the verge is a face of `slope × 6.5` m held back to the
    /// road. Returns the tile and the meshes that carry the face and its skin.
    fn cut_tile(
        slope: f64,
        kind: crate::types::HighwayKind,
        zones: &RockZones,
    ) -> (CoreTile, Vec<String>) {
        let mut route = way(&[[-30.0, 20.0], [130.0, 20.0]], MeshMaterial::Asphalt);
        route.kind = kind;
        let ways = [route];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = move |_: f64, z: f64| 5.0 + slope * (z - 20.0).max(0.0);
        let tile = core_tile_with_paving_and_rock(
            &plan,
            &ways,
            &[],
            &ground,
            (0, 0),
            50.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
            &|_, _| false,
            None,
            zones,
        );
        let mut names: Vec<String> = tile.meshes.iter().map(|m| m.name.clone()).collect();
        names.sort();
        (tile, names)
    }

    #[test]
    fn a_steep_cut_beside_the_route_is_drawn_as_stone() {
        let (tile, names) = cut_tile(1.0, crate::types::HighwayKind::Secondary, &RockZones::default());
        assert!(
            names.iter().any(|n| n == "1GRASS_core_rock_0_0"),
            "un desmonte de seis metros y medio es roca: {names:?}"
        );
        let rock = tile
            .meshes
            .iter()
            .find(|m| m.name == "1GRASS_core_rock_0_0")
            .expect("rock face");
        // The physics is the one of the ground it came from: `1GRASS_` prefix, grass surface.
        assert_eq!(rock.surface_kind, SurfaceKind::Grass);
        assert_eq!(rock.mesh_material, MeshMaterial::Rock);
        assert!(rock.is_physics, "la cara sigue siendo el suelo que pisa el coche");
        // And its vertices are the ones of the tile's ground, not moved a millimetre.
        let surface: std::collections::HashSet<[i64; 3]> = tile
            .mesh
            .vertices
            .iter()
            .zip(&tile.heights)
            .map(|(p, h)| {
                [
                    (p[0] * 1024.0).round() as i64,
                    (*h * 1024.0).round() as i64,
                    (p[1] * 1024.0).round() as i64,
                ]
            })
            .collect();
        for v in &rock.vertices {
            let key = [
                (f64::from(v.pos[0]) * 1024.0).round() as i64,
                (f64::from(v.pos[1]) * 1024.0).round() as i64,
                (f64::from(v.pos[2]) * 1024.0).round() as i64,
            ];
            assert!(surface.contains(&key), "un vértice fuera del suelo: {key:?}");
        }
        // La textura va medida en altura: una V por cada 5 m de cara, nunca estirada.
        let tile_m = f64::from(MeshMaterial::Rock.uv_tile_m());
        for v in &rock.vertices {
            let v_want = -f64::from(v.pos[1]) / tile_m;
            assert!(
                (f64::from(v.uv[1]) - v_want).abs() < 1e-3,
                "la V de la cara no es su altura: {} contra {v_want:.3}",
                v.uv[1]
            );
        }
        // And along it: one metre of the picture is never spread over less than none nor wound
        // over more than one of ground.
        for t in rock.indices.as_chunks::<3>().0 {
            for k in 0..3 {
                let a = &rock.vertices[t[k] as usize];
                let b = &rock.vertices[t[(k + 1) % 3] as usize];
                let along = f64::from((a.uv[0] - b.uv[0]).abs()) * tile_m;
                let plan = f64::from((a.pos[0] - b.pos[0]).hypot(a.pos[2] - b.pos[2]));
                assert!(along <= plan + 0.01, "u corre {along:.2} m en {plan:.2} m de cara");
            }
        }
    }

    #[test]
    fn the_skin_of_the_cut_is_visual_only_and_stands_proud_of_the_face() {
        let (tile, names) = cut_tile(1.0, crate::types::HighwayKind::Secondary, &RockZones::default());
        assert!(names.iter().any(|n| n == "ROCK_skin_0_0"), "{names:?}");
        let skin = tile
            .meshes
            .iter()
            .find(|m| m.name == "ROCK_skin_0_0")
            .expect("skin");
        let rock = tile
            .meshes
            .iter()
            .find(|m| m.name == "1GRASS_core_rock_0_0")
            .expect("rock face");
        assert!(!skin.is_physics, "el pellejo es decoración");
        assert!(
            !skin.name.starts_with(|c: char| c.is_ascii_digit()),
            "un nombre que empieza por dígito y una clave de superficie es colisión"
        );
        assert!(!skin.vertices.is_empty() && !skin.indices.is_empty());
        assert!(skin.indices.iter().all(|&i| (i as usize) < skin.vertices.len()));
        // The skin stands proud of the face, or three centimetres under it where the stone ends.
        let mut nearest = f32::MAX;
        for v in &skin.vertices {
            assert!(v.normal[1] > 0.0, "el pellejo tiene que mirar arriba");
            for q in &rock.vertices {
                let d = ((v.pos[0] - q.pos[0]).squared()
                    + (v.pos[1] - q.pos[1]).squared()
                    + (v.pos[2] - q.pos[2]).squared())
                .sqrt();
                nearest = nearest.min(d);
            }
        }
        assert!(
            nearest >= 0.025,
            "el pellejo se pega a la cara física: {nearest:.3} m"
        );
        // And it carries real relief: the physical face brings one row of vertices per border,
        // the skin splits it into half metre pieces so the beds show.
        assert!(
            skin.vertices.len() > rock.vertices.len(),
            "el pellejo tiene que subdividir la cara: {} contra {}",
            skin.vertices.len(),
            rock.vertices.len()
        );
    }

    #[test]
    fn a_fill_is_never_stone() {
        // The ground falls away from the road: an embankment, earth.
        let mut route = way(&[[-30.0, 20.0], [130.0, 20.0]], MeshMaterial::Asphalt);
        route.kind = crate::types::HighwayKind::Secondary;
        let ways = [route];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, z: f64| 5.0 - 0.6 * (z - 20.0).max(0.0);
        let tile = core_tile_with_paving_and_rock(
            &plan,
            &ways,
            &[],
            &ground,
            (0, 0),
            50.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
            &|_, _| false,
            None,
            &RockZones::default(),
        );
        let names: Vec<&str> = tile.meshes.iter().map(|m| m.name.as_str()).collect();
        assert!(
            !names.iter().any(|n| n.contains("rock")),
            "un terraplén no es roca: {names:?}"
        );
    }

    #[test]
    fn a_shallow_cut_is_earth() {
        // A 15 % hillside: the cut the road asks for does not reach a metre, and the face of
        // the profile beside the shoulder, even at 45 degrees, is earth.
        let (_, names) = cut_tile(0.15, crate::types::HighwayKind::Secondary, &RockZones::default());
        assert!(
            !names.iter().any(|n| n.contains("rock")),
            "un desmonte de menos de metro y medio no es roca: {names:?}"
        );
    }

    #[test]
    fn a_town_keeps_its_earth() {
        let (_, names) = cut_tile(1.0, crate::types::HighwayKind::Residential, &RockZones::default());
        assert!(
            !names.iter().any(|n| n.contains("rock")),
            "en el pueblo el desmonte no es un risco: {names:?}"
        );
    }

    #[test]
    fn a_mapped_outcrop_is_stone_where_the_plain_cut_is_earth() {
        let zones = RockZones::new(vec![vec![
            crate::types::Point2::new(-40.0, 0.0),
            crate::types::Point2::new(140.0, 0.0),
            crate::types::Point2::new(140.0, 60.0),
            crate::types::Point2::new(-40.0, 60.0),
        ]]);
        let (_, plain) = cut_tile(0.15, crate::types::HighwayKind::Secondary, &RockZones::default());
        assert!(
            !plain.iter().any(|n| n.contains("rock")),
            "sin el mapa esa cara de menos de un metro es tierra: {plain:?}"
        );
        let (_, mapped) = cut_tile(0.15, crate::types::HighwayKind::Secondary, &zones);
        assert!(
            mapped.iter().any(|n| n == "1GRASS_core_rock_0_0"),
            "el mapa dice roca viva y la cara está a 45°: {mapped:?}"
        );
    }

    /// The guard rails of the triangulation and the rock of a cutting meet in the same tile: the
    /// borders of the plan still cut it (the road comes out as its own mesh), the face is still
    /// painted, and the tile ends on the whole border set instead of a fallback, so the journal
    /// has nothing to report about it.
    #[test]
    fn a_rock_tile_goes_through_the_reporting_triangulation_whole() {
        let (tile, names) = cut_tile(1.0, crate::types::HighwayKind::Secondary, &RockZones::default());
        assert!(names.iter().any(|n| n == "1GRASS_core_rock_0_0"), "{names:?}");
        assert!(
            names.iter().any(|n| n == "1ROAD_core_asphalt_0_0"),
            "los bordes del plan siguen partiendo la loseta: {names:?}"
        );
        assert!(
            tile.report.fallback.is_none() && tile.report.panic.is_none(),
            "{:?}",
            tile.report
        );
        assert!(tile.mesh.triangles.len() > 2, "{:?}", tile.report);
    }

    #[test]
    fn the_border_between_two_looks_is_a_clean_line_along_the_route() {        // An asphalt route along z = 20 (paved half width 4 m) and a dirt street off it.
        let mut route = way(&[[-30.0, 20.0], [130.0, 20.0]], MeshMaterial::Asphalt);
        route.on_route = true;
        let ways = [route, way(&[[25.0, 20.0], [25.0, 120.0]], MeshMaterial::Dirt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        assert_eq!(plan.looks.len(), 2);
        assert!(!look_borders(&plan).is_empty());
        let ground = |_: f64, _: f64| 0.0;
        let tile = core_tile(&plan, &ways, &ground, (0, 0), 50.0, &MeshConfig::default(), &HeightConfig::default());
        let dirt = tile.meshes.iter().find(|m| m.name == "1DIRT_core_dirt_0_0").expect("dirt");
        let asphalt = tile.meshes.iter().find(|m| m.name == "1ROAD_core_asphalt_0_0").expect("asphalt");
        // No dirt on the route's paved width: every corner of every dirt triangle is past it.
        for v in &dirt.vertices {
            // A few snap steps of slack: the border points sit on the 1/128 m grid.
            assert!(v.pos[2] >= 24.0 - 0.05, "dirt on the route at {:?}", v.pos);
        }
        // And no asphalt up the street, past the rounded corners of the junction.
        for v in &asphalt.vertices {
            let up_the_street = v.pos[2] > 24.0 + 0.05 && (f64::from(v.pos[0]) - 25.0).abs() < 3.9;
            assert!(!up_the_street, "asphalt up the street at {:?}", v.pos);
        }
    }

    /// The gravel bed of a dry channel leaves the grass tile and gets its own `1GRAVEL_` mesh,
    /// with the gravel texture in world metres instead of the photo of the tile.
    #[test]
    fn a_dry_channel_hands_its_gravel_bed_to_a_gravel_mesh() {
        use crate::types::{Point2 as P2, WaterInput, WaterwayInput, WaterwayKind};
        use crate::water::WaterPlan;

        let ways = [way(&[[-30.0, 20.0], [130.0, 20.0]], MeshMaterial::Asphalt)];
        let surface = build_plan(&ways, &PlanConfig::default());
        let channel_x = 100.0;
        let water = WaterPlan::build(
            &WaterInput {
                waterways: vec![WaterwayInput {
                    id: 5,
                    kind: WaterwayKind::Stream,
                    width_m: Some(1.2),
                    ditch: false,
                    dry: true,
                    points: vec![P2::new(channel_x, 40.0), P2::new(channel_x, 170.0)],
                }],
                lakes: Vec::new(),
            },
            &|_: f64, _: f64| 0.0,
        );
        let lines = water.channel_lines();
        let ground = |x: f64, z: f64| water.carve(x, z, 0.0);
        let tile = core_tile_with_lines_and_beds(
            &surface,
            &ways,
            &lines,
            &ground,
            (0, 0),
            200.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
            &|x, z| water.gravel_bed_at(x, z),
        );

        let bed = tile
            .meshes
            .iter()
            .find(|m| m.name == "1GRAVEL_tile_0_0")
            .expect("the dry bed needs a gravel mesh");
        assert_eq!(bed.mesh_material, MeshMaterial::Gravel);
        assert_eq!(bed.surface_kind, SurfaceKind::Gravel);
        assert!(bed.is_physics);
        assert!(!bed.indices.is_empty(), "the gravel mesh came out empty");
        let tile_m = f64::from(MeshMaterial::Gravel.uv_tile_m());
        for tri in bed.indices.as_chunks::<3>().0 {
            let p = tri.map(|i| bed.vertices[i as usize].pos);
            let centre_x = (p[0][0] + p[1][0] + p[2][0]) / 3.0;
            assert!(
                (f64::from(centre_x) - channel_x).abs() <= 0.32,
                "a gravel triangle {:.2} m from the axis, outside the flat bed",
                f64::from(centre_x) - channel_x
            );
            // The ground there is the dug bed, not the field.
            let centre_z = (p[0][2] + p[1][2] + p[2][2]) / 3.0;
            let dug = water.carve(f64::from(centre_x), f64::from(centre_z), 0.0);
            assert!(
                dug <= -0.60,
                "the gravel bed is not dug: {dug:.2} m at ({centre_x:.1}, {centre_z:.1})"
            );
        }
        for v in &bed.vertices {
            assert!(
                (f64::from(v.uv[0]) - f64::from(v.pos[0]) / tile_m).abs() < 1e-3,
                "the gravel UV has to repeat in world metres: {:?} / {:?}",
                v.uv,
                v.pos
            );
        }
        let grass: Vec<&MeshData> = tile
            .meshes
            .iter()
            .filter(|m| m.name.starts_with("1GRASS_tile_0_0"))
            .collect();
        assert!(!grass.is_empty(), "the rest of the tile is still grass");
        for piece in grass {
            for tri in piece.indices.as_chunks::<3>().0 {
                let p = tri.map(|i| piece.vertices[i as usize].pos);
                let centre_x = f64::from((p[0][0] + p[1][0] + p[2][0]) / 3.0) - channel_x;
                let centre_z = f64::from((p[0][2] + p[1][2] + p[2][2]) / 3.0);
                assert!(
                    centre_x.abs() > 0.30 || !(40.0..=170.0).contains(&centre_z),
                    "grass over the gravel bed at ({centre_x:.2}, {centre_z:.1})"
                );
            }
        }
    }

    /// Cutting the ground of a tile into photo slots neither loses nor duplicates ground: the
    /// triangles the border crosses are clipped, and each piece gets the UV of its own slot.
    #[test]
    fn the_ground_of_a_tile_is_clipped_into_photo_slots_without_losing_area() {
        let ways = [way(&[[10.0, 10.0], [20.0, 10.0]], MeshMaterial::Asphalt)];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_: f64, _: f64| 0.0;
        // Far from the road: the core hands the tile back in one piece.
        let cell = (3, 3);
        let cell_size_m = 50.0;
        let tile = core_tile(
            &plan,
            &ways,
            &ground,
            cell,
            cell_size_m,
            &MeshConfig::default(),
            &HeightConfig::default(),
        );
        let whole = tile
            .meshes
            .iter()
            .find(|m| m.name == "1GRASS_tile_3_3")
            .expect("a tile away from the road keeps the whole cell");
        let bounds = [150.0, 150.0, 200.0, 200.0];
        let area = |mesh: &MeshData| -> f64 {
            mesh.indices
                .as_chunks::<3>()
                .0
                .iter()
                .map(|tri| {
                    let p = tri.map(|i| mesh.vertices[i as usize].pos);
                    let u = [p[1][0] - p[0][0], p[1][2] - p[0][2]];
                    let w = [p[2][0] - p[0][0], p[2][2] - p[0][2]];
                    f64::from((u[0] * w[1] - u[1] * w[0]).abs()) / 2.0
                })
                .sum()
        };
        let whole_area = area(whole);
        let pieces = split_ground_tile_for_photo(whole, bounds, 2);
        assert_eq!(pieces.len(), 4, "one piece per slot");
        let mut split_area = 0.0;
        for piece in &pieces {
            let (sub_x, sub_y) = match piece.name.rsplit_once("_s") {
                Some((_, tail)) => {
                    let (x, y) = tail.split_once('_').expect("slot index");
                    (x.parse::<f64>().expect("sub_x"), y.parse::<f64>().expect("sub_y"))
                }
                None => panic!("{} has no slot suffix", piece.name),
            };
            let (bx0, bz0) = (bounds[0] + sub_x * 25.0, bounds[1] + sub_y * 25.0);
            for v in &piece.vertices {
                let (x, z) = (f64::from(v.pos[0]), f64::from(v.pos[2]));
                assert!(
                    x >= bx0 - 0.01 && x <= bx0 + 25.01 && z >= bz0 - 0.01 && z <= bz0 + 25.01,
                    "{} has a vertex outside its slot: {x:.2}, {z:.2}",
                    piece.name
                );
                let want = [
                    ((x - bx0) / 25.0).clamp(0.0, 1.0) as f32,
                    ((z - bz0) / 25.0).clamp(0.0, 1.0) as f32,
                ];
                assert!(
                    (v.uv[0] - want[0]).abs() < 1e-3 && (v.uv[1] - want[1]).abs() < 1e-3,
                    "{}: UV {:?} is not the slot's {want:?}",
                    piece.name,
                    v.uv
                );
            }
            split_area += area(piece);
        }
        assert!(
            (split_area - whole_area).abs() < whole_area * 1e-3,
            "the split covers {split_area:.1} m² of {whole_area:.1} m²"
        );
    }

    /// The end of a deck, where the paving of the approach stops: the plan has nothing on the far
    /// side of that edge, so the face that closes the bridge down to the valley is the one built
    /// for a deck edge with a single triangle. Without it the slab ends over the drop and the car
    /// that leaves the road there drives off a cliff.
    #[test]
    fn the_end_of_a_deck_closes_with_a_face_down_to_the_valley() {
        // Plan (x, z): un tablero de 10 x 6 m que acaba en x = 0, con el terreno del terraplén a
        // sus otros tres lados y el barranco al oeste.
        let vertices: Vec<[f64; 2]> = vec![
            [0.0, -3.0],
            [0.0, 3.0],
            [10.0, 3.0],
            [10.0, -3.0],
            [0.0, 9.0],
            [10.0, 9.0],
            [10.0, -9.0],
            [0.0, -9.0],
            [16.0, 3.0],
            [16.0, -3.0],
        ];
        let mut mesh = PlanMesh {
            vertices,
            triangles: Vec::new(),
            classes: Vec::new(),
        };
        let mut add = |tri: [u32; 3], class: Option<SurfaceClass>| {
            mesh.triangles.push(tri);
            mesh.classes.push(class);
        };
        add([0, 1, 2], Some(SurfaceClass::Deck));
        add([0, 2, 3], Some(SurfaceClass::Deck));
        add([1, 4, 5], None);
        add([1, 5, 2], None);
        add([0, 7, 6], None);
        add([0, 6, 3], None);
        add([3, 2, 8], None);
        add([3, 8, 9], None);
        // La calzada y el terraplén a su altura; el cauce, ocho metros más abajo.
        let positions: Vec<[f32; 3]> = mesh
            .vertices
            .iter()
            .map(|p| [p[0] as f32, 12.0, p[1] as f32])
            .collect();
        let ground = |_: f64, _: f64| 4.0;
        let ends = |bounds: [f64; 4]| {
            let wall = abutment_walls(&mesh, &positions, &ground, None, (0, 0), bounds)?;
            // La cara de cabeza es la única cuyos cuatro vértices están en el borde del tablero: es
            // la que cierra el puente por su extremo, de arriba abajo.
            let n = wall
                .vertices
                .chunks_exact(4)
                .filter(|q| q.iter().all(|v| v.pos[0].abs() < 1e-3))
                .inspect(|q| {
                    let top = q.iter().filter(|v| (v.pos[1] - 12.0).abs() < 1e-3).count();
                    let bottom = q.iter().filter(|v| (v.pos[1] - 4.0).abs() < 1e-3).count();
                    assert_eq!(
                        (top, bottom),
                        (2, 2),
                        "la cara va del firme al fondo del barranco: {q:?}"
                    );
                })
                .count();
            Some(n)
        };
        assert_eq!(
            ends([-20.0, -20.0, 20.0, 20.0]),
            Some(1),
            "el extremo del tablero se cierra con una cara"
        );
        // El corte de la loseta no es un estribo: ahí el tablero sigue en la loseta de al lado.
        assert_eq!(
            ends([-20.0, -20.0, 0.0, 20.0]),
            Some(0),
            "en el borde de la loseta no se levanta ninguna cara"
        );
    }

    /// A deck that ends in the air — the paving of the approach cut back to the abutment line —
    /// closes with its face down to the bed of the valley, and it does it in the core's own tile:
    /// there is no triangle on the far side of that edge for a step to be built between.
    #[test]
    fn the_core_closes_the_end_of_a_deck_with_its_abutment() {
        // El tablero va de x = 100 a x = 220, dentro de la loseta de 600 m que empieza en el
        // origen, y cruza un cauce seis metros por debajo del suelo.
        let mut bridge = way(&[[100.0, 300.0], [220.0, 300.0]], MeshMaterial::Asphalt);
        bridge.bridge = true;
        let ways = [bridge];
        let plan = build_plan(&ways, &PlanConfig::default());
        let ground = |_x: f64, z: f64| if (z - 300.0).abs() < 40.0 { -6.0 } else { 0.0 };
        let tile = core_tile(
            &plan,
            &ways,
            &ground,
            (0, 0),
            600.0,
            &MeshConfig::default(),
            &HeightConfig::default(),
        );
        let wall = tile
            .meshes
            .iter()
            .find(|m| m.name.starts_with("1WALL_core_abutment_"))
            .expect("el estribo tiene su malla");
        let deck = tile
            .meshes
            .iter()
            .find(|m| m.name.starts_with("1ROAD_core_deck_"))
            .expect("el tablero tiene su malla");
        let deck_x = deck
            .vertices
            .iter()
            .map(|v| v.pos[0])
            .fold((f32::MAX, f32::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
        // La cara de cabeza: los cuatro vértices en el extremo del tablero, del firme al cauce.
        let at_end = |end: f32| -> Vec<&[Vertex]> {
            wall.vertices
                .chunks_exact(4)
                .filter(|q| q.iter().all(|v| (v.pos[0] - end).abs() < 0.5))
                .collect()
        };
        for end in [deck_x.0, deck_x.1] {
            let faces = at_end(end);
            assert!(!faces.is_empty(), "el extremo {end:.1} m no tiene cara");
            let mut across = (f32::MAX, f32::MIN);
            for face in faces {
                let (lo, hi) = face
                    .iter()
                    .map(|v| v.pos[1])
                    .fold((f32::MAX, f32::MIN), |(lo, hi), y| (lo.min(y), hi.max(y)));
                assert!(
                    (hi - 5.0).abs() < 0.1 && (lo + 6.0).abs() < 0.1,
                    "la cara va del firme al cauce: {lo:.2}..{hi:.2} m"
                );
                for v in face {
                    across = (across.0.min(v.pos[2]), across.1.max(v.pos[2]));
                }
            }
            assert!(
                (across.0 - 296.0).abs() < 0.2 && (across.1 - 304.0).abs() < 0.2,
                "la cara cierra de un borde del firme al otro: {:.1}..{:.1} m",
                across.0,
                across.1
            );
        }
    }
}
