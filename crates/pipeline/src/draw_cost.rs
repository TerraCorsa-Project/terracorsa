// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! What one frame of a track costs to draw, measured from the cameras a driver passes.
//!
//! There is no game here to run a frame and read its timings, so the cost of a frame is modelled
//! from what the `.kn5` files say: which meshes the game would keep in the draw list from a given
//! eye, how many triangles they carry, and how much of the screen the alpha-tested cards of the
//! vegetation lay over each other. The last one is the number that decides the frame rate of a
//! forest: a tree card is drawn whole even where its texture is cut away, so a wood seen down the
//! road shades the same pixel a dozen times.
//!
//! The model walks the cameras the task cares about — one every [`DEFAULT_STEP_M`] metres along
//! `ai/fast_lane.ai`, looking ahead — and, for each of them:
//!
//! - keeps a mesh when the game would: visible, renderable, with triangles, inside the frustum
//!   (its bounding sphere, the way Assetto Corsa tests it) and inside its own `lod_in`/`lod_out`
//!   window measured to that sphere;
//! - adds its triangles to its family;
//! - if it is a card of the vegetation, projects each of its triangles onto the frame, clips it to
//!   the near plane and to the border, and adds the area it covers.
//!
//! The result is a per-station tally split by family, summarised as mean, p95 and the worst point.
//! Comparing two runs of the same track — or two tracks of the same road — says where the frames
//! go, and the same numbers say whether a change to the trees bought anything.

use serde::Serialize;
use std::collections::BTreeMap;
use terracorsa_ac_formats::kn5_walk::{walk_kn5_file, Kn5MeshVisit, Kn5NodeEntry, Kn5Sink};
use terracorsa_ac_formats::{multiply, transform_point};

use crate::kn5tool::paint::panel_sees_sphere;
use crate::kn5tool::raster::{PaintMode, Panel};
use crate::kn5tool::scan::{is_tree_family, surface_key};
use crate::kn5tool::{resample, Track, EYE_HEIGHT_M};

/// Spacing of the cameras along the AI line, in metres.
pub const DEFAULT_STEP_M: f32 = 100.0;

/// Field of view across the frame, in degrees: the width of a driving view.
pub const DEFAULT_FOV_DEG: f32 = 60.0;

/// Width of the modelled frame, in pixels.
pub const DEFAULT_WIDTH: usize = 1_280;

/// Height of the modelled frame, in pixels.
pub const DEFAULT_HEIGHT: usize = 720;

/// Pitch of the modelled eye, in degrees: a driver looking slightly down the road.
pub const EYE_PITCH_DEG: f32 = -2.0;

/// Distance under which a vertex is behind the eye and has to be clipped away, in metres.
const NEAR_M: f32 = 0.12;

/// Edges of the distance bands the fill is split into, in metres. What a forest frame spends is
/// decided by how far the cards that cover it are, and a band is where a change to the trees can
/// be aimed.
pub const BAND_EDGES_M: [f32; 6] = [20.0, 40.0, 80.0, 160.0, 320.0, 640.0];

/// Side (m) of the ground cells the gate of the trees counts.
///
/// The ground the trees stand on is cut into cells of this size, and each cell asks whether any
/// tier of the trees that cover it is in the draw list. A cell nobody draws is a hole in the
/// forest in front of the car: the trees are there in the file and gone in the frame.
pub const HOLE_CELL_M: f32 = 4.0;

/// Edges (m) of the bands the gate of the trees reports.
///
/// The last two match the bands a check of a built stage reads: up to the distance the forest is
/// asked to be whole, and one more band past it where a hill is far enough not to be drawn at all.
pub const HOLE_BAND_EDGES_M: [f32; 8] = [20.0, 40.0, 80.0, 120.0, 160.0, 240.0, 400.0, 550.0];

/// Share of the ground under the trees a band may lose before the gate fails.
pub const HOLE_GATE_SHARE: f64 = 0.01;

/// Distance (m) up to which no band may pass [`HOLE_GATE_SHARE`].
pub const HOLE_GATE_MAX_M: f32 = 240.0;

/// Spacing (m) of the eyes the gate of the trees walks the line with.
///
/// Finer than the cameras of the cost model: the gate is not a frame, it is a check that no piece
/// of ground in front of the car is left undrawn, and a coarser walk can step over the place where
/// two tiers hand over.
pub const HOLE_STEP_M: f32 = 50.0;

/// The families a frame is split into.
///
/// The tiers of the vegetation are separate families on purpose: `lod0` is the 3D crown the near
/// trees wear, `lod1` and `lod2` the crossed cards that replace it further out, and `far` the
/// cards of the trees the route never comes close to. Which of them carries the frame is the
/// question a change to the trees has to answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Family {
    /// Vegetation drawn as volume: the 3D crowns of the near tier.
    TreesLod0,
    /// Vegetation drawn as crossed cards, nearest card tier.
    TreesLod1,
    /// Vegetation drawn as crossed cards, second card tier.
    TreesLod2,
    /// Vegetation of the trees the route never comes close to.
    TreesFar,
    /// Vegetation that names no tier: trunk bodies, a foreign track's merged woodland.
    Trees,
    /// The tufts and mats of the verge.
    Clutter,
    /// The ground skin: the terrain tiles.
    Terrain,
    /// The carriageway and the paving.
    Road,
    /// Houses, walls and roofs.
    Buildings,
    /// Anything else the track draws.
    Other,
}

impl Family {
    /// Every family, in report order.
    pub const ALL: [Family; 10] = [
        Family::TreesLod0,
        Family::TreesLod1,
        Family::TreesLod2,
        Family::TreesFar,
        Family::Trees,
        Family::Clutter,
        Family::Terrain,
        Family::Road,
        Family::Buildings,
        Family::Other,
    ];

    /// Index of the family in [`Family::ALL`].
    pub fn index(self) -> usize {
        self as usize
    }

    /// Name the reports use.
    pub fn label(self) -> &'static str {
        match self {
            Family::TreesLod0 => "trees lod0 (3D crown)",
            Family::TreesLod1 => "trees lod1 (cards)",
            Family::TreesLod2 => "trees lod2 (cards)",
            Family::TreesFar => "trees far (cards)",
            Family::Trees => "trees other",
            Family::Clutter => "clutter",
            Family::Terrain => "terrain",
            Family::Road => "road",
            Family::Buildings => "buildings",
            Family::Other => "other",
        }
    }

    /// Whether the family is drawn as alpha-tested cards, which is what makes its screen area a
    /// measure of overdraw rather than of occlusion.
    pub fn is_card(self) -> bool {
        matches!(
            self,
            Family::TreesLod0
                | Family::TreesLod1
                | Family::TreesLod2
                | Family::TreesFar
                | Family::Trees
                | Family::Clutter
        )
    }

    /// Whether the family is vegetation.
    pub fn is_tree(self) -> bool {
        matches!(
            self,
            Family::TreesLod0 | Family::TreesLod1 | Family::TreesLod2 | Family::TreesFar | Family::Trees
        )
    }
}

/// The family a mesh belongs to, from its name alone.
///
/// The name is all a walk knows before it decides whether to decode the geometry of a mesh, which
/// is why every rule here reads the name: the tiers of the trees come from the `_lod0`, `_lod1`,
/// `_lod2` and `_far` tags the exporter writes, and a track of somebody else falls back to a
/// single tree family.
pub fn family_of(name: &str) -> Family {
    let lower = name.to_ascii_lowercase();
    if lower.contains("clutter") || lower.contains("tuft") {
        return Family::Clutter;
    }
    if is_tree_family(name) {
        if lower.ends_with("_lod0") || lower.contains("_lod0_") {
            return Family::TreesLod0;
        }
        if lower.ends_with("_lod1") || lower.contains("_lod1_") {
            return Family::TreesLod1;
        }
        if lower.ends_with("_lod2") || lower.contains("_lod2_") {
            return Family::TreesLod2;
        }
        if lower.ends_with("_far") || lower.contains("_far_") {
            return Family::TreesFar;
        }
        return Family::Trees;
    }
    let key = surface_key(name).unwrap_or("");
    let rest = name
        .trim_start_matches(|c: char| c.is_ascii_digit())
        .trim_start_matches(key)
        .trim_start_matches('_');
    // A visible copy of the ground carries the key with no physics digit in front.
    let (key, rest) = match name.strip_prefix("GRASS_") {
        Some(copy) => ("GRASS", copy),
        None => (key, rest),
    };
    let ground_skin = (key == "GRASS" || key == "DIRT")
        && (rest.starts_with("tile_") || rest.starts_with("slope_tile_") || rest.starts_with("terrain_"));
    if ground_skin || lower.starts_with("terrain") {
        return Family::Terrain;
    }
    if matches!(
        key,
        "ROAD" | "DIRT" | "GRAVEL" | "SAND" | "PAVEMENT" | "KERB" | "CONCRETE" | "ASPHALT"
    ) {
        return Family::Road;
    }
    if lower.contains("bldg") || lower.contains("building") || lower.starts_with("roof_") {
        return Family::Buildings;
    }
    Family::Other
}

/// The cameras of a measurement, and the frame they paint into.
#[derive(Debug, Clone, PartialEq)]
pub struct DrawOptions {
    /// Spacing of the cameras along the line, in metres.
    pub step_m: f32,
    /// Field of view across the frame, in degrees.
    pub fov_deg: f32,
    pub width: usize,
    pub height: usize,
}

impl Default for DrawOptions {
    fn default() -> Self {
        Self {
            step_m: DEFAULT_STEP_M,
            fov_deg: DEFAULT_FOV_DEG,
            width: DEFAULT_WIDTH,
            height: DEFAULT_HEIGHT,
        }
    }
}

/// What one family costs over the cameras: mean, the 95th percentile and the worst point.
#[derive(Debug, Clone, Default, Serialize)]
pub struct SeriesStats {
    pub mean: f64,
    pub p95: f64,
    pub max: f64,
    /// Distance along the AI line, in metres, of the camera that holds the maximum.
    pub max_at_m: f32,
}

impl SeriesStats {
    fn of(values: &[f64], distances: &[f32]) -> Self {
        if values.is_empty() {
            return Self::default();
        }
        let mut sorted: Vec<f64> = values.to_vec();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let at = ((sorted.len() as f64 - 1.0) * 0.95).round() as usize;
        let mean = values.iter().sum::<f64>() / values.len() as f64;
        let mut max = f64::NEG_INFINITY;
        let mut max_at_m = 0.0_f32;
        for (value, distance) in values.iter().zip(distances) {
            if *value > max {
                max = *value;
                max_at_m = *distance;
            }
        }
        Self {
            mean,
            p95: sorted[at.min(sorted.len() - 1)],
            max,
            max_at_m,
        }
    }
}

/// The three series of one family: draw calls, triangles and card area.
#[derive(Debug, Clone, Default, Serialize)]
pub struct FamilyCost {
    pub family: String,
    pub meshes: SeriesStats,
    pub triangles: SeriesStats,
    /// Screen area of the card triangles, in square pixels. Meaningful for the card families: it
    /// is the shaded area before the alpha cut, which is what an overdraw figure describes.
    pub cards: SeriesStats,
}

/// One camera of the measurement, with what it draws in total.
#[derive(Debug, Clone, Default, Serialize)]
pub struct StationRow {
    /// Distance along the AI line, in metres.
    pub at_m: f32,
    pub x: f32,
    pub z: f32,
    pub meshes: u64,
    pub triangles: u64,
    pub cards_px: f64,
    /// Screen area of the card triangles of the vegetation only.
    pub trees_px: f64,
}

/// Card area of the vegetation, split by how far the cards that lay it are.
#[derive(Debug, Clone, Default, Serialize)]
pub struct BandCost {
    /// Lower edge of the band in metres; `None` for the band past the last edge.
    pub from_m: Option<f32>,
    /// Upper edge in metres; `None` for the band past the last edge.
    pub to_m: Option<f32>,
    pub cards: SeriesStats,
}

/// The whole measurement.
#[derive(Debug, Clone, Default, Serialize)]
pub struct DrawReport {
    pub track: String,
    pub stations: usize,
    pub step_m: f32,
    pub fov_deg: f32,
    pub width: usize,
    pub height: usize,
    pub ai_length_m: f32,
    /// Per family, in [`Family::ALL`] order, plus a last row with the total of the frame.
    pub families: Vec<FamilyCost>,
    /// Total of every family at once, as one more row.
    pub total: FamilyCost,
    /// Card area of the vegetation alone, summed over its families.
    pub trees: FamilyCost,
    /// Card area of every card family, split by distance.
    pub bands: Vec<BandCost>,
    /// Ground under the trees that no tier of those trees draws, split by distance.
    pub holes: Vec<HoleBand>,
    pub points: Vec<StationRow>,
    /// The camera that costs the most, with its breakdown by family.
    pub worst: StationRow,
    /// Card area of every family at the worst camera, in square pixels.
    pub worst_cards: Vec<(String, f64)>,
    pub warnings: Vec<String>,
}

/// One distance band of the gate: the ground the trees stand on, and how much of it is not drawn.
///
/// A tree is written as several nodes — the 3D crown, the crossed cards — and each of them is
/// culled on its own bounding sphere and its own window. If the spheres of the tiers of one tree
/// differ, they are culled at different distances and the tree is drawn by neither in between: the
/// saving of a change to the trees is then partly bought with trees that are simply gone, which is
/// what this gate refuses. Since the game may compare the window with the distance to the sphere
/// or with the distance to its surface, both are counted and both have to hold.
#[derive(Debug, Clone, Default, Serialize)]
pub struct HoleBand {
    pub from_m: Option<f32>,
    pub to_m: Option<f32>,
    /// Ground cells under the trees whose centre falls in the band.
    pub cells: u64,
    /// The same cells where no tier of the trees covering them is in the draw list, with the
    /// window compared against the distance to the centre of the sphere.
    pub missing_centre: u64,
    /// The same, with the window compared against the distance to the surface of that sphere.
    pub missing_surface: u64,
}

impl HoleBand {
    /// Share of the band left undrawn, distance to the sphere centre.
    pub fn share_centre(&self) -> f64 {
        if self.cells == 0 {
            return 0.0;
        }
        self.missing_centre as f64 / self.cells as f64
    }

    /// Share of the band left undrawn, distance to the surface of the sphere.
    pub fn share_surface(&self) -> f64 {
        if self.cells == 0 {
            return 0.0;
        }
        self.missing_surface as f64 / self.cells as f64
    }
}

/// One drawn node of the trees, with the ground it covers.
struct TreeGroup {
    /// Sphere the node carries, in the space of the file.
    center: [f32; 3],
    radius: f32,
    lod_in: f32,
    lod_out: f32,
    /// Whether the node is a 3D crown: the ground under the crown families is what the gate
    /// counts, because that is where a tree is close enough to be missed.
    crown: bool,
    /// Ground cells ([`HOLE_CELL_M`]) its vertices stand on.
    cells: Vec<(i32, i32)>,
}


impl DrawReport {
    /// Area of one frame, in square pixels.
    pub fn frame_px(&self) -> f64 {
        (self.width * self.height) as f64
    }

    /// Card area at the p95 camera written as a multiple of one frame: how many times the trees
    /// of that view paint over the screen.
    pub fn screens_at_p95(&self, family: &FamilyCost) -> f64 {
        if self.frame_px() <= 0.0 {
            return 0.0;
        }
        family.cards.p95 / self.frame_px()
    }

    /// Whether the gate of the trees holds: no band up to [`HOLE_GATE_MAX_M`] leaves more than
    /// [`HOLE_GATE_SHARE`] of the ground under the trees undrawn, under either rule.
    ///
    /// The share is compared as the whole percent the report prints, because that is what the band
    /// table says: a band that reads 1 % is inside the gate and one that reads 2 % is not.
    pub fn holes_pass(&self) -> bool {
        let allowed = (HOLE_GATE_SHARE * 100.0).round();
        self.holes
            .iter()
            .filter(|band| band.from_m.unwrap_or(0.0) < HOLE_GATE_MAX_M)
            .all(|band| {
                (band.share_centre() * 100.0).round() <= allowed
                    && (band.share_surface() * 100.0).round() <= allowed
            })
    }
}

/// Accumulated cost of one family at one camera.
#[derive(Debug, Clone, Copy, Default)]
struct Cost {
    meshes: u64,
    triangles: u64,
    cards_px: f64,
    /// The same card area split by the distance to the card, in [`BAND_EDGES_M`] bands.
    bands: [f64; BAND_EDGES_M.len() + 1],
}

const FAMILIES: usize = Family::ALL.len();

/// Measures the frames of `track`.
pub fn measure(track: &Track, options: &DrawOptions) -> Result<DrawReport, String> {
    let stations = stations(track, options);
    if stations.is_empty() {
        return Err(format!(
            "{} has no AI line to measure frames along",
            track.dir.display()
        ));
    }
    let panels: Vec<Panel> = stations.iter().map(|station| station.panel.clone()).collect();
    let eyes: Vec<[f32; 3]> = stations.iter().map(|station| station.eye).collect();
    let distances: Vec<f32> = stations.iter().map(|station| station.at_m).collect();
    let mut costs: Vec<[Cost; FAMILIES]> = vec![[Cost::default(); FAMILIES]; panels.len()];
    let mut warnings: Vec<String> = Vec::new();
    let mut tree_groups: Vec<TreeGroup> = Vec::new();
    for model in &track.models {
        let mut sink = DrawSink {
            matrix: model.matrix,
            panels: &panels,
            costs: &mut costs,
            trees: &mut tree_groups,
        };
        let stats = walk_kn5_file(&model.path, &mut sink)
            .map_err(|error| format!("cannot read {}: {error}", model.path.display()))?;
        for warning in &stats.warnings {
            warnings.push(format!("{}: {warning}", model.file));
        }
        if let Some(stopped) = &stats.stopped {
            warnings.push(format!("{}: {stopped}", model.file));
        }
    }

    let mut families = Vec::with_capacity(FAMILIES);
    for family in Family::ALL {
        let index = family.index();
        let meshes: Vec<f64> = costs.iter().map(|at| at[index].meshes as f64).collect();
        let triangles: Vec<f64> = costs.iter().map(|at| at[index].triangles as f64).collect();
        let cards: Vec<f64> = costs.iter().map(|at| at[index].cards_px).collect();
        families.push(FamilyCost {
            family: family.label().to_string(),
            meshes: SeriesStats::of(&meshes, &distances),
            triangles: SeriesStats::of(&triangles, &distances),
            cards: SeriesStats::of(&cards, &distances),
        });
    }
    let total = sum_of(&families, "total");

    let bands: Vec<BandCost> = (0..=BAND_EDGES_M.len())
        .map(|band| {
            let per_station: Vec<f64> = costs
                .iter()
                .map(|at| {
                    Family::ALL
                        .iter()
                        .map(|family| at[family.index()].bands[band])
                        .sum()
                })
                .collect();
            BandCost {
                from_m: if band == 0 {
                    Some(0.0)
                } else {
                    Some(BAND_EDGES_M[band - 1])
                },
                to_m: BAND_EDGES_M.get(band).copied(),
                cards: SeriesStats::of(&per_station, &distances),
            }
        })
        .collect();

    let points: Vec<StationRow> = costs
        .iter()
        .enumerate()
        .map(|(index, at)| {
            let station = &stations[index];
            let mut meshes = 0;
            let mut triangles = 0;
            let mut cards_px = 0.0;
            let mut trees_px = 0.0;
            for family in Family::ALL {
                let cost = at[family.index()];
                meshes += cost.meshes;
                triangles += cost.triangles;
                cards_px += cost.cards_px;
                if family.is_tree() {
                    trees_px += cost.cards_px;
                }
            }
            StationRow {
                at_m: station.at_m,
                x: station.eye[0],
                z: station.eye[2],
                meshes,
                triangles,
                cards_px,
                trees_px,
            }
        })
        .collect();

    let worst_index = points
        .iter()
        .enumerate()
        .max_by(|a, b| {
            a.1.cards_px
                .partial_cmp(&b.1.cards_px)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(index, _)| index)
        .unwrap_or(0);
    let worst_cards: Vec<(String, f64)> = Family::ALL
        .iter()
        .map(|family| {
            (
                family.label().to_string(),
                costs[worst_index][family.index()].cards_px,
            )
        })
        .filter(|(_, px)| *px > 0.0)
        .collect();

    let trees = {
        let mut series = FamilyCost {
            family: "trees (all)".to_string(),
            ..FamilyCost::default()
        };
        let meshes: Vec<f64> = costs
            .iter()
            .map(|at| {
                Family::ALL
                    .iter()
                    .filter(|family| family.is_tree())
                    .map(|family| at[family.index()].meshes as f64)
                    .sum()
            })
            .collect();
        let triangles: Vec<f64> = costs
            .iter()
            .map(|at| {
                Family::ALL
                    .iter()
                    .filter(|family| family.is_tree())
                    .map(|family| at[family.index()].triangles as f64)
                    .sum()
            })
            .collect();
        let cards: Vec<f64> = costs
            .iter()
            .map(|at| {
                Family::ALL
                    .iter()
                    .filter(|family| family.is_tree())
                    .map(|family| at[family.index()].cards_px)
                    .sum()
            })
            .collect();
        series.meshes = SeriesStats::of(&meshes, &distances);
        series.triangles = SeriesStats::of(&triangles, &distances);
        series.cards = SeriesStats::of(&cards, &distances);
        series
    };

    Ok(DrawReport {
        track: track.name.clone(),
        stations: panels.len(),
        step_m: options.step_m,
        fov_deg: options.fov_deg,
        width: options.width,
        height: options.height,
        ai_length_m: track.ai_length_m(),
        families,
        total,
        trees,
        bands,
        holes: hole_bands(&tree_groups, &hole_cells(&tree_groups), &hole_eyes(track)),
        worst: points[worst_index].clone(),
        worst_cards,
        points,
        warnings,
    })
}

/// The eyes the gate of the trees walks the line with: one every [`HOLE_STEP_M`] metres on the
/// line itself, without a frame to paint into.
///
/// On the line and not at eye height: the ground a tree stands on is what the gate asks about, and
/// the distance it is asked at is the distance to the tree.
fn hole_eyes(track: &Track) -> Vec<[f32; 3]> {
    if track.ai.len() < 2 {
        return Vec::new();
    }
    let fine = resample(&track.ai, 5.0);
    let mut out = Vec::new();
    let mut walked = 0.0_f32;
    let mut next_at = 0.0_f32;
    for index in 0..fine.len() {
        if index > 0 {
            let (a, b) = (fine[index - 1], fine[index]);
            walked += ((b[0] - a[0]) * (b[0] - a[0]) + (b[2] - a[2]) * (b[2] - a[2])).sqrt();
        }
        if walked + 1e-3 < next_at {
            continue;
        }
        next_at = walked + HOLE_STEP_M;
        out.push(fine[index]);
    }
    out
}

/// The ground cells under the 3D crowns, each with the groups of trees that stand on it.
///
/// Only the ground a crown covers is counted: a tree far enough from the route to have no crown
/// is never near the car, and its cards are not what the gate is about.
fn hole_cells(groups: &[TreeGroup]) -> BTreeMap<(i32, i32), Vec<u32>> {
    let mut cells: BTreeMap<(i32, i32), Vec<u32>> = BTreeMap::new();
    for (index, group) in groups.iter().enumerate() {
        for &key in &group.cells {
            let owners = cells.entry(key).or_default();
            if owners.last().copied() != Some(index as u32) {
                owners.push(index as u32);
            }
        }
    }
    cells.retain(|_, owners| owners.iter().any(|&index| groups[index as usize].crown));
    cells
}

/// The gate of the trees: how much of the ground under them no tier draws, by distance to the eye.
fn hole_bands(
    groups: &[TreeGroup],
    cells: &BTreeMap<(i32, i32), Vec<u32>>,
    eyes: &[[f32; 3]],
) -> Vec<HoleBand> {
    let mut bands: Vec<HoleBand> = (0..=HOLE_BAND_EDGES_M.len())
        .map(|band| HoleBand {
            from_m: if band == 0 {
                Some(0.0)
            } else {
                Some(HOLE_BAND_EDGES_M[band - 1])
            },
            to_m: HOLE_BAND_EDGES_M.get(band).copied(),
            ..HoleBand::default()
        })
        .collect();
    let mut on_centre = vec![false; groups.len()];
    let mut on_surface = vec![false; groups.len()];
    for eye in eyes {
        for (index, group) in groups.iter().enumerate() {
            let dx = group.center[0] - eye[0];
            let dy = group.center[1] - eye[1];
            let dz = group.center[2] - eye[2];
            let centre = (dx * dx + dy * dy + dz * dz).sqrt();
            on_centre[index] = drawn_at(group, centre);
            on_surface[index] = drawn_at(group, (centre - group.radius).max(0.0));
        }
        for (key, owners) in cells {
            let x = key.0 as f32 * HOLE_CELL_M + HOLE_CELL_M * 0.5;
            let z = key.1 as f32 * HOLE_CELL_M + HOLE_CELL_M * 0.5;
            let dx = x - eye[0];
            let dz = z - eye[2];
            let distance = (dx * dx + dz * dz).sqrt();
            let band = HOLE_BAND_EDGES_M
                .iter()
                .position(|edge| distance < *edge)
                .unwrap_or(HOLE_BAND_EDGES_M.len());
            let band = &mut bands[band];
            band.cells += 1;
            if !owners.iter().any(|&index| on_centre[index as usize]) {
                band.missing_centre += 1;
            }
            if !owners.iter().any(|&index| on_surface[index as usize]) {
                band.missing_surface += 1;
            }
        }
    }
    bands
}

/// Whether a group of trees is in the draw list at `distance`, the way the game tests it: inside
/// its own window, on the distance it measures.
fn drawn_at(group: &TreeGroup, distance: f32) -> bool {
    distance >= group.lod_in && (group.lod_out <= 0.0 || distance <= group.lod_out)
}

/// The sum of every family, as one more row of the report.
fn sum_of(families: &[FamilyCost], label: &str) -> FamilyCost {
    FamilyCost {
        family: label.to_string(),
        meshes: sum_stats(families.iter().map(|family| &family.meshes)),
        triangles: sum_stats(families.iter().map(|family| &family.triangles)),
        cards: sum_stats(families.iter().map(|family| &family.cards)),
    }
}

fn sum_stats<'a>(mut parts: impl Iterator<Item = &'a SeriesStats>) -> SeriesStats {
    let mut out = SeriesStats::default();
    let mut first = true;
    for part in parts.by_ref() {
        if first {
            out = part.clone();
            first = false;
        } else {
            out.mean += part.mean;
            out.p95 += part.p95;
            out.max += part.max;
        }
    }
    out
}

/// One camera of the measurement: where the eye is and how far along the line.
struct Station {
    at_m: f32,
    eye: [f32; 3],
    panel: Panel,
}

/// The cameras of a measurement: one every `step_m` metres along the AI line, at eye height,
/// looking where the line goes a few metres ahead.
fn stations(track: &Track, options: &DrawOptions) -> Vec<Station> {
    let points: Vec<[f32; 3]> = track.ai.clone();
    if points.len() < 2 {
        return Vec::new();
    }
    let fine = resample(&points, 5.0);
    let step = options.step_m.max(1.0);
    // The field of view is given across the frame; the panel takes it down the frame.
    let focal = (options.width as f32 * 0.5) / (options.fov_deg.to_radians() * 0.5).tan();
    let vertical_fov =
        (2.0 * ((options.height as f32 * 0.5) / focal.max(1e-3)).atan()).to_degrees();
    let mut out = Vec::new();
    let mut walked = 0.0_f32;
    let mut next_at = 0.0_f32;
    for index in 0..fine.len() {
        if index > 0 {
            let (a, b) = (fine[index - 1], fine[index]);
            walked += ((b[0] - a[0]) * (b[0] - a[0]) + (b[2] - a[2]) * (b[2] - a[2]))
                .sqrt()
                .max(0.0);
        }
        if walked + 1e-3 < next_at {
            continue;
        }
        next_at = walked + step;
        let here = fine[index];
        let ahead = fine[(index + 2).min(fine.len() - 1)];
        let dx = ahead[0] - here[0];
        let dz = ahead[2] - here[2];
        let yaw = if dx.abs() + dz.abs() > 1e-4 {
            dx.atan2(-dz).to_degrees()
        } else {
            0.0
        };
        let eye = [here[0], here[1] + EYE_HEIGHT_M, here[2]];
        let panel = Panel::new(
            0,
            0,
            0,
            options.width,
            options.height,
            eye,
            yaw,
            EYE_PITCH_DEG,
            vertical_fov,
            PaintMode::Shaded,
            format!("s{}", out.len()),
        );
        out.push(Station {
            at_m: walked,
            eye,
            panel,
        });
    }
    out
}

/// The walk that measures one `.kn5` of the track.
struct DrawSink<'a> {
    matrix: [f32; 16],
    panels: &'a [Panel],
    costs: &'a mut Vec<[Cost; FAMILIES]>,
    /// The tree nodes, with the ground they stand on: the gate of the trees reads them.
    trees: &'a mut Vec<TreeGroup>,
}

impl Kn5Sink for DrawSink<'_> {
    fn wants_geometry(&mut self, name: &str, entry: &terracorsa_ac_formats::Kn5MeshEntry) -> bool {
        if entry.vertices < 3 || !entry.is_visible || !entry.is_renderable {
            return false;
        }
        // A card is drawn whole whatever its texture cuts away, so it is the only geometry whose
        // projected area says anything: everything else is counted by its triangles. The nodes of
        // the trees are wanted whole as well, because the gate asks which ground they cover.
        let family = family_of(name);
        family.is_card() || family.is_tree()
    }

    fn node(&mut self, node: &Kn5NodeEntry, world: &[f32; 16], _depth: usize) {
        let Some(mesh) = node.mesh else {
            return;
        };
        if !mesh.is_visible || !mesh.is_renderable || mesh.triangles() == 0 {
            return;
        }
        let family = family_of(&node.name).index();
        let world = multiply(&self.matrix, world);
        let center = transform_point(&world, mesh.sphere_center);
        let radius = mesh.sphere_radius * matrix_scale(&world);
        for (index, panel) in self.panels.iter().enumerate() {
            if !panel_sees_sphere(panel, center, radius, mesh.lod_in, mesh.lod_out) {
                continue;
            }
            let cost = &mut self.costs[index][family];
            cost.meshes += 1;
            cost.triangles += mesh.triangles() as u64;
        }
    }

    fn mesh(&mut self, mesh: &Kn5MeshVisit<'_>) {
        if mesh.indices.len() < 3 {
            return;
        }
        let family = family_of(mesh.name);
        let world = multiply(&self.matrix, &mesh.world);
        let center = transform_point(&world, mesh.entry.sphere_center);
        let radius = mesh.entry.sphere_radius * matrix_scale(&world);
        if family.is_tree() {
            // The ground the node stands on, so the gate can ask whether any tier of those trees
            // is in the draw list from each camera.
            let mut cells: Vec<(i32, i32)> = Vec::new();
            let mut seen: std::collections::HashSet<(i32, i32)> = std::collections::HashSet::new();
            for position in mesh.positions {
                let point = transform_point(&world, *position);
                let key = (
                    (point[0] / HOLE_CELL_M).floor() as i32,
                    (point[2] / HOLE_CELL_M).floor() as i32,
                );
                if seen.insert(key) {
                    cells.push(key);
                }
            }
            self.trees.push(TreeGroup {
                center,
                radius,
                lod_in: mesh.entry.lod_in,
                lod_out: mesh.entry.lod_out,
                crown: family == Family::TreesLod0,
                cells,
            });
        }
        for (index, panel) in self.panels.iter().enumerate() {
            if !panel_sees_sphere(panel, center, radius, mesh.entry.lod_in, mesh.entry.lod_out) {
                continue;
            }
            let mut area = 0.0_f64;
            let mut bands = [0.0_f64; BAND_EDGES_M.len() + 1];
            for triangle in mesh.indices.chunks_exact(3) {
                let corners = [
                    transform_point(&world, mesh.positions[triangle[0] as usize]),
                    transform_point(&world, mesh.positions[triangle[1] as usize]),
                    transform_point(&world, mesh.positions[triangle[2] as usize]),
                ];
                // Back faces cost nothing: the card of a tree is written with both windings so
                // that one of them survives the cull, and only that one is shaded.
                if !faces_the_eye(panel, corners) {
                    continue;
                }
                let covered = triangle_screen_area(panel, corners);
                if covered <= 0.0 {
                    continue;
                }
                area += covered;
                let centroid = [
                    (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
                    (corners[0][1] + corners[1][1] + corners[2][1]) / 3.0,
                    (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
                ];
                bands[band_of(panel, centroid)] += covered;
            }
            let cost = &mut self.costs[index][family.index()];
            cost.cards_px += area;
            for (band, value) in bands.iter().enumerate() {
                cost.bands[band] += value;
            }
        }
    }
}

/// The band of [`BAND_EDGES_M`] a point falls in, by its distance to the eye.
fn band_of(panel: &Panel, point: [f32; 3]) -> usize {
    let d = [
        point[0] - panel.eye[0],
        point[1] - panel.eye[1],
        point[2] - panel.eye[2],
    ];
    let distance = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    BAND_EDGES_M
        .iter()
        .position(|edge| distance < *edge)
        .unwrap_or(BAND_EDGES_M.len())
}

/// Whether a triangle faces the eye, the way the cull of the card does: the winding of its corners
/// gives a normal, and a normal that points away from the eye is a face nothing shades.
fn faces_the_eye(panel: &Panel, corners: [[f32; 3]; 3]) -> bool {
    let e1 = [
        corners[1][0] - corners[0][0],
        corners[1][1] - corners[0][1],
        corners[1][2] - corners[0][2],
    ];
    let e2 = [
        corners[2][0] - corners[0][0],
        corners[2][1] - corners[0][1],
        corners[2][2] - corners[0][2],
    ];
    let normal = [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ];
    let to_eye = [
        panel.eye[0] - corners[0][0],
        panel.eye[1] - corners[0][1],
        panel.eye[2] - corners[0][2],
    ];
    normal[0] * to_eye[0] + normal[1] * to_eye[1] + normal[2] * to_eye[2] > 0.0
}

/// Largest of the three axis scales of a transform, for scaling a bounding radius.
fn matrix_scale(m: &[f32; 16]) -> f32 {
    let axis = |x: f32, y: f32, z: f32| (x * x + y * y + z * z).sqrt();
    axis(m[0], m[1], m[2])
        .max(axis(m[4], m[5], m[6]))
        .max(axis(m[8], m[9], m[10]))
}

/// Screen area, in square pixels, that one triangle lays on `panel`.
///
/// The triangle is taken to the camera, clipped against the near plane (a corner behind the eye
/// projects to a place that has nothing to do with where the triangle is), projected and clipped
/// to the border of the frame, and its area measured there. Clipping to the border is what keeps
/// the card of a tree that fills the whole frame from counting ten screens: what the GPU shades is
/// what is on the screen.
pub fn triangle_screen_area(panel: &Panel, corners: [[f32; 3]; 3]) -> f64 {
    let mut poly = Poly::new();
    for corner in corners {
        poly.push(panel.to_camera(corner));
    }
    let poly = clip_near(&poly);
    if poly.len < 3 {
        return 0.0;
    }
    let half_width = panel.width as f32 * 0.5;
    let half_height = panel.height as f32 * 0.5;
    let mut screen = ScreenPoly::new();
    for point in &poly.points[..poly.len] {
        let z = point[2].max(NEAR_M);
        screen.push([
            half_width + panel.focal * point[0] / z,
            half_height - panel.focal * point[1] / z,
        ]);
    }
    let clipped = clip_frame(&screen, panel.width as f32, panel.height as f32);
    polygon_area(&clipped)
}

/// A polygon of camera space, big enough for a clipped triangle.
struct Poly {
    points: [[f32; 3]; 8],
    len: usize,
}

impl Poly {
    fn new() -> Self {
        Self {
            points: [[0.0; 3]; 8],
            len: 0,
        }
    }

    fn push(&mut self, point: [f32; 3]) {
        if self.len < self.points.len() {
            self.points[self.len] = point;
            self.len += 1;
        }
    }
}

/// A polygon of the frame, big enough for a triangle clipped by four borders.
struct ScreenPoly {
    points: [[f32; 2]; 12],
    len: usize,
}

impl ScreenPoly {
    fn new() -> Self {
        Self {
            points: [[0.0; 2]; 12],
            len: 0,
        }
    }

    fn push(&mut self, point: [f32; 2]) {
        if self.len < self.points.len() {
            self.points[self.len] = point;
            self.len += 1;
        }
    }
}

/// Clips a camera-space polygon against the near plane.
fn clip_near(poly: &Poly) -> Poly {
    let mut out = Poly::new();
    for index in 0..poly.len {
        let current = poly.points[index];
        let previous = poly.points[(index + poly.len - 1) % poly.len];
        let inside_current = current[2] >= NEAR_M;
        let inside_previous = previous[2] >= NEAR_M;
        if inside_current != inside_previous {
            let t = (NEAR_M - previous[2]) / (current[2] - previous[2]);
            out.push([
                previous[0] + (current[0] - previous[0]) * t,
                previous[1] + (current[1] - previous[1]) * t,
                NEAR_M,
            ]);
        }
        if inside_current {
            out.push(current);
        }
    }
    out
}

/// Clips a frame polygon to the rectangle `0..width` by `0..height`.
fn clip_frame(poly: &ScreenPoly, width: f32, height: f32) -> ScreenPoly {
    let mut current = ScreenPoly::new();
    current.points = poly.points;
    current.len = poly.len;
    // Left, right, top, bottom: the axis and the value the polygon is kept above or below.
    let edges: [(usize, f32, bool); 4] = [
        (0, 0.0, true),
        (0, width, false),
        (1, 0.0, true),
        (1, height, false),
    ];
    for (axis, value, keep_above) in edges {
        if current.len == 0 {
            break;
        }
        let mut out = ScreenPoly::new();
        for index in 0..current.len {
            let point = current.points[index];
            let previous = current.points[(index + current.len - 1) % current.len];
            let inside = |p: [f32; 2]| {
                if keep_above {
                    p[axis] >= value
                } else {
                    p[axis] <= value
                }
            };
            let (inside_point, inside_previous) = (inside(point), inside(previous));
            if inside_point != inside_previous {
                let delta = point[axis] - previous[axis];
                let t = if delta.abs() > 1e-9 {
                    ((value - previous[axis]) / delta).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                out.push([
                    previous[0] + (point[0] - previous[0]) * t,
                    previous[1] + (point[1] - previous[1]) * t,
                ]);
            }
            if inside_point {
                out.push(point);
            }
        }
        current = out;
    }
    current
}

/// Area of a frame polygon, by the shoelace formula.
fn polygon_area(poly: &ScreenPoly) -> f64 {
    if poly.len < 3 {
        return 0.0;
    }
    let mut twice = 0.0_f64;
    for index in 0..poly.len {
        let a = poly.points[index];
        let b = poly.points[(index + 1) % poly.len];
        twice += f64::from(a[0]) * f64::from(b[1]) - f64::from(b[0]) * f64::from(a[1]);
    }
    (twice * 0.5).abs()
}

/// The text form of a report, meant to be read in a terminal.
pub fn text(report: &DrawReport) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let frame = report.frame_px().max(1.0);
    let _ = writeln!(out, "=== draw cost ===");
    let _ = writeln!(
        out,
        "{} cameras every {:.0} m along the AI line ({:.0} m) · {}×{} · {:.0}° across · one frame is {:.0} px",
        report.stations,
        report.step_m,
        report.ai_length_m,
        report.width,
        report.height,
        report.fov_deg,
        frame
    );
    let _ = writeln!(
        out,
        "family                          meshes mean/p95/max     triangles mean/p95/max      cards mean/p95/max (frames)"
    );
    for cost in report.families.iter().chain(std::iter::once(&report.total)) {
        let cards = if cost.family.starts_with("trees") || cost.family == "clutter" || cost.family == "total" {
            format!(
                "{:.0}/{:.0}/{:.0} ({:.1}/{:.1}/{:.1})",
                cost.cards.mean / frame,
                cost.cards.p95 / frame,
                cost.cards.max / frame,
                cost.cards.mean,
                cost.cards.p95,
                cost.cards.max
            )
        } else {
            "-".to_string()
        };
        let _ = writeln!(
            out,
            "{:<30} {:>7.1}/{:>7.1}/{:>7.1} {:>11.0}/{:>11.0}/{:>11.0}   {}",
            cost.family,
            cost.meshes.mean,
            cost.meshes.p95,
            cost.meshes.max,
            cost.triangles.mean,
            cost.triangles.p95,
            cost.triangles.max,
            cards
        );
    }
    let worst = &report.worst;
    let _ = writeln!(
        out,
        "\nmost expensive camera: {:.0} m ({:.0}, {:.0}) — {} meshes, {} triangles, {:.1} frames of cards ({:.1} of trees)",
        worst.at_m,
        worst.x,
        worst.z,
        worst.meshes,
        worst.triangles,
        worst.cards_px / frame,
        worst.trees_px / frame
    );
    for (family, px) in &report.worst_cards {
        let _ = writeln!(out, "  {:<28} {:>7.2} frames", family, px / frame);
    }
    let _ = writeln!(out, "\ncards by distance to the eye (frames, mean/p95/max):");
    for band in &report.bands {
        let range = match (band.from_m, band.to_m) {
            (Some(from), Some(to)) => format!("{from:.0}-{to:.0} m"),
            (Some(from), None) => format!("past {from:.0} m"),
            _ => "all".to_string(),
        };
        let _ = writeln!(
            out,
            "  {:<12} {:>6.2}/{:>6.2}/{:>6.2}",
            range,
            band.cards.mean / frame,
            band.cards.p95 / frame,
            band.cards.max / frame
        );
    }
    if !report.warnings.is_empty() {
        let _ = writeln!(out, "\nwarnings:");
        for warning in &report.warnings {
            let _ = writeln!(out, "  - {warning}");
        }
    }
    // Gate of the trees: a saving bought with trees that no tier draws is not a saving.
    let _ = writeln!(
        out,
        "\ntrees with no tier drawn, by distance to the eye (share of the ground under them, \
         sphere centre / surface):"
    );
    for band in &report.holes {
        let range = match (band.from_m, band.to_m) {
            (Some(from), Some(to)) => format!("{from:.0}-{to:.0} m"),
            (Some(from), None) => format!("past {from:.0} m"),
            _ => "all".to_string(),
        };
        let _ = writeln!(
            out,
            "  {:<12} {:>5.1}% / {:>5.1}%  of {} cells",
            range,
            100.0 * band.share_centre(),
            100.0 * band.share_surface(),
            band.cells
        );
    }
    let _ = writeln!(
        out,
        "gate: {} (no band up to {:.0} m past {:.0}% of undrawn ground)",
        if report.holes_pass() { "ok" } else { "FAILED" },
        HOLE_GATE_MAX_M,
        100.0 * HOLE_GATE_SHARE
    );
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn panel_at(eye: [f32; 3]) -> Panel {
        Panel::new(
            0,
            0,
            0,
            DEFAULT_WIDTH,
            DEFAULT_HEIGHT,
            eye,
            0.0,
            0.0,
            DEFAULT_FOV_DEG,
            PaintMode::Shaded,
            "test",
        )
    }

    #[test]
    fn the_tiers_of_the_vegetation_are_read_from_the_name() {
        assert_eq!(family_of("TREE_c0_0_0_lod0"), Family::TreesLod0);
        assert_eq!(family_of("TREE_c0_0_0_lod1"), Family::TreesLod1);
        assert_eq!(family_of("TREE_c0_0_0_lod2"), Family::TreesLod2);
        assert_eq!(family_of("TREE_c0_0_0_far"), Family::TreesFar);
        assert_eq!(family_of("1WALL_tree_c0_2_0"), Family::Trees);
        assert_eq!(family_of("CLUTTER_c1_2_0"), Family::Clutter);
        assert_eq!(family_of("1GRASS_tile_3_4"), Family::Terrain);
        assert_eq!(family_of("1ROAD_strip_1"), Family::Road);
        assert_eq!(family_of("bldg_m3_12"), Family::Buildings);
        assert_eq!(family_of("PROP_POSTS_c0_1"), Family::Other);
    }

    #[test]
    fn a_quad_facing_the_eye_covers_its_projected_area() {
        // A square of two metres a side ten metres in front of the eye, across the view: the
        // projected side is `focal * 2 / 10` pixels, and the area the square of that.
        let panel = panel_at([0.0, 0.0, 0.0]);
        let z = -10.0_f32;
        let area = triangle_screen_area(
            &panel,
            [[-1.0, 1.0, z], [1.0, 1.0, z], [1.0, -1.0, z]],
        ) + triangle_screen_area(
            &panel,
            [[-1.0, 1.0, z], [1.0, -1.0, z], [-1.0, -1.0, z]],
        );
        let side = f64::from(panel.focal) * 2.0 / 10.0;
        assert!(
            (area - side * side).abs() < side * side * 1e-3,
            "area {area} against {}",
            side * side
        );
    }

    #[test]
    fn a_card_that_fills_the_frame_counts_one_frame_and_not_more() {
        let panel = panel_at([0.0, 0.0, 0.0]);
        // A quad half a metre from the eye, far wider than the frame.
        let area = triangle_screen_area(
            &panel,
            [[-500.0, 500.0, -0.5], [500.0, 500.0, -0.5], [500.0, -500.0, -0.5]],
        ) + triangle_screen_area(
            &panel,
            [[-500.0, 500.0, -0.5], [500.0, -500.0, -0.5], [-500.0, -500.0, -0.5]],
        );
        let frame = (DEFAULT_WIDTH * DEFAULT_HEIGHT) as f64;
        assert!(area <= frame + 1.0, "area {area} over a frame of {frame}");
    }

    #[test]
    fn a_card_behind_the_eye_covers_nothing() {
        let panel = panel_at([0.0, 0.0, 0.0]);
        // The eye looks towards -Z, so a card at +Z is behind it.
        let area = triangle_screen_area(
            &panel,
            [[-1.0, 1.0, 5.0], [1.0, 1.0, 5.0], [1.0, -1.0, 5.0]],
        );
        assert_eq!(area, 0.0);
        // And one that straddles the eye covers only the part in front of it: a corner a metre
        // ahead on the axis and another far behind, the edge between them cut at the near plane.
        let straddling = triangle_screen_area(
            &panel,
            [[-1.0, 0.5, -1.0], [1.0, 0.5, -1.0], [0.0, 0.0, 60.0]],
        );
        let frame = (DEFAULT_WIDTH * DEFAULT_HEIGHT) as f64;
        assert!(
            straddling > 0.0 && straddling < frame,
            "a card across the eye covers {straddling} of a frame of {frame}"
        );
    }

    #[test]
    fn the_summary_of_a_series_is_its_mean_p95_and_worst_camera() {
        let values: Vec<f64> = (0..100).map(|n| n as f64).collect();
        let distances: Vec<f32> = (0..100).map(|n| n as f32).collect();
        let stats = SeriesStats::of(&values, &distances);
        assert!((stats.mean - 49.5).abs() < 1e-9);
        assert!((stats.p95 - 94.0).abs() < 1e-9);
        assert!((stats.max - 99.0).abs() < 1e-9);
        assert!((stats.max_at_m - 99.0).abs() < 1e-6);
    }

    /// One node of the trees, standing on the 4 m cells the caller lists.
    fn tree_group(
        at: [f32; 3],
        radius: f32,
        window: (f32, f32),
        crown: bool,
        cells: &[(i32, i32)],
    ) -> TreeGroup {
        TreeGroup {
            center: at,
            radius,
            lod_in: window.0,
            lod_out: window.1,
            crown,
            cells: cells.to_vec(),
        }
    }

    /// The bands of a gate run with one eye.
    fn gate(groups: &[TreeGroup], eye: [f32; 3]) -> Vec<HoleBand> {
        hole_bands(groups, &hole_cells(groups), &[eye])
    }

    fn band_holding(bands: &[HoleBand], from_m: f32) -> &HoleBand {
        bands
            .iter()
            .find(|band| band.from_m == Some(from_m))
            .expect("the band has to be there")
    }

    #[test]
    fn the_gate_counts_the_ground_between_two_windows_that_do_not_meet() {
        // The ground under a tree 50 m from the eye, covered by a crown that stops at 20 m and by
        // cards that only start at 60 m: nothing draws it, and that is a tree that is gone.
        let cells = [(12, 0), (13, 0)];
        let eye = [0.0, 1.1, 0.0];
        let gap = [
            tree_group([50.0, 5.0, 2.0], 3.0, (0.0, 20.0), true, &cells),
            tree_group([50.0, 5.0, 2.0], 3.0, (60.0, 900.0), false, &cells),
        ];
        let bands = gate(&gap, eye);
        let band = band_holding(&bands, 40.0);
        assert_eq!(band.cells, 2, "both cells are 50 m from the eye");
        assert_eq!(band.missing_centre, 2, "the centre rule has to see the hole");
        assert_eq!(band.missing_surface, 2, "and so does the surface rule");
        let report = DrawReport {
            holes: bands,
            ..DrawReport::default()
        };
        assert!(!report.holes_pass(), "a gap this wide cannot pass the gate");

        // The same two tiers as one group, sharing one sphere: the cards are in the draw list from
        // 43 m, so the ground is drawn under both rules.
        let met = [
            tree_group([50.0, 5.0, 2.0], 3.0, (0.0, 63.0), true, &cells),
            tree_group([50.0, 5.0, 2.0], 3.0, (43.0, 283.0), false, &cells),
        ];
        let bands = gate(&met, eye);
        let band = band_holding(&bands, 40.0);
        assert_eq!(band.cells, 2);
        assert_eq!(band.missing_centre, 0);
        assert_eq!(band.missing_surface, 0);
        let report = DrawReport {
            holes: bands,
            ..DrawReport::default()
        };
        assert!(report.holes_pass(), "tiers that meet leave no hole");
    }

    #[test]
    fn the_gate_only_asks_about_the_ground_under_a_crown() {
        // A group whose window holds the distance the game measures is drawn, however far the tree
        // is: what the window is compared with is the distance to the sphere, not to the tree.
        let cells = [(100, 0)];
        let groups = [tree_group([402.0, 5.0, 2.0], 4.0, (0.0, 904.0), true, &cells)];
        let bands = gate(&groups, [0.0, 1.1, 0.0]);
        let band = band_holding(&bands, 400.0);
        assert_eq!(band.cells, 1);
        assert_eq!(band.missing_centre, 0);
        assert_eq!(band.missing_surface, 0);

        // And the ground of a tree with no crown is not asked at all: the gate is about the trees
        // the car drives past.
        let cards_only = [tree_group([50.0, 5.0, 2.0], 3.0, (60.0, 900.0), false, &cells)];
        let bands = gate(&cards_only, [0.0, 1.1, 0.0]);
        assert!(
            bands.iter().all(|band| band.cells == 0),
            "ground with no crown on it is not a hole"
        );
    }
}
