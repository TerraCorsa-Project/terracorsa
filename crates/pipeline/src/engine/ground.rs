// SPDX-License-Identifier: AGPL-3.0-or-later

//! What grows on the verge: tufts of grass, low scrub, loose stones and rock outcrops.
//!
//! The aerial photo already paints the ground with the right colour, but from the driver's eye
//! it is a flat smear: at 0.5 m per texel there is no grain in it. The photo also says what that
//! ground is — dry grass, greener grass, scrub, bare earth or stone — and that is what decides
//! which pieces of clutter stand there and how thick they are. Everything within
//! [`MAX_FROM_SURFACE_M`] of the drivable surface is placed, and nothing on it: the shoulder and
//! the ditch belong to the road meshes.

use std::collections::HashMap;

use terracorsa_road_solver::square::Squared;

use super::forest::{self, GroundClass};
use super::*;

/// Side of a clutter LOD cell (m). One merged mesh per cell and batch, so the verge of a stretch
/// costs a handful of draw calls and stops being drawn once it is out of range.
const CLUTTER_LOD_CELL_M: f32 = 48.0;

/// Distance (m) past which a 30 cm tuft is a couple of pixels and not worth a draw call.
const CLUTTER_LOD_OUT_M: f32 = 150.0;

/// Pieces of clutter one merged mesh holds.
const CLUTTER_PER_BATCH: usize = 1_200;

/// Hard cap on the pieces of a stage, whatever its length.
const CLUTTER_MAX_INSTANCES: usize = 60_000;

/// Triangles the clutter may add to a stage. The build stops placing pieces when it is reached,
/// so a 20 km stage costs the same as a 4 km one.
pub(super) const CLUTTER_MAX_TRIANGLES: usize = 480_000;

/// Pieces per metre of route the build aims for, before the cap.
/// Pieces of verge cover the stage asks for, per metre of route. Ten left the verge a row of
/// isolated tufts with bare gravel between them, which is what a mown lawn looks like and not what
/// the edge of a mountain road looks like.
const CLUTTER_PER_METRE: f64 = 13.0;

/// Closest a piece may stand to the drivable surface (m).
pub(super) const MIN_FROM_SURFACE_M: f64 = 0.30;

/// Closest a loose stone may stand to the asphalt (m).
///
/// There is no stone a car can pass beside at thirty centimetres: a wheel that leaves the lane puts
/// it in the air, and the beam of a guardrail stands at the edge on which it would be leaning. A
/// stone lies at the foot of the slope, a metre and a half out.
pub(super) const STONE_CLEAR_OF_ASPHALT_M: f64 = 1.5;

/// Farthest a piece of clutter is placed from the drivable surface (m).
pub(super) const MAX_FROM_SURFACE_M: f64 = 15.0;

/// Spacing of the stations tried along the centreline (m).
const STATION_M: f64 = 0.7;

/// Candidates tried on each side of a station.
const CANDIDATES_PER_STATION: usize = 3;

/// Smallest distance between two pieces (m): three tufts on the same square texel read as one.
const SPACING_M: f64 = 0.30;

/// Steepness of the meshed ground (m/m) from which its foot collects stones: a rock face of the
/// cutting, off which the loose stone of the shot rock has fallen.
const STONE_FOOT_SLOPE: f64 = 0.85;

/// Reach (m) over which the steepness of the meshed ground is measured around a candidate.
const STONE_FOOT_REACH_M: f64 = 1.5;

/// What a piece of verge clutter is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum ClutterKind {
    /// Sun-bleached grass tuft, the card that fills a dry verge.
    TuftDry,
    /// Green grass tuft of the watered and shady stretches.
    TuftGreen,
    /// Low scrub clump of the dark green patches.
    Scrub,
    /// Thorny broom cushion of the open hillside.
    Broom,
    /// A loose stone.
    Pebble,
    /// A rock outcrop.
    Rock,
}

impl ClutterKind {
    /// Every kind, in the order the weight table of [`clutter_weights`] lists them.
    pub(super) const ALL: [Self; 6] = [
        Self::TuftDry,
        Self::TuftGreen,
        Self::Scrub,
        Self::Broom,
        Self::Pebble,
        Self::Rock,
    ];

    /// Atlas cell of [`terracorsa_ac_formats::GROUND_COVER_SIZE`] this kind is cut out of.
    fn atlas_cell(self) -> u32 {
        match self {
            Self::TuftDry => terracorsa_ac_formats::GROUND_CELL_TUFT_DRY,
            Self::TuftGreen => terracorsa_ac_formats::GROUND_CELL_TUFT_GREEN,
            Self::Scrub => terracorsa_ac_formats::GROUND_CELL_SCRUB,
            Self::Broom => terracorsa_ac_formats::GROUND_CELL_BROOM,
            Self::Pebble => terracorsa_ac_formats::GROUND_CELL_PEBBLE,
            Self::Rock => terracorsa_ac_formats::GROUND_CELL_ROCK,
        }
    }

    /// Whether the piece is a card (a plant) or a solid lump of stone.
    fn is_card(self) -> bool {
        matches!(
            self,
            Self::TuftDry | Self::TuftGreen | Self::Scrub | Self::Broom
        )
    }

    /// Whether the piece is a loose stone: it keeps clear of the asphalt and out of the villages.
    pub(super) fn is_stone(self) -> bool {
        matches!(self, Self::Pebble | Self::Rock)
    }

    /// Most triangles one piece costs in the `.kn5`. A card is two crossed planes, each one drawn
    /// from both sides, so it is visible whichever way the car comes at it; a stone is a ring of
    /// five to seven corners under a broken top, so the number is the widest of those rings.
    pub(super) fn triangles(self) -> usize {
        match self {
            Self::TuftDry | Self::TuftGreen | Self::Scrub | Self::Broom => 8,
            Self::Pebble => 7,
            Self::Rock => 21,
        }
    }

    /// Size `(width, height)` in metres of one piece, from two deterministic rolls.
    fn size_m(self, width_roll: f32, height_roll: f32) -> (f32, f32) {
        match self {
            Self::TuftDry | Self::TuftGreen => (
                0.70 + 0.70 * width_roll,
                0.34 + 0.36 * height_roll,
            ),
            Self::Scrub => (0.70 + 0.90 * width_roll, 0.40 + 0.50 * height_roll),
            Self::Broom => (0.60 + 0.70 * width_roll, 0.40 + 0.50 * height_roll),
            Self::Pebble => {
                let w = 0.13 + 0.32 * width_roll;
                (w, w * (0.42 + 0.20 * height_roll))
            }
            // A stone off a cutting runs from a cobble to a boulder a person could not lift: the
            // cube of the roll keeps the small ones common and the big ones rare.
            Self::Rock => {
                let w = 0.35 + 1.15 * width_roll * width_roll;
                (w, w * (0.40 + 0.45 * height_roll))
            }
        }
    }
}

/// One piece of clutter standing on the verge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct ClutterPlacement {
    /// Footprint centre, on the meshed ground.
    pub position: [f32; 3],
    pub kind: ClutterKind,
    pub width_m: f32,
    pub height_m: f32,
    pub rotation_rad: f32,
}

/// Where the clutter may stand: the ground the exporter meshes, the asphalt it paints and the
/// photo that says what grows there.
pub(super) struct ClutterSite<'a> {
    pub road_surface: &'a RoadSurfaceGrid,
    pub ground: &'a GroundSurfaceGrid,
    /// What the aerial photo shows; `None` without photo.
    pub photo: Option<&'a forest::ForestMask>,
}

/// Index of the weight row of a class, the last row being "no photo of this spot".
fn class_row(class: Option<GroundClass>) -> usize {
    match class {
        Some(GroundClass::DryGrass) => 0,
        Some(GroundClass::Grass) => 1,
        Some(GroundClass::Scrub) => 2,
        Some(GroundClass::BareEarth) => 3,
        Some(GroundClass::Stone) => 4,
        None => 5,
    }
}

/// How the six kinds share the ground of each class, in [`ClutterKind::ALL`] order.
///
/// Dry grass gets the dry tufts and the broom; greener grass gets both tufts; the scrub of the
/// photo gets scrub; bare earth is mostly stones with a few dry tufts in the cracks; stone is
/// stones and outcrops. Without a photo the mix is the one of the open hillside.
const CLUTTER_WEIGHTS: [[f32; 6]; 6] = [
    // TuftDry, TuftGreen, Scrub, Broom, Pebble, Rock
    [0.62, 0.08, 0.12, 0.15, 0.025, 0.005], // dry grass
    [0.34, 0.46, 0.14, 0.04, 0.016, 0.004], // grass
    [0.16, 0.10, 0.56, 0.14, 0.035, 0.005], // scrub
    [0.28, 0.06, 0.08, 0.04, 0.51, 0.03],   // bare earth
    [0.14, 0.04, 0.07, 0.05, 0.56, 0.14],   // stone
    [0.44, 0.20, 0.19, 0.12, 0.043, 0.007], // no photo
];

/// Share of the candidates of each class that actually get a piece of clutter: a scrub patch is
/// denser than a worn patch of earth, and a photograph of stone is mostly bare.
const CLUTTER_DENSITY: [f64; 6] = [0.86, 0.92, 0.95, 0.62, 0.55, 0.80];

/// How many pieces a stage may hold, from its length.
pub(super) fn clutter_budget(route_length_m: f64) -> usize {
    ((route_length_m * CLUTTER_PER_METRE).round() as usize).clamp(1_000, CLUTTER_MAX_INSTANCES)
}

/// Kind drawn for `roll` in `[0, 1)` from the weights of `class`.
pub(super) fn pick_clutter_kind(class: Option<GroundClass>, roll: f32) -> ClutterKind {
    let weights = CLUTTER_WEIGHTS[class_row(class)];
    let total: f32 = weights.iter().sum();
    let mut threshold = roll.clamp(0.0, 0.999_999) * total;
    for (index, weight) in weights.iter().enumerate() {
        if threshold < *weight {
            return ClutterKind::ALL[index];
        }
        threshold -= weight;
    }
    ClutterKind::TuftDry
}

/// The clutter of a stage: what stands on the verge of the route, from the photo and the meshes.
///
/// Stations walk the centreline of the route every [`STATION_M`]; on each side, a candidate is
/// thrown at an offset from the edge of the carriageway and kept when the photo says something
/// grows there, the ground is meshed, and the piece is neither on the drivable surface nor on top
/// of another piece. `photo` is what makes the yard of a bare patch stay bark and the patch of
/// scrub next to it fill with clumps.
pub(super) fn build_clutter(
    solved: &SolvedTrack,
    site: &ClutterSite<'_>,
    density_multiplier: f64,
) -> Vec<ClutterPlacement> {
    let budget = clutter_budget(solved.total_length_m);
    let density_mult = density_multiplier.clamp(0.25, 3.0);
    // The budget is spread over the whole route instead of being spent on its first kilometres:
    // a 20 km stage gets the same number of pieces as a 4 km one, only thinner.
    let wanted = (solved.total_length_m * CLUTTER_PER_METRE).max(1.0);
    let spread = (budget as f64 / wanted).clamp(0.0, 1.0);
    let mut out: Vec<ClutterPlacement> = Vec::with_capacity(budget);
    let mut triangles = 0usize;
    let mut spacing: HashMap<(i32, i32), Vec<[f64; 2]>> = HashMap::new();

    for pair in solved.centerline.windows(2) {
        if out.len() >= budget || triangles >= CLUTTER_MAX_TRIANGLES {
            break;
        }
        let (a, b) = (&pair[0], &pair[1]);
        // A street has kerbs and pavements, not a verge: the clutter of the stage belongs to the
        // country road. Mapped single trees still line the streets.
        if a.kind.is_urban() || b.kind.is_urban() {
            continue;
        }
        let dx = b.pos.x - a.pos.x;
        let dz = b.pos.z - a.pos.z;
        let len = (dx * dx + dz * dz).sqrt();
        if len < 1e-3 {
            continue;
        }
        // The streets of an open area come one after another: from the end of one to the start of
        // the next there is no verge.
        if len > super::STREET_BREAK_M {
            continue;
        }
        let (ux, uz) = (dx / len, dz / len);
        // Left-hand normal of the direction of travel.
        let (nx, nz) = (-uz, ux);
        let half_w = f64::from(a.width_m.max(b.width_m)) * 0.5;
        let stations = (len / STATION_M).ceil().max(1.0) as usize;
        'station: for station in 0..stations {
            if out.len() >= budget || triangles >= CLUTTER_MAX_TRIANGLES {
                break;
            }
            let t = (station as f64 + 0.5) / stations as f64;
            let cx = a.pos.x + dx * t;
            let cz = a.pos.z + dz * t;
            for (side_index, side) in [1.0_f64, -1.0].into_iter().enumerate() {
                // The shoulder and the ditch reach further than the nominal half width, so the
                // offset is nudged out until the painted road really is `target` away. The probe
                // stands the same distance off the centreline whatever candidate asks, so it is
                // measured once per side instead of once per piece.
                let probe = half_w + 1.0;
                let probe_m = site
                    .road_surface
                    .distance_m(cx + nx * side * probe, cz + nz * side * probe);
                for candidate in 0..CANDIDATES_PER_STATION {
                    if out.len() >= budget || triangles >= CLUTTER_MAX_TRIANGLES {
                        break 'station;
                    }
                    let seed = 0x51ed_2701
                        ^ (station as u64).wrapping_mul(0x9e37_79b9)
                        ^ (candidate as u64).wrapping_mul(0x85eb_ca6b)
                        ^ (side_index as u64).wrapping_mul(0xc2b2_ae35);
                    // How far from the painted road the piece stands: concentrated in the first
                    // metres of the verge, thinning into the field.
                    let roll = f64::from(tree_fraction(cx, cz, seed));
                    let target = MIN_FROM_SURFACE_M
                        + (MAX_FROM_SURFACE_M - MIN_FROM_SURFACE_M) * roll.powf(2.4);
                    let offset = probe + (target - probe_m).max(0.0);
                    let px = cx + nx * side * offset;
                    let pz = cz + nz * side * offset;
                    // The photo says what grows here, and how thick. At the foot of a rock face
                    // the stone rules: that is where the loose rock of the cutting piles up, and
                    // the photo of that strip is usually the shadow of the talud, which says
                    // nothing.
                    let class = site.photo.and_then(|mask| mask.ground_class(px, pz));
                    let rocky_foot = class != Some(GroundClass::Scrub)
                        && site.ground.slope_at(px, pz, STONE_FOOT_REACH_M) >= STONE_FOOT_SLOPE;
                    let ground_class = if rocky_foot {
                        Some(GroundClass::Stone)
                    } else {
                        class
                    };
                    let row = class_row(ground_class);
                    let share =
                        (CLUTTER_DENSITY[row] * density_mult * spread).clamp(0.0, 0.95);
                    if f64::from(tree_fraction(px, pz, seed ^ 0x2f6b_91d5)) > share {
                        continue;
                    }
                    let kind = pick_clutter_kind(
                        ground_class,
                        tree_fraction(px, pz, seed ^ 0x7c3d_1a95),
                    );
                    // Off the asphalt, the shoulder and the ditch under it, and a stone further out
                    // than a tuft: a lump of rock half a metre from the paint is a lump under the
                    // wheel of the first car that leaves the lane.
                    let from_surface = if probe_m >= target {
                        probe_m
                    } else {
                        site.road_surface.distance_m(px, pz)
                    };
                    let nearest = if kind.is_stone() {
                        STONE_CLEAR_OF_ASPHALT_M
                    } else {
                        MIN_FROM_SURFACE_M
                    };
                    if from_surface < nearest || from_surface > MAX_FROM_SURFACE_M {
                        continue;
                    }
                    // Nothing the exporter does not mesh: past the last terrain tile there is no
                    // ground to stand on.
                    let Some(y) = site.ground.height_at(px, pz) else {
                        continue;
                    };
                    if !y.is_finite() {
                        continue;
                    }
                    // No two pieces on the same palm of ground.
                    let cell = (
                        (px / 1.0).floor() as i32,
                        (pz / 1.0).floor() as i32,
                    );
                    let too_close = spacing
                        .get(&cell)
                        .is_some_and(|near| {
                            near.iter().any(|p| {
                                (p[0] - px).squared() + (p[1] - pz).squared()
                                    < SPACING_M * SPACING_M
                            })
                        });
                    if too_close {
                        continue;
                    }
                    if triangles + kind.triangles() > CLUTTER_MAX_TRIANGLES {
                        break 'station;
                    }
                    let (width_m, height_m) = kind.size_m(
                        tree_fraction(px, pz, seed ^ 0x11d4_c7e9),
                        tree_fraction(px, pz, seed ^ 0x4a2f_13b7),
                    );
                    spacing.entry(cell).or_default().push([px, pz]);
                    triangles += kind.triangles();
                    out.push(ClutterPlacement {
                        position: [px as f32, y, pz as f32],
                        kind,
                        width_m,
                        height_m,
                        rotation_rad: tree_fraction(px, pz, seed ^ 0x9e37_79b9)
                            * std::f32::consts::TAU,
                    });
                }
            }
        }
    }
    out
}

/// Triangles a set of pieces costs, for the log and the tests.
pub(super) fn clutter_triangles(pieces: &[ClutterPlacement]) -> usize {
    pieces.iter().map(|piece| piece.kind.triangles()).sum()
}

/// How many pieces of each kind, in [`ClutterKind::ALL`] order, for the log line.
pub(super) fn clutter_breakdown(pieces: &[ClutterPlacement]) -> [usize; 6] {
    let mut counts = [0usize; 6];
    for piece in pieces {
        if let Some(index) = ClutterKind::ALL.iter().position(|kind| *kind == piece.kind) {
            counts[index] += 1;
        }
    }
    counts
}

fn cell_tag(cell: i32) -> String {
    if cell < 0 {
        format!("m{}", cell.unsigned_abs())
    } else {
        cell.to_string()
    }
}

/// Merges the clutter of a group of the route into one node per LOD cell and batch.
///
/// One material (`mat_ground_cover`) covers every kind, so a cell is one draw call whatever grows
/// on it. The name carries no AC surface prefix: this is a visual mesh and must never become a
/// collision surface.
pub(super) fn append_clutter_meshes(
    scene: &mut Kn5Scene,
    pieces: &[ClutterPlacement],
    group: &str,
) {
    if pieces.is_empty() {
        return;
    }
    let material_id = default_material_index("mat_ground_cover");
    let mut cells: BTreeMap<(i32, i32), Vec<&ClutterPlacement>> = BTreeMap::new();
    for piece in pieces {
        let cx = (piece.position[0] / CLUTTER_LOD_CELL_M).floor() as i32;
        let cz = (piece.position[2] / CLUTTER_LOD_CELL_M).floor() as i32;
        cells.entry((cx, cz)).or_default().push(piece);
    }
    let mut meshes = Vec::with_capacity(cells.len());
    for ((cx, cz), cell) in cells {
        for (batch, chunk) in cell.chunks(CLUTTER_PER_BATCH).enumerate() {
            let mut vertices = Vec::with_capacity(chunk.len() * 16);
            let mut indices = Vec::with_capacity(chunk.len() * 24);
            for piece in chunk {
                if piece.kind.is_card() {
                    append_card_geometry(&mut vertices, &mut indices, piece);
                } else {
                    append_stone_geometry(&mut vertices, &mut indices, piece);
                }
            }
            let (tag_x, tag_z) = (cell_tag(cx), cell_tag(cz));
            let name = if group.is_empty() {
                format!("CLUTTER_c{tag_x}_{tag_z}_{batch}")
            } else {
                format!("CLUTTER_{group}_c{tag_x}_{tag_z}_{batch}")
            };
            let mut mesh = Kn5Mesh::visual(name, vertices, indices, material_id);
            mesh.lod_in = 0.0;
            // The game measures to the centre of the node: the radius is added so the range is
            // the one to its nearest tuft.
            mesh.lod_out = CLUTTER_LOD_OUT_M + mesh.bounding_sphere().1;
            // A tuft casts a shadow of a few centimetres: drawing ten thousand of them into the
            // shadow map costs more than the shade it adds.
            mesh.cast_shadows = false;
            meshes.push(mesh);
        }
    }
    if let Kn5Node::Dummy { children, .. } = &mut scene.root {
        children.extend(meshes.into_iter().map(Kn5Node::Mesh));
    }
}

/// Two crossed planes with the atlas cell of `piece`, each one drawn from both sides.
fn append_card_geometry(
    vertices: &mut Vec<Kn5Vertex>,
    indices: &mut Vec<u32>,
    piece: &ClutterPlacement,
) {
    let [u0, v0, u1, v1] = terracorsa_ac_formats::ground_cover_uv_inset(piece.kind.atlas_cell(), 0.02);
    let [x, y, z] = piece.position;
    let half = piece.width_m * 0.5;
    let top = y + piece.height_m;
    for plane in 0..2 {
        let angle = piece.rotation_rad + std::f32::consts::FRAC_PI_2 * plane as f32;
        let (sin, cos) = angle.sin_cos();
        let (ax, az) = (cos * half, sin * half);
        for winding in [false, true] {
            // The normal leans towards the sky: a card lit by its own face goes black as soon as
            // the sun is behind it, and a verge of black cards is worse than the flat photo. The
            // face seen from behind carries the mirrored normal, so its winding agrees with it.
            let side = if winding { -1.0 } else { 1.0 };
            let normal = normalised([-sin * 0.45 * side, 1.0, cos * 0.45 * side]);
            let base = vertices.len() as u32;
            if winding {
                vertices.push(Kn5Vertex::new([x + ax, y, z + az], normal, [u1, v1]));
                vertices.push(Kn5Vertex::new([x - ax, y, z - az], normal, [u0, v1]));
                vertices.push(Kn5Vertex::new([x - ax, top, z - az], normal, [u0, v0]));
                vertices.push(Kn5Vertex::new([x + ax, top, z + az], normal, [u1, v0]));
            } else {
                vertices.push(Kn5Vertex::new([x - ax, y, z - az], normal, [u0, v1]));
                vertices.push(Kn5Vertex::new([x + ax, y, z + az], normal, [u1, v1]));
                vertices.push(Kn5Vertex::new([x + ax, top, z + az], normal, [u1, v0]));
                vertices.push(Kn5Vertex::new([x - ax, top, z - az], normal, [u0, v0]));
            }
            indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
}

/// A pebble sitting on the ground: a ring of base points closed by an apex, or, for a rock, two
/// rings under a cap, so an outcrop reads as stone and not as a painted card.
///
/// The ring is not a regular hexagon: the number of sides and the radius of every corner come from
/// the position of the piece, so a verge full of stones shows a handful of different lumps instead
/// of the same one turned round, and the generation is still reproducible.
fn append_stone_geometry(
    vertices: &mut Vec<Kn5Vertex>,
    indices: &mut Vec<u32>,
    piece: &ClutterPlacement,
) {
    let [u0, v0, u1, v1] = terracorsa_ac_formats::ground_cover_uv_inset(piece.kind.atlas_cell(), 0.02);
    let [x, y, z] = piece.position;
    let roll = |seed: u64| -> f32 {
        tree_fraction(f64::from(x), f64::from(z), seed)
    };
    // Four silhouettes, so a heap of loose stone is a heap and not the same lump repeated: a lump
    // with a waist, a slab, a wedge and a block. The roll comes from where the stone stands, so it
    // keeps its shape from build to build and no two neighbours are the same.
    let variant = if piece.kind == ClutterKind::Rock {
        (roll(0x55a1_c3d7) * 4.0) as u32
    } else {
        0
    };
    let sides = if matches!(variant, 1 | 3) {
        4
    } else {
        5 + (roll(0x7a11_0c3d) * 3.0) as u32
    };
    let radius = piece.width_m * 0.5;
    let height = piece.height_m;
    let u_centre = (u0 + u1) * 0.5;
    let v_centre = (v0 + v1) * 0.5;
    let u_span = (u1 - u0) * 0.5;
    let v_span = (v1 - v0) * 0.5;
    // Planar UVs from the footprint, so the pebble bed of the atlas is read at the size of the
    // stone instead of squeezed into one texel.
    let uv_of = |dx: f32, dz: f32| {
        [
            u_centre + (dx / radius.max(1e-4)) * u_span * 0.9,
            v_centre - (dz / radius.max(1e-4)) * v_span * 0.9,
        ]
    };
    let ring = |ring_radius: f32, height_m: f32| -> Vec<[f32; 3]> {
        (0..sides)
            .map(|side| {
                let angle = piece.rotation_rad
                    + std::f32::consts::TAU * side as f32 / sides as f32;
                let (sin, cos) = angle.sin_cos();
                // A corner is a little further out or further in than its neighbours: a stone is
                // broken, not turned on a lathe.
                let jitter = 0.78
                    + 0.44 * tree_fraction(
                        f64::from(x + side as f32),
                        f64::from(z - side as f32),
                        0x3c9a_71b5,
                    );
                let radius = ring_radius * jitter;
                [
                    x + cos * radius,
                    y + height_m,
                    z + sin * radius,
                ]
            })
            .collect()
    };
    if piece.kind == ClutterKind::Rock {
        // The ring at the ground, the ring of the waist and the broken top: their heights and
        // widths are what tells a slab from a wedge and a block from a rounded lump.
        let (foot_h, waist_r, waist_h, top_dx, top_dz, top_h) = match variant {
            1 => (-0.10, 0.92, height * 0.55, 0.0, 0.0, height * 0.62),
            2 => (-0.05, 0.45, height * 0.50, radius * 0.35, -radius * 0.20, height),
            3 => (0.0, 0.86, height * 0.78, 0.0, 0.0, height * 0.82),
            _ => (-0.05, 0.62, height * 0.62, 0.0, 0.0, height),
        };
        let lower = ring(radius, foot_h);
        let upper = ring(radius * waist_r, waist_h);
        let top: [f32; 3] = [x + top_dx, y + top_h, z + top_dz];
        let base = vertices.len() as u32;
        for point in lower.iter().chain(upper.iter()) {
            let normal = normalised([
                point[0] - x,
                height * 0.35,
                point[2] - z,
            ]);
            let uv = uv_of(point[0] - x, point[2] - z);
            vertices.push(Kn5Vertex::new(*point, normal, uv));
        }
        let top_index = vertices.len() as u32;
        vertices.push(Kn5Vertex::new(top, [0.0, 1.0, 0.0], [u_centre, v0 + v_span * 0.2]));
        for side in 0..sides {
            let next = (side + 1) % sides;
            let (low_a, low_b) = (base + side, base + next);
            let (up_a, up_b) = (base + sides + side, base + sides + next);
            indices.extend([low_a, up_b, low_b, low_a, up_a, up_b]);
            indices.extend([up_a, top_index, up_b]);
        }
    } else {
        // A pebble: one ring under an apex.
        let lower = ring(radius, 0.0);
        let top: [f32; 3] = [x, y + height, z];
        let base = vertices.len() as u32;
        for point in &lower {
            let uv = uv_of(point[0] - x, point[2] - z);
            vertices.push(Kn5Vertex::new(*point, normalised([point[0] - x, height, point[2] - z]), uv));
        }
        let top_index = vertices.len() as u32;
        vertices.push(Kn5Vertex::new(top, [0.0, 1.0, 0.0], [u_centre, v0 + v_span * 0.2]));
        for side in 0..sides {
            let next = (side + 1) % sides;
            indices.extend([base + next, base + side, top_index]);
        }
    }
}

fn normalised(v: [f32; 3]) -> [f32; 3] {
    let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if length <= 1e-6 {
        return [0.0, 1.0, 0.0];
    }
    [v[0] / length, v[1] / length, v[2] / length]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn piece(kind: ClutterKind) -> ClutterPlacement {
        ClutterPlacement {
            position: [10.0, 300.0, 20.0],
            kind,
            width_m: kind.size_m(0.5, 0.5).0,
            height_m: kind.size_m(0.5, 0.5).1,
            rotation_rad: 0.7,
        }
    }

    #[test]
    fn the_budget_grows_with_the_stage_and_stops_at_the_cap() {
        assert!(clutter_budget(200.0) >= 1_000);
        let short = clutter_budget(1_000.0);
        let long = clutter_budget(3_000.0);
        assert!(long > short, "{long} vs {short}");
        assert_eq!(clutter_budget(90_000.0), CLUTTER_MAX_INSTANCES);
    }

    #[test]
    fn dry_ground_grows_tufts_and_a_stony_one_stones() {
        let share = |class: Option<GroundClass>, wanted: ClutterKind| {
            let hits = (0..1_000)
                .filter(|step| {
                    pick_clutter_kind(class, *step as f32 / 1_000.0) == wanted
                })
                .count();
            hits
        };
        // A dry pasture is mostly tufts, a photograph of stone is mostly stones and outcrops.
        assert!(
            share(Some(GroundClass::DryGrass), ClutterKind::TuftDry) > 500,
            "dry ground must be tufts"
        );
        let stones = share(Some(GroundClass::Stone), ClutterKind::Pebble)
            + share(Some(GroundClass::Stone), ClutterKind::Rock);
        assert!(stones > 550, "stony ground must be stones, got {stones}");
        // Every class shares the six kinds, none of them is ever empty.
        for class in [
            GroundClass::DryGrass,
            GroundClass::Grass,
            GroundClass::Scrub,
            GroundClass::BareEarth,
            GroundClass::Stone,
        ] {
            let kinds: std::collections::BTreeSet<ClutterKind> = (0..4_000)
                .map(|step| pick_clutter_kind(Some(class), step as f32 / 4_000.0))
                .collect();
            assert_eq!(kinds.len(), ClutterKind::ALL.len(), "{class:?} {kinds:?}");
        }
    }

    #[test]
    fn every_kind_costs_at_most_the_triangles_it_is_counted_with() {
        // The count is the budget of the tile: no placement of a piece may draw more than it.
        for kind in ClutterKind::ALL {
            for step in 0..12 {
                let mut one = piece(kind);
                one.position[0] += step as f32 * 3.7;
                one.position[2] += step as f32 * 1.9;
                let mut vertices = Vec::new();
                let mut indices = Vec::new();
                if kind.is_card() {
                    append_card_geometry(&mut vertices, &mut indices, &one);
                } else {
                    append_stone_geometry(&mut vertices, &mut indices, &one);
                }
                assert!(
                    indices.len() / 3 <= kind.triangles(),
                    "{kind:?} draws {} triangles over a budget of {}",
                    indices.len() / 3,
                    kind.triangles()
                );
                assert!(
                    vertices
                        .iter()
                        .all(|v| v.position.iter().all(|axis| axis.is_finite())),
                    "{kind:?} wrote a vertex off the numbers"
                );
            }
        }
    }

    #[test]
    fn a_bare_piece_is_never_named_like_a_collision_surface() {
        // A mesh whose name starts with a digit and a surface key is a physics surface in AC.
        let mut scene = Kn5Scene::with_default_assets().expect("default assets");
        let pieces: Vec<ClutterPlacement> = ClutterKind::ALL.iter().map(|k| piece(*k)).collect();
        append_clutter_meshes(&mut scene, &pieces, "0_0");
        let mut names = Vec::new();
        if let Kn5Node::Dummy { children, .. } = &scene.root {
            for child in children {
                if let Kn5Node::Mesh(mesh) = child {
                    names.push(mesh.name.clone());
                }
            }
        }
        assert!(!names.is_empty(), "the clutter must be written as meshes");
        for name in &names {
            assert!(name.starts_with("CLUTTER_"), "{name}");
            assert!(
                !terracorsa_ac_formats::is_physics_mesh_name(name),
                "{name} would give the verge a collision surface"
            );
        }
        // One material for every kind: a cell of the verge is one draw call.
        let materials: std::collections::BTreeSet<usize> = match &scene.root {
            Kn5Node::Dummy { children, .. } => children
                .iter()
                .filter_map(|child| match child {
                    Kn5Node::Mesh(mesh) => Some(mesh.material_id),
                    _ => None,
                })
                .collect(),
            _ => Default::default(),
        };
        assert_eq!(materials.len(), 1);
        let material = &scene.materials[*materials.iter().next().expect("material")];
        assert_eq!(material.name, "mat_ground_cover");
        assert!(material.alpha_tested, "a tuft card is cut out of its cell");
    }
}
