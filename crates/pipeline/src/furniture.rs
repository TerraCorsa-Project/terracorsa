// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Roadside-furniture audit of an exported track: edge posts, curve panels, curve warning plates,
//! safety barriers, village plates and kilometre posts, measured against the Spanish norms (the
//! adopted rules and their sources are written down in `docs/normas-carretera.md`).
//!
//! The audit reads nothing from the generator: it walks the `.kn5` files of a track folder, keeps
//! the meshes whose names say they are furniture, projects what it finds onto the AI line and then
//! answers, kilometre by kilometre and side by side, whether the furniture is where the norm wants
//! it. The only data it assumes is the AI line (`ai/fast_lane.ai`), which every exported track has.
//!
//! What each mesh name contributes:
//!
//! - `POST_delineator_*` (`1POST_delineator_*` in older exports): the white edge posts. One mesh holds every post of a corridor, so the
//!   posts are recovered by clustering its vertices; each cluster is one post.
//! - `guardrail_l_*` / `guardrail_r_*`: the visual beam of a barrier. Its vertices say which
//!   stations of the line are protected; `1WALL_guardrail_*` is the collider of the same run and is
//!   ignored so the length is not counted twice.
//! - `parapet_l_*` / `parapet_r_*`: the stone parapet of an unpaved track. It is containment as
//!   well, but it is not a bionda: its metres are not counted as barrier metres.
//! - `1WALL_bridge_parapet_*`: the parapet of a bridge deck, containment of the same kind.
//! - `PROP_SIGNS_*`: every plate painted from the sign atlas, merged into one mesh per chunk. The
//!   atlas cell of a triangle's texture coordinates is what says which plate it is.
//! - `PROP_SIGNS_TOWN_<slot>`: the painted `S-500` (even slot) and `S-510` (odd slot) plates.
//! - `PROP_SIGN_BOARDS_<slot>`: the painted `S-200` / `S-574` direction boards.
//! - `stage_kilometre_posts_*`: the kilometre plates of a rally stage.
//! - `^[0-9]+GRASS*`: the ground beside the road, kept as a coarse grid of its lowest height so the
//!   audit can ask how far the ground falls away at a given station.

use std::collections::BTreeMap;
use std::path::PathBuf;

use serde::{Deserialize, Serialize};
use terracorsa_road_solver::props::SignFace;
use terracorsa_road_solver::town::{TownMask, TOWN_GAP_M, TOWN_KERB_REACH_M};
use terracorsa_road_solver::{delineator_spacing_m, GUARDRAIL_DROP_THRESHOLD_M};

use crate::curve_signs::{plan_curve_furniture, BendMeasure};
use crate::sign_rules::SPAIN_SIGN_RULES;

/// Distance along the line between two stations, in metres.
pub const STATION_STEP_M: f32 = 1.0;

/// How far beside the line a furniture piece may stand and still belong to this track, in metres.
/// Beyond this it is furniture of another road the stage runs next to.
pub const FURNITURE_REACH_M: f32 = 14.0;

/// Half the side of the cell used to cluster the vertices of a merged mesh into one piece.
pub const POST_CLUSTER_CELL_M: f32 = 0.35;

/// Half the side of the cell used to cluster the triangles of a plate into one plate.
pub const PLATE_CLUSTER_CELL_M: f32 = 0.75;

/// How far beside the line a house may stand and still make the stretch a travesía, in metres.
///
/// The same number the generator plants its edge posts with: [`terracorsa_road_solver::town`] holds
/// the one definition of a street both sides read.
pub const URBAN_HOUSE_REACH_M: f32 = terracorsa_road_solver::town::TOWN_HOUSE_REACH_M as f32;

/// How far beside the line a barrier has to be to count as protecting that station, in metres.
pub const GUARDRAIL_LATERAL_M: f32 = 4.0;

/// Longest stretch between two vertices of the same barrier run that is read as protected, in
/// metres.
///
/// The audit walks the line every [`STATION_STEP_M`] and takes the nearest station of every vertex
/// of the barrier mesh, so a run drawn one vertex per station of the road leaves two to five
/// metres between vertices unmarked. Those metres are behind the same wall. The gap a barrier
/// really leaves is never this short: the beam ramps down over eight metres and a run keeps eight
/// clear at a junction.
pub const BARRIER_VERTEX_SPAN_M: f32 = 6.0;

/// Longest stretch between two vertices of the untouched carriageway of a track that is read as the
/// same firm, in metres.
///
/// The core of a carriageway is one triangle strip per tile and not a station by station ribbon, so
/// the vertices of a dirt or gravel road fall a good ten metres apart on the straights. The metres
/// between them are the same dirt: reading them as asphalt would ask for the edge posts and the
/// curve panels of a paved road in the middle of a mountain track.
pub const UNPAVED_VERTEX_SPAN_M: f32 = 14.0;

/// Where the drop is measured, in metres from the centre of the carriageway: about four metres
/// beyond the edge of a conventional road, which is where the generator probes it too.
pub const DROP_PROBE_LATERAL_M: f32 = 8.0;

/// A gap between two posts of the same side counts as a hole in the balizamiento above twice the
/// spacing the norm asks for at that radius.
pub const GAP_FACTOR: f32 = 2.0;

/// Shortest arc that counts as a bend, in metres: anything shorter is a kink of the polyline. The
/// same floor the generator uses, so both see the same bend list.
pub const BEND_MIN_ARC_M: f32 = 15.0;

/// Smallest total turn of a bend, in radians (17°). Norma 8.1-IC §8.3 only signs a curve when the
/// speed drops more than 15 km/h through it, and a bend that turns less than this one does not.
pub const BEND_MIN_TURN_RAD: f32 = 0.30;

/// Two stretches of sharp line closer than this are the same bend, in metres.
pub const BEND_MERGE_GAP_M: f32 = 25.0;

/// A chevron panel within this distance of a bend's span belongs to that bend, in metres.
pub const BEND_CHEVRON_REACH_M: f32 = 20.0;

/// Window before a bend where its warning sign has to stand, in metres (Norma 8.1-IC §4.4.1.1
/// asks for 150 to 250 m with a 50 m floor; the audit accepts the whole corridor and then reports
/// how far the sign actually is).
pub const WARNING_WINDOW_M: (f32, f32) = (250.0, 10.0);

/// Below this many panels a bend is balizado but too thinly to be read at speed (Norma 8.1-IC
/// §8.5 asks the driver to see three to five panels at once). The rule itself lives in
/// [`crate::curve_signs`], where the generator reads it too.
pub const MIN_PANELS_PER_BEND: usize = crate::curve_signs::MIN_PANELS_PER_BEND;

/// The band of the atlas used by the painted ground plate of a town name, in metres, is not needed:
/// every painted plate is classified by the material of the mesh it came in.

/// Which side of the carriageway a piece of furniture stands on, seen from the driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    Left,
    Right,
}

impl Side {
    /// Index into the two-element arrays of the report.
    pub fn index(self) -> usize {
        match self {
            Side::Left => 0,
            Side::Right => 1,
        }
    }
}

/// One station of the AI line: where it is, how high, and where it goes.
#[derive(Debug, Clone, Copy)]
struct Station {
    x: f32,
    z: f32,
    y: f32,
    tangent: [f32; 2],
    /// Local radius of the bend through this station, `f32::INFINITY` on a straight.
    radius: f32,
    /// `true` when the line turns to the driver's right here.
    turns_right: bool,
}

/// The AI line resampled every [`STATION_STEP_M`], with a grid to answer "which station is this
/// point beside".
pub struct TrackLine {
    stations: Vec<Station>,
    grid: BTreeMap<(i32, i32), Vec<u32>>,
}

/// Side of the grid cell used by [`TrackLine::nearest`], in metres.
const LINE_GRID_M: f32 = 16.0;

impl TrackLine {
    /// Resamples `points` every [`STATION_STEP_M`]. `None` when the line has no length.
    pub fn new(points: &[[f32; 3]], step_m: f32) -> Option<Self> {
        if points.len() < 2 {
            return None;
        }
        let step = step_m.max(0.25);
        // Cumulative distance of each input point.
        let mut along = Vec::with_capacity(points.len());
        let mut travelled = 0.0_f32;
        along.push(0.0_f32);
        for pair in points.windows(2) {
            travelled += (pair[1][0] - pair[0][0]).hypot(pair[1][2] - pair[0][2]);
            along.push(travelled);
        }
        let total = travelled;
        if total < step {
            return None;
        }
        let count = (total / step).floor() as usize + 1;

        let sample = |s: f32| -> [f32; 3] {
            // First input point at or past `s`.
            let mut hi = 1usize;
            while hi < along.len() - 1 && along[hi] < s {
                hi += 1;
            }
            let lo = hi - 1;
            let span = (along[hi] - along[lo]).max(1e-6);
            let t = ((s - along[lo]) / span).clamp(0.0, 1.0);
            [
                points[lo][0] + (points[hi][0] - points[lo][0]) * t,
                points[lo][1] + (points[hi][1] - points[lo][1]) * t,
                points[lo][2] + (points[hi][2] - points[lo][2]) * t,
            ]
        };

        let mut raw: Vec<[f32; 3]> = (0..count).map(|i| sample(i as f32 * step)).collect();
        // The last station sits on the end of the line even when the step does not divide it.
        raw.push(sample(total));

        let mut stations = Vec::with_capacity(raw.len());
        for (i, point) in raw.iter().enumerate() {
            let ahead = raw[(i + 1).min(raw.len() - 1)];
            let behind = raw[i.saturating_sub(1)];
            let dx = ahead[0] - behind[0];
            let dz = ahead[2] - behind[2];
            let len = (dx * dx + dz * dz).sqrt().max(1e-6);
            stations.push(Station {
                x: point[0],
                y: point[1],
                z: point[2],
                tangent: [dx / len, dz / len],
                radius: f32::INFINITY,
                turns_right: false,
            });
        }
        let mut line = Self {
            stations,
            grid: BTreeMap::new(),
        };
        line.measure_curvature();
        let mut grid: BTreeMap<(i32, i32), Vec<u32>> = BTreeMap::new();
        for (i, station) in line.stations.iter().enumerate() {
            grid.entry(cell_of(station.x, station.z, LINE_GRID_M))
                .or_default()
                .push(i as u32);
        }
        line.grid = grid;
        Some(line)
    }

    /// Radius of the circle through the three stations a half-window away, and which way it turns.
    /// A window of `8 m` each side is the one the generator measures with, so the bend list the
    /// audit argues about is the generator's: tighter samples make every polyline look like a
    /// switchback, wider ones swallow a hairpin.
    fn measure_curvature(&mut self) {
        const HALF_WINDOW_STATIONS: usize = 8;
        let count = self.stations.len();
        for i in 0..count {
            let lo = i.saturating_sub(HALF_WINDOW_STATIONS);
            let hi = (i + HALF_WINDOW_STATIONS).min(count - 1);
            if hi - lo < 4 {
                continue;
            }
            let (a, b, c) = (self.stations[lo], self.stations[i], self.stations[hi]);
            let (ax, az) = (a.x, a.z);
            let (bx, bz) = (b.x, b.z);
            let (cx, cz) = (c.x, c.z);
            let area2 = (bx - ax) * (cz - az) - (bz - az) * (cx - ax);
            let ab = (bx - ax).hypot(bz - az);
            let bc = (cx - bx).hypot(cz - bz);
            let ca = (ax - cx).hypot(az - cz);
            if ab < 1.0 || bc < 1.0 || ca < 1.0 || area2.abs() < 1e-3 {
                self.stations[i].radius = f32::INFINITY;
                continue;
            }
            let radius = (ab * bc * ca) / (2.0 * area2.abs());
            self.stations[i].radius = radius;
            self.stations[i].turns_right = area2 < 0.0;
        }
    }

    /// Number of stations on the line.
    pub fn station_count(&self) -> usize {
        self.stations.len()
    }

    /// Distance of the last station from the first, in metres.
    pub fn length_m(&self) -> f32 {
        (self.stations.len() as f32 - 1.0) * STATION_STEP_M
    }

    /// The point, height, tangent and radius of station `index`.
    pub fn station(&self, index: usize) -> Option<([f32; 3], [f32; 2], f32)> {
        self.stations
            .get(index)
            .map(|s| ([s.x, s.y, s.z], s.tangent, s.radius))
    }

    /// Height of station `index`.
    pub fn height(&self, index: usize) -> Option<f32> {
        self.stations.get(index).map(|s| s.y)
    }

    /// Whether the line turns to the driver's right at station `index`.
    pub fn turns_right(&self, index: usize) -> bool {
        self.stations.get(index).is_some_and(|s| s.turns_right)
    }

    /// Nearest station to `(x, z)` and the signed lateral distance to it, positive on the driver's
    /// right. `None` when the point is farther than `reach_m` from the line.
    pub fn nearest(&self, x: f32, z: f32, reach_m: f32) -> Option<(usize, f32, f32)> {
        let cell = cell_of(x, z, LINE_GRID_M);
        let rings = (reach_m / LINE_GRID_M).ceil() as i32 + 1;
        let mut best: Option<(usize, f32)> = None;
        for ring in 0..=rings {
            for cx in (cell.0 - ring)..=(cell.0 + ring) {
                for cz in (cell.1 - ring)..=(cell.1 + ring) {
                    // Only the ring's border: what is inside it was already visited.
                    if ring > 0
                        && (cx, cz) != (cell.0 - ring, cell.1 - ring)
                        && (cx, cz) != (cell.0 - ring, cell.1 + ring)
                        && (cx, cz) != (cell.0 + ring, cell.1 - ring)
                        && (cx, cz) != (cell.0 + ring, cell.1 + ring)
                        && cx > cell.0 - ring
                        && cx < cell.0 + ring
                        && cz > cell.1 - ring
                        && cz < cell.1 + ring
                    {
                        continue;
                    }
                    let Some(indices) = self.grid.get(&(cx, cz)) else {
                        continue;
                    };
                    for &index in indices {
                        let station = &self.stations[index as usize];
                        let d = (station.x - x).hypot(station.z - z);
                        if best.is_none_or(|(_, bd)| d < bd) {
                            best = Some((index as usize, d));
                        }
                    }
                }
            }
            // One ring beyond the one that found something is enough to be sure it is the nearest.
            if best.is_some_and(|(_, d)| d <= (ring as f32) * LINE_GRID_M) {
                break;
            }
        }
        let (index, distance) = best?;
        if distance > reach_m {
            return None;
        }
        let station = &self.stations[index];
        let lateral = (x - station.x) * -station.tangent[1] + (z - station.z) * station.tangent[0];
        Some((index, lateral, distance))
    }

    /// Distance along the line of the point closest to `(x, z)`, interpolated inside the segment it
    /// falls on, with the station it stands beside and its lateral offset (positive on the driver's
    /// right).
    ///
    /// [`TrackLine::nearest`] answers with the station a piece of furniture is nearest to, which is
    /// all the post clustering needs; a plate standing five metres off a tight bend is nearest to a
    /// station that its own perpendicular foot is not on, and the metre of quantisation that follows
    /// folds two panels of a battery onto the same station. The plates are measured with this one.
    pub fn along_m(&self, x: f32, z: f32, reach_m: f32) -> Option<(usize, f32, f32)> {
        let (index, lateral, distance) = self.nearest(x, z, reach_m)?;
        let mut best = (distance, index, index as f32 * STATION_STEP_M, lateral);
        for first in [index.saturating_sub(1), index] {
            let Some(next) = self.stations.get(first + 1) else {
                continue;
            };
            let current = &self.stations[first];
            let (dx, dz) = (next.x - current.x, next.z - current.z);
            let len2 = dx * dx + dz * dz;
            if len2 < 1e-6 {
                continue;
            }
            let t = (((x - current.x) * dx + (z - current.z) * dz) / len2).clamp(0.0, 1.0);
            let foot = [current.x + dx * t, current.z + dz * t];
            let off = (x - foot[0]).hypot(z - foot[1]);
            if off < best.0 {
                let lateral =
                    (x - current.x) * -current.tangent[1] + (z - current.z) * current.tangent[0];
                best = (
                    off,
                    (first as f32 + t).round() as usize,
                    (first as f32 + t) * STATION_STEP_M,
                    lateral,
                );
            }
        }
        Some((best.1, best.3, best.2))
    }

    /// Whether `(x, z)` lies within `reach_m` of the line, without asking for the exact station.
    pub fn within(&self, x: f32, z: f32, reach_m: f32) -> bool {
        self.nearest(x, z, reach_m).is_some()
    }

    /// `(start, end)` stations of every bend sharper than `radius_limit`, merged when the two are
    /// closer than [`BEND_MERGE_GAP_M`] and of the same hand, and dropped when the arc is shorter
    /// than [`BEND_MIN_ARC_M`] or turns less than [`BEND_MIN_TURN_RAD`].
    pub fn bends(&self, radius_limit: f32) -> Vec<(usize, usize)> {
        let mut raw: Vec<(usize, usize)> = Vec::new();
        let mut run: Option<(usize, usize)> = None;
        for (i, station) in self.stations.iter().enumerate() {
            // A sharp stretch that changes hand at an inflection is two bends, not one: a right
            // curve followed by a left one is not a 270° sweep.
            let continues = run.is_some_and(|(start, _)| {
                self.stations
                    .get(start)
                    .is_none_or(|first| first.turns_right == station.turns_right)
            });
            if station.radius <= radius_limit && continues {
                run = match run {
                    Some((start, _)) => Some((start, i)),
                    None => Some((i, i)),
                };
            } else if let Some((start, end)) = run.take() {
                raw.push((start, end));
                if station.radius <= radius_limit {
                    run = Some((i, i));
                }
            } else if station.radius <= radius_limit {
                run = Some((i, i));
            }
        }
        if let Some((start, end)) = run {
            raw.push((start, end));
        }
        let mut merged: Vec<(usize, usize)> = Vec::with_capacity(raw.len());
        for (start, end) in raw {
            let same_hand = merged.last().is_some_and(|last| {
                self.stations
                    .get(last.0)
                    .zip(self.stations.get(start))
                    .is_some_and(|(a, b)| a.turns_right == b.turns_right)
            });
            match merged.last_mut() {
                Some(last)
                    if same_hand
                        && (start as f32 - last.1 as f32) * STATION_STEP_M <= BEND_MERGE_GAP_M =>
                {
                    last.1 = end;
                }
                _ => merged.push((start, end)),
            }
        }
        // A tight hairpin can show the same turn twice, once per half-window; a bend needs an arc
        // and a turn a driver would call a bend, which is the same pair of conditions the sign
        // rules use before they post anything.
        merged.retain(|(start, end)| {
            let arc = (end - start) as f32 * STATION_STEP_M;
            if arc < BEND_MIN_ARC_M {
                return false;
            }
            let (Some(a), Some(b)) = (self.stations.get(*start), self.stations.get(*end)) else {
                return false;
            };
            let dot = a.tangent[0] * b.tangent[0] + a.tangent[1] * b.tangent[1];
            dot.clamp(-1.0, 1.0).acos() >= BEND_MIN_TURN_RAD
        });
        merged
    }
}

fn cell_of(x: f32, z: f32, cell: f32) -> (i32, i32) {
    ((x / cell).floor() as i32, (z / cell).floor() as i32)
}

/// The ground beside the road, on a coarse grid.
///
/// Keeping every grass triangle of a 40 km stage would cost a gigabyte; keeping the mean height of
/// each 2 m cell answers the only question the audit asks of the ground — how far it falls away
/// beside the road — and stays flat in memory. The mean and not the lowest vertex, because on a
/// slope the minimum of a cell drags the answer downhill and would make every hillside look like an
/// embankment.
#[derive(Debug, Default, Clone)]
pub struct GroundGrid {
    cells: BTreeMap<(i32, i32), (f32, u32)>,
}

/// Side of a ground cell, in metres.
const GROUND_CELL_M: f32 = 2.0;

impl GroundGrid {
    /// Adds one triangle by dropping its vertices into the cells they fall in.
    fn add_triangle(&mut self, triangle: [[f32; 3]; 3]) {
        for vertex in triangle {
            let key = cell_of(vertex[0], vertex[2], GROUND_CELL_M);
            let entry = self.cells.entry(key).or_insert((0.0, 0));
            entry.0 += vertex[1];
            entry.1 += 1;
        }
    }

    /// Height of the ground at `(x, z)`: the mean of the cell it falls in.
    pub fn height_at(&self, x: f32, z: f32) -> Option<f32> {
        let (sum, count) = *self.cells.get(&cell_of(x, z, GROUND_CELL_M))?;
        (count > 0).then(|| sum / count as f32)
    }

    /// Cells the grid holds.
    pub fn cell_count(&self) -> usize {
        self.cells.len()
    }
}

/// One painted plate found in the track.
#[derive(Debug, Clone, Copy)]
pub struct PlacedPanel {
    pub pos: [f32; 3],
    pub face: SignFace,
}

/// Everything the audit keeps from the `.kn5` files of one track folder.
#[derive(Debug, Default, Clone)]
pub struct FurnitureScene {
    /// Centre of each white edge post.
    pub delineators: Vec<[f32; 3]>,
    /// Every plate and board the track paints.
    pub panels: Vec<PlacedPanel>,
    /// Vertices of the barrier beams (the visual mesh, not its collider).
    pub guardrail_vertices: Vec<[f32; 3]>,
    /// Vertices of the bridge parapets: on a bridge the parapet is the containment, so neither an
    /// edge post nor a barrier belongs there.
    pub parapet_vertices: Vec<[f32; 3]>,
    /// Centre of each kilometre plate.
    pub kilometre_posts: Vec<[f32; 3]>,
    /// Vertices of the kerbs and pavements: a street with a kerb is a travesía, which carries no
    /// edge posts and needs no barrier.
    pub kerb_vertices: Vec<[f32; 3]>,
    /// Vertices of the unpaved carriageway (`1DIRT_core_*`, `1GRAVEL_core_*`, `1SAND_core_*`): a
    /// track is not balized with edge posts and its bends are judged at the speed of its surface.
    pub unpaved_vertices: Vec<[f32; 3]>,
    /// Vertices of the houses. They stand back from the kerb, so the audit looks for them a little
    /// wider out than for a kerb before it calls a stretch built-up.
    pub house_vertices: Vec<[f32; 3]>,
    /// Lowest ground beside the corridor.
    pub ground: GroundGrid,
    /// Names of the meshes that contributed, for the report.
    pub mesh_names: Vec<String>,
}

impl FurnitureScene {
    /// Sorts one mesh of the track into the scene by its name.
    ///
    /// `uvs` is only needed by the atlas-painted plates (`PROP_SIGNS_*`): the cell a triangle's
    /// texture coordinates fall in is the plate it paints.
    pub fn add_mesh(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) {
        let lower = name.to_ascii_lowercase();
        if is_delineator_mesh_name(&lower) {
            self.mesh_names.push(name.to_string());
            for centre in cluster_vertices(positions, POST_CLUSTER_CELL_M) {
                self.delineators.push(centre);
            }
            return;
        }
        if lower.starts_with("guardrail_l") || lower.starts_with("guardrail_r") {
            self.mesh_names.push(name.to_string());
            self.guardrail_vertices.extend_from_slice(positions);
            return;
        }
        if lower.starts_with("1wall_bridge_parapet")
            || lower.starts_with("parapet_l")
            || lower.starts_with("parapet_r")
        {
            self.parapet_vertices.extend_from_slice(positions);
            return;
        }
        if is_kerb_mesh_name(name) {
            self.kerb_vertices.extend_from_slice(positions);
            return;
        }
        if is_unpaved_core_mesh_name(name) {
            self.unpaved_vertices.extend_from_slice(positions);
            return;
        }
        if is_building_mesh_name(name) {
            self.house_vertices.extend_from_slice(positions);
            return;
        }
        if lower.starts_with("stage_kilometre") {
            self.mesh_names.push(name.to_string());
            for centre in cluster_vertices(positions, POST_CLUSTER_CELL_M) {
                self.kilometre_posts.push(centre);
            }
            return;
        }
        if let Some(rest) = name.strip_prefix("PROP_SIGNS_TOWN_") {
            self.mesh_names.push(name.to_string());
            let slot = rest.split('_').next().and_then(|s| s.parse::<u32>().ok());
            // One town gets two plates, entry then exit; the pipeline names them `2 * index + exit`.
            let face = match slot.map(|slot| slot % 2 == 0) {
                Some(true) => Some(SignFace::TownEntry),
                Some(false) => Some(SignFace::TownExit),
                None => None,
            };
            if let Some(face) = face {
                for centre in cluster_vertices(positions, PLATE_CLUSTER_CELL_M) {
                    self.panels.push(PlacedPanel { pos: centre, face });
                }
            }
            return;
        }
        if lower.starts_with("prop_sign_boards") {
            self.mesh_names.push(name.to_string());
            for centre in cluster_vertices(positions, PLATE_CLUSTER_CELL_M) {
                self.panels.push(PlacedPanel {
                    pos: centre,
                    face: SignFace::DirectionBoard,
                });
            }
            return;
        }
        if lower.starts_with("prop_signs") {
            self.mesh_names.push(name.to_string());
            if let Some(uvs) = uvs {
                self.add_atlas_plates(positions, uvs, indices);
            }
            return;
        }
        if is_grass_mesh_name(name) {
            for triangle in indices.chunks_exact(3) {
                let corners = [
                    positions[triangle[0] as usize],
                    positions[triangle[1] as usize],
                    positions[triangle[2] as usize],
                ];
                self.ground.add_triangle(corners);
            }
        }
    }

    /// Adds one triangle of the ground beside the road, for callers that already have triangles
    /// instead of a `.kn5` to read.
    pub fn add_ground_triangle(&mut self, triangle: [[f32; 3]; 3]) {
        self.ground.add_triangle(triangle);
    }

    /// Splits an atlas-painted mesh into plates: every triangle says, through its atlas cell, which
    /// plate it belongs to, and the triangles of one plate are the ones that share a cell and stand
    /// within [`PLATE_CLUSTER_CELL_M`] of each other.
    fn add_atlas_plates(&mut self, positions: &[[f32; 3]], uvs: &[[f32; 2]], indices: &[u32]) {
        if uvs.len() != positions.len() {
            return;
        }
        let mut by_face: BTreeMap<u16, Vec<[f32; 3]>> = BTreeMap::new();
        for triangle in indices.chunks_exact(3) {
            let (a, b, c) = (triangle[0] as usize, triangle[1] as usize, triangle[2] as usize);
            let cell = atlas_cell_of(uvs[a], uvs[b], uvs[c]);
            let Some(face) = SignFace::from_atlas_index(cell) else {
                continue;
            };
            let centre = [
                (positions[a][0] + positions[b][0] + positions[c][0]) / 3.0,
                (positions[a][1] + positions[b][1] + positions[c][1]) / 3.0,
                (positions[a][2] + positions[b][2] + positions[c][2]) / 3.0,
            ];
            by_face.entry(face_key(face)).or_default().push(centre);
        }
        for (key, centres) in by_face {
            let Some(face) = face_of_key(key) else {
                continue;
            };
            for centre in cluster_vertices(&centres, PLATE_CLUSTER_CELL_M) {
                self.panels.push(PlacedPanel { pos: centre, face });
            }
        }
    }

    /// Reads the furniture out of every `.kn5` in `paths`.
    ///
    /// The ground of the terrain meshes is only kept within `corridor_m` of `line`: a whole stage
    /// carries millions of grass triangles and the audit only asks about the few metres beside the
    /// carriageway.
    pub fn from_kn5_files(
        paths: &[PathBuf],
        line: &TrackLine,
        corridor_m: f32,
    ) -> Result<Self, terracorsa_ac_formats::AcFormatsError> {
        let mut collector = FurnitureCollector::new(line, corridor_m);
        for path in paths {
            terracorsa_ac_formats::kn5_read::visit_kn5(path, &mut collector)?;
            collector.end_file();
        }
        Ok(collector.finish())
    }
}

/// [`terracorsa_ac_formats::kn5_read::Kn5Visitor`] that builds a [`FurnitureScene`] from the
/// meshes it is shown, so the furniture can be read in the same walk as other checks.
///
/// The ground of the terrain meshes is only kept within `corridor_m` of the line, and the ground
/// of a file joins the scene when [`FurnitureCollector::end_file`] says the file is over.
pub struct FurnitureCollector<'a> {
    scene: FurnitureScene,
    line: &'a TrackLine,
    corridor_m: f32,
    ground: Vec<[[f32; 3]; 3]>,
}

impl<'a> FurnitureCollector<'a> {
    pub fn new(line: &'a TrackLine, corridor_m: f32) -> Self {
        Self {
            scene: FurnitureScene::default(),
            line,
            corridor_m,
            ground: Vec::new(),
        }
    }

    /// Adds the ground kept from the file just walked to the scene.
    pub fn end_file(&mut self) {
        for triangle in self.ground.drain(..) {
            self.scene.ground.add_triangle(triangle);
        }
    }

    /// The scene read so far (the ground of a file not ended yet is left out).
    pub fn finish(self) -> FurnitureScene {
        self.scene
    }
}

impl terracorsa_ac_formats::kn5_read::Kn5Visitor for FurnitureCollector<'_> {
    fn wants_mesh(&mut self, name: &str) -> bool {
        is_furniture_mesh_name(name) || is_grass_mesh_name(name)
    }

    fn wants_uv(&self) -> bool {
        true
    }

    fn mesh(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        self.mesh_uv(name, positions, None, indices)
    }

    fn mesh_uv(
        &mut self,
        name: &str,
        positions: &[[f32; 3]],
        uvs: Option<&[[f32; 2]]>,
        indices: &[u32],
    ) -> terracorsa_ac_formats::Result<()> {
        if !is_grass_mesh_name(name) {
            self.scene
                .add_mesh(name, positions, Some(uvs.unwrap_or(&[])), indices);
            return Ok(());
        }
        let (line, corridor_m) = (self.line, self.corridor_m);
        // Every sixty-fourth vertex is enough to tell a tile beside the line from one that is
        // kilometres away, which is what the terrain is mostly made of.
        if !positions
            .iter()
            .step_by(64)
            .any(|point| line.within(point[0], point[2], corridor_m))
        {
            return Ok(());
        }
        for triangle in indices.chunks_exact(3) {
            let corners = [
                positions[triangle[0] as usize],
                positions[triangle[1] as usize],
                positions[triangle[2] as usize],
            ];
            let centre = [
                (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
                (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
            ];
            if line.within(centre[0], centre[1], corridor_m) {
                self.ground.push(corners);
            }
        }
        Ok(())
    }

    fn dummy(&mut self, _name: &str, _transform: [f32; 16]) {}
}

/// Whether a lower-cased mesh name holds delineator posts: `POST_delineator_*` today, and the
/// `1POST_delineator_*` of tracks exported before the posts lost their physics prefix.
fn is_delineator_mesh_name(lower: &str) -> bool {
    lower.starts_with("post_delineator") || lower.starts_with("1post_delineator")
}

/// Whether a mesh name is furniture the audit reads.
pub fn is_furniture_mesh_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    is_delineator_mesh_name(&lower)
        || lower.starts_with("guardrail_l")
        || lower.starts_with("guardrail_r")
        || lower.starts_with("stage_kilometre")
        || lower.starts_with("prop_signs")
        || lower.starts_with("prop_sign_boards")
        || lower.starts_with("1wall_bridge_parapet")
        || lower.starts_with("parapet_l")
        || lower.starts_with("parapet_r")
        || is_kerb_mesh_name(name)
        || is_unpaved_core_mesh_name(name)
        || is_building_mesh_name(name)
}

/// Whether a mesh name is a building or one of its parts: a wall close to the road is what a
/// travesía is made of.
pub fn is_building_mesh_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.starts_with("bldg_c") || lower.starts_with("1wall_bldg")
}

/// Whether a mesh name is a kerb or a pavement, the two surfaces a built-up street adds to a road.
pub fn is_kerb_mesh_name(name: &str) -> bool {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return false;
    }
    matches!(
        rest.split('_').next().unwrap_or("").to_ascii_uppercase().as_str(),
        "KERB" | "PAVEMENT"
    )
}

/// Whether a mesh name is an unpaved carriageway: the core of a dirt, gravel or sand road
/// (`1DIRT_core_dirt_3_-1`, `1GRAVEL_core_gravel_...`). Only the core counts: a dirt shoulder
/// beside asphalt is still an asphalt road.
pub fn is_unpaved_core_mesh_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    if !lower.contains("_core_") {
        return false;
    }
    let rest = lower.trim_start_matches(|c: char| c.is_ascii_digit());
    matches!(
        rest.split('_').next().unwrap_or(""),
        "dirt" | "gravel" | "sand"
    )
}

/// Whether a mesh name is a ground surface (`1GRASS_tile_3_4`, `1GRASS_shoulder_0_0`...).
pub fn is_grass_mesh_name(name: &str) -> bool {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return false;
    }
    rest.split('_').next().unwrap_or("").eq_ignore_ascii_case("GRASS")
}

/// Atlas cell of a triangle, taken from the cell the middle of its texture coordinates falls in.
fn atlas_cell_of(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> u32 {
    let u = (a[0] + b[0] + c[0]) / 3.0;
    let v = (a[1] + b[1] + c[1]) / 3.0;
    let column = (u * terracorsa_road_solver::props::SIGN_ATLAS_COLUMNS as f32)
        .floor()
        .clamp(0.0, terracorsa_road_solver::props::SIGN_ATLAS_COLUMNS as f32 - 1.0) as u32;
    let row = (v * terracorsa_road_solver::props::SIGN_ATLAS_ROWS as f32)
        .floor()
        .clamp(0.0, terracorsa_road_solver::props::SIGN_ATLAS_ROWS as f32 - 1.0) as u32;
    row * terracorsa_road_solver::props::SIGN_ATLAS_COLUMNS + column
}

/// Packing of a [`SignFace`] into the map key used while splitting an atlas mesh. The variant plus
/// the speed is enough: no two faces of the catalogue share both.
fn face_key(face: SignFace) -> u16 {
    match face {
        SignFace::Speed(kmh) => 1000 + kmh,
        SignFace::Stop => 1,
        SignFace::Yield => 2,
        SignFace::CurveLeft => 3,
        SignFace::CurveRight => 4,
        SignFace::TownEntry => 5,
        SignFace::TownExit => 6,
        SignFace::RoadShield => 7,
        SignFace::DirectionBoard => 8,
        SignFace::DirectionBoardLeft => 9,
        SignFace::DirectionBoardRight => 10,
        SignFace::DistanceBoard => 11,
        SignFace::WarningCurveRight => 12,
        SignFace::WarningCurveLeft => 13,
        SignFace::WarningCurvesRight => 14,
        SignFace::WarningCurvesLeft => 15,
        SignFace::WarningNarrowing => 16,
        SignFace::WarningLevelCrossingBarriers => 17,
        SignFace::WarningLevelCrossing => 18,
        SignFace::WarningSteepDescent => 19,
        SignFace::WarningSteepAscent => 20,
        SignFace::NoEntry => 21,
        SignFace::StageArrowLeft => 22,
        SignFace::StageArrowRight => 23,
        SignFace::StageArrowAhead => 24,
    }
}

fn face_of_key(key: u16) -> Option<SignFace> {
    Some(match key {
        k if k >= 1000 => SignFace::Speed((k - 1000) as u16),
        1 => SignFace::Stop,
        2 => SignFace::Yield,
        3 => SignFace::CurveLeft,
        4 => SignFace::CurveRight,
        5 => SignFace::TownEntry,
        6 => SignFace::TownExit,
        7 => SignFace::RoadShield,
        8 => SignFace::DirectionBoard,
        9 => SignFace::DirectionBoardLeft,
        10 => SignFace::DirectionBoardRight,
        11 => SignFace::DistanceBoard,
        12 => SignFace::WarningCurveRight,
        13 => SignFace::WarningCurveLeft,
        14 => SignFace::WarningCurvesRight,
        15 => SignFace::WarningCurvesLeft,
        16 => SignFace::WarningNarrowing,
        17 => SignFace::WarningLevelCrossingBarriers,
        18 => SignFace::WarningLevelCrossing,
        19 => SignFace::WarningSteepDescent,
        20 => SignFace::WarningSteepAscent,
        21 => SignFace::NoEntry,
        22 => SignFace::StageArrowLeft,
        23 => SignFace::StageArrowRight,
        24 => SignFace::StageArrowAhead,
        _ => return None,
    })
}

/// Groups vertices that stand within `cell_m` of each other and gives the centre of each group.
///
/// One mesh of the generator holds every post of a corridor, and every plate of a chunk, and the
/// pieces are metres apart: walking the vertices into a grid of cells and gluing neighbouring cells
/// recovers the pieces without any topology.
pub fn cluster_vertices(points: &[[f32; 3]], cell_m: f32) -> Vec<[f32; 3]> {
    if points.is_empty() {
        return Vec::new();
    }
    let cell = cell_m.max(0.05);
    let mut sums: BTreeMap<(i32, i32), ([f64; 3], usize)> = BTreeMap::new();
    for point in points {
        let key = cell_of(point[0], point[2], cell);
        let entry = sums.entry(key).or_insert(([0.0; 3], 0));
        entry.0[0] += f64::from(point[0]);
        entry.0[1] += f64::from(point[1]);
        entry.0[2] += f64::from(point[2]);
        entry.1 += 1;
    }
    // Single-link merge of the neighbouring cells, so a piece that straddles a cell border stays
    // one piece. Union-find over the occupied cells only.
    let keys: Vec<(i32, i32)> = sums.keys().copied().collect();
    let index_of: BTreeMap<(i32, i32), usize> = keys
        .iter()
        .enumerate()
        .map(|(i, key)| (*key, i))
        .collect();
    let mut parent: Vec<usize> = (0..keys.len()).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (i, key) in keys.iter().enumerate() {
        for dx in -1..=1 {
            for dz in -1..=1 {
                if dx == 0 && dz == 0 {
                    continue;
                }
                if let Some(&j) = index_of.get(&(key.0 + dx, key.1 + dz)) {
                    let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                    if ri != rj {
                        parent[ri] = rj;
                    }
                }
            }
        }
    }
    let mut groups: BTreeMap<usize, ([f64; 3], usize)> = BTreeMap::new();
    for (i, key) in keys.iter().enumerate() {
        let root = find(&mut parent, i);
        let (sum, count) = sums[key];
        let group = groups.entry(root).or_insert(([0.0; 3], 0));
        group.0[0] += sum[0];
        group.0[1] += sum[1];
        group.0[2] += sum[2];
        group.1 += count;
    }
    groups
        .into_values()
        .map(|(sum, count)| {
            let n = count.max(1) as f64;
            [
                (sum[0] / n) as f32,
                (sum[1] / n) as f32,
                (sum[2] / n) as f32,
            ]
        })
        .collect()
}

/// One plate of the track, placed on the line.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlacedSign {
    pub at_m: f32,
    pub side: Side,
    pub at: [f32; 3],
    pub code: String,
    pub face: String,
}

/// One bend of the AI line and the furniture it got.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BendRow {
    pub start_m: f32,
    pub end_m: f32,
    pub radius_m: f32,
    pub len_m: f32,
    pub side: Side,
    pub panels: usize,
    /// Panels the curve rules ask for this bend, from its radius and its arc.
    pub panels_required: usize,
    pub spacing_m: f32,
    /// Stretch of the bend's arc a driver crosses without a panel, once the seam at either end is
    /// discounted: zero when the battery lines the bend.
    pub uncovered_m: f32,
    /// Distance from the warning sign to the beginning of the bend, `None` when there is no sign.
    pub warning_before_m: Option<f32>,
    pub warning_code: Option<String>,
    /// Distance from the end of the bend to the plate that warns the opposite direction of travel,
    /// when the road carries one.
    pub return_warning_before_m: Option<f32>,
    /// Why the curve rules ask for no plate and no panel here (`en poblado`, `señal oficial`,
    /// `curva suave para su velocidad`), `None` when the rules do require furniture.
    pub excluded: Option<String>,
}

/// One row of the per-kilometre furniture table.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FurnitureKilometreRow {
    pub km: u32,
    pub delineators_left: u32,
    pub delineators_right: u32,
    pub spacing_left_m: f32,
    pub spacing_right_m: f32,
    pub gaps_left: u32,
    pub gaps_right: u32,
    pub chevron_panels: u32,
    pub guardrail_left_m: f32,
    pub guardrail_right_m: f32,
    pub drop_without_barrier_left_m: f32,
    pub drop_without_barrier_right_m: f32,
    pub town_plates: u32,
}

/// What the audit found wrong, one entry per finding.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FurnitureViolation {
    /// Short machine-readable kind, e.g. `delineator_gap`.
    pub kind: String,
    pub at_m: f32,
    pub side: Option<Side>,
    /// Everything a reader needs to understand the finding, measured numbers included.
    pub detail: String,
}

/// Totals of one side of the road.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct SideTotals {
    pub delineators: u32,
    pub spacing_median_m: f32,
    pub spacing_p90_m: f32,
    pub longest_gap_m: f32,
    pub gaps: u32,
    pub guardrail_m: f32,
    pub drop_without_barrier_m: f32,
}

/// Everything the furniture audit reports.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FurnitureReport {
    pub length_m: f32,
    pub stations: usize,
    /// Speed limit the curve rules were judged with (km/h), the generic one when the caller passed
    /// none.
    pub reference_kmh: u16,
    /// Left first, then right, as seen from the driver.
    pub sides: [SideTotals; 2],
    pub per_km: Vec<FurnitureKilometreRow>,
    pub bends: Vec<BendRow>,
    pub signs: Vec<PlacedSign>,
    pub chevron_panels: usize,
    pub town_entries: usize,
    pub town_exits: usize,
    pub kilometre_posts: usize,
    /// Metres of the line whose carriageway is unpaved (dirt, gravel, sand): an edge post does not
    /// exist on a track and its bends are judged at the speed of the surface, not at the generic
    /// limit of a paved road.
    pub unpaved_m: f32,
    pub ground_cells: usize,
    pub violations: Vec<FurnitureViolation>,
}

/// Runs the furniture audit over `scene` along `line`, judging the curves with the generic speed
/// limit of a conventional road.
pub fn audit_furniture(scene: &FurnitureScene, line: &TrackLine) -> FurnitureReport {
    audit_furniture_with_limit(scene, line, None)
}

/// Runs the furniture audit over `scene` along `line`, judging the curves with `limit_kmh`.
///
/// A `.kn5` does not say what the posted limit is, and the curve rules are written in speeds (the
/// radius threshold of the stretch), not in radii. Passing the limit of the road removes the last
/// assumption of the audit; without it the generic limit of the country is used, which is one step
/// stricter than a slower road and leaves bends of between the two thresholds reported as
/// unwarned.
pub fn audit_furniture_with_limit(
    scene: &FurnitureScene,
    line: &TrackLine,
    limit_kmh: Option<u16>,
) -> FurnitureReport {
    let rules = &SPAIN_SIGN_RULES;
    let reference_kmh = limit_kmh.unwrap_or(rules.conventional_rural_kmh);
    let radius_limit = rules.curve_radius_threshold_m(reference_kmh) as f32;
    let stations = line.station_count();
    let mut violations: Vec<FurnitureViolation> = Vec::new();

    // Where the line is protected by a barrier, station by station and side by side. The parapet of
    // a bridge counts as protection too, but it is not a barrier and is not reported as metres of
    // bionda.
    let mut guardrail = [vec![false; stations], vec![false; stations]];
    let mut containment = [vec![false; stations], vec![false; stations]];
    for vertex in &scene.guardrail_vertices {
        if let Some((index, lateral, _)) = line.nearest(vertex[0], vertex[2], FURNITURE_REACH_M) {
            let side = if lateral > 0.0 { 1 } else { 0 };
            guardrail[side][index] = true;
            containment[side][index] = true;
        }
    }
    for vertex in &scene.parapet_vertices {
        if let Some((index, lateral, _)) = line.nearest(vertex[0], vertex[2], FURNITURE_REACH_M) {
            let side = if lateral > 0.0 { 1 } else { 0 };
            containment[side][index] = true;
        }
    }
    // A run of a barrier is one continuous wall, but the audit only sees the vertices of its mesh,
    // which the generator lays one per station of the road and not one per metre of the line the
    // audit walks. The metres between two vertices are behind the same run: left open, they read
    // as a hole in the protection the wall gives.
    close_barrier_span(&mut guardrail);
    close_barrier_span(&mut containment);

    // The town plates of the track, counted for the report: an `S-500` and the `S-510` that closes
    // it are what a driver reads, and how many of them the stage carries is worth a line. They are
    // not what the town is: a plate is moved by the settling pass to clear the carriageway, an
    // entry with no exit behind it says nothing about how long a village is, and a lone `S-500` read
    // as one turned seven kilometres of open country into a town. The town is the built ground
    // under it, which is the walk below.
    let mut town_plate_stations: Vec<usize> = Vec::new();
    let mut town_entries = 0usize;
    let mut town_exits = 0usize;
    for panel in &scene.panels {
        let Some((index, _, _)) =
            line.nearest(panel.pos[0], panel.pos[2], FURNITURE_REACH_M)
        else {
            continue;
        };
        match panel.face {
            SignFace::TownEntry => town_entries += 1,
            SignFace::TownExit => town_exits += 1,
            _ => continue,
        }
        town_plate_stations.push(index);
    }

    // A built-up stretch is a stretch with a kerb, a pavement or a house beside it: no edge posts
    // and no barrier belong on one, and the audit has to know it before it calls a missing post a
    // hole. The marks and the gap that joins them are the ones the generator plants its posts by
    // (see `terracorsa_road_solver::town`), so a post and a street cannot disagree about where one
    // ends.
    let mut town_mask = TownMask::stations(stations, f64::from(STATION_STEP_M));
    for (vertices, reach) in [
        (&scene.kerb_vertices, TOWN_KERB_REACH_M),
        (&scene.house_vertices, f64::from(URBAN_HOUSE_REACH_M)),
    ] {
        for vertex in vertices {
            if let Some((index, _, _)) = line.nearest(vertex[0], vertex[2], reach as f32) {
                town_mask.mark(index);
            }
        }
    }
    // The kerb of one street corner covers one station, and a travesía is longer than that: fill
    // the short gaps between kerbed stations so the whole village counts as one stretch.
    town_mask.close_gaps(TOWN_GAP_M);
    let urban: Vec<bool> = (0..stations).map(|index| town_mask.is_town(index)).collect();
    let urban_share = |from: usize, to: usize| -> f32 {
        if to <= from {
            return 0.0;
        }
        let inside = urban[from..to].iter().filter(|flag| **flag).count();
        inside as f32 / (to - from) as f32
    };

    // An unpaved carriageway is a track, and a track carries no edge post: what balizes it is the
    // stone parapet of its drop, not a white post (docs/normas-carretera.md §6). The audit reads
    // the surface of the core out of the mesh names, so a dirt stage is not measured against the
    // furniture of an asphalt road.
    let unpaved = unpaved_stations(scene, line, stations);
    let unpaved_share = |from: usize, to: usize| -> f32 {
        if to <= from {
            return 0.0;
        }
        let inside = unpaved[from..to].iter().filter(|flag| **flag).count();
        inside as f32 / (to - from) as f32
    };

    // The posts, side by side, with the spacing the norm asks at each station.
    let nominal = |index: usize| -> f32 {
        let radius = line.station(index).map_or(f32::INFINITY, |(_, _, r)| r);
        delineator_spacing_m(f64::from(radius)) as f32
    };
    let mut post_stations: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for post in &scene.delineators {
        let Some((index, lateral, _)) = line.nearest(post[0], post[2], FURNITURE_REACH_M) else {
            continue;
        };
        let side = if lateral > 0.0 { 1 } else { 0 };
        post_stations[side].push(index);
    }
    for side in post_stations.iter_mut() {
        side.sort_unstable();
        side.dedup();
    }

    // Posts where a hito cannot stand: a travesía (the mask above, which is the criterion of the
    // generator too) and the kilometre plates.
    for (side, stations_of_side) in post_stations.iter().enumerate() {
        for &index in stations_of_side {
            if urban[index] {
                violations.push(FurnitureViolation {
                    kind: "delineator_in_town".to_string(),
                    at_m: index as f32 * STATION_STEP_M,
                    side: Some(side_of(side)),
                    detail: "hito de arista dentro de poblado".to_string(),
                });
            }
        }
    }
    for post in &scene.kilometre_posts {
        let Some((index, lateral, _)) = line.nearest(post[0], post[2], FURNITURE_REACH_M) else {
            continue;
        };
        let side_index = if lateral > 0.0 {
            Side::Right.index()
        } else {
            Side::Left.index()
        };
        if post_stations[side_index]
            .iter()
            .any(|&station| (station as f32 - index as f32).abs() <= 2.0)
        {
            violations.push(FurnitureViolation {
                kind: "delineator_on_kilometre_post".to_string(),
                at_m: index as f32 * STATION_STEP_M,
                side: Some(side_of(side_index)),
                detail: "hito de arista pegado a un hito kilométrico".to_string(),
            });
        }
    }

    // Spacing per side: the median, the p90 and the holes.
    let mut sides = [SideTotals::default(); 2];
    let mut spacing_all: [Vec<f32>; 2] = [Vec::new(), Vec::new()];
    let mut gap_records: [Vec<(f32, f32)>; 2] = [Vec::new(), Vec::new()];
    for (side, stations_of_side) in post_stations.iter().enumerate() {
        sides[side].delineators = stations_of_side.len() as u32;
        let mut gaps: Vec<f32> = Vec::new();
        for pair in stations_of_side.windows(2) {
            let gap = (pair[1] - pair[0]) as f32 * STATION_STEP_M;
            if gap <= 0.0 {
                continue;
            }
            spacing_all[side].push(gap);
            if gap <= nominal(pair[0]) * GAP_FACTOR {
                continue;
            }
            // A stretch of the hole covered by a barrier or by a street is not a hole: the hito is
            // bolted to the barrier there (OC 309/90 §4.3) and a travesía carries none. A track
            // carries none either: its edge is marked by the stone parapet, not by a white post.
            let covered = containment[side][pair[0]..pair[1]].iter().filter(|on| **on).count() as f32
                * STATION_STEP_M;
            let urban_m = urban_share(pair[0], pair[1]) * gap;
            let unpaved_m = unpaved_share(pair[0], pair[1]) * gap;
            let open_m = (gap - covered.max(urban_m).max(unpaved_m)).max(0.0);
            if open_m <= nominal(pair[0]) * GAP_FACTOR {
                continue;
            }
            gaps.push(gap);
            gap_records[side].push((pair[0] as f32 * STATION_STEP_M, open_m));
            violations.push(FurnitureViolation {
                kind: "delineator_gap".to_string(),
                at_m: pair[0] as f32 * STATION_STEP_M,
                side: Some(side_of(side)),
                detail: format!(
                    "{open_m:.0} m sin hito (de un hueco de {gap:.0} m), con {:.0} m de separación pedida",
                    nominal(pair[0])
                ),
            });
        }
        sides[side].gaps = gaps.len() as u32;
        sides[side].longest_gap_m = gaps.iter().copied().fold(0.0, f32::max);
        sides[side].spacing_median_m = median(&spacing_all[side]).unwrap_or(0.0);
        sides[side].spacing_p90_m = quantile(&spacing_all[side], 0.9).unwrap_or(0.0);
    }

    // The ground falls away beside the road.
    let mut drop_without_barrier = [vec![false; stations], vec![false; stations]];
    for index in 0..stations {
        let Some((pos, tangent, _)) = line.station(index) else {
            continue;
        };
        // Right vector of the station, the same convention the generator uses.
        let right = [-tangent[1], tangent[0]];
        for side in 0..2 {
            // In a street the kerb and the facade are the containment: there is no terraplén.
            // A dirt track is left open over its falls, as they are on the ground.
            if containment[side][index] || urban[index] || unpaved[index] {
                continue;
            }
            let sign = if side == 1 { 1.0 } else { -1.0 };
            let probe = [
                pos[0] + right[0] * DROP_PROBE_LATERAL_M * sign,
                pos[2] + right[1] * DROP_PROBE_LATERAL_M * sign,
            ];
            let Some(ground) = scene.ground.height_at(probe[0], probe[1]) else {
                continue;
            };
            if pos[1] - ground >= GUARDRAIL_DROP_THRESHOLD_M as f32 {
                drop_without_barrier[side][index] = true;
            }
        }
    }
    // A hole is reported once per stretch, not once per station: the per-kilometre table carries
    // the metres.
    for side in 0..2 {
        let mut run: Option<usize> = None;
        for index in 0..=stations {
            let hole = index < stations && drop_without_barrier[side][index];
            match (hole, run) {
                (true, None) => run = Some(index),
                (false, Some(start)) => {
                    let len = (index - start) as f32 * STATION_STEP_M;
                    violations.push(FurnitureViolation {
                        kind: "drop_without_barrier".to_string(),
                        at_m: start as f32 * STATION_STEP_M,
                        side: Some(side_of(side)),
                        detail: format!(
                            "{len:.0} m de desnivel de más de {GUARDRAIL_DROP_THRESHOLD_M:.1} m sin barrera"
                        ),
                    });
                    run = None;
                }
                _ => {}
            }
        }
    }

    // Signs, placed on the line once, and reused by the bends and the report.
    let mut signs: Vec<PlacedSign> = Vec::new();
    for panel in &scene.panels {
        let Some((_index, lateral, along_m)) =
            line.along_m(panel.pos[0], panel.pos[2], FURNITURE_REACH_M)
        else {
            continue;
        };
        signs.push(PlacedSign {
            at_m: along_m,
            side: if lateral > 0.0 { Side::Right } else { Side::Left },
            at: panel.pos,
            code: panel.face.official_code().to_string(),
            face: format!("{:?}", panel.face),
        });
    }
    signs.sort_by(|a, b| a.at_m.partial_cmp(&b.at_m).unwrap_or(std::cmp::Ordering::Equal));

    // Bends, and whether each one is balizado and warned.
    //
    // What the rules require of a bend is not a second opinion of this file: the audit asks the
    // same module the generator places from ([`crate::curve_signs`]), and then looks for the
    // plates and the panels in the exported track. A bend the rules leave alone says why, so a
    // reader does not take an exclusion for a hole.
    let measures: Vec<BendMeasure> = line
        .bends(radius_limit)
        .into_iter()
        .map(|(start, end)| {
            // The radius of the bend is the arc divided by the turn it makes, which is the number
            // the generator sizes the panels with; the tightest station is only the fallback for a
            // bend that does not turn at all.
            let mut tightest = f32::INFINITY;
            let mut turns_right = true;
            let mut turn_rad = 0.0_f64;
            let mut previous: Option<[f32; 2]> = None;
            for index in start..=end {
                if let Some((_pos, tangent, station_radius)) = line.station(index) {
                    if station_radius < tightest {
                        tightest = station_radius;
                        turns_right = line.turns_right(index);
                    }
                    if let Some(before) = previous {
                        let cross = before[0] * tangent[1] - before[1] * tangent[0];
                        let dot = before[0] * tangent[0] + before[1] * tangent[1];
                        turn_rad += cross.atan2(dot).abs() as f64;
                    }
                    previous = Some(tangent);
                }
            }
            let arc = f64::from((end - start) as f32 * STATION_STEP_M);
            let radius = crate::curve_signs::bend_radius_m(arc, turn_rad) as f32;
            let radius = if radius.is_finite() { radius } else { tightest };
            // The audit has no posted speed of its own: it judges with the limit the caller gave
            // (`--limit-kmh`) or with the generic one of a conventional road, which is the same
            // reference the radius limit of the bend list uses. An unpaved stretch has no posted
            // limit either, so it is judged at the reference speed of its surface: a track does not
            // drop 15 km/h through a bend a paved road would have to sign.
            let urban = urban_share(start, (end + 1).min(stations)) >= 0.5;
            let track = unpaved_share(start, (end + 1).min(stations)) >= 0.5;
            let speed_kmh = match limit_kmh {
                Some(limit) => limit,
                None if track => rules.unpaved_reference_kmh,
                None if urban => rules.urban_travesia_kmh,
                None => reference_kmh,
            };
            BendMeasure {
                start_m: f64::from(start as f32 * STATION_STEP_M),
                end_m: f64::from(end as f32 * STATION_STEP_M),
                radius_m: f64::from(radius),
                turns_right,
                speed_kmh,
                urban,
                // A `.kn5` does not say whether the road is one-way; the audit asks for what the
                // rules require of a conventional two-way road and reports the plate of the
                // opposite direction as information, not as a defect.
                two_way: true,
            }
        })
        .collect();
    let plan = plan_curve_furniture(&measures, rules, &[], &[]);
    let mut bends: Vec<BendRow> = Vec::new();
    let mut chevron_panels = 0usize;
    for planned in plan.bends.iter() {
        let measured = planned.bend;
        let bend_start_m = measured.start_m as f32;
        let bend_end_m = measured.end_m as f32;
        let radius = measured.radius_m as f32;
        let outer_side = if measured.turns_right {
            Side::Left
        } else {
            Side::Right
        };
        let in_bend = |sign: &PlacedSign| {
            sign.at_m >= bend_start_m - BEND_CHEVRON_REACH_M
                && sign.at_m <= bend_end_m + BEND_CHEVRON_REACH_M
        };
        let chevrons: Vec<&PlacedSign> = signs
            .iter()
            .filter(|sign| is_chevron_face(&sign.face) && in_bend(sign))
            .collect();
        chevron_panels += chevrons.len();
        let spacing: Vec<f32> = chevrons
            .windows(2)
            .map(|pair| (pair[1].at_m - pair[0].at_m).abs())
            .collect();
        // The corridor the plate that announces this bend may stand in: the series it belongs to
        // starts where its own plate does, and Norma 8.1-IC §4.4.1.1 allows up to 250 m of advance,
        // so the corridor of a bend that follows another one of its series reaches back to the
        // first.
        let series_start_m = planned
            .warning
            .map(|warning| plan.warnings[warning].first_bend)
            .map(|first| plan.bends[first].bend.start_m as f32)
            .unwrap_or(bend_start_m);
        let warning = planned.warning.and_then(|_| {
            signs
                .iter()
                .filter(|sign| is_curve_warning_face(&sign.face))
                .filter(|sign| sign.side == Side::Right)
                .filter(|sign| {
                    sign.at_m >= series_start_m - WARNING_WINDOW_M.0
                        && sign.at_m <= bend_end_m + BEND_CHEVRON_REACH_M
                })
                // The sign closest to the bend is the one the driver reads last.
                .max_by(|a, b| {
                    a.at_m
                        .partial_cmp(&b.at_m)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
        });
        // The opposite direction of travel: its plate stands on the other side of the road, after
        // the end of the bend.
        let return_warning = signs
            .iter()
            .filter(|sign| is_curve_warning_face(&sign.face))
            .filter(|sign| sign.side == Side::Left)
            .filter(|sign| {
                sign.at_m >= bend_start_m - BEND_CHEVRON_REACH_M
                    && sign.at_m <= bend_end_m + WARNING_WINDOW_M.0
            })
            .min_by(|a, b| {
                a.at_m
                    .partial_cmp(&b.at_m)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        let panels = chevrons.len();
        let required_panels = planned.panels.len();
        // The battery has to line the outside of the bend: what a driver sees is the run of panels
        // along the arc, so what is measured is the stretch of the arc left without one, not the
        // count (two plates of the audit's arc and of the generator's differ by the sample they fall
        // on, and a count alone would call a complete battery short by one).
        let spacing_m = crate::curve_signs::panel_spacing_m(f64::from(radius)) as f32;
        let gap_allowed = crate::curve_signs::panel_gap_allowed_m(
            f64::from(bend_start_m),
            f64::from(bend_end_m),
            f64::from(radius),
        ) as f32;
        // Where a bend starts and ends is a merge tolerance: the audit's arc and the generator's do
        // not close on the same station, and `arco/d + 1` panels leave the last one up to a spacing
        // before the end of the arc by construction. A stretch shorter than a spacing at either end
        // is that seam, not a hole; what is measured is what a driver would cross without a panel.
        let arc_from_m = bend_start_m + spacing_m;
        let arc_to_m = bend_end_m - spacing_m;
        let mut ats: Vec<f32> = chevrons.iter().map(|sign| sign.at_m).collect();
        ats.sort_by(f32::total_cmp);
        let mut uncovered_m = 0.0_f32;
        let mut cursor = arc_from_m;
        for at in &ats {
            if *at > cursor + gap_allowed {
                uncovered_m += *at - cursor;
            }
            cursor = cursor.max(*at);
        }
        if arc_to_m > cursor + gap_allowed {
            uncovered_m += arc_to_m - cursor;
        }
        if required_panels > 0 && panels == 0 {
            violations.push(FurnitureViolation {
                kind: "bend_without_chevrons".to_string(),
                at_m: bend_start_m,
                side: Some(outer_side),
                detail: format!(
                    "curva de {radius:.0} m de radio y {:.0} m de arco sin panel de curva (la regla pide {required_panels})",
                    bend_end_m - bend_start_m
                ),
            });
        } else if uncovered_m > 0.0 {
            violations.push(FurnitureViolation {
                kind: "bend_chevrons_sparse".to_string(),
                at_m: bend_start_m,
                side: Some(outer_side),
                detail: format!(
                    "{uncovered_m:.0} m de arco sin panel en una curva de {radius:.0} m de radio ({panels} paneles, separación pedida {spacing_m:.0} m)",
                ),
            });
        }
        if planned.warning.is_some() && warning.is_none() {
            let code = planned
                .warning
                .map(|warning| plan.warnings[warning].code.official_code())
                .unwrap_or("P-13");
            violations.push(FurnitureViolation {
                kind: "bend_without_warning".to_string(),
                at_m: bend_start_m,
                side: Some(Side::Right),
                detail: format!(
                    "curva de {radius:.0} m de radio sin {code} en los {:.0} m anteriores",
                    WARNING_WINDOW_M.0
                ),
            });
        }
        bends.push(BendRow {
            start_m: bend_start_m,
            end_m: bend_end_m,
            radius_m: radius,
            len_m: bend_end_m - bend_start_m,
            side: outer_side,
            panels,
            panels_required: required_panels,
            spacing_m: median(&spacing).unwrap_or(0.0),
            uncovered_m,
            warning_before_m: warning.map(|sign| bend_start_m - sign.at_m),
            warning_code: warning.map(|sign| sign.code.clone()),
            return_warning_before_m: return_warning.map(|sign| sign.at_m - bend_end_m),
            excluded: planned.exclusion.map(|reason| reason.reason().to_string()),
        });
    }

    // The per-kilometre table, the only place where a reader sees the whole stage at a glance.
    let km_count = ((line.length_m() / 1000.0).ceil() as usize).max(1);
    let mut per_km: Vec<FurnitureKilometreRow> = (0..km_count)
        .map(|km| FurnitureKilometreRow {
            km: km as u32,
            delineators_left: 0,
            delineators_right: 0,
            spacing_left_m: 0.0,
            spacing_right_m: 0.0,
            gaps_left: 0,
            gaps_right: 0,
            chevron_panels: 0,
            guardrail_left_m: 0.0,
            guardrail_right_m: 0.0,
            drop_without_barrier_left_m: 0.0,
            drop_without_barrier_right_m: 0.0,
            town_plates: 0,
        })
        .collect();
    let km_of = |index: usize| -> usize {
        ((index as f32 * STATION_STEP_M) / 1000.0).floor() as usize
    };
    for side in 0..2 {
        for &index in &post_stations[side] {
            let row = &mut per_km[km_of(index).min(km_count - 1)];
            if side == 1 {
                row.delineators_right += 1;
            } else {
                row.delineators_left += 1;
            }
        }
        for index in 0..stations {
            let row = &mut per_km[km_of(index).min(km_count - 1)];
            if guardrail[side][index] {
                if side == 1 {
                    row.guardrail_right_m += STATION_STEP_M;
                } else {
                    row.guardrail_left_m += STATION_STEP_M;
                }
            }
            if drop_without_barrier[side][index] {
                if side == 1 {
                    row.drop_without_barrier_right_m += STATION_STEP_M;
                } else {
                    row.drop_without_barrier_left_m += STATION_STEP_M;
                }
            }
        }
        sides[side].guardrail_m = guardrail[side].iter().filter(|on| **on).count() as f32
            * STATION_STEP_M;
        sides[side].drop_without_barrier_m = drop_without_barrier[side]
            .iter()
            .filter(|on| **on)
            .count() as f32
            * STATION_STEP_M;
    }
    for sign in &signs {
        if is_chevron_face(&sign.face) {
            let km = km_of((sign.at_m / STATION_STEP_M) as usize).min(km_count - 1);
            per_km[km].chevron_panels += 1;
        }
    }
    for index in &town_plate_stations {
        let km = km_of(*index).min(km_count - 1);
        per_km[km].town_plates += 1;
    }
    // The median spacing inside each kilometre, so a hole shows up in the table itself.
    for row in per_km.iter_mut() {
        let km_start = row.km as f32 * 1000.0;
        let km_end = km_start + 1000.0;
        let mut spacings: [Vec<f32>; 2] = [Vec::new(), Vec::new()];
        for side in 0..2 {
            for pair in post_stations[side].windows(2) {
                let at = pair[0] as f32 * STATION_STEP_M;
                if at >= km_start && at < km_end {
                    spacings[side].push((pair[1] - pair[0]) as f32 * STATION_STEP_M);
                }
            }
        }
        row.spacing_left_m = median(&spacings[0]).unwrap_or(0.0);
        row.spacing_right_m = median(&spacings[1]).unwrap_or(0.0);
        row.gaps_left = gaps_in_km(&gap_records[0], km_start, km_end);
        row.gaps_right = gaps_in_km(&gap_records[1], km_start, km_end);
    }

    FurnitureReport {
        length_m: line.length_m(),
        stations,
        reference_kmh,
        sides,
        per_km,
        bends,
        signs,
        chevron_panels,
        town_entries,
        town_exits,
        kilometre_posts: scene.kilometre_posts.len(),
        unpaved_m: unpaved.iter().filter(|on| **on).count() as f32 * STATION_STEP_M,
        ground_cells: scene.ground.cell_count(),
        violations,
    }
}

/// Holes of one side that start inside `[km_start, km_end)`, each as `(at_m, open_m)`.
fn gaps_in_km(gaps: &[(f32, f32)], km_start: f32, km_end: f32) -> u32 {
    gaps.iter()
        .filter(|(at_m, _)| *at_m >= km_start && *at_m < km_end)
        .count() as u32
}

fn side_of(index: usize) -> Side {
    if index == 1 {
        Side::Right
    } else {
        Side::Left
    }
}

/// Fills the stations between two vertices of the same barrier run, side by side: the stretch
/// between them is behind that wall, up to [`BARRIER_VERTEX_SPAN_M`] of it.
fn close_barrier_span(covered: &mut [Vec<bool>; 2]) {
    for side in covered.iter_mut() {
        fill_short_gaps(side, BARRIER_VERTEX_SPAN_M);
    }
}

/// Stations of the line whose carriageway is unpaved, from the core meshes of the track.
///
/// A track is balized with the stone parapet of its edge and carries no white post, and its curves
/// are the ones its surface allows, not the ones a paved road of the generic limit would ask for
/// (docs/normas-carretera.md §6). The audit learns both from the surface of the core it finds in the
/// `.kn5`, which is the only thing an exported track says about its firm.
fn unpaved_stations(scene: &FurnitureScene, line: &TrackLine, stations: usize) -> Vec<bool> {
    let mut unpaved = vec![false; stations];
    for vertex in &scene.unpaved_vertices {
        if let Some((index, _, _)) = line.nearest(vertex[0], vertex[2], FURNITURE_REACH_M) {
            unpaved[index] = true;
        }
    }
    // The core of the carriageway is one triangle strip per tile, so its vertices fall a good many
    // metres apart: the stations between two of them carry the same firm as the two of them.
    fill_short_gaps(&mut unpaved, UNPAVED_VERTEX_SPAN_M);
    unpaved
}

/// Fills the runs of `false` shorter than `span_m` between two `true` stations: the metres between
/// two vertices of the same surface belong to that surface.
fn fill_short_gaps(flags: &mut [bool], span_m: f32) {
    let span = (span_m / STATION_STEP_M).round() as usize;
    let mut previous: Option<usize> = None;
    for index in 0..flags.len() {
        if !flags[index] {
            continue;
        }
        if let Some(from) = previous {
            let gap = index - from - 1;
            if gap > 0 && gap <= span {
                for flag in flags.iter_mut().take(index).skip(from + 1) {
                    *flag = true;
                }
            }
        }
        previous = Some(index);
    }
}

/// Whether a plate painted in the atlas is one of the two curve chevron panels.
pub fn is_chevron_face(face: &str) -> bool {
    matches!(face, "CurveLeft" | "CurveRight")
}


/// Whether a plate painted in the atlas is a `P-13` / `P-14` curve warning triangle.
pub fn is_curve_warning_face(face: &str) -> bool {
    matches!(
        face,
        "WarningCurveRight" | "WarningCurveLeft" | "WarningCurvesRight" | "WarningCurvesLeft"
    )
}

fn median(values: &[f32]) -> Option<f32> {
    quantile(values, 0.5)
}

fn quantile(values: &[f32], q: f32) -> Option<f32> {
    if values.is_empty() {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let position = (sorted.len() - 1) as f32 * q.clamp(0.0, 1.0);
    let low = position.floor() as usize;
    let high = position.ceil() as usize;
    if low == high {
        return Some(sorted[low]);
    }
    let t = position - low as f32;
    Some(sorted[low] * (1.0 - t) + sorted[high] * t)
}
