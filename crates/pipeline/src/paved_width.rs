// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Width of the paved surface of a road, measured on the aerial photograph.
//!
//! OpenStreetMap leaves most country roads without `width` and without `lanes`, and the class
//! default then decides how much asphalt the stage has. The photograph knows better, and the
//! corridor is already being read for its paint ([`crate::marking_detect`]), so the same pixels
//! answer the width as well.
//!
//! How the band is read, and why it is read that way:
//!
//! - The lateral profile of brightness is taken across the road, every ten metres along the AI
//!   line, with the same photo sampler the paint detector uses.
//! - The road is the band of roughly constant brightness around the axis. The threshold is
//!   relative to that band (the middle of the road, minus or plus [`PAVED_LUMA_TOLERANCE`]), not
//!   absolute: the same flight shows pale asphalt over dark scrub and dark asphalt over a pale
//!   field, and the paved shoulder is the same asphalt under more dirt, a few units darker than
//!   the polished lanes.
//! - A painted line inside the road may break the band for a few samples; a wall, a tree or a
//!   gravel verge ends it.
//! - The extent is kept **per side** of the axis, and each side takes the median of its own
//!   stations: a car park, a lay-by or the mouth of a junction on one side widens that side of a
//!   few stations and nothing else.
//! - Stations that read far from the median of their way ([`SIDE_OUTLIER_M`]) are dropped, and a
//!   way that keeps less than [`MIN_KEPT_SHARE`] of its stations has no single width along its
//!   length and keeps the width of its class.
//!
//! What the photograph cannot tell is asphalt from the pale gravel shoulder beside it: on dry
//! ground the two are within the same twenty luma units, so the band that comes out is the road
//! **plus its shoulders**. That is why the measurement is bounded by the class of the road
//! ([`HighwayKind::max_paved_width_m`](terracorsa_road_solver::HighwayKind::max_paved_width_m) and [`min_paved_width_m`](terracorsa_road_solver::HighwayKind::min_paved_width_m)): a two-lane
//! tertiary is at most 7,50 m of asphalt and at least 5,50 m, whatever the photo reads. The bound
//! is the class and the lanes the map gives; a `width` tag is a survey of its own and is never
//! overruled.
//!
//! A measurement is therefore allowed to make a road **narrower** as well as wider: the class
//! default is the middle of a range, and a road the photo reads clearly below it (a lane of a
//! hamlet, a mountain pass road) is that narrow. Narrowing asks for a wider margin than widening
//! ([`WIDEN_MARGIN_M`], [`NARROW_MARGIN_M`]): a road that comes out half a metre wider is the
//! same road, one that comes out half a metre narrower is not worth the risk.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_road_solver::{Point2, RoadGraph, SolvedTrack};

use crate::marking_detect::{OrthoGridSampler, PhotoSampler};

/// Half the lateral span the profile is read over, in meters.
///
/// Wider than any single carriageway plus its paved shoulders, and narrow enough that the ground
/// at the ends of the profile is still beside the road.
pub const PROFILE_HALF_SPAN_M: f64 = 13.0;

/// Step of the lateral profile, in meters. Five centimetres is finer than a pixel of the photo
/// at the level the detector reads, so the profile never skips one.
pub const PROFILE_STEP_M: f64 = 0.05;

/// How far, in luma units, the band the walk accepts may sit below (or above) the brightness of
/// the middle of the road.
///
/// A paved shoulder is the same asphalt under more dirt; the gravel verge and the grass beside it
/// are twenty or thirty units away. Measured on the corridors of the stages this was built for,
/// this is the number that tells the two apart — and the reason a pale dirt shoulder still lands
/// inside the band, which is what the class bound below is for.
pub const PAVED_LUMA_TOLERANCE: f32 = 20.0;

/// Smallest difference between the middle of the road and the ground at the ends of the profile
/// for the station to say anything: on a road that the photo shows as flat as its surroundings
/// there is no band to find.
pub const MIN_CONTRAST: f32 = 8.0;

/// Longest run of samples off the band that still counts as inside the road, in meters. It is a
/// painted line (0,15 m, up to two samples of the photo) and nothing else.
pub const MAX_GAP_M: f64 = 0.4;

/// Narrowest and widest paved width a single station may read, in meters.
///
/// Below the first there is no road (a path, a shoulder read alone); above the second it is not a
/// single carriageway (a dual carriageway, a widened junction, two roads side by side in the
/// photo) and the station says nothing.
pub const MIN_PAVED_M: f64 = 3.0;
pub const MAX_PAVED_M: f64 = 15.0;

/// Distance along the route between two stations, in meters.
pub const STATION_STEP_M: f64 = 10.0;

/// Fewest stations a way needs before its width is believed: thirty of them, three hundred metres.
///
/// A road is one way in the map and one cross-section in the photo; a shorter stretch keeps the
/// width of its class rather than borrowing one from a handful of stations.
pub const MIN_STATIONS: usize = 30;

/// How far, in meters, a station may sit from the median of its own way, on either side of the
/// axis, and still count.
///
/// Two metres is a lay-by, the mouth of a junction, a parking bay beside the road, a car park the
/// corridor runs past or the shadow of a tree over the shoulder: the stations that read the road
/// itself are within it, and the ones that read the road plus something else are not.
pub const SIDE_OUTLIER_M: f64 = 2.0;

/// Share of a way's stations that has to survive [`SIDE_OUTLIER_M`] for the measurement to be
/// used.
///
/// Half of them: a road that changes width every other station (a street lined with parking
/// bays, a road through a village without a facade fit) has no one width, and its class is the
/// better answer.
pub const MIN_KEPT_SHARE: f64 = 0.5;

/// Largest distance between the 25th and the 75th percentile of the kept stations, in meters.
///
/// A road whose measured width still wanders further than this along its length crosses
/// junctions or a stretch the photo does not show clearly, and its median says little about it.
pub const MAX_SPREAD_M: f64 = 3.5;

/// How much wider than the width the map already gives a measurement has to be to be applied.
///
/// Half a metre: below that the two agree within what the photo can resolve.
pub const WIDEN_MARGIN_M: f64 = 0.5;

/// How much narrower than the width the map already gives a measurement has to be to be applied.
///
/// Three quarters of a metre, more than [`WIDEN_MARGIN_M`]: making a road narrower on the word of
/// the photo alone is the change that can bite, so it asks for a clearer reading.
pub const NARROW_MARGIN_M: f64 = 0.75;

/// Paved width measured on one edge of the graph.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeasuredWidth {
    pub way_id: u64,
    pub name: Option<String>,
    /// Median extent of the way's stations to the left of the axis, in meters.
    pub left_m: f64,
    /// Median extent of the way's stations to the right of the axis, in meters.
    pub right_m: f64,
    /// Stations the way kept after dropping the outliers.
    pub stations: usize,
    /// Distance between the 25th and the 75th percentile of those stations, in meters.
    pub spread_m: f64,
    /// Stations of the way that read a paved band at all.
    pub read_stations: usize,
}
impl MeasuredWidth {
    /// Paved width the measurement asks for, in meters, before the class bound.
    pub fn width_m(&self) -> f64 {
        self.left_m + self.right_m
    }
}

/// A measurement that changed the width of a way, for the journal.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AppliedWidth {
    pub way_id: u64,
    pub name: Option<String>,
    /// Width the class of the way gave before the measurement.
    pub class_m: f64,
    /// Paved width the way ends up with.
    pub applied_m: f64,
    /// Width the measurement asked for, before the class bound.
    pub measured_m: f64,
    /// The class bound decided the width instead of the measurement itself.
    pub bounded: bool,
    pub stations: usize,
    pub spread_m: f64,
}

/// What one station reads: how far the paved band reaches from the axis, on each side.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StationWidth {
    left_m: f64,
    right_m: f64,
}

/// Paved extent `(left, right)` of one station, in meters from the axis.
///
/// `luma` is the brightness across the road at [`PROFILE_STEP_M`], centred on the axis, missing
/// where the photo did not arrive. `None` when the station does not show a band: no photo, no
/// contrast, a band that starts under the axis (the profile is not on the road), or a band whose
/// edge runs off the end of the profile (there is nothing beside the road to stop it).
pub fn paved_extent_m(luma: &[Option<f32>]) -> Option<(f64, f64)> {
    let n = luma.len();
    let centre = n / 2;
    let median = |values: &mut Vec<f32>| {
        values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        values[values.len() / 2]
    };
    let core_span = ((1.25 / PROFILE_STEP_M) as usize).max(1);
    let outer_span = ((2.0 / PROFILE_STEP_M) as usize).max(1);
    if centre < core_span || n < centre + core_span {
        return None;
    }
    let mut core: Vec<f32> = luma[centre - core_span..=centre + core_span]
        .iter()
        .flatten()
        .copied()
        .collect();
    let mut outer: Vec<f32> = luma
        .iter()
        .take(outer_span)
        .chain(luma.iter().skip(n - outer_span))
        .flatten()
        .copied()
        .collect();
    if core.len() < core_span || outer.len() < outer_span {
        return None;
    }
    let core_luma = median(&mut core);
    let outer_luma = median(&mut outer);
    if (core_luma - outer_luma).abs() < MIN_CONTRAST {
        return None;
    }
    let brighter = core_luma > outer_luma;
    let threshold = if brighter {
        core_luma - PAVED_LUMA_TOLERANCE
    } else {
        core_luma + PAVED_LUMA_TOLERANCE
    };
    let paved = |v: Option<f32>| match v {
        Some(v) => {
            if brighter {
                v >= threshold
            } else {
                v <= threshold
            }
        }
        None => false,
    };
    let gaps = (MAX_GAP_M / PROFILE_STEP_M).round().max(1.0) as usize;
    let edge = |dir: isize| -> Option<f64> {
        let mut gap = 0usize;
        let mut last = centre as isize;
        let mut i = centre as isize + dir;
        while i >= 0 && (i as usize) < n {
            if paved(luma[i as usize]) {
                gap = 0;
                last = i;
            } else {
                gap += 1;
                if gap > gaps {
                    break;
                }
            }
            i += dir;
        }
        // Reaching the end of the profile means the band never ended inside it: there is no road
        // measured here, only ground as bright as the tarmac.
        if i < 0 || i as usize >= n {
            return None;
        }
        (last != centre as isize).then(|| (last as f64 - centre as f64) * PROFILE_STEP_M)
    };
    let left = edge(-1)?;
    let right = edge(1)?;
    let total = right - left;
    (MIN_PAVED_M..=MAX_PAVED_M).contains(&total).then_some((left, right))
}

/// Median of a set of values. The caller has already dropped the empty sets.
fn median_of(values: &mut [f64]) -> f64 {
    values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    values[values.len() / 2]
}

/// Distance between the 25th and the 75th percentile of a set of values.
fn spread_of(values: &mut [f64]) -> f64 {
    values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let pick = |q: f64| values[(((values.len() - 1) as f64) * q).round() as usize];
    pick(0.75) - pick(0.25)
}

/// Width of one way from the extent of its stations, each side on its own median.
///
/// The first pass takes the median of both sides; the second throws away the stations that sit
/// more than [`SIDE_OUTLIER_M`] from them and takes the medians again. `None` when the way has no
/// single width: too few stations, too few of them left, a width out of any single carriageway or
/// stations that still disagree after the trim.
fn robust_width(
    way_id: u64,
    name: Option<String>,
    stations: &[StationWidth],
) -> Option<MeasuredWidth> {
    if stations.len() < MIN_STATIONS {
        return None;
    }
    let mut lefts: Vec<f64> = stations.iter().map(|s| s.left_m).collect();
    let mut rights: Vec<f64> = stations.iter().map(|s| s.right_m).collect();
    let left_m = median_of(&mut lefts);
    let right_m = median_of(&mut rights);
    let kept: Vec<&StationWidth> = stations
        .iter()
        .filter(|s| {
            (s.left_m - left_m).abs() <= SIDE_OUTLIER_M
                && (s.right_m - right_m).abs() <= SIDE_OUTLIER_M
        })
        .collect();
    if kept.len() < MIN_STATIONS || (kept.len() as f64) < MIN_KEPT_SHARE * stations.len() as f64 {
        return None;
    }
    let mut lefts: Vec<f64> = kept.iter().map(|s| s.left_m).collect();
    let mut rights: Vec<f64> = kept.iter().map(|s| s.right_m).collect();
    let mut totals: Vec<f64> = kept.iter().map(|s| s.left_m + s.right_m).collect();
    let left_m = median_of(&mut lefts);
    let right_m = median_of(&mut rights);
    let spread_m = spread_of(&mut totals);
    let total_m = left_m + right_m;
    if !(MIN_PAVED_M..=MAX_PAVED_M).contains(&total_m) || spread_m > MAX_SPREAD_M {
        return None;
    }
    Some(MeasuredWidth {
        way_id,
        name,
        left_m,
        right_m,
        stations: kept.len(),
        spread_m,
        read_stations: stations.len(),
    })
}

/// Reads the paved extent of every station of the route, grouped by the way it belongs to.
fn station_widths_by_way(
    solved: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
) -> BTreeMap<u64, (Option<String>, Vec<StationWidth>)> {
    let mut per_way: BTreeMap<u64, (Option<String>, Vec<StationWidth>)> = BTreeMap::new();
    let mut s = 0.0_f64;
    while s <= solved.total_length_m {
        let sample = solved.sample_at(s);
        s += STATION_STEP_M;
        let Some(edge) = graph.edges.get(sample.edge_idx) else {
            continue;
        };
        // Only paved road is measured: the photograph shows a dirt track as a band too, and that
        // band is not the asphalt this pass is about.
        if edge.tunnel
            || !edge.kind.is_drivable()
            || !matches!(
                edge.surface,
                terracorsa_road_solver::RoadSurfaceType::Asphalt
                    | terracorsa_road_solver::RoadSurfaceType::Cobblestone
            )
        {
            continue;
        }
        let right = sample.tangent.perp();
        let mut luma = Vec::with_capacity(
            ((2.0 * PROFILE_HALF_SPAN_M / PROFILE_STEP_M) as usize) + 1,
        );
        let mut u = -PROFILE_HALF_SPAN_M;
        while u <= PROFILE_HALF_SPAN_M {
            let x = sample.pos.x + right.x * u;
            let z = sample.pos.z + right.z * u;
            let (lat, lon) = proj.unproject(x, z);
            luma.push(sampler.sample_lat_lon(lat, lon).map(|c| luma_of(c)));
            u += PROFILE_STEP_M;
        }
        if let Some((left, right_edge)) = paved_extent_m(&luma) {
            per_way
                .entry(edge.way_id)
                .or_insert_with(|| (edge.name.clone(), Vec::new()))
                .1
                .push(StationWidth {
                    left_m: -left,
                    right_m: right_edge,
                });
        }
    }
    per_way
}

/// Reads the paved width of every edge of the route on the aerial photo.
///
/// Nothing is measured inside a tunnel (there is no photo of the ground) and nothing is measured
/// on an edge with too few stations or with stations that disagree. An empty answer leaves the
/// track exactly as the map describes it.
pub fn measure_paved_width_on_track(
    solved: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
) -> Vec<MeasuredWidth> {
    let measures: Vec<MeasuredWidth> = station_widths_by_way(solved, graph, proj, sampler)
        .into_iter()
        .filter_map(|(way_id, (name, stations))| robust_width(way_id, name, &stations))
        .collect();
    one_width_per_road(measures, &graph.way_groups())
}

/// Brightness of a photo pixel, the one channel the band is read on.
fn luma_of(rgb: [u8; 3]) -> f32 {
    0.299 * f32::from(rgb[0]) + 0.587 * f32::from(rgb[1]) + 0.114 * f32::from(rgb[2])
}

/// Fewest ways a road needs before its width is measured as one (m).
pub const ROAD_MIN_WAYS: usize = 2;

/// Spread of the ways of one road beyond which their widths are a change of the road and not the
/// error of the photograph (m).
///
/// The pixels resolve the asphalt to about a metre and a half: two ways of one carriageway come
/// back as 5,5 m and 7,5 m without the road being anything but the same road. A spread wider than
/// the one the per-way test already accepts is a road that really changes, and its ways keep their
/// own cross-sections.
pub const ROAD_MAX_SPREAD_M: f64 = 3.5;

/// One width per road.
///
/// The map splits a road into ways wherever a tag changes — a bridge, a junction, two edits of the
/// same afternoon — and every way is measured on its own stations. The photograph does not resolve
/// the asphalt finely enough for that: two ways of one carriageway come out a metre and a half
/// apart, and the edge line, which is painted from the width, then comes and goes along a road
/// that never changed. A road is one cross-section, so the ways of one road — the ones the map
/// names the same and the ones that carry it on end to end
/// ([`RoadGraph::way_groups`]) — take the median of their shapes: a way that reads far from it is
/// the error the median is there to drop, and a road whose ways disagree as much as a real change
/// keeps them all.
fn one_width_per_road(measures: Vec<MeasuredWidth>, groups: &[Vec<u64>]) -> Vec<MeasuredWidth> {
    let mut by_way: BTreeMap<u64, usize> = BTreeMap::new();
    for (index, measure) in measures.iter().enumerate() {
        by_way.entry(measure.way_id).or_insert(index);
    }
    let mut out = measures;
    for ways in groups {
        let indices: Vec<usize> = ways.iter().filter_map(|way| by_way.get(way).copied()).collect();
        if indices.len() < ROAD_MIN_WAYS {
            continue;
        }
        let mut widths: Vec<f64> = indices.iter().map(|&i| out[i].width_m()).collect();
        let mut sorted = widths.clone();
        if spread_of(&mut sorted) > ROAD_MAX_SPREAD_M {
            continue;
        }
        let width = median_of(&mut widths);
        let mut lefts: Vec<f64> = indices.iter().map(|&i| out[i].left_m).collect();
        let mut rights: Vec<f64> = indices.iter().map(|&i| out[i].right_m).collect();
        let (left, right) = (median_of(&mut lefts), median_of(&mut rights));
        let shape = (left + right).max(1e-6);
        let stations: usize = indices.iter().map(|&i| out[i].stations).sum();
        for &index in &indices {
            let measure = &mut out[index];
            measure.left_m = width * left / shape;
            measure.right_m = width * right / shape;
            measure.stations = stations;
        }
    }
    out
}

/// Lane count of an edge as a width bound reads it: two lanes where traffic runs both ways.
///
/// A class whose default is one lane (`unclassified`, `residential`) is a two-way road in the
/// map, and the bound of its asphalt is the bound of two lanes.
fn bounded_lanes(edge_lanes: u8, oneway: bool) -> u8 {
    if oneway {
        edge_lanes.max(1)
    } else {
        edge_lanes.max(2)
    }
}

/// Applies the measurements to `graph`, keeping the cross-section of each class.
///
/// A measurement belongs to a way, so every edge of that way takes it. It is applied when it
/// differs from the width the map gives by more than the margin of the direction it moves in
/// ([`WIDEN_MARGIN_M`], [`NARROW_MARGIN_M`]), and always clamped to the range its class and lane
/// count allow ([`min_paved_width_m`](terracorsa_road_solver::HighwayKind::min_paved_width_m),
/// [`max_paved_width_m`](terracorsa_road_solver::HighwayKind::max_paved_width_m)).
///
/// Nothing is touched where the map already has a `width` tag (that is a survey of its own), and
/// nothing inside a built-up area or a street of the urban class: there the asphalt shares its
/// width with sidewalks, doorways and parked cars, and the facade fit is the better answer. Each
/// applied width is split by
/// [`cross_section_m`](terracorsa_road_solver::HighwayKind::cross_section_m), so the lanes stay of a standard
/// width and the rest is paved shoulder.
///
/// Returns the applied measurements, for the journal.
pub fn apply_measured_widths(
    graph: &mut RoadGraph,
    solved: &mut SolvedTrack,
    street: &mut terracorsa_road_solver::StreetAnnotations,
    measured: &[MeasuredWidth],
    urban_test: &dyn Fn(Point2) -> bool,
) -> Vec<AppliedWidth> {
    let mut applied = Vec::new();
    for measure in measured {
        let measured_m = measure.width_m();
        let mut touched: Vec<(usize, f32, f64)> = Vec::new();
        let mut class_m = 0.0_f64;
        let mut applied_m = 0.0_f64;
        let mut bounded = false;
        for edge in graph.edges.iter_mut() {
            if edge.way_id != measure.way_id {
                continue;
            }
            if edge.has_explicit_width
                || edge.kind.is_urban()
                || edge
                    .points
                    .get(edge.points.len() / 2)
                    .is_some_and(|p| urban_test(*p))
            {
                continue;
            }
            let lanes = bounded_lanes(edge.lanes, edge.oneway);
            let cap_m = f64::from(edge.kind.max_paved_width_m(lanes));
            let floor_m = f64::from(edge.kind.min_paved_width_m(lanes));
            // The margin is asked of the reading itself, not of the bounded width: a road the
            // photo reads a metre narrower gets narrower even where the floor of its class is
            // what decides how much.
            let current = f64::from(edge.width_m);
            let moves = measured_m - current;
            if moves <= WIDEN_MARGIN_M && moves >= -NARROW_MARGIN_M {
                continue;
            }
            let target = measured_m.clamp(floor_m, cap_m);
            if (target - current).abs() < 1e-4 {
                continue;
            }
            let total = target as f32;
            let (band, shoulder) = edge.kind.cross_section_m(edge.lanes, total);
            edge.width_m = band + 2.0 * shoulder;
            edge.shoulder_m = shoulder;
            // A width the photograph measured is a surveyed width, not the default of the class:
            // the paint reads it as one (Norma 8.2-IC paints the edge line from 6,50 m of asphalt)
            // and no `width` tag is left to overrule it.
            edge.has_explicit_width = true;
            touched.push((edge.idx, edge.width_m, f64::from(shoulder)));
            if touched.len() == 1 {
                class_m = f64::from(edge.kind.default_width_m(edge.lanes));
                applied_m = f64::from(edge.width_m);
            }
            bounded |= (target - measured_m).abs() > 1e-6;
        }
        if touched.is_empty() {
            continue;
        }
        for (edge_idx, width, shoulder) in &touched {
            for sample in solved.centerline.iter_mut() {
                if sample.edge_idx == *edge_idx {
                    sample.width_m = *width;
                }
            }
            street.edge_shoulders.insert(*edge_idx, *shoulder);
        }
        applied.push(AppliedWidth {
            way_id: measure.way_id,
            name: measure.name.clone(),
            class_m,
            applied_m,
            measured_m,
            bounded,
            stations: measure.stations,
            spread_m: measure.spread_m,
        });
    }
    applied
}

/// Fetches the corridor's photographs and measures the paved width of the route on them.
///
/// The tiles come from the disk cache whenever an earlier run left them there, so a rebuild of
/// the same corridor does not pay for them again. Any failure measures nothing, which leaves the
/// roads with the width the map gives them.
pub fn measure_paved_width_for_route(
    solved: &SolvedTrack,
    graph: &RoadGraph,
    proj: &LocalProjection,
    online: bool,
    cache_dir: Option<&std::path::Path>,
) -> Vec<MeasuredWidth> {
    if !crate::engine::pnoa_covers(proj) {
        return Vec::new();
    }
    let level = crate::marking_detect::MARKING_LEVEL;
    let tiles = crate::marking_detect::corridor_grid_tiles(
        solved,
        proj,
        level,
        PROFILE_HALF_SPAN_M,
    );
    if tiles.is_empty() {
        return Vec::new();
    }
    let client = crate::engine::pnoa_client_for_markings(online, cache_dir);
    let (images, _fetch) = client.fetch_grid_images_cached(&tiles);
    if images.is_empty() {
        return Vec::new();
    }
    let sampler = OrthoGridSampler::new(level, images);
    measure_paved_width_on_track(solved, graph, proj, &sampler)
}
