// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa-pipeline` — Connects `terracorsa-core-geo`, `terracorsa-road-solver`, and
//! `terracorsa-ac-formats` under three selectable resource profiles (`LowResources`,
//! `Medium`, `Fast`) with pre-build resource estimation.

pub mod asphalt_tone;
pub mod audit;
pub mod audit_pass;
pub mod card_place;
pub mod curve_signs;
pub mod earth_tone;
pub mod data_audit;
pub mod draw_cost;
pub mod engine;
pub mod explain;
pub mod exam;
pub mod float_math;
pub mod furniture;
pub mod grid_hash;
pub mod ground;
pub mod haze;
pub mod horizon;
pub mod journal;
pub mod kn5tool;
pub mod marking_detect;
pub mod paved_width;
pub mod mem;
pub mod preview;
pub mod profile;
pub mod profile_pool;
mod rail_seat;
pub mod render;
pub mod road_platform;
pub mod roadlink;
pub mod share_code;
pub mod sign_rules;
mod stage_arrows;
mod ribbon_settle;
mod wall_clear;
pub mod stage_search;
pub mod timings;
pub mod walk_check;

pub use audit::{
    analyze, find_main_kn5, is_road_mesh_name, sample_ai_line, write_plan_png, AuditConfig, AuditReport, Feature,
    KilometreRow, Percentiles, RoadSurface, Sample, SpeedReport, Step, CURVATURE_HALF_WINDOW_M,
    G, REPORTED_SPEEDS_KMH, SAMPLE_STEP_M, SMOOTH_HALF_WINDOW_M, STEP_THRESHOLD_M,
};
pub use card_place::{
    card_city, country_of, merge_settlements, pick_card_place, place_reach_bbox, place_weight,
    region_country, settlements_around, settlements_of, tagged_country, Settlement,
    CARD_PLACE_REACH_M, SETTLEMENT_PLACES,
};
pub use marking_detect::{
    compute_marking_maps, corridor_grid_tiles, detect_longitudinal_lines,
    detect_markings_on_strip, detect_markings_on_track, detect_transverse_markings,
    estimate_observed_paint_width_m, extract_straightened_strip, render_debug_strip_png,
    run_marking_detection_for_bbox, DetectedMarking, DetectionReport, DetectionSummary,
    LateralRole, MarkingDetectorConfig, MarkingKind, MarkingResponseMaps, OrthoGridSampler,
    PhotoSampler, StraightenedStrip, StretchReport,
};
pub use engine::{
    current_progress, plan_box_landscape, plan_box_landscape_with_horizon,
    plan_box_terrain_tiles, plan_ortho_grid_tiles, plan_terrain_tiles, progress_history,
    settlements_near_ends, suggest_track_name, terrain_uv_bounds, BoxLandscapePlan, BuildRequest,
    BuildSummary, CardLanguage, LiveProgressState, OrthoSummary, OrthoTileSummary, OsmSource,
    PacenoteEntry, PhaseStep, PipelineError, PipelineRunner, PreviewBuilding, PreviewData,
    PreviewLight, PreviewPoiSign, PreviewRoadLine, PreviewSplinePoint, RouteProbeDoubleBack,
    RouteProbeReport, RouteProbeRequest, RouteProbeRoad, RouteProbeWaypoint, RouteStyle, SimTarget,
    SnapRouteRequest, SnapRouteResponse, StageTimings, TerrainTilePlan, TrackModeSpec,
    EXPORT_PHASES, PREVIEW_PHASES,
};
pub use ground::{
    audit_ground_kn5, audit_ground_kn5_files, is_ground_mesh_name, is_paved_edge_mesh_name,
    EdgeKind, GroundReport, GroundSurface, Hump, BAND_M, RISE_LIMIT_M, RISE_REACH_M,
    WORST_STRETCHES,
};
pub use journal::LogEntry;
pub use share_code::{
    CodeError, CodeMode, CodeWarning, TrackCode, CODE_PREFIX, CODE_VERSION,
    CIRCUIT_CLOSE_TOLERANCE_M, GPX_SAMPLE_SPACING_M,
};
pub use stage_search::{
    StageCandidateResponse, StageCorners, StageRelief, StageSearchRequest, StageSearchResponse,
    StageSurface, StageVillages,
};
pub use preview::{
    encode_preview_scenes, EncodedPreview, PreviewEncoder, PreviewMaterial, PreviewMesh,
    PreviewScene,
};
pub use profile::{
    normalize_horizon_km, peak_ram_key, BuildMode, EstimateOptions, LocalDataAvailability,
    NetworkEstimate, OrthoTileCoverage, PhotoResolution, ProfileEstimate, ResourceEstimateReport,
    ResourceEstimator, ResourceProfile, TreeDensity, DEFAULT_HORIZON_KM, SIGN_ATLAS_CELL_PX,
    TERRAIN_TILE_M,
};
pub use profile_pool::{
    forget_observed_workers, note_workers, observed_workers, ProfilePool,
};
pub use timings::{NetworkSource, TimingAverage, TimingBook};

