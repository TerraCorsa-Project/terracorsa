// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa-road-solver` — Self-contained road topology, track mode routing,
//! Conjugate Gradient vertical profile solver, 3D mesh generator, and AI/camera
//! spline computation for TerraCorsa.

pub mod ai_loop;
mod branch_loops;
pub mod building_cover;
mod bridge_approach;
mod bridge_edge;
pub mod cross_section;
pub mod elevation_solver;
pub mod facade;
pub mod far_relief;
pub mod fuel_station;
pub mod graph;
pub mod junction_grade;
pub mod landscape;
pub mod mesh_gen;
pub mod mesh_names;
pub mod open_edges;
mod open_world_grade;
mod mouth_layout;
pub mod roundabouts;
mod roof_plan;
pub mod paved_areas;
pub mod plot_wall;
pub mod props;
pub mod reach;
pub mod region_style;
pub mod ribbon_joint;
pub mod band_end;
pub mod rock;
pub mod route_guidance;
pub mod route_keepout;
pub mod shopfront;
pub mod sight;
pub mod square;
pub mod street_front;
pub mod stage_finder;
pub mod stage_dressing;
pub mod street_fit;
pub mod surface;
pub mod terrain_grade;
pub mod town;
pub mod types;
pub mod water;

pub use ai_loop::{plan_ai_loop, AiLoop, AiLoopMode, AiLoopStep, AI_LOOP_LANE_M, AI_LOOP_MAX_M};
pub use cross_section::{
    carriageway_offset, carriageway_slope, ditch_depth_for_section, ditch_offset,
    peralte_percent_for_radius, peralte_rad, smooth_peralte, VergeConfig, VergeSection,
    CROWN_SLOPE, DITCH_GRAVEL_CUT_M, DITCH_HALF_M, DITCH_LIP_M, MAX_PERALTE_GRAD_RAD_PER_M,
};
pub use elevation_solver::{
    BridgeCrossingInfo, ElevationSolution, ElevationSolver, ElevationSolverConfig,
};
pub use far_relief::{
    emit_far_tiles, far_step_for_cell, FarMeshBuilder, FarRing, FAR_EDGE_SKIRT_M,
    FAR_REFINE_RELIEF_M, FAR_SEAM_SKIRT_M, FAR_STEP_MAX_M, FAR_STEP_MIN_M, FAR_TARGET_STEP_M,
};
pub use graph::{
    CenterlineSample, CircuitSelection, EdgeRef, EdgeStep, GraphNode, JunctionGroup, KerbSide,
    KerbZone, RoadEdge, RoadGraph, RouteDetour, RouteDoubleBack, RouteLeg, RoutePlan, RouteStrategy,
    RouteUturn, SideRoadExit, SolvedModeKind, SolvedTrack, SpawnKind, SpawnSlot, StageWaypoint,
    TimingGate, TrackMode, WaypointAttachment, WaypointChoice, WaypointRoad, DETOUR_WARN_EXCESS_M,
    DETOUR_WARN_RATIO, DEFAULT_JUNCTION_CLUSTER_M, MAX_JUNCTION_GROUP_SPAN_M,
    SNAP_CANDIDATE_RADIUS_M,
};
pub use landscape::{
    build_closure_barrier, build_decor_buildings, build_decor_castle_walls, build_decor_roads,
    build_decor_roads_on_surface, build_decor_roads_welded, build_decor_walls,
    decor_ribbon_joints, emit_far_tile, emit_mid_tile, RibbonJointReport,
    emit_mid_tile_with_seam, emit_mid_tile_with_water, emit_mid_tile_with_water_and_seam,
    far_tile_cell, mid_step_for_area, mid_tile_mesh_name, plan_open_world_ways, plan_rings,
    plan_side_stubs, side_stub_length_m, trim_edge_points, trimmed_elevations,
    DecorBuildingSettings, DecorRoadSettings, EdgeTrim, FarTile, RingPlan, RingSettings, SideStubs,
    StubBarrier, TerrainSurfaceIndex, FAR_STEP_M, FAR_TILE_KEY_BASE, MID_SKIRT_M,
    OUTER_RING_DEFAULT_M, ROAD_NETWORK_RADIUS_M, SIDE_STUB_MAX_M, SIDE_STUB_MIN_M,
};
pub use mesh_gen::{
    barrier_marks_edge, building_street_facades, castle_wall_height_m, delineator_spacing_m,
    emit_castle_wall_runs, find_carriageway_overlays, reach_of, terrain_uv, AiLanePoint,
    CarriagewayOverlay, DelineatorReport,
    GeneratedChunk, GeneratedScene, MeshData, MeshGenConfig, MeshGenerator, StreetFacingFacade,
    TvCamera, Vertex, BIONDA_MIN_RUN_M,
    BIONDA_RUN_JOIN_GAP_M, CASTLE_WALL_DEFAULT_HEIGHT_M,
    CASTLE_WALL_MAX_HEIGHT_M, CASTLE_WALL_MERLON_HEIGHT_M, CASTLE_WALL_MERLON_LEN_M,
    CASTLE_WALL_MERLON_PERIOD_M, CASTLE_WALL_MIN_HEIGHT_M, CASTLE_WALL_THICKNESS_M,
    DELINEATOR_BARRIER_MIN_RUN_M, DELINEATOR_DEPTH_M, DELINEATOR_HEIGHT_M, DELINEATOR_WIDTH_M,
    GUARDRAIL_DROP_THRESHOLD_M,
};
pub use mesh_names::{
    is_drivable_mesh_name, is_road_mesh_name, is_wheel_surface_name, surface_key,
};
pub use paved_areas::{
    PavedAreaPlan, RoadSample, PAVED_AREA_REACH_M, SLAB_GROUND_CLEARANCE_M,
};
pub use street_fit::{
    count_buildings_overlapping_carriageways, fit_urban_streets_to_facades, StreetFitStats,
    MAX_BUILDING_INTRUSION_M, MIN_OSM_SIDEWALK_M, MIN_URBAN_CARRIAGEWAY_M,
};
pub use reach::{
    slice_polyline, Band, Crossing, FullClip, Reach, ReachKind, CAP_FENCE_MARGIN_M,
    OPEN_WORLD_CAP_M, OPEN_WORLD_MARGIN_M, RALLY_CAP_M, RALLY_FULL_M,
};
pub use route_guidance::{
    plan_route_guidance, FenceSpot, GuidedJunction, JunctionArm, ARM_FENCE_EXTRA_M, ARM_FENCE_M,
    ARM_STRAIGHTER_DEG, ARM_WIDTH_MARGIN_M, FENCE_CLEARANCE_M, GUIDANCE_ADVANCE_M, TRACK_FENCE_M,
    GUIDANCE_REPEAT_M, TRACK_WIDTH_M,
};
pub use route_keepout::RouteKeepOut;
pub use terrain_grade::{RoadDistanceField, FINE_REACH_M, GRADE_REACH_M};
pub use types::{
    BridgeStructure, BuildingInput, CentreLine, GridTerrain, HighwayKind, LakeInput, MeshMaterial,
    ParkingLane, PavedAreaInput, PavedAreaKind, PhotoPaint, Point2, Point3, RoadInput,
    RoadStreetTags, RoadSurfaceType, SidewalkTag, SolverError, StreetAnnotations, SurfaceKind,
    TerrainSampler, WallInput, WaterInput, WaterwayInput, WaterwayKind,
    IRRIGATION_CANAL_MAX_WIDTH_M,
};
pub use water::{WaterBand, WaterPlan};

/// End-to-end convenience entry point: builds [`RoadGraph`], solves the requested [`TrackMode`],
/// runs [`ElevationSolver`], and generates [`GeneratedScene`].
pub fn solve_all(
    roads: &[RoadInput],
    buildings: &[BuildingInput],
    terrain: &dyn TerrainSampler,
    mode: &TrackMode,
    elevation_config: ElevationSolverConfig,
    mesh_config: MeshGenConfig,
) -> Result<(RoadGraph, SolvedTrack, ElevationSolution, GeneratedScene), SolverError> {
    let graph = RoadGraph::from_roads(roads)?;
    let solved = graph.solve_mode(mode)?;
    let elevations = ElevationSolver::new(elevation_config).solve(&graph, terrain)?;
    let scene = MeshGenerator::new(mesh_config).generate(&graph, &solved, &elevations, terrain, buildings);
    Ok((graph, solved, elevations, scene))
}
