// SPDX-License-Identifier: AGPL-3.0-or-later

import type { GroundFootprint } from "./groundFloor";
import type { StreetCameraState } from "./streetCamera";
import type { BuildingBox } from "./viewerInput";

export type TrackMode = "rally" | "circuit" | "freeroam";
export type RouteStyle = "auto" | "full_road" | "urban_circuit" | "mixed_gravel";
export type ResourceProfileId = "low" | "medium" | "fast";
export type SimTarget = "ac" | "ac-rally";
export type MapLayerKind = "osm" | "pnoa";
export type MapToolKind = "center" | "route" | "draw-bbox" | "streetview";
export type WorkspaceView = "map" | "3d";
/** The two camera states of the single 3D view: the aerial orbit and the street camera. */
export type CameraMode = "aerial" | "street";
export type TimeOfDay = "day" | "sunset" | "night";
export type WindowStyle = "flow" | "cupertino";

export type BBox = [number, number, number, number];
export type LatLon = [number, number];

export interface MapUndoSnapshot {
  bbox: BBox;
  points: LatLon[];
  snappedRouteLatLon: LatLon[];
  mapTool: MapToolKind;
}

export interface SnapRouteUturn {
  waypoint_index: number;
  position: LatLon;
}

export interface SnapRouteHook {
  waypoint_index: number;
  distance_m: number;
  /** What the click sat on: `track`, `footway` or `unpaved`. */
  refused: string;
}

export interface SnapRouteResponse {
  snapped_waypoints: LatLon[];
  road_names: string[];
  route_latlon: LatLon[];
  total_length_m: number;
  suggested_bbox: BBox;
  uturns: SnapRouteUturn[];
  suggested_name?: string | null;
  hooks?: SnapRouteHook[];
}

export interface PresetConfig {
  name: string;
  mode: TrackMode;
  bbox: BBox;
  points: LatLon[];
}

export interface GeocodeItem {
  display_name: string;
  source: string;
  lat: number;
  lon: number;
  bbox: BBox;
}

export interface ProfileEstimate {
  cli_name: ResourceProfileId;
  estimated_peak_ram_mb: number;
  estimated_disk_mb: number;
  estimated_calc_secs: number;
  estimated_network_secs: number;
  /** Ese perfil pide sus propias teselas de foto: la descarga va desglosada por fuente. */
  network?: NetworkEstimate[];
  estimated_time_secs: number;
}

export interface NetworkEstimate {
  key: string;
  label: string;
  available_locally: boolean;
  estimated_secs: number;
}

/// Teselas de foto aérea que pediría una generación y cuántas están ya en la caché de disco.
export interface OrthoTileCoverage {
  total: number;
  cached: number;
}

export interface LocalDataAvailability {
  regions_covering: string[];
  osm_cached: boolean;
  elevation_cached: boolean;
  /** Teselas del MDT que necesita la caja y cuántas están ya en la caché. */
  elevation_tiles?: OrthoTileCoverage;
  /** Por perfil: las teselas de foto que pediría esa caja y cuántas están en la caché. */
  ortho_tiles: Record<string, OrthoTileCoverage>;
  /** Por perfil: las teselas de foto del paisaje (resto de la caja y horizonte). */
  landscape_photo_tiles?: Record<string, OrthoTileCoverage>;
  /** Teselas del MDT del relieve exterior del paisaje. */
  landscape_relief_tiles?: OrthoTileCoverage;
  ortho_uncovered: boolean;
}

/** Un proveedor que debía contestar primero y no lo hizo. */
export interface ElevationFallback {
  /** Nombre corto que usa la interfaz («IGN»). */
  failed_provider: string;
  /** Por qué falló, en una frase. */
  reason: string;
}

/** De dónde salió el relieve de la última vista previa. */
export interface ElevationSummary {
  provider_id: string;
  provider: string;
  cell_size_m: number;
  from_cache: boolean;
  tiles_total: number;
  tiles_cached: number;
  retries: number;
  fallback?: ElevationFallback | null;
}

export interface EstimateReport {
  area_km2: number;
  /** Memoria física libre ahora mismo (MiB). */
  available_ram_mb?: number;
  estimated_streets: number;
  estimated_buildings: number;
  profiles: ProfileEstimate[];
  local: LocalDataAvailability;
  network: NetworkEstimate[];
  estimated_network_secs: number;
  estimated_calc_secs: number;
  region_suggestion?: {
    id: string;
    name: string;
    size_bytes?: number | null;
  };
}

export interface PreviewSplinePoint {
  pos: [number, number, number];
  dir: [number, number, number];
  normal: [number, number, number];
  width_left: number;
  width_right: number;
  distance: number;
  ideal_speed: number;
}

/// Una malla del `.kn5`: qué material la dibuja y dónde están sus vértices en el búfer
/// binario que sirve `/api/preview/scene.bin` (desplazamientos en bytes).
export interface PreviewMesh {
  name: string;
  chunk: string;
  material: string;
  vertex_count: number;
  index_count: number;
  position_byte_offset: number;
  normal_byte_offset: number;
  uv_byte_offset: number;
  index_byte_offset: number;
  lod_in?: number;
  lod_out?: number;
}

/// Un material del `.kn5`, tal y como se escribió al juego.
export interface PreviewMaterial {
  name: string;
  shader: string;
  alpha_tested: boolean;
  blend: string;
  diffuse_texture: string | null;
  normal_texture: string | null;
  ambient: number;
  diffuse: number;
  specular: number;
  specular_exp: number;
  emissive: [number, number, number];
  uv_scale: number;
}

export interface PreviewLight {
  pos: [number, number, number];
  color?: [number, number, number];
  range_m?: number;
}

export interface PreviewBuilding {
  x: number;
  y: number;
  z: number;
  width_m: number;
  depth_m: number;
  height_m: number;
}

export interface PreviewRoadLine {
  id: number;
  name: string;
  width_m: number;
  is_main_route: boolean;
  points: [number, number, number][];
}

export interface PreviewPoiSign {
  x: number;
  y: number;
  z: number;
  label: string;
  category: string;
}

export interface PacenoteEntry {
  distance_m: number;
  position: [number, number, number];
  kind: string;
  label: string;
  severity: number;
}

export interface PreviewData {
  origin_lat: number;
  origin_lon: number;
  meters_per_deg_lat: number;
  meters_per_deg_lon: number;
  base_elevation_m: number;
  road_points: [number, number, number][];
  buildings: PreviewBuilding[];
  meshes: PreviewMesh[];
  materials: PreviewMaterial[];
  textures: string[];
  scene_bytes: number;
  scene_id?: number | null;
  ai_spline: PreviewSplinePoint[];
  street_lights: PreviewLight[];
  tree_count: number;
  driveable_roads?: PreviewRoadLine[];
  poi_signs?: PreviewPoiSign[];
  pacenotes?: PacenoteEntry[];
  min_y: number;
  max_y: number;
}

export interface StageTimings {
  osm_fetch_ms: number;
  elev_fetch_ms: number;
  ortho_fetch_ms?: number;
  road_solve_ms: number;
  mesh_gen_ms: number;
  kn5_write_ms: number;
  total_ms: number;
  osm_cache_hit: boolean;
  elev_cache_hit: boolean;
}

export interface LogEntry {
  time: string;
  stage: string;
  source: string;
  message: string;
  duration_ms?: number | null;
}

export interface OrthoFailure {
  provider: string;
  kind: "http" | "timeout" | "network" | "not_image";
  status?: number | null;
  attempts: number;
}

export interface OrthoSummary {
  provider: string;
  available: boolean;
  width: number;
  height: number;
  meters_per_pixel: number;
  tiles_total: number;
  tiles_cached: number;
  tiles_failed: number;
  /** Teselas que solo llegaron en su copia de 256 px. */
  tiles_low_quality?: number;
  retries: number;
  capped: boolean;
  /** Número de losetas de terreno con foto propia. */
  texture_count?: number;
  /** Bytes DDS que ocupan esas losetas, mipmaps incluidos. */
  texture_bytes?: number;
  /** Resolución de las losetas junto a la ruta. */
  near_meters_per_pixel?: number;
  /** Resolución de las losetas lejanas. */
  far_meters_per_pixel?: number;
  failure?: OrthoFailure | null;
}

export interface LiveProgressState {
  running: boolean;
  phase_index: number;
  total_phases: number;
  message: string;
  elapsed_ms: number;
  log?: LogEntry[];
}

export interface BuildSummary {
  slug: string;
  output_dir: string;
  kn5_files: string[];
  cell_count: number;
  road_length_m: number;
  building_count: number;
  live_csp_enabled: boolean;
  sim_target: string;
  /** Real process peak RSS (VmHWM) in MiB measured when the run finished. */
  peak_ram_mb?: number;
  preview?: PreviewData;
  warnings?: string[];
  timings?: StageTimings;
  ortho?: OrthoSummary | null;
  elevation?: ElevationSummary | null;
  log?: LogEntry[];
  error?: string;
}

export interface ServerInfoResponse {
  logical_cores: number;
  default_ac_tracks_dir: string;
  config_dir?: string;
  cache_dir?: string;
  daemon_port?: number;
  daemon_url?: string;
  version: string;
}

export interface LiveStatusPayload {
  active: boolean;
  daemon_port?: number;
  daemon_url?: string;
  active_slug?: string | null;
  streamed_cells: number;
  last_cell?: string | null;
  registered_tracks?: number;
}

export interface LiveActivateResponse {
  ok: boolean;
  status?: LiveStatusPayload;
  summary?: BuildSummary | null;
  error?: string;
}

export interface AppState {
  mode: TrackMode;
  routeStyle: RouteStyle;
  profile: ResourceProfileId;
  sim: SimTarget;
  layer: MapLayerKind;
  preset: string;
  bbox: BBox;
  points: LatLon[];
  snappedRouteLatLon: LatLon[];
  snappedRouteLengthM: number;
  customSpawn: [number, number, number, number] | null;
  daemonUrl: string;
  liveDaemonActive: boolean;
  trayPaused3D: boolean;
  streamedCells: number;
  gridSlots: number;
  gridSlotsCustom: boolean;
  lastEstimate: EstimateReport | null;
  lastPreview: PreviewData | null;
  lastBuildSummary: BuildSummary | null;
  lastOutDir: string | null;
  mapStreetViewPinMode: boolean;
  mapTool: MapToolKind;
  activeView: WorkspaceView;
  pendingFitBbox: boolean;
  winStyle: WindowStyle;
  isMaximized: boolean;
}

export interface ThreeController {
  camMode: CameraMode;
  tod: TimeOfDay;
  yaw: number;
  pitch: number;
  dist: number;
  target: any;
  /** "Caer aquí" camera: position on the ground, climb and heading at street level. */
  street: StreetCameraState;
  /** Field of view used at street level; the aerial view keeps the default. */
  fovDeg: number;
  keys: Record<string, boolean>;
  /** Ground meshes the ground ray is cast against. */
  groundMeshes: any[];
  /** Extent of every ground mesh, so off the map the floor is its nearest border. */
  groundFootprint: GroundFootprint | null;
  /** Building bounding boxes used to keep the camera outside structures. */
  buildingBoxes: BuildingBox[];
  skyMat: any;
  showAids: boolean;
  showRoadOverlay: boolean;
  helpGroup: any;
  roadOverlayGroup: any;
  startMarker: any;
  moveSpeedMult: number;
  mouseSensitivity: number;
  lampMaterials: any[];
  lampHalos: any[];
  pointLights: any[];
}

export interface ThreeSceneHandle {
  scene: any;
  worldGroup: any;
  lightGroup: any;
  helpGroup: any;
  camera: any;
  ctrl: ThreeController;
  sampleGroundY: (x: number, z: number, fallbackY?: number) => number;
  applyTimeOfDay: (tod: TimeOfDay) => void;
  applyRenderProfile: (mode: CameraMode) => void;
  setAidsEnabled: (enabled: boolean) => void;
  fitShadowsTo: (min: number[], max: number[]) => void;
  setRoadOverlayVisible: (visible: boolean) => void;
  /** Shows or hides the street HUD and the "back to the aerial view" button for the camera state. */
  updateCameraUi: () => void;
  /** R: turns the street camera around, 180 degrees. */
  turnAround: () => void;
  setSpawnAtCurrentCamera: () => void;
  /** Drops the street camera at eye height on the point under the cursor ("Caer aquí"). */
  dropHereAtClientPoint: (clientX: number, clientY: number) => boolean;
  /** "Caer aquí" on the point the aerial view is looking at (centre of the canvas). */
  dropHereAtViewCenter: () => boolean;
  /** "Caer aquí" at a coordinate, for the entry from the 2D map. */
  dropHereAtLatLon: (lat: number, lon: number) => boolean;
  /** Pins the start line at the point under the cursor. */
  setSpawnAtClientPoint: (clientX: number, clientY: number) => void;
  /** Leaves the street camera and goes back to the aerial orbit without moving the camera. */
  backToAerial: () => void;
  openRealGoogleStreetView: () => void;
  updateCameraHudLabel: () => void;
  update3DTelemetryPopover: () => void;
  /** Writes the viewer's texts again after a change of language. */
  refreshTexts: () => void;
  resetViewForPreview?: (targetY: number, dist: number) => void;
}

export interface ContextMenuItem {
  sep?: boolean;
  label?: string;
  action?: () => void;
}

export type UpdatePeriod = "never" | "weekly" | "monthly";
export type WhenUncovered = "ask" | "auto_download" | "try_online";
export type RegionStatusCode = "downloading" | "ready" | "error";
export type SettingsSectionId = "general" | "quality" | "cache" | "regions" | "advanced";
export type PhotoResolution = "normal" | "high";
export type TreeDensity = "low" | "normal" | "high";
export type HorizonKm = 1 | 3 | 5 | 8 | 12;

export interface SavedZone {
  preset: string;
  name: string;
  bbox: BBox;
  points: [number, number][];
}

export interface SettingsResponse {
  update_period: UpdatePeriod;
  when_uncovered: WhenUncovered;
  download_textures_on_start: boolean;
  language?: "es" | "en" | null;
  cache_dir?: string | null;
  effective_cache_dir?: string;
  cache_limit_mb?: number | null;
  cache_ortho?: boolean;
  cache_elevation?: boolean;
  photo_resolution?: PhotoResolution;
  tree_density?: TreeDensity;
  horizon_km?: HorizonKm;
  /** Resource profile the app opens with; `medium` when the saved file has none. */
  profile?: ResourceProfileId;
  /** Complete OSM with the IGN's official road network; off by default. */
  official_roads?: boolean;
  /** Complete OSM's buildings out of the Catastro (floors and the houses OSM never mapped). */
  fill_catastro_buildings?: boolean;
  /** Experimental: single surface mesh per tile (ground and road together); on by default. */
  surface_core?: boolean;
  /** Last area the user worked on; the app opens there on the next start. */
  last_zone?: SavedZone | null;
}

export interface TextureAssetStatus {
  key: string;
  label: string;
  source: string;
  cached: boolean;
  bytes: number;
  bytes_human: string;
}

export interface TextureSource {
  id: string;
  name: string;
  license: string;
  page: string;
}

export interface TextureProgress {
  running: boolean;
  automatic: boolean;
  current: string | null;
  done: number;
  total: number;
  fraction: number;
}

export interface TexturesStatusResponse {
  cache_dir: string;
  total: number;
  downloaded: number;
  missing: number;
  bytes: number;
  bytes_human: string;
  expected_bytes: number;
  expected_human: string;
  sources: TextureSource[];
  assets: TextureAssetStatus[];
  auto_download: boolean;
  error: string | null;
  progress: TextureProgress;
}

export interface RegionSuggestionInfo {
  id: string;
  name: string;
  size_bytes: number | null;
  /** Whether this leaf region is already downloaded and chunked. */
  installed?: boolean;
}

export interface RegionEntry {
  id: string;
  name: string;
  parent: string | null;
  size_bytes: number | null;
  status: RegionStatusCode | null;
  data_date: string | null;
}

export interface RegionCatalogResponse {
  available: boolean;
  stale: boolean;
  count: number;
  error: string | null;
  regions: RegionEntry[];
}

export interface InstalledRegion {
  id: string;
  name: string;
  status: RegionStatusCode | null;
  data_date: string | null;
  downloaded_on: string | null;
  size_bytes: number | null;
  cells: number;
  cells_bytes: number;
  error: string | null;
  /** Chunk-filter version its cells were built with; `0` means "before it was versioned". */
  filter_version: number;
  /** The cells predate the current chunk filter, so the region can be re-chunked offline. */
  needs_rechunk: boolean;
}

export interface ActiveDownload {
  id: string;
  downloaded: number;
  downloaded_human: string;
  total: number | null;
  total_human: string | null;
  fraction: number | null;
}

export interface RegionsStatusResponse {
  cache_dir: string;
  regions: InstalledRegion[];
  active: ActiveDownload | null;
  queued: string[];
  settings: SettingsResponse;
  last_update_check_unix: number | null;
}

export interface CoverageResponse {
  covered: boolean;
  installed: boolean;
  region: RegionSuggestionInfo | null;
  /** Leaf regions that cover the box; a frontier crossing yields two or more. */
  regions?: RegionSuggestionInfo[];
  data_date: string | null;
  index_available: boolean;
}

export interface CachePart {
  part: string;
  label: string;
  bytes: number;
  bytes_human: string;
  files: number;
}

export interface CacheUsageResponse {
  cache_dir: string;
  parts: CachePart[];
  total_bytes: number;
  total_human: string;
}

export interface NoOsmDataError {
  error: "no_osm_data";
  message: string;
  region: RegionSuggestionInfo | null;
  /** Every leaf region the box touches; `region` is the first one. */
  regions?: RegionSuggestionInfo[];
}

export interface NoElevationDataError {
  error: "no_elevation_data";
  message: string;
  provider: string;
  reason: string;
}

declare global {
  interface Window {
    TerraCorsaApp: {
      getState: () => AppState;
      setMode: (mode: TrackMode) => void;
      setProfile: (profile: ResourceProfileId) => void;
      setPreset: (presetKey: string) => void;
      setLayer: (layer: MapLayerKind) => void;
      setMapTool: (tool: MapToolKind) => void;
      setGridSlots: (val: number | string, custom?: boolean) => void;
      setStatus: (text: string) => void;
      snapBboxToViewport: () => void;
      applyWindowStyle: (style: WindowStyle) => void;
      switchTab: (which: WorkspaceView) => void;
      setWorkspaceView: (which: WorkspaceView) => void;
      setCameraMode: (mode: CameraMode) => void;
      runPipeline: (action: "preview" | "build" | "install") => Promise<void>;
      refreshEstimate: (immediate?: boolean) => Promise<void>;
      geocode: () => Promise<void>;
    };
  }
}
