# TerraCorsa architecture

This document describes what the code in this repository does today, crate by crate. It is written for
people who want to contribute. Where something has not been validated against a live service or inside
the game, the text says so instead of guessing.

TerraCorsa turns real geographic data into a track folder for **Assetto Corsa (2014)**. The user picks a
zone or a route; the program downloads vector road data and elevation data, builds a road graph, solves a
driveable vertical profile, generates triangle meshes, and writes the binary and text files the game reads.

## End-to-end flow

1. **Area or route selection.** A build starts from a `BuildRequest` (`crates/pipeline/src/engine.rs`):
   a WGS84 bounding box plus a `TrackModeSpec` (`RallyStage`, `StreetCircuit`, `FreeRoam`) and an optional
   list of waypoints. The CLI creates it from `--bbox`/`--mode`; the desktop UI creates it from the 2D map,
   which also calls `PipelineRunner::snap_route` to snap clicked points onto the nearest OSM roads and to
   compute the route between them.
2. **Download.** `load_geo_and_elevation` (`crates/pipeline/src/engine.rs`) runs four fetches concurrently:
   OSM vectors through Overpass, the DEM through `GeoProviderRegistry`, and two PNOA orthophoto requests.
   OSM, the Spain DEM, the PNOA imagery and the global terrain tiles are cached on disk, so a repeated
   build of the same area reuses them.
3. **Road graph.** `convert_roads`/`convert_buildings` turn the OSM data into solver inputs
   (`RoadInput`, `BuildingInput`), and `RoadGraph::from_roads` builds the topology.
4. **Route and vertical profile.** `RoadGraph::solve_mode_with_strategy` picks the route for the requested
   mode; `ElevationSolver::solve` computes node elevations with a conjugate-gradient solve over the graph.
5. **Meshes.** `MeshGenerator::generate` produces terrain, road ribbons, junctions, buildings, vegetation
   and roadside props, and also the AI spline and the TV camera placement.
6. **Packing.** The pipeline converts the meshes into `.kn5` scenes. How many `.kn5` files are produced
   depends on the resource profile.
7. **Export.** `AssettoCorsaExporter::export` writes the track folder: `.kn5` files, `models.ini`, AI
   splines, `data/*.ini`, `ui/*`, the map images, `README_TRACK.txt` and `ATTRIBUTION.txt`.

## Workspace layout

| Crate | Path | Role |
| --- | --- | --- |
| `terracorsa-core-geo` | `crates/core-geo` | Projection, geo data types, remote providers, disk caches |
| `terracorsa-road-solver` | `crates/road-solver` | Road graph, routing, vertical profile solver, mesh generation |
| `terracorsa-ac-formats` | `crates/ac-formats` | Assetto Corsa file writers (`.kn5`, `.ai`, `.ini`, JSON, images) |
| `terracorsa-pipeline` | `crates/pipeline` | Orchestration, resource profiles, preview data, checkpoints |
| `terracorsa-cli` | `crates/cli` | `estimate`, `build` and `demo` subcommands |
| `terracorsa-app` | `crates/app` | Desktop window, local HTTP server, TypeScript UI |

The workspace is declared in the root `Cargo.toml` with `license = "AGPL-3.0-or-later"` under
`[workspace.package]`.

## crates/core-geo

Responsibility: everything that deals with the outside world's geospatial data, plus the coordinate
system the rest of the program uses.

Main modules:

- `crates/core-geo/src/proj.rs` — `LocalProjection`, a local transverse Mercator projection centred on a
  caller-supplied origin. The local frame is `+X` East, `+Y` Up, `+Z` South (so `-Z` is north), meters.
  `project`, `project_3d`, `project_ac_f32`, `unproject` and `haversine_distance_m` are the entry points.
- `crates/core-geo/src/types.rs` — `BoundingBox` (optionally aliased `GeoBBox`), `GridCell`,
  `ElevationGrid`, and the vector models `RoadWay`, `BuildingFootprint`, `LandCoverZone`,
  `OsmWaterway`, `StreetLight`, `TrafficSign`, `ParkingLot` inside `OsmData`. `BoundingBox::split_into_cells`
  produces a uniform tile grid; `BoundingBox::corridor_cells` keeps only the cells near a polyline.
  `GridCell::tile_id` formats the tile name as `tile_r{row}_c{col}`, which is the naming used by the
  checkpoint store and by per-cell `.kn5` files.
- `crates/core-geo/src/providers/mod.rs` — the provider façade: `cache`, `europe_global`, `http`, `osm`,
  `spain`.
- `crates/core-geo/src/providers/europe_global.rs` — the `GeoProvider` trait, the four elevation
  providers (`SpainIgnProvider`, `IgnFranceProvider`, `SwisstopoProvider`, `GlobalFallbackProvider`) and
  `GeoProviderRegistry`.
- `crates/core-geo/src/providers/spain.rs` — IGN España WCS client (`IgnWcsClient`, MDT05 as an ASCII grid: the GeoTIFF of the same service rounds to whole metres), PNOA WMS
  client (`PnoaWmsClient`), and a Catastro INSPIRE WFS client (`CatastroWfsClient`). The Catastro client is
  public API but has no caller in the pipeline; buildings come from OSM.
- `crates/core-geo/src/providers/osm.rs` — Overpass client (`OverpassClient`), the Overpass JSON parser,
  and `SyntheticOsmGenerator`, used when a build runs offline.
- `crates/core-geo/src/providers/cache.rs` — `ElevationDiskCache` (binary `TCEL` grids), `OrthoDiskCache`
  (image bytes), `FetchOutcome`, and the bbox quantisation helpers.
- `crates/core-geo/src/providers/http.rs` — `HttpTransport` trait and `CurlHttpTransport`, which shells out
  to the system `curl` binary. It has no retry logic; retries live in the OSM client.

Entry points for callers: `LocalProjection`, `BoundingBox`, `GeoProviderRegistry::with_cached_defaults`,
`OverpassClient::fetch_bbox_cached`, `PnoaWmsClient::fetch_ortho_bbox_cached`.

## crates/road-solver

Responsibility: everything between "a set of road polylines" and "meshes plus an AI spline".

Main modules:

- `crates/road-solver/src/graph.rs` — `RoadGraph::from_roads`, the `TrackMode` enum
  (`RallyStage { waypoints, split_count }`, `StreetCircuit { selection, target_length_m }`, `FreeRoam`),
  `RouteStrategy` (`Auto`, `FullRoad`, `UrbanCircuit`, `MixedGravel`), route solving
  (`solve_mode`, `solve_mode_with_strategy`), waypoint snapping and route auto-tracing, and `SolvedTrack`
  (centreline samples, spawn slots, timing gates).
- `crates/road-solver/src/elevation_solver.rs` — `ElevationSolver` and `ElevationSolverConfig`. It solves a
  sparse symmetric positive-definite system with conjugate gradient, balancing DEM fidelity, smoothness
  springs along polylines, exact pinning of shared intersection nodes, and bridge clearance constraints
  (`min_bridge_clearance_m`, 4.8 m by default) applied as an active set. Bridges and tunnels use much lower
  DEM weight, so their profile is smoother than the terrain under them.
- `crates/road-solver/src/mesh_gen.rs` — `MeshGenerator` and `MeshGenConfig`: terrain grid, road ribbons,
  kerbs, junctions, markings, guardrails, retaining walls, buildings, trees and roadside props. It also
  computes the AI splines (`compute_ai_spline`, `compute_pit_spline`) and TV cameras (`place_tv_cameras`),
  and returns a `GeneratedScene { chunks, ai_fast_lane, ai_pit_lane, tv_cameras }` where each
  `GeneratedChunk` holds `MeshData` (name, material, surface kind, vertices and indices).
- `crates/road-solver/src/types.rs` — `Point2`/`Point3`, `HighwayKind` (per-kind default widths, routing
  cost factors), `RoadSurfaceType` (with grip values used for the AI ideal speed), `SurfaceKind` (mapped to
  the Assetto Corsa material prefixes `1ROAD_`, `1GRASS_`, ...), `RoadInput`, `BuildingInput`,
  `TerrainSampler` and `SolverError`.

Entry point for callers: `RoadGraph::from_roads` → `solve_mode_with_strategy` → `ElevationSolver::solve` →
`MeshGenerator::generate`. `solve_all` in `crates/road-solver/src/lib.rs` runs that chain in one call.

A vertical post-pass in `mesh_gen.rs` filters the centreline elevations with a 6-pass Gaussian kernel and
clamps segment gradients to 9.5%. Banking is applied on rural curves and set to zero on urban road kinds.

## crates/ac-formats

Responsibility: writing Assetto Corsa files. Nothing here reads geographic data.

Main modules:

- `crates/ac-formats/src/exporter.rs` — `SimExporter` trait, `TrackPackageInput` (the full description of
  what to write: chunks, spawns, AI lanes, cameras, street lights, attribution sources, ...),
  `AssettoCorsaExporter`, and `AcRallyExporterStub`. `AttributionSource` and `generate_attribution_txt`
  live here. The Assetto Corsa Rally exporter is a documented scaffold: it can emit a
  `stage_manifest.json` preview, not a playable stage.
- `crates/ac-formats/src/kn5.rs` — native binary `.kn5` writer. `KN5_MAX_VERTICES_U16` is 65,535;
  `split_mesh_16bit` splits larger meshes automatically. `generate_default_textures` synthesises the
  fallback texture set used when a scene brings no textures.
- `crates/ac-formats/src/ai.rs` — `fast_lane.ai` / `pit_lane.ai` writer: header version 7, 18-byte primary
  points (`[x, y, z, dist, id]`) and 72-byte extended records.
- `crates/ac-formats/src/configs.rs` — the text outputs: `models.ini`, `surfaces.ini`, `cameras.ini`,
  `lighting.ini`, `map.ini`, `ui_track.json`, `ext_config.ini`, `README_TRACK.txt`, and the PNG rendering
  for `map.png`, `ui/outline.png`, `ui/preview.png`.
- `crates/ac-formats/src/csp_live.rs` — the experimental CSP live-streaming script generator.

Entry point for callers: `AssettoCorsaExporter::export(&TrackPackageInput, &Path) -> ExportReport`.

## crates/pipeline

Responsibility: putting the pieces in the right order and choosing how much work to do at once.

Main modules:

- `crates/pipeline/src/engine.rs` — `PipelineRunner` (`build`, `preview`, `snap_route`, `demo_request`,
  `default_bbox_for_mode`, `build_live_cell_kn5`), the request/response types (`BuildRequest`,
  `BuildSummary`, `PreviewData`, `StageTimings`), the geo loading stage, the `.kn5` packing strategies, and
  the preview payload the UI consumes.
- `crates/pipeline/src/profile.rs` — `ResourceProfile` (`LowResources`, `Medium`, `Fast`) and
  `ResourceEstimator`.
- `crates/pipeline/src/checkpoint.rs` — `DiskCheckpointStore`, the per-cell manifest used by the
  low-resource packing path.

`PipelineError` wraps the errors of the other three crates, so a caller sees one error type.

## crates/cli

Responsibility: a thin command-line front end; it only parses arguments and calls the pipeline.

- `crates/cli/src/args.rs` — hand-written argument parsing (no clap), the `CliCommand` enum and
  `usage_text`.
- `crates/cli/src/main.rs` — `run_estimate`, `run_build`, `run_demo`, and `execute_build`, which prints the
  output folder, the `.kn5` names, cell count, road length, building count and any warnings.

## crates/app

Responsibility: the desktop application — a local HTTP server plus a web UI rendered in a native window.

- `crates/app/src/main.rs` — creates the window with `tao`, embeds the UI with `wry`, and serves the UI over
  HTTP. On Linux it can also start a tray icon (`ksni`).
- `crates/app/src/lib.rs` — `start_server`, `serve_forever`, the request router, the live-streaming daemon
  state, the `/api/*` handlers and the window-command handlers.
- `crates/app/src/http.rs` — a minimal HTTP/1.1 request reader and response writer.
- `crates/app/src/detect.rs` — locates the Assetto Corsa `content/tracks` folder and opens folders/URLs in
  the OS.
- `crates/app/build.rs` — regenerates `ui/app.js` from `src-ui/*.ts`.
- `crates/app/src-ui/*.ts` — the UI sources; `crates/app/ui/index.html`, `style.css` and the generated
  `app.js` are what the window actually loads.

## Data flow between crates

```mermaid
flowchart TD
    A[GPS bbox + mode<br/>BuildRequest] --> B{online?}
    B -- yes --> C[core-geo: Overpass OSM<br/>DEM provider registry<br/>PNOA orthophoto]
    B -- no --> D[core-geo: synthetic scene]
    C --> E[core-geo: OsmData + ElevationGrid]
    D --> E
    E --> F[road-solver: RoadGraph::from_roads]
    F --> G[road-solver: solve_mode_with_strategy]
    G --> H[road-solver: ElevationSolver CG]
    H --> I[road-solver: MeshGenerator::generate]
    I --> J[pipeline: kn5 chunking by profile]
    J --> K[ac-formats: AssettoCorsaExporter::export]
    K --> L[track folder on disk]
    I --> M[pipeline: PreviewData]
    M --> N[app: /api/preview -> 3D viewer]
```

## Data sources

### Provider selection

Elevation is served by a registry of `GeoProvider` implementations, created by
`GeoProviderRegistry::with_cached_defaults` in `crates/core-geo/src/providers/europe_global.rs`. Each
provider answers `supports_bbox` for a region, and carries a `priority`. `register` keeps the list sorted by
descending priority, `providers_for_bbox` returns every provider that covers the box in that order, and
`best_provider_for_bbox` returns the first one.

| Provider id | Implementation | Region test | Priority | Nominal DEM |
| --- | --- | --- | --- | --- |
| `spain-ign` | `SpainIgnProvider` | Iberian Peninsula, Balearics, Ceuta/Melilla, Canaries (`in_spain_envelope`) | 100 | 2 m |
| `france-ign` | `IgnFranceProvider` | Metropolitan France and Corsica | 90 | 1 m |
| `ch-swisstopo` | `SwisstopoProvider` | 45.8–47.85 N, 5.9–10.55 E | 90 | 2 m |
| the rest of `providers/` | `DeclarativeElevationProvider`, with `tiled = true` through `tiled_relief.rs` and `cog.rs` | The outline in each manifest | 95–101 | 0.5–2.5 m |
| `global-fallback` | `GlobalFallbackProvider` | Anywhere within 85 N–85 S | 10 | 30 m |

The pipeline does not ask for a single best provider: `fetch_online_elevation` walks `providers_for_bbox`
and returns the first success, pushing a warning for each failure. That is how a Spain build falls through
to the global tiles if IGN rejects the request.

### What is downloaded

| Source | Where | What the code fetches |
| --- | --- | --- |
| OpenStreetMap | `crates/core-geo/src/providers/osm.rs` (`OverpassClient`) | Overpass API query for roads, buildings, land cover, waterways, signs and street lights inside the bbox |
| IGN España MDT | `crates/core-geo/src/providers/spain.rs` (`IgnWcsClient`) | WCS 2.0.1 `GetCoverage` from `https://servicios.idee.es/wcs-inspire/mdt`, coverage `Elevacion4258_5` (5 m) or `Elevacion4258_2` (2 m), GeoTIFF, falling back to ASCII Grid |
| IGN España PNOA | `crates/core-geo/src/providers/spain.rs` (`PnoaWmsClient`) | WMS 1.3.0 `GetMap` of layer `OI.OrthoimageCoverage` from `https://www.ign.es/wms-inspire/pnoa-ma`, a single 1024×1024 image plus a 2×2 tiled split |
| IGN France RGE ALTI | `crates/core-geo/src/providers/europe_global.rs` (`IgnFranceProvider`) | WCS 2.0.1 `GetCoverage` from `https://data.geopf.fr/wcs/ows`, coverage `IGNF_RGE-ALTI_5M` or `IGNF_RGE-ALTI_1M` |
| Swisstopo swissALTI3D | `crates/core-geo/src/providers/europe_global.rs` (`SwisstopoProvider`) | STAC item query on `https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissalti3d` |
| AWS Terrain Tiles | `crates/core-geo/src/providers/europe_global.rs` (`GlobalFallbackProvider`) | Mapzen Terrarium PNG tiles from `https://s3.amazonaws.com/elevation-tiles-prod/terrarium`, zoom level 12 |

Resolution choice is driven by the target resolution the pipeline asks for, which is 5.0 m
(`fetch_online_elevation` in `crates/pipeline/src/engine.rs`): Spain therefore selects MDT05, and France
selects the 5 m RGE ALTI coverage. The 2 m and 1 m coverages are only requested when a caller asks for a
finer target.

Two limits worth knowing:

- PNOA only exists for Spain. `fetch_ortho_bbox_cached` returns `GeoError::UnsupportedRegion` for any other
  bbox, and the pipeline turns that into a warning and falls back to procedural terrain shading.
- The Swiss provider builds a STAC search URL and parses the response body as an elevation payload. That
  path is covered only by mocked-HTTP tests; it has not been checked against the live service.

`GlobalFallbackProvider` also contains URL builders for Copernicus GLO-30, ESA WorldCover and Meta canopy
height, but no code path downloads them today: its `fetch_elevation_cached` only requests Terrarium tiles.
The attribution test in `crates/pipeline/src/engine.rs` pins that the generated notice must not claim
Copernicus DEM.

### Cache

`crates/core-geo/src/providers/cache.rs` implements two persistent caches:

- `ElevationDiskCache` stores `ElevationGrid`s as binary `TCEL` files (magic `TCEL`, version 1, with the
  geographic bounds and an optional nodata sentinel), so a cached grid can be projected again later.
- `OrthoDiskCache` stores orthophoto image bytes keyed by bbox and pixel size.

Both key their entries on the bounding box quantised to `1e-4` degrees (roughly 10 m), which is why a
slightly moved selection still hits the same entry. Writes go through a temp file plus rename. The cache
directory is `$TERRACORSA_CACHE_DIR` when set, otherwise the platform user cache directory plus
`terracorsa`, with a temp-directory fallback when no user cache dir exists.

`FetchOutcome<T>` reports `cache_hit` and a human-readable `source` for every fetch, and the pipeline copies
those flags into `StageTimings`.

Only the providers built through `with_cached_defaults` get a cache handle: the registry registers the Spain
provider and the global fallback with a disk cache, and the France and Switzerland providers without one, so
their requests always go to the network.

### ATTRIBUTION.txt

`AttributionSource` and `generate_attribution_txt` live in `crates/ac-formats/src/exporter.rs`. The notice
text for each source is a constant next to the enum, so the licence lines cannot drift per track. The
exporter writes `ATTRIBUTION.txt` from `TrackPackageInput::data_sources`, deduplicated and in the order the
sources were added.

The pipeline fills that list while it loads data: `OpenStreetMap` whenever OSM vectors were used, `Pnoa`
when an orthophoto was retrieved, and the elevation notice mapped from the provider id that actually served
the DEM (`elevation_attribution`). A build that runs offline has no sources, so its `ATTRIBUTION.txt`
contains only the "Generated with TerraCorsa" line. `README_TRACK.txt` deliberately carries no licence
text and points at `ATTRIBUTION.txt`.

## Track modes

The three modes differ in the graph work they ask for, not only in naming.

- **Rally stage (A→B)** — `TrackMode::RallyStage { waypoints, split_count }`. The route is the shortest
  sensible path through the given waypoints; with fewer than two waypoints the pipeline calls
  `graph.auto_trace_route` over the bbox, and if that fails it uses the longest drivable road. Side
  branches off the stage are closed off with barriers, and the exported track gets an A→B start and finish
  gate instead of a lap line.
- **Street circuit** — `TrackMode::StreetCircuit { selection, target_length_m }`. With three or more
  waypoints the pipeline builds a `CircuitSelection::WaypointSequence`; otherwise it lets the solver pick an
  `Area` loop near the bbox. The result is a closed loop, which is what makes the AI spline and the lap
  timing work.
- **Free roam** — `TrackMode::FreeRoam` keeps every road and intersection open. It is also the fallback the
  pipeline uses when another mode reports that it could not find a route.

Mode also drives the default number of grid slots when the caller does not set `grid_slots`: 12 for a
circuit, 2 for a rally stage, 16 for free roam (in `AssettoCorsaExporter::export`).

## Resource profiles

`ResourceProfile` (`crates/pipeline/src/profile.rs`) has three variants, exposed on the command line as
`low`, `medium` and `fast` (`Medium` is the default). The differences in behaviour are these:

| | `LowResources` (`low`) | `Medium` | `Fast` |
| --- | --- | --- | --- |
| Rayon worker threads | 2 if the machine has 4 or more logical cores, else 1 | half the logical cores, minimum 1 | all logical cores |
| Terrain tile size | the same | the same | the same |
| `.kn5` packing | three merged files: `terrain.kn5`, `roads.kn5`, `buildings.kn5` | the same three files | one merged file, `<slug>.kn5` |

Every entry point of the pipeline — `build`, `preview` and the live cells of the app — builds the ray
pool of `worker_threads()` (`ProfilePool`, `crates/pipeline/src/profile_pool.rs`) and installs the whole
run on it, so the thread setting covers every parallel stage of a run: the geo and photo fetches, the
outer relief, the meshes, the surface core and its markings clip, the chunk conversion and the export.
Nothing of a run is left on `rayon`'s global pool. The CLI and the app share those entry points, so a
build makes the same use of the machine whichever of the two started it.

Every `.kn5` embeds the textures its own materials name. The game does not look for a texture in the other
files of a track: a file that relied on a neighbour came out magenta, so the exporter refuses to write one
(`check_textures_embedded`, `crates/ac-formats/src/exporter.rs`).

`ResourceEstimator` (`crates/pipeline/src/profile.rs`) is what `terracorsa estimate` calls. It converts the
bbox to meters and km², guesses street and building counts from fixed density constants when no observed
counts are supplied, and derives cell counts, disk size, peak RAM and runtime from per-profile literals.
These are heuristics, not measurements: the numbers it prints are meant for comparing profiles on the same
area, not for planning real hardware. Note that its `cell_size_m()` (500/750/1000 m) is only used by the
estimator; the mesh generator uses the values in the table above.

## Output formats

`AssettoCorsaExporter::export` writes this layout. Every path below is produced by
`crates/ac-formats/src/exporter.rs` unless noted otherwise.

| File | Contents | Writer |
| --- | --- | --- |
| `<chunk>.kn5` (one per chunk; names depend on the profile) | Binary scene: embedded textures, materials, node tree | `kn5.rs`, `write_kn5_file` |
| `models.ini` | One `[MODEL_n]` section per `.kn5` with `FILE=`, `POSITION=`, `LOD_IN=`, `LOD_OUT=` | `configs.rs`, `generate_models_ini` |
| `ai/fast_lane.ai` | AI racing line, closed for circuits | `ai.rs`, `write_ai_file` |
| `ai/pit_lane.ai` | Pit lane line, open, only when at least two pit points exist | `ai.rs`, `write_ai_file` |
| `data/surfaces.ini` | The 12 AC surfaces with friction, damping, vibration and `_EXT_SURFACE_TYPE` | `configs.rs`, `generate_surfaces_ini` |
| `data/cameras.ini` | TV cameras with position, forward, up, FOV range and in/out points | `configs.rs`, `generate_cameras_ini` |
| `data/lighting.ini` | Sun pitch and heading, ambient and diffuse multipliers | `configs.rs`, `generate_lighting_ini` |
| `data/map.ini` | Map projection parameters for the in-game track map | `configs.rs`, `generate_map_ini` |
| `data/pacenotes.json` | Pacenotes derived from a 25 m curvature window, crests and long straights | `crates/pipeline/src/engine.rs` |
| `map.png` (track root, not `data/`) | Track outline as an image | `configs.rs`, `render_map_png` |
| `ui/outline.png` | Outline used by the AC UI | `configs.rs`, `render_outline_png` |
| `ui/preview.png` | Preview card | `configs.rs`, `render_preview_png` |
| `ui/ui_track.json` | Name, description, tags, geotags, length, width, pitboxes, `run` | `configs.rs`, `generate_ui_track_json` |
| `README_TRACK.txt` | Name, slug, generator line, origin GPS, pointer to `ATTRIBUTION.txt` | `configs.rs`, `generate_readme_track` |
| `ATTRIBUTION.txt` | Generator line plus one notice per data source actually used | `exporter.rs`, `generate_attribution_txt` |
| `extension/ext_config.ini` | CSP config: rain, grass FX, night facade adjustment, street lamp light series | `configs.rs`, `generate_ext_config_ini` |
| `extension/lua/cell_manifest.json`, `extension/lua/script.lua` | Only with `--live-csp` | `csp_live.rs` |

Two details that matter when debugging an export:

- The `.kn5` writer embeds the textures in the file; there are no loose texture files in the track folder.
  Meshes larger than 65,535 vertices are split into `..._sub0`, `..._sub1` nodes automatically.
- `data/surfaces.ini` gains a `[_SCRIPTING_PHYSICS]` block with `ALLOW_TRACK_SCRIPTS=1` and
  `WAV_PITCH=extended-0` when live streaming is enabled.

A build for `--sim ac-rally` writes no `.kn5` at all: it emits `stage_manifest.json` and
`data/pacenotes.json` and adds a warning that the exporter is a scaffold.

## Desktop application

`crates/app` is a native window (a `tao` window with an embedded `wry` web view) that shows a UI served by a
local HTTP server in the same process. The UI is plain HTML/CSS/JS; the window is not a separate frontend
build toolchain beyond the TypeScript bundling described below.

### Local HTTP server

`crates/app/src/main.rs` binds `127.0.0.1` on `DEFAULT_DAEMON_PORT` (41077) and falls back to an ephemeral
port if that one is taken; `--port` overrides the port, `--no-open`/`--headless` runs the server without a
window, and `--tray` starts with the window hidden and a tray icon on Linux. The bound port is stored in the
shared daemon state so `/api/info` and `/api/live/status` can advertise the URL.

The server is deliberately minimal: `crates/app/src/http.rs` parses an HTTP/1.1 request and writes a
response with permissive CORS headers, and `serve_forever_with_window` handles each connection on its own
thread. It binds loopback only and has no authentication. Routes handled in `crates/app/src/lib.rs`:

| Route | Purpose |
| --- | --- |
| `GET /api/info` | Core count, default AC tracks dir, daemon port and URL, version |
| `GET /api/geocode` | Place lookup for the map search box, with an offline preset fallback |
| `POST /api/open-url` | Opens an external URL in the OS browser |
| `GET /api/progress` | Snapshot of the current build phase |
| `POST /api/estimate` | Runs `ResourceEstimator` |
| `POST /api/snap-route` | Snaps waypoints to OSM roads and returns the route and padded bbox |
| `POST /api/preview` | Runs `PipelineRunner::preview` (meshes, spline, lights, ortho tiles) |
| `POST /api/build`, `POST /api/generate` | Full build into a temporary folder |
| `POST /api/install` | Builds straight into `<Assetto Corsa tracks dir>/<slug>` |
| `GET /api/live/status`, `POST /api/live/activate`, `GET /api/live/cell` | Live-streaming daemon used by the CSP script |
| `POST|GET /api/window/{minimize,maximize,close,drag,tray,restore}` | Window control from the UI chrome |
| `GET /`, `/index.html`, `/app.js`, `/style.css` | The UI assets, embedded into the binary at compile time |
| anything else | `404 Not Found` |

The Assetto Corsa folder is detected by `crates/app/src/detect.rs`, which tries the usual Steam library
paths on Linux and Windows and falls back to a writable folder under the system temp directory.

### The UI and the generated bundle

The UI sources are TypeScript under `crates/app/src-ui/`; the window loads the **generated** bundle
`crates/app/ui/app.js`, not the `.ts` files. `index.html`, `style.css` and `app.js` are embedded into the
app binary with `include_str!`, so a UI change needs a `cargo build` to be visible.

| Module | Role |
| --- | --- |
| `main.ts` | Entry point: wires the DOM, panels, buttons and window chrome |
| `map2d.ts` | Leaflet map: OSM and PNOA layers, bbox drawing, waypoint markers, route overlay |
| `viewer3d.ts` | Three.js preview: renders the meshes, AI spline, lights and ortho tiles from `/api/preview` |
| `dropdowns.ts` | Custom dropdown/popover widgets used instead of native `<select>` |
| `presets.ts` | Area presets, slugs, bbox helpers |
| `state.ts` | Shared mutable state and small DOM helpers |
| `liveDaemon.ts` | Live-streaming card and polling of `/api/live/status` |
| `types.ts` | Type definitions shared by the modules |

`bun build src-ui/main.ts --outfile ui/app.js --target browser --format iife` produces `ui/app.js`. There are
three ways that command gets run:

1. `crates/app/build.rs` runs it during `cargo build`, but only when a `.ts` file is newer than `ui/app.js` or
   the bundle is missing. It looks for bun in `$BUN`, then on `PATH`, then in `~/.bun/bin/bun`; if bun is
   absent and `ui/app.js` already exists, the build continues with the committed bundle and only prints a
   warning.
2. `bun run build` inside `crates/app` (the script in `crates/app/package.json`).
3. `bun run dev` adds `--watch` for UI work.

The same `package.json` defines `typecheck` as `tsc --noEmit`; TypeScript is the only dev dependency.

`ui/index.html` loads Leaflet 1.9.4 and three.js 0.160.0 from the unpkg CDN and then `/app.js`, so the UI
needs network access for the map and the 3D view even when a build runs offline.

### 3D preview

`viewer3d.ts` creates a Three.js `WebGLRenderer` in a canvas, a sky-dome shader, a hemisphere light and a
directional sun, plus fog. The geometry comes from the `PreviewData` payload that `PipelineRunner::preview`
returns: merged meshes per material, terrain points, building boxes, the AI spline, street lights, tree
positions and the PNOA orthophoto tiles as data URLs. Textures for asphalt, grass and the other materials
are drawn procedurally into canvases at runtime with `THREE.CanvasTexture`, so the preview does not need the
`.kn5` files at all. Nothing is written to disk in preview mode.

### Live streaming (idea, not finished)

The CSP live-streaming mode (`--live-csp`) is experimental and has not been tested inside the game; it will be
redesigned, so this document does not describe its internals.

## Building, testing and repository rules

```bash
# Build everything
cargo build --workspace

# Run every test in the workspace
cargo test --workspace

# The desktop app (needs the platform web view libraries)
cargo run -p terracorsa-app

# The CLI
cargo run -p terracorsa-cli -- --help
```

The workspace uses edition 2021, `license = "AGPL-3.0-or-later"` and a dev profile with `opt-level = 2`.
`crates/road-solver` has no dependencies at all. The external crates are in the other crates: `serde`,
`serde_json`, `thiserror`, `roxmltree`, `urlencoding`, `png` and `dirs` in `core-geo`; `png` and `serde` in
`ac-formats`; `rayon` in `pipeline`; `tao` and `wry` in `app`.

Repository rules that are enforced by tests rather than by review:

- **No emojis in the UI assets.** `crates/app/src/lib.rs` asserts that `ui/index.html`, `ui/app.js` and
  `ui/style.css` contain no character in the ranges U+2600–U+27BF or U+1F300–U+1FAFF.
- **No native `<select>` in the UI.** The same test asserts that `index.html` contains no `<select`, and that
  the custom dropdown markup (`fd-dropdown`) is present. Several assertions in that test pin specific element
  ids, so renaming one means updating the test.
- **SPDX header in every source file.** `.rs` and `.ts` files start with
  `// SPDX-License-Identifier: AGPL-3.0-or-later` (the copyright line above or below it varies by file).

Note that the emoji rule applies to the UI assets only. Some Rust strings, such as the resource-profile
labels in `crates/pipeline/src/profile.rs`, do contain emoji and are printed by `terracorsa estimate`.

## Acknowledgements

The conjugate-gradient solve for road elevations and several of the per-road-type width and slope rules are
inspired by EarthNG (https://github.com/Alezx311/earthng, MIT).

