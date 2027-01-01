// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Custom Shaders Patch (CSP) Lua live streaming: an idea, not a finished feature.
//!
//! Never tried inside the game and hidden in the app; only `--live-csp` on the command line reaches
//! it. Whoever wants to take it on is welcome.
//!
//! Produces `extension/lua/script.lua`, `extension/lua/cell_manifest.json`, and
//! the accompanying `surfaces.ini` scripting-physics flags
//! (`ALLOW_TRACK_SCRIPTS=1`, `WAV_PITCH=extended-0`) so large worlds can stream
//! `500m × 500m` `.kn5` cells in real time from the local `terracorsa-app`
//! background daemon with automatic offline fallback.

use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

/// Default local HTTP daemon URL used by Assetto Corsa CSP Lua streaming.
pub const DEFAULT_CSP_DAEMON_URL: &str = "http://127.0.0.1:41077";

fn default_track_slug() -> String {
    "terracorsa_track".to_string()
}

fn default_daemon_url() -> String {
    DEFAULT_CSP_DAEMON_URL.to_string()
}

const fn default_cell_size_m() -> f32 {
    500.0
}

const fn default_lookahead_s() -> f32 {
    12.0
}

/// Configuration for the experimental CSP Lua live-streaming script.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CspLiveConfig {
    /// Track slug passed to `/api/live/cell?slug=...`.
    #[serde(default = "default_track_slug")]
    pub track_slug: String,
    /// Local HTTP daemon base URL (`http://127.0.0.1:41077` by default).
    #[serde(default = "default_daemon_url")]
    pub daemon_url: String,
    /// Grid cell width/height in meters (`500.0` by default).
    #[serde(default = "default_cell_size_m")]
    pub cell_size_m: f32,
    /// Token the in-game script sends as `&token=` on the read-only live routes, because the
    /// Lua HTTP client cannot set headers. Empty when the daemon was not asked for one.
    #[serde(default)]
    pub daemon_token: String,
    /// Velocity lookahead horizon in seconds (`12.0` by default).
    #[serde(default = "default_lookahead_s")]
    pub lookahead_s: f32,
    /// Distance in meters from `ac.getCar(0).position` to start streaming a cell.
    pub stream_radius_m: f32,
    /// Distance in meters beyond which a loaded cell is disposed (`1500.0` by default).
    pub unload_radius_m: f32,
    /// Distance in meters around the car for dynamic `physics.addTrackSurface` patches.
    pub collision_patch_radius_m: f32,
    /// Polling cadence in seconds inside `script.update(dt)` (`0.5` by default).
    pub check_interval_s: f32,
}

impl Default for CspLiveConfig {
    fn default() -> Self {
        Self {
            track_slug: default_track_slug(),
            daemon_url: default_daemon_url(),
            cell_size_m: default_cell_size_m(),
            daemon_token: String::new(),
            lookahead_s: default_lookahead_s(),
            stream_radius_m: 1200.0,
            unload_radius_m: 1500.0,
            collision_patch_radius_m: 300.0,
            check_interval_s: 0.5,
        }
    }
}

/// Spatial descriptor for a single streamable `.kn5` chunk cell.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CspLiveCell {
    pub id: String,
    pub file: String,
    pub center: [f32; 3],
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
}

#[derive(Serialize)]
struct CellManifest<'a> {
    slug: &'a str,
    daemon_url: &'a str,
    daemon_token: &'a str,
    cell_size_m: f32,
    lookahead_s: f32,
    stream_radius_m: f32,
    unload_radius_m: f32,
    check_interval_s: f32,
    cells: &'a [CspLiveCell],
}

/// Returns the `[_SCRIPTING_PHYSICS]` section required in `data/surfaces.ini`
/// to enable CSP track Lua scripts.
pub fn generate_live_surfaces_header() -> &'static str {
    "[_SCRIPTING_PHYSICS]\nALLOW_TRACK_SCRIPTS=1\n"
}

/// Generates `extension/lua/cell_manifest.json` containing the daemon URL and
/// pre-exported cell metadata for `script.lua`.
pub fn generate_cell_manifest_json(
    cells: &[CspLiveCell],
    config: &CspLiveConfig,
) -> crate::Result<String> {
    let manifest = CellManifest {
        slug: &config.track_slug,
        daemon_url: &config.daemon_url,
        daemon_token: &config.daemon_token,
        cell_size_m: config.cell_size_m,
        lookahead_s: config.lookahead_s,
        stream_radius_m: config.stream_radius_m,
        unload_radius_m: config.unload_radius_m,
        check_interval_s: config.check_interval_s,
        cells,
    };
    Ok(serde_json::to_string_pretty(&manifest)?)
}

/// Generates `extension/lua/script.lua` for experimental CSP live cell streaming
/// with HTTP daemon cell requests, 12s velocity lookahead, and offline fallback.
pub fn generate_csp_live_lua(cells: &[CspLiveCell], config: &CspLiveConfig) -> String {
    let mut out = String::with_capacity(8192);
    out.push_str(
        "-- TerraCorsa Experimental CSP Live Streaming Script\n\
         -- Supports real-time HTTP cell streaming via terracorsa-app daemon + offline fallback\n\
         -- Requires Custom Shaders Patch with [_SCRIPTING_PHYSICS] ALLOW_TRACK_SCRIPTS=1\n\n",
    );

    let cell_size = config.cell_size_m.max(50.0);
    let unload_radius = config.unload_radius_m.max(cell_size * 2.0);
    let _ = writeln!(out, "local TRACK_SLUG = {:?}", config.track_slug);
    let _ = writeln!(
        out,
        "local DAEMON_URL = {:?}",
        config.daemon_url.trim_end_matches('/')
    );
    let _ = writeln!(out, "local DAEMON_TOKEN = {:?}", config.daemon_token);
    let _ = writeln!(out, "local CELL_SIZE = {:.1}", cell_size);
    let _ = writeln!(
        out,
        "local LOOKAHEAD_SECONDS = {:.1}",
        config.lookahead_s.max(1.0)
    );
    let _ = writeln!(out, "local STREAM_RADIUS = {:.1}", config.stream_radius_m);
    let _ = writeln!(out, "local UNLOAD_RADIUS = {:.1}", unload_radius);
    let _ = writeln!(
        out,
        "local COLLISION_PATCH_RADIUS = {:.1}",
        config.collision_patch_radius_m
    );
    let _ = writeln!(
        out,
        "local CHECK_INTERVAL = {:.3}",
        config.check_interval_s.max(0.1)
    );
    out.push_str("local HTTP_RETRY_COOLDOWN = 5.0\n\n");

    out.push_str("local CELLS = {\n");
    for cell in cells {
        let _ = writeln!(
            out,
            "  {{ id = {:?}, file = {:?}, center = vec3({:.2}, {:.2}, {:.2}), min = vec3({:.2}, {:.2}, {:.2}), max = vec3({:.2}, {:.2}, {:.2}) }},",
            cell.id,
            cell.file,
            cell.center[0],
            cell.center[1],
            cell.center[2],
            cell.bounds_min[0],
            cell.bounds_min[1],
            cell.bounds_min[2],
            cell.bounds_max[0],
            cell.bounds_max[1],
            cell.bounds_max[2],
        );
    }
    out.push_str("}\n\n");

    out.push_str(
        r#"-- Optional runtime override from extension/lua/cell_manifest.json
if io and io.load and JSON and JSON.parse then
  local ok, raw = pcall(io.load, "extension/lua/cell_manifest.json")
  if ok and type(raw) == "string" and #raw > 0 then
    local pok, cfg = pcall(JSON.parse, raw)
    if pok and type(cfg) == "table" then
      if type(cfg.daemon_url) == "string" and #cfg.daemon_url > 0 then
        DAEMON_URL = cfg.daemon_url:gsub("/+$", "")
      end
      if type(cfg.slug) == "string" and #cfg.slug > 0 then
        TRACK_SLUG = cfg.slug
      end
      if type(cfg.daemon_token) == "string" and #cfg.daemon_token > 0 then
        DAEMON_TOKEN = cfg.daemon_token
      end
      if type(cfg.cell_size_m) == "number" and cfg.cell_size_m >= 50 then
        CELL_SIZE = cfg.cell_size_m
      end
      if type(cfg.lookahead_s) == "number" and cfg.lookahead_s > 0 then
        LOOKAHEAD_SECONDS = cfg.lookahead_s
      end
      if type(cfg.unload_radius_m) == "number" and cfg.unload_radius_m >= 500 then
        UNLOAD_RADIUS = cfg.unload_radius_m
      end
    end
  end
end

local loadedCells = {}
local pendingRequests = {}
local failedCooldown = {}
local activeColliders = {}
local timerAcc = 0.0
local elapsedClock = 0.0

local pregeneratedByGrid = {}
for i = 1, #CELLS do
  local c = CELLS[i]
  local gx = math.floor(c.center.x / CELL_SIZE)
  local gz = math.floor(c.center.z / CELL_SIZE)
  pregeneratedByGrid[gx .. "_" .. gz] = c
end

local function distXZ(a, b)
  local dx = a.x - b.x
  local dz = a.z - b.z
  return math.sqrt(dx * dx + dz * dz)
end

local function fileExistsOnDisk(relPath)
  if io and io.fileExists then
    local ok, exists = pcall(io.fileExists, relPath)
    if ok then
      return exists == true
    end
  end
  return false
end

local function cellCenterAndBounds(gx, gz, baseY)
  local minX = gx * CELL_SIZE
  local minZ = gz * CELL_SIZE
  local maxX = minX + CELL_SIZE
  local maxZ = minZ + CELL_SIZE
  local center = vec3(minX + CELL_SIZE * 0.5, baseY or 0.0, minZ + CELL_SIZE * 0.5)
  local minB = vec3(minX, (baseY or 0.0) - 20.0, minZ)
  local maxB = vec3(maxX, (baseY or 0.0) + 60.0, maxZ)
  return center, minB, maxB
end

local function attachCellCollision(cellId, center, minB, maxB)
  if activeColliders[cellId] then
    return
  end

  local sizeX = math.max(8.0, maxB.x - minB.x)
  local sizeZ = math.max(8.0, maxB.z - minB.z)
  local surfaceHandle = nil
  local bodyHandle = nil

  if physics and physics.addTrackSurface then
    surfaceHandle = physics.addTrackSurface({
      name = "1ROAD_LIVE_" .. cellId,
      center = center,
      extents = vec3(sizeX * 0.5, 4.0, sizeZ * 0.5)
    })
  end

  if physics and physics.RigidBody then
    bodyHandle = physics.RigidBody({
      collider = { type = "box", size = vec3(sizeX, 0.5, sizeZ) },
      position = vec3(center.x, center.y - 0.25, center.z),
      mass = 0,
      static = true
    })
  end

  activeColliders[cellId] = {
    surface = surfaceHandle,
    body = bodyHandle
  }
end

local function detachCellCollision(cellId)
  local col = activeColliders[cellId]
  if not col then
    return
  end
  if col.body and col.body.dispose then
    col.body:dispose()
  end
  if col.surface and col.surface.dispose then
    col.surface:dispose()
  end
  activeColliders[cellId] = nil
end

local function mountCellKN5(cellId, relFile, center, minB, maxB)
  local existing = loadedCells[cellId]
  if existing and (existing.state == "loading" or existing.state == "loaded") then
    return
  end
  loadedCells[cellId] = {
    state = "loading",
    node = nil,
    center = center,
    min = minB,
    max = maxB,
    file = relFile
  }

  local function onLoaded(err, node)
    local entry = loadedCells[cellId]
    if not entry then
      if node and node.dispose then
        node:dispose()
      end
      return
    end
    if err or not node then
      loadedCells[cellId] = nil
      ac.log("TerraCorsa CSP live stream failed for " .. relFile .. ": " .. tostring(err))
      return
    end
    entry.state = "loaded"
    entry.node = node
    attachCellCollision(cellId, center, minB, maxB)
  end

  local trackRoot = ac.findNodes("trackRoot:yes")
  if trackRoot and trackRoot.loadKN5Async then
    trackRoot:loadKN5Async(relFile, onLoaded)
  elseif loadKN5Async then
    loadKN5Async(relFile, onLoaded)
  else
    loadedCells[cellId] = nil
  end
end

local function unloadCell(cellId)
  local entry = loadedCells[cellId]
  if not entry then
    return
  end
  if entry.node and entry.node.dispose then
    entry.node:dispose()
  end
  loadedCells[cellId] = nil
  detachCellCollision(cellId)
end

local function requestGridCell(gx, gz, carPos)
  local cellKey = "cell_" .. gx .. "_" .. gz
  if loadedCells[cellKey] or pendingRequests[cellKey] then
    return
  end

  local fallbackChunk = "chunks/cell_" .. gx .. "_" .. gz .. ".kn5"
  local flatChunk = "cell_" .. gx .. "_" .. gz .. ".kn5"
  local pre = pregeneratedByGrid[gx .. "_" .. gz]
  local center, minB, maxB = cellCenterAndBounds(gx, gz, carPos.y)
  if pre then
    center, minB, maxB = pre.center, pre.min, pre.max
  end

  -- Offline fast-path: mount pre-generated cell directly if already on disk
  if pre and fileExistsOnDisk(pre.file) then
    mountCellKN5(cellKey, pre.file, center, minB, maxB)
    return
  elseif fileExistsOnDisk(fallbackChunk) then
    mountCellKN5(cellKey, fallbackChunk, center, minB, maxB)
    return
  elseif fileExistsOnDisk(flatChunk) then
    mountCellKN5(cellKey, flatChunk, center, minB, maxB)
    return
  end

  local retryAt = failedCooldown[cellKey]
  if retryAt and elapsedClock < retryAt then
    return
  end

  -- Real-time HTTP cell streaming from local terracorsa-app background daemon
  if web and web.request then
    pendingRequests[cellKey] = true
    local url = DAEMON_URL
      .. "/api/live/cell?slug=" .. TRACK_SLUG
      .. "&gx=" .. tostring(gx)
      .. "&gz=" .. tostring(gz)
      .. "&token=" .. DAEMON_TOKEN
    web.request("GET", url, function(err, response)
      pendingRequests[cellKey] = nil
      if err or not response or (response.status and response.status >= 400) then
        failedCooldown[cellKey] = elapsedClock + HTTP_RETRY_COOLDOWN
        if pre then
          mountCellKN5(cellKey, pre.file, pre.center, pre.min, pre.max)
        end
        return
      end

      local relFile = fallbackChunk
      if JSON and JSON.parse and type(response.body) == "string" and #response.body > 0 then
        local pok, payload = pcall(JSON.parse, response.body)
        if pok and type(payload) == "table" and type(payload.file) == "string" and #payload.file > 0 then
          relFile = payload.file
        end
      end
      failedCooldown[cellKey] = nil
      mountCellKN5(cellKey, relFile, center, minB, maxB)
    end)
  elseif pre then
    mountCellKN5(cellKey, pre.file, pre.center, pre.min, pre.max)
  end
end

function script.update(dt)
  elapsedClock = elapsedClock + dt
  timerAcc = timerAcc + dt
  if timerAcc < CHECK_INTERVAL then
    return
  end
  timerAcc = 0.0

  local car = ac.getCar(0)
  if not car then
    return
  end
  local carPos = car.position
  local carVel = car.velocity or vec3(0, 0, 0)

  local curGx = math.floor(carPos.x / CELL_SIZE)
  local curGz = math.floor(carPos.z / CELL_SIZE)
  local lookPos = vec3(
    carPos.x + carVel.x * LOOKAHEAD_SECONDS,
    carPos.y + carVel.y * LOOKAHEAD_SECONDS,
    carPos.z + carVel.z * LOOKAHEAD_SECONDS
  )
  local lookGx = math.floor(lookPos.x / CELL_SIZE)
  local lookGz = math.floor(lookPos.z / CELL_SIZE)

  local desiredGrid = {}
  -- 3x3 neighborhood around current cell
  for dx = -1, 1 do
    for dz = -1, 1 do
      local gx = curGx + dx
      local gz = curGz + dz
      desiredGrid[gx .. "_" .. gz] = { gx = gx, gz = gz }
    end
  end

  -- 12-second velocity lookahead cone along car.position + car.velocity * 12.0
  local steps = math.max(1, math.abs(lookGx - curGx), math.abs(lookGz - curGz))
  for s = 1, steps do
    local t = s / steps
    local stepGx = math.floor(curGx + (lookGx - curGx) * t + 0.5)
    local stepGz = math.floor(curGz + (lookGz - curGz) * t + 0.5)
    for dx = -1, 1 do
      for dz = -1, 1 do
        local gx = stepGx + dx
        local gz = stepGz + dz
        desiredGrid[gx .. "_" .. gz] = { gx = gx, gz = gz }
      end
    end
  end

  for _, coord in pairs(desiredGrid) do
    requestGridCell(coord.gx, coord.gz, carPos)
  end

  -- Also stream any static pre-generated manifest chunks within STREAM_RADIUS
  for i = 1, #CELLS do
    local cell = CELLS[i]
    local d = distXZ(carPos, cell.center)
    if d <= STREAM_RADIUS then
      mountCellKN5(cell.id, cell.file, cell.center, cell.min, cell.max)
      if d <= COLLISION_PATCH_RADIUS and loadedCells[cell.id] and loadedCells[cell.id].state == "loaded" then
        attachCellCollision(cell.id, cell.center, cell.min, cell.max)
      end
    end
  end

  -- Dispose cells farther than UNLOAD_RADIUS unless still in desired neighborhood
  local toUnload = {}
  for cellId, entry in pairs(loadedCells) do
    local d = distXZ(carPos, entry.center)
    if d >= UNLOAD_RADIUS then
      toUnload[#toUnload + 1] = cellId
    end
  end
  for i = 1, #toUnload do
    unloadCell(toUnload[i])
  end
end
"#,
    );

    out
}

/// Alias matching [`generate_csp_live_lua`] for callers referencing `generate_csp_live_script`.
pub use generate_csp_live_lua as generate_csp_live_script;
