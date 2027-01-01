// SPDX-License-Identifier: AGPL-3.0-or-later

import leafletCss from "leaflet/dist/leaflet.css" with { type: "text" };

import {
  hideContextMenu,
  preventWebViewZoom,
  setDropdownValue,
  toggleWindowStyle,
  applyWindowStyle,
  wireContextMenuHandler,
  wireDropdown,
  wireWindowChrome,
} from "./dropdowns";
import { apiFetch } from "./api";
import { cardSlug, suggestionForField } from "./cardName";
import { syncLiveDaemonCard, wireLiveDaemonControls } from "./liveDaemon";
import {
  applyTranslations,
  currentLang,
  fromServer,
  onLangChange,
  setPlainText,
  setText,
  setTitle,
  t,
} from "./i18n";
import type { TextKey } from "./i18n";
import { wireExternalLinks } from "./externalLinks";
import {
  getQualitySettings,
  handleNoElevationData,
  handleNoOsmData,
  initRegions,
  openSettingsPanel,
  refreshCoverageNotice,
  refreshPhotoResolutionHint,
  showNoOsmDialog,
} from "./regions";
import { initTextures, showTextureWarning } from "./textures";
import { savedProfile } from "./settingsModal";
import {
  resetActivityCursor,
  showJournalEntries,
  wireLogClearButton,
  wireLogPathButton,
} from "./activity";
import { estimateBreakdown, formatMemory, memoryWarning, suggestedRegionName } from "./estimate";
import { hideOrthoNotice, initOrthoNotice, showOrthoNotice } from "./ortho";
import {
  addRoutePoint,
  applyRoutePoints,
  applyStageCandidate,
  autoTraceRouteFromBbox,
  cancelPendingRoutePoint,
  clearRoutePoints,
  clearStageCandidates,
  configureMapCallbacks,
  drawStageCandidates,
  getMap,
  initMap,
  insertRoutePointAt,
  isBboxDrawing,
  markCustomZone,
  moveRoutePoint,
  prunePointsForBox,
  recomputeBboxFromPoints,
  redrawMapVectors,
  redoLastMapAction,
  removeRoutePoint,
  removeRoutePointUnderPointer,
  routeInsertIndexAt,
  runTownSearch,
  setMapLayer,
  setMapTool,
  snapBboxToViewport,
  snapRouteAndRedraw,
  STAGE_COLORS,
  undoLastMapAction,
  wireSearchBar,
} from "./map2d";
import { centerBboxAt, coordsSlug, DEFAULT_GRID_BY_MODE, isValidZone, PRESETS, resolveZone } from "./presets";
import { routeNeedsSnap } from "./routePoints";
import { CODE_PREFIX, codeApplication, encodeRouteCode, parseRouteCode } from "./routeCode";
import {
  formatStageFicha,
  stageCandidateShareCode,
  stageLengthLabel,
  stageSearchRequestBody,
} from "./stageSearch";
import type {
  StageCandidate,
  StageCorners,
  StageRelief,
  StageSearchParams,
  StageSearchResponse,
  StageSurface,
  StageVillages,
} from "./stageSearch";
import {
  appendLog,
  el,
  pushUndoSnapshot,
  setStatus,
  state,
  wireLogControls,
} from "./state";
/// Leaflet viaja dentro de app.js; su hoja de estilo entra aquí para que el mapa 2D y la vista
/// previa funcionen sin red. Los mapas base siguen necesitando conexión, como es lógico.
function injectStylesheet(id: string, css: string): void {
  if (document.getElementById(id)) return;
  const style = document.createElement("style");
  style.id = id;
  style.textContent = css;
  document.head.appendChild(style);
}

injectStylesheet("leaflet-css", leafletCss);

import type {
  BuildSummary,
  ContextMenuItem,
  NoElevationDataError,
  NoOsmDataError,
  EstimateReport,
  LiveProgressState,
  MapLayerKind,
  ProfileEstimate,
  ResourceProfileId,
  RouteStyle,
  ServerInfoResponse,
  SettingsResponse,
  SimTarget,
  TimeOfDay,
  TrackMode,
} from "./types";
import {
  configureViewerCallbacks,
  ensureThreeScene,
  refresh3DTexts,
  refreshTerrainTexture,
  render3DPreview,
  setCameraMode,
  setCustomSpawnHere,
  switchTab,
  teleportStreetViewToLatLon,
} from "./viewer3d";

let estimateTimer: ReturnType<typeof setTimeout> | null = null;

/** Last memory warning written to the log, so moving a slider does not repeat it. */
let lastMemoryWarning: string | null = null;

function renderEstimate(report: EstimateReport | null): void {
  if (!report) return;
  const estArea = el("est-area");
  if (estArea) estArea.textContent = `${report.area_km2.toFixed(2)} km²`;
  setText(el("est-counts"), "pop.counts", {
    streets: report.estimated_streets,
    buildings: report.estimated_buildings,
  });
  const breakdown = el("est-breakdown");
  const suggestedRegion = suggestedRegionName(report);
  if (breakdown) {
    const hint =
      report.local.regions_covering.length === 0 ? ` · ${t("estimate.region.missing")}` : "";
    breakdown.textContent = `${estimateBreakdown(
      report,
      report.profiles.find((profile) => profile.cli_name === state.profile)
    )}${hint}`;
  }
  const download = el<HTMLButtonElement>("est-region-download");
  if (download) {
    if (report.local.regions_covering.length === 0) {
      download.hidden = false;
      download.textContent = suggestedRegion
        ? t("estimate.region.downloadNamed", { region: suggestedRegion })
        : t("estimate.region.download");
      download.title = t("estimate.region.missing");
      download.onclick = () => {
        const existing = el<HTMLButtonElement>("btn-coverage-download");
        if (existing && !existing.hidden) {
          existing.click();
        } else {
          appendLog(t("estimate.region.missing"));
          el("map-coverage")?.scrollIntoView({ block: "nearest" });
        }
      };
    } else {
      download.hidden = true;
      download.onclick = null;
    }
  }

  const byCli: Partial<Record<ResourceProfileId, ProfileEstimate>> = {};
  for (const p of report.profiles) {
    byCli[p.cli_name] = p;
  }
  const lowEl = el("est-low-meta");
  if (byCli.low && lowEl) {
    lowEl.textContent = `${formatMemory(byCli.low.estimated_peak_ram_mb)} RAM · ~${byCli.low.estimated_time_secs}s`;
  }
  const medEl = el("est-med-meta");
  if (byCli.medium && medEl) {
    medEl.textContent = `${formatMemory(byCli.medium.estimated_peak_ram_mb)} RAM · ~${byCli.medium.estimated_time_secs}s`;
  }
  const fastEl = el("est-fast-meta");
  if (byCli.fast && fastEl) {
    fastEl.textContent = `${formatMemory(byCli.fast.estimated_peak_ram_mb)} RAM · ~${byCli.fast.estimated_time_secs}s`;
  }

  const sel = byCli[state.profile];
  if (sel) {
    const estRam = el("est-ram");
    const estDisk = el("est-disk");
    const estTime = el("est-time");
    if (estRam) {
      const warning = memoryWarning(sel.estimated_peak_ram_mb, report.available_ram_mb);
      estRam.textContent = formatMemory(sel.estimated_peak_ram_mb);
      estRam.style.color = warning ? "var(--accent-warn, #e0a33c)" : "";
      estRam.title = warning ?? "";
      if (warning && warning !== lastMemoryWarning) appendLog(warning);
      lastMemoryWarning = warning;
    }
    if (estDisk) estDisk.textContent = `${sel.estimated_disk_mb} MB`;
    if (estTime) estTime.textContent = `${sel.estimated_time_secs} s`;
  }
}

async function runEstimateRequest(): Promise<void> {
  try {
    const res = await apiFetch("/api/estimate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        min_lat: state.bbox[0],
        min_lon: state.bbox[1],
        max_lat: state.bbox[2],
        max_lon: state.bbox[3],
        // La ruta ya trazada acota las losetas de foto que pedirá la generación.
        route: state.snappedRouteLatLon.length >= 2 ? state.snappedRouteLatLon : state.points,
        mode: state.mode === "freeroam" ? "free_roam" : "stage",
        ...getQualitySettings(),
      }),
    });
    const report = (await res.json()) as EstimateReport;
    state.lastEstimate = report;
    renderEstimate(report);
    refreshPhotoResolutionHint();
  } catch (e: any) {
    appendLog(t("estimate.failed", { message: e?.message || String(e) }));
  }
  refreshCoverageNotice();
}

let zoneSaveTimer: ReturnType<typeof setTimeout> | null = null;
let zonePersistenceReady = false;

function currentZoneName(): string {
  const typed = el<HTMLInputElement>("track-name")?.value.trim();
  if (typed) return typed;
  const preset = PRESETS[state.preset];
  if (preset) return preset.name;
  return coordsSlug(state.bbox[0], state.bbox[1]);
}

/** Last name the router suggested for the card; `null` when it had nothing to offer. */
let suggestedName: string | null = null;

/**
 * Offers the name the router detected. It fills the field only while it is still empty: the name
 * the user wrote is the one the card carries, so it is never replaced.
 */
function offerNameSuggestion(name: string | null): void {
  const clean = (name ?? "").trim();
  suggestedName = clean || null;
  const row = el("name-suggestion");
  const label = el("name-suggestion-text");
  if (!row || !label) return;
  row.hidden = suggestedName === null;
  if (suggestedName) setText(label, "card.name.suggestion", { name: suggestedName });
  else setPlainText(label, "");
  if (!suggestedName) return;

  const input = el<HTMLInputElement>("track-name");
  const filled = suggestionForField(input?.value ?? "", suggestedName, false);
  if (input && filled) {
    input.value = filled;
    scheduleZoneSave();
  }
}

/** Writes the suggestion in the field because the user asked for it with the button. */
function takeNameSuggestion(): void {
  const input = el<HTMLInputElement>("track-name");
  if (!input) return;
  const chosen = suggestionForField(input.value, suggestedName, true);
  if (!chosen) return;
  input.value = chosen;
  scheduleZoneSave();
}

/** Debounced save of the last zone in the user configuration (`settings.json`). */
function scheduleZoneSave(): void {
  if (!zonePersistenceReady) return;
  if (zoneSaveTimer) clearTimeout(zoneSaveTimer);
  zoneSaveTimer = setTimeout(() => {
    zoneSaveTimer = null;
    void persistLastZone();
  }, 1200);
}

async function persistLastZone(): Promise<void> {
  const body = {
    last_zone: {
      preset: state.preset,
      name: currentZoneName(),
      bbox: [...state.bbox],
      points: state.points.map(([lat, lon]) => [lat, lon]),
    },
  };
  try {
    await apiFetch("/api/settings", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
  } catch {
    // Losing the remembered zone is not worth interrupting the user.
  }
}

/** Reopens the last zone saved in the configuration, unless the URL asks for another box. */
async function restoreLastZone(): Promise<void> {
  const boxFromUrl = new URLSearchParams(window.location.search).get("bbox");
  try {
    const res = await apiFetch("/api/settings");
    if (!res.ok) return;
    const settings = (await res.json()) as SettingsResponse;
    setProfile(savedProfile(settings));
    // A box in the URL only replaces the zone: the profile is still the one the user chose.
    if (boxFromUrl) return;
    const zone = settings.last_zone;
    if (!zone || !isValidZone(zone.bbox, zone.points)) return;
    const preset = PRESETS[zone.preset];
    if (preset) setMode(preset.mode);
    cancelPendingRoutePoint();
    state.preset = preset ? zone.preset : "custom";
    state.bbox = [...zone.bbox] as [number, number, number, number];
    state.customSpawn = null;
    const trackName = el<HTMLInputElement>("track-name");
    if (trackName) trackName.value = zone.name || preset?.name || currentZoneName();
    if (preset) {
      setDropdownValue("preset-dropdown", zone.preset);
    } else {
      markCustomZone(zone.name || null);
    }
    // The waypoints come back as they were saved, so the route has to be put on the road again:
    // without this the map drew straight lines between them, across the hillside.
    applyRoutePoints(zone.points, { record: false, keepZone: true, fit: true });
  } catch {
    // A missing or unreadable settings file leaves the default preset in place.
  }
}

export function refreshEstimate(immediate = false): Promise<void> {
  scheduleZoneSave();
  if (estimateTimer) {
    clearTimeout(estimateTimer);
    estimateTimer = null;
  }
  if (immediate) {
    return runEstimateRequest();
  }
  estimateTimer = setTimeout(() => {
    estimateTimer = null;
    void runEstimateRequest();
  }, 300);
  return Promise.resolve();
}

async function fetchServerInfo(): Promise<void> {
  try {
    const res = await apiFetch("/api/info");
    const data = (await res.json()) as ServerInfoResponse;
    const coresBadge = el("cores-badge");
    if (coresBadge) coresBadge.textContent = String(data.logical_cores);
    const acDirInput = el<HTMLInputElement>("ac-tracks-dir");
    if (acDirInput && !acDirInput.value) {
      acDirInput.value = data.default_ac_tracks_dir;
    }
    if (data.daemon_url) {
      state.daemonUrl = data.daemon_url;
    }
    const advVersion = el("adv-info-version");
    if (advVersion) advVersion.textContent = data.version;
    const advCores = el("adv-info-cores");
    if (advCores) advCores.textContent = String(data.logical_cores);
    const advDaemon = el("adv-info-daemon");
    if (advDaemon) advDaemon.textContent = data.daemon_url || "—";
    const advConfig = el("adv-folder-config");
    if (advConfig && data.config_dir) advConfig.textContent = data.config_dir;
    const advCache = el("adv-folder-cache");
    if (advCache && data.cache_dir) advCache.textContent = data.cache_dir;
    const advAc = el("adv-folder-ac");
    if (advAc) advAc.textContent = data.default_ac_tracks_dir || "—";
    setText(el("server-status"), "toast.engine.ready");
    syncLiveDaemonCard();
  } catch (_) {
    setText(el("server-status"), "toast.engine.error");
  }
}

export interface RunPipelineOptions {
  /** Forces network access on (`true`) or off (`false`) for this run. */
  online?: boolean;
  /** Retry after the user already answered the "download this region?" question. */
  skipPolicy?: boolean;
  /** The user accepted a flat track after the "no elevation data" dialog. */
  allowFlat?: boolean;
}

let lastPipelineRun: { action: "preview" | "build" | "install"; opts: RunPipelineOptions } | null =
  null;

export async function runPipeline(
  action: "preview" | "build" | "install",
  opts: RunPipelineOptions = {}
): Promise<void> {
  lastPipelineRun = { action, opts };
  resetActivityCursor();
  hideOrthoNotice();
  const trackName = el<HTMLInputElement>("track-name")?.value.trim() || "";
  const slug = cardSlug(trackName, "terracorsa_track");
  const sim = el("sim-dropdown")?.dataset.value || state.sim || "ac";
  const liveCsp = Boolean(el<HTMLInputElement>("toggle-live-csp")?.checked);
  const online = opts.online ?? Boolean(el<HTMLInputElement>("toggle-online")?.checked);
  const cardMetadata = Boolean(
    el<HTMLInputElement>("toggle-ficha-metadata")?.checked ?? true
  );
  const acDir = el<HTMLInputElement>("ac-tracks-dir")?.value.trim() || "";

  const actionLabel = t(
    action === "preview"
      ? "run.action.preview"
      : action === "install"
        ? "run.action.install"
        : "run.action.build"
  );
  appendLog(
    t("run.log.start", {
      action: actionLabel,
      slug,
      mode: state.mode,
      profile: state.profile,
      online: String(online),
    })
  );
  const panelStatus = el("panel-status-text");
  setPlainText(panelStatus, t("run.running", { action: actionLabel }));

  const btnPreview = el<HTMLButtonElement>("btn-preview-only");
  const btnBuild = el<HTMLButtonElement>("btn-build-preview");
  const btnInstall = el<HTMLButtonElement>("btn-install-ac");
  if (btnPreview) btnPreview.disabled = true;
  if (btnBuild) btnBuild.disabled = true;
  if (btnInstall) btnInstall.disabled = true;

  let lastLoggedPhase = "";
  let progressInFlight = false;
  const progressTimer = setInterval(async () => {
    if (progressInFlight) return;
    progressInFlight = true;
    try {
      const pRes = await apiFetch("/api/progress");
      if (pRes.ok) {
        const prog = (await pRes.json()) as LiveProgressState;
        if (prog.running && prog.message) {
          const line = t("run.phase", {
            index: prog.phase_index,
            total: prog.total_phases,
            message: prog.message,
          });
          setPlainText(panelStatus, line);
          if (line !== lastLoggedPhase) {
            lastLoggedPhase = line;
            appendLog(line);
          }
          showJournalEntries(prog.log);
        }
      }
    } catch {
      // Ignore transient poll errors while pipeline runs
    } finally {
      progressInFlight = false;
    }
  }, 250);

  try {
    const endpoint =
      action === "preview"
        ? "/api/preview"
        : action === "install"
          ? "/api/install"
          : "/api/build";
    // De punta a punta: el servidor responde cuando ya ha generado, así que lo que tarda en
    // llegar la respuesta es generación + serialización + envío del manifiesto.
    const tRequest = performance.now();
    const res = await apiFetch(endpoint, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        slug,
        mode: state.mode,
        route_style: state.routeStyle,
        profile: state.profile,
        sim,
        live_csp: liveCsp,
        online,
        bbox: state.bbox,
        waypoints: state.points,
        grid_slots: state.gridSlots,
        ac_tracks_dir: acDir || null,
        custom_spawn: state.customSpawn,
        allow_flat_terrain: opts.allowFlat ?? false,
        ...getQualitySettings(),
        name: trackName,
        include_metadata: cardMetadata,
        lang: currentLang(),
      }),
    });
    const tHeaders = performance.now();
    const data = (await res.json()) as BuildSummary &
      Partial<NoOsmDataError> &
      Partial<NoElevationDataError> & { exam_line?: string };
    const tManifest = performance.now();
    appendLog(
      t("run.log.request", {
        server: ((tHeaders - tRequest) / 1000).toFixed(2),
        manifest: ((tManifest - tHeaders) / 1000).toFixed(2),
      })
    );
    if (data.error === "no_elevation_data") {
      showOrthoNotice(null);
      appendLog(t("run.log.noElevation", { message: data.message ?? "" }).trim());
      const retry = (next: RunPipelineOptions): void => {
        void runPipeline(action, next);
      };
      handleNoElevationData(data as NoElevationDataError, retry);
      return;
    }
    if (data.error === "no_osm_data") {
      showOrthoNotice(null);
      appendLog(t("osm.missing.log"));
      const retry = (next: RunPipelineOptions): void => {
        void runPipeline(action, next);
      };
      if (opts.skipPolicy) {
        showNoOsmDialog(
          data.region ?? null,
          data.message ?? "",
          retry,
          data.regions ?? (data.region ? [data.region] : [])
        );
      } else {
        handleNoOsmData(data as NoOsmDataError, retry, online);
      }
      return;
    }
    if (!res.ok || data.error) {
      showOrthoNotice(null);
      appendLog(t("run.log.error", { message: data.error || res.statusText }));
      return;
    }
    state.lastBuildSummary = data;
    if (typeof data.peak_ram_mb === "number" && Number.isFinite(data.peak_ram_mb)) {
      const estRam = el("est-ram");
      if (estRam) estRam.textContent = formatMemory(data.peak_ram_mb);
    }

    if (action !== "preview") {
      state.lastOutDir = data.output_dir;
      const lastOut = el("last-output-readout");
      setText(lastOut, "toast.exported", { path: data.output_dir });
      appendLog(
        t("run.log.exported", { path: data.output_dir, files: data.kn5_files.length })
      );
      if (data.exam_line) {
        const exam = fromServer(data.exam_line);
        appendLog(exam);
        setPlainText(lastOut, exam);
      }
    } else {
      appendLog(
        t("run.log.preview", {
          road: data.road_length_m.toFixed(0),
          buildings: data.building_count,
          layers: data.preview ? data.preview.meshes.length : 0,
        })
      );
    }
    if (data.timings) {
      const times = data.timings;
      appendLog(
        t("run.log.timings", {
          osm: times.osm_fetch_ms,
          osmTag: times.osm_cache_hit ? t("run.log.cached") : "",
          dem: times.elev_fetch_ms,
          demTag: times.elev_cache_hit ? t("run.log.cached") : "",
          road: times.road_solve_ms,
          mesh: times.mesh_gen_ms,
          kn5: action !== "preview" ? ` | .KN5 ${times.kn5_write_ms}ms` : "",
          total: times.total_ms,
        })
      );
    }
    showJournalEntries(data.log);
    for (const w of data.warnings || []) {
      appendLog(t("run.log.warning", { message: w }));
      if (w.startsWith("Texturas fotográficas")) {
        showTextureWarning();
      }
    }
    showOrthoNotice(data.ortho, data.elevation);

    if (data.preview) {
      state.lastPreview = data.preview;
      void render3DPreview(data.preview);
      if (state.activeView !== "3d") {
        el("dot-3d-ready")?.classList.add("visible");
      }
      switchTab("3d");
    }
  } catch (e: any) {
    showOrthoNotice(null);
    appendLog(t("run.log.failed", { message: e?.message || String(e) }));
  } finally {
    clearInterval(progressTimer);
    if (btnPreview) btnPreview.disabled = false;
    if (btnBuild) btnBuild.disabled = false;
    if (btnInstall) btnInstall.disabled = false;
    setText(panelStatus, "run.ready");
  }
}

function setGridSlots(val: number | string, custom = true): void {
  const clamped = Math.max(1, Math.min(64, Math.round(Number(val) || 1)));
  state.gridSlots = clamped;
  state.gridSlotsCustom = custom;
  const inp = el<HTMLInputElement>("grid-cars-input");
  if (inp) inp.value = String(clamped);
  setText(el("grid-slots-hint"), "side.grid.hint.count", { n: clamped });
}

function setMode(mode: TrackMode): void {
  state.mode = mode;
  document.querySelectorAll<HTMLElement>("#mode-selector .seg-btn").forEach((b) => {
    const active = b.dataset.mode === mode;
    b.classList.toggle("active", active);
    let led = b.querySelector(".led-dot");
    if (active && !led) {
      led = document.createElement("span");
      led.className = "led-dot blue";
      b.appendChild(led);
    } else if (!active && led) {
      led.remove();
    }
  });
  document.querySelectorAll<HTMLElement>("#mode-dots .mode-dot").forEach((dot) => {
    dot.classList.toggle("active", dot.dataset.mode === mode);
  });
  if (!state.gridSlotsCustom) {
    setGridSlots(DEFAULT_GRID_BY_MODE[mode] || 12, false);
  }
  if (mode === "freeroam" && state.mapTool === "route") {
    setMapTool("center");
  } else if (mode !== "freeroam" && state.mapTool === "center") {
    setMapTool("route");
  }
}

const ROUTE_STYLE_HINTS: Record<RouteStyle, TextKey> = {
  auto: "side.style.auto.hint",
  full_road: "side.style.road.hint",
  urban_circuit: "side.style.urban.hint",
  mixed_gravel: "side.style.mixed.hint",
};

function setRouteStyle(style: RouteStyle): void {
  state.routeStyle = style;
  document.querySelectorAll<HTMLElement>("#route-style-selector .seg-btn").forEach((b) => {
    b.classList.toggle("active", b.dataset.style === style);
  });
  setText(el("route-style-hint"), ROUTE_STYLE_HINTS[style] || ROUTE_STYLE_HINTS.auto);
  if (style === "urban_circuit" && state.mode === "freeroam") {
    setMode("circuit");
  }
  if (state.mode !== "freeroam" && state.points.length >= 2) {
    void snapRouteAndRedraw();
  }
}

// --- Buscador de tramos ---------------------------------------------------

let stageLengthAny = true;
let stageCandidates: StageCandidate[] = [];
let activeStageId: number | null = null;
let stageSearchSeq = 0;
let stageSearchRan = false;

const STAGE_LABEL_KEYS: Record<string, Record<string, TextKey>> = {
  surface: {
    any: "stage.surface.any",
    asphalt: "stage.surface.asphalt",
    dirt: "stage.surface.dirt",
    mixed: "stage.surface.mixed",
  },
  corners: {
    any: "stage.corners.any",
    fast: "stage.corners.fast",
    medium: "stage.corners.medium",
    twisty: "stage.corners.twisty",
  },
  relief: {
    any: "stage.relief.any",
    flat: "stage.relief.flat",
    medium: "stage.relief.medium",
    mountain: "stage.relief.mountain",
  },
  villages: {
    any: "stage.villages.any",
    avoid: "stage.villages.avoid",
    allow: "stage.villages.allow",
  },
};

function stageFilterValue(groupId: string, attr: string): string {
  const active = document.querySelector<HTMLElement>(`#${groupId} .seg-btn.active`);
  return active?.dataset[attr] || "any";
}

function setStageSegmented(groupId: string, attr: string, value: string): void {
  document.querySelectorAll<HTMLElement>(`#${groupId} .seg-btn`).forEach((btn) => {
    btn.classList.toggle("active", btn.dataset[attr] === value);
  });
}

function stageLabel(kind: keyof typeof STAGE_LABEL_KEYS, value: string): string {
  return t(STAGE_LABEL_KEYS[kind][value] ?? STAGE_LABEL_KEYS[kind].any);
}

function setStageReadout(id: string, text: string): void {
  const node = el(id);
  if (!node) return;
  node.textContent = text;
  // El texto lo manda el estado de los botones, no el diccionario estático.
  node.removeAttribute("data-i18n");
}

function refreshStageReadouts(): void {
  setStageReadout(
    "stage-surface-readout",
    stageLabel("surface", stageFilterValue("stage-surface", "stageSurface"))
  );
  setStageReadout(
    "stage-corners-readout",
    stageLabel("corners", stageFilterValue("stage-corners", "stageCorners"))
  );
  setStageReadout(
    "stage-relief-readout",
    stageLabel("relief", stageFilterValue("stage-relief", "stageRelief"))
  );
  setStageReadout(
    "stage-villages-readout",
    stageLabel("villages", stageFilterValue("stage-villages", "stageVillages"))
  );
  setStageLengthAny(stageLengthAny);
}

function setStageLengthAny(any: boolean): void {
  stageLengthAny = any;
  const min = el<HTMLInputElement>("stage-km-min");
  const max = el<HTMLInputElement>("stage-km-max");
  if (min) min.disabled = any;
  if (max) max.disabled = any;
  el("btn-stage-length-any")?.classList.toggle("active", any);
  const readout = el("stage-length-readout");
  if (!readout) return;
  readout.textContent = any
    ? t("stage.length.any")
    : stageLengthLabel(Number(min?.value ?? 5), Number(max?.value ?? 15));
  readout.removeAttribute("data-i18n");
}

function readStageParams(): StageSearchParams {
  const surface = stageFilterValue("stage-surface", "stageSurface");
  const corners = stageFilterValue("stage-corners", "stageCorners");
  const relief = stageFilterValue("stage-relief", "stageRelief");
  const villages = stageFilterValue("stage-villages", "stageVillages");
  const min = Number(el<HTMLInputElement>("stage-km-min")?.value ?? 0);
  const max = Number(el<HTMLInputElement>("stage-km-max")?.value ?? 0);
  return {
    surface: surface === "any" ? null : (surface as StageSurface),
    kmMin: stageLengthAny ? null : Math.min(min, max),
    kmMax: stageLengthAny ? null : Math.max(min, max),
    corners: corners === "any" ? null : (corners as StageCorners),
    relief: relief === "any" ? null : (relief as StageRelief),
    villages: villages === "any" ? null : (villages as StageVillages),
  };
}

async function searchStages(overrideOnline?: boolean): Promise<void> {
  const mySeq = ++stageSearchSeq;
  const button = el<HTMLButtonElement>("btn-stage-search");
  if (button) button.disabled = true;
  if (button) button.textContent = t("stage.searching");
  appendLog(t("stage.searching"));
  const online = overrideOnline ?? Boolean(el<HTMLInputElement>("toggle-online")?.checked ?? true);
  try {
    const res = await apiFetch("/api/stage-search", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(
        stageSearchRequestBody(readStageParams(), state.bbox, online)
      ),
    });
    if (mySeq !== stageSearchSeq) return;
    if (!res.ok) {
      const payload = (await res.json().catch(() => null)) as
        | (Partial<NoOsmDataError> & { error?: string })
        | null;
      if (res.status === 409 && payload && (payload.region || payload.regions || payload.error === "no_osm_data")) {
        stageSearchRan = true;
        stageCandidates = [];
        clearStageCandidates();
        renderStageResults();
        appendLog(t("osm.missing.log"));
        handleNoOsmData(
          payload as NoOsmDataError,
          (opts) => {
            void searchStages(opts?.online ?? online);
          },
          online
        );
        return;
      }
      const message = payload?.error || `HTTP ${res.status}`;
      stageSearchRan = true;
      stageCandidates = [];
      clearStageCandidates();
      renderStageResults();
      appendLog(t("stage.log.error", { message }));
      return;
    }
    const data = (await res.json()) as StageSearchResponse;
    if (mySeq !== stageSearchSeq) return;
    stageSearchRan = true;
    stageCandidates = Array.isArray(data.candidates) ? data.candidates : [];
    activeStageId = null;
    for (const warning of data.warnings || []) {
      appendLog(t("log.stageWarning", { message: warning }));
    }
    drawStageCandidates(stageCandidates, (id) => useStage(id));
    renderStageResults();
    appendLog(
      stageCandidates.length === 0
        ? t("stage.log.none")
        : t("stage.log.found", {
            n: stageCandidates.length,
            ms: data.elapsed_ms,
          })
    );
  } catch {
    if (mySeq !== stageSearchSeq) return;
    stageSearchRan = true;
    stageCandidates = [];
    clearStageCandidates();
    renderStageResults();
    appendLog(t("stage.log.error", { message: t("log.noEngine") }));
  } finally {
    if (mySeq === stageSearchSeq && button) {
      button.disabled = false;
      button.textContent = t("stage.search");
    }
  }
}

function candidateShareCode(candidate: StageCandidate): string | null {
  return stageCandidateShareCode(
    candidate,
    state.bbox,
    el<HTMLInputElement>("track-name")?.value ?? "",
    state.profile,
    state.routeStyle
  );
}

async function copyStageCode(candidate: StageCandidate): Promise<void> {
  const code = candidateShareCode(candidate);
  if (!code) return;
  try {
    if (!navigator.clipboard?.writeText) throw new Error(t("log.clipboard"));
    await navigator.clipboard.writeText(code);
    appendLog(`${t("share.copy.done")} ${code}`);
  } catch (error) {
    appendLog(t("share.copy.failed", { message: (error as Error).message }));
    appendLog(code);
  }
}

function renderStageResults(): void {
  const container = el("stage-results");
  if (!container) return;
  container.textContent = "";
  if (stageCandidates.length === 0) {
    if (!stageSearchRan) return;
    const empty = document.createElement("small");
    empty.className = "stage-hint";
    empty.textContent = t("stage.empty");
    container.append(empty);
    return;
  }
  stageCandidates.forEach((candidate, index) => {
    const row = document.createElement("div");
    row.className = `stage-result${candidate.id === activeStageId ? " active" : ""}`;
    const head = document.createElement("div");
    head.className = "stage-result-head";
    const title = document.createElement("span");
    title.className = "stage-result-title";
    const swatch = document.createElement("span");
    swatch.className = "stage-swatch";
    swatch.style.background = STAGE_COLORS[index % STAGE_COLORS.length];
    const label = document.createElement("span");
    label.textContent = t("stage.result.title", { n: candidate.id });
    title.append(swatch, label);
    const actions = document.createElement("span");
    actions.className = "stage-result-actions";
    const copy = document.createElement("button");
    copy.type = "button";
    copy.className = "mini-ghost-btn";
    copy.textContent = t("share.copy");
    copy.title = t("share.copy.title");
    copy.addEventListener("click", () => {
      void copyStageCode(candidate);
    });
    const use = document.createElement("button");
    use.type = "button";
    use.className = "mini-ghost-btn";
    use.textContent = t("stage.result.use");
    use.addEventListener("click", () => useStage(candidate.id));
    actions.append(copy, use);
    head.append(title, actions);
    const ficha = document.createElement("small");
    ficha.className = "stage-result-ficha";
    ficha.textContent = formatStageFicha(candidate);
    row.append(head, ficha);
    container.append(row);
  });
}

function useStage(id: number): void {
  const candidate = stageCandidates.find((item) => item.id === id);
  if (!candidate) return;
  setMode("rally");
  if (state.mapTool !== "route") {
    setMapTool("route");
  }
  applyStageCandidate(candidate);
  activeStageId = id;
  renderStageResults();
  appendLog(
    t("stage.log.selected", {
      n: candidate.id,
      km: (candidate.length_m / 1000).toFixed(1),
      asphalt: Math.round(candidate.asphalt_pct),
    })
  );
  const code = candidateShareCode(candidate);
  if (code) {
    appendLog(t("stage.log.code", { code }));
  }
}

/** The code of the track on screen, copied so it can be sent to someone else. */
async function copyTrackCode(): Promise<void> {
  const encoded = encodeRouteCode({
    mode: state.mode,
    points: state.points,
    bbox: state.bbox,
    name: el<HTMLInputElement>("track-name")?.value ?? "",
    profile: state.profile,
    style: state.routeStyle,
  });
  if (encoded.error) {
    appendLog(t(encoded.error.key, encoded.error.params));
    return;
  }
  const code = encoded.code ?? "";
  try {
    if (!navigator.clipboard?.writeText) throw new Error(t("log.clipboard"));
    await navigator.clipboard.writeText(code);
    appendLog(`${t("share.copy.done")} ${code}`);
  } catch (error) {
    appendLog(t("share.copy.failed", { message: (error as Error).message }));
    appendLog(code);
  }
}

function showShareCodeDialog(): void {
  const dialog = el("share-code-dialog");
  const input = el<HTMLTextAreaElement>("share-code-input");
  const error = el("share-code-error");
  if (!dialog) return;
  if (input) input.value = "";
  if (error) {
    error.hidden = true;
    error.textContent = "—";
  }
  dialog.classList.remove("hidden");
  input?.focus();
}

function closeShareCodeDialog(): void {
  el("share-code-dialog")?.classList.add("hidden");
}

/**
 * Puts a pasted code on the map: the mode, the points or the box, the style and the name it
 * carries. The points are snapped to the road like a click, and anything the code leaves undone
 * (a circuit that does not close) is said in the log instead of fixed behind the user's back.
 */
function applySharedCode(text: string): boolean {
  const parsed = parseRouteCode(text);
  const error = el("share-code-error");
  if (parsed.error) {
    const message = t(parsed.error.key, parsed.error.params);
    if (error) {
      error.hidden = false;
      error.textContent = message;
    }
    appendLog(message);
    return false;
  }
  const route = parsed.route!;
  const applied = codeApplication(route);
  pushUndoSnapshot();
  cancelPendingRoutePoint();
  setMode(applied.mode);
  if (applied.style) setRouteStyle(applied.style);
  if (applied.profile) setProfile(applied.profile as ResourceProfileId);
  if (applied.name) {
    const nameInput = el<HTMLInputElement>("track-name");
    if (nameInput) nameInput.value = applied.name;
  }
  const box = applied.bbox;
  if (box) {
    state.bbox = [box[0], box[1], box[2], box[3]];
    markCustomZone(applied.name || coordsSlug(box[0], box[1]));
  }
  applyRoutePoints(applied.points, {
    record: false,
    bbox: box ? () => {
      state.bbox = [box[0], box[1], box[2], box[3]];
    } : recomputeBboxFromPoints, // without a box of its own, the map has to go where the points are
    fit: true,
  });
  for (const warning of route.warnings) {
    if (warning.kind === "circuit_not_closed") {
      appendLog(t("share.warning.circuitOpen", { gap: warning.gapM }));
    }
  }
  appendLog(
    applied.mode === "freeroam"
      ? t("share.applied.free", {
          bbox: applied.bbox ? applied.bbox.map((value) => value.toFixed(5)).join(",") : "—",
        })
      : t("share.applied", { mode: applied.mode, points: applied.points.length })
  );
  scheduleZoneSave();
  closeShareCodeDialog();
  return true;
}

/** A code pasted anywhere outside a text field is applied straight away. */
function handleCodePaste(event: ClipboardEvent): void {
  const target = event.target as HTMLElement | null;
  if (target?.closest("input, textarea, [contenteditable=true]")) return;
  const text = event.clipboardData?.getData("text") ?? "";
  if (!text.trim().toLowerCase().startsWith(CODE_PREFIX)) return;
  event.preventDefault();
  applySharedCode(text);
}

function setProfile(profile: ResourceProfileId): void {
  state.profile = profile;
  document.querySelectorAll<HTMLElement>("#profile-list .profile-option").forEach((o) => {
    o.classList.toggle("active", o.dataset.profile === profile);
  });
  renderEstimate(state.lastEstimate);
}

/** Remembers the profile so the next start opens with it. */
async function persistProfile(profile: ResourceProfileId): Promise<void> {
  try {
    await apiFetch("/api/settings", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ profile }),
    });
  } catch {
    // Losing the remembered profile is not worth interrupting the user.
  }
}

function applyPreset(presetKey: string): void {
  const preset = PRESETS[presetKey];
  if (!preset) return;
  pushUndoSnapshot();
  cancelPendingRoutePoint();
  state.preset = presetKey;
  setDropdownValue("preset-dropdown", presetKey);
  const tn = el<HTMLInputElement>("track-name");
  if (tn) tn.value = preset.name;
  setMode(preset.mode);
  state.customSpawn = null;
  if (state.activeView !== "map") {
    state.pendingFitBbox = true;
    switchTab("map");
  }
  // The preset's waypoints are a route like any other: they are drawn on the road, not as chords.
  applyRoutePoints(preset.points, {
    record: false,
    keepZone: true,
    fit: true,
    bbox: () => {
      state.bbox = [...preset.bbox];
    },
  });
  appendLog(t("log.preset", { name: preset.name }));
}

function wireAllEvents(): void {
  el("track-name")?.addEventListener("input", scheduleZoneSave);
  el("btn-use-name-suggestion")?.addEventListener("click", takeNameSuggestion);
  wireDropdown("preset-dropdown", (val) => applyPreset(val));
  wireDropdown("layer-dropdown", (val) => {
    setMapLayer(val as MapLayerKind);
    if (state.activeView !== "map") {
      switchTab("map");
    }
  });
  wireDropdown("sim-dropdown", (val) => {
    state.sim = val as SimTarget;
  });

  document.querySelectorAll<HTMLElement>("#mode-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      setMode((btn.dataset.mode || "rally") as TrackMode);
      redrawMapVectors();
    });
  });

  document.querySelectorAll<HTMLElement>("#route-style-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      setRouteStyle((btn.dataset.style || "auto") as RouteStyle);
    });
  });

  const stageGroups: [string, string][] = [
    ["stage-surface", "stageSurface"],
    ["stage-corners", "stageCorners"],
    ["stage-relief", "stageRelief"],
    ["stage-villages", "stageVillages"],
  ];
  for (const [groupId, attr] of stageGroups) {
    document.querySelectorAll<HTMLElement>(`#${groupId} .seg-btn`).forEach((btn) => {
      btn.addEventListener("click", () => {
        setStageSegmented(groupId, attr, btn.dataset[attr] || "any");
        refreshStageReadouts();
      });
    });
  }
  const syncStageLength = (edited: "min" | "max") => {
    const min = el<HTMLInputElement>("stage-km-min");
    const max = el<HTMLInputElement>("stage-km-max");
    if (!min || !max) return;
    // Los dos controles nunca se cruzan: el que no se está moviendo acompaña.
    if (Number(min.value) > Number(max.value)) {
      if (edited === "min") max.value = min.value;
      else min.value = max.value;
    }
    setStageLengthAny(false);
  };
  el("stage-km-min")?.addEventListener("input", () => syncStageLength("min"));
  el("stage-km-max")?.addEventListener("input", () => syncStageLength("max"));
  el("btn-stage-length-any")?.addEventListener("click", () => setStageLengthAny(true));
  el("btn-stage-search")?.addEventListener("click", () => {
    void searchStages();
  });
  refreshStageReadouts();
  setStageLengthAny(true);

  el("btn-auto-trace-route")?.addEventListener("click", () => {
    void autoTraceRouteFromBbox();
  });

  el("btn-copy-code")?.addEventListener("click", () => {
    void copyTrackCode();
  });
  el("btn-paste-code")?.addEventListener("click", showShareCodeDialog);
  el("btn-share-code-close")?.addEventListener("click", closeShareCodeDialog);
  el("btn-share-code-cancel")?.addEventListener("click", closeShareCodeDialog);
  el("btn-share-code-apply")?.addEventListener("click", () => {
    const input = el<HTMLTextAreaElement>("share-code-input");
    applySharedCode(input?.value ?? "");
  });
  el("share-code-input")?.addEventListener("keydown", (event) => {
    const key = (event as KeyboardEvent);
    if (key.key === "Escape") {
      event.preventDefault();
      closeShareCodeDialog();
    } else if (key.key === "Enter" && (key.ctrlKey || key.metaKey)) {
      event.preventDefault();
      const input = el<HTMLTextAreaElement>("share-code-input");
      applySharedCode(input?.value ?? "");
    }
  });
  document.addEventListener("paste", handleCodePaste);

  el("btn-popover-auto-route")?.addEventListener("click", () => {
    switchTab("map");
    void autoTraceRouteFromBbox();
  });

  document.querySelectorAll<HTMLElement>("#profile-list .profile-option").forEach((opt) => {
    opt.addEventListener("click", () => {
      const chosen = (opt.dataset.profile || "medium") as ResourceProfileId;
      setProfile(chosen);
      void persistProfile(chosen);
    });
  });

  document.querySelectorAll<HTMLElement>(".acc-group .acc-header").forEach((hdr) => {
    hdr.addEventListener("click", () => {
      hdr.closest(".acc-group")?.classList.toggle("collapsed");
    });
  });

  document.querySelectorAll<HTMLElement>("#stage-popover .popover-tab").forEach((tab) => {
    tab.addEventListener("click", () => {
      const target = tab.dataset.tab;
      document.querySelectorAll<HTMLElement>("#stage-popover .popover-tab").forEach((t) => {
        t.classList.toggle("active", t.dataset.tab === target);
      });
      el("popover-telemetry")?.classList.toggle("active", target === "telemetry");
      el("popover-controls")?.classList.toggle("active", target === "controls");
    });
  });

  el("btn-popover-collapse")?.addEventListener("click", () => {
    const pop = el("stage-popover");
    const btn = el("btn-popover-collapse");
    if (!pop) return;
    const collapsed = pop.classList.toggle("collapsed");
    setTitle(btn, collapsed ? "pop.expand" : "pop.collapse");
  });

  el("btn-toggle-aids")?.addEventListener("click", () => {
    const st = ensureThreeScene();
    if (!st) return;
    st.setAidsEnabled(!st.ctrl.showAids);
  });

  el("btn-toggle-roads-overlay")?.addEventListener("click", () => {
    const st = ensureThreeScene();
    if (!st) return;
    st.setRoadOverlayVisible(!st.ctrl.showRoadOverlay);
  });

  el("btn-drop-here")?.addEventListener("click", () => {
    ensureThreeScene()?.dropHereAtViewCenter();
  });

  el("btn-back-aerial")?.addEventListener("click", () => {
    ensureThreeScene()?.backToAerial();
  });

  el("btn-open-gsv")?.addEventListener("click", () => {
    const st = ensureThreeScene();
    if (!st) return;
    st.openRealGoogleStreetView();
  });

  el("btn-toast-close")?.addEventListener("click", () => {
    el("stage-toast")?.classList.add("hidden");
    el("btn-toast-restore")?.classList.add("visible");
  });
  el("btn-toast-restore")?.addEventListener("click", () => {
    el("stage-toast")?.classList.remove("hidden");
    el("btn-toast-restore")?.classList.remove("visible");
  });

  document.querySelectorAll<HTMLElement>("#tod-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const tod = (btn.dataset.tod || "day") as TimeOfDay;
      document.querySelectorAll<HTMLElement>("#tod-selector .seg-btn").forEach((b) => {
        b.classList.toggle("active", b.dataset.tod === tod);
      });
      const st = ensureThreeScene();
      if (st) st.applyTimeOfDay(tod);
    });
  });

  el("btn-popover-drop")?.addEventListener("click", () => {
    ensureThreeScene()?.dropHereAtViewCenter();
  });
  el("btn-popover-aerial")?.addEventListener("click", () => {
    ensureThreeScene()?.backToAerial();
  });
  el("btn-popover-back-map")?.addEventListener("click", () => {
    switchTab("map");
  });

  el("btn-set-spawn-here")?.addEventListener("click", () => {
    setCustomSpawnHere();
  });

  el<HTMLInputElement>("slider-move-speed")?.addEventListener("input", (ev) => {
    const raw = Number((ev.target as HTMLInputElement).value);
    const st = ensureThreeScene();
    if (st) {
      // Handled with clamping and persistence inside viewer3d; keep fallback readout in sync.
      const ro = el("move-speed-readout");
      if (ro) ro.textContent = `${st.ctrl.moveSpeedMult.toFixed(1)}x`;
    } else {
      const ro = el("move-speed-readout");
      if (ro && Number.isFinite(raw)) ro.textContent = `${raw.toFixed(1)}x`;
    }
  });

  el("btn-tool-center")?.addEventListener("click", () => {
    setMapTool("center");
    appendLog(t("tool.log.center"));
  });

  el("btn-tool-route")?.addEventListener("click", () => {
    setMapTool("route");
    appendLog(t("tool.log.route"));
  });

  el("btn-draw-bbox")?.addEventListener("click", () => {
    const fallback = state.mode === "freeroam" ? "center" : "route";
    setMapTool(state.mapTool === "draw-bbox" ? fallback : "draw-bbox");
    if (state.mapTool === "draw-bbox") {
      appendLog(t("tool.log.box"));
    }
  });

  el("btn-popover-draw-bbox")?.addEventListener("click", () => {
    switchTab("map");
    setMapTool("draw-bbox");
    appendLog(t("tool.log.box"));
  });

  el("btn-map-sv-pin")?.addEventListener("click", () => {
    const fallback = state.mode === "freeroam" ? "center" : "route";
    setMapTool(state.mapTool === "streetview" ? fallback : "streetview");
    if (state.mapTool === "streetview") {
      appendLog(t("tool.log.street"));
    }
  });

  el("btn-fit-bbox")?.addEventListener("click", snapBboxToViewport);
  el("btn-use-viewport")?.addEventListener("click", snapBboxToViewport);

  el("btn-undo-pt")?.addEventListener("click", () => {
    removeRoutePoint(state.points.length - 1);
  });

  el("btn-grid-dec")?.addEventListener("click", () => setGridSlots(state.gridSlots - 1, true));
  el("btn-grid-inc")?.addEventListener("click", () => setGridSlots(state.gridSlots + 1, true));
  el<HTMLInputElement>("grid-cars-input")?.addEventListener("change", (ev) => {
    setGridSlots((ev.target as HTMLInputElement).value, true);
  });
  el<HTMLInputElement>("grid-cars-input")?.addEventListener("input", (ev) => {
    const n = Number((ev.target as HTMLInputElement).value);
    if (Number.isFinite(n) && n >= 1 && n <= 64) {
      setGridSlots(n, true);
    }
  });

  el("btn-map-undo")?.addEventListener("click", () => {
    undoLastMapAction();
  });

  el("btn-map-redo")?.addEventListener("click", () => {
    redoLastMapAction();
  });

  el("btn-clear-pts")?.addEventListener("click", () => {
    clearRoutePoints();
  });

  el("btn-refresh-est")?.addEventListener("click", () => {
    void refreshEstimate(true);
  });
  el("btn-quick-preview")?.addEventListener("click", () => {
    void runPipeline("preview");
  });
  el("btn-view-map")?.addEventListener("click", () => switchTab("map"));
  el("btn-view-3d")?.addEventListener("click", () => switchTab("3d"));
  el("btn-preview-only")?.addEventListener("click", () => {
    void runPipeline("preview");
  });
  el("btn-build-preview")?.addEventListener("click", () => {
    void runPipeline("build");
  });
  el("btn-install-ac")?.addEventListener("click", () => {
    void runPipeline("install");
  });

  wireContextMenuHandler((e, target) => {
    const map = getMap();
    const insideMap =
      map &&
      state.activeView === "map" &&
      target?.closest("#map-pane") &&
      !target.closest(".map-tools-bar, .fd-popover-card, .fd-toast-pill, .leaflet-control-zoom");
    if (insideMap) {
      const ll = map.mouseEventToLatLng(e);
      const lat = Number(ll.lat.toFixed(6));
      const lon = Number(ll.lng.toFixed(6));
      const tail = [
        { sep: true },
        {
          label: t("map.menu.undo"),
          action: () => {
            undoLastMapAction();
          },
        },
        {
          label: t("map.menu.redo"),
          action: () => {
            redoLastMapAction();
          },
        },
        { sep: true },
        {
          label: t("tool.clear.title"),
          action: () => {
            clearRoutePoints();
          },
        },
      ];

      const pointAttr = target?.closest("[data-wp]")?.getAttribute("data-wp") ?? null;
      const pointIndex = pointAttr === null ? -1 : Number(pointAttr);
      if (pointIndex >= 0 && pointIndex < state.points.length) {
        const [pointLat, pointLon] = state.points[pointIndex];
        return {
          header: t("map.menu.point", {
            n: pointIndex + 1,
            lat: pointLat.toFixed(4),
            lon: pointLon.toFixed(4),
          }),
          items: [
            {
              label: t("map.menu.delete"),
              action: () => {
                removeRoutePoint(pointIndex);
              },
            },
            ...tail,
          ],
        };
      }

      if (target?.closest(".route-segment") && state.points.length >= 2) {
        const insertAt = routeInsertIndexAt(lat, lon);
        return {
          header: t("map.menu.segment", { from: insertAt, to: insertAt + 1 }),
          items: [
            {
              label: t("map.menu.insert"),
              action: () => {
                insertRoutePointAt(insertAt, lat, lon);
              },
            },
            ...tail,
          ],
        };
      }

      return {
        header: t("menu.map", { lat: lat.toFixed(4), lon: lon.toFixed(4) }),
        items: [
          {
            label: t("menu.start"),
            action: () => {
              if (state.points.length === 0) addRoutePoint(lat, lon);
              else moveRoutePoint(0, lat, lon);
            },
          },
          {
            label: t("menu.waypoint"),
            action: () => {
              if (state.points.length >= 2) insertRoutePointAt(state.points.length - 1, lat, lon);
              else addRoutePoint(lat, lon);
            },
          },
          {
            label: t("menu.finish"),
            action: () => {
              if (state.points.length <= 1) addRoutePoint(lat, lon);
              else moveRoutePoint(state.points.length - 1, lat, lon);
            },
          },
          { sep: true },
          {
            label: t("menu.center"),
            action: () => {
              pushUndoSnapshot();
              state.bbox = centerBboxAt(lat, lon, 2.5);
              prunePointsForBox();
              markCustomZone(coordsSlug(lat, lon));
              redrawMapVectors();
              void refreshEstimate(true);
            },
          },
          {
            label: t("menu.fitAll"),
            action: snapBboxToViewport,
          },
          {
            label: t("menu.dropStreet"),
            action: () => teleportStreetViewToLatLon(lat, lon),
          },
          ...tail,
        ],
      };
    }

    if (state.activeView !== "map") {
      const st = ensureThreeScene();
      const cam = st?.ctrl.camMode || "aerial";
      const camLabel = t(cam === "street" ? "menu.3d.street" : "menu.3d.aerial");
      // A right click inside the viewer acts on the point under the cursor, as in the 2D map.
      const overViewer = target?.closest("#preview-pane") != null;
      const items3d: ContextMenuItem[] = overViewer
        ? [
            {
              label: t("viewer.drop.here"),
              action: () => st?.dropHereAtClientPoint(e.clientX, e.clientY),
            },
            {
              label: t("menu.spawn"),
              action: () => st?.setSpawnAtClientPoint(e.clientX, e.clientY),
            },
            { sep: true },
          ]
        : [];
      if (cam === "street") {
        items3d.push(
          {
            label: t("menu.backAerial"),
            action: () => st?.backToAerial(),
          },
          {
            label: t("menu.turn"),
            action: () => st?.turnAround(),
          }
        );
      }
      return {
        header: t("menu.3d", { camera: camLabel }),
        items: [
          ...items3d,
          { sep: true },
          {
            label: t(st?.ctrl.showRoadOverlay ? "menu.roads.hide" : "menu.roads.show"),
            action: () => {
              if (st) st.setRoadOverlayVisible(!st.ctrl.showRoadOverlay);
            },
          },
          { sep: true },
          { label: t("menu.backMap"), action: () => switchTab("map") },
          {
            label: t("menu.export"),
            action: () => {
              void runPipeline("build");
            },
          },
          { sep: true },
          {
            label: t(state.winStyle === "flow" ? "menu.win.cupertino" : "menu.win.flow"),
            action: toggleWindowStyle,
          },
        ],
      };
    }

    return {
      header: "TerraCorsa",
      items: [
        { label: t("menu.open3d"), action: () => switchTab("3d") },
        {
          label: t("menu.export"),
          action: () => {
            void runPipeline("build");
          },
        },
        { label: t("menu.fitView"), action: snapBboxToViewport },
        { sep: true },
        {
          label: t(state.winStyle === "flow" ? "menu.win.cupertino" : "menu.win.flow"),
          action: toggleWindowStyle,
        },
      ],
    };
  });

  window.addEventListener("keydown", (e) => {
    const tag = document.activeElement?.tagName;
    const typing = tag === "INPUT" || tag === "TEXTAREA";
    const key = e.key.toLowerCase();
    if (
      e.key === "Delete" &&
      !typing &&
      !e.ctrlKey &&
      !e.metaKey &&
      !e.altKey &&
      state.activeView === "map" &&
      removeRoutePointUnderPointer()
    ) {
      e.preventDefault();
      return;
    }
    if ((e.ctrlKey || e.metaKey) && !e.altKey && !typing) {
      if (key === "z" && !e.shiftKey) {
        e.preventDefault();
        undoLastMapAction();
        return;
      }
      // Ctrl+Y and Ctrl+Shift+Z redo, the way every editor does.
      if (key === "y" || (key === "z" && e.shiftKey)) {
        e.preventDefault();
        redoLastMapAction();
        return;
      }
    }
    const map = getMap();
    if (e.key === "Shift" && map && state.activeView === "map") {
      if (tag !== "INPUT" && tag !== "TEXTAREA") {
        map.dragging.disable();
      }
    }
    if (e.key === "Escape") {
      // Esc closes the context menu and does nothing else: it never touches the route.
      hideContextMenu();
    }
  });

  window.addEventListener("keyup", (e) => {
    const map = getMap();
    if (e.key === "Shift" && map && state.mapTool !== "draw-bbox" && !isBboxDrawing()) {
      map.dragging.enable();
    }
  });
}

function bootstrap(): void {
  const params = new URLSearchParams(window.location.search);
  const bboxParam = params.get("bbox");
  if (bboxParam) {
    const coords = bboxParam.split(",").map((value) => Number(value));
    if (coords.length === 4 && coords.every((value) => Number.isFinite(value))) {
      state.bbox = [coords[0], coords[1], coords[2], coords[3]];
      // A box from the URL is not the preset's: the pill must stop naming Navacerrada and the
      // preset's waypoints must not ride along into the build request.
      const zone = resolveZone(state.bbox, state.preset, state.points);
      state.preset = zone.preset;
      state.points = zone.points;
      state.snappedRouteLatLon = [];
      const preset = PRESETS[state.preset];
      if (preset) {
        setDropdownValue("preset-dropdown", state.preset);
        const trackName = el<HTMLInputElement>("track-name");
        if (trackName) trackName.value = preset.name;
      } else {
        // A box from the URL is not the preset's, so the slug must leave the preset too.
        markCustomZone();
      }
    }
  }

  configureMapCallbacks({
    refreshEstimate,
    switchToMap: () => switchTab("map"),
    teleportStreetView: teleportStreetViewToLatLon,
    suggestName: offerNameSuggestion,
  });
  configureViewerCallbacks(() => runPipeline("preview"));
  // The parts drawn from data, not from the markup, are drawn again in the new language.
  onLangChange(() => {
    renderEstimate(state.lastEstimate);
    refreshStageReadouts();
    renderStageResults();
    redrawMapVectors();
    refreshCoverageNotice();
    syncLiveDaemonCard();
    refresh3DTexts();
  });

  wireLogControls();
  wireSearchBar();
  wireWindowChrome();
  applyTranslations();
  wireLiveDaemonControls();
  wireAllEvents();
  preventWebViewZoom(window, getMap);
  preventWebViewZoom(document, getMap);

  window.TerraCorsaApp = {
    getState: () => ({ ...state }),
    setMode: (mode) => {
      setMode(mode);
      redrawMapVectors();
    },
    setProfile,
    setPreset: applyPreset,
    setLayer: setMapLayer,
    setMapTool,
    setGridSlots,
    setStatus,
    snapBboxToViewport,
    applyWindowStyle,
    switchTab,
    setWorkspaceView: switchTab,
    setCameraMode,
    runPipeline,
    refreshEstimate,
    geocode: runTownSearch,
  };

  setGridSlots(DEFAULT_GRID_BY_MODE[state.mode] || 2, false);
  initMap();
  if (bboxParam) {
    redrawMapVectors(true);
    // A box from the URL may bring a preset's waypoints: they are drawn on the road like any other.
    if (routeNeedsSnap(state.mode, state.points)) void snapRouteAndRedraw();
  }
  void restoreLastZone().finally(() => {
    zonePersistenceReady = true;
  });
  void fetchServerInfo();
  void refreshEstimate(true);
  initRegions();
  initTextures();
  wireLogPathButton();
  wireLogClearButton();
  wireExternalLinks();
  initOrthoNotice({
    regenerate: () => {
      if (!lastPipelineRun) return;
      void runPipeline(lastPipelineRun.action, { ...lastPipelineRun.opts, skipPolicy: true });
    },
    replaceTexture: (url, textureName) => refreshTerrainTexture(url, textureName),
  });
  if (params.get("panel") === "ajustes") openSettingsPanel();
  syncLiveDaemonCard();
}

bootstrap();
