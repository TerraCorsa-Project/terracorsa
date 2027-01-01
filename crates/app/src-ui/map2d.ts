// SPDX-License-Identifier: AGPL-3.0-or-later

import * as L from "leaflet";

import { apiFetch } from "./api";
import type { CameraConeShape } from "./cameraCone";
import { parseCoordinateQuery } from "./coords";
import {
  closeAllDropdowns,
  contextMenuIsOpen,
  hideContextMenu,
  setCustomZone,
  setDropdownValue,
} from "./dropdowns";
import { setPlainText, setText, t } from "./i18n";
import type { TextKey } from "./i18n";
import { createRouteClickGate, mapClickIntent } from "./mapClicks";
import {
  centerBboxAt,
  coordsSlug,
  isPointInBbox,
  PRESETS,
  resolveZone,
  slugifyPlaceName,
} from "./presets";
import { handleNoOsmData } from "./regions";
import { localizedRoadLabel } from "./roadLabels";
import {
  addPoint,
  deletePoint,
  insertionIndexAt,
  insertPointAfter,
  movePoint,
  routeNeedsSnap,
} from "./routePoints";
import { classifySnapRouteFailure } from "./routeFailures";
import { formatUturnLog } from "./routeUturns";
import type { StageCandidate } from "./stageSearch";
import {
  appendLog,
  el,
  prunePointsOutsideBbox,
  pushUndoSnapshot,
  state,
  takeRedoSnapshot,
  takeUndoSnapshot,
} from "./state";
import type {
  GeocodeItem,
  LatLon,
  MapLayerKind,
  MapToolKind,
  MapUndoSnapshot,
  NoOsmDataError,
  SnapRouteResponse,
} from "./types";

let map: any = null;
let osmLayer: any = null;
let pnoaLayer: any = null;
let routeOverlay: any = null;
let routeHitLine: any = null;
let markersLayer: any = null;
let stageLayer: any = null;
let bboxHandlesLayer: any = null;
let bboxRect: any = null;
let svMarker: any = null;
/** Camera position + view wedge of the 3D view, created on the first update and then reused. */
let coneLayer: any = null;
let coneDot: any = null;
/** What the cone was last drawn as; a repeat pose needs no redraw. */
let coneKey: string | null = null;

let bboxDrawStart: any = null;
let bboxDrawRect: any = null;
let snapRequestSeq = 0;
/** When a waypoint drag ended: the click that follows belongs to the drag, not to the map. */
let pointDragEndedAt = 0;
/** Waypoint under the mouse and waypoint last clicked, for Supr. */
let hoveredPoint = -1;
let selectedPoint = -1;
const routeClickGate = createRouteClickGate(
  (lat, lon) => addRoutePoint(lat, lon),
  {
    setTimeout: (handler, ms) => window.setTimeout(handler, ms),
    clearTimeout: (id) => window.clearTimeout(id),
  }
);

export function cancelPendingRouteSnap(): void {
  snapRequestSeq += 1;
}

export interface RoutePointsOptions {
  /** The state before the edit goes onto the undo pile (default true). */
  record?: boolean;
  /** Keeps the zone pill as it is: the caller is setting that preset's own route. */
  keepZone?: boolean;
  /** Fixes the generation box for the new list, before the zone and the route are drawn. */
  bbox?: () => void;
  /** Fits the view to the box, as a restored or searched zone does. */
  fit?: boolean;
}

/**
 * The only door a change of the list of points may use. The undo pile, the generation box, the
 * zone pill, the redraw, the estimate and the snap request happen here, so restoring a saved
 * route, undoing, redoing, moving, deleting and inserting all end with the route on the road
 * instead of as straight lines between waypoints.
 */
export function applyRoutePoints(next: LatLon[], opts: RoutePointsOptions = {}): void {
  if (opts.record !== false) pushUndoSnapshot();
  cancelPendingRouteSnap();
  hoveredPoint = -1;
  selectedPoint = -1;
  state.points = next.map(([lat, lon]) => [lat, lon]);
  // After the list: most callers work the box out from `state.points`.
  if (opts.bbox) opts.bbox();
  state.snappedRouteLatLon = [];
  if (!opts.keepZone) {
    // A route edited by hand is no longer the preset's: the pill must say so before the zone is
    // resolved, or the preset would take the new waypoints away with it.
    state.preset = "custom";
    markCustomZone();
  }
  redrawMapVectors(Boolean(opts.fit));
  const willSnap = routeNeedsSnap(state.mode, state.points);
  // The snap refreshes the estimate once it has the route, so there is one request and not two.
  void callbacks.refreshEstimate(!willSnap);
  if (willSnap) {
    void snapRouteAndRedraw();
  }
}

/** Grows the generation box when a waypoint placed by hand fell outside it. */
function growBoxForPoint(lat: number, lon: number): void {
  if (!isPointInBbox(lat, lon, state.bbox)) recomputeBboxFromPoints();
}

/** Fixes waypoint `index` where the user dropped it. */
export function moveRoutePoint(index: number, lat: number, lon: number): void {
  if (index < 0 || index >= state.points.length) return;
  applyRoutePoints(movePoint(state.points, index, [lat, lon]), {
    bbox: () => growBoxForPoint(lat, lon),
  });
  appendLog(
    t("map.log.moved", { n: index + 1, lat: lat.toFixed(4), lon: lon.toFixed(4) })
  );
}

/** Adds a waypoint at the end of the route, the way a click on the map does. */
export function addRoutePoint(lat: number, lon: number): void {
  const first = state.points.length === 0;
  const outside = !isPointInBbox(lat, lon, state.bbox);
  applyRoutePoints(addPoint(state.points, [lat, lon]), {
    bbox: () => {
      if (!first) {
        recomputeBboxFromPoints();
      } else if (outside) {
        state.bbox = centerBboxAt(lat, lon, 2.5);
      }
    },
  });
  if (first && !outside) {
    appendLog(t("map.log.start", { lat: lat.toFixed(4), lon: lon.toFixed(4) }));
    return;
  }
  appendLog(
    t("map.log.point", {
      n: state.points.length,
      lat: lat.toFixed(4),
      lon: lon.toFixed(4),
    })
  );
}

/** Takes out one waypoint, leaving the rest in the same order. */
export function removeRoutePoint(index: number): void {
  if (index < 0 || index >= state.points.length) return;
  const total = state.points.length;
  applyRoutePoints(deletePoint(state.points, index));
  appendLog(t("map.log.deleted", { n: index + 1, total }));
}

/** Where a waypoint dropped on that spot goes: the gap of the route the click fell in. */
export function routeInsertIndexAt(lat: number, lon: number): number {
  return insertionIndexAt(state.points, [lat, lon], state.snappedRouteLatLon);
}

/**
 * Puts a new waypoint between waypoint `index` and the next one (1-based), which is the gap a
 * click on the route chose; it never appends at the end of the list.
 */
export function insertRoutePointAt(index: number, lat: number, lon: number): void {
  applyRoutePoints(insertPointAfter(state.points, index - 1, [lat, lon]), {
    bbox: () => growBoxForPoint(lat, lon),
  });
  appendLog(t("map.log.inserted", { before: index, after: index + 1 }));
}

/** Empties the route: the zone stays where it is. */
export function clearRoutePoints(): void {
  applyRoutePoints([]);
}

/** Drops the click that was waiting to become a waypoint: another action is taking over. */
export function cancelPendingRoutePoint(): void {
  routeClickGate.cancel();
}

/**
 * Takes out the waypoint under the mouse, or the one last clicked on the map (Supr). It is what
 * the keyboard gets besides the right-click menu, so it does nothing when there is no such point.
 */
export function removeRoutePointUnderPointer(): boolean {
  const index = hoveredPoint >= 0 ? hoveredPoint : selectedPoint;
  if (index < 0 || index >= state.points.length) return false;
  removeRoutePoint(index);
  return true;
}

/**
 * Applies the waypoints a new generation box left outside. When one goes, the route on the map is
 * not the one in the list any more and it has to be snapped again.
 */
export function prunePointsForBox(): void {
  const before = state.points.length;
  prunePointsOutsideBbox();
  if (state.points.length !== before && routeNeedsSnap(state.mode, state.points)) {
    void snapRouteAndRedraw();
  }
}

/** Warns that the A-B route could not follow roads, offering the missing region. */
async function reportSnapFailure(res: Response, retry: () => void): Promise<void> {
  const body = (await res.json().catch(() => null)) as
    | (Partial<NoOsmDataError> & { message?: string })
    | null;
  const failure = classifySnapRouteFailure(res.status, body);
  if (failure?.kind === "no_osm_data" && body) {
    appendLog(t("route.snap.missing"));
    const online = Boolean(el<HTMLInputElement>("toggle-online")?.checked ?? true);
    handleNoOsmData(body as NoOsmDataError, retry, online);
    return;
  }
  if (failure?.kind === "error") {
    appendLog(t("route.snap.failed", { message: failure.message }));
  }
}

export async function snapRouteAndRedraw(): Promise<void> {
  const mySeq = ++snapRequestSeq;
  if (state.mode === "freeroam" || state.points.length === 0) {
    state.snappedRouteLatLon = [];
    state.snappedRouteLengthM = 0;
    callbacks.suggestName(null);
    redrawMapVectors(false);
    return;
  }

  try {
    const res = await apiFetch("/api/snap-route", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        bbox: state.bbox,
        waypoints: state.points,
        online: Boolean(el<HTMLInputElement>("toggle-online")?.checked ?? true),
        route_style: state.routeStyle,
        auto_route: false,
        is_circuit: state.mode === "circuit",
      }),
    });
    if (!res.ok) {
      await reportSnapFailure(res, () => {
        void snapRouteAndRedraw();
      });
      return;
    }
    if (mySeq !== snapRequestSeq) return;
    const data = (await res.json()) as SnapRouteResponse;
    if (mySeq !== snapRequestSeq) return;

    if (
      Array.isArray(data.snapped_waypoints) &&
      data.snapped_waypoints.length === state.points.length
    ) {
      state.points = data.snapped_waypoints.map(([lat, lon]) => [
        Number(lat.toFixed(6)),
        Number(lon.toFixed(6)),
      ]);
    }
    state.snappedRouteLatLon = Array.isArray(data.route_latlon) ? data.route_latlon : [];
    state.snappedRouteLengthM = data.total_length_m || 0;
    callbacks.suggestName(data.suggested_name ?? null);
    for (const uturn of data.uturns || []) {
      appendLog(formatUturnLog(uturn));
    }
    // Un punto marcado sobre un camino se engancha a la carretera: se dice, no se hace en silencio.
    for (const hook of data.hooks || []) {
      appendLog(
        t(hook.refused === "track" ? "route.hook.track" : "route.hook.unpaved", {
          point: hook.waypoint_index + 1,
          distance: Math.round(hook.distance_m),
        })
      );
    }
    // A preset keeps the box it was chosen with: the router's box is only for a custom zone.
    if (
      state.preset === "custom" &&
      Array.isArray(data.suggested_bbox) &&
      data.suggested_bbox.length === 4
    ) {
      state.bbox = [
        Number(data.suggested_bbox[0].toFixed(5)),
        Number(data.suggested_bbox[1].toFixed(5)),
        Number(data.suggested_bbox[2].toFixed(5)),
        Number(data.suggested_bbox[3].toFixed(5)),
      ];
    }
    redrawMapVectors(false);
    void callbacks.refreshEstimate();

    const names = (data.road_names || [])
      .filter((n) => n && n.trim().length > 0)
      .map(localizedRoadLabel);
    if (state.points.length >= 2 && data.total_length_m > 0) {
      const roadLabel = names.length ? ` (${names.slice(0, 3).join(" → ")})` : "";
      appendLog(
        t("map.log.snapped", { road: roadLabel, metres: Math.round(data.total_length_m) })
      );
    } else if (names.length) {
      appendLog(t("map.log.snappedPoint", { road: names[0] }));
    }
  } catch {
    // Graceful fallback: keep user coordinates + straight polyline when offline/unreachable
  }
}

/** Colores de los candidatos, siempre el mismo para la misma búsqueda. */
export const STAGE_COLORS = ["#38bdf8", "#22c55e", "#f59e0b", "#e879f9", "#f43f5e"];

/** Pinta cada candidato con su color y su ficha, sin tocar la ruta A-B que hubiera. */
export function drawStageCandidates(
  candidates: StageCandidate[],
  onSelect?: (id: number) => void
): void {
  if (!stageLayer || !map) return;
  stageLayer.clearLayers();
  candidates.forEach((candidate, index) => {
    if (candidate.polyline.length < 2) return;
    const line = L.polyline(candidate.polyline, {
      color: STAGE_COLORS[index % STAGE_COLORS.length],
      weight: 4,
      opacity: 0.85,
    }).addTo(stageLayer);
    line.bindTooltip(
      t("stage.tooltip", {
        id: candidate.id,
        km: (candidate.length_m / 1000).toFixed(1),
        asphalt: Math.round(candidate.asphalt_pct),
      }),
      { sticky: true }
    );
    if (onSelect) {
      line.on("click", () => onSelect(candidate.id));
    }
  });
  stageLayer.bringToFront?.();
}

/** Quita los candidatos del mapa cuando la búsqueda ya no viene a cuento. */
export function clearStageCandidates(): void {
  stageLayer?.clearLayers();
}

/**
 * El tramo elegido pasa a ser la ruta Rally A-B: sus puntos editables y su trazado sobre la vía,
 * listos para la vista previa o la exportación.
 */
export function applyStageCandidate(candidate: StageCandidate): void {
  pushUndoSnapshot();
  cancelPendingRouteSnap();
  state.points = candidate.waypoints.map(([lat, lon]) => [lat, lon] as LatLon);
  state.snappedRouteLatLon = candidate.polyline.map(([lat, lon]) => [lat, lon] as LatLon);
  state.snappedRouteLengthM = candidate.length_m;
  state.preset = "custom";
  markCustomZone();
  redrawMapVectors(false);
  void callbacks.refreshEstimate(true);
}

export async function autoTraceRouteFromBbox(): Promise<void> {
  const mySeq = ++snapRequestSeq;
  pushUndoSnapshot();
  const isCircuit = state.mode === "circuit" || state.routeStyle === "urban_circuit";
  appendLog(t("map.log.autoroute", { style: state.routeStyle }));

  try {
    const res = await apiFetch("/api/snap-route", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        bbox: state.bbox,
        waypoints: [],
        online: Boolean(el<HTMLInputElement>("toggle-online")?.checked ?? true),
        route_style: state.routeStyle,
        auto_route: true,
        is_circuit: isCircuit,
      }),
    });
    if (!res.ok) {
      await reportSnapFailure(res, () => {
        void autoTraceRouteFromBbox();
      });
      return;
    }
    if (mySeq !== snapRequestSeq) return;
    const data = (await res.json()) as SnapRouteResponse;
    if (mySeq !== snapRequestSeq) return;

    if (Array.isArray(data.snapped_waypoints) && data.snapped_waypoints.length >= 2) {
      state.points = data.snapped_waypoints.map(([lat, lon]) => [
        Number(lat.toFixed(6)),
        Number(lon.toFixed(6)),
      ]);
      state.snappedRouteLatLon = Array.isArray(data.route_latlon) ? data.route_latlon : [];
      state.snappedRouteLengthM = data.total_length_m || 0;
      callbacks.suggestName(data.suggested_name ?? null);
      redrawMapVectors(false);
      void callbacks.refreshEstimate(true);
      const names = (data.road_names || [])
        .filter((n) => n && n.trim().length > 0)
        .map(localizedRoadLabel);
      const roadLabel = names.length ? ` (${names.slice(0, 3).join(" → ")})` : "";
      appendLog(
        t("map.log.autoroute.done", {
          road: roadLabel,
          km: (state.snappedRouteLengthM / 1000).toFixed(2),
          points: state.points.length,
        })
      );
    } else {
      appendLog(t("map.log.autoroute.none"));
    }
  } catch {
    appendLog(t("map.log.autoroute.failed"));
  }
}

interface MapCallbacks {
  refreshEstimate: (immediate?: boolean) => Promise<void>;
  switchToMap: () => void;
  teleportStreetView: (lat: number, lon: number) => void;
  /** Name suggested by the router for the card, or `null` when the route has nothing to offer. */
  suggestName: (name: string | null) => void;
}

let callbacks: MapCallbacks = {
  refreshEstimate: () => Promise.resolve(),
  switchToMap: () => {},
  teleportStreetView: () => {},
  suggestName: () => {},
};

export function configureMapCallbacks(cb: MapCallbacks): void {
  callbacks = cb;
}

export function getMap(): any {
  return map;
}

export function isBboxDrawing(): boolean {
  return Boolean(bboxDrawStart);
}

export function markCustomZone(suggestedSlug: string | null = null): void {
  const zone = resolveZone(state.bbox, state.preset, state.points);
  if (zone.droppedPresetPoints) {
    state.points = zone.points;
    state.snappedRouteLatLon = [];
    appendLog(t("map.log.presetLeft"));
  }
  state.preset = "custom";
  setCustomZone();
  const tn = el<HTMLInputElement>("track-name");
  if (!tn) return;
  const cur = tn.value.trim();
  const isPresetSlug =
    !cur ||
    Object.values(PRESETS).some((p) => p.name === cur) ||
    /^(zona|area)_m?\d/.test(cur);
  if (isPresetSlug) {
    const cLat = (state.bbox[0] + state.bbox[2]) * 0.5;
    const cLon = (state.bbox[1] + state.bbox[3]) * 0.5;
    tn.value = suggestedSlug || coordsSlug(cLat, cLon);
  }
}

const TOOL_HINTS: Record<MapToolKind, TextKey> = {
  center: "tool.hint.center",
  "draw-bbox": "tool.hint.box",
  route: "tool.hint.route",
  streetview: "tool.hint.street",
};

export function setMapTool(tool: MapToolKind): void {
  state.mapTool = tool;
  state.mapStreetViewPinMode = tool === "streetview";
  // A click that was waiting to become a waypoint belongs to the tool it was made with.
  routeClickGate.cancel();
  el("btn-tool-center")?.classList.toggle("active", tool === "center");
  el("btn-tool-route")?.classList.toggle("active", tool === "route");
  el("btn-draw-bbox")?.classList.toggle("active", tool === "draw-bbox");
  el("btn-map-sv-pin")?.classList.toggle("active", tool === "streetview");

  setText(el("map-tool-hint"), TOOL_HINTS[tool] || TOOL_HINTS.route);

  const pane = el("map-pane");
  if (pane) {
    pane.style.cursor = tool === "draw-bbox" || tool === "streetview" ? "crosshair" : "";
  }
  if (map) {
    if (tool === "draw-bbox") {
      map.dragging.disable();
    } else {
      map.dragging.enable();
    }
  }
}

/** Puts the map back on a remembered state and asks the router for the road again. */
function applySnapshot(snap: MapUndoSnapshot): void {
  cancelPendingRouteSnap();
  cancelPendingRoutePoint();
  state.bbox = [...snap.bbox];
  state.points = snap.points.map(([lat, lon]) => [lat, lon]);
  state.snappedRouteLatLon = (snap.snappedRouteLatLon || []).map(([lat, lon]) => [lat, lon]);
  setMapTool(snap.mapTool);
  // The remembered state is not a preset's: clearing the pill first keeps the zone from dropping
  // the waypoints it just got back.
  state.preset = "custom";
  markCustomZone();
  redrawMapVectors(false);
  const willSnap = routeNeedsSnap(state.mode, state.points);
  void callbacks.refreshEstimate(!willSnap);
  if (willSnap) {
    void snapRouteAndRedraw();
  }
}

export function undoLastMapAction(): boolean {
  const snap = takeUndoSnapshot();
  if (!snap) {
    appendLog(t("map.log.undo.none"));
    return false;
  }
  applySnapshot(snap);
  appendLog(t("map.log.undo"));
  return true;
}

export function redoLastMapAction(): boolean {
  const snap = takeRedoSnapshot();
  if (!snap) {
    appendLog(t("map.log.redo.none"));
    return false;
  }
  applySnapshot(snap);
  appendLog(t("map.log.redo"));
  return true;
}

export function setMapLayer(layer: MapLayerKind): void {
  state.layer = layer;
  setDropdownValue("layer-dropdown", layer);
  if (!map) return;
  if (layer === "pnoa") {
    if (map.hasLayer(osmLayer)) map.removeLayer(osmLayer);
    pnoaLayer.addTo(map);
  } else {
    if (map.hasLayer(pnoaLayer)) map.removeLayer(pnoaLayer);
    osmLayer.addTo(map);
  }
}

export function updateStreetViewPin(lat: number, lon: number): void {
  if (!map) return;
  if (svMarker) map.removeLayer(svMarker);
  svMarker = L.circleMarker([lat, lon], {
    radius: 7,
    color: "#38bdf8",
    fillColor: "#0ea5e9",
    fillOpacity: 1,
  })
    .bindTooltip(t("viewer.drop.here"))
    .addTo(map);
}

/**
 * Where the 3D camera stands and where it looks. The two layers are built once and then moved with
 * `setLatLngs` / `setLatLng`: rebuilding them per update would fight the map's own redraws.
 */
export function updateCameraCone(shape: CameraConeShape | null): void {
  if (!map || !shape) {
    clearCameraCone();
    return;
  }
  // The viewer asks ~12 times a second; while the camera has not moved, Leaflet does not need to
  // re-project a wedge that is already on screen.
  if (coneKey === shape.key && coneLayer) return;
  if (!coneLayer) {
    coneLayer = L.polygon(shape.polygon, {
      color: "#38bdf8",
      weight: 1.5,
      opacity: 0.85,
      fillColor: "#38bdf8",
      fillOpacity: 0.16,
      interactive: false,
      // Above the route and the waypoint handles: it is a pointer, not part of the track.
      pane: "markerPane",
    }).addTo(map);
    coneDot = L.circleMarker([shape.view.lat, shape.view.lon], {
      radius: 5,
      color: "#e0f2fe",
      weight: 2,
      fillColor: "#0ea5e9",
      fillOpacity: 1,
      interactive: false,
      pane: "markerPane",
    }).addTo(map);
  } else {
    coneLayer.setLatLngs(shape.polygon);
    coneDot.setLatLng([shape.view.lat, shape.view.lon]);
  }
  coneKey = shape.key;
}

export function clearCameraCone(): void {
  if (map) {
    if (coneLayer) map.removeLayer(coneLayer);
    if (coneDot) map.removeLayer(coneDot);
  }
  coneLayer = null;
  coneDot = null;
  coneKey = null;
}

export function updateBboxReadout(): void {
  const [a, b, c, d] = state.bbox;
  const bboxReadout = el("bbox-readout");
  if (bboxReadout) {
    bboxReadout.textContent = `BBox: ${a.toFixed(4)}, ${b.toFixed(4)} → ${c.toFixed(4)}, ${d.toFixed(4)}`;
  }
  const wpSummary = el("waypoint-summary");
  if (wpSummary) {
    const modeKey =
      state.mode === "rally"
        ? "map.mode.rally"
        : state.mode === "circuit"
          ? "map.mode.circuit"
          : "map.mode.freeroam";
    const kmPart =
      state.snappedRouteLengthM > 0
        ? t("map.wp.km", { km: (state.snappedRouteLengthM / 1000).toFixed(2) })
        : "";
    setPlainText(
      wpSummary,
      state.points.length
        ? t("map.wp.summary", {
            count: state.points.length,
            mode: t(modeKey),
            km: kmPart,
          })
        : t("map.wp.empty")
    );
  }
}

export function recomputeBboxFromPoints(): void {
  if (state.points.length === 0) return;
  let minLat = 90;
  let maxLat = -90;
  let minLon = 180;
  let maxLon = -180;
  for (const [lat, lon] of state.points) {
    if (lat < minLat) minLat = lat;
    if (lat > maxLat) maxLat = lat;
    if (lon < minLon) minLon = lon;
    if (lon > maxLon) maxLon = lon;
  }
  const midLat = (minLat + maxLat) * 0.5;
  const cosLat = Math.max(0.2, Math.cos((midLat * Math.PI) / 180));
  const padLat = 450 / 111111;
  const padLon = 450 / (111111 * cosLat);
  let s = minLat - padLat;
  let n = maxLat + padLat;
  let w = minLon - padLon;
  let e = maxLon + padLon;

  const minSpanLat = 1200 / 111111;
  const minSpanLon = 1200 / (111111 * cosLat);
  if (n - s < minSpanLat) {
    const c = (n + s) * 0.5;
    s = c - minSpanLat * 0.5;
    n = c + minSpanLat * 0.5;
  }
  if (e - w < minSpanLon) {
    const c = (e + w) * 0.5;
    w = c - minSpanLon * 0.5;
    e = c + minSpanLon * 0.5;
  }

  state.bbox = [
    Number(s.toFixed(5)),
    Number(w.toFixed(5)),
    Number(n.toFixed(5)),
    Number(e.toFixed(5)),
  ];
  updateBboxReadout();
}

export function syncMapLayers(): void {
  if (!map) return;
  const [minLat, minLon, maxLat, maxLon] = state.bbox;
  const bounds: [[number, number], [number, number]] = [
    [minLat, minLon],
    [maxLat, maxLon],
  ];
  if (!bboxRect || !map.hasLayer(bboxRect)) {
    redrawMapVectors(false);
    return;
  }
  bboxRect.setBounds(bounds);
  bboxRect.bringToFront?.();
  bboxRect.redraw?.();
  if (routeOverlay) {
    if (!map.hasLayer(routeOverlay)) {
      routeOverlay.addTo(map);
    }
    routeOverlay.redraw?.();
  }
}

/**
 * A round handle per waypoint. It carries its index in `data-wp` so the context menu knows which
 * point was right-clicked, and it is draggable to move the point.
 */
function waypointHandleIcon(index: number): any {
  return L.divIcon({
    className: "wp-handle",
    iconSize: [16, 16],
    iconAnchor: [8, 8],
    html: `<span class="wp-handle-dot" data-wp="${index}"></span>`,
  });
}

/** Paints the handle of the point picked with a click, without rebuilding the markers. */
function markSelectedHandle(): void {
  if (!markersLayer) return;
  markersLayer.eachLayer((layer: any) => {
    const dot = layer.getElement?.()?.querySelector?.(".wp-handle-dot");
    if (!dot) return;
    dot.classList.toggle("wp-selected", Number(dot.getAttribute("data-wp")) === selectedPoint);
  });
}

export function redrawMapVectors(fit = false): void {
  updateBboxReadout();
  if (!map) return;
  markersLayer.clearLayers();
  bboxHandlesLayer.clearLayers();
  if (routeOverlay) {
    map.removeLayer(routeOverlay);
    routeOverlay = null;
  }
  if (routeHitLine) {
    map.removeLayer(routeHitLine);
    routeHitLine = null;
  }
  if (bboxRect) {
    map.removeLayer(bboxRect);
    bboxRect = null;
  }

  const [minLat, minLon, maxLat, maxLon] = state.bbox;
  bboxRect = L.rectangle(
    [
      [minLat, minLon],
      [maxLat, maxLon],
    ],
    {
      color: "#5aa8ff",
      weight: 2,
      dashArray: "5,5",
      fillOpacity: 0.07,
    }
  ).addTo(map);

  const handleIcon = L.divIcon({
    className: "bbox-corner-handle",
    iconSize: [14, 14],
    iconAnchor: [7, 7],
  });
  const corners = [
    { key: "sw", pos: [minLat, minLon] },
    { key: "nw", pos: [maxLat, minLon] },
    { key: "ne", pos: [maxLat, maxLon] },
    { key: "se", pos: [minLat, maxLon] },
  ];
  const handleMarkers: Record<string, any> = {};

  for (const c of corners) {
    const mk = L.marker(c.pos, {
      draggable: true,
      icon: handleIcon,
      zIndexOffset: 900,
    }).addTo(bboxHandlesLayer);
    handleMarkers[c.key] = mk;
    mk.on("dragstart", () => {
      pushUndoSnapshot();
    });
    mk.on("drag", (ev: any) => {
      const ll = ev.target.getLatLng();
      let [s, w, n, e] = state.bbox;
      if (c.key.includes("s")) s = Math.min(ll.lat, n - 0.001);
      if (c.key.includes("n")) n = Math.max(ll.lat, s + 0.001);
      if (c.key.includes("w")) w = Math.min(ll.lng, e - 0.001);
      if (c.key.includes("e")) e = Math.max(ll.lng, w + 0.001);
      state.bbox = [
        Number(s.toFixed(5)),
        Number(w.toFixed(5)),
        Number(n.toFixed(5)),
        Number(e.toFixed(5)),
      ];
      bboxRect.setBounds([
        [s, w],
        [n, e],
      ]);
      handleMarkers.sw.setLatLng([s, w]);
      handleMarkers.nw.setLatLng([n, w]);
      handleMarkers.ne.setLatLng([n, e]);
      handleMarkers.se.setLatLng([s, e]);
      updateBboxReadout();
    });
    mk.on("dragend", () => {
      prunePointsForBox();
      markCustomZone();
      redrawMapVectors(false);
      void callbacks.refreshEstimate();
    });
  }

  state.points.forEach((pt, idx) => {
    const handle = L.marker(pt, {
      draggable: true,
      icon: waypointHandleIcon(idx),
      zIndexOffset: 700,
      // A click on a point picks it or starts a drag; it never drops another point on the map.
      bubblingMouseEvents: false,
    })
      .bindTooltip(`WP ${idx + 1}`)
      .addTo(markersLayer);
    handle.on("mouseover", () => {
      hoveredPoint = idx;
    });
    handle.on("mouseout", () => {
      if (hoveredPoint === idx) hoveredPoint = -1;
    });
    handle.on("click", () => {
      selectedPoint = idx;
      markSelectedHandle();
    });
    handle.on("dragstart", () => {
      selectedPoint = idx;
      handle.closeTooltip();
    });
    handle.on("drag", () => {
      pointDragEndedAt = performance.now();
    });
    handle.on("dragend", () => {
      const ll = handle.getLatLng();
      pointDragEndedAt = performance.now();
      moveRoutePoint(idx, Number(ll.lat.toFixed(6)), Number(ll.lng.toFixed(6)));
    });
  });
  markSelectedHandle();

  let drawnRoute: LatLon[] | null = null;
  if (state.mode !== "freeroam" && state.snappedRouteLatLon.length >= 2) {
    drawnRoute = state.snappedRouteLatLon;
    if (state.mode === "circuit") {
      routeOverlay = L.polygon(state.snappedRouteLatLon, {
        color: "#22c55e",
        weight: 4,
        fillOpacity: 0.04,
      }).addTo(map);
    } else {
      routeOverlay = L.polyline(state.snappedRouteLatLon, {
        color: "#f97316",
        weight: 4,
      }).addTo(map);
    }
  } else if (state.points.length >= 2) {
    drawnRoute = state.points;
    if (state.mode === "freeroam" || state.mode === "circuit") {
      routeOverlay = L.polygon(state.points, {
        color: state.mode === "circuit" ? "#22c55e" : "#38bdf8",
        weight: 3,
        fillOpacity: state.mode === "freeroam" ? 0.12 : 0.04,
      }).addTo(map);
    } else {
      routeOverlay = L.polyline(state.points, {
        color: "#f97316",
        weight: 4,
      }).addTo(map);
    }
  }
  if (drawnRoute) {
    // A wider see-through line over the route: a 4 px stroke is hard to hit with the right button.
    routeHitLine = L.polyline(drawnRoute, {
      color: "#000000",
      opacity: 0,
      weight: 18,
      className: "route-segment",
    }).addTo(map);
  }

  if (fit) {
    map.fitBounds(
      [
        [minLat, minLon],
        [maxLat, maxLon],
      ],
      { padding: [28, 28], animate: false }
    );
  }
}

export function snapBboxToViewport(): void {
  if (!map) return;
  pushUndoSnapshot();
  const b = map.getBounds();
  const c = b.getCenter();
  const halfLat = Math.min(0.025, Math.max(0.003, (b.getNorth() - b.getSouth()) * 0.42));
  const halfLon = Math.min(0.032, Math.max(0.004, (b.getEast() - b.getWest()) * 0.42));
  state.bbox = [
    Number((c.lat - halfLat).toFixed(5)),
    Number((c.lng - halfLon).toFixed(5)),
    Number((c.lat + halfLat).toFixed(5)),
    Number((c.lng + halfLon).toFixed(5)),
  ];
  prunePointsForBox();
  markCustomZone();
  redrawMapVectors();
  void callbacks.refreshEstimate(true);
  appendLog(t("map.log.viewport"));
}

export function selectSearchLocation(item: GeocodeItem): void {
  pushUndoSnapshot();
  cancelPendingRoutePoint();
  state.customSpawn = null;
  const shortName = slugifyPlaceName(item.display_name);
  state.preset = "custom";
  setCustomZone(item.display_name.split(",")[0].trim() || null);
  const trackName = el<HTMLInputElement>("track-name");
  if (shortName && trackName) trackName.value = shortName;

  callbacks.switchToMap();
  applyRoutePoints([], {
    record: false,
    keepZone: true,
    fit: true,
    bbox: () => {
      state.bbox = [...item.bbox];
    },
  });
  appendLog(t("map.log.place", { name: item.display_name }));
}

export async function runTownSearch(): Promise<void> {
  const searchInput = el<HTMLInputElement>("town-search-input");
  const searchResults = el<HTMLElement>("search-results");
  if (!searchInput || !searchResults) return;

  const q = searchInput.value.trim();
  if (!q) return;

  // Coordinates typed by hand set the zone directly, without asking the geocoder.
  const coords = parseCoordinateQuery(q);
  if (coords) {
    const [s, w, n, e] = coords.bbox;
    searchResults.innerHTML = "";
    searchResults.style.display = "none";
    selectSearchLocation({
      display_name:
        coords.kind === "box"
          ? t("search.coords.box", { s, w, n, e })
          : t("search.coords.point", {
              lat: ((s + n) / 2).toFixed(5),
              lon: ((w + e) / 2).toFixed(5),
            }),
      source: "manual",
      lat: (s + n) / 2,
      lon: (w + e) / 2,
      bbox: coords.bbox,
    });
    return;
  }

  searchResults.style.display = "block";
  searchResults.innerHTML = `<div class="search-item" style="color:var(--muted);">${t("map.search.running", { query: q })}</div>`;
  try {
    const res = await apiFetch(`/api/geocode?q=${encodeURIComponent(q)}`);
    const items = (await res.json()) as GeocodeItem[];
    if (!items.length) {
      searchResults.innerHTML = `<div class="search-item" style="color:var(--muted);">${t("map.search.none", { query: q })}</div>`;
      return;
    }
    selectSearchLocation(items[0]);
    if (items.length <= 1) {
      searchResults.innerHTML = "";
      searchResults.style.display = "none";
      return;
    }
    searchResults.innerHTML = "";
    for (const item of items) {
      const div = document.createElement("div");
      div.className = "search-item";
      div.textContent = `${item.display_name} (${item.source})`;
      div.addEventListener("click", () => {
        searchResults.style.display = "none";
        selectSearchLocation(item);
      });
      searchResults.appendChild(div);
    }
  } catch (e: any) {
    searchResults.innerHTML = `<div class="search-item" style="color:var(--danger);">${t("map.search.failed", { message: e?.message || String(e) })}</div>`;
  }
}

export function wireSearchBar(): void {
  const searchInput = el<HTMLInputElement>("town-search-input");
  const searchResults = el<HTMLElement>("search-results");

  el("btn-town-search")?.addEventListener("click", () => {
    void runTownSearch();
  });
  el("btn-clear-search")?.addEventListener("click", () => {
    if (searchInput) searchInput.value = "";
    if (searchResults) searchResults.style.display = "none";
    searchInput?.focus();
  });
  searchInput?.addEventListener("keydown", (e) => {
    if (e.key === "Enter") void runTownSearch();
  });

  document.addEventListener("click", (e) => {
    const target = e.target as Element | null;
    if (!target?.closest(".toolbar-search-wrap") && searchResults) {
      searchResults.style.display = "none";
    }
    if (!target?.closest(".fd-dropdown")) {
      closeAllDropdowns();
    }
    if (!target?.closest("#fd-context-menu")) {
      hideContextMenu();
    }
  });
}

export function initMap(): void {
  const pane = el("map-pane");
  if (!pane) return;
  if (typeof L === "undefined") {
    pane.innerHTML = `<div style="padding:24px; color:#8b949e;">
      <h3>${t("map.offline.title")}</h3>
      <p>${t("map.offline.text")}</p>
    </div>`;
    return;
  }

  map = L.map("map-pane", {
    zoomControl: false,
    preferCanvas: false,
    updateWhenZooming: false,
    updateWhenIdle: true,
    keepBuffer: 2,
  }).setView([40.783, -4.007], 14);

  L.control.zoom({ position: "bottomright" }).addTo(map);
  osmLayer = L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "&copy; OpenStreetMap contributors",
  }).addTo(map);

  pnoaLayer = L.tileLayer.wms("https://www.ign.es/wms-inspire/pnoa-ma", {
    layers: "OI.OrthoimageCoverage",
    format: "image/jpeg",
    transparent: false,
    attribution: "&copy; IGN España PNOA",
  });

  markersLayer = L.layerGroup().addTo(map);
  stageLayer = L.layerGroup().addTo(map);
  bboxHandlesLayer = L.layerGroup().addTo(map);

  const finishBboxDraw = (endLatLng: any) => {
    if (!bboxDrawStart) return;
    const start = bboxDrawStart;
    const end = endLatLng || start;
    bboxDrawStart = null;
    if (bboxDrawRect) {
      map.removeLayer(bboxDrawRect);
      bboxDrawRect = null;
    }
    const minLat = Math.min(start.lat, end.lat);
    const maxLat = Math.max(start.lat, end.lat);
    const minLon = Math.min(start.lng, end.lng);
    const maxLon = Math.max(start.lng, end.lng);
    const returnTool: MapToolKind = state.mode === "freeroam" ? "center" : "route";
    if (maxLat - minLat > 0.00025 && maxLon - minLon > 0.00025) {
      pushUndoSnapshot();
      state.bbox = [
        Number(minLat.toFixed(5)),
        Number(minLon.toFixed(5)),
        Number(maxLat.toFixed(5)),
        Number(maxLon.toFixed(5)),
      ];
      prunePointsForBox();
      markCustomZone();
      setMapTool(returnTool);
      redrawMapVectors();
      void callbacks.refreshEstimate(true);
      appendLog(t("map.log.boxDrawn"));
    } else {
      setMapTool(state.mapTool);
    }
  };

  map.on("mousedown", (e: any) => {
    if (e.originalEvent.button !== 0) {
      // The right button opens the menu: a click still waiting for its double click is not a point.
      routeClickGate.cancel();
      return;
    }
    if (state.mapTool === "draw-bbox" || e.originalEvent.shiftKey) {
      L.DomEvent.stopPropagation(e);
      bboxDrawStart = e.latlng;
      map.dragging.disable();
      if (bboxDrawRect) {
        map.removeLayer(bboxDrawRect);
        bboxDrawRect = null;
      }
      bboxDrawRect = L.rectangle([bboxDrawStart, bboxDrawStart], {
        color: "#5aa8ff",
        weight: 2,
        dashArray: "4,4",
        fillOpacity: 0.16,
      }).addTo(map);
    }
  });

  map.on("mousemove", (e: any) => {
    if (!bboxDrawStart || !bboxDrawRect) return;
    bboxDrawRect.setBounds(L.latLngBounds(bboxDrawStart, e.latlng));
  });

  map.on("mouseup", (e: any) => {
    if (bboxDrawStart) {
      finishBboxDraw(e.latlng);
    }
  });

  window.addEventListener("mouseup", (ev) => {
    if (!bboxDrawStart || !map) return;
    const ll = map.mouseEventToLatLng(ev);
    finishBboxDraw(ll);
  });

  map.on("click", (e: any) => {
    const lat = Number(e.latlng.lat.toFixed(6));
    const lon = Number(e.latlng.lng.toFixed(6));
    const intent = mapClickIntent({
      contextMenuOpen: contextMenuIsOpen(),
      pointDragJustEnded: performance.now() - pointDragEndedAt < 250,
      shiftKey: Boolean(e.originalEvent?.shiftKey),
      tool: state.mapTool,
      streetViewPin: state.mapStreetViewPinMode,
      button: Number(e.originalEvent?.button ?? 0),
    });

    if (intent === "close-menu") {
      hideContextMenu();
      return;
    }
    if (intent === "ignore") return;
    if (intent === "street-view") {
      callbacks.teleportStreetView(lat, lon);
      return;
    }
    if (intent === "center-box") {
      pushUndoSnapshot();
      state.bbox = centerBboxAt(lat, lon, 2.5);
      prunePointsForBox();
      markCustomZone(coordsSlug(lat, lon));
      redrawMapVectors(false);
      void callbacks.refreshEstimate(true);
      appendLog(t("map.log.centered", { lat: lat.toFixed(4), lon: lon.toFixed(4) }));
      return;
    }

    // A double click zooms; it must not leave the two points of its two clicks on the route.
    routeClickGate.single(lat, lon);
  });

  map.on("dblclick", (e: any) => {
    routeClickGate.double(Number(e.latlng.lat.toFixed(6)), Number(e.latlng.lng.toFixed(6)));
  });

  redrawMapVectors(true);
}
