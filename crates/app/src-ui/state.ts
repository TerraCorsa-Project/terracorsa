// SPDX-License-Identifier: AGPL-3.0-or-later

import { t } from "./i18n";
import { isPointInBbox, PRESETS } from "./presets";
import { emptyHistory, recordEdit, redoEdit, undoEdit } from "./routePoints";
import type { EditHistory } from "./routePoints";
import type { AppState, MapUndoSnapshot } from "./types";

let history: EditHistory<MapUndoSnapshot> = emptyHistory();

function snapshotState(): MapUndoSnapshot {
  return {
    bbox: [...state.bbox] as [number, number, number, number],
    points: state.points.map((p) => [p[0], p[1]]),
    snappedRouteLatLon: state.snappedRouteLatLon.map((p) => [p[0], p[1]]),
    mapTool: state.mapTool,
  };
}

export function getUndoCount(): number {
  return history.past.length;
}

export function pushUndoSnapshot(): void {
  history = recordEdit(history, snapshotState());
}

/** The state the last edit replaced; what it leaves behind is the next thing to redo. */
export function takeUndoSnapshot(): MapUndoSnapshot | undefined {
  const step = undoEdit(history, snapshotState());
  if (!step) return undefined;
  history = step.history;
  return step.state;
}

export function takeRedoSnapshot(): MapUndoSnapshot | undefined {
  const step = redoEdit(history, snapshotState());
  if (!step) return undefined;
  history = step.history;
  return step.state;
}

export const state: AppState = {
  mode: "rally",
  routeStyle: "auto",
  profile: "medium",
  sim: "ac",
  layer: "osm",
  preset: "morcuera",
  bbox: [...PRESETS.morcuera.bbox],
  points: [...PRESETS.morcuera.points],
  snappedRouteLatLon: [],
  snappedRouteLengthM: 0,
  customSpawn: null,
  daemonUrl: "http://127.0.0.1:41077",
  liveDaemonActive: false,
  trayPaused3D: false,
  streamedCells: 0,
  gridSlots: 2,
  gridSlotsCustom: false,
  lastEstimate: null,
  lastPreview: null,
  lastBuildSummary: null,
  lastOutDir: null,
  mapStreetViewPinMode: false,
  mapTool: "route",
  activeView: "map",
  pendingFitBbox: false,
  winStyle: "flow",
  isMaximized: false,
};

export function el<T extends HTMLElement = HTMLElement>(id: string): T | null {
  return document.getElementById(id) as T | null;
}

export function prunePointsOutsideBbox(): void {
  const before = state.points.length;
  state.points = state.points.filter(([lat, lon]) => isPointInBbox(lat, lon, state.bbox));
  if (state.points.length !== before) {
    state.snappedRouteLatLon = [];
  }
}

export function setStatus(text: string): void {
  const statusBox = el<HTMLTextAreaElement>("status-box");
  if (!statusBox) return;
  // From the first line on, the box holds the user's log: a change of language must not reset it.
  statusBox.removeAttribute?.("data-i18n");
  statusBox.value = text;
  statusBox.textContent = text;
  statusBox.scrollTop = statusBox.scrollHeight;
}

export function appendLog(msg: string): void {
  const statusBox = el<HTMLTextAreaElement>("status-box");
  if (!statusBox) return;
  const ts = new Date().toLocaleTimeString();
  const cur = statusBox.value || statusBox.textContent || "";
  setStatus(cur ? `${cur}\n[${ts}] ${msg}` : `[${ts}] ${msg}`);
}

/** Appends a line that already carries its own `HH:MM:SS` (the pipeline activity journal). */
export function appendJournalLine(line: string): void {
  const statusBox = el<HTMLTextAreaElement>("status-box");
  if (!statusBox) return;
  const cur = statusBox.value || statusBox.textContent || "";
  setStatus(cur ? `${cur}\n${line}` : line);
}

export function wireLogControls(): void {
  const statusBox = el<HTMLTextAreaElement>("status-box");
  if (statusBox) {
    statusBox.addEventListener("keydown", (e) => {
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "a") {
        e.preventDefault();
        e.stopPropagation();
        statusBox.select();
      }
    });
  }

  const btnCopyLog = el<HTMLButtonElement>("btn-copy-log");
  if (btnCopyLog && statusBox) {
    btnCopyLog.addEventListener("click", async () => {
      const txt = statusBox.value || statusBox.textContent || "";
      try {
        if (navigator.clipboard && navigator.clipboard.writeText) {
          await navigator.clipboard.writeText(txt);
        } else {
          statusBox.focus();
          statusBox.select();
          document.execCommand("copy");
        }
        btnCopyLog.textContent = t("log.copy.done");
        setTimeout(() => {
          btnCopyLog.textContent = t("log.copy");
        }, 1200);
      } catch (_) {
        statusBox.focus();
        statusBox.select();
      }
    });
  }
}
