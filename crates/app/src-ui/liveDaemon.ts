// SPDX-License-Identifier: AGPL-3.0-or-later

import { apiFetch } from "./api";
import { cardSlug } from "./cardName";
import { currentLang, setPlainText, setText, t } from "./i18n";
import { appendLog, el, state } from "./state";
import type { LiveActivateResponse, LiveStatusPayload } from "./types";

let liveStatusTimer: ReturnType<typeof setInterval> | null = null;

export function syncLiveDaemonCard(statusPayload: LiveStatusPayload | null = null): void {
  const card = el("live-daemon-card");
  const statusEl = el("live-daemon-status");
  const metaEl = el("live-daemon-meta");
  const dotEl = el("live-daemon-dot");
  const restoreBtn = el("btn-live-restore");
  const toggleLive = el<HTMLInputElement>("toggle-live-csp");
  const liveChecked = Boolean(toggleLive?.checked);
  if (!card) return;

  if (statusPayload) {
    state.liveDaemonActive = Boolean(statusPayload.active);
    if (statusPayload.daemon_url) state.daemonUrl = statusPayload.daemon_url;
    state.streamedCells = statusPayload.streamed_cells || 0;
  }

  const show = Boolean(liveChecked || state.liveDaemonActive);
  card.classList.toggle("hidden", !show);

  if (dotEl) {
    dotEl.classList.toggle("green", state.liveDaemonActive);
    dotEl.classList.toggle("blue", !state.liveDaemonActive);
  }
  setText(statusEl, state.liveDaemonActive ? "live.status.active" : "live.status.ready");
  const meta = { cells: state.streamedCells, url: state.daemonUrl };
  if (statusPayload?.last_cell) {
    setText(metaEl, "live.meta.last", { ...meta, last: statusPayload.last_cell });
  } else {
    setText(metaEl, "live.meta", meta);
  }
  if (restoreBtn) {
    restoreBtn.classList.toggle("hidden", !state.trayPaused3D);
  }
}

export async function pollLiveDaemonStatus(): Promise<void> {
  try {
    const res = await apiFetch("/api/live/status");
    if (!res.ok) return;
    const data = (await res.json()) as LiveStatusPayload;
    syncLiveDaemonCard(data);
  } catch (_) {}
}

export function ensureLiveStatusPolling(): void {
  if (liveStatusTimer) return;
  liveStatusTimer = setInterval(() => {
    const liveChecked = Boolean(el<HTMLInputElement>("toggle-live-csp")?.checked);
    if (state.liveDaemonActive || liveChecked) {
      void pollLiveDaemonStatus();
    }
  }, 2500);
}

export async function activateLiveDaemonTray(): Promise<void> {
  const name = el<HTMLInputElement>("track-name")?.value.trim() || "";
  const slug = cardSlug(name, "terracorsa_track");
  const sim = el("sim-dropdown")?.dataset.value || state.sim || "ac";
  const online = Boolean(el<HTMLInputElement>("toggle-online")?.checked);
  const cardMetadata = Boolean(
    el<HTMLInputElement>("toggle-ficha-metadata")?.checked ?? true
  );
  const acDir = el<HTMLInputElement>("ac-tracks-dir")?.value.trim() || "";
  const trayBtn = el<HTMLButtonElement>("btn-live-tray");
  const liveToggle = el<HTMLInputElement>("toggle-live-csp");

  if (liveToggle) liveToggle.checked = true;
  if (trayBtn) trayBtn.disabled = true;
  appendLog(t("live.log.start", { slug }));

  try {
    state.trayPaused3D = true;
    const res = await apiFetch("/api/live/activate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        slug,
        mode: state.mode,
        profile: state.profile,
        sim,
        online,
        bbox: state.bbox,
        waypoints: state.points,
        grid_slots: state.gridSlots,
        ac_tracks_dir: acDir || null,
        minimize_to_tray: true,
        build_track: true,
        name,
        include_metadata: cardMetadata,
        lang: currentLang(),
      }),
    });
    const data = (await res.json()) as LiveActivateResponse;
    if (!res.ok || data.error) {
      state.trayPaused3D = false;
      appendLog(t("live.log.error", { message: data.error || res.statusText }));
      return;
    }
    if (data.summary?.output_dir) {
      state.lastOutDir = data.summary.output_dir;
      setPlainText(el("last-output-readout"), `Live Daemon: ${data.summary.output_dir}`);
      appendLog(
        t("live.log.active", {
          url: data.status?.daemon_url || state.daemonUrl,
          path: data.summary.output_dir,
        })
      );
    }
    syncLiveDaemonCard(
      data.status || { active: true, streamed_cells: 0, daemon_url: state.daemonUrl }
    );
    ensureLiveStatusPolling();
  } catch (e: any) {
    state.trayPaused3D = false;
    appendLog(t("live.log.failed", { message: e?.message || String(e) }));
  } finally {
    if (trayBtn) trayBtn.disabled = false;
  }
}

export function restoreFromTray(): void {
  state.trayPaused3D = false;
  syncLiveDaemonCard();
  apiFetch("/api/window/restore", { method: "POST" }).catch(() => {});
}

export function wireLiveDaemonControls(): void {
  el<HTMLInputElement>("toggle-live-csp")?.addEventListener("change", () => {
    syncLiveDaemonCard();
    if (el<HTMLInputElement>("toggle-live-csp")?.checked) {
      ensureLiveStatusPolling();
      void pollLiveDaemonStatus();
    }
  });
  el("btn-live-tray")?.addEventListener("click", () => {
    void activateLiveDaemonTray();
  });
  el("btn-live-restore")?.addEventListener("click", restoreFromTray);
  document.addEventListener("visibilitychange", () => {
    if (!document.hidden && state.trayPaused3D) {
      state.trayPaused3D = false;
      syncLiveDaemonCard();
    }
  });
}
