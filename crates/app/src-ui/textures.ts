// SPDX-License-Identifier: AGPL-3.0-or-later

// CC0 photographic textures in the interface: the settings section (state, size, sources,
// download/remove and the first-run switch) and the discreet notice that links a build warning
// to that section.

import { apiFetch } from "./api";
import { formatBytes, fromServer, t } from "./i18n";
import { openSettingsPanel } from "./regions";
import { appendLog, el } from "./state";
import type { TexturesStatusResponse } from "./types";

const POLL_MS = 1500;
const NOTICE_DONE_MS = 6000;
const NOTICE_WARNING_MS = 12000;

let status: TexturesStatusResponse | null = null;
let pollTimer: ReturnType<typeof setInterval> | null = null;
let noticeTimer: ReturnType<typeof setTimeout> | null = null;
let previousRunning = false;
let dismissed = false;

function fetchJson<T>(url: string, init?: RequestInit): Promise<T> {
  return apiFetch(url, init).then(async (res) => {
    const data = (await res.json()) as T & { message?: string };
    if (!res.ok) throw new Error(data?.message || `HTTP ${res.status}`);
    return data;
  });
}

function postJson<T>(url: string, body: unknown = {}): Promise<T> {
  return fetchJson<T>(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
}

function stateLabel(next: TexturesStatusResponse): string {
  if (next.progress.running) {
    return t("textures.state.downloading", {
      done: next.progress.done,
      total: next.progress.total,
    });
  }
  if (next.error) return t("textures.state.error");
  if (next.missing > 0) return t("textures.state.missing", { missing: next.missing });
  return t("textures.state.downloaded", { ready: next.downloaded, total: next.total });
}

function renderSources(next: TexturesStatusResponse): void {
  const line = el("textures-sources");
  if (!line) return;
  const names = next.sources.map((source) => source.name).join(", ");
  const licenses = Array.from(new Set(next.sources.map((source) => source.license))).join(", ");
  line.textContent = t("textures.sources", { sources: names, license: licenses });
}

function renderAssets(next: TexturesStatusResponse): void {
  const list = el("textures-assets");
  if (!list) return;
  list.textContent = "";
  for (const asset of next.assets) {
    const row = document.createElement("div");
    row.className = `texture-asset${asset.cached ? " is-ready" : ""}`;
    const dot = document.createElement("span");
    dot.className = `led-dot ${asset.cached ? "green" : "warm"}`;
    const name = document.createElement("span");
    name.className = "texture-asset-name";
    name.textContent = fromServer(asset.label);
    const meta = document.createElement("span");
    meta.className = "texture-asset-meta";
    meta.textContent = asset.cached
      ? `${t("textures.asset.ready")} · ${asset.bytes_human}`
      : t("textures.asset.missing");
    row.append(dot, name, meta);
    list.appendChild(row);
  }
}

function render(): void {
  const next = status;
  if (!next) return;
  const summary = el("textures-summary");
  if (summary) summary.textContent = stateLabel(next);

  const size = el("textures-size");
  if (size) {
    if (next.progress.running) {
      size.textContent = t("textures.size.partial", {
        size: formatBytes(next.bytes),
        total: next.expected_human,
      });
    } else if (next.missing === 0) {
      size.textContent = t("textures.size", { size: formatBytes(next.bytes) });
    } else if (next.bytes > 0) {
      size.textContent = t("textures.size.cached", { size: formatBytes(next.bytes) });
    } else {
      size.textContent = t("textures.size.none", { size: next.expected_human });
    }
  }

  const queue = el("textures-queue");
  if (queue) {
    if (next.progress.running) {
      queue.hidden = false;
      const label = el("textures-queue-label");
      if (label) label.textContent = t("textures.state.downloading", {
        done: next.progress.done,
        total: next.progress.total,
      });
      const percent = el("textures-progress-percent");
      const fraction = next.progress.fraction;
      if (percent) percent.textContent = `${Math.round(fraction * 100)}%`;
      const fill = el("textures-progress-fill");
      if (fill) fill.style.width = `${Math.max(2, Math.round(fraction * 100))}%`;
      const note = el("textures-queue-note");
      if (note) {
        note.textContent = next.progress.current
          ? t("textures.queue", {
              current: next.progress.current,
              done: next.progress.done,
              total: next.progress.total,
            })
          : t("textures.queue.idle");
      }
    } else {
      queue.hidden = true;
    }
  }

  const error = el("textures-error");
  const errorText = el("textures-error-text");
  if (error) {
    error.hidden = !next.error;
    if (errorText && next.error) {
      errorText.textContent = t("textures.error", { message: next.error });
    }
  }

  const download = el<HTMLButtonElement>("btn-textures-download");
  if (download) {
    download.disabled = next.progress.running || next.missing === 0;
    download.textContent = t("textures.download");
  }
  const remove = el<HTMLButtonElement>("btn-textures-remove");
  if (remove) {
    remove.disabled = next.progress.running || next.bytes === 0;
    remove.textContent = t("textures.remove");
  }
  const retry = el<HTMLButtonElement>("btn-textures-retry");
  if (retry) retry.textContent = t("textures.retry");

  const toggle = el<HTMLInputElement>("toggle-textures-auto");
  if (toggle && document.activeElement !== toggle) {
    toggle.checked = next.auto_download;
  }
  const toggleLabel = el("textures-auto-label");
  if (toggleLabel) toggleLabel.textContent = t("textures.auto");

  renderSources(next);
  renderAssets(next);
  renderNotice(next);
}

function showNotice(text: string, withSettings: boolean, autoHideMs: number | null): void {
  const box = el("texture-notice");
  const copy = el("texture-notice-text");
  const open = el("btn-texture-notice-open");
  if (!box || !copy) return;
  if (dismissed) return;
  copy.textContent = text;
  if (open) {
    open.textContent = t("textures.notice.open");
    open.hidden = !withSettings;
  }
  box.classList.remove("hidden");
  if (noticeTimer) clearTimeout(noticeTimer);
  noticeTimer = autoHideMs === null ? null : setTimeout(hideNotice, autoHideMs);
}

function hideNotice(): void {
  el("texture-notice")?.classList.add("hidden");
  if (noticeTimer) {
    clearTimeout(noticeTimer);
    noticeTimer = null;
  }
}

function renderNotice(next: TexturesStatusResponse): void {
  if (next.progress.running) {
    if (next.progress.automatic) {
      showNotice(t("textures.notice.running"), false, null);
    }
  } else if (previousRunning) {
    if (next.progress.automatic && !next.error) {
      showNotice(t("textures.notice.done"), false, NOTICE_DONE_MS);
    } else if (next.error) {
      showNotice(t("textures.error", { message: next.error }), true, NOTICE_WARNING_MS);
    }
  }
  previousRunning = next.progress.running;
}

export async function loadTexturesStatus(): Promise<void> {
  try {
    status = await fetchJson<TexturesStatusResponse>("/api/textures/status");
  } catch (_) {
    return;
  }
  render();
  schedulePolling();
}

function schedulePolling(): void {
  const shouldPoll = Boolean(status?.progress.running);
  if (shouldPoll && !pollTimer) {
    pollTimer = setInterval(() => {
      void loadTexturesStatus();
    }, POLL_MS);
  } else if (!shouldPoll && pollTimer) {
    clearInterval(pollTimer);
    pollTimer = null;
  }
}

async function download(): Promise<void> {
  try {
    const result = await postJson<{ started: boolean; missing: number }>(
      "/api/textures/download"
    );
    appendLog(
      result.started
        ? t("textures.log.started")
        : t("textures.log.none")
    );
  } catch (error) {
    appendLog(t("textures.log.failed", { message: (error as Error).message }));
  }
  await loadTexturesStatus();
}

async function remove(): Promise<void> {
  try {
    const result = await postJson<{ freed_human: string }>("/api/textures/remove");
    appendLog(t("textures.log.removed", { size: result.freed_human }));
  } catch (error) {
    appendLog(t("textures.log.failed", { message: (error as Error).message }));
  }
  await loadTexturesStatus();
}

async function saveAuto(enabled: boolean): Promise<void> {
  try {
    await postJson("/api/settings", { download_textures_on_start: enabled });
  } catch (error) {
    appendLog(t("textures.log.failed", { message: (error as Error).message }));
  }
  await loadTexturesStatus();
}

/** Opens Settings with the photographic textures section in view. */
export function openTexturesSection(): void {
  openSettingsPanel("cache");
  requestAnimationFrame(() => {
    el("textures-section")?.scrollIntoView({ block: "start", behavior: "smooth" });
  });
}

/** Re-renders all localized strings in the textures block after a language switch. */
export function refreshTexturesTranslations(): void {
  const title = el("textures-title");
  if (title) title.textContent = t("textures.title");
  const hint = el("textures-hint");
  if (hint) hint.textContent = t("textures.hint");
  const blockTitle = el("textures-block-title");
  if (blockTitle) blockTitle.textContent = t("textures.block.download");
  const noticeClose = el("btn-texture-notice-close");
  if (noticeClose) noticeClose.title = t("textures.notice.close");
  render();
}

/** Surfaces the build warning about missing textures, with a way to go and get them. */
export function showTextureWarning(): void {
  dismissed = false;
  showNotice(t("textures.notice.missing"), true, NOTICE_WARNING_MS);
}

export function initTextures(): void {
  refreshTexturesTranslations();

  el("btn-textures-download")?.addEventListener("click", () => {
    void download();
  });
  el("btn-textures-remove")?.addEventListener("click", () => {
    void remove();
  });
  el("btn-textures-retry")?.addEventListener("click", () => {
    void download();
  });
  el<HTMLInputElement>("toggle-textures-auto")?.addEventListener("change", (event) => {
    void saveAuto((event.target as HTMLInputElement).checked);
  });
  el("btn-texture-notice-open")?.addEventListener("click", () => {
    hideNotice();
    openTexturesSection();
  });
  el("btn-texture-notice-close")?.addEventListener("click", () => {
    dismissed = true;
    hideNotice();
  });
  el("btn-settings")?.addEventListener("click", () => {
    void loadTexturesStatus();
  });

  void loadTexturesStatus();
}
