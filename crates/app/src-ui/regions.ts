// SPDX-License-Identifier: AGPL-3.0-or-later

// Offline regions in the interface: the settings panel (download the Geofabrik tree, update
// period, behaviour when a zone is not covered, cache usage), the discreet coverage notice on the
// map and the "download this region?" dialog raised by the structured `no_osm_data` error.

import { apiFetch } from "./api";
import { applyWindowStyle, setDropdownValue, wireDropdown } from "./dropdowns";
import {
  currentLang,
  fromServer,
  onLangChange,
  setPlainText,
  switchLang,
  t,
  type Lang,
} from "./i18n";
import { localizedRegionName } from "./regionNames";
import {
  activateSettingsSection,
  bindSurfaceCoreToggle,
  catastroBuildingsEnabled,
  focusFirstInSettings,
  formatHighResExtraEstimate,
  handleSettingsKeydown,
  normalizeHorizonOption,
  officialRoadsEnabled,
  parseCacheLimitMb,
  resolveSavedSection,
  surfaceCoreEnabled,
  syncSurfaceCoreToggle,
  trapFocusInSettings,
} from "./settingsModal";
import { appendLog, el, state } from "./state";
import { refreshTexturesTranslations } from "./textures";
import type {
  ActiveDownload,
  CacheUsageResponse,
  CoverageResponse,
  HorizonKm,
  NoElevationDataError,
  NoOsmDataError,
  PhotoResolution,
  RegionCatalogResponse,
  RegionEntry,
  RegionSuggestionInfo,
  RegionsStatusResponse,
  SettingsResponse,
  SettingsSectionId,
  TreeDensity,
  UpdatePeriod,
  WhenUncovered,
} from "./types";

const POLL_MS = 1500;
const DOWNLOAD_TIMEOUT_MS = 30 * 60 * 1000;

let settings: SettingsResponse = {
  update_period: "monthly",
  when_uncovered: "ask",
  download_textures_on_start: true,
  language: null,
  cache_dir: null,
  cache_limit_mb: null,
  cache_ortho: true,
  cache_elevation: true,
  photo_resolution: "normal",
  tree_density: "normal",
  horizon_km: 12,
  official_roads: false,
  fill_catastro_buildings: true,
  surface_core: true,
};
let catalog: RegionCatalogResponse | null = null;
let regionsStatus: RegionsStatusResponse | null = null;
let cacheUsage: CacheUsageResponse | null = null;
let panelOpen = false;
let confirmingCachePart: string | null = null;
let lastFocusBeforeSettings: HTMLElement | null = null;

/** Current generation quality, cache and data toggles sent with the estimate and build requests. */
export function getQualitySettings(): {
  photo_resolution: PhotoResolution;
  tree_density: TreeDensity;
  horizon_km: HorizonKm;
  cache_ortho: boolean;
  cache_elevation: boolean;
  official_roads: boolean;
  fill_catastro_buildings: boolean;
  surface_core: boolean;
} {
  return {
    photo_resolution: settings.photo_resolution ?? "normal",
    tree_density: settings.tree_density ?? "normal",
    horizon_km: normalizeHorizonOption(settings.horizon_km),
    cache_ortho: settings.cache_ortho ?? true,
    cache_elevation: settings.cache_elevation ?? true,
    official_roads: officialRoadsEnabled(settings),
    fill_catastro_buildings: catastroBuildingsEnabled(settings),
    surface_core: surfaceCoreEnabled(settings),
  };
}

const expanded = new Set<string>();
const sizeCache = new Map<string, number | null>();
const sizeInFlight = new Set<string>();
let sizeChain: Promise<void> = Promise.resolve();
let pollTimer: ReturnType<typeof setInterval> | null = null;
let coverageTimer: ReturnType<typeof setTimeout> | null = null;
let coverageSeq = 0;
let scrollToInstalled = true;

let dialogRegions: RegionSuggestionInfo[] = [];
let dialogRetry: ((opts: { online?: boolean; skipPolicy?: boolean }) => void) | null = null;

/** How a dialog asks for the build to be run again with different conditions. */
export type PipelineRetry = (opts: {
  online?: boolean;
  skipPolicy?: boolean;
  allowFlat?: boolean;
}) => void;

let elevationRetry: PipelineRetry | null = null;

function humanBytes(bytes: number | null | undefined): string {
  if (bytes === null || bytes === undefined) return "—";
  const mib = bytes / 1_048_576;
  const decimal = (value: number, unit: string): string =>
    `${currentLang() === "es" ? value.toFixed(1).replace(".", ",") : value.toFixed(1)} ${unit}`;
  if (mib >= 1024) return decimal(mib / 1024, "GB");
  if (mib >= 20) return `${Math.round(mib)} MB`;
  return decimal(mib, "MB");
}

/** `2026-09-03` → `03-09-2026`, the date format used in the app. */
function formatDate(iso: string | null | undefined): string {
  if (!iso) return "";
  const parts = iso.split("-");
  if (parts.length !== 3) return iso;
  return `${parts[2]}-${parts[1]}-${parts[0]}`;
}

/** Same date without the year when it is the current one (`14-11`), as the design shows it. */
function formatShortDate(iso: string | null | undefined): string {
  if (!iso) return "";
  const parts = iso.split("-");
  if (parts.length !== 3) return iso;
  const year = String(new Date().getFullYear());
  return parts[0] === year ? `${parts[2]}-${parts[1]}` : formatDate(iso);
}

function regionName(id: string): string {
  const fromStatus = regionsStatus?.regions.find((region) => region.id === id);
  if (fromStatus) return localizedRegionName(id, fromStatus.name, currentLang());
  const fromCatalog = catalog?.regions.find((region) => region.id === id);
  return localizedRegionName(id, fromCatalog?.name ?? id, currentLang());
}

async function fetchJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await apiFetch(url, init);
  const data = (await res.json()) as T & { message?: string };
  if (!res.ok) {
    throw new Error(data?.message ? fromServer(data.message) : `HTTP ${res.status}`);
  }
  return data;
}

function postJson<T>(url: string, body: unknown): Promise<T> {
  return fetchJson<T>(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
}

async function loadSettings(): Promise<void> {
  try {
    settings = await fetchJson<SettingsResponse>("/api/settings");
    if (settings.language === "es" || settings.language === "en") {
      switchLang(settings.language);
    }
  } catch (error) {
    appendLog(t("settings.log.loadFailed", { message: (error as Error).message }));
  }
  renderSettings();
}

async function saveSettings(
  patch: Partial<SettingsResponse>,
  opts: { refreshEstimate?: boolean } = {}
): Promise<boolean> {
  try {
    settings = await postJson<SettingsResponse>("/api/settings", patch);
    renderSettings();
    if (opts.refreshEstimate) {
      void window.TerraCorsaApp?.refreshEstimate(true);
    }
    return true;
  } catch (error) {
    appendLog(t("settings.log.saveFailed", { message: (error as Error).message }));
    return false;
  }
}

async function loadCatalog(): Promise<void> {
  try {
    const next = await fetchJson<RegionCatalogResponse>("/api/regions/catalog");
    const firstLoad = catalog === null;
    catalog = next;
    if (firstLoad) {
      expandInstalledPath();
    }
    renderTree();
  } catch (error) {
    const tree = el("regions-tree");
    if (tree) {
      tree.textContent = "";
      const empty = document.createElement("div");
      empty.className = "settings-empty";
      empty.textContent = t("regions.index.failed", { message: (error as Error).message });
      tree.appendChild(empty);
    }
  }
}

async function loadStatus(): Promise<void> {
  try {
    regionsStatus = await fetchJson<RegionsStatusResponse>("/api/regions/status");
  } catch (_) {
    return;
  }
  renderInstalled();
  renderQueue();
  updateSummary();
  schedulePolling();
}

async function loadCacheUsage(): Promise<void> {
  try {
    cacheUsage = await fetchJson<CacheUsageResponse>("/api/cache/usage");
  } catch (_) {
    return;
  }
  renderCache();
}

function expandInstalledPath(): void {
  if (!catalog) return;
  const byId = new Map(catalog.regions.map((region) => [region.id, region]));
  const installed = regionsStatus?.regions.map((region) => region.id) ?? [];
  for (const id of installed) {
    let current = byId.get(id);
    while (current?.parent) {
      expanded.add(current.parent);
      current = byId.get(current.parent);
    }
  }
  if (expanded.size === 0) {
    const firstRoot = catalog.regions.find((region) => !region.parent);
    if (firstRoot) expanded.add(firstRoot.id);
  }
}

function childrenOf(parent: string): RegionEntry[] {
  if (!catalog) return [];
  const ids = new Set(catalog.regions.map((region) => region.id));
  return catalog.regions
    .filter((region) => {
      const parentId = region.parent && ids.has(region.parent) ? region.parent : "";
      return parentId === parent;
    })
    .sort((a, b) => a.name.localeCompare(b.name, "es"));
}

function queueSizeFetches(regions: RegionEntry[]): void {
  for (const region of regions) {
    if (region.size_bytes !== null) continue;
    if (sizeCache.has(region.id) || sizeInFlight.has(region.id)) continue;
    sizeInFlight.add(region.id);
    sizeChain = sizeChain
      .then(async () => {
        try {
          const data = await postJson<{ size_bytes: number | null }>("/api/regions/size", {
            id: region.id,
          });
          sizeCache.set(region.id, data.size_bytes ?? null);
        } catch (_) {
          sizeCache.set(region.id, null);
        } finally {
          sizeInFlight.delete(region.id);
        }
        updateSizeLabels(region.id);
      })
      .catch(() => {});
  }
}

function updateSizeLabels(id: string): void {
  const bytes = sizeCache.get(id);
  document.querySelectorAll<HTMLElement>(`[data-size-for="${id}"]`).forEach((node) => {
    node.textContent = humanBytes(bytes);
  });
}

function statusBadge(status: string | null, updating = false): HTMLElement | null {
  if (!status) return null;
  const badge = document.createElement("span");
  badge.className = `region-status ${status}`;
  badge.textContent = t(
    status === "ready"
      ? "regions.status.ready"
      : status === "downloading"
        ? updating
          ? "regions.status.updating"
          : "regions.status.downloading"
        : "regions.status.error"
  );
  return badge;
}

function renderTree(): void {
  const tree = el("regions-tree");
  if (!tree || !catalog) return;
  tree.textContent = "";

  const note = el("regions-index-note");
  if (note) {
    note.textContent = catalog.available
      ? t("regions.index.count", { count: catalog.count })
      : t("regions.index.offline");
  }
  if (!catalog.available) {
    const empty = document.createElement("div");
    empty.className = "settings-empty";
    empty.textContent = catalog.error ? fromServer(catalog.error) : t("regions.index.none");
    tree.appendChild(empty);
    return;
  }

  const renderNode = (region: RegionEntry, depth: number): HTMLElement => {
    const node = document.createElement("div");
    node.className = "region-node";
    node.dataset.id = region.id;

    const row = document.createElement("div");
    row.className = "region-row";

    const children = childrenOf(region.id);
    const toggle = document.createElement("button");
    toggle.type = "button";
    toggle.className = "region-toggle";
    if (children.length === 0) {
      toggle.classList.add("empty");
      toggle.disabled = true;
    }
    const label = localizedRegionName(region.id, region.name, currentLang());
    toggle.setAttribute("aria-label", t("regions.expand", { name: label }));
    toggle.innerHTML =
      '<svg viewBox="0 0 24 24" width="11" height="11" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"><path d="M9 6l6 6-6 6" /></svg>';
    if (expanded.has(region.id)) toggle.classList.add("open");
    toggle.addEventListener("click", () => {
      if (expanded.has(region.id)) {
        expanded.delete(region.id);
      } else {
        expanded.add(region.id);
        queueSizeFetches(children);
      }
      renderTree();
    });
    row.appendChild(toggle);

    const name = document.createElement("span");
    name.className = children.length > 0 ? "region-name" : "region-name is-region";
    name.textContent = label;
    name.title = `${label} (${region.id})`;
    row.appendChild(name);

    const size = document.createElement("span");
    size.className = "region-size";
    size.dataset.sizeFor = region.id;
    size.textContent = humanBytes(region.size_bytes ?? sizeCache.get(region.id) ?? null);
    row.appendChild(size);

    const local = regionsStatus?.regions.find((item) => item.id === region.id);
    const busy =
      regionsStatus?.active?.id === region.id ||
      (regionsStatus?.queued ?? []).includes(region.id);
    const check = document.createElement("label");
    check.className = "region-check";
    const box = document.createElement("input");
    box.type = "checkbox";
    box.checked = Boolean(local) || busy;
    box.disabled = Boolean(local) || busy;
    box.title = local
      ? t("regions.check.done")
      : busy
        ? t("regions.check.busy")
        : t("regions.check.download", { name: label });
    box.setAttribute("aria-label", t("regions.check.download", { name: label }));
    box.addEventListener("change", () => {
      void enqueueRegion(region.id);
    });
    check.appendChild(box);
    row.appendChild(check);

    const badge = statusBadge(local?.status ?? (busy ? "downloading" : null));
    if (badge) row.appendChild(badge);

    node.appendChild(row);

    if (expanded.has(region.id) && children.length > 0) {
      const container = document.createElement("div");
      container.className = "region-node-children";
      for (const child of children) {
        container.appendChild(renderNode(child, depth + 1));
      }
      node.appendChild(container);
      queueSizeFetches(children);
    }
    return node;
  };

  const roots = childrenOf("");
  for (const root of roots) {
    tree.appendChild(renderNode(root, 0));
  }

  // Show the regions the user already has instead of the top of a 554-entry tree.
  if (scrollToInstalled) {
    scrollToInstalled = false;
    const installed = regionsStatus?.regions[0];
    if (installed) {
      const nodes = Array.from(tree.querySelectorAll<HTMLElement>(".region-node"));
      const parentId = catalog.regions.find((region) => region.id === installed.id)?.parent;
      const anchor = nodes.find((node) => node.dataset.id === (parentId ?? installed.id))
        ?? nodes.find((node) => node.dataset.id === installed.id);
      if (anchor) {
        tree.scrollTop = Math.max(0, anchor.offsetTop - 6);
      }
    }
  }
}

function renderInstalled(): void {
  const list = el("regions-installed-list");
  const empty = el("regions-empty");
  if (!list) return;
  list.textContent = "";
  const installed = regionsStatus?.regions ?? [];
  if (empty) empty.hidden = installed.length > 0;
  for (const region of installed) {
    const card = document.createElement("div");
    card.className = "region-card";

    const top = document.createElement("div");
    top.className = "region-card-top";
    const name = document.createElement("span");
    name.className = "region-name";
    const label = localizedRegionName(region.id, region.name, currentLang());
    name.textContent = label;
    top.appendChild(name);
    const updating =
      region.status === "downloading" && (region.cells > 0 || Boolean(region.data_date));
    const badge = statusBadge(region.status, updating);
    if (badge) top.appendChild(badge);

    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "region-danger-btn";
    remove.textContent = t("regions.remove");
    remove.title = t("regions.remove.title", { name: label });
    remove.addEventListener("click", () => {
      void removeRegion(region.id);
    });
    top.appendChild(remove);
    card.appendChild(top);

    const meta = document.createElement("div");
    meta.className = "region-card-meta";
    const pieces: string[] = [];
    if (region.data_date) {
      pieces.push(t("regions.card.date", { date: formatDate(region.data_date) }));
    }
    if (region.size_bytes) {
      pieces.push(t("regions.card.extract", { size: humanBytes(region.size_bytes) }));
    }
    if (region.cells > 0) {
      pieces.push(
        t("regions.card.cells", { count: region.cells, size: humanBytes(region.cells_bytes) })
      );
    }
    meta.textContent = pieces.join(" · ") || t("regions.card.none");
    card.appendChild(meta);

    if (region.needs_rechunk) {
      const stale = document.createElement("div");
      stale.className = "region-card-error";
      stale.textContent = t("regions.rechunk.hint");
      card.appendChild(stale);
      const actions = document.createElement("div");
      actions.className = "region-card-actions";
      const rechunk = document.createElement("button");
      rechunk.type = "button";
      rechunk.className = "region-mini-btn";
      rechunk.textContent = t("regions.rechunk.action");
      rechunk.title = t("regions.rechunk.title", { name: label });
      rechunk.addEventListener("click", () => {
        void rechunkRegion(region.id);
      });
      actions.appendChild(rechunk);
      card.appendChild(actions);
    }

    if (region.status === "error" || region.error) {
      const error = document.createElement("div");
      error.className = "region-card-error";
      error.textContent = region.error ? fromServer(region.error) : t("regions.card.failed");
      card.appendChild(error);
      const actions = document.createElement("div");
      actions.className = "region-card-actions";
      const retry = document.createElement("button");
      retry.type = "button";
      retry.className = "region-mini-btn";
      retry.textContent = t("common.retry");
      retry.addEventListener("click", () => {
        void enqueueRegion(region.id);
      });
      actions.appendChild(retry);
      card.appendChild(actions);
    }
    list.appendChild(card);
  }
}

function renderQueue(): void {
  const box = el("regions-queue");
  if (!box) return;
  const active: ActiveDownload | null = regionsStatus?.active ?? null;
  const queued = regionsStatus?.queued ?? [];
  if (!active && queued.length === 0) {
    box.hidden = true;
    return;
  }
  box.hidden = false;
  const label = el("regions-queue-label");
  const percent = el("regions-queue-percent");
  const fill = el("regions-progress-fill");
  const note = el("regions-queue-note");
  const fraction = active?.fraction ?? 0;
  if (label) {
    label.textContent = active
      ? t("regions.queue.downloading", { name: regionName(active.id) })
      : t("regions.queue.waiting", { name: regionName(queued[0]) });
  }
  if (percent) percent.textContent = `${Math.round(fraction * 100)}%`;
  if (fill) fill.style.width = `${Math.max(2, Math.round(fraction * 100))}%`;
  if (note) {
    const parts: string[] = [];
    if (active?.total) {
      parts.push(`${active.downloaded_human} / ${active.total_human ?? humanBytes(active.total)}`);
    } else if (active) {
      parts.push(active.downloaded_human);
    }
    if (queued.length > 0) {
      parts.push(t("regions.queue.list", { names: queued.map(regionName).join(", ") }));
    }
    note.textContent = parts.join(" · ") || t("textures.queue.idle");
  }
}

function updateSummary(): void {
  const summary = el("regions-summary");
  if (!summary) return;
  const installed = regionsStatus?.regions.length ?? 0;
  const ready = regionsStatus?.regions.filter((region) => region.status === "ready").length ?? 0;
  if (installed === 0) {
    summary.textContent = t("regions.summary.none");
    return;
  }
  const bytes = regionsStatus?.regions.reduce((sum, region) => sum + (region.size_bytes ?? 0), 0) ?? 0;
  summary.textContent = t("regions.summary", { ready, installed, size: humanBytes(bytes) });
}

function cachePartLabel(part: string, fallback: string): string {
  switch (part) {
    case "regions":
      return t("settings.cache.part.regions");
    case "elevation":
      return t("settings.cache.part.elevation");
    case "ortho":
      return t("settings.cache.part.ortho");
    case "overpass":
      return t("settings.cache.part.overpass");
    case "textures":
      return t("settings.cache.part.textures");
    default:
      return fallback;
  }
}

function renderCache(): void {
  const path = el("cache-path");
  if (path && cacheUsage) path.textContent = cacheUsage.cache_dir;
  const badge = el("cache-total-badge");
  if (badge && cacheUsage) badge.textContent = cacheUsage.total_human;
  const cacheInput = el<HTMLInputElement>("cache-dir-input");
  if (cacheInput && document.activeElement !== cacheInput) {
    cacheInput.value = settings.cache_dir ?? cacheUsage?.cache_dir ?? "";
  }
  const advCache = el("adv-folder-cache");
  if (advCache && cacheUsage) advCache.textContent = cacheUsage.cache_dir;

  const rows = el("cache-rows");
  if (!rows) return;
  rows.textContent = "";
  for (const part of cacheUsage?.parts ?? []) {
    const row = document.createElement("div");
    row.className = "cache-row";
    const name = document.createElement("span");
    name.className = "cache-part-name";
    const label = cachePartLabel(part.part, part.label);
    name.textContent = `${label} (${part.files})`;
    row.appendChild(name);
    const bytes = document.createElement("span");
    bytes.className = "cache-part-bytes";
    bytes.textContent = part.bytes_human;
    row.appendChild(bytes);

    if (confirmingCachePart === part.part) {
      const confirm = document.createElement("button");
      confirm.type = "button";
      confirm.className = "region-danger-btn";
      confirm.textContent = t("settings.cache.clearConfirm");
      confirm.addEventListener("click", () => {
        confirmingCachePart = null;
        void clearCachePart(part.part);
      });
      const cancel = document.createElement("button");
      cancel.type = "button";
      cancel.className = "region-mini-btn";
      cancel.textContent = t("settings.cache.clearCancel");
      cancel.addEventListener("click", () => {
        confirmingCachePart = null;
        renderCache();
      });
      row.append(confirm, cancel);
    } else {
      const clear = document.createElement("button");
      clear.type = "button";
      clear.className = "region-danger-btn";
      clear.textContent = t("settings.cache.clear");
      clear.title = `${t("settings.cache.clear")}: ${label}`;
      clear.disabled = part.files === 0 && part.bytes === 0;
      clear.addEventListener("click", () => {
        confirmingCachePart = part.part;
        renderCache();
      });
      row.appendChild(clear);
    }
    rows.appendChild(row);
  }
}

export function syncWindowControlsSettings(): void {
  document.querySelectorAll<HTMLElement>("#win-style-settings-selector .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.winStyle === state.winStyle);
  });
}

function cacheLimitLabel(limitMb: number | null | undefined): string {
  switch (limitMb) {
    case 2048:
      return t("settings.cache.limit.2gb");
    case 5120:
      return t("settings.cache.limit.5gb");
    case 10240:
      return t("settings.cache.limit.10gb");
    case 25600:
      return t("settings.cache.limit.25gb");
    default:
      return t("settings.cache.limit.none");
  }
}

function whenUncoveredLabel(value: WhenUncovered): string {
  switch (value) {
    case "auto_download":
      return t("settings.regions.whenUncovered.auto");
    case "try_online":
      return t("settings.regions.whenUncovered.online");
    default:
      return t("settings.regions.whenUncovered.ask");
  }
}

export function refreshPhotoResolutionHint(): void {
  const photoHint = el("photo-res-extra-note");
  if (photoHint) {
    photoHint.textContent = t("settings.quality.photo.hint", {
      extra: formatHighResExtraEstimate(state.lastEstimate?.area_km2 ?? 4, currentLang()),
    });
  }
}

function renderSettings(): void {
  const activeLang = currentLang();
  document.querySelectorAll<HTMLElement>("#lang-selector .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.lang === activeLang);
  });
  syncWindowControlsSettings();

  document.querySelectorAll<HTMLElement>("#update-period-selector .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.period === settings.update_period);
  });

  const photoRes = settings.photo_resolution ?? "normal";
  document.querySelectorAll<HTMLElement>("#photo-resolution-selector .seg-btn").forEach((btn) => {
    if (btn.dataset.resolution === "high") return;
    btn.classList.toggle("active", btn.dataset.resolution === photoRes);
  });
  refreshPhotoResolutionHint();

  const treeDensity = settings.tree_density ?? "normal";
  document.querySelectorAll<HTMLElement>("#tree-density-selector .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.density === treeDensity);
  });

  const horizon = String(normalizeHorizonOption(settings.horizon_km));
  document.querySelectorAll<HTMLElement>("#horizon-km-selector .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.horizon === horizon);
  });

  setDropdownValue("when-uncovered-dropdown", settings.when_uncovered);
  const label = el("when-uncovered-label");
  if (label) label.textContent = whenUncoveredLabel(settings.when_uncovered);

  const limitVal = settings.cache_limit_mb ? String(settings.cache_limit_mb) : "none";
  setDropdownValue("cache-limit-dropdown", limitVal);
  const limitLabel = el("cache-limit-label");
  if (limitLabel) limitLabel.textContent = cacheLimitLabel(settings.cache_limit_mb);

  const orthoToggle = el<HTMLInputElement>("toggle-cache-ortho");
  if (orthoToggle && document.activeElement !== orthoToggle) {
    orthoToggle.checked = settings.cache_ortho ?? true;
  }
  const elevToggle = el<HTMLInputElement>("toggle-cache-elevation");
  if (elevToggle && document.activeElement !== elevToggle) {
    elevToggle.checked = settings.cache_elevation ?? true;
  }
  const officialToggle = el<HTMLInputElement>("toggle-official-roads");
  if (officialToggle && document.activeElement !== officialToggle) {
    officialToggle.checked = officialRoadsEnabled(settings);
  }
  const catastroToggle = el<HTMLInputElement>("toggle-catastro-buildings");
  if (catastroToggle && document.activeElement !== catastroToggle) {
    catastroToggle.checked = catastroBuildingsEnabled(settings);
  }
  const surfaceCoreToggle = el<HTMLInputElement>("toggle-surface-core");
  syncSurfaceCoreToggle(
    surfaceCoreToggle,
    settings,
    Boolean(surfaceCoreToggle && document.activeElement === surfaceCoreToggle),
  );
}

function schedulePolling(): void {
  const busy = Boolean(regionsStatus?.active) || (regionsStatus?.queued.length ?? 0) > 0;
  const shouldPoll = panelOpen || busy;
  if (shouldPoll && !pollTimer) {
    pollTimer = setInterval(() => {
      void loadStatus();
      void refreshCoverageNotice();
    }, POLL_MS);
  } else if (!shouldPoll && pollTimer) {
    clearInterval(pollTimer);
    pollTimer = null;
  }
}

async function loadAdvancedPaths(): Promise<void> {
  try {
    const data = await fetchJson<{ path?: string }>("/api/log/location");
    const logEl = el("adv-log-path");
    if (logEl && data.path) logEl.textContent = data.path;
  } catch (_) {
    // Keep current text if IPC fails.
  }
}

async function openAppFolder(kind: "cache" | "logs" | "config" | "ac_tracks"): Promise<void> {
  try {
    await postJson("/api/open-folder", { kind });
  } catch (error) {
    appendLog((error as Error).message);
  }
}

async function refreshPanel(): Promise<void> {
  renderSettings();
  await Promise.all([loadStatus(), loadCacheUsage(), loadAdvancedPaths()]);
  if (!catalog) {
    await loadCatalog();
  } else {
    renderTree();
  }
  schedulePolling();
}

export function openSettingsPanel(section?: SettingsSectionId): void {
  if (!panelOpen) {
    lastFocusBeforeSettings = document.activeElement as HTMLElement | null;
  }
  panelOpen = true;
  scrollToInstalled = true;
  const chosen = section ?? resolveSavedSection();
  activateSettingsSection(chosen, document, Boolean(section));
  el("settings-panel")?.classList.remove("hidden");
  requestAnimationFrame(() => {
    focusFirstInSettings(document.querySelector<HTMLElement>("#settings-panel .settings-card"));
  });
  void refreshPanel();
}

export function closeSettingsPanel(): void {
  panelOpen = false;
  confirmingCachePart = null;
  el("settings-panel")?.classList.add("hidden");
  schedulePolling();
  const returnFocus = lastFocusBeforeSettings ?? el<HTMLElement>("btn-settings");
  lastFocusBeforeSettings = null;
  returnFocus?.focus();
}

export function isSettingsPanelOpen(): boolean {
  return panelOpen;
}

const pendingEnqueues = new Set<string>();

/**
 * Log line for a download request. A second request for a region that is already queued must
 * stay silent: the backend is idempotent, and the old code announced it twice.
 */
export function queueAnnouncement(already: boolean, name: string): string | null {
  return already ? null : t("regions.log.queued", { name });
}

async function enqueueRegion(id: string): Promise<boolean> {
  if (pendingEnqueues.has(id)) return true;
  pendingEnqueues.add(id);
  try {
    const data = await postJson<{ queued: boolean; already?: boolean }>("/api/regions/download", {
      id,
    });
    const message = queueAnnouncement(Boolean(data.already), regionName(id));
    if (message) appendLog(message);
  } catch (error) {
    appendLog(
      t("regions.log.downloadFailed", {
        name: regionName(id),
        message: (error as Error).message,
      })
    );
    return false;
  } finally {
    pendingEnqueues.delete(id);
  }
  await loadStatus();
  schedulePolling();
  return true;
}

/** Re-chunks a downloaded region with the current filter; the extraction is not downloaded again. */
async function rechunkRegion(id: string): Promise<void> {
  appendLog(t("regions.rechunk.started", { name: regionName(id) }));
  try {
    await postJson<{ rechunking: boolean }>("/api/regions/rechunk", { id });
    appendLog(t("regions.rechunk.running", { name: regionName(id) }));
  } catch (error) {
    appendLog(t("regions.rechunk.failed", { message: (error as Error).message }));
    return;
  }
  await loadStatus();
  schedulePolling();
}

async function removeRegion(id: string): Promise<void> {
  try {
    const data = await postJson<{ freed_human: string }>("/api/regions/remove", { id });
    appendLog(t("regions.log.removed", { name: regionName(id), size: data.freed_human }));
  } catch (error) {
    appendLog(
      t("regions.log.removeFailed", {
        name: regionName(id),
        message: (error as Error).message,
      })
    );
  }
  await refreshPanel();
  void refreshCoverageNotice();
}

async function clearCachePart(part: string): Promise<void> {
  try {
    const data = await postJson<{ freed_bytes: number; usage: CacheUsageResponse }>(
      "/api/cache/clear",
      { part }
    );
    cacheUsage = data.usage;
    appendLog(t("cache.log.cleared", { part, size: humanBytes(data.freed_bytes) }));
  } catch (error) {
    appendLog(t("cache.log.failed", { part, message: (error as Error).message }));
  }
  renderCache();
}

/** Polls the download queue until `id` is ready, failed or the timeout expires. */
async function waitForRegion(id: string): Promise<"ready" | "error" | "timeout"> {
  const deadline = Date.now() + DOWNLOAD_TIMEOUT_MS;
  while (Date.now() < deadline) {
    await new Promise((resolve) => setTimeout(resolve, POLL_MS));
    await loadStatus();
    const region = regionsStatus?.regions.find((item) => item.id === id);
    if (region?.status === "ready") return "ready";
    if (region?.status === "error") return "error";
  }
  return "timeout";
}

async function downloadThenRetry(
  regions: RegionSuggestionInfo[],
  retry: (opts: { online?: boolean; skipPolicy?: boolean }) => void
): Promise<void> {
  const pending = regions.filter((region) => !region.installed);
  const targets = pending.length > 0 ? pending : regions;
  for (const region of targets) {
    const size = region.size_bytes ? ` (${humanBytes(region.size_bytes)})` : "";
    appendLog(t("regions.log.downloading", { name: regionName(region.id), size }));
    if (!(await enqueueRegion(region.id))) return;
  }
  const ids = targets.map((region) => region.id);
  appendLog(
    t(ids.length === 1 ? "regions.log.wait.one" : "regions.log.wait.many")
  );
  let allReady = true;
  for (const id of ids) {
    const outcome = await waitForRegion(id);
    if (outcome !== "ready") {
      allReady = false;
      if (outcome === "error") {
        appendLog(t("regions.log.retryFromSettings", { name: regionName(id) }));
        openSettingsPanel();
      } else {
        appendLog(t("regions.log.stillRunning", { name: regionName(id) }));
      }
    }
  }
  if (allReady) {
    appendLog(
      ids.length === 1
        ? t("regions.log.ready.one", { name: regionName(ids[0]) })
        : t("regions.log.ready.many")
    );
    retry({ online: false, skipPolicy: true });
  }
}

/** The regions of a suggestion that still need downloading. */
function pendingRegions(regions: RegionSuggestionInfo[]): RegionSuggestionInfo[] {
  const pending = regions.filter((region) => !region.installed);
  return pending.length > 0 ? pending : regions;
}

function regionNames(regions: RegionSuggestionInfo[]): string {
  return regions
    .map((region) => localizedRegionName(region.id, region.name, currentLang()))
    .join(" + ");
}

function regionSizes(regions: RegionSuggestionInfo[]): string {
  return regions
    .map((region) => {
      const name = localizedRegionName(region.id, region.name, currentLang());
      return region.size_bytes ? `${name} (${humanBytes(region.size_bytes)})` : name;
    })
    .join(" + ");
}

function renderCoverage(coverage: CoverageResponse | null): void {
  const box = el("map-coverage");
  const text = el("map-coverage-text");
  const dot = el("map-coverage-dot");
  const download = el<HTMLButtonElement>("btn-coverage-download");
  if (!box || !text) return;
  if (!coverage) {
    box.classList.add("hidden");
    return;
  }
  const regions = coverage.regions?.length
    ? coverage.regions
    : coverage.region
      ? [coverage.region]
      : [];
  setPlainText(text, "");
  if (coverage.covered && regions.length > 0) {
    const date = coverage.data_date
      ? t("regions.coverage.date", { date: formatShortDate(coverage.data_date) })
      : "";
    text.textContent = t("regions.coverage.downloaded", {
      names: regionNames(regions),
      date,
    });
    dot?.classList.remove("blue", "warm");
    dot?.classList.add("green");
    if (download) download.hidden = true;
  } else if (regions.length > 0) {
    text.textContent =
      regions.length === 1
        ? t("regions.coverage.missing", { regions: regionSizes(regions) })
        : t("regions.coverage.missingMany", {
            count: regions.length,
            regions: regionSizes(regions),
          });
    dot?.classList.remove("green", "blue");
    dot?.classList.add("warm");
    if (download) {
      download.hidden = false;
      download.onclick = () => {
        for (const pending of pendingRegions(regions)) {
          void enqueueRegion(pending.id);
        }
      };
    }
  } else {
    text.textContent = t("regions.coverage.none");
    dot?.classList.remove("green", "warm");
    dot?.classList.add("blue");
    if (download) download.hidden = true;
  }
  box.classList.remove("hidden");
}

/** Asks the backend which region covers the current box; debounced and race-free. */
export function refreshCoverageNotice(): void {
  if (coverageTimer) clearTimeout(coverageTimer);
  coverageTimer = setTimeout(() => {
    coverageTimer = null;
    const seq = ++coverageSeq;
    const bbox = state.bbox.join(",");
    apiFetch(`/api/regions/which?bbox=${bbox}`)
      .then(async (res) => {
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return (await res.json()) as CoverageResponse;
      })
      .then((coverage) => {
        if (seq !== coverageSeq) return;
        if (!coverage.index_available && !coverage.covered) {
          renderCoverage(null);
          return;
        }
        renderCoverage(coverage);
      })
      .catch(() => {
        if (seq === coverageSeq) renderCoverage(null);
      });
  }, 250);
}

async function resolveRegionSize(region: RegionSuggestionInfo): Promise<RegionSuggestionInfo> {
  if (region.size_bytes !== null) return region;
  try {
    const data = await postJson<{ size_bytes: number | null }>("/api/regions/size", {
      id: region.id,
    });
    return { ...region, size_bytes: data.size_bytes ?? null };
  } catch (_) {
    return region;
  }
}

/** Fills the dialog with the region suggestion and opens it. */
export function showNoOsmDialog(
  region: RegionSuggestionInfo | null,
  message: string,
  retry: (opts: { online?: boolean; skipPolicy?: boolean }) => void,
  regions: RegionSuggestionInfo[] = region ? [region] : []
): void {
  dialogRegions = regions;
  dialogRetry = retry;
  const title = el("no-osm-title");
  const subtitle = el("no-osm-subtitle");
  const body = el("no-osm-message");
  const download = el<HTMLButtonElement>("btn-no-osm-download");
  if (regions.length > 0) {
    if (title) title.textContent = t("regions.dialog.title");
    if (subtitle) subtitle.textContent = t("regions.dialog.subtitle");
    if (body) {
      body.textContent =
        regions.length === 1
          ? t("regions.dialog.body", { regions: regionSizes(regions) })
          : t("regions.dialog.bodyMany", {
              count: regions.length,
              regions: regionSizes(regions),
            });
    }
    if (download) {
      download.textContent = t(
        regions.length === 1 ? "regions.download.one" : "regions.download.many"
      );
    }
  } else {
    if (title) title.textContent = t("regions.dialog.none.title");
    if (subtitle) subtitle.textContent = t("regions.dialog.none.subtitle");
    if (body) body.textContent = fromServer(message);
    if (download) download.textContent = t("regions.download.settings");
  }
  el("no-osm-dialog")?.classList.remove("hidden");
}

function closeNoOsmDialog(): void {
  el("no-osm-dialog")?.classList.add("hidden");
  dialogRegions = [];
  dialogRetry = null;
}

/**
 * Applies the user's `when_uncovered` choice after the pipeline reports `no_osm_data`.
 * `attemptedOnline` tells whether that run already had network access (Overpass failed).
 */
export function handleNoOsmData(
  error: NoOsmDataError,
  retry: (opts: { online?: boolean; skipPolicy?: boolean }) => void,
  attemptedOnline: boolean
): void {
  const regions =
    error.regions?.length ? error.regions : error.region ? [error.region] : [];
  if (regions.length === 0) {
    showNoOsmDialog(null, error.message, retry);
    return;
  }
  void Promise.all(regions.map((region) => resolveRegionSize(region)))
    .then((resolved) => {
      const pending = pendingRegions(resolved);
      if (settings.when_uncovered === "auto_download") {
        void downloadThenRetry(pending, retry);
        return;
      }
      if (settings.when_uncovered === "try_online" && !attemptedOnline) {
        appendLog(t("regions.log.tryOnline", { names: regionNames(pending) }));
        retry({ online: true, skipPolicy: true });
        return;
      }
      showNoOsmDialog(resolved[0] ?? null, error.message, retry, resolved);
    })
    .catch(() => showNoOsmDialog(error.region, error.message, retry, regions));
}

/// Fills the "no elevation data" dialog: which provider was due, why it failed, and the two
/// ways out (retry, or generate flat on purpose). Never a flat track behind the user's back.
export function showNoElevationDialog(
  error: NoElevationDataError,
  retry: PipelineRetry
): void {
  elevationRetry = retry;
  const title = el("no-elevation-title");
  if (title) title.textContent = t("elevation.title");
  const subtitle = el("no-elevation-subtitle");
  if (subtitle) subtitle.textContent = t("elevation.subtitle");
  const body = el("no-elevation-message");
  if (body) {
    body.textContent = t("elevation.message", {
      provider: error.provider,
      reason: error.reason,
    });
  }
  const hint = el("no-elevation-hint");
  if (hint) hint.textContent = t("elevation.flatHint");
  const retryBtn = el<HTMLButtonElement>("btn-no-elevation-retry");
  if (retryBtn) retryBtn.textContent = t("elevation.retry");
  const flatBtn = el<HTMLButtonElement>("btn-no-elevation-flat");
  if (flatBtn) flatBtn.textContent = t("elevation.flat");
  const cancelBtn = el<HTMLButtonElement>("btn-no-elevation-cancel");
  if (cancelBtn) cancelBtn.textContent = t("elevation.cancel");
  el("no-elevation-dialog")?.classList.remove("hidden");
}

function closeNoElevationDialog(): void {
  el("no-elevation-dialog")?.classList.add("hidden");
  elevationRetry = null;
}

/** Handles the pipeline's structured `no_elevation_data` error. */
export function handleNoElevationData(
  error: NoElevationDataError,
  retry: PipelineRetry
): void {
  appendLog(t("elevation.log.rejected"));
  showNoElevationDialog(error, retry);
}

function showCacheDirFeedback(message: string, isError: boolean): void {
  const box = el("cache-dir-feedback");
  if (!box) return;
  box.textContent = message;
  box.classList.toggle("error", isError);
  box.classList.remove("hidden");
}

function wireSettingsPanel(): void {
  el("btn-settings")?.addEventListener("click", () => openSettingsPanel());
  el("btn-settings-close")?.addEventListener("click", () => closeSettingsPanel());
  el("settings-panel")?.addEventListener("click", (event) => {
    if (event.target === el("settings-panel")) closeSettingsPanel();
  });

  document.querySelectorAll<HTMLElement>("[data-settings-section]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const section = btn.dataset.settingsSection as SettingsSectionId | undefined;
      if (section) activateSettingsSection(section, document, true);
    });
  });

  document.querySelectorAll<HTMLElement>("#lang-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const nextLang = (btn.dataset.lang === "en" ? "en" : "es") as Lang;
      switchLang(nextLang);
      void saveSettings({ language: nextLang });
    });
  });

  document.querySelectorAll<HTMLElement>("#win-style-settings-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const style = btn.dataset.winStyle === "cupertino" ? "cupertino" : "flow";
      applyWindowStyle(style);
      syncWindowControlsSettings();
    });
  });

  document.querySelectorAll<HTMLElement>("#update-period-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const period = (btn.dataset.period || "monthly") as UpdatePeriod;
      void saveSettings({ update_period: period });
    });
  });

  document.querySelectorAll<HTMLElement>("#photo-resolution-selector .seg-btn").forEach((btn) => {
    if (btn.hasAttribute("disabled")) return;
    btn.addEventListener("click", () => {
      const resolution = (btn.dataset.resolution === "high" ? "high" : "normal") as PhotoResolution;
      void saveSettings({ photo_resolution: resolution }, { refreshEstimate: true });
    });
  });

  document.querySelectorAll<HTMLElement>("#tree-density-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const raw = btn.dataset.density;
      const density: TreeDensity = raw === "low" || raw === "high" ? raw : "normal";
      void saveSettings({ tree_density: density }, { refreshEstimate: true });
    });
  });

  document.querySelectorAll<HTMLElement>("#horizon-km-selector .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const horizon_km = normalizeHorizonOption(btn.dataset.horizon);
      void saveSettings({ horizon_km }, { refreshEstimate: true });
    });
  });

  wireDropdown("when-uncovered-dropdown", (value) => {
    void saveSettings({ when_uncovered: value as WhenUncovered });
  });

  wireDropdown("cache-limit-dropdown", (value) => {
    const cache_limit_mb = parseCacheLimitMb(value);
    void (async () => {
      const ok = await saveSettings({ cache_limit_mb });
      if (ok) await loadCacheUsage();
    })();
  });

  el<HTMLInputElement>("toggle-cache-ortho")?.addEventListener("change", (event) => {
    const cache_ortho = Boolean((event.target as HTMLInputElement).checked);
    void saveSettings({ cache_ortho }, { refreshEstimate: true });
  });

  el<HTMLInputElement>("toggle-cache-elevation")?.addEventListener("change", (event) => {
    const cache_elevation = Boolean((event.target as HTMLInputElement).checked);
    void saveSettings({ cache_elevation }, { refreshEstimate: true });
  });

  el<HTMLInputElement>("toggle-official-roads")?.addEventListener("change", (event) => {
    const official_roads = Boolean((event.target as HTMLInputElement).checked);
    void saveSettings({ official_roads });
  });

  el<HTMLInputElement>("toggle-catastro-buildings")?.addEventListener("change", (event) => {
    const fill_catastro_buildings = Boolean((event.target as HTMLInputElement).checked);
    void saveSettings({ fill_catastro_buildings });
  });

  bindSurfaceCoreToggle(el<HTMLInputElement>("toggle-surface-core"), (surface_core) => {
    void saveSettings({ surface_core });
  });

  el("btn-cache-open")?.addEventListener("click", () => {
    void openAppFolder("cache");
  });

  el("btn-cache-apply")?.addEventListener("click", () => {
    const raw = el<HTMLInputElement>("cache-dir-input")?.value.trim() ?? "";
    if (!raw) return;
    void (async () => {
      try {
        settings = await postJson<SettingsResponse>("/api/settings", { cache_dir: raw });
        renderSettings();
        showCacheDirFeedback(t("settings.cache.path.saved"), false);
      } catch (error) {
        showCacheDirFeedback((error as Error).message, true);
      }
    })();
  });

  el("btn-cache-reset")?.addEventListener("click", () => {
    void (async () => {
      try {
        settings = await postJson<SettingsResponse>("/api/settings", { cache_dir: null });
        renderSettings();
        renderCache();
        showCacheDirFeedback(t("settings.cache.path.saved"), false);
      } catch (error) {
        showCacheDirFeedback((error as Error).message, true);
      }
    })();
  });

  el("btn-adv-open-logs")?.addEventListener("click", () => void openAppFolder("logs"));
  el("btn-adv-open-config")?.addEventListener("click", () => void openAppFolder("config"));
  el("btn-adv-open-cache")?.addEventListener("click", () => void openAppFolder("cache"));
  el("btn-adv-open-ac")?.addEventListener("click", () => void openAppFolder("ac_tracks"));

  el("btn-no-osm-cancel")?.addEventListener("click", () => closeNoOsmDialog());
  el("btn-no-osm-close")?.addEventListener("click", () => closeNoOsmDialog());
  el("no-osm-dialog")?.addEventListener("click", (event) => {
    if (event.target === el("no-osm-dialog")) closeNoOsmDialog();
  });
  el("btn-no-osm-online")?.addEventListener("click", () => {
    const retry = dialogRetry;
    closeNoOsmDialog();
    appendLog(t("regions.log.online"));
    retry?.({ online: true, skipPolicy: true });
  });
  el("btn-no-osm-download")?.addEventListener("click", () => {
    const regions = dialogRegions;
    const retry = dialogRetry;
    closeNoOsmDialog();
    if (regions.length > 0) {
      if (retry) void downloadThenRetry(regions, retry);
      return;
    }
    openSettingsPanel("regions");
  });

  el("btn-no-elevation-retry")?.addEventListener("click", () => {
    const retry = elevationRetry;
    closeNoElevationDialog();
    appendLog(t("elevation.log.online"));
    retry?.({ online: true, skipPolicy: true });
  });
  el("btn-no-elevation-flat")?.addEventListener("click", () => {
    const retry = elevationRetry;
    closeNoElevationDialog();
    appendLog(t("elevation.log.flat"));
    retry?.({ skipPolicy: true, allowFlat: true });
  });
  el("btn-no-elevation-cancel")?.addEventListener("click", () => closeNoElevationDialog());
  el("btn-no-elevation-close")?.addEventListener("click", () => closeNoElevationDialog());
  el("no-elevation-dialog")?.addEventListener("click", (event) => {
    if (event.target === el("no-elevation-dialog")) closeNoElevationDialog();
  });

  window.addEventListener("keydown", (event) => {
    const elevOpen = !el("no-elevation-dialog")?.classList.contains("hidden");
    const osmOpen = !el("no-osm-dialog")?.classList.contains("hidden");
    if (event.key === "Escape") {
      if (elevOpen) {
        closeNoElevationDialog();
        return;
      }
      if (osmOpen) {
        closeNoOsmDialog();
        return;
      }
      handleSettingsKeydown({
        key: event.key,
        settingsOpen: panelOpen,
        higherDialogOpen: elevOpen || osmOpen,
        closeSettings: closeSettingsPanel,
      });
      return;
    }
    if (event.key === "Tab" && panelOpen && !elevOpen && !osmOpen) {
      trapFocusInSettings(
        document.querySelector<HTMLElement>("#settings-panel .settings-card"),
        event
      );
    }
  });
}

export function initRegions(): void {
  onLangChange(() => {
    refreshTexturesTranslations();
    renderSettings();
    renderCache();
    renderInstalled();
    renderQueue();
    updateSummary();
    renderTree();
  });
  wireSettingsPanel();
  refreshCoverageNotice();
  void loadSettings();
  void loadStatus();
}
