// SPDX-License-Identifier: AGPL-3.0-or-later

// The activity journal shown while a track is generated: one line per step with its local time,
// where the data came from, what it produced and how long it took.

import { apiFetch } from "./api";
import { currentLang, t } from "./i18n";
import { journalInEnglish } from "./serverText";
import { appendJournalLine, appendLog, el } from "./state";
import type { LogEntry } from "./types";

let seen = 0;

/** Forgets what was already shown; called when a new generation starts. */
export function resetActivityCursor(): void {
  seen = 0;
}

function formatDuration(ms: number): string {
  const formatter = new Intl.NumberFormat(currentLang() === "es" ? "es-ES" : "en-GB", {
    maximumFractionDigits: 1,
  });
  return ms >= 1000 ? `${formatter.format(ms / 1000)} s` : `${ms} ms`;
}

export function formatJournalEntry(entry: LogEntry): string {
  const duration = entry.duration_ms == null ? "" : ` · ${formatDuration(entry.duration_ms)}`;
  const { stage, source, message } = currentLang() === "en" ? journalInEnglish(entry) : entry;
  return `${entry.time}  ${stage} · ${source} · ${message}${duration}`;
}

/** Appends the journal lines that were not shown yet (the poll and the final summary share it). */
export function showJournalEntries(entries: LogEntry[] | undefined): void {
  if (!entries || entries.length === 0) return;
  if (entries.length < seen) seen = 0;
  for (let index = seen; index < entries.length; index += 1) {
    appendJournalLine(formatJournalEntry(entries[index]));
  }
  seen = entries.length;
}

/** Empties the activity box the app shows. The journal of the day on disk keeps its lines. */
export function clearActivityLog(): void {
  const box = el<HTMLTextAreaElement>("status-box");
  if (!box) return;
  box.value = "";
  box.textContent = "";
  box.scrollTop = 0;
}

/** Copies the path of today's persistent journal, next to the "Copiar" button. */
export function wireLogPathButton(): void {
  const button = el<HTMLButtonElement>("btn-log-path");
  if (!button) return;
  button.textContent = t("log.path.button");
  button.title = t("log.path.title");
  button.addEventListener("click", () => {
    void copyLogPath(button);
  });
}

/** Wires the "Vaciar" button: empties the visible list, never the daily file. */
export function wireLogClearButton(): void {
  const button = el<HTMLButtonElement>("btn-log-clear");
  if (!button) return;
  button.textContent = t("log.clear.button");
  button.title = t("log.clear.title");
  button.addEventListener("click", () => {
    clearActivityLog();
    button.textContent = t("log.clear.button.done");
    setTimeout(() => {
      button.textContent = t("log.clear.button");
    }, 1400);
  });
}

async function copyLogPath(button: HTMLButtonElement): Promise<void> {
  let path = "";
  try {
    const res = await apiFetch("/api/log/location");
    const data = (await res.json()) as { path?: string; error?: string };
    if (!res.ok || !data.path) throw new Error(data.error || `HTTP ${res.status}`);
    path = data.path;
    if (navigator.clipboard?.writeText) {
      await navigator.clipboard.writeText(path);
      appendLog(t("log.path.copied", { path }));
    } else {
      appendLog(path);
    }
    button.textContent = t("log.path.button.copied");
    setTimeout(() => {
      button.textContent = t("log.path.button");
    }, 1400);
  } catch (error) {
    const message = (error as Error).message;
    appendLog(path ? t("log.path.failed", { message, path }) : t("log.path.error", { message }));
  }
}
