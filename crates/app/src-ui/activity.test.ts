// SPDX-License-Identifier: AGPL-3.0-or-later

// Emptying the activity box only touches what the app shows: the journal of the day on disk is
// the history and stays as it is, and a running build keeps appending its new lines.

import { describe, expect, test } from "bun:test";

import { clearActivityLog, resetActivityCursor, showJournalEntries, wireLogClearButton } from "./activity";
import { setLang, t } from "./i18n";
import type { LogEntry } from "./types";

interface FakeBox {
  value: string;
  textContent: string;
  scrollTop: number;
  scrollHeight: number;
}

interface FakeButton {
  textContent: string;
  title: string;
  click: () => void;
  addEventListener: (event: string, listener: () => void) => void;
}

function installDocument(nodes: Record<string, unknown>): void {
  (globalThis as unknown as { document: unknown }).document = {
    getElementById: (id: string) => nodes[id] ?? null,
  };
}

function fakeBox(): FakeBox {
  return { value: "", textContent: "", scrollTop: 0, scrollHeight: 0 };
}

function fakeButton(): FakeButton {
  const button: FakeButton = {
    textContent: "",
    title: "",
    click: () => {},
    addEventListener: (event: string, listener: () => void) => {
      if (event === "click") button.click = listener;
    },
  };
  return button;
}

function entry(time: string, message: string): LogEntry {
  return { time, stage: "Foto aérea", source: "red", message, duration_ms: 1800 };
}

describe("clearing the activity log", () => {
  test("empties the box the app shows and leaves it empty", () => {
    resetActivityCursor();
    const box = fakeBox();
    installDocument({ "status-box": box });
    showJournalEntries([entry("10:00:00", "una"), entry("10:00:01", "dos")]);
    expect(box.value.split("\n").length).toBe(2);

    clearActivityLog();

    expect(box.value).toBe("");
    expect(box.textContent).toBe("");
  });

  test("a running build keeps appending the lines that come after clearing", () => {
    resetActivityCursor();
    const box = fakeBox();
    installDocument({ "status-box": box });
    const shown = [entry("10:00:00", "una"), entry("10:00:01", "dos")];
    showJournalEntries(shown);

    clearActivityLog();
    showJournalEntries([...shown, entry("10:00:02", "tres")]);

    expect(box.value).toContain("tres");
    expect(box.value.includes("una")).toBe(false);
    expect(box.value.includes("dos")).toBe(false);
  });
});

describe("the clear button", () => {
  test("takes its text and tooltip from the dictionary, which says the file on disk is kept", () => {
    const box = fakeBox();
    const button = fakeButton();
    installDocument({ "status-box": box, "btn-log-clear": button });

    setLang("es");
    wireLogClearButton();
    expect(button.textContent).toBe(t("log.clear.button"));
    expect(button.title).toBe(t("log.clear.title"));
    expect(button.title).toContain("disco");

    setLang("en");
    wireLogClearButton();
    expect(button.textContent).toBe(t("log.clear.button"));
    expect(button.title).toContain("disk");
    setLang("es");
  });

  test("clicking it empties the box", () => {
    resetActivityCursor();
    const box = fakeBox();
    const button = fakeButton();
    installDocument({ "status-box": box, "btn-log-clear": button });
    showJournalEntries([entry("10:00:00", "una")]);

    wireLogClearButton();
    button.click();

    expect(box.value).toBe("");
  });
});
