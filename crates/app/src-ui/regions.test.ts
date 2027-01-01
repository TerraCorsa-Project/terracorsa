// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { setLang } from "./i18n";
import { queueAnnouncement } from "./regions";

describe("download queue log", () => {
  test("one click announces the region once", () => {
    setLang("es");
    expect(queueAnnouncement(false, "Madrid")).toBe("Región en cola: Madrid");
  });

  test("a repeated enqueue is silent instead of logging the same region again", () => {
    setLang("es");
    expect(queueAnnouncement(true, "Madrid")).toBeNull();
  });

  test("the announcement follows the interface language", () => {
    setLang("en");
    expect(queueAnnouncement(false, "Madrid")).toBe("Region queued: Madrid");
  });
});
