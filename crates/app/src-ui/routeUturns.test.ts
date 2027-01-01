// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { setLang } from "./i18n";
import { formatUturnLog } from "./routeUturns";

describe("route U-turn log", () => {
  test("announces the waypoint that forces the turn in Spanish", () => {
    setLang("es");
    const line = formatUturnLog({ waypoint_index: 2, position: [40.1, -1.2] });
    expect(line).toContain("Media vuelta deliberada");
    expect(line).toContain("punto 3");
    expect(line).toContain("40.10000, -1.20000");
  });

  test("announces it in English", () => {
    setLang("en");
    const line = formatUturnLog({ waypoint_index: 0, position: [40.5, -2.5] });
    expect(line).toContain("Deliberate U-turn");
    expect(line).toContain("point 1");
    expect(line).toContain("40.50000, -2.50000");
    setLang("es");
  });
});
