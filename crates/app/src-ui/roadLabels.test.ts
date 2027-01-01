// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { setLang } from "./i18n";
import { localizedRoadLabel } from "./roadLabels";

describe("road labels in the log", () => {
  test("a way without a name is described by its type, not by the English enum name", () => {
    setLang("es");
    expect(localizedRoadLabel("Motorway")).toBe("autovía");
    expect(localizedRoadLabel("Track")).toBe("pista");
    setLang("en");
    expect(localizedRoadLabel("Secondary")).toBe("road");
  });

  test("a real name or a ref is left untouched", () => {
    setLang("es");
    expect(localizedRoadLabel("R-101")).toBe("R-101");
    expect(localizedRoadLabel("Calle Mayor")).toBe("Calle Mayor");
  });
});
