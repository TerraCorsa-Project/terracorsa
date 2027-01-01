// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { setLang, t } from "./i18n";
import { localizedRegionName } from "./regionNames";

describe("localized region names", () => {
  test("Spanish regions and countries read in Spanish", () => {
    expect(localizedRegionName("spain", "Spain", "es")).toBe("España");
    expect(localizedRegionName("andalucia", "Andalucía", "es")).toBe(
      "Andalucía"
    );
    expect(localizedRegionName("castilla-y-leon", "Castilla y Leon", "es")).toBe("Castilla y León");
    expect(localizedRegionName("united-kingdom", "United Kingdom", "es")).toBe("Reino Unido");
  });

  test("English keeps the catalog name translated where it differs", () => {
    expect(localizedRegionName("spain", "España", "en")).toBe("Spain");
    expect(localizedRegionName("madrid", "Madrid", "en")).toBe("Madrid");
    expect(localizedRegionName("andalucia", "Andalucía", "en")).toBe(
      "Andalusia"
    );
  });

  test("an unknown region falls back to the catalog name", () => {
    expect(localizedRegionName("region-desconocida", "Región del catálogo", "es")).toBe(
      "Región del catálogo"
    );
  });

  test("the downloaded-data label reads as cached data, not as an offline state", () => {
    setLang("es");
    expect(t("regions.coverage.downloaded", { names: "España", date: "" })).toBe(
      "Datos descargados: España"
    );
    setLang("en");
    expect(t("regions.coverage.downloaded", { names: "Spain", date: "" })).toBe(
      "Downloaded data: Spain"
    );
  });
});
