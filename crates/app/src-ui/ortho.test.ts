// SPDX-License-Identifier: AGPL-3.0-or-later

import { formatJournalEntry } from "./activity";
import { setLang } from "./i18n";
import { orthoFailureDetail, orthoNoticeMessage, orthoRetryMode } from "./ortho";

describe("aerial photo warning", () => {
  test("Spanish detail names provider, status and attempts", () => {
    setLang("es");
    expect(
      orthoFailureDetail({ provider: "IGN", kind: "http", status: 502, attempts: 3 })
    ).toBe("IGN: error 502 tras 3 intentos");
  });

  test("a single attempt is singular and network failures carry no status", () => {
    setLang("es");
    expect(
      orthoFailureDetail({ provider: "IGN", kind: "network", status: null, attempts: 1 })
    ).toBe("IGN: error de red tras 1 intento");
    expect(
      orthoFailureDetail({ provider: "IGN", kind: "not_image", status: 200, attempts: 3 })
    ).toBe("IGN: respuesta que no es una imagen tras 3 intentos");
    expect(
      orthoFailureDetail({ provider: "IGN", kind: "timeout", status: null, attempts: 2 })
    ).toBe("IGN: tiempo agotado tras 2 intentos");
  });

  test("English detail is translated too", () => {
    setLang("en");
    expect(
      orthoFailureDetail({ provider: "IGN", kind: "http", status: 502, attempts: 3 })
    ).toBe("IGN: error 502 after 3 attempts");
    setLang("es");
  });
});

function summary(overrides: Record<string, unknown> = {}) {
  return {
    provider: "IGN",
    available: true,
    width: 4096,
    height: 1718,
    meters_per_pixel: 2.16,
    tiles_total: 8,
    tiles_cached: 4,
    tiles_failed: 0,
    tiles_low_quality: 0,
    retries: 2,
    capped: true,
    failure: null,
    ...overrides,
  } as any;
}

describe("what the notice says about the tiles", () => {
  test("a grey hole and a coarse copy are told apart", () => {
    setLang("es");
    expect(orthoNoticeMessage(summary())).toBe("");
    expect(orthoNoticeMessage(summary({ tiles_failed: 1 }))).toContain(
      "1 de 8 teselas no llegaron"
    );
    expect(orthoNoticeMessage(summary({ tiles_low_quality: 2 }))).toContain(
      "2 de 8 teselas solo llegaron a 256 px"
    );
    const both = orthoNoticeMessage(summary({ tiles_failed: 1, tiles_low_quality: 2 }));
    expect(both).toContain("no llegaron");
    expect(both).toContain("baja calidad");
  });

  test("English says the same", () => {
    setLang("en");
    expect(orthoNoticeMessage(summary({ tiles_low_quality: 1 }))).toContain(
      "1 of 8 tiles only arrived at 256 px"
    );
    setLang("es");
  });
});

describe("retrying the aerial photo", () => {
  test("only the missing tiles are asked for when the scene already has a photo", () => {
    expect(orthoRetryMode(summary({ tiles_failed: 1 }))).toBe("tiles");
    expect(orthoRetryMode(summary({ tiles_low_quality: 1 }))).toBe("tiles");
    // Sin foto en la escena no hay textura que repintar: hay que regenerar la vista previa.
    expect(
      orthoRetryMode(
        summary({ available: false, failure: { provider: "IGN", kind: "http", status: 502, attempts: 3 } })
      )
    ).toBe("regenerate");
    expect(orthoRetryMode(null)).toBe("regenerate");
  });
});

describe("activity journal lines", () => {
  test("show time, stage, source, message and duration", () => {
    setLang("es");
    const line = formatJournalEntry({
      time: "14:32:05",
      stage: "Foto aérea",
      source: "red (IGN)",
      message: "8 teselas, 3 de caché",
      duration_ms: 3200,
    });
    expect(line).toContain("14:32:05");
    expect(line).toContain("Foto aérea · red (IGN) · 8 teselas, 3 de caché");
    expect(line).toMatch(/3[.,]2 s/);
  });

  test("short steps stay in milliseconds", () => {
    const line = formatJournalEntry({
      time: "14:32:05",
      stage: "Solver",
      source: "preajuste medium",
      message: "1200 m de trazado",
      duration_ms: 480,
    });
    expect(line).toContain("480 ms");
  });
});
