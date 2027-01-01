// SPDX-License-Identifier: AGPL-3.0-or-later

// The interface has to be complete in both languages: every key in both dictionaries, no text in
// the page without a key, and no Spanish left inside the code.

import { readdirSync, readFileSync } from "node:fs";
import { describe, expect, test } from "bun:test";

import { formatJournalEntry } from "./activity";
import { dictionary, setLang, t } from "./i18n";
import { serverTextInEnglish } from "./serverText";

const es = dictionary("es");
const en = dictionary("en");
const html = readFileSync(new URL("../ui/index.html", import.meta.url), "utf8");

/** Proper names, units and readouts that say the same in every language. */
const SAME_IN_EVERY_LANGUAGE = new Set([
  "TERRACORSA",
  "GNU AGPLv3 · OSM / IGN",
  "Puerto de la Morcuera",
  "Puerto de la Morcuera (M-611)",
  "Puerto de Navacerrada (M-601)",
  "Puerto de Cotos - Rascafría (M-604)",
  "Cobeña - Daganzo",
  "Paseo de la Castellana",
  "Valle de Guadarrama",
  "OpenStreetMap",
  "IGN España PNOA",
  "Street View",
  "Google Street View Real 360",
  "Rally A - B",
  "Free Roam",
  "Assetto Corsa (2014)",
  "Assetto Corsa Rally (Experimental)",
  "Live Streaming CSP Lua",
  "BBox: 40.7680, -4.0220 -> 40.7980, -3.9920",
  "terracorsa:v1/tramo/…",
]);

const collapse = (text: string): string => text.replace(/\s+/g, " ").trim();
const placeholders = (text: string): string =>
  (text.match(/\{\w+\}/g) ?? []).filter((v, i, all) => all.indexOf(v) === i).sort().join(" ");
/** `1.0x`, `— km²`, `0%`, `18`: a number, a dash and at most a unit. */
const isReadout = (text: string): boolean =>
  /^[—•\d.,\s·:+-]*(?:x|%|km²|MB|m|ms|s|fps)?$/.test(text);

interface Found {
  /** What the page says. */
  text: string;
  /** Dictionary key that translates it, if any. */
  key: string | undefined;
  where: string;
}

/** Every visible text and every spoken attribute of the page, with the key that covers it. */
function readPage(source: string): Found[] {
  const found: Found[] = [];
  const open: { tag: string; key: string | undefined; used: boolean }[] = [];
  const voidTags = new Set(["meta", "link", "input", "img", "br", "hr"]);
  const clean = source
    .replace(/<!--[\s\S]*?-->/g, "")
    .replace(/<svg[\s\S]*?<\/svg>/g, "")
    .replace(/<!doctype[^>]*>/i, "");
  for (const token of clean.match(/<[^>]+>|[^<]+/g) ?? []) {
    if (token.startsWith("</")) {
      open.pop();
      continue;
    }
    if (!token.startsWith("<")) {
      const text = collapse(token.replace(/&nbsp;/g, " ").replace(/&gt;/g, ">"));
      const parent = open[open.length - 1];
      if (!text || !parent) continue;
      found.push({ text, key: parent.used ? undefined : parent.key, where: `<${parent.tag}>` });
      parent.used = true;
      continue;
    }
    const tag = token.match(/^<([\w-]+)/)?.[1] ?? "";
    const attr = (name: string): string | undefined =>
      token.match(new RegExp(`\\s${name}="([^"]*)"`))?.[1];
    const titleKey = attr("data-i18n-title");
    const spoken: [string | undefined, string | undefined, string][] = [
      [attr("title"), titleKey, "title"],
      [attr("aria-label"), attr("data-i18n-aria") ?? titleKey, "aria-label"],
      [attr("placeholder"), attr("data-i18n-placeholder"), "placeholder"],
    ];
    for (const [text, key, name] of spoken) {
      if (text) found.push({ text, key, where: `<${tag} ${name}>` });
    }
    if (!voidTags.has(tag)) open.push({ tag, key: attr("data-i18n"), used: false });
  }
  return found;
}

describe("dictionaries", () => {
  test("every key exists in both languages, with text and the same placeholders", () => {
    expect(Object.keys(en).sort()).toEqual(Object.keys(es).sort());
    const broken = Object.keys(es).filter(
      (key) => !es[key]?.trim() || !en[key]?.trim() || placeholders(es[key]) !== placeholders(en[key])
    );
    expect(broken).toEqual([]);
  });

  test("the English column has no Spanish letters left", () => {
    const allowed = new Set(["settings.general.language.es", "preset.teruel.sub"]);
    const spanish = Object.keys(en).filter(
      (key) => /[áéíóúñ¿¡]/i.test(en[key]) && !allowed.has(key)
    );
    expect(spanish).toEqual([]);
  });
});

describe("index.html", () => {
  const page = readPage(html);

  test("the reader sees the page", () => {
    expect(page.length).toBeGreaterThan(250);
    expect(page.some((item) => item.text === "Instalar en AC" && item.key === "dock.install")).toBeTrue();
    // A text without its key has to be caught, also next to one that has it.
    expect(readPage('<p data-i18n="a">Uno<b>Dos</b></p>').map((item) => item.key)).toEqual([
      "a",
      undefined,
    ]);
  });

  test("no visible text goes without a key", () => {
    const loose = page
      .filter(({ text, key }) => !key && !SAME_IN_EVERY_LANGUAGE.has(text) && !isReadout(text))
      .map(({ text, where }) => `${where} ${text}`);
    expect(loose).toEqual([]);
  });

  test("every key of the page is in the dictionary", () => {
    const keys = [
      ...html.matchAll(/data-i18n(?:-title|-aria|-placeholder)?="([^"]+)"/g),
      ...html.matchAll(/data-detail="([^"]+)"/g),
    ].map((match) => match[1]);
    expect(keys.filter((key) => !(key in es))).toEqual([]);
  });

  test("what the page is served with is what the Spanish dictionary says", () => {
    const different = page
      .filter(({ text, key }) => key && collapse(es[key] ?? "") !== text)
      .map(({ text, key }) => `${key}: ${text}`);
    expect(different).toEqual([]);
  });
});

describe("sources", () => {
  test("no Spanish text is written straight in the code", () => {
    // The dictionaries, and names of places and of the codes people share.
    const skip = /(\.test|\.d)\.ts$|^(i18n|i18nApp|serverText|regionNames)\.ts$/;
    const loose: string[] = [];
    for (const file of readdirSync(new URL(".", import.meta.url))) {
      if (!file.endsWith(".ts") || skip.test(file)) continue;
      const lines = readFileSync(new URL(file, import.meta.url), "utf8").split(/\r?\n/);
      lines.forEach((line, index) => {
        const code = line.replace(/^\s*(\/\/|\*|\/\*).*$/, "").replace(/\s\/\/ .*$/, "");
        for (const literal of code.match(/"[^"]*"|`[^`]*`/g) ?? []) {
          if (/[áéíóúñ¿¡]|\b(?:del?|las?|los|una?|para|sin|con) [a-z]/i.test(literal)) {
            loose.push(`${file}:${index + 1} ${literal}`);
          }
        }
      });
    }
    expect(loose).toEqual([
      // The engine's own warning, compared, not shown.
      ...loose.filter((item) => item.endsWith('"Texturas fotográficas"')),
      ...loose.filter((item) => item.endsWith('"&copy; IGN España PNOA"')),
    ]);
  });
});

describe("texts of the engine", () => {
  test("phases, warnings and errors are read in English", () => {
    const cases: [string, string][] = [
      ["Generando mallas 3D, edificios y vegetación...", "Generating 3D meshes, buildings and vegetation..."],
      ["Tramo listo: sin nada que corte la carretera, 3 avisos", "Stage ready: nothing blocks the road, 3 warnings"],
      ["Tramo listo: sin nada que corte la carretera, sin avisos", "Stage ready: nothing blocks the road, no warnings"],
      ["Ojo: hay 2 sitios que cortan la carretera, y 1 aviso", "Careful: 2 places block the road, and 1 warning"],
      [
        "Foto aérea no disponible (IGN: error de red tras 3 intentos). Terreno con color genérico.",
        "Aerial photo not available (IGN: network error after 3 attempts). Terrain with a generic colour.",
      ],
      ["la región 'spain' no está descargada", "the region 'spain' is not downloaded"],
      ["asfalto gastado", "worn asphalt"],
      ["asfalto: tiempo agotado", "asphalt: timed out"],
    ];
    for (const [spanish, english] of cases) expect(serverTextInEnglish(spanish)).toBe(english);
  });

  test("a text without a rule, a name or a path is left as it came", () => {
    for (const text of ["Calle Mayor", "C:\\pistas\\sin_red", "HTTP 503", ""]) {
      expect(serverTextInEnglish(text)).toBe(text);
    }
  });

  test("the journal is translated on screen only in English", () => {
    const entry = {
      time: "10:00:00",
      stage: "Relieve",
      source: "caché de disco (spain-ign)",
      message: "4 teselas (1 de red, 3 de caché, 0 reintentos) · 20×20 celdas · costuras 0.01 m · sin red",
      duration_ms: 120,
    };
    setLang("es");
    expect(formatJournalEntry(entry)).toContain("Relieve · caché de disco (spain-ign) · 4 teselas");
    setLang("en");
    expect(formatJournalEntry(entry)).toBe(
      "10:00:00  Elevation · disk cache (spain-ign) · 4 tiles (1 from the network, 3 from the cache, 0 retries) · 20×20 cells · seams 0.01 m · no network · 120 ms"
    );
    expect(t("run.phase", { index: 2, total: 5, message: "Foto aérea por loseta de terreno..." })).toBe(
      "[Phase 2/5] Aerial photo for each terrain tile..."
    );
    setLang("es");
  });

  test("a journal line that says it twice keeps its English half", () => {
    expect(
      serverTextInEnglish(
        "el punto 2 estaba en un camino; enganchado a la carretera más cercana, a 12 m · point 2 was on a track; attached to the nearest road, 12 metres away"
      )
    ).toBe("point 2 was on a track; attached to the nearest road, 12 metres away");
  });
});
