// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import {
  codeApplication,
  encodeRouteCode,
  parseRouteCode,
  CIRCUIT_CLOSE_TOLERANCE_M,
} from "./routeCode";

const POINTS: [number, number][] = [
  [40.17, -5.4160],
  [40.18740, -5.53310],
  [40.17830, -5.60470],
];

describe("route code", () => {
  test("the code of the track on the map carries every setting", () => {
    const encoded = encodeRouteCode({
      mode: "rally",
      points: POINTS,
      bbox: [40.16504, -5.62905, 40.20430, -5.41208],
      name: "Tramo de la sierra",
      profile: "fast",
      style: "full_road",
    });
    expect(encoded.error).toBeNull();
    expect(encoded.code).toBe(
      "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470" +
        "?nombre=Tramo%20de%20la%20sierra&perfil=fast&estilo=carretera"
    );
  });

  test("copying what was pasted gives the same text back", () => {
    const pasted =
      "terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470" +
      "?nombre=Tramo%20del%20norte&perfil=fast&estilo=mixto";
    const parsed = parseRouteCode(pasted);
    expect(parsed.error).toBeNull();
    const route = parsed.route!;
    expect(route.name).toBe("Tramo del norte");
    expect(route.profile).toBe("fast");
    expect(route.style).toBe("mixed_gravel");

    const again = encodeRouteCode({
      mode: codeApplication(route).mode,
      points: route.points,
      bbox: [40.16504, -5.62905, 40.20430, -5.41208],
      name: route.name,
      profile: route.profile,
      style: route.style,
    });
    expect(again.code).toBe(pasted);
  });

  test("pasting a stage sets the rally mode and its points", () => {
    const parsed = parseRouteCode("terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310");
    expect(parsed.error).toBeNull();
    const applied = codeApplication(parsed.route!);
    expect(applied.mode).toBe("rally");
    expect(applied.points).toEqual([
      [40.17, -5.4160],
      [40.18740, -5.53310],
    ]);
    expect(applied.bbox).toBeNull();
  });

  test("a circuit that does not close is closed and said out loud", () => {
    const parsed = parseRouteCode(
      "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17830,-5.60470"
    );
    expect(parsed.error).toBeNull();
    const route = parsed.route!;
    expect(codeApplication(route).mode).toBe("circuit");
    expect(route.points.length).toBe(4);
    expect(route.points[3]).toEqual(route.points[0]);
    expect(route.warnings).toEqual([{ kind: "circuit_not_closed", gapM: 16047 }]);
  });

  test("a circuit that already closes is left alone", () => {
    const parsed = parseRouteCode(
      "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17000,-5.41600"
    );
    expect(parsed.error).toBeNull();
    expect(parsed.route!.warnings).toEqual([]);
    expect(parsed.route!.points.length).toBe(3);
  });

  test("a free roam code carries the box", () => {
    const parsed = parseRouteCode("terracorsa:v1/libre/40.16504,-5.62905,40.20430,-5.41208");
    expect(parsed.error).toBeNull();
    const applied = codeApplication(parsed.route!);
    expect(applied.mode).toBe("freeroam");
    expect(applied.points).toEqual([]);
    expect(applied.bbox).toEqual([40.16504, -5.62905, 40.20430, -5.41208]);
  });

  test("a code without a version reads as version one", () => {
    const parsed = parseRouteCode("terracorsa:tramo/40.17000,-5.41600;40.18740,-5.53310");
    expect(parsed.error).toBeNull();
    expect(parsed.route!.points.length).toBe(2);
  });

  test("points closer than the tolerance count as closed", () => {
    const closed = parseRouteCode(
      "terracorsa:v1/circuito/40.17000,-5.41600;40.18740,-5.53310;40.17001,-5.41601"
    );
    expect(closed.error).toBeNull();
    expect(closed.route!.warnings).toEqual([]);
    expect(CIRCUIT_CLOSE_TOLERANCE_M).toBe(5);
  });

  test("a broken code says what is wrong", () => {
    const cases: [string, string][] = [
      ["hola", "code.error.prefix"],
      ["terracorsa:v9/tramo/40.15,-5.35;40.25,-5.45", "code.error.version"],
      ["terracorsa:v1/vuelta/40.15,-5.35;40.25,-5.45", "code.error.mode"],
      ["terracorsa:v1/tramo", "code.error.payload"],
      ["terracorsa:v1/libre/40.15,-5.35,40.25", "code.error.box"],
      ["terracorsa:v1/libre/40.25,-5.35,40.15,-6.1", "code.error.emptyBox"],
      ["terracorsa:v1/tramo/40.15;40.25,-5.45", "code.error.point"],
      ["terracorsa:v1/tramo/x,-5.35;40.25,-5.45", "code.error.point"],
      ["terracorsa:v1/tramo/91.0,-5.35;40.25,-5.45", "code.error.range"],
      ["terracorsa:v1/tramo/40.15,-5.35;40.25,-5.45?perfil=turbo", "code.error.profile"],
      ["terracorsa:v1/tramo/40.15,-5.35;40.25,-5.45?estilo=tierra", "code.error.style"],
    ];
    for (const [text, key] of cases) {
      const parsed = parseRouteCode(text);
      expect(parsed.error?.key).toBe(key as never);
      expect(parsed.route).toBeNull();
    }
  });

  test("too few points are refused when copying too", () => {
    const encoded = encodeRouteCode({
      mode: "rally",
      points: [[40.17, -5.4160]],
      bbox: [40.16, -5.41, 40.18, -5.40],
    });
    expect(encoded.error?.key).toBe("code.error.points");
    expect(encoded.code).toBeNull();
  });

  test("accents travel encoded and come back whole", () => {
    const encoded = encodeRouteCode({
      mode: "rally",
      points: POINTS.slice(0, 2),
      bbox: [40.16, -5.41, 40.18, -5.40],
      name: "Cañada del Sur",
    });
    expect(encoded.code).toContain("nombre=Ca%C3%B1ada%20del%20Sur");
    expect(parseRouteCode(encoded.code!).route!.name).toBe("Cañada del Sur");
  });
});
