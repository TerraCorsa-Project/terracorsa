// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";
import { POINT_BOX_HALF_DEG, parseCoordinateQuery } from "./coords";

describe("coordinates typed into the search bar", () => {
  test("four numbers are a box", () => {
    expect(parseCoordinateQuery("40.768,-4.022,40.798,-3.992")).toEqual({
      kind: "box",
      bbox: [40.768, -4.022, 40.798, -3.992],
    });
  });

  test("spaces, semicolons and swapped corners are accepted", () => {
    expect(parseCoordinateQuery(" 40.798 ; -3.992 ; 40.768 ; -4.022 ")?.bbox).toEqual([
      40.768, -4.022, 40.798, -3.992,
    ]);
    expect(parseCoordinateQuery("40.768, -4.022, 40.798, -3.992")?.kind).toBe("box");
  });

  test("two numbers are a point with a small box around it", () => {
    const q = parseCoordinateQuery("40.7833,-4.0067");
    expect(q?.kind).toBe("point");
    expect(q?.bbox[0]).toBeCloseTo(40.7833 - POINT_BOX_HALF_DEG, 5);
    expect(q?.bbox[3]).toBeCloseTo(-4.0067 + POINT_BOX_HALF_DEG, 5);
  });

  test("place names and malformed input fall through to the geocoder", () => {
    expect(parseCoordinateQuery("Navacerrada")).toBeNull();
    expect(parseCoordinateQuery("N-000 40")).toBeNull();
    expect(parseCoordinateQuery("40.7,-4.0,40.8")).toBeNull();
    expect(parseCoordinateQuery("")).toBeNull();
  });

  test("out-of-range or empty boxes are rejected", () => {
    expect(parseCoordinateQuery("95,-4,96,-3")).toBeNull();
    expect(parseCoordinateQuery("40,-200")).toBeNull();
    expect(parseCoordinateQuery("40.7,-4.0,40.7,-3.9")).toBeNull();
  });
});
