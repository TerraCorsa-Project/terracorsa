// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { cardSlug, suggestionForField } from "./cardName";

describe("card name suggestion", () => {
  test("fills an empty field with the suggested name", () => {
    expect(suggestionForField("", "N-000 · Pueblo A – Pueblo B", false)).toBe(
      "N-000 · Pueblo A – Pueblo B"
    );
  });

  test("never overwrites a name the user has written", () => {
    expect(suggestionForField("Mi tramo", "N-000 · Pueblo A – Pueblo B", false)).toBeNull();
    expect(suggestionForField("  Mi tramo  ", "N-000 · Pueblo A – Pueblo B", false)).toBeNull();
  });

  test("writes it when the user asks for it, even over their own name", () => {
    expect(suggestionForField("Mi tramo", "N-000 · Pueblo A – Pueblo B", true)).toBe(
      "N-000 · Pueblo A – Pueblo B"
    );
  });

  test("has nothing to offer without a suggestion", () => {
    expect(suggestionForField("", null, true)).toBeNull();
    expect(suggestionForField("", "   ", false)).toBeNull();
  });
});

describe("track folder slug", () => {
  test("turns a suggested name into a clean folder name", () => {
    expect(cardSlug("N-000 · Pueblo A – Pueblo B", "terracorsa_track")).toBe(
      "n_000_pueblo_a_pueblo_b"
    );
  });

  test("keeps a name that was already a slug", () => {
    expect(cardSlug("tramo_de_montana", "terracorsa_track")).toBe("tramo_de_montana");
    expect(cardSlug("Tramo Norte", "terracorsa_track")).toBe("tramo_norte");
  });

  test("falls back when there is nothing left to use", () => {
    expect(cardSlug("", "terracorsa_track")).toBe("terracorsa_track");
    expect(cardSlug("···", "terracorsa_track")).toBe("terracorsa_track");
  });
});
