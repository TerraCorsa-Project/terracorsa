// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import {
  addPoint,
  deletePoint,
  emptyHistory,
  insertPointAfter,
  insertionIndexAt,
  movePoint,
  redoEdit,
  recordEdit,
  routeNeedsSnap,
  undoEdit,
} from "./routePoints";
import type { LatLon } from "./types";

const ROUTE: LatLon[] = [
  [40.0, -4.0],
  [40.01, -4.0],
  [40.02, -4.0],
];

describe("la lista de puntos", () => {
  test("añadir deja el punto al final y no toca la lista original", () => {
    const next = addPoint(ROUTE, [40.03, -4.0]);
    expect(next.length).toBe(4);
    expect(next[3]).toEqual([40.03, -4.0]);
    expect(ROUTE.length).toBe(3);
  });

  test("mover cambia un punto de sitio sin cambiar el orden de la ruta", () => {
    const next = movePoint(ROUTE, 1, [40.015, -3.99]);
    expect(next).toEqual([
      [40.0, -4.0],
      [40.015, -3.99],
      [40.02, -4.0],
    ]);
    expect(ROUTE[1]).toEqual([40.01, -4.0]);
  });

  test("borrar quita solo ese punto", () => {
    expect(deletePoint(ROUTE, 1)).toEqual([
      [40.0, -4.0],
      [40.02, -4.0],
    ]);
    expect(deletePoint(ROUTE, 7)).toEqual(ROUTE);
  });

  test("insertar entre el 2 y el 3 deja el nuevo en la posición 3", () => {
    const next = insertPointAfter(ROUTE, 1, [40.015, -4.005]);
    expect(next.length).toBe(4);
    expect(next[2]).toEqual([40.015, -4.005]);
    expect(next[3]).toEqual([40.02, -4.0]);
  });

  test("un clic sobre un tramo dice en qué hueco cae", () => {
    // Sobre la mitad del tramo entre el punto 2 y el 3: se inserta en la posición 3.
    expect(insertionIndexAt(ROUTE, [40.015, -4.0], [])).toBe(2);
    // Sobre el tramo entre el 1 y el 2.
    expect(insertionIndexAt(ROUTE, [40.005, -4.0], [])).toBe(1);
    // Con un solo punto no hay tramo: el nuevo va al final.
    expect(insertionIndexAt([[40.0, -4.0]], [40.0, -4.0], [])).toBe(1);
  });

  test("el clic sobre un tramo también acierta con la ruta ya ajustada", () => {
    const snapped: LatLon[] = [
      [40.0, -4.0],
      [40.005, -4.002],
      [40.01, -4.0],
      [40.015, -3.998],
      [40.02, -4.0],
    ];
    expect(insertionIndexAt(ROUTE, [40.015, -3.998], snapped)).toBe(2);
    expect(insertionIndexAt(ROUTE, [40.005, -4.002], snapped)).toBe(1);
  });
});

describe("deshacer y rehacer", () => {
  const first: LatLon[] = [[40.0, -4.0]];
  const second: LatLon[] = [
    [40.0, -4.0],
    [40.01, -4.0],
  ];

  test("deshacer vuelve al estado anterior y rehacer lo recupera exacto", () => {
    const recorded = recordEdit(emptyHistory<LatLon[]>(), first);
    const undone = undoEdit(recorded, second);
    expect(undone === null).toBeFalse();
    expect(undone!.state).toEqual(first);
    expect(undone!.history.future).toEqual([second]);

    const redone = redoEdit(undone!.history, second);
    expect(redone === null).toBeFalse();
    expect(redone!.state).toEqual(second);
    expect(redone!.history.future).toEqual([]);
  });

  test("una acción nueva vacía la pila de rehacer", () => {
    const recorded = recordEdit(emptyHistory<LatLon[]>(), first);
    const undone = undoEdit(recorded, second)!;
    const afterNewAction = recordEdit(undone.history, undone.state);
    expect(redoEdit(afterNewAction, [...first, [40.02, -4.0]])).toBeNull();
  });

  test("sin nada que deshacer ni rehacer no se inventa un estado", () => {
    expect(undoEdit(emptyHistory<LatLon[]>(), first)).toBeNull();
    expect(redoEdit(emptyHistory<LatLon[]>(), first)).toBeNull();
  });
});

describe("cuándo la ruta pide un ajuste", () => {
  test("restaurar una ruta guardada de un tramo pide ajuste", () => {
    expect(routeNeedsSnap("rally", ROUTE)).toBeTrue();
    expect(routeNeedsSnap("circuit", ROUTE)).toBeTrue();
  });

  test("sin puntos o en free roam no hay nada que ajustar", () => {
    expect(routeNeedsSnap("rally", [])).toBeFalse();
    expect(routeNeedsSnap("freeroam", ROUTE)).toBeFalse();
  });
});
