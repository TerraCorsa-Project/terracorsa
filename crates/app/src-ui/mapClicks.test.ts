// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { createRouteClickGate, mapClickIntent } from "./mapClicks";
import type { ClickScheduler, MapClickContext } from "./mapClicks";
import type { LatLon } from "./types";

const PLAIN: MapClickContext = {
  contextMenuOpen: false,
  pointDragJustEnded: false,
  shiftKey: false,
  tool: "route",
  streetViewPin: false,
  button: 0,
};

function click(overrides: Partial<MapClickContext>): MapClickContext {
  return { ...PLAIN, ...overrides };
}

/** Timers the test fires by hand: no waiting and nothing left running. */
function fakeScheduler(): {
  scheduler: ClickScheduler;
  runAll: () => void;
  runNext: () => void;
  waiting: () => number;
} {
  let nextId = 1;
  const timers = new Map<number, () => void>();
  return {
    scheduler: {
      setTimeout(handler: () => void): number {
        const id = nextId;
        nextId += 1;
        timers.set(id, handler);
        return id;
      },
      clearTimeout(id: number): void {
        timers.delete(id);
      },
    },
    runAll(): void {
      const pending = [...timers.values()];
      timers.clear();
      for (const handler of pending) handler();
    },
    runNext(): void {
      const first = [...timers.entries()][0];
      if (!first) return;
      timers.delete(first[0]);
      first[1]();
    },
    waiting(): number {
      return timers.size;
    },
  };
}

describe("qué hace un clic en el mapa", () => {
  test("el clic que cierra el menú contextual no pone ningún punto", () => {
    expect(mapClickIntent(click({ contextMenuOpen: true }))).toBe("close-menu");
    // Ni siquiera cuando el clic venía con Shift o con la herramienta de caja.
    expect(mapClickIntent(click({ contextMenuOpen: true, shiftKey: true }))).toBe("close-menu");
    expect(mapClickIntent(click({ contextMenuOpen: true, tool: "center" }))).toBe("close-menu");
  });

  test("en modo ruta, un clic con el botón izquierdo pone un punto", () => {
    expect(mapClickIntent(PLAIN)).toBe("place-point");
  });

  test("el clic de la rueda no pone ningún punto", () => {
    expect(mapClickIntent(click({ button: 1 }))).toBe("ignore");
    expect(mapClickIntent(click({ button: 2 }))).toBe("ignore");
  });

  test("las demás herramientas siguen mandando", () => {
    expect(mapClickIntent(click({ tool: "center" }))).toBe("center-box");
    expect(mapClickIntent(click({ tool: "streetview" }))).toBe("street-view");
    expect(mapClickIntent(click({ streetViewPin: true }))).toBe("street-view");
    expect(mapClickIntent(click({ shiftKey: true }))).toBe("ignore");
    expect(mapClickIntent(click({ tool: "draw-bbox" }))).toBe("ignore");
  });

  test("el clic que suelta un punto arrastrado no pone otro punto", () => {
    expect(mapClickIntent(click({ pointDragJustEnded: true }))).toBe("ignore");
  });
});

describe("un punto por clic, nunca dos por doble clic", () => {
  test("el clic simple pone el punto al pasar la espera", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    expect(placed.length).toBe(0);
    expect(fake.waiting()).toBe(1);

    fake.runAll();
    expect(placed).toEqual([[40, -1]]);
  });

  test("el doble clic no pone ningún punto", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    gate.single(40, -1);
    gate.double(40, -1);
    fake.runAll();

    expect(placed).toEqual([]);
    expect(fake.waiting()).toBe(0);
  });

  test("el doble clic cancela también el punto del primer clic", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    gate.double(40, -1);
    fake.runAll();

    expect(placed).toEqual([]);
  });

  test("dos clics rápidos en sitios distintos ponen dos puntos", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    gate.single(40.01, -1);
    gate.double(40, -1);
    fake.runAll();

    expect(placed).toEqual([[40.01, -1]]);
  });

  test("el punto que aterriza no se lleva por delante el clic que venía detrás", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    gate.single(40.01, -1);
    fake.runNext();
    fake.runAll();

    expect(placed).toEqual([
      [40, -1],
      [40.01, -1],
    ]);
  });

  test("cambiar de herramienta tira el punto que esperaba", () => {
    const placed: LatLon[] = [];
    const fake = fakeScheduler();
    const gate = createRouteClickGate((lat, lon) => placed.push([lat, lon]), fake.scheduler, 250);

    gate.single(40, -1);
    gate.cancel();
    fake.runAll();

    expect(placed).toEqual([]);
  });
});
