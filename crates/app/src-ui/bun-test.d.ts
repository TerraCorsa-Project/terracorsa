// SPDX-License-Identifier: AGPL-3.0-or-later

// Types for the handful of `bun:test` calls the interface tests use, so `tsc --noEmit` keeps
// checking them without pulling the Bun type package into the desktop app's dependencies.

declare module "bun:test" {
  export function describe(name: string, fn: () => void): void;
  export function test(name: string, fn: () => void): void;

  export interface Matchers {
    toBe(expected: unknown): void;
    toEqual(expected: unknown): void;
    toBeNull(): void;
    toBeTrue(): void;
    toBeFalse(): void;
    toBeCloseTo(expected: number, precision?: number): void;
    toBeGreaterThan(expected: number): void;
    toBeGreaterThanOrEqual(expected: number): void;
    toBeLessThan(expected: number): void;
    toBeLessThanOrEqual(expected: number): void;
    toContain(expected: unknown): void;
    toMatch(expected: string | RegExp): void;
  }

  export function expect(value: unknown): Matchers;
}

// The existing interface tests rely on Bun's globals; declare them so `tsc --noEmit` checks the
// same files Bun runs.
declare function describe(name: string, fn: () => void): void;
declare function test(name: string, fn: () => void): void;
declare function expect(value: unknown): import("bun:test").Matchers;

// Some interface tests read `ui/index.html` and the sources to pin what they offer; these are the
// only filesystem calls the suite needs, so only that bit of `node:fs` is declared.
declare module "node:fs" {
  export function readdirSync(path: URL | string): string[];
  export function readFileSync(path: URL | string, encoding: "utf8"): string;
}
