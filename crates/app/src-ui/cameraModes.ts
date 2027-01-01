// SPDX-License-Identifier: AGPL-3.0-or-later

// Camera states of the single 3D view and the render budget for each. Keeping the numbers here
// (instead of scattered through the viewer) makes them testable and gives the street camera a
// budget that can actually hold 60 fps on a mid-range GPU: one less full-scene shadow pass and a
// much smaller colour buffer.

import type { CameraMode } from "./types";

/** The aerial orbit ("Aérea") and the street camera "Caer aquí" drops you into. */
export const CAMERA_MODES: CameraMode[] = ["aerial", "street"];

/** True when `mode` is present in `CAMERA_MODES` (removing an entry disables it cleanly). */
export function isCameraModeEnabled(mode: CameraMode): boolean {
  return CAMERA_MODES.includes(mode);
}

/** Falls back to the first enabled mode when `mode` is no longer in `CAMERA_MODES`. */
export function resolveCameraMode(mode: CameraMode): CameraMode {
  return isCameraModeEnabled(mode) ? mode : (CAMERA_MODES[0] ?? "aerial");
}

/** Next mode in the cycle, or the previous one with `step = -1`. */
export function nextCameraMode(mode: CameraMode, step: 1 | -1 = 1): CameraMode {
  const index = CAMERA_MODES.indexOf(mode);
  const base = index < 0 ? 0 : index;
  const length = CAMERA_MODES.length;
  return CAMERA_MODES[(((base + step) % length) + length) % length];
}

export interface ModeRenderProfile {
  /** Camera far plane in metres; nearer geometry is clipped away by the fog. */
  cameraFar: number;
  shadows: boolean;
  /** Buffer size relative to the CSS canvas. Above 1 it supersamples. */
  pixelRatio: number;
  /** Exponential fog density matched to the far plane so the cut is not visible. */
  fogDensity: number;
}

/**
 * At street level the view renders at 0.7x on a 1x screen and never above 1x, drops the shadow map
 * and keeps the far plane at 900 m. The aerial view keeps the previous limits.
 */
export function renderProfileForMode(
  mode: CameraMode,
  devicePixelRatio = 1
): ModeRenderProfile {
  const dpr =
    Number.isFinite(devicePixelRatio) && devicePixelRatio > 0 ? devicePixelRatio : 1;
  if (mode === "street") {
    return {
      cameraFar: 900,
      shadows: false,
      pixelRatio: Math.min(dpr, 1) * 0.7,
      fogDensity: 0.0012,
    };
  }
  return {
    cameraFar: 16000,
    shadows: true,
    pixelRatio: Math.min(dpr, 2),
    fogDensity: 0.00022,
  };
}

export const MAX_TEXTURE_UPLOADS_PER_FRAME = 3;
export const TEXTURE_UPLOAD_BUDGET_MS = 4.0;

export interface PendingTextureUpload<T = unknown> {
  sceneId: number;
  texture: T;
  apply: () => void;
  /** Lower values upload sooner (e.g. squared distance from camera or 0 for base materials). */
  priority?: number;
}

/**
 * Spreads GPU texture uploads across frames so entering a new sector or loading hundreds of ortho
 * tiles never stalls a single render frame.
 */
export class TextureUploadQueue<T = unknown> {
  private items: Array<PendingTextureUpload<T>> = [];

  get size(): number {
    return this.items.length;
  }

  enqueue(item: PendingTextureUpload<T>): void {
    this.items.push(item);
  }

  /** Drops queued uploads, optionally only those not matching `keepSceneId`. */
  clear(keepSceneId?: number): void {
    if (keepSceneId === undefined) {
      this.items.length = 0;
      return;
    }
    this.items = this.items.filter((item) => item.sceneId === keepSceneId);
  }

  /**
   * Commits up to `maxCount` textures within `budgetMs`, returning how many were uploaded.
   * Always uploads at least one texture when the queue is non-empty so progress never stalls.
   */
  drainFrame(
    uploadFn: (texture: T) => void,
    nowFn: () => number = () => performance.now(),
    maxCount = MAX_TEXTURE_UPLOADS_PER_FRAME,
    budgetMs = TEXTURE_UPLOAD_BUDGET_MS
  ): number {
    if (this.items.length === 0 || maxCount <= 0) return 0;
    const start = nowFn();
    let uploaded = 0;
    while (this.items.length > 0 && uploaded < maxCount) {
      if (uploaded > 0 && nowFn() - start >= budgetMs) break;
      let bestIdx = 0;
      let bestPriority = this.items[0].priority ?? 0;
      for (let i = 1; i < this.items.length; i++) {
        const p = this.items[i].priority ?? 0;
        if (p < bestPriority) {
          bestPriority = p;
          bestIdx = i;
        }
      }
      const next = this.items[bestIdx];
      // Swap-remove keeps queue draining O(1) per pop without array shifting.
      const last = this.items.pop()!;
      if (bestIdx < this.items.length) {
        this.items[bestIdx] = last;
      }
      uploadFn(next.texture);
      next.apply();
      uploaded += 1;
    }
    return uploaded;
  }
}
