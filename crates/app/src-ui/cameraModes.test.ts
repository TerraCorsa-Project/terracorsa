// SPDX-License-Identifier: AGPL-3.0-or-later

// Camera states of the single 3D view and the render budget each one gets. The street budget is
// the one that has to keep the frame cheap: no shadow pass, a smaller buffer and a much shorter
// draw distance.

import { describe, expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import {
  CAMERA_MODES,
  MAX_TEXTURE_UPLOADS_PER_FRAME,
  TextureUploadQueue,
  isCameraModeEnabled,
  nextCameraMode,
  renderProfileForMode,
  resolveCameraMode,
} from "./cameraModes";
import { roadNameAtPosition, routeProgress } from "./routeProgress";
import { aerialFogDensity } from "./sky";
import { createStreetCamera, stepStreetCamera } from "./streetCamera";
import type { PreviewRoadLine, PreviewSplinePoint } from "./types";
import type { CameraMode } from "./types";
import { writeFirstPersonQuaternion, writeOrbitCameraPose } from "./viewerInput";

describe("camera state cycle", () => {
  test("the gamepad button walks from the aerial orbit to the street and back", () => {
    expect(nextCameraMode("aerial")).toBe("street");
    expect(nextCameraMode("street")).toBe("aerial");
    expect(nextCameraMode("street", -1)).toBe("aerial");
  });

  test("there are only two camera states and the in-game one is gone", () => {
    expect(CAMERA_MODES).toEqual(["aerial", "street"]);
    expect(CAMERA_MODES.includes("ingame" as CameraMode)).toBe(false);
    expect(isCameraModeEnabled("aerial")).toBe(true);
    expect(isCameraModeEnabled("street")).toBe(true);
    expect(isCameraModeEnabled("ingame" as CameraMode)).toBe(false);
    expect(resolveCameraMode("street")).toBe("street");
  });

  test("the interface no longer offers the in-game view in any button or text", () => {
    const html = readFileSync(new URL("../ui/index.html", import.meta.url), "utf8");
    expect(html.includes("ingame")).toBe(false);
    expect(html.includes('data-cam="orbital"')).toBe(false);
    expect(html.includes('data-cam="streetview"')).toBe(false);
    expect(html.includes("btn-play-drive")).toBe(false);
    expect(html.includes("drive-progress")).toBe(false);
  });
});

describe("render profile per camera state", () => {
  test("the street camera drops the shadow pass, the buffer and the far plane", () => {
    const aerial = renderProfileForMode("aerial", 1);
    const street = renderProfileForMode("street", 1);
    expect(street.shadows).toBe(false);
    expect(aerial.shadows).toBe(true);
    expect(street.pixelRatio).toBeLessThan(aerial.pixelRatio);
    expect(street.cameraFar).toBeLessThan(aerial.cameraFar / 4);
    expect(street.fogDensity).toBeGreaterThan(aerial.fogDensity);
  });

  test("a high-DPI screen is capped harder at street level", () => {
    const street = renderProfileForMode("street", 2);
    const aerial = renderProfileForMode("aerial", 2);
    expect(street.pixelRatio).toBeLessThanOrEqual(0.8);
    expect(aerial.pixelRatio).toBe(2);
  });

  test("a broken devicePixelRatio falls back to 1", () => {
    expect(renderProfileForMode("aerial", 0).pixelRatio).toBe(1);
    expect(renderProfileForMode("aerial", Number.NaN).pixelRatio).toBe(1);
  });
});

describe("staggered texture upload queue", () => {
  test("spreads 300 textures across frames instead of stalling one frame", () => {
    const queue = new TextureUploadQueue<number>();
    const applied: number[] = [];
    for (let i = 0; i < 300; i++) {
      queue.enqueue({
        sceneId: 1,
        texture: i,
        priority: 300 - i,
        apply: () => applied.push(i),
      });
    }

    const uploaded: number[] = [];
    let frames = 0;
    while (queue.size > 0) {
      const count = queue.drainFrame((tex) => uploaded.push(tex), () => 0);
      expect(count).toBeGreaterThan(0);
      expect(count).toBeLessThanOrEqual(MAX_TEXTURE_UPLOADS_PER_FRAME);
      frames += 1;
    }

    expect(frames).toBe(Math.ceil(300 / MAX_TEXTURE_UPLOADS_PER_FRAME));
    expect(uploaded.length).toBe(300);
    expect(applied.length).toBe(300);
    // Highest priority (lowest numeric value = texture 299) went first.
    expect(uploaded[0]).toBe(299);
  });

  test("stops early when the frame millisecond budget is spent and drops stale scenes", () => {
    const queue = new TextureUploadQueue<string>();
    queue.enqueue({ sceneId: 1, texture: "old", apply: () => {} });
    queue.enqueue({ sceneId: 2, texture: "a", apply: () => {} });
    queue.enqueue({ sceneId: 2, texture: "b", apply: () => {} });
    queue.enqueue({ sceneId: 2, texture: "c", apply: () => {} });
    queue.clear(2);
    expect(queue.size).toBe(3);

    let clock = 0;
    const uploaded = queue.drainFrame(
      () => {
        clock += 5;
      },
      () => clock,
      3,
      4
    );
    expect(uploaded).toBe(1);
    expect(queue.size).toBe(2);
  });

  test("synthetic 600-frame viewer loop stays well under 1 ms per frame on a 22 km stage", () => {
    const spline: PreviewSplinePoint[] = [];
    for (let i = 0; i < 2000; i++) {
      spline.push({
        pos: [i * 11, Math.sin(i * 0.02) * 30, Math.cos(i * 0.015) * 40],
        dir: [1, 0, 0],
        normal: [0, 1, 0],
        width_left: 3.5,
        width_right: 3.5,
        distance: i * 11,
        ideal_speed: 75,
      });
    }
    const roads: PreviewRoadLine[] = [];
    for (let i = 0; i < 450; i++) {
      roads.push({
        id: i + 1,
        name: i % 3 === 0 ? "R-211" : `Calle ${i}`,
        width_m: 6,
        is_main_route: i < 150,
        points: [
          [i * 45, 0, 0],
          [i * 45 + 45, 0, 0],
        ],
      });
    }

    const queue = new TextureUploadQueue<number>();
    for (let i = 0; i < 300; i++) {
      queue.enqueue({ sceneId: 1, texture: i, priority: i, apply: () => {} });
    }

    const outPos = { x: 0, y: 0, z: 0 };
    const outQuat = { x: 0, y: 0, z: 0, w: 1 };
    // Walking straight along +X, like the route above.
    const cam = createStreetCamera(0, 0, 0, -Math.PI / 2);
    let hint = 0;
    let maxFrameMs = 0;
    const totalStart = performance.now();

    for (let frame = 0; frame < 600; frame++) {
      const t0 = performance.now();
      writeOrbitCameraPose(0, 100, 0, frame * 0.01, 0.35, 1200, outPos, outQuat);
      aerialFogDensity(outPos.y, 0.00022);
      stepStreetCamera(
        cam,
        { forward: 1, strafe: 0, rise: 0.2, speedMult: 1, sprint: false },
        1 / 60,
        () => 0
      );
      writeFirstPersonQuaternion(frame * 0.005, frame * 0.004, outQuat);
      // Sample local route search and road name every 8th frame (matching HUD 120 ms cadence).
      if (frame % 8 === 0) {
        const local = routeProgress(spline, [cam.x, 0, cam.z], hint);
        hint = local.distanceM;
        roadNameAtPosition(roads, [cam.x, 0, cam.z], true);
        expect(local.percent).toBeGreaterThanOrEqual(0);
      }
      queue.drainFrame(() => {}, () => 0);
      const frameMs = performance.now() - t0;
      if (frameMs > maxFrameMs) maxFrameMs = frameMs;
    }

    const totalMs = performance.now() - totalStart;
    const avgMs = totalMs / 600;
    expect(queue.size).toBe(0);
    expect(cam.x).toBeGreaterThan(200);
    expect(avgMs).toBeLessThan(1.0);
    expect(maxFrameMs).toBeLessThan(15.0);
  });
});
