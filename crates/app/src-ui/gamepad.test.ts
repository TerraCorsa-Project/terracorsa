// SPDX-License-Identifier: AGPL-3.0-or-later

// Pure gamepad mapping: dead zone, calibration of a non-standard wheel, pedal ranges, button
// edges and the small set of actions the preview binds.

import { describe, expect, test } from "bun:test";
import {
  GAMEPAD_BUTTONS,
  actionForButtonIndex,
  applyDeadzone,
  applySensitivity,
  buildWheelCalibration,
  classifyGamepad,
  justPressed,
  nextCalibrationStep,
  normalizePedal,
  normalizeSteer,
  parseWheelCalibration,
  readPadInput,
  readStandardGamepad,
  readWheelGamepad,
  serializeWheelCalibration,
} from "./gamepad";
import type { GamepadLike, WheelCalibration } from "./gamepad";

function pad(overrides: Partial<GamepadLike> = {}): GamepadLike {
  return {
    id: "Generic Controller",
    index: 0,
    connected: true,
    mapping: "standard",
    axes: [0, 0, 0, 0],
    buttons: Array.from({ length: 10 }, () => ({ pressed: false, value: 0 })),
    ...overrides,
  };
}

const CALIBRATION: WheelCalibration = {
  steerAxis: 0,
  throttleAxis: 1,
  brakeAxis: 2,
  steerMin: -1,
  steerMax: 1,
  invertSteer: false,
  throttleRest: 0,
  throttleFull: 1,
  brakeRest: 0,
  brakeFull: 1,
  deadzone: 0.1,
  sensitivity: 1,
};

describe("dead zone and sensitivity", () => {
  test("the dead zone eats the centre but rescales the rest", () => {
    expect(applyDeadzone(0.05, 0.1)).toBe(0);
    expect(applyDeadzone(-0.1, 0.1)).toBe(0);
    expect(applyDeadzone(0.55, 0.1)).toBeCloseTo(0.5, 6);
    expect(applyDeadzone(-0.55, 0.1)).toBeCloseTo(-0.5, 6);
    expect(applyDeadzone(1, 0.1)).toBe(1);
  });

  test("sensitivity amplifies without leaving the -1..1 range", () => {
    expect(applySensitivity(0.5, 1.5)).toBeCloseTo(0.75, 6);
    expect(applySensitivity(0.9, 2)).toBe(1);
    expect(applySensitivity(-0.5, 0.5)).toBeCloseTo(-0.25, 6);
  });

  test("steering is centred and can be inverted", () => {
    expect(normalizeSteer(-1, -1, 1, false, 0, 1)).toBe(-1);
    expect(normalizeSteer(0, -1, 1, false, 0, 1)).toBe(0);
    expect(normalizeSteer(-1, -1, 1, true, 0, 1)).toBe(1);

    const offset = normalizeSteer(1, 0.2, 1, false, 0.1, 1.2);
    expect(offset).toBe(1);
  });

  test("a pedal maps rest to 0 and full travel to 1, both directions", () => {
    expect(normalizePedal(0, 0, 1)).toBe(0);
    expect(normalizePedal(0.5, 0, 1)).toBeCloseTo(0.5, 6);
    expect(normalizePedal(1, 0, 1)).toBe(1);
    expect(normalizePedal(1, 1, -1)).toBe(0);
    expect(normalizePedal(-1, 1, -1)).toBe(1);
    expect(normalizePedal(-0.5, 1, -1)).toBeCloseTo(0.75, 6);
  });
});

describe("wheel calibration", () => {
  test("finds the steering, throttle and brake axes from the calibration moves", () => {
    const result = buildWheelCalibration({
      baseline: [0, 0, 0, 0],
      steerLeft: [
        [-0.95, 0, 0, 0],
        [-1, 0, 0, 0],
      ],
      steerRight: [
        [0.9, 0, 0, 0],
        [1, 0, 0, 0],
      ],
      throttle: [
        [0, 0.85, 0, 0],
        [0, 0.9, 0, 0],
      ],
      brake: [
        [0, 0, 0.7, 0],
        [0, 0, 0.75, 0],
      ],
    });
    expect(result.ok).toBe(true);
    expect(result.calibration?.steerAxis).toBe(0);
    expect(result.calibration?.throttleAxis).toBe(1);
    expect(result.calibration?.brakeAxis).toBe(2);
    expect(result.calibration?.steerMin).toBe(-1);
    expect(result.calibration?.steerMax).toBe(1);
    expect(result.calibration?.throttleFull).toBeCloseTo(0.9, 6);
    expect(result.calibration?.brakeFull).toBeCloseTo(0.75, 6);
    expect(result.calibration?.invertSteer).toBe(false);
  });

  test("detects a wheel whose left side reports the positive end", () => {
    const result = buildWheelCalibration({
      baseline: [0, 0, 0, 0],
      steerLeft: [[1, 0, 0, 0]],
      steerRight: [[-1, 0, 0, 0]],
      throttle: [[0, 1, 0, 0]],
      brake: [[0, 0, 1, 0]],
    });
    expect(result.ok).toBe(true);
    expect(result.calibration?.invertSteer).toBe(true);
  });

  test("rejects a calibration with no movement", () => {
    const still = buildWheelCalibration({
      baseline: [0, 0, 0, 0],
      steerLeft: [[0, 0, 0, 0]],
      steerRight: [[0, 0, 0, 0]],
      throttle: [[0, 0, 0, 0]],
      brake: [[0, 0, 0, 0]],
    });
    expect(still.ok).toBe(false);
    expect(still.reason).toBe("no-movement");
  });

  test("rejects pedals sharing the steering axis", () => {
    const result = buildWheelCalibration({
      baseline: [0, 0, 0, 0],
      steerLeft: [[-1, 0, 0, 0]],
      steerRight: [[1, 0, 0, 0]],
      throttle: [[0.9, 0, 0, 0]],
      brake: [[0, 0.9, 0, 0]],
    });
    expect(result.ok).toBe(false);
    expect(result.reason).toBe("same-axis");
  });

  test("the wizard walks left, right, throttle, brake and then finishes", () => {
    expect(nextCalibrationStep("idle")).toBe("steer-left");
    expect(nextCalibrationStep("steer-left")).toBe("steer-right");
    expect(nextCalibrationStep("steer-right")).toBe("throttle");
    expect(nextCalibrationStep("throttle")).toBe("brake");
    expect(nextCalibrationStep("brake")).toBe("done");
  });

  test("a saved calibration survives a round trip and corrupt data is rejected", () => {
    const saved = parseWheelCalibration(serializeWheelCalibration(CALIBRATION));
    expect(saved).toEqual(CALIBRATION);
    expect(parseWheelCalibration("{not json")).toBeNull();
    expect(parseWheelCalibration(null)).toBeNull();
    expect(parseWheelCalibration(JSON.stringify({ steerAxis: 0 }))).toBeNull();
  });
});

describe("reading a standard gamepad", () => {
  test("left stick steers, right stick looks and the triggers drive", () => {
    const buttons = Array.from({ length: 10 }, () => ({ pressed: false, value: 0 }));
    buttons[GAMEPAD_BUTTONS.throttle] = { pressed: true, value: 1 };
    buttons[GAMEPAD_BUTTONS.brake] = { pressed: true, value: 0.25 };
    const input = readStandardGamepad(
      pad({
        axes: [0.55, 0, 0.2, -0.2],
        buttons,
      }),
      0.1,
      1
    );
    expect(input.steer).toBeCloseTo(0.5, 6);
    expect(input.throttle).toBe(1);
    expect(input.brake).toBe(0.25);
    // The look stick also has a dead zone, so a small deflection is attenuated.
    expect(input.lookX).toBeGreaterThan(0.02);
    expect(input.lookX).toBeLessThan(0.2);
    expect(input.lookY).toBeLessThan(-0.02);
    expect(input.lookY).toBeGreaterThan(-0.2);
  });

  test("a standard pad ignores a saved wheel calibration", () => {
    const input = readPadInput(
      pad({ mapping: "standard", axes: [1, 0, 0, 0], buttons: [] }),
      CALIBRATION
    );
    expect(input.steer).toBe(1);
  });

  test("a wheel that announces standard mapping still uses its own calibration", () => {
    const calibration = { ...CALIBRATION, deviceId: "Generic Controller" };
    const input = readPadInput(
      pad({
        id: "Generic Controller",
        mapping: "standard",
        axes: [0.5, 0.5, 0.5, 0],
        buttons: [],
      }),
      calibration
    );
    expect(input.steer).toBeCloseTo(0.444444, 5);
    expect(input.throttle).toBeCloseTo(0.5, 6);
    expect(classifyGamepad(pad({ mapping: "standard" }), calibration)).toBe("wheel");
  });
});

describe("reading a calibrated wheel", () => {
  test("steering and pedals use the calibrated axes", () => {
    const input = readWheelGamepad(
      pad({
        mapping: "",
        axes: [0.5, 0.5, 0.5, 0],
        buttons: [],
      }),
      CALIBRATION
    );
    expect(input.steer).toBeCloseTo(0.444444, 5);
    expect(input.throttle).toBeCloseTo(0.5, 6);
    expect(input.brake).toBeCloseTo(0.5, 6);
    expect(input.lookX).toBe(0);
    expect(input.lookY).toBe(0);
  });

  test("R1 raises and L1 lowers the camera, both together cancel", () => {
    const buttons = Array.from({ length: 10 }, () => ({ pressed: false, value: 0 }));
    buttons[GAMEPAD_BUTTONS.up] = { pressed: true, value: 1 };
    expect(readStandardGamepad(pad({ buttons })).rise).toBe(1);
    buttons[GAMEPAD_BUTTONS.down] = { pressed: true, value: 1 };
    expect(readStandardGamepad(pad({ buttons })).rise).toBe(0);
    buttons[GAMEPAD_BUTTONS.up] = { pressed: false, value: 0 };
    expect(readStandardGamepad(pad({ buttons })).rise).toBe(-1);
  });

  test("a non-standard wheel cannot drive until it is calibrated", () => {
    const input = readPadInput(pad({ mapping: "" }), null);
    expect(input).toEqual({ steer: 0, throttle: 0, brake: 0, lookX: 0, lookY: 0, rise: 0 });
  });

  test("devices are classified for the on-screen indicator", () => {
    expect(classifyGamepad(pad(), null)).toBe("gamepad");
    expect(classifyGamepad(pad({ mapping: "" }), CALIBRATION)).toBe("wheel");
    expect(classifyGamepad(pad({ mapping: "" }), null)).toBe("wheel-uncalibrated");
  });
});

describe("buttons and actions", () => {
  test("only the rising edge of a button fires", () => {
    const before = [false, false, true, false];
    const after = [false, true, true, false];
    expect(justPressed(before, after)).toEqual([1]);
    expect(justPressed(after, after)).toEqual([]);
  });

  test("Y toggles the street camera and B goes back to the aerial view", () => {
    expect(GAMEPAD_BUTTONS.changeMode).toBe(3);
    expect(GAMEPAD_BUTTONS.exit).toBe(1);
    expect(actionForButtonIndex(GAMEPAD_BUTTONS.changeMode)).toBe("toggle-street");
    expect(actionForButtonIndex(GAMEPAD_BUTTONS.exit)).toBe("back-aerial");
    // The old reset-the-car and pause buttons drove the in-game view; they do nothing now.
    expect(actionForButtonIndex(2)).toBeNull();
    expect(actionForButtonIndex(9)).toBeNull();
  });
});
