// SPDX-License-Identifier: AGPL-3.0-or-later

// Gamepad and steering-wheel input, kept free of the DOM so the mapping and the calibration
// wizard can be tested. The viewer polls `navigator.getGamepads()` and feeds the result here.

export interface GamepadButtonLike {
  pressed: boolean;
  value?: number;
}

/** The subset of `Gamepad` this app uses; `navigator.getGamepads()` fits it structurally. */
export interface GamepadLike {
  id: string;
  index?: number;
  connected?: boolean;
  mapping?: string;
  axes: ArrayLike<number>;
  buttons: ArrayLike<GamepadButtonLike>;
}

export interface PadInput {
  /** -1 left .. 1 right */
  steer: number;
  /** 0..1 */
  throttle: number;
  /** 0..1 */
  brake: number;
  /** -1..1 from the right stick */
  lookX: number;
  /** -1..1 from the right stick */
  lookY: number;
  /** -1 (down, L1) .. 1 (up, R1): camera height, like Q/E on the keyboard. */
  rise: number;
}

export const NEUTRAL_PAD_INPUT: PadInput = {
  steer: 0,
  throttle: 0,
  brake: 0,
  lookX: 0,
  lookY: 0,
  rise: 0,
};

/** Buttons of the `standard` mapping that the preview binds. */
export const GAMEPAD_BUTTONS = {
  /** Cross / A: not bound by default, kept as the natural "confirm" slot. */
  confirm: 0,
  /** Circle / B: back to the aerial view. */
  exit: 1,
  /** Triangle / Y: drop to the street, or climb back to the aerial view. */
  changeMode: 3,
  /** Left bumper (L1 / LB): lower the camera. */
  down: 4,
  /** Right bumper (R1 / RB): raise the camera. */
  up: 5,
  /** Left trigger. */
  brake: 6,
  /** Right trigger. */
  throttle: 7,
} as const;

export const GAMEPAD_DEADZONE = 0.1;
export const LOOK_DEADZONE = 0.15;
export const PEDAL_DEADZONE = 0.03;

export type GamepadAction = "toggle-street" | "back-aerial";

export function actionForButtonIndex(index: number): GamepadAction | null {
  if (index === GAMEPAD_BUTTONS.changeMode) return "toggle-street";
  if (index === GAMEPAD_BUTTONS.exit) return "back-aerial";
  return null;
}

export type WheelCalibration = {
  steerAxis: number;
  throttleAxis: number;
  brakeAxis: number;
  steerMin: number;
  steerMax: number;
  invertSteer: boolean;
  throttleRest: number;
  throttleFull: number;
  brakeRest: number;
  brakeFull: number;
  deadzone: number;
  sensitivity: number;
  /** `Gamepad.id` it was calibrated with, so it is not applied to another device. */
  deviceId?: string;
};

export type CalibrationStep = "idle" | "steer-left" | "steer-right" | "throttle" | "brake" | "done";

export interface CalibrationSamples {
  baseline: number[];
  steerLeft: number[][];
  steerRight: number[][];
  throttle: number[][];
  brake: number[][];
}

export interface WheelCalibrationResult {
  ok: boolean;
  calibration?: WheelCalibration;
  reason?: "no-movement" | "same-axis";
}

export const WHEEL_CALIBRATION_KEY = "terracorsa.wheel-calibration.v1";

export function nextCalibrationStep(step: CalibrationStep): CalibrationStep {
  switch (step) {
    case "idle":
      return "steer-left";
    case "steer-left":
      return "steer-right";
    case "steer-right":
      return "throttle";
    case "throttle":
      return "brake";
    case "brake":
      return "done";
    default:
      return "done";
  }
}

export function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

/** Removes a dead zone and rescales the remaining travel to the full 0..1 range. */
export function applyDeadzone(value: number, deadzone: number): number {
  const safe = clamp(Number.isFinite(value) ? value : 0, -1, 1);
  const zone = clamp(Number.isFinite(deadzone) ? deadzone : 0, 0, 0.95);
  const magnitude = Math.abs(safe);
  if (magnitude <= zone) return 0;
  return Math.sign(safe) * ((magnitude - zone) / (1 - zone));
}

/** Multiplies the value by sensitivity and clamps it, keeping the sign. */
export function applySensitivity(value: number, sensitivity: number): number {
  const safe = clamp(Number.isFinite(value) ? value : 0, -1, 1);
  const gain = clamp(Number.isFinite(sensitivity) ? sensitivity : 1, 0.1, 3);
  return clamp(safe * gain, -1, 1);
}

/** Raw steering axis to -1..1, honouring an inverted wheel and the configured dead zone. */
export function normalizeSteer(
  raw: number,
  min: number,
  max: number,
  invert: boolean,
  deadzone: number,
  sensitivity: number
): number {
  const center = (min + max) / 2;
  const half = Math.max(1e-6, Math.abs(max - min) / 2);
  let value = clamp(((Number.isFinite(raw) ? raw : center) - center) / half, -1, 1);
  if (invert) value = -value;
  return applySensitivity(applyDeadzone(value, deadzone), sensitivity);
}

/** Raw pedal axis to 0..1 between its rest position and its full-travel end. */
export function normalizePedal(raw: number, rest: number, full: number): number {
  const span = full - rest;
  if (Math.abs(span) < 1e-6 || !Number.isFinite(raw)) return 0;
  return clamp((raw - rest) / span, 0, 1);
}

function axisValue(axes: ArrayLike<number>, index: number): number {
  const value = axes[index];
  return Number.isFinite(value) ? value : 0;
}

function buttonValue(buttons: ArrayLike<GamepadButtonLike>, index: number): number {
  const button = buttons[index];
  if (!button) return 0;
  if (typeof button.value === "number" && Number.isFinite(button.value)) {
    return clamp(button.value, 0, 1);
  }
  return button.pressed ? 1 : 0;
}

export function readStandardGamepad(
  pad: GamepadLike,
  deadzone = GAMEPAD_DEADZONE,
  sensitivity = 1
): PadInput {
  return {
    steer: applySensitivity(
      applyDeadzone(axisValue(pad.axes, 0), deadzone),
      sensitivity
    ),
    throttle: buttonValue(pad.buttons, GAMEPAD_BUTTONS.throttle),
    brake: buttonValue(pad.buttons, GAMEPAD_BUTTONS.brake),
    lookX: applyDeadzone(axisValue(pad.axes, 2), LOOK_DEADZONE),
    lookY: applyDeadzone(axisValue(pad.axes, 3), LOOK_DEADZONE),
    rise:
      buttonValue(pad.buttons, GAMEPAD_BUTTONS.up) -
      buttonValue(pad.buttons, GAMEPAD_BUTTONS.down),
  };
}

export function readWheelGamepad(pad: GamepadLike, calibration: WheelCalibration): PadInput {
  const throttle = normalizePedal(
    axisValue(pad.axes, calibration.throttleAxis),
    calibration.throttleRest,
    calibration.throttleFull
  );
  const brake = normalizePedal(
    axisValue(pad.axes, calibration.brakeAxis),
    calibration.brakeRest,
    calibration.brakeFull
  );
  return {
    steer: normalizeSteer(
      axisValue(pad.axes, calibration.steerAxis),
      calibration.steerMin,
      calibration.steerMax,
      calibration.invertSteer,
      calibration.deadzone,
      calibration.sensitivity
    ),
    throttle: throttle > PEDAL_DEADZONE ? throttle : 0,
    brake: brake > PEDAL_DEADZONE ? brake : 0,
    // A wheel usually has no right stick; leave the look to the mouse instead of reusing the
    // steering or throttle axes.
    lookX: 0,
    lookY: 0,
    rise: 0,
  };
}

/** Picks the calibrated wheel when it belongs to this pad, standard mapping otherwise. */
export function readPadInput(
  pad: GamepadLike,
  calibration: WheelCalibration | null,
  deadzone = GAMEPAD_DEADZONE,
  sensitivity = 1
): PadInput {
  const calibratedForThisPad =
    calibration !== null &&
    (pad.mapping !== "standard" || calibration.deviceId === pad.id);
  if (calibratedForThisPad) {
    return readWheelGamepad(pad, calibration);
  }
  if (pad.mapping === "standard") {
    return readStandardGamepad(pad, deadzone, sensitivity);
  }
  return { ...NEUTRAL_PAD_INPUT };
}

export type GamepadKind = "gamepad" | "wheel" | "wheel-uncalibrated";

export function classifyGamepad(
  pad: GamepadLike,
  calibration: WheelCalibration | null
): GamepadKind {
  if (
    calibration &&
    (pad.mapping !== "standard" || calibration.deviceId === pad.id)
  ) {
    return "wheel";
  }
  return pad.mapping === "standard" ? "gamepad" : "wheel-uncalibrated";
}

export function buttonStates(pad: GamepadLike, threshold = 0.5): boolean[] {
  const states: boolean[] = [];
  for (let i = 0; i < pad.buttons.length; i++) {
    states.push(buttonValue(pad.buttons, i) >= threshold);
  }
  return states;
}

/** Indices that went from released to pressed between two polls. */
export function justPressed(previous: boolean[], current: boolean[]): number[] {
  const indices: number[] = [];
  const length = Math.min(previous.length, current.length);
  for (let i = 0; i < length; i++) {
    if (current[i] && !previous[i]) indices.push(i);
  }
  return indices;
}

function axisRange(samples: number[][], axis: number): number {
  let min = Infinity;
  let max = -Infinity;
  for (const sample of samples) {
    const value = sample[axis];
    if (!Number.isFinite(value)) continue;
    min = Math.min(min, value);
    max = Math.max(max, value);
  }
  return Number.isFinite(min) ? max - min : 0;
}

function strongestAxis(
  samples: number[][],
  exclude: number[] = []
): { axis: number; range: number } | null {
  let axisCount = 0;
  for (const sample of samples) axisCount = Math.max(axisCount, sample.length);
  let best: { axis: number; range: number } | null = null;
  for (let axis = 0; axis < axisCount; axis++) {
    if (exclude.includes(axis)) continue;
    const range = axisRange(samples, axis);
    if (!best || range > best.range) best = { axis, range };
  }
  return best;
}

function meanAt(samples: number[][], axis: number): number {
  let total = 0;
  let count = 0;
  for (const sample of samples) {
    const value = sample[axis];
    if (!Number.isFinite(value)) continue;
    total += value;
    count += 1;
  }
  return count ? total / count : 0;
}

function extremeFromRest(samples: number[][], axis: number, rest: number): number {
  let extreme = rest;
  let distance = 0;
  for (const sample of samples) {
    const value = sample[axis];
    if (!Number.isFinite(value)) continue;
    const candidate = Math.abs(value - rest);
    if (candidate > distance) {
      distance = candidate;
      extreme = value;
    }
  }
  return extreme;
}

/**
 * Builds a wheel calibration from the samples of each wizard step. The wizard asks for left lock,
 * right lock, full throttle and full brake in that order; each step stores the axis snapshots
 * while the control is held.
 */
export function buildWheelCalibration(samples: CalibrationSamples): WheelCalibrationResult {
  const steerSamples = [
    samples.baseline,
    ...samples.steerLeft,
    ...samples.steerRight,
  ];
  const steerPick = strongestAxis(steerSamples);
  if (!steerPick || steerPick.range < 0.2) {
    return { ok: false, reason: "no-movement" };
  }
  const steerAxis = steerPick.axis;
  const steerMin = Math.min(...steerSamples.map((s) => s[steerAxis] ?? 0));
  const steerMax = Math.max(...steerSamples.map((s) => s[steerAxis] ?? 0));
  const invertSteer = meanAt(samples.steerLeft, steerAxis) > meanAt(samples.steerRight, steerAxis);

  const throttleSamples = [samples.baseline, ...samples.throttle];
  const throttlePick = strongestAxis(throttleSamples, [steerAxis]);
  if (!throttlePick || throttlePick.range < 0.2) {
    return {
      ok: false,
      reason: axisRange(throttleSamples, steerAxis) >= 0.2 ? "same-axis" : "no-movement",
    };
  }
  const throttleAxis = throttlePick.axis;

  const brakeSamples = [samples.baseline, ...samples.brake];
  const brakePick = strongestAxis(brakeSamples, [steerAxis, throttleAxis]);
  if (!brakePick || brakePick.range < 0.2) {
    const shared =
      axisRange(brakeSamples, steerAxis) >= 0.2 || axisRange(brakeSamples, throttleAxis) >= 0.2;
    return { ok: false, reason: shared ? "same-axis" : "no-movement" };
  }
  const brakeAxis = brakePick.axis;

  const rest = (axis: number): number => {
    const value = samples.baseline[axis];
    return Number.isFinite(value) ? value : 0;
  };

  return {
    ok: true,
    calibration: {
      steerAxis,
      throttleAxis,
      brakeAxis,
      steerMin,
      steerMax,
      invertSteer,
      throttleRest: rest(throttleAxis),
      throttleFull: extremeFromRest(samples.throttle, throttleAxis, rest(throttleAxis)),
      brakeRest: rest(brakeAxis),
      brakeFull: extremeFromRest(samples.brake, brakeAxis, rest(brakeAxis)),
      deadzone: GAMEPAD_DEADZONE,
      sensitivity: 1,
    },
  };
}

/** Serialises only the numbers, so a corrupted localStorage entry cannot break the viewer. */
export function serializeWheelCalibration(calibration: WheelCalibration): string {
  return JSON.stringify(calibration);
}

const CALIBRATION_NUMBER_FIELDS: Array<keyof WheelCalibration> = [
  "steerAxis",
  "throttleAxis",
  "brakeAxis",
  "steerMin",
  "steerMax",
  "throttleRest",
  "throttleFull",
  "brakeRest",
  "brakeFull",
  "deadzone",
  "sensitivity",
];

export function parseWheelCalibration(raw: string | null): WheelCalibration | null {
  if (!raw) return null;
  let parsed: unknown;
  try {
    parsed = JSON.parse(raw);
  } catch {
    return null;
  }
  if (!parsed || typeof parsed !== "object") return null;
  const record = parsed as Record<string, unknown>;
  const calibration: Partial<WheelCalibration> = {};
  for (const field of CALIBRATION_NUMBER_FIELDS) {
    const value = record[field];
    if (typeof value !== "number" || !Number.isFinite(value)) return null;
    (calibration as Record<string, number>)[field] = value;
  }
  if (typeof record.invertSteer !== "boolean") return null;
  calibration.invertSteer = record.invertSteer;
  if (record.deviceId !== undefined) {
    if (typeof record.deviceId !== "string") return null;
    calibration.deviceId = record.deviceId;
  }
  for (const axis of ["steerAxis", "throttleAxis", "brakeAxis"] as const) {
    const value = calibration[axis] as number;
    if (value < 0 || !Number.isInteger(value)) return null;
  }
  calibration.deadzone = clamp(calibration.deadzone as number, 0, 0.95);
  calibration.sensitivity = clamp(calibration.sensitivity as number, 0.1, 3);
  return calibration as WheelCalibration;
}
