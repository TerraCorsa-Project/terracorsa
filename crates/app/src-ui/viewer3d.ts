// SPDX-License-Identifier: AGPL-3.0-or-later

import * as THREE from "three";

import { apiFetch } from "./api";
import {
  CAMERA_CONE_INTERVAL_MS,
  cameraCone,
  coneOrigin,
  type CameraConeFrame,
} from "./cameraCone";
import {
  TextureUploadQueue,
  nextCameraMode,
  renderProfileForMode,
  resolveCameraMode,
} from "./cameraModes";
import { closeAllDropdowns, hideContextMenu } from "./dropdowns";
import {
  GAMEPAD_DEADZONE,
  NEUTRAL_PAD_INPUT,
  WHEEL_CALIBRATION_KEY,
  actionForButtonIndex,
  buildWheelCalibration,
  buttonStates,
  classifyGamepad,
  justPressed,
  nextCalibrationStep,
  parseWheelCalibration,
  readPadInput,
  serializeWheelCalibration,
} from "./gamepad";
import type {
  CalibrationSamples,
  CalibrationStep,
  GamepadLike,
  PadInput,
  WheelCalibration,
} from "./gamepad";
import { applyTranslations, setPlainText, setText, t } from "./i18n";
import { GroundTriangleIndex } from "./groundIndex";
import { groundFloorAt, unionFootprint, type GroundFootprint } from "./groundFloor";
import {
  RENDER_SECTOR_M,
  cameraMoved,
  cullDistanceForFog,
  distanceToSphere,
  planBudget,
  planSceneGroups,
} from "./scenePlan";
import { getMap, syncMapLayers, updateCameraCone, updateStreetViewPin } from "./map2d";
import { localizedRoadLabel } from "./roadLabels";
import { roadNameAtPosition, routeProgress, type RouteProgress } from "./routeProgress";
import {
  HORIZON_DISC_FRAGMENT_SHADER,
  HORIZON_DISC_VERTEX_SHADER,
  SKY_COLORS,
  SKY_FRAGMENT_SHADER,
  SKY_VERTEX_SHADER,
  aerialFogDensity,
  horizonEdgeMargin,
  horizonHazeColorHex,
  isHorizonChunk,
} from "./sky";
import { appendLog, el, setStatus, state } from "./state";
import {
  DEFAULT_FOV_DEG,
  DEFAULT_LOOK_SENSITIVITY,
  DEFAULT_MOVE_SPEED,
  DEFAULT_ORBIT_SENSITIVITY,
  LOOK_DAMP_S,
  MIN_DISTANCE_M,
  MIN_ORBIT_GROUND_CLEARANCE_M,
  MOUSE_SENSITIVITY_KEY,
  MOVE_SPEED_KEY,
  TARGET_PAN_DAMP_S,
  ZOOM_DAMP_S,
  aerialReturnTarget,
  applyFirstPersonLookDrag,
  applyOrbitLookDrag,
  clampMouseSensitivity,
  clampMoveSpeed,
  clampPitchRad,
  dampLookAngles,
  dampScalar,
  doubleClickActionFor,
  dragActionFor,
  escapeAction,
  extractBuildingBoxes,
  fovScaledSensitivity,
  isGroundMaterial,
  orbitGroundLift,
  resolveBuildingCollision,
  stepAerialFly,
  wheelActionFor,
  wrapAngleRad,
  writeFirstPersonQuaternion,
  writeOrbitCameraPose,
  zoomTargetTowardPoint,
  zoomedDistance,
  zoomedFov,
} from "./viewerInput";
import type { AerialFlyState, DragAction } from "./viewerInput";
import {
  cameraY,
  createStreetCamera,
  followGround,
  landCamera,
  reachedAerialHeight,
  stepStreetCamera,
} from "./streetCamera";
import type {
  CameraMode,
  PreviewData,
  PreviewMaterial,
  PreviewMesh,
  PreviewRoadLine,
  PreviewSplinePoint,
  ThreeController,
  ThreeSceneHandle,
  TimeOfDay,
  WorkspaceView,
} from "./types";

let threeState: ThreeSceneHandle | null = null;
let requestPreviewFn: () => Promise<void> = () => Promise.resolve();
let activePreviewSceneId = 0;
let activeTextureLoadGen = 0;
let lastRouteProgressDist: number | null = null;
let lastHorizonFloorY = -2;
/** Última pose de cámara con la que se repartió la escena por distancia. */
let lastVisibilityCamera: { x: number; y: number; z: number } | null = null;
/** Se enciende cuando algo de la escena cambia y hay que repetir el reparto aunque no se mueva. */
let sceneVisibilityDirty = true;
/** Última pose con la que se recolocaron la cúpula del cielo y el disco del horizonte. */
let lastSkyCamera: { x: number; y: number; z: number } | null = null;
/** Metros que tiene que moverse la cámara para volver a colocar el cielo y repasar la escena. */
const SKY_FOLLOW_STEP_M = 0.5;
const textureUploadQueue = new TextureUploadQueue<any>();
const horizonFadeUniforms = {
  uWorldBounds: { value: new THREE.Vector4(-5000, -5000, 5000, 5000) },
  uFadeWidth: { value: 1200 },
  uHorizonY: { value: -2 },
  uHazeColor: { value: new THREE.Color(horizonHazeColorHex("day")) },
};
let pendingTextureRequests: Array<() => void> = [];
let inFlightTextureLoads = 0;
const MAX_CONCURRENT_TEXTURE_LOADS = 6;

function pumpTextureLoads(): void {
  while (inFlightTextureLoads < MAX_CONCURRENT_TEXTURE_LOADS && pendingTextureRequests.length > 0) {
    const start = pendingTextureRequests.shift()!;
    inFlightTextureLoads += 1;
    start();
  }
  if (pendingTextureRequests.length === 0 && inFlightTextureLoads === 0) logTextureBudget();
}

export function resetRouteProgressTracking(distanceM: number | null = null): void {
  lastRouteProgressDist = distanceM;
}

export function configureViewerCallbacks(requestPreview: () => Promise<void>): void {
  requestPreviewFn = requestPreview;
}

export function ensureThreeScene(): ThreeSceneHandle | null {
  if (threeState) return threeState;
  const canvas = el<HTMLCanvasElement>("three-canvas");
  if (!canvas) return null;

  const canvasEl: HTMLCanvasElement = canvas;
  const renderer = new THREE.WebGLRenderer({ canvas: canvasEl, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  // La ortofoto del terreno es una foto ya iluminada y muy clara; con un mapeo tonal que
  // comprime las luces se puede subir el sol hasta que la teja del `.kn5` muestre su color real
  // sin que los campos se quemen en blanco.
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.shadowMap.enabled = true;
  // Static sun/scene: render shadows only when geometry, time-of-day or alpha-tested textures change.
  renderer.shadowMap.autoUpdate = false;
  renderer.shadowMap.needsUpdate = true;
  if (THREE.PCFSoftShadowMap !== undefined) {
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  }

  const scene = new THREE.Scene();
  scene.userData.rendererRef = renderer;
  scene.background = new THREE.Color(0x87b5e8);
  scene.fog = new THREE.FogExp2(0x9ec5e8, 0.00022);

  // Atmospheric gradient sky dome synchronized with Time of Day
  const skyGeo = new THREE.SphereGeometry(12000, 24, 16);
  const skyMat = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    depthWrite: false,
    uniforms: {
      topColor: { value: new THREE.Color(0x3a7bd5) },
      horizonColor: { value: new THREE.Color(0xbcd9f4) },
      groundColor: { value: new THREE.Color(SKY_COLORS.day.ground) },
    },
    // La esfera viaja con la cámara: el degradado sale de la dirección dentro de ella (véase
    // `sky.ts`), no de la posición del mundo.
    vertexShader: SKY_VERTEX_SHADER,
    fragmentShader: SKY_FRAGMENT_SHADER,
  });
  const skyDome = new THREE.Mesh(skyGeo, skyMat);
  skyDome.renderOrder = -10;
  scene.add(skyDome);

  // Distant horizon apron matching the terrain outer edge fade so the far ring never looks cut off.
  const horizonDiscGeo = new THREE.CircleGeometry(1, 64);
  const horizonDiscMat = new THREE.ShaderMaterial({
    depthWrite: true,
    fog: false,
    uniforms: {
      groundHazeColor: { value: new THREE.Color(horizonHazeColorHex("day")) },
      horizonColor: { value: new THREE.Color(SKY_COLORS.day.horizon) },
    },
    vertexShader: HORIZON_DISC_VERTEX_SHADER,
    fragmentShader: HORIZON_DISC_FRAGMENT_SHADER,
  });
  const horizonDisc = new THREE.Mesh(horizonDiscGeo, horizonDiscMat);
  horizonDisc.rotation.x = -Math.PI / 2;
  horizonDisc.renderOrder = -9;
  scene.add(horizonDisc);

  const camera = new THREE.PerspectiveCamera(62, 16 / 9, 0.25, 16000);
  // Una tarde de AC: sol cálido, cielo azul de rebote y un suelo mínimo de ambiente para que
  // las superficies oscuras del `.kn5` (la teja, el asfalto viejo) no se hundan en negro.
  const hemi = new THREE.HemisphereLight(0xdbeafe, 0x6b6a63, 2.6);
  scene.add(hemi);
  const ambient = new THREE.AmbientLight(0xffffff, 0.9);
  scene.add(ambient);
  const sun = new THREE.DirectionalLight(0xfffbeb, 3.6);
  sun.position.set(450, 750, 350);
  sun.castShadow = true;
  // El sol siempre apunta al centro del pueblo, no al origen de coordenadas del `.kn5`.
  const sunCenter = new THREE.Vector3(0, 0, 0);
  scene.add(sun.target);
  sun.shadow.mapSize.width = 2048;
  sun.shadow.mapSize.height = 2048;
  sun.shadow.camera.near = 50;
  sun.shadow.camera.far = 3000;
  sun.shadow.camera.left = -700;
  sun.shadow.camera.right = 700;
  sun.shadow.camera.top = 700;
  sun.shadow.camera.bottom = -700;
  sun.shadow.bias = -0.0002;
  // Un texel de sombra cubre más de un metro en un pueblo entero: sin este sesgo normal los
  // tejados se sombrean a sí mismos y salen negros.
  sun.shadow.normalBias = 1.0;
  scene.add(sun);

  const headlights = new THREE.SpotLight(0xfff6d6, 0, 160, Math.PI / 4.5, 0.45, 1.1);
  scene.add(headlights);
  scene.add(headlights.target);

  const worldGroup = new THREE.Group();
  const lightGroup = new THREE.Group();
  // Capa de ayuda: línea de la IA, calles conducibles, balizas y marcadores. No forma parte de
  // la escena del juego y se apaga con el interruptor «Ayudas».
  const helpGroup = new THREE.Group();
  const roadOverlayGroup = new THREE.Group();
  helpGroup.add(roadOverlayGroup);
  scene.add(worldGroup);
  scene.add(lightGroup);
  scene.add(helpGroup);

  const raycaster = new THREE.Raycaster();
  const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  const _tmpFwd = new THREE.Vector3();
  const _tmpRight = new THREE.Vector3();
  const _tmpLookDir = new THREE.Vector3();
  const _tmpOrbitPos = { x: 0, y: 0, z: 0 };
  const _tmpOrbitQuat = { x: 0, y: 0, z: 0, w: 1 };
  const _tmpFpQuat = { x: 0, y: 0, z: 0, w: 1 };

  let savedMouseSensitivity = 1.0;
  try {
    const rawMouseSens = window.localStorage.getItem(MOUSE_SENSITIVITY_KEY);
    if (rawMouseSens !== null) {
      savedMouseSensitivity = clampMouseSensitivity(Number(rawMouseSens));
    }
  } catch {
    savedMouseSensitivity = 1.0;
  }

  let savedMoveSpeed = DEFAULT_MOVE_SPEED;
  try {
    const rawMoveSpeed = window.localStorage.getItem(MOVE_SPEED_KEY);
    if (rawMoveSpeed !== null) {
      savedMoveSpeed = clampMoveSpeed(Number(rawMoveSpeed));
    }
  } catch {
    savedMoveSpeed = DEFAULT_MOVE_SPEED;
  }

  const ctrl: ThreeController = {
    camMode: resolveCameraMode("aerial"),
    tod: "day",
    yaw: 0.65,
    pitch: 0.48,
    dist: 650,
    target: new THREE.Vector3(0, 0, 0),
    street: createStreetCamera(0, 0, 0, 0),
    fovDeg: DEFAULT_FOV_DEG,
    keys: {},
    groundMeshes: [],
    groundFootprint: null,
    buildingBoxes: [],
    skyMat,
    showAids: false,
    showRoadOverlay: true,
    helpGroup,
    roadOverlayGroup,
    startMarker: null,
    moveSpeedMult: savedMoveSpeed,
    mouseSensitivity: savedMouseSensitivity,
    lampMaterials: [],
    lampHalos: [],
    pointLights: [],
  };

  let goalYaw = ctrl.yaw;
  let goalPitch = ctrl.pitch;
  let goalDist = ctrl.dist;
  const goalTarget = ctrl.target.clone();
  let goalStreetYaw = ctrl.street.yaw;
  let goalStreetPitch = ctrl.street.pitch;
  let goalFovDeg = ctrl.fovDeg;
  const aerialFly: AerialFlyState = { vx: 0, vy: 0, vz: 0 };
  const prevAerialCamPos = { x: 0, y: 0, z: 0 };
  let hasPrevAerialCamPos = false;

  function syncCameraGoals(): void {
    ctrl.pitch = clampPitchRad(ctrl.pitch);
    ctrl.street.pitch = clampPitchRad(ctrl.street.pitch);
    goalYaw = ctrl.yaw;
    goalPitch = ctrl.pitch;
    goalDist = ctrl.dist;
    goalTarget.copy(ctrl.target);
    goalStreetYaw = ctrl.street.yaw;
    goalStreetPitch = ctrl.street.pitch;
    goalFovDeg = ctrl.fovDeg;
    aerialFly.vx = 0;
    aerialFly.vy = 0;
    aerialFly.vz = 0;
    ctrl.street.vx = 0;
    ctrl.street.vz = 0;
    hasPrevAerialCamPos = false;
  }

  // ---- Gamepad and steering-wheel input -----------------------------------------------------
  // The API is polled once per frame; `navigator.getGamepads()` is available in Chromium-based
  // WebView2 and in WebKitGTK (the same engine family the GTK app already uses).
  const PAD_SETTINGS_KEY = "terracorsa.pad-settings.v1";
  const CALIBRATION_SAMPLE_LIMIT = 600;

  function emptyCalibrationSamples(): CalibrationSamples {
    return { baseline: [], steerLeft: [], steerRight: [], throttle: [], brake: [] };
  }

  function readPadSettings(): { deadzone: number; sensitivity: number } {
    try {
      const raw = window.localStorage.getItem(PAD_SETTINGS_KEY);
      if (!raw) return { deadzone: GAMEPAD_DEADZONE, sensitivity: 1 };
      const parsed = JSON.parse(raw) as { deadzone?: unknown; sensitivity?: unknown };
      return {
        deadzone:
          typeof parsed.deadzone === "number" && Number.isFinite(parsed.deadzone)
            ? Math.min(0.4, Math.max(0, parsed.deadzone))
            : GAMEPAD_DEADZONE,
        sensitivity:
          typeof parsed.sensitivity === "number" && Number.isFinite(parsed.sensitivity)
            ? Math.min(2.5, Math.max(0.4, parsed.sensitivity))
            : 1,
      };
    } catch {
      return { deadzone: GAMEPAD_DEADZONE, sensitivity: 1 };
    }
  }

  function readSavedCalibration(): WheelCalibration | null {
    try {
      return parseWheelCalibration(window.localStorage.getItem(WHEEL_CALIBRATION_KEY));
    } catch {
      return null;
    }
  }

  function persistPadSettings(): void {
    try {
      window.localStorage.setItem(
        PAD_SETTINGS_KEY,
        JSON.stringify({ deadzone: padDeadzone, sensitivity: padSensitivity })
      );
    } catch {
      // A private or full storage only costs persistence, never driving.
    }
  }

  function persistCalibration(calibration: WheelCalibration): void {
    try {
      window.localStorage.setItem(
        WHEEL_CALIBRATION_KEY,
        serializeWheelCalibration(calibration)
      );
    } catch {
      // Same here.
    }
  }

  const storedPadSettings = readPadSettings();
  let padCalibration: WheelCalibration | null = readSavedCalibration();
  let padDeadzone = padCalibration?.deadzone ?? storedPadSettings.deadzone;
  let padSensitivity = padCalibration?.sensitivity ?? storedPadSettings.sensitivity;
  let calibrationStep: CalibrationStep = "idle";
  let calibrationBaseline: number[] = [];
  let calibrationSamples = emptyCalibrationSamples();
  let calibrationMessage = "";
  let activePad: GamepadLike | null = null;
  let lastActivePadIndex: number | null = null;
  let previousPadButtons: boolean[] = [];
  let padFrameInput: PadInput = { ...NEUTRAL_PAD_INPUT };
  let lastDeviceLabel = "";
  let lastPadStatus = "";

  function padShortName(pad: GamepadLike): string {
    const clean = pad.id.replace(/\([^)]*\)/g, "").replace(/\s+/g, " ").trim();
    return (clean || pad.id || "Gamepad").slice(0, 34);
  }

  function updateDeviceIndicator(pad: GamepadLike | null): void {
    let label: string;
    if (!pad) {
      label = t("viewer.input.keyboard");
    } else {
      const kind = classifyGamepad(pad, padCalibration);
      const name = padShortName(pad);
      label =
        kind === "gamepad"
          ? t("viewer.input.gamepad", { name })
          : kind === "wheel"
            ? t("viewer.input.wheel", { name })
            : t("viewer.input.wheelUncalibrated", { name });
    }
    if (label === lastDeviceLabel) return;
    lastDeviceLabel = label;
    setPlainText(el("hud-input-device"), label);
    setPlainText(el("pad-status"), label);
  }

  function refreshPadPanel(pad: GamepadLike | null): void {
    const panel = el("pad-panel");
    // Always visible: the calibration button is also the way to wake a wheel the browser has
    // not exposed yet (some browsers only show a pad after its first button press).
    if (panel) panel.style.display = "flex";
    if (!pad) return;
    const status = classifyGamepad(pad, padCalibration);
    let text: string;
    if (status === "gamepad") {
      text = t("viewer.input.gamepad", { name: padShortName(pad) });
    } else if (status === "wheel") {
      text = t("viewer.input.calibrated");
    } else {
      text = t("viewer.input.uncalibrated");
    }
    if (text !== lastPadStatus) {
      lastPadStatus = text;
      setPlainText(el("pad-status"), text);
    }
  }

  function syncPadSettingsUi(): void {
    const deadInput = el<HTMLInputElement>("pad-deadzone");
    if (deadInput) deadInput.value = String(padDeadzone);
    const deadReadout = el("pad-deadzone-readout");
    if (deadReadout) deadReadout.textContent = padDeadzone.toFixed(2);
    const sensInput = el<HTMLInputElement>("pad-sensitivity");
    if (sensInput) sensInput.value = String(padSensitivity);
    const sensReadout = el("pad-sensitivity-readout");
    if (sensReadout) sensReadout.textContent = `${padSensitivity.toFixed(1)}x`;
  }

  function isCalibrationOpen(): boolean {
    const overlay = el("wheel-calibration");
    return Boolean(overlay && !overlay.classList.contains("hidden"));
  }

  function calibrationStepHint(): string {
    switch (calibrationStep) {
      case "steer-left":
        return t("viewer.calib.steerLeft");
      case "steer-right":
        return t("viewer.calib.steerRight");
      case "throttle":
        return t("viewer.calib.throttle");
      case "brake":
        return t("viewer.calib.brake");
      default:
        return t("viewer.calib.intro");
    }
  }

  function renderCalibrationUi(): void {
    const stepEl = el("wheel-calib-step");
    const hintEl = el("wheel-calib-hint");
    const primary = el("btn-wheel-calib-primary");
    const steps: CalibrationStep[] = ["steer-left", "steer-right", "throttle", "brake"];
    const current = steps.indexOf(calibrationStep);
    if (stepEl) {
      stepEl.textContent =
        current >= 0
          ? t("viewer.calib.step", { current: current + 1, total: steps.length })
          : "";
    }
    if (hintEl) {
      if (calibrationStep === "done") {
        hintEl.textContent = calibrationMessage;
      } else if (!activePad) {
        hintEl.textContent = `${calibrationStepHint()} ${t("viewer.calib.waiting")}`;
      } else if (current >= 0) {
        hintEl.textContent = `${calibrationStepHint()} ${t("viewer.calib.hold")}`;
      } else {
        hintEl.textContent = calibrationStepHint();
      }
    }
    if (primary) {
      primary.textContent =
        calibrationStep === "idle"
          ? t("viewer.calib.start")
          : calibrationStep === "done"
            ? t("viewer.calib.retry")
            : t("viewer.calib.next");
    }
  }

  function openWheelCalibration(): void {
    calibrationStep = "idle";
    calibrationBaseline = [];
    calibrationSamples = emptyCalibrationSamples();
    calibrationMessage = "";
    el("wheel-calibration")?.classList.remove("hidden");
    renderCalibrationUi();
  }

  function closeWheelCalibration(): void {
    el("wheel-calibration")?.classList.add("hidden");
    calibrationStep = "idle";
  }

  function finishWheelCalibration(): void {
    const result = buildWheelCalibration(calibrationSamples);
    if (result.ok && result.calibration) {
      padCalibration = result.calibration;
      padCalibration.deviceId = activePad?.id;
      padDeadzone = result.calibration.deadzone;
      padSensitivity = result.calibration.sensitivity;
      persistCalibration(result.calibration);
      persistPadSettings();
      syncPadSettingsUi();
      calibrationMessage = t("viewer.calib.done", {
        steer: result.calibration.steerAxis,
        throttle: result.calibration.throttleAxis,
        brake: result.calibration.brakeAxis,
      });
      appendLog(calibrationMessage);
    } else {
      const reason =
        result.reason === "same-axis"
          ? t("viewer.calib.reason.sameAxis")
          : t("viewer.calib.reason.noMovement");
      calibrationMessage = t("viewer.calib.failed", { reason });
    }
    calibrationStep = "done";
    lastPadStatus = "";
    renderCalibrationUi();
  }

  function advanceWheelCalibration(): void {
    if (calibrationStep === "idle" || calibrationStep === "done") {
      if (!activePad) {
        renderCalibrationUi();
        return;
      }
      calibrationBaseline = Array.from(activePad.axes);
      calibrationSamples = emptyCalibrationSamples();
      calibrationSamples.baseline = [...calibrationBaseline];
      calibrationMessage = "";
      calibrationStep = "steer-left";
      renderCalibrationUi();
      return;
    }
    if (calibrationStep === "brake") {
      finishWheelCalibration();
      return;
    }
    calibrationStep = nextCalibrationStep(calibrationStep);
    renderCalibrationUi();
  }

  function collectCalibrationSample(pad: GamepadLike): void {
    if (calibrationStep === "idle" || calibrationStep === "done") return;
    const axes = Array.from(pad.axes);
    const buckets: Record<Exclude<CalibrationStep, "idle" | "done">, number[][]> = {
      "steer-left": calibrationSamples.steerLeft,
      "steer-right": calibrationSamples.steerRight,
      throttle: calibrationSamples.throttle,
      brake: calibrationSamples.brake,
    };
    const bucket = buckets[calibrationStep];
    if (bucket && bucket.length < CALIBRATION_SAMPLE_LIMIT) bucket.push(axes);
  }

  function toggleStreet(): void {
    if (state.activeView === "map") switchTab("3d");
    if (nextCameraMode(ctrl.camMode) === "aerial") {
      backToAerial();
      return;
    }
    dropHereAtViewCenter();
  }

  function handlePadAction(action: ReturnType<typeof actionForButtonIndex>): void {
    if (!action) return;
    if (action === "toggle-street") {
      toggleStreet();
    } else if (action === "back-aerial") {
      if (state.activeView === "map") switchTab("3d");
      backToAerial();
    }
  }

  function pollGamepad(): PadInput {
    let pad: GamepadLike | null = null;
    try {
      if (typeof navigator !== "undefined" && typeof navigator.getGamepads === "function") {
        for (const candidate of navigator.getGamepads()) {
          if (candidate && candidate.connected !== false) {
            pad = candidate as unknown as GamepadLike;
            break;
          }
        }
      }
    } catch {
      pad = null;
    }
    activePad = pad;
    const padIndex = pad ? (pad.index ?? 0) : null;
    if (padIndex !== lastActivePadIndex) {
      lastActivePadIndex = padIndex;
      if (isCalibrationOpen() && calibrationStep !== "done") renderCalibrationUi();
    }
    updateDeviceIndicator(pad);
    refreshPadPanel(pad);
    if (!pad) {
      padFrameInput = { ...NEUTRAL_PAD_INPUT };
      previousPadButtons = [];
      return padFrameInput;
    }

    padFrameInput = readPadInput(
      pad,
      padCalibration,
      padDeadzone,
      padSensitivity
    );
    collectCalibrationSample(pad);

    const states = buttonStates(pad);
    const activeTag = document.activeElement?.tagName;
    if (
      state.activeView !== "map" &&
      !isCalibrationOpen() &&
      activeTag !== "INPUT" &&
      activeTag !== "TEXTAREA"
    ) {
      for (const index of justPressed(previousPadButtons, states)) {
        handlePadAction(actionForButtonIndex(index));
      }
    }
    previousPadButtons = states;
    return padFrameInput;
  }

  function syncCameraUi(): void {
    const backBtn = el("btn-back-aerial");
    if (backBtn) backBtn.style.display = ctrl.camMode === "street" ? "inline-flex" : "none";
    const streetPanel = el("street-panel");
    if (streetPanel) streetPanel.style.display = ctrl.camMode === "street" ? "flex" : "none";
  }

  function syncMouseSensitivityUi(): void {
    const slider = el<HTMLInputElement>("slider-mouse-sensitivity");
    if (slider) slider.value = String(ctrl.mouseSensitivity);
    const readout = el("mouse-sensitivity-readout");
    if (readout) readout.textContent = `${ctrl.mouseSensitivity.toFixed(2)}x`;
  }

  function syncMoveSpeedUi(): void {
    const slider = el<HTMLInputElement>("slider-move-speed");
    if (slider) slider.value = String(ctrl.moveSpeedMult);
    const readout = el("move-speed-readout");
    if (readout) readout.textContent = `${ctrl.moveSpeedMult.toFixed(1)}x`;
  }

  function wireInputControls(): void {
    applyTranslations(document);
    syncPadSettingsUi();
    syncMouseSensitivityUi();
    syncMoveSpeedUi();
    syncCameraUi();
    el<HTMLInputElement>("slider-move-speed")?.addEventListener("input", (event) => {
      const raw = Number((event.target as HTMLInputElement).value);
      ctrl.moveSpeedMult = clampMoveSpeed(raw);
      syncMoveSpeedUi();
      try {
        window.localStorage.setItem(MOVE_SPEED_KEY, String(ctrl.moveSpeedMult));
      } catch {
        // Persistence is optional.
      }
    });
    el<HTMLInputElement>("slider-mouse-sensitivity")?.addEventListener("input", (event) => {
      const raw = Number((event.target as HTMLInputElement).value);
      ctrl.mouseSensitivity = clampMouseSensitivity(raw);
      syncMouseSensitivityUi();
      try {
        window.localStorage.setItem(MOUSE_SENSITIVITY_KEY, String(ctrl.mouseSensitivity));
      } catch {
        // Persistence is optional.
      }
    });
    el("btn-wheel-calibrate")?.addEventListener("click", openWheelCalibration);
    el("btn-wheel-calib-primary")?.addEventListener("click", advanceWheelCalibration);
    el("btn-wheel-calib-cancel")?.addEventListener("click", closeWheelCalibration);
    el("btn-wheel-calib-close")?.addEventListener("click", closeWheelCalibration);
    el<HTMLInputElement>("pad-deadzone")?.addEventListener("input", (event) => {
      const value = Number((event.target as HTMLInputElement).value);
      padDeadzone = Math.min(0.4, Math.max(0, Number.isFinite(value) ? value : GAMEPAD_DEADZONE));
      const readout = el("pad-deadzone-readout");
      if (readout) readout.textContent = padDeadzone.toFixed(2);
      if (padCalibration) {
        padCalibration.deadzone = padDeadzone;
        persistCalibration(padCalibration);
      }
      persistPadSettings();
    });
    el<HTMLInputElement>("pad-sensitivity")?.addEventListener("input", (event) => {
      const value = Number((event.target as HTMLInputElement).value);
      padSensitivity = Math.min(2.5, Math.max(0.4, Number.isFinite(value) ? value : 1));
      const readout = el("pad-sensitivity-readout");
      if (readout) readout.textContent = `${padSensitivity.toFixed(1)}x`;
      if (padCalibration) {
        padCalibration.sensitivity = padSensitivity;
        persistCalibration(padCalibration);
      }
      persistPadSettings();
    });
  }

  function updateCameraHudLabel(): void {
    if (ctrl.camMode !== "aerial") return;
    setText(el("hud-metrics"), "viewer.orbital.hud");
  }

  /** First solid point under the cursor: the scene, or the ground plane it stands on. */
  function pickScenePoint(clientX: number, clientY: number): [number, number, number] | null {
    const rect = canvasEl.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    raycaster.setFromCamera(ndc, camera);
    const hits = raycaster.intersectObjects(worldGroup.children, true);
    if (hits.length > 0) {
      const point = hits[0].point;
      return [point.x, point.y, point.z];
    }
    return raycastTerrainXZ(clientX, clientY);
  }

  function raycastTerrainXZ(clientX: number, clientY: number): [number, number, number] | null {
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    raycaster.setFromCamera(ndc, camera);
    if (ctrl.groundMeshes.length) {
      const hits = raycaster.intersectObjects(ctrl.groundMeshes, false);
      if (hits.length > 0) {
        const pt = hits[0].point;
        return [pt.x, pt.y, pt.z];
      }
    }
    groundPlane.constant = -ctrl.target.y;
    const hitPt = new THREE.Vector3();
    if (raycaster.ray.intersectPlane(groundPlane, hitPt)) {
      return [hitPt.x, hitPt.y, hitPt.z];
    }
    return null;
  }

  function findNearestRoadSpot(
    preview: PreviewData,
    qx: number,
    qz: number,
    preferMainRoute = false
  ): {
    road: PreviewRoadLine;
    segIdx: number;
    t: number;
    pos: [number, number, number];
    dist: number;
  } | null {
    const roads = preview.driveable_roads || [];
    const scan = (onlyMain: boolean) => {
      let best: {
        road: PreviewRoadLine;
        segIdx: number;
        t: number;
        pos: [number, number, number];
        dist: number;
      } | null = null;
      let bestD2 = Infinity;

      for (const road of roads) {
        if (onlyMain && !road.is_main_route) continue;
        const pts = road.points;
        if (!pts || pts.length < 2) continue;
        for (let i = 0; i < pts.length - 1; i++) {
          const a = pts[i];
          const b = pts[i + 1];
          const dx = b[0] - a[0];
          const dz = b[2] - a[2];
          const len2 = dx * dx + dz * dz;
          const t = len2 > 1e-4 ? Math.max(0, Math.min(1, ((qx - a[0]) * dx + (qz - a[2]) * dz) / len2)) : 0;
          const px = a[0] + dx * t;
          const py = a[1] + (b[1] - a[1]) * t;
          const pz = a[2] + dz * t;
          const d2 = (px - qx) * (px - qx) + (pz - qz) * (pz - qz);
          if (d2 < bestD2) {
            bestD2 = d2;
            best = { road, segIdx: i, t, pos: [px, py, pz], dist: Math.sqrt(d2) };
          }
        }
      }
      return best;
    };

    if (preferMainRoute) {
      const main = scan(true);
      if (main && main.dist <= 35) return main;
    }
    return scan(false);
  }

  function setRoadOverlayVisible(visible: boolean): void {
    ctrl.showRoadOverlay = visible;
    roadOverlayGroup.visible = ctrl.camMode === "aerial" && ctrl.showRoadOverlay;
    setText(el("btn-toggle-roads-overlay"), visible ? "side.roads.on" : "side.roads.off");
  }

  function currentHeadingYaw(): number {
    return ctrl.camMode === "aerial" ? ctrl.yaw : ctrl.street.yaw;
  }

  /**
   * Puts the street camera on the ground at (x, z): eye height over the terrain and level, which
   * is what "Caer aquí" does. The heading is the one the camera already had.
   */
  function landStreetAt(x: number, z: number, yaw: number): void {
    const preview = state.lastPreview;
    // Never under the terrain: off the map the floor is the nearest border, so "Caer aquí" beyond
    // the edge stands on the last contour instead of in the air.
    let ground = sampleGroundY(x, z, preview ? preview.min_y : 0);
    const landed = landCamera(x, z, ground, yaw);
    if (ctrl.buildingBoxes.length > 0) {
      const startY = cameraY(landed);
      const outside = resolveBuildingCollision(
        { x: landed.x, y: startY, z: landed.z },
        { x: landed.x, y: startY, z: landed.z },
        ctrl.buildingBoxes
      );
      landed.x = outside.x;
      landed.z = outside.z;
      ground = sampleGroundY(landed.x, landed.z, ground);
      landed.groundY = ground;
    }
    ctrl.street = landed;
    syncCameraGoals();
    resetRouteProgressTracking(null);
    setCameraMode("street");
    const altitude = (preview ? preview.base_elevation_m : 0) + ground;
    setStatus(t("viewer.street.landed", { x: x.toFixed(0), z: z.toFixed(0) }));
    appendLog(
      t("viewer.street.landedLog", {
        x: x.toFixed(0),
        z: z.toFixed(0),
        alt: altitude.toFixed(0),
      })
    );
  }

  /** "Caer aquí": drops the street camera on the point under the cursor. */
  function dropHereAtClientPoint(clientX: number, clientY: number): boolean {
    if (!state.lastPreview) {
      appendLog(t("viewer.drop.needsPreview"));
      return false;
    }
    const hit = raycastTerrainXZ(clientX, clientY);
    if (!hit) {
      appendLog(t("viewer.drop.noTerrain"));
      return false;
    }
    const yaw = currentHeadingYaw();
    if (ctrl.camMode === "aerial") {
      // The person on the ground looks level towards where the aerial view was looking.
      ctrl.pitch = 0;
    }
    landStreetAt(hit[0], hit[2], yaw);
    return true;
  }

  /** "Caer aquí" from the toolbar: the point the aerial view is looking at, centre of the canvas. */
  function dropHereAtViewCenter(): boolean {
    if (!canvas) return false;
    const rect = canvas.getBoundingClientRect();
    return dropHereAtClientPoint(rect.left + rect.width * 0.5, rect.top + rect.height * 0.5);
  }

  /** "Caer aquí" from a coordinate: the 2D map pin drops the street camera at that street. */
  function dropHereAtLatLon(lat: number, lon: number): boolean {
    const preview = state.lastPreview;
    if (!preview) {
      appendLog(t("viewer.drop.needsPreview"));
      return false;
    }
    const x = (lon - preview.origin_lon) * preview.meters_per_deg_lon;
    const z = -(lat - preview.origin_lat) * preview.meters_per_deg_lat;
    if (state.activeView === "map") switchTab("3d");
    landStreetAt(x, z, currentHeadingYaw());
    return true;
  }

  /** Back to the orbit without moving the camera: same position, same heading. */
  function backToAerial(): void {
    if (ctrl.camMode !== "street") return;
    const pos = { x: ctrl.street.x, y: cameraY(ctrl.street), z: ctrl.street.z };
    const dist = Math.max(MIN_DISTANCE_M, ctrl.dist);
    const target = aerialReturnTarget(pos, ctrl.street.yaw, ctrl.street.pitch, dist);
    ctrl.target.set(target.x, target.y, target.z);
    ctrl.yaw = ctrl.street.yaw;
    ctrl.pitch = clampPitchRad(-ctrl.street.pitch);
    ctrl.dist = dist;
    ctrl.fovDeg = DEFAULT_FOV_DEG;
    syncCameraGoals();
    setCameraMode("aerial");
    const altitude = Math.round(pos.y + ((state.lastPreview?.base_elevation_m as number) || 0));
    setStatus(t("viewer.street.backAerial", { alt: altitude }));
    appendLog(t("viewer.street.backAerialLog", { alt: altitude }));
  }

  function currentRoadLabel(pos: readonly number[]): string {
    const preview = state.lastPreview;
    const found = roadNameAtPosition(preview?.driveable_roads, pos, true);
    return found ? localizedRoadLabel(found) : t("viewer.road.main");
  }

  function turnAround(): void {
    if (ctrl.camMode !== "street") return;
    ctrl.street.yaw = wrapAngleRad(ctrl.street.yaw + Math.PI);
    goalStreetYaw = ctrl.street.yaw;
    appendLog(t("viewer.street.turned"));
  }

  function update3DTelemetryPopover(): void {
    const preview = state.lastPreview;
    const summary = state.lastBuildSummary;
    const roadEl = el("tel3d-road");
    const meshEl = el("tel3d-meshes");
    const elevEl = el("tel3d-elev");
    const timeEl = el("tel3d-time");
    const liveEl = el("tel3d-live");
    const spline = preview?.ai_spline;
    const splineDistM =
      summary?.road_length_m ||
      (spline && spline.length >= 2 ? spline[spline.length - 1].distance : 0);

    if (roadEl) {
      roadEl.textContent = splineDistM > 0 ? `${(splineDistM / 1000).toFixed(2)} km` : "— m";
    }
    if (meshEl) {
      if (preview) {
        const triCount = (preview.meshes || []).reduce(
          (acc, m) => acc + Math.floor((m.index_count || 0) / 3),
          0
        );
        setText(meshEl, "pop.meshes", {
          meshes: (preview.meshes || []).length,
          tris: (triCount / 1000).toFixed(1),
        });
      } else {
        setText(meshEl, "pop.meshes.none");
      }
    }
    if (elevEl) {
      if (preview) {
        const minA = (preview.base_elevation_m + preview.min_y).toFixed(0);
        const maxA = (preview.base_elevation_m + preview.max_y).toFixed(0);
        elevEl.textContent = `${minA}..${maxA} m`;
      } else {
        elevEl.textContent = "— m";
      }
    }
    if (summary?.timings) setPlainText(timeEl, `${summary.timings.total_ms} ms`);
    else setText(timeEl, "pop.time.ready");
    if (liveEl) {
      if (!preview) {
        setText(liveEl, "pop.live.empty");
      } else if (ctrl.camMode === "street") {
        const streetPos = [ctrl.street.x, cameraY(ctrl.street), ctrl.street.z] as const;
        const progress = updateRouteProgress(streetPos, undefined, false);
        const roadTitle = currentRoadLabel(streetPos);
        const pct = progress ? ` · ${progress.percent.toFixed(1)}%` : "";
        const altitude = preview.base_elevation_m + ctrl.street.groundY;
        setText(liveEl, "viewer.street.live", {
          road: roadTitle,
          height: ctrl.street.heightAboveGround.toFixed(1),
          alt: altitude.toFixed(0),
          route: pct,
        });
      } else {
        setText(liveEl, "viewer.aerial.telemetry", {
          buildings: preview.buildings?.length || 0,
          trees: preview.tree_count,
        });
      }
    }
  }

  function setSpawnAtCurrentCamera(): void {
    const preview = state.lastPreview;
    if (!preview) {
      appendLog(t("view.log.needsPreview.spawn"));
      return;
    }

    let sx = 0;
    let sz = 0;
    let sy = preview.min_y;
    let fx = 0;
    let fz = -1;

    if (ctrl.camMode === "street") {
      sx = ctrl.street.x;
      sz = ctrl.street.z;
      sy = ctrl.street.groundY;
      fx = -Math.sin(ctrl.street.yaw);
      fz = -Math.cos(ctrl.street.yaw);
    } else {
      sx = ctrl.target.x;
      sz = ctrl.target.z;
      sy = sampleGroundY(sx, sz, preview.min_y);
      const lookDir = new THREE.Vector3();
      camera.getWorldDirection(lookDir);
      fx = lookDir.x;
      fz = lookDir.z;
    }

    setSpawnAt(sx, sy, sz, fx, fz);
  }

  /** Pins the start and pit boxes at a point, facing along the road there when there is one. */
  function setSpawnAt(sx: number, sy: number, sz: number, fx: number, fz: number): void {
    const flen = Math.hypot(fx, fz);
    if (flen > 1e-4) {
      fx /= flen;
      fz /= flen;
    } else {
      fx = 0;
      fz = -1;
    }

    state.customSpawn = [
      Number(sx.toFixed(2)),
      Number(sz.toFixed(2)),
      Number(fx.toFixed(4)),
      Number(fz.toFixed(4)),
    ];

    if (!ctrl.startMarker) {
      const marker = new THREE.Group();
      const post = new THREE.Mesh(
        new THREE.CylinderGeometry(0.12, 0.12, 6.0, 8),
        new THREE.MeshBasicMaterial({ color: 0x10b981 })
      );
      post.position.y = 3.0;
      const flag = new THREE.Mesh(
        new THREE.PlaneGeometry(4.4, 1.6),
        new THREE.MeshBasicMaterial({
          color: 0x10b981,
          side: THREE.DoubleSide,
          transparent: true,
          opacity: 0.85,
          depthWrite: false,
        })
      );
      flag.position.set(2.2, 6.2, 0);
      marker.add(post, flag);
      ctrl.startMarker = marker;
      helpGroup.add(marker);
    }
    ctrl.startMarker.position.set(sx, sy, sz);

    const at = { x: sx.toFixed(0), z: sz.toFixed(0) };
    setStatus(t("view.spawn.status", at));
    appendLog(t("view.spawn.log", at));
  }

  /** Direction of a road segment in x/z, for facing the car or the camera along the street. */
  function roadDirectionAt(road: PreviewRoadLine, segIdx: number): [number, number] {
    const last = road.points.length - 1;
    const a = road.points[Math.max(0, Math.min(segIdx, last))];
    const b = road.points[Math.max(0, Math.min(segIdx + 1, last))];
    return [b[0] - a[0], b[2] - a[2]];
  }

  /** "Fijar salida aquí" in the viewer menu: the start line goes under the cursor. */
  function setSpawnAtClientPoint(clientX: number, clientY: number): void {
    const preview = state.lastPreview;
    if (!preview) {
      appendLog(t("view.log.needsPreview.spawn"));
      return;
    }
    const point = pickScenePoint(clientX, clientY);
    if (!point) return;
    const spot = findNearestRoadSpot(preview, point[0], point[2]);
    if (spot && spot.dist <= 160) {
      const [dx, dz] = roadDirectionAt(spot.road, spot.segIdx);
      setSpawnAt(spot.pos[0], spot.pos[1], spot.pos[2], dx, dz);
      appendLog(t("view.spawn.road", { road: spot.road.name }));
      return;
    }
    const lookDir = new THREE.Vector3();
    camera.getWorldDirection(lookDir);
    setSpawnAt(point[0], point[1], point[2], lookDir.x, lookDir.z);
  }

  let dragging = false;
  let dragAction: DragAction = "none";
  let lastX = 0;
  let lastY = 0;

  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("mousedown", (e) => {
    dragAction = dragActionFor(e.button, ctrl.camMode);
    dragging = dragAction !== "none";
    closeAllDropdowns();
    hideContextMenu();
    lastX = e.clientX;
    lastY = e.clientY;
  });
  canvas.addEventListener("dblclick", (e) => {
    if (doubleClickActionFor(ctrl.camMode) !== "zoom-to-point") return;
    if (!worldGroup.children.length) return;
    const point = pickScenePoint(e.clientX, e.clientY);
    if (!point) return;
    // Fly smoothly to the point without snapping or altering yaw/pitch.
    goalTarget.set(point[0], point[1], point[2]);
    goalDist = Math.max(MIN_DISTANCE_M, goalDist * 0.55);
  });
  window.addEventListener("mouseup", () => {
    dragging = false;
    dragAction = "none";
  });
  window.addEventListener("mousemove", (e) => {
    if (!dragging) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;

    const activeFov = ctrl.camMode === "street" ? ctrl.fovDeg : DEFAULT_FOV_DEG;
    const lookSens = fovScaledSensitivity(
      DEFAULT_LOOK_SENSITIVITY * ctrl.mouseSensitivity,
      activeFov,
      DEFAULT_FOV_DEG
    );
    const orbitSens = DEFAULT_ORBIT_SENSITIVITY * ctrl.mouseSensitivity;

    if (dragAction === "orbit") {
      const next = applyOrbitLookDrag(
        { yaw: goalYaw, pitch: goalPitch },
        dx,
        dy,
        orbitSens
      );
      goalYaw = next.yaw;
      goalPitch = next.pitch;
    } else if (dragAction === "pan") {
      _tmpRight.set(Math.cos(ctrl.yaw), 0, -Math.sin(ctrl.yaw));
      _tmpFwd.set(-Math.sin(ctrl.yaw), 0, -Math.cos(ctrl.yaw));
      const scale = Math.max(0.18, ctrl.dist * 0.0022);
      goalTarget.addScaledVector(_tmpRight, -dx * scale);
      goalTarget.addScaledVector(_tmpFwd, dy * scale);
    } else if (dragAction === "look") {
      const next = applyFirstPersonLookDrag(
        { yaw: goalStreetYaw, pitch: goalStreetPitch },
        dx,
        dy,
        lookSens,
        1
      );
      goalStreetYaw = next.yaw;
      goalStreetPitch = next.pitch;
    }
  });

  canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const deltaY = Math.max(-300, Math.min(300, e.deltaY));
      if (wheelActionFor(ctrl.camMode) === "distance") {
        const prevGoalDist = goalDist;
        goalDist = zoomedDistance(goalDist, deltaY);
        if (goalDist < prevGoalDist && worldGroup.children.length > 0) {
          const hit = pickScenePoint(e.clientX, e.clientY);
          if (hit) {
            const reach = Math.hypot(
              hit[0] - camera.position.x,
              hit[1] - camera.position.y,
              hit[2] - camera.position.z
            );
            if (reach <= Math.max(prevGoalDist * 3.5, 1500)) {
              const nextGoal = zoomTargetTowardPoint(
                goalTarget,
                { x: hit[0], y: hit[1], z: hit[2] },
                prevGoalDist,
                goalDist
              );
              goalTarget.set(nextGoal.x, nextGoal.y, nextGoal.z);
            }
          }
        }
      } else {
        // At street level the zoom is the field of view, smoothly damped without rotating.
        goalFovDeg = zoomedFov(goalFovDeg, deltaY);
      }
    },
    { passive: false }
  );

  window.addEventListener("keydown", (e) => {
    ctrl.keys[e.code] = true;
    const activeTag = document.activeElement?.tagName;
    if (activeTag === "INPUT" || activeTag === "TEXTAREA") {
      return;
    }
    if (e.code === "Escape" && isCalibrationOpen()) {
      closeWheelCalibration();
      return;
    }
    if (!e.repeat && e.code === "Escape") {
      const menuOpen =
        el("fd-context-menu")?.classList.contains("open") === true ||
        document.querySelector(".fd-dropdown.open") !== null;
      const action = escapeAction({ menuOpen, camMode: ctrl.camMode });
      if (action === "close-menus") {
        hideContextMenu();
        closeAllDropdowns();
        return;
      }
      if (action === "back-to-aerial") {
        backToAerial();
        return;
      }
    }
    if (
      e.code === "Space" &&
      !e.repeat &&
      !e.metaKey &&
      !e.altKey &&
      state.activeView !== "map"
    ) {
      // Space climbs at street level (or lifts the aerial target), so it must not scroll the page
      // nor re-trigger a focused button.
      e.preventDefault();
    }
    if (
      !e.repeat &&
      e.code === "KeyR" &&
      !e.ctrlKey &&
      !e.metaKey &&
      !e.altKey &&
      state.activeView !== "map"
    ) {
      turnAround();
    }
  });
  window.addEventListener("keyup", (e) => {
    ctrl.keys[e.code] = false;
  });

  /**
   * Altura del suelo bajo `(x, z)`, o `null` cuando ahí no hay ninguna superficie de suelo.
   *
   * A pie de carretera la cámara pregunta por el suelo en cada fotograma (y dos veces cuando hay
   * edificios al lado). Lanzar un rayo contra todos los triángulos de las mallas candidatas hacía
   * que una loseta de terreno de cientos de miles de triángulos se recorriera entera por
   * fotograma: era el gasto más gordo del visor. Cada malla guarda ahora sus triángulos en una
   * rejilla en planta (`groundIndex.ts`) que se construye la primera vez que hace falta, y la
   * respuesta es la misma de antes: la superficie más alta de las que cubren el punto.
   */
  function castGround(x: number, z: number): number | null {
    if (!ctrl.groundMeshes.length) return null;
    let best: number | null = null;
    for (let i = 0; i < ctrl.groundMeshes.length; i++) {
      const mesh = ctrl.groundMeshes[i];
      const bounds = mesh.userData?.xzBounds as [number, number, number, number] | undefined;
      if (bounds && (x < bounds[0] - 2 || x > bounds[2] + 2 || z < bounds[1] - 2 || z > bounds[3] + 2)) {
        continue;
      }
      const index = groundIndexFor(mesh);
      if (!index) continue;
      const height = index.heightAt(x, z);
      if (height !== null && (best === null || height > best)) best = height;
    }
    return best;
  }

  /** Rejilla de triángulos de una malla de suelo; se construye la primera vez que se pregunta. */
  function groundIndexFor(mesh: any): GroundTriangleIndex | null {
    const cached = mesh.userData?.groundIndex as GroundTriangleIndex | undefined;
    if (cached) return cached;
    const geometry = mesh.geometry;
    const positions = geometry?.getAttribute?.("position")?.array as Float32Array | undefined;
    const indices = geometry?.getIndex?.()?.array as Uint16Array | Uint32Array | undefined;
    if (!positions || !indices) return null;
    const index = GroundTriangleIndex.build(positions, indices);
    mesh.userData.groundIndex = index;
    return index;
  }

  /**
   * Ground height under (x, z). Off the terrain it is the height of the nearest border point, and
   * only when nothing at all is under the ray does it keep `fallbackY`.
   */
  function sampleGroundY(x: number, z: number, fallbackY = 0): number {
    return groundFloorAt(x, z, castGround, ctrl.groundFootprint, fallbackY);
  }

  /// Ajusta el sol y su mapa de sombras al volumen que ocupa la escena del `.kn5`.
  function fitShadowsTo(min: number[], max: number[]): void {
    sunCenter.set(
      0.5 * (min[0] + max[0]),
      0.5 * (min[1] + max[1]),
      0.5 * (min[2] + max[2])
    );
    const radius = 0.6 * Math.max(max[0] - min[0], max[2] - min[2]) + 60;
    const shadowCamera = sun.shadow.camera;
    shadowCamera.left = -radius;
    shadowCamera.right = radius;
    shadowCamera.top = radius;
    shadowCamera.bottom = -radius;
    shadowCamera.updateProjectionMatrix();
    sun.target.position.copy(sunCenter);
    sun.target.updateMatrixWorld();
    sun.position.set(sunCenter.x + 450, sunCenter.y + 750, sunCenter.z + 350);
    renderer.shadowMap.needsUpdate = true;
  }

  function setAidsEnabled(enabled: boolean): void {
    ctrl.showAids = enabled;
    helpGroup.visible = enabled && ctrl.camMode !== "street";
    setText(el("btn-toggle-aids"), enabled ? "side.aids.on" : "side.aids.off");
  }

  let baseOrbitalFogDensity = 0.00022;
  function updateAerialFogDensity(): void {
    if (ctrl.camMode !== "aerial") return;
    const heightAboveRef = Math.max(1, camera.position.y - ctrl.target.y);
    scene.fog.density = aerialFogDensity(heightAboveRef, baseOrbitalFogDensity);
  }

  function applyTimeOfDay(tod: TimeOfDay): void {
    ctrl.tod = tod;
    const isNight = tod === "night";
    // The fog is tied to the far plane of each camera state: it hides the cut instead of showing
    // a wall.
    const fogScale = ctrl.camMode === "street" ? 5.4 : 1;
    const fog = (base: number): number => base * fogScale;
    const hazeHex = horizonHazeColorHex(tod);
    horizonFadeUniforms.uHazeColor.value.setHex(hazeHex);
    horizonDiscMat.uniforms.groundHazeColor.value.setHex(hazeHex);
    horizonDiscMat.uniforms.horizonColor.value.setHex(SKY_COLORS[tod].horizon);

    if (tod === "day") {
      baseOrbitalFogDensity = 0.00022;
      scene.background.setHex(0xbcd9f4);
      scene.fog.color.setHex(0xbcd9f4);
      scene.fog.density = fog(baseOrbitalFogDensity);
      ctrl.skyMat?.uniforms?.topColor?.value?.setHex(SKY_COLORS.day.top);
      ctrl.skyMat?.uniforms?.horizonColor?.value?.setHex(SKY_COLORS.day.horizon);
      ctrl.skyMat?.uniforms?.groundColor?.value?.setHex(SKY_COLORS.day.ground);
      hemi.color.setHex(0xe0f2fe);
      hemi.groundColor.setHex(0x6b6a63);
      hemi.intensity = 2.6;
      sun.color.setHex(0xfffbeb);
      sun.intensity = 3.6;
      sun.position.set(sunCenter.x + 450, sunCenter.y + 750, sunCenter.z + 350);
    } else if (tod === "sunset") {
      baseOrbitalFogDensity = 0.00034;
      scene.background.setHex(0xd97757);
      scene.fog.color.setHex(0xe08d68);
      scene.fog.density = fog(baseOrbitalFogDensity);
      ctrl.skyMat?.uniforms?.topColor?.value?.setHex(SKY_COLORS.sunset.top);
      ctrl.skyMat?.uniforms?.horizonColor?.value?.setHex(SKY_COLORS.sunset.horizon);
      ctrl.skyMat?.uniforms?.groundColor?.value?.setHex(SKY_COLORS.sunset.ground);
      hemi.color.setHex(0xfdba74);
      hemi.groundColor.setHex(0x4a3c3a);
      hemi.intensity = 2.0;
      sun.color.setHex(0xff7b29);
      sun.intensity = 3.2;
      sun.position.set(sunCenter.x - 700, sunCenter.y + 160, sunCenter.z + 420);
    } else {
      baseOrbitalFogDensity = 0.00022;
      scene.background.setHex(0x0b1326);
      scene.fog.color.setHex(0x0b1326);
      scene.fog.density = fog(baseOrbitalFogDensity);
      ctrl.skyMat?.uniforms?.topColor?.value?.setHex(SKY_COLORS.night.top);
      ctrl.skyMat?.uniforms?.horizonColor?.value?.setHex(SKY_COLORS.night.horizon);
      ctrl.skyMat?.uniforms?.groundColor?.value?.setHex(SKY_COLORS.night.ground);
      hemi.color.setHex(0x3a558c);
      hemi.groundColor.setHex(0x1d2740);
      hemi.intensity = 1.4;
      sun.color.setHex(0x6b8cff);
      sun.intensity = 1.1;
      sun.position.set(sunCenter.x + 320, sunCenter.y + 620, sunCenter.z - 260);
    }
    updateAerialFogDensity();
    // La niebla es la que decide hasta dónde se dibuja: con otra densidad, otro corte.
    markSceneVisibilityDirty();
    if (renderer.shadowMap.enabled) {
      renderer.shadowMap.needsUpdate = true;
    }

    for (const lm of ctrl.lampMaterials) {
      lm.emissiveIntensity = isNight ? 3.2 : 0.0;
      lm.color.setHex(isNight ? 0xffdfa0 : 0x64748b);
    }
    for (const halo of ctrl.lampHalos) {
      halo.visible = isNight;
    }
    for (const pl of ctrl.pointLights) {
      // Sixteen point lights are one of the most expensive things a ground-level frame can
      // carry; the street camera keeps only the headlights.
      pl.visible = isNight && ctrl.camMode !== "street";
      pl.intensity = pl.visible ? 2.8 : 0.0;
    }
    headlights.intensity = isNight && ctrl.camMode === "street" ? 5.2 : 0.0;
  }

  let lastViewportW = 0;
  let lastViewportH = 0;
  function resize(): void {
    const parent = canvasEl.parentElement;
    if (!parent) return;
    const w = parent.clientWidth || 800;
    const h = parent.clientHeight || 600;
    // `WebGLRenderer.setSize` resets the drawing buffer even when the size is unchanged, so
    // calling it on every frame was a hidden cost in the old animation loop.
    if (w === lastViewportW && h === lastViewportH) return;
    lastViewportW = w;
    lastViewportH = h;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }

  /** Zoom at street level is the field of view, so it is applied to the shared camera. */
  function applyCameraFov(fovDeg: number): void {
    if (Math.abs(camera.fov - fovDeg) < 1e-6) return;
    camera.fov = fovDeg;
    camera.updateProjectionMatrix();
  }

  /// Applies the per-mode budget: shadow pass, buffer scale, far plane and their fog.
  function applyRenderProfile(mode: CameraMode): void {
    const profile = renderProfileForMode(mode, window.devicePixelRatio || 1);
    const shadowsChanged = renderer.shadowMap.enabled !== profile.shadows;
    renderer.shadowMap.enabled = profile.shadows;
    sun.castShadow = profile.shadows;
    if (shadowsChanged) {
      // Shadow uniforms change the compiled program; ask three to rebuild them once per mode
      // switch instead of paying an invisible fallback every frame.
      worldGroup.traverse((node: any) => {
        if (!node.isMesh) return;
        const materials = Array.isArray(node.material) ? node.material : [node.material];
        for (const material of materials) {
          if (material) material.needsUpdate = true;
        }
      });
    }
    camera.far = profile.cameraFar;
    camera.updateProjectionMatrix();
    renderer.setPixelRatio(profile.pixelRatio);
    // At street level the aid ribbons and the AI line are one pass less.
    helpGroup.visible = ctrl.showAids && mode !== "street";
    lastViewportW = 0;
    lastViewportH = 0;
    resize();
    applyTimeOfDay(ctrl.tod);
    // El plano lejano y la niebla cambian con el modo: el reparto por distancia ya no vale.
    markSceneVisibilityDirty();
    pendingPerfLog = true;
  }

  /** Pide repetir el reparto por distancia de la escena en el siguiente fotograma. */
  function markSceneVisibilityDirty(): void {
    sceneVisibilityDirty = true;
  }

  /**
   * Reparte las mallas de la escena entre lo que se dibuja y lo que no, por distancia.
   *
   * Dos reglas: el LOD de cada trozo (árboles) sigue las ventanas que trae del `.kn5`, y nada que
   * esté detrás de la niebla de la cámara que toque se llega a dibujar —antes deja de verse, así
   * que no aparece ningún corte—. Con la cámara quieta el reparto sería el mismo, así que solo se
   * repite cuando se ha movido lo suficiente o cuando algo de la escena ha cambiado.
   */
  function refreshSceneVisibility(force = false): void {
    const moved = force || sceneVisibilityDirty || cameraMoved(lastVisibilityCamera, camera.position);
    if (!moved) return;
    sceneVisibilityDirty = false;
    lastVisibilityCamera = {
      x: camera.position.x,
      y: camera.position.y,
      z: camera.position.z,
    };
    const cullDistance = cullDistanceForFog(scene.fog ? scene.fog.density : 0);
    for (const child of worldGroup.children) {
      if (child.userData?.horizon) continue;
      let visible = true;
      const lodBox = child.userData?.lodBox as any;
      if (lodBox) {
        const lodIn = child.userData.lodIn || 0;
        const lodOut = child.userData.lodOut || 0;
        const dist = lodBox.distanceToPoint(camera.position);
        visible = dist >= lodIn && (lodOut <= 0 || dist <= lodOut);
      }
      if (visible) {
        const sphere = child.geometry?.boundingSphere;
        if (sphere) {
          visible =
            distanceToSphere(
              camera.position.x,
              camera.position.y,
              camera.position.z,
              sphere.center.x,
              sphere.center.y,
              sphere.center.z,
              sphere.radius
            ) <= cullDistance;
        }
      }
      child.visible = visible;
    }
  }

  /** The whole generated route, used for the stage progress readout. */
  function fullRouteSpline(): PreviewSplinePoint[] {
    return state.lastPreview?.ai_spline || [];
  }

  let lastProgressTextStr = "";
  /** Updates the "Progreso del tramo" readout from the camera position on the full route. */
  function updateRouteProgress(
    pos: readonly number[],
    roadLabel?: string,
    writeDom = true
  ): RouteProgress | null {
    const route = fullRouteSpline();
    if (route.length < 2) return null;
    const progress = routeProgress(route, pos, lastRouteProgressDist ?? undefined);
    lastRouteProgressDist = progress.distanceM;
    if (writeDom) {
      const roadSuffix = roadLabel ? ` · ${roadLabel}` : "";
      const textStr = `${progress.percent.toFixed(1)}%${roadSuffix}`;
      if (textStr !== lastProgressTextStr) {
        lastProgressTextStr = textStr;
        const progReadout = el("progress-readout");
        if (progReadout) progReadout.textContent = textStr;
      }
    }
    return progress;
  }

  let prevTime = performance.now();
  let lastTelSync = 0;
  let fpsFrames = 0;
  let fpsWindowStart = performance.now();
  let lastCameraMode: CameraMode | null = null;
  let lastStreetHudAt = 0;
  let lastHudText = "";
  let lastOrbitGroundX = Number.NaN;
  let lastOrbitGroundZ = Number.NaN;
  /** Filtered clearance ground under the aerial camera; see `lastOrbitGroundSample`. */
  let lastOrbitGroundY = Number.NaN;
  /** Raw ground sample under the aerial camera, taken only every 1.5 m of travel. */
  let lastOrbitGroundSample = Number.NaN;
  let pendingPerfLog = false;
  const _posBuf: [number, number, number] = [0, 0, 0];
  let lastConePush = 0;
  /** Aspect of the last viewport the viewer really had; the pane is hidden while the map shows. */
  let lastConeAspect = 16 / 9;

  /**
   * Hands the 2D map where this camera stands and looks, like the pegman of a street view. It runs
   * on the frame that already knows the pose, at a rate the map can follow; with no 3D scene there
   * is no camera to draw and the map keeps just its route.
   */
  function pushCameraCone(now: number): void {
    if (lastConePush > 0 && now - lastConePush < CAMERA_CONE_INTERVAL_MS) return;
    lastConePush = now;
    const preview = state.lastPreview;
    if (!preview) {
      updateCameraCone(null);
      return;
    }
    // Width of the canvas decides the horizontal opening; with the map in front, the pane has no
    // size at all, so the last real one is kept instead of a default that would widen the wedge.
    const pane = canvasEl.parentElement;
    if (pane && pane.clientWidth > 0 && pane.clientHeight > 0) {
      lastConeAspect = pane.clientWidth / pane.clientHeight;
    }
    const frame: CameraConeFrame = {
      x: camera.position.x,
      z: camera.position.z,
      aerialYawRad: ctrl.yaw,
      streetYawRad: ctrl.street.yaw,
      streetHeightAboveGroundM: ctrl.street.heightAboveGround,
      orbitDistanceM: ctrl.dist,
      fovDeg: camera.fov,
      aspect: lastConeAspect,
    };
    updateCameraCone(cameraCone(ctrl.camMode, frame, coneOrigin(preview)));
  }

  function animate(now: number): void {
    requestAnimationFrame(animate);
    const dt = Math.min(0.1, (now - prevTime) / 1000);
    prevTime = now;
    if (state.trayPaused3D || document.hidden) {
      return;
    }
    resize();
    const padInput = pollGamepad();

    const preview = state.lastPreview;
    const activeTag = document.activeElement?.tagName;
    const canFlyKeys =
      state.activeView !== "map" && activeTag !== "INPUT" && activeTag !== "TEXTAREA";
    let moveF = 0;
    let moveR = 0;
    let moveU = 0;
    if (canFlyKeys) {
      if (ctrl.keys["KeyW"] || ctrl.keys["ArrowUp"]) moveF += 1;
      if (ctrl.keys["KeyS"] || ctrl.keys["ArrowDown"]) moveF -= 1;
      if (ctrl.keys["KeyD"] || ctrl.keys["ArrowRight"]) moveR += 1;
      if (ctrl.keys["KeyA"] || ctrl.keys["ArrowLeft"]) moveR -= 1;
      // E/Space climb and Q/Ctrl go down, at street level and in the aerial view alike.
      if (ctrl.keys["KeyE"] || ctrl.keys["Space"]) moveU += 1;
      if (ctrl.keys["KeyQ"] || ctrl.keys["ControlLeft"] || ctrl.keys["ControlRight"]) {
        moveU -= 1;
      }
    }
    // R1 / L1 on a pad raise and lower the camera, like E / Q.
    moveU = Math.max(-1, Math.min(1, moveU + padInput.rise));
    const sprint = ctrl.keys["ShiftLeft"] || ctrl.keys["ShiftRight"];

    if (ctrl.camMode !== lastCameraMode) {
      lastCameraMode = ctrl.camMode;
      lastHudText = "";
    }

    if (ctrl.camMode === "aerial") {
      applyCameraFov(DEFAULT_FOV_DEG);
      const dampedAngles = dampLookAngles(
        { yaw: ctrl.yaw, pitch: ctrl.pitch },
        { yaw: goalYaw, pitch: goalPitch },
        dt,
        LOOK_DAMP_S
      );
      ctrl.yaw = dampedAngles.yaw;
      ctrl.pitch = dampedAngles.pitch;
      ctrl.dist = dampScalar(ctrl.dist, goalDist, dt, ZOOM_DAMP_S);

      const prevGoalX = goalTarget.x;
      const prevGoalY = goalTarget.y;
      const prevGoalZ = goalTarget.z;
      stepAerialFly(
        goalTarget,
        aerialFly,
        {
          forward: moveF,
          strafe: moveR,
          rise: moveU,
          speedMult: ctrl.moveSpeedMult,
          sprint,
        },
        ctrl.dist,
        ctrl.yaw,
        dt
      );
      ctrl.target.x += goalTarget.x - prevGoalX;
      ctrl.target.y += goalTarget.y - prevGoalY;
      ctrl.target.z += goalTarget.z - prevGoalZ;

      const targetDampTau = dragging && dragAction === "pan" ? TARGET_PAN_DAMP_S : ZOOM_DAMP_S;
      ctrl.target.x = dampScalar(ctrl.target.x, goalTarget.x, dt, targetDampTau);
      ctrl.target.y = dampScalar(ctrl.target.y, goalTarget.y, dt, targetDampTau);
      ctrl.target.z = dampScalar(ctrl.target.z, goalTarget.z, dt, targetDampTau);

      writeOrbitCameraPose(
        ctrl.target.x,
        ctrl.target.y,
        ctrl.target.z,
        ctrl.yaw,
        ctrl.pitch,
        ctrl.dist,
        _tmpOrbitPos,
        _tmpOrbitQuat
      );

      if (ctrl.buildingBoxes.length > 0) {
        const prevPos = hasPrevAerialCamPos ? prevAerialCamPos : _tmpOrbitPos;
        const pushed = resolveBuildingCollision(prevPos, _tmpOrbitPos, ctrl.buildingBoxes);
        const bx = pushed.x - _tmpOrbitPos.x;
        const by = pushed.y - _tmpOrbitPos.y;
        const bz = pushed.z - _tmpOrbitPos.z;
        if (Math.abs(bx) > 1e-6 || Math.abs(by) > 1e-6 || Math.abs(bz) > 1e-6) {
          ctrl.target.x += bx;
          ctrl.target.y += by;
          ctrl.target.z += bz;
          goalTarget.x += bx;
          goalTarget.y += by;
          goalTarget.z += bz;
          writeOrbitCameraPose(
            ctrl.target.x,
            ctrl.target.y,
            ctrl.target.z,
            ctrl.yaw,
            ctrl.pitch,
            ctrl.dist,
            _tmpOrbitPos,
            _tmpOrbitQuat
          );
        }
      }

      if (
        !Number.isFinite(lastOrbitGroundX) ||
        Math.abs(_tmpOrbitPos.x - lastOrbitGroundX) > 0.5 ||
        Math.abs(_tmpOrbitPos.z - lastOrbitGroundZ) > 0.5
      ) {
        lastOrbitGroundX = _tmpOrbitPos.x;
        lastOrbitGroundZ = _tmpOrbitPos.z;
        lastOrbitGroundSample = sampleGroundY(
          _tmpOrbitPos.x,
          _tmpOrbitPos.z,
          preview?.min_y ?? 0
        );
        if (!Number.isFinite(lastOrbitGroundY)) lastOrbitGroundY = lastOrbitGroundSample;
      }
      // Keep the camera strictly above terrain without altering yaw or pitch on zoom/pan.
      lastOrbitGroundY = followGround(lastOrbitGroundY, lastOrbitGroundSample, dt);
      const groundFloorY = Number.isFinite(lastOrbitGroundSample)
        ? Math.max(lastOrbitGroundY, lastOrbitGroundSample)
        : lastOrbitGroundY;
      const lift = orbitGroundLift(
        ctrl.target.y,
        ctrl.pitch,
        ctrl.dist,
        groundFloorY,
        MIN_ORBIT_GROUND_CLEARANCE_M
      );
      if (lift > 0) {
        ctrl.target.y += lift;
        goalTarget.y += lift;
        writeOrbitCameraPose(
          ctrl.target.x,
          ctrl.target.y,
          ctrl.target.z,
          ctrl.yaw,
          ctrl.pitch,
          ctrl.dist,
          _tmpOrbitPos,
          _tmpOrbitQuat
        );
      }
      prevAerialCamPos.x = _tmpOrbitPos.x;
      prevAerialCamPos.y = _tmpOrbitPos.y;
      prevAerialCamPos.z = _tmpOrbitPos.z;
      hasPrevAerialCamPos = true;

      camera.position.set(_tmpOrbitPos.x, _tmpOrbitPos.y, _tmpOrbitPos.z);
      camera.quaternion.set(
        _tmpOrbitQuat.x,
        _tmpOrbitQuat.y,
        _tmpOrbitQuat.z,
        _tmpOrbitQuat.w
      );
      updateAerialFogDensity();
      headlights.intensity = 0;
    } else if (ctrl.camMode === "street") {
      ctrl.fovDeg = dampScalar(ctrl.fovDeg, goalFovDeg, dt, ZOOM_DAMP_S);
      applyCameraFov(ctrl.fovDeg);
      const fovScale = fovScaledSensitivity(1, ctrl.fovDeg, DEFAULT_FOV_DEG);
      if (Math.abs(padInput.lookX) > 0) {
        goalStreetYaw = wrapAngleRad(goalStreetYaw - padInput.lookX * 1.8 * fovScale * dt);
      }
      if (Math.abs(padInput.lookY) > 0) {
        goalStreetPitch = clampPitchRad(goalStreetPitch - padInput.lookY * 1.2 * fovScale * dt);
      }
      const dampedStreet = dampLookAngles(
        { yaw: ctrl.street.yaw, pitch: ctrl.street.pitch },
        { yaw: goalStreetYaw, pitch: goalStreetPitch },
        dt,
        LOOK_DAMP_S
      );
      ctrl.street.yaw = dampedStreet.yaw;
      ctrl.street.pitch = dampedStreet.pitch;
      stepStreetCamera(
        ctrl.street,
        {
          forward: moveF + padInput.throttle - padInput.brake,
          strafe: moveR + padInput.steer,
          rise: moveU,
          speedMult: ctrl.moveSpeedMult,
          sprint,
        },
        dt,
        (x, z) => sampleGroundY(x, z, ctrl.street.groundY),
        ctrl.buildingBoxes
      );
      camera.position.set(
        ctrl.street.x,
        cameraY(ctrl.street),
        ctrl.street.z
      );
      writeFirstPersonQuaternion(ctrl.street.yaw, ctrl.street.pitch, _tmpFpQuat);
      camera.quaternion.set(_tmpFpQuat.x, _tmpFpQuat.y, _tmpFpQuat.z, _tmpFpQuat.w);

      _tmpLookDir.set(0, 0, -1).applyQuaternion(camera.quaternion);
      headlights.position.set(camera.position.x, camera.position.y - 0.3, camera.position.z);
      headlights.target.position.set(
        camera.position.x + _tmpLookDir.x * 20,
        camera.position.y + _tmpLookDir.y * 20 - 1.5,
        camera.position.z + _tmpLookDir.z * 20
      );
      headlights.intensity = ctrl.tod === "night" ? 4.8 : 0.0;

      if (now - lastStreetHudAt > 120) {
        lastStreetHudAt = now;
        _posBuf[0] = camera.position.x;
        _posBuf[1] = camera.position.y;
        _posBuf[2] = camera.position.z;
        const roadLabel = currentRoadLabel(_posBuf);
        const progress = updateRouteProgress(_posBuf, roadLabel, true);
        const realAlt = (preview ? preview.base_elevation_m : 0) + ctrl.street.groundY;
        const routeReadout = progress ? ` · ${progress.percent.toFixed(1)}%` : "";
        const nextHud = t("viewer.street.hud", {
          height: ctrl.street.heightAboveGround.toFixed(1),
          road: roadLabel ? ` · ${roadLabel}` : "",
          alt: realAlt.toFixed(1),
          route: routeReadout,
        });
        if (nextHud !== lastHudText) {
          lastHudText = nextHud;
          setPlainText(el("hud-metrics"), nextHud);
        }
      }

      // Rising all the way up hands the view back to the orbit without moving the camera.
      if (reachedAerialHeight(ctrl.street)) {
        backToAerial();
      }
    }

    pushCameraCone(now);

    if (state.activeView !== "map" && now - lastTelSync > 250) {
      lastTelSync = now;
      update3DTelemetryPopover();
    }

    // Spread pending GPU texture uploads across frames to prevent hitches when entering new areas.
    textureUploadQueue.drainFrame((tex) => {
      renderer.initTexture(tex);
    });

    // Con la cámara quieta, recolocar el cielo y repetir el reparto por distancia no cambia nada
    // de lo que se ve: solo gasta CPU. Se hace cuando la cámara se ha movido lo suficiente.
    const cameraShifted = cameraMoved(lastSkyCamera, camera.position, SKY_FOLLOW_STEP_M);
    if (cameraShifted) {
      lastSkyCamera = {
        x: camera.position.x,
        y: camera.position.y,
        z: camera.position.z,
      };
    }

    // La cúpula del cielo y el disco del horizonte viajan con la cámara y caben en el plano
    // lejano. Con la cámara quieta no hay nada que recolocar: se repite solo si se ha movido.
    if (cameraShifted) {
      const skyScale = (camera.far * 0.85) / 12000;
      skyDome.position.copy(camera.position);
      skyDome.scale.setScalar(skyScale);
      horizonDisc.position.set(camera.position.x, lastHorizonFloorY, camera.position.z);
      horizonDisc.scale.setScalar(camera.far * 0.84);
      horizonDisc.visible =
        ctrl.camMode !== "street" || lastHorizonFloorY < camera.position.y - 0.5;
    }

    refreshSceneVisibility(cameraShifted);

    const renderStart = performance.now();
    renderer.render(scene, camera);
    const submitMs = performance.now() - renderStart;
    const renderInfo = renderer.info.render;
    if (pendingPerfLog) {
      pendingPerfLog = false;
      if (ctrl.camMode === "street") {
        const profile = renderProfileForMode("street", window.devicePixelRatio || 1);
        appendLog(
          t("viewer.perf.street", {
            calls: renderInfo.calls,
            triangles: formatTriangles(renderInfo.triangles),
            ms: submitMs.toFixed(1),
            pixelRatio: profile.pixelRatio.toFixed(2),
            far: profile.cameraFar,
          })
        );
      }
    }

    fpsFrames += 1;
    if (now - fpsWindowStart >= 500) {
      const fps = (fpsFrames * 1000) / (now - fpsWindowStart);
      fpsFrames = 0;
      fpsWindowStart = now;
      const fpsEl = el("viewer-fps");
      if (fpsEl) {
        fpsEl.textContent = t("viewer.fps", {
          fps: fps.toFixed(0),
          calls: renderInfo.calls,
          triangles: formatTriangles(renderInfo.triangles),
          ms: submitMs.toFixed(1),
        });
      }
    }
  }

  function formatTriangles(count: number): string {
    return count >= 1000 ? `${(count / 1000).toFixed(1)}k` : String(count);
  }

  function openRealGoogleStreetView(): void {
    const preview = state.lastPreview;
    if (!preview) {
      appendLog(t("view.log.needsPreview.gsv"));
      return;
    }

    let x = 0;
    let z = 0;
    let dx = 0;
    let dz = -1;
    let pitchDeg = 0;

    if (ctrl.camMode === "street") {
      x = ctrl.street.x;
      z = ctrl.street.z;
      dx = -Math.sin(ctrl.street.yaw);
      dz = -Math.cos(ctrl.street.yaw);
      pitchDeg = (ctrl.street.pitch * 180) / Math.PI;
    } else {
      x = ctrl.target.x;
      z = ctrl.target.z;
      dx = -Math.sin(ctrl.yaw);
      dz = -Math.cos(ctrl.yaw);
    }

    const lat = preview.origin_lat - z / preview.meters_per_deg_lat;
    const lon = preview.origin_lon + x / preview.meters_per_deg_lon;
    const heading = ((Math.atan2(dx, -dz) * 180) / Math.PI + 360) % 360;
    const pitch = Math.max(-80, Math.min(80, Math.round(pitchDeg)));
    const url = `https://www.google.com/maps/@?api=1&map_action=pano&viewpoint=${lat.toFixed(6)},${lon.toFixed(6)}&heading=${heading.toFixed(1)}&pitch=${pitch}`;

    setStatus(`Street View 360: ${lat.toFixed(5)}, ${lon.toFixed(5)} (${heading.toFixed(0)} deg)`);
    appendLog(t("view.log.gsv", { url }));
    apiFetch("/api/open-url", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ url }),
    }).catch(() => {});
  }

  requestAnimationFrame(animate);
  wireInputControls();
  threeState = {
    scene,
    worldGroup,
    lightGroup,
    helpGroup,
    camera,
    ctrl,
    sampleGroundY,
    applyTimeOfDay,
    applyRenderProfile,
    setAidsEnabled,
    fitShadowsTo,
    setRoadOverlayVisible,
    updateCameraUi: syncCameraUi,
    turnAround,
    setSpawnAtCurrentCamera,
    setSpawnAtClientPoint,
    openRealGoogleStreetView,
    dropHereAtClientPoint,
    dropHereAtViewCenter,
    dropHereAtLatLon,
    backToAerial,
    refreshTexts: () => {
      // The loop only writes a label when it changes: forgetting the last one is enough.
      lastDeviceLabel = "";
      lastPadStatus = "";
      lastHudText = "";
      renderCalibrationUi();
      updateCameraHudLabel();
      update3DTelemetryPopover();
    },
    updateCameraHudLabel,
    update3DTelemetryPopover,
    resetViewForPreview(targetY: number, dist: number): void {
      ctrl.target.set(0, targetY, 0);
      ctrl.dist = dist;
      lastOrbitGroundX = Number.NaN;
      lastOrbitGroundZ = Number.NaN;
      lastOrbitGroundY = Number.NaN;
      lastOrbitGroundSample = Number.NaN;
      syncCameraGoals();
      // Escena nueva (o vista reiniciada): el reparto por distancia se hace otra vez entero.
      markSceneVisibilityDirty();
    },
  };
  return threeState;
}

/// URL de una textura del `.kn5` en la escena registrada por el servidor local.
function previewTextureUrl(sceneId: number, name: string): string {
  return `/api/preview/texture?id=${sceneId}&name=${encodeURIComponent(name)}`;
}

/// Filtrado anisotrópico de las texturas de suelo (calzada, terreno, acera).
///
/// Son las que se ven de refilón: sin anisotropía la calzada se emborrona a pocos metros. El resto
/// de la escena se mira casi de frente y con la mitad de muestras se ve igual, y cuesta la mitad.
const GROUND_ANISOTROPY = 8;
const PROP_ANISOTROPY = 4;

/// Ajustes de una textura del `.kn5`, sin depender de three.
///
/// El `.kn5` guarda las UV con la fila 0 de la imagen arriba (convención DirectX: `v0` es la
/// primera fila, como en `tree_atlas_uv` o `sign_atlas_uv`) y three da la vuelta a las texturas
/// por defecto. Sin `flipY = false` los árboles salen boca abajo y las señales, del revés.
///
/// Los mipmaps no se tocan: en three vienen pedidos por defecto (`generateMipmaps`, filtro
/// trilineal) y son los que evitan que una textura de 512 px se muestree entera en cada píxel
/// lejano. Lo que sí se ajusta aquí es el filtrado anisotrópico, que se paga por píxel.
export function kn5TextureSettings(
  colorData: boolean,
  anisotropy = PROP_ANISOTROPY
): Record<string, unknown> {
  const settings: Record<string, unknown> = {
    flipY: false,
    anisotropy,
  };
  if (colorData) {
    settings.colorSpace = "srgb";
  }
  return settings;
}

/// Resumen de las texturas de la escena que se van cargando, para poder contarlas.
interface TextureBudget {
  count: number;
  pixels: number;
  largestName: string;
  largestWidth: number;
  largestHeight: number;
}
let textureBudget: TextureBudget | null = null;

function startTextureBudget(): void {
  textureBudget = { count: 0, pixels: 0, largestName: "", largestWidth: 0, largestHeight: 0 };
}

function recordTextureBudget(name: string, width: number, height: number): void {
  if (!textureBudget) return;
  textureBudget.count += 1;
  textureBudget.pixels += width * height;
  if (width * height > textureBudget.largestWidth * textureBudget.largestHeight) {
    textureBudget.largestName = name;
    textureBudget.largestWidth = width;
    textureBudget.largestHeight = height;
  }
}

/**
 * Cierra la cuenta de texturas cuando ya no queda ninguna por cargar.
 *
 * Se mide en memoria de GPU (RGBA de 8 bits más la tercera parte que añaden los mipmaps), que es
 * lo que ocupa de verdad la escena, y se queda en el registro para poder compararlo.
 */
function logTextureBudget(): void {
  if (!textureBudget || textureBudget.count === 0) return;
  if (pendingTextureRequests.length > 0 || inFlightTextureLoads > 0) return;
  const budget = textureBudget;
  textureBudget = null;
  const megabytes = (budget.pixels * 4 * (4 / 3)) / (1024 * 1024);
  appendLog(
    t("view.log.textures", {
      count: budget.count,
      mb: megabytes.toFixed(1),
      name: budget.largestName || "—",
      width: budget.largestWidth,
      height: budget.largestHeight,
    })
  );
}

let sharedDiffusePlaceholder: any = null;
let sharedNormalPlaceholder: any = null;
const textureLoader = new THREE.TextureLoader();

function getPlaceholderTexture(colorData: boolean): any {
  if (colorData) {
    if (!sharedDiffusePlaceholder) {
      const data = new Uint8Array([208, 212, 216, 255]);
      const tex = new THREE.DataTexture(data, 1, 1);
      if (THREE.SRGBColorSpace !== undefined) {
        tex.colorSpace = THREE.SRGBColorSpace;
      }
      tex.wrapS = THREE.RepeatWrapping;
      tex.wrapT = THREE.RepeatWrapping;
      tex.needsUpdate = true;
      tex.userData.sharedPlaceholder = true;
      sharedDiffusePlaceholder = tex;
    }
    return sharedDiffusePlaceholder;
  }
  if (!sharedNormalPlaceholder) {
    const data = new Uint8Array([128, 128, 255, 255]);
    const tex = new THREE.DataTexture(data, 1, 1);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.needsUpdate = true;
    tex.userData.sharedPlaceholder = true;
    sharedNormalPlaceholder = tex;
  }
  return sharedNormalPlaceholder;
}

/// Queue a `.kn5` texture with bounded network concurrency and staggered GPU upload.
function queueKn5Texture(
  sceneId: number,
  loadGen: number,
  name: string | null,
  colorData: boolean,
  targetMaterials: any[],
  slot: "map" | "normalMap",
  uvScale: number,
  priority = 0,
  anisotropy = PROP_ANISOTROPY
): void {
  if (!name) return;
  const settings = kn5TextureSettings(colorData, anisotropy);
  const url = previewTextureUrl(sceneId, name);
  pendingTextureRequests.push(() => {
    if (loadGen !== activeTextureLoadGen) {
      inFlightTextureLoads = Math.max(0, inFlightTextureLoads - 1);
      pumpTextureLoads();
      return;
    }
    textureLoader.load(
      url,
      (texture: any) => {
        inFlightTextureLoads = Math.max(0, inFlightTextureLoads - 1);
        pumpTextureLoads();
        if (loadGen !== activeTextureLoadGen) {
          texture.dispose?.();
          return;
        }
        texture.wrapS = THREE.RepeatWrapping;
        texture.wrapT = THREE.RepeatWrapping;
        texture.anisotropy = settings.anisotropy as number;
        texture.flipY = settings.flipY as boolean;
        if (uvScale !== 1) {
          texture.repeat.set(uvScale, uvScale);
        }
        if (colorData && THREE.SRGBColorSpace !== undefined) {
          texture.colorSpace = THREE.SRGBColorSpace;
        }
        textureUploadQueue.enqueue({
          sceneId: loadGen,
          texture,
          priority,
          apply: () => {
            if (loadGen !== activeTextureLoadGen) {
              texture.dispose?.();
              return;
            }
            let needsShadowRefresh = false;
            for (const mat of targetMaterials) {
              // The material was compiled without this map; adding one changes its shader defines
              // (USE_MAP, USE_NORMALMAP...), so it must be recompiled or the texture is ignored.
              if (mat[slot] !== texture) {
                mat[slot] = texture;
                mat.needsUpdate = true;
              }
              if (mat.alphaTest > 0) needsShadowRefresh = true;
            }
            if (needsShadowRefresh && threeState) {
              // Alpha-tested foliage shadows need one refresh once the real alpha mask arrives.
              const rdr = (threeState.scene as any)?.userData?.rendererRef;
              if (rdr) rdr.shadowMap.needsUpdate = true;
            }
            if (slot === "map") {
              const image = texture.image as { width?: number; height?: number } | undefined;
              if (image?.width && image?.height) {
                recordTextureBudget(name, image.width, image.height);
                logTextureBudget();
              }
            }
          },
        });
      },
      undefined,
      () => {
        inFlightTextureLoads = Math.max(0, inFlightTextureLoads - 1);
        pumpTextureLoads();
      }
    );
  });
}

/// Attaches outer-edge height tapering and horizon-haze blending to distant terrain materials so
/// the far terrain ring dissolves into the horizon disc instead of ending in a cut-off plateau.
function makeHorizonEdgeMaterial(baseMaterial: any): any {
  // `textureTargets` holds the material itself, and `Material.copy` deep-copies `userData` through
  // JSON: cloning with it inside throws on the cycle and aborts the whole scene build (no textures
  // requested, no ground meshes). Clone without it and share the same list afterwards.
  const targets = baseMaterial.userData.textureTargets;
  delete baseMaterial.userData.textureTargets;
  let mat: any;
  try {
    mat = baseMaterial.clone();
  } finally {
    baseMaterial.userData.textureTargets = targets;
  }
  mat.userData.textureTargets = targets;
  if (Array.isArray(mat.userData.textureTargets)) {
    mat.userData.textureTargets.push(mat);
  }
  mat.customProgramCacheKey = () => "terracorsa-horizon-edge-v1";
  mat.onBeforeCompile = (shader: any) => {
    shader.uniforms.uWorldBounds = horizonFadeUniforms.uWorldBounds;
    shader.uniforms.uFadeWidth = horizonFadeUniforms.uFadeWidth;
    shader.uniforms.uHorizonY = horizonFadeUniforms.uHorizonY;
    shader.uniforms.uHazeColor = horizonFadeUniforms.uHazeColor;

    shader.vertexShader =
      "uniform vec4 uWorldBounds;\nuniform float uFadeWidth;\nuniform float uHorizonY;\nvarying float vHorizonEdge;\n" +
      shader.vertexShader.replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vec4 tcWorldPos = modelMatrix * vec4( transformed, 1.0 );
        float tcEdgeDist = min(
          min( tcWorldPos.x - uWorldBounds.x, uWorldBounds.z - tcWorldPos.x ),
          min( tcWorldPos.z - uWorldBounds.y, uWorldBounds.w - tcWorldPos.z )
        );
        float tcEdgeT = 1.0 - smoothstep( 0.0, max( 1.0, uFadeWidth ), tcEdgeDist );
        vHorizonEdge = tcEdgeT;
        transformed.y = mix( transformed.y, uHorizonY, tcEdgeT * 0.92 );`
      );

    shader.fragmentShader =
      "uniform vec3 uHazeColor;\nvarying float vHorizonEdge;\n" +
      shader.fragmentShader.replace(
        "#include <fog_fragment>",
        `#include <fog_fragment>
        gl_FragColor.rgb = mix( gl_FragColor.rgb, uHazeColor, clamp( vHorizonEdge, 0.0, 1.0 ) );`
      );
  };
  return mat;
}

/// Traduce un material del `.kn5` a su equivalente de three.
///
/// El shader de AC no se emula: se copian las texturas que lleva, el alfa probado de `ksTree`,
/// el mapa de normales de `ksPerPixelNM` (convención DirectX) y su repetición de UV.
function buildKn5Material(
  material: PreviewMaterial,
  sceneId: number,
  loadGen: number,
  priority = 0
): any {
  const params: any = {
    roughness: Math.min(1, Math.max(0.18, 1 - material.specular * 1.8)),
    metalness: material.specular > 0.3 ? 0.22 : 0.0,
    side: THREE.DoubleSide,
  };
  if (material.diffuse_texture) {
    const placeholder = getPlaceholderTexture(true);
    params.map = placeholder;
  }
  if (material.alpha_tested) {
    params.alphaTest = 0.4;
    params.transparent = false;
  } else if (material.blend === "alpha_blend") {
    params.transparent = true;
    params.opacity = 0.85;
  }
  if (material.normal_texture) {
    params.normalMap = getPlaceholderTexture(false);
    params.normalScale = new THREE.Vector2(1, 1);
  }
  const [er, eg, eb] = material.emissive;
  if (er + eg + eb > 0) {
    params.emissive = new THREE.Color(er, eg, eb);
    params.emissiveIntensity = 1.0;
  }
  const threeMat = new THREE.MeshStandardMaterial(params);
  const targets: any[] = [threeMat];
  threeMat.userData.textureTargets = targets;
  const anisotropy = isGroundMaterial(material.name) ? GROUND_ANISOTROPY : PROP_ANISOTROPY;
  if (material.diffuse_texture) {
    queueKn5Texture(
      sceneId,
      loadGen,
      material.diffuse_texture,
      true,
      targets,
      "map",
      material.uv_scale,
      priority,
      anisotropy
    );
  }
  if (material.normal_texture) {
    queueKn5Texture(
      sceneId,
      loadGen,
      material.normal_texture,
      false,
      targets,
      "normalMap",
      material.uv_scale,
      priority + 100,
      anisotropy
    );
  }
  return threeMat;
}

/// Junta en una sola geometría todas las mallas que comparten material.
///
/// Son las mismas mallas del `.kn5`, solo que en un único `BufferGeometry` para que un pueblo de
/// cuatro mil mallas se dibuje con una llamada por material y no con cuatro mil.
function mergeMaterialGeometry(buffers: ArrayBuffer, meshes: PreviewMesh[]): any {
  let vertexCount = 0;
  let indexCount = 0;
  for (const mesh of meshes) {
    vertexCount += mesh.vertex_count;
    indexCount += mesh.index_count;
  }
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Float32Array(vertexCount * 3);
  const uvs = new Float32Array(vertexCount * 2);
  const indices =
    vertexCount > 65535 ? new Uint32Array(indexCount) : new Uint16Array(indexCount);
  let vertexOffset = 0;
  let indexOffset = 0;
  for (const mesh of meshes) {
    positions.set(
      new Float32Array(buffers, mesh.position_byte_offset, mesh.vertex_count * 3),
      vertexOffset * 3
    );
    normals.set(
      new Float32Array(buffers, mesh.normal_byte_offset, mesh.vertex_count * 3),
      vertexOffset * 3
    );
    uvs.set(
      new Float32Array(buffers, mesh.uv_byte_offset, mesh.vertex_count * 2),
      vertexOffset * 2
    );
    const source = new Uint32Array(buffers, mesh.index_byte_offset, mesh.index_count);
    for (let i = 0; i < mesh.index_count; i++) {
      indices[indexOffset + i] = source[i] + vertexOffset;
    }
    vertexOffset += mesh.vertex_count;
    indexOffset += mesh.index_count;
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
  geometry.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.computeBoundingSphere();
  return geometry;
}

/// Suelta la geometría y los materiales de un grupo antes de volver a montar la escena.
function disposeGroup(group: any): void {
  const disposedMaterials = new Set<any>();
  const disposedTextures = new Set<any>();
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    child.traverse?.((node: any) => {
      if (node.geometry?.dispose) node.geometry.dispose();
      const materials = Array.isArray(node.material) ? node.material : [node.material];
      for (const material of materials) {
        if (!material || disposedMaterials.has(material)) continue;
        disposedMaterials.add(material);
        for (const slot of ["map", "normalMap", "emissiveMap"]) {
          const texture = material[slot];
          if (
            texture?.dispose &&
            !texture.userData?.sharedPlaceholder &&
            !disposedTextures.has(texture)
          ) {
            disposedTextures.add(texture);
            texture.dispose();
          }
        }
        material.dispose?.();
      }
    });
  }
}

/// Materiales que llevan encima la ortofoto: son los únicos que se repintan al recuperar teselas.
const ORTHO_MATERIALS = new Set(["mat_grass", "terrain"]);
const SHADOW_MATERIALS = new Set(["mat_facade", "mat_facade_ochre", "mat_facade_salmon", "mat_roof", "mat_wall", "mat_tree"]);

export async function render3DPreview(preview: PreviewData): Promise<void> {
  if (!preview) return;
  const altRange = `${(preview.base_elevation_m + preview.min_y).toFixed(0)}m .. ${(preview.base_elevation_m + preview.max_y).toFixed(0)}m`;
  const stats = el("preview-stats");
  if (stats) {
    const triangles = preview.meshes.reduce((acc, m) => acc + Math.floor(m.index_count / 3), 0);
    setText(stats, "view.stats", {
      meshes: preview.meshes.length,
      tris: (triangles / 1000).toFixed(1),
      materials: preview.materials.length,
      trees: preview.tree_count,
      altitude: altRange,
    });
  }

  const st = ensureThreeScene();
  if (!st) return;
  const { worldGroup, lightGroup, ctrl, helpGroup } = st;

  disposeGroup(worldGroup);
  disposeGroup(lightGroup);
  disposeGroup(ctrl.roadOverlayGroup);
  if (ctrl.startMarker) {
    helpGroup.remove(ctrl.startMarker);
    ctrl.startMarker = null;
  }
  ctrl.groundMeshes = [];
  ctrl.groundFootprint = null;
  ctrl.buildingBoxes = [];
  ctrl.lampMaterials = [];
  ctrl.lampHalos = [];
  ctrl.pointLights = [];
  resetRouteProgressTracking(0);
  activePreviewSceneId += 1;
  activeTextureLoadGen += 1;
  const loadGen = activeTextureLoadGen;
  pendingTextureRequests = [];
  inFlightTextureLoads = 0;
  textureUploadQueue.clear();

  const sceneId = preview.scene_id ?? 0;
  startTextureBudget();
  const tScene = performance.now();
  let buffers: ArrayBuffer = new ArrayBuffer(0);
  if (sceneId) {
    try {
      const response = await apiFetch(`/api/preview/scene.bin?id=${sceneId}`);
      if (!response.ok) {
        appendLog(t("view.log.expired", { status: response.status }));
        return;
      }
      buffers = await response.arrayBuffer();
    } catch (error) {
      appendLog(t("view.log.sceneFailed", { message: String(error) }));
      return;
    }
  }
  appendLog(
    t("view.log.buffer", {
      mb: (buffers.byteLength / (1024 * 1024)).toFixed(1),
      ms: (performance.now() - tScene).toFixed(0),
    })
  );
  const tMount = performance.now();

  // Un grupo por material, trozo de `.kn5` y sector: cada grupo es una llamada de dibujo.
  const groups = planSceneGroups(preview.meshes || [], buffers);
  const budget = planBudget(groups, (preview.meshes || []).length);

  const materialByName = new Map<string, any>();
  for (const material of preview.materials || []) {
    materialByName.set(material.name, material);
  }
  const threeMaterialByName = new Map<string, any>();
  const horizonMaterialByName = new Map<string, any>();
  let fallbackMaterial: any = null;
  for (const group of groups) {
    const name = group.material;
    const isHorizon = isHorizonChunk(group.meshes[0]?.chunk);
    let baseMaterial = threeMaterialByName.get(name);
    if (!baseMaterial) {
      const material = materialByName.get(name);
      if (material) {
        baseMaterial = buildKn5Material(
          material,
          sceneId,
          loadGen,
          isHorizon ? 500 : isGroundMaterial(name) ? 10 : 50
        );
      } else {
        fallbackMaterial ??= new THREE.MeshStandardMaterial({ side: THREE.DoubleSide });
        baseMaterial = fallbackMaterial;
      }
      threeMaterialByName.set(name, baseMaterial);
    }
    let meshMaterial = baseMaterial;
    if (isHorizon) {
      let hMat = horizonMaterialByName.get(name);
      if (!hMat) {
        hMat = makeHorizonEdgeMaterial(baseMaterial);
        horizonMaterialByName.set(name, hMat);
      }
      meshMaterial = hMat;
    }
    const geometry = mergeMaterialGeometry(buffers, group.meshes);
    const mesh = new THREE.Mesh(geometry, meshMaterial);
    mesh.userData.kn5Material = name;
    mesh.userData.kn5Diffuse = materialByName.get(name)?.diffuse_texture ?? "";
    // El horizonte (`terrain_far.kn5`) no proyecta ni recibe sombras, igual que en el juego, y
    // no cuenta para el volumen del mapa de sombras.
    mesh.userData.horizon = isHorizon;
    mesh.receiveShadow = !isHorizon && (isGroundMaterial(name) || SHADOW_MATERIALS.has(name));
    mesh.castShadow = SHADOW_MATERIALS.has(name);
    if (group.lodIn > 0 || group.lodOut > 0) {
      geometry.computeBoundingBox();
      if (geometry.boundingBox) {
        mesh.userData.lodIn = group.lodIn;
        mesh.userData.lodOut = group.lodOut;
        mesh.userData.lodBox = geometry.boundingBox.clone();
      }
    }
    worldGroup.add(mesh);
    if (!isHorizon && isGroundMaterial(name)) ctrl.groundMeshes.push(mesh);
  }
  ctrl.buildingBoxes = extractBuildingBoxes(buffers, preview.meshes || [], preview.buildings);
  pumpTextureLoads();
  appendLog(
    t("view.log.scene", {
      meshes: preview.meshes.length,
      calls: budget.drawCalls,
      sector: RENDER_SECTOR_M,
      tris: (budget.triangles / 1000).toFixed(1),
      materials: budget.materials.length,
      mb: ((preview.scene_bytes || 0) / (1024 * 1024)).toFixed(1),
    })
  );
  appendLog(t("view.log.mount", { ms: (performance.now() - tMount).toFixed(0) }));

  // El mapa de sombras se ajusta al volumen real de la escena: fuera de él, los tejados se
  // sombreaban a sí mismos. Además guardamos las cajas XZ de cada loseta del suelo y los límites
  // totales del paisaje para el faldón y el difuminado del horizonte.
  const sceneMin = [Infinity, Infinity, Infinity];
  const sceneMax = [-Infinity, -Infinity, -Infinity];
  const fullMin = [Infinity, Infinity, Infinity];
  const fullMax = [-Infinity, -Infinity, -Infinity];
  const groundBoxes: GroundFootprint[] = [];
  for (const mesh of worldGroup.children) {
    const geometry = mesh.geometry;
    geometry.computeBoundingBox();
    const box = geometry.boundingBox;
    if (!box) continue;
    if (!mesh.userData?.horizon && isGroundMaterial(String(mesh.userData?.kn5Material ?? ""))) {
      mesh.userData.xzBounds = [box.min.x, box.min.z, box.max.x, box.max.z];
      groundBoxes.push({ minX: box.min.x, minZ: box.min.z, maxX: box.max.x, maxZ: box.max.z });
    }
    for (let axis = 0; axis < 3; axis++) {
      fullMin[axis] = Math.min(fullMin[axis], box.min.getComponent(axis));
      fullMax[axis] = Math.max(fullMax[axis], box.max.getComponent(axis));
    }
    if (mesh.userData?.horizon) continue;
    for (let axis = 0; axis < 3; axis++) {
      sceneMin[axis] = Math.min(sceneMin[axis], box.min.getComponent(axis));
      sceneMax[axis] = Math.max(sceneMax[axis], box.max.getComponent(axis));
    }
  }
  if (Number.isFinite(fullMin[0])) {
    const spanX = fullMax[0] - fullMin[0];
    const spanZ = fullMax[2] - fullMin[2];
    const floorY = (Number.isFinite(fullMin[1]) ? fullMin[1] : preview.min_y) - 1.5;
    lastHorizonFloorY = floorY;
    horizonFadeUniforms.uWorldBounds.value.set(fullMin[0], fullMin[2], fullMax[0], fullMax[2]);
    horizonFadeUniforms.uFadeWidth.value = horizonEdgeMargin(spanX, spanZ);
    horizonFadeUniforms.uHorizonY.value = floorY;
  } else {
    lastHorizonFloorY = preview.min_y - 1.5;
    horizonFadeUniforms.uHorizonY.value = lastHorizonFloorY;
  }
  if (Number.isFinite(sceneMin[0])) {
    st.fitShadowsTo(sceneMin, sceneMax);
  }
  // Fuera de la huella del terreno no hay suelo que muestrear: la cota mínima pasa a ser la del
  // borde más cercano, así que la vista no se cuela por debajo del mapa.
  ctrl.groundFootprint = unionFootprint(groundBoxes);

  // Capa de ayuda: la línea que sigue la IA y la baliza de salida, no forman parte del .kn5.
  const spline = preview.ai_spline || [];
  if (spline.length >= 2) {
    const points = spline.map((p) => new THREE.Vector3(p.pos[0], p.pos[1] + 0.35, p.pos[2]));
    const line = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(points),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 })
    );
    helpGroup.add(line);

    const p0 = spline[0];
    const beacon = new THREE.Mesh(
      new THREE.CylinderGeometry(0.42, 0.85, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.55 })
    );
    beacon.position.set(p0.pos[0], p0.pos[1] + 8.0, p0.pos[2]);
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(3.0, 4.6, 28),
      new THREE.MeshBasicMaterial({
        color: 0xfbbf24,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.9,
      })
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(p0.pos[0], p0.pos[1] + 0.25, p0.pos[2]);
    helpGroup.add(beacon, ring);

    ctrl.street = landCamera(
      p0.pos[0],
      p0.pos[2],
      p0.pos[1],
      Math.atan2(-p0.dir[0], -p0.dir[2])
    );
  }

  // Cintas de calles conducibles (solo ayuda: el asfalto real ya viene del .kn5).
  const buildRoadOverlayRibbon = (
    roads: PreviewRoadLine[],
    colorHex: number,
    opacity: number,
    yLift: number
  ) => {
    const positions: number[] = [];
    const indices: number[] = [];
    for (const road of roads) {
      if (!road.points || road.points.length < 2) continue;
      const halfWidth = Math.max(1.8, (road.width_m || 6.0) * 0.45);
      const base = positions.length / 3;
      for (let i = 0; i < road.points.length; i++) {
        const previous = road.points[Math.max(0, i - 1)];
        const next = road.points[Math.min(road.points.length - 1, i + 1)];
        const tx = next[0] - previous[0];
        const tz = next[2] - previous[2];
        const length = Math.hypot(tx, tz) || 1;
        const rx = (-tz / length) * halfWidth;
        const rz = (tx / length) * halfWidth;
        const point = road.points[i];
        positions.push(point[0] - rx, point[1] + yLift, point[2] - rz);
        positions.push(point[0] + rx, point[1] + yLift, point[2] + rz);
        if (i < road.points.length - 1) {
          const v0 = base + i * 2;
          indices.push(v0, v0 + 1, v0 + 2, v0 + 1, v0 + 3, v0 + 2);
        }
      }
    }
    if (!indices.length) return;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geometry.setIndex(indices);
    const material = new THREE.MeshBasicMaterial({
      color: colorHex,
      transparent: true,
      opacity,
      depthWrite: false,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: -6,
      polygonOffsetUnits: -6,
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.renderOrder = 6;
    ctrl.roadOverlayGroup.add(mesh);
  };

  const allRoads = preview.driveable_roads || [];
  if (allRoads.length) {
    buildRoadOverlayRibbon(allRoads.filter((r) => !r.is_main_route), 0x38bdf8, 0.38, 0.32);
    buildRoadOverlayRibbon(allRoads.filter((r) => r.is_main_route), 0x34d399, 0.52, 0.38);
  }
  ctrl.roadOverlayGroup.visible = ctrl.camMode === "aerial" && ctrl.showRoadOverlay;
  helpGroup.visible = ctrl.showAids && ctrl.camMode !== "street";

  // Sin farolas inventadas: las del juego llegan como geometría de `mat_lamp`. Solo se encienden
  // luces puntuales de noche, como pide la escena de AC.
  if (ctrl.tod === "night") {
    for (const light of preview.street_lights || []) {
      if (ctrl.pointLights.length >= 16) break;
      const point = new THREE.PointLight(
        0xffb85c,
        0,
        (light.range_m || 35) * 1.5,
        1.35
      );
      point.position.set(light.pos[0], light.pos[1], light.pos[2]);
      ctrl.pointLights.push(point);
      lightGroup.add(point);
    }
  }

  const initialTargetY = (preview.min_y + preview.max_y) * 0.5;
  if (st.resetViewForPreview) {
    st.resetViewForPreview(initialTargetY, 650);
  } else {
    ctrl.target.set(0, initialTargetY, 0);
    ctrl.dist = 650;
  }

  st.applyTimeOfDay(ctrl.tod);
  st.updateCameraHudLabel();
  st.update3DTelemetryPopover();
}

/// Cambia la foto aérea de una loseta del terreno por una recién recompuesta.
///
/// Con `textureName` solo se repinta el material que lleva exactamente esa textura; sin él se
/// repintan todos los materiales de ortofoto (`mat_grass` y `terrain`). La geometría, la cámara y
/// la luz siguen como estaban, así que no hay parpadeo. Devuelve `false` si no había ninguna
/// superficie con esa textura.
export function refreshTerrainTexture(url: string, textureName?: string): boolean {
  const st = ensureThreeScene();
  if (!st) return false;
  let replaced = 0;
  const seen = new Set<any>();
  st.worldGroup.traverse((node: any) => {
    if (!node.isMesh || !node.material) return;
    const kn5Name = String(node.userData?.kn5Material ?? "");
    const kn5Diffuse = String(node.userData?.kn5Diffuse ?? "");
    if (textureName) {
      if (kn5Diffuse !== textureName) return;
    } else if (!ORTHO_MATERIALS.has(kn5Name) && !kn5Name.startsWith("terrain_")) {
      return;
    }
    const material = node.material;
    if (seen.has(material)) return;
    seen.add(material);
    const settings = kn5TextureSettings(true, GROUND_ANISOTROPY);
    const texture = new THREE.TextureLoader().load(url);
    texture.wrapS = THREE.RepeatWrapping;
    texture.wrapT = THREE.RepeatWrapping;
    texture.anisotropy = settings.anisotropy as number;
    texture.flipY = settings.flipY as boolean;
    if (THREE.SRGBColorSpace !== undefined) {
      texture.colorSpace = THREE.SRGBColorSpace;
    }
    material.map?.dispose?.();
    material.map = texture;
    material.needsUpdate = true;
    replaced += 1;
  });
  return replaced > 0;
}

export function setCameraMode(mode: CameraMode): void {
  const st = ensureThreeScene();
  if (!st) return;
  const resolved = resolveCameraMode(mode);
  st.ctrl.camMode = resolved;
  st.applyRenderProfile(resolved);
  st.ctrl.roadOverlayGroup.visible = resolved === "aerial" && st.ctrl.showRoadOverlay;
  st.updateCameraUi();
  st.updateCameraHudLabel();
  st.update3DTelemetryPopover();
  st.applyTimeOfDay(st.ctrl.tod);
}

export function switchTab(which: WorkspaceView): void {
  state.activeView = which;
  el("stage-popover")?.classList.toggle("view-3d", which !== "map");
  const btnMap = el("btn-view-map");
  const btn3d = el("btn-view-3d");
  const mapTools = el("map-tools-bar");
  const mapHint = el("map-tool-hint");
  const mapPane = el("map-pane");
  const previewPane = el("preview-pane");
  const sidebar3d = el("sidebar-3d-controls");
  const sidebar2d = el("sidebar-2d-controls");
  const inspectorTitle = el("inspector-title");

  if (which === "3d") {
    el("dot-3d-ready")?.classList.remove("visible");
    if (mapPane) mapPane.style.display = "none";
    if (mapTools) mapTools.style.display = "none";
    if (mapHint) mapHint.style.display = "none";
    if (previewPane) previewPane.style.display = "block";
    if (sidebar3d) sidebar3d.style.display = "flex";
    if (sidebar2d) sidebar2d.style.display = "none";
    setText(inspectorTitle, "viewer.controls.title");
    btnMap?.classList.remove("active");
    btn3d?.classList.add("active");
    const st = ensureThreeScene();
    st?.update3DTelemetryPopover();
  } else {
    if (mapPane) mapPane.style.display = "block";
    if (mapTools) mapTools.style.display = "flex";
    if (mapHint) mapHint.style.display = "block";
    if (previewPane) previewPane.style.display = "none";
    if (sidebar3d) sidebar3d.style.display = "none";
    if (sidebar2d) sidebar2d.style.display = "flex";
    setText(inspectorTitle, "side.track");
    btnMap?.classList.add("active");
    btn3d?.classList.remove("active");
    const map = getMap();
    if (map) {
      map.invalidateSize({ pan: false });
      syncMapLayers();
      requestAnimationFrame(() => {
        map.invalidateSize({ pan: false });
        syncMapLayers();
      });
      setTimeout(() => {
        map.invalidateSize({ pan: false });
        if (state.pendingFitBbox) {
          state.pendingFitBbox = false;
          const [minLat, minLon, maxLat, maxLon] = state.bbox;
          map.fitBounds(
            [
              [minLat, minLon],
              [maxLat, maxLon],
            ],
            { padding: [28, 28], animate: false }
          );
        }
        syncMapLayers();
      }, 60);
    }
  }
}

export function teleportStreetViewToLatLon(lat: number, lon: number): void {
  if (!state.lastPreview) {
    appendLog(t("view.log.needsPreview.map"));
    return;
  }
  const p = state.lastPreview;
  const x = (lon - p.origin_lon) * p.meters_per_deg_lon;
  const z = -(lat - p.origin_lat) * p.meters_per_deg_lat;

  updateStreetViewPin(lat, lon);
  switchTab("3d");
  const st = ensureThreeScene();
  if (st) {
    // Same "Caer aquí" the viewer menu does, from a coordinate instead of a click.
    st.dropHereAtLatLon(lat, lon);
    appendLog(
      t("view.log.onFoot", {
        lat: lat.toFixed(5),
        lon: lon.toFixed(5),
        x: x.toFixed(1),
        z: z.toFixed(1),
      })
    );
  }
}

/** Rewrites the viewer's own texts after a change of language; does nothing before it exists. */
export function refresh3DTexts(): void {
  threeState?.refreshTexts();
}

export function setCustomSpawnHere(): void {
  const st = ensureThreeScene();
  if (!st) return;
  st.setSpawnAtCurrentCamera();
}
