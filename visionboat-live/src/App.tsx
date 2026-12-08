/**
 * @license
 * SPDX-License-Identifier: Apache-2.0
 */

import { useCallback, useEffect, useRef, useState } from 'react';
import { ChevronDown, ChevronUp, Crosshair, Lock, Maximize2, Minimize2, Pause, Play, Radio, Unlock } from 'lucide-react';
import { useSharedCameraStatus, useSharedTelemetry } from './api/liveFeedStore';
import { CameraArucoFeed } from './components/CameraArucoFeed';
import { ArrowDriveDashboard } from './components/ArrowDriveDashboard';
import { BoatApiPanel } from './components/BoatApiPanel';
import { ControlSidebar } from './components/ControlSidebar';
import { ImuPanel } from './components/ImuPanel';
import { SensorAnalysisView } from './components/SensorAnalysisView';
import { TankScene3D, type SceneLiveDataRef } from './components/TankScene3D';
import { TopDownMap2D } from './components/TopDownMap2D';
import {
  ARUCO_DECK_HEIGHT_M,
  DEFAULT_CAMERA_RIG,
  DEFAULT_MISSION_ENTITIES,
  GOAL_DELIVERY_DIST_M,
  INITIAL_BOAT_POSE,
  INITIAL_CALIBRATION_STATE,
  MAX_RUDDER_DEG,
  MAX_THROTTLE,
  MIN_THROTTLE,
  RESCUE_CAPTURE_DIST_M,
  bodyPointToGlobal,
  clamp,
  clampCornerPanDeg,
  computeArucoProjection,
  computeAutoTrackAngles,
  computeImu9Axis,
  computeModeActuatorsAndMission,
  globalPanFromServoDeg,
  normalizeAngleDeg,
  shortestAngleDeltaDeg,
  startCalibrationSweep,
  stepBoatDynamics,
  stepCalibrationState,
  toArduinoServoAngles,
} from './simulation/kinematics';
import type {
  ArucoDetectionResult,
  BoatActuators,
  BoatPose,
  CalibrationState,
  CameraRigState,
  CameraViewPreset,
  DisplayLayers,
  Imu9AxisData,
  ImuHistoryPoint,
  MapPlacementMode,
  MissionEntities,
  TrailPoint,
  TrajectoryPreset,
  WorkspaceTab,
} from './types/telemetry';

const INITIAL_WAVE_AMP = 0;
const HISTORY_LIMIT = 240;
const TRAIL_LIMIT = 140;

const INITIAL_LAYERS: DisplayLayers = {
  showFrustum: true,
  showTrail: true,
  showLocalAxes: true,
  showOpticalRay: true,
};

function createInitialSnapshot() {
  let pose: BoatPose = { ...INITIAL_BOAT_POSE };
  let mission: MissionEntities = { ...DEFAULT_MISSION_ENTITIES };
  const seedHistory: ImuHistoryPoint[] = [];
  const seedTrail: TrailPoint[] = [{ x: pose.x, y: pose.y, z: pose.z }];

  let rig: CameraRigState = { ...DEFAULT_CAMERA_RIG };
  let calibration: CalibrationState = { ...INITIAL_CALIBRATION_STATE };
  let prevPose: BoatPose | null = null;
  let simTime = 0;

  for (let i = 0; i < 40; i++) {
    const dt = 0.08;
    simTime += dt;
    const cmd = computeModeActuatorsAndMission(
      'rescue',
      pose,
      mission,
      { throttle: 0, rudderDeg: 0 },
      simTime
    );
    mission = cmd.mission;
    prevPose = pose;
    pose = stepBoatDynamics(pose, cmd.actuators, dt, simTime, INITIAL_WAVE_AMP);

    const calStep = stepCalibrationState(calibration, rig, dt, simTime);
    calibration = calStep.calibration;

    const mc = bodyPointToGlobal(pose, { x: 0, y: 0, z: ARUCO_DECK_HEIGHT_M });
    const ang = computeAutoTrackAngles(
      { x: rig.mountX, y: rig.mountY, z: rig.mountZ },
      mc
    );
    rig = {
      ...rig,
      panDeg: clampCornerPanDeg(rig, ang.panDeg),
      tiltDeg: ang.tiltDeg,
    };

    const aru = computeArucoProjection(pose, rig, mission, simTime, calibration);
    const imuAtT = computeImu9Axis(pose, prevPose, dt, simTime);

    seedTrail.push({ x: pose.x, y: pose.y, z: pose.z });
    seedHistory.push({
      timeSec: simTime,
      ax: imuAtT.accel.x,
      ay: imuAtT.accel.y,
      az: imuAtT.accel.z,
      gx: imuAtT.gyro.x,
      gy: imuAtT.gyro.y,
      gz: imuAtT.gyro.z,
      mx: imuAtT.mag.x,
      my: imuAtT.mag.y,
      mz: imuAtT.mag.z,
      rollDeg: imuAtT.rollDeg,
      pitchDeg: imuAtT.pitchDeg,
      yawDeg: imuAtT.yawDeg,
      posErrMm: aru.positionErrorMm,
      reprojErrPx: aru.reprojectionErrorPx,
      driftMm: calibration.driftMm,
      isCalibrating: calibration.mode === 'CALIBRATING',
      arucoDetected: aru.detected,
    });
  }

  const initialAruco = computeArucoProjection(pose, rig, mission, simTime, calibration);
  const initialImu = computeImu9Axis(pose, prevPose, 0.08, simTime);

  return {
    simTime,
    initialPose: pose,
    initialMission: mission,
    initialRig: rig,
    initialCalibration: calibration,
    initialAruco,
    initialImu,
    seedHistory,
    seedTrail,
  };
}

const INIT = createInitialSnapshot();

export default function App() {
  const [activeTab, setActiveTab] = useState<WorkspaceTab>(() => {
    const hash = window.location.hash;
    if (hash === '#api') return 'api';
    if (hash === '#console') return 'console';
    if (hash === '#focus3d') return 'drive';
    if (hash === '#analysis') return 'analysis';
    return 'drive';
  });
  const selectTab = (tab: WorkspaceTab) => {
    setActiveTab(tab);
    window.history.replaceState(
      null,
      '',
      tab === 'drive' ? window.location.pathname + window.location.search : `#${tab}`
    );
  };
  const [isPlaying, setIsPlaying] = useState<boolean>(true);
  const [preset, setPreset] = useState<TrajectoryPreset>('rescue');
  const [waveAmp, setWaveAmp] = useState<number>(INITIAL_WAVE_AMP);
  const [viewPreset, setViewPreset] = useState<CameraViewPreset>('iso');
  const [resetSignal, setResetSignal] = useState<number>(0);
  const [layers, setLayers] = useState<DisplayLayers>(INITIAL_LAYERS);
  const [dockOpen, setDockOpen] = useState<boolean>(true);
  const [drive3DExpanded, setDrive3DExpanded] = useState<boolean>(false);
  const [placementMode, setPlacementMode] = useState<MapPlacementMode>('target');
  const [live3DMode, setLive3DMode] = useState<boolean>(true);
  const [liveSyncInfo, setLiveSyncInfo] = useState<{ camera: boolean; boat: boolean; target: boolean }>({
    camera: false,
    boat: false,
    target: false,
  });
  const [liveVisibleAnchors, setLiveVisibleAnchors] = useState<number[]>([]);
  const [liveCalLocked, setLiveCalLocked] = useState<boolean>(false);

  // Actuator manual state (single motor throttle + single rudder angle)
  const [manualActuators, setManualActuators] = useState<BoatActuators>({
    throttle: 0,
    rudderDeg: 0,
  });

  // Throttled UI state (~12.5 Hz)
  const [pose, setPose] = useState<BoatPose>(INIT.initialPose);
  const [mission, setMission] = useState<MissionEntities>(INIT.initialMission);
  const [cameraRig, setCameraRig] = useState<CameraRigState>(INIT.initialRig);
  const [calibration, setCalibration] = useState<CalibrationState>(INIT.initialCalibration);
  const [aruco, setAruco] = useState<ArucoDetectionResult>(INIT.initialAruco);
  const [imu, setImu] = useState<Imu9AxisData>(INIT.initialImu);
  const [history, setHistory] = useState<ImuHistoryPoint[]>(INIT.seedHistory);
  const [trail, setTrail] = useState<TrailPoint[]>(INIT.seedTrail);

  // Mutable simulation refs shared with 3D WebGL scene
  const simTimeRef = useRef<number>(INIT.simTime);
  const poseRef = useRef<BoatPose>(INIT.initialPose);
  const missionRef = useRef<MissionEntities>(INIT.initialMission);
  const isPlayingRef = useRef<boolean>(isPlaying);
  const presetRef = useRef<TrajectoryPreset>(preset);
  const waveAmpRef = useRef<number>(waveAmp);
  const manualActuatorsRef = useRef<BoatActuators>({ throttle: 0, rudderDeg: 0 });
  const cameraRigRef = useRef<CameraRigState>(INIT.initialRig);
  const calibrationRef = useRef<CalibrationState>(INIT.initialCalibration);
  const trailRef = useRef<TrailPoint[]>(INIT.seedTrail);
  const historyRef = useRef<ImuHistoryPoint[]>(INIT.seedHistory);
  const pressedKeysRef = useRef<Set<string>>(new Set());

  const sceneLiveRef = useRef<SceneLiveDataRef>({
    pose: INIT.initialPose,
    cameraRig: INIT.initialRig,
    aruco: INIT.initialAruco,
    calibration: INIT.initialCalibration,
    mission: INIT.initialMission,
    trail: INIT.seedTrail,
    waveAmp: INITIAL_WAVE_AMP,
    simTime: INIT.simTime,
    layers: INITIAL_LAYERS,
    liveMode: true,
    liveVisibleAnchorIds: [],
    liveBoatDetected: false,
    liveCameraDetected: false,
    liveCalLocked: false,
  });

  useEffect(() => {
    isPlayingRef.current = isPlaying && activeTab !== 'api' && !live3DMode;
  }, [isPlaying, activeTab, live3DMode]);

  useEffect(() => {
    presetRef.current = preset;
  }, [preset]);

  useEffect(() => {
    waveAmpRef.current = waveAmp;
    sceneLiveRef.current.waveAmp = waveAmp;
  }, [waveAmp]);

  useEffect(() => {
    sceneLiveRef.current.layers = layers;
  }, [layers]);

  const syncVisualsNow = useCallback(() => {
    const t = simTimeRef.current;
    const p = poseRef.current;
    const m = missionRef.current;
    const rig = cameraRigRef.current;
    const cal = calibrationRef.current;
    const nextAruco = computeArucoProjection(p, rig, m, t, cal);
    sceneLiveRef.current.pose = p;
    sceneLiveRef.current.mission = m;
    sceneLiveRef.current.cameraRig = rig;
    sceneLiveRef.current.calibration = cal;
    sceneLiveRef.current.aruco = nextAruco;
    sceneLiveRef.current.simTime = t;

    setPose(p);
    setMission(m);
    setCameraRig(rig);
    setCalibration(cal);
    setAruco(nextAruco);
  }, []);

  // Keyboard listeners: W/S = single motor throttle, A/D = single rudder servo, Space = pause
  useEffect(() => {
    pressedKeysRef.current.clear();
    if (activeTab === 'api' || activeTab === 'drive') return;
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLElement && e.target.closest('input, textarea, select, button, a, [contenteditable]')) return;
      if (e.code === 'Space') {
        e.preventDefault();
        setIsPlaying((prev) => !prev);
        return;
      }
      if (
        ['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(
          e.code
        )
      ) {
        pressedKeysRef.current.add(e.code);
        if (presetRef.current !== 'manual') {
          presetRef.current = 'manual';
          setPreset('manual');
        }
      }
    };
    const onKeyUp = (e: KeyboardEvent) => {
      pressedKeysRef.current.delete(e.code);
    };
    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
    };
  }, [activeTab]);

  // Live 3D synchronization via shared camera/telemetry singleton pollers
  const live3DActive = live3DMode && (activeTab === 'drive' || activeTab === 'console' || activeTab === 'focus3d');
  const sharedCam = useSharedCameraStatus<any>(live3DActive);
  const sharedTel = useSharedTelemetry(live3DActive);
  const liveTrailInitializedRef = useRef(false);
  const lastLiveTargetAtRef = useRef(0);

  useEffect(() => {
    sceneLiveRef.current.liveMode = live3DActive;
    if (!live3DActive) {
      liveTrailInitializedRef.current = false;
      lastLiveTargetAtRef.current = 0;
    }
  }, [live3DActive]);

  useEffect(() => {
    if (!live3DActive) return;

    let camOk = false;
    let boatOk = false;
    let updated = false;
    let visibleAnchors: number[] = [];
    let camLocked = false;
    let liveTarget: { x_m: number; y_m: number } | null = null;
    let liveCamBoat: {
      x_m: number;
      y_m: number;
      yaw_deg: number;
      speed_mps?: number | null;
      yaw_rate_dps?: number | null;
    } | null = null;

    const camData = sharedCam.data;
    if (camData && !sharedCam.offline) {
      camLocked = Boolean(camData?.calibration?.locked);
      const rawAnchors = camData?.calibration?.visible_anchor_tags;
      const mappedAnchors = camData?.world_map?.mapped_anchors;
      const anchorSet = new Set<number>();
      if (Array.isArray(rawAnchors)) {
        for (const v of rawAnchors) if (typeof v === 'number') anchorSet.add(v);
      }
      if (Array.isArray(mappedAnchors)) {
        for (const v of mappedAnchors) if (typeof v === 'number') anchorSet.add(v);
      }
      visibleAnchors = Array.from(anchorSet).sort((a, b) => a - b);
      const cp = camData?.camera_pose ?? camData?.calibration?.camera_pose;
      if (
        cp &&
        Number.isFinite(cp.x_m) &&
        Number.isFinite(cp.y_m) &&
        Number.isFinite(cp.z_m) &&
        Number.isFinite(cp.pan_deg) &&
        Number.isFinite(cp.tilt_deg)
      ) {
        camOk = true;
        if (calibrationRef.current.mode !== 'TRACKING') {
          calibrationRef.current = {
            ...calibrationRef.current,
            mode: 'TRACKING',
            activeTagIndex: -1,
          };
        }
        cameraRigRef.current = {
          ...cameraRigRef.current,
          mountX: clamp(cp.x_m, -2.5, 2.5),
          mountY: clamp(cp.y_m, -2.5, 2.5),
          mountZ: clamp(cp.z_m, 0.12, 2.5),
          panDeg: normalizeAngleDeg(cp.pan_deg),
          tiltDeg: clamp(cp.tilt_deg, -89, 15),
          autoTrack: false,
        };
        updated = true;
      }
      const tp = camData?.target_pose ?? camData?.world_map?.target;
      if (tp && Number.isFinite(tp.x_m) && Number.isFinite(tp.y_m)) {
        liveTarget = tp;
      }
      const bp = camData?.boat_pose ?? camData?.world_map?.boat;
      if (
        bp &&
        Number.isFinite(bp.x_m) &&
        Number.isFinite(bp.y_m) &&
        Number.isFinite(bp.yaw_deg)
      ) {
        liveCamBoat = bp;
      }
    }

    let liveBoatPose: {
      x_m: number;
      y_m: number;
      yaw_deg: number;
      speed_mps?: number | null;
      yaw_rate_dps?: number | null;
    } | null = null;
    const tel = sharedTel.data;
    if (tel) {
      if (tel.pose && tel.source !== 'waiting' && tel.source !== 'stale') {
        liveBoatPose = tel.pose;
      }
      if (!liveTarget && tel.target) {
        liveTarget = tel.target;
      }
    }
    if (!liveBoatPose && liveCamBoat) {
      liveBoatPose = liveCamBoat;
    }
    if (liveBoatPose) {
      boatOk = true;
      const nextPose: BoatPose = {
        ...poseRef.current,
        x: liveBoatPose.x_m,
        y: liveBoatPose.y_m,
        z: 0,
        yawDeg: liveBoatPose.yaw_deg,
        surgeSpeed: liveBoatPose.speed_mps ?? camData?.world_map?.boat?.speed_mps ?? 0,
        yawRateDeg: liveBoatPose.yaw_rate_dps ?? camData?.world_map?.boat?.yaw_rate_dps ?? 0,
      };
      poseRef.current = nextPose;
      if (!liveTrailInitializedRef.current) {
        liveTrailInitializedRef.current = true;
        trailRef.current = [{ x: nextPose.x, y: nextPose.y, z: 0 }];
      } else {
        const prev = trailRef.current[trailRef.current.length - 1];
        if (!prev || Math.hypot(nextPose.x - prev.x, nextPose.y - prev.y) >= 0.015) {
          const nextTrail = [...trailRef.current, { x: nextPose.x, y: nextPose.y, z: 0 }];
          if (nextTrail.length > TRAIL_LIMIT) nextTrail.shift();
          trailRef.current = nextTrail;
          sceneLiveRef.current.trail = nextTrail;
          setTrail(nextTrail);
        }
      }
      updated = true;
    }

    const nowWallMs = Date.now();
    let targetOk = false;
    if (liveTarget) {
      lastLiveTargetAtRef.current = nowWallMs;
      targetOk = true;
      missionRef.current = {
        ...missionRef.current,
        targetCaptured: false,
        rescueTarget: { x: liveTarget.x_m, y: liveTarget.y_m },
      };
      updated = true;
    } else {
      targetOk = lastLiveTargetAtRef.current > 0 && nowWallMs - lastLiveTargetAtRef.current < 1500;
    }
    sceneLiveRef.current.liveMode = true;
    sceneLiveRef.current.liveVisibleAnchorIds = visibleAnchors;
    sceneLiveRef.current.liveCameraDetected = camOk;
    sceneLiveRef.current.liveBoatDetected = boatOk;
    sceneLiveRef.current.liveTargetDetected = targetOk;
    sceneLiveRef.current.liveCalLocked = camLocked;
    if (updated) {
      syncVisualsNow();
    }
    setLiveCalLocked((prev) => (prev === camLocked ? prev : camLocked));
    setLiveVisibleAnchors((prev) =>
      prev.length === visibleAnchors.length && prev.every((v, i) => v === visibleAnchors[i])
        ? prev
        : visibleAnchors
    );
    setLiveSyncInfo((prev) =>
      prev.camera === camOk && prev.boat === boatOk && prev.target === targetOk
        ? prev
        : { camera: camOk, boat: boatOk, target: targetOk }
    );
  }, [live3DActive, sharedCam.data, sharedCam.offline, sharedCam.updatedAt, sharedTel.data, sharedTel.updatedAt, syncVisualsNow]);

  // Main Nonholonomic Single-Motor + Single-Rudder Simulation Loop (~12.5 Hz)
  useEffect(() => {
    let lastTickMs = performance.now();

    const timer = window.setInterval(() => {
      const now = performance.now();
      const dt = clamp((now - lastTickMs) / 1000, 0.02, 0.12);
      lastTickMs = now;

      // Apply held keyboard controls to single motor & single rudder in manual mode
      const keys = pressedKeysRef.current;
      if (presetRef.current === 'manual' && keys.size > 0) {
        let th = manualActuatorsRef.current.throttle;
        let rud = manualActuatorsRef.current.rudderDeg;
        if (keys.has('KeyW') || keys.has('ArrowUp')) th = clamp(th + 0.65 * dt, MIN_THROTTLE, MAX_THROTTLE);
        if (keys.has('KeyS') || keys.has('ArrowDown')) th = clamp(th - 0.65 * dt, MIN_THROTTLE, MAX_THROTTLE);
        if (keys.has('KeyA') || keys.has('ArrowLeft')) rud = clamp(rud + 75 * dt, -MAX_RUDDER_DEG, MAX_RUDDER_DEG);
        if (keys.has('KeyD') || keys.has('ArrowRight')) rud = clamp(rud - 75 * dt, -MAX_RUDDER_DEG, MAX_RUDDER_DEG);
        manualActuatorsRef.current = { throttle: th, rudderDeg: rud };
        setManualActuators({ throttle: th, rudderDeg: rud });
      }

      if (!isPlayingRef.current) {
        return;
      }

      simTimeRef.current += dt;
      const t = simTimeRef.current;
      const prevPose = poseRef.current;

      // 1. Compute actuator commands & rescue mission state
      const { actuators, mission: nextMission } = computeModeActuatorsAndMission(
        presetRef.current,
        prevPose,
        missionRef.current,
        manualActuatorsRef.current,
        t
      );
      missionRef.current = nextMission;

      // 2. Integrate nonholonomic single-motor + single-rudder physics (NO zero-speed spinning!)
      const nextPose = stepBoatDynamics(prevPose, actuators, dt, t, waveAmpRef.current);
      poseRef.current = nextPose;

      // Also check rescue capture/delivery in manual mode!
      if (presetRef.current === 'manual') {
        if (!missionRef.current.targetCaptured) {
          const dT = Math.hypot(
            missionRef.current.rescueTarget.x - nextPose.x,
            missionRef.current.rescueTarget.y - nextPose.y
          );
          if (dT <= RESCUE_CAPTURE_DIST_M) {
            missionRef.current = {
              ...missionRef.current,
              targetCaptured: true,
              phase: 'DELIVER_TO_GOAL',
            };
          }
        } else if (missionRef.current.phase !== 'MISSION_COMPLETE') {
          const dG = Math.hypot(
            missionRef.current.goalPoint.x - nextPose.x,
            missionRef.current.goalPoint.y - nextPose.y
          );
          if (dG <= GOAL_DELIVERY_DIST_M) {
            missionRef.current = {
              ...missionRef.current,
              phase: 'MISSION_COMPLETE',
            };
          }
        }
      }

      // 3. Single Arduino Pan-Tilt Servo Control + Periodic 4-Corner AprilTag Recalibration
      const rig = { ...cameraRigRef.current };
      const calStep = stepCalibrationState(calibrationRef.current, rig, dt, t);
      calibrationRef.current = calStep.calibration;

      if (calStep.aimTarget) {
        // Actively sweeping corner AprilTags (#0 -> #1 -> #2 -> #3) to recalibrate global coordinate frame
        const desired = computeAutoTrackAngles(
          { x: rig.mountX, y: rig.mountY, z: rig.mountZ },
          calStep.aimTarget
        );
        const calAlpha = 1 - Math.exp(-8.5 * dt);
        rig.panDeg = clampCornerPanDeg(
          rig,
          normalizeAngleDeg(
            rig.panDeg + shortestAngleDeltaDeg(rig.panDeg, desired.panDeg) * calAlpha
          )
        );
        rig.tiltDeg = clamp(rig.tiltDeg + (desired.tiltDeg - rig.tiltDeg) * calAlpha, -75, -10);
        cameraRigRef.current = rig;
      } else if (rig.autoTrack) {
        // Normal tracking mode: keep boat's ArUco #12 centered
        const markerCenter = bodyPointToGlobal(nextPose, {
          x: 0.0,
          y: 0,
          z: ARUCO_DECK_HEIGHT_M,
        });
        const desired = computeAutoTrackAngles(
          { x: rig.mountX, y: rig.mountY, z: rig.mountZ },
          markerCenter
        );
        const alpha = 1 - Math.exp(-7.0 * dt);
        rig.panDeg = clampCornerPanDeg(
          rig,
          normalizeAngleDeg(
            rig.panDeg + shortestAngleDeltaDeg(rig.panDeg, desired.panDeg) * alpha
          )
        );
        rig.tiltDeg = clamp(rig.tiltDeg + (desired.tiltDeg - rig.tiltDeg) * alpha, -75, -10);
        cameraRigRef.current = rig;
      }

      const nextAruco = computeArucoProjection(
        nextPose,
        rig,
        missionRef.current,
        t,
        calibrationRef.current
      );
      const nextImu = computeImu9Axis(nextPose, prevPose, dt, t);

      // Append trail point
      const prevTrail = trailRef.current;
      const lastPt = prevTrail[prevTrail.length - 1];
      if (!lastPt || Math.hypot(nextPose.x - lastPt.x, nextPose.y - lastPt.y) > 0.012) {
        const updatedTrail = [...prevTrail, { x: nextPose.x, y: nextPose.y, z: nextPose.z }];
        if (updatedTrail.length > TRAIL_LIMIT) {
          updatedTrail.splice(0, updatedTrail.length - TRAIL_LIMIT);
        }
        trailRef.current = updatedTrail;
        sceneLiveRef.current.trail = updatedTrail;
        setTrail(updatedTrail);
      }

      const histPoint: ImuHistoryPoint = {
        timeSec: t,
        ax: nextImu.accel.x,
        ay: nextImu.accel.y,
        az: nextImu.accel.z,
        gx: nextImu.gyro.x,
        gy: nextImu.gyro.y,
        gz: nextImu.gyro.z,
        mx: nextImu.mag.x,
        my: nextImu.mag.y,
        mz: nextImu.mag.z,
        rollDeg: nextImu.rollDeg,
        pitchDeg: nextImu.pitchDeg,
        yawDeg: nextImu.yawDeg,
        posErrMm: nextAruco.positionErrorMm,
        reprojErrPx: nextAruco.reprojectionErrorPx,
        driftMm: calibrationRef.current.driftMm,
        isCalibrating: calibrationRef.current.mode === 'CALIBRATING',
        arucoDetected: nextAruco.detected,
      };
      const updatedHist = [...historyRef.current, histPoint];
      if (updatedHist.length > HISTORY_LIMIT) {
        updatedHist.splice(0, updatedHist.length - HISTORY_LIMIT);
      }
      historyRef.current = updatedHist;

      sceneLiveRef.current.pose = nextPose;
      sceneLiveRef.current.mission = missionRef.current;
      sceneLiveRef.current.cameraRig = rig;
      sceneLiveRef.current.calibration = calibrationRef.current;
      sceneLiveRef.current.aruco = nextAruco;
      sceneLiveRef.current.simTime = t;

      setPose(nextPose);
      setMission(missionRef.current);
      setCameraRig(rig);
      setCalibration(calibrationRef.current);
      setAruco(nextAruco);
      setImu(nextImu);
      setHistory(updatedHist);
    }, 80);

    return () => window.clearInterval(timer);
  }, []);

  const handlePresetChange = useCallback(
    (next: TrajectoryPreset) => {
      presetRef.current = next;
      setPreset(next);
      if (next === 'manual') {
        const cur = { throttle: poseRef.current.throttle, rudderDeg: poseRef.current.rudderDeg };
        manualActuatorsRef.current = cur;
        setManualActuators(cur);
      } else if (next === 'rescue' && missionRef.current.phase === 'MISSION_COMPLETE') {
        missionRef.current = {
          ...missionRef.current,
          targetCaptured: false,
          phase: 'APPROACH_TARGET',
        };
      }
      syncVisualsNow();
    },
    [syncVisualsNow]
  );

  const handleManualActuatorsChange = useCallback(
    (patch: Partial<BoatActuators>) => {
      if (presetRef.current !== 'manual') {
        presetRef.current = 'manual';
        setPreset('manual');
      }
      const next: BoatActuators = {
        throttle:
          patch.throttle !== undefined
            ? clamp(patch.throttle, MIN_THROTTLE, MAX_THROTTLE)
            : manualActuatorsRef.current.throttle,
        rudderDeg:
          patch.rudderDeg !== undefined
            ? clamp(patch.rudderDeg, -MAX_RUDDER_DEG, MAX_RUDDER_DEG)
            : manualActuatorsRef.current.rudderDeg,
      };
      manualActuatorsRef.current = next;
      setManualActuators(next);
      poseRef.current = {
        ...poseRef.current,
        throttle: next.throttle,
        rudderDeg: next.rudderDeg,
      };
      syncVisualsNow();
    },
    [syncVisualsNow]
  );

  const handlePlaceMissionPoint = useCallback(
    (mode: MapPlacementMode, x: number, y: number) => {
      if (mode === 'target') {
        missionRef.current = {
          ...missionRef.current,
          rescueTarget: { x, y },
          targetCaptured: false,
          phase: 'APPROACH_TARGET',
        };
      } else {
        missionRef.current = {
          ...missionRef.current,
          goalPoint: { x, y },
          phase: missionRef.current.targetCaptured ? 'DELIVER_TO_GOAL' : 'APPROACH_TARGET',
        };
      }
      syncVisualsNow();
    },
    [syncVisualsNow]
  );

  const handleCameraRigChange = useCallback(
    (patch: Partial<CameraRigState>) => {
      const nextRig = { ...cameraRigRef.current, ...patch };
      if (patch.autoTrack === true) {
        const markerCenter = bodyPointToGlobal(poseRef.current, {
          x: 0.0,
          y: 0,
          z: ARUCO_DECK_HEIGHT_M,
        });
        const angles = computeAutoTrackAngles(
          { x: nextRig.mountX, y: nextRig.mountY, z: nextRig.mountZ },
          markerCenter
        );
        nextRig.panDeg = clampCornerPanDeg(nextRig, angles.panDeg);
        nextRig.tiltDeg = clamp(angles.tiltDeg, -75, -10);
      }
      cameraRigRef.current = nextRig;
      syncVisualsNow();
    },
    [syncVisualsNow]
  );

  const handleTriggerCalibration = useCallback(() => {
    calibrationRef.current = startCalibrationSweep(calibrationRef.current);
    setIsPlaying(true);
    syncVisualsNow();
  }, [syncVisualsNow]);

  const handleToggleAutoRecalibrate = useCallback(
    (enabled: boolean) => {
      calibrationRef.current = { ...calibrationRef.current, autoRecalibrate: enabled };
      syncVisualsNow();
    },
    [syncVisualsNow]
  );

  const handleLayersChange = useCallback((patch: Partial<DisplayLayers>) => {
    setLayers((prev) => ({ ...prev, ...patch }));
  }, []);

  const handleResetAll = useCallback(() => {
    simTimeRef.current = 0;
    poseRef.current = { ...INITIAL_BOAT_POSE };
    missionRef.current = { ...DEFAULT_MISSION_ENTITIES };
    presetRef.current = 'rescue';
    waveAmpRef.current = INITIAL_WAVE_AMP;
    manualActuatorsRef.current = { throttle: 0, rudderDeg: 0 };
    cameraRigRef.current = { ...INIT.initialRig, autoTrack: true };
    calibrationRef.current = { ...INITIAL_CALIBRATION_STATE };
    trailRef.current = [{ x: INITIAL_BOAT_POSE.x, y: INITIAL_BOAT_POSE.y, z: 0 }];
    sceneLiveRef.current.trail = trailRef.current;

    setPreset('rescue');
    setManualActuators({ throttle: 0, rudderDeg: 0 });
    setWaveAmp(INITIAL_WAVE_AMP);
    setLayers(INITIAL_LAYERS);
    setViewPreset('iso');
    setResetSignal((s) => s + 1);
    setTrail(trailRef.current);
    setIsPlaying(true);
    syncVisualsNow();
  }, [syncVisualsNow]);

  const toggleLiveCalLock = useCallback(async () => {
    const nextLocked = !liveCalLocked;
    try {
      const res = await fetch('/camera/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ calibration_locked: nextLocked }),
        signal: AbortSignal.timeout(1500),
      });
      if (res.ok) {
        const body = await res.json();
        const confirmed = Boolean(body?.calibration_locked);
        sceneLiveRef.current.liveCalLocked = confirmed;
        setLiveCalLocked(confirmed);
      }
    } catch {
      // Ignore transient disconnect while toggling camera calibration lock.
    }
  }, [liveCalLocked]);

  const servo = toArduinoServoAngles(cameraRig);

  return (
    <div
      className={`min-h-screen flex flex-col bg-[#E4E4E4] text-[#111111] ${
        activeTab !== 'analysis' && activeTab !== 'api' && activeTab !== 'drive'
          ? 'xl:h-screen xl:overflow-hidden'
          : ''
      }`}
    >
      {/* Classic Desktop Engineering Toolbar */}
      <header className="min-h-11 py-1 bg-[#DCDCDC] border-b border-[#9A9A9A] px-3 flex flex-wrap items-center justify-between gap-2 shrink-0">
        <a
          href="#top"
          onClick={(e) => {
            e.preventDefault();
            selectTab('console');
          }}
          className="text-sm font-bold text-[#111111] whitespace-nowrap shrink-0"
        >
          자율보트 수조 제어 프로그램
        </a>

        <nav
          className="flex flex-wrap items-center gap-1 text-xs font-medium"
          aria-label="작업 화면 전환"
        >
          {(
            [
              { id: 'drive', label: '화살표 조향 · 3D' },
              { id: 'console', label: '모의 제어' },
              { id: 'analysis', label: '데이터 분석' },
              { id: 'api', label: '장치 연결' },
            ] as const
          ).map((tab) => {
            const active = activeTab === tab.id;
            return (
              <button
                key={tab.id}
                type="button"
                onClick={() => selectTab(tab.id)}
                aria-current={active ? 'page' : undefined}
                className={`px-3 py-1 border whitespace-nowrap shrink-0 cursor-pointer ${
                  active
                    ? 'bg-[#FFFFFF] border-[#777777] text-[#1E40AF] font-bold'
                    : 'bg-[#EBEBEB] border-[#AEAEAE] text-[#333333] hover:bg-[#F5F5F5]'
                }`}
              >
                {tab.label}
              </button>
            );
          })}
        </nav>

        {activeTab !== 'api' && activeTab !== 'drive' && (
          <div className="flex items-center gap-1.5 shrink-0">
            {(activeTab === 'console' || activeTab === 'focus3d') && (
              <>
                <button
                  type="button"
                  onClick={() => setLive3DMode((m) => !m)}
                  className={`inline-flex items-center gap-1 px-2.5 py-1 text-xs font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
                    live3DMode
                      ? liveSyncInfo.camera || liveSyncInfo.boat || liveSyncInfo.target
                        ? 'bg-emerald-700 text-white border-emerald-800'
                        : 'bg-amber-100 text-amber-900 border-amber-400'
                      : 'bg-[#EFEFEF] text-[#333333] border-[#999999] hover:bg-[#E2E2E2]'
                  }`}
                >
                  <Radio className="w-3 h-3" aria-hidden="true" />
                  <span>
                    {live3DMode
                      ? liveSyncInfo.camera || liveSyncInfo.boat || liveSyncInfo.target
                        ? `실시간 연동 (카메라${liveSyncInfo.camera ? '✓' : '—'}·보트${liveSyncInfo.boat ? '✓' : '—'}·요구조자${liveSyncInfo.target ? '✓' : '—'})`
                        : '실시간 대기중'
                      : '시뮬레이션'}
                  </span>
                </button>
                {live3DMode && (
                  <button
                    type="button"
                    disabled={!liveSyncInfo.camera}
                    onClick={() => void toggleLiveCalLock()}
                    className={`inline-flex items-center gap-1 px-2.5 py-1 text-xs font-bold border whitespace-nowrap shrink-0 cursor-pointer disabled:opacity-45 ${
                      liveCalLocked
                        ? 'bg-blue-700 text-white border-blue-800'
                        : 'bg-[#EFEFEF] text-[#222222] border-[#999999] hover:bg-[#E2E2E2]'
                    }`}
                  >
                    {liveCalLocked ? <Lock className="w-3 h-3" aria-hidden="true" /> : <Unlock className="w-3 h-3" aria-hidden="true" />}
                    <span>{liveCalLocked ? '카메라 고정됨' : '카메라 고정'}</span>
                  </button>
                )}
              </>
            )}
            <button
              type="button"
              onClick={() => setIsPlaying((p) => !p)}
              className={`inline-flex items-center gap-1 px-3 py-1 text-xs font-bold border whitespace-nowrap shrink-0 cursor-pointer ${
                isPlaying
                  ? 'bg-[#EFEFEF] hover:bg-[#E2E2E2] text-[#111111] border-[#777777]'
                  : 'bg-[#2B579A] hover:bg-[#1E3F73] text-white border-[#1B3A6B]'
              }`}
            >
              {isPlaying ? (
                <>
                  <Pause className="w-3 h-3" aria-hidden="true" />
                  <span>일시정지</span>
                </>
              ) : (
                <>
                  <Play className="w-3 h-3" aria-hidden="true" />
                  <span>실행</span>
                </>
              )}
            </button>
          </div>
        )}
      </header>

      {/* Main Content */}
      <main className="flex-1 flex flex-col min-h-0">
        {activeTab === 'drive' && (
          <ArrowDriveDashboard
            scene3dExpanded={drive3DExpanded}
            scene3d={
              <section
                className={`rounded-2xl border border-slate-200 bg-white shadow-sm overflow-hidden flex flex-col ${
                  drive3DExpanded ? 'h-full' : 'min-h-[480px] lg:min-h-[620px] h-full'
                }`}
                aria-label="실시간 3D 수조 전체보기"
              >
                <div className="flex flex-wrap items-center justify-between gap-2 border-b border-slate-200 px-4 py-2.5 text-xs">
                  <div className="flex flex-wrap items-center gap-2">
                    <h2 className="text-sm font-bold text-slate-900">실시간 3D 수조 전체보기</h2>
                    <button
                      type="button"
                      onClick={() => setLive3DMode((m) => !m)}
                      className={`inline-flex items-center gap-1 rounded-md border px-2 py-1 text-[11px] font-bold cursor-pointer ${
                        live3DMode
                          ? liveSyncInfo.camera || liveSyncInfo.boat || liveSyncInfo.target
                            ? 'bg-emerald-700 text-white border-emerald-800'
                            : 'bg-amber-100 text-amber-900 border-amber-400'
                          : 'bg-slate-100 text-slate-700 border-slate-300 hover:bg-slate-200'
                      }`}
                    >
                      <Radio className="w-3 h-3" aria-hidden="true" />
                      <span>
                        {live3DMode
                          ? liveSyncInfo.camera || liveSyncInfo.boat || liveSyncInfo.target
                            ? `실시간 연동 (카메라${liveSyncInfo.camera ? '✓' : '—'}·보트${liveSyncInfo.boat ? '✓' : '—'}·요구조자${liveSyncInfo.target ? '✓' : '—'})`
                            : '실시간 대기중'
                          : '시뮬레이션'}
                      </span>
                    </button>
                    {live3DMode && (
                      <button
                        type="button"
                        disabled={!liveSyncInfo.camera}
                        onClick={() => void toggleLiveCalLock()}
                        className={`inline-flex items-center gap-1 rounded-md border px-2 py-1 text-[11px] font-bold cursor-pointer disabled:opacity-45 ${
                          liveCalLocked
                            ? 'bg-blue-700 text-white border-blue-800'
                            : 'bg-slate-100 text-slate-800 border-slate-300 hover:bg-slate-200'
                        }`}
                      >
                        {liveCalLocked ? <Lock className="w-3 h-3" aria-hidden="true" /> : <Unlock className="w-3 h-3" aria-hidden="true" />}
                        <span>{liveCalLocked ? '카메라 고정됨' : '카메라 고정'}</span>
                      </button>
                    )}
                  </div>
                  <div className="flex flex-wrap items-center gap-2.5 text-[11px] text-slate-700">
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showFrustum}
                        onChange={(e) => handleLayersChange({ showFrustum: e.target.checked })}
                        className="w-3.5 h-3.5 accent-teal-700 cursor-pointer"
                      />
                      <span>시야각</span>
                    </label>
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showTrail}
                        onChange={(e) => handleLayersChange({ showTrail: e.target.checked })}
                        className="w-3.5 h-3.5 accent-teal-700 cursor-pointer"
                      />
                      <span>경로</span>
                    </label>
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showLocalAxes}
                        onChange={(e) => handleLayersChange({ showLocalAxes: e.target.checked })}
                        className="w-3.5 h-3.5 accent-teal-700 cursor-pointer"
                      />
                      <span>좌표축</span>
                    </label>
                    <button
                      type="button"
                      onClick={() => setDrive3DExpanded((v) => !v)}
                      className="inline-flex items-center gap-1 rounded-md border border-slate-300 bg-white px-2 py-1 text-[11px] font-semibold text-slate-700 hover:bg-slate-100 cursor-pointer"
                    >
                      {drive3DExpanded ? <Minimize2 className="w-3 h-3" /> : <Maximize2 className="w-3 h-3" />}
                      <span>{drive3DExpanded ? '기본 크기' : '크게 보기'}</span>
                    </button>
                  </div>
                </div>
                <div className="flex-1 min-h-0 bg-[#D8DEE4]">
                  <TankScene3D
                    liveRef={sceneLiveRef}
                    viewPreset={viewPreset}
                    onViewPresetChange={setViewPreset}
                    hudPose={pose}
                    hudAruco={aruco}
                    hudCalibration={calibration}
                    hudMission={mission}
                    resetSignal={resetSignal}
                    hudPosition="top-right"
                    liveMode={live3DMode}
                    liveCameraDetected={liveSyncInfo.camera}
                    liveBoatDetected={liveSyncInfo.boat}
                    liveTargetDetected={liveSyncInfo.target}
                    liveVisibleAnchorIds={liveVisibleAnchors}
                    liveCalLocked={liveCalLocked}
                    hudCameraRig={cameraRig}
                  />
                </div>
              </section>
            }
          />
        )}
        {activeTab === 'api' && <BoatApiPanel />}
        {activeTab === 'console' && (
          <div className="flex-1 p-2 flex flex-col xl:flex-row gap-2 min-h-0 xl:overflow-hidden">
            <div className="xl:overflow-y-auto shrink-0">
              <ControlSidebar
                preset={preset}
                onPresetChange={handlePresetChange}
                pose={pose}
                manualActuators={manualActuators}
                onManualActuatorsChange={handleManualActuatorsChange}
                mission={mission}
                cameraRig={cameraRig}
                onCameraRigChange={handleCameraRigChange}
                calibration={calibration}
                onTriggerCalibration={handleTriggerCalibration}
                onToggleAutoRecalibrate={handleToggleAutoRecalibrate}
                layers={layers}
                onLayersChange={handleLayersChange}
                onResetAll={handleResetAll}
              />
            </div>

            <div className="flex-1 min-h-[420px] xl:min-h-0 bg-[#D8DEE4] border border-[#999999] overflow-hidden flex flex-col">
              <TankScene3D
                liveRef={sceneLiveRef}
                viewPreset={viewPreset}
                onViewPresetChange={setViewPreset}
                hudPose={pose}
                hudAruco={aruco}
                hudCalibration={calibration}
                hudMission={mission}
                resetSignal={resetSignal}
                hudPosition="bottom-left"
                liveMode={live3DMode}
                liveCameraDetected={liveSyncInfo.camera}
                liveBoatDetected={liveSyncInfo.boat}
                liveTargetDetected={liveSyncInfo.target}
                liveVisibleAnchorIds={liveVisibleAnchors}
                liveCalLocked={liveCalLocked}
                hudCameraRig={cameraRig}
              />
            </div>

            <div className="w-full xl:w-[348px] shrink-0 flex flex-col gap-2 xl:overflow-y-auto">
              <CameraArucoFeed
                cameraRig={cameraRig}
                aruco={aruco}
                calibration={calibration}
                mission={mission}
                liveMode={live3DMode}
              />
              <TopDownMap2D
                pose={pose}
                cameraRig={cameraRig}
                aruco={aruco}
                calibration={calibration}
                mission={mission}
                trail={trail}
                placementMode={placementMode}
                onPlacementModeChange={setPlacementMode}
                onPlaceMissionPoint={handlePlaceMissionPoint}
                liveMode={live3DMode}
                liveVisibleAnchorIds={liveVisibleAnchors}
              />
              <ImuPanel imu={imu} history={history} />
            </div>
          </div>
        )}

        {activeTab === 'focus3d' && (
          <div className="relative flex-1 flex flex-col min-h-[560px] h-[calc(100vh-44px)] w-full overflow-hidden">
            <TankScene3D
              liveRef={sceneLiveRef}
              viewPreset={viewPreset}
              onViewPresetChange={setViewPreset}
              hudPose={pose}
              hudAruco={aruco}
              hudCalibration={calibration}
              hudMission={mission}
              resetSignal={resetSignal}
              hudPosition="top-right"
              liveMode={live3DMode}
              liveCameraDetected={liveSyncInfo.camera}
              liveBoatDetected={liveSyncInfo.boat}
              liveTargetDetected={liveSyncInfo.target}
              liveVisibleAnchorIds={liveVisibleAnchors}
              liveCalLocked={liveCalLocked}
              hudCameraRig={cameraRig}
            />

            {/* Utilitarian Bottom Control Strip */}
            <div className="absolute bottom-3 left-1/2 -translate-x-1/2 z-20 flex flex-col items-center w-[min(940px,95vw)] pointer-events-none">
              <button
                type="button"
                onClick={() => setDockOpen((open) => !open)}
                className="pointer-events-auto inline-flex items-center gap-1 px-3 py-0.5 text-[11px] font-bold text-[#222222] bg-[#E8E8E8] border border-[#888888] border-b-0 hover:bg-[#DCDCDC] cursor-pointer"
              >
                {dockOpen ? (
                  <>
                    <ChevronDown className="w-3 h-3" aria-hidden="true" />
                    <span>하단바 접기</span>
                  </>
                ) : (
                  <>
                    <ChevronUp className="w-3 h-3" aria-hidden="true" />
                    <span>하단바 열기</span>
                  </>
                )}
              </button>

              {dockOpen && (
                <div className="pointer-events-auto w-full bg-[#F2F2F2] border border-[#888888] px-3 py-2 flex flex-wrap md:flex-nowrap items-center justify-between gap-3 text-xs">
                  <div className="flex flex-wrap items-center gap-1 shrink-0">
                    {(
                      [
                        { id: 'rescue', label: '구조 임무' },
                        { id: 'figure8', label: '8자' },
                        { id: 'circle', label: '원형' },
                        { id: 'manual', label: '수동' },
                      ] as const
                    ).map((opt) => (
                      <button
                        key={opt.id}
                        type="button"
                        onClick={() => handlePresetChange(opt.id)}
                        className={`px-2 py-1 border font-medium cursor-pointer whitespace-nowrap shrink-0 ${
                          preset === opt.id
                            ? 'bg-[#2B579A] text-white border-[#1B3A6B]'
                            : 'bg-[#EAEAEA] text-[#222222] border-[#999999] hover:bg-[#DCDCDC]'
                        }`}
                      >
                        {opt.label}
                      </button>
                    ))}
                  </div>

                  {/* Single Arduino PTZ + AprilTag Recalibration Trigger */}
                  <div className="flex items-center gap-2.5 flex-1 min-w-[260px]">
                    <button
                      type="button"
                      onClick={handleTriggerCalibration}
                      disabled={calibration.mode === 'CALIBRATING'}
                      className={`inline-flex items-center gap-1 px-2.5 py-1 border font-bold whitespace-nowrap shrink-0 cursor-pointer ${
                        calibration.mode === 'CALIBRATING'
                          ? 'bg-[#FFF3CD] text-[#856404] border-[#C9A63B] cursor-wait'
                          : 'bg-[#E8E8E8] text-[#111111] border-[#888888] hover:bg-[#DCDCDC]'
                      }`}
                    >
                      <Crosshair className="w-3 h-3" aria-hidden="true" />
                      <span>
                        {calibration.mode === 'CALIBRATING'
                          ? `AT#${calibration.activeTagIndex} 보정중`
                          : 'AprilTag 재보정'}
                      </span>
                    </button>

                    <label className="inline-flex items-center gap-1 text-[#222222] whitespace-nowrap cursor-pointer shrink-0">
                      <input
                        type="checkbox"
                        checked={cameraRig.autoTrack}
                        onChange={(e) =>
                          handleCameraRigChange({ autoTrack: e.target.checked })
                        }
                        className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
                      />
                      <span>자동추적</span>
                    </label>

                    <div className="flex-1 min-w-[90px]">
                      <div className="flex justify-between text-[11px] text-[#444444]">
                        <label htmlFor="dock-pan">PTZ Pan</label>
                        <span className="font-mono tabular-nums text-[#111111]">
                          {servo.panServoDeg.toFixed(0)}°
                        </span>
                      </div>
                      <input
                        id="dock-pan"
                        type="range"
                        min={0}
                        max={180}
                        step={1}
                        value={Math.round(servo.panServoDeg)}
                        onChange={(e) =>
                          handleCameraRigChange({
                            autoTrack: false,
                            panDeg: globalPanFromServoDeg(cameraRig, parseFloat(e.target.value)),
                          })
                        }
                        className="w-full lab-slider"
                      />
                    </div>
                  </div>

                  <div className="flex items-center justify-end gap-2.5 text-[#222222] shrink-0">
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showFrustum}
                        onChange={(e) =>
                          handleLayersChange({ showFrustum: e.target.checked })
                        }
                        className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
                      />
                      <span>시야각</span>
                    </label>
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showTrail}
                        onChange={(e) =>
                          handleLayersChange({ showTrail: e.target.checked })
                        }
                        className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
                      />
                      <span>경로</span>
                    </label>
                    <label className="inline-flex items-center gap-1 cursor-pointer whitespace-nowrap">
                      <input
                        type="checkbox"
                        checked={layers.showLocalAxes}
                        onChange={(e) =>
                          handleLayersChange({ showLocalAxes: e.target.checked })
                        }
                        className="w-3.5 h-3.5 accent-[#2B579A] cursor-pointer"
                      />
                      <span>좌표축</span>
                    </label>
                  </div>
                </div>
              )}
            </div>
          </div>
        )}

        {activeTab === 'analysis' && (
          <SensorAnalysisView
            pose={pose}
            imu={imu}
            aruco={aruco}
            calibration={calibration}
            history={history}
            onTriggerCalibration={handleTriggerCalibration}
          />
        )}
      </main>
    </div>
  );
}
