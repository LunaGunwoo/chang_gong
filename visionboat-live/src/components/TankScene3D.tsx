import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import {
  ARUCO_DECK_HEIGHT_M,
  CORNER_APRILTAGS,
  TANK_DIMENSIONS,
  bodyPointToGlobal,
  getBoatBasis,
  getCameraBasis,
  globalToThree,
} from '../simulation/kinematics';
import {
  FLOOR_CARDINAL_APRILTAGS,
  FLOOR_TAG_CENTROID_RADIUS_M,
  buildAutonomousBoatGroup,
  buildFloorCentroidSquare,
  buildGoalPointGroup,
  buildPanTiltCameraRig,
  buildRescueTargetGroup,
  buildUnderwaterFloorAprilTagGroup,
  buildWaterTankGroup,
} from '../scene/buildModels';
import {
  createAprilTagTexture,
  createArucoTexture,
  createContactShadowTexture,
  createPoolInnerWallTexture,
  createPoolOuterWallTexture,
  createPoolWallBumpTexture,
  createTankFloorGridTexture,
  createWaterSurfaceTexture,
} from '../scene/textures';
import type {
  ArucoDetectionResult,
  BoatPose,
  CalibrationState,
  CameraRigState,
  CameraViewPreset,
  DisplayLayers,
  MissionEntities,
  TrailPoint,
} from '../types/telemetry';

export interface SceneLiveDataRef {
  pose: BoatPose;
  cameraRig: CameraRigState;
  aruco: ArucoDetectionResult;
  calibration: CalibrationState;
  mission: MissionEntities;
  trail: TrailPoint[];
  waveAmp: number;
  simTime: number;
  layers: DisplayLayers;
  liveMode?: boolean;
  liveVisibleAnchorIds?: number[];
  liveBoatDetected?: boolean;
  liveTargetDetected?: boolean;
  liveCameraDetected?: boolean;
  liveCalLocked?: boolean;
}

interface TankScene3DProps {
  liveRef: React.MutableRefObject<SceneLiveDataRef>;
  viewPreset: CameraViewPreset;
  onViewPresetChange: (preset: CameraViewPreset) => void;
  hudPose: BoatPose;
  hudAruco: ArucoDetectionResult;
  hudCalibration: CalibrationState;
  hudMission: MissionEntities;
  resetSignal: number;
  hudPosition?: 'bottom-left' | 'top-right';
  liveMode?: boolean;
  liveCameraDetected?: boolean;
  liveBoatDetected?: boolean;
  liveTargetDetected?: boolean;
  liveVisibleAnchorIds?: number[];
  liveCalLocked?: boolean;
  hudCameraRig?: CameraRigState;
}

const VIEW_PRESETS: Array<{ id: CameraViewPreset; label: string }> = [
  { id: 'iso', label: '등각 3D' },
  { id: 'top', label: '상단 평면' },
  { id: 'side', label: '측면 단면' },
  { id: 'camPov', label: '카메라 시점' },
];

function detectSoftwareWebGL(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) || '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return true;
  }
}

function getCameraPresetTarget(
  preset: CameraViewPreset,
  rig: CameraRigState,
  aspect = 1.6
): { pos: THREE.Vector3; target: THREE.Vector3 } {
  const narrowScale = aspect < 1.35 ? Math.min(1.55, 1.42 / Math.max(aspect, 0.72)) : 1.0;

  if (preset === 'top') {
    return {
      pos: new THREE.Vector3(0, 2.35 * narrowScale, 0.01),
      target: new THREE.Vector3(0, -0.05, 0),
    };
  }
  if (preset === 'side') {
    return {
      pos: new THREE.Vector3(0.0, 0.28 * narrowScale, 2.15 * narrowScale),
      target: new THREE.Vector3(0, -0.04, 0),
    };
  }
  if (preset === 'camPov') {
    const camBasis = getCameraBasis(rig);
    const camPos = globalToThree(camBasis.position);
    const lookTarget = globalToThree({
      x: camBasis.position.x + camBasis.forward.x * 1.4,
      y: camBasis.position.y + camBasis.forward.y * 1.4,
      z: camBasis.position.z + camBasis.forward.z * 1.4,
    });
    return {
      pos: new THREE.Vector3(camPos.x, camPos.y, camPos.z),
      target: new THREE.Vector3(lookTarget.x, lookTarget.y, lookTarget.z),
    };
  }
  // Default iso framing: showcases the full 120cm x 30cm sky-blue/navy round pool, front drain plug, and SW Arduino PTZ stand
  return {
    pos: new THREE.Vector3(1.62 * narrowScale, 1.24 * narrowScale, 1.76 * narrowScale),
    target: new THREE.Vector3(-0.16, 0.16, 0.10),
  };
}

// Reusable scratch math objects (zero per-frame GC)
const _vX = new THREE.Vector3();
const _vY = new THREE.Vector3();
const _vZ = new THREE.Vector3();
const _mat4 = new THREE.Matrix4();
const _quat = new THREE.Quaternion();
const _camGoalPos = new THREE.Vector3();
const _camGoalTarget = new THREE.Vector3();

export const TankScene3D: React.FC<TankScene3DProps> = ({
  liveRef,
  viewPreset,
  onViewPresetChange,
  hudPose,
  hudAruco,
  hudCalibration,
  hudMission,
  resetSignal,
  hudPosition = 'bottom-left',
  liveMode = false,
  liveCameraDetected = false,
  liveBoatDetected = false,
  liveTargetDetected = false,
  liveVisibleAnchorIds = [],
  liveCalLocked = false,
  hudCameraRig,
}) => {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const viewPresetRef = useRef<CameraViewPreset>(viewPreset);
  const transitionActiveRef = useRef<boolean>(false);
  const [contextLost, setContextLost] = useState(false);

  useEffect(() => {
    viewPresetRef.current = viewPreset;
    transitionActiveRef.current = true;
  }, [viewPreset, resetSignal]);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    const isSoftwareGl = detectSoftwareWebGL();
    const width = Math.max(container.clientWidth, 320);
    const height = Math.max(container.clientHeight, 260);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xdce1e6);
    scene.fog = new THREE.Fog(0xdce1e6, 5.5, 16);

    const camera = new THREE.PerspectiveCamera(40, width / height, 0.02, 25);
    const initialPreset = getCameraPresetTarget(
      viewPresetRef.current,
      liveRef.current.cameraRig,
      width / height
    );
    camera.position.copy(initialPreset.pos);

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.setSize(width, height, false);
    renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.08;
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.domElement.style.display = 'block';
    renderer.domElement.style.width = '100%';
    renderer.domElement.style.height = '100%';

    container.innerHTML = '';
    container.appendChild(renderer.domElement);

    // Studio PBR environment reflections
    const pmremGenerator = new THREE.PMREMGenerator(renderer);
    const envTarget = pmremGenerator.fromScene(new RoomEnvironment(), 0.04);
    scene.environment = envTarget.texture;
    pmremGenerator.dispose();

    // 3-Point Laboratory Lighting Rig (tight shadow frustum for 120 cm pool)
    const hemiLight = new THREE.HemisphereLight(0xf2f8fc, 0xb8ccd6, 1.0);
    scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight(0xfff6ea, 1.55);
    keyLight.position.set(1.8, 3.2, 1.6);
    keyLight.castShadow = !isSoftwareGl;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 9;
    keyLight.shadow.camera.left = -1.6;
    keyLight.shadow.camera.right = 1.6;
    keyLight.shadow.camera.top = 1.6;
    keyLight.shadow.camera.bottom = -1.6;
    keyLight.shadow.bias = -0.0005;
    keyLight.shadow.normalBias = 0.012;
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0xcce7f5, 0.70);
    rimLight.position.set(-2.2, 1.8, -1.8);
    scene.add(rimLight);

    // OrbitControls
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.copy(initialPreset.target);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.08;
    controls.maxPolarAngle = Math.PI * 0.495;
    controls.minDistance = 0.65;
    controls.maxDistance = 5.2;
    controls.update();

    const onControlStart = () => {
      if (viewPresetRef.current !== 'camPov') {
        transitionActiveRef.current = false;
      }
    };
    controls.addEventListener('start', onControlStart);

    // Procedural Textures
    const maxAniso = renderer.capabilities.getMaxAnisotropy();
    const arucoTex = createArucoTexture(maxAniso);
    const floorTex = createTankFloorGridTexture(
      TANK_DIMENSIONS.lengthX,
      TANK_DIMENSIONS.widthY,
      maxAniso
    );
    const waterSurfaceTex = createWaterSurfaceTexture(maxAniso);
    const shadowTex = createContactShadowTexture();
    const poolOuterTex = createPoolOuterWallTexture(maxAniso);
    const poolInnerTex = createPoolInnerWallTexture(maxAniso);
    const poolBumpTex = createPoolWallBumpTexture(maxAniso);

    // Scene Assemblies
    const tank = buildWaterTankGroup(
      TANK_DIMENSIONS,
      floorTex,
      waterSurfaceTex,
      shadowTex,
      poolOuterTex,
      poolInnerTex,
      poolBumpTex
    );
    scene.add(tank.root);

    const boat = buildAutonomousBoatGroup(arucoTex);
    scene.add(boat.root);

    const rescueTargetGroup = buildRescueTargetGroup();
    scene.add(rescueTargetGroup);

    const goalPointGroup = buildGoalPointGroup();
    scene.add(goalPointGroup);

    // 4 Underwater 15x15cm E/W/S/N Floor AprilTags + Blue Centroid Square (inscribed in 120cm pool)
    const aprilTagTextures = FLOOR_CARDINAL_APRILTAGS.map((tag) =>
      createAprilTagTexture(tag.id, maxAniso)
    );
    const floorAprilTagMeshes = FLOOR_CARDINAL_APRILTAGS.map((tag, i) => {
      const built = buildUnderwaterFloorAprilTagGroup(tag, aprilTagTextures[i]);
      scene.add(built.root);
      return { id: tag.id, ...built };
    });
    const floorYThree = -TANK_DIMENSIONS.depthZ - 0.005;
    const centroidSquare = buildFloorCentroidSquare(FLOOR_TAG_CENTROID_RADIUS_M, floorYThree + 0.009);
    scene.add(centroidSquare);

    // SINGLE Overhead Arduino Pan-Tilt Camera Rig
    const rigStateInit = liveRef.current.cameraRig;
    const camRig = buildPanTiltCameraRig(
      { x: rigStateInit.mountX, y: rigStateInit.mountY, z: rigStateInit.mountZ },
      floorYThree,
      'Arduino PTZ'
    );
    camRig.setActiveHighlight(true);
    scene.add(camRig.root);

    // Optical Ray Line (Single Arduino PTZ -> Boat ArUco #12 OR active Rim AprilTag during calibration)
    const rayGeo = new THREE.BufferGeometry();
    const rayPositions = new Float32Array(6);
    rayGeo.setAttribute('position', new THREE.BufferAttribute(rayPositions, 3));
    const rayMat = new THREE.LineDashedMaterial({
      color: 0x059669,
      dashSize: 0.045,
      gapSize: 0.025,
      transparent: true,
      opacity: 0.88,
    });
    const opticalRayLine = new THREE.Line(rayGeo, rayMat);
    opticalRayLine.renderOrder = 10;
    scene.add(opticalRayLine);

    // Trajectory Trail Line
    const MAX_TRAIL = 160;
    const trailPositions = new Float32Array(MAX_TRAIL * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    const trailMat = new THREE.LineBasicMaterial({
      color: 0xffffff,
      transparent: true,
      opacity: 0.85,
    });
    const trailLine = new THREE.Line(trailGeo, trailMat);
    trailLine.renderOrder = 9;
    scene.add(trailLine);

    let lastHfov = rigStateInit.hfovDeg;

    if (!isSoftwareGl) {
      renderer.compile(scene, camera);
    }

    const handleContextLost = (e: Event) => {
      e.preventDefault();
      setContextLost(true);
    };
    const handleContextRestored = () => {
      setContextLost(false);
    };
    renderer.domElement.addEventListener('webglcontextlost', handleContextLost);
    renderer.domElement.addEventListener('webglcontextrestored', handleContextRestored);

    const resizeObserver = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const nextW = Math.max(Math.floor(entry.contentRect.width), 200);
      const nextH = Math.max(Math.floor(entry.contentRect.height), 200);
      camera.aspect = nextW / nextH;
      camera.updateProjectionMatrix();
      renderer.setSize(nextW, nextH, false);
      renderer.render(scene, camera);
    });
    resizeObserver.observe(container);

    let lastMountX = rigStateInit.mountX;
    let lastMountY = rigStateInit.mountY;
    let lastMountZ = rigStateInit.mountZ;
    let lastPanDeg = rigStateInit.panDeg;
    let lastTiltDeg = rigStateInit.tiltDeg;
    let lastBoatX = liveRef.current.pose.x;
    let lastBoatY = liveRef.current.pose.y;
    let lastBoatYawDeg = liveRef.current.pose.yawDeg;
    let lastTargetX = liveRef.current.mission.rescueTarget.x;
    let lastTargetY = liveRef.current.mission.rescueTarget.y;
    let hadLiveTarget = false;
    let frameId = 0;
    let disposed = false;
    let prevClockMs = performance.now();

    function afterDraw(cb: () => void) {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      if (gl && typeof gl.fenceSync === 'function') {
        const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
        gl.flush();
        const poll = () => {
          if (disposed) {
            if (sync) gl.deleteSync(sync);
            return;
          }
          const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
          if (state === gl.UNSIGNALED) {
            frameId = window.setTimeout(poll, 5);
          } else {
            if (sync) gl.deleteSync(sync);
            frameId = window.setTimeout(cb, 80);
          }
        };
        frameId = window.setTimeout(poll, 5);
      } else {
        frameId = window.setTimeout(cb, 90);
      }
    }

    function shortestDegDelta(fromDeg: number, toDeg: number): number {
      return ((((toDeg - fromDeg + 180) % 360) + 360) % 360) - 180;
    }

    function updateSceneObjects(dt: number) {
      const data = liveRef.current;
      const { pose, cameraRig, aruco, calibration, mission, trail, layers } = data;
      const isLive = Boolean(data.liveMode);
      const liveAlpha = 1 - Math.exp(-10 * Math.max(dt, 0.016));

      if (isLive) {
        lastBoatX += (pose.x - lastBoatX) * liveAlpha;
        lastBoatY += (pose.y - lastBoatY) * liveAlpha;
        lastBoatYawDeg += shortestDegDelta(lastBoatYawDeg, pose.yawDeg) * liveAlpha;
      } else {
        lastBoatX = pose.x;
        lastBoatY = pose.y;
        lastBoatYawDeg = pose.yawDeg;
      }

      const renderPose: BoatPose = isLive
        ? { ...pose, x: lastBoatX, y: lastBoatY, yawDeg: lastBoatYawDeg }
        : pose;

      // 1. Update Single-Motor + Single-Rudder Boat Pose
      const boatPos3 = globalToThree({ x: renderPose.x, y: renderPose.y, z: renderPose.z });
      boat.root.position.set(boatPos3.x, boatPos3.y, boatPos3.z);

      const basis = getBoatBasis(renderPose.rollDeg, renderPose.pitchDeg, renderPose.yawDeg);
      const bx = globalToThree(basis.forward);
      const by = globalToThree(basis.up);
      const bz = globalToThree({ x: -basis.left.x, y: -basis.left.y, z: -basis.left.z });
      _vX.set(bx.x, bx.y, bx.z);
      _vY.set(by.x, by.y, by.z);
      _vZ.set(bz.x, bz.y, bz.z);
      _mat4.makeBasis(_vX, _vY, _vZ);
      _quat.setFromRotationMatrix(_mat4);
      boat.root.quaternion.copy(_quat);

      boat.localAxes.visible = layers.showLocalAxes;

      // Spin SINGLE propeller ONLY according to motor throttle
      boat.propeller.rotation.x += dt * renderPose.throttle * 28.0;

      // Physically deflect SINGLE stern steering rudder blade
      boat.rudderGroup.rotation.y = THREE.MathUtils.degToRad(-renderPose.rudderDeg);

      // Dynamic white stern foam wake proportional to motor thrust
      const wakeStrength = Math.min(Math.abs(renderPose.throttle), 1);
      const wakeMat = boat.wakeMesh.material as THREE.MeshBasicMaterial;
      wakeMat.opacity = wakeStrength * 0.42;
      boat.wakeMesh.scale.set(0.5 + wakeStrength * 0.85, 1, 0.7 + wakeStrength * 0.45);

      // 2. Update Rescue Target (핑크 요구조자) & Goal Point (목표지점) on flat still water surface
      if (isLive) {
        goalPointGroup.visible = false;
        const targetVisible = Boolean(data.liveTargetDetected);
        rescueTargetGroup.visible = targetVisible;
        if (targetVisible) {
          if (!hadLiveTarget) {
            hadLiveTarget = true;
            lastTargetX = mission.rescueTarget.x;
            lastTargetY = mission.rescueTarget.y;
          } else {
            lastTargetX += (mission.rescueTarget.x - lastTargetX) * liveAlpha;
            lastTargetY += (mission.rescueTarget.y - lastTargetY) * liveAlpha;
          }
          const t3 = globalToThree({ x: lastTargetX, y: lastTargetY, z: 0 });
          rescueTargetGroup.position.set(t3.x, t3.y, t3.z);
          rescueTargetGroup.rotation.set(0, 0, 0);
        } else {
          hadLiveTarget = false;
        }
      } else {
        hadLiveTarget = false;
        goalPointGroup.visible = true;
        rescueTargetGroup.visible = true;
        if (mission.targetCaptured) {
          const bowHoldGlobal = bodyPointToGlobal(renderPose, { x: 0.165, y: 0, z: 0.005 });
          const hold3 = globalToThree(bowHoldGlobal);
          rescueTargetGroup.position.set(hold3.x, hold3.y, hold3.z);
          rescueTargetGroup.rotation.set(0, THREE.MathUtils.degToRad(renderPose.yawDeg), 0);
        } else {
          const t3 = globalToThree({
            x: mission.rescueTarget.x,
            y: mission.rescueTarget.y,
            z: 0,
          });
          rescueTargetGroup.position.set(t3.x, t3.y, t3.z);
          rescueTargetGroup.rotation.set(0, 0, 0);
        }

        const g3 = globalToThree({
          x: mission.goalPoint.x,
          y: mission.goalPoint.y,
          z: 0,
        });
        goalPointGroup.position.set(g3.x, g3.y, g3.z);
      }

      // 3. Update 4 Underwater E/W/S/N Floor AprilTags scan status bezels
      for (let i = 0; i < floorAprilTagMeshes.length; i++) {
        const entry = floorAprilTagMeshes[i];
        if (isLive) {
          entry.setScanState(
            data.liveCalLocked || data.liveVisibleAnchorIds?.includes(entry.id) ? 'calibrated' : 'idle'
          );
        } else if (calibration.mode === 'CALIBRATING' && calibration.activeTagIndex === i) {
          entry.setScanState('scanning');
        } else if (calibration.calibratedTagIds.includes(i)) {
          entry.setScanState('calibrated');
        } else {
          entry.setScanState('idle');
        }
      }

      // 4. Update Dynamic Camera Mount & Pan-Tilt Servo Rig & Optical Ray
      const mountDelta =
        Math.abs(cameraRig.mountX - lastMountX) +
        Math.abs(cameraRig.mountY - lastMountY) +
        Math.abs(cameraRig.mountZ - lastMountZ);
      if (mountDelta > 1e-4) {
        lastMountX += (cameraRig.mountX - lastMountX) * liveAlpha;
        lastMountY += (cameraRig.mountY - lastMountY) * liveAlpha;
        lastMountZ += (cameraRig.mountZ - lastMountZ) * liveAlpha;
        camRig.setMountPosition({ x: lastMountX, y: lastMountY, z: lastMountZ });
      }
      if (isLive) {
        lastPanDeg += shortestDegDelta(lastPanDeg, cameraRig.panDeg) * liveAlpha;
        lastTiltDeg += (cameraRig.tiltDeg - lastTiltDeg) * liveAlpha;
      } else {
        lastPanDeg = cameraRig.panDeg;
        lastTiltDeg = cameraRig.tiltDeg;
      }
      camRig.panGroup.rotation.y = THREE.MathUtils.degToRad(lastPanDeg);
      camRig.tiltGroup.rotation.z = THREE.MathUtils.degToRad(lastTiltDeg);
      camRig.frustumGroup.visible = layers.showFrustum;
      camRig.setCalibrationVisual(!isLive && calibration.mode === 'CALIBRATING');

      if (Math.abs(cameraRig.hfovDeg - lastHfov) > 0.2) {
        camRig.updateFrustumGeometry(cameraRig.hfovDeg);
        lastHfov = cameraRig.hfovDeg;
      }

      opticalRayLine.visible = layers.showOpticalRay;
      if (layers.showOpticalRay) {
        const camPos3 = globalToThree({
          x: lastMountX,
          y: lastMountY,
          z: lastMountZ,
        });

        let target3;
        if (!isLive && calibration.mode === 'CALIBRATING' && calibration.activeTagIndex >= 0) {
          const activeTag = CORNER_APRILTAGS[calibration.activeTagIndex] || CORNER_APRILTAGS[0];
          target3 = globalToThree({ x: activeTag.x, y: activeTag.y, z: activeTag.z });
          rayMat.color.setHex(0xf59e0b); // amber calibration beam
          rayMat.opacity = 0.95;
        } else {
          const markerGlobal = bodyPointToGlobal(renderPose, {
            x: 0.0,
            y: 0,
            z: ARUCO_DECK_HEIGHT_M,
          });
          target3 = globalToThree(markerGlobal);
          if (isLive) {
            if (data.liveBoatDetected) {
              rayMat.color.setHex(0x059669);
              rayMat.opacity = 0.88;
            } else {
              rayMat.color.setHex(0xf59e0b);
              rayMat.opacity = 0.45;
            }
          } else if (aruco.visibilityStatus === 'LOCKED') {
            rayMat.color.setHex(0x059669);
            rayMat.opacity = 0.88;
          } else if (aruco.visibilityStatus === 'PARTIAL') {
            rayMat.color.setHex(0xd97706);
            rayMat.opacity = 0.78;
          } else {
            rayMat.color.setHex(0xdc2626);
            rayMat.opacity = 0.35;
          }
        }

        const posAttr = rayGeo.attributes.position as THREE.BufferAttribute;
        posAttr.setXYZ(0, camPos3.x, camPos3.y, camPos3.z);
        posAttr.setXYZ(1, target3.x, target3.y, target3.z);
        posAttr.needsUpdate = true;
        opticalRayLine.computeLineDistances();
      }

      // 5. Update Trajectory Trail
      trailLine.visible = layers.showTrail && trail.length > 1;
      if (trailLine.visible) {
        const count = Math.min(trail.length, MAX_TRAIL);
        const posAttr = trailGeo.attributes.position as THREE.BufferAttribute;
        const startIdx = trail.length - count;
        for (let i = 0; i < count; i++) {
          const pt = globalToThree(trail[startIdx + i]);
          posAttr.setXYZ(i, pt.x, pt.y + 0.012, pt.z);
        }
        posAttr.needsUpdate = true;
        trailGeo.setDrawRange(0, count);
      }

      // 6. Camera Preset Smooth Damping
      if (viewPresetRef.current === 'camPov') {
        const presetGoal = getCameraPresetTarget('camPov', cameraRig, camera.aspect);
        const alpha = 1 - Math.exp(-8 * dt);
        camera.position.lerp(presetGoal.pos, alpha);
        controls.target.lerp(presetGoal.target, alpha);
      } else if (transitionActiveRef.current) {
        const presetGoal = getCameraPresetTarget(
          viewPresetRef.current,
          cameraRig,
          camera.aspect
        );
        _camGoalPos.copy(presetGoal.pos);
        _camGoalTarget.copy(presetGoal.target);
        const alpha = 1 - Math.exp(-6.5 * dt);
        camera.position.lerp(_camGoalPos, alpha);
        controls.target.lerp(_camGoalTarget, alpha);
        if (
          camera.position.distanceToSquared(_camGoalPos) < 0.002 &&
          controls.target.distanceToSquared(_camGoalTarget) < 0.002
        ) {
          camera.position.copy(_camGoalPos);
          controls.target.copy(_camGoalTarget);
          transitionActiveRef.current = false;
        }
      }

      controls.update();
    }

    function tick() {
      if (disposed) return;
      const now = performance.now();
      const dt = Math.min((now - prevClockMs) / 1000, 0.1);
      prevClockMs = now;

      updateSceneObjects(dt);
      renderer.render(scene, camera);

      if (isSoftwareGl) {
        afterDraw(tick);
      } else {
        frameId = requestAnimationFrame(tick);
      }
    }

    tick();

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      window.clearTimeout(frameId);
      resizeObserver.disconnect();
      controls.removeEventListener('start', onControlStart);
      controls.dispose();
      renderer.domElement.removeEventListener('webglcontextlost', handleContextLost);
      renderer.domElement.removeEventListener('webglcontextrestored', handleContextRestored);

      scene.traverse((obj) => {
        if ((obj as THREE.Mesh).isMesh || (obj as THREE.Line).isLine) {
          const m = obj as THREE.Mesh;
          m.geometry?.dispose();
          if (Array.isArray(m.material)) {
            m.material.forEach((mat) => mat.dispose());
          } else {
            m.material?.dispose();
          }
        }
      });
      arucoTex.dispose();
      aprilTagTextures.forEach((t) => t.dispose());
      floorTex.dispose();
      waterSurfaceTex.dispose();
      shadowTex.dispose();
      poolOuterTex.dispose();
      poolInnerTex.dispose();
      poolBumpTex.dispose();
      envTarget.dispose();
      renderer.dispose();
    };
  }, [liveRef]);

  const arucoStatusText =
    hudAruco.visibilityStatus === 'LOCKED'
      ? '● ArUco #12 잠금'
      : hudAruco.visibilityStatus === 'PARTIAL'
      ? '▲ 부분 인식'
      : '✖ 시야 이탈';

  const arucoStatusColor =
    hudAruco.visibilityStatus === 'LOCKED'
      ? 'text-emerald-700'
      : hudAruco.visibilityStatus === 'PARTIAL'
      ? 'text-amber-700'
      : 'text-rose-700';

  const phaseText =
    hudMission.phase === 'APPROACH_TARGET'
      ? '구조대상 접근'
      : hudMission.phase === 'DELIVER_TO_GOAL'
      ? '목표지점 이송'
      : '구조 완료';

  return (
    <div
      className="relative flex-1 w-full h-full min-h-[420px] bg-[#DCE1E6] overflow-hidden select-none"
      data-testid="tank-scene-3d"
      data-aruco-status={hudAruco.visibilityStatus}
      data-mission-phase={hudMission.phase}
    >
      <div ref={mountRef} className="absolute inset-0" />

      {contextLost && (
        <div className="absolute inset-0 flex items-center justify-center bg-[#DCE1E6] text-[#222222] text-xs font-mono">
          WebGL 컨텍스트 복구 중...
        </div>
      )}

      {/* Top-Left Camera View Preset Selector */}
      <div className="absolute top-2 left-2 z-10 flex items-center gap-0.5 bg-[#E6E6E6] border border-[#8E8E8E] p-0.5">
        {VIEW_PRESETS.map((vp) => {
          const active = viewPreset === vp.id;
          return (
            <button
              key={vp.id}
              type="button"
              onClick={() => onViewPresetChange(vp.id)}
              className={`px-2 py-1 text-[11px] border whitespace-nowrap shrink-0 cursor-pointer ${
                active
                  ? 'bg-[#2B579A] text-white border-[#1B3A6B] font-bold'
                  : 'bg-[#F2F2F2] text-[#222222] border-[#B0B0B0] hover:bg-[#E0E0E0]'
              }`}
            >
              {vp.label}
            </button>
          );
        })}
      </div>

      {/* Compact Utilitarian Status Strip */}
      <div
        className={`absolute z-10 bg-[#F4F4F4] border border-[#8E8E8E] px-2.5 py-1 text-[11px] max-w-[calc(100%-16px)] ${
          hudPosition === 'top-right' ? 'top-2 right-2' : 'bottom-2 left-2'
        }`}
      >
        <div className="flex flex-wrap items-center gap-x-2.5 gap-y-0.5 font-mono tabular-nums text-[#111111]">
          <span>
            <span className="text-[#CC0000] font-bold mr-0.5">X:</span>
            {hudPose.x >= 0 ? '+' : ''}
            {hudPose.x.toFixed(2)}m
          </span>
          <span>
            <span className="text-[#007700] font-bold mr-0.5">Y:</span>
            {hudPose.y >= 0 ? '+' : ''}
            {hudPose.y.toFixed(2)}m
          </span>
          {liveMode ? (
            <>
              <span>Yaw:{hudPose.yawDeg.toFixed(0)}°</span>
              <span className="text-[#999999]" aria-hidden="true">|</span>
              <span className={`font-sans font-bold ${liveBoatDetected ? 'text-emerald-700' : 'text-amber-700'}`}>
                {liveBoatDetected ? '● ID #0 보트 인식' : '✖ ID #0 미검출'}
              </span>
              <span className="text-[#999999]" aria-hidden="true">|</span>
              <span className={`font-sans font-bold ${liveTargetDetected ? 'text-pink-600' : 'text-slate-500'}`}>
                {liveTargetDetected
                  ? `● 핑크 요구조자 (${hudMission.rescueTarget.x >= 0 ? '+' : ''}${hudMission.rescueTarget.x.toFixed(2)}, ${hudMission.rescueTarget.y >= 0 ? '+' : ''}${hudMission.rescueTarget.y.toFixed(2)})m`
                  : '○ 요구조자 미검출'}
              </span>
              <span className="text-[#999999]" aria-hidden="true">|</span>
              <span className={liveCameraDetected ? 'text-blue-700 font-bold' : 'text-amber-700'}>
                {liveCameraDetected && hudCameraRig
                  ? `CAM(${hudCameraRig.mountX.toFixed(2)},${hudCameraRig.mountY.toFixed(2)},${hudCameraRig.mountZ.toFixed(2)})m`
                  : 'CAM 미보정'}
              </span>
              <span className="text-[#999999]" aria-hidden="true">|</span>
              <span className="font-sans text-slate-700">
                {liveCalLocked
                  ? '🔒 CAM 고정됨 (동·서·남·북 잠금)'
                  : `수중태그 [${liveVisibleAnchorIds.length > 0 ? liveVisibleAnchorIds.join(',') : '없음'}] (${liveVisibleAnchorIds.length}/4)`}
              </span>
            </>
          ) : (
            <>
              <span>모터:{Math.round(hudPose.throttle * 100)}%</span>
              <span>
                조향:{hudPose.rudderDeg >= 0 ? '+' : ''}
                {hudPose.rudderDeg.toFixed(0)}°
              </span>
              <span className="text-[#999999]" aria-hidden="true">
                |
              </span>
              <span className="font-sans font-bold text-[#B45309]">{phaseText}</span>
              <span className="text-[#999999]" aria-hidden="true">
                |
              </span>
              <span
                className={`font-sans font-bold ${
                  hudCalibration.mode === 'CALIBRATING' ? 'text-[#B45309]' : arucoStatusColor
                }`}
              >
                {hudCalibration.mode === 'CALIBRATING'
                  ? `● AprilTag #${hudCalibration.activeTagIndex} 재보정 중 (${hudCalibration.calibratedTagIds.length}/4)`
                  : arucoStatusText}
              </span>
            </>
          )}
        </div>
      </div>

      {/* Orbit Hint positioned opposite the HUD bar */}
      <div
        className={`hidden sm:block absolute right-2 z-10 bg-[#F4F4F4] border border-[#9E9E9E] px-2 py-0.5 text-[10.5px] text-[#444444] ${
          hudPosition === 'bottom-left' ? 'top-2.5' : 'bottom-2'
        }`}
      >
        좌클릭: 회전 / 휠: 줌 / 우클릭: 이동
      </div>
    </div>
  );
};
