import * as THREE from 'three';
import {
  APRILTAG_SIZE_M,
  ARUCO_DECK_HEIGHT_M,
  ARUCO_MARKER_SIZE_M,
  CAMERA_ASPECT,
  TANK_DIMENSIONS,
  globalToThree,
} from '../simulation/kinematics';
import type { CornerAprilTag, TankDimensions } from '../types/telemetry';
import { createAxisLabelSprite } from './textures';

function createArrowAxis(
  dir: THREE.Vector3,
  length: number,
  color: number,
  radius = 0.005
): THREE.Group {
  const group = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({
    color,
    roughness: 0.35,
    metalness: 0.15,
  });
  const shaftLen = length * 0.80;
  const headLen = length * 0.20;

  const shaft = new THREE.Mesh(
    new THREE.CylinderGeometry(radius, radius, shaftLen, 10),
    mat
  );
  shaft.position.y = shaftLen / 2;

  const head = new THREE.Mesh(
    new THREE.ConeGeometry(radius * 2.4, headLen, 12),
    mat
  );
  head.position.y = shaftLen + headLen / 2;

  group.add(shaft, head);
  const up = new THREE.Vector3(0, 1, 0);
  const quat = new THREE.Quaternion().setFromUnitVectors(up, dir.clone().normalize());
  group.quaternion.copy(quat);
  return group;
}

/**
 * Builds a subdivided polar circular disc BufferGeometry in the XZ plane (y = 0)
 * so vertex-displaced water waves conform seamlessly to the 120 cm round pool wall.
 */
function createCircularWaterGeometry(
  radius: number,
  radialRings = 16,
  angularSegs = 56
): THREE.BufferGeometry {
  const positions: number[] = [];
  const normals: number[] = [];
  const uvs: number[] = [];
  const indices: number[] = [];

  // Center vertex (index 0)
  positions.push(0, 0, 0);
  normals.push(0, 1, 0);
  uvs.push(0.5, 0.5);

  for (let rIdx = 1; rIdx <= radialRings; rIdx++) {
    const r = (rIdx / radialRings) * radius;
    for (let aIdx = 0; aIdx < angularSegs; aIdx++) {
      const theta = (aIdx / angularSegs) * Math.PI * 2;
      const x = Math.cos(theta) * r;
      const z = Math.sin(theta) * r;
      positions.push(x, 0, z);
      normals.push(0, 1, 0);
      uvs.push(0.5 + x / (radius * 2), 0.5 + z / (radius * 2));
    }
  }

  // Inner fan triangles
  for (let aIdx = 0; aIdx < angularSegs; aIdx++) {
    const nextA = (aIdx + 1) % angularSegs;
    indices.push(0, 1 + nextA, 1 + aIdx);
  }

  // Concentric quad rings
  for (let rIdx = 1; rIdx < radialRings; rIdx++) {
    const ringStart = 1 + (rIdx - 1) * angularSegs;
    const nextRingStart = 1 + rIdx * angularSegs;
    for (let aIdx = 0; aIdx < angularSegs; aIdx++) {
      const nextA = (aIdx + 1) % angularSegs;
      const a = ringStart + aIdx;
      const b = ringStart + nextA;
      const c = nextRingStart + aIdx;
      const d = nextRingStart + nextA;
      indices.push(a, b, d);
      indices.push(a, d, c);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

/**
 * Builds a clean, simplified single-hull Autonomous Boat block model (24 cm scale for 120 cm pool):
 * - Simple flat-sided rectangular hull + wedge bow
 * - Top deck ArUco #12 fiducial marker plate
 * - 1 simple stern motor cylinder + 2-blade propeller
 * - 1 simple flat steering rudder blade
 * - Subtle stern wake plane + local XYZ axes
 */
export function buildAutonomousBoatGroup(arucoTexture: THREE.CanvasTexture): {
  root: THREE.Group;
  localAxes: THREE.Group;
  propeller: THREE.Object3D;
  rudderGroup: THREE.Group;
  wakeMesh: THREE.Mesh;
} {
  const root = new THREE.Group();
  root.name = 'SingleMotorRescueBoat';

  const hullMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0,
    roughness: 0.62,
    metalness: 0.05,
  });
  const darkMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    roughness: 0.5,
    metalness: 0.2,
  });
  const rudderMat = new THREE.MeshStandardMaterial({
    color: 0xea580c,
    roughness: 0.48,
    metalness: 0.08,
  });

  // 1. Simple flat-sided boat hull (~23.5 cm long x 10.6 cm wide x 4.0 cm deep)
  const hullShape = new THREE.Shape();
  hullShape.moveTo(-0.108, -0.053);
  hullShape.lineTo(0.060, -0.053);
  hullShape.lineTo(0.128, 0.0);
  hullShape.lineTo(0.060, 0.053);
  hullShape.lineTo(-0.108, 0.053);
  hullShape.closePath();

  const hullGeo = new THREE.ExtrudeGeometry(hullShape, {
    depth: 0.040,
    bevelEnabled: false,
  });
  hullGeo.rotateX(Math.PI / 2);
  const hullMesh = new THREE.Mesh(hullGeo, hullMat);
  hullMesh.position.set(0, 0.030, 0);
  hullMesh.castShadow = true;
  hullMesh.receiveShadow = true;
  root.add(hullMesh);

  // Thin dark top deck block supporting the ArUco plate
  const deckBlock = new THREE.Mesh(
    new THREE.BoxGeometry(ARUCO_MARKER_SIZE_M + 0.008, 0.024, ARUCO_MARKER_SIZE_M + 0.008),
    darkMat
  );
  deckBlock.position.set(-0.004, 0.042, 0);
  deckBlock.castShadow = true;
  root.add(deckBlock);

  // 2. Simple Single Stern Propulsion Motor Cylinder + 2-Blade Propeller
  const motorPod = new THREE.Mesh(
    new THREE.CylinderGeometry(0.009, 0.009, 0.028, 12),
    darkMat
  );
  motorPod.rotation.z = Math.PI / 2;
  motorPod.position.set(-0.122, -0.006, 0);
  root.add(motorPod);

  const propeller = new THREE.Group();
  propeller.position.set(-0.139, -0.006, 0);
  const blade1 = new THREE.Mesh(new THREE.BoxGeometry(0.0035, 0.028, 0.006), darkMat);
  const blade2 = new THREE.Mesh(new THREE.BoxGeometry(0.0035, 0.006, 0.028), darkMat);
  propeller.add(blade1, blade2);
  root.add(propeller);

  // 3. Simple Single Stern Steering Rudder Blade
  const rudderGroup = new THREE.Group();
  rudderGroup.position.set(-0.156, 0.003, 0);
  const rudderShaft = new THREE.Mesh(
    new THREE.CylinderGeometry(0.0028, 0.0028, 0.036, 8),
    darkMat
  );
  const rudderBlade = new THREE.Mesh(
    new THREE.BoxGeometry(0.026, 0.032, 0.005),
    rudderMat
  );
  rudderBlade.position.set(-0.013, -0.014, 0);
  rudderGroup.add(rudderShaft, rudderBlade);
  root.add(rudderGroup);

  // 4. Subtle White Stern Wake Plane
  const wakeGeo = new THREE.PlaneGeometry(0.16, 0.062);
  wakeGeo.rotateX(-Math.PI / 2);
  const wakeMat = new THREE.MeshBasicMaterial({
    color: 0xffffff,
    transparent: true,
    opacity: 0.0,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  const wakeMesh = new THREE.Mesh(wakeGeo, wakeMat);
  wakeMesh.position.set(-0.24, 0.004, 0);
  wakeMesh.renderOrder = 5;
  root.add(wakeMesh);

  // 5. Top Deck ArUco #12 Marker Plate
  const arucoMat = new THREE.MeshStandardMaterial({
    map: arucoTexture,
    color: 0xffffff,
    roughness: 0.85,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const arucoPlate = new THREE.Mesh(
    new THREE.PlaneGeometry(ARUCO_MARKER_SIZE_M, ARUCO_MARKER_SIZE_M),
    arucoMat
  );
  arucoPlate.rotation.x = -Math.PI / 2;
  arucoPlate.position.set(-0.004, ARUCO_DECK_HEIGHT_M - 0.008, 0);
  root.add(arucoPlate);

  // 6. Local Body Coordinate Axes Triad
  const localAxes = new THREE.Group();
  localAxes.position.set(0, ARUCO_DECK_HEIGHT_M + 0.002, 0);
  localAxes.add(createArrowAxis(new THREE.Vector3(1, 0, 0), 0.125, 0xdc2626, 0.0032));
  localAxes.add(createArrowAxis(new THREE.Vector3(0, 0, -1), 0.105, 0x16a34a, 0.0032));
  localAxes.add(createArrowAxis(new THREE.Vector3(0, 1, 0), 0.105, 0x2563eb, 0.0032));
  root.add(localAxes);

  return { root, localAxes, propeller, rudderGroup, wakeMesh };
}

/**
 * Builds the 3D Rescue Target as a vivid pink floating rescue victim marker (핑크 요구조자).
 */
export function buildRescueTargetGroup(): THREE.Group {
  const group = new THREE.Group();
  group.name = 'RescueTarget';

  const pinkMat = new THREE.MeshStandardMaterial({
    color: 0xec4899,
    emissive: 0x9d174d,
    emissiveIntensity: 0.28,
    roughness: 0.35,
    metalness: 0.05,
  });

  const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.044, 24, 18), pinkMat);
  sphere.position.y = 0.026;
  sphere.castShadow = true;
  sphere.receiveShadow = true;
  group.add(sphere);

  const haloMat = new THREE.MeshBasicMaterial({
    color: 0xf472b6,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.88,
  });
  const halo = new THREE.Mesh(new THREE.RingGeometry(0.05, 0.068, 32), haloMat);
  halo.rotation.x = -Math.PI / 2;
  halo.position.y = 0.005;
  group.add(halo);

  const label = createAxisLabelSprite('핑크 요구조자', '#DB2777');
  label.position.set(0, 0.125, 0);
  group.add(label);

  return group;
}

/**
 * Builds the 3D Goal Point / Rescue Return Zone (목표지점: emerald floating ring + 4 marker buoys).
 */
export function buildGoalPointGroup(): THREE.Group {
  const group = new THREE.Group();
  group.name = 'GoalPoint';

  const emeraldMat = new THREE.MeshStandardMaterial({
    color: 0x059669,
    roughness: 0.35,
    metalness: 0.12,
  });
  const whiteMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.5,
  });

  const outerRing = new THREE.Mesh(
    new THREE.RingGeometry(0.088, 0.115, 36),
    new THREE.MeshBasicMaterial({
      color: 0x10b981,
      transparent: true,
      opacity: 0.78,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  outerRing.rotation.x = -Math.PI / 2;
  outerRing.position.y = 0.007;
  outerRing.renderOrder = 6;
  group.add(outerRing);

  const innerDisc = new THREE.Mesh(
    new THREE.CircleGeometry(0.088, 36),
    new THREE.MeshBasicMaterial({
      color: 0x10b981,
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  innerDisc.rotation.x = -Math.PI / 2;
  innerDisc.position.y = 0.006;
  innerDisc.renderOrder = 5;
  group.add(innerDisc);

  for (let i = 0; i < 4; i++) {
    const ang = (i * Math.PI) / 2 + Math.PI / 4;
    const bx = Math.cos(ang) * 0.112;
    const bz = Math.sin(ang) * 0.112;
    const buoy = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.010, 0.036, 10), emeraldMat);
    buoy.position.set(bx, 0.012, bz);
    const tip = new THREE.Mesh(new THREE.SphereGeometry(0.009, 10, 8), whiteMat);
    tip.position.set(bx, 0.030, bz);
    group.add(buoy, tip);
  }

  const label = createAxisLabelSprite('목표지점', '#059669');
  label.position.set(0, 0.13, 0);
  group.add(label);

  return group;
}

/**
 * Builds a fixed Rim AprilTag 36h11 Ground-Control Calibration Anchor clipped onto the circular pool rim.
 */
export function buildCornerAprilTagGroup(
  tag: CornerAprilTag,
  aprilTagTexture: THREE.CanvasTexture
): {
  root: THREE.Group;
  setScanState: (state: 'idle' | 'scanning' | 'calibrated') => void;
} {
  const root = new THREE.Group();
  root.name = `CornerAprilTag_${tag.id}`;

  const pos3 = globalToThree({ x: tag.x, y: tag.y, z: tag.z });
  root.position.set(pos3.x, pos3.y, pos3.z);

  const bracketMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.42,
    metalness: 0.65,
  });

  const bezelMat = new THREE.MeshBasicMaterial({
    color: 0x0284c7,
  });

  const plateSize = APRILTAG_SIZE_M + 0.014;
  const backing = new THREE.Mesh(
    new THREE.BoxGeometry(plateSize, 0.009, plateSize),
    bracketMat
  );
  backing.position.y = -0.0045;
  backing.castShadow = true;
  backing.receiveShadow = true;
  root.add(backing);

  const bezel = new THREE.Mesh(
    new THREE.BoxGeometry(plateSize + 0.009, 0.006, plateSize + 0.009),
    bezelMat
  );
  bezel.position.y = -0.006;
  root.add(bezel);

  const tagMat = new THREE.MeshStandardMaterial({
    map: aprilTagTexture,
    color: 0xffffff,
    roughness: 0.85,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const tagPlane = new THREE.Mesh(
    new THREE.PlaneGeometry(APRILTAG_SIZE_M, APRILTAG_SIZE_M),
    tagMat
  );
  tagPlane.rotation.x = -Math.PI / 2;
  tagPlane.position.y = 0.001;
  root.add(tagPlane);

  const label = createAxisLabelSprite(`AT#${tag.id} (${tag.cornerName})`, '#0369A1');
  label.scale.set(0.155, 0.048, 1);
  label.position.set(0, 0.072, 0);
  root.add(label);

  const setScanState = (state: 'idle' | 'scanning' | 'calibrated') => {
    if (state === 'scanning') {
      bezelMat.color.setHex(0xf59e0b);
      label.material.opacity = 1.0;
    } else if (state === 'calibrated') {
      bezelMat.color.setHex(0x10b981);
      label.material.opacity = 0.92;
    } else {
      bezelMat.color.setHex(0x0284c7);
      label.material.opacity = 0.8;
    }
  };

  return { root, setScanState };
}

export interface FloorAprilTagAnchor {
  id: number;
  label: string;
  shortName: string;
  x: number;
  y: number;
  z: number;
}

export const FLOOR_TAG_OUTER_M = 0.15;
export const FLOOR_TAG_BLACK_M = 0.145;
export const FLOOR_TAG_CENTROID_RADIUS_M =
  Math.sqrt(TANK_DIMENSIONS.radius ** 2 - (FLOOR_TAG_OUTER_M / 2) ** 2) - FLOOR_TAG_OUTER_M / 2;

const FLOOR_TAG_Z = -TANK_DIMENSIONS.depthZ + 0.006;

export const FLOOR_CARDINAL_APRILTAGS: FloorAprilTagAnchor[] = [
  { id: 1, label: '#1 동(E)', shortName: '동(E)', x: FLOOR_TAG_CENTROID_RADIUS_M, y: 0, z: FLOOR_TAG_Z },
  { id: 2, label: '#2 서(W)', shortName: '서(W)', x: -FLOOR_TAG_CENTROID_RADIUS_M, y: 0, z: FLOOR_TAG_Z },
  { id: 3, label: '#3 남(S)', shortName: '남(S)', x: 0, y: -FLOOR_TAG_CENTROID_RADIUS_M, z: FLOOR_TAG_Z },
  { id: 4, label: '#4 북(N)', shortName: '북(N)', x: 0, y: FLOOR_TAG_CENTROID_RADIUS_M, z: FLOOR_TAG_Z },
];

/**
 * Builds an underwater 15x15 cm waterproof floor AprilTag anchored at E/W/S/N with its red centroid dot.
 */
export function buildUnderwaterFloorAprilTagGroup(
  tag: FloorAprilTagAnchor,
  aprilTagTexture: THREE.CanvasTexture
): {
  root: THREE.Group;
  setScanState: (state: 'idle' | 'scanning' | 'calibrated') => void;
} {
  const root = new THREE.Group();
  root.name = `UnderwaterFloorAprilTag_${tag.id}`;

  const pos3 = globalToThree({ x: tag.x, y: tag.y, z: tag.z });
  root.position.set(pos3.x, pos3.y, pos3.z);

  const bezelMat = new THREE.MeshBasicMaterial({ color: 0x0284c7 });
  const bezel = new THREE.Mesh(
    new THREE.PlaneGeometry(FLOOR_TAG_OUTER_M + 0.01, FLOOR_TAG_OUTER_M + 0.01),
    bezelMat
  );
  bezel.rotation.x = -Math.PI / 2;
  bezel.position.y = 0.0005;
  bezel.renderOrder = 1;
  root.add(bezel);

  const cardBacking = new THREE.Mesh(
    new THREE.PlaneGeometry(FLOOR_TAG_OUTER_M, FLOOR_TAG_OUTER_M),
    new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.6, metalness: 0.0 })
  );
  cardBacking.rotation.x = -Math.PI / 2;
  cardBacking.position.y = 0.001;
  cardBacking.renderOrder = 2;
  root.add(cardBacking);

  const tagMat = new THREE.MeshStandardMaterial({
    map: aprilTagTexture,
    color: 0xffffff,
    roughness: 0.78,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const tagPlane = new THREE.Mesh(
    new THREE.PlaneGeometry(FLOOR_TAG_BLACK_M, FLOOR_TAG_BLACK_M),
    tagMat
  );
  tagPlane.rotation.x = -Math.PI / 2;
  tagPlane.position.y = 0.0016;
  tagPlane.renderOrder = 2;
  root.add(tagPlane);

  const centroidDot = new THREE.Mesh(
    new THREE.CircleGeometry(0.011, 20),
    new THREE.MeshBasicMaterial({ color: 0xdc2626 })
  );
  centroidDot.rotation.x = -Math.PI / 2;
  centroidDot.position.y = 0.0024;
  centroidDot.renderOrder = 3;
  root.add(centroidDot);

  const label = createAxisLabelSprite(tag.label, '#0369A1');
  label.scale.set(0.145, 0.044, 1);
  label.position.set(0, 0.065, 0);
  root.add(label);

  const setScanState = (state: 'idle' | 'scanning' | 'calibrated') => {
    if (state === 'scanning') {
      bezelMat.color.setHex(0xf59e0b);
      label.material.opacity = 1.0;
    } else if (state === 'calibrated') {
      bezelMat.color.setHex(0x10b981);
      label.material.opacity = 0.95;
    } else {
      bezelMat.color.setHex(0x0284c7);
      label.material.opacity = 0.75;
    }
  };

  return { root, setScanState };
}

/**
 * Builds the royal-blue diamond connecting the centroids of the 4 underwater floor AprilTags.
 */
export function buildFloorCentroidSquare(radiusM: number, floorYThree: number): THREE.Line {
  const y = floorYThree + 0.008;
  const ptsGlobal = [
    { x: 0, y: radiusM, z: 0 },
    { x: radiusM, y: 0, z: 0 },
    { x: 0, y: -radiusM, z: 0 },
    { x: -radiusM, y: 0, z: 0 },
    { x: 0, y: radiusM, z: 0 },
  ];
  const pts = ptsGlobal.map((pt) => {
    const p3 = globalToThree(pt);
    return new THREE.Vector3(p3.x, y, p3.z);
  });
  const geom = new THREE.BufferGeometry().setFromPoints(pts);
  const mat = new THREE.LineBasicMaterial({
    color: 0x1d4ed8,
    transparent: true,
    opacity: 0.88,
  });
  const line = new THREE.Line(geom, mat);
  line.renderOrder = 3;
  return line;
}

/**
 * Builds the overhead aluminum profile stand + Arduino Uno controller + 2-DOF Pan-Tilt Servo Gimbal + FOV frustum
 * scaled accurately beside the 120 cm diameter round pool.
 */
export function buildPanTiltCameraRig(
  mountPosGlobal: { x: number; y: number; z: number },
  floorYThree: number,
  labelText = 'Arduino PTZ'
): {
  root: THREE.Group;
  panGroup: THREE.Group;
  tiltGroup: THREE.Group;
  frustumGroup: THREE.Group;
  updateFrustumGeometry: (hfovDeg: number, rangeM?: number) => void;
  setActiveHighlight: (active: boolean) => void;
  setCalibrationVisual: (calibrating: boolean) => void;
  setMountPosition: (mountPosGlobal: { x: number; y: number; z: number }) => void;
} {
  const root = new THREE.Group();
  root.name = `ArduinoPanTiltRig_${labelText}`;

  const gantryMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.32,
    metalness: 0.72,
  });
  const arduinoPcbMat = new THREE.MeshStandardMaterial({
    color: 0x00878f,
    roughness: 0.45,
    metalness: 0.15,
  });
  const servoBlackMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.50,
    metalness: 0.25,
  });
  const servoBracketMat = new THREE.MeshStandardMaterial({
    color: 0xcbd5e1,
    roughness: 0.24,
    metalness: 0.82,
  });
  const lensGlassMat = new THREE.MeshPhysicalMaterial({
    color: 0x0c4a6e,
    roughness: 0.08,
    metalness: 0.15,
    clearcoat: 1.0,
  });

  // Vertical aluminum extrusion stand grounded outside the pool rim (unit-height for zero-alloc scaling)
  const pillar = new THREE.Mesh(
    new THREE.BoxGeometry(0.032, 1.0, 0.032),
    gantryMat
  );
  pillar.castShadow = true;
  root.add(pillar);

  const basePlate = new THREE.Mesh(
    new THREE.BoxGeometry(0.16, 0.014, 0.16),
    servoBlackMat
  );
  root.add(basePlate);

  // Cantilevered jib arm from stand inward to PTZ head (unit-length for zero-alloc scaling)
  const arm = new THREE.Mesh(new THREE.BoxGeometry(1.0, 0.024, 0.024), gantryMat);
  root.add(arm);

  // Arduino Uno Control Board mounted on top of cantilever arm (true ~75x53 mm size)
  const arduinoGroup = new THREE.Group();
  const arduinoBoard = new THREE.Mesh(new THREE.BoxGeometry(0.075, 0.007, 0.055), arduinoPcbMat);
  const usbPort = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.012, 0.014), servoBracketMat);
  usbPort.position.set(-0.031, 0.006, -0.010);
  arduinoGroup.add(arduinoBoard, usbPort);
  root.add(arduinoGroup);

  const headGroup = new THREE.Group();
  root.add(headGroup);

  // Base Pan Servo (MG996R true scale ~40x36x20 mm)
  const panServoBody = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.036, 0.024), servoBlackMat);
  panServoBody.position.set(0, 0.036, 0);
  headGroup.add(panServoBody);

  const statusRingMat = new THREE.MeshBasicMaterial({ color: 0x0d7a82 });
  const statusRing = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.006, 14), statusRingMat);
  statusRing.position.set(0, 0.072, 0);
  headGroup.add(statusRing);

  const camLabel = createAxisLabelSprite(labelText, '#0D7A82');
  camLabel.position.set(0, 0.145, 0);
  headGroup.add(camLabel);

  // Articulated Pan Group
  const panGroup = new THREE.Group();
  headGroup.add(panGroup);

  const setMountPosition = (nextMountGlobal: { x: number; y: number; z: number }) => {
    const mountThree = globalToThree(nextMountGlobal);
    const rCam = Math.hypot(nextMountGlobal.x, nextMountGlobal.y);
    let pillarGlobalX: number;
    let pillarGlobalY: number;
    if (rCam < 0.05) {
      pillarGlobalX = -0.65;
      pillarGlobalY = -0.65;
    } else {
      const scale = Math.max(0.76, rCam + 0.16) / rCam;
      pillarGlobalX = nextMountGlobal.x * scale;
      pillarGlobalY = nextMountGlobal.y * scale;
    }
    const pillarThree = globalToThree({ x: pillarGlobalX, y: pillarGlobalY, z: nextMountGlobal.z });
    const pillarHeight = Math.max(0.15, mountThree.y - floorYThree + 0.08);

    pillar.scale.set(1, pillarHeight, 1);
    pillar.position.set(pillarThree.x, floorYThree + pillarHeight / 2, pillarThree.z);
    basePlate.position.set(pillarThree.x, floorYThree + 0.007, pillarThree.z);

    const armDx = mountThree.x - pillarThree.x;
    const armDz = mountThree.z - pillarThree.z;
    const armLen = Math.max(0.05, Math.hypot(armDx, armDz));
    const armYaw = -Math.atan2(armDz, armDx);

    arm.scale.set(armLen, 1, 1);
    arm.position.set(
      (pillarThree.x + mountThree.x) / 2,
      mountThree.y + 0.056,
      (pillarThree.z + mountThree.z) / 2
    );
    arm.rotation.y = armYaw;

    arduinoGroup.position.set(
      mountThree.x - armDx * 0.45,
      mountThree.y + 0.074,
      mountThree.z - armDz * 0.45
    );
    arduinoGroup.rotation.y = armYaw;

    headGroup.position.set(mountThree.x, mountThree.y, mountThree.z);
  };

  setMountPosition(mountPosGlobal);

  const yokeTop = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.007, 0.058), servoBracketMat);
  yokeTop.position.set(0, 0.018, 0);
  panGroup.add(yokeTop);
  for (const side of [-1, 1]) {
    const yokeArm = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.038, 0.006), servoBracketMat);
    yokeArm.position.set(0, -0.001, side * 0.027);
    panGroup.add(yokeArm);
  }
  const tiltServoBody = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.024, 0.016), servoBlackMat);
  tiltServoBody.position.set(-0.004, -0.002, 0.038);
  panGroup.add(tiltServoBody);

  // Articulated Tilt Group (+X = optical forward axis)
  const tiltGroup = new THREE.Group();
  panGroup.add(tiltGroup);

  const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.054, 0.036, 0.040), servoBlackMat);
  camBody.position.set(0.006, 0, 0);
  camBody.castShadow = true;
  tiltGroup.add(camBody);

  const barrel = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.016, 0.024, 16), servoBracketMat);
  barrel.rotation.z = -Math.PI / 2;
  barrel.position.set(0.041, 0, 0);
  tiltGroup.add(barrel);

  const glass = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.005, 16), lensGlassMat);
  glass.rotation.z = -Math.PI / 2;
  glass.position.set(0.054, 0, 0);
  tiltGroup.add(glass);

  // Dynamic FOV Frustum
  const frustumGroup = new THREE.Group();
  frustumGroup.position.set(0.052, 0, 0);
  tiltGroup.add(frustumGroup);

  const wireMat = new THREE.LineBasicMaterial({
    color: 0x0d7a82,
    transparent: true,
    opacity: 0.65,
  });
  const volMat = new THREE.MeshBasicMaterial({
    color: 0x14b8a6,
    transparent: true,
    opacity: 0.05,
    side: THREE.DoubleSide,
    depthWrite: false,
  });

  let frustumWire: THREE.LineSegments | null = null;
  let frustumVol: THREE.Mesh | null = null;

  const updateFrustumGeometry = (hfovDeg: number, rangeM = 1.48) => {
    if (frustumWire) {
      frustumWire.geometry.dispose();
      frustumGroup.remove(frustumWire);
    }
    if (frustumVol) {
      frustumVol.geometry.dispose();
      frustumGroup.remove(frustumVol);
    }

    const halfH = Math.tan(THREE.MathUtils.degToRad(hfovDeg) / 2);
    const halfV = halfH / CAMERA_ASPECT;
    const fw = rangeM * halfH;
    const fh = rangeM * halfV;

    const apex = new THREE.Vector3(0, 0, 0);
    const tl = new THREE.Vector3(rangeM, fh, -fw);
    const tr = new THREE.Vector3(rangeM, fh, fw);
    const br = new THREE.Vector3(rangeM, -fh, fw);
    const bl = new THREE.Vector3(rangeM, -fh, -fw);

    const linePts = [
      apex, tl, apex, tr, apex, br, apex, bl,
      tl, tr, tr, br, br, bl, bl, tl,
    ];
    const wireGeo = new THREE.BufferGeometry().setFromPoints(linePts);
    frustumWire = new THREE.LineSegments(wireGeo, wireMat);
    frustumWire.renderOrder = 8;
    frustumGroup.add(frustumWire);

    const volPositions = new Float32Array([
      0, 0, 0, tl.x, tl.y, tl.z, tr.x, tr.y, tr.z,
      0, 0, 0, tr.x, tr.y, tr.z, br.x, br.y, br.z,
      0, 0, 0, br.x, br.y, br.z, bl.x, bl.y, bl.z,
      0, 0, 0, bl.x, bl.y, bl.z, tl.x, tl.y, tl.z,
    ]);
    const volGeo = new THREE.BufferGeometry();
    volGeo.setAttribute('position', new THREE.BufferAttribute(volPositions, 3));
    frustumVol = new THREE.Mesh(volGeo, volMat);
    frustumVol.renderOrder = 7;
    frustumGroup.add(frustumVol);
  };

  const setActiveHighlight = (active: boolean) => {
    wireMat.opacity = active ? 0.65 : 0.14;
    wireMat.color.setHex(active ? 0x0d7a82 : 0x64748b);
    volMat.opacity = active ? 0.045 : 0.012;
    statusRingMat.color.setHex(active ? 0x10b981 : 0x94a3b8);
    camLabel.material.opacity = active ? 1.0 : 0.72;
  };

  const setCalibrationVisual = (calibrating: boolean) => {
    if (calibrating) {
      wireMat.color.setHex(0xf59e0b);
      wireMat.opacity = 0.85;
      volMat.color.setHex(0xf59e0b);
      volMat.opacity = 0.07;
      statusRingMat.color.setHex(0xf59e0b);
    } else {
      wireMat.color.setHex(0x0d7a82);
      wireMat.opacity = 0.65;
      volMat.color.setHex(0x14b8a6);
      volMat.opacity = 0.045;
      statusRingMat.color.setHex(0x10b981);
    }
  };

  updateFrustumGeometry(58);

  return {
    root,
    panGroup,
    tiltGroup,
    frustumGroup,
    updateFrustumGeometry,
    setActiveHighlight,
    setCalibrationVisual,
    setMountPosition,
  };
}

/**
 * Builds the 120 cm diameter x 30 cm height foldable round PVC pool matching the user's reference photo:
 * - Sky-blue 28-panel folding outer PVC wall with recessed vertical seam grooves
 * - Dark-navy 28-panel inner PVC wall & rolled dark-navy top rim binding
 * - Dark-navy anti-slip PVC floor
 * - Bottom-front sky-blue welded flange & black twist drain valve plug
 * - Circular animated blue rippled water surface at Z = 0.0 m (21 cm depth, 9 cm freeboard)
 */
export function buildWaterTankGroup(
  dims: TankDimensions,
  floorGridTex: THREE.CanvasTexture,
  waterSurfaceTex: THREE.CanvasTexture,
  contactShadowTex: THREE.CanvasTexture,
  poolOuterTex: THREE.CanvasTexture,
  poolInnerTex: THREE.CanvasTexture,
  poolBumpTex: THREE.CanvasTexture
): {
  root: THREE.Group;
  waterMesh: THREE.Mesh;
  waterBasePositions: Float32Array;
  waterTexture: THREE.CanvasTexture;
} {
  const root = new THREE.Group();
  root.name = 'FoldableRoundPool120x30';

  const { radius, depthZ, freeboardZ } = dims;
  const totalHeight = depthZ + freeboardZ; // 0.30 m (30 cm)
  const floorY = -depthZ;                  // -0.21 m
  const topY = freeboardZ;                 // +0.09 m
  const midY = (floorY + topY) / 2;        // -0.06 m
  const outerR = radius + 0.006;           // 0.606 m (diameter ~121 cm outer)
  const innerR = radius - 0.006;           // 0.594 m (diameter ~119 cm inner)

  // 1. Clean studio floor & soft circular contact shadow directly under the pool
  const labFloorY = floorY - 0.005;
  const labFloor = new THREE.Mesh(
    new THREE.PlaneGeometry(14, 14),
    new THREE.MeshStandardMaterial({
      color: 0xe6ebef,
      roughness: 0.90,
      metalness: 0.02,
    })
  );
  labFloor.rotation.x = -Math.PI / 2;
  labFloor.position.y = labFloorY;
  labFloor.receiveShadow = true;
  root.add(labFloor);

  const shadowDisc = new THREE.Mesh(
    new THREE.CircleGeometry(outerR + 0.24, 64),
    new THREE.MeshBasicMaterial({
      map: contactShadowTex,
      transparent: true,
      depthWrite: false,
      opacity: 0.72,
    })
  );
  shadowDisc.rotation.x = -Math.PI / 2;
  shadowDisc.position.y = labFloorY + 0.002;
  root.add(shadowDisc);

  // 2. Outer Sky-Blue Foldable Paneled PVC Wall (28 vertical folding boards)
  const outerWallMat = new THREE.MeshStandardMaterial({
    map: poolOuterTex,
    bumpMap: poolBumpTex,
    bumpScale: 0.0045,
    color: 0xffffff,
    roughness: 0.64,
    metalness: 0.02,
  });
  const outerWall = new THREE.Mesh(
    new THREE.CylinderGeometry(outerR, outerR, totalHeight, 84, 1, true),
    outerWallMat
  );
  outerWall.position.y = midY;
  outerWall.castShadow = true;
  outerWall.receiveShadow = true;
  root.add(outerWall);

  // 3. Inner Dark-Navy Paneled PVC Wall (BackSide of inner cylinder)
  const innerWallMat = new THREE.MeshStandardMaterial({
    map: poolInnerTex,
    bumpMap: poolBumpTex,
    bumpScale: 0.003,
    color: 0xffffff,
    roughness: 0.70,
    metalness: 0.02,
    side: THREE.BackSide,
  });
  const innerWall = new THREE.Mesh(
    new THREE.CylinderGeometry(innerR, innerR, totalHeight, 84, 1, true),
    innerWallMat
  );
  innerWall.position.y = midY;
  innerWall.receiveShadow = true;
  root.add(innerWall);

  // 4. Rolled Dark-Navy Top Rim Binding (Torus lip around top of the 30 cm wall)
  const rimMat = new THREE.MeshStandardMaterial({
    color: 0x152238,
    roughness: 0.62,
    metalness: 0.04,
  });
  const topRim = new THREE.Mesh(
    new THREE.TorusGeometry((outerR + innerR) / 2, 0.010, 16, 84),
    rimMat
  );
  topRim.rotation.x = Math.PI / 2;
  topRim.position.y = topY;
  topRim.castShadow = true;
  topRim.receiveShadow = true;
  root.add(topRim);

  // Thin welded bottom rim seam sitting flush on the floor
  const bottomSeam = new THREE.Mesh(
    new THREE.TorusGeometry(outerR - 0.001, 0.0045, 10, 84),
    new THREE.MeshStandardMaterial({
      color: 0x4280c2,
      roughness: 0.65,
      metalness: 0.02,
    })
  );
  bottomSeam.rotation.x = Math.PI / 2;
  bottomSeam.position.y = floorY + 0.003;
  root.add(bottomSeam);

  // 5. Dark-Navy Anti-Slip PVC Pool Bottom Floor
  const poolFloorMesh = new THREE.Mesh(
    new THREE.CircleGeometry(innerR + 0.004, 72),
    new THREE.MeshStandardMaterial({
      map: floorGridTex,
      color: 0xffffff,
      roughness: 0.78,
      metalness: 0.02,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    })
  );
  poolFloorMesh.rotation.x = -Math.PI / 2;
  poolFloorMesh.position.y = floorY + 0.004;
  poolFloorMesh.receiveShadow = true;
  root.add(poolFloorMesh);

  // 6. Signature Bottom-Front Drainage Valve / Black Twist Cap Assembly
  // Placed at azimuth +40 deg (+X, +Z) facing the default isometric camera cleanly
  const drainAngle = THREE.MathUtils.degToRad(40);
  const drainGroup = new THREE.Group();
  drainGroup.name = 'PoolDrainValve';
  drainGroup.position.set(
    Math.sin(drainAngle) * outerR,
    floorY + 0.056,
    Math.cos(drainAngle) * outerR
  );
  drainGroup.rotation.y = drainAngle;

  const flangeMat = new THREE.MeshStandardMaterial({
    color: 0x5495d9,
    roughness: 0.58,
    metalness: 0.02,
  });
  const collarMat = new THREE.MeshStandardMaterial({
    color: 0x4584c8,
    roughness: 0.50,
    metalness: 0.04,
  });
  const capMat = new THREE.MeshStandardMaterial({
    color: 0x181d24,
    roughness: 0.45,
    metalness: 0.10,
  });

  // Welded circular PVC patch flange
  const flangeDisc = new THREE.Mesh(
    new THREE.CylinderGeometry(0.036, 0.038, 0.005, 24),
    flangeMat
  );
  flangeDisc.rotation.x = Math.PI / 2;
  flangeDisc.position.z = 0.001;
  drainGroup.add(flangeDisc);

  // Raised molded ring around valve mouth
  const collarRing = new THREE.Mesh(
    new THREE.TorusGeometry(0.023, 0.0055, 12, 24),
    collarMat
  );
  collarRing.position.z = 0.005;
  drainGroup.add(collarRing);

  // Dark charcoal/black threaded drain plug cap
  const drainCap = new THREE.Mesh(
    new THREE.CylinderGeometry(0.0175, 0.019, 0.014, 20),
    capMat
  );
  drainCap.rotation.x = Math.PI / 2;
  drainCap.position.z = 0.010;
  drainCap.castShadow = true;
  drainGroup.add(drainCap);

  // Diagonal twist grip bar across the black drain cap
  const gripTab = new THREE.Mesh(
    new THREE.BoxGeometry(0.026, 0.006, 0.007),
    capMat
  );
  gripTab.position.set(0, 0, 0.018);
  gripTab.rotation.z = -0.45;
  drainGroup.add(gripTab);

  root.add(drainGroup);

  // 7. Circular Animated Rippled Pool Water Surface at Z = 0.0 m
  const waterGeo = createCircularWaterGeometry(innerR - 0.002, 16, 60);
  const waterBasePositions = new Float32Array(waterGeo.attributes.position.array);

  const waterSurfaceMat = new THREE.MeshPhysicalMaterial({
    map: waterSurfaceTex,
    color: 0xffffff,
    roughness: 0.14,
    metalness: 0.05,
    clearcoat: 0.92,
    clearcoatRoughness: 0.10,
    transparent: true,
    opacity: 0.52,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  const waterMesh = new THREE.Mesh(waterGeo, waterSurfaceMat);
  waterMesh.renderOrder = 4;
  root.add(waterMesh);

  // Crisp subtle circular waterline meniscus ring where water meets the dark navy inner wall
  const meniscusPts: THREE.Vector3[] = [];
  const meniscusSegs = 72;
  for (let i = 0; i <= meniscusSegs; i++) {
    const a = (i / meniscusSegs) * Math.PI * 2;
    meniscusPts.push(
      new THREE.Vector3(Math.cos(a) * (innerR - 0.003), 0.004, Math.sin(a) * (innerR - 0.003))
    );
  }
  const meniscusLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints(meniscusPts),
    new THREE.LineBasicMaterial({ color: 0x7cb9f0, transparent: true, opacity: 0.55 })
  );
  meniscusLine.renderOrder = 6;
  root.add(meniscusLine);

  // 8. Compact Global Coordinate System Triad at Pool Center (0, 0, 0)
  const globalAxes = new THREE.Group();
  globalAxes.position.set(0, 0.006, 0);
  globalAxes.add(createArrowAxis(new THREE.Vector3(1, 0, 0), 0.22, 0xdc2626, 0.0045));
  globalAxes.add(createArrowAxis(new THREE.Vector3(0, 0, -1), 0.22, 0x16a34a, 0.0045));
  globalAxes.add(createArrowAxis(new THREE.Vector3(0, 1, 0), 0.19, 0x2563eb, 0.0045));

  const labelX = createAxisLabelSprite('+X (m)', '#DC2626');
  labelX.scale.set(0.14, 0.042, 1);
  labelX.position.set(0.28, 0.025, 0);
  const labelY = createAxisLabelSprite('+Y (m)', '#16A34A');
  labelY.scale.set(0.14, 0.042, 1);
  labelY.position.set(0, 0.025, -0.28);
  const labelZ = createAxisLabelSprite('+Z (m)', '#2563EB');
  labelZ.scale.set(0.14, 0.042, 1);
  labelZ.position.set(0, 0.24, 0);
  globalAxes.add(labelX, labelY, labelZ);
  root.add(globalAxes);

  return { root, waterMesh, waterBasePositions, waterTexture: waterSurfaceTex };
}
