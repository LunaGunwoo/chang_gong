export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface TankDimensions {
  diameter: number;   // meters (1.20 m = 120 cm)
  radius: number;     // meters (0.60 m)
  totalHeight: number; // meters (0.30 m = 30 cm)
  lengthX: number;    // meters along global X (-radius .. +radius)
  widthY: number;     // meters along global Y (-radius .. +radius)
  depthZ: number;     // meters below water surface (0 .. -depthZ)
  freeboardZ: number; // tank wall height above water surface (meters)
}

export type TrajectoryPreset = 'rescue' | 'figure8' | 'circle' | 'manual';

export type MissionPhase = 'APPROACH_TARGET' | 'DELIVER_TO_GOAL' | 'MISSION_COMPLETE';

export type MapPlacementMode = 'target' | 'goal';

export type CameraViewPreset = 'iso' | 'top' | 'side' | 'camPov';

export type WorkspaceTab = 'drive' | 'console' | 'focus3d' | 'analysis' | 'api';

export interface BoatActuators {
  throttle: number;  // -0.35 .. +1.00 (single stern motor thrust)
  rudderDeg: number; // -35 .. +35 deg (single stern steering servo)
}

export interface BoatPose {
  x: number; // meters (global X)
  y: number; // meters (global Y)
  z: number; // meters (global Z, 0 = water surface)
  rollDeg: number;  // degrees (+ = starboard down)
  pitchDeg: number; // degrees (+ = bow up)
  yawDeg: number;   // degrees (0 = +X, +90 = +Y)
  surgeSpeed: number; // m/s (signed forward velocity)
  yawRateDeg: number; // deg/s (zero when stationary!)
  throttle: number;   // -0.35 .. +1.0
  rudderDeg: number;  // -35 .. +35 deg
}

export interface MissionEntities {
  rescueTarget: { x: number; y: number };
  goalPoint: { x: number; y: number };
  targetCaptured: boolean;
  phase: MissionPhase;
}

export interface CameraRigState {
  mountX: number;
  mountY: number;
  mountZ: number;
  neutralPanDeg: number; // global pan angle pointing toward tank center (maps to Arduino 90 deg)
  panDeg: number;  // global pan angle (-180 .. +180)
  tiltDeg: number; // -75 .. -10 deg global tilt (mapped to Arduino servo)
  hfovDeg: number; // horizontal FOV in degrees (aspect 16:9)
  autoTrack: boolean;
}

export interface CornerAprilTag {
  id: number;          // 0, 1, 2, 3 (AprilTag 36h11)
  label: string;       // 'Tag #0' .. 'Tag #3'
  cornerName: string;  // '남서', '남동', '북동', '북서'
  x: number;           // known global X (m)
  y: number;           // known global Y (m)
  z: number;           // known global Z (m, on tank rim)
}

export type CalibrationMode = 'TRACKING' | 'CALIBRATING';

export interface CalibrationState {
  mode: CalibrationMode;
  autoRecalibrate: boolean;
  activeTagIndex: number; // -1 when tracking, 0..3 when scanning corner AprilTags
  tagHoldElapsedSec: number;
  calibratedTagIds: number[];
  driftPanDeg: number;
  driftTiltDeg: number;
  driftMm: number;
  lastCalibratedAtSec: number;
  calibrationCount: number;
}

export interface Imu9AxisData {
  accel: Vec3; // m/s^2 in body frame (specific force)
  gyro: Vec3;  // deg/s in body frame
  mag: Vec3;   // microTesla (uT) in body frame
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
  tempC: number;
}

export interface ProjectedPoint2D {
  u: number; // 0..1 normalized image X
  v: number; // 0..1 normalized image Y
  depth: number; // meters along optical axis
  inFront: boolean;
}

export interface ProjectedAprilTag {
  id: number;
  label: string;
  cornerName: string;
  centerUV: ProjectedPoint2D;
  cornersUV: ProjectedPoint2D[];
  inView: boolean;
  scanning: boolean;
  calibrated: boolean;
}

export type ArucoVisibilityStatus = 'LOCKED' | 'PARTIAL' | 'OUT_OF_VIEW';

export interface ArucoDetectionResult {
  detected: boolean;
  visibilityStatus: ArucoVisibilityStatus;
  markerId: number;
  centerUV: ProjectedPoint2D;
  pixelX: number; // 0..1280
  pixelY: number; // 0..720
  cornersUV: ProjectedPoint2D[]; // 4 marker corners
  axesUV: {
    origin: ProjectedPoint2D;
    xEnd: ProjectedPoint2D;
    yEnd: ProjectedPoint2D;
    zEnd: ProjectedPoint2D;
  };
  boatOutlineUV: ProjectedPoint2D[];
  rescueTargetUV: ProjectedPoint2D;
  goalPointUV: ProjectedPoint2D;
  aprilTagsUV: ProjectedAprilTag[];
  distanceM: number;
  reprojectionErrorPx: number;
  estimatedGlobalPos: Vec3;
  positionErrorMm: number;
}

export interface ImuHistoryPoint {
  timeSec: number;
  ax: number;
  ay: number;
  az: number;
  gx: number;
  gy: number;
  gz: number;
  mx: number;
  my: number;
  mz: number;
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
  posErrMm: number;
  reprojErrPx: number;
  driftMm: number;
  isCalibrating: boolean;
  arucoDetected: boolean;
}

export interface TrailPoint {
  x: number;
  y: number;
  z: number;
}

export interface DisplayLayers {
  showFrustum: boolean;
  showTrail: boolean;
  showLocalAxes: boolean;
  showOpticalRay: boolean;
}
