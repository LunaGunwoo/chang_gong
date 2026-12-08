#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [[ -f .env ]]; then
  set -a
  # shellcheck disable=SC1091
  source .env
  set +a
fi

export BOAT_API_MODE="${BOAT_API_MODE:-esp32}"
export BOAT_API_URL="${BOAT_API_URL:-http://esp32-boat.local}"
export BOAT_API_KEY="${BOAT_API_KEY:-}"
export PANTILT_MODE="${PANTILT_MODE:-pi}"
export VISIONBOAT_WEB_PORT="${VISIONBOAT_WEB_PORT:-3013}"
export VISIONBOAT_API_PORT="${VISIONBOAT_API_PORT:-8796}"
export VISIONBOAT_CAMERA_PORT="${VISIONBOAT_CAMERA_PORT:-8795}"
export VISIONBOAT_IMU_FALLBACK_MS="${VISIONBOAT_IMU_FALLBACK_MS:-60000}"
export VISIONBOAT_KINEMATIC_HOLD_MS="${VISIONBOAT_KINEMATIC_HOLD_MS:-60000}"
export VISIONBOAT_TARGET_HOLD_MS="${VISIONBOAT_TARGET_HOLD_MS:-60000}"
export VISIONBOAT_STATIC_TARGET="${VISIONBOAT_STATIC_TARGET:-1}"
export VISIONBOAT_AUTO_GYRO_BIAS="${VISIONBOAT_AUTO_GYRO_BIAS:-1}"

CAMERA_DEVICE="${VISIONBOAT_CAMERA_DEVICE:-auto}"
VISION_MODEL="${VISIONBOAT_MODEL:-rescue-yolo}"
VISION_CONF="${VISIONBOAT_CONF:-0.35}"
CAMERA_ROTATE="${VISIONBOAT_CAMERA_ROTATE:-90}"
TRACK_TAG="${VISIONBOAT_TRACK_TAG:-0}"
VISIONBOAT_PATROL="${VISIONBOAT_PATROL:-0}"
VISIONBOAT_SCAN_ONCE="${VISIONBOAT_SCAN_ONCE:-1}"

if [[ "${BOAT_API_MODE}" == "esp32" ]]; then
  if [[ -z "${BOAT_API_KEY}" || "${BOAT_API_KEY}" == "change-me-to-match-esp32-secrets-h" ]]; then
    echo "Error: BOAT_API_KEY is missing or still a placeholder." >&2
    echo "Copy .env.example to .env and set BOAT_API_KEY matching firmware/visionboat_esp32/secrets.h." >&2
    exit 1
  fi
fi

if [[ ! -x .venv/bin/python ]]; then
  echo "Error: .venv/bin/python not found. Run ./scripts/setup.sh first." >&2
  exit 1
fi

CAM_PID=""
cleanup() {
  if [[ -n "${CAM_PID}" ]]; then
    kill "${CAM_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if ! curl -fsS --noproxy '*' "http://127.0.0.1:${VISIONBOAT_CAMERA_PORT}/camera/status" >/dev/null 2>&1; then
  EXTRA_ARGS=()
  if [[ "${VISIONBOAT_PATROL}" == "1" || "${VISIONBOAT_PATROL}" == "true" ]]; then
    EXTRA_ARGS+=(--patrol)
  elif [[ "${VISIONBOAT_SCAN_ONCE}" == "1" || "${VISIONBOAT_SCAN_ONCE}" == "true" ]]; then
    EXTRA_ARGS+=(--scan-once)
  fi
  if [[ -n "${VISIONBOAT_FIXED_TAG_MM:-}" ]]; then
    EXTRA_ARGS+=(--fixed-tag-mm "${VISIONBOAT_FIXED_TAG_MM}")
  fi
  if [[ -n "${VISIONBOAT_BOAT_TAG_MM:-}" ]]; then
    EXTRA_ARGS+=(--boat-tag-mm "${VISIONBOAT_BOAT_TAG_MM}")
  fi
  .venv/bin/python -u vision/camera_stream.py \
    --camera "${CAMERA_DEVICE}" \
    --port "${VISIONBOAT_CAMERA_PORT}" \
    --model "${VISION_MODEL}" \
    --conf "${VISION_CONF}" \
    --rotate "${CAMERA_ROTATE}" \
    --recal-interval 0.25 \
    --track-tag "${TRACK_TAG}" \
    "${EXTRA_ARGS[@]}" \
    --api-url "http://127.0.0.1:${VISIONBOAT_API_PORT}/api/vision" &
  CAM_PID=$!
fi

npm run dev
