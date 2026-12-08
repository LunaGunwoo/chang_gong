#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

CHECK_ONLY=0
if [[ "${1:-}" == "--check" ]]; then
  CHECK_ONLY=1
elif [[ $# -gt 0 ]]; then
  echo "Usage: $0 [--check]" >&2
  exit 2
fi

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

warn() {
  echo "WARN: $*" >&2
}

info() {
  echo "==> $*"
}

check_node() {
  command -v node >/dev/null 2>&1 || fail "Node.js is required (>= 22)."
  command -v npm >/dev/null 2>&1 || fail "npm is required."
  local node_ver major
  node_ver="$(node -v)"
  major="${node_ver#v}"
  major="${major%%.*}"
  if [[ ! "$major" =~ ^[0-9]+$ ]] || (( major < 22 )); then
    fail "Node.js >= 22 is required (found ${node_ver})."
  fi
  info "Node.js ${node_ver} OK"
}

find_supported_python() {
  local candidate ver major minor
  for candidate in python3.11 python3.12 python3.10 python3; do
    if command -v "$candidate" >/dev/null 2>&1; then
      ver="$("$candidate" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
      major="${ver%%.*}"
      minor="${ver#*.}"
      if [[ "$major" == "3" ]] && (( minor >= 10 && minor <= 12 )); then
        echo "$candidate"
        return 0
      fi
    fi
  done
  return 1
}

verify_runtime() {
  [[ -d "$ROOT_DIR/node_modules" ]] || fail "node_modules/ missing. Run ./scripts/setup.sh without --check."
  [[ -x "$ROOT_DIR/.venv/bin/python" ]] || fail ".venv/bin/python missing. Run ./scripts/setup.sh without --check."

  "$ROOT_DIR/.venv/bin/python" -c "
import cv2, ncnn, numpy
print(f'Python vision deps OK: numpy={numpy.__version__}, cv2={cv2.__version__}, ncnn={getattr(ncnn, \"__version__\", \"installed\")}')
" || fail "Failed to import cv2, numpy, or ncnn inside .venv/bin/python."

  local model_dir="$ROOT_DIR/vision/models/rescue_ncnn_model"
  for f in config.json model.ncnn.param model.ncnn.bin; do
    [[ -f "$model_dir/$f" ]] || fail "Missing NCNN model file: $model_dir/$f"
  done
  info "NCNN rescue model OK: $model_dir"

  if [[ ! -f "$ROOT_DIR/.env" ]]; then
    warn ".env is missing (copy .env.example to .env before ./run_esp32.sh)."
  elif grep -qE 'change-me-to-match|<pi-tailscale-or-lan-ip>' "$ROOT_DIR/.env"; then
    warn ".env still contains template placeholders; fill in BOAT_API_KEY and PANTILT_HOST."
  else
    info ".env present"
  fi

  if [[ ! -f "$ROOT_DIR/firmware/visionboat_esp32/secrets.h" ]]; then
    warn "firmware/visionboat_esp32/secrets.h is missing (needed only when flashing ESP32)."
  elif grep -qE 'YOUR_WIFI_SSID|YOUR_WIFI_PASSWORD|change-me-to-match-env' "$ROOT_DIR/firmware/visionboat_esp32/secrets.h"; then
    warn "firmware/visionboat_esp32/secrets.h still contains template placeholders."
  else
    info "firmware/visionboat_esp32/secrets.h present"
  fi
}

check_node

if (( CHECK_ONLY == 1 )); then
  verify_runtime
  info "Environment check passed."
  exit 0
fi

info "Installing Node dependencies (npm ci)..."
npm ci

if [[ ! -x "$ROOT_DIR/.venv/bin/python" ]]; then
  if command -v uv >/dev/null 2>&1; then
    info "Creating .venv with Python 3.11 via uv..."
    uv venv --python 3.11 "$ROOT_DIR/.venv"
  elif py_bin="$(find_supported_python)"; then
    info "Creating .venv using ${py_bin}..."
    "$py_bin" -m venv "$ROOT_DIR/.venv"
  else
    fail "Could not find Python 3.10-3.12 (required for ncnn wheels) or uv. Install uv or python3.11 first."
  fi
else
  info "Reusing existing .venv"
fi

info "Installing Python vision requirements..."
if command -v uv >/dev/null 2>&1; then
  uv pip install --python "$ROOT_DIR/.venv/bin/python" -r "$ROOT_DIR/vision/requirements.txt"
else
  "$ROOT_DIR/.venv/bin/python" -m pip install --upgrade pip
  "$ROOT_DIR/.venv/bin/python" -m pip install -r "$ROOT_DIR/vision/requirements.txt"
fi

if [[ ! -f "$ROOT_DIR/.env" ]]; then
  cp "$ROOT_DIR/.env.example" "$ROOT_DIR/.env"
  info "Created .env from .env.example (edit credentials before ./run_esp32.sh)."
fi

if [[ ! -f "$ROOT_DIR/firmware/visionboat_esp32/secrets.h" && -f "$ROOT_DIR/firmware/visionboat_esp32/secrets.h.example" ]]; then
  cp "$ROOT_DIR/firmware/visionboat_esp32/secrets.h.example" "$ROOT_DIR/firmware/visionboat_esp32/secrets.h"
  info "Created firmware/visionboat_esp32/secrets.h from template (edit before flashing ESP32)."
fi

verify_runtime
info "Setup complete! Mock mode: 'npm run dev' | Real hardware: edit .env then './run_esp32.sh'"
