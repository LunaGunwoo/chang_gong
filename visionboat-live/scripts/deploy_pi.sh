#!/usr/bin/env bash
set -euo pipefail

# NOTE: Never run `ssh ... 'pkill -f "boat_pantilt_pi.py"'` over SSH (it matches its own SSH shell and exits 255).
# If the local bridge currently holds an active Pi session, release it first via:
#   curl --noproxy '*' -s -X POST http://127.0.0.1:8796/api/pantilt/release -H 'Content-Type: application/json' -d '{}'

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

if [[ -f .env ]]; then
  set -a
  # shellcheck disable=SC1091
  source .env
  set +a
fi

HOST="${1:-${PANTILT_HOST:-}}"
if [[ -z "$HOST" || "$HOST" == *"<"* || "$HOST" == *">"* ]]; then
  echo "Usage: $0 <user@pi-host>" >&2
  echo "Or set PANTILT_HOST in .env (e.g. PANTILT_HOST=robot_project@100.x.y.z)." >&2
  exit 1
fi

LIMITS_FILE="$ROOT_DIR/server/pantilt-limits.json"
DRIVER_FILE="$ROOT_DIR/server/pantilt_driver.py"
[[ -f "$LIMITS_FILE" ]] || { echo "Missing $LIMITS_FILE" >&2; exit 1; }
[[ -f "$DRIVER_FILE" ]] || { echo "Missing $DRIVER_FILE" >&2; exit 1; }

echo "==> Deploying Pan-Tilt limits and driver to ${HOST}..."
scp -o BatchMode=yes -o ConnectTimeout=5 "$LIMITS_FILE" "${HOST}:~/boat-pantilt-live.json"
scp -o BatchMode=yes -o ConnectTimeout=5 "$DRIVER_FILE" "${HOST}:~/boat_pantilt_pi.py"

echo "==> Verifying remote files and I2C tools on ${HOST}..."
ssh -o BatchMode=yes -o ConnectTimeout=5 "$HOST" bash -s <<'EOF'
set -euo pipefail
chmod +x ~/boat_pantilt_pi.py
if ! command -v i2ctransfer >/dev/null 2>&1; then
  echo "WARN: i2ctransfer not found on Pi (install i2c-tools)." >&2
else
  echo "i2ctransfer: $(command -v i2ctransfer)"
fi
echo -n "Remote limits JSON: "
cat ~/boat-pantilt-live.json
EOF
