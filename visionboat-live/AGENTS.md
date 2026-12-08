# AI Agent Guidelines (`visionboat-live/`)

이 디렉터리에서 작업하는 모든 AI 코딩 에이전트는 작업 시작 전에 [HANDOFF.md](HANDOFF.md)와 [README.md](README.md)를 먼저 읽고 아래 불변 규칙과 표준 명령을 따릅니다. 상위 하드웨어 레포 규칙은 [../AGENTS.md](../AGENTS.md)를 따릅니다.

## 1. Read First
1. [HANDOFF.md](HANDOFF.md) — 최신 실물 아키텍처, 완료 범위, 남은 하드웨어 이슈, 디버깅 함정 목록
2. [README.md](README.md) — 팀원 온보딩 설치·실행 절차
3. [docs/SITE_SETUP.md](docs/SITE_SETUP.md), [docs/gateway.openapi.yaml](docs/gateway.openapi.yaml), [docs/boat-api.openapi.yaml](docs/boat-api.openapi.yaml)

## 2. Hard Invariants (Never Violate)
- **Do NOT modify `src/simulation/*`**.
- **Pure NumPy + OpenCV in Python**: Do not introduce `scipy` dependencies in `vision/` or `server/` (`scipy` is not installed in `.venv` or system Python).
- **Secrets & large binaries stay untracked**: Never commit `.env`, `firmware/visionboat_esp32/secrets.h`, `logs/`, `weights/`, `firmware/**/build/`, `vision/models/*.pt`, or `vision/*.local.json`. Templates live in `.env.example` and `firmware/visionboat_esp32/secrets.h.example`.
- **Loopback proxy bypass**: Always pass `--noproxy '*'` to `curl` for `127.0.0.1` (and `urllib.request.ProxyHandler({})` in Python).
- **Camera capture resolution**: Keep `640×480` with `--rotate 90` (`rescue-yolo`, `conf=0.35`); do not change to Full HD unless explicitly requested. Keep `_safe_read_frame()` in `vision/camera_stream.py`.
- **Python environment split**: `.venv` (Python 3.10–3.12, `ncnn` installed) runs live inference (`vision/camera_stream.py`). Keep optional `import ncnn` guard in `vision/detect_yolo.py` so system `python3` tests (`npm run test:vision`) still pass cleanly.
- **Pan lower limit (`pan_min_deg = 65.0`, range `[65.0, 135.0]`)**: Keep synchronized across:
  - `server/pantilt-limits.json`
  - `server/pantilt_driver.py`
  - `server/bridge.py`
  - `vision/camera_stream.py`
  - `src/components/BoatApiPanel.tsx`
  - Remote Raspberry Pi (`./scripts/deploy_pi.sh`)
- **Pi Pan-Tilt lifecycle safety**:
  - NEVER run `ssh ... 'pkill -f "boat_pantilt_pi.py"'` (self-matches SSH shell and exits `255`).
  - Release cleanly via `POST /api/pantilt/release` `{}`. If `camera_stream.py` was running, it marks `track_enabled=False` on HTTP 409; re-enable via `POST http://127.0.0.1:8795/camera/config` `{"track_enabled": true, "track_tag": 0}`.

## 3. Standard Setup & Verification Commands
```bash
# 1. 환경 점검 (읽기 전용)
./scripts/setup.sh --check

# 2. 코드 전체 검증 (수정 후 항상 실행)
npm run typecheck
npm test
npm run test:server
npm run test:vision
.venv/bin/python -m unittest discover -s vision -p "test_*.py" -v
npm run build
```

## 4. Reporting & Safety Rules
- Do not drive real boat motors or Pi servos autonomously without checking `/api/boat/status` & `/api/pantilt/status` and confirming operator readiness.
- Never claim tests or builds pass unless you ran them after your final edit and directly observed all cases pass. Distinguish mock results (`BOAT_API_MODE=mock`) from real hardware behavior.
