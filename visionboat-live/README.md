# VisionBoat Live (`visionboat-live`)

지름 `1.20m`·높이 `0.30m` 원형 수조에서 **ESP32 RC 보트 제어**, **AprilTag 25h9 거리 기반 Pose-Graph SLAM 측위**, **YOLO26n NCNN 핑크 요구조자 검출**, **라즈베리파이 Pan-Tilt HAT 자동 추적**, **서버 20Hz 비충돌 소프트스톱 자율주행**, **3D·2D 수조 시각화 및 CSV/데이터셋 로깅**을 통합 실행하는 관제 소프트웨어입니다.

- **AI 에이전트·엔지니어 인수인계서**: [HANDOFF.md](HANDOFF.md)
- **에이전트 작업 규칙**: [AGENTS.md](AGENTS.md)
- **새 에이전트 시작 프롬프트**: [HANDOFF_CONTEXT.md](HANDOFF_CONTEXT.md)
- **현장 수조·태그 실측표**: [docs/SITE_SETUP.md](docs/SITE_SETUP.md)
- **API 계약 명세**: [docs/gateway.openapi.yaml](docs/gateway.openapi.yaml) · [docs/boat-api.openapi.yaml](docs/boat-api.openapi.yaml)

---

## 시스템 구조

```text
노트북 USB 카메라 (640x480, --rotate 90)
  └─▶ vision/camera_stream.py (:8795) ── YOLO26n NCNN + AprilTag 25h9 + pose_graph.py (--scan-once)
        │  └─▶ POST /api/vision & /api/pantilt/*
        ▼
노트북 브리지 server/bridge.py + autopilot.py + fusion.py (:8796, HTTP/1.1 + TCP_NODELAY)
  ├─▶ 현장 Wi-Fi HTTP v0.3.0 (Bearer) ──▶ ESP32 (esp32-boat.local, DRV8833 + MG996R + MPU-9250)
  └─▶ SSH JSON-Line ──────────────────────▶ Raspberry Pi (~/boat_pantilt_pi.py + PCA9685, Pan [65°, 135°])
        ▲
노트북 대시보드 Vite + React (:3013) ── /api/* · /camera/* 프록시 · 20Hz 자율주행 제어/시각화
```

---

## 1. 빠른 시작 (새 팀원 5분 세팅 · 모의 모드)

Node.js `22+`와 Python `3.10~3.12` (또는 `uv` + Python 3.11; `ncnn` 휠이 Python 3.14를 아직 지원하지 않음)가 준비된 상태에서 아래 한 줄로 설치합니다.

```bash
cd visionboat-live
./scripts/setup.sh
```

`setup.sh`가 수행하는 작업:
1. `npm ci` 실행
2. `.venv` (Python 3.11 우선) 생성 및 `vision/requirements.txt` (`numpy`, `opencv-contrib-python`, `ncnn`) 설치
3. `.env.example` → `.env`, `firmware/visionboat_esp32/secrets.h.example` → `firmware/visionboat_esp32/secrets.h` 템플릿 복사
4. `vision/models/rescue_ncnn_model` 존재 및 `cv2`/`ncnn` import 검증

하드웨어 없이 웹 + 모의 보트 + 모의 팬틸트만 띄워 보려면:

```bash
npm run dev
```

브라우저에서 `http://127.0.0.1:3000`을 엽니다.

---

## 2. 실물 하드웨어 전체 세팅 (ESP32 + Raspberry Pi + USB 카메라)

### A. ESP32 펌웨어 준비 (`firmware/visionboat_esp32/`)

배선도와 부품 사양은 상위 레포의 [전체 보트 배선도](../아틀란티스_보트_점퍼선배선도.svg)와 [구매명세서](../아틀란티스_구매명세서.md)를 참고합니다.

1. `firmware/visionboat_esp32/secrets.h`를 열어 Wi-Fi SSID/비밀번호와 `BOAT_API_KEY`를 입력합니다.
   ```cpp
   constexpr char WIFI_SSID[] = "현장_WIFI_SSID";
   constexpr char WIFI_PASSWORD[] = "현장_WIFI_비밀번호";
   constexpr char BOAT_API_KEY[] = "실제_API_키";
   ```
2. Arduino CLI 또는 Arduino IDE로 `firmware/visionboat_esp32/visionboat_esp32.ino`를 컴파일·업로드합니다 (`esp32:esp32:esp32`, 115200bps).
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/visionboat_esp32
   arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/visionboat_esp32
   ```
3. 부팅 시 ESP32는 mDNS 호스트명 `esp32-boat.local`로 HTTP v0.3.0 API와 9축 IMU를 제공합니다 (`BOAT_API_URL=http://esp32-boat.local` 사용 시 핫스팟 서브넷이 바뀌어도 자동 탐색).

### B. Raspberry Pi Pan-Tilt HAT 배포

Pi와 노트북이 같은 네트워크 또는 Tailscale에 연결되어 있고 SSH 공개키 로그인이 가능할 때, `.env`에 `PANTILT_HOST=robot_project@<pi-ip>`를 넣은 뒤 배포 스크립트를 실행합니다.

```bash
./scripts/deploy_pi.sh
```

이 스크립트는 [server/pantilt_driver.py](server/pantilt_driver.py) → `~/boat_pantilt_pi.py`, [server/pantilt-limits.json](server/pantilt-limits.json) (`pan_min_deg: 65, pan_max_deg: 135, tilt_min_deg: 0, tilt_max_deg: 180`) → `~/boat-pantilt-live.json`으로 복사하고 원격 `i2ctransfer`를 확인합니다.

### C. 노트북 통합 실행 (`./run_esp32.sh`)

1. `.env`의 `BOAT_API_KEY`(펌웨어 `secrets.h`와 일치) 및 `PANTILT_HOST`를 확인합니다 (`Pan-Tilt` 없이 테스트하려면 `PANTILT_MODE=mock`).
2. 노트북 무선랜 절전 모드로 인한 핑 지연을 줄이려면(선택):
   ```bash
   sudo iw dev wlp0s20f3 set power_save off
   ```
3. 통합 실행:
   ```bash
   ./run_esp32.sh
   ```
4. 브라우저에서 `http://127.0.0.1:3013` 접속:
   - **키보드 조종**: `W/A/S/D` 또는 방향키, 스페이스바 긴급 정지
   - **서버 20Hz 비충돌 자율주행**: `PID 대상 찾아가기 (P)` 버튼 또는 `P` / `Enter` (`stop_dist_m=0.24m`, `drag_tau_s=0.55s`, 관성 활주 감속 + 조건부 역추진 제동 + `350ms` 도착 안정화 + **`실측 항력 동정 (τ)`** 버튼)
   - **2D·3D 수조 화면**: `LivePoolMap` 학습 앵커 `#1~#4` · `0.24m` 안전 반경 링 · 예측 활주 벡터 · `MAP FROZEN` 배지 · `pos_sigma_m`, `TankScene3D` `핑크 요구조자` 3D 마커, 실시간 수조 내벽 `0.58m` 자동 클램프
   - **카메라·Pan-Tilt 패널**: `rescue-yolo` (`512x288`, `conf=0.35`, `--rotate 90`), 기본 `--scan-once` 1회 스캔 동결 (`VISIONBOAT_SCAN_ONCE=1`, `VISIONBOAT_STATIC_TARGET=1`, `VISIONBOAT_AUTO_GYRO_BIAS=1`), `ID 0` 자동 추적 (`pan 65°~135°`), 태그 간 실측거리 및 재배치 감지 배지 표시

> [!IMPORTANT]
> `127.0.0.1` 로컬 API를 `curl`로 조회할 때는 시스템 프록시 우회를 위해 반드시 `--noproxy '*'`를 붙이세요.
> ```bash
> curl --noproxy '*' -s http://127.0.0.1:8796/api/boat/status
> curl --noproxy '*' -s http://127.0.0.1:8796/api/pantilt/status
> curl --noproxy '*' -s http://127.0.0.1:8796/api/autopilot/status
> curl --noproxy '*' -s http://127.0.0.1:8795/camera/status
> ```

---

## 3. AprilTag 25h9 및 수조 보정

- 인쇄용 A4 PDF: [vision/tags_25h9/apriltag_25h9_a4_print.pdf](vision/tags_25h9/apriltag_25h9_a4_print.pdf) (100% 실제 크기 인쇄)
  - `0`: 보트 상단 (`60mm` 또는 `50mm` 중 1개)
  - `1`: 동(`+X`), `2`: 서(`-X`), `3`: 남(`-Y`), `4`: 북(`+Y`) (`80mm`)
  - `20`: 선택형 목표 태그 (`60mm`)
- **대략 방향 기반 자동 거리 정합 (매 설치 시 자동 적응)**:
  - AprilTag `1~4`를 대략적인 동/서/남/북 방향에 놓기만 하면 설치할 때마다 정확한 반경·거리·회전이 달라도 2개 이상 동시 검출 시 **IPPE 3D 실측 거리로 좌표를 자동 복원**합니다 (`multitag_distance` · `Pose-Graph SLAM`).
  - 이전 `vision/frozen_map.local.json`과 실측 거리가 `>5.5cm` 이상 3프레임 연속 다르면 이전 맵을 자동 해제하고 새 배치 기준으로 재정합하며, 이후 새로 같이 보이는 태그는 기존 앵커를 흔들지 않고 증분 등록합니다.
- **카메라 내부 파라미터 전용 1회 보정 (권장)**:
  `camera_stream.py`는 `vision/intrinsics.local.json`과 `vision/frozen_map.local.json`을 시작 시 자동 로드하므로, 별도 실측 레이아웃 JSON 없이 체커보드 사진으로 내부 파라미터만 1회 저장해 두면 거리 측정 정확도가 높아집니다.
  ```bash
  .venv/bin/python vision/boat_calibrate.py --intrinsics-only --overwrite \
    --cols 9 --rows 6 --square-m 0.025 \
    --output vision/intrinsics.local.json photos/*.png
  ```

---

## 4. 검증 및 데이터 분석 명령

```bash
# 전체 코드 검증
./scripts/setup.sh --check
npm run typecheck
npm test
npm run test:server
npm run test:vision
.venv/bin/python -m unittest discover -s vision -p "test_*.py" -v
npm run build

# 주행 로그 오프라인 분석
.venv/bin/python analysis/process_runs.py \
  --states logs/<telemetry>.csv --transitions logs/<transitions>.csv \
  --output-dir logs/analysis-out --mode esp32 --fit
```
