# 다음 AI 에이전트 시작용 컨텍스트

새 AI 코딩 에이전트 세션을 시작할 때 아래 블록을 그대로 복사해 첫 메시지로 전달하세요.

```text
VisionBoat Live 인수인계 작업 이어가기.
먼저 레포 내 visionboat-live/AGENTS.md, visionboat-live/HANDOFF.md, visionboat-live/README.md, visionboat-live/docs/SITE_SETUP.md를 순서대로 읽어줘.

현재 시스템 개요 (2026-12-08 기준 실물 통합 + Pose-Graph SLAM + 20Hz 자율주행 완료):
- 프로젝트 경로: chang_gong/visionboat-live/
- 세팅 및 실행: ./scripts/setup.sh (Node>=22 + .venv Python 3.11 ncnn), 모의 실행은 npm run dev, 실물 통합 실행은 .env 설정 후 ./run_esp32.sh
- 웹 대시보드 (:3013): React + Three.js 3D 수조 + 핫핑크('핑크 요구조자') 3D 마커, LivePoolMap 2D 안전 오버레이(학습 앵커 #1~#4, 0.24m 정지반경, 예측 활주 벡터, MAP FROZEN 배지, pos_sigma_m), CameraYoloPanel 실측거리/재배치 배지, 실측 항력 동정 버튼(τ), 단축키 P/Enter, 공유 폴러(liveFeedStore.ts)
- Python 브리지 (:8796, server/bridge.py + autopilot.py + fusion.py): HTTP/1.1 + TCP_NODELAY, Vite keepAlive 프록시, Esp32Boat(v0.3.0 Bearer), Pi Pan-Tilt(PANTILT_MODE=pi, pan [65.0, 135.0], tilt [0.0, 180.0]), 20Hz 비충돌 자율주행 MarineAutopilot(stop_dist_m=0.24, drag_tau_s=0.55, arrive_hold_ms=350, GET /api/autopilot/identify_drag), 지수 항력 감쇠 + 실시간 수조 내벽 0.58m 클램프(>0.90m 기각)
- 비전 서버 (:8795, vision/camera_stream.py + pose_graph.py + boat_vision.py): .venv/bin/python 실행, 640x480 + --rotate 90, rescue-yolo(512x288, conf=0.35), --scan-once 1회 스캔 동결, 동시 검출 IPPE 실측 거리 기반 Pose-Graph SLAM + 3-DOF 고정 마운트 BA + 고립 태그(Stage 7.5) + 증분 태그 확장, frozen_map.local.json/intrinsics.local.json 자동 로드·저장, >5.5cm 거리 불일치 3프레임 시 재배치 자동 무효화·재정합
- ESP32 펌웨어: firmware/visionboat_esp32/visionboat_esp32.ino (DRV8833 + MG996R + MPU-9250 + mDNS esp32-boat.local, secrets.h는 gitignore)

절대 불변 규칙:
1. src/simulation/* 절대 수정 금지.
2. Pure NumPy + OpenCV 유지 (scipy 미설치 — import 금지).
3. 127.0.0.1 curl 호출 시 반드시 --noproxy '*' 사용 (Python은 ProxyHandler({})).
4. 카메라 해상도는 640x480 + --rotate 90 유지 (Full HD로 변경 금지), _safe_read_frame() 유지.
5. SSH로 원격 pkill -f "boat_pantilt_pi.py" 실행 금지 -> POST /api/pantilt/release 사용. 외부 release 후에는 POST :8795/camera/config {"track_enabled": true, "track_tag": 0} 재활성화.
6. pan_min_deg=65 제한 수정 시 로컬(pantilt-limits.json, pantilt_driver.py, bridge.py, camera_stream.py, BoatApiPanel.tsx)과 Pi(./scripts/deploy_pi.sh) 모두 동기화.
7. .env, secrets.h, vision/*.local.json, logs/, weights/, *.pt 커밋 금지.

남은 현장 과제:
- 배터리 전압 강하로 출력 인가 시 ESP32 Brownout Reset(stop_reason: "boot") 가능성 -> 전원 보강 또는 WATCHDOG_MS/출력 조정.
- 노트북 Wi-Fi power_save off, 1회 체커보드 --intrinsics-only 캘리브레이션, 실수조 '실측 항력 동정 (τ)' 실행 권장.

첫 점검 명령:
cd visionboat-live && ./scripts/setup.sh --check && npm run typecheck && npm test && npm run test:server && npm run test:vision && .venv/bin/python -m unittest discover -s vision -p "test_*.py" -v
```
