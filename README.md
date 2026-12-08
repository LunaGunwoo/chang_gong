# ESP32 보트 하드웨어 테스트

ESP32 Dev Module(`esp32:esp32:esp32`), Arduino 코어 3.3.12, 115200bps를 기준으로 합니다.
각 디렉터리는 따로 컴파일·업로드하는 스케치입니다. 한 스케치를 업로드하면 현재 펌웨어가 교체됩니다.

3D 프린터용 선체, 조향·추진 부품, 부력 계산표는 [보트 출력 파일과 조립 안내](boat_hull/README.md)에 있습니다.

5 mm 폼보드로 만드는 시험선은 [A4 실물 재단 도안](build/atlantis-foam/재단도안_A4_실물크기.pdf), [그림 조립 안내](build/atlantis-foam/그림_조립안내.pdf), [폼보드 키트 ZIP](build/Atlantis-foam-kit.zip)을 사용합니다.

| 디렉터리 | 용도 | 안내 |
| --- | --- | --- |
| `visionboat-live/` | 3D 수조·PID 유도·YOLO26n NCNN·AprilTag·ESP32/Pi 중계 통합 관제 SW | [설치·실행 안내](visionboat-live/README.md), [인수인계서](visionboat-live/HANDOFF.md) |
| `boat_web/` | 브라우저 방향키로 추진·조향 동시 시험 | [접속·조작·업로드](boat_web/README.md) |
| `imu_test/` | MPU-9250 9축 단독 무선 검사 | [배선·실행·검사](imu_test/README.md) |
| `boat_ping/` | ping 한 번으로 서보·DC 모터 정·역회전 가감속 시험 | [사용법·설정](boat_ping/README.md) |
| `motor_serial/` | DRV8833 A채널 USB 제어·출력 보정 | [사용법](motor_serial/README.md), [배선 하네스](motor_serial/HARNESS.md) |
| `motor_ping/` | ping으로 DC 모터 시험 | [사용법](motor_ping/README.md) |
| `servo_ping/` | GPIO27 MG996R 서보 시험 | [사용법](servo_ping/README.md) |
| `wifi_setup/` | Wi-Fi 접속·현재 IP 확인 | [사용법](wifi_setup/README.md) |

## 모터 설정과 실행

[motor_serial/motor_config.json](motor_serial/motor_config.json)에 최소 회전 출력과 기본 시간·주파수·포트를 설정합니다.
최소값 기본은 사용자 시험에서 관찰한 **70%**입니다. 0은 정지하고, 1~69는 실행하지 않습니다.
파일 수정은 다음 실행부터 반영되며 ESP32 재업로드는 필요 없습니다.

프로젝트 루트 PowerShell에서:

```powershell
.\motor_serial\run.ps1 80 2 -DryRun  # 전송할 명령만 확인, 모터 구동 없음
.\motor_serial\run.ps1 80 2          # 80%로 2초 구동 후 자동 정지
.\motor_serial\run.ps1 0             # 정지
```

숫자 없이 실행하면 설정된 최소 출력과 기본 시간으로 구동합니다.
위 JSON의 최소값 검사는 PC 실행 도구에 적용됩니다. 통합 무선 시험은
[boat_ping/config.h](boat_ping/config.h)의 최소값을 펌웨어에서 검사하며, 기존 개별 시험은 각 사용법을 따릅니다.
배선과 실제 모터 전원은 [하네스 연결표](motor_serial/HARNESS.md)를 따릅니다.

## 빌드와 검증

Arduino CLI를 `.tools/arduino-cli.exe`에 준비하고 ESP32 코어를 설치한 환경에서:

```powershell
.\.tools\arduino-cli.exe compile --fqbn esp32:esp32:esp32 --build-path build/motor_serial motor_serial
.\motor_serial\test_settings.ps1     # 보드 없이 설정·최소값 정책 검사
.\motor_serial\check_wiring.ps1      # 도면·코드 연결 대조
.\boat_ping\test.ps1                # 통합 설정·SVG 핀 대조, 모터 구동 없음
.\imu_test\test_imu.ps1             # IMU 배선·데이터 변환 검사, 네트워크·모터 사용 없음
```

업로드·실기 입력 검사·실제 구동 명령은 모듈별 사용법에 구분해 두었습니다.
빌드 결과, 시리얼 로그, SVG 미리보기는 Git에서 제외된 `build/`에 둡니다.

## 배선 자료

- [전체 보트 배선도](아틀란티스_보트_점퍼선배선도.svg)
- [서보·IMU를 제외한 모터 전용 배선도](아틀란티스_모터전용_배선도.svg)
- [ESP32 없이 드라이버를 비교하는 단독 진단도](DRV8833_단독_고장진단.svg)

SVG의 단자 위치는 실물 인쇄 글씨와 대조합니다. 시리얼 로그나 도면 검사만으로 회전을 확인했다고 판단하지 않습니다.
기여 방법과 검증 기준은 [AGENTS.md](AGENTS.md)에 정리했습니다.

## 통합 관제·비전·PID 소프트웨어 (`visionboat-live/`)

새 팀원이 실물 보트·카메라·팬틸트 통합 소프트웨어를 바로 세팅하려면 아래를 실행합니다. 자세한 내용과 AI 에이전트 인수인계 문서는 [visionboat-live/README.md](visionboat-live/README.md), [visionboat-live/HANDOFF.md](visionboat-live/HANDOFF.md), [visionboat-live/HANDOFF_CONTEXT.md](visionboat-live/HANDOFF_CONTEXT.md)를 참고하세요.

```bash
cd visionboat-live
./scripts/setup.sh
npm run dev   # 모의 모드 실행 (실물 통합은 .env 설정 후 ./run_esp32.sh)
```
