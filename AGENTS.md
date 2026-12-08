# Repository Guidelines

## Project Structure & Module Organization

Independent Arduino sketches target an ESP32 Dev Module:

- `wifi_setup/`: Wi-Fi connection and IP reporting.
- `visionboat-live/`: integrated web 3D/PID dashboard, Python ESP32/Pi bridge, YOLO26n NCNN + AprilTag vision pipeline, ESP32 v0.3.0 firmware, and agent handoff docs (read `visionboat-live/AGENTS.md` and `visionboat-live/HANDOFF.md` first).
- `imu_test/`: MPU-9250 wireless diagnostics and offline/HTTP checks.
- `servo_ping/`: GPIO 27 servo tests triggered by ICMP ping.
- `motor_ping/`: network-triggered DRV8833 tests.
- `boat_ping/`: combined ping-triggered servo and forward/reverse DC ramps; firmware settings in `config.h`.
- `boat_web/`: local browser controls for simultaneous propulsion and steering, using the `boat_ping/` calibration.
- `motor_serial/`: USB motor control, configuration, PowerShell checks, and `HARNESS.md` wiring reference.

Match each `.ino` filename to its directory. Preserve root SVG filenames. Keep the Arduino CLI in `.tools/` and generated binaries, previews, and logs in ignored `build/`.

## Build, Test, and Development Commands

Run PowerShell commands from the repository root:

```powershell
.\.tools\arduino-cli.exe compile --fqbn esp32:esp32:esp32 --build-path build/motor_serial motor_serial
.\motor_serial\test_settings.ps1
.\motor_serial\check_wiring.ps1
.\motor_serial\run.ps1 80 2 -DryRun
.\boat_ping\test.ps1
.\imu_test\test_imu.ps1
```

These compile firmware and run checks without moving hardware. Upload with `arduino-cli.exe upload --fqbn esp32:esp32:esp32 -p COM6 --input-dir build/motor_serial motor_serial`. Replace COM6 as needed and close other serial monitors.

## Coding Style & Naming Conventions

Use two-space Arduino C++ indentation, four-space PowerShell indentation, and UTF-8. Use `UPPER_SNAKE_CASE` constants and descriptive function names. Prefer built-in Arduino/ESP32 and PowerShell/.NET APIs. No formatter or linter is configured. Keep parsing bounded and preserve stop handling and automatic timeouts.

## Testing Guidelines

No testing framework or coverage target is configured. Name executable checks `test_*.ps1`; default checks must not move motors. Compile changed sketches. `test_commands.ps1` checks zero-duty and invalid inputs against connected USB firmware. Prepare hardware before moving motors. Record logs separately from observed rotation: logs and GPIO readback do not prove physical motion.

## Commit & Pull Request Guidelines

Use brief, descriptive commit subjects without required prefixes. PRs should explain behavior changes, reference applicable issues, and list validation results. For wiring changes, include an SVG preview and identify changed terminals. Preserve unrelated working-tree edits.

## Hardware & Configuration

When a task depends on a component's exact model number or selected purchase option, first read its entry in [아틀란티스 구매명세서](아틀란티스_구매명세서.md). Use the model number and option as listed.

Edit `motor_serial/motor_config.json` for host-side calibration or `boat_ping/config.h` for combined wireless firmware (rebuild/upload required). Zero always means stop; positive output below the configured minimum is rejected. `boat_ping/test.ps1 -RunMotion` explicitly enables moving hardware checks. Keep external 5V motor power and common GND explicit. Never connect the standalone diagnostic's 5V control leads to ESP32 GPIOs. Wi-Fi credentials belong in ignored `wifi_setup/secrets.h`; keep credentials out of tracked files, including the existing `.env`.
