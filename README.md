# esp8266-mpu6050-flight-controler

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
![Platform: ESP8266](https://img.shields.io/badge/Platform-ESP8266%20%28ESP--12E%2FF%29-blue.svg)
![Build: PlatformIO](https://img.shields.io/badge/Build-PlatformIO-orange.svg)

Flight controller firmware for an **ESP8266 (ESP-12E/F @ 160 MHz) + MPU6050**
mini quadcopter with **4 coreless brushed motors** (direct N-MOSFET drive, no
ESCs), controlled over **ESP-NOW** with **UDP/ESP-NOW telemetry & live OTA
parameter tuning**.

## Repository Structure

- **[`docs/RESEARCH.md`](docs/RESEARCH.md)** — Deep topic-by-topic hardware & control engineering
  research: ESP8266 silicon limits, MPU6050 raw-vs-DMP tradeoff, coreless
  motor MOSFET drive & deadband, 1S power/brownout design, radio link latency
  comparison, cascade PID/mixer theory, and risk register.
- **[`docs/FIRMWARE_PLAN.md`](docs/FIRMWARE_PLAN.md)** — Full firmware architecture, timing/CPU budget,
  milestones M0–M5 with test gates, and verification plan.
- **[`docs/WIRING.md`](docs/WIRING.md)** — Pinout table, Props-In Quad-X Body-FLU coordinate
  diagram, AO3400/SI2302 MOSFET schematic, 1S LiPo divider math, and pre-flight
  safety checklist.
- **[`docs/LAUNCH_READINESS.md`](docs/LAUNCH_READINESS.md)** — Release readiness review, fixed safety issues,
  and hardware verification gates.
- **[`firmware/`](firmware/)** — Complete PlatformIO firmware (`esp12e` @ 160 MHz + `native`
  test target):
  - `src/sched/scheduler.{h,cpp}` — Zero-drift microsecond slot scheduler with
    overrun & execution-time tracking.
  - `src/drivers/mpu6050.{h,cpp}` — 1 kHz burst read (`±2000 dps`, `±8g`),
    clone-tolerant readback probe, motion-gated gyro self-calibration, and
    9-clock I²C bus recovery.
  - `src/drivers/motors.{h,cpp}` — 4-ch 8 kHz cycle-locked Timer1/NMI waveform
    PWM with 0°/90°/180°/270° phase staggering, static-friction deadband
    compensation, per-motor trims, and bench-test cap.
  - `src/drivers/battery.{h,cpp}` — Rate-limited 1S LiPo ADC monitor with IIR
    filtering, hysteresis states, and pre-emptive brownout throttle scaling.
  - `src/drivers/led.{h,cpp}` — Non-blocking status LED state patterns.
  - `src/control/{filter,attitude,pid,mixer,state_machine}.{h,cpp}` — Biquad
    notch + PT1 filters, 250 Hz Mahony 6-DOF fusion with high-G gating, 1 kHz
    cascade PID (`fc_pid_t`) with PT1 D-term on measurement, attitude-priority
    Quad-X mixer with Crazyflie-style yaw desaturation, rising-edge arm safety
    latch, and 3-stage failsafe descent ladder.
  - `src/link/{protocol,espnow_rx,udp_telem}.{h,cpp}` — CRC-8 validated 21-byte
    ESP-NOW control frames with sequence-window LQ, 25-byte telemetry frames,
    and disarmed-safe live parameter get/set/save over UDP (`:14550`).
  - `src/config/params.{h,cpp}` — Versioned EEPROM parameter store protected by
    32-bit FNV-1a checksum and bounds-checked parameter ID accessors.
  - `test/test_flight_core/test_main.cpp` — Host unit & closed-loop sign tests.
- **[`tools/telemetry.py`](tools/telemetry.py)** — Ground-station CLI for live UDP telemetry display,
  CSV flight logging, and OTA parameter tuning (connect to SoftAP `MPFC-DRONE` /
  `mpfc1234`, `192.168.4.1:14550`).
- **[`tools/espnow_transmitter/espnow_transmitter.ino`](tools/espnow_transmitter/espnow_transmitter.ino)** — Companion ESP8266
  ESP-NOW ground transmitter & live telemetry receiver sketch (100 Hz control
  frames on Channel 1, with 15% bench-cap enabled by default).
- **[`tools/mpfc_studio/`](tools/mpfc_studio/)** — **Windows desktop app** (Python + tkinter) for
  firmware flashing (esptool/PlatformIO), live OTA PID tuning of all 25
  parameters, 20 Hz telemetry charts, CSV logging and JSON tuning profiles.
  Build a no-Python-required **`MPFCStudio.exe`** with
  `tools\mpfc_studio\build_exe.bat`. See [`tools/mpfc_studio/README.md`](tools/mpfc_studio/README.md).

## Development Status

**Research/development prototype — not yet approved for market launch or
unsupported free flight.** Native and desktop-tool tests are available, but the
repository does not contain the target-hardware timing, electrical, flight,
security, production, or regulatory evidence required for a commercial release.
See the explicit NO-GO decision, fixed safety issues, and release gates in
[`docs/LAUNCH_READINESS.md`](docs/LAUNCH_READINESS.md).

## Quick Start

```bash
# Build ESP8266 firmware (PlatformIO)
pio run -d firmware -e esp12e

# Upload to ESP-12E/F
pio run -d firmware -e esp12e -t upload

# Run host-native flight-core unit tests
pio test -d firmware -e native

# Stream telemetry & log CSV on ground station
python3 tools/telemetry.py --listen --csv hover_log.csv

# Windows: flash + PID tuning + telemetry in one desktop app
#   tools\mpfc_studio\build_exe.bat   -> dist\MPFCStudio.exe  (no Python needed to run)
#   tools\mpfc_studio\start.bat       -> run from source instead
# Try it without hardware:
python3 tools/mpfc_studio/mpfc_studio.py --demo
python3 tools/mpfc_studio/mpfc_studio.py --self-test
```

## Safety

Always remove propellers for bench bring-up, direction verification
(`MPFC_FLAG_BENCH_CAP`), and failsafe ladder verification ([`docs/WIRING.md`](docs/WIRING.md) §5)
before attempting tethered or free flight.

## License

MIT License — see [`LICENSE`](LICENSE).
