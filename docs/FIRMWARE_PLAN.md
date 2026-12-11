# Firmware Making Plan — esp8266-mpu6050-flight-controler

Companion to `docs/RESEARCH.md` (findings referenced as §). Goal: a flyable,
self-leveling brushed mini-quad FC firmware for ESP8266 + MPU6050 + 4 coreless
motors, control link = ESP-NOW.

---

## 1. Product definition

- **Flight modes**: SAFE (angle mode, self-level, throttle-limited), ACRO-lite
  (rate mode), LAUNCH/ASSIST (auto-level hold), DISARMED/FAILSAFE.
- **Link**: ESP-NOW 8-ch packet 100–250 Hz (control), UDP SoftAP telemetry for a
  phone/PC app (read-only + tunables). §1.5.
- **Hardware**: ESP-12E/F module, MPU6050 (I²C GPIO4/5), 4× N-MOSFET brushed
  outputs (GPIO12/13/14/15 + one spare on GPIO2), status LED (GPIO16), battery
  divider on ADC (GPIO17/A0). §1.1, §1.3.
- **Non-goals (v1)**: GPS, baro/altitude hold with sensor, OSD, blackbox file
  logging, DShot digital protocols.

## 2. Architecture (single repo, PlatformIO, Arduino core 3.x)

```
firmware/
  platformio.ini          # esp8266, 160MHz, lwIP, ESP-NOW
  src/
    main.cpp              # init order + RTOS task setup + watchdog
    sched/scheduler.{h,cpp}   # fixed-slot cooperative scheduler + ISR loop
    drivers/
      mpu6050.{h,cpp}         # raw 1 kHz read, self-cal, bus recovery
      motors.{h,cpp}          # I²S-DMA (or hw_timer fallback) 4-ch PWM, cal table
      battery.{h,cpp}         # ADC divider, low-batt state
      led.{h,cpp}             # status patterns
    link/
      espnow_rx.{h,cpp}       # control packets, seq/CRC, RSSI
      udp_telem.{h,cpp}       # telemetry out + parameter service
      protocol.h              # shared packet structs (also used by ground app)
    control/
      filter.{h,cpp}          # PT1 lowpass, notch, deadband comp
      attitude.{h,cpp}        # Mahony/complementary → roll/pitch/yaw
      pid.{h,cpp}             # cascade P/I/D with I-reset & derivative-on-meas
      mixer.{h,cpp}           # X-quad mixer, saturation handling
      state_machine.{h,cpp}   # DISARMED/ARMING/ARMED/FAILSAFE, arming checks
    config/
      params.{h,cpp}          # PID gains etc., persisted in EEPROM area
```

**Threading model (critical, §1.1)**
- `loopTask` → housekeeping 100 Hz (battery, LED, telemetry pack, params).
- Gyro+rate loop: run in a pinned task at 500 Hz with `vTaskDelayUntil`, using
  non-blocking I²C read of a fresh FIFO sample; keep it < 3 ms worst case.
- Attitude (Mahony) + angle loop at 250 Hz inside the same task, every 2nd tick.
- Radio RX runs via ESP-NOW callback → lock-free ring buffer only; no work in ISR.
- Motor PWM from **I²S DMA** so control-loop jitter never touches duty output.

## 3. Timing & CPU budget (80→160 MHz chosen)

| Slot | Rate | Budget |
|---|---|---|
| gyro read (I²C 400 kHz, 14 bytes) | 1 kHz | ~0.4 ms |
| filters + rate PID (4 axes) | 1 kHz | < 0.6 ms |
| Mahony + angle PID | 250 Hz | < 0.8 ms |
| mixer + DMA duty update | 1 kHz | < 0.1 ms |
| telemetry pack/send | 20 Hz | async |
Total < 40 % CPU @160 MHz → safe margin against WiFi task.

## 4. Work plan — milestones, in order (each ends with a test gate)

### M0 — Bench bring-up (no props!)  · 2–3 sessions
1. Repo scaffolding, `platformio.ini` (160 MHz, no WiFi in SAFE skeleton).
2. MPU6050 driver: WHO_AM_I-tolerant probe (§1.2), full-scale config, raw dump at
   1 kHz over serial; verify sample rate with a counter.
3. Gyro self-cal (1000-sample average while still), offsets stored in params.
4. **Gate**: serial plotter shows clean ±2000 dps axes; bias < ±5 dps after cal.

### M1 — Motor & power layer  · 1–2 sessions
1. I²S-DMA PWM driver, 4 channels, 8–10 kHz, duty 0–1000 (§1.3).
2. Per-motor calibration table (min/med/max), arm-time "beep" sweep.
3. Battery ADC + brownout pre-emptive throttle-limit (§1.3 risk #2).
4. **Gate**: scope shows clean PWM at all 4 pins under WiFi TX load (jitter test:
   spam UDP while motors run); no 3.3 V sag reset with a 1000 µF bulk cap.

### M2 — Attitude & control loop  · 2–3 sessions
1. PT1 filter on gyro (β per axis configurable) + Mahony (Kp 0.5, Ki 0.05)
   at 250 Hz (§1.2, §1.6).
2. Cascade PID: angle→rate, I-term reset on arm/disarm, derivative-on-measurement.
3. Mixer + saturation guard (§1.6).
4. **Gate**: bench-hold test — tilt the frame, motors respond in the correct
   direction and damp; no oscillation on a lightly-greased test stand.

### M3 — Radio link & failsafe  · 1–2 sessions
1. `protocol.h` packets: CRSF-like 16-byte frame (channels 8, seq, flags, CRC8).
2. ESP-NOW RX with seq-noise reject; RSSI + link-quality telemetry.
3. Failsafe ladder: 200 ms hold → 500 ms auto-level → decay descent → disarm (§1.5).
4. Arming checks: level ±15°, throttle low, gyro calm, battery > 3.4 V, link fresh.
5. **Gate**: tethers-off test with failsafe trip at 3 m range.

### M4 — Tuning & telemetry  · 2–3 sessions
1. UDP telemetry (attitude, motor %, batt, RSSI @20 Hz) + param get/set commands.
2. Tune rate P/I/D on tethered lift test, then free hover; log with `telemetry.py`
   ground script (repo `tools/`).
3. **Gate**: 30 s hands-off self-level hover, AUW ≤ target, no oscillation,
   failsafe verified twice.

### M5 — Hardening (v1 release)
1. I²C bus-recovery + sensor-frame CRC (risk #3), WDT strategy (soft WDT fed in
   housekeeping; hardware WDT left to SDK), boot-time self-test LED codes.
2. Config persisted in EEPROM sector with versioned magic + defaults on mismatch.
3. Documentation: wiring diagram `docs/WIRING.md`, tuning guide, safety checklist.

## 5. Test plan

- **Unit**: filter, PID (step response), mixer (saturation), protocol CRC —
  host-side tests via `pio test -e native` mirroring pure-C headers.
- **Hardware-in-loop**: bench "test stand" mode (motors at 10 % cap) verifying
  direction signs with a phone gyro app on the frame.
- **Field checklist**: failsafe, brownout at full punch, 5-min hover endurance,
  cold-start arm within 10 s, param persistence across reboot.

## 6. Ordering risk-first (from §1.8)

| Risk | Killed by milestone |
|---|---|
| PWM jitter | M1 (I²S DMA + jitter test) |
| brownout | M1 (bulk cap + battery limiter) |
| gyro bias | M0 (cal + per-arm check) |
| I²C lockup | M5 (+ watchdog on gyro freshness from M0) |
| failsafe | M3 (before any free flight) |
| tuning noise | M2 filters → M4 tuning |

## 7. Implementation status

Implementation completeness is not product validation. The current repository is
a development prototype with a **NO-GO market-launch status**; see
`docs/LAUNCH_READINESS.md` for the target-hardware, security, flight-test,
production, and regulatory evidence still required.

The complete, compiler-verified v1 firmware implementation matching §2–§6 ships
in `firmware/src/`, accompanied by host unit tests in
`firmware/test/test_flight_core/`, the ground telemetry/parameter CLI in
`tools/telemetry.py`, and the hardware schematic/safety guide in
`docs/WIRING.md`:

- **Target build (`esp12e` @ 160 MHz)**: `pio run -d firmware -e esp12e`
- **Host unit & closed-loop tests**: `pio test -d firmware -e native`
- **Ground telemetry & OTA param CLI**: `python3 tools/telemetry.py --listen`
- **Windows desktop studio (flasher + PID tuner + telemetry charts)**:
  `tools/mpfc_studio/start.bat` — see `tools/mpfc_studio/README.md`;
  headless verification with `python3 tools/mpfc_studio/mpfc_studio.py --self-test`
