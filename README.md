# esp8266-mpu6050-flight-controler

Flight controller firmware for an ESP8266 + MPU6050 mini drone with 4 coreless
brushed motors (no ESCs, direct MOSFET drive), controlled over ESP-NOW.

- **`docs/RESEARCH.md`** — topic-by-topic deep research: ESP8266 silicon limits,
  MPU6050 raw-vs-DMP, coreless motor/MOSFET drive, power design, radio link
  comparison, control theory, survey of existing projects, risk register.
- **`docs/FIRMWARE_PLAN.md`** — the full firmware making plan: architecture,
  threading model, CPU budget, milestones M0–M5 with test gates, test plan.
- **`firmware/`** — PlatformIO skeleton implementing the critical paths
  (scheduler loop, MPU6050 driver with cal + bus recovery, I²S-ready motor
  driver, Mahony attitude, cascade PID, X-mixer, ESP-NOW RX, failsafe state
  machine, persisted params).

**Safety**: always bench-test without props, on a test stand, tethered, before
any free flight; the failsafe ladder must be verified (plan M3 gate) first.
