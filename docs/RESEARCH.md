# Deep Research — ESP8266 + MPU6050 Coreless-Motor Mini Drone Flight Controller Firmware

> Research notes collected one topic at a time before writing the firmware plan.
> (Live GitHub access was unavailable in this environment; this document reflects
> first-hand knowledge of the silicon, the sensors, the motors and the existing
> open-source projects in this exact niche.)

---

## 1. Topic by topic

### 1.1 The ESP8266 — what it can and cannot do as an FC MCU

**Silicon facts**
- Xtensa LX106 @ 80 MHz (overclockable to 160 MHz). Single core, no FPU.
  *All* floating-point math is soft-float: a single `float` multiply ≈ 60–100 cycles.
- FreeRTOS SDK (NONOS SDK is deprecated): tick = 10 ms by default, so we must run the
  control loop from a **GPIO/timer interrupt** or a `vTaskDelayUntil`-pinned RTOS task,
  never from the WiFi event loop or `delay()`.
- Hardware watchdog (~7.8 s) + soft WDT; both are fed by the SDK only when the WiFi
  task runs. Long ISR-disabled sections reset the chip.
- GPIO: only ~9 usable pins (GPIO0, 2, 4, 5, 12, 13, 14, 15, 16).
  - GPIO16 has no interrupt and no PWM (timer support).
  - GPIO0/2/15 are strapping pins (boot mode) — safe *outputs* after boot but load them
    carefully (GPIO2 must be high at boot, GPIO15 low, GPIO0 high/floating).
  - GPIO1/3 are UART0 TX/RX — if we keep serial logs we lose them; if we use them
    (e.g. as motor outputs or an SBUS input on RX) we lose the console.
- PWM: **no hardware PWM channels.** The SDK `analogWrite`-style "SWPWM" is timer-based
  and glitches when WiFi traffic spikes. Two usable approaches:
  1. `hw_timer` NMI-driven bit-banged PWM at ~500 Hz–1 kHz for 4 brushed outputs.
  2. I²S DMA trick (used by ESP8266_ws2812/neopixel drivers) → glitch-free 8-channel
     PWM-ish output at any duty; the most jitter-free option for motors.
- Timing jitter: WiFi TX (esp. SoftAP/BSS beacons, mDNS) can block everything for
  10–100 ms. This is THE killer for a WiFi-controlled drone.

**Implications**
- Control loop target: **500 Hz–1 kHz**, implement the *inner* (rate) loop with integer /
  fixed-point or minimized float math; sensor read at 1 kHz; angle loop at 250–500 Hz.
- Radio link must tolerate dropouts → heavy failsafe, not "best effort".
- 160 MHz clock is worth it: ~2× math throughput, WDT unchanged.

### 1.2 MPU6050 (IMU)

- 6-axis gyro + accel on I²C, up to 400 kHz clock — but wire on a vibrating frame is
  noisy; 400 kHz only works with short, twisted leads.
- **Read mode choice**
  | Mode | Pro | Con |
  |---|---|---|
  | Raw gyro+accel + complementary/Mahony filter | full-rate updates, no DMP latency | CPU cost for the filter |
  | DMP quaternion (0x3B FIFO, 200 Hz) | chip does the fusion, quaternion out | FIFO overruns, known yaw drift & 15° tilt artifacts, extra latency |
- Mini-drone consensus (and what Crazyflie/Betaflight do): **raw @ 1 kHz + Mahony or
  complementary filter**. DMP is fine for a "self-level toy", not for tight rate PID.
- Gyro full-scale ±2000 dps, accel ±8 g recommended; LPF DLPF_CFG=3 (42 Hz) or 1 kHz raw
  + software notch/low-pass (Betaflight-style PT1, α = dt/(dt+RC)).
- WHO_AM_I on clones often returns 0x98/0x12 instead of 0x68 — do not hard-fail on it,
  verify registers instead.
- init sequence: wake (PWR_MGMT_1=0), reset, set clocks, set full-scale ranges, DLPF,
  gyro offset self-calibration on first arm-with-no-motion (collect ~1000 samples).
- Temperature register is useful: gyro bias drifts with heat → optional slow
  re-trim while disarmed/hovering.

### 1.3 Coreless brushed motors + ESC-less driving

- Typical: 8520 / 716 / 615 coreless DC motors, 3.7 V (1S LiPo), ~2–6 A stall each,
  ~1.5–2.5 A hover each. No ESC — driven directly by MOSFETs.
- Driver options:
  - Single N-MOSFET per motor (AO3400 / SI2302 / 2N7000-class, low Rds(on)) + flyback
    diode or rely on MOSFET body diode; only *one direction* → motor direction fixed by
    prop rotation. This is what all brushed toy quad FC boards (N32, Eachine, JJRC
    clones) use: 4× SOT-23 MOSFETs + gate resistors (100 Ω) + pull-downs (10 kΩ).
  - Gateway driver ICs (e.g. L9110/H-bridge) — unnecessary weight/cost for a quad.
- PWM frequency: coreless motors hate low freq (audible whine, poor low-end control);
  1–20 kHz works; **~8–10 kHz** is a good compromise (FET switching losses still tiny).
- Key non-linearity: motors do nothing below ~5–10 % duty (static friction + gate
  threshold) → "motor deadband" compensation table in firmware, plus per-motor trim.
- Back-EMF spikes → add 100 nF–1 µF ceramic across motor terminals AND keep motor
  power ground separate from MCU ground (star ground at the battery).
- 3.3 V rail: AMS1117-3.3 or better XC6206; brownout during motor punch-ins is the
  #1 crash cause on DIY brushed quads → big bulk cap (470–1000 µF) + short thick
  power runs; consider brownout detector in firmware (watch ADC/battery divider).

### 1.4 Power & frame budget (120–250 g "mini whoover" class)

- 1S 350–750 mAh LiPo, JST-PH; hover current 4×2 A ≈ 8 A → 3–5 min flights.
- 5 V boost only needed if adding camera/LED; MCU stays on 3.3 V LDO.
- Frame: "Floss"/H-frame 90–120 mm, 55–75 mm motor diagonal, total AUW target < 60 g
  frame+electronics. Throttle-to-weight ratio ≥ 2:1 to hover at ~50 %.
- Mounting: MPU6050 as close to CG as possible, foam tape, chip (X axis) pointing
  **forward**, board flat; mechanical vibration → reduce DLPF and add soft mount
  rather than heavy filtering (filter lag destabilizes rate PID).

### 1.5 Control link options (the hard part on ESP8266)

| Link | Latency | Range | Effort | Notes |
|---|---|---|---|---|
| SoftAP + UDP (phone app / PC) | 10–80 ms, jittery | 30–50 m | low | classic "WiFi quad"; unusable for aggressive flight, OK for hover demo |
| **ESP-NOW** (peer-to-peer, no AP) | 1–5 ms | 100–200 m LOS | low-medium | the right choice; peer MAC + channel fixed, AES-CCM encryption supported |
| Station mode + MQTT/websocket | huge | – | – | reject: association latency |
| External RX (ELRS/DSM/SBUS on UART RX pin) | ms-class | best | needs extra HW | possible future path: 100 kbaud inverted SBUS on GPIO3 with software UART |

- Chosen: **ESP-NOW primary** (custom 8-channel packet @ 100–250 Hz, CRC + seq number),
  SoftAP/UDP telemetry-only fallback for phone app viewing, never for control.
- Failsafe: 200 ms without packets → hold hover 500 ms → gentle descent (motors decay
  ramp) → disarm at 1.5 s. Standard Betaflight-style ladder.

### 1.6 Control theory for a brushed mini quad

- Cascade PID: outer **angle** loop (250 Hz, P-only-ish, output = rate setpoint ±250 dps)
  → inner **rate** loop (500 Hz–1 kHz, full PID).
- Rate loop tuning on a coreless quad: P dominant (0.3–0.8 rad/s per dps), I small
  (handles motor deadband + CG offset), D small & only with good filtering (noise on
  brushed frames is severe), no FF at first.
- **Mixer** (X configuration, standard):
  - M1 = T − P − R − Y ; M2 = T + P − R + Y ; M3 = T + P + R − Y ; M4 = T − P + R + Y
  (signs per motor orientation; normalize so no output clips — "air mode"-style
  desaturation is optional v2).
- Yaw authority on brushed minis is weak: separate yaw-rate P loop with small I.
- Complementary filter: `angle = 0.98 * (angle + gyro*dt) + 0.02 * accelAngle`,
  or Mahony 2-parameter — both cheap enough in float at 500 Hz on 160 MHz.

### 1.7 What existing projects teach (survey from knowledge)

- **esp-drone** (Espressif's fork of Crazyflie): ESP32 variant shows the correct
  architecture — 500 Hz task, CRTP-like link packets, PID cascade, nRF51 co-processor
  for real radio. Their biggest pain was WiFi latency → they too moved to ESP-NOW-ish/
  low-latency links. Confirms: link layer first-class, control loop isolated.
- **Betaflight/INAV**: task scheduler with priorities (gyro task in ISR context),
  PID with dterm filtering, mixer with desaturation, arming state machine, blackbox.
  We borrow: state machine, task table, PID fterm structure, failsafe ladder.
- **"ESP8266 quadcopter" hobby repos** (Arduino `analogWrite` + MPU6050 raw values):
  all fail the same ways — PWM jitter from WiFi, no failsafe, no I-term reset on arm,
  DMP yaw drift. Every one of these is a checklist item in our plan.
- **Crazyflie 1.0** (STM32 + brushed motors): proves brushed quads can fly well with
  clean 250 Hz loops and rate-mode-only inner loop; its motor saturation handling
  (redistribute yaw) is worth copying later.

### 1.8 Risk register (top causes of "drone firmware doesn't fly")

1. WiFi jitter → motor glitches (mitigate: I²S/hw-timer PWM, radio task priority).
2. 3.3 V brownout at full throttle → reset in flight (bulk caps, brownout check).
3. I²C lockup from motor noise → I²C bus recovery (toggle SCL 9×) + CRC of frame.
4. No deadband compensation → throttle feel dead then jumpy.
5. Missing failsafe → flyaways.
6. Gyro bias not trimmed per-boot → instant flip on arm.
7. PID tuning on a dirty (noisy) signal → oscillation; filter before tune.

---

## 2. Verdict / feasibility

A flyable, self-leveling, ESP-NOW-controlled brushed mini quad on a bare ESP8266 is
**feasible** within these constraints: 160 MHz clock, I²S-DMA or hw-timer motor PWM,
1 kHz gyro / 500 Hz rate loop, Mahony attitude at 250 Hz, failsafe-first design.
It will *not* reach acro-flip performance of a real FC; target: stable hover,
self-level, altitude-assisted (throttle-based) flight, 100 m LOS link, tunable via
telemetry commands.
