# Market-Launch Readiness Review

## Decision: **NO-GO — development prototype, not a commercial release**

The repository contains a substantial firmware, transmitter, telemetry, and
Windows-tooling prototype. Passing host tests is useful evidence, but it is not
evidence of safe flight, product reliability, radio security, manufacturability,
or regulatory compliance. **Do not market, sell, or describe the current build as
flight-proven or production-ready.** Keep propellers off until the hardware
bring-up gates below have been completed on the actual board.

This review covers the source in the repository. It is not an airworthiness,
security, or regulatory certification. No physical drone, oscilloscope, Windows
PC, or ESP8266 target toolchain was available to this review.

## Evidence available now

| Check | Result in this review | What it does / does not prove |
|---|---|---|
| Native flight-core tests | **PASS — 7 suites** | Exercises CRC/framing, parameters, filters, estimator, PID/mixer signs, arming/failsafe, and scheduler logic on the host. It does not execute ESP8266 drivers or prove flight stability. |
| MPFC Studio tests | **PASS — 20 tests** | Exercises wire compatibility, bounds, profiles, command generation, UDP demo integration, and disarmed SET/SAVE behavior. It is not a real Windows GUI/COM-port test. |
| Telemetry CLI self-test | **PASS** | Checks its packet formats and CRC. It does not prove bidirectional radio operation. |
| ESP8266 firmware target build | **NOT VERIFIED** | PlatformIO was unavailable and the package registry was unreachable. A clean, pinned `esp12e` build is still a release gate. |
| Physical IMU/PWM/power/radio tests | **NO EVIDENCE IN REPOSITORY** | No hardware logs, scope captures, fault-injection results, or flight logs were supplied. |
| Production/regulatory evidence | **NO EVIDENCE IN REPOSITORY** | No production test specification, compliance reports, traceability process, or support/release process was supplied. |

## Safety issues corrected during this review

1. A failed or skipped fresh gyro calibration previously did not block arming.
   Arming now reports `ARM_CAL_REQUIRED` (bit 7), and a persistent IMU bus fault
   requires a new successful calibration. Repeated calibration request frames
   are edge-triggered so they do not run the blocking calibration repeatedly.
2. UDP parameter `SET` previously changed control, battery, and failsafe values
   while armed. Firmware now rejects SET unless disarmed; MPFC Studio and its
   simulator enforce and test the same rule. GET remains available while armed.
3. Control frames with unknown flight modes or reserved flag bits are now
   rejected instead of receiving unintended throttle/mode handling.
4. NaN attitude/gyro inputs now trigger disarm/arm blocking instead of slipping
   through floating-point comparisons.

These changes reduce risk; they do **not** remove the release blockers below.

## P0 blockers — all must close before any flight-supported release

### 1. Real target and timing validation

- Produce a clean `esp12e` build with PlatformIO/Arduino-core/toolchain versions
  pinned explicitly. Archive the ELF/BIN, dependency lock information, compiler
  warnings, and SHA-256 for each release candidate.
- Measure the 1 kHz fast loop with the real MPU6050 at 400 kHz I2C. Record
  minimum, median, maximum, and missed-deadline counts while ESP-NOW and SoftAP telemetry
  are active. A scheduler execution-time field alone does not prove deadlines.
- Oscilloscope-test all four motor pins at 0%, minimum, bench cap, typical, and
  100% duty, including motor-anchor changes and WiFi traffic. Check reset/boot
  glitches, frequency, pulse width, phase alignment, and failure behavior.
- Validate IMU disconnect/reconnect, short/frozen samples, I2C recovery, watchdog
  behavior, brownout/reset, and motor-off latency. Recovery must never create an
  unsafe motor pulse.

### 2. Props-off safety verification on the assembled board

- Verify motor order, rotation, props-in orientation, all three feedback signs,
  throttle mapping, disarm switch, failsafe ladder, link recovery, and the
  `ARM_SWITCH_LATCHED` behavior using `docs/WIRING.md` section 5.
- Exercise every arming block: no link, throttle high, tilt, movement, low/open
  battery divider, IMU failure, failed calibration, and boot with ARM already on.
- Demonstrate zero motor output through power-on, reset, firmware flashing,
  calibration, parameter writes, IMU failure, and radio loss. The 15% bench cap
  is a test aid controlled by a radio flag, **not** an independent hardware
  safety mechanism.
- Confirm battery-divider calibration at several known voltages. Verify MOSFET,
  wiring, diode, regulator, and connector temperatures/current at maximum
  intended load. Throttle scaling alone is not a complete low-battery landing or
  battery-protection strategy.

### 3. Controlled flight validation

No default PID values can be declared suitable for every frame, motor, prop,
battery, IMU mounting, and center of gravity. Establish and record a tuning and
flight-test procedure for every supported hardware configuration:

1. props-off bench and fault injection;
2. restrained single-axis/stand checks with an emergency power cutoff;
3. tethered low-energy hover in a controlled area;
4. progressively expanded flight envelope with two independent reviewers;
5. repeated radio-loss, low-battery, high-vibration, and reboot-after-update tests.

Keep timestamped telemetry, firmware hash, hardware revision, PID profile, pilot,
weather, and observed failures for each test. Do not use a universal "30 second
hover" as the only acceptance criterion; define stability, tracking, temperature,
link, deadline, and failsafe limits before testing. Failsafe's timed throttle
ramp is not altitude hold and cannot guarantee a gentle landing in every state.

### 4. Control-link and tuning security

CRC-8 detects accidental corruption; it is **not authentication**. Current
limitations include first-valid-peer learning when `ground_mac` is broadcast,
unencrypted application control frames, an 8-bit sequence number, a shared
SoftAP password in source, and unauthenticated UDP parameter requests. Disarmed
SET/SAVE checks do not prevent spoofed ARM/control packets, denial of service,
or hostile tuning while disarmed.

Before market release:

- require deliberate physical pairing and provision a unique drone/controller
  identity and secret per unit; disable silent first-peer adoption in production;
- use ESP-NOW encryption where appropriate **and** an application-layer
  authenticated, replay-resistant control/command protocol designed and reviewed
  for this threat model;
- protect tuning with device authentication/authorization and unique SoftAP
  credentials (or keep radio tuning physically disabled in production);
- define lost-pairing, factory-reset, key-recovery, and secure production
  provisioning procedures without printing secrets to logs;
- add hostile/replay/spoof/fuzz tests and an independent security review.

### 5. Hardware design release package

The wiring guide is not a manufacturing design package. For a hardware product,
add reviewed schematic source, PCB layout, stackup, BOM with approved substitutes,
power/thermal calculations, MOSFET safe-operating-area analysis, RF/layout review,
and a versioned board bring-up report. The frame/prop/motor/battery combination,
EMC controls, strain relief, connector polarity protection, and battery charging
solution need explicit ownership and validation.

## P1 productization blockers

These can be developed alongside P0 work but must close before commercial sale:

- **Factory test:** fixture and pass/fail limits for IMU axes/noise/bias, ADC,
  motor outputs, current, radio, MAC/identity, and firmware/parameter versions.
  Add calibration/provisioning records traceable to each serial number.
- **Release engineering:** CI for native and embedded builds, reproducible and
  signed release artifacts, release notes, migration/rollback strategy, and a
  vulnerability/reporting/update policy. Current Studio support is parameter
  tuning and USB flashing, not signed OTA firmware update.
- **Configuration safety:** atomic/validated configuration updates, recovery
  from interrupted flash writes, cross-field checks (battery/failsafe limits),
  version-migration tests, and factory-reset behavior.
- **Diagnostics:** retain scheduler overruns, maximum loop/PWM timing, reset
  reason, IMU error counts, and failsafe history in downloadable logs. Blackbox
  or equivalent flight-fault evidence is needed to investigate field incidents.
- **Desktop app:** test on supported Windows versions with real CH340/CP210x
  adapters, interrupted flashing, corrupt images, driver failures, and signed
  installer/uninstaller flows. Do not claim other desktop platforms without
  equivalent end-to-end testing.
- **Documentation and support:** supported exact hardware revisions, assembly
  manual, pre-flight checklist, safe operating limits, maintenance/battery care,
  troubleshooting, warranty/returns, incident handling, and explicit restrictions.
- **Licenses:** inventory direct and bundled dependencies and retain their license
  notices in distributed firmware/app packages. The repository MIT license does
  not certify third-party components or hardware.

## Legal and market-entry review

Requirements depend on the countries, sales channel, radio implementation,
battery shipment method, and aircraft weight/use. Obtain qualified local advice
and retain applicable evidence for radio/EMC and product safety (for example
FCC/CE/SRRC as applicable), battery transport/safety (for example UN 38.3 and
applicable cell/pack standards), environmental/material obligations (for example
RoHS/REACH/WEEE), labeling/manuals, consumer/product-liability obligations, and
drone operation/remote-identification rules. Do not print certification marks
until the actual production design has passed the required work.

## Minimum release-gate record

A release candidate can be considered for approval only when its review package
contains:

- [ ] Git commit, version, pinned dependency list, reproducible target build,
      compiler report, artifact hashes, and signed release approval.
- [ ] Completed props-off checklist and all automated/native/Studio results.
- [ ] Real-board timing, PWM, current, thermal, ADC, brownout, and radio reports.
- [ ] Fault-injection and failsafe results with raw logs and pass/fail criteria.
- [ ] Controlled flight-test matrix and known-limitation list for the exact tune
      and hardware revision.
- [ ] Pairing/security design review and negative/replay/fuzz test results.
- [ ] Factory test/provisioning/traceability plan validated on pilot units.
- [ ] Production design package, user/service documents, dependency notices,
      applicable compliance evidence, and support/update process.

Until every applicable item has attached evidence, the truthful project status
is **research/development prototype**. Software tests passing is not a market
launch approval.

## Reproduce the currently runnable checks

```bash
# Native flight-core tests (direct compiler invocation; no PlatformIO needed)
g++ -std=c++11 -Wall -Wextra -Werror -O2 \
  -DMPFC_NATIVE_TEST -DESP8266_MPFC_RATE_LOOP_HZ=1000 \
  -DESP8266_MPFC_ATT_HZ=250 \
  firmware/src/config/params.cpp firmware/src/control/attitude.cpp \
  firmware/src/control/filter.cpp firmware/src/control/mixer.cpp \
  firmware/src/control/pid.cpp firmware/src/control/state_machine.cpp \
  firmware/src/link/protocol.cpp firmware/src/sched/scheduler.cpp \
  firmware/test/test_flight_core/test_main.cpp -o build/test_flight_core
./build/test_flight_core

python3 tools/mpfc_studio/mpfc_studio.py --self-test
python3 tools/telemetry.py --self-test

# Required separately on a connected, provisioned build machine:
pio run -d firmware -e esp12e
```
