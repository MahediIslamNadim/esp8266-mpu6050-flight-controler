# Tuning Profile Safety Audit & 1S LiPo ADC Calibration Guide

Before uploading a JSON tuning profile over UDP (`tools/telemetry.py` or `tools/mpfc_studio`), run `tools/profile_auditor.py` (pure Python 3 standard library, zero dependencies) to verify parameter bounds, cross-field safety invariants, and 1S LiPo voltage divider calibration.

## 1. Generate & Audit a Maiden-Safe Baseline Profile

```bash
# Export a conservative maiden-flight baseline profile
python3 tools/profile_auditor.py --emit-safe-defaults > maiden_profile.json

# Audit any JSON tuning profile (exit code 0 = safe, 1 = safety error)
python3 tools/profile_auditor.py --audit maiden_profile.json
```

### Enforced Cross-Field Safety Checks
- **Finite & Typed Values:** Rejects `NaN`, `Inf`, booleans, or fractional values on integer parameters (`motor_deadband`, `safe_throttle_max`, `batt_*_mv`, `fs_*_ms`, `trim_m1..m4`).
- **1S LiPo Threshold Monotonicity:** Ensures `batt_crit_mv < batt_warn_mv < batt_arm_min_mv` and `batt_crit_mv >= 3000 mV`.
- **Failsafe Ordering:** Ensures `fs_hold_ms < fs_disarm_ms`.
- **Notch & LPF Hygiene:** Validates `gyro_notch_bw < gyro_notch_hz` when notch filtering is enabled and warns if `dterm_lpf_hz > gyro_lpf_hz` or if `kd_rate / kp_rate > 0.15`.

## 2. Diff Two Tuning Profiles Between Flights

```bash
python3 tools/profile_auditor.py --diff maiden_profile.json tuned_hover.json
```

Outputs every modified parameter with exact `delta` and `pct_change`.

## 3. 1S LiPo Voltage Divider & `PARAM_ADC_SCALE_MV` Calibration

Compute the theoretical `PARAM_ADC_SCALE_MV` for a bare ESP-12E/F (`1.0 V` TOUT ADC) with a `330 kΩ` / `100 kΩ` resistor divider:

```bash
python3 tools/profile_auditor.py --calc-divider --r-top 330000 --r-bottom 100000 --adc-vref 1.0
```

Then refine `PARAM_ADC_SCALE_MV` against a real multimeter reading:

```bash
python3 tools/profile_auditor.py --calibrate-vbat \
  --measured-mv 4150 \
  --reported-mv 4020 \
  --current-scale-mv 4300
```
