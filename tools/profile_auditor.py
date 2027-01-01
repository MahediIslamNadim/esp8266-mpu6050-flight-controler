#!/usr/bin/env python3
"""ESP8266-MPU6050 Flight Controller Tuning Profile Auditor, Diff & 1S LiPo Calibrator.

Pure Python 3 standard-library tool for validating JSON tuning profiles
(matching the 25 `mpfc_param_id_t` parameters in `firmware/src/config/params.h`),
diffing tuning revisions, and calibrating `PARAM_ADC_SCALE_MV` for 1S LiPo
voltage dividers before bench or maiden flights.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

# (min_val, max_val, is_int, unit)
PARAM_SPECS: Dict[str, Tuple[float, float, bool, str]] = {
    "kp_rate": (0.0, 2.0, False, "gain"),
    "ki_rate": (0.0, 2.0, False, "gain"),
    "kd_rate": (0.0, 0.2, False, "gain"),
    "kp_yaw": (0.0, 4.0, False, "gain"),
    "ki_yaw": (0.0, 2.0, False, "gain"),
    "kp_angle": (0.0, 15.0, False, "1/s"),
    "max_angle_deg": (5.0, 60.0, False, "deg"),
    "mah_kp": (0.0, 10.0, False, "gain"),
    "mah_ki": (0.0, 2.0, False, "gain"),
    "gyro_lpf_hz": (20.0, 250.0, False, "Hz"),
    "dterm_lpf_hz": (15.0, 200.0, False, "Hz"),
    "gyro_notch_hz": (0.0, 450.0, False, "Hz"),
    "gyro_notch_bw": (0.0, 200.0, False, "Hz"),
    "motor_deadband": (0.0, 150.0, True, "0.1%"),
    "safe_throttle_max": (500.0, 1000.0, True, "0.1%"),
    "batt_arm_min_mv": (3200.0, 4200.0, True, "mV"),
    "batt_warn_mv": (3100.0, 4000.0, True, "mV"),
    "batt_crit_mv": (3000.0, 3800.0, True, "mV"),
    "adc_scale_mv": (3300.0, 6000.0, True, "mV"),
    "fs_hold_ms": (100.0, 3000.0, True, "ms"),
    "fs_disarm_ms": (300.0, 10000.0, True, "ms"),
    "trim_m1": (-100.0, 100.0, True, "0.1%"),
    "trim_m2": (-100.0, 100.0, True, "0.1%"),
    "trim_m3": (-100.0, 100.0, True, "0.1%"),
    "trim_m4": (-100.0, 100.0, True, "0.1%"),
}

# Conservative maiden-flight / bench-safe baseline profile
SAFE_MAIDEN_DEFAULTS: Dict[str, Any] = {
    "kp_rate": 0.22,
    "ki_rate": 0.12,
    "kd_rate": 0.008,
    "kp_yaw": 0.45,
    "ki_yaw": 0.10,
    "kp_angle": 4.5,
    "max_angle_deg": 25.0,
    "mah_kp": 1.0,
    "mah_ki": 0.02,
    "gyro_lpf_hz": 90.0,
    "dterm_lpf_hz": 60.0,
    "gyro_notch_hz": 180.0,
    "gyro_notch_bw": 40.0,
    "motor_deadband": 45,
    "safe_throttle_max": 700,
    "batt_arm_min_mv": 3650,
    "batt_warn_mv": 3450,
    "batt_crit_mv": 3250,
    "adc_scale_mv": 4300,
    "fs_hold_ms": 400,
    "fs_disarm_ms": 1500,
    "trim_m1": 0,
    "trim_m2": 0,
    "trim_m3": 0,
    "trim_m4": 0,
}


@dataclass(frozen=True)
class AuditResult:
    """Result of auditing a flight-controller JSON tuning profile."""

    passed: bool
    errors: Tuple[str, ...] = field(default_factory=tuple)
    warnings: Tuple[str, ...] = field(default_factory=tuple)
    checked_params: int = 0


def _is_finite_number(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    return math.isfinite(float(val))


def audit_profile(profile: Dict[str, Any]) -> AuditResult:
    """Validate parameter bounds and cross-field flight-safety invariants."""
    if not isinstance(profile, dict):
        return AuditResult(passed=False, errors=("Profile must be a JSON object",))

    # Support either flat dict or {"params": {...}} wrapper used by studio exports
    params = profile.get("params", profile) if isinstance(profile.get("params"), dict) else profile

    errors: List[str] = []
    warnings: List[str] = []
    numeric: Dict[str, float] = {}

    unknown = sorted(k for k in params.keys() if k not in PARAM_SPECS)
    if unknown:
        warnings.append(f"Unknown parameters ignored by firmware: {', '.join(unknown)}")

    for name, (lo, hi, is_int, unit) in PARAM_SPECS.items():
        if name not in params:
            continue
        raw = params[name]
        if not _is_finite_number(raw):
            errors.append(f"{name}: non-finite or non-numeric value ({raw!r})")
            continue
        val = float(raw)
        if is_int and not float(val).is_integer():
            errors.append(f"{name}: expected integer ({unit}), got {raw!r}")
            continue
        if val < lo or val > hi:
            errors.append(f"{name}: {raw} {unit} out of safe bounds [{lo}, {hi}]")
            continue
        numeric[name] = val

    # Cross-field invariant 1: 1S LiPo voltage threshold ordering
    arm_mv = numeric.get("batt_arm_min_mv")
    warn_mv = numeric.get("batt_warn_mv")
    crit_mv = numeric.get("batt_crit_mv")
    if crit_mv is not None and warn_mv is not None and crit_mv >= warn_mv:
        errors.append(
            f"Battery invariant violated: batt_crit_mv ({int(crit_mv)}) must be < batt_warn_mv ({int(warn_mv)})"
        )
    if warn_mv is not None and arm_mv is not None and warn_mv >= arm_mv:
        errors.append(
            f"Battery invariant violated: batt_warn_mv ({int(warn_mv)}) must be < batt_arm_min_mv ({int(arm_mv)})"
        )
    if crit_mv is not None and arm_mv is not None and crit_mv >= arm_mv:
        errors.append(
            f"Battery invariant violated: batt_crit_mv ({int(crit_mv)}) must be < batt_arm_min_mv ({int(arm_mv)})"
        )

    # Cross-field invariant 2: Failsafe descent timing order
    fs_hold = numeric.get("fs_hold_ms")
    fs_disarm = numeric.get("fs_disarm_ms")
    if fs_hold is not None and fs_disarm is not None and fs_hold >= fs_disarm:
        errors.append(
            f"Failsafe invariant violated: fs_hold_ms ({int(fs_hold)}) must be < fs_disarm_ms ({int(fs_disarm)})"
        )

    # Cross-field invariant 3: Gyro notch & LPF hygiene
    notch_hz = numeric.get("gyro_notch_hz")
    notch_bw = numeric.get("gyro_notch_bw")
    if notch_hz is not None and notch_hz > 0.0:
        if notch_hz < 40.0:
            errors.append(f"gyro_notch_hz ({notch_hz} Hz) must be 0 (disabled) or >= 40 Hz")
        if notch_bw is not None and (notch_bw <= 0.0 or notch_bw >= notch_hz):
            errors.append(
                f"Notch invariant violated: gyro_notch_bw ({notch_bw} Hz) must be in (0, gyro_notch_hz={notch_hz})"
            )

    gyro_lpf = numeric.get("gyro_lpf_hz")
    dterm_lpf = numeric.get("dterm_lpf_hz")
    if gyro_lpf is not None and dterm_lpf is not None and dterm_lpf > gyro_lpf:
        warnings.append(
            f"dterm_lpf_hz ({dterm_lpf} Hz) > gyro_lpf_hz ({gyro_lpf} Hz): D-term may amplify gyro noise"
        )

    # Maiden / bench safety advisories
    if numeric.get("safe_throttle_max", 0) > 800:
        warnings.append(
            f"High safe_throttle_max ({int(numeric['safe_throttle_max'])}): consider <= 750 for indoor maiden tests"
        )
    if numeric.get("max_angle_deg", 0) > 35.0:
        warnings.append(
            f"Aggressive max_angle_deg ({numeric['max_angle_deg']}°): consider <= 30° for coreless hover tuning"
        )
    kp_rate = numeric.get("kp_rate")
    kd_rate = numeric.get("kd_rate")
    if kp_rate is not None and kd_rate is not None and kp_rate > 0 and kd_rate > kp_rate * 0.15:
        warnings.append(
            f"High D/P ratio (kd_rate={kd_rate}, kp_rate={kp_rate}): watch coreless motors for heat/oscillation"
        )

    return AuditResult(
        passed=len(errors) == 0,
        errors=tuple(errors),
        warnings=tuple(warnings),
        checked_params=len(numeric),
    )


def diff_profiles(
    base_profile: Dict[str, Any], target_profile: Dict[str, Any]
) -> List[Dict[str, Any]]:
    """Compute structured differences between two tuning profiles."""
    base = base_profile.get("params", base_profile) if isinstance(base_profile.get("params"), dict) else base_profile
    target = target_profile.get("params", target_profile) if isinstance(target_profile.get("params"), dict) else target_profile

    changes: List[Dict[str, Any]] = []
    for key in sorted(set(base.keys()) | set(target.keys())):
        old_val = base.get(key)
        new_val = target.get(key)
        if old_val == new_val:
            continue
        delta: Optional[float] = None
        pct_change: Optional[float] = None
        if _is_finite_number(old_val) and _is_finite_number(new_val):
            delta = round(float(new_val) - float(old_val), 6)
            if float(old_val) != 0.0:
                pct_change = round((delta / abs(float(old_val))) * 100.0, 2)
        changes.append(
            {
                "param": key,
                "base": old_val,
                "target": new_val,
                "delta": delta,
                "pct_change": pct_change,
            }
        )
    return changes


def calc_adc_scale_mv(
    r_top_ohms: float,
    r_bottom_ohms: float,
    adc_vref_v: float = 1.0,
    max_cell_mv: float = 4200.0,
) -> Dict[str, Any]:
    """Calculate `PARAM_ADC_SCALE_MV` for an ESP8266 1S LiPo resistive divider.

    For a bare ESP-12E/F module, TOUT ADC full-scale is 1.0 V (`adc_vref_v=1.0`).
    Formula: ``adc_scale_mv = adc_vref_v * 1000 * (R_top + R_bottom) / R_bottom``.
    """
    if r_top_ohms <= 0 or r_bottom_ohms <= 0:
        raise ValueError("Resistor values must be positive (ohms)")
    if adc_vref_v <= 0 or adc_vref_v > 3.6:
        raise ValueError(f"adc_vref_v must be in (0, 3.6]: {adc_vref_v}")

    ratio = (r_top_ohms + r_bottom_ohms) / r_bottom_ohms
    full_scale_mv = round(adc_vref_v * 1000.0 * ratio)
    v_adc_at_full_cell = round((max_cell_mv / 1000.0) / ratio, 4)
    saturates = full_scale_mv < max_cell_mv

    return {
        "r_top_ohms": r_top_ohms,
        "r_bottom_ohms": r_bottom_ohms,
        "adc_vref_v": adc_vref_v,
        "divider_ratio": round(ratio, 4),
        "adc_scale_mv": int(full_scale_mv),
        "adc_voltage_at_4_2v": v_adc_at_full_cell,
        "safe_for_1s_lipo": not saturates,
    }


def calibrate_adc_scale_from_multimeter(
    measured_vbat_mv: float,
    reported_vbat_mv: float,
    current_scale_mv: int,
) -> int:
    """Single-point multimeter calibration for `PARAM_ADC_SCALE_MV`."""
    if measured_vbat_mv <= 0 or reported_vbat_mv <= 0 or current_scale_mv <= 0:
        raise ValueError("All calibration inputs must be positive numbers")
    calibrated = int(round(current_scale_mv * (measured_vbat_mv / reported_vbat_mv)))
    if calibrated < 3300 or calibrated > 6000:
        raise ValueError(
            f"Calibrated adc_scale_mv ({calibrated}) outside firmware bounds [3300, 6000]"
        )
    return calibrated


def _build_cli() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="ESP8266-MPU6050 Tuning Profile Auditor, Diff & 1S LiPo ADC Calibrator"
    )
    parser.add_argument("--audit", type=str, help="Path to a JSON tuning profile to audit.")
    parser.add_argument(
        "--diff",
        nargs=2,
        metavar=("BASE_JSON", "TARGET_JSON"),
        help="Compare two JSON tuning profiles.",
    )
    parser.add_argument(
        "--emit-safe-defaults",
        action="store_true",
        help="Print conservative maiden-flight default JSON profile.",
    )
    parser.add_argument(
        "--calc-divider",
        action="store_true",
        help="Calculate PARAM_ADC_SCALE_MV from resistor divider values.",
    )
    parser.add_argument("--r-top", type=float, default=330000.0, help="Top resistor in ohms.")
    parser.add_argument("--r-bottom", type=float, default=100000.0, help="Bottom resistor in ohms.")
    parser.add_argument("--adc-vref", type=float, default=1.0, help="ESP8266 ADC Vref in volts.")
    parser.add_argument(
        "--calibrate-vbat",
        action="store_true",
        help="Compute calibrated PARAM_ADC_SCALE_MV using multimeter vs reported mV.",
    )
    parser.add_argument("--measured-mv", type=float, help="True LiPo voltage measured by multimeter (mV).")
    parser.add_argument("--reported-mv", type=float, help="Voltage reported by flight controller telemetry (mV).")
    parser.add_argument("--current-scale-mv", type=int, default=4300, help="Current PARAM_ADC_SCALE_MV.")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = _build_cli().parse_args(argv)

    if args.emit_safe_defaults:
        print(json.dumps({"params": SAFE_MAIDEN_DEFAULTS}, indent=2))
        return 0

    if args.audit:
        with open(args.audit, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        res = audit_profile(data)
        print(
            json.dumps(
                {
                    "passed": res.passed,
                    "checked_params": res.checked_params,
                    "errors": list(res.errors),
                    "warnings": list(res.warnings),
                },
                indent=2,
            )
        )
        return 0 if res.passed else 1

    if args.diff:
        with open(args.diff[0], "r", encoding="utf-8") as f1:
            base = json.load(f1)
        with open(args.diff[1], "r", encoding="utf-8") as f2:
            target = json.load(f2)
        changes = diff_profiles(base, target)
        print(json.dumps({"changed_count": len(changes), "changes": changes}, indent=2))
        return 0

    if args.calc_divider:
        res = calc_adc_scale_mv(
            r_top_ohms=args.r_top,
            r_bottom_ohms=args.r_bottom,
            adc_vref_v=args.adc_vref,
        )
        print(json.dumps(res, indent=2))
        return 0 if res["safe_for_1s_lipo"] else 1

    if args.calibrate_vbat:
        if args.measured_mv is None or args.reported_mv is None:
            print("Error: --calibrate-vbat requires --measured-mv and --reported-mv", file=sys.stderr)
            return 2
        calibrated = calibrate_adc_scale_from_multimeter(
            measured_vbat_mv=args.measured_mv,
            reported_vbat_mv=args.reported_mv,
            current_scale_mv=args.current_scale_mv,
        )
        print(json.dumps({"calibrated_adc_scale_mv": calibrated}, indent=2))
        return 0

    _build_cli().print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
