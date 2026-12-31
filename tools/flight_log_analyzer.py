#!/usr/bin/env python3
"""Post-flight telemetry CSV analyzer for ESP8266 MPU6050 Flight Controller.

Analyzes CSV logs recorded by ``tools/telemetry.py --listen --csv <file>`` to
diagnose packet loss (uint8 seq wrap-aware), 1S LiPo voltage sag, motor
saturation/imbalance, ESP8266 loop jitter, failsafe events, and arming blocks.

Usage:
    python3 tools/flight_log_analyzer.py flight.csv
    python3 tools/flight_log_analyzer.py flight.csv --json --loop-budget-us 2000
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import io
import json
import math
from pathlib import Path
import sys
from typing import Iterable

ARM_FLAGS: tuple[tuple[int, str], ...] = (
    (1 << 0, "NO LINK"),
    (1 << 1, "THROTTLE HIGH"),
    (1 << 2, "NOT LEVEL"),
    (1 << 3, "GYRO MOVING"),
    (1 << 4, "LOW BATT"),
    (1 << 5, "IMU FAULT"),
    (1 << 6, "ARM SWITCH LATCHED"),
    (1 << 7, "GYRO CALIBRATION REQUIRED"),
)


@dataclass(frozen=True)
class FlightReport:
    total_packets: int
    malformed_rows: int
    dropped_packets: int
    packet_loss_percent: float
    duration_seconds: float
    armed_seconds: float
    failsafe_events: int
    max_abs_roll_deg: float
    max_abs_pitch_deg: float
    rms_roll_deg: float
    rms_pitch_deg: float
    batt_start_v: float | None
    batt_min_v: float | None
    batt_sag_v: float
    motor_avg_armed: tuple[float, float, float, float]
    motor_saturation_samples: int
    motor_imbalance_delta: float
    loop_avg_us: float
    loop_p95_us: float
    loop_max_us: int
    loop_overruns: int
    min_lq_percent: int | None
    avg_rssi_dbm: float | None
    arm_block_counts: dict[str, int]
    verdict: str
    warnings: tuple[str, ...]


def _percentile(sorted_values: list[int], pct: float) -> float:
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return float(sorted_values[0])
    idx = (len(sorted_values) - 1) * (pct / 100.0)
    lo = math.floor(idx)
    hi = math.ceil(idx)
    if lo == hi:
        return float(sorted_values[lo])
    frac = idx - lo
    return round(sorted_values[lo] + frac * (sorted_values[hi] - sorted_values[lo]), 2)


def analyze_flight_csv_text(
    csv_text: str,
    *,
    loop_budget_us: int = 2000,
    batt_warn_v: float = 3.40,
    batt_crit_v: float = 3.20,
    saturation_pwm: int = 980,
    imbalance_threshold: float = 120.0,
) -> FlightReport:
    """Parse telemetry CSV text and return a structured FlightReport."""
    if loop_budget_us <= 0:
        raise ValueError("loop_budget_us must be positive")
    if batt_crit_v >= batt_warn_v:
        raise ValueError("batt_crit_v must be less than batt_warn_v")

    reader = csv.DictReader(io.StringIO(csv_text))
    total_packets = 0
    malformed_rows = 0
    dropped_packets = 0
    prev_seq: int | None = None

    first_ts: float | None = None
    last_ts: float | None = None
    prev_ts: float | None = None
    armed_seconds = 0.0
    prev_state: str | None = None
    failsafe_events = 0

    armed_rolls: list[float] = []
    armed_pitches: list[float] = []
    motor_sums = [0.0, 0.0, 0.0, 0.0]
    armed_motor_samples = 0
    motor_saturation_samples = 0

    batts: list[float] = []
    loops: list[int] = []
    loop_overruns = 0
    lqs: list[int] = []
    rssis: list[int] = []
    arm_block_counts: dict[str, int] = {}

    for row in reader:
        try:
            seq = int(row["seq"]) & 0xFF
            roll = float(row["roll_deg"])
            pitch = float(row["pitch_deg"])
            motors = (
                int(row["m1"]),
                int(row["m2"]),
                int(row["m3"]),
                int(row["m4"]),
            )
            batt_v = float(row["batt_v"])
            rssi_dbm = int(row["rssi_dbm"])
            state = (row["state"] or "").strip().upper()
            arm_flags = int(row["arm_flags"])
            lq = int(row["lq"])
            loop_us = int(row["loop_us"])
            ts = float(row["ts"]) if row.get("ts") not in (None, "") else None
        except (KeyError, TypeError, ValueError):
            malformed_rows += 1
            continue

        if not (math.isfinite(roll) and math.isfinite(pitch) and math.isfinite(batt_v)):
            malformed_rows += 1
            continue

        total_packets += 1

        if prev_seq is not None:
            delta = (seq - prev_seq) & 0xFF
            if delta > 1:
                dropped_packets += delta - 1
        prev_seq = seq

        if ts is not None and math.isfinite(ts):
            if first_ts is None:
                first_ts = ts
            if prev_ts is not None and ts >= prev_ts and prev_state == "ARMED":
                armed_seconds += ts - prev_ts
            last_ts = ts
            prev_ts = ts

        if state == "FAILSAFE" and prev_state != "FAILSAFE":
            failsafe_events += 1
        prev_state = state

        if state == "ARMED":
            armed_rolls.append(roll)
            armed_pitches.append(pitch)
            armed_motor_samples += 1
            for i in range(4):
                motor_sums[i] += motors[i]
            if any(m >= saturation_pwm for m in motors):
                motor_saturation_samples += 1

        batts.append(batt_v)
        loops.append(loop_us)
        if loop_us > loop_budget_us:
            loop_overruns += 1
        lqs.append(lq)
        rssis.append(rssi_dbm)

        if arm_flags:
            for bit, label in ARM_FLAGS:
                if arm_flags & bit:
                    arm_block_counts[label] = arm_block_counts.get(label, 0) + 1

    expected_packets = total_packets + dropped_packets
    packet_loss_pct = (
        round((dropped_packets / expected_packets) * 100.0, 2)
        if expected_packets > 0
        else 0.0
    )
    duration_s = (
        round(max(0.0, last_ts - first_ts), 3)
        if first_ts is not None and last_ts is not None
        else 0.0
    )

    max_roll = round(max((abs(v) for v in armed_rolls), default=0.0), 2)
    max_pitch = round(max((abs(v) for v in armed_pitches), default=0.0), 2)
    rms_roll = (
        round(math.sqrt(sum(v * v for v in armed_rolls) / len(armed_rolls)), 2)
        if armed_rolls
        else 0.0
    )
    rms_pitch = (
        round(math.sqrt(sum(v * v for v in armed_pitches) / len(armed_pitches)), 2)
        if armed_pitches
        else 0.0
    )

    batt_start = round(batts[0], 3) if batts else None
    batt_min = round(min(batts), 3) if batts else None
    batt_sag = (
        round(max(0.0, batt_start - batt_min), 3)
        if batt_start is not None and batt_min is not None
        else 0.0
    )

    if armed_motor_samples > 0:
        motor_avg = tuple(round(s / armed_motor_samples, 1) for s in motor_sums)
        motor_imbalance = round(max(motor_avg) - min(motor_avg), 1)
    else:
        motor_avg = (0.0, 0.0, 0.0, 0.0)
        motor_imbalance = 0.0

    loops_sorted = sorted(loops)
    loop_avg = round(sum(loops) / len(loops), 1) if loops else 0.0
    loop_p95 = _percentile(loops_sorted, 95.0)
    loop_max = max(loops, default=0)
    min_lq = min(lqs) if lqs else None
    avg_rssi = round(sum(rssis) / len(rssis), 1) if rssis else None

    warnings: list[str] = []
    critical = False

    if failsafe_events > 0:
        critical = True
        warnings.append(f"FAILSAFE triggered {failsafe_events} time(s) during flight.")
    if batt_min is not None and batt_min <= batt_crit_v:
        critical = True
        warnings.append(
            f"Critical 1S LiPo voltage detected ({batt_min:.2f}V <= {batt_crit_v:.2f}V)."
        )
    elif batt_min is not None and batt_min <= batt_warn_v:
        warnings.append(
            f"Low battery warning reached ({batt_min:.2f}V <= {batt_warn_v:.2f}V)."
        )
    if loop_overruns > 0:
        warnings.append(
            f"{loop_overruns} control-loop overrun(s) exceeded {loop_budget_us} us (max {loop_max} us)."
        )
    if packet_loss_pct >= 5.0:
        warnings.append(f"High telemetry packet loss ({packet_loss_pct:.2f}%).")
    if motor_imbalance >= imbalance_threshold:
        warnings.append(
            f"Motor imbalance delta {motor_imbalance:.1f} PWM (>= {imbalance_threshold:.0f}); "
            "check CG, propellers, or brushed motor wear."
        )
    if motor_saturation_samples > 0:
        warnings.append(
            f"Motor saturation (>={saturation_pwm} PWM) occurred in {motor_saturation_samples} armed sample(s)."
        )
    if max_roll > 45.0 or max_pitch > 45.0:
        warnings.append(
            f"Extreme attitude excursion detected (max |roll|={max_roll:.1f} deg, max |pitch|={max_pitch:.1f} deg)."
        )

    if total_packets == 0:
        verdict = "NO_DATA"
    elif critical:
        verdict = "FAIL"
    elif warnings:
        verdict = "WARN"
    else:
        verdict = "PASS"

    return FlightReport(
        total_packets=total_packets,
        malformed_rows=malformed_rows,
        dropped_packets=dropped_packets,
        packet_loss_percent=packet_loss_pct,
        duration_seconds=duration_s,
        armed_seconds=round(armed_seconds, 3),
        failsafe_events=failsafe_events,
        max_abs_roll_deg=max_roll,
        max_abs_pitch_deg=max_pitch,
        rms_roll_deg=rms_roll,
        rms_pitch_deg=rms_pitch,
        batt_start_v=batt_start,
        batt_min_v=batt_min,
        batt_sag_v=batt_sag,
        motor_avg_armed=motor_avg,  # type: ignore[arg-type]
        motor_saturation_samples=motor_saturation_samples,
        motor_imbalance_delta=motor_imbalance,
        loop_avg_us=loop_avg,
        loop_p95_us=loop_p95,
        loop_max_us=loop_max,
        loop_overruns=loop_overruns,
        min_lq_percent=min_lq,
        avg_rssi_dbm=avg_rssi,
        arm_block_counts=arm_block_counts,
        verdict=verdict,
        warnings=tuple(warnings),
    )


def analyze_flight_csv(path: Path, **kwargs: object) -> FlightReport:
    return analyze_flight_csv_text(path.read_text(encoding="utf-8"), **kwargs)  # type: ignore[arg-type]


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Post-flight CSV telemetry analyzer for ESP8266 MPU6050 Flight Controller."
    )
    parser.add_argument("csvfile", type=Path, help="Path to CSV log from tools/telemetry.py --csv")
    parser.add_argument(
        "--loop-budget-us",
        type=int,
        default=2000,
        help="Control loop timing budget in microseconds (default: 2000)",
    )
    parser.add_argument("--json", action="store_true", help="Emit structured JSON report")
    args = parser.parse_args(list(argv) if argv is not None else None)

    if not args.csvfile.is_file():
        print(f"ERROR: CSV file not found: {args.csvfile}", file=sys.stderr)
        return 2

    report = analyze_flight_csv(args.csvfile, loop_budget_us=args.loop_budget_us)
    if args.json:
        print(json.dumps(asdict(report), indent=2))
    else:
        print(
            f"[{report.verdict}] Packets: {report.total_packets} "
            f"(loss {report.packet_loss_percent:.2f}%) | "
            f"Armed: {report.armed_seconds:.1f}s/{report.duration_seconds:.1f}s | "
            f"Batt min: {report.batt_min_v}V (sag {report.batt_sag_v:.2f}V) | "
            f"Loop avg/p95/max: {report.loop_avg_us}/{report.loop_p95_us}/{report.loop_max_us} us"
        )
        for warning in report.warnings:
            print(f"  - WARN: {warning}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
