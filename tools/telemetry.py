#!/usr/bin/env python3
"""
Ground-station telemetry viewer, CSV logger, and OTA parameter tuning tool
for esp8266-mpu6050-flight-controler (UDP port 14550).

Examples:
    python3 tools/telemetry.py --listen --csv hover_test.csv
    python3 tools/telemetry.py --host 192.168.4.1 --get kp_rate
    python3 tools/telemetry.py --host 192.168.4.1 --set kp_rate 60.0
    python3 tools/telemetry.py --host 192.168.4.1 --save
    python3 tools/telemetry.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import struct
import sys
import time

TELEM_MAGIC = 0x5A
PARAM_MAGIC = 0x5B
DEFAULT_PORT = 14550

# Matches mpfc_telem_pkt_t (25 bytes, little-endian packed)
TELEM_FMT = "<BBhhhHHHHHbBBBH"
TELEM_BODY_LEN = struct.calcsize(TELEM_FMT)  # 24 bytes before crc8

# Matches mpfc_param_pkt_t (8 bytes, little-endian packed)
PARAM_FMT = "<BBBf"
PARAM_BODY_LEN = struct.calcsize(PARAM_FMT)  # 7 bytes before crc8

PARAM_CMD_GET = 1
PARAM_CMD_SET = 2
PARAM_CMD_SAVE = 3
PARAM_CMD_ACK = 4
PARAM_CMD_ERR = 5

STATE_NAMES = {0: "DISARMED", 1: "ARMED", 2: "FAILSAFE"}

PARAM_IDS = {
    "kp_rate": 0,
    "ki_rate": 1,
    "kd_rate": 2,
    "kp_yaw": 3,
    "ki_yaw": 4,
    "kp_angle": 5,
    "max_angle_deg": 6,
    "mah_kp": 7,
    "mah_ki": 8,
    "gyro_lpf_hz": 9,
    "dterm_lpf_hz": 10,
    "gyro_notch_hz": 11,
    "gyro_notch_bw": 12,
    "motor_deadband": 13,
    "safe_throttle_max": 14,
    "batt_arm_min_mv": 15,
    "batt_warn_mv": 16,
    "batt_crit_mv": 17,
    "adc_scale_mv": 18,
    "fs_hold_ms": 19,
    "fs_disarm_ms": 20,
    "trim_m1": 21,
    "trim_m2": 22,
    "trim_m3": 23,
    "trim_m4": 24,
}


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def decode_telem(pkt: bytes) -> dict:
    if len(pkt) != TELEM_BODY_LEN + 1:
        raise ValueError(f"Expected {TELEM_BODY_LEN + 1} bytes, got {len(pkt)}")
    body, rx_crc = pkt[:-1], pkt[-1]
    if crc8(body) != rx_crc:
        raise ValueError("CRC8 mismatch")
    fields = struct.unpack(TELEM_FMT, body)
    if fields[0] != TELEM_MAGIC:
        raise ValueError(f"Bad telemetry magic: 0x{fields[0]:02X}")
    return {
        "seq": fields[1],
        "roll_deg": fields[2] / 100.0,
        "pitch_deg": fields[3] / 100.0,
        "yaw_deg": fields[4] / 100.0,
        "m1": fields[5],
        "m2": fields[6],
        "m3": fields[7],
        "m4": fields[8],
        "batt_v": fields[9] / 1000.0,
        "rssi_dbm": fields[10],
        "state": STATE_NAMES.get(fields[11], str(fields[11])),
        "arm_flags": fields[12],
        "lq": fields[13],
        "loop_us": fields[14],
    }


def encode_param_cmd(cmd: int, param_id: int, value: float = 0.0) -> bytes:
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"Parameter value must be finite, got {value!r}")
    body = struct.pack(PARAM_FMT, PARAM_MAGIC, cmd, param_id, val)
    return body + bytes([crc8(body)])


def decode_param_reply(pkt: bytes) -> tuple[int, int, float]:
    if len(pkt) != PARAM_BODY_LEN + 1:
        raise ValueError(f"Expected {PARAM_BODY_LEN + 1} bytes, got {len(pkt)}")
    body, rx_crc = pkt[:-1], pkt[-1]
    if crc8(body) != rx_crc:
        raise ValueError("Param reply CRC8 mismatch")
    magic, cmd, param_id, val = struct.unpack(PARAM_FMT, body)
    if magic != PARAM_MAGIC:
        raise ValueError(f"Bad param magic: 0x{magic:02X}")
    return cmd, param_id, val


def resolve_param_id(name_or_id: str) -> int:
    key = name_or_id.strip().lower()
    if key in PARAM_IDS:
        return PARAM_IDS[key]
    try:
        pid = int(key)
    except ValueError as exc:
        raise ValueError(f"Unknown param '{name_or_id}' (use --list-params to view valid names)") from exc
    if not (0 <= pid < len(PARAM_IDS)):
        raise ValueError(f"Unknown param ID {pid} (valid range: 0..{len(PARAM_IDS) - 1})")
    return pid


def exchange_param_req(
    host: str,
    port: int,
    cmd: int,
    param_id: int,
    val: float = 0.0,
    timeout_s: float = 2.0,
) -> tuple[int, int, float]:
    """Send a param command and wait for a valid param reply, ignoring unrelated UDP frames."""
    pkt = encode_param_cmd(cmd, param_id, val)
    deadline = time.monotonic() + timeout_s
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.sendto(pkt, (host, port))
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"Timed out waiting for reply from {host}:{port}")
            sock.settimeout(remaining)
            try:
                reply, _ = sock.recvfrom(128)
            except socket.timeout as exc:
                raise TimeoutError(f"Timed out waiting for reply from {host}:{port}") from exc
            if len(reply) != PARAM_BODY_LEN + 1:
                continue
            try:
                return decode_param_reply(reply)
            except ValueError:
                continue


def send_param_req(
    host: str,
    port: int,
    cmd: int,
    param_id: int,
    val: float = 0.0,
    timeout_s: float = 2.0,
) -> None:
    try:
        rcmd, rpid, rval = exchange_param_req(host, port, cmd, param_id, val, timeout_s=timeout_s)
    except (TimeoutError, OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)

    if rcmd == PARAM_CMD_ACK:
        print(f"ACK param_id={rpid} value={rval:.4f}")
    else:
        print(f"ERR param_id={rpid} (check bounds or disarm before --set/--save)", file=sys.stderr)
        sys.exit(1)


def listen_loop(port: int, csv_path: str | None) -> None:
    csv_file = open(csv_path, "w", newline="", encoding="utf-8") if csv_path else None
    writer = None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", port))
            print(f"Listening for telemetry on UDP :{port} (Ctrl+C to stop)...")
            while True:
                raw, addr = sock.recvfrom(128)
                if len(raw) != TELEM_BODY_LEN + 1:
                    continue
                try:
                    row = decode_telem(raw)
                except ValueError:
                    continue
                row["ts"] = round(time.time(), 4)
                if csv_file and writer is None:
                    writer = csv.DictWriter(csv_file, fieldnames=list(row.keys()))
                    writer.writeheader()
                if writer:
                    writer.writerow(row)
                    csv_file.flush()
                print(
                    f"[{addr[0]}] {row['state']:8s} "
                    f"R:{row['roll_deg']:+6.2f} P:{row['pitch_deg']:+6.2f} Y:{row['yaw_deg']:+6.2f} | "
                    f"M:[{row['m1']:4d},{row['m2']:4d},{row['m3']:4d},{row['m4']:4d}] | "
                    f"Batt:{row['batt_v']:.2f}V LQ:{row['lq']:3d}% Loop:{row['loop_us']:3d}us "
                    f"Flags:0x{row['arm_flags']:02X}"
                )
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        if csv_file:
            csv_file.close()


def self_test() -> None:
    assert TELEM_BODY_LEN + 1 == 25, f"Expected 25, got {TELEM_BODY_LEN + 1}"
    assert PARAM_BODY_LEN + 1 == 8, f"Expected 8, got {PARAM_BODY_LEN + 1}"
    body = struct.pack(
        TELEM_FMT,
        TELEM_MAGIC, 7, 150, -225, 1800, 410, 420, 430, 440, 3820, -58, 1, 0, 98, 340
    )
    pkt = body + bytes([crc8(body)])
    d = decode_telem(pkt)
    assert d["state"] == "ARMED" and abs(d["roll_deg"] - 1.50) < 1e-6
    assert abs(d["batt_v"] - 3.82) < 1e-6 and d["loop_us"] == 340

    p = encode_param_cmd(PARAM_CMD_SET, PARAM_IDS["kp_rate"], 64.5)
    rcmd, rpid, rval = decode_param_reply(p)
    assert rcmd == PARAM_CMD_SET and rpid == 0 and abs(rval - 64.5) < 1e-5
    print("telemetry.py self-test PASSED!")


def main() -> None:
    ap = argparse.ArgumentParser(description="ESP8266 Mini-Drone Telemetry & Param CLI")
    ap.add_argument("--host", default="192.168.4.1", help="Drone IP address for param commands")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="UDP port (default: 14550)")
    ap.add_argument("--timeout", type=float, default=2.0, help="UDP reply timeout in seconds (default: 2.0)")
    ap.add_argument("--listen", action="store_true", help="Stream incoming UDP telemetry")
    ap.add_argument("--csv", default=None, help="Optional CSV file path when using --listen")
    ap.add_argument("--get", metavar="PARAM", help="Read parameter by name or ID")
    ap.add_argument("--set", nargs=2, metavar=("PARAM", "VAL"), help="Write parameter (disarmed only)")
    ap.add_argument("--save", action="store_true", help="Commit parameters to EEPROM (disarmed only)")
    ap.add_argument("--list-params", action="store_true", help="List tunable parameter names")
    ap.add_argument("--self-test", action="store_true", help="Run wire-format self-test")
    args = ap.parse_args()

    try:
        if args.self_test:
            self_test()
        elif args.list_params:
            for name, idx in PARAM_IDS.items():
                print(f"{idx:2d}: {name}")
        elif args.get:
            send_param_req(args.host, args.port, PARAM_CMD_GET, resolve_param_id(args.get), timeout_s=args.timeout)
        elif args.set:
            pid = resolve_param_id(args.set[0])
            val = float(args.set[1])
            if not math.isfinite(val):
                raise ValueError(f"Parameter value must be finite, got {args.set[1]!r}")
            send_param_req(args.host, args.port, PARAM_CMD_SET, pid, val, timeout_s=args.timeout)
        elif args.save:
            send_param_req(args.host, args.port, PARAM_CMD_SAVE, 0, 0.0, timeout_s=args.timeout)
        else:
            listen_loop(args.port, args.csv)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(2)


if __name__ == "__main__":
    main()
