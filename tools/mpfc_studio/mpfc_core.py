#!/usr/bin/env python3
"""Headless core of MPFC Studio (Windows ground-station for this firmware).

Only Python's standard library is used so the GUI can be shipped as a single
PyInstaller executable.  The wire format mirrors ``firmware/src/link/protocol.h``
and ``tools/telemetry.py`` exactly:

  * telemetry  : 25 bytes, "<BBhhhHHHHHbBBBH" + CRC-8, UDP :14550
  * parameters :  8 bytes, "<BBBf" + CRC-8, commands GET/SET/SAVE/ACK/ERR

The module deliberately contains no tkinter imports: every class here can be
used (and tested) without a display, which is what ``test_studio.py`` does.
"""

from __future__ import annotations

import glob
import json
import math
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Iterable, NamedTuple, Optional

VERSION = "1.0.0"
APP_NAME = "MPFC Studio"

TELEM_MAGIC = 0x5A
PARAM_MAGIC = 0x5B
DEFAULT_PORT = 14550
TELEM_FMT = "<BBhhhHHHHHbBBBH"
PARAM_FMT = "<BBBf"
TELEM_BODY_LEN = struct.calcsize(TELEM_FMT)   # 24
PARAM_BODY_LEN = struct.calcsize(PARAM_FMT)   # 7

PARAM_CMD_GET = 1
PARAM_CMD_SET = 2
PARAM_CMD_SAVE = 3
PARAM_CMD_ACK = 4
PARAM_CMD_ERR = 5

STATE_NAMES = {0: "DISARMED", 1: "ARMED", 2: "FAILSAFE"}
ARM_FLAGS = (
    (1 << 0, "NO LINK"),
    (1 << 1, "THROTTLE HIGH"),
    (1 << 2, "NOT LEVEL"),
    (1 << 3, "GYRO MOVING"),
    (1 << 4, "LOW BATT"),
    (1 << 5, "IMU FAULT"),
    (1 << 6, "ARM SWITCH LATCHED"),
    (1 << 7, "GYRO CALIBRATION REQUIRED"),
)

def _app_dir() -> Path:
    # PyInstaller puts the bundled script in a temp _MEIPASS directory; the
    # repository checkout must instead be located relative to the .exe.
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def _detect_repo_root() -> Path:
    start = _app_dir()
    for candidate in (start,) + tuple(start.parents)[:6]:
        if (candidate / "firmware" / "platformio.ini").is_file():
            return candidate
    return start.parents[2] if len(start.parents) > 2 else start


REPO_ROOT = _detect_repo_root()
FIRMWARE_DIR = REPO_ROOT / "firmware"
DEFAULT_FIRMWARE = FIRMWARE_DIR / ".pio" / "build" / "esp12e" / "firmware.bin"


def firmware_source(relpath: str) -> Path:
    """Path to a firmware source file, bundled copy preferred when frozen.

    PyInstaller single-file builds keep a read-only copy under
    sys._MEIPASS/firmware/src/... so the headless self-test and parameter
    catalogue work even when the .exe is run outside the repository.
    """
    meipass = getattr(sys, "_MEIPASS", None)
    if meipass:
        bundled = Path(meipass) / "firmware" / relpath
        if bundled.is_file():
            return bundled
    return FIRMWARE_DIR / relpath


# ---------------------------------------------------------------------------
# Wire protocol
# ---------------------------------------------------------------------------
def crc8(data: bytes) -> int:
    """CRC-8 / polynomial 0x31, matching mpfc_crc8() in protocol.cpp."""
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
        raise ValueError("Telemetry CRC8 mismatch")
    f = struct.unpack(TELEM_FMT, body)
    if f[0] != TELEM_MAGIC:
        raise ValueError(f"Bad telemetry magic: 0x{f[0]:02X}")
    return {
        "seq": f[1],
        "roll_deg": f[2] / 100.0,
        "pitch_deg": f[3] / 100.0,
        "yaw_deg": f[4] / 100.0,
        "m1": f[5], "m2": f[6], "m3": f[7], "m4": f[8],
        "batt_v": f[9] / 1000.0,
        "rssi_dbm": f[10],
        "state": STATE_NAMES.get(f[11], str(f[11])),
        "state_id": f[11],
        "arm_flags": f[12],
        "lq": f[13],
        "loop_us": f[14],
    }


def encode_param_cmd(cmd: int, param_id: int, value: float = 0.0) -> bytes:
    body = struct.pack(PARAM_FMT, PARAM_MAGIC, cmd, param_id, float(value))
    return body + bytes([crc8(body)])


def decode_param_reply(pkt: bytes) -> tuple:
    if len(pkt) != PARAM_BODY_LEN + 1:
        raise ValueError(f"Expected {PARAM_BODY_LEN + 1} bytes, got {len(pkt)}")
    body, rx_crc = pkt[:-1], pkt[-1]
    if crc8(body) != rx_crc:
        raise ValueError("Param reply CRC8 mismatch")
    magic, cmd, param_id, val = struct.unpack(PARAM_FMT, body)
    if magic != PARAM_MAGIC:
        raise ValueError(f"Bad param magic: 0x{magic:02X}")
    return cmd, param_id, val


def decode_arm_flags(mask: int) -> str:
    reasons = [name for bit, name in ARM_FLAGS if mask & bit]
    return ", ".join(reasons) if reasons else "READY"


# ---------------------------------------------------------------------------
# Parameter catalogue (bounds/defaults copied from firmware/src/config/params.cpp)
# ---------------------------------------------------------------------------
class ParamSpec(NamedTuple):
    pid: int
    name: str
    group: str
    label: str
    minimum: float
    maximum: float
    step: float
    default: float
    unit: str
    integer: bool
    hint: str


def _p(pid, name, group, label, lo, hi, step, default, unit="", integer=False, hint=""):
    return ParamSpec(pid, name, group, label, lo, hi, step, default, unit, integer, hint)


PARAMS: tuple = (
    _p(0, "kp_rate", "Rate PID", "Rate P (roll/pitch)", 0, 500, 1, 55, "",
       False, "Inner rate loop proportional gain; raise until oscillation, then back off ~15%."),
    _p(1, "ki_rate", "Rate PID", "Rate I (roll/pitch)", 0, 500, 1, 35, "",
       False, "Holds attitude against CG offset and motor deadband."),
    _p(2, "kd_rate", "Rate PID", "Rate D (roll/pitch)", 0, 50, 0.1, 1.2, "",
       False, "Damps overshoot; needs a clean (filtered) gyro signal."),
    _p(3, "kp_yaw", "Yaw & Angle", "Yaw rate P", 0, 500, 1, 80, "",
       False, "Yaw authority is weak on brushed quads; tune separately."),
    _p(4, "ki_yaw", "Yaw & Angle", "Yaw rate I", 0, 500, 1, 25, "",
       False, "Small I term for yaw hold."),
    _p(5, "kp_angle", "Yaw & Angle", "Angle P (SAFE)", 0.5, 20, 0.1, 4.5, "",
       False, "Outer self-level loop: converts angle error to rate setpoint."),
    _p(6, "max_angle_deg", "Yaw & Angle", "Max bank angle", 5, 60, 1, 30, "deg",
       False, "Stick-to-angle limit in SAFE/LAUNCH mode."),
    _p(7, "mah_kp", "Estimator", "Mahony Kp", 0, 10, 0.05, 0.6, "",
       False, "Accelerometer correction gain of the attitude estimator."),
    _p(8, "mah_ki", "Estimator", "Mahony Ki", 0, 2, 0.01, 0.02, "",
       False, "Gyro bias estimation gain; keep very small."),
    _p(9, "gyro_lpf_hz", "Filters", "Gyro LPF", 10, 500, 1, 80, "Hz",
       False, "PT1 low-pass on gyro; lower = cleaner but more phase lag."),
    _p(10, "dterm_lpf_hz", "Filters", "D-term LPF", 10, 300, 1, 45, "Hz",
       False, "PT1 low-pass on derivative of measurement."),
    _p(11, "gyro_notch_hz", "Filters", "Gyro notch centre", 0, 450, 1, 180, "Hz",
       False, "0 disables the notch; set to the frame/prop resonance."),
    _p(12, "gyro_notch_bw", "Filters", "Gyro notch width", 5, 200, 1, 40, "Hz",
       False, "Notch bandwidth; narrower notch = less phase lag."),
    _p(13, "motor_deadband", "Motors", "Motor deadband", 0, 150, 1, 55, "/1000",
       True, "Minimum duty that overcomes coreless motor static friction."),
    _p(14, "safe_throttle_max", "Motors", "SAFE throttle cap", 400, 1000, 1, 880, "/1000",
       True, "Throttle limit in SAFE/LAUNCH mode."),
    _p(15, "batt_arm_min_mv", "Battery", "Arm min voltage", 3000, 4200, 10, 3500, "mV",
       True, "Arming is blocked below this filtered pack voltage."),
    _p(16, "batt_warn_mv", "Battery", "Warn voltage", 2900, 4100, 10, 3400, "mV",
       True, "LED warning + pre-emptive throttle scaling."),
    _p(17, "batt_crit_mv", "Battery", "Critical voltage", 2800, 4000, 10, 3200, "mV",
       True, "Brownout protection threshold."),
    _p(18, "adc_scale_mv", "Battery", "ADC full scale", 3000, 6000, 10, 4200, "mV",
       True, "mV at ADC=1023 (4200 for NodeMCU+100k, 4300 for bare ESP-12E)."),
    _p(19, "fs_hold_ms", "Failsafe", "Failsafe hold", 50, 1000, 10, 200, "ms",
       True, "Hold last good throttle after link loss."),
    _p(20, "fs_disarm_ms", "Failsafe", "Failsafe disarm", 600, 5000, 10, 1500, "ms",
       True, "Must stay > 500 ms (auto-level stage of the ladder)."),
    _p(21, "trim_m1", "Trims", "Trim M1 (FR)", -100, 100, 1, 0, "/1000",
       True, "Per-motor duty trim, 0.1% units."),
    _p(22, "trim_m2", "Trims", "Trim M2 (RR)", -100, 100, 1, 0, "/1000",
       True, "Per-motor duty trim, 0.1% units."),
    _p(23, "trim_m3", "Trims", "Trim M3 (RL)", -100, 100, 1, 0, "/1000",
       True, "Per-motor duty trim, 0.1% units."),
    _p(24, "trim_m4", "Trims", "Trim M4 (FL)", -100, 100, 1, 0, "/1000",
       True, "Per-motor duty trim, 0.1% units."),
)

PARAM_BY_ID = {p.pid: p for p in PARAMS}
PARAM_BY_NAME = {p.name: p for p in PARAMS}
GROUPS = tuple(dict.fromkeys(p.group for p in PARAMS))


class ParamError(Exception):
    """A parameter transaction failed (timeout, ERR reply or invalid value)."""


def validate_value(spec: ParamSpec, value) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{spec.name}: '{value}' is not a number") from None
    if not math.isfinite(v) or v < spec.minimum or v > spec.maximum:
        raise ValueError(f"{spec.name}: must be {spec.minimum:g}..{spec.maximum:g} {spec.unit}")
    if spec.integer:
        if abs(v - round(v)) > 1e-6:
            raise ValueError(f"{spec.name}: whole numbers only")
        v = float(round(v))
    return v


def quantize(spec: ParamSpec, value: float) -> float:
    """Snap a slider value to the spec's resolution."""
    v = max(spec.minimum, min(spec.maximum, float(value)))
    steps = round((v - spec.minimum) / spec.step)
    return validate_value(spec, spec.minimum + steps * spec.step)


# ---------------------------------------------------------------------------
# OTA parameter client (disarmed-safe on the firmware side)
# ---------------------------------------------------------------------------
class ParamClient:
    """Synchronous UDP request/reply client; used from one worker thread only."""

    def __init__(self, host: str = "192.168.4.1", port: int = DEFAULT_PORT,
                 timeout: float = 0.6, retries: int = 2):
        self.host = host
        self.port = int(port)
        self.timeout = timeout
        self.retries = retries

    def transaction(self, cmd: int, param_id: int = 0, value: float = 0.0) -> float:
        pkt = encode_param_cmd(cmd, param_id, value)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("0.0.0.0", 0))  # reply comes back to this ephemeral port
            sock.settimeout(self.timeout)
            for attempt in range(self.retries + 1):
                sock.sendto(pkt, (self.host, self.port))
                while True:
                    try:
                        raw, addr = sock.recvfrom(64)
                    except socket.timeout:
                        break  # retry
                    try:
                        rcmd, rpid, rval = decode_param_reply(raw)
                    except ValueError:
                        continue  # ignore unrelated / corrupt UDP traffic
                    if rpid != param_id:
                        continue
                    if rcmd == PARAM_CMD_ACK:
                        return rval
                    if rcmd == PARAM_CMD_ERR:
                        raise ParamError(self._err_text(cmd, param_id))
        raise ParamError(
            f"No reply from {self.host}:{self.port} (connect to SoftAP 'MPFC-DRONE', "
            f"check WiFi channel 1 and that telemetry is enabled)"
        )

    @staticmethod
    def _err_text(cmd: int, param_id: int) -> str:
        if cmd == PARAM_CMD_SAVE:
            return "SAVE rejected: DISARM the drone before writing EEPROM"
        name = PARAM_BY_ID.get(param_id)
        label = name.name if name else f"id {param_id}"
        return f"SET rejected for {label}: DISARM the drone; also check bounds and parameter ID"

    def get(self, spec: ParamSpec) -> float:
        return self.transaction(PARAM_CMD_GET, spec.pid)

    def set(self, spec: ParamSpec, value) -> float:
        return self.transaction(PARAM_CMD_SET, spec.pid, validate_value(spec, value))

    def save(self) -> float:
        return self.transaction(PARAM_CMD_SAVE, 0, 0.0)


# ---------------------------------------------------------------------------
# Telemetry receiver
# ---------------------------------------------------------------------------
class TelemetryReceiver(threading.Thread):
    """Binds UDP :port and pushes decoded telemetry to a callback."""

    def __init__(self, port: int = DEFAULT_PORT, on_packet: Optional[Callable] = None,
                 on_error: Optional[Callable] = None):
        super().__init__(daemon=True, name="mpfc-telem-rx")
        self.port = int(port)
        self.on_packet = on_packet
        self.on_error = on_error
        self._stop_evt = threading.Event()
        self.packet_count = 0
        self.bad_count = 0

    def stop(self, timeout: float = 1.0):
        self._stop_evt.set()
        if self.is_alive():
            self.join(timeout)

    def run(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("0.0.0.0", self.port))
            sock.settimeout(0.2)
        except OSError as exc:
            if self.on_error:
                self.on_error(f"Cannot listen on UDP :{self.port} - {exc}")
            return
        with sock:
            while not self._stop_evt.is_set():
                try:
                    raw, addr = sock.recvfrom(128)
                except socket.timeout:
                    continue
                except OSError:
                    break
                try:
                    row = decode_telem(raw)
                except ValueError:
                    self.bad_count += 1
                    continue
                row["ts"] = time.time()
                row["src"] = addr[0]
                self.packet_count += 1
                if self.on_packet:
                    self.on_packet(row)


# ---------------------------------------------------------------------------
# Flashing (esptool / PlatformIO discovery + process runner)
# ---------------------------------------------------------------------------
def list_serial_ports() -> list:
    """Return [(device, description), ...] with no hard dependency on pyserial."""
    ports = []
    try:
        from serial.tools import list_ports as lp  # optional, nicer descriptions
        for p in lp.comports():
            ports.append((p.device, (p.description or p.hwid or "Serial device").strip()))
    except Exception:
        pass
    if not ports and sys.platform == "win32":
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    name, value, _ = winreg.EnumValue(key, i)
                except OSError:
                    break
                ports.append((value, name))
                i += 1
            winreg.CloseKey(key)
        except Exception:
            pass
    if not ports and sys.platform != "win32":
        for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyS*", "/dev/serial/by-id/*"):
            for dev in glob.glob(pattern):
                ports.append((dev, "Serial device"))
    seen, out = set(), []
    for dev, desc in ports:
        if dev not in seen:
            seen.add(dev)
            out.append((dev, desc))
    return out


def find_platformio() -> Optional[list]:
    for exe in ("pio", "platformio"):
        found = shutil.which(exe)
        if found:
            return [found]
    home = Path.home()
    for rel in (".platformio/penv/Scripts/pio.exe", ".platformio/penv/bin/pio"):
        p = home / rel
        if p.exists():
            return [str(p)]
    return None


def python_interpreter() -> Optional[str]:
    """Python usable for running esptool.py (the frozen .exe is not Python)."""
    if not getattr(sys, "frozen", False):
        return sys.executable
    for exe in ("python", "python3", "py"):
        found = shutil.which(exe)
        if found:
            return found
    return None


def find_esptool() -> Optional[list]:
    """Return the argv prefix for esptool, or None if neither esptool nor PIO exists."""
    py = python_interpreter()
    if not getattr(sys, "frozen", False):
        try:
            import importlib.util
            if importlib.util.find_spec("esptool") is not None and py:
                return [py, "-m", "esptool"]
        except Exception:
            pass
    for exe in ("esptool", "esptool.exe", "esptool.py"):
        found = shutil.which(exe)
        if found:
            return [found]
    home = Path.home()
    if py:
        p = home / ".platformio/packages/tool-esptoolpy/esptool.py"
        if p.exists():
            # PlatformIO ships esptool.py in its tool package; use it directly.
            return [py, str(p)]
    return None


def validate_firmware(path) -> tuple:
    """Return (path, size) or raise ValueError."""
    p = Path(path)
    if not p.is_file():
        raise ValueError(f"Firmware image not found: {p}")
    size = p.stat().st_size
    if size < 4096 or size > 4 * 1024 * 1024:
        raise ValueError(f"Unexpected image size {size} bytes (expected a 4 MB ESP8266 .bin)")
    return p, size


def build_esptool_command(tool, port, baud=460800, extra=()):
    return list(tool) + ["--chip", "esp8266", "--port", str(port),
                         "--baud", str(baud), *extra]


def build_flash_commands(tool, port, firmware, baud=460800, flash_size="4MB",
                         erase=False, after="hard_reset"):
    validate_firmware(firmware)
    cmd = build_esptool_command(tool, port, baud)
    commands = []
    if erase:
        commands.append(cmd + ["erase_flash"])
    commands.append(cmd + ["write_flash", "--flash_mode", "dout",
                           "--flash_size", str(flash_size),
                           "--after", after, "0x00000", str(firmware)])
    return commands


def build_info_command(tool, port, baud=115200):
    return build_esptool_command(tool, port, baud, ["flash_id"])


def build_project_command(pio, env="esp12e"):
    return list(pio) + ["run", "-d", str(FIRMWARE_DIR), "-e", env]


def parse_progress(line: str) -> Optional[float]:
    """Extract esptool's '(NN %)' write percentage from a log line."""
    m = re.search(r"\((\d{1,3})\s*%\)", line)
    if m:
        return float(m.group(1))
    return None


def run_commands(commands: Iterable[list], on_output: Optional[Callable] = None,
                 on_progress: Optional[Callable] = None,
                 cancel: Optional[Callable] = None) -> bool:
    """Run command vectors sequentially, streaming stdout/stderr to on_output."""
    creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if sys.platform == "win32" else 0
    startupinfo = None
    if sys.platform == "win32":
        startupinfo = subprocess.STARTUPINFO()
        startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    for cmd in commands:
        if on_output:
            on_output("$ " + " ".join(f'"{c}"' if " " in c else c for c in cmd))
        if cancel and cancel():
            if on_output:
                on_output("Cancelled.")
            return False
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, errors="replace", bufsize=1,
                                   creationflags=creationflags, startupinfo=startupinfo)
        except OSError as exc:
            if on_output:
                on_output(f"ERROR: cannot start {cmd[0]}: {exc}")
            return False
        with proc.stdout:
            for line in proc.stdout:
                line = line.rstrip("\r\n")
                if on_output:
                    on_output(line)
                if on_progress:
                    pct = parse_progress(line)
                    if pct is not None:
                        on_progress(pct)
                if cancel and cancel():
                    proc.terminate()
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                    if on_output:
                        on_output("Cancelled by user.")
                    return False
        if proc.wait() != 0:
            if on_output:
                on_output(f"FAILED: exit code {proc.returncode}")
            return False
    return True


# ---------------------------------------------------------------------------
# Profiles & settings
# ---------------------------------------------------------------------------
PROFILE_VERSION = 1


def save_profile(path, values: dict) -> None:
    data = {
        "app": APP_NAME,
        "version": PROFILE_VERSION,
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "params": {p.name: validate_value(p, values[p.name])
                   for p in PARAMS if p.name in values},
    }
    Path(path).write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def load_profile(path) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "params" not in data:
        raise ValueError("Not an MPFC Studio profile (missing 'params')")
    raw = data["params"]
    if not isinstance(raw, dict):
        raise ValueError("Malformed profile: 'params' must be an object")
    unknown = sorted(set(raw) - set(PARAM_BY_NAME))
    if unknown:
        raise ValueError("Unknown parameter(s) in profile: " + ", ".join(unknown))
    return {name: validate_value(PARAM_BY_NAME[name], val) for name, val in raw.items()}


def defaults_dict() -> dict:
    return {p.name: p.default for p in PARAMS}


def settings_path() -> Path:
    override = os.environ.get("MPFC_STUDIO_SETTINGS")
    if override:
        return Path(override)
    base = os.environ.get("APPDATA") or (Path.home() / ".config")
    return Path(base) / "MPFCStudio" / "settings.json"


DEFAULT_SETTINGS = {
    "host": "192.168.4.1",
    "param_port": DEFAULT_PORT,
    "telem_port": DEFAULT_PORT,
    "com_port": "",
    "baud": 460800,
    "firmware": str(DEFAULT_FIRMWARE),
    "erase_flash": False,
}


def load_settings() -> dict:
    out = dict(DEFAULT_SETTINGS)
    try:
        out.update(json.loads(settings_path().read_text(encoding="utf-8")))
    except Exception:
        pass
    return out


def save_settings(settings: dict) -> None:
    try:
        p = settings_path()
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(settings, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    except OSError:
        pass


# ---------------------------------------------------------------------------
# Built-in firmware simulator (Demo Mode / integration tests)
# ---------------------------------------------------------------------------
class DemoFirmware(threading.Thread):
    """Small UDP stand-in for the flight controller: params + 20 Hz telemetry."""

    def __init__(self, param_port: int = DEFAULT_PORT, telem_port: int = 14551,
                 host: str = "127.0.0.1", state_id: int = 0,
                 on_error: Optional[Callable] = None):
        super().__init__(daemon=True, name="mpfc-demo-fw")
        self.param_port = int(param_port)
        self.telem_port = int(telem_port)
        self.host = host
        self.state_id = state_id
        self.on_error = on_error
        self.error = None
        self.values = defaults_dict()
        self.saved = False
        self._stop_evt = threading.Event()

    def stop(self, timeout: float = 1.0):
        self._stop_evt.set()
        if self.is_alive():
            self.join(timeout)

    def _handle(self, data: bytes, addr):
        try:
            cmd, pid, val = decode_param_reply(data)  # request has the same layout
        except ValueError:
            return
        if cmd not in (PARAM_CMD_GET, PARAM_CMD_SET, PARAM_CMD_SAVE):
            return
        spec = PARAM_BY_ID.get(pid)
        ok, reply_val = False, 0.0
        if cmd == PARAM_CMD_SAVE:
            ok = self.state_id == 0
            self.saved = ok
            reply_val = 1.0 if ok else 0.0
        elif spec:
            if cmd == PARAM_CMD_GET:
                ok, reply_val = True, self.values[spec.name]
            else:
                try:
                    value = validate_value(spec, val)
                    if self.state_id != 0:
                        ok = False  # match firmware: SET is disarmed-only too
                    else:
                        self.values[spec.name] = value
                        ok, reply_val = True, value
                except ValueError:
                    ok = False
        if ok:
            body = struct.pack(PARAM_FMT, PARAM_MAGIC, PARAM_CMD_ACK, pid, reply_val)
        else:
            body = struct.pack(PARAM_FMT, PARAM_MAGIC, PARAM_CMD_ERR, pid, 0.0)
        self.psock.sendto(body + bytes([crc8(body)]), addr)

    def run(self):
        self.psock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.psock.bind((self.host, self.param_port))
        except OSError as exc:
            self.error = f"cannot bind {self.host}:{self.param_port} - {exc}"
            self.psock.close()
            if self.on_error:
                self.on_error(self.error)
            return
        self.psock.settimeout(0.02)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        seq, t0 = 0, time.monotonic()
        next_telem = t0
        with self.psock, tx:
            while not self._stop_evt.is_set():
                try:
                    data, addr = self.psock.recvfrom(64)
                    self._handle(data, addr)
                except socket.timeout:
                    pass
                except OSError:
                    break
                now = time.monotonic()
                if now >= next_telem:
                    next_telem = now + 0.05
                    t = now - t0
                    duty = 120 + int(60 * math.sin(t * 1.3))
                    body = struct.pack(
                        TELEM_FMT, TELEM_MAGIC, seq & 0xFF,
                        int(700 * math.sin(t * 0.9)), int(500 * math.sin(t * 0.7 + 1)),
                        int(100 * math.sin(t * 0.2)),
                        duty, max(0, duty - 15), max(0, duty + 10), max(0, duty + 5),
                        3900 - int(40 * t) % 100, -48, self.state_id, 0, 96, 340,
                    )
                    try:
                        tx.sendto(body + bytes([crc8(body)]), (self.host, self.telem_port))
                    except OSError:
                        pass  # no listener yet (Windows WSAECONNRESET), keep serving
                    seq += 1


def self_test() -> None:
    """Fast structural/wire checks; the UDP integration tests live in test_studio.py."""
    assert struct.calcsize(TELEM_FMT) + 1 == 25
    assert struct.calcsize(PARAM_FMT) + 1 == 8
    assert sorted(PARAM_BY_ID) == list(range(25))
    assert len(PARAM_BY_NAME) == len(PARAMS)
    for p in PARAMS:
        assert p.minimum <= p.default <= p.maximum, p.name
        assert validate_value(p, p.default) == p.default
    body = struct.pack(TELEM_FMT, TELEM_MAGIC, 7, 150, -225, 1800,
                       410, 420, 430, 440, 3820, -58, 1, 0, 98, 340)
    d = decode_telem(body + bytes([crc8(body)]))
    assert d["state"] == "ARMED" and abs(d["roll_deg"] - 1.5) < 1e-6
    assert abs(d["batt_v"] - 3.82) < 1e-6 and d["loop_us"] == 340
    assert decode_arm_flags(0) == "READY" and "LOW BATT" in decode_arm_flags(1 << 4)
    assert decode_param_reply(encode_param_cmd(PARAM_CMD_SET, 0, 64.5)) == (PARAM_CMD_SET, 0, 64.5)
    bad = bytearray(body + bytes([crc8(body)]))
    bad[-1] ^= 0x01
    try:
        decode_telem(bytes(bad))
        raise AssertionError("CRC check did not reject a corrupt packet")
    except ValueError:
        pass
    assert parse_progress("Writing at 0x00010000... (42 %)") == 42.0
    assert parse_progress("Connecting...") is None
