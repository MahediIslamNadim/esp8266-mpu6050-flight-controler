#!/usr/bin/env python3
"""Headless test suite for MPFC Studio: wire compatibility, firmware bounds,
flashing command builder/process runner, profiles and full UDP integration
against the built-in simulated firmware.

    python3 tools/mpfc_studio/mpfc_studio.py --self-test
    python3 -m unittest discover -s tools/mpfc_studio -v
"""

from __future__ import annotations

import os
import re
import socket
import struct
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpfc_core as core  # noqa: E402

# The CLI is the source of truth for the wire format; the studio must agree.
sys.path.insert(0, str(core.REPO_ROOT / "tools"))
import telemetry as wire  # noqa: E402


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class TestWireCompatibility(unittest.TestCase):
    def test_param_catalogue_matches_cli(self):
        self.assertEqual({p.name: p.pid for p in core.PARAMS}, wire.PARAM_IDS)
        self.assertEqual(len(core.PARAM_BY_ID), 25)

    def test_crc8_agrees(self):
        for data in (b"", b"\x5b\x02\x00", bytes(range(32)), b"\xa5" * 21):
            self.assertEqual(core.crc8(data), wire.crc8(data))

    def test_param_frame_cross_decode(self):
        ours = core.encode_param_cmd(core.PARAM_CMD_SET, 0, 64.5)
        theirs = wire.encode_param_cmd(wire.PARAM_CMD_SET, 0, 64.5)
        self.assertEqual(ours, theirs)
        self.assertEqual(core.decode_param_reply(theirs), wire.decode_param_reply(ours))
        self.assertEqual(core.decode_param_reply(ours)[0], core.PARAM_CMD_SET)

    def test_telemetry_frame_cross_decode(self):
        body = struct.pack(core.TELEM_FMT, core.TELEM_MAGIC, 7, 150, -225, 1800,
                           410, 420, 430, 440, 3820, -58, 1, 0, 98, 340)
        pkt = body + bytes([wire.crc8(body)])
        ours = core.decode_telem(pkt)
        theirs = wire.decode_telem(pkt)
        for key in ("seq", "roll_deg", "pitch_deg", "yaw_deg", "m1", "m2", "m3", "m4",
                    "batt_v", "rssi_dbm", "state", "arm_flags", "lq", "loop_us"):
            self.assertEqual(ours[key], theirs[key])
        self.assertEqual(ours["state_id"], 1)

    def test_bad_crc_and_length_rejected(self):
        pkt = core.encode_param_cmd(core.PARAM_CMD_GET, 3)
        with self.assertRaises(ValueError):
            core.decode_param_reply(pkt[:-1])
        with self.assertRaises(ValueError):
            core.decode_param_reply(pkt[:-1] + bytes([pkt[-1] ^ 1]))
        with self.assertRaises(ValueError):
            core.decode_telem(pkt)

    def test_arm_flags(self):
        self.assertEqual(core.decode_arm_flags(0), "READY")
        self.assertIn("ARM SWITCH LATCHED", core.decode_arm_flags(1 << 6))
        self.assertIn("CALIBRATION REQUIRED", core.decode_arm_flags(1 << 7))
        self.assertEqual(len(core.ARM_FLAGS), 8)


class TestFirmwareBounds(unittest.TestCase):
    def test_bounds_match_params_cpp(self):
        text = core.firmware_source("src/config/params.cpp").read_text(encoding="utf-8")
        body = text.split("bool params_set_by_id")[1]
        checked = 0
        for block in re.split(r"\n\s*case ", body)[1:]:
            enum = block.split(":", 1)[0].strip()
            m = re.search(r"clamp_check\(val,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f", block)
            if not m:  # case fall-through (trims) / default
                continue
            name = enum.replace("PARAM_", "").lower()
            spec = core.PARAM_BY_NAME.get(name)
            if spec is None:
                continue
            self.assertAlmostEqual(spec.minimum, float(m.group(1)), msg=name)
            self.assertAlmostEqual(spec.maximum, float(m.group(2)), msg=name)
            checked += 1
        self.assertGreaterEqual(checked, 21)

    def test_defaults_match_params_cpp(self):
        text = core.firmware_source("src/config/params.cpp").read_text(encoding="utf-8")
        for spec in core.PARAMS:
            field = {"motor_deadband": "motor_deadband",
                     "safe_throttle_max": "safe_throttle_max",
                     "batt_arm_min_mv": "batt_arm_min_mv",
                     "batt_warn_mv": "batt_warn_mv",
                     "batt_crit_mv": "batt_crit_mv",
                     "adc_scale_mv": "adc_scale_mv",
                     "fs_hold_ms": "fs_hold_ms",
                     "fs_disarm_ms": "fs_disarm_ms"}.get(spec.name)
            pattern = rf"g_params\.{re.escape(field or spec.name)}\s*=\s*([\d.]+)f?;"
            m = re.search(pattern, text)
            if m:
                self.assertAlmostEqual(spec.default, float(m.group(1)), places=3,
                                       msg=spec.name)

    def test_validation(self):
        p = core.PARAM_BY_NAME["kp_rate"]
        self.assertEqual(core.validate_value(p, "72.5"), 72.5)
        for bad in (-1, 501, float("nan"), "abc"):
            with self.assertRaises(ValueError):
                core.validate_value(p, bad)
        self.assertEqual(core.quantize(p, 72.44), 72.0)
        with self.assertRaises(ValueError):
            core.validate_value(core.PARAM_BY_NAME["motor_deadband"], 55.5)


class TestFlashCommands(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.bin = Path(self.tmp.name) / "firmware.bin"
        self.bin.write_bytes(b"\xe9" * 200000)
        self.tool = [sys.executable, "-m", "esptool"]

    def tearDown(self):
        self.tmp.cleanup()

    def test_info_command(self):
        cmd = core.build_info_command(self.tool, "COM7", 115200)
        self.assertEqual(cmd[-1], "flash_id")
        self.assertIn("--chip", cmd)
        self.assertIn("esp8266", cmd)
        self.assertIn("COM7", cmd)

    def test_write_and_erase_commands(self):
        cmds = core.build_flash_commands(self.tool, "COM3", self.bin, baud=460800,
                                         erase=True, after="hard_reset")
        self.assertEqual(len(cmds), 2)
        self.assertEqual(cmds[0][-1], "erase_flash")
        write = cmds[1]
        self.assertEqual(write[write.index("write_flash") + 1:],
                         ["--flash_mode", "dout", "--flash_size", "4MB",
                          "--after", "hard_reset", "0x00000", str(self.bin)])
        self.assertIn("460800", write)

    def test_bad_image(self):
        with self.assertRaises(ValueError):
            core.build_flash_commands(self.tool, "COM3", self.tmp.name + "/missing.bin")
        small = Path(self.tmp.name) / "small.bin"
        small.write_bytes(b"x")
        with self.assertRaises(ValueError):
            core.build_flash_commands(self.tool, "COM3", small)

    def test_process_runner_streams_output_and_progress(self):
        lines, progress = [], []
        code = "print('Connecting...'); print('Writing at 0x00008000... (50 %)')"
        ok = core.run_commands([[sys.executable, "-c", code]],
                               on_output=lines.append, on_progress=progress.append)
        self.assertTrue(ok)
        self.assertEqual(progress, [50.0])
        self.assertTrue(any("50 %" in line for line in lines))
        self.assertTrue(lines[0].startswith("$ "))

    def test_process_runner_failure_and_cancel(self):
        self.assertFalse(core.run_commands([[sys.executable, "-c", "raise SystemExit(3)"]]))
        self.assertFalse(core.run_commands([[sys.executable, "-c", "print('hi')"]],
                                           cancel=lambda: True))
        self.assertEqual(core.parse_progress("Writing at 0x00010000... (100 %)"), 100.0)


class TestProfiles(unittest.TestCase):
    def test_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "tune.json"
            core.save_profile(p, core.defaults_dict())
            loaded = core.load_profile(p)
            self.assertEqual(loaded, core.defaults_dict())
            data = p.read_text(encoding="utf-8")
            self.assertIn(core.APP_NAME, data)
            self.assertIn("kp_rate", data)

    def test_rejects_unknown_and_out_of_range(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "bad.json"
            p.write_text('{"params": {"not_a_param": 1}}', encoding="utf-8")
            with self.assertRaises(ValueError):
                core.load_profile(p)
            p.write_text('{"params": {"kp_rate": 9999}}', encoding="utf-8")
            with self.assertRaises(ValueError):
                core.load_profile(p)
            p.write_text('{"hello": 1}', encoding="utf-8")
            with self.assertRaises(ValueError):
                core.load_profile(p)

    def test_settings_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            os.environ["MPFC_STUDIO_SETTINGS"] = str(Path(d) / "cfg/settings.json")
            try:
                st = core.load_settings()
                self.assertEqual(st["host"], "192.168.4.1")
                st["com_port"] = "COM12"
                core.save_settings(st)
                self.assertEqual(core.load_settings()["com_port"], "COM12")
            finally:
                os.environ.pop("MPFC_STUDIO_SETTINGS", None)


class TestUdpIntegration(unittest.TestCase):
    def test_demo_firmware_params_and_telemetry(self):
        param_port, telem_port = free_port(), free_port()
        while telem_port == param_port:
            telem_port = free_port()
        fw = core.DemoFirmware(param_port=param_port, telem_port=telem_port)
        packets = []
        errors = []
        rx = core.TelemetryReceiver(telem_port, on_packet=packets.append,
                                    on_error=errors.append)
        fw.start()
        rx.start()
        try:
            deadline = time.time() + 3
            while len(packets) < 3 and time.time() < deadline:
                time.sleep(0.02)
            self.assertFalse(errors, errors)
            self.assertGreaterEqual(len(packets), 3)
            row = packets[-1]
            self.assertEqual(row["state"], "DISARMED")
            self.assertIn("roll_deg", row) and self.assertGreater(row["batt_v"], 3.5)
            self.assertEqual(row["lq"], 96)

            client = core.ParamClient("127.0.0.1", param_port, timeout=0.5)
            self.assertEqual(client.get(core.PARAM_BY_NAME["kp_rate"]), 55.0)
            self.assertEqual(client.set(core.PARAM_BY_NAME["kp_rate"], 61.0), 61.0)
            self.assertEqual(client.get(core.PARAM_BY_NAME["kp_rate"]), 61.0)
            with self.assertRaises(core.ParamError):
                client.transaction(core.PARAM_CMD_SET, 0, 900.0)  # firmware-side ERR
            self.assertEqual(client.save(), 1.0)
            self.assertTrue(fw.saved)
        finally:
            rx.stop()
            fw.stop()

    def test_set_and_save_rejected_while_armed(self):
        param_port, telem_port = free_port(), free_port()
        fw = core.DemoFirmware(param_port=param_port, telem_port=telem_port, state_id=1)
        fw.start()
        try:
            client = core.ParamClient("127.0.0.1", param_port, timeout=0.5)
            with self.assertRaises(core.ParamError) as ctx:
                client.save()
            self.assertIn("DISARM", str(ctx.exception))
            self.assertFalse(fw.saved)
            with self.assertRaises(core.ParamError) as ctx:
                client.set(core.PARAM_BY_NAME["kp_rate"], 61.0)
            self.assertIn("DISARM", str(ctx.exception))
            self.assertEqual(fw.values["kp_rate"], 55.0)
        finally:
            fw.stop()

    def test_unreachable_host_times_out(self):
        client = core.ParamClient("127.0.0.1", free_port(), timeout=0.05, retries=0)
        with self.assertRaises(core.ParamError):
            client.get(core.PARAM_BY_NAME["ki_rate"])


def run_self_tests() -> int:
    core.self_test()
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if result.wasSuccessful():
        print(f"\n{core.APP_NAME} {core.VERSION} self-test PASSED! "
              f"({result.testsRun} tests)")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(run_self_tests())
