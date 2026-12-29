"""Unit and loopback UDP tests for tools/telemetry.py."""

import socket
import struct
import threading
import unittest

import telemetry


class TestTelemetryValidation(unittest.TestCase):
    def test_resolve_param_id_valid_and_invalid(self) -> None:
        self.assertEqual(telemetry.resolve_param_id("kp_rate"), 0)
        self.assertEqual(telemetry.resolve_param_id(" 24 "), 24)
        with self.assertRaises(ValueError):
            telemetry.resolve_param_id("not_a_param")
        with self.assertRaises(ValueError):
            telemetry.resolve_param_id("999")

    def test_encode_param_cmd_rejects_non_finite(self) -> None:
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.assertRaises(ValueError):
                telemetry.encode_param_cmd(telemetry.PARAM_CMD_SET, 0, bad)

    def test_exchange_skips_interleaved_telemetry_packets(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        port = server.getsockname()[1]

        def responder() -> None:
            try:
                server.settimeout(2.0)
                _, client_addr = server.recvfrom(64)
                # Send an unrelated 25-byte telemetry packet first
                telem_body = struct.pack(
                    telemetry.TELEM_FMT,
                    telemetry.TELEM_MAGIC, 1, 0, 0, 0, 0, 0, 0, 0, 3900, -50, 0, 0, 100, 200,
                )
                server.sendto(telem_body + bytes([telemetry.crc8(telem_body)]), client_addr)
                # Then send the real 8-byte param ACK
                ack = telemetry.encode_param_cmd(telemetry.PARAM_CMD_ACK, 0, 62.5)
                server.sendto(ack, client_addr)
            finally:
                server.close()

        t = threading.Thread(target=responder, daemon=True)
        t.start()
        cmd, pid, val = telemetry.exchange_param_req(
            "127.0.0.1", port, telemetry.PARAM_CMD_GET, 0, timeout_s=1.5
        )
        t.join(timeout=2.0)
        self.assertEqual(cmd, telemetry.PARAM_CMD_ACK)
        self.assertEqual(pid, 0)
        self.assertAlmostEqual(val, 62.5, places=4)

    def test_exchange_times_out_cleanly(self) -> None:
        silent = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        silent.bind(("127.0.0.1", 0))
        port = silent.getsockname()[1]
        try:
            with self.assertRaises(TimeoutError):
                telemetry.exchange_param_req("127.0.0.1", port, telemetry.PARAM_CMD_GET, 0, timeout_s=0.15)
        finally:
            silent.close()


if __name__ == "__main__":
    unittest.main()
