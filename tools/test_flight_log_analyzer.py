"""Unit tests for tools/flight_log_analyzer.py."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from flight_log_analyzer import analyze_flight_csv_text, main  # noqa: E402

HEADER = "seq,roll_deg,pitch_deg,yaw_deg,m1,m2,m3,m4,batt_v,rssi_dbm,state,arm_flags,lq,loop_us,ts\n"


class TestFlightLogAnalyzer(unittest.TestCase):
    def test_clean_flight_passes_and_handles_seq_wrap(self) -> None:
        csv_text = HEADER + "\n".join(
            [
                "254,1.2,-0.8,10.0,0,0,0,0,4.10,-48,DISARMED,4,100,420,1000.0",
                "255,2.0,-1.5,11.0,450,455,448,452,3.95,-50,ARMED,0,99,450,1001.0",
                "0,1.5,-1.0,12.0,460,462,458,461,3.90,-52,ARMED,0,98,460,1002.0",
                "1,0.5,-0.5,12.5,0,0,0,0,3.98,-49,DISARMED,0,100,410,1003.0",
            ]
        )
        report = analyze_flight_csv_text(csv_text)
        self.assertEqual(report.verdict, "PASS")
        self.assertEqual(report.total_packets, 4)
        self.assertEqual(report.dropped_packets, 0)
        self.assertEqual(report.packet_loss_percent, 0.0)
        self.assertAlmostEqual(report.duration_seconds, 3.0, places=3)
        self.assertAlmostEqual(report.armed_seconds, 2.0, places=3)
        self.assertEqual(report.arm_block_counts.get("NOT LEVEL"), 1)
        self.assertAlmostEqual(report.batt_sag_v, 0.20, places=2)

    def test_detects_packet_loss_failsafe_critical_batt_and_imbalance(self) -> None:
        csv_text = HEADER + "\n".join(
            [
                "10,2.0,1.0,0.0,500,500,700,990,3.70,-60,ARMED,0,90,480,10.0",
                "15,50.0,-3.0,0.0,520,510,720,995,3.15,-85,FAILSAFE,17,40,2450,11.0",
                "bad,row,missing,columns",
            ]
        )
        report = analyze_flight_csv_text(csv_text, loop_budget_us=2000)
        self.assertEqual(report.verdict, "FAIL")
        self.assertEqual(report.total_packets, 2)
        self.assertEqual(report.malformed_rows, 1)
        self.assertEqual(report.dropped_packets, 4)  # seq 11, 12, 13, 14
        self.assertEqual(report.failsafe_events, 1)
        self.assertEqual(report.loop_overruns, 1)
        self.assertEqual(report.motor_saturation_samples, 1)
        self.assertGreater(report.motor_imbalance_delta, 400.0)
        # arm_flags=17 => bit 0 (NO LINK) + bit 4 (LOW BATT)
        self.assertEqual(report.arm_block_counts.get("NO LINK"), 1)
        self.assertEqual(report.arm_block_counts.get("LOW BATT"), 1)

    def test_empty_log_returns_no_data(self) -> None:
        report = analyze_flight_csv_text(HEADER)
        self.assertEqual(report.verdict, "NO_DATA")
        self.assertEqual(report.total_packets, 0)

    def test_invalid_thresholds_raise(self) -> None:
        with self.assertRaises(ValueError):
            analyze_flight_csv_text(HEADER, loop_budget_us=0)
        with self.assertRaises(ValueError):
            analyze_flight_csv_text(HEADER, batt_crit_v=3.6, batt_warn_v=3.5)

    def test_cli_json_and_missing_file_exit_code(self) -> None:
        csv_text = HEADER + "1,0.0,0.0,0.0,400,400,400,400,3.90,-50,ARMED,0,100,400,1.0\n"
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "flight.csv"
            csv_path.write_text(csv_text, encoding="utf-8")
            self.assertEqual(main([str(csv_path), "--json"]), 0)
            self.assertEqual(main([str(Path(tmpdir) / "missing.csv")]), 2)


if __name__ == "__main__":
    unittest.main()
