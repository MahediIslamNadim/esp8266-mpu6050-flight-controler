"""Unit tests for tools/profile_auditor.py."""

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import profile_auditor as pa


class TestProfileAuditor(unittest.TestCase):
    def test_safe_maiden_defaults_pass_cleanly(self) -> None:
        res = pa.audit_profile({"params": pa.SAFE_MAIDEN_DEFAULTS})
        self.assertTrue(res.passed)
        self.assertEqual(res.checked_params, 25)
        self.assertEqual(res.errors, ())
        self.assertEqual(res.warnings, ())

    def test_rejects_nan_inf_bool_and_out_of_bounds(self) -> None:
        bad = dict(pa.SAFE_MAIDEN_DEFAULTS)
        bad["kp_rate"] = float("nan")
        bad["kd_rate"] = float("inf")
        bad["motor_deadband"] = True
        bad["trim_m1"] = 150
        res = pa.audit_profile(bad)
        self.assertFalse(res.passed)
        self.assertGreaterEqual(len(res.errors), 4)

    def test_detects_battery_and_failsafe_invariant_violations(self) -> None:
        bad = dict(pa.SAFE_MAIDEN_DEFAULTS)
        bad["batt_crit_mv"] = 3500
        bad["batt_warn_mv"] = 3450
        bad["fs_hold_ms"] = 2000
        bad["fs_disarm_ms"] = 1500
        res = pa.audit_profile(bad)
        self.assertFalse(res.passed)
        self.assertTrue(any("Battery invariant" in e for e in res.errors))
        self.assertTrue(any("Failsafe invariant" in e for e in res.errors))

    def test_detects_notch_violation_and_high_d_ratio_warning(self) -> None:
        prof = dict(pa.SAFE_MAIDEN_DEFAULTS)
        prof["gyro_notch_hz"] = 100.0
        prof["gyro_notch_bw"] = 120.0
        prof["kd_rate"] = 0.05  # > 0.15 * 0.22
        res = pa.audit_profile(prof)
        self.assertFalse(res.passed)
        self.assertTrue(any("Notch invariant" in e for e in res.errors))
        self.assertTrue(any("High D/P ratio" in w for w in res.warnings))

    def test_diff_profiles_computes_deltas_and_percent(self) -> None:
        target = dict(pa.SAFE_MAIDEN_DEFAULTS)
        target["kp_rate"] = 0.33
        target["trim_m2"] = -15
        changes = pa.diff_profiles(pa.SAFE_MAIDEN_DEFAULTS, target)
        by_param = {c["param"]: c for c in changes}
        self.assertEqual(len(changes), 2)
        self.assertAlmostEqual(by_param["kp_rate"]["delta"], 0.11, places=5)
        self.assertAlmostEqual(by_param["kp_rate"]["pct_change"], 50.0, places=2)
        self.assertEqual(by_param["trim_m2"]["delta"], -15)

    def test_calc_adc_scale_mv_safe_and_saturating(self) -> None:
        safe = pa.calc_adc_scale_mv(330000.0, 100000.0, adc_vref_v=1.0)
        self.assertEqual(safe["adc_scale_mv"], 4300)
        self.assertTrue(safe["safe_for_1s_lipo"])

        sat = pa.calc_adc_scale_mv(220000.0, 100000.0, adc_vref_v=1.0)
        self.assertEqual(sat["adc_scale_mv"], 3200)
        self.assertFalse(sat["safe_for_1s_lipo"])

    def test_calibrate_adc_scale_from_multimeter(self) -> None:
        cal = pa.calibrate_adc_scale_from_multimeter(4150.0, 4020.0, 4300)
        self.assertEqual(cal, 4439)
        with self.assertRaises(ValueError):
            pa.calibrate_adc_scale_from_multimeter(0.0, 4000.0, 4300)

    def test_cli_emit_and_audit(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = pa.main(["--emit-safe-defaults"])
        self.assertEqual(rc, 0)
        emitted = buf.getvalue()

        with tempfile.NamedTemporaryFile("w", encoding="utf-8", delete=False) as tmp:
            tmp.write(emitted)
            tmp_path = tmp.name

        try:
            buf2 = io.StringIO()
            with redirect_stdout(buf2):
                rc2 = pa.main(["--audit", tmp_path])
            self.assertEqual(rc2, 0)
            out = json.loads(buf2.getvalue())
            self.assertTrue(out["passed"])
            self.assertEqual(out["checked_params"], 25)
        finally:
            Path(tmp_path).unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()
