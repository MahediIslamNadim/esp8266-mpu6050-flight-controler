import unittest

from tools.bench_thrust_and_mosfet_checker import (
    evaluate_mosfet_stage,
    evaluate_pwm_config,
    evaluate_quad_twr,
)


class TestBenchThrustAndMosfetChecker(unittest.TestCase):
    def test_quad_twr_good_indoor_build(self):
        res = evaluate_quad_twr(all_up_weight_g=55.0, single_motor_max_thrust_g=30.0)
        self.assertEqual(res["total_max_thrust_g"], 120.0)
        self.assertEqual(res["twr"], 2.18)
        self.assertEqual(res["verdict"], "GOOD_INDOOR_STABLE")
        self.assertLess(res["hover_throttle_pct"], 70.0)

    def test_quad_twr_underpowered_cannot_liftoff(self):
        res = evaluate_quad_twr(all_up_weight_g=90.0, single_motor_max_thrust_g=20.0)
        self.assertEqual(res["verdict"], "UNSAFE_CANNOT_LIFTOFF")
        self.assertEqual(res["control_reserve_pct"], 0.0)

    def test_mosfet_stage_si2302_safe_at_hover_warns_at_high_rds_stall(self):
        safe = evaluate_mosfet_stage(
            hover_current_a=1.2,
            stall_current_a=2.5,
            rds_on_ohm_at_3v3=0.065,
            pwm_freq_hz=20_000.0,
        )
        self.assertTrue(safe["hover_safe"])
        self.assertLess(safe["tj_hover_c"], 65.0)

        hot = evaluate_mosfet_stage(
            hover_current_a=1.5,
            stall_current_a=2.8,
            rds_on_ohm_at_3v3=0.45,
            r_theta_ja_c_per_w=250.0,
        )
        self.assertFalse(hot["hover_safe"])
        self.assertFalse(hot["stall_safe"])

    def test_pwm_config_flags_audible_whine(self):
        low = evaluate_pwm_config(pwm_freq_hz=1_000.0, steps=1024)
        self.assertTrue(low["audible_whine_risk"])
        self.assertFalse(low["recommended"])

        good = evaluate_pwm_config(pwm_freq_hz=20_000.0, steps=1024)
        self.assertFalse(good["audible_whine_risk"])
        self.assertTrue(good["recommended"])
        self.assertEqual(good["resolution_bits"], 10.0)


if __name__ == "__main__":
    unittest.main()
