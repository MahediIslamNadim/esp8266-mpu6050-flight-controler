"""Bench pre-flight thrust-to-weight (TWR), MOSFET thermal, and PWM checker
for brushed coreless 1S mini-drones driven by ESP8266 3.3V GPIO.
"""

from __future__ import annotations

import math
from typing import Dict


def evaluate_quad_twr(
    all_up_weight_g: float,
    single_motor_max_thrust_g: float,
    motor_count: int = 4,
) -> Dict[str, object]:
    """Compute quadcopter Thrust-to-Weight Ratio (TWR) and hover throttle estimate.

    Assumes thrust scales approximately quadratically with PWM duty for small
    brushed coreless prop combos: hover_throttle ~= sqrt(weight / total_thrust).
    """
    if all_up_weight_g <= 0:
        raise ValueError("all_up_weight_g must be positive.")
    if single_motor_max_thrust_g <= 0:
        raise ValueError("single_motor_max_thrust_g must be positive.")
    if motor_count <= 0:
        raise ValueError("motor_count must be positive.")

    total_thrust_g = single_motor_max_thrust_g * motor_count
    twr = total_thrust_g / all_up_weight_g
    if twr < 1.0:
        hover_throttle_pct = 100.0
        reserve_pct = 0.0
        verdict = "UNSAFE_CANNOT_LIFTOFF"
    else:
        hover_throttle_pct = round(math.sqrt(1.0 / twr) * 100.0, 1)
        reserve_pct = round(100.0 - hover_throttle_pct, 1)
        if twr < 1.5:
            verdict = "MARGINAL_LOW_AUTHORITY"
        elif twr < 2.2:
            verdict = "GOOD_INDOOR_STABLE"
        else:
            verdict = "AGILE_HIGH_RESERVE"

    return {
        "total_max_thrust_g": round(total_thrust_g, 1),
        "twr": round(twr, 2),
        "hover_throttle_pct": hover_throttle_pct,
        "control_reserve_pct": reserve_pct,
        "verdict": verdict,
    }


def evaluate_mosfet_stage(
    hover_current_a: float,
    stall_current_a: float,
    rds_on_ohm_at_3v3: float,
    pwm_freq_hz: float = 20_000.0,
    rise_fall_ns: float = 60.0,
    v_batt_v: float = 4.2,
    r_theta_ja_c_per_w: float = 250.0,
    ambient_c: float = 30.0,
    max_junction_c: float = 125.0,
) -> Dict[str, object]:
    """Estimate conduction + switching power loss and junction temperature for
    SOT-23 logic-level N-MOSFETs (e.g., SI2302 / AO3400) driven by 3.3V GPIO.
    """
    if hover_current_a < 0 or stall_current_a < 0 or rds_on_ohm_at_3v3 <= 0:
        raise ValueError("Currents must be non-negative and rds_on must be positive.")
    if pwm_freq_hz <= 0 or v_batt_v <= 0 or r_theta_ja_c_per_w <= 0:
        raise ValueError("pwm_freq_hz, v_batt_v, and r_theta_ja_c_per_w must be positive.")

    t_sw_s = (rise_fall_ns * 1e-9) * 2.0

    def _loss_w(current_a: float) -> float:
        p_cond = (current_a ** 2) * rds_on_ohm_at_3v3
        p_sw = 0.5 * v_batt_v * current_a * t_sw_s * pwm_freq_hz
        return p_cond + p_sw

    p_hover_w = _loss_w(hover_current_a)
    p_stall_w = _loss_w(stall_current_a)
    tj_hover_c = ambient_c + p_hover_w * r_theta_ja_c_per_w
    tj_stall_c = ambient_c + p_stall_w * r_theta_ja_c_per_w

    return {
        "hover_loss_mw": round(p_hover_w * 1000.0, 2),
        "stall_loss_mw": round(p_stall_w * 1000.0, 2),
        "tj_hover_c": round(tj_hover_c, 1),
        "tj_stall_c": round(tj_stall_c, 1),
        "hover_safe": tj_hover_c < max_junction_c,
        "stall_safe": tj_stall_c < max_junction_c,
    }


def evaluate_pwm_config(pwm_freq_hz: float, steps: int = 1024) -> Dict[str, object]:
    """Validate brushed motor PWM frequency against audible whine and resolution."""
    if pwm_freq_hz <= 0 or steps <= 1:
        raise ValueError("pwm_freq_hz must be positive and steps > 1.")
    bits = round(math.log2(steps), 2)
    audible_whine = pwm_freq_hz < 16_000.0
    excessive_switching = pwm_freq_hz > 40_000.0
    return {
        "pwm_freq_hz": pwm_freq_hz,
        "resolution_bits": bits,
        "audible_whine_risk": audible_whine,
        "excessive_switching_loss_risk": excessive_switching,
        "recommended": (not audible_whine) and (not excessive_switching) and bits >= 8.0,
    }
