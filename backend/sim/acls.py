"""
VRODH // Phase 6 Automatic Carrier Landing System (ACLS)
Implements two switchable flight-control modes sharing identical inner/outer PID gains:
  - BASE : Naive calm-water 3.5-deg inertial glideslope tracking
  - COMP : Intercept-Time Predictive Deck-Motion Compensation (DMC) with
           stern-ramp clearance safety floor
"""

import math
from typing import Any, Dict

from carrier_deck import CarrierDeck, DEG_TO_RAD, KTS_TO_MS


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class AclsController:
    """Cascaded PID ACLS outer loop with toggleable predictive Deck-Motion Compensation."""

    def __init__(self, mode: str = "BASE"):
        self.mode = "COMP" if mode.upper() == "COMP" else "BASE"
        self.prev_lat = 0.0
        self.sink_int = 0.0
        self.z_comp_filtered = 0.0
        self.has_prev = False

    def set_mode(self, mode: str) -> None:
        self.mode = "COMP" if mode.upper() == "COMP" else "BASE"

    def reset(self, initial_lat_m: float = 0.0) -> None:
        self.prev_lat = float(initial_lat_m)
        self.sink_int = 0.0
        self.z_comp_filtered = 0.0
        self.has_prev = False

    def compute(self, curr: Dict[str, Any], deck: CarrierDeck, dt: float) -> Dict[str, float]:
        """Compute (pitch_cmd_deg, roll_cmd_deg, throttle_cmd) plus live DMC diagnostics."""
        lat = float(curr["lat_offset_m"])
        lat_vel = (lat - self.prev_lat) / dt if self.has_prev else 0.0
        self.prev_lat = lat
        self.has_prev = True

        v_closing = max(25.0, float(curr["groundspeed_kts"]) * KTS_TO_MS - deck.ship_speed_ms)
        dist_td = max(0.0, float(curr["dist_to_td_m"]))
        t_now = float(curr["t"])

        t_go_td = dist_td / v_closing
        t_td_est = t_now + t_go_td

        dist_ramp = max(0.0, dist_td - deck.ideal_td_distance_m)
        t_ramp_est = t_now + dist_ramp / v_closing

        pred_td_offset_m, pred_td_vz_ms = deck.td_motion_at(t_td_est)
        pred_ramp_offset_m, _ = deck.ramp_motion_at(t_ramp_est)

        if self.mode == "COMP":
            # Smoothly blend in deck-motion compensation between 11.0 s and 5.5 s to TD
            blend = _clamp((11.0 - t_go_td) / 5.5, 0.0, 1.0)

            # Aim for predicted touchdown deck elevation (+0.35 m centers between Wire #2 & #3)
            target_z = pred_td_offset_m + 0.35

            # Stern-ramp safety floor before crossing the ramp: prevent chasing a falling deck into the stern
            if dist_td > (deck.ideal_td_distance_m - 6.0):
                target_z = max(target_z, pred_ramp_offset_m - 1.25)

            raw_z_comp = blend * _clamp(target_z, -2.8, 3.4)
        else:
            raw_z_comp = 0.0

        # First-order smoothing prevents step transients on mode toggles
        alpha_lpf = min(1.0, dt / 0.35)
        self.z_comp_filtered += (raw_z_comp - self.z_comp_filtered) * alpha_lpf

        # Controlled ablation: identical glideslope/airspeed/lineup PID law for both modes
        eff_gs_dev_m = float(curr["gs_dev_m"]) - self.z_comp_filtered
        nominal_sink_ms = -(v_closing * math.tan(deck.glideslope_deg * DEG_TO_RAD))
        desired_sink_ms = _clamp(nominal_sink_ms - 0.55 * eff_gs_dev_m, -6.0, 1.0)

        sink_err = desired_sink_ms - float(curr["sink_rate_ms"])
        self.sink_int = _clamp(self.sink_int + sink_err * dt, -3.0, 3.0)
        pitch_cmd_deg = 6.5 + 1.05 * sink_err + 0.45 * self.sink_int

        throttle_cmd = 0.22 + 0.022 * (150.0 - float(curr["ias_kts"])) - 0.008 * eff_gs_dev_m
        throttle_cmd = _clamp(throttle_cmd, 0.02, 0.70)

        roll_cmd_deg = _clamp(-0.50 * lat - 1.8 * lat_vel, -18.0, 18.0)

        return {
            "pitch_cmd_deg": pitch_cmd_deg,
            "roll_cmd_deg": roll_cmd_deg,
            "throttle_cmd": throttle_cmd,
            "z_comp_m": round(self.z_comp_filtered, 3),
            "t_go_td_s": round(t_go_td, 2),
            "pred_td_offset_m": round(pred_td_offset_m, 3),
            "pred_td_vz_ms": round(pred_td_vz_ms, 3),
            "pred_ramp_offset_m": round(pred_ramp_offset_m, 3),
        }