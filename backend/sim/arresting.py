"""
VRODH // Tailhook, Ramp Clearance & Arresting Wire Physics Engine
Evaluates every 60 Hz tick against the moving angled deck to detect:
  - Hook-to-ramp clearance (cm precision) & Ramp Strike
  - Relative touchdown sink rate (accounting for carrier deck heave velocity)
  - Arresting Wire 1, 2, 3, or 4 trap + cable deceleration rollout
  - Bolter (missed all 4 wires), Hard Landing (gear overload), Wave-Off, Water Impact
"""

from dataclasses import dataclass
from typing import Dict, Optional
import numpy as np

from carrier_deck import CarrierDeck, MS_TO_KTS


@dataclass
class RecoveryResult:
    status: str = "APPROACH"  # APPROACH, TRAPPED, BOLTER, RAMP_STRIKE, HARD_LANDING, WAVE_OFF, WATER_IMPACT
    wire_caught: Optional[int] = None  # 1, 2, 3, or 4
    ramp_clearance_m: Optional[float] = None
    touchdown_s_m: Optional[float] = None
    touchdown_lat_m: Optional[float] = None
    touchdown_sink_rel_ms: Optional[float] = None
    touchdown_ias_kts: Optional[float] = None
    touchdown_aoa_deg: Optional[float] = None
    deck_vz_at_td_ms: Optional[float] = None
    runout_distance_m: float = 0.0
    is_terminal: bool = False

    def to_dict(self) -> Dict:
        return {
            "status": self.status,
            "wire_caught": self.wire_caught,
            "ramp_clearance_m": None if self.ramp_clearance_m is None else round(self.ramp_clearance_m, 3),
            "touchdown_s_m": None if self.touchdown_s_m is None else round(self.touchdown_s_m, 2),
            "touchdown_lat_m": None if self.touchdown_lat_m is None else round(self.touchdown_lat_m, 2),
            "touchdown_sink_rel_ms": None
            if self.touchdown_sink_rel_ms is None
            else round(self.touchdown_sink_rel_ms, 2),
            "touchdown_ias_kts": None if self.touchdown_ias_kts is None else round(self.touchdown_ias_kts, 1),
            "touchdown_aoa_deg": None if self.touchdown_aoa_deg is None else round(self.touchdown_aoa_deg, 2),
            "deck_vz_at_td_ms": None if self.deck_vz_at_td_ms is None else round(self.deck_vz_at_td_ms, 2),
            "runout_distance_m": round(self.runout_distance_m, 2),
            "is_terminal": self.is_terminal,
        }


class ArrestingEngine:
    """Tracks tailhook crossing, deck contact, wire snag, and cable rollout."""

    MAX_GEAR_SINK_MS = 7.2          # Structural limit (~23.6 ft/s naval carrier gear limit)
    WIRE_CATCH_HALF_ZONE_M = 2.6    # Longitudinal capture window when hook drags across cable
    ARREST_DECEL_MS2 = 28.0         # ~2.85 G hydraulic arresting gear deceleration

    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.result = RecoveryResult()
        self.prev_hook_s: Optional[float] = None
        self.prev_hook_h: Optional[float] = None
        self.touched_deck = False
        self.rollout_s = 0.0
        self.rollout_lat = 0.0
        self.rollout_speed_rel = 0.0

    def update(self, ac_state: Dict, deck: CarrierDeck, dt: float) -> RecoveryResult:
        """Evaluate current tick; handles both live approach detection and arrested cable rollout."""
        t = ac_state["t"]
        hook_s = ac_state["hook_s_m"]
        hook_lat = ac_state["hook_lat_m"]
        hook_h = ac_state["hook_height_m"]
        gear_s = ac_state["gear_s_m"]
        gear_h = ac_state["gear_height_m"]
        alt_msl = ac_state["alt_msl_m"]

        # If already trapped, simulate hydraulic wire arrestment down to full stop
        if self.result.status == "TRAPPED" and not self.result.is_terminal:
            step_dist = self.rollout_speed_rel * dt
            self.rollout_s += step_dist
            self.result.runout_distance_m += step_dist
            self.rollout_speed_rel = max(0.0, self.rollout_speed_rel - self.ARREST_DECEL_MS2 * dt)
            if self.rollout_speed_rel <= 0.25:
                self.result.is_terminal = True
            return self.result

        if self.result.is_terminal:
            return self.result

        half_deck = deck.strip_width_m / 2.0
        on_deck_lat = abs(hook_lat) <= half_deck

        # 1. Ramp-Crossing Clearance Check (linear interpolation right at s = 0.0)
        if self.prev_hook_s is not None and self.prev_hook_s < 0.0 <= hook_s and abs(hook_lat) <= (half_deck + 3.0):
            frac = (0.0 - self.prev_hook_s) / max(1e-6, hook_s - self.prev_hook_s)
            clearance = self.prev_hook_h + frac * (hook_h - self.prev_hook_h)
            self.result.ramp_clearance_m = clearance
            if clearance <= 0.0:
                self.result.status = "RAMP_STRIKE"
                self.result.is_terminal = True
                return self.result

        # Direct impact into stern face below deck level
        if -5.0 <= gear_s <= 2.0 and abs(hook_lat) <= half_deck and gear_h <= -0.4:
            self.result.ramp_clearance_m = min(hook_h, gear_h)
            self.result.status = "RAMP_STRIKE"
            self.result.is_terminal = True
            return self.result

        # 2. Water Impact Check (outside carrier footprint)
        if alt_msl <= 1.2 and not (0.0 <= gear_s <= deck.strip_length_m and on_deck_lat):
            self.result.status = "WATER_IMPACT"
            self.result.is_terminal = True
            return self.result

        # 3. Deck Touchdown & Relative Sink Rate Check
        over_strip = 0.0 <= gear_s <= deck.strip_length_m and on_deck_lat
        if over_strip and (gear_h <= 0.15 or hook_h <= 0.20):
            if not self.touched_deck:
                self.touched_deck = True
                td_vel_world = deck.point_velocity_world(
                    deck._strip_point_body(max(0.0, gear_s), hook_lat), t
                )
                deck_vz_up = float(-td_vel_world[2])
                ac_sink_down = float(-ac_state["sink_rate_ms"])  # positive when descending
                rel_sink = max(0.0, ac_sink_down + deck_vz_up)

                self.result.touchdown_s_m = gear_s
                self.result.touchdown_lat_m = hook_lat
                self.result.touchdown_sink_rel_ms = rel_sink
                self.result.touchdown_ias_kts = ac_state["ias_kts"]
                self.result.touchdown_aoa_deg = ac_state["aoa_deg"]
                self.result.deck_vz_at_td_ms = deck_vz_up

                if rel_sink > self.MAX_GEAR_SINK_MS:
                    self.result.status = "HARD_LANDING"
                    self.result.is_terminal = True
                    return self.result

        # 4. Arresting Wire Snag Check (hook scraping deck within +/-11m of centerline)
        if over_strip and hook_h <= 0.35 and abs(hook_lat) <= deck.wire_half_width_m:
            for idx, wire_s in enumerate(deck.wire_distances_m, start=1):
                crossed_wire = (
                    self.prev_hook_s is not None and self.prev_hook_s <= wire_s <= hook_s
                )
                near_wire = abs(hook_s - wire_s) <= self.WIRE_CATCH_HALF_ZONE_M
                if crossed_wire or near_wire:
                    self.result.status = "TRAPPED"
                    self.result.wire_caught = idx
                    if self.result.touchdown_s_m is None:
                        self.result.touchdown_s_m = hook_s
                        self.result.touchdown_lat_m = hook_lat
                        self.result.touchdown_ias_kts = ac_state["ias_kts"]
                        self.result.touchdown_aoa_deg = ac_state["aoa_deg"]
                        self.result.touchdown_sink_rel_ms = max(0.0, -ac_state["sink_rate_ms"])
                    # Closing speed along deck at engagement
                    v_ac_horiz = float(np.hypot(ac_state["vel_ned"][0], ac_state["vel_ned"][1]))
                    self.rollout_speed_rel = max(25.0, v_ac_horiz - deck.ship_speed_ms)
                    self.rollout_s = wire_s
                    self.rollout_lat = hook_lat
                    return self.result

        # 5. Bolter vs. Wave-Off Check once past Wire #4 (82 m)
        if self.touched_deck and hook_s > (deck.wire_distances_m[-1] + 8.0):
            self.result.status = "BOLTER"
            self.result.is_terminal = True
            return self.result

        if (not self.touched_deck) and gear_s > (deck.wire_distances_m[-1] + 25.0):
            self.result.status = "WAVE_OFF"
            self.result.is_terminal = True
            return self.result

        self.prev_hook_s = hook_s
        self.prev_hook_h = hook_h
        return self.result