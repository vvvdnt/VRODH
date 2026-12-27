"""
VRODH // 6-DOF Naval Fighter Wrapper & Keyboard Fly-By-Wire (FBW)
Wraps JSBSim's F-16 6-DOF aerodynamic engine with:
  - Clean 3/4-mile carrier glideslope spawner (NED world coordinates)
  - PI+D attitude-hold Control Augmentation System for smooth keyboard flight
  - Inertially stabilized IFLOLS ("Meatball") optical glideslope error & linear beam deviation
  - Exact 3D pilot-eye, main landing gear, and tailhook-tip geometry
  - Arrested wire rollout deck-lock motion
"""

import math
from typing import Dict, Tuple
import jsbsim
import numpy as np

from carrier_deck import CarrierDeck, DEG_TO_RAD, KTS_TO_MS, MS_TO_KTS, RAD_TO_DEG

FT_TO_M = 0.3048
M_TO_FT = 1.0 / FT_TO_M


def _euler_ac_to_ned(phi: float, theta: float, psi: float) -> np.ndarray:
    """Aircraft body-to-World NED 3-2-1 rotation matrix."""
    c_phi, s_phi = math.cos(phi), math.sin(phi)
    c_th, s_th = math.cos(theta), math.sin(theta)
    c_psi, s_psi = math.cos(psi), math.sin(psi)

    r_x = np.array([[1.0, 0.0, 0.0], [0.0, c_phi, -s_phi], [0.0, s_phi, c_phi]])
    r_y = np.array([[c_th, 0.0, s_th], [0.0, 1.0, 0.0], [-s_th, 0.0, c_th]])
    r_z = np.array([[c_psi, -s_psi, 0.0], [s_psi, c_psi, 0.0], [0.0, 0.0, 1.0]])
    return r_z @ r_y @ r_x


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class NavalFighter:
    """6-DOF carrier approach fighter with PI+D Fly-By-Wire attitude-hold augmentation."""

    def __init__(self, dt: float = 1.0 / 60.0):
        self.dt = dt
        self.fdm = jsbsim.FGFDMExec(jsbsim.get_default_root_dir())
        self.fdm.set_debug_level(0)

        if not self.fdm.load_model("f16"):
            raise RuntimeError("Failed to load JSBSim 'f16' aerodynamic model.")

        # Aircraft body-frame geometry offsets from CG (meters, +X nose, +Y right, +Z down)
        self.eye_offset_body = np.array([3.6, 0.0, -0.85], dtype=float)
        self.gear_offset_body = np.array([-0.7, 0.0, 2.05], dtype=float)
        self.hook_offset_body = np.array([-4.5, 0.0, 2.65], dtype=float)
        # Exact vertical eye-over-hook separation at ~6-7 deg approach pitch
        self.hook_to_eye_m = 4.35

        # World NED position & velocity state
        self.pos_ned = np.zeros(3, dtype=float)
        self.vel_ned = np.zeros(3, dtype=float)
        self.sim_time = 0.0

        # Fly-By-Wire pilot targets & pitch integrator (eliminates steady-state pitch droop)
        self.target_pitch_deg = 6.0
        self.target_roll_deg = 0.0
        self.throttle_cmd = 0.22
        self.pitch_int = 0.0

        # Attitude mirrors (used during arrested wire rollout)
        self.rollout_pitch_deg = 0.0
        self.rollout_roll_deg = 0.0
        self.rollout_heading_deg = 0.0
        self.is_arrested = False

    def reset_on_approach(
        self,
        deck: CarrierDeck,
        distance_from_td_m: float = 1150.0,
        init_ias_kts: float = 150.0,
    ) -> None:
        """
        Spawn aircraft dead-center on the 3/4-mile inertially stabilized 3.5-deg glideslope,
        aligned with the angled deck and trimmed for carrier landing configuration.
        """
        self.fdm.reset_to_initial_conditions(0)
        self.fdm.set_dt(self.dt)

        # Compute calm-water mean touchdown point in World NED at t = 0
        td_body = deck.td_point_body
        td_world_mean = np.array([td_body[0], td_body[1], -deck.deck_height_m], dtype=float)
        ca = math.cos(deck.angled_deck_rad)
        sa = math.sin(deck.angled_deck_rad)
        strip_fwd_world = np.array([ca, sa, 0.0], dtype=float)

        # Place CG so pilot eye starts dead-center on the 3.5-deg optical glideslope
        gs_rad = deck.glideslope_deg * DEG_TO_RAD
        eye_height_above_td = distance_from_td_m * math.tan(gs_rad) + self.hook_to_eye_m
        spawn_alt_m = deck.deck_height_m + eye_height_above_td - 1.22

        self.pos_ned = np.array(
            [
                td_world_mean[0] - distance_from_td_m * strip_fwd_world[0],
                td_world_mean[1] - distance_from_td_m * strip_fwd_world[1],
                -spawn_alt_m,
            ],
            dtype=float,
        )

        # Compute exact initial crab heading & earth-relative glide angle for the moving carrier
        v_gnd_kts = max(85.0, init_ias_kts - deck.natural_wind_kts)
        v_gnd_ms = v_gnd_kts * KTS_TO_MS
        v_closing_ms = max(25.0, v_gnd_ms - deck.ship_speed_ms)

        v_track_n = deck.ship_speed_ms + v_closing_ms * ca
        v_track_e = v_closing_ms * sa
        init_heading_deg = math.atan2(v_track_e, v_track_n) * RAD_TO_DEG
        if init_heading_deg < 0.0:
            init_heading_deg += 360.0

        ship_sink_ms = v_closing_ms * math.tan(gs_rad)
        init_gamma_deg = -math.atan2(ship_sink_ms, v_gnd_ms) * RAD_TO_DEG

        # Initialize JSBSim cleanly: alpha first, gamma second
        self.fdm["ic/h-sl-ft"] = spawn_alt_m * M_TO_FT
        self.fdm["ic/vc-kts"] = v_gnd_kts
        self.fdm["ic/psi-true-deg"] = init_heading_deg
        self.fdm["ic/phi-deg"] = 0.0
        self.fdm["ic/alpha-deg"] = 9.5
        self.fdm["ic/gamma-deg"] = init_gamma_deg

        self.fdm.run_ic()

        # Apply natural headwind blowing from North toward South (-North in NED)
        self.fdm["atmosphere/wind-north-fps"] = -deck.natural_wind_ms * M_TO_FT
        self.fdm["atmosphere/wind-east-fps"] = 0.0
        self.fdm["atmosphere/wind-down-fps"] = 0.0

        # Carrier landing configuration: engine live, gear down, airbrake & flaps deployed
        self.fdm["propulsion/set-running"] = -1
        self.fdm["gear/gear-cmd-norm"] = 1.0
        self.fdm["fcs/speedbrake-cmd-norm"] = 1.0
        self.fdm["fcs/flap-cmd-norm"] = 1.0

        self.throttle_cmd = 0.22
        self.target_pitch_deg = init_gamma_deg + 9.5
        self.target_roll_deg = 0.0
        self.pitch_int = 1.8  # Pre-load trim bias so nose doesn't dip at T=0
        self.fdm["fcs/throttle-cmd-norm"] = self.throttle_cmd

        self.sim_time = 0.0
        self.is_arrested = False
        self.rollout_heading_deg = init_heading_deg
        self._sync_velocity_from_fdm()

    def _sync_velocity_from_fdm(self) -> None:
        self.vel_ned = np.array(
            [
                self.fdm["velocities/v-north-fps"] * FT_TO_M,
                self.fdm["velocities/v-east-fps"] * FT_TO_M,
                self.fdm["velocities/v-down-fps"] * FT_TO_M,
            ],
            dtype=float,
        )

    def step(
        self,
        deck: CarrierDeck,
        pitch_input: float = 0.0,
        roll_input: float = 0.0,
        throttle_delta: float = 0.0,
        mil_power: bool = False,
        override_pitch_deg: float | None = None,
        override_roll_deg: float | None = None,
        override_throttle: float | None = None,
    ) -> Dict:
        """
        Advance aircraft 6-DOF physics by one dt tick.
        pitch_input: -1 (nose down / W) to +1 (nose up / S)
        roll_input : -1 (left / A) to +1 (right / D)
        throttle_delta: -1 (Ctrl) to +1 (Shift)
        """
        # 1. Update pilot FBW targets (or accept direct ACLS autopilot targets)
        if override_pitch_deg is not None:
            self.target_pitch_deg = _clamp(override_pitch_deg, -10.0, 18.0)
        else:
            self.target_pitch_deg = _clamp(
                self.target_pitch_deg + pitch_input * 9.0 * self.dt, -10.0, 18.0
            )

        if override_roll_deg is not None:
            self.target_roll_deg = _clamp(override_roll_deg, -30.0, 30.0)
        else:
            if abs(roll_input) > 1e-3:
                self.target_roll_deg = _clamp(
                    self.target_roll_deg + roll_input * 28.0 * self.dt, -30.0, 30.0
                )
            elif abs(self.target_roll_deg) < 1.5:
                self.target_roll_deg *= 0.92

        if override_throttle is not None:
            self.throttle_cmd = _clamp(override_throttle, 0.0, 1.0)
        elif mil_power:
            self.throttle_cmd = 1.0
        else:
            self.throttle_cmd = _clamp(
                self.throttle_cmd + throttle_delta * 0.40 * self.dt, 0.0, 1.0
            )

        # 2. Inner Fly-By-Wire PI+D Control Augmentation Loop
        phi_deg = self.fdm["attitude/phi-deg"]
        theta_deg = self.fdm["attitude/theta-deg"]
        p_deg_s = self.fdm["velocities/p-rad_sec"] * RAD_TO_DEG
        q_deg_s = self.fdm["velocities/q-rad_sec"] * RAD_TO_DEG
        aoa_deg = self.fdm["aero/alpha-deg"]

        # AoA stall guard above 14.5 deg
        effective_target_pitch = self.target_pitch_deg
        if aoa_deg > 14.5:
            effective_target_pitch = min(effective_target_pitch, theta_deg - (aoa_deg - 14.5) * 0.8)

        # PI+D pitch hold: tracks target_pitch_deg cleanly with zero steady-state droop
        pitch_err = effective_target_pitch - theta_deg
        self.pitch_int = _clamp(self.pitch_int + pitch_err * self.dt, -8.0, 8.0)
        elev_cmd = _clamp(-(0.13 * pitch_err + 0.14 * self.pitch_int - 0.042 * q_deg_s), -1.0, 1.0)

        # Roll PD hold
        roll_err = self.target_roll_deg - phi_deg
        ail_cmd = _clamp(0.05 * roll_err - 0.016 * p_deg_s, -1.0, 1.0)

        self.fdm["fcs/elevator-cmd-norm"] = elev_cmd
        self.fdm["fcs/aileron-cmd-norm"] = ail_cmd
        self.fdm["fcs/rudder-cmd-norm"] = 0.0
        self.fdm["fcs/throttle-cmd-norm"] = self.throttle_cmd
        self.fdm["fcs/speedbrake-cmd-norm"] = 1.0

        # Keep headwind synced to deck WOD
        self.fdm["atmosphere/wind-north-fps"] = -deck.natural_wind_ms * M_TO_FT

        # 3. Step JSBSim 6-DOF engine
        self.fdm.run()
        self.sim_time += self.dt

        # 4. Integrate local NED horizontal position & sync altitude from JSBSim
        self._sync_velocity_from_fdm()
        self.pos_ned[0] += self.vel_ned[0] * self.dt
        self.pos_ned[1] += self.vel_ned[1] * self.dt
        self.pos_ned[2] = -(self.fdm["position/h-sl-ft"] * FT_TO_M)

        self.rollout_pitch_deg = float(self.fdm["attitude/theta-deg"])
        self.rollout_roll_deg = float(self.fdm["attitude/phi-deg"])
        self.rollout_heading_deg = float(self.fdm["attitude/psi-deg"])

        return self.get_state(deck)

    def step_arrested(
        self,
        deck: CarrierDeck,
        rollout_s_m: float,
        rollout_lat_m: float,
        rollout_speed_rel_ms: float,
    ) -> Dict:
        """Keep aircraft locked smoothly onto the pitching deck during wire cable rollout."""
        self.is_arrested = True
        self.sim_time += self.dt

        cg_body = deck._strip_point_body(rollout_s_m, rollout_lat_m, z_above_deck=2.05)
        self.pos_ned = deck.body_to_world(cg_body, self.sim_time)

        m = deck.motion_at(self.sim_time)
        self.rollout_pitch_deg += (m["pitch_deg"] - self.rollout_pitch_deg) * min(1.0, 5.0 * self.dt)
        self.rollout_roll_deg += (m["roll_deg"] - self.rollout_roll_deg) * min(1.0, 5.0 * self.dt)

        ca = math.cos(deck.angled_deck_rad)
        sa = math.sin(deck.angled_deck_rad)
        self.vel_ned = np.array(
            [deck.ship_speed_ms + rollout_speed_rel_ms * ca, rollout_speed_rel_ms * sa, 0.0],
            dtype=float,
        )
        return self.get_state(deck, arrested_rel_speed_ms=rollout_speed_rel_ms)

    def world_points(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return exact World NED coordinates for (pilot_eye, main_gear, tailhook_tip)."""
        if self.is_arrested:
            phi = self.rollout_roll_deg * DEG_TO_RAD
            theta = self.rollout_pitch_deg * DEG_TO_RAD
            psi = self.rollout_heading_deg * DEG_TO_RAD
        else:
            phi = self.fdm["attitude/phi-rad"]
            theta = self.fdm["attitude/theta-rad"]
            psi = self.fdm["attitude/psi-rad"]

        R = _euler_ac_to_ned(phi, theta, psi)
        eye = self.pos_ned + R @ self.eye_offset_body
        gear = self.pos_ned + R @ self.gear_offset_body
        hook = self.pos_ned + R @ self.hook_offset_body
        return eye, gear, hook

    def get_state(self, deck: CarrierDeck, arrested_rel_speed_ms: float | None = None) -> Dict:
        """Compile complete telemetry snapshot for physics, HUD, and LSO recorder."""
        eye_w, gear_w, hook_w = self.world_points()

        # Instantaneous moving-deck coords (for real ramp clearance & wire snag)
        cg_s, _, _ = deck.world_to_strip_coords(self.pos_ned, self.sim_time)
        gear_s, _, gear_h = deck.world_to_strip_coords(gear_w, self.sim_time)
        hook_s, hook_lat, hook_h = deck.world_to_strip_coords(hook_w, self.sim_time)

        # Inertially stabilized IFLOLS datum (calm-water mean deck height moving with ship)
        td_mean_world = np.array(
            [
                deck.ship_speed_ms * self.sim_time + deck.td_point_body[0],
                deck.td_point_body[1],
                -deck.deck_height_m,
            ],
            dtype=float,
        )
        ca = math.cos(deck.angled_deck_rad)
        sa = math.sin(deck.angled_deck_rad)

        delta_eye = td_mean_world - eye_w
        dist_to_td_horiz = float(delta_eye[0] * ca + delta_eye[1] * sa)

        # Lateral offset in horizon-level angled strip frame (+ right, - left)
        delta_cg = self.pos_ned - td_mean_world
        lat_horiz_m = float(delta_cg[0] * (-sa) + delta_cg[1] * ca)

        # Linear glideslope deviation in meters (+ high, - low) & optical angle error
        gs_rad = deck.glideslope_deg * DEG_TO_RAD
        eye_height_above_mean_td = float((-eye_w[2]) - deck.deck_height_m)
        ideal_eye_height = max(0.0, dist_to_td_horiz) * math.tan(gs_rad) + self.hook_to_eye_m
        gs_dev_m = eye_height_above_mean_td - ideal_eye_height

        if dist_to_td_horiz > 12.0:
            actual_angle_deg = math.atan2(eye_height_above_mean_td - self.hook_to_eye_m, dist_to_td_horiz) * RAD_TO_DEG
            gs_error_deg = actual_angle_deg - deck.glideslope_deg
        else:
            gs_error_deg = 0.0

        # Meatball normalized in [-1.0 (full low / red), +1.0 (full high)] over +/-0.85 deg beam
        meatball_norm = _clamp(gs_error_deg / 0.85, -1.0, 1.0)

        horiz_speed = max(0.1, math.hypot(self.vel_ned[0], self.vel_ned[1]))
        gamma_deg = math.atan2(-self.vel_ned[2], horiz_speed) * RAD_TO_DEG
        track_deg = math.atan2(self.vel_ned[1], self.vel_ned[0]) * RAD_TO_DEG
        if track_deg < 0.0:
            track_deg += 360.0

        if self.is_arrested and arrested_rel_speed_ms is not None:
            ias_kts = (arrested_rel_speed_ms + deck.wod_kts * KTS_TO_MS) * MS_TO_KTS
            aoa_deg = 0.0
            pitch_deg = self.rollout_pitch_deg
            roll_deg = self.rollout_roll_deg
            heading_deg = self.rollout_heading_deg
            sink_ms = 0.0
        else:
            ias_kts = float(self.fdm["velocities/vc-kts"])
            aoa_deg = float(self.fdm["aero/alpha-deg"])
            pitch_deg = float(self.fdm["attitude/theta-deg"])
            roll_deg = float(self.fdm["attitude/phi-deg"])
            heading_deg = float(self.fdm["attitude/psi-deg"])
            sink_ms = float(-self.vel_ned[2])

        return {
            "t": round(self.sim_time, 4),
            "pos_ned": self.pos_ned.tolist(),
            "vel_ned": self.vel_ned.tolist(),
            "eye_ned": eye_w.tolist(),
            "gear_ned": gear_w.tolist(),
            "hook_ned": hook_w.tolist(),
            "alt_msl_m": round(float(-self.pos_ned[2]), 3),
            "ias_kts": round(ias_kts, 2),
            "groundspeed_kts": round(float(horiz_speed * MS_TO_KTS), 2),
            "aoa_deg": round(aoa_deg, 2),
            "pitch_deg": round(pitch_deg, 2),
            "roll_deg": round(roll_deg, 2),
            "heading_deg": round(heading_deg, 2),
            "gamma_deg": round(float(gamma_deg), 2),
            "track_deg": round(float(track_deg), 2),
            "sink_rate_ms": round(sink_ms, 3),
            "throttle_pct": round(self.throttle_cmd * 100.0, 1),
            "target_pitch_deg": round(self.target_pitch_deg, 2),
            "target_roll_deg": round(self.target_roll_deg, 2),
            "s_fwd_m": round(cg_s, 2),
            "dist_to_td_m": round(dist_to_td_horiz, 2),
            "lat_offset_m": round(lat_horiz_m, 2),
            "gear_s_m": round(gear_s, 2),
            "gear_height_m": round(gear_h, 3),
            "hook_s_m": round(hook_s, 2),
            "hook_lat_m": round(hook_lat, 2),
            "hook_height_m": round(hook_h, 3),
            "gs_dev_m": round(gs_dev_m, 2),
            "gs_error_deg": round(gs_error_deg, 3),
            "meatball_norm": round(meatball_norm, 3),
        }