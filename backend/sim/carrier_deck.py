"""
VRODH // Carrier Deck & Sea-State Kinematics Engine
Coordinate Frame: Aerospace NED (X = North/Forward, Y = East/Starboard, Z = Down)
All distances in meters, velocities in m/s, angles in radians (unless suffixed _deg).
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Tuple
import numpy as np

KTS_TO_MS = 0.514444
MS_TO_KTS = 1.0 / KTS_TO_MS
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi


@dataclass(frozen=True)
class SeaStateProfile:
    """Multi-harmonic sinusoidal wave parameters for ship pitch, roll, and heave."""
    level: int
    label: str
    # Each component is a tuple of (amplitude, period_sec, phase_rad)
    heave_m: Tuple[Tuple[float, float, float], ...]
    pitch_deg: Tuple[Tuple[float, float, float], ...]
    roll_deg: Tuple[Tuple[float, float, float], ...]


# Realistic carrier motion profiles (INS Vikrant / ~45,000-ton class)
SEA_STATES: Dict[int, SeaStateProfile] = {
    3: SeaStateProfile(
        level=3,
        label="Sea State 3 (Slight)",
        heave_m=((0.35, 7.8, 0.0), (0.20, 11.4, 1.3)),
        pitch_deg=((0.40, 8.2, 0.5), (0.20, 12.6, 2.1)),
        roll_deg=((0.80, 10.2, 0.2), (0.40, 14.5, 1.8)),
    ),
    4: SeaStateProfile(
        level=4,
        label="Sea State 4 (Moderate)",
        heave_m=((0.75, 8.4, 0.0), (0.45, 12.1, 1.1)),
        pitch_deg=((0.85, 8.8, 0.7), (0.45, 13.2, 2.4)),
        roll_deg=((1.70, 10.8, 0.4), (0.80, 15.1, 2.0)),
    ),
    5: SeaStateProfile(
        level=5,
        label="Sea State 5 (Rough)",
        heave_m=((1.40, 9.1, 0.0), (0.80, 13.5, 0.9)),
        pitch_deg=((1.45, 9.4, 0.6), (0.75, 14.2, 2.2)),
        roll_deg=((2.80, 11.5, 0.3), (1.40, 16.0, 1.7)),
    ),
}


def _eval_harmonics(components: Tuple[Tuple[float, float, float], ...], t: float) -> float:
    """Evaluate sum of sinusoidal wave harmonics at time t."""
    total = 0.0
    for amp, period, phase in components:
        omega = 2.0 * math.pi / period
        total += amp * math.sin(omega * t + phase)
    return total


def _euler_body_to_ned(phi: float, theta: float, psi: float) -> np.ndarray:
    """Standard 3-2-1 aerospace rotation matrix (roll phi, pitch theta, yaw psi)."""
    c_phi, s_phi = math.cos(phi), math.sin(phi)
    c_th, s_th = math.cos(theta), math.sin(theta)
    c_psi, s_psi = math.cos(psi), math.sin(psi)

    r_x = np.array([
        [1.0, 0.0, 0.0],
        [0.0, c_phi, -s_phi],
        [0.0, s_phi, c_phi],
    ])
    r_y = np.array([
        [c_th, 0.0, s_th],
        [0.0, 1.0, 0.0],
        [-s_th, 0.0, c_th],
    ])
    r_z = np.array([
        [c_psi, -s_psi, 0.0],
        [s_psi, c_psi, 0.0],
        [0.0, 0.0, 1.0],
    ])
    return r_z @ r_y @ r_x


class CarrierDeck:
    """
    STOBAR Aircraft Carrier Kinematics & 3D Deck Geometry Solver.
    Models ship forward speed, Wind Over Deck (WOD), Sea State 3-5 pitch/roll/heave,
    wave-phase offset for randomized approaches, angled strip, 4 wires, and IFLOLS.
    """

    def __init__(
        self,
        sea_state: int = 4,
        ship_speed_kts: float = 16.0,
        natural_wind_kts: float = 12.0,
        wave_phase_s: float = 0.0,
    ):
        self.set_sea_state(sea_state)
        self.ship_speed_kts = ship_speed_kts
        self.natural_wind_kts = natural_wind_kts
        self.wave_phase_s = float(wave_phase_s)

        # Carrier geometry constants (meters, ship body frame: +X bow, +Y stbd, +Z down)
        self.deck_height_m = 18.0              # Calm-water height above sea level
        self.angled_deck_deg = -9.5            # 9.5 deg angled to port
        self.angled_deck_rad = self.angled_deck_deg * DEG_TO_RAD
        self.strip_length_m = 200.0            # Usable angled landing area
        self.strip_width_m = 26.0              # Landing lane width
        self.wire_half_width_m = 11.0          # Arresting cable half-span

        # Stern ramp center in ship body frame (aft of CG pivot, offset to starboard)
        self.ramp_origin_body = np.array([-115.0, 14.0, -self.deck_height_m], dtype=float)

        # Unit vectors along and across the angled landing strip in ship body frame
        ca = math.cos(self.angled_deck_rad)
        sa = math.sin(self.angled_deck_rad)
        self.strip_fwd_body = np.array([ca, sa, 0.0], dtype=float)
        self.strip_right_body = np.array([-sa, ca, 0.0], dtype=float)

        # Distances forward of the stern ramp along angled centerline (meters)
        self.wire_distances_m = [46.0, 58.0, 70.0, 82.0]   # Wires 1, 2, 3, 4
        self.ideal_td_distance_m = 64.0                    # Aimpoint between Wire 2 & 3
        self.glideslope_deg = 3.5

        self._precompute_body_geometry()

    def set_sea_state(self, level: int) -> None:
        if level not in SEA_STATES:
            raise ValueError(f"Unsupported sea state {level}. Choose 3, 4, or 5.")
        self.profile = SEA_STATES[level]

    def set_wave_phase(self, phase_s: float) -> None:
        """Shift ocean wave clock without moving the ship's initial spatial position."""
        self.wave_phase_s = float(phase_s)

    @property
    def ship_speed_ms(self) -> float:
        return self.ship_speed_kts * KTS_TO_MS

    @property
    def natural_wind_ms(self) -> float:
        return self.natural_wind_kts * KTS_TO_MS

    @property
    def wod_kts(self) -> float:
        """Total Wind Over Deck (ship speed + natural headwind)."""
        return self.ship_speed_kts + self.natural_wind_kts

    def _strip_point_body(self, s_fwd: float, lat_right: float, z_above_deck: float = 0.0) -> np.ndarray:
        return (
            self.ramp_origin_body
            + s_fwd * self.strip_fwd_body
            + lat_right * self.strip_right_body
            + np.array([0.0, 0.0, -z_above_deck])
        )

    def _precompute_body_geometry(self) -> None:
        hw = self.strip_width_m / 2.0
        L = self.strip_length_m

        self.deck_corners_body = [
            self._strip_point_body(0.0, -hw),
            self._strip_point_body(0.0, hw),
            self._strip_point_body(L, hw),
            self._strip_point_body(L, -hw),
        ]

        self.ramp_left_body = self._strip_point_body(0.0, -hw)
        self.ramp_right_body = self._strip_point_body(0.0, hw)
        self.ramp_center_body = self._strip_point_body(0.0, 0.0)
        self.td_point_body = self._strip_point_body(self.ideal_td_distance_m, 0.0)
        self.centerline_fwd_body = self._strip_point_body(L, 0.0)

        self.wires_body: List[Tuple[np.ndarray, np.ndarray]] = [
            (
                self._strip_point_body(s, -self.wire_half_width_m),
                self._strip_point_body(s, self.wire_half_width_m),
            )
            for s in self.wire_distances_m
        ]

        self.iflols_body = self._strip_point_body(self.ideal_td_distance_m, -(hw + 2.5), z_above_deck=1.5)

    def motion_at(self, t: float) -> Dict[str, float]:
        """Instantaneous ship CG heave (m, positive UP), pitch (rad), roll (rad)."""
        t_wave = t + self.wave_phase_s
        heave_m = _eval_harmonics(self.profile.heave_m, t_wave)
        pitch_deg = _eval_harmonics(self.profile.pitch_deg, t_wave)
        roll_deg = _eval_harmonics(self.profile.roll_deg, t_wave)
        return {
            "heave_m": heave_m,
            "pitch_deg": pitch_deg,
            "roll_deg": roll_deg,
            "pitch_rad": pitch_deg * DEG_TO_RAD,
            "roll_rad": roll_deg * DEG_TO_RAD,
        }

    def body_to_world(self, p_body: np.ndarray, t: float) -> np.ndarray:
        m = self.motion_at(t)
        origin_world = np.array([self.ship_speed_ms * t, 0.0, -m["heave_m"]], dtype=float)
        R = _euler_body_to_ned(m["roll_rad"], m["pitch_rad"], 0.0)
        return origin_world + R @ p_body

    def world_to_body(self, p_world: np.ndarray, t: float) -> np.ndarray:
        m = self.motion_at(t)
        origin_world = np.array([self.ship_speed_ms * t, 0.0, -m["heave_m"]], dtype=float)
        R = _euler_body_to_ned(m["roll_rad"], m["pitch_rad"], 0.0)
        return R.T @ (p_world - origin_world)

    def point_velocity_world(self, p_body: np.ndarray, t: float, eps: float = 1e-4) -> np.ndarray:
        p_plus = self.body_to_world(p_body, t + eps)
        p_minus = self.body_to_world(p_body, t - eps)
        return (p_plus - p_minus) / (2.0 * eps)

    def td_motion_at(self, t: float) -> Tuple[float, float]:
        """Return (vertical_offset_up_m, vertical_velocity_up_ms) of touchdown aimpoint at time t."""
        p_world = self.body_to_world(self.td_point_body, t)
        v_world = self.point_velocity_world(self.td_point_body, t)
        return float(-p_world[2]) - self.deck_height_m, float(-v_world[2])

    def ramp_motion_at(self, t: float) -> Tuple[float, float]:
        """Return (vertical_offset_up_m, vertical_velocity_up_ms) of stern ramp lip at time t."""
        p_world = self.body_to_world(self.ramp_center_body, t)
        v_world = self.point_velocity_world(self.ramp_center_body, t)
        return float(-p_world[2]) - self.deck_height_m, float(-v_world[2])

    def world_to_strip_coords(self, p_world: np.ndarray, t: float) -> Tuple[float, float, float]:
        p_body = self.world_to_body(p_world, t)
        rel = p_body - self.ramp_origin_body
        s_fwd = float(np.dot(rel, self.strip_fwd_body))
        lat_right = float(np.dot(rel, self.strip_right_body))
        height_above = float(-rel[2])
        return s_fwd, lat_right, height_above

    def snapshot(self, t: float) -> Dict:
        m = self.motion_at(t)
        ramp_world = self.body_to_world(self.ramp_center_body, t)
        ramp_vel = self.point_velocity_world(self.ramp_center_body, t)
        td_world = self.body_to_world(self.td_point_body, t)
        td_vel = self.point_velocity_world(self.td_point_body, t)

        return {
            "t": round(t, 4),
            "sea_state": self.profile.level,
            "sea_state_label": self.profile.label,
            "wave_phase_s": round(self.wave_phase_s, 2),
            "wod_kts": self.wod_kts,
            "ship_speed_kts": self.ship_speed_kts,
            "heave_m": round(m["heave_m"], 3),
            "pitch_deg": round(m["pitch_deg"], 3),
            "roll_deg": round(m["roll_deg"], 3),
            "ramp_center_ned": ramp_world.tolist(),
            "ramp_alt_m": round(float(-ramp_world[2]), 3),
            "ramp_vz_up_ms": round(float(-ramp_vel[2]), 3),
            "td_point_ned": td_world.tolist(),
            "td_vz_up_ms": round(float(-td_vel[2]), 3),
            "deck_corners_ned": [self.body_to_world(c, t).tolist() for c in self.deck_corners_body],
            "centerline_ned": [
                ramp_world.tolist(),
                self.body_to_world(self.centerline_fwd_body, t).tolist(),
            ],
            "wires_ned": [
                [self.body_to_world(p1, t).tolist(), self.body_to_world(p2, t).tolist()]
                for p1, p2 in self.wires_body
            ],
            "iflols_ned": self.body_to_world(self.iflols_body, t).tolist(),
        }