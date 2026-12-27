"""
VRODH // Phase 6 Real-Time FastAPI 60 Hz Simulation, Predictive ACLS & LSO Server
Streams live 6-DOF aircraft telemetry, 3D moving carrier deck geometry,
IFLOLS meatball error, BASE/COMP ACLS diagnostics, and automated LSO grading.
"""

import asyncio
from contextlib import suppress
from pathlib import Path
import random
import sys
import time
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

SIM_DIR = Path(__file__).resolve().parent / "sim"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from acls import AclsController
from aircraft import NavalFighter
from arresting import ArrestingEngine
from carrier_deck import CarrierDeck
from lso_grader import grade_approach

SIM_HZ = 60.0
SIM_DT = 1.0 / SIM_HZ
LOG_EVERY_N_TICKS = 3  # 20 Hz recording for smooth LSO debrief plots
WAVE_CYCLE_S = 58.8

app = FastAPI(title="VRODH STOBAR Simulation Server", version="0.6.0")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:5173", "http://127.0.0.1:5173", "*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

LATEST_DEBRIEF: Optional[Dict[str, Any]] = None


class SimulationSession:
    """Isolated 60 Hz simulation state bound to a WebSocket client session."""

    def __init__(self, sea_state: int = 4):
        self.dt = SIM_DT
        self.deck = CarrierDeck(
            sea_state=sea_state,
            ship_speed_kts=16.0,
            natural_wind_kts=12.0,
            wave_phase_s=0.0,
        )
        self.jet = NavalFighter(dt=self.dt)
        self.arrest = ArrestingEngine()
        self.acls = AclsController(mode="COMP")

        self.paused = True
        self.acls_enabled = False
        self.acls_diag: Optional[Dict[str, float]] = None
        self.controls = {"pitch": 0.0, "roll": 0.0, "throttle": 0.0, "mil": False}

        self.tick_count = 0
        self.flight_log: List[Dict[str, Any]] = []
        self.terminal_reported = False
        self.last_state: Dict[str, Any] = {}

        self.reset(start_paused=True, wave_phase_s=0.0)

    def reset(
        self,
        start_paused: bool = False,
        wave_phase_s: Optional[float] = None,
        randomize_wave: bool = True,
    ) -> None:
        if wave_phase_s is not None:
            self.deck.set_wave_phase(float(wave_phase_s))
        elif randomize_wave:
            self.deck.set_wave_phase(round(random.uniform(0.0, WAVE_CYCLE_S), 2))

        self.jet.reset_on_approach(self.deck, distance_from_td_m=1150.0, init_ias_kts=150.0)
        self.arrest.reset()
        self.controls = {"pitch": 0.0, "roll": 0.0, "throttle": 0.0, "mil": False}
        self.tick_count = 0
        self.flight_log = []
        self.terminal_reported = False
        self.paused = start_paused
        self.acls_diag = None

        self.last_state = self.jet.get_state(self.deck)
        self.acls.reset(self.last_state["lat_offset_m"])
        self._record_sample(self.last_state)

    def set_sea_state(self, level: int) -> None:
        if level in (3, 4, 5):
            self.deck.set_sea_state(level)

    def set_acls(self, enabled: bool) -> None:
        enabled_bool = bool(enabled)
        if enabled_bool and not self.acls_enabled:
            curr = self.jet.get_state(self.deck)
            self.acls.reset(curr["lat_offset_m"])
        if not enabled_bool:
            self.acls_diag = None
        self.acls_enabled = enabled_bool

    def set_acls_mode(self, mode: str) -> None:
        self.acls.set_mode(mode)

    def toggle_acls_mode(self) -> None:
        self.acls.set_mode("BASE" if self.acls.mode == "COMP" else "COMP")

    def update_controls(self, payload: Dict[str, Any]) -> None:
        def _clamp_unit(val: Any) -> float:
            try:
                return max(-1.0, min(1.0, float(val)))
            except (TypeError, ValueError):
                return 0.0

        if "pitch" in payload:
            self.controls["pitch"] = _clamp_unit(payload["pitch"])
        if "roll" in payload:
            self.controls["roll"] = _clamp_unit(payload["roll"])
        if "throttle" in payload:
            self.controls["throttle"] = _clamp_unit(payload["throttle"])
        if "mil" in payload:
            self.controls["mil"] = bool(payload["mil"])

    def _record_sample(self, ac_state: Dict[str, Any]) -> None:
        deck_snap = self.deck.snapshot(ac_state["t"])
        self.flight_log.append(
            {
                "t": ac_state["t"],
                "status": self.arrest.result.status,
                "dist_to_td_m": ac_state["dist_to_td_m"],
                "s_fwd_m": ac_state["s_fwd_m"],
                "alt_msl_m": ac_state["alt_msl_m"],
                "hook_height_m": ac_state["hook_height_m"],
                "lat_offset_m": ac_state["lat_offset_m"],
                "ias_kts": ac_state["ias_kts"],
                "aoa_deg": ac_state["aoa_deg"],
                "pitch_deg": ac_state["pitch_deg"],
                "sink_rate_ms": ac_state["sink_rate_ms"],
                "gs_dev_m": ac_state["gs_dev_m"],
                "gs_error_deg": ac_state["gs_error_deg"],
                "meatball_norm": ac_state["meatball_norm"],
                "throttle_pct": ac_state["throttle_pct"],
                "z_comp_m": self.acls_diag["z_comp_m"] if self.acls_diag else 0.0,
                "ramp_alt_m": deck_snap["ramp_alt_m"],
                "ramp_vz_up_ms": deck_snap["ramp_vz_up_ms"],
                "deck_pitch_deg": deck_snap["pitch_deg"],
                "deck_roll_deg": deck_snap["roll_deg"],
            }
        )

    def step(self) -> Optional[Dict[str, Any]]:
        global LATEST_DEBRIEF

        if self.paused or self.arrest.result.is_terminal:
            return None

        if self.arrest.result.status == "TRAPPED":
            self.acls_diag = None
            state = self.jet.step_arrested(
                self.deck,
                self.arrest.rollout_s,
                self.arrest.rollout_lat,
                self.arrest.rollout_speed_rel,
            )
            res = self.arrest.update(state, self.deck, self.dt)
        else:
            if self.acls_enabled:
                curr = self.jet.get_state(self.deck)
                cmd = self.acls.compute(curr, self.deck, self.dt)
                self.acls_diag = {
                    "z_comp_m": cmd["z_comp_m"],
                    "t_go_td_s": cmd["t_go_td_s"],
                    "pred_td_offset_m": cmd["pred_td_offset_m"],
                    "pred_td_vz_ms": cmd["pred_td_vz_ms"],
                    "pred_ramp_offset_m": cmd["pred_ramp_offset_m"],
                }
                state = self.jet.step(
                    self.deck,
                    override_pitch_deg=cmd["pitch_cmd_deg"],
                    override_roll_deg=cmd["roll_cmd_deg"],
                    override_throttle=cmd["throttle_cmd"],
                )
            else:
                self.acls_diag = None
                state = self.jet.step(
                    self.deck,
                    pitch_input=self.controls["pitch"],
                    roll_input=self.controls["roll"],
                    throttle_delta=self.controls["throttle"],
                    mil_power=self.controls["mil"],
                )
            res = self.arrest.update(state, self.deck, self.dt)

        self.tick_count += 1
        self.last_state = state

        if self.tick_count % LOG_EVERY_N_TICKS == 0 or res.is_terminal:
            self._record_sample(state)

        if res.is_terminal and not self.terminal_reported:
            self.terminal_reported = True
            recovery_dict = res.to_dict()
            lso_report = grade_approach(
                self.flight_log,
                recovery_dict,
                glideslope_deg=self.deck.glideslope_deg,
            )
            debrief = {
                "type": "run_complete",
                "sea_state": self.deck.profile.level,
                "sea_state_label": self.deck.profile.label,
                "wave_phase_s": round(self.deck.wave_phase_s, 2),
                "wod_kts": self.deck.wod_kts,
                "acls_enabled": self.acls_enabled,
                "acls_mode": self.acls.mode,
                "recovery": recovery_dict,
                "lso": lso_report,
                "sample_count": len(self.flight_log),
                "flight_log": self.flight_log,
            }
            LATEST_DEBRIEF = debrief
            return debrief

        return None

    def telemetry_packet(self) -> Dict[str, Any]:
        return {
            "type": "telemetry",
            "sim_time": self.last_state["t"],
            "paused": self.paused,
            "acls_enabled": self.acls_enabled,
            "acls_mode": self.acls.mode,
            "acls_diag": self.acls_diag,
            "sea_state": self.deck.profile.level,
            "wave_phase_s": round(self.deck.wave_phase_s, 2),
            "controls": dict(self.controls),
            "aircraft": self.last_state,
            "deck": self.deck.snapshot(self.last_state["t"]),
            "recovery": self.arrest.result.to_dict(),
            "log_count": len(self.flight_log),
        }


@app.get("/api/health")
async def health() -> Dict[str, Any]:
    return {
        "status": "ok",
        "service": "VRODH Simulation Core",
        "sim_hz": SIM_HZ,
        "has_latest_debrief": LATEST_DEBRIEF is not None,
    }


@app.get("/api/debrief/latest")
async def latest_debrief() -> Dict[str, Any]:
    if LATEST_DEBRIEF is None:
        return {"status": "empty", "message": "No completed carrier approach yet."}
    return LATEST_DEBRIEF


@app.websocket("/ws/sim")
async def sim_websocket(ws: WebSocket) -> None:
    await ws.accept()
    session = SimulationSession(sea_state=4)
    await ws.send_json(session.telemetry_packet())

    send_lock = asyncio.Lock()

    async def safe_send(data: Dict[str, Any]) -> None:
        async with send_lock:
            await ws.send_json(data)

    async def receive_loop() -> None:
        while True:
            msg = await ws.receive_json()
            msg_type = msg.get("type")

            if msg_type == "controls":
                session.update_controls(msg)
            elif msg_type == "reset":
                phase = msg.get("wave_phase_s")
                session.reset(
                    start_paused=bool(msg.get("paused", False)),
                    wave_phase_s=None if phase is None else float(phase),
                    randomize_wave=bool(msg.get("randomize_wave", True)),
                )
                await safe_send(session.telemetry_packet())
            elif msg_type == "set_sea_state":
                session.set_sea_state(int(msg.get("level", 4)))
                await safe_send(session.telemetry_packet())
            elif msg_type == "toggle_pause":
                session.paused = not session.paused
                await safe_send(session.telemetry_packet())
            elif msg_type == "set_paused":
                session.paused = bool(msg.get("paused", False))
                await safe_send(session.telemetry_packet())
            elif msg_type == "toggle_acls":
                session.set_acls(not session.acls_enabled)
                await safe_send(session.telemetry_packet())
            elif msg_type == "set_acls":
                session.set_acls(bool(msg.get("enabled", False)))
                await safe_send(session.telemetry_packet())
            elif msg_type == "set_acls_mode":
                session.set_acls_mode(str(msg.get("mode", "COMP")))
                await safe_send(session.telemetry_packet())
            elif msg_type == "toggle_acls_mode":
                session.toggle_acls_mode()
                await safe_send(session.telemetry_packet())

    async def sim_loop() -> None:
        next_tick = time.perf_counter()
        while True:
            debrief = session.step()
            await safe_send(session.telemetry_packet())
            if debrief is not None:
                await safe_send(debrief)

            next_tick += SIM_DT
            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                await asyncio.sleep(sleep_for)
            else:
                next_tick = time.perf_counter()

    recv_task = asyncio.create_task(receive_loop())
    sim_task = asyncio.create_task(sim_loop())

    try:
        done, pending = await asyncio.wait(
            [recv_task, sim_task], return_when=asyncio.FIRST_COMPLETED
        )
        for task in pending:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task
        for task in done:
            exc = task.exception()
            if exc is not None and not isinstance(exc, WebSocketDisconnect):
                raise exc
    except WebSocketDisconnect:
        pass
    finally:
        for task in (recv_task, sim_task):
            if not task.done():
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task