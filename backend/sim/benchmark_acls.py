"""
VRODH // Phase 6 Headless Monte Carlo ACLS Benchmark
Runs 50 paired ocean wave phases per Sea State (SS3, SS4, SS5) comparing:
  - ACLS BASE (static calm-water 3.5-deg glideslope)
  - ACLS COMP (predictive Deck-Motion Compensation + ramp safety floor)

Saves full statistical results to docs/acls_benchmark.json.
"""

import json
from pathlib import Path
import time
from typing import Any, Dict, List
import numpy as np

from acls import AclsController
from aircraft import NavalFighter
from arresting import ArrestingEngine
from carrier_deck import CarrierDeck

NUM_RUNS = 50
PHASE_SPAN_S = 58.8  # Covers full multi-harmonic beat cycle
DT = 1.0 / 60.0


def run_single(
    jet: NavalFighter,
    sea_state: int,
    wave_phase_s: float,
    mode: str,
) -> Dict[str, Any]:
    deck = CarrierDeck(
        sea_state=sea_state,
        ship_speed_kts=16.0,
        natural_wind_kts=12.0,
        wave_phase_s=wave_phase_s,
    )
    arrest = ArrestingEngine()
    acls = AclsController(mode=mode)

    jet.reset_on_approach(deck, distance_from_td_m=1150.0, init_ias_kts=150.0)
    acls.reset(jet.get_state(deck)["lat_offset_m"])

    for _ in range(60 * 32):
        curr = jet.get_state(deck)
        cmd = acls.compute(curr, deck, DT)
        state = jet.step(
            deck,
            override_pitch_deg=cmd["pitch_cmd_deg"],
            override_roll_deg=cmd["roll_cmd_deg"],
            override_throttle=cmd["throttle_cmd"],
        )
        res = arrest.update(state, deck, DT)
        # Stop immediately on wire snag or terminal event (rollout doesn't change touchdown stats)
        if res.status != "APPROACH":
            break

    return arrest.result.to_dict()


def summarize(results: List[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(results)
    traps = [r for r in results if r["status"] == "TRAPPED"]
    w23 = [r for r in traps if r["wire_caught"] in (2, 3)]
    bolters = sum(1 for r in results if r["status"] == "BOLTER")
    ramp_strikes = sum(1 for r in results if r["status"] == "RAMP_STRIKE")
    hard_landings = sum(1 for r in results if r["status"] == "HARD_LANDING")
    wave_offs = sum(1 for r in results if r["status"] == "WAVE_OFF")

    wire_hist = {str(w): sum(1 for r in traps if r["wire_caught"] == w) for w in (1, 2, 3, 4)}
    clearances = [r["ramp_clearance_m"] for r in results if r["ramp_clearance_m"] is not None]
    td_s = [r["touchdown_s_m"] for r in traps if r["touchdown_s_m"] is not None]
    td_sinks = [r["touchdown_sink_rel_ms"] for r in results if r["touchdown_sink_rel_ms"] is not None]

    return {
        "runs": n,
        "trap_rate_pct": round(100.0 * len(traps) / n, 1),
        "wire_2_3_pct": round(100.0 * len(w23) / n, 1),
        "bolters": bolters,
        "ramp_strikes": ramp_strikes,
        "hard_landings": hard_landings,
        "wave_offs": wave_offs,
        "wire_histogram": wire_hist,
        "min_ramp_clearance_m": round(min(clearances), 2) if clearances else None,
        "mean_ramp_clearance_m": round(float(np.mean(clearances)), 2) if clearances else None,
        "td_std_m": round(float(np.std(td_s)), 2) if td_s else None,
        "td_mean_s_m": round(float(np.mean(td_s)), 2) if td_s else None,
        "p95_rel_sink_ms": round(float(np.percentile(td_sinks, 95)), 2) if td_sinks else None,
    }


def main():
    t0 = time.perf_counter()
    jet = NavalFighter(dt=DT)
    phases = np.linspace(0.0, PHASE_SPAN_S, NUM_RUNS, endpoint=False)

    print(f"VRODH // Phase 6 Paired ACLS Benchmark ({NUM_RUNS} wave phases x 2 modes x 3 Sea States = {NUM_RUNS * 6} approaches)")
    print("-" * 108)
    print(
        f"{'CASE':<13} | {'TRAP%':>6} | {'W2/W3%':>6} | {'RS':>2} | {'BLT':>3} | "
        f"{'HL':>2} | {'MIN RAMP':>8} | {'TD STD':>7} | {'P95 SINK':>8} | {'WIRES (1/2/3/4)'}"
    )
    print("-" * 108)

    all_summary: Dict[str, Any] = {
        "num_runs_per_case": NUM_RUNS,
        "phase_span_s": PHASE_SPAN_S,
        "cases": {},
    }

    for sea_state in (3, 4, 5):
        for mode in ("BASE", "COMP"):
            run_results = [
                run_single(jet, sea_state, float(ph), mode)
                for ph in phases
            ]
            s = summarize(run_results)
            key = f"SS{sea_state}_{mode}"
            all_summary["cases"][key] = s

            wh = s["wire_histogram"]
            min_r = f"{s['min_ramp_clearance_m']:+.2f} m" if s["min_ramp_clearance_m"] is not None else "  --  "
            td_std = f"{s['td_std_m']:.2f} m" if s["td_std_m"] is not None else "  --  "
            p95 = f"{s['p95_rel_sink_ms']:.2f} m/s" if s["p95_rel_sink_ms"] is not None else "   --   "

            print(
                f"{key:<13} | {s['trap_rate_pct']:5.1f}% | {s['wire_2_3_pct']:5.1f}% | "
                f"{s['ramp_strikes']:2d} | {s['bolters']:3d} | {s['hard_landings']:2d} | "
                f"{min_r:>8} | {td_std:>7} | {p95:>8} | "
                f"{wh['1']:2d} / {wh['2']:2d} / {wh['3']:2d} / {wh['4']:2d}"
            )
        print("-" * 108)

    out_path = Path(__file__).resolve().parents[2] / "docs" / "acls_benchmark.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(all_summary, indent=2), encoding="utf-8")

    elapsed = time.perf_counter() - t0
    print(f"Saved benchmark report -> {out_path} ({elapsed:.1f} s)")


if __name__ == "__main__":
    main()