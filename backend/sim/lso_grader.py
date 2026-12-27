"""
VRODH // Automated Landing Signal Officer (LSO) Grader
Evaluates each completed carrier approach across 5 naval LSO segments:
  X  (At Start)   : >= 800 m from touchdown
  IM (In Middle)  : 450 m - 800 m
  IC (In Close)   : 140 m - 450 m
  AR (At Ramp)    :  25 m - 140 m (stern ramp lip sits at 64 m)
  IW (In Wires)   : -25 m -  25 m (Wires 1..4 span +18 m to -18 m)

When Predictive Deck-Motion Compensation (z_comp_m) is active, glideslope
tracking is evaluated relative to the deck-compensated beam rather than the
calm-water static beam.
"""

import math
from typing import Any, Dict, List, Optional, Tuple

ON_SPEED_AOA_DEG = 9.1

PHASE_DEFS = [
    ("X", "AT START", 800.0, 9999.0),
    ("IM", "IN MIDDLE", 450.0, 800.0),
    ("IC", "IN CLOSE", 140.0, 450.0),
    ("AR", "AT RAMP", 25.0, 140.0),
    ("IW", "IN WIRES", -25.0, 25.0),
]


def _rms(values: List[float]) -> float:
    if not values:
        return 0.0
    return math.sqrt(sum(v * v for v in values) / len(values))


def _mean(values: List[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def _effective_gs_metrics(s: Dict[str, Any]) -> Tuple[float, float]:
    """Return (gs_dev_m, gs_error_deg) relative to the active beam (static or DMC-shifted)."""
    z_comp = float(s.get("z_comp_m", 0.0))
    raw_dev = float(s.get("gs_dev_m", 0.0))
    raw_err = float(s.get("gs_error_deg", 0.0))
    if abs(z_comp) <= 1e-4:
        return raw_dev, raw_err

    eff_dev = raw_dev - z_comp
    dist = float(s.get("dist_to_td_m", 0.0))
    eff_err = math.degrees(math.atan2(eff_dev, dist)) if dist > 12.0 else 0.0
    return eff_dev, eff_err


def _extract_approach_samples(flight_log: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Keep airborne approach samples up to touchdown/terminal, excluding rollout ticks."""
    samples: List[Dict[str, Any]] = []
    for s in flight_log:
        status = s.get("status", "APPROACH")
        aoa = float(s.get("aoa_deg", 0.0))
        if status == "TRAPPED" and aoa <= 0.5:
            break
        if aoa <= 0.5 and len(samples) > 5:
            break
        samples.append(s)
    return samples


def _evaluate_phase_calls(code: str, seg: List[Dict[str, Any]]) -> List[str]:
    """Detect naval LSO deviation codes for a single approach segment."""
    if not seg:
        return []

    calls: List[str] = []
    mean_gs_err = _mean([_effective_gs_metrics(s)[1] for s in seg])
    mean_aoa = _mean([float(s.get("aoa_deg", ON_SPEED_AOA_DEG)) for s in seg])
    mean_lat = _mean([float(s.get("lat_offset_m", 0.0)) for s in seg])
    min_sink = min(float(s.get("sink_rate_ms", 0.0)) for s in seg)

    # Glideslope calls
    if mean_gs_err <= -0.55:
        calls.append("_LO_")
    elif mean_gs_err <= -0.25:
        calls.append("LO")
    elif mean_gs_err >= 0.55:
        calls.append("_H_")
    elif mean_gs_err >= 0.25:
        calls.append("H")

    # AoA / airspeed calls (on-speed ~9.1 deg)
    if mean_aoa >= 10.6:
        calls.append("SL")
    elif mean_aoa <= 7.8:
        calls.append("F")

    # Lineup calls (deck half-width is 13 m)
    if mean_lat <= -3.0:
        calls.append("LUL")
    elif mean_lat >= 3.0:
        calls.append("LUR")

    # Steep descent / eased throttle checks near ramp
    if code in ("IC", "AR"):
        if min_sink <= -5.4:
            calls.append("DN")
        throttles = [float(s.get("throttle_pct", 0.0)) for s in seg]
        if len(throttles) >= 6:
            peak_drop = max(throttles) - min(throttles[throttles.index(max(throttles)) :])
            if peak_drop >= 18.0 and min_sink <= -4.4:
                calls.append("EG")

    return calls


def grade_approach(
    flight_log: List[Dict[str, Any]],
    recovery: Dict[str, Any],
    glideslope_deg: float = 3.5,
) -> Dict[str, Any]:
    """Compute segmented LSO evaluation, final grade, points, and debrief notes."""
    status = str(recovery.get("status", "APPROACH"))
    wire = recovery.get("wire_caught")
    ramp_clear = recovery.get("ramp_clearance_m")
    td_sink = recovery.get("touchdown_sink_rel_ms")
    td_lat = recovery.get("touchdown_lat_m")
    td_aoa = recovery.get("touchdown_aoa_deg")
    deck_vz_td = recovery.get("deck_vz_at_td_ms")

    samples = _extract_approach_samples(flight_log)

    # Track peak predictive DMC shift if COMP was active
    comp_values = [float(s.get("z_comp_m", 0.0)) for s in samples]
    peak_comp = max(comp_values, key=abs) if comp_values else 0.0

    # Find exact ramp crossing sample (first time s_fwd_m >= 0.0)
    ramp_cross_t: Optional[float] = None
    ramp_vz_at_cross: Optional[float] = None
    for s in samples:
        if float(s.get("s_fwd_m", -999.0)) >= 0.0:
            ramp_cross_t = float(s["t"])
            ramp_vz_at_cross = float(s.get("ramp_vz_up_ms", 0.0))
            break

    # Final-approach accuracy window (20 m to 600 m from TD)
    final_win = [s for s in samples if 20.0 <= float(s.get("dist_to_td_m", -999.0)) <= 600.0]
    gs_rms_deg = _rms([_effective_gs_metrics(s)[1] for s in final_win])
    aoa_rms_deg = _rms([float(s.get("aoa_deg", ON_SPEED_AOA_DEG)) - ON_SPEED_AOA_DEG for s in final_win])
    lat_rms_m = _rms([float(s.get("lat_offset_m", 0.0)) for s in final_win])

    ic_ar = [s for s in samples if 25.0 <= float(s.get("dist_to_td_m", -999.0)) <= 450.0]
    max_sink_ic_ar = abs(min((float(s.get("sink_rate_ms", 0.0)) for s in ic_ar), default=0.0))

    # Build 5-phase breakdown
    phase_results: List[Dict[str, Any]] = []
    shorthand_parts: List[str] = []
    major_dev_count = 0

    for code, label, lo_d, hi_d in PHASE_DEFS:
        seg = [s for s in samples if lo_d <= float(s.get("dist_to_td_m", -999.0)) < hi_d]
        calls = _evaluate_phase_calls(code, seg)

        if code == "IW":
            if status == "TRAPPED" and wire:
                calls.append(f"{wire}W")
            elif status == "BOLTER":
                calls.append("B")
            elif status == "RAMP_STRIKE":
                calls.append("RS")
            elif status == "HARD_LANDING":
                calls.append("HL")
            elif status == "WAVE_OFF":
                calls.append("WO")

        if code in ("IM", "IC", "AR"):
            major_dev_count += sum(
                1 for c in calls if c in ("LO", "_LO_", "H", "_H_", "SL", "F", "LUL", "LUR", "DN", "EG")
            )

        display_calls = calls if calls else (["OK"] if seg else ["--"])
        shorthand_parts.append(f"{code}:{' '.join(display_calls)}")

        phase_results.append(
            {
                "code": code,
                "label": label,
                "calls": display_calls,
                "sample_count": len(seg),
                "gs_mean_m": round(_mean([_effective_gs_metrics(s)[0] for s in seg]), 2) if seg else None,
                "aoa_mean_deg": round(_mean([float(s.get("aoa_deg", 0.0)) for s in seg]), 2) if seg else None,
                "lat_mean_m": round(_mean([float(s.get("lat_offset_m", 0.0)) for s in seg]), 2) if seg else None,
            }
        )

    notes: List[str] = []
    points: Optional[float] = 0.0
    grade_code = "C"
    grade_label = "Cut Pass"

    if status == "RAMP_STRIKE":
        grade_code, grade_label, points = "C", "Cut Pass — Ramp Strike", 0.0
        notes.append(
            f"Tailhook struck the stern ramp ({ramp_clear:.2f} m clearance)." if ramp_clear is not None
            else "Aircraft impacted below the stern ramp lip."
        )
        notes.append("Keep the meatball centered or high in close; add throttle early when sinking low.")

    elif status == "HARD_LANDING":
        grade_code, grade_label, points = "C", "Cut Pass — Hard Landing", 0.0
        notes.append(
            f"Relative touchdown sink rate ({td_sink:.2f} m/s) exceeded the 7.20 m/s gear limit."
            if td_sink is not None else "Relative touchdown sink rate exceeded structural landing-gear limits."
        )
        if deck_vz_td is not None and deck_vz_td > 0.4:
            notes.append(f"Carrier deck was heaving upward (+{deck_vz_td:.2f} m/s), compounding closing speed.")

    elif status == "WATER_IMPACT":
        grade_code, grade_label, points = "C", "Cut Pass — Water Impact", 0.0
        notes.append("Aircraft descended below sea level prior to reaching the angled flight deck.")
        notes.append("Monitor radar altitude and the amber IFLOLS ball inside 500 m range.")

    elif status == "WAVE_OFF":
        grade_code, grade_label, points = "WO", "Wave-Off (No Trap)", None
        notes.append("Cleared over the landing wires without touching down.")
        notes.append("Fly the amber meatball down to the deck and maintain on-speed ~9.1 deg AoA.")

    elif status == "BOLTER":
        grade_code, grade_label, points = "B", "Bolter (Go-Around)", 2.0
        notes.append("Main gear touched down past Wire #4 or failed to snag an arresting cable.")
        notes.append("Use [F] MIL full power on touchdown reflex and avoid floating high past the ramp.")

    elif status == "TRAPPED":
        pts = 4.0

        if wire in (1, 4):
            pts -= 0.5
            notes.append(
                "Caught Wire #1 (early/low margin over stern ramp). Aim between Wires #2 and #3."
                if wire == 1
                else "Caught Wire #4 (long touchdown past ideal target). Tighten glideslope control in close."
            )
        else:
            notes.append(f"Caught target Wire #{wire} cleanly on the angled deck.")

        if abs(peak_comp) >= 0.15:
            notes.append(
                f"Predictive DMC shifted the glideslope by {peak_comp:+.2f} m to track the moving deck."
            )

        # Glideslope discipline
        if gs_rms_deg > 0.35:
            pts -= 0.75
            notes.append(f"Glideslope RMS error was wide ({gs_rms_deg:.2f} deg vs {glideslope_deg:.1f} deg beam).")
        elif gs_rms_deg > 0.20:
            pts -= 0.35
        elif gs_rms_deg > 0.12:
            pts -= 0.15

        # Ramp clearance safety margin
        if ramp_clear is not None:
            if ramp_clear < 1.2:
                pts -= 0.75
                notes.append(f"Tight hook-to-ramp clearance ({ramp_clear:.2f} m); low margin over the stern.")
            elif ramp_clear < 2.0:
                pts -= 0.30
                notes.append(f"Moderate hook-to-ramp clearance ({ramp_clear:.2f} m).")
            else:
                notes.append(f"Strong hook-to-ramp clearance ({ramp_clear:.2f} m).")

        # Relative sink rate
        if td_sink is not None:
            if td_sink > 5.8:
                pts -= 0.75
                notes.append(f"Firm touchdown sink rate ({td_sink:.2f} m/s relative to deck).")
            elif td_sink > 4.9:
                pts -= 0.35
            else:
                notes.append(f"Controlled touchdown sink rate ({td_sink:.2f} m/s relative to deck).")

        # AoA & lateral lineup
        if td_aoa is not None:
            aoa_err = abs(td_aoa - ON_SPEED_AOA_DEG)
            if aoa_err > 2.2:
                pts -= 0.50
                notes.append(f"Touchdown AoA ({td_aoa:.1f} deg) drifted off the 9.1 deg on-speed target.")
            elif aoa_err > 1.2:
                pts -= 0.25

        if td_lat is not None:
            if abs(td_lat) > 5.0:
                pts -= 0.50
                notes.append(f"Off-centerline touchdown ({td_lat:+.2f} m lateral offset).")
            elif abs(td_lat) > 2.5:
                pts -= 0.25

        pts -= min(0.60, major_dev_count * 0.10)
        pts = round(max(0.0, min(4.0, pts)), 2)
        points = pts

        if pts >= 3.85 and wire in (2, 3):
            grade_code, grade_label = "_OK_", "Perfect Pass (Underlined OK)"
        elif pts >= 3.35:
            grade_code, grade_label = "OK", "Fair Pass"
        elif pts >= 2.65:
            grade_code, grade_label = "(OK)", "Fair / Minor Deviations"
        elif pts >= 1.85:
            grade_code, grade_label = "--", "No-Grade (Below Average)"
        else:
            grade_code, grade_label = "C", "Cut Pass (Unsafe Margins)"

    if not notes:
        notes.append("Review the glideslope and lineup plots below to refine your next approach.")

    return {
        "grade_code": grade_code,
        "grade_label": grade_label,
        "points": points,
        "shorthand": " | ".join(shorthand_parts),
        "glideslope_deg": glideslope_deg,
        "gs_rms_deg": round(gs_rms_deg, 3),
        "aoa_rms_deg": round(aoa_rms_deg, 2),
        "lat_rms_m": round(lat_rms_m, 2),
        "max_sink_ic_ar_ms": round(max_sink_ic_ar, 2),
        "ramp_crossing_t": round(ramp_cross_t, 2) if ramp_cross_t is not None else None,
        "ramp_vz_at_cross_ms": round(ramp_vz_at_cross, 2) if ramp_vz_at_cross is not None else None,
        "phases": phase_results,
        "notes": notes,
    }