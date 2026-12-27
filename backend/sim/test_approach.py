"""
VRODH // Phase 2 End-to-End 6-DOF Carrier Approach & Wire Arrestment Test
"""

import math
from aircraft import NavalFighter
from arresting import ArrestingEngine
from carrier_deck import CarrierDeck, DEG_TO_RAD, KTS_TO_MS


def main():
    dt = 1.0 / 60.0
    deck = CarrierDeck(sea_state=4, ship_speed_kts=16.0, natural_wind_kts=12.0)
    jet = NavalFighter(dt=dt)
    arrest = ArrestingEngine()

    jet.reset_on_approach(deck, distance_from_td_m=1150.0, init_ias_kts=150.0)

    print("VRODH // Phase 2 6-DOF Carrier Approach & Arresting Wire Test (Sea State 4)")
    print(
        f"{'T(s)':>5} | {'DIST(m)':>7} | {'ALT(m)':>6} | {'IAS(kt)':>7} | "
        f"{'AoA':>5} | {'PITCH':>6} | {'SINK':>6} | {'DEV(m)':>6} | {'BALL':>6} | {'LAT(m)':>6} | {'STATUS'}"
    )
    print("-" * 101)

    prev_lat = jet.get_state(deck)["lat_offset_m"]
    gs_tan = math.tan(deck.glideslope_deg * DEG_TO_RAD)
    sink_int = 0.0

    for step in range(60 * 35):  # Max 35 seconds
        if arrest.result.status == "TRAPPED":
            state = jet.step_arrested(
                deck,
                arrest.rollout_s,
                arrest.rollout_lat,
                arrest.rollout_speed_rel,
            )
            res = arrest.update(state, deck, dt)
        else:
            curr = jet.get_state(deck)
            lat_vel = (curr["lat_offset_m"] - prev_lat) / dt if step > 0 else 0.0
            prev_lat = curr["lat_offset_m"]

            # 1. Linear beam-deviation sink command (authentic ACLS vertical channel)
            v_closing = max(25.0, curr["groundspeed_kts"] * KTS_TO_MS - deck.ship_speed_ms)
            nominal_sink_ms = -(v_closing * gs_tan)
            desired_sink_ms = max(-6.0, min(1.0, nominal_sink_ms - 0.55 * curr["gs_dev_m"]))

            # 2. PI pitch command tracks vertical path; throttle holds 150 kt IAS
            sink_err = desired_sink_ms - curr["sink_rate_ms"]
            sink_int = max(-3.0, min(3.0, sink_int + sink_err * dt))
            pitch_cmd_deg = 6.5 + 1.05 * sink_err + 0.45 * sink_int

            throttle_cmd = 0.22 + 0.022 * (150.0 - curr["ias_kts"]) - 0.008 * curr["gs_dev_m"]
            throttle_cmd = max(0.02, min(0.70, throttle_cmd))

            # 3. PD lateral lineup hold
            roll_cmd_deg = max(-18.0, min(18.0, -0.50 * curr["lat_offset_m"] - 1.8 * lat_vel))

            state = jet.step(
                deck,
                override_pitch_deg=pitch_cmd_deg,
                override_roll_deg=roll_cmd_deg,
                override_throttle=throttle_cmd,
            )
            res = arrest.update(state, deck, dt)

        if step % 60 == 0 or res.status != "APPROACH":
            if step % 30 == 0 or res.is_terminal:
                print(
                    f"{state['t']:5.1f} | {state['dist_to_td_m']:7.1f} | {state['alt_msl_m']:6.2f} | "
                    f"{state['ias_kts']:7.1f} | {state['aoa_deg']:5.2f} | {state['pitch_deg']:6.2f} | "
                    f"{state['sink_rate_ms']:6.2f} | {state['gs_dev_m']:+6.2f} | {state['meatball_norm']:+6.2f} | "
                    f"{state['lat_offset_m']:+6.2f} | {res.status}"
                )
            if res.is_terminal:
                break

    print("\n--- RECOVERY TELEMETRY SUMMARY ---")
    for k, v in arrest.result.to_dict().items():
        print(f"  {k:<24}: {v}")


if __name__ == "__main__":
    main()