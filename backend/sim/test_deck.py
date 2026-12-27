import numpy as np
from carrier_deck import CarrierDeck


def main():
    print("VRODH // Phase 1 Carrier Deck Sea-State Benchmark (60s window)")
    print(
        f"{'SEA STATE':<24} | {'WOD(kt)':>7} | {'RAMP MIN(m)':>11} | "
        f"{'RAMP MAX(m)':>11} | {'TOTAL SWING':>11} | {'PEAK Vz(m/s)':>12}"
    )
    print("-" * 92)

    times = np.linspace(0.0, 60.0, 601)

    for level in (3, 4, 5):
        deck = CarrierDeck(sea_state=level, ship_speed_kts=16.0, natural_wind_kts=12.0)
        ramp_alts = []
        ramp_vzs = []

        for t in times:
            snap = deck.snapshot(float(t))
            ramp_alts.append(snap["ramp_alt_m"])
            ramp_vzs.append(abs(snap["ramp_vz_up_ms"]))

        min_alt = min(ramp_alts)
        max_alt = max(ramp_alts)
        swing = max_alt - min_alt
        peak_vz = max(ramp_vzs)

        print(
            f"{deck.profile.label:<24} | {deck.wod_kts:7.1f} | {min_alt:11.2f} | "
            f"{max_alt:11.2f} | {swing:9.2f} m | {peak_vz:10.2f}"
        )

    # Coordinate round-trip sanity check (World -> Strip -> Verify Wire #3 sits at s=70.0m, lat=0, h=0)
    deck = CarrierDeck(sea_state=5)
    t_check = 12.5
    wire3_mid_body = 0.5 * (deck.wires_body[2][0] + deck.wires_body[2][1])
    wire3_mid_world = deck.body_to_world(wire3_mid_body, t_check)
    s_fwd, lat, height = deck.world_to_strip_coords(wire3_mid_world, t_check)

    print("\nWire #3 World->Strip Round-Trip Check at t=12.5s (Sea State 5):")
    print(f"  Expected: s=70.000 m, lat=0.000 m, height=0.000 m")
    print(f"  Computed: s={s_fwd:.3f} m, lat={lat:.3f} m, height={height:.3f} m")


if __name__ == "__main__":
    main()