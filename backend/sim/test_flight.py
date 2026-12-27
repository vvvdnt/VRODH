import jsbsim

FT_TO_M = 0.3048


def main():
    fdm = jsbsim.FGFDMExec(jsbsim.get_default_root_dir())
    fdm.set_debug_level(0)

    if not fdm.load_model("f16"):
        raise RuntimeError("Failed to load JSBSim 'f16' model.")

    # Fixed 60 Hz physics tick
    fdm.set_dt(1.0 / 60.0)

    # Initial conditions: 3/4-mile carrier approach
    fdm["ic/h-sl-ft"] = 400.0        # ~122 m altitude
    fdm["ic/vc-kts"] = 145.0         # Approach airspeed (knots)
    fdm["ic/gamma-deg"] = -3.5       # Standard 3.5-deg glideslope
    fdm["ic/psi-true-deg"] = 0.0     # Heading due North
    fdm["ic/phi-deg"] = 0.0          # Wings level
    fdm["ic/theta-deg"] = 6.0        # Initial nose-up pitch

    fdm.run_ic()

    # Engine running, mid-approach throttle, landing gear deployed
    fdm["propulsion/set-running"] = -1
    fdm["fcs/throttle-cmd-norm"] = 0.65
    fdm["gear/gear-cmd-norm"] = 1.0

    print("VRODH // 6-DOF JSBSim 60Hz Sanity Check")
    print(
        f"{'TIME(s)':>7} | {'ALT(m)':>7} | {'IAS(kt)':>7} | "
        f"{'AoA(deg)':>8} | {'PITCH':>7} | {'SINK(m/s)':>9} | {'THRUST(lbf)':>11}"
    )
    print("-" * 74)

    for step in range(601):
        if step % 60 == 0:
            t = fdm.get_sim_time()
            alt_m = fdm["position/h-sl-ft"] * FT_TO_M
            ias_kt = fdm["velocities/vc-kts"]
            aoa_deg = fdm["aero/alpha-deg"]
            pitch_deg = fdm["attitude/theta-deg"]
            sink_ms = fdm["velocities/h-dot-fps"] * FT_TO_M
            thrust_lbf = fdm["propulsion/engine[0]/thrust-lbs"]

            print(
                f"{t:7.2f} | {alt_m:7.2f} | {ias_kt:7.2f} | "
                f"{aoa_deg:8.2f} | {pitch_deg:7.2f} | {sink_ms:9.2f} | {thrust_lbf:11.1f}"
            )

        fdm.run()


if __name__ == "__main__":
    main()