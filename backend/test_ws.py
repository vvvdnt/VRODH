"""
VRODH // Phase 3 Live WebSocket 60 Hz Verification Client
Connects to ws://127.0.0.1:8000/ws/sim, enables ACLS autopilot, flies a real-time
Sea State 4 approach, and verifies the terminal run_complete debrief payload.
"""

import asyncio
import json
import time
import websockets


async def main():
    url = "ws://127.0.0.1:8000/ws/sim"
    print(f"Connecting to {url} ...")

    async with websockets.connect(url) as ws:
        # Receive initial paused spawn snapshot
        init_msg = json.loads(await ws.recv())
        print(
            f"Connected! Initial state: paused={init_msg['paused']}, "
            f"sea_state={init_msg['sea_state']}, dist={init_msg['aircraft']['dist_to_td_m']} m"
        )

        # Turn on ACLS and unpause the simulation
        await ws.send(json.dumps({"type": "set_acls", "enabled": True}))
        await ws.send(json.dumps({"type": "set_paused", "paused": False}))

        t_start = time.perf_counter()
        packet_count = 0
        last_print = 0.0

        while True:
            raw = await ws.recv()
            msg = json.loads(raw)

            if msg["type"] == "telemetry":
                packet_count += 1
                sim_t = msg["sim_time"]
                if sim_t - last_print >= 2.0:
                    last_print = sim_t
                    ac = msg["aircraft"]
                    rec = msg["recovery"]
                    print(
                        f"t={sim_t:5.1f}s | dist={ac['dist_to_td_m']:6.1f}m | "
                        f"IAS={ac['ias_kts']:5.1f}kt | AoA={ac['aoa_deg']:4.2f}° | "
                        f"dev={ac['gs_dev_m']:+5.2f}m | {rec['status']}"
                    )

            elif msg["type"] == "run_complete":
                elapsed = time.perf_counter() - t_start
                hz = packet_count / max(0.001, elapsed)
                print("\n--- RUN COMPLETE EVENT RECEIVED ---")
                print(f"  Wall clock elapsed : {elapsed:.2f} s")
                print(f"  Packets received   : {packet_count} (~{hz:.1f} Hz)")
                print(f"  Flight log samples : {msg['sample_count']}")
                for k, v in msg["recovery"].items():
                    print(f"  {k:<22}: {v}")
                break


if __name__ == "__main__":
    asyncio.run(main())