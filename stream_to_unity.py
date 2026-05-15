#!/usr/bin/env python3
"""
Real-time UAV simulation streamed to Unity via UDP.

Usage:
    python stream_to_unity.py                    # default: Square Pattern
    python stream_to_unity.py --scenario orbit   # orbit scenario
    python stream_to_unity.py --speed 2.0        # 2× playback speed
    python stream_to_unity.py --host 192.168.1.5 # remote Unity instance

Unity must have UavReceiver.cs running and listening on port 5005.
"""

import argparse
import sys
import os
import time
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from simulation.simulator import Simulator
from networking.udp_sender import UdpSender


SCENARIOS = {
    "straight": None,
    "square":   [(1200, 0, 500), (1200, 1200, 500), (0, 1200, 500), (0, 0, 500)],
    "triangle": None,   # built below
    "orbit":    None,   # built below
    "figure8":  None,   # built below
}


def _build_waypoints(name: str, alt: float):
    if name == "square":
        return [(1200, 0, alt), (1200, 1200, alt), (0, 1200, alt), (0, 0, alt)]
    if name == "triangle":
        r, a = 800, [np.radians(a) for a in (90, 210, 330)]
        return [(r*np.cos(x), r*np.sin(x), alt) for x in a]
    if name == "orbit":
        R, N = 600, 16
        angles = np.linspace(0, 2*np.pi, N, endpoint=False)
        return [(R*np.cos(a), R*np.sin(a), alt) for a in angles]
    if name == "figure8":
        R, N = 450, 24
        tv = np.linspace(0, 2*np.pi, N, endpoint=False)
        return [(R*np.sin(t), R*np.sin(t)*np.cos(t), alt) for t in tv]
    return None   # straight


def main():
    parser = argparse.ArgumentParser(description="Stream UAV sim to Unity")
    parser.add_argument("--host",     default="127.0.0.1")
    parser.add_argument("--port",     type=int, default=5005)
    parser.add_argument("--scenario", default="square",
                        choices=list(SCENARIOS.keys()))
    parser.add_argument("--altitude", type=float, default=500.0)
    parser.add_argument("--speed",    type=float, default=30.0,
                        help="Airspeed in m/s")
    parser.add_argument("--duration", type=float, default=300.0)
    parser.add_argument("--timescale", type=float, default=1.0,
                        help="Playback speed multiplier (>1 = faster than real-time)")
    parser.add_argument("--dt",       type=float, default=0.02,
                        help="Simulation step (s). Also sets UDP send rate.")
    args = parser.parse_args()

    sim = Simulator(dt=args.dt)
    waypoints = _build_waypoints(args.scenario, args.altitude)
    state = sim.initial_state(altitude=args.altitude, speed=args.speed)

    sim.autopilot.target_altitude = args.altitude
    sim.autopilot.target_speed    = args.speed
    if waypoints:
        ned_wps = [(wp[0], wp[1], -wp[2]) for wp in waypoints]
        sim.autopilot.set_waypoints(ned_wps)

    n_steps   = int(args.duration / args.dt)
    wall_dt   = args.dt / args.timescale   # real wall-clock time per step

    print(f"Streaming to {args.host}:{args.port}  "
          f"scenario={args.scenario}  "
          f"timescale={args.timescale}×  "
          f"duration={args.duration}s")
    print("Press Ctrl-C to stop.\n")

    with UdpSender(args.host, args.port) as udp:
        t = 0.0
        for i in range(n_steps):
            wall_start = time.perf_counter()

            controls = sim.autopilot.compute(state)
            udp.send(t, state, controls)
            state = sim.uav.step(state, controls, args.dt)
            t += args.dt

            if not np.all(np.isfinite(state)):
                print(f"Simulation diverged at t={t:.2f}s — resetting.")
                state = sim.initial_state(args.altitude, args.speed)
                sim.autopilot._wp_idx = 0

            # Log every 5 s
            if i % int(5.0 / args.dt) == 0:
                alt = -state[2]
                V   = np.sqrt(state[3]**2 + state[4]**2 + state[5]**2)
                print(f"t={t:6.1f}s  alt={alt:.0f}m  V={V:.1f}m/s  "
                      f"hdg={np.degrees(state[8]):.0f}°  "
                      f"roll={np.degrees(state[6]):.1f}°")

            # Pace to wall clock
            elapsed = time.perf_counter() - wall_start
            sleep   = wall_dt - elapsed
            if sleep > 0:
                time.sleep(sleep)

    print("\nDone.")


if __name__ == "__main__":
    main()
