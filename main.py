#!/usr/bin/env python3
"""
UAV Flight Simulator — entry point.

Run with:
    python main.py           # launch the GUI
    python main.py --headless  # run Square Pattern scenario and save plots
"""

import argparse
import sys
import os

# Make project root importable from any working directory
sys.path.insert(0, os.path.dirname(__file__))


def _run_headless():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from simulation.simulator import Simulator
    from visualization.plotter import FlightPlotter

    print("Running headless simulation (Square Pattern, 500 m, 30 m/s, 150 s)…")
    sim = Simulator(dt=0.01)
    waypoints = [(1200, 0, 500), (1200, 1200, 500), (0, 1200, 500), (0, 0, 500)]
    result = sim.run(duration=150, waypoints=waypoints, altitude=500, speed=30)

    plotter = FlightPlotter(result)
    fig1 = plotter.plot_overview()
    fig2 = plotter.plot_ground_track()

    os.makedirs("output", exist_ok=True)
    fig1.savefig("output/telemetry.png", dpi=150, bbox_inches="tight",
                 facecolor=fig1.get_facecolor())
    fig2.savefig("output/ground_track.png", dpi=150, bbox_inches="tight",
                 facecolor=fig2.get_facecolor())
    plt.close("all")

    summary = result.summary()
    print("\n── Flight Summary ─────────────────────────")
    for k, v in summary.items():
        print(f"  {k:<20}: {v:.2f}")
    print("\nPlots saved to output/")


def _run_gui():
    from gui.app import App
    app = App()
    app.mainloop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="UAV Flight Simulator")
    parser.add_argument("--headless", action="store_true",
                        help="Run without GUI and save plots to output/")
    args = parser.parse_args()

    if args.headless:
        _run_headless()
    else:
        _run_gui()
