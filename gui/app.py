from __future__ import annotations

import threading
import tkinter as tk
from tkinter import ttk, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

from simulation.simulator import Simulator
from visualization.plotter import FlightPlotter

# ── Theme ──────────────────────────────────────────────────────────────
C = {
    "bg":       "#0d1117",
    "panel":    "#161b22",
    "border":   "#30363d",
    "accent":   "#00d4aa",
    "text":     "#c9d1d9",
    "muted":    "#8b949e",
    "btn_bg":   "#238636",
    "btn_fg":   "#ffffff",
    "entry_bg": "#21262d",
}


class LabeledEntry(tk.Frame):
    """Label + Entry pair with consistent dark styling."""

    def __init__(self, parent, label: str, default: str, **kw):
        super().__init__(parent, bg=C["panel"], **kw)
        tk.Label(self, text=label, bg=C["panel"], fg=C["muted"],
                 font=("Helvetica", 9), anchor="w", width=18).pack(side="left")
        self.var = tk.StringVar(value=default)
        tk.Entry(
            self, textvariable=self.var, width=9,
            bg=C["entry_bg"], fg=C["accent"], insertbackground=C["accent"],
            relief="flat", font=("Courier", 10), bd=4,
        ).pack(side="right")

    def get(self) -> str:
        return self.var.get()


class App(tk.Tk):
    """Main application window."""

    _SCENARIOS = {
        "Straight & Level":    None,
        "Square Pattern":      "_wp_square",
        "Triangular Circuit":  "_wp_triangle",
        "Orbit (circle)":      "_wp_orbit",
        "Figure-8":            "_wp_figure8",
    }

    def __init__(self):
        super().__init__()
        self.title("UAV Flight Simulator")
        self.geometry("1320x820")
        self.configure(bg=C["bg"])
        self.resizable(True, True)

        self._result = None
        self._build_ui()
        self._apply_ttk_style()

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        # ---- Left control panel ----
        left = tk.Frame(self, bg=C["panel"], width=300)
        left.pack(side="left", fill="y", padx=(8, 0), pady=8)
        left.pack_propagate(False)

        tk.Label(left, text="UAV Flight Simulator", bg=C["panel"],
                 fg=C["accent"], font=("Helvetica", 15, "bold")).pack(pady=(18, 2))
        tk.Label(left, text="6-DOF Fixed-Wing Dynamics Engine",
                 bg=C["panel"], fg=C["muted"], font=("Helvetica", 8)).pack(pady=(0, 14))

        sep = tk.Frame(left, bg=C["border"], height=1)
        sep.pack(fill="x", padx=12, pady=(0, 10))

        # Parameter entries
        tk.Label(left, text="SIMULATION PARAMETERS", bg=C["panel"],
                 fg=C["muted"], font=("Helvetica", 8, "bold")).pack(anchor="w", padx=16)

        self._entries: dict[str, LabeledEntry] = {}
        params = [
            ("Duration (s)",    "duration",  "150"),
            ("Altitude (m)",    "altitude",  "500"),
            ("Airspeed (m/s)",  "speed",     "30"),
            ("Heading (°)",     "heading",   "0"),
        ]
        for label, key, default in params:
            e = LabeledEntry(left, label, default)
            e.pack(fill="x", padx=14, pady=3)
            self._entries[key] = e

        sep2 = tk.Frame(left, bg=C["border"], height=1)
        sep2.pack(fill="x", padx=12, pady=10)

        # Scenario selector
        tk.Label(left, text="MISSION SCENARIO", bg=C["panel"],
                 fg=C["muted"], font=("Helvetica", 8, "bold")).pack(anchor="w", padx=16)
        self._scenario = tk.StringVar(value="Square Pattern")
        cb = ttk.Combobox(left, textvariable=self._scenario,
                          values=list(self._SCENARIOS.keys()), state="readonly", width=26)
        cb.pack(padx=14, pady=(4, 12))

        # Run button
        self._btn = tk.Button(
            left, text="▶   Run Simulation",
            bg=C["btn_bg"], fg=C["btn_fg"],
            font=("Helvetica", 11, "bold"),
            relief="flat", cursor="hand2",
            activebackground="#2ea043", activeforeground="white",
            command=self._run,
        )
        self._btn.pack(fill="x", padx=14, pady=(0, 6))

        # Progress bar
        self._progress = ttk.Progressbar(left, length=272, mode="determinate")
        self._progress.pack(padx=14, pady=(0, 6))

        # Status
        self._status_var = tk.StringVar(value="Ready.")
        tk.Label(left, textvariable=self._status_var, bg=C["panel"],
                 fg=C["muted"], font=("Helvetica", 8), wraplength=260).pack(padx=10)

        sep3 = tk.Frame(left, bg=C["border"], height=1)
        sep3.pack(fill="x", padx=12, pady=10)

        # Stats
        self._stats_var = tk.StringVar(value="")
        tk.Label(left, textvariable=self._stats_var, bg=C["panel"],
                 fg=C["text"], font=("Courier", 8), justify="left").pack(
            anchor="w", padx=16)

        # ---- Right plot area ----
        right = tk.Frame(self, bg=C["bg"])
        right.pack(side="right", fill="both", expand=True, padx=8, pady=8)

        self._tabs = ttk.Notebook(right)
        self._tabs.pack(fill="both", expand=True)

        self._tab_telem = tk.Frame(self._tabs, bg=C["bg"])
        self._tab_track = tk.Frame(self._tabs, bg=C["bg"])
        self._tabs.add(self._tab_telem, text="  Telemetry Dashboard  ")
        self._tabs.add(self._tab_track, text="  Ground Track  ")

        # Placeholder
        tk.Label(self._tab_telem, text="Configure parameters and press  ▶ Run Simulation",
                 bg=C["bg"], fg=C["muted"], font=("Helvetica", 13)).place(
            relx=0.5, rely=0.5, anchor="center")

    def _apply_ttk_style(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TNotebook",       background=C["bg"],    borderwidth=0)
        style.configure("TNotebook.Tab",   background=C["panel"], foreground=C["muted"],
                        padding=[12, 5])
        style.map("TNotebook.Tab",
                  background=[("selected", C["bg"])],
                  foreground=[("selected", C["accent"])])
        style.configure("TCombobox", fieldbackground=C["entry_bg"],
                        background=C["entry_bg"], foreground=C["text"],
                        selectbackground=C["entry_bg"])
        style.configure("Horizontal.TProgressbar",
                        troughcolor=C["entry_bg"], background=C["accent"])

    # ------------------------------------------------------------------
    # Scenario waypoint generators
    # ------------------------------------------------------------------

    def _wp_square(self, alt: float) -> list:
        s = 1200
        return [(s, 0, alt), (s, s, alt), (0, s, alt), (0, 0, alt)]

    def _wp_triangle(self, alt: float) -> list:
        r = 800
        angles = [np.radians(a) for a in (90, 210, 330)]
        return [(r * np.cos(a), r * np.sin(a), alt) for a in angles]

    def _wp_orbit(self, alt: float) -> list:
        R, N = 600, 16
        angles = np.linspace(0, 2 * np.pi, N, endpoint=False)
        return [(R * np.cos(a), R * np.sin(a), alt) for a in angles]

    def _wp_figure8(self, alt: float) -> list:
        R, N = 450, 24
        t_vals = np.linspace(0, 2 * np.pi, N, endpoint=False)
        return [(R * np.sin(t), R * np.sin(t) * np.cos(t), alt) for t in t_vals]

    def _get_waypoints(self, scenario: str, altitude: float) -> list | None:
        method_name = self._SCENARIOS.get(scenario)
        if method_name:
            return getattr(self, method_name)(altitude)
        return None

    # ------------------------------------------------------------------
    # Simulation runner
    # ------------------------------------------------------------------

    def _run(self) -> None:
        try:
            duration = float(self._entries["duration"].get())
            altitude = float(self._entries["altitude"].get())
            speed    = float(self._entries["speed"].get())
            heading  = float(self._entries["heading"].get())
        except ValueError:
            messagebox.showerror("Input Error", "Please enter valid numeric values.")
            return

        self._btn.config(state="disabled")
        self._progress["value"] = 0
        self._status_var.set("Simulating…")
        self._stats_var.set("")

        waypoints = self._get_waypoints(self._scenario.get(), altitude)
        sim = Simulator(dt=0.01)

        def _progress(t, total):
            self.after(0, lambda: self._progress.configure(value=t / total * 100))

        def _worker():
            result = sim.run(
                duration=duration,
                waypoints=waypoints,
                altitude=altitude,
                speed=speed,
                heading=np.radians(heading),
                progress_callback=_progress,
            )
            self.after(0, lambda: self._on_done(result))

        threading.Thread(target=_worker, daemon=True).start()

    def _on_done(self, result) -> None:
        self._result = result
        plotter = FlightPlotter(result)

        self._replace_canvas(self._tab_telem, plotter.plot_overview())
        self._replace_canvas(self._tab_track, plotter.plot_ground_track())

        s = result.summary()
        self._stats_var.set(
            f"{'─'*28}\n"
            f"  Distance   : {s['distance_m']:>8.0f} m\n"
            f"  Avg Alt    : {s['avg_altitude_m']:>8.0f} m\n"
            f"  Max Alt    : {s['max_altitude_m']:>8.0f} m\n"
            f"  Avg Speed  : {s['avg_speed_ms']:>7.1f} m/s\n"
            f"  Max Roll   : {s['max_roll_deg']:>7.1f} °\n"
            f"  Max Pitch  : {s['max_pitch_deg']:>7.1f} °\n"
            f"{'─'*28}"
        )
        self._status_var.set(f"Done — {s['duration_s']:.0f} s simulated.")
        self._progress["value"] = 100
        self._btn.config(state="normal")

    def _replace_canvas(self, frame: tk.Frame, fig) -> None:
        for widget in frame.winfo_children():
            widget.destroy()
        canvas = FigureCanvasTkAgg(fig, master=frame)
        canvas.draw()
        toolbar = NavigationToolbar2Tk(canvas, frame)
        toolbar.update()
        toolbar.configure(bg=C["bg"])
        canvas.get_tk_widget().pack(fill="both", expand=True)
