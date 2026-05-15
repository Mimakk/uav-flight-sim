from __future__ import annotations

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from mpl_toolkits.mplot3d.art3d import Line3DCollection
from matplotlib.collections import LineCollection

# ── Colour palette ────────────────────────────────────────────────────
BG_DARK   = "#0d1117"
BG_PANEL  = "#161b22"
GRID_CLR  = "#21262d"
TICK_CLR  = "#8b949e"

PALETTE = {
    "altitude":  "#00d4aa",
    "airspeed":  "#ffd166",
    "roll":      "#ef476f",
    "pitch":     "#06d6a0",
    "heading":   "#118ab2",
    "yaw_rate":  "#c77dff",
    "throttle":  "#f4a261",
}


def _style_ax(ax, ylabel: str, color: str) -> None:
    ax.set_facecolor(BG_PANEL)
    for spine in ax.spines.values():
        spine.set_color(GRID_CLR)
    ax.tick_params(colors=TICK_CLR, labelsize=7)
    ax.xaxis.label.set_color(TICK_CLR)
    ax.yaxis.label.set_color(color)
    ax.set_ylabel(ylabel, fontsize=7)
    ax.set_xlabel("Time (s)", fontsize=7)
    ax.grid(True, color=GRID_CLR, linewidth=0.6)


class FlightPlotter:
    """Produces publication-quality flight data visualisations."""

    def __init__(self, result) -> None:
        self.result = result
        self.t = result.t
        self.S = result.S

    # ------------------------------------------------------------------
    # Telemetry dashboard
    # ------------------------------------------------------------------

    def plot_overview(self) -> plt.Figure:
        """3-D trajectory + six telemetry panels."""
        fig = plt.figure(figsize=(17, 9), facecolor=BG_DARK)
        gs  = gridspec.GridSpec(3, 3, figure=fig, hspace=0.55, wspace=0.38,
                                left=0.06, right=0.97, top=0.92, bottom=0.08)

        # --- 3-D trajectory (left column spans all rows) ----
        ax3d = fig.add_subplot(gs[:, 0], projection="3d")
        self._draw_3d(ax3d)

        # --- Telemetry panels (2×3 right grid) ----
        S, t = self.S, self.t
        V = np.sqrt(S[:, 3]**2 + S[:, 4]**2 + S[:, 5]**2)

        panels = [
            (0, 1, "Altitude (m)",      -S[:, 2],              "altitude"),
            (0, 2, "Airspeed (m/s)",     V,                     "airspeed"),
            (1, 1, "Roll φ (°)",         np.degrees(S[:, 6]),   "roll"),
            (1, 2, "Pitch θ (°)",        np.degrees(S[:, 7]),   "pitch"),
            (2, 1, "Heading ψ (°)",      np.degrees(S[:, 8]),   "heading"),
            (2, 2, "Throttle",
             [c.get("throttle", 0) for c in self.result.controls],          "throttle"),
        ]

        for row, col, label, data, key in panels:
            ax = fig.add_subplot(gs[row, col])
            color = PALETTE[key]
            _style_ax(ax, label, color)
            ax.plot(t, data, color=color, linewidth=1.1)

        fig.suptitle("UAV Flight Simulation — Telemetry Dashboard",
                     color="white", fontsize=13, fontweight="bold")
        return fig

    # ------------------------------------------------------------------
    # Ground track
    # ------------------------------------------------------------------

    def plot_ground_track(self) -> plt.Figure:
        fig, ax = plt.subplots(figsize=(8, 8), facecolor=BG_DARK)
        ax.set_facecolor(BG_PANEL)
        for spine in ax.spines.values():
            spine.set_color(GRID_CLR)
        ax.tick_params(colors=TICK_CLR)
        ax.grid(True, color=GRID_CLR, linewidth=0.6)

        x, y = self.S[:, 0], self.S[:, 1]
        alt  = -self.S[:, 2]

        # Colour track by altitude
        points = np.array([y, x]).T.reshape(-1, 1, 2)
        segs   = np.concatenate([points[:-1], points[1:]], axis=1)
        norm   = plt.Normalize(alt.min(), alt.max())
        lc     = LineCollection(segs, cmap="plasma", norm=norm, linewidth=1.8)
        lc.set_array(alt[:-1])
        ax.add_collection(lc)

        ax.autoscale()
        ax.set_aspect("equal")
        ax.scatter(y[0],  x[0],  color="#00ff88", s=100, zorder=5,
                   marker="^", label="Start")
        ax.scatter(y[-1], x[-1], color="#ff4466", s=100, zorder=5,
                   marker="s", label="End")

        cb = fig.colorbar(lc, ax=ax, pad=0.02)
        cb.set_label("Altitude (m)", color="white")
        cb.ax.yaxis.set_tick_params(color="white")
        plt.setp(cb.ax.yaxis.get_ticklabels(), color="white", fontsize=8)

        ax.set_xlabel("East (m)",  color="white")
        ax.set_ylabel("North (m)", color="white")
        ax.set_title("Ground Track", color="white", fontsize=12)
        ax.legend(facecolor=BG_PANEL, labelcolor="white", fontsize=9)

        return fig

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _draw_3d(self, ax) -> None:
        x, y, z = self.S[:, 0], self.S[:, 1], -self.S[:, 2]

        ax.set_facecolor(BG_DARK)
        ax.xaxis.pane.fill = ax.yaxis.pane.fill = ax.zaxis.pane.fill = False
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_edgecolor(GRID_CLR)

        # Colour by altitude
        pts  = np.array([x, y, z]).T.reshape(-1, 1, 3)
        segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
        norm = plt.Normalize(z.min(), z.max())
        lc   = Line3DCollection(segs, cmap="plasma", norm=norm, linewidth=1.5)
        lc.set_array(z[:-1])
        ax.add_collection3d(lc)

        ax.scatter(*[[v] for v in (x[0],  y[0],  z[0])],
                   color="#00ff88", s=60, zorder=5, label="Start")
        ax.scatter(*[[v] for v in (x[-1], y[-1], z[-1])],
                   color="#ff4466", s=60, zorder=5, label="End")

        pad = 0.05
        ax.set_xlim(x.min() - pad, x.max() + pad)
        ax.set_ylim(y.min() - pad, y.max() + pad)
        ax.set_zlim(0, max(z.max() * 1.15, 50))

        for lbl, setter in zip(
            ["North (m)", "East (m)", "Altitude (m)"],
            [ax.set_xlabel, ax.set_ylabel, ax.set_zlabel],
        ):
            setter(lbl, color=TICK_CLR, fontsize=7, labelpad=2)

        ax.tick_params(colors=TICK_CLR, labelsize=6)
        ax.set_title("3-D Flight Path", color="white", fontsize=9, pad=4)
        ax.legend(loc="upper left", fontsize=7,
                  facecolor=BG_PANEL, labelcolor="white", framealpha=0.8)
