from __future__ import annotations

import numpy as np
from dataclasses import dataclass, field
from typing import Callable

from core.vehicle import UAV
from control.autopilot import Autopilot


@dataclass
class SimResult:
    """Stores simulation output arrays."""

    time:     list[float]         = field(default_factory=list)
    states:   list[np.ndarray]    = field(default_factory=list)
    controls: list[dict]          = field(default_factory=list)

    def append(self, t: float, state: np.ndarray, ctrl: dict) -> None:
        self.time.append(t)
        self.states.append(state.copy())
        self.controls.append(dict(ctrl))

    # ------------------------------------------------------------------
    # Convenience accessors
    # ------------------------------------------------------------------

    @property
    def t(self) -> np.ndarray:
        return np.array(self.time)

    @property
    def S(self) -> np.ndarray:
        """State matrix  (N × 12)."""
        return np.array(self.states)

    @property
    def altitude(self) -> np.ndarray:
        return -self.S[:, 2]

    @property
    def airspeed(self) -> np.ndarray:
        S = self.S
        return np.sqrt(S[:, 3]**2 + S[:, 4]**2 + S[:, 5]**2)

    def summary(self) -> dict:
        S   = self.S
        x, y = S[:, 0], S[:, 1]
        dist = float(np.sum(np.sqrt(np.diff(x)**2 + np.diff(y)**2)))
        alt  = self.altitude
        V    = self.airspeed
        return {
            "duration_s":    self.t[-1],
            "distance_m":    dist,
            "avg_altitude_m": float(alt.mean()),
            "max_altitude_m": float(alt.max()),
            "avg_speed_ms":  float(V.mean()),
            "max_roll_deg":  float(np.degrees(np.abs(S[:, 6]).max())),
            "max_pitch_deg": float(np.degrees(np.abs(S[:, 7]).max())),
        }


class Simulator:
    """
    Main simulation loop.

    Usage
    -----
    sim = Simulator(dt=0.01)
    result = sim.run(duration=120, waypoints=[...], altitude=500, speed=30)
    """

    STATE_LABELS = ["x", "y", "z", "u", "v", "w",
                    "phi", "theta", "psi", "p", "q", "r"]

    def __init__(self, dt: float = 0.01):
        self.dt        = dt
        self.uav       = UAV()
        self.autopilot = Autopilot(dt=dt)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def initial_state(
        self,
        altitude: float = 500.0,
        speed:    float = 30.0,
        heading:  float = 0.0,
    ) -> np.ndarray:
        """Return a straight-and-level initial state at aerodynamic trim."""
        # Trim AoA for level flight: CL_trim = mg / (q*S), alpha = (CL - CL0) / CL_alpha
        from core.atmosphere import Atmosphere
        from core.aerodynamics import AeroCoefficients
        rho   = Atmosphere.density(altitude)
        q_bar = 0.5 * rho * speed ** 2
        C     = AeroCoefficients()
        CL_trim    = (self.uav.mass * 9.80665) / (q_bar * self.uav.aero.S)
        alpha_trim = (CL_trim - C.CL0) / C.CL_alpha   # rad
        alpha_trim = float(np.clip(alpha_trim, -0.15, 0.25))
        u = speed * np.cos(alpha_trim)
        w = speed * np.sin(alpha_trim)
        return np.array([0, 0, -altitude, u, 0, w, 0, alpha_trim, heading, 0, 0, 0],
                        dtype=float)

    def run(
        self,
        duration:          float = 120.0,
        waypoints:         list | None = None,
        altitude:          float = 500.0,
        speed:             float = 30.0,
        heading:           float = 0.0,
        progress_callback: Callable[[float, float], None] | None = None,
    ) -> SimResult:
        """
        Integrate the equations of motion.

        Parameters
        ----------
        waypoints : list of (x, y, alt_m) tuples in NED-x/NED-y / altitude (m).
        progress_callback : called every 100 steps with (elapsed_t, total_t).
        """
        state = self.initial_state(altitude, speed, heading)

        self.autopilot.target_altitude = altitude
        self.autopilot.target_speed    = speed
        self.autopilot.target_heading  = heading

        if waypoints:
            ned_wps = [(wp[0], wp[1], -wp[2]) for wp in waypoints]
            self.autopilot.set_waypoints(ned_wps)

        result  = SimResult()
        t       = 0.0
        n_steps = int(duration / self.dt)

        for i in range(n_steps):
            controls = self.autopilot.compute(state)
            result.append(t, state, controls)
            state = self.uav.step(state, controls, self.dt)
            t    += self.dt

            if progress_callback and i % 100 == 0:
                progress_callback(t, duration)

        # Append final state
        controls = self.autopilot.compute(state)
        result.append(t, state, controls)

        return result
