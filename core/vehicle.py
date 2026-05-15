import numpy as np
from .dynamics import RigidBody6DOF
from .aerodynamics import Aerodynamics


class UAVConfig:
    """
    Physical parameters for a generic 15 kg fixed-wing UAV
    (similar class to Bayraktar Mini / Penguin C).
    """
    mass  = 15.0   # kg
    S     = 0.55   # wing area (m²)
    b     = 2.90   # wingspan (m)
    c_bar = 0.19   # mean aerodynamic chord (m)

    # Inertia tensor components (kg·m²)
    Ixx = 0.824
    Iyy = 1.135
    Izz = 1.759
    Ixz = 0.120   # product of inertia (xz plane)

    T_max = 65.0   # N — maximum available thrust


class UAV:
    """
    Vehicle model: wraps rigid-body dynamics, aerodynamics and a simple
    propulsion model. Integration uses a 4th-order Runge–Kutta scheme.
    """

    def __init__(self, config: UAVConfig | None = None):
        cfg = config or UAVConfig()

        I = np.array([
            [ cfg.Ixx,  0.0,    -cfg.Ixz],
            [ 0.0,      cfg.Iyy, 0.0    ],
            [-cfg.Ixz,  0.0,     cfg.Izz],
        ])

        self.body  = RigidBody6DOF(cfg.mass, I)
        self.aero  = Aerodynamics(cfg.S, cfg.b, cfg.c_bar)
        self.T_max = cfg.T_max
        self.mass  = cfg.mass

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    def step(self, state: np.ndarray, controls: dict, dt: float) -> np.ndarray:
        """Advance state by dt seconds using RK4."""
        k1 = self._f(state, controls)
        k2 = self._f(state + 0.5 * dt * k1, controls)
        k3 = self._f(state + 0.5 * dt * k2, controls)
        k4 = self._f(state + dt * k3, controls)
        new_state = state + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
        # Normalize heading to (-π, π] to prevent unbounded growth
        new_state[8] = (new_state[8] + np.pi) % (2 * np.pi) - np.pi
        return new_state

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _f(self, state: np.ndarray, controls: dict) -> np.ndarray:
        u, v, w = state[3], state[4], state[5]
        p, q, r = state[9], state[10], state[11]
        altitude = max(0.0, -state[2])   # NED z → altitude (positive up)

        Fa, Ma = self.aero.forces_moments(
            u, v, w, p, q, r, altitude,
            delta_e=controls.get("delta_e", 0.0),
            delta_a=controls.get("delta_a", 0.0),
            delta_r=controls.get("delta_r", 0.0),
        )

        # Thrust along body x-axis
        Fa[0] += controls.get("throttle", 0.5) * self.T_max

        return self.body.derivatives(state, Fa, Ma)
