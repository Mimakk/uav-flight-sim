import numpy as np
from .pid import PID


class Autopilot:
    """
    Hierarchical waypoint-following autopilot.

    Outer loops  : altitude hold  → pitch command   (theta_cmd)
                   airspeed hold  → throttle         (incremental)
                   heading hold   → bank-angle cmd   (phi_cmd)
    Inner loops  : pitch error    → elevator (delta_e)
                   roll error     → aileron  (delta_a)
    Attitude protection:
                   |phi| > PROTECT_ROLL  → wings-level recovery mode
                   |theta| clamped to MAX_THETA_CMD
    """

    MAX_THETA_CMD  = np.radians(12.0)   # max pitch command from altitude loop
    MAX_PHI_CMD    = np.radians(32.0)   # max commanded bank angle
    PROTECT_ROLL   = np.radians(55.0)   # entry into attitude-recovery mode

    def __init__(self, dt: float = 0.01):
        self.dt = dt

        # Altitude → pitch (output in radians, capped to ±MAX_THETA_CMD)
        self._alt_pid = PID(0.005, 0.0005, 0.008,
                            output_limits=(-self.MAX_THETA_CMD, self.MAX_THETA_CMD),
                            dt=dt)

        # Airspeed → throttle increment
        self._speed_pid = PID(0.03, 0.003, 0.01, output_limits=(-0.15, 0.15), dt=dt)

        # Heading error → bank-angle command (output in radians, capped to ±MAX_PHI_CMD)
        self._hdg_pid = PID(1.0, 0.0, 0.30,
                            output_limits=(-self.MAX_PHI_CMD, self.MAX_PHI_CMD),
                            dt=dt)

        # Roll error → aileron
        self._roll_pid = PID(0.70, 0.0, 0.08, output_limits=(-0.50, 0.50), dt=dt)

        # Pitch error → elevator
        self._pitch_pid = PID(0.50, 0.03, 0.08, output_limits=(-0.38, 0.38), dt=dt)

        # Public setpoints
        self.target_altitude = 500.0
        self.target_speed    = 30.0
        self.target_heading  = 0.0

        self._throttle  = 0.20
        self._waypoints: list[tuple[float, float, float]] = []
        self._wp_idx    = 0
        self.wp_accept_radius = 120.0   # m horizontal acceptance radius

    # ------------------------------------------------------------------
    # Waypoints
    # ------------------------------------------------------------------

    def set_waypoints(self, waypoints: list[tuple[float, float, float]]) -> None:
        """waypoints: list of (x_ned, y_ned, z_ned). z_ned negative = up."""
        self._waypoints = list(waypoints)
        self._wp_idx    = 0

    @property
    def active_waypoint(self) -> tuple | None:
        if self._waypoints and self._wp_idx < len(self._waypoints):
            return self._waypoints[self._wp_idx]
        return None

    # ------------------------------------------------------------------
    # Main update
    # ------------------------------------------------------------------

    def compute(self, state: np.ndarray) -> dict:
        """
        Return control dict {throttle, delta_e, delta_a, delta_r}
        given current state [x,y,z, u,v,w, phi,theta,psi, p,q,r].
        """
        x, y, z, u, v, w, phi, theta, psi, p, q, r = state
        altitude = -z
        airspeed = float(np.sqrt(u*u + v*v + w*w))
        if airspeed < 1e-3:
            airspeed = 1e-3

        self._advance_waypoint(x, y)

        # ── Attitude protection ──────────────────────────────────────
        # If significantly banked, blend toward wings-level recovery.
        in_recovery = abs(phi) > self.PROTECT_ROLL
        if in_recovery:
            phi_cmd = 0.0   # demand wings level
        else:
            # Heading → bank command
            hdg_err = self.target_heading - psi
            hdg_err = (hdg_err + np.pi) % (2 * np.pi) - np.pi
            phi_cmd = self._hdg_pid.update(hdg_err)
            phi_cmd = float(np.clip(phi_cmd, -self.MAX_PHI_CMD, self.MAX_PHI_CMD))

        # ── Altitude → pitch command ──────────────────────────────────
        # In a banked turn, vertical lift component is reduced → increase
        # pitch target proportional to the load factor.
        alt_err   = self.target_altitude - altitude
        theta_cmd = self._alt_pid.update(alt_err)

        # Load-factor compensation: need more pitch in a bank to hold alt
        cos_phi = max(np.cos(phi), 0.5)   # clamp to prevent over-correction
        theta_cmd = float(np.clip(theta_cmd / cos_phi,
                                  -self.MAX_THETA_CMD, self.MAX_THETA_CMD))

        # ── Airspeed → throttle ───────────────────────────────────────
        spd_err        = self.target_speed - airspeed
        self._throttle = float(np.clip(
            self._throttle + self._speed_pid.update(spd_err), 0.05, 1.0
        ))

        # ── Roll → aileron ────────────────────────────────────────────
        delta_a = self._roll_pid.update(phi_cmd - phi)

        # ── Pitch → elevator ─────────────────────────────────────────
        # Positive delta_e → Cm_de*delta_e adds to My with Cm_de < 0
        # → nose-down moment. So:
        #   theta too high → (theta - theta_cmd) > 0 → delta_e > 0 → nose down ✓
        delta_e = self._pitch_pid.update(theta - theta_cmd)

        # ── Rudder: yaw damper + coordination ─────────────────────────
        hdg_err_now = (self.target_heading - psi + np.pi) % (2 * np.pi) - np.pi
        delta_r = float(np.clip(-0.06 * hdg_err_now - 0.04 * r, -0.25, 0.25))

        return {
            "throttle": self._throttle,
            "delta_e":  delta_e,
            "delta_a":  delta_a,
            "delta_r":  delta_r,
        }

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _advance_waypoint(self, x: float, y: float) -> None:
        if not self._waypoints or self._wp_idx >= len(self._waypoints):
            return

        wp = self._waypoints[self._wp_idx]
        dx, dy = wp[0] - x, wp[1] - y
        if np.sqrt(dx*dx + dy*dy) < self.wp_accept_radius:
            self._wp_idx = min(self._wp_idx + 1, len(self._waypoints) - 1)
            wp = self._waypoints[self._wp_idx]
            dx, dy = wp[0] - x, wp[1] - y

        self.target_heading  = np.arctan2(dy, dx)
        self.target_altitude = -wp[2]
