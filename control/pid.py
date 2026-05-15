class PID:
    """
    Discrete PID controller with integral anti-windup (back-calculation).

    Parameters
    ----------
    kp, ki, kd      : proportional, integral, derivative gains
    output_limits   : (min, max) clamp on controller output
    dt              : sample period (s)
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        output_limits: tuple[float, float] = (-1.0, 1.0),
        dt: float = 0.01,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.lo, self.hi = output_limits
        self.dt = dt

        self._integral    = 0.0
        self._prev_error  = 0.0
        self._first_call  = True   # suppress derivative kick on first step

    def reset(self) -> None:
        self._integral   = 0.0
        self._prev_error = 0.0
        self._first_call = True

    def update(self, error: float) -> float:
        self._integral += error * self.dt
        # Derivative-on-error with kick suppression on the first call
        if self._first_call:
            derivative       = 0.0
            self._first_call = False
        else:
            derivative = (error - self._prev_error) / self.dt
        self._prev_error = error

        raw = self.kp * error + self.ki * self._integral + self.kd * derivative
        out = max(self.lo, min(self.hi, raw))

        # Anti-windup: remove the contribution that caused saturation
        if raw != out:
            self._integral -= error * self.dt

        return out
