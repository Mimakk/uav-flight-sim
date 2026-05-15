import numpy as np
from .atmosphere import Atmosphere


class AeroCoefficients:
    """Aerodynamic coefficients for a generic 15 kg fixed-wing UAV."""

    # Lift
    CL0      = 0.28   # zero-AoA lift coefficient
    CL_alpha = 5.10   # lift curve slope (rad⁻¹)
    CL_max   = 1.35   # stall limit
    CL_de    = 0.40   # elevator lift effectiveness

    # Drag polar  CD = CD0 + k·CL²
    CD0 = 0.025
    e   = 0.85        # Oswald efficiency
    AR  = 8.0         # aspect ratio
    k   = 1.0 / (np.pi * e * AR)

    # Pitching moment
    Cm0      = 0.04
    Cm_alpha = -0.80
    Cm_de    = -1.20

    # Lateral-directional
    CY_beta =  -0.30
    Cl_beta =  -0.05
    Cl_da   =   0.35
    Cn_beta =   0.08
    Cn_dr   =  -0.10

    # Rotational damping derivatives (dimensionless, normalized by b/(2V) or c̄/(2V))
    Cmq  = -12.0   # pitch damping
    Clp  =  -0.50  # roll damping
    Cnr  =  -0.20  # yaw damping


class Aerodynamics:
    """Aerodynamic forces and moments in the body frame."""

    def __init__(self, S: float, b: float, c_bar: float,
                 coeffs: AeroCoefficients | None = None):
        self.S     = S
        self.b     = b
        self.c_bar = c_bar
        self.C     = coeffs or AeroCoefficients()

    def forces_moments(
        self,
        u: float, v: float, w: float,
        p: float, q: float, r: float,
        altitude: float,
        delta_e: float = 0.0,
        delta_a: float = 0.0,
        delta_r: float = 0.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        Returns (Fa, Ma) — aerodynamic force [X,Y,Z] and moment [L,M,N]
        in the body frame (N and N·m).
        """
        V = np.sqrt(u * u + v * v + w * w)
        if V < 0.5:
            return np.zeros(3), np.zeros(3)

        rho   = Atmosphere.density(altitude)
        q_bar = 0.5 * rho * V * V

        alpha = np.arctan2(w, u) if abs(u) > 1e-6 else 0.0
        beta  = np.arcsin(np.clip(v / V, -1.0, 1.0))

        C = self.C

        # Lift and drag
        CL = np.clip(C.CL0 + C.CL_alpha * alpha + C.CL_de * delta_e,
                     -C.CL_max, C.CL_max)
        CD = C.CD0 + C.k * CL ** 2

        # Wind-frame → body-frame rotation
        ca, sa = np.cos(alpha), np.sin(alpha)
        L_force = q_bar * self.S * CL
        D_force = q_bar * self.S * CD
        Y_force = q_bar * self.S * C.CY_beta * beta

        Fa = np.array([
            -D_force * ca + L_force * sa,
             Y_force,
            -D_force * sa - L_force * ca,
        ])

        # Non-dimensional angular rates (for damping derivatives)
        p_nd = p * self.b   / (2.0 * V)   # roll rate, normalised
        q_nd = q * self.c_bar / (2.0 * V) # pitch rate, normalised
        r_nd = r * self.b   / (2.0 * V)   # yaw rate, normalised

        # Moments (static + damping)
        Ma = np.array([
            q_bar * self.S * self.b   * (C.Cl_beta * beta + C.Cl_da * delta_a
                                         + C.Clp * p_nd),
            q_bar * self.S * self.c_bar * (C.Cm0 + C.Cm_alpha * alpha
                                           + C.Cm_de * delta_e + C.Cmq * q_nd),
            q_bar * self.S * self.b   * (C.Cn_beta * beta + C.Cn_dr * delta_r
                                         + C.Cnr * r_nd),
        ])

        return Fa, Ma
