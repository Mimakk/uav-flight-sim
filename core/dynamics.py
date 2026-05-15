import numpy as np


class RigidBody6DOF:
    """
    Six-degree-of-freedom rigid-body equations of motion.

    State vector (12 elements):
        [x, y, z,          — NED position (m)
         u, v, w,          — body-frame velocity (m/s)
         phi, theta, psi,  — Euler angles (rad)  roll, pitch, yaw
         p, q, r]          — body angular rates (rad/s)

    NED convention: z positive downward, altitude = -z.
    """

    g0 = 9.80665  # m/s²

    def __init__(self, mass: float, inertia: np.ndarray):
        self.mass  = mass
        self.I     = inertia
        self.I_inv = np.linalg.inv(inertia)

    # ------------------------------------------------------------------
    # Kinematics helpers
    # ------------------------------------------------------------------

    @staticmethod
    def dcm_body_to_ned(phi: float, theta: float, psi: float) -> np.ndarray:
        """Direction cosine matrix: body → NED (3-2-1 Euler sequence)."""
        cp, sp = np.cos(phi),   np.sin(phi)
        ct, st = np.cos(theta), np.sin(theta)
        cy, sy = np.cos(psi),   np.sin(psi)

        return np.array([
            [ct*cy,  sp*st*cy - cp*sy,  cp*st*cy + sp*sy],
            [ct*sy,  sp*st*sy + cp*cy,  cp*st*sy - sp*cy],
            [-st,    sp*ct,             cp*ct            ],
        ])

    @staticmethod
    def euler_rate_matrix(phi: float, theta: float) -> np.ndarray:
        """Maps body rates [p,q,r] to Euler angle rates [phi_dot,theta_dot,psi_dot]."""
        cp, sp = np.cos(phi), np.sin(phi)
        ct, st = np.cos(theta), np.sin(theta)
        # Protect against gimbal-lock singularity (theta ≈ ±90°)
        ct = ct if abs(ct) > 1e-6 else np.sign(ct) * 1e-6

        return np.array([
            [1.0,  sp * st / ct,  cp * st / ct],
            [0.0,  cp,            -sp          ],
            [0.0,  sp / ct,        cp / ct     ],
        ])

    # ------------------------------------------------------------------
    # Equations of motion
    # ------------------------------------------------------------------

    def derivatives(self, state: np.ndarray,
                    F_body: np.ndarray,
                    M_body: np.ndarray) -> np.ndarray:
        """
        Compute ẋ given state, total external force (body frame, N)
        and total moment (body frame, N·m).
        """
        _, _, _, u, v, w, phi, theta, psi, p, q, r = state

        R   = self.dcm_body_to_ned(phi, theta, psi)
        H   = self.euler_rate_matrix(phi, theta)
        vel = np.array([u, v, w])
        om  = np.array([p, q, r])

        # Gravity in body frame
        g_body = R.T @ np.array([0.0, 0.0, self.g0 * self.mass])

        # Translational accelerations (body frame)
        F_total = F_body + g_body
        vel_dot = F_total / self.mass - np.cross(om, vel)

        # Euler angle rates
        euler_dot = H @ om

        # Angular accelerations (Euler's equation)
        om_dot = self.I_inv @ (M_body - np.cross(om, self.I @ om))

        # NED position rates
        pos_dot = R @ vel

        state_dot = np.concatenate([pos_dot, vel_dot, euler_dot, om_dot])
        return state_dot
