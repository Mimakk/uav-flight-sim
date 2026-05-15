import numpy as np


class Atmosphere:
    """International Standard Atmosphere (ISA) model — ICAO Doc 7488."""

    T0 = 288.15    # K  — sea-level temperature
    P0 = 101325.0  # Pa — sea-level pressure
    R  = 287.05287 # J/(kg·K)
    g0 = 9.80665   # m/s²
    gamma = 1.4

    # (base_alt, top_alt, lapse_rate K/m)
    _LAYERS = [
        (0,     11000, -0.0065),
        (11000, 20000,  0.0),
        (20000, 32000,  0.001),
        (32000, 47000,  0.0028),
        (47000, 51000,  0.0),
    ]

    @classmethod
    def conditions(cls, altitude: float) -> dict:
        """Atmospheric conditions at altitude (m ASL). Returns T, P, rho, a."""
        altitude = float(np.clip(altitude, 0.0, 51000.0))

        T = cls.T0
        P = cls.P0

        for h_base, h_top, lapse in cls._LAYERS:
            dh = min(altitude, h_top) - h_base
            if dh <= 0:
                break
            if abs(lapse) < 1e-12:
                P *= np.exp(-cls.g0 * dh / (cls.R * T))
            else:
                T_top = T + lapse * dh
                P *= (T_top / T) ** (-cls.g0 / (lapse * cls.R))
                T = T_top
            if altitude <= h_top:
                break

        rho = P / (cls.R * T)
        a   = np.sqrt(cls.gamma * cls.R * T)
        return {"temperature": T, "pressure": P, "density": rho, "speed_of_sound": a}

    @classmethod
    def density(cls, altitude: float) -> float:
        return cls.conditions(altitude)["density"]

    @classmethod
    def speed_of_sound(cls, altitude: float) -> float:
        return cls.conditions(altitude)["speed_of_sound"]
