"""
UDP broadcast of UAV flight state.

Packet format: newline-delimited JSON, one message per simulation step.
Fields (all SI units — m, rad, m/s):
    x, y, z       NED position (z negative = above ground)
    phi, theta, psi  Euler angles (roll, pitch, yaw)
    airspeed      scalar airspeed (m/s)
    throttle      0–1
    t             simulation time (s)
"""

import json
import socket
import math


class UdpSender:
    """Sends flight-state JSON packets to a UDP endpoint."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5005):
        self.addr = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, t: float, state, controls: dict) -> None:
        x, y, z = float(state[0]), float(state[1]), float(state[2])
        phi, theta, psi = float(state[6]), float(state[7]), float(state[8])
        u, v, w = float(state[3]), float(state[4]), float(state[5])
        airspeed = math.sqrt(u*u + v*v + w*w)

        packet = {
            "t":        round(t, 3),
            "x":        round(x, 3),
            "y":        round(y, 3),
            "z":        round(z, 3),
            "phi":      round(phi, 5),
            "theta":    round(theta, 5),
            "psi":      round(psi, 5),
            "airspeed": round(airspeed, 2),
            "throttle": round(controls.get("throttle", 0.0), 3),
        }
        data = (json.dumps(packet) + "\n").encode()
        try:
            self._sock.sendto(data, self.addr)
        except OSError:
            pass

    def close(self) -> None:
        self._sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
