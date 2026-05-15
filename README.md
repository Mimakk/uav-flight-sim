# UAV Flight Simulator

A 6-Degree-of-Freedom (6-DOF) fixed-wing UAV flight dynamics simulator with a hierarchical autopilot and real-time telemetry visualization.

Built as a portfolio project demonstrating scientific software development, mathematical modelling, and algorithm design skills relevant to simulation systems engineering.

---

## Features

| Module | What it implements |
|--------|-------------------|
| `core/atmosphere.py` | ICAO International Standard Atmosphere (ISA) model — 5-layer troposphere/stratosphere |
| `core/aerodynamics.py` | Non-linear aerodynamic model: lift, drag, side-force, rolling/pitching/yawing moments including rotational damping (Cmq, Clp, Cnr) |
| `core/dynamics.py` | 6-DOF rigid-body equations of motion — 3-2-1 Euler angle kinematics, Newton–Euler translational and rotational dynamics |
| `core/vehicle.py` | RK4 integration loop, UAV parameter set (15 kg fixed-wing class) |
| `control/pid.py` | Discrete PID with integral anti-windup and first-step derivative-kick suppression |
| `control/autopilot.py` | 5-loop hierarchical autopilot: altitude hold, airspeed hold, heading hold, roll inner-loop, pitch inner-loop; includes load-factor compensation and attitude protection |
| `simulation/simulator.py` | Simulation runner with trimmed initial state, configurable waypoints and progress callback |
| `visualization/plotter.py` | Dark-theme matplotlib telemetry dashboard (3-D trajectory + 6 telemetry panels) and ground-track plot with altitude colour-mapping |
| `gui/app.py` | Tkinter GUI with embedded Matplotlib, threaded simulation, live progress bar and flight summary |
| `networking/udp_sender.py` | UDP broadcaster — streams JSON flight-state packets to any listener (Unity, custom dashboards) |
| `stream_to_unity.py` | Real-time streaming loop with configurable timescale; drives the Unity visualiser |
| `unity_scripts/UavReceiver.cs` | Unity C# UDP receiver with NED→Unity coordinate conversion; updates UAV `Transform` |
| `unity_scripts/FlightHUD.cs` | On-screen telemetry overlay (altitude, speed, heading, roll, pitch, throttle) |
| `unity_scripts/CameraFollow.cs` | Smooth third-person camera with right-click mouse orbit |
| `unity_scripts/AltitudeTrail.cs` | Altitude-coloured trail renderer matching the Python plotter colour scheme |

---

## Mathematical Background

### Equations of Motion

The 12-state vector is:

```
x = [x_N, y_E, z_D, u, v, w, φ, θ, ψ, p, q, r]
```

- **NED frame** for position (North-East-Down, z positive downward)  
- **Body frame** for velocities and angular rates

**Translational dynamics** (Newton, body frame):

```
m·(V̇_b + ω × V_b) = F_aero + F_thrust + R^T · F_gravity
```

**Rotational dynamics** (Euler's equation):

```
I·ω̇ + ω × (I·ω) = M_aero
```

**Euler kinematic equations** (3-2-1 sequence, Roll→Pitch→Yaw):

```
[φ̇]   [1  sin(φ)tan(θ)  cos(φ)tan(θ)] [p]
[θ̇] = [0  cos(φ)       -sin(φ)       ] [q]
[ψ̇]   [0  sin(φ)/cos(θ) cos(φ)/cos(θ)] [r]
```

### Aerodynamic Model

Forces and moments in the body frame:

```
CL = CL₀ + CL_α·α + CL_δe·δe     (clamped to ±CL_max)
CD = CD₀ + k·CL²                  (parabolic polar, k = 1/(π·e·AR))
```

Pitching moment with pitch-rate damping:

```
Cm = Cm₀ + Cm_α·α + Cm_δe·δe + Cmq·(q·c̄)/(2V)
```

All moments follow the same pattern with their respective stability/control derivatives.

### Autopilot Architecture

```
                    ┌─────────────────────────────────────────┐
  Waypoints  ──▶   │ Outer loops                             │
  (x,y,alt)        │  altitude_error  ──▶ [ALT PID] ──▶ θ_cmd│
                    │  speed_error     ──▶ [SPD PID] ──▶ δthrust│
                    │  heading_error   ──▶ [HDG PID] ──▶ φ_cmd│
                    │                                         │
                    │ Inner loops                             │
                    │  (θ_cmd - θ)   ──▶ [PITCH PID] ──▶ δe  │
                    │  (φ_cmd - φ)   ──▶ [ROLL PID]  ──▶ δa  │
                    └─────────────────────────────────────────┘
```

Load-factor compensation in banked turns: `θ_cmd_turn = θ_cmd / cos(φ)`  
Attitude protection: |φ| > 55° → override to wings-level recovery.

### Integration Scheme

4th-order Runge–Kutta (RK4) with fixed step dt = 0.01 s:

```
k₁ = f(xₙ, u)
k₂ = f(xₙ + ½·dt·k₁, u)
k₃ = f(xₙ + ½·dt·k₂, u)
k₄ = f(xₙ + dt·k₃, u)
xₙ₊₁ = xₙ + (dt/6)·(k₁ + 2k₂ + 2k₃ + k₄)
```

---

## Setup

```bash
pip install -r requirements.txt
```

Requirements: `numpy`, `scipy`, `matplotlib` — all standard scientific Python libraries.

For Unity visualisation see **[UNITY_SETUP.md](UNITY_SETUP.md)**.

---

## Usage

### GUI

```bash
python main.py
```

Select a mission scenario, set parameters (altitude, airspeed, heading, duration), and press **Run Simulation**. Results appear in the Telemetry Dashboard and Ground Track tabs.

### Headless (no display)

```bash
python main.py --headless
```

Runs a Square Pattern scenario and saves plots to `output/`.

### Unity Real-Time Visualisation

Stream live flight data to a Unity scene:

```bash
# Terminal 1 — start Unity scene in Play mode first

# Terminal 2
python stream_to_unity.py --scenario square --timescale 2.0
```

Options:

| Flag | Default | Description |
|------|---------|-------------|
| `--host` | `127.0.0.1` | UDP target IP (use LAN IP for another machine) |
| `--port` | `5005` | Must match Unity `UavReceiver.listenPort` |
| `--scenario` | `square` | `straight` / `square` / `triangle` / `orbit` / `figure8` |
| `--timescale` | `1.0` | Playback speed multiplier |
| `--duration` | `300` | Total simulation time (s) |

See [UNITY_SETUP.md](UNITY_SETUP.md) for the full Unity scene setup guide.

---

### Scripting

```python
from simulation.simulator import Simulator
from visualization.plotter import FlightPlotter

sim = Simulator(dt=0.01)

# Define a square waypoint mission at 500 m altitude
waypoints = [(1200, 0, 500), (1200, 1200, 500), (0, 1200, 500), (0, 0, 500)]

result = sim.run(duration=150, waypoints=waypoints, altitude=500, speed=30)

print(result.summary())

plotter = FlightPlotter(result)
plotter.plot_overview().savefig("telemetry.png", dpi=150)
```

---

## Mission Scenarios

| Scenario | Description |
|----------|-------------|
| Straight & Level | Constant altitude, heading, airspeed |
| Square Pattern | Four-waypoint rectangular circuit |
| Triangular Circuit | Three-waypoint triangle |
| Orbit (circle) | 16-waypoint circle approximation |
| Figure-8 | Lemniscate path (two crossing lobes) |

---

## Sample Results (Square Pattern, 150 s)

| Metric | Value |
|--------|-------|
| Total distance | ~4 500 m |
| Average altitude | 499.5 m (±1.5 m from target) |
| Average airspeed | 30.0 m/s |
| Max roll | ~33° |
| Max pitch | ~3° |

---

## Project Structure

```
uav-flight-sim/
├── core/
│   ├── atmosphere.py    # ISA atmosphere model
│   ├── aerodynamics.py  # Aerodynamic forces and moments
│   ├── dynamics.py      # 6-DOF rigid-body EOM
│   └── vehicle.py       # UAV config + RK4 integration
├── control/
│   ├── pid.py           # Discrete PID controller
│   └── autopilot.py     # Hierarchical waypoint autopilot
├── simulation/
│   └── simulator.py     # Simulation runner
├── visualization/
│   └── plotter.py       # Matplotlib telemetry dashboard
├── gui/
│   └── app.py           # Tkinter GUI
├── networking/
│   └── udp_sender.py    # UDP JSON broadcaster
├── unity_scripts/
│   ├── UavReceiver.cs   # UDP receiver + NED→Unity coord conversion
│   ├── FlightHUD.cs     # On-screen telemetry overlay
│   ├── CameraFollow.cs  # Smooth third-person camera
│   └── AltitudeTrail.cs # Altitude-coloured trail
├── main.py              # Entry point (GUI or headless)
├── stream_to_unity.py   # Real-time Unity streaming
├── UNITY_SETUP.md       # Step-by-step Unity scene setup
└── requirements.txt
```

---

## References

- Stevens, B. L., Lewis, F. L., & Johnson, E. N. (2016). *Aircraft Control and Simulation* (3rd ed.). Wiley.
- ICAO Doc 7488 — Manual of the ICAO Standard Atmosphere.
- Stengel, R. F. (2004). *Flight Dynamics*. Princeton University Press.
