# Upright

Interactive simulator and Python control stack for a two-wheeled self-balancing robot. Push the robot live in your browser to compare tilt-only PID against full-state LQR on coupled nonlinear dynamics.

[Try it in your browser](https://aryanhood.github.io/self_balance_robot/)

[![Upright live simulator](assets/upright-live.png)](https://aryanhood.github.io/self_balance_robot/)

## Why this exists

A two-wheeled balancing robot is an open-loop unstable inverted pendulum with non-minimum-phase wheel dynamics: to catch a forward fall, the wheels must drive forward underneath the center of mass.

- **Tilt-only PID** stabilizes upright angle, but ignores wheel position and velocity—so every disturbance leaves the robot drifting across the floor while working the motors hard.
- **Full-state LQR** solves the continuous-time algebraic Riccati equation on the rank-4 upright linearization, stabilizing both tilt and wheel position simultaneously with **48.9% less motor effort** and **95.7% less position drift**.

## What's in the repo

- `src/physics/plant.py` — Coupled Newton–Euler nonlinear equations of motion with 4th-order Runge–Kutta integration, analytical upright linearization `(A, B)`, and controllability rank checks.
- `src/control/` — Saturated `PIDController` (filtered rate damping, anti-windup) and `LQRController` (CARE gain synthesis, closed-loop Hurwitz pole validation).
- `src/simulation/compare_pid_vs_lqr.py` — 6-second disturbance benchmark (`0.15 rad` impulse at `t = 1.0 s`, `±15 N` actuator limit).
- `web/` — React + TypeScript browser simulator running the exact same nonlinear RK4 plant and controller gains at 100 Hz.

## Run locally

**Python tests, simulation, and plots:**

```bash
pip install -r requirements.txt
pytest -q
python -m src.simulation.compare_pid_vs_lqr
python scripts/plot_comparison.py
```

**Browser simulator:**

```bash
cd web && npm install && npm run check && npm run dev
```

## Results

6-second nonlinear RK4 run (`Ts = 10 ms`, `±15 N` motor limit, `0.15 rad` impulse at `t = 1.0 s`):

| Controller | Final tilt (`t = 6 s`) | Final wheel position | Peak tilt | Motor effort (`Σu²`) |
|---|---:|---:|---:|---:|
| Classic PID (`Kp=45, Ki=5, Kd=2`) | `-0.00057 rad` | `0.602 m` | `8.56°` | `494.71` |
| **Optimal LQR (CARE rank-4)** | **`0.00259 rad`** | **`0.026 m` (`-95.7%`)** | **`8.54°`** | **`252.70` (`-48.9%`)** |

MIT License
