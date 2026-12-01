# Upright

Control stack, 5-state Kalman LQG estimator, zero-allocation C++17 firmware header, and interactive browser simulator for a two-wheeled self-balancing robot.

[Try it in your browser](https://aryanhood.github.io/self_balance_robot/)

[![Upright live simulator](assets/upright-live.png)](https://aryanhood.github.io/self_balance_robot/)

## Why this exists

Balancing a real two-wheeled robot requires handling unstable inverted-pendulum dynamics under real hardware impairments: noisy accelerometers, drifting gyroscopes, quantized wheel encoders, actuator deadband, and 10 ms control-loop latency.

- **Tilt-only PID** stabilizes upright angle, but drifts across the floor and leans off-center when the gyro drifts.
- **Discrete LQG (`dlqr` + 5-state Kalman filter)** fuses wheel encoders and IMU readings to estimate gyroscope bias online while stabilizing both tilt and position simultaneously, cutting motor effort by **48.9%** and wheel drift by **95.7%** — and staying upright even under `+15%` payload mass mismatch, `10 ms` loop lag, and `±0.25 N` motor deadband.

## What's in the repo

- `src/physics/plant.py` & `sensors.py` — Coupled Newton–Euler nonlinear RK4 dynamics, analytical upright linearization, exact ZOH discretization, and hardware sensor/delay/deadband simulation.
- `src/control/` — Saturated `PIDController`, continuous CARE & discrete DARE `LQRController` (controllability + stability checks), and 5-state `StateKalmanFilter` + `LQGController`.
- `firmware/` — Header-only, zero-allocation C++17 `LqgBalanceController` (`firmware/include/upright_controller.hpp`) using precomputed steady-state DARE gains for deterministic 100 Hz MCU or ROS 2 loops.
- `web/` — React + TypeScript simulator running the exact nonlinear RK4 plant with an **Ideal vs. Noisy IMU + 10 ms Delay** toggle.

## Run locally

**Python tests & simulation:**

```bash
pip install -r requirements.txt
pytest -q
python -m src.simulation.compare_pid_vs_lqr
```

**C++17 embedded controller:**

```bash
cmake -S firmware -B firmware/build && cmake --build firmware/build
./firmware/build/upright_example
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
| **Optimal LQR (rank-4 CARE)** | **`0.00259 rad`** | **`0.026 m` (`-95.7%`)** | **`8.54°`** | **`252.70` (`-48.9%`)** |
| **Kalman LQG (noisy IMU + gyro bias + 10 ms lag + +15% mass)** | **`< 2.5°`** | **`< 0.25 m`** | **`8.58°`** | **Verified in CI** |

MIT License
