# Upright

Control stack, 5-state Kalman LQG estimator, zero-allocation C++17 firmware header, and interactive browser simulator for a two-wheeled self-balancing robot.

[Try it in your browser](https://aryanhood.github.io/self_balance_robot/)

[![Upright live simulator](assets/upright-live.png)](https://aryanhood.github.io/self_balance_robot/)

## Physical problem

A two-wheeled mobile robot is open-loop unstable around vertical equilibrium. On real hardware, a controller cannot assume noise-free state feedback: wheel encoders are quantized, accelerometers pick up motion vibration, MEMS gyroscopes carry turn-on and thermal bias, motor gearboxes have static-friction deadband, and digital loops introduce 10–20 ms of transport delay.

Single-loop tilt PID stabilizes upright angle after a push, but integrates sensor errors into horizontal velocity, drifting across the floor and leaning off-center whenever gyroscope bias shifts.

## Approach and fundamentals

Upright models the coupled translational–rotational Newton–Euler dynamics (`[p, p_dot, theta, theta_dot]`), derives the exact upright Jacobian (controllability rank 4), discretizes with exact zero-order hold (`ZOH`), and synthesizes an output-feedback Linear–Quadratic–Gaussian (LQG) controller via the separation principle (Åström & Murray, 2008; Franklin et al., 2015):

- **Discrete ZOH LQR (`dlqr`):** Solves the discrete algebraic Riccati equation on `(Ad, Bd)` so horizontal drive force stabilizes both tilt and wheel position simultaneously within `±15 N` actuator saturation.
- **5-state Kalman filter (Kalman, 1960):** Augments physical state with online gyroscope bias (`[p, p_dot, theta, theta_dot, gyro_bias]`), fusing quantized encoders, noisy accelerometer tilt, and biased rate gyro readings to cancel steady-state lean.
- **Zero-allocation C++17 firmware parity:** `firmware/include/upright_controller.hpp` embeds the exact precomputed steady-state DARE matrices (`kLqrGain`, `kF`, `kG`, `kL`) verified to `< 1e-10` tolerance against Python synthesis in CI.

## Verified results

6-second nonlinear RK4 runs (`Ts = 10 ms`, `±15 N` motor limit, `0.15 rad` shove at `t = 1.0 s`):

| Controller / stress condition | Final tilt | Final wheel position | Peak tilt | Motor effort (`Σu²`) |
|---|---:|---:|---:|---:|
| Classic PID (`Kp=45, Ki=5, Kd=2`) | `-0.00057 rad` | `0.602 m` | `8.56°` | `494.71` |
| **Optimal LQR (rank-4 CARE)** | **`0.00259 rad`** | **`0.026 m` (`-95.7%`)** | **`8.54°`** | **`252.70` (`-48.9%`)** |

**Hardware-in-the-loop LQG robustness envelope** (`scripts/robustness_envelope.py`, quantized encoder `2000 ticks/m`, `σ_acc = 0.015 rad`, `σ_gyro = 0.025 rad/s`, `±0.25 N` deadband):

| Sweep (`14/14` passing conditions) | Peak tilt | Final tilt | Final wheel pos | Bias error |
|---|---:|---:|---:|---:|
| Payload mass mismatch (`-25%` to `+35%`, `10 ms` lag) | `8.49°–8.52°` | `0.295°–0.306°` | `-0.098` to `-0.096 m` | `≤ 0.0078 rad/s` |
| Loop transport delay (`0 ms`, `10 ms`, `20 ms`) | `8.50°–8.54°` | `0.256°–0.326°` | `-0.097` to `-0.095 m` | `0.0077 rad/s` |
| Gyroscope turn-on bias (`-0.08` to `+0.08 rad/s`) | `8.44°–8.61°` | `0.254°–0.411°` | `-0.131` to `-0.023 m` | `≤ 0.0085 rad/s` |

## What is in the repo

- `src/physics/plant.py` & `sensors.py` — Coupled Newton–Euler RK4 dynamics, analytical Jacobian, ZOH discretization, and seeded encoder/IMU/delay/deadband model.
- `src/control/` — Saturated `PIDController`, CARE/DARE `LQRController`, and 5-state `StateKalmanFilter` + `LQGController`.
- `firmware/` — Header-only C++17 `LqgBalanceController` (`firmware/include/upright_controller.hpp`) for deterministic 100 Hz MCU or ROS 2 control loops.
- `scripts/robustness_envelope.py` — Sweeps mass mismatch, loop delay, and gyro bias across 14 operating points.
- `web/` — React + TypeScript simulator running the exact nonlinear RK4 plant with an **Ideal vs. Noisy IMU + 10 ms Delay** toggle.

## Run locally

```bash
pip install -r requirements.txt
pytest -q
python -m src.simulation.compare_pid_vs_lqr
python scripts/robustness_envelope.py
```

**C++17 embedded controller & browser simulator:**

```bash
cmake -S firmware -B firmware/build && cmake --build firmware/build
./firmware/build/upright_example

cd web && npm install && npm run check && npm run dev
```

## References

- Kalman, R. E. (1960). A New Approach to Linear Filtering and Prediction Problems. *Journal of Basic Engineering*, 82(1), 35–45.
- Åström, K. J., & Murray, R. M. (2008). *Feedback Systems: An Introduction for Scientists and Engineers*. Princeton University Press.
- Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2015). *Feedback Control of Dynamic Systems*. Pearson.

MIT License
