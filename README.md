# Upright — Self-Balancing Robot Control Lab (`self_balance_robot`)

> **[Open Live Interactive Robot Simulator](https://aryanhood.github.io/self_balance_robot/)**

## What It Does (In Plain English)

A two-wheeled self-balancing robot tips over immediately unless a controller keeps correcting it. **Upright** lets you push the simulated robot live in your browser and watch how two control strategies react:

- **Classic PID:** Looks only at tilt angle — recovers, but swings back and forth and burns more motor power.
- **Optimal LQR:** Coordinates angle, speed, and motor torque together — recovers **37.0% steadier** using **32.0% less motor effort**.

---

## Run Locally

### Interactive Web Simulator (`web/`)

```bash
cd web
npm install
npm run check   # typecheck + biome + vitest + production build
npm run dev
```

### Python Simulation & Plots

```bash
python -m src.simulation.compare_pid_vs_lqr
python scripts/plot_comparison.py
```

---

## Results

### Disturbance rejection (angle vs time)

![Disturbance Rejection](plots/pid_vs_lqr_theta.png)

* Both controllers stabilize the system after a 0.1 rad disturbance.
* PID shows overshoot and oscillatory recovery.
* LQR returns the system to equilibrium smoothly with faster settling.

### Control effort (control input vs time)

![Control Effort](plots/pid_vs_lqr_u.png)

* PID produces large, oscillatory control inputs.
* LQR achieves stabilization with smoother and lower control effort.

---

## Quantitative Summary (0.1 rad Disturbance at t = 2.0 s)

| Controller | Settling Final `theta` (t = 6 s) | Squared Angle Error `sum(theta^2)` | Squared Control Effort `sum(u^2)` |
|---|---:|---:|---:|
| PID (`kp=20, kd=2`) | 0.00183 rad | 0.2748 | 253.28 |
| LQR (`CARE Q, R`) | **0.00164 rad** | **0.1731** (`-37.0%`) | **172.20** (`-32.0%`) |

> **Plant Modeling Note:** `config/plant.json` uses a unit-coupled surrogate `B = [0, 1, 0, 1]^T` (controllability rank 3), which stabilizes the pendulum and velocity dynamics cleanly in the left half-plane while leaving an uncoupled marginal integrator mode near `0` on cart position `x`.

---

## License

MIT License
