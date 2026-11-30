"""Physical and control-theoretic invariants for the two-wheeled balancing robot."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.control.lqr import LQRController
from src.control.pid import PIDController
from src.physics.plant import InvertedPendulumPlant, PlantParams
from src.simulation.compare_pid_vs_lqr import run_comparison, simulate_impulse


def _load_json(path: Path) -> dict[str, Any]:
    data: dict[str, Any] = json.loads(path.read_text(encoding="utf-8"))
    return data


def test_plant_is_controllable_unstable_and_physically_consistent() -> None:
    params = PlantParams.from_json(ROOT / "config" / "plant.json")
    plant = InvertedPendulumPlant(params)
    a, b = plant.linearize()

    assert plant.controllability_rank() == 4
    open_poles = plant.open_loop_poles()
    assert float(np.max(np.real(open_poles))) > 4.0, "Upright inverted pendulum must be open-loop unstable"

    # Pushing wheels forward (+u) at upright equilibrium must accelerate the chassis backward (ddtheta < 0)
    deriv = plant.derivatives(np.zeros(4, dtype=np.float64), force_n=5.0)
    assert deriv[1] > 0.0
    assert deriv[3] < 0.0
    assert b[1, 0] > 0.0
    assert b[3, 0] < 0.0


def test_lqr_stabilizes_all_four_closed_loop_modes() -> None:
    params = PlantParams.from_json(ROOT / "config" / "plant.json")
    plant = InvertedPendulumPlant(params)
    a, b = plant.linearize()
    lqr = LQRController.from_config(a, b, _load_json(ROOT / "config" / "lqr.json"))

    closed_poles = lqr.closed_loop_poles()
    assert np.all(np.real(closed_poles) < -0.5)


def test_lqr_rejects_uncontrollable_plant() -> None:
    a = np.array([[0.0, 1.0], [0.0, 0.0]])
    b = np.array([[0.0], [0.0]])
    with pytest.raises(ValueError, match="not fully controllable"):
        LQRController(a, b, np.eye(2), np.eye(1))


def test_lqr_uses_less_effort_and_eliminates_wheel_drift_under_nonlinear_rk4() -> None:
    pid_run, lqr_run = run_comparison(ROOT / "config")
    limit = PlantParams.from_json(ROOT / "config" / "plant.json").force_limit_n

    # Both controllers respect the exact same actuator saturation limits
    assert float(np.max(np.abs(pid_run.forces_n))) <= limit + 1e-12
    assert float(np.max(np.abs(lqr_run.forces_n))) <= limit + 1e-12

    # Both stay upright and settle close to vertical
    assert pid_run.max_tilt_deg < 15.0
    assert lqr_run.max_tilt_deg < 15.0
    assert abs(pid_run.final_angle_rad) < 0.01
    assert abs(lqr_run.final_angle_rad) < 0.01

    # Full-state LQR cuts motor effort and returns the wheelbase to its starting mark
    assert lqr_run.sum_effort_sq < 0.7 * pid_run.sum_effort_sq
    assert abs(lqr_run.final_position_m) < 0.05
    assert abs(pid_run.final_position_m) > 0.4


def test_controllers_recover_from_hard_nonlinear_shove() -> None:
    params = PlantParams.from_json(ROOT / "config" / "plant.json")
    plant = InvertedPendulumPlant(params)
    a, b = plant.linearize()
    lqr = LQRController.from_config(a, b, _load_json(ROOT / "config" / "lqr.json"))

    run = simulate_impulse(plant, lqr, duration_s=6.0, impulse_time_s=0.5, impulse_rad=0.25)
    assert run.max_tilt_deg < 20.0
    assert abs(run.final_angle_rad) < 0.01
    assert abs(run.final_position_m) < 0.08
