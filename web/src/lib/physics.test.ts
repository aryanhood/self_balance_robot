import { describe, expect, it } from "vitest";
import { DEFAULT_LQR_K, runStandardBenchmark, solveCareGain } from "./physics";

describe("Upright Nonlinear RK4 Physics & Python Parity", () => {
  it("matches exact Python nonlinear RK4 6-second impulse benchmark", () => {
    const res = runStandardBenchmark();

    expect(res.steps).toBe(600);
    expect(res.pid.finalPositionM).toBeCloseTo(0.602, 2);
    expect(res.pid.sumUSq).toBeCloseTo(494.71, 0);
    expect(res.pid.finalThetaRad).toBeCloseTo(-0.00057, 4);

    expect(res.lqr.finalPositionM).toBeCloseTo(0.026, 2);
    expect(res.lqr.sumUSq).toBeCloseTo(252.7, 0);
    expect(res.lqr.finalThetaRad).toBeCloseTo(0.00259, 4);

    expect(res.effortReductionPct).toBeCloseTo(48.9, 0);
    expect(res.driftReductionPct).toBeCloseTo(95.7, 0);
  });

  it("solves custom CARE gains cleanly on rank-4 plant without NaNs", () => {
    const defaultGain = solveCareGain(1000, 1.0);
    expect(defaultGain[2]).toBeCloseTo(DEFAULT_LQR_K[2], 6);

    const stifferGain = solveCareGain(2400, 0.6);
    expect(stifferGain[2]).toBeLessThan(DEFAULT_LQR_K[2]);
    expect(stifferGain.every((v) => Number.isFinite(v))).toBe(true);
  });
});
