import { describe, expect, it } from "vitest";
import { DEFAULT_LQR_K, runStandardBenchmark, solveCareGain } from "./physics";

describe("Upright Physics & Python Parity", () => {
  it("matches exact repository PID vs LQR 6-second disturbance metrics", () => {
    const res = runStandardBenchmark();

    expect(res.series).toHaveLength(600);
    expect(res.pid.sumThetaSq).toBeCloseTo(0.2748, 3);
    expect(res.pid.sumUSq).toBeCloseTo(253.28, 1);
    expect(res.pid.finalThetaRad).toBeCloseTo(0.00183, 4);

    expect(res.lqr.sumThetaSq).toBeCloseTo(0.1731, 3);
    expect(res.lqr.sumUSq).toBeCloseTo(172.2, 1);
    expect(res.lqr.finalThetaRad).toBeCloseTo(0.00164, 4);

    expect(res.angleReductionPct).toBeCloseTo(37.0, 0);
    expect(res.effortReductionPct).toBeCloseTo(32.0, 0);
  });

  it("solves custom CARE gains cleanly without NaNs", () => {
    const defaultGain = solveCareGain(2000, 0.5);
    expect(defaultGain[2]).toBeCloseTo(DEFAULT_LQR_K[2], 6);

    const stifferGain = solveCareGain(4000, 0.3);
    expect(stifferGain[2]).toBeGreaterThan(DEFAULT_LQR_K[2]);
    expect(stifferGain.every((v) => Number.isFinite(v))).toBe(true);
  });
});
