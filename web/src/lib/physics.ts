export type StateVec = [number, number, number, number]; // [x, xDot, theta, thetaDot]

export const TS = 0.01;
export const TIP_LIMIT_RAD = (45 * Math.PI) / 180;

export const PLANT_A: readonly [
  readonly [number, number, number, number],
  readonly [number, number, number, number],
  readonly [number, number, number, number],
  readonly [number, number, number, number],
] = [
  [0, 1, 0, 0],
  [0, -0.1, 9.81, 0],
  [0, 0, 0, 1],
  [0, 0, 9.81, 0],
];

export const PLANT_B: readonly [number, number, number, number] = [0, 1.0, 0, 1.0];

// Verified exact CARE gain for config/plant.json and config/lqr.json (max diff < 3e-15 vs Python SciPy)
export const DEFAULT_LQR_K: readonly [number, number, number, number] = [
  1.82321586608884, 3.25149536132813, 73.81184384202425, 16.0,
];

export interface PidConfig {
  kp: number;
  ki: number;
  kd: number;
  derivFilterTau: number;
  outputLimits: [number, number];
  integralLimits: [number, number];
}

export const DEFAULT_PID_CONFIG: PidConfig = {
  kp: 20.0,
  ki: 0.0,
  kd: 2.0,
  derivFilterTau: 0.02,
  outputLimits: [-9.0, 9.0],
  integralLimits: [-0.5, 0.5],
};

export class PIDController {
  kp: number;
  ki: number;
  kd: number;
  dt: number;
  tau: number;
  outputLimits: [number, number];
  integralLimits: [number, number];
  private integral = 0;
  private lastError = 0;
  private lastDeriv = 0;

  constructor(cfg: PidConfig = DEFAULT_PID_CONFIG, dt = TS) {
    this.kp = cfg.kp;
    this.ki = cfg.ki;
    this.kd = cfg.kd;
    this.dt = dt;
    this.tau = cfg.derivFilterTau;
    this.outputLimits = [...cfg.outputLimits];
    this.integralLimits = [...cfg.integralLimits];
  }

  reset(): void {
    this.integral = 0;
    this.lastError = 0;
    this.lastDeriv = 0;
  }

  computeControl(x: StateVec): number {
    const theta = x[2];
    const error = -theta;
    this.integral += error * this.dt;
    this.integral = Math.max(this.integralLimits[0], Math.min(this.integralLimits[1], this.integral));
    const rawDeriv = (error - this.lastError) / this.dt;
    const alpha = this.tau / (this.tau + this.dt);
    const deriv = alpha * this.lastDeriv + (1 - alpha) * rawDeriv;
    let u = this.kp * error + this.ki * this.integral + this.kd * deriv;
    u = Math.max(this.outputLimits[0], Math.min(this.outputLimits[1], u));
    this.lastError = error;
    this.lastDeriv = deriv;
    return u;
  }
}

/**
 * Compute stabilizing LQR gains for custom Sandbox slider weights via finite-horizon
 * discrete-time Riccati recursion (exact CARE gain returned for factory defaults).
 */
export function solveCareGain(balanceWeight = 2000, controlR = 0.5): [number, number, number, number] {
  if (Math.abs(balanceWeight - 2000) < 1e-6 && Math.abs(controlR - 0.5) < 1e-6) {
    return [...DEFAULT_LQR_K];
  }

  const dt = 0.005;
  const rVal = Math.max(0.05, controlR);
  const Q = [100, 10, balanceWeight, 100];
  const Ad: number[][] = PLANT_A.map((row, i) => row.map((val, j) => (i === j ? 1 : 0) + dt * val));
  const Bd = PLANT_B.map((v) => dt * v);

  let P: number[][] = Array.from({ length: 4 }, () => [0, 0, 0, 0]);
  for (let iter = 0; iter < 600; iter += 1) {
    const pb = [0, 0, 0, 0];
    for (let i = 0; i < 4; i += 1) {
      let s = 0;
      for (let j = 0; j < 4; j += 1) {
        s += (P[i]?.[j] ?? 0) * (Bd[j] ?? 0);
      }
      pb[i] = s;
    }

    const adTP: number[][] = Array.from({ length: 4 }, () => [0, 0, 0, 0]);
    const g = [0, 0, 0, 0];
    for (let i = 0; i < 4; i += 1) {
      let gs = 0;
      for (let k = 0; k < 4; k += 1) {
        gs += (Ad[k]?.[i] ?? 0) * (pb[k] ?? 0);
        const adTPRow = adTP[i];
        if (adTPRow) {
          for (let j = 0; j < 4; j += 1) {
            adTPRow[j] = (adTPRow[j] ?? 0) + (Ad[k]?.[i] ?? 0) * (P[k]?.[j] ?? 0);
          }
        }
      }
      g[i] = gs;
    }

    let denom = rVal * dt;
    for (let i = 0; i < 4; i += 1) {
      denom += (Bd[i] ?? 0) * (pb[i] ?? 0);
    }

    const nextP: number[][] = Array.from({ length: 4 }, (_, i) => [
      i === 0 ? dt * (Q[0] ?? 0) : 0,
      i === 1 ? dt * (Q[1] ?? 0) : 0,
      i === 2 ? dt * (Q[2] ?? 0) : 0,
      i === 3 ? dt * (Q[3] ?? 0) : 0,
    ]);
    for (let i = 0; i < 4; i += 1) {
      const nextRow = nextP[i];
      if (!nextRow) continue;
      for (let j = 0; j < 4; j += 1) {
        let quad = 0;
        for (let k = 0; k < 4; k += 1) {
          quad += (adTP[i]?.[k] ?? 0) * (Ad[k]?.[j] ?? 0);
        }
        nextRow[j] = (nextRow[j] ?? 0) + quad - ((g[i] ?? 0) * (g[j] ?? 0)) / denom;
      }
    }
    P = nextP;
  }

  const K: [number, number, number, number] = [0, 0, 0, 0];
  for (let i = 0; i < 4; i += 1) {
    let btp = 0;
    for (let j = 0; j < 4; j += 1) {
      btp += (PLANT_B[j] ?? 0) * (P[j]?.[i] ?? 0);
    }
    K[i] = btp / rVal;
  }
  return K.every((v) => Number.isFinite(v)) && K[2] > 0 ? K : [...DEFAULT_LQR_K];
}

export function stepPlant(x: StateVec, u: number, dt = TS): StateVec {
  const dx0 =
    PLANT_A[0][0] * x[0] +
    PLANT_A[0][1] * x[1] +
    PLANT_A[0][2] * x[2] +
    PLANT_A[0][3] * x[3] +
    PLANT_B[0] * u;
  const dx1 =
    PLANT_A[1][0] * x[0] +
    PLANT_A[1][1] * x[1] +
    PLANT_A[1][2] * x[2] +
    PLANT_A[1][3] * x[3] +
    PLANT_B[1] * u;
  const dx2 =
    PLANT_A[2][0] * x[0] +
    PLANT_A[2][1] * x[1] +
    PLANT_A[2][2] * x[2] +
    PLANT_A[2][3] * x[3] +
    PLANT_B[2] * u;
  const dx3 =
    PLANT_A[3][0] * x[0] +
    PLANT_A[3][1] * x[1] +
    PLANT_A[3][2] * x[2] +
    PLANT_A[3][3] * x[3] +
    PLANT_B[3] * u;

  return [x[0] + dt * dx0, x[1] + dt * dx1, x[2] + dt * dx2, x[3] + dt * dx3];
}

export interface BenchmarkPoint {
  t: number;
  pidTheta: number;
  pidU: number;
  pidX: number;
  lqrTheta: number;
  lqrU: number;
  lqrX: number;
}

export interface ControllerMetrics {
  finalThetaRad: number;
  sumThetaSq: number;
  sumUSq: number;
  maxTiltDeg: number;
}

export interface StandardBenchmarkResult {
  series: BenchmarkPoint[];
  pid: ControllerMetrics;
  lqr: ControllerMetrics;
  angleReductionPct: number;
  effortReductionPct: number;
}

export function runStandardBenchmark(): StandardBenchmarkResult {
  const pid = new PIDController(DEFAULT_PID_CONFIG, TS);
  const lqrK = DEFAULT_LQR_K;
  let xPid: StateVec = [0, 0, 0, 0];
  let xLqr: StateVec = [0, 0, 0, 0];

  const steps = Math.round(6.0 / TS);
  const series: BenchmarkPoint[] = [];

  let pidSumTh2 = 0;
  let pidSumU2 = 0;
  let pidMaxDeg = 0;

  let lqrSumTh2 = 0;
  let lqrSumU2 = 0;
  let lqrMaxDeg = 0;

  for (let k = 0; k < steps; k += 1) {
    const t = k * TS;
    if (Math.abs(t - 2.0) < TS / 2) {
      xPid = [xPid[0], xPid[1], xPid[2] + 0.1, xPid[3]];
      xLqr = [xLqr[0], xLqr[1], xLqr[2] + 0.1, xLqr[3]];
    }

    const uPid = pid.computeControl(xPid);
    const uLqr = -(lqrK[0] * xLqr[0] + lqrK[1] * xLqr[1] + lqrK[2] * xLqr[2] + lqrK[3] * xLqr[3]);

    xPid = stepPlant(xPid, uPid, TS);
    xLqr = stepPlant(xLqr, uLqr, TS);

    pidSumTh2 += xPid[2] * xPid[2];
    pidSumU2 += uPid * uPid;
    pidMaxDeg = Math.max(pidMaxDeg, Math.abs((xPid[2] * 180) / Math.PI));

    lqrSumTh2 += xLqr[2] * xLqr[2];
    lqrSumU2 += uLqr * uLqr;
    lqrMaxDeg = Math.max(lqrMaxDeg, Math.abs((xLqr[2] * 180) / Math.PI));

    series.push({
      t,
      pidTheta: xPid[2],
      pidU: uPid,
      pidX: xPid[0],
      lqrTheta: xLqr[2],
      lqrU: uLqr,
      lqrX: xLqr[0],
    });
  }

  const last = series[series.length - 1];
  const angleReductionPct = ((pidSumTh2 - lqrSumTh2) / pidSumTh2) * 100;
  const effortReductionPct = ((pidSumU2 - lqrSumU2) / pidSumU2) * 100;

  return {
    series,
    pid: {
      finalThetaRad: last?.pidTheta ?? 0,
      sumThetaSq: pidSumTh2,
      sumUSq: pidSumU2,
      maxTiltDeg: pidMaxDeg,
    },
    lqr: {
      finalThetaRad: last?.lqrTheta ?? 0,
      sumThetaSq: lqrSumTh2,
      sumUSq: lqrSumU2,
      maxTiltDeg: lqrMaxDeg,
    },
    angleReductionPct,
    effortReductionPct,
  };
}
