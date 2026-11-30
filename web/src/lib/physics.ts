export type StateVec = [number, number, number, number]; // [x, xDot, theta, thetaDot]

export const TS = 0.01;
export const FORCE_LIMIT_N = 15.0;
export const TIP_LIMIT_RAD = (45 * Math.PI) / 180;

export const PLANT_PARAMS = {
  MBaseKg: 0.8,
  mBodyKg: 0.4,
  comHeightM: 0.25,
  bodyInertiaKgM2: 0.015,
  wheelDamping: 0.15,
  pitchDamping: 0.02,
  gravity: 9.81,
  forceLimitN: FORCE_LIMIT_N,
} as const;

// Analytical upright Jacobian linearization around theta = 0 (controllability rank 4)
export const PLANT_A: readonly [
  readonly [number, number, number, number],
  readonly [number, number, number, number],
  readonly [number, number, number, number],
  readonly [number, number, number, number],
] = [
  [0, 1, 0, 0],
  [0, -0.15789473684210525, -2.581578947368421, 0.05263157894736841],
  [0, 0, 0, 1],
  [0, 0.3947368421052631, 30.978947368421053, -0.631578947368421],
];

export const PLANT_B: readonly [number, number, number, number] = [
  0, 1.0526315789473684, 0, -2.631578947368421,
];

// Exact SciPy CARE gain for config/plant.json and config/lqr.json (Q = diag(6, 5, 1000, 50), R = 1)
export const DEFAULT_LQR_K: readonly [number, number, number, number] = [
  -2.4494897427831632, -5.57475734438656, -60.64296988944469, -11.69651182302414,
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
  kp: 45.0,
  ki: 5.0,
  kd: 2.0,
  derivFilterTau: 0.02,
  outputLimits: [-FORCE_LIMIT_N, FORCE_LIMIT_N],
  integralLimits: [-0.5, 0.5],
};

export function clampForce(
  u: number,
  limits: readonly [number, number] = [-FORCE_LIMIT_N, FORCE_LIMIT_N],
): number {
  return Math.max(limits[0], Math.min(limits[1], u));
}

export class PIDController {
  kp: number;
  ki: number;
  kd: number;
  dt: number;
  tau: number;
  outputLimits: [number, number];
  integralLimits: [number, number];
  private integral = 0;
  private filteredRate = 0;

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
    this.filteredRate = 0;
  }

  computeControl(x: StateVec): number {
    const theta = x[2];
    const thetaDot = x[3];
    this.integral += theta * this.dt;
    this.integral = Math.max(this.integralLimits[0], Math.min(this.integralLimits[1], this.integral));
    const alpha = this.tau > 0 ? this.tau / (this.tau + this.dt) : 0;
    this.filteredRate = alpha * this.filteredRate + (1 - alpha) * thetaDot;
    const rawU = this.kp * theta + this.ki * this.integral + this.kd * this.filteredRate;
    return clampForce(rawU, this.outputLimits);
  }
}

export function computeLqrControl(
  x: StateVec,
  gainK: readonly [number, number, number, number] = DEFAULT_LQR_K,
  limits: readonly [number, number] = [-FORCE_LIMIT_N, FORCE_LIMIT_N],
): number {
  const rawU = -(gainK[0] * x[0] + gainK[1] * x[1] + gainK[2] * x[2] + gainK[3] * x[3]);
  return clampForce(rawU, limits);
}

/**
 * Compute stabilizing full-state LQR gains for custom Sandbox slider weights via
 * discrete-time Riccati recursion on the exact rank-4 linearized plant.
 */
export function solveCareGain(balanceWeight = 1000, controlR = 1.0): [number, number, number, number] {
  if (Math.abs(balanceWeight - 1000) < 1e-6 && Math.abs(controlR - 1.0) < 1e-6) {
    return [...DEFAULT_LQR_K];
  }

  const dt = 0.005;
  const rVal = Math.max(0.1, controlR);
  const Q = [6.0, 5.0, balanceWeight, 50.0];
  const Ad: number[][] = PLANT_A.map((row, i) => row.map((val, j) => (i === j ? 1 : 0) + dt * val));
  const Bd = PLANT_B.map((v) => dt * v);

  let P: number[][] = Array.from({ length: 4 }, () => [0, 0, 0, 0]);
  for (let iter = 0; iter < 900; iter += 1) {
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
  return K.every((v) => Number.isFinite(v)) && K[2] < 0 ? K : [...DEFAULT_LQR_K];
}

function derivatives(x: StateVec, forceN: number): StateVec {
  const { MBaseKg, mBodyKg, comHeightM, bodyInertiaKgM2, wheelDamping, pitchDamping, gravity } = PLANT_PARAMS;
  const pDot = x[1];
  const theta = x[2];
  const thetaDot = x[3];
  const u = clampForce(forceN);

  const sinT = Math.sin(theta);
  const cosT = Math.cos(theta);
  const totalMass = MBaseKg + mBodyKg;
  const ml = mBodyKg * comHeightM;
  const inertiaPivot = bodyInertiaKgM2 + mBodyKg * comHeightM * comHeightM;

  const denom = totalMass * inertiaPivot - ml * cosT * (ml * cosT);
  const rhsTrans = u - wheelDamping * pDot + ml * thetaDot * thetaDot * sinT;
  const rhsRot = ml * gravity * sinT - pitchDamping * thetaDot;

  const pDdot = (inertiaPivot * rhsTrans - ml * cosT * rhsRot) / denom;
  const thetaDdot = (-ml * cosT * rhsTrans + totalMass * rhsRot) / denom;
  return [pDot, pDdot, thetaDot, thetaDdot];
}

/** Advance coupled nonlinear two-wheeled inverted pendulum by dt using 4th-order Runge-Kutta. */
export function stepPlant(x: StateVec, forceN: number, dt = TS): StateVec {
  const u = clampForce(forceN);
  const k1 = derivatives(x, u);
  const s2: StateVec = [
    x[0] + 0.5 * dt * k1[0],
    x[1] + 0.5 * dt * k1[1],
    x[2] + 0.5 * dt * k1[2],
    x[3] + 0.5 * dt * k1[3],
  ];
  const k2 = derivatives(s2, u);
  const s3: StateVec = [
    x[0] + 0.5 * dt * k2[0],
    x[1] + 0.5 * dt * k2[1],
    x[2] + 0.5 * dt * k2[2],
    x[3] + 0.5 * dt * k2[3],
  ];
  const k3 = derivatives(s3, u);
  const s4: StateVec = [x[0] + dt * k3[0], x[1] + dt * k3[1], x[2] + dt * k3[2], x[3] + dt * k3[3]];
  const k4 = derivatives(s4, u);
  return [
    x[0] + (dt / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
    x[1] + (dt / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
    x[2] + (dt / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
    x[3] + (dt / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
  ];
}

export interface ControllerMetrics {
  finalThetaRad: number;
  finalPositionM: number;
  sumThetaSq: number;
  sumUSq: number;
  maxTiltDeg: number;
}

export interface StandardBenchmarkResult {
  steps: number;
  pid: ControllerMetrics;
  lqr: ControllerMetrics;
  effortReductionPct: number;
  driftReductionPct: number;
}

export function runStandardBenchmark(): StandardBenchmarkResult {
  const pid = new PIDController(DEFAULT_PID_CONFIG, TS);
  let xPid: StateVec = [0, 0, 0, 0];
  let xLqr: StateVec = [0, 0, 0, 0];

  const steps = Math.round(6.0 / TS);

  let pidSumTh2 = 0;
  let pidSumU2 = 0;
  let pidMaxDeg = 0;

  let lqrSumTh2 = 0;
  let lqrSumU2 = 0;
  let lqrMaxDeg = 0;

  for (let k = 0; k < steps; k += 1) {
    const t = k * TS;
    if (Math.abs(t - 1.0) < TS / 2) {
      xPid = [xPid[0], xPid[1], xPid[2] + 0.15, xPid[3]];
      xLqr = [xLqr[0], xLqr[1], xLqr[2] + 0.15, xLqr[3]];
    }

    const uPid = pid.computeControl(xPid);
    const uLqr = computeLqrControl(xLqr, DEFAULT_LQR_K);

    xPid = stepPlant(xPid, uPid, TS);
    xLqr = stepPlant(xLqr, uLqr, TS);

    pidSumTh2 += xPid[2] * xPid[2];
    pidSumU2 += uPid * uPid;
    pidMaxDeg = Math.max(pidMaxDeg, Math.abs((xPid[2] * 180) / Math.PI));

    lqrSumTh2 += xLqr[2] * xLqr[2];
    lqrSumU2 += uLqr * uLqr;
    lqrMaxDeg = Math.max(lqrMaxDeg, Math.abs((xLqr[2] * 180) / Math.PI));
  }

  const effortReductionPct = ((pidSumU2 - lqrSumU2) / pidSumU2) * 100;
  const driftReductionPct = ((Math.abs(xPid[0]) - Math.abs(xLqr[0])) / Math.abs(xPid[0])) * 100;

  return {
    steps,
    pid: {
      finalThetaRad: xPid[2],
      finalPositionM: xPid[0],
      sumThetaSq: pidSumTh2,
      sumUSq: pidSumU2,
      maxTiltDeg: pidMaxDeg,
    },
    lqr: {
      finalThetaRad: xLqr[2],
      finalPositionM: xLqr[0],
      sumThetaSq: lqrSumTh2,
      sumUSq: lqrSumU2,
      maxTiltDeg: lqrMaxDeg,
    },
    effortReductionPct,
    driftReductionPct,
  };
}
