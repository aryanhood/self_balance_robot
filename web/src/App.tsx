import { ArrowLeft, ArrowRight, FlaskConical, Github, Pause, Play, RotateCcw, Sliders } from "lucide-react";
import { type ReactElement, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { RobotCanvas } from "./components/RobotCanvas";
import { TelemetryCharts, type TelemetrySample } from "./components/TelemetryCharts";
import {
  DEFAULT_LQR_K,
  DEFAULT_PID_CONFIG,
  PIDController,
  type StateVec,
  TIP_LIMIT_RAD,
  TS,
  runStandardBenchmark,
  solveCareGain,
  stepPlant,
} from "./lib/physics";

type Tab = "race" | "sandbox" | "lab";

const PUSH_STRENGTHS = [
  { id: "gentle", label: "Gentle Tap (3°)", rad: (3 * Math.PI) / 180 },
  { id: "lab", label: "Lab Impulse (5.7°)", rad: 0.1 },
  { id: "hard", label: "Hard Shove (12°)", rad: (12 * Math.PI) / 180 },
] as const;

export default function App(): ReactElement {
  const [tab, setTab] = useState<Tab>("race");

  // --- Side-by-Side Race state ---
  const [raceRunning, setRaceRunning] = useState(true);
  const [pushStrength, setPushStrength] = useState<(typeof PUSH_STRENGTHS)[number]["id"]>("lab");
  const [racePushPulse, setRacePushPulse] = useState<-1 | 0 | 1>(0);

  const racePidRef = useRef(new PIDController(DEFAULT_PID_CONFIG, TS));
  const raceStateRef = useRef<{
    t: number;
    pidX: StateVec;
    lqrX: StateVec;
    pidU: number;
    lqrU: number;
    pidWobble: number;
    lqrWobble: number;
    pidEnergy: number;
    lqrEnergy: number;
    history: TelemetrySample[];
  }>({
    t: 0,
    pidX: [0, 0, 0.1, 0],
    lqrX: [0, 0, 0.1, 0],
    pidU: 0,
    lqrU: 0,
    pidWobble: 0,
    lqrWobble: 0,
    pidEnergy: 0,
    lqrEnergy: 0,
    history: [],
  });
  const [raceSnap, setRaceSnap] = useState(() => ({
    t: 0,
    pidX: [0, 0, 0.1, 0] as StateVec,
    lqrX: [0, 0, 0.1, 0] as StateVec,
    pidU: 0,
    lqrU: 0,
    pidWobble: 0,
    lqrWobble: 0,
    pidEnergy: 0,
    lqrEnergy: 0,
    history: [] as TelemetrySample[],
  }));

  const pushBothRobots = useCallback(
    (dir: -1 | 1) => {
      const mag = PUSH_STRENGTHS.find((p) => p.id === pushStrength)?.rad ?? 0.1;
      const delta = dir * mag;
      const st = raceStateRef.current;
      st.pidX = [st.pidX[0], st.pidX[1], st.pidX[2] + delta, st.pidX[3]];
      st.lqrX = [st.lqrX[0], st.lqrX[1], st.lqrX[2] + delta, st.lqrX[3]];
      setRacePushPulse(dir);
      window.setTimeout(() => setRacePushPulse(0), 260);
    },
    [pushStrength],
  );

  const resetRace = useCallback(() => {
    racePidRef.current.reset();
    raceStateRef.current = {
      t: 0,
      pidX: [0, 0, 0, 0],
      lqrX: [0, 0, 0, 0],
      pidU: 0,
      lqrU: 0,
      pidWobble: 0,
      lqrWobble: 0,
      pidEnergy: 0,
      lqrEnergy: 0,
      history: [],
    };
    setRaceSnap({ ...raceStateRef.current });
  }, []);

  useEffect(() => {
    if (tab !== "race" || !raceRunning) return;
    const id = window.setInterval(() => {
      const st = raceStateRef.current;
      // Advance 2 physics steps (20 ms) per UI tick for smooth 50fps motion
      for (let i = 0; i < 2; i += 1) {
        const pidTipped = Math.abs(st.pidX[2]) > TIP_LIMIT_RAD;
        const lqrTipped = Math.abs(st.lqrX[2]) > TIP_LIMIT_RAD;

        if (!pidTipped) {
          const uPid = racePidRef.current.computeControl(st.pidX);
          st.pidX = stepPlant(st.pidX, uPid, TS);
          st.pidU = uPid;
          st.pidWobble += st.pidX[2] * st.pidX[2];
          st.pidEnergy += uPid * uPid;
        }
        if (!lqrTipped) {
          const uLqr = -(
            DEFAULT_LQR_K[0] * st.lqrX[0] +
            DEFAULT_LQR_K[1] * st.lqrX[1] +
            DEFAULT_LQR_K[2] * st.lqrX[2] +
            DEFAULT_LQR_K[3] * st.lqrX[3]
          );
          st.lqrX = stepPlant(st.lqrX, uLqr, TS);
          st.lqrU = uLqr;
          st.lqrWobble += st.lqrX[2] * st.lqrX[2];
          st.lqrEnergy += uLqr * uLqr;
        }
        st.t += TS;
      }

      st.history.push({
        t: st.t,
        pidThetaDeg: (st.pidX[2] * 180) / Math.PI,
        lqrThetaDeg: (st.lqrX[2] * 180) / Math.PI,
        pidU: st.pidU,
        lqrU: st.lqrU,
      });
      if (st.history.length > 250) st.history.shift();

      setRaceSnap({
        ...st,
        pidX: [...st.pidX] as StateVec,
        lqrX: [...st.lqrX] as StateVec,
        history: [...st.history],
      });
    }, 20);
    return () => window.clearInterval(id);
  }, [tab, raceRunning]);

  // --- Interactive Sandbox state ---
  const [sbController, setSbController] = useState<"lqr" | "pid">("lqr");
  const [sbKp, setSbKp] = useState(DEFAULT_PID_CONFIG.kp);
  const [sbKd, setSbKd] = useState(DEFAULT_PID_CONFIG.kd);
  const [sbBalanceWeight, setSbBalanceWeight] = useState(2000);
  const [sbControlR, setSbControlR] = useState(0.5);
  const [sbGusts, setSbGusts] = useState(false);
  const [sbPulse, setSbPulse] = useState<-1 | 0 | 1>(0);

  const customLqrK = useMemo(() => solveCareGain(sbBalanceWeight, sbControlR), [sbBalanceWeight, sbControlR]);
  const sbPidRef = useRef(new PIDController(DEFAULT_PID_CONFIG, TS));
  const sbStateRef = useRef<{ t: number; x: StateVec; u: number; history: TelemetrySample[] }>({
    t: 0,
    x: [0, 0, 0.08, 0],
    u: 0,
    history: [],
  });
  const [sbSnap, setSbSnap] = useState(() => ({
    t: 0,
    x: [0, 0, 0.08, 0] as StateVec,
    u: 0,
    history: [] as TelemetrySample[],
  }));

  useEffect(() => {
    sbPidRef.current.kp = sbKp;
    sbPidRef.current.kd = sbKd;
  }, [sbKp, sbKd]);

  const shoveSandbox = useCallback((dir: -1 | 1) => {
    const st = sbStateRef.current;
    st.x = [st.x[0], st.x[1], st.x[2] + dir * 0.11, st.x[3]];
    setSbPulse(dir);
    window.setTimeout(() => setSbPulse(0), 260);
  }, []);

  const resetSandbox = useCallback(() => {
    sbPidRef.current.reset();
    sbStateRef.current = { t: 0, x: [0, 0, 0, 0], u: 0, history: [] };
    setSbSnap({ t: 0, x: [0, 0, 0, 0], u: 0, history: [] });
  }, []);

  useEffect(() => {
    if (tab !== "sandbox") return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "ArrowLeft") shoveSandbox(-1);
      if (e.key === "ArrowRight") shoveSandbox(1);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [tab, shoveSandbox]);

  useEffect(() => {
    if (tab !== "sandbox") return;
    let gustTick = 0;
    const id = window.setInterval(() => {
      const st = sbStateRef.current;
      const tipped = Math.abs(st.x[2]) > TIP_LIMIT_RAD;
      for (let i = 0; i < 2; i += 1) {
        if (!tipped) {
          const u =
            sbController === "lqr"
              ? -(
                  customLqrK[0] * st.x[0] +
                  customLqrK[1] * st.x[1] +
                  customLqrK[2] * st.x[2] +
                  customLqrK[3] * st.x[3]
                )
              : sbPidRef.current.computeControl(st.x);
          st.x = stepPlant(st.x, u, TS);
          st.u = u;
        }
        st.t += TS;
      }
      gustTick += 1;
      if (sbGusts && !tipped && gustTick % 95 === 0) {
        const dir: -1 | 1 = gustTick % 190 === 0 ? -1 : 1;
        st.x = [st.x[0], st.x[1], st.x[2] + dir * 0.09, st.x[3]];
        setSbPulse(dir);
        window.setTimeout(() => setSbPulse(0), 220);
      }

      st.history.push({
        t: st.t,
        pidThetaDeg: sbController === "pid" ? (st.x[2] * 180) / Math.PI : 0,
        lqrThetaDeg: sbController === "lqr" ? (st.x[2] * 180) / Math.PI : 0,
        pidU: sbController === "pid" ? st.u : 0,
        lqrU: sbController === "lqr" ? st.u : 0,
      });
      if (st.history.length > 240) st.history.shift();
      setSbSnap({ t: st.t, x: [...st.x] as StateVec, u: st.u, history: [...st.history] });
    }, 20);
    return () => window.clearInterval(id);
  }, [tab, sbController, customLqrK, sbGusts]);

  // --- 6-Second Lab Test ---
  const labResult = useMemo(() => runStandardBenchmark(), []);
  const labSamples: TelemetrySample[] = useMemo(
    () =>
      labResult.series.map((pt) => ({
        t: pt.t,
        pidThetaDeg: (pt.pidTheta * 180) / Math.PI,
        lqrThetaDeg: (pt.lqrTheta * 180) / Math.PI,
        pidU: pt.pidU,
        lqrU: pt.lqrU,
      })),
    [labResult],
  );

  return (
    <div className="min-h-screen bg-[#F9F8F4] text-[#141413]">
      <header className="sticky top-0 z-20 border-b border-[#E5E2D9] bg-white/95 backdrop-blur">
        <div className="mx-auto flex max-w-6xl flex-wrap items-center justify-between gap-3 px-4 py-3.5 sm:px-6">
          <div className="flex items-center gap-3">
            <div className="flex h-9 w-9 items-center justify-center rounded-xl bg-[#EA580C] text-white shadow-xs">
              <svg viewBox="0 0 24 24" className="h-5 w-5" fill="none" aria-hidden="true">
                <line
                  x1="12"
                  y1="5"
                  x2="12"
                  y2="16"
                  stroke="currentColor"
                  strokeWidth="2.5"
                  strokeLinecap="round"
                />
                <circle cx="12" cy="17.5" r="3.5" fill="currentColor" />
              </svg>
            </div>
            <div>
              <h1 className="font-display text-lg font-bold tracking-tight text-[#141413]">Upright</h1>
              <p className="text-xs text-stone-500">
                Push a self-balancing robot and compare Classic PID vs. Optimal LQR live
              </p>
            </div>
          </div>

          <div className="flex items-center gap-2">
            <nav
              aria-label="Workspace modes"
              className="flex flex-wrap rounded-xl border border-[#E5E2D9] bg-[#F9F8F4] p-1 text-xs"
            >
              <button
                type="button"
                onClick={() => setTab("race")}
                className={`inline-flex items-center gap-1.5 rounded-lg px-3.5 py-1.5 font-semibold transition ${
                  tab === "race" ? "bg-white text-[#EA580C] shadow-xs" : "text-stone-600 hover:text-stone-900"
                }`}
              >
                Side-by-Side Race
              </button>
              <button
                type="button"
                onClick={() => setTab("sandbox")}
                className={`inline-flex items-center gap-1.5 rounded-lg px-3.5 py-1.5 font-semibold transition ${
                  tab === "sandbox"
                    ? "bg-white text-[#EA580C] shadow-xs"
                    : "text-stone-600 hover:text-stone-900"
                }`}
              >
                <Sliders className="h-3.5 w-3.5" />
                Interactive Sandbox
              </button>
              <button
                type="button"
                onClick={() => setTab("lab")}
                className={`inline-flex items-center gap-1.5 rounded-lg px-3.5 py-1.5 font-semibold transition ${
                  tab === "lab" ? "bg-white text-[#EA580C] shadow-xs" : "text-stone-600 hover:text-stone-900"
                }`}
              >
                <FlaskConical className="h-3.5 w-3.5" />
                6-Second Lab Test
              </button>
            </nav>

            <a
              href="https://github.com/aryanhood/self_balance_robot"
              target="_blank"
              rel="noreferrer"
              aria-label="GitHub repository"
              className="rounded-lg border border-[#E5E2D9] bg-white p-2 text-stone-500 transition hover:border-stone-300 hover:text-stone-900"
            >
              <Github className="h-4 w-4" />
            </a>
          </div>
        </div>
      </header>

      <main className="mx-auto max-w-6xl px-4 py-6 sm:px-6">
        {tab === "race" && (
          <div className="space-y-5">
            {/* Push Control Bar */}
            <div className="flex flex-wrap items-center justify-between gap-3 rounded-xl border border-[#E5E2D9] bg-white p-4 shadow-xs">
              <div className="flex flex-wrap items-center gap-2">
                <button
                  type="button"
                  onClick={() => pushBothRobots(-1)}
                  className="inline-flex items-center gap-1.5 rounded-lg bg-[#EA580C] px-3.5 py-2 text-xs font-semibold text-white shadow-xs transition hover:bg-orange-700"
                >
                  <ArrowLeft className="h-3.5 w-3.5" />
                  Push Left
                </button>
                <button
                  type="button"
                  onClick={() => pushBothRobots(1)}
                  className="inline-flex items-center gap-1.5 rounded-lg bg-[#EA580C] px-3.5 py-2 text-xs font-semibold text-white shadow-xs transition hover:bg-orange-700"
                >
                  Push Right
                  <ArrowRight className="h-3.5 w-3.5" />
                </button>

                <div className="ml-1 flex flex-wrap rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] p-0.5 text-xs">
                  {PUSH_STRENGTHS.map((p) => (
                    <button
                      key={p.id}
                      type="button"
                      onClick={() => setPushStrength(p.id)}
                      className={`rounded-md px-2.5 py-1 font-medium ${
                        pushStrength === p.id
                          ? "bg-white text-stone-900 shadow-xs"
                          : "text-stone-500 hover:text-stone-900"
                      }`}
                    >
                      {p.label}
                    </button>
                  ))}
                </div>
              </div>

              <div className="flex items-center gap-2">
                <button
                  type="button"
                  onClick={() => setRaceRunning((r) => !r)}
                  className="inline-flex items-center gap-1.5 rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] px-3 py-1.5 text-xs font-semibold text-stone-700 hover:bg-white"
                >
                  {raceRunning ? <Pause className="h-3.5 w-3.5" /> : <Play className="h-3.5 w-3.5" />}
                  {raceRunning ? "Pause" : "Resume"}
                </button>
                <button
                  type="button"
                  onClick={resetRace}
                  className="inline-flex items-center gap-1.5 rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] px-3 py-1.5 text-xs font-semibold text-stone-700 hover:bg-white"
                >
                  <RotateCcw className="h-3.5 w-3.5" />
                  Reset
                </button>
              </div>
            </div>

            {/* Two Robots Side by Side */}
            <div className="grid gap-4 lg:grid-cols-2">
              <RobotCanvas
                title="Classic PID Controller"
                subtitle="Reacts only to current tilt angle; oscillates and swings past zero"
                accent="indigo"
                xMeters={raceSnap.pidX[0]}
                thetaRad={raceSnap.pidX[2]}
                uEffort={raceSnap.pidU}
                tipped={Math.abs(raceSnap.pidX[2]) > TIP_LIMIT_RAD}
                pushPulseDir={racePushPulse}
                onShove={pushBothRobots}
              />
              <RobotCanvas
                title="Optimal LQR Controller"
                subtitle="Balances angle, speed, and motor power together for smooth recovery"
                accent="teal"
                xMeters={raceSnap.lqrX[0]}
                thetaRad={raceSnap.lqrX[2]}
                uEffort={raceSnap.lqrU}
                tipped={Math.abs(raceSnap.lqrX[2]) > TIP_LIMIT_RAD}
                pushPulseDir={racePushPulse}
                onShove={pushBothRobots}
              />
            </div>

            {/* Live Cumulative Scoreboard */}
            <div className="grid gap-3 sm:grid-cols-2">
              <div className="rounded-xl border border-[#E5E2D9] bg-white px-4 py-3 text-xs shadow-xs">
                <div className="font-semibold text-stone-500">Total Angle Wobble (Lower is Steadier)</div>
                <div className="mt-1 flex items-baseline justify-between font-mono">
                  <span className="text-indigo-700">PID: {raceSnap.pidWobble.toFixed(3)}</span>
                  <span className="font-bold text-teal-700">LQR: {raceSnap.lqrWobble.toFixed(3)}</span>
                </div>
              </div>
              <div className="rounded-xl border border-[#E5E2D9] bg-white px-4 py-3 text-xs shadow-xs">
                <div className="font-semibold text-stone-500">
                  Total Motor Energy Used (Lower Saves Battery)
                </div>
                <div className="mt-1 flex items-baseline justify-between font-mono">
                  <span className="text-indigo-700">PID: {raceSnap.pidEnergy.toFixed(1)}</span>
                  <span className="font-bold text-teal-700">LQR: {raceSnap.lqrEnergy.toFixed(1)}</span>
                </div>
              </div>
            </div>

            <TelemetryCharts samples={raceSnap.history} />
          </div>
        )}

        {tab === "sandbox" && (
          <div className="space-y-5">
            <div className="grid gap-5 lg:grid-cols-[1.35fr_0.95fr]">
              <div className="space-y-4">
                <div className="flex flex-wrap items-center justify-between gap-2 rounded-xl border border-[#E5E2D9] bg-white p-3.5 shadow-xs">
                  <div className="flex items-center gap-2">
                    <button
                      type="button"
                      onClick={() => shoveSandbox(-1)}
                      className="inline-flex items-center gap-1 rounded-lg bg-[#EA580C] px-3 py-1.5 text-xs font-semibold text-white hover:bg-orange-700"
                    >
                      <ArrowLeft className="h-3.5 w-3.5" /> Shove Left
                    </button>
                    <button
                      type="button"
                      onClick={() => shoveSandbox(1)}
                      className="inline-flex items-center gap-1 rounded-lg bg-[#EA580C] px-3 py-1.5 text-xs font-semibold text-white hover:bg-orange-700"
                    >
                      Shove Right <ArrowRight className="h-3.5 w-3.5" />
                    </button>
                  </div>

                  <div className="flex items-center gap-2">
                    <button
                      type="button"
                      onClick={() => setSbGusts((g) => !g)}
                      className={`rounded-lg border px-3 py-1.5 text-xs font-semibold ${
                        sbGusts
                          ? "border-orange-300 bg-orange-50 text-orange-800"
                          : "border-[#E5E2D9] bg-[#F9F8F4] text-stone-700"
                      }`}
                    >
                      {sbGusts ? "Random Gusts: ON" : "Random Gusts: OFF"}
                    </button>
                    <button
                      type="button"
                      onClick={resetSandbox}
                      className="inline-flex items-center gap-1 rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] px-3 py-1.5 text-xs font-semibold text-stone-700 hover:bg-white"
                    >
                      <RotateCcw className="h-3.5 w-3.5" /> Reset
                    </button>
                  </div>
                </div>

                <RobotCanvas
                  title={sbController === "lqr" ? "Optimal LQR (Tunable)" : "Classic PID (Tunable)"}
                  subtitle="Click left/right side of the arena or use your keyboard ← / → arrow keys to push"
                  accent={sbController === "lqr" ? "teal" : "indigo"}
                  xMeters={sbSnap.x[0]}
                  thetaRad={sbSnap.x[2]}
                  uEffort={sbSnap.u}
                  tipped={Math.abs(sbSnap.x[2]) > TIP_LIMIT_RAD}
                  pushPulseDir={sbPulse}
                  onShove={shoveSandbox}
                />
              </div>

              {/* Tuning Panel */}
              <div className="rounded-xl border border-[#E5E2D9] bg-white p-5 shadow-xs">
                <h2 className="font-display text-base font-bold text-[#141413]">Tune Controller Behavior</h2>
                <p className="mt-0.5 text-xs text-stone-500">
                  Test how stiffness, damping, or balance weights change stability in real time.
                </p>

                <div className="mt-4 flex rounded-xl border border-[#E5E2D9] bg-[#F9F8F4] p-1 text-xs">
                  <button
                    type="button"
                    onClick={() => setSbController("lqr")}
                    className={`flex-1 rounded-lg py-1.5 font-semibold ${
                      sbController === "lqr" ? "bg-white text-teal-800 shadow-xs" : "text-stone-600"
                    }`}
                  >
                    Optimal LQR
                  </button>
                  <button
                    type="button"
                    onClick={() => setSbController("pid")}
                    className={`flex-1 rounded-lg py-1.5 font-semibold ${
                      sbController === "pid" ? "bg-white text-indigo-800 shadow-xs" : "text-stone-600"
                    }`}
                  >
                    Classic PID
                  </button>
                </div>

                {sbController === "lqr" ? (
                  <div className="mt-5 space-y-4">
                    <label className="block text-xs">
                      <div className="mb-1 flex justify-between font-medium text-stone-700">
                        <span>Balance Tightness (Q angle)</span>
                        <span className="font-mono text-teal-700">{sbBalanceWeight}</span>
                      </div>
                      <input
                        type="range"
                        min={400}
                        max={4500}
                        step={100}
                        value={sbBalanceWeight}
                        onChange={(e) => setSbBalanceWeight(Number(e.target.value))}
                        className="w-full accent-teal-700"
                      />
                    </label>

                    <label className="block text-xs">
                      <div className="mb-1 flex justify-between font-medium text-stone-700">
                        <span>Motor Smoothness Penalty (R)</span>
                        <span className="font-mono text-teal-700">{sbControlR.toFixed(2)}</span>
                      </div>
                      <input
                        type="range"
                        min={0.1}
                        max={2.5}
                        step={0.1}
                        value={sbControlR}
                        onChange={(e) => setSbControlR(Number(e.target.value))}
                        className="w-full accent-teal-700"
                      />
                    </label>

                    <div className="rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] p-3 font-mono text-[11px] text-stone-600">
                      Solved Gains K = [{customLqrK.map((v) => v.toFixed(1)).join(", ")}]
                    </div>
                  </div>
                ) : (
                  <div className="mt-5 space-y-4">
                    <label className="block text-xs">
                      <div className="mb-1 flex justify-between font-medium text-stone-700">
                        <span>Spring Stiffness (Kp)</span>
                        <span className="font-mono text-indigo-700">{sbKp.toFixed(1)}</span>
                      </div>
                      <input
                        type="range"
                        min={8}
                        max={36}
                        step={0.5}
                        value={sbKp}
                        onChange={(e) => setSbKp(Number(e.target.value))}
                        className="w-full accent-indigo-600"
                      />
                    </label>

                    <label className="block text-xs">
                      <div className="mb-1 flex justify-between font-medium text-stone-700">
                        <span>Shock Damping (Kd)</span>
                        <span className="font-mono text-indigo-700">{sbKd.toFixed(1)}</span>
                      </div>
                      <input
                        type="range"
                        min={0.4}
                        max={5.0}
                        step={0.2}
                        value={sbKd}
                        onChange={(e) => setSbKd(Number(e.target.value))}
                        className="w-full accent-indigo-600"
                      />
                    </label>
                  </div>
                )}

                <button
                  type="button"
                  onClick={() => {
                    setSbKp(DEFAULT_PID_CONFIG.kp);
                    setSbKd(DEFAULT_PID_CONFIG.kd);
                    setSbBalanceWeight(2000);
                    setSbControlR(0.5);
                    resetSandbox();
                  }}
                  className="mt-5 w-full rounded-lg border border-[#E5E2D9] bg-[#F9F8F4] py-2 text-xs font-semibold text-stone-700 hover:bg-stone-100"
                >
                  Restore Factory Defaults
                </button>
              </div>
            </div>

            <TelemetryCharts
              samples={sbSnap.history}
              showPid={sbController === "pid"}
              showLqr={sbController === "lqr"}
            />
          </div>
        )}

        {tab === "lab" && (
          <div className="space-y-5">
            <div className="rounded-xl border border-[#E5E2D9] bg-white p-5 shadow-xs">
              <h2 className="font-display text-base font-bold text-[#141413]">
                6-Second Disturbance Benchmark (0.1 rad Push at t = 2.0 s)
              </h2>
              <p className="mt-1 text-xs text-stone-500">
                Exact browser reproduction of the repository&apos;s Python control simulation (`Ts = 10 ms`,
                600 steps).
              </p>

              <div className="mt-4 grid gap-3 sm:grid-cols-3">
                <div className="rounded-xl border border-teal-200 bg-teal-50/70 p-4">
                  <div className="text-[11px] font-semibold uppercase tracking-wider text-teal-800">
                    Less Tilt Wobble
                  </div>
                  <div className="mt-1 font-mono text-2xl font-bold text-teal-900">
                    -{labResult.angleReductionPct.toFixed(1)}%
                  </div>
                  <div className="mt-0.5 text-xs text-teal-800">
                    LQR {labResult.lqr.sumThetaSq.toFixed(4)} vs PID {labResult.pid.sumThetaSq.toFixed(4)}
                  </div>
                </div>

                <div className="rounded-xl border border-teal-200 bg-teal-50/70 p-4">
                  <div className="text-[11px] font-semibold uppercase tracking-wider text-teal-800">
                    Less Motor Effort
                  </div>
                  <div className="mt-1 font-mono text-2xl font-bold text-teal-900">
                    -{labResult.effortReductionPct.toFixed(1)}%
                  </div>
                  <div className="mt-0.5 text-xs text-teal-800">
                    LQR {labResult.lqr.sumUSq.toFixed(2)} vs PID {labResult.pid.sumUSq.toFixed(2)}
                  </div>
                </div>

                <div className="rounded-xl border border-[#E5E2D9] bg-[#F9F8F4] p-4">
                  <div className="text-[11px] font-semibold uppercase tracking-wider text-stone-500">
                    Final Angle at t = 6 s
                  </div>
                  <div className="mt-1 font-mono text-2xl font-bold text-stone-900">
                    {labResult.lqr.finalThetaRad.toFixed(5)} rad
                  </div>
                  <div className="mt-0.5 text-xs text-stone-500">
                    PID settles at {labResult.pid.finalThetaRad.toFixed(5)} rad
                  </div>
                </div>
              </div>
            </div>

            <TelemetryCharts samples={labSamples} titleSuffix=" · 6s Run" />
          </div>
        )}
      </main>
    </div>
  );
}
