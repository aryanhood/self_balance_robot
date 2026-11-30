import type { ReactElement } from "react";

export interface TelemetrySample {
  t: number;
  pidThetaDeg: number;
  lqrThetaDeg: number;
  pidU: number;
  lqrU: number;
}

interface TelemetryChartsProps {
  samples: TelemetrySample[];
  showPid?: boolean;
  showLqr?: boolean;
  titleSuffix?: string;
}

function buildPolyline(
  pts: { x: number; y: number }[],
  minY: number,
  maxY: number,
  padL: number,
  padT: number,
  plotW: number,
  plotH: number,
  minT: number,
  spanT: number,
): string {
  return pts
    .map((p) => {
      const px = padL + ((p.x - minT) / Math.max(0.01, spanT)) * plotW;
      const clamped = Math.max(minY, Math.min(maxY, p.y));
      const py = padT + plotH - ((clamped - minY) / (maxY - minY)) * plotH;
      return `${px.toFixed(1)},${py.toFixed(1)}`;
    })
    .join(" ");
}

export function TelemetryCharts({
  samples,
  showPid = true,
  showLqr = true,
  titleSuffix = "",
}: TelemetryChartsProps): ReactElement {
  const width = 520;
  const height = 168;
  const padL = 36;
  const padR = 14;
  const padT = 14;
  const padB = 24;
  const plotW = width - padL - padR;
  const plotH = height - padT - padB;

  const minT = samples[0]?.t ?? 0;
  const maxT = samples[samples.length - 1]?.t ?? 6;
  const spanT = Math.max(0.5, maxT - minT);

  const maxDeg = Math.max(
    8,
    ...samples.map((s) =>
      Math.max(showPid ? Math.abs(s.pidThetaDeg) : 0, showLqr ? Math.abs(s.lqrThetaDeg) : 0),
    ),
  );
  const degBound = Math.ceil(maxDeg / 2) * 2;
  const uBound = 10;

  const pidThetaPts = samples.map((s) => ({ x: s.t, y: s.pidThetaDeg }));
  const lqrThetaPts = samples.map((s) => ({ x: s.t, y: s.lqrThetaDeg }));
  const pidUPts = samples.map((s) => ({ x: s.t, y: s.pidU }));
  const lqrUPts = samples.map((s) => ({ x: s.t, y: s.lqrU }));

  const zeroY = padT + plotH / 2;

  return (
    <div className="grid gap-4 lg:grid-cols-2">
      {/* Angle Chart */}
      <div className="rounded-xl border border-[#E5E2D9] bg-white p-4 shadow-xs">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <h4 className="text-xs font-bold uppercase tracking-wider text-stone-700">
            Tilt Angle (Degrees){titleSuffix}
          </h4>
          <div className="flex items-center gap-3 text-[11px] font-medium">
            {showPid && (
              <span className="inline-flex items-center gap-1.5 text-indigo-700">
                <span className="h-2 w-2 rounded-full bg-indigo-600" /> Classic PID
              </span>
            )}
            {showLqr && (
              <span className="inline-flex items-center gap-1.5 text-teal-700">
                <span className="h-2 w-2 rounded-full bg-teal-700" /> Optimal LQR
              </span>
            )}
          </div>
        </div>

        <svg
          viewBox={`0 0 ${width} ${height}`}
          className="h-40 w-full rounded-lg border border-[#EFECE6] bg-[#FAF9F6]"
          role="img"
          aria-label="Robot tilt angle chart"
        >
          <line x1={padL} x2={width - padR} y1={zeroY} y2={zeroY} stroke="#CBD5E1" strokeDasharray="4 3" />
          <text x={padL - 5} y={padT + 9} textAnchor="end" className="fill-stone-400 font-mono text-[9px]">
            +{degBound}°
          </text>
          <text x={padL - 5} y={zeroY + 3} textAnchor="end" className="fill-stone-400 font-mono text-[9px]">
            0°
          </text>
          <text
            x={padL - 5}
            y={padT + plotH}
            textAnchor="end"
            className="fill-stone-400 font-mono text-[9px]"
          >
            -{degBound}°
          </text>

          {showPid && samples.length > 1 && (
            <polyline
              fill="none"
              stroke="#4F46E5"
              strokeWidth="2"
              strokeOpacity="0.85"
              points={buildPolyline(pidThetaPts, -degBound, degBound, padL, padT, plotW, plotH, minT, spanT)}
            />
          )}
          {showLqr && samples.length > 1 && (
            <polyline
              fill="none"
              stroke="#0F766E"
              strokeWidth="2.2"
              points={buildPolyline(lqrThetaPts, -degBound, degBound, padL, padT, plotW, plotH, minT, spanT)}
            />
          )}
        </svg>
      </div>

      {/* Effort Chart */}
      <div className="rounded-xl border border-[#E5E2D9] bg-white p-4 shadow-xs">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <h4 className="text-xs font-bold uppercase tracking-wider text-stone-700">
            Motor Effort (Newtons){titleSuffix}
          </h4>
          <span className="font-mono text-[11px] text-stone-500">Lower = smoother battery draw</span>
        </div>

        <svg
          viewBox={`0 0 ${width} ${height}`}
          className="h-40 w-full rounded-lg border border-[#EFECE6] bg-[#FAF9F6]"
          role="img"
          aria-label="Motor control effort chart"
        >
          <line x1={padL} x2={width - padR} y1={zeroY} y2={zeroY} stroke="#CBD5E1" strokeDasharray="4 3" />
          <text x={padL - 5} y={padT + 9} textAnchor="end" className="fill-stone-400 font-mono text-[9px]">
            +{uBound}
          </text>
          <text x={padL - 5} y={zeroY + 3} textAnchor="end" className="fill-stone-400 font-mono text-[9px]">
            0
          </text>
          <text
            x={padL - 5}
            y={padT + plotH}
            textAnchor="end"
            className="fill-stone-400 font-mono text-[9px]"
          >
            -{uBound}
          </text>

          {showPid && samples.length > 1 && (
            <polyline
              fill="none"
              stroke="#4F46E5"
              strokeWidth="2"
              strokeOpacity="0.85"
              points={buildPolyline(pidUPts, -uBound, uBound, padL, padT, plotW, plotH, minT, spanT)}
            />
          )}
          {showLqr && samples.length > 1 && (
            <polyline
              fill="none"
              stroke="#0F766E"
              strokeWidth="2.2"
              points={buildPolyline(lqrUPts, -uBound, uBound, padL, padT, plotW, plotH, minT, spanT)}
            />
          )}
        </svg>
      </div>
    </div>
  );
}
