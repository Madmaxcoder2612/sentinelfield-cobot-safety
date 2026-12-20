import type { TelemetryPoint } from '../sim/types';

interface Props {
  data: TelemetryPoint[];
}

function buildPolyline(
  data: TelemetryPoint[],
  accessor: (d: TelemetryPoint) => number,
  maxVal: number,
  w: number,
  h: number
): string {
  if (data.length < 2) return '';
  return data
    .map((d, i) => {
      const x = (i / (data.length - 1)) * w;
      const y = h - Math.min(1, Math.max(0, accessor(d) / maxVal)) * (h - 6) - 3;
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
}

export function TelemetryCharts({ data }: Props) {
  const w = 236;
  const h = 56;

  const sepLine = buildPolyline(data, (d) => d.minSep, 1.8, w, h);
  const reqAiLine = buildPolyline(data, (d) => d.reqAi, 1.8, w, h);
  const reqLegacyLine = buildPolyline(data, (d) => d.reqLegacy, 1.8, w, h);

  const aiSpdLine = buildPolyline(data, (d) => d.aiSpeed, 1.6, w, h);
  const legacySpdLine = buildPolyline(data, (d) => d.legacySpeed, 1.6, w, h);

  return (
    <div className="space-y-3">
      <div>
        <div className="flex items-center justify-between text-[11px] text-slate-600 mb-1">
          <span>Separation (m)</span>
          <div className="flex items-center gap-2 font-mono text-[10px]">
            <span className="text-emerald-700">● S</span>
            <span className="text-sky-700">● Dyn</span>
            <span className="text-amber-600">● Stat</span>
          </div>
        </div>
        <div className="rounded-lg bg-slate-50 border border-slate-200/90 p-1.5">
          <svg viewBox={`0 0 ${w} ${h}`} className="w-full h-[54px] overflow-visible">
            <line x1="0" y1={h * 0.5} x2={w} y2={h * 0.5} stroke="#e2e8f0" />
            <polyline fill="none" stroke="#d97706" strokeWidth="1.2" strokeDasharray="3 3" points={reqLegacyLine} />
            <polyline fill="none" stroke="#0284c7" strokeWidth="1.4" points={reqAiLine} />
            <polyline fill="none" stroke="#059669" strokeWidth="1.8" points={sepLine} />
          </svg>
        </div>
      </div>

      <div>
        <div className="flex items-center justify-between text-[11px] text-slate-600 mb-1">
          <span>TCP Speed (m/s)</span>
          <div className="flex items-center gap-2 font-mono text-[10px]">
            <span className="text-sky-700">● Adaptive</span>
            <span className="text-amber-600">● Static</span>
          </div>
        </div>
        <div className="rounded-lg bg-slate-50 border border-slate-200/90 p-1.5">
          <svg viewBox={`0 0 ${w} ${h}`} className="w-full h-[54px] overflow-visible">
            <line x1="0" y1={h * 0.5} x2={w} y2={h * 0.5} stroke="#e2e8f0" />
            <polyline fill="none" stroke="#d97706" strokeWidth="1.3" strokeDasharray="3 2" points={legacySpdLine} />
            <polyline fill="none" stroke="#0284c7" strokeWidth="1.8" points={aiSpdLine} />
          </svg>
        </div>
      </div>
    </div>
  );
}
