import { useEffect, useRef, useState } from 'react';
import {
  Camera,
  ChevronLeft,
  ChevronRight,
  Pause,
  Play,
  RotateCcw,
} from 'lucide-react';
import { SafetySimEngine } from './sim/safetyEngine';
import { MujocoBridgeClient, type MujocoState } from './sim/mujocoClient';
import { SentinelSceneController } from './scene/SentinelScene';
import {
  BODY_REGIONS,
  SCENARIOS,
  type BodyRegion,
  type SafetyMode,
  type SafetyState,
  type ScenarioId,
  type SimConfig,
  type SimSnapshot,
} from './sim/types';
import { TelemetryCharts } from './components/TelemetryCharts';

const INITIAL_CONFIG: SimConfig = {
  mode: 'compare',
  scenario: 'passing_by',
  bodyRegion: 'hand',
  payloadKg: 1.8,
  maxSpeedMps: 1.15,
  paused: false,
  timeScale: 1.0,
  injectOcclusion: false,
  injectCyberFault: false,
  showRiskField: true,
  showConformalCone: true,
  showGhostLegacy: true,
  showLidarBeams: false,
  showStaticZones: true,
};

const STATE_LABEL: Record<SafetyState, { text: string; dot: string }> = {
  NORMAL: { text: 'Normal', dot: 'bg-emerald-600' },
  PREDICTIVE_SLOW: { text: 'Speed Reduced', dot: 'bg-sky-600' },
  CBF_DEFLECT: { text: 'Path Deflecting', dot: 'bg-violet-600' },
  SAFE_STOP: { text: 'Safe Stop', dot: 'bg-amber-600' },
  CYBER_FALLBACK: { text: 'Sensor Fallback', dot: 'bg-red-600' },
};

const VALID_SCENARIOS = new Set<ScenarioId>(SCENARIOS.map((s) => s.id));

function getInitialConfig(): SimConfig {
  const params = new URLSearchParams(window.location.search);
  const rawScenario = params.get('scenario') as ScenarioId | null;
  const scenario = rawScenario && VALID_SCENARIOS.has(rawScenario) ? rawScenario : 'passing_by';
  const injectOcclusion = params.get('occlusion') === '1';
  const injectCyberFault = params.get('spoof') === '1' || scenario === 'cyber_anomaly';
  return {
    ...INITIAL_CONFIG,
    scenario,
    injectOcclusion,
    injectCyberFault,
  };
}

export function App() {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const engineRef = useRef<SafetySimEngine | null>(null);
  const sceneRef = useRef<SentinelSceneController | null>(null);
  const mujocoRef = useRef<MujocoBridgeClient | null>(null);
  const initialCfg = useRef<SimConfig>(getInitialConfig()).current;
  const configRef = useRef<SimConfig>(initialCfg);

  const [config, setConfig] = useState<SimConfig>(initialCfg);
  const [snapshot, setSnapshot] = useState<SimSnapshot | null>(null);
  const [mujocoConnected, setMujocoConnected] = useState(false);
  const [mujocoState, setMujocoState] = useState<MujocoState | null>(null);
  const [leftOpen, setLeftOpen] = useState(true);
  const [rightOpen, setRightOpen] = useState(true);

  useEffect(() => {
    configRef.current = config;
  }, [config]);

  useEffect(() => {
    if (!mountRef.current) return;
    const engine = new SafetySimEngine();
    const scene = new SentinelSceneController(mountRef.current);
    const mujoco = new MujocoBridgeClient('ws://127.0.0.1:8765', (ok) => {
      setMujocoConnected(ok);
      if (!ok) setMujocoState(null);
    });
    mujoco.connect();
    engineRef.current = engine;
    sceneRef.current = scene;
    mujocoRef.current = mujoco;

    let rafId = 0;
    let lastTime = performance.now();
    let uiAccum = 0;

    const loop = (now: number) => {
      rafId = requestAnimationFrame(loop);
      const dt = Math.min(0.05, (now - lastTime) / 1000);
      lastTime = now;

      const latestMj = mujoco.isConnected() ? mujoco.getLatestState() : null;
      const snap = engine.step(dt, configRef.current, latestMj);
      if (mujoco.isConnected()) {
        const stopMode =
          configRef.current.paused ||
          snap.metrics.safetyState === 'SAFE_STOP' ||
          snap.metrics.safetyState === 'CYBER_FALLBACK';
        mujoco.sendStep(
          snap.commandedJoints,
          snap.human.rightHand,
          configRef.current.payloadKg,
          snap.robot.carryingPayload,
          stopMode
        );
      }
      scene.update(snap, configRef.current);

      uiAccum += dt;
      if (uiAccum >= 0.08) {
        uiAccum = 0;
        setSnapshot({ ...snap, telemetry: [...snap.telemetry] });
        if (mujoco.isConnected()) {
          setMujocoState(mujoco.getLatestState());
        }
      }
    };

    rafId = requestAnimationFrame(loop);

    return () => {
      cancelAnimationFrame(rafId);
      mujoco.disconnect();
      scene.dispose();
      engineRef.current = null;
      sceneRef.current = null;
      mujocoRef.current = null;
    };
  }, []);

  const handleReset = () => {
    engineRef.current?.reset();
    mujocoRef.current?.requestReset();
    setConfig((c) => ({ ...c, injectOcclusion: false, injectCyberFault: false }));
  };

  const handleScenarioChange = (scenario: ScenarioId) => {
    engineRef.current?.reset();
    mujocoRef.current?.requestReset();
    setConfig((c) => ({
      ...c,
      scenario,
      injectOcclusion: false,
      injectCyberFault: scenario === 'cyber_anomaly',
    }));
  };

  const updateCfg = <K extends keyof SimConfig>(key: K, value: SimConfig[K]) => {
    setConfig((prev) => ({ ...prev, [key]: value }));
  };

  const metrics = snapshot?.metrics;
  const status = metrics ? STATE_LABEL[metrics.safetyState] : STATE_LABEL.NORMAL;
  const forceRatio = metrics ? Math.min(100, (metrics.predictedForceN / metrics.forceLimitN) * 100) : 0;

  return (
    <div className="relative w-screen h-screen overflow-hidden bg-[#e6ebf0] text-slate-900">
      {/* 3D Viewport */}
      <div ref={mountRef} className="absolute inset-0 w-full h-full" />

      {/* Minimal Top Bar */}
      <header className="absolute top-3 left-3 right-3 flex items-center justify-between pointer-events-none z-20">
        <div className="lab-panel rounded-lg px-3 py-1.5 flex items-center gap-2.5 pointer-events-auto">
          <span className="text-[13px] font-semibold tracking-tight text-slate-900">
            SentinelField
          </span>
          <span className="text-[11px] text-slate-400">|</span>
          <span className="text-[11px] text-slate-600 font-mono">ISO 10218:2025</span>
          <span className="text-[11px] text-slate-300">|</span>
          <button
            onClick={() => {
              if (mujocoConnected) {
                mujocoRef.current?.disconnect();
              } else {
                mujocoRef.current?.connect();
              }
            }}
            className={`text-[10px] font-mono px-1.5 py-0.5 rounded border transition ${
              mujocoConnected
                ? 'bg-emerald-50 border-emerald-300 text-emerald-700'
                : 'bg-slate-50 border-slate-200 text-slate-500 hover:text-slate-800'
            }`}
            title="Toggle MuJoCo physics bridge (ws://127.0.0.1:8765)"
          >
            {mujocoConnected ? 'MuJoCo Live' : 'Local Physics'}
          </button>
        </div>

        <div className="hidden sm:flex lab-panel rounded-full px-3 py-1 items-center gap-2 text-[11px] font-medium text-slate-700 pointer-events-auto">
          <span className={`w-2 h-2 rounded-full ${status.dot}`} />
          <span>{status.text}</span>
          {metrics && (
            <span className="text-slate-500 font-mono pl-2 border-l border-slate-200">
              h = {metrics.cbfBarrierValue >= 0 ? '+' : ''}
              {metrics.cbfBarrierValue.toFixed(2)} m
            </span>
          )}
        </div>

        <div className="lab-panel rounded-lg p-1 flex items-center gap-0.5 pointer-events-auto">
          <button
            onClick={() => updateCfg('paused', !config.paused)}
            className="flex items-center gap-1 px-2 py-1 rounded text-[11px] font-medium text-slate-700 hover:bg-slate-100 transition"
            title={config.paused ? 'Resume' : 'Pause'}
          >
            {config.paused ? <Play className="w-3.5 h-3.5" /> : <Pause className="w-3.5 h-3.5" />}
            <span className="hidden sm:inline">{config.paused ? 'Play' : 'Pause'}</span>
          </button>
          <button
            onClick={handleReset}
            className="p-1.5 rounded text-slate-600 hover:bg-slate-100 transition"
            title="Reset Simulation"
          >
            <RotateCcw className="w-3.5 h-3.5" />
          </button>
          <button
            onClick={() => sceneRef.current?.resetCamera()}
            className="p-1.5 rounded text-slate-600 hover:bg-slate-100 transition"
            title="Reset Camera"
          >
            <Camera className="w-3.5 h-3.5" />
          </button>
        </div>
      </header>

      {/* Left Controls Drawer */}
      <aside
        className={`absolute top-14 bottom-10 left-3 z-20 flex items-start transition-transform duration-200 ${
          leftOpen ? 'translate-x-0' : '-translate-x-[244px]'
        }`}
      >
        <div className="lab-panel rounded-xl w-[238px] max-h-full overflow-y-auto thin-scroll p-3 space-y-4">
          {/* Controller Mode */}
          <section>
            <div className="text-[11px] font-medium text-slate-500 mb-1.5">Safety Mode</div>
            <div className="grid grid-cols-3 gap-1 bg-slate-100 p-0.5 rounded-lg">
              {(
                [
                  { id: 'ai_cbf', label: 'Adaptive' },
                  { id: 'compare', label: 'Compare' },
                  { id: 'legacy_ssm', label: 'Static' },
                ] as { id: SafetyMode; label: string }[]
              ).map((m) => (
                <button
                  key={m.id}
                  onClick={() => updateCfg('mode', m.id)}
                  className={`py-1 text-[11px] font-medium rounded-md transition ${
                    config.mode === m.id
                      ? 'bg-white text-slate-900 shadow-sm'
                      : 'text-slate-500 hover:text-slate-800'
                  }`}
                >
                  {m.label}
                </button>
              ))}
            </div>
          </section>

          {/* Scenarios */}
          <section>
            <div className="text-[11px] font-medium text-slate-500 mb-1.5">Scenario</div>
            <div className="space-y-0.5">
              {SCENARIOS.map((sc) => {
                const active = config.scenario === sc.id;
                return (
                  <button
                    key={sc.id}
                    onClick={() => handleScenarioChange(sc.id)}
                    className={`w-full text-left px-2.5 py-1.5 rounded-md text-[12px] transition flex items-center justify-between ${
                      active
                        ? 'bg-slate-900 text-white font-medium'
                        : 'text-slate-700 hover:bg-slate-100'
                    }`}
                  >
                    <span>{sc.label}</span>
                  </button>
                );
              })}
            </div>
          </section>

          {/* Faults */}
          <section>
            <div className="text-[11px] font-medium text-slate-500 mb-1.5">Fault Injection</div>
            <div className="grid grid-cols-2 gap-1.5">
              <button
                onClick={() => updateCfg('injectOcclusion', !config.injectOcclusion)}
                className={`px-2 py-1.5 rounded-md text-[11px] font-medium border transition ${
                  config.injectOcclusion
                    ? 'bg-amber-50 border-amber-400 text-amber-800'
                    : 'bg-white border-slate-200 text-slate-600 hover:bg-slate-50'
                }`}
              >
                Occlusion
              </button>
              <button
                onClick={() => updateCfg('injectCyberFault', !config.injectCyberFault)}
                className={`px-2 py-1.5 rounded-md text-[11px] font-medium border transition ${
                  config.injectCyberFault
                    ? 'bg-red-50 border-red-400 text-red-700'
                    : 'bg-white border-slate-200 text-slate-600 hover:bg-slate-50'
                }`}
              >
                Sensor Spoof
              </button>
            </div>
          </section>

          {/* Parameters */}
          <section className="space-y-2.5">
            <div className="text-[11px] font-medium text-slate-500">Parameters</div>
            <div>
              <div className="flex justify-between text-[11px] text-slate-600 mb-1">
                <span>Body Region</span>
                <span className="font-mono text-slate-800">
                  {BODY_REGIONS[config.bodyRegion].transientForceLimitN} N
                </span>
              </div>
              <div className="grid grid-cols-3 gap-1">
                {(Object.keys(BODY_REGIONS) as BodyRegion[]).map((r) => (
                  <button
                    key={r}
                    onClick={() => updateCfg('bodyRegion', r)}
                    className={`py-1 rounded text-[11px] border transition ${
                      config.bodyRegion === r
                        ? 'bg-slate-900 border-slate-900 text-white font-medium'
                        : 'bg-white border-slate-200 text-slate-600 hover:bg-slate-50'
                    }`}
                  >
                    {r.charAt(0).toUpperCase() + r.slice(1)}
                  </button>
                ))}
              </div>
            </div>
            <div>
              <div className="flex justify-between text-[11px] text-slate-600 mb-1">
                <span>Payload</span>
                <span className="font-mono text-slate-800">{config.payloadKg.toFixed(1)} kg</span>
              </div>
              <input
                type="range"
                min={0.2}
                max={5.0}
                step={0.1}
                value={config.payloadKg}
                onChange={(e) => updateCfg('payloadKg', parseFloat(e.target.value))}
                className="w-full safety-slider"
              />
            </div>
            <div>
              <div className="flex justify-between text-[11px] text-slate-600 mb-1">
                <span>Max Speed</span>
                <span className="font-mono text-slate-800">{config.maxSpeedMps.toFixed(2)} m/s</span>
              </div>
              <input
                type="range"
                min={0.4}
                max={1.6}
                step={0.05}
                value={config.maxSpeedMps}
                onChange={(e) => updateCfg('maxSpeedMps', parseFloat(e.target.value))}
                className="w-full safety-slider"
              />
            </div>
          </section>

          {/* Layers */}
          <section>
            <div className="text-[11px] font-medium text-slate-500 mb-1.5">Display</div>
            <div className="space-y-1 text-[11px]">
              {(
                [
                  { k: 'showRiskField', label: 'Safety Bubble' },
                  { k: 'showConformalCone', label: 'Reach Envelope' },
                  { k: 'showGhostLegacy', label: 'Static Ghost' },
                  { k: 'showStaticZones', label: 'Floor Zones' },
                  { k: 'showLidarBeams', label: 'Sensor Rays' },
                ] as const
              ).map(({ k, label }) => (
                <label key={k} className="flex items-center justify-between text-slate-700 cursor-pointer py-0.5">
                  <span>{label}</span>
                  <input
                    type="checkbox"
                    checked={config[k]}
                    onChange={() => updateCfg(k, !config[k])}
                    className="rounded border-slate-300 text-slate-900 focus:ring-slate-400"
                  />
                </label>
              ))}
            </div>
          </section>
        </div>

        <button
          onClick={() => setLeftOpen((o) => !o)}
          className="ml-1.5 mt-2 lab-panel p-1 rounded-md text-slate-500 hover:text-slate-900 transition"
          title="Toggle Controls"
        >
          {leftOpen ? <ChevronLeft className="w-4 h-4" /> : <ChevronRight className="w-4 h-4" />}
        </button>
      </aside>

      {/* Right Telemetry Drawer */}
      <aside
        className={`absolute top-14 bottom-10 right-3 z-20 flex items-start transition-transform duration-200 ${
          rightOpen ? 'translate-x-0' : 'translate-x-[264px]'
        }`}
      >
        <button
          onClick={() => setRightOpen((o) => !o)}
          className="mr-1.5 mt-2 lab-panel p-1 rounded-md text-slate-500 hover:text-slate-900 transition"
          title="Toggle Metrics"
        >
          {rightOpen ? <ChevronRight className="w-4 h-4" /> : <ChevronLeft className="w-4 h-4" />}
        </button>

        <div className="lab-panel rounded-xl w-[258px] max-h-full overflow-y-auto thin-scroll p-3 space-y-3.5">
          {/* Core Metrics */}
          <div className="grid grid-cols-3 gap-1.5 text-center">
            <div className="rounded-lg bg-slate-50 border border-slate-200/80 py-1.5 px-1">
              <div className="text-[10px] text-slate-500">Output</div>
              <div className="text-[13px] font-mono font-semibold text-emerald-700">
                {metrics
                  ? `${metrics.throughputGainPct >= 0 ? '+' : ''}${metrics.throughputGainPct.toFixed(0)}%`
                  : '+0%'}
              </div>
            </div>
            <div className="rounded-lg bg-slate-50 border border-slate-200/80 py-1.5 px-1">
              <div className="text-[10px] text-slate-500">Stops</div>
              <div className="text-[13px] font-mono font-semibold text-slate-900">
                {metrics ? `${metrics.aiStopsCount}/${metrics.legacyStopsCount}` : '0/0'}
              </div>
            </div>
            <div className="rounded-lg bg-slate-50 border border-slate-200/80 py-1.5 px-1">
              <div className="text-[10px] text-slate-500">Breach</div>
              <div
                className={`text-[13px] font-mono font-semibold ${
                  metrics && metrics.safetyViolations > 0 ? 'text-red-600' : 'text-emerald-700'
                }`}
              >
                {metrics?.safetyViolations ?? 0}
              </div>
            </div>
          </div>

          {/* Force Proxy */}
          <div className="space-y-1">
            <div className="flex justify-between text-[11px]">
              <span className="text-slate-600">Est. Contact Force</span>
              <span className="font-mono text-slate-800">
                {metrics?.predictedForceN.toFixed(0) ?? 0} / {metrics?.forceLimitN ?? 280} N
              </span>
            </div>
            <div className="h-1.5 rounded-full bg-slate-200 overflow-hidden">
              <div
                className={`h-full transition-all duration-150 ${
                  forceRatio > 80 ? 'bg-red-600' : forceRatio > 55 ? 'bg-amber-500' : 'bg-emerald-600'
                }`}
                style={{ width: `${forceRatio}%` }}
              />
            </div>
          </div>

          {/* Sensor Integrity */}
          <div className="space-y-1">
            <div className="flex justify-between text-[11px]">
              <span className="text-slate-600">Sensor Integrity</span>
              <span className="font-mono text-slate-800">
                {metrics ? `${Math.round(metrics.cyberTrustScore)}%` : '100%'}
              </span>
            </div>
            <div className="h-1.5 rounded-full bg-slate-200 overflow-hidden">
              <div
                className={`h-full transition-all duration-150 ${
                  (metrics?.cyberTrustScore ?? 100) < 45
                    ? 'bg-red-600'
                    : (metrics?.cyberTrustScore ?? 100) < 75
                      ? 'bg-amber-500'
                      : 'bg-sky-600'
                }`}
                style={{ width: `${metrics?.cyberTrustScore ?? 100}%` }}
              />
            </div>
          </div>

          {/* Charts */}
          {snapshot && <TelemetryCharts data={snapshot.telemetry} />}

          {/* Compact Readouts */}
          <div className="grid grid-cols-2 gap-x-3 gap-y-1 pt-1 border-t border-slate-200/80 text-[11px] font-mono">
            <div className="flex justify-between">
              <span className="text-slate-500 font-sans">Sep</span>
              <span>{metrics?.minSeparationM.toFixed(2) ?? '0.00'} m</span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-500 font-sans">Req</span>
              <span>{metrics?.requiredAiDistM.toFixed(2) ?? '0.00'} m</span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-500 font-sans">Cycles</span>
              <span>
                {metrics?.aiCyclesCompleted ?? 0} / {metrics?.legacyCyclesCompleted ?? 0}
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-500 font-sans">KE</span>
              <span>{snapshot?.robot.kineticEnergyJ.toFixed(1) ?? '0.0'} J</span>
            </div>
            {mujocoConnected && mujocoState && (
              <>
                <div className="flex justify-between">
                  <span className="text-slate-500 font-sans">Max τ</span>
                  <span>{mujocoState.maxTorqueNm.toFixed(1)} N·m</span>
                </div>
                <div className="flex justify-between">
                  <span className="text-slate-500 font-sans">Contact</span>
                  <span className={mujocoState.contactForceN > 1 ? 'text-red-600 font-semibold' : ''}>
                    {mujocoState.contactForceN.toFixed(1)} N
                  </span>
                </div>
              </>
            )}
          </div>
        </div>
      </aside>

      {/* Subtle Bottom Hint */}
      <footer className="absolute bottom-2.5 left-1/2 -translate-x-1/2 text-[11px] text-slate-500 pointer-events-none z-10">
        Drag to orbit · Scroll to zoom
      </footer>
    </div>
  );
}

export default App;
