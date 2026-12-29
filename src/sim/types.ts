export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export type SafetyMode = 'ai_cbf' | 'legacy_ssm' | 'compare';

export type ScenarioId =
  | 'passing_by'
  | 'shared_reach'
  | 'sudden_intrusion'
  | 'handover'
  | 'occlusion_blindspot'
  | 'cyber_anomaly';

export type BodyRegion = 'hand' | 'chest' | 'head';

export type SafetyState =
  | 'NORMAL'
  | 'PREDICTIVE_SLOW'
  | 'CBF_DEFLECT'
  | 'SAFE_STOP'
  | 'CYBER_FALLBACK';

export interface BodyRegionSpec {
  id: BodyRegion;
  label: string;
  springConstantNPerM: number; // effective tissue stiffness k (N/m)
  transientForceLimitN: number; // ISO/TS 15066 / ISO 10218:2025 transient peak (N)
  quasiStaticLimitN: number; // quasi-static limit (N)
}

export const BODY_REGIONS: Record<BodyRegion, BodyRegionSpec> = {
  hand: {
    id: 'hand',
    label: 'Hand / Finger',
    springConstantNPerM: 75000,
    transientForceLimitN: 280,
    quasiStaticLimitN: 140,
  },
  chest: {
    id: 'chest',
    label: 'Chest / Torso',
    springConstantNPerM: 25000,
    transientForceLimitN: 280,
    quasiStaticLimitN: 140,
  },
  head: {
    id: 'head',
    label: 'Skull / Forehead',
    springConstantNPerM: 150000,
    transientForceLimitN: 130,
    quasiStaticLimitN: 130,
  },
};

export interface ScenarioMeta {
  id: ScenarioId;
  label: string;
  shortDesc: string;
  aiAdvantage: string;
}

export const SCENARIOS: ScenarioMeta[] = [
  {
    id: 'passing_by',
    label: 'Corridor Pass-By',
    shortDesc: 'Operator walks tangentially past the cell.',
    aiAdvantage: 'AI recognizes non-collision intent; Legacy SSM freezes unnecessarily.',
  },
  {
    id: 'shared_reach',
    label: 'Shared Reach Zone',
    shortDesc: 'Operator periodically reaches into the shared workbench.',
    aiAdvantage: 'CBF smoothly deflects TCP path around the predicted reach cone.',
  },
  {
    id: 'sudden_intrusion',
    label: 'Sudden Intrusion',
    shortDesc: 'Operator rapidly lunges toward the moving tool.',
    aiAdvantage: 'Conformal cone expands instantaneously; CBF brakes before contact.',
  },
  {
    id: 'handover',
    label: 'Collaborative Handover',
    shortDesc: 'Precision workpiece transfer to operator hand.',
    aiAdvantage: 'Scales speed precisely to biomechanical force limit.',
  },
  {
    id: 'occlusion_blindspot',
    label: 'Sensor Occlusion',
    shortDesc: 'Operator passes behind pillar (LiDAR blind spot).',
    aiAdvantage: 'Uncertainty envelope inflates automatically to stay provably safe.',
  },
  {
    id: 'cyber_anomaly',
    label: 'Cyber / Spoof Fault',
    shortDesc: 'Injects spoofed position jumps into perception stream.',
    aiAdvantage: 'ISO 10218:2025 monitor detects anomaly & triggers deterministic fallback.',
  },
];

export interface JointAngles {
  q0: number; // Base yaw
  q1: number; // Shoulder pitch
  q2: number; // Elbow pitch
  q3: number; // Wrist pitch
  q4: number; // Wrist roll
  q5: number; // Tool flange roll
}

export interface RobotPose {
  joints: JointAngles;
  positions: Vec3[]; // [base, shoulder, elbow, wrist1, wrist2, tcp]
  tcpVelocity: Vec3;
  tcpSpeed: number;
  linkRadii: number[];
  linkMasses: number[];
  kineticEnergyJ: number;
  carryingPayload: boolean;
}

export interface ConformalPoint {
  timeHorizon: number; // seconds ahead (0.15 .. 0.9)
  center: Vec3;
  radius: number;
  confidence: number;
}

export interface HumanState {
  torsoPos: Vec3;
  torsoFacing: number;
  headPos: Vec3;
  leftShoulder: Vec3;
  rightShoulder: Vec3;
  leftElbow: Vec3;
  rightElbow: Vec3;
  leftHand: Vec3;
  rightHand: Vec3;
  leftFoot: Vec3;
  rightFoot: Vec3;
  activeHandVel: Vec3;
  activeHandSpeed: number;
  isReaching: boolean;
  isOccluded: boolean;
  spoofActive: boolean;
  spoofedHandPos: Vec3; // Observed (potentially spoofed) position
  intentLabel: string;
  intentConfidence: number; // 0..1
  conformalCone: ConformalPoint[];
  bodyPoints: Vec3[]; // Key collision skeleton points
}

export interface SafetyMetrics {
  safetyState: SafetyState;
  minSeparationM: number;
  requiredAiDistM: number;
  requiredLegacyDistM: number;
  aiSpeedScale: number; // 0..1
  legacySpeedScale: number; // 0..1
  proposedSpeedMps: number;
  actualTcpSpeedMps: number;
  legacyTcpSpeedMps: number;
  predictedForceN: number;
  forceLimitN: number;
  cbfBarrierValue: number; // h(x) >= 0 means provably safe
  cyberTrustScore: number; // 0..100%
  occlusionRatio: number; // 0..1
  deflectionMagnitudeM: number;
  closestRobotPt: Vec3;
  closestHumanPt: Vec3;
  // Cumulative KPIs
  aiCyclesCompleted: number;
  legacyCyclesCompleted: number;
  aiStopsCount: number;
  legacyStopsCount: number;
  safetyViolations: number;
  throughputGainPct: number;
  elapsedTimeS: number;
  riskFieldIntensity: number; // 0..1 normalized biomechanical energy field
}

export interface TelemetryPoint {
  t: number;
  minSep: number;
  reqAi: number;
  reqLegacy: number;
  aiSpeed: number;
  legacySpeed: number;
  forceN: number;
  forceLimitN: number;
}

export interface SimConfig {
  mode: SafetyMode;
  scenario: ScenarioId;
  bodyRegion: BodyRegion;
  payloadKg: number;
  maxSpeedMps: number;
  paused: boolean;
  timeScale: number;
  injectOcclusion: boolean;
  injectCyberFault: boolean;
  showRiskField: boolean;
  showConformalCone: boolean;
  showGhostLegacy: boolean;
  showLidarBeams: boolean;
  showStaticZones: boolean;
}

export interface SimSnapshot {
  time: number;
  robot: RobotPose;
  commandedJoints: JointAngles;
  ghostRobot: RobotPose;
  human: HumanState;
  metrics: SafetyMetrics;
  telemetry: TelemetryPoint[];
  aiDeflectionVec: Vec3;
  aiTargetTcp: Vec3;
  payloadWorldPos: Vec3;
  activeWaypointLabel: string;
}
