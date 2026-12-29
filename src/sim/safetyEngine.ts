import {
  BODY_REGIONS,
  type HumanState,
  type JointAngles,
  type RobotPose,
  type SafetyMetrics,
  type SafetyState,
  type SimConfig,
  type SimSnapshot,
  type TelemetryPoint,
  type Vec3,
} from './types';
import {
  buildRobotPose,
  closestPointOnSegment,
  forwardKinematics,
  lerpAngles,
  solveIK,
  vAdd,
  vClampLen,
  vDist,
  vLen,
  vNorm,
  vSub,
} from './kinematics';
import { HumanSimulator } from './humanModel';
import type { MujocoState } from './mujocoClient';

interface Waypoint {
  label: string;
  pos: Vec3;
  pitch: number;
  carryAfter: boolean;
}

const PICK_PLACE_WAYPOINTS: Waypoint[] = [
  { label: 'Approach Station A', pos: { x: -0.46, y: 1.08, z: 0.14 }, pitch: -1.42, carryAfter: false },
  { label: 'Pick Workpiece A', pos: { x: -0.46, y: 0.87, z: 0.14 }, pitch: -1.48, carryAfter: true },
  { label: 'Lift & Transit', pos: { x: -0.18, y: 1.24, z: 0.24 }, pitch: -1.25, carryAfter: true },
  { label: 'Shared Corridor Pass', pos: { x: 0.26, y: 1.18, z: 0.34 }, pitch: -1.28, carryAfter: true },
  { label: 'Approach Station B', pos: { x: 0.48, y: 1.08, z: 0.08 }, pitch: -1.42, carryAfter: true },
  { label: 'Place Workpiece B', pos: { x: 0.48, y: 0.87, z: 0.08 }, pitch: -1.48, carryAfter: false },
  { label: 'Return Clearance', pos: { x: 0.04, y: 1.22, z: -0.1 }, pitch: -1.32, carryAfter: false },
];

const HANDOVER_WAYPOINTS: Waypoint[] = [
  { label: 'Pick Component', pos: { x: -0.46, y: 0.88, z: 0.14 }, pitch: -1.46, carryAfter: true },
  { label: 'Transit to Handover', pos: { x: -0.05, y: 1.24, z: 0.24 }, pitch: -1.12, carryAfter: true },
  { label: 'Handover Zone', pos: { x: 0.12, y: 1.14, z: 0.34 }, pitch: -0.35, carryAfter: false },
  { label: 'Safe Retract', pos: { x: -0.18, y: 1.24, z: 0.02 }, pitch: -1.25, carryAfter: false },
];

interface MinDistResult {
  dist: number;
  robotPt: Vec3;
  humanPt: Vec3;
}

function computeMinRobotHumanDist(robotPts: Vec3[], human: HumanState): MinDistResult {
  let minDist = Infinity;
  let bestR = robotPts[robotPts.length - 1];
  let bestH = human.rightHand;

  for (let i = 1; i < robotPts.length; i++) {
    const a = robotPts[i - 1];
    const b = robotPts[i];
    for (const hPt of human.bodyPoints) {
      const c = closestPointOnSegment(hPt, a, b);
      const d = vDist(c, hPt);
      if (d < minDist) {
        minDist = d;
        bestR = c;
        bestH = hPt;
      }
    }
  }
  return { dist: minDist, robotPt: bestR, humanPt: bestH };
}

export class SafetySimEngine {
  private time = 0;
  private humanSim = new HumanSimulator();

  // AI-CBF controlled robot state
  private aiWpIndex = 0;
  private aiWpProgress = 0;
  private aiCurrentJoints: JointAngles;
  private aiPrevPositions: Vec3[] | null = null;
  private aiCarrying = false;
  private aiCycles = 0;
  private aiStops = 0;
  private aiWasStopped = false;
  private aiDeflectionVec: Vec3 = { x: 0, y: 0, z: 0 };

  // Parallel Legacy Static SSM ghost robot state (for live apples-to-apples comparison)
  private ghostWpIndex = 0;
  private ghostWpProgress = 0;
  private ghostCurrentJoints: JointAngles;
  private ghostPrevPositions: Vec3[] | null = null;
  private ghostCarrying = false;
  private legacyCycles = 0;
  private legacyStops = 0;
  private legacyWasStopped = false;

  // Safety & integrity counters
  private safetyViolations = 0;
  private cyberTrustScore = 100;
  private smoothedOcclusion = 0;

  private telemetry: TelemetryPoint[] = [];
  private lastTelemetryTime = -1;

  constructor() {
    const startWp = PICK_PLACE_WAYPOINTS[0];
    this.aiCurrentJoints = solveIK(startWp.pos, startWp.pitch);
    this.ghostCurrentJoints = { ...this.aiCurrentJoints };
  }

  public reset() {
    this.time = 0;
    this.humanSim.reset();
    const startWp = PICK_PLACE_WAYPOINTS[0];
    this.aiWpIndex = 0;
    this.aiWpProgress = 0;
    this.aiCurrentJoints = solveIK(startWp.pos, startWp.pitch);
    this.aiPrevPositions = null;
    this.aiCarrying = false;
    this.aiCycles = 0;
    this.aiStops = 0;
    this.aiWasStopped = false;
    this.aiDeflectionVec = { x: 0, y: 0, z: 0 };

    this.ghostWpIndex = 0;
    this.ghostWpProgress = 0;
    this.ghostCurrentJoints = { ...this.aiCurrentJoints };
    this.ghostPrevPositions = null;
    this.ghostCarrying = false;
    this.legacyCycles = 0;
    this.legacyStops = 0;
    this.legacyWasStopped = false;

    this.safetyViolations = 0;
    this.cyberTrustScore = 100;
    this.smoothedOcclusion = 0;
    this.telemetry = [];
    this.lastTelemetryTime = -1;
  }

  public step(rawDt: number, config: SimConfig, mujocoState?: MujocoState | null): SimSnapshot {
    const dt = config.paused ? 0 : Math.min(0.05, rawDt) * config.timeScale;
    this.time += dt;

    const waypoints = config.scenario === 'handover' ? HANDOVER_WAYPOINTS : PICK_PLACE_WAYPOINTS;
    if (this.aiWpIndex >= waypoints.length) this.aiWpIndex = 0;
    if (this.ghostWpIndex >= waypoints.length) this.ghostWpIndex = 0;

    // 1. Update articulated human operator + conformal uncertainty prediction
    const human = this.humanSim.update(
      this.time,
      dt > 0 ? dt : 0.016,
      config.scenario,
      config.injectOcclusion,
      config.injectCyberFault
    );

    // 2. Dual-channel integrity monitor (ISO 10218:2025 cyber + occlusion safety)
    this.smoothedOcclusion = this.smoothedOcclusion * 0.92 + (human.isOccluded ? 1 : 0) * 0.08;
    const spoofResidual = vDist(human.rightHand, human.spoofedHandPos);
    const trustTarget = spoofResidual > 0.12 ? 18 : human.isOccluded ? 62 : 100;
    this.cyberTrustScore = this.cyberTrustScore * 0.9 + trustTarget * 0.1;

    // 3. Measure minimum separation for current AI robot pose
    const aiPoseRawPts = forwardKinematics(this.aiCurrentJoints);
    const minDistInfo = computeMinRobotHumanDist(aiPoseRawPts, human);
    const minSep = minDistInfo.dist;

    // 4. Compute ISO 10218:2025 SSM Separation Distances
    // Legacy Static SSM: worst-case constant v_h = 1.6 m/s + conservative margins
    const tReaction = 0.25; // s (perception + controller latency)
    const aBrake = 3.2; // m/s^2
    const stopDistRobot = config.maxSpeedMps * tReaction + (config.maxSpeedMps * config.maxSpeedMps) / (2 * aBrake);
    const requiredLegacyDistM = 1.6 * tReaction + stopDistRobot + 0.42; // static ~1.18m-1.35m zone

    // AI Predictive SSM: uses predicted closing velocity + conformal uncertainty radius
    const toRobot = vNorm(vSub(minDistInfo.robotPt, minDistInfo.humanPt));
    const humanClosingSpeed = Math.max(
      0,
      human.activeHandVel.x * toRobot.x +
        human.activeHandVel.y * toRobot.y +
        human.activeHandVel.z * toRobot.z
    );
    const confTerm = human.conformalCone[1]?.radius ?? 0.12;
    const requiredAiDistM = Math.max(
      0.24,
      humanClosingSpeed * (tReaction + 0.18) + stopDistRobot * 0.55 + confTerm * 0.85
    );

    // 5. Evaluate Control Barrier Function h(x) = dist - S_req_ai
    const cbfBarrierValue = minSep - requiredAiDistM;
    const cyberFallbackActive = this.cyberTrustScore < 42;

    // Compute smart AI speed scaling + tangential deflection vector
    let aiSpeedScale = 1.0;
    let safetyState: SafetyState = 'NORMAL';
    let targetDeflect: Vec3 = { x: 0, y: 0, z: 0 };

    if (cyberFallbackActive) {
      // ISO 10218:2025 deterministic cyber-safety fallback (safe stop Cat 2)
      aiSpeedScale = 0.0;
      safetyState = 'CYBER_FALLBACK';
    } else if (config.mode === 'legacy_ssm') {
      // User switched main robot into Legacy Static SSM mode
      if (minSep < requiredLegacyDistM * 0.72) {
        aiSpeedScale = 0.0;
        safetyState = 'SAFE_STOP';
      } else if (minSep < requiredLegacyDistM) {
        aiSpeedScale = 0.25;
        safetyState = 'PREDICTIVE_SLOW';
      }
    } else {
      // AI + CBF Smart Functional Safety Mode
      if (minSep < 0.19) {
        aiSpeedScale = 0.0;
        safetyState = 'SAFE_STOP';
      } else if (cbfBarrierValue < 0.22) {
        const proximityRatio = Math.max(0, Math.min(1, (minSep - 0.2) / Math.max(0.15, requiredAiDistM)));
        aiSpeedScale = config.scenario === 'handover'
          ? Math.max(0.28, Math.min(0.65, proximityRatio))
          : Math.max(0.22, proximityRatio * 0.95);

        // Compute smooth repulsive CBF deflection away from closest human point (biasing slightly upward + back)
        const away = vNorm(vSub(minDistInfo.robotPt, minDistInfo.humanPt));
        const repelStrength = Math.max(0, (requiredAiDistM + 0.18 - minSep)) * 0.55;
        targetDeflect = vClampLen(
          {
            x: away.x * repelStrength * 0.85,
            y: Math.max(0.05, Math.abs(away.y) * 0.65 + repelStrength * 0.5),
            z: away.z * repelStrength * 0.95 - 0.06,
          },
          0.24
        );
        safetyState = vLen(targetDeflect) > 0.05 ? 'CBF_DEFLECT' : 'PREDICTIVE_SLOW';
      } else if (minSep < requiredAiDistM + 0.18) {
        aiSpeedScale = 0.72 + 0.28 * ((minSep - requiredAiDistM) / 0.18);
        safetyState = 'PREDICTIVE_SLOW';
      }
    }

    // Smooth deflection vector to prevent jerky joint motions
    this.aiDeflectionVec = {
      x: this.aiDeflectionVec.x * 0.86 + targetDeflect.x * 0.14,
      y: this.aiDeflectionVec.y * 0.86 + targetDeflect.y * 0.14,
      z: this.aiDeflectionVec.z * 0.86 + targetDeflect.z * 0.14,
    };

    // Track AI stop events
    const aiIsStoppedNow = aiSpeedScale < 0.05;
    if (aiIsStoppedNow && !this.aiWasStopped) {
      this.aiStops += 1;
    }
    this.aiWasStopped = aiIsStoppedNow;

    // 6. Parallel Legacy Static SSM calculation for ghost comparison
    const ghostPts = forwardKinematics(this.ghostCurrentJoints);
    const ghostDist = computeMinRobotHumanDist(ghostPts, human).dist;
    let legacySpeedScale = 1.0;
    if (ghostDist < requiredLegacyDistM * 0.78) {
      legacySpeedScale = 0.0;
    } else if (ghostDist < requiredLegacyDistM) {
      legacySpeedScale = 0.22;
    }
    if (config.injectCyberFault) {
      legacySpeedScale = 0.0;
    }
    const legacyStoppedNow = legacySpeedScale < 0.05;
    if (legacyStoppedNow && !this.legacyWasStopped) {
      this.legacyStops += 1;
    }
    this.legacyWasStopped = legacyStoppedNow;

    // 7. Advance AI robot along waypoints (with CBF deflection applied!)
    const aiWp = waypoints[this.aiWpIndex];
    const aiNextWp = waypoints[(this.aiWpIndex + 1) % waypoints.length];
    const aiSegLen = Math.max(0.15, vDist(aiWp.pos, aiNextWp.pos));
    const aiTravelSpeed = config.maxSpeedMps * aiSpeedScale;
    if (dt > 0) {
      this.aiWpProgress += (aiTravelSpeed * dt) / aiSegLen;
      if (this.aiWpProgress >= 1.0) {
        this.aiWpProgress = 0;
        this.aiCarrying = aiNextWp.carryAfter;
        this.aiWpIndex = (this.aiWpIndex + 1) % waypoints.length;
        if (this.aiWpIndex === 0) this.aiCycles += 1;
      }
    }
    const baseTargetTcp: Vec3 = {
      x: aiWp.pos.x + (aiNextWp.pos.x - aiWp.pos.x) * this.aiWpProgress,
      y: aiWp.pos.y + (aiNextWp.pos.y - aiWp.pos.y) * this.aiWpProgress,
      z: aiWp.pos.z + (aiNextWp.pos.z - aiWp.pos.z) * this.aiWpProgress,
    };
    const aiTargetTcp = vAdd(baseTargetTcp, this.aiDeflectionVec);
    const aiPitch = aiWp.pitch + (aiNextWp.pitch - aiWp.pitch) * this.aiWpProgress;
    const aiGoalJoints = solveIK(aiTargetTcp, aiPitch);
    const aiFollowRate = dt > 0 ? Math.min(1, dt * (cyberFallbackActive ? 0 : 9.5)) : 0;
    this.aiCurrentJoints = lerpAngles(this.aiCurrentJoints, aiGoalJoints, aiFollowRate);

    // When live MuJoCo physics is connected, render the 3D arm from real MuJoCo qpos
    const activeJoints = mujocoState ? mujocoState.joints : this.aiCurrentJoints;
    const robotBasePose: RobotPose = buildRobotPose(
      activeJoints,
      this.aiPrevPositions,
      dt > 0 ? dt : 0.016,
      config.payloadKg,
      this.aiCarrying
    );
    const robot: RobotPose = mujocoState
      ? {
          ...robotBasePose,
          tcpSpeed: mujocoState.tcpSpeedMps,
          kineticEnergyJ: mujocoState.kineticEnergyJ,
        }
      : robotBasePose;
    this.aiPrevPositions = robot.positions;

    // 8. Advance Legacy Ghost Robot along same waypoints (no deflection, rigid SSM)
    const gWp = waypoints[this.ghostWpIndex];
    const gNextWp = waypoints[(this.ghostWpIndex + 1) % waypoints.length];
    const gSegLen = Math.max(0.15, vDist(gWp.pos, gNextWp.pos));
    const gTravelSpeed = config.maxSpeedMps * legacySpeedScale;
    if (dt > 0) {
      this.ghostWpProgress += (gTravelSpeed * dt) / gSegLen;
      if (this.ghostWpProgress >= 1.0) {
        this.ghostWpProgress = 0;
        this.ghostCarrying = gNextWp.carryAfter;
        this.ghostWpIndex = (this.ghostWpIndex + 1) % waypoints.length;
        if (this.ghostWpIndex === 0) this.legacyCycles += 1;
      }
    }
    const gTargetTcp: Vec3 = {
      x: gWp.pos.x + (gNextWp.pos.x - gWp.pos.x) * this.ghostWpProgress,
      y: gWp.pos.y + (gNextWp.pos.y - gWp.pos.y) * this.ghostWpProgress,
      z: gWp.pos.z + (gNextWp.pos.z - gWp.pos.z) * this.ghostWpProgress,
    };
    const gPitch = gWp.pitch + (gNextWp.pitch - gWp.pitch) * this.ghostWpProgress;
    const gGoalJoints = solveIK(gTargetTcp, gPitch);
    const gFollowRate = dt > 0 ? Math.min(1, dt * (legacyStoppedNow ? 0 : 9.0)) : 0;
    this.ghostCurrentJoints = lerpAngles(this.ghostCurrentJoints, gGoalJoints, gFollowRate);

    const ghostRobot: RobotPose = buildRobotPose(
      this.ghostCurrentJoints,
      this.ghostPrevPositions,
      dt > 0 ? dt : 0.016,
      config.payloadKg,
      this.ghostCarrying
    );
    this.ghostPrevPositions = ghostRobot.positions;

    // 9. Biomechanical Transient Impact Force Proxy (ISO/TS 15066 / ISO 10218-2:2025)
    // F_max = v_rel * sqrt(mu * k_body)
    const region = BODY_REGIONS[config.bodyRegion];
    const effectiveMassRobot = 5.4 + (robot.carryingPayload ? config.payloadKg : 0);
    const effectiveMassHuman = config.bodyRegion === 'head' ? 4.4 : config.bodyRegion === 'chest' ? 40.0 : 0.6;
    const reducedMass = 1 / (1 / effectiveMassRobot + 1 / effectiveMassHuman);
    const vRel = robot.tcpSpeed + humanClosingSpeed * 0.45;
    const predictedForceN = vRel * Math.sqrt(reducedMass * region.springConstantNPerM) * 0.14;
    const forceLimitN = region.transientForceLimitN;

    if (minSep < 0.08 && !config.paused) {
      this.safetyViolations += 1;
    }

    const aiProgressScore = this.aiCycles + this.aiWpIndex / waypoints.length + this.aiWpProgress / waypoints.length;
    const legacyProgressScore = Math.max(
      0.01,
      this.legacyCycles + this.ghostWpIndex / waypoints.length + this.ghostWpProgress / waypoints.length
    );
    const throughputGainPct =
      this.time > 2.5 ? ((aiProgressScore - legacyProgressScore) / legacyProgressScore) * 100 : 0;

    // Normalize 4D risk field intensity for shader/visual pulsation
    const riskFieldIntensity = Math.min(
      1,
      Math.max(0.08, (robot.kineticEnergyJ / 18) * 0.55 + (1 - Math.min(1, minSep / 1.1)) * 0.65)
    );

    const metrics: SafetyMetrics = {
      safetyState,
      minSeparationM: minSep,
      requiredAiDistM,
      requiredLegacyDistM,
      aiSpeedScale,
      legacySpeedScale,
      proposedSpeedMps: config.maxSpeedMps,
      actualTcpSpeedMps: robot.tcpSpeed,
      legacyTcpSpeedMps: ghostRobot.tcpSpeed,
      predictedForceN,
      forceLimitN,
      cbfBarrierValue,
      cyberTrustScore: this.cyberTrustScore,
      occlusionRatio: this.smoothedOcclusion,
      deflectionMagnitudeM: vLen(this.aiDeflectionVec),
      closestRobotPt: minDistInfo.robotPt,
      closestHumanPt: minDistInfo.humanPt,
      aiCyclesCompleted: this.aiCycles,
      legacyCyclesCompleted: this.legacyCycles,
      aiStopsCount: this.aiStops,
      legacyStopsCount: this.legacyStops,
      safetyViolations: this.safetyViolations,
      throughputGainPct,
      elapsedTimeS: this.time,
      riskFieldIntensity,
    };

    // Record telemetry at ~10 Hz (keep last 80 points = ~8s rolling window)
    if (this.time - this.lastTelemetryTime >= 0.1 || this.telemetry.length === 0) {
      this.lastTelemetryTime = this.time;
      this.telemetry.push({
        t: this.time,
        minSep,
        reqAi: requiredAiDistM,
        reqLegacy: requiredLegacyDistM,
        aiSpeed: robot.tcpSpeed,
        legacySpeed: ghostRobot.tcpSpeed,
        forceN: predictedForceN,
        forceLimitN,
      });
      if (this.telemetry.length > 80) {
        this.telemetry.shift();
      }
    }

    const payloadWorldPos: Vec3 = robot.carryingPayload
      ? { x: robot.positions[5].x, y: robot.positions[5].y - 0.04, z: robot.positions[5].z }
      : this.aiWpIndex < 2
        ? { x: -0.46, y: 0.815, z: 0.14 }
        : { x: 0.48, y: 0.815, z: 0.08 };

    return {
      time: this.time,
      robot,
      commandedJoints: this.aiCurrentJoints,
      ghostRobot,
      human,
      metrics,
      telemetry: this.telemetry,
      aiDeflectionVec: this.aiDeflectionVec,
      aiTargetTcp,
      payloadWorldPos,
      activeWaypointLabel: aiWp.label,
    };
  }
}
