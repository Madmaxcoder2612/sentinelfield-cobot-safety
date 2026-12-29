import type { ConformalPoint, HumanState, ScenarioId, Vec3 } from './types';
import { vAdd, vLen, vScale, vSub } from './kinematics';

// Sensor occlusion pillar position in world space (matches 3D scene)
export const OCCLUSION_PILLAR_POS: Vec3 = { x: 0.78, y: 1.15, z: 0.62 };
export const OCCLUSION_PILLAR_RADIUS = 0.16;

// Main overhead LiDAR sensor position
export const LIDAR_POS: Vec3 = { x: 0.0, y: 2.35, z: -0.35 };

function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

/**
 * Simple ray-sphere check to determine if the operator's active hand
 * is occluded from the overhead LiDAR by the structural pillar.
 */
function checkOcclusion(sensorPos: Vec3, targetPos: Vec3): boolean {
  const d = vSub(targetPos, sensorPos);
  const segLen = vLen(d);
  if (segLen < 1e-5) return false;
  const dir = vScale(d, 1 / segLen);
  const f = vSub(sensorPos, OCCLUSION_PILLAR_POS);
  // Check XZ cylinder intersection for realistic tall pillar occlusion
  const fx = f.x;
  const fz = f.z;
  const dx = dir.x;
  const dz = dir.z;
  const a = dx * dx + dz * dz;
  if (a < 1e-6) return false;
  const b = 2 * (fx * dx + fz * dz);
  const c = fx * fx + fz * fz - (OCCLUSION_PILLAR_RADIUS + 0.06) ** 2;
  const disc = b * b - 4 * a * c;
  if (disc < 0) return false;
  const sqrtD = Math.sqrt(disc);
  const t1 = (-b - sqrtD) / (2 * a);
  const t2 = (-b + sqrtD) / (2 * a);
  return (t1 > 0 && t1 < segLen) || (t2 > 0 && t2 < segLen);
}

/**
 * Two-bone procedural arm IK so the human's right/left arm looks natural
 * when reaching toward the workbench or holding steady for handover.
 */
function solveHumanElbow(shoulder: Vec3, hand: Vec3, bendSide: number): Vec3 {
  const mid = {
    x: (shoulder.x + hand.x) * 0.5,
    y: (shoulder.y + hand.y) * 0.5 - 0.14,
    z: (shoulder.z + hand.z) * 0.5 + 0.06,
  };
  // Push slightly outward along X
  mid.x += bendSide * 0.07;
  return mid;
}

export class HumanSimulator {
  private prevHandPos: Vec3 = { x: 0.45, y: 1.05, z: 1.05 };
  private smoothedVel: Vec3 = { x: 0, y: 0, z: 0 };

  public reset() {
    this.prevHandPos = { x: 0.45, y: 1.05, z: 1.05 };
    this.smoothedVel = { x: 0, y: 0, z: 0 };
  }

  public update(
    t: number,
    dt: number,
    scenario: ScenarioId,
    forceOcclusion: boolean,
    forceCyberFault: boolean
  ): HumanState {
    let torsoX = 0.0;
    let torsoZ = 1.25;
    let torsoFacing = Math.PI; // Facing -Z (towards workbench)
    let rightHandTarget: Vec3 = { x: 0.2, y: 0.98, z: 1.05 };
    let leftHandTarget: Vec3 = { x: -0.22, y: 0.94, z: 1.08 };
    let isReaching = false;
    let intentLabel = 'Standing Idle';
    let intentConfidence = 0.92;
    let stridePhase = 0;

    switch (scenario) {
      case 'passing_by': {
        // Walks back and forth along corridor in front of workbench (z ≈ 1.12m)
        const period = 9.0;
        const p = (t % period) / period;
        const wave = Math.sin(p * Math.PI * 2);
        torsoX = wave * 1.45;
        torsoZ = 1.08 + Math.cos(p * Math.PI * 2) * 0.12;
        const movingRight = Math.cos(p * Math.PI * 2) >= 0;
        torsoFacing = movingRight ? Math.PI * 0.5 : -Math.PI * 0.5;
        stridePhase = t * 5.2;
        rightHandTarget = {
          x: torsoX + (movingRight ? 0.12 : -0.12) + Math.sin(stridePhase) * 0.12,
          y: 0.88,
          z: torsoZ + (movingRight ? 0.22 : -0.22),
        };
        leftHandTarget = {
          x: torsoX + (movingRight ? -0.12 : 0.12) - Math.sin(stridePhase) * 0.12,
          y: 0.88,
          z: torsoZ + (movingRight ? -0.22 : 0.22),
        };
        isReaching = false;
        intentLabel = Math.abs(torsoX) < 0.75 ? 'Tangential Pass-By' : 'Leaving Cell';
        intentConfidence = 0.94;
        break;
      }

      case 'shared_reach': {
        // Stands in front of bench, reaches into shared center-right zone periodically
        torsoX = 0.22;
        torsoZ = 0.96;
        torsoFacing = Math.PI - 0.15;
        const cycle = (t % 5.5) / 5.5;
        const reachAmt =
          smoothstep(0.15, 0.42, cycle) * (1 - smoothstep(0.62, 0.88, cycle));
        isReaching = reachAmt > 0.25;
        rightHandTarget = {
          x: 0.36 - reachAmt * 0.14,
          y: 0.96 + reachAmt * 0.16,
          z: 0.84 - reachAmt * 0.56,
        };
        leftHandTarget = {
          x: 0.0,
          y: 0.94 + reachAmt * 0.04,
          z: 0.82 - reachAmt * 0.12,
        };
        intentLabel =
          reachAmt > 0.65
            ? 'In Shared Zone'
            : reachAmt > 0.15
              ? 'Reaching Inward'
              : 'Retracting';
        intentConfidence = 0.87 - reachAmt * 0.12;
        break;
      }

      case 'sudden_intrusion': {
        // Stands calm then rapidly lunges right hand close to robot workspace
        torsoX = 0.18;
        torsoZ = 0.92;
        torsoFacing = Math.PI - 0.1;
        const cycle = (t % 6.0) / 6.0;
        const lunge =
          cycle > 0.32 && cycle < 0.55
            ? smoothstep(0.32, 0.39, cycle)
            : cycle >= 0.55
              ? 1 - smoothstep(0.55, 0.72, cycle)
              : 0;
        isReaching = lunge > 0.2;
        rightHandTarget = {
          x: 0.34 - lunge * 0.28,
          y: 0.94 + lunge * 0.24,
          z: 0.78 - lunge * 0.68,
        };
        leftHandTarget = {
          x: -0.02,
          y: 0.94,
          z: 0.76 - lunge * 0.18,
        };
        intentLabel = lunge > 0.2 && cycle < 0.48 ? '⚠ Sudden Intrusion!' : lunge > 0.2 ? 'Holding Position' : 'Monitoring Cell';
        intentConfidence = lunge > 0.15 && cycle < 0.48 ? 0.52 : 0.9;
        break;
      }

      case 'handover': {
        // Steady collaborative handover pose waiting near front-center of bench
        torsoX = 0.0;
        torsoZ = 0.94;
        torsoFacing = Math.PI;
        const sway = Math.sin(t * 1.1) * 0.03;
        isReaching = true;
        rightHandTarget = { x: 0.14 + sway, y: 1.12, z: 0.42 };
        leftHandTarget = { x: -0.14 - sway, y: 1.1, z: 0.45 };
        intentLabel = 'Awaiting Handover';
        intentConfidence = 0.96;
        break;
      }

      case 'occlusion_blindspot': {
        // Walks behind the structural pillar on right side creating LiDAR occlusion
        const period = 8.0;
        const p = (t % period) / period;
        const wave = Math.sin(p * Math.PI * 2);
        torsoX = 0.85 + wave * 0.62;
        torsoZ = 0.88 + Math.cos(p * Math.PI * 2) * 0.28;
        torsoFacing = Math.PI + 0.45;
        stridePhase = t * 4.0;
        const reach = Math.max(0, -wave);
        isReaching = reach > 0.3;
        rightHandTarget = {
          x: torsoX - 0.16 - reach * 0.28,
          y: 1.02 + reach * 0.12,
          z: torsoZ - 0.28 - reach * 0.28,
        };
        leftHandTarget = {
          x: torsoX + 0.18,
          y: 0.92,
          z: torsoZ - 0.12,
        };
        intentLabel = 'Near Occlusion Pillar';
        intentConfidence = 0.68;
        break;
      }

      case 'cyber_anomaly': {
        // Operator performs normal shared reach, but perception injects spoofed jumps
        torsoX = 0.25;
        torsoZ = 1.05;
        torsoFacing = Math.PI - 0.2;
        const reach = 0.5 + 0.5 * Math.sin(t * 1.4);
        isReaching = reach > 0.6;
        rightHandTarget = {
          x: 0.36 - reach * 0.18,
          y: 0.98 + reach * 0.14,
          z: 0.85 - reach * 0.38,
        };
        leftHandTarget = { x: 0.04, y: 0.94, z: 0.86 };
        intentLabel = 'Perception Stream Anomaly';
        intentConfidence = 0.45;
        break;
      }
    }

    const torsoPos: Vec3 = { x: torsoX, y: 1.05, z: torsoZ };
    const headPos: Vec3 = { x: torsoX, y: 1.56, z: torsoZ };

    // Shoulder offsets rotated by torso facing
    const rightDirX = Math.cos(torsoFacing + Math.PI * 0.5);
    const rightDirZ = Math.sin(torsoFacing + Math.PI * 0.5);
    const shoulderW = 0.175;
    const rightShoulder: Vec3 = {
      x: torsoX + rightDirX * shoulderW,
      y: 1.35,
      z: torsoZ + rightDirZ * shoulderW,
    };
    const leftShoulder: Vec3 = {
      x: torsoX - rightDirX * shoulderW,
      y: 1.35,
      z: torsoZ - rightDirZ * shoulderW,
    };

    const rightElbow = solveHumanElbow(rightShoulder, rightHandTarget, 1);
    const leftElbow = solveHumanElbow(leftShoulder, leftHandTarget, -1);

    const footStride = Math.sin(stridePhase) * 0.16;
    const fwdX = Math.sin(torsoFacing);
    const fwdZ = Math.cos(torsoFacing);
    const rightFoot: Vec3 = {
      x: torsoX + rightDirX * 0.11 + fwdX * footStride,
      y: Math.max(0.0, Math.abs(Math.cos(stridePhase)) * (stridePhase ? 0.04 : 0)),
      z: torsoZ + rightDirZ * 0.11 + fwdZ * footStride,
    };
    const leftFoot: Vec3 = {
      x: torsoX - rightDirX * 0.11 - fwdX * footStride,
      y: Math.max(0.0, Math.abs(Math.sin(stridePhase)) * (stridePhase ? 0.04 : 0)),
      z: torsoZ - rightDirZ * 0.11 - fwdZ * footStride,
    };

    // Velocity estimate of active (right) hand
    if (dt > 1e-4) {
      const rawVel = vScale(vSub(rightHandTarget, this.prevHandPos), 1 / dt);
      this.smoothedVel = {
        x: this.smoothedVel.x * 0.72 + rawVel.x * 0.28,
        y: this.smoothedVel.y * 0.72 + rawVel.y * 0.28,
        z: this.smoothedVel.z * 0.72 + rawVel.z * 0.28,
      };
    }
    this.prevHandPos = { ...rightHandTarget };
    const activeHandSpeed = vLen(this.smoothedVel);

    // Sensor occlusion check
    const rayOccluded = checkOcclusion(LIDAR_POS, rightHandTarget);
    const isOccluded = forceOcclusion || rayOccluded;
    if (isOccluded) {
      intentConfidence = Math.min(intentConfidence, 0.32);
      intentLabel = '⚠ Occluded — Inflating Envelope';
    }

    // Cyber-safety spoof fault injection
    const spoofActive = forceCyberFault || (scenario === 'cyber_anomaly' && Math.sin(t * 1.1) > -0.1);
    let spoofedHandPos = { ...rightHandTarget };
    if (spoofActive) {
      // Inject unrealistic discontinuous jump in perception coordinates
      spoofedHandPos = {
        x: rightHandTarget.x + Math.sin(t * 19.0) * 0.42,
        y: rightHandTarget.y + Math.cos(t * 23.0) * 0.18,
        z: rightHandTarget.z - 0.35 + Math.sin(t * 13.0) * 0.28,
      };
      intentConfidence = Math.min(intentConfidence, 0.18);
    }

    // Build Conformal Prediction Uncertainty Cone (future horizons 0.15s .. 0.85s)
    const conformalCone: ConformalPoint[] = [];
    const horizons = [0.16, 0.32, 0.5, 0.68, 0.86];
    const uncertaintyMultiplier =
      (isOccluded ? 2.45 : 1.0) * (spoofActive ? 2.1 : 1.0) * (1.25 - intentConfidence * 0.55);

    for (const h of horizons) {
      const center = vAdd(rightHandTarget, vScale(this.smoothedVel, h * 0.82));
      const baseRadius = 0.065 + (0.09 + activeHandSpeed * 0.22) * h;
      const radius = Math.min(0.62, baseRadius * uncertaintyMultiplier);
      conformalCone.push({
        timeHorizon: h,
        center,
        radius,
        confidence: Math.max(0.1, intentConfidence * (1 - h * 0.45)),
      });
    }

    const bodyPoints: Vec3[] = [
      headPos,
      torsoPos,
      rightShoulder,
      leftShoulder,
      rightElbow,
      leftElbow,
      rightHandTarget,
      leftHandTarget,
    ];

    return {
      torsoPos,
      torsoFacing,
      headPos,
      leftShoulder,
      rightShoulder,
      leftElbow,
      rightElbow,
      leftHand: leftHandTarget,
      rightHand: rightHandTarget,
      leftFoot,
      rightFoot,
      activeHandVel: this.smoothedVel,
      activeHandSpeed,
      isReaching,
      isOccluded,
      spoofActive,
      spoofedHandPos,
      intentLabel,
      intentConfidence,
      conformalCone,
      bodyPoints,
    };
  }
}
