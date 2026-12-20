import type { JointAngles, RobotPose, Vec3 } from './types';

// UR5e-class 6-DOF collaborative robot geometry (meters, Y-up right-handed world)
export const ROBOT_BASE_POS: Vec3 = { x: 0, y: 0.78, z: 0 }; // Mounted on workbench top at y=0.78m

export const LINK = {
  baseHeight: 0.162,
  upperArm: 0.425,
  foreArm: 0.392,
  wristOffset: 0.105,
  toolLength: 0.145,
};

export const LINK_RADII = [0.072, 0.056, 0.048, 0.04, 0.036, 0.034];
export const BASE_LINK_MASSES = [3.7, 8.39, 2.27, 1.22, 1.22, 0.35]; // kg

export function vAdd(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}
export function vSub(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}
export function vScale(a: Vec3, s: number): Vec3 {
  return { x: a.x * s, y: a.y * s, z: a.z * s };
}
export function vLen(a: Vec3): number {
  return Math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}
export function vDist(a: Vec3, b: Vec3): number {
  return vLen(vSub(a, b));
}
export function vNorm(a: Vec3): Vec3 {
  const l = vLen(a);
  return l > 1e-6 ? { x: a.x / l, y: a.y / l, z: a.z / l } : { x: 0, y: 0, z: 0 };
}
export function vLerp(a: Vec3, b: Vec3, t: number): Vec3 {
  const c = Math.max(0, Math.min(1, t));
  return {
    x: a.x + (b.x - a.x) * c,
    y: a.y + (b.y - a.y) * c,
    z: a.z + (b.z - a.z) * c,
  };
}
export function vClampLen(a: Vec3, maxLen: number): Vec3 {
  const l = vLen(a);
  if (l <= maxLen || l < 1e-6) return a;
  const s = maxLen / l;
  return { x: a.x * s, y: a.y * s, z: a.z * s };
}

/**
 * Forward kinematics for a 6-DOF industrial cobot arm (Y-up).
 * Returns joint positions in world space:
 * [0]=base mount, [1]=shoulder pivot, [2]=elbow pivot,
 * [3]=wrist1, [4]=wrist2/flange, [5]=tcp
 */
export function forwardKinematics(q: JointAngles, basePos: Vec3 = ROBOT_BASE_POS): Vec3[] {
  const cos0 = Math.cos(q.q0);
  const sin0 = Math.sin(q.q0);

  // Horizontal radial axis along yaw q0
  const radialX = cos0;
  const radialZ = sin0;

  const p0: Vec3 = { ...basePos };
  const p1: Vec3 = {
    x: basePos.x,
    y: basePos.y + LINK.baseHeight,
    z: basePos.z,
  };

  // Shoulder -> Elbow (q1 measured from horizontal +Y up)
  const r2 = Math.cos(q.q1) * LINK.upperArm;
  const y2 = Math.sin(q.q1) * LINK.upperArm;
  const p2: Vec3 = {
    x: p1.x + radialX * r2,
    y: p1.y + y2,
    z: p1.z + radialZ * r2,
  };

  // Elbow -> Wrist1
  const a2 = q.q1 + q.q2;
  const r3 = Math.cos(a2) * LINK.foreArm;
  const y3 = Math.sin(a2) * LINK.foreArm;
  const p3: Vec3 = {
    x: p2.x + radialX * r3,
    y: p2.y + y3,
    z: p2.z + radialZ * r3,
  };

  // Wrist1 -> Wrist2 (flange)
  const a3 = a2 + q.q3;
  const r4 = Math.cos(a3) * LINK.wristOffset;
  const y4 = Math.sin(a3) * LINK.wristOffset;
  const p4: Vec3 = {
    x: p3.x + radialX * r4,
    y: p3.y + y4,
    z: p3.z + radialZ * r4,
  };

  // Wrist2 -> TCP (tool tip)
  const r5 = Math.cos(a3) * LINK.toolLength;
  const y5 = Math.sin(a3) * LINK.toolLength;
  const p5: Vec3 = {
    x: p4.x + radialX * r5,
    y: p4.y + y5,
    z: p4.z + radialZ * r5,
  };

  return [p0, p1, p2, p3, p4, p5];
}

/**
 * Analytic 3R+wrist pitch IK solver keeping the gripper oriented gently downward
 * (or level for handover) while reaching target TCP world position reliably.
 */
export function solveIK(
  target: Vec3,
  toolPitchRad: number = -Math.PI * 0.44, // ~ -80 deg downward
  basePos: Vec3 = ROBOT_BASE_POS
): JointAngles {
  const dx = target.x - basePos.x;
  const dz = target.z - basePos.z;
  const q0 = Math.atan2(dz, dx);

  const horizDist = Math.sqrt(dx * dx + dz * dz);
  const relY = target.y - (basePos.y + LINK.baseHeight);

  // Back out wrist+tool offset along desired pitch
  const tipOffset = LINK.wristOffset + LINK.toolLength;
  const wR = horizDist - Math.cos(toolPitchRad) * tipOffset;
  const wY = relY - Math.sin(toolPitchRad) * tipOffset;

  const L1 = LINK.upperArm;
  const L2 = LINK.foreArm;
  const maxReach = L1 + L2 - 0.015;
  const minReach = Math.abs(L1 - L2) + 0.08;

  let d = Math.sqrt(wR * wR + wY * wY);
  let clampedR = wR;
  let clampedY = wY;
  if (d > maxReach && d > 1e-6) {
    clampedR = (wR / d) * maxReach;
    clampedY = (wY / d) * maxReach;
    d = maxReach;
  } else if (d < minReach && d > 1e-6) {
    clampedR = (wR / d) * minReach;
    clampedY = (wY / d) * minReach;
    d = minReach;
  }

  const cosElbow = Math.max(-1, Math.min(1, (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)));
  // Elbow-up configuration for clean workspace clearance
  const q2 = -Math.acos(cosElbow);
  const phi = Math.atan2(clampedY, clampedR);
  const beta = Math.atan2(L2 * Math.sin(-q2), L1 + L2 * Math.cos(q2));
  const q1 = phi + beta;
  const q3 = toolPitchRad - (q1 + q2);

  return {
    q0,
    q1: Math.max(0.18, Math.min(Math.PI - 0.2, q1)),
    q2: Math.max(-2.6, Math.min(-0.15, q2)),
    q3: Math.max(-2.5, Math.min(1.5, q3)),
    q4: 0,
    q5: q0 * 0.5,
  };
}

export function lerpAngles(a: JointAngles, b: JointAngles, t: number): JointAngles {
  const c = Math.max(0, Math.min(1, t));
  // Handle shortest yaw wrap for q0
  let dq0 = b.q0 - a.q0;
  while (dq0 > Math.PI) dq0 -= 2 * Math.PI;
  while (dq0 < -Math.PI) dq0 += 2 * Math.PI;
  return {
    q0: a.q0 + dq0 * c,
    q1: a.q1 + (b.q1 - a.q1) * c,
    q2: a.q2 + (b.q2 - a.q2) * c,
    q3: a.q3 + (b.q3 - a.q3) * c,
    q4: a.q4 + (b.q4 - a.q4) * c,
    q5: a.q5 + (b.q5 - a.q5) * c,
  };
}

/**
 * Closest point on segment AB to point P.
 */
export function closestPointOnSegment(p: Vec3, a: Vec3, b: Vec3): Vec3 {
  const ab = vSub(b, a);
  const abLenSq = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
  if (abLenSq < 1e-8) return a;
  const ap = vSub(p, a);
  const t = Math.max(0, Math.min(1, (ap.x * ab.x + ap.y * ab.y + ap.z * ab.z) / abLenSq));
  return {
    x: a.x + ab.x * t,
    y: a.y + ab.y * t,
    z: a.z + ab.z * t,
  };
}

export function buildRobotPose(
  joints: JointAngles,
  prevPositions: Vec3[] | null,
  dt: number,
  payloadKg: number,
  carryingPayload: boolean
): RobotPose {
  const positions = forwardKinematics(joints);
  const linkMasses = [...BASE_LINK_MASSES];
  if (carryingPayload) {
    linkMasses[5] += payloadKg;
  }

  let tcpVelocity: Vec3 = { x: 0, y: 0, z: 0 };
  let kineticEnergyJ = 0;

  if (prevPositions && dt > 1e-4) {
    tcpVelocity = vScale(vSub(positions[5], prevPositions[5]), 1 / dt);
    // Estimate rotational/translational KE across links 1..5
    for (let i = 1; i < positions.length; i++) {
      const midNow = vLerp(positions[i - 1], positions[i], 0.5);
      const midPrev = vLerp(prevPositions[i - 1], prevPositions[i], 0.5);
      const v = vLen(vSub(midNow, midPrev)) / dt;
      kineticEnergyJ += 0.5 * linkMasses[i] * v * v;
    }
  }

  return {
    joints,
    positions,
    tcpVelocity,
    tcpSpeed: vLen(tcpVelocity),
    linkRadii: LINK_RADII,
    linkMasses,
    kineticEnergyJ,
    carryingPayload,
  };
}
