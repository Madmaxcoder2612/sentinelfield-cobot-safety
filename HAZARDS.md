# Hazards and safety requirements

> **Simulation only.** Design thresholds below are chosen for the SentinelField prototype and are not derived from a certified risk assessment of a physical robot cell.

## Hazards

| ID | Hazard | Safe reaction |
|----|--------|---------------|
| H1 | Operator enters the arm workspace while the tool moves at high speed | Scale speed proportionally via Control Barrier Function (CBF), deflect path away, and stop before contact |
| H2 | Operator disappears behind an occlusion (LiDAR blind spot) | Inflate conformal uncertainty envelope immediately and reduce speed conservatively |
| H3 | Perception stream is spoofed or contains discontinuous position jumps | Drop integrity trust below threshold and force deterministic safe stop (`CYBER_FALLBACK`) |
| H4 | Payload mass or contact body region increases impact energy above limit | Update kinetic energy and biomechanical force proxy (`F_peak`) against region limit (Hand / Chest / Head) |

## Safety requirements

| SR | Requirement | Status |
|----|-------------|--------|
| SR-1 | Evaluate minimum arm-to-human separation $S_p$ every simulation step | done (in-browser kinematics) |
| SR-2 | Compute dynamic required separation $S_{\text{ai}}$ using predicted closing speed and conformal uncertainty | done |
| SR-3 | Enforce CBF barrier $h(x) = S_p - S_{\text{ai}}$ with velocity scaling and repulsive deflection | done |
| SR-4 | Inflate uncertainty envelope automatically during sensor occlusion | done |
| SR-5 | Detect spoofed position residuals and trigger deterministic `CYBER_FALLBACK` stop | done |
| SR-6 | Compare adaptive controller side-by-side against static SSM baseline on identical mission | done |
| SR-7 | Compute real rigid-body actuator torques, kinetic energy, contact forces, and braking stops in 6-DOF MuJoCo | done (closed-loop `qpos` + unit-tested) |
