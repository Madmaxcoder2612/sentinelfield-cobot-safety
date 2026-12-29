# Plan

## v1 (current)
- Clean daylight 3D robotics lab digital twin (`Three.js` + `React` + `TypeScript`)
- 6-DOF UR-class analytic FK/IK arm with articulated human operator
- Dynamic 4D biomechanical risk envelope and conformal prediction cones
- Adaptive CBF safety shield vs. parallel static SSM ghost baseline
- Occlusion blind-spot detection and cyber-safety spoof fallback
- Live Python **MuJoCo** WebSocket bridge (`backend/mujoco_bridge.py`) streaming torques and contact forces
- Standalone **NVIDIA Warp / NumPy** Monte Carlo verifier (`backend/warp_safety_verifier.py`)

## v2 (current)
- Closed-loop **6-DOF MuJoCo** physics (`j0`–`j5`) driving the rendered 3D cobot directly from real `qpos`
- UR5e-class actuator torque limits (`150 N·m` base/shoulder/elbow, `28 N·m` wrists) and enabled energy tracking
- Torque-limited Category-1/2 braking stop hold mode (`stopMode`) on `SAFE_STOP` / `CYBER_FALLBACK`
- Real MuJoCo TCP linear velocity and kinetic energy streamed live to the HUD
- Automated unit tests (`tests/test_mujoco_physics.py`) wired into GitHub Actions CI

## v3 (next)
- Rigid-body workpiece grasping & drop physics inside MuJoCo
- Optional live webcam / pose-tracker human input feed
- TypeScript unit tests for kinematics, CBF barrier invariants, and occlusion/spoof fault handlers
