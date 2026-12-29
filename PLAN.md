# Plan

## v1 (current)
- Clean daylight 3D robotics lab digital twin (`Three.js` + `React` + `TypeScript`)
- 6-DOF UR-class analytic FK/IK arm with articulated human operator
- Dynamic 4D biomechanical risk envelope and conformal prediction cones
- Adaptive CBF safety shield vs. parallel static SSM ghost baseline
- Occlusion blind-spot detection and cyber-safety spoof fallback
- Live Python **MuJoCo** WebSocket bridge (`backend/mujoco_bridge.py`) streaming torques and contact forces
- Standalone **NVIDIA Warp / NumPy** Monte Carlo verifier (`backend/warp_safety_verifier.py`)

## v2 (next)
- Drive the rendered 3D robot directly from closed-loop MuJoCo `qpos` (instead of parallel streaming)
- Add braking-distance dynamics and torque-limited Category-1/2 stops in MuJoCo
- Expand MJCF model from 4 actuated joints to full 6-DOF with rigid-body pick/place workpiece contacts
- Add optional live webcam / pose-tracker human input feed
- Add automated unit tests for kinematics, CBF barrier invariants, and occlusion/spoof fault handlers
