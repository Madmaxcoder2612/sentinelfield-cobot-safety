# SentinelField: an AI-assisted functional safety digital twin for cobots

[![CI](https://github.com/Madmaxcoder2612/sentinelfield-cobot-safety/actions/workflows/ci.yml/badge.svg)](https://github.com/Madmaxcoder2612/sentinelfield-cobot-safety/actions/workflows/ci.yml)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.7-blue)](src/)
[![MuJoCo](https://img.shields.io/badge/physics-MuJoCo%204.2-0f172a)](backend/mujoco_bridge.py)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![Status: prototype](https://img.shields.io/badge/status-research%20prototype-orange)](#limitations)

SentinelField watches a simulated 6-DOF collaborative robot arm and an articulated human operator sharing a workbench. It predicts approaching motion with conformal uncertainty envelopes, adapts speed and path with a Control Barrier Function (CBF) shield, and runs a parallel **static SSM ghost baseline** on the same mission to measure avoided stops and throughput gain. It also models sensor occlusion and perception spoofing to show how an integrity monitor falls back to a safe stop.

An optional local Python bridge streams live **MuJoCo** rigid-body actuator torques (`N·m`) and contact forces (`N`) into the browser UI.

![SentinelField 3D digital twin showing adaptive cobot vs frozen static SSM ghost baseline](docs/images/overview.png)

> **Simulation only.** Not a safety product, not certified, not validated. Thresholds are design values chosen for this prototype. The approach is inspired by dynamic speed and separation monitoring and cyber-safety provisions in ISO 10218:2025 / ISO/TS 15066; no compliance with any standard is claimed. See [Limitations](#limitations).

## Contents
- [Why adaptive functional safety](#why-adaptive-functional-safety)
- [Hazards and safety requirements](#hazards-and-safety-requirements)
- [Architecture](#architecture)
- [Where open-source libraries are used](#where-open-source-libraries-are-used)
- [Quick start](#quick-start)
- [Verification](#verification)
- [Repository layout](#repository-layout)
- [Limitations](#limitations)
- [Next steps](#next-steps)
- [Licence and notices](#licence-and-notices)

## Why adaptive functional safety
Traditional static safety zones assume worst-case human approach speed in every direction. Whenever a person walks past a cell without reaching in, the arm freezes unnecessarily and cycle time drops. SentinelField demonstrates the industrial architecture behind adaptive functional safety: **AI proposes intent-aware motion, while a deterministic mathematical barrier (`h(x) >= 0`) and integrity monitor keep the robot bounded and fail-safe.**

## Hazards and safety requirements
Full list: [HAZARDS.md](HAZARDS.md).

| ID | Hazard | Safe reaction |
|----|--------|---------------|
| H1 | Operator enters the arm workspace while the tool moves fast | Scale speed via CBF, deflect path away, stop before contact |
| H2 | Operator disappears behind an occlusion (LiDAR blind spot) | Inflate uncertainty envelope and reduce speed conservatively |
| H3 | Perception stream is spoofed or jumps discontinuously | Drop integrity trust and trigger deterministic `CYBER_FALLBACK` stop |
| H4 | Payload mass or contact body region raises impact energy | Evaluate kinetic energy and contact force proxy against region limit |

| SR | Requirement (short) | Status |
|----|---------------------|--------|
| SR-1 | Minimum arm-to-human separation $S_p$ every step | done |
| SR-2 | Dynamic required separation $S_{\text{ai}}$ with conformal term | done |
| SR-3 | CBF barrier $h(x) = S_p - S_{\text{ai}}$ speed scaling & deflection | done |
| SR-4 | Uncertainty inflation on sensor occlusion | done |
| SR-5 | Deterministic stop on spoofed position residual | done |
| SR-6 | Live parallel static SSM ghost comparison | done |
| SR-7 | Closed-loop 6-DOF MuJoCo `qpos`, torques, energy & braking stop | done, unit-tested |

## Architecture
```mermaid
flowchart LR
    H["humanModel.ts<br/>operator + occlusion + spoof"] --> S["safetyEngine.ts<br/>SSM + CBF + integrity"]
    S --> V["SentinelScene.ts<br/>Three.js 3D lab"]
    S -- "target joints & hand (ws)" --> M["backend/mujoco_bridge.py<br/>MuJoCo 250 Hz physics"]
    M -- "torques & contact force" --> U["App.tsx<br/>HUD & telemetry"]
    W["backend/warp_safety_verifier.py<br/>offline Monte Carlo"]
```

- **`src/sim/`**: Pure TypeScript kinematics, human operator model, conformal envelope estimator, CBF safety shield, and MuJoCo WebSocket client.
- **`src/scene/`**: Clean daylight robotics-lab 3D scene (`Three.js`).
- **`backend/`**: Apache-2.0 **MuJoCo** MJCF model + WebSocket physics bridge and standalone **NVIDIA Warp / NumPy** Monte Carlo verifier.

## Simulation scenarios
| Scenario | What is shown |
|----------|---------------|
| ![Shared Reach Zone](docs/images/shared-reach.png) | **Shared Reach Zone** — Operator reaches inward; CBF enters `Path Deflecting` (`h = +0.04 m`) while the static ghost stops (`Stops 0/1`). |
| ![Sensor Occlusion](docs/images/occlusion.png) | **Sensor Occlusion** — Operator behind the structural pillar; the conformal uncertainty envelope inflates in amber and `Sensor Integrity` drops to `82%`. |
| ![Cyber / Spoof Fault](docs/images/cyber-spoof.png) | **Cyber / Spoof Fault** — Perception injects a spoofed position jump (red marker); trust drops (`66%`), required separation rises (`0.97 m`), and the wrist status shifts to fault mode. |

Direct URL parameters are supported for demos (for example `?scenario=shared_reach`, `?scenario=occlusion_blindspot&occlusion=1`, or `?scenario=cyber_anomaly&spoof=1`).

## Where open-source libraries are used
| What | File | Library / License |
|------|------|-------------------|
| 3D lab digital twin | `src/scene/SentinelScene.ts` | Three.js (MIT) |
| UI & live telemetry | `src/App.tsx`, `src/components/` | React, Vite, Tailwind CSS (MIT) |
| Rigid-body physics bridge | `backend/mujoco_bridge.py`, `backend/cobot_cell.xml` | MuJoCo 4.2 (Apache 2.0) |
| GPU Monte Carlo verifier | `backend/warp_safety_verifier.py` | NVIDIA Warp / NumPy (Apache 2.0 / BSD) |

## Quick start
**1. Interactive 3D simulation (runs standalone in the browser):**
```bash
npm install
npm run dev
```
Open `http://localhost:5173`. If the MuJoCo bridge is not running, the app runs seamlessly in `Local Physics` mode.

**2. Live MuJoCo physics bridge (optional, separate terminal):**
```bash
python -m pip install --user mujoco
python backend/mujoco_bridge.py
```
When listening on `ws://127.0.0.1:8765`, the top bar switches to **`MuJoCo Live`** and displays live **Max τ (N·m)** and **Contact (N)** readouts.

**3. Offline Monte Carlo verifier:**
```bash
python backend/warp_safety_verifier.py
```
Evaluates 50,000 randomized approach states with NumPy (or 200,000 on GPU when `warp-lang` is installed). Observed NumPy run:
- Legacy static SSM stop triggers: **37,115 (74.2%)**
- Adaptive CBF stop triggers: **5,993 (12.0%)**
- Unnecessary stops avoided: **31,122 (83.9%)**

## Verification
- `npm run build` runs strict TypeScript checking (`tsc -b`) and bundles with Vite.
- `python -m unittest tests/test_mujoco_physics.py -v` verifies 6-DOF MJCF loading, UR5e-class torque limits, payload gravity-torque increase, torque-limited braking-stop velocity decay, and real hand-overlap contact forces (5/5 passing locally).
- `python backend/warp_safety_verifier.py` evaluates 50,000 randomized approach states.
- GitHub Actions CI (`.github/workflows/ci.yml`) runs `npm ci`, `npm run build`, the MuJoCo physics unit tests, and the Monte Carlo verifier on Ubuntu.

## Repository layout
```
src/
  sim/          kinematics, human model, CBF safety engine, MuJoCo client
  scene/        Three.js daylight robotics lab scene
  components/   rolling SVG telemetry charts
backend/        6-DOF MuJoCo MJCF model, closed-loop WebSocket bridge, Warp/NumPy verifier
tests/          automated MuJoCo physics unit tests
.github/        CI workflow
docs/           simulation snapshots
HAZARDS.md, PLAN.md, AI_USE.md, LICENSE, NOTICE
```

## Limitations
- **Simulation only.** No real robot, safety-rated sensors, or physical human subjects.
- **Analytical human model.** Trajectories and intent labels are procedurally scripted rather than read from a live camera or trained neural predictor.
- **Kinematic workpiece transfer.** The cobot dynamically adds payload mass to the tool body in MuJoCo when carrying, but the workpiece visual itself is not yet a free rigid body with gripper friction contacts (planned for **v3**).
- **Simplified contact proxy.** When running without the MuJoCo bridge (`Local Physics`), the in-browser force bar uses an ISO/TS 15066-inspired proxy rather than FEM soft-tissue modeling.
- **Thresholds are prototype design values**, not derived from a certified risk assessment.

## Next steps
See [PLAN.md](PLAN.md) — next milestone (**v3**) adds rigid-body workpiece grasping contacts, optional webcam pose input, and TypeScript safety-engine unit tests.

## Licence and notices
- Code and documents: MIT, see [LICENSE](LICENSE).
- Third-party licences and trademark notices: [NOTICE](NOTICE).
- How AI assistance was used: [AI_USE.md](AI_USE.md).
