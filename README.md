# SentinelField — AI-Driven Functional Safety Digital Twin for Cobots

**SentinelField** is an interactive 3D digital twin demonstrating how AI integration transforms **collaborative robot (cobot) functional safety** under the **ISO 10218:2025** paradigm—moving beyond rigid, static red/yellow zones into predictive, provably safe, high-throughput human-robot collaboration.

## What Makes SentinelField Unique

1. **Dynamic 4D Biomechanical Risk-Potential Field**: Deformable energy halos anchored to the cobot's instantaneous joint velocities, link masses, payload mass, and end-effector motion—replacing static concentric circles.
2. **Conformal Prediction Intent Cones**: Real-time 3D uncertainty envelopes predicting the operator's reaching trajectory ahead in time. High confidence tightens the envelope for productivity; sudden moves, occlusions, or cyber faults dynamically inflate it for safety.
3. **Dual-Channel AI + Control Barrier Function (CBF) Shield**: AI proposes smart adaptive motion, while a deterministic CBF safety filter ($h(x) = \|p_{\text{robot}} - p_{\text{human}}\| - S_{\text{req}}$) verifies every command and smoothly deflects the TCP around the human instead of triggering unnecessary stops.
4. **Live Ghost Legacy Comparison**: Runs a parallel virtual robot using **Legacy Static SSM** on the exact same mission, proving live throughput gains (`+%`), avoided false stops, and zero safety violations.
5. **ISO 10218:2025 Occlusion & Cyber-Safety Integrity Monitor**: Inject a **LiDAR Occlusion** or **Cyber / Spoof Attack** to watch the dual-channel monitor detect anomalous perception jumps and execute a deterministic safe-stop fallback.

## Open-Source & License-Clean Stack

| Component | Technology | License |
| --- | --- | --- |
| 3D Digital Twin | Three.js | MIT |
| UI & Telemetry | React 18, Vite, TypeScript, Tailwind CSS | MIT |
| GPU Monte Carlo Verifier | NVIDIA Warp / NumPy (`backend/warp_safety_verifier.py`) | Apache 2.0 |

## Run Locally

```bash
npm install
npm run dev
```

Open the displayed local URL (typically `http://localhost:5173`).

### Live MuJoCo Physics Bridge (Apache 2.0)

```bash
python -m pip install --user mujoco
python backend/mujoco_bridge.py
```

When running on `ws://127.0.0.1:8765`, the frontend automatically connects (showing **MuJoCo Live** in the top bar) and streams real joint torques (`N·m`) and MuJoCo contact forces (`N`) from [cobot_cell.xml](backend/cobot_cell.xml).

### Optional: NVIDIA Warp GPU Safety Verification

```bash
python backend/warp_safety_verifier.py
```

Runs 50,000 NumPy samples out of the box (or 200,000 GPU-accelerated samples when `warp-lang` is installed) comparing Legacy Static SSM stop frequency vs. AI+CBF stop frequency.
