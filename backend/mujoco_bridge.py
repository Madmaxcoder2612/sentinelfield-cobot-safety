"""
SentinelField v2 — Closed-Loop Real-Time MuJoCo Physics Bridge
License: Apache 2.0 (MuJoCo + websockets + NumPy)

Run:
  python backend/mujoco_bridge.py

Listens on ws://127.0.0.1:8765 and steps a 6-DOF UR5e-class rigid-body cobot cell
(`backend/cobot_cell.xml`) at 250 Hz physics.
Supports:
  - Full 6-DOF position actuation with torque limits (150 N·m base/shoulder/elbow, 28 N·m wrists)
  - Torque-limited braking stop mode (`stopMode: true`) latching current pose
  - Dynamic payload mass updates on the tool flange
  - Real MuJoCo kinetic energy (J), TCP velocity (m/s), and contact force (N)
"""

import asyncio
import json
from pathlib import Path
import numpy as np
import mujoco
import websockets

MODEL_PATH = Path(__file__).parent / "cobot_cell.xml"
N_DOF = 6


def three_to_mujoco(v):
    """Three.js (x, y-up, z) -> MuJoCo (x, y, z-up)."""
    return np.array([float(v["x"]), -float(v["z"]), float(v["y"])], dtype=np.float64)


def compute_contact_force(model, data, hand_geom_id):
    """Sum magnitude of real MuJoCo contact forces involving the human hand proxy."""
    total_force = 0.0
    wrench = np.zeros(6, dtype=np.float64)
    for i in range(data.ncon):
        con = data.contact[i]
        if con.geom1 == hand_geom_id or con.geom2 == hand_geom_id:
            mujoco.mj_contactForce(model, data, i, wrench)
            total_force += float(np.linalg.norm(wrench[:3]))
    return total_force


def make_initial_state(model, data, home_q):
    data.qpos[:N_DOF] = home_q
    data.qvel[:N_DOF] = 0.0
    data.ctrl[:N_DOF] = home_q
    data.time = 0.0
    mujoco.mj_forward(model, data)


async def handle_client(websocket):
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    hand_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "human_hand_geom")
    hand_mocap_id = model.body_mocapid[
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "human_hand_proxy")
    ]
    tcp_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp_site")
    tool_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "tcp_body")
    base_tool_mass = float(model.body_mass[tool_body_id])

    home_q = np.array([-0.29, 1.45, -1.65, -1.25, 0.0, 0.0], dtype=np.float64)
    make_initial_state(model, data, home_q)
    braking_hold_q = None
    tcp_vel6 = np.zeros(6, dtype=np.float64)

    print("[MuJoCo Bridge v2] Client connected — closed-loop 6-DOF physics active.")

    try:
        async for raw in websocket:
            msg = json.loads(raw)

            if msg.get("reset"):
                make_initial_state(model, data, home_q)
                braking_hold_q = None

            stop_mode = bool(msg.get("stopMode", False))
            if stop_mode:
                # Latch current qpos once to execute a damped, torque-limited Category-1/2 stop
                if braking_hold_q is None:
                    braking_hold_q = np.array(data.qpos[:N_DOF], dtype=np.float64)
                data.ctrl[:N_DOF] = braking_hold_q
            else:
                braking_hold_q = None
                if "targetJoints" in msg:
                    tj = msg["targetJoints"]
                    data.ctrl[0] = -float(tj["q0"])
                    data.ctrl[1] = float(tj["q1"])
                    data.ctrl[2] = float(tj["q2"])
                    data.ctrl[3] = float(tj["q3"])
                    data.ctrl[4] = float(tj.get("q4", 0.0))
                    data.ctrl[5] = float(tj.get("q5", 0.0))

            if "humanHand" in msg and hand_mocap_id >= 0:
                data.mocap_pos[hand_mocap_id] = three_to_mujoco(msg["humanHand"])

            if "payloadKg" in msg:
                carrying = bool(msg.get("carrying", False))
                model.body_mass[tool_body_id] = base_tool_mass + (
                    float(msg["payloadKg"]) if carrying else 0.0
                )

            substeps = int(msg.get("substeps", 4))
            for _ in range(max(1, min(10, substeps))):
                mujoco.mj_step(model, data)

            tcp_mj = data.site_xpos[tcp_site_id]
            mujoco.mj_objectVelocity(
                model, data, mujoco.mjtObj.mjOBJ_SITE, tcp_site_id, tcp_vel6, 0
            )
            tcp_speed = float(np.linalg.norm(tcp_vel6[3:6]))
            torques = [float(data.actuator_force[i]) for i in range(N_DOF)]
            contact_force = compute_contact_force(model, data, hand_geom_id)
            kinetic_energy = float(data.energy[1])

            response = {
                "type": "mujoco_state",
                "simTime": float(data.time),
                "joints": {
                    "q0": float(-data.qpos[0]),
                    "q1": float(data.qpos[1]),
                    "q2": float(data.qpos[2]),
                    "q3": float(data.qpos[3]),
                    "q4": float(data.qpos[4]),
                    "q5": float(data.qpos[5]),
                },
                "jointVel": [float(data.qvel[i]) for i in range(N_DOF)],
                "torquesNm": torques,
                "maxTorqueNm": float(max(abs(t) for t in torques)),
                "contactForceN": contact_force,
                "tcpSpeedMps": tcp_speed,
                "tcpPos": {
                    "x": float(tcp_mj[0]),
                    "y": float(tcp_mj[2]),
                    "z": float(-tcp_mj[1]),
                },
                "kineticEnergyJ": kinetic_energy,
                "brakingActive": stop_mode,
            }
            await websocket.send(json.dumps(response))
    except websockets.exceptions.ConnectionClosed:
        print("[MuJoCo Bridge v2] Client disconnected.")
    except Exception as exc:
        print(f"[MuJoCo Bridge v2] Error: {exc}")


async def main():
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    print(
        f"[MuJoCo Bridge v2] Loaded {MODEL_PATH.name} "
        f"(nv={model.nv}, nbody={model.nbody}, ngeom={model.ngeom}, "
        f"MuJoCo {mujoco.__version__})"
    )
    print("[MuJoCo Bridge v2] Listening on ws://127.0.0.1:8765 ...")
    async with websockets.serve(handle_client, "127.0.0.1", 8765):
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
