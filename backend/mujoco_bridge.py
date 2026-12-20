"""
SentinelField — Real-Time MuJoCo Physics WebSocket Bridge
License: Apache 2.0 (MuJoCo + websockets + NumPy)

Run:
  python backend/mujoco_bridge.py

Listens on ws://127.0.0.1:8765 and steps a real MuJoCo rigid-body cobot cell
(`backend/cobot_cell.xml`) at 250 Hz physics / ~30–60 Hz telemetry stream.
Returns real joint positions, joint velocities, actuator torques (N·m),
and real MuJoCo contact forces (N) between the cobot and human hand proxy.
"""

import asyncio
import json
import math
from pathlib import Path
import numpy as np
import mujoco
import websockets

MODEL_PATH = Path(__file__).parent / "cobot_cell.xml"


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

    # Default home pose matching SentinelField starting waypoint
    target_q = np.array([-0.29, 1.45, -1.65, -1.25], dtype=np.float64)
    data.qpos[:4] = target_q
    data.ctrl[:4] = target_q
    mujoco.mj_forward(model, data)

    print("[MuJoCo Bridge] Client connected — streaming real-time physics.")

    try:
        async for raw in websocket:
            msg = json.loads(raw)

            # Update target joint angles from frontend safety controller
            if "targetJoints" in msg:
                tj = msg["targetJoints"]
                target_q[0] = -float(tj["q0"])
                target_q[1] = float(tj["q1"])
                target_q[2] = float(tj["q2"])
                target_q[3] = float(tj["q3"])
                data.ctrl[:4] = target_q

            # Update dynamic human hand proxy position in MuJoCo
            if "humanHand" in msg and hand_mocap_id >= 0:
                data.mocap_pos[hand_mocap_id] = three_to_mujoco(msg["humanHand"])

            # Update payload mass dynamically
            if "payloadKg" in msg:
                carrying = bool(msg.get("carrying", False))
                model.body_mass[tool_body_id] = base_tool_mass + (float(msg["payloadKg"]) if carrying else 0.0)

            # Step physics (4 substeps @ 4ms = 16ms frame @ 250 Hz physics)
            substeps = int(msg.get("substeps", 4))
            for _ in range(max(1, min(10, substeps))):
                mujoco.mj_step(model, data)

            tcp_mj = data.site_xpos[tcp_site_id]
            torques = [float(data.actuator_force[i]) for i in range(4)]
            contact_force = compute_contact_force(model, data, hand_geom_id)

            response = {
                "type": "mujoco_state",
                "simTime": float(data.time),
                "joints": {
                    "q0": float(-data.qpos[0]),
                    "q1": float(data.qpos[1]),
                    "q2": float(data.qpos[2]),
                    "q3": float(data.qpos[3]),
                },
                "jointVel": [float(data.qvel[i]) for i in range(4)],
                "torquesNm": torques,
                "maxTorqueNm": float(max(abs(t) for t in torques)),
                "contactForceN": contact_force,
                "tcpPos": {
                    "x": float(tcp_mj[0]),
                    "y": float(tcp_mj[2]),
                    "z": float(-tcp_mj[1]),
                },
                "energyJ": float(data.energy[1]) if model.opt.enableflags & mujoco.mjtEnableBit.mjENBL_ENERGY else 0.0,
            }
            await websocket.send(json.dumps(response))
    except websockets.exceptions.ConnectionClosed:
        print("[MuJoCo Bridge] Client disconnected.")
    except Exception as exc:
        print(f"[MuJoCo Bridge] Error: {exc}")


async def main():
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    print(
        f"[MuJoCo Bridge] Loaded {MODEL_PATH.name} "
        f"(nv={model.nv}, nbody={model.nbody}, ngeom={model.ngeom}, "
        f"MuJoCo {mujoco.__version__})"
    )
    print("[MuJoCo Bridge] Listening on ws://127.0.0.1:8765 ...")
    async with websockets.serve(handle_client, "127.0.0.1", 8765):
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
