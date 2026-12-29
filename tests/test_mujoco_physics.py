"""
Automated physics verification tests for SentinelField v2 (MuJoCo 6-DOF cobot cell).

Run:
  python -m unittest tests/test_mujoco_physics.py -v
"""

from pathlib import Path
import unittest
import numpy as np
import mujoco

MODEL_PATH = Path(__file__).resolve().parent.parent / "backend" / "cobot_cell.xml"


class TestMujocoCobotCell(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        self.home_q = np.array([-0.29, 1.45, -1.65, -1.25, 0.0, 0.0], dtype=np.float64)
        self.data.qpos[:6] = self.home_q
        self.data.ctrl[:6] = self.home_q
        mujoco.mj_forward(self.model, self.data)

    def test_six_dof_and_energy_enabled(self):
        self.assertEqual(self.model.nv, 6)
        self.assertEqual(self.model.nu, 6)
        self.assertTrue(
            bool(self.model.opt.enableflags & mujoco.mjtEnableBit.mjENBL_ENERGY),
            "Energy flag must be enabled for real kinetic energy telemetry.",
        )

    def test_actuator_torque_limits_match_ur5e_class(self):
        for idx in (0, 1, 2):
            self.assertAlmostEqual(self.model.actuator_forcerange[idx, 1], 150.0)
        for idx in (3, 4, 5):
            self.assertAlmostEqual(self.model.actuator_forcerange[idx, 1], 28.0)

    def test_payload_increases_shoulder_gravity_torque(self):
        tool_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "tcp_body")
        base_mass = float(self.model.body_mass[tool_body_id])

        # Hold extended pose where gravity creates clear shoulder torque
        extended_q = np.array([0.0, 0.35, -0.25, -0.1, 0.0, 0.0], dtype=np.float64)
        self.data.qpos[:6] = extended_q
        self.data.ctrl[:6] = extended_q
        for _ in range(80):
            mujoco.mj_step(self.model, self.data)
        tau_empty = abs(float(self.data.actuator_force[1]))

        self.model.body_mass[tool_body_id] = base_mass + 4.0
        for _ in range(80):
            mujoco.mj_step(self.model, self.data)
        tau_loaded = abs(float(self.data.actuator_force[1]))

        self.assertGreater(tau_loaded, tau_empty + 5.0)

    def test_braking_stop_decays_velocity(self):
        # Command a brisk swing
        self.data.ctrl[:6] = np.array([0.65, 0.9, -1.0, -0.9, 0.3, -0.2], dtype=np.float64)
        for _ in range(25):
            mujoco.mj_step(self.model, self.data)
        moving_speed = float(np.linalg.norm(self.data.qvel[:6]))
        self.assertGreater(moving_speed, 0.25)

        # Latch current pose (stopMode braking hold)
        hold_q = np.array(self.data.qpos[:6], dtype=np.float64)
        self.data.ctrl[:6] = hold_q
        for _ in range(180):
            mujoco.mj_step(self.model, self.data)
        stopped_speed = float(np.linalg.norm(self.data.qvel[:6]))
        self.assertLess(stopped_speed, 0.08)

    def test_contact_force_nonzero_on_hand_overlap(self):
        tcp_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp_site")
        hand_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "human_hand_geom")
        hand_mocap_id = self.model.body_mocapid[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "human_hand_proxy")
        ]

        # Move mocap human hand directly onto the TCP site
        self.data.mocap_pos[hand_mocap_id] = self.data.site_xpos[tcp_site_id]
        mujoco.mj_step(self.model, self.data)

        total_force = 0.0
        wrench = np.zeros(6, dtype=np.float64)
        for i in range(self.data.ncon):
            con = self.data.contact[i]
            if con.geom1 == hand_geom_id or con.geom2 == hand_geom_id:
                mujoco.mj_contactForce(self.model, self.data, i, wrench)
                total_force += float(np.linalg.norm(wrench[:3]))

        self.assertGreater(total_force, 1.0)


if __name__ == "__main__":
    unittest.main()
