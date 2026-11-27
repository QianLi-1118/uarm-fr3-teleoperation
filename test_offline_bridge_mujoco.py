"""Kinematic integration only: does not connect to a robot or run dynamics."""
import unittest
from pathlib import Path

import mujoco
import numpy as np

from uarm_fr3_offline_bridge import OfflineBridge


class MujocoPreviewTest(unittest.TestCase):
    def test_seven_axes_and_disable(self):
        model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("fr3_hand_mujoco.urdf")))
        data = mujoco.MjData(model)
        ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"fr3_joint{i}") for i in range(1, 8)]
        self.assertTrue(all(j >= 0 for j in ids))
        addresses = [model.jnt_qposadr[j] for j in ids]
        q = [0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.78]
        for axis in range(7):
            bridge = OfflineBridge()
            first = {"t": 0.0, "raw": [1500] * 7, "q": q, "enabled": True, "fresh": True}
            data.qpos[addresses] = bridge.step(first)["target"]
            mujoco.mj_forward(model, data)
            changed = dict(first, t=0.1, raw=first["raw"].copy())
            changed["raw"][axis] += 50
            target = bridge.step(changed)["target"]
            data.qpos[addresses] = target
            mujoco.mj_forward(model, data)
            delta = np.array(data.qpos[addresses]) - q
            self.assertGreater(abs(delta[axis]), 0.01)
            self.assertEqual(np.count_nonzero(np.abs(delta) > 1e-8), 1)
            self.assertEqual(np.sign(delta[axis]), -1 if axis == 3 else 1)
            self.assertIsNone(bridge.step(dict(changed, t=0.2, enabled=False))["target"])


if __name__ == "__main__":
    unittest.main()
