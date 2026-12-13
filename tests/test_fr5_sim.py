"""FR5 conversion and servo integration, optional until model is prepared."""

import importlib.util
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


MODEL_DIR = Path(__file__).resolve().parents[1] / ".runtime" / "fr5"
AVAILABLE = importlib.util.find_spec("mujoco") is not None and (MODEL_DIR / "scene.xml").is_file()


@unittest.skipUnless(AVAILABLE, "Install requirements-mujoco.txt and run scripts/prepare_fr5.py")
class FR5Tests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        from sorting.fr5_sim import FR5Simulation
        self.np = np
        self.sim = FR5Simulation()

    def test_converted_chain_matches_urdf_forward_kinematics(self):
        """Independently compose URDF transforms for every link at three poses."""
        import mujoco
        np = self.np
        robot = ET.parse(MODEL_DIR / "fr5.urdf").getroot()
        for values in ((0, -90, 90, -90, -90, 0), (20, -60, 60, -70, -40, 15), (-20, -110, 45, -60, 30, -25)):
            angles = np.deg2rad(values)
            self.sim.data.qpos[:] = angles
            mujoco.mj_forward(self.sim.model, self.sim.data)
            transform = np.eye(4)
            for i, joint in enumerate(robot.findall("joint")):
                origin = joint.find("origin")
                r, p, y = map(float, origin.get("rpy").split())
                rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
                ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
                rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
                offset = np.eye(4)
                offset[:3, :3] = rz @ ry @ rx
                offset[:3, 3] = list(map(float, origin.get("xyz").split()))
                self.assertEqual(joint.find("axis").get("xyz"), "0 0 1")
                q = angles[i]
                rotation = np.eye(4)
                rotation[:3, :3] = [[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]]
                transform = transform @ offset @ rotation
                body = self.sim.model.body(joint.find("child").get("link")).id
                np.testing.assert_allclose(self.sim.data.xpos[body], transform[:3, 3], atol=1e-9)
                np.testing.assert_allclose(self.sim.data.xmat[body].reshape(3, 3), transform[:3, :3], atol=1e-9)
                limit = joint.find("limit")
                np.testing.assert_allclose(self.sim.limits[i], [float(limit.get("lower")), float(limit.get("upper"))])

    def test_each_joint_moves_and_holds_without_contact_or_warnings(self):
        from sorting.fr5_sim import HOME
        np = self.np
        for i in range(6):
            self.sim.reset()
            target = HOME.copy()
            target[i] += math.radians(10)
            self.sim.set_targets(target)
            for _ in range(1500):
                before = self.sim.data.ctrl.copy()
                self.sim.step()
                self.assertLessEqual(float(np.max(abs(self.sim.data.ctrl-before))), math.radians(30)*self.sim.model.opt.timestep+1e-12)
            np.testing.assert_allclose(self.sim.data.qpos, target, atol=math.radians(0.15))
            self.assertEqual(self.sim.report()["warnings"], 0)
            self.assertEqual(self.sim.data.ncon, 0)

    def test_invalid_targets_do_not_change_command(self):
        np = self.np
        before = self.sim.targets.copy()
        for values in ([0]*5, [math.nan]*6, [math.inf]*6, [100]*6):
            with self.assertRaises(ValueError):
                self.sim.set_targets(values)
            np.testing.assert_array_equal(self.sim.targets, before)

    def test_demo_exercises_all_six_joints_and_returns_home(self):
        from sorting.fr5_sim import HOME
        np = self.np
        self.sim.toggle_demo()
        minimum, maximum = HOME.copy(), HOME.copy()
        for _ in range(9000):
            self.sim.step()
            minimum = np.minimum(minimum, self.sim.data.qpos)
            maximum = np.maximum(maximum, self.sim.data.qpos)
        self.assertTrue(np.all(np.rad2deg(maximum-minimum) > 10))
        self.sim.demo = False
        self.sim.set_targets(HOME)
        for _ in range(1500):
            self.sim.step()
        np.testing.assert_allclose(self.sim.data.qpos, HOME, atol=math.radians(0.15))
        self.assertEqual(self.sim.report()["warnings"], 0)

    def test_pause_and_keyboard_limits(self):
        self.sim.handle_key(ord("P"))
        before = self.sim.data.time
        self.sim.step()
        self.assertEqual(self.sim.data.time, before)
        self.sim.handle_key(ord("6"))
        self.assertEqual(self.sim.selected, 5)
        for _ in range(100):
            self.sim.handle_key(ord("="))
        self.assertEqual(self.sim.targets[5], self.sim.limits[5, 1])


if __name__ == "__main__":
    unittest.main()
