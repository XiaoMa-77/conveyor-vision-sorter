import unittest
from importlib.util import find_spec


@unittest.skipUnless(find_spec("mujoco"), "requires physics extra")
class PhysicsTests(unittest.TestCase):
    def test_contact_and_fault_matrix(self):
        from sorting.mujoco_sim import Trial, CASES

        for case in CASES:
            with self.subTest(case=case):
                trial = Trial(case)
                self.assertEqual(trial.model.neq, 0)
                result = trial.run()
                self.assertTrue(result["passed"], result)
                if case in ("apple", "orange", "pair"):
                    self.assertGreater(result["visual_hits"], 4)
                    self.assertTrue(trial.released())
                elif case == "round_trip":
                    self.assertEqual(trial.belt.reversals, 2)
                else:
                    self.assertEqual(sum(result["counts"].values()), 0)
                    self.assertTrue(result["recovery"])

    def test_ik_and_forward_kinematics_agree(self):
        from sorting.mujoco_sim import Trial, ik, HOME, mj, np

        t = Trial("apple")
        for pose in (HOME, [-535, 100, 32, 180, 0, 0], [-290, -265, 166, 180, 0, 0]):
            t.data.qpos[:6] = ik(pose)
            mj.mj_forward(t.model, t.data)
            np.testing.assert_allclose(t.pose()[:3], pose[:3], atol=0.001)
            np.testing.assert_allclose(
                t.data.body("flange").xmat.reshape(3, 3), np.diag([1, -1, -1]), atol=1e-6
            )

    def test_v6_combined_station(self):
        from sorting.fr5_sim import SCENE
        from sorting.mujoco_sim import Trial

        if not SCENE.exists():
            self.skipTest("run scripts/prepare_fr5.py")
        t = Trial("pair", 100, arm="v6")
        self.assertEqual(t.model.neq, 0)
        self.assertEqual(t.model.nmesh, 7)
        self.assertIsNotNone(t.solver)
        result = t.run()
        self.assertTrue(result["passed"], result)
        self.assertEqual(result["counts"], {"apple": 1, "orange": 1})
        self.assertEqual(len(result["picks"]), 2)
        for pick in result["picks"]:
            self.assertGreater(min(pick["forces_n"]), 0)

    def test_detection_uses_visible_colors_not_declared_class(self):
        from sorting.mujoco_sim import Trial

        t = Trial("apple")
        t.model.geom("fruit").rgba[:] = [0.98, 0.48, 0.05, 1]
        detected = t.sensor.capture(t.model, t.data, 0.0)
        self.assertEqual([d.label for d in detected], ["orange"])
        t.model.geom("fruit").rgba[:] = [0.5, 0.5, 0.5, 1]
        self.assertEqual(t.sensor.capture(t.model, t.data, 0.04), [])
