"""Offline integration of tracking, IK, motor motion, grasp and box counting."""

import importlib.util
import json
import math
from pathlib import Path
import unittest


MODEL = Path(__file__).resolve().parents[1] / ".runtime" / "fr5" / "scene.xml"
AVAILABLE = importlib.util.find_spec("mujoco") is not None and MODEL.is_file()


@unittest.skipUnless(AVAILABLE, "Install MuJoCo and prepare FR5 assets")
class SortingTests(unittest.TestCase):
    def make(self, **kwargs):
        from sorting.fr5_sorting import SortingSimulation
        return SortingSimulation(**kwargs)

    def advance_to(self, sim, stage, seconds=30):
        for _ in range(int(seconds/sim.model.opt.timestep)):
            sim.step()
            if sim.stage == stage:
                return
        self.fail(f"Did not reach {stage}; got {sim.stage}")

    def test_static_pick_place_uses_actual_settled_box_positions(self):
        from sorting.fr5_sorting import run
        from sorting.fr5_scene import BOXES, BOX_HALF
        sim = self.make(count=2, static=True)
        report = run(sim, 60)
        self.assertTrue(report["complete"])
        self.assertEqual(report["sorted"], {"apple": 1, "orange": 1})
        self.assertEqual(report["moving_pick_count"], 0)
        for item in sim.items:
            self.assertEqual(item.state, "sorted")
            x, y = BOXES[item.label]
            position = sim.position(item)
            self.assertLess(abs(position[0]-x), BOX_HALF)
            self.assertLess(abs(position[1]-y), BOX_HALF)
            self.assertLess(position[2], 0.20)
        json.dumps(report)

    def test_kinematic_belt_advances_once_at_configured_speed(self):
        sim = self.make(count=2, speed=0.025)
        initial = [sim.position(item)[0] for item in sim.items]
        for _ in range(50):
            sim.step()
        for item, x in zip(sim.items, initial):
            self.assertEqual(item.state, "belt")
            self.assertAlmostEqual(sim.position(item)[0]-x, sim.speed*sim.data.time, places=10)

    def test_contact_grasp_sorts_moving_fruit_without_welds(self):
        from sorting.fr5_sorting import run
        sim = self.make(grasp_mode="contact")
        report = run(sim, 120)
        self.assertTrue(report["complete"])
        self.assertEqual(report["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(report["moving_pick_count"], 4)
        self.assertEqual(report["grip_losses"], 0)
        self.assertEqual(report["equality_constraints"], 0)
        self.assertGreater(report["belt"]["reversals"], 0)
        self.assertEqual(report["warnings"], 0)
        for pick in report["picks"]:
            self.assertTrue(pick["lift_verified"])
            self.assertGreater(min(pick["normal_forces_at_capture_n"]), 0)

    def test_frictionless_contact_detects_fruit_slipping_before_lift(self):
        from sorting.fr5_sorting import run
        sim = self.make(count=2, static=True, grasp_mode="contact", friction=0)
        with self.assertRaisesRegex(RuntimeError, "Contact grasp lost"):
            run(sim, 10)
        report = sim.report()
        self.assertFalse(report["complete"])
        self.assertEqual(report["grip_losses"], 1)
        self.assertEqual(report["sorted"], {"apple": 0, "orange": 0})
        self.assertFalse(report["picks"][0]["lift_verified"])
        self.assertEqual(report["equality_constraints"], 0)
        sim.reset()
        self.assertEqual(sim.grasp_mode, "contact")
        self.assertEqual(sim.friction, 0)
        self.assertEqual(sim.grip_losses, 0)

    def test_dynamic_full_cycle_tracks_reverses_and_leaves_other_objects(self):
        from sorting.fr5_sorting import run
        sim = self.make()
        report = run(sim, 120)
        self.assertTrue(report["complete"])
        self.assertEqual(report["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(report["moving_pick_count"], 4)
        self.assertGreater(report["belt"]["reversals"], 0)
        self.assertEqual(report["missed_picks"], 0)
        self.assertEqual(report["ik_failures"], 0)
        self.assertEqual(report["warnings"], 0)
        self.assertLess(report["max_robot_penetration_mm"], 0.5)
        self.assertLess(max(p["error_mm"] for p in report["picks"]), 12)
        self.assertEqual([i.state for i in sim.items if i.label == "other"], ["belt"])

    def test_reversal_during_descent_cancels_then_recovers(self):
        from sorting.fr5_sorting import run
        sim = self.make(count=2)
        self.advance_to(sim, "descend")
        sim.reverse()
        for _ in range(20):
            sim.step()
        self.assertGreater(sim.cancellations, 0)
        self.assertIsNone(sim.held)
        self.assertFalse(sim.data.eq_active.any())
        self.assertTrue(run(sim, 90)["complete"])

    def test_lost_track_does_not_activate_grasp(self):
        sim = self.make(count=2, static=True)
        self.advance_to(sim, "descend")
        sim.tracker.tracks.clear()
        sim.frames.clear()
        sim.camera_at = sim.data.time+1
        for _ in range(20):
            sim.step()
        self.assertEqual(sim.stage, "recover")
        self.assertIsNone(sim.held)
        self.assertFalse(sim.data.eq_active.any())

    def test_estop_freezes_state_and_reset_keeps_viewer_binding(self):
        import numpy as np
        sim = self.make(count=2)
        self.advance_to(sim, "close")
        model, data = sim.model, sim.data
        sim.estop()
        before, stamp = data.qpos.copy(), data.time
        for _ in range(50):
            sim.step()
        np.testing.assert_array_equal(data.qpos, before)
        self.assertEqual(data.time, stamp)
        sim.reverse()
        self.assertTrue(sim.estopped)
        sim.reset()
        self.assertIs(sim.model, model)
        self.assertIs(sim.data, data)
        self.assertFalse(sim.estopped)
        self.assertEqual(sim.data.time, 0)
        self.assertFalse(sim.data.eq_active.any())
        self.assertEqual(sim.counts, {"apple": 0, "orange": 0})

    def test_unreachable_ik_and_invalid_scene_arguments(self):
        from sorting.fr5_ik import IKError
        from sorting.fr5_sim import HOME
        sim = self.make(count=2)
        for pos in ([10, 10, 10], [math.nan, 0, 0]):
            with self.assertRaises(IKError):
                sim.ik.solve(pos, HOME, sim.data.qpos)
        for kwargs in ({"speed": math.nan}, {"speed": 0}, {"speed": 0.1}, {"count": 7}):
            with self.assertRaises(ValueError):
                self.make(**kwargs)

    def test_fast_edge_grasps_can_lift_and_recover_within_reach(self):
        from sorting.fr5_sorting import run
        for seed, count, speed in ((7, 5, 0.045), (12, 6, 0.05)):
            with self.subTest(seed=seed, count=count, speed=speed):
                report = run(self.make(seed=seed, count=count, speed=speed), 120)
                self.assertTrue(report["complete"])
                self.assertEqual(report["ik_failures"], 0)
                self.assertEqual(report["warnings"], 0)
                self.assertLess(report["max_robot_penetration_mm"], 0.5)


if __name__ == "__main__":
    unittest.main()
