"""Render real RGB pixels and verify the camera-to-sorter path."""

import importlib.util
import os
from pathlib import Path
import unittest


MODEL = Path(__file__).resolve().parents[1] / ".runtime" / "fr5" / "scene.xml"
READY = (os.environ.get("FR5_RGB_TEST") == "1" and MODEL.is_file()
         and importlib.util.find_spec("mujoco") is not None)


@unittest.skipUnless(READY, "Set FR5_RGB_TEST=1 with prepared FR5 assets and OpenGL")
class CameraSortingTests(unittest.TestCase):
    def make(self, **kwargs):
        from sorting.fr5_sorting import SortingSimulation

        sim = SortingSimulation(vision="rgb", **kwargs)
        self.addCleanup(sim.camera.close)
        return sim

    def test_detections_follow_rendered_colors_and_project_into_belt(self):
        import numpy as np

        sim = self.make()
        detections = sim.camera.capture(sim.data)
        self.assertCountEqual([d.label for d in detections], [i.label for i in sim.items])
        for item in sim.items:
            x, y, z = sim.position(item)*1000
            error = min(np.linalg.norm([d.x-x, d.y-y, d.z-z])
                        for d in detections if d.label == item.label)
            self.assertLess(error, 5)

        # Change only the rendered material. A detector reading item labels
        # or world positions directly would still return the original class.
        fruit = next(item for item in sim.items if item.label == "apple")
        sim.model.geom(fruit.name+"_geom").rgba[:] = (1, .55, .08, 1)
        recolored = sim.camera.capture(sim.data)
        self.assertEqual(sum(d.label == "apple" for d in recolored), 1)
        self.assertEqual(sum(d.label == "orange" for d in recolored), 3)
        self.assertEqual(sim.camera.detect(np.zeros_like(sim.camera.last_frame), 0), [])

    def test_rgb_drives_dynamic_contact_sorting(self):
        from sorting.fr5_sorting import run

        sim = self.make(grasp_mode="contact")
        result = run(sim, 120)
        self.assertTrue(result["complete"], result["events"][-8:])
        self.assertEqual(result["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(result["moving_pick_count"], 4)
        self.assertGreater(result["belt"]["reversals"], 0)
        self.assertGreater(result["camera_metrics"]["frames"], 0)
        self.assertEqual(result["missed_picks"], 0)
        self.assertEqual(result["warnings"], 0)
        self.assertTrue(all(pick["lift_verified"] for pick in result["picks"]))
        sim.reset()
        self.assertEqual(sim.vision, "rgb")
        self.assertEqual(sim.camera.frames, 0)
        self.assertEqual(len(sim.camera.capture(sim.data)), 5)

    def test_camera_dropout_cancels_committed_intercept(self):
        for outage in ("stream", "empty_detections"):
            with self.subTest(outage=outage):
                sim = self.make(count=2, grasp_mode="contact")
                for _ in range(1500):
                    sim.step()
                    if sim.stage == "descend":
                        break
                self.assertEqual(sim.stage, "descend")
                sim.frames.clear()
                if outage == "stream":
                    sim.camera_at = sim.data.time + 10
                else:
                    sim.camera.capture = lambda data: []
                for _ in range(125):
                    sim.step()
                    if sim.stage == "recover":
                        break
                self.assertEqual(sim.stage, "recover")
                self.assertEqual(sim.jaw_target, 0)
                self.assertIsNone(sim.held)
                self.assertFalse(sim.picks)

    def test_reversal_invalidates_camera_intercept_during_descent(self):
        sim = self.make()
        for _ in range(1500):
            sim.step()
            if sim.stage == "descend":
                break
        self.assertEqual(sim.stage, "descend")
        sim.reverse()
        for _ in range(20):
            sim.step()
        self.assertEqual(sim.stage, "recover")
        self.assertIsNone(sim.plan)
        self.assertEqual(sim.picks, [])
