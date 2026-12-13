"""FR5 dataset labels and optional trained-checkpoint acceptance."""

import importlib.util
import os
from pathlib import Path
import unittest


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "Requires MuJoCo")
class DatasetTests(unittest.TestCase):
    def test_visible_geometry_boxes(self):
        import mujoco
        import numpy as np
        from scripts.gen_fr5_yolo_dataset import annotations

        seg = np.full((20, 40, 2), -1, dtype=int)
        seg[10:, 30:] = [7, mujoco.mjtObj.mjOBJ_GEOM]
        seg[:2, :2] = [8, mujoco.mjtObj.mjOBJ_GEOM]
        seg[:8, :8] = [7, mujoco.mjtObj.mjOBJ_SITE]
        boxes = list(annotations(seg, [(7, "other"), (8, "apple"), (9, "orange")]))
        self.assertEqual(boxes, [(2, .875, .75, .25, .5)])

    def test_rgb_order_and_gripper_fragments(self):
        from unittest.mock import Mock
        import numpy as np
        from sorting.fr5_vision import YoloBeltVision, HEIGHT, WIDTH

        camera = object.__new__(YoloBeltVision)
        camera.device = "cpu"
        camera.points = np.zeros((HEIGHT, WIDTH, 3))
        camera.points[117, 254] = [-.48, -.255, .204]
        camera.detector = Mock()
        result = Mock()
        result.names = {0: "apple"}
        result.boxes.data = np.array([[241, 104, 268, 131, .96, 0],
                                      [251, 105, 257, 129, .8, 0],
                                      [10, 10, 40, 40, .9, 0]])
        camera.detector.predict.return_value = [result]
        rgb = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        rgb[0, 0] = [255, 0, 0]
        detections = camera.detect(rgb, 1.25)
        source = camera.detector.predict.call_args.kwargs["source"]
        self.assertEqual(source[0, 0].tolist(), [0, 0, 255])
        self.assertEqual(len(detections), 1)
        self.assertEqual(detections[0].x, -480)
        self.assertEqual(detections[0].confidence, .96)

    def test_missing_checkpoint_does_not_fall_back_to_rgb(self):
        from sorting.fr5_vision import YoloBeltVision

        with self.assertRaises(FileNotFoundError):
            YoloBeltVision(None, None, Path("missing-checkpoint.pt"), "cpu")


@unittest.skipUnless(os.getenv("FR5_YOLO_TEST") == "1", "Requires trained FR5 weights and GL")
class YoloSortingTests(unittest.TestCase):
    def test_contact_sorting(self):
        from sorting.fr5_sorting import SortingSimulation, run

        sim = SortingSimulation(vision="yolo", grasp_mode="contact",
                                yolo_device=os.getenv("FR5_DEVICE", "cpu"))
        self.addCleanup(sim.camera.close)
        report = run(sim)
        self.assertTrue(report["complete"], report["events"][-8:])
        self.assertEqual(report["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(report["moving_pick_count"], 4)
        self.assertEqual(report["warnings"], 0)
        self.assertEqual(report["missed_picks"], 0)
        self.assertGreater(report["camera_metrics"]["detections"]["other"], 0)
        self.assertTrue(all(item["state"] == "belt" for item in report["items"]
                            if item["label"] == "other"))
