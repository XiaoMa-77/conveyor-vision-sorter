"""Optional tests for a sourced ROS 2 installation and the two FR5 environments."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.getenv("FR5_ROS_TEST") == "1", "Set FR5_ROS_TEST=1 after ROS setup")
class RosTests(unittest.TestCase):
    def test_wrong_topic_or_sequence_cannot_release_barrier(self):
        from sorting.fr5_ros import Bus, message

        bus = Bus(Mock())
        bus.pending = ("tracks", 42)
        bus.answer = None
        bus.receive("tracks", message(seq=41))
        bus.receive("detections", message(seq=42))
        self.assertIsNone(bus.answer)
        bus.receive("tracks", message(seq=42, tracks=[]))
        self.assertEqual(bus.answer["tracks"], [])

    def test_missing_controller_does_not_reuse_last_target(self):
        from sorting.fr5_ros import Bus

        bus = Bus(Mock())
        bus.answer = {"joints": [0]*6}
        with patch("sorting.fr5_ros.time.monotonic", side_effect=[0, 31]):
            with self.assertRaisesRegex(RuntimeError, "joint_target"):
                bus.call("tcp_target", position=[0, 0, 0])
        self.assertIsNone(bus.answer)

    def test_six_node_contact_cycle(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"result.json"
            process = subprocess.run(
                ["ros2", "launch", "ros2/fr5.launch.py", "headless:=true", "domain:=49",
                 "device:="+os.getenv("FR5_DEVICE", "cpu"), "report:="+str(path)],
                cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=240)
            self.assertEqual(process.returncode, 0, process.stdout[-3000:])
            self.assertTrue(path.exists(), process.stdout[-3000:])
            report = json.loads(path.read_text())
        self.assertEqual(report["vision"], "ros2-yolo")
        self.assertTrue(report["complete"], report["events"][-6:])
        self.assertEqual(report["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(report["moving_pick_count"], 4)
        self.assertGreater(report["belt"]["reversals"], 0)
        self.assertEqual(report["missed_picks"] + report["warnings"] + report["grip_losses"], 0)
        self.assertEqual([i["state"] for i in report["items"] if i["label"] == "other"], ["belt"])
        metrics = report["camera_metrics"]
        self.assertGreater(metrics["detections"]["other"], 0)
        for channel in ("scene", "observations", "planning_request", "tcp_target"):
            self.assertGreater(metrics["ros_replies"][channel], 0)
