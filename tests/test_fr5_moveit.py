"""URDF consistency, actual MoveIt execution, and an obstructed goal."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from sorting.fr5_description import CACHE, ROOT, descriptions


class DescriptionTests(unittest.TestCase):
    @unittest.skipUnless((CACHE/"fr5.urdf").exists(), "Prepare FR5 meshes first")
    def test_arm_and_fingers(self):
        robot, semantic = map(ET.fromstring, descriptions())
        moving = [j.get("name") for j in robot.findall("joint") if j.get("type") != "fixed"]
        self.assertEqual(moving, [f"j{i}" for i in range(1, 7)]+["jaw_0", "jaw_1"])
        self.assertEqual(semantic.find("group/chain").get("tip_link"), "wrist3_link")
        adjacent = {(j.find("parent").get("link"), j.find("child").get("link"))
                    for j in robot.findall("joint")}
        for rule in semantic.findall("disable_collisions"):
            self.assertIn((rule.get("link1"), rule.get("link2")), adjacent)
        for mesh in robot.iter("mesh"):
            self.assertTrue(mesh.get("filename").startswith((CACHE/"meshes").as_uri()))


@unittest.skipUnless(os.getenv("FR5_MOVEIT_TEST") == "1", "Requires MoveIt, ROS and trained YOLO")
class PlanningTests(unittest.TestCase):
    def launch(self, blocked):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"result.json"
            process = subprocess.run(
                ["ros2", "launch", "ros2/moveit.launch.py", "headless:=true", "rviz:=false",
                 "domain:=52", "device:="+os.getenv("FR5_DEVICE", "cpu"),
                 "blocked:="+str(blocked).lower(), "report:="+str(path)], cwd=ROOT,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=240)
            self.assertTrue(path.exists(), process.stdout[-3000:])
            self.assertNotIn("Segmentation fault", process.stdout)
            return json.loads(path.read_text())

    def test_transfer_and_return(self):
        report = self.launch(False)
        self.assertTrue(report["complete"], report.get("error"))
        self.assertEqual(report["sorted"], {"apple": 2, "orange": 2})
        self.assertEqual(report["warnings"] + report["missed_picks"] + report["grip_losses"], 0)
        motion = report["moveit"]
        self.assertEqual(motion["collisions"], [])
        self.assertGreater(motion["checks"], 100)
        self.assertEqual([p["stage"] for p in motion["plans"]], ["transfer", "return"]*4)
        for plan in motion["plans"]:
            self.assertEqual(plan["payload"], plan["stage"] == "transfer")
            self.assertGreater(plan["points"], 1)
            self.assertGreater(plan["duration"], 0)

    def test_reject_occupied_goal(self):
        report = self.launch(True)
        self.assertFalse(report["complete"])
        self.assertIn("MoveIt rejected transfer goal", report["error"])
        self.assertEqual(report["moveit"]["plans"], [])
        contacts = report["moveit"]["collisions"][0]["contacts"]
        self.assertTrue(any("test_barrier" in pair for pair in contacts))
