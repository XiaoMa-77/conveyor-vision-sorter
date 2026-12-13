"""Closed-loop site adapter tests with synthetic calibration and zero external I/O."""

import json
from importlib.util import find_spec
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from sorting.devices import load_config
from sorting.servo import PickCancelled
from sorting.tracking import Track
from sorting.vision import RGBDFrame, WristPose

TEMPLATE = Path(__file__).resolve().parents[1] / "config.example.json"


@unittest.skipUnless(find_spec("numpy"), "requires numpy")
class SiteTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        from sorting.station import SiteStation, SiteIO

        self.Site = SiteStation
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "site.json"
        (self.path.parent / "stub.pt").write_bytes(b"mock model")
        cfg = load_config(TEMPLATE)
        eye = np.eye(4).tolist()
        cfg["robot"].update(tool_number=1, user_number=0)
        cfg["gripper"].update(
            model="fixture", T_flange_tcp=eye, opening_mm=90, payload_kg=1, feedback_verified=True
        )
        cfg["conveyor"].update(
            pin_profile="run_py",
            wiring_verified=True,
            standstill_verified=True,
            length_mm=800,
            width_mm=250,
            ir_spacing_mm=600,
            measured_speed_mm_s=30,
            T_base_belt=eye,
        )
        cfg["vision"].update(
            weights="stub.pt",
            depth_unit="m",
            identity_verified=True,
            camera_matrix=[[320, 0, 320], [0, 320, 180], [0, 0, 1]],
            T_flange_camera=eye,
            max_pose_skew_s=0.005,
            rgb_depth_registered=True,
            clock_sync_verified=True,
        )
        home = [0, 0, 150, 180, 0, 0]
        cfg["calibration"].update(
            validated=True,
            home_pose_mm_deg=home,
            grasp_tcp_offset_mm=[0, 0, 0],
            belt_workspace_mm=[[-100, -300, 10], [100, 300, 110]],
            gripper_close_s=0.08,
            controller_watchdog_verified=True,
            recovery_verified=True,
            route_verified=True,
        )
        cfg["motion"].update(
            approach_vector=[0, 0, 1],
            clearance_mm=50,
            tcp_workspace_mm=[[-500, -500, 0], [500, 500, 250]],
            approach_s=0.2,
            descend_s=0.2,
            lift_s=0.2,
            transfer_s=0.8,
            release_s=0.08,
            max_tcp_speed_mm_s=500,
            max_late_s=0.02,
            command_lead_s=0.008,
            max_belt_age_s=0.1,
            feedback_age_s=0.04,
            side_margin_mm=20,
            end_margin_mm=40,
            home_tolerance_mm=2,
        )
        for label, x in (("apple", 200), ("orange", -200)):
            above = [x, 0, 150, 180, 0, 0]
            box = [x, 0, 100, 180, 0, 0]
            cfg["calibration"][label + "_box_pose_mm_deg"] = box
            cfg["motion"][label + "_route"] = dict(
                waypoints=[above, box, above, home], release_index=1
            )
        self.path.write_text(json.dumps(cfg))
        self.now = 1.0
        self.color = np.zeros((360, 640, 3), np.uint8)
        self.depth = np.full((360, 640), 0.1)
        self.detector = Mock()
        self.detector.detect_pixels.return_value = [
            dict(label="apple", u=320, v=180, confidence=0.9)
        ]
        arm = Mock(period=0.008)
        arm.pose.return_value = home
        self.io = SiteIO(
            arm,
            lambda t: WristPose(t, eye),
            Mock(return_value=True),
            self.feedback,
            Mock(side_effect=lambda label: (self.now, True)),
            Mock(return_value=True),
            Mock(),
        )
        self.site = self.Site(self.path, self.io, self.detector, clock=self)
        for _ in range(5):
            self.sleep(0.04)

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt
        self.site.belt(
            dict(mode="forward", direction=1, epoch=1, front=False, rear=False), self.now
        )
        self.site.frame(RGBDFrame(self.color, self.depth, self.now, self.now), 1)

    def feedback(self):
        close = self.io.jaw.call_args.args[0]
        return self.now, dict(
            enabled=True,
            dropped=False,
            activation=3,
            fault=0,
            object_state=2 if close else 3,
            position=140 if close else 0,
        )

    def run_job(self):
        from concurrent.futures import Future

        def submit(fn, value):
            job = Future()
            job.set_result(fn(value))
            return job

        with patch("sorting.servo.ThreadPoolExecutor") as pool:
            pool.return_value.submit.side_effect = submit
            return self.site.run_one()

    def test_closed_loop(self):
        self.assertEqual(self.run_job()["status"], "sorted")
        self.assertEqual(self.site.supervisor.counts, {"apple": 1, "orange": 0})
        self.io.permit.assert_called_with(1, 0)
        self.io.deposited.assert_called_once_with("apple")
        self.io.stop_all.assert_not_called()

    def test_fault_before_lift_cannot_proceed_to_box(self):
        from dataclasses import replace

        def fault():
            stamp, data = self.feedback()
            return stamp, data | {"fault": 4}

        self.site.io = replace(self.io, feedback=fault)
        with self.assertRaisesRegex(PickCancelled, "before lift"):
            self.run_job()
        self.io.jaw.assert_called_once_with(True)
        self.io.stop_all.assert_called_once()
        self.io.deposited.assert_not_called()

    def test_missing_external_permit(self):
        self.io.permit.return_value = False
        with self.assertRaises(PickCancelled):
            self.run_job()
        self.io.arm.servo_start.assert_not_called()
        self.io.stop_all.assert_called_once()

    def test_box_requires_independent_confirmation(self):
        self.io.deposited.side_effect = lambda label: (self.now, False)
        with self.assertRaises(PickCancelled):
            self.run_job()
        self.assertFalse(sum(self.site.supervisor.counts.values()))
        self.io.stop_all.assert_called_once()

    def test_precommand_feedback_and_wrong_home_rejected(self):
        with self.assertRaises(PickCancelled):
            self.site.sample((self.now, True), self.now)
        self.io.arm.pose.return_value = [5, 0, 150, 180, 0, 0]
        with self.assertRaises(PickCancelled):
            self.run_job()
        self.io.arm.servo_start.assert_not_called()

    def test_invalid_calibration_rejected_before_hardware_calls(self):
        self.io.arm.reset_mock()
        with self.assertRaises(ValueError):
            self.Site(TEMPLATE, self.io, self.detector)
        self.io.arm.pose.assert_not_called()
        cfg = load_config(self.path)
        cfg["motion"]["orange_route"] = cfg["motion"]["apple_route"]
        self.path.write_text(json.dumps(cfg))
        with self.assertRaises(ValueError):
            self.Site(self.path, self.io, self.detector)

    def test_forecast_outside_endpoint_margin(self):
        t = Track(1, "orange", 0, 250, self.now, 0.9, vy=35, hits=5, z=32)
        self.assertIsNone(self.site.planner.choose({1: t}, self.now, 1, (0, 0)))

    def test_fresh_belt_state_requires_valid_endpoint_snapshot(self):
        with self.assertRaises(ValueError):
            self.site.belt({"mode": "forward", "epoch": 1, "direction": 1}, self.now)
        self.assertEqual(self.run_job()["status"], "waiting_for_belt")
