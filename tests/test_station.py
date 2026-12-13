import unittest
from pathlib import Path
from importlib.util import find_spec
from unittest.mock import Mock

from sorting.devices import DeviceError, FairinoArm, jodell_hold_confirmed, load_config
from sorting.preflight import checks
from sorting.vision import WristPose, WristProjector, RGBDFrame
from sorting.tracking import Tracker, Detection


class FeedbackTests(unittest.TestCase):
    def test_fault_overrides_grip_state(self):
        feedback = dict(
            enabled=True, dropped=False, activation=3, fault=0, object_state=2, position=222
        )
        self.assertTrue(jodell_hold_confirmed(feedback))
        for changes in (
            {"fault": 4, "position": 239},
            {"dropped": True},
            {"fault": False},
            {"object_state": 3},
            {"position": 0},
            {"position": True},
        ):
            self.assertFalse(jodell_hold_confirmed(feedback | changes))
        self.assertFalse(jodell_hold_confirmed({"success": True}))

    def test_stop_rpc_error_disables_servo(self):
        rpc = Mock()
        rpc.StopMotion.return_value = 1
        arm = FairinoArm("offline", rpc=rpc)
        arm.servo_active = True
        with self.assertRaises(DeviceError):
            arm.stop()
        self.assertFalse(arm.servo_active)

    def test_first_frame_after_turn_has_no_cross_epoch_velocity(self):
        t = Tracker()
        for i in range(4):
            t.update([Detection("apple", 2 * i, 3 * i, i * 0.05)], i * 0.05, int(i == 3))
        self.assertEqual((t.tracks[1].vx, t.tracks[1].vy, t.tracks[1].hits), (0, 0, 1))


@unittest.skipUnless(find_spec("numpy"), "requires numpy")
class CalibrationTests(unittest.TestCase):
    def test_hand_eye_uses_exposure_clock_and_transform_order(self):
        import numpy as np

        pose = np.array([[0, -1, 0, 100], [1, 0, 0, 200], [0, 0, 1, 30], [0, 0, 0, 1]])
        offset = np.eye(4)
        offset[0, 3] = 10
        lookup = Mock(return_value=WristPose(42, pose))
        w = WristProjector(
            [[50, 0, 2], [0, 50, 2], [0, 0, 1]],
            offset,
            lookup,
            registered=True,
            max_pose_skew_s=0.01,
        )
        frame = RGBDFrame(np.zeros((5, 5, 3)), np.full((5, 5), 0.2), 5, 42)
        d = w.project(frame, [dict(label="apple", confidence=0.8, u=2, v=2)])[0]
        lookup.assert_called_once_with(42)
        self.assertEqual((d.x, d.y, d.z, d.stamp), (100, 210, 230, 5))
        lookup.return_value = WristPose(41, pose)
        with self.assertRaises(DeviceError):
            w.project(frame, [])

    def test_preflight_rejects_placeholders_and_reflection(self):
        root = Path(__file__).resolve().parents[1]
        cfg = load_config(root / "config.example.json")
        cfg["vision"]["T_flange_camera"] = [[-1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        cfg["conveyor"].update(length_mm=800, ir_spacing_mm=900)
        cfg["gripper"]["opening_mm"] = float("nan")
        cfg["calibration"].update(
            home_pose_mm_deg=[0] * 6, apple_box_pose_mm_deg=[10, 20, 30, 180, 0, 0]
        )
        cfg["vision"]["max_pose_skew_s"] = 0.3
        issues = checks(cfg, root)
        self.assertIn("calibration.apple_box_pose_mm_deg.orientation", issues)
        self.assertIn("vision.max_pose_skew_s<=max_frame_age_s", issues)
        for key in (
            "vision.T_flange_camera",
            "conveyor.ir_spacing_mm<=length_mm",
            "gripper.opening_mm",
            "calibration.validated",
            "robot.user_number",
        ):
            self.assertIn(key, issues)
