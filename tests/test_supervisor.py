import unittest
from unittest.mock import Mock, patch

from sorting.servo import PickCancelled
from sorting.supervisor import SortSupervisor
from sorting.tracking import Detection, InterceptPlanner


class SupervisorTests(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.arm.pose.return_value = [500, 150, 100, 0, 0, 0]
        self.cycle = Mock()
        self.cycle.carrying = False
        self.cycle.execute.return_value = {"success": True, "label": "apple", "track_id": 1}
        self.factory = Mock(return_value=self.cycle)
        self.recover, self.stop = Mock(), Mock()
        routes = {label: ([[0]*6, [0]*6], 0) for label in ("apple", "orange")}
        self.supervisor = SortSupervisor(self.arm, InterceptPlanner(xmin=50, xmax=950),
                                         self.factory, routes, self.recover, self.stop)

    def prepare(self):
        self.supervisor.update_belt({"mode": "forward", "epoch": 1}, 9.99)
        for index in range(4):
            stamp = 9.88+index*0.03
            self.supervisor.update_detections([Detection("apple", 400, 150, stamp)], stamp, 1)

    def test_malformed_belt_update_invalidates_recent_motion(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            with self.assertRaises(ValueError):
                self.supervisor.update_belt({"mode": "invalid", "epoch": 1})
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_belt")
            self.assertFalse(self.supervisor.tracker.tracks)

    def test_direction_mismatch_invalidates_motion(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            with self.assertRaises(ValueError):
                self.supervisor.update_belt({"mode": "forward", "epoch": 1, "direction": -1})
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_belt")

    def test_success_counts_only_completed_cycle(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            result = self.supervisor.run_one()
        self.assertEqual(result["status"], "sorted")
        self.assertEqual(self.supervisor.counts, {"apple": 1, "orange": 0})
        self.cycle.close.assert_called_once()
        self.assertIsNone(self.supervisor.reserved_id)

    def test_fault_does_not_trigger_automatic_recovery_motion(self):
        def abort(*args):
            self.supervisor.update_belt({"mode": "estop", "epoch": 2}, 10)
            raise PickCancelled("belt stopped, faulted, or telemetry stale")
        self.cycle.execute.side_effect = abort
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            with self.assertRaises(PickCancelled):
                self.supervisor.run_one()
        self.recover.assert_not_called()
        self.stop.assert_called_once()
        self.assertTrue(self.supervisor.requires_recovery)

    def test_empty_jaw_reversal_uses_calibrated_recovery(self):
        def abort(*args):
            self.supervisor.update_belt({"mode": "reversing", "epoch": 2}, 10)
            raise PickCancelled("belt motion epoch changed")
        self.cycle.execute.side_effect = abort
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            result = self.supervisor.run_one()
        self.assertEqual(result["status"], "cancelled_and_retracted")
        self.recover.assert_called_once()
        self.stop.assert_not_called()
        self.assertEqual(self.supervisor.counts["apple"], 0)

    def test_old_tracks_do_not_cross_a_belt_epoch(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            self.supervisor.update_belt({"mode": "reverse", "epoch": 3}, 10)
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_target")
        self.factory.assert_not_called()

    def test_cycle_must_confirm_success_for_reserved_item(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            self.cycle.execute.return_value = {"success": False}
            with self.assertRaises(RuntimeError):
                self.supervisor.run_one()
        self.assertEqual(self.supervisor.counts["apple"], 0)
        self.stop.assert_called_once()

    def test_pose_read_failure_latches_recovery(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            self.arm.pose.side_effect = TimeoutError()
            with self.assertRaises(TimeoutError):
                self.supervisor.run_one()
        self.assertTrue(self.supervisor.requires_recovery)
        self.stop.assert_called_once()

    def test_epoch_change_during_pose_read_aborts_dispatch(self):
        def changed():
            self.supervisor.update_belt({"mode": "estop", "epoch": 2}, 10)
            return [500, 150, 100, 0, 0, 0]
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            self.arm.pose.side_effect = changed
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_belt")
        self.factory.assert_not_called()

    def test_pre_reversal_frame_is_discarded(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.supervisor.update_belt({"mode": "reverse", "epoch": 2}, 9.99)
            accepted = self.supervisor.update_detections(
                [Detection("apple", 400, 150, 9.95)], 9.95, 1)
        self.assertFalse(accepted)

    def test_cycle_factory_failure_clears_reservation_and_stops_system(self):
        self.factory.side_effect = ValueError("calibration missing")
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            with self.assertRaises(ValueError):
                self.supervisor.run_one()
        self.assertIsNone(self.supervisor.reserved_id)
        self.stop.assert_called_once()

    def test_update_belt_rejects_unknown_mode_and_missing_epoch(self):
        with self.assertRaises(ValueError):
            self.supervisor.update_belt({"mode": "unknown", "epoch": 1})
        with self.assertRaises(ValueError):
            self.supervisor.update_belt({"mode": "forward"})

    def test_run_one_waits_for_belt_and_for_a_target(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_belt")
            self.supervisor.update_belt({"mode": "forward", "epoch": 1}, 9.99)
            self.assertEqual(self.supervisor.run_one()["status"], "waiting_for_target")

    def test_stale_capture_is_discarded_even_when_epoch_matches(self):
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.supervisor.update_belt({"mode": "forward", "epoch": 1}, 9.99)
            accepted = self.supervisor.update_detections(
                [Detection("apple", 400, 150, 9.0)], 9.0, 1)
        self.assertFalse(accepted)

    def test_recovery_flag_blocks_further_dispatch(self):
        self.supervisor.requires_recovery = True
        with self.assertRaises(RuntimeError):
            self.supervisor.run_one()
        self.factory.assert_not_called()

    def test_possible_held_object_during_cancel_faults_system(self):
        """A carrying cycle must never be cleared by an empty-jaw retreat."""
        def abort(*args):
            self.supervisor.update_belt({"mode": "reversing", "epoch": 2}, 10)
            raise PickCancelled("belt motion epoch changed")

        self.cycle.execute.side_effect = abort
        self.cycle.carrying = True
        with patch("sorting.supervisor.time.monotonic", return_value=10):
            self.prepare()
            with self.assertRaises(PickCancelled):
                self.supervisor.run_one()
        self.recover.assert_not_called()
        self.stop.assert_called_once()
        self.assertTrue(self.supervisor.requires_recovery)


if __name__ == "__main__":
    unittest.main()
