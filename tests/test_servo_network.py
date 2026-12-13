from concurrent.futures import Future
from dataclasses import replace
import queue
import threading
import time
import unittest
from unittest.mock import Mock, patch

from sorting.devices import ConveyorClient, DeviceError
from sorting.gpio_server import serve
from sorting.servo import CycleConfig, DynamicPickCycle, PickCancelled, Snapshot
from sorting.tracking import Track


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def sleep(self, seconds):
        self.now += max(0.0, seconds)


class ImmediateExecutor:
    def submit(self, function, *args):
        future = Future()
        try:
            future.set_result(function(*args))
        except Exception as exc:
            future.set_exception(exc)
        return future

    def shutdown(self, **kwargs):
        pass


class ServoCycleTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.arm = Mock()
        self.arm.period = 0.008
        self.arm.pose.return_value = [400, 150, 110, 0, 0, 0]
        self.jaw = Mock()
        self.grip, self.release = Mock(return_value=True), Mock(return_value=True)
        self.reverse_at = 100
        self.config = CycleConfig((0, 0, 0), (0, 0, 0), (0, 0, 1), 10,
                                  (0, 0, 0), (1000, 1000, 1000),
                                  approach_s=0.05, descend_s=0.05, close_s=0.05,
                                  lift_s=0.05, transfer_s=0.05, release_s=0.05,
                                  max_tcp_speed_mm_s=1000)

        def snapshot():
            now = self.clock.now
            epoch = 1 if now < self.reverse_at else 2
            track = Track(1, "apple", 400+20*now, 150, now, 0.99,
                          vx=20, hits=10, z=100)
            return Snapshot(epoch, "forward", now, track)

        self.cycle = DynamicPickCycle(self.arm, self.jaw, snapshot,
                                      self.config, self.grip, self.release)
        self.cycle.pool.shutdown()
        self.cycle.pool = ImmediateExecutor()
        self.waypoints = [[420, 160, 120, 0, 0, 0], [422, 160, 120, 0, 0, 0]]

    def run_cycle(self):
        with patch("sorting.servo.time.monotonic", side_effect=lambda: self.clock.now), \
             patch("sorting.servo.time.sleep", side_effect=self.clock.sleep):
            return self.cycle.execute(1, "apple", 1, self.waypoints, 0)

    def test_full_cycle_follows_motion_confirms_grip_and_releases(self):
        result = self.run_cycle()
        self.assertTrue(result["success"])
        self.assertEqual(self.jaw.call_args_list[0].args, (True,))
        self.assertEqual(self.jaw.call_args_list[1].args, (False,))
        self.assertEqual(self.grip.call_count, 2)
        self.release.assert_called_once()
        self.arm.servo_end.assert_called_once()
        self.arm.stop.assert_not_called()
        self.assertFalse(self.cycle.carrying)

    def test_reversal_before_close_stops_without_jaw_command(self):
        self.reverse_at = 0.03
        with self.assertRaises(PickCancelled):
            self.run_cycle()
        self.arm.stop.assert_called_once()
        self.jaw.assert_not_called()

    def test_expired_jaw_job_cannot_close_after_stop(self):
        class Queued(ImmediateExecutor):
            def submit(self, function, *args):
                self.job = lambda: function(*args)
                return Future()
        pool = Queued()
        self.cycle.pool = pool
        with self.assertRaises(PickCancelled):
            self.run_cycle()
        with self.assertRaises(PickCancelled):
            pool.job()
        self.jaw.assert_not_called()

    def test_delayed_success_cannot_count_after_fault(self):
        def end():
            self.reverse_at = -1
            self.cycle.snapshot = lambda: Snapshot(3, "estop", self.clock.now, None)
        self.arm.servo_end.side_effect = end
        with self.assertRaises(PickCancelled):
            self.run_cycle()

    def test_unconfirmed_grip_never_releases_over_a_box(self):
        self.grip.return_value = False
        with self.assertRaises(PickCancelled):
            self.run_cycle()
        self.arm.stop.assert_called_once()
        self.assertEqual(len(self.jaw.call_args_list), 1)
        self.assertEqual(self.jaw.call_args.args, (True,))
        self.assertTrue(self.cycle.carrying)

    def test_invalid_return_path_fails_before_start(self):
        self.waypoints[-1][0] = 1100
        with self.assertRaises((ValueError, PickCancelled)):
            self.run_cycle()
        self.arm.servo_start.assert_not_called()
        self.jaw.assert_not_called()

    def test_equivalent_angles_do_not_interpolate_a_full_turn(self):
        self.waypoints[0][3] = 360.0
        self.run_cycle()
        self.assertTrue(all(abs(call.args[0][3]) < 0.1 for call in self.arm.servo.call_args_list))

    def test_nonboolean_grasp_response_is_not_confirmation(self):
        self.grip.return_value = {"success": False}
        with self.assertRaises(PickCancelled):
            self.run_cycle()
        self.assertEqual(self.jaw.call_count, 1)

    def test_step_limit_stops_before_excessive_setpoint(self):
        # Leave the fixed route feasible so this exercises the live step guard.
        self.waypoints[1] = self.waypoints[0].copy()
        self.cycle.cfg = replace(self.config, max_tcp_speed_mm_s=0.01)
        with self.assertRaises(PickCancelled):
            self.run_cycle()
        self.arm.stop.assert_called_once()


class FakeGPIO:
    BOARD, IN, OUT, PUD_UP, HIGH, LOW = 1, 2, 3, 4, 1, 0

    def __init__(self):
        self.values = {26: 0}
        self.history = []
        self.cleaned_up = False

    def setmode(self, mode):
        pass

    def setup(self, pins, mode, **kwargs):
        for pin in pins:
            self.values.setdefault(pin, kwargs.get("initial", 1))

    def input(self, pin):
        return self.values[pin]

    def output(self, pins, values):
        if isinstance(pins, int):
            pins, values = [pins], [values]
        self.values.update(zip(pins, values))
        self.history.append((self.values.get(23, 0), self.values.get(24, 0)))

    def cleanup(self):
        self.cleaned_up = True


class NetworkIntegrationTests(unittest.TestCase):
    def test_python_client_service_sensor_reverse_heartbeat_and_cleanup(self):
        gpio = FakeGPIO()
        stop = threading.Event()
        ready = queue.Queue()
        failures = []

        def target():
            try:
                serve("127.0.0.1", 0, "test_server_py", dead_time=0.08,
                      heartbeat_timeout=0.2, gpio=gpio, stop_event=stop,
                      ready=ready.put)
            except BaseException as exc:
                failures.append(exc)

        thread = threading.Thread(target=target, daemon=True)
        thread.start()
        host, port = ready.get(timeout=2)
        try:
            with ConveyorClient(host, port) as client:
                time.sleep(0.12)  # Input qualification, with no physical hardware.
                self.assertEqual(client.request("start", direction=1)["direction"], 1)
                gpio.values[38] = 0
                deadline = time.monotonic()+1.0
                saw_interlock = False
                while time.monotonic() < deadline:
                    state = client.request("status")
                    saw_interlock |= state["mode"] == "reversing"
                    if state["direction"] == -1:
                        break
                    time.sleep(0.02)
                self.assertTrue(saw_interlock)
                self.assertEqual(state["direction"], -1)
                time.sleep(0.27)  # Deliberately stop lease renewal.
                state = client.request("status")
                self.assertEqual(state["mode"], "stopped")
                self.assertEqual(state["reason"], "controller heartbeat lost")
                with self.assertRaisesRegex(DeviceError, "expired lease"):
                    client.request("start", direction=-1)
                self.assertEqual(client.request("status")["direction"], 0)
        finally:
            stop.set()
            thread.join(timeout=2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(failures, [])
        self.assertTrue(gpio.cleaned_up)
        self.assertEqual((gpio.values[23], gpio.values[24]), (0, 0))
        self.assertNotIn((1, 1), gpio.history)


if __name__ == "__main__":
    unittest.main()
