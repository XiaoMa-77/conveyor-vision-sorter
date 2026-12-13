"""Use loopback and recorded schemas only."""

import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from unittest.mock import patch

from sorting.commissioning import ReadOnlyHTTP, STATUS, belt_issues, board_issues, probe
from sorting.devices import DeviceError

OFF = dict(
    ok=True,
    simulation=False,
    watchdog_tripped=False,
    register4096=0,
    front=0,
    rear=0,
    forward=0,
    reverse=0,
)


class CommissioningTests(unittest.TestCase):
    def test_passive_paths_and_redirect(self):
        calls = []

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                calls.append(self.path)
                if self.path == STATUS:
                    self.send_response(200)
                    self.end_headers()
                    self.wfile.write(json.dumps(OFF).encode())
                else:
                    self.send_response(302)
                    self.send_header("Location", "/hw/inputs")
                    self.end_headers()

        with HTTPServer(("127.0.0.1", 0), Handler) as server:
            thread = threading.Thread(
                target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True
            )
            thread.start()
            try:
                url = "http://127.0.0.1:" + str(server.server_port)
                cfg = {"conveyor": {"bridge_url": url}, "robot": {"http_url": url}}
                self.assertEqual(probe(cfg, ["belt", "pose"]), ["pose.unavailable_or_invalid"])
                with self.assertRaises(DeviceError):
                    ReadOnlyHTTP(url, ("/hw/inputs",)).request("/hw/inputs")
                self.assertEqual(calls, [STATUS, "/get_tcp_pose"])
            finally:
                server.shutdown()
                thread.join(1)

    def test_invalid_feedback_is_never_zero(self):
        self.assertFalse(belt_issues(OFF))
        for delta in (
            {"simulation": True},
            {"watchdog_tripped": True},
            {"front": 1},
            {"rear": 1},
            {"forward": 1},
            {"register4096": 55},
            {"forward": False},
            {"reverse": None},
        ):
            self.assertTrue(belt_issues(OFF | delta))

    def test_historical_motion_done_needs_clean_controller_feedback(self):
        events = {
            "transport": {"serial_opened": False, "motion_started": False},
            "actual_tcp_mm_deg": [0] * 6,
            "controller_error": [0, 0, 0],
            "motion_done": [0, 1],
        }

        def check():
            return board_issues(
                dict(
                    action="status",
                    ok=True,
                    events=[{"stage": k, "data": v} for k, v in events.items()],
                )
            )

        self.assertFalse(check())
        events["motion_done"] = [0, True]
        events["controller_error"] = [0, 0, 1]
        self.assertEqual(set(check()), {"arm.controller_error", "arm.motion_done"})

    def test_templates_never_open_a_connection(self):
        cfg = {"robot": {"http_url": "http://ROBOT_HOST:1234"}, "conveyor": {"bridge_url": None}}
        with patch("http.client.HTTPConnection") as connection:
            self.assertEqual(len(probe(cfg, ["belt", "pose", "camera"])), 3)
            connection.assert_not_called()
