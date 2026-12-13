"""Passive checks for saved board records or explicitly selected HTTP services.

No GPIO initialization, SDK connection, lease renewal, redirect or motion API.
"""

import argparse
import http.client
import json
from pathlib import Path
from urllib.parse import urlsplit

from .devices import DeviceError, load_config, validate_pose
from .vision import HTTPImageSource

STATUS = "/hw/status"
POSE = "/get_tcp_pose"
IMAGE = "/ros/image/get?include_color=true&include_depth=true"


class ReadOnlyHTTP:
    def __init__(self, url, paths):
        if not isinstance(url, str):
            raise ValueError("missing service URL")
        origin = urlsplit(url)
        if (
            origin.scheme not in ("http", "https")
            or not origin.hostname
            or origin.username is not None
            or origin.path not in ("", "/")
            or origin.query
            or origin.fragment
            or "_" in origin.hostname
        ):
            raise ValueError("expected service origin")
        self.origin = origin
        self.paths = paths

    def request(self, path):
        if path not in self.paths or path not in (STATUS, POSE, IMAGE):
            raise DeviceError("operation is not passive")
        cls = (
            http.client.HTTPSConnection
            if self.origin.scheme == "https"
            else http.client.HTTPConnection
        )
        connection = cls(self.origin.hostname, self.origin.port, timeout=2)
        try:
            connection.request("GET", path)
            response = connection.getresponse()
            if response.status != 200:
                raise DeviceError("unexpected response")
            limit = 16 * 1024 * 1024 if path == IMAGE else 65536
            raw = response.read(limit + 1)
            if len(raw) > limit:
                raise DeviceError("response too large")
            data = json.loads(raw)
            if not isinstance(data, dict) or data.get("success", True) is not True:
                raise DeviceError("invalid response")
            return data
        finally:
            connection.close()


def belt_issues(snapshot):
    # GET /hw/inputs touches the drive watchdog. /hw/status is cached.
    if (
        not isinstance(snapshot, dict)
        or snapshot.get("ok") is not True
        or snapshot.get("simulation") is not False
    ):
        return ["belt.real_snapshot_unavailable"]
    flags = ("front", "rear", "forward", "reverse")
    if any(type(snapshot.get(k)) is not int or snapshot[k] not in (0, 1) for k in flags):
        return ["belt.invalid_gpio"]
    issues = []
    if snapshot.get("watchdog_tripped") is not False:
        issues.append("belt.watchdog")
    if (
        snapshot["forward"]
        or snapshot["reverse"]
        or type(snapshot.get("register4096")) is not int
        or snapshot["register4096"] != 0
    ):
        issues.append("belt.drive_not_confirmed_off")
    for side in ("front", "rear"):
        if snapshot[side]:
            issues.append("belt.cached_" + side + "_blocked")
    return issues


def board_issues(arm):
    if not isinstance(arm, dict) or arm.get("ok") is not True or arm.get("action") != "status":
        return ["arm.status"]
    events = arm.get("events")
    if not isinstance(events, list):
        return ["arm.events"]
    fields = {}
    for entry in events:
        if (
            not isinstance(entry, dict)
            or not isinstance(entry.get("stage"), str)
            or entry["stage"] in fields
        ):
            return ["arm.events"]
        fields[entry["stage"]] = entry.get("data")
    problems = []
    transport = fields.get("transport")
    if (
        not isinstance(transport, dict)
        or transport.get("motion_started") is not False
        or transport.get("serial_opened") is not False
    ):
        problems.append("arm.transport")
    for k, expected in (("motion_done", [0, 1]), ("controller_error", [0, 0, 0])):
        if fields.get(k) != expected or not all(type(n) is int for n in fields[k]):
            problems.append("arm." + k)
    pose = fields.get("actual_tcp_mm_deg")
    try:
        if not isinstance(pose, list):
            raise ValueError
        validate_pose(pose)
    except ValueError:
        problems.append("arm.pose")
    return problems


def replay(directory):
    record = load_config(directory / "communication-check.json")
    snapshots = load_config(directory / "belt-board-readonly.json")
    if not isinstance(record, dict) or not isinstance(snapshots, list) or not snapshots:
        raise ValueError("invalid archive")
    issues = board_issues(record.get("arm"))
    if record.get("motionSent") is not False:
        issues.append("archive.not_read_only")
    for snapshot in snapshots:
        issues.extend(belt_issues(snapshot))
    return sorted(set(issues))


def probe(config, services):
    issues = []
    for service in services:
        try:
            if service == "belt":
                bridge = ReadOnlyHTTP(config["conveyor"]["bridge_url"], (STATUS,))
                issues.extend(belt_issues(bridge.request(STATUS)))
            elif service == "pose":
                robot = ReadOnlyHTTP(config["robot"]["http_url"], (POSE,))
                result = robot.request(POSE)
                if result.get("success") is not True:
                    raise DeviceError("missing success")
                pose = result["pose"]
                if isinstance(pose, dict):
                    pose = [pose[k] for k in ("x", "y", "z", "r", "p", "_y_")]
                if not isinstance(pose, list):
                    raise DeviceError("invalid pose")
                validate_pose(pose)
            elif service == "camera":
                import numpy as np

                camera = ReadOnlyHTTP(config["robot"]["http_url"], (IMAGE,))
                vc = config["vision"]
                frame = HTTPImageSource(
                    camera,
                    max_age=vc["max_frame_age_s"],
                    max_skew=vc["max_rgb_depth_skew_s"],
                    depth_unit=vc["depth_unit"],
                ).read()
                if (
                    frame is None
                    or frame.depth_m.shape != frame.color.shape[:2]
                    or list(frame.depth_m.shape[::-1]) != vc["resolution_px"]
                ):
                    raise DeviceError("unmatched RGB-D")
                valid = np.isfinite(frame.depth_m) & (frame.depth_m > 0.05) & (frame.depth_m < 5.0)
                if np.count_nonzero(valid) < 8:
                    issues.append("camera.insufficient_depth")
            else:
                raise ValueError("unknown service")
        except (
            DeviceError,
            OSError,
            http.client.HTTPException,
            ImportError,
            KeyError,
            TypeError,
            ValueError,
            OverflowError,
            AttributeError,
            IndexError,
        ):
            issues.append(service + ".unavailable_or_invalid")
    return issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--archive", type=Path)
    source.add_argument("--observe", nargs="+", choices=("belt", "pose", "camera"))
    parser.add_argument("--config", type=Path, default=Path("config.json"))
    args = parser.parse_args()
    try:
        issues = (
            replay(args.archive) if args.archive else probe(load_config(args.config), args.observe)
        )
    except (OSError, TypeError, ValueError, OverflowError):
        issues = ["invalid_input"]
    print(
        json.dumps(
            {
                "source": "historical" if args.archive else "passive_http",
                "services": args.observe or ["board", "belt"],
                "motion_authorized": False,
                "standstill_verified": False,
                "issues": issues,
            },
            indent=2,
        )
    )
    return 2 if issues else 0


if __name__ == "__main__":
    raise SystemExit(main())
