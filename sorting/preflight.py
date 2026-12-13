"""Offline FR5 calibration inventory. Never contacts devices or authorizes motion."""

import argparse
import json
import math
from pathlib import Path

from .devices import load_config
from .gpio_server import PIN_PROFILES
from .vision import Projector


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def vector(x, n):
    return isinstance(x, list) and len(x) == n and all(finite(v) for v in x)


def checks(cfg, root):
    errors = []

    def section(name):
        obj = cfg.get(name)
        return obj if isinstance(obj, dict) else {}

    robot, cam, jaw, belt, cal = map(
        section, ("robot", "vision", "gripper", "conveyor", "calibration")
    )

    def require(ok, field):
        if not ok:
            errors.append(field)

    def positive(name, obj, *fields):
        for key in fields:
            x = obj.get(key)
            require(finite(x) and x > 0, name + "." + key)

    def verified(name, obj, *fields):
        for key in fields:
            require(obj.get(key) is True, name + "." + key)

    def matrix(section, obj, key):
        mat = obj.get(key)
        if not isinstance(mat, list) or len(mat) != 4 or not all(vector(row, 4) for row in mat):
            errors.append(section + "." + key)
            return
        try:
            Projector([[1, 0, 0], [0, 1, 0], [0, 0, 1]], mat, registered=True)
        except ValueError:
            errors.append(section + "." + key)

    require(robot.get("model") == "FR5", "robot.model")
    for name in ("tool_number", "user_number"):
        require(type(robot.get(name)) is int and robot[name] >= 0, "robot." + name)
    positive("robot", robot, "servo_period_s")
    require(jaw.get("brand") == "JODELL" and jaw.get("type") == "parallel", "gripper.type")
    require(isinstance(jaw.get("model"), str) and jaw["model"].strip(), "gripper.model")
    positive("gripper", jaw, "opening_mm", "payload_kg")
    verified("gripper", jaw, "feedback_verified")
    matrix("gripper", jaw, "T_flange_tcp")

    require(
        cam.get("camera_mount") == "wrist" and cam.get("T_base_camera") is None,
        "vision.camera_mount",
    )
    require(cam.get("camera_model") == "Orbbec DaBai DCW", "vision.camera_model")
    require(cam.get("depth_unit") in ("m", "mm"), "vision.depth_unit")
    require(cam.get("resolution_px") == [640, 360], "vision.resolution_px")
    verified("vision", cam, "rgb_depth_registered", "identity_verified", "clock_sync_verified")
    positive("vision", cam, "max_frame_age_s", "max_pose_skew_s", "max_rgb_depth_skew_s")
    for key in ("max_pose_skew_s", "max_rgb_depth_skew_s"):
        if finite(cam.get(key)) and finite(cam.get("max_frame_age_s")):
            require(cam[key] <= cam["max_frame_age_s"], "vision." + key + "<=max_frame_age_s")
    matrix("vision", cam, "T_flange_camera")
    K = cam.get("camera_matrix")
    try:
        if (
            not isinstance(K, list)
            or len(K) != 3
            or not all(vector(row, 3) for row in K)
            or not 0 <= K[0][2] < 640
            or not 0 <= K[1][2] < 360
        ):
            raise ValueError
        Projector(K, [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], registered=True)
    except ValueError:
        errors.append("vision.camera_matrix")
    weights = cam.get("weights")
    require(
        isinstance(weights, str)
        and (root / weights).is_file()
        and (root / weights).stat().st_size > 0,
        "vision.weights",
    )
    require(
        belt.get("controller") == "raspberry_pi_gpio"
        and belt.get("endpoint_inputs") == "dual_active_low",
        "conveyor.controller",
    )
    require(belt.get("pin_profile") in tuple(PIN_PROFILES), "conveyor.pin_profile")
    verified("conveyor", belt, "wiring_verified", "standstill_verified")
    positive(
        "conveyor",
        belt,
        "length_mm",
        "width_mm",
        "ir_spacing_mm",
        "measured_speed_mm_s",
        "debounce_s",
        "heartbeat_timeout_s",
        "reverse_dead_time_s",
    )
    if finite(belt.get("length_mm")) and finite(belt.get("ir_spacing_mm")):
        require(belt["ir_spacing_mm"] <= belt["length_mm"], "conveyor.ir_spacing_mm<=length_mm")
    matrix("conveyor", belt, "T_base_belt")
    verified(
        "calibration",
        cal,
        "validated",
        "controller_watchdog_verified",
        "recovery_verified",
        "route_verified",
    )
    positive("calibration", cal, "gripper_close_s")
    require(vector(cal.get("grasp_tcp_offset_mm"), 3), "calibration.grasp_tcp_offset_mm")
    bounds = cal.get("belt_workspace_mm")
    require(
        isinstance(bounds, list)
        and len(bounds) == 2
        and all(vector(row, 3) for row in bounds)
        and all(a < b for a, b in zip(*bounds)),
        "calibration.belt_workspace_mm",
    )
    poses = []
    for name in ("home", "apple_box", "orange_box"):
        key = name + "_pose_mm_deg"
        pose = cal.get(key)
        require(vector(pose, 6), "calibration." + key)
        if vector(pose, 6):
            require(pose[:3] not in poses, "calibration." + key + ".distinct")
            poses.append(pose[:3])
    home = cal.get("home_pose_mm_deg")
    if vector(home, 6):
        for key in ("apple_box_pose_mm_deg", "orange_box_pose_mm_deg"):
            target = cal.get(key)
            if vector(target, 6):
                require(
                    all(
                        abs((a - b + 180) % 360 - 180) <= 0.1 for a, b in zip(home[3:], target[3:])
                    ),
                    "calibration." + key + ".orientation",
                )
    motion = section("motion")
    positive(
        "motion",
        motion,
        "clearance_mm",
        "approach_s",
        "descend_s",
        "lift_s",
        "transfer_s",
        "release_s",
        "max_tcp_speed_mm_s",
        "max_late_s",
        "max_belt_age_s",
        "feedback_age_s",
        "side_margin_mm",
        "end_margin_mm",
        "home_tolerance_mm",
    )
    for key, span in (("side_margin_mm", "width_mm"), ("end_margin_mm", "ir_spacing_mm")):
        if finite(motion.get(key)) and finite(belt.get(span)):
            require(2 * motion[key] < belt[span], "motion." + key + ".range")
    direction = motion.get("approach_vector")
    require(
        vector(direction, 3) and math.isclose(math.hypot(*direction), 1.0, abs_tol=1e-4),
        "motion.approach_vector",
    )
    require(
        finite(motion.get("command_lead_s"))
        and finite(cam.get("max_frame_age_s"))
        and 0 <= motion["command_lead_s"] <= cam["max_frame_age_s"],
        "motion.command_lead_s",
    )
    workspace = motion.get("tcp_workspace_mm")
    require(
        isinstance(workspace, list)
        and len(workspace) == 2
        and all(vector(row, 3) for row in workspace)
        and all(a < b for a, b in zip(*workspace)),
        "motion.tcp_workspace_mm",
    )
    for name in ("apple_route", "orange_route"):
        route = motion.get(name)
        require(
            isinstance(route, dict)
            and isinstance(route.get("waypoints"), list)
            and type(route.get("release_index")) is int,
            "motion." + name,
        )
    if not errors:
        from .station import profile

        try:
            profile(cfg)
        except (TypeError, ValueError, KeyError, IndexError):
            errors.append("motion.routes_or_geometry")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config.json"))
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        errors = checks(cfg, args.config.parent) if isinstance(cfg, dict) else ["config"]
    except (OSError, ValueError, OverflowError):
        errors = ["unreadable or invalid configuration"]
    print(
        json.dumps(
            dict(
                scope="offline calibration inventory only", motion_authorized=False, issues=errors
            ),
            indent=2,
        )
    )
    return 2 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
