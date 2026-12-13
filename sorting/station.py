"""Shared interception geometry and an explicit, site-bound FR5 control entry.

Import and construction never initialize an SDK, network connection or drive.
The site supplies synchronized device callbacks and owns the independent stop.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import time
from typing import Callable

import numpy as np

from .devices import DeviceError, jodell_hold_confirmed, load_config
from .preflight import finite, vector
from .servo import CycleConfig, DynamicPickCycle, PickCancelled
from .supervisor import SortSupervisor
from .tracking import InterceptPlanner, PickPlan
from .vision import FruitDetector, WristProjector


class StationPlanner(InterceptPlanner):
    """Predict through closure, in belt coordinates, for a fixed-duration descent."""

    def __init__(self, cfg, base_belt, half_width, half_length):
        self.cfg = cfg
        self.inverse = np.linalg.inv(base_belt)
        self.half_width = half_width
        self.half_length = half_length
        super().__init__(max_age=cfg.max_frame_age_s, settle=cfg.approach_s + cfg.descend_s)

    def local(self, track, stamp):
        return (self.inverse @ [*track.predict(stamp), track.z, 1.0])[:3]

    def contained(self, track, stamp):
        x, y, z = self.local(track, stamp)
        return abs(x) < self.half_width and abs(y) < self.half_length and z > 0

    def choose(self, tracks, now, epoch, arm_xy):
        candidates = []
        at = now + self.settle + self.cfg.command_lead_s
        for track in tracks.values():
            if (
                not self.eligible(track, now)
                or not self.contained(track, now)
                or not self.contained(track, at + self.cfg.close_s)
            ):
                continue
            x, y = track.predict(at)
            _, y0, _ = self.local(track, now)
            vy = self.inverse[1, :2] @ [track.vx, track.vy]
            deadline = (
                (self.half_length - math.copysign(1.0, vy) * y0) / abs(vy)
                if abs(vy) > 0.1
                else math.inf
            )
            plan = PickPlan(track.id, track.label, x, y, at, epoch, track.z)
            candidates.append((deadline, math.dist((x, y), arm_xy), track.id, plan))
        return min(candidates)[-1] if candidates else None


@dataclass(frozen=True)
class SiteIO:
    """Adapters are injected by the integrator, never imported from config."""

    arm: object
    pose_at: Callable  # source timestamp -> WristPose, flange, not TCP
    jaw: Callable  # bool -> explicit command acknowledgement
    feedback: Callable  # latest (local monotonic timestamp, RG state dict)
    deposited: Callable  # label -> (timestamp, confirmed by an independent sensor)
    permit: Callable  # (expected tool, user) -> current external interlock and matching controller state
    stop_all: Callable  # must handle both drives, even on partial failure


def profile(cfg):
    """Build fixed-orientation routes. All legs must be measured at this station."""
    c, b, v = cfg["calibration"], cfg["conveyor"], cfg["vision"]
    motion = cfg["motion"]
    home = c["home_pose_mm_deg"]
    lo, hi = motion["tcp_workspace_mm"]
    cycle = CycleConfig(
        tuple(home[3:]),
        tuple(c["grasp_tcp_offset_mm"]),
        tuple(motion["approach_vector"]),
        motion["clearance_mm"],
        tuple(lo),
        tuple(hi),
        close_s=c["gripper_close_s"],
        max_frame_age_s=v["max_frame_age_s"],
        **{
            k: motion[k]
            for k in (
                "approach_s",
                "descend_s",
                "lift_s",
                "transfer_s",
                "release_s",
                "max_tcp_speed_mm_s",
                "max_late_s",
                "command_lead_s",
                "max_belt_age_s",
            )
        },
    )
    routes = {}
    for label in ("apple", "orange"):
        route = motion[label + "_route"]
        points = route["waypoints"]
        release = route["release_index"]
        if (
            not isinstance(points, list)
            or type(release) is not int
            or not 0 < release < len(points) - 1
        ):
            raise ValueError("missing approach, release or retreat")
        if points[release] != c[label + "_box_pose_mm_deg"] or points[-1] != home:
            raise ValueError("route does not visit its calibrated box and home")
        for p in [home, *points]:
            if not vector(p, 6) or any(not a <= x <= z for a, x, z in zip(lo, p, hi)):
                raise ValueError("invalid route or workspace")
            if any(abs((a - b + 180) % 360 - 180) > 0.1 for a, b in zip(p[3:], home[3:])):
                raise ValueError("route requires wrist rotation")
        if any(
            1.5 * math.dist(a[:3], z[:3]) > cycle.transfer_s * cycle.max_tcp_speed_mm_s
            for a, z in zip(points, points[1:])
        ):
            raise ValueError("calibrated leg exceeds speed limit")
        routes[label] = ([list(p) for p in points], release)
    planner = StationPlanner(
        cycle,
        b["T_base_belt"],
        b["width_mm"] / 2 - motion["side_margin_mm"],
        b["ir_spacing_mm"] / 2 - motion["end_margin_mm"],
    )
    return cycle, planner, routes


class SiteStation:
    """One robot worker, independent camera/belt updates. Does not start the belt."""

    def __init__(self, path, io: SiteIO, detector=None, *, clock=time):
        from .preflight import checks

        path = Path(path)
        cfg = load_config(path)
        issues = checks(cfg, path.parent)
        if issues:
            raise ValueError("incomplete station: " + ", ".join(issues))
        if not math.isclose(io.arm.period, cfg["robot"]["servo_period_s"], abs_tol=1e-9):
            raise ValueError("servo period differs from controller profile")
        self.cfg, self.planner, routes = profile(cfg)
        self.clock, self.io = clock, io
        self.detector = (
            detector
            if detector is not None
            else FruitDetector(path.parent / cfg["vision"]["weights"])
        )
        self.tool = cfg["robot"]["tool_number"]
        self.user = cfg["robot"]["user_number"]
        self.home = cfg["calibration"]["home_pose_mm_deg"]
        self.bounds = cfg["calibration"]["belt_workspace_mm"]
        self.limits = cfg["motion"]
        v = cfg["vision"]
        self.resolution = tuple(v["resolution_px"])
        self.projector = WristProjector(
            v["camera_matrix"],
            v["T_flange_camera"],
            io.pose_at,
            registered=v["rgb_depth_registered"],
            max_pose_skew_s=v["max_pose_skew_s"],
        )
        self.supervisor = SortSupervisor(
            io.arm,
            self.planner,
            self.make_cycle,
            routes,
            self.halt_on_reversal,
            io.stop_all,
            clock=clock,
        )

    @staticmethod
    def halt_on_reversal():
        raise PickCancelled("manual recovery required after reversal")

    def belt(self, status, received_at):
        if (
            not isinstance(status, dict)
            or "direction" not in status
            or type(status.get("front")) is not bool
            or type(status.get("rear")) is not bool
            or (status["front"] and status["rear"])
        ):
            status = {}  # Invalidate the previous snapshot instead of retaining motion.
        self.supervisor.update_belt(status, received_at)

    def frame(self, frame, exposure_epoch):
        if (
            frame.depth_m.shape != self.resolution[::-1]
            or frame.color.shape[:2] != frame.depth_m.shape
        ):
            raise DeviceError("unexpected camera resolution")
        observations = self.projector.project(frame, self.detector.detect_pixels(frame))
        lo, hi = self.bounds
        visible = [
            d for d in observations if all(a <= x <= b for a, x, b in zip(lo, (d.x, d.y, d.z), hi))
        ]
        return self.supervisor.update_detections(visible, frame.stamp, exposure_epoch)

    def sample(self, record, after):
        stamp, value = record
        if (
            not finite(stamp)
            or not after < stamp <= self.clock.monotonic() <= stamp + self.limits["feedback_age_s"]
        ):
            raise PickCancelled("stale or uncorrelated device feedback")
        return value

    def make_cycle(self, label, snapshot):
        def guard():
            if self.io.permit(self.tool, self.user) is not True:
                raise PickCancelled("site interlock unavailable")
            state = snapshot()
            track = state.track
            if (
                track is not None
                and state.epoch == epoch
                and cycle.stage in ("idle", "approach", "descend", "close")
            ):
                now = self.clock.monotonic()
                horizon = self.cfg.command_lead_s + self.cfg.close_s
                if not self.planner.contained(track, now) or not self.planner.contained(
                    track, now + horizon
                ):
                    raise PickCancelled("target outside belt margins")
            return state

        if self.io.permit(self.tool, self.user) is not True:
            raise PickCancelled("site interlock unavailable")
        current = self.io.arm.pose()
        if math.dist(current[:3], self.home[:3]) > self.limits["home_tolerance_mm"]:
            raise PickCancelled("not at validated home")
        epoch = snapshot().epoch
        issued = math.inf

        def jaw(close):
            nonlocal issued
            if self.io.jaw(close) is not True:
                raise PickCancelled("jaw acknowledgement unavailable")
            issued = self.clock.monotonic()
            return True

        def held():
            nonlocal issued
            record = self.io.feedback()
            result = jodell_hold_confirmed(self.sample(record, issued))
            issued = record[0]
            return result

        def released():
            state = self.sample(self.io.feedback(), issued)
            return (
                state.get("enabled") is True
                and state.get("dropped") is False
                and type(state.get("fault")) is int
                and state["fault"] == 0
                and state.get("activation") == 3
                and state.get("object_state") == 3
                and type(state.get("position")) is int
                and state["position"] == 0
                and self.sample(self.io.deposited(label), issued) is True
            )

        cycle = DynamicPickCycle(
            self.io.arm, jaw, guard, self.cfg, held, released, clock=self.clock, verify_close=held
        )

        return cycle

    def run_one(self):
        """Explicit actuation boundary. Call only from the installed site's robot worker."""
        return self.supervisor.run_one()
