"""Robot-side Python dynamic follow/pick/place executor.

Call from a dedicated control worker. Vision and conveyor telemetry must run
independently; snapshot() must be fast and return a copied, consistent snapshot.
No HTTP move endpoint is used for dynamic following.
"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import threading
import time
from typing import Callable

from .devices import DeviceError, FairinoArm, validate_pose
from .tracking import Track


class PickCancelled(DeviceError):
    """Motion stopped. Caller must inspect grip state and perform recovery."""


@dataclass(frozen=True)
class Snapshot:
    epoch: int
    belt_mode: str
    belt_received_at: float
    track: Track | None


@dataclass(frozen=True)
class CycleConfig:
    orientation_deg: tuple[float, float, float]
    tcp_offset_mm: tuple[float, float, float]
    approach_vector: tuple[float, float, float]
    clearance_mm: float
    workspace_min: tuple[float, float, float]
    workspace_max: tuple[float, float, float]
    approach_s: float = 1.5
    descend_s: float = 0.6
    close_s: float = 0.4
    lift_s: float = 0.6
    transfer_s: float = 2.0
    release_s: float = 0.4
    max_frame_age_s: float = 0.15
    max_belt_age_s: float = 0.2
    max_tcp_speed_mm_s: float = 150.0
    max_late_s: float = 0.02
    command_lead_s: float = 0.016


class DynamicPickCycle:
    """One guarded cycle. Scheduling and recovery belong to the supervisor.

    verify_grip and verify_release must use physical/validated visual feedback;
    do not implement them as a constant True or a serial acknowledgement.
    Box waypoints include the approach, release, retreat and return poses.
    This executor requires matching orientations for all waypoints so it never
    interpolates unvalidated Euler rotations in a servo trajectory.
    """

    def __init__(self, arm: FairinoArm, jaw: Callable[[bool], None],
                 snapshot: Callable[[], Snapshot], config: CycleConfig,
                 verify_grip: Callable[[], bool], verify_release: Callable[[], bool],
                 *, clock=time, executor=None, verify_close=None):
        self.clock = clock
        self.arm, self.jaw, self.snapshot, self.cfg = arm, jaw, snapshot, config
        self.verify_grip, self.verify_release = verify_grip, verify_release
        self.epoch = -1
        self.last_pose: list[float] = []
        for vector in (config.orientation_deg, config.approach_vector, config.tcp_offset_mm,
                       config.workspace_min, config.workspace_max):
            if len(vector) != 3 or not all(math.isfinite(v) for v in vector):
                raise ValueError("calibration needs finite 3-vectors")
        if (not 0 <= config.command_lead_s <= config.max_frame_age_s
                or any(a >= b for a, b in zip(config.workspace_min, config.workspace_max))):
            raise ValueError("invalid command lead or workspace")
        self.verify_close = verify_close
        self._cancelled = threading.Event()
        self._jaw_pending = None
        self.stage = "idle"
        self.carrying = False
        if not math.isclose(math.sqrt(sum(v*v for v in config.approach_vector)), 1.0,
                            abs_tol=1e-4):
            raise ValueError("approach_vector must be calibrated and normalized")
        numeric = [getattr(config, name) for name in (
            "clearance_mm", "approach_s", "descend_s", "close_s", "lift_s",
            "transfer_s", "release_s", "max_frame_age_s", "max_belt_age_s",
            "max_tcp_speed_mm_s", "max_late_s")]
        if any(not math.isfinite(v) or v <= 0 for v in numeric):
            raise ValueError("cycle timing/limits must be finite and positive")

        self.pool = executor if executor is not None else ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="gripper")

    def _check(self, *, require_track: bool, allow_reversal: bool = False) -> Snapshot:
        context = self.snapshot()
        now = self.clock.monotonic()
        if (context.belt_mode not in ("forward", "reverse", "reversing")
                or not 0 <= now-context.belt_received_at <= self.cfg.max_belt_age_s):
            raise PickCancelled("belt stopped, faulted, or telemetry stale")
        if not allow_reversal and context.epoch != self.epoch:
            raise PickCancelled("belt motion epoch changed")
        if not allow_reversal and context.belt_mode == "reversing":
            raise PickCancelled("belt direction unstable")
        if require_track:
            track = context.track
            if (track is None or track.hits < 4 or not 0.7 <= track.confidence <= 1
                    or track.id != self.track_id or track.label != self.label
                    or not 0 <= now-track.stamp <= self.cfg.max_frame_age_s):
                raise PickCancelled("reserved target lost, replaced, or stale")
        return context

    def _submit_jaw(self, close: bool):
        # Verify on the worker as well: the queue may outlive the original check.
        deadline = self.clock.monotonic() + (self.cfg.close_s if close else self.cfg.release_s)
        def dispatch(value):
            self._check(require_track=value, allow_reversal=not value)
            if (self._cancelled.is_set() or self.clock.monotonic() >= deadline
                    or self.stage != ("close" if value else "release")):
                raise PickCancelled("jaw command expired before dispatch")
            return self.jaw(value)
        self._jaw_pending = self.pool.submit(dispatch, close)
        return self._jaw_pending

    def _fruit_pose(self, context: Snapshot, clearance: float) -> list[float]:
        track = context.track
        if track is None:
            raise PickCancelled("target missing")
        x, y = track.predict(self.clock.monotonic()+self.cfg.command_lead_s)
        xyz = [x, y, track.z]
        return [xyz[i]+self.cfg.tcp_offset_mm[i]+
                self.cfg.approach_vector[i]*clearance for i in range(3)] + list(self.cfg.orientation_deg)

    def _segment(self, seconds: float, target: Callable[[float, Snapshot], list[float]],
                 *, require_track: bool, allow_reversal: bool = False) -> None:
        start = self.clock.monotonic()
        due = start
        while True:
            now = self.clock.monotonic()
            if self._jaw_pending is not None and self._jaw_pending.done():
                if self._jaw_pending.result() is False:
                    raise PickCancelled("gripper command rejected")
                self._jaw_pending = None
            if self._cancelled.is_set():
                raise PickCancelled("cycle closed or cancelled")
            if now-due > self.cfg.max_late_s:
                raise PickCancelled("servo worker missed its timing budget")
            context = self._check(require_track=require_track, allow_reversal=allow_reversal)
            fraction = min(1.0, (now-start)/seconds)
            pose = target(fraction, context)
            validate_pose(pose)
            if any(not self.cfg.workspace_min[i] <= pose[i] <= self.cfg.workspace_max[i]
                   for i in range(3)):
                raise PickCancelled("TCP target outside calibrated workspace")
            # Reject excessive motion instead of silently slowing a timed grasp.
            max_step = self.cfg.max_tcp_speed_mm_s * self.arm.period + 1e-6
            if math.dist(pose[:3], self.last_pose[:3]) > max_step:
                raise PickCancelled("target step exceeds calibrated TCP speed")
            before = self.clock.monotonic()
            self.arm.servo(pose)
            if self.clock.monotonic()-before > self.cfg.max_late_s:
                raise PickCancelled("servo RPC exceeded timing budget")
            self.last_pose = pose
            if fraction == 1.0:
                return
            due += self.arm.period
            self.clock.sleep(max(0.0, due-self.clock.monotonic()))

    def _to_fixed(self, target: list[float], seconds: float,
                  *, allow_reversal: bool) -> None:
        original = self.last_pose.copy()

        def interpolate(q, context):
            q = q*q*(3-2*q)
            return [original[i]+(target[i]-original[i])*q for i in range(6)]

        self._segment(seconds, interpolate, require_track=False, allow_reversal=allow_reversal)

    def _checked_pose(self, pose):
        validate_pose(pose)
        if any(not lo <= v <= hi for v, lo, hi in zip(
                pose[:3], self.cfg.workspace_min, self.cfg.workspace_max)):
            raise ValueError("waypoint outside calibrated workspace")
        if any(abs((v - ref + 180) % 360 - 180) > 0.1
               for v, ref in zip(pose[3:], self.cfg.orientation_deg)):
            raise ValueError("waypoint rotation requires a separately validated trajectory")
        # Equivalent angles can be 360 degrees apart. Never interpolate that turn.
        return list(pose[:3]) + list(self.cfg.orientation_deg)

    def execute(self, track_id: int, label: str, epoch: int,
                box_waypoints: list[list[float]], release_index: int) -> dict:
        if (label not in ("apple", "orange") or type(release_index) is not int
                or not 0 <= release_index < len(box_waypoints)-1):
            raise ValueError("class-specific waypoints with release and retreat are required")
        if self._cancelled.is_set():
            raise PickCancelled("cycle closed or cancelled")
        self.track_id, self.label, self.epoch = track_id, label, epoch
        self.last_pose = self._checked_pose(self.arm.pose())
        box_waypoints = [self._checked_pose(pose) for pose in box_waypoints]
        for a, b in zip(box_waypoints, box_waypoints[1:]):
            # Smoothstep has peak derivative 1.5 at the midpoint.
            if 1.5 * math.dist(a[:3], b[:3]) > self.cfg.transfer_s * self.cfg.max_tcp_speed_mm_s:
                raise ValueError("fixed route exceeds calibrated TCP speed")
        context = self._check(require_track=True)
        if context.belt_mode not in ("forward", "reverse"):
            raise PickCancelled("wait for stable belt direction")
        try:
            self.arm.servo_start()
            original = self.last_pose.copy()
            self.stage = "approach"

            def approach(q, ctx):
                goal = self._fruit_pose(ctx, self.cfg.clearance_mm)
                q = q*q*(3-2*q)
                return [original[i]+(goal[i]-original[i])*q for i in range(6)]

            self._segment(self.cfg.approach_s, approach, require_track=True)
            self.stage = "descend"
            self._segment(self.cfg.descend_s,
                          lambda q, ctx: self._fruit_pose(ctx, self.cfg.clearance_mm*(1-q)),
                          require_track=True)
            self._check(require_track=True)
            self.stage = "close"
            self.carrying = True  # Grip becomes uncertain as soon as close is submitted.
            jaw_job = self._submit_jaw(True)
            self._segment(self.cfg.close_s, lambda q, ctx: self._fruit_pose(ctx, 0),
                          require_track=True)
            if not jaw_job.done():
                raise PickCancelled("gripper command exceeded calibrated close time")
            if jaw_job.result() is False:
                raise PickCancelled("gripper rejected close")
            if self.verify_close is not None and self.verify_close() is not True:
                raise PickCancelled("gripper did not confirm contact before lift")
            context = self._check(require_track=True)
            self.stage = "lift"
            grasp_pose = self.last_pose.copy()
            velocity = (context.track.vx, context.track.vy) if context.track else (0.0, 0.0)

            def lift(q, ctx):
                pose = grasp_pose.copy()
                for i in range(3):
                    pose[i] += self.cfg.approach_vector[i]*self.cfg.clearance_mm*q
                pose[0] += velocity[0]*self.cfg.lift_s*q
                pose[1] += velocity[1]*self.cfg.lift_s*q
                return pose

            self._segment(self.cfg.lift_s, lift, require_track=False)
            if self.verify_grip() is not True:
                raise PickCancelled("physical grasp confirmation failed or unavailable")
            # Once lifted clear, conveyor reversal can occur during transport.
            for index, waypoint in enumerate(box_waypoints):
                self.stage = "transfer" if index <= release_index else "return"
                seconds = self.cfg.transfer_s
                if index == 0:
                    # The end of the moving lift is only known now. The first
                    # fixed transfer is untimed; keep its smoothstep peak below the cap.
                    distance = math.dist(self.last_pose[:3], waypoint[:3])
                    seconds = max(seconds, 1.5 * distance / self.cfg.max_tcp_speed_mm_s)
                self._to_fixed(waypoint, seconds, allow_reversal=True)
                if index <= release_index and self.verify_grip() is not True:
                    raise PickCancelled("grip lost in transfer")
                if index == release_index:
                    self._check(require_track=False, allow_reversal=True)
                    self.stage = "release"
                    jaw_job = self._submit_jaw(False)
                    self._segment(self.cfg.release_s, lambda q, ctx: self.last_pose.copy(),
                                  require_track=False, allow_reversal=True)
                    if not jaw_job.done():
                        raise PickCancelled("release command exceeded calibrated timeout")
                    if jaw_job.result() is False:
                        raise PickCancelled("gripper rejected release")
                    if self.verify_release() is not True:
                        raise PickCancelled("physical release not confirmed")
                    self.carrying = False
            self.arm.servo_end()
            self._check(require_track=False, allow_reversal=True)
            self.stage = "idle"
            return {"success": True, "label": label, "track_id": track_id}
        except BaseException:
            self._cancelled.set()
            self.stage = "fault; recovery required"
            self.arm.stop()
            # Do not open the jaw or blindly retract if an object might be held.
            raise

    def close(self) -> None:
        self._cancelled.set()
        self.pool.shutdown(wait=False, cancel_futures=True)
