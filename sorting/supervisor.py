"""Thread-safe coordination for the user's existing Python demo entrypoints.

The camera worker calls update_detections; a separate 10 Hz conveyor worker
calls update_belt; one robot worker calls run_one. No network operation is
performed under the snapshot lock.
"""

import copy
import math
import threading
import time
from typing import Callable

from .servo import DynamicPickCycle, PickCancelled, Snapshot
from .tracking import Detection, InterceptPlanner, Tracker


class SortSupervisor:
    def __init__(self, arm, planner: InterceptPlanner,
                 cycle_factory: Callable[[str, Callable[[], Snapshot]], DynamicPickCycle],
                 routes: dict[str, tuple[list[list[float]], int]],
                 recover_empty: Callable[[], None], stop_system: Callable[[], None], *, clock=time):
        self.clock = clock
        self._dispatch = threading.Lock()
        self.arm, self.planner, self.cycle_factory = arm, planner, cycle_factory
        self.routes, self.recover_empty, self.stop_system = routes, recover_empty, stop_system
        if set(routes) != {"apple", "orange"}:
            raise ValueError("separate apple and orange routes required")
        self.tracker = Tracker()
        self.lock = threading.Lock()
        self.belt = {"mode": "stopped", "epoch": -1}
        self.belt_received_at = 0.0
        self.reserved_id: int | None = None
        self.counts = {"apple": 0, "orange": 0}
        self.requires_recovery = False

    def update_belt(self, status: dict, received_at: float | None = None) -> None:
        with self.lock:
            now = self.clock.monotonic()
            stamp = now if received_at is None else received_at
            if (not isinstance(status, dict)
                    or status.get("mode") not in ("stopped", "forward", "reverse",
                                                  "reversing", "fault", "estop")
                    or ("direction" in status and (
                        type(status["direction"]) is not int or
                        status["direction"] != {"forward": 1, "reverse": -1}.get(status["mode"], 0)))
                    or type(status.get("epoch")) is not int or status["epoch"] < 0
                    or type(stamp) not in (int, float) or not math.isfinite(stamp)
                    or stamp > now or stamp < self.belt_received_at
                    or status["epoch"] < self.belt["epoch"]
                    or (status["epoch"] == self.belt["epoch"]
                        and status["mode"] != self.belt["mode"])):
                self.tracker.tracks.clear()
                self.belt = {"mode": "fault", "epoch": self.belt["epoch"]}
                raise ValueError("inconsistent or out-of-order conveyor status")
            if status["epoch"] != self.belt["epoch"]:
                self.tracker.tracks.clear()
            self.belt = status.copy()
            self.belt_received_at = stamp

    def capture_epoch(self) -> int:
        with self.lock:
            return self.belt["epoch"]

    def update_detections(self, detections: list[Detection], capture_stamp: float,
                          capture_epoch: int) -> bool:
        now = self.clock.monotonic()
        if not 0 <= now-capture_stamp <= self.planner.max_age:
            return False
        with self.lock:
            if (type(capture_epoch) is not int or capture_epoch != self.belt["epoch"]
                    or capture_stamp <= self.tracker.last_stamp
                    or self.belt["mode"] not in ("forward", "reverse")):
                return False
            self.tracker.update(detections, capture_stamp, capture_epoch)
        return True

    def snapshot(self) -> Snapshot:
        with self.lock:
            return Snapshot(self.belt["epoch"], self.belt["mode"], self.belt_received_at,
                            copy.copy(self.tracker.tracks.get(self.reserved_id)))

    def run_one(self) -> dict:
        """Select and execute one job; call only from the single robot worker.

        Recovery must be the user's calibrated empty-jaw retreat procedure.
        A possible/confirmed held object faults the system instead of releasing.
        """
        if not self._dispatch.acquire(blocking=False):
            raise RuntimeError("robot worker already active")
        try:
            if self.requires_recovery:
                raise RuntimeError("system recovery required before dispatch")
            try:
                return self._dispatch_one()
            except BaseException:
                self.requires_recovery = True
                self.stop_system()
                raise
        finally:
            self._dispatch.release()

    def _moving(self, now):
        return (self.belt["mode"] in ("forward", "reverse")
                and 0 <= now - self.belt_received_at <= 0.2)

    def _dispatch_one(self):
        with self.lock:
            if not self._moving(self.clock.monotonic()):
                return {"status": "waiting_for_belt"}
            epoch = self.belt["epoch"]
        pose = self.arm.pose()
        # The pose RPC may span a reversal, a camera update or a stop.
        with self.lock:
            now = self.clock.monotonic()
            if epoch != self.belt["epoch"] or not self._moving(now):
                return {"status": "waiting_for_belt"}
            plan = self.planner.choose(self.tracker.tracks, now, epoch, tuple(pose[:2]))
            if plan is None:
                return {"status": "waiting_for_target"}
            self.reserved_id = plan.track_id
        cycle = None
        try:
            cycle = self.cycle_factory(plan.label, self.snapshot)
            route, release_index = self.routes[plan.label]
            result = cycle.execute(plan.track_id, plan.label, plan.epoch, route, release_index)
            if (not isinstance(result, dict) or result.get("success") is not True
                    or result.get("track_id") != plan.track_id or result.get("label") != plan.label):
                raise RuntimeError("cycle did not confirm the reserved pick")
            with self.lock:
                if (self.belt["mode"] not in ("forward", "reverse", "reversing")
                        or not 0 <= self.clock.monotonic()-self.belt_received_at <= 0.2):
                    raise PickCancelled("unconfirmed belt state at cycle completion")
                self.tracker.tracks.pop(plan.track_id, None)
                self.counts[plan.label] += 1
            return {**result, "status": "sorted"}
        except PickCancelled as exc:
            state = self.snapshot()
            if (cycle is None or cycle.carrying
                    or state.belt_mode not in ("forward", "reverse", "reversing")
                    or not 0 <= self.clock.monotonic()-state.belt_received_at <= 0.2
                    or str(exc) != "belt motion epoch changed"):
                raise
            # Driver has already stopped. The user's validated empty-jaw
            # retreat can run independently of conveyor direction changes.
            self.recover_empty()
            with self.lock:
                self.tracker.tracks.clear()
            return {"status": "cancelled_and_retracted", "reason": str(exc)}
        finally:
            with self.lock:
                self.reserved_id = None
            if cycle is not None:
                cycle.close()
