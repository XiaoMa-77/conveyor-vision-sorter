"""Timestamped tracking and conservative interception in a common metric frame."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Detection:
    label: str
    x: float
    y: float
    stamp: float
    confidence: float = 1.0
    z: float = 0.0


@dataclass
class Track:
    id: int
    label: str
    x: float
    y: float
    stamp: float
    confidence: float
    vx: float = 0.0
    vy: float = 0.0
    hits: int = 1
    z: float = 0.0

    def predict(self, stamp: float) -> tuple[float, float]:
        dt = stamp - self.stamp
        return self.x + self.vx * dt, self.y + self.vy * dt


class Tracker:
    """Gated nearest-neighbor association; replace for crowded/occluded scenes.

    IDs are assigned by association, never supplied by simulation ground truth.
    Reversal clears velocities and requires fresh consecutive observations.
    """

    def __init__(self, gate: float = 45.0, ttl: float = 0.25):
        self.gate, self.ttl = gate, ttl
        self.tracks: dict[int, Track] = {}
        self._next_id = 1
        self.epoch = -1
        self.last_stamp = -math.inf

    def update(self, detections: list[Detection], stamp: float, epoch: int) -> None:
        if not math.isfinite(stamp):
            raise ValueError("capture timestamp must be finite")
        if stamp <= self.last_stamp:
            return
        if any(d.stamp != stamp or not all(map(math.isfinite,
               (d.x, d.y, d.z, d.stamp, d.confidence))) for d in detections):
            raise ValueError("detections must share a finite capture timestamp")
        self.last_stamp = stamp
        if epoch != self.epoch:
            for track in self.tracks.values():
                track.vx = track.vy = 0.0
                track.hits = 0
            self.epoch = epoch
        self.tracks = {key: t for key, t in self.tracks.items()
                       if 0 <= stamp - t.stamp <= self.ttl}
        pairs = []
        for key, track in self.tracks.items():
            px, py = track.predict(stamp)
            for index, detection in enumerate(detections):
                distance = math.hypot(px - detection.x, py - detection.y)
                if detection.label == track.label and distance <= self.gate:
                    pairs.append((distance, key, index))
        used_tracks, used_detections = set(), set()
        for _, key, index in sorted(pairs):
            if key in used_tracks or index in used_detections:
                continue
            track, detection = self.tracks[key], detections[index]
            dt = stamp - track.stamp
            if track.hits == 0:
                # A displacement spanning a reversal or a missed frame is not a velocity.
                track.vx = track.vy = 0.0
            elif dt > 0:
                weight = 0.45
                track.vx = (1 - weight) * track.vx + weight * (detection.x - track.x) / dt
                track.vy = (1 - weight) * track.vy + weight * (detection.y - track.y) / dt
            track.x, track.y = detection.x, detection.y
            track.z = detection.z
            track.stamp, track.confidence = stamp, detection.confidence
            track.hits += 1
            used_tracks.add(key)
            used_detections.add(index)
        for key, track in self.tracks.items():
            if key not in used_tracks:
                track.hits = 0
        for index, detection in enumerate(detections):
            if index not in used_detections:
                key = self._next_id
                self._next_id += 1
                self.tracks[key] = Track(key, detection.label, detection.x,
                                        detection.y, stamp, detection.confidence, z=detection.z)


@dataclass(frozen=True)
class PickPlan:
    track_id: int
    label: str
    x: float
    y: float
    contact_at: float
    epoch: int
    z: float = 0.0


class InterceptPlanner:
    def __init__(self, *, xmin: float = 200, xmax: float = 800,
                 ymin: float = 80, ymax: float = 220,
                 arm_speed: float = 900, settle: float = 0.55,
                 max_age: float = 0.12, min_hits: int = 4):
        self.xmin, self.xmax, self.ymin, self.ymax = xmin, xmax, ymin, ymax
        self.arm_speed, self.settle = arm_speed, settle
        self.max_age, self.min_hits = max_age, min_hits

    def eligible(self, track: Track, now: float) -> bool:
        return (track.label in ("apple", "orange") and 0.7 <= track.confidence <= 1
                and track.hits >= self.min_hits
                and 0 <= now-track.stamp <= self.max_age)

    def select_approach_target(self, tracks: dict[int, Track], now: float,
                               arm_xy: tuple[float, float]) -> Track | None:
        """Reserve a nearby target while the arm remains at safe clearance.

        Unlike a committed intercept, overhead approach may span a conveyor
        reversal. A fresh, feasible contact plan is required before descent.
        """
        candidates = []
        for track in tracks.values():
            if not self.eligible(track, now):
                continue
            x, y = track.predict(now)
            if self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax:
                candidates.append((math.dist(arm_xy, (x, y)), track.id, track))
        return min(candidates, default=(None, None, None))[-1]

    def choose(self, tracks: dict[int, Track], now: float, epoch: int,
               arm_xy: tuple[float, float]) -> PickPlan | None:
        candidates = []
        for track in tracks.values():
            if not self.eligible(track, now):
                continue
            travel = self.settle
            for _ in range(12):
                x, y = track.predict(now + travel)
                travel = self.settle + math.dist(arm_xy, (x, y)) / self.arm_speed
            x, y = track.predict(now + travel)
            if not (self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax):
                continue
            # Either axis may be parallel to the belt in the robot base frame.
            current_x, current_y = track.predict(now)
            deadline = math.inf
            for value, speed, lo, hi in ((current_x, track.vx, self.xmin, self.xmax),
                                         (current_y, track.vy, self.ymin, self.ymax)):
                if abs(speed) > 0.1:
                    deadline = min(deadline, ((hi if speed > 0 else lo) - value) / speed)
            if deadline <= travel:
                continue
            plan = PickPlan(track.id, track.label, x, y, now + travel, epoch, track.z)
            candidates.append((deadline, plan.contact_at, track.id, plan))
        return min(candidates, default=(None, None, None, None))[-1]

    def valid(self, plan: PickPlan, tracks: dict[int, Track], now: float,
              epoch: int, *, tolerance: float = 16.0) -> bool:
        track = tracks.get(plan.track_id)
        if (plan.epoch != epoch or track is None or track.hits < self.min_hits
                or not 0 <= now - track.stamp <= self.max_age
                or track.label != plan.label or track.confidence < 0.7):
            return False
        return math.dist(track.predict(plan.contact_at), (plan.x, plan.y)) <= tolerance
