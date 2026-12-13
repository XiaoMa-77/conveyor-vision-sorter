"""Offline FR5 conveyor sorting with synthetic or camera observations.

python -m sorting.fr5_sorting --software-rendering
python -m sorting.fr5_sorting --headless --report .runtime/fr5/sorting_report.json
"""

import argparse
from collections import deque
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import threading
import random
import time

from .fr5_sim import HOME, mujoco, np, screenshot
from .fr5_scene import BELT_TOP, BELT_X, BELT_Y, BOXES, BOX_HALF, BOX_FLOOR, BOX_TOP, RADIUS, create_scene
from .fr5_ik import CartesianIK, IKError
from .fr5_contact import ContactGrip
from .belt import BeltController, Mode
from .tracking import Detection, InterceptPlanner, PickPlan, Tracker


SAFE_Z = 0.45
APPROACH_Z = 0.34


class FR5Planner(InterceptPlanner):
    @staticmethod
    def predict(track, stamp, velocity):
        if velocity is None:
            return track.predict(stamp)
        # The belt velocity limits drift from a partially obscured silhouette.
        return track.x + velocity*(stamp-track.stamp), track.y

    def intercept(self, track, stamp, epoch, velocity):
        x, y = self.predict(track, stamp, velocity)
        return PickPlan(track.id, track.label, x, y, stamp, epoch, track.z)


class SortingSimulation:
    def __init__(self, seed=7, count=5, speed=0.025, static=False,
                 grasp_mode="assisted", friction=1.5, jaw_force=8.0, *, vision="synthetic",
                 weights=Path("models/fr5-yolo11n.pt"), yolo_device="cpu"):
        if not math.isfinite(speed) or not 0 < speed <= 0.06:
            raise ValueError("Belt speed must be 0 < speed <= 0.06 meters/second")
        if grasp_mode not in ("assisted", "contact"):
            raise ValueError("grasp_mode must be assisted or contact")
        if vision not in ("synthetic", "rgb", "yolo"):
            raise ValueError("vision must be synthetic, rgb or yolo")
        if not math.isfinite(friction) or not 0 <= friction <= 3:
            raise ValueError("Pad friction must be finite and 0..3")
        if not math.isfinite(jaw_force) or not 0 < jaw_force <= 20:
            raise ValueError("Jaw force limit must be finite and 0 < force <= 20 N")
        self.grasp_mode, self.friction, self.jaw_force = grasp_mode, friction, jaw_force
        xml, self.items = create_scene(seed, count, grasp_mode, friction, jaw_force)
        self.seed, self.speed, self.static = seed, speed, static
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.contact_grip = ContactGrip(self.model) if grasp_mode == "contact" else None
        self.grip_losses = 0
        self.data.qpos[:6] = HOME
        self.data.ctrl[:6] = HOME
        self.tcp_id = self.model.site("tcp").id
        self.tool_id = self.model.body("gripper").id
        self.addresses = {}
        for item in self.items:
            joint = self.model.joint(item.name+"_free").id
            self.addresses[item.name] = (self.model.jnt_qposadr[joint], self.model.jnt_dofadr[joint])
        mujoco.mj_forward(self.model, self.data)
        self.home_tcp = self.tcp.copy()
        self.ik = CartesianIK(self.model)
        self.arm_target = HOME.copy()
        self.jaw_target = 0.0
        self.belt = BeltController()
        if not static:
            self.belt.start(1, 0)
        self.tracker = Tracker(gate=45, ttl=0.25)
        self.planner = FR5Planner(xmin=-650 if static else -600, xmax=-300,
                                        ymin=BELT_Y[0]*1000, ymax=BELT_Y[1]*1000,
                                        arm_speed=300, max_age=0.16)
        self.random = random.Random(seed+100)
        self.frames = deque()
        self.camera_at = self.control_at = 0.0
        self.last_camera_frame = -math.inf
        self.stage = "idle"
        self.stage_at = 0.0
        self.segment_start = self.tcp.copy()
        self.track_id = None
        self.label = None
        self.plan = None
        self.held = None
        self.paused = self.estopped = False
        self.counts = {"apple": 0, "orange": 0}
        self.cancellations = self.missed = self.replans = self.ik_failures = 0
        self.events = []
        self.picks = []
        self.peak_tracking_error = 0.0
        self.max_robot_penetration = 0.0
        self.worst_robot_contact = None
        self.target_tcp = self.tcp.copy()
        self.motion = None
        self.vision = vision
        self.camera = None
        if vision == "rgb":
            from .fr5_vision import BeltVision

            self.camera = BeltVision(self.model, self.data)
        elif vision == "yolo":
            from .fr5_vision import YoloBeltVision

            self.camera = YoloBeltVision(self.model, self.data, Path(weights), yolo_device)
        self.log(f"Scene created; {vision} observations; {grasp_mode} grasp")

    @property
    def tcp(self):
        return self.data.site_xpos[self.tcp_id]

    @property
    def complete(self):
        return bool(all(item.state == "sorted" for item in self.items if item.label != "other")
                and self.held is None and self.stage == "idle"
                and np.linalg.norm(self.tcp-self.home_tcp) < 0.015)

    def position(self, item):
        q, _ = self.addresses[item.name]
        return self.data.qpos[q:q+3]

    def log(self, message):
        self.events.append({"time": round(self.data.time, 3), "stage": self.stage, "message": message})

    def enter(self, stage):
        self.stage, self.stage_at = stage, self.data.time
        self.segment_start = self.tcp.copy()
        self.log(stage)

    def cancel(self, reason):
        self.cancellations += 1
        self.plan = self.track_id = None
        self.jaw_target = 0
        self.log("Cancel: "+reason)
        self.enter("recover")

    def estop(self):
        self.estopped = True
        self.belt.tick(self.data.time, estop=True)
        self.log("ESTOP latched; entire offline physics scene frozen; R rebuilds scene")

    def reverse(self):
        if self.static or self.estopped or self.belt.mode not in (Mode.FORWARD, Mode.REVERSE):
            return
        self.belt.start(-self.belt.direction, self.data.time)

    def reset(self):
        """Rebuild state while preserving viewer-bound model/data objects."""
        fresh = type(self)(self.seed, len(self.items), self.speed, self.static,
                           self.grasp_mode, self.friction, self.jaw_force)
        mujoco.mj_copyData(self.data, self.model, fresh.data)
        self.model.eq_data[:] = fresh.model.eq_data
        fresh.model, fresh.data = self.model, self.data
        fresh.ik = CartesianIK(self.model)
        if fresh.contact_grip is not None:
            fresh.contact_grip = ContactGrip(self.model)
        fresh.vision, fresh.camera = self.vision, self.camera
        if fresh.camera is not None:
            fresh.camera.reset()
            fresh.events.clear()
            fresh.log(f"Scene reset; {fresh.vision} observations; {fresh.grasp_mode} grasp")
        self.__dict__.update(fresh.__dict__)

    def _observe(self):
        now = self.data.time
        if now+1e-9 >= self.camera_at:
            if self.camera is not None:
                detections = self.camera.capture(self.data)
            else:
                detections = []
                for item in self.items:
                    if item.state == "belt":
                        x, y, z = self.position(item)*1000
                        detections.append(Detection(item.label, x+self.random.gauss(0, 0.25),
                                                    y+self.random.gauss(0, 0.15), now, 0.98, z))
            self.frames.append((now, self.belt.epoch, detections))
            self.camera_at += 0.04
        while self.frames and self.frames[0][0] <= now-0.04+1e-9:
            stamp, epoch, detections = self.frames.popleft()
            if epoch == self.belt.epoch:
                self.tracker.update(detections, stamp, epoch)
                self.last_camera_frame = stamp

    def _horizon(self):
        if self.static:
            return math.inf
        now = self.data.time
        horizons = []
        for track in self.tracker.tracks.values():
            if not 0 <= now-track.stamp <= self.planner.max_age:
                continue
            x, _ = track.predict(now)
            remaining = BELT_X[1]-x/1000 if self.belt.direction == 1 else x/1000-BELT_X[0]
            horizons.append(max(0, remaining/self.speed))
        return min(horizons, default=0)

    def _tracked_position(self):
        if self.camera is not None and self.plan is not None:
            # Tolerate partial occlusion, never an interrupted stream.
            if not 0 <= self.data.time-self.last_camera_frame <= self.planner.max_age:
                return None
            if self.stage == "descend" and self.data.time-self.stage_at < 0.3:
                track = self.tracker.tracks.get(self.track_id)
                if (track is None or track.label != self.label
                        or self.data.time-track.stamp > self.planner.max_age):
                    return None
            # The descending gripper obscures the belt camera. Freeze the
            # last reliable estimate for this short, epoch-checked intercept.
            dt = self.data.time+0.10-self.plan.contact_at
            vx = self.belt.direction * self.speed * 1000
            return np.array([(self.plan.x+vx*dt)/1000, self.plan.y/1000,
                             self.plan.z/1000 + (self.motion.clearance if self.motion else 0)])
        track = self.tracker.tracks.get(self.track_id)
        if track is None or track.label != self.label or self.data.time-track.stamp > 0.25:
            return None
        x, y = self.planner.predict(track, self.data.time+0.10, self.camera_velocity)
        return np.array([x/1000, y/1000, track.z/1000])

    @property
    def camera_velocity(self):
        return 1000*self.belt.direction*self.speed if self.camera is not None else None

    def _command(self, position):
        self.target_tcp = np.array(position, dtype=float)
        self.arm_target = self.ik.solve(self.target_tcp, self.arm_target, self.data.qpos)

    def _segment(self, destination, seconds):
        if self.motion is not None and self.stage in ("transfer", "return"):
            return self.motion.follow(self, destination)
        q = min(1, (self.data.time-self.stage_at)/seconds)
        s = q*q*(3-2*q)
        self._command(self.segment_start+(np.asarray(destination)-self.segment_start)*s)
        return q == 1 and np.linalg.norm(self.tcp-destination) < 0.012

    def _lift_goal(self):
        # A straight vertical lift at the far belt edge can exceed FR5 reach.
        # Retract radially as we lift, then traverse above the boxes.
        goal = self.segment_start.copy()
        radius = float(np.linalg.norm(goal[:2]))
        if radius > 0.60:
            goal[:2] *= 0.60/radius
        goal[2] = SAFE_Z
        return goal

    def _attach(self):
        candidates = [(float(np.linalg.norm(self.position(item)-self.tcp)), item.name, item)
                      for item in self.items if item.state == "belt" and item.label == self.label]
        distance, _, item = min(candidates, default=(math.inf, "", None))
        if distance > 0.012 or np.min(self.data.qpos[6:8]) < 0.02:
            return False
        record = {"label": self.label, "time": round(self.data.time, 3),
                  "error_mm": round(distance*1000, 3), "belt_direction": self.belt.direction}
        if self.contact_grip is not None:
            if not self.contact_grip.begin(self.data, item, self.tcp, self.position(item), record):
                return False
        else:
            eid = self.model.equality("grasp_"+item.name).id
            body = self.model.body(item.name).id
            # Capture actual relative pose: do not teleport fruit on activation.
            rotation = self.data.xmat[self.tool_id].reshape(3, 3)
            self.model.eq_data[eid, 3:6] = rotation.T @ (self.data.xpos[body]-self.data.xpos[self.tool_id])
            inv = self.data.xquat[self.tool_id].copy()
            inv[1:] *= -1
            quat = np.zeros(4)
            mujoco.mju_mulQuat(quat, inv, self.data.xquat[body])
            self.model.eq_data[eid, 6:10] = quat
            self.data.eq_active[eid] = True
        item.state = "held"
        item.destination = self.label
        self.held = item
        self.picks.append(record)
        self.tracker.tracks.pop(self.track_id, None)
        self.plan = self.track_id = None
        self.enter("lift")
        return True

    def _mark_grip_lost(self):
        self.grip_losses += 1
        self.held.state = "lost"
        self.log("Physical grip lost")
        self.held = None
        self.stage = "grip_failed"

    def _release(self):
        item = self.held
        if self.contact_grip is None:
            self.data.eq_active[self.model.equality("grasp_"+item.name).id] = False
        item.state = "falling"
        item.released_at = self.data.time
        self.held = None
        self.enter("retreat")

    def _check_bins(self):
        for item in self.items:
            if item.state != "falling":
                continue
            x, y, z = self.position(item)
            bx, by = BOXES[item.destination]
            _, v = self.addresses[item.name]
            elapsed = self.data.time-item.released_at
            if (elapsed > 0.6 and abs(x-bx) < BOX_HALF-RADIUS and abs(y-by) < BOX_HALF-RADIUS
                    and BOX_FLOOR <= z < BOX_TOP-RADIUS and np.linalg.norm(self.data.qvel[v:v+3]) < 0.08):
                item.state = "sorted"
                self.counts[item.label] += 1
                self.log(f"Confirmed in {item.destination} box: {item.name}")
            elif elapsed > 4:
                item.state = "lost"
                self.log(f"Drop failed: {item.name}")

    def _control(self):
        now = self.data.time
        self._check_bins()
        self._observe()
        if self.stage == "idle":
            self.jaw_target = 0
            track = self.planner.select_approach_target(self.tracker.tracks, now, tuple(self.tcp[:2]*1000))
            if track is not None:
                self.track_id, self.label = track.id, track.label
                self.enter("approach")
            return
        if self.stage in ("approach", "descend", "close"):
            if self.stage != "approach" and self.plan.epoch != self.belt.epoch:
                self.cancel("conveyor motion epoch changed before grasp")
                return
            if (self.camera is not None and self.plan is not None
                    and now > self.plan.contact_at+0.50):
                self.cancel("camera intercept time window elapsed")
                return
            target = self._tracked_position()
            if target is None:
                self.cancel("target stale or lost")
                return
            stable = (self.static or self.belt.direction != 0) and self.tracker.epoch == self.belt.epoch
            if self.stage == "approach":
                if not -0.63 <= target[0] <= -0.27:
                    self.cancel("target left reachable pickup zone")
                    return
                target[2] = APPROACH_Z
                self._command(target)
                track = self.tracker.tracks[self.track_id]
                if (stable and self.planner.eligible(track, now) and self._horizon() > 1.2
                        and np.linalg.norm(self.tcp-target) < 0.012):
                    self.plan = self.planner.intercept(
                        track, now+0.9, self.belt.epoch, self.camera_velocity)
                    self.enter("descend")
            elif self.stage == "descend":
                q = min(1, (now-self.stage_at)/0.65)
                target[2] = APPROACH_Z+(target[2]-APPROACH_Z)*q
                self._command(target)
                if q == 1 and np.linalg.norm(self.tcp-target) < 0.010:
                    self.jaw_target = 0.032 if self.contact_grip is not None else 0.027
                    self.enter("close")
                elif now-self.stage_at > 2:
                    self.cancel("descent tracking timeout")
            elif self.stage == "close":
                self._command(target)
                if now-self.stage_at > 0.3:
                    if not self._attach():
                        self.missed += 1
                        self.cancel("grip verification failed")
            return
        if self.stage == "lift":
            goal = self._lift_goal()
            if self._segment(goal, 1.1):
                if self.contact_grip is not None and not self.contact_grip.lift_verified:
                    self._mark_grip_lost()
                    raise RuntimeError("Contact grasp failed to lift the fruit by 60 mm")
                self.enter("transfer")
        elif self.stage == "transfer":
            x, y = BOXES[self.held.destination]
            if self._segment((x, y, SAFE_Z), 2.3):
                self.enter("lower")
        elif self.stage == "lower":
            x, y = BOXES[self.held.destination]
            if self._segment((x, y, 0.31), 0.9):
                self.jaw_target = 0
                self.enter("release")
        elif self.stage == "release":
            if now-self.stage_at > 0.3 and np.max(self.data.qpos[6:8]) < 0.005:
                self._release()
        elif self.stage in ("retreat", "recover"):
            goal = self._lift_goal()
            if self._segment(goal, 0.9):
                self.enter("return")
        elif self.stage == "return":
            if self._segment(self.home_tcp, 1.8):
                self.enter("idle")
        if self.stage not in ("idle", "approach") and now-self.stage_at > 12:
            raise RuntimeError(f"Motion timeout in {self.stage}; inspect report")

    def step(self):
        if self.paused or self.estopped:
            return
        now = self.data.time
        on_belt = [item for item in self.items if item.state == "belt"]
        epoch = self.belt.epoch
        if not self.static:
            self.belt.tick(now, front=any(self.position(i)[0] >= BELT_X[1] for i in on_belt),
                           rear=any(self.position(i)[0] <= BELT_X[0] for i in on_belt))
        if epoch != self.belt.epoch:
            self.log(f"Belt: {self.belt.mode.value}; epoch={self.belt.epoch}")
            if self.stage == "approach":
                self.replans += 1
        if self.belt.mode in (Mode.FAULT, Mode.ESTOP):
            self.estopped = True
            return
        dt = self.model.opt.timestep
        transport = {}
        for item in on_belt:
            q, v = self.addresses[item.name]
            transport[item.name] = self.data.qpos[q]+self.belt.direction*self.speed*dt
            self.data.qpos[q+2] = BELT_TOP+RADIUS
            self.data.qpos[q+3:q+7] = (1, 0, 0, 0)
            self.data.qvel[v:v+6] = (self.belt.direction*self.speed, 0, 0, 0, 0, 0)
        mujoco.mj_forward(self.model, self.data)
        if now+1e-9 >= self.control_at:
            self.control_at += 0.02
            try:
                self._control()
                if self.motion is not None:
                    self.motion.validate(self)
            except IKError as error:
                self.ik_failures += 1
                if self.held is not None or self.stage in ("recover", "return"):
                    raise RuntimeError("IK failed during loaded/recovery motion") from error
                self.cancel(str(error))
        rate = 1.0*dt
        self.data.ctrl[:6] += np.clip(self.arm_target-self.data.ctrl[:6], -rate, rate)
        self.data.ctrl[6:8] = self.jaw_target
        mujoco.mj_step(self.model, self.data)
        # One owner advances belt positions exactly once. Free-body integration
        # and a manual displacement must not both advance the same object.
        # Deck friction is intentionally overridden only while an item remains
        # on the kinematic no-slip belt; held/released objects stay physical.
        for item in on_belt:
            if item.state == "belt":
                q, v = self.addresses[item.name]
                self.data.qpos[q:q+3] = (transport[item.name], item.position[1], BELT_TOP+RADIUS)
                self.data.qpos[q+3:q+7] = (1, 0, 0, 0)
                self.data.qvel[v:v+6] = (self.belt.direction*self.speed, 0, 0, 0, 0, 0)
        mujoco.mj_kinematics(self.model, self.data)
        if self.contact_grip is not None and self.held is not None and self.stage != "release":
            try:
                self.contact_grip.update(self.data, self.held, self.tcp, self.position(self.held))
            except RuntimeError:
                self._mark_grip_lost()
                raise
        self.peak_tracking_error = max(self.peak_tracking_error, float(np.linalg.norm(self.tcp-self.target_tcp)))
        for contact in self.data.contact:
            names = (self.model.geom(contact.geom1).name, self.model.geom(contact.geom2).name)
            if any(n.endswith("_mesh") or n == "gripper_palm" for n in names):
                if -contact.dist > self.max_robot_penetration:
                    self.worst_robot_contact = {"geoms": names, "time": round(self.data.time, 3), "stage": self.stage}
                self.max_robot_penetration = max(self.max_robot_penetration, -contact.dist)
        if not np.isfinite(self.data.qpos).all() or any(w.number for w in self.data.warning):
            raise RuntimeError("Nonfinite state or MuJoCo numerical warning")

    def report(self):
        return {"seed": self.seed, "count": len(self.items), "speed_m_s": self.speed,
                "static": self.static, "grasp_mode": self.grasp_mode,
                "moveit": self.motion.stats if self.motion else None,
                "vision": self.vision, "camera_metrics": self.camera.report() if self.camera else None,
                "pad_friction": self.friction if self.contact_grip else None,
                "jaw_force_limit_n": self.jaw_force if self.contact_grip else None,
                "grip_losses": self.grip_losses, "equality_constraints": self.model.neq,
                "simulation_seconds": round(self.data.time, 3),
                "complete": self.complete, "stage": self.stage, "sorted": self.counts.copy(),
                "items": [{"name": i.name, "label": i.label, "state": i.state,
                           "position_m": self.position(i).round(5).tolist(), "destination": i.destination} for i in self.items],
                "belt": self.belt.status(), "cancelled_picks": self.cancellations,
                "approach_replans": self.replans, "missed_picks": self.missed,
                "ik_failures": self.ik_failures, "picks": self.picks,
                "moving_pick_count": sum(p["belt_direction"] != 0 for p in self.picks),
                "max_robot_penetration_mm": round(self.max_robot_penetration*1000, 3),
                "worst_robot_contact": self.worst_robot_contact,
                "warnings": sum(w.number for w in self.data.warning), "estopped": self.estopped,
                "scope": {"observations": ("MuJoCo RGB, YOLO and calibrated belt plane, delayed 40ms"
                                           if self.vision in ("yolo", "ros2-yolo") else
                                           "MuJoCo RGB, color components and calibrated belt plane, delayed 40ms"
                                           if self.camera else "synthetic, delayed 40ms, noisy, not YOLO inference"),
                          "conveyor": "kinematic no-slip; no belt/friction dynamics",
                          "grasp": "bilateral pad contact and friction; no weld" if self.contact_grip is not None else "proximity and jaw-gated assisted weld; no friction grasp validation",
                          "release": "free-body gravity/contact; count after settling in correct bin"},
                "events": self.events}


def run(sim, seconds=120):
    for _ in range(math.ceil(seconds/sim.model.opt.timestep)):
        sim.step()
        if sim.complete or sim.estopped:
            break
    return sim.report()


def sorting_camera(viewer):
    viewer.cam.lookat[:] = [-0.30, -0.04, 0.30]
    viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.15, 135, -32


@contextmanager
def sorting_viewer(sim, commands):
    import mujoco.viewer

    before = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=commands.put,
                                          show_right_ui=False)
    # MuJoCo 3.17 uses a daemon render thread on Linux. Handle.close requests
    # shutdown asynchronously. Wait for it before process-level GLFW cleanup.
    render_threads = [thread for thread in threading.enumerate()
                      if thread not in before and thread.name.endswith("(_launch_internal)")]
    try:
        yield viewer
    finally:
        viewer.close()
        for thread in render_threads:
            thread.join(timeout=5)


def main(connect=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--speed", type=float, default=0.025, help="Meters/second, 0 < speed <= 0.06")
    parser.add_argument("--static", action="store_true")
    parser.add_argument("--vision", choices=("synthetic", "rgb", "yolo"), default="synthetic")
    parser.add_argument("--weights", type=Path, default=Path("models/fr5-yolo11n.pt"))
    parser.add_argument("--yolo-device", default="cpu", help="cpu or CUDA device index")
    parser.add_argument("--camera-preview", type=Path, help="Save an annotated RGB detection sample")
    parser.add_argument("--grasp-mode", choices=("assisted", "contact"), default="contact")
    parser.add_argument("--pad-friction", type=float, default=1.5)
    parser.add_argument("--jaw-force", type=float, default=8.0, help="Per-jaw force limit in newtons")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--software-rendering", action="store_true")
    parser.add_argument("--seconds", type=float, default=120)
    parser.add_argument("--report", type=Path, default=Path(".runtime/fr5/sorting_report.json"))
    parser.add_argument("--screenshot", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    if args.camera_preview and args.vision == "synthetic":
        parser.error("--camera-preview requires --vision rgb or yolo")
    if args.software_rendering:
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
        os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "mesa"
    try:
        sim = SortingSimulation(args.seed, args.count, args.speed, args.static,
                                args.grasp_mode, args.pad_friction, args.jaw_force, vision=args.vision,
                                weights=args.weights, yolo_device=args.yolo_device)
        if connect:
            connect(sim)
    except (ValueError, FileNotFoundError) as error:
        parser.error(str(error))
    error = None
    try:
        if args.headless:
            run(sim, args.seconds)
        else:
            commands = SimpleQueue()
            print("FR5 sorting | P: pause | V: reverse | E: latched stop | R: rebuild scene | close window: exit", flush=True)
            with sorting_viewer(sim, commands) as viewer:
                with viewer.lock():
                    sorting_camera(viewer)
                previous = ""
                while viewer.is_running() and sim.data.time < args.seconds:
                    started = time.monotonic()
                    with viewer.lock():
                        while not commands.empty():
                            key = commands.get()
                            if key == ord("P"):
                                sim.paused = not sim.paused
                            elif key == ord("V"):
                                sim.reverse()
                            elif key == ord("E"):
                                sim.estop()
                            elif key == ord("R"):
                                sim.reset()
                                if connect:
                                    connect(sim)
                        if not sim.complete:
                            for _ in range(10):
                                sim.step()
                        status = f"{sim.stage} | apple={sim.counts['apple']} orange={sim.counts['orange']} | belt={sim.belt.mode.value} | complete={sim.complete}"
                        if status != previous:
                            print(status, flush=True)
                            previous = status
                    viewer.sync()
                    time.sleep(max(0, 0.02-(time.monotonic()-started)))
    except (RuntimeError, IKError) as exc:
        error = str(exc)
    finally:
        if sim.camera is not None:
            sim.camera.close()
        report = sim.report()
        if error:
            report["error"] = error
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    if args.screenshot:
        screenshot(sim, args.screenshot)
    if args.camera_preview and sim.camera.last_frame is not None:
        sim.camera.save_frame(args.camera_preview)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if error or (args.headless and not sim.complete):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
