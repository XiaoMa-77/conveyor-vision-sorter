"""Offline FR5 contact experiment. No robot SDK, GPIO or live camera."""

import argparse
from collections import deque
from concurrent.futures import Future
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from .belt import BeltController
from .servo import CycleConfig, DynamicPickCycle, PickCancelled
from .supervisor import SortSupervisor
from .tracking import Detection, InterceptPlanner
from .vision import WristPose, WristProjector

# Illustrative station in mm. Never export these poses to a controller.
HOME = [-465.0, 0.0, 166.0, 180.0, 0.0, 0.0]
CASES = (
    "apple",
    "orange",
    "reverse",
    "estop",
    "camera_loss",
    "belt_loss",
    "no_grip",
    "held_estop",
    "no_release",
    "grip_fault",
    "round_trip",
    "zero_friction",
)


def ik(pose):
    """One elbow branch for a downward parallel jaw. No general-purpose robot IK."""
    x, y, z = np.asarray(pose[:3]) / 1000
    if list(pose[3:]) != HOME[3:]:
        raise ValueError("only the simulated downward orientation is supported")
    r = math.sqrt(x * x + y * y - 0.102**2)
    q1 = math.atan2(-y, -x) - math.atan2(0.102, r)
    a, b = r - 0.102, 0.152 - z - 0.230 - 0.100
    q3 = math.acos((a * a + b * b - 0.425**2 - 0.395**2) / (2 * 0.425 * 0.395))
    q2 = math.atan2(b, a) - math.atan2(0.395 * math.sin(q3), 0.425 + 0.395 * math.cos(q3))
    return np.array([q1, q2, q3, -math.pi / 2 - q2 - q3, -math.pi / 2, math.pi / 2 + q1])


class SimExecutor:
    """The virtual jaw command only changes actuator inputs. Contact takes time."""

    def submit(self, fn, value):
        future = Future()
        future.set_result(fn(value))
        return future

    def shutdown(self, **kwargs):
        pass


class WristSensor:
    """Sparse synthetic RGB-D, sampling the first visible surface, including occlusion.

    The tracker never receives a body ID, label or position from the simulator.
    Optical pose and focal length are assumptions for this fixture.
    """

    def __init__(self, model):
        lens = model.site("optical")
        hand_eye = np.eye(4)
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, lens.quat)
        hand_eye[:3, :3] = rot.reshape(3, 3)
        hand_eye[:3, 3] = lens.pos * 1000
        self.exposure = None
        self.projector = WristProjector(
            [[300, 0, 320], [0, 300, 180], [0, 0, 1]],
            hand_eye,
            lambda stamp: self.exposure,
            registered=True,
            max_pose_skew_s=0.004,
        )
        u, v = np.meshgrid(np.arange(4, 640, 8), np.arange(4, 360, 8))
        pixels = np.stack([u.ravel(), v.ravel(), np.ones(u.size)], axis=1)
        directions = pixels @ np.linalg.inv(self.projector.K).T
        self.rays = directions / np.linalg.norm(directions, axis=1, keepdims=True)
        self.hits = np.empty(u.size, dtype=np.int32)
        self.dist = np.empty(u.size)
        self.frames = 0

    def capture(self, m, d, stamp):
        lens = d.site("optical")
        rays = self.rays @ lens.xmat.reshape(3, 3).T
        mj.mj_multiRay(
            m,
            d,
            lens.xpos,
            rays.ravel(),
            None,
            True,
            -1,
            self.hits,
            self.dist,
            None,
            len(rays),
            1.0,
        )
        pose = np.eye(4)
        pose[:3, :3] = d.body("flange").xmat.reshape(3, 3)
        pose[:3, 3] = d.body("flange").xpos * 1000
        self.exposure = WristPose(stamp, pose)
        valid = (self.hits >= 0) & (self.dist > 0.05)
        rgb = m.geom_rgba[self.hits[valid], :3]
        cloud = self.rays[valid] * self.dist[valid, None] * 1000
        return self.detect(rgb, cloud, stamp)

    def detect(self, rgb, cloud, stamp):
        # Flat material colors, one spherical object per class. Reconstruct
        # center from the visible surface rather than using the front depth.
        r, g, b = rgb.T
        detections = []
        for label, mask in (
            ("apple", (r > 0.74) & (g < 0.2) & (b < 0.12)),
            ("orange", (r > 0.95) & (g > 0.4) & (g < 0.51) & (b < 0.08)),
        ):
            points = cloud[mask]
            if len(points) < 12:
                continue
            A = np.column_stack((2 * points, np.ones(len(points))))
            rhs = np.sum(points**2, axis=1)
            params, _, rank, _ = np.linalg.lstsq(A, rhs, rcond=None)
            center = params[:3]
            radius_sq = params[3] + center @ center
            if rank < 4 or not 25**2 < radius_sq < 40**2:
                continue
            residual = np.linalg.norm(points - center, axis=1) - math.sqrt(radius_sq)
            if np.max(np.abs(residual)) > 2:
                continue
            x, y, z, _ = self.projector.transform_at(stamp) @ np.r_[center, 1.0]
            detections.append(Detection(label, float(x), float(y), stamp, 0.98, float(z)))
        self.frames += bool(detections)
        return detections


class Trial:
    period = 0.008

    def __init__(self, case, speed=50.0, on_frame=None):
        if case not in CASES or not math.isfinite(speed) or not 25 <= speed <= 100:
            raise ValueError("unknown case or invalid simulated speed")
        scene = Path(__file__).with_name("fr5.xml")
        if case == "round_trip":
            # A flat-bottomed parcel for testing the two beams independently of grasping.
            from xml.etree import ElementTree as ET

            root = ET.parse(scene).getroot()
            root.find(".//geom[@name='fruit']").attrib.update(type="box", size=".03 .03 .03")
            m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        else:
            m = mj.MjModel.from_xml_path(str(scene))
        if case == "zero_friction":
            # A lower friction value alone can be masked by contact mixing.
            for pad in ("padL", "padR"):
                g = m.geom(pad)
                g.priority[0] = 2
                g.condim[0] = 1
                g.friction[:] = 0
        self.lift_forces = None
        self.model = m
        self.data = d = mj.MjData(m)
        self.case, self.on_frame = case, on_frame
        self.label = "orange" if case == "orange" else "apple"
        self.sign = -1 if case == "orange" else 1
        self.speed = speed / 1000
        d.qpos[:6] = d.ctrl[:6] = ik(HOME)
        d.qpos[10] = -0.145 * self.sign
        if self.label == "orange":
            m.geom("fruit").rgba[:] = [0.98, 0.48, 0.05, 1]
        mj.mj_forward(m, d)
        self.belt = BeltController()
        self.belt.start(self.sign, 0.0)
        self.stage = "idle"
        self.cycle = None
        self.steps = self.commands = 0
        self.sensor = WristSensor(m)
        self.frames = deque()
        self.jaw_log = []
        self.stopped = self.injected = self.active = False
        self.peak_z = self.max_speed = self.max_error = 0.0
        self.close_error = None
        self.initial_y = float(d.qpos[10])
        self.travel_mm = 0.0
        self.belt_joint = m.joint("feed").qposadr[0]
        self.fruit_geom = m.geom("fruit").id
        self.allowed_contacts = {
            m.geom(name).id for name in ("surface", "padL", "padR", self.label + "_base")
        }
        self.min_limit_margin = math.inf
        self.collisions = set()
        self.cfg = CycleConfig(
            tuple(HOME[3:]),
            (0, 0, 0),
            (0, 0, 1),
            134,
            (-660, -395, 20),
            (-200, 395, 210),
            approach_s=1.3,
            descend_s=0.75,
            close_s=0.34,
            lift_s=0.8,
            transfer_s=1.6,
            release_s=0.46,
            max_tcp_speed_mm_s=480,
        )
        routes = {}
        for label in ("apple", "orange"):
            bx, by = d.body(label).xpos[:2] * 1000
            above = [bx, by, 166.0, *HOME[3:]]
            routes[label] = ([above, [bx, by, 73.0, *HOME[3:]], above, HOME], 1)
        self.supervisor = SortSupervisor(
            self,
            InterceptPlanner(
                xmin=-610,
                xmax=-460,
                ymin=-300,
                ymax=300,
                settle=self.cfg.approach_s + self.cfg.descend_s,
            ),
            self.make_cycle,
            routes,
            self.recover_empty,
            self.stop_system,
            clock=self,
        )

    def make_cycle(self, label, snapshot):
        self.cycle = DynamicPickCycle(
            self,
            self.jaw,
            snapshot,
            self.cfg,
            self.gripped,
            self.released,
            clock=self,
            executor=SimExecutor(),
        )
        return self.cycle

    def monotonic(self):
        return self.steps / 1000

    def sleep(self, seconds):
        for _ in range(round(seconds * 1000)):
            self.step()

    def pose(self):
        return [*(self.data.site("tcp").xpos * 1000), *HOME[3:]]

    def servo_start(self):
        self.active = True

    def servo(self, pose):
        if not self.active or self.stopped:
            raise RuntimeError("command after stop")
        target = ik(pose)
        lo, hi = self.model.jnt_range[:6].T
        if np.any(target <= lo) or np.any(target >= hi):
            raise PickCancelled("simulated joint limit")
        self.data.ctrl[:6] = target
        self.commands += 1
        self.max_error = max(self.max_error, math.dist(pose[:3], self.pose()[:3]))

    def servo_end(self):
        self.active = False

    def stop(self):
        self.active = False
        self.data.ctrl[:6] = self.data.qpos[:6]

    def stop_system(self):
        self.stopped = True
        self.stop()
        self.belt.stop("supervisor stop")
        self.data.ctrl[8] = 0.0

    def recover_empty(self):
        # No guessed retreat. Both the simulated cell and dispatch stay stopped.
        self.stop_system()
        raise PickCancelled("simulated reversal: no calibrated retreat")

    def jaw(self, close):
        self.jaw_log.append(close)
        if close:
            fruit = self.data.body("fruit").xpos * 1000
            self.close_error = round(math.dist(self.pose()[:3], fruit), 3)
            self.travel_mm = round(abs(fruit[1] - self.initial_y * 1000), 2)
        elif self.case == "no_release":
            return
        self.data.ctrl[6:8] = 0.023 if close and self.case != "no_grip" else 0.0

    def contacts(self):
        fruit = self.model.geom("fruit").id
        return {
            self.model.geom(int(a if b == fruit else b)).name
            for a, b in self.data.contact.geom
            if fruit in (a, b)
        }

    def gripped(self):
        if self.case == "grip_fault" and self.cycle.stage == "transfer":
            self.injected = True
            return False
        forces = {"padL": 0.0, "padR": 0.0}
        wrench = np.zeros(6)
        for index, (a, b) in enumerate(self.data.contact.geom):
            if self.fruit_geom not in (a, b):
                continue
            name = self.model.geom(int(b if a == self.fruit_geom else a)).name
            if name in forces:
                mj.mj_contactForce(self.model, self.data, index, wrench)
                forces[name] += float(wrench[0])
        if self.cycle.stage == "lift":
            self.lift_forces = [round(v, 4) for v in forces.values()]
        return (
            self.data.body("fruit").xpos[2] > (0.11 if self.cycle.stage == "lift" else 0.045)
            and min(forces.values()) > 0.05
        )

    def released(self):
        delta = self.data.body("fruit").xpos - self.data.body(self.label).xpos
        return bool(
            np.all(np.abs(delta[:2]) < 0.047)
            and 0.027 < delta[2] < 0.038
            and self.label + "_base" in self.contacts()
            and not ({"padL", "padR"} & self.contacts())
            and np.linalg.norm(self.data.qvel[9:12]) < 0.01
        )

    def blocked(self, name):
        # Beam runs across the belt from the physical sensor toward +X.
        d = self.data
        hit = np.empty(1, dtype=np.int32)
        distance = mj.mj_ray(
            self.model, d, d.geom(name).xpos, np.array([1.0, 0.0, 0.0]), None, False, -1, hit
        )
        return 0 <= distance <= 0.22

    def step(self):
        self.steps += 1
        d, m, now = self.data, self.model, self.monotonic()
        if self.cycle:
            self.stage = self.cycle.stage
        if (
            self.stage == "descend"
            and not self.injected
            and self.case in ("reverse", "estop", "camera_loss", "belt_loss")
        ):
            self.injected = True
        if self.stage == "transfer" and self.case == "held_estop":
            self.injected = True
        if self.steps % 10 == 0:
            self.belt.tick(
                now,
                front=self.blocked("sensor1") or (self.injected and self.case == "reverse"),
                rear=self.blocked("sensor2"),
                estop=self.injected and self.case in ("estop", "held_estop"),
            )
            if not (self.injected and self.case == "belt_loss"):
                self.supervisor.update_belt(self.belt.status())
        forward, reverse = self.belt.outputs
        if forward and reverse:
            raise RuntimeError("conflicting belt outputs")
        d.ctrl[8] = (int(forward) - int(reverse)) * self.speed
        # A treadmill recirculates. Recenter only its flat surface, retaining
        # tangential velocity. Fruit motion always comes from dynamic contacts.
        d.qpos[self.belt_joint] = 0.0
        mj.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or abs(d.time - now) > 1e-6 or np.any(d.warning.number):
            raise RuntimeError("MuJoCo integration failed")
        xyz = d.body("fruit").xpos * 1000
        self.peak_z = max(self.peak_z, float(xyz[2]))
        self.max_speed = max(self.max_speed, float(np.max(np.abs(d.qvel[:6]))))
        lo, hi = m.jnt_range[:6].T
        self.min_limit_margin = min(
            self.min_limit_margin, float(min(np.min(d.qpos[:6] - lo), np.min(hi - d.qpos[:6])))
        )
        for a, b in d.contact.geom:
            other = a if b == self.fruit_geom else b
            if self.fruit_geom not in (a, b) or other not in self.allowed_contacts:
                self.collisions.add((int(a), int(b)))
        if (
            self.steps % 40 == 0
            and self.stage in ("idle", "approach", "descend", "close")
            and not (self.injected and self.case == "camera_loss")
        ):
            observations = self.sensor.capture(m, d, now)
            self.frames.append((now, self.supervisor.capture_epoch(), observations))
        while self.frames and now - self.frames[0][0] >= 0.039999:
            stamp, epoch, observations = self.frames.popleft()
            self.supervisor.update_detections(observations, stamp, epoch)
        if self.on_frame and self.steps % 40 == 0:
            self.on_frame(self)

    def round_trip(self):
        self.stage = "transport"
        changes = []
        old = self.belt.direction
        while self.monotonic() < min(65.0, 1.4 / self.speed + 2) and len(changes) < 4:
            self.step()
            if self.belt.direction != old:
                old = self.belt.direction
                changes.append(
                    (old, self.monotonic(), round(float(self.data.body("fruit").xpos[1]) * 1000, 2))
                )
        self.sleep(0.35)
        final_y = float(self.data.body("fruit").xpos[1]) * 1000
        self.stop_system()
        self.sleep(0.15)
        passed = (
            [c[0] for c in changes] == [0, -1, 0, 1]
            and changes[0][2] > 300
            and changes[2][2] < -300
            and final_y > changes[-1][2] + 5
            and all(changes[i + 1][1] - changes[i][1] >= self.belt.dead_time - 1e-6 for i in (0, 2))
            and not self.collisions
            and self.belt.outputs == (False, False)
            and abs(self.data.qvel[self.model.joint("feed").dofadr[0]]) < 0.001
        )
        return dict(
            case=self.case,
            passed=bool(passed),
            speed_mm_s=self.speed * 1000,
            seconds=self.monotonic(),
            transitions=changes,
            unexpected_contacts=sorted(self.collisions),
            outcome=self.belt.mode.value,
        )

    def run(self):
        if self.case == "round_trip":
            return self.round_trip()
        self.sleep(0.32)
        try:
            outcome = self.supervisor.run_one()["status"]
        except PickCancelled as exc:
            outcome = str(exc)
        self.sleep(0.15)
        expected = {
            "reverse": "simulated reversal: no calibrated retreat",
            "estop": "belt stopped, faulted, or telemetry stale",
            "camera_loss": "reserved target lost, replaced, or stale",
            "belt_loss": "belt stopped, faulted, or telemetry stale",
            "no_grip": "physical grasp confirmation failed or unavailable",
            "held_estop": "belt stopped, faulted, or telemetry stale",
            "no_release": "physical release not confirmed",
            "grip_fault": "grip lost in transfer",
            "zero_friction": "physical grasp confirmation failed or unavailable",
        }
        counts = self.supervisor.counts
        if self.case in expected:
            allowed = {
                "no_grip": [True],
                "zero_friction": [True],
                "grip_fault": [True],
                "held_estop": [True],
                "no_release": [True, False],
            }
            ok = (
                outcome == expected[self.case]
                and self.stopped
                and not sum(counts.values())
                and self.supervisor.requires_recovery
                and self.jaw_log == allowed.get(self.case, [])
                and (self.case != "zero_friction" or self.peak_z < 110)
            )
        else:
            ok = (
                outcome == "sorted"
                and self.released()
                and counts[self.label] == 1
                and self.jaw_log == [True, False]
                and self.peak_z > 110
                and self.travel_mm > 0
                and math.dist(self.pose()[:3], HOME[:3]) < 3
            )
        return dict(
            case=self.case,
            passed=bool(
                ok and not self.collisions and self.max_speed < 3.15 and self.min_limit_margin > 0
            ),
            min_limit_margin_rad=round(self.min_limit_margin, 4),
            speed_mm_s=self.speed * 1000,
            outcome=outcome,
            seconds=self.monotonic(),
            visual_hits=self.sensor.frames,
            peak_height_mm=round(self.peak_z, 2),
            peak_joint_rad_s=round(self.max_speed, 3),
            fruit_travel_mm=self.travel_mm,
            close_gap_mm=self.close_error,
            lift_pad_forces_n=self.lift_forces,
            peak_command_gap_mm=round(self.max_error, 2),
            unexpected_contacts=sorted(self.collisions),
            jaw_commands=self.jaw_log,
            counts=counts,
            recovery=self.supervisor.requires_recovery,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, action="append")
    parser.add_argument(
        "--speed", type=float, action="append", help="25–100 mm/s, repeat for a sweep"
    )
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if args.report and args.report.suffix.lower() != ".json":
        parser.error("--report requires a JSON filename")
    results = [
        Trial(case, speed).run() for speed in (args.speed or [50]) for case in (args.case or CASES)
    ]
    report = json.dumps(
        {
            "mujoco": mj.__version__,
            "model": "FR5 proxy",
            "calibrated": False,
            "vision": "640x360 sparse pinhole rays at 8px stride, flat colors and sphere fit",
            "timestep_s": 0.001,
            "control_period_s": Trial.period,
            "cases": results,
        },
        indent=2,
    )
    print(report)
    if args.report:
        args.report.write_text(report + "\n", encoding="utf-8")
    return 0 if all(item["passed"] for item in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
