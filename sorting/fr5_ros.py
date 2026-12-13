"""Lockstep ROS 2 processes for the offline FR5 contact simulation."""

from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
import json
import os
import subprocess
import sys
import time

from .fr5_ik import CartesianIK, IKError
from .fr5_scene import BELT_CAMERA, create_scene
from .fr5_sim import mujoco, np
from .fr5_vision import HEIGHT, LABELS, WIDTH, annotated_frame, belt_points, project_boxes
from .fr5_sorting import FR5Planner
from .tracking import PickPlan, Track, Tracker

# Debian ROS packages also use system dependencies such as python3-empy.
sys.path.append("/usr/lib/python3/dist-packages")
import rclpy
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String


def message(**fields):
    return String(data=json.dumps(fields, allow_nan=False, separators=(",", ":")))


def tracks(values):
    return {row["id"]: Track(**row) for row in values}


def publish_reply(pub, msg):
    # Graph discovery can precede a matched DDS reader, especially on restart.
    deadline = time.monotonic() + 4
    while not pub.get_subscription_count():
        if not rclpy.ok():
            return
        if time.monotonic() > deadline:
            raise RuntimeError(f"No matched reader for {pub.topic_name}")
        time.sleep(.01)
    pub.publish(msg)


def respond(node, request, reply, handler):
    pub = node.create_publisher(String, reply, 4)

    def process(msg):
        item = json.loads(msg.data)
        seq = item.pop("seq")
        publish_reply(pub, message(seq=seq, **handler(**item)))

    node.create_subscription(String, request, process, 4)


def camera(node, model, stack):
    data = mujoco.MjData(model)
    renderer = stack.enter_context(mujoco.Renderer(model, height=HEIGHT, width=WIDTH))
    pub = node.create_publisher(Image, "image_raw", 2)

    def render(msg):
        state = json.loads(msg.data)
        data.qpos[:] = state["qpos"]
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera=BELT_CAMERA)
        image = Image(height=HEIGHT, width=WIDTH, encoding="rgb8", step=3*WIDTH,
                      data=renderer.render().tobytes())
        image.header.frame_id = BELT_CAMERA
        image.header.stamp.sec, image.header.stamp.nanosec = divmod(state["seq"], 10**9)
        publish_reply(pub, image)

    node.create_subscription(String, "scene", render, 2)


def yolo(node, stack):
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    worker = subprocess.Popen(
        [".venv-fr5/bin/python", "-m", "sorting.fr5_inference",
         "models/fr5-yolo11n.pt", os.environ["FR5_DEVICE"]],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)

    def close():
        worker.terminate()
        try:
            worker.wait(timeout=3)
        except subprocess.TimeoutExpired:
            worker.kill()
            worker.wait()

    stack.callback(close)
    pub = node.create_publisher(String, "detections", 4)

    preview = node.create_publisher(Image, "image_detected", 2)

    def infer(image):
        if (image.height, image.width, image.encoding, image.step, len(image.data)) != (
                HEIGHT, WIDTH, "rgb8", WIDTH*3, HEIGHT*WIDTH*3):
            raise ValueError("Expected a packed FR5 RGB frame")
        frame = bytes(image.data)
        worker.stdin.write(frame)
        worker.stdin.flush()
        line = worker.stdout.readline()
        if not line:
            raise RuntimeError("YOLO worker stopped. Check .venv-fr5, device and weights")
        stamp = image.header.stamp
        rows = json.loads(line)
        publish_reply(pub, message(seq=stamp.sec*10**9+stamp.nanosec, boxes=rows))
        if preview.get_subscription_count():
            rgb = np.frombuffer(frame, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
            boxes = [(LABELS[int(cls)], int(x), int(y), int(u), int(v))
                     for x, y, u, v, confidence, cls in rows]
            overlay = annotated_frame(rgb, boxes)
            preview.publish(Image(header=image.header, height=HEIGHT, width=WIDTH,
                                  encoding="rgb8", step=WIDTH*3, data=overlay.tobytes()))

    node.create_subscription(Image, "image_raw", infer, 2)


def tracking(node, model):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    points = belt_points(model, data)
    tracker = Tracker()

    def update(boxes, stamp, epoch, active, reset):
        nonlocal tracker
        if reset:
            tracker = Tracker()
        # The simulator retires a track after physical grip confirmation.
        for key in set(tracker.tracks).difference(active):
            tracker.tracks.pop(key)
        detections, _ = project_boxes(boxes, points, stamp)
        tracker.update(detections, stamp, epoch)
        return dict(tracks=[asdict(t) for t in tracker.tracks.values()],
                    labels=[d.label for d in detections], epoch=tracker.epoch)

    respond(node, "observations", "tracks", update)


def planning(node):
    def plan(action, **values):
        if action == "select":
            planner = FR5Planner(**values["config"])
            selected = planner.select_approach_target(
                tracks(values["tracks"]), values["now"], values["tcp"])
            return dict(target=selected.id if selected else None)
        if action != "intercept":
            raise ValueError(action)
        values["track"] = Track(**values["track"])
        return dict(plan=asdict(FR5Planner().intercept(**values)))

    respond(node, "planning_request", "pick_plan", plan)


def controller(node, model):
    ik = CartesianIK(model)

    def solve(position, seed):
        try:
            return dict(joints=ik.solve(position, seed).tolist())
        except IKError as error:
            return dict(error=str(error))

    respond(node, "tcp_target", "joint_target", solve)


CHANNELS = {"scene": "detections", "observations": "tracks",
            "planning_request": "pick_plan", "tcp_target": "joint_target"}


class Bus:
    """One outstanding transaction. Physics never advances on a missing response."""

    def __init__(self, node):
        self.node = node
        self.clock = node.create_publisher(Clock, "/clock", 2)
        self.joints = node.create_publisher(JointState, "joint_states", 2)
        self.calls = Counter()
        self.seq = 0
        self.pending = self.answer = None
        self.publishers = {}
        for request, reply in CHANNELS.items():
            self.publishers[request] = node.create_publisher(String, request, 4)
            node.create_subscription(String, reply, lambda msg, r=reply: self.receive(r, msg), 4)

    def receive(self, topic, msg):
        answer = json.loads(msg.data)
        if (topic, answer["seq"]) == self.pending:
            self.answer = answer

    def ready(self):
        deadline = time.monotonic()+30
        while True:
            missing = [name for name, pub in self.publishers.items() if not pub.get_subscription_count()]
            missing += [name for name in (*CHANNELS.values(), "image_raw")
                        if self.node.count_publishers(name) != 1]
            if not self.node.count_subscribers("image_raw"):
                missing.append("yolo")
            if not missing:
                return
            if time.monotonic() > deadline:
                raise RuntimeError(f"ROS discovery timeout or duplicate nodes: {missing}")
            rclpy.spin_once(self.node, timeout_sec=.05)

    def call(self, topic, **fields):
        self.seq += 1
        seq = fields.pop("stamp_ns", self.seq)
        self.pending = (CHANNELS[topic], seq)
        self.answer = None
        self.publishers[topic].publish(message(seq=seq, **fields))
        deadline = time.monotonic() + (30 if not self.calls[topic] else 5)
        while self.answer is None:
            if time.monotonic() >= deadline:
                raise RuntimeError(f"ROS timeout waiting for {self.pending}")
            rclpy.spin_once(self.node, timeout_sec=.1)
        self.calls[topic] += 1
        return self.answer


class Sensors:
    def __init__(self, bus, model):
        self.names = [model.joint(i).name for i in range(8)]
        self.bus = bus
        self.reset()

    def reset(self):
        self.labels = Counter()
        self.frames = self.accepted = 0

    def capture(self, data):
        self.frames += 1
        stamp = round(data.time*1e9)
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(stamp, 10**9)
        self.bus.clock.publish(clock)
        joints = JointState(name=self.names, position=data.qpos[:8].tolist(),
                            velocity=data.qvel[:8].tolist())
        joints.header.stamp = clock.clock
        self.bus.joints.publish(joints)
        return self.bus.call("scene", stamp_ns=stamp,
                             qpos=data.qpos.tolist())["boxes"]

    def report(self):
        return dict(frames=self.frames, processed=self.accepted, detections=dict(self.labels),
                    ros_replies=dict(self.bus.calls), device=os.environ["FR5_DEVICE"])

    def close(self):
        pass


class RemoteTracker:
    def __init__(self, camera):
        self.camera = camera
        self.tracks = {}
        self.epoch = -1

    def update(self, boxes, stamp, epoch):
        reply = self.camera.bus.call("observations", boxes=boxes, stamp=stamp, epoch=epoch,
                                     active=list(self.tracks), reset=self.epoch == -1)
        self.epoch = reply["epoch"]
        self.tracks = tracks(reply["tracks"])
        self.camera.labels.update(reply["labels"])
        self.camera.accepted += 1


class RemotePlanner(FR5Planner):
    def __init__(self, bus, config):
        super().__init__(**config)
        self.config = config
        self.bus = bus

    def select_approach_target(self, current, now, arm_xy):
        reply = self.bus.call("planning_request", action="select", config=self.config,
                              tracks=[asdict(t) for t in current.values()], now=now, tcp=arm_xy)
        return current.get(reply["target"])

    def intercept(self, track, stamp, epoch, velocity):
        reply = self.bus.call("planning_request", action="intercept", track=asdict(track),
                              stamp=stamp, epoch=epoch, velocity=velocity)
        return PickPlan(**reply["plan"])


class RemoteIK:
    def __init__(self, bus):
        self.bus = bus

    def solve(self, position, seed, qpos):
        reply = self.bus.call("tcp_target", position=position.tolist(), seed=seed.tolist())
        if "error" in reply:
            raise IKError(reply["error"])
        target = np.asarray(reply["joints"])
        if target.shape != (6,) or not np.isfinite(target).all():
            raise RuntimeError("Invalid joint command")
        return target


def simulation(node):
    from .fr5_sorting import main as sort

    bus = Bus(node)
    bus.ready()
    motion = None
    if os.getenv("FR5_MOVEIT") == "1":
        from .fr5_moveit import MoveIt
        motion = MoveIt(node)

    def connect(sim):
        if motion is not None:
            motion.reset(sim, os.getenv("FR5_BLOCKED") == "true")
            sim.motion = motion
        sim.vision = "ros2-yolo"
        bus.calls.clear()
        sim.camera = Sensors(bus, sim.model)
        sim.tracker = RemoteTracker(sim.camera)
        sim.ik = RemoteIK(bus)
        sim.planner = RemotePlanner(bus, vars(sim.planner).copy())
        sim.events.clear()
        sim.log("ROS 2 camera, YOLO, tracking, planning and IK connected")

    sort(connect=connect)


def main():
    role = sys.argv.pop(1)
    rclpy.init(args=[])
    node = rclpy.create_node(role, namespace="/fr5")
    try:
        with ExitStack() as stack:
            if role == "simulation":
                return simulation(node)
            if role == "yolo":
                yolo(node, stack)
            elif role == "planner":
                planning(node)
            else:
                xml, _ = create_scene(int(os.environ["FR5_SEED"]),
                                      int(os.environ["FR5_COUNT"]), "contact")
                model = mujoco.MjModel.from_xml_string(xml)
                if role == "camera":
                    camera(node, model, stack)
                elif role == "tracker":
                    tracking(node, model)
                elif role == "controller":
                    controller(node, model)
                else:
                    raise ValueError(role)
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        # Lyrical can invalidate the wait set during coordinated SIGINT.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
