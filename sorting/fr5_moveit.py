"""MoveIt services for offline transfer/return and sampled collision checks."""

import numpy as np
import mujoco
import rclpy
from geometry_msgs.msg import Point, Pose, Vector3
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .fr5_scene import RADIUS, COLORS


NAMES = [f"j{i}" for i in range(1, 7)] + ["jaw_0", "jaw_1"]


def state(q, carrying):
    result = RobotState(joint_state=JointState(name=NAMES, position=list(map(float, q[:8]))))
    if carrying:
        obj = CollisionObject(id="fruit_in_grip", operation=CollisionObject.ADD)
        obj.header.frame_id = "palm"
        obj.pose.orientation.w = 1.
        obj.pose.position.z = .120 + MoveIt.clearance
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[RADIUS])]
        pose = Pose()
        pose.orientation.w = 1.
        obj.primitive_poses = [pose]
        result.attached_collision_objects = [AttachedCollisionObject(
            link_name="palm", object=obj, touch_links=["finger_0", "finger_1"])]
    return result


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


class MoveIt:
    # Fingertips extend 25 mm below TCP; fruit radius is 24 mm.
    clearance = .004

    def __init__(self, node):
        self.node = node
        self.clients = {}
        for service, name in ((ApplyPlanningScene, "/apply_planning_scene"),
                              (GetStateValidity, "/check_state_validity"),
                              (GetMotionPlan, "/plan_kinematic_path")):
            client = node.create_client(service, name)
            if not client.wait_for_service(timeout_sec=25):
                raise RuntimeError(f"Missing MoveIt service {name}")
            self.clients[service] = client
        self.publisher = node.create_publisher(MarkerArray, "workcell", 2)

    def call(self, service, request):
        future = self.clients[service].call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=8)
        if not future.done():
            raise RuntimeError(f"MoveIt timeout: {service.__name__}")
        return future.result()

    def reset(self, sim, blocked):
        self.key = None
        self.markers = []
        self.stats = dict(planner="ompl/RRTConnect", blocked=blocked, checks=0,
                          plans=[], collisions=[])
        self.scratch = mujoco.MjData(sim.model)
        request = ApplyPlanningScene.Request()
        scene = request.scene
        scene.is_diff = scene.robot_state.is_diff = True
        for i in range(sim.model.ngeom):
            geom = sim.model.geom(i)
            if geom.name == "belt_deck" or "_box_" in geom.name:
                self.box(scene, geom.name, geom.pos, 2*geom.size, geom.rgba)
        if blocked:
            self.box(scene, "test_barrier", [-.46, .23, .50], [.55, .16, .15], [1, 0, 0, .8])
        if not self.call(ApplyPlanningScene, request).success:
            raise RuntimeError("MoveIt rejected workcell")
        self.stats["objects"] = [o.id for o in scene.world.collision_objects]
        self.path = Marker(ns="planned_tcp", type=Marker.LINE_STRIP, id=0,
                           color=ColorRGBA(r=.1, g=1., b=.8, a=1.), scale=Vector3(x=.008))
        self.path.header.frame_id = "base_link"
        self.path.pose.orientation.w = 1.

    def box(self, scene, name, position, size, rgba):
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = "base_link"
        obj.pose.orientation.w = 1.
        pose = Pose(position=point(position))
        pose.orientation.w = 1.
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
        obj.primitive_poses = [pose]
        scene.world.collision_objects.append(obj)
        marker = Marker(ns="fixtures", id=len(self.markers), type=Marker.CUBE, pose=pose,
                        scale=Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2])),
                        color=ColorRGBA(r=float(rgba[0]), g=float(rgba[1]),
                                        b=float(rgba[2]), a=float(rgba[3])))
        marker.header.frame_id = "base_link"
        self.markers.append(marker)

    def check(self, q, context, carrying):
        response = self.call(GetStateValidity, GetStateValidity.Request(robot_state=state(q, carrying)))
        self.stats["checks"] += 1
        if not response.valid:
            pairs = [[c.contact_body_1, c.contact_body_2] for c in response.contacts]
            self.stats["collisions"].append(dict(context=context, contacts=pairs))
            raise RuntimeError(f"MoveIt rejected {context}: {pairs}")

    def validate(self, sim):
        carrying = sim.stage in ("transfer", "lower")
        self.check(sim.data.qpos, sim.stage+" measured", carrying)
        self.check([*sim.arm_target, sim.jaw_target, sim.jaw_target], sim.stage, carrying)
        if self.stats["checks"] % 5 < 2:
            markers = self.markers.copy()
            for i, item in enumerate(sim.items):
                r, g, b, a = map(float, COLORS[item.label].split())
                marker = Marker(ns="items", id=i, type=Marker.CUBE if item.label == "other" else Marker.SPHERE,
                                pose=Pose(position=point(sim.position(item))),
                                scale=Vector3(x=2*RADIUS, y=2*RADIUS, z=2*RADIUS),
                                color=ColorRGBA(r=r, g=g, b=b, a=a))
                marker.header.frame_id = "base_link"
                marker.pose.orientation.w = 1.
                markers.append(marker)
            self.path.action = Marker.ADD if self.path.points else Marker.DELETE
            self.publisher.publish(MarkerArray(markers=markers+[self.path]))

    def plan(self, sim, goal):
        q = sim.data.qpos[:8].copy()
        carrying = sim.stage == "transfer"
        self.check([*goal, *q[6:]], sim.stage+" goal", carrying)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = "arm"
        motion.workspace_parameters.header.frame_id = "base_link"
        motion.workspace_parameters.min_corner = Vector3(x=-1.2, y=-1.2, z=-.1)
        motion.workspace_parameters.max_corner = Vector3(x=1.2, y=1.2, z=1.4)
        motion.pipeline_id, motion.planner_id = "ompl", "RRTConnect"
        motion.start_state = state(q, carrying)
        motion.allowed_planning_time = 2.
        motion.num_planning_attempts = 1
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = 1.
        motion.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(angle), tolerance_above=.0001,
                            tolerance_below=.0001, weight=1.)
            for name, angle in zip(NAMES[:6], goal)])]
        result = self.call(GetMotionPlan, request).motion_plan_response
        trajectory = result.trajectory.joint_trajectory
        if result.error_code.val != 1 or list(trajectory.joint_names) != NAMES[:6]:
            raise RuntimeError(f"MoveIt planning failed: {result.error_code.val}")
        self.times = np.array([p.time_from_start.sec+p.time_from_start.nanosec*1e-9
                               for p in trajectory.points])
        self.positions = np.array([p.positions for p in trajectory.points])
        if (len(self.times) < 2 or np.any(np.diff(self.times) <= 0)
                or not np.isfinite(self.positions).all()
                or np.max(abs(self.positions[-1]-goal)) > .001):
            raise RuntimeError("Invalid MoveIt trajectory")
        self.stats["plans"].append(dict(stage=sim.stage, payload=carrying, points=len(self.times),
                                        duration=round(float(self.times[-1]), 4)))
        self.path.points = []
        for joints in self.positions:
            self.scratch.qpos[:6] = joints
            mujoco.mj_forward(sim.model, self.scratch)
            self.path.points.append(point(self.scratch.site_xpos[sim.tcp_id]))

    def follow(self, sim, destination):
        key = (sim.stage, sim.stage_at)
        if self.key != key:
            goal = sim.ik.solve(np.asarray(destination), sim.arm_target, sim.data.qpos)
            self.plan(sim, goal)
            self.key = key
        elapsed = sim.data.time - sim.stage_at
        sim.arm_target = np.array([np.interp(elapsed, self.times, col) for col in self.positions.T])
        return bool(elapsed >= self.times[-1] and np.linalg.norm(sim.tcp-destination) < .012)
