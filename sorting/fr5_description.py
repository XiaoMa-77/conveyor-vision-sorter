"""Build matching MoveIt and RViz descriptions from the local FR5 mesh cache."""

from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".runtime/fr5"


def descriptions():
    robot = ET.parse(CACHE/"fr5.urdf").getroot()
    base = robot.find("link[@name='base_link']")
    base.remove(base.find("inertial"))  # Fixed base, KDL does not accept root inertia.
    for mesh in robot.iter("mesh"):
        mesh.set("filename", (CACHE/"meshes"/Path(mesh.get("filename")).name).as_uri())
    for i, material in enumerate(robot.iter("material")):
        if not material.get("name"):
            material.set("name", f"surface_{i}")

    def add_link(name, parent, joint_name, offset, size, center, axis=None):
        link = ET.SubElement(robot, "link", name=name)
        for tag in ("visual", "collision"):
            element = ET.SubElement(link, tag)
            ET.SubElement(element, "origin", xyz=center)
            ET.SubElement(ET.SubElement(element, "geometry"), "box", size=size)
            if tag == "visual":
                mat = ET.SubElement(element, "material", name=name)
                ET.SubElement(mat, "color", rgba="0.1 0.65 0.7 1")
        joint = ET.SubElement(robot, "joint", name=joint_name, type="prismatic" if axis else "fixed")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=name)
        ET.SubElement(joint, "origin", xyz=offset)
        if axis:
            ET.SubElement(joint, "axis", xyz=axis)
            ET.SubElement(joint, "limit", lower="0", upper="0.032", effort="8", velocity="0.1")

    add_link("palm", "wrist3_link", "tool_mount", "0 0 0.10", "0.096 0.056 0.05", "0 0 0.025")
    for i, sign in enumerate((-1, 1)):
        add_link(f"finger_{i}", "palm", f"jaw_{i}", f"{sign*.058} 0 0",
                 "0.016 0.036 0.09", "0 0 0.10", f"{-sign} 0 0")
    srdf = ET.Element("robot", name=robot.get("name"))
    group = ET.SubElement(srdf, "group", name="arm")
    ET.SubElement(group, "chain", base_link="base_link", tip_link="wrist3_link")
    for joint in robot.findall("joint"):
        ET.SubElement(srdf, "disable_collisions", link1=joint.find("parent").get("link"),
                      link2=joint.find("child").get("link"), reason="Adjacent")
    return ET.tostring(robot, encoding="unicode"), ET.tostring(srdf, encoding="unicode")


def parameters():
    urdf, srdf = descriptions()
    limits = {}
    for i in range(1, 7):
        limits[f"j{i}"] = dict(has_velocity_limits=True, max_velocity=.85,
                                has_acceleration_limits=True, max_acceleration=1.5)
    return dict(robot_description=urdf, robot_description_semantic=srdf,
                robot_description_planning=dict(joint_limits=limits),
                robot_description_kinematics=dict(arm=dict(
                    kinematics_solver="kdl_kinematics_plugin/KDLKinematicsPlugin",
                    kinematics_solver_timeout=.05)),
                planning_pipelines=["ompl"], default_planning_pipeline="ompl",
                allow_trajectory_execution=False, use_sim_time=False,
                moveit_controller_manager="moveit_simple_controller_manager/MoveItSimpleControllerManager",
                octomap_resolution=.02,
                ompl=dict(planning_plugins=["ompl_interface/OMPLPlanner"],
                          request_adapters=["default_planning_request_adapters/"+name
                                            for name in ("CheckStartStateBounds", "CheckStartStateCollision")],
                          response_adapters=["default_planning_response_adapters/"+name
                                             for name in ("AddTimeOptimalParameterization", "ValidateSolution")],
                          planner_configs=dict(RRTConnect=dict(type="geometric::RRTConnect", range=.25)),
                          arm=dict(planner_configs=["RRTConnect"], longest_valid_segment_fraction=.002)))
