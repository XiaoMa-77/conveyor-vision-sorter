"""Fetch a pinned official FR5 V6 model and build a local MuJoCo scene.

The upstream assets have no completed license declaration. Keep downloaded
and converted assets in .runtime (gitignored), with their source manifest.
"""

import hashlib
import json
import math
from pathlib import Path
from urllib.request import Request, urlopen
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".runtime" / "fr5"
REVISION = "eea6fb85abd4f3d6beb5913eaab37bf2161a220b"
REPO = "https://github.com/FAIR-INNOVATION/frcobot_ros2"
RAW = f"https://raw.githubusercontent.com/FAIR-INNOVATION/frcobot_ros2/{REVISION}"
LINKS = ("base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3")
HOME_DEG = (0, -90, 90, -90, -90, 0)


def quaternion(rpy: str) -> str:
    """URDF fixed-axis roll/pitch/yaw to MuJoCo w/x/y/z quaternion."""
    r, p, y = (float(v) / 2 for v in rpy.split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return " ".join(str(v) for v in (
        cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy,
    ))


def origin(element):
    item = element.find("origin")
    return {"pos": item.get("xyz", "0 0 0"),
            "quat": quaternion(item.get("rpy", "0 0 0"))}


def build_scene(urdf: Path, destination: Path):
    robot = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    scene = ET.Element("mujoco", model="FR5 V6 - stage 1")
    ET.SubElement(scene, "compiler", angle="radian", meshdir="meshes")
    ET.SubElement(scene, "option", timestep="0.002", integrator="implicitfast")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", offwidth="1280", offheight="900")
    ET.SubElement(visual, "headlight", diffuse="0.7 0.7 0.7", ambient="0.4 0.4 0.4")
    ET.SubElement(scene, "statistic", center="-0.15 0 0.45", extent="1.3")
    defaults = ET.SubElement(scene, "default")
    ET.SubElement(defaults, "joint", damping="2", armature="0.05")
    ET.SubElement(defaults, "geom", friction="0.8 0.02 0.002")
    assets = ET.SubElement(scene, "asset")
    ET.SubElement(assets, "texture", name="sky", type="skybox", builtin="gradient",
                  rgb1="0.12 0.18 0.27", rgb2="0.025 0.04 0.07", width="512", height="3072")
    for name in links:
        ET.SubElement(assets, "mesh", name=name, file=f"{name}.STL")
    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 3", dir="0 0 -1", directional="true")
    ET.SubElement(world, "geom", name="floor", type="plane", pos="0 0 -0.05", size="2 2 0.1", rgba="0.12 0.17 0.23 1")
    # A low mounting plate; robot-base origin remains exactly at z=0.
    ET.SubElement(world, "geom", name="mount", type="box", pos="0 0 -0.025", size="0.12 0.12 0.025", rgba="0.25 0.3 0.35 1")
    bodies = {}
    for name, link in links.items():
        joint = joints.get(name)
        parent = world if joint is None else bodies[joint.find("parent").get("link")]
        body = ET.SubElement(parent, "body", name=name, **({} if joint is None else origin(joint)))
        bodies[name] = body
        inertia = link.find("inertial")
        tensor = inertia.find("inertia")
        if any(float(v) != 0 for v in inertia.find("origin").get("rpy", "0 0 0").split()):
            raise ValueError("Nonzero inertial rotation needs tensor transformation")
        ET.SubElement(body, "inertial", mass=inertia.find("mass").get("value"),
                      fullinertia=" ".join(tensor.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")),
                      pos=inertia.find("origin").get("xyz", "0 0 0"))
        if joint is not None:
            limit = joint.find("limit")
            ET.SubElement(body, "joint", name=joint.get("name"), type="hinge",
                          axis=joint.find("axis").get("xyz"), limited="true",
                          range=f"{limit.get('lower')} {limit.get('upper')}")
        # Official STL serves as both appearance and convex collision geometry.
        ET.SubElement(body, "geom", name=name+"_mesh", type="mesh", mesh=name,
                      rgba="0.8 0.86 0.9 1", **origin(link.find("visual")))
    ET.SubElement(bodies["wrist3_link"], "site", name="wrist_reference", pos="0 0 0", size="0.015", rgba="1 0.4 0.1 1")
    # Designed overlap at the fixed-base/J1 bearing is not a collision.
    contact = ET.SubElement(scene, "contact")
    ET.SubElement(contact, "exclude", body1="base_link", body2="shoulder_link")
    actuators = ET.SubElement(scene, "actuator")
    for i, joint in enumerate(robot.findall("joint")):
        limit = joint.find("limit")
        effort = float(limit.get("effort"))
        ET.SubElement(actuators, "position", name=joint.get("name")+"_position", joint=joint.get("name"),
                      kp=str((1000, 2000, 1200, 300, 200, 100)[i]),
                      kv=str((80, 150, 100, 25, 20, 10)[i]),
                      ctrllimited="true", ctrlrange=f"{limit.get('lower')} {limit.get('upper')}",
                      forcelimited="true", forcerange=f"{-effort} {effort}")
    # Gravity compensation is a stage-one controller aid, not a motor model.
    for body in bodies.values():
        body.set("gravcomp", "1")
    keys = ET.SubElement(scene, "keyframe")
    home = " ".join(str(math.radians(v)) for v in HOME_DEG)
    ET.SubElement(keys, "key", name="home", qpos=home, ctrl=home)
    ET.indent(scene)
    ET.ElementTree(scene).write(destination, encoding="utf-8", xml_declaration=True)


def main():
    CACHE.mkdir(parents=True, exist_ok=True)
    sources = {"fr5.urdf": "fairino_description/urdf/fairino5_v6.urdf",
               "upstream-package.xml": "fairino_description/package.xml"}
    sources.update({f"meshes/{name}_link.STL": f"fairino_description/meshes/fairino5_v6/{name}_link.STL" for name in LINKS})
    records = []
    for local, remote in sources.items():
        destination = CACHE / local
        destination.parent.mkdir(parents=True, exist_ok=True)
        # Always fetch the pinned source, so stale or modified cache cannot be
        # silently labelled as the official revision.
        req = Request(f"{RAW}/{remote}", headers={"User-Agent": "conveyor-vision-sorter"})
        with urlopen(req, timeout=60) as response:
            data = response.read()
        destination.write_bytes(data)
        records.append({"file": local, "url": f"{RAW}/{remote}", "sha256": hashlib.sha256(data).hexdigest()})
        print(f"Downloaded {local}")
    build_scene(CACHE / "fr5.urdf", CACHE / "scene.xml")
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(CACHE / "scene.xml"))
    if model.nq != 6 or model.nu != 6:
        raise RuntimeError("Expected six FR5 joints and six actuators")
    manifest = {"repository": REPO, "revision": REVISION,
                "model": "fairino5_v6 (standard FR5 V6, not FR5C/FR5WML)",
                "upstream_license": "Unspecified: package.xml contains TODO: License declaration",
                "generated_scene_sha256": hashlib.sha256((CACHE / "scene.xml").read_bytes()).hexdigest(),
                "files": records}
    (CACHE / "source.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    print(f"Ready: {CACHE / 'scene.xml'} ({model.nq} joints)")


if __name__ == "__main__":
    main()
