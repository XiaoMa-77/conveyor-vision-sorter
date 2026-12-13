"""Build a local sorting scene around the prepared official FR5 model."""

from dataclasses import dataclass
import random
import xml.etree.ElementTree as ET

from .fr5_sim import ROOT


BELT_X = (-0.70, -0.26)
BELT_Y = (-0.38, -0.22)
BELT_TOP = 0.18
RADIUS = 0.024
BOXES = {"apple": (-0.60, 0.23), "orange": (-0.33, 0.23)}
BOX_HALF = 0.10
BOX_FLOOR = 0.10
BOX_TOP = 0.25
COLORS = {"apple": "0.9 0.16 0.23 1", "orange": "1 0.55 0.08 1", "other": "0.18 0.28 0.9 1"}
BELT_CAMERA = "belt_rgb"


@dataclass
class Item:
    name: str
    label: str
    position: tuple
    state: str = "belt"
    released_at: float = 0.0
    destination: str | None = None


def create_scene(seed=7, count=5, grasp_mode="assisted", friction=1.5, jaw_force=8.0):
    if not 2 <= count <= 6:
        raise ValueError("3D scene count must be 2..6")
    source = ROOT / ".runtime" / "fr5" / "scene.xml"
    if not source.is_file():
        raise FileNotFoundError("Run python scripts/prepare_fr5.py first")
    tree = ET.parse(source)
    scene = tree.getroot()
    contact_grasp = grasp_mode == "contact"
    scene.set("model", f"FR5 conveyor sorting - {grasp_mode} grasp")
    scene.remove(scene.find("keyframe"))
    scene.find("compiler").set("meshdir", str(source.parent / "meshes"))
    scene.find("option").set("iterations", "60")
    if contact_grasp:
        scene.find("option").set("cone", "elliptic")
        scene.find("option").set("iterations", "100")
    scene.find("statistic").set("center", "-0.3 -0.03 0.35")
    world = scene.find("worldbody")
    # Fixed camera views the belt from its outer side to reduce wrist occlusion.
    ET.SubElement(world, "camera", name=BELT_CAMERA, pos="-0.48 -0.95 0.854",
                  xyaxes="1 0 0 0 1 1", fovy="28")
    # Belt transport is kinematic no-slip motion; the deck still participates
    # in physical contacts with falling/released objects.
    ET.SubElement(world, "geom", name="belt_deck", type="box", pos="-0.48 -0.3 0.145",
                  size="0.27 0.115 0.035", rgba="0.10 0.18 0.23 1")
    for i in range(12):
        ET.SubElement(world, "geom", name=f"belt_stripe_{i}", type="box",
                      pos=f"{-0.735+i*0.046} -0.3 0.1802", size="0.001 0.112 0.0002",
                      contype="0", conaffinity="0", rgba="0.25 0.4 0.47 1")
    for i, x in enumerate(BELT_X):
        ET.SubElement(world, "geom", name=f"infrared_{i}", type="box", pos=f"{x} -0.43 0.205",
                      size="0.012 0.012 0.025", contype="0", conaffinity="0", rgba="0.1 0.9 0.65 1")
    for label, (x, y) in BOXES.items():
        ET.SubElement(world, "geom", name=label+"_box_floor", type="box",
                      pos=f"{x} {y} {BOX_FLOOR-0.01}", size="0.11 0.11 0.01", rgba=COLORS[label])
        for side in (-1, 1):
            ET.SubElement(world, "geom", name=f"{label}_box_x_{side}", type="box",
                          pos=f"{x+side*0.11} {y} 0.175", size="0.01 0.12 0.075", rgba=COLORS[label])
            ET.SubElement(world, "geom", name=f"{label}_box_y_{side}", type="box",
                          pos=f"{x} {y+side*0.11} 0.175", size="0.10 0.01 0.075", rgba=COLORS[label])
    wrist = world.find(".//body[@name='wrist3_link']")
    # The official wrist3 frame is proximal to its mesh flange, rather than
    # the attachment face. Offset our teaching gripper past that flange.
    tool = ET.SubElement(wrist, "body", name="gripper", pos="0 0 0.10")
    ET.SubElement(tool, "geom", name="gripper_palm", type="box", pos="0 0 0.025",
                  size="0.048 0.028 0.025", mass="0.15", rgba="0.16 0.24 0.3 1")
    ET.SubElement(tool, "site", name="tcp", pos="0 0 0.12", size="0.007", rgba="0.15 1 0.8 1")
    for i, sign in enumerate((-1, 1)):
        jaw = ET.SubElement(tool, "body", name=f"finger_{i}", pos=f"{sign*0.058} 0 0")
        ET.SubElement(jaw, "joint", name=f"jaw_{i}", type="slide", axis=f"{-sign} 0 0",
                      limited="true", range="0 0.032" if contact_grasp else "0 0.027", damping="2")
        pad = ET.SubElement(jaw, "geom", name=f"finger_visual_{i}", type="box",
                            pos="0 0 0.10" if contact_grasp else "0 0 0.09",
                            size="0.008 0.018 0.045" if contact_grasp else "0.008 0.018 0.035",
                            mass="0.03", contype="1" if contact_grasp else "0",
                            conaffinity="1" if contact_grasp else "0", rgba="0.2 0.75 0.78 1")
        if contact_grasp:
            # Higher priority ensures the pad's friction parameter controls
            # the pair, including an actual zero-friction negative control.
            pad.set("priority", "1")
            pad.set("friction", f"{friction} {0.01*friction} {0.001*friction}")
            pad.set("condim", "4" if friction > 0 else "1")
            pad.set("solref", "0.008 1")
        ET.SubElement(scene.find("actuator"), "position", name=f"jaw_motor_{i}", joint=f"jaw_{i}",
                      kp="800" if contact_grasp else "400", kv="10", ctrllimited="true",
                      ctrlrange="0 0.032" if contact_grasp else "0 0.027",
                      forcelimited="true", forcerange=f"{-jaw_force} {jaw_force}" if contact_grasp else "-20 20")
    rng = random.Random(seed)
    labels = ["apple", "orange", "other", "apple", "orange", "other"][:count]
    rng.shuffle(labels)
    cells = [(x, y) for x in (-0.62, -0.48, -0.34) for y in (-0.345, -0.255)]
    rng.shuffle(cells)
    items = []
    equality = None if contact_grasp else ET.SubElement(scene, "equality")
    for i, label in enumerate(labels):
        x, y = cells[i]
        position = (x+rng.uniform(-0.008, 0.008), y, BELT_TOP+RADIUS)
        item = Item(f"item_{i}", label, position)
        items.append(item)
        body = ET.SubElement(world, "body", name=item.name, pos=" ".join(map(str, position)))
        ET.SubElement(body, "freejoint", name=item.name+"_free")
        ET.SubElement(body, "geom", name=item.name+"_geom", type="sphere" if label != "other" else "box",
                      size=str(RADIUS) if label != "other" else "0.024 0.024 0.024",
                      mass="0.08", rgba=COLORS[label], condim="3", solref="0.01 1")
        if equality is not None:
            ET.SubElement(equality, "weld", name="grasp_"+item.name, body1="gripper", body2=item.name,
                          active="false", relpose="0 0 0.12 1 0 0 0", solref="0.008 1", torquescale="0.05")
    ET.indent(tree)
    # Keep per-run scenes in memory: tests and validation may run concurrently
    # with different seeds/counts, and must never overwrite each other's XML.
    return ET.tostring(scene, encoding="unicode"), items
