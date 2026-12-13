"""Compose the FR5 V6 arm from the PR with the wrist, fingers and moving belt."""

from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from .fr5_sim import SCENE, mujoco

REVISION = "eea6fb85abd4f3d6beb5913eaab37bf2161a220b"


def _arm(root, scene):
    if not scene.is_file():
        raise FileNotFoundError("V6 assets missing. Run python scripts/prepare_fr5.py first")
    manifest = json.loads(scene.with_name("source.json").read_text(encoding="utf-8"))
    xml = scene.read_bytes()
    if (
        manifest["revision"] != REVISION
        or sha256(xml).hexdigest() != manifest["generated_scene_sha256"]
    ):
        raise ValueError("FR5 V6 revision or scene checksum mismatch")
    source = ET.fromstring(xml)
    checksums = {f["file"]: f["sha256"] for f in manifest["files"]}
    assets = {}
    for mesh in source.findall("./asset/mesh"):
        name = mesh.attrib["file"]
        path = "meshes/" + name
        if Path(name).name != name or path not in checksums:
            raise ValueError("unexpected arm mesh")
        blob = (scene.parent / path).read_bytes()
        if sha256(blob).hexdigest() != checksums[path]:
            raise ValueError("arm mesh checksum mismatch")
        root.find("asset").append(mesh)
        assets[name] = blob

    world = root.find("worldbody")
    old = world.find("body[@name='shoulder']")
    base = source.find("./worldbody/body[@name='base_link']")
    wrist = base.find(".//body[@name='wrist3_link']")
    wrist.append(old.find(".//body[@name='flange']"))
    world.insert(list(world).index(old), base)
    world.remove(old)
    root.append(source.find("contact"))
    return assets


def station_model(*, arm, parcel, pair=False, scene=SCENE):
    root = ET.parse(Path(__file__).with_name("fr5.xml")).getroot()
    if arm not in ("v6", "proxy"):
        raise ValueError("unknown FR5 model")
    assets = _arm(root, scene) if arm == "v6" else {}
    if pair:
        from copy import deepcopy

        world = root.find("worldbody")
        orange = deepcopy(world.find("body[@name='fruit']"))
        orange.attrib.update(name="second", pos="-.535 -.181 .033")
        orange.find("geom").attrib.update(name="second", rgba=".98 .48 .05 1")
        world.append(orange)
    if parcel:
        root.find(".//geom[@name='fruit']").attrib.update(type="box", size=".03 .03 .03")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=assets)
    names = [model.joint(i).name for i in range(9)]
    if (
        names != ["j1", "j2", "j3", "j4", "j5", "j6", "jawL", "jawR", "feed"]
        or model.neq
        or model.nu != 9
        or model.nq != (23 if pair else 16)
    ):
        raise ValueError("unexpected station actuator or joint layout")
    return model
