"""Stage-one FR5 MuJoCo model and joint control; never connects hardware.

python scripts/prepare_fr5.py
python -m sorting.fr5_sim
python -m sorting.fr5_sim --headless --demo --seconds 18
"""

import argparse
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import sys
import time

# Select the wheel's X11 library before MuJoCo imports GLFW. This only affects
# this process and respects an explicit backend selected by the caller.
if sys.platform.startswith("linux") and os.environ.get("DISPLAY"):
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
SCENE = Path(os.environ.get("FR5_ASSET_DIR", ROOT / ".runtime" / "fr5")) / "scene.xml"
HOME = np.deg2rad([0, -90, 90, -90, -90, 0])
JOINT_NAMES = tuple(f"j{i}" for i in range(1, 7))


class FR5Simulation:
    def __init__(self, scene=SCENE):
        if not Path(scene).is_file():
            raise FileNotFoundError("FR5 model not prepared. Run: python scripts/prepare_fr5.py")
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        if self.model.nq != 6 or self.model.nu != 6:
            raise ValueError("This controller requires six FR5 joints/actuators")
        self.limits = self.model.jnt_range.copy()
        self.targets = HOME.copy()
        self.selected = 0
        self.paused = False
        self.demo = False
        self.demo_started_at = 0.0
        self.reset()

    def reset(self):
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.targets[:] = HOME
        self.demo = False
        self.paused = False
        mujoco.mj_forward(self.model, self.data)
        self.minimum_qpos = self.data.qpos.copy()
        self.maximum_qpos = self.data.qpos.copy()
        self.max_contacts = self.data.ncon

    def set_targets(self, values):
        values = np.asarray(values, dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError("Expected six finite joint angles in radians")
        if np.any(values < self.limits[:, 0]) or np.any(values > self.limits[:, 1]):
            raise ValueError("Joint target outside official URDF limits")
        self.targets[:] = values

    def toggle_demo(self):
        self.demo = not self.demo
        self.demo_started_at = self.data.time
        if not self.demo:
            self.targets[:] = self.data.ctrl

    def handle_key(self, key):
        if ord("1") <= key <= ord("6"):
            self.selected = key - ord("1")
        elif key in (ord("="), ord("+"), ord("-")):
            self.demo = False
            delta = math.radians(-5 if key == ord("-") else 5)
            i = self.selected
            self.targets[i] = np.clip(self.targets[i]+delta, *self.limits[i])
        elif key == ord("R"):
            # Move home through the rate-limited servo, rather than teleport.
            self.demo = False
            self.targets[:] = HOME
        elif key == ord("P"):
            self.paused = not self.paused
        elif key == ord("D"):
            self.toggle_demo()

    def step(self):
        if self.paused:
            return
        if self.demo:
            elapsed = self.data.time-self.demo_started_at
            i = int(elapsed/3) % 6
            phase = (elapsed % 3)/3
            values = HOME.copy()
            values[i] += math.radians(12)*math.sin(math.pi*phase)**2
            self.set_targets(values)
        # 30 deg/s target slew is below every upstream joint velocity limit.
        max_step = math.radians(30)*self.model.opt.timestep
        self.data.ctrl[:] += np.clip(self.targets-self.data.ctrl, -max_step, max_step)
        mujoco.mj_step(self.model, self.data)
        self.minimum_qpos = np.minimum(self.minimum_qpos, self.data.qpos)
        self.maximum_qpos = np.maximum(self.maximum_qpos, self.data.qpos)
        self.max_contacts = max(self.max_contacts, self.data.ncon)
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError("Nonfinite simulation state")
        if any(w.number for w in self.data.warning):
            raise RuntimeError("MuJoCo reported a numerical or capacity warning")

    def report(self):
        site = self.model.site("wrist_reference").id
        return {"mujoco_version": mujoco.__version__, "simulation_seconds": round(self.data.time, 3),
                "joint_names": JOINT_NAMES, "joint_deg": np.rad2deg(self.data.qpos).round(4).tolist(),
                "target_deg": np.rad2deg(self.targets).round(4).tolist(),
                "tracking_error_deg": np.rad2deg(self.data.ctrl-self.data.qpos).round(4).tolist(),
                "joint_excursion_deg": np.rad2deg(self.maximum_qpos-self.minimum_qpos).round(4).tolist(),
                "wrist_reference_position_m": self.data.site_xpos[site].round(6).tolist(),
                "contacts": self.data.ncon, "max_contacts": self.max_contacts,
                "warnings": sum(w.number for w in self.data.warning),
                "scope": "FR5 V6 joint-control simulation; no gripper, IK or sorting integration"}


def camera():
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [-0.2, 0, 0.45]
    cam.distance, cam.azimuth, cam.elevation = 2.3, 135, -22
    return cam


def screenshot(sim, destination):
    from PIL import Image
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with mujoco.Renderer(sim.model, height=900, width=1280) as renderer:
        renderer.update_scene(sim.data, camera=camera())
        Image.fromarray(renderer.render()).save(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--demo", action="store_true", help="Move each joint in turn (18 s cycle)")
    parser.add_argument("--software-rendering", action="store_true", help="Use Mesa software rendering for Linux OpenGL compatibility")
    parser.add_argument("--seconds", type=float, help="Simulation duration; headless default: 18")
    parser.add_argument("--screenshot", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if args.software_rendering:
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
        os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "mesa"
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be finite and positive")
    try:
        sim = FR5Simulation()
    except FileNotFoundError as error:
        parser.exit(1, f"{error}\n")
    if args.demo:
        sim.toggle_demo()
    if args.headless:
        for _ in range(math.ceil((args.seconds or 18)/sim.model.opt.timestep)):
            sim.step()
    else:
        import mujoco.viewer
        commands = SimpleQueue()
        print("FR5 V6 | 1-6: select joint | = / -: +/-5 deg | R: home | D: demo | P: pause", flush=True)
        print("Click the 3D window before pressing keys. Mouse drag: orbit; wheel: zoom.", flush=True)
        with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=commands.put,
                                         show_right_ui=False) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:] = camera().lookat
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.3, 135, -22
            while viewer.is_running() and (args.seconds is None or sim.data.time < args.seconds):
                started = time.monotonic()
                with viewer.lock():
                    while not commands.empty():
                        sim.handle_key(commands.get())
                        print(f"Selected j{sim.selected+1} | targets(deg): {np.rad2deg(sim.targets).round(1)} | demo={sim.demo} | paused={sim.paused}", flush=True)
                    # Several physics steps per viewer sync; physics stays at 500 Hz.
                    for _ in range(10):
                        if args.seconds is not None and sim.data.time >= args.seconds:
                            break
                        sim.step()
                viewer.sync()
                time.sleep(max(0, 10*sim.model.opt.timestep-(time.monotonic()-started)))
    if args.screenshot:
        screenshot(sim, args.screenshot)
    report = sim.report()
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
