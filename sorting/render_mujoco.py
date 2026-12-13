"""Render both physical sorting trials offscreen with MuJoCo and FFmpeg."""

import argparse
from pathlib import Path
import imageio_ffmpeg
import mujoco as mj
from PIL import Image
from .mujoco_sim import Trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("outputs/FR5"))
    parser.add_argument("--arm", choices=("proxy", "v6"), default="v6")
    parser.add_argument("--case", choices=("pair", "apple", "orange"), action="append")
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    stream = imageio_ffmpeg.write_frames(
        str(out / "FR5-MuJoCo.mp4"),
        (1280, 800),
        fps=25,
        codec="libx264",
        quality=8,
        output_params=["-movflags", "+faststart"],
    )
    stream.send(None)
    try:
        for name in args.case or ["pair"]:
            trial = Trial(name, 50, arm=args.arm)
            cam = mj.MjvCamera()
            mj.mjv_defaultCamera(cam)
            cam.azimuth = 37 if name != "orange" else -39
            cam.elevation = -26
            cam.distance = 1.37
            cam.lookat[:] = (-0.32, 0, 0.228)
            with mj.Renderer(trial.model, height=800, width=1280) as renderer:

                def frame(t):
                    renderer.update_scene(t.data, camera=cam)
                    pixels = renderer.render()
                    stream.send(pixels.tobytes())
                    if t.steps in (2080, 3480, 6600, 13920, 17520):
                        Image.fromarray(pixels).save(out / f"{name}-{t.steps}.png")

                trial.on_frame = frame
                result = trial.run()
                if not result["passed"]:
                    raise RuntimeError(result)
                print(result, flush=True)
    finally:
        stream.close()


if __name__ == "__main__":
    main()
