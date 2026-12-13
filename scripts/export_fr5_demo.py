"""Stream an annotated MP4, stage PNGs and JSON from the real 3D simulation."""

import argparse
import json
from pathlib import Path

from PIL import Image, ImageDraw
import imageio_ffmpeg

from sorting.animation import SceneRenderer
from sorting.fr5_sim import mujoco, os
from sorting.fr5_sorting import SortingSimulation, sorting_camera


STAGES = {"idle": "等待目标", "approach": "安全高度跟踪", "descend": "预测下降",
          "close": "闭爪并确认位置", "lift": "夹持抬升", "transfer": "分类搬运",
          "lower": "箱口下降", "release": "张爪释放", "retreat": "抬升撤离",
          "return": "返回待机位", "recover": "取消抓取并恢复"}


def frame(sim, renderer, fonts):
    class CameraHolder:
        cam = mujoco.MjvCamera()
    holder = CameraHolder()
    sorting_camera(holder)
    renderer.update_scene(sim.data, camera=holder.cam)
    picture = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(picture)
    draw.rectangle((0, 0, picture.width, 80), fill="#0d1726")
    draw.text((24, 12), "FR5 双向传送带分拣仿真", font=fonts.bold[24], fill="#ecf4ff")
    draw.text((24, 48), "预测跟踪 → 动态抓取 → 分类落箱", font=fonts.fonts[14], fill="#8ca9c2")
    draw.text((picture.width-230, 18), f"仿真时间 {sim.data.time:05.1f} s", font=fonts.fonts[16], fill="#6cddd3")
    draw.rectangle((0, picture.height-78, picture.width, picture.height), fill="#0d1726")
    stage = "分拣完成，机械臂已复位" if sim.complete else STAGES[sim.stage]
    draw.text((24, picture.height-65), stage, font=fonts.bold[18], fill="#6cddd3")
    counts = f"苹果 {sim.counts['apple']}  |  橙子 {sim.counts['orange']}  |  换向 {sim.belt.reversals}"
    draw.text((picture.width-370, picture.height-65), counts, font=fonts.fonts[16], fill="#edf3fa")
    draw.text((24, picture.height-30), "离线仿真 · 合成观测 · 运动学传送带 · 辅助约束夹持", font=fonts.fonts[13], fill="#8ca9c2")
    return picture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(".runtime/fr5/demo"))
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--software-rendering", action="store_true")
    args = parser.parse_args()
    if args.software_rendering:
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
        os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "mesa"
    args.output.mkdir(parents=True, exist_ok=True)
    sim = SortingSimulation(seed=args.seed)
    fonts = SceneRenderer()
    fps, width, height = 20, 960, 720
    temporary = args.output / "fr5_sorting_demo.tmp.mp4"
    writer = imageio_ffmpeg.write_frames(str(temporary), (width, height), fps=fps,
                                        codec="libx264", pix_fmt_out="yuv420p", quality=7,
                                        macro_block_size=16, ffmpeg_log_level="error")
    writer.send(None)
    saved = set()
    frames = 0
    try:
        with mujoco.Renderer(sim.model, height=height, width=width) as renderer:
            for i in range(120*fps):
                due = i/fps
                while sim.data.time+1e-9 < due and not sim.complete:
                    sim.step()
                    if sim.estopped:
                        raise RuntimeError("Simulation faulted during export")
                picture = frame(sim, renderer, fonts)
                writer.send(picture.tobytes())
                frames += 1
                marker = "completed" if sim.complete else {"idle": "start", "close": "grasp", "lower": "placing"}.get(sim.stage)
                if marker and marker not in saved:
                    picture.save(args.output / f"{marker}.png")
                    saved.add(marker)
                if i % (5*fps) == 0:
                    print(f"Render {sim.data.time:.1f}s | sorted={sim.counts}", flush=True)
                if sim.complete:
                    for _ in range(3*fps):
                        writer.send(picture.tobytes())
                        frames += 1
                    break
            if not sim.complete:
                raise RuntimeError("Scene did not complete within 120 simulated seconds")
    except BaseException:
        writer.close()
        temporary.unlink(missing_ok=True)
        raise
    writer.close()
    temporary.replace(args.output / "fr5_sorting_demo.mp4")
    report = sim.report()
    report["media"] = {"file": "fr5_sorting_demo.mp4", "fps": fps, "frames": frames,
                       "duration_seconds": frames/fps, "width": width, "height": height}
    (args.output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(f"Exported {args.output / 'fr5_sorting_demo.mp4'}", flush=True)


if __name__ == "__main__":
    main()
