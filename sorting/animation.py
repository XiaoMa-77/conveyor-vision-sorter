"""Render the complete offline simulation as an interactive view, MP4 and GIF.

python -m sorting.animation --interactive
python -m sorting.animation --export --output outputs
"""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw, ImageFont

from .simulation import Simulation


ROOT = Path(__file__).resolve().parents[1]
FONT_ROOT = Path("C:/Windows/Fonts")
BG = "#0c1321"
CARD = "#141f31"
INK = "#e8eff8"
MUTED = "#8ea4bc"
CYAN = "#66d9e8"
GREEN = "#61d7b0"
RED = "#fa6875"
ORANGE = "#ffb85c"


class SceneRenderer:
    width, height = 1280, 800

    def __init__(self):
        regular = FONT_ROOT / "msyh.ttc"
        bold = FONT_ROOT / "msyhbd.ttc"
        if not regular.exists():
            candidates = (
                Path("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"),
                Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
                Path("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"),
                Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
            )
            regular = next(path for path in candidates if path.exists())
            bold = regular
        elif not bold.exists():
            bold = regular
        self.fonts = {size: ImageFont.truetype(str(regular), size) for size in (11, 12, 13, 14, 15, 16, 18, 20, 24)}
        self.bold = {size: ImageFont.truetype(str(bold), size) for size in (14, 16, 18, 20, 24, 28, 32, 40)}

    @staticmethod
    def point(x: float, y: float) -> tuple[float, float]:
        return 80+x*0.8, 240+y*0.6

    def text(self, draw, xy, value, size=14, color=INK, *, bold=False, anchor=None):
        draw.text(xy, str(value), font=(self.bold if bold else self.fonts)[size],
                  fill=color, anchor=anchor)

    def pill(self, draw, box, value, color=GREEN):
        draw.rounded_rectangle(box, radius=12, fill="#203347")
        self.text(draw, ((box[0]+box[2])/2, (box[1]+box[3])/2-1), value,
                  12, color, anchor="mm")

    def fruit(self, draw, x, y, label, radius=15, *, shadow=True):
        r = radius
        if shadow:
            draw.ellipse((x-r, y+r*0.5, x+r+4, y+r+6), fill="#17212b")
        if label == "apple":
            draw.ellipse((x-r, y-r*0.7, x+5, y+r), fill="#cf3f54")
            draw.ellipse((x-5, y-r*0.7, x+r, y+r), fill="#f45d6c")
            draw.ellipse((x-r*0.6, y-r*0.5, x-r*0.2, y+r*0.15), fill="#ff94a0")
            draw.line((x, y-r*0.6, x+1, y-r-5), fill="#8c6c4b", width=3)
            draw.ellipse((x+2, y-r-7, x+12, y-r-1), fill="#65cc8b")
        elif label == "orange":
            draw.ellipse((x-r, y-r, x+r, y+r), fill="#d87c26")
            draw.ellipse((x-r+1, y-r+1, x+r-2, y+r-2), fill="#ffae43")
            draw.ellipse((x-r*0.6, y-r*0.65, x, y-r*0.2), fill="#ffd489")
            for dx, dy in [(-6, 5), (3, 8), (7, 1), (-2, 2), (8, 6)]:
                draw.ellipse((x+dx, y+dy, x+dx+1, y+dy+1), fill="#dd8f30")
            draw.ellipse((x-2, y-r-2, x+3, y-r+3), fill="#80a95f")
        else:
            draw.rounded_rectangle((x-r, y-r, x+r, y+r), radius=4, fill="#8293a6", outline="#adbdca", width=2)
            draw.line((x-r+4, y-r+5, x+r-5, y+r-5), fill="#546a82", width=3)
            draw.line((x+r-5, y-r+5, x-r+5, y+r-5), fill="#546a82", width=3)

    @staticmethod
    def arm_geometry(sim):
        """Use a fixed elbow branch whose full joint envelope fits the scene."""
        tx, ty = SceneRenderer.point(*sim.arm_xy)
        ty -= sim.arm_z*0.13
        base = (480.0, 460.0)
        dx, dy = tx-base[0], ty-base[1]
        length = math.hypot(dx, dy)
        l1, l2 = 215.0, 215.0
        length = min(l1+l2-0.1, max(abs(l1-l2)+0.1, length))
        theta = math.atan2(dy, dx)
        offset = math.acos(max(-1, min(1, (l1*l1+length*length-l2*l2)/(2*l1*length))))
        elbow = (base[0]+l1*math.cos(theta-offset), base[1]+l1*math.sin(theta-offset))
        return base, elbow, (tx, ty)

    def arm(self, draw, sim):
        base, elbow, (tx, ty) = self.arm_geometry(sim)
        draw.ellipse((base[0]-35, base[1]-15, base[0]+35, base[1]+20), fill="#090f19")
        for a, b, width in [(base, elbow, 25), (elbow, (tx, ty), 19)]:
            draw.line((a[0]+4, a[1]+7, b[0]+4, b[1]+7), fill="#0b111d", width=width+6)
            draw.line((*a, *b), fill="#526d8d", width=width)
            draw.line((a[0]-2, a[1]-2, b[0]-2, b[1]-2), fill="#b8d0e7", width=max(3, width-8))
        for x, y, r in [(*base, 25), (*elbow, 17), (tx, ty, 12)]:
            draw.ellipse((x-r, y-r, x+r, y+r), fill="#263d59", outline="#9bbfe0", width=3)
            draw.ellipse((x-5, y-5, x+5, y+5), fill="#75bcf2")
        gap = 10 if sim.held else 18
        draw.line((tx-gap, ty-2, tx-gap, ty+18, tx-gap+7, ty+22), fill="#d3e8f6", width=4)
        draw.line((tx+gap, ty-2, tx+gap, ty+18, tx+gap-7, ty+22), fill="#d3e8f6", width=4)
        if sim.held:
            self.fruit(draw, tx, ty+14, sim.held.label, radius=13, shadow=False)

    def render(self, sim: Simulation, *, intro: bool = False, finished: bool = False) -> Image.Image:
        image = Image.new("RGB", (self.width, self.height), BG)
        draw = ImageDraw.Draw(image)
        draw.rounded_rectangle((32, 27, 70, 65), radius=11, fill="#24445a")
        for yy in (39, 47, 55):
            draw.line((42, yy, 60, yy), fill=CYAN, width=3)
        self.text(draw, (86, 27), "动态传送带分拣", 28, bold=True)
        self.text(draw, (87, 69), "实时跟踪 · 运动预测 · 动态抓取 · 苹果 / 橙子分类放置", 13, MUTED)
        self.pill(draw, (1090, 32, 1248, 62), "PYTHON · 离线仿真", CYAN)
        for box in [(32, 112, 944, 698), (966, 112, 1248, 698)]:
            draw.rounded_rectangle(box, radius=18, fill=CARD, outline="#24354c", width=1)
        self.text(draw, (56, 132), "全段可抓取场景", 16, bold=True)
        self.text(draw, (56, 160), "红外检测任意物体；换向后重新估计速度与抓取位置", 12, MUTED)
        self.pill(draw, (770, 132, 920, 159), f"仿真时间 {sim.time:05.1f} s", CYAN)

        # Conveyor rollers and moving belt texture.
        draw.rounded_rectangle((65, 237, 895, 438), radius=24, fill="#070f19", outline="#476078", width=2)
        draw.rounded_rectangle((79, 250, 881, 425), radius=16, fill="#27374a")
        for i in range(30):
            xx = 81+(i*33+sim.belt_offset*0.8) % 800
            draw.line((xx, 253, xx, 421), fill="#31465d", width=2)
        draw.rounded_rectangle((83, 251, 877, 423), radius=12, outline="#4b6883", width=2)
        for yy in (242, 431):
            draw.line((86, yy, 875, yy), fill="#8199ae", width=3)
        draw.line((121, 278, 839, 278), fill="#53828a", width=1)
        draw.line((121, 404, 839, 404), fill="#53828a", width=1)

        moving_text = "正向运行  →" if sim.belt.direction == 1 else "←  反向运行" if sim.belt.direction == -1 else "驱动关闭 · 换向互锁" if sim.belt.mode.value == "reversing" else "已停止"
        movement_color = CYAN if sim.belt.direction else ORANGE
        self.text(draw, (480, 209), moving_text, 18, movement_color, bold=True, anchor="mm")
        for sensor_x, blocked, title in [(120, sim.belt.rear.stable, "左端红外"),
                                          (840, sim.belt.front.stable, "右端红外")]:
            color = RED if blocked else GREEN
            draw.rounded_rectangle((sensor_x-17, 226, sensor_x+17, 244), radius=4, fill="#36516b", outline=color)
            draw.ellipse((sensor_x-4, 230, sensor_x+4, 238), fill=color)
            for yy in range(248, 425, 12):
                draw.line((sensor_x, yy, sensor_x, yy+7), fill=color, width=3 if blocked else 1)
            self.text(draw, (sensor_x, 454), title, 12, color, anchor="mm")

        # Predictions and track overlays are drawn before the arm.
        for track in sim.tracker.tracks.values():
            if sim.time-track.stamp > 0.15:
                continue
            x, y = track.predict(sim.time)
            px, py = self.point(x, y)
            if not 80 <= px <= 880:
                continue
            color = CYAN if track.label != "other" else MUTED
            for step in range(1, 6):
                pred = self.point(*track.predict(sim.time+step*0.09))
                draw.ellipse((pred[0]-1, pred[1]-1, pred[0]+1, pred[1]+1), fill=color)
            rr = 22
            for sx, sy in [(-1, -1), (1, -1), (-1, 1), (1, 1)]:
                x1, y1 = px+sx*rr, py+sy*rr
                draw.line((x1-sx*7, y1, x1, y1, x1, y1-sy*7), fill=color, width=2)
            self.text(draw, (px-22, py+27), f"#{track.id:02d}  {abs(track.vx):.0f}", 11, color)
        for fruit in sim.fruits:
            self.fruit(draw, *self.point(fruit.x, fruit.y), fruit.label)
        if sim.plan:
            px, py = self.point(sim.plan.x, sim.plan.y)
            draw.ellipse((px-26, py-26, px+26, py+26), outline="#ffe6a6", width=2)
            draw.line((px-33, py, px+33, py), fill="#ffe6a6", width=1)
            draw.line((px, py-33, px, py+33), fill="#ffe6a6", width=1)
            self.text(draw, (px, py-39), "预测抓取点", 11, "#ffe6a6", anchor="mm")

        # Class-specific boxes with accumulated fruit, not just counters.
        for label, cx, title, color in [("apple", 320, "苹果箱", RED), ("orange", 640, "橙子箱", ORANGE)]:
            draw.rounded_rectangle((cx-82, 504, cx+82, 608), radius=12, fill="#1d3042", outline=color, width=2)
            draw.rounded_rectangle((cx-76, 510, cx+76, 549), radius=8, fill="#0e1d2b")
            for index in range(sim.counts[label]):
                self.fruit(draw, cx-49+(index % 4)*32, 527+(index//4)*15,
                           label, radius=11, shadow=False)
            self.text(draw, (cx, 581), f"{title}  {sim.counts[label]:02d}", 18, color, bold=True, anchor="mm")
        self.arm(draw, sim)
        self.text(draw, (56, 675), "机械臂覆盖传送带整段长度", 12, MUTED)

        # Right dashboard.
        self.text(draw, (986, 132), "运行概览", 18, bold=True)
        state_name = {"forward": "正转", "reverse": "反转", "reversing": "换向中", "stopped": "停止", "estop": "急停", "fault": "故障"}[sim.belt.mode.value]
        self.pill(draw, (1160, 129, 1228, 155), state_name, movement_color)
        for y, label, count, color in [(188, "苹果已入箱", sim.counts["apple"], RED),
                                        (240, "橙子已入箱", sim.counts["orange"], ORANGE)]:
            self.text(draw, (986, y), label, 14, MUTED)
            self.text(draw, (1226, y-7), f"{count:02d}", 32, color, bold=True, anchor="ra")
            draw.line((986, y+35, 1228, y+35), fill="#293b51")
        target_total = sum(sim.counts.values())+sum(f.label != "other" for f in sim.fruits)+(1 if sim.held else 0)
        completed = sum(sim.counts.values())
        self.text(draw, (986, 298), f"分拣进度  {completed} / {target_total}", 13, INK)
        draw.rounded_rectangle((986, 324, 1228, 332), radius=4, fill="#25384b")
        if completed:
            draw.rounded_rectangle((986, 324, 986+242*completed/max(1, target_total), 332), radius=4, fill=GREEN)
        self.text(draw, (986, 350), f"反转次数   {sim.belt.reversals:02d}", 13, MUTED)
        self.text(draw, (986, 377), f"换向取消   {sim.cancelled:02d}", 13, MUTED)
        self.text(draw, (986, 404), f"模拟抓空   {sim.missed:02d}", 13, MUTED)
        self.text(draw, (986, 431), f"杂物保留   {sum(f.label == 'other' for f in sim.fruits):02d}", 13, MUTED)
        self.text(draw, (986, 477), "任务阶段", 14, bold=True)
        phase_titles = {"idle": "识别与稳定跟踪", "approach": "安全高度接近 / 换向重规划", "intercept": "预测拦截 / 随动下降", "lift": "夹持目标 / 抬升脱离", "place": "搬运至对应分类箱", "release": "下降释放 / 确认入箱", "retract": "抬起复位 / 重新规划"}
        self.text(draw, (986, 509), phase_titles[sim.phase], 15, CYAN)
        self.text(draw, (986, 554), "最近事件", 14, bold=True)
        for index, (stamp, event) in enumerate(sim.events[-3:]):
            self.text(draw, (986, 585+index*29), f"{stamp:04.1f}s  {event[:13]}", 11, MUTED)

        draw.rounded_rectangle((32, 716, 1248, 774), radius=13, fill="#172b3c", outline="#284657")
        event_stamp, event = sim.events[-1]
        self.text(draw, (53, 736), event, 15, INK)
        self.text(draw, (1226, 753), "合成检测 + 理想机械臂模型 · 无实机连接", 11, MUTED, anchor="ra")
        if intro:
            overlay = Image.new("RGBA", image.size, (0, 0, 0, 110))
            image = Image.alpha_composite(image.convert("RGBA"), overlay)
            draw = ImageDraw.Draw(image)
            draw.rounded_rectangle((193, 246, 1087, 526), radius=25, fill="#14283bf5", outline=CYAN, width=2)
            self.text(draw, (640, 306), "会反转的传送带，会追踪的机械臂", 32, bold=True, anchor="mm")
            self.text(draw, (640, 365), "随机水果与杂物  →  红外换向  →  运动中抓取  →  分类入箱", 20, MUTED, anchor="mm")
            self.text(draw, (640, 432), "完整离线动画演示  /  Python", 18, CYAN, anchor="mm")
            return image.convert("RGB")
        if finished:
            draw.rounded_rectangle((217, 181, 752, 225), radius=12, fill="#1d4c42", outline=GREEN)
            self.text(draw, (485, 202), f"本轮完成：{sim.counts['apple']} 个苹果 · {sim.counts['orange']} 个橙子已分类入箱", 16, GREEN, bold=True, anchor="mm")
        return image


class AnimationPlayer:
    """Playback state is independent of Tk so resets and pause are testable."""

    def __init__(self, seed: int, count: int, speed: float):
        self.seed, self.count, self.speed = seed, count, speed
        self.sim = Simulation(seed, count, speed)
        self.paused = False
        self.multiplier = 1.0
        self.accumulator = 0.0

    def toggle_pause(self) -> None:
        self.paused = not self.paused

    def toggle_rate(self) -> None:
        self.multiplier = 2.0 if self.multiplier == 1.0 else 1.0

    def reset(self, *, new_seed: bool = False) -> None:
        if new_seed:
            self.seed += 1
        self.sim = Simulation(self.seed, self.count, self.speed)
        self.paused = False
        self.accumulator = 0.0

    def reverse(self) -> None:
        try:
            direction = -self.sim.belt.direction if self.sim.belt.direction else -1
            self.sim.belt.start(direction, self.sim.time)
        except RuntimeError as exc:
            self.sim.log(f"当前状态无法换向：{exc}")

    def estop(self) -> None:
        self.sim.belt.tick(self.sim.time, estop=True)
        self.sim.log("已急停：传送带和机械臂动画停止；重置后重新开始")

    def advance(self, elapsed: float) -> None:
        if not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError("playback elapsed time must be finite and nonnegative")
        if self.paused:
            return
        self.accumulator += min(elapsed, 0.1)*self.multiplier
        while self.accumulator+1e-12 >= 0.01:
            self.sim.step()
            self.accumulator = max(0.0, self.accumulator-0.01)


def interactive(seed: int, count: int, speed: float) -> None:
    import time
    import tkinter as tk
    from PIL import ImageTk
    renderer = SceneRenderer()
    player = AnimationPlayer(seed, count, speed)
    root = tk.Tk()
    root.title("动态传送带分拣 · 完整离线动画")
    root.configure(bg=BG)
    label = tk.Label(root, bg=BG)
    label.pack()
    controls = tk.Frame(root, bg=BG)
    controls.pack(fill="x", pady=9)
    def change_rate():
        player.toggle_rate()
        rate_button.configure(text=f"播放速度 {player.multiplier:.0f}×")

    for title, command in [("暂停 / 继续", player.toggle_pause), ("重新演示", player.reset),
                            ("重新随机布置", lambda: player.reset(new_seed=True)),
                            ("手动换向", player.reverse), ("急停", player.estop)]:
        tk.Button(controls, text=title, command=command, bg="#253c53", fg=INK,
                  activebackground="#35536e", activeforeground=INK, bd=0,
                  font=("Microsoft YaHei", 10), padx=16, pady=7).pack(side="left", padx=7)
    rate_button = tk.Button(controls, text="播放速度 1×", command=change_rate,
                            bg="#253c53", fg=INK, bd=0, font=("Microsoft YaHei", 10), padx=16, pady=7)
    rate_button.pack(side="left", padx=7)
    previous = time.monotonic()

    def tick():
        nonlocal previous
        now = time.monotonic()
        player.advance(now-previous)
        previous = now
        photo = ImageTk.PhotoImage(renderer.render(player.sim, finished=player.sim.complete))
        label.configure(image=photo)
        label.image = photo
        root.after(30, tick)

    tick()
    root.mainloop()


def encode_gif(video: Path, gif: Path, *, fps: int = 8) -> dict:
    """Two streaming passes: one global palette, then timestamped GIF encoding.

    Only the current decoded frame and the palette are retained, rather than
    keeping every indexed frame in a Python list. FFmpeg distributes GIF's
    10 ms timestamp rounding instead of accumulating a fixed 125 -> 120 ms loss.
    """
    import imageio_ffmpeg
    executable = imageio_ffmpeg.get_ffmpeg_exe()

    def run(arguments):
        process = subprocess.run([executable, "-hide_banner", "-loglevel", "error",
                                  "-y", *arguments], capture_output=True, text=True)
        if process.returncode:
            raise RuntimeError(f"GIF encoder failed: {process.stderr[-2000:]}")

    with tempfile.TemporaryDirectory(prefix=".palette-", dir=gif.parent) as directory:
        palette = Path(directory) / "palette.png"
        sampling = f"fps={fps},scale=640:400:flags=lanczos"
        run(["-i", str(video), "-vf", sampling+",palettegen=max_colors=96:stats_mode=diff",
             "-frames:v", "1", str(palette)])
        run(["-i", str(video), "-i", str(palette), "-filter_complex",
             f"[0:v]{sampling}[sampled];[sampled][1:v]paletteuse=dither=sierra2_4a",
             "-loop", "0", str(gif)])
    duration_ms = 0
    with Image.open(gif) as animation:
        frames = animation.n_frames
        for index in range(frames):
            animation.seek(index)
            duration_ms += animation.info.get("duration", 0)
    return {"gif_frames": frames, "gif_duration_seconds": duration_ms/1000,
            "gif_fps": fps}


def export(output: Path, seed: int, count: int, speed: float, fps: int = 24) -> dict:
    """Publish media only after a complete, successfully encoded sorting run."""
    if type(fps) is not int or not 1 <= fps <= 60:
        raise ValueError("video fps must be an integer in 1..60")
    import numpy as np
    runtime = ROOT / ".runtime"
    if runtime.exists():
        sys.path.insert(0, str(runtime))
    import imageio_ffmpeg
    renderer = SceneRenderer()
    sim = Simulation(seed, count, speed)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".render-", dir=output) as directory:
        staging = Path(directory)
        video = staging / "dynamic_sorting_demo.mp4"
        writer = imageio_ffmpeg.write_frames(str(video), (1280, 800), fps=fps,
                                             codec="libx264", pix_fmt_in="rgb24",
                                             pix_fmt_out="yuv420p", macro_block_size=16,
                                             output_params=["-crf", "22", "-preset", "fast",
                                                            "-movflags", "+faststart"])
        intro_seconds, tail_seconds, maximum = 2.0, 5.0, 120.0
        finished_at = None
        frame_index = 0
        captures = {"scene_start": 0.2, "tracking": 1.0}
        captured = set()
        try:
            writer.send(None)
            while frame_index/fps < maximum:
                film_time = frame_index/fps
                intro = film_time < intro_seconds
                target_time = max(0.0, film_time-intro_seconds)
                while sim.time+0.005 < target_time:
                    sim.step()
                complete = sim.complete
                if complete and finished_at is None:
                    finished_at = film_time
                frame = renderer.render(sim, intro=intro, finished=complete)
                writer.send(np.asarray(frame))
                if not intro:
                    for name, timestamp in captures.items():
                        if name not in captured and sim.time >= timestamp:
                            frame.save(staging / f"{name}.png")
                            captured.add(name)
                    conditions = [("infrared_reversal", sim.belt.mode.value == "reversing"),
                                  ("dynamic_pick", sim.phase == "lift"),
                                  ("placing", sim.phase == "release"), ("completed", complete)]
                    for name, condition in conditions:
                        if name not in captured and condition:
                            frame.save(staging / f"{name}.png")
                            captured.add(name)
                if frame_index % (fps*5) == 0:
                    print(f"render {film_time:5.1f}s | sorted {sum(sim.counts.values())} "
                          f"| reversals {sim.belt.reversals}", flush=True)
                frame_index += 1
                if finished_at is not None and film_time-finished_at >= tail_seconds:
                    break
        finally:
            writer.close()
        if finished_at is None:
            raise RuntimeError("scene did not finish within 120 seconds; previous output retained")
        gif = staging / "dynamic_sorting_demo.gif"
        gif_metadata = encode_gif(video, gif, fps=min(8, fps))
        report = {"video": video.name, "gif": gif.name,
                  "scenario": {"seed": seed, "count": count, "speed": speed},
                  "media_path_base": "report_directory",
                  "width": 1280, "height": 800, "fps": fps, "frames": frame_index,
                  "duration_seconds": round(frame_index/fps, 3), **gif_metadata,
                  "keyframes": sorted(f"{name}.png" for name in captured),
                  "offline_only": True, "simulation": sim.report()}
        report_file = staging / "animation_report.json"
        report_file.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
        # The manifest is replaced last; render/encode failures leave prior media intact.
        for path in sorted(staging.iterdir()):
            if path != report_file:
                path.replace(output / path.name)
        report_file.replace(output / report_file.name)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument("--export", action="store_true")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--count", type=int, default=12)
    parser.add_argument("--speed", type=float, default=70)
    args = parser.parse_args()
    if args.export:
        export(args.output, args.seed, args.count, args.speed)
    else:
        interactive(args.seed, args.count, args.speed)


if __name__ == "__main__":
    main()
