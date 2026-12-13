# Conveyor Vision Sorter

[![Offline Tests](https://github.com/XiaoMa-77/conveyor-vision-sorter/actions/workflows/tests.yml/badge.svg)](https://github.com/XiaoMa-77/conveyor-vision-sorter/actions/workflows/tests.yml)
[![Release](https://img.shields.io/github/v/release/XiaoMa-77/conveyor-vision-sorter)](https://github.com/XiaoMa-77/conveyor-vision-sorter/releases)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

[中文](README.md) · [English](README_EN.md) · [Design](DESIGN.md) · [Changelog](CHANGELOG.md)

**Offline Python simulation of bidirectional conveyor fruit sorting with dynamic interception, infrared reversal, MuJoCo 6-DOF contact trials, and modular hardware adapters.**

**v0.6.0** uses the standard FR5 V6 model for offline trials. The hardware revision, extended JODELL fingers, wrist camera calibration and conveyor layout still require on-site verification. The station interface requires feedback and control callbacks from the installation.

## FR5 6-DOF Contact Simulation (MuJoCo)

![FR5 two-finger gripper lifting an apple off the moving conveyor in MuJoCo](docs/fr5-simulation.png)

[Physics Simulation Video](docs/fr5-contact.mp4) · [78-Scenario Report JSON](docs/fr5-station-report.json) · [Model Assumptions & Station Checklist](docs/station.md)

Run from the repository root with Python 3.12:

```bash
python -m pip install -e ".[animation,physics]"
python scripts/prepare_fr5.py
python -m sorting.mujoco_sim --case pair --speed 50
python -m sorting.render_mujoco --case pair
```

A wrist-mounted camera samples visible surfaces with sparse rays; the tracker estimates motion and drives an FR5 V6 arm plus two sliding gripper fingers. A pick counts as successful only after two-finger contact, lift, drop into the target bin, settling, and arm reset. Setting finger friction to zero yields 0/6 successes across all belt speeds.

| Verification Suite | Result | Acceptance Criterion |
| --- | ---: | --- |
| Forward apple, reverse orange and two-object runs | 18 / 18 (24 deliveries) | Landed in target bin and arm reset |
| Flat objects triggering both IR ends | 6 / 6 | Both reversals pass dead-time interlock and halt |
| 9 fault / anomaly scenarios | 54 / 54 | Aborted cleanly without false success |

The preparation script downloads pinned official assets. Use `--arm proxy` for simplified links without the download. [PR #1](https://github.com/XiaoMa-77/conveyor-vision-sorter/pull/1) contributed the model conversion, inverse kinematics and force measurements. Its [fixed-camera experiments](docs/FR5_MUJOCO.md) remain separate from the wrist-camera station.

## 2D Interactive Multi-Target Demo

Run `python main.py` to launch the real-time interactive Tkinter scene displaying tracking trails, predicted interception points, infrared end-sensor states, task phases, and sorting metrics.

![Dynamic conveyor sorting scene](outputs/tracking.png)

[Full MP4 Demo](outputs/dynamic_sorting_demo.mp4) · [Looping GIF](outputs/dynamic_sorting_demo.gif) · [Simulation Report](outputs/animation_report.json) · [System Design](DESIGN.md)

<details>
<summary>Expand full offline sorting GIF (~5.4 MiB)</summary>

![Full offline sorting animation](outputs/dynamic_sorting_demo.gif)

</details>

### Default Demo Metrics (`seed=7`, `count=12`, `speed=70`)

| Metric | Value |
| --- | ---: |
| Duration & spec | 34.75 s · 1280×800 @ 24 FPS (H.264) |
| Apples / Oranges sorted | 5 / 5 apples · 4 / 4 oranges |
| Non-target clutter retained | 3 items |
| Dynamic picks while moving | 9 |
| Reversals / Safe pre-approach replans | 13 / 4 |
| Missed picks / aborted descents | 0 / 0 |

## Installation & Quick Start

Requires **Python 3.10+**. Headless simulation and core tests use only the Python standard library; animation and video export use Pillow, NumPy, and `imageio-ffmpeg`.

```bash
git clone https://github.com/XiaoMa-77/conveyor-vision-sorter.git
cd conveyor-vision-sorter
python -m venv .venv
# Activate .venv, then install:
python -m pip install -e ".[animation]"
```

Run interactive demo, headless simulation, or full media export:

```bash
# Interactive GUI
python main.py
python -m sorting.animation --interactive --seed 12 --count 14 --speed 60

# Headless deterministic run
python -m sorting.simulation --headless --seconds 60 --seed 7 --count 12 --speed 70

# Export MP4, GIF, keyframes, and JSON report
python -m sorting.animation --export --output outputs
```

## Architecture & Control Logic

![System architecture](docs/architecture.png)

![Key control mechanisms](docs/mechanism.png)

- **Bidirectional Belt State Machine (`sorting/belt.py`)**: IR debouncing (30 ms), directional end-sensor triggers, 300 ms drive-off reversal interlock, heartbeat timeout, dual-end fault latching, and E-stop hold.
- **Predictive Interception (`sorting/tracking.py`)**: Associates noisy, delayed detections (`p(t_contact) = p(t_capture) + v * (t_contact - t_capture)`), tracks motion epochs, verifies time-to-reversal margin (260 ms descent + 80 ms margin), and cleanly cancels stale descents on reversal.
- **Modular Hardware Adapters (`sorting/devices.py`, `gpio_server.py`, `vision.py`, `servo.py`, `supervisor.py`)**: Isolated behind clean interfaces; offline simulation never opens sockets, GPIO pins, or cameras.

```mermaid
stateDiagram-v2
    [*] --> STOPPED
    STOPPED --> FORWARD: Start forward
    STOPPED --> REVERSE: Start reverse
    FORWARD --> REVERSING: Right IR / Reverse cmd
    REVERSE --> REVERSING: Left IR / Forward cmd
    REVERSING --> REVERSE: Interlock elapsed
    REVERSING --> FORWARD: Interlock elapsed
    FORWARD --> STOPPED: Stop / Heartbeat lost
    REVERSE --> STOPPED: Stop / Heartbeat lost
    REVERSING --> STOPPED: Stop / Heartbeat lost
```

## Synthetic YOLO Training & ONNX Benchmark Loop

Starting in v0.4.0, the repository includes a deterministic end-to-end synthetic vision loop: render labeled datasets directly from `Simulation` + `SceneRenderer` -> fine-tune YOLOv8n -> export ONNX -> benchmark & evaluate across unseen scenes.

```bash
python scripts/gen_dataset.py --preview outputs/dataset_preview.png
python scripts/train_fruit.py --base models/yolov8n.pt
python scripts/export_onnx.py --weights models/fruit.pt
python scripts/benchmark.py --pytorch models/fruit.pt --onnx models/fruit.onnx
python scripts/eval_fruit.py
```

| Metric | Result |
| --- | ---: |
| Validation mAP@0.5 / mAP@0.5:0.95 | 0.9942 / 0.9746 |
| Unseen scene (`seed=2024`) P / R / F1 | 0.989 / 1.000 / 0.995 |
| ONNX vs PyTorch parity | Exact match (93 / 93 boxes) |
| CPU latency (`yolov8n`, Ryzen 9 8945HX) | PyTorch 27.94 ms (35.8 FPS) → ONNX Runtime 25.40 ms (39.4 FPS) |

![Synthetic dataset preview](outputs/dataset_preview.png)

![Detection visualization](outputs/detected_scene.png)

![CPU inference benchmark](docs/benchmark.png)

## Testing & CI

```bash
python -m unittest discover -s tests -v
python -m compileall -q sorting tests main.py
```

The suite contains **135 tests**, including optional integrations, covering IR interlocks, 200-scenario regression sweeps, loopback TCP/GPIO servers, mocked RGB-D gating, media export integrity, synthetic dataset determinism, and FR5 MuJoCo physics. [GitHub Actions](.github/workflows/tests.yml) runs on Windows across Python 3.10, 3.12, and 3.14.

## Hardware Commissioning Preflight

```bash
python -m sorting.preflight --config config.example.json
```

`config.example.json` keeps placeholder values (exits `2`) so uncalibrated parameters cannot silently drive hardware. See [docs/station.md](docs/station.md) and [DESIGN.md](DESIGN.md) for wiring and calibration checklists.

## License

[MIT License](LICENSE) © 2026 XiaoMa-77.
