# Conveyor Vision Sorter

[![Offline Tests](https://github.com/XiaoMa-77/conveyor-vision-sorter/actions/workflows/tests.yml/badge.svg)](https://github.com/XiaoMa-77/conveyor-vision-sorter/actions/workflows/tests.yml)
[![Release](https://img.shields.io/github/v/release/XiaoMa-77/conveyor-vision-sorter)](https://github.com/XiaoMa-77/conveyor-vision-sorter/releases)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

[中文](README.md) · [English](README_EN.md) · [Design](DESIGN.md) · [Changelog](CHANGELOG.md)

**基于视觉跟踪与法奥 FR5 机械臂的双向传送带动态分拣系统**

v0.6.0 · MuJoCo 接触仿真 · 腕部 RGB-D · 树莓派双端红外 · 实机接口待现场联调

![FR5 V6 抓取运动中的苹果，橙子继续在带面运动](docs/fr5-simulation.png)

[查看双目标分拣视频](docs/fr5-contact.mp4) · [逐项验收结果](docs/fr5-station-report.json) · [配置与联调边界](docs/station.md) · [中文学习手册](docs/LEARNING_GUIDE_ZH.md)

## FR5 接触仿真

默认三维工位使用标准 FR5 V6 的官方连杆模型、数值逆解、双指接触和摩擦输送。苹果和橙子同时在传送带上运动。腕部相机观测可见表面，跟踪器估计位移，机械臂在移动中闭爪、抬升、分类入箱并回到待机位。每次抓取都检查两侧指垫的法向力和最终落箱情况。

在仓库根目录使用 Python 3.12。准备脚本下载固定版本的法奥模型到本地 `.runtime/fr5`，无需连接机器人。

```powershell
python -m pip install -e ".[animation,physics]"
python scripts/prepare_fr5.py
python -m sorting.mujoco_sim --case pair --speed 50
python -m sorting.render_mujoco --case pair
```

视频写入 `outputs/FR5/FR5-MuJoCo.mp4`。无外部模型时可显式运行 `python -m sorting.mujoco_sim --arm proxy --case pair`。选择 V6 后若资产缺失或校验失败，程序会报错退出。

| 测试内容 | 结果 | 判断依据 |
|---|---:|---|
| 正向苹果、反向橙子、双目标连续分拣 | 18/18 场景，共 24 次入箱 | 接触抬升、对应箱稳定、复位 |
| 平底物体双端往返 | 6/6 | 两次切换方向均经过断开间隔，最终停带 |
| 九种异常与对照条件 | 54/54 | 中止、不计成功、等待恢复 |

测试带速为 25、40、50、60、75、100 mm/s。腕部仿真用稀疏射线、材质色与球面拟合，每类最多一个球。指爪几何、带速、工作台和相机参数仍是假设。以上结果未验证真机精度、碰撞防护或生产节拍。

## 选择运行入口

| 用途 | 入口 | 范围 |
|---|---|---|
| 腕部相机和运动抓取 | `python -m sorting.mujoco_sim --case pair` | 主工位，六轴、双指、动态带面和双端红外 |
| 多目标 RGB 对照 | `python -m sorting.fr5_sorting --vision rgb --grasp-mode contact --headless` | 固定外部相机，带上物体按运动学输送 |
| YOLO、ROS 2、MoveIt 2 | [学习手册](docs/LEARNING_GUIDE_ZH.md) | 固定相机研究场景，需单独准备权重和运行环境 |
| 参数清单 | `python -m sorting.preflight --config config.example.json` | 本地离线检查，示例含空值，预期返回 2 |
| 现场设备适配 | [SiteStation 与 SiteIO](docs/station.md#工位控制接口) | 接收现场同步位姿、控制许可、夹爪与料箱反馈 |
| 全带多目标教学 | `python main.py` | 二维交互演示 |

[PR #1](https://github.com/XiaoMa-77/conveyor-vision-sorter/pull/1) 由 [fengrirui0512-cpu](https://github.com/fengrirui0512-cpu) 贡献。三维主工位复用了其官方模型转换、数值逆解和接触力计算。保留[原始模型说明](docs/FR5_MUJOCO.md)、[夹爪实验](docs/FR5_CONTACT_GRASP.md)、[16 组辅助夹持基线](docs/fr5_acceptance.json)、[YOLO](docs/fr5_yolo_results.json)、[ROS 2](docs/fr5_ros2_results.json)、[MoveIt](docs/fr5_moveit_results.json) 和[开发记录](docs/FR5_WORKLOG.md)供复现。固定相机 CLI 默认使用 `contact`，复现辅助夹持需指定 `--grasp-mode assisted`。

## 二维交互演示

运行 `python main.py` 可查看苹果、橙子和杂物的跟踪轨迹、预测抓取点、红外状态、任务阶段与分拣统计。这里假设机械臂覆盖整段传送带。

![动态传送带分拣场景](outputs/tracking.png)

[完整 MP4 演示](outputs/dynamic_sorting_demo.mp4) · [循环 GIF](outputs/dynamic_sorting_demo.gif) · [仿真报告](outputs/animation_report.json) · [设计文档（总览）](DESIGN.md) · [详细系统设计](docs/系统设计与demo优化.md) · [优化验证记录](docs/优化验证记录.md) · [更新记录](CHANGELOG.md)

## 目录

- [FR5 接触仿真](#fr5-接触仿真)
- [二维交互演示](#二维交互演示)
- [功能与交付状态](#功能与交付状态)
- [演示结果](#演示结果)
- [环境与安装](#环境与安装)
- [运行交互演示](#运行交互演示)
- [无界面仿真与动画导出](#无界面仿真与动画导出)
- [系统架构](#系统架构)
- [关键控制逻辑](#关键控制逻辑)
- [配置与模块边界](#配置与模块边界)
- [项目结构](#项目结构)
- [测试与持续集成](#测试与持续集成)
- [自有权重训练闭环](#自有权重训练闭环)
- [性能与部署](#性能与部署)
- [已有 demo 的优化](#已有-demo-的优化)
- [真机接入计划与当前限制](#真机接入计划与当前限制)
- [常见问题](#常见问题)

## 功能与交付状态

| 能力 | 当前实现 |
|---|---|
| 随机场景 | 随机生成苹果、橙子和杂物，初始位置保留间距，支持更换随机种子 |
| 双向传送带 | 状态机控制正转、反转、停止、换向互锁、急停与故障 |
| 红外联动 | 任意类别物体遮挡迎面端点均触发换向，持续遮挡不会反复翻转 |
| 目标跟踪 | 合成检测包含时间戳、位置噪声和延迟，通过位置关联建立跟踪 ID |
| 动态抓取 | 根据位置与速度预测接触点，运动中拦截；换向时取消失效任务 |
| 分类放置 | 苹果、橙子分别入箱，展示抬升、搬运、释放与机械臂复位 |
| 完整动画 | 中文仪表盘、轨迹与预测点、夹爪动作、箱内水果累积和事件日志 |
| 交互控制 | 暂停/继续、重新演示、重新随机布置、手动换向、急停及 1×/2× 播放 |
| 媒体导出 | MP4、循环 GIF、阶段截图与 JSON 仿真报告 |
| 设备接口 | Python HTTP、TCP、GPIO、RGB-D、SDK 伺服与调度框架；实机联调待后续开展 |
| 自有权重 | 仿真渲染合成 YOLO 数据集 → 训练 → ONNX 导出 → 双后端闭环评测，一条命令复现（0.4.0） |

## 演示结果

随附媒体来自默认配置 `seed=7 / count=12 / speed=70`。以下数据属于合成场景与理想机械臂模型的仿真结果。

| 指标 | 默认完整动画 |
|---|---:|
| 视频时长 | 34.75 秒 |
| 视频规格 | 1280 × 800，24 FPS，H.264 / YUV420P |
| 总视频帧数 | 834 |
| 苹果入箱 | 5 / 5 |
| 橙子入箱 | 4 / 4 |
| 杂物保留 | 3 件 |
| 传送带运动期间完成的抓取 | 9 次 |
| 影片结束时反转次数 | 13 次 |
| 预接近阶段安全重规划 | 4 次 |
| 换向导致的下降任务取消 | 0 次 |
| 模拟抓空 | 0 次 |

反转次数对应随附视频的结束时刻。持续运行 60 秒或改变随机种子后，统计会变化。抓取误差与成功数量用于验证仿真逻辑，不作为实机精度或产能指标。

<details>
<summary>展开完整 GIF 动画（约 5.4 MiB）</summary>

![完整离线分拣动画](outputs/dynamic_sorting_demo.gif)

</details>

## 环境与安装

### 环境要求

- Python **3.10 或更新版本**。
- 交互窗口使用 Tkinter；中文界面需要可用的中文字体。
- 当前交互演示、导出和测试已在 **Windows / Python 3.14.6** 下验证。
- 无界面核心仿真与测试使用 Python 标准库；动画绘制使用 Pillow，视频导出另需 NumPy 和 imageio-ffmpeg。

Windows 默认使用系统微软雅黑字体。Linux/macOS 的图形环境和中文字体需按实际环境适配；当前 Linux 回退字体 DejaVu 不保证正确显示中文。

### 克隆与安装

```powershell
git clone https://github.com/XiaoMa-77/conveyor-vision-sorter.git
cd conveyor-vision-sorter
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[animation]"
```

私人仓库需要当前 GitHub 账号或获授权的账号已登录。安装后可直接使用虚拟环境解释器，也可先在 PowerShell 激活环境：

```powershell
.\.venv\Scripts\Activate.ps1
```

若本机执行策略限制激活脚本，直接使用 `.\.venv\Scripts\python.exe` 执行下文命令即可。也支持通过依赖文件安装：

```powershell
python -m pip install -r requirements-simulation.txt
```

## 运行交互演示

### 默认场景

```powershell
python main.py
```

窗口创建场景后，传送带自动启动：

```text
随机布置 → 传送带运行 → 检测与跟踪 → 预测接触点
         → 动态抓取 → 抬升脱离 → 分类搬运 → 释放入箱 → 机械臂复位
```

### 自定义参数

```powershell
python -m sorting.animation --interactive --seed 12 --count 14 --speed 60
```

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `--seed` | `7` | 控制初始类别、位置和检测噪声的随机种子 |
| `--count` | `12` | 初始物体数量，范围 `2～16`，至少含一个苹果和一个橙子 |
| `--speed` | `70` | 仿真带速，范围 `0 < speed <= 150`；属于演示尺度参数 |
| `--interactive` | — | 启动完整交互窗口；省略时也默认进入交互模式 |

通过可编辑安装后，也可使用 `conveyor-sorter --interactive` 启动。

### 窗口操作

| 控件 | 行为 |
|---|---|
| 暂停 / 继续 | 暂停或恢复整个仿真时间轴 |
| 重新演示 | 用当前随机种子重新创建场景 |
| 重新随机布置 | 更换随机种子并重新创建场景 |
| 手动换向 | 发起反向运行请求，仍经过驱动关闭互锁 |
| 急停 | 保持传送带和机械臂停止；使用“重新演示”恢复初始场景 |
| 播放速度 | 在 1× 与 2× 播放之间切换 |

### PyCharm

打开克隆目录，将项目解释器设为 `.venv\Scripts\python.exe`，运行根目录 `main.py`。离线入口不需要设备地址、机械臂 SDK、ROS、串口或水果模型。

## 无界面仿真与动画导出

### 无界面运行

```powershell
python -m sorting.simulation --headless --seconds 60 --seed 7 --count 12 --speed 70
```

标准输出包含分拣数量、剩余类别、传送带状态、反转/取消/抓空次数和每次抓取记录。`--seconds` 为仿真时长，默认 `120` 秒。该入口不创建窗口，核心运行不依赖图像库。

### 导出完整媒体

```powershell
python -m sorting.animation --export --output outputs
```

导出包含 2 秒开场；全部目标水果入箱且机械臂复位后，保留 5 秒结束画面。若在 120 秒视频时间内仍未完成，会明确报错。渲染和编码在临时目录完成；失败清理临时内容，保留上一次成功输出。

| 输出 | 内容 |
|---|---|
| `dynamic_sorting_demo.mp4` | 完整分拣视频 |
| `dynamic_sorting_demo.gif` | 循环动画 |
| `animation_report.json` | 视频参数、仿真统计、抓取时刻及误差记录 |
| `scene_start.png` / `tracking.png` | 初始场景与目标跟踪 |
| `infrared_reversal.png` | 首次红外触发换向 |
| `dynamic_pick.png` / `placing.png` | 首次动态抓取与分类放置 |
| `completed.png` | 完成分拣并复位时的画面 |

报告中的媒体文件名相对于报告所在目录解析。全部编码成功后才替换同名媒体和截图，并最后更新报告。GIF 使用两遍流式编码，不在 Python 中保存完整帧列表；MP4/GIF 按时间戳对齐。保留不同实验时应指定新的 `--output` 目录。

## 系统架构

![系统框架图](docs/architecture.png)

仿真与后续设备接入共享传送带状态机和跟踪/预测数据结构。动画入口只组合离线模块，设备适配器通过独立模块显式使用。

| 模块 | 责任 |
|---|---|
| `simulation.py` | 随机场景、合成检测、运动过程、抓放状态与结果 |
| `belt.py` | 红外消抖、方向决策、换向互锁、停止与故障保持 |
| `tracking.py` | 带门限的位置关联、速度估计、目标筛选与接触点预测 |
| `animation.py` | 中文场景绘制、机械臂动作表现、交互和媒体导出 |
| `supervisor.py` | 预留的视觉/传送带/机械臂快照协调和单任务调度 |
| `devices.py` | 预留的机械臂 HTTP、Python SDK 与传送带 TCP 客户端 |
| `gpio_server.py` | 预留的树莓派 Python GPIO/TCP 传送带服务 |
| `vision.py` | 预留的 RGB-D 数据校验、模型检测与坐标投影接口 |
| `servo.py` | 预留的动态伺服抓取、夹持确认、放置和异常停止执行器 |

## 关键控制逻辑

![关键控制机制](docs/mechanism.png)

### 传送带状态机

```mermaid
stateDiagram-v2
    [*] --> STOPPED
    STOPPED --> FORWARD: 显式正向启动
    STOPPED --> REVERSE: 显式反向启动
    FORWARD --> REVERSING: 右端稳定遮挡 / 请求反向
    REVERSE --> REVERSING: 左端稳定遮挡 / 请求正向
    REVERSING --> REVERSE: 互锁完成，目标为反向
    REVERSING --> FORWARD: 互锁完成，目标为正向
    FORWARD --> STOPPED: 停止 / 心跳失效
    REVERSE --> STOPPED: 停止 / 心跳失效
    REVERSING --> STOPPED: 停止 / 心跳失效
```

急停会进入保持状态；双端同时稳定遮挡或长时间遮挡会进入故障状态。二者均撤销正反驱动，恢复时需满足复位条件，再显式启动。

端点规则按迎面方向触发：向右运行时响应右端红外，向左运行时响应左端红外。刚换向后，触发端仍短暂遮挡时保持离开方向，避免持续遮挡造成连续反转。

### 动态拦截与换向协调

接触位置根据采集时刻的位置和速度预测：

```text
p(t_contact) = p(t_capture) + v × (t_contact - t_capture)
```

目标需满足类别、置信度、连续观测次数、新鲜度与位置条件。跟踪 ID 通过检测关联产生，未直接使用仿真物体的内部 ID。

传送带启动、停止、进入换向和恢复运行时更新运动版本 `epoch`。安全高度预接近阶段保留目标，换向后等待连续新观测重新估计。下降前检查全场水果与杂物的下一次端点到达时间，留足 260 ms 下降抓取及 80 ms 余量。已经承诺下降的任务若运动版本变化仍会取消并抬起复位；已夹住的水果继续分类搬运。

### 主要仿真参数

| 参数 | 当前值 | 说明 |
|---|---:|---|
| 场景仿真步长 | 10 ms | 逻辑更新步长 |
| 合成检测间隔 | 约 40 ms | 约 25 Hz |
| 合成检测延迟 | 40 ms | 模拟采集到可用检测的延迟 |
| 位置噪声标准差 | X：0.25；Y：0.15 | 仿真坐标尺度 |
| 红外消抖 | 30 ms | 稳定遮挡后确认 |
| 换向关闭互锁 | 300 ms | 两路驱动先关闭再反向 |
| 目标新鲜度 | 120 ms | 动画规划默认值 |
| 连续观测门限 | 4 帧 | 达到门限后参与目标选择 |
| 短程下降 / 换向余量 | 260 / 80 ms | 对齐后仅在时间窗口足够时下降 |
| 演示工作段 | X：50～950 | 左右红外之间的完整可用段 |

这些值用于离线演示。实机互锁时间、速度、可达空间与通信周期需要独立测量。

## 配置与模块边界

仓库提供 [`config.example.json`](config.example.json)。设备专用配置保存在本地 `config.json`，由 `.gitignore` 排除。离线仿真不读取该文件。

```powershell
Copy-Item -LiteralPath config.example.json -Destination config.json
```

| 分组 | 内容 |
|---|---|
| `robot` | 主机、HTTP 服务、内部控制器地址、SDK 路径、工具号与用户坐标号 |
| `conveyor` | TCP 地址、端口、GPIO 配置及互锁/消抖/心跳参数 |
| `motion` | 经现场验证的接近方向、时序、速度上限、边界余量和两条放置路线 |
| `gripper` | 夹爪型号、开口、负载、工具变换和反馈验证 |
| `vision` | 模型路径、相机内外参、安装方式和 RGB-D 时间条件 |
| `calibration` | 分类箱位、待机位、抓取偏移、工作空间、夹爪时间与验证标记 |

模板保留 `null`、占位字符串和未验证标记。机械臂主机与内部控制器可能位于不同网段，需分别填写。供应商 SDK、模型权重、标定数据和字体由实际环境提供，未随仓库分发。

## 项目结构

```text
conveyor-vision-sorter/
├── main.py                         # 完整离线交互动画入口
├── README.md
├── DESIGN.md                       # 设计总览：背景/架构/接口/数据流/边界与异常/测试
├── pyproject.toml                  # 安装元数据和可选依赖
├── CHANGELOG.md                    # 版本更新记录
├── requirements-simulation.txt
├── requirements-vision.txt         # 后续真实视觉接入的可选依赖
├── config.example.json             # 通用配置模板
├── sorting/
│   ├── __init__.py
│   ├── animation.py
│   ├── station.py                  # 工位控制接口与拦截规划
│   ├── station_scene.py            # 官方 FR5 与腕部工位组装
│   ├── mujoco_sim.py               # 六轴动力学与接触验收
│   ├── fr5.xml                      # 简化工位和工具
│   ├── render_mujoco.py
│   ├── preflight.py                 # 离线标定清单
│   ├── commissioning.py             # 历史记录回放和只读检查
│   ├── simulation.py
│   ├── belt.py
│   ├── tracking.py
│   ├── supervisor.py
│   ├── devices.py
│   ├── gpio_server.py
│   ├── vision.py
│   └── servo.py
├── scripts/
│   ├── export_onnx.py              # ONNX 导出（ultralytics / 通用 PyTorch）
│   └── benchmark.py                # PyTorch 与 ONNX Runtime CPU 基准
├── tests/
│   ├── test_sorting.py
│   ├── test_servo_network.py
│   ├── test_supervisor.py
│   ├── test_regressions.py
│   ├── test_animation.py
│   └── test_media.py
├── outputs/                        # 随附视频、GIF、报告和关键帧
├── docs/
│   ├── 系统设计与demo优化.md
│   └── 优化验证记录.md
└── .github/workflows/tests.yml      # Windows 多版本 Python 离线检查
```

虚拟环境、`.runtime` 下载缓存、开发记录、设备配置与编辑器文件均不进入版本控制。

## 测试与持续集成

```powershell
python -m unittest discover -s tests -v
python -m compileall -q sorting tests main.py
```

安装 `animation` 与 `physics` 后可执行离线测试。已准备 V6 资产并具备 OpenGL 环境时，设置 `FR5_RGB_TEST=1` 可启用 RGB 成像测试。ROS 2、MoveIt 2 和训练权重相关用例有独立的运行条件，跳过项不计入通过项。

- 红外消抖、迎面端点换向、正反输出互锁、停止后反向启动互锁，以及目的端遮挡时禁止启动。
- 普通停止、急停保持、双端遮挡、长时间遮挡和心跳丢失。
- 位置关联与速度估计、过期/乱序检测、非目标类别筛选与运动版本失效。
- 全段动态抓取、分类放置、杂物保留、反转期间重规划，以及 10 个种子 × 4 种数量 × 5 种带速的 200 组回归。
- 机械臂完整绘制边界、暂停/重置/倍速/急停、完成状态一致性。
- 24/30 FPS 媒体转 GIF 的时长、导出失败保留旧结果和临时文件清理。
- 假机械臂伺服调用、夹持/释放确认、轨迹步长限制及异常停止。
- 假 GPIO 的 TCP 回环通信、端点换向、心跳停止和退出清理。
- 调度成功计数、换向恢复、急停禁止自动恢复与目标保留清理。

测试网络仅使用 `127.0.0.1` 和模拟对象，不访问设备主机。各层次测试的职责与边界场景汇总见[设计文档](DESIGN.md)「测试策略」一节；`tests/test_vision.py` 通过注入假的 `cv2`/`numpy` 模块校验 RGB-D 时效与配准门控，不加载真实模型或打开摄像头。

仅安装基础依赖（Pillow）时，媒体编码与合成数据测试会按条件自动跳过；完整覆盖需先安装动画可选依赖：

```powershell
python -m pip install -e ".[animation]"
python -m unittest discover -s tests -v
```

[GitHub Actions 工作流](.github/workflows/tests.yml) 为 Windows / Python 3.10、3.12 和 3.14 配置了离线测试、60 秒确定性场景与语法编译检查。每次推送的远端结果以仓库 Actions 页面为准。

## 自有权重训练闭环

0.4.0 起仓库具备完整的数据→训练→导出→部署证据链。关键设计：**训练图像由真实 `Simulation` 状态经 `SceneRenderer` 渲染后裁剪传送带区域**，与演示截图同域同渲染器，标注框直接来自仿真真值——因此训练出的权重可以直接在 `outputs/tracking.png` 这类演示截图上工作（此前 COCO 参考权重在该域检出 0 框）。

```powershell
# ① 生成数据集（确定性：同一 seed 完全一致；train 240 / val 60 / 3018 框）
python scripts/gen_dataset.py --preview outputs/dataset_preview.png

# ② 训练（yolov8n 迁移，CPU 约 40 分钟，60 epochs 早停）
python scripts/train_fruit.py --base models/yolov8n.pt   # 产出 models/fruit.pt + reports/train_report.md

# ③ 导出与基准（复用既有工具）
python scripts/export_onnx.py --weights models/fruit.pt
python scripts/benchmark.py --pytorch models/fruit.pt --onnx models/fruit.onnx

# ④ 全新场景闭环评测 + 可视化证据
python scripts/eval_fruit.py
```

![数据集预览（真值框）](outputs/dataset_preview.png)

本机实测（Windows 11 / Python 3.12.10 / torch 2.14.1+cpu）：

| 指标 | 数值 |
|---|---:|
| 验证集 mAP@0.5 / mAP@0.5:0.95 | 0.9942 / 0.9746 |
| 全新场景（seed 2024，训练未见）P / R / F1 | 0.989 / 1.000 / 0.995 |
| ONNX 后端同指标 | 与 PyTorch 完全一致（93:93 框，差异 0） |
| 演示截图 `tracking.png` 检出 | 13 框，最高置信度 0.964 |

![检测可视化（青色=仿真真值，彩色=模型预测）](outputs/detected_scene.png)

完整证据：[训练报告](docs/training-report.md) · [闭环评测报告](docs/eval-report.md) · [自有权重基准](docs/benchmark-report-own-weights.md)。权重本体仍在 `/models/`（gitignore 排除），一条命令即可确定性复现；`sorting/synthdata.py` 提供生成器 API，`tests/test_synthdata.py` 保证标签格式与确定性（8 项离线测试，无视觉依赖）。

已知边界：训练域为渲染风格传送带场景，真实相机照片需要补充真实数据混合训练；HUD 左下角的小图标被有意保留为未标注难例（固定位置背景）。

## 性能与部署

[`sorting/vision.py`](sorting/vision.py) 的检测接口基于 ultralytics YOLO。本节补充模型侧的部署与性能工具：`scripts/export_onnx.py` 把权重导出为 ONNX，`scripts/benchmark.py` 对比 PyTorch 与 ONNX Runtime 的 CPU 推理延迟。两者服务于真机部署阶段，离线仿真、动画导出与自动化测试均不依赖它们。

仓库不随附模型权重（`/models/` 被 `.gitignore` 排除），但可按上一节一条命令训练自有权重；也可先用 COCO 预训练参考权重 `yolov8n.pt` 验证工具链端到端可用。

### ONNX 导出

```powershell
# ultralytics 权重（对应 config.json 的 vision.weights）
python scripts/export_onnx.py --weights models/fruit.pt

# 通用 PyTorch 权重：state_dict + 模型工厂，batch 维导出为动态轴
python scripts/export_onnx.py --weights runs/train/fruit.pth `
  --model-factory mypkg.models:build_fruit_net --sample-input-shape 1,3,640,640
```

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `--weights` | `models/fruit.pt` | 权重路径；ultralytics `.pt` 或通用 PyTorch 权重 |
| `--output` | 同名 `.onnx` | 导出产物路径 |
| `--imgsz` | `640` | ultralytics 路径的导出图像边长 |
| `--static-batch` | 关闭 | 默认导出动态 batch 维，便于部署侧批处理 |
| `--no-simplify` | 关闭 | 关闭 onnxslim 算子精简 |

导出完成后脚本会用 onnxruntime CPU 后端做一次加载自检，打印输入/输出张量信息。产物为 fp32；INT8 量化属于后续部署优化。

### CPU 推理基准

```powershell
python scripts/export_onnx.py --weights models/fruit.pt
python scripts/benchmark.py --pytorch models/fruit.pt --onnx models/fruit.onnx
```

计时口径：预热 5 次后连续计时 30 次，统计均值 / P50 / P95 并折算单帧吞吐；`--warmup`、`--runs` 可调。测试图默认使用随附场景截图 `outputs/tracking.png`（缺失时按 `seed=7` 合成随机图）；提供 `--model-factory` 时切换为纯张量前向对比。结果同时打印终端表格并写入 `reports/benchmark.md`（该目录被 `.gitignore` 排除，仅保留在本地）。

参考权重 `yolov8n` 的本机实测（Windows 11 / AMD Ryzen 9 8945HX / Python 3.12.10 / torch 2.14.1+cpu / onnxruntime 1.31.0，单帧端到端管线含预处理与 NMS）：

![CPU 推理基准](docs/benchmark.png)

| 后端 | 均值延迟 | P50 | P95 | 吞吐 |
|---|---:|---:|---:|---:|
| PyTorch（ultralytics） | 27.94 ms | 28.27 ms | 29.16 ms | 35.8 FPS |
| ONNX Runtime CPU | 25.40 ms | 25.78 ms | 26.88 ms | 39.4 FPS（1.10x） |

`yolov8n` 是最小规格检测模型，且 CPU 管线中预处理与后处理占比较高，因此 ONNX 收益相对温和；模型变大或改用纯张量前向口径时差距会更明显。两后端对同一测试图的检测框数量一致，用于确认导出行为一致。水果权重到位后应以实测数据为准。

完整基准报告（环境、计时口径与复现记录）见 [docs/benchmark-report.md](docs/benchmark-report.md)。

### 精度评估

合成数据集由 `scripts/gen_dataset.py` 生成（确定性 seed），训练与验证指标见 `scripts/train_fruit.py` 产出的 `reports/train_report.md`；跨后端与全新场景的闭环评测由 `scripts/eval_fruit.py` 完成（同类且 IoU ≥ 0.5 记 TP，输出 P/R/F1 与一致性检查）。拿到真实标注数据后可直接沿用同一套脚本：把 `fruit.yaml` 指向新数据集即可。

```powershell
yolo val task=detect model=models/fruit.onnx data=datasets/conveyor_fruits/fruit.yaml
```

### 部署路线

- 当前交付：ONNX fp32 + 动态 batch，CPU 上以 onnxruntime 运行，依赖见 `requirements-vision.txt`。
- TensorRT / GPU：`trtexec --onnx=fruit.onnx --fp16` 生成推理引擎；如需更激进优化可在导出时改用固定 batch。
- 边缘设备：Jetson 走 TensorRT；树莓派、RK3588 等平台可评估 onnxruntime 的 NNAPI / RKNN 后端或 INT8 量化，并在目标机上重新实测延迟与精度。
- 量化与算子精简属于后续工作，任何压缩手段落地前必须在目标硬件复核 mAP 损失。

## 已有 demo 的优化

详细分析见[系统设计与 demo 优化](docs/系统设计与demo优化.md)。

| 原始示例关注点 | 当前设计与实现 |
|---|---|
| 端点停止或通过待机间接反向 | 明确换向状态与非阻塞关闭互锁 |
| 部分停止分支继续运行并等待端点 | 停止撤销待执行换向，不等待物体运动到端点 |
| 单字符 TCP 命令，无反馈 | 预留带请求 ID、状态反馈和心跳租约的逐行 JSON 服务 |
| 阻塞等待影响 GPIO 扫描 | 将本地扫描与图像/机械臂处理分离 |
| 静态识别居中后抓放 | 增加多目标关联、速度估计与接触时刻预测 |
| 夹爪指令返回即视为成功 | 区分发送受理、夹持确认、释放确认和成功计数 |
| 图像与坐标处理分散 | 显式保留时间戳、RGB-D 配对条件与坐标变换边界 |
| 地址写入脚本 | 通用模板配合被忽略的本地设备配置 |

不同传送带示例的按钮引脚定义存在差异，设备服务保留显式配置选择；实机接入需核对接线，详见设计文档。

## 真机接入计划与当前限制

先执行 `python -m sorting.preflight --config config.example.json`。示例保留缺失值，预期退出码为 `2`。这一命令只列出配置问题，不连接设备。历史板端记录和只读服务的检查方法见[现场核对表](docs/station.md)。

腕部视觉通过 `WristProjector` 组合曝光时刻的法兰位姿与手眼变换。固定相机使用 `Projector`。尚缺本站实测标定、与曝光同步的法兰位姿来源、真机模型验证、夹持与落箱反馈接线、经过现场确认的运动及恢复路径。仓库没有一键启动整站运动的入口。

设备接入等待后续实机测试安排。默认离线入口和自动化测试不会启动 GPIO 服务、连接控制器或发送夹爪指令。

## 常见问题

### 启动传送带的代码在哪里？

`Simulation.__init__()` 调用 `self.belt.start(1, 0.0)`，因此运行 `main.py` 后会自动启动仿真传送带。底层状态转换位于 `sorting/belt.py`。

### 机械臂是否只能在中间一段抓取？

演示按整条小传送带可达设计，左右红外之间的完整工作段均可参与目标选择。目标接近换向时暂缓或取消抓取，属于时序决策。

### 换向为什么短暂停带？

状态机先关闭正反两路驱动，完成互锁等待后再施加反向驱动。正常抓取不以停带为前提。

### 视频与无界面运行的反转次数为什么不同？

完整动画在所有水果入箱、机械臂复位并经过结束画面后停止导出；无界面场景运行到 `--seconds` 指定时长，剩余杂物仍会触发换向。

### 缺少 Pillow、NumPy 或 imageio-ffmpeg？

核对运行和安装依赖使用的是同一个解释器，再安装 `requirements-simulation.txt` 或执行 `pip install -e ".[animation]"`。PyCharm 中需核对项目解释器。

### 缺少 Tkinter或中文显示方框？

使用包含 Tk 支持的 Python，并安装中文字体。当前已验证的字体是 Windows 系统微软雅黑；其他系统需在 `SceneRenderer` 中适配字体路径。

### 现在可以更换 IP 直接运行真机吗？

真机接口仍需完成设备协议、视觉标定、动态控制时序和恢复路径联调。当前可复现的交付是离线仿真、完整动画与模拟接口测试。

## 许可

[MIT](LICENSE)。仓库自制的动画、截图与合成数据可自由用于展示；接入真机时请遵守所购设备的协议条款。
