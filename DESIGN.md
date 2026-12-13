# 📐 Conveyor Vision Sorter · 设计文档

> 本文记录 v0.4.0 的二维演示与控制框架。v0.5.0 增加的 FR5 接触仿真、腕部视觉和调试边界见[工位验证说明](docs/station.md)。
> 本文描述 `conveyor-vision-sorter` 的设计背景、总体架构、接口、数据流与边界/异常场景。
> 事实性内容均来自仓库实际代码（`sorting/*.py`、`config.example.json`、`pyproject.toml`、现有测试）；
> 真机相关参数与标定值目前多为占位符，**无法从仓库确认的部分统一在文末「假设与待确认」中显式列出**。
> 本文是总览，具体推导与优化细节见 [系统设计与 demo 优化](docs/系统设计与demo优化.md)、[优化验证记录](docs/优化验证记录.md) 与 [系统框架图](docs/architecture.png)。

---

## 1. 背景与目标

### 1.1 问题

需要在一条小型双向传送带上演示「运动目标抓取」的完整闭环：苹果、橙子与杂物持续往复运动，物体遮挡端点红外后传送带自动反向；机械臂覆盖整段传送带，需在运动中预测接触位置、抓取、抬升并按类别入箱。同时希望：

1. 全流程离线可复现，不依赖真实摄像头、控制器、GPIO 或网络；
2. 控制逻辑（状态机、跟踪、预测、协调）与设备接口解耦，便于后续真机接入；
3. 抓取成功率与时序决策有可验证的仿真证据，而不是仅靠静态抓放演示。

### 1.2 目标

- **离线闭环**：随机场景 → 合成检测 → 跟踪 → 预测拦截 → 红外反转 → 抓取分类 → 动画渲染 → 媒体/报告导出，默认入口 `python main.py` 不连接任何设备。
- **共享控制核心**：仿真与真机复用同一 `BeltController` 状态机和 `Detection`/`Track`/`PickPlan` 数据结构；真机适配器通过独立模块显式引入。
- **可验证**：单元/集成测试全部离线运行；网络测试仅用 `127.0.0.1` 与模拟对象；200 组确定性场景矩阵覆盖带速与密度边界。
- **可扩展**：YOLO 检测、RGB-D 投影、HTTP/TCP/GPIO/SDK 伺服接口均已定义，配置与本地设备地址分离。

### 1.3 非目标

- 不求解真实六轴逆运动学、碰撞、传送带惯性、果实滚动或夹持力；机械臂为动作可视化模型。
- 不提供硬实时保证。Python GIL、网络调用与操作系统调度无法满足硬实时，需按实际周期与最大延迟验收。
- 不随仓库分发模型权重、供应商 SDK、标定数据或字体；这些由实际环境提供。
- 当前阶段**不进行实机部署或动态抓取验收**，所有设备接口处于预留与模拟测试阶段。

---

## 2. 总体架构

系统分为「离线仿真层」与「预留设备层」两部分，二者共享控制核心。框架图见 [docs/architecture.png](docs/architecture.png)；机制图见 [docs/mechanism.png](docs/mechanism.png)。

```
                    ┌──────────── 离线仿真层（默认入口）────────────┐
                    │                                              │
  随机场景生成       │   合成检测(延迟40ms/噪声)                     │
  (seed/count/speed) │        │                                     │
        │            │        v                                     │
        v            │   Tracker(关联/速度) ──> InterceptPlanner    │
  BeltController     │        │                  (目标选择/预测)     │
  (红外/互锁/epoch)  │        v                                     │
        │            │   idle→approach→intercept→lift→place         │
        └───────────>│        →release→retract                      │
                    │        │                                     │
                    │        v                                     │
                    │   SceneRenderer(1280×800) → MP4/GIF/JSON      │
                    └──────────────────────────────────────────────┘
                                    │ 共享 Detection/Track/PickPlan/epoch
                                    v
                    ┌──────────── 预留设备层（需显式启用）────────────┐
  RGB-D ─> HTTPImageSource ─> FruitDetector(YOLO) ─> Projector ─┐    │
                                                                v    │
  ConveyorClient ─> gpio_server ─> BeltController ─> GPIO  <── SortSupervisor
        (NDJSON/心跳租约)                                      │    │
                                                                v    │
                                          DynamicPickCycle ─> FairinoArm(SDK 伺服)
                                          (follow/close/lift/transfer/release)
                    └──────────────────────────────────────────────┘
```

### 2.1 模块职责

| 模块 | 文件 | 职责 | 当前状态 |
|---|---|---|---|
| 仿真核心 | `sorting/simulation.py` | 随机场景、10 ms 步进、合成检测（40 ms 间隔/延迟、X/Y 噪声 0.25/0.15）、抓放状态机、结果与事件日志 | 已实现并测试 |
| 传送带状态机 | `sorting/belt.py` | 红外消抖（30 ms）、迎面端点换向、驱动关闭互锁（300 ms）、停止/急停/双端遮挡/长遮挡（8 s）故障、运动版本 `epoch` | 已实现并测试 |
| 跟踪 | `sorting/tracking.py` | 带门限（45）的最近邻关联、速度估计、TTL（0.25 s）、换向清零、目标筛选与接触点预测 | 已实现并测试 |
| 动画与导出 | `sorting/animation.py` | 中文仪表盘、轨迹/预测点、机械臂几何、交互、MP4/GIF/截图/报告导出 | 已实现并测试 |
| 合成数据 | `sorting/synthdata.py` | 由真实 `Simulation` 状态经 `SceneRenderer` 渲染生成 YOLO 数据集，真值框来自仿真 | 已实现并测试 |
| 调度协调 | `sorting/supervisor.py` | 线程安全快照、带/视觉数据接收、单任务派发、抓取取消后的恢复判定 | 预留，模拟测试 |
| 视觉适配 | `sorting/vision.py` | RGB-D 配对与时效校验、YOLO 检测像素接口、固定相机投影 | 预留，未接真实相机 |
| 设备适配 | `sorting/devices.py` | 机械臂 HTTP 兼容客户端、FAIRINO Python SDK 适配、传送带 NDJSON 客户端、配置加载 | 预留，未接设备 |
| 设备服务 | `sorting/gpio_server.py` | 100 Hz 单写者 GPIO 循环、NDJSON 请求/回包、单一控制连接与心跳租约、引脚档位 | 预留，回环测试通过 |
| 伺服执行器 | `sorting/servo.py` | 安全接近/下降/闭爪/抬升/搬运/释放的伺服轨迹，工作空间与步长保护、夹持/释放确认钩子 | 预留，假机械臂测试 |

模块边界与依赖关系与 README「系统架构」一致；设计取舍与旧 demo 对比见 [系统设计与 demo 优化 §2、§5、§6](docs/系统设计与demo优化.md)。

---

## 3. 核心数据结构

| 结构 | 文件 | 关键字段 | 说明 |
|---|---|---|---|
| `Detection` | `tracking.py` | `label, x, y, stamp, confidence, z` | 统一度量坐标系；仿真与真机共用；`stamp` 为采集时刻 |
| `Track` | `tracking.py` | `id, label, x, y, stamp, vx, vy, hits, z` | ID 由关联产生，**不读取仿真物体内部 ID**；`predict(t)` 做线性外推 |
| `PickPlan` | `tracking.py` | `track_id, label, x, y, contact_at, epoch, z` | 预测接触点；`epoch` 用于运动状态变更时失效 |
| `Snapshot` | `servo.py` | `epoch, belt_mode, belt_received_at, track` | 调度器给执行器的只读一致快照 |
| `CycleConfig` | `servo.py` | 姿态/偏移/接近向量、工作空间上下界、各阶段时长、时效与速度上限 | 真机标定参数，模板中未给出具体值 |
| `config.example.json` | 根目录 | `robot / conveyor / vision / calibration` 四组 | 本地 `config.json` 被 `.gitignore` 排除；离线仿真不读取 |

目标筛选条件（`InterceptPlanner.eligible`）：类别为 `apple`/`orange`、置信度 ≥ 0.7、连续观测 ≥ 4 帧、观测新鲜度 `0 ≤ now − stamp ≤ 0.12 s`。接触点预测公式：

```text
p(t_contact) = p(t_capture) + v × (t_contact − t_capture)
```

时间差已包含图像与执行链路延迟，不重复叠加。

---

## 4. 接口设计

### 4.1 命令行入口

| 命令 | 作用 | 依赖 |
|---|---|---|
| `python main.py` | 默认完整离线交互动画（`seed=7/count=12/speed=70`） | Pillow + Tkinter |
| `python -m sorting.animation --interactive --seed 12 --count 14 --speed 60` | 自定义参数交互演示 | 同上 |
| `python -m sorting.animation --export --output outputs` | 导出 MP4/GIF/阶段截图/JSON 报告 | 另需 NumPy、imageio-ffmpeg |
| `python -m sorting.simulation --headless --seconds 60 [--seed --count --speed]` | 无界面确定性仿真，标准输出 JSON 报告 | 仅标准库 |
| `python -m sorting.vision --config config.json` | 只读真实相机检测（预留） | 另需 opencv-python、ultralytics |
| `python -m sorting.gpio_server --pin-profile <profile>` | 设备端传送带 NDJSON 服务（预留） | 仅运行在树莓派，需 `RPi.GPIO` |
| `conveyor-sorter` / `conveyor-sorter-sim` | 可编辑安装后的命令别名 | 同对应模块 |

参数约束来自代码：`count ∈ [2,16]`、`0 < speed ≤ 150`、仿真步长 `0 < dt ≤ 0.02 s`、`direction ∈ {-1,+1}`、导出帧率须为 `1～60` 的整数。

### 4.2 配置接口

`config.example.json` 为通用模板，保留 `null`、占位字符串与未验证标记；实际设备地址保存在本地 `config.json`。

| 分组 | 内容 | 模板状态 |
|---|---|---|
| `robot` | 主机、HTTP 地址、机械臂内网控制器地址、SDK 路径、伺服周期、工具号/用户坐标号 | 占位符 / `null` |
| `conveyor` | TCP 地址、端口、引脚档位、互锁/消抖/心跳超时 | 端口 `8080`；引脚 `must_confirm` |
| `vision` | 权重路径、内参、`T_base_camera`、安装方式、RGB-D 配对与时间条件 | 矩阵/变换为 `null`；安装方式 `must_confirm_fixed_or_wrist` |
| `calibration` | 箱位、待机位、抓取偏移、工作空间、夹爪时间、验证标记 | 多为 `null`；`validated=false` |

### 4.3 真机预留接口

| 接口 | 位置 | 契约要点 | 状态 |
|---|---|---|---|
| `RobotHTTP.request/move/jaw/pose` | `devices.py` | JSON 请求；运动成功需同时满足 `move_accepted` 与 `verification.success`；HTTP 速度限制整数 `1～99`（旧服务端 `%100` 会把 100 变 0）；**运动不重试**（超时可能已执行） | 兼容旧静态点位服务 |
| `FairinoArm.servo_start/servo/servo_end/stop` | `devices.py` | 走官方 Python SDK 的 `ServoMoveStart/ServoCart/StopMotion`；位姿为六维 mm/度；错误码非 0 抛 `DeviceError` | 需控制器联调 |
| `ConveyorClient.request` | `devices.py` | 逐行 NDJSON；请求 ID 必须正整数且递增；响应 ID 不匹配时抛错并**禁止重试运动**；缓冲上限 64 KB | 回环测试通过 |
| `gpio_server.serve` | `gpio_server.py` | 单一控制连接 + 心跳租约（0.6 s）；每扫描最多处理 8 请求；最多 8 个连接；反向前先关闭两路驱动；退出时全部输出拉低并 `cleanup()` | 假 GPIO 测试通过 |
| `HTTPImageSource.read` | `vision.py` | RGB-D 必须可用且时间戳差 ≤ 0.03 s；帧龄 ≤ 0.15 s；服务时钟与 ROS stamp 需同一 wall clock；返回最新帧，不堆积历史 | 未接相机 |
| `FruitDetector.detect_pixels` | `vision.py` | `ultralytics` 懒加载；置信度阈值 0.7；非苹果/橙子归为 `other` | 未接模型 |
| `Projector.project` | `vision.py` | 仅固定相机；`K` 为 3×3、`T` 为 4×4 刚性变换；深度米转毫米，5×5 中值且至少 8 个有效像素；输出为可见表面点，**非已标定 TCP 抓取位姿** | 未标定 |
| `DynamicPickCycle.execute` | `servo.py` | 单一抓取周期；每步校验 epoch/目标/时效/工作空间/TCP 步长；`verify_grip`/`verify_release` 必须为真实物理或视觉反馈；异常时 `arm.stop()` 且不盲目开爪或回退 | 假机械臂测试通过 |
| `SortSupervisor.run_one` | `supervisor.py` | 单机器人工作者调用；`update_belt`/`update_detections`/`snapshot`/`run_one` 线程安全；可能夹持时进入 `requires_recovery` 并停止系统 | 模拟测试通过 |

---

## 5. 数据流

### 5.1 仿真路径（默认）

```text
Simulation.__init__(seed,count,speed)
  → 随机布置苹果/橙子/杂物 + belt.start(1, 0.0)
  → 每 10 ms step():
      belt.tick(now, front/rear)          红外消抖 → REVERSING → 互锁 → 反向，epoch++
      fruit.x += direction × speed × dt
      每 40 ms 生成 Detection(x+noise, y+noise, stamp=t, conf=0.98) 入帧队列
      延迟 40 ms 出队 → tracker.update(仅 epoch 相同的帧)
      phase=idle  → select_approach_target → 锁定 target_id
      phase=approach → 安全高度预接近；校验 epoch/eligible/端点到达时间窗口
                      满足则生成 PickPlan(预测接触点, contact_at, epoch)
      phase=intercept → 插值下降；t≥contact_at 时按距离阈值(16)判定抓取
      phase=lift/place/release/retract → 按类别入箱 → counts++ → 复位
  → complete = 无目标水果 且 held 为空 且 phase=idle
  → SceneRenderer.render → encode MP4/GIF → animation_report.json
```

换向期间：预接近阶段保留目标并计数 `approach_replans`；已承诺下降但运动版本变化则取消（`cancelled++`）并抬起复位；已夹住的水果继续分类搬运。详见 [系统设计与 demo 优化 §3](docs/系统设计与demo优化.md)。

### 5.2 真机路径（预留）

```text
RGB-D 相机 → HTTPImageSource.read()            配对/时效校验 → RGBDFrame
           → FruitDetector.detect_pixels()      YOLO → 像素中心/置信度
           → Projector.project()                深度 + 内外参 → Detection(基座 mm)
           → SortSupervisor.update_detections() 时效/epoch 校验 → Tracker

传送带 → gpio_server.serve() → BeltController → GPIO 驱动
       → NDJSON status(含 epoch) → ConveyorClient → SortSupervisor.update_belt()
       → SortSupervisor.snapshot() → DynamicPickCycle（每步校验 epoch 与跟踪）
       → FairinoArm.servo* → 夹爪反馈 → 计数

SortSupervisor.run_one() → InterceptPlanner.choose() → DynamicPickCycle.execute()
       → 成功计数 / PickCancelled → 空爪恢复或系统故障锁存
```

真实链路要求相机采集、传送带通信与机械臂控制分属独立线程/进程；红外与急停必须在设备本地持续执行，不等待图像推理或 HTTP 请求。腕部相机需使用采集时刻的 `T_base_tool(t) × T_tool_camera`，静态 `Projector` 不适用。

---

## 6. 状态机与时序

传送带状态（详见 README「关键控制逻辑」的 Mermaid 图）：

```text
STOPPED ──start(+1/−1)──> FORWARD / REVERSE
FORWARD ──右端稳定遮挡──> REVERSING ──互锁 300 ms──> REVERSE
REVERSE ──左端稳定遮挡──> REVERSING ──互锁 300 ms──> FORWARD
任意运行态 ──stop/心跳丢失──> STOPPED（不自动恢复）
任意态 ──急停──> ESTOP（锁存）；──双端/长遮挡──> FAULT
ESTOP/FAULT ──reset() + 显式 start()──> FORWARD / REVERSE
```

关键点：`epoch` 在 `(mode, direction)` 变化时递增，抓取任务保存生成时 `epoch`，不一致即失效；正反输出始终互斥；`REVERSING` 期间两路驱动先关闭再施加反向；停止撤销待执行换向，不等待物体运动到端点。

---

## 7. 边界与异常场景

| # | 场景 | 处理策略 | 代码依据 |
|---|---|---|---|
| 1 | 端点红外持续抖动/单次遮挡 | `DebouncedInput` 需稳定 30 ms 才确认；短抖动不改变方向 | `belt.py:DebouncedInput` |
| 2 | 持续遮挡迎面端点 | 只触发一次换向；刚离开触发端时保持离开方向，不反复翻转 | `belt.py:tick` / 测试 `test_sensor_reverses_once_after_dead_time` |
| 3 | 双端同时遮挡 / 端点遮挡超过 8 s | 进入 `FAULT`，撤销正反驱动，需 `reset()` + 显式启动 | `belt.py:tick` |
| 4 | 急停 / 物理停止 / 心跳丢失 | 立即撤销驱动；急停锁存；普通停止取消待执行换向且不自动恢复 | `belt.py:tick/stop` |
| 5 | 启动驶向已稳定遮挡的目的端 | 拒绝启动，允许朝清空方向启动 | `belt.py:start` / `test_start_cannot_drive_toward_an_obstructed_endpoint` |
| 6 | 杂物被检测 | 类别 `other` 不进入抓取候选，但同样触发端点红外 | `tracking.py:eligible` / `simulation.py` |
| 7 | 误检低置信度 / 连续观测不足 | `confidence < 0.7` 或 `hits < 4` 不参与目标选择与计划校验 | `tracking.py:eligible/valid` |
| 8 | 预测接触点偏离 / 目标被替换 | `valid()` 检查 epoch、标签、置信度、新鲜度与容差（16），失败即取消 | `tracking.py:valid` |
| 9 | 换向 / 停止导致运动版本变化 | 已承诺下降的任务取消并抬起；预接近阶段保留目标、等待新观测重新估计 | `simulation.py:_approach/step` |
| 10 | 空检测帧 / NaN/Infinity 时间戳 / 检测时间戳不一致 / 非有限坐标或置信度 | 拒绝或忽略，不污染跟踪器时间状态 | `tracking.py:update` / `test_regressions.py` / `test_sorting.py` |
| 11 | 乱序帧 | `stamp <= last_stamp` 直接忽略 | `tracking.py:update` |
| 12 | RGB-D 未配对 / 时间差过大 / 帧过期 / 时钟不一致 | 抛 `DeviceError`；重复相机时间戳返回 `None`（不重复投递） | `vision.py:HTTPImageSource.read` / `test_vision.py` |
| 13 | 深度无效 / 分辨率不匹配 | 少于 8 个有效深度像素则跳过该目标；分辨率不一致抛 `DeviceError` | `vision.py:Projector.project` |
| 14 | 相机内参/外参非法 | `K` 非 3×3、`T` 非 4×4 刚性变换或非有限值 → `ValueError`；未确认配准直接拒绝 | `vision.py:Projector.__init__` |
| 15 | 舵机目标越界 / 步长超限 / 超时 | 工作空间上下界 + 最大 TCP 步长 + 时效预算校验，失败抛 `PickCancelled` 并 `arm.stop()` | `servo.py:_segment` / `test_servo_network.py` |
| 16 | 夹持不确定 | `carrying` 在提交闭爪时即置位；`verify_grip` 失败不释放、不盲目回退；调度器进入 `requires_recovery` 并停系统 | `servo.py:execute` / `supervisor.py:run_one` |
| 17 | 运动指令返回但非最终到位 | HTTP 运动需同时检查 `move_accepted` 与 `verification.success`；超时不重试 | `devices.py:RobotHTTP.move` |
| 18 | 网络断连 / 心跳超时 / 请求 ID 不匹配 | 断线抛 `DeviceError`；控制连接租约超时 → `stop()`；ID 不匹配不重试运动 | `devices.py:ConveyorClient` / `gpio_server.py` |
| 19 | 多连接争用 / 缓冲背压 | 仅 owner 可 `start/reset`；最多 8 连接、每扫描最多 8 请求、收发缓冲上限 64 KB | `gpio_server.py:serve/dispatch` |
| 20 | 机械臂 HTTP 速度 100 被旧服务端取模成 0 | 客户端拒绝非 `1～99` 整数，且在发请求前校验 | `devices.py:RobotHTTP.move` |
| 21 | 媒体导出中途失败 | 临时目录渲染/编码，成功后再替换正式文件并最后更新报告；失败清理临时内容、保留旧结果 | `animation.py:export` / `test_media.py` |
| 22 | 中文字体缺失 | 优先微软雅黑，回退 DejaVu；回退字体不保证中文正确显示 | `animation.py:SceneRenderer.__init__` |

更多历史缺陷与修复对照见 [优化验证记录](docs/优化验证记录.md)。

---

## 8. 测试策略

全部测试离线运行：网络仅用 `127.0.0.1` 与模拟对象，不访问设备主机、不加载真实模型权重、不调用外部 API。

| 层次 | 文件 | 覆盖 |
|---|---|---|
| 状态机与场景 | `tests/test_sorting.py` | 红外消抖/换向/互锁/故障、跟踪关联与速度、计划失效、适配器参数校验、全段分拣 |
| 边界回归 | `tests/test_regressions.py` | 启动方向保护、非法时间戳、200 组参数矩阵（10 种子 × 4 数量 × 5 带速）、完成条件 |
| 调度 | `tests/test_supervisor.py` | 成功计数、故障不自动恢复、空爪恢复、预换向帧丢弃、恢复锁存、输入校验、等待态 |
| 伺服与网络 | `tests/test_servo_network.py` | 完整抓取周期、换向取消、夹持未确认、步长限制、假 GPIO TCP 回环与退出清理 |
| 动画几何 | `tests/test_animation.py` | 播放状态、机械臂全包络边界、默认周期约束 |
| 视觉适配 | `tests/test_vision.py` | RGB-D 配对/时效/时钟校验、标签归一化、配准门控（用 fake 模块，无 cv2/numpy） |
| 合成数据 | `tests/test_synthdata.py` | YOLO 标签格式、确定性、manifest 与预览图（需 numpy） |
| 媒体编码 | `tests/test_media.py` | GIF 时间戳、导出失败保留旧文件、非法帧率（需 NumPy/imageio-ffmpeg） |

运行方式：

```powershell
python -m unittest discover -s tests -v
python -m compileall -q sorting tests main.py
```

仅安装基础依赖（Pillow）时，媒体与合成数据测试会自动跳过；完整覆盖需安装动画可选依赖 `pip install -e ".[animation]"`。CI（`.github/workflows/tests.yml`）在 Windows / Python 3.10、3.12、3.14 上安装 `.[animation]` 后跑全套测试、60 秒确定性场景与语法编译检查。

---

## 9. 假设与待确认

以下内容无法仅凭仓库内文件确认，标注为假设或待确认，真机实施前须逐项复核：

1. **真机互锁与消抖时间**：当前 300 ms 互锁、30 ms 消抖、8 s 长遮挡阈值均为演示参数。实际互锁必须覆盖电机真实减速/停止时间；"输出已关闭"或 GPIO 方向状态不等于真实零速反馈，**待实测**。
2. **坐标与速度单位**：仿真采用示意 mm 坐标系，带速 `0～150` 为演示尺度。真机需统一基坐标毫米、工具轴偏移与相机变换，**待标定**。
3. **机械臂模型**：动画中的机械臂、夹爪、抬升与箱内累积用于展示完整动作链，不是实机动力学或逆运动学结果；真实可达空间、抓取姿态、安全接近路径**待测定**。
4. **引脚档位**：`PIN_PROFILES` 的 `run_py` / `test_server_py` 两套 BOARD 引脚来自旧 demo 对照表，配置模板标为 `must_confirm`。实机接线必须核对后显式选择，**假设不可直接套用**。
5. **相机安装形式**：配置模板 `camera_mount = must_confirm_fixed_or_wrist`。`Projector` 仅适用固定相机；腕部相机需要采集时刻的 `T_base_tool(t) × T_tool_camera`，**待确认**。
6. **相机内外参与手眼变换**：`camera_matrix`、`T_base_camera`、箱位、待机位、抓取偏移、工作空间、夹爪时间均为 `null` 或 `validated=false`，**待标定**。
7. **夹持/释放确认**：`verify_grip` / `verify_release` 是回调参数，测试中以 `Mock(True)` 代替。真机必须使用物理或已验证的视觉反馈，不能以串口 ACK 代替，**待接入**。
8. **时钟映射**：`HTTPImageSource` 假设服务响应时间戳与 ROS stamp 使用同一 wall clock。若启用 `/use_sim_time` 或相机设备时钟，需显式映射，**待确认**。
9. **投影结果语义**：`Projector.project` 输出的是可见表面点，代码注释明确说明其**不是**已标定 TCP 抓取位姿；能否直接用于抓取**待验证**。
10. **控制器看门狗与恢复路径**：`config.calibration.controller_watchdog_verified = false`，控制器级看门狗、断线恢复与急停后复位流程**待实机验证**。
11. **模型与训练域**：自有权重训练于渲染风格合成域；真实相机照片需补充真实数据混合训练，量化/算子精简的 mAP 损失需在目标硬件复核。模型权重本体不在仓库中。
12. **Linux 中文显示**：回退字体 DejaVu 不保证中文正确显示，需按实际环境在 `SceneRenderer` 中适配字体路径。
13. **部署拓扑与性能数据**：README 中的延迟/FPS、mAP、种子统计均为特定本机环境的实测快照，不作为实机产能或精度承诺；目标机需重新实测。
