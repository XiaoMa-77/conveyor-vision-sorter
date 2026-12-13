# FR5 MuJoCo 仿真：第一阶段

本文保留独立关节控制入口的说明。后续已完成三维分拣闭环，完整启动与学习流程见 [中文学习手册](LEARNING_GUIDE_ZH.md)，验收见 [操作记录](FR5_WORKLOG.md)。本文“没有夹爪、逆运动学”等描述仅针对 `sorting.fr5_sim` 这个第一阶段入口。

本阶段提供标准 FR5 V6 的三维显示、六关节独立控制、初始姿态保持和自动演示。
这是独立的离线入口，不连接机械臂控制器，也不改变原来的 `python main.py` 二维演示。

## 启动

在仓库根目录执行，使用现有的 Python 虚拟环境：

```bash
source .venv/bin/activate
python -m pip install -r requirements-mujoco.txt
python scripts/prepare_fr5.py
python -m sorting.fr5_sim
```

本机已完成安装和模型准备，后续只需激活环境并执行最后一条命令。
本机 NVIDIA/Wayland 的默认 GLX 上下文创建失败，已验证可用的启动命令是：

```bash
python -m sorting.fr5_sim --software-rendering
```

该选项仅对当前进程启用 Mesa 软件渲染，不安装或修改显卡驱动。
自动演示：

```bash
python -m sorting.fr5_sim --demo --software-rendering
```

自动演示每 3 秒运动一个关节，每个关节偏离初始位置最多 12°，18 秒循环一次。
关闭三维窗口即可退出；终端会打印关节位置、跟踪误差和接触统计。
Linux 存在 `DISPLAY` 时，交互窗口优先使用 X11/XWayland，避开部分 Wayland/NVIDIA 环境下 GLFW 退出卡住的问题；不会更改系统设置。

## 操作

先点击三维窗口让它获得键盘焦点。使用键盘上方的数字键。

| 按键 | 功能 |
|---|---|
| `1`～`6` | 选择 J1～J6，默认 J1 |
| `=` 或 `+` | 所选关节的目标角增加 5° |
| `-` | 所选关节的目标角减少 5° |
| `R` | 通过伺服逐渐回到初始姿态 |
| `D` | 开启/关闭六关节自动演示 |
| `P` | 暂停/继续物理仿真 |
| 鼠标左键拖动 | 旋转观察视角 |
| 鼠标滚轮 | 缩放 |

操作状态会显示在启动程序的终端中。按 `=` 或 `-` 会退出自动演示，切换到手动控制。
初始姿态（度）：`[0, -90, 90, -90, -90, 0]`。
代码内部统一使用米、弧度、仿真秒，终端将关节角换算成度展示。

## 模型来源与复现

- 来源：<https://github.com/FAIR-INNOVATION/frcobot_ros2>
- 固定提交：`eea6fb85abd4f3d6beb5913eaab37bf2161a220b`
- 型号文件：`fairino_description/urdf/fairino5_v6.urdf`，不是 FR5C 或 FR5WML。
- 使用官方 URDF 的六个关节轴、原点变换、限位、质量和惯量，以及对应的七个 STL。
- `scripts/prepare_fr5.py` 下载固定版本，生成 MuJoCo 场景并实际加载检查六关节/六执行器。
- 所有下载与转换产物都放在 Git 已忽略的 `.runtime/fr5/`，无需 ROS2 或 xacro。
- `.runtime/fr5/source.json` 保存来源 URL、版本及每个源文件和生成场景的 SHA-256。
- 上游仓库未提供完整模型许可证，包中仍为 `TODO: License declaration`。此项目只保存下载/转换代码，不将这些模型资产重新分发或改标为 MIT。

转换直接保留 URDF 的运动学关系。验证时独立组合 URDF 变换，并与 MuJoCo 中所有活动连杆的坐标与旋转逐一比较。
末端彩色标记是 `wrist3_link` 的参考原点，不是经过标定的夹爪 TCP。

## 控制与碰撞边界

- 物理步长 2 ms，使用 `implicitfast` 积分器。
- 六个位置伺服具有独立 PD 增益，输出力矩范围采用上游 URDF 的 effort 值。
- 控制目标每秒最多变化 30°；这是目标变化率限制，不是实际关节速度的硬约束。
- 启用模型重力补偿，增益为本阶段仿真调试值，不代表真实 FR5 控制器参数。
- 使用 STL 的凸包作碰撞形状；基座与肩部轴承的设计重叠显式排除。
- 地面、底板和其余可碰撞部件参与接触计算，但尚未完成全工作空间碰撞验证或避障规划。
- 没有夹爪、逆运动学、传送带分拣或视觉接口；这些是后续阶段工作。
- 上游惯量与几何沿用源数据，尚未对照具体实物测量，当前结果不能作为真机精度或负载验收。

## 验证和报告

无需图形窗口验证动力学：

```bash
python -m sorting.fr5_sim --headless --demo --seconds 18 --report .runtime/fr5/demo_report.json
python -m unittest discover -s tests -p test_fr5_sim.py -v
```

保存预览（需要可用的 OpenGL；纯服务器可按环境配置 `MUJOCO_GL=egl` 或 `osmesa`）：

```bash
python -m sorting.fr5_sim --headless --seconds 1 --software-rendering --screenshot .runtime/fr5/preview.png
```

报告包括每个关节的角度、控制跟踪误差、运动幅度、腕部参考点位置、当前/最大接触数和数值告警数。
测试覆盖三组姿态的运动学一致性、六关节独立运动/保持、目标速率限制、非法目标、暂停、手动限位及六关节自动演示。
未安装 MuJoCo 或尚未准备模型时，新测试会跳过，不阻断原项目测试。

本机验证（Python 3.14.4 / MuJoCo 3.17.0）：原项目与新增测试共 76 项全部通过；18 秒自动演示中六轴实际运动幅度分别约为 11.94°、11.97°、11.94°、11.91°、11.86°、11.83°，全程接触数与数值告警数均为 0。演示之后保持初始目标，六轴均可在测试允许的 0.15° 误差内稳定。软件渲染的实际窗口启动、运行和退出已验证。
