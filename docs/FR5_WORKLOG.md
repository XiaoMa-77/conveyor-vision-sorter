# FR5 开发与操作记录

记录日期：2026-12-11。本文件保留实际开发顺序、关键决策和可复现命令；学习解释见 [学习手册](LEARNING_GUIDE_ZH.md)。

## 1. 基础版本与来源

- 原项目：`XiaoMa-77/conveyor-vision-sorter`，MIT，原版权与许可证保留。
- 个人 Fork：`fengrirui0512-cpu/conveyor-vision-sorter`。
- 基础提交：`7ae22f1`；开发分支：`feature/fr5-mujoco`。
- 模型来源：FAIR-INNOVATION/frcobot_ros2，固定提交 `eea6fb85abd4f3d6beb5913eaab37bf2161a220b`。
- 官方模型许可证声明未完成，因此模型和转换产物均在 `.runtime` 本地缓存，通过脚本下载复现，不重新分发到本仓库。

## 2. 已完成的操作顺序

| 顺序 | 操作 | 结果/证据 |
|---|---|---|
| 1 | Fork 后 clone | 保留朋友代码与历史，origin 指向个人仓库 |
| 2 | 创建 `feature/fr5-mujoco` | 新功能在独立分支开发 |
| 3 | 创建并激活 `.venv`，安装动画依赖 | 原二维演示正常启动 |
| 4 | 修复 Linux 中文字体选择 | `2251151`，中文从方框恢复正常 |
| 5 | 本地配置 Git 作者与隐私邮箱 | 完成本地提交，没有使用真实私人邮箱 |
| 6 | 安装 MuJoCo、转换固定版本 FR5 | `29ca780`；六关节控制与坐标验证 |
| 7 | 适配本机图形后端 | X11/XWayland + 可选 Mesa 软件渲染 |
| 8 | 添加教学夹爪、传送带、分类箱与自由物体 | 独立三维分拣入口 |
| 9 | 添加 IK、位姿轨迹、关节伺服 | 不瞬移机械臂，实际到位后转阶段 |
| 10 | 添加闭爪距离验证和辅助夹持约束 | 释放后自由落体，按实际箱内位置计数 |
| 11 | 复用 `Tracker`、`InterceptPlanner`、`BeltController` | 接入检测噪声/延迟、速度预测和运动版本 |
| 12 | 加入换向取消、恢复、急停保持与复位 | 使用专项集成测试验证 |
| 13 | 修复边界案例，运行矩阵并导出媒体 | 详见下一节与验收文件 |
| 14 | 整理手册、验收摘要和 GitHub Actions | 上传开发分支，创建面向本仓库 main 的 PR |

步骤 14 的远端状态应以 GitHub 的 PR 与 Actions 页面为准，不能把本地测试结果当作云端结果。

## 3. 实际遇到的问题与修复思路

### Linux 中文字体

原代码在 Windows 找微软雅黑，Linux 找不到便使用缺中文字形的 DejaVu。修复为优先寻找已有中文字体，保留原有环境回退。

### Wayland/NVIDIA 图形后端

原生 Wayland 的 GLFW 退出曾卡住；X11 直接创建 GLX 上下文又失败。最终让当前进程选择 X11 库，并提供 `--software-rendering` 启用 Mesa。已实际验证窗口启动、运行和退出，没有更改驱动。

### 腕部原点不等于工具安装面

直接把夹爪放在 wrist3 原点会使水果与腕部网格发生接触。检查编译后的几何范围后，将教学夹爪沿腕部局部 Z 方向偏移 0.10 m，再设置夹爪自身 0.12 m 的 TCP。这个偏移是仿真设计值，真机需要重新标定。

### 远端垂直抬升超出可达范围

提高水果的 Z 坐标并不保证机械臂能够到达。参数矩阵在高带速、靠近边缘抓取时发现 IK 失败。修复为限制动态抓取工作区，并在抬升时向基座方向收回，再进行高处搬运。

### 传送带被推进两次

曾同时给物体手动位移和速度，MuJoCo 又积分一次，导致实际运动速度与配置不一致，换向窗口被高估。修复为只在一个地方确定无滑移传送带位置；夹住或释放后不再覆盖物体状态。新增测试要求实测位移等于带速乘仿真时间。

### 多场景写同一个缓存文件

并行运行不同种子的测试时，写同一个 `sorting_scene.xml` 可能互相覆盖。修复为每个场景在内存中独立生成 XML 并加载，只共享只读的官方模型资产。

### 不把发出释放命令当作成功

释放后确认水果确实在对应箱内、低于箱沿且速度足够小，才增加统计。未能落箱的物体标记为 lost，并使完整验收失败。

### 原生界面文字叠加

本机原生 viewer 文字叠加在实际窗口回归中出现堆内存错误，因此移除了对该接口的依赖，交互状态输出到终端，中文状态栏由离线导出器绘制。移除后实际窗口启动、运动和退出测试正常；不能用无窗口测试代替这项检查。

## 4. 本地验收

环境：Linux，Python 3.14.4，MuJoCo 3.17.0。

```bash
python -m unittest discover -s tests -v
python scripts/validate_fr5.py --summary docs/fr5_acceptance.json
python -m compileall -q sorting scripts tests main.py
```

本次验收：84 项测试通过；16 个场景全部通过。矩阵包含种子 3/7/12、2/5/6 个物体、0.015/0.025/0.045/0.05 m/s 的选定组合，以及静态基准。

矩阵最大实际抓取误差 1.741 mm，最大完成时间 45.182 个仿真秒；全部场景没有抓空、IK 失败、数值告警或记录到的机械臂穿透接触。一个场景发生取消后恢复，这是允许并验证的行为。

默认 `seed=7, count=5, speed=0.025`：42.542 秒完成，苹果 2 个、橙子 2 个、杂物 1 个保留，4 次在运动中抓取，5 次换向。

机器可读摘要：[fr5_acceptance.json](fr5_acceptance.json)。完整事件报告在 `.runtime/fr5/validation.json`，可重新生成。

上述误差是简化仿真模型的结果，不作为真机精度或产能指标。矩阵验证的是选定组合，未穷举所有参数。

## 5. 媒体与启动复现

```bash
python -m sorting.fr5_sorting --software-rendering
python scripts/export_fr5_demo.py --software-rendering
```

媒体输出位于 `.runtime/fr5/demo/`；只上传生成代码与文本报告，不将未明确授权的官方模型资产打包进 Git。
本次视频已导出并解码核对：960×720、20 FPS、912 帧、45.6 秒，包含 42.542 秒仿真过程与结尾停留；四张阶段截图均已验证可读。

## 6. GitHub 上传流程

先 `git status` 和 `git diff` 检查，再明确指定本次功能文件暂存；已有 CHANGELOG、几份旧报告和 pyproject.toml 的行尾修改不纳入本次提交。

```bash
git diff --cached --check
git diff --cached --stat
git commit -m "feat: complete FR5 offline sorting and add learning guide"
git push -u origin feature/fr5-mujoco
```

此环境使用 GitHub CLI 已登录账号提供的凭据完成 Git 传输，不把令牌写进文件或远程 URL。PR 的 base 是你自己仓库的 `main`，head 是 `feature/fr5-mujoco`。新工作流在 Linux 上重新安装、下载固定模型、运行测试与验收矩阵，保存文本报告供检查。

不强制推送、不删除已有分支、不替换朋友原仓库。后续是否合并、何时继续接 ROS2，可按合作安排处理。
