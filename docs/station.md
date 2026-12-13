# FR5 工位验证说明

## 已验证的范围

`sorting.mujoco_sim` 通过 `SortSupervisor`、`Tracker`、`InterceptPlanner` 和 `DynamicPickCycle` 走同一条控制路径。MuJoCo 以 1 ms 步长积分，模拟伺服周期为 8 ms。相机每 40 ms 采样一次，观测延迟 40 ms。它按 640 × 360 针孔模型每隔 8 像素取一条射线，使用可见表面的材质色和深度拟合球心。它没有运行真实相机驱动或 YOLO。

机械臂采用[法奥 FR5 标称 DH 尺寸](https://fairino-doc-en.readthedocs.io/4.0.1/CobotsManual/robot_brief_introduction.html)和[官方 V6 模型的关节范围](https://github.com/FAIR-INNOVATION/frcobot_ros2/blob/eea6fb85abd4f3d6beb5913eaab37bf2161a220b/fairino_description/urdf/fairino5_v6.urdf)。模型简化了碰撞几何、惯量和驱动，使用重力补偿与固定朝下的单支逆解。实际设备版本待核对。

| 组件 | 物理实验采用的假设 | 需要独立确认 |
|---|---|---|
| 腕部相机 | 焦距 300 px，主点 (320, 180)，虚拟光心和安装角 | DaBai DCW 实物身份、内参、配准、深度单位、曝光与法兰时钟 |
| 平行夹爪 | 法兰至抓取中心 230 mm，初始净开口 94 mm | JODELL 具体型号、加长指与软垫几何、负载、TCP、夹力与闭合延迟 |
| 输送面 | 840 × 210 mm，红外间隔 680 mm，换向间隔 0.3 s | 现场带面与基座关系、双向带速、停车滑行、双端输入和停稳反馈 |
| 物体与料箱 | 直径 64 mm、105 g 的单球，假设箱位 | 真实物体形状、摩擦、装箱空间、避障和掉落判据 |

传送面按跑步机方式循环，每步将平面滑动关节归中并保留切向速度。水果有自由关节，接触力决定滚动、夹持和掉落。仿真未模拟变频器制动、电气响应与控制器内部伺服。红外往返场景另用平底物体。下降时换向的故障场景用注入信号触发中止。

## 复现

```powershell
python -m pip install -e ".[animation,physics]"
python -m unittest discover -s tests -v
python -m sorting.mujoco_sim --speed 25 --speed 40 --speed 50 --speed 60 --speed 75 --speed 100 --report matrix.json
```

[逐项报告](mujoco-report.json)中的 `speed_mm_s` 为带面速度指令。球体滚动时其平移速度与带面不同。`close_gap_mm` 是闭爪指令发出时 TCP 与球心的距离，`lift_pad_forces_n` 是抬升后两指的法向力，`peak_command_gap_mm` 是模拟指令位置与当时 TCP 位置的峰值差，正常分拣场景最大为 15.26 mm。这些值不能用于设置现场容差。`round_trip` 的转换记录依次为方向、仿真秒数、物体中心 Y 坐标毫米数。

故障场景涵盖下降换向、空手急停、相机断流、传送带遥测超时、夹爪未闭合、持物急停、拒绝释放、搬运反馈异常和零摩擦。各场景核验中止原因、夹爪命令序列、计数与恢复锁定。模拟停机仅改变控制指令，不能验证实体急停回路或实际停止距离。

## 接入前的核对顺序

1. 将本站参数保存在未跟踪的 `config.json`。执行 `python -m sorting.preflight --config config.json`。检查器验证字段、刚体变换、工作区边界、时间约束与固定姿态要求。退出码 2 表示存在问题，0 只表示清单通过，输出始终为 `motion_authorized=false`。
2. 如有历史记录，可用 `python -m sorting.commissioning --archive <目录>` 离线核对同目录内的 `communication-check.json` 和 `belt-board-readonly.json`。输出仅反映记录采集时的情况。历史定位抓放、视觉抓取和独立运输无法验证运动中同步拦截。
3. 现场明确授权后才使用 `python -m sorting.commissioning --config config.json --observe belt pose camera`。可只选其中一个服务。传送带使用 `conveyor.bridge_url`，机械臂和相机使用 `robot.http_url`。相机需 NumPy、OpenCV 和已确认的 `vision.depth_unit`（`m` 或 `mm`）。工具只允许 GET，拒绝重定向，不打印原始图像、地址或坐标，不初始化 GPIO、SDK 或串口。
4. `belt` 只查询旧桥 `/hw/status`。缓存里的两路输出为零也不能证明带面停稳。`/hw/inputs` 在旧桥上会刷新看门狗，检查器不调用它。`pose` 查询 `/get_tcp_pose`，仅验证 TCP 响应格式。`camera` 查询 `/ros/image/get`，仅检查一对 RGB-D 帧的时效、尺寸和有效深度。兼容服务的 TCP 响应不能当作曝光时刻的法兰姿态。
5. 对现场设备分别确认控制器和 SDK 版本、工具号、负载、夹爪状态和相机身份。手眼标定、法兰到抓取中心、带面及箱位、负载下停车距离通常需要标定文件或独立实测。记录误差并用未参加拟合的点复核。提交内容不包含站点配置、设备地址或用户照片。
6. 集成方需验证控制器看门狗、独立急停、防护、停止与持物恢复措施以及完整运动轨迹，按现场风险评估完成验收。参见[工业机器人系统现场验收说明](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)和[法奥伺服接口说明](https://fairino-doc-en.readthedocs.io/4.0.1/SDKManual/PythonRobotMovement.html)。

### 配置约定

所有 `T_A_B` 都将 B 系列向量映射至 A 系，格式为 4 × 4 齐次刚体变换，平移量用毫米。`T_base_belt` 采用带面中心为原点，+Y 指向正向端，+Z 向上。`belt_workspace_mm` 为基座系下的 `[[xmin,ymin,zmin],[xmax,ymax,zmax]]`。各位姿为 `[x,y,z,rx,ry,rz]`，平移用毫米，角度用度。示例未指定站点变换或放置路线。

旧硬件桥与 `sorting.gpio_server` 的 NDJSON 协议不同。后者默认只监听本机，使用 BOARD 编号，`run_py` 与 `test_server_py` 的按钮映射不同。不能把历史 WiringPi 编号当作 BOARD 编号直接填写。只读核对不需要启动新的 GPIO 服务。仿真和只读检查均不生成或下发实机轨迹。
