# FR5 工位验证说明

## 已验证的范围

`sorting.mujoco_sim` 通过 `SortSupervisor`、`Tracker`、`InterceptPlanner` 和 `DynamicPickCycle` 走同一条控制路径。MuJoCo 以 1 ms 步长积分，模拟伺服周期为 8 ms。相机每 40 ms 采样一次，观测延迟 40 ms。它按 640 × 360 针孔模型每隔 8 像素取一条射线，使用可见表面的材质色和深度拟合球心。它没有运行真实相机驱动或 YOLO。

机械臂采用[法奥 FR5 标称 DH 尺寸](https://fairino-doc-en.readthedocs.io/4.0.1/CobotsManual/robot_brief_introduction.html)和[官方 V6 模型的关节范围](https://github.com/FAIR-INNOVATION/frcobot_ros2/blob/eea6fb85abd4f3d6beb5913eaab37bf2161a220b/fairino_description/urdf/fairino5_v6.urdf)。默认 `v6` 使用官方连杆网格、惯量与关节范围，以数值法求解固定朝下的 TCP 姿态。`proxy` 使用简化连杆与单支解析逆解。两者使用重力补偿和仿真驱动，实际设备版本待核对。

| 组件 | 物理实验采用的假设 | 需要独立确认 |
|---|---|---|
| 腕部相机 | 焦距 300 px，主点 (320, 180)，虚拟光心和安装角 | DaBai DCW 实物身份、内参、配准、深度单位、曝光与法兰时钟 |
| 平行夹爪 | 法兰至抓取中心 230 mm，初始净开口 94 mm | JODELL 具体型号、加长指与软垫几何、负载、TCP、夹力与闭合延迟 |
| 输送面 | 840 × 210 mm，红外间隔 680 mm，换向间隔 0.3 s | 现场带面与基座关系、双向带速、停车滑行、双端输入和停稳反馈 |
| 物体与料箱 | 直径 64 mm、105 g 的单球或一红一橙双球，假设箱位 | 真实物体形状、摩擦、装箱空间、避障和掉落判据 |

传送面按跑步机方式循环，每步将平面滑动关节归中并保留切向速度。水果有自由关节，接触力决定滚动、夹持和掉落。仿真未模拟变频器制动、电气响应与控制器内部伺服。红外往返场景另用平底物体。下降时换向的故障场景用注入信号触发中止。

## 复现

```powershell
python -m pip install -e ".[animation,physics]"
python scripts/prepare_fr5.py
python -m unittest discover -s tests -v
python -m sorting.mujoco_sim --speed 25 --speed 40 --speed 50 --speed 60 --speed 75 --speed 100 --report matrix.json
```

[逐项报告](fr5-station-report.json)中的 `speed_mm_s` 为带面速度指令。球体滚动时其平移速度与带面不同。`close_gap_mm` 是闭爪指令发出时 TCP 与球心的距离，`lift_pad_forces_n` 是抬升后两指的法向力，`peak_command_gap_mm` 是模拟指令位置与当时 TCP 位置的峰值差，正常分拣场景最大为 16.57 mm。这些值不能用于设置现场容差。`round_trip` 的转换记录依次为方向、仿真秒数、物体中心 Y 坐标毫米数。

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


## 工位控制接口

目标硬件为 FR5、JODELL 平行夹爪、腕部 Orbbec DaBai DCW 和树莓派 GPIO 双端低有效红外。`SiteStation` 与主工位共用 `StationPlanner`、`SortSupervisor` 和 `DynamicPickCycle`。实体接口从本站 `config.json` 读取配置，仿真不会把场景中的位姿写入控制器。

### 数据与职责

| 接口 | 调用约定 |
|---|---|
| `SiteIO.arm` | 已匹配控制器的机械臂适配器，伺服周期须与配置一致。现场适配器负责控制器连接、超时和独立看门狗 |
| `pose_at(source_stamp)` | 返回同一时钟上的 `WristPose`，包含曝光时的 `T_base_flange`。控制器只有 TCP 时，需先结合本站 `T_flange_tcp` 变换为法兰位姿 |
| `SiteStation.frame(frame, exposure_epoch)` | 由独立采集线程提交已配准的 BGR 和米制深度。`frame.stamp` 为本地单调采集时间，`source_stamp` 为曝光源时间。换向前采集的帧必须保留原始 epoch |
| `SiteStation.belt(status, received_at)` | 需要 `mode`、`epoch`、整数 `direction`、布尔 `front/rear` 和本地单调接收时间。旧桥只读缓存缺少运动版本，不能直接驱动调度 |
| `permit(tool, user)` | 独立控制许可、传感器与控制器状态和工具/用户号匹配才返回 True。回调必须非阻塞，读取现场监控的最新状态 |
| `jaw(close)`、`feedback()` | 指令须明确返回 True。反馈返回单调时间和 RG 状态字典。闭合、抬升、搬运逐次要求更新样本，故障或掉落均拒绝 |
| `deposited(label)` | 返回单调时间与独立落箱确认。仅有张爪反馈不能计数 |
| `stop_all()` | 独立请求机械臂与输送机停止，处理部分通信失败，保留可能的持物状态。现场仍需独立安全回路 |

`SiteStation(path, io)` 在完整配置通过后才加载本站检测权重。`io` 必须由现场集成代码显式注入。`run_one()` 是可能产生真实运动的接口，不能用于探测设备。它不会自动启动传送带或执行未经标定的退避。工位没有绑定驱动的默认实机启动命令。接口验证用例见 [test_site.py](../tests/test_site.py)，测试中的数值和假反馈仅用于单元测试。

`motion.tcp_workspace_mm` 覆盖待机、搬运和放置，`calibration.belt_workspace_mm` 只过滤带上观测点。`side_margin_mm` 和 `end_margin_mm` 从带宽和红外间距的两侧各扣除一次。两条 `*_route` 使用 `waypoints` 数组，`release_index` 从零起算，释放点必须与对应箱位一致，最后一点必须回到待机位。相机投影得到的是可见表面点，抓取中心偏移必须独立标定。

### 模型与验证边界

固定相机实验继续使用原有的 YOLO、ROS 2 和 MoveIt 2 描述。其夹具、碰撞体、相机标定和权重均不自动复用于腕部工位。ROS 2 的仿真节点不会向真机发布关节命令。主工位运动使用数值逆解与限速控制，尚未对现场障碍物进行 MoveIt 轨迹验证。实测参数和安全验收前不要运行实体动作。

官方资产由准备脚本保存在本地，可用 `FR5_ASSET_DIR` 指定含 `scene.xml`、`source.json` 与 `meshes` 的目录。`--arm proxy` 可在不下载网格时运行。旧版简化模型的结果保留在[历史报告](mujoco-report.json)。
