# Changelog

## 0.5.0 (2026-12-13)

- 增加 FR5 六轴简化模型、腕部观测、双指摩擦接触、红外往返和故障回归场景。
- 调度器校验输送方向和反馈时序，夹爪任务执行前复查状态，搬运中再次校验持物反馈。
- 新增离线参数检查、板端历史状态回放和只读 HTTP 检查。真机联动仍待工位标定与现场验收。

## 0.4.0 (2026-10-26)

自有权重训练闭环：仿真数据 → 训练 → ONNX → 双后端评测，全链路一条命令复现。

- 新增 `sorting/synthdata.py`：用真实 `Simulation` 状态经 `SceneRenderer` 渲染并裁剪
  传送带区域，标注框来自仿真真值；光度扰动增强；确定性 seed；YOLO 格式输出与
  manifest；数据集预览图生成。
- 新增 `scripts/gen_dataset.py` / `scripts/train_fruit.py` / `scripts/eval_fruit.py`：
  数据生成（240/60 张、3018 框）、yolov8n 迁移训练（CPU 60 epochs，mAP50 0.9942 /
  mAP50-95 0.9746）、全新场景闭环评测（P 0.989 / R 1.000 / F1 0.995，PyTorch 与
  ONNX 双后端 93:93 框零差异）+ 检测可视化证据图。
- 训练域与演示截图同渲染器：自有权重在 `outputs/tracking.png` 检出 13 框
  （COCO 参考权重在该域检出 0 框）。
- 新增 8 项离线测试 `tests/test_synthdata.py`（无视觉依赖，CI 安全）。
- README 新增"自有权重训练闭环"章节；证据报告入 `docs/`；版本 0.4.0。

# 更新记录

## 0.3.2 — 2026-10-24

### 文档

- 完整基准报告提交入仓：`docs/benchmark-report.md`（环境、计时口径、复现命令与同日复跑记录，两轮独立运行结论一致），README 链接之。
- 「系统架构」一节以框架图 `docs/architecture.png` 取代 Mermaid 流程图；传送带状态机的 Mermaid 状态图保留。

## 0.3.1 — 2026-10-24

### 文档配图

- README 新增配图：三层系统框架图（`docs/architecture.png`，表现层 / 仿真核心层 / 预留设备层）与关键控制机制图（`docs/mechanism.png`，传送带状态机 + 动态拦截五步预测）；与既有 Mermaid 图互补，Mermaid 保留供文本模式阅读。

## 0.3.0 — 2026-10-24

### 部署与性能

- 新增 `scripts/export_onnx.py`：ultralytics YOLO 官方 export API 与通用 `torch.onnx.export`（batch 维动态轴）两条导出路径，导出后用 onnxruntime 做加载自检并打印张量信息。
- 新增 `scripts/benchmark.py`：对比 PyTorch 与 ONNX Runtime CPU 推理，预热 5 次、计时 30 次统计均值 / P50 / P95 与 FPS，输出终端表格并写入 `reports/benchmark.md`。
- 使用 COCO 参考权重 `yolov8n` 完成 Windows CPU 端到端实测：单帧端到端延迟 27.94 ms 降至 25.40 ms（约 1.10x，35.8 提升至 39.4 FPS）；水果权重到位后以相同命令复现。
- README 新增"性能与部署"一节：导出与基准命令、实测数据、精度评估前置条件（仓库暂无验证集）及 TensorRT / 边缘设备路线说明。
- `requirements-vision.txt` 与 pyproject `vision` 可选依赖补充 onnxruntime、onnxslim；新增 `[tool.ruff]`（line-length 100）；`.gitignore` 排除 `*.onnx` 与 `/reports/`。

## 0.2.0 — 2026-10-24

### 抓取与控制

- 离线抓取分为安全高度预接近与短程下降拦截。预接近可跨越传送带换向，利用新检测重新估计；下降前检查全场物体的端点到达时间。
- 修复高带速、多物体场景反复取消而不分拣的问题；保持原配置带速与两端红外规则，正常抓取无需停带。
- 目的端已稳定遮挡时拒绝向该端启动，允许朝无遮挡端运行。
- 跟踪器拒绝空检测帧的 NaN/Infinity 时间戳，避免污染时间状态。

### 动画与导出

- 调整机械臂示意图几何，固定连续肘部解，完整关节包络保持在场景区域。
- 完成状态统一为目标水果全部入箱、夹爪空载且机械臂复位。
- 统一交互入口与播放状态；暂停后的重置恢复播放，清理旧时间累积。
- GIF 改为 FFmpeg 两遍流式编码，校准时间戳；不再在 Python 中缓存全部 GIF 帧。
- 完成渲染和编码后再替换正式输出，成功清单最后更新。渲染/编码失败保留旧媒体。
- 更新完整 MP4、GIF、阶段截图与含场景参数和 GIF 时长的报告。

### 验证

- 新增 200 组确定性场景矩阵、全工作段绘制边界、播放状态和真实小文件媒体编码测试。
- CI 安装动画依赖，覆盖 GIF 编码与失败清理测试。
- 详细数据见 [优化验证记录](docs/优化验证记录.md)。

## 0.1.0 — 2026-10-22

- 初始离线分拣仿真、完整交互动画、MP4/GIF 与共享状态机。
- Python 设备适配及调度框架，31 项离线与模拟接口测试。
