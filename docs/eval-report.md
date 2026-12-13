# 检测闭环评测报告（训练未见过的全新仿真场景）

- 时间：2026-10-26 02:03　场景数：10　真值框总数：92　种子：2024（与训练 seed 42 不同）　conf ≥ 0.5
- 匹配规则：同类且 IoU ≥ 0.5 记为 TP

| 后端 | TP | FP | FN | Precision | Recall | F1 |
|---|---|---|---|---|---|---|
| PyTorch (`models/fruit.pt`) | 92 | 1 | 0 | 0.989 | 1.000 | 0.995 |
| ONNX (`models/fruit.onnx`) | 92 | 1 | 0 | 0.989 | 1.000 | 0.995 |

两后端预测框总数（一致性检查）：PyTorch 93 / ONNX 93，差异 0
可视化证据：`outputs/detected_scene.png`（青色细框=仿真真值，彩色粗框=模型预测）

复现：`python scripts/eval_fruit.py`（需先完成训练与 ONNX 导出）
