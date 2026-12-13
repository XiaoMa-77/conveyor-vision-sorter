# 自有权重训练报告（合成传送带水果数据集）

- 时间：2026-10-26 02:02　主机：小马
- 基础权重：models/yolov8n.pt　数据集：datasets/conveyor_fruits/fruit.yaml（seed 42，train 240 / val 60）
- 训练：epochs=60 imgsz=640 batch=16 device=cpu　最佳权重：`models/fruit.pt`（best.pt）

## 验证集指标（ultralytics val，IoU 0.5..0.95）

| 指标 | 数值 |
|---|---|
| Precision | 0.9950 |
| Recall | 0.9889 |
| mAP@0.5 | 0.9942 |
| mAP@0.5:0.95 | 0.9746 |

复现：`python scripts/gen_dataset.py && python scripts/train_fruit.py`
