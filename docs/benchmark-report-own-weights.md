# 推理基准报告

- 生成时间：2026-10-26 02:02:57
- 复现命令：`python scripts/benchmark.py --pytorch models/fruit.pt --onnx models/fruit.onnx`
- 计时口径：预热 5 次，连续计时 30 次取统计量
- 操作系统：Windows-11-10.0.26300-SP0（逻辑核心 32）
- Python：3.12.10
- torch：2.14.1+cpu
- ultralytics：8.4.184
- onnxruntime：1.31.0
- numpy：2.5.4

| 后端 | 输入 | 均值延迟 (ms) | P50 (ms) | P95 (ms) | FPS | vs PyTorch |
|---|---|---:|---:|---:|---:|---:|
| PyTorch（ultralytics） | tracking.png 1280x800 | 28.05 | 28.27 | 31.34 | 35.7 | 1.00x |
| ONNX Runtime CPU | tracking.png 1280x800 | 29.26 | 29.42 | 30.20 | 34.2 | 0.96x |

输入为单帧图片；延迟含预处理与后处理（ultralytics 路径），对比的是同一预处理管线下的 PyTorch 与 ONNX Runtime CPU 后端。
