# FR5 夹爪接触与摩擦实验

已有 MuJoCo 环境时，在仓库根目录激活环境并运行。初次安装依照 [项目说明](../README.md) 准备模型。接触夹持实验在 `feature/fr5-contact-grasp` 分支开发。

```bash
source .venv/bin/activate
python -m sorting.fr5_sorting --grasp-mode contact --software-rendering
```

点击三维画面后按 `P` 暂停或继续。按 `R` 可以重跑相同配置。关闭窗口后查看 `.runtime/fr5/sorting_report.json`。

本机的软件渲染曾在退出时偶发崩溃。现在启动入口会等待渲染线程结束，再退出进程。修复后连续通过 10 次窗口启动和退出检查。

## 对照实验

```bash
python -m sorting.fr5_sorting --headless --grasp-mode assisted --report .runtime/fr5/assisted.json
python -m sorting.fr5_sorting --headless --grasp-mode contact --report .runtime/fr5/contact.json
python -m sorting.fr5_sorting --headless --static --count 2 --grasp-mode contact --report .runtime/fr5/contact-static.json
python -m sorting.fr5_sorting --headless --static --count 2 --grasp-mode contact --pad-friction 0 --report .runtime/fr5/contact-zero.json
```

末条命令预期以非零状态码退出，并保存滑落报告。两组静态实验使用相同种子、布局和每指限力。默认接触参数为滑动摩擦系数 1.5、每指执行器限力 8 N。参数用于本地仿真。

| 场景 | 实测结果 |
|---|---|
| 默认动态，辅助夹持 | 2 个苹果、2 个橙子入箱，完成于 42.542 仿真秒 |
| 默认动态，接触夹持 | 2 个苹果、2 个橙子入箱，4 次运动中抓取均通过抬升验证，完成于 42.542 仿真秒 |
| 静态，接触夹持 | 1 个苹果、1 个橙子入箱，完成于 17.962 仿真秒 |
| 静态，零摩擦对照 | 双指接触后水果滑落，抬升验证失败，入箱数为 0 |

## 怎样确认水果靠摩擦抬起

1. 在 `fr5_scene.py` 查找夹指的碰撞、摩擦和力限制。接触模式的模型里没有水果焊接约束，报告的 `equality_constraints` 为 0。零摩擦时，夹指接触只产生法向力。 [MuJoCo 接触参数](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters)
2. 在 `fr5_contact.py` 查看如何用 `mj_contactForce` 读取同一水果与左右夹指的法向力。双侧各达到 0.05 N 才开始抬升。水果脱离传送带后作为自由刚体参加仿真。
3. 查看报告的 `normal_forces_at_capture_n`、`lift_verified` 和 `max_relative_slip_mm`。通过验证需要水果抬高超过 60 mm 且双指仍接触。持续失去双侧接触或偏离初始相对位置超过 35 mm 会结束实验并记录失败。
4. 比较两个静态报告。默认摩擦下水果可抬升并入箱。零摩擦下闭爪力仍存在，但不足以维持垂直方向的夹持。再试着调整 `--pad-friction` 或 `--jaw-force`，观察结果如何变化。

动态验收覆盖默认场景。夹指几何、刚性球形水果和摩擦系数是教学模型，实物材料、果形和夹爪参数需要另行测量。
