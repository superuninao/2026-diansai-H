# 钢球视觉检测与桌面 CV 仿真资料（`simulation/`）

本目录沉淀了赛期前期的桌面 OpenCV 镜面钢球检测原型与三级闭环仿真设计文档：

- `steel_ball_detector.py` / `steel_ball_detector_v2.py`：镜面钢球检测器 V1（HSV 动态水管分割）与 V2（固定 ROI + 绿色/白色水管兼容 + 严格时序门限）。
- `detector_v1_vs_v2.jpg`：V1 与 V2 检测策略逐项对比表。
- `SIMULATION_README.md`：240 Hz 物理模型 + 30 Hz CV 闭环仿真的完整建模与整定报告（原仿真主驱动 `ball_pipe_simulation.py` 未归档于本目录，`test_ball_pipe_simulation.py` 保留作验证用例参考）。

![钢球检测器 V1 vs V2 对比](detector_v1_vs_v2.jpg)
