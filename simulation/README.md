# 3D 交互式运动学/PID 仿真与钢球视觉检测资料（`simulation/`）

本目录包含 **零依赖离线 3D 交互仿真台** 与赛期桌面 OpenCV 镜面钢球检测原型：

- **[`interactive_3d_sim.html`](interactive_3d_sim.html)**（推荐用 Edge / Chrome 打开）：白蓝工程配色的零外部依赖 3D 数字孪生仿真台，基于官方赛道（`AB=CD=1.5m`, `BC/DA R=0.5m` 半圆）与精确单层实车四连杆（`H=31 / L1=35.0 / L2=55.5 / L_beam=250 mm`，`7.14:1` 机械减速）构建，支持：
  - 鼠标拖拽旋转/缩放整车 3D 机构、一键切「跟随等轴测 / 全赛道俯视 / 侧视四连杆 / 俯视视觉 / 正视」及开关全部硬件标注；
  - 完整覆盖 **要求 1（无线图传）~ 要求 6（任意点锁点整圈）**（含小车沿官方赛道直走 A→B 与整圈 A→B→C→D→A 巡线）及手动四连杆行程探针；
  - 双 01科技 K230 顶部 3D LCD 与右上角双屏实时联动（K230 #1 视觉霍夫圆闭环 + K230 #2 独立 720p RTSP 图传录屏）；
  - 一键对比 **CanMV K230（~5 FPS / 205 ms 延迟）** 与 **MaixCAM2（60 FPS / 16.7 ms）** 闭环响应，配 4 通道实时示波器。
- `steel_ball_detector.py` / `steel_ball_detector_v2.py`：镜面钢球检测器 V1（HSV 动态水管分割）与 V2（固定 ROI + 绿色/白色水管兼容 + 严格时序门限）。
- `detector_v1_vs_v2.jpg`：V1 与 V2 检测策略逐项对比表。
- `SIMULATION_README.md`：240 Hz 物理模型 + 30 Hz CV 闭环仿真的完整建模与整定报告（原仿真主驱动 `ball_pipe_simulation.py` 未归档于本目录，`test_ball_pipe_simulation.py` 保留作验证用例参考）。

![2026 电赛 H 题交互式 3D 机构与滚球闭环仿真台](../docs/assets/sim_3d_preview.png)

![钢球检测器 V1 vs V2 对比](detector_v1_vs_v2.jpg)
