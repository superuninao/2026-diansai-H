# MaixCAM2 60 FPS 升级移植版（`upgrade_maixcam2/`）

本目录用于突破 K230 霍夫圆主循环约 `200~210 ms/帧 (~4.8 Hz)` 的延迟瓶颈，在**零改动 MSPM0 协议与 Emm_V5 指令**的前提下，将视觉闭环升级至 `50~60 Hz`。

## 文件说明
- `main_maixcam2.py`：MaixCAM2（MaixPy v4 + 零拷贝 `image2cv` OpenCV）赛题 2~6 完整移植主程序。
- `01_calibrate_maixcam2.py`：换用 MaixCAM2 镜头后用于重测 ROI、球半径与三点标定的工具。
- `test_offline_logic.py`：PC 端离线单元测试，覆盖 8 字节协议编解码、Emm_V5 帧校验、60 Hz $\alpha$-$\beta$ 观测器、任务 3/6 状态机与 OpenCV 钢球检测。

## ⚠️ 串口映射核对（接线前必看）
- `main_maixcam2.py`（第 207~211 行）默认配置为：
  - **电机驱动**：`UART4`（`A21` TX / `A22` RX → `/dev/ttyS4`）
  - **MSPM0 主控**：`UART2`（`B0` TX / `B1` RX → `/dev/ttyS2`）
- 若你采用 [`docs/05_maixcam2_upgrade_guide.md`](../docs/05_maixcam2_upgrade_guide.md) 中的“不拆线快切”接线（`UART2` 接电机、`UART4` 接 MSPM0），直接对调 `main_maixcam2.py:207-211` 的 `MOTOR_UART_*` 与 `HOST_UART_*` 即可。

## 运行离线单元测试
```bash
pip install numpy opencv-python-headless
python upgrade_maixcam2/test_offline_logic.py
```
