# CanMV K230 视觉与摆杆控制端（`firmware/k230_vision/`）

## 文件说明
- **`26h.py`**（★ 唯一比赛正式主程序，`PROGRAM_ITERATION = 2`）：
  - 统一支持赛题 2~6，通过 `UART1 (IO3/IO4)` 驱动 Emm_V5 闭环步进电机（地址 `0x01`，6400 脉冲/圈），通过 `UART2 (IO11/IO12)` 对接 MSPM0G3507。
  - 任务 6 采样锁定优化为 **9 帧截尾均值（~1.9 s）**，运行中忽略重复 `START(6)`，收到 `STOP` 时自动平滑回中。
  - 全部行号与调参字段均与 [`docs/03_k230_handoff_and_tuning.md`](../../docs/03_k230_handoff_and_tuning.md) 精确对应。
- **`calibration/`**（分步标定与硬件排障工具，按顺序逐个运行）：
  1. `01_roi_preview.py` — 固定相机并核对 `BALL_ROI` / `EXPECTED_Y`
  2. `02_ball_visual_only.py` — 纯视觉钢球检测稳态验收
  3. `03_position_calibration.py` — `-5 / 0 / +5 cm` 三点像素标定
  4. `04_ball_state_estimator.py` — 位置与速度观测器实测
  5. `05_motor_calibration.py`、`05A` ~ `05C` — Emm_V5 / X42S 串口只读探针、反馈核验与微幅点动
  6. `06N_x42s_restore_neutral.py` — 手动回水平零位工具
  7. `07K_gpio6_button_test.py` — 外接按键独立测试
  8. `uart2_rx_test.py` — 与 MSPM0G3507 串口帧回环测试
