# MaixCAM2 升级与二次复刻版（`upgrade_maixcam2/`）

本目录提供 **MaixCAM2（AX630C / MaixPy v4）** 突破 K230 `~205 ms/帧` 延迟瓶颈的两套参考方案，均**零改动兼容 MSPM0 固定 8 字节协议与 Emm_V5 步进指令**。

## 方案选型与文件说明

| 文件 | 定位 | 核心路线与验证状态 |
|---|---|---|
| **`main_maixcam2_v2.py`（推荐）** | **v2 重构参考版**（100% 单文件零本地依赖） | 基于二次复刻实机 **第 3 题连续 3/3 PASS**（`3.35~3.91 s`、`0` 点动、零漂移，详见 [`docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`](../docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md)）整理：**30 FPS LAB `find_blobs` + 4 帧最小二乘测速 + `0.32 °/cm` 切槽 PPR 管浅 U 形弯管前馈 + `ACCEL=0, RPM=20` 软件斜率限幅**，含第 3 题四阶段状态机与第 4/5/6 题 4× 抗积分反伤 `HOLD` 控制器 |
| `step1_motor_bench_v2.py` | v2 第 1 步台架工具（单文件） | 验证 `UART2` 步进通信、`MOTOR_SIGN` 极性、`88.0 pulses/deg` 与 `ACCEL=0/RPM=20` 顺滑度 |
| `step2_vision_calib_v2.py` | v2 第 2 步视觉标定（单文件） | 30 FPS LAB `find_blobs` 10 Hz HUD 预览，实测 `EXPECTED_Y` 与 `-5 / 0 / +5 cm` 三点像素值 |
| `step3_host_uart_test_v2.py` | v2 第 3 步双机探针（单文件） | `UART4 (/dev/ttyS4)` ↔ MSPM0 8 字节异或帧双向测试与任务 6 握手模拟 |
| `sim_verify_v2.py` | v2 非线性物理仿真与单测 | 含粘滑静/滚摩擦、弯管 `0.32 °/cm`、30 FPS 量化、第 3 题 5 组压力工况 + 第 4/5/6 题 15 秒行车扰动 + LAB 视觉、step1~3 与协议测试 |
| `main_maixcam2.py` | v1 60 FPS OpenCV 移植版 | 由 K230 `26h.py` 直接移植的 60 Hz 零拷贝 `image2cv` + OpenCV 霍夫圆 + 时间常数 $\alpha$-$\beta$ 观测器版本 |
| `01_calibrate_maixcam2.py` | v1 交互式标定工具 | 配合 v1 `main_maixcam2.py` 使用的 OpenCV 霍夫圆标定工具 |
| `test_offline_logic.py` | v1 PC 离线单元测试 | 覆盖 8 字节协议、Emm_V5、60 Hz 观测器、任务 3/6 状态机与 OpenCV 检测 |

## v2 推荐上板调通顺序（均为 100% 单文件，MaixVision 直接打开即跑）
1. `step1_motor_bench_v2.py`（接 `UART2 B0/B1` 验证极性与顺滑度）
2. `step2_vision_calib_v2.py`（实测 `EXPECTED_Y` 与 `-5/0/+5 cm` 三点像素，填回 `main_maixcam2_v2.py`）
3. 屏幕关闭 **Settings → Communication Protocol → Disable** 后跑 `step3_host_uart_test_v2.py`（验通 `UART4 A21/A22` ↔ MSPM0）
4. 先把 `main_maixcam2_v2.py` 顶部设为 `ENABLE_HOST_UART = False`、`STANDALONE_MODE = "q3"` / `"hold_0"` / `"hold_any"` 台架手推验手感，再切回 `ENABLE_HOST_UART = True`、`STANDALONE_MODE = "none"` 整车联调（完整接线图见 [`docs/assets/wiring_pinout.svg`](../docs/assets/wiring_pinout.svg)）。

## ⚠️ 串口映射与系统设置（接线前必看）

1. **`main_maixcam2_v2.py`（推荐，与 [`docs/05_maixcam2_upgrade_guide.md`](../docs/05_maixcam2_upgrade_guide.md) 接线一致）**：
   - **Emm_V5 步进电机**：`UART2`（`B0` TX / `B1` RX → `/dev/ttyS2`，`115200 8N1`）
   - **MSPM0G3507 主控**：`UART4`（`A21` TX / `A22` RX → `/dev/ttyS4`，`115200 8N1`）
   - **⚠️ 联调 MSPM0 前必做**：MaixCAM2 出厂默认在 `/dev/ttyS4` 运行 `Maix Comm Protocol`，必须在屏幕进入 **Settings → Communication Protocol → Disable** 释放 `UART4`，否则会收发乱码或无响应！
2. **`main_maixcam2.py`（v1，第 207~211 行）**：
   - 默认 `UART4` 接电机、`UART2` 接 MSPM0；如沿用上述接线，对调 `MOTOR_UART_*` 与 `HOST_UART_*` 即可。

## 运行全部离线测试与物理仿真（无需硬件）
```bash
pip install numpy opencv-python-headless
python upgrade_maixcam2/test_offline_logic.py
python upgrade_maixcam2/sim_verify_v2.py
```
