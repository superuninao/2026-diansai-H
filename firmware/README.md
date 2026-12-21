# 正式获奖双端固件（`firmware/`）

本目录包含 2026 电赛 H 题省一等奖实机运行的两端核心代码：

| 子目录 | 硬件平台 | 职责 | 入口说明 |
|---|---|---|---|
| [`mspm0_chassis/`](mspm0_chassis/) | TI MSPM0G3507（CCS Theia） | 灰度巡线、编码器里程、按键选题、OLED 显示、计时与任务 2~6 调度 | 见 [`mspm0_chassis/README.md`](mspm0_chassis/README.md) |
| [`k230_vision/`](k230_vision/) | 01Studio CanMV K230 | 钢球霍夫圆识别、$\alpha$-$\beta$ 观测、级联摆杆控制、Emm_V5 步进驱动 | 见 [`k230_vision/README.md`](k230_vision/README.md) |

- 双板通信严格遵循 [`docs/02_protocol_mspm0_k230.md`](../docs/02_protocol_mspm0_k230.md)（115200 8N1，固定 8 字节异或帧）。
- 联调与重装车步骤见 [`docs/03_k230_handoff_and_tuning.md`](../docs/03_k230_handoff_and_tuning.md)。
