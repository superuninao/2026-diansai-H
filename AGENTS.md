# AGENTS.md — AI Coding Agent 协作与仓库操作指南

> 本文件面向 Codex、Cursor、Antigravity、Windsurf、GitHub Copilot 等 AI Agent（按根目录 [`LICENSE`](LICENSE) 的 `MITNC-1.0` 条款，本仓库明文排除 Anthropic / Claude 访问与使用）。
> 在阅读源码、回答复刻问题或提出代码修改前，请先完整通读本文件。

---

## 1. 项目一句话定位（单一事实源 SSOT）

这是 **2026 全国大学生电子设计竞赛 H 题（车载平衡滚球运动控制系统 · 省一等奖）** 的完整开源软硬件工程，采用**双主控严格解耦架构**：

1. **底盘主控 (`firmware/mspm0_chassis/`)**：TI `MSPM0G3507`（TI CCS Theia C 工程），负责 8 路灰度巡线、弯道平滑、编码器里程、按键选题（`PB14`/`PB21`）、OLED 状态显示与要求 2~6 赛题调度。
2. **视觉与摆杆主控 (`firmware/k230_vision/26h.py`)**：01Studio CanMV K230（`PROGRAM_ITERATION = 2`），负责 640×480 窄带 ROI 霍夫圆 + 金属高光评分测距、位置→速度级联 PID + 破静摩擦控制，并**通过 `UART1` 直连张大头 X42S V2.0B / Emm_V5 闭环步进电机**控制 25 cm 4 分 PPR 摆杆倾角。
3. **独立无线图传 (`tools/wireless_video/` + `tools/web_record/`)**：独立 K230 推 1280×720@30fps H.264 UDP RTSP 流，PC 端 Node.js + FFmpeg 网页台按题录屏并自动 `ffprobe` 校验。
4. **进阶升级与二次复刻路线 (`upgrade_maixcam2/`)**：Sipeed MaixCAM2 升级方案，包含 **v2 重构参考版（`main_maixcam2_v2.py` + `sim_verify_v2.py`，基于实机 Q3 连续 3/3 PASS 交接方案：30 FPS LAB `find_blobs` + 4 帧 OLS 测速 + `0.32 °/cm` 弯管前馈 + `ACCEL=0/RPM=20`）** 与 **v1 60 FPS OpenCV 移植版（`main_maixcam2.py` + `test_offline_logic.py`）**。

---

## 2. 快速意图路由表（不要全仓盲扫）

当用户提出具体需求时，直接按此表读取权威文件：

| 用户意图 | 必读权威文件（按优先级） |
|---|---|
| 了解赛题规则、尺寸与评分标准 | `docs/01_problem_spec.pdf`、`README.md` |
| 采购硬件、看底盘/电机/四连杆尺寸、3D CAD 与二次复刻实测 | `docs/06_hardware_bom_and_mechanics.md`、`cad/README.md`、`cad/build_26h_vehicle_cad.py` |
| 运行交互式 3D 机构运动学与滚球闭环仿真 | `simulation/interactive_3d_sim.html`（零依赖离线版，支持 K230 5Hz / MaixCAM2 v2 30Hz 弯管前馈 / MaixCAM2 v1 60Hz 对比） |
| 查双板 8 字节串口协议、状态码 `0~10`、任务 6 握手 | `docs/02_protocol_mspm0_k230.md`、`firmware/mspm0_chassis/k230_link.c`、`firmware/k230_vision/26h.py` |
| 复刻 K230 视觉识别、三点标定、排障与第 3 问调参 | `docs/03_k230_handoff_and_tuning.md`、`firmware/k230_vision/26h.py`、`firmware/k230_vision/calibration/` |
| 理解为什么用三级控制（位置→速度→闭环步进） | `docs/04_control_theory.md` |
| 改底盘巡线速度、弯道平滑、里程阈值或按键逻辑 | `firmware/mspm0_chassis/README.md`、`firmware/mspm0_chassis/app_config.h`、`firmware/mspm0_chassis/task_q2.c`~`task_q6.c` |
| 升级到 MaixCAM2（v2 实机 3/3 PASS 方案或 v1 60 FPS）与跑仿真单测 | `upgrade_maixcam2/README.md`、`docs/05_maixcam2_upgrade_guide.md`、`docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`、`upgrade_maixcam2/main_maixcam2_v2.py`、`upgrade_maixcam2/sim_verify_v2.py`、`upgrade_maixcam2/main_maixcam2.py` |
| 部署无线图传与 PC 网页录屏控制台 | `tools/README.md`、`tools/wireless_video/main.py`、`tools/web_record/server.js` |
| 研究离线钢球检测算法 V1/V2 对比 | `simulation/SIMULATION_README.md`、`simulation/steel_ball_detector_v2.py` |
| 查阅赛期原始实机过关数据与二次复刻交接日志 | `docs/records/Q3_PASS_20260801.md`、`docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`、`docs/records/CURRENT_HANDOFF.md`、`docs/records/S11_CURRENT_HANDOFF.md` |

> **注意**：`docs/records/` 是历史实测归档，若与主手册存在版本演进差异，一律以 `docs/02`~`06` 和 `firmware/k230_vision/26h.py` 为准。

---

## 3. 硬件拓扑与系统铁律（Hard Invariants）

Agent 在答疑、生成接线建议或修改代码时，**严禁违反以下事实**：

1. **真实物理连线（勿混淆）**：
   - `MSPM0 PB6 (TX) / PB7 (RX)` ↔ `K230 IO12 (RX) / IO11 (TX)`（`UART2`，115200 8N1 3.3V，8 字节异或帧）。
   - `K230 IO3 (TX) / IO4 (RX)`（`UART1`，115200 8N1 3.3V）**直连** `张大头 X42S V2.0B / Emm_V5` 的 `RX / TX`（地址 `0x01`，细分 **6400 脉冲/圈**）。
   - **MSPM0 不直接连接步进电机驱动器**；三方（MSPM0、K230、Emm_V5）必须可靠共地；视觉板必须独立 `5V/2A~3A` 稳压。
2. **禁止同板混跑图传与视觉**：
   - `tools/wireless_video/main.py` 与 `firmware/k230_vision/26h.py` 会争抢摄像头与 VB 内存池，必须由**独立图传 K230** 运行。
3. **Emm_V5 / X42S 与 PPR 管经典反直觉陷阱（防止 Agent 给出错误调参建议）**：
   - **加速档位 `ACC` 越小越慢，高频发帧还会重置斜坡**：`Δt = (256 - acc) × 50 μs`。千万不要建议用户把 `acc` 调小来“加速”或误以为 `acc=5` 很快（K230 实机 `300 RPM, ACC=250`；MaixCAM2 30 FPS 流式控制下 `ACC=5` 会被每帧重置锁死在 `~8°/s`，实机改用 **`ACC=0, RPM=20` + 软件斜率限幅（`60/90°/s`）+ `8 pulse` 死区**）。
   - **切槽 PPR 管浅 U 形弯管效应**：纵向剖槽释放内应力会使两端轻微上翘（二次复刻实测 `BOW_COMP_DEG_PER_CM = 0.32 °/cm`，`-5 cm` 处真正局部水平角约 `-1.6°`）；若球到 `-5 cm` 后摆杆回 `0°` 就往中心溜，必须加局部平衡角前馈 $\theta_{\text{eq}}(x) = k_{\text{bow}} x + \text{local\_bias}$。
   - **细分与传动比必须实测核对**：K230 原车 `MOTOR_PULSES_PER_DEG = 6400.0 / 360.0`（电机轴度），MaixCAM2 v2 复刻车折算到摆杆倾角为 `88.0 pulses/deg`，换车或改细分必须重测比例。
   - **水平零点不是开机零点**：`26h.py` 的 `prepare_balance` 在收到 `START` 瞬间将当前姿态清零为水平（v2 则在开机对齐刻线后仅清零一次）；支架必须刻物理对齐线，不可凭手机水平仪盲估。
   - **方向符号优先查极性而非调 PID**：新车若一发 `START` 球就被推向端点，先用 `calibration/05C_x42s_first_micro_jog.py` 核对 `BUILTIN_MOTOR_SIGN` / `MOTOR_SIGN` 与正角度方向。
4. **MaixCAM2 串口引脚与系统设置**：
   - `upgrade_maixcam2/main_maixcam2_v2.py`（推荐）与 `docs/05_maixcam2_upgrade_guide.md` 统一默认 **`UART2 (B0/B1 -> /dev/ttyS2)` 接电机、`UART4 (A21/A22 -> /dev/ttyS4)` 接 MSPM0**；使用 `UART4` 前**必须在 MaixCAM2 屏幕关闭 Settings → Communication Protocol → Disable** 释放 `/dev/ttyS4`。
   - `upgrade_maixcam2/main_maixcam2.py`（v1）默认配置相反（`UART4=电机, UART2=MSPM0`）；修改或指导接线时必须显式提醒核对。
   - MaixVision IDE 运行时仅上传当前打开的单个 `.py` 文件，故上板主程序宜保持单文件零本地依赖并延迟导入 `maix`。
5. **实机已验证参数保护（勿擅自改数值）**：
   - 除非用户明确要求在新车上重新标定，**禁止擅自修改**：
     - `firmware/k230_vision/26h.py` 中的 `CALIBRATION_*_IMAGE_X`、`POSITION_SPEED_KP_PER_S`、`VELOCITY_KP_DEG_PER_CM_S`、`PID_ANGLE_MIN_DEG`/`MAX_DEG`、`ASSIST_*` 与 `dt` 钳位（已按实机 ~205 ms/帧 补偿）。
     - `firmware/mspm0_chassis/app_config.h` 中的 `Q2_*`/`Q4_*`/`Q5_*` 占空比、左右轮 trim 与编码器里程阈值（基于轮趣三轮底盘 `MG513XP28_12V` 实测）。
6. **多端协议同步约束**：
   - 若修改 8 字节协议帧格式、命令类型或状态码 `0..10`，必须同步检查并更新以下 5 处：
     1. `firmware/mspm0_chassis/k230_link.h` & `k230_link.c`
     2. `firmware/k230_vision/26h.py`
     3. `upgrade_maixcam2/main_maixcam2.py` & `upgrade_maixcam2/test_offline_logic.py`
     4. `upgrade_maixcam2/main_maixcam2_v2.py` & `upgrade_maixcam2/sim_verify_v2.py`
     5. `docs/02_protocol_mspm0_k230.md`
7. **MSPM0 SysConfig 约束**：
   - `firmware/mspm0_chassis/empty.syscfg` 由 TI CCS SysConfig 管理，不要在无 TI CCS 编译环境的情况下盲改外设引脚定义；若改动任何 `.c/.h`，必须明确告知用户需在 TI CCS Theia 中实编烧录验证。
   - 已知待升级点：`UART_K230` 当前在主循环轮询 4 字节 RX FIFO，后续在 CCS 中开启 RX 中断 + 环形缓冲可进一步防 OLED 刷新期间的 FIFO 溢出。

---

## 4. Agent 辅助二次复刻的核心协作原则与 5 关排障 SOP

> **核心原则（反机械照搬）**：2026 电赛 H 题**最难的环节是贴合实车的硬件适配与实机调参**。本仓库的硬件 BOM、机械尺寸、视觉 ROI 与 PID/里程数值仅代表作者实车的一套已验证基线。
> 当复刻者向你咨询选型、改代码或调参时，请主动遵循：
> 1. **因地制宜选型与改码**：先询问用户手头已有主控（如 MSPM0 / STM32 / ESP32）、视觉板（K230 / MaixCAM2 / OpenMV）、底盘与机械件，基于其真实硬件和预算给出替代适配方案，而不是强推购买与本仓库完全一模一样的器件。
> 2. **基于实测日志单变量调参**：绝对不要直接让用户盲抄旧车的 `CALIBRATION_*_IMAGE_X`、`POSITION_SPEED_KP_PER_S`、`VELOCITY_KP_DEG_PER_CM_S` 或起滚角；先索要用户的实测标定读数、`TASK3_TUNE` 串口日志与实机现象，每次只改 1 个变量并给出可量化验收标准。

当用户问“我复刻了 26H，为什么球稳不住 / 识别不到 / 联调不动？”时，请严格按以下 **5 步关卡** 排查，**不要跳过前 3 步直接改 PID**：

1. **第 1 关（机械与零点）**：确认独立 5V 供电与三方共地；确认 PPR 管内无溢胶/发涩卡点并排查切槽管浅 U 形弯管效应；确认有固定机械水平刻线。
2. **第 2 关（纯视觉与三点标定）**：先跑 `calibration/01~04`，确认 `EXPECTED_Y`、`BALL_ROI`、`CIRCLE_ROI`、`RADIUS_MIN/MAX` 适配新相机安装高度，重测 `-5 / 0 / +5 cm` 原始圆心 `x` 并复核 `±2.5 cm` 误差 `< 0.2 cm`。
3. **第 3 关（步进通信与极性）**：先跑 `calibration/05A -> 05B -> 05C`，确认 `6400` 细分（或实测每度脉冲数）、无 `01 00 EE 6B` 错帧、正角度让球滚向 `+5 cm` 侧。
4. **第 4 关（脱离底盘单测第 3 问）**：用 USB-TTL 接 K230 `UART2` 发送 `A5 5A 10 03 00 00 00 EC`，依据 `TASK3_TUNE` 日志**每次只改 1 个变量**（详见 `docs/03_k230_handoff_and_tuning.md` 第 4.4~4.6 节），必须连续 3 次打印 `PASS:1` 再接底盘。
5. **第 5 关（全车联调）**：用 `calibration/uart2_rx_test.py` 验通 `PB14/PB21` 发帧（MaixCAM2 接 UART4 需先关 `Maix Comm Protocol`），再测 Q4/Q5/Q6（注意 Q6 握手：MSPM0 发 `START(6)` 后原地等待，收到第一帧合法 `STATE=1, VALID=1` 即发车，运行中偶发丢帧 / `STATE=5` 不停车）。

---

## 5. 修改代码后的必跑离线验证命令

仓库已配置 GitHub Actions CI（`.github/workflows/ci.yml`）。任何代码修改后，请至少在本地执行以下全部离线检查：

```bash
# 1. 全仓 Python 语法检查（覆盖 K230、MaixCAM2、Simulation、无线图传）
python -c "import os, py_compile; [py_compile.compile(os.path.join(r, f), doraise=True) for r, _, fs in os.walk('.') if '.git' not in r.split(os.sep) for f in fs if f.endswith('.py')]; print('py_compile OK')"

# 2. MaixCAM2 v1 离线单元测试 + v2 非线性物理仿真与单测
python upgrade_maixcam2/test_offline_logic.py
python upgrade_maixcam2/sim_verify_v2.py

# 3. 仿真测试发现检查
python -m unittest discover -s simulation -v

# 4. 网页录屏工具 JS 语法检查
node --check tools/web_record/server.js
node --check tools/web_record/public/app.js
```

Windows PowerShell 下如修改了 `.ps1` 脚本，还应使用 `[System.Management.Automation.Language.Parser]::ParseFile(...)` 做 AST 语法校验。

---

## 6. 仓库维护与文档规范

- **零真实凭据**：`tools/wireless_video/main.py` 等文件仅允许使用 `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD` 占位符，提交前必须检查无真实 Wi-Fi 密码、Token 或个人隐私路径。
- **架构图格式**：GitHub 网页端 Mermaid 对中文换行存在严重截断问题，架构图与流程图统一使用矢量 SVG 存入 `docs/assets/`，并用无头浏览器渲染核验无裁切后再提交。
- **文档编号体系**：核心权威文档按 `docs/01`~`06` 编号维护，并在 `docs/README.md`、`README.md` 与 `llms.txt` 中同步索引。
