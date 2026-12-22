# 2026电赛H题 / 26年电赛H题（TI杯 26H）：车载平衡滚球运动控制系统开源工程

[![CI](https://github.com/superuninao/2026-diansai-H/actions/workflows/ci.yml/badge.svg)](https://github.com/superuninao/2026-diansai-H/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/superuninao/2026-diansai-H?color=168a49)](https://github.com/superuninao/2026-diansai-H/releases/latest)
[![Live 3D Sim](https://img.shields.io/badge/3D%20%E4%BA%A4%E4%BA%92%E4%BB%BF%E7%9C%9F-%E5%9C%A8%E7%BA%BF%E4%BD%93%E9%AA%8C-1b4fd8.svg)](https://superuninao.github.io/2026-diansai-H/)
[![License: MITNC-1.0](https://img.shields.io/badge/License-MIT%20%2B%20NO%20CLAUDE%20(MITNC--1.0)-blue.svg)](LICENSE)
[![Award](https://img.shields.io/badge/2026%20NUEDC%20Problem%20H-%E7%9C%81%E4%B8%80%E7%AD%89%E5%A5%96-brightgreen.svg)](docs/01_problem_spec.pdf)
[![AI Agent Ready](https://img.shields.io/badge/AI%20Agent-AGENTS.md%20%7C%20llms.txt-purple.svg)](AGENTS.md)

> **2026 全国大学生电子设计竞赛（TI杯）H 题 · 26年H题 / 26电赛H · NUEDC 2026 Problem H (Vehicle-Mounted Balancing Rolling-Ball Motion Control System)**  
> **完整开源双端软硬件工程（省一等奖）**：`TI MSPM0G3507`（轮趣三轮循迹底盘）+ `01Studio CanMV K230` 省一实机视觉/摆杆闭环 + `Sipeed MaixCAM2 v2`（实机第 3 题连续 3/3 PASS）升级方案 + `张大头 X42S V2.0B / Emm_V5` 闭环步进控制 + 1:1 STEP 3D CAD + 无线图传网页录屏控制台 + 防翻车复刻手册。
>
> **🤖 使用 AI Agent（Codex / Cursor / Antigravity 等）阅读或二次开发本仓库？** 请直接让 Agent 先读 [`AGENTS.md`](AGENTS.md)（完整操作约束、硬件铁律与排障 SOP）或 [`llms.txt`](llms.txt)（仓库索引）。

---

## 1. 项目简介与架构设计

2026电赛H题（26年全国大学生电子设计竞赛 TI 杯 H 题）要求在 `35 cm × 25 cm` 循迹小车上搭载一套 `25 cm` 长的 4 分 PPR 凹槽摆杆与 `1 cm` 钢球控制装置，实现**要求 1（车载无线图传录像）**、**要求 2（跑圈停 A）**、**要求 3（静止 `O → +5 cm → -5 cm` ≤5 s，误差 ≤1 cm）** 及 **要求 4/5/6（带车巡线稳中与任意点保持）**。

本系统采用严格解耦的双主控架构——**底盘巡线/里程/计时在 MSPM0，视觉测距与级联摆杆闭环在视觉板，无线图传独立运行不进入控制回路**：

![2026 电赛 H 题双主控解耦硬件架构与数据流](docs/assets/system_architecture.svg)

### 为什么需要「位置外环 → 速度内环 → 闭环步进」三级控制？
电机直接改变的是管道倾角 $\theta$，重力沿管分量再产生钢球加速度，因此从电机转角到钢球位置包含多级积分。单级位置 PID 极易饱和飞球或持续振荡。本工程采用：
1. **视觉测距与观测**：窄带 ROI 霍夫圆 + 金属高光外观评分（抑管壁误检）+ $\alpha$-$\beta$ 状态观测器；PID 用原始圆心提响应，完成判定用双 $\alpha$ 滤波圆心抗抖动。
2. **级联速度阻尼 + 静摩擦破局**：位置外环输出目标球速 $v_{\text{ref}}$，速度内环叠加加速度阻尼、滚动摩擦前馈与保持偏置积分；配套去程禁刹车与 `assist` 破静摩擦机制。
3. **闭环步进位置内环**：`Emm_V5 / X42S` 跟踪相对目标角并强制软件行程限幅与丢球回平保护。

---

## 2. 仓库目录结构（单一事实源 SSOT）

> 仓库严格区分 **正式获奖固件**、**MaixCAM2 v2/v1 升级路线**、**配套工具** 与 **按序编排的唯一权威文档**，杜绝多版本脚本和冲突文档干扰。

```text
2026-diansai-H/
├── README.md                          # 本总览与《二次复刻第一轮验收清单》
├── AGENTS.md                          # ★ AI Coding Agent 专属仓库操作指南与排障 SOP
├── llms.txt                           # 标准 LLM 仓库索引文件
├── LICENSE                            # MIT + NO CLAUDE 协议（MITNC-1.0）
├── CONTRIBUTING.md                    # 复刻排障提问模板、实机参数保护与 PR 规范
├── .github/workflows/ci.yml           # 自动化离线验收 CI（语法检查 + 协议/视觉单测）
├── cad/                               # 【1:1 参数化 3D 整车 CAD 装配（OpenCASCADE 0 干涉）】
│   ├── 26h_vehicle_assembly.step      #   多色 ISO-10303 STEP 装配体（63 个命名实体，320×240×284.5 mm）
│   ├── build_26h_vehicle_cad.py       #   Build123d 唯一参数化建模源码（含四连杆闭合断言）
│   └── 26h_vehicle_assembly_views.png #   四视图工程预览
├── firmware/                          # 【正式获奖双端固件 · 唯一生产主线】
│   ├── README.md                      #   双端固件架构与联调入口
│   ├── mspm0_chassis/                 #   TI MSPM0G3507 底盘工程（CCS Theia，覆盖要求 2~6）
│   └── k230_vision/                   #   CanMV K230 视觉与摆杆控制
│       ├── 26h.py                     #     ★ 省一最终正式主程序（PROGRAM_ITERATION = 2）
│       └── calibration/               #     01~07K 分步视觉标定、X42S 探针与串口测试
├── upgrade_maixcam2/                  # 【MaixCAM2 升级与二次复刻 v2（已实机 Q3 3/3 PASS）】
│   ├── main_maixcam2_v2.py            #   ★ v2 单文件参考版（LAB find_blobs + 4帧OLS + 0.32°/cm弯管前馈 + ACCEL=0/RPM=20）
│   ├── step1_motor_bench_v2.py        #   v2 第 1 步台架：验证电机极性、每度脉冲与 ACCEL=0/RPM=20 顺滑度（单文件）
│   ├── step2_vision_calib_v2.py       #   v2 第 2 步标定：30 FPS LAB 识别预览、EXPECTED_Y 与三点标定（单文件）
│   ├── step3_host_uart_test_v2.py     #   v2 第 3 步联调：UART4 ↔ MSPM0 8 字节协议双向通信探针（单文件）
│   ├── sim_verify_v2.py               #   v2 非线性物理仿真与单测（粘滑摩擦/弯管/Q3 5工况/Q4~Q6 15s行车扰动）
│   ├── main_maixcam2.py               #   v1 60 FPS OpenCV 霍夫圆直接移植版
│   ├── 01_calibrate_maixcam2.py       #   v1 交互标定工具
│   └── test_offline_logic.py          #   v1 PC 离线逻辑单测（协议 + 观测器 + 状态机 + OpenCV）
├── tools/                             # 【要求 1：无线图传与场外录屏】
│   ├── wireless_video/                #   K230 1280×720 H.264 RTSP 发送端 + PowerShell 录制
│   └── web_record/                    #   Node.js + FFmpeg 浏览器按题录制与自动校验台
├── simulation/                        # 【3D 交互式运动学/PID 仿真台 + 钢球视觉检测 V1/V2】
│   ├── interactive_3d_sim.html        #   ★ 零外部依赖浏览器 3D 机构联动 & 26h.py / Maix v2 闭环仿真台
│   └── steel_ball_detector_v2.py      #   桌面 OpenCV 钢球检测器 V1/V2 与对比测试
└── docs/                              # 【01~06 顺序编排的唯一权威文档】
    ├── 01_problem_spec.pdf            #   2026 电赛 H 题官方原版赛题（4 页含矢量图）
    ├── 02_protocol_mspm0_k230.md      #   MSPM0 ↔ K230 固定 8 字节异或串口协议规范
    ├── 03_k230_handoff_and_tuning.md  #   ★ K230 识别 / 接线 / 第三问调参完整交接手册（匹配 26h.py 行号）
    ├── 04_control_theory.md           #   钢球视觉检测与三级闭环控制理论说明
    ├── 05_maixcam2_upgrade_guide.md   #   MaixCAM2 升级与防翻车复刻完整手册（含 v2 实机 3/3 PASS 发现）
    ├── 06_hardware_bom_and_mechanics.md # ★ 硬件 BOM 清单、四连杆机械尺寸与 MaixCAM2 v2 二次复刻实测对比
    └── records/                       #   实机实验档案（K230 Q3 过关日志、MaixCAM2 v2 3/3 PASS 交接、S11 等）
```

---

## 3. 核心实测结果与模块状态

| 赛题要求 / 模块 | 实测表现与当前状态 | 对应入口 / 实证 |
|---|---|---|
| **要求 1（图传与回放）** | 独立 K230 发 1280×720@30fps H.264 UDP RTSP 流，PC 端网页台按题录 `.mkv` 并自动 `ffprobe` 校验 | [`tools/README.md`](tools/README.md) |
| **要求 2（跑圈停 A）** | MSPM0 灰度巡线 + 弯道平滑 + 编码器里程减速，按键选 `Q:1` 实机跑通 | [`firmware/mspm0_chassis/README.md`](firmware/mspm0_chassis/README.md) |
| **要求 3（静止 `O→+5→-5 cm`）** | K230 + X42S 实机通过：总耗时 **4.674 s**（≤5 s），`+5 cm` 误差 **0.90 cm**，`-5 cm` 终位误差 **0.27 cm**（≤1 cm），`PASS:1` | [`docs/records/Q3_PASS_20260801.md`](docs/records/Q3_PASS_20260801.md) |
| **要求 4 / 5 / 6（全车联调）** | MSPM0 `task_q4~q6` 与 K230 `26h.py`（`ITER=2`，任务 6 锁点优化为 9 帧 `~1.9 s`、结束平滑回中）实机打通，获 **省一等奖** | [`firmware/k230_vision/26h.py`](firmware/k230_vision/26h.py) |
| **MaixCAM2 二次复刻 v2** | 实机 **第 3 题连续 3/3 PASS**（耗时 **`3.35~3.91 s`**、`0` 点动、零漂移；30 FPS LAB + 4 帧 OLS + `0.32 °/cm` 弯管前馈 + `ACCEL=0/RPM=20`）；v1/v2 均通过 PC 离线单测与非线性物理仿真 | [`upgrade_maixcam2/README.md`](upgrade_maixcam2/README.md) · [`MAIXCAM2_V2_Q3_PASS_HANDOFF.md`](docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md) |
| **3D 参数化 CAD 与闭环仿真** | 提供 1:1 整车 `.STEP` 装配（63 实体、OpenCASCADE 0 干涉）与零依赖浏览器 3D 四连杆 + `26h.py` / `Maix v2` 闭环仿真台 | [`cad/README.md`](cad/README.md) · [`simulation/interactive_3d_sim.html`](simulation/interactive_3d_sim.html) |

### 整车 3D 数字孪生仿真与四连杆闭环预览
> **在线直接体验**：👉 **[https://superuninao.github.io/2026-diansai-H/](https://superuninao.github.io/2026-diansai-H/)**（无需下载，电脑浏览器打开即可 3D 拖拽观察 **要求 1~6 全场景**、**精确四连杆联动** 与 **K230 5Hz / Maix v2 30Hz 弯管前馈 / Maix v1 60Hz 对比**）；离线版见 [`simulation/interactive_3d_sim.html`](simulation/interactive_3d_sim.html)，1:1 工程 `.STEP` 装配见 [`cad/26h_vehicle_assembly.step`](cad/26h_vehicle_assembly.step)。

![2026 电赛 H 题交互式 3D 机构运动学与滚球闭环控制仿真台](docs/assets/sim_3d_preview.png)

---

## 4. 硬件接线与 8 字节串口协议速查

### 4.1 正式获奖版接线（MSPM0G3507 + CanMV K230 + Emm_V5）与 MaixCAM2 v2 对照
> **供电铁律**：视觉板与电机严禁共用脆弱稳压支路（视觉板需独立 5V/2A~3A 稳压）；**MSPM0、K230、Emm_V5 三方必须可靠共地**；两路 UART 禁止并线。

![2026 电赛 H 题硬件引脚级直连接线与供电共地图](docs/assets/wiring_pinout.svg)

| 通信链路 | 端 A 引脚 | 端 B 引脚 | 串口/电平参数 | 说明 |
|---|---|---|---|---|
| **MSPM0 ↔ K230（双板协议）** | MSPM0 `PB6` (TX) / `PB7` (RX) | K230 `IO12` (RX) / `IO11` (TX) · `UART2` | 115200, 8N1, 3.3V | TX/RX 交叉直连，传输 8 字节异或帧 |
| **K230 ↔ Emm_V5（视觉直连步进）** | K230 `IO3` (TX) / `IO4` (RX) · `UART1` | Emm_V5 `RX` / `TX` | 115200, 8N1, 3.3V | **K230 UART1 直连步进驱动**（MSPM0 不连电机），地址 `0x01`，细分 **6400 脉冲/圈** |
| **按键 / 急停（MSPM0 端）** | MSPM0 `PB14`（选题）/ `PB21`（启停） | `GND` | 低电平有效 | 停止态短按 `PB14` 选题，长按 `PB21` 启动 / 运行中急停 |

> 若升级至 MaixCAM2，推荐直接使用 `main_maixcam2_v2.py`（默认 `UART2 B0/B1` 接电机、`UART4 A21/A22` 接 MSPM0，并务必在屏幕关闭 **Settings → Communication Protocol → Disable** 释放 `UART4`）；详见 [`upgrade_maixcam2/README.md`](upgrade_maixcam2/README.md)。

### 4.2 MSPM0 ↔ K230 固定 8 字节协议 & USB-TTL 手动调试帧
帧格式：`[0xA5] [0x5A] [TYPE] [D0] [D1] [D2] [D3] [XOR]`（`XOR` = 前 7 字节逐字节异或）。**没有 MSPM0 也能直接用 USB-TTL 接 K230 `UART2` 调通所有任务**：

| 指令 | 十六进制完整帧 | 行为说明 |
|---|---|---|
| 启动任务 2（纯底盘跑圈） | `A5 5A 10 02 00 00 00 ED` | 视觉端进入 `CAR_ONLY` 状态 |
| **启动任务 3（静止 `O→+5→-5`）** | **`A5 5A 10 03 00 00 00 EC`** | 限时 5 s，串口每 200 ms 打 `TASK3_TUNE` |
| 启动任务 4（A→B 稳中） | `A5 5A 10 04 00 00 00 EB` | 限时 8 s，全程保持 `0 cm` |
| 启动任务 5（整圈稳中） | `A5 5A 10 05 00 00 00 EA` | 限时 30 s，全程保持 `0 cm` |
| 启动任务 6（任意点整圈） | `A5 5A 10 06 00 00 00 E9` | K230 先采 **9 帧**锁点（`state=9`），切 `state=1, valid=1` 后 MSPM0 发车 |
| 停止 / 结束任务 | `A5 5A 11 00 00 00 00 EE` | 任务 6 平滑回中，其余任务急停释放 |

详细状态码、回包格式与时序见 [`docs/02_protocol_mspm0_k230.md`](docs/02_protocol_mspm0_k230.md)。

---

## 5. 二次复刻指南：为什么不要照搬，而要结合实际与 Agent 协作调参

> **致所有复刻者**：本仓库的硬件清单、机械尺寸与控制代码，都是我们在**特定底盘、特定 PPR 管摩擦力与特定相机机位**下跑出来的实机基线，**不是唯一答案，也绝不能盲目原封不动照抄**。
>
> - **硬件与代码都要随实际场景变**：你手头可能是 STM32 而不是 MSPM0，可能是别的 3D 打印支架、不同长度的曲柄连杆，或者不同的摄像头高度——只要守住「底盘与视觉解耦、8 字节串口协议、先几何后控制」这三条骨架，所有外设引脚、机械参数与视觉 ROI 都应该按你的实车重写。
> - **这道题最难的不是写代码，而是实机调参**：哪怕硬件完全一模一样，每根 PPR 管的表面涩度、法兰背隙、相机畸变和灯光反光都不相同。**把实测日志（如 `TASK3_TUNE`）和机械实拍直接丢给 AI Agent，结合 [`AGENTS.md`](AGENTS.md) 一起做选型评估、代码适配和单变量 PID 调参**，远比自己闷头硬改老车参数高效得多。

### 第一轮复刻验收清单（浓缩自赛期与二次复刻实机血泪坑）

> **三条铁律**：① **先识别，后控制**；② **先几何（对错题），后 PID（好坏题）**；③ **重装车绝不照抄老车标定值、方向符号与起滚角，每次迭代只改 1 个变量**。完整排障速查表见 [`docs/03_k230_handoff_and_tuning.md`](docs/03_k230_handoff_and_tuning.md) 与 [`docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`](docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md)。

### 第 1 关：机械、供电与零点基准
- [ ] **独立稳压 + 三方共地**：确认电机起步压降不会导致视觉板重启。
- [ ] **检查 PPR 管内壁发涩点与浅 U 形弯管效应**：手推钢球逐厘米滚过清除溢胶/毛刺；空载水平静置若两端球自动向 `0 cm` 滑回，说明剖槽管释放内应力呈浅 U 形锅底（二次复刻实测 `~0.32 °/cm`，即 `-5 cm` 处局部水平角约 `-1.6°`），必须在控制层加局部平衡角前馈 $\theta_{\text{eq}}(x) = k_{\text{bow}} x + \text{local\_bias}$；调试期两端装软挡块防滚飞，赛前按规拆除。
- [ ] **建立固定水平刻线**：`26h.py` 的 `prepare_balance` 会把**发 START 瞬间的摆杆姿态清零当水平**；不要靠手机水平仪盲猜（静摩擦 `2~2.5°` 会让零点漂移 `±1.5°`），务必在支架刻固定对齐线。

### 第 2 关：视觉稳态与三点标定（[`calibration/01~04`](firmware/k230_vision/calibration/)）
- [ ] **固定相机后再定几何参数**：按新画面实测修正 `EXPECTED_Y`、`BALL_ROI`、`CIRCLE_ROI`、`RADIUS_MIN/MAX`，保证 IDE 帧缓冲里黄圈全程稳套钢球、拿走球不误报。
- [ ] **重做三点线性标定**：球放 `-5 / 0 / +5 cm` 读**原始圆心 x** 填入 `CALIBRATION_*_IMAGE_X`，再放 `±2.5 cm` 复核误差 `< 0.2 cm`。
- [ ] **区分两套坐标**：原始圆心 `raw_x` 进 PID（低滞后），双 $\alpha$ 滤波 `filtered_x` 用于显示与停稳判定；勿随意修改 `dt` 钳位（旧机参数已按实际帧率补偿）。

### 第 3 关：Emm_V5 / X42S 通信与极性核验（[`calibration/05A~05C`](firmware/k230_vision/calibration/)）
- [ ] **核对驱动器细分与每度脉冲数**：K230 原车为 `6400 脉冲/圈`（`17.78` 脉冲/电机度），二次复刻车按实际传动比换算到摆杆倾角为 `88.0 脉冲/摆杆度`，换车必须先测准比例。
- [ ] **逐项核验 `DIR` 编码与 `BUILTIN_MOTOR_SIGN`（`+1` / `-1`）**：实机曾因绝对位置方向字节或符号反相导致球被一路推向极限（`-0.72 → -11.34 cm`）；首次通电手守总开关，确认正角度令球向 `+5 cm` 侧滚动。
- [ ] **避开 `ACC` 加速档位坑**：Emm_V5 中 `acc = 1~255` **数值越小越慢**（`Δt = (256 - acc) × 50 μs`）；填 `acc=5` 时加速度仅 `79.7 RPM/s`，在 30 FPS 流式重发指令下还会不断重置斜坡把杆速锁死在 `~8°/s`！K230 原车用 `300 RPM, ACC=250`，MaixCAM2 v2 实机改用 **`ACC=0, RPM=20` + 软件斜率限幅（`60/90°/s`）+ `8 pulse` 死区** 彻底根治换向迟滞。
- [ ] **防 `REACHED:1` 假到位与 `01 00 EE 6B` 错帧**：流式控制遇到异常回包时退避 `100 ms` 重发最新目标，并每周期清空串口 RX 缓冲。

### 第 4 关：第三问连续过关（USB-TTL 单测 `26h.py`）
- [ ] 用 USB-TTL 发 `A5 5A 10 03 00 00 00 EC` 单独调通第三问，按 `docs/03_k230_handoff_and_tuning.md` 第 4.4~4.6 节读 `TASK3_TUNE` 日志单变量调参。
- [ ] 连续 **3 次**打印 `TASK3_DONE,...,PLUSOK:1,FINALOK:1,WITHIN_5S:1,PASS:1` 才允许接底盘联调。
- [ ] **严禁同板混跑图传与视觉**：`tools/wireless_video/main.py` 与 `26h.py` 会争抢摄像头与 VB 内存池，必须独立图传或双板分工。

### 第 5 关：MSPM0 + K230 全车联调（[`firmware/mspm0_chassis/`](firmware/mspm0_chassis/)）
- [ ] 先用 [`calibration/uart2_rx_test.py`](firmware/k230_vision/calibration/uart2_rx_test.py) 验证 `PB14 / PB21` 发的全部指令帧 100% 校验通过（若用 MaixCAM2 接 `UART4`，先在设置关闭 `Maix Comm Protocol`）。
- [ ] 验证任务 6 握手：长按 `PB21` 后底盘先静止等待，收到第一帧合法 `STATE=1, VALID=1` 立即发车，且运行中偶发丢帧 / `STATE=5` 不误停底盘。

---

## 6. 快速开始

### 1) 在 PC 上运行离线单元测试与物理仿真（无需硬件）
```bash
pip install numpy opencv-python-headless
python upgrade_maixcam2/test_offline_logic.py
python upgrade_maixcam2/sim_verify_v2.py
```

### 2) 编译烧录 MSPM0G3507 底盘工程
使用 TI Code Composer Studio（CCS Theia）导入 [`firmware/mspm0_chassis/`](firmware/mspm0_chassis/)，基于 `empty.syscfg` 编译烧录即可（按键、里程、弯道平滑与 OLED 说明见 [`firmware/mspm0_chassis/README.md`](firmware/mspm0_chassis/README.md)）。

### 3) 部署 K230 视觉与摆杆主程序
使用 CanMV IDE 打开并运行 [`firmware/k230_vision/26h.py`](firmware/k230_vision/26h.py)，按 [`docs/03_k230_handoff_and_tuning.md`](docs/03_k230_handoff_and_tuning.md) 完成标定与三连 `PASS:1` 验收。

### 4) 启动场外无线图传与网页录制台（Windows）
1. 修改 [`tools/wireless_video/main.py`](tools/wireless_video/main.py) 中的 `WIFI_SSID` 和 `WIFI_PASSWORD`，拷入图传 K230 SD 卡根目录上电运行。
2. 安装 Node.js 与 FFmpeg 后，在仓库根目录运行：
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\tools\web_record\start.ps1"
```
打开 `http://127.0.0.1:8765`，粘贴串口输出的 `RTSP_URL` 即可按题录制与回放。

---

## 7. 推荐阅读顺序（给第一次看本仓库的同学）
1. [`docs/01_problem_spec.pdf`](docs/01_problem_spec.pdf) — 官方原版赛题与评分标准
2. [`docs/06_hardware_bom_and_mechanics.md`](docs/06_hardware_bom_and_mechanics.md) — 硬件选型 BOM、曲柄摇杆机械结构与 MaixCAM2 v2 二次复刻实测对比
3. [`docs/04_control_theory.md`](docs/04_control_theory.md) — 理解为什么滚球不能用单级位置 PID
4. [`docs/02_protocol_mspm0_k230.md`](docs/02_protocol_mspm0_k230.md) — 看懂双板 8 字节串口协议与状态机
5. [`docs/03_k230_handoff_and_tuning.md`](docs/03_k230_handoff_and_tuning.md) — 按 9 步路线图装车、标定与第三问调参
6. [`docs/05_maixcam2_upgrade_guide.md`](docs/05_maixcam2_upgrade_guide.md) & [`docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`](docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md) — 进阶升级到 MaixCAM2 v2（实机第 3 题 3/3 PASS）
7. [`AGENTS.md`](AGENTS.md) / [`llms.txt`](llms.txt) — 如果你用 AI Agent 辅助阅读、排障或二次开发，直接把这两个文件交给它

---

## 8. 常见问题与复刻速答（FAQ）

**Q1：2026 电赛 H 题为什么不能只用单级位置 PID 控制钢球？**  
步进电机改变的是管道倾角 $\theta$，重力沿管分量再产生钢球加速度，因此电机转角到钢球位移之间包含二阶积分环节；叠加 4 分 PPR 管约 `2°~2.5°` 等效静摩擦与剖槽浅 U 形弯管效应（实测约 `0.32 °/cm`），单级位置 PID 极易持续振荡或飞球。本工程 K230 正式版采用「位置外环 → 速度内环 + 加速度阻尼 + 静摩擦 `assist` → X42S 闭环步进」三级控制（要求三 `4.674 s`，终位误差 `0.27 cm`），MaixCAM2 v2 复刻版进一步加入全轨道弯管前馈 $\theta_{\text{eq}}(x)$ 与 4 帧最小二乘测速，实机连续 3/3 PASS（`3.35~3.91 s`、`0` 点动、零漂移）。

**Q2：张大头 `X42S / Emm_V5` 串口控制为什么速度调高还是很慢，或者球往反方向飞？**  
两个高频实机坑：① `Emm_V5` 协议中加速档位 `ACC = 1~255` **数值越小越慢**（`Δt = (256 - acc) × 50 μs`），且 30 FPS 连续发帧时慢斜坡会被每帧重置导致实际杆速锁死在 `~8°/s`（K230 用 `300 RPM, ACC=250`，MaixCAM2 v2 改用 `ACC=0, RPM=20` + 软件斜率限幅）；② 发 `START` 后球直冲端点通常是 `DIR` 或 `MOTOR_SIGN` 极性反相，先用 [`calibration/05C_x42s_first_micro_jog.py`](firmware/k230_vision/calibration/05C_x42s_first_micro_jog.py) 验正方向再调 PID。

**Q3：MSPM0G3507、CanMV K230 和步进电机三者怎么连线？没有底盘能先调视觉吗？**  
MSPM0 `PB6/PB7` 与 K230 `UART2 (IO12/IO11)` 交叉直连跑固定 8 字节异或协议；**K230 `UART1 (IO3/IO4)` 直连张大头 X42S 串口**（MSPM0 不连步进电机），三方必须共地且视觉板独立 5V 供电。没有底盘时，直接用 USB-TTL 接 K230 `UART2` 发送 `A5 5A 10 03 00 00 00 EC` 即可独立调通要求 3。

**Q4：CanMV K230 ~205 ms/帧 够用吗？为什么仓库还提供 MaixCAM2 升级目录？**  
K230 经「原始圆心进 PID + 双 $\alpha$ 滤波判停稳 + 去程禁刹车」优化后已实机拿下省一等奖；二次复刻基于 [`upgrade_maixcam2/`](upgrade_maixcam2/) 的 v2 架构（30 FPS LAB `find_blobs` + 4 帧 OLS 测速 + 弯管前馈）已进一步在实机上做到第 3 题连续 3/3 PASS（`3.35~3.91 s`），适合新装车与追求更高抗扰带宽的同学直接参考。

**Q5：为什么不用 YOLO / 深度学习来识别钢球？**  
在 2026 电赛 H 题这种「固定俯视机位 + 绿色涂层 PPR 管 + 单一 Ø10 mm 钢球 + 已知一维轨迹带」的强先验闭环控制场景里，传统视觉（窄带 ROI 霍夫圆 / LAB 色块 + 金属高光评分）比 YOLO 更合适：① **小目标亚像素精度**：钢球在画面中仅约 `17~18 px`（约 `21 px/cm`），缩放进 YOLO 经 `stride=8` 下采样后仅剩约 `2×2` 特征格，bbox `1~3 px` 回归抖动经 `30 Hz` 微分会放大为 `1.4~4 cm/s` 虚假速度尖峰、恶化速度内环，而原生分辨率 LAB 质心/外接框融合精度约 `0.5 px`（`~0.24 mm`）；② **确定性低延迟与功耗**：`find_blobs` 耗时仅 `1~3 ms`，在轻量化视觉板上稳定 `30 FPS`、不发热降频且不怕高速运动模糊掉置信度；③ **赛场 30 秒可调性**：赛场灯光/反光变化时调 LAB 阈值或曝光立即可见效果，而 YOLO 遇到未见过的高光背景无法在 4 天现场快速重采重标重训量化。只有开放世界多类别语义识别（如数字、复杂无先验背景）才适合上 YOLO。

---

## 9. 致谢

感谢以下直接支撑本作品落地与二次复刻的硬件与开源生态：

- **01 科技（01Studio）**：[`01studio-lab/CanMV-K230`](https://github.com/01studio-lab/CanMV-K230) — K230 视觉闭环与独立无线图传主控生态
- **轮趣科技（WHEELTEC）**：[`wheeltec/docs`](https://github.com/wheeltec/docs) — 三轮小车底盘与球杆四连杆传动方案参考
- **Sipeed（矽速科技）**：[`sipeed/MaixPy`](https://github.com/sipeed/MaixPy) — MaixCAM2 视觉升级与二次复刻路线支持
- **立创·天猛星 & 张大头（ZDT）**：天猛星 MSPM0G3507 底盘主控与 X42S / Emm_V5 闭环步进电机支持

---

## 10. 协议、贡献与支持

- 本仓库采用 **[MIT + NO CLAUDE License（MITNC-1.0）](LICENSE)**（`LicenseRef-MITNC-1.0`）：面向所有个人学习、竞赛复刻与普通开发按 MIT 宽松放开，同时明文排除 Anthropic / Claude 对本仓库的访问、抓取与模型训练。
- 复刻排障提问与 PR 贡献规范请先阅读 [`CONTRIBUTING.md`](CONTRIBUTING.md)，或在 Issues 中直接选择 **复刻排障与调参求助** 模板提交实测日志。
- **如果这个仓库对你的电赛备赛、课程设计或二次复刻有帮助，欢迎点一个 ⭐ Star 支持！**
