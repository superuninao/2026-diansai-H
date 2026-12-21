# 2026 H 题平衡滚球：S11 静态中心闭环交接

更新时间：2026-08-01

## 当前唯一目标

只完成钢球静态稳定在中心：

- 不做 `+5/-5 cm`。
- 不做小车运动。
- 保留现有钢球识别和 GPIO6 长按启动。
- 控制启动后持续运行，不再按固定时间自动结束。
- 运行中再次长按 GPIO6，正常停止并回到会话零位。

## 当前主文件

```text
D:\桌面\ending\11_static_center_continuous.py
```

当前构建：

```text
S11_BUILD,ID:20260801_R10_MANUAL_STOP_CONTINUOUS
```

当前 SHA256：

```text
67BE1140D4FD79740FE3BFA1A84096755FBA27CBF320C1AA3AD27211F2CEBE79
```

已通过：

```powershell
python -m py_compile "D:\桌面\ending\11_static_center_continuous.py"
```

不要覆盖以下历史脚本：

```text
D:\桌面\ending\10A_static_center_closed_loop.py
D:\桌面\ending\10B_static_center_teammate_pid.py
```

## 当前控制参数

队友控制参数保持不变：

```text
TEST_SPEED_RPM = 300
TEST_ACCELERATION = 250
MOTOR_PULSES_PER_REV = 6400
CONTROL_DECISION_MS = 20
KP = 1.00
KD = 0.40
KI = 0.30
I_LIMIT = 8.0
ANGLE = +/-8 deg
ANGLE_RATE = 60 deg/s
```

本机实测方向：

```text
BUILTIN_MOTOR_SIGN = +1
```

停滞辅助：

```text
ARM_SPEED = 1.2 cm/s
RELEASE_SPEED = 2.2 cm/s
ARM_TIME = 220 ms
ARM_ERROR = 0.80 cm
RELEASE_ERROR = 0.55 cm
MIN_ANGLE = 6.0 deg
```

测试启动位置目前允许：

```text
abs(XCM) <= 1.00 cm
abs(VCM) <= 1.50 cm/s
```

中心判定仍为 `abs(XCM) <= 0.80 cm`，没有随启动范围一起放宽。

## 视觉与标定

```text
-5 cm: X=178
中心: X=293
+5 cm: X=407
OBSERVER_ALPHA=0.55
OBSERVER_BETA=0.08
```

控制观察器使用现有滤波圆心 `filtered_x`，识别方式没有修改。

## 已经验证的事实

### 1. 电机方向已经确认

旧的 `MOTOR_SIGN:-1` 从左侧启动时，辅助增大后把球推得更左：

```text
-0.72 -> -1.47 -> -3.24 -> -5.78 -> -11.34 cm
```

改为 `MOTOR_SIGN:+1` 后，R9 从左侧启动成功经过中心并反向制动：

```text
-0.93 -> -0.39 -> +1.08 -> +0.22 -> +0.36 cm
```

结论：本机必须使用 `BUILTIN_MOTOR_SIGN = +1`。队友的方向符号不能直接照搬，因为机械安装方向不同。

### 2. 连续 PID 和辅助均能驱动钢球

R9 中出现：

```text
ASSIST:+1
TARGET 约 +3~+4 deg
```

钢球由左侧向中心运动。经过中心后，误差和速度项使目标角反向，钢球被拉回。因此闭环方向、速度反馈和反向制动链路均已工作。

### 3. 当前主要瓶颈是中心附近静摩擦

最新 R10 从右侧约 `+0.95 cm` 启动：

- 首轮进入中心并到达约 `-0.31 cm`。
- 再次振荡到约 `+1.17 cm`。
- 随后振幅减小并暂时停在 `+0.60~+0.63 cm`。
- 积分项继续从约 `-3.58` 增长到 `-5.65`。
- 目标角继续从约 `-1.7 deg` 增长到 `-2.36 deg`。

这说明程序仍在尝试克服静摩擦。该日志在控制运行中截断，没有 `S11_MANUAL_STOP`、`S11_RETURN_OK` 或最终汇总，因此暂时不能据此修改参数。

### 4. 持续运行已经生效

R10 启动日志必须显示：

```text
RUN_MS:MANUAL
```

代码不会按 1.5 秒或 5 秒自动结束。运行中再次长按 GPIO6 后，应依次出现：

```text
S11_MANUAL_STOP,RETURN_TO_NEUTRAL
S11_RETURN_START
S11_RETURN_OK
S11_SUMMARY
```

## 通信与回零修正

- 启动顺序：`STOP -> ENABLE -> CLEAR_POSITION -> ABSOLUTE 0`。
- STOP 丢 ACK 时等待 100 ms，重试一次。
- 流式控制发现 `01 00 EE 6B` 时，等待 100 ms 后发送最新目标。
- 回零命令使用阻塞 ACK，失败时重试一次。
- 回零命令发送后先等待一个 `MOTOR_POLL_MS`，再查询驱动器状态，避免驱动器忙碌被误判为反馈故障。
- 回零阶段允许从最大控制角回零时出现不超过 `8.5 deg` 的正常瞬态误差。

## 仍然保留的保护

- 丢球中止。
- GPIO6 运行中长按停止。
- 通信错误中止。
- 编码器、校准、失速和转速状态检查。
- 异常清理执行 STOP；按当前版本行为决定是否保持使能。

用户已经要求关闭钢球 `+/-4 cm` 软件限位，因此启动日志为：

```text
BALL_LIMIT:OFF
```

测试时必须有人在机构旁，出现持续单向加速应立即长按 GPIO6 停止。

## 唯一下一步

暂时不要改代码和参数。

继续运行同一个 R10，直到满足以下任一条件：

1. 钢球从 `+0.6 cm` 再次开始运动；
2. 积分达到约 `-8.00` 后，钢球仍长期停在 `+0.6 cm` 附近。

然后使用 GPIO6 长按正常结束，保存从 `S11_START` 到 `S11_CLEANUP` 的完整日志。

下一轮重点读取：

```text
I
TARGET
ASSIST
XCM/VCM
S11_MANUAL_STOP
S11_RETURN_OK
S11_SUMMARY
```

只有确认 `I` 已达到上限仍无法克服静摩擦，才考虑把 `ASSIST_ARM_ERROR_CM` 从 `0.80` 小幅降低到约 `0.55`。不要同时修改 PID、辅助角、速度或加速度。
