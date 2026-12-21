# 钢球—倾斜水管 CV 闭环仿真

主程序为 `ball_pipe_simulation.py`。它不是把仿真真实坐标直接送进控制器，而是
先生成俯视相机画面，再调用 `steel_ball_detector_v2.py` 检测镜面钢球，控制器
只能使用检测位置、电机速度反馈和由速度积分得到的软件转角估计。

## 1. 模型

钢球按实心球无滑动滚动处理，沿水管方向的动力学为：

```text
x_dot = v
v_dot = -(5/7) g sin(theta)
        - c_v v
        - a_r tanh(v / v_epsilon)
```

其中 `5/7` 来自实心球转动惯量；后两项分别模拟黏性摩擦和滚动摩擦。钢球到达
水管端点后按低恢复系数碰撞。

电机和水管的模型为：

```text
omega_dot = (omega_max * u - omega) / tau_motor
theta_dot = omega
```

物理模型以 240 Hz 积分，摄像头与 CV 以 30 Hz 工作。管道长度为 25 cm，
钢球直径为 1 cm。

## 2. 视觉链路

仿真相机生成 960×360 画面，包含：

- 绿色 PPR 水管、白色边沿和刻度；
- 带位置相关高光、暗反射和金属边缘的镜面钢球；
- 固定车体干扰、亮度变化和高斯噪声；
- 固定 ROI。

每帧由 `SteelBallDetector` 实际处理。控制器没有访问 `SimState.x_m`；真实位置
只用于物理积分、视频中的验证文字和最终误差统计。

CV 位置经过 alpha-beta 观测器得到位置和速度估计：

```text
x_predict = x_est + v_est * dt
residual  = x_cv - x_predict
x_est    += alpha * residual
v_est    += beta / dt * residual
```

## 3. 三级闭环

```text
目标位置
   │
   ▼
位置外环 ──> 钢球目标速度
   │
   ▼
钢球速度环 + CV加速度阻尼 ──> 水管角速度目标
   │
   ▼
电机速度 PI ──> 电机命令 ──> 水管/钢球物理模型
```

位置环：

```text
v_ref = sat(K_px * (x_target - x_est))
```

钢球速度环：

```text
omega_ref = sat(-K_v * (v_ref - v_est) + K_a * a_est)
```

正水管角度使钢球向左加速，所以速度误差项带负号。`K_a * a_est` 是超前阻尼，
它只使用 CV 速度变化率，不需要测量水管角度。

电机速度环使用 PI 控制。控制器不知道实际 `theta`，只积分编码器速度：

```text
theta_est += omega_measured * dt
```

`theta_est` 仅用于软件行程保护。接近 ±10° 时角速度命令按剩余行程逐渐缩小，
到达边界后禁止继续向外旋转。

主要整定参数：

| 参数 | 数值 | 含义 |
|---|---:|---|
| `position_kp_s` | 1.30 | 位置外环增益 |
| `ball_velocity_kp_rad_m` | 2.00 | 钢球速度环增益 |
| `ball_acceleration_damping_s2_m` | 0.65 | CV 加速度阻尼 |
| `motor_speed_kp` | 0.90 | 电机速度 PI 比例 |
| `motor_speed_ki_s` | 14.0 | 电机速度 PI 积分 |
| `software_angle_limit_rad` | 10° | 软件旋转限幅 |

## 4. 运行

直接使用已整定参数：

```powershell
python ball_pipe_simulation.py --output-dir simulation_results
```

重新进行网格整定后再运行 CV 闭环：

```powershell
python ball_pipe_simulation.py --tune --output-dir simulation_results
```

自动测试：

```powershell
python -m unittest -v test_ball_pipe_simulation.py
```

## 5. 验证场景

18 秒场景依次执行：

1. 中心保持；
2. 中心到 +5 cm；
3. +5 cm 到 -5 cm；
4. 回中心，并在 8 秒施加 +5.5 cm/s 速度扰动；
5. 再次执行 +5 cm、-5 cm和回中心。

最终 CV 闭环结果：

- CV 检出率：100%；
- CV 位置误差均值 / 95 分位：0.0193 / 0.0467 cm；
- 中心→+5 cm→-5 cm并进入 ±1 cm：4.20 s；
- +5.5 cm/s 扰动后恢复到 ±1 cm：0.833 s；
- +5 cm阶跃稳定时间：约 1.07 s；
- +5 cm到-5 cm稳定时间：约 2.20 s；
- 各目标段最终误差绝对值：均小于 0.28 cm；
- 实际最大水管角度：3.98°；
- 电机速度跟踪 RMSE：0.897°/s。

额外的“卡球/不可达目标”压力测试持续 8 秒，软件限幅动作 1771 个控制周期，
实际及估计最大角度均为 10.0°，证明持续位置误差不会使电机继续向外超限。

## 6. 输出文件

`simulation_results` 中包含：

- `simulation_cv_control.mp4`：带 ROI、CV检测和控制状态的仿真视频；
- `simulation_telemetry.csv`：逐相机帧遥测；
- `simulation_plots.png`：位置、速度、倾角、电机速度和误差曲线；
- `simulation_metrics.json`：量化验证结果；
- `control_parameters.json`：控制参数；
- `limit_guard_metrics.json`：角度限幅压力测试；
- `simulation_report.txt`：文本摘要。

仿真中的摩擦、电机时常数和速度上限均集中在 `PhysicsConfig`；换成真实机构后，
应先按实测阶跃响应修正这些参数，再在实物上从较低的 `K_px`、`K_v` 开始整定。
