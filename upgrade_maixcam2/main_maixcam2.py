"""MSPM0G3507 + MaixCAM2 赛题2至6统一任务程序（由 CanMV K230 迁移并突破帧率瓶颈）。

保留项（零改动兼容现有硬件与 MSPM0 代码）：
- 机械结构、Emm_V5 闭环步进协议（115200 8N1，0xFD/0xFE/0xF3/0x0A）
- MSPM0G3507 固定 8 字节帧协议（A5 5A 10/11/20 ... XOR，状态码 0~10）
- 赛题 2~6 状态机、目标切换逻辑、破静摩擦逻辑、串口调参日志格式

核心升级（解决 K230 ~205ms/帧导致的不稳定瓶颈）：
1. 摄像头 640x480@60fps + 可锁死手动短曝光，消除高速滚动拖影与灯光波动。
2. 零拷贝 image2cv + 窄带 ROI OpenCV HoughCircles + 径向边缘(尤其左右弧) + 金属高光评分，
   单帧视觉耗时从 ~205ms 降至 ~2~5ms，闭环稳定跑在 50~60Hz。
3. 修复 K230 时代 205ms 截断为 100ms 的 dt 失真与按帧滤波系数问题，所有 IIR 滤波改为
   时间常数 (tau) 驱动，支持 50~60Hz 高频平稳观测与控制。
4. 屏幕刷新与控制循环解耦（控制 60Hz，显示 20Hz），并支持 MaixVision 一键停止安全停机。

重要：换用 MaixCAM2 后镜头 FOV 与 K230 不同，首次上车前请先运行
`01_calibrate_maixcam2.py` 重新实测 BALL_ROI、EXPECTED_Y、RADIUS 与三点像素标定！
"""

import math
import time as pytime

import cv2
import numpy as np

try:
    from maix import app, camera, display, err, image, pinmap, uart
    HAS_MAIX = True
except ImportError:
    HAS_MAIX = False

PROGRAM_ITERATION = 3  # MaixCAM2 60Hz OpenCV 迁移版

# ============================================================
# 1. 摄像头、视觉检测与显示参数
# ============================================================
IMG_W = 640
IMG_H = 480
CAMERA_FPS = 60
SENSOR_HMIRROR = False
SENSOR_VFLIP = False

# 强烈建议实机标定时锁定手动短曝光（例如 2500~6000 us）以消除球滚动模糊与灯光忽明忽暗。
# 设为 0 表示先沿用自动曝光，便于首次点亮核对画面。
MANUAL_EXPOSURE_US = 0
MANUAL_GAIN = 0  # 0 表示不手动覆盖增益

# 【上车前必标定】以下 ROI/Y/半径先沿用 K230 初始值，请用 01_calibrate_maixcam2.py 实测修正。
BALL_ROI = (16, 212, 616, 56)      # 合法球心区域 (x, y, w, h)
CIRCLE_ROI = (8, 208, 632, 64)     # 霍夫圆搜索区域 (x, y, w, h)
EXPECTED_Y = 240
RADIUS_MIN = 6
RADIUS_MAX = 14
EXPECTED_RADIUS = 9
MAX_Y_ERROR = 16

# OpenCV HoughCircles 参数（针对窄带 ROI 优化，单帧 1.5~4ms）
HOUGH_DP = 1.0
HOUGH_CANNY_HIGH = 90              # Canny 高阈值，画面对比度低可降至 60~70
HOUGH_ACCUM_THRESH = 15            # 严格圆心累加器阈值（越大越严格）
HOUGH_ACCUM_RECOVERY = 10          # 首轮未检出时的降阈值重捕获
HOUGH_BLUR_KSIZE = 3               # 必须是奇数（3 或 5）

# 候选圆综合打分权重（圆周径向梯度 + 左右弧边支持 + 金属外观 + 几何与连续性）
MIN_RADIAL_SUPPORT_RATIO = 0.45    # 16点圆周中至少多少比例存在有效径向边缘
MIN_SIDE_EDGE_STRENGTH = 12.0      # 左右弧（垂直于水平管壁）最小平均径向梯度，抑制管壁误检
RADIAL_SCORE_WEIGHT = 18.0
SIDE_EDGE_WEIGHT = 16.0
METAL_SCORE_WEIGHT = 5.0
Y_ERROR_WEIGHT = 35.0
RADIUS_ERROR_WEIGHT = 28.0
TRACK_X_WEIGHT = 8.0

# 局部追踪与重捕获（已按 60Hz 适配，不再使用 5Hz 时代的超大死区）
TRACK_LOCK_WINDOW_X = 56.0         # 60Hz 下即使球速 30cm/s 每帧也仅移 ~11px，56px 裕度充足
REACQUIRE_AFTER_LOST = 3           # 连续丢帧 3 帧 (~50ms) 即放开锁定窗口，远早于 120ms 回平阈值
TRACK_SEARCH_HALF_WIDTH = 80
TRACK_SEARCH_EXPAND_PX = 40
TRACK_SEARCH_EXPAND_LIMIT = 8
POSITION_DEADBAND_PX = 0.65        # OpenCV 亚像素圆心精度高，显著减小死区提升定位精度
POSITION_ALPHA_SLOW = 0.35
POSITION_ALPHA_FAST = 0.78
FAST_FOLLOW_DELTA_PX = 6.0
SHAPE_ALPHA = 0.15
SHORT_MISS_HOLD_FRAMES = 8         # ~133ms 内短丢帧用于显示保持
LOST_LIMIT = 30

# 显示解耦：控制跑满 60Hz，屏幕按 20Hz 刷新；比赛极限提速时可改 False
ENABLE_DISPLAY = True
DISPLAY_INTERVAL_MS = 50

# ============================================================
# 2. 赛题几何、PID 与执行器参数
# ============================================================
# 保持与原 800 像素控制空间及厘米制标定一致；换 MaixCAM2 镜头后务必重新实测三点！
CONTROL_COORD_WIDTH = 800
MOVE_DISTANCE_CM = 5.0
CALIBRATION_MINUS5_IMAGE_X = 178.0
CALIBRATION_ZERO_IMAGE_X = 293.0
CALIBRATION_PLUS5_IMAGE_X = 407.0
CALIBRATION_MINUS5_X = (
    CALIBRATION_MINUS5_IMAGE_X * CONTROL_COORD_WIDTH / IMG_W)
CENTER_X = CALIBRATION_ZERO_IMAGE_X * CONTROL_COORD_WIDTH / IMG_W
CALIBRATION_PLUS5_X = (
    CALIBRATION_PLUS5_IMAGE_X * CONTROL_COORD_WIDTH / IMG_W)
NEGATIVE_TARGET_X = CALIBRATION_MINUS5_X
POSITIVE_TARGET_X = CALIBRATION_PLUS5_X

TASK2_TIME_LIMIT_MS = 20000
TASK3_TIME_LIMIT_MS = 5000
TASK4_TIME_LIMIT_MS = 8000
TASK5_TIME_LIMIT_MS = 30000
TASK6_TIME_LIMIT_MS = 30000

# 60Hz 下采样 15 帧仅需约 0.25s（原 K230 采 9 帧需 1.9s），去极值平均更稳更快。
TARGET_CAPTURE_SAMPLES = 15
TARGET_CAPTURE_TRIM = 3
TARGET_CAPTURE_MAX_SPAN_CM = 0.35
TARGET_CAPTURE_TIMEOUT_MS = 3000

# 60Hz 下 120ms 允许连续容忍 ~7 帧瞬时遮挡/反光而不触发紧急回平（原 K230 丢 1 帧就 410ms 触发）。
BALL_LOST_STOP_MS = 120
# 设为 14ms，确保 60fps（16.7ms/帧）每一帧都同步执行一次 PID，避免 16.7ms < 20ms 造成 30Hz 拍频跳帧！
CONTROL_INTERVAL_MS = 14
MAX_CONTROL_DT_MS = 100

# 沿用原实车验证的厘米制级联 PID 基准参数（均已量纲归一化），高频下可在此基础上进一步提响应。
MOTOR_PULSES_PER_DEG = 6400.0 / 360.0
PID_ANGLE_MIN_DEG = -8.0
PID_ANGLE_MAX_DEG = 12.0
POSITION_SPEED_KP_PER_S = 1.23
POSITION_MAX_SPEED_CM_S = 11.0
POSITION_HOLD_MAX_SPEED_CM_S = 2.0
VELOCITY_KP_DEG_PER_CM_S = 0.65
ACCEL_DAMPING_DEG_PER_CM_S2 = 0.012
ACCEL_ESTIMATE_LIMIT_CM_S2 = 50.0
ROLLING_FRICTION_FF_DEG = 0.35
ROLLING_FRICTION_SPEED_SCALE_CM_S = 0.8
HOLD_BIAS_KI_DEG_PER_CM_S = 0.30
HOLD_BIAS_LIMIT_DEG = 1.5
HOLD_BIAS_LEARN_ZONE_CM = 1.5
HOLD_BIAS_LEARN_SPEED_CM_S = 1.0
FINAL_APPROACH_ZONE_CM = 2.5
FINAL_APPROACH_ANGLE_LIMIT_DEG = 4.0
PID_ANGLE_RATE_LIMIT_DEG_S = 30.0
PID_BRAKE_ANGLE_RATE_LIMIT_DEG_S = 60.0
FINAL_HOLD_ANGLE_RATE_LIMIT_DEG_S = 12.0
PID_ANGLE_DEADBAND_DEG = 0.10
PLUS_BRAKE_ENABLE_ERROR_CM = 1.4
MAX_PULSE = int(round(max(abs(PID_ANGLE_MIN_DEG),
                          abs(PID_ANGLE_MAX_DEG)) * MOTOR_PULSES_PER_DEG))

# 时间常数滤波（与帧率解耦：alpha = dt_s / (tau_s + dt_s)）
VELOCITY_FILTER_TAU_S = 0.045      # 60Hz 时等效 alpha ≈ 0.27，低延迟且平滑
ACCEL_FILTER_TAU_S = 0.100         # 60Hz 时等效 alpha ≈ 0.14，抑制二阶微分噪声
STABLE_SPEED_FILTER_TAU_S = 0.060  # 完成判定速度低通时间常数
HOLD_BIAS_DECAY_TAU_S = 0.800      # 远离目标区时偏置积分衰减时间常数
PREDICT_VEL_DECAY_TAU_S = 0.600    # 短丢帧预测期间速度阻尼时间常数

# 60Hz 适配的 Alpha-Beta 观测器（接近临界阻尼，兼顾低噪声与快速跟踪）
OBSERVER_ALPHA = 0.35
OBSERVER_BETA = 0.04
OBSERVER_MAX_RESIDUAL_CM = 2.5
OBSERVER_MAX_SPEED_CM_S = 35.0
VISION_TIMEOUT_MS = 280

# 破静摩擦策略（保持原逻辑完全一致）
ASSIST_ARM_SPEED_CM_S = 1.2
ASSIST_RELEASE_SPEED_CM_S = 2.2
PLUS_ASSIST_RELEASE_SPEED_CM_S = 2.0
MINUS_RETURN_ASSIST_RELEASE_SPEED_CM_S = 0.8
ASSIST_ARM_TIME_MS = 220
PLUS_ASSIST_MAX_ACTIVE_MS = 800
OTHER_ASSIST_MAX_ACTIVE_MS = 500
ASSIST_RETRY_COOLDOWN_MS = 180
PLUS_ASSIST_ARM_ERROR_CM = 1.0
PLUS_ASSIST_RELEASE_ERROR_CM = 0.75
PLUS_ASSIST_MIN_ANGLE_DEG = 11.5
MINUS_ASSIST_ARM_ERROR_CM = 0.9
MINUS_ASSIST_RELEASE_ERROR_CM = 0.55
MINUS_ASSIST_MIN_ANGLE_DEG = 6.0
MINUS_RETURN_ASSIST_MIN_ANGLE_DEG = 11.5

PLUS_SWITCH_ERROR_CM = 0.6
FINAL_ERROR_CM = 0.8
FINAL_STABLE_SPEED_CM_S = 1.2
FINAL_STABLE_MS = 300
FINAL_STABLE_ANGLE_DEG = 1.5
COMPETITION_MAX_ERROR_CM = 1.0
DONE_RESTART_GUARD_MS = 1000
LOST_LEVEL_RATE_COUNTS_S = 100.0

BUILTIN_MOTOR_SIGN = -1
MOTOR_MID_POSITION = 0
MOTOR_SPEED_RPM = 300
MOTOR_MAX_SPEED_RPM = 3000
MOTOR_ACCEL = 250
MOTOR_PULSE_DEADBAND = 1  # 小于等于该脉冲差（非零目标）时跳过重发，减小 60Hz 串口与步进微抖

# ============================================================
# 3. MaixCAM2 双硬件串口和通信协议参数
# ============================================================
# 避开 UART0（系统日志串口），使用两路独立硬件 UART，禁止并线，务必与 MSPM0 / Emm_V5 共地！
# 根据 Sipeed Wiki MaixCAM2 引脚映射：
#   UART4: A21 (TX), A22 (RX) -> /dev/ttyS4
#   UART2: B0  (TX), B1  (RX) -> /dev/ttyS2
MOTOR_UART_DEV = "/dev/ttyS4"
MOTOR_UART_PINS = {"A21": "UART4_TX", "A22": "UART4_RX"}

HOST_UART_DEV = "/dev/ttyS2"
HOST_UART_PINS = {"B0": "UART2_TX", "B1": "UART2_RX"}

MOTOR_UART_BAUD = 115200
HOST_UART_BAUD = 115200
STATUS_INTERVAL_MS = 100
TUNING_REPORT_INTERVAL_MS = 200

FRAME_HEAD_1 = 0xA5
FRAME_HEAD_2 = 0x5A
FRAME_SIZE = 8
TYPE_START_TASK = 0x10
TYPE_STOP = 0x11
TYPE_STATUS = 0x20

TASK_CAR_LAP = 2
TASK_STATIC_SWING = 3
TASK_CENTER_TO_B = 4
TASK_CENTER_LAP = 5
TASK_ARBITRARY_LAP = 6
SUPPORTED_TASKS = (TASK_CAR_LAP, TASK_STATIC_SWING,
                   TASK_CENTER_TO_B, TASK_CENTER_LAP,
                   TASK_ARBITRARY_LAP)

# MSPM0 和 MaixCAM2 共用的任务状态编号（与原 K230 完全一致）
STATE_IDLE = 0
STATE_TO_CENTER = 1
STATE_TO_POSITIVE = 2
STATE_TO_NEGATIVE = 3
STATE_DONE = 4
STATE_BALL_LOST = 5
STATE_TIMEOUT = 6
STATE_ABORTED = 7
STATE_ERROR = 8
STATE_CAPTURE_TARGET = 9
STATE_CAR_ONLY = 10


# ============================================================
# 时间与数学辅助函数
# ============================================================
def monotonic_ms():
    """Linux 平台单调递增毫秒计时，避免回绕与 ticks_diff 参数顺序差异。"""
    return pytime.monotonic_ns() // 1_000_000


def sleep_ms(ms):
    pytime.sleep(ms / 1000.0)


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def dt_alpha(dt_s, tau_s):
    """将时间常数 tau_s 转换为离散一阶低通系数 alpha。"""
    if tau_s <= 0.0:
        return 1.0
    return dt_s / (tau_s + dt_s)


# ============================================================
# 4. MSPM0 固定八字节帧协议（100% 兼容原代码）
# ============================================================
# START:  A5 5A 10 task 00 00 00 xor，task 取 2/3/4/5/6。
# STOP:   A5 5A 11 00   00 00 00 xor，由 MSPM0 在到达 B/A 后发送。
# STATUS: A5 5A 20 state valid position elapsed xor；位置单位 0.1 cm，
#         position 带 +128 偏置，elapsed 单位 0.1 s。
def frame_checksum(frame):
    """异或前七字节，低成本检测串口错位和单字节错误。"""
    value = 0
    for item in frame[:FRAME_SIZE - 1]:
        value ^= item
    return value


def make_frame(frame_type, data0=0, data1=0, data2=0, data3=0):
    """构造主控和视觉端共用的固定长度帧，返回 bytes 以兼容 MaixPy UART。"""
    frame = bytearray([
        FRAME_HEAD_1, FRAME_HEAD_2, frame_type,
        data0 & 0xFF, data1 & 0xFF, data2 & 0xFF, data3 & 0xFF, 0,
    ])
    frame[7] = frame_checksum(frame)
    return bytes(frame)


class FrameReceiver:
    """流式解析 UART 数据，发生错位后自动寻找下一个帧头。"""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        frames = []
        if data:
            self.buffer.extend(data)
        offset = 0
        buffer_length = len(self.buffer)
        while buffer_length - offset >= 2:
            if self.buffer[offset] != FRAME_HEAD_1:
                offset += 1
                continue
            if self.buffer[offset + 1] != FRAME_HEAD_2:
                offset += 1
                continue
            if buffer_length - offset < FRAME_SIZE:
                break
            frame = bytes(self.buffer[offset:offset + FRAME_SIZE])
            if frame[7] == frame_checksum(frame):
                frames.append(frame)
                offset += FRAME_SIZE
            else:
                offset += 1

        if offset > 0:
            del self.buffer[:offset]
        return frames


# ============================================================
# 5. Emm_V5 闭环步进电机驱动（100% 兼容原协议）
# ============================================================
class EmmV5:
    """封装 Emm_V5 绝对位置协议，不包含视觉和任务判断。"""

    def __init__(self, serial_uart, address=1):
        self.uart = serial_uart
        self.address = address
        self.last_position = None
        self.zeroed = False

    def stop(self):
        """发送 Emm_V5 急停命令（0xFE 保持力矩停稳），并作废软件输出缓存。"""
        self.uart.write(bytes([self.address, 0xFE, 0x98, 0x00, 0x6B]))
        self.last_position = None

    def clear_position(self):
        """将机构当前机械中位设置为驱动器绝对零点。"""
        self.uart.write(bytes([self.address, 0x0A, 0x6D, 0x6B]))
        self.last_position = None
        self.zeroed = True

    def enable(self):
        """按参考控制器的启动顺序使能 Emm_V5 闭环驱动。"""
        self.uart.write(bytes([
            self.address, 0xF3, 0xAB, 0x01, 0x00, 0x6B,
        ]))

    def drain_rx(self):
        """清空 Emm_V5 命令回包，避免只发不收导致 UART RX 堆积。"""
        try:
            self.uart.read()
        except Exception:
            pass

    def move_absolute(self, position, speed_rpm=MOTOR_SPEED_RPM):
        """仅在绝对目标有效变化时发送命令，降低步进串口占用与微抖。"""
        position = max(-MAX_PULSE, min(MAX_PULSE, int(position)))
        if self.last_position is not None:
            if position == self.last_position:
                return
            if (position != MOTOR_MID_POSITION
                    and abs(position - self.last_position)
                    <= MOTOR_PULSE_DEADBAND):
                return
        speed = max(1, min(MOTOR_MAX_SPEED_RPM, int(abs(speed_rpm))))
        pulse = abs(position)
        direction = 0x01 if position >= 0 else 0x00
        self.uart.write(bytes([
            self.address, 0xFD, direction,
            (speed >> 8) & 0xFF, speed & 0xFF, MOTOR_ACCEL,
            (pulse >> 24) & 0xFF, (pulse >> 16) & 0xFF,
            (pulse >> 8) & 0xFF, pulse & 0xFF,
            0x01, 0x00, 0x6B,
        ]))
        self.last_position = position

    def prepare_balance(self):
        """依次停止、使能、清零并回到水平位。"""
        self.stop()
        sleep_ms(5)
        self.enable()
        sleep_ms(20)
        self.clear_position()
        sleep_ms(20)
        self.move_absolute(MOTOR_MID_POSITION)


# ============================================================
# 6. 钢球级联 PID 和任务状态机（高频时间常数化升级）
# ============================================================
class AlphaBetaObserver:
    """由高频视觉位置估计连续的小球位置和速度。"""

    def __init__(self):
        self.initialized = False
        self.x_cm = 0.0
        self.v_cm_s = 0.0
        self.last_ms = 0
        self.last_measurement_ms = 0

    def update(self, measurement_cm, now_ms):
        if not self.initialized or self.age_ms(now_ms) > VISION_TIMEOUT_MS:
            self.initialized = True
            self.x_cm = measurement_cm
            self.v_cm_s = 0.0
            self.last_ms = now_ms
            self.last_measurement_ms = now_ms
            return self.x_cm, self.v_cm_s

        dt_ms = clamp(now_ms - self.last_ms, 5, MAX_CONTROL_DT_MS)
        dt_s = dt_ms / 1000.0
        predicted_x = self.x_cm + self.v_cm_s * dt_s
        residual = clamp(measurement_cm - predicted_x,
                         -OBSERVER_MAX_RESIDUAL_CM,
                         OBSERVER_MAX_RESIDUAL_CM)
        self.x_cm = predicted_x + OBSERVER_ALPHA * residual
        self.v_cm_s = clamp(
            self.v_cm_s + OBSERVER_BETA * residual / dt_s,
            -OBSERVER_MAX_SPEED_CM_S,
            OBSERVER_MAX_SPEED_CM_S)
        self.last_ms = now_ms
        self.last_measurement_ms = now_ms
        return self.x_cm, self.v_cm_s

    def predict(self, now_ms):
        if not self.initialized:
            return self.x_cm, self.v_cm_s
        dt_ms = clamp(now_ms - self.last_ms, 5, MAX_CONTROL_DT_MS)
        dt_s = dt_ms / 1000.0
        self.x_cm += self.v_cm_s * dt_s
        self.v_cm_s *= math.exp(-dt_s / PREDICT_VEL_DECAY_TAU_S)
        self.last_ms = now_ms
        return self.x_cm, self.v_cm_s

    def age_ms(self, now_ms):
        if not self.initialized or self.last_measurement_ms == 0:
            return VISION_TIMEOUT_MS + 1
        return now_ms - self.last_measurement_ms


class BallController:
    """实机适配的目标球速/球速/管道角度级联控制器。"""

    def __init__(self):
        self.state = STATE_IDLE
        self.task_id = 0
        self.time_limit_ms = 0
        self.target_x = CENTER_X
        self.start_ms = 0
        self.elapsed_ms = 0
        self.deadline_missed = False
        self.ball_valid = False
        self.ball_x = CENTER_X
        self.position_cm = 0.0
        self.velocity_cm_s = 0.0
        self.positive_peak_cm = 0.0
        self.hold_current_error_cm = 0.0
        self.hold_max_error_cm = 0.0
        self.hold_violation_count = 0
        self.window_reported = False
        self.capture_samples_cm = []
        self.capture_span_cm = 0.0
        self.target_locked = False
        self.locked_target_cm = 0.0
        self.observer = AlphaBetaObserver()
        self.filtered_velocity_cm_s = 0.0
        self.last_filtered_velocity_cm_s = 0.0
        self.acceleration_cm_s2 = 0.0
        self.target_speed_cm_s = 0.0
        self.hold_bias_deg = 0.0
        self.theta_deg = 0.0
        self.theta_target_deg = 0.0
        self.brake_active = False
        self.positive_brake_blocked = False
        self.output_position = 0
        self.last_control_ms = 0
        self.lost_returning = False
        self.stable_started_ms = 0
        self.stable_last_position_cm = 0.0
        self.stable_velocity_cm_s = 0.0
        self.stable_last_ms = 0
        self.done_ms = 0
        self.assist_mode = "0"
        self.assist_candidate = "0"
        self.assist_candidate_ms = 0
        self.assist_active_ms = 0
        self.assist_cooldown_ms = 0

    def start_task(self, task_id, now_ms, ball_x, ball_valid):
        """按 UART 任务号启动赛题2至6，重复 START 由协议层过滤。"""
        self.__init__()
        self.task_id = task_id
        if task_id == TASK_CAR_LAP:
            self.time_limit_ms = TASK2_TIME_LIMIT_MS
        elif task_id == TASK_STATIC_SWING:
            self.time_limit_ms = TASK3_TIME_LIMIT_MS
        elif task_id == TASK_CENTER_TO_B:
            self.time_limit_ms = TASK4_TIME_LIMIT_MS
        elif task_id == TASK_CENTER_LAP:
            self.time_limit_ms = TASK5_TIME_LIMIT_MS
        elif task_id == TASK_ARBITRARY_LAP:
            self.time_limit_ms = TASK6_TIME_LIMIT_MS
        else:
            self.state = STATE_ERROR
            return False

        self.start_ms = now_ms
        self.last_control_ms = now_ms - CONTROL_INTERVAL_MS
        self.ball_valid = ball_valid
        if ball_valid:
            self.ball_x = ball_x
            self.position_cm, self.velocity_cm_s = self.observer.update(
                self.pixel_to_cm(ball_x), now_ms)

        if task_id == TASK_CAR_LAP:
            self.state = STATE_CAR_ONLY
            self.target_x = CENTER_X
        elif task_id == TASK_STATIC_SWING:
            self.state = STATE_TO_POSITIVE
            self.target_x = POSITIVE_TARGET_X
            self.positive_peak_cm = self.position_cm
            if abs(self.position_cm - MOVE_DISTANCE_CM) \
                    <= PLUS_SWITCH_ERROR_CM:
                self.set_target(STATE_TO_NEGATIVE, NEGATIVE_TARGET_X)
        elif task_id in (TASK_CENTER_TO_B, TASK_CENTER_LAP):
            self.state = STATE_TO_CENTER
            self.target_x = CENTER_X
            self.target_locked = True
            self.locked_target_cm = 0.0
            self.hold_current_error_cm = abs(self.position_cm)
            self.hold_max_error_cm = self.hold_current_error_cm
            if self.hold_current_error_cm > COMPETITION_MAX_ERROR_CM:
                self.hold_violation_count = 1
        elif task_id == TASK_ARBITRARY_LAP:
            self.state = STATE_CAPTURE_TARGET
            self.target_x = CENTER_X
            if ball_valid:
                self.capture_samples_cm.append(self.position_cm)
        return True

    def try_lock_captured_target(self):
        if len(self.capture_samples_cm) < TARGET_CAPTURE_SAMPLES:
            return False
        ordered = sorted(self.capture_samples_cm)
        trimmed = ordered[TARGET_CAPTURE_TRIM:
                          TARGET_CAPTURE_SAMPLES - TARGET_CAPTURE_TRIM]
        self.capture_span_cm = trimmed[-1] - trimmed[0]
        if self.capture_span_cm > TARGET_CAPTURE_MAX_SPAN_CM:
            return False
        self.locked_target_cm = sum(trimmed) / len(trimmed)
        self.target_x = self.cm_to_control_x(self.locked_target_cm)
        self.target_locked = True
        self.state = STATE_TO_CENTER
        self.hold_current_error_cm = abs(
            self.position_cm - self.locked_target_cm)
        self.hold_max_error_cm = self.hold_current_error_cm
        self.hold_violation_count = 0
        self.reset_pid()
        print("TASK6_TARGET_LOCKED,TARGETCM:%.2f,SAMPLES:%d,SPANCM:%.2f" % (
            self.locked_target_cm,
            len(self.capture_samples_cm),
            self.capture_span_cm,
        ))
        return True

    def abort(self):
        self.state = STATE_ABORTED

    def is_active(self):
        return self.state in (STATE_CAR_ONLY, STATE_CAPTURE_TARGET,
                              STATE_TO_CENTER,
                              STATE_TO_POSITIVE,
                              STATE_TO_NEGATIVE)

    def status_state(self):
        """丢球优先上报；超时后仍闭环，稳定后再上报完成。"""
        if (self.is_active() and self.task_id != TASK_CAR_LAP
                and not self.ball_valid):
            return STATE_BALL_LOST
        if self.is_active() and self.deadline_missed:
            return STATE_TIMEOUT
        return self.state

    @staticmethod
    def pixel_to_cm(ball_x):
        if ball_x >= CENTER_X:
            calibration_span = CALIBRATION_PLUS5_X - CENTER_X
        else:
            calibration_span = CENTER_X - CALIBRATION_MINUS5_X
        if abs(calibration_span) <= 1.0:
            return 0.0
        return ((ball_x - CENTER_X) * MOVE_DISTANCE_CM
                / calibration_span)

    @staticmethod
    def cm_to_control_x(position_cm):
        if position_cm >= 0.0:
            calibration_span = CALIBRATION_PLUS5_X - CENTER_X
        else:
            calibration_span = CENTER_X - CALIBRATION_MINUS5_X
        return (CENTER_X + position_cm * calibration_span
                / MOVE_DISTANCE_CM)

    def position_x10_cm(self):
        value = int(round(self.position_cm * 10.0))
        return max(-128, min(127, value))

    def reset_assist(self):
        self.assist_mode = "0"
        self.assist_candidate = "0"
        self.assist_candidate_ms = 0
        self.assist_active_ms = 0

    def reset_pid(self):
        self.filtered_velocity_cm_s = self.velocity_cm_s
        self.last_filtered_velocity_cm_s = self.velocity_cm_s
        self.acceleration_cm_s2 = 0.0
        self.target_speed_cm_s = 0.0
        self.hold_bias_deg = 0.0
        self.brake_active = False
        self.positive_brake_blocked = False
        self.assist_cooldown_ms = 0
        self.stable_started_ms = 0
        self.stable_last_position_cm = 0.0
        self.stable_velocity_cm_s = 0.0
        self.stable_last_ms = 0
        self.reset_assist()

    def set_target(self, state, target_x):
        """切换目标时清除旧积分和静摩擦状态，避免折返冲击。"""
        self.state = state
        self.target_x = target_x
        self.reset_pid()

    def assist_candidate_for(self, error_cm):
        if abs(self.filtered_velocity_cm_s) > ASSIST_ARM_SPEED_CM_S:
            return "0"
        if self.state == STATE_TO_POSITIVE and \
                error_cm > PLUS_ASSIST_ARM_ERROR_CM:
            return "+"
        if self.state == STATE_TO_CENTER:
            if error_cm > PLUS_ASSIST_ARM_ERROR_CM:
                return "+"
            if error_cm < -MINUS_ASSIST_ARM_ERROR_CM:
                return "-"
        if self.state == STATE_TO_NEGATIVE:
            if error_cm < -MINUS_ASSIST_ARM_ERROR_CM:
                return "-"
            if error_cm > MINUS_ASSIST_ARM_ERROR_CM:
                return "+R"
        return "0"

    def apply_stall_assist(self, error_cm, dt_ms):
        """仅在持续低速且离目标较远时克服静摩擦。"""
        if self.assist_cooldown_ms > 0:
            self.assist_cooldown_ms = max(
                0, self.assist_cooldown_ms - dt_ms)

        assist_timed_out = False
        if self.assist_mode != "0":
            self.assist_active_ms += dt_ms
            assist_max_active_ms = (
                PLUS_ASSIST_MAX_ACTIVE_MS
                if self.assist_mode == "+"
                else OTHER_ASSIST_MAX_ACTIVE_MS)
            assist_timed_out = (
                self.assist_active_ms >= assist_max_active_ms)

        if self.assist_mode == "+":
            release = (self.state not in (STATE_TO_POSITIVE,
                                          STATE_TO_CENTER) or
                       error_cm <= PLUS_ASSIST_RELEASE_ERROR_CM or
                       self.filtered_velocity_cm_s >=
                       PLUS_ASSIST_RELEASE_SPEED_CM_S or
                       assist_timed_out)
        elif self.assist_mode == "-":
            release = (self.state not in (STATE_TO_NEGATIVE, STATE_DONE,
                                          STATE_TO_CENTER) or
                       error_cm >= -MINUS_ASSIST_RELEASE_ERROR_CM or
                       self.filtered_velocity_cm_s <= -ASSIST_RELEASE_SPEED_CM_S or
                       assist_timed_out)
        elif self.assist_mode == "+R":
            release = (self.state not in (STATE_TO_NEGATIVE, STATE_DONE) or
                       error_cm <= MINUS_ASSIST_RELEASE_ERROR_CM or
                       self.filtered_velocity_cm_s >=
                       MINUS_RETURN_ASSIST_RELEASE_SPEED_CM_S or
                       assist_timed_out)
        else:
            release = False

        if self.assist_mode != "0" and release:
            self.reset_assist()
            if assist_timed_out:
                self.assist_cooldown_ms = ASSIST_RETRY_COOLDOWN_MS

        if self.assist_mode == "0" and self.assist_cooldown_ms <= 0:
            candidate = self.assist_candidate_for(error_cm)
            if candidate == "0":
                self.assist_candidate = "0"
                self.assist_candidate_ms = 0
            elif candidate != self.assist_candidate:
                self.assist_candidate = candidate
                self.assist_candidate_ms = 0
            else:
                self.assist_candidate_ms += dt_ms
                if self.assist_candidate_ms >= ASSIST_ARM_TIME_MS:
                    self.assist_mode = candidate
                    self.assist_active_ms = 0
                    self.assist_candidate = "0"
                    self.assist_candidate_ms = 0
        elif self.assist_mode == "0":
            self.assist_candidate = "0"
            self.assist_candidate_ms = 0

        if self.assist_mode == "+":
            self.theta_target_deg = max(
                self.theta_target_deg, PLUS_ASSIST_MIN_ANGLE_DEG)
        elif self.assist_mode == "-":
            self.theta_target_deg = min(
                self.theta_target_deg, -MINUS_ASSIST_MIN_ANGLE_DEG)
        elif self.assist_mode == "+R":
            self.theta_target_deg = max(
                self.theta_target_deg, MINUS_RETURN_ASSIST_MIN_ANGLE_DEG)

    def pid_output(self, dt_ms, hold=False):
        """位置外环生成目标球速，球速环生成管道目标角度。"""
        dt_s = max(dt_ms / 1000.0, 0.005)
        target_cm = self.pixel_to_cm(self.target_x)
        error_cm = target_cm - self.position_cm

        vel_alpha = dt_alpha(dt_s, VELOCITY_FILTER_TAU_S)
        self.filtered_velocity_cm_s = (
            vel_alpha * self.velocity_cm_s
            + (1.0 - vel_alpha) * self.filtered_velocity_cm_s)

        raw_acceleration = clamp(
            (self.filtered_velocity_cm_s
             - self.last_filtered_velocity_cm_s) / dt_s,
            -ACCEL_ESTIMATE_LIMIT_CM_S2,
            ACCEL_ESTIMATE_LIMIT_CM_S2)
        acc_alpha = dt_alpha(dt_s, ACCEL_FILTER_TAU_S)
        self.acceleration_cm_s2 = (
            acc_alpha * raw_acceleration
            + (1.0 - acc_alpha) * self.acceleration_cm_s2)
        self.last_filtered_velocity_cm_s = self.filtered_velocity_cm_s

        speed_limit = (POSITION_HOLD_MAX_SPEED_CM_S if hold
                       else POSITION_MAX_SPEED_CM_S)
        self.target_speed_cm_s = clamp(
            POSITION_SPEED_KP_PER_S * error_cm,
            -speed_limit, speed_limit)

        if (self.assist_mode == "0"
                and abs(error_cm) <= HOLD_BIAS_LEARN_ZONE_CM
                and abs(self.filtered_velocity_cm_s)
                <= HOLD_BIAS_LEARN_SPEED_CM_S):
            self.hold_bias_deg = clamp(
                self.hold_bias_deg
                + HOLD_BIAS_KI_DEG_PER_CM_S * error_cm * dt_s,
                -HOLD_BIAS_LIMIT_DEG,
                HOLD_BIAS_LIMIT_DEG)
        elif abs(error_cm) > FINAL_APPROACH_ZONE_CM:
            self.hold_bias_deg *= math.exp(-dt_s / HOLD_BIAS_DECAY_TAU_S)

        friction_feedforward_deg = (
            ROLLING_FRICTION_FF_DEG * self.target_speed_cm_s
            / (abs(self.target_speed_cm_s)
               + ROLLING_FRICTION_SPEED_SCALE_CM_S))
        self.theta_target_deg = (
            VELOCITY_KP_DEG_PER_CM_S
            * (self.target_speed_cm_s - self.filtered_velocity_cm_s)
            - ACCEL_DAMPING_DEG_PER_CM_S2 * self.acceleration_cm_s2
            + friction_feedforward_deg
            + self.hold_bias_deg)

        if hold or abs(error_cm) <= FINAL_APPROACH_ZONE_CM:
            angle_min = -FINAL_APPROACH_ANGLE_LIMIT_DEG
            angle_max = FINAL_APPROACH_ANGLE_LIMIT_DEG
        else:
            angle_min = PID_ANGLE_MIN_DEG
            angle_max = PID_ANGLE_MAX_DEG
        self.theta_target_deg = clamp(
            self.theta_target_deg, angle_min, angle_max)
        self.positive_brake_blocked = (
            not hold
            and self.state == STATE_TO_POSITIVE
            and error_cm > PLUS_BRAKE_ENABLE_ERROR_CM
            and self.theta_target_deg < 0.0)
        if self.positive_brake_blocked:
            self.theta_target_deg = 0.0
        if hold:
            self.reset_assist()
        else:
            self.apply_stall_assist(error_cm, dt_ms)
        if abs(self.theta_target_deg) < PID_ANGLE_DEADBAND_DEG:
            self.theta_target_deg = 0.0

        self.brake_active = (
            not hold
            and self.theta_deg * self.theta_target_deg < 0.0)
        if hold:
            angle_rate = FINAL_HOLD_ANGLE_RATE_LIMIT_DEG_S
        elif self.brake_active or self.positive_brake_blocked:
            angle_rate = PID_BRAKE_ANGLE_RATE_LIMIT_DEG_S
        else:
            angle_rate = PID_ANGLE_RATE_LIMIT_DEG_S
        max_angle_step = angle_rate * dt_s
        self.theta_deg += clamp(self.theta_target_deg - self.theta_deg,
                                -max_angle_step, max_angle_step)
        output = int(round(BUILTIN_MOTOR_SIGN * self.theta_deg
                           * MOTOR_PULSES_PER_DEG))
        self.output_position = int(clamp(output, -MAX_PULSE, MAX_PULSE))
        return MOTOR_MID_POSITION + self.output_position

    def update_measurement(self, ball_x, measurement_valid, now_ms):
        if measurement_valid:
            self.ball_x = ball_x
            self.position_cm, self.velocity_cm_s = self.observer.update(
                self.pixel_to_cm(ball_x), now_ms)
            if (self.task_id == TASK_STATIC_SWING
                    and self.state in (STATE_TO_POSITIVE,
                                       STATE_TO_NEGATIVE)
                    and self.position_cm > self.positive_peak_cm):
                self.positive_peak_cm = self.position_cm
            if self.state == STATE_TO_CENTER:
                raw_position_cm = self.pixel_to_cm(ball_x)
                target_cm = self.pixel_to_cm(self.target_x)
                self.hold_current_error_cm = abs(
                    raw_position_cm - target_cm)
                if self.hold_current_error_cm > self.hold_max_error_cm:
                    self.hold_max_error_cm = self.hold_current_error_cm
                if self.hold_current_error_cm > COMPETITION_MAX_ERROR_CM:
                    self.hold_violation_count += 1
        else:
            self.position_cm, self.velocity_cm_s = self.observer.predict(now_ms)
            self.ball_x = self.cm_to_control_x(self.position_cm)

    def update_stable_velocity(self, position_cm, now_ms):
        """用完成判定的位置源独立估速，避免原始圆心速度尖峰或滞后。"""
        if self.stable_last_ms == 0:
            self.stable_last_position_cm = position_cm
            self.stable_velocity_cm_s = 0.0
            self.stable_last_ms = now_ms
            return
        dt_ms = clamp(now_ms - self.stable_last_ms, 5, 200)
        dt_s = dt_ms / 1000.0
        measured_velocity = (
            (position_cm - self.stable_last_position_cm) / dt_s)
        alpha = dt_alpha(dt_s, STABLE_SPEED_FILTER_TAU_S)
        self.stable_velocity_cm_s = (
            alpha * measured_velocity
            + (1.0 - alpha) * self.stable_velocity_cm_s)
        self.stable_last_position_cm = position_cm
        self.stable_last_ms = now_ms

    def level_after_loss(self, dt_ms):
        max_step = max(1, int(round(
            LOST_LEVEL_RATE_COUNTS_S * dt_ms / 1000.0)))
        if self.output_position > 0:
            self.output_position = max(0, self.output_position - max_step)
        else:
            self.output_position = min(0, self.output_position + max_step)
        self.theta_deg = self.output_position / (
            BUILTIN_MOTOR_SIGN * MOTOR_PULSES_PER_DEG)
        self.theta_target_deg = 0.0
        return MOTOR_MID_POSITION + self.output_position

    def update(self, ball_x, measurement_valid, now_ms,
               measurement_held=False, stable_ball_x=None):
        """执行闭环；超过当前任务时限只上报超时，不撤销闭环控制。"""
        if self.is_active():
            self.elapsed_ms = max(0, now_ms - self.start_ms)
            if (self.time_limit_ms > 0
                    and self.elapsed_ms > self.time_limit_ms):
                self.deadline_missed = True

        self.ball_valid = measurement_valid or measurement_held
        self.update_measurement(ball_x, measurement_valid, now_ms)
        if self.state == STATE_CAR_ONLY:
            return None
        if self.state == STATE_CAPTURE_TARGET:
            if measurement_valid:
                capture_x = (stable_ball_x
                             if stable_ball_x is not None else ball_x)
                self.capture_samples_cm.append(self.pixel_to_cm(capture_x))
                if len(self.capture_samples_cm) > TARGET_CAPTURE_SAMPLES:
                    self.capture_samples_cm.pop(0)
                if self.try_lock_captured_target():
                    self.ball_valid = True
            if self.state == STATE_CAPTURE_TARGET:
                if self.elapsed_ms >= TARGET_CAPTURE_TIMEOUT_MS:
                    ordered = sorted(self.capture_samples_cm)
                    if len(ordered) >= 2:
                        self.capture_span_cm = ordered[-1] - ordered[0]
                    self.state = STATE_ERROR
                    print("TASK6_TARGET_LOCK_FAILED,SAMPLES:%d,SPANCM:%.2f" % (
                        len(self.capture_samples_cm),
                        self.capture_span_cm,
                    ))
                    return MOTOR_MID_POSITION
                return None

        if self.state not in (STATE_TO_CENTER, STATE_TO_POSITIVE,
                              STATE_TO_NEGATIVE, STATE_DONE):
            return None

        if measurement_valid:
            if self.lost_returning:
                self.lost_returning = False
                self.reset_pid()
        elif self.observer.age_ms(now_ms) > BALL_LOST_STOP_MS:
            self.lost_returning = True
            self.hold_bias_deg = 0.0
            self.reset_assist()
            dt_ms = now_ms - self.last_control_ms
            if dt_ms < CONTROL_INTERVAL_MS:
                return None
            self.last_control_ms = now_ms
            return self.level_after_loss(min(dt_ms, MAX_CONTROL_DT_MS))
        else:
            # 60Hz 下短漏检（<120ms，约 1~6 帧）保持当前倾角不猛回中
            return None

        if (self.state == STATE_TO_POSITIVE and
                self.position_cm >= MOVE_DISTANCE_CM - PLUS_SWITCH_ERROR_CM):
            self.set_target(STATE_TO_NEGATIVE, NEGATIVE_TARGET_X)

        if self.state == STATE_TO_NEGATIVE:
            if stable_ball_x is None:
                stable_ball_x = ball_x
            stable_position_cm = self.pixel_to_cm(stable_ball_x)
            self.update_stable_velocity(stable_position_cm, now_ms)
            final_inside = (
                abs(stable_position_cm + MOVE_DISTANCE_CM) <= FINAL_ERROR_CM
                and abs(self.stable_velocity_cm_s)
                <= FINAL_STABLE_SPEED_CM_S
                and self.assist_mode == "0"
                and self.assist_candidate == "0"
                and abs(self.theta_deg) <= FINAL_STABLE_ANGLE_DEG)
            if final_inside:
                if self.stable_started_ms == 0:
                    self.stable_started_ms = now_ms
                elif (now_ms - self.stable_started_ms) >= FINAL_STABLE_MS:
                    self.state = STATE_DONE
                    self.done_ms = now_ms
                    self.reset_assist()
            else:
                self.stable_started_ms = 0

        dt_ms = now_ms - self.last_control_ms
        if dt_ms < CONTROL_INTERVAL_MS:
            return None
        self.last_control_ms = now_ms
        return self.pid_output(min(dt_ms, MAX_CONTROL_DT_MS),
                               self.state == STATE_DONE)


# ============================================================
# 7. OpenCV 高速霍夫圆 + 径向边缘验证 + 金属外观评分 + 局部跟踪
# ============================================================
class BallMeasurement:
    """同时保存 640 像素识别坐标和 800 像素控制坐标。"""

    def __init__(self, valid=False, image_x=-1.0, image_y=-1.0,
                 radius=-1.0, held=False, raw_image_x=-1.0,
                 score=0.0, radial_ratio=0.0, side_edge=0.0, metal=0.0):
        self.valid = valid
        self.image_x = image_x
        self.image_y = image_y
        self.radius = radius
        self.held = held
        self.raw_image_x = raw_image_x
        self.score = score
        self.radial_ratio = radial_ratio
        self.side_edge = side_edge
        self.metal = metal

    @property
    def control_x(self):
        if self.image_x < 0.0:
            return float(CENTER_X)
        return self.image_x * CONTROL_COORD_WIDTH / IMG_W

    @property
    def control_raw_x(self):
        if self.raw_image_x < 0.0:
            return self.control_x
        return self.raw_image_x * CONTROL_COORD_WIDTH / IMG_W


def control_to_image_x(control_x):
    return int(control_x * IMG_W / CONTROL_COORD_WIDTH + 0.5)


# 预计算 16 方向单位圆向量（供径向边缘验证快速查表，含左右弧索引抑制水平管壁误检）
_ANGLES_16 = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
_COS_16 = np.cos(_ANGLES_16)
_SIN_16 = np.sin(_ANGLES_16)
# 索引 0, 1, 7, 8, 9, 15 对应左右两侧 ±22.5° 弧段（垂直于水平管道壁，钢球必有明显边）
_SIDE_ARC_MASK = np.array([
    True, True, False, False, False, False, False, True,
    True, True, False, False, False, False, False, True,
], dtype=bool)
_METAL_OFFSETS = np.array([
    (0, 0), (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (1, -1), (-1, 1), (1, 1),
], dtype=np.int32)


class BallVision:
    """MaixCAM2 高速钢球检测器（零拷贝 NumPy + OpenCV Hough + 径向/金属双验）。"""

    def __init__(self):
        self.filtered_x = -1.0
        self.filtered_y = -1.0
        self.filtered_radius = -1.0
        self.lost_frames = LOST_LIMIT

    @staticmethod
    def centre_in_ball_roi(cx, cy):
        left, top, width, height = BALL_ROI
        return (left <= cx <= left + width - 1 and
                top <= cy <= top + height - 1)

    @staticmethod
    def metal_appearance_score(rgb_arr, cx, cy, radius):
        """向量化计算中性高光与局部明暗反差，抑制管壁和纯色阴影误检。"""
        h, w = rgb_arr.shape[:2]
        step = max(1, int(radius // 3))
        xs = np.clip(int(round(cx)) + _METAL_OFFSETS[:, 0] * step, 0, w - 1)
        ys = np.clip(int(round(cy)) + _METAL_OFFSETS[:, 1] * step, 0, h - 1)
        samples = rgb_arr[ys, xs].astype(np.int16)  # shape (9, 3), RGB
        low_ch = samples.min(axis=1)
        high_ch = samples.max(axis=1)
        brightness = samples.sum(axis=1) // 3
        neutral = low_ch - (high_ch - low_ch) // 2
        return float(int(neutral.max()) + int(brightness.max()) - int(brightness.min()))

    @staticmethod
    def radial_edge_metrics(gray_roi, rx, ry, radius):
        """验证候选圆周的径向亮度跃变，特别是水平管壁不存在的左右弧边缘。"""
        rh, rw = gray_roi.shape
        r_in = max(1.0, radius - 1.5)
        r_out = radius + 1.5
        xin = np.clip(np.rint(rx + r_in * _COS_16).astype(np.int32), 0, rw - 1)
        yin = np.clip(np.rint(ry + r_in * _SIN_16).astype(np.int32), 0, rh - 1)
        xout = np.clip(np.rint(rx + r_out * _COS_16).astype(np.int32), 0, rw - 1)
        yout = np.clip(np.rint(ry + r_out * _SIN_16).astype(np.int32), 0, rh - 1)

        val_in = gray_roi[yin, xin].astype(np.float32)
        val_out = gray_roi[yout, xout].astype(np.float32)
        diff = np.abs(val_out - val_in)
        mean_edge = float(diff.mean())
        support_ratio = float((diff >= 12.0).mean())
        side_edge = float(diff[_SIDE_ARC_MASK].mean())
        return mean_edge, support_ratio, side_edge

    def tracking_search_roi(self):
        roi_left, roi_top, roi_w, roi_h = CIRCLE_ROI
        roi_right = roi_left + roi_w
        if self.filtered_x < 0.0 or self.lost_frames >= TRACK_SEARCH_EXPAND_LIMIT:
            return (roi_left, roi_top, roi_w, roi_h)
        half_width = (TRACK_SEARCH_HALF_WIDTH +
                      self.lost_frames * TRACK_SEARCH_EXPAND_PX)
        search_left = max(roi_left, int(self.filtered_x) - half_width)
        search_right = min(roi_right, int(self.filtered_x) + half_width)
        return (search_left, roi_top, max(16, search_right - search_left), roi_h)

    @staticmethod
    def find_candidates(blur_roi, accum_threshold):
        circles = cv2.HoughCircles(
            blur_roi,
            cv2.HOUGH_GRADIENT,
            dp=HOUGH_DP,
            minDist=max(8, RADIUS_MIN * 2),
            param1=HOUGH_CANNY_HIGH,
            param2=accum_threshold,
            minRadius=RADIUS_MIN,
            maxRadius=RADIUS_MAX,
        )
        if circles is None:
            return ()
        return circles[0]

    def select_circle(self, rgb_arr, gray_roi, roi_x0, roi_y0, circles):
        best = None
        best_score = -1e9
        best_meta = (0.0, 0.0, 0.0, 0.0)
        locked = (self.filtered_x >= 0.0 and
                  self.lost_frames < REACQUIRE_AFTER_LOST)

        for rx, ry, r in circles:
            rx = float(rx)
            ry = float(ry)
            r = float(r)
            cx = roi_x0 + rx
            cy = roi_y0 + ry
            y_error = abs(cy - EXPECTED_Y)
            if y_error > MAX_Y_ERROR or not self.centre_in_ball_roi(cx, cy):
                continue
            track_distance = (abs(cx - self.filtered_x)
                              if self.filtered_x >= 0.0 else 0.0)
            if locked and track_distance > TRACK_LOCK_WINDOW_X:
                continue

            mean_edge, support_ratio, side_edge = self.radial_edge_metrics(
                gray_roi, rx, ry, r)
            if support_ratio < MIN_RADIAL_SUPPORT_RATIO:
                continue
            if side_edge < MIN_SIDE_EDGE_STRENGTH:
                continue

            metal = self.metal_appearance_score(rgb_arr, cx, cy, r)
            score = (
                mean_edge * RADIAL_SCORE_WEIGHT
                + side_edge * SIDE_EDGE_WEIGHT
                + metal * METAL_SCORE_WEIGHT
                - y_error * Y_ERROR_WEIGHT
                - abs(r - EXPECTED_RADIUS) * RADIUS_ERROR_WEIGHT
            )
            if locked:
                score -= track_distance * TRACK_X_WEIGHT
            if best is None or score > best_score:
                best = (cx, cy, r)
                best_score = score
                best_meta = (score, support_ratio, side_edge, metal)
        return best, best_meta

    def filter_measurement(self, raw_x, raw_y, raw_radius):
        reacquired = (self.filtered_x < 0.0 or
                      self.lost_frames > SHORT_MISS_HOLD_FRAMES)
        if reacquired:
            self.filtered_x = raw_x
            self.filtered_y = raw_y
            self.filtered_radius = raw_radius
        else:
            delta = abs(raw_x - self.filtered_x)
            if delta > POSITION_DEADBAND_PX:
                alpha = (POSITION_ALPHA_FAST
                         if delta >= FAST_FOLLOW_DELTA_PX
                         else POSITION_ALPHA_SLOW)
                self.filtered_x = (alpha * raw_x +
                                   (1.0 - alpha) * self.filtered_x)
            self.filtered_y = (SHAPE_ALPHA * raw_y +
                               (1.0 - SHAPE_ALPHA) * self.filtered_y)
            self.filtered_radius = (SHAPE_ALPHA * raw_radius +
                                    (1.0 - SHAPE_ALPHA) *
                                    self.filtered_radius)
        self.lost_frames = 0

    def detect_rgb(self, rgb_arr):
        """在零拷贝 RGB NumPy 数组上执行双阈值霍夫圆与金属/径向联合校验。"""
        h, w = rgb_arr.shape[:2]
        sx, sy, sw, sh = self.tracking_search_roi()
        x0 = max(0, min(w - 1, sx))
        y0 = max(0, min(h - 1, sy))
        x1 = max(x0 + 1, min(w, sx + sw))
        y1 = max(y0 + 1, min(h, sy + sh))

        roi_rgb = rgb_arr[y0:y1, x0:x1]
        gray_roi = cv2.cvtColor(roi_rgb, cv2.COLOR_RGB2GRAY)
        if HOUGH_BLUR_KSIZE >= 3:
            blur_roi = cv2.GaussianBlur(
                gray_roi, (HOUGH_BLUR_KSIZE, HOUGH_BLUR_KSIZE), 0.8)
        else:
            blur_roi = gray_roi

        circles = self.find_candidates(blur_roi, HOUGH_ACCUM_THRESH)
        selected, meta = (
            self.select_circle(rgb_arr, gray_roi, x0, y0, circles)
            if len(circles) > 0 else (None, (0.0, 0.0, 0.0, 0.0))
        )
        if selected is None:
            circles = self.find_candidates(blur_roi, HOUGH_ACCUM_RECOVERY)
            selected, meta = (
                self.select_circle(rgb_arr, gray_roi, x0, y0, circles)
                if len(circles) > 0 else (None, (0.0, 0.0, 0.0, 0.0))
            )

        if selected is not None:
            raw_x, raw_y, raw_r = selected
            self.filter_measurement(raw_x, raw_y, raw_r)
            return BallMeasurement(
                True, self.filtered_x, self.filtered_y, self.filtered_radius,
                False, raw_x, meta[0], meta[1], meta[2], meta[3])

        self.lost_frames = min(LOST_LIMIT, self.lost_frames + 1)
        held = (self.filtered_x >= 0.0 and
                self.lost_frames <= SHORT_MISS_HOLD_FRAMES)
        return BallMeasurement(
            False, self.filtered_x, self.filtered_y, self.filtered_radius,
            held)

    def detect(self, maix_img):
        """从 maix.image.Image 零拷贝获取 RGB 视图并识别钢球。"""
        rgb_arr = image.image2cv(maix_img, ensure_bgr=False, copy=False)
        return self.detect_rgb(rgb_arr)


# ============================================================
# 8. MaixCAM2 硬件初始化、命令处理与主循环
# ============================================================
def init_uarts():
    """配置 MaixCAM2 pinmap 并打开两路独立硬件串口。"""
    for pin_name, func_name in MOTOR_UART_PINS.items():
        err.check_raise(
            pinmap.set_pin_function(pin_name, func_name),
            "Failed to map motor pin %s -> %s" % (pin_name, func_name),
        )
    for pin_name, func_name in HOST_UART_PINS.items():
        err.check_raise(
            pinmap.set_pin_function(pin_name, func_name),
            "Failed to map host pin %s -> %s" % (pin_name, func_name),
        )
    motor_uart = uart.UART(MOTOR_UART_DEV, MOTOR_UART_BAUD)
    host_uart = uart.UART(HOST_UART_DEV, HOST_UART_BAUD)
    return motor_uart, host_uart


def init_camera():
    """初始化 MaixCAM2 摄像头到 640x480@60fps，并按需锁死曝光防止拖影。"""
    cam = camera.Camera(IMG_W, IMG_H, image.Format.FMT_RGB888, fps=CAMERA_FPS)
    cam.hmirror(1 if SENSOR_HMIRROR else 0)
    cam.vflip(1 if SENSOR_VFLIP else 0)
    # 预热几帧让 ISP 稳定后再写入手动曝光/增益，避免被初始化流程覆盖
    for _ in range(5):
        cam.read()
    if MANUAL_EXPOSURE_US > 0:
        cam.exposure(MANUAL_EXPOSURE_US)
    if MANUAL_GAIN > 0:
        cam.gain(MANUAL_GAIN)
    return cam


def process_host_commands(host_uart, receiver, controller, motor, ball_x,
                          ball_valid, now_ms):
    """仅接受 MSPM0 的任务2至6启动帧和STOP帧（逻辑与 K230 完全一致）。"""
    raw_data = host_uart.read()
    if not raw_data:
        return False
    state_changed = False
    for frame in receiver.feed(raw_data):
        if frame[2] == TYPE_START_TASK:
            task_id = frame[3]
            if task_id not in SUPPORTED_TASKS:
                print("TASK_START_REJECTED,REASON:unsupported,TASK:%d" %
                      task_id)
                state_changed = True
                continue
            if controller.is_active():
                if controller.task_id == task_id:
                    if task_id == TASK_ARBITRARY_LAP:
                        continue
                    print("TASK_START_REPEAT,TASK:%d" % task_id)
                else:
                    print("TASK_START_REJECTED,REASON:busy,ACTIVE:%d,REQ:%d" %
                          (controller.task_id, task_id))
                state_changed = True
                continue
            done_guard_elapsed = (
                controller.state != STATE_DONE or
                (now_ms - controller.done_ms) >= DONE_RESTART_GUARD_MS)
            if not done_guard_elapsed:
                print("TASK_START_REJECTED,REASON:done_guard,TASK:%d" %
                      task_id)
            elif task_id != TASK_CAR_LAP and not ball_valid:
                print("TASK_START_REJECTED,REASON:ball_invalid,TASK:%d" %
                      task_id)
            else:
                if task_id == TASK_CAR_LAP:
                    motor.stop()
                    start_now_ms = now_ms
                else:
                    motor.prepare_balance()
                    start_now_ms = monotonic_ms() if HAS_MAIX else now_ms
                controller.start_task(
                    task_id, start_now_ms, ball_x, ball_valid)
                print("TASK_START_ACCEPTED,TASK:%d,LIMIT_MS:%d" % (
                    task_id, controller.time_limit_ms))
            state_changed = True
        elif frame[2] == TYPE_STOP:
            if controller.state in (STATE_IDLE, STATE_ABORTED):
                state_changed = True
                continue
            if controller.is_active():
                controller.elapsed_ms = max(0, now_ms - controller.start_ms)
            if controller.task_id == TASK_CAR_LAP:
                print("TASK2_STOP,ELAPSED_MS:%d,WITHIN_20S:%d" % (
                    controller.elapsed_ms,
                    1 if controller.elapsed_ms <= TASK2_TIME_LIMIT_MS else 0,
                ))
            elif controller.task_id in (TASK_CENTER_TO_B,
                                        TASK_CENTER_LAP,
                                        TASK_ARBITRARY_LAP):
                target_ready = (controller.task_id != TASK_ARBITRARY_LAP
                                or controller.target_locked)
                task_pass = (
                    target_ready
                    and controller.elapsed_ms <= controller.time_limit_ms
                    and controller.hold_max_error_cm
                    <= COMPETITION_MAX_ERROR_CM)
                print("TASK%d_STOP,ELAPSED_MS:%d,TARGETCM:%.2f,"
                      "MAXERR:%.2f,PASS:%d" % (
                          controller.task_id,
                          controller.elapsed_ms,
                          controller.pixel_to_cm(controller.target_x),
                          controller.hold_max_error_cm,
                          1 if task_pass else 0,
                      ))
            elif controller.task_id == TASK_STATIC_SWING:
                print("TASK3_STOP,ELAPSED_MS:%d,STATE:%d" % (
                    controller.elapsed_ms, controller.state))
            stopped_task_id = controller.task_id
            controller.abort()
            if stopped_task_id == TASK_ARBITRARY_LAP:
                motor.move_absolute(MOTOR_MID_POSITION)
            else:
                motor.stop()
            state_changed = True
    return state_changed


def send_status(host_uart, controller):
    """以 0.1 cm、0.1 s 为单位向 MSPM0 上报状态。"""
    position = controller.position_x10_cm() + 128
    elapsed_ds = min(255, controller.elapsed_ms // 100)
    host_uart.write(make_frame(TYPE_STATUS, controller.status_state(),
                               1 if controller.ball_valid else 0,
                               position, elapsed_ds))


def state_text(controller):
    names = {
        STATE_IDLE: "IDLE", STATE_CAPTURE_TARGET: "CAPTURE TARGET",
        STATE_CAR_ONLY: "CAR ONLY",
        STATE_TO_CENTER: "HOLD TARGET",
        STATE_TO_POSITIVE: "TO +5CM", STATE_TO_NEGATIVE: "TO -5CM",
        STATE_DONE: "DONE -5CM", STATE_BALL_LOST: "BALL LOST",
        STATE_TIMEOUT: "TIMEOUT", STATE_ABORTED: "ABORTED",
        STATE_ERROR: "ERROR",
    }
    return names.get(controller.status_state(), "UNKNOWN")


def print_tuning_status(controller, measurement_valid, fps, vis_ms):
    """按当前任务输出计时、往返或保持闭环状态（附加 FPS/VIS_MS 便于现场监控）。"""
    if controller.state == STATE_CAR_ONLY:
        print("TASK2_RUN,ELAPSED_MS:%d,WITHIN_20S:%d,FPS:%.1f" % (
            controller.elapsed_ms,
            1 if controller.elapsed_ms <= TASK2_TIME_LIMIT_MS else 0,
            fps,
        ))
        return
    if controller.state == STATE_CAPTURE_TARGET:
        print("TASK6_CAPTURE,ELAPSED_MS:%d,VALID:%d,SAMPLES:%d,"
              "SPANCM:%.2f,FPS:%.1f" % (
                  controller.elapsed_ms,
                  1 if measurement_valid else 0,
                  len(controller.capture_samples_cm),
                  controller.capture_span_cm,
                  fps,
              ))
        return
    target_cm = controller.pixel_to_cm(controller.target_x)
    error_cm = target_cm - controller.position_cm
    if controller.task_id == TASK_STATIC_SWING:
        positive_error_cm = abs(
            controller.positive_peak_cm - MOVE_DISTANCE_CM)
        print(
            "TASK3_TUNE,STATE:%d,ELAPSED_MS:%d,VALID:%d,"
            "XCM:%.2f,VCM:%.2f,PXMAX:%.2f,PERR:%.2f,POK:%d,"
            "TARGETCM:%.2f,ERR:%.2f,VREF:%.2f,SXCM:%.2f,SVCM:%.2f,"
            "ACC:%.2f,THETA_CMD:%.2f,THETA:%.2f,OUT:%d,ASSIST:%s,"
            "AMS:%d,CDMS:%d,BRAKE:%d,PBG:%d,BIAS:%.2f,FPS:%.1f,VISMS:%.1f"
            % (
                controller.state,
                controller.elapsed_ms,
                1 if measurement_valid else 0,
                controller.position_cm,
                controller.filtered_velocity_cm_s,
                controller.positive_peak_cm,
                positive_error_cm,
                1 if positive_error_cm <= COMPETITION_MAX_ERROR_CM else 0,
                target_cm,
                error_cm,
                controller.target_speed_cm_s,
                controller.stable_last_position_cm,
                controller.stable_velocity_cm_s,
                controller.acceleration_cm_s2,
                controller.theta_target_deg,
                controller.theta_deg,
                controller.output_position,
                controller.assist_mode,
                controller.assist_active_ms,
                controller.assist_cooldown_ms,
                1 if controller.brake_active else 0,
                1 if controller.positive_brake_blocked else 0,
                controller.hold_bias_deg,
                fps,
                vis_ms,
            )
        )
        return
    print(
        "TASK%d_HOLD,STATE:%d,ELAPSED_MS:%d,VALID:%d,XCM:%.2f,VCM:%.2f,"
        "TARGETCM:%.2f,ERR:%.2f,MAXERR:%.2f,BALLPASS:%d,"
        "VREF:%.2f,ACC:%.2f,"
        "THETA_CMD:%.2f,THETA:%.2f,OUT:%d,ASSIST:%s,AMS:%d,CDMS:%d,"
        "BRAKE:%d,PBG:%d,BIAS:%.2f,FPS:%.1f,VISMS:%.1f"
        % (
            controller.task_id,
            controller.state,
            controller.elapsed_ms,
            1 if measurement_valid else 0,
            controller.position_cm,
            controller.filtered_velocity_cm_s,
            target_cm,
            error_cm,
            controller.hold_max_error_cm,
            1 if controller.hold_max_error_cm
            <= COMPETITION_MAX_ERROR_CM else 0,
            controller.target_speed_cm_s,
            controller.acceleration_cm_s2,
            controller.theta_target_deg,
            controller.theta_deg,
            controller.output_position,
            controller.assist_mode,
            controller.assist_active_ms,
            controller.assist_cooldown_ms,
            1 if controller.brake_active else 0,
            1 if controller.positive_brake_blocked else 0,
            controller.hold_bias_deg,
            fps,
            vis_ms,
        )
    )


def draw_overlay(img, measurement, controller, fps, vis_ms):
    """在 MaixCAM2 640x480 屏幕上绘制识别框、参考线与实时帧率。"""
    c_green = image.Color.from_rgb(0, 255, 0)
    c_yellow = image.Color.from_rgb(255, 255, 0)
    c_red = image.Color.from_rgb(255, 0, 0)
    c_cyan = image.Color.from_rgb(0, 180, 180)
    c_dark_cyan = image.Color.from_rgb(0, 130, 130)
    c_white = image.Color.from_rgb(255, 255, 255)

    rx, ry, rw, rh = BALL_ROI
    img.draw_rect(rx, ry, rw, rh, color=c_green, thickness=2)

    if measurement.valid or measurement.held:
        draw_x = int(measurement.image_x + 0.5)
        draw_y = int(measurement.image_y + 0.5)
        draw_radius = max(2, int(measurement.radius + 0.5))
        ring_color = c_yellow if measurement.valid else c_red
        img.draw_circle(draw_x, draw_y, draw_radius, color=ring_color, thickness=2)
        img.draw_line(draw_x - 6, draw_y, draw_x + 6, draw_y, color=c_red, thickness=2)
        img.draw_line(draw_x, draw_y - 6, draw_x, draw_y + 6, color=c_red, thickness=2)

    center_image_x = control_to_image_x(CENTER_X)
    positive_image_x = control_to_image_x(POSITIVE_TARGET_X)
    negative_image_x = control_to_image_x(NEGATIVE_TARGET_X)
    target_image_x = control_to_image_x(controller.target_x)
    img.draw_line(center_image_x, 0, center_image_x, IMG_H - 1,
                  color=c_cyan, thickness=1)
    img.draw_line(positive_image_x, 0, positive_image_x, IMG_H - 1,
                  color=c_dark_cyan, thickness=1)
    img.draw_line(negative_image_x, 0, negative_image_x, IMG_H - 1,
                  color=c_dark_cyan, thickness=1)
    img.draw_line(target_image_x, 0, target_image_x, IMG_H - 1,
                  color=c_white, thickness=2)

    text = "Q%d %s X:%.1fcm %.1fs | %.0fFPS %.1fms" % (
        controller.task_id, state_text(controller), controller.position_cm,
        controller.elapsed_ms / 1000.0, fps, vis_ms)
    img.draw_string(8, 8, text, color=c_white, scale=1.2, thickness=1)


def run():
    """初始化 MaixCAM2 并通过双串口统一执行赛题2至6。"""
    if not HAS_MAIX:
        raise RuntimeError("maix module not found; please run on MaixCAM2.")

    motor_uart, host_uart = init_uarts()
    motor = EmmV5(motor_uart)
    controller = BallController()
    vision = BallVision()
    receiver = FrameReceiver()

    cam = init_camera()
    disp = display.Display() if ENABLE_DISPLAY else None

    last_status_ms = monotonic_ms()
    last_display_ms = last_status_ms
    last_tuning_report_ms = last_status_ms
    last_fps_ms = last_status_ms
    fps_frames = 0
    current_fps = 0.0
    vis_ms = 0.0
    last_measurement = BallMeasurement()

    send_status(host_uart, controller)
    print("INTEGRATED_UART_READY,PLATFORM:MaixCAM2,TASKS:2,3,4,5,6,ITER:%d" %
          PROGRAM_ITERATION)

    try:
        while not app.need_exit():
            now_ms = monotonic_ms()
            ball_valid = last_measurement.valid
            ball_x = (last_measurement.control_raw_x
                      if ball_valid else CENTER_X)
            if process_host_commands(host_uart, receiver, controller, motor,
                                     ball_x, ball_valid, now_ms):
                send_status(host_uart, controller)
                last_status_ms = now_ms

            img = cam.read()
            if img is None:
                sleep_ms(1)
                now_ms = monotonic_ms()
                output = controller.update(CENTER_X, False, now_ms, False, CENTER_X)
                if output is not None:
                    motor.move_absolute(output)
                if (now_ms - last_status_ms) >= STATUS_INTERVAL_MS:
                    send_status(host_uart, controller)
                    last_status_ms = now_ms
                continue

            t_vis_start = pytime.monotonic_ns()
            measurement = vision.detect(img)
            vis_ms = (pytime.monotonic_ns() - t_vis_start) / 1_000_000.0
            now_ms = monotonic_ms()
            last_measurement = measurement

            fps_frames += 1
            if now_ms - last_fps_ms >= 500:
                current_fps = fps_frames * 1000.0 / max(1, now_ms - last_fps_ms)
                fps_frames = 0
                last_fps_ms = now_ms

            ball_valid = measurement.valid
            ball_x = (measurement.control_raw_x
                      if ball_valid else CENTER_X)

            if process_host_commands(host_uart, receiver, controller, motor,
                                     ball_x, ball_valid, now_ms):
                send_status(host_uart, controller)
                last_status_ms = now_ms

            motor.drain_rx()
            previous_state = controller.state
            output = controller.update(
                ball_x, measurement.valid, now_ms,
                measurement.held, measurement.control_x)

            if (controller.task_id == TASK_STATIC_SWING
                    and controller.state == STATE_DONE
                    and previous_state != STATE_DONE):
                plus_error_cm = abs(
                    controller.positive_peak_cm - MOVE_DISTANCE_CM)
                final_error_cm = abs(
                    controller.stable_last_position_cm + MOVE_DISTANCE_CM)
                within_time = (
                    controller.elapsed_ms <= TASK3_TIME_LIMIT_MS)
                plus_ok = plus_error_cm <= COMPETITION_MAX_ERROR_CM
                final_ok = final_error_cm <= COMPETITION_MAX_ERROR_CM
                print("TASK3_DONE,ELAPSED_MS:%d,XCM:%.2f,VCM:%.2f,"
                      "PLUSMAX:%.2f,PLUSERR:%.2f,PLUSOK:%d,"
                      "FINALERR:%.2f,FINALOK:%d,WITHIN_5S:%d,PASS:%d" % (
                          controller.elapsed_ms,
                          controller.stable_last_position_cm,
                          controller.stable_velocity_cm_s,
                          controller.positive_peak_cm,
                          plus_error_cm,
                          1 if plus_ok else 0,
                          final_error_cm,
                          1 if final_ok else 0,
                          1 if within_time else 0,
                          1 if within_time and plus_ok and final_ok else 0,
                      ))
                send_status(host_uart, controller)
                last_status_ms = now_ms

            if (controller.deadline_missed
                    and not controller.window_reported):
                if controller.task_id == TASK_CAR_LAP:
                    print("TASK2_WINDOW_20S,ELAPSED_MS:%d" %
                          controller.elapsed_ms)
                elif controller.task_id in (TASK_CENTER_TO_B,
                                            TASK_CENTER_LAP,
                                            TASK_ARBITRARY_LAP):
                    print("TASK%d_WINDOW,ELAPSED_MS:%d,LIMIT_MS:%d,"
                          "TARGETCM:%.2f,MAXERR:%.2f,BALLPASS:%d" % (
                              controller.task_id,
                              controller.elapsed_ms,
                              controller.time_limit_ms,
                              controller.pixel_to_cm(controller.target_x),
                              controller.hold_max_error_cm,
                              1 if controller.hold_max_error_cm
                              <= COMPETITION_MAX_ERROR_CM else 0,
                          ))
                controller.window_reported = True
                send_status(host_uart, controller)
                last_status_ms = now_ms

            if output is not None:
                motor.move_absolute(output)

            if ((controller.is_active() or controller.state == STATE_DONE) and
                    (now_ms - last_tuning_report_ms) >=
                    TUNING_REPORT_INTERVAL_MS):
                print_tuning_status(
                    controller, measurement.valid, current_fps, vis_ms)
                last_tuning_report_ms = now_ms

            if (now_ms - last_status_ms) >= STATUS_INTERVAL_MS:
                send_status(host_uart, controller)
                last_status_ms = now_ms

            if (disp is not None and
                    (now_ms - last_display_ms) >= DISPLAY_INTERVAL_MS):
                draw_overlay(img, measurement, controller, current_fps, vis_ms)
                disp.show(img)
                last_display_ms = now_ms
    finally:
        try:
            motor.stop()
        except Exception:
            pass
        for res in (cam, disp, motor_uart, host_uart):
            if res is not None:
                try:
                    res.close()
                except Exception:
                    pass


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("INTEGRATED_STOPPED")
