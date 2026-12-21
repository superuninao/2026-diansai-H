"""MSPM0G3507 + CanMV K230 赛题2至6统一任务程序。"""

import gc
import os
import time

from machine import FPIOA, UART
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor

PROGRAM_ITERATION = 2

# ============================================================
# 1. 摄像头、识别与显示参数
# ============================================================
IMG_W = 640
IMG_H = 480
DISPLAY_W = 800
DISPLAY_H = 480
DISPLAY_X = (DISPLAY_W - IMG_W) // 2
DISPLAY_Y = (DISPLAY_H - IMG_H) // 2
SENSOR_HMIRROR = False
SENSOR_VFLIP = False
MANUAL_EXPOSURE_US = 0

# 参数继承自 02_ball_visual_only.py 的霍夫圆实车识别方案。
BALL_ROI = (16, 212, 616, 56)
CIRCLE_ROI = (8, 208, 632, 64)
EXPECTED_Y = 240
CIRCLE_THRESHOLD = 1200
RECOVERY_CIRCLE_THRESHOLD = 950
RADIUS_MIN = 6
RADIUS_MAX = 12
EXPECTED_RADIUS = 9
MAX_Y_ERROR = 14
RADIUS_ERROR_WEIGHT = 100
Y_ERROR_WEIGHT = 200
METAL_SCORE_WEIGHT = 5
TRACK_X_WEIGHT = 18
TRACK_LOCK_WINDOW_X = 48
REACQUIRE_AFTER_LOST = 3
TRACK_SEARCH_HALF_WIDTH = 70
TRACK_SEARCH_EXPAND_PX = 35
TRACK_SEARCH_EXPAND_LIMIT = 8
POSITION_DEADBAND_PX = 2.85
POSITION_ALPHA_SLOW = 0.23
POSITION_ALPHA_FAST = 0.70
FAST_FOLLOW_DELTA_PX = 8.0
SHAPE_ALPHA = 0.12
SHORT_MISS_HOLD_FRAMES = 12
LOST_LIMIT = 30

# ============================================================
# 2. 赛题几何、PID 与执行器参数
# ============================================================
# 识别坐标映射回原 800 像素控制空间；三点值来自
# 04_ball_state_estimator.py 在当前相机和机械结构上的实测标定。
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
TARGET_CAPTURE_SAMPLES = 9
TARGET_CAPTURE_TRIM = 2
TARGET_CAPTURE_MAX_SPAN_CM = 0.40
# 实机霍夫圆主循环约 200~210 ms/帧，9帧通常约1.9秒。
# 该等待仍计入任务6的30秒总时间。
TARGET_CAPTURE_TIMEOUT_MS = 4000
# 赛题允许目标点最大误差 1 cm；额外 1 像素仅补偿整数坐标量化。
BALL_LOST_STOP_MS = 100
CONTROL_INTERVAL_MS = 20

# 当前机构先使用保守增益，确认方向和机械行程后再逐步提高。
# 要求三复用整合控制.py 的厘米制位置/速度 PID，电机方向沿用当前实机结果。
MOTOR_PULSES_PER_DEG = 6400.0 / 360.0
PID_ANGLE_MIN_DEG = -8.0
PID_ANGLE_MAX_DEG = 12.0
# 定点闭环继承实机验证版本的视觉、标定和远距离破静摩擦策略。
# 位置外环先生成目标球速，球速环再生成管道角度；仅在反向制动时快速回角。
POSITION_SPEED_KP_PER_S = 1.23
POSITION_MAX_SPEED_CM_S = 11.0
POSITION_HOLD_MAX_SPEED_CM_S = 2.0
VELOCITY_KP_DEG_PER_CM_S = 0.65
ACCEL_DAMPING_DEG_PER_CM_S2 = 0.012
ACCEL_FILTER_ALPHA = 0.12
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
PID_VELOCITY_FILTER_ALPHA = 0.30
PLUS_BRAKE_ENABLE_ERROR_CM = 1.4
MAX_PULSE = int(round(max(abs(PID_ANGLE_MIN_DEG),
                          abs(PID_ANGLE_MAX_DEG)) * MOTOR_PULSES_PER_DEG))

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
FINAL_STABLE_SPEED_ALPHA = 0.25
COMPETITION_MAX_ERROR_CM = 1.0
DONE_RESTART_GUARD_MS = 1000
LOST_LEVEL_RATE_COUNTS_S = 100.0

OBSERVER_ALPHA = 0.55
OBSERVER_BETA = 0.08
OBSERVER_MAX_RESIDUAL_CM = 2.5
OBSERVER_MAX_SPEED_CM_S = 35.0
VISION_TIMEOUT_MS = 280

BUILTIN_MOTOR_SIGN = -1
MOTOR_MID_POSITION = 0
MOTOR_SPEED_RPM = 300
MOTOR_MAX_SPEED_RPM = 3000
MOTOR_ACCEL = 250

# ============================================================
# 3. 双串口和通信协议参数
# ============================================================
# UART1 只连接 Emm_V5；UART2 只连接 MSPM0G3507，禁止并线。
MOTOR_UART_TX_PIN = 3
MOTOR_UART_RX_PIN = 4
HOST_UART_TX_PIN = 11
HOST_UART_RX_PIN = 12
# 两路 UART 均使用参考程序已验证的 115200；MSPM0 端使用中断环形缓冲。
MOTOR_UART_BAUD = 115200
HOST_UART_BAUD = 115200
STATUS_INTERVAL_MS = 100
DISPLAY_INTERVAL_MS = 50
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

# MSPM0 和 K230 共用的任务状态编号。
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
# 4. MSPM0 固定八字节帧协议
# ============================================================
# START:  A5 5A 10 task 00 00 00 xor，task 取 2/3/4/5/6。
# STOP:   A5 5A 11 00   00 00 00 xor，由 MSPM0 在到达 B/A 后发送。
# STATUS: A5 5A 20 state valid position elapsed xor；位置单位 0.1 cm，
#         position 带 +128 偏置，elapsed 单位 0.1 s。
# 任务2启动后 state=10；任务3启动后 state=2；任务4/5启动后 state=1。
# 任务6先返回 state=9 采集任意目标，锁定15帧后返回 state=1，MSPM0
# 应在看到 state=1 后再启动底盘，30秒计时仍从 START 时刻算起。
def frame_checksum(frame):
    """异或前七字节，低成本检测串口错位和单字节错误。"""
    value = 0
    for item in frame[:FRAME_SIZE - 1]:
        value ^= item
    return value


def make_frame(frame_type, data0=0, data1=0, data2=0, data3=0):
    """构造主控和视觉端共用的固定长度帧。"""
    frame = bytearray([
        FRAME_HEAD_1, FRAME_HEAD_2, frame_type,
        data0 & 0xFF, data1 & 0xFF, data2 & 0xFF, data3 & 0xFF, 0,
    ])
    frame[7] = frame_checksum(frame)
    return frame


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
            frame = self.buffer[offset:offset + FRAME_SIZE]
            if frame[7] == frame_checksum(frame):
                frames.append(frame)
                offset += FRAME_SIZE
            else:
                offset += 1

        # CanMV 的 bytearray 不支持 del；切片保留半帧或末尾帧头。
        if offset > 0:
            self.buffer = self.buffer[offset:]
        return frames


# ============================================================
# 5. Emm_V5 闭环步进电机驱动
# ============================================================
class EmmV5:
    """封装 Emm_V5 绝对位置协议，不包含视觉和任务判断。"""

    def __init__(self, uart, address=1):
        self.uart = uart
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
        if self.uart.any() > 0:
            self.uart.read()

    def move_absolute(self, position, speed_rpm=MOTOR_SPEED_RPM):
        """仅在绝对目标变化时发送命令，降低步进串口占用率。"""
        position = max(-MAX_PULSE, min(MAX_PULSE, int(position)))
        if position == self.last_position:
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
        time.sleep_ms(5)
        self.enable()
        time.sleep_ms(20)
        self.clear_position()
        time.sleep_ms(20)
        self.move_absolute(0)


# ============================================================
# 6. 钢球级联 PID 和任务状态机
# ============================================================
def clamp(value, low, high):
    """把控制量限制在机构和观察器允许范围内。"""
    if value < low:
        return low
    if value > high:
        return high
    return value


class AlphaBetaObserver:
    """由视觉位置估计连续的小球位置和速度。"""

    def __init__(self):
        self.initialized = False
        self.x_cm = 0.0
        self.v_cm_s = 0.0
        self.last_ms = 0
        self.last_measurement_ms = 0

    def update(self, measurement_cm, now_ms):
        if not self.initialized:
            self.initialized = True
            self.x_cm = measurement_cm
            self.v_cm_s = 0.0
            self.last_ms = now_ms
            self.last_measurement_ms = now_ms
            return self.x_cm, self.v_cm_s

        dt_ms = clamp(time.ticks_diff(now_ms, self.last_ms), 5, 100)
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
        dt_ms = clamp(time.ticks_diff(now_ms, self.last_ms), 5, 100)
        self.x_cm += self.v_cm_s * dt_ms / 1000.0
        self.v_cm_s *= 0.985
        self.last_ms = now_ms
        return self.x_cm, self.v_cm_s

    def age_ms(self, now_ms):
        if not self.initialized:
            return VISION_TIMEOUT_MS + 1
        return time.ticks_diff(now_ms, self.last_measurement_ms)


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
        self.stable_started_ms = None
        self.stable_last_position_cm = 0.0
        self.stable_velocity_cm_s = 0.0
        self.stable_last_ms = None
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
        self.last_control_ms = time.ticks_add(now_ms, -CONTROL_INTERVAL_MS)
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
            if self.position_cm >= MOVE_DISTANCE_CM - PLUS_SWITCH_ERROR_CM:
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
        return True

    def try_lock_captured_target(self):
        if len(self.capture_samples_cm) < TARGET_CAPTURE_SAMPLES:
            return False
        ordered = list(self.capture_samples_cm)
        ordered.sort()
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
        self.stable_started_ms = None
        self.stable_last_position_cm = 0.0
        self.stable_velocity_cm_s = 0.0
        self.stable_last_ms = None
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
            # 中心点和任务6任意目标复用第3问已验证的双向破静摩擦。
            # 方向只由“目标位置 - 当前位置”的误差符号决定。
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
        dt_s = dt_ms / 1000.0
        target_cm = self.pixel_to_cm(self.target_x)
        error_cm = target_cm - self.position_cm
        self.filtered_velocity_cm_s = (
            PID_VELOCITY_FILTER_ALPHA * self.velocity_cm_s
            + (1.0 - PID_VELOCITY_FILTER_ALPHA)
            * self.filtered_velocity_cm_s)

        raw_acceleration = clamp(
            (self.filtered_velocity_cm_s
             - self.last_filtered_velocity_cm_s) / max(dt_s, 0.005),
            -ACCEL_ESTIMATE_LIMIT_CM_S2,
            ACCEL_ESTIMATE_LIMIT_CM_S2)
        self.acceleration_cm_s2 = (
            ACCEL_FILTER_ALPHA * raw_acceleration
            + (1.0 - ACCEL_FILTER_ALPHA) * self.acceleration_cm_s2)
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
            self.hold_bias_deg *= 0.98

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
        if self.stable_last_ms is None:
            self.stable_last_position_cm = position_cm
            self.stable_velocity_cm_s = 0.0
            self.stable_last_ms = now_ms
            return
        dt_ms = clamp(time.ticks_diff(now_ms, self.stable_last_ms), 5, 200)
        measured_velocity = (
            (position_cm - self.stable_last_position_cm)
            * 1000.0 / dt_ms)
        self.stable_velocity_cm_s = (
            FINAL_STABLE_SPEED_ALPHA * measured_velocity
            + (1.0 - FINAL_STABLE_SPEED_ALPHA)
            * self.stable_velocity_cm_s)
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
            self.elapsed_ms = max(0, time.ticks_diff(now_ms, self.start_ms))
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
                    ordered = list(self.capture_samples_cm)
                    ordered.sort()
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
            dt_ms = time.ticks_diff(now_ms, self.last_control_ms)
            if dt_ms < CONTROL_INTERVAL_MS:
                return None
            self.last_control_ms = now_ms
            return self.level_after_loss(min(dt_ms, 100))
        else:
            # 参考控制器在短漏检期间不重复使用旧坐标驱动 PID。
            return None

        if (self.state == STATE_TO_POSITIVE and
                self.position_cm >= MOVE_DISTANCE_CM - PLUS_SWITCH_ERROR_CM):
            self.set_target(STATE_TO_NEGATIVE, NEGATIVE_TARGET_X)

        if self.state == STATE_TO_NEGATIVE:
            # PID 继续使用原始圆心；完成判定单独使用滤波位置避免速度抖动。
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
                if self.stable_started_ms is None:
                    self.stable_started_ms = now_ms
                elif time.ticks_diff(now_ms, self.stable_started_ms) \
                        >= FINAL_STABLE_MS:
                    self.state = STATE_DONE
                    self.done_ms = now_ms
                    self.reset_assist()
            else:
                self.stable_started_ms = None

        dt_ms = time.ticks_diff(now_ms, self.last_control_ms)
        if dt_ms < CONTROL_INTERVAL_MS:
            return None
        self.last_control_ms = now_ms
        return self.pid_output(min(dt_ms, 100), self.state == STATE_DONE)


# ============================================================
# 7. 霍夫圆、金属外观评分和局部跟踪
# ============================================================
class BallMeasurement:
    """同时保存 640 像素识别坐标和 800 像素控制坐标。"""

    def __init__(self, valid=False, image_x=-1.0, image_y=-1.0,
                 radius=-1.0, held=False, raw_image_x=-1.0):
        self.valid = valid
        self.image_x = image_x
        self.image_y = image_y
        self.radius = radius
        self.held = held
        self.raw_image_x = raw_image_x

    @property
    def control_x(self):
        if self.image_x < 0.0:
            return float(CENTER_X)
        return self.image_x * CONTROL_COORD_WIDTH / IMG_W

    @property
    def control_raw_x(self):
        """控制观察器使用真实圆心，显示和跟踪仍使用原有滤波坐标。"""
        if self.raw_image_x < 0.0:
            return self.control_x
        return self.raw_image_x * CONTROL_COORD_WIDTH / IMG_W


def control_to_image_x(control_x):
    """将控制目标转换为 640 像素画面上的辅助线位置。"""
    return int(control_x * IMG_W / CONTROL_COORD_WIDTH + 0.5)


class BallVision:
    """复用 02_ball_visual_only.py 的钢球识别和重捕获策略。"""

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
    def metal_appearance_score(img, cx, cy, radius):
        """利用中性高光和局部明暗反差抑制管壁、阴影误检。"""
        sample_step = max(1, radius // 3)
        offsets = (
            (0, 0), (-sample_step, 0), (sample_step, 0),
            (0, -sample_step), (0, sample_step),
            (-sample_step, -sample_step), (sample_step, -sample_step),
            (-sample_step, sample_step), (sample_step, sample_step),
        )
        best_neutral = 0
        darkest = 255
        brightest = 0
        for dx, dy in offsets:
            red, green, blue = img.get_pixel(cx + dx, cy + dy)
            low_channel = min(red, green, blue)
            high_channel = max(red, green, blue)
            brightness = (red + green + blue) // 3
            neutral = low_channel - (high_channel - low_channel) // 2
            best_neutral = max(best_neutral, neutral)
            darkest = min(darkest, brightness)
            brightest = max(brightest, brightness)
        return best_neutral + brightest - darkest

    def tracking_search_roi(self):
        if self.filtered_x < 0.0:
            return CIRCLE_ROI
        roi_left = CIRCLE_ROI[0]
        roi_right = roi_left + CIRCLE_ROI[2]
        half_width = (TRACK_SEARCH_HALF_WIDTH +
                      min(self.lost_frames, TRACK_SEARCH_EXPAND_LIMIT) *
                      TRACK_SEARCH_EXPAND_PX)
        search_left = max(roi_left, int(self.filtered_x) - half_width)
        search_right = min(roi_right, int(self.filtered_x) + half_width)
        return (search_left, CIRCLE_ROI[1],
                search_right - search_left, CIRCLE_ROI[3])

    @staticmethod
    def find_candidates(img, search_roi, threshold):
        return img.find_circles(
            roi=search_roi, threshold=threshold,
            x_margin=20, y_margin=12, r_margin=10,
            r_min=RADIUS_MIN, r_max=RADIUS_MAX, r_step=1)

    def select_circle(self, img, circles):
        best = None
        best_score = -1000000
        locked = (self.filtered_x >= 0.0 and
                  self.lost_frames < REACQUIRE_AFTER_LOST)
        for circle in circles:
            cx = circle.x()
            cy = circle.y()
            radius = circle.r()
            y_error = abs(cy - EXPECTED_Y)
            if y_error > MAX_Y_ERROR or not self.centre_in_ball_roi(cx, cy):
                continue
            track_distance = (abs(cx - self.filtered_x)
                              if self.filtered_x >= 0.0 else 0.0)
            if locked and track_distance > TRACK_LOCK_WINDOW_X:
                continue
            score = circle.magnitude()
            score -= y_error * Y_ERROR_WEIGHT
            score -= abs(radius - EXPECTED_RADIUS) * RADIUS_ERROR_WEIGHT
            score += self.metal_appearance_score(img, cx, cy, radius) * \
                METAL_SCORE_WEIGHT
            if locked:
                score -= track_distance * TRACK_X_WEIGHT
            if best is None or score > best_score:
                best = circle
                best_score = score
        return best

    def filter_measurement(self, selected):
        raw_x = float(selected.x())
        raw_y = float(selected.y())
        raw_radius = float(selected.r())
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

    def detect(self, img):
        """严格检测失败时降低阈值重捕获，短丢帧仅用于显示保持。"""
        search_roi = self.tracking_search_roi()
        circles = self.find_candidates(img, search_roi, CIRCLE_THRESHOLD)
        selected = self.select_circle(img, circles) if circles else None
        if selected is None:
            circles = self.find_candidates(
                img, search_roi, RECOVERY_CIRCLE_THRESHOLD)
            selected = self.select_circle(img, circles) if circles else None

        if selected is not None:
            raw_image_x = float(selected.x())
            self.filter_measurement(selected)
            return BallMeasurement(True, self.filtered_x, self.filtered_y,
                                   self.filtered_radius, False, raw_image_x)

        self.lost_frames = min(LOST_LIMIT, self.lost_frames + 1)
        held = (self.filtered_x >= 0.0 and
                self.lost_frames <= SHORT_MISS_HOLD_FRAMES)
        return BallMeasurement(False, self.filtered_x, self.filtered_y,
                               self.filtered_radius, held)


# ============================================================
# 8. 硬件初始化、命令处理与主循环
# ============================================================
def init_uarts():
    """完成两个独立 UART 的 FPIOA 路由并返回硬件对象。"""
    fpioa = FPIOA()
    fpioa.set_function(MOTOR_UART_TX_PIN, FPIOA.UART1_TXD)
    fpioa.set_function(MOTOR_UART_RX_PIN, FPIOA.UART1_RXD)
    fpioa.set_function(HOST_UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(HOST_UART_RX_PIN, FPIOA.UART2_RXD)
    motor_uart = UART(UART.UART1, baudrate=MOTOR_UART_BAUD,
                      bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                      stop=UART.STOPBITS_ONE)
    host_uart = UART(UART.UART2, baudrate=HOST_UART_BAUD,
                     bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                     stop=UART.STOPBITS_ONE)
    return motor_uart, host_uart


def process_host_commands(host_uart, receiver, controller, motor, ball_x,
                          ball_valid, now_ms):
    """仅接受 MSPM0 的任务2至6启动帧和STOP帧。"""
    if host_uart.any() <= 0:
        return False
    state_changed = False
    for frame in receiver.feed(host_uart.read()):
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
                time.ticks_diff(now_ms, controller.done_ms) >=
                DONE_RESTART_GUARD_MS)
            if not done_guard_elapsed:
                print("TASK_START_REJECTED,REASON:done_guard,TASK:%d" %
                      task_id)
            elif task_id != TASK_CAR_LAP and not ball_valid:
                print("TASK_START_REJECTED,REASON:ball_invalid,TASK:%d" %
                      task_id)
            else:
                if task_id == TASK_CAR_LAP:
                    motor.stop()
                else:
                    motor.prepare_balance()
                controller.start_task(
                    task_id, now_ms, ball_x, ball_valid)
                print("TASK_START_ACCEPTED,TASK:%d,LIMIT_MS:%d" % (
                    task_id, controller.time_limit_ms))
            state_changed = True
        elif frame[2] == TYPE_STOP:
            if controller.state in (STATE_IDLE, STATE_ABORTED):
                state_changed = True
                continue
            if controller.is_active():
                controller.elapsed_ms = max(
                    0, time.ticks_diff(now_ms, controller.start_ms))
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


def print_tuning_status(controller, measurement_valid):
    """按当前任务输出计时、往返或保持闭环状态。"""
    if controller.state == STATE_CAR_ONLY:
        print("TASK2_RUN,ELAPSED_MS:%d,WITHIN_20S:%d" % (
            controller.elapsed_ms,
            1 if controller.elapsed_ms <= TASK2_TIME_LIMIT_MS else 0,
        ))
        return
    if controller.state == STATE_CAPTURE_TARGET:
        print("TASK6_CAPTURE,ELAPSED_MS:%d,VALID:%d,SAMPLES:%d,"
              "SPANCM:%.2f" % (
            controller.elapsed_ms,
            1 if measurement_valid else 0,
            len(controller.capture_samples_cm),
            controller.capture_span_cm,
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
            "AMS:%d,CDMS:%d,BRAKE:%d,PBG:%d,BIAS:%.2f"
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
            )
        )
        return
    print(
        "TASK%d_HOLD,STATE:%d,ELAPSED_MS:%d,VALID:%d,XCM:%.2f,VCM:%.2f,"
        "TARGETCM:%.2f,ERR:%.2f,MAXERR:%.2f,BALLPASS:%d,"
        "VREF:%.2f,ACC:%.2f,"
        "THETA_CMD:%.2f,THETA:%.2f,OUT:%d,ASSIST:%s,AMS:%d,CDMS:%d,"
        "BRAKE:%d,PBG:%d,BIAS:%.2f"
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
        )
    )


def draw_overlay(img, measurement, controller):
    """绘制识别框和三个赛题目标，不参与控制数据计算。"""
    img.draw_rectangle(BALL_ROI, color=(0, 255, 0), thickness=2)
    if measurement.valid or measurement.held:
        draw_x = int(measurement.image_x + 0.5)
        draw_y = int(measurement.image_y + 0.5)
        draw_radius = int(measurement.radius + 0.5)
        img.draw_circle(draw_x, draw_y, draw_radius,
                        color=(255, 255, 0), thickness=2)
        img.draw_cross(draw_x, draw_y, color=(255, 0, 0),
                       size=5, thickness=2)

    center_image_x = control_to_image_x(CENTER_X)
    positive_image_x = control_to_image_x(POSITIVE_TARGET_X)
    negative_image_x = control_to_image_x(NEGATIVE_TARGET_X)
    target_image_x = control_to_image_x(controller.target_x)
    img.draw_line(center_image_x, 0, center_image_x, IMG_H,
                  color=(0, 180, 180), thickness=1)
    img.draw_line(positive_image_x, 0, positive_image_x, IMG_H,
                  color=(0, 130, 130), thickness=1)
    img.draw_line(negative_image_x, 0, negative_image_x, IMG_H,
                  color=(0, 130, 130), thickness=1)
    img.draw_line(target_image_x, 0, target_image_x, IMG_H,
                  color=(255, 255, 255), thickness=2)
    text = "Q%d %s X:%.1f T:%d %.1fs" % (
        controller.task_id, state_text(controller), measurement.control_x,
        controller.target_x, controller.elapsed_ms / 1000.0)
    img.draw_string_advanced(8, 8, 18, text, color=(255, 255, 255))


def run():
    """初始化 K230 并由 UART2 统一执行赛题2至6。"""
    motor_uart, host_uart = init_uarts()
    motor = EmmV5(motor_uart)
    controller = BallController()
    vision = BallVision()
    receiver = FrameReceiver()

    sensor = None
    display_initialized = False
    media_initialized = False
    frame_count = 0
    try:
        sensor = Sensor()
        sensor.reset()
        sensor.set_framesize(width=IMG_W, height=IMG_H)
        sensor.set_pixformat(Sensor.RGB565)
        sensor.set_hmirror(SENSOR_HMIRROR)
        sensor.set_vflip(SENSOR_VFLIP)
        if MANUAL_EXPOSURE_US > 0:
            sensor.auto_exposure(False)
            sensor.exposure(MANUAL_EXPOSURE_US)
        Display.init(Display.ST7701, to_ide=True)
        display_initialized = True
        MediaManager.init()
        media_initialized = True
        sensor.run()
        time.sleep(1)

        last_status_ms = time.ticks_ms()
        last_display_ms = last_status_ms
        last_tuning_report_ms = last_status_ms
        last_measurement = BallMeasurement()
        send_status(host_uart, controller)
        print("INTEGRATED_UART_READY,TASKS:2,3,4,5,6,ITER:%d" %
              PROGRAM_ITERATION)
        while True:
            # 霍夫圆检测可能产生长帧，先处理握手并立即应答，避免 MCU
            # 在首个视觉结果产生之前误判 K230 离线。
            now_ms = time.ticks_ms()
            ball_valid = last_measurement.valid
            ball_x = (last_measurement.control_raw_x
                      if ball_valid else CENTER_X)
            if process_host_commands(host_uart, receiver, controller, motor,
                                     ball_x, ball_valid, now_ms):
                send_status(host_uart, controller)
                last_status_ms = now_ms

            img = sensor.snapshot()
            now_ms = time.ticks_ms()
            measurement = vision.detect(img)
            last_measurement = measurement
            # 短暂漏检复用最近位置，避免管道因单次霍夫圆漏检突然回中。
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
                    controller.stable_last_position_cm
                    + MOVE_DISTANCE_CM)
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
                    time.ticks_diff(now_ms, last_tuning_report_ms) >=
                    TUNING_REPORT_INTERVAL_MS):
                print_tuning_status(controller, measurement.valid)
                last_tuning_report_ms = now_ms

            if time.ticks_diff(now_ms, last_status_ms) >= STATUS_INTERVAL_MS:
                send_status(host_uart, controller)
                last_status_ms = now_ms

            if time.ticks_diff(now_ms, last_display_ms) >= DISPLAY_INTERVAL_MS:
                draw_overlay(img, measurement, controller)
                Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)
                last_display_ms = now_ms

            frame_count += 1
            if (not controller.is_active() and frame_count >= 50) or frame_count >= 600:
                gc.collect()
                frame_count = 0
    finally:
        try:
            motor.stop()
        except Exception:
            pass
        if sensor is not None:
            try:
                sensor.stop()
            except Exception:
                pass
        if display_initialized:
            try:
                Display.deinit()
            except Exception:
                pass
        if media_initialized:
            try:
                os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
                time.sleep_ms(100)
                MediaManager.deinit()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("INTEGRATED_STOPPED")
