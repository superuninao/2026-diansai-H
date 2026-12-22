"""MSPM0G3507 + MaixCAM2 赛题 2~6 统一程序 v2（基于实机 Q3 3/3 PASS 重构架构）。

本文件是根据二次复刻 MaixCAM2 v2 实机交接方案（见 `docs/records/MAIXCAM2_V2_Q3_PASS_HANDOFF.md`）
整理的开源参考实现，特点如下：
1. **100% 单文件零本地依赖**：MaixVision IDE 运行时只上传当前 `.py`，本文件可直接单文件上板运行；
   同时将 `from maix import ...` 延迟到 `run()` 内部，电脑端可直接 `import main_maixcam2_v2` 跑
   `sim_verify_v2.py` 闭环物理仿真。
2. **根治 30fps 步进斜坡重置瓶颈**：采用 `MOTOR_ACCEL = 0, MOTOR_SPEED_RPM = 20` 关闭驱动器慢斜坡，
   叠加软件斜率限幅（常规 60°/s、快速换向 90°/s）与 `8 pulse` 发送死区。
3. **PPR 剖槽管浅 U 形弯管前馈**：引入全轨道局部平衡角 `theta_eq(x) = BOW_COMP_DEG_PER_CM * x + local_bias`
   （基线 `0.32 °/cm`），解决 `-5 cm` 归零后向中心回溜问题。
4. **LAB 色块视觉 + 4 帧最小二乘测速**：摒弃易受运动模糊影响的霍夫找圆，采用 LAB `find_blobs`
   + 动态局部搜索窗 + 4 道几何过滤 + 九宫格金属高光评分 + 0.5 px 亚像素中心融合 + 无死区轻平滑
   + 4 帧最小二乘直线斜率测速（等效延迟 ~50 ms）。
5. **全赛题统一状态机**：
   - 第 2 题：纯底盘跑圈（`STATE_CAR_ONLY = 10`）；
   - 第 3 题：四阶段状态机（`TO_PLUS` 自适应起步 + 运动学峰值预测折返 → `TO_MINUS` C1 连续线性-平方根减速
     + 防卡死脉冲 → `CATCH` 静摩擦锁球 + 脉冲-滑行微点动 + 慢偏置积分 → `DONE` 锁定在 `theta_eq(x)`）；
   - 第 4 / 5 / 6 题：带宽匹配 PD + 4× 抗积分反伤快速泄放弯道偏置补偿 + 静摩擦微偏拉回；任务 6 采 9 帧去首尾 2 点
     截尾均值锁点并预倾 `theta_eq(target_cm)` 后上报 `STATE_TO_CENTER (1)` 触发发车。

⚠️ 硬件接线与系统前置设置（必看）：
- **Emm_V5 步进电机**：`UART2` (`B0` TX / `B1` RX -> `/dev/ttyS2`, `115200 8N1`)，地址 `0x01`；
- **MSPM0G3507 底盘**：`UART4` (`A21` TX / `A22` RX -> `/dev/ttyS4`, `115200 8N1`)；
- **联调 MSPM0 前必须关闭系统 Comm Protocol**：MaixCAM2 屏幕进入
  `Settings -> Communication Protocol -> Disable` 释放 `/dev/ttyS4`；
- **换车必重标定**：以下像素、管弧度 `0.32 °/cm` 与 `88.0 pulses/deg` 为复刻实车基线，
  不同机器结构与相机高度请务必重新标定后再跑闭环！
"""

import math
import time as pytime

PROGRAM_ITERATION = 4  # MaixCAM2 v2 重构参考版（LAB + 4帧OLS + 弯管前馈 + ACCEL=0）

# ============================================================
# 1. 运行模式与显示配置
# ============================================================
ENABLE_HOST_UART = True
# 无 MSPM0 手推/台架单测模式："none"（正常双机联调）| "q3" | "hold_0" | "hold_any"
STANDALONE_MODE = "none"
STANDALONE_AUTO_START_STABLE_MS = 1000
STANDALONE_Q3_START_ZONE_CM = 0.6

ENABLE_DISPLAY = True
DISPLAY_INTERVAL_MS = 100  # 10 Hz 降频亮屏 HUD，不拖慢 30 Hz 视觉与控制主循环

# ============================================================
# 2. 硬件串口与步进电机参数（与实机接线及 docs/05 一致）
# ============================================================
# 电机通道：UART2 (B0 TX / B1 RX -> /dev/ttyS2)
MOTOR_UART_DEV = "/dev/ttyS2"
MOTOR_UART_PINS = {"B0": "UART2_TX", "B1": "UART2_RX"}
MOTOR_UART_BAUD = 115200

# 主控通道：UART4 (A21 TX / A22 RX -> /dev/ttyS4) —— 用前务必关闭系统 Comm Protocol!
HOST_UART_DEV = "/dev/ttyS4"
HOST_UART_PINS = {"A21": "UART4_TX", "A22": "UART4_RX"}
HOST_UART_BAUD = 115200

MOTOR_ADDR = 0x01
# 本车传动比实测值：每 1° 摆杆真实倾角对应 88.0 个驱动器脉冲（换结构/改细分须实测重填）
MOTOR_PULSES_PER_DEG = 88.0
MOTOR_SIGN = -1               # 逻辑正倾角（使球滚向 +5 cm）对应的电机方向符号
MOTOR_ACCEL = 0               # 关键：设为 0 关闭 Emm_V5 慢斜坡，避免 30fps 重发指令把杆速锁死在 ~8°/s
MOTOR_SPEED_RPM = 20          # 实机验证最顺滑且不弹球的匀速档（匹配 ~35°/s 有效摆杆带宽）
MOTOR_PULSE_DEADBAND = 8      # 脉冲发送死区，减少高频微抖与串口拥堵
LEVEL_OFFSET_PULSES = 0       # 开机机械零位微调偏置（每 88 pulse ≈ 1°）

THETA_HARD_MIN_DEG = -8.5     # 摆杆倾角软件硬限幅（度）
THETA_HARD_MAX_DEG = 8.5
SLEW_RATE_NORMAL_DEG_S = 60.0 # 软件斜率限幅（常规跟踪）
SLEW_RATE_FAST_DEG_S = 90.0   # 软件斜率限幅（快速换向/折返）

# ============================================================
# 3. 视觉识别（LAB find_blobs）与三点分段标定参数
# ============================================================
IMG_W = 640
IMG_H = 480
CAMERA_FPS = 30
SENSOR_HMIRROR = False
SENSOR_VFLIP = False
MANUAL_EXPOSURE_US = 0        # 0 表示保持自动曝光；若快滚有拖影可锁定 2500~6000 us
MANUAL_GAIN = 0

# LAB 阈值：L 全放开兼容金属暗影与刺眼高光，A/B 紧锁中性银灰，直接滤除彩色管道与背景
BALL_LAB_THRESHOLDS = [(0, 100, -12, 12, -14, 14)]
SEARCH_ROI = (95, 242, 520, 64)   # 全管道兜底搜索框 (x, y, w, h)
BALL_ROI = (105, 250, 500, 48)    # 合法球心区域 (x, y, w, h)
EXPECTED_Y = 274.0
MAX_Y_ERROR = 20.0
EXPECTED_RADIUS = 9.0

BLOB_MIN_DIM_PX = 7
BLOB_MAX_DIM_PX = 34
BLOB_MAX_ASPECT = 2.8
BLOB_MIN_PIXELS = 25
BLOB_MIN_AREA = 30

LOCAL_WINDOW_HALF_PX = 70
LOCAL_WINDOW_EXPAND_PX = 35
MAX_JUMP_PX = 55.0
SHORT_MISS_HOLD_FRAMES = 4
LOST_LIMIT = 30

# 实机三点分段线性标定（-5 / 0 / +5 cm 对应像素，约 21.15 px/cm）
MOVE_DISTANCE_CM = 5.0
CALIB_MINUS5_PX = 221.5
CALIB_ZERO_PX = 327.0
CALIB_PLUS5_PX = 433.0

# ============================================================
# 4. 弯管前馈、状态估计与控制参数
# ============================================================
# 切槽 PPR 管释放内应力呈浅 U 形锅底：theta_eq(x) = BOW_COMP_DEG_PER_CM * x + local_bias
BOW_COMP_DEG_PER_CM = 0.32

# 状态估计器（无位置死区 + 4 帧滑窗最小二乘测速）
EST_POS_ALPHA = 0.75
EST_VEL_WINDOW = 4
EST_MAX_SPEED_CM_S = 35.0
EST_MISS_VEL_DECAY = 0.96
BALL_LOST_STOP_MS = 120
LOST_LEVEL_RATE_DEG_S = 18.0

# 第 3 题四阶段状态机参数（0 -> +5 -> -5 cm）
PLUS_START_NET_DEG = 3.6
PLUS_START_STEP_DEG = 0.6
PLUS_START_STEP_MS = 190
PLUS_START_MAX_DEG = 5.4
PLUS_START_RELEASE_V_CM_S = 1.8
PLUS_CRUISE_SPEED_CM_S = 5.8
PLUS_CRUISE_KV = 0.45
PLUS_CRUISE_FF_DEG = 0.75
PLUS_PRED_LOOKAHEAD_S = 0.14
PLUS_REV_DECEL_CM_S2 = 52.0
PLUS_PEAK_TARGET_CM = 5.10
PLUS_HARD_SWITCH_CM = 4.40

MINUS_REV_NET_DEG = -3.4
MINUS_MAX_SPEED_CM_S = 7.5
MINUS_DECEL_CM_S2 = 16.0
MINUS_PROFILE_SPLICE_CM = 0.65
MINUS_TRACK_KV = 0.52
MINUS_TRACK_MAX_NET_DEG = 4.6
MINUS_STALL_DIST_CM = 0.70
MINUS_STALL_SPEED_CM_S = 0.85
MINUS_STALL_MS = 120
MINUS_ESCAPE_PULSE_DEG = 2.8
MINUS_ESCAPE_PULSE_MS = 130

CATCH_ENTER_ERR_CM = 1.20
CATCH_ENTER_SPEED_CM_S = 3.80
CATCH_LOCK_ERR_CM = 0.55
CATCH_LOCK_SPEED_CM_S = 1.20
CATCH_DAMP_KV = 0.28
CATCH_SOFT_KP = 0.90
CATCH_BIAS_KI = 0.70
CATCH_BIAS_LIMIT_DEG = 1.4
CATCH_NUDGE_ERR_CM = 0.48
CATCH_NUDGE_SPEED_CM_S = 0.75
CATCH_NUDGE_STALL_MS = 90
CATCH_NUDGE_INIT_DEG = 2.9
CATCH_NUDGE_STEP_DEG = 0.55
CATCH_NUDGE_MAX_DEG = 4.6
CATCH_NUDGE_MAX_MS = 130
CATCH_NUDGE_RELEASE_V_CM_S = 1.15
CATCH_NUDGE_COOLDOWN_MS = 140

DONE_HOLD_MS = 280
DONE_MAX_ERR_CM = 0.75
DONE_MAX_SPEED_CM_S = 0.85
DONE_MAX_DRIFT_CM = 0.18
DONE_MAX_THETA_DEV_DEG = 1.30
COMPETITION_MAX_ERROR_CM = 1.0

# 第 4 / 5 / 6 题行进间主动抗扰稳球参数（HOLD）
HOLD_KP_DEG_PER_CM = 2.6
HOLD_KD_DEG_PER_CM_S = 0.58
HOLD_MAX_NET_DEG = 4.4
HOLD_BIAS_KI = 1.4
HOLD_BIAS_MAX_DEG = 2.2
HOLD_BIAS_DECAY_PER_S = 0.8
HOLD_BIAS_ANTIWINDUP_MULT = 4.0
HOLD_STALL_ERR_CM = 0.45
HOLD_STALL_SPEED_CM_S = 0.70
HOLD_STALL_MS = 120
HOLD_NUDGE_NET_DEG = 2.6
HOLD_NUDGE_MAX_MS = 110
HOLD_NUDGE_COOLDOWN_MS = 150

# 任务 6 任意点锁点参数（9 帧去首尾 2 点截尾均值）
TARGET_CAPTURE_SAMPLES = 9
TARGET_CAPTURE_TRIM = 2
TARGET_CAPTURE_MAX_SPAN_CM = 0.40
TARGET_CAPTURE_TIMEOUT_MS = 3000

# 赛题时限与双板 8 字节协议定义（与 MSPM0 / K230 100% 兼容）
TASK2_TIME_LIMIT_MS = 20000
TASK3_TIME_LIMIT_MS = 5000
TASK4_TIME_LIMIT_MS = 8000
TASK5_TIME_LIMIT_MS = 30000
TASK6_TIME_LIMIT_MS = 30000
DONE_RESTART_GUARD_MS = 1000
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
SUPPORTED_TASKS = (
    TASK_CAR_LAP,
    TASK_STATIC_SWING,
    TASK_CENTER_TO_B,
    TASK_CENTER_LAP,
    TASK_ARBITRARY_LAP,
)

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

_METAL_OFFSETS = (
    (0, 0), (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (1, -1), (-1, 1), (1, 1),
)


# ============================================================
# 5. 基础工具函数与标定换算
# ============================================================
def monotonic_ms():
    """Linux/PC 平台单调递增毫秒计时。"""
    return pytime.monotonic_ns() // 1_000_000


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def px_to_cm(px):
    """三点分段线性标定：消除镜头左右轻微透视畸变。"""
    if px >= CALIB_ZERO_PX:
        span = CALIB_PLUS5_PX - CALIB_ZERO_PX
    else:
        span = CALIB_ZERO_PX - CALIB_MINUS5_PX
    if abs(span) <= 1e-6:
        return 0.0
    return (px - CALIB_ZERO_PX) * MOVE_DISTANCE_CM / span


def cm_to_px(cm):
    if cm >= 0.0:
        span = CALIB_PLUS5_PX - CALIB_ZERO_PX
    else:
        span = CALIB_ZERO_PX - CALIB_MINUS5_PX
    return CALIB_ZERO_PX + cm * span / MOVE_DISTANCE_CM


def c1_approach_speed(error_cm, max_speed, decel, splice_cm):
    """C1 连续“线性-平方根”减速速度曲线，返回带符号目标球速（cm/s）。"""
    dist = abs(error_cm)
    if dist <= 1e-6:
        return 0.0
    sign = 1.0 if error_cm > 0.0 else -1.0
    d0 = max(0.1, splice_cm)
    k_lin = math.sqrt(decel / d0)
    if dist <= d0:
        speed = k_lin * dist
    else:
        speed = math.sqrt(2.0 * decel * (dist - 0.5 * d0))
    return sign * min(max_speed, speed)


# ============================================================
# 6. MSPM0G3507 固定 8 字节串口协议编解码
# ============================================================
def frame_checksum(frame):
    value = 0
    for index in range(FRAME_SIZE - 1):
        value ^= frame[index]
    return value


def make_frame(frame_type, d0=0, d1=0, d2=0, d3=0):
    frame = bytearray((
        FRAME_HEAD_1,
        FRAME_HEAD_2,
        frame_type & 0xFF,
        d0 & 0xFF,
        d1 & 0xFF,
        d2 & 0xFF,
        d3 & 0xFF,
        0,
    ))
    frame[7] = frame_checksum(frame)
    return bytes(frame)


class FrameReceiver:
    """带伪帧头滑窗重同步的 8 字节串口帧解析器。"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        frames = []
        if not data:
            return frames
        self.buf.extend(data)
        while len(self.buf) >= FRAME_SIZE:
            head_idx = self.buf.find(bytes((FRAME_HEAD_1, FRAME_HEAD_2)))
            if head_idx < 0:
                if self.buf and self.buf[-1] == FRAME_HEAD_1:
                    self.buf = self.buf[-1:]
                else:
                    self.buf.clear()
                break
            if head_idx > 0:
                del self.buf[:head_idx]
            if len(self.buf) < FRAME_SIZE:
                break
            candidate = bytes(self.buf[:FRAME_SIZE])
            if frame_checksum(candidate) == candidate[7]:
                frames.append(candidate)
                del self.buf[:FRAME_SIZE]
            else:
                # 丢弃当前伪帧头首字节，继续搜下一组 0xA5 0x5A
                del self.buf[:1]
        return frames


# ============================================================
# 7. Emm_V5 / X42S 闭环步进驱动（ACCEL=0, RPM=20 + 软件斜率限幅）
# ============================================================
class EmmV5Motor:
    """Emm_V5 串口步进驱动封装（带软件斜率限幅、硬行程限幅与 8 pulse 死区）。"""

    def __init__(self, motor_uart, addr=MOTOR_ADDR,
                 pulses_per_deg=MOTOR_PULSES_PER_DEG,
                 motor_sign=MOTOR_SIGN,
                 speed_rpm=MOTOR_SPEED_RPM,
                 accel=MOTOR_ACCEL,
                 pulse_deadband=MOTOR_PULSE_DEADBAND,
                 level_offset_pulses=LEVEL_OFFSET_PULSES):
        self.uart = motor_uart
        self.addr = addr & 0xFF
        self.pulses_per_deg = float(pulses_per_deg)
        self.motor_sign = 1 if motor_sign >= 0 else -1
        self.speed_rpm = int(clamp(speed_rpm, 1, 3000))
        self.accel = int(clamp(accel, 0, 255))
        self.pulse_deadband = max(0, int(pulse_deadband))
        self.level_offset_pulses = int(level_offset_pulses)

        self.theta_deg = 0.0
        self.last_sent_pulses = None
        self.max_pulse = int(round(
            max(abs(THETA_HARD_MIN_DEG), abs(THETA_HARD_MAX_DEG))
            * self.pulses_per_deg
        )) + abs(self.level_offset_pulses)

    def _write(self, payload):
        if self.uart is not None:
            self.uart.write(bytes(payload))

    def drain_rx(self):
        if self.uart is not None:
            self.uart.read()

    def enable(self):
        self._write((self.addr, 0xF3, 0xAB, 0x01, 0x00, 0x6B))

    def stop(self):
        self._write((self.addr, 0xFE, 0x98, 0x00, 0x6B))
        self.last_sent_pulses = None

    def clear_position(self):
        self._write((self.addr, 0x0A, 0x6D, 0x6B))
        self.theta_deg = 0.0
        self.last_sent_pulses = 0

    def prepare_balance(self):
        """使能并回到机械零位（不在每局重复 clear_position 以免累积零点漂移）。"""
        self.enable()
        self.move_absolute_pulses(self.level_offset_pulses, force=True)
        self.theta_deg = 0.0

    def deg_to_pulses(self, theta_deg):
        clamped = clamp(theta_deg, THETA_HARD_MIN_DEG, THETA_HARD_MAX_DEG)
        return self.level_offset_pulses + int(round(
            self.motor_sign * clamped * self.pulses_per_deg
        ))

    def move_absolute_pulses(self, target_pulses, speed_rpm=None, accel=None,
                             force=False):
        pulses = int(clamp(target_pulses, -self.max_pulse, self.max_pulse))
        if (not force and self.last_sent_pulses is not None
                and pulses != self.level_offset_pulses
                and abs(pulses - self.last_sent_pulses) <= self.pulse_deadband):
            return False
        spd = self.speed_rpm if speed_rpm is None else int(clamp(speed_rpm, 1, 3000))
        acc = self.accel if accel is None else int(clamp(accel, 0, 255))
        direction = 0x01 if pulses >= 0 else 0x00
        mag = abs(pulses)
        cmd = bytes((
            self.addr,
            0xFD,
            direction,
            (spd >> 8) & 0xFF,
            spd & 0xFF,
            acc & 0xFF,
            (mag >> 24) & 0xFF,
            (mag >> 16) & 0xFF,
            (mag >> 8) & 0xFF,
            mag & 0xFF,
            0x01,  # 绝对位置模式
            0x00,  # 立即执行
            0x6B,
        ))
        self._write(cmd)
        self.last_sent_pulses = pulses
        return True

    def command_angle(self, theta_target_deg, dt_s, fast_reversal=False,
                      force=False):
        """带软件斜率限幅与硬限幅的角度输出，返回 (实际下发倾角, 是否发送串口指令)。"""
        target = clamp(theta_target_deg, THETA_HARD_MIN_DEG, THETA_HARD_MAX_DEG)
        dt_clamped = clamp(dt_s, 0.005, 0.100)
        rate = SLEW_RATE_FAST_DEG_S if fast_reversal else SLEW_RATE_NORMAL_DEG_S
        max_step = rate * dt_clamped
        self.theta_deg += clamp(target - self.theta_deg, -max_step, max_step)
        self.theta_deg = clamp(
            self.theta_deg, THETA_HARD_MIN_DEG, THETA_HARD_MAX_DEG
        )
        sent = self.move_absolute_pulses(
            self.deg_to_pulses(self.theta_deg), force=force
        )
        return self.theta_deg, sent


# ============================================================
# 8. 视觉跟踪流水线（LAB find_blobs + 九宫格金属高光 + 0.5px 融合）
# ============================================================
class BallDetection:
    def __init__(self, valid=False, raw_px=-1.0, cy=-1.0, radius=EXPECTED_RADIUS,
                 score=0.0, metal=0.0, held=False):
        self.valid = valid
        self.raw_px = raw_px
        self.cy = cy
        self.radius = radius
        self.score = score
        self.metal = metal
        self.held = held

    @property
    def raw_cm(self):
        return px_to_cm(self.raw_px) if self.raw_px >= 0.0 else 0.0


class BallTracker:
    """LAB 色块钢球跟踪器（兼容 MaixCAM2 `img.find_blobs` 与 PC OpenCV LAB 离线测试）。"""

    def __init__(self):
        self.last_px = -1.0
        self.last_cy = EXPECTED_Y
        self.last_radius = EXPECTED_RADIUS
        self.lost_frames = LOST_LIMIT

    @staticmethod
    def in_ball_roi(cx, cy):
        rx, ry, rw, rh = BALL_ROI
        return rx <= cx <= rx + rw - 1 and ry <= cy <= ry + rh - 1

    def _search_roi(self):
        sx, sy, sw, sh = SEARCH_ROI
        if self.last_px < 0.0 or self.lost_frames >= 6:
            return SEARCH_ROI
        half_w = LOCAL_WINDOW_HALF_PX + self.lost_frames * LOCAL_WINDOW_EXPAND_PX
        left = max(sx, int(round(self.last_px)) - half_w)
        right = min(sx + sw, int(round(self.last_px)) + half_w)
        width = max(24, right - left)
        return (left, sy, width, sh)

    @staticmethod
    def _metal_score(get_rgb, img_w, img_h, cx, cy, step):
        """3×3 九宫格采样：结合中性白高光强度与局部明暗反差识别立体金属球。"""
        cx_i = int(round(cx))
        cy_i = int(round(cy))
        s = max(1, int(step))
        max_neutral = -999
        min_bright = 999
        max_bright = -999
        for dx, dy in _METAL_OFFSETS:
            px = int(clamp(cx_i + dx * s, 0, img_w - 1))
            py = int(clamp(cy_i + dy * s, 0, img_h - 1))
            r, g, b = get_rgb(px, py)
            low_ch = min(r, g, b)
            high_ch = max(r, g, b)
            bright = (r + g + b) // 3
            neutral = low_ch - (high_ch - low_ch) // 2
            if neutral > max_neutral:
                max_neutral = neutral
            if bright < min_bright:
                min_bright = bright
            if bright > max_bright:
                max_bright = bright
        return float(max_neutral + (max_bright - min_bright))

    def _select_candidate(self, candidates, get_rgb, img_w, img_h):
        """应用 4 道几何硬过滤 + 九宫格金属高光打分 + 0.5 px 亚像素中心融合。"""
        locked = self.last_px >= 0.0 and self.lost_frames < 3
        best = None
        best_score = -1e9
        for cand in candidates:
            bx, by, bw, bh, bcx, bcy, pixels = cand
            # 过滤 1：尺寸硬约束
            if (bw < BLOB_MIN_DIM_PX or bw > BLOB_MAX_DIM_PX
                    or bh < BLOB_MIN_DIM_PX or bh > BLOB_MAX_DIM_PX):
                continue
            # 过滤 2：长宽比约束（抑细长管壁反光条，兼容高速运动模糊）
            aspect = max(bw / max(1.0, float(bh)), bh / max(1.0, float(bw)))
            if aspect > BLOB_MAX_ASPECT:
                continue
            # 0.5 px 亚像素中心融合：削弱金属单侧高光偏心影响
            fused_cx = 0.5 * (float(bcx) + (float(bx) + 0.5 * float(bw)))
            fused_cy = 0.5 * (float(bcy) + (float(by) + 0.5 * float(bh)))
            # 过滤 3：轨道 Y 约束与合法球心框
            y_err = abs(fused_cy - EXPECTED_Y)
            if y_err > MAX_Y_ERROR or not self.in_ball_roi(fused_cx, fused_cy):
                continue
            # 过滤 4：稳定锁定时防瞬移跳变
            jump = abs(fused_cx - self.last_px) if self.last_px >= 0.0 else 0.0
            if locked and jump > MAX_JUMP_PX:
                continue

            radius = 0.25 * (bw + bh)
            step = max(1, int(round(radius * 0.45)))
            metal = self._metal_score(get_rgb, img_w, img_h, fused_cx, fused_cy, step)
            fill_ratio = float(pixels) / max(1.0, float(bw * bh))
            score = (
                metal * 1.4
                + fill_ratio * 35.0
                - y_err * 3.5
                - abs(radius - EXPECTED_RADIUS) * 6.0
                - (aspect - 1.0) * 18.0
                - (jump * 0.6 if locked else 0.0)
            )
            if score > best_score:
                best_score = score
                best = (fused_cx, fused_cy, radius, score, metal)
        return best

    def _finalize(self, selected):
        if selected is not None:
            cx, cy, radius, score, metal = selected
            self.last_px = cx
            self.last_cy = cy
            self.last_radius = radius
            self.lost_frames = 0
            return BallDetection(True, cx, cy, radius, score, metal, held=False)
        self.lost_frames = min(LOST_LIMIT, self.lost_frames + 1)
        held = self.last_px >= 0.0 and self.lost_frames <= SHORT_MISS_HOLD_FRAMES
        return BallDetection(
            False, self.last_px, self.last_cy, self.last_radius, 0.0, 0.0,
            held=held
        )

    @staticmethod
    def _maix_blobs_to_candidates(blobs):
        out = []
        for b in blobs:
            out.append((b.x(), b.y(), b.w(), b.h(), b.cx(), b.cy(), b.pixels()))
        return out

    def detect_maix(self, img):
        """MaixCAM2 上板高速检测：先搜动态局部窗，漏检立即回退全管 SEARCH_ROI 兜底。"""
        w = img.width()
        h = img.height()

        def get_rgb(px, py):
            val = img.get_pixel(px, py, rgbtuple=True)
            return int(val[0]), int(val[1]), int(val[2])

        local_roi = self._search_roi()
        blobs = img.find_blobs(
            BALL_LAB_THRESHOLDS,
            roi=list(local_roi),
            pixels_threshold=BLOB_MIN_PIXELS,
            area_threshold=BLOB_MIN_AREA,
            merge=True,
            margin=2,
        )
        selected = self._select_candidate(
            self._maix_blobs_to_candidates(blobs), get_rgb, w, h
        )
        if selected is None and local_roi != SEARCH_ROI:
            blobs = img.find_blobs(
                BALL_LAB_THRESHOLDS,
                roi=list(SEARCH_ROI),
                pixels_threshold=BLOB_MIN_PIXELS,
                area_threshold=BLOB_MIN_AREA,
                merge=True,
                margin=2,
            )
            selected = self._select_candidate(
                self._maix_blobs_to_candidates(blobs), get_rgb, w, h
            )
        return self._finalize(selected)

    def detect_rgb(self, rgb_arr):
        """PC 离线测试接口：使用 OpenCV LAB 阈值 + 连通域复现 MaixCAM2 find_blobs 流程。"""
        import cv2
        import numpy as np

        h, w = rgb_arr.shape[:2]

        def get_rgb(px, py):
            v = rgb_arr[py, px]
            return int(v[0]), int(v[1]), int(v[2])

        def scan_roi(roi):
            rx, ry, rw, rh = roi
            x0 = max(0, min(w - 1, rx))
            y0 = max(0, min(h - 1, ry))
            x1 = max(x0 + 1, min(w, rx + rw))
            y1 = max(y0 + 1, min(h, ry + rh))
            patch = rgb_arr[y0:y1, x0:x1]
            lab = cv2.cvtColor(patch, cv2.COLOR_RGB2LAB)
            # OpenCV 8-bit LAB -> Maix/OpenMV LAB: L in [0,100], A/B in [-128,127]
            l_ch = lab[:, :, 0].astype(np.float32) * (100.0 / 255.0)
            a_ch = lab[:, :, 1].astype(np.int16) - 128
            b_ch = lab[:, :, 2].astype(np.int16) - 128
            mask = np.zeros(l_ch.shape, dtype=np.uint8)
            for l_min, l_max, a_min, a_max, b_min, b_max in BALL_LAB_THRESHOLDS:
                hit = (
                    (l_ch >= l_min) & (l_ch <= l_max)
                    & (a_ch >= a_min) & (a_ch <= a_max)
                    & (b_ch >= b_min) & (b_ch <= b_max)
                )
                mask[hit] = 255
            num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(
                mask, connectivity=8
            )
            cands = []
            for idx in range(1, num_labels):
                area = int(stats[idx, cv2.CC_STAT_AREA])
                if area < BLOB_MIN_PIXELS:
                    continue
                bx = x0 + int(stats[idx, cv2.CC_STAT_LEFT])
                by = y0 + int(stats[idx, cv2.CC_STAT_TOP])
                bw = int(stats[idx, cv2.CC_STAT_WIDTH])
                bh = int(stats[idx, cv2.CC_STAT_HEIGHT])
                bcx = x0 + float(centroids[idx][0])
                bcy = y0 + float(centroids[idx][1])
                cands.append((bx, by, bw, bh, bcx, bcy, area))
            return cands

        local_roi = self._search_roi()
        selected = self._select_candidate(scan_roi(local_roi), get_rgb, w, h)
        if selected is None and local_roi != SEARCH_ROI:
            selected = self._select_candidate(scan_roi(SEARCH_ROI), get_rgb, w, h)
        return self._finalize(selected)


# ============================================================
# 9. 状态估计器（无死区轻平滑 + 4 帧滑窗最小二乘斜率测速）
# ============================================================
class BallStateEstimator:
    """低延迟钢球位置/速度估计器（等效测速延迟 ~50 ms，急停无振铃）。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.initialized = False
        self.x_cm = 0.0
        self.v_cm_s = 0.0
        self.last_valid_ms = 0
        self.last_step_ms = 0
        self.history = []  # list of (t_s, x_cm), max len EST_VEL_WINDOW

    def lost_ms(self, now_ms):
        if not self.initialized:
            return 100000
        return max(0, now_ms - self.last_valid_ms)

    def _fit_ols_velocity(self):
        n = len(self.history)
        if n < 2:
            return 0.0
        mean_t = sum(p[0] for p in self.history) / n
        mean_x = sum(p[1] for p in self.history) / n
        num = 0.0
        den = 0.0
        for ti, xi in self.history:
            dt = ti - mean_t
            num += dt * (xi - mean_x)
            den += dt * dt
        if den <= 1e-9:
            return 0.0
        return clamp(num / den, -EST_MAX_SPEED_CM_S, EST_MAX_SPEED_CM_S)

    def update(self, raw_x_cm, valid, now_ms):
        if valid:
            # 长时间丢球后恢复：清空历史窗口防止产生虚假速度尖峰
            if (not self.initialized
                    or (now_ms - self.last_valid_ms) > BALL_LOST_STOP_MS):
                self.x_cm = raw_x_cm
                self.v_cm_s = 0.0
                self.history = [(now_ms / 1000.0, raw_x_cm)]
                self.initialized = True
            else:
                self.x_cm = (
                    EST_POS_ALPHA * raw_x_cm
                    + (1.0 - EST_POS_ALPHA) * self.x_cm
                )
                self.history.append((now_ms / 1000.0, self.x_cm))
                if len(self.history) > EST_VEL_WINDOW:
                    self.history.pop(0)
                self.v_cm_s = self._fit_ols_velocity()
            self.last_valid_ms = now_ms
            self.last_step_ms = now_ms
            return self.x_cm, self.v_cm_s

        if not self.initialized:
            return 0.0, 0.0
        dt_s = clamp((now_ms - self.last_step_ms) / 1000.0, 0.0, 0.1)
        self.x_cm += self.v_cm_s * dt_s
        self.v_cm_s *= EST_MISS_VEL_DECAY
        self.last_step_ms = now_ms
        return self.x_cm, self.v_cm_s


# ============================================================
# 10. 第 3 题四阶段控制器（TO_PLUS -> TO_MINUS -> CATCH -> DONE）
# ============================================================
class Q3Controller:
    """含弯管前馈、自适应破静摩擦、C1 连续减速与静摩擦锁死的第 3 题状态机。"""

    PHASE_TO_PLUS = "TO_PLUS"
    PHASE_TO_MINUS = "TO_MINUS"
    PHASE_CATCH = "CATCH"
    PHASE_DONE = "DONE"

    def __init__(self, bow_comp_deg_per_cm=BOW_COMP_DEG_PER_CM):
        self.bow_comp = float(bow_comp_deg_per_cm)
        self.reset(0)

    def reset(self, start_ms):
        self.phase = self.PHASE_TO_PLUS
        self.start_ms = start_ms
        self.phase_enter_ms = start_ms
        self.local_bias_deg = 0.0
        self.plus_peak_cm = 0.0
        self.final_x_cm = 0.0
        self.done_ms = 0
        self.nudge_count = 0

        # TO_PLUS 自适应起步状态
        self.plus_launched = False
        self.plus_breakaway_deg = PLUS_START_NET_DEG
        self.plus_stall_ms = 0

        # TO_MINUS 折返与防卡死脉冲状态
        self.minus_reversed = False
        self.minus_stall_ms = 0
        self.escape_active_ms = 0

        # CATCH 脉冲-滑行微点动与稳定验收窗
        self.catch_stall_ms = 0
        self.nudge_active = False
        self.nudge_dir = 0.0
        self.nudge_deg = CATCH_NUDGE_INIT_DEG
        self.nudge_active_ms = 0
        self.nudge_cooldown_ms = 0
        self.done_hold_start_ms = 0
        self.done_window = []  # list of (t_ms, x_cm)

    def theta_eq(self, x_cm):
        """全轨道局部平衡角前馈：抵消切槽 PPR 管 U 形弯管效应与开机微斜。"""
        return self.bow_comp * x_cm + self.local_bias_deg

    def protocol_state(self):
        if self.phase == self.PHASE_TO_PLUS:
            return STATE_TO_POSITIVE
        if self.phase in (self.PHASE_TO_MINUS, self.PHASE_CATCH):
            return STATE_TO_NEGATIVE
        return STATE_DONE

    def update(self, x_cm, v_cm_s, actual_theta_deg, now_ms, dt_ms):
        """返回 (theta_target_deg, fast_reversal)。"""
        dt_s = clamp(dt_ms / 1000.0, 0.005, 0.100)
        eq_deg = self.theta_eq(x_cm)

        if self.phase in (self.PHASE_TO_PLUS, self.PHASE_TO_MINUS):
            if x_cm > self.plus_peak_cm:
                self.plus_peak_cm = x_cm

        # ------------------------------------------------------------
        # 阶段 1：TO_PLUS (0 -> +5 cm)
        # ------------------------------------------------------------
        if self.phase == self.PHASE_TO_PLUS:
            pred_peak = (
                x_cm
                + max(0.0, v_cm_s) * PLUS_PRED_LOOKAHEAD_S
                + (max(0.0, v_cm_s) ** 2) / (2.0 * PLUS_REV_DECEL_CM_S2)
            )
            if (x_cm >= PLUS_HARD_SWITCH_CM
                    or (x_cm >= 2.2 and pred_peak >= PLUS_PEAK_TARGET_CM)):
                self.phase = self.PHASE_TO_MINUS
                self.phase_enter_ms = now_ms
                self.minus_reversed = False
                self.minus_stall_ms = 0
                self.escape_active_ms = 0
                return eq_deg + MINUS_REV_NET_DEG, True

            if not self.plus_launched:
                if v_cm_s >= PLUS_START_RELEASE_V_CM_S:
                    self.plus_launched = True
                else:
                    self.plus_stall_ms += dt_ms
                    if self.plus_stall_ms >= PLUS_START_STEP_MS:
                        self.plus_stall_ms = 0
                        self.plus_breakaway_deg = min(
                            PLUS_START_MAX_DEG,
                            self.plus_breakaway_deg + PLUS_START_STEP_DEG,
                        )
                    return eq_deg + self.plus_breakaway_deg, False

            # 起动后巡航控速（去程禁止反向硬刹）
            v_err = PLUS_CRUISE_SPEED_CM_S - v_cm_s
            net_deg = clamp(
                PLUS_CRUISE_KV * v_err + PLUS_CRUISE_FF_DEG,
                -0.2,
                PLUS_START_MAX_DEG,
            )
            return eq_deg + net_deg, False

        # ------------------------------------------------------------
        # 阶段 2：TO_MINUS (+5 -> -5 cm)
        # ------------------------------------------------------------
        if self.phase == self.PHASE_TO_MINUS:
            err_cm = -MOVE_DISTANCE_CM - x_cm  # 目标 -5 cm
            if (abs(err_cm) <= CATCH_ENTER_ERR_CM
                    and abs(v_cm_s) <= CATCH_ENTER_SPEED_CM_S):
                self.phase = self.PHASE_CATCH
                self.phase_enter_ms = now_ms
                self.catch_stall_ms = 0
                self.nudge_active = False
                self.nudge_deg = CATCH_NUDGE_INIT_DEG
                self.nudge_cooldown_ms = 0
                self.done_hold_start_ms = 0
                self.done_window.clear()
                return self._update_catch(
                    x_cm, v_cm_s, actual_theta_deg, now_ms, dt_ms, dt_s
                )

            # 折返初期先强力反向刹住正向惯性并拉回
            if not self.minus_reversed:
                if v_cm_s <= -1.2:
                    self.minus_reversed = True
                else:
                    return eq_deg + MINUS_REV_NET_DEG, True

            # 中途防卡死脱困脉冲
            if self.escape_active_ms > 0:
                self.escape_active_ms = max(0, self.escape_active_ms - dt_ms)
                direction = -1.0 if err_cm < 0.0 else 1.0
                if direction * v_cm_s >= 1.5:
                    self.escape_active_ms = 0
                else:
                    return eq_deg + direction * MINUS_ESCAPE_PULSE_DEG, True

            if abs(err_cm) > MINUS_STALL_DIST_CM and abs(v_cm_s) < MINUS_STALL_SPEED_CM_S:
                self.minus_stall_ms += dt_ms
                if self.minus_stall_ms >= MINUS_STALL_MS:
                    self.minus_stall_ms = 0
                    self.escape_active_ms = MINUS_ESCAPE_PULSE_MS
                    direction = -1.0 if err_cm < 0.0 else 1.0
                    return eq_deg + direction * MINUS_ESCAPE_PULSE_DEG, True
            else:
                self.minus_stall_ms = 0

            # C1 连续“线性-平方根”减速速度曲线
            v_ref = c1_approach_speed(
                err_cm, MINUS_MAX_SPEED_CM_S, MINUS_DECEL_CM_S2,
                MINUS_PROFILE_SPLICE_CM
            )
            net_deg = clamp(
                MINUS_TRACK_KV * (v_ref - v_cm_s),
                -MINUS_TRACK_MAX_NET_DEG,
                MINUS_TRACK_MAX_NET_DEG,
            )
            fast = (actual_theta_deg - eq_deg) * net_deg < 0.0
            return eq_deg + net_deg, fast

        # ------------------------------------------------------------
        # 阶段 3：CATCH (-5 cm 精准接停与锁死)
        # ------------------------------------------------------------
        if self.phase == self.PHASE_CATCH:
            return self._update_catch(
                x_cm, v_cm_s, actual_theta_deg, now_ms, dt_ms, dt_s
            )

        # ------------------------------------------------------------
        # 阶段 4：DONE (持续锁在 theta_eq(x) 零漂移)
        # ------------------------------------------------------------
        self.final_x_cm = x_cm
        return eq_deg, False

    def _update_catch(self, x_cm, v_cm_s, actual_theta_deg, now_ms, dt_ms, dt_s):
        err_cm = -MOVE_DISTANCE_CM - x_cm
        eq_deg = self.theta_eq(x_cm)

        if self.nudge_cooldown_ms > 0:
            self.nudge_cooldown_ms = max(0, self.nudge_cooldown_ms - dt_ms)

        # 验收窗口检测：连续 280 ms 同时满足位置、速度、窗内漂移与倾角要求
        theta_dev = abs(actual_theta_deg - eq_deg)
        if (abs(err_cm) <= DONE_MAX_ERR_CM
                and abs(v_cm_s) <= DONE_MAX_SPEED_CM_S
                and theta_dev <= DONE_MAX_THETA_DEV_DEG
                and not self.nudge_active):
            if self.done_hold_start_ms == 0:
                self.done_hold_start_ms = now_ms
            self.done_window.append((now_ms, x_cm))
            cutoff = now_ms - DONE_HOLD_MS
            while len(self.done_window) > 2 and self.done_window[1][0] <= cutoff:
                self.done_window.pop(0)
            if (now_ms - self.done_hold_start_ms) >= DONE_HOLD_MS:
                xs = [p[1] for p in self.done_window]
                if (max(xs) - min(xs)) <= DONE_MAX_DRIFT_CM:
                    self.phase = self.PHASE_DONE
                    self.done_ms = now_ms
                    self.final_x_cm = x_cm
                    return eq_deg, False
        else:
            self.done_hold_start_ms = 0
            self.done_window.clear()

        # 善用静摩擦锁球：进内圈且低速立即回到局部平衡角 theta_eq(x)
        if abs(err_cm) <= CATCH_LOCK_ERR_CM and abs(v_cm_s) <= CATCH_LOCK_SPEED_CM_S:
            self.nudge_active = False
            self.catch_stall_ms = 0
            # 仅在明显慢溜时微学零位偏置，静止锁死时不积分防止漂出死区
            if abs(v_cm_s) > 0.35:
                self.local_bias_deg = clamp(
                    self.local_bias_deg - CATCH_BIAS_KI * v_cm_s * dt_s * 0.2,
                    -CATCH_BIAS_LIMIT_DEG,
                    CATCH_BIAS_LIMIT_DEG,
                )
            return self.theta_eq(x_cm), False

        # 脉冲-滑行微点动（Pulse-Coast）：停死在 0.48 cm 外超过 90 ms 发短脉冲，起动即撤回
        if self.nudge_active:
            self.nudge_active_ms += dt_ms
            moved = (self.nudge_dir * v_cm_s) >= CATCH_NUDGE_RELEASE_V_CM_S
            inside = abs(err_cm) <= CATCH_NUDGE_ERR_CM
            timed_out = self.nudge_active_ms >= CATCH_NUDGE_MAX_MS
            if moved or inside or timed_out:
                self.nudge_active = False
                self.nudge_cooldown_ms = CATCH_NUDGE_COOLDOWN_MS
                if timed_out and not moved:
                    self.nudge_deg = min(
                        CATCH_NUDGE_MAX_DEG,
                        self.nudge_deg + CATCH_NUDGE_STEP_DEG,
                    )
                else:
                    self.nudge_deg = CATCH_NUDGE_INIT_DEG
                return eq_deg, True
            return eq_deg + self.nudge_dir * self.nudge_deg, True

        if (self.nudge_cooldown_ms <= 0
                and abs(err_cm) > CATCH_NUDGE_ERR_CM
                and abs(v_cm_s) < CATCH_NUDGE_SPEED_CM_S):
            self.catch_stall_ms += dt_ms
            if self.catch_stall_ms >= CATCH_NUDGE_STALL_MS:
                self.catch_stall_ms = 0
                self.nudge_active = True
                self.nudge_active_ms = 0
                self.nudge_dir = 1.0 if err_cm > 0.0 else -1.0
                self.nudge_count += 1
                return eq_deg + self.nudge_dir * self.nudge_deg, True
        else:
            self.catch_stall_ms = 0

        # 极轻粘性阻尼 + 慢偏置积分自适应
        if abs(err_cm) <= 1.2 and abs(v_cm_s) <= 1.5:
            self.local_bias_deg = clamp(
                self.local_bias_deg + CATCH_BIAS_KI * err_cm * dt_s,
                -CATCH_BIAS_LIMIT_DEG,
                CATCH_BIAS_LIMIT_DEG,
            )
        net_deg = clamp(
            CATCH_SOFT_KP * err_cm - CATCH_DAMP_KV * v_cm_s,
            -3.2,
            3.2,
        )
        return self.theta_eq(x_cm) + net_deg, (abs(v_cm_s) > 2.0)


# ============================================================
# 11. 第 4 / 5 / 6 题行进间主动抗扰稳球控制器（HOLD）
# ============================================================
class HoldController:
    """车体加减速、过弯离心力与路面颠簸下的主动抗扰稳球控制器。"""

    def __init__(self, bow_comp_deg_per_cm=BOW_COMP_DEG_PER_CM):
        self.bow_comp = float(bow_comp_deg_per_cm)
        self.reset(0.0)

    def reset(self, target_cm=0.0):
        self.target_cm = float(target_cm)
        self.hold_bias_deg = 0.0
        self.stall_ms = 0
        self.nudge_active = False
        self.nudge_dir = 0.0
        self.nudge_ms = 0
        self.nudge_cooldown_ms = 0
        self.max_error_cm = 0.0
        self.violation_count = 0

    def base_eq_deg(self):
        return self.bow_comp * self.target_cm

    def update(self, x_cm, v_cm_s, dt_ms):
        dt_s = clamp(dt_ms / 1000.0, 0.005, 0.100)
        err_cm = self.target_cm - x_cm
        abs_err = abs(err_cm)
        if abs_err > self.max_error_cm:
            self.max_error_cm = abs_err
        if abs_err > COMPETITION_MAX_ERROR_CM:
            self.violation_count += 1

        if self.nudge_cooldown_ms > 0:
            self.nudge_cooldown_ms = max(0, self.nudge_cooldown_ms - dt_ms)

        # 弯道持续离心力积分补偿 + 4× 抗积分反伤（Anti-Windup 快速泄放）
        if err_cm * self.hold_bias_deg < 0.0:
            # 出弯误差反向：以 4 倍速率快速泄放旧积分，防反甩冲出 1 cm 红线
            decay = math.exp(
                -HOLD_BIAS_ANTIWINDUP_MULT * HOLD_BIAS_DECAY_PER_S * dt_s
            )
            self.hold_bias_deg *= decay
            self.hold_bias_deg += HOLD_BIAS_KI * 1.5 * err_cm * dt_s
        elif abs_err > 0.12:
            self.hold_bias_deg += HOLD_BIAS_KI * err_cm * dt_s
        else:
            self.hold_bias_deg *= math.exp(-HOLD_BIAS_DECAY_PER_S * dt_s)
        self.hold_bias_deg = clamp(
            self.hold_bias_deg, -HOLD_BIAS_MAX_DEG, HOLD_BIAS_MAX_DEG
        )

        # 直道/停车静摩擦微偏拉回
        if self.nudge_active:
            self.nudge_ms += dt_ms
            if (self.nudge_dir * v_cm_s >= 1.0
                    or abs_err <= 0.25
                    or self.nudge_ms >= HOLD_NUDGE_MAX_MS):
                self.nudge_active = False
                self.nudge_cooldown_ms = HOLD_NUDGE_COOLDOWN_MS
            else:
                net_deg = clamp(
                    self.nudge_dir * HOLD_NUDGE_NET_DEG + self.hold_bias_deg,
                    -HOLD_MAX_NET_DEG,
                    HOLD_MAX_NET_DEG,
                )
                return self.base_eq_deg() + net_deg, True

        if (self.nudge_cooldown_ms <= 0
                and abs_err > HOLD_STALL_ERR_CM
                and abs(v_cm_s) < HOLD_STALL_SPEED_CM_S):
            self.stall_ms += dt_ms
            if self.stall_ms >= HOLD_STALL_MS:
                self.stall_ms = 0
                self.nudge_active = True
                self.nudge_ms = 0
                self.nudge_dir = 1.0 if err_cm > 0.0 else -1.0
                net_deg = clamp(
                    self.nudge_dir * HOLD_NUDGE_NET_DEG + self.hold_bias_deg,
                    -HOLD_MAX_NET_DEG,
                    HOLD_MAX_NET_DEG,
                )
                return self.base_eq_deg() + net_deg, True
        else:
            self.stall_ms = 0

        pd_deg = HOLD_KP_DEG_PER_CM * err_cm - HOLD_KD_DEG_PER_CM_S * v_cm_s
        net_deg = clamp(
            pd_deg + self.hold_bias_deg,
            -HOLD_MAX_NET_DEG,
            HOLD_MAX_NET_DEG,
        )
        fast = abs_err > 0.55 or abs(v_cm_s) > 4.0
        return self.base_eq_deg() + net_deg, fast


# ============================================================
# 12. 赛题 2~6 统一任务调度器
# ============================================================
class UnifiedTaskController:
    """整合任务 2~6、任务 6 9 帧锁点握手、丢球保护与 8 字节状态上报。"""

    def __init__(self, bow_comp_deg_per_cm=BOW_COMP_DEG_PER_CM):
        self.bow_comp = float(bow_comp_deg_per_cm)
        self.estimator = BallStateEstimator()
        self.q3 = Q3Controller(bow_comp_deg_per_cm=self.bow_comp)
        self.hold = HoldController(bow_comp_deg_per_cm=self.bow_comp)

        self.task_id = 0
        self.state = STATE_IDLE
        self.start_ms = 0
        self.done_ms = 0
        self.elapsed_ms = 0
        self.time_limit_ms = 0
        self.deadline_missed = False
        self.ball_valid = False
        self.lost_returning = False

        self.capture_samples = []
        self.capture_span_cm = 0.0
        self.target_cm = 0.0
        self.target_locked = False
        self.theta_cmd_deg = 0.0
        self.last_update_ms = 0

    @staticmethod
    def task_time_limit_ms(task_id):
        limits = {
            TASK_CAR_LAP: TASK2_TIME_LIMIT_MS,
            TASK_STATIC_SWING: TASK3_TIME_LIMIT_MS,
            TASK_CENTER_TO_B: TASK4_TIME_LIMIT_MS,
            TASK_CENTER_LAP: TASK5_TIME_LIMIT_MS,
            TASK_ARBITRARY_LAP: TASK6_TIME_LIMIT_MS,
        }
        return limits.get(task_id, 0)

    def is_active(self):
        return self.state in (
            STATE_CAR_ONLY,
            STATE_CAPTURE_TARGET,
            STATE_TO_CENTER,
            STATE_TO_POSITIVE,
            STATE_TO_NEGATIVE,
        )

    def status_state(self):
        if (self.is_active()
                and self.task_id != TASK_CAR_LAP
                and not self.ball_valid):
            return STATE_BALL_LOST
        if self.is_active() and self.deadline_missed:
            return STATE_TIMEOUT
        return self.state

    def position_x10_cm(self):
        val = int(round(self.estimator.x_cm * 10.0))
        return int(clamp(val, -128, 127))

    def start_task(self, task_id, now_ms, raw_x_cm, ball_valid):
        if task_id not in SUPPORTED_TASKS:
            return False
        if task_id != TASK_CAR_LAP and not ball_valid:
            return False
        self.task_id = task_id
        self.start_ms = now_ms
        self.last_update_ms = now_ms
        self.elapsed_ms = 0
        self.time_limit_ms = self.task_time_limit_ms(task_id)
        self.deadline_missed = False
        self.lost_returning = False
        self.capture_samples.clear()
        self.capture_span_cm = 0.0
        self.target_locked = False

        if ball_valid:
            self.estimator.reset()
            self.estimator.update(raw_x_cm, True, now_ms)

        if task_id == TASK_CAR_LAP:
            self.state = STATE_CAR_ONLY
            self.target_cm = 0.0
        elif task_id == TASK_STATIC_SWING:
            self.q3.reset(now_ms)
            self.state = STATE_TO_POSITIVE
            self.target_cm = MOVE_DISTANCE_CM
        elif task_id in (TASK_CENTER_TO_B, TASK_CENTER_LAP):
            self.hold.reset(0.0)
            self.state = STATE_TO_CENTER
            self.target_cm = 0.0
            self.target_locked = True
        elif task_id == TASK_ARBITRARY_LAP:
            self.state = STATE_CAPTURE_TARGET
            self.target_cm = raw_x_cm
            self.capture_samples.append(raw_x_cm)
        return True

    def abort(self):
        self.state = STATE_ABORTED
        self.lost_returning = False

    def _try_lock_task6(self):
        if len(self.capture_samples) < TARGET_CAPTURE_SAMPLES:
            return False
        ordered = sorted(self.capture_samples)
        trimmed = ordered[
            TARGET_CAPTURE_TRIM:TARGET_CAPTURE_SAMPLES - TARGET_CAPTURE_TRIM
        ]
        self.capture_span_cm = ordered[-1] - ordered[0]
        if self.capture_span_cm > TARGET_CAPTURE_MAX_SPAN_CM:
            return False
        locked = sum(trimmed) / len(trimmed)
        self.target_cm = locked
        self.target_locked = True
        self.hold.reset(locked)
        self.state = STATE_TO_CENTER
        return True

    def update(self, raw_x_cm, valid, now_ms, actual_theta_deg, held=False):
        """单周期闭环更新，返回 (theta_target_deg or None, fast_reversal)。"""
        dt_ms = max(5, min(100, now_ms - self.last_update_ms)) if self.last_update_ms else 33
        self.last_update_ms = now_ms

        if self.is_active():
            self.elapsed_ms = max(0, now_ms - self.start_ms)
            if self.time_limit_ms > 0 and self.elapsed_ms > self.time_limit_ms:
                self.deadline_missed = True

        self.ball_valid = bool(valid or held)
        x_cm, v_cm_s = self.estimator.update(raw_x_cm, valid, now_ms)

        if self.state == STATE_CAR_ONLY:
            return None, False

        if self.state == STATE_CAPTURE_TARGET:
            if valid:
                self.capture_samples.append(raw_x_cm)
                if len(self.capture_samples) > TARGET_CAPTURE_SAMPLES:
                    self.capture_samples.pop(0)
                if self._try_lock_task6():
                    # 锁点成功：立刻预倾到局部平衡角 theta_eq(target_cm) 抵消管弧度
                    self.theta_cmd_deg = self.hold.base_eq_deg()
                    return self.theta_cmd_deg, False
            if self.elapsed_ms >= TARGET_CAPTURE_TIMEOUT_MS:
                self.state = STATE_ERROR
                return 0.0, False
            return None, False

        if self.state not in (
            STATE_TO_CENTER, STATE_TO_POSITIVE, STATE_TO_NEGATIVE, STATE_DONE
        ):
            return None, False

        # 丢球保护：超过 120 ms 缓归水平，短丢保持惯性外推或当前倾角
        if not valid:
            if self.estimator.lost_ms(now_ms) > BALL_LOST_STOP_MS:
                self.lost_returning = True
                dt_s = dt_ms / 1000.0
                step = LOST_LEVEL_RATE_DEG_S * dt_s
                if actual_theta_deg > 0.0:
                    target = max(0.0, actual_theta_deg - step)
                else:
                    target = min(0.0, actual_theta_deg + step)
                self.theta_cmd_deg = target
                return target, False
            return None, False

        self.lost_returning = False

        if self.task_id == TASK_STATIC_SWING:
            prev_phase = self.q3.phase
            theta_cmd, fast = self.q3.update(
                x_cm, v_cm_s, actual_theta_deg, now_ms, dt_ms
            )
            self.state = self.q3.protocol_state()
            self.target_cm = (
                MOVE_DISTANCE_CM
                if self.q3.phase == Q3Controller.PHASE_TO_PLUS
                else -MOVE_DISTANCE_CM
            )
            if prev_phase != Q3Controller.PHASE_DONE and self.q3.phase == Q3Controller.PHASE_DONE:
                self.done_ms = now_ms
            self.theta_cmd_deg = theta_cmd
            return theta_cmd, fast

        # 任务 4 / 5 / 6：行进间主动抗扰稳球
        theta_cmd, fast = self.hold.update(x_cm, v_cm_s, dt_ms)
        self.theta_cmd_deg = theta_cmd
        return theta_cmd, fast


# ============================================================
# 13. 双机命令处理、状态上报与 MaixCAM2 主入口
# ============================================================
def send_status(host_uart, ctrl):
    if host_uart is None:
        return
    pos_byte = ctrl.position_x10_cm() + 128
    elapsed_ds = min(255, ctrl.elapsed_ms // 100)
    host_uart.write(make_frame(
        TYPE_STATUS,
        ctrl.status_state(),
        1 if ctrl.ball_valid else 0,
        pos_byte,
        elapsed_ds,
    ))


def process_host_commands(host_uart, receiver, ctrl, motor, raw_x_cm,
                          ball_valid, now_ms):
    if host_uart is None:
        return False
    raw = host_uart.read()
    if not raw:
        return False
    changed = False
    for frame in receiver.feed(raw):
        ftype = frame[2]
        if ftype == TYPE_START_TASK:
            task_id = frame[3]
            if task_id not in SUPPORTED_TASKS:
                changed = True
                continue
            if ctrl.is_active():
                if ctrl.task_id == task_id and task_id == TASK_ARBITRARY_LAP:
                    continue
                changed = True
                continue
            if (ctrl.state == STATE_DONE
                    and (now_ms - ctrl.done_ms) < DONE_RESTART_GUARD_MS):
                changed = True
                continue
            if task_id != TASK_CAR_LAP and not ball_valid:
                changed = True
                continue
            if task_id == TASK_CAR_LAP:
                motor.stop()
            else:
                motor.prepare_balance()
            ctrl.start_task(task_id, now_ms, raw_x_cm, ball_valid)
            print("V2_START_ACCEPTED,TASK:%d,LIMIT_MS:%d" % (
                task_id, ctrl.time_limit_ms
            ))
            changed = True
        elif ftype == TYPE_STOP:
            if ctrl.state in (STATE_IDLE, STATE_ABORTED):
                changed = True
                continue
            stopped_task = ctrl.task_id
            ctrl.abort()
            if stopped_task == TASK_ARBITRARY_LAP:
                motor.move_absolute_pulses(motor.level_offset_pulses, force=True)
                motor.theta_deg = 0.0
            else:
                motor.stop()
            print("V2_STOP,TASK:%d,ELAPSED_MS:%d" % (
                stopped_task, ctrl.elapsed_ms
            ))
            changed = True
    return changed


def run():
    """MaixCAM2 上板运行入口（延迟导入 maix 模块以兼容 PC 仿真）。"""
    from maix import app, camera, display, err, image, pinmap, uart

    for pin_name, func_name in MOTOR_UART_PINS.items():
        err.check_raise(
            pinmap.set_pin_function(pin_name, func_name),
            "Motor pinmap failed: %s -> %s" % (pin_name, func_name),
        )
    motor_uart = uart.UART(MOTOR_UART_DEV, MOTOR_UART_BAUD)

    host_uart = None
    if ENABLE_HOST_UART:
        for pin_name, func_name in HOST_UART_PINS.items():
            err.check_raise(
                pinmap.set_pin_function(pin_name, func_name),
                "Host pinmap failed: %s -> %s" % (pin_name, func_name),
            )
        host_uart = uart.UART(HOST_UART_DEV, HOST_UART_BAUD)

    cam = camera.Camera(IMG_W, IMG_H, image.Format.FMT_RGB888, fps=CAMERA_FPS)
    cam.hmirror(1 if SENSOR_HMIRROR else 0)
    cam.vflip(1 if SENSOR_VFLIP else 0)
    for _ in range(5):
        cam.read()
    if MANUAL_EXPOSURE_US > 0:
        cam.exposure(MANUAL_EXPOSURE_US)
    if MANUAL_GAIN > 0:
        cam.gain(MANUAL_GAIN)

    disp = display.Display() if ENABLE_DISPLAY else None
    motor = EmmV5Motor(motor_uart)
    motor.enable()
    motor.clear_position()  # 开机物理水平刻线对齐后仅清零一次！

    tracker = BallTracker()
    ctrl = UnifiedTaskController()
    receiver = FrameReceiver()

    last_status_ms = monotonic_ms()
    last_disp_ms = last_status_ms
    last_log_ms = last_status_ms
    last_ctrl_ms = last_status_ms
    last_fps_ms = last_status_ms
    fps_cnt = 0
    fps = float(CAMERA_FPS)
    standalone_ready_ms = 0

    send_status(host_uart, ctrl)
    print("MAIXCAM2_V2_READY,ITER:%d,FPS:%d,MOTOR:%s,HOST:%s" % (
        PROGRAM_ITERATION, CAMERA_FPS, MOTOR_UART_DEV,
        HOST_UART_DEV if ENABLE_HOST_UART else "DISABLED",
    ))

    try:
        while not app.need_exit():
            img = cam.read()
            if img is None:
                pytime.sleep(0.002)
                continue

            now_ms = monotonic_ms()
            det = tracker.detect_maix(img)
            raw_x_cm = det.raw_cm if det.valid else ctrl.estimator.x_cm

            fps_cnt += 1
            if now_ms - last_fps_ms >= 500:
                fps = fps_cnt * 1000.0 / max(1, now_ms - last_fps_ms)
                fps_cnt = 0
                last_fps_ms = now_ms

            if process_host_commands(
                host_uart, receiver, ctrl, motor, raw_x_cm, det.valid, now_ms
            ):
                send_status(host_uart, ctrl)
                last_status_ms = now_ms

            # 脱机单测自动触发（方便无 MSPM0 手推/台架调试）
            if not ENABLE_HOST_UART and ctrl.state == STATE_IDLE and det.valid:
                if STANDALONE_MODE == "q3":
                    if abs(raw_x_cm) <= STANDALONE_Q3_START_ZONE_CM:
                        if standalone_ready_ms == 0:
                            standalone_ready_ms = now_ms
                        elif (now_ms - standalone_ready_ms) >= STANDALONE_AUTO_START_STABLE_MS:
                            motor.prepare_balance()
                            ctrl.start_task(TASK_STATIC_SWING, now_ms, raw_x_cm, True)
                            standalone_ready_ms = 0
                    else:
                        standalone_ready_ms = 0
                elif STANDALONE_MODE == "hold_0":
                    motor.prepare_balance()
                    ctrl.start_task(TASK_CENTER_LAP, now_ms, raw_x_cm, True)
                elif STANDALONE_MODE == "hold_any":
                    motor.prepare_balance()
                    ctrl.start_task(TASK_ARBITRARY_LAP, now_ms, raw_x_cm, True)

            motor.drain_rx()
            dt_s = clamp((now_ms - last_ctrl_ms) / 1000.0, 0.005, 0.100)
            last_ctrl_ms = now_ms
            prev_state = ctrl.state
            theta_cmd, fast_rev = ctrl.update(
                raw_x_cm, det.valid, now_ms, motor.theta_deg, held=det.held
            )
            if theta_cmd is not None:
                motor.command_angle(theta_cmd, dt_s, fast_reversal=fast_rev)

            if (ctrl.task_id == TASK_STATIC_SWING
                    and ctrl.state == STATE_DONE
                    and prev_state != STATE_DONE):
                plus_err = abs(ctrl.q3.plus_peak_cm - MOVE_DISTANCE_CM)
                final_err = abs(ctrl.q3.final_x_cm + MOVE_DISTANCE_CM)
                within_5s = ctrl.elapsed_ms <= TASK3_TIME_LIMIT_MS
                passed = (
                    within_5s
                    and plus_err <= COMPETITION_MAX_ERROR_CM
                    and final_err <= COMPETITION_MAX_ERROR_CM
                )
                print(
                    "V2_Q3_DONE,ELAPSED_MS:%d,PX:%.2f,PERR:%.2f,"
                    "FX:%.2f,FERR:%.2f,NUDGE:%d,PASS:%d" % (
                        ctrl.elapsed_ms,
                        ctrl.q3.plus_peak_cm,
                        plus_err,
                        ctrl.q3.final_x_cm,
                        final_err,
                        ctrl.q3.nudge_count,
                        1 if passed else 0,
                    )
                )
                send_status(host_uart, ctrl)
                last_status_ms = now_ms

            if ((ctrl.is_active() or ctrl.state == STATE_DONE)
                    and (now_ms - last_log_ms) >= TUNING_REPORT_INTERVAL_MS):
                print(
                    "V2_TUNE,Q:%d,ST:%d,MS:%d,X:%.2f,V:%.2f,TGT:%.2f,"
                    "TH:%.2f,CMD:%.2f,FPS:%.1f" % (
                        ctrl.task_id, ctrl.status_state(), ctrl.elapsed_ms,
                        ctrl.estimator.x_cm, ctrl.estimator.v_cm_s,
                        ctrl.target_cm, motor.theta_deg, ctrl.theta_cmd_deg, fps,
                    )
                )
                last_log_ms = now_ms

            if (now_ms - last_status_ms) >= STATUS_INTERVAL_MS:
                send_status(host_uart, ctrl)
                last_status_ms = now_ms

            if disp is not None and (now_ms - last_disp_ms) >= DISPLAY_INTERVAL_MS:
                c_green = image.Color.from_rgb(0, 255, 0)
                c_yellow = image.Color.from_rgb(255, 255, 0)
                c_red = image.Color.from_rgb(255, 0, 0)
                c_cyan = image.Color.from_rgb(0, 200, 200)
                c_white = image.Color.from_rgb(255, 255, 255)
                rx, ry, rw, rh = BALL_ROI
                img.draw_rect(rx, ry, rw, rh, color=c_green, thickness=2)
                img.draw_line(0, int(EXPECTED_Y), IMG_W - 1, int(EXPECTED_Y),
                              color=c_yellow, thickness=1)
                for px_mark in (CALIB_MINUS5_PX, CALIB_ZERO_PX, CALIB_PLUS5_PX):
                    ix = int(round(px_mark))
                    img.draw_line(ix, ry, ix, ry + rh, color=c_cyan, thickness=1)
                tgt_ix = int(round(cm_to_px(ctrl.target_cm)))
                img.draw_line(tgt_ix, ry - 10, tgt_ix, ry + rh + 10,
                              color=c_white, thickness=2)
                if det.valid or det.held:
                    dx = int(round(det.raw_px))
                    dy = int(round(det.cy))
                    dr = max(3, int(round(det.radius)))
                    img.draw_circle(
                        dx, dy, dr,
                        color=c_yellow if det.valid else c_red, thickness=2
                    )
                hud = "V2 Q%d ST:%d X:%.2f V:%.1f TH:%.1f %.0fFPS" % (
                    ctrl.task_id, ctrl.status_state(), ctrl.estimator.x_cm,
                    ctrl.estimator.v_cm_s, motor.theta_deg, fps,
                )
                img.draw_string(8, 8, hud, color=c_white, scale=1.2, thickness=1)
                disp.show(img)
                last_disp_ms = now_ms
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
        print("MAIXCAM2_V2_STOPPED")
