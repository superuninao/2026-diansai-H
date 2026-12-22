"""MaixCAM2 v2 第 1 步台架工具：步进电机极性、脉冲比例与 ACCEL/RPM 顺滑度验证。

使用说明（100% 单文件零本地依赖，直接在 MaixVision 运行；建议先不放钢球）：
1. 核对接线：MaixCAM2 `B0` (UART2_TX) -> Emm_V5 `RX`，`B1` (UART2_RX) -> Emm_V5 `TX`，共地。
2. 先将摆杆对齐支架机械水平刻线再运行本脚本；脚本开机后仅清零一次当前零位（`0x0A`）。
3. 观察摆杆执行 `+2.0° -> 0° -> -2.0° -> 0°` 柔和点动：
   - 放球验证极性时，逻辑 `+2.0°` 必须让钢球向画面右侧（`+5 cm` 端）滚动；若方向相反，
     把 `MOTOR_SIGN` 从 `-1` 改为 `+1`（并同步修改 `main_maixcam2_v2.py`）。
   - 如需对比不同 `(RPM, ACCEL)` 档位手感（例如验证 `ACCEL=5` 龟速坑 vs `ACCEL=0, RPM=20`），
     可开启 `RUN_PROFILE_COMPARE = True`。
"""

import time as pytime

# ============================================================
# 硬件与台架测试参数（换车按实测修改）
# ============================================================
MOTOR_UART_DEV = "/dev/ttyS2"
MOTOR_UART_PINS = {"B0": "UART2_TX", "B1": "UART2_RX"}
MOTOR_UART_BAUD = 115200

MOTOR_ADDR = 0x01
MOTOR_PULSES_PER_DEG = 88.0   # 每 1° 摆杆真实倾角对应的驱动器脉冲数
MOTOR_SIGN = -1               # 逻辑正角（推球向 +5 cm）对应的驱动器方向符号
LEVEL_OFFSET_PULSES = 0       # 水平零位微调偏置
HARD_MAX_DEG = 5.5            # 台架安全硬限幅（度），严禁大角度冲击

TEST_JOG_DEG = 2.0            # 极性验证点动幅度（度）
TEST_HOLD_MS = 1200           # 每步驻留时间（ms）
DEFAULT_RPM = 20              # v2 实机验收最顺滑匀速档
DEFAULT_ACCEL = 0             # 关闭驱动器慢斜坡，交由软件斜率限幅

# 设为 True 时会依次用多组 (RPM, ACCEL) 执行 3.0° 往返，便于实测对比换向速度与顺滑度
RUN_PROFILE_COMPARE = False
COMPARE_JOG_DEG = 3.0
COMPARE_PROFILES = (
    ("v2_smooth_recommended", 20, 0),
    ("faster_direct", 35, 0),
    ("trap_high_acc", 200, 240),
    ("slow_ramp_pitfall", 200, 5),
)


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def build_enable_cmd(addr=MOTOR_ADDR):
    return bytes((addr & 0xFF, 0xF3, 0xAB, 0x01, 0x00, 0x6B))


def build_stop_cmd(addr=MOTOR_ADDR):
    return bytes((addr & 0xFF, 0xFE, 0x98, 0x00, 0x6B))


def build_clear_pos_cmd(addr=MOTOR_ADDR):
    return bytes((addr & 0xFF, 0x0A, 0x6D, 0x6B))


def deg_to_pulses(theta_deg, pulses_per_deg=MOTOR_PULSES_PER_DEG,
                  motor_sign=MOTOR_SIGN, level_offset=LEVEL_OFFSET_PULSES):
    clamped = clamp(theta_deg, -HARD_MAX_DEG, HARD_MAX_DEG)
    sign = 1 if motor_sign >= 0 else -1
    return int(level_offset) + int(round(sign * clamped * float(pulses_per_deg)))


def build_move_abs_cmd(pulses, speed_rpm=DEFAULT_RPM, accel=DEFAULT_ACCEL,
                       addr=MOTOR_ADDR):
    max_p = int(round(HARD_MAX_DEG * MOTOR_PULSES_PER_DEG)) + abs(LEVEL_OFFSET_PULSES)
    p = int(clamp(pulses, -max_p, max_p))
    spd = int(clamp(speed_rpm, 1, 3000))
    acc = int(clamp(accel, 0, 255))
    direction = 0x01 if p >= 0 else 0x00
    mag = abs(p)
    return bytes((
        addr & 0xFF,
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


def _sleep_check_exit(app_mod, duration_ms):
    end_ns = pytime.monotonic_ns() + int(duration_ms) * 1_000_000
    while pytime.monotonic_ns() < end_ns:
        if app_mod.need_exit():
            return False
        pytime.sleep(0.02)
    return True


def run():
    """MaixCAM2 上板运行入口（延迟导入 maix 模块）。"""
    from maix import app, err, pinmap, uart

    for pin_name, func_name in MOTOR_UART_PINS.items():
        err.check_raise(
            pinmap.set_pin_function(pin_name, func_name),
            "Motor pinmap failed: %s -> %s" % (pin_name, func_name),
        )
    motor_uart = uart.UART(MOTOR_UART_DEV, MOTOR_UART_BAUD)

    def send_and_log(tag, cmd):
        motor_uart.read()  # 清空残留回包
        motor_uart.write(cmd)
        pytime.sleep(0.03)
        rx = motor_uart.read()
        rx_hex = rx.hex(" ").upper() if rx else "NONE"
        print("BENCH,%s,TX:%s,RX:%s" % (tag, cmd.hex(" ").upper(), rx_hex))
        if rx and b"\x00\xee\x6b" in rx:
            print("WARN: 收到驱动器错误回包 (00 EE 6B)，请检查地址、波特率或指令格式！")

    try:
        print(
            "STEP1_MOTOR_BENCH_START,DEV:%s,SIGN:%d,PPD:%.1f,RPM:%d,ACC:%d"
            % (MOTOR_UART_DEV, MOTOR_SIGN, MOTOR_PULSES_PER_DEG,
               DEFAULT_RPM, DEFAULT_ACCEL)
        )
        send_and_log("ENABLE", build_enable_cmd())
        if not _sleep_check_exit(app, 200):
            return
        send_and_log("CLEAR_ZERO", build_clear_pos_cmd())
        if not _sleep_check_exit(app, 300):
            return

        # 1) 极性核验序列：+TEST_JOG_DEG -> 0 -> -TEST_JOG_DEG -> 0
        seq = (
            ("PLUS_JOG", TEST_JOG_DEG),
            ("RETURN_ZERO_1", 0.0),
            ("MINUS_JOG", -TEST_JOG_DEG),
            ("RETURN_ZERO_2", 0.0),
        )
        for label, deg in seq:
            pulses = deg_to_pulses(deg)
            print("ACTION,%s,DEG:%+.2f,PULSES:%+d (确认 +DEG 让球向 +5cm 侧滚)" % (
                label, deg, pulses
            ))
            send_and_log(label, build_move_abs_cmd(pulses, DEFAULT_RPM, DEFAULT_ACCEL))
            if not _sleep_check_exit(app, TEST_HOLD_MS):
                return

        # 2) 可选：多档位 (RPM, ACCEL) 换向对比
        if RUN_PROFILE_COMPARE:
            for name, rpm, acc in COMPARE_PROFILES:
                print("PROFILE_TEST,%s,RPM:%d,ACC:%d,DEG:+/-%.1f" % (
                    name, rpm, acc, COMPARE_JOG_DEG
                ))
                for step_deg in (COMPARE_JOG_DEG, -COMPARE_JOG_DEG, 0.0):
                    p = deg_to_pulses(step_deg)
                    send_and_log(
                        "%s_%+.1f" % (name, step_deg),
                        build_move_abs_cmd(p, rpm, acc),
                    )
                    if not _sleep_check_exit(app, 1000):
                        return

        print("STEP1_MOTOR_BENCH_DONE")
    finally:
        try:
            motor_uart.write(build_stop_cmd())
        except Exception:
            pass
        try:
            motor_uart.close()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("STEP1_MOTOR_BENCH_STOPPED")
