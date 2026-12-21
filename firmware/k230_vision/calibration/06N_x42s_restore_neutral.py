"""Step 06N: restore the measured neutral angle after unloaded back-drive.

Target: 01Studio CanMV K230 / CanMV IDE.

Remove the ball before use. Startup is read-only and permits only a bounded
correction toward the measured -1.7853 degree level pose. After a long KEY
release, the pulse count and direction are computed again from live encoder
feedback. No zero, origin, configuration, or persistent command is sent.

While moving, press KEY or stop the IDE to request immediate stop and disable.
On success the motor remains enabled at the recovered level position.
"""

import gc
import os
import time

from machine import FPIOA
from machine import Pin
from machine import UART


MOTOR_UART_ID = UART.UART1
MOTOR_TX_HEADER_PIN = 8
MOTOR_RX_HEADER_PIN = 10
MOTOR_TX_IO = 3
MOTOR_RX_IO = 4
KEY_GPIO = 21
MOTOR_ADDRESS = 1
MOTOR_BAUDRATE = 115200

FIXED_CHECKSUM = 0x6B
VERSION_CODE = 0x1F
VERSION_LENGTH = 7
CONFIG_CODE = 0x42
CONFIG_LENGTH = 33
STATE_CODE = 0x43
STATE_LENGTH = 31

ENABLE_CODE = 0xF3
POSITION_CONTROL_CODE = 0xFD
STOP_CODE = 0xFE
CONTROL_REPLY_LENGTH = 4
CONTROL_OK = 0x02

MOTOR_BOOT_WAIT_MS = 3000
QUERY_TIMEOUT_MS = 300
CONTROL_TIMEOUT_MS = 500
POLL_PERIOD_MS = 80
MOVE_TIMEOUT_MS = 3500

TEST_SPEED_RPM = 1
TEST_ACCELERATION = 10
RELATIVE_TO_CURRENT_MODE = 0x02
NO_SYNC = 0x00

# Session-specific mechanical neutral target; re-measure after reassembly.
EXPECTED_FINAL_DEG = -1.7853
EXPECTED_FINAL_TOLERANCE_DEG = 0.30
SUPPORTED_MICROSTEPS = (16, 32)
MAX_CORRECTION_DEG = 3.00

MIN_OUTWARD_DELTA_DEG = 0.20
MAX_OUTWARD_DELTA_DEG = 3.20
RETURN_TOLERANCE_DEG = 0.15
# During a move the internal target can lead the encoder by a fraction of a
# degree. Only the settled state uses the tight final error threshold.
MAX_TRANSIENT_POSITION_ERROR_DEG = 2.00
MAX_POSITION_ERROR_DEG = 0.20
MAX_ALLOWED_RPM = 3

BUTTON_DEBOUNCE_MS = 25
BUTTON_LONG_PRESS_MS = 1200


uart = None
key = None
completed = False
motion_armed = False
abort_sent = False


def set_pin_function(fpioa, io_number, function, label):
    try:
        fpioa.set_function(io_number, function)
    except Exception as exc:
        raise RuntimeError("FPIOA %s failed: %s" % (label, exc))


def hex_bytes(data):
    if not data:
        return "-"
    return " ".join("%02X" % value for value in data)


def read_u16_be(data, offset):
    return (data[offset] << 8) | data[offset + 1]


def read_u32_be(data, offset):
    return (
        (data[offset] << 24)
        | (data[offset + 1] << 16)
        | (data[offset + 2] << 8)
        | data[offset + 3]
    )


def signed_value(sign_byte, magnitude):
    return -magnitude if sign_byte != 0 else magnitude


def angle_deg(sign_byte, magnitude):
    return signed_value(sign_byte, magnitude) * 360.0 / 65536.0


def drain_rx():
    try:
        while uart.any() > 0:
            uart.read()
            time.sleep_ms(2)
    except Exception as exc:
        print("S06N_DRAIN_ERROR,%s" % exc)


def write_exact(data, label):
    try:
        written = uart.write(data)
    except Exception as exc:
        print("S06N_TX_ERROR,NAME:%s,ERROR:%s" % (label, exc))
        return False
    if written is None or written != len(data):
        print("S06N_TX_ERROR,NAME:%s,WROTE:%s" % (label, str(written)))
        return False
    return True


def receive_frame(expected_code, expected_length, timeout_ms):
    started_ms = time.ticks_ms()
    received = bytearray()
    while time.ticks_diff(time.ticks_ms(), started_ms) < timeout_ms:
        available = uart.any()
        if available > 0:
            chunk = uart.read()
            if chunk:
                received.extend(chunk)

            limit = len(received) - 1
            for offset in range(limit):
                if (
                    received[offset] == MOTOR_ADDRESS
                    and received[offset + 1] == expected_code
                    and len(received) - offset >= expected_length
                    and received[offset + expected_length - 1] == FIXED_CHECKSUM
                ):
                    frame = bytes(received[offset:offset + expected_length])
                    return frame, bytes(received)
        time.sleep_ms(2)
    return None, bytes(received)


def query(command, expected_code, expected_length, name):
    drain_rx()
    if not write_exact(command, name):
        return None
    frame, raw = receive_frame(
        expected_code,
        expected_length,
        QUERY_TIMEOUT_MS,
    )
    if frame is None or len(frame) != expected_length:
        print("S06N_READ_FAIL,NAME:%s,REASON:length,RX:%s" % (
            name,
            hex_bytes(raw),
        ))
        return None
    if frame[-1] != FIXED_CHECKSUM:
        print("S06N_READ_FAIL,NAME:%s,REASON:checksum,RX:%s" % (
            name,
            hex_bytes(raw),
        ))
        return None
    return frame


def send_control(command, code, name):
    drain_rx()
    if not write_exact(command, name):
        return False
    frame, raw = receive_frame(code, CONTROL_REPLY_LENGTH, CONTROL_TIMEOUT_MS)
    if frame is None or len(frame) != CONTROL_REPLY_LENGTH:
        print("S06N_ACK_FAIL,NAME:%s,REASON:length,RX:%s" % (
            name,
            hex_bytes(raw),
        ))
        return False
    if frame[-1] != FIXED_CHECKSUM:
        print("S06N_ACK_FAIL,NAME:%s,REASON:checksum,RX:%s" % (
            name,
            hex_bytes(raw),
        ))
        return False
    if frame[2] != CONTROL_OK:
        print("S06N_ACK_FAIL,NAME:%s,STATUS:%02X,RX:%s" % (
            name,
            frame[2],
            hex_bytes(raw),
        ))
        return False
    print("S06N_ACK,NAME:%s,RX:%s" % (name, hex_bytes(frame)))
    return True


def read_version():
    return query(
        bytes((MOTOR_ADDRESS, VERSION_CODE, FIXED_CHECKSUM)),
        VERSION_CODE,
        VERSION_LENGTH,
        "VERSION",
    )


def read_config():
    frame = query(
        bytes((MOTOR_ADDRESS, CONFIG_CODE, 0x6C, FIXED_CHECKSUM)),
        CONFIG_CODE,
        CONFIG_LENGTH,
        "CONFIG",
    )
    if frame is not None and frame[2] != CONFIG_LENGTH:
        print("S06N_READ_FAIL,NAME:CONFIG,REASON:declared_length")
        return None
    return frame


def read_state():
    frame = query(
        bytes((MOTOR_ADDRESS, STATE_CODE, 0x7A, FIXED_CHECKSUM)),
        STATE_CODE,
        STATE_LENGTH,
        "STATE",
    )
    if frame is not None and frame[2] != STATE_LENGTH:
        print("S06N_READ_FAIL,NAME:STATE,REASON:declared_length")
        return None
    return frame


def parse_state(frame):
    motor_flags = frame[29]
    origin_flags = frame[28]
    return {
        "bus_mv": read_u16_be(frame, 4),
        "phase_ma": read_u16_be(frame, 6),
        "target_deg": angle_deg(frame[10], read_u32_be(frame, 11)),
        "rpm": signed_value(frame[15], read_u16_be(frame, 16)),
        "position_deg": angle_deg(frame[18], read_u32_be(frame, 19)),
        "error_deg": angle_deg(frame[23], read_u32_be(frame, 24)),
        "origin_flags": origin_flags,
        "motor_flags": motor_flags,
        "enabled": bool(motor_flags & 0x01),
        "reached": bool(motor_flags & 0x02),
        "stall": bool(motor_flags & 0x04),
        "stall_protect": bool(motor_flags & 0x08),
        "encoder_ready": bool(origin_flags & 0x01),
        "calibration_ready": bool(origin_flags & 0x02),
    }


def print_state(label, sample_index, state, baseline_deg):
    print(
        "S06N_STATE,PHASE:%s,N:%d,POS_DEG:%+.4f,DELTA_DEG:%+.4f,"
        "TARGET_DEG:%+.4f,RPM:%+d,ERR_DEG:%+.4f,MA:%d,"
        "EN:%d,REACHED:%d,STALL:%d,STALL_PROTECT:%d"
        % (
            label,
            sample_index,
            state["position_deg"],
            state["position_deg"] - baseline_deg,
            state["target_deg"],
            state["rpm"],
            state["error_deg"],
            state["phase_ma"],
            1 if state["enabled"] else 0,
            1 if state["reached"] else 0,
            1 if state["stall"] else 0,
            1 if state["stall_protect"] else 0,
        )
    )


def enable_motor():
    return send_control(
        bytes((MOTOR_ADDRESS, ENABLE_CODE, 0xAB, 0x01, NO_SYNC,
               FIXED_CHECKSUM)),
        ENABLE_CODE,
        "ENABLE",
    )


def position_command(direction, pulses, label):
    command = bytes((
        MOTOR_ADDRESS,
        POSITION_CONTROL_CODE,
        direction,
        (TEST_SPEED_RPM >> 8) & 0xFF,
        TEST_SPEED_RPM & 0xFF,
        TEST_ACCELERATION,
        (pulses >> 24) & 0xFF,
        (pulses >> 16) & 0xFF,
        (pulses >> 8) & 0xFF,
        pulses & 0xFF,
        RELATIVE_TO_CURRENT_MODE,
        NO_SYNC,
        FIXED_CHECKSUM,
    ))
    print("S06N_TX,NAME:%s,FRAME:%s" % (label, hex_bytes(command)))
    return send_control(command, POSITION_CONTROL_CODE, label)


def raw_stop_disable(reason):
    global abort_sent
    if uart is None or abort_sent:
        return
    abort_sent = True
    print("S06N_ABORT,REASON:%s" % reason)
    try:
        drain_rx()
        write_exact(
            bytes((MOTOR_ADDRESS, STOP_CODE, 0x98, NO_SYNC,
                   FIXED_CHECKSUM)),
            "STOP",
        )
        time.sleep_ms(30)
        drain_rx()
        write_exact(
            bytes((MOTOR_ADDRESS, ENABLE_CODE, 0xAB, 0x00, NO_SYNC,
                   FIXED_CHECKSUM)),
            "DISABLE",
        )
        time.sleep_ms(30)
    except Exception as exc:
        print("S06N_ABORT_ERROR,%s" % exc)


def state_is_safe(state, settling=False):
    return (
        state["enabled"]
        and not state["stall"]
        and not state["stall_protect"]
        and state["encoder_ready"]
        and state["calibration_ready"]
        and abs(state["rpm"]) <= MAX_ALLOWED_RPM
        and abs(state["error_deg"]) <= (
            MAX_POSITION_ERROR_DEG
            if settling
            else MAX_TRANSIENT_POSITION_ERROR_DEG
        )
    )


def correction_from_position(position_deg, microstep):
    deg_per_pulse = 360.0 / (200.0 * microstep)
    error_deg = EXPECTED_FINAL_DEG - position_deg
    pulses = int(abs(error_deg) / deg_per_pulse + 0.5)
    # DIR1 decreases the reported angle; DIR0 increases it.
    direction = 0x01 if error_deg < 0.0 else 0x00
    return error_deg, direction, pulses


def wait_for_motion(label, baseline_deg, returning):
    started_ms = time.ticks_ms()
    sample_index = 0
    last_state = None
    while time.ticks_diff(time.ticks_ms(), started_ms) < MOVE_TIMEOUT_MS:
        os.exitpoint()
        if key.value() == 0:
            raw_stop_disable("key_pressed_during_motion")
            return None

        frame = read_state()
        if frame is None:
            raw_stop_disable("state_read_failed")
            return None
        state = parse_state(frame)
        last_state = state
        sample_index += 1
        print_state(label, sample_index, state, baseline_deg)

        delta_deg = state["position_deg"] - baseline_deg
        settled = state["reached"] and state["rpm"] == 0
        if not state_is_safe(state, settling=settled):
            raw_stop_disable("unsafe_feedback_%s" % label)
            return None

        if returning:
            if settled and abs(delta_deg) <= RETURN_TOLERANCE_DEG:
                return state
        else:
            if settled and abs(delta_deg) <= MAX_OUTWARD_DELTA_DEG and (
                abs(delta_deg) >= MIN_OUTWARD_DELTA_DEG
                or abs(state["position_deg"] - EXPECTED_FINAL_DEG)
                <= EXPECTED_FINAL_TOLERANCE_DEG
            ):
                return state

        time.sleep_ms(POLL_PERIOD_MS)

    if last_state is not None:
        print_state(label + "_TIMEOUT", sample_index, last_state, baseline_deg)
    raw_stop_disable("motion_timeout_%s" % label)
    return None


class DebouncedButton:
    def __init__(self, pin):
        self.pin = pin
        self.raw = pin.value()
        self.stable = self.raw
        self.raw_changed_ms = time.ticks_ms()
        self.pressed_ms = None

    def update(self, now_ms):
        raw = self.pin.value()
        if raw != self.raw:
            self.raw = raw
            self.raw_changed_ms = now_ms
        if (
            raw != self.stable
            and time.ticks_diff(now_ms, self.raw_changed_ms)
                >= BUTTON_DEBOUNCE_MS
        ):
            self.stable = raw
            if raw == 0:
                self.pressed_ms = now_ms
                return "down"
            if self.pressed_ms is None:
                return None
            duration_ms = time.ticks_diff(now_ms, self.pressed_ms)
            self.pressed_ms = None
            if duration_ms >= BUTTON_LONG_PRESS_MS:
                return "long"
            return "short"
        return None


try:
    fpioa = FPIOA()
    set_pin_function(
        fpioa,
        MOTOR_TX_IO,
        FPIOA.UART1_TXD,
        "X42S TX header PIN%d / IO%d"
        % (MOTOR_TX_HEADER_PIN, MOTOR_TX_IO),
    )
    set_pin_function(
        fpioa,
        MOTOR_RX_IO,
        FPIOA.UART1_RXD,
        "X42S RX header PIN%d / IO%d"
        % (MOTOR_RX_HEADER_PIN, MOTOR_RX_IO),
    )
    set_pin_function(fpioa, KEY_GPIO, FPIOA.GPIO21, "on-board KEY GPIO21")
    key = Pin(KEY_GPIO, Pin.IN, Pin.PULL_UP)
    button = DebouncedButton(key)
    uart = UART(MOTOR_UART_ID, MOTOR_BAUDRATE)

    print("S06N_START,ARMED_MOTION:1,AUTO_MOTION:0,ZERO_COMMANDS:0")
    print(
        "S06N_PLAN,DYNAMIC_PULSES:1,SPEED_RPM:%d,ACC:%d,MODE:%d,"
        "TARGET_DEG:%+.4f,MAX_CORRECTION_DEG:%.2f"
        % (
            TEST_SPEED_RPM,
            TEST_ACCELERATION,
            RELATIVE_TO_CURRENT_MODE,
            EXPECTED_FINAL_DEG,
            MAX_CORRECTION_DEG,
        )
    )
    print("S06N_BOOT_WAIT,MS:%d" % MOTOR_BOOT_WAIT_MS)
    time.sleep_ms(MOTOR_BOOT_WAIT_MS)

    version = read_version()
    config = read_config()
    initial_frame = read_state()
    if version is None or config is None or initial_frame is None:
        raise RuntimeError("preflight_read_failed")

    firmware_raw = read_u16_be(version, 2)
    hardware_series = (version[4] >> 4) & 0x0F
    hardware_type = version[4] & 0x0F
    microstep_raw = config[9]
    microstep = 256 if microstep_raw == 0 else microstep_raw
    initial = parse_state(initial_frame)
    baseline_deg = initial["position_deg"]
    max_correction_pulses = int(
        MAX_CORRECTION_DEG / (360.0 / (200.0 * microstep)) + 0.5
    ) if microstep > 0 else 0
    initial_error_deg, initial_direction, initial_pulses = (
        correction_from_position(initial["position_deg"], microstep)
        if microstep > 0
        else (0.0, 0x00, 0)
    )

    print(
        "S06N_PREFLIGHT,FW_RAW:%d,HW_SERIES:%d,HW_TYPE_RAW:%d,"
        "MICROSTEP:%d,VBUS_MV:%d,POS_DEG:%+.4f,RPM:%+d,"
        "ERR_DEG:%+.4f,EN:%d,ENC_READY:%d,CAL_READY:%d,"
        "STALL:%d,STALL_PROTECT:%d"
        % (
            firmware_raw,
            hardware_series,
            hardware_type,
            microstep,
            initial["bus_mv"],
            initial["position_deg"],
            initial["rpm"],
            initial["error_deg"],
            1 if initial["enabled"] else 0,
            1 if initial["encoder_ready"] else 0,
            1 if initial["calibration_ready"] else 0,
            1 if initial["stall"] else 0,
            1 if initial["stall_protect"] else 0,
        )
    )
    print(
        "S06N_PREVIEW,ERROR_DEG:%+.4f,DIR:%d,PULSES:%d"
        % (initial_error_deg, initial_direction, initial_pulses)
    )

    preflight_ok = (
        firmware_raw >= 200
        and hardware_series == 2
        and hardware_type == 3
        and microstep in SUPPORTED_MICROSTEPS
        and initial["bus_mv"] >= 9000
        and initial["rpm"] == 0
        and abs(initial["error_deg"]) <= MAX_POSITION_ERROR_DEG
        and not initial["stall"]
        and not initial["stall_protect"]
        and initial["encoder_ready"]
        and initial["calibration_ready"]
        and abs(initial_error_deg) <= MAX_CORRECTION_DEG
        and initial_pulses <= max_correction_pulses
    )
    if not preflight_ok:
        raise RuntimeError("preflight_not_safe")

    print("S06N_READY,REMOVE_BALL:1,KEEP_HAND_CLEAR:1")
    print("S06N_ARM,HOLD_KEY_%dMS_THEN_RELEASE" % BUTTON_LONG_PRESS_MS)

    armed = False
    while not armed:
        os.exitpoint()
        event = button.update(time.ticks_ms())
        if event == "short":
            print("S06N_SHORT_IGNORED,long_press_required")
        elif event == "long":
            armed = True
        time.sleep_ms(5)

    print("S06N_ARMED,BEGIN")
    motion_armed = True
    if not enable_motor():
        raise RuntimeError("enable_failed")
    time.sleep_ms(80)

    armed_frame = read_state()
    if armed_frame is None:
        raise RuntimeError("armed_state_failed")
    armed_state = parse_state(armed_frame)
    baseline_deg = armed_state["position_deg"]
    correction_error_deg, correction_direction, correction_pulses = (
        correction_from_position(baseline_deg, microstep)
    )
    if (
        not state_is_safe(armed_state, settling=True)
        or armed_state["rpm"] != 0
        or abs(correction_error_deg) > MAX_CORRECTION_DEG
        or correction_pulses > max_correction_pulses
    ):
        raise RuntimeError("armed_state_not_safe")
    print("S06N_BASELINE,POS_DEG:%+.4f" % baseline_deg)

    if abs(correction_error_deg) <= EXPECTED_FINAL_TOLERANCE_DEG:
        recovered = armed_state
        recovery_delta_deg = 0.0
        print("S06N_ALREADY_NEUTRAL,NO_MOTION:1")
    else:
        command_name = (
            "RESTORE_DIR1"
            if correction_direction == 0x01
            else "RESTORE_DIR0"
        )
        print(
            "S06N_COMMAND,ERROR_DEG:%+.4f,DIR:%d,PULSES:%d"
            % (correction_error_deg, correction_direction, correction_pulses)
        )
        if not position_command(
            correction_direction,
            correction_pulses,
            command_name,
        ):
            raise RuntimeError("recovery_command_failed")
        recovered = wait_for_motion(command_name, baseline_deg, False)
        if recovered is None:
            raise RuntimeError("recovery_motion_failed")
        recovery_delta_deg = recovered["position_deg"] - baseline_deg

    final_error_deg = recovered["position_deg"] - EXPECTED_FINAL_DEG
    recovery_ok = (
        abs(final_error_deg) <= EXPECTED_FINAL_TOLERANCE_DEG
    )
    if not recovery_ok:
        raise RuntimeError("recovery_target_not_reached")
    completed = True
    print(
        "S06N_SUMMARY,DELTA_DEG:%+.4f,FINAL_DEG:%+.4f,"
        "FINAL_ERR_DEG:%+.4f,"
        "PASS:1,ENABLED_HOLD:1"
        % (
            recovery_delta_deg,
            recovered["position_deg"],
            final_error_deg,
        )
    )

except KeyboardInterrupt:
    print("S06N_STOP,user")
except BaseException as error:
    print("S06N_ERROR,%s" % error)
finally:
    if motion_armed and not completed:
        raw_stop_disable("cleanup_after_failure")
    uart = None
    key = None
    gc.collect()
    print("S06N_CLEANUP,complete")
