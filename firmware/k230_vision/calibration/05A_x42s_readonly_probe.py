"""Step 05A: read-only ZDT X42S TTL/Emm communication probe.

This script never enables, disables, stops, zeros, or moves the motor. It only
sends the official Emm read-configuration (0x42) and read-system-state (0x43)
commands. Run it with the mechanism stationary and watch the serial log.
"""

import gc
import os
import time

from machine import FPIOA
from machine import UART


MOTOR_UART_ID = UART.UART1
MOTOR_TX_HEADER_PIN = 8
MOTOR_RX_HEADER_PIN = 10
MOTOR_TX_IO = 3
MOTOR_RX_IO = 4
MOTOR_ADDRESS = 1
MOTOR_BAUDRATE = 115200

FIXED_CHECKSUM = 0x6B
CONFIG_CODE = 0x42
# Strict Emm frame lengths. FW_X uses a different expanded layout and must
# fail this probe instead of being misparsed as Emm.
CONFIG_LENGTH = 33
STATE_CODE = 0x43
STATE_LENGTH = 31
QUERY_TIMEOUT_MS = 350
MOTOR_BOOT_WAIT_MS = 3000
STATE_QUERY_PERIOD_MS = 500
STATE_QUERY_COUNT = 100

CONFIG_COMMAND = bytes((
    MOTOR_ADDRESS, CONFIG_CODE, 0x6C, FIXED_CHECKSUM
))
STATE_COMMAND = bytes((
    MOTOR_ADDRESS, STATE_CODE, 0x7A, FIXED_CHECKSUM
))


uart = None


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
        print("S05A_DRAIN_ERROR,%s" % exc)


def query(command, expected_code, expected_length=None):
    drain_rx()
    written = uart.write(command)
    if written is None or written != len(command):
        print(
            "S05A_TX_ERROR,CODE:%02X,WROTE:%s"
            % (expected_code, str(written))
        )
        return None, b""

    started_ms = time.ticks_ms()
    received = bytearray()
    while time.ticks_diff(time.ticks_ms(), started_ms) < QUERY_TIMEOUT_MS:
        available = uart.any()
        if available > 0:
            chunk = uart.read()
            if chunk:
                received.extend(chunk)

            # Ignore unrelated leading bytes without accepting a short frame.
            limit = len(received) - 1
            for offset in range(limit):
                if (
                    received[offset] == MOTOR_ADDRESS
                    and received[offset + 1] == expected_code
                ):
                    if len(received) - offset < 3:
                        continue
                    declared_length = received[offset + 2]
                    frame_length = (
                        expected_length
                        if expected_length is not None
                        else declared_length
                    )
                    if frame_length < 4:
                        continue
                    if len(received) - offset >= frame_length:
                        if received[offset + frame_length - 1] != FIXED_CHECKSUM:
                            continue
                        if expected_length is not None and declared_length != expected_length:
                            continue
                        frame = bytes(
                            received[offset:offset + frame_length]
                        )
                        return frame, bytes(received)
        time.sleep_ms(2)
    return None, bytes(received)


def validate_frame(frame, code, expected_length=None):
    if frame is None or len(frame) < 4:
        return False, "length"
    if frame[0] != MOTOR_ADDRESS or frame[1] != code:
        return False, "header"
    if expected_length is not None and len(frame) != expected_length:
        return False, "length"
    if frame[2] != len(frame):
        return False, "declared_length"
    if frame[-1] != FIXED_CHECKSUM:
        return False, "checksum"
    return True, "ok"


def parse_config(frame):
    if len(frame) != 33:
        print(
            "S05A_CONFIG_EXTENDED,LENGTH:%d,RAW:%s"
            % (len(frame), hex_bytes(frame))
        )
        return
    microstep_raw = frame[9]
    microstep = 256 if microstep_raw == 0 else microstep_raw
    open_current_ma = read_u16_be(frame, 12)
    closed_max_current_ma = read_u16_be(frame, 14)
    max_voltage_mv = read_u16_be(frame, 16) * 4
    stall_speed_rpm = read_u16_be(frame, 24)
    stall_current_ma = read_u16_be(frame, 26)
    stall_time_ms = read_u16_be(frame, 28)
    position_window_deg = read_u16_be(frame, 30) / 10.0

    print(
        "S05A_CONFIG,MOTOR_TYPE_RAW:%02X,PULSE_PORT:%d,COMM_PORT:%d,"
        "EN_LEVEL:%d,DIR_LEVEL:%d,MICROSTEP:%d,INTERP:%d,"
        "OPEN_MA:%d,CLOSED_MAX_MA:%d,MAX_MV:%d,BAUD_CODE:%d,"
        "ADDR:%d,CHECK_MODE:%d,REPLY_MODE:%d,STALL_MODE:%d,"
        "STALL_RPM:%d,STALL_MA:%d,STALL_MS:%d,POS_WIN_DEG:%.1f"
        % (
            frame[4],
            frame[5],
            frame[6],
            frame[7],
            frame[8],
            microstep,
            frame[10],
            open_current_ma,
            closed_max_current_ma,
            max_voltage_mv,
            frame[18],
            frame[20],
            frame[21],
            frame[22],
            frame[23],
            stall_speed_rpm,
            stall_current_ma,
            stall_time_ms,
            position_window_deg,
        )
    )


def parse_state(frame, sample_index):
    if len(frame) != 31:
        print(
            "S05A_STATE_EXTENDED,N:%d,LENGTH:%d,RAW:%s"
            % (sample_index, len(frame), hex_bytes(frame))
        )
        return
    bus_mv = read_u16_be(frame, 4)
    phase_ma = read_u16_be(frame, 6)
    encoder_raw = read_u16_be(frame, 8)
    target_deg = angle_deg(frame[10], read_u32_be(frame, 11))
    speed_rpm = signed_value(frame[15], read_u16_be(frame, 16))
    position_deg = angle_deg(frame[18], read_u32_be(frame, 19))
    error_deg = angle_deg(frame[23], read_u32_be(frame, 24))
    origin_flags = frame[28]
    motor_flags = frame[29]

    print(
        "S05A_STATE,N:%d,VBUS_MV:%d,PHASE_MA:%d,ENC:%d,"
        "TARGET_DEG:%+.3f,RPM:%+d,POS_DEG:%+.3f,ERR_DEG:%+.3f,"
        "OFLAG:%02X,MFLAG:%02X,EN:%d,REACHED:%d,STALL:%d,"
        "STALL_PROTECT:%d,ENC_READY:%d,CAL_READY:%d"
        % (
            sample_index,
            bus_mv,
            phase_ma,
            encoder_raw,
            target_deg,
            speed_rpm,
            position_deg,
            error_deg,
            origin_flags,
            motor_flags,
            1 if motor_flags & 0x01 else 0,
            1 if motor_flags & 0x02 else 0,
            1 if motor_flags & 0x04 else 0,
            1 if motor_flags & 0x08 else 0,
            1 if origin_flags & 0x01 else 0,
            1 if origin_flags & 0x02 else 0,
        )
    )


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
    uart = UART(MOTOR_UART_ID, MOTOR_BAUDRATE)

    print("S05A_START,READ_ONLY:1,MOTION_COMMANDS:0")
    print(
        "S05A_UART,TX:PIN%d/IO%d,RX:PIN%d/IO%d,BAUD:%d,ADDR:%d"
        % (
            MOTOR_TX_HEADER_PIN,
            MOTOR_TX_IO,
            MOTOR_RX_HEADER_PIN,
            MOTOR_RX_IO,
            MOTOR_BAUDRATE,
            MOTOR_ADDRESS,
        )
    )

    print("S05A_BOOT_WAIT,MS:%d" % MOTOR_BOOT_WAIT_MS)
    time.sleep_ms(MOTOR_BOOT_WAIT_MS)

    config_frame, config_raw = query(
        CONFIG_COMMAND,
        CONFIG_CODE,
        CONFIG_LENGTH,
    )
    config_ok, config_reason = validate_frame(
        config_frame,
        CONFIG_CODE,
        CONFIG_LENGTH,
    )
    if config_ok:
        print("S05A_CONFIG_RAW,%s" % hex_bytes(config_frame))
        parse_config(config_frame)
    else:
        print(
            "S05A_CONFIG_FAIL,REASON:%s,RX:%s"
            % (config_reason, hex_bytes(config_raw))
        )

    success_count = 0
    failure_count = 0
    for sample_index in range(1, STATE_QUERY_COUNT + 1):
        os.exitpoint()
        sample_started_ms = time.ticks_ms()
        state_frame, state_raw = query(
            STATE_COMMAND,
            STATE_CODE,
            STATE_LENGTH,
        )
        state_ok, state_reason = validate_frame(
            state_frame,
            STATE_CODE,
            STATE_LENGTH,
        )
        if state_ok:
            success_count += 1
            parse_state(state_frame, sample_index)
        else:
            failure_count += 1
            print(
                "S05A_STATE_FAIL,N:%d,REASON:%s,RX:%s"
                % (
                    sample_index,
                    state_reason,
                    hex_bytes(state_raw),
                )
            )

        elapsed_ms = time.ticks_diff(time.ticks_ms(), sample_started_ms)
        remaining_ms = STATE_QUERY_PERIOD_MS - elapsed_ms
        if remaining_ms > 0:
            time.sleep_ms(remaining_ms)

    print(
        "S05A_SUMMARY,CONFIG_OK:%d,STATE_OK:%d,STATE_FAIL:%d,PASS:%d"
        % (
            1 if config_ok else 0,
            success_count,
            failure_count,
            1 if config_ok and failure_count == 0 else 0,
        )
    )

except KeyboardInterrupt:
    print("S05A_STOP,user")
except BaseException as error:
    print("S05A_ERROR,%s" % error)
finally:
    # Deliberately no stop/disable command: this is a strictly read-only probe.
    uart = None
    gc.collect()
    print("S05A_CLEANUP,read_only_complete")
