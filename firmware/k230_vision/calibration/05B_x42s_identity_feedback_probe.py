"""Step 05B: read-only X42S identity and individual feedback probe.

This script never enables, disables, stops, zeros, or moves the motor. It
uses only official Emm read commands for version, position, speed, position
error, motor flags, and origin flags.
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
VERSION_CODE = 0x1F
VERSION_LENGTH = 7
SPEED_CODE = 0x35
SPEED_LENGTH = 6
POSITION_CODE = 0x36
POSITION_LENGTH = 8
ERROR_CODE = 0x37
ERROR_LENGTH = 8
MOTOR_FLAGS_CODE = 0x3A
MOTOR_FLAGS_LENGTH = 4
ORIGIN_FLAGS_CODE = 0x3B
ORIGIN_FLAGS_LENGTH = 4

MOTOR_BOOT_WAIT_MS = 3000
QUERY_TIMEOUT_MS = 250
INTER_QUERY_DELAY_MS = 5
SAMPLE_PERIOD_MS = 250
SAMPLE_COUNT = 50

# Audit list: every transmitted function code in this file is read-only.
READ_ONLY_CODES = (
    VERSION_CODE,
    SPEED_CODE,
    POSITION_CODE,
    ERROR_CODE,
    MOTOR_FLAGS_CODE,
    ORIGIN_FLAGS_CODE,
)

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


def angle_deg(frame):
    magnitude = read_u32_be(frame, 3)
    return signed_value(frame[2], magnitude) * 360.0 / 65536.0


def drain_rx():
    try:
        while uart.any() > 0:
            uart.read()
            time.sleep_ms(2)
    except Exception as exc:
        print("S05B_DRAIN_ERROR,%s" % exc)


def query(code, expected_length):
    drain_rx()
    command = bytes((MOTOR_ADDRESS, code, FIXED_CHECKSUM))
    written = uart.write(command)
    if written is None or written != len(command):
        print("S05B_TX_ERROR,CODE:%02X,WROTE:%s" % (code, str(written)))
        return None, b""

    started_ms = time.ticks_ms()
    received = bytearray()
    while time.ticks_diff(time.ticks_ms(), started_ms) < QUERY_TIMEOUT_MS:
        available = uart.any()
        if available > 0:
            chunk = uart.read()
            if chunk:
                received.extend(chunk)

            limit = len(received) - 1
            for offset in range(limit):
                if (
                    received[offset] == MOTOR_ADDRESS
                    and received[offset + 1] == code
                    and len(received) - offset >= expected_length
                    and received[offset + expected_length - 1] == FIXED_CHECKSUM
                ):
                    frame = bytes(received[offset:offset + expected_length])
                    return frame, bytes(received)
        time.sleep_ms(2)
    return None, bytes(received)


def validate_frame(frame, code, expected_length):
    if frame is None or len(frame) != expected_length:
        return False, "length"
    if frame[0] != MOTOR_ADDRESS or frame[1] != code:
        return False, "header"
    if frame[-1] != FIXED_CHECKSUM:
        return False, "checksum"
    return True, "ok"


def read_checked(code, expected_length, name):
    frame, raw = query(code, expected_length)
    ok, reason = validate_frame(frame, code, expected_length)
    if not ok:
        print(
            "S05B_READ_FAIL,NAME:%s,CODE:%02X,REASON:%s,RX:%s"
            % (name, code, reason, hex_bytes(raw))
        )
        return None
    time.sleep_ms(INTER_QUERY_DELAY_MS)
    return frame


def parse_version(frame):
    firmware_raw = read_u16_be(frame, 2)
    firmware_major = firmware_raw // 100
    firmware_minor = (firmware_raw // 10) % 10
    firmware_patch = firmware_raw % 10
    hardware_series = (frame[4] >> 4) & 0x0F
    hardware_type = frame[4] & 0x0F
    hardware_version_raw = frame[5]
    type_names = ("20", "28", "35", "42", "57", "86")
    if hardware_type < len(type_names):
        hardware_name = type_names[hardware_type]
    else:
        hardware_name = "UNKNOWN"

    print("S05B_VERSION_RAW,%s" % hex_bytes(frame))
    print(
        "S05B_IDENTITY,FW_RAW:%d,FW:%d.%d.%d,HW_SERIES:%d,"
        "HW_TYPE_RAW:%d,HW_TYPE:%s,HW_VER_RAW:%d"
        % (
            firmware_raw,
            firmware_major,
            firmware_minor,
            firmware_patch,
            hardware_series,
            hardware_type,
            hardware_name,
            hardware_version_raw,
        )
    )


def parse_sample(sample_index, position, speed, error, motor_flags, origin_flags):
    position_deg = angle_deg(position)
    speed_rpm = signed_value(speed[2], read_u16_be(speed, 3))
    error_deg = angle_deg(error)
    mflag = motor_flags[2]
    oflag = origin_flags[2]

    print(
        "S05B_SAMPLE,N:%d,POS_DEG:%+.4f,RPM:%+d,ERR_DEG:%+.4f,"
        "OFLAG:%02X,MFLAG:%02X,EN:%d,REACHED:%d,STALL:%d,"
        "STALL_PROTECT:%d,ENC_READY:%d,CAL_READY:%d"
        % (
            sample_index,
            position_deg,
            speed_rpm,
            error_deg,
            oflag,
            mflag,
            1 if mflag & 0x01 else 0,
            1 if mflag & 0x02 else 0,
            1 if mflag & 0x04 else 0,
            1 if mflag & 0x08 else 0,
            1 if oflag & 0x01 else 0,
            1 if oflag & 0x02 else 0,
        )
    )
    return position_deg, speed_rpm, error_deg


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

    print("S05B_START,READ_ONLY:1,MOTION_COMMANDS:0")
    print(
        "S05B_UART,TX:PIN%d/IO%d,RX:PIN%d/IO%d,BAUD:%d,ADDR:%d"
        % (
            MOTOR_TX_HEADER_PIN,
            MOTOR_TX_IO,
            MOTOR_RX_HEADER_PIN,
            MOTOR_RX_IO,
            MOTOR_BAUDRATE,
            MOTOR_ADDRESS,
        )
    )
    print("S05B_CODES,%s" % "/".join("%02X" % code for code in READ_ONLY_CODES))
    print("S05B_BOOT_WAIT,MS:%d" % MOTOR_BOOT_WAIT_MS)
    time.sleep_ms(MOTOR_BOOT_WAIT_MS)

    version_frame = read_checked(VERSION_CODE, VERSION_LENGTH, "VERSION")
    identity_ok = version_frame is not None
    if identity_ok:
        parse_version(version_frame)

    success_count = 0
    failure_count = 0
    position_min = None
    position_max = None
    max_abs_rpm = 0
    max_abs_error_deg = 0.0

    for sample_index in range(1, SAMPLE_COUNT + 1):
        os.exitpoint()
        sample_started_ms = time.ticks_ms()

        position = read_checked(POSITION_CODE, POSITION_LENGTH, "POSITION")
        speed = read_checked(SPEED_CODE, SPEED_LENGTH, "SPEED")
        error = read_checked(ERROR_CODE, ERROR_LENGTH, "ERROR")
        motor_flags = read_checked(
            MOTOR_FLAGS_CODE,
            MOTOR_FLAGS_LENGTH,
            "MOTOR_FLAGS",
        )
        origin_flags = read_checked(
            ORIGIN_FLAGS_CODE,
            ORIGIN_FLAGS_LENGTH,
            "ORIGIN_FLAGS",
        )

        if (
            position is not None
            and speed is not None
            and error is not None
            and motor_flags is not None
            and origin_flags is not None
        ):
            success_count += 1
            position_deg, speed_rpm, error_deg = parse_sample(
                sample_index,
                position,
                speed,
                error,
                motor_flags,
                origin_flags,
            )
            if position_min is None or position_deg < position_min:
                position_min = position_deg
            if position_max is None or position_deg > position_max:
                position_max = position_deg
            if abs(speed_rpm) > max_abs_rpm:
                max_abs_rpm = abs(speed_rpm)
            if abs(error_deg) > max_abs_error_deg:
                max_abs_error_deg = abs(error_deg)
        else:
            failure_count += 1
            print("S05B_SAMPLE_FAIL,N:%d" % sample_index)

        elapsed_ms = time.ticks_diff(time.ticks_ms(), sample_started_ms)
        remaining_ms = SAMPLE_PERIOD_MS - elapsed_ms
        if remaining_ms > 0:
            time.sleep_ms(remaining_ms)

    if position_min is None:
        position_span = -1.0
    else:
        position_span = position_max - position_min

    passed = identity_ok and failure_count == 0
    print(
        "S05B_SUMMARY,IDENTITY_OK:%d,SAMPLE_OK:%d,SAMPLE_FAIL:%d,"
        "POS_SPAN_DEG:%.4f,MAX_ABS_RPM:%d,MAX_ABS_ERR_DEG:%.4f,PASS:%d"
        % (
            1 if identity_ok else 0,
            success_count,
            failure_count,
            position_span,
            max_abs_rpm,
            max_abs_error_deg,
            1 if passed else 0,
        )
    )

except KeyboardInterrupt:
    print("S05B_STOP,user")
except BaseException as error:
    print("S05B_ERROR,%s" % error)
finally:
    # Deliberately no stop/disable command: this is a strictly read-only probe.
    uart = None
    gc.collect()
    print("S05B_CLEANUP,read_only_complete")
