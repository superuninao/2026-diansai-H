"""Step 05: X42S motor-only zero, direction, and small-jog test.

Target: 01Studio CanMV K230 / CanMV IDE.

Remove the ball before running this script. Startup sends stop and disable;
the motor never moves automatically. Hold the rod mechanically level and
long-press the on-board key to enable and define the current position as zero.
Short presses then cycle through +20, 0, -20, and 0 input counts. A later
long press stops and disables the motor.
"""

import gc
import os
import time

from machine import FPIOA
from machine import Pin
from machine import UART


# Verified wiring and protocol inherited from the previous working program.
MOTOR_UART_ID = UART.UART1
MOTOR_TX_HEADER_PIN = 8
MOTOR_RX_HEADER_PIN = 10
MOTOR_TX_IO = 3
MOTOR_RX_IO = 4
KEY_GPIO = 21
MOTOR_ADDRESS = 1
MOTOR_BAUDRATE = 115200

# X42S V2.0.1 Emm quick absolute-position mode.
MOTOR_SPEED_RPM = 300
MOTOR_ACCELERATION = 0
CALIBRATION_TEST_COUNTS = 20

BUTTON_DEBOUNCE_MS = 25
BUTTON_LONG_PRESS_MS = 1200
REPORT_PERIOD_MS = 500


motor = None

# This draft predates the official-protocol and readback audit. Keep it
# physically incapable of reaching any motor command until a later stage
# explicitly replaces it with the verified 05B/05C scripts.
UNVERIFIED_DRAFT_LOCKED = True


def set_pin_function(fpioa, io_number, function, label):
    try:
        fpioa.set_function(io_number, function)
    except Exception as exc:
        raise RuntimeError("FPIOA %s failed: %s" % (label, exc))


class DebouncedButton:
    def __init__(self, pin):
        self.pin = pin
        self.raw = pin.value()
        self.stable = self.raw
        self.raw_changed_ms = time.ticks_ms()
        self.pressed_ms = 0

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

            duration_ms = time.ticks_diff(now_ms, self.pressed_ms)
            if duration_ms >= BUTTON_LONG_PRESS_MS:
                return "long"
            return "short"
        return None


class X42S:
    def __init__(self):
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
        self.uart = UART(MOTOR_UART_ID, MOTOR_BAUDRATE)
        self.enabled = False
        self.last_count = 0
        self.tx_errors = 0

    def _write(self, data):
        try:
            written = self.uart.write(data)
            if written is None or written != len(data):
                self.tx_errors += 1
                return False
            return True
        except Exception as exc:
            self.tx_errors += 1
            print("S05_UART_ERROR,%s" % exc)
            return False

    def enable(self):
        ok = self._write(bytearray((
            MOTOR_ADDRESS, 0xF3, 0xAB, 0x01, 0x00, 0x6B
        )))
        self.enabled = ok
        return ok

    def disable(self):
        ok = self._write(bytearray((
            MOTOR_ADDRESS, 0xF3, 0xAB, 0x00, 0x00, 0x6B
        )))
        self.enabled = False
        return ok

    def reset_current_position(self):
        self.last_count = 0
        return self._write(bytearray((
            MOTOR_ADDRESS, 0x0A, 0x6D, 0x6B
        )))

    def configure_quick_position(self):
        return self._write(bytearray((
            MOTOR_ADDRESS,
            0xF1,
            (MOTOR_SPEED_RPM >> 8) & 0xFF,
            MOTOR_SPEED_RPM & 0xFF,
            MOTOR_ACCELERATION,
            0x01,
            0x00,
            0x6B,
        )))

    def set_target_count(self, count):
        value = int(count) & 0xFFFFFFFF
        ok = self._write(bytearray((
            MOTOR_ADDRESS,
            0xFC,
            (value >> 24) & 0xFF,
            (value >> 16) & 0xFF,
            (value >> 8) & 0xFF,
            value & 0xFF,
            0x6B,
        )))
        if ok:
            self.last_count = int(count)
        return ok

    def stop_now(self):
        return self._write(bytearray((
            MOTOR_ADDRESS, 0xFE, 0x98, 0x00, 0x6B
        )))


def safe_disable(driver, reason):
    driver.stop_now()
    time.sleep_ms(10)
    driver.disable()
    driver.last_count = 0
    print("S05_DISABLED,%s" % reason)


def level_and_zero(driver):
    print("S05_ZERO_BEGIN,keep_rod_level")
    if not driver.enable():
        return False
    time.sleep_ms(20)
    if not driver.reset_current_position():
        safe_disable(driver, "zero_write_failed")
        return False
    time.sleep_ms(20)
    if not driver.configure_quick_position():
        safe_disable(driver, "quick_position_failed")
        return False
    time.sleep_ms(10)
    if not driver.set_target_count(0):
        safe_disable(driver, "center_write_failed")
        return False
    print("S05_ZERO_OK,target:+0")
    return True


try:
    if UNVERIFIED_DRAFT_LOCKED:
        print("S05_LOCKED,unverified_draft_do_not_run")
        raise RuntimeError("Use 05A_x42s_readonly_probe.py first")

    io_mux = FPIOA()
    set_pin_function(
        io_mux,
        KEY_GPIO,
        FPIOA.GPIO21,
        "on-board KEY GPIO21",
    )
    key = Pin(KEY_GPIO, Pin.IN, Pin.PULL_UP)
    button = DebouncedButton(key)

    motor = X42S()
    safe_disable(motor, "startup")

    zeroed = False
    sequence_index = 0
    sequence = (
        CALIBRATION_TEST_COUNTS,
        0,
        -CALIBRATION_TEST_COUNTS,
        0,
    )
    last_report_ms = time.ticks_ms()

    print("S05_START,motor_only")
    print(
        "S05_UART,TX:PIN%d/IO%d,RX:PIN%d/IO%d,BAUD:%d"
        % (
            MOTOR_TX_HEADER_PIN,
            MOTOR_TX_IO,
            MOTOR_RX_HEADER_PIN,
            MOTOR_RX_IO,
            MOTOR_BAUDRATE,
        )
    )
    print("S05_REMOVE_BALL,level_rod_then_long_press")
    print("S05_SHORT_SEQUENCE,+%d,0,-%d,0" % (
        CALIBRATION_TEST_COUNTS,
        CALIBRATION_TEST_COUNTS,
    ))

    while True:
        os.exitpoint()
        now_ms = time.ticks_ms()
        event = button.update(now_ms)

        if event == "down" and zeroed:
            # Stop immediately on any new press; a short release may then jog.
            motor.stop_now()
            print("S05_KEY_DOWN,stop")

        elif event == "long":
            if zeroed:
                safe_disable(motor, "long_press")
                zeroed = False
                sequence_index = 0
            else:
                zeroed = level_and_zero(motor)
                sequence_index = 0

        elif event == "short":
            if not zeroed:
                print("S05_SHORT_IGNORED,long_press_to_zero")
            else:
                target = sequence[sequence_index]
                sequence_index = (sequence_index + 1) % len(sequence)
                if motor.set_target_count(target):
                    print("S05_CMD,target:%+d" % target)
                else:
                    safe_disable(motor, "target_write_failed")
                    zeroed = False
                    sequence_index = 0

        if time.ticks_diff(now_ms, last_report_ms) >= REPORT_PERIOD_MS:
            print(
                "S05_STATE,ZERO:%d,EN:%d,CMD:%+d,TXERR:%d"
                % (
                    1 if zeroed else 0,
                    1 if motor.enabled else 0,
                    motor.last_count,
                    motor.tx_errors,
                )
            )
            last_report_ms = now_ms

        time.sleep_ms(5)

except KeyboardInterrupt:
    print("S05_STOP,user")
except BaseException as error:
    print("S05_ERROR,%s" % error)
finally:
    if motor is not None:
        safe_disable(motor, "cleanup")
    gc.collect()
    print("S05_CLEANUP,complete")
