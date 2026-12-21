"""Read-only GPIO6 external button test for K230 CanMV.

Wiring: header IO6 -> normally-open button -> K230 GND.
This script does not initialize the camera, UART, or motor.
"""

import os
import time

from machine import FPIOA
from machine import Pin


KEY_IO = 6
KEY_GPIO = 6
DEBOUNCE_MS = 25
LONG_PRESS_MS = 1200


fpioa = FPIOA()
fpioa.set_function(KEY_IO, FPIOA.GPIO6)
key = Pin(KEY_GPIO, Pin.IN, Pin.PULL_UP)

raw_level = key.value()
stable_level = raw_level
raw_changed_ms = time.ticks_ms()
pressed_ms = None
long_reported = False

print("S07K_START,READ_ONLY:1,CAMERA:0,UART:0,MOTION_COMMANDS:0")
print("S07K_KEY,IO:6,GPIO:6,ACTIVE_LOW:1,PULL_UP:1")
print("S07K_READY,PRESS_BUTTON")

try:
    while True:
        os.exitpoint()
        now_ms = time.ticks_ms()
        level = key.value()

        if level != raw_level:
            raw_level = level
            raw_changed_ms = now_ms

        if (
            raw_level != stable_level
            and time.ticks_diff(now_ms, raw_changed_ms) >= DEBOUNCE_MS
        ):
            stable_level = raw_level
            if stable_level == 0:
                pressed_ms = now_ms
                long_reported = False
                print("S07K_DOWN")
            else:
                held_ms = (
                    time.ticks_diff(now_ms, pressed_ms)
                    if pressed_ms is not None
                    else 0
                )
                if long_reported:
                    print("S07K_UP,TYPE:LONG,HELD_MS:%d" % held_ms)
                else:
                    print("S07K_UP,TYPE:SHORT,HELD_MS:%d" % held_ms)
                pressed_ms = None

        if (
            stable_level == 0
            and pressed_ms is not None
            and not long_reported
            and time.ticks_diff(now_ms, pressed_ms) >= LONG_PRESS_MS
        ):
            long_reported = True
            print("S07K_LONG,HELD_MS:%d" % time.ticks_diff(now_ms, pressed_ms))

        time.sleep_ms(5)
except KeyboardInterrupt:
    print("S07K_STOP,user")
finally:
    print("S07K_CLEANUP,read_only_complete")
