"""Step 01: preview the recalibrated pipe search ROI.

Target: 01Studio CanMV K230 with the ST7701 display.

This script only crops and displays the fixed search region that covers the
pipe at its lowest, middle, and highest positions. It does not detect the pipe
or ball and does not initialize UART or motor control.
"""

import gc
import os
import time

from media.display import *
from media.media import *
from media.sensor import *


IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480

DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480

# Recalibrated after the car was reassembled.
# Source coordinates are based on the 640 x 480 camera image.
PIPE_SEARCH_ROI = (16, 176, 616, 136)
ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT = PIPE_SEARCH_ROI

DISPLAY_X = (DISPLAY_WIDTH - ROI_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - ROI_HEIGHT) // 2
REPORT_INTERVAL_MS = 1000


sensor = None
display_initialized = False
media_initialized = False


try:
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=IMAGE_WIDTH, height=IMAGE_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)

    # Keep these settings identical in every later vision stage.
    # sensor.set_hmirror(True)
    # sensor.set_vflip(True)

    Display.init(Display.ST7701, to_ide=True)
    display_initialized = True
    MediaManager.init()
    media_initialized = True
    sensor.run()

    clock = time.clock()
    last_report_ms = time.ticks_ms()
    frame_count = 0

    print("S01_START")
    print("S01_SOURCE,size=%dx%d,pixformat=RGB565" %
          (IMAGE_WIDTH, IMAGE_HEIGHT))
    print("S01_ROI,x=%d,y=%d,w=%d,h=%d" % PIPE_SEARCH_ROI)

    while True:
        os.exitpoint()
        clock.tick()

        full_img = sensor.snapshot()
        roi_img = full_img.copy(roi=PIPE_SEARCH_ROI)
        frame_count += 1

        # Yellow line marks the vertical center of the fixed search region.
        roi_img.draw_line(
            0,
            ROI_HEIGHT // 2,
            ROI_WIDTH - 1,
            ROI_HEIGHT // 2,
            color=(255, 255, 0),
            thickness=1,
        )

        Display.show_image(roi_img, x=DISPLAY_X, y=DISPLAY_Y)

        now_ms = time.ticks_ms()
        if time.ticks_diff(now_ms, last_report_ms) >= REPORT_INTERVAL_MS:
            print(
                "S01_STATUS,frames=%d,fps=%.1f,roi=%s"
                % (frame_count, clock.fps(), str(PIPE_SEARCH_ROI))
            )
            last_report_ms = now_ms
            gc.collect()

except KeyboardInterrupt:
    print("S01_STOP,user")
except BaseException as error:
    print("S01_ERROR,%s" % error)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    if display_initialized:
        Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    if media_initialized:
        MediaManager.deinit()
    print("S01_CLEANUP,complete")
