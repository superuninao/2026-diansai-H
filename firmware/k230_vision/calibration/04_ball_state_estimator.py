"""Step 04: visual-only steel-ball position and velocity estimator.

This keeps the verified Step 02 tracker and Step 03 calibration unchanged.
An alpha-beta observer converts raw valid measurements to position, velocity,
and acceleration. Motor, UART, key, and task control are intentionally
excluded.
"""

import gc
import os
import time

from media.display import *
from media.media import *
from media.sensor import *


# Camera configuration shared with Steps 01 and 02.
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

SENSOR_HMIRROR = False
SENSOR_VFLIP = False
MANUAL_EXPOSURE_US = 0

# The fixed centre-valid region and the slightly larger Hough search region.
BALL_ROI = (16, 212, 616, 56)
CIRCLE_ROI = (8, 208, 632, 64)

BALL_LEFT = BALL_ROI[0]
BALL_RIGHT = BALL_ROI[0] + BALL_ROI[2] - 1
BALL_TOP = BALL_ROI[1]
BALL_BOTTOM = BALL_ROI[1] + BALL_ROI[3] - 1
EXPECTED_Y = 240

# New three-point calibration after the car was reassembled. Values are the
# median raw X positions measured at -5 cm, 0 cm, and +5 cm.
CALIBRATION_MINUS5_X = 178.0
CALIBRATION_ZERO_X = 293.0
CALIBRATION_PLUS5_X = 407.0
CALIBRATION_DISTANCE_CM = 5.0

# State observer limits. The observer uses raw X measurements once, instead of
# differentiating the already smoothed display position.
OBSERVER_ALPHA = 0.55
OBSERVER_BETA = 0.04
OBSERVER_ACCEL_ALPHA = 0.06
OBSERVER_MAX_RESIDUAL_CM = 2.5
OBSERVER_MAX_SPEED_CM_S = 35.0
OBSERVER_MAX_ACCEL_CM_S2 = 180.0
VISION_TIMEOUT_MS = 280

# Initial parameters inherited from the previous working installation.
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
REPORT_PERIOD_MS = 200
GC_PERIOD_MS = 5000

# Raw candidates remain available in the log without cluttering the image.
DEBUG_CIRCLES = False


sensor = None
display_initialized = False
media_initialized = False


def pixel_to_cm(pixel_x):
    """Convert image X to centimetres with separate left/right spans."""
    if pixel_x >= CALIBRATION_ZERO_X:
        calibration_span = CALIBRATION_PLUS5_X - CALIBRATION_ZERO_X
    else:
        calibration_span = CALIBRATION_ZERO_X - CALIBRATION_MINUS5_X

    if abs(calibration_span) <= 1.0:
        return 0.0
    return (
        (pixel_x - CALIBRATION_ZERO_X)
        * CALIBRATION_DISTANCE_CM
        / calibration_span
    )


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


class AlphaBetaObserver:
    """Small position/velocity observer for the later control stage."""

    def __init__(self):
        self.initialized = False
        self.x_cm = 0.0
        self.v_cm_s = 0.0
        self.a_cm_s2 = 0.0
        self.last_ms = time.ticks_ms()
        self.last_measurement_ms = 0

    def _dt(self, now_ms):
        dt_ms = time.ticks_diff(now_ms, self.last_ms)
        if dt_ms < 5:
            dt_ms = 5
        elif dt_ms > 100:
            dt_ms = 100
        self.last_ms = now_ms
        return dt_ms / 1000.0

    def update(self, measurement_cm, now_ms):
        if not self.initialized:
            self.initialized = True
            self.x_cm = measurement_cm
            self.v_cm_s = 0.0
            self.a_cm_s2 = 0.0
            self.last_ms = now_ms
            self.last_measurement_ms = now_ms
            return self.x_cm, self.v_cm_s, self.a_cm_s2

        dt = self._dt(now_ms)
        previous_v = self.v_cm_s
        predicted_x = self.x_cm + self.v_cm_s * dt
        residual = clamp(
            measurement_cm - predicted_x,
            -OBSERVER_MAX_RESIDUAL_CM,
            OBSERVER_MAX_RESIDUAL_CM,
        )
        self.x_cm = predicted_x + OBSERVER_ALPHA * residual
        self.v_cm_s += OBSERVER_BETA * residual / dt
        self.v_cm_s = clamp(
            self.v_cm_s,
            -OBSERVER_MAX_SPEED_CM_S,
            OBSERVER_MAX_SPEED_CM_S,
        )
        raw_accel = (self.v_cm_s - previous_v) / dt
        raw_accel = clamp(
            raw_accel,
            -OBSERVER_MAX_ACCEL_CM_S2,
            OBSERVER_MAX_ACCEL_CM_S2,
        )
        self.a_cm_s2 = (
            OBSERVER_ACCEL_ALPHA * raw_accel
            + (1.0 - OBSERVER_ACCEL_ALPHA) * self.a_cm_s2
        )
        self.last_measurement_ms = now_ms
        return self.x_cm, self.v_cm_s, self.a_cm_s2

    def predict(self, now_ms):
        if not self.initialized:
            return self.x_cm, self.v_cm_s, self.a_cm_s2
        dt = self._dt(now_ms)
        self.x_cm += self.v_cm_s * dt
        self.v_cm_s *= 0.985
        self.a_cm_s2 *= 0.85
        return self.x_cm, self.v_cm_s, self.a_cm_s2

    def age_ms(self, now_ms):
        if not self.initialized or self.last_measurement_ms == 0:
            return VISION_TIMEOUT_MS + 1
        return time.ticks_diff(now_ms, self.last_measurement_ms)

    def valid(self, now_ms):
        return self.age_ms(now_ms) <= VISION_TIMEOUT_MS


def centre_in_ball_roi(cx, cy):
    return (
        cx >= BALL_LEFT
        and cx <= BALL_RIGHT
        and cy >= BALL_TOP
        and cy <= BALL_BOTTOM
    )


def metal_appearance_score(img, cx, cy, radius):
    """Score neutral highlights plus local light/dark contrast."""
    sample_step = radius // 3
    if sample_step < 1:
        sample_step = 1

    offsets = (
        (0, 0),
        (-sample_step, 0),
        (sample_step, 0),
        (0, -sample_step),
        (0, sample_step),
        (-sample_step, -sample_step),
        (sample_step, -sample_step),
        (-sample_step, sample_step),
        (sample_step, sample_step),
    )
    best_neutral = 0
    darkest = 255
    brightest = 0

    for dx, dy in offsets:
        pixel = img.get_pixel(cx + dx, cy + dy)
        red = pixel[0]
        green = pixel[1]
        blue = pixel[2]
        low_channel = min(red, green, blue)
        high_channel = max(red, green, blue)
        brightness = (red + green + blue) // 3
        neutral = low_channel - (high_channel - low_channel) // 2

        if neutral > best_neutral:
            best_neutral = neutral
        if brightness < darkest:
            darkest = brightness
        if brightness > brightest:
            brightest = brightness

    return best_neutral + (brightest - darkest)


def tracking_search_roi(last_x, lost_frames):
    if last_x < 0.0:
        return CIRCLE_ROI

    roi_left = CIRCLE_ROI[0]
    roi_right = CIRCLE_ROI[0] + CIRCLE_ROI[2]
    half_width = (
        TRACK_SEARCH_HALF_WIDTH
        + min(lost_frames, TRACK_SEARCH_EXPAND_LIMIT)
        * TRACK_SEARCH_EXPAND_PX
    )
    search_left = int(last_x) - half_width
    search_right = int(last_x) + half_width

    if search_left < roi_left:
        search_left = roi_left
    if search_right > roi_right:
        search_right = roi_right

    return (
        search_left,
        CIRCLE_ROI[1],
        search_right - search_left,
        CIRCLE_ROI[3],
    )


def select_circle(img, circles, last_x, lost_frames, reject_stats):
    best = None
    best_score = -1000000
    locked = last_x >= 0.0 and lost_frames < REACQUIRE_AFTER_LOST

    for circle in circles:
        cx = circle.x()
        cy = circle.y()
        radius = circle.r()
        y_error = abs(cy - EXPECTED_Y)

        if y_error > MAX_Y_ERROR:
            reject_stats[0] += 1
            continue
        if not centre_in_ball_roi(cx, cy):
            reject_stats[2] += 1
            continue

        if last_x >= 0.0:
            track_distance = abs(cx - last_x)
        else:
            track_distance = 0

        if locked and track_distance > TRACK_LOCK_WINDOW_X:
            reject_stats[1] += 1
            continue

        metal_score = metal_appearance_score(img, cx, cy, radius)
        score = circle.magnitude()
        score -= y_error * Y_ERROR_WEIGHT
        score -= abs(radius - EXPECTED_RADIUS) * RADIUS_ERROR_WEIGHT
        score += metal_score * METAL_SCORE_WEIGHT
        if locked:
            score -= track_distance * TRACK_X_WEIGHT

        if best is None or score > best_score:
            best = circle
            best_score = score

    return best


def find_candidates(img, search_roi, threshold):
    return img.find_circles(
        roi=search_roi,
        threshold=threshold,
        x_margin=20,
        y_margin=12,
        r_margin=10,
        r_min=RADIUS_MIN,
        r_max=RADIUS_MAX,
        r_step=1,
    )


def draw_status(
    img,
    measurement_valid,
    held,
    raw_x,
    raw_y,
    raw_radius,
    filtered_x,
    filtered_y,
    filtered_radius,
    x_cm,
    v_cm_s,
    a_cm_s2,
    vision_age_ms,
    observer_valid,
    lost_frames,
    candidate_count,
    fps,
):
    img.draw_rectangle(BALL_ROI, color=(0, 255, 0), thickness=2)
    img.draw_line(
        CIRCLE_ROI[0],
        EXPECTED_Y,
        CIRCLE_ROI[0] + CIRCLE_ROI[2] - 1,
        EXPECTED_Y,
        color=(0, 255, 255),
        thickness=1,
    )

    if filtered_x >= 0.0 and (measurement_valid or held):
        cx = int(filtered_x + 0.5)
        cy = int(filtered_y + 0.5)
        radius = int(filtered_radius + 0.5)
        img.draw_circle(
            cx,
            cy,
            radius,
            color=(255, 255, 0),
            thickness=2,
        )
        img.draw_cross(cx, cy, color=(255, 0, 0), size=8, thickness=2)

    if measurement_valid:
        line1 = "BALL RAW X:%.1f Y:%.1f R:%.1f" % (
            raw_x,
            raw_y,
            raw_radius,
        )
        color = (0, 255, 0)
    elif held:
        line1 = "BALL HOLD LOST:%d" % lost_frames
        color = (255, 255, 0)
    else:
        line1 = "BALL LOST:%d" % lost_frames
        color = (255, 0, 0)

    line2 = "X:%+.2f V:%+.2f A:%+.1f AGE:%d" % (
        x_cm,
        v_cm_s,
        a_cm_s2,
        vision_age_ms,
    )
    if not observer_valid:
        line2 = "STATE WAIT C:%d FPS:%.1f" % (candidate_count, fps)
    img.draw_string_advanced(2, 2, 16, line1, color=color)
    img.draw_string_advanced(2, 22, 15, line2, color=color)


try:
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=IMAGE_WIDTH, height=IMAGE_HEIGHT)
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
    time.sleep_ms(800)

    clock = time.clock()
    filtered_x = -1.0
    filtered_y = -1.0
    filtered_radius = -1.0
    lost_frames = LOST_LIMIT
    last_report_ms = time.ticks_ms()
    last_gc_ms = last_report_ms
    observer = AlphaBetaObserver()

    print("S04_START")
    print("S04_SOURCE,size=%dx%d,pixformat=RGB565" %
          (IMAGE_WIDTH, IMAGE_HEIGHT))
    print("S04_BALL_ROI:", BALL_ROI)
    print("S04_CIRCLE_ROI:", CIRCLE_ROI)
    print(
        "S04_CAL_X,MINUS5:%.1f,ZERO:%.1f,PLUS5:%.1f"
        % (
            CALIBRATION_MINUS5_X,
            CALIBRATION_ZERO_X,
            CALIBRATION_PLUS5_X,
        )
    )

    while True:
        os.exitpoint()
        clock.tick()
        img = sensor.snapshot()
        search_roi = tracking_search_roi(filtered_x, lost_frames)
        reject_stats = [0, 0, 0]

        circles = find_candidates(img, search_roi, CIRCLE_THRESHOLD)
        strict_count = len(circles) if circles else 0
        recovery_count = 0
        used_recovery = False

        if circles:
            selected = select_circle(
                img,
                circles,
                filtered_x,
                lost_frames,
                reject_stats,
            )
        else:
            selected = None

        # Allow recovery during initial acquisition as well as tracking.
        if selected is None:
            recovery_circles = find_candidates(
                img,
                search_roi,
                RECOVERY_CIRCLE_THRESHOLD,
            )
            recovery_count = (
                len(recovery_circles) if recovery_circles else 0
            )
            if recovery_circles:
                recovery_selected = select_circle(
                    img,
                    recovery_circles,
                    filtered_x,
                    lost_frames,
                    reject_stats,
                )
                if recovery_selected is not None:
                    circles = recovery_circles
                    selected = recovery_selected
                    used_recovery = True

        candidate_count = 0
        if circles:
            for candidate in circles:
                if centre_in_ball_roi(candidate.x(), candidate.y()):
                    candidate_count += 1
                    if DEBUG_CIRCLES:
                        img.draw_circle(
                            candidate.x(),
                            candidate.y(),
                            candidate.r(),
                            color=(255, 0, 255),
                            thickness=1,
                        )

        measurement_valid = selected is not None
        held = False
        raw_x = -1.0
        raw_y = -1.0
        raw_radius = -1.0

        if measurement_valid:
            raw_x = float(selected.x())
            raw_y = float(selected.y())
            raw_radius = float(selected.r())
            reacquired = (
                filtered_x < 0.0
                or lost_frames > SHORT_MISS_HOLD_FRAMES
            )

            if reacquired:
                filtered_x = raw_x
                filtered_y = raw_y
                filtered_radius = raw_radius
            else:
                position_delta = abs(raw_x - filtered_x)
                if position_delta > POSITION_DEADBAND_PX:
                    if position_delta >= FAST_FOLLOW_DELTA_PX:
                        position_alpha = POSITION_ALPHA_FAST
                    else:
                        position_alpha = POSITION_ALPHA_SLOW
                    filtered_x = (
                        position_alpha * raw_x
                        + (1.0 - position_alpha) * filtered_x
                    )
                filtered_y = (
                    SHAPE_ALPHA * raw_y
                    + (1.0 - SHAPE_ALPHA) * filtered_y
                )
                filtered_radius = (
                    SHAPE_ALPHA * raw_radius
                    + (1.0 - SHAPE_ALPHA) * filtered_radius
                )

            lost_frames = 0
        else:
            lost_frames += 1
            if lost_frames > LOST_LIMIT:
                lost_frames = LOST_LIMIT
            held = (
                filtered_x >= 0.0
                and lost_frames <= SHORT_MISS_HOLD_FRAMES
            )

        now_ms = time.ticks_ms()
        if measurement_valid:
            measurement_cm = pixel_to_cm(raw_x)
            x_cm, v_cm_s, a_cm_s2 = observer.update(
                measurement_cm,
                now_ms,
            )
        else:
            x_cm, v_cm_s, a_cm_s2 = observer.predict(now_ms)
        vision_age_ms = observer.age_ms(now_ms)
        observer_valid = observer.valid(now_ms)
        if not observer.initialized:
            x_cm = -99.0
            v_cm_s = 0.0
            a_cm_s2 = 0.0

        draw_status(
            img,
            measurement_valid,
            held,
            raw_x,
            raw_y,
            raw_radius,
            filtered_x,
            filtered_y,
            filtered_radius,
            x_cm,
            v_cm_s,
            a_cm_s2,
            vision_age_ms,
            observer_valid,
            lost_frames,
            candidate_count,
            clock.fps(),
        )
        Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

        if time.ticks_diff(now_ms, last_report_ms) >= REPORT_PERIOD_MS:
            print(
                "BALL,%d,HOLD:%d,RX:%.1f,RY:%.1f,RR:%.1f,"
                "FX:%.1f,FY:%.1f,XCM:%+.2f,VCM:%+.2f,ACM:%+.1f,"
                "AGE:%d,OV:%d,LF:%d,C:%d,HS:%d,HR:%d,REC:%d,SW:%d,"
                "FPS:%.1f,RJY:%d,RJD:%d,RJB:%d"
                % (
                    1 if measurement_valid else 0,
                    1 if held else 0,
                    raw_x,
                    raw_y,
                    raw_radius,
                    filtered_x,
                    filtered_y,
                    x_cm,
                    v_cm_s,
                    a_cm_s2,
                    vision_age_ms,
                    1 if observer_valid else 0,
                    lost_frames,
                    candidate_count,
                    strict_count,
                    recovery_count,
                    1 if used_recovery else 0,
                    search_roi[2],
                    clock.fps(),
                    reject_stats[0],
                    reject_stats[1],
                    reject_stats[2],
                )
            )
            last_report_ms = now_ms

        if time.ticks_diff(now_ms, last_gc_ms) >= GC_PERIOD_MS:
            gc.collect()
            last_gc_ms = now_ms

except KeyboardInterrupt:
    print("S04_STOP,user")
except BaseException as error:
    print("S04_ERROR,%s" % error)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    if display_initialized:
        Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    if media_initialized:
        MediaManager.deinit()
    gc.collect()
    print("S04_CLEANUP,complete")
