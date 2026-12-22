"""MaixCAM2 v2 第 2 步标定工具：30 FPS LAB 色块识别与三点分段像素标定。

使用说明（100% 单文件零本地依赖，不驱动电机，直接在 MaixVision 运行）：
1. 固定摄像头后再运行本脚本，观察屏幕 10 Hz HUD 中的绿框（BALL_ROI）和黄线（EXPECTED_Y）；
   若管道不在框内，修改 `SEARCH_ROI`、`BALL_ROI`、`EXPECTED_Y` 或 `SENSOR_HMIRROR`/`SENSOR_VFLIP`。
2. 依次将 1 cm 钢球静置在管道 `-5 cm`、`0 cm`、`+5 cm` 刻度线处，记录终端每 500 ms 输出的
   `AVG_X`（确认 `span <= 1.0 px`）、`AVG_Y`、`AVG_R`，直接回填到 `main_maixcam2_v2.py` 的：
   - `CALIB_MINUS5_PX` / `CALIB_ZERO_PX` / `CALIB_PLUS5_PX`
   - `EXPECTED_Y` / `EXPECTED_RADIUS`
3. 拿走钢球确认空管 `DET:0.0%` 零误报；用手快速拨球全程滚动确认 `FPS` 稳定且检出率 >= 99%。
"""

import time as pytime
from collections import deque

# ============================================================
# 摄像头与 v2 LAB 视觉参数（与 main_maixcam2_v2.py 保持一致）
# ============================================================
IMG_W = 640
IMG_H = 480
CAMERA_FPS = 30
SENSOR_HMIRROR = False
SENSOR_VFLIP = False
MANUAL_EXPOSURE_US = 0  # 0=自动曝光；快滚拖影时可锁定 2500~6000 us
MANUAL_GAIN = 0

BALL_LAB_THRESHOLDS = [(0, 100, -12, 12, -14, 14)]
SEARCH_ROI = (95, 242, 520, 64)
BALL_ROI = (105, 250, 500, 48)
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

MOVE_DISTANCE_CM = 5.0
CALIB_MINUS5_PX = 221.5
CALIB_ZERO_PX = 327.0
CALIB_PLUS5_PX = 433.0

DISPLAY_INTERVAL_MS = 100  # 10 Hz HUD 刷新

_METAL_OFFSETS = (
    (0, 0), (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (1, -1), (-1, 1), (1, 1),
)


def monotonic_ms():
    return pytime.monotonic_ns() // 1_000_000


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def px_to_cm(px):
    if px >= CALIB_ZERO_PX:
        span = CALIB_PLUS5_PX - CALIB_ZERO_PX
    else:
        span = CALIB_ZERO_PX - CALIB_MINUS5_PX
    if abs(span) <= 1e-6:
        return 0.0
    return (px - CALIB_ZERO_PX) * MOVE_DISTANCE_CM / span


class CalibBallTracker:
    """与 main_maixcam2_v2.py 完全一致的 LAB find_blobs + 九宫格金属高光跟踪器。"""

    def __init__(self):
        self.last_px = -1.0
        self.last_cy = EXPECTED_Y
        self.last_radius = EXPECTED_RADIUS
        self.lost_frames = 30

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
        return (left, sy, max(24, right - left), sh)

    @staticmethod
    def _metal_score(get_rgb, w, h, cx, cy, step):
        cx_i = int(round(cx))
        cy_i = int(round(cy))
        s = max(1, int(step))
        max_neutral = -999
        min_bright = 999
        max_bright = -999
        for dx, dy in _METAL_OFFSETS:
            px = int(clamp(cx_i + dx * s, 0, w - 1))
            py = int(clamp(cy_i + dy * s, 0, h - 1))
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

    def _select_candidate(self, candidates, get_rgb, w, h):
        locked = self.last_px >= 0.0 and self.lost_frames < 3
        best = None
        best_score = -1e9
        for bx, by, bw, bh, bcx, bcy, pixels in candidates:
            if (bw < BLOB_MIN_DIM_PX or bw > BLOB_MAX_DIM_PX
                    or bh < BLOB_MIN_DIM_PX or bh > BLOB_MAX_DIM_PX):
                continue
            aspect = max(bw / max(1.0, float(bh)), bh / max(1.0, float(bw)))
            if aspect > BLOB_MAX_ASPECT:
                continue
            fused_cx = 0.5 * (float(bcx) + (float(bx) + 0.5 * float(bw)))
            fused_cy = 0.5 * (float(bcy) + (float(by) + 0.5 * float(bh)))
            y_err = abs(fused_cy - EXPECTED_Y)
            if y_err > MAX_Y_ERROR or not self.in_ball_roi(fused_cx, fused_cy):
                continue
            jump = abs(fused_cx - self.last_px) if self.last_px >= 0.0 else 0.0
            if locked and jump > MAX_JUMP_PX:
                continue
            radius = 0.25 * (bw + bh)
            step = max(1, int(round(radius * 0.45)))
            metal = self._metal_score(get_rgb, w, h, fused_cx, fused_cy, step)
            fill = float(pixels) / max(1.0, float(bw * bh))
            score = (
                metal * 1.4
                + fill * 35.0
                - y_err * 3.5
                - abs(radius - EXPECTED_RADIUS) * 6.0
                - (aspect - 1.0) * 18.0
                - (jump * 0.6 if locked else 0.0)
            )
            if score > best_score:
                best_score = score
                best = (fused_cx, fused_cy, radius, metal)
        return best

    def detect_maix(self, img):
        w, h = img.width(), img.height()

        def get_rgb(px, py):
            v = img.get_pixel(px, py, rgbtuple=True)
            return int(v[0]), int(v[1]), int(v[2])

        def scan(roi):
            blobs = img.find_blobs(
                BALL_LAB_THRESHOLDS,
                roi=list(roi),
                pixels_threshold=BLOB_MIN_PIXELS,
                area_threshold=BLOB_MIN_AREA,
                merge=True,
                margin=2,
            )
            return [
                (b.x(), b.y(), b.w(), b.h(), b.cx(), b.cy(), b.pixels())
                for b in blobs
            ]

        local_roi = self._search_roi()
        sel = self._select_candidate(scan(local_roi), get_rgb, w, h)
        if sel is None and local_roi != SEARCH_ROI:
            sel = self._select_candidate(scan(SEARCH_ROI), get_rgb, w, h)
        if sel is not None:
            self.last_px, self.last_cy, self.last_radius, metal = sel
            self.lost_frames = 0
            return True, self.last_px, self.last_cy, self.last_radius, metal
        self.lost_frames = min(30, self.lost_frames + 1)
        return False, self.last_px, self.last_cy, self.last_radius, 0.0

    def detect_rgb(self, rgb_arr):
        """PC 离线测试接口（使用 OpenCV LAB 转换验证标定逻辑）。"""
        import cv2
        import numpy as np

        h, w = rgb_arr.shape[:2]

        def get_rgb(px, py):
            v = rgb_arr[py, px]
            return int(v[0]), int(v[1]), int(v[2])

        def scan(roi):
            rx, ry, rw, rh = roi
            x0, y0 = max(0, min(w - 1, rx)), max(0, min(h - 1, ry))
            x1, y1 = max(x0 + 1, min(w, rx + rw)), max(y0 + 1, min(h, ry + rh))
            lab = cv2.cvtColor(rgb_arr[y0:y1, x0:x1], cv2.COLOR_RGB2LAB)
            l_ch = lab[:, :, 0].astype(np.float32) * (100.0 / 255.0)
            a_ch = lab[:, :, 1].astype(np.int16) - 128
            b_ch = lab[:, :, 2].astype(np.int16) - 128
            mask = np.zeros(l_ch.shape, dtype=np.uint8)
            for l0, l1, a0, a1, b0, b1 in BALL_LAB_THRESHOLDS:
                mask[
                    (l_ch >= l0) & (l_ch <= l1)
                    & (a_ch >= a0) & (a_ch <= a1)
                    & (b_ch >= b0) & (b_ch <= b1)
                ] = 255
            n, _, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
            cands = []
            for idx in range(1, n):
                area = int(stats[idx, cv2.CC_STAT_AREA])
                if area < BLOB_MIN_PIXELS:
                    continue
                cands.append((
                    x0 + int(stats[idx, cv2.CC_STAT_LEFT]),
                    y0 + int(stats[idx, cv2.CC_STAT_TOP]),
                    int(stats[idx, cv2.CC_STAT_WIDTH]),
                    int(stats[idx, cv2.CC_STAT_HEIGHT]),
                    x0 + float(cents[idx][0]),
                    y0 + float(cents[idx][1]),
                    area,
                ))
            return cands

        local_roi = self._search_roi()
        sel = self._select_candidate(scan(local_roi), get_rgb, w, h)
        if sel is None and local_roi != SEARCH_ROI:
            sel = self._select_candidate(scan(SEARCH_ROI), get_rgb, w, h)
        if sel is not None:
            self.last_px, self.last_cy, self.last_radius, metal = sel
            self.lost_frames = 0
            return True, self.last_px, self.last_cy, self.last_radius, metal
        self.lost_frames = min(30, self.lost_frames + 1)
        return False, self.last_px, self.last_cy, self.last_radius, 0.0


def run():
    """MaixCAM2 上板运行入口（延迟导入 maix 模块）。"""
    from maix import app, camera, display, image

    cam = camera.Camera(IMG_W, IMG_H, image.Format.FMT_RGB888, fps=CAMERA_FPS)
    cam.hmirror(1 if SENSOR_HMIRROR else 0)
    cam.vflip(1 if SENSOR_VFLIP else 0)
    for _ in range(5):
        cam.read()
    if MANUAL_EXPOSURE_US > 0:
        cam.exposure(MANUAL_EXPOSURE_US)
    if MANUAL_GAIN > 0:
        cam.gain(MANUAL_GAIN)

    disp = display.Display()
    tracker = CalibBallTracker()

    xs = deque(maxlen=30)
    ys = deque(maxlen=30)
    rs = deque(maxlen=30)
    last_report_ms = monotonic_ms()
    last_disp_ms = last_report_ms
    total_frames = 0
    valid_frames = 0
    metal_acc = 0.0
    fps = float(CAMERA_FPS)

    c_green = image.Color.from_rgb(0, 255, 0)
    c_yellow = image.Color.from_rgb(255, 255, 0)
    c_red = image.Color.from_rgb(255, 0, 0)
    c_cyan = image.Color.from_rgb(0, 200, 200)
    c_white = image.Color.from_rgb(255, 255, 255)

    print("STEP2_VISION_CALIB_V2_START,CAM:%dx%d@%dFPS" % (
        IMG_W, IMG_H, CAMERA_FPS
    ))
    try:
        while not app.need_exit():
            img = cam.read()
            if img is None:
                pytime.sleep(0.002)
                continue

            valid, px, cy, radius, metal = tracker.detect_maix(img)
            total_frames += 1
            if valid:
                valid_frames += 1
                xs.append(px)
                ys.append(cy)
                rs.append(radius)
                metal_acc += metal
            elif tracker.lost_frames >= 5:
                xs.clear()
                ys.clear()
                rs.clear()

            now_ms = monotonic_ms()
            if now_ms - last_report_ms >= 500:
                dt_ms = max(1, now_ms - last_report_ms)
                fps = total_frames * 1000.0 / dt_ms
                det_pct = 100.0 * valid_frames / max(1, total_frames)
                if valid_frames > 0 and xs:
                    avg_x = sum(xs) / len(xs)
                    avg_y = sum(ys) / len(ys)
                    avg_r = sum(rs) / len(rs)
                    span_x = max(xs) - min(xs)
                    print(
                        "CAL_V2,FPS:%.1f,DET:%.1f%%,AVG_X:%.2f(span:%.2f),"
                        "AVG_Y:%.1f,AVG_R:%.1f,CM:%+.2f,METAL:%.0f"
                        % (fps, det_pct, avg_x, span_x, avg_y, avg_r,
                           px_to_cm(avg_x), metal_acc / valid_frames)
                    )
                else:
                    print("CAL_V2,FPS:%.1f,DET:0.0%%,NO_BALL" % fps)
                total_frames = 0
                valid_frames = 0
                metal_acc = 0.0
                last_report_ms = now_ms

            if now_ms - last_disp_ms >= DISPLAY_INTERVAL_MS:
                rx, ry, rw, rh = BALL_ROI
                img.draw_rect(rx, ry, rw, rh, color=c_green, thickness=2)
                img.draw_line(0, int(EXPECTED_Y), IMG_W - 1, int(EXPECTED_Y),
                              color=c_yellow, thickness=1)
                for mark_px in (CALIB_MINUS5_PX, CALIB_ZERO_PX, CALIB_PLUS5_PX):
                    ix = int(round(mark_px))
                    img.draw_line(ix, ry - 12, ix, ry + rh + 12,
                                  color=c_cyan, thickness=1)
                if valid:
                    dx, dy = int(round(px)), int(round(cy))
                    dr = max(3, int(round(radius)))
                    img.draw_circle(dx, dy, dr, color=c_yellow, thickness=2)
                    img.draw_line(dx - 6, dy, dx + 6, dy, color=c_red, thickness=1)
                    img.draw_line(dx, dy - 6, dx, dy + 6, color=c_red, thickness=1)
                hud = "CAL_V2 %.1fFPS X:%.1f Y:%.1f R:%.1f CM:%+.2f" % (
                    fps, px if valid else -1.0, cy, radius,
                    px_to_cm(px) if valid else 0.0,
                )
                img.draw_string(8, 8, hud, color=c_white, scale=1.2, thickness=1)
                disp.show(img)
                last_disp_ms = now_ms
    finally:
        for res in (cam, disp):
            try:
                res.close()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("STEP2_VISION_CALIB_V2_STOPPED")
