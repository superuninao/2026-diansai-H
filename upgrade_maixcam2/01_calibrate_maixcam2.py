"""MaixCAM2 实车安装标定与视觉帧率/阈值验证脚本。

使用步骤（不接电机、不发车，单独通电 MaixCAM2 即可）：
1. 把本文件和 main_maixcam2.py 放在同一目录上传到 MaixCAM2，在 MaixVision 中运行本脚本。
2. 先观察管道在画面中的竖直位置（绿框为 BALL_ROI，黄线为 EXPECTED_Y），如果管道不在框内，
   修改 main_maixcam2.py 中的 SENSOR_HMIRROR / SENSOR_VFLIP / BALL_ROI / CIRCLE_ROI / EXPECTED_Y。
3. 把钢球依次静止放在管道的 -5cm、0cm、+5cm 刻度处，看终端输出的 AVG_X、AVG_Y、AVG_R，
   填入 main_maixcam2.py 的：
   - CALIBRATION_MINUS5_IMAGE_X
   - CALIBRATION_ZERO_IMAGE_X
   - CALIBRATION_PLUS5_IMAGE_X
   - EXPECTED_Y / RADIUS_MIN / RADIUS_MAX / EXPECTED_RADIUS
4. 用手拨动钢球快速来回滚动，观察 FPS（应稳定 50~60）、VIS_MS（通常 2~5ms）与检出率 DET_PCT，
   如滚动时有拖影漏检，优先调小 MANUAL_EXPOSURE_US（如 3000~5000）并适当提高补光或 MANUAL_GAIN。
"""

import time as pytime
from collections import deque

from maix import app, display, image

import main_maixcam2 as cfg

# 如果只想快速测试不同曝光，可直接在这里覆写（0 表示沿用 main_maixcam2.py 的值）
OVERRIDE_EXPOSURE_US = 0
OVERRIDE_GAIN = 0


def run_calibration():
    if OVERRIDE_EXPOSURE_US > 0:
        cfg.MANUAL_EXPOSURE_US = OVERRIDE_EXPOSURE_US
    if OVERRIDE_GAIN > 0:
        cfg.MANUAL_GAIN = OVERRIDE_GAIN

    cam = cfg.init_camera()
    disp = display.Display()
    vision = cfg.BallVision()

    xs = deque(maxlen=30)
    ys = deque(maxlen=30)
    rs = deque(maxlen=30)

    c_green = image.Color.from_rgb(0, 255, 0)
    c_yellow = image.Color.from_rgb(255, 255, 0)
    c_red = image.Color.from_rgb(255, 0, 0)
    c_cyan = image.Color.from_rgb(0, 200, 200)
    c_white = image.Color.from_rgb(255, 255, 255)

    last_report_ms = cfg.monotonic_ms()
    last_disp_ms = last_report_ms
    total_frames = 0
    valid_frames = 0
    vis_ms_acc = 0.0
    rad_sup_acc = 0.0
    side_edge_acc = 0.0
    metal_acc = 0.0
    fps = 0.0

    print("CALIBRATION_STARTED,CAM:%dx%d@%dfps,EXP_US:%d" % (
        cfg.IMG_W, cfg.IMG_H, cfg.CAMERA_FPS, cfg.MANUAL_EXPOSURE_US))

    try:
        while not app.need_exit():
            img = cam.read()
            if img is None:
                continue

            t0 = pytime.monotonic_ns()
            m = vision.detect(img)
            vis_ms = (pytime.monotonic_ns() - t0) / 1_000_000.0

            total_frames += 1
            vis_ms_acc += vis_ms
            if m.valid:
                valid_frames += 1
                xs.append(m.raw_image_x)
                ys.append(m.image_y)
                rs.append(m.radius)
                rad_sup_acc += m.radial_ratio
                side_edge_acc += m.side_edge
                metal_acc += m.metal
            elif vision.lost_frames >= cfg.REACQUIRE_AFTER_LOST:
                xs.clear()
                ys.clear()
                rs.clear()

            now_ms = cfg.monotonic_ms()
            if now_ms - last_report_ms >= 500:
                dt_ms = max(1, now_ms - last_report_ms)
                fps = total_frames * 1000.0 / dt_ms
                det_pct = 100.0 * valid_frames / max(1, total_frames)
                avg_vis = vis_ms_acc / max(1, total_frames)
                if valid_frames > 0 and xs:
                    avg_x = sum(xs) / len(xs)
                    avg_y = sum(ys) / len(ys)
                    avg_r = sum(rs) / len(rs)
                    span_x = max(xs) - min(xs)
                    cm = cfg.BallController.pixel_to_cm(
                        avg_x * cfg.CONTROL_COORD_WIDTH / cfg.IMG_W)
                    print(
                        "CAL,FPS:%.1f,VIS:%.2fms,DET:%.1f%%,"
                        "AVG_X:%.2f(span:%.2f),AVG_Y:%.1f,AVG_R:%.1f,"
                        "CM:%.2f,RAD_SUP:%.2f,SIDE:%.1f,METAL:%.0f"
                        % (fps, avg_vis, det_pct, avg_x, span_x,
                           avg_y, avg_r, cm,
                           rad_sup_acc / valid_frames,
                           side_edge_acc / valid_frames,
                           metal_acc / valid_frames)
                    )
                else:
                    xs.clear()
                    ys.clear()
                    rs.clear()
                    print("CAL,FPS:%.1f,VIS:%.2fms,DET:0.0%%,NO_BALL" % (
                        fps, avg_vis))
                total_frames = 0
                valid_frames = 0
                vis_ms_acc = 0.0
                rad_sup_acc = 0.0
                side_edge_acc = 0.0
                metal_acc = 0.0
                last_report_ms = now_ms

            if now_ms - last_disp_ms >= 33:
                rx, ry, rw, rh = cfg.BALL_ROI
                img.draw_rect(rx, ry, rw, rh, color=c_green, thickness=2)
                img.draw_line(0, cfg.EXPECTED_Y, cfg.IMG_W - 1, cfg.EXPECTED_Y,
                              color=c_yellow, thickness=1)
                for cx_ctrl in (cfg.CALIBRATION_MINUS5_X,
                                cfg.CENTER_X,
                                cfg.CALIBRATION_PLUS5_X):
                    ix = cfg.control_to_image_x(cx_ctrl)
                    img.draw_line(ix, 0, ix, cfg.IMG_H - 1,
                                  color=c_cyan, thickness=1)
                if m.valid or m.held:
                    dx = int(m.image_x + 0.5)
                    dy = int(m.image_y + 0.5)
                    dr = max(2, int(m.radius + 0.5))
                    img.draw_circle(dx, dy, dr,
                                    color=c_yellow if m.valid else c_red,
                                    thickness=2)
                    img.draw_line(dx - 6, dy, dx + 6, dy, color=c_red, thickness=2)
                    img.draw_line(dx, dy - 6, dx, dy + 6, color=c_red, thickness=2)
                disp_x = m.raw_image_x if m.valid else m.image_x
                hud = "CAL %.0fFPS %.1fms X:%.1f Y:%.1f R:%.1f" % (
                    fps, vis_ms, disp_x, m.image_y, m.radius)
                img.draw_string(8, 8, hud, color=c_white, scale=1.2, thickness=1)
                disp.show(img)
                last_disp_ms = now_ms
    finally:
        try:
            cam.close()
        except Exception:
            pass
        try:
            disp.close()
        except Exception:
            pass


if __name__ == "__main__":
    run_calibration()
