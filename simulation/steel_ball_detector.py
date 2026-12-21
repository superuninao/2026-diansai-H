#!/usr/bin/env python3
"""Fixed-camera steel-ball detector for the PPR pipe in problem H.

The detector deliberately does not threshold brightness: a mirror ball can be
bright or dark depending on what it reflects.  It first finds the saturated
green pipe inside a fixed ROI, then finds low-colour circular objects inside
the pipe.  A Hough-circle fallback is used when the colour mask is incomplete.
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


REFERENCE_SIZE = (1920, 1080)
# Measured once for gangqiu_test_video.mp4.  It intentionally leaves margin
# for the small pipe motion visible in this hand-held test recording.
DEFAULT_ROI = (30, 390, 1880, 320)  # x, y, width, height


@dataclass
class Detection:
    center: tuple[float, float]
    radius: float
    confidence: float
    source: str
    pipe_box: tuple[int, int, int, int]
    pipe_y_norm: float


def clamp_roi(
    roi: tuple[int, int, int, int], frame_width: int, frame_height: int
) -> tuple[int, int, int, int]:
    x, y, w, h = roi
    x = max(0, min(x, frame_width - 1))
    y = max(0, min(y, frame_height - 1))
    w = max(1, min(w, frame_width - x))
    h = max(1, min(h, frame_height - y))
    return x, y, w, h


def scaled_default_roi(frame_width: int, frame_height: int) -> tuple[int, int, int, int]:
    sx = frame_width / REFERENCE_SIZE[0]
    sy = frame_height / REFERENCE_SIZE[1]
    x, y, w, h = DEFAULT_ROI
    return clamp_roi(
        (round(x * sx), round(y * sy), round(w * sx), round(h * sy)),
        frame_width,
        frame_height,
    )


def parse_roi(text: str) -> tuple[int, int, int, int]:
    try:
        values = tuple(int(v.strip()) for v in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("ROI 必须为整数 x,y,w,h") from exc
    if len(values) != 4 or values[2] <= 0 or values[3] <= 0:
        raise argparse.ArgumentTypeError("ROI 必须为 x,y,w,h，且 w、h 大于 0")
    return values


class SteelBallDetector:
    """Detect a mirror steel ball and convert its position to pipe coordinates."""

    def __init__(self, roi: tuple[int, int, int, int], pipe_length_cm: float = 25.0):
        self.roi = roi
        self.pipe_length_cm = pipe_length_cm
        self.last_x_norm: Optional[float] = None
        self.smooth_x_norm: Optional[float] = None
        self.missed_frames = 0

    @staticmethod
    def _largest_pipe_box(roi_bgr: np.ndarray) -> Optional[tuple[int, int, int, int]]:
        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
        # Wide hue range tolerates auto white-balance and exposure changes.
        green = cv2.inRange(hsv, (30, 55, 35), (100, 255, 255))

        # The pipe is the only object producing a long run of green pixels in
        # many adjacent rows.  Row projection prevents sparse green reflections
        # on the black chassis from becoming part of its bounding box.
        row_counts = np.count_nonzero(green, axis=1)
        dense_rows = np.flatnonzero(row_counts > 0.35 * roi_bgr.shape[1])
        if dense_rows.size == 0:
            return None

        runs: list[list[int]] = []
        for row in dense_rows:
            if not runs or row > runs[-1][-1] + 1:
                runs.append([int(row)])
            else:
                runs[-1].append(int(row))
        run = max(runs, key=lambda rows: sum(row_counts[rows]))
        band_y1, band_y2 = run[0], run[-1] + 1
        band = green[band_y1:band_y2]
        column_counts = np.count_nonzero(band, axis=0)
        pipe_columns = np.flatnonzero(column_counts > 0.18 * band.shape[0])
        if pipe_columns.size == 0:
            return None
        pipe_x = int(pipe_columns[0])
        pipe_w = int(pipe_columns[-1] - pipe_columns[0] + 1)
        if pipe_w < 0.60 * roi_bgr.shape[1]:
            return None

        # Include the white lips above and below the green interior.  Keeping a
        # stable geometric height also makes size thresholds resolution-free.
        band_height = band_y2 - band_y1
        pad_y = max(4, round(0.15 * band_height))
        pipe_y = max(0, band_y1 - pad_y)
        pipe_y2 = min(roi_bgr.shape[0], band_y2 + pad_y)
        return pipe_x, pipe_y, pipe_w, pipe_y2 - pipe_y

    @staticmethod
    def _colour_candidates(
        pipe_bgr: np.ndarray, expected_x: Optional[float]
    ) -> list[tuple[float, tuple[float, float], float, float]]:
        """Return (score, center, radius, circularity) candidates."""
        height, width = pipe_bgr.shape[:2]
        hsv = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2HSV)
        b, g, r = cv2.split(pipe_bgr)
        excess_green = g.astype(np.int16) - np.maximum(b, r).astype(np.int16)

        # Mirror reflections change V strongly, but are generally achromatic.
        candidate_mask = ((hsv[:, :, 1] < 120) & (excess_green < 45)).astype(np.uint8) * 255

        # Exclude white pipe edges and black fixtures at both endpoints.
        candidate_mask[: round(0.17 * height), :] = 0
        candidate_mask[round(0.91 * height) :, :] = 0
        candidate_mask[:, : round(0.018 * width)] = 0
        candidate_mask[:, round(0.982 * width) :] = 0

        open_size = max(5, round(height * 0.055))
        if open_size % 2 == 0:
            open_size += 1
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_size, open_size))
        candidate_mask = cv2.morphologyEx(candidate_mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(
            candidate_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            if area < 0.012 * height * height or area > 0.32 * height * height:
                continue
            diameter_ratio = max(w, h) / height
            aspect = w / max(h, 1)
            if not (0.20 <= diameter_ratio <= 0.56 and 0.55 <= aspect <= 1.65):
                continue

            perimeter = cv2.arcLength(contour, True)
            circularity = 4.0 * math.pi * area / max(perimeter * perimeter, 1.0)
            (cx, cy), radius = cv2.minEnclosingCircle(contour)

            aspect_score = math.exp(-2.8 * abs(math.log(max(aspect, 1e-3))))
            size_score = math.exp(-10.0 * abs(diameter_ratio - 0.36))
            circle_score = max(0.0, min(1.0, circularity / 0.80))
            vertical_score = math.exp(-8.0 * abs(cy / height - 0.52))
            temporal_score = (
                1.0
                if expected_x is None
                else math.exp(-5.0 * abs(cx / width - expected_x))
            )
            score = (
                0.28 * circle_score
                + 0.23 * aspect_score
                + 0.20 * size_score
                + 0.17 * vertical_score
                + 0.12 * temporal_score
            )
            candidates.append((score, (cx, cy), radius, circularity))
        return candidates

    @staticmethod
    def _hough_fallback(
        pipe_bgr: np.ndarray, expected_x: Optional[float]
    ) -> Optional[tuple[tuple[float, float], float, float]]:
        height, width = pipe_bgr.shape[:2]
        gray = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (7, 7), 1.5)
        min_r = max(4, round(0.11 * height))
        max_r = max(min_r + 2, round(0.34 * height))
        circles = cv2.HoughCircles(
            gray,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=max(12, height // 2),
            param1=100,
            param2=24,
            minRadius=min_r,
            maxRadius=max_r,
        )
        if circles is None:
            return None

        best = None
        for cx, cy, radius in circles[0]:
            vertical_score = math.exp(-8.0 * abs(cy / height - 0.52))
            size_score = math.exp(-10.0 * abs(2.0 * radius / height - 0.36))
            temporal_score = (
                1.0
                if expected_x is None
                else math.exp(-5.0 * abs(cx / width - expected_x))
            )
            score = 0.45 * vertical_score + 0.35 * size_score + 0.20 * temporal_score
            if best is None or score > best[0]:
                best = (score, (float(cx), float(cy)), float(radius))
        if best is None or best[0] < 0.42:
            return None
        return best[1], best[2], min(0.74, best[0] * 0.78)

    def detect(self, frame: np.ndarray) -> Optional[Detection]:
        roi_x, roi_y, roi_w, roi_h = clamp_roi(
            self.roi, frame.shape[1], frame.shape[0]
        )
        roi_bgr = frame[roi_y : roi_y + roi_h, roi_x : roi_x + roi_w]
        local_pipe_box = self._largest_pipe_box(roi_bgr)
        if local_pipe_box is None:
            self.missed_frames += 1
            return None

        pipe_x, pipe_y, pipe_w, pipe_h = local_pipe_box
        pipe_bgr = roi_bgr[pipe_y : pipe_y + pipe_h, pipe_x : pipe_x + pipe_w]
        expected_x = self.last_x_norm if self.missed_frames < 8 else None
        candidates = self._colour_candidates(pipe_bgr, expected_x)

        if candidates:
            # A physical ball cannot traverse 2.5 cm in one 60 fps frame.  The
            # gate rejects circular chassis/fixture reflections without adding
            # output lag; it expands briefly if detections were missed.
            gate = 0.10 + 0.03 * min(self.missed_frames, 3)
            plausible = [
                item
                for item in candidates
                if expected_x is None or abs(item[1][0] / pipe_w - expected_x) <= gate
            ]
            score, center, radius, _ = max(
                plausible or candidates, key=lambda item: item[0]
            )
            is_plausible = (
                expected_x is None or abs(center[0] / pipe_w - expected_x) <= gate
            )
            if score >= 0.46 and is_plausible:
                local_center = center
                confidence = max(0.0, min(0.99, score))
                source = "color_shape"
            else:
                local_center = None
        else:
            local_center = None

        if local_center is None:
            fallback = self._hough_fallback(pipe_bgr, expected_x)
            if fallback is None:
                self.missed_frames += 1
                return None
            local_center, radius, confidence = fallback
            gate = 0.10 + 0.03 * min(self.missed_frames, 3)
            if (
                expected_x is not None
                and abs(local_center[0] / pipe_w - expected_x) > gate
            ):
                self.missed_frames += 1
                return None
            source = "hough"

        cx_local, cy_local = local_center
        cx = roi_x + pipe_x + cx_local
        cy = roi_y + pipe_y + cy_local
        x_norm = max(0.0, min(1.0, cx_local / max(pipe_w - 1, 1)))

        # Light smoothing removes single-pixel jitter while keeping control lag low.
        if self.smooth_x_norm is None or self.missed_frames >= 8:
            self.smooth_x_norm = x_norm
        else:
            self.smooth_x_norm = 0.65 * x_norm + 0.35 * self.smooth_x_norm
        self.last_x_norm = x_norm
        self.missed_frames = 0

        global_pipe_box = (
            roi_x + pipe_x,
            roi_y + pipe_y,
            pipe_w,
            pipe_h,
        )
        return Detection(
            center=(cx, cy),
            radius=radius,
            confidence=confidence,
            source=source,
            pipe_box=global_pipe_box,
            pipe_y_norm=cy_local / max(pipe_h - 1, 1),
        )

    def position(self, detection: Detection) -> tuple[float, float, float]:
        pipe_x, _, pipe_w, _ = detection.pipe_box
        x_norm = max(
            0.0, min(1.0, (detection.center[0] - pipe_x) / max(pipe_w - 1, 1))
        )
        x_cm = (x_norm - 0.5) * self.pipe_length_cm
        smooth_norm = x_norm if self.smooth_x_norm is None else self.smooth_x_norm
        smooth_cm = (float(smooth_norm) - 0.5) * self.pipe_length_cm
        return x_norm, x_cm, smooth_cm


def independent_hough(
    frame: np.ndarray, pipe_box: tuple[int, int, int, int]
) -> Optional[tuple[float, float]]:
    """Independent circle estimate used only for sampled validation."""
    x, y, w, h = pipe_box
    crop = frame[y : y + h, x : x + w]
    gray = cv2.GaussianBlur(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), (7, 7), 1.5)
    min_r = max(4, round(0.11 * h))
    max_r = max(min_r + 2, round(0.34 * h))
    circles = cv2.HoughCircles(
        gray,
        cv2.HOUGH_GRADIENT,
        1.2,
        minDist=max(12, h // 2),
        param1=100,
        param2=25,
        minRadius=min_r,
        maxRadius=max_r,
    )
    if circles is None:
        return None
    # The real ball is closest to the trough centre vertically.
    cx, cy, _ = min(circles[0], key=lambda c: abs(c[1] / h - 0.52))
    return x + float(cx), y + float(cy)


def annotate(
    frame: np.ndarray,
    detector: SteelBallDetector,
    detection: Optional[Detection],
    x_cm: Optional[float],
    smooth_cm: Optional[float],
) -> np.ndarray:
    output = frame.copy()
    rx, ry, rw, rh = detector.roi
    cv2.rectangle(output, (rx, ry), (rx + rw, ry + rh), (255, 180, 0), 2)
    cv2.putText(
        output,
        "fixed pipe ROI",
        (rx + 8, max(25, ry - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 180, 0),
        2,
        cv2.LINE_AA,
    )
    if detection is None:
        cv2.putText(
            output,
            "BALL LOST",
            (50, 80),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.4,
            (0, 0, 255),
            3,
            cv2.LINE_AA,
        )
        return output

    px, py, pw, ph = detection.pipe_box
    cv2.rectangle(output, (px, py), (px + pw, py + ph), (0, 255, 255), 2)
    cx, cy = (round(v) for v in detection.center)
    cv2.circle(output, (cx, cy), round(detection.radius), (0, 0, 255), 3)
    cv2.drawMarker(
        output, (cx, cy), (255, 0, 255), cv2.MARKER_CROSS, 24, 2
    )
    label = (
        f"x={cx}px  pos={x_cm:+.2f}cm  smooth={smooth_cm:+.2f}cm  "
        f"conf={detection.confidence:.2f}  {detection.source}"
    )
    cv2.putText(
        output,
        label,
        (50, 80),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 0, 255),
        2,
        cv2.LINE_AA,
    )
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description="固定视角 PPR 水管镜面钢球检测")
    parser.add_argument("video", help="输入视频路径，摄像头可写 0")
    parser.add_argument("--roi", type=parse_roi, help="固定 ROI：x,y,w,h")
    parser.add_argument("--pipe-length-cm", type=float, default=25.0)
    parser.add_argument("--csv", dest="csv_path", help="逐帧位置 CSV 输出")
    parser.add_argument("--output-video", help="带标注的 MP4 输出")
    parser.add_argument("--show", action="store_true", help="实时显示，按 q 退出")
    parser.add_argument(
        "--validate",
        action="store_true",
        help="每 30 帧用独立圆检测交叉验证，并在结尾打印统计",
    )
    args = parser.parse_args()

    source: int | str = int(args.video) if args.video.isdigit() else args.video
    capture = cv2.VideoCapture(source)
    if not capture.isOpened():
        raise SystemExit(f"无法打开输入：{args.video}")

    frame_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if frame_width <= 0 or frame_height <= 0:
        capture.release()
        raise SystemExit(f"无法读取视频分辨率：{args.video}")
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not math.isfinite(fps) or fps <= 0:
        fps = 30.0
    roi = clamp_roi(
        args.roi or scaled_default_roi(frame_width, frame_height),
        frame_width,
        frame_height,
    )
    detector = SteelBallDetector(roi, args.pipe_length_cm)

    csv_file = None
    csv_writer = None
    if args.csv_path:
        csv_file = open(args.csv_path, "w", newline="", encoding="utf-8-sig")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            [
                "frame",
                "time_s",
                "detected",
                "x_px",
                "y_px",
                "radius_px",
                "x_norm",
                "x_cm",
                "x_smooth_cm",
                "confidence",
                "source",
            ]
        )

    video_writer = None
    if args.output_video:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        video_writer = cv2.VideoWriter(
            args.output_video, fourcc, fps, (frame_width, frame_height)
        )
        if not video_writer.isOpened():
            capture.release()
            if csv_file is not None:
                csv_file.close()
            raise SystemExit(f"无法创建输出视频：{args.output_video}")

    total = 0
    detected_count = 0
    current_gap = 0
    max_gap = 0
    confidences: list[float] = []
    y_norms: list[float] = []
    consecutive_jumps: list[float] = []
    last_detected_frame: Optional[int] = None
    last_detected_norm: Optional[float] = None
    cross_errors: list[float] = []
    cross_attempts = 0

    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break

            detection = detector.detect(frame)
            x_norm = x_cm = smooth_cm = None
            if detection is not None:
                detected_count += 1
                current_gap = 0
                x_norm, x_cm, smooth_cm = detector.position(detection)
                confidences.append(detection.confidence)
                y_norms.append(detection.pipe_y_norm)
                if (
                    last_detected_frame is not None
                    and last_detected_norm is not None
                    and total == last_detected_frame + 1
                ):
                    consecutive_jumps.append(abs(x_norm - last_detected_norm))
                last_detected_frame = total
                last_detected_norm = x_norm
                if args.validate and total % 30 == 0:
                    cross_attempts += 1
                    check = independent_hough(frame, detection.pipe_box)
                    if check is not None:
                        cross_errors.append(
                            math.hypot(
                                check[0] - detection.center[0],
                                check[1] - detection.center[1],
                            )
                        )
            else:
                current_gap += 1
                max_gap = max(max_gap, current_gap)

            if csv_writer is not None:
                if detection is None:
                    csv_writer.writerow(
                        [total, f"{total / fps:.6f}", 0, "", "", "", "", "", "", "", ""]
                    )
                else:
                    csv_writer.writerow(
                        [
                            total,
                            f"{total / fps:.6f}",
                            1,
                            f"{detection.center[0]:.3f}",
                            f"{detection.center[1]:.3f}",
                            f"{detection.radius:.3f}",
                            f"{x_norm:.7f}",
                            f"{x_cm:.4f}",
                            f"{smooth_cm:.4f}",
                            f"{detection.confidence:.4f}",
                            detection.source,
                        ]
                    )

            if video_writer is not None or args.show:
                view = annotate(frame, detector, detection, x_cm, smooth_cm)
                if video_writer is not None:
                    video_writer.write(view)
                if args.show:
                    cv2.imshow("steel ball detector", view)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
            total += 1
    finally:
        capture.release()
        if csv_file is not None:
            csv_file.close()
        if video_writer is not None:
            video_writer.release()
        if args.show:
            cv2.destroyAllWindows()

    rate = 100.0 * detected_count / max(total, 1)
    print(f"ROI: {roi}")
    print(f"frames: {total}, detected: {detected_count}, rate: {rate:.3f}%")
    print(f"longest lost run: {max_gap} frame(s)")
    if confidences:
        print(
            "confidence median/p05: "
            f"{np.median(confidences):.3f}/{np.percentile(confidences, 5):.3f}"
        )
        print(
            "ball vertical position in pipe, median/std: "
            f"{np.median(y_norms):.4f}/{np.std(y_norms):.4f}"
        )
    if consecutive_jumps:
        jumps = np.array(consecutive_jumps, dtype=np.float64)
        print(
            "frame-to-frame |dx| norm p95/max: "
            f"{np.percentile(jumps, 95):.5f}/{np.max(jumps):.5f}"
        )
    if args.validate:
        if cross_errors:
            print(
                f"independent Hough checks: {len(cross_errors)}/{cross_attempts}, "
                f"error median/p95: {np.median(cross_errors):.2f}/"
                f"{np.percentile(cross_errors, 95):.2f} px"
            )
        else:
            print(f"independent Hough checks: 0/{cross_attempts}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
