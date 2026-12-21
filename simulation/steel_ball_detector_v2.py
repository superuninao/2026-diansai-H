#!/usr/bin/env python3
"""V2 fixed-ROI steel-ball detector for the PPR pipe in problem H.

The camera and pipe are fixed, so the ROI itself is the pipe coordinate system.
No per-frame pipe segmentation or dynamic pipe box is used.  The mirror ball is
found from colour neutrality, shape and temporal continuity, with a circle
fallback for difficult reflections.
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
# A tighter fixed pipe ROI measured from gangqiu_test_video.mp4.
# On the final fixed installation it should be adjusted once so its left/right
# borders correspond to the two physical ends of the 25 cm pipe.
DEFAULT_ROI = (50, 410, 1840, 270)  # x, y, width, height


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
    def _colour_candidates(
        pipe_bgr: np.ndarray, expected_x: Optional[float]
    ) -> list[tuple[float, tuple[float, float], float, float]]:
        """Return (score, center, radius, circularity) candidates."""
        height, width = pipe_bgr.shape[:2]
        expected_diameter = 0.032 * width
        hsv = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2HSV)
        b, g, r = cv2.split(pipe_bgr)
        excess_green = g.astype(np.int16) - np.maximum(b, r).astype(np.int16)

        # Mirror reflections change V strongly, but are generally achromatic.
        candidate_mask = ((hsv[:, :, 1] < 120) & (excess_green < 45)).astype(np.uint8) * 255

        # Exclude areas outside the trough and the end fixtures.
        candidate_mask[: round(0.18 * height), :] = 0
        candidate_mask[round(0.82 * height) :, :] = 0
        candidate_mask[:, : round(0.025 * width)] = 0
        candidate_mask[:, round(0.975 * width) :] = 0

        open_size = max(5, round(expected_diameter * 0.15))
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
            if (
                area < 0.20 * expected_diameter * expected_diameter
                or area > 1.50 * expected_diameter * expected_diameter
            ):
                continue
            diameter = max(w, h)
            aspect = w / max(h, 1)
            if not (
                0.55 * expected_diameter <= diameter <= 1.55 * expected_diameter
                and 0.55 <= aspect <= 1.65
                and 0.18 <= (y + 0.5 * h) / height <= 0.82
            ):
                continue

            perimeter = cv2.arcLength(contour, True)
            circularity = 4.0 * math.pi * area / max(perimeter * perimeter, 1.0)
            (cx, cy), radius = cv2.minEnclosingCircle(contour)

            aspect_score = math.exp(-2.8 * abs(math.log(max(aspect, 1e-3))))
            size_score = math.exp(
                -2.5 * abs(math.log(max(diameter / expected_diameter, 1e-3)))
            )
            circle_score = max(0.0, min(1.0, circularity / 0.80))
            vertical_score = math.exp(-3.0 * abs(cy / height - 0.50))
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
    def _dark_circle_candidates(
        pipe_bgr: np.ndarray, expected_x: Optional[float]
    ) -> list[tuple[float, tuple[float, float], float, float]]:
        """Candidates for a steel ball on a white pipe.

        The ball has a dark circular silhouette with a specular centre, while
        its immediate surroundings are the bright, low-saturation pipe.
        """
        height, width = pipe_bgr.shape[:2]
        expected_diameter = 0.040 * width
        hsv = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2HSV)
        gray = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2GRAY)

        dark = cv2.inRange(gray, 0, 165)
        dark[: round(0.10 * height), :] = 0
        dark[round(0.90 * height) :, :] = 0
        dark[:, : round(0.10 * width)] = 0
        dark[:, round(0.96 * width) :] = 0
        close_size = max(3, round(0.22 * expected_diameter))
        if close_size % 2 == 0:
            close_size += 1
        dark = cv2.morphologyEx(
            dark,
            cv2.MORPH_CLOSE,
            cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (close_size, close_size)
            ),
        )

        contours, _ = cv2.findContours(
            dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            diameter = max(w, h)
            aspect = w / max(h, 1)
            if not (
                0.14 * expected_diameter * expected_diameter
                <= area
                <= 1.60 * expected_diameter * expected_diameter
                and 0.55 * expected_diameter
                <= diameter
                <= 1.65 * expected_diameter
                and 0.55 <= aspect <= 1.60
            ):
                continue

            perimeter = cv2.arcLength(contour, True)
            circularity = 4.0 * math.pi * area / max(perimeter * perimeter, 1.0)
            (cx, cy), radius = cv2.minEnclosingCircle(contour)

            r_outer = 2.30 * radius
            x0 = max(0, int(math.floor(cx - r_outer)))
            x1 = min(width, int(math.ceil(cx + r_outer)) + 1)
            y0 = max(0, int(math.floor(cy - r_outer)))
            y1 = min(height, int(math.ceil(cy + r_outer)) + 1)
            yy, xx = np.ogrid[y0:y1, x0:x1]
            dist_sq = (xx - cx) ** 2 + (yy - cy) ** 2
            r_in = max(2.0, 0.80 * radius)
            inner = dist_sq <= (r_in * r_in)
            annulus = (dist_sq >= (1.30 * radius) ** 2) & (dist_sq <= r_outer * r_outer)
            if not np.any(inner) or np.count_nonzero(annulus) < 20:
                continue

            hsv_patch = hsv[y0:y1, x0:x1]
            gray_patch = gray[y0:y1, x0:x1]
            white_fraction = float(
                np.mean(
                    (hsv_patch[:, :, 1][annulus] < 80)
                    & (hsv_patch[:, :, 2][annulus] > 145)
                )
            )
            dark_fraction = float(np.mean(gray_patch[inner] < 185))
            contrast = float(
                np.mean(gray_patch[annulus]) - np.mean(gray_patch[inner])
            )
            if white_fraction < 0.42 or dark_fraction < 0.22:
                continue

            aspect_score = math.exp(-2.8 * abs(math.log(max(aspect, 1e-3))))
            size_score = math.exp(
                -2.5 * abs(math.log(max(diameter / expected_diameter, 1e-3)))
            )
            circle_score = max(0.0, min(1.0, circularity / 0.75))
            white_score = max(0.0, min(1.0, white_fraction / 0.85))
            contrast_score = max(0.0, min(1.0, contrast / 80.0))
            temporal_score = (
                1.0
                if expected_x is None
                else math.exp(-6.0 * abs(cx / width - expected_x))
            )
            score = (
                0.23 * circle_score
                + 0.20 * aspect_score
                + 0.19 * size_score
                + 0.20 * white_score
                + 0.12 * contrast_score
                + 0.06 * temporal_score
            )
            candidates.append((score, (cx, cy), radius, circularity))
        return candidates

    @staticmethod
    def _hough_fallback(
        pipe_bgr: np.ndarray, expected_x: Optional[float]
    ) -> Optional[tuple[tuple[float, float], float, float]]:
        height, width = pipe_bgr.shape[:2]
        expected_radius = 0.016 * width
        gray = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (7, 7), 1.5)
        min_r = max(4, round(0.55 * expected_radius))
        max_r = max(min_r + 2, round(1.55 * expected_radius))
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
            vertical_score = math.exp(-3.0 * abs(cy / height - 0.50))
            size_score = math.exp(
                -2.5 * abs(math.log(max(radius / expected_radius, 1e-3)))
            )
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
        pipe_bgr = frame[roi_y : roi_y + roi_h, roi_x : roi_x + roi_w]
        expected_x = self.last_x_norm if self.missed_frames < 8 else None
        roi_hsv = cv2.cvtColor(pipe_bgr, cv2.COLOR_BGR2HSV)
        green_fraction = float(
            np.mean(
                (roi_hsv[:, :, 0] >= 30)
                & (roi_hsv[:, :, 0] <= 100)
                & (roi_hsv[:, :, 1] >= 55)
                & (roi_hsv[:, :, 2] >= 35)
            )
        )
        if green_fraction >= 0.20:
            candidates = self._colour_candidates(pipe_bgr, expected_x)
            candidate_source = "color_shape"
        else:
            white_mask = (
                (roi_hsv[:, :, 1] < 80) & (roi_hsv[:, :, 2] > 145)
            )
            white_row_coverage = float(
                np.max(np.mean(white_mask, axis=1))
            )
            # A fixed ROI is valid only while the white pipe still crosses it
            # horizontally.  This rejects cable loops after the pipe is lifted
            # or rotated out of the configured ROI.
            if white_row_coverage < 0.55:
                self.missed_frames += 1
                return None
            candidates = self._dark_circle_candidates(pipe_bgr, expected_x)
            candidate_source = "dark_shape"

        if candidates:
            # A physical ball cannot traverse 2.5 cm in one 60 fps frame.  The
            # gate rejects circular chassis/fixture reflections without adding
            # output lag; it expands briefly if detections were missed.
            gate = 0.045 + 0.02 * min(self.missed_frames, 3)
            plausible = [
                item
                for item in candidates
                if expected_x is None or abs(item[1][0] / roi_w - expected_x) <= gate
            ]
            score, center, radius, _ = max(
                plausible or candidates, key=lambda item: item[0]
            )
            is_plausible = (
                expected_x is None or abs(center[0] / roi_w - expected_x) <= gate
            )
            if score >= 0.46 and is_plausible:
                local_center = center
                confidence = max(0.0, min(0.99, score))
                source = candidate_source
            else:
                local_center = None
        else:
            local_center = None

        if local_center is None:
            # Hough is a re-acquisition aid, not an independent detector.
            # Without a recent track it would lock onto screws or PCB circles
            # when no ball is present.
            if expected_x is None:
                self.missed_frames += 1
                return None
            fallback = self._hough_fallback(pipe_bgr, expected_x)
            if fallback is None:
                self.missed_frames += 1
                return None
            local_center, radius, confidence = fallback
            if confidence < 0.50:
                self.missed_frames += 1
                return None
            gate = 0.045 + 0.02 * min(self.missed_frames, 3)
            if (
                expected_x is not None
                and abs(local_center[0] / roi_w - expected_x) > gate
            ):
                self.missed_frames += 1
                return None
            source = "hough"

        cx_local, cy_local = local_center
        cx = roi_x + cx_local
        cy = roi_y + cy_local
        x_norm = max(0.0, min(1.0, cx_local / max(roi_w - 1, 1)))

        # Light smoothing removes single-pixel jitter while keeping control lag low.
        if self.smooth_x_norm is None or self.missed_frames >= 8:
            self.smooth_x_norm = x_norm
        else:
            self.smooth_x_norm = 0.65 * x_norm + 0.35 * self.smooth_x_norm
        self.last_x_norm = x_norm
        self.missed_frames = 0

        return Detection(
            center=(cx, cy),
            radius=radius,
            confidence=confidence,
            source=source,
            pipe_box=(roi_x, roi_y, roi_w, roi_h),
            pipe_y_norm=cy_local / max(roi_h - 1, 1),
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
    frame: np.ndarray,
    pipe_box: tuple[int, int, int, int],
    expected_center: Optional[tuple[float, float]] = None,
) -> Optional[tuple[float, float]]:
    """Independent circle estimate used only for sampled validation."""
    x, y, w, h = pipe_box
    expected_radius = 0.016 * w
    crop = frame[y : y + h, x : x + w]
    gray = cv2.GaussianBlur(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), (7, 7), 1.5)
    min_r = max(4, round(0.55 * expected_radius))
    max_r = max(min_r + 2, round(1.55 * expected_radius))
    circles = cv2.HoughCircles(
        gray,
        cv2.HOUGH_GRADIENT,
        1.2,
        minDist=max(12, round(2.2 * expected_radius)),
        param1=100,
        param2=16 if expected_radius < 15 else 25,
        minRadius=min_r,
        maxRadius=max_r,
    )
    if circles is None:
        return None
    if expected_center is None:
        cx, cy, _ = min(circles[0], key=lambda c: abs(c[1] / h - 0.50))
    else:
        local_expected = (expected_center[0] - x, expected_center[1] - y)
        cx, cy, _ = min(
            circles[0],
            key=lambda c: math.hypot(
                float(c[0]) - local_expected[0],
                float(c[1]) - local_expected[1],
            ),
        )
        if math.hypot(cx - local_expected[0], cy - local_expected[1]) > max(
            8.0, 1.5 * expected_radius
        ):
            return None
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
    cv2.rectangle(output, (rx, ry), (rx + rw, ry + rh), (255, 120, 0), 2)
    cv2.putText(
        output,
        "fixed pipe ROI",
        (rx + 8, max(25, ry - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 120, 0),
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
                    check = independent_hough(
                        frame, detection.pipe_box, detection.center
                    )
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
        print(
            "frame-to-frame |dx| norm p95/max: "
            f"{np.percentile(consecutive_jumps, 95):.5f}/"
            f"{np.max(consecutive_jumps):.5f}"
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
