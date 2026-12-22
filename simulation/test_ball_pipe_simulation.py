import unittest

import cv2
import numpy as np

import steel_ball_detector_v2 as det_v2

try:
    from ball_pipe_simulation import (
        CameraConfig,
        ControlConfig,
        SimState,
        SyntheticCamera,
        VisionSensor,
        run_limit_guard_stress,
        run_simulation,
    )
    _HAS_SIM = True
except ImportError:
    _HAS_SIM = False


class SteelBallDetectorV2Tests(unittest.TestCase):
    """针对仓库内现存 steel_ball_detector_v2.py 的离线真实视觉单测。"""

    @staticmethod
    def _make_green_pipe_bgr(ball_x_cm, roi=(40, 120, 560, 96), pipe_length_cm=25.0):
        frame = np.full((360, 640, 3), (35, 35, 35), dtype=np.uint8)
        rx, ry, rw, rh = roi
        # 绿色哑光剖槽 PPR 水管（BGR 通道 G 明显高于 B/R）
        frame[ry : ry + rh, rx : rx + rw] = (42, 138, 36)
        # 管壁细长反光条干扰（检验长宽比与圆形度过滤）
        cv2.rectangle(
            frame,
            (rx + 60, ry + 12),
            (rx + 260, ry + 16),
            (225, 225, 225),
            -1,
        )
        if ball_x_cm is not None:
            x_norm = 0.5 + ball_x_cm / pipe_length_cm
            bx = int(round(rx + x_norm * (rw - 1)))
            by = ry + rh // 2
            radius = max(5, int(round(0.016 * rw)))
            cv2.circle(frame, (bx, by), radius, (125, 125, 125), -1)
            cv2.circle(frame, (bx, by), radius, (35, 35, 35), 1)
            cv2.circle(frame, (bx - 2, by - 2), max(2, radius // 3), (242, 242, 242), -1)
        return frame

    def test_roi_helpers(self) -> None:
        self.assertEqual(det_v2.parse_roi("10, 20, 300, 80"), (10, 20, 300, 80))
        self.assertEqual(det_v2.clamp_roi((-5, 10, 999, 50), 640, 360), (0, 10, 640, 50))
        scaled = det_v2.scaled_default_roi(640, 360)
        self.assertEqual(len(scaled), 4)
        self.assertGreater(scaled[2], 500)

    def test_green_pipe_ball_tracking(self) -> None:
        roi = (40, 120, 560, 96)
        detector = det_v2.SteelBallDetector(roi=roi, pipe_length_cm=25.0)
        xs_cm = np.linspace(-8.5, 8.5, 35)
        errors_cm = []
        detected = 0
        for true_cm in xs_cm:
            frame = self._make_green_pipe_bgr(float(true_cm), roi=roi)
            det = detector.detect(frame)
            if det is not None:
                detected += 1
                _, x_cm, _ = detector.position(det)
                errors_cm.append(abs(x_cm - float(true_cm)))
        self.assertGreaterEqual(detected / len(xs_cm), 0.95)
        self.assertLess(max(errors_cm), 0.35)

    def test_empty_green_pipe_no_false_positive(self) -> None:
        roi = (40, 120, 560, 96)
        detector = det_v2.SteelBallDetector(roi=roi, pipe_length_cm=25.0)
        empty = self._make_green_pipe_bgr(None, roi=roi)
        self.assertIsNone(detector.detect(empty))


@unittest.skipUnless(_HAS_SIM, "ball_pipe_simulation.py driver is not bundled in this archive")
class VisionTests(unittest.TestCase):
    def test_synthetic_mirror_ball_detection(self) -> None:
        camera_config = CameraConfig()
        camera = SyntheticCamera(camera_config, seed=101)
        vision = VisionSensor(camera_config)
        errors_cm = []
        detected = 0

        # Smooth trajectory exercises different reflections without violating
        # the detector's physical temporal gate.
        for index in range(180):
            time_s = index / camera_config.fps
            x_m = 0.105 * np.sin(2.0 * np.pi * index / 180.0)
            state = SimState(x_m=float(x_m), v_m_s=0.0)
            frame = camera.render(state, time_s)
            measurement, _ = vision.measure(frame)
            if measurement.detected and measurement.x_m is not None:
                detected += 1
                errors_cm.append(100.0 * abs(measurement.x_m - x_m))

        self.assertGreaterEqual(detected / 180.0, 0.99)
        self.assertLess(float(np.percentile(errors_cm, 95)), 0.10)


@unittest.skipUnless(_HAS_SIM, "ball_pipe_simulation.py driver is not bundled in this archive")
class ControlTests(unittest.TestCase):
    def test_cascaded_control_and_angle_limit(self) -> None:
        _, metrics = run_simulation(
            ControlConfig(),
            output_dir=None,
            use_cv=False,
            write_video=False,
            seed=21,
        )
        self.assertTrue(metrics["angle_limit_respected"])
        self.assertLess(metrics["max_abs_theta_deg"], 6.0)
        self.assertLess(metrics["center_to_right_to_left_total_s"], 5.0)
        self.assertLess(metrics["disturbance_recovery_s"], 2.0)
        for segment in metrics["segments"]:
            self.assertIsNotNone(segment["settling_time_s"], segment["name"])
            self.assertLess(abs(segment["final_error_cm"]), 1.0, segment["name"])

    def test_software_angle_limit_under_stuck_ball(self) -> None:
        metrics = run_limit_guard_stress()
        self.assertTrue(metrics["limit_activated"])
        self.assertTrue(metrics["guard_passed"])


if __name__ == "__main__":
    unittest.main()
