import unittest

import numpy as np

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
