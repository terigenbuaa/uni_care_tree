import sys
import struct
import time
import unittest
import math
import importlib.util
import logging
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from unitree_red_target.config import load_config
from unitree_red_target.controller import ApproachController
from unitree_red_target.lidar import RangeEstimator
from unitree_red_target.models import ControlState, Detection, RangeReading
from unitree_red_target.models import RobotPose
from unitree_red_target.geometry import CommandSmoother, OrbitProgressTracker
from unitree_red_target.orbit_controller import ExtinguisherOrbitController
from unitree_red_target.pointcloud import PointCloudFormatError, read_xyz_points


CV2_AVAILABLE = importlib.util.find_spec("cv2") is not None


class PointCloudParserTests(unittest.TestCase):
    @staticmethod
    def _message(points, big_endian=False):
        endian = ">" if big_endian else "<"
        data = b"".join(struct.pack(endian + "fffI", x, y, z, 0) for x, y, z in points)
        fields = [
            SimpleNamespace(name="x", offset=0, datatype=7),
            SimpleNamespace(name="y", offset=4, datatype=7),
            SimpleNamespace(name="z", offset=8, datatype=7),
        ]
        return SimpleNamespace(
            fields=fields,
            is_bigendian=big_endian,
            data=data,
            point_step=16,
            row_step=16 * len(points),
            width=len(points),
            height=1,
        )

    def test_little_endian_xyz(self):
        parsed = list(read_xyz_points(self._message([(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)])))
        self.assertEqual(parsed, [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)])

    def test_big_endian_xyz(self):
        parsed = list(read_xyz_points(self._message([(1.25, -2.0, 0.5)], big_endian=True)))
        self.assertEqual(parsed, [(1.25, -2.0, 0.5)])

    def test_non_finite_points_are_skipped(self):
        parsed = list(read_xyz_points(self._message([(float("nan"), 0.0, 0.0), (1.0, 0.0, 0.0)])))
        self.assertEqual(parsed, [(1.0, 0.0, 0.0)])


class RangeEstimatorTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(str(ROOT / "config" / "go2_red_target.json"))

    def test_front_corridor_percentile(self):
        estimator = RangeEstimator(self.cfg["lidar"])
        points = [(0.50, 0.00, 0.20)] * 10 + [(1.50, 0.10, 0.20)] * 10
        reading = estimator.estimate(points, 1.0, "test")
        self.assertTrue(reading.valid)
        self.assertAlmostEqual(reading.distance_m, 0.50, places=2)

    def test_side_points_are_rejected(self):
        estimator = RangeEstimator(self.cfg["lidar"])
        reading = estimator.estimate([(0.5, 1.0, 0.2)] * 20, 1.0, "test")
        self.assertFalse(reading.valid)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        cfg = load_config(str(ROOT / "config" / "go2_red_target.json"))
        self.full_config = cfg
        self.controller = ApproachController(cfg["control"])

    def test_first_trial_requires_explicit_override(self):
        safety = self.full_config["safety"]
        self.assertTrue(safety["motion_enabled_in_config"])
        self.assertFalse(safety["depth_distance_verified"])
        self.assertFalse(safety["camera_offset_measured"])
        self.assertTrue(safety["allow_uncalibrated_first_trial"])
        self.assertFalse(self.full_config["control"]["allow_yaw"])
        self.assertTrue(self.full_config["control"]["allow_lateral"])

    def test_missing_camera_stops(self):
        cmd = self.controller.decide(time.monotonic(), None, None)
        self.assertEqual(cmd.state, ControlState.WAITING_FOR_SENSORS)
        self.assertEqual(cmd.vx, 0.0)

    def test_approach_and_stop(self):
        now = time.monotonic()
        detection = Detection(now, True, True, center_error=0.02)
        far = RangeReading(now, True, 1.5, 20, "test")
        cmd = self.controller.decide(now, detection, far)
        self.assertEqual(cmd.state, ControlState.APPROACHING)
        self.assertGreater(cmd.vx, 0.0)

        close = RangeReading(now, True, 0.49, 20, "test")
        cmd = self.controller.decide(now, detection, close)
        self.assertEqual(cmd.state, ControlState.STOPPED)
        self.assertEqual(cmd.vx, 0.0)

    def test_large_heading_error_uses_lateral_motion_only(self):
        now = time.monotonic()
        detection = Detection(now, True, True, center_error=0.6)
        lidar = RangeReading(now, True, 2.0, 20, "test")
        cmd = self.controller.decide(now, detection, lidar)
        self.assertEqual(cmd.state, ControlState.ALIGNING)
        self.assertEqual(cmd.vx, 0.0)
        self.assertEqual(cmd.yaw_rate, 0.0)
        self.assertAlmostEqual(cmd.vy, -0.30, places=3)

    def test_moderate_left_error_is_accepted_for_coarse_approach(self):
        now = time.monotonic()
        detection = Detection(now, True, True, center_error=-0.14)
        depth = RangeReading(now, True, 2.0, 2000, "test")
        cmd = self.controller.decide(now, detection, depth)
        self.assertEqual(cmd.state, ControlState.APPROACHING)
        self.assertGreater(cmd.vx, 0.0)
        self.assertEqual(cmd.yaw_rate, 0.0)
        self.assertEqual(cmd.vy, 0.0)

    def test_single_missing_raw_detection_stops_immediately(self):
        now = time.monotonic()
        detection = Detection(now, True, False, center_error=0.0)
        lidar = RangeReading(now, True, 2.0, 20, "test")
        cmd = self.controller.decide(now, detection, lidar)
        self.assertEqual(cmd.state, ControlState.SEARCHING)
        self.assertEqual(cmd.vx, 0.0)


class OrbitGeometryTests(unittest.TestCase):
    def test_slew_limiter_changes_command_gradually(self):
        smoother = CommandSmoother()
        first = smoother.update(0.3, -0.2, 0.4, 0.1, 0.5, 0.5, 1.0)
        self.assertAlmostEqual(first[0], 0.05, places=6)
        self.assertAlmostEqual(first[1], -0.05, places=6)
        self.assertAlmostEqual(first[2], 0.1, places=6)

    def test_orbit_progress_rejects_large_angle_jump(self):
        tracker = OrbitProgressTracker(direction=1.0, min_radius_m=0.1)
        tracker.reset((1.0, 0.0))
        self.assertFalse(tracker.update((0.0, 1.0), max_angle_step_rad=0.5))
        self.assertAlmostEqual(tracker.directional_angle_rad, 0.0, places=6)
        self.assertTrue(tracker.update((0.98, 0.20), max_angle_step_rad=0.5))
        self.assertGreater(tracker.directional_angle_rad, 0.0)


class OrbitControllerTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(str(ROOT / "config" / "go2_red_target.json"))
        self.controller = ExtinguisherOrbitController(self.cfg, logging.getLogger("orbit-test"), motion_allowed=True)

    def _observation(self, timestamp, depth=1.50, forward=None, left=0.0):
        if forward is None:
            forward = depth
        detection = Detection(
            timestamp, True, True, center_error=0.0,
            target_forward_m=forward, target_left_m=left,
            bearing_rad=0.0,
        )
        return detection, RangeReading(timestamp, True, depth, 200, "d435i")

    def test_lock_then_approach(self):
        pose = RobotPose(0.0, 0.0, 0.0, 0.0)
        for index in range(8):
            now = 10.0 + index * 0.05
            detection, depth = self._observation(now)
            command = self.controller.decide(now, detection, depth, pose)
        self.assertTrue(self.controller.target_lock.frozen)
        self.assertEqual(command.state, ControlState.APPROACHING)
        self.assertGreater(command.vx, 0.0)

    def test_approach_enters_orbit_without_stop_command(self):
        pose = RobotPose(0.0, 0.0, 0.0, 0.0)
        for index in range(8):
            now = 20.0 + index * 0.05
            detection, depth = self._observation(now)
            self.controller.decide(now, detection, depth, pose)
        # Move close enough that front_gap = 0.60 m.
        now = 21.0
        detection, depth = self._observation(now, depth=0.70, forward=0.70)
        command = self.controller.decide(now, detection, depth, RobotPose(0.80, 0.0, 0.0, 0.0))
        self.assertIn(command.state, (ControlState.ORBIT_ENTRY, ControlState.ORBIT_VISIBLE))
        # Entry is ramped; it must not create a hard StopMove-equivalent command.
        self.assertGreaterEqual(command.vx, 0.0)

    def test_short_visual_loss_keeps_predicted_command(self):
        pose = RobotPose(0.0, 0.0, 0.0, 0.0)
        for index in range(8):
            now = 30.0 + index * 0.05
            detection, depth = self._observation(now)
            self.controller.decide(now, detection, depth, pose)
        now = 31.0
        detection, depth = self._observation(now, depth=0.70, forward=0.70)
        self.controller.decide(now, detection, depth, RobotPose(0.80, 0.0, 0.0, 0.0))
        self.controller.decide(32.0, None, None, RobotPose(0.80, 0.02, 0.0, 0.0))
        self.assertIn(self.controller.state, (ControlState.ORBIT_ENTRY, ControlState.ORBIT_PREDICTED, ControlState.ORBIT_VISIBLE))

    def test_hard_posture_limit_requests_safe_stop(self):
        pose = RobotPose(0.0, 0.0, 0.0, 0.0, roll_rad=math.radians(30.0))
        now = 40.0
        detection, depth = self._observation(now)
        command = self.controller.decide(now, detection, depth, pose)
        self.assertEqual(command.state, ControlState.SAFE_STOP)
        self.assertEqual(command.vx, 0.0)


@unittest.skipUnless(CV2_AVAILABLE, "OpenCV is only available on the robot runtime")
class DepthDetectorTests(unittest.TestCase):
    def test_red_target_depth_uses_pixels_inside_contour(self):
        import numpy as np
        from unitree_red_target.detector import RedTargetDetector

        cfg = load_config(str(ROOT / "config" / "go2_red_target.json"))
        detector = RedTargetDetector(cfg["detector"], cfg["depth"], logging.getLogger("test"))
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[120:420, 270:370] = (0, 0, 255)
        depth = np.full((480, 640), 4.0, dtype=np.float32)
        depth[120:420, 270:370] = 1.20

        reading = None
        for frame_id in range(cfg["depth"]["min_stable_frames"]):
            detection, reading, _ = detector.process(image, depth, 1.0 + frame_id * 0.05)

        self.assertTrue(detection.found)
        self.assertIsNotNone(reading)
        self.assertTrue(reading.valid)
        self.assertAlmostEqual(reading.distance_m, 1.20, places=2)
        self.assertGreaterEqual(reading.point_count, cfg["depth"]["min_valid_pixels"])

    def test_single_missed_frame_keeps_confirmed_target(self):
        import numpy as np
        from unitree_red_target.detector import RedTargetDetector

        cfg = load_config(str(ROOT / "config" / "go2_red_target.json"))
        detector = RedTargetDetector(cfg["detector"], cfg["depth"], logging.getLogger("test"))
        target = np.zeros((480, 640, 3), dtype=np.uint8)
        target[120:420, 270:370] = (0, 0, 255)
        blank = np.zeros_like(target)
        depth = np.full((480, 640), 1.20, dtype=np.float32)

        for frame_id in range(cfg["detector"]["confirm_frames"]):
            detection, _, _ = detector.process(target, depth, float(frame_id + 1))
        self.assertTrue(detection.found)

        detection, _, _ = detector.process(blank, depth, 4.0)
        self.assertTrue(detection.found)
        self.assertFalse(detection.raw_found)


if __name__ == "__main__":
    unittest.main()
