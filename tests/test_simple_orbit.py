import logging
import math
import sys
import threading
import time
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from unitree_red_target.models import Detection, RangeReading, RobotPose
from unitree_red_target.simple_orbit import (
    FixedRateCommandSender,
    SimpleOrbitController,
    SimpleOrbitPhase,
)


def simple_config():
    return {
        "direction": 1.0,
        "clearance_m": 0.60,
        "base_to_front_m": 0.35,
        "extinguisher_radius_m": 0.07,
        "camera_to_base_x_m": 0.25,
        "camera_to_base_y_m": 0.0,
        "lock_min_frames": 3,
        "max_position_std_m": 0.05,
        "max_candidate_jump_m": 0.30,
        "reacquire_position_gate_m": 0.50,
        "approach_speed_mps": 0.30,
        "approach_tolerance_m": 0.07,
        "approach_forward_bearing_rad": 0.50,
        "approach_yaw_gain": 1.20,
        "align_yaw_rate_rps": 0.45,
        "align_tolerance_rad": 0.10,
        "align_frames": 3,
        "orbit_speed_mps": 0.35,
        "orbit_heading_gain": 1.0,
        "radius_heading_gain": 0.8,
        "max_radius_heading_rad": 0.30,
        "max_yaw_rate_rps": 0.80,
        "recovery_turn_rate_rps": 0.45,
        "recovery_target_tolerance_rad": 0.12,
        "recovery_align_frames": 3,
        "complete_angle_deg": 350.0,
        "max_progress_step_deg": 20.0,
    }


class SimpleOrbitControllerTests(unittest.TestCase):
    def setUp(self):
        self.controller = SimpleOrbitController(simple_config(), logging.getLogger("simple-orbit-test"))
        self.start_pose = RobotPose(0.0, 0.0, 0.0, 0.0)

    @staticmethod
    def observation(now):
        detection = Detection(
            now,
            True,
            True,
            target_forward_m=1.0,
            target_left_m=0.0,
            bearing_rad=0.0,
        )
        return detection, RangeReading(now, True, 1.0, 500, "d435i")

    def lock_target(self):
        command = None
        for index in range(3):
            now = 1.0 + index * 0.05
            detection, reading = self.observation(now)
            command = self.controller.decide(now, detection, reading, self.start_pose)
        return command

    def test_lock_then_approach_at_fixed_speed(self):
        command = self.lock_target()
        self.assertTrue(self.controller.target_lock.frozen)
        self.assertEqual(command.phase, SimpleOrbitPhase.APPROACH)
        self.assertAlmostEqual(command.vx, 0.30)

    def test_orbit_does_not_require_visible_target(self):
        self.lock_target()
        # 冻结圆心为 (1.32, 0)，移动到期望半径 1.02 m 的西侧。
        close_pose = RobotPose(2.0, 0.30, 0.0, 0.0)
        command = self.controller.decide(2.0, None, None, close_pose)
        self.assertEqual(command.phase, SimpleOrbitPhase.ALIGN_TANGENT)

        aligned_pose = RobotPose(2.1, 0.30, 0.0, -math.pi / 2.0)
        for index in range(3):
            command = self.controller.decide(2.1 + index * 0.05, None, None, aligned_pose)
        self.assertEqual(command.phase, SimpleOrbitPhase.ORBIT)
        self.assertAlmostEqual(command.vx, 0.35)

    def test_odom_progress_completes_one_coarse_circle_without_vision(self):
        self.lock_target()
        target_x, target_y = self.controller.target_world
        radius = 1.02
        start_angle = math.pi
        start_pose = RobotPose(2.0, target_x - radius, target_y, -math.pi / 2.0)
        self.controller.decide(2.0, None, None, start_pose)
        for index in range(3):
            self.controller.decide(2.1 + index * 0.05, None, None, start_pose)

        command = None
        for degrees in range(5, 360, 5):
            angle = start_angle + math.radians(degrees)
            pose = RobotPose(
                3.0 + degrees / 100.0,
                target_x + radius * math.cos(angle),
                target_y + radius * math.sin(angle),
                angle + math.pi / 2.0,
            )
            command = self.controller.decide(3.0 + degrees / 100.0, None, None, pose)
            if command.phase == SimpleOrbitPhase.COMPLETE:
                break

        self.assertIsNotNone(command)
        self.assertEqual(command.phase, SimpleOrbitPhase.COMPLETE)
        self.assertEqual(command.vx, 0.0)
        self.assertGreaterEqual(math.degrees(self.controller.progress_rad), 350.0)

    def test_missing_pose_holds_zero(self):
        command = self.controller.decide(1.0, None, None, None)
        self.assertEqual(command.phase, SimpleOrbitPhase.WAIT_TARGET)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))

    def test_obstacle_recovery_turns_to_frozen_target_then_resumes_orbit(self):
        self.lock_target()
        target_x, target_y = self.controller.target_world
        radius = 1.02
        orbit_pose = RobotPose(2.0, target_x - radius, target_y, -math.pi / 2.0)
        self.controller.decide(2.0, None, None, orbit_pose)
        for index in range(3):
            self.controller.decide(2.1 + index * 0.05, None, None, orbit_pose)
        self.assertEqual(self.controller.phase, SimpleOrbitPhase.ORBIT)

        self.assertTrue(self.controller.begin_obstacle_recovery())
        self.assertEqual(self.controller.recovery_count, 1)
        turn = self.controller.decide(3.0, None, None, orbit_pose)
        self.assertEqual(turn.phase, SimpleOrbitPhase.TURN_TO_TARGET)
        self.assertEqual(turn.vx, 0.0)
        self.assertGreater(turn.wz, 0.0)

        facing_target = RobotPose(3.1, target_x - radius, target_y, 0.0)
        for index in range(3):
            resumed = self.controller.decide(3.1 + index * 0.05, None, None, facing_target)
        self.assertEqual(resumed.phase, SimpleOrbitPhase.ORBIT)
        self.assertAlmostEqual(resumed.vx, 0.35)


class FakeMotion:
    def __init__(self):
        self.calls = []
        self.lock = threading.Lock()

    def move(self, vx, vy, wz):
        with self.lock:
            self.calls.append((vx, vy, wz))

    def stop(self):
        self.move(0.0, 0.0, 0.0)


class FixedRateCommandSenderTests(unittest.TestCase):
    def test_repeats_last_command_and_stops_with_zero(self):
        motion = FakeMotion()
        sender = FixedRateCommandSender(motion, 50.0, logging.getLogger("sender-test"))
        sender.set_command(0.35, 0.40)
        sender.start()
        time.sleep(0.09)
        sender.stop()

        self.assertGreaterEqual(sender.sent_count, 3)
        self.assertIn((0.35, 0.0, 0.40), motion.calls[:-1])
        self.assertEqual(motion.calls[-1], (0.0, 0.0, 0.0))
        self.assertIsNone(sender.error)


if __name__ == "__main__":
    unittest.main()
