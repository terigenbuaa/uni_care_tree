import math
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from unitree_red_target.motion_probe import _instant_avoidance_reason, _remote_values, _summary


class MotionProbeTests(unittest.TestCase):
    def test_remote_bytes_are_decoded(self):
        import struct

        data = bytearray(40)
        data[2] = 0x01
        data[4:8] = struct.pack("<f", 0.5)
        result = _remote_values(data)
        self.assertEqual(result["remote_status"], "ACTIVE")
        self.assertEqual(result["remote_buttons_hex"], "0x0001")
        self.assertAlmostEqual(result["remote_lx"], 0.5)

    def test_summary_uses_motion_window(self):
        rows = []
        for index in range(20):
            rows.append({
                "elapsed_s": float(index),
                "actual_vx": 0.3,
                "actual_vy": 0.0,
                "actual_speed_xy": 0.3,
                "actual_wz": 0.3,
                "position_x": 0.3 * index,
                "position_y": 0.0,
                "soc_percent": 80,
                "voltage_v": 29.0,
                "current_a": -2.0,
                "remote_status": "IDLE",
                "remote_buttons_hex": "0x0000",
                "remote_lx": 0.0,
                "remote_ly": 0.0,
                "remote_rx": 0.0,
                "remote_ry": 0.0,
                "avoidance_suspected": False,
                "avoidance_reason": "",
                "sport_error_code": 0,
            })
        result = _summary(rows, "direct", 0.3, 0.0, 0.3, 15.0, 375, True)
        self.assertTrue(result["avoidance_enabled"])
        self.assertAlmostEqual(result["actual_vx_mean_mps"], 0.3)
        self.assertAlmostEqual(result["actual_wz_mean_rps"], 0.3)
        self.assertTrue(math.isfinite(result["displacement_m"]))

    def test_speed_suppression_with_range_is_flagged(self):
        reason = _instant_avoidance_reason(0.3, 0.3, {
            "actual_speed_xy": 0.01,
            "actual_wz": 0.0,
            "obstacle_min_positive_m": 0.45,
        })
        self.assertEqual(reason, "actual_speed_suppressed_with_obstacle_range")

    def test_normal_motion_is_not_flagged(self):
        reason = _instant_avoidance_reason(0.3, 0.3, {
            "actual_speed_xy": 0.25,
            "actual_wz": 0.3,
            "obstacle_min_positive_m": 0.45,
        })
        self.assertIsNone(reason)


if __name__ == "__main__":
    unittest.main()
