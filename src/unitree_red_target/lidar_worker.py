from __future__ import annotations

import argparse
import json
import signal
import sys
import time
import traceback
from typing import Any, Dict

from .lidar import RangeEstimator
from .pointcloud import read_xyz_points


def emit(message: Dict[str, Any]) -> None:
    print(json.dumps(message, ensure_ascii=True, separators=(",", ":")), flush=True)


def check_only() -> int:
    import rclpy  # type: ignore
    from sensor_msgs.msg import PointCloud2  # noqa: F401  # type: ignore

    rclpy.init(args=None)
    node = rclpy.create_node("go2_red_target_lidar_check")
    node.destroy_node()
    rclpy.shutdown()
    emit({"type": "check", "success": True, "detail": "rclpy node created"})
    return 0


def run(cfg: Dict[str, Any]) -> int:
    import rclpy  # type: ignore
    from rclpy.qos import qos_profile_sensor_data  # type: ignore
    from sensor_msgs.msg import PointCloud2  # type: ignore

    stop = False

    def request_stop(_signum: int, _frame: Any) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    estimator = RangeEstimator(cfg)
    rclpy.init(args=None)
    node = rclpy.create_node("go2_red_target_lidar")

    def callback(msg: Any) -> None:
        reading = estimator.estimate(read_xyz_points(msg), time.monotonic(), msg.header.frame_id)
        emit({
            "type": "reading",
            "timestamp": reading.timestamp,
            "valid": reading.valid,
            "distance_m": reading.distance_m,
            "point_count": reading.point_count,
            "frame_id": reading.frame_id,
            "stats": reading.stats,
        })

    node.create_subscription(PointCloud2, cfg["topic"], callback, qos_profile_sensor_data)
    emit({"type": "ready", "topic": cfg["topic"]})
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--config-json")
    args = parser.parse_args()
    try:
        if args.check_only:
            return check_only()
        if not args.config_json:
            raise ValueError("缺少 --config-json")
        return run(json.loads(args.config_json))
    except Exception as exc:
        emit({"type": "error", "message": str(exc)})
        traceback.print_exc(file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
