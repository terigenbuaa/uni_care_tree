from __future__ import annotations

import json
import logging
import math
import os
import subprocess
import sys
import threading
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .models import RangeReading


def ros2_subprocess_env() -> Dict[str, str]:
    """为 ROS 2 子进程构造环境，隔离同一进程内的 DDS 重复初始化。"""
    env = dict(os.environ)
    env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    return env


def check_ros2_subprocess(logger: logging.Logger) -> bool:
    command = [sys.executable, "-u", "-m", "unitree_red_target.lidar_worker", "--check-only"]
    try:
        result = subprocess.run(
            command,
            env=ros2_subprocess_env(),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=15.0,
        )
    except Exception as exc:
        logger.error("ROS 2 独立进程检查失败 | error=%s", exc)
        return False
    if result.returncode != 0:
        logger.error(
            "ROS 2 独立进程检查失败 | code=%d | stdout=%s | stderr=%s",
            result.returncode, result.stdout.strip(), result.stderr.strip(),
        )
        return False
    logger.info("ROS 2 独立进程检查通过 | detail=%s", result.stdout.strip())
    return True


class RangeEstimator:
    AXIS_INDEX = {"x": 0, "y": 1, "z": 2}

    def __init__(self, cfg: Dict[str, Any]) -> None:
        self.cfg = cfg
        self.forward_i = self.AXIS_INDEX[cfg["forward_axis"]]
        self.left_i = self.AXIS_INDEX[cfg["left_axis"]]
        self.up_i = self.AXIS_INDEX[cfg["up_axis"]]

    @staticmethod
    def _percentile(values: List[float], percentile: float) -> float:
        ordered = sorted(values)
        if len(ordered) == 1:
            return ordered[0]
        rank = (len(ordered) - 1) * percentile / 100.0
        low = int(math.floor(rank))
        high = int(math.ceil(rank))
        if low == high:
            return ordered[low]
        weight = rank - low
        return ordered[low] * (1.0 - weight) + ordered[high] * weight

    def estimate(self, points: Iterable[Sequence[float]], timestamp: float, frame_id: str) -> RangeReading:
        distances: List[float] = []
        seen = 0
        min_xyz = [float("inf")] * 3
        max_xyz = [float("-inf")] * 3
        for point in points:
            if len(point) < 3:
                continue
            xyz = [float(point[0]), float(point[1]), float(point[2])]
            if not all(math.isfinite(v) for v in xyz):
                continue
            seen += 1
            for i in range(3):
                min_xyz[i] = min(min_xyz[i], xyz[i])
                max_xyz[i] = max(max_xyz[i], xyz[i])
            forward = xyz[self.forward_i] * float(self.cfg["forward_sign"])
            left = xyz[self.left_i] * float(self.cfg["left_sign"])
            up = xyz[self.up_i] * float(self.cfg["up_sign"])
            if not float(self.cfg["min_forward_m"]) <= forward <= float(self.cfg["max_forward_m"]):
                continue
            if abs(left) > float(self.cfg["corridor_half_width_m"]):
                continue
            if not float(self.cfg["min_height_m"]) <= up <= float(self.cfg["max_height_m"]):
                continue
            distances.append(math.hypot(forward, left))

        stats = {
            "seen_points": float(seen),
            "x_min": min_xyz[0] if seen else float("nan"),
            "x_max": max_xyz[0] if seen else float("nan"),
            "y_min": min_xyz[1] if seen else float("nan"),
            "y_max": max_xyz[1] if seen else float("nan"),
            "z_min": min_xyz[2] if seen else float("nan"),
            "z_max": max_xyz[2] if seen else float("nan"),
        }
        if len(distances) < int(self.cfg["min_valid_points"]):
            return RangeReading(timestamp, False, None, len(distances), frame_id, stats)
        distance = self._percentile(distances, float(self.cfg["distance_percentile"]))
        return RangeReading(timestamp, True, distance, len(distances), frame_id, stats)


class Ros2LidarSource:
    def __init__(self, cfg: Dict[str, Any], logger: logging.Logger) -> None:
        self.cfg = cfg
        self.logger = logger
        self.estimator = RangeEstimator(cfg)
        self._latest: Optional[RangeReading] = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._stderr_thread: Optional[threading.Thread] = None
        self._process: Optional[subprocess.Popen] = None
        self._ready = threading.Event()
        self._error: Optional[str] = None
        self._message_count = 0

    def start(self) -> None:
        command = [
            sys.executable,
            "-u",
            "-m",
            "unitree_red_target.lidar_worker",
            "--config-json",
            json.dumps(self.cfg, ensure_ascii=True, separators=(",", ":")),
        ]
        self.logger.info("启动独立 ROS 2 雷达进程，隔离 CycloneDDS 版本")
        self._process = subprocess.Popen(
            command,
            env=ros2_subprocess_env(),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._thread = threading.Thread(target=self._read_stdout, name="lidar-ipc", daemon=True)
        self._stderr_thread = threading.Thread(target=self._read_stderr, name="lidar-log", daemon=True)
        self._thread.start()
        self._stderr_thread.start()

    def _read_stdout(self) -> None:
        try:
            assert self._process is not None and self._process.stdout is not None
            for line in self._process.stdout:
                if self._stop.is_set():
                    break
                try:
                    message = json.loads(line)
                except Exception as exc:
                    self.logger.warning("雷达进程输出无法解析 | error=%s | line=%s", exc, line.rstrip())
                    continue
                kind = message.get("type")
                if kind == "ready":
                    self.logger.info("ROS 2 雷达订阅已建立 | topic=%s | pid=%s", self.cfg["topic"], self._process.pid)
                elif kind == "reading":
                    reading = RangeReading(
                        float(message["timestamp"]),
                        bool(message["valid"]),
                        float(message["distance_m"]) if message.get("distance_m") is not None else None,
                        int(message["point_count"]),
                        str(message.get("frame_id", "")),
                        dict(message.get("stats", {})),
                    )
                    with self._lock:
                        self._latest = reading
                    self._message_count += 1
                    if self._message_count == 1:
                        self.logger.info(
                            "收到首帧雷达点云 | topic=%s | frame_id=%s | valid_points=%d | distance=%s | raw_ranges=%s",
                            self.cfg["topic"], reading.frame_id, reading.point_count,
                            "{:.3f}m".format(reading.distance_m) if reading.distance_m is not None else "无有效距离",
                            reading.stats,
                        )
                        self._ready.set()
                elif kind == "error":
                    self._error = "雷达子进程失败: {}".format(message.get("message", "未知错误"))
                    self.logger.error(self._error)
            code = self._process.poll()
            if not self._stop.is_set() and code not in (None, 0):
                self._error = "雷达子进程异常退出，code={}".format(code)
                self.logger.error(self._error)
        except Exception as exc:
            self._error = "雷达进程通信失败: {}".format(exc)
            self.logger.exception(self._error)

    def _read_stderr(self) -> None:
        assert self._process is not None and self._process.stderr is not None
        for line in self._process.stderr:
            if line.strip():
                self.logger.info("雷达子进程 | %s", line.rstrip())

    def latest(self) -> Optional[RangeReading]:
        with self._lock:
            return self._latest

    @property
    def error(self) -> Optional[str]:
        return self._error

    def stop(self) -> None:
        self._stop.set()
        if self._process is not None and self._process.poll() is None:
            self._process.terminate()
            try:
                self._process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.logger.warning("雷达子进程未及时退出，执行强制停止")
                self._process.kill()
                self._process.wait(timeout=2.0)
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._stderr_thread is not None:
            self._stderr_thread.join(timeout=2.0)
