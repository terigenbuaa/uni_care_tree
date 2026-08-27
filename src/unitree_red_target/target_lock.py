from __future__ import annotations

import math
import time
from collections import deque
from typing import Deque, Dict, Optional, Tuple

from .geometry import norm, rotate_body_to_world
from .models import Detection, RangeReading, RobotPose, TargetWorldMeasurement


Vec2 = Tuple[float, float]


class TargetLockManager:
    """把视觉测得的静态目标转换到 odom，并在运动期间维护一个稳定目标点。"""

    def __init__(self, cfg: Dict[str, object], logger) -> None:
        self.cfg = cfg
        self.logger = logger
        self.lock_min_frames = max(1, int(cfg.get("lock_min_frames", 8)))
        self.max_std_m = float(cfg.get("max_position_std_m", 0.08))
        self.max_jump_m = float(cfg.get("max_candidate_jump_m", 0.30))
        self.reacquire_gate_m = float(cfg.get("reacquire_position_gate_m", 0.50))
        self.update_alpha = float(cfg.get("visual_update_alpha", 0.08))
        self.camera_to_base_x_m = float(cfg.get("camera_to_base_x_m", 0.0))
        self.camera_to_base_y_m = float(cfg.get("camera_to_base_y_m", 0.0))
        self.target_radius_m = float(cfg.get("extinguisher_radius_m", 0.0))
        self._candidates: Deque[Vec2] = deque(maxlen=max(self.lock_min_frames, 30))
        self._target_world: Optional[Vec2] = None
        self._frozen = False
        self._last_visible_at: Optional[float] = None
        self._last_measurement: Optional[TargetWorldMeasurement] = None

    def reset(self) -> None:
        self._candidates.clear()
        self._target_world = None
        self._frozen = False
        self._last_visible_at = None
        self._last_measurement = None

    @property
    def frozen(self) -> bool:
        return self._frozen and self._target_world is not None

    @property
    def target_world(self) -> Optional[Vec2]:
        return self._target_world

    @property
    def last_visible_at(self) -> Optional[float]:
        return self._last_visible_at

    @property
    def last_measurement(self) -> Optional[TargetWorldMeasurement]:
        return self._last_measurement

    def visible_age(self, now: Optional[float] = None) -> float:
        if self._last_visible_at is None:
            return float("inf")
        return max(0.0, (time.monotonic() if now is None else now) - self._last_visible_at)

    def observe(
        self,
        detection: Optional[Detection],
        ranging: Optional[RangeReading],
        pose: Optional[RobotPose],
        now: float,
    ) -> Optional[TargetWorldMeasurement]:
        if pose is None or not pose.valid or detection is None or not detection.found:
            return None
        if ranging is None or not ranging.valid or ranging.distance_m is None:
            return None
        body_target = self._body_target(detection, ranging)
        if body_target is None:
            return None
        world = self._body_to_world(pose, body_target)
        measurement = TargetWorldMeasurement(now, world[0], world[1], True)
        self._last_measurement = measurement
        self._last_visible_at = now
        if not self._frozen:
            if self._candidates and norm((world[0] - self._candidates[-1][0], world[1] - self._candidates[-1][1])) > self.max_jump_m:
                self.logger.info("目标候选跳变，清空本轮锁定样本 | jump=%.3fm", norm((world[0] - self._candidates[-1][0], world[1] - self._candidates[-1][1])))
                self._candidates.clear()
            self._candidates.append(world)
            candidate = self._robust_center()
            if len(self._candidates) >= self.lock_min_frames and candidate is not None and self._spread(candidate) <= self.max_std_m:
                self._target_world = candidate
                self._frozen = True
                self.logger.info(
                    "目标 odom 圆心已锁定 | x=%.3f | y=%.3f | samples=%d | spread=%.3fm",
                    candidate[0], candidate[1], len(self._candidates), self._spread(candidate),
                )
        elif self._target_world is not None:
            residual = norm((world[0] - self._target_world[0], world[1] - self._target_world[1]))
            if residual <= self.reacquire_gate_m:
                alpha = max(0.0, min(1.0, self.update_alpha))
                self._target_world = (
                    (1.0 - alpha) * self._target_world[0] + alpha * world[0],
                    (1.0 - alpha) * self._target_world[1] + alpha * world[1],
                )
        return measurement

    def _body_target(self, detection: Detection, ranging: RangeReading) -> Optional[Vec2]:
        distance = float(ranging.distance_m or 0.0)
        if not math.isfinite(distance) or distance <= 0.0:
            return None
        forward = detection.target_forward_m
        left = detection.target_left_m
        if forward is None or left is None:
            bearing = float(detection.bearing_rad if detection.bearing_rad is not None else detection.center_error * 0.6)
            forward = distance * math.cos(bearing)
            left = distance * math.sin(bearing)
        length = math.hypot(float(forward), float(left))
        if length <= 1e-6:
            return None
        # 深度落在可见表面；加一个可选的圆柱半径近似目标中心。
        center_forward = float(forward) + self.target_radius_m * float(forward) / length
        center_left = float(left) + self.target_radius_m * float(left) / length
        return (center_forward + self.camera_to_base_x_m, center_left + self.camera_to_base_y_m)

    @staticmethod
    def _body_to_world(pose: RobotPose, body_target: Vec2) -> Vec2:
        rotated = rotate_body_to_world(body_target, pose.yaw_rad)
        return (pose.x_m + rotated[0], pose.y_m + rotated[1])

    def _robust_center(self) -> Optional[Vec2]:
        if not self._candidates:
            return None
        xs = sorted(p[0] for p in self._candidates)
        ys = sorted(p[1] for p in self._candidates)
        mid = len(xs) // 2
        if len(xs) % 2:
            return (xs[mid], ys[mid])
        return ((xs[mid - 1] + xs[mid]) / 2.0, (ys[mid - 1] + ys[mid]) / 2.0)

    def _spread(self, center: Vec2) -> float:
        if not self._candidates:
            return float("inf")
        return max(norm((p[0] - center[0], p[1] - center[1])) for p in self._candidates)

