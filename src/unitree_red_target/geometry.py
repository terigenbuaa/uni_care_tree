from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .models import OrbitProgress, RobotPose


Vec2 = Tuple[float, float]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """将角度包到 [-pi, pi)。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rotate_world_to_body(vector: Vec2, yaw_rad: float) -> Vec2:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    # R(-yaw) * world_vector
    return (c * vector[0] + s * vector[1], -s * vector[0] + c * vector[1])


def rotate_body_to_world(vector: Vec2, yaw_rad: float) -> Vec2:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return (c * vector[0] - s * vector[1], s * vector[0] + c * vector[1])


def norm(vector: Vec2) -> float:
    return math.hypot(vector[0], vector[1])


def add(a: Vec2, b: Vec2) -> Vec2:
    return (a[0] + b[0], a[1] + b[1])


def scale(vector: Vec2, factor: float) -> Vec2:
    return (vector[0] * factor, vector[1] * factor)


def sub(a: Vec2, b: Vec2) -> Vec2:
    return (a[0] - b[0], a[1] - b[1])


def slew_limit(previous: float, target: float, max_delta: float) -> float:
    if max_delta <= 0.0:
        return target
    return previous + clamp(target - previous, -max_delta, max_delta)


@dataclass
class CommandSmoother:
    """限制速度变化，避免状态切换或检测噪声造成顿挫。"""

    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0

    def update(
        self,
        target_vx: float,
        target_vy: float,
        target_yaw_rate: float,
        dt: float,
        max_linear_accel: float,
        max_lateral_accel: float,
        max_yaw_accel: float,
    ) -> Tuple[float, float, float]:
        dt = max(0.0, float(dt))
        self.vx = slew_limit(self.vx, target_vx, max(0.0, max_linear_accel) * dt)
        self.vy = slew_limit(self.vy, target_vy, max(0.0, max_lateral_accel) * dt)
        self.yaw_rate = slew_limit(self.yaw_rate, target_yaw_rate, max(0.0, max_yaw_accel) * dt)
        return self.vx, self.vy, self.yaw_rate

    def reset(self) -> None:
        self.vx = self.vy = self.yaw_rate = 0.0


class OrbitProgressTracker:
    """用机器人相对冻结目标圆心的有向极角累计绕行进度。"""

    def __init__(self, direction: float = 1.0, min_radius_m: float = 0.1) -> None:
        self.direction = 1.0 if direction >= 0.0 else -1.0
        self.min_radius_m = max(0.01, float(min_radius_m))
        self._previous: Optional[Vec2] = None
        self._signed_angle = 0.0
        self._travelled = 0.0
        self._valid_updates = 0

    def reset(self, relative: Vec2) -> None:
        self._previous = relative if norm(relative) >= self.min_radius_m else None
        self._signed_angle = 0.0
        self._travelled = 0.0
        self._valid_updates = 0

    def update(self, relative: Vec2, max_angle_step_rad: float = math.radians(20.0)) -> bool:
        current_radius = norm(relative)
        if current_radius < self.min_radius_m or self._previous is None:
            if current_radius >= self.min_radius_m:
                self._previous = relative
            return False
        previous = self._previous
        previous_radius = norm(previous)
        if previous_radius < self.min_radius_m:
            self._previous = relative
            return False
        cross = previous[0] * relative[1] - previous[1] * relative[0]
        dot = previous[0] * relative[0] + previous[1] * relative[1]
        delta = math.atan2(cross, dot)
        if not math.isfinite(delta) or abs(delta) > max_angle_step_rad:
            # 跳变通常来自 odom 重置或丢帧，不能污染一圈进度。
            return False
        self._signed_angle += delta
        self._travelled += norm(sub(relative, previous))
        self._previous = relative
        self._valid_updates += 1
        return True

    @property
    def signed_angle_rad(self) -> float:
        return self._signed_angle

    @property
    def directional_angle_rad(self) -> float:
        return self.direction * self._signed_angle

    @property
    def travelled_m(self) -> float:
        return self._travelled

    def snapshot(self) -> OrbitProgress:
        return OrbitProgress(
            signed_angle_rad=self.signed_angle_rad,
            directional_angle_rad=self.directional_angle_rad,
            travelled_m=self.travelled_m,
            valid_updates=self._valid_updates,
        )


def relative_target_from_world(pose: RobotPose, target_world: Vec2) -> Vec2:
    return rotate_world_to_body((target_world[0] - pose.x_m, target_world[1] - pose.y_m), pose.yaw_rad)
