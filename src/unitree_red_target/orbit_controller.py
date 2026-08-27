from __future__ import annotations

import logging
import math
import time
from typing import Any, Dict, Optional, Tuple

from .geometry import CommandSmoother, OrbitProgressTracker, clamp, norm, relative_target_from_world, rotate_world_to_body, wrap_angle
from .models import ControlState, Detection, MotionCommand, RangeReading, RobotPose
from .target_lock import TargetLockManager


Vec2 = Tuple[float, float]


class ExtinguisherOrbitController:
    """方案1：松弛安全环带 + 视觉/odom 融合的接近与绕行控制器。"""

    def __init__(self, cfg: Dict[str, Any], logger: logging.Logger, motion_allowed: bool = True) -> None:
        self.cfg = cfg
        self.control = cfg["control"]
        self.orbit = cfg.get("orbit", {})
        self.safety = cfg.get("safety", {})
        self.logger = logger
        self.motion_allowed = motion_allowed
        lock_cfg = dict(self.orbit)
        lock_cfg.setdefault("extinguisher_radius_m", float(self.orbit.get("extinguisher_radius_m", 0.0)))
        self.target_lock = TargetLockManager(lock_cfg, logger)
        direction = float(self.orbit.get("direction", -1.0))
        self.orbit_direction = 1.0 if direction >= 0.0 else -1.0
        self.progress = OrbitProgressTracker(self.orbit_direction, min_radius_m=float(self.orbit.get("distance_epsilon_m", 0.10)))
        self.smoother = CommandSmoother()
        self.state = ControlState.WAITING_FOR_SENSORS
        self.stop_latched = False
        self._last_decide_at: Optional[float] = None
        self._entry_started_at: Optional[float] = None
        self._orbit_started_at: Optional[float] = None
        self._last_visible = False
        self._progress_center: Optional[Vec2] = None
        self._last_details: Dict[str, Any] = {}

    @property
    def details(self) -> Dict[str, Any]:
        return dict(self._last_details)

    @property
    def target_world(self) -> Optional[Vec2]:
        return self.target_lock.target_world

    @property
    def orbit_progress_rad(self) -> float:
        return self.progress.directional_angle_rad

    def reset(self) -> None:
        self.target_lock.reset()
        self.progress.reset((0.0, 0.0))
        self.smoother.reset()
        self.state = ControlState.WAITING_FOR_SENSORS
        self.stop_latched = False
        self._last_decide_at = None
        self._entry_started_at = None
        self._orbit_started_at = None
        self._progress_center = None

    def decide(
        self,
        now: float,
        detection: Optional[Detection],
        ranging: Optional[RangeReading],
        pose: Optional[RobotPose],
    ) -> MotionCommand:
        # 首次循环也按一个控制周期计算，避免程序刚启动就把速度从 0
        # 突然跳到目标值。
        nominal_dt = 1.0 / max(float(self.cfg.get("app", {}).get("control_rate_hz", 15.0)), 1.0)
        dt = nominal_dt if self._last_decide_at is None else clamp(now - self._last_decide_at, 0.0, 0.25)
        self._last_decide_at = now
        camera_age = float("inf") if detection is None else max(0.0, now - detection.timestamp)
        depth_age = float("inf") if ranging is None else max(0.0, now - ranging.timestamp)
        visible = bool(
            detection is not None
            and detection.found
            and ranging is not None
            and ranging.valid
            and ranging.distance_m is not None
            and camera_age <= float(self.control.get("camera_stale_timeout_s", 0.8))
            and depth_age <= float(self.control.get("depth_stale_timeout_s", 0.4))
        )
        self.target_lock.observe(detection if visible else None, ranging if visible else None, pose, now)
        front_gap = self._front_gap(ranging)
        bearing = self._bearing(detection)
        raw_vx, raw_vy, raw_yaw = 0.0, 0.0, 0.0
        reason = "等待传感器"

        if self.stop_latched or self.state in (ControlState.COMPLETE, ControlState.STOPPED):
            self.stop_latched = True
            self._set_state(ControlState.COMPLETE, "任务已完成，平滑停车")
            return self._command(now, dt, 0.0, 0.0, 0.0, reason="任务完成", gap=front_gap)

        if pose is not None and not pose.valid:
            self._set_state(ControlState.SAFE_STOP, "Go2 位姿数据过期")
            return self._command(now, dt, 0.0, 0.0, 0.0, reason="位姿过期，安全停车", gap=front_gap)

        # 姿态异常时先降速，超过硬阈值直接交给上层 StopMove。这样即使
        # 视觉仍然正常，也不会因为目标锁定而继续高速横移或转弯。
        posture_scale = self._posture_scale(pose)
        if posture_scale <= 0.0:
            self._set_state(ControlState.SAFE_STOP, "机身姿态超过硬阈值")
            return self._command(now, dt, 0.0, 0.0, 0.0, reason="机身姿态异常，安全停车", gap=front_gap)

        if self.state in (ControlState.WAITING_FOR_SENSORS, ControlState.SEARCHING):
            if visible and self.target_lock.frozen:
                self._set_state(ControlState.APPROACHING, "目标已锁定，开始接近")
            elif visible:
                self._set_state(ControlState.WAITING_FOR_SENSORS, "目标已看到，正在积累锁定样本")
            else:
                self._set_state(ControlState.SEARCHING, "搜索红色灭火器")
                if self.motion_allowed and pose is not None:
                    raw_yaw = float(self.orbit.get("search_yaw_rate_rps", 0.22))
                reason = "未看到目标，低速扫描"

        if self.state == ControlState.APPROACHING:
            if visible and front_gap is not None:
                nominal = float(self.orbit.get("nominal_clearance_m", self.control.get("stop_distance_front_m", 0.60)))
                tolerance = float(self.orbit.get("approach_tolerance_m", 0.08))
                entry_bearing = float(self.orbit.get("entry_bearing_tolerance_rad", 0.22))
                if (
                    self.target_lock.frozen
                    and front_gap <= nominal + tolerance
                    and abs(bearing) <= entry_bearing
                ):
                    self._begin_orbit_entry(now, pose)
                    raw_vx, raw_vy, raw_yaw = self._orbit_command(pose, front_gap, now, 0.0)
                    reason = "达到绕行入口，平滑进入环绕"
                else:
                    raw_vx, raw_vy, raw_yaw = self._approach_command(front_gap, bearing, detection)
                    reason = "目标已锁定，连续接近"
            elif self.target_lock.frozen and pose is not None:
                raw_vx, raw_vy, raw_yaw = self._predicted_approach_command(pose, now)
                reason = "视觉暂时丢失，使用目标坐标预测接近"
            else:
                reason = "目标深度无效，等待恢复"

        if self.state == ControlState.ORBIT_ENTRY:
            if pose is None or not self.target_lock.frozen:
                self._set_state(ControlState.SAFE_STOP, "绕行入口缺少目标或位姿")
                return self._command(now, dt, 0.0, 0.0, 0.0, reason="绕行入口数据不足", gap=front_gap)
            elapsed = now - float(self._entry_started_at or now)
            ramp_s = max(0.2, float(self.orbit.get("entry_ramp_s", 1.0)))
            ramp = clamp(elapsed / ramp_s, 0.0, 1.0)
            raw_vx, raw_vy, raw_yaw = self._orbit_command(pose, front_gap, now, ramp)
            reason = "绕行速度平滑提升"
            if elapsed >= ramp_s:
                self._set_state(ControlState.ORBIT_VISIBLE if visible else ControlState.ORBIT_PREDICTED, "进入连续环绕")
                self._orbit_started_at = now

        if self.state in (ControlState.ORBIT_VISIBLE, ControlState.ORBIT_PREDICTED, ControlState.REACQUIRE_BLEND, ControlState.REACQUIRE_SLOW):
            if pose is None or not self.target_lock.frozen:
                self._set_state(ControlState.SAFE_STOP, "绕行缺少稳定目标或位姿")
                return self._command(now, dt, 0.0, 0.0, 0.0, reason="绕行数据不足，安全停车", gap=front_gap)
            lost_age = self.target_lock.visible_age(now)
            full_blind = float(self.orbit.get("full_speed_blind_s", 1.0))
            reduced_blind = float(self.orbit.get("reduced_speed_blind_s", 3.0))
            final_blind = float(self.orbit.get("final_blind_stop_s", 5.0))
            if visible:
                self._set_state(ControlState.ORBIT_VISIBLE, "视觉锁定环绕")
                speed_scale = 1.0
            elif lost_age <= full_blind:
                self._set_state(ControlState.ORBIT_PREDICTED, "短时丢失，里程计预测继续")
                speed_scale = 1.0
            elif lost_age <= reduced_blind:
                self._set_state(ControlState.ORBIT_PREDICTED, "丢失时间增加，降低环绕速度")
                speed_scale = float(self.orbit.get("predicted_speed_scale", 0.78))
            elif lost_age <= final_blind:
                self._set_state(ControlState.REACQUIRE_SLOW, "目标持续不可见，减速重捕获")
                speed_scale = float(self.orbit.get("reacquire_speed_scale", 0.35))
            else:
                self._set_state(ControlState.SAFE_STOP, "目标丢失超过允许时间")
                return self._command(now, dt, 0.0, 0.0, 0.0, reason="目标长期丢失，安全停车", gap=front_gap)
            raw_vx, raw_vy, raw_yaw = self._orbit_command(pose, front_gap, now, speed_scale)
            reason = "视觉环绕" if visible else "里程计预测环绕"
            self._update_progress(pose, now)
            if self._orbit_complete(now):
                self.stop_latched = True
                self._set_state(ControlState.COMPLETE, "累计有向角达到一周")
                raw_vx, raw_vy, raw_yaw = 0.0, 0.0, 0.0
                reason = "已完成一周，平滑停车"

        self._last_visible = visible
        self._last_details = {
            "visible": visible,
            "lost_age_s": self.target_lock.visible_age(now),
            "front_gap_m": front_gap,
            "bearing_rad": bearing,
            "state": self.state.value,
            "progress_rad": self.progress.directional_angle_rad,
            "travelled_m": self.progress.travelled_m,
            "target_world": self.target_lock.target_world,
            "raw_command": (raw_vx, raw_vy, raw_yaw),
        }
        return self._command(
            now, dt, raw_vx * posture_scale, raw_vy * posture_scale,
            raw_yaw * posture_scale, reason=reason, gap=front_gap,
        )

    def _posture_scale(self, pose: Optional[RobotPose]) -> float:
        """根据 roll/pitch 进行软降速；越过硬阈值返回 0。"""
        if pose is None:
            return 1.0
        warn_deg = float(self.safety.get("posture_warn_deg", 12.0))
        hard_deg = float(self.safety.get("posture_hard_deg", 25.0))
        if hard_deg <= 0.0:
            return 1.0
        warn = math.radians(max(0.0, warn_deg))
        hard = math.radians(max(warn_deg, hard_deg))
        magnitude = max(abs(float(pose.roll_rad)), abs(float(pose.pitch_rad)))
        if magnitude >= hard:
            return 0.0
        if magnitude <= warn:
            return 1.0
        return clamp((hard - magnitude) / max(hard - warn, 1e-6), 0.15, 1.0)

    def _approach_command(self, front_gap: float, bearing: float, detection: Optional[Detection]) -> Tuple[float, float, float]:
        nominal = float(self.orbit.get("nominal_clearance_m", self.control.get("stop_distance_front_m", 0.60)))
        distance_error = max(0.0, front_gap - nominal)
        max_forward = float(self.orbit.get("max_approach_speed_mps", 0.30))
        vx = clamp(float(self.orbit.get("approach_distance_gain", 0.50)) * distance_error, 0.0, max_forward)
        center_error = float(detection.center_error if detection is not None else 0.0)
        lateral_gain = float(self.orbit.get("approach_lateral_gain_mps", 0.45))
        max_lateral = float(self.orbit.get("max_approach_lateral_mps", 0.18))
        vy = clamp(float(self.control.get("lateral_sign", -1.0)) * lateral_gain * center_error, -max_lateral, max_lateral)
        scale = clamp(1.0 - abs(bearing) / max(float(self.orbit.get("approach_bearing_slow_rad", 0.65)), 1e-3), 0.25, 1.0)
        return vx * scale, vy, 0.0

    def _predicted_approach_command(self, pose: RobotPose, now: float) -> Tuple[float, float, float]:
        target = self.target_lock.target_world
        if target is None:
            return 0.0, 0.0, 0.0
        relative = relative_target_from_world(pose, target)
        distance = norm(relative)
        bearing = math.atan2(relative[1], relative[0])
        front_gap = distance - float(self.orbit.get("base_to_front_m", 0.35))
        vx = clamp(float(self.orbit.get("approach_distance_gain", 0.50)) * max(0.0, front_gap - float(self.orbit.get("nominal_clearance_m", 0.60))), 0.0, float(self.orbit.get("max_approach_speed_mps", 0.30)))
        vy = clamp(0.45 * relative[1], -float(self.orbit.get("max_approach_lateral_mps", 0.18)), float(self.orbit.get("max_approach_lateral_mps", 0.18)))
        speed_scale = 0.55 if self.target_lock.visible_age(now) > float(self.orbit.get("full_speed_blind_s", 1.0)) else 0.8
        return vx * speed_scale, vy * speed_scale, clamp(0.8 * bearing, -0.25, 0.25)

    def _begin_orbit_entry(self, now: float, pose: Optional[RobotPose]) -> None:
        if pose is None or not self.target_lock.frozen:
            return
        relative = (pose.x_m - self.target_lock.target_world[0], pose.y_m - self.target_lock.target_world[1])  # type: ignore[index]
        self.progress.reset(relative)
        self._progress_center = self.target_lock.target_world
        self._entry_started_at = now
        self._orbit_started_at = now
        self._set_state(ControlState.ORBIT_ENTRY, "达到绕行入口，开始平滑提速")

    def _orbit_command(self, pose: RobotPose, front_gap: Optional[float], now: float, speed_scale: float) -> Tuple[float, float, float]:
        target = self.target_lock.target_world
        if target is None:
            return 0.0, 0.0, 0.0
        relative = (pose.x_m - target[0], pose.y_m - target[1])
        radius = max(norm(relative), float(self.orbit.get("distance_epsilon_m", 0.10)))
        radial_hat = (relative[0] / radius, relative[1] / radius)
        tangent_hat = (self.orbit_direction * -radial_hat[1], self.orbit_direction * radial_hat[0])
        nominal_clearance = float(self.orbit.get("nominal_clearance_m", 0.60))
        base_front = float(self.orbit.get("base_to_front_m", 0.35))
        target_radius = float(self.orbit.get("extinguisher_radius_m", 0.07))
        preferred_min = base_front + float(self.orbit.get("preferred_clearance_min_m", 0.50)) + target_radius
        preferred_max = base_front + float(self.orbit.get("preferred_clearance_max_m", 0.80)) + target_radius
        hard_min = base_front + float(self.orbit.get("hard_min_clearance_m", 0.45)) + target_radius
        if front_gap is not None and math.isfinite(front_gap):
            distance_metric = front_gap + base_front + target_radius
        else:
            distance_metric = radius
        boundary_gain = float(self.orbit.get("boundary_gain", 0.60))
        if distance_metric < hard_min:
            radial_speed = min(float(self.orbit.get("max_radial_speed_mps", 0.14)), boundary_gain * (hard_min - distance_metric) + 0.05)
        elif distance_metric < preferred_min:
            radial_speed = min(float(self.orbit.get("max_radial_speed_mps", 0.14)), boundary_gain * (preferred_min - distance_metric))
        elif distance_metric > preferred_max:
            radial_speed = -min(float(self.orbit.get("max_radial_speed_mps", 0.14)), boundary_gain * (distance_metric - preferred_max))
        else:
            radial_speed = 0.0
        tangent_speed = float(self.orbit.get("orbit_speed_mps", 0.16)) * clamp(speed_scale, 0.0, 1.0)
        max_tangent = float(self.orbit.get("max_orbit_speed_mps", 0.22))
        tangent_speed = min(tangent_speed, max_tangent)
        world_velocity = (
            radial_speed * radial_hat[0] + tangent_speed * tangent_hat[0],
            radial_speed * radial_hat[1] + tangent_speed * tangent_hat[1],
        )
        body_velocity = rotate_world_to_body(world_velocity, pose.yaw_rad)
        target_yaw = math.atan2(target[1] - pose.y_m, target[0] - pose.x_m)
        heading_error = wrap_angle(target_yaw - pose.yaw_rad)
        yaw_feedforward = self.orbit_direction * tangent_speed / radius
        yaw_rate = yaw_feedforward + float(self.orbit.get("yaw_gain", 1.4)) * heading_error
        yaw_rate = clamp(yaw_rate, -float(self.orbit.get("max_yaw_rate_rps", 0.42)), float(self.orbit.get("max_yaw_rate_rps", 0.42)))
        return body_velocity[0], body_velocity[1], yaw_rate

    def _update_progress(self, pose: RobotPose, now: float) -> None:
        center = self._progress_center or self.target_lock.target_world
        if center is None:
            return
        relative = (pose.x_m - center[0], pose.y_m - center[1])
        self.progress.update(relative, math.radians(float(self.orbit.get("max_angle_step_deg", 25.0))))

    def _orbit_complete(self, now: float) -> bool:
        min_time = float(self.orbit.get("min_orbit_time_s", 3.0))
        min_travel = float(self.orbit.get("min_orbit_travel_m", 0.50))
        margin = math.radians(float(self.orbit.get("angle_margin_deg", 3.0)))
        started = float(self._orbit_started_at or now)
        return (
            self.progress.directional_angle_rad >= 2.0 * math.pi + margin
            and now - started >= min_time
            and self.progress.travelled_m >= min_travel
        )

    def _front_gap(self, ranging: Optional[RangeReading]) -> Optional[float]:
        if ranging is None or not ranging.valid or ranging.distance_m is None:
            return None
        return float(ranging.distance_m) - float(self.control.get("camera_to_robot_front_m", 0.0))

    @staticmethod
    def _bearing(detection: Optional[Detection]) -> float:
        if detection is None:
            return 0.0
        if detection.bearing_rad is not None and math.isfinite(detection.bearing_rad):
            return float(detection.bearing_rad)
        return float(detection.center_error) * 0.60

    def _command(self, now: float, dt: float, vx: float, vy: float, yaw: float, reason: str, gap: Optional[float]) -> MotionCommand:
        vx_s, vy_s, yaw_s = self.smoother.update(
            vx, vy, yaw, dt,
            float(self.orbit.get("max_linear_accel_mps2", 0.50)),
            float(self.orbit.get("max_lateral_accel_mps2", 0.45)),
            float(self.orbit.get("max_yaw_accel_rps2", 1.00)),
        )
        self._last_details.update({"smooth_command": (vx_s, vy_s, yaw_s)})
        return MotionCommand(self.state, vx_s, vy_s, yaw_s, reason, gap)

    def _set_state(self, state: ControlState, reason: str) -> None:
        if state != self.state:
            self.logger.info("环绕状态切换 | %s -> %s | reason=%s", self.state.value, state.value, reason)
        self.state = state
