from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict, Optional, Tuple

from .geometry import OrbitProgressTracker, clamp, norm, relative_target_from_world, wrap_angle
from .models import Detection, RangeReading, RobotPose
from .target_lock import TargetLockManager


class SimpleOrbitPhase(str, Enum):
    WAIT_TARGET = "WAIT_TARGET"
    APPROACH = "APPROACH"
    ALIGN_TANGENT = "ALIGN_TANGENT"
    TURN_TO_TARGET = "TURN_TO_TARGET"
    ORBIT = "ORBIT"
    COMPLETE = "COMPLETE"


@dataclass(frozen=True)
class SimpleOrbitCommand:
    phase: SimpleOrbitPhase
    vx: float = 0.0
    wz: float = 0.0
    reason: str = ""


class SimpleOrbitController:
    """冻结目标坐标后，用前进速度和转向角速度完成一周绕行。"""

    def __init__(self, cfg: Dict[str, Any], logger: logging.Logger) -> None:
        self.cfg = cfg
        self.logger = logger
        self.phase = SimpleOrbitPhase.WAIT_TARGET
        self.direction = 1.0 if float(cfg.get("direction", 1.0)) >= 0.0 else -1.0
        lock_cfg = dict(cfg)
        # 简单方案只在开始时定位一次，锁定后不再让视觉测量移动圆心。
        lock_cfg["visual_update_alpha"] = 0.0
        self.target_lock = TargetLockManager(lock_cfg, logger)
        self.progress = OrbitProgressTracker(self.direction, min_radius_m=0.20)
        self._aligned_frames = 0
        self._recovery_count = 0
        self._last_details: Dict[str, Any] = {}

    @property
    def target_world(self) -> Optional[Tuple[float, float]]:
        return self.target_lock.target_world

    @property
    def progress_rad(self) -> float:
        return self.progress.directional_angle_rad

    @property
    def details(self) -> Dict[str, Any]:
        return dict(self._last_details)

    @property
    def recovery_count(self) -> int:
        return self._recovery_count

    def begin_obstacle_recovery(self) -> bool:
        """绕行被避障压停后，先原地朝向已冻结的目标圆心。"""
        if self.phase != SimpleOrbitPhase.ORBIT or self.target_world is None:
            return False
        self._recovery_count += 1
        self._aligned_frames = 0
        self._set_phase(
            SimpleOrbitPhase.TURN_TO_TARGET,
            "避障压停，转向已记住的目标后继续绕行",
        )
        return True

    def decide(
        self,
        now: float,
        detection: Optional[Detection],
        ranging: Optional[RangeReading],
        pose: Optional[RobotPose],
    ) -> SimpleOrbitCommand:
        if self.phase == SimpleOrbitPhase.COMPLETE:
            return self._command(0.0, 0.0, "已完成设定绕行角度")
        if pose is None or not pose.valid:
            return self._command(0.0, 0.0, "等待有效里程计位姿")

        if not self.target_lock.frozen:
            self.target_lock.observe(detection, ranging, pose, now)
            if not self.target_lock.frozen:
                self.phase = SimpleOrbitPhase.WAIT_TARGET
                return self._command(0.0, 0.0, "等待目标坐标稳定")
            self._set_phase(SimpleOrbitPhase.APPROACH, "目标坐标已冻结")

        target = self.target_lock.target_world
        if target is None:
            return self._command(0.0, 0.0, "目标坐标不可用")

        relative_body = relative_target_from_world(pose, target)
        center_distance = norm(relative_body)
        desired_radius = self._desired_radius()
        target_bearing = math.atan2(relative_body[1], relative_body[0])

        if self.phase == SimpleOrbitPhase.TURN_TO_TARGET:
            tolerance = float(self.cfg.get("recovery_target_tolerance_rad", 0.12))
            if abs(target_bearing) <= tolerance:
                self._aligned_frames += 1
                if self._aligned_frames >= int(self.cfg.get("recovery_align_frames", 3)):
                    self._set_phase(SimpleOrbitPhase.ORBIT, "已朝向目标，继续前进绕行")
                else:
                    return self._command(0.0, 0.0, "朝向目标稳定确认")
            else:
                self._aligned_frames = 0
                turn_rate = float(self.cfg.get("recovery_turn_rate_rps", 0.45))
                return self._command(
                    0.0,
                    math.copysign(turn_rate, target_bearing),
                    "避障恢复：原地转向已记住的目标",
                )

        if self.phase == SimpleOrbitPhase.APPROACH:
            if center_distance <= desired_radius + float(self.cfg.get("approach_tolerance_m", 0.07)):
                self._set_phase(SimpleOrbitPhase.ALIGN_TANGENT, "已到绕行半径")
                self._aligned_frames = 0
            else:
                vx = float(self.cfg.get("approach_speed_mps", 0.30))
                if abs(target_bearing) > float(self.cfg.get("approach_forward_bearing_rad", 0.50)):
                    vx = 0.0
                wz = clamp(
                    float(self.cfg.get("approach_yaw_gain", 1.2)) * target_bearing,
                    -float(self.cfg.get("max_yaw_rate_rps", 0.80)),
                    float(self.cfg.get("max_yaw_rate_rps", 0.80)),
                )
                return self._command(vx, wz, "固定速度接近冻结目标")

        radial_world = (pose.x_m - target[0], pose.y_m - target[1])
        tangent_yaw = math.atan2(radial_world[1], radial_world[0]) + self.direction * math.pi / 2.0

        if self.phase == SimpleOrbitPhase.ALIGN_TANGENT:
            error = wrap_angle(tangent_yaw - pose.yaw_rad)
            if abs(error) <= float(self.cfg.get("align_tolerance_rad", 0.10)):
                self._aligned_frames += 1
                if self._aligned_frames < int(self.cfg.get("align_frames", 3)):
                    return self._command(0.0, 0.0, "切向朝向稳定确认")
            else:
                self._aligned_frames = 0
            if self._aligned_frames >= int(self.cfg.get("align_frames", 3)):
                self.progress.reset(radial_world)
                self._set_phase(SimpleOrbitPhase.ORBIT, "切向朝向已对齐")
            else:
                align_rate = float(self.cfg.get("align_yaw_rate_rps", 0.45))
                return self._command(0.0, math.copysign(align_rate, error), "原地转到圆周切线方向")

        if self.phase == SimpleOrbitPhase.ORBIT:
            self.progress.update(
                radial_world,
                max_angle_step_rad=math.radians(float(self.cfg.get("max_progress_step_deg", 20.0))),
            )
            complete_angle = math.radians(float(self.cfg.get("complete_angle_deg", 350.0)))
            if self.progress.directional_angle_rad >= complete_angle:
                self._set_phase(SimpleOrbitPhase.COMPLETE, "里程计累计角度达到设定值")
                return self._command(0.0, 0.0, "绕行完成")

            orbit_speed = float(self.cfg.get("orbit_speed_mps", 0.35))
            radius_error = center_distance - desired_radius
            radial_angle = clamp(
                float(self.cfg.get("radius_heading_gain", 0.80)) * radius_error,
                -float(self.cfg.get("max_radius_heading_rad", 0.30)),
                float(self.cfg.get("max_radius_heading_rad", 0.30)),
            )
            desired_yaw = tangent_yaw + self.direction * radial_angle
            heading_error = wrap_angle(desired_yaw - pose.yaw_rad)
            feedforward = self.direction * orbit_speed / max(center_distance, 0.30)
            wz = clamp(
                feedforward + float(self.cfg.get("orbit_heading_gain", 1.0)) * heading_error,
                -float(self.cfg.get("max_yaw_rate_rps", 0.80)),
                float(self.cfg.get("max_yaw_rate_rps", 0.80)),
            )
            return self._command(orbit_speed, wz, "前进主导的里程计绕行")

        return self._command(0.0, 0.0, "状态等待")

    def _desired_radius(self) -> float:
        return (
            float(self.cfg.get("base_to_front_m", 0.35))
            + float(self.cfg.get("clearance_m", 0.60))
            + float(self.cfg.get("extinguisher_radius_m", 0.07))
        )

    def _command(self, vx: float, wz: float, reason: str) -> SimpleOrbitCommand:
        self._last_details = {
            "phase": self.phase.value,
            "target_world": self.target_lock.target_world,
            "progress_deg": math.degrees(self.progress.directional_angle_rad),
            "recovery_count": self._recovery_count,
            "vx": vx,
            "wz": wz,
            "reason": reason,
        }
        return SimpleOrbitCommand(self.phase, vx, wz, reason)

    def _set_phase(self, phase: SimpleOrbitPhase, reason: str) -> None:
        if phase != self.phase:
            self.logger.warning("简单绕行状态 | %s -> %s | reason=%s", self.phase.value, phase.value, reason)
            self.phase = phase


class FixedRateCommandSender:
    """独立于视觉循环，以固定频率重复发送最后一条速度命令。"""

    def __init__(self, motion: Any, rate_hz: float, logger: logging.Logger) -> None:
        self.motion = motion
        self.period_s = 1.0 / max(float(rate_hz), 1.0)
        self.logger = logger
        self._command = (0.0, 0.0)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._error: Optional[BaseException] = None
        self.sent_count = 0

    @property
    def error(self) -> Optional[BaseException]:
        return self._error

    def set_command(self, vx: float, wz: float) -> None:
        with self._lock:
            self._command = (float(vx), float(wz))

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._run, name="move-25hz", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        next_send = time.monotonic()
        try:
            while not self._stop.is_set():
                with self._lock:
                    vx, wz = self._command
                self.motion.move(vx, 0.0, wz)
                self.sent_count += 1
                next_send += self.period_s
                delay = next_send - time.monotonic()
                if delay > 0.0:
                    self._stop.wait(delay)
                else:
                    next_send = time.monotonic()
        except BaseException as exc:
            self._error = exc
            self.logger.exception("固定频率运动发送线程失败 | error=%s", exc)
        finally:
            self.motion.stop()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        else:
            self.motion.stop()
