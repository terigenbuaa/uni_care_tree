from __future__ import annotations

from typing import Any, Dict, Optional

from .models import ControlState, Detection, MotionCommand, RangeReading


class ApproachController:
    def __init__(self, cfg: Dict[str, Any]) -> None:
        self.cfg = cfg
        self.state = ControlState.BOOT
        self.stop_latched = False

    def decide(
        self,
        now: float,
        detection: Optional[Detection],
        ranging: Optional[RangeReading],
    ) -> MotionCommand:
        if detection is None:
            return self._stop(ControlState.WAITING_FOR_SENSORS, "尚未收到相机检测结果")
        camera_age = now - detection.timestamp
        if camera_age > float(self.cfg["camera_stale_timeout_s"]):
            return self._stop(ControlState.SAFE_STOP, "相机数据过期 {:.3f}s".format(camera_age))
        if not detection.found or not detection.raw_found:
            return self._stop(ControlState.SEARCHING, "当前图像未确认红色目标")
        if ranging is None:
            return self._stop(ControlState.WAITING_FOR_SENSORS, "尚未收到目标深度")
        depth_age = now - ranging.timestamp
        if depth_age > float(self.cfg["depth_stale_timeout_s"]):
            return self._stop(ControlState.SAFE_STOP, "深度数据过期 {:.3f}s".format(depth_age))
        if not ranging.valid or ranging.distance_m is None:
            return self._stop(ControlState.SAFE_STOP, "红色目标区域有效深度不足或不稳定")

        front_gap = ranging.distance_m - float(self.cfg["camera_to_robot_front_m"])
        stop_distance = float(self.cfg["stop_distance_front_m"])
        if self.stop_latched or front_gap <= stop_distance:
            self.stop_latched = True
            return self._stop(ControlState.STOPPED, "达到停车距离", front_gap)

        error = detection.center_error
        allow_yaw = bool(self.cfg.get("allow_yaw", False))
        allow_lateral = bool(self.cfg.get("allow_lateral", False))
        align_deadband = float(self.cfg["align_deadband"])
        if abs(error) > align_deadband and allow_lateral:
            lateral = (
                float(self.cfg["lateral_sign"])
                * float(self.cfg["lateral_gain_mps_per_error"])
                * error
            )
            min_lateral = float(self.cfg["min_lateral_speed_mps"])
            max_lateral = float(self.cfg["max_lateral_speed_mps"])
            lateral = max(-max_lateral, min(max_lateral, lateral))
            if abs(lateral) < min_lateral:
                lateral = min_lateral if lateral > 0.0 else -min_lateral
            return self._command(
                ControlState.ALIGNING,
                0.0,
                0.0,
                "目标未居中；仅横向平移对准",
                front_gap,
                vy=lateral,
            )
        if not allow_yaw and abs(error) > align_deadband:
            return self._command(
                ControlState.ALIGNING, 0.0, 0.0,
                "目标未充分居中；横移未启用",
                front_gap,
            )

        yaw = float(self.cfg["yaw_sign"]) * float(self.cfg["yaw_gain"]) * error
        max_yaw = float(self.cfg["max_yaw_rate"])
        yaw = max(-max_yaw, min(max_yaw, yaw))
        if abs(error) <= align_deadband:
            yaw = 0.0

        if abs(error) > float(self.cfg["forward_block_error"]):
            if not allow_yaw:
                yaw = 0.0
                return self._command(ControlState.ALIGNING, 0.0, 0.0, "目标未居中；直行测试模式等待人工对准", front_gap)
            return self._command(ControlState.ALIGNING, 0.0, yaw, "目标偏离较大，仅转向", front_gap)

        if not allow_yaw:
            yaw = 0.0

        if front_gap <= float(self.cfg["creep_zone_m"]):
            speed = float(self.cfg["creep_speed_mps"])
        elif front_gap <= float(self.cfg["medium_zone_m"]):
            speed = float(self.cfg["medium_speed_mps"])
        else:
            speed = float(self.cfg["far_speed_mps"])
        return self._command(ControlState.APPROACHING, speed, yaw, "目标已锁定，闭环接近", front_gap)

    def _stop(self, state: ControlState, reason: str, gap: Optional[float] = None) -> MotionCommand:
        return self._command(state, 0.0, 0.0, reason, gap)

    def _command(
        self,
        state: ControlState,
        vx: float,
        yaw: float,
        reason: str,
        gap: Optional[float],
        vy: float = 0.0,
    ) -> MotionCommand:
        self.state = state
        return MotionCommand(state, vx, vy, yaw, reason, gap)
