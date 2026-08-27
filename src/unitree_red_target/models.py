from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Dict, Optional, Tuple


class ControlState(str, Enum):
    BOOT = "BOOT"
    WAITING_FOR_SENSORS = "WAITING_FOR_SENSORS"
    SEARCHING = "SEARCHING"
    ALIGNING = "ALIGNING"
    APPROACHING = "APPROACHING"
    STOPPED = "STOPPED"
    SAFE_STOP = "SAFE_STOP"
    ORBIT_ENTRY = "ORBIT_ENTRY"
    ORBIT_VISIBLE = "ORBIT_VISIBLE"
    ORBIT_PREDICTED = "ORBIT_PREDICTED"
    REACQUIRE_BLEND = "REACQUIRE_BLEND"
    REACQUIRE_SLOW = "REACQUIRE_SLOW"
    COMPLETE = "COMPLETE"


@dataclass(frozen=True)
class Detection:
    timestamp: float
    found: bool
    raw_found: bool
    center_error: float = 0.0
    area_ratio: float = 0.0
    aspect_ratio: float = 0.0
    bbox: Optional[Tuple[int, int, int, int]] = None
    confirm_count: int = 0
    lost_count: int = 0
    target_forward_m: Optional[float] = None
    target_left_m: Optional[float] = None
    bearing_rad: Optional[float] = None


@dataclass(frozen=True)
class RangeReading:
    timestamp: float
    valid: bool
    distance_m: Optional[float]
    point_count: int
    frame_id: str = ""
    stats: Optional[Dict[str, float]] = None


@dataclass(frozen=True)
class MotionCommand:
    state: ControlState
    vx: float
    vy: float
    yaw_rate: float
    reason: str
    front_gap_m: Optional[float] = None


@dataclass(frozen=True)
class RobotPose:
    """机器人在局部 odom 平面中的位姿和健康状态。"""

    timestamp: float
    x_m: float
    y_m: float
    yaw_rad: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    yaw_rate_rps: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    valid: bool = True


@dataclass(frozen=True)
class TargetWorldMeasurement:
    """一次视觉测得的静态目标世界坐标。"""

    timestamp: float
    x_m: float
    y_m: float
    valid: bool = True


@dataclass(frozen=True)
class OrbitProgress:
    signed_angle_rad: float = 0.0
    directional_angle_rad: float = 0.0
    travelled_m: float = 0.0
    valid_updates: int = 0
