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
