from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Optional

from .models import RobotPose


def _value(obj: Any, name: str, default: Any = None) -> Any:
    value = getattr(obj, name, default)
    return value() if callable(value) else value


def _component(values: Any, index: int, default: float = 0.0) -> float:
    try:
        return float(values[index])
    except (IndexError, KeyError, TypeError, ValueError):
        return default


class RobotStateWorker:
    """订阅 Go2 rt/lf/sportmodestate，保存最新 odom/IMU 平面位姿。"""

    def __init__(self, cfg: dict, logger: logging.Logger) -> None:
        self.cfg = cfg
        self.logger = logger
        self._latest: Optional[RobotPose] = None
        self._lock = threading.Lock()
        self._subscriber: Any = None
        self._error: Optional[str] = None
        self._started = False

    def start(self) -> None:
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber  # type: ignore
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_  # type: ignore

            # Go2 SDK2 的低频运动状态主题；如固件改名可在配置中覆盖。
            topic = str(self.cfg.get("state_topic", "rt/lf/sportmodestate"))
            self._subscriber = ChannelSubscriber(topic, SportModeState_)
            self._subscriber.Init(self._on_message, int(self.cfg.get("queue_depth", 10)))
            self._started = True
            self.logger.info("Go2 位姿订阅已启动 | topic=%s", topic)
        except Exception as exc:
            self._error = "Go2 位姿订阅启动失败: {}".format(exc)
            self.logger.exception(self._error)
            raise RuntimeError(self._error)

    def _on_message(self, message: Any) -> None:
        try:
            position = _value(message, "position", (0.0, 0.0, 0.0))
            velocity = _value(message, "velocity", (0.0, 0.0, 0.0))
            imu = _value(message, "imu_state", None)
            rpy = _value(imu, "rpy", (0.0, 0.0, 0.0)) if imu is not None else (0.0, 0.0, 0.0)
            yaw_rate = _value(message, "yaw_speed", 0.0)
            now = time.monotonic()
            pose = RobotPose(
                timestamp=now,
                x_m=_component(position, 0),
                y_m=_component(position, 1),
                yaw_rad=_component(rpy, 2),
                vx_mps=_component(velocity, 0),
                vy_mps=_component(velocity, 1),
                yaw_rate_rps=float(yaw_rate or 0.0),
                roll_rad=_component(rpy, 0),
                pitch_rad=_component(rpy, 1),
                valid=True,
            )
            if not all(math.isfinite(value) for value in (
                pose.x_m, pose.y_m, pose.yaw_rad, pose.vx_mps, pose.vy_mps,
                pose.yaw_rate_rps, pose.roll_rad, pose.pitch_rad,
            )):
                raise ValueError("位姿包含非有限值")
            with self._lock:
                self._latest = pose
            self._error = None
        except Exception as exc:
            self._error = "解析 Go2 位姿失败: {}".format(exc)

    def latest(self) -> Optional[RobotPose]:
        with self._lock:
            pose = self._latest
        if pose is None:
            return None
        timeout = float(self.cfg.get("state_stale_timeout_s", 0.25))
        if time.monotonic() - pose.timestamp > timeout:
            return RobotPose(
                timestamp=pose.timestamp,
                x_m=pose.x_m,
                y_m=pose.y_m,
                yaw_rad=pose.yaw_rad,
                vx_mps=pose.vx_mps,
                vy_mps=pose.vy_mps,
                yaw_rate_rps=pose.yaw_rate_rps,
                roll_rad=pose.roll_rad,
                pitch_rad=pose.pitch_rad,
                valid=False,
            )
        return pose

    @property
    def error(self) -> Optional[str]:
        return self._error

    def stop(self) -> None:
        # SDK2 subscriber没有强制 close API；释放引用即可停止本程序继续使用。
        self._subscriber = None
        self._started = False
        self.logger.info("Go2 位姿订阅已停止")
