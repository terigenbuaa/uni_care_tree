from __future__ import annotations

import logging
import threading
import time
from typing import Any, Dict, Optional, Tuple


class UnitreeContext:
    _initialized = False

    @classmethod
    def initialize(cls, domain_id: int, interface: str, logger: logging.Logger) -> None:
        if cls._initialized:
            return
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # type: ignore

        logger.info("初始化 Unitree DDS | domain=%d | interface=%s", domain_id, interface)
        ChannelFactoryInitialize(domain_id, interface)
        cls._initialized = True
        logger.info("Unitree DDS 初始化完成")


class LidarPowerClient:
    @staticmethod
    def ensure_on(cfg: Dict[str, Any], logger: logging.Logger) -> None:
        """等待 DDS 发现完成后，可靠地向原厂雷达服务发送 ON。"""
        from unitree_sdk2py.core.channel import ChannelPublisher  # type: ignore
        from unitree_sdk2py.idl.default import std_msgs_msg_dds__String_  # type: ignore
        from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_  # type: ignore

        topic = str(cfg.get("power_topic", "rt/utlidar/switch"))
        attempts = int(cfg.get("power_on_attempts", 10))
        interval = float(cfg.get("power_on_interval_s", 0.5))
        discovery_wait = float(cfg.get("power_on_discovery_wait_s", 1.0))
        settle_wait = float(cfg.get("power_on_settle_s", 2.0))
        publisher = ChannelPublisher(topic, String_)
        publisher.Init()
        message = std_msgs_msg_dds__String_()
        message.data = "ON"
        logger.info(
            "雷达开机发布者已建立 | topic=%s | discovery_wait=%.1fs | attempts=%d",
            topic, discovery_wait, attempts,
        )
        time.sleep(discovery_wait)
        accepted = 0
        for attempt in range(1, attempts + 1):
            result = bool(publisher.Write(message))
            accepted += int(result)
            logger.info("发送雷达 ON | attempt=%d/%d | accepted=%s", attempt, attempts, result)
            if attempt < attempts:
                time.sleep(interval)
        if accepted == 0:
            raise RuntimeError("雷达 ON 命令全部发送失败")
        logger.info("雷达 ON 命令发送完成 | accepted=%d/%d | settle_wait=%.1fs", accepted, attempts, settle_wait)
        time.sleep(settle_wait)


class CameraWorker:
    def __init__(self, cfg: Dict[str, Any], timeout_s: float, logger: logging.Logger) -> None:
        self.cfg = cfg
        self.timeout_s = timeout_s
        self.logger = logger
        self._latest: Optional[Tuple[int, float, Any]] = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._error: Optional[str] = None
        self._frame_id = 0

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="camera-sdk", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            import cv2  # type: ignore
            import numpy as np  # type: ignore
            from unitree_sdk2py.go2.video.video_client import VideoClient  # type: ignore

            client = VideoClient()
            client.SetTimeout(float(self.timeout_s))
            client.Init()
            self.logger.info("前相机客户端初始化完成，等待首帧图像")
            last_error_log = 0.0
            window_start = time.monotonic()
            window_frames = 0
            while not self._stop.is_set():
                code, data = client.GetImageSample()
                now = time.monotonic()
                if code != 0 or not data:
                    self._error = "GetImageSample 返回 code={}".format(code)
                    if now - last_error_log >= float(self.cfg["error_log_interval_s"]):
                        self.logger.warning("相机取帧失败 | code=%s", code)
                        last_error_log = now
                    time.sleep(float(self.cfg["retry_interval_s"]))
                    continue
                array = np.frombuffer(bytes(data), dtype=np.uint8)
                frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
                if frame is None:
                    self._error = "JPEG 解码失败"
                    self.logger.warning(self._error)
                    continue
                self._error = None
                self._frame_id += 1
                with self._lock:
                    self._latest = (self._frame_id, now, frame)
                window_frames += 1
                if self._frame_id == 1:
                    self.logger.info(
                        "收到首帧相机图像 | width=%d | height=%d",
                        frame.shape[1], frame.shape[0],
                    )
                if now - window_start >= 5.0:
                    self.logger.info("相机运行正常 | fps=%.2f | total_frames=%d", window_frames / (now - window_start), self._frame_id)
                    window_start, window_frames = now, 0
        except Exception as exc:
            self._error = "相机线程启动失败: {}".format(exc)
            self.logger.exception(self._error)

    def latest(self) -> Optional[Tuple[int, float, Any]]:
        with self._lock:
            return self._latest

    @property
    def error(self) -> Optional[str]:
        return self._error

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


class SportMotionClient:
    def __init__(self, timeout_s: float, logger: logging.Logger) -> None:
        from unitree_sdk2py.go2.sport.sport_client import SportClient  # type: ignore

        self.logger = logger
        self.client = SportClient()
        self.client.SetTimeout(float(timeout_s))
        self.client.Init()
        self.logger.warning("运动接口已经初始化")

    def move(self, vx: float, vy: float, yaw_rate: float) -> None:
        code = self.client.Move(float(vx), float(vy), float(yaw_rate))
        if code != 0:
            raise RuntimeError("Move 调用失败，code={}".format(code))

    def stop(self) -> None:
        code = self.client.StopMove()
        if code != 0:
            self.logger.error("StopMove 调用失败 | code=%s", code)


class AvoidMotionClient:
    """通过 Go2 原厂避障运动服务持续发送前进/转向速度。"""

    def __init__(self, timeout_s: float, logger: logging.Logger) -> None:
        from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import (  # type: ignore
            ObstaclesAvoidClient,
        )

        self.logger = logger
        self.client = ObstaclesAvoidClient()
        if hasattr(self.client, "SetTimeout"):
            self.client.SetTimeout(float(timeout_s))
        self.client.Init()
        self._require_ok("UseRemoteCommandFromApi", self.client.UseRemoteCommandFromApi(True))
        self._require_ok("SwitchSet", self.client.SwitchSet(True))
        self.logger.warning("避障运动接口已初始化 | remote_api=true | switch=true")

    @staticmethod
    def _require_ok(action: str, code: Any) -> None:
        # 不同 SDK2 版本有的返回 0，有的初始化接口不返回值。
        if code not in (None, 0):
            raise RuntimeError("{} 调用失败，code={}".format(action, code))

    def move(self, vx: float, vy: float, yaw_rate: float) -> None:
        code = self.client.Move(float(vx), float(vy), float(yaw_rate))
        self._require_ok("ObstaclesAvoidClient.Move", code)

    def stop(self) -> None:
        try:
            self.move(0.0, 0.0, 0.0)
        except Exception as exc:
            self.logger.error("避障运动接口零速度停车失败 | error=%s", exc)
