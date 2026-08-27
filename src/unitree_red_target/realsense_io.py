from __future__ import annotations

import logging
import threading
import time
from typing import Any, Dict, Optional, Tuple


class RealSenseWorker:
    """采集 D435i 彩色图，并把深度图对齐到彩色图。"""

    def __init__(self, cfg: Dict[str, Any], logger: logging.Logger) -> None:
        self.cfg = cfg
        self.logger = logger
        self._latest: Optional[Tuple[int, float, Any, Any]] = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._error: Optional[str] = None
        self._frame_id = 0
        self._intrinsics: Optional[Tuple[float, float, float, float]] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="realsense-d435i", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        pipeline = None
        try:
            import numpy as np  # type: ignore
            import pyrealsense2 as rs  # type: ignore

            context = rs.context()
            devices = context.query_devices()
            if not devices:
                raise RuntimeError("没有发现 RealSense 设备")
            requested_serial = str(self.cfg.get("serial", "")).strip()
            device = None
            for candidate in devices:
                serial = candidate.get_info(rs.camera_info.serial_number)
                if not requested_serial or serial == requested_serial:
                    device = candidate
                    break
            if device is None:
                available = [d.get_info(rs.camera_info.serial_number) for d in devices]
                raise RuntimeError("找不到指定 RealSense 序列号 {}，可用设备 {}".format(requested_serial, available))

            serial = device.get_info(rs.camera_info.serial_number)
            name = device.get_info(rs.camera_info.name)
            firmware = device.get_info(rs.camera_info.firmware_version)
            width = int(self.cfg.get("width", 640))
            height = int(self.cfg.get("height", 480))
            fps = int(self.cfg.get("fps", 30))
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_device(serial)
            config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
            config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
            profile = pipeline.start(config)
            align = rs.align(rs.stream.color)
            depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
            color_intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            self._intrinsics = (
                float(color_intrinsics.fx),
                float(color_intrinsics.fy),
                float(color_intrinsics.ppx),
                float(color_intrinsics.ppy),
            )
            self.logger.info(
                "D435i 已启动 | name=%s | serial=%s | firmware=%s | size=%dx%d | fps=%d | depth_scale=%.9f | intrinsics=(fx=%.1f,fy=%.1f,cx=%.1f,cy=%.1f)",
                name, serial, firmware, width, height, fps, depth_scale,
                self._intrinsics[0], self._intrinsics[1], self._intrinsics[2], self._intrinsics[3],
            )

            timeout_ms = int(self.cfg.get("frame_timeout_ms", 2000))
            error_interval = float(self.cfg.get("error_log_interval_s", 2.0))
            last_error_log = 0.0
            window_start = time.monotonic()
            window_frames = 0
            while not self._stop.is_set():
                try:
                    frames = pipeline.wait_for_frames(timeout_ms)
                    aligned = align.process(frames)
                    depth_frame = aligned.get_depth_frame()
                    color_frame = aligned.get_color_frame()
                    if not depth_frame or not color_frame:
                        raise RuntimeError("对齐后的彩色帧或深度帧为空")
                    now = time.monotonic()
                    color = np.asanyarray(color_frame.get_data()).copy()
                    depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
                    self._frame_id += 1
                    with self._lock:
                        self._latest = (self._frame_id, now, color, depth_m)
                    self._error = None
                    window_frames += 1
                    if self._frame_id == 1:
                        valid = int(np.count_nonzero(depth_m > 0.0))
                        self.logger.info(
                            "收到首帧 D435i 对齐图像 | width=%d | height=%d | valid_depth_pixels=%d",
                            color.shape[1], color.shape[0], valid,
                        )
                    if now - window_start >= 5.0:
                        self.logger.info(
                            "D435i 运行正常 | fps=%.2f | total_frames=%d",
                            window_frames / (now - window_start), self._frame_id,
                        )
                        window_start, window_frames = now, 0
                except RuntimeError as exc:
                    self._error = "D435i 取帧失败: {}".format(exc)
                    now = time.monotonic()
                    if now - last_error_log >= error_interval:
                        self.logger.warning(self._error)
                        last_error_log = now
        except Exception as exc:
            self._error = "D435i 线程启动失败: {}".format(exc)
            self.logger.exception(self._error)
        finally:
            if pipeline is not None:
                try:
                    pipeline.stop()
                except Exception:
                    self.logger.exception("停止 D435i pipeline 失败")

    def latest(self) -> Optional[Tuple[int, float, Any, Any]]:
        with self._lock:
            return self._latest

    @property
    def error(self) -> Optional[str]:
        return self._error

    @property
    def intrinsics(self) -> Optional[Tuple[float, float, float, float]]:
        return self._intrinsics

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
