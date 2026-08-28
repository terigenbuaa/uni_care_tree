from __future__ import annotations

import logging
import math
import time
from collections import deque
from typing import Any, Dict, Tuple

from .models import Detection, RangeReading


class RedTargetDetector:
    def __init__(self, cfg: Dict[str, Any], depth_cfg: Dict[str, Any], logger: logging.Logger) -> None:
        try:
            import cv2  # type: ignore
            import numpy as np  # type: ignore
        except ImportError as exc:
            raise RuntimeError("缺少 OpenCV/NumPy，请安装 requirements.txt: {}".format(exc))
        self.cv2 = cv2
        self.np = np
        self.cfg = cfg
        self.depth_cfg = depth_cfg
        self.logger = logger
        self.confirm_count = 0
        self.lost_count = 0
        self.confirmed = False
        self.depth_history = deque(maxlen=int(depth_cfg.get("temporal_window_frames", 5)))
        self.last_depth_sample_at = None

    def process(
        self,
        frame: Any,
        depth_m: Any,
        timestamp: float,
        intrinsics: Any = None,
    ) -> Tuple[Detection, RangeReading, Any]:
        cv2, np = self.cv2, self.np
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low_h, high_h in self.cfg["red_hue_ranges"]:
            low = np.array([low_h, self.cfg["min_saturation"], self.cfg["min_value"]])
            high = np.array([high_h, 255, 255])
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, low, high))

        kernel_size = int(self.cfg["morphology_kernel"])
        kernel = np.ones((kernel_size, kernel_size), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        height, width = frame.shape[:2]
        image_area = float(width * height)
        raw_found = False
        bbox = None
        area_ratio = 0.0
        aspect_ratio = 0.0
        center_error = 0.0
        target_mask = np.zeros(mask.shape, dtype=np.uint8)

        if contours:
            contour = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(contour)
            area_ratio = float(cv2.contourArea(contour)) / image_area
            aspect_ratio = float(h) / max(float(w), 1.0)
            raw_found = (
                area_ratio >= float(self.cfg["min_area_ratio"])
                and aspect_ratio >= float(self.cfg["min_aspect_ratio"])
            )
            if raw_found:
                bbox = (x, y, w, h)
                cv2.drawContours(target_mask, [contour], -1, 255, thickness=cv2.FILLED)
                center_x = x + w / 2.0
                center_error = (center_x - width / 2.0) / (width / 2.0)

        previous = self.confirmed
        if raw_found:
            self.confirm_count += 1
            self.lost_count = 0
            if self.confirm_count >= int(self.cfg["confirm_frames"]):
                self.confirmed = True
        else:
            self.lost_count += 1
            self.confirm_count = 0
            if self.lost_count >= int(self.cfg["lost_frames"]):
                self.confirmed = False
                self.depth_history.clear()
                self.last_depth_sample_at = None

        if self.confirmed != previous:
            self.logger.info(
                "目标状态变化 | confirmed=%s | raw=%s | area=%.4f | aspect=%.2f",
                self.confirmed, raw_found, area_ratio, aspect_ratio,
            )

        annotated = frame.copy()
        color = (0, 255, 0) if self.confirmed else (0, 165, 255)
        if bbox is not None:
            x, y, w, h = bbox
            cv2.rectangle(annotated, (x, y), (x + w, y + h), color, 2)
        cv2.line(annotated, (width // 2, 0), (width // 2, height), (255, 255, 0), 1)
        label = "TARGET" if self.confirmed else "NO TARGET"
        cv2.putText(annotated, label, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.putText(
            annotated,
            "err={:+.3f} area={:.3f}".format(center_error, area_ratio),
            (16, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2,
        )

        depth_reading = self._measure_depth(depth_m, target_mask, timestamp)
        target_forward = None
        target_left = None
        bearing_rad = None
        if bbox is not None and depth_reading.valid and depth_reading.distance_m is not None and intrinsics is not None:
            try:
                fx, _fy, ppx, _ppy = (float(value) for value in intrinsics)
                if fx > 0.0:
                    x, _y, w, _h = bbox
                    center_x = x + w / 2.0
                    target_forward = float(depth_reading.distance_m)
                    target_right = (center_x - ppx) * target_forward / fx
                    # RealSense optical x 向右；机器人 body y 约定向左。
                    target_left = -target_right
                    bearing_rad = math.atan2(target_left, target_forward)
            except (TypeError, ValueError, ZeroDivisionError):
                self.logger.debug("相机内参不可用，跳过目标三维反投影", exc_info=True)

        detection = Detection(
            timestamp=timestamp,
            # 恢复机器狗实测版本的短时保持行为：单帧漏检不立即撤销目标。
            found=self.confirmed,
            raw_found=raw_found,
            center_error=center_error,
            area_ratio=area_ratio,
            aspect_ratio=aspect_ratio,
            bbox=bbox,
            confirm_count=self.confirm_count,
            lost_count=self.lost_count,
            target_forward_m=target_forward,
            target_left_m=target_left,
            bearing_rad=bearing_rad,
        )
        if depth_reading.valid and depth_reading.distance_m is not None:
            cv2.putText(
                annotated,
                "depth={:.3f}m pixels={}".format(depth_reading.distance_m, depth_reading.point_count),
                (16, 96), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
            )
        else:
            cv2.putText(
                annotated,
                "depth=N/A pixels={}".format(depth_reading.point_count),
                (16, 96), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2,
            )
        return detection, depth_reading, annotated

    def _measure_depth(self, depth_m: Any, target_mask: Any, timestamp: float) -> RangeReading:
        np, cv2 = self.np, self.cv2
        if depth_m is None or not np.any(target_mask):
            return RangeReading(timestamp, False, None, 0, "d435i_aligned_depth", {"reason": 1.0})

        erode_px = int(self.depth_cfg.get("mask_erode_px", 4))
        usable_mask = target_mask
        if erode_px > 0:
            size = erode_px * 2 + 1
            usable_mask = cv2.erode(target_mask, np.ones((size, size), np.uint8), iterations=1)
        minimum = float(self.depth_cfg.get("min_distance_m", 0.15))
        maximum = float(self.depth_cfg.get("max_distance_m", 5.0))
        valid_mask = (
            (usable_mask > 0)
            & np.isfinite(depth_m)
            & (depth_m >= minimum)
            & (depth_m <= maximum)
        )
        values = depth_m[valid_mask]
        count = int(values.size)
        required = int(self.depth_cfg.get("min_valid_pixels", 80))
        if count < required:
            return RangeReading(
                timestamp, False, None, count, "d435i_aligned_depth",
                {"required_pixels": float(required)},
            )

        percentile = float(self.depth_cfg.get("distance_percentile", 50.0))
        current = float(np.percentile(values, percentile))
        reset_gap_s = float(self.depth_cfg.get("temporal_reset_gap_s", 0.30))
        if self.last_depth_sample_at is not None and timestamp - self.last_depth_sample_at > reset_gap_s:
            self.depth_history.clear()
        self.depth_history.append(current)
        self.last_depth_sample_at = timestamp
        stable_frames = int(self.depth_cfg.get("min_stable_frames", 3))
        history = list(self.depth_history)
        spread = max(history) - min(history) if history else float("inf")
        max_spread = float(self.depth_cfg.get("max_temporal_spread_m", 0.12))
        stable = len(history) >= stable_frames and spread <= max_spread
        filtered = float(np.median(np.asarray(history))) if history else None
        stats = {
            "current_depth_m": current,
            "temporal_spread_m": spread,
            "history_frames": float(len(history)),
            "valid_pixels": float(count),
        }
        if filtered is not None and not math.isfinite(filtered):
            stable = False
            filtered = None
        return RangeReading(timestamp, stable, filtered if stable else None, count, "d435i_aligned_depth", stats)

    def save_image(self, path: str, image: Any) -> bool:
        return bool(self.cv2.imwrite(path, image))
