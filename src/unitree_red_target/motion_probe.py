from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import signal
import struct
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .simple_orbit import FixedRateCommandSender
from .unitree_io import AvoidMotionClient, UnitreeContext


CSV_FIELDS = [
    "elapsed_s", "wall_time", "mode", "command_vx", "command_vy", "command_wz",
    "actual_vx", "actual_vy", "actual_speed_xy", "actual_wz", "position_x", "position_y",
    "sport_mode", "gait_type", "sport_error_code",
    "obstacle_range_0", "obstacle_range_1", "obstacle_range_2", "obstacle_range_3",
    "obstacle_min_positive_m", "avoidance_suspected", "avoidance_reason",
    "soc_percent", "voltage_v", "current_a", "bms_current_raw",
    "remote_status", "remote_buttons_hex", "remote_lx", "remote_ly", "remote_rx", "remote_ry",
    "lowstate_age_s", "sportstate_age_s", "send_count",
]


def _component(values: Any, index: int, default: float = 0.0) -> float:
    try:
        return float(values[index])
    except (IndexError, KeyError, TypeError, ValueError):
        return default


def _remote_values(values: Any) -> Dict[str, Any]:
    try:
        data = bytes(int(value) & 0xFF for value in values)
    except Exception:
        data = bytes(40)
    if len(data) < 24:
        data += bytes(24 - len(data))

    def axis(offset: int) -> float:
        try:
            value = float(struct.unpack_from("<f", data, offset)[0])
            return value if math.isfinite(value) else 0.0
        except (struct.error, ValueError):
            return 0.0

    buttons = int(data[2]) | (int(data[3]) << 8)
    lx, rx, ry, ly = axis(4), axis(8), axis(12), axis(20)
    active = buttons != 0 or max(abs(lx), abs(ly), abs(rx), abs(ry)) > 0.05
    return {
        "remote_status": "ACTIVE" if active else "IDLE",
        "remote_buttons_hex": "0x{:04x}".format(buttons),
        "remote_lx": lx,
        "remote_ly": ly,
        "remote_rx": rx,
        "remote_ry": ry,
    }


class TelemetrySampler:
    """Copies Go2 low-state and sport-state fields for consistent probe logs."""

    def __init__(self, logger: logging.Logger) -> None:
        self.logger = logger
        self._lock = threading.Lock()
        self._low: Optional[Dict[str, Any]] = None
        self._sport: Optional[Dict[str, Any]] = None
        self._subscribers: List[Any] = []

    def start(self) -> None:
        from unitree_sdk2py.core.channel import ChannelSubscriber  # type: ignore
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_  # type: ignore

        low = ChannelSubscriber("rt/lf/lowstate", LowState_)
        sport = ChannelSubscriber("rt/lf/sportmodestate", SportModeState_)
        low.Init(self._on_lowstate, 10)
        sport.Init(self._on_sportstate, 10)
        self._subscribers = [low, sport]
        self.logger.info("遥测订阅已启动 | low=rt/lf/lowstate | sport=rt/lf/sportmodestate")

    def _on_lowstate(self, message: Any) -> None:
        now = time.monotonic()
        bms = getattr(message, "bms_state", None)
        record = {
            "timestamp": now,
            "soc_percent": float(getattr(bms, "soc", 0.0)) if bms is not None else None,
            "voltage_v": float(getattr(message, "power_v", 0.0)),
            "current_a": float(getattr(message, "power_a", 0.0)),
            "bms_current_raw": float(getattr(bms, "current", 0.0)) if bms is not None else None,
        }
        record.update(_remote_values(getattr(message, "wireless_remote", [])))
        with self._lock:
            self._low = record

    def _on_sportstate(self, message: Any) -> None:
        velocity = getattr(message, "velocity", (0.0, 0.0, 0.0))
        position = getattr(message, "position", (0.0, 0.0, 0.0))
        obstacle = getattr(message, "range_obstacle", (0.0, 0.0, 0.0, 0.0))
        obstacle_values = [_component(obstacle, index) for index in range(4)]
        positive_ranges = [value for value in obstacle_values if math.isfinite(value) and value > 0.0]
        vx = _component(velocity, 0)
        vy = _component(velocity, 1)
        record = {
            "timestamp": time.monotonic(),
            "actual_vx": vx,
            "actual_vy": vy,
            "actual_speed_xy": math.hypot(vx, vy),
            "actual_wz": float(getattr(message, "yaw_speed", 0.0) or 0.0),
            "position_x": _component(position, 0),
            "position_y": _component(position, 1),
            "sport_mode": int(getattr(message, "mode", 0)),
            "gait_type": int(getattr(message, "gait_type", 0)),
            "sport_error_code": int(getattr(message, "error_code", 0)),
            "obstacle_range_0": obstacle_values[0],
            "obstacle_range_1": obstacle_values[1],
            "obstacle_range_2": obstacle_values[2],
            "obstacle_range_3": obstacle_values[3],
            "obstacle_min_positive_m": min(positive_ranges) if positive_ranges else None,
        }
        with self._lock:
            self._sport = record

    def ready(self) -> bool:
        with self._lock:
            return self._low is not None and self._sport is not None

    def snapshot(self, now: float) -> Dict[str, Any]:
        with self._lock:
            low = dict(self._low or {})
            sport = dict(self._sport or {})
        result: Dict[str, Any] = {}
        result.update({key: value for key, value in low.items() if key != "timestamp"})
        result.update({key: value for key, value in sport.items() if key != "timestamp"})
        result["lowstate_age_s"] = now - low["timestamp"] if "timestamp" in low else None
        result["sportstate_age_s"] = now - sport["timestamp"] if "timestamp" in sport else None
        return result


class DirectAvoidSender:
    """Direct use of the official ObstaclesAvoidClient, without our sender thread."""

    def __init__(self, timeout_s: float, logger: logging.Logger) -> None:
        from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import (  # type: ignore
            ObstaclesAvoidClient,
        )

        self.logger = logger
        self.client = ObstaclesAvoidClient()
        self.client.SetTimeout(float(timeout_s))
        self.client.Init()
        self._check("UseRemoteCommandFromApi", self.client.UseRemoteCommandFromApi(True))
        self._check("SwitchSet", self.client.SwitchSet(True))
        code, enabled = self.client.SwitchGet()
        self._check("SwitchGet", code)
        if not enabled:
            raise RuntimeError("底层避障开关未启用")
        self.avoidance_enabled = bool(enabled)
        self.sent_count = 0
        logger.warning("官方 ObstaclesAvoidClient 已就绪 | avoidance_enabled=%s", enabled)

    @staticmethod
    def _check(action: str, code: Any) -> None:
        if code not in (None, 0):
            raise RuntimeError("{} 调用失败，code={}".format(action, code))

    def send(self, vx: float, vy: float, wz: float) -> None:
        self._check("ObstaclesAvoidClient.Move", self.client.Move(vx, vy, wz))
        self.sent_count += 1

    def stop(self) -> None:
        for _ in range(5):
            self.send(0.0, 0.0, 0.0)
            time.sleep(0.04)


@dataclass
class ProbeResult:
    csv_path: Path
    summary_path: Path
    summary: Dict[str, Any]


def _number_values(rows: List[Dict[str, Any]], field: str) -> List[float]:
    result = []
    for row in rows:
        value = row.get(field)
        if value is not None:
            try:
                number = float(value)
            except (TypeError, ValueError):
                continue
            if math.isfinite(number):
                result.append(number)
    return result


def _mean(rows: List[Dict[str, Any]], field: str) -> Optional[float]:
    values = _number_values(rows, field)
    return sum(values) / len(values) if values else None


def _instant_avoidance_reason(command_vx: float, command_wz: float, row: Dict[str, Any]) -> Optional[str]:
    """Infer intervention; the firmware exposes ranges but no explicit avoid-action flag."""
    requested_speed = abs(float(command_vx))
    if requested_speed < 0.10:
        return None
    actual_speed = abs(float(row.get("actual_speed_xy", 0.0) or 0.0))
    actual_wz = float(row.get("actual_wz", 0.0) or 0.0)
    if actual_speed <= max(0.04, requested_speed * 0.25):
        obstacle_range = row.get("obstacle_min_positive_m")
        if obstacle_range is not None and float(obstacle_range) <= 1.50:
            return "actual_speed_suppressed_with_obstacle_range"
        return "actual_speed_suppressed"
    if actual_speed <= requested_speed * 0.50 and abs(actual_wz - command_wz) >= 0.60:
        return "large_avoidance_yaw_with_low_translation"
    return None


def _summary(
    rows: List[Dict[str, Any]], mode: str, vx: float, vy: float, wz: float,
    duration_s: float, send_count: int, avoidance_enabled: bool,
) -> Dict[str, Any]:
    motion_rows = [row for row in rows if 1.0 <= float(row["elapsed_s"]) <= max(1.0, duration_s - 0.5)]
    first = rows[0] if rows else {}
    last_motion = motion_rows[-1] if motion_rows else (rows[-1] if rows else {})
    dx = float(last_motion.get("position_x", 0.0) or 0.0) - float(first.get("position_x", 0.0) or 0.0)
    dy = float(last_motion.get("position_y", 0.0) or 0.0) - float(first.get("position_y", 0.0) or 0.0)
    axes = {
        name + "_max_abs": max((abs(value) for value in _number_values(rows, name)), default=0.0)
        for name in ("remote_lx", "remote_ly", "remote_rx", "remote_ry")
    }
    summary: Dict[str, Any] = {
        "mode": mode,
        "duration_s": duration_s,
        "command": {"vx": vx, "vy": vy, "wz": wz},
        "avoidance_enabled": avoidance_enabled,
        "send_count": send_count,
        "samples": len(rows),
        "actual_vx_mean_mps": _mean(motion_rows, "actual_vx"),
        "actual_vy_mean_mps": _mean(motion_rows, "actual_vy"),
        "actual_speed_xy_mean_mps": _mean(motion_rows, "actual_speed_xy"),
        "actual_wz_mean_rps": _mean(motion_rows, "actual_wz"),
        "actual_vx_max_mps": max(_number_values(motion_rows, "actual_vx"), default=None),
        "actual_wz_max_rps": max(_number_values(motion_rows, "actual_wz"), default=None),
        "displacement_m": math.hypot(dx, dy),
        "soc_start_percent": first.get("soc_percent"),
        "soc_end_percent": last_motion.get("soc_percent"),
        "voltage_mean_v": _mean(motion_rows, "voltage_v"),
        "voltage_min_v": min(_number_values(motion_rows, "voltage_v"), default=None),
        "current_mean_a": _mean(motion_rows, "current_a"),
        "current_min_a": min(_number_values(motion_rows, "current_a"), default=None),
        "current_max_a": max(_number_values(motion_rows, "current_a"), default=None),
        "remote_statuses": sorted({str(row.get("remote_status", "UNKNOWN")) for row in rows}),
        "remote_button_values": sorted({str(row.get("remote_buttons_hex", "UNKNOWN")) for row in rows}),
        "avoidance_suspected_samples": sum(bool(row.get("avoidance_suspected")) for row in motion_rows),
        "avoidance_reasons": sorted({
            str(row.get("avoidance_reason")) for row in motion_rows if row.get("avoidance_reason")
        }),
        "obstacle_min_positive_m": min(_number_values(motion_rows, "obstacle_min_positive_m"), default=None),
        "sport_error_codes": sorted({int(row.get("sport_error_code", 0) or 0) for row in rows}),
    }
    summary.update(axes)
    return summary


def run_probe(args: argparse.Namespace) -> ProbeResult:
    logger = logging.getLogger("motion_probe")
    logger.setLevel(logging.INFO)
    logger.handlers.clear()
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter("%(asctime)s | %(levelname)s | %(message)s"))
    logger.addHandler(handler)

    stop_event = threading.Event()

    def request_stop(signum: int, _frame: Any) -> None:
        logger.warning("收到退出信号 | signal=%d", signum)
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    UnitreeContext.initialize(0, args.interface, logger)
    telemetry = TelemetrySampler(logger)
    telemetry.start()
    deadline = time.monotonic() + 8.0
    while not telemetry.ready() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not telemetry.ready():
        raise RuntimeError("未同时收到 lowstate 和 sportmodestate，禁止开始探针")

    output_dir = Path(args.output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = "{}_{}_vx{:.2f}_wz{:.2f}".format(run_id, args.name, args.vx, args.wz)
    csv_path = output_dir / (stem + ".csv")
    summary_path = output_dir / (stem + ".json")
    rows: List[Dict[str, Any]] = []
    direct: Optional[DirectAvoidSender] = None
    sender: Optional[FixedRateCommandSender] = None
    avoidance_enabled = False
    start = 0.0
    next_send = 0.0
    next_sample = 0.0
    last_console = 0.0
    motion_send_count = 0
    suppression_started_at: Optional[float] = None
    last_avoidance_log = -10.0
    period = 1.0 / float(args.command_rate_hz)
    sample_period = 1.0 / float(args.telemetry_rate_hz)

    try:
        if args.mode == "direct":
            direct = DirectAvoidSender(args.timeout_s, logger)
            avoidance_enabled = direct.avoidance_enabled
        else:
            motion = AvoidMotionClient(args.timeout_s, logger)
            code, enabled = motion.client.SwitchGet()
            if code != 0 or not enabled:
                raise RuntimeError("我们的执行层未确认底层避障开启 | code={} enabled={}".format(code, enabled))
            avoidance_enabled = True
            sender = FixedRateCommandSender(motion, args.command_rate_hz, logger)
            sender.set_command(args.vx, args.wz)

        # 客户端和避障开关确认完成后才开始计算 15 秒运动窗口。
        start = time.monotonic()
        next_send = start
        next_sample = start
        last_console = start - 1.0
        if sender is not None:
            sender.start()

        logger.warning(
            "运动探针开始 | name=%s | mode=%s | avoidance=%s | cmd=(%.3f,%.3f,%.3f) | duration=%.1fs",
            args.name, args.mode, avoidance_enabled, args.vx, args.vy, args.wz, args.duration_s,
        )
        while not stop_event.is_set():
            now = time.monotonic()
            elapsed = now - start
            if elapsed >= args.duration_s:
                break
            if direct is not None and now >= next_send:
                direct.send(args.vx, args.vy, args.wz)
                next_send += period
                if next_send < now:
                    next_send = now + period
            if sender is not None and sender.error is not None:
                raise RuntimeError("我们的固定频率发送线程失败: {}".format(sender.error))
            if now >= next_sample:
                row = telemetry.snapshot(now)
                row.update({
                    "elapsed_s": elapsed,
                    "wall_time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    "mode": args.mode,
                    "command_vx": args.vx,
                    "command_vy": args.vy,
                    "command_wz": args.wz,
                    "send_count": direct.sent_count if direct else (sender.sent_count if sender else 0),
                })
                instant_reason = _instant_avoidance_reason(args.vx, args.wz, row) if elapsed >= 1.0 else None
                if instant_reason is None:
                    suppression_started_at = None
                    row["avoidance_suspected"] = False
                    row["avoidance_reason"] = ""
                else:
                    if suppression_started_at is None:
                        suppression_started_at = now
                    sustained = now - suppression_started_at >= 0.50
                    row["avoidance_suspected"] = sustained
                    row["avoidance_reason"] = instant_reason if sustained else ""
                    if sustained and now - last_avoidance_log >= 1.0:
                        logger.warning(
                            "AVOIDANCE_SUSPECTED | t=%.1fs | reason=%s | cmd=(vx=%.3f,wz=%.3f) | actual=(speed=%.3f,wz=%.3f) | ranges=(%.3f,%.3f,%.3f,%.3f) | min_positive=%s | sport_error=%s",
                            elapsed, instant_reason, args.vx, args.wz,
                            float(row.get("actual_speed_xy", 0.0)), float(row.get("actual_wz", 0.0)),
                            float(row.get("obstacle_range_0", 0.0)), float(row.get("obstacle_range_1", 0.0)),
                            float(row.get("obstacle_range_2", 0.0)), float(row.get("obstacle_range_3", 0.0)),
                            row.get("obstacle_min_positive_m"), row.get("sport_error_code"),
                        )
                        last_avoidance_log = now
                rows.append(row)
                next_sample += sample_period
                if now - last_console >= 1.0:
                    logger.info(
                        "PROBE | t=%.1f/%.1fs | sent=%d | actual=(vx=%.3f,vy=%.3f,wz=%.3f) | ranges=(%.2f,%.2f,%.2f,%.2f) | avoidance=%s | battery=(soc=%s,V=%.2f,A=%.2f) | remote=%s/%s",
                        elapsed, args.duration_s, row["send_count"],
                        float(row.get("actual_vx", 0.0)), float(row.get("actual_vy", 0.0)), float(row.get("actual_wz", 0.0)),
                        float(row.get("obstacle_range_0", 0.0)), float(row.get("obstacle_range_1", 0.0)),
                        float(row.get("obstacle_range_2", 0.0)), float(row.get("obstacle_range_3", 0.0)),
                        bool(row.get("avoidance_suspected")),
                        row.get("soc_percent"), float(row.get("voltage_v", 0.0)), float(row.get("current_a", 0.0)),
                        row.get("remote_status"), row.get("remote_buttons_hex"),
                    )
                    last_console = now
            delay = min(next_send if direct is not None else next_sample, next_sample) - time.monotonic()
            if delay > 0.0:
                stop_event.wait(min(delay, 0.02))
    finally:
        motion_send_count = direct.sent_count if direct else (sender.sent_count if sender else 0)
        if sender is not None:
            sender.set_command(0.0, 0.0)
            time.sleep(0.20)
            sender.stop()
        if direct is not None:
            direct.stop()

    summary = _summary(
        rows, args.mode, args.vx, args.vy, args.wz, args.duration_s,
        motion_send_count, avoidance_enabled,
    )
    with csv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    logger.warning("运动探针结束 | csv=%s | summary=%s", csv_path, summary_path)
    print("SUMMARY_JSON=" + json.dumps(summary, ensure_ascii=False, sort_keys=True))
    return ProbeResult(csv_path, summary_path, summary)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Go2 带底层避障的固定速度运动/遥测探针")
    parser.add_argument("--mode", choices=("direct", "sender"), required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--interface", default="eth0")
    parser.add_argument("--vx", type=float, required=True)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, required=True)
    parser.add_argument("--duration-s", type=float, default=15.0)
    parser.add_argument("--command-rate-hz", type=float, default=25.0)
    parser.add_argument("--telemetry-rate-hz", type=float, default=10.0)
    parser.add_argument("--timeout-s", type=float, default=1.0)
    parser.add_argument("--output-dir", default="runtime/motion_probes")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.duration_s <= 0.0 or args.command_rate_hz <= 0.0 or args.telemetry_rate_hz <= 0.0:
        raise SystemExit("duration/rates 必须大于 0")
    run_probe(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
