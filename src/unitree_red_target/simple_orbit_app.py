from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
from typing import Any, Optional

from .config import ConfigError, load_config
from .detector import RedTargetDetector
from .logging_utils import setup_logging
from .models import Detection, RangeReading
from .realsense_io import RealSenseWorker
from .robot_state import RobotStateWorker
from .simple_orbit import FixedRateCommandSender, SimpleOrbitController, SimpleOrbitPhase
from .unitree_io import AvoidMotionClient, UnitreeContext


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Go2 灭火器简单绕行：启动后直接启用运动")
    parser.add_argument("--config", default="config/go2_red_target.json")
    parser.add_argument("--interface", help="覆盖配置中的 Unitree 网卡，例如 eth0")
    return parser


def run(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    simple_cfg = cfg.get("simple_orbit")
    if not isinstance(simple_cfg, dict):
        raise ConfigError("配置缺少 simple_orbit 对象")
    if args.interface:
        cfg["robot"]["network_interface"] = args.interface

    logger, events, runtime = setup_logging(cfg["app"]["runtime_dir"], cfg["app"]["log_level"])
    stop_event = threading.Event()
    camera: Optional[RealSenseWorker] = None
    state_worker: Optional[RobotStateWorker] = None
    sender: Optional[FixedRateCommandSender] = None

    def request_stop(signum: int, _frame: Any) -> None:
        logger.warning("收到退出信号 | signal=%s", signum)
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        interface = str(cfg["robot"]["network_interface"])
        logger.warning(
            "简单绕行启动：无确认字符串、无倒计时 | interface=%s | command_rate=%.1fHz",
            interface,
            float(simple_cfg.get("command_rate_hz", 25.0)),
        )
        events.write("simple_orbit_start", interface=interface)

        UnitreeContext.initialize(int(cfg["robot"]["dds_domain_id"]), interface, logger)
        state_worker = RobotStateWorker(cfg["robot"], logger)
        state_worker.start()

        motion = AvoidMotionClient(float(cfg["robot"]["sdk_timeout_s"]), logger)
        avoid_code, avoid_enabled = motion.client.SwitchGet()
        if avoid_code != 0 or not avoid_enabled:
            raise RuntimeError(
                "底层避障未确认开启 | code={} enabled={}".format(avoid_code, avoid_enabled)
            )
        logger.warning("底层避障状态已确认 | enabled=%s", avoid_enabled)
        sender = FixedRateCommandSender(
            motion,
            float(simple_cfg.get("command_rate_hz", 25.0)),
            logger,
        )
        sender.start()

        camera = RealSenseWorker(cfg["camera"], logger)
        camera.start()
        detector = RedTargetDetector(cfg["detector"], cfg["depth"], logger)
        controller = SimpleOrbitController(simple_cfg, logger)

        latest_detection: Optional[Detection] = None
        latest_range: Optional[RangeReading] = None
        last_frame_id = -1
        last_status = 0.0
        last_phase: Optional[SimpleOrbitPhase] = None
        suppression_started_at: Optional[float] = None
        last_avoidance_log = -10.0
        recovery_trigger_s = float(simple_cfg.get("obstacle_recovery_trigger_s", 0.80))
        control_period = 1.0 / max(float(simple_cfg.get("control_rate_hz", 25.0)), 1.0)

        while not stop_event.is_set():
            loop_start = time.monotonic()
            if sender.error is not None:
                raise RuntimeError("运动发送线程已停止: {}".format(sender.error))

            # 只有新相机帧才作为新的锁定样本，防止重复帧被累计多次。
            observation_detection: Optional[Detection] = None
            observation_range: Optional[RangeReading] = None
            item = camera.latest()
            if item is not None and item[0] != last_frame_id:
                frame_id, frame_time, frame, depth_m = item
                latest_detection, latest_range, annotated = detector.process(
                    frame, depth_m, frame_time, camera.intrinsics,
                )
                observation_detection = latest_detection
                observation_range = latest_range
                last_frame_id = frame_id
                if frame_id % max(1, int(cfg["camera"].get("fps", 30))) == 0:
                    detector.save_image(str(runtime / "latest_simple_orbit.jpg"), annotated)

            pose = state_worker.latest()
            command = controller.decide(
                loop_start,
                observation_detection,
                observation_range,
                pose,
            )
            sender.set_command(command.vx, command.wz)

            actual_speed = math.hypot(pose.vx_mps, pose.vy_mps) if pose is not None and pose.valid else 0.0
            speed_suppressed = command.vx >= 0.10 and actual_speed <= max(0.04, command.vx * 0.25)
            if speed_suppressed:
                if suppression_started_at is None:
                    suppression_started_at = loop_start
                elif loop_start - suppression_started_at >= 0.50 and loop_start - last_avoidance_log >= 1.0:
                    logger.warning(
                        "AVOIDANCE_SUSPECTED | phase=%s | cmd=(vx=%.3f,wz=%.3f) | actual=(speed=%.3f,vx=%.3f,vy=%.3f,wz=%.3f) | sent=%d",
                        command.phase.value, command.vx, command.wz, actual_speed,
                        pose.vx_mps if pose else 0.0, pose.vy_mps if pose else 0.0,
                        pose.yaw_rate_rps if pose else 0.0, sender.sent_count,
                    )
                    events.write(
                        "avoidance_suspected",
                        phase=command.phase.value,
                        command_vx=command.vx,
                        command_wz=command.wz,
                        actual_speed=actual_speed,
                        actual_vx=pose.vx_mps if pose else None,
                        actual_vy=pose.vy_mps if pose else None,
                        actual_wz=pose.yaw_rate_rps if pose else None,
                        sent_count=sender.sent_count,
                    )
                    last_avoidance_log = loop_start
                if (
                    command.phase == SimpleOrbitPhase.ORBIT
                    and loop_start - suppression_started_at >= recovery_trigger_s
                    and controller.begin_obstacle_recovery()
                ):
                    logger.warning(
                        "OBSTACLE_RECOVERY | count=%d | action=TURN_TO_TARGET | progress=%.1fdeg",
                        controller.recovery_count,
                        math.degrees(controller.progress_rad),
                    )
                    events.write(
                        "obstacle_recovery",
                        count=controller.recovery_count,
                        action="turn_to_target",
                        progress_deg=math.degrees(controller.progress_rad),
                    )
                    suppression_started_at = None
            else:
                suppression_started_at = None

            if command.phase != last_phase:
                logger.warning(
                    "任务状态 | %s -> %s | reason=%s",
                    last_phase.value if last_phase else "NONE",
                    command.phase.value,
                    command.reason,
                )
                events.write(
                    "simple_phase",
                    previous=last_phase.value if last_phase else None,
                    current=command.phase.value,
                    reason=command.reason,
                )
                last_phase = command.phase

            if loop_start - last_status >= float(cfg["app"].get("status_interval_s", 1.0)):
                details = controller.details
                logger.info(
                    "SIMPLE_STATUS | phase=%s | pose=%s | target=%s | depth=%s | target_world=%s | progress=%.1fdeg | recoveries=%d | sent=%d | cmd=(vx=%.3f,wz=%.3f) | actual=(vx=%.3f,vy=%.3f,wz=%.3f) | camera_error=%s | pose_error=%s | reason=%s",
                    command.phase.value,
                    "OK" if pose is not None and pose.valid else "WAIT",
                    bool(latest_detection and latest_detection.found),
                    "{:.3f}m".format(latest_range.distance_m) if latest_range and latest_range.distance_m is not None else "N/A",
                    controller.target_world,
                    math.degrees(controller.progress_rad),
                    controller.recovery_count,
                    sender.sent_count,
                    command.vx,
                    command.wz,
                    pose.vx_mps if pose else 0.0,
                    pose.vy_mps if pose else 0.0,
                    pose.yaw_rate_rps if pose else 0.0,
                    camera.error,
                    state_worker.error,
                    command.reason,
                )
                events.write(
                    "simple_status",
                    phase=command.phase.value,
                    pose_valid=bool(pose and pose.valid),
                    target_visible=bool(latest_detection and latest_detection.found),
                    target_depth_m=latest_range.distance_m if latest_range else None,
                    target_world=controller.target_world,
                    progress_deg=details.get("progress_deg"),
                    recovery_count=controller.recovery_count,
                    command_vx=command.vx,
                    command_wz=command.wz,
                    actual_vx=pose.vx_mps if pose else None,
                    actual_vy=pose.vy_mps if pose else None,
                    actual_wz=pose.yaw_rate_rps if pose else None,
                    sent_count=sender.sent_count,
                    reason=command.reason,
                )
                last_status = loop_start

            if command.phase == SimpleOrbitPhase.COMPLETE:
                sender.set_command(0.0, 0.0)
                time.sleep(0.20)
                logger.warning("简单绕行完成 | progress=%.1fdeg", math.degrees(controller.progress_rad))
                events.write("simple_orbit_complete", progress_deg=math.degrees(controller.progress_rad))
                return 0

            delay = control_period - (time.monotonic() - loop_start)
            if delay > 0.0:
                stop_event.wait(delay)
        return 0
    except Exception as exc:
        logger.exception("简单绕行异常退出 | error=%s", exc)
        events.write("simple_orbit_error", error=str(exc))
        return 1
    finally:
        if sender is not None:
            sender.stop()
            logger.warning("运动发送线程已结束并发送零速度 | sent=%d", sender.sent_count)
        if state_worker is not None:
            state_worker.stop()
        if camera is not None:
            camera.stop()
        events.write("shutdown_complete")
        events.close()
        logger.info("简单绕行程序已退出")


def main() -> int:
    args = build_parser().parse_args()
    try:
        return run(args)
    except ConfigError as exc:
        print("配置错误: {}".format(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
