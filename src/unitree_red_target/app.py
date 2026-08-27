from __future__ import annotations

import argparse
import importlib
import logging
import math
import platform
import signal
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

from . import __version__
from .config import ConfigError, load_config
from .detector import RedTargetDetector
from .logging_utils import EventWriter, log_stage, setup_logging
from .models import ControlState, Detection, MotionCommand, RangeReading
from .orbit_controller import ExtinguisherOrbitController
from .realsense_io import RealSenseWorker
from .robot_state import RobotStateWorker
from .unitree_io import SportMotionClient, UnitreeContext


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Go2 EDU 红色灭火器识别、接近与一周绕行")
    parser.add_argument("--config", default="config/go2_red_target.json")
    parser.add_argument("--interface", help="覆盖配置中的 Unitree 内部通信网卡，例如 eth0")
    parser.add_argument("--check-only", action="store_true", help="只做环境检查，不连接传感器")
    parser.add_argument("--enable-motion", action="store_true", help="请求启用真实运动接口")
    parser.add_argument("--confirm-motion", default="", help="运动安全确认字符串")
    return parser


def _check_import(module: str, logger: logging.Logger) -> bool:
    try:
        importlib.import_module(module)
        logger.info("依赖检查通过 | module=%s", module)
        return True
    except Exception as exc:
        logger.error("依赖检查失败 | module=%s | error=%s", module, exc)
        return False


def run_preflight(
    cfg: Dict[str, Any],
    interface: str,
    require_motion_stack: bool,
    logger: logging.Logger,
    events: EventWriter,
) -> bool:
    logger.info("系统信息 | os=%s | python=%s | machine=%s", platform.platform(), platform.python_version(), platform.machine())
    events.write("system_info", os=platform.platform(), python=platform.python_version(), machine=platform.machine())
    modules = ["cv2", "numpy", "pyrealsense2"]
    if require_motion_stack:
        modules.extend(["unitree_sdk2py", "unitree_sdk2py.core.channel"])
    else:
        logger.info("观察模式跳过 Unitree 运动 SDK 检查")
    import_results = [_check_import(module, logger) for module in modules]
    ok = all(import_results)
    interfaces = [name for _, name in socket.if_nameindex()]
    if not require_motion_stack:
        logger.info("观察模式不使用运动网卡 | configured=%s | available=%s", interface, interfaces)
    elif interface not in interfaces:
        logger.error("找不到配置网卡 | expected=%s | available=%s", interface, interfaces)
        ok = False
    else:
        logger.info("网卡检查通过 | interface=%s", interface)
    if platform.system() != "Linux":
        logger.warning("当前不是 Linux；真实项目应在机器狗 Ubuntu 中运行")
    events.write("preflight_finished", success=ok, interface=interface, interfaces=interfaces)
    return ok


def motion_gate(cfg: Dict[str, Any], args: argparse.Namespace, logger: logging.Logger) -> bool:
    safety = cfg["safety"]
    first_trial_override = bool(safety.get("allow_uncalibrated_first_trial", False))
    checks = {
        "命令行 --enable-motion": bool(args.enable_motion),
        "配置 motion_enabled_in_config": bool(safety["motion_enabled_in_config"]),
        "深度已校验或允许首次试跑": bool(safety["depth_distance_verified"]) or first_trial_override,
        "相机偏移已测量或允许估算": bool(safety["camera_offset_measured"]) or first_trial_override,
        "启用自动绕行": bool(cfg.get("orbit", {}).get("enabled", False)),
        "确认字符串正确": args.confirm_motion == safety["motion_confirmation_text"],
    }
    for name, passed in checks.items():
        logger.info("运动安全门 | %-28s | %s", name, "PASS" if passed else "BLOCK")
    enabled = all(checks.values())
    if not enabled:
        logger.warning("观察模式：运动接口不会初始化，也不会发送任何运动命令")
    else:
        if first_trial_override and (
            not bool(safety["depth_distance_verified"])
            or not bool(safety["camera_offset_measured"])
        ):
            logger.warning(
                "首次试跑覆盖已启用：深度尚未卷尺校验，相机前端偏移使用配置估算 %.3fm",
                float(cfg["control"]["camera_to_robot_front_m"]),
            )
        logger.warning("所有运动安全门已通过：即将启用真实运动")
    return enabled


def run(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    if args.interface:
        cfg["robot"]["network_interface"] = args.interface
    logger, events, runtime = setup_logging(cfg["app"]["runtime_dir"], cfg["app"]["log_level"])
    interface = cfg["robot"]["network_interface"]
    camera: Optional[RealSenseWorker] = None
    state_worker: Optional[RobotStateWorker] = None
    motion: Optional[SportMotionClient] = None
    stop_event = threading.Event()

    def request_stop(signum: int, _frame: Any) -> None:
        logger.warning("收到退出信号 | signal=%s", signum)
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        logger.info("启动 %s v%s | config=%s", cfg["app"]["name"], __version__, cfg["_config_path"])
        log_stage(logger, events, 1, 6, "检查 Python、D435i 模块、Unitree SDK 和网卡")
        if not run_preflight(cfg, interface, bool(args.enable_motion), logger, events):
            logger.error("环境检查未通过，停止启动；请从上方第一条 ERROR 开始处理")
            return 2
        if args.check_only:
            logger.info("--check-only 完成：没有连接 D435i 或运动接口")
            return 0

        log_stage(logger, events, 2, 6, "检查运动安全门")
        motion_enabled = motion_gate(cfg, args, logger)

        log_stage(logger, events, 3, 6, "按需初始化 Unitree 运动通信")
        if motion_enabled:
            UnitreeContext.initialize(int(cfg["robot"]["dds_domain_id"]), interface, logger)
            state_worker = RobotStateWorker(cfg["robot"], logger)
            state_worker.start()
        else:
            logger.info("观察模式跳过 Unitree DDS 初始化；不会创建运动客户端")

        log_stage(logger, events, 4, 6, "启动 D435i 对齐彩色与深度采集")
        camera = RealSenseWorker(cfg["camera"], logger)
        camera.start()

        log_stage(logger, events, 5, 6, "初始化红色目标与深度测距器")
        detector = RedTargetDetector(cfg["detector"], cfg["depth"], logger)
        controller = ExtinguisherOrbitController(cfg, logger, motion_allowed=motion_enabled)
        motion_started_at: Optional[float] = None
        if motion_enabled:
            motion = SportMotionClient(float(cfg["robot"]["sdk_timeout_s"]), logger)
            countdown = int(cfg["safety"]["arming_countdown_s"])
            logger.warning("真实运动将在 %d 秒后解锁；按 Ctrl+C 可取消", countdown)
            events.write("motion_arming_started", countdown_s=countdown)
            for remaining in range(countdown, 0, -1):
                if stop_event.is_set():
                    logger.warning("运动解锁已由用户取消")
                    return 0
                logger.warning("运动解锁倒计时 | remaining=%ds", remaining)
                motion.stop()
                time.sleep(1.0)
            motion_started_at = time.monotonic()
            logger.warning(
                "真实运动已经解锁 | max_runtime=%.1fs | stop_distance=%.3fm",
                float(cfg["safety"]["max_motion_runtime_s"]),
                float(cfg["control"]["stop_distance_front_m"]),
            )
            events.write(
                "motion_armed",
                max_runtime_s=float(cfg["safety"]["max_motion_runtime_s"]),
                stop_distance_m=float(cfg["control"]["stop_distance_front_m"]),
            )

        log_stage(logger, events, 6, 6, "进入实时循环")
        latest_detection: Optional[Detection] = None
        range_reading: Optional[RangeReading] = None
        last_camera_id = -1
        last_status = 0.0
        last_image_save = 0.0
        last_state: Optional[ControlState] = None
        period = 1.0 / float(cfg["app"]["control_rate_hz"])
        image_path = runtime / "latest_annotated.jpg"
        startup_deadline = time.monotonic() + float(cfg["app"]["startup_sensor_timeout_s"])
        stopped_since: Optional[float] = None
        completion_stop_sent = False

        while not stop_event.is_set():
            loop_start = time.monotonic()
            camera_item = camera.latest()
            if camera_item is not None and camera_item[0] != last_camera_id:
                frame_id, frame_time, frame, depth_m = camera_item
                latest_detection, range_reading, annotated = detector.process(
                    frame, depth_m, frame_time, camera.intrinsics,
                )
                last_camera_id = frame_id
                if loop_start - last_image_save >= float(cfg["app"]["annotated_frame_interval_s"]):
                    if detector.save_image(str(image_path), annotated):
                        last_image_save = loop_start
                    else:
                        logger.warning("标注图保存失败 | path=%s", image_path)

            pose = state_worker.latest() if state_worker is not None else None
            command = controller.decide(loop_start, latest_detection, range_reading, pose)

            if command.state != last_state:
                logger.warning(
                    "状态切换 | %s -> %s | reason=%s | gap=%s",
                    last_state.value if last_state else "NONE", command.state.value, command.reason,
                    "{:.3f}m".format(command.front_gap_m) if command.front_gap_m is not None else "N/A",
                )
                events.write(
                    "state_transition",
                    previous=last_state.value if last_state else None,
                    current=command.state.value,
                    reason=command.reason,
                    front_gap_m=command.front_gap_m,
                )
                last_state = command.state

            if motion is not None:
                try:
                    if command.state == ControlState.SAFE_STOP:
                        motion.stop()
                        events.write("safe_stop", reason=command.reason)
                        return 5
                    elif command.state == ControlState.COMPLETE:
                        motion.move(command.vx, command.vy, command.yaw_rate)
                        if (
                            not completion_stop_sent
                            and abs(command.vx) < 0.01
                            and abs(command.vy) < 0.01
                            and abs(command.yaw_rate) < 0.01
                        ):
                            motion.stop()
                            completion_stop_sent = True
                    elif command.vx == 0.0 and command.vy == 0.0 and command.yaw_rate == 0.0:
                        motion.move(0.0, 0.0, 0.0)
                    else:
                        motion.move(command.vx, command.vy, command.yaw_rate)
                except Exception as exc:
                    logger.exception("发送运动命令失败，立即尝试停车 | error=%s", exc)
                    events.write("motion_error", error=str(exc))
                    motion.stop()
                    stop_event.set()

            if motion is not None and command.state == ControlState.COMPLETE:
                if stopped_since is None:
                    stopped_since = loop_start
                    logger.warning(
                        "一周环绕完成 | front_gap=%s | 将保持停车 %.1fs 后退出",
                        "{:.3f}m".format(command.front_gap_m) if command.front_gap_m is not None else "N/A",
                        float(cfg["safety"]["stop_hold_before_exit_s"]),
                    )
                    events.write("orbit_completed", front_gap_m=command.front_gap_m, progress_rad=controller.orbit_progress_rad)
                elif loop_start - stopped_since >= float(cfg["safety"]["stop_hold_before_exit_s"]):
                    logger.info("停车保持完成，任务成功结束")
                    events.write("mission_completed", front_gap_m=command.front_gap_m, progress_rad=controller.orbit_progress_rad)
                    return 0
            elif command.state != ControlState.COMPLETE:
                stopped_since = None

            if motion_started_at is not None:
                motion_elapsed = loop_start - motion_started_at
                if motion_elapsed >= float(cfg["safety"]["max_motion_runtime_s"]):
                    logger.error("超过最长运动时间，任务终止并停车 | elapsed=%.1fs", motion_elapsed)
                    events.write("motion_timeout", elapsed_s=motion_elapsed)
                    return 4

            if loop_start - last_status >= float(cfg["app"]["status_interval_s"]):
                depth_age = loop_start - range_reading.timestamp if range_reading else None
                camera_age = loop_start - latest_detection.timestamp if latest_detection else None
                details = controller.details
                target_world = details.get("target_world")
                visible = bool(details.get("visible", False))
                lost_age = details.get("lost_age_s")
                bearing = details.get("bearing_rad")
                progress = details.get("progress_rad", 0.0)
                logger.info(
                    "STATUS | mode=%s | state=%s | pose=%s | camera_age=%s | target=%s | raw_target=%s | error=%s | bearing=%s | depth_age=%s | target_depth=%s | depth_pixels=%s | front_gap=%s | lost_age=%s | progress_deg=%.1f | target_world=%s | cmd=(vx=%.3f,vy=%.3f,yaw=%.3f) | reason=%s",
                    "MOTION" if motion is not None else "OBSERVE",
                    command.state.value,
                    "OK" if pose is not None and pose.valid else "N/A",
                    "{:.3f}s".format(camera_age) if camera_age is not None else "N/A",
                    visible,
                    latest_detection.raw_found if latest_detection else False,
                    "{:+.3f}".format(latest_detection.center_error) if latest_detection else "N/A",
                    "{:+.3f}rad".format(bearing) if bearing is not None else "N/A",
                    "{:.3f}s".format(depth_age) if depth_age is not None else "N/A",
                    "{:.3f}m".format(range_reading.distance_m) if range_reading and range_reading.distance_m is not None else "N/A",
                    range_reading.point_count if range_reading else 0,
                    "{:.3f}m".format(command.front_gap_m) if command.front_gap_m is not None else "N/A",
                    "{:.3f}s".format(lost_age) if lost_age is not None and math.isfinite(float(lost_age)) else "N/A",
                    math.degrees(float(progress)),
                    target_world,
                    command.vx, command.vy, command.yaw_rate, command.reason,
                )
                events.write(
                    "status",
                    mode="MOTION" if motion is not None else "OBSERVE",
                    state=command.state.value,
                    target=latest_detection.found if latest_detection else False,
                    raw_target=latest_detection.raw_found if latest_detection else False,
                    center_error=latest_detection.center_error if latest_detection else None,
                    bearing_rad=bearing,
                    target_depth_m=range_reading.distance_m if range_reading else None,
                    depth_pixels=range_reading.point_count if range_reading else 0,
                    front_gap_m=command.front_gap_m,
                    target_visible=visible,
                    target_lost_s=lost_age if lost_age is not None and math.isfinite(float(lost_age)) else None,
                    orbit_progress_rad=progress,
                    target_world=target_world,
                    pose_x_m=pose.x_m if pose else None,
                    pose_y_m=pose.y_m if pose else None,
                    pose_yaw_rad=pose.yaw_rad if pose else None,
                    command_vx=command.vx,
                    command_vy=command.vy,
                    command_yaw=command.yaw_rate,
                    reason=command.reason,
                )
                last_status = loop_start

            if loop_start > startup_deadline and (
                latest_detection is None
                or range_reading is None
                or (motion is not None and pose is None)
            ):
                logger.error(
                    "传感器启动超时 | color=%s | depth=%s | pose=%s | camera_error=%s | pose_error=%s",
                    latest_detection is not None, range_reading is not None, pose is not None,
                    camera.error, state_worker.error if state_worker is not None else None,
                )
                return 3

            elapsed = time.monotonic() - loop_start
            if elapsed < period:
                time.sleep(period - elapsed)

        return 0
    except ConfigError:
        raise
    except Exception as exc:
        if 'logger' in locals():
            logger.exception("程序异常退出 | error=%s", exc)
            events.write("fatal_error", error=str(exc))
        return 1
    finally:
        if motion is not None:
            logger.warning("退出清理：发送 StopMove")
            try:
                motion.stop()
            except Exception:
                logger.exception("退出清理时 StopMove 失败")
        if state_worker is not None:
            state_worker.stop()
        if camera is not None:
            camera.stop()
        if 'events' in locals():
            events.write("shutdown_complete")
            events.close()
        if 'logger' in locals():
            logger.info("程序已安全退出")


def main() -> int:
    args = build_parser().parse_args()
    try:
        return run(args)
    except ConfigError as exc:
        print("配置错误: {}".format(exc), file=sys.stderr)
        return 2
