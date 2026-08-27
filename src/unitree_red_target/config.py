from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List


class ConfigError(ValueError):
    pass


def load_config(path: str) -> Dict[str, Any]:
    config_path = Path(path).expanduser().resolve()
    if not config_path.is_file():
        raise ConfigError("配置文件不存在: {}".format(config_path))
    try:
        data = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ConfigError("无法读取配置文件 {}: {}".format(config_path, exc))
    validate_config(data)
    data["_config_path"] = str(config_path)
    return data


def validate_config(cfg: Dict[str, Any]) -> None:
    required = ["app", "robot", "camera", "detector", "depth", "lidar", "control", "safety"]
    missing = [name for name in required if name not in cfg]
    if missing:
        raise ConfigError("配置缺少字段: {}".format(", ".join(missing)))

    errors: List[str] = []
    rate = float(cfg["app"].get("control_rate_hz", 0))
    if rate <= 0:
        errors.append("app.control_rate_hz 必须大于 0")

    stop = float(cfg["control"].get("stop_distance_front_m", 0))
    if not 0.2 <= stop <= 2.0:
        errors.append("control.stop_distance_front_m 必须在 0.2 到 2.0 米之间")

    for key in ("far_speed_mps", "medium_speed_mps", "creep_speed_mps"):
        value = float(cfg["control"].get(key, -1))
        if not 0 <= value <= 0.30:
            errors.append("control.{} 必须在 0 到 0.30 m/s 之间".format(key))

    lateral_speed = float(cfg["control"].get("max_lateral_speed_mps", -1))
    min_lateral_speed = float(cfg["control"].get("min_lateral_speed_mps", -1))
    if not 0 < lateral_speed <= 0.30:
        errors.append("control.max_lateral_speed_mps 必须在 0 到 0.30 m/s 之间")
    if not 0 < min_lateral_speed <= lateral_speed:
        errors.append("control.min_lateral_speed_mps 必须大于 0 且不超过横移上限")
    lateral_gain = float(cfg["control"].get("lateral_gain_mps_per_error", -1))
    if not 0 < lateral_gain <= 2.0:
        errors.append("control.lateral_gain_mps_per_error 必须在 0 到 2.0 之间")
    if float(cfg["control"].get("lateral_sign", 0)) not in (-1.0, 1.0):
        errors.append("control.lateral_sign 必须是 -1.0 或 1.0")

    percentile = float(cfg["depth"].get("distance_percentile", -1))
    if not 0 <= percentile <= 100:
        errors.append("depth.distance_percentile 必须在 0 到 100 之间")

    if cfg["camera"].get("source") != "realsense_d435i":
        errors.append("camera.source 当前必须是 realsense_d435i")
    if int(cfg["depth"].get("min_valid_pixels", 0)) < 20:
        errors.append("depth.min_valid_pixels 不能小于 20")
    if int(cfg["depth"].get("min_stable_frames", 0)) < 2:
        errors.append("depth.min_stable_frames 不能小于 2")
    camera_offset = float(cfg["control"].get("camera_to_robot_front_m", -1))
    if not 0 <= camera_offset <= 0.50:
        errors.append("control.camera_to_robot_front_m 必须在 0 到 0.50 米之间")

    max_runtime = float(cfg["safety"].get("max_motion_runtime_s", 0))
    if not 5 <= max_runtime <= 300:
        errors.append("safety.max_motion_runtime_s 必须在 5 到 300 秒之间")

    countdown = int(cfg["safety"].get("arming_countdown_s", -1))
    if not 3 <= countdown <= 30:
        errors.append("safety.arming_countdown_s 必须在 3 到 30 秒之间")

    stop_hold = float(cfg["safety"].get("stop_hold_before_exit_s", -1))
    if not 1 <= stop_hold <= 30:
        errors.append("safety.stop_hold_before_exit_s 必须在 1 到 30 秒之间")

    posture_warn = float(cfg["safety"].get("posture_warn_deg", -1))
    posture_hard = float(cfg["safety"].get("posture_hard_deg", -1))
    if not 0 < posture_warn < posture_hard <= 60:
        errors.append("safety.posture_warn_deg 和 posture_hard_deg 必须满足 0 < warn < hard <= 60")

    alignment_timeout = float(cfg["safety"].get("alignment_response_timeout_s", 0))
    if not 1 <= alignment_timeout <= 10:
        errors.append("safety.alignment_response_timeout_s 必须在 1 到 10 秒之间")
    direction_pause = float(cfg["safety"].get("direction_change_pause_s", -1))
    if not 0 <= direction_pause <= 5:
        errors.append("safety.direction_change_pause_s 必须在 0 到 5 秒之间")

    orbit = cfg.get("orbit", {})
    if not isinstance(orbit, dict):
        errors.append("orbit 必须是对象")
        orbit = {}
    if bool(orbit.get("enabled", False)):
        direction = float(orbit.get("direction", 0))
        if direction not in (-1.0, 1.0):
            errors.append("orbit.direction 必须是 -1.0 或 1.0")
        nominal = float(orbit.get("nominal_clearance_m", -1))
        preferred_min = float(orbit.get("preferred_clearance_min_m", -1))
        preferred_max = float(orbit.get("preferred_clearance_max_m", -1))
        hard_min = float(orbit.get("hard_min_clearance_m", -1))
        if not 0.2 <= nominal <= 2.0:
            errors.append("orbit.nominal_clearance_m 必须在 0.2 到 2.0 米之间")
        if not 0.2 <= hard_min <= preferred_min <= preferred_max <= 2.5:
            errors.append("orbit 距离带必须满足 0.2 <= hard_min <= preferred_min <= preferred_max <= 2.5")
        orbit_speed = float(orbit.get("orbit_speed_mps", -1))
        if not 0.02 <= orbit_speed <= 0.5:
            errors.append("orbit.orbit_speed_mps 必须在 0.02 到 0.50 m/s 之间")
        max_orbit = float(orbit.get("max_orbit_speed_mps", -1))
        if not orbit_speed <= max_orbit <= 0.5:
            errors.append("orbit.max_orbit_speed_mps 必须不小于 orbit.orbit_speed_mps 且不超过 0.50 m/s")
        max_yaw = float(orbit.get("max_yaw_rate_rps", -1))
        if not 0.05 <= max_yaw <= 1.5:
            errors.append("orbit.max_yaw_rate_rps 必须在 0.05 到 1.5 rad/s 之间")
        blind = [float(orbit.get(name, -1)) for name in ("full_speed_blind_s", "reduced_speed_blind_s", "final_blind_stop_s")]
        if not 0 <= blind[0] <= blind[1] <= blind[2] <= 30:
            errors.append("orbit 目标丢失时间阈值必须递增且不超过 30 秒")
        for name in ("max_linear_accel_mps2", "max_lateral_accel_mps2", "max_yaw_accel_rps2"):
            if float(orbit.get(name, -1)) <= 0:
                errors.append("orbit.{} 必须大于 0".format(name))

    axes = [cfg["lidar"].get(name) for name in ("forward_axis", "left_axis", "up_axis")]
    if sorted(axes) != ["x", "y", "z"]:
        errors.append("雷达 forward/left/up 三个轴必须分别使用 x、y、z，且不能重复")

    if errors:
        raise ConfigError("; ".join(errors))
