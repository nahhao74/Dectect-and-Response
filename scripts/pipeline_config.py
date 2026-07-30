#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ipaddress
import math
import shlex
from pathlib import Path
from typing import Any

import yaml


def _finite(value: Any, name: str, *, positive: bool = False) -> float:
    number = float(value)
    if not math.isfinite(number) or (positive and number <= 0.0):
        qualifier = "positive and " if positive else ""
        raise ValueError(f"{name} must be {qualifier}finite")
    return number


def _path(value: Any, module_root: Path) -> Path:
    path = Path(str(value)).expanduser()
    return (path if path.is_absolute() else module_root / path).resolve()


def load_config(path: Path) -> dict[str, Any]:
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if config.get("schema_version") != 2:
        raise ValueError("pipeline config schema_version must be 2")

    network = config["network"]
    domain = int(network["ros_domain_id"])
    if not 0 <= domain <= 232:
        raise ValueError("ros_domain_id must be in [0, 232]")
    ipaddress.IPv4Address(network["udp4"]["agent_ip"])
    port = int(network["udp4"]["agent_port"])
    if not 1 <= port <= 65535:
        raise ValueError("agent_port must be in [1, 65535]")

    mode = str(config["runtime"]["mode"]).upper()
    if mode not in {"HOVER", "MOVING"}:
        raise ValueError("runtime.mode must be HOVER or MOVING")
    if str(config["aura"]["mode_manager"]["startup_mode"]).upper() not in {
        "HOVER", "MOVING",
    }:
        raise ValueError("aura.mode_manager.startup_mode is invalid")
    if config["aura"]["moving_detector"]["confirmation"] != "2_of_3":
        raise ValueError("AURA MOVING confirmation must remain 2_of_3")

    wind = config["simulation"]["wind"]
    maximum = _finite(wind["maximum_force_n"], "maximum_force_n", positive=True)
    force = wind.get("force_override_n")
    if force is not None and not 0.0 < _finite(force, "force_override_n") <= maximum:
        raise ValueError("force_override_n must be within (0, maximum_force_n]")
    capability = config["simulation"]["capability_test"]
    for name in (
        "maximum_force_n", "rise_seconds", "position_error_threshold_m",
        "motor_headroom_threshold", "px4_tilt_limit_deg",
        "soft_abort_tilt_deg",
    ):
        _finite(capability[name], f"capability_test.{name}", positive=True)
    directions = capability["directions_deg"]
    if not isinstance(directions, list) or not directions:
        raise ValueError("capability_test.directions_deg must be a non-empty list")
    for direction in directions:
        _finite(direction, "capability_test.directions_deg")
    tilt_limit = int(capability["px4_tilt_limit_deg"])
    if tilt_limit != float(capability["px4_tilt_limit_deg"]) or not 45 <= tilt_limit <= 60:
        raise ValueError("capability_test.px4_tilt_limit_deg must be an integer in [45, 60]")
    if float(capability["soft_abort_tilt_deg"]) >= tilt_limit:
        raise ValueError("capability soft-abort tilt must be below the PX4 tilt limit")
    strong_wind = config["simulation"]["strong_wind_test"]
    force_levels = strong_wind["force_levels_n"]
    if not isinstance(force_levels, list) or not force_levels:
        raise ValueError("strong_wind_test.force_levels_n must be a non-empty list")
    for force_level in force_levels:
        _finite(force_level, "strong_wind_test.force_levels_n", positive=True)
    if int(strong_wind["seed_offset"]) < 0:
        raise ValueError("strong_wind_test.seed_offset must be non-negative")
    for name in (
        "turbulence_parallel_fraction", "turbulence_cross_fraction",
        "torque_lever_arm_m",
    ):
        if _finite(strong_wind[name], f"strong_wind_test.{name}") < 0.0:
            raise ValueError(f"strong_wind_test.{name} must be non-negative")
    if max(
        float(strong_wind["turbulence_parallel_fraction"]),
        float(strong_wind["turbulence_cross_fraction"]),
    ) > 0.5 or float(strong_wind["torque_lever_arm_m"]) > 0.2:
        raise ValueError("strong_wind_test realism exceeds the safety envelope")
    for group, names in (
        (wind, ("direction_override_deg",)),
        (config["simulation"]["motion"], (
            "vx_override_m_s", "vy_override_m_s", "yaw_rate_override_rad_s",
            "settle_override_s", "evaluate_override_s", "recovery_override_s",
        )),
    ):
        for name in names:
            if group.get(name) is not None:
                _finite(group[name], name)
    for name in ("settle_override_s", "evaluate_override_s", "recovery_override_s"):
        value = config["simulation"]["motion"].get(name)
        if value is not None and float(value) <= 0.0:
            raise ValueError(f"{name} must be positive when set")

    positive_values = {
        "simulation.rates.control_hz": config["simulation"]["rates"]["control_hz"],
        "simulation.rates.command_hz": config["simulation"]["rates"]["command_hz"],
        "simulation.rates.wrench_hz": config["simulation"]["rates"]["wrench_hz"],
        "simulation.rates.state_log_hz": config["simulation"]["rates"]["state_log_hz"],
        "wise.update_hz": config["wise"]["update_hz"],
        "wise.maximum_input_age_s": config["wise"]["maximum_input_age_s"],
        "aegis.update_hz": config["aegis"]["update_hz"],
        "aegis.maximum_compensation_m_s2": config["aegis"]["maximum_compensation_m_s2"],
        "visualization.live_plot_refresh_ms": config["simulation"]["visualization"]["live_plot_refresh_ms"],
    }
    for mode_name in ("hover", "moving"):
        values = config["wise"][mode_name]
        if str(values["observer"]).upper() not in {"HGDO", "UIO"}:
            raise ValueError(f"wise.{mode_name}.observer must be HGDO or UIO")
        for name, value in values["hgdo"].items():
            positive_values[f"wise.{mode_name}.hgdo.{name}"] = value
        for name, value in values["uio"].items():
            positive_values[f"wise.{mode_name}.uio.{name}"] = value
    positive_values["wise.moving.drag_xy_s_inv"] = config["wise"]["moving"][
        "drag_xy_s_inv"
    ]
    for detector_name in ("hover_detector", "moving_detector"):
        for name, value in config["aura"][detector_name].items():
            if name != "confirmation":
                positive_values[f"aura.{detector_name}.{name}"] = value
    for name in (
        "hover_gain", "moving_gain", "moving_fast_gain",
        "moving_fast_duration_s", "moving_rearm_clear_s",
        "moving_velocity_integral_limit_m",
        "moving_velocity_derivative_filter_tau_s",
        "disagreement_limit_m_s2", "observer_norm_limit_m_s2", "stale_limit_s",
        "confidence_rise_per_s", "confidence_fall_per_s",
        "acceleration_axis_limit_m_s2", "acceleration_norm_limit_m_s2",
        "acceleration_rate_limit_m_s3",
        "acceleration_fall_rate_limit_m_s3",
    ):
        positive_values[f"aegis.{name}"] = config["aegis"][name]
    for name, value in positive_values.items():
        _finite(value, name, positive=True)

    exponent = _finite(
        config["aegis"]["moving_confidence_exponent"],
        "moving_confidence_exponent", positive=True,
    )
    if exponent > 1.0:
        raise ValueError("moving_confidence_exponent must be in (0, 1]")
    feedback = _finite(
        config["aegis"]["moving_velocity_feedback_gain_s_inv"],
        "moving_velocity_feedback_gain_s_inv",
    )
    if feedback < 0.0:
        raise ValueError("moving_velocity_feedback_gain_s_inv must be non-negative")
    integral_gain = _finite(
        config["aegis"]["moving_velocity_integral_gain_s2_inv"],
        "moving_velocity_integral_gain_s2_inv",
    )
    if integral_gain < 0.0:
        raise ValueError("moving_velocity_integral_gain_s2_inv must be non-negative")
    derivative_gain = _finite(
        config["aegis"]["moving_velocity_derivative_gain"],
        "moving_velocity_derivative_gain",
    )
    if derivative_gain < 0.0:
        raise ValueError("moving_velocity_derivative_gain must be non-negative")
    for name in ("observer_quality_min", "single_observer_agreement", "filter_alpha"):
        value = _finite(config["aegis"][name], f"aegis.{name}")
        if not 0.0 <= value <= 1.0:
            raise ValueError(f"aegis.{name} must be in [0, 1]")
    mode_manager = config["aura"]["mode_manager"]
    if float(mode_manager["moving_min_speed_m_s"]) <= float(
        mode_manager["hover_max_speed_m_s"]
    ):
        raise ValueError("AURA MOVING speed threshold must exceed HOVER threshold")
    if min(int(mode_manager["enter_samples"]), int(mode_manager["exit_samples"])) < 1:
        raise ValueError("AURA mode hysteresis samples must be positive")
    return config


def materialize_aura_config(
    config: dict[str, Any], module_root: Path, destination: Path,
) -> Path:
    base_path = module_root / "1_AURA/config/aura_collection.yaml"
    document = yaml.safe_load(base_path.read_text(encoding="utf-8")) or {}
    paths = config["paths"]
    vehicle = config["simulation"]["vehicle"]
    rates = config["simulation"]["rates"]
    collection = config["simulation"]["collection"]
    safety = config["simulation"]["safety"]
    workspace = _path(paths["workspace_root"], module_root)
    document.update({
        "project_root": str(module_root / "1_AURA"),
        "model_name": vehicle["model_name"],
        "px4_sim_model": vehicle["px4_sim_model"],
        "vehicle_mass_kg": vehicle["vehicle_mass_kg"],
        "payload_mass_kg": vehicle["payload_mass_kg"],
        "sensor_calibration_policy": vehicle["sensor_calibration_policy"],
        "expected_timestamp_domain": vehicle["expected_timestamp_domain"],
        "coordinate_frame_contract": vehicle["coordinate_frame_contract"],
        "ros_domain_id": config["network"]["ros_domain_id"],
        "px4_dir": str(_path(paths["px4_root"], module_root)),
        "workspace": str(workspace),
        "data_root": str(module_root / "1_AURA/data"),
        "runtime_root": str(_path(paths["runtime_root"], module_root)),
        "stack_runtime_root": str(_path(paths["stack_runtime_root"], module_root)),
        "campaign_profile": config["runtime"]["profile"],
        "control_hz": rates["control_hz"],
        "command_hz": rates["command_hz"],
        "wrench_hz": rates["wrench_hz"],
        "state_log_hz": rates["state_log_hz"],
        "takeoff_altitude_m": vehicle["takeoff_altitude_m"],
        "operating_radius_m": vehicle["operating_radius_m"],
        "stop_stack_between_stages": collection["stop_stack_between_stages"],
        "restore_power_profile": collection["restore_power_profile"],
        "require_performance_profile": collection["require_performance_profile"],
        "headless": collection["headless"],
        "progress_interval_s": collection["progress_interval_s"],
    })
    collector = document["collector"]
    for name in (
        "buffer_rows", "flush_period_s", "prestream_seconds", "ready_timeout_s",
        "offboard_timeout_s", "preflight_timeout_s", "arm_timeout_s",
        "takeoff_timeout_s", "landing_timeout_s", "disarm_timeout_s",
        "recenter_timeout_s", "recenter_horizontal_tolerance_m",
        "recenter_vertical_tolerance_m", "recenter_speed_tolerance_m_s",
    ):
        collector[name] = collection[name]
    collector["recenter_between_scenarios"] = int(
        bool(collection["recenter_between_scenarios"])
    )
    for name, value in safety.items():
        collector[name] = int(bool(value)) if name == "require_actuator_telemetry" else value
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return destination.resolve()


def shell_environment(
    config: dict[str, Any], module_root: Path, aura_config_path: Path,
) -> dict[str, Any]:
    network = config["network"]
    runtime = config["runtime"]
    simulation = config["simulation"]
    aura = config["aura"]
    wise = config["wise"]
    aegis = config["aegis"]
    values: dict[str, Any] = {
        "PX4_DIR": str(_path(config["paths"]["px4_root"], module_root)),
        "PX4_AUTOPILOT_DIR": str(_path(
            config["paths"]["px4_root"], module_root,
        )),
        "AURA_RUNTIME_ROOT": str(_path(
            config["paths"]["stack_runtime_root"], module_root,
        )),
        "ROS_DOMAIN_ID": network["ros_domain_id"],
        "AURA_DOMAIN_ID": network["ros_domain_id"],
        "AURA_AGENT_IP": network["udp4"]["agent_ip"],
        "AURA_AGENT_PORT": network["udp4"]["agent_port"],
        "AURA_COLLECTION_CONFIG": str(aura_config_path),
        "PIPELINE_KILL_EXISTING": int(bool(runtime["kill_existing_processes"])),
        "PIPELINE_MODE": str(runtime["mode"]).upper(),
        "PIPELINE_PROFILE": runtime["profile"],
        "PIPELINE_STAGE": runtime["stage"],
        "PIPELINE_SCENARIO_DIR": str(_path(runtime["scenario_dir"], module_root)),
        "PIPELINE_HOVER_REFERENCE_PREFIX": runtime["hover_reference_campaign"],
        "PIPELINE_GAZEBO_GUI": int(bool(simulation["visualization"]["gazebo_gui"])),
        "PIPELINE_LIVE_PLOT": int(bool(simulation["visualization"]["live_plot"])),
        "PIPELINE_RVIZ": int(bool(simulation["visualization"]["rviz"])),
        "PIPELINE_LIVE_PLOT_REFRESH_MS": simulation["visualization"]["live_plot_refresh_ms"],
        "AURA_ARTIFACTS_DIR": str(_path(aura["artifacts_dir"], module_root)),
        "AURA_MODEL_CONFIG": str(_path(aura["model_config"], module_root)),
        "AURA_HOVER_PERSISTENT_HOLD_MAX_S": aura["hover_persistent_hold_max_s"],
        "WISE_UPDATE_HZ": wise["update_hz"],
        "WISE_MAXIMUM_INPUT_AGE_S": wise["maximum_input_age_s"],
        "AEGIS_MAX_COMPENSATION_M_S2": aegis["maximum_compensation_m_s2"],
    }
    capability = simulation["capability_test"]
    for name, value in capability.items():
        values[f"PIPELINE_CAPABILITY_{name.upper()}"] = (
            " ".join(str(item) for item in value)
            if isinstance(value, list) else value
        )
    strong_wind = simulation["strong_wind_test"]
    values.update({
        "PIPELINE_STRONG_WIND_SCENARIO_DIR": str(_path(
            strong_wind["scenario_dir"], module_root,
        )),
        "PIPELINE_STRONG_WIND_FORCE_LEVELS_N": " ".join(
            str(item) for item in strong_wind["force_levels_n"]
        ),
        "PIPELINE_STRONG_WIND_SEED_OFFSET": int(strong_wind["seed_offset"]),
        "PIPELINE_STRONG_WIND_TURBULENCE_PARALLEL_FRACTION": strong_wind[
            "turbulence_parallel_fraction"
        ],
        "PIPELINE_STRONG_WIND_TURBULENCE_CROSS_FRACTION": strong_wind[
            "turbulence_cross_fraction"
        ],
        "PIPELINE_STRONG_WIND_TORQUE_LEVER_ARM_M": strong_wind[
            "torque_lever_arm_m"
        ],
    })
    for name, value in aura["mode_manager"].items():
        values[f"AURA_MODE_{name.upper()}"] = value
    for detector in ("hover", "moving"):
        for name, value in aura[f"{detector}_detector"].items():
            values[f"AURA_{detector.upper()}_{name.upper()}"] = value
    for mode_name in ("hover", "moving"):
        mode = wise[mode_name]
        prefix = f"WISE_{mode_name.upper()}"
        values[f"{prefix}_OBSERVER"] = str(mode["observer"]).upper()
        if "drag_xy_s_inv" in mode:
            values[f"{prefix}_DRAG_XY_S_INV"] = mode["drag_xy_s_inv"]
        for observer in ("hgdo", "uio"):
            for name, value in mode[observer].items():
                values[f"{prefix}_{observer.upper()}_{name.upper()}"] = value
    for name, value in wise["moving"]["calibration"].items():
        values[f"WISE_MOVING_CALIBRATION_{name.upper()}"] = value
    for name, value in aegis.items():
        values[f"AEGIS_{name.upper()}"] = int(value) if isinstance(value, bool) else value
    wind = simulation["wind"]
    if wind.get("force_override_n") is not None:
        values["AURA_WIND_FORCE_N"] = wind["force_override_n"]
    if wind.get("direction_override_deg") is not None:
        values["AURA_WIND_DIRECTION_DEG"] = wind["direction_override_deg"]
    for name, value in simulation["motion"].items():
        if value is not None:
            values[f"AURA_{name.upper()}"] = value
    return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "config", nargs="?", type=Path,
        default=Path(__file__).resolve().parents[1] / "config/pipeline_runtime.yaml",
    )
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    module_root = Path(__file__).resolve().parents[1]
    config = load_config(path)
    if args.check:
        print(f"PIPELINE_CONFIG_PASS: {path}")
        return
    aura_config = materialize_aura_config(
        config, module_root, Path("/tmp/detect_response_aura_collection.yaml"),
    )
    for key, value in shell_environment(config, module_root, aura_config).items():
        print(f"export {key}={shlex.quote(str(value))}")


if __name__ == "__main__":
    main()
