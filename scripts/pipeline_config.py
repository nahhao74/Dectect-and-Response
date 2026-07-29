#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ipaddress
import math
import shlex
from pathlib import Path
from typing import Any

import yaml


def load_config(path: Path) -> dict[str, Any]:
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if config.get("schema_version") != 1:
        raise ValueError("pipeline config schema_version must be 1")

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

    wind = config["simulation"]["wind"]
    maximum = float(wind["maximum_force_n"])
    force = wind.get("force_override_n")
    if not math.isfinite(maximum) or maximum <= 0.0:
        raise ValueError("maximum_force_n must be positive")
    if force is not None and not 0.0 < float(force) <= maximum:
        raise ValueError("force_override_n must be within (0, maximum_force_n]")
    direction = wind.get("direction_override_deg")
    if direction is not None and not math.isfinite(float(direction)):
        raise ValueError("direction_override_deg must be finite or null")
    exponent = float(config["aegis"].get("moving_confidence_exponent", 1.0))
    if not math.isfinite(exponent) or not 0.0 < exponent <= 1.0:
        raise ValueError("moving_confidence_exponent must be in (0, 1]")
    feedback_gain = float(
        config["aegis"].get("moving_velocity_feedback_gain_s_inv", 0.0)
    )
    if not math.isfinite(feedback_gain) or feedback_gain < 0.0:
        raise ValueError("moving_velocity_feedback_gain_s_inv must be non-negative")
    return config


def shell_environment(config: dict[str, Any]) -> dict[str, Any]:
    network = config["network"]
    wind = config["simulation"]["wind"]
    runtime = config["runtime"]
    aura = config["aura"]
    wise = config["wise"][str(runtime["mode"]).lower()]
    aegis = config["aegis"]
    moving_binary_confidence = bool(aegis.get("moving_binary_confidence", False))
    values = {
        "ROS_DOMAIN_ID": network["ros_domain_id"],
        "AURA_DOMAIN_ID": network["ros_domain_id"],
        "AURA_AGENT_IP": network["udp4"]["agent_ip"],
        "AURA_AGENT_PORT": network["udp4"]["agent_port"],
        "PIPELINE_KILL_EXISTING": int(bool(runtime["kill_existing_processes"])),
        "PIPELINE_MODE": str(runtime["mode"]).upper(),
        "PIPELINE_PROFILE": runtime["profile"],
        "PIPELINE_STAGE": runtime["stage"],
        "PIPELINE_SCENARIO_DIR": runtime["scenario_dir"],
        "AURA_ARTIFACTS_DIR": aura["artifacts_dir"],
        "AURA_HOVER_PERSISTENT_HOLD_MAX_S": aura["hover_persistent_hold_max_s"],
        "WISE_OBSERVER": wise["observer"],
        "WISE_HGDO_EPSILON": wise["hgdo_epsilon"],
        "WISE_UIO_BANDWIDTH_RAD_S": wise["uio_bandwidth_rad_s"],
        "AEGIS_MAX_COMPENSATION_M_S2": aegis["maximum_compensation_m_s2"],
        "AEGIS_HOVER_GAIN": aegis["hover_gain"],
        "AEGIS_MOVING_GAIN": aegis["moving_gain"],
        "AEGIS_MOVING_FAST_GAIN": aegis["moving_fast_gain"],
        "AEGIS_MOVING_FAST_DURATION_S": aegis["moving_fast_duration_s"],
        "AEGIS_MOVING_REARM_CLEAR_S": aegis["moving_rearm_clear_s"],
        "AEGIS_MOVING_BINARY_CONFIDENCE": int(moving_binary_confidence),
        "AEGIS_MOVING_CONFIDENCE_EXPONENT": aegis.get(
            "moving_confidence_exponent", 1.0,
        ),
        "AEGIS_MOVING_VELOCITY_FEEDBACK_GAIN_S_INV": aegis.get(
            "moving_velocity_feedback_gain_s_inv", 0.0,
        ),
    }
    for mode_name, mode_config in config["wise"].items():
        prefix = f"WISE_{mode_name.upper()}"
        values[f"{prefix}_OBSERVER"] = mode_config["observer"]
        values[f"{prefix}_HGDO_EPSILON"] = mode_config["hgdo_epsilon"]
        values[f"{prefix}_UIO_BANDWIDTH_RAD_S"] = mode_config[
            "uio_bandwidth_rad_s"
        ]
    for source, target in (
        ("drag_xy_s_inv", "WISE_MOVING_DRAG_XY_S_INV"),
        ("hgdo_output_gain", "WISE_MOVING_HGDO_OUTPUT_GAIN"),
        ("uio_output_gain", "WISE_MOVING_UIO_OUTPUT_GAIN"),
    ):
        if source in wise:
            values[target] = wise[source]
    if wind.get("force_override_n") is not None:
        values["AURA_WIND_FORCE_N"] = wind["force_override_n"]
    if wind.get("direction_override_deg") is not None:
        values["AURA_WIND_DIRECTION_DEG"] = wind["direction_override_deg"]
    return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "config", nargs="?", type=Path,
        default=Path(__file__).resolve().parents[1] / "config/pipeline_runtime.yaml",
    )
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    config = load_config(args.config.resolve())
    if args.check:
        print(f"PIPELINE_CONFIG_PASS: {args.config.resolve()}")
        return
    for key, value in shell_environment(config).items():
        print(f"export {key}={shlex.quote(str(value))}")


if __name__ == "__main__":
    main()
