from __future__ import annotations

import argparse
import copy
import math
import random
from pathlib import Path
from typing import Any

import yaml

from .common import package_share

DIRECTIONS_DEG = [0, 45, 90, 135, 180, 225, 270, 315]
UNSEEN_DIRECTIONS_DEG = [22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5]
MOVING_COMMAND_PROFILES = ("constant", "trapezoid", "multisine")
MOVING_SPEEDS_M_S = (0.55, 1.0, 1.45)


def _header(split: str, count: int, assignments: dict[str, int], seed: int, intent: str) -> dict[str, Any]:
    return {
        "schema_version": 1,
        "dataset_schema_version": 7,
        "contract_versions": {
            "signal_contract": "V7",
            "runtime_mode_spec": "V7",
            "failsafe_policy": "V7",
            "solver": "BYPASSED_STAGE01_BASELINE",
        },
        "package": "aura_data_acquisition",
        "dataset_version": "AURA-current-wind-only-sparrow-6cam",
        "split": split,
        "target_vehicle": {
            "model_name": "sparrow_6cam",
            "px4_sim_model": "gz_sparrow_6cam",
            "gazebo_entity_pattern": "sparrow_6cam_<instance>",
            "nominal_base_link_mass_kg": 2.235692307692308,
            "vehicle_mass_kg": 2.3,
            "simulated_total_mass_kg": 2.3,
            "mass_breakdown_kg": {"base_link": 2.235692307692308, "four_rotors": 0.0643076923076923},
            "source": "Sparrow 6CAM current PX4/Gazebo model",
            "model_parameters_modified": True,
            "note": "Frozen Sparrow 6CAM 2.3 kg dynamics contract.",
        },
        "tuning_axes": ["vx", "vy"],
        "fixed_axes": {"vz_m_s": 0.0, "yaw_rate_rad_s": 0.0},
        "velocity_envelope_body_flu": {
            "vx_m_s": [-3.0, 3.0], "vy_m_s": [-2.5, 2.5],
            "vz_m_s": [0.0, 0.0], "yaw_rate_rad_s": [0.0, 0.0],
        },
        "horizontal_speed_norm_limit_m_s": 3.905124837953327,
        "disturbance_envelope": {
            "configured_maximum_force_n": 3.0,
            "configured_maximum_torque_nm": 0.0,
            "generated_maximum_force_n": 3.0,
            "generated_maximum_torque_nm": 0.0,
        },
        "operating_intent": intent,
        "actuator_telemetry_required": True,
        "actuator_feasibility_policy": {
            "do_not_fit_persistent_hard_saturation": True,
            "do_not_fit_unallocated_thrust_or_torque": True,
            "motor_near_upper_threshold": 0.95,
            "recommended_fit_headroom_minimum": 0.08,
        },
        "runtime_feature_policy": "observable_only_wind_no_vibration",
        "runtime_supervisor_features": [
            "reference_rate", "reference_jerk", "velocity_error", "velocity_error_rate",
            "acceleration_tracking_residual", "residual_rate", "command_age",
            "reference_transition_active", "motor_headroom", "unallocated_thrust",
            "attitude_setpoint_error", "position_controller_acceleration_setpoint",
            "individual_motor_commands",
        ],
        "lut_branch_features": {
            "hover": ["position_hold_error", "velocity_error", "acceleration_tracking_residual", "residual_rate", "motor_headroom"],
            "moving": ["reference_velocity", "reference_rate", "reference_jerk", "velocity_error", "acceleration_tracking_residual", "residual_rate", "motor_headroom"],
        },
        "topk_default_neighbors": 6,
        "expected_scenario_count": count,
        "expected_assignments": assignments,
        "generator_seed": seed,
    }


def _assignment(index: int) -> str:
    return "A" if index % 2 == 0 else "B"


def _base_scenario(index: int, prefix: str, mode: str, split_seed: int) -> dict[str, Any]:
    seed = split_seed + index * 101
    hover = mode == "HOVER"
    return {
        "id": f"{prefix}{index + 1:03d}",
        "group": f"aura_{mode.lower()}",
        "seed": seed,
        "reference_seed": seed + 1,
        "disturbance_seed": seed + 2,
        "vehicle_parameter_seed": 0,
        "assignment": _assignment(index),
        "severity": "aura_collection",
        "sample_weight": 1.0,
        "tracking_expectation": "wind_only_state_aware_identification",
        "tuning_eligible": True,
        "control_mode": "position_hold" if hover else "velocity",
        "disturbance_class": "calm",
        "supervisor_expected_mode": "idle" if hover else "tracking",
        "settle_seconds": 3.0,
        "evaluate_seconds": 12.0,
        "recovery_seconds": 4.0,
        "command_body_flu": {"vx_m_s": 0.0, "vy_m_s": 0.0, "vz_m_s": 0.0, "yaw_rate_rad_s": 0.0},
        "command_frame": "sparrow_visual_flu",
        "command_profiles": {},
        "disturbance": {"frame": "body_flu", "events": []},
        "capability_probe": {"enabled": False},
        "safety": {},
        "campaign_id": "AURA_WIND_ONLY_CURRENT",
        "pair_id": f"AURA_{prefix}_{index // 2:03d}",
        "condition_id": "calm",
        "counterfactual_role": "nominal" if hover else "command_only",
        "repeat_index": index,
        "disturbance_axis": "none",
        "force_level_n": 0.0,
        "mission_role": mode,
        "paired_reference_seed": seed + 1,
        "aura_mode": mode,
        "aura_position_error_allowance": {"base_m": 0.35, "per_force_n_m": 0.25, "maximum_m": 1.6},
        "notes": "AURA wind-only collection. Vibration is not a label or runtime target.",
    }


def _vector(magnitude: float, angle_deg: float) -> list[float]:
    angle = math.radians(angle_deg)
    return [round(magnitude * math.cos(angle), 9), round(magnitude * math.sin(angle), 9), 0.0]


def _trapezoid(duration: float = 11.0, start: float = 0.3, rise: float = 0.8, fall: float = 0.8) -> dict[str, Any]:
    return {"type": "trapezoid", "start_seconds": start, "duration_seconds": duration, "rise_seconds": rise, "fall_seconds": fall, "amplitude": 1.0}


def _multisine(seed: int, duration: float = 11.0) -> dict[str, Any]:
    phase = (seed % 17) * 0.11
    return {
        "type": "multisine", "start_seconds": 0.3, "duration_seconds": duration,
        "rise_seconds": 0.5, "fall_seconds": 0.7, "amplitude": 1.0, "normalize": True,
        "components": [
            {"frequency_hz": 0.08, "amplitude": 1.0, "phase_rad": phase},
            {"frequency_hz": 0.23, "amplitude": 0.55, "phase_rad": phase + 0.7},
            {"frequency_hz": 0.48, "amplitude": 0.25, "phase_rad": phase + 1.1},
        ],
    }


def _set_moving_command(
    scenario: dict[str, Any], speed: float, angle_deg: float, profile: str,
) -> None:
    vx, vy, _ = _vector(speed, angle_deg)
    scenario["command_body_flu"].update({"vx_m_s": vx, "vy_m_s": vy})
    if profile == "trapezoid":
        scenario["command_profiles"] = {
            axis: _trapezoid()
            for axis, value in (("vx", vx), ("vy", vy))
            if abs(value) > 1e-9
        }
    elif profile == "multisine":
        scenario["command_profiles"] = {
            axis: _multisine(scenario["reference_seed"] + offset)
            for offset, (axis, value) in enumerate((("vx", vx), ("vy", vy)))
            if abs(value) > 1e-9
        }
    elif profile != "constant":
        raise ValueError(profile)
    scenario["command_profile_kind"] = profile
    scenario["command_speed_m_s"] = speed


def build_hover_nominal() -> list[dict[str, Any]]:
    scenarios = []
    for i in range(32):
        s = _base_scenario(i, "SHN", "HOVER", 110000)
        s["group"] = "aura_hover_nominal"
        s["condition_id"] = f"hover_calm_repeat_{i:02d}"
        scenarios.append(s)
    return scenarios


def build_moving_nominal() -> list[dict[str, Any]]:
    scenarios = []
    index = 0
    for vehicle_index, vehicle in enumerate(("A", "B")):
        for profile_index, profile in enumerate(MOVING_COMMAND_PROFILES):
            for speed_index, speed in enumerate(MOVING_SPEEDS_M_S):
                for repeat in range(3):
                    direction = DIRECTIONS_DEG[
                        (vehicle_index + 3 * profile_index + 5 * speed_index + repeat) % 8
                    ]
                    pair_id = f"AURA_MOVING_TRAIN_{index:03d}"
                    s = _base_scenario(index, "SMN", "MOVING", 120000)
                    s["assignment"] = vehicle
                    s["pair_id"] = pair_id
                    _set_moving_command(s, speed, direction, profile)
                    s["command_direction_deg"] = direction
                    s["group"] = "aura_moving_nominal_command_transient"
                    s["condition_id"] = (
                        f"moving_calm_{profile}_{speed:.2f}mps_{direction:g}deg_r{repeat}"
                    )
                    scenarios.append(s)
                    index += 1
    return scenarios


def _wind_event(force: list[float], kind: str, start: float = 2.0) -> dict[str, Any]:
    if kind == "steady":
        return {"force_n": force, "torque_nm": [0.0, 0.0, 0.0], "event_start_seconds": start, "event_duration_seconds": 6.5, "rise_seconds": 0.35, "fall_seconds": 0.5, "frame": "body_flu", "disturbance_class": "wind_steady"}
    if kind == "gust":
        return {"force_n": force, "torque_nm": [0.0, 0.0, 0.0], "event_start_seconds": start, "event_duration_seconds": 1.5, "rise_seconds": 0.12, "fall_seconds": 0.22, "frame": "body_flu", "disturbance_class": "wind_gust"}
    if kind == "ramp":
        return {"force_n": force, "torque_nm": [0.0, 0.0, 0.0], "event_start_seconds": start, "event_duration_seconds": 7.0, "rise_seconds": 1.5, "fall_seconds": 1.0, "frame": "body_flu", "disturbance_class": "wind_ramp"}
    raise ValueError(kind)


def build_hover_wind() -> list[dict[str, Any]]:
    scenarios = []
    index = 0
    for level in (0.5, 1.5, 3.0):
        for direction in DIRECTIONS_DEG:
            for kind in ("steady", "gust", "ramp"):
                s = _base_scenario(index, "SHW", "HOVER", 130000)
                force = _vector(level, direction)
                s["disturbance"] = {"frame": "body_flu", "events": [_wind_event(force, kind)]}
                s["disturbance_class"] = f"wind_{kind}"
                s["supervisor_expected_mode"] = "disturbance"
                s["group"] = f"aura_hover_wind_{kind}"
                s["condition_id"] = f"hover_{kind}_{level:.1f}N_{direction:g}deg"
                s["counterfactual_role"] = "wind_treatment"
                s["disturbance_axis"] = f"{direction:g}deg"
                s["force_level_n"] = level
                scenarios.append(s)
                index += 1
    return scenarios


def build_hover_capability(
    maximum_force_n: float = 35.0,
    rise_seconds: float = 35.0,
    directions_deg: tuple[float, ...] = (0.0, 90.0, 180.0, 270.0),
    position_error_threshold_m: float = 0.75,
    motor_headroom_threshold: float = 0.035,
    soft_abort_tilt_deg: float = 58.0,
) -> list[dict[str, Any]]:
    """Hold position while smoothly increasing horizontal force to a limit."""
    if min(
        maximum_force_n,
        rise_seconds,
        position_error_threshold_m,
        motor_headroom_threshold,
        soft_abort_tilt_deg,
    ) <= 0.0:
        raise ValueError("capability probe values must be positive")
    if not directions_deg:
        raise ValueError("at least one capability direction is required")

    event_start_s = 2.0
    hold_s = 1.5
    fall_s = 0.75
    event_duration_s = rise_seconds + hold_s + fall_s
    scenarios = []
    for direction in directions_deg:
        for vehicle in ("A", "B"):
            index = len(scenarios)
            scenario = _base_scenario(index, "HCP", "HOVER", 210000)
            scenario.update({
                "assignment": vehicle,
                "severity": "capability_probe",
                "tracking_expectation": "position_hold_until_capability_limit",
                "tuning_eligible": False,
                "evaluate_seconds": event_start_s + event_duration_s + 0.25,
                "recovery_seconds": 5.0,
                "disturbance_class": "wind_ramp_capability",
                "supervisor_expected_mode": "disturbance",
                "group": "aura_hover_wind_capability",
                "condition_id": f"hover_capability_{vehicle}_{direction:g}deg",
                "pair_id": f"AURA_HOVER_CAPABILITY_{direction:g}deg",
                "counterfactual_role": "capability_probe",
                "disturbance_axis": f"{direction % 360:g}deg",
                "force_level_n": maximum_force_n,
                "capability_probe": {
                    "enabled": True,
                    "minimum_force_n": 0.25,
                    "allocator_hold_seconds": 0.20,
                    "motor_headroom_threshold": motor_headroom_threshold,
                    "motor_headroom_hold_seconds": 0.30,
                    "position_error_threshold_m": position_error_threshold_m,
                    "position_error_hold_seconds": 0.50,
                },
                "safety": {"max_tilt_deg": soft_abort_tilt_deg},
                "disturbance": {
                    "frame": "body_flu",
                    "events": [{
                        "force_n": _vector(maximum_force_n, direction),
                        "torque_nm": [0.0, 0.0, 0.0],
                        "event_start_seconds": event_start_s,
                        "event_duration_seconds": event_duration_s,
                        "rise_seconds": rise_seconds,
                        "fall_seconds": fall_s,
                        "frame": "body_flu",
                        "disturbance_class": "wind_ramp_capability",
                    }],
                },
                "notes": (
                    "Diagnostic only: stop on confirmed allocator saturation, "
                    "motor headroom exhaustion, or persistent position drift."
                ),
            })
            scenarios.append(scenario)
    return scenarios


def build_moving_wind() -> list[dict[str, Any]]:
    scenarios = []
    index = 0
    relative = [("head", 180.0), ("tail", 0.0), ("cross_left", 90.0), ("cross_right", -90.0)]
    nominal = build_moving_nominal()
    for index, calm in enumerate(nominal):
        repeat = index % 3
        kind = ("gust", "steady", "ramp")[repeat]
        level = (1.1, 2.6, 1.8)[repeat]
        rel_name, rel_angle = relative[(index // 3) % len(relative)]
        command_angle = float(calm["command_direction_deg"])
        wind_angle = command_angle + rel_angle
        s = _base_scenario(index, "SMW", "MOVING", 140000)
        s["assignment"] = calm["assignment"]
        s["reference_seed"] = calm["reference_seed"]
        s["paired_reference_seed"] = calm["reference_seed"]
        s["pair_id"] = calm["pair_id"]
        _set_moving_command(
            s,
            float(calm["command_speed_m_s"]),
            command_angle,
            str(calm["command_profile_kind"]),
        )
        s["command_direction_deg"] = command_angle
        s["disturbance"] = {
            "frame": "body_flu",
            "events": [_wind_event(_vector(level, wind_angle), kind, start=3.0)],
        }
        s["disturbance_class"] = f"wind_{kind}"
        s["supervisor_expected_mode"] = "mixed"
        s["group"] = f"aura_moving_wind_{rel_name}_{kind}"
        s["condition_id"] = (
            f"moving_{rel_name}_{kind}_{level:.1f}N_"
            f"{s['command_profile_kind']}_{s['command_speed_m_s']:.2f}mps"
        )
        s["counterfactual_role"] = "wind_treatment"
        s["disturbance_axis"] = f"{wind_angle % 360:g}deg"
        s["force_level_n"] = level
        scenarios.append(s)
    return scenarios


def build_validation() -> list[dict[str, Any]]:
    scenarios = []
    index = 0
    for mode in ("HOVER", "MOVING"):
        for direction_index, direction in enumerate(UNSEEN_DIRECTIONS_DEG):
            for level_index, level in enumerate((1.1, 2.6)):
                cell_index = direction_index * 2 + level_index
                for kind_index, kind in enumerate(("gust", "steady")):
                    s = _base_scenario(index, "SVA", mode, 150000)
                    s["assignment"] = (
                        "A" if (cell_index + kind_index) % 2 == 0 else "B"
                    )
                    if mode == "MOVING":
                        moving_index = cell_index * 2 + kind_index
                        profile = MOVING_COMMAND_PROFILES[
                            moving_index % len(MOVING_COMMAND_PROFILES)
                        ]
                        speed = MOVING_SPEEDS_M_S[
                            (moving_index // 3) % len(MOVING_SPEEDS_M_S)
                        ]
                        _set_moving_command(s, speed, direction + 90.0, profile)
                    s["disturbance"] = {"frame": "body_flu", "events": [_wind_event(_vector(level, direction), kind)]}
                    s["disturbance_class"] = f"wind_{kind}"
                    s["supervisor_expected_mode"] = "disturbance" if mode == "HOVER" else "mixed"
                    s["group"] = f"aura_validation_{mode.lower()}_{kind}"
                    s["condition_id"] = f"validation_{mode}_{kind}_{level:.1f}N_{direction:g}deg"
                    s["counterfactual_role"] = "validation"
                    s["disturbance_axis"] = f"{direction:g}deg"
                    s["force_level_n"] = level
                    scenarios.append(s)
                    index += 1
    return scenarios


def build_holdout() -> list[dict[str, Any]]:
    scenarios = []
    index = 0
    for mode in ("HOVER", "MOVING"):
        for kind_index, kind in enumerate(("steady", "gust", "ramp")):
            for vehicle_index, assignment in enumerate(("A", "B")):
                for repeat in range(4):
                    s = _base_scenario(index, "SHO", mode, 160000)
                    s["assignment"] = assignment
                    angle = (17.0 + 47.0 * index) % 360.0
                    level = [0.7, 1.8, 2.8][(kind_index + repeat) % 3]
                    if mode == "MOVING":
                        moving_index = kind_index * 8 + vehicle_index * 4 + repeat
                        profile = MOVING_COMMAND_PROFILES[
                            moving_index % len(MOVING_COMMAND_PROFILES)
                        ]
                        speed = MOVING_SPEEDS_M_S[
                            (moving_index // 3) % len(MOVING_SPEEDS_M_S)
                        ]
                        _set_moving_command(s, speed, angle + 130.0, profile)
                    s["disturbance"] = {"frame": "body_flu", "events": [_wind_event(_vector(level, angle), kind, start=2.4)]}
                    s["disturbance_class"] = f"wind_{kind}"
                    s["supervisor_expected_mode"] = "disturbance" if mode == "HOVER" else "mixed"
                    s["group"] = f"aura_holdout_{mode.lower()}_{kind}"
                    s["condition_id"] = f"holdout_{mode}_{kind}_{assignment}_{repeat:02d}"
                    s["counterfactual_role"] = "holdout"
                    s["disturbance_axis"] = f"{angle:g}deg"
                    s["force_level_n"] = level
                    scenarios.append(s)
                    index += 1
    return scenarios


def build_hover_shadow() -> list[dict[str, Any]]:
    scenarios = []
    for index in range(4):
        scenario = _base_scenario(index, "HSH", "HOVER", 170000)
        scenario["assignment"] = "A" if index % 2 == 0 else "B"
        scenario["group"] = "aura_hover_shadow_calm"
        scenario["condition_id"] = f"shadow_hover_calm_{index:02d}"
        scenario["counterfactual_role"] = "shadow"
        scenarios.append(scenario)
    directions = (11.0, 41.0, 73.0, 103.0, 137.0, 167.0,
                  199.0, 229.0, 263.0, 293.0, 317.0, 347.0)
    for offset, direction in enumerate(directions):
        index = offset + 4
        kind = ("gust", "steady", "ramp")[offset % 3]
        level = (0.8, 1.8, 2.8)[(offset // 3) % 3]
        scenario = _base_scenario(index, "HSH", "HOVER", 170000)
        scenario["assignment"] = "A" if offset % 2 == 0 else "B"
        scenario["disturbance"] = {
            "frame": "body_flu",
            "events": [_wind_event(
                _vector(level, direction), kind, start=2.2,
            )],
        }
        scenario["disturbance_class"] = f"wind_{kind}"
        scenario["supervisor_expected_mode"] = "disturbance"
        scenario["group"] = f"aura_hover_shadow_{kind}"
        scenario["condition_id"] = (
            f"shadow_HOVER_{kind}_{level:.1f}N_{direction:g}deg"
        )
        scenario["counterfactual_role"] = "shadow"
        scenario["disturbance_axis"] = f"{direction:g}deg"
        scenario["force_level_n"] = level
        scenarios.append(scenario)
    return scenarios


def build_moving_shadow(seed_offset: int = 0) -> list[dict[str, Any]]:
    if seed_offset < 0:
        raise ValueError("seed_offset must be non-negative")
    scenarios = []
    directions = (13.0, 47.0, 79.0, 109.0, 139.0, 173.0,
                  203.0, 233.0, 269.0, 299.0, 323.0, 353.0)
    for index in range(16):
        scenario = _base_scenario(
            index, "MSH", "MOVING", 180000 + seed_offset,
        )
        scenario["assignment"] = "A" if index % 2 == 0 else "B"
        profile = MOVING_COMMAND_PROFILES[index % len(MOVING_COMMAND_PROFILES)]
        speed = MOVING_SPEEDS_M_S[index % len(MOVING_SPEEDS_M_S)]
        direction = directions[index - 4] if index >= 4 else 23.0 + 71.0 * index
        _set_moving_command(scenario, speed, direction + 90.0, profile)
        scenario["command_direction_deg"] = (direction + 90.0) % 360.0
        scenario["counterfactual_role"] = "shadow"
        if index < 4:
            scenario["group"] = "aura_moving_shadow_calm"
            scenario["condition_id"] = f"shadow_moving_calm_{index:02d}"
        else:
            offset = index - 4
            kind = ("gust", "steady", "ramp")[offset % 3]
            level = (0.8, 1.8, 2.8)[(offset // 3) % 3]
            scenario["disturbance"] = {
                "frame": "body_flu",
                "events": [_wind_event(
                    _vector(level, direction), kind, start=3.0,
                )],
            }
            scenario["disturbance_class"] = f"wind_{kind}"
            scenario["supervisor_expected_mode"] = "mixed"
            scenario["group"] = f"aura_moving_shadow_{kind}"
            scenario["condition_id"] = (
                f"shadow_MOVING_{kind}_{level:.1f}N_{direction:g}deg"
            )
            scenario["disturbance_axis"] = f"{direction:g}deg"
            scenario["force_level_n"] = level
        scenarios.append(scenario)
    return scenarios


def build_combined_shadow(seed_offset: int = 0) -> list[dict[str, Any]]:
    """Alternate frozen HOVER and MOVING shadow scenarios."""
    return [
        scenario
        for pair in zip(
            build_hover_shadow(),
            build_moving_shadow(seed_offset),
        )
        for scenario in pair
    ]


def build_random_xy_shadow(seed_offset: int = 0) -> list[dict[str, Any]]:
    """Build paired validation cases for vx, vy, and combined xy motion."""
    if seed_offset < 0:
        raise ValueError("seed_offset must be non-negative")
    directions = {
        "vx": (0.0, 180.0, 0.0, 180.0),
        "vy": (90.0, 270.0, 90.0, 270.0),
        "vx_vy": (45.0, 135.0, 225.0, 315.0),
    }
    scenarios = []
    for motion_index, (motion, command_directions) in enumerate(directions.items()):
        for repeat, command_direction in enumerate(command_directions):
            index = 4 * motion_index + repeat
            scenario = _base_scenario(
                index, "RXY", "MOVING", 200000 + seed_offset,
            )
            rng = random.Random(scenario["disturbance_seed"])
            wind_direction = rng.uniform(0.0, 360.0)
            force_level = rng.uniform(0.8, 2.8)
            kind = ("gust", "steady", "ramp")[index % 3]
            _set_moving_command(scenario, 0.65, command_direction, "constant")
            scenario.update({
                "assignment": "A" if index % 2 == 0 else "B",
                "group": f"aura_random_xy_shadow_{motion}_{kind}",
                "condition_id": f"random_xy_{motion}_{kind}_r{repeat}",
                "pair_id": f"AURA_RANDOM_XY_{index:03d}",
                "counterfactual_role": "shadow",
                "motion_axes": motion,
                "command_direction_deg": command_direction,
                "disturbance_class": f"wind_{kind}",
                "supervisor_expected_mode": "mixed",
                "disturbance_axis": f"{wind_direction:.6f}deg",
                "force_level_n": force_level,
                "disturbance": {
                    "frame": "body_flu",
                    "events": [_wind_event(
                        _vector(force_level, wind_direction), kind, start=3.0,
                    )],
                },
            })
            scenarios.append(scenario)
    return scenarios


def build_strong_wind_shadow(
    force_levels_n: tuple[float, ...] = (5.0, 10.0, 15.0),
    seed_offset: int = 0,
    turbulence_parallel_fraction: float = 0.0,
    turbulence_cross_fraction: float = 0.0,
    torque_lever_arm_m: float = 0.0,
) -> list[dict[str, Any]]:
    """Build balanced paired-response cases above the trained wind envelope."""
    if seed_offset < 0 or not force_levels_n or min(force_levels_n) <= 0.0:
        raise ValueError("strong-wind seed and force levels must be positive")
    if min(
        turbulence_parallel_fraction,
        turbulence_cross_fraction,
        torque_lever_arm_m,
    ) < 0.0:
        raise ValueError("strong-wind realism values must be non-negative")
    if (
        max(turbulence_parallel_fraction, turbulence_cross_fraction) > 0.5
        or torque_lever_arm_m > 0.2
    ):
        raise ValueError("strong-wind realism values exceed the safety envelope")
    command_directions = {
        "vx": (0.0, 180.0, 0.0),
        "vy": (90.0, 270.0, 90.0),
        "vx_vy": (45.0, 225.0, 135.0),
    }
    scenarios = []
    for motion_index, (motion, directions) in enumerate(command_directions.items()):
        for force_index, force_n in enumerate(force_levels_n):
            cell = motion_index * len(force_levels_n) + force_index
            command_direction = directions[force_index % len(directions)]
            wind_direction = random.Random(
                220002 + seed_offset + 101 * cell,
            ).uniform(0.0, 360.0)
            kind = ("gust", "steady", "ramp")[(motion_index + force_index) % 3]
            for vehicle_index, vehicle in enumerate(("A", "B")):
                index = 2 * cell + vehicle_index
                scenario = _base_scenario(
                    index, "SWX", "MOVING", 220000 + seed_offset,
                )
                _set_moving_command(
                    scenario, 0.65, command_direction, "constant",
                )
                event = _wind_event(
                    _vector(force_n, wind_direction), kind, start=3.0,
                )
                events = [event]
                for stream, magnitude, direction, torque in (
                    (0, force_n * turbulence_parallel_fraction, wind_direction, False),
                    (1, force_n * turbulence_cross_fraction, wind_direction + 90.0, False),
                    (2, force_n * torque_lever_arm_m, wind_direction + 90.0, True),
                ):
                    if magnitude <= 0.0:
                        continue
                    rng = random.Random(scenario["disturbance_seed"] + stream)
                    profile = {
                        "type": "band_limited_random",
                        "start_seconds": 0.0,
                        "duration_seconds": event["event_duration_seconds"],
                        "rise_seconds": 0.05,
                        "fall_seconds": 0.05,
                        "normalize": True,
                        "components": [
                            {
                                "frequency_hz": frequency,
                                "amplitude": amplitude,
                                "phase_rad": rng.uniform(0.0, 2.0 * math.pi),
                            }
                            for frequency, amplitude in (
                                (0.35, 1.0), (0.8, 0.6), (1.4, 0.3)
                            )
                        ],
                    }
                    events.append({
                        **event,
                        "force_n": [0.0, 0.0, 0.0]
                        if torque else _vector(magnitude, direction),
                        "torque_nm": _vector(magnitude, direction)
                        if torque else [0.0, 0.0, 0.0],
                        "profile": profile,
                    })
                scenario.update({
                    "assignment": vehicle,
                    "group": f"aura_strong_wind_{motion}_{kind}",
                    "condition_id": (
                        f"strong_wind_{motion}_{kind}_{force_n:g}N_{vehicle}"
                    ),
                    "pair_id": f"AURA_STRONG_WIND_{motion}_{force_n:g}N",
                    "counterfactual_role": "strong_wind_diagnostic",
                    "motion_axes": motion,
                    "command_direction_deg": command_direction,
                    "disturbance_class": f"wind_{kind}",
                    "supervisor_expected_mode": "mixed",
                    "disturbance_axis": f"{wind_direction:.6f}deg",
                    "force_level_n": force_n,
                    "tuning_eligible": False,
                    "disturbance": {
                        "frame": "body_flu",
                        "events": events,
                    },
                    "notes": (
                        "Paired baseline/pipeline diagnostic above the trained "
                        "wind envelope; never use for fitting."
                    ),
                })
                scenarios.append(scenario)
    return scenarios


BUILDERS = {
    "scenarios_aura_hover_nominal.yaml": ("train", 1100, "Collect Hover nominal wind-free dynamics.", build_hover_nominal),
    "scenarios_aura_moving_nominal.yaml": ("train", 1200, "Collect Moving nominal commands and command transitions without wind.", build_moving_nominal),
    "scenarios_aura_hover_wind.yaml": ("train", 1300, "Collect multi-direction wind in Hover only.", build_hover_wind),
    "scenarios_aura_moving_wind.yaml": ("train", 1400, "Collect multi-direction wind while following instantaneous velocity commands.", build_moving_wind),
    "scenarios_aura_validation.yaml": ("validation", 1500, "Unseen direction/force validation for Hover and Moving.", build_validation),
    "scenarios_aura_holdout.yaml": ("holdout", 1600, "Sealed wind-only holdout for Hover and Moving.", build_holdout),
}


def build_all(output_dir: Path) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    outputs = []
    for filename, (split, seed, intent, builder) in BUILDERS.items():
        scenarios = builder()
        assignments = {"A": 0, "B": 0, "OVERLAP": 0}
        for scenario in scenarios:
            assignments[scenario["assignment"]] += 1
        doc = _header(split, len(scenarios), assignments, seed, intent)
        doc["scenarios"] = scenarios
        path = output_dir / filename
        path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
        outputs.append(path)
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", default=str(package_share() / "scenarios"))
    parser.add_argument("--hover-shadow", action="store_true")
    parser.add_argument("--moving-shadow", action="store_true")
    parser.add_argument("--combined-shadow", action="store_true")
    parser.add_argument("--random-xy-shadow", action="store_true")
    parser.add_argument("--strong-wind-shadow", action="store_true")
    parser.add_argument("--realistic-wind", action="store_true")
    parser.add_argument("--hover-capability", action="store_true")
    parser.add_argument("--seed-offset", type=int, default=0)
    parser.add_argument("--maximum-force-n", type=float, default=35.0)
    parser.add_argument("--rise-seconds", type=float, default=35.0)
    parser.add_argument(
        "--directions-deg", type=float, nargs="+",
        default=[0.0, 90.0, 180.0, 270.0],
    )
    parser.add_argument("--position-error-threshold-m", type=float, default=0.75)
    parser.add_argument("--motor-headroom-threshold", type=float, default=0.035)
    parser.add_argument("--soft-abort-tilt-deg", type=float, default=58.0)
    parser.add_argument(
        "--force-levels-n", type=float, nargs="+", default=[5.0, 10.0, 15.0],
    )
    parser.add_argument("--turbulence-parallel-fraction", type=float, default=0.12)
    parser.add_argument("--turbulence-cross-fraction", type=float, default=0.08)
    parser.add_argument("--torque-lever-arm-m", type=float, default=0.02)
    args = parser.parse_args()
    if args.realistic_wind and not args.strong_wind_shadow:
        parser.error("--realistic-wind requires --strong-wind-shadow")
    if sum((
        args.hover_shadow,
        args.moving_shadow,
        args.combined_shadow,
        args.random_xy_shadow,
        args.strong_wind_shadow,
        args.hover_capability,
    )) > 1:
        parser.error("choose one special scenario mode")
    if (
        args.hover_shadow or args.moving_shadow or args.combined_shadow
        or args.random_xy_shadow or args.strong_wind_shadow
        or args.hover_capability
    ):
        output_dir = Path(args.output_dir).expanduser().resolve()
        output_dir.mkdir(parents=True, exist_ok=True)
        mode = (
            "HOVER" if args.hover_shadow
            else "MOVING" if args.moving_shadow
            else "HOVER_MOVING" if args.combined_shadow
            else "RANDOM_XY" if args.random_xy_shadow
            else "STRONG_WIND" if args.strong_wind_shadow
            else "HOVER_CAPABILITY"
        )
        scenarios = (
            build_hover_shadow() if args.hover_shadow
            else build_moving_shadow(args.seed_offset)
            if args.moving_shadow
            else build_combined_shadow(args.seed_offset)
            if args.combined_shadow
            else build_random_xy_shadow(args.seed_offset)
            if args.random_xy_shadow
            else build_strong_wind_shadow(
                tuple(args.force_levels_n),
                args.seed_offset,
                args.turbulence_parallel_fraction if args.realistic_wind else 0.0,
                args.turbulence_cross_fraction if args.realistic_wind else 0.0,
                args.torque_lever_arm_m if args.realistic_wind else 0.0,
            )
            if args.strong_wind_shadow
            else build_hover_capability(
                args.maximum_force_n,
                args.rise_seconds,
                tuple(args.directions_deg),
                args.position_error_threshold_m,
                args.motor_headroom_threshold,
                args.soft_abort_tilt_deg,
            )
        )
        assignments = {
            vehicle: sum(
                scenario["assignment"] == vehicle for scenario in scenarios
            )
            for vehicle in ("A", "B", "OVERLAP")
        }
        document = _header(
            "validation", len(scenarios), assignments,
            (
                1700 if args.hover_shadow
                else 1800 + args.seed_offset if args.moving_shadow
                else 1900 + args.seed_offset if args.combined_shadow
                else 2000 + args.seed_offset if args.random_xy_shadow
                else 2200 + args.seed_offset if args.strong_wind_shadow
                else 2100
            ),
            f"Independent Gazebo {mode} shadow validation.",
        )
        if args.hover_capability:
            document["disturbance_envelope"].update({
                "configured_maximum_force_n": args.maximum_force_n,
                "generated_maximum_force_n": args.maximum_force_n,
            })
        elif args.strong_wind_shadow:
            maximum_force_n = max(args.force_levels_n)
            document["disturbance_envelope"].update({
                "configured_maximum_force_n": maximum_force_n * (
                    1.0 + (
                        args.turbulence_parallel_fraction
                        + args.turbulence_cross_fraction
                        if args.realistic_wind else 0.0
                    )
                ),
                "generated_maximum_force_n": maximum_force_n * (
                    1.0 + (
                        args.turbulence_parallel_fraction
                        + args.turbulence_cross_fraction
                        if args.realistic_wind else 0.0
                    )
                ),
                "configured_maximum_torque_nm": (
                    maximum_force_n * args.torque_lever_arm_m
                    if args.realistic_wind else 0.0
                ),
                "generated_maximum_torque_nm": (
                    maximum_force_n * args.torque_lever_arm_m
                    if args.realistic_wind else 0.0
                ),
            })
        document["scenarios"] = scenarios
        path = output_dir / "scenarios_aura_validation.yaml"
        path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        print(path)
        return
    for path in build_all(Path(args.output_dir).expanduser().resolve()):
        print(path)


if __name__ == "__main__":
    main()
