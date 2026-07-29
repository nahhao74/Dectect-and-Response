from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import random
from pathlib import Path
from typing import Any

import yaml


WALL_INNER_HALF_WIDTH_M = 1.45
# Conservative envelope includes rotor motion, attitude, and visual clearance.
VEHICLE_COLLISION_RADIUS_M = 0.55
MINIMUM_PROGRESS_M = 8.0
CORRIDOR_START_M = 2.0
CORRIDOR_END_M = 12.0
MINIMUM_LATERAL_VELOCITY_IMPROVEMENT_PERCENT = 20.0
MINIMUM_ALONG_TRACK_VELOCITY_IMPROVEMENT_PERCENT = 15.0
INITIAL_LATERAL_OFFSET_LIMIT_M = 0.05
INITIAL_LATERAL_SPEED_LIMIT_M_S = 0.03


def generate_scenario(
    template: Path, output: Path, seed: int, axis: str = "cross",
) -> None:
    document = yaml.safe_load(template.read_text(encoding="utf-8"))
    scenario = next(
        copy.deepcopy(item)
        for item in document["scenarios"]
        if item.get("aura_mode") == "MOVING" and item.get("assignment") == "A"
    )
    rng = random.Random(seed)
    if axis in {"headwind", "tailwind"}:
        events = [{
            "force_n": [0.0, 2.0 if axis == "headwind" else -2.0, 0.0],
            "torque_nm": [0.0, 0.0, 0.0],
            "event_start_seconds": 2.0,
            "event_duration_seconds": 15.5,
            "rise_seconds": 0.35,
            "fall_seconds": 0.5,
            "frame": "world_enu",
            "disturbance_class": "wind_steady",
        }]
    else:
        events = []
        for index in range(9):
            magnitude = rng.uniform(0.8, 2.8)
            direction = rng.choice((-1.0, 1.0))
            force = [round(direction * magnitude, 6), 0.0, 0.0]
            if axis == "along":
                force[0], force[1] = force[1], force[0]
            events.append({
            "force_n": force,
            "torque_nm": [0.0, 0.0, 0.0],
            "event_start_seconds": 2.0 + 1.8 * index,
            "event_duration_seconds": 1.5,
            "rise_seconds": 0.15,
            "fall_seconds": 0.20,
            "frame": "world_enu",
            "disturbance_class": "wind_gust",
            })
    disturbance_class = (
        "wind_steady" if axis in {"headwind", "tailwind"} else "wind_gust"
    )
    scenario.update({
        "id": "COR001",
        "assignment": "A",
        "group": f"aegis_moving_random_{axis}_wind_corridor",
        "seed": seed,
        "reference_seed": seed + 1,
        "disturbance_seed": seed + 2,
        "pair_id": "AEGIS_MOVING_CORRIDOR_001",
        "condition_id": f"moving_random_{axis}_wind_corridor",
        "counterfactual_role": "wind_treatment",
        "repeat_index": 0,
        "disturbance_axis": (
            axis if axis in {"headwind", "tailwind"} else f"{axis}_wind_random"
        ),
        "force_level_n": max(math.hypot(*item["force_n"][:2]) for item in events),
        "control_mode": "velocity",
        "disturbance_class": disturbance_class,
        "supervisor_expected_mode": "mixed",
        "settle_seconds": 6.0,
        "evaluate_seconds": 18.0,
        "recovery_seconds": 3.0,
        "command_body_flu": {
            "vx_m_s": 0.65,
            "vy_m_s": 0.0,
            "vz_m_s": 0.0,
            "yaw_rate_rad_s": 0.0,
        },
        "command_profiles": {},
        "command_profile_kind": "constant",
        "command_speed_m_s": 0.65,
        "command_direction_deg": 0.0,
        "command_frame": "sparrow_visual_flu",
        "yaw_ned_rad": math.pi / 2.0,
        "settle_position_ned_m": [0.0, 0.0],
        "cross_track_hold": {
            "enabled": True,
            "origin_ned_m": [0.0, 0.0],
            "gain_s_inv": 0.25,
            "maximum_correction_m_s": 0.12,
        },
        "disturbance": {"frame": "world_enu", "events": events},
        "notes": "Single-UAV corridor test along Sparrow's visual forward axis.",
    })
    document["scenarios"] = [scenario]
    document["expected_scenario_count"] = 1
    document["expected_assignments"] = {"A": 1, "B": 0, "OVERLAP": 0}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        yaml.safe_dump(document, sort_keys=False), encoding="utf-8",
    )


def _metrics(rows: list[dict[str, str]]) -> dict[str, Any]:
    evaluate = [row for row in rows if row.get("phase") == "evaluate"]
    if not evaluate:
        raise ValueError("No evaluate rows in corridor run")
    corridor = [
        row for row in rows
        if CORRIDOR_START_M <= -float(row["x_m"]) <= CORRIDOR_END_M
    ]
    if not corridor:
        raise ValueError("No rows inside corridor walls")
    lateral = [abs(float(row["y_m"])) for row in corridor]
    along_track_errors = [
        float(row["vx_ref_ned_m_s"]) - float(row["vx_m_s"])
        for row in evaluate
    ]
    cross_track_errors = [
        float(row["vy_ref_ned_m_s"]) - float(row["vy_m_s"])
        for row in evaluate
    ]
    lateral_velocities = [float(row["vy_m_s"]) for row in evaluate]
    horizontal_accelerations = [
        math.hypot(
            float(row["vehicle_local_position_setpoint_accel_body_x_m_s2"]),
            float(row["vehicle_local_position_setpoint_accel_body_y_m_s2"]),
        )
        for row in evaluate
    ]
    errors = [
        math.hypot(along, cross)
        for along, cross in zip(along_track_errors, cross_track_errors)
    ]
    longitudinal = [-float(row["x_m"]) for row in evaluate]
    wind_start = min(
        (
            float(row.get("phase_time_s", math.inf))
            for row in evaluate
            if float(row.get("force_magnitude_n", 0.0)) > 0.05
        ),
        default=math.inf,
    )
    initial = [
        row for row in evaluate
        if wind_start - 0.25
        <= float(row.get("phase_time_s", -math.inf))
        < wind_start - 0.05
    ] or evaluate[:20]
    initial_lateral_offset = abs(
        sorted(float(row["y_m"]) for row in initial)[len(initial) // 2]
    )
    initial_lateral_speed = abs(
        sorted(float(row["vy_m_s"]) for row in initial)[len(initial) // 2]
    )
    center_limit = WALL_INNER_HALF_WIDTH_M - VEHICLE_COLLISION_RADIUS_M
    maximum_lateral = max(lateral)
    progress = max(longitudinal) - min(longitudinal)
    return {
        "rows": len(rows),
        "evaluate_rows": len(evaluate),
        "maximum_lateral_center_m": maximum_lateral,
        "minimum_wall_clearance_m": center_limit - maximum_lateral,
        "velocity_error_rms_m_s": math.sqrt(
            sum(value * value for value in errors) / len(errors)
        ),
        "along_track_velocity_error_rms_m_s": math.sqrt(
            sum(value * value for value in along_track_errors)
            / len(along_track_errors)
        ),
        "cross_track_velocity_error_rms_m_s": math.sqrt(
            sum(value * value for value in cross_track_errors)
            / len(cross_track_errors)
        ),
        "lateral_velocity_rms_m_s": math.sqrt(
            sum(value * value for value in lateral_velocities)
            / len(lateral_velocities)
        ),
        "horizontal_acceleration_rms_m_s2": math.sqrt(
            sum(value * value for value in horizontal_accelerations)
            / len(horizontal_accelerations)
        ),
        "hard_saturation_fraction": sum(
            str(row["allocator_hard_saturation"]).lower()
            in {"1", "true", "yes"}
            for row in evaluate
        ) / len(evaluate),
        "initial_lateral_offset_m": initial_lateral_offset,
        "initial_lateral_speed_m_s": initial_lateral_speed,
        "longitudinal_progress_m": progress,
        "wall_touched": maximum_lateral >= center_limit,
        "reached_end": progress >= MINIMUM_PROGRESS_M,
        "pass": (
            maximum_lateral < center_limit
            and progress >= MINIMUM_PROGRESS_M
            and initial_lateral_offset <= INITIAL_LATERAL_OFFSET_LIMIT_M
            and initial_lateral_speed <= INITIAL_LATERAL_SPEED_LIMIT_M_S
        ),
    }


def analyze(
    baseline: Path, pipeline: Path, report: Path, axis: str = "cross",
) -> dict[str, Any]:
    def load(root: Path) -> list[dict[str, str]]:
        path = root / "validation_A_control.csv"
        with path.open(newline="", encoding="utf-8") as stream:
            return list(csv.DictReader(stream))

    baseline_metrics = _metrics(load(baseline))
    pipeline_metrics = _metrics(load(pipeline))
    velocity_improvement = 100.0 * (
        baseline_metrics["velocity_error_rms_m_s"]
        - pipeline_metrics["velocity_error_rms_m_s"]
    ) / baseline_metrics["velocity_error_rms_m_s"]
    cross_track_improvement = 100.0 * (
        baseline_metrics["cross_track_velocity_error_rms_m_s"]
        - pipeline_metrics["cross_track_velocity_error_rms_m_s"]
    ) / baseline_metrics["cross_track_velocity_error_rms_m_s"]
    lateral_velocity_improvement = 100.0 * (
        baseline_metrics["lateral_velocity_rms_m_s"]
        - pipeline_metrics["lateral_velocity_rms_m_s"]
    ) / baseline_metrics["lateral_velocity_rms_m_s"]
    along_track_improvement = 100.0 * (
        baseline_metrics["along_track_velocity_error_rms_m_s"]
        - pipeline_metrics["along_track_velocity_error_rms_m_s"]
    ) / baseline_metrics["along_track_velocity_error_rms_m_s"]
    clearance_improvement = (
        pipeline_metrics["minimum_wall_clearance_m"]
        - baseline_metrics["minimum_wall_clearance_m"]
    )
    baseline_safe = (
        not baseline_metrics["wall_touched"]
        and baseline_metrics["reached_end"]
    )
    pipeline_safe = (
        not pipeline_metrics["wall_touched"]
        and pipeline_metrics["reached_end"]
    )
    if axis != "cross":
        baseline_metrics["pass"] = baseline_safe
        pipeline_metrics["pass"] = pipeline_safe
    comparison_pass = (
        baseline_safe
        and pipeline_safe
        and velocity_improvement >= 0.0
        and (
            (
                baseline_metrics["pass"]
                and pipeline_metrics["pass"]
                and clearance_improvement >= 0.0
                and lateral_velocity_improvement
                >= MINIMUM_LATERAL_VELOCITY_IMPROVEMENT_PERCENT
            )
            if axis == "cross"
            else along_track_improvement
            >= MINIMUM_ALONG_TRACK_VELOCITY_IMPROVEMENT_PERCENT
        )
        and pipeline_metrics["hard_saturation_fraction"] == 0.0
        and pipeline_metrics["horizontal_acceleration_rms_m_s2"]
        <= 1.05 * baseline_metrics["horizontal_acceleration_rms_m_s2"]
    )
    status_axis = "ALONG_WIND" if axis == "along" else axis.upper()
    result = {
        "status": (
            (
                "AEGIS_MOVING_CORRIDOR_PASS"
                if axis == "cross"
                else f"AEGIS_MOVING_{status_axis}_PASS"
            )
            if comparison_pass
            else (
                "AEGIS_MOVING_CORRIDOR_FAIL"
                if axis == "cross"
                else f"AEGIS_MOVING_{status_axis}_FAIL"
            )
        ),
        "wind_axis": axis,
        "geometry": {
            "wall_inner_half_width_m": WALL_INNER_HALF_WIDTH_M,
            "vehicle_collision_radius_m": VEHICLE_COLLISION_RADIUS_M,
            "minimum_progress_m": MINIMUM_PROGRESS_M,
            "corridor_start_m": CORRIDOR_START_M,
            "corridor_end_m": CORRIDOR_END_M,
        },
        "baseline": baseline_metrics,
        "pipeline": pipeline_metrics,
        "pipeline_improvement": {
            "clearance_m": (
                clearance_improvement
            ),
            "velocity_error_percent": velocity_improvement,
            "cross_track_velocity_error_percent": cross_track_improvement,
            "lateral_velocity_percent": lateral_velocity_improvement,
            "along_track_velocity_error_percent": along_track_improvement,
        },
    }
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    subparsers = parser.add_subparsers(dest="command", required=True)
    generate = subparsers.add_parser("generate")
    generate.add_argument("--template", type=Path, required=True)
    generate.add_argument("--output", type=Path, required=True)
    generate.add_argument("--seed", type=int, default=27072026)
    axes = ("cross", "along", "headwind", "tailwind")
    generate.add_argument("--axis", choices=axes, default="cross")
    validate = subparsers.add_parser("analyze")
    validate.add_argument("--baseline", type=Path, required=True)
    validate.add_argument("--pipeline", type=Path, required=True)
    validate.add_argument("--report", type=Path, required=True)
    validate.add_argument("--axis", choices=axes, default="cross")
    args = parser.parse_args()
    if args.command == "generate":
        generate_scenario(args.template, args.output, args.seed, args.axis)
        print(f"CORRIDOR_SCENARIO={args.output}")
        return
    result = analyze(args.baseline, args.pipeline, args.report, args.axis)
    for name in ("baseline", "pipeline"):
        item = result[name]
        print(
            f"CORRIDOR_{name.upper()}_PASS={int(item['pass'])} "
            f"touched={int(item['wall_touched'])} "
            f"clearance_m={item['minimum_wall_clearance_m']:.4f} "
            f"progress_m={item['longitudinal_progress_m']:.3f}"
        )
    improvement = result["pipeline_improvement"]
    print(
        f"CORRIDOR_PIPELINE_IMPROVEMENT="
        f"clearance_m={improvement['clearance_m']:+.4f} "
        f"velocity_error={improvement['velocity_error_percent']:+.3f}% "
        f"cross_track_error="
        f"{improvement['cross_track_velocity_error_percent']:+.3f}% "
        f"lateral_velocity="
        f"{improvement['lateral_velocity_percent']:+.3f}% "
        f"along_track_error="
        f"{improvement['along_track_velocity_error_percent']:+.3f}%"
    )
    print(f"CORRIDOR_REPORT={args.report}")
    print(result["status"])


if __name__ == "__main__":
    main()
