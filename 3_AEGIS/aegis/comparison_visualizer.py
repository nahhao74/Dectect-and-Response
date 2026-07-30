#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


COLORS = {
    "baseline": (0.95, 0.10, 0.10, 1.0),
    "pipeline": (0.10, 0.90, 0.20, 1.0),
    "reference": (1.0, 0.85, 0.05, 1.0),
    "wind": (1.0, 0.45, 0.05, 1.0),
    "text": (1.0, 1.0, 1.0, 1.0),
}


def _number(row: dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        value = float(row.get(key, default))
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def ned_to_enu(north: float, east: float, down: float) -> tuple[float, float, float]:
    return east, north, -down


def _load(root: Path, vehicle: str, mode: str) -> dict[str, list[dict[str, str]]]:
    scenarios: dict[str, list[dict[str, str]]] = {}
    for path in root.rglob(f"*_{vehicle}_control.csv"):
        with path.open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                if row.get("mission_role", "").upper() != mode:
                    continue
                scenario = row.get("scenario_id", "")
                if scenario:
                    scenarios.setdefault(scenario, []).append(row)
    if not scenarios:
        raise ValueError(f"No {mode} control rows for vehicle {vehicle}: {root}")
    return scenarios


def _select_shared(
    baseline: dict[str, list[dict[str, str]]],
    pipeline: dict[str, list[dict[str, str]]],
) -> str:
    shared = _paired_scenarios(baseline, pipeline)

    def rank(scenario: str) -> tuple[int, float]:
        rows = baseline[scenario]
        steady = any("steady" in row.get("disturbance_class", "") for row in rows)
        force = max((_number(row, "force_magnitude_n") for row in rows), default=0.0)
        return int(steady), force

    return max(shared, key=rank)


def _paired_scenarios(
    baseline: dict[str, list[dict[str, str]]],
    pipeline: dict[str, list[dict[str, str]]],
) -> list[str]:
    if set(baseline) != set(pipeline):
        raise ValueError("Baseline and pipeline scenario sets differ")
    if not baseline:
        raise ValueError("Baseline and pipeline have no scenarios")
    return sorted(baseline)


def _evaluate(rows: list[dict[str, str]]) -> list[dict[str, str]]:
    selected = [row for row in rows if row.get("phase") == "evaluate"]
    return selected or rows


def _disturbance_active(rows: list[dict[str, str]]) -> list[dict[str, str]]:
    return [row for row in _evaluate(rows) if _number(row, "force_magnitude_n") > 0.01]


def _path(rows: list[dict[str, str]], maximum: int = 1200) -> list[tuple[float, float, float]]:
    points = [
        ned_to_enu(
            _number(row, "x_m"),
            _number(row, "y_m"),
            _number(row, "z_m"),
        )
        for row in _evaluate(rows)
        if row.get("position_xy_valid", "1") == "1"
    ]
    stride = max(1, math.ceil(len(points) / maximum))
    return points[::stride]


def _reference(rows: list[dict[str, str]]) -> list[tuple[float, float, float]]:
    selected = _evaluate(rows)
    if not selected:
        return []
    north = _number(selected[0], "x_m")
    east = _number(selected[0], "y_m")
    down = _number(selected[0], "z_m")
    previous = _number(selected[0], "record_time_s")
    points = [ned_to_enu(north, east, down)]
    for row in selected[1:]:
        now = _number(row, "record_time_s", previous)
        dt = now - previous
        if 0.0 < dt <= 0.2:
            north += _number(row, "vx_ref_ned_m_s") * dt
            east += _number(row, "vy_ref_ned_m_s") * dt
        previous = now
        points.append(ned_to_enu(north, east, down))
    stride = max(1, math.ceil(len(points) / 1200))
    return points[::stride]


def _rms(rows: list[dict[str, str]], mode: str) -> float:
    selected = _evaluate(rows)
    if mode == "HOVER":
        errors = [_number(row, "position_hold_error_horizontal_m") for row in selected]
    else:
        errors = [
            math.hypot(
                _number(row, "velocity_error_body_x_m_s"),
                _number(row, "velocity_error_body_y_m_s"),
            )
            for row in selected
        ]
    return math.sqrt(sum(value * value for value in errors) / max(1, len(errors)))


def _velocity_transient(rows: list[dict[str, str]]) -> dict[str, float | None]:
    selected = _evaluate(rows)
    active_indices = [
        index for index, row in enumerate(selected)
        if _number(row, "force_magnitude_n") > 0.01
    ]
    if not active_indices:
        return {"peak_error_m_s": 0.0, "iae_m": 0.0,
                "overshoot_m_s": 0.0, "settling_time_s": None,
                "acceleration_jitter_rms_m_s2": 0.0}

    def error(row: dict[str, str]) -> tuple[float, float]:
        return (
            _number(row, "velocity_error_body_x_m_s"),
            _number(row, "velocity_error_body_y_m_s"),
        )

    active = [selected[index] for index in active_indices]
    norms = [math.hypot(*error(row)) for row in active]
    acceleration = [
        (
            _number(row, "vehicle_local_position_setpoint_accel_body_x_m_s2"),
            _number(row, "vehicle_local_position_setpoint_accel_body_y_m_s2"),
        )
        for row in active
    ]
    acceleration_steps = [
        math.hypot(current[0] - previous[0], current[1] - previous[1])
        for previous, current in zip(acceleration, acceleration[1:])
    ]
    iae = 0.0
    for previous, current, previous_norm, current_norm in zip(
        active, active[1:], norms, norms[1:],
    ):
        dt = _number(current, "record_time_s") - _number(
            previous, "record_time_s",
        )
        if 0.0 < dt <= 0.2:
            iae += 0.5 * (previous_norm + current_norm) * dt

    force_row = max(active, key=lambda row: _number(row, "force_magnitude_n"))
    force = (
        _number(force_row, "injected_force_body_x_n"),
        _number(force_row, "injected_force_body_y_n"),
    )
    force_norm = math.hypot(*force)
    clear_index = active_indices[-1]
    recovery = selected[clear_index + 1:]
    overshoot = 0.0
    if force_norm > 0.0:
        unit = force[0] / force_norm, force[1] / force_norm
        overshoot = max((
            max(0.0, error(row)[0] * unit[0] + error(row)[1] * unit[1])
            for row in recovery
        ), default=0.0)

    clear_time = _number(selected[clear_index], "record_time_s")
    settling_start: float | None = None
    settling_time: float | None = None
    for row in recovery:
        now = _number(row, "record_time_s")
        if math.hypot(*error(row)) <= 0.1:
            settling_start = now if settling_start is None else settling_start
            if now - settling_start + 1e-9 >= 0.3:
                settling_time = max(0.0, settling_start - clear_time)
                break
        else:
            settling_start = None
    return {
        "peak_error_m_s": max(norms, default=0.0),
        "iae_m": iae,
        "overshoot_m_s": overshoot,
        "settling_time_s": settling_time,
        "acceleration_jitter_rms_m_s2": math.sqrt(
            sum(value * value for value in acceleration_steps)
            / max(1, len(acceleration_steps))
        ),
    }


def _motion_axes(rows: list[dict[str, str]]) -> str:
    vx = max((abs(_number(row, "vx_ref_body_flu_m_s")) for row in rows), default=0.0)
    vy = max((abs(_number(row, "vy_ref_body_flu_m_s")) for row in rows), default=0.0)
    active_x, active_y = vx > 1e-3, vy > 1e-3
    return "vx_vy" if active_x and active_y else "vx" if active_x else "vy"


def _force_level_label(force_n: float) -> str:
    return f"{round(force_n, 3):g}N"


def _summary(items: list[dict[str, float | int | str]]) -> dict[str, float | int]:
    samples = sum(int(item["samples"]) for item in items)
    if samples == 0:
        return {
            "scenarios": 0, "samples": 0, "baseline_rms": 0.0,
            "pipeline_rms": 0.0, "improvement_percent": 0.0, "wins": 0,
        }
    baseline = math.sqrt(sum(
        float(item["baseline_rms"]) ** 2 * int(item["samples"])
        for item in items
    ) / samples)
    pipeline = math.sqrt(sum(
        float(item["pipeline_rms"]) ** 2 * int(item["samples"])
        for item in items
    ) / samples)
    return {
        "scenarios": len(items),
        "samples": samples,
        "baseline_rms": baseline,
        "pipeline_rms": pipeline,
        "improvement_percent": (
            100.0 * (baseline - pipeline) / baseline if baseline else 0.0
        ),
        "wins": sum(
            float(item["pipeline_rms"]) < float(item["baseline_rms"])
            for item in items
        ),
    }


def _transient_summary(items: list[dict[str, object]]) -> dict[str, object]:
    result: dict[str, object] = {}
    for metric in (
        "peak_error_m_s", "iae_m", "overshoot_m_s", "settling_time_s",
        "acceleration_jitter_rms_m_s2",
    ):
        pairs = [
            (item["baseline_transient"][metric], item["pipeline_transient"][metric])
            for item in items
            if item["baseline_transient"][metric] is not None
            and item["pipeline_transient"][metric] is not None
        ]
        baseline = [pair[0] for pair in pairs]
        pipeline = [pair[1] for pair in pairs]
        result[metric] = {
            "baseline_mean": sum(baseline) / len(baseline) if baseline else None,
            "pipeline_mean": sum(pipeline) / len(pipeline) if pipeline else None,
            "wins": sum(candidate < reference for reference, candidate in pairs),
            "paired_scenarios": len(pairs),
        }
    return result


def _comparison_report(
    hover_baseline: Path,
    hover_pipeline: Path,
    moving_baseline: Path,
    moving_pipeline: Path,
) -> dict[str, object]:
    roots = {
        "HOVER": (hover_baseline, hover_pipeline),
        "MOVING": (moving_baseline, moving_pipeline),
    }
    modes: dict[str, object] = {}
    for mode, (baseline_root, pipeline_root) in roots.items():
        scenarios = []
        active_scenarios = []
        for vehicle in ("A", "B"):
            baseline = _load(baseline_root, vehicle, mode)
            pipeline = _load(pipeline_root, vehicle, mode)
            for scenario in _paired_scenarios(baseline, pipeline):
                base_rows = _evaluate(baseline[scenario])
                pipe_rows = _evaluate(pipeline[scenario])
                base_rms = _rms(base_rows, mode)
                pipe_rms = _rms(pipe_rows, mode)
                disturbance_class = base_rows[0].get(
                    "disturbance_class", "unknown",
                )
                item = {
                    "scenario_id": scenario,
                    "vehicle": vehicle,
                    "motion_axes": _motion_axes(base_rows) if mode == "MOVING" else "hover",
                    "disturbance_class": disturbance_class,
                    "force_n": max(
                        (_number(row, "force_magnitude_n") for row in base_rows),
                        default=0.0,
                    ),
                    "samples": min(len(base_rows), len(pipe_rows)),
                    "baseline_rms": base_rms,
                    "pipeline_rms": pipe_rms,
                    "improvement_percent": (
                        100.0 * (base_rms - pipe_rms) / base_rms
                        if base_rms else 0.0
                    ),
                }
                item["force_level"] = _force_level_label(float(item["force_n"]))
                scenarios.append(item)
                base_active = _disturbance_active(base_rows)
                pipe_active = _disturbance_active(pipe_rows)
                if base_active and pipe_active:
                    active_base_rms = _rms(base_active, mode)
                    active_pipe_rms = _rms(pipe_active, mode)
                    active_item = {
                        "scenario_id": scenario,
                        "vehicle": vehicle,
                        "disturbance_class": disturbance_class,
                        "force_level": item["force_level"],
                        "samples": min(len(base_active), len(pipe_active)),
                        "baseline_rms": active_base_rms,
                        "pipeline_rms": active_pipe_rms,
                        "improvement_percent": (
                            100.0 * (active_base_rms - active_pipe_rms)
                            / active_base_rms if active_base_rms else 0.0
                        ),
                    }
                    if mode == "MOVING":
                        active_item["baseline_transient"] = _velocity_transient(
                            base_rows,
                        )
                        active_item["pipeline_transient"] = _velocity_transient(
                            pipe_rows,
                        )
                    active_scenarios.append(active_item)
        by_class = {
            name: _summary([
                item for item in scenarios
                if item["disturbance_class"] == name
            ])
            for name in sorted({item["disturbance_class"] for item in scenarios})
        }
        by_motion = {
            name: _summary([
                item for item in scenarios if item["motion_axes"] == name
            ])
            for name in sorted({item["motion_axes"] for item in scenarios})
        }
        by_class_active = {
            name: _summary([
                item for item in active_scenarios
                if item["disturbance_class"] == name
            ])
            for name in sorted({
                item["disturbance_class"] for item in active_scenarios
            })
        }
        by_force = {
            name: _summary([
                item for item in scenarios if item["force_level"] == name
            ])
            for name in sorted({
                item["force_level"] for item in scenarios
            }, key=lambda value: float(str(value)[:-1]))
        }
        by_force_active = {
            name: _summary([
                item for item in active_scenarios
                if item["force_level"] == name
            ])
            for name in sorted({
                item["force_level"] for item in active_scenarios
            }, key=lambda value: float(str(value)[:-1]))
        }
        wind = [item for item in scenarios if item["disturbance_class"] != "calm"]
        primary = (
            [item for item in wind if item["disturbance_class"] != "wind_gust"]
            if mode == "HOVER" else wind
        )
        modes[mode] = {
            "metric": (
                "horizontal_position_hold_error_rms_m"
                if mode == "HOVER" else "horizontal_velocity_error_rms_m_s"
            ),
            "primary_scope": "persistent_wind" if mode == "HOVER" else "wind",
            "primary": _summary(primary),
            "all": _summary(scenarios),
            "wind": _summary(wind),
            "disturbance_active": _summary(active_scenarios),
            "by_disturbance_class": by_class,
            "by_disturbance_class_active": by_class_active,
            "by_motion_axes": by_motion,
            "by_force_level": by_force,
            "by_force_level_active": by_force_active,
            "scenarios": scenarios,
            "active_scenarios": active_scenarios,
            "velocity_transient": (
                _transient_summary(active_scenarios)
                if mode == "MOVING" else None
            ),
        }
    return {"status": "PIPELINE_COMPARISON_COMPLETE", "modes": modes}


def _print_report(report: dict[str, object]) -> None:
    modes = report["modes"]
    for mode in ("HOVER", "MOVING"):
        result = modes[mode]["primary"]
        print(
            f"PIPELINE_IMPROVEMENT_{mode}="
            f"{result['improvement_percent']:+.3f}% "
            f"baseline_rms={result['baseline_rms']:.6f} "
            f"pipeline_rms={result['pipeline_rms']:.6f} "
            f"wins={result['wins']}/{result['scenarios']}"
        )
    result = modes["MOVING"]["disturbance_active"]
    print(
        "PIPELINE_IMPROVEMENT_MOVING_ACTIVE="
        f"{result['improvement_percent']:+.3f}% "
        f"baseline_rms={result['baseline_rms']:.6f} "
        f"pipeline_rms={result['pipeline_rms']:.6f} "
        f"wins={result['wins']}/{result['scenarios']}"
    )
    gust = modes["MOVING"]["by_disturbance_class_active"].get("wind_gust")
    if gust:
        print(
            "PIPELINE_IMPROVEMENT_MOVING_GUST_ACTIVE="
            f"{gust['improvement_percent']:+.3f}% "
            f"baseline_rms={gust['baseline_rms']:.6f} "
            f"pipeline_rms={gust['pipeline_rms']:.6f} "
            f"wins={gust['wins']}/{gust['scenarios']}"
        )
    for force_level, force_result in modes["MOVING"]["by_force_level_active"].items():
        print(
            f"PIPELINE_IMPROVEMENT_MOVING_FORCE_{force_level}_ACTIVE="
            f"{force_result['improvement_percent']:+.3f}% "
            f"baseline_rms={force_result['baseline_rms']:.6f} "
            f"pipeline_rms={force_result['pipeline_rms']:.6f} "
            f"wins={force_result['wins']}/{force_result['scenarios']}"
        )
    transient = modes["MOVING"]["velocity_transient"]
    print(
        "PIPELINE_MOVING_TRANSIENT="
        + " ".join(
            f"{name}:baseline={values['baseline_mean']}"
            f",pipeline={values['pipeline_mean']}"
            f",wins={values['wins']}/{values['paired_scenarios']}"
            for name, values in transient.items()
        )
    )


def _point(values: tuple[float, float, float]) -> Point:
    point = Point()
    point.x, point.y, point.z = values
    return point


def _marker(namespace: str, marker_id: int, marker_type: int) -> Marker:
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns = namespace
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def _line(
    namespace: str,
    marker_id: int,
    points: list[tuple[float, float, float]],
    color: tuple[float, float, float, float],
    width: float,
) -> Marker:
    marker = _marker(namespace, marker_id, Marker.LINE_STRIP)
    marker.scale.x = width
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    marker.points = [_point(point) for point in points]
    return marker


def _mode_markers(
    mode: str,
    baseline_root: Path,
    pipeline_root: Path,
    vehicle: str,
    start_id: int,
) -> list[Marker]:
    baseline = _load(baseline_root, vehicle, mode)
    pipeline = _load(pipeline_root, vehicle, mode)
    scenario = _select_shared(baseline, pipeline)
    base_rows = baseline[scenario]
    pipe_rows = pipeline[scenario]
    base_path = _path(base_rows)
    pipe_path = _path(pipe_rows)
    markers = [
        _line(f"{mode}/baseline", start_id, base_path, COLORS["baseline"], 0.06),
        _line(f"{mode}/pipeline", start_id + 1, pipe_path, COLORS["pipeline"], 0.08),
    ]
    reference = (
        [base_path[0], base_path[0]] if mode == "HOVER" and base_path
        else _reference(base_rows)
    )
    markers.append(_line(
        f"{mode}/reference", start_id + 2, reference, COLORS["reference"], 0.04,
    ))

    anchor = reference[0] if reference else base_path[0]
    wind_row = max(base_rows, key=lambda row: _number(row, "force_magnitude_n"))
    wind_x = _number(wind_row, "force_enu_x_n")
    wind_y = _number(wind_row, "force_enu_y_n")
    magnitude = math.hypot(wind_x, wind_y)
    if magnitude > 0.01:
        arrow = _marker(f"{mode}/wind", start_id + 3, Marker.ARROW)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.16, 0.20
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = COLORS["wind"]
        arrow.points = [
            _point(anchor),
            _point((anchor[0] + 1.5 * wind_x / magnitude,
                    anchor[1] + 1.5 * wind_y / magnitude,
                    anchor[2])),
        ]
        markers.append(arrow)

    if mode == "HOVER":
        target = _marker(f"{mode}/target", start_id + 4, Marker.SPHERE)
        target.pose.position = _point(anchor)
        target.scale.x = target.scale.y = target.scale.z = 0.22
        target.color.r, target.color.g, target.color.b, target.color.a = COLORS["reference"]
        markers.append(target)
        circle = [
            (
                anchor[0] + 0.35 * math.cos(2.0 * math.pi * index / 36),
                anchor[1] + 0.35 * math.sin(2.0 * math.pi * index / 36),
                anchor[2],
            )
            for index in range(37)
        ]
        markers.append(_line(
            f"{mode}/hold_zone", start_id + 6, circle,
            COLORS["reference"], 0.025,
        ))

    unit = "m" if mode == "HOVER" else "m/s"
    base_rms = _rms(base_rows, mode)
    pipe_rms = _rms(pipe_rows, mode)
    improvement = 100.0 * (base_rms - pipe_rms) / base_rms if base_rms else 0.0
    print(
        f"PIPELINE_COMPARISON_{mode}=scenario:{scenario} vehicle:{vehicle} "
        f"baseline_rms:{base_rms:.6f} pipeline_rms:{pipe_rms:.6f} "
        f"improvement_percent:{improvement:.3f}"
    )
    label = _marker(f"{mode}/label", start_id + 5, Marker.TEXT_VIEW_FACING)
    label.pose.position = _point((anchor[0], anchor[1], anchor[2] + 0.8))
    label.scale.z = 0.28
    label.color.r, label.color.g, label.color.b, label.color.a = COLORS["text"]
    label.text = (
        f"{mode} {vehicle} | {scenario} | wind {magnitude:.1f} N\n"
        f"RMS baseline {base_rms:.3f} {unit} | pipeline {pipe_rms:.3f} {unit} "
        f"| improvement {improvement:+.1f}%"
    )
    markers.append(label)
    for offset, (name, path, color) in enumerate((
        ("baseline", base_path, COLORS["baseline"]),
        ("pipeline", pipe_path, COLORS["pipeline"]),
    )):
        if not path:
            continue
        vehicle_marker = _marker(
            f"{mode}/{name}_uav", start_id + 7 + offset, Marker.SPHERE,
        )
        vehicle_marker.pose.position = _point(path[-1])
        vehicle_marker.scale.x = vehicle_marker.scale.y = 0.24
        vehicle_marker.scale.z = 0.12
        (
            vehicle_marker.color.r,
            vehicle_marker.color.g,
            vehicle_marker.color.b,
            vehicle_marker.color.a,
        ) = color
        markers.append(vehicle_marker)
    return markers


class ComparisonNode(Node):
    def __init__(self, markers: list[Marker]) -> None:
        super().__init__("pipeline_comparison_visualizer")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(
            MarkerArray, "/pipeline/comparison", qos,
        )
        self.message = MarkerArray(markers=markers)
        self.create_timer(1.0, lambda: self.publisher.publish(self.message))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--hover-baseline", type=Path, required=True)
    parser.add_argument("--hover-pipeline", type=Path, required=True)
    parser.add_argument("--moving-baseline", type=Path, required=True)
    parser.add_argument("--moving-pipeline", type=Path, required=True)
    parser.add_argument("--vehicle", choices=("A", "B"), default="A")
    parser.add_argument("--report", type=Path)
    parser.add_argument("--report-only", action="store_true")
    args = parser.parse_args()
    report = _comparison_report(
        args.hover_baseline, args.hover_pipeline,
        args.moving_baseline, args.moving_pipeline,
    )
    _print_report(report)
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(
            json.dumps(report, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        print(f"PIPELINE_COMPARISON_REPORT={args.report}")
    if args.report_only:
        return
    markers = []
    markers.extend(_mode_markers(
        "HOVER", args.hover_baseline, args.hover_pipeline, args.vehicle, 0,
    ))
    markers.extend(_mode_markers(
        "MOVING", args.moving_baseline, args.moving_pipeline, args.vehicle, 100,
    ))
    rclpy.init()
    node = ComparisonNode(markers)
    node.publisher.publish(node.message)
    print("PIPELINE_RVIZ_DATA_READY=/pipeline/comparison")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
