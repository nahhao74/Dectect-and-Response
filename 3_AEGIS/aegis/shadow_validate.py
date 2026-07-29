from __future__ import annotations

import argparse
import json
import math
import statistics
import tempfile
from collections import defaultdict
from pathlib import Path
from typing import Any

import rosbag2_py
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from px4_msgs.msg import TrajectorySetpoint
from rclpy.serialization import deserialize_message

from .runtime_node import _boolean, _diagnostic_values, _finite_float


def _percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[int(fraction * (len(ordered) - 1))] if ordered else math.inf


def _rate(records: list[tuple[float, Any]]) -> float:
    if len(records) < 2:
        return 0.0
    span = records[-1][0] - records[0][0]
    return (len(records) - 1) / span if span > 0.0 else 0.0


def _runtime_executions(
    records: list[tuple[float, float, dict[str, str]]],
    mode: str,
) -> list[float]:
    if mode != "MOVING":
        return [value for _, value, _ in records]
    first_valid_s = next(
        (timestamp for timestamp, _, values in records
         if _boolean(values.get("valid"))),
        math.inf,
    )
    return [
        value for timestamp, value, _ in records
        if timestamp >= first_valid_s
    ]


def _moving_setpoint_metrics(
    records: list[tuple[float, float, float, float]],
) -> dict[str, float | int]:
    finite_velocity = sum(
        math.isfinite(vx) and math.isfinite(vy)
        for vx, vy, _, _ in records
    )
    acceleration_norms = [
        math.hypot(ax, ay) for _, _, ax, ay in records
        if math.isfinite(ax) and math.isfinite(ay)
    ]
    return {
        "messages": len(records),
        "finite_velocity_messages": finite_velocity,
        "finite_acceleration_messages": len(acceleration_norms),
        "nonzero_acceleration_messages": sum(
            value > 1e-6 for value in acceleration_norms
        ),
        "peak_acceleration_m_s2": max(acceleration_norms, default=0.0),
    }


def _write_json_atomic(path: Path, report: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        "w",
        encoding="utf-8",
        dir=path.parent,
        delete=False,
    ) as stream:
        json.dump(report, stream, indent=2, sort_keys=True)
        temporary = Path(stream.name)
    temporary.replace(path)


def validate(
    bag: Path,
    mode: str = "HOVER",
    closed_loop: bool = False,
) -> dict[str, Any]:
    mode = mode.upper()
    expected_observer = "UIO" if mode == "MOVING" else "HGDO"
    diagnostics: dict[str, list[tuple[float, dict[str, str]]]] = defaultdict(list)
    vectors: dict[str, list[tuple[float, tuple[float, float]]]] = defaultdict(list)
    setpoints: dict[str, list[tuple[float, float, float, float]]] = defaultdict(list)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    while reader.has_next():
        topic, payload, timestamp_ns = reader.read_next()
        timestamp_s = timestamp_ns * 1e-9
        if topic.endswith("/detection") or topic.endswith("/diagnostics"):
            values = _diagnostic_values(
                deserialize_message(payload, DiagnosticArray)
            )
            diagnostics[topic].append((timestamp_s, values))
        elif topic.endswith("/compensation_shadow_ned"):
            message = deserialize_message(payload, Vector3Stamped)
            vectors[topic].append((
                timestamp_s,
                (float(message.vector.x), float(message.vector.y)),
            ))
        elif topic.endswith("/fmu/in/trajectory_setpoint"):
            message = deserialize_message(payload, TrajectorySetpoint)
            setpoints[topic].append((
                float(message.velocity[0]),
                float(message.velocity[1]),
                float(message.acceleration[0]),
                float(message.acceleration[1]),
            ))

    failed: list[str] = []
    metrics: dict[str, Any] = {}
    for namespace in ("uav_a", "uav_b"):
        aura_topic = f"/{namespace}/aura/detection"
        aegis_topic = f"/{namespace}/aegis/diagnostics"
        vector_topic = f"/{namespace}/aegis/compensation_shadow_ned"
        setpoint_topic = f"/{namespace}/fmu/in/trajectory_setpoint"
        aura = diagnostics[aura_topic]
        aegis = diagnostics[aegis_topic]
        vectors_out = vectors[vector_topic]
        valid = [values for _, values in aegis if _boolean(values.get("valid"))]
        preferred = sum(
            values.get("selected_observer") == expected_observer
            for values in valid
        )
        execution_records = [
            (timestamp, _finite_float(values.get("execution_ms")), values)
            for timestamp, values in aegis
        ]
        executions = [value for _, value, _ in execution_records]
        runtime_executions = _runtime_executions(execution_records, mode)
        finite_vectors = all(
            all(math.isfinite(value) for value in vector)
            for _, vector in vectors_out
        )
        within_limit = all(
            math.hypot(*vector) <= 2.0 + 1e-9
            for _, vector in vectors_out
        )
        sign_checks = []
        for values in valid:
            disturbance = (
                _finite_float(values.get("selected_disturbance_x_m_s2")),
                _finite_float(values.get("selected_disturbance_y_m_s2")),
            )
            raw = (
                _finite_float(values.get("raw_compensation_x_m_s2")),
                _finite_float(values.get("raw_compensation_y_m_s2")),
            )
            if math.hypot(*disturbance) > 1e-6 and math.hypot(*raw) > 1e-9:
                sign_checks.append(
                    disturbance[0] * raw[0] + disturbance[1] * raw[1] <= 0.0
                )
        item = {
            "aura_messages": len(aura),
            "aura_rate_hz": _rate(aura),
            "aegis_messages": len(aegis),
            "aegis_rate_hz": _rate(aegis),
            "compensation_messages": len(vectors_out),
            "compensation_rate_hz": _rate(vectors_out),
            "valid_compensation_messages": len(valid),
            "preferred_observer": expected_observer,
            "preferred_selection_fraction": preferred / max(1, len(valid)),
            "finite_compensation": finite_vectors,
            "within_norm_limit": within_limit,
            "raw_sign_checks": len(sign_checks),
            "raw_sign_pass_fraction": (
                sum(sign_checks) / len(sign_checks) if sign_checks else 0.0
            ),
            "px4_setpoint_published": any(
                _boolean(values.get("px4_setpoint_published"))
                for _, values in aegis
            ),
            "runtime_average_ms": (
                statistics.fmean(runtime_executions)
                if runtime_executions else math.inf
            ),
            "runtime_p99_ms": _percentile(runtime_executions, 0.99),
            "runtime_worst_ms": max(runtime_executions, default=math.inf),
            "deadline_misses_10ms": sum(
                value >= 10.0 for value in runtime_executions
            ),
            "startup_runtime_worst_ms": max(executions, default=math.inf),
            "startup_deadline_misses_10ms": sum(
                value >= 10.0 for value in executions
            ),
            "runtime_outliers": [
                {
                    "elapsed_s": timestamp - aegis[0][0],
                    "execution_ms": value,
                    "valid": _boolean(values.get("valid")),
                    "fallback_state": values.get("fallback_state", ""),
                }
                for timestamp, value, values in sorted(
                    execution_records, key=lambda item: item[1], reverse=True,
                )[:10]
                if value >= 3.0
            ],
            "moving_setpoint": _moving_setpoint_metrics(
                setpoints[setpoint_topic],
            ),
        }
        metrics[namespace] = item
        checks = {
            "aura_rate": item["aura_rate_hz"] >= 180.0,
            "aegis_rate": item["aegis_rate_hz"] >= 90.0,
            "compensation_rate": item["compensation_rate_hz"] >= 90.0,
            "valid_compensation": item["valid_compensation_messages"] > 0,
            "finite": finite_vectors,
            "norm_limit": within_limit,
            "sign": bool(sign_checks) and all(sign_checks),
            "shadow_only": not item["px4_setpoint_published"],
            "runtime": (
                item["runtime_average_ms"] < 0.8
                and item["runtime_p99_ms"] < 2.0
                and item["runtime_worst_ms"] < 3.0
                and item["deadline_misses_10ms"] == 0
            ),
        }
        if mode == "MOVING":
            checks["moving_uio_selection"] = (
                item["preferred_selection_fraction"] >= 0.95
            )
            if closed_loop:
                setpoint = item["moving_setpoint"]
                checks["moving_velocity_command"] = (
                    setpoint["finite_velocity_messages"] > 0
                )
                checks["moving_acceleration_applied"] = (
                    setpoint["nonzero_acceleration_messages"] > 0
                )
        failed.extend(
            f"{namespace}:{name}" for name, passed in checks.items() if not passed
        )
    return {
        "status": (
            f"AEGIS_{mode}_{'CLOSED_LOOP_RUNTIME' if closed_loop else 'RUNTIME_SHADOW'}_"
            f"{'PASS' if not failed else 'FAIL'}"
        ),
        "pass": not failed,
        "scope": {
            "mode": mode,
            "shadow_mode": True,
            "px4_setpoint_published": False,
            "px4_adapter_enabled": closed_loop,
        },
        "bag": str(bag),
        "metrics": metrics,
        "failed_checks": failed,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate AEGIS shadow bag.")
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--mode", choices=("HOVER", "MOVING"), default="HOVER")
    parser.add_argument("--closed-loop", action="store_true")
    args = parser.parse_args()
    report = validate(args.bag, args.mode, args.closed_loop)
    _write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
