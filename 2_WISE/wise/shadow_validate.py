from __future__ import annotations

import argparse
import bisect
import csv
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import rosbag2_py
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from rclpy.serialization import deserialize_message

from .dynamics import MotorModel
from .input_audit import write_json_atomic


EXPECTED_REASONS = {
    "AURA unavailable, invalid, or not MOVING",
    "input unavailable, stale, or disarmed",
    "shadow estimates only",
}


def _percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[int(fraction * (len(ordered) - 1))] if ordered else math.inf


def _load_control(path: Path) -> tuple[list[float], list[dict[str, str]]]:
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    return [float(row["wall_time_s"]) for row in rows], rows


def _nearest(
    times: list[float],
    rows: list[dict[str, str]],
    timestamp_s: float,
) -> dict[str, str] | None:
    index = bisect.bisect_left(times, timestamp_s)
    candidates = [
        item for item in (index - 1, index) if 0 <= item < len(times)
    ]
    if not candidates:
        return None
    nearest = min(candidates, key=lambda item: abs(times[item] - timestamp_s))
    return rows[nearest] if abs(times[nearest] - timestamp_s) <= 0.03 else None


def _estimate_metrics(
    samples: list[tuple[float, float, float]],
    control: tuple[list[float], list[dict[str, str]]],
) -> dict[str, Any]:
    times, rows = control
    event_start_s: dict[str, float] = {}
    for row in rows:
        if math.hypot(
            float(row["force_enu_x_n"]), float(row["force_enu_y_n"]),
        ) / MotorModel().mass_kg > 0.01:
            event_start_s.setdefault(
                row["scenario_id"], float(row["wall_time_s"]),
            )
    aligned_timestamps: list[float] = []
    active_error: list[float] = []
    active_error_by_class: dict[str, list[float]] = defaultdict(list)
    settled_error: list[float] = []
    settled_error_by_class: dict[str, list[float]] = defaultdict(list)
    active_vectors: list[tuple[float, float, float, float]] = []
    active_vectors_by_class: dict[
        str, list[tuple[float, float, float, float]]
    ] = defaultdict(list)
    direction_error: list[float] = []
    events: dict[str, list[tuple[float, float, float, float, float]]] = defaultdict(list)
    for timestamp_s, estimate_x, estimate_y in samples:
        row = _nearest(times, rows, timestamp_s)
        if row is None:
            continue
        aligned_timestamps.append(timestamp_s)
        truth_x = float(row["force_enu_y_n"]) / MotorModel().mass_kg
        truth_y = float(row["force_enu_x_n"]) / MotorModel().mass_kg
        truth_norm = math.hypot(truth_x, truth_y)
        if truth_norm <= 0.01:
            continue
        squared_error = (
            (estimate_x - truth_x) ** 2 + (estimate_y - truth_y) ** 2
        )
        active_error.append(squared_error)
        disturbance_class = row.get("disturbance_class", "unknown")
        active_error_by_class[disturbance_class].append(squared_error)
        if timestamp_s - event_start_s[row["scenario_id"]] >= 0.25:
            settled_error.append(squared_error)
            settled_error_by_class[disturbance_class].append(squared_error)
        active_vectors.append((estimate_x, estimate_y, truth_x, truth_y))
        active_vectors_by_class[disturbance_class].append(
            (estimate_x, estimate_y, truth_x, truth_y),
        )
        estimate_norm = math.hypot(estimate_x, estimate_y)
        if estimate_norm > 0.05 and truth_norm > 0.05:
            cosine = max(-1.0, min(
                1.0,
                (estimate_x * truth_x + estimate_y * truth_y)
                / (estimate_norm * truth_norm),
            ))
            direction_error.append(math.degrees(math.acos(cosine)))
        events[row["scenario_id"]].append(
            (timestamp_s, estimate_x, estimate_y, truth_x, truth_y)
        )

    latencies_ms: list[float] = []
    for event in events.values():
        peak = max(math.hypot(item[3], item[4]) for item in event)
        detected = next((
            item for item in event
            if (item[1] * item[3] + item[2] * item[4])
            / max(math.hypot(item[3], item[4]), 1e-9) >= 0.5 * peak
        ), None)
        if detected is not None:
            latencies_ms.append(1000.0 * (detected[0] - event[0][0]))

    intervals = [
        current - previous
        for previous, current in zip(
            aligned_timestamps, aligned_timestamps[1:],
        )
        if 0.0 < current - previous <= 0.05
    ]

    def scaled_metrics(
        vectors: list[tuple[float, float, float, float]],
    ) -> tuple[float, float]:
        energy = sum(x**2 + y**2 for x, y, _, _ in vectors)
        scale = (
            sum(x * tx + y * ty for x, y, tx, ty in vectors) / energy
            if energy > 0.0 else math.nan
        )
        error = [
            (scale * x - tx) ** 2 + (scale * y - ty) ** 2
            for x, y, tx, ty in vectors
        ]
        return scale, (
            math.sqrt(statistics.fmean(error)) if error else math.inf
        )

    optimal_scale, scaled_rmse = scaled_metrics(active_vectors)
    scaled_by_class = {
        name: scaled_metrics(vectors)
        for name, vectors in sorted(active_vectors_by_class.items())
    }
    event_gain_trend: dict[str, list[float]] = defaultdict(list)
    for event in events.values():
        gains = [
            (x * tx + y * ty) / max(tx**2 + ty**2, 1e-9)
            for _, x, y, tx, ty in event
        ]
        split = max(1, len(gains) // 2)
        first = statistics.median(gains[:split])
        second = statistics.median(gains[split:]) if gains[split:] else first
        row = _nearest(times, rows, event[0][0])
        event_gain_trend[
            row.get("disturbance_class", "unknown") if row else "unknown"
        ].append(second / first if abs(first) > 1e-9 else math.nan)
    return {
        "messages": len(samples),
        "aligned_messages": len(aligned_timestamps),
        "effective_rate_hz": (
            len(intervals) / sum(intervals) if intervals else 0.0
        ),
        "active_vector_rmse_m_s2": (
            math.sqrt(statistics.fmean(active_error))
            if active_error else math.inf
        ),
        "active_vector_rmse_by_class_m_s2": {
            name: math.sqrt(statistics.fmean(values))
            for name, values in sorted(active_error_by_class.items())
        },
        "settled_active_vector_rmse_m_s2": (
            math.sqrt(statistics.fmean(settled_error))
            if settled_error else math.inf
        ),
        "settled_active_vector_rmse_by_class_m_s2": {
            name: math.sqrt(statistics.fmean(values))
            for name, values in sorted(settled_error_by_class.items())
        },
        "direction_error_median_deg": (
            statistics.median(direction_error)
            if direction_error else math.inf
        ),
        "diagnostic_optimal_output_scale": optimal_scale,
        "diagnostic_scaled_active_vector_rmse_m_s2": scaled_rmse,
        "diagnostic_optimal_output_scale_by_class": {
            name: values[0] for name, values in scaled_by_class.items()
        },
        "diagnostic_scaled_rmse_by_class_m_s2": {
            name: values[1] for name, values in scaled_by_class.items()
        },
        "diagnostic_second_half_gain_ratio_by_class": {
            name: statistics.median(values)
            for name, values in sorted(event_gain_trend.items())
            if values and all(math.isfinite(value) for value in values)
        },
        "event_recall": len(latencies_ms) / max(1, len(events)),
        "detected_events": len(latencies_ms),
        "events": len(events),
        "latency_median_ms": (
            statistics.median(latencies_ms) if latencies_ms else math.inf
        ),
    }


def validate(
    bag: Path,
    campaign_root: Path,
    mode: str = "HOVER",
    stage: str = "03_hover_wind",
) -> dict[str, Any]:
    mode = mode.upper()
    control = {
        namespace: _load_control(
            next((campaign_root / stage / vehicle).glob("*_control.csv"))
        )
        for namespace, vehicle in (("uav_a", "A"), ("uav_b", "B"))
    }
    campaign_start_s = min(values[0][0] for values in control.values())
    campaign_end_s = max(values[0][-1] for values in control.values())
    estimates: dict[str, list[tuple[float, float, float]]] = defaultdict(list)
    diagnostics: dict[
        str, list[tuple[float, str, dict[str, str]]]
    ] = defaultdict(list)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    while reader.has_next():
        topic, payload, timestamp_ns = reader.read_next()
        if topic.endswith("/diagnostics"):
            message = deserialize_message(payload, DiagnosticArray)
            if message.status:
                status = message.status[0]
                diagnostics[topic].append((
                    timestamp_ns * 1e-9,
                    status.message,
                    {item.key: item.value for item in status.values},
                ))
        elif topic.endswith("/disturbance_ned"):
            message = deserialize_message(payload, Vector3Stamped)
            estimates[topic].append((
                timestamp_ns * 1e-9,
                float(message.vector.x),
                float(message.vector.y),
            ))

    estimate_metrics = {}
    failed_checks: list[str] = []
    for namespace in ("uav_a", "uav_b"):
        for observer in ("hgdo", "uio"):
            topic = f"/{namespace}/wise/{observer}/disturbance_ned"
            metrics = _estimate_metrics(estimates[topic], control[namespace])
            estimate_metrics[topic] = metrics
            if not 95.0 <= metrics["effective_rate_hz"] <= 105.0:
                failed_checks.append(f"{topic}:rate")
            if metrics["event_recall"] < 0.80:
                failed_checks.append(f"{topic}:event_recall")
            if mode == "MOVING" and (
                metrics["active_vector_rmse_m_s2"] > 0.50
                or metrics["direction_error_median_deg"] > 20.0
            ):
                failed_checks.append(f"{topic}:moving_accuracy")

    diagnostic_metrics = {}
    limits = {"hgdo": (1.0, 1.5), "uio": (2.0, 2.5)}
    for topic, records in diagnostics.items():
        records = [
            item for item in records
            if campaign_start_s <= item[0] <= campaign_end_s
        ]
        valid = [
            values for _, _, values in records if values.get("valid") == "True"
        ]
        reasons = Counter(reason for _, reason, _ in records)
        unexpected = sorted(set(reasons) - EXPECTED_REASONS)
        item: dict[str, Any] = {
            "messages": len(records),
            "valid_messages": len(valid),
            "reasons": dict(reasons),
            "unexpected_reasons": unexpected,
        }
        if unexpected or not valid:
            failed_checks.append(f"{topic}:diagnostic_contract")
        for observer, (p99_limit, worst_limit) in limits.items():
            execution = [
                float(values[f"{observer}_execution_ms"])
                for values in valid
                if f"{observer}_execution_ms" in values
            ]
            saturated = sum(
                values.get(f"{observer}_saturated") == "True"
                for values in valid
            )
            item[observer] = {
                "p99_ms": _percentile(execution, 0.99),
                "worst_ms": max(execution, default=math.inf),
                "deadline_misses_10ms": sum(value >= 10.0 for value in execution),
                "saturation_fraction": saturated / max(1, len(valid)),
            }
            metrics = item[observer]
            if (
                metrics["p99_ms"] >= p99_limit
                or metrics["worst_ms"] >= worst_limit
                or metrics["deadline_misses_10ms"]
                or metrics["saturation_fraction"] > 0.01
            ):
                failed_checks.append(f"{topic}:{observer}_runtime")
        disagreement = [
            float(values["observer_disagreement_m_s2"])
            for values in valid
            if "observer_disagreement_m_s2" in values
        ]
        item["observer_disagreement_m_s2"] = {
            "median": statistics.median(disagreement) if disagreement else math.inf,
            "p95": _percentile(disagreement, 0.95),
        }
        if not disagreement or not all(math.isfinite(value) for value in disagreement):
            failed_checks.append(f"{topic}:observer_disagreement")
        diagnostic_metrics[topic] = item

    for namespace in ("uav_a", "uav_b"):
        topic = f"/{namespace}/wise/diagnostics"
        if topic not in diagnostic_metrics:
            failed_checks.append(f"{topic}:missing")

    passed = not failed_checks
    return {
        "status": (
            f"WISE_{mode}_RUNTIME_SHADOW_PASS"
            if passed else f"WISE_{mode}_RUNTIME_SHADOW_FAIL"
        ),
        "pass": passed,
        "scope": {"mode": mode, "compensation_enabled": False},
        "bag": str(bag),
        "campaign_root": str(campaign_root),
        "estimate_metrics": estimate_metrics,
        "diagnostic_metrics": diagnostic_metrics,
        "failed_checks": failed_checks,
        "selection_written": False,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Validate WISE runtime shadow against Gazebo truth.",
    )
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--campaign-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--mode", choices=("HOVER", "MOVING"), default="HOVER")
    parser.add_argument("--stage", default="03_hover_wind")
    args = parser.parse_args()
    report = validate(args.bag, args.campaign_root, args.mode, args.stage)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
