from __future__ import annotations

import argparse
import csv
import gzip
import tempfile
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path
from typing import Any

from aura_data_acquisition.common import package_share, write_json
from aura_data_acquisition.dataset_merge import build_dataset

from .interfaces import FlightModeXY
from .tune_detector import (
    FastSample,
    _acceptance_config,
    _imu_sequences,
    _two_rate_metrics,
)


Detection = tuple[bool, bool, bool]
ExpectedSequence = tuple[list[FastSample], list[int]]
TIMESTAMP_TOLERANCE_US = 2


def _boolean(value: Any) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def _diagnostic_values(message: Any) -> dict[str, str]:
    return {
        item.key: item.value
        for status in message.status
        for item in status.values
    }


def _rate_hz(timestamps_s: list[float]) -> float:
    if len(timestamps_s) < 2:
        return 0.0
    span = timestamps_s[-1] - timestamps_s[0]
    return (len(timestamps_s) - 1) / span if span > 0.0 else 0.0


def _read_detections(
    bag: Path,
) -> tuple[dict[str, dict[int, Detection]], dict[str, dict[str, float]]]:
    import rosbag2_py
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.serialization import deserialize_message

    detections: dict[str, dict[int, Detection]] = {
        "A": {},
        "B": {},
    }
    bag_times: dict[str, list[float]] = defaultdict(list)
    topics = {
        "/uav_a/aura/moving_detection": "A",
        "/uav_b/aura/moving_detection": "B",
    }
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    while reader.has_next():
        topic, payload, timestamp_ns = reader.read_next()
        vehicle = topics.get(topic)
        if vehicle is None:
            continue
        values = _diagnostic_values(
            deserialize_message(payload, DiagnosticArray),
        )
        try:
            timestamp_us = int(values["timestamp_us"])
        except (KeyError, TypeError, ValueError):
            continue
        valid = _boolean(values.get("valid", False))
        detections[vehicle][timestamp_us] = (
            valid and _boolean(values.get("wind_active", False)),
            valid,
            _boolean(values.get("reference_transition", False)),
        )
        bag_times[vehicle].append(timestamp_ns * 1e-9)
    rates = {
        vehicle: {
            "messages": len(bag_times[vehicle]),
            "rate_hz": _rate_hz(bag_times[vehicle]),
        }
        for vehicle in ("A", "B")
    }
    return detections, rates


def _expected_sequences(
    dataset_root: Path,
    mode: FlightModeXY = FlightModeXY.MOVING,
) -> list[ExpectedSequence]:
    split = dataset_root / "validation"
    sequences = _imu_sequences(
        split / "aura_imu.csv.gz",
        split / "aura_control.csv.gz",
        mode,
    )
    timestamps: dict[tuple[str, str, float], int] = {}
    with gzip.open(
        split / "aura_imu.csv.gz", "rt", newline="", encoding="utf-8",
    ) as stream:
        for row in csv.DictReader(stream):
            if row.get("aura_mode") != mode.value:
                continue
            try:
                key = (
                    row["source_vehicle"],
                    row["scenario_id"],
                    float(row["record_time_s"]),
                )
                timestamps[key] = int(float(row["timestamp_sample_us"]))
            except (KeyError, TypeError, ValueError):
                continue
    output: list[ExpectedSequence] = []
    for sequence in sequences:
        sample_timestamps = [
            timestamps[
                (
                    sample.source_vehicle,
                    sample.scenario_id,
                    sample.time_s,
                )
            ]
            for sample in sequence
        ]
        output.append((sequence, sample_timestamps))
    return output


def _join_detections(
    expected: list[ExpectedSequence],
    detections: dict[str, dict[int, Detection]],
) -> tuple[list[tuple[list[FastSample], list[bool]]], dict[str, float]]:
    alarms = []
    ordered_timestamps = {
        vehicle: sorted(values)
        for vehicle, values in detections.items()
    }
    total = matched = valid = transition_matched = 0
    for sequence, timestamps in expected:
        vehicle = sequence[0].source_vehicle
        values = []
        for sample, timestamp_us in zip(sequence, timestamps):
            available = ordered_timestamps[vehicle]
            index = bisect_left(available, timestamp_us)
            candidates = available[max(0, index - 1):index + 1]
            nearest = min(
                candidates,
                key=lambda value: abs(value - timestamp_us),
                default=None,
            )
            detection = (
                detections[vehicle][nearest]
                if nearest is not None
                and abs(nearest - timestamp_us) <= TIMESTAMP_TOLERANCE_US
                else None
            )
            matched += detection is not None
            valid += detection is not None and detection[1]
            transition_matched += (
                detection is not None
                and detection[2] == sample.reference_transition
            )
            values.append(detection[0] if detection is not None else False)
            total += 1
        alarms.append((sequence, values))
    return alarms, {
        "expected_samples": total,
        "matched_samples": matched,
        "match_fraction": matched / total if total else 0.0,
        "valid_fraction": valid / total if total else 0.0,
        "transition_match_fraction": (
            transition_matched / total if total else 0.0
        ),
        "timestamp_tolerance_us": TIMESTAMP_TOLERANCE_US,
    }


def validate(
    bag: Path,
    campaign_root: Path,
    model_config: Path,
    collection_config: Path,
    signal_map: Path,
    scenario_dir: Path,
) -> dict[str, Any]:
    detections, rates = _read_detections(bag)
    with tempfile.TemporaryDirectory(prefix="aura_moving_runtime_") as temp:
        dataset_root = Path(temp) / "dataset"
        build_dataset(
            campaign_root,
            dataset_root,
            collection_config,
            signal_map,
            scenario_dir,
            overwrite=True,
        )
        alarms, coverage = _join_detections(
            _expected_sequences(dataset_root),
            detections,
        )
        metrics = _two_rate_metrics(
            alarms,
            _acceptance_config(model_config),
        )
    failed = []
    if coverage["match_fraction"] < 0.95:
        failed.append("timestamp_match_fraction")
    if coverage["valid_fraction"] < 0.95:
        failed.append("valid_fraction")
    if coverage["transition_match_fraction"] < 0.95:
        failed.append("transition_match_fraction")
    for vehicle in ("A", "B"):
        if rates[vehicle]["rate_hz"] < 180.0:
            failed.append(f"{vehicle}:runtime_rate")
    if not metrics["boundary_adjusted"]["pass"]:
        failed.append("detector_acceptance")
    passed = not failed
    return {
        "status": (
            "AURA_MOVING_RUNTIME_SHADOW_PASS"
            if passed else "AURA_MOVING_RUNTIME_SHADOW_FAIL"
        ),
        "pass": passed,
        "bag": str(bag),
        "campaign_root": str(campaign_root),
        "coverage": coverage,
        "runtime": rates,
        "metrics": metrics,
        "failed_checks": failed,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Validate live AURA MOVING runtime output against raw labels.",
    )
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--campaign-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument(
        "--model-config",
        default=str(package_share() / "config/model.yaml"),
        type=Path,
    )
    parser.add_argument(
        "--collection-config",
        default=str(package_share() / "config/aura_collection.yaml"),
        type=Path,
    )
    parser.add_argument(
        "--signal-map",
        default=str(package_share() / "config/signal_map.yaml"),
        type=Path,
    )
    parser.add_argument(
        "--scenario-dir",
        default=str(package_share() / "scenarios"),
        type=Path,
    )
    args = parser.parse_args()
    report = validate(
        args.bag.resolve(),
        args.campaign_root.resolve(),
        args.model_config.resolve(),
        args.collection_config.resolve(),
        args.signal_map.resolve(),
        args.scenario_dir.resolve(),
    )
    write_json(args.report.resolve(), report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
