from __future__ import annotations

import argparse
import csv
import gzip
import math
import tempfile
from bisect import bisect_left, bisect_right
from collections import defaultdict
from pathlib import Path
from typing import Any

from aura_data_acquisition.common import load_yaml, package_share, write_json
from aura_data_acquisition.dataset_merge import build_dataset

from .interfaces import FlightModeXY
from .mode_manager import ModeManager, load_mode_manager_config
from .moving_runtime_validate import (
    ExpectedSequence,
    TIMESTAMP_TOLERANCE_US,
    _boolean,
    _diagnostic_values,
    _expected_sequences,
    _rate_hz,
)
from .tune_detector import _acceptance_config, _two_rate_metrics


Detection = tuple[bool, bool, FlightModeXY, bool]
ModeIndex = dict[tuple[str, str], tuple[list[float], list[FlightModeXY]]]


def _read_detections(
    bag: Path,
) -> tuple[dict[str, dict[int, Detection]], dict[str, dict[str, float]]]:
    import rosbag2_py
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.serialization import deserialize_message

    detections: dict[str, dict[int, Detection]] = {"A": {}, "B": {}}
    bag_times: dict[str, list[float]] = defaultdict(list)
    last_mode: dict[str, FlightModeXY | None] = {"A": None, "B": None}
    mode_switches = {"A": 0, "B": 0}
    topics = {
        "/uav_a/aura/detection": "A",
        "/uav_b/aura/detection": "B",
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
            mode = FlightModeXY(values["mode"])
        except (KeyError, TypeError, ValueError):
            continue
        valid = _boolean(values.get("valid", False))
        detections[vehicle][timestamp_us] = (
            valid and _boolean(values.get("wind_active", False)),
            valid,
            mode,
            _boolean(values.get("reference_transition", False)),
        )
        if last_mode[vehicle] is not None and mode is not last_mode[vehicle]:
            mode_switches[vehicle] += 1
        last_mode[vehicle] = mode
        bag_times[vehicle].append(timestamp_ns * 1e-9)
    rates = {
        vehicle: {
            "messages": len(bag_times[vehicle]),
            "rate_hz": _rate_hz(bag_times[vehicle]),
            "mode_switches": mode_switches[vehicle],
        }
        for vehicle in ("A", "B")
    }
    return detections, rates


def _join_mode(
    expected: list[ExpectedSequence],
    detections: dict[str, dict[int, Detection]],
    mode: FlightModeXY,
    expected_modes: ModeIndex,
) -> tuple[list[tuple[list[Any], list[bool]]], dict[str, float]]:
    ordered = {
        vehicle: sorted(values)
        for vehicle, values in detections.items()
    }
    alarms = []
    total = matched = valid = mode_matched = 0
    transition_total = transition_matched = 0
    for sequence, timestamps in expected:
        vehicle = sequence[0].source_vehicle
        values = []
        available = ordered[vehicle]
        for sample, timestamp_us in zip(sequence, timestamps):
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
            mode_times, modes = expected_modes[
                (sample.source_vehicle, sample.scenario_id)
            ]
            mode_index = max(
                0,
                bisect_right(mode_times, sample.time_s) - 1,
            )
            expected_mode = modes[mode_index]
            matched += detection is not None
            mode_matched += (
                detection is not None and detection[2] is expected_mode
            )
            valid += detection is not None and detection[1]
            if expected_mode is FlightModeXY.MOVING:
                transition_total += 1
                transition_matched += (
                    detection is not None
                    and detection[3] == sample.reference_transition
                )
            values.append(bool(detection is not None and detection[0]))
            total += 1
        alarms.append((sequence, values))
    coverage = {
        "expected_samples": total,
        "matched_samples": matched,
        "match_fraction": matched / total if total else 0.0,
        "mode_match_fraction": mode_matched / total if total else 0.0,
        "valid_fraction": valid / total if total else 0.0,
        "timestamp_tolerance_us": TIMESTAMP_TOLERANCE_US,
    }
    if transition_total:
        coverage["transition_match_fraction"] = (
            transition_matched / transition_total
        )
    return alarms, coverage


def _expected_runtime_modes(
    dataset_root: Path,
    model_config: Path,
    collection_config: Path,
) -> ModeIndex:
    path = dataset_root / "validation/aura_control.csv.gz"
    rows_by_vehicle: dict[str, list[dict[str, str]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            rows_by_vehicle[row["source_vehicle"]].append(row)
    command_hz = float(load_yaml(collection_config)["command_hz"])
    period_s = 1.0 / command_hz
    output: dict[
        tuple[str, str],
        tuple[list[float], list[FlightModeXY]],
    ] = {}
    for vehicle, rows in rows_by_vehicle.items():
        rows.sort(key=lambda row: float(row["record_time_s"]))
        manager = ModeManager(load_mode_manager_config(model_config))
        last_update_s = -math.inf
        for row in rows:
            time_s = float(row["record_time_s"])
            if time_s - last_update_s >= 0.9 * period_s:
                vx = float(row["vx_ref_body_flu_m_s"])
                vy = float(row["vy_ref_body_flu_m_s"])
                manager.update_mode_hint(
                    FlightModeXY.HOVER
                    if row["control_mode"].lower() == "position_hold"
                    else FlightModeXY.MOVING
                )
                last_update_s = time_s
            key = vehicle, row["scenario_id"]
            times, modes = output.setdefault(key, ([], []))
            times.append(time_s)
            modes.append(manager.mode)
    return output


def validate(
    bag: Path,
    campaign_root: Path,
    model_config: Path,
    collection_config: Path,
    signal_map: Path,
    scenario_dir: Path,
) -> dict[str, Any]:
    detections, runtime = _read_detections(bag)
    acceptance = _acceptance_config(model_config)
    results = {}
    failed = []
    with tempfile.TemporaryDirectory(prefix="aura_combined_runtime_") as temp:
        dataset_root = Path(temp) / "dataset"
        build_dataset(
            campaign_root,
            dataset_root,
            collection_config,
            signal_map,
            scenario_dir,
            overwrite=True,
        )
        expected_modes = _expected_runtime_modes(
            dataset_root,
            model_config,
            collection_config,
        )
        for mode in FlightModeXY:
            alarms, coverage = _join_mode(
                _expected_sequences(dataset_root, mode),
                detections,
                mode,
                expected_modes,
            )
            metrics = _two_rate_metrics(alarms, acceptance)
            results[mode.value] = {
                "coverage": coverage,
                "metrics": metrics,
            }
            if coverage["match_fraction"] < 0.95:
                failed.append(f"{mode.value}:timestamp_match")
            if coverage["mode_match_fraction"] < 0.95:
                failed.append(f"{mode.value}:mode_match")
            if coverage["valid_fraction"] < 0.90:
                failed.append(f"{mode.value}:valid")
            if (
                "transition_match_fraction" in coverage
                and coverage["transition_match_fraction"] < 0.95
            ):
                failed.append(f"{mode.value}:transition_match")
            if not metrics["boundary_adjusted"]["pass"]:
                failed.append(f"{mode.value}:detector_acceptance")
    for vehicle in ("A", "B"):
        if not 180.0 <= runtime[vehicle]["rate_hz"] <= 300.0:
            failed.append(f"{vehicle}:runtime_rate")
        if runtime[vehicle]["mode_switches"] < 2:
            failed.append(f"{vehicle}:mode_switches")
    passed = not failed
    return {
        "status": (
            "AURA_COMBINED_RUNTIME_SHADOW_PASS"
            if passed else "AURA_COMBINED_RUNTIME_SHADOW_FAIL"
        ),
        "pass": passed,
        "bag": str(bag),
        "campaign_root": str(campaign_root),
        "runtime": runtime,
        "modes": results,
        "failed_checks": failed,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Validate HOVER and MOVING in one mode-isolated runtime.",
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
