from __future__ import annotations

import argparse
import csv
import gzip
import math
import statistics
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path
from typing import Any

from .dynamics import MotorModel, NominalDynamicsProvider
from .input_audit import write_json_atomic


def evaluate_split(
    path: Path,
    allowed_stages: set[str] | None = None,
) -> dict[str, Any]:
    groups: dict[tuple[str, str, str], list[dict[str, str]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if (
                row["aura_mode"] == "HOVER"
                and row["aura_usable"] == "1"
                and row["aura_wind_active_label"] == "0"
                and row["allocator_hard_saturation"] == "0"
                and (
                    allowed_stages is None
                    or row["aura_stage"] in allowed_stages
                )
            ):
                groups[
                    row["source_vehicle"], row["flight_id"], row["scenario_id"]
                ].append(row)

    residuals = ([], [])
    for rows in groups.values():
        rows.sort(key=lambda row: float(row["record_time_s"]))
        dynamics = NominalDynamicsProvider()
        previous: tuple[float, tuple[float, float]] | None = None
        filtered = [0.0, 0.0]
        start = float(rows[0]["record_time_s"])
        for row in rows:
            time_s = float(row["record_time_s"])
            velocity = float(row["vx_m_s"]), float(row["vy_m_s"])
            if previous is None:
                previous = time_s, velocity
                continue
            dt_s = time_s - previous[0]
            if not 0.0 < dt_s <= 0.03:
                dynamics.reset()
                previous = time_s, velocity
                start = time_s
                continue
            nominal = dynamics.acceleration_xy_ned(
                tuple(float(row[f"motor_command_{index}"]) for index in range(4)),
                tuple(float(row[name]) for name in ("roll_rad", "pitch_rad", "yaw_rad")),
                dt_s,
            )
            measured = (
                (velocity[0] - previous[1][0]) / dt_s,
                (velocity[1] - previous[1][1]) / dt_s,
            )
            alpha = dt_s / (0.1 + dt_s)
            filtered = [
                filtered[index] + alpha * (measured[index] - filtered[index])
                for index in range(2)
            ]
            previous = time_s, velocity
            if time_s - start < 1.0 or row["reference_transition_active"] == "1":
                continue
            for index in range(2):
                residuals[index].append(filtered[index] - nominal[index])

    samples = len(residuals[0])
    bias = [
        statistics.fmean(axis) if axis else float("inf")
        for axis in residuals
    ]
    rmse = math.sqrt(statistics.fmean(
        value * value for axis in residuals for value in axis
    )) if samples else float("inf")
    passed = bool(
        samples >= 1000
        and math.hypot(*bias) <= 0.25
        and rmse <= 0.5
    )
    return {
        "path": str(path),
        "pass": passed,
        "samples": samples,
        "scenario_streams": len(groups),
        "bias_ned_m_s2": {"north": bias[0], "east": bias[1]},
        "bias_norm_m_s2": math.hypot(*bias),
        "rmse_m_s2": rmse,
    }


def evaluate(dataset_root: Path) -> dict[str, Any]:
    splits = {
        split: evaluate_split(
            dataset_root / split / "aura_control.csv.gz",
            {"01_hover_nominal"} if split == "train" else None,
        )
        for split in ("train", "validation", "test")
    }
    passed = all(result["pass"] for result in splits.values())
    return {
        "status": (
            "WISE_NOMINAL_DYNAMICS_PASS"
            if passed else "WISE_NOMINAL_DYNAMICS_FAIL"
        ),
        "pass": passed,
        "scope": {
            "mode": "HOVER",
            "train_stage": "01_hover_nominal",
            "evaluation_condition": "wind label inactive; label is evaluation-only",
        },
        "frame": "NED",
        "battery_modeling": False,
        "motor_model": asdict(MotorModel()),
        "acceptance": {
            "minimum_samples_per_split": 1000,
            "maximum_bias_norm_m_s2": 0.25,
            "maximum_rmse_m_s2": 0.5,
        },
        "splits": splits,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Replay WISE nominal HOVER dynamics.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = evaluate(args.dataset_root)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
