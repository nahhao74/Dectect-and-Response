from __future__ import annotations

import argparse
import csv
import gzip
import math
import statistics
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from .dynamics import MotorModel, NominalDynamicsProvider
from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .input_audit import write_json_atomic


HGDO_EPSILON_CANDIDATES = (
    0.015, 0.020, 0.025, 0.030, 0.050, 0.075, 0.10, 0.15, 0.20, 0.30, 0.50,
)


@dataclass(frozen=True, slots=True)
class ReplaySample:
    time_s: float
    velocity: tuple[float, float]
    nominal_acceleration: tuple[float, float]
    truth: tuple[float, float]
    active: bool
    disturbance_class: str
    wind_level: str


def load_sequences(
    path: Path,
    mode: str = "HOVER",
    model: MotorModel = MotorModel(),
) -> list[list[ReplaySample]]:
    groups: dict[tuple[str, str, str], list[dict[str, str]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if (
                row["aura_mode"] == mode
                and row["aura_usable"] == "1"
                and row["allocator_hard_saturation"] == "0"
            ):
                groups[
                    row["source_vehicle"], row["flight_id"], row["scenario_id"]
                ].append(row)

    sequences: list[list[ReplaySample]] = []
    for rows in groups.values():
        rows.sort(key=lambda row: float(row["record_time_s"]))
        dynamics = NominalDynamicsProvider(model)
        previous_time: float | None = None
        sequence: list[ReplaySample] = []
        for row in rows:
            time_s = float(row["record_time_s"])
            dt_s = 0.01 if previous_time is None else time_s - previous_time
            previous_time = time_s
            if not 0.0 < dt_s <= 0.03:
                if sequence:
                    sequences.append(sequence)
                sequence = []
                dynamics.reset()
                continue
            velocity = float(row["vx_m_s"]), float(row["vy_m_s"])
            nominal = dynamics.acceleration_xy_ned(
                tuple(float(row[f"motor_command_{index}"]) for index in range(4)),
                tuple(float(row[name]) for name in ("roll_rad", "pitch_rad", "yaw_rad")),
                dt_s,
                velocity,
            )
            sequence.append(ReplaySample(
                time_s,
                velocity,
                nominal,
                (
                    float(row["force_enu_y_n"]) / 2.3,
                    float(row["force_enu_x_n"]) / 2.3,
                ),
                row["aura_wind_active_label"] == "1",
                row["disturbance_class"],
                row["aura_wind_level"],
            ))
        if sequence:
            sequences.append(sequence)
    return sequences


def evaluate_observer(
    sequences: list[list[ReplaySample]],
    observer_factory: Callable[[], Any],
    calibration_factory: Callable[[], Any] | None = None,
) -> dict[str, Any]:
    active_error: list[float] = []
    direction_error: list[float] = []
    nominal_norm: list[float] = []
    latencies: list[float] = []
    saturated = total = 0
    events = 0
    event_ratios: dict[str, list[float]] = defaultdict(list)
    for sequence in sequences:
        observer = observer_factory()
        calibration = calibration_factory() if calibration_factory else None
        observer.reset(sequence[0].velocity)
        event_start = next((sample.time_s for sample in sequence if sample.active), None)
        event_peak = max(
            (math.hypot(*sample.truth) for sample in sequence if sample.active),
            default=0.0,
        )
        events += int(event_start is not None)
        detected = False
        maximum_projection = 0.0
        for sample in sequence:
            output = observer.update(sample.velocity, sample.nominal_acceleration)
            total += 1
            saturated += int(output.saturated)
            estimate = (
                calibration.update(output.disturbance_xy_m_s2, not sample.active)
                if calibration is not None else output.disturbance_xy_m_s2
            )
            if sample.active:
                active_error.append(sum(
                    (estimate[index] - sample.truth[index]) ** 2
                    for index in range(2)
                ))
                estimate_norm = math.hypot(*estimate)
                truth_norm = math.hypot(*sample.truth)
                if estimate_norm > 0.05 and truth_norm > 0.05:
                    cosine = max(-1.0, min(1.0, sum(
                        estimate[index] * sample.truth[index]
                        for index in range(2)
                    ) / (estimate_norm * truth_norm)))
                    direction_error.append(math.acos(cosine))
                if (
                    not detected
                    and event_start is not None
                    and event_peak > 0.0
                    and truth_norm > 0.0
                    and sum(
                        estimate[index] * sample.truth[index]
                        for index in range(2)
                    ) / truth_norm >= 0.5 * event_peak
                ):
                    latencies.append(sample.time_s - event_start)
                    detected = True
                if truth_norm > 0.0:
                    maximum_projection = max(
                        maximum_projection,
                        sum(
                            estimate[index] * sample.truth[index]
                            for index in range(2)
                        ) / truth_norm,
                    )
            else:
                nominal_norm.append(math.hypot(*estimate))
        if event_start is not None and event_peak > 0.0:
            active_sample = max(
                (sample for sample in sequence if sample.active),
                key=lambda sample: math.hypot(*sample.truth),
            )
            key = f"{active_sample.disturbance_class}:{active_sample.wind_level}"
            event_ratios[key].append(maximum_projection / event_peak)
    nominal_sorted = sorted(nominal_norm)
    return {
        "active_vector_rmse_m_s2": math.sqrt(statistics.fmean(active_error)),
        "nominal_noise_rms_m_s2": math.sqrt(statistics.fmean(
            value * value for value in nominal_norm
        )),
        "nominal_p95_m_s2": nominal_sorted[int(0.95 * (len(nominal_sorted) - 1))],
        "latency_median_ms": (
            1000.0 * statistics.median(latencies)
            if latencies else float("inf")
        ),
        "direction_error_median_deg": (
            math.degrees(statistics.median(direction_error))
            if direction_error else float("inf")
        ),
        "detected_events": len(latencies),
        "events": events,
        "event_recall": len(latencies) / max(1, events),
        "event_projection_ratio_by_class_level": {
            key: {
                "events": len(values),
                "median": statistics.median(values),
                "maximum": max(values),
            }
            for key, values in sorted(event_ratios.items())
        },
        "saturation_fraction": saturated / max(1, total),
        "samples": total,
    }


def evaluate(
    sequences: list[list[ReplaySample]],
    config: HgdoConfig,
) -> dict[str, Any]:
    return evaluate_observer(
        sequences,
        lambda: HighGainDisturbanceObserver(config),
    )


def tune(dataset_root: Path) -> dict[str, Any]:
    validation = load_sequences(dataset_root / "validation" / "aura_control.csv.gz")
    holdout = load_sequences(dataset_root / "test" / "aura_control.csv.gz")
    candidates = []
    for epsilon in HGDO_EPSILON_CANDIDATES:
        config = HgdoConfig(epsilon=epsilon)
        metrics = evaluate(validation, config)
        candidates.append({"config": asdict(config), "validation": metrics})
    feasible = [
        item for item in candidates
        if item["validation"]["event_recall"] >= 0.80
        and item["validation"]["saturation_fraction"] <= 0.01
    ]
    selected = min(feasible or candidates, key=lambda item: (
        item["validation"]["active_vector_rmse_m_s2"]
        + item["validation"]["nominal_noise_rms_m_s2"]
        + item["validation"]["latency_median_ms"] / 1000.0,
        item["validation"]["saturation_fraction"],
    ))
    selected["development_holdout"] = evaluate(
        holdout, HgdoConfig(**selected["config"]),
    )
    return {
        "status": (
            "WISE_HGDO_BASELINE_PASS"
            if feasible else "WISE_HGDO_BASELINE_FAIL"
        ),
        "pass": bool(feasible),
        "selection_status": (
            "feasible" if feasible else "diagnostic_no_feasible_candidate"
        ),
        "acceptance": {
            "minimum_event_recall": 0.80,
            "maximum_saturation_fraction": 0.01,
        },
        "selection_scope": "validation only; test is development holdout",
        "physical_model_modified": False,
        "candidate_count": len(candidates),
        "selected": selected,
        "candidates": candidates,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Tune WISE HGDO for HOVER.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = tune(args.dataset_root)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
