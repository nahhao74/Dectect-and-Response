from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from .dynamics import MotorModel, NominalDynamicsProvider
from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .hgdo_replay import (
    HGDO_EPSILON_CANDIDATES,
    ReplaySample,
    evaluate_observer,
    load_sequences,
)
from .input_audit import write_json_atomic
from .uio import LipschitzUnknownInputObserver, UioConfig
from .uio_replay import UIO_BANDWIDTH_CANDIDATES


BASELINE_TAU_CANDIDATES_S = (0.1, 0.2, 0.5, 1.0)
OUTPUT_GAIN_CANDIDATES = (2.25, 2.5, 2.75, 3.0, 3.5, 4.0)


@dataclass(frozen=True, slots=True)
class MovingCalibrationConfig:
    dt_s: float = 0.01
    baseline_tau_s: float = 0.1
    output_gain: float = 1.0
    baseline_warmup_s: float = 0.0
    baseline_residual_gate_m_s2: float = math.inf


class MovingCalibration:
    def __init__(self, config: MovingCalibrationConfig) -> None:
        self.config = config
        self.baseline = [0.0, 0.0]
        self.baseline_learning_s = 0.0

    def reset(self) -> None:
        self.baseline = [0.0, 0.0]
        self.baseline_learning_s = 0.0

    def update(
        self,
        estimate: tuple[float, float],
        baseline_enabled: bool,
    ) -> tuple[float, float]:
        residual = tuple(
            estimate[index] - self.baseline[index] for index in range(2)
        )
        if baseline_enabled and (
            self.baseline_learning_s < self.config.baseline_warmup_s
            or math.hypot(*residual)
            <= self.config.baseline_residual_gate_m_s2
        ):
            alpha = 1.0 - math.exp(
                -self.config.dt_s / self.config.baseline_tau_s,
            )
            self.baseline = [
                self.baseline[index]
                + alpha * (estimate[index] - self.baseline[index])
                for index in range(2)
            ]
            self.baseline_learning_s += self.config.dt_s
        return tuple(
            self.config.output_gain * (estimate[index] - self.baseline[index])
            for index in range(2)
        )


def fit_linear_drag(path: Path) -> dict[str, float | int]:
    groups: dict[tuple[str, str, str], list[dict[str, str]]] = defaultdict(list)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if (
                row["aura_mode"] == "MOVING"
                and row["aura_usable"] == "1"
                and row["aura_wind_active_label"] == "0"
                and row["allocator_hard_saturation"] == "0"
            ):
                groups[
                    row["source_vehicle"], row["flight_id"], row["scenario_id"]
                ].append(row)

    velocity_energy = velocity_residual = 0.0
    samples = 0
    for rows in groups.values():
        rows.sort(key=lambda row: float(row["record_time_s"]))
        dynamics = NominalDynamicsProvider()
        previous: tuple[float, tuple[float, float]] | None = None
        filtered_acceleration = [0.0, 0.0]
        segment_start_s = float(rows[0]["record_time_s"])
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
                segment_start_s = time_s
                continue
            nominal = dynamics.acceleration_xy_ned(
                tuple(float(row[f"motor_command_{index}"]) for index in range(4)),
                tuple(float(row[name]) for name in ("roll_rad", "pitch_rad", "yaw_rad")),
                dt_s,
            )
            measured = tuple(
                (velocity[index] - previous[1][index]) / dt_s
                for index in range(2)
            )
            alpha = dt_s / (0.1 + dt_s)
            filtered_acceleration = [
                filtered_acceleration[index]
                + alpha * (measured[index] - filtered_acceleration[index])
                for index in range(2)
            ]
            previous = time_s, velocity
            if (
                time_s - segment_start_s < 1.0
                or row["reference_transition_active"] == "1"
            ):
                continue
            for index in range(2):
                residual = filtered_acceleration[index] - nominal[index]
                velocity_energy += velocity[index] ** 2
                velocity_residual += velocity[index] * residual
                samples += 1

    coefficient = -velocity_residual / velocity_energy
    return {
        "linear_drag_xy_s_inv": coefficient,
        "samples": samples,
        "scenario_streams": len(groups),
    }


def _passes(metrics: dict[str, Any]) -> bool:
    return bool(
        metrics["event_recall"] >= 0.80
        and metrics["active_vector_rmse_m_s2"] <= 0.50
        and metrics["nominal_noise_rms_m_s2"] <= 0.20
        and metrics["direction_error_median_deg"] <= 20.0
        and metrics["saturation_fraction"] <= 0.01
    )


def _tune_observer(
    validation: list[list[ReplaySample]],
    holdout: list[list[ReplaySample]],
    observer_configs: list[Any],
    observer_factory: Callable[[Any], Any],
) -> dict[str, Any]:
    candidates = []
    for observer_config in observer_configs:
        for baseline_tau_s in BASELINE_TAU_CANDIDATES_S:
            for output_gain in OUTPUT_GAIN_CANDIDATES:
                calibration = MovingCalibrationConfig(
                    baseline_tau_s=baseline_tau_s,
                    output_gain=output_gain,
                )
                metrics = evaluate_observer(
                    validation,
                    lambda config=observer_config: observer_factory(config),
                    lambda config=calibration: MovingCalibration(config),
                )
                candidates.append({
                    "observer_config": asdict(observer_config),
                    "calibration": asdict(calibration),
                    "validation": metrics,
                    "validation_pass": _passes(metrics),
                })
    feasible = [item for item in candidates if item["validation_pass"]]
    selected = min(feasible or candidates, key=lambda item: (
        not item["validation_pass"],
        item["validation"]["latency_median_ms"],
        item["validation"]["active_vector_rmse_m_s2"],
        item["validation"]["nominal_noise_rms_m_s2"],
    ))
    observer_config = type(observer_configs[0])(**selected["observer_config"])
    calibration_config = MovingCalibrationConfig(**selected["calibration"])
    selected["development_holdout"] = evaluate_observer(
        holdout,
        lambda: observer_factory(observer_config),
        lambda: MovingCalibration(calibration_config),
    )
    selected["development_holdout_pass"] = _passes(
        selected["development_holdout"],
    )
    return {
        "pass": bool(feasible) and selected["development_holdout_pass"],
        "candidate_count": len(candidates),
        "selected": selected,
    }


def tune(dataset_root: Path) -> dict[str, Any]:
    drag = fit_linear_drag(dataset_root / "train" / "aura_control.csv.gz")
    model = MotorModel(linear_drag_xy_s_inv=float(drag["linear_drag_xy_s_inv"]))
    validation = load_sequences(
        dataset_root / "validation" / "aura_control.csv.gz",
        "MOVING",
        model,
    )
    holdout = load_sequences(
        dataset_root / "test" / "aura_control.csv.gz",
        "MOVING",
        model,
    )
    observers = {
        "HGDO": _tune_observer(
            validation,
            holdout,
            [HgdoConfig(epsilon=value) for value in HGDO_EPSILON_CANDIDATES],
            HighGainDisturbanceObserver,
        ),
        "UIO": _tune_observer(
            validation,
            holdout,
            [UioConfig(bandwidth_rad_s=value) for value in UIO_BANDWIDTH_CANDIDATES],
            LipschitzUnknownInputObserver,
        ),
    }
    passed = all(item["pass"] for item in observers.values())
    return {
        "status": (
            "WISE_MOVING_OBSERVER_BASELINE_PASS"
            if passed else "WISE_MOVING_OBSERVER_BASELINE_FAIL"
        ),
        "pass": passed,
        "scope": {"mode": "MOVING", "hover_modified": False},
        "physical_model_modified": False,
        "drag_calibration": drag,
        "baseline_policy": "update only while AURA reports no wind; freeze in wind",
        "acceptance": {
            "minimum_event_recall": 0.80,
            "maximum_active_vector_rmse_m_s2": 0.50,
            "maximum_nominal_noise_rms_m_s2": 0.20,
            "maximum_direction_error_median_deg": 20.0,
            "maximum_saturation_fraction": 0.01,
        },
        "selection_scope": "train nominal drag; validation selection; test holdout only",
        "observers": observers,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Tune WISE observers for MOVING.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = tune(args.dataset_root)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")
    raise SystemExit(0 if report["pass"] else 2)


if __name__ == "__main__":
    main()
