from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable

from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .hgdo_replay import ReplaySample, evaluate_observer, load_sequences
from .input_audit import write_json_atomic
from .uio import LipschitzUnknownInputObserver, UioConfig


class MissingMeasurementObserver:
    def __init__(self, observer: Any, every: int) -> None:
        self.observer = observer
        self.every = every
        self.count = 0

    def reset(self, velocity: tuple[float, float]) -> None:
        self.observer.reset(velocity)
        self.count = 0

    def update(
        self,
        velocity: tuple[float, float],
        nominal_acceleration: tuple[float, float],
    ) -> Any:
        self.count += 1
        return self.observer.update(
            velocity,
            nominal_acceleration,
            sample_is_new=self.count % self.every != 0,
        )


class VelocityBiasObserver:
    def __init__(self, observer: Any, bias: tuple[float, float]) -> None:
        self.observer = observer
        self.bias = bias

    def _biased(self, velocity: tuple[float, float]) -> tuple[float, float]:
        return tuple(
            velocity[index] + self.bias[index] for index in range(2)
        )

    def reset(self, velocity: tuple[float, float]) -> None:
        self.observer.reset(self._biased(velocity))

    def update(
        self,
        velocity: tuple[float, float],
        nominal_acceleration: tuple[float, float],
    ) -> Any:
        return self.observer.update(
            self._biased(velocity),
            nominal_acceleration,
        )


class SingleOutlierObserver:
    def __init__(
        self,
        observer: Any,
        at_sample: int = 500,
        offset: tuple[float, float] = (2.0, -2.0),
    ) -> None:
        self.observer = observer
        self.at_sample = at_sample
        self.offset = offset
        self.count = 0

    def reset(self, velocity: tuple[float, float]) -> None:
        self.observer.reset(velocity)
        self.count = 0

    def update(
        self,
        velocity: tuple[float, float],
        nominal_acceleration: tuple[float, float],
    ) -> Any:
        self.count += 1
        if self.count == self.at_sample:
            velocity = tuple(
                velocity[index] + self.offset[index] for index in range(2)
            )
        return self.observer.update(velocity, nominal_acceleration)


def _scale_nominal(
    sequences: list[list[ReplaySample]],
    scale: float,
) -> list[list[ReplaySample]]:
    return [
        [
            replace(
                sample,
                nominal_acceleration=tuple(
                    scale * value for value in sample.nominal_acceleration
                ),
            )
            for sample in sequence
        ]
        for sequence in sequences
    ]


def evaluate_cases(
    sequences: list[list[ReplaySample]],
    observer_factory: Callable[[], Any],
) -> dict[str, Any]:
    cases = {
        "baseline": evaluate_observer(sequences, observer_factory),
        "nominal_scale_minus_10_percent": evaluate_observer(
            _scale_nominal(sequences, 0.9),
            observer_factory,
        ),
        "nominal_scale_plus_10_percent": evaluate_observer(
            _scale_nominal(sequences, 1.1),
            observer_factory,
        ),
        "missing_1_percent": evaluate_observer(
            sequences,
            lambda: MissingMeasurementObserver(observer_factory(), 100),
        ),
        "missing_5_percent": evaluate_observer(
            sequences,
            lambda: MissingMeasurementObserver(observer_factory(), 20),
        ),
        "measurement_jitter_10_20_ms": evaluate_observer(
            sequences,
            lambda: MissingMeasurementObserver(observer_factory(), 2),
        ),
        "velocity_bias_0_05_m_s": evaluate_observer(
            sequences,
            lambda: VelocityBiasObserver(observer_factory(), (0.05, -0.05)),
        ),
        "single_velocity_outlier_2_m_s": evaluate_observer(
            sequences,
            lambda: SingleOutlierObserver(observer_factory()),
        ),
    }
    passed = all(
        metrics["event_recall"] >= 0.80
        and metrics["saturation_fraction"] <= 0.01
        for metrics in cases.values()
    )
    return {"pass": passed, "cases": cases}


def run(dataset_root: Path, reports_dir: Path) -> dict[str, Any]:
    sequences = load_sequences(dataset_root / "test" / "aura_control.csv.gz")
    hgdo_report = json.loads(
        (reports_dir / "hgdo_tuning_report.json").read_text(),
    )
    uio_report = json.loads(
        (reports_dir / "uio_tuning_report.json").read_text(),
    )
    hgdo_config = HgdoConfig(**hgdo_report["selected"]["config"])
    uio_config = UioConfig(**uio_report["selected"]["config"])
    observers = {
        "HGDO": evaluate_cases(
            sequences,
            lambda: HighGainDisturbanceObserver(hgdo_config),
        ),
        "UIO": evaluate_cases(
            sequences,
            lambda: LipschitzUnknownInputObserver(uio_config),
        ),
    }
    passed = all(result["pass"] for result in observers.values())
    return {
        "status": (
            "WISE_ROBUSTNESS_PASS" if passed else "WISE_ROBUSTNESS_FAIL"
        ),
        "pass": passed,
        "scope": [
            "nominal acceleration scale +/-10%",
            "deterministic missing velocity samples 1% and 5%",
            "alternating 10/20 ms measurement interval",
            "constant horizontal velocity bias 0.05 m/s per axis",
            "single horizontal velocity outlier 2 m/s per sequence",
        ],
        "acceptance": {
            "minimum_event_recall": 0.80,
            "maximum_saturation_fraction": 0.01,
        },
        "observers": observers,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Replay WISE HOVER robustness.")
    parser.add_argument("--dataset-root", required=True, type=Path)
    parser.add_argument("--reports-dir", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    report = run(args.dataset_root, args.reports_dir)
    write_json_atomic(args.report, report)
    print(f"{report['status']}: {args.report}")


if __name__ == "__main__":
    main()
