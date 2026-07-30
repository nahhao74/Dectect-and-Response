from __future__ import annotations

import json
import math
import tempfile
from dataclasses import asdict
from itertools import product
from pathlib import Path
from typing import Any, Callable

import yaml

from aura_data_acquisition.dataset_merge import build_dataset
from wise.dynamics import MotorModel
from wise.hgdo import HgdoConfig, HighGainDisturbanceObserver
from wise.hgdo_replay import evaluate_observer, load_sequences
from wise.moving_replay import MovingCalibration, MovingCalibrationConfig
from wise.uio import LipschitzUnknownInputObserver, UioConfig


ROOT = Path(__file__).resolve().parents[2]
CAMPAIGN = ROOT / "1_AURA/data/raw/strong_wind_current_01_moving_pipeline"
REPORT = ROOT / "2_WISE/artifacts/current/reports/strong_wind_current_01_wise_replay.json"
FORCE_LEVELS_N = (5.0, 10.0, 15.0)


def _by_force(
    sequences: list[list[Any]],
    observer_factory: Callable[[], Any],
    calibration_factory: Callable[[], Any],
    mass_kg: float,
) -> dict[str, dict[str, Any]]:
    return {
        str(int(force_n)): evaluate_observer(
            [
                sequence for sequence in sequences
                if abs(
                    max(math.hypot(*sample.truth) for sample in sequence)
                    * mass_kg - force_n
                ) < 0.25
            ],
            observer_factory,
            calibration_factory,
        )
        for force_n in FORCE_LEVELS_N
    }


def _passes(metrics: dict[str, Any]) -> bool:
    overall = metrics["overall"]
    return bool(
        overall["event_recall"] == 1.0
        and overall["nominal_noise_rms_m_s2"] <= 0.20
        and overall["saturation_fraction"] <= 0.01
        and max(
            item["active_vector_rmse_m_s2"]
            for item in metrics["by_force_n"].values()
        ) <= 0.50
    )


def _tune_hgdo(
    sequences: list[list[Any]],
    base_config: HgdoConfig,
    calibration_factory: Callable[[float], MovingCalibration],
    mass_kg: float,
) -> dict[str, Any]:
    candidates = []
    for epsilon, limit, rate_limit, output_gain in product(
        (0.015, 0.020, 0.025),
        (8.0, 9.0),
        (40.0, 60.0, 80.0),
        (0.8, 0.9, 1.0),
    ):
        config = HgdoConfig(
            dt_s=base_config.dt_s,
            epsilon=epsilon,
            alpha_1=base_config.alpha_1,
            alpha_2=base_config.alpha_2,
            innovation_limit_m_s=base_config.innovation_limit_m_s,
            disturbance_limit_m_s2=limit,
            disturbance_rate_limit_m_s3=rate_limit,
            startup_ramp_s=base_config.startup_ramp_s,
        )
        observer_factory = (
            lambda config=config: HighGainDisturbanceObserver(config)
        )
        candidate_calibration = (
            lambda gain=output_gain: calibration_factory(gain)
        )
        metrics = {
            "overall": evaluate_observer(
                sequences, observer_factory, candidate_calibration,
            ),
            "by_force_n": _by_force(
                sequences, observer_factory, candidate_calibration, mass_kg,
            ),
        }
        candidates.append({
            "observer_config": asdict(config),
            "output_gain": output_gain,
            "pass": _passes(metrics),
            **metrics,
        })

    def rank(candidate: dict[str, Any]) -> tuple[Any, ...]:
        return (
            not candidate["pass"],
            max(
                item["active_vector_rmse_m_s2"]
                for item in candidate["by_force_n"].values()
            ),
            candidate["overall"]["active_vector_rmse_m_s2"],
            candidate["overall"]["latency_median_ms"],
            candidate["overall"]["saturation_fraction"],
        )

    candidates.sort(key=rank)
    return {
        "pass": candidates[0]["pass"],
        "candidate_count": len(candidates),
        "acceptance": {
            "event_recall": 1.0,
            "maximum_nominal_noise_rms_m_s2": 0.20,
            "maximum_saturation_fraction": 0.01,
            "maximum_rmse_each_force_m_s2": 0.50,
        },
        "selected": candidates[0],
        "top_candidates": candidates[:5],
    }


def main() -> None:
    runtime = yaml.safe_load((ROOT / "config/pipeline_runtime.yaml").read_text())
    wise = runtime["wise"]
    moving = wise["moving"]
    calibration_config = moving["calibration"]
    dt_s = 1.0 / float(wise["update_hz"])
    mass_kg = 2.3

    hgdo_config = HgdoConfig(
        dt_s=dt_s,
        epsilon=float(moving["hgdo"]["epsilon"]),
        alpha_1=float(moving["hgdo"]["alpha_1"]),
        alpha_2=float(moving["hgdo"]["alpha_2"]),
        innovation_limit_m_s=float(moving["hgdo"]["innovation_limit_m_s"]),
        disturbance_limit_m_s2=float(moving["hgdo"]["disturbance_limit_m_s2"]),
        disturbance_rate_limit_m_s3=float(
            moving["hgdo"]["disturbance_rate_limit_m_s3"]
        ),
        startup_ramp_s=float(moving["hgdo"]["startup_ramp_s"]),
    )
    uio_config = UioConfig(
        dt_s=dt_s,
        bandwidth_rad_s=float(moving["uio"]["bandwidth_rad_s"]),
        disturbance_limit_m_s2=float(moving["uio"]["disturbance_limit_m_s2"]),
        disturbance_rate_limit_m_s3=float(
            moving["uio"]["disturbance_rate_limit_m_s3"]
        ),
        startup_ramp_s=float(moving["uio"]["startup_ramp_s"]),
    )

    def calibration(
        observer: str,
        output_gain: float | None = None,
    ) -> MovingCalibration:
        values = moving[observer]
        return MovingCalibration(MovingCalibrationConfig(
            dt_s=dt_s,
            baseline_tau_s=float(values["baseline_tau_s"]),
            output_gain=(
                float(values["output_gain"])
                if output_gain is None else output_gain
            ),
            baseline_warmup_s=float(calibration_config["baseline_warmup_s"]),
            baseline_residual_gate_m_s2=float(
                calibration_config["baseline_residual_gate_m_s2"]
            ),
        ))

    with tempfile.TemporaryDirectory(prefix="wise_strong_wind_") as temporary:
        dataset = Path(temporary) / "dataset"
        build_dataset(
            CAMPAIGN,
            dataset,
            CAMPAIGN / "config/aura_collection.yaml",
            CAMPAIGN / "config/signal_map.yaml",
            CAMPAIGN / "config",
            overwrite=True,
        )
        sequences = load_sequences(
            dataset / "validation/aura_control.csv.gz",
            "MOVING",
            MotorModel(linear_drag_xy_s_inv=float(moving["drag_xy_s_inv"])),
        )
        observers = {
            "HGDO": (
                lambda: HighGainDisturbanceObserver(hgdo_config),
                lambda: calibration("hgdo"),
            ),
            "UIO": (
                lambda: LipschitzUnknownInputObserver(uio_config),
                lambda: calibration("uio"),
            ),
        }
        report = {}
        for name, factories in observers.items():
            report[name] = {
                "overall": evaluate_observer(sequences, *factories),
                "by_force_n": _by_force(sequences, *factories, mass_kg),
            }
        report["HGDO_TUNING"] = _tune_hgdo(
            sequences,
            hgdo_config,
            lambda gain: calibration("hgdo", gain),
            mass_kg,
        )

    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"WISE_STRONG_WIND_REPLAY={REPORT}")


if __name__ == "__main__":
    main()
